#if !defined(ESP_PLATFORM) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "cat_engine.h"
#include "btn_store.h"
#include "remote_link.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define CAT_RX_LINE_MAX      128
#define CAT_OFFLINE_TIMEOUT  2500U
#define DVS_ARM_TIMEOUT_MS   2500U
#define TX_FAST_POLL_WD_MS   50U
#define PEAK_HOLD_AGE_MS     2000U
#define TX_HOLD_MS           2000U
#define NTP_RESYNC_MS        600000U /* 10 minutes */
#define NTP_VALID_EPOCH      1700000000L
#define SWR_TRIP_STREAK_REQ  3U      /* Minimum 3 consecutive high-SWR polls */
#define SWR_TRIP_MIN_MS      240U    /* Sustained high-SWR window (~240-360 ms) */
#define CAT_VOX_POLL_MS      3000U   /* Periodic VX; poll in RX for TX audio gating */
#define CAT_RM0_EXT_Q_SZ     16U     /* Collision-free external CAT queue during RM0; ping-pong */

typedef enum {
    DVS_PHASE_IDLE = 0,
    DVS_PHASE_ARMING,
    DVS_PHASE_TX,
    DVS_PHASE_WAIT
} dvs_phase_t;

static struct {
    cat_tx_fn_t     tx_fn;
    void           *tx_ctx;
    cat_state_cb_t  state_cb;
    void           *cb_ctx;
    bool            poll_enabled;
    uint32_t        poll_interval_ms;
    uint32_t        last_now_ms;
    uint32_t        last_poll_ms;
    uint32_t        last_flash_ms;
    uint32_t        last_swr_flash_ms;
    uint8_t         poll_step;
    uint8_t         tx_poll_step;
    uint32_t        tx_poll_last_ms;
    bool            tx_btn_poll_inflight;
    uint8_t         btn_poll_cursor;
    uint8_t         tx_btn_poll_cursor;
    uint8_t         scope_btn_poll_cursor;
    char            rx_buf[CAT_RX_LINE_MAX];
    size_t          rx_len;

    char            macro_rem[96];
    uint32_t        macro_resume_ms;

    dvs_phase_t     dvs_phase;
    uint16_t        dvs_pause_sec;
    uint32_t        dvs_phase_ms;

    uint32_t        po_peak_ms;
    uint32_t        alc_peak_ms;
    uint32_t        tx_hold_until_ms;

    uint8_t         swr_high_streak;
    uint32_t        swr_high_since_ms;

    /* NTP sync strictly at :00 seconds */
    bool            ntp_sync_due;
    bool            ntp_synced_this_min;
    uint32_t        last_ntp_sync_ms;

    uint16_t        last_mt_ch;
    bool            mt_query_pending;

    uint32_t        rm0_peak_ms;
    uint32_t        rm0_last_tx_ms;
    uint32_t        rm0_last_by_ms;
    uint32_t        rm0_last_if_ms;
    uint32_t        rm0_poll_count;
    bool            rm0_in_flight;
    bool            rm0_ext_inflight;
    char            rm0_ext_q[CAT_RM0_EXT_Q_SZ][96];
    uint8_t         rm0_ext_head;
    uint8_t         rm0_ext_tail;
    uint32_t        last_vox_poll_ms;
    uint32_t        scope_last_if_ms;
    uint32_t        scope_last_tx_ms;
    uint32_t        scope_last_by_ms;

    uint8_t         qrm_burst_step;

    /* Software REV; (repeater input listen) toggle state */
    bool            rev_pending;
    uint8_t         rev_query_menu;
    uint8_t         rev_saved_shift;
    bool            rev_saved_mem;
    uint32_t        rev_saved_hz;
    uint32_t        rev_pending_ms;

    bool                 remote_client_mode;
    cat_remote_ctrl_fn_t remote_ctrl_cb;
    void                *remote_ctrl_ctx;
    cat_tx_fn_t          remote_cat_tx_cb;
    void                *remote_cat_tx_ctx;
    cat_rx_frame_cb_t    rx_frame_cb;
    void                *rx_frame_ctx;
    uint32_t             remote_last_poll_ms;
    uint32_t             remote_fast_meter_ms;

    cat_rig_state_t state;
} s_cat;

static const char *decode_yaesu_mode(char code)
{
    switch (code) {
        case '1': return "LSB";
        case '2': return "USB";
        case '3': return "CW-U";
        case '4': return "FM";
        case '5': return "AM";
        case '6': return "RTTY-L";
        case '7': return "CW-L";
        case '8': return "DATA-L";
        case '9': return "RTTY-U";
        case 'A': return "DATA-FM";
        case 'B': return "FM-N";
        case 'C': return "DATA-U";
        case 'D': return "AM-N";
        case 'E': return "C4FM";
        default:  return "---";
    }
}

static const char *decode_yaesu_op_mode(char code)
{
    switch (code) {
        case '0': return "VFO";
        case '1': return "MEM";
        case '2': return "MTUNE";
        case '3': return "QMB";
        case '4': return "MTUNE-QMB";
        case '5': return "PMS";
        case '6': return "HOME";
        default:  return "VFO";
    }
}

static uint32_t parse_n_digits(const char *s, size_t n)
{
    char tmp[12];
    if (n >= sizeof(tmp)) return 0;
    for (size_t i = 0; i < n; i++) {
        if (s[i] < '0' || s[i] > '9') return 0;
        tmp[i] = s[i];
    }
    tmp[n] = '\0';
    return (uint32_t)strtoul(tmp, NULL, 10);
}

static void notify_state(void)
{
    if (s_cat.state_cb) {
        s_cat.state_cb(&s_cat.state, s_cat.cb_ctx);
    }
}

static int send_raw_direct(const char *buf, size_t len)
{
    if (s_cat.tx_fn) {
        return s_cat.tx_fn(buf, len, s_cat.tx_ctx);
    }
    return 0;
}

static bool cat_cmd_is_urgent(const char *cmd)
{
    if (!cmd) return false;
    return (strstr(cmd, "TX0") != NULL || strstr(cmd, "TX1") != NULL ||
            strstr(cmd, "TX2") != NULL || strstr(cmd, "MX0") != NULL ||
            strstr(cmd, "MX1") != NULL || strstr(cmd, "PB0") != NULL);
}

static void rm0_ext_q_push(const char *cmd)
{
    uint8_t next = (uint8_t)((s_cat.rm0_ext_tail + 1U) % CAT_RM0_EXT_Q_SZ);
    if (next == s_cat.rm0_ext_head) {
        s_cat.rm0_ext_head = (uint8_t)((s_cat.rm0_ext_head + 1U) % CAT_RM0_EXT_Q_SZ);
    }
    snprintf(s_cat.rm0_ext_q[s_cat.rm0_ext_tail], sizeof(s_cat.rm0_ext_q[0]), "%s", cmd);
    s_cat.rm0_ext_tail = next;
}

static int send_raw_internal(const char *cmd, bool pace_polls)
{
    if (!cmd || !cmd[0]) return -1;

    char buf[96];
    size_t len = strlen(cmd);
    if (len >= sizeof(buf) - 2) return -1;

    memcpy(buf, cmd, len);
    if (buf[len - 1] != ';') {
        buf[len++] = ';';
    }
    buf[len] = '\0';

    if (pace_polls) {
        /* Optimistic VOX sync on explicit VX0;/VX1; set commands (no CAT reply) */
        if (strstr(buf, "VX1;") != NULL) {
            s_cat.state.vox_on = true;
            s_cat.last_vox_poll_ms = 0U;
        } else if (strstr(buf, "VX0;") != NULL) {
            s_cat.state.vox_on = false;
            s_cat.last_vox_poll_ms = 0U;
        }

        /* Pace next automated poll after a user/macro/amp CAT write */
        s_cat.last_poll_ms    = s_cat.last_now_ms;
        s_cat.tx_poll_last_ms = s_cat.last_now_ms;

        /* Serialize external CAT queries/commands cleanly between RM0; ping-pong replies */
        if (s_cat.state.analog_meter_mode && s_cat.poll_enabled && s_cat.tx_fn) {
            if (cat_cmd_is_urgent(buf)) {
                s_cat.rm0_last_tx_ms = s_cat.last_now_ms;
                return send_raw_direct(buf, len);
            }
            if (s_cat.rm0_in_flight || s_cat.rm0_ext_inflight ||
                s_cat.rm0_ext_head != s_cat.rm0_ext_tail) {
                rm0_ext_q_push(buf);
                return 0;
            }
            s_cat.rm0_ext_inflight = true;
            s_cat.rm0_last_tx_ms   = s_cat.last_now_ms;
            return send_raw_direct(buf, len);
        }
    }

    return send_raw_direct(buf, len);
}

static uint8_t rev_menu_for_freq(uint32_t hz)
{
    if (hz >= 28000000U && hz < 30000000U)  return 80U; /* 10m: EX080 */
    if (hz >= 50000000U && hz <= 54000000U) return 81U; /* 6m:  EX081 */
    if (hz >= 144000000U && hz <= 148000000U) return 82U; /* 2m:  EX082 */
    if (hz >= 420000000U && hz <= 450000000U) return 83U; /* 70cm: EX083 */
    return 0U;
}

void cat_engine_rev_cancel(void)
{
    if (!s_cat.state.rev_active && !s_cat.rev_pending) return;

    bool was_active = s_cat.state.rev_active;
    bool saved_mem  = s_cat.rev_saved_mem;
    uint32_t saved_hz = s_cat.rev_saved_hz;

    s_cat.state.rev_active = false;
    s_cat.rev_pending = false;

    if (was_active) {
        if (saved_mem) {
            send_raw_internal("VM;IF;", true);
        } else if (saved_hz > 0U) {
            char cmd[24];
            snprintf(cmd, sizeof(cmd), "FA%09u;IF;", (unsigned)saved_hz);
            send_raw_internal(cmd, true);
        }
    }
    notify_state();
}

void cat_engine_rev_toggle(void)
{
    if (s_cat.state.rev_active || s_cat.rev_pending) {
        cat_engine_rev_cancel();
        return;
    }

    if (!s_cat.state.online || s_cat.state.is_tx || s_cat.state.swr_tripped) {
        return;
    }
    if (!cat_dsp_is_fm_mode(s_cat.state.mode_str)) {
        return;
    }
    if (s_cat.state.rpt_shift != 1U && s_cat.state.rpt_shift != 2U) {
        return; /* Simplex */
    }

    uint8_t menu = rev_menu_for_freq(s_cat.state.vfo_a_hz);
    if (menu == 0U) {
        return;
    }

    s_cat.rev_saved_hz    = s_cat.state.vfo_a_hz;
    s_cat.rev_saved_mem   = s_cat.state.is_mem_mode;
    s_cat.rev_saved_shift = s_cat.state.rpt_shift;
    s_cat.rev_query_menu  = menu;
    s_cat.rev_pending     = true;
    s_cat.rev_pending_ms  = s_cat.last_now_ms;

    char q[12];
    snprintf(q, sizeof(q), "EX0%02u;", (unsigned)menu);
    send_raw_internal(q, true);
}

static int run_macro_string(const char *str, uint32_t now_ms)
{
    if (!str || !str[0]) return -1;

    while (*str == ' ') str++;
    if (strcmp(str, "REV") == 0 || strcmp(str, "REV;") == 0) {
        cat_engine_rev_toggle();
        return 0;
    }

    const char *w = strstr(str, "WAIT");
    if (!w) {
        s_cat.macro_rem[0] = '\0';
        s_cat.state.macro_busy = false;
        return send_raw_internal(str, true);
    }

    size_t prefix_len = (size_t)(w - str);
    if (prefix_len > 0 && prefix_len < 90) {
        char pre[96];
        memcpy(pre, str, prefix_len);
        pre[prefix_len] = '\0';
        send_raw_internal(pre, true);
    }

    char *after_num = NULL;
    unsigned long delay_ms = strtoul(w + 4, &after_num, 10);
    if (after_num && *after_num == ';') {
        after_num++;
    }

    if (after_num && *after_num != '\0') {
        snprintf(s_cat.macro_rem, sizeof(s_cat.macro_rem), "%.94s", after_num);
        s_cat.macro_resume_ms = now_ms + (uint32_t)delay_ms;
        s_cat.state.macro_busy = true;
        notify_state();
    } else {
        s_cat.macro_rem[0] = '\0';
        s_cat.state.macro_busy = false;
    }
    return 0;
}

static bool frame_matches_state(const char *frame, const cat_btn_state_t *st)
{
    if (st->match[0] != '\0') {
        const char *p = st->match;
        while (*p) {
            while (*p == ' ' || *p == ',') p++;
            if (!*p) break;
            const char *end = p;
            while (*end && *end != ',' && *end != ';') end++;
            size_t tok_len = (size_t)(end - p);
            while (tok_len > 0 && p[tok_len - 1] == ' ') tok_len--;
            if (tok_len > 0 && strncmp(frame, p, tok_len) == 0) {
                return true;
            }
            p = (*end) ? end + 1 : end;
        }
        return false;
    }

    if (st->cmd[0] == '\0') return false;
    size_t clen = strlen(st->cmd);
    while (clen > 0 && (st->cmd[clen - 1] == ';' || st->cmd[clen - 1] == ' ')) {
        clen--;
    }
    return (clen > 0 && strlen(frame) == clen && strncmp(frame, st->cmd, clen) == 0);
}

static bool btn_is_polled(const cat_btn_t *b)
{
    return (b != NULL && b->poll_sec > 0 && b->poll_cmd[0] != '\0');
}

static void sync_button_array(cat_btn_t *btns, int count, const char *frame, bool polled_only)
{
    if (!btns || count <= 0) return;
    for (int i = 0; i < count; i++) {
        cat_btn_t *b = &btns[i];
        if (!b->enabled || b->type != BTN_TYPE_MULTISTATE || b->state_count < 2) continue;
        if (polled_only && !btn_is_polled(b)) continue;

        for (uint8_t s = 0; s < b->state_count && s < MAX_BTN_STATES; s++) {
            if (frame_matches_state(frame, &b->states[s])) {
                b->cur_state = (int8_t)s;
                break;
            }
        }
    }
}

static void sync_active_bank_buttons(const char *frame)
{
    int count = 0;
    cat_btn_t *btns = btn_store_get_all(&count);
    sync_button_array(btns, count, frame, false);

    int tx_count = 0;
    cat_btn_t *tx_btns = btn_store_get_tx_buttons(&tx_count);
    sync_button_array(tx_btns, tx_count, frame, true);

    int sc_count = 0;
    cat_btn_t *sc_btns = btn_store_get_scope_buttons(&sc_count);
    sync_button_array(sc_btns, sc_count, frame, false);
}

static void invalidate_tx_button_polls(void)
{
    int count = 0;
    cat_btn_t *tx_btns = btn_store_get_tx_buttons(&count);
    if (!tx_btns) return;
    for (int i = 0; i < count; i++) {
        tx_btns[i].last_poll_ms = 0;
    }
}

static void invalidate_scope_button_polls(void)
{
    int count = 0;
    cat_btn_t *sc_btns = btn_store_get_scope_buttons(&count);
    if (!sc_btns) return;
    for (int i = 0; i < count; i++) {
        sc_btns[i].last_poll_ms = 0;
    }
}

static void update_trx_state_machine(uint32_t now_ms)
{
    cat_trx_state_t next = CAT_TRX_OFFLINE;
    if (s_cat.state.online) {
        if (s_cat.state.is_tx) {
            next = CAT_TRX_TX;
        } else if (s_cat.state.is_busy) {
            next = CAT_TRX_RX;
        } else {
            next = CAT_TRX_SQ;
        }
    }

    if (next != s_cat.state.trx_state) {
        if (next == CAT_TRX_TX) {
            if (s_cat.state.rev_active || s_cat.rev_pending) {
                cat_engine_rev_cancel();
            }
            /* Fresh TX: clear bars/peaks/streak and cancel any previous post-TX hold */
            s_cat.state.po_raw = 0;
            s_cat.state.swr_raw = 0;
            s_cat.state.alc_raw = 0;
            s_cat.state.po_peak_raw = 0;
            s_cat.state.alc_peak_raw = 0;
            s_cat.po_peak_ms = now_ms;
            s_cat.alc_peak_ms = now_ms;
            s_cat.state.tx_screen_hold = false;
            s_cat.tx_poll_step = 0;
            s_cat.tx_poll_last_ms = 0;
            s_cat.tx_btn_poll_inflight = false;
            s_cat.tx_btn_poll_cursor = 0;
            s_cat.swr_high_streak = 0;
            s_cat.swr_high_since_ms = 0;

            /* Polled TX multistate buttons retrieve state on first run on TX screen */
            int tx_cnt = 0;
            cat_btn_t *tx_btns = btn_store_get_tx_buttons(&tx_cnt);
            if (tx_btns) {
                for (int i = 0; i < tx_cnt; i++) {
                    cat_btn_t *b = &tx_btns[i];
                    if (b->type == BTN_TYPE_MULTISTATE && b->state_count >= 2 &&
                        btn_is_polled(b)) {
                        b->last_poll_ms = 0;
                    }
                }
            }
        } else if (s_cat.state.trx_state == CAT_TRX_TX) {
            /* Unkeyed: freeze last TX bars/peaks on screen for 2 seconds */
            s_cat.state.tx_screen_hold = true;
            s_cat.tx_hold_until_ms = now_ms + TX_HOLD_MS;
            s_cat.tx_btn_poll_inflight = false;
            s_cat.swr_high_streak = 0;
            s_cat.swr_high_since_ms = 0;
        }
        s_cat.state.trx_state = next;
        s_cat.state.state_since_ms = now_ms;
        s_cat.state.state_elapsed_sec = 0;
        s_cat.state.tx_alarm_flash_on = false;
    } else if (next != CAT_TRX_OFFLINE) {
        s_cat.state.state_elapsed_sec = (now_ms - s_cat.state.state_since_ms) / 1000U;
    }
}

static void dvs_fire_channel(uint32_t now_ms)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "BI1;PB0%u;", (unsigned)s_cat.state.dvs_ch);
    s_cat.dvs_phase = DVS_PHASE_ARMING;
    s_cat.dvs_phase_ms = now_ms;
    s_cat.state.dvs_in_tx = true;
    s_cat.state.dvs_rem_sec = s_cat.dvs_pause_sec;
    s_cat.state.dsp_rx_mask = 0;
    s_cat.state.meter_rx_mask = 0;
    notify_state();
    send_raw_internal(cmd, true);
}

void cat_engine_dvs_stop(void)
{
    if (s_cat.remote_client_mode && s_cat.remote_ctrl_cb) {
        s_cat.remote_ctrl_cb(REMOTE_CTRL_DVS_STOP, 0, 0, s_cat.remote_ctrl_ctx);
        return;
    }
    if (!s_cat.state.dvs_active) return;

    s_cat.state.dvs_active = false;
    s_cat.state.dvs_bank = -1;
    s_cat.state.dvs_btn = -1;
    s_cat.state.dvs_in_tx = false;
    s_cat.state.dvs_mute_tx = false;
    s_cat.state.dvs_rem_sec = 0;
    s_cat.dvs_phase = DVS_PHASE_IDLE;
    send_raw_internal("PB00;", true);
    notify_state();
}

void cat_engine_dvs_toggle(int bank_idx, int btn_idx, uint8_t ch, uint16_t pause_sec, bool mute_tx)
{
    if (s_cat.remote_client_mode && s_cat.remote_ctrl_cb) {
        uint32_t packed = (((uint32_t)(mute_tx ? 1U : 0U)) << 24) |
                          (((uint32_t)(bank_idx & 0xFF)) << 16) |
                          (((uint32_t)(btn_idx & 0xFF)) << 8) |
                          ((uint32_t)(ch & 0xFF));
        s_cat.remote_ctrl_cb(REMOTE_CTRL_DVS_TOGGLE, packed, (uint32_t)pause_sec, s_cat.remote_ctrl_ctx);
        return;
    }
    if (s_cat.state.swr_tripped) return;
    if (ch < 1 || ch > 5) ch = 1;

    if (s_cat.state.dvs_active &&
        s_cat.state.dvs_bank == bank_idx &&
        s_cat.state.dvs_btn == btn_idx) {
        cat_engine_dvs_stop();
        return;
    }

    if (s_cat.state.dvs_active) {
        send_raw_internal("PB00;", true);
    }

    s_cat.state.dvs_active = true;
    s_cat.state.dvs_bank = (int8_t)bank_idx;
    s_cat.state.dvs_btn = (int8_t)btn_idx;
    s_cat.state.dvs_ch = ch;
    s_cat.state.dvs_mute_tx = mute_tx;
    s_cat.dvs_pause_sec = pause_sec;
    dvs_fire_channel(s_cat.last_now_ms);
}

void cat_engine_reset_swr_trip(void)
{
    if (s_cat.remote_client_mode && s_cat.remote_ctrl_cb) {
        s_cat.remote_ctrl_cb(REMOTE_CTRL_SWR_RESET, 0, 0, s_cat.remote_ctrl_ctx);
    }
    if (!s_cat.state.swr_tripped) return;
    s_cat.state.swr_tripped = false;
    s_cat.state.swr_trip_x10 = 0;
    s_cat.state.swr_flash_on = false;
    s_cat.swr_high_streak = 0;
    s_cat.swr_high_since_ms = 0;
    notify_state();
}

void cat_engine_request_ntp_sync(void)
{
    s_cat.ntp_sync_due = true;
}

static char analog_meter_active_rm_ch(void)
{
    if (!s_cat.state.is_tx) return '0'; /* RX: S-meter (RM0) */
    if (s_cat.state.meter_sel == 3U) return '6'; /* TX: SWR (RM6) */
    if (s_cat.state.meter_sel == 1U) return '4'; /* TX: ALC (RM4) */
    return '5'; /* TX: PO (RM5) */
}

static const char *analog_meter_active_rm_cmd(void)
{
    switch (analog_meter_active_rm_ch()) {
        case '6': return "RM6;";
        case '4': return "RM4;";
        case '5': return "RM5;";
        default:  return "RM0;";
    }
}

static void analog_meter_send_next(uint32_t now_ms, bool count_rm_poll)
{
    if (!s_cat.state.analog_meter_mode || !s_cat.poll_enabled || !s_cat.tx_fn) return;

    s_cat.rm0_last_tx_ms = now_ms;

    /* 1. Drain queued client/user CAT commands & multi-state button polls collision-free */
    if (s_cat.rm0_ext_head != s_cat.rm0_ext_tail) {
        const char *qcmd = s_cat.rm0_ext_q[s_cat.rm0_ext_head];
        s_cat.rm0_ext_head = (uint8_t)((s_cat.rm0_ext_head + 1U) % CAT_RM0_EXT_Q_SZ);
        s_cat.rm0_in_flight    = false;
        s_cat.rm0_ext_inflight = true;
        (void)send_raw_direct(qcmd, strlen(qcmd));
        return;
    }

    /* 2. One-shot MT<ch>; memory tag lookup in RX whenever channel changed */
    if (!s_cat.state.is_tx && s_cat.mt_query_pending) {
        s_cat.mt_query_pending = false;
        s_cat.rm0_in_flight    = true;
        s_cat.rm0_ext_inflight = false;
        char q[12];
        int n = snprintf(q, sizeof(q), "MT%03u;", (unsigned)s_cat.state.mem_ch);
        if (n > 0) (void)send_raw_direct(q, (size_t)n);
        return;
    }

    s_cat.rm0_in_flight    = true;
    s_cat.rm0_ext_inflight = false;

    if (count_rm_poll) {
        char active_ch = analog_meter_active_rm_ch();
        s_cat.rm0_poll_count++;
        const panel_cfg_t *cfg = btn_store_get_cfg();
        if ((s_cat.rm0_poll_count % 15U) == 0U) {
            (void)send_raw_direct("TX;", 3U);
            return;
        }
        if (s_cat.state.is_tx && active_ch != '6' &&
            cfg->swr_prot_enabled && !s_cat.state.swr_tripped &&
            (s_cat.rm0_poll_count % 8U) == 4U) {
            (void)send_raw_direct("RM6;", 4U);
            return;
        }
        if (!s_cat.state.is_tx && (now_ms - s_cat.rm0_last_by_ms) >= 500U) {
            s_cat.rm0_last_by_ms = now_ms;
            (void)send_raw_direct("BY;", 3U);
            return;
        }
        if (!s_cat.state.is_tx && (now_ms - s_cat.rm0_last_if_ms) >= 1000U) {
            s_cat.rm0_last_if_ms = now_ms;
            (void)send_raw_direct("IF;", 3U);
            return;
        }
        if (!s_cat.state.is_tx &&
            (s_cat.last_vox_poll_ms == 0U || (now_ms - s_cat.last_vox_poll_ms) >= CAT_VOX_POLL_MS)) {
            s_cat.last_vox_poll_ms = (now_ms == 0U) ? 1U : now_ms;
            (void)send_raw_direct("VX;", 3U);
            return;
        }
    }

    const char *rm = analog_meter_active_rm_cmd();
    (void)send_raw_direct(rm, strlen(rm));
}

void cat_engine_set_analog_meter_mode(bool enable)
{
    if (s_cat.state.analog_meter_mode == enable) return;
    s_cat.state.analog_meter_mode = enable;
    s_cat.state.rm0_raw = 0;
    s_cat.state.rm0_peak_raw = 0;
    s_cat.rm0_peak_ms = s_cat.last_now_ms;
    s_cat.rm0_poll_count = 0;
    s_cat.rm0_last_tx_ms = s_cat.last_now_ms;
    s_cat.rm0_last_by_ms = s_cat.last_now_ms;
    s_cat.rm0_last_if_ms = s_cat.last_now_ms;
    s_cat.rm0_in_flight = false;
    s_cat.rm0_ext_inflight = false;

    if (s_cat.remote_client_mode && s_cat.remote_ctrl_cb) {
        s_cat.remote_ctrl_cb(REMOTE_CTRL_ANALOG_METER, enable ? 1U : 0U, 0, s_cat.remote_ctrl_ctx);
    } else if (enable && s_cat.poll_enabled && s_cat.tx_fn) {
        rm0_ext_q_push("TX;");
        s_cat.rm0_in_flight = true;
        (void)send_raw_direct("MS;", 3U);
    } else if (!enable && s_cat.tx_fn) {
        while (s_cat.rm0_ext_head != s_cat.rm0_ext_tail) {
            const char *qcmd = s_cat.rm0_ext_q[s_cat.rm0_ext_head];
            s_cat.rm0_ext_head = (uint8_t)((s_cat.rm0_ext_head + 1U) % CAT_RM0_EXT_Q_SZ);
            (void)send_raw_direct(qcmd, strlen(qcmd));
        }
    }
    notify_state();
}

void cat_engine_set_scope_mode(bool enable)
{
    if (s_cat.state.scope_mode == enable) return;
    s_cat.state.scope_mode = enable;
    if (enable) {
        s_cat.state.rm0_raw = 0;
        s_cat.state.rm0_peak_raw = 0;
        s_cat.rm0_peak_ms = s_cat.last_now_ms;
        s_cat.scope_last_if_ms = s_cat.last_now_ms;
        s_cat.scope_last_tx_ms = s_cat.last_now_ms;
        s_cat.scope_last_by_ms = s_cat.last_now_ms;
        s_cat.scope_btn_poll_cursor = 0;
        invalidate_scope_button_polls();
    } else {
        btn_store_invalidate_active_polls();
    }
    notify_state();
}

void cat_engine_set_amp_mon_mode(bool enable)
{
    if (s_cat.state.amp_mon_mode == enable) return;
    s_cat.state.amp_mon_mode = enable;
    if (!enable) {
        btn_store_invalidate_active_polls();
    }
}

void cat_engine_set_tx_meter_sel(uint8_t ms_code)
{
    if (ms_code > 5U) return;
    s_cat.state.meter_sel = ms_code;
    s_cat.state.rm0_raw = 0;
    s_cat.state.rm0_peak_raw = 0;
    s_cat.rm0_peak_ms = s_cat.last_now_ms;
    s_cat.rm0_last_tx_ms = s_cat.last_now_ms;
    if (s_cat.remote_client_mode && s_cat.remote_ctrl_cb) {
        s_cat.remote_ctrl_cb(REMOTE_CTRL_TX_METER_SEL, (uint32_t)ms_code, 0, s_cat.remote_ctrl_ctx);
    } else {
        char cmd[8];
        snprintf(cmd, sizeof(cmd), "MS%u;", (unsigned)ms_code);
        send_raw_internal(cmd, true);
    }
    notify_state();
}

void cat_engine_set_qrm_console_mode(bool enable)
{
    if (enable) {
        s_cat.qrm_burst_step = 0;
    }
    if (s_cat.state.qrm_console_mode == enable) return;
    s_cat.state.qrm_console_mode = enable;
    s_cat.state.dsp_rx_mask = 0;
    if (!enable) {
        s_cat.qrm_burst_step = 255;
    }
    if (s_cat.remote_client_mode && s_cat.remote_ctrl_cb) {
        s_cat.remote_ctrl_cb(REMOTE_CTRL_QRM_CONSOLE, enable ? 1U : 0U, 0, s_cat.remote_ctrl_ctx);
    }
    notify_state();
}

void cat_engine_request_qrm_sync(void)
{
    s_cat.qrm_burst_step = 0;
    if (s_cat.remote_client_mode && s_cat.remote_ctrl_cb) {
        s_cat.remote_ctrl_cb(REMOTE_CTRL_QRM_SYNC, 0, 0, s_cat.remote_ctrl_ctx);
    }
}

static void trigger_high_swr_disarm(uint16_t swr10, uint32_t now_ms)
{
    s_cat.state.swr_tripped = true;
    s_cat.state.swr_trip_x10 = swr10;
    s_cat.state.swr_flash_on = true;
    s_cat.last_swr_flash_ms = now_ms;
    s_cat.swr_high_streak = 0;
    s_cat.swr_high_since_ms = 0;

    if (s_cat.state.dvs_active) {
        s_cat.state.dvs_active = false;
        s_cat.state.dvs_bank = -1;
        s_cat.state.dvs_btn = -1;
        s_cat.state.dvs_in_tx = false;
        s_cat.state.dvs_mute_tx = false;
        s_cat.state.dvs_rem_sec = 0;
        s_cat.dvs_phase = DVS_PHASE_IDLE;
        send_raw_internal("PB00;", false);
    }

    /* Immediately drop CAT TX and fold RF power back to 5W */
    send_raw_internal("TX0;PC005;", true);
}

static bool update_dvs_tick(uint32_t now_ms)
{
    if (!s_cat.state.dvs_active) return false;
    if (s_cat.state.dvs_bank < 0 || s_cat.state.dvs_bank >= btn_store_get_bank_count()) {
        cat_engine_dvs_stop();
        return true;
    }

    bool changed = false;
    if (s_cat.dvs_phase == DVS_PHASE_ARMING) {
        if (s_cat.state.is_tx) {
            s_cat.dvs_phase = DVS_PHASE_TX;
            s_cat.dvs_phase_ms = now_ms;
            s_cat.state.dvs_in_tx = true;
            changed = true;
        } else if ((now_ms - s_cat.dvs_phase_ms) >= DVS_ARM_TIMEOUT_MS) {
            s_cat.dvs_phase = DVS_PHASE_WAIT;
            s_cat.dvs_phase_ms = now_ms;
            s_cat.state.dvs_in_tx = false;
            s_cat.state.dvs_rem_sec = s_cat.dvs_pause_sec;
            changed = true;
        }
    } else if (s_cat.dvs_phase == DVS_PHASE_TX) {
        if (!s_cat.state.is_tx) {
            s_cat.dvs_phase = DVS_PHASE_WAIT;
            s_cat.dvs_phase_ms = now_ms;
            s_cat.state.dvs_in_tx = false;
            s_cat.state.dvs_rem_sec = s_cat.dvs_pause_sec;
            changed = true;
        }
    } else if (s_cat.dvs_phase == DVS_PHASE_WAIT) {
        uint32_t elapsed = (now_ms - s_cat.dvs_phase_ms) / 1000U;
        if (elapsed >= s_cat.dvs_pause_sec) {
            dvs_fire_channel(now_ms);
            changed = true;
        } else {
            uint16_t rem = (uint16_t)(s_cat.dvs_pause_sec - elapsed);
            if (rem != s_cat.state.dvs_rem_sec) {
                s_cat.state.dvs_rem_sec = rem;
                changed = true;
            }
        }
    }
    return changed;
}

static const char *pick_next_due_tx_button_poll(uint32_t now_ms);

static void tx_bargraph_send_next(uint32_t now_ms)
{
    if (!s_cat.poll_enabled || !s_cat.tx_fn) return;

    static const char *const k_tx_polls[6] = {
        "RM5;", "RM6;", "RM5;", "RM4;", "RM5;", "TX;"
    };
    const bool is_server = (btn_store_get_cfg()->remote.role == REMOTE_ROLE_SERVER);
    uint8_t slot = s_cat.tx_poll_step % 7U;

    s_cat.tx_poll_last_ms = (now_ms == 0U) ? 1U : now_ms;
    s_cat.last_poll_ms    = now_ms;

    if (slot == 6U) {
        const char *tx_btn_q = (is_server || s_cat.state.amp_mon_mode)
                                   ? NULL : pick_next_due_tx_button_poll(now_ms);
        if (tx_btn_q) {
            s_cat.tx_poll_step = 0U;
            s_cat.tx_btn_poll_inflight = true;
            send_raw_internal(tx_btn_q, false);
            return;
        }
        slot = 0U;
    }

    s_cat.tx_btn_poll_inflight = false;
    s_cat.tx_poll_step = (uint8_t)((slot + 1U) % 7U);
    send_raw_internal(k_tx_polls[slot], false);
}

static void handle_cat_frame(const char *frame, size_t len, uint32_t now_ms)
{
    if (len == 1U && frame[0] == '?') {
        s_cat.state.last_rx_ms = now_ms;
        if (s_cat.state.analog_meter_mode && s_cat.poll_enabled && s_cat.tx_fn &&
            (s_cat.rm0_in_flight || s_cat.rm0_ext_inflight)) {
            s_cat.rm0_in_flight = false;
            s_cat.rm0_ext_inflight = false;
            analog_meter_send_next(now_ms, false);
        }
        return;
    }
    if (len < 2) return;

    bool tx_pingpong_kick = false;
    bool swr_just_tripped = false;
    bool am_kick          = false;
    bool am_count_rm      = false;

    s_cat.state.last_rx_ms = now_ms;
    s_cat.state.dsp_rx_mask = 0;
    s_cat.state.meter_rx_mask = 0;

    bool was_online = s_cat.state.online;
    s_cat.state.online = true;
    if (!was_online) {
        btn_store_invalidate_active_polls();
        invalidate_tx_button_polls();
        invalidate_scope_button_polls();
        s_cat.last_mt_ch       = 0xFFFFU;
        s_cat.last_vox_poll_ms = 0U;
        /* Schedule initial radio clock sync at the next :00 second */
        s_cat.ntp_sync_due = true;
    }

    if (strncmp(frame, "RM", 2) == 0 && len >= 6) {
        uint32_t val = parse_n_digits(frame + 3, 3);
        if (val > 255U) val = 255U;
        uint8_t raw = (uint8_t)val;
        char ch = frame[2];

        if (ch == '5') { /* PO */
            s_cat.state.po_raw = raw;
            s_cat.state.meter_rx_mask |= CAT_METER_BIT_PO;
            if (raw >= s_cat.state.po_peak_raw) {
                s_cat.state.po_peak_raw = raw;
                s_cat.po_peak_ms = now_ms;
            }
            tx_pingpong_kick = true;
        } else if (ch == '6') { /* SWR */
            s_cat.state.swr_raw = raw;
            s_cat.state.meter_rx_mask |= CAT_METER_BIT_SWR;
            const panel_cfg_t *cfg = btn_store_get_cfg();
            if (cfg->swr_prot_enabled && s_cat.state.is_tx && !s_cat.state.swr_tripped) {
                uint16_t swr10 = cat_meter_swr_x10(raw);
                uint16_t thresh = (cfg->swr_prot_x10 >= 15U) ? cfg->swr_prot_x10 : DEFAULT_SWR_PROT_X10;
                if (swr10 >= thresh) {
                    if (s_cat.swr_high_streak == 0U) {
                        s_cat.swr_high_since_ms = now_ms;
                    }
                    s_cat.swr_high_streak++;
                    if (s_cat.swr_high_streak >= SWR_TRIP_STREAK_REQ &&
                        (now_ms - s_cat.swr_high_since_ms) >= SWR_TRIP_MIN_MS) {
                        trigger_high_swr_disarm(swr10, now_ms);
                        swr_just_tripped = true;
                    }
                } else {
                    s_cat.swr_high_streak = 0;
                    s_cat.swr_high_since_ms = 0;
                }
            }
            tx_pingpong_kick = true;
        } else if (ch == '4') { /* ALC */
            s_cat.state.alc_raw = raw;
            s_cat.state.meter_rx_mask |= CAT_METER_BIT_ALC;
            if (raw >= s_cat.state.alc_peak_raw) {
                s_cat.state.alc_peak_raw = raw;
                s_cat.alc_peak_ms = now_ms;
            }
            tx_pingpong_kick = true;
        }

        if (s_cat.state.scope_mode && !s_cat.state.analog_meter_mode && ch == '0') {
            s_cat.state.rm0_raw = raw;
            s_cat.state.meter_rx_mask |= CAT_METER_BIT_RM0;
            if (raw >= s_cat.state.rm0_peak_raw) {
                s_cat.state.rm0_peak_raw = raw;
                s_cat.rm0_peak_ms = now_ms;
            }
        }

        if (s_cat.state.analog_meter_mode &&
            (ch == '0' || ch == '4' || ch == '5' || ch == '6')) {
            char active_ch = analog_meter_active_rm_ch();
            if (ch == active_ch) {
                s_cat.state.rm0_raw = raw;
                s_cat.state.meter_rx_mask |= CAT_METER_BIT_RM0;
                if (raw >= s_cat.state.rm0_peak_raw) {
                    s_cat.state.rm0_peak_raw = raw;
                    s_cat.rm0_peak_ms = now_ms;
                }
            }

            if (s_cat.poll_enabled && s_cat.tx_fn && !swr_just_tripped) {
                am_kick     = true;
                am_count_rm = (ch == active_ch);
            }
        }
    } else if (strncmp(frame, "FA", 2) == 0 && len >= 11) {
        uint32_t hz = parse_n_digits(frame + 2, 9);
        if (hz > 0) s_cat.state.vfo_a_hz = hz;
    } else if (strncmp(frame, "MD0", 3) == 0 && len >= 4) {
        const char *m = decode_yaesu_mode(frame[3]);
        snprintf(s_cat.state.mode_str, sizeof(s_cat.state.mode_str), "%s", m);
    } else if (strncmp(frame, "IF", 2) == 0 && len >= 27) {
        uint16_t ch = (uint16_t)parse_n_digits(frame + 2, 3);
        uint32_t hz = parse_n_digits(frame + 5, 9);
        if (hz > 0) s_cat.state.vfo_a_hz = hz;
        int clar_sign = (frame[14] == '-') ? -1 : 1;
        int clar_abs  = (int)parse_n_digits(frame + 15, 4);
        if (clar_abs > 9999) clar_abs = 9999;
        s_cat.state.clar_offset_hz = (int16_t)(clar_sign * clar_abs);
        s_cat.state.clar_rx_on     = (frame[19] == '1');
        const char *m = decode_yaesu_mode(frame[21]);
        if (strcmp(m, "---") != 0) {
            snprintf(s_cat.state.mode_str, sizeof(s_cat.state.mode_str), "%s", m);
        }

        const char *op = decode_yaesu_op_mode(frame[22]);
        snprintf(s_cat.state.op_mode_str, sizeof(s_cat.state.op_mode_str), "%s", op);
        s_cat.state.is_mem_mode = (frame[22] == '1');
        s_cat.state.mem_ch = ch;
        s_cat.state.rpt_shift = (frame[26] == '1') ? 1U : ((frame[26] == '2') ? 2U : 0U);

        if (s_cat.state.is_mem_mode && ch != s_cat.last_mt_ch) {
            s_cat.last_mt_ch = ch;
            s_cat.state.mem_name[0] = '\0';
            s_cat.mt_query_pending = true;
        }
        if (s_cat.state.analog_meter_mode && s_cat.poll_enabled && s_cat.tx_fn) {
            am_kick = true;
        }
    } else if (strncmp(frame, "MT", 2) == 0 && len >= 29) {
        uint16_t ch = (uint16_t)parse_n_digits(frame + 2, 3);
        if (ch == s_cat.state.mem_ch) {
            size_t tag_len = len - 28;
            if (tag_len > 12) tag_len = 12;
            while (tag_len > 0 && frame[28 + tag_len - 1] == ' ') {
                tag_len--;
            }
            memcpy(s_cat.state.mem_name, frame + 28, tag_len);
            s_cat.state.mem_name[tag_len] = '\0';
        }
    } else if (strncmp(frame, "MS", 2) == 0 && len >= 3) {
        if (frame[2] >= '0' && frame[2] <= '5') {
            s_cat.state.meter_sel = (uint8_t)(frame[2] - '0');
        }
    } else if (strncmp(frame, "TX", 2) == 0 && len >= 3) {
        bool next_tx = (frame[2] == '1' || frame[2] == '2');
        if (s_cat.state.analog_meter_mode && next_tx != s_cat.state.is_tx) {
            s_cat.state.rm0_raw = 0;
            s_cat.state.rm0_peak_raw = 0;
            s_cat.rm0_peak_ms = now_ms;
            s_cat.swr_high_streak = 0;
            s_cat.swr_high_since_ms = 0;
        }
        s_cat.state.is_tx = next_tx;
        if (s_cat.state.analog_meter_mode && s_cat.poll_enabled && s_cat.tx_fn) {
            am_kick = true;
        } else if (next_tx) {
            tx_pingpong_kick = true;
        }
    } else if (strncmp(frame, "BY", 2) == 0 && len >= 4) {
        s_cat.state.is_busy = (frame[2] == '1');
        if (s_cat.state.analog_meter_mode && s_cat.poll_enabled && s_cat.tx_fn) {
            am_kick = true;
        }
    } else {
        if (s_cat.rev_pending && strncmp(frame, "EX08", 4) == 0 && len >= 9) {
            uint8_t m = (uint8_t)((frame[3] - '0') * 10 + (frame[4] - '0'));
            if (m == s_cat.rev_query_menu) {
                s_cat.rev_pending = false;
                /* FT-991A EX080..EX082: 4 digits (1 kHz steps); EX083 (70cm): 5 digits (1 kHz steps, e.g. 05000 = 5 MHz) */
                size_t digits = (m == 83U && len >= 10) ? 5U : 4U;
                uint32_t shift_hz = parse_n_digits(frame + 5, digits) * 1000U;
                if (shift_hz > 0U && s_cat.rev_saved_hz > shift_hz) {
                    uint32_t input_hz = (s_cat.rev_saved_shift == 1U)
                                            ? (s_cat.rev_saved_hz + shift_hz)
                                            : (s_cat.rev_saved_hz - shift_hz);
                    s_cat.state.rev_active = true;
                    char cmd[24];
                    snprintf(cmd, sizeof(cmd), "FA%09u;IF;", (unsigned)input_hz);
                    send_raw_internal(cmd, true);
                }
            }
        }
        if (strncmp(frame, "IS0", 3) == 0 && len >= 8) {
            int sign = (frame[3] == '-') ? -1 : 1;
            int val = (int)parse_n_digits(frame + 4, 4);
            if (val > 1200) val = 1200;
            s_cat.state.dsp_shift_hz = (int16_t)(sign * val);
            s_cat.state.dsp_rx_mask |= CAT_DSP_BIT_SHIFT;
        } else if (strncmp(frame, "SH0", 3) == 0 && len >= 5) {
            uint32_t v = parse_n_digits(frame + 3, 2);
            if (v > 21U) v = 21U;
            s_cat.state.dsp_width_idx = (uint8_t)v;
            s_cat.state.dsp_rx_mask |= CAT_DSP_BIT_WIDTH;
        } else if (strncmp(frame, "CO00", 4) == 0 && len >= 8) {
            s_cat.state.dsp_contour_on = (parse_n_digits(frame + 4, 4) != 0U);
            s_cat.state.dsp_rx_mask |= CAT_DSP_BIT_CONTOUR_ON;
        } else if (strncmp(frame, "CO01", 4) == 0 && len >= 8) {
            uint32_t hz = parse_n_digits(frame + 4, 4);
            if (hz < 10U) hz = 10U;
            if (hz > 3200U) hz = 3200U;
            s_cat.state.dsp_contour_hz = (uint16_t)hz;
            s_cat.state.dsp_rx_mask |= CAT_DSP_BIT_CONTOUR_HZ;
        } else if (strncmp(frame, "BP00", 4) == 0 && len >= 7) {
            s_cat.state.dsp_notch_on = (parse_n_digits(frame + 4, 3) != 0U);
            s_cat.state.dsp_rx_mask |= CAT_DSP_BIT_NOTCH_ON;
        } else if (strncmp(frame, "BP01", 4) == 0 && len >= 7) {
            uint32_t step = parse_n_digits(frame + 4, 3);
            uint32_t hz = step * 10U;
            if (hz < 10U) hz = 10U;
            if (hz > 3200U) hz = 3200U;
            s_cat.state.dsp_notch_hz = (uint16_t)hz;
            s_cat.state.dsp_rx_mask |= CAT_DSP_BIT_NOTCH_HZ;
        } else if (strncmp(frame, "NB0", 3) == 0 && len >= 4) {
            s_cat.state.dsp_nb_on = (frame[3] == '1');
            s_cat.state.dsp_rx_mask |= CAT_DSP_BIT_NB_ON;
        } else if (strncmp(frame, "BC0", 3) == 0 && len >= 4) {
            s_cat.state.dsp_dnf_on = (frame[3] == '1');
            s_cat.state.dsp_rx_mask |= CAT_DSP_BIT_DNF_ON;
        } else if (strncmp(frame, "EX112", 5) == 0 && len >= 8) {
            int sign = (frame[5] == '-') ? -1 : 1;
            int val = (int)parse_n_digits(frame + 6, 2);
            int lvl = sign * val;
            if (lvl < -40) lvl = -40;
            if (lvl >  20) lvl =  20;
            s_cat.state.dsp_contour_lvl = (int8_t)lvl;
            s_cat.state.dsp_rx_mask |= CAT_DSP_BIT_CONTOUR_LVL;
        } else if (strncmp(frame, "EX113", 5) == 0 && len >= 7) {
            uint32_t w = parse_n_digits(frame + 5, 2);
            if (w < 1U)  w = 1U;
            if (w > 11U) w = 11U;
            s_cat.state.dsp_contour_width = (uint8_t)w;
            s_cat.state.dsp_rx_mask |= CAT_DSP_BIT_CONTOUR_W;
        } else if (strncmp(frame, "RT", 2) == 0 && len >= 3) {
            s_cat.state.clar_rx_on = (frame[2] == '1');
        } else if (strncmp(frame, "VX", 2) == 0 && len >= 3 && (frame[2] == '0' || frame[2] == '1')) {
            s_cat.state.vox_on = (frame[2] == '1');
        }
        sync_active_bank_buttons(frame);
        if (s_cat.tx_btn_poll_inflight) {
            s_cat.tx_btn_poll_inflight = false;
            tx_pingpong_kick = true;
        }
        if (s_cat.rx_frame_cb) {
            s_cat.rx_frame_cb(frame, len, s_cat.rx_frame_ctx);
        }
    }

    update_trx_state_machine(now_ms);
    if (s_cat.state.analog_meter_mode && s_cat.poll_enabled && s_cat.tx_fn &&
        !swr_just_tripped && (am_kick || s_cat.rm0_in_flight || s_cat.rm0_ext_inflight)) {
        s_cat.rm0_in_flight    = false;
        s_cat.rm0_ext_inflight = false;
        analog_meter_send_next(now_ms, am_count_rm);
    } else if (tx_pingpong_kick && !swr_just_tripped &&
               !s_cat.state.analog_meter_mode &&
               s_cat.state.trx_state == CAT_TRX_TX &&
               s_cat.poll_enabled && s_cat.tx_fn) {
        tx_bargraph_send_next(now_ms);
    }
    update_dvs_tick(now_ms);
    notify_state();
}

void cat_engine_init(cat_tx_fn_t tx_fn, void *tx_ctx)
{
    memset(&s_cat, 0, sizeof(s_cat));
    s_cat.tx_fn = tx_fn;
    s_cat.tx_ctx = tx_ctx;
    s_cat.poll_enabled = true;
    s_cat.poll_interval_ms = 125;
    s_cat.state.trx_state = CAT_TRX_OFFLINE;
    s_cat.state.dvs_bank = -1;
    s_cat.state.dvs_btn = -1;
    s_cat.last_mt_ch = 0xFFFF;
    s_cat.state.meter_sel = 2; /* Default PO */
    s_cat.qrm_burst_step = 255;
    s_cat.state.dsp_contour_hz = 1500;
    s_cat.state.dsp_contour_lvl = -15;
    s_cat.state.dsp_contour_width = 10;
    s_cat.state.dsp_notch_hz = 1500;
    snprintf(s_cat.state.mode_str, sizeof(s_cat.state.mode_str), "---");
    snprintf(s_cat.state.op_mode_str, sizeof(s_cat.state.op_mode_str), "VFO");
}

void cat_engine_set_state_cb(cat_state_cb_t cb, void *cb_ctx)
{
    s_cat.state_cb = cb;
    s_cat.cb_ctx = cb_ctx;
}

void cat_engine_set_polling(bool enable, uint32_t interval_ms)
{
    s_cat.poll_enabled = enable;
    if (interval_ms >= 50) {
        s_cat.poll_interval_ms = interval_ms;
    }
}

int cat_engine_send_cmd(const char *cmd)
{
    return run_macro_string(cmd, s_cat.last_now_ms);
}

void cat_engine_rx_bytes(const uint8_t *buf, size_t len, uint32_t now_ms)
{
    s_cat.last_now_ms = now_ms;
    for (size_t i = 0; i < len; i++) {
        char c = (char)buf[i];
        if (c == '\r' || c == '\n' || c == '\0') continue;
        if (c == ';') {
            s_cat.rx_buf[s_cat.rx_len] = '\0';
            if (s_cat.rx_len > 0) {
                handle_cat_frame(s_cat.rx_buf, s_cat.rx_len, now_ms);
            }
            s_cat.rx_len = 0;
        } else if (c >= 0x20 && c <= 0x7E) {
            if (s_cat.rx_len < sizeof(s_cat.rx_buf) - 1) {
                s_cat.rx_buf[s_cat.rx_len++] = c;
            } else {
                s_cat.rx_len = 0;
            }
        }
    }
}

static const char *pick_priority_unpolled_in(cat_btn_t *btns, int count, uint32_t now_ms)
{
    if (!btns || count <= 0) return NULL;
    for (int i = 0; i < count; i++) {
        cat_btn_t *b = &btns[i];
        if (!b->enabled || b->type != BTN_TYPE_MULTISTATE ||
            b->state_count < 2 || b->poll_sec == 0 || b->poll_cmd[0] == '\0') {
            continue;
        }
        if (b->last_poll_ms == 0) {
            b->last_poll_ms = (now_ms == 0) ? 1 : now_ms;
            return b->poll_cmd;
        }
    }
    return NULL;
}

static const char *pick_priority_unpolled_button(uint32_t now_ms)
{
    int count = 0;
    cat_btn_t *btns = btn_store_get_all(&count);
    return pick_priority_unpolled_in(btns, count, now_ms);
}

static const char *pick_next_due_in(cat_btn_t *btns, int count, uint8_t *cursor, uint32_t now_ms)
{
    if (!btns || count <= 0 || !cursor) return NULL;
    for (int offset = 0; offset < count; offset++) {
        int idx = (*cursor + offset) % count;
        cat_btn_t *b = &btns[idx];
        if (!b->enabled || b->type != BTN_TYPE_MULTISTATE ||
            b->state_count < 2 || b->poll_sec == 0 || b->poll_cmd[0] == '\0') {
            continue;
        }
        uint32_t interval_ms = (uint32_t)b->poll_sec * 1000U;
        if (b->last_poll_ms == 0 || (now_ms - b->last_poll_ms) >= interval_ms) {
            b->last_poll_ms = (now_ms == 0) ? 1 : now_ms;
            *cursor = (uint8_t)((idx + 1) % count);
            return b->poll_cmd;
        }
    }
    return NULL;
}

static const char *pick_next_due_button_poll(uint32_t now_ms)
{
    int count = 0;
    cat_btn_t *btns = btn_store_get_all(&count);
    return pick_next_due_in(btns, count, &s_cat.btn_poll_cursor, now_ms);
}

static const char *pick_next_due_tx_button_poll(uint32_t now_ms)
{
    int count = 0;
    cat_btn_t *tx_btns = btn_store_get_tx_buttons(&count);
    return pick_next_due_in(tx_btns, count, &s_cat.tx_btn_poll_cursor, now_ms);
}

static const char *pick_next_due_scope_button_poll(uint32_t now_ms)
{
    int count = 0;
    cat_btn_t *sc_btns = btn_store_get_scope_buttons(&count);
    return pick_next_due_in(sc_btns, count, &s_cat.scope_btn_poll_cursor, now_ms);
}

static bool try_send_ntp_time_sync(uint32_t now_ms)
{
    if (!s_cat.state.online || !s_cat.tx_fn) return false;

    if (!s_cat.ntp_sync_due && s_cat.last_ntp_sync_ms != 0 &&
        (now_ms - s_cat.last_ntp_sync_ms) >= NTP_RESYNC_MS) {
        s_cat.ntp_sync_due = true;
    }

    time_t now = time(NULL);
    if (now < NTP_VALID_EPOCH) return false; /* System clock not synced yet */

    struct tm utc;
    gmtime_r(&now, &utc);

    if (utc.tm_sec != 0) {
        s_cat.ntp_synced_this_min = false;
        return false;
    }

    /* Strictly fire at :00 seconds, only when idle (not TX and no macro pending) */
    if (!s_cat.ntp_sync_due || s_cat.ntp_synced_this_min ||
        s_cat.state.is_tx || s_cat.state.trx_state == CAT_TRX_TX ||
        s_cat.state.macro_busy) {
        return false;
    }

    int16_t off_min = btn_store_get_cfg()->gmt_offset_min;
    if (off_min < -720) off_min = -720;
    if (off_min > 840)  off_min = 840;
    char sign = (off_min < 0) ? '-' : '+';
    int abs_min = (off_min < 0) ? -off_min : off_min;
    int off_h = abs_min / 60;
    int off_m = abs_min % 60;

    char cmd[48];
    snprintf(cmd, sizeof(cmd),
             "DT0%04d%02d%02d;DT1%02d%02d00;DT2%c%02d%02d;",
             utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday,
             utc.tm_hour, utc.tm_min,
             sign, off_h, off_m);

    send_raw_internal(cmd, true);
    s_cat.ntp_sync_due = false;
    s_cat.ntp_synced_this_min = true;
    s_cat.last_ntp_sync_ms = (now_ms == 0) ? 1 : now_ms;
    return true;
}

static void send_remote_btn_poll(const char *cmd)
{
    if (!cmd || !cmd[0] || !s_cat.remote_cat_tx_cb) return;
    char buf[32];
    size_t len = strlen(cmd);
    if (len >= sizeof(buf) - 2) return;
    memcpy(buf, cmd, len);
    if (buf[len - 1] != ';') {
        buf[len++] = ';';
    }
    buf[len] = '\0';
    (void)s_cat.remote_cat_tx_cb(buf, len, s_cat.remote_cat_tx_ctx);
}

static void remote_poll_deck(cat_btn_t *btns, int count, uint8_t *cursor, uint32_t now_ms)
{
    if ((now_ms - s_cat.remote_last_poll_ms) >= 120U) {
        const char *prio = pick_priority_unpolled_in(btns, count, now_ms);
        if (prio) {
            s_cat.remote_last_poll_ms = now_ms;
            send_remote_btn_poll(prio);
            return;
        }
    }
    if ((now_ms - s_cat.remote_last_poll_ms) >= 350U) {
        const char *due = pick_next_due_in(btns, count, cursor, now_ms);
        if (due) {
            s_cat.remote_last_poll_ms = now_ms;
            send_remote_btn_poll(due);
        }
    }
}

void cat_engine_tick(uint32_t now_ms)
{
    s_cat.last_now_ms = now_ms;
    bool need_ui_push = false;

    /* 1. Resume pending non-blocking WAIT<ms>; macro */
    if (s_cat.state.macro_busy && (int32_t)(now_ms - s_cat.macro_resume_ms) >= 0) {
        char next_seg[96];
        snprintf(next_seg, sizeof(next_seg), "%.94s", s_cat.macro_rem);
        s_cat.macro_rem[0] = '\0';
        s_cat.state.macro_busy = false;
        run_macro_string(next_seg, now_ms);
        need_ui_push = true;
    }

    /* 1A-2. Expire pending REV; menu query if rig did not answer within 1.5s */
    if (s_cat.rev_pending && (now_ms - s_cat.rev_pending_ms) >= 1500U) {
        s_cat.rev_pending = false;
    }

    /* 1B. Expire 2-second post-TX screen hold */
    if (s_cat.state.tx_screen_hold && (int32_t)(now_ms - s_cat.tx_hold_until_ms) >= 0) {
        s_cat.state.tx_screen_hold = false;
        need_ui_push = true;
    }

    /* 1C. High-SWR tripped alarm flash (250ms cadence) */
    if (s_cat.state.swr_tripped) {
        if ((now_ms - s_cat.last_swr_flash_ms) >= 250U) {
            s_cat.last_swr_flash_ms = now_ms;
            s_cat.state.swr_flash_on = !s_cat.state.swr_flash_on;
            need_ui_push = true;
        }
    }

    /* 2. Offline watchdog, state stopwatch, TX flash, and 2-second peak-hold expiry */
    if (s_cat.state.online && (now_ms - s_cat.state.last_rx_ms > CAT_OFFLINE_TIMEOUT)) {
        s_cat.state.online = false;
        s_cat.state.is_tx = false;
        s_cat.state.is_busy = false;
        s_cat.state.vox_on = false;
        update_trx_state_machine(now_ms);
        need_ui_push = true;
    } else if (s_cat.state.trx_state != CAT_TRX_OFFLINE) {
        uint32_t new_sec = (now_ms - s_cat.state.state_since_ms) / 1000U;
        if (new_sec != s_cat.state.state_elapsed_sec) {
            s_cat.state.state_elapsed_sec = new_sec;
            need_ui_push = true;
        }

        if (!s_cat.remote_client_mode) {
            if ((s_cat.state.analog_meter_mode || s_cat.state.scope_mode) &&
                s_cat.state.rm0_peak_raw > s_cat.state.rm0_raw &&
                (now_ms - s_cat.rm0_peak_ms) >= PEAK_HOLD_AGE_MS) {
                s_cat.state.rm0_peak_raw = s_cat.state.rm0_raw;
                s_cat.rm0_peak_ms = now_ms;
                need_ui_push = true;
            }

            if (s_cat.state.trx_state == CAT_TRX_TX) {
                if (s_cat.state.po_peak_raw > s_cat.state.po_raw &&
                    (now_ms - s_cat.po_peak_ms) >= PEAK_HOLD_AGE_MS) {
                    s_cat.state.po_peak_raw = s_cat.state.po_raw;
                    s_cat.po_peak_ms = now_ms;
                    need_ui_push = true;
                }
                if (s_cat.state.alc_peak_raw > s_cat.state.alc_raw &&
                    (now_ms - s_cat.alc_peak_ms) >= PEAK_HOLD_AGE_MS) {
                    s_cat.state.alc_peak_raw = s_cat.state.alc_raw;
                    s_cat.alc_peak_ms = now_ms;
                    need_ui_push = true;
                }
            }
        }

        uint32_t warn_sec = btn_store_get_tx_warn_sec();
        bool alarm_active = (s_cat.state.trx_state == CAT_TRX_TX) &&
                            (warn_sec > 0) &&
                            (s_cat.state.state_elapsed_sec >= warn_sec);

        if (alarm_active) {
            if ((now_ms - s_cat.last_flash_ms) >= 250U) {
                s_cat.last_flash_ms = now_ms;
                s_cat.state.tx_alarm_flash_on = !s_cat.state.tx_alarm_flash_on;
                need_ui_push = true;
            }
        } else if (s_cat.state.tx_alarm_flash_on) {
            s_cat.state.tx_alarm_flash_on = false;
            need_ui_push = true;
        }
    }

    /* 3. DVS contest repeater countdown */
    if (update_dvs_tick(now_ms)) {
        need_ui_push = true;
    }

    if (need_ui_push) {
        s_cat.state.dsp_rx_mask = 0;
        s_cat.state.meter_rx_mask = 0;
        notify_state();
    }

    if (s_cat.remote_client_mode) {
        if (s_cat.state.online && s_cat.remote_cat_tx_cb &&
            !s_cat.state.analog_meter_mode && !s_cat.state.amp_mon_mode) {
            if (s_cat.state.trx_state == CAT_TRX_TX) {
                if ((now_ms - s_cat.remote_last_poll_ms) >= 250U) {
                    const char *tx_q = pick_next_due_tx_button_poll(now_ms);
                    if (tx_q) {
                        s_cat.remote_last_poll_ms = now_ms;
                        send_remote_btn_poll(tx_q);
                    }
                }
            } else if (s_cat.state.scope_mode) {
                int sc_cnt = 0;
                cat_btn_t *sc_btns = btn_store_get_scope_buttons(&sc_cnt);
                remote_poll_deck(sc_btns, sc_cnt, &s_cat.scope_btn_poll_cursor, now_ms);
            } else if (!s_cat.state.qrm_console_mode) {
                int cnt = 0;
                cat_btn_t *btns = btn_store_get_all(&cnt);
                remote_poll_deck(btns, cnt, &s_cat.btn_poll_cursor, now_ms);
            }
        }
        return;
    }

    if (!s_cat.poll_enabled || !s_cat.tx_fn) {
        return;
    }

    /* Headless/shack SERVER suppresses all local UI button polls (CLIENT drives its own) */
    const bool is_server = (btn_store_get_cfg()->remote.role == REMOTE_ROLE_SERVER);

    /* 4.0 Dedicated Analog Meter ping-pong fallback watchdog */
    if (s_cat.state.analog_meter_mode) {
        if ((now_ms - s_cat.rm0_last_tx_ms) >= 60U) {
            s_cat.rm0_in_flight    = false;
            s_cat.rm0_ext_inflight = false;
            analog_meter_send_next(now_ms, false);
        }
        return;
    }

    /* 4A. Reply-driven high-rate TX meter ping-pong + 50 ms fallback watchdog */
    if (s_cat.state.trx_state == CAT_TRX_TX) {
        if (s_cat.tx_poll_last_ms == 0U ||
            (now_ms - s_cat.tx_poll_last_ms) >= TX_FAST_POLL_WD_MS) {
            s_cat.tx_btn_poll_inflight = false;
            tx_bargraph_send_next(now_ms);
        }
        return;
    }

    /* 4A-1. Exact :00-second NTP radio clock sync (initial + every 10 min) */
    if (try_send_ntp_time_sync(now_ms)) {
        s_cat.last_poll_ms = now_ms;
        return;
    }

    /* 4A-2. One-shot MT<ch>; tag lookup when memory channel changes */
    if (s_cat.mt_query_pending && s_cat.state.online && (now_ms - s_cat.last_poll_ms) >= 60U) {
        s_cat.mt_query_pending = false;
        s_cat.last_poll_ms = now_ms;
        char q[12];
        snprintf(q, sizeof(q), "MT%03u;", (unsigned)s_cat.state.mem_ch);
        send_raw_internal(q, false);
        return;
    }

    /* 4A-2b. Periodic VX; (VOX) poll in RX/SQ so remote clients gate idle TX audio accurately */
    if (s_cat.state.online && !s_cat.state.is_tx && !s_cat.state.macro_busy &&
        (s_cat.last_vox_poll_ms == 0U || (now_ms - s_cat.last_vox_poll_ms) >= CAT_VOX_POLL_MS) &&
        (now_ms - s_cat.last_poll_ms) >= 60U) {
        s_cat.last_vox_poll_ms = (now_ms == 0U) ? 1U : now_ms;
        s_cat.last_poll_ms = now_ms;
        send_raw_internal("VX;", false);
        return;
    }

    /* 4A-3. One-shot DSP/CLAR sync burst (QRM Console open, preset push, or Scissor save) */
    static const char *const k_qrm_polls[] = {
        "IF;", "IS0;", "SH0;", "CO00;", "CO01;", "EX112;", "EX113;", "BP00;", "BP01;", "NB0;", "BC0;"
    };
    const uint8_t k_qrm_poll_cnt = (uint8_t)(sizeof(k_qrm_polls) / sizeof(k_qrm_polls[0]));
    if (s_cat.state.online &&
        !s_cat.state.macro_busy &&
        s_cat.qrm_burst_step < k_qrm_poll_cnt &&
        (now_ms - s_cat.last_poll_ms) >= 55U) {
        s_cat.last_poll_ms = now_ms;
        send_raw_internal(k_qrm_polls[s_cat.qrm_burst_step++], false);
        return;
    }

    /* 4A-4. Scope mode RX polling (~15 Hz RM0; + 4 Hz IF; + 3.3 Hz TX; + 2 Hz BY;) */
    if (s_cat.state.scope_mode && s_cat.state.online) {
        if ((now_ms - s_cat.last_poll_ms) >= 40U) {
            s_cat.last_poll_ms = now_ms;
            if ((now_ms - s_cat.scope_last_if_ms) >= 250U) {
                s_cat.scope_last_if_ms = now_ms;
                send_raw_internal("IF;", false);
            } else if ((now_ms - s_cat.scope_last_tx_ms) >= 300U) {
                s_cat.scope_last_tx_ms = now_ms;
                send_raw_internal("TX;", false);
            } else if ((now_ms - s_cat.scope_last_by_ms) >= 500U) {
                s_cat.scope_last_by_ms = now_ms;
                send_raw_internal("BY;", false);
            } else {
                const char *sc_q = is_server ? NULL : pick_next_due_scope_button_poll(now_ms);
                if (sc_q) {
                    send_raw_internal(sc_q, false);
                } else {
                    send_raw_internal("RM0;", false);
                }
            }
        }
        return;
    }

    /* 4B. Priority initial scan for unpolled buttons on the active bank (60ms pacing) */
    if (!is_server && !s_cat.state.qrm_console_mode && !s_cat.state.amp_mon_mode &&
        s_cat.state.online && (now_ms - s_cat.last_poll_ms) >= 60U) {
        const char *prio_q = pick_priority_unpolled_button(now_ms);
        if (prio_q) {
            s_cat.last_poll_ms = now_ms;
            send_raw_internal(prio_q, false);
            return;
        }
    }

    /* 4C. Normal RX/SQ interleaved round-robin CAT polling */
    if ((now_ms - s_cat.last_poll_ms) >= s_cat.poll_interval_ms) {
        s_cat.last_poll_ms = now_ms;
        if (!s_cat.state.online) {
            /* While offline, probe with IF; only to avoid unnecessary serial traffic */
            s_cat.poll_step = 1U;
            send_raw_internal("IF;", false);
            return;
        }
        uint8_t mod = (is_server || s_cat.state.amp_mon_mode) ? 3U : 4U;
        uint8_t slot = s_cat.poll_step % mod;
        s_cat.poll_step++;

        if (slot == 0) {
            send_raw_internal("IF;", false);
        } else if (slot == 1) {
            send_raw_internal("TX;", false);
        } else if (slot == 2) {
            send_raw_internal("BY;", false);
        } else if (!s_cat.state.qrm_console_mode && !s_cat.state.amp_mon_mode) {
            const char *btn_q = pick_next_due_button_poll(now_ms);
            if (btn_q) {
                send_raw_internal(btn_q, false);
            }
        }
    }
}

void cat_engine_set_remote_client_mode(bool enable)
{
    if (s_cat.remote_client_mode == enable) return;
    s_cat.remote_client_mode = enable;
    s_cat.remote_fast_meter_ms = 0;
    if (enable) {
        s_cat.state.online = false;
        s_cat.state.is_tx = false;
        s_cat.state.is_busy = false;
        s_cat.state.trx_state = CAT_TRX_OFFLINE;
        notify_state();
    }
}

void cat_engine_set_remote_cat_tx_cb(cat_tx_fn_t cb, void *cb_ctx)
{
    s_cat.remote_cat_tx_cb  = cb;
    s_cat.remote_cat_tx_ctx = cb_ctx;
}

void cat_engine_set_rx_frame_cb(cat_rx_frame_cb_t cb, void *cb_ctx)
{
    s_cat.rx_frame_cb  = cb;
    s_cat.rx_frame_ctx = cb_ctx;
}

void cat_engine_apply_remote_frame(const char *frame, size_t len, uint32_t now_ms)
{
    if (!frame || len == 0 || !s_cat.remote_client_mode) return;
    char buf[CAT_RX_LINE_MAX];
    if (len >= sizeof(buf)) len = sizeof(buf) - 1U;
    memcpy(buf, frame, len);
    buf[len] = '\0';
    while (len > 0 && (buf[len - 1] == ';' || buf[len - 1] == '\r' || buf[len - 1] == '\n')) {
        buf[--len] = '\0';
    }
    if (len < 2U) return;
    s_cat.last_now_ms = now_ms;
    s_cat.state.last_rx_ms = now_ms;
    sync_active_bank_buttons(buf);
    s_cat.state.dsp_rx_mask = 0;
    s_cat.state.meter_rx_mask = 0;
    notify_state();
}

void cat_engine_set_remote_ctrl_cb(cat_remote_ctrl_fn_t cb, void *cb_ctx)
{
    s_cat.remote_ctrl_cb  = cb;
    s_cat.remote_ctrl_ctx = cb_ctx;
}

void cat_engine_apply_remote_state(const cat_rig_state_t *remote_st, uint32_t now_ms)
{
    if (!remote_st || !s_cat.remote_client_mode) return;

    bool was_online = s_cat.state.online;
    s_cat.last_now_ms = now_ms;
    if (!was_online && remote_st->online) {
        btn_store_invalidate_active_polls();
        invalidate_tx_button_polls();
        invalidate_scope_button_polls();
    }
    bool local_am      = s_cat.state.analog_meter_mode;
    bool local_sc      = s_cat.state.scope_mode;
    bool local_amp_mon = s_cat.state.amp_mon_mode;
    bool local_qrm     = s_cat.state.qrm_console_mode;
    bool fast_udp_fresh = remote_st->online &&
                          (remote_st->is_tx == s_cat.state.is_tx) &&
                          (s_cat.remote_fast_meter_ms != 0U) &&
                          ((now_ms - s_cat.remote_fast_meter_ms) < 250U);
    if (!remote_st->online) {
        s_cat.remote_fast_meter_ms = 0;
    }

    s_cat.state.vfo_a_hz       = remote_st->vfo_a_hz;
    snprintf(s_cat.state.mode_str, sizeof(s_cat.state.mode_str), "%s", remote_st->mode_str);
    s_cat.state.is_tx          = remote_st->is_tx;
    s_cat.state.is_busy        = remote_st->is_busy;
    s_cat.state.online         = remote_st->online;
    s_cat.state.macro_busy     = remote_st->macro_busy;
    s_cat.state.vox_on         = remote_st->vox_on;
    s_cat.state.last_rx_ms     = now_ms;

    s_cat.state.dvs_active     = remote_st->dvs_active;
    s_cat.state.dvs_bank       = remote_st->dvs_bank;
    s_cat.state.dvs_btn        = remote_st->dvs_btn;
    s_cat.state.dvs_ch         = remote_st->dvs_ch;
    s_cat.state.dvs_in_tx      = remote_st->dvs_in_tx;
    s_cat.state.dvs_mute_tx    = remote_st->dvs_mute_tx;
    s_cat.state.dvs_rem_sec    = remote_st->dvs_rem_sec;

    if (!fast_udp_fresh) {
        s_cat.state.po_raw       = remote_st->po_raw;
        s_cat.state.swr_raw      = remote_st->swr_raw;
        s_cat.state.alc_raw      = remote_st->alc_raw;
        s_cat.state.po_peak_raw  = remote_st->po_peak_raw;
        s_cat.state.alc_peak_raw = remote_st->alc_peak_raw;
    }

    s_cat.state.swr_tripped    = remote_st->swr_tripped;
    s_cat.state.swr_trip_x10   = remote_st->swr_trip_x10;
    s_cat.state.swr_flash_on   = remote_st->swr_flash_on;

    snprintf(s_cat.state.op_mode_str, sizeof(s_cat.state.op_mode_str), "%s", remote_st->op_mode_str);
    s_cat.state.is_mem_mode    = remote_st->is_mem_mode;
    s_cat.state.mem_ch         = remote_st->mem_ch;
    snprintf(s_cat.state.mem_name, sizeof(s_cat.state.mem_name), "%s", remote_st->mem_name);
    s_cat.state.rpt_shift      = remote_st->rpt_shift;
    s_cat.state.rev_active     = remote_st->rev_active;
    s_cat.state.clar_rx_on     = remote_st->clar_rx_on;
    s_cat.state.clar_offset_hz = remote_st->clar_offset_hz;

    if (!fast_udp_fresh) {
        s_cat.state.rm0_raw       = remote_st->rm0_raw;
        s_cat.state.rm0_peak_raw  = remote_st->rm0_peak_raw;
        s_cat.state.meter_rx_mask = (CAT_METER_BIT_RM0 | CAT_METER_BIT_PO |
                                     CAT_METER_BIT_SWR | CAT_METER_BIT_ALC);
    } else {
        s_cat.state.meter_rx_mask = 0;
    }
    s_cat.state.meter_sel      = remote_st->meter_sel;

    s_cat.state.dsp_rx_mask    = remote_st->dsp_rx_mask;
    s_cat.state.dsp_shift_hz   = remote_st->dsp_shift_hz;
    s_cat.state.dsp_width_idx  = remote_st->dsp_width_idx;
    s_cat.state.dsp_contour_on    = remote_st->dsp_contour_on;
    s_cat.state.dsp_contour_hz    = remote_st->dsp_contour_hz;
    s_cat.state.dsp_contour_lvl   = remote_st->dsp_contour_lvl;
    s_cat.state.dsp_contour_width = remote_st->dsp_contour_width;
    s_cat.state.dsp_notch_on   = remote_st->dsp_notch_on;
    s_cat.state.dsp_notch_hz   = remote_st->dsp_notch_hz;
    s_cat.state.dsp_nb_on      = remote_st->dsp_nb_on;
    s_cat.state.dsp_dnf_on     = remote_st->dsp_dnf_on;

    s_cat.state.analog_meter_mode = local_am;
    s_cat.state.scope_mode        = local_sc;
    s_cat.state.amp_mon_mode      = local_amp_mon;
    s_cat.state.qrm_console_mode  = local_qrm;

    update_trx_state_machine(now_ms);
    notify_state();
}

void cat_engine_apply_remote_meters(uint8_t rm0, uint8_t rm0_pk,
                                    uint8_t po, uint8_t swr, uint8_t alc,
                                    uint8_t po_pk, uint8_t alc_pk,
                                    bool is_tx, bool is_busy, bool online,
                                    uint8_t meter_mask, uint32_t now_ms)
{
    if (!s_cat.remote_client_mode) return;
    s_cat.last_now_ms = now_ms;
    s_cat.state.last_rx_ms   = now_ms;
    s_cat.remote_fast_meter_ms = (now_ms == 0U) ? 1U : now_ms;
    s_cat.state.rm0_raw      = rm0;
    s_cat.state.rm0_peak_raw = rm0_pk;
    s_cat.state.po_raw       = po;
    s_cat.state.swr_raw      = swr;
    s_cat.state.alc_raw      = alc;
    s_cat.state.po_peak_raw  = po_pk;
    s_cat.state.alc_peak_raw = alc_pk;
    s_cat.state.is_tx        = is_tx;
    s_cat.state.is_busy      = is_busy;
    s_cat.state.online       = online;
    s_cat.state.dsp_rx_mask  = 0;
    s_cat.state.meter_rx_mask = meter_mask;

    update_trx_state_machine(now_ms);
    notify_state();
}

const cat_rig_state_t *cat_engine_get_state(void)
{
    return &s_cat.state;
}

void cat_format_freq_mhz(uint32_t hz, char *out, size_t out_sz)
{
    if (!out || out_sz == 0) return;
    if (hz == 0) {
        snprintf(out, out_sz, "--.--- MHz");
        return;
    }
    uint32_t mhz = hz / 1000000U;
    uint32_t khz = (hz / 1000U) % 1000U;
    snprintf(out, out_sz, "%u.%03u MHz", (unsigned)mhz, (unsigned)khz);
}

void cat_format_state_timer(uint32_t elapsed_sec, char *out, size_t out_sz)
{
    if (!out || out_sz == 0) return;

    if (elapsed_sec < 3600U) {
        uint32_t mm = elapsed_sec / 60U;
        uint32_t ss = elapsed_sec % 60U;
        snprintf(out, out_sz, "%02u:%02u", (unsigned)mm, (unsigned)ss);
    } else if (elapsed_sec < 86400U) {
        uint32_t hh = elapsed_sec / 3600U;
        uint32_t mm = (elapsed_sec % 3600U) / 60U;
        snprintf(out, out_sz, "%uh%02u", (unsigned)hh, (unsigned)mm);
    } else {
        uint32_t dd = elapsed_sec / 86400U;
        uint32_t hh = (elapsed_sec % 86400U) / 3600U;
        snprintf(out, out_sz, "%ud%02uh", (unsigned)dd, (unsigned)hh);
    }
}

typedef struct {
    uint8_t  raw;
    uint16_t val;
} cat_lut_pt_t;

static uint16_t cat_lut_interp(uint8_t raw, const cat_lut_pt_t *lut, size_t n)
{
    for (size_t i = 1; i < n; i++) {
        if (raw <= lut[i].raw) {
            uint32_t r0 = lut[i - 1].raw;
            uint32_t r1 = lut[i].raw;
            uint32_t v0 = lut[i - 1].val;
            uint32_t v1 = lut[i].val;
            return (uint16_t)(v0 + ((uint32_t)(raw - r0) * (v1 - v0) + (r1 - r0) / 2U) / (r1 - r0));
        }
    }
    return lut[n - 1].val;
}

uint16_t cat_meter_po_watts(uint8_t raw)
{
    static const cat_lut_pt_t lut[] = {
        {   0,   0 }, {  35,   5 }, {  61,  10 }, {  85,  20 },
        { 111,  30 }, { 150,  50 }, { 204, 100 }, { 255, 150 },
    };
    if (raw == 0) return 0;
    return cat_lut_interp(raw, lut, sizeof(lut) / sizeof(lut[0]));
}

uint16_t cat_meter_swr_x10(uint8_t raw)
{
    static const cat_lut_pt_t lut[] = {
        {   0, 10 }, {  13, 11 }, {  24, 12 }, {  35, 13 },
        {  52, 15 }, {  89, 20 }, { 130, 30 }, { 170, 50 },
        { 212, 99 },
    };
    if (raw == 0) return 10;
    if (raw >= 213) return 999;
    return cat_lut_interp(raw, lut, sizeof(lut) / sizeof(lut[0]));
}

void cat_format_smeter(uint8_t raw, char *out, size_t out_sz)
{
    if (!out || out_sz == 0) return;

    static const uint8_t s_raw[] = { 0, 10, 23, 40, 50, 65, 80, 95, 114, 130 };
    static const cat_lut_pt_t p_lut[] = {
        { 130,  0 }, { 150, 10 }, { 170, 20 }, { 190, 30 },
        { 215, 40 }, { 235, 50 }, { 255, 60 },
    };

    if (raw < 10U) {
        snprintf(out, out_sz, "S0");
        return;
    }
    if (raw <= 130U) {
        uint8_t best = 1;
        uint8_t best_diff = 255;
        for (size_t i = 1; i < sizeof(s_raw) / sizeof(s_raw[0]); i++) {
            uint8_t diff = (raw >= s_raw[i]) ? (uint8_t)(raw - s_raw[i])
                                             : (uint8_t)(s_raw[i] - raw);
            if (diff <= best_diff) {
                best_diff = diff;
                best = (uint8_t)i;
            }
        }
        snprintf(out, out_sz, "S%u", (unsigned)best);
        return;
    }

    uint16_t db = cat_lut_interp(raw, p_lut, sizeof(p_lut) / sizeof(p_lut[0]));
    if (db == 0U) snprintf(out, out_sz, "S9");
    else snprintf(out, out_sz, "S9+%u", (unsigned)db);
}

bool cat_dsp_is_cw_mode(const char *mode_str)
{
    if (!mode_str) return false;
    return (strncmp(mode_str, "CW", 2) == 0 || strncmp(mode_str, "RTTY", 4) == 0);
}

bool cat_dsp_is_fm_mode(const char *mode_str)
{
    if (!mode_str) return false;
    return (strcmp(mode_str, "FM") == 0 ||
            strcmp(mode_str, "FM-N") == 0 ||
            strcmp(mode_str, "DATA-FM") == 0 ||
            strcmp(mode_str, "C4FM") == 0);
}

bool cat_dsp_is_if_supported(const char *mode_str)
{
    if (!mode_str || mode_str[0] == '\0' || strcmp(mode_str, "---") == 0) return true;
    if (cat_dsp_is_fm_mode(mode_str) || strncmp(mode_str, "AM", 2) == 0) {
        return false;
    }
    return true;
}

uint8_t cat_dsp_width_max_idx(const char *mode_str)
{
    if (cat_dsp_is_cw_mode(mode_str)) return 17U;
    if (mode_str && strncmp(mode_str, "DATA", 4) == 0) return 18U;
    return 21U;
}

uint16_t cat_dsp_width_hz(const char *mode_str, uint8_t idx)
{
    static const uint16_t k_ssb_hz[22] = {
        2400, 200, 400, 600, 850, 1100, 1350, 1500, 1650, 1800, 1950,
        2100, 2200, 2300, 2400, 2500, 2600, 2700, 2800, 2900, 3000, 3200
    };
    static const uint16_t k_cw_hz[19] = {
        500, 50, 100, 150, 200, 250, 300, 350, 400, 450, 500,
        600, 800, 1200, 1400, 1700, 2000, 2400, 3000
    };

    if (cat_dsp_is_cw_mode(mode_str) || (mode_str && strncmp(mode_str, "DATA", 4) == 0)) {
        uint8_t max_i = cat_dsp_width_max_idx(mode_str);
        if (idx > max_i) idx = max_i;
        return k_cw_hz[idx];
    }
    if (idx > 21U) idx = 21U;
    return k_ssb_hz[idx];
}




