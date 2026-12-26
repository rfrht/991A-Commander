#include "amp_client.h"
#include "btn_store.h"
#include "remote_link.h"
#include "wire_le.h"
#include <stdio.h>
#include <string.h>

#define SL_MAGIC0            0x53U /* 'S' */
#define SL_MAGIC1            0x4CU /* 'L' */
#define SL_VERSION           0x02U
#define SL_HDR_SIZE          8U
#define SL_CRC_SIZE          2U

#define SL_MSG_COMMAND       1U
#define SL_MSG_ACK           2U
#define SL_MSG_KEEP_ALIVE    3U
#define SL_MSG_SETUP         4U
#define SL_MSG_SETTINGS      5U
#define SL_MSG_BACKEND_RF    10U
#define SL_MSG_BACKEND_STATE 11U
#define SL_MSG_BACKEND_EVENT 12U

#define SL_CMD_SNAPSHOT_REQ  1U
#define SL_CMD_SETTINGS_REQ  2U
#define SL_CMD_STREAM_CFG    4U
#define SL_CMD_BYPASS_TOGGLE  6U
#define SL_CMD_PWR_LVL_TOGGLE 7U
#define SL_CMD_POWER_OFF      11U

/* Safe Wi-Fi WebSocket profile */
#define AMP_SILENCE_WS_MS          20000U
#define AMP_GRACE_WS_MS            20000U
#define AMP_GRACE_AFTER_WD_WS_MS   10000U
#define AMP_RF_STALE_WS_MS         3000U
#define AMP_BOOT_RETRY_WS_MS       2500U
#define AMP_WAIT_SYNC_INIT_WS_MS   600U
#define AMP_WAIT_SYNC_FAST_WS_MS   1500U
#define AMP_WAIT_SYNC_SLOW_WS_MS   3000U
#define AMP_WAKE_SYNC_INIT_WS_MS   800U
#define AMP_WAKE_SYNC_PSU_WS_MS    300U
#define AMP_WAKE_SYNC_PER_WS_MS    1500U
#define AMP_FAULT_SYNC_WS_MS       3000U
#define SL_STREAM_INTERVAL_WS_MS   100U
#define AMP_REMOTE_RF_FRESH_WS_MS  350U

/* Aggressive USB Serial (115200 8N1) profile */
#define AMP_SER_MAGIC_LEN          11U
#define AMP_SER_HS_RETRY_MS        350U
#define AMP_SER_STARTUP_FAIL_MS    3500U
#define AMP_SER_KEEPALIVE_MS       2000U
#define AMP_SER_TX_EXPIRE_MS       14000U /* Re-handshake before 15 s CAT revert */
#define AMP_SER_RX_REHS_MS         4500U  /* Idle controller emits KA every ~3.0 s */
#define AMP_SILENCE_SER_MS         7500U
#define AMP_GRACE_SER_MS           3000U
#define AMP_RF_STALE_SER_MS        800U
#define AMP_BOOT_RETRY_SER_MS      500U
#define AMP_WAIT_SYNC_INIT_SER_MS  350U
#define AMP_WAIT_SYNC_FAST_SER_MS  700U
#define AMP_WAIT_SYNC_SLOW_SER_MS  1500U
#define AMP_WAKE_SYNC_INIT_SER_MS  500U
#define AMP_WAKE_SYNC_PSU_SER_MS   250U
#define AMP_WAKE_SYNC_PER_SER_MS   1000U
#define AMP_FAULT_SYNC_SER_MS      1500U
#define SL_STREAM_INTERVAL_SER_MS  20U
#define AMP_REMOTE_RF_FRESH_SER_MS 250U

#define AMP_WAIT_SYNC_FAST_MAX     4U
#define AMP_WAKE_SYNC_WINDOW_MS    15000U
#define AMP_WAKE_PSU_LOW_X10       150U /* < 15.0 V confirms 48V bus discharged */
#define AMP_WAKE_PSU_VOLTS_X10     250U /* >= 25.0 V confirms 48V PSU energized */
#define AMP_FLASH_PERIOD_MS        250U
#define AMP_FLASH_HALF_CYCLES      4U  /* 2 full red/white flashes */

typedef enum {
    AMP_PWR_LIM_UNKNOWN = 0, /* Startup / fresh rig-online session */
    AMP_PWR_LIM_OPER    = 1, /* cmd_on_operate (25W cap) */
    AMP_PWR_LIM_FULL    = 2  /* cmd_on_standby (100W) */
} amp_pwr_lim_t;

static struct {
    amp_ws_send_fn_t  ws_send;
    void             *ws_ctx;
    amp_ws_close_fn_t ws_close;
    void             *ws_close_ctx;
    amp_wake_fn_t     wake_cb;
    void             *wake_ctx;
    amp_cat_tx_fn_t   cat_tx;
    void             *cat_ctx;
    amp_state_cb_t    state_cb;
    void             *cb_ctx;

    amp_link_mode_t   link_mode;
    uint16_t          tx_seq;
    uint32_t          cmd_id;
    uint32_t          last_now_ms;
    uint32_t          last_rx_ms;
    uint32_t          last_tx_ms;
    uint32_t          last_rf_rx_ms;
    uint32_t          last_boot_tx_ms;
    bool              ws_open;
    bool              serial_hs_active;
    bool              serial_startup_fail_notified;
    uint32_t          serial_hs_started_ms;
    uint32_t          serial_hs_last_ms;
    uint32_t          serial_ka_last_ms;
    bool              grace_active;
    uint32_t          grace_until_ms;
    bool              closing_from_watchdog;
    bool              wake_guard_active;
    uint32_t          wake_guard_until_ms;

    bool              setup_received;
    bool              settings_requested;
    bool              settings_received;
    bool              stream_configured;
    bool              state_confirmed;
    amp_pwr_lim_t     applied_pwr_lim;
    bool              tx_enabled_known;
    bool              last_tx_enabled;
    bool              quiescent_known;
    bool              last_quiescent;
    bool              wait_sync_active;
    uint32_t          wait_sync_next_ms;
    uint8_t           wait_sync_retries;
    bool              wake_sync_active;
    uint32_t          wake_sync_next_ms;
    uint32_t          wake_sync_until_ms;
    bool              quiescent_psu_low;
    bool              wake_psu_sync_armed;
    uint32_t          fault_sync_next_ms;

    uint8_t           flash_steps_rem;
    uint32_t          flash_last_ms;

    bool                 remote_client_mode;
    amp_remote_ctrl_fn_t remote_ctrl_cb;
    void                *remote_ctrl_ctx;
    uint32_t             remote_fast_rf_ms;
    bool                 remote_tcp_zero_pending;

    amp_status_t      st;
} s_amp;

static uint16_t sl_crc16(const uint8_t *buf, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1U) ? (uint16_t)((crc >> 1) ^ 0xA001U) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

static bool amp_has_live_rf(const amp_status_t *st)
{
    return (st->in_fwd_x10 != 0U || st->out_fwd_x10 != 0U || st->out_rev_x10 != 0U);
}

static bool amp_has_any_rf(const amp_status_t *st)
{
    return (amp_has_live_rf(st) || st->out_fwd_peak_x10 != 0U);
}

static void amp_zero_rf_fields(void)
{
    s_amp.st.in_fwd_x10       = 0U;
    s_amp.st.out_fwd_x10      = 0U;
    s_amp.st.out_rev_x10      = 0U;
    s_amp.st.out_fwd_peak_x10 = 0U;
    s_amp.st.swr_x100         = 100U;
    s_amp.st.rf_seq++;
}

static void notify_amp_state(void)
{
    if (s_amp.state_cb) {
        s_amp.state_cb(&s_amp.st, s_amp.cb_ctx);
    }
}

static inline bool amp_is_serial(void)
{
    return (s_amp.link_mode == AMP_LINK_SERIAL);
}

static inline uint16_t amp_stream_interval_ms(void)
{
    return amp_is_serial() ? SL_STREAM_INTERVAL_SER_MS : SL_STREAM_INTERVAL_WS_MS;
}

static inline uint32_t amp_silence_timeout_ms(void)
{
    return amp_is_serial() ? AMP_SILENCE_SER_MS : AMP_SILENCE_WS_MS;
}

static inline uint32_t amp_grace_timeout_ms(bool from_wd)
{
    if (amp_is_serial()) return AMP_GRACE_SER_MS;
    return from_wd ? AMP_GRACE_AFTER_WD_WS_MS : AMP_GRACE_WS_MS;
}

static inline uint32_t amp_rf_stale_ms(void)
{
    return (amp_is_serial() || s_amp.st.fast_link) ? AMP_RF_STALE_SER_MS : AMP_RF_STALE_WS_MS;
}

static inline uint32_t amp_boot_retry_ms(void)
{
    return amp_is_serial() ? AMP_BOOT_RETRY_SER_MS : AMP_BOOT_RETRY_WS_MS;
}

static inline uint32_t amp_wait_sync_init_ms(void)
{
    return amp_is_serial() ? AMP_WAIT_SYNC_INIT_SER_MS : AMP_WAIT_SYNC_INIT_WS_MS;
}

static inline uint32_t amp_wait_sync_fast_ms(void)
{
    return amp_is_serial() ? AMP_WAIT_SYNC_FAST_SER_MS : AMP_WAIT_SYNC_FAST_WS_MS;
}

static inline uint32_t amp_wait_sync_slow_ms(void)
{
    return amp_is_serial() ? AMP_WAIT_SYNC_SLOW_SER_MS : AMP_WAIT_SYNC_SLOW_WS_MS;
}

static inline uint32_t amp_wake_sync_init_ms(void)
{
    return amp_is_serial() ? AMP_WAKE_SYNC_INIT_SER_MS : AMP_WAKE_SYNC_INIT_WS_MS;
}

static inline uint32_t amp_wake_sync_psu_ms(void)
{
    return amp_is_serial() ? AMP_WAKE_SYNC_PSU_SER_MS : AMP_WAKE_SYNC_PSU_WS_MS;
}

static inline uint32_t amp_wake_sync_per_ms(void)
{
    return amp_is_serial() ? AMP_WAKE_SYNC_PER_SER_MS : AMP_WAKE_SYNC_PER_WS_MS;
}

static inline uint32_t amp_fault_sync_ms(void)
{
    return amp_is_serial() ? AMP_FAULT_SYNC_SER_MS : AMP_FAULT_SYNC_WS_MS;
}

static void encode_sl_command(uint8_t frame[SL_HDR_SIZE + 8U + SL_CRC_SIZE],
                              uint8_t cmd, uint8_t flags, uint16_t val)
{
    frame[0] = SL_MAGIC0;
    frame[1] = SL_MAGIC1;
    frame[2] = SL_VERSION;
    frame[3] = SL_MSG_COMMAND;
    wire_wr_u16(frame + 4, ++s_amp.tx_seq);
    wire_wr_u16(frame + 6, 8U);

    wire_wr_u32(frame + 8, ++s_amp.cmd_id);
    frame[12] = cmd;
    frame[13] = flags;
    wire_wr_u16(frame + 14, val);

    uint16_t crc = sl_crc16(frame, SL_HDR_SIZE + 8U);
    wire_wr_u16(frame + 16, crc);
}

static bool send_sl_command(uint8_t cmd, uint8_t flags, uint16_t val)
{
    if (!s_amp.ws_send || !s_amp.ws_open) return false;

    uint8_t frame[SL_HDR_SIZE + 8U + SL_CRC_SIZE];
    encode_sl_command(frame, cmd, flags, val);
    if (s_amp.ws_send(frame, sizeof(frame), s_amp.ws_ctx) == 0) {
        s_amp.last_tx_ms = s_amp.last_now_ms;
        s_amp.serial_ka_last_ms = s_amp.last_now_ms;
        return true;
    }
    return false;
}

static bool send_sl_keepalive(void)
{
    if (!s_amp.ws_send || !s_amp.ws_open) return false;

    uint8_t frame[SL_HDR_SIZE + SL_CRC_SIZE];
    frame[0] = SL_MAGIC0;
    frame[1] = SL_MAGIC1;
    frame[2] = SL_VERSION;
    frame[3] = SL_MSG_KEEP_ALIVE;
    wire_wr_u16(frame + 4, ++s_amp.tx_seq);
    wire_wr_u16(frame + 6, 0U);
    uint16_t crc = sl_crc16(frame, SL_HDR_SIZE);
    wire_wr_u16(frame + 8, crc);

    if (s_amp.ws_send(frame, sizeof(frame), s_amp.ws_ctx) == 0) {
        s_amp.last_tx_ms = s_amp.last_now_ms;
        return true;
    }
    return false;
}

static bool send_serial_handshake(void)
{
    if (!s_amp.ws_send || !s_amp.ws_open) return false;

    static const uint8_t k_ser_magic[AMP_SER_MAGIC_LEN] = {
        0x00U, 'S', 'L', 'C', 'O', 'N', 'S', 'O', 'L', 'E', 0xFFU
    };
    uint8_t pkt[AMP_SER_MAGIC_LEN + SL_HDR_SIZE + 8U + SL_CRC_SIZE];
    memcpy(pkt, k_ser_magic, AMP_SER_MAGIC_LEN);
    encode_sl_command(pkt + AMP_SER_MAGIC_LEN, SL_CMD_SNAPSHOT_REQ, 0, 0);
    if (s_amp.ws_send(pkt, sizeof(pkt), s_amp.ws_ctx) == 0) {
        s_amp.last_tx_ms = s_amp.last_now_ms;
        return true;
    }
    return false;
}

static amp_pwr_lim_t amp_desired_power_limit(const amp_status_t *st)
{
    if (st->fault_type != AMP_FAULT_NONE) {
        /* Hold last applied limitation while a protection fault is latched (cap 25W on startup) */
        return (s_amp.applied_pwr_lim == AMP_PWR_LIM_UNKNOWN)
                   ? AMP_PWR_LIM_OPER
                   : s_amp.applied_pwr_lim;
    }
    switch (st->state) {
        case AMP_STATE_OPERATE:
        case AMP_STATE_WAIT:
            return AMP_PWR_LIM_OPER;
        case AMP_STATE_STANDBY:
        case AMP_STATE_QUIESCENT:
            return AMP_PWR_LIM_FULL;
        case AMP_STATE_OFFLINE:
        default:
            return AMP_PWR_LIM_UNKNOWN;
    }
}

static void amp_apply_power_limit(amp_pwr_lim_t target)
{
    if (s_amp.remote_client_mode || target == AMP_PWR_LIM_UNKNOWN ||
        target == s_amp.applied_pwr_lim) {
        return;
    }
    const panel_cfg_t *cfg = btn_store_get_cfg();
    if (!cfg->amp.enabled || !s_amp.cat_tx) {
        return;
    }
    const char *cmd = (target == AMP_PWR_LIM_OPER)
                          ? cfg->amp.cmd_on_operate
                          : cfg->amp.cmd_on_standby;
    s_amp.applied_pwr_lim = target;
    if (cmd && cmd[0] != '\0') {
        s_amp.cat_tx(cmd, s_amp.cat_ctx);
    }
}

static void amp_sync_power_limit(void)
{
    amp_apply_power_limit(amp_desired_power_limit(&s_amp.st));
}

static void apply_op_state(amp_op_state_t next, uint32_t now_ms, bool sync_pwr)
{
    amp_op_state_t prev = s_amp.st.state;
    if (next == prev) return;

    s_amp.st.state = next;
    s_amp.st.state_seq++;
    if (next == AMP_STATE_OFFLINE || next == AMP_STATE_STANDBY || next == AMP_STATE_QUIESCENT) {
        s_amp.st.in_fwd_x10 = 0;
        s_amp.st.out_fwd_x10 = 0;
        s_amp.st.out_rev_x10 = 0;
        s_amp.st.out_fwd_peak_x10 = 0;
        s_amp.st.swr_x100 = 100;
        s_amp.st.rf_seq++;
    }

    if (next == AMP_STATE_WAIT) {
        s_amp.wait_sync_active  = true;
        s_amp.wait_sync_next_ms = now_ms + amp_wait_sync_init_ms();
        s_amp.wait_sync_retries = 0;
    } else {
        s_amp.wait_sync_active  = false;
        s_amp.wait_sync_retries = 0;
    }

    if (next == AMP_STATE_QUIESCENT) {
        s_amp.wake_guard_active   = true;
        s_amp.wake_guard_until_ms = now_ms + 1200U;
        s_amp.quiescent_psu_low   = (s_amp.st.psu_volts_x10 < AMP_WAKE_PSU_LOW_X10);
        s_amp.wake_psu_sync_armed = false;
    } else {
        s_amp.wake_guard_active   = false;
        s_amp.wake_sync_active    = false;
        s_amp.quiescent_psu_low   = false;
        s_amp.wake_psu_sync_armed = false;
    }

    if (next == AMP_STATE_OFFLINE || next == AMP_STATE_QUIESCENT) {
        s_amp.st.fault_type      = AMP_FAULT_NONE;
        s_amp.st.fault_val_x10   = 0U;
        s_amp.fault_sync_next_ms = 0U;
    }
    if (next == AMP_STATE_OFFLINE || next == AMP_STATE_OPERATE) {
        s_amp.st.block_reason = AMP_BLOCK_NONE;
    }

    if (next == AMP_STATE_OFFLINE) {
        /* Link loss: keep last applied power limitation untouched; flash pill twice */
        s_amp.state_confirmed = false;
        if (prev != AMP_STATE_OFFLINE) {
            s_amp.flash_steps_rem = AMP_FLASH_HALF_CYCLES;
            s_amp.flash_last_ms = now_ms;
            s_amp.st.disconnect_flash_active = true;
            s_amp.st.disconnect_flash_on = true;
        }
    } else {
        s_amp.flash_steps_rem = 0;
        s_amp.st.disconnect_flash_active = false;
        s_amp.st.disconnect_flash_on = false;

        if (sync_pwr) {
            amp_sync_power_limit();
        }
    }

    notify_amp_state();
}

void amp_client_init(amp_ws_send_fn_t ws_send, void *ws_ctx,
                     amp_cat_tx_fn_t cat_tx, void *cat_ctx)
{
    memset(&s_amp, 0, sizeof(s_amp));
    s_amp.ws_send = ws_send;
    s_amp.ws_ctx = ws_ctx;
    s_amp.cat_tx = cat_tx;
    s_amp.cat_ctx = cat_ctx;
    s_amp.st.state = AMP_STATE_OFFLINE;
}

void amp_client_set_ws_close_cb(amp_ws_close_fn_t ws_close, void *ctx)
{
    s_amp.ws_close = ws_close;
    s_amp.ws_close_ctx = ctx;
}

void amp_client_set_wake_cb(amp_wake_fn_t wake_cb, void *ctx)
{
    s_amp.wake_cb = wake_cb;
    s_amp.wake_ctx = ctx;
}

void amp_client_set_state_cb(amp_state_cb_t cb, void *cb_ctx)
{
    s_amp.state_cb = cb;
    s_amp.cb_ctx = cb_ctx;
}

void amp_client_set_transport(amp_link_mode_t mode,
                              amp_ws_send_fn_t send_fn, void *send_ctx,
                              amp_ws_close_fn_t close_fn, void *close_ctx,
                              amp_wake_fn_t wake_fn, void *wake_ctx)
{
    bool fast = (mode == AMP_LINK_SERIAL);
    bool fast_changed = (!s_amp.remote_client_mode && s_amp.st.fast_link != fast);
    s_amp.link_mode    = mode;
    s_amp.ws_send      = send_fn;
    s_amp.ws_ctx       = send_ctx;
    s_amp.ws_close     = close_fn;
    s_amp.ws_close_ctx = close_ctx;
    s_amp.wake_cb      = wake_fn;
    s_amp.wake_ctx     = wake_ctx;
    if (!s_amp.remote_client_mode) {
        s_amp.st.fast_link = fast;
        if (fast_changed) {
            s_amp.st.state_seq++;
            notify_amp_state();
        }
    }
}

void amp_client_on_ws_open(uint32_t now_ms)
{
    s_amp.ws_open = true;
    s_amp.last_now_ms = now_ms;
    s_amp.last_rx_ms = now_ms;
    s_amp.last_tx_ms = now_ms;
    s_amp.last_boot_tx_ms = now_ms;
    s_amp.wake_guard_active = false;
    s_amp.tx_seq = 0;
    s_amp.cmd_id = 0;
    s_amp.setup_received = false;
    s_amp.settings_requested = false;
    s_amp.settings_received = false;
    s_amp.stream_configured = false;
    s_amp.state_confirmed = false;
    s_amp.tx_enabled_known = false;
    s_amp.last_tx_enabled = false;
    s_amp.quiescent_known = false;
    s_amp.last_quiescent = false;
    s_amp.wait_sync_active = false;
    s_amp.wait_sync_retries = 0;
    s_amp.wake_sync_active = false;
    s_amp.wake_psu_sync_armed = false;
    s_amp.fault_sync_next_ms = 0U;
    s_amp.serial_hs_active = false;
    s_amp.serial_startup_fail_notified = false;
    s_amp.st.fast_link = amp_is_serial();

    if (amp_is_serial()) {
        /* Keep ws_connected=false until first valid ControlLink frame confirms live amp */
        s_amp.serial_hs_active     = true;
        s_amp.serial_hs_started_ms = now_ms;
        s_amp.serial_hs_last_ms    = now_ms;
        s_amp.serial_ka_last_ms    = now_ms;
        (void)send_serial_handshake();
    } else {
        if (!s_amp.grace_active) {
            s_amp.st.ws_connected = true;
        }
        /* During reconnect grace, keep ws_connected=false & applied_pwr_lim intact until first valid frame */

        /* Staged Web UI bootstrap: snapshot -> (on SETUP) settings -> (on SETTINGS) stream */
        send_sl_command(SL_CMD_SNAPSHOT_REQ, 0, 0);
    }
    notify_amp_state();
}

void amp_client_on_ws_close(uint32_t now_ms)
{
    s_amp.last_now_ms = now_ms;
    bool was_open = s_amp.ws_open;
    bool was_conn = s_amp.st.ws_connected;
    s_amp.ws_open = false;
    s_amp.serial_hs_active = false;
    s_amp.st.ws_connected = false;
    if (s_amp.st.state != AMP_STATE_OFFLINE) {
        /* Enter reconnect holdover grace without dropping state or touching power limits */
        if (!s_amp.grace_active) {
            uint32_t dur = amp_grace_timeout_ms(s_amp.closing_from_watchdog);
            s_amp.grace_active = true;
            s_amp.grace_until_ms = now_ms + dur;
        }
        notify_amp_state();
    } else {
        if (was_open && !s_amp.remote_client_mode &&
            s_amp.applied_pwr_lim == AMP_PWR_LIM_UNKNOWN) {
            /* Startup WS closed before amp reported state: run full 100W */
            amp_apply_power_limit(AMP_PWR_LIM_FULL);
        }
        if (was_conn) {
            notify_amp_state();
        }
    }
}

void amp_client_on_ws_connect_fail(uint32_t now_ms)
{
    s_amp.last_now_ms = now_ms;
    if (s_amp.remote_client_mode) return;
    if (s_amp.applied_pwr_lim == AMP_PWR_LIM_UNKNOWN) {
        /* Startup with amp unreachable/unknown: run full 100W */
        amp_apply_power_limit(AMP_PWR_LIM_FULL);
    }
}

void amp_client_on_ws_close_quiet(uint32_t now_ms)
{
    s_amp.last_now_ms = now_ms;
    s_amp.ws_open = false;
    s_amp.serial_hs_active = false;
    s_amp.serial_startup_fail_notified = false;
    s_amp.grace_active = false;
    s_amp.closing_from_watchdog = false;
    s_amp.wake_guard_active = false;
    s_amp.wait_sync_active = false;
    s_amp.wait_sync_retries = 0;
    s_amp.wake_sync_active = false;
    s_amp.quiescent_psu_low = false;
    s_amp.wake_psu_sync_armed = false;
    s_amp.fault_sync_next_ms = 0U;
    s_amp.state_confirmed = false;
    s_amp.applied_pwr_lim = AMP_PWR_LIM_UNKNOWN;
    bool changed = s_amp.st.ws_connected ||
                   (s_amp.st.state != AMP_STATE_OFFLINE) ||
                   s_amp.st.disconnect_flash_active ||
                   (s_amp.st.fault_type != AMP_FAULT_NONE);
    s_amp.st.ws_connected = false;
    s_amp.flash_steps_rem = 0;
    s_amp.st.disconnect_flash_active = false;
    s_amp.st.disconnect_flash_on = false;
    s_amp.st.state = AMP_STATE_OFFLINE;
    s_amp.st.fault_type = AMP_FAULT_NONE;
    s_amp.st.block_reason = AMP_BLOCK_NONE;
    s_amp.st.fault_val_x10 = 0U;
    s_amp.st.in_fwd_x10 = 0;
    s_amp.st.out_fwd_x10 = 0;
    s_amp.st.out_rev_x10 = 0;
    s_amp.st.out_fwd_peak_x10 = 0;
    s_amp.st.swr_x100 = 100;
    if (changed) {
        s_amp.st.rf_seq++;
        s_amp.st.state_seq++;
        notify_amp_state();
    }
}

void amp_client_on_ws_activity(uint32_t now_ms)
{
    s_amp.last_now_ms = now_ms;
    if (s_amp.ws_open) {
        s_amp.last_rx_ms = now_ms;
    }
}

static bool is_tail_nul_recoverable(uint8_t type)
{
    return (type == SL_MSG_KEEP_ALIVE || type == SL_MSG_ACK ||
            type == SL_MSG_BACKEND_RF || type == SL_MSG_BACKEND_STATE ||
            type == SL_MSG_BACKEND_EVENT);
}

void amp_client_on_ws_frame(const uint8_t *data, size_t len, uint32_t now_ms)
{
    if (!data || len < SL_HDR_SIZE + SL_CRC_SIZE) return;
    if (data[0] != SL_MAGIC0 || data[1] != SL_MAGIC1 || data[2] != SL_VERSION) return;

    uint8_t  type = data[3];
    uint16_t plen = wire_rd_u16(data + 6);
    if (len != (size_t)(SL_HDR_SIZE + plen + SL_CRC_SIZE)) return;

    uint16_t exp_crc = wire_rd_u16(data + SL_HDR_SIZE + plen);
    uint16_t act_crc = sl_crc16(data, SL_HDR_SIZE + plen);
    if (act_crc != exp_crc) {
        if (!(is_tail_nul_recoverable(type) &&
              data[SL_HDR_SIZE + plen] == (uint8_t)(act_crc & 0xFFU) &&
              data[SL_HDR_SIZE + plen + 1U] == 0U)) {
            return;
        }
    }

    bool recovered = (!s_amp.st.ws_connected || s_amp.grace_active);
    s_amp.ws_open = true;
    s_amp.grace_active = false;
    s_amp.st.ws_connected = true;
    s_amp.st.fast_link = amp_is_serial();
    s_amp.last_now_ms = now_ms;
    s_amp.last_rx_ms = now_ms;
    const uint8_t *pl = data + SL_HDR_SIZE;

    if (type == SL_MSG_ACK && plen >= 6U) {
        if (pl[4] == 0U) {
            printf("[AMP] Command ACK error: id=%lu err=%u\n",
                   (unsigned long)wire_rd_u32(pl), (unsigned)pl[5]);
            fflush(stdout);
        }
        if (recovered) notify_amp_state();
    } else if (type == SL_MSG_SETUP) {
        s_amp.setup_received = true;
        if (s_amp.serial_hs_active) {
            s_amp.serial_hs_active = false;
            s_amp.serial_ka_last_ms = now_ms;
        }
        if (!s_amp.settings_requested) {
            s_amp.settings_requested = true;
            s_amp.last_boot_tx_ms = now_ms;
            send_sl_command(SL_CMD_SETTINGS_REQ, 0, 0);
        }
        if (recovered) notify_amp_state();
    } else if (type == SL_MSG_SETTINGS && plen >= 217U) {
        s_amp.settings_received = true;
        if (!s_amp.stream_configured) {
            s_amp.stream_configured = true;
            send_sl_command(SL_CMD_STREAM_CFG, 1, amp_stream_interval_ms());
        }
        uint16_t flags = wire_rd_u16(pl);
        bool bypass = ((flags & 0x0001U) != 0U);
        bool pwr_changed = (s_amp.st.power_level != pl[2]);
        s_amp.st.power_level = pl[2];
        amp_op_state_t prev = s_amp.st.state;
        amp_op_state_t next;
        bool confirmed = false;
        if (s_amp.quiescent_known && s_amp.last_quiescent) {
            next = AMP_STATE_QUIESCENT;
            confirmed = true;
        } else if (bypass) {
            next = AMP_STATE_STANDBY;
            confirmed = true;
        } else if (s_amp.tx_enabled_known) {
            next = s_amp.last_tx_enabled ? AMP_STATE_OPERATE : AMP_STATE_WAIT;
            confirmed = true;
        } else if (prev == AMP_STATE_OPERATE) {
            /* Hold OPERATE across brief reconnect until first 0x0002 state confirms tx_en */
            next = AMP_STATE_OPERATE;
            if (!s_amp.wait_sync_active) {
                s_amp.wait_sync_active  = true;
                s_amp.wait_sync_next_ms = now_ms + amp_wait_sync_fast_ms();
                s_amp.wait_sync_retries = 0;
            }
        } else {
            next = AMP_STATE_WAIT;
        }
        if (confirmed) {
            s_amp.state_confirmed = true;
        }
        apply_op_state(next, now_ms, confirmed);
        if (confirmed && next == prev) {
            amp_sync_power_limit();
        }
        if (next == AMP_STATE_WAIT && !s_amp.wait_sync_active) {
            s_amp.wait_sync_active  = true;
            s_amp.wait_sync_next_ms = now_ms + amp_wait_sync_init_ms();
            s_amp.wait_sync_retries = 0;
        }
        if (next == prev && (recovered || pwr_changed)) notify_amp_state();
    } else if (type == SL_MSG_BACKEND_RF && plen >= 22U) {
        s_amp.last_rf_rx_ms       = now_ms;
        s_amp.st.in_fwd_x10       = wire_rd_u16(pl + 0);
        s_amp.st.out_fwd_x10      = wire_rd_u16(pl + 2);
        s_amp.st.out_rev_x10      = wire_rd_u16(pl + 4);
        s_amp.st.out_fwd_peak_x10 = wire_rd_u16(pl + 8);
        uint16_t gamma_10k        = wire_rd_u16(pl + 20);
        if (s_amp.st.out_fwd_x10 == 0U) {
            s_amp.st.swr_x100 = 100U;
        } else if (gamma_10k >= 8000U) {
            s_amp.st.swr_x100 = 999U;
        } else {
            uint32_t swr = ((10000U + (uint32_t)gamma_10k) * 100U) / (10000U - (uint32_t)gamma_10k);
            if (swr < 100U) swr = 100U;
            if (swr > 999U) swr = 999U;
            s_amp.st.swr_x100 = (uint16_t)swr;
        }
        s_amp.st.rf_seq++;
        notify_amp_state();
    } else if (type == SL_MSG_BACKEND_STATE && plen >= 26U) {
        uint16_t flags = wire_rd_u16(pl);
        bool changed = false;
        if (flags & 0x0001U) {
            uint16_t prev_v        = s_amp.st.psu_volts_x10;
            uint16_t new_v         = wire_rd_u16(pl + 5);
            s_amp.st.psu_amps_x10  = wire_rd_u16(pl + 3);
            s_amp.st.psu_volts_x10 = new_v;
            changed = true;
            if (s_amp.st.state == AMP_STATE_QUIESCENT) {
                if (new_v < AMP_WAKE_PSU_LOW_X10) {
                    s_amp.quiescent_psu_low   = true;
                    s_amp.wake_psu_sync_armed = false;
                } else if (new_v >= AMP_WAKE_PSU_VOLTS_X10 &&
                           !(flags & 0x0002U) &&
                           !s_amp.wake_sync_active &&
                           !s_amp.wake_guard_active &&
                           !s_amp.wake_psu_sync_armed &&
                           (s_amp.quiescent_psu_low || new_v >= (uint16_t)(prev_v + 20U))) {
                    s_amp.wake_psu_sync_armed = true;
                    s_amp.wake_sync_active    = true;
                    s_amp.wake_sync_next_ms   = now_ms + amp_wake_sync_psu_ms();
                    s_amp.wake_sync_until_ms  = now_ms + AMP_WAKE_SYNC_WINDOW_MS;
                }
            }
        }
        if (flags & 0x0004U) {
            s_amp.st.temp_c_x10 = wire_rd_i16(pl + 13);
            changed = true;
        }
        if (flags & 0x0008U) {
            s_amp.st.fan_pct = pl[15];
            changed = true;
        }
        if (flags & 0x0020U) {
            s_amp.st.power_level = pl[19];
            changed = true;
        }
        if (flags & 0x0002U) {
            uint8_t tx_flags     = pl[11];
            uint8_t block_reason = pl[12];
            bool bypass    = ((tx_flags & 0x08U) != 0U);
            bool tx_en     = ((tx_flags & 0x02U) != 0U);
            bool quiescent = ((tx_flags & 0x10U) != 0U) || (block_reason == AMP_BLOCK_POWER_OFF);
            s_amp.tx_enabled_known = true;
            s_amp.last_tx_enabled  = tx_en;
            s_amp.quiescent_known  = true;
            s_amp.last_quiescent   = quiescent;
            s_amp.state_confirmed  = true;
            if (s_amp.st.block_reason != block_reason) {
                s_amp.st.block_reason = block_reason;
                changed = true;
            }
            amp_op_state_t next = quiescent ? AMP_STATE_QUIESCENT
                                            : (bypass ? AMP_STATE_STANDBY
                                                      : (tx_en ? AMP_STATE_OPERATE : AMP_STATE_WAIT));
            if (next != s_amp.st.state) {
                apply_op_state(next, now_ms, true);
                return;
            }
            amp_sync_power_limit();
            if (next != AMP_STATE_WAIT) {
                s_amp.wait_sync_active  = false;
                s_amp.wait_sync_retries = 0;
            } else if (!s_amp.wait_sync_active) {
                s_amp.wait_sync_active  = true;
                s_amp.wait_sync_next_ms = now_ms + amp_wait_sync_init_ms();
                s_amp.wait_sync_retries = 0;
            }
        }
        if (changed || recovered) {
            s_amp.st.state_seq++;
            notify_amp_state();
        }
    } else if (type == SL_MSG_BACKEND_EVENT) {
        bool changed = false;
        if (plen >= 18U) {
            uint16_t flags = wire_rd_u16(pl);
            if (flags & 0x0002U) { /* ControlLink v2 Event.PROTECTION */
                uint8_t  ftype = pl[15];
                uint16_t fval  = (ftype != AMP_FAULT_NONE) ? wire_rd_u16(pl + 16) : 0U;
                if (s_amp.st.fault_type != ftype || s_amp.st.fault_val_x10 != fval) {
                    s_amp.st.fault_type    = ftype;
                    s_amp.st.fault_val_x10 = fval;
                    changed = true;
                    if (ftype != AMP_FAULT_NONE) {
                        uint32_t next_ms = now_ms + amp_fault_sync_ms();
                        s_amp.fault_sync_next_ms = (next_ms == 0U) ? 1U : next_ms;
                        printf("[AMP] Protection fault=%u val=%u.%u\n",
                               (unsigned)ftype, (unsigned)(fval / 10U), (unsigned)(fval % 10U));
                        amp_sync_power_limit();
                    } else {
                        s_amp.fault_sync_next_ms = 0U;
                        printf("[AMP] Protection cleared\n");
                        if (s_amp.state_confirmed) {
                            amp_sync_power_limit();
                        }
                    }
                    fflush(stdout);
                }
            }
        } else {
            printf("[AMP] Truncated BACKEND_EVENT plen=%u\n", (unsigned)plen);
            fflush(stdout);
        }
        if (changed || recovered) {
            s_amp.st.state_seq++;
            notify_amp_state();
        }
    } else if (recovered) {
        notify_amp_state();
    }
}

void amp_client_tick(uint32_t now_ms)
{
    s_amp.last_now_ms = now_ms;
    if (s_amp.wake_guard_active && (int32_t)(now_ms - s_amp.wake_guard_until_ms) >= 0) {
        s_amp.wake_guard_active = false;
    }
    if (s_amp.remote_client_mode) {
        if (amp_has_any_rf(&s_amp.st)) {
            uint32_t fresh_ms = s_amp.st.fast_link ? AMP_REMOTE_RF_FRESH_SER_MS : AMP_REMOTE_RF_FRESH_WS_MS;
            bool tcp_zero_due = s_amp.remote_tcp_zero_pending &&
                                (s_amp.remote_fast_rf_ms == 0U ||
                                 (now_ms - s_amp.remote_fast_rf_ms) >= fresh_ms);
            bool rf_stale = ((now_ms - s_amp.last_rf_rx_ms) >= amp_rf_stale_ms());
            if (tcp_zero_due || rf_stale) {
                s_amp.remote_tcp_zero_pending = false;
                amp_zero_rf_fields();
                notify_amp_state();
            }
        } else {
            s_amp.remote_tcp_zero_pending = false;
        }
        return;
    }

    /* Serial session lifecycle: 350 ms magic+Snapshot until SETUP, then 2 s KeepAlive */
    if (amp_is_serial() && s_amp.ws_open) {
        if (s_amp.serial_hs_active) {
            if ((now_ms - s_amp.serial_hs_last_ms) >= AMP_SER_HS_RETRY_MS) {
                s_amp.serial_hs_last_ms = now_ms;
                (void)send_serial_handshake();
            }
            if (!s_amp.serial_startup_fail_notified &&
                s_amp.applied_pwr_lim == AMP_PWR_LIM_UNKNOWN &&
                (now_ms - s_amp.serial_hs_started_ms) >= AMP_SER_STARTUP_FAIL_MS) {
                s_amp.serial_startup_fail_notified = true;
                amp_client_on_ws_connect_fail(now_ms);
            }
        } else if ((now_ms - s_amp.last_tx_ms) >= AMP_SER_TX_EXPIRE_MS ||
                   (now_ms - s_amp.last_rx_ms) >= AMP_SER_RX_REHS_MS) {
            /* Session expired (>=14 s TX idle before 15 s CAT revert) or controller went silent */
            s_amp.serial_hs_active     = true;
            s_amp.serial_hs_started_ms = now_ms;
            s_amp.serial_hs_last_ms    = now_ms;
            s_amp.setup_received       = false;
            s_amp.settings_requested   = false;
            s_amp.settings_received    = false;
            s_amp.stream_configured    = false;
            (void)send_serial_handshake();
        } else if ((now_ms - s_amp.serial_ka_last_ms) >= AMP_SER_KEEPALIVE_MS) {
            s_amp.serial_ka_last_ms = now_ms;
            (void)send_sl_keepalive();
        }
    }

    /* Retry initial ControlLink bootstrap if a request/reply was lost */
    if (s_amp.ws_open && !s_amp.stream_configured && !s_amp.serial_hs_active &&
        (now_ms - s_amp.last_boot_tx_ms) >= amp_boot_retry_ms()) {
        s_amp.last_boot_tx_ms = now_ms;
        if (!s_amp.setup_received) {
            send_sl_command(SL_CMD_SNAPSHOT_REQ, 0, 0);
        } else if (!s_amp.settings_received) {
            send_sl_command(SL_CMD_SETTINGS_REQ, 0, 0);
        }
    }

    /* Re-query ControlLink snapshot if stuck in WAIT or awaiting post-reconnect tx_en */
    if (s_amp.ws_open && s_amp.stream_configured && s_amp.wait_sync_active &&
        (s_amp.st.state == AMP_STATE_WAIT ||
         (s_amp.st.state == AMP_STATE_OPERATE && !s_amp.tx_enabled_known)) &&
        (int32_t)(now_ms - s_amp.wait_sync_next_ms) >= 0) {
        if (send_sl_command(SL_CMD_SNAPSHOT_REQ, 0, 0)) {
            if (s_amp.wait_sync_retries < 255U) {
                s_amp.wait_sync_retries++;
            }
        }
        uint32_t next_delay = (s_amp.wait_sync_retries > AMP_WAIT_SYNC_FAST_MAX)
                                  ? amp_wait_sync_slow_ms()
                                  : amp_wait_sync_fast_ms();
        s_amp.wait_sync_next_ms = now_ms + next_delay;
    }

    /* Bounded snapshot re-sync after waking from QUIESCENT (screen wake or PSU energized) */
    if (s_amp.wake_sync_active) {
        if (!s_amp.ws_open || s_amp.st.state != AMP_STATE_QUIESCENT ||
            (int32_t)(now_ms - s_amp.wake_sync_until_ms) >= 0) {
            s_amp.wake_sync_active = false;
        } else if (s_amp.stream_configured &&
                   (int32_t)(now_ms - s_amp.wake_sync_next_ms) >= 0) {
            (void)send_sl_command(SL_CMD_SNAPSHOT_REQ, 0, 0);
            s_amp.wake_sync_next_ms = now_ms + amp_wake_sync_per_ms();
        }
    }

    /* Periodic snapshot re-sync while a protection fault is latched (recovers missed clear frames) */
    if (s_amp.ws_open && s_amp.stream_configured &&
        s_amp.st.fault_type != AMP_FAULT_NONE) {
        if (s_amp.fault_sync_next_ms == 0U) {
            uint32_t next_ms = now_ms + amp_fault_sync_ms();
            s_amp.fault_sync_next_ms = (next_ms == 0U) ? 1U : next_ms;
        } else if ((int32_t)(now_ms - s_amp.fault_sync_next_ms) >= 0) {
            (void)send_sl_command(SL_CMD_SNAPSHOT_REQ, 0, 0);
            uint32_t next_ms = now_ms + amp_fault_sync_ms();
            s_amp.fault_sync_next_ms = (next_ms == 0U) ? 1U : next_ms;
        }
    }

    if (s_amp.ws_open &&
        (!amp_is_serial() || s_amp.st.ws_connected || s_amp.st.state != AMP_STATE_OFFLINE) &&
        (now_ms - s_amp.last_rx_ms) > amp_silence_timeout_ms()) {
        s_amp.closing_from_watchdog = true;
        if (s_amp.ws_close) {
            s_amp.ws_close(s_amp.ws_close_ctx);
        } else {
            amp_client_on_ws_close(now_ms);
        }
        s_amp.closing_from_watchdog = false;
    }

    /* Zero stale RF watts if RF telemetry pauses during a link fade or reconnect */
    if (amp_has_any_rf(&s_amp.st) &&
        (!s_amp.ws_open || (now_ms - s_amp.last_rf_rx_ms) >= amp_rf_stale_ms())) {
        amp_zero_rf_fields();
        notify_amp_state();
    }

    /* Expire reconnect holdover grace -> genuine OFFLINE + 2x AMP: LOST flash */
    if (s_amp.grace_active && (int32_t)(now_ms - s_amp.grace_until_ms) >= 0) {
        s_amp.grace_active = false;
        if (s_amp.st.state != AMP_STATE_OFFLINE) {
            apply_op_state(AMP_STATE_OFFLINE, now_ms, false);
        }
    }

    if (s_amp.st.disconnect_flash_active &&
        (now_ms - s_amp.flash_last_ms) >= AMP_FLASH_PERIOD_MS) {
        s_amp.flash_last_ms = now_ms;
        if (s_amp.flash_steps_rem > 1U) {
            s_amp.flash_steps_rem--;
            s_amp.st.disconnect_flash_on = !s_amp.st.disconnect_flash_on;
        } else {
            s_amp.flash_steps_rem = 0;
            s_amp.st.disconnect_flash_active = false;
            s_amp.st.disconnect_flash_on = false;
        }
        notify_amp_state();
    }
}

bool amp_client_toggle_bypass(void)
{
    if (s_amp.st.fault_type != AMP_FAULT_NONE) return false;
    if (s_amp.remote_client_mode) {
        if (!s_amp.st.ws_connected || s_amp.st.state == AMP_STATE_OFFLINE || !s_amp.remote_ctrl_cb) return false;
        s_amp.remote_ctrl_cb(REMOTE_CTRL_AMP_BYPASS, s_amp.remote_ctrl_ctx);
        return true;
    }
    if (!s_amp.st.ws_connected || s_amp.st.state == AMP_STATE_OFFLINE) return false;
    if (s_amp.st.state == AMP_STATE_QUIESCENT) {
        if (s_amp.wake_guard_active &&
            (int32_t)(s_amp.last_now_ms - s_amp.wake_guard_until_ms) < 0) {
            return false;
        }
        if (s_amp.wake_cb && s_amp.wake_cb(s_amp.wake_ctx)) {
            s_amp.wake_sync_active   = true;
            s_amp.wake_sync_next_ms  = s_amp.last_now_ms + amp_wake_sync_init_ms();
            s_amp.wake_sync_until_ms = s_amp.last_now_ms + AMP_WAKE_SYNC_WINDOW_MS;
            return true;
        }
        if (amp_is_serial() && send_sl_command(SL_CMD_BYPASS_TOGGLE, 0, 0)) {
            s_amp.wake_sync_active   = true;
            s_amp.wake_sync_next_ms  = s_amp.last_now_ms + amp_wake_sync_init_ms();
            s_amp.wake_sync_until_ms = s_amp.last_now_ms + AMP_WAKE_SYNC_WINDOW_MS;
            return true;
        }
        return false;
    }
    return send_sl_command(SL_CMD_BYPASS_TOGGLE, 0, 0);
}

bool amp_client_power_off(void)
{
    if (s_amp.remote_client_mode) {
        if (!s_amp.st.ws_connected || s_amp.st.state == AMP_STATE_OFFLINE ||
            s_amp.st.state == AMP_STATE_QUIESCENT || !s_amp.remote_ctrl_cb) {
            return false;
        }
        s_amp.remote_ctrl_cb(REMOTE_CTRL_AMP_POWER_OFF, s_amp.remote_ctrl_ctx);
        return true;
    }
    if (!s_amp.st.ws_connected || s_amp.st.state == AMP_STATE_OFFLINE ||
        s_amp.st.state == AMP_STATE_QUIESCENT) {
        return false;
    }
    if (send_sl_command(SL_CMD_POWER_OFF, 0, 0)) {
        s_amp.wake_guard_active = true;
        s_amp.wake_guard_until_ms = s_amp.last_now_ms + 2000U;
        return true;
    }
    return false;
}

bool amp_client_toggle_power_level(void)
{
    if (s_amp.remote_client_mode) {
        if (!s_amp.st.ws_connected || s_amp.st.state == AMP_STATE_OFFLINE ||
            s_amp.st.state == AMP_STATE_QUIESCENT || !s_amp.remote_ctrl_cb) {
            return false;
        }
        s_amp.remote_ctrl_cb(REMOTE_CTRL_AMP_PWR_LVL, s_amp.remote_ctrl_ctx);
        return true;
    }
    if (!s_amp.st.ws_connected || s_amp.st.state == AMP_STATE_OFFLINE ||
        s_amp.st.state == AMP_STATE_QUIESCENT) {
        return false;
    }
    return send_sl_command(SL_CMD_PWR_LVL_TOGGLE, 0, 0);
}

void amp_client_set_remote_client_mode(bool enable)
{
    if (s_amp.remote_client_mode == enable) return;
    s_amp.remote_client_mode      = enable;
    s_amp.remote_fast_rf_ms       = 0;
    s_amp.remote_tcp_zero_pending = false;
    s_amp.last_rf_rx_ms           = 0;
    s_amp.wait_sync_active    = false;
    s_amp.wait_sync_retries   = 0;
    s_amp.wake_sync_active    = false;
    s_amp.quiescent_psu_low   = false;
    s_amp.wake_psu_sync_armed = false;
    s_amp.fault_sync_next_ms  = 0U;
    s_amp.state_confirmed     = false;
    s_amp.applied_pwr_lim     = AMP_PWR_LIM_UNKNOWN;
    if (enable) {
        memset(&s_amp.st, 0, sizeof(s_amp.st));
        s_amp.st.state = AMP_STATE_OFFLINE;
        s_amp.st.swr_x100 = 100U;
        s_amp.st.rf_seq++;
        s_amp.st.state_seq++;
        notify_amp_state();
    }
}

void amp_client_set_remote_ctrl_cb(amp_remote_ctrl_fn_t cb, void *ctx)
{
    s_amp.remote_ctrl_cb  = cb;
    s_amp.remote_ctrl_ctx = ctx;
}

void amp_client_apply_remote_state(const amp_status_t *remote_st, uint32_t now_ms)
{
    if (!remote_st || !s_amp.remote_client_mode) return;
    s_amp.last_now_ms = now_ms;

    uint32_t prev_rf_seq    = s_amp.st.rf_seq;
    uint32_t prev_state_seq = s_amp.st.state_seq;
    uint32_t fresh_ms = (remote_st->fast_link || s_amp.st.fast_link)
                            ? AMP_REMOTE_RF_FRESH_SER_MS
                            : AMP_REMOTE_RF_FRESH_WS_MS;
    bool fast_rf_fresh = (remote_st->state == AMP_STATE_OPERATE) &&
                         (s_amp.st.state == AMP_STATE_OPERATE) &&
                         (s_amp.remote_fast_rf_ms != 0U) &&
                         ((now_ms - s_amp.remote_fast_rf_ms) < fresh_ms);

    if (fast_rf_fresh) {
        bool incoming_zero = !amp_has_live_rf(remote_st);
        uint16_t keep_in  = s_amp.st.in_fwd_x10;
        uint16_t keep_fwd = s_amp.st.out_fwd_x10;
        uint16_t keep_rev = s_amp.st.out_rev_x10;
        uint16_t keep_pk  = s_amp.st.out_fwd_peak_x10;
        uint16_t keep_swr = s_amp.st.swr_x100;
        s_amp.st = *remote_st;
        s_amp.st.in_fwd_x10       = keep_in;
        s_amp.st.out_fwd_x10      = keep_fwd;
        s_amp.st.out_rev_x10      = keep_rev;
        s_amp.st.out_fwd_peak_x10 = keep_pk;
        s_amp.st.swr_x100         = keep_swr;
        s_amp.st.rf_seq           = prev_rf_seq;
        s_amp.remote_tcp_zero_pending = (incoming_zero && amp_has_live_rf(&s_amp.st));
    } else {
        bool rf_changed = (remote_st->state != s_amp.st.state) ||
                          (remote_st->in_fwd_x10 != s_amp.st.in_fwd_x10) ||
                          (remote_st->out_fwd_x10 != s_amp.st.out_fwd_x10) ||
                          (remote_st->out_rev_x10 != s_amp.st.out_rev_x10) ||
                          (remote_st->out_fwd_peak_x10 != s_amp.st.out_fwd_peak_x10) ||
                          (remote_st->swr_x100 != s_amp.st.swr_x100);
        if (remote_st->state != AMP_STATE_OPERATE) {
            s_amp.remote_fast_rf_ms = 0;
        }
        s_amp.remote_tcp_zero_pending = false;
        s_amp.st = *remote_st;
        s_amp.st.rf_seq = rf_changed ? (prev_rf_seq + 1U) : prev_rf_seq;
        if (amp_has_live_rf(&s_amp.st)) {
            s_amp.last_rf_rx_ms = now_ms;
        }
    }
    s_amp.st.state_seq = prev_state_seq + 1U;
    notify_amp_state();
}

void amp_client_apply_remote_rf(uint16_t in_fwd_x10, uint16_t out_fwd_x10,
                                uint16_t out_rev_x10, uint16_t out_fwd_peak_x10,
                                uint16_t swr_x100, uint32_t now_ms)
{
    if (!s_amp.remote_client_mode) return;
    s_amp.last_now_ms             = now_ms;
    s_amp.last_rf_rx_ms           = now_ms;
    s_amp.remote_fast_rf_ms       = (now_ms == 0U) ? 1U : now_ms;
    s_amp.remote_tcp_zero_pending = false;
    s_amp.st.in_fwd_x10           = in_fwd_x10;
    s_amp.st.out_fwd_x10          = out_fwd_x10;
    s_amp.st.out_rev_x10          = out_rev_x10;
    s_amp.st.out_fwd_peak_x10     = out_fwd_peak_x10;
    s_amp.st.swr_x100             = swr_x100;
    s_amp.st.rf_seq++;
    notify_amp_state();
}

const amp_status_t *amp_client_get_status(void)
{
    return &s_amp.st;
}

bool amp_client_is_standby_allowed(void)
{
    const panel_cfg_t *cfg = btn_store_get_cfg();
    if (!cfg->amp.enabled) return true;
    if (!s_amp.st.ws_connected || s_amp.wake_sync_active || s_amp.st.fault_type != AMP_FAULT_NONE) {
        return false;
    }
    return (s_amp.st.state == AMP_STATE_STANDBY || s_amp.st.state == AMP_STATE_QUIESCENT);
}
