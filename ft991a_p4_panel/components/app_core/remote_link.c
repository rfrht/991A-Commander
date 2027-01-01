#if !defined(ESP_PLATFORM) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "remote_link.h"
#include "audio_bridge.h"
#include "wire_le.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

#if defined(HAVE_OPUS)
#include <opus.h>
#endif

#if defined(__linux__) || defined(__unix__)
#include <pthread.h>
typedef pthread_mutex_t rl_mutex_t;
#define RL_MUTEX_INIT(m)   pthread_mutex_init(&(m), NULL)
#define RL_LOCK(m)         pthread_mutex_lock(&(m))
#define RL_UNLOCK(m)       pthread_mutex_unlock(&(m))
#elif defined(ESP_PLATFORM)
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
typedef struct {
    StaticSemaphore_t buf;
    SemaphoreHandle_t h;
} rl_mutex_t;
#define RL_MUTEX_INIT(m)   do { (m).h = xSemaphoreCreateMutexStatic(&(m).buf); } while (0)
#define RL_LOCK(m)         do { if ((m).h) xSemaphoreTake((m).h, portMAX_DELAY); } while (0)
#define RL_UNLOCK(m)       do { if ((m).h) xSemaphoreGive((m).h); } while (0)
#define RL_EXT_BSS         EXT_RAM_BSS_ATTR
#else
typedef int rl_mutex_t;
#define RL_MUTEX_INIT(m)   ((void)(m))
#define RL_LOCK(m)         ((void)(m))
#define RL_UNLOCK(m)       ((void)(m))
#endif

#ifndef RL_EXT_BSS
#define RL_EXT_BSS
#endif

#define RL_MAGIC0           0x46U /* 'F' */
#define RL_MAGIC1           0x39U /* '9' */
#define RL_PROTO_VER        1U

#define RL_TCP_HDR_SZ       8U
#define RL_UDP_HDR_SZ       12U
#define RL_MAX_TCP_PAYLOAD  512U
#define RL_MAX_UDP_PAYLOAD  1024U

#define RL_TCP_HELLO        1U
#define RL_TCP_WELCOME      2U
#define RL_TCP_CAT_CMD      3U
#define RL_TCP_RIG_STATE    4U
#define RL_TCP_CTRL         5U
#define RL_TCP_DISCONNECT   6U
#define RL_TCP_CAT_RX       7U
#define RL_TCP_AMP_STATE    8U
#define RL_TCP_SCOPE_CFG    9U

#define RL_UDP_HB_PING      10U
#define RL_UDP_HB_PONG      11U
#define RL_UDP_AUDIO_PCM16  12U
#define RL_UDP_AUDIO_OPUS   13U
#define RL_UDP_AUDIO_ADPCM  14U
#define RL_UDP_FAST_METER   15U
#define RL_UDP_AMP_RF       16U
#define RL_UDP_SCOPE_ROW    17U

#define RL_CAP_PCM16        (1U << 0)
#define RL_CAP_OPUS         (1U << 1)
#define RL_CAP_ADPCM        (1U << 2)

#define RL_AUDIO_RATE_HZ    16000U
#define RL_LAN_FRAME_SMPS   160U  /* 10 ms @ 16 kHz */
#define RL_WAN_FRAME_SMPS   320U  /* 20 ms @ 16 kHz */
#define RL_AUDIO_RING_SMPS  4096U
#define RL_AUDIO_RING_MASK  (RL_AUDIO_RING_SMPS - 1U)

#define RL_HB_LAN_MS        200U
#define RL_HB_WAN_MS        500U
#define RL_RECONNECT_MS     2000U
#define RL_METER_LAN_MS     20U
#define RL_METER_WAN_MS     80U
#define RL_STATE_MIN_MS     60U
#define RL_STATE_KEEPALIVE_MS 1000U
#define RL_RIG_WIRE_SZ      104U
#define RL_AMP_WIRE_SZ      28U
#define RL_SCOPE_CFG_WIRE_SZ 32U
#define RL_SCOPE_HI_MS      66U   /* ~15 fps */
#define RL_SCOPE_ECO_MS     100U  /* ~10 fps */
#define RL_HELLO_TMO_MS     3000U
#define RL_TX_AUD_IDLE_MS   600U
#if defined(ESP_PLATFORM)
#define RL_MAX_SRV_CLIENTS  4
#else
#define RL_MAX_SRV_CLIENTS  8
#endif

static const int8_t k_ima_idx_tbl[16] = {
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8
};
static const int16_t k_ima_step_tbl[89] = {
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31,
    34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143,
    157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544,
    598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878,
    2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894,
    6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818,
    18500, 20350, 22385, 24623, 27086, 29794, 32767
};

typedef struct {
    int16_t pred;
    int8_t  idx;
} ima_state_t;

static size_t ima_encode_block(ima_state_t *st, const int16_t *pcm, size_t n_smps, uint8_t *out)
{
    wire_wr_u16(out, (uint16_t)st->pred);
    out[2] = (uint8_t)st->idx;
    out[3] = 0;

    int pred = st->pred;
    int idx  = st->idx;
    size_t pos = 4U;

    for (size_t i = 0; i < n_smps; i++) {
        int step = k_ima_step_tbl[idx];
        int diff = (int)pcm[i] - pred;
        int code = 0;
        if (diff < 0) { code = 8; diff = -diff; }
        int vpdiff = step >> 3;
        if (diff >= step)      { code |= 4; diff -= step;      vpdiff += step; }
        if (diff >= (step>>1)) { code |= 2; diff -= (step>>1); vpdiff += (step>>1); }
        if (diff >= (step>>2)) { code |= 1;                    vpdiff += (step>>2); }
        pred += (code & 8) ? -vpdiff : vpdiff;
        if (pred > 32767) pred = 32767;
        else if (pred < -32768) pred = -32768;
        idx += k_ima_idx_tbl[code];
        if (idx < 0) idx = 0;
        else if (idx > 88) idx = 88;

        if ((i & 1U) == 0U) {
            out[pos] = (uint8_t)(code & 0x0FU);
        } else {
            out[pos++] |= (uint8_t)((code & 0x0FU) << 4);
        }
    }
    if (n_smps & 1U) pos++;
    st->pred = (int16_t)pred;
    st->idx  = (int8_t)idx;
    return pos;
}

static size_t ima_decode_block(const uint8_t *in, size_t in_len, int16_t *pcm_out, size_t max_smps)
{
    if (in_len < 4U) return 0;
    int pred = wire_rd_i16(in);
    int idx  = (int)in[2];
    if (idx < 0) idx = 0;
    if (idx > 88) idx = 88;

    size_t n_smps = (in_len - 4U) * 2U;
    if (n_smps > max_smps) n_smps = max_smps;

    for (size_t i = 0; i < n_smps; i++) {
        uint8_t b = in[4U + (i >> 1)];
        int code = (i & 1U) ? ((b >> 4) & 0x0FU) : (b & 0x0FU);
        int step = k_ima_step_tbl[idx];
        int vpdiff = step >> 3;
        if (code & 4) vpdiff += step;
        if (code & 2) vpdiff += (step >> 1);
        if (code & 1) vpdiff += (step >> 2);
        pred += (code & 8) ? -vpdiff : vpdiff;
        if (pred > 32767) pred = 32767;
        else if (pred < -32768) pred = -32768;
        idx += k_ima_idx_tbl[code];
        if (idx < 0) idx = 0;
        else if (idx > 88) idx = 88;
        pcm_out[i] = (int16_t)pred;
    }
    return n_smps;
}

typedef struct {
    bool     seq_valid;
    uint16_t last_seq;
    uint32_t ok_win;
    uint32_t lost_win;
    uint16_t loss_pct_x10;
} rl_udp_loss_t;

typedef struct {
    bool    pending;
    uint8_t rm0_raw;
    uint8_t rm0_peak_raw;
    uint8_t po_raw;
    uint8_t swr_raw;
    uint8_t alc_raw;
    uint8_t po_peak_raw;
    uint8_t alc_peak_raw;
    uint8_t flags;
    uint8_t rx_mask;
} rl_meter_acc_t;

typedef struct {
    bool     pending;
    bool     has_tail;
    uint16_t in_fwd_x10;
    uint16_t out_fwd_x10;
    uint16_t out_rev_x10;
    uint16_t out_fwd_peak_x10;
    uint16_t swr_x100;
    uint16_t tail_in_fwd_x10;
    uint16_t tail_out_fwd_x10;
    uint16_t tail_out_rev_x10;
    uint16_t tail_out_fwd_peak_x10;
    uint16_t tail_swr_x100;
} rl_amp_rf_acc_t;

typedef struct {
    int                tcp_fd;
    bool               welcomed;
    uint32_t           session_id;
    remote_profile_t   profile;
    remote_codec_t     codec;
    bool               has_audio;
    char               peer_ip[40];
    struct sockaddr_in peer_udp;
    bool               peer_udp_valid;

    uint16_t           tcp_tx_seq;
    uint16_t           udp_tx_seq;
    uint32_t           connected_since_ms;
    uint32_t           last_rx_ms;
    uint32_t           last_meter_tx_ms;
    uint32_t           last_amp_rf_tx_ms;
    uint32_t           last_scope_tx_ms;
    uint32_t           last_scope_seq;
    rl_meter_acc_t     meter_acc;
    rl_amp_rf_acc_t    amp_rf_acc;

    rl_udp_loss_t      udp_loss;

    bool               analog_meter_active;
    bool               qrm_console_active;
    remote_scope_cfg_t scope_cfg;

    uint8_t            tcp_rx_buf[RL_TCP_HDR_SZ + RL_MAX_TCP_PAYLOAD];
    size_t             tcp_rx_len;
} rl_srv_client_t;

static struct {
    bool               inited;
    panel_remote_cfg_t cfg;
    remote_status_t    st;

    remote_cat_rx_cb_t cat_rx_cb;
    void              *cat_ctx;
    remote_status_cb_t status_cb;
    void              *status_ctx;
    remote_scope_hw_cb_t scope_hw_cb;
    void              *scope_hw_ctx;
    bool               local_sdr_present;
    volatile bool      rig_online;

    /* Rig & Amp proxy rate limiting / deduplication */
    uint32_t           last_amp_state_tx_ms;
    uint32_t           last_amp_rf_seq;
    bool               amp_state_dirty;
    int                last_amp_sent_state;
    uint8_t            last_amp_sent_pwr;
    bool               last_amp_sent_flash;
    bool               last_amp_sent_ws_conn;
    bool               last_amp_sent_fast_link;
    uint8_t            last_amp_sent_fault;
    uint8_t            last_amp_sent_block;
    uint16_t           last_amp_sent_fval;
    uint8_t            last_rig_wire[RL_RIG_WIRE_SZ];
    bool               last_rig_wire_valid;

    /* Server-side multi-client slots (multi-client RX audio + exclusive TX mic lock) */
    rl_srv_client_t    srv[RL_MAX_SRV_CLIENTS];
    volatile int       srv_audio_cnt;
    int                srv_opus_cnt;
    int                tx_owner_slot;
    uint32_t           tx_owner_set_ms;
    int                tx_audio_owner_slot;
    uint32_t           tx_audio_owner_set_ms;
    uint32_t           tx_audio_last_udp_ms;
    bool               tx_audio_owner_by_cat;
    int                last_opus_dec_slot;
    volatile bool      srv_tx_bridge_on;
    int                srv_tx_bridge_owner;
    bool               srv_prev_tx;
    uint32_t           next_session_seed;
    uint16_t           srv_wan_stage_pos;
    int16_t            srv_wan_stage[RL_WAN_FRAME_SMPS];

    /* Server-side ref-counted modal/hardware state */
    bool               srv_am_active;
    bool               srv_qrm_active;
    bool               srv_scope_active;
    int                srv_scope_hw_owner;
    remote_scope_cfg_t srv_scope_hw_cfg;
    uint32_t           srv_scope_seq;
    bool               srv_scope_snap_valid;

    /* Shared sockets + CLIENT-role connection state */
    int                tcp_listen_fd;
    int                tcp_fd;
    bool               tcp_connecting;
    int                udp_fd;
    struct sockaddr_in peer_udp;
    bool               peer_udp_valid;
    struct in_addr     resolved_addr;
    bool               resolved_valid;

    uint32_t           session_id;
    uint16_t           tcp_tx_seq;
    uint16_t           udp_tx_seq;
    uint32_t           connected_since_ms;
    uint32_t           last_rx_ms;
    uint32_t           last_hb_tx_ms;
    uint32_t           last_reconnect_ms;
    uint32_t           last_state_tx_ms;
    uint32_t           last_stats_ms;
    uint32_t           last_status_push_ms;
    uint32_t           last_tick_ms;
    uint32_t           cli_tx_intent_until_ms;
    uint32_t           cli_tx_owner_sid;
    uint32_t           cli_tx_ctrl_owner_sid;
    volatile bool      cli_tx_gate_open;

    uint8_t            tcp_rx_buf[RL_TCP_HDR_SZ + RL_MAX_TCP_PAYLOAD];
    size_t             tcp_rx_len;

    rl_udp_loss_t      udp_loss;
    uint32_t           last_audio_rx_ms;
    float              jitter_est_ms;
    float              rtt_est_ms;
    uint32_t           bytes_rx_win;
    uint32_t           bytes_tx_win;

    rl_mutex_t         aud_lock;
    uint32_t           aud_wr;
    uint32_t           aud_rd;
    int32_t            decim_acc;
    uint8_t            decim_cnt;
    int16_t            upsample_prev;
    ima_state_t        ima_enc;
#if defined(HAVE_OPUS)
    OpusEncoder       *opus_enc;
    OpusDecoder       *opus_dec;
#endif

    /* Scratch buffers kept off the task stack for ESP32-P4 FreeRTOS safety */
    uint8_t            tcp_tx_buf[RL_TCP_HDR_SZ + RL_MAX_TCP_PAYLOAD];
    uint8_t            udp_tx_buf[RL_UDP_HDR_SZ + RL_MAX_UDP_PAYLOAD];
    uint8_t            udp_rx_buf[RL_UDP_HDR_SZ + RL_MAX_UDP_PAYLOAD];
    int16_t            audio_mono_tmp[RL_WAN_FRAME_SMPS];
} s_rl;

/* Large scope & audio buffers placed in PSRAM on ESP32-P4 to preserve internal SRAM */
static RL_EXT_BSS scope_spectrum_t     s_srv_scope_snap;
static RL_EXT_BSS remote_scope_frame_t s_cli_scope_frame;
static RL_EXT_BSS int16_t              s_aud_ring[RL_AUDIO_RING_SMPS];
static RL_EXT_BSS int16_t              s_audio_out48_tmp[RL_WAN_FRAME_SMPS * 3U * 2U];
static RL_EXT_BSS uint8_t              s_bridge_pcm_tmp[RL_WAN_FRAME_SMPS * 2U];
static RL_EXT_BSS uint8_t              s_scope_levels_tmp[SCOPE_DISP_W];
static RL_EXT_BSS uint8_t              s_scope_valid_tmp[SCOPE_DISP_W];
static RL_EXT_BSS uint8_t              s_scope_pl_tmp[12U + SCOPE_DISP_W];

static bool rl_udp_loss_track(rl_udp_loss_t *u, uint16_t seq, uint16_t *out_missed)
{
    uint16_t missed = 0;
    if (u->seq_valid) {
        uint16_t diff = (uint16_t)(seq - u->last_seq);
        if (diff == 0 || diff > 32768U) {
            return false;
        }
        if (diff > 1U) {
            missed = (uint16_t)(diff - 1U);
            if (missed > 10U) missed = 10U;
            u->lost_win += missed;
        }
    }
    u->seq_valid = true;
    u->last_seq  = seq;
    u->ok_win++;
    if (out_missed) *out_missed = missed;
    return true;
}

static uint16_t rl_udp_loss_rollup(rl_udp_loss_t *u)
{
    uint32_t tot = u->ok_win + u->lost_win;
    if (tot > 0U) {
        uint32_t l10 = (u->lost_win * 1000U) / tot;
        if (l10 > 1000U) l10 = 1000U;
        u->loss_pct_x10 = (uint16_t)l10;
    } else {
        u->loss_pct_x10 = 0U;
    }
    u->ok_win   = 0;
    u->lost_win = 0;
    return u->loss_pct_x10;
}

static void set_nonblock(int fd)
{
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        (void)fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
}

static void set_tcp_opts(int fd)
{
    int one = 1;
    (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    (void)setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
}

static void notify_status(void)
{
    if (s_rl.status_cb) {
        s_rl.status_cb(&s_rl.st, s_rl.status_ctx);
    }
}

static void audio_ring_reset(void)
{
    RL_LOCK(s_rl.aud_lock);
    s_rl.aud_wr = 0;
    s_rl.aud_rd = 0;
    s_rl.decim_acc = 0;
    s_rl.decim_cnt = 0;
    s_rl.upsample_prev = 0;
    s_rl.ima_enc.pred = 0;
    s_rl.ima_enc.idx  = 0;
    s_rl.srv_wan_stage_pos = 0U;
    RL_UNLOCK(s_rl.aud_lock);
}

static void update_cli_tx_gate(uint32_t now_ms)
{
    if (s_rl.cfg.role != REMOTE_ROLE_CLIENT) {
        s_rl.cli_tx_gate_open = false;
        return;
    }
    const cat_rig_state_t *rig = cat_engine_get_state();
    bool intent = (s_rl.cli_tx_intent_until_ms != 0U) &&
                  ((int32_t)(now_ms - s_rl.cli_tx_intent_until_ms) < 0);
    if (!intent) s_rl.cli_tx_intent_until_ms = 0U;
    bool other_owns = (s_rl.cli_tx_owner_sid != 0U && s_rl.cli_tx_owner_sid != s_rl.session_id);
    bool rig_tx_mic = (rig && rig->is_tx && !rig->dvs_in_tx);
    bool rig_vox    = (rig && rig->vox_on);
    bool open = s_rl.st.connected && s_rl.rig_online && !other_owns &&
                !s_rl.cfg.no_audio && s_rl.st.codec != REMOTE_CODEC_NONE &&
                (intent || rig_tx_mic || rig_vox);
    if (open != s_rl.cli_tx_gate_open) {
        s_rl.cli_tx_gate_open = open;
        if (!open) audio_ring_reset();
    }
}

static void update_rig_online(bool online)
{
    if (s_rl.rig_online == online) return;
    s_rl.rig_online = online;
    if (!online) {
        s_rl.cli_tx_intent_until_ms = 0U;
        s_rl.cli_tx_owner_sid = 0U;
        s_rl.cli_tx_ctrl_owner_sid = 0U;
        s_rl.cli_tx_gate_open = false;
        s_rl.tx_audio_owner_slot = -1;
        s_rl.tx_audio_owner_by_cat = false;
        s_rl.srv_tx_bridge_on = false;
        s_rl.srv_tx_bridge_owner = -1;
    }
    audio_ring_reset();
    audio_bridge_reset();
    s_rl.last_audio_rx_ms = 0;
    s_rl.jitter_est_ms = 0.0f;
    s_rl.st.jitter_ms = 0;
}

static void codecs_destroy(void)
{
#if defined(HAVE_OPUS)
    if (s_rl.opus_enc) { opus_encoder_destroy(s_rl.opus_enc); s_rl.opus_enc = NULL; }
    if (s_rl.opus_dec) { opus_decoder_destroy(s_rl.opus_dec); s_rl.opus_dec = NULL; }
#endif
}

static bool srv_opus_acquire(void)
{
#if defined(HAVE_OPUS)
    if (s_rl.opus_enc && s_rl.opus_dec) {
        s_rl.srv_opus_cnt++;
        return true;
    }
    codecs_destroy();
    int err = 0;
    s_rl.opus_enc = opus_encoder_create((opus_int32)RL_AUDIO_RATE_HZ, 1, OPUS_APPLICATION_VOIP, &err);
    if (err != OPUS_OK || !s_rl.opus_enc) {
        s_rl.opus_enc = NULL;
        return false;
    }
    (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_BITRATE(20000));
#if defined(__arm__) && !defined(__ARM_NEON)
    (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_COMPLEXITY(1));
#else
    (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_COMPLEXITY(4));
#endif
    (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_INBAND_FEC(1));
    (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_PACKET_LOSS_PERC(5));

    s_rl.opus_dec = opus_decoder_create((opus_int32)RL_AUDIO_RATE_HZ, 1, &err);
    if (err != OPUS_OK || !s_rl.opus_dec) {
        opus_encoder_destroy(s_rl.opus_enc);
        s_rl.opus_enc = NULL;
        s_rl.opus_dec = NULL;
        return false;
    }
    s_rl.srv_opus_cnt = 1;
    s_rl.last_opus_dec_slot = -1;
    return true;
#else
    return false;
#endif
}

static void srv_opus_release(void)
{
    if (s_rl.srv_opus_cnt > 0) {
        s_rl.srv_opus_cnt--;
    }
    if (s_rl.srv_opus_cnt <= 0) {
        s_rl.srv_opus_cnt = 0;
        s_rl.last_opus_dec_slot = -1;
        codecs_destroy();
    }
}

static void codecs_init_for_codec(remote_codec_t *codec)
{
    codecs_destroy();
    s_rl.ima_enc.pred = 0;
    s_rl.ima_enc.idx  = 0;
    if (!codec || *codec == REMOTE_CODEC_NONE) return;
#if defined(HAVE_OPUS)
    if (*codec == REMOTE_CODEC_OPUS) {
        int err = 0;
        s_rl.opus_enc = opus_encoder_create((opus_int32)RL_AUDIO_RATE_HZ, 1, OPUS_APPLICATION_VOIP, &err);
        if (err != OPUS_OK || !s_rl.opus_enc) {
            s_rl.opus_enc = NULL;
            *codec = REMOTE_CODEC_ADPCM;
            return;
        }
        (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_BITRATE(20000));
#if defined(__arm__) && !defined(__ARM_NEON)
        (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_COMPLEXITY(1));
#else
        (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_COMPLEXITY(4));
#endif
        (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_INBAND_FEC(1));
        (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_PACKET_LOSS_PERC(5));

        s_rl.opus_dec = opus_decoder_create((opus_int32)RL_AUDIO_RATE_HZ, 1, &err);
        if (err != OPUS_OK || !s_rl.opus_dec) {
            opus_encoder_destroy(s_rl.opus_enc);
            s_rl.opus_enc = NULL;
            s_rl.opus_dec = NULL;
            *codec = REMOTE_CODEC_ADPCM;
        }
    }
#endif
}

static remote_codec_t negotiate_codec(remote_profile_t prof, uint8_t peer_caps)
{
    if (s_rl.cfg.no_audio || peer_caps == 0U) {
        return REMOTE_CODEC_NONE;
    }
    if (prof == REMOTE_PROF_LAN && (peer_caps & RL_CAP_PCM16)) {
        return REMOTE_CODEC_PCM16;
    }
#if defined(HAVE_OPUS)
    if (peer_caps & RL_CAP_OPUS) {
        return REMOTE_CODEC_OPUS;
    }
#endif
    return REMOTE_CODEC_ADPCM;
}

static uint8_t local_codec_caps(void)
{
    if (s_rl.cfg.no_audio) {
        return 0U;
    }
    uint8_t c = RL_CAP_PCM16 | RL_CAP_ADPCM;
#if defined(HAVE_OPUS)
    c |= RL_CAP_OPUS;
#endif
    return c;
}

static uint32_t timeout_ms_for_profile(remote_profile_t prof)
{
    uint16_t sec = (prof == REMOTE_PROF_WAN)
                       ? s_rl.cfg.wan_timeout_sec
                       : s_rl.cfg.lan_timeout_sec;
    if (sec < 1U)  sec = 1U;
    if (sec > 60U) sec = 60U;
    return (uint32_t)sec * 1000U;
}

static uint32_t active_timeout_ms(void)
{
    return timeout_ms_for_profile(s_rl.cfg.profile);
}

static void recompute_quality(void)
{
    if (s_rl.cfg.role == REMOTE_ROLE_LOCAL) {
        s_rl.st.quality = REMOTE_QUAL_GRAY;
        return;
    }
    if (!s_rl.st.connected) {
        s_rl.st.quality = (s_rl.cfg.role == REMOTE_ROLE_CLIENT)
                              ? REMOTE_QUAL_RED
                              : REMOTE_QUAL_GRAY;
        return;
    }

    uint16_t rtt = s_rl.st.rtt_ms;
    uint16_t jit = s_rl.st.jitter_ms;
    uint16_t los = s_rl.st.loss_pct_x10;

    if (s_rl.st.profile == REMOTE_PROF_LAN) {
        if (rtt > 100U || los > 50U || jit > 40U)        s_rl.st.quality = REMOTE_QUAL_RED;
        else if (rtt >= 40U || los >= 10U || jit >= 15U) s_rl.st.quality = REMOTE_QUAL_YELLOW;
        else                                             s_rl.st.quality = REMOTE_QUAL_GREEN;
    } else {
        if (rtt > 250U || los > 50U || jit > 50U)         s_rl.st.quality = REMOTE_QUAL_RED;
        else if (rtt >= 120U || los >= 10U || jit >= 20U) s_rl.st.quality = REMOTE_QUAL_YELLOW;
        else                                              s_rl.st.quality = REMOTE_QUAL_GREEN;
    }
}

static void drop_client_session(void);
static void drop_server_client(int slot, bool allow_disarm);
static void srv_broadcast_amp_state_tcp(const amp_status_t *st, uint32_t now_ms);
static void srv_broadcast_rig_state_now(uint32_t now_ms);
static void srv_update_tx_bridge_state(const cat_rig_state_t *rig);

static bool tcp_send_raw(int fd, uint16_t *seq, uint8_t type, const uint8_t *pl, uint16_t plen)
{
    if (fd < 0 || plen > RL_MAX_TCP_PAYLOAD) return false;
    uint8_t *buf = s_rl.tcp_tx_buf;
    buf[0] = RL_MAGIC0;
    buf[1] = RL_MAGIC1;
    buf[2] = RL_PROTO_VER;
    buf[3] = type;
    uint16_t next_seq = seq ? (++(*seq)) : 0U;
    wire_wr_u16(buf + 4, next_seq);
    wire_wr_u16(buf + 6, plen);
    if (plen > 0 && pl) {
        memcpy(buf + RL_TCP_HDR_SZ, pl, plen);
    }
    size_t total = RL_TCP_HDR_SZ + (size_t)plen;
    size_t sent = 0;
    int retries = 0;

    while (sent < total) {
        ssize_t n = send(fd, buf + sent, total - sent, MSG_NOSIGNAL);
        if (n > 0) {
            sent += (size_t)n;
            s_rl.bytes_tx_win += (uint32_t)n;
            retries = 0;
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && ++retries <= 10) {
            fd_set wfds;
            FD_ZERO(&wfds);
            FD_SET(fd, &wfds);
            struct timeval tv = { 0, 2000 }; /* 2 ms wait */
            (void)select(fd + 1, NULL, &wfds, NULL, &tv);
            continue;
        }
        return false;
    }
    return true;
}

static bool cli_send_tcp(uint8_t type, const uint8_t *pl, uint16_t plen)
{
    if (s_rl.tcp_fd < 0) return false;
    if (!tcp_send_raw(s_rl.tcp_fd, &s_rl.tcp_tx_seq, type, pl, plen)) {
        if (type != RL_TCP_DISCONNECT) {
            drop_client_session();
        }
        return false;
    }
    return true;
}

static bool srv_send_tcp(int slot, uint8_t type, const uint8_t *pl, uint16_t plen)
{
    if (slot < 0 || slot >= RL_MAX_SRV_CLIENTS) return false;
    rl_srv_client_t *c = &s_rl.srv[slot];
    if (c->tcp_fd < 0) return false;
    if (!tcp_send_raw(c->tcp_fd, &c->tcp_tx_seq, type, pl, plen)) {
        if (type != RL_TCP_DISCONNECT) {
            drop_server_client(slot, true);
        }
        return false;
    }
    return true;
}

static bool srv_broadcast_tcp(uint8_t type, const uint8_t *pl, uint16_t plen)
{
    bool any_ok = false;
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        if (s_rl.srv[i].tcp_fd >= 0 && s_rl.srv[i].welcomed) {
            if (srv_send_tcp(i, type, pl, plen)) {
                any_ok = true;
            }
        }
    }
    return any_ok;
}

static void udp_send_raw(const struct sockaddr_in *dst, uint32_t sid, uint16_t *seq,
                         uint8_t type, const uint8_t *pl, uint16_t plen)
{
    if (s_rl.udp_fd < 0 || !dst || plen > RL_MAX_UDP_PAYLOAD) return;
    uint8_t *buf = s_rl.udp_tx_buf;
    buf[0] = RL_MAGIC0;
    buf[1] = RL_MAGIC1;
    buf[2] = RL_PROTO_VER;
    buf[3] = type;
    wire_wr_u32(buf + 4, sid);
    wire_wr_u16(buf + 8, seq ? (++(*seq)) : 0U);
    wire_wr_u16(buf + 10, plen);
    if (plen > 0 && pl) {
        memcpy(buf + RL_UDP_HDR_SZ, pl, plen);
    }
    size_t total = RL_UDP_HDR_SZ + (size_t)plen;
    ssize_t n = sendto(s_rl.udp_fd, buf, total, 0,
                       (const struct sockaddr *)dst, sizeof(*dst));
    if (n > 0) {
        s_rl.bytes_tx_win += (uint32_t)n;
    }
}

static void udp_send_client(uint8_t type, const uint8_t *pl, uint16_t plen)
{
    if (!s_rl.peer_udp_valid) return;
    udp_send_raw(&s_rl.peer_udp, s_rl.session_id, &s_rl.udp_tx_seq, type, pl, plen);
}

static void udp_send_slot(rl_srv_client_t *c, uint8_t type, const uint8_t *pl, uint16_t plen)
{
    if (!c || !c->welcomed || !c->peer_udp_valid) return;
    udp_send_raw(&c->peer_udp, c->session_id, &c->udp_tx_seq, type, pl, plen);
}

static void server_safety_disarm_if_tx(void)
{
    const cat_rig_state_t *rig = cat_engine_get_state();
    if (rig && (rig->is_tx || rig->dvs_active)) {
        cat_engine_dvs_stop();
        cat_engine_send_cmd("TX0;MX0;PB00;");
        s_rl.st.tx_disarm_cnt++;
    }
}

static int srv_welcomed_count(void)
{
    int cnt = 0;
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        if (s_rl.srv[i].tcp_fd >= 0 && s_rl.srv[i].welcomed) {
            cnt++;
        }
    }
    return cnt;
}

static bool srv_has_any_socket(void)
{
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        if (s_rl.srv[i].tcp_fd >= 0) return true;
    }
    return false;
}

static int find_srv_slot_by_sid(uint32_t sid)
{
    if (sid == 0U) return -1;
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        if (s_rl.srv[i].tcp_fd >= 0 && s_rl.srv[i].welcomed &&
            s_rl.srv[i].session_id == sid) {
            return i;
        }
    }
    return -1;
}

static uint32_t alloc_srv_session_id(uint32_t now_ms)
{
    for (int attempt = 0; attempt < 32; attempt++) {
        s_rl.next_session_seed++;
        uint32_t sid = ((now_ms ^ 0xA59911U) + (s_rl.next_session_seed * 0x01010101U)) | 1U;
        if (find_srv_slot_by_sid(sid) < 0) {
            return sid;
        }
    }
    return (now_ms ^ 0x5A9911U) | 1U;
}

static void srv_init_slots(void)
{
    memset(s_rl.srv, 0, sizeof(s_rl.srv));
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        s_rl.srv[i].tcp_fd = -1;
    }
    s_rl.srv_audio_cnt         = 0;
    s_rl.srv_opus_cnt          = 0;
    s_rl.tx_owner_slot         = -1;
    s_rl.tx_owner_set_ms       = 0;
    s_rl.tx_audio_owner_slot   = -1;
    s_rl.tx_audio_owner_set_ms = 0;
    s_rl.tx_audio_last_udp_ms  = 0;
    s_rl.tx_audio_owner_by_cat = false;
    s_rl.last_opus_dec_slot    = -1;
    s_rl.srv_tx_bridge_on      = false;
    s_rl.srv_tx_bridge_owner   = -1;
    s_rl.srv_prev_tx           = false;
    s_rl.srv_wan_stage_pos     = 0U;
    s_rl.srv_am_active         = false;
    s_rl.srv_qrm_active     = false;
    s_rl.srv_scope_active   = false;
    s_rl.srv_scope_hw_owner = -1;
    memset(&s_rl.srv_scope_hw_cfg, 0, sizeof(s_rl.srv_scope_hw_cfg));
}

static void srv_refresh_status(void)
{
    int cnt = 0;
    int aud_cnt = 0;
    int first = -1;
    int first_aud = -1;
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        if (s_rl.srv[i].tcp_fd >= 0 && s_rl.srv[i].welcomed) {
            if (first < 0) first = i;
            if (s_rl.srv[i].has_audio && s_rl.srv[i].codec != REMOTE_CODEC_NONE) {
                if (first_aud < 0) first_aud = i;
                aud_cnt++;
            }
            cnt++;
        }
    }

    s_rl.srv_audio_cnt = aud_cnt;
    s_rl.st.connected = (cnt > 0);
    if (cnt == 0) {
        s_rl.st.peer_ip[0]   = '\0';
        s_rl.st.codec        = REMOTE_CODEC_NONE;
        s_rl.st.profile      = s_rl.cfg.profile;
        s_rl.st.rtt_ms       = 0;
        s_rl.st.jitter_ms    = 0;
        s_rl.st.loss_pct_x10 = 0;
        s_rl.st.rx_kbps      = 0;
        s_rl.st.tx_kbps      = 0;
        s_rl.st.uptime_sec   = 0;
        s_rl.jitter_est_ms   = 0.0f;
        s_rl.rtt_est_ms      = 0.0f;
        s_rl.last_rig_wire_valid   = false;
        s_rl.last_amp_sent_state   = -1;
        s_rl.last_amp_sent_pwr     = 255U;
        s_rl.last_amp_sent_flash   = false;
        s_rl.last_amp_sent_ws_conn   = false;
        s_rl.last_amp_sent_fast_link = false;
        s_rl.last_amp_sent_fault     = 0U;
        s_rl.last_amp_sent_block   = 0U;
        s_rl.last_amp_sent_fval    = 0U;
        s_rl.amp_state_dirty       = false;
    } else {
        int pri = (s_rl.tx_audio_owner_slot >= 0 && s_rl.srv[s_rl.tx_audio_owner_slot].tcp_fd >= 0 &&
                   s_rl.srv[s_rl.tx_audio_owner_slot].welcomed)
                      ? s_rl.tx_audio_owner_slot : ((first_aud >= 0) ? first_aud : first);
        if (cnt == 1) {
            snprintf(s_rl.st.peer_ip, sizeof(s_rl.st.peer_ip), "%s", s_rl.srv[pri].peer_ip);
        } else {
            unsigned extra = (unsigned)(cnt - 1) & 0xFFU;
            snprintf(s_rl.st.peer_ip, sizeof(s_rl.st.peer_ip), "%.28s (+%u)",
                     s_rl.srv[pri].peer_ip, extra);
        }
        s_rl.st.codec = (first_aud >= 0) ? s_rl.srv[first_aud].codec : REMOTE_CODEC_NONE;
        s_rl.st.profile = s_rl.srv[pri].profile;
    }
    recompute_quality();
}

static void srv_sync_shared_modes(void)
{
    if (s_rl.cfg.role != REMOTE_ROLE_SERVER) return;

    bool want_am  = false;
    bool want_qrm = false;
    bool want_sc  = false;
    int  sc_pick  = -1;
    uint32_t max_rate = 0U;

    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        const rl_srv_client_t *c = &s_rl.srv[i];
        if (c->tcp_fd < 0 || !c->welcomed) continue;
        if (c->analog_meter_active) want_am  = true;
        if (c->qrm_console_active)  want_qrm = true;
        if (c->scope_cfg.active) {
            want_sc = true;
            if (sc_pick < 0) sc_pick = i;
            if (c->scope_cfg.sample_rate_hz > max_rate) {
                max_rate = c->scope_cfg.sample_rate_hz;
            }
        }
    }

    if (want_am != s_rl.srv_am_active) {
        s_rl.srv_am_active = want_am;
        cat_engine_set_analog_meter_mode(want_am);
    }

    if (want_qrm != s_rl.srv_qrm_active) {
        s_rl.srv_qrm_active = want_qrm;
        cat_engine_set_qrm_console_mode(want_qrm);
    }

    if (want_sc) {
        int owner = s_rl.srv_scope_hw_owner;
        if (owner < 0 || owner >= RL_MAX_SRV_CLIENTS ||
            s_rl.srv[owner].tcp_fd < 0 || !s_rl.srv[owner].welcomed ||
            !s_rl.srv[owner].scope_cfg.active) {
            owner = sc_pick;
            s_rl.srv_scope_hw_owner = owner;
        }
        remote_scope_cfg_t eff = s_rl.srv[owner].scope_cfg;
        if (max_rate > eff.sample_rate_hz) {
            eff.sample_rate_hz = max_rate;
        }
        bool act_changed = !s_rl.srv_scope_active;
        bool hw_changed = act_changed ||
                          (eff.if_hz != s_rl.srv_scope_hw_cfg.if_hz) ||
                          (eff.sample_rate_hz != s_rl.srv_scope_hw_cfg.sample_rate_hz) ||
                          (eff.gain_db10 != s_rl.srv_scope_hw_cfg.gain_db10) ||
                          (eff.ppm != s_rl.srv_scope_hw_cfg.ppm);
        s_rl.srv_scope_active = true;
        s_rl.srv_scope_hw_cfg = eff;
        if (act_changed) {
            cat_engine_set_scope_mode(true);
        }
        if (hw_changed && s_rl.scope_hw_cb) {
            s_rl.scope_hw_cb(true, eff.if_hz, eff.sample_rate_hz,
                             eff.gain_db10, eff.ppm, s_rl.scope_hw_ctx);
        }
    } else if (s_rl.srv_scope_active) {
        s_rl.srv_scope_active = false;
        s_rl.srv_scope_hw_owner = -1;
        s_rl.srv_scope_snap_valid = false;
        cat_engine_set_scope_mode(false);
        if (s_rl.scope_hw_cb) {
            s_rl.scope_hw_cb(false, s_rl.srv_scope_hw_cfg.if_hz,
                             s_rl.srv_scope_hw_cfg.sample_rate_hz,
                             s_rl.srv_scope_hw_cfg.gain_db10,
                             s_rl.srv_scope_hw_cfg.ppm,
                             s_rl.scope_hw_ctx);
        }
    }
}

static void drop_server_client(int slot, bool allow_disarm)
{
    if (slot < 0 || slot >= RL_MAX_SRV_CLIENTS) return;
    rl_srv_client_t *c = &s_rl.srv[slot];
    if (c->tcp_fd < 0) return;

    bool was_welcomed       = c->welcomed;
    bool had_audio          = c->has_audio;
    remote_codec_t old_cod  = c->codec;
    bool was_tx_owner       = (slot == s_rl.tx_owner_slot);
    bool was_tx_audio_owner = (slot == s_rl.tx_audio_owner_slot);
    char ip_copy[40];
    snprintf(ip_copy, sizeof(ip_copy), "%s", c->peer_ip);

    close(c->tcp_fd);
    memset(c, 0, sizeof(*c));
    c->tcp_fd = -1;

    if (had_audio && old_cod == REMOTE_CODEC_OPUS) {
        srv_opus_release();
    }
    if (s_rl.last_opus_dec_slot == slot) {
        s_rl.last_opus_dec_slot = -1;
    }
    if (was_tx_owner) {
        s_rl.tx_owner_slot = -1;
    }
    if (was_tx_audio_owner) {
        s_rl.tx_audio_owner_slot   = -1;
        s_rl.tx_audio_owner_by_cat = false;
    }

    srv_sync_shared_modes();
    srv_refresh_status();
    srv_update_tx_bridge_state(cat_engine_get_state());
    if (s_rl.srv_audio_cnt == 0) {
        audio_ring_reset();
        s_rl.last_audio_rx_ms = 0;
        s_rl.jitter_est_ms = 0.0f;
        s_rl.st.jitter_ms = 0;
    }

    int rem = srv_welcomed_count();
    if (was_welcomed) {
        printf("[REMOTE] SERVER client #%d disconnected: %s%s [%d/%d active, %d audio]\n",
               slot + 1, ip_copy[0] ? ip_copy : "?",
               was_tx_audio_owner ? " (released TX mic)" : "",
               rem, RL_MAX_SRV_CLIENTS, s_rl.srv_audio_cnt);
        fflush(stdout);
    }

    if (allow_disarm && was_welcomed && (was_tx_owner || was_tx_audio_owner || rem == 0)) {
        server_safety_disarm_if_tx();
    }
    if ((was_tx_owner || was_tx_audio_owner) && rem > 0) {
        srv_broadcast_rig_state_now(s_rl.last_tick_ms);
    }

    notify_status();
}

static void drop_all_server_clients(bool allow_disarm)
{
    bool any_welcomed = (srv_welcomed_count() > 0);
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        if (s_rl.srv[i].tcp_fd >= 0) {
            close(s_rl.srv[i].tcp_fd);
            memset(&s_rl.srv[i], 0, sizeof(s_rl.srv[i]));
            s_rl.srv[i].tcp_fd = -1;
        }
    }
    s_rl.srv_audio_cnt         = 0;
    s_rl.srv_opus_cnt          = 0;
    s_rl.tx_owner_slot         = -1;
    s_rl.tx_owner_set_ms       = 0;
    s_rl.tx_audio_owner_slot   = -1;
    s_rl.tx_audio_owner_set_ms = 0;
    s_rl.tx_audio_last_udp_ms  = 0;
    s_rl.tx_audio_owner_by_cat = false;
    s_rl.last_opus_dec_slot    = -1;
    s_rl.srv_tx_bridge_on      = false;
    s_rl.srv_tx_bridge_owner   = -1;
    s_rl.srv_prev_tx           = false;
    s_rl.last_audio_rx_ms      = 0;
    audio_ring_reset();
    codecs_destroy();

    if (allow_disarm && any_welcomed) {
        server_safety_disarm_if_tx();
    }
    srv_sync_shared_modes();
    srv_refresh_status();
    notify_status();
}

static void drop_client_session(void)
{
    if (s_rl.tcp_fd >= 0) {
        close(s_rl.tcp_fd);
        s_rl.tcp_fd = -1;
    }
    if (s_rl.udp_fd >= 0) {
        close(s_rl.udp_fd);
        s_rl.udp_fd = -1;
    }
    s_rl.tcp_connecting = false;
    s_rl.tcp_rx_len = 0;
    s_rl.peer_udp_valid = false;
    s_rl.st.connected = false;
    s_rl.rig_online = false;
    s_rl.cli_tx_intent_until_ms = 0U;
    s_rl.cli_tx_owner_sid = 0U;
    s_rl.cli_tx_ctrl_owner_sid = 0U;
    s_rl.cli_tx_gate_open = false;
    s_rl.st.remote_sdr_present = false;
    s_rl.st.peer_ip[0] = '\0';
    s_rl.st.rtt_ms = 0;
    s_rl.st.jitter_ms = 0;
    s_rl.st.loss_pct_x10 = 0;
    s_rl.st.rx_kbps = 0;
    s_rl.st.tx_kbps = 0;
    s_rl.st.uptime_sec = 0;
    memset(&s_rl.udp_loss, 0, sizeof(s_rl.udp_loss));
    s_rl.last_audio_rx_ms = 0;
    s_rl.jitter_est_ms = 0.0f;
    s_rl.rtt_est_ms = 0.0f;
    audio_ring_reset();
    codecs_destroy();

    cat_rig_state_t off;
    memset(&off, 0, sizeof(off));
    snprintf(off.mode_str, sizeof(off.mode_str), "---");
    snprintf(off.op_mode_str, sizeof(off.op_mode_str), "VFO");
    cat_engine_apply_remote_state(&off, s_rl.last_rx_ms);
    amp_status_t aoff;
    memset(&aoff, 0, sizeof(aoff));
    aoff.state = AMP_STATE_OFFLINE;
    aoff.swr_x100 = 100U;
    amp_client_apply_remote_state(&aoff, s_rl.last_rx_ms);
    audio_bridge_reset();

    recompute_quality();
    notify_status();
}

static void close_all_sockets(void)
{
    if (s_rl.cfg.role == REMOTE_ROLE_SERVER || srv_has_any_socket()) {
        drop_all_server_clients(true);
    }
    if (s_rl.cfg.role == REMOTE_ROLE_CLIENT || s_rl.tcp_fd >= 0) {
        drop_client_session();
    }
    if (s_rl.tcp_listen_fd >= 0) {
        close(s_rl.tcp_listen_fd);
        s_rl.tcp_listen_fd = -1;
    }
    if (s_rl.udp_fd >= 0) {
        close(s_rl.udp_fd);
        s_rl.udp_fd = -1;
    }
}

static void pack_rig_state(const cat_rig_state_t *st, uint8_t out[RL_RIG_WIRE_SZ])
{
    memset(out, 0, RL_RIG_WIRE_SZ);
    wire_wr_u32(out + 0, st->vfo_a_hz);
    uint16_t flags = 0;
    if (st->online)          flags |= (1U << 0);
    if (st->is_tx)           flags |= (1U << 1);
    if (st->is_busy)         flags |= (1U << 2);
    if (st->macro_busy)      flags |= (1U << 3);
    if (st->dvs_active)      flags |= (1U << 4);
    if (st->dvs_in_tx)       flags |= (1U << 5);
    if (st->swr_tripped)     flags |= (1U << 6);
    if (st->swr_flash_on)    flags |= (1U << 7);
    if (st->is_mem_mode)     flags |= (1U << 8);
    if (st->rev_active)      flags |= (1U << 9);
    if (st->dsp_contour_on)  flags |= (1U << 10);
    if (st->dsp_notch_on)    flags |= (1U << 11);
    if (st->dsp_nb_on)       flags |= (1U << 12);
    if (st->dsp_dnf_on)      flags |= (1U << 13);
    if (st->clar_rx_on)      flags |= (1U << 14);
    if (st->dvs_mute_tx)     flags |= (1U << 15);
    wire_wr_u16(out + 4, flags);

    out[6]  = st->po_raw;
    out[7]  = st->swr_raw;
    out[8]  = st->alc_raw;
    out[9]  = st->po_peak_raw;
    out[10] = st->alc_peak_raw;
    out[11] = st->rm0_raw;
    out[12] = st->rm0_peak_raw;
    out[13] = st->meter_sel;
    out[14] = st->rpt_shift;
    out[15] = st->dvs_ch;

    out[16] = (uint8_t)st->dvs_bank;
    out[17] = (uint8_t)st->dvs_btn;
    wire_wr_u16(out + 18, st->dvs_rem_sec);
    wire_wr_u16(out + 20, st->swr_trip_x10);
    wire_wr_u16(out + 22, st->mem_ch);

    wire_wr_u16(out + 24, st->dsp_rx_mask);
    wire_wr_u16(out + 26, (uint16_t)st->dsp_shift_hz);
    out[28] = st->dsp_width_idx;
    wire_wr_u16(out + 30, st->dsp_contour_hz);
    wire_wr_u16(out + 32, st->dsp_notch_hz);
    wire_wr_u16(out + 34, (uint16_t)st->clar_offset_hz);

    memcpy(out + 36, st->mode_str, 12);
    memcpy(out + 48, st->op_mode_str, 12);
    memcpy(out + 60, st->mem_name, 16);
    out[76] = (uint8_t)st->dsp_contour_lvl;
    out[77] = (st->dsp_contour_width >= 1U && st->dsp_contour_width <= 11U)
                  ? st->dsp_contour_width : 10U;
    out[78] = st->vox_on ? 1U : 0U;
    uint32_t tx_own_sid = 0U;
    uint32_t tx_ctrl_sid = 0U;
    if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        if (s_rl.tx_audio_owner_slot >= 0 && s_rl.tx_audio_owner_slot < RL_MAX_SRV_CLIENTS) {
            const rl_srv_client_t *oc = &s_rl.srv[s_rl.tx_audio_owner_slot];
            if (oc->tcp_fd >= 0 && oc->welcomed) {
                tx_own_sid = oc->session_id;
            }
        }
        int cslot = (s_rl.tx_owner_slot >= 0) ? s_rl.tx_owner_slot : s_rl.tx_audio_owner_slot;
        if (cslot >= 0 && cslot < RL_MAX_SRV_CLIENTS) {
            const rl_srv_client_t *cc = &s_rl.srv[cslot];
            if (cc->tcp_fd >= 0 && cc->welcomed) {
                tx_ctrl_sid = cc->session_id;
            }
        }
    }
    wire_wr_u32(out + 80, tx_own_sid);
    wire_wr_u32(out + 84, tx_ctrl_sid);
}

static void srv_broadcast_rig_state_now(uint32_t now_ms)
{
    if (s_rl.cfg.role != REMOTE_ROLE_SERVER || !s_rl.st.connected) return;
    const cat_rig_state_t *st = cat_engine_get_state();
    if (!st) return;
    uint8_t rbuf[RL_RIG_WIRE_SZ];
    pack_rig_state(st, rbuf);
    if (!s_rl.last_rig_wire_valid || memcmp(rbuf, s_rl.last_rig_wire, RL_RIG_WIRE_SZ) != 0) {
        s_rl.last_state_tx_ms = now_ms;
        if (srv_broadcast_tcp(RL_TCP_RIG_STATE, rbuf, sizeof(rbuf))) {
            memcpy(s_rl.last_rig_wire, rbuf, RL_RIG_WIRE_SZ);
            s_rl.last_rig_wire_valid = true;
        }
    }
}

static void unpack_rig_state(const uint8_t in[RL_RIG_WIRE_SZ], cat_rig_state_t *st)
{
    memset(st, 0, sizeof(*st));
    st->vfo_a_hz      = wire_rd_u32(in + 0);
    uint16_t flags    = wire_rd_u16(in + 4);
    st->online        = (flags & (1U << 0)) != 0;
    st->is_tx         = (flags & (1U << 1)) != 0;
    st->is_busy       = (flags & (1U << 2)) != 0;
    st->macro_busy    = (flags & (1U << 3)) != 0;
    st->dvs_active    = (flags & (1U << 4)) != 0;
    st->dvs_in_tx     = (flags & (1U << 5)) != 0;
    st->swr_tripped   = (flags & (1U << 6)) != 0;
    st->swr_flash_on  = (flags & (1U << 7)) != 0;
    st->is_mem_mode   = (flags & (1U << 8)) != 0;
    st->rev_active    = (flags & (1U << 9)) != 0;
    st->dsp_contour_on= (flags & (1U << 10)) != 0;
    st->dsp_notch_on  = (flags & (1U << 11)) != 0;
    st->dsp_nb_on     = (flags & (1U << 12)) != 0;
    st->dsp_dnf_on    = (flags & (1U << 13)) != 0;
    st->clar_rx_on    = (flags & (1U << 14)) != 0;
    st->dvs_mute_tx   = (flags & (1U << 15)) != 0;

    st->po_raw        = in[6];
    st->swr_raw       = in[7];
    st->alc_raw       = in[8];
    st->po_peak_raw   = in[9];
    st->alc_peak_raw  = in[10];
    st->rm0_raw       = in[11];
    st->rm0_peak_raw  = in[12];
    st->meter_sel     = in[13];
    st->rpt_shift     = in[14];
    st->dvs_ch        = in[15];

    st->dvs_bank      = (int8_t)in[16];
    st->dvs_btn       = (int8_t)in[17];
    st->dvs_rem_sec   = wire_rd_u16(in + 18);
    st->swr_trip_x10  = wire_rd_u16(in + 20);
    st->mem_ch        = wire_rd_u16(in + 22);

    st->dsp_rx_mask   = wire_rd_u16(in + 24);
    st->dsp_shift_hz  = wire_rd_i16(in + 26);
    st->dsp_width_idx = in[28];
    st->dsp_contour_hz= wire_rd_u16(in + 30);
    st->dsp_notch_hz  = wire_rd_u16(in + 32);
    st->clar_offset_hz= wire_rd_i16(in + 34);

    memcpy(st->mode_str, in + 36, 11);
    st->mode_str[11] = '\0';
    memcpy(st->op_mode_str, in + 48, 11);
    st->op_mode_str[11] = '\0';
    memcpy(st->mem_name, in + 60, 15);
    st->mem_name[15] = '\0';
    if (in[77] == 0U) {
        st->dsp_contour_lvl   = -15;
        st->dsp_contour_width = 10U;
    } else {
        int8_t lvl = (int8_t)in[76];
        if (lvl < -40) lvl = -40;
        if (lvl >  20) lvl =  20;
        uint8_t w = in[77];
        if (w > 11U) w = 11U;
        st->dsp_contour_lvl   = lvl;
        st->dsp_contour_width = w;
    }
    st->vox_on = (in[78] & 1U) != 0U;
}

static void pack_amp_state(const amp_status_t *st, uint8_t out[RL_AMP_WIRE_SZ])
{
    memset(out, 0, RL_AMP_WIRE_SZ);
    out[0] = (uint8_t)st->state;
    out[1] = (uint8_t)((st->ws_connected ? 1U : 0U) |
                       (st->disconnect_flash_active ? 2U : 0U) |
                       (st->disconnect_flash_on ? 4U : 0U) |
                       (st->fast_link ? 8U : 0U));
    out[2] = st->power_level;
    out[3] = st->fan_pct;
    wire_wr_u16(out + 4,  (uint16_t)st->temp_c_x10);
    wire_wr_u16(out + 6,  st->psu_volts_x10);
    wire_wr_u16(out + 8,  st->psu_amps_x10);
    wire_wr_u16(out + 10, st->in_fwd_x10);
    wire_wr_u16(out + 12, st->out_fwd_x10);
    wire_wr_u16(out + 14, st->out_rev_x10);
    wire_wr_u16(out + 16, st->out_fwd_peak_x10);
    wire_wr_u16(out + 18, st->swr_x100);
    out[20] = st->fault_type;
    out[21] = st->block_reason;
    wire_wr_u16(out + 22, st->fault_val_x10);
}

static void unpack_amp_state(const uint8_t in[RL_AMP_WIRE_SZ], amp_status_t *st)
{
    memset(st, 0, sizeof(*st));
    st->state                   = (amp_op_state_t)in[0];
    st->ws_connected            = (in[1] & 1U) != 0U;
    st->disconnect_flash_active = (in[1] & 2U) != 0U;
    st->disconnect_flash_on     = (in[1] & 4U) != 0U;
    st->fast_link               = (in[1] & 8U) != 0U;
    st->power_level             = in[2];
    st->fan_pct                 = in[3];
    st->temp_c_x10              = wire_rd_i16(in + 4);
    st->psu_volts_x10           = wire_rd_u16(in + 6);
    st->psu_amps_x10            = wire_rd_u16(in + 8);
    st->in_fwd_x10              = wire_rd_u16(in + 10);
    st->out_fwd_x10             = wire_rd_u16(in + 12);
    st->out_rev_x10             = wire_rd_u16(in + 14);
    st->out_fwd_peak_x10        = wire_rd_u16(in + 16);
    st->swr_x100                = wire_rd_u16(in + 18);
    st->fault_type              = in[20];
    st->block_reason            = in[21];
    st->fault_val_x10           = wire_rd_u16(in + 22);
}

static void pack_scope_cfg(const remote_scope_cfg_t *c, uint8_t out[RL_SCOPE_CFG_WIRE_SZ])
{
    memset(out, 0, RL_SCOPE_CFG_WIRE_SZ);
    out[0] = (uint8_t)((c->active ? 1U : 0U) |
                       (c->hi_res ? 2U : 0U) |
                       (c->invert_spectrum ? 4U : 0U));
    out[1] = (uint8_t)c->floor_db;
    out[2] = c->span_db;
    out[3] = 0U;
    wire_wr_u32(out + 4,  c->if_hz);
    wire_wr_u32(out + 8,  c->sample_rate_hz);
    wire_wr_u32(out + 12, c->disp_min_hz);
    wire_wr_u32(out + 16, c->disp_max_hz);
    wire_wr_u32(out + 20, (uint32_t)c->mode_if_offset_hz);
    wire_wr_u16(out + 24, (uint16_t)c->gain_db10);
    wire_wr_u16(out + 26, (uint16_t)c->ppm);
}

static void unpack_scope_cfg(const uint8_t in[RL_SCOPE_CFG_WIRE_SZ], remote_scope_cfg_t *c)
{
    memset(c, 0, sizeof(*c));
    c->active            = (in[0] & 1U) != 0U;
    c->hi_res            = (in[0] & 2U) != 0U;
    c->invert_spectrum   = (in[0] & 4U) != 0U;
    c->floor_db          = (int8_t)in[1];
    c->span_db           = in[2];
    c->if_hz             = wire_rd_u32(in + 4);
    c->sample_rate_hz    = wire_rd_u32(in + 8);
    c->disp_min_hz       = wire_rd_u32(in + 12);
    c->disp_max_hz       = wire_rd_u32(in + 16);
    c->mode_if_offset_hz = (int32_t)wire_rd_u32(in + 20);
    c->gain_db10         = wire_rd_i16(in + 24);
    c->ppm               = wire_rd_i16(in + 26);
}

static void pump_server_scope(uint32_t now_ms)
{
    if (s_rl.cfg.role != REMOTE_ROLE_SERVER || !s_rl.srv_scope_active) {
        return;
    }

    bool any_due = false;
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        const rl_srv_client_t *c = &s_rl.srv[i];
        if (c->tcp_fd < 0 || !c->welcomed || !c->peer_udp_valid || !c->scope_cfg.active) {
            continue;
        }
        uint32_t min_ms = c->scope_cfg.hi_res ? RL_SCOPE_HI_MS : RL_SCOPE_ECO_MS;
        if ((now_ms - c->last_scope_tx_ms) >= min_ms) {
            any_due = true;
            break;
        }
    }
    if (!any_due) return;

    if (scope_dsp_get_snapshot(&s_srv_scope_snap, &s_rl.srv_scope_seq)) {
        s_rl.srv_scope_snap_valid = true;
    }
    if (!s_rl.srv_scope_snap_valid) return;

    const cat_rig_state_t *rig = cat_engine_get_state();
    uint32_t vfo_hz = (rig && rig->vfo_a_hz > 0U) ? rig->vfo_a_hz : 14200000U;

    uint8_t *levels = s_scope_levels_tmp;
    uint8_t *valid  = s_scope_valid_tmp;
    uint8_t *pl     = s_scope_pl_tmp;

    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        rl_srv_client_t *c = &s_rl.srv[i];
        if (c->tcp_fd < 0 || !c->welcomed || !c->peer_udp_valid || !c->scope_cfg.active) {
            continue;
        }
        uint32_t min_ms = c->scope_cfg.hi_res ? RL_SCOPE_HI_MS : RL_SCOPE_ECO_MS;
        if ((now_ms - c->last_scope_tx_ms) < min_ms || c->last_scope_seq == s_rl.srv_scope_seq) {
            continue;
        }
        c->last_scope_tx_ms = now_ms;
        c->last_scope_seq   = s_rl.srv_scope_seq;

        scope_dsp_map_to_display(&s_srv_scope_snap,
                                 vfo_hz,
                                 c->scope_cfg.mode_if_offset_hz,
                                 c->scope_cfg.disp_min_hz,
                                 c->scope_cfg.disp_max_hz,
                                 c->scope_cfg.invert_spectrum,
                                 (float)c->scope_cfg.floor_db,
                                 (float)(c->scope_cfg.span_db ? c->scope_cfg.span_db : 60U),
                                 levels, valid);

        uint16_t vx0 = SCOPE_DISP_W;
        uint16_t vx1 = 0U;
        for (uint16_t x = 0; x < SCOPE_DISP_W; x++) {
            if (valid[x]) {
                if (vx0 == SCOPE_DISP_W) vx0 = x;
                vx1 = x;
            }
        }

        wire_wr_u32(pl + 0, s_srv_scope_snap.sample_rate_hz);
        wire_wr_u16(pl + 4, vx0);
        wire_wr_u16(pl + 6, vx1);
        pl[8] = (uint8_t)((s_srv_scope_snap.live_hw ? 1U : 0U) |
                          (c->scope_cfg.hi_res ? 2U : 0U));
        pl[9] = 0U;

        uint16_t n_cols;
        if (c->scope_cfg.hi_res) {
            n_cols = SCOPE_DISP_W;
            memcpy(pl + 12U, levels, SCOPE_DISP_W);
        } else {
            n_cols = SCOPE_DISP_W / 2U;
            for (uint16_t k = 0; k < n_cols; k++) {
                uint8_t a = levels[k * 2U];
                uint8_t b = levels[k * 2U + 1U];
                pl[12U + k] = (a > b) ? a : b; /* peak-hold decimation keeps narrow carriers bright */
            }
        }
        wire_wr_u16(pl + 10, n_cols);
        udp_send_slot(c, RL_UDP_SCOPE_ROW, pl, (uint16_t)(12U + n_cols));
    }
}

void remote_link_audio_in_48k_stereo(const int16_t *pcm, size_t frames)
{
    if (!s_rl.inited || !s_rl.rig_online || s_rl.cfg.no_audio || !pcm || frames == 0U) return;

    if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        if (s_rl.srv_audio_cnt <= 0 || s_rl.srv_tx_bridge_on) return;
    } else if (s_rl.cfg.role == REMOTE_ROLE_CLIENT) {
        if (!s_rl.st.connected || s_rl.st.codec == REMOTE_CODEC_NONE || !s_rl.cli_tx_gate_open) return;
    } else {
        return;
    }

    RL_LOCK(s_rl.aud_lock);
    for (size_t i = 0; i < frames; i++) {
        int32_t m = ((int32_t)pcm[i * 2U] + (int32_t)pcm[i * 2U + 1U]) >> 1;
        s_rl.decim_acc += m;
        s_rl.decim_cnt++;
        if (s_rl.decim_cnt == 3U) {
            int16_t mono = (int16_t)(s_rl.decim_acc / 3);
            s_rl.decim_acc = 0;
            s_rl.decim_cnt = 0;

            uint32_t used = s_rl.aud_wr - s_rl.aud_rd;
            if (used >= RL_AUDIO_RING_SMPS - 1U) {
                s_rl.aud_rd += RL_WAN_FRAME_SMPS;
            }
            s_aud_ring[s_rl.aud_wr & RL_AUDIO_RING_MASK] = mono;
            s_rl.aud_wr++;
        }
    }
    RL_UNLOCK(s_rl.aud_lock);
}

static void push_decoded_16k_mono_to_bridge(const int16_t *mono, size_t n_smps)
{
    if (!mono || n_smps == 0 || n_smps > RL_WAN_FRAME_SMPS) return;
    int16_t *out48 = s_audio_out48_tmp;
    int16_t prev = s_rl.upsample_prev;

    for (size_t i = 0; i < n_smps; i++) {
        int32_t cur = mono[i];
        int32_t s0 = (prev * 2 + cur) / 3;
        int32_t s1 = (prev + cur * 2) / 3;
        int32_t s2 = cur;
        size_t o = i * 6U;
        out48[o + 0] = (int16_t)s0; out48[o + 1] = (int16_t)s0;
        out48[o + 2] = (int16_t)s1; out48[o + 3] = (int16_t)s1;
        out48[o + 4] = (int16_t)s2; out48[o + 5] = (int16_t)s2;
        prev = (int16_t)cur;
    }
    s_rl.upsample_prev = prev;

    if (s_rl.cfg.role == REMOTE_ROLE_CLIENT) {
        audio_bridge_rx_push(out48, n_smps * 3U);
    } else if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        audio_bridge_tx_push(out48, n_smps * 3U);
    }
}

static bool srv_has_other_audio_listener(int owner_slot)
{
    if (owner_slot < 0 || owner_slot >= RL_MAX_SRV_CLIENTS) return false;
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        if (i == owner_slot) continue;
        const rl_srv_client_t *c = &s_rl.srv[i];
        if (c->tcp_fd >= 0 && c->welcomed && c->has_audio && c->peer_udp_valid) {
            return true;
        }
    }
    return false;
}

static bool srv_compute_tx_bridge_active(const cat_rig_state_t *rig)
{
    if (s_rl.cfg.role != REMOTE_ROLE_SERVER || !s_rl.rig_online || s_rl.cfg.no_audio) {
        return false;
    }
    if (!rig || !rig->is_tx || rig->dvs_in_tx) {
        return false;
    }
    int owner = s_rl.tx_audio_owner_slot;
    if (owner < 0 || owner >= RL_MAX_SRV_CLIENTS) {
        return false;
    }
    const rl_srv_client_t *oc = &s_rl.srv[owner];
    if (oc->tcp_fd < 0 || !oc->welcomed || !oc->has_audio) {
        return false;
    }
    return srv_has_other_audio_listener(owner);
}

static void srv_drain_aud_ring(void)
{
    RL_LOCK(s_rl.aud_lock);
    s_rl.aud_rd    = s_rl.aud_wr;
    s_rl.decim_acc = 0;
    s_rl.decim_cnt = 0;
    RL_UNLOCK(s_rl.aud_lock);
}

static void srv_reset_tx_bridge_encoders(void)
{
    s_rl.srv_wan_stage_pos = 0U;
    s_rl.ima_enc.pred      = 0;
    s_rl.ima_enc.idx       = 0;
#if defined(HAVE_OPUS)
    if (s_rl.opus_enc) {
        (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_RESET_STATE);
    }
#endif
}

static void srv_update_tx_bridge_state(const cat_rig_state_t *rig)
{
    bool active = srv_compute_tx_bridge_active(rig);
    int  owner  = active ? s_rl.tx_audio_owner_slot : -1;
    if (active != s_rl.srv_tx_bridge_on || owner != s_rl.srv_tx_bridge_owner) {
        s_rl.srv_tx_bridge_on    = active;
        s_rl.srv_tx_bridge_owner = owner;
        srv_drain_aud_ring();
        srv_reset_tx_bridge_encoders();
    }
}

static void srv_fanout_raw_excl(int exclude_slot, remote_codec_t target_codec,
                                uint8_t udp_type, const uint8_t *pl, uint16_t plen)
{
    if (!pl || plen == 0U) return;
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        if (i == exclude_slot) continue;
        rl_srv_client_t *c = &s_rl.srv[i];
        if (c->tcp_fd >= 0 && c->welcomed && c->has_audio && c->peer_udp_valid &&
            c->codec == target_codec) {
            udp_send_slot(c, udp_type, pl, plen);
        }
    }
}

static void srv_encode_and_fanout_wan_excl(int exclude_slot, const int16_t *pcm320,
                                           bool want_opus, bool want_adpcm)
{
#if defined(HAVE_OPUS)
    if (want_opus && s_rl.opus_enc) {
        uint8_t enc_buf[256];
        int n = opus_encode(s_rl.opus_enc, pcm320, (int)RL_WAN_FRAME_SMPS,
                            enc_buf, (opus_int32)sizeof(enc_buf));
        if (n > 0 && n <= (int)sizeof(enc_buf)) {
            srv_fanout_raw_excl(exclude_slot, REMOTE_CODEC_OPUS,
                                RL_UDP_AUDIO_OPUS, enc_buf, (uint16_t)n);
        }
    }
#else
    (void)want_opus;
#endif
    if (want_adpcm) {
        uint8_t adpcm_buf[4U + RL_WAN_FRAME_SMPS / 2U];
        size_t n = ima_encode_block(&s_rl.ima_enc, pcm320, RL_WAN_FRAME_SMPS, adpcm_buf);
        srv_fanout_raw_excl(exclude_slot, REMOTE_CODEC_ADPCM,
                            RL_UDP_AUDIO_ADPCM, adpcm_buf, (uint16_t)n);
    }
}

static void srv_stage_and_fanout_wan_excl(int exclude_slot, const int16_t *pcm,
                                          size_t n_smps, bool want_opus, bool want_adpcm)
{
    if (!pcm || n_smps == 0U || (!want_opus && !want_adpcm)) return;
    if (n_smps == RL_WAN_FRAME_SMPS && s_rl.srv_wan_stage_pos == 0U) {
        srv_encode_and_fanout_wan_excl(exclude_slot, pcm, want_opus, want_adpcm);
        return;
    }
    size_t off = 0U;
    while (off < n_smps) {
        size_t space = RL_WAN_FRAME_SMPS - s_rl.srv_wan_stage_pos;
        size_t take  = ((n_smps - off) < space) ? (n_smps - off) : space;
        memcpy(s_rl.srv_wan_stage + s_rl.srv_wan_stage_pos, pcm + off, take * sizeof(int16_t));
        s_rl.srv_wan_stage_pos = (uint16_t)(s_rl.srv_wan_stage_pos + take);
        off += take;
        if (s_rl.srv_wan_stage_pos >= RL_WAN_FRAME_SMPS) {
            s_rl.srv_wan_stage_pos = 0U;
            srv_encode_and_fanout_wan_excl(exclude_slot, s_rl.srv_wan_stage,
                                           want_opus, want_adpcm);
        }
    }
}

static void srv_bridge_tx_audio_to_listeners(int owner_slot, uint8_t in_type,
                                             const uint8_t *raw_pl, uint16_t raw_plen,
                                             const int16_t *dec_mono, size_t n_dec)
{
    bool want_pcm   = false;
    bool want_opus  = false;
    bool want_adpcm = false;
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        if (i == owner_slot) continue;
        const rl_srv_client_t *c = &s_rl.srv[i];
        if (c->tcp_fd < 0 || !c->welcomed || !c->has_audio || !c->peer_udp_valid) continue;
        if (c->codec == REMOTE_CODEC_PCM16)      want_pcm   = true;
        else if (c->codec == REMOTE_CODEC_OPUS)  want_opus  = true;
        else if (c->codec == REMOTE_CODEC_ADPCM) want_adpcm = true;
    }
    if (!want_pcm && !want_opus && !want_adpcm) return;

    if (in_type == RL_UDP_AUDIO_PCM16) {
        if (want_pcm) {
            srv_fanout_raw_excl(owner_slot, REMOTE_CODEC_PCM16,
                                RL_UDP_AUDIO_PCM16, raw_pl, raw_plen);
        }
        if ((want_opus || want_adpcm) && n_dec > 0U && n_dec <= RL_WAN_FRAME_SMPS) {
            srv_stage_and_fanout_wan_excl(owner_slot, dec_mono, n_dec, want_opus, want_adpcm);
        }
    } else if (in_type == RL_UDP_AUDIO_OPUS) {
        if (want_opus) {
            srv_fanout_raw_excl(owner_slot, REMOTE_CODEC_OPUS,
                                RL_UDP_AUDIO_OPUS, raw_pl, raw_plen);
        }
        if (n_dec > 0U && n_dec <= RL_WAN_FRAME_SMPS) {
            if (want_pcm) {
                for (size_t i = 0; i < n_dec; i++) {
                    wire_wr_u16(s_bridge_pcm_tmp + i * 2U, (uint16_t)dec_mono[i]);
                }
                srv_fanout_raw_excl(owner_slot, REMOTE_CODEC_PCM16,
                                    RL_UDP_AUDIO_PCM16, s_bridge_pcm_tmp,
                                    (uint16_t)(n_dec * 2U));
            }
            if (want_adpcm) {
                srv_stage_and_fanout_wan_excl(owner_slot, dec_mono, n_dec, false, true);
            }
        }
    } else if (in_type == RL_UDP_AUDIO_ADPCM) {
        if (want_adpcm) {
            srv_fanout_raw_excl(owner_slot, REMOTE_CODEC_ADPCM,
                                RL_UDP_AUDIO_ADPCM, raw_pl, raw_plen);
        }
        if (n_dec > 0U && n_dec <= RL_WAN_FRAME_SMPS) {
            if (want_pcm) {
                for (size_t i = 0; i < n_dec; i++) {
                    wire_wr_u16(s_bridge_pcm_tmp + i * 2U, (uint16_t)dec_mono[i]);
                }
                srv_fanout_raw_excl(owner_slot, REMOTE_CODEC_PCM16,
                                    RL_UDP_AUDIO_PCM16, s_bridge_pcm_tmp,
                                    (uint16_t)(n_dec * 2U));
            }
            if (want_opus) {
                srv_stage_and_fanout_wan_excl(owner_slot, dec_mono, n_dec, true, false);
            }
        }
    }
}

static void pump_server_outgoing_audio(void)
{
    if (s_rl.srv_audio_cnt <= 0) return;
    if (s_rl.srv_tx_bridge_on) {
        srv_drain_aud_ring();
        return;
    }

    bool want_pcm   = false;
    bool want_opus  = false;
    bool want_adpcm = false;
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        const rl_srv_client_t *c = &s_rl.srv[i];
        if (c->tcp_fd < 0 || !c->welcomed || !c->has_audio || !c->peer_udp_valid) continue;
        if (c->codec == REMOTE_CODEC_PCM16)      want_pcm   = true;
        else if (c->codec == REMOTE_CODEC_OPUS)  want_opus  = true;
        else if (c->codec == REMOTE_CODEC_ADPCM) want_adpcm = true;
    }
    if (!want_pcm && !want_opus && !want_adpcm) return;

    int16_t *pcm = s_rl.audio_mono_tmp;
    for (int burst = 0; burst < 12; burst++) {
        bool have = false;
        RL_LOCK(s_rl.aud_lock);
        if ((s_rl.aud_wr - s_rl.aud_rd) >= RL_LAN_FRAME_SMPS) {
            for (size_t i = 0; i < RL_LAN_FRAME_SMPS; i++) {
                pcm[i] = s_aud_ring[(s_rl.aud_rd + i) & RL_AUDIO_RING_MASK];
            }
            s_rl.aud_rd += (uint32_t)RL_LAN_FRAME_SMPS;
            have = true;
        }
        RL_UNLOCK(s_rl.aud_lock);
        if (!have) break;

        if (want_pcm) {
            uint8_t pl[RL_LAN_FRAME_SMPS * 2U];
            for (size_t i = 0; i < RL_LAN_FRAME_SMPS; i++) {
                wire_wr_u16(pl + i * 2U, (uint16_t)pcm[i]);
            }
            for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
                rl_srv_client_t *c = &s_rl.srv[i];
                if (c->tcp_fd >= 0 && c->welcomed && c->has_audio && c->peer_udp_valid &&
                    c->codec == REMOTE_CODEC_PCM16) {
                    udp_send_slot(c, RL_UDP_AUDIO_PCM16, pl, (uint16_t)(RL_LAN_FRAME_SMPS * 2U));
                }
            }
        }

        if (want_opus || want_adpcm) {
            if (s_rl.srv_wan_stage_pos + RL_LAN_FRAME_SMPS > RL_WAN_FRAME_SMPS) {
                s_rl.srv_wan_stage_pos = 0U;
            }
            memcpy(s_rl.srv_wan_stage + s_rl.srv_wan_stage_pos, pcm,
                   RL_LAN_FRAME_SMPS * sizeof(int16_t));
            s_rl.srv_wan_stage_pos = (uint16_t)(s_rl.srv_wan_stage_pos + RL_LAN_FRAME_SMPS);
            if (s_rl.srv_wan_stage_pos >= RL_WAN_FRAME_SMPS) {
                s_rl.srv_wan_stage_pos = 0U;
#if defined(HAVE_OPUS)
                if (want_opus && s_rl.opus_enc) {
                    uint8_t enc_buf[256];
                    int n = opus_encode(s_rl.opus_enc, s_rl.srv_wan_stage,
                                        (int)RL_WAN_FRAME_SMPS, enc_buf, (opus_int32)sizeof(enc_buf));
                    if (n > 0 && n <= (int)sizeof(enc_buf)) {
                        for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
                            rl_srv_client_t *c = &s_rl.srv[i];
                            if (c->tcp_fd >= 0 && c->welcomed && c->has_audio && c->peer_udp_valid &&
                                c->codec == REMOTE_CODEC_OPUS) {
                                udp_send_slot(c, RL_UDP_AUDIO_OPUS, enc_buf, (uint16_t)n);
                            }
                        }
                    }
                }
#endif
                if (want_adpcm) {
                    uint8_t adpcm_buf[4U + RL_WAN_FRAME_SMPS / 2U];
                    size_t n = ima_encode_block(&s_rl.ima_enc, s_rl.srv_wan_stage,
                                                RL_WAN_FRAME_SMPS, adpcm_buf);
                    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
                        rl_srv_client_t *c = &s_rl.srv[i];
                        if (c->tcp_fd >= 0 && c->welcomed && c->has_audio && c->peer_udp_valid &&
                            c->codec == REMOTE_CODEC_ADPCM) {
                            udp_send_slot(c, RL_UDP_AUDIO_ADPCM, adpcm_buf, (uint16_t)n);
                        }
                    }
                }
            }
        } else {
            s_rl.srv_wan_stage_pos = 0U;
        }
    }
}

static void pump_outgoing_audio(void)
{
    if (!s_rl.rig_online || s_rl.cfg.no_audio) return;

    if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        pump_server_outgoing_audio();
        return;
    }
    if (s_rl.cfg.role != REMOTE_ROLE_CLIENT || !s_rl.st.connected ||
        !s_rl.peer_udp_valid || !s_rl.cli_tx_gate_open) {
        return;
    }
    remote_codec_t codec = s_rl.st.codec;
    if (codec == REMOTE_CODEC_NONE) return;

    size_t frame_smps = (codec == REMOTE_CODEC_PCM16)
                            ? RL_LAN_FRAME_SMPS
                            : RL_WAN_FRAME_SMPS;
    int16_t *pcm = s_rl.audio_mono_tmp;

    for (int burst = 0; burst < 6; burst++) {
        bool have = false;
        RL_LOCK(s_rl.aud_lock);
        if ((s_rl.aud_wr - s_rl.aud_rd) >= frame_smps) {
            for (size_t i = 0; i < frame_smps; i++) {
                pcm[i] = s_aud_ring[(s_rl.aud_rd + i) & RL_AUDIO_RING_MASK];
            }
            s_rl.aud_rd += (uint32_t)frame_smps;
            have = true;
        }
        RL_UNLOCK(s_rl.aud_lock);
        if (!have) break;

        if (codec == REMOTE_CODEC_PCM16) {
            uint8_t pl[RL_LAN_FRAME_SMPS * 2U];
            for (size_t i = 0; i < frame_smps; i++) {
                wire_wr_u16(pl + i * 2U, (uint16_t)pcm[i]);
            }
            udp_send_client(RL_UDP_AUDIO_PCM16, pl, (uint16_t)(frame_smps * 2U));
        }
#if defined(HAVE_OPUS)
        else if (codec == REMOTE_CODEC_OPUS && s_rl.opus_enc) {
            uint8_t enc_buf[256];
            int n = opus_encode(s_rl.opus_enc, pcm, (int)frame_smps, enc_buf, (opus_int32)sizeof(enc_buf));
            if (n > 0 && n <= (int)sizeof(enc_buf)) {
                udp_send_client(RL_UDP_AUDIO_OPUS, enc_buf, (uint16_t)n);
            }
        }
#endif
        else {
            uint8_t adpcm_buf[4U + RL_WAN_FRAME_SMPS / 2U];
            size_t n = ima_encode_block(&s_rl.ima_enc, pcm, frame_smps, adpcm_buf);
            udp_send_client(RL_UDP_AUDIO_ADPCM, adpcm_buf, (uint16_t)n);
        }
    }
}

static bool cat_cmd_keys_tx(const char *cmd)
{
    if (!cmd) return false;
    if (strstr(cmd, "TX1") || strstr(cmd, "TX2") || strstr(cmd, "MX1") || strstr(cmd, "AC002")) {
        return true;
    }
    const char *p = strstr(cmd, "PB0");
    if (p && p[3] >= '1' && p[3] <= '5') {
        return true;
    }
    return false;
}

static bool cat_cmd_is_tx_disruptive(const char *cmd)
{
    if (!cmd) return false;
    const char *p = cmd;
    while (*p) {
        while (*p == ' ' || *p == ';') p++;
        if (!*p) break;
        const char *end = strchr(p, ';');
        size_t tlen = end ? (size_t)(end - p) : strlen(p);
        while (tlen > 0U && p[tlen - 1U] == ' ') tlen--;
        if (tlen >= 2U) {
            if ((strncmp(p, "TX", 2) == 0 && tlen >= 3U) ||
                (strncmp(p, "MX", 2) == 0 && tlen >= 3U) ||
                (strncmp(p, "PB0", 3) == 0 && tlen >= 4U) ||
                (strncmp(p, "PC", 2) == 0 && tlen >= 3U) ||
                (strncmp(p, "PS", 2) == 0 && tlen >= 3U) ||
                (strncmp(p, "FA", 2) == 0 && tlen >= 3U) ||
                (strncmp(p, "FB", 2) == 0 && tlen >= 3U) ||
                (strncmp(p, "MD", 2) == 0 && tlen >= 4U) ||
                (strncmp(p, "BS", 2) == 0 && tlen >= 4U) ||
                (strncmp(p, "AC", 2) == 0 && tlen >= 3U) ||
                (strncmp(p, "MC", 2) == 0 && tlen >= 3U) ||
                (strncmp(p, "VX", 2) == 0 && tlen >= 3U) ||
                (strncmp(p, "EX", 2) == 0 && tlen >= 6U) ||
                (tlen == 2U && (strncmp(p, "SV", 2) == 0 ||
                                strncmp(p, "AB", 2) == 0 ||
                                strncmp(p, "VM", 2) == 0))) {
                return true;
            }
        }
        if (!end) break;
        p = end + 1;
    }
    return false;
}

static bool srv_other_owns_tx_ctrl(int slot, uint32_t now_ms)
{
    int owner = (s_rl.tx_owner_slot >= 0) ? s_rl.tx_owner_slot : s_rl.tx_audio_owner_slot;
    if (owner < 0 || owner == slot) return false;
    if (owner >= RL_MAX_SRV_CLIENTS || s_rl.srv[owner].tcp_fd < 0 || !s_rl.srv[owner].welcomed) {
        return false;
    }
    const cat_rig_state_t *rig = cat_engine_get_state();
    if (rig && (rig->is_tx || rig->dvs_active)) return true;
    if (s_rl.tx_owner_slot >= 0 && (now_ms - s_rl.tx_owner_set_ms) < 2000U) return true;
    return false;
}

static bool cat_cmd_keys_mic_tx(const char *cmd, size_t len)
{
    if (!cmd || len < 3U) return false;
    char tmp[128];
    if (len >= sizeof(tmp)) len = sizeof(tmp) - 1U;
    memcpy(tmp, cmd, len);
    tmp[len] = '\0';
    return (strstr(tmp, "TX1") != NULL || strstr(tmp, "TX2") != NULL || strstr(tmp, "MX1") != NULL);
}

static bool cat_cmd_unkeys_tx(const char *cmd)
{
    if (!cmd) return false;
    return (strstr(cmd, "TX0") != NULL || strstr(cmd, "MX0") != NULL);
}

static void handle_server_tcp_frame(int slot, uint8_t type, const uint8_t *pl, uint16_t plen, uint32_t now_ms)
{
    if (slot < 0 || slot >= RL_MAX_SRV_CLIENTS) return;
    rl_srv_client_t *c = &s_rl.srv[slot];
    if (c->tcp_fd < 0) return;

    c->last_rx_ms = now_ms;

    if (type == RL_TCP_HELLO && plen >= 8U) {
        bool was_any = (srv_welcomed_count() > 0);
        remote_profile_t eff_prof = (pl[0] == 1U) ? REMOTE_PROF_WAN : REMOTE_PROF_LAN;
        uint8_t cli_caps = pl[1];

        bool wants_audio = (cli_caps != 0U) && !s_rl.cfg.no_audio;

        c->profile = eff_prof;
        if (wants_audio) {
            c->codec = negotiate_codec(eff_prof, cli_caps);
            if (c->codec == REMOTE_CODEC_OPUS && !srv_opus_acquire()) {
                c->codec = REMOTE_CODEC_ADPCM;
            }
            c->has_audio = (c->codec != REMOTE_CODEC_NONE);
            if (c->has_audio && s_rl.srv_audio_cnt == 0) {
                audio_ring_reset();
            }
        } else {
            c->codec     = REMOTE_CODEC_NONE;
            c->has_audio = false;
        }

        const cat_rig_state_t *cur_rig = cat_engine_get_state();
        s_rl.rig_online = (cur_rig && cur_rig->online);
        c->session_id         = alloc_srv_session_id(now_ms);
        c->welcomed           = true;
        c->connected_since_ms = now_ms;
        memset(&c->udp_loss, 0, sizeof(c->udp_loss));
        if (!was_any) {
            s_rl.connected_since_ms = now_ms;
        }

        uint8_t w[10];
        w[0] = 1U;
        w[1] = (uint8_t)eff_prof;
        w[2] = (uint8_t)c->codec;
        w[3] = s_rl.local_sdr_present ? 1U : 0U;
        wire_wr_u16(w + 4, (uint16_t)(timeout_ms_for_profile(eff_prof) / 1000U));
        wire_wr_u32(w + 6, c->session_id);

        if (!srv_send_tcp(slot, RL_TCP_WELCOME, w, sizeof(w))) {
            return;
        }

        srv_refresh_status();
        printf("[REMOTE] SERVER client #%d connected: %s (%s / %s) [%d/%d active, %d audio]\n",
               slot + 1, c->peer_ip,
               remote_link_profile_str(c->profile),
               remote_link_codec_str(c->codec),
               srv_welcomed_count(), RL_MAX_SRV_CLIENTS, s_rl.srv_audio_cnt);
        fflush(stdout);

        uint8_t rbuf[RL_RIG_WIRE_SZ];
        pack_rig_state(cat_engine_get_state(), rbuf);
        if (!srv_send_tcp(slot, RL_TCP_RIG_STATE, rbuf, sizeof(rbuf))) {
            return;
        }
        if (!was_any) {
            memcpy(s_rl.last_rig_wire, rbuf, RL_RIG_WIRE_SZ);
            s_rl.last_rig_wire_valid = true;
            s_rl.last_state_tx_ms = now_ms;
        }

        const amp_status_t *ast = amp_client_get_status();
        uint8_t abuf[RL_AMP_WIRE_SZ];
        pack_amp_state(ast, abuf);
        if (!srv_send_tcp(slot, RL_TCP_AMP_STATE, abuf, sizeof(abuf))) {
            return;
        }
        if (!was_any) {
            s_rl.last_amp_sent_state   = (int)ast->state;
            s_rl.last_amp_sent_pwr     = ast->power_level;
            s_rl.last_amp_sent_flash   = ast->disconnect_flash_on;
            s_rl.last_amp_sent_ws_conn   = ast->ws_connected;
            s_rl.last_amp_sent_fast_link = ast->fast_link;
            s_rl.last_amp_sent_fault     = ast->fault_type;
            s_rl.last_amp_sent_block   = ast->block_reason;
            s_rl.last_amp_sent_fval    = ast->fault_val_x10;
            s_rl.last_amp_state_tx_ms  = now_ms;
            s_rl.amp_state_dirty       = false;
        }

        srv_refresh_status();
        notify_status();
    } else if (!c->welcomed) {
        drop_server_client(slot, false);
    } else if (type == RL_TCP_CAT_CMD && plen > 0 && plen < 128U) {
        char cmd[128];
        memcpy(cmd, pl, plen);
        cmd[plen] = '\0';
        if (srv_other_owns_tx_ctrl(slot, now_ms) && cat_cmd_is_tx_disruptive(cmd)) {
            printf("[REMOTE] Blocked CAT '%s' from client #%d (another client owns TX)\n",
                   cmd, slot + 1);
            fflush(stdout);
            return;
        }
        bool owner_changed = false;
        if (cat_cmd_keys_tx(cmd)) {
            if (s_rl.tx_owner_slot != slot) owner_changed = true;
            s_rl.tx_owner_slot   = slot;
            s_rl.tx_owner_set_ms = now_ms;
            if (cat_cmd_keys_mic_tx(cmd, plen) && c->has_audio) {
                const cat_rig_state_t *rig_now = cat_engine_get_state();
                bool busy_other = (s_rl.tx_audio_owner_slot >= 0 &&
                                   s_rl.tx_audio_owner_slot != slot &&
                                   rig_now && rig_now->is_tx);
                if (!busy_other) {
                    if (s_rl.tx_audio_owner_slot != slot) owner_changed = true;
                    s_rl.tx_audio_owner_slot   = slot;
                    s_rl.tx_audio_owner_set_ms = now_ms;
                    s_rl.tx_audio_last_udp_ms  = now_ms;
                    s_rl.tx_audio_owner_by_cat = true;
                }
            } else if (!cat_cmd_keys_mic_tx(cmd, plen) && s_rl.tx_audio_owner_slot >= 0) {
                /* PB01..5 DVS / AC002 tune: clear client mic lock */
                s_rl.tx_audio_owner_slot   = -1;
                s_rl.tx_audio_owner_by_cat = false;
                owner_changed = true;
            }
        } else if (cat_cmd_unkeys_tx(cmd)) {
            if (s_rl.tx_owner_slot == slot) {
                s_rl.tx_owner_slot = -1;
                owner_changed = true;
            }
            if (s_rl.tx_audio_owner_slot == slot) {
                s_rl.tx_audio_owner_slot   = -1;
                s_rl.tx_audio_owner_by_cat = false;
                owner_changed = true;
            }
        }
        if (owner_changed) {
            srv_broadcast_rig_state_now(now_ms);
            if (c->tcp_fd < 0) return;
        }
        if (s_rl.cat_rx_cb) {
            s_rl.cat_rx_cb(cmd, s_rl.cat_ctx);
        } else {
            cat_engine_send_cmd(cmd);
        }
    } else if (type == RL_TCP_CTRL && plen >= 9U) {
        uint8_t ctype = pl[0];
        uint32_t a0 = wire_rd_u32(pl + 1);
        uint32_t a1 = wire_rd_u32(pl + 5);
        if (ctype == REMOTE_CTRL_ANALOG_METER) {
            c->analog_meter_active = (a0 != 0U);
            srv_sync_shared_modes();
        } else if (ctype == REMOTE_CTRL_QRM_CONSOLE) {
            bool en = (a0 != 0U);
            bool was_qrm = s_rl.srv_qrm_active;
            c->qrm_console_active = en;
            srv_sync_shared_modes();
            if (en && was_qrm) {
                /* Fresh 11-command DSP readback for newly joining QRM client */
                cat_engine_request_qrm_sync();
            }
        } else if (ctype == REMOTE_CTRL_TX_METER_SEL) {
            cat_engine_set_tx_meter_sel((uint8_t)a0);
        } else if (ctype == REMOTE_CTRL_QRM_SYNC) {
            cat_engine_request_qrm_sync();
        } else if (ctype == REMOTE_CTRL_SWR_RESET) {
            cat_engine_reset_swr_trip();
        } else if (ctype == REMOTE_CTRL_DVS_TOGGLE) {
            if (srv_other_owns_tx_ctrl(slot, now_ms)) return;
            bool changed = (s_rl.tx_owner_slot != slot);
            s_rl.tx_owner_slot   = slot;
            s_rl.tx_owner_set_ms = now_ms;
            if (s_rl.tx_audio_owner_slot >= 0) {
                s_rl.tx_audio_owner_slot   = -1;
                s_rl.tx_audio_owner_by_cat = false;
                changed = true;
            }
            if (changed) {
                srv_broadcast_rig_state_now(now_ms);
                if (c->tcp_fd < 0) return;
            }
            bool mute_tx = ((a0 >> 24) & 0x01U) != 0U;
            int bnk = (int)((a0 >> 16) & 0xFFU);
            int btn = (int)((a0 >> 8) & 0xFFU);
            uint8_t ch = (uint8_t)(a0 & 0xFFU);
            cat_engine_dvs_toggle(bnk, btn, ch, (uint16_t)a1, mute_tx);
        } else if (ctype == REMOTE_CTRL_DVS_STOP) {
            if (srv_other_owns_tx_ctrl(slot, now_ms)) return;
            if (s_rl.tx_owner_slot == slot) {
                s_rl.tx_owner_slot = -1;
                srv_broadcast_rig_state_now(now_ms);
                if (c->tcp_fd < 0) return;
            }
            cat_engine_dvs_stop();
        } else if (ctype == REMOTE_CTRL_AMP_BYPASS) {
            if (srv_other_owns_tx_ctrl(slot, now_ms)) return;
            (void)amp_client_toggle_bypass();
        } else if (ctype == REMOTE_CTRL_AMP_PWR_LVL) {
            if (srv_other_owns_tx_ctrl(slot, now_ms)) return;
            (void)amp_client_toggle_power_level();
        } else if (ctype == REMOTE_CTRL_AMP_POWER_OFF) {
            if (srv_other_owns_tx_ctrl(slot, now_ms)) return;
            (void)amp_client_power_off();
        }
    } else if (type == RL_TCP_SCOPE_CFG && plen >= RL_SCOPE_CFG_WIRE_SZ) {
        remote_scope_cfg_t nc;
        unpack_scope_cfg(pl, &nc);
        c->scope_cfg = nc;
        c->last_scope_seq = 0;
        if (nc.active) {
            s_rl.srv_scope_hw_owner = slot;
        }
        srv_sync_shared_modes();
    } else if (type == RL_TCP_DISCONNECT) {
        drop_server_client(slot, true);
    }
}

static void handle_client_tcp_frame(uint8_t type, const uint8_t *pl, uint16_t plen, uint32_t now_ms)
{
    s_rl.last_rx_ms = now_ms;

    if (type == RL_TCP_WELCOME && plen >= 10U) {
        if (pl[0] == 0U) {
            drop_client_session();
            return;
        }
        if (pl[2] > (uint8_t)REMOTE_CODEC_ADPCM) {
            drop_client_session();
            return;
        }
        if (s_rl.cfg.no_audio && pl[2] != (uint8_t)REMOTE_CODEC_NONE) {
            printf("[REMOTE] WARNING: Server negotiated %s despite client NO AUDIO (rebuild server to v37+)\n",
                   remote_link_codec_str((remote_codec_t)pl[2]));
            fflush(stdout);
        } else if (!s_rl.cfg.no_audio && pl[2] == (uint8_t)REMOTE_CODEC_NONE) {
            printf("[REMOTE] Server downgraded session to NO AUDIO (audio channel busy or disabled on server)\n");
            fflush(stdout);
        }
        s_rl.st.profile            = (pl[1] == 1U) ? REMOTE_PROF_WAN : REMOTE_PROF_LAN;
        s_rl.st.codec              = s_rl.cfg.no_audio ? REMOTE_CODEC_NONE : (remote_codec_t)pl[2];
#if !defined(HAVE_OPUS)
        if (s_rl.st.codec == REMOTE_CODEC_OPUS) {
            s_rl.st.codec = REMOTE_CODEC_ADPCM;
        }
#endif
        s_rl.st.remote_sdr_present = (pl[3] != 0U);
        s_rl.session_id            = wire_rd_u32(pl + 6);
        s_rl.st.connected = true;
        s_rl.connected_since_ms = now_ms;
        memset(&s_rl.udp_loss, 0, sizeof(s_rl.udp_loss));
        audio_ring_reset();
        codecs_init_for_codec(&s_rl.st.codec);
        if (s_rl.st.codec == REMOTE_CODEC_NONE) {
            audio_bridge_reset();
        }

        memset(&s_rl.peer_udp, 0, sizeof(s_rl.peer_udp));
        s_rl.peer_udp.sin_family = AF_INET;
        s_rl.peer_udp.sin_port   = htons(s_rl.cfg.port);
        if (s_rl.resolved_valid) {
            s_rl.peer_udp.sin_addr = s_rl.resolved_addr;
            s_rl.peer_udp_valid = true;
        } else if (inet_pton(AF_INET, s_rl.cfg.server_ip, &s_rl.peer_udp.sin_addr) == 1) {
            s_rl.peer_udp_valid = true;
        }
        printf("[REMOTE] CLIENT connected to %s:%u (%s / %s)\n",
               s_rl.st.peer_ip, (unsigned)s_rl.cfg.port,
               remote_link_profile_str(s_rl.st.profile),
               remote_link_codec_str(s_rl.st.codec));
        fflush(stdout);
        s_rl.last_hb_tx_ms = 0;
        recompute_quality();
        notify_status();
    } else if (type == RL_TCP_RIG_STATE && plen >= RL_RIG_WIRE_SZ) {
        cat_rig_state_t st;
        unpack_rig_state(pl, &st);
        s_rl.cli_tx_owner_sid = st.online ? wire_rd_u32(pl + 80) : 0U;
        uint32_t csid = st.online ? wire_rd_u32(pl + 84) : 0U;
        s_rl.cli_tx_ctrl_owner_sid = csid ? csid : s_rl.cli_tx_owner_sid;
        update_rig_online(st.online);
        cat_engine_apply_remote_state(&st, now_ms);
        update_cli_tx_gate(now_ms);
    } else if (type == RL_TCP_CAT_RX && plen >= 2U && plen < 128U) {
        cat_engine_apply_remote_frame((const char *)pl, plen, now_ms);
    } else if (type == RL_TCP_AMP_STATE && plen >= RL_AMP_WIRE_SZ) {
        amp_status_t ast;
        unpack_amp_state(pl, &ast);
        amp_client_apply_remote_state(&ast, now_ms);
    } else if (type == RL_TCP_DISCONNECT) {
        drop_client_session();
    }
}

typedef void (*rl_tcp_frame_fn_t)(int ctx_id, uint8_t type, const uint8_t *pl, uint16_t plen, uint32_t now_ms);
typedef void (*rl_tcp_drop_fn_t)(int ctx_id);

static void rl_tcp_rx_pump(int *fd_ptr, uint8_t *rx_buf, size_t rx_cap, size_t *rx_len,
                           int ctx_id, const char *peer_tag,
                           rl_tcp_frame_fn_t on_frame, rl_tcp_drop_fn_t on_drop,
                           uint32_t now_ms)
{
    for (int iter = 0; iter < 8 && *fd_ptr >= 0; iter++) {
        size_t space = rx_cap - *rx_len;
        if (space == 0) {
            *rx_len = 0;
            space = rx_cap;
        }
        ssize_t n = recv(*fd_ptr, rx_buf + *rx_len, space, 0);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            on_drop(ctx_id);
            break;
        }
        if (n == 0) {
            on_drop(ctx_id);
            break;
        }
        s_rl.bytes_rx_win += (uint32_t)n;
        *rx_len += (size_t)n;

        while (*fd_ptr >= 0 && *rx_len >= RL_TCP_HDR_SZ) {
            if (rx_buf[0] != RL_MAGIC0 || rx_buf[1] != RL_MAGIC1 ||
                rx_buf[2] != RL_PROTO_VER) {
                printf("[REMOTE] Corrupt TCP frame header (%s) - dropping\n", peer_tag);
                fflush(stdout);
                on_drop(ctx_id);
                break;
            }
            uint8_t  type = rx_buf[3];
            uint16_t plen = wire_rd_u16(rx_buf + 6);
            if (plen > RL_MAX_TCP_PAYLOAD) {
                printf("[REMOTE] Oversized TCP frame (%u B, %s) - dropping\n",
                       (unsigned)plen, peer_tag);
                fflush(stdout);
                on_drop(ctx_id);
                break;
            }
            size_t total = RL_TCP_HDR_SZ + (size_t)plen;
            if (*rx_len < total) break;

            on_frame(ctx_id, type, rx_buf + RL_TCP_HDR_SZ, plen, now_ms);
            if (*fd_ptr < 0) break;

            size_t rem = *rx_len - total;
            if (rem > 0) {
                memmove(rx_buf, rx_buf + total, rem);
            }
            *rx_len = rem;
        }
    }
}

static void srv_tcp_drop_cb(int slot) { drop_server_client(slot, true); }
static void cli_tcp_drop_cb(int unused) { (void)unused; drop_client_session(); }
static void cli_tcp_frame_cb(int unused, uint8_t type, const uint8_t *pl, uint16_t plen, uint32_t now_ms)
{
    (void)unused;
    handle_client_tcp_frame(type, pl, plen, now_ms);
}

static bool rl_fd_is_ready(int fd, const int *ready_fds, int ready_cnt)
{
    if (ready_cnt < 0) return true;
    if (fd < 0 || !ready_fds) return false;
    for (int i = 0; i < ready_cnt; i++) {
        if (ready_fds[i] == fd) return true;
    }
    return false;
}

static void poll_server_tcp_rx(uint32_t now_ms, const int *ready_fds, int ready_cnt)
{
    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        rl_srv_client_t *c = &s_rl.srv[i];
        if (c->tcp_fd < 0) continue;
        if (!rl_fd_is_ready(c->tcp_fd, ready_fds, ready_cnt)) continue;
        rl_tcp_rx_pump(&c->tcp_fd, c->tcp_rx_buf, sizeof(c->tcp_rx_buf), &c->tcp_rx_len,
                       i, c->peer_ip, handle_server_tcp_frame, srv_tcp_drop_cb, now_ms);
    }
}

static void poll_client_tcp_rx(uint32_t now_ms)
{
    if (s_rl.tcp_fd < 0) return;

    if (s_rl.tcp_connecting) {
        fd_set wfds, efds;
        FD_ZERO(&wfds);
        FD_ZERO(&efds);
        FD_SET(s_rl.tcp_fd, &wfds);
        FD_SET(s_rl.tcp_fd, &efds);
        struct timeval tv = { 0, 0 };
        int r = select(s_rl.tcp_fd + 1, NULL, &wfds, &efds, &tv);
        if (r < 0) {
            if (errno != EINTR) {
                drop_client_session();
            }
            return;
        }
        if (r == 0) {
            return; /* SYN/SYN-ACK still in flight */
        }
        int err = 0;
        socklen_t elen = sizeof(err);
        if (FD_ISSET(s_rl.tcp_fd, &efds) ||
            getsockopt(s_rl.tcp_fd, SOL_SOCKET, SO_ERROR, &err, &elen) != 0 ||
            err != 0) {
            drop_client_session();
            return;
        }
        s_rl.tcp_connecting = false;
        set_tcp_opts(s_rl.tcp_fd);
        uint8_t hello[8];
        hello[0] = (uint8_t)s_rl.cfg.profile;
        hello[1] = local_codec_caps();
        wire_wr_u16(hello + 2, (uint16_t)(active_timeout_ms() / 1000U));
        wire_wr_u32(hello + 4, 0U);
        if (cli_send_tcp(RL_TCP_HELLO, hello, sizeof(hello))) {
            s_rl.last_rx_ms = now_ms;
        }
        return;
    }

    rl_tcp_rx_pump(&s_rl.tcp_fd, s_rl.tcp_rx_buf, sizeof(s_rl.tcp_rx_buf), &s_rl.tcp_rx_len,
                   0, "link", cli_tcp_frame_cb, cli_tcp_drop_cb, now_ms);
}

static void rl_update_audio_jitter(float expected_ms, uint32_t now_ms)
{
    if (s_rl.last_audio_rx_ms != 0U) {
        float dt = (float)(now_ms - s_rl.last_audio_rx_ms);
        float d = dt - expected_ms;
        if (d < 0.0f) d = -d;
        if (d < 200.0f) {
            s_rl.jitter_est_ms += (d - s_rl.jitter_est_ms) * 0.125f;
            s_rl.st.jitter_ms = (uint16_t)(s_rl.jitter_est_ms + 0.5f);
        }
    }
    s_rl.last_audio_rx_ms = now_ms;
}

static size_t handle_audio_udp_rx(uint8_t type, const uint8_t *pl, uint16_t plen,
                                  uint16_t missed, uint32_t now_ms)
{
    (void)missed;
    int16_t *mono = s_rl.audio_mono_tmp;
    size_t n_dec = 0;
    float expected_ms = 20.0f;

    if (type == RL_UDP_AUDIO_PCM16 && plen >= 4U && (plen & 1U) == 0U) {
        size_t n_smps = plen / 2U;
        if (n_smps <= RL_WAN_FRAME_SMPS) {
            for (size_t i = 0; i < n_smps; i++) {
                mono[i] = wire_rd_i16(pl + i * 2U);
            }
            expected_ms = (float)n_smps * 1000.0f / (float)RL_AUDIO_RATE_HZ;
            n_dec = n_smps;
        }
    }
#if defined(HAVE_OPUS)
    else if (type == RL_UDP_AUDIO_OPUS && s_rl.opus_dec && plen > 0) {
        if (missed > 0 && missed <= 2U) {
            int n_plc = opus_decode(s_rl.opus_dec, NULL, 0, mono, (int)RL_WAN_FRAME_SMPS, 0);
            if (n_plc > 0) push_decoded_16k_mono_to_bridge(mono, (size_t)n_plc);
        }
        int n = opus_decode(s_rl.opus_dec, pl, (opus_int32)plen, mono, (int)RL_WAN_FRAME_SMPS, 0);
        if (n > 0) n_dec = (size_t)n;
    }
#endif
    else if (type == RL_UDP_AUDIO_ADPCM && plen >= 4U) {
        n_dec = ima_decode_block(pl, plen, mono, RL_WAN_FRAME_SMPS);
    }

    if (n_dec > 0U) {
        rl_update_audio_jitter(expected_ms, now_ms);
        push_decoded_16k_mono_to_bridge(mono, n_dec);
    }
    return n_dec;
}

static void poll_udp_rx(uint32_t now_ms)
{
    if (s_rl.udp_fd < 0) return;

    uint8_t *buf = s_rl.udp_rx_buf;
    for (int iter = 0; iter < 48; iter++) {
        struct sockaddr_in src;
        socklen_t slen = sizeof(src);
        ssize_t n = recvfrom(s_rl.udp_fd, buf, sizeof(s_rl.udp_rx_buf), 0,
                             (struct sockaddr *)&src, &slen);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            break;
        }
        if (n < (ssize_t)RL_UDP_HDR_SZ) continue;
        if (buf[0] != RL_MAGIC0 || buf[1] != RL_MAGIC1 || buf[2] != RL_PROTO_VER) continue;

        uint8_t  type = buf[3];
        uint32_t sid  = wire_rd_u32(buf + 4);
        uint16_t seq  = wire_rd_u16(buf + 8);
        uint16_t plen = wire_rd_u16(buf + 10);
        if (plen > RL_MAX_UDP_PAYLOAD || (size_t)n < RL_UDP_HDR_SZ + (size_t)plen) continue;

        const uint8_t *pl = buf + RL_UDP_HDR_SZ;

        if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
            int slot = find_srv_slot_by_sid(sid);
            if (slot < 0) continue;
            rl_srv_client_t *c = &s_rl.srv[slot];

            s_rl.bytes_rx_win += (uint32_t)n;
            c->last_rx_ms = now_ms;
            c->peer_udp = src;
            c->peer_udp_valid = true;

            uint16_t missed = 0;
            if (!rl_udp_loss_track(&c->udp_loss, seq, &missed)) continue;

            if (type == RL_UDP_HB_PING && plen >= 8U) {
                uint8_t pong[10];
                memcpy(pong, pl, 4);
                wire_wr_u32(pong + 4, now_ms);
                wire_wr_u16(pong + 8, c->udp_loss.loss_pct_x10);
                udp_send_slot(c, RL_UDP_HB_PONG, pong, sizeof(pong));
            } else if (type == RL_UDP_AUDIO_PCM16 || type == RL_UDP_AUDIO_OPUS || type == RL_UDP_AUDIO_ADPCM) {
                const cat_rig_state_t *rig_now = cat_engine_get_state();
                if (!c->has_audio || !s_rl.rig_online || s_rl.cfg.no_audio ||
                    (rig_now && rig_now->dvs_in_tx)) {
                    continue;
                }
                if (s_rl.tx_audio_owner_slot < 0) {
                    s_rl.tx_audio_owner_slot   = slot;
                    s_rl.tx_audio_owner_set_ms = now_ms;
                    s_rl.tx_audio_last_udp_ms  = now_ms;
                    s_rl.tx_audio_owner_by_cat = false;
                    srv_broadcast_rig_state_now(now_ms);
                    if (c->tcp_fd < 0) continue;
                } else if (s_rl.tx_audio_owner_slot != slot) {
                    continue;
                } else {
                    s_rl.tx_audio_last_udp_ms = now_ms;
                }
#if defined(HAVE_OPUS)
                if (type == RL_UDP_AUDIO_OPUS && s_rl.opus_dec && s_rl.last_opus_dec_slot != slot) {
                    (void)opus_decoder_ctl(s_rl.opus_dec, OPUS_RESET_STATE);
                    s_rl.last_opus_dec_slot = slot;
                }
#endif
                size_t n_dec = handle_audio_udp_rx(type, pl, plen, missed, now_ms);
                srv_update_tx_bridge_state(rig_now);
                if (s_rl.srv_tx_bridge_on && s_rl.tx_audio_owner_slot == slot) {
                    srv_bridge_tx_audio_to_listeners(slot, type, pl, plen,
                                                     s_rl.audio_mono_tmp, n_dec);
                }
            }
            continue;
        }

        if (!s_rl.st.connected || sid != s_rl.session_id) continue;

        s_rl.bytes_rx_win += (uint32_t)n;
        s_rl.last_rx_ms = now_ms;

        uint16_t missed = 0;
        if (!rl_udp_loss_track(&s_rl.udp_loss, seq, &missed)) continue;

        if (type == RL_UDP_HB_PONG && plen >= 10U) {
            uint32_t sent_ms = wire_rd_u32(pl);
            uint32_t rtt = now_ms - sent_ms;
            if (rtt < 5000U) {
                if (s_rl.rtt_est_ms <= 0.1f) s_rl.rtt_est_ms = (float)rtt;
                else s_rl.rtt_est_ms += 0.25f * ((float)rtt - s_rl.rtt_est_ms);
                s_rl.st.rtt_ms = (uint16_t)(s_rl.rtt_est_ms + 0.5f);
            }
            recompute_quality();
        } else if (type == RL_UDP_AUDIO_PCM16 || type == RL_UDP_AUDIO_OPUS || type == RL_UDP_AUDIO_ADPCM) {
            if (!s_rl.rig_online || s_rl.cfg.no_audio || s_rl.st.codec == REMOTE_CODEC_NONE) continue;
            (void)handle_audio_udp_rx(type, pl, plen, missed, now_ms);
        } else if (type == RL_UDP_FAST_METER && plen >= 8U) {
            uint8_t flags = pl[7];
            uint8_t mmask = (flags & 0x80U)
                                ? (uint8_t)((flags >> 3) & 0x0FU)
                                : (uint8_t)(CAT_METER_BIT_RM0 | CAT_METER_BIT_PO |
                                            CAT_METER_BIT_SWR | CAT_METER_BIT_ALC);
            cat_engine_apply_remote_meters(pl[0], pl[1], pl[2], pl[3], pl[4], pl[5], pl[6],
                                           (flags & 1U) != 0, (flags & 2U) != 0, (flags & 4U) != 0,
                                           mmask, now_ms);
            update_cli_tx_gate(now_ms);
        } else if (type == RL_UDP_AMP_RF && plen >= 10U) {
            amp_client_apply_remote_rf(wire_rd_u16(pl + 0), wire_rd_u16(pl + 2),
                                       wire_rd_u16(pl + 4), wire_rd_u16(pl + 6),
                                       wire_rd_u16(pl + 8), now_ms);
        } else if (type == RL_UDP_SCOPE_ROW && plen >= 12U) {
            uint32_t srate  = wire_rd_u32(pl + 0);
            uint16_t vx0    = wire_rd_u16(pl + 4);
            uint16_t vx1    = wire_rd_u16(pl + 6);
            uint8_t  sflags = pl[8];
            uint16_t n_cols = wire_rd_u16(pl + 10);
            if ((size_t)plen >= 12U + (size_t)n_cols &&
                (n_cols == SCOPE_DISP_W || n_cols == SCOPE_DISP_W / 2U)) {
                const uint8_t *cols = pl + 12U;
                if (n_cols == SCOPE_DISP_W) {
                    memcpy(s_cli_scope_frame.levels, cols, SCOPE_DISP_W);
                } else {
                    /* Linear 2x horizontal upscale from 480 -> 960 */
                    for (uint16_t i = 0; i < n_cols; i++) {
                        uint8_t c0 = cols[i];
                        uint8_t c1 = (i + 1U < n_cols) ? cols[i + 1U] : c0;
                        s_cli_scope_frame.levels[i * 2U]      = c0;
                        s_cli_scope_frame.levels[i * 2U + 1U] = (uint8_t)(((uint16_t)c0 + (uint16_t)c1) >> 1);
                    }
                }
                for (uint16_t x = 0; x < SCOPE_DISP_W; x++) {
                    s_cli_scope_frame.valid[x] = (vx0 < SCOPE_DISP_W && x >= vx0 && x <= vx1) ? 1U : 0U;
                }
                s_cli_scope_frame.sample_rate_hz = srate;
                s_cli_scope_frame.live_hw        = (sflags & 1U) != 0U;
                s_cli_scope_frame.hi_res         = (sflags & 2U) != 0U;
                s_cli_scope_frame.seq++;
            }
        }
    }
}

static bool open_server_sockets(uint16_t port)
{
    int lfd = socket(AF_INET, SOCK_STREAM, 0);
    if (lfd < 0) return false;
    int one = 1;
    (void)setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    set_nonblock(lfd);

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(port);

    if (bind(lfd, (struct sockaddr *)&addr, sizeof(addr)) != 0 ||
        listen(lfd, RL_MAX_SRV_CLIENTS) != 0) {
        close(lfd);
        return false;
    }

    int ufd = socket(AF_INET, SOCK_DGRAM, 0);
    if (ufd < 0) {
        close(lfd);
        return false;
    }
    (void)setsockopt(ufd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    set_nonblock(ufd);
    if (bind(ufd, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        close(ufd);
        close(lfd);
        return false;
    }

    s_rl.tcp_listen_fd = lfd;
    s_rl.udp_fd        = ufd;
    printf("[REMOTE] SERVER listening on 0.0.0.0:%u (TCP + UDP, up to %d clients, multi-client audio)\n",
           (unsigned)port, RL_MAX_SRV_CLIENTS);
    fflush(stdout);
    return true;
}

static bool resolve_ipv4_host(const char *host, struct in_addr *out_addr)
{
    if (!host || !host[0] || !out_addr) return false;
    if (inet_pton(AF_INET, host, out_addr) == 1) {
        return true;
    }
    struct addrinfo hints;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    struct addrinfo *res = NULL;
    if (getaddrinfo(host, NULL, &hints, &res) != 0 || !res) {
        return false;
    }
    *out_addr = ((struct sockaddr_in *)res->ai_addr)->sin_addr;
    freeaddrinfo(res);
    return true;
}

static void start_client_connect(uint32_t now_ms)
{
    if (s_rl.tcp_fd >= 0 || s_rl.cfg.server_ip[0] == '\0') return;
    s_rl.last_reconnect_ms = now_ms;

    if (s_rl.udp_fd < 0) {
        int ufd = socket(AF_INET, SOCK_DGRAM, 0);
        if (ufd >= 0) {
            set_nonblock(ufd);
            s_rl.udp_fd = ufd;
        }
    }

    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port   = htons(s_rl.cfg.port);
    if (!resolve_ipv4_host(s_rl.cfg.server_ip, &dst.sin_addr)) {
        printf("[REMOTE] Failed to resolve host '%s'\n", s_rl.cfg.server_ip);
        fflush(stdout);
        return;
    }
    s_rl.resolved_addr  = dst.sin_addr;
    s_rl.resolved_valid = true;

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return;
    set_nonblock(fd);

    int rc = connect(fd, (struct sockaddr *)&dst, sizeof(dst));
    if (rc < 0 && errno != EINPROGRESS) {
        close(fd);
        return;
    }

    s_rl.tcp_fd = fd;
    s_rl.tcp_connecting = (rc != 0);
    s_rl.last_rx_ms = now_ms;
    inet_ntop(AF_INET, &dst.sin_addr, s_rl.st.peer_ip, sizeof(s_rl.st.peer_ip));

    if (!s_rl.tcp_connecting) {
        set_tcp_opts(s_rl.tcp_fd);
        uint8_t hello[8];
        hello[0] = (uint8_t)s_rl.cfg.profile;
        hello[1] = local_codec_caps();
        wire_wr_u16(hello + 2, (uint16_t)(active_timeout_ms() / 1000U));
        wire_wr_u32(hello + 4, 0U);
        (void)cli_send_tcp(RL_TCP_HELLO, hello, sizeof(hello));
    }
}

static void audio_tap_adapter(const int16_t *pcm, size_t frames, void *ctx)
{
    (void)ctx;
    remote_link_audio_in_48k_stereo(pcm, frames);
}

void remote_link_init(remote_cat_rx_cb_t cat_rx_cb, void *cat_ctx)
{
    memset(&s_rl, 0, sizeof(s_rl));
    memset(&s_srv_scope_snap, 0, sizeof(s_srv_scope_snap));
    memset(&s_cli_scope_frame, 0, sizeof(s_cli_scope_frame));
    memset(s_aud_ring, 0, sizeof(s_aud_ring));
    RL_MUTEX_INIT(s_rl.aud_lock);
    srv_init_slots();
    s_rl.tcp_listen_fd       = -1;
    s_rl.tcp_fd              = -1;
    s_rl.udp_fd              = -1;
    s_rl.last_amp_sent_state = -1;
    s_rl.last_amp_sent_pwr   = 255U;
    s_rl.cat_rx_cb     = cat_rx_cb;
    s_rl.cat_ctx       = cat_ctx;
    s_rl.inited        = true;
}

void remote_link_set_status_cb(remote_status_cb_t st_cb, void *ctx)
{
    s_rl.status_cb  = st_cb;
    s_rl.status_ctx = ctx;
}

void remote_link_apply_config(const panel_remote_cfg_t *cfg, uint32_t now_ms)
{
    if (!s_rl.inited || !cfg) return;

    bool prof_matters = (cfg->role == REMOTE_ROLE_CLIENT);
    bool changed = (cfg->role != s_rl.cfg.role) ||
                   (prof_matters && cfg->profile != s_rl.cfg.profile) ||
                   (cfg->no_audio != s_rl.cfg.no_audio) ||
                   (cfg->port != s_rl.cfg.port) ||
                   (prof_matters && strncmp(cfg->server_ip, s_rl.cfg.server_ip, sizeof(s_rl.cfg.server_ip)) != 0);

    s_rl.cfg = *cfg;
    if (s_rl.cfg.port == 0U) s_rl.cfg.port = REMOTE_DEFAULT_PORT;
    if (s_rl.cfg.lan_timeout_sec == 0U) s_rl.cfg.lan_timeout_sec = REMOTE_DEFAULT_LAN_TMO_SEC;
    if (s_rl.cfg.wan_timeout_sec == 0U) s_rl.cfg.wan_timeout_sec = REMOTE_DEFAULT_WAN_TMO_SEC;

    s_rl.st.role    = s_rl.cfg.role;
    s_rl.st.profile = s_rl.cfg.profile;

    if (!changed && (s_rl.cfg.role == REMOTE_ROLE_LOCAL ||
                     s_rl.tcp_listen_fd >= 0 || s_rl.tcp_fd >= 0)) {
        recompute_quality();
        notify_status();
        return;
    }

    server_safety_disarm_if_tx();
    close_all_sockets();

    if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        audio_bridge_set_rx_ring_enabled(false);
        audio_bridge_set_rx_tap(s_rl.cfg.no_audio ? NULL : audio_tap_adapter, NULL);
        audio_bridge_set_tx_tap(NULL, NULL);
        cat_engine_set_remote_client_mode(false);
        amp_client_set_remote_client_mode(false);
        (void)open_server_sockets(s_rl.cfg.port);
    } else if (s_rl.cfg.role == REMOTE_ROLE_CLIENT) {
        audio_bridge_set_rx_ring_enabled(true);
        audio_bridge_set_rx_tap(NULL, NULL);
        audio_bridge_set_tx_tap(s_rl.cfg.no_audio ? NULL : audio_tap_adapter, NULL);
        cat_engine_set_remote_client_mode(true);
        amp_client_set_remote_client_mode(true);
        start_client_connect(now_ms);
    } else {
        audio_bridge_set_rx_ring_enabled(true);
        audio_bridge_set_rx_tap(NULL, NULL);
        audio_bridge_set_tx_tap(NULL, NULL);
        cat_engine_set_remote_client_mode(false);
        amp_client_set_remote_client_mode(false);
    }

    recompute_quality();
    notify_status();
}

void remote_link_force_reconnect(uint32_t now_ms)
{
    if (!s_rl.inited || s_rl.cfg.role == REMOTE_ROLE_LOCAL) return;

    server_safety_disarm_if_tx();
    close_all_sockets();
    s_rl.resolved_valid = false;

    if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        (void)open_server_sockets(s_rl.cfg.port);
    } else if (s_rl.cfg.role == REMOTE_ROLE_CLIENT) {
        start_client_connect(now_ms);
    }

    recompute_quality();
    notify_status();
}

void remote_link_tick_ex(uint32_t now_ms, const int *ready_fds, int ready_cnt)
{
    s_rl.last_tick_ms = now_ms;
    if (!s_rl.inited || s_rl.cfg.role == REMOTE_ROLE_LOCAL) return;

    if (s_rl.cfg.role == REMOTE_ROLE_SERVER && s_rl.tcp_listen_fd >= 0 &&
        rl_fd_is_ready(s_rl.tcp_listen_fd, ready_fds, ready_cnt)) {
        for (int a = 0; a < RL_MAX_SRV_CLIENTS; a++) {
            struct sockaddr_in cli;
            socklen_t clen = sizeof(cli);
            int cfd = accept(s_rl.tcp_listen_fd, (struct sockaddr *)&cli, &clen);
            if (cfd < 0) break;

            int free_slot = -1;
            for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
                if (s_rl.srv[i].tcp_fd < 0) {
                    free_slot = i;
                    break;
                }
            }
            if (free_slot < 0) {
                char rej_ip[40];
                inet_ntop(AF_INET, &cli.sin_addr, rej_ip, sizeof(rej_ip));
                printf("[REMOTE] SERVER full (%d/%d) - rejecting %s\n",
                       RL_MAX_SRV_CLIENTS, RL_MAX_SRV_CLIENTS, rej_ip);
                fflush(stdout);
                uint8_t rej[10];
                memset(rej, 0, sizeof(rej));
                (void)tcp_send_raw(cfd, NULL, RL_TCP_WELCOME, rej, sizeof(rej));
                close(cfd);
            } else {
                set_nonblock(cfd);
                set_tcp_opts(cfd);
                rl_srv_client_t *c = &s_rl.srv[free_slot];
                memset(c, 0, sizeof(*c));
                c->tcp_fd     = cfd;
                c->welcomed   = false;
                c->last_rx_ms = now_ms;
                inet_ntop(AF_INET, &cli.sin_addr, c->peer_ip, sizeof(c->peer_ip));
            }
        }
    }

    if (s_rl.cfg.role == REMOTE_ROLE_CLIENT && s_rl.tcp_fd < 0) {
        if ((now_ms - s_rl.last_reconnect_ms) >= RL_RECONNECT_MS) {
            start_client_connect(now_ms);
        }
    }

    const cat_rig_state_t *rig_now = cat_engine_get_state();
    update_rig_online(rig_now && rig_now->online);
    if (s_rl.cfg.role == REMOTE_ROLE_SERVER && rig_now) {
        bool now_tx = (rig_now->is_tx || rig_now->dvs_active);
        bool aud_owner_cleared = false;
        if (s_rl.srv_prev_tx && !now_tx) {
            if (s_rl.tx_owner_slot >= 0) {
                s_rl.tx_owner_slot = -1;
                aud_owner_cleared = true;
            }
            if (s_rl.tx_audio_owner_slot >= 0) {
                s_rl.tx_audio_owner_slot   = -1;
                s_rl.tx_audio_owner_by_cat = false;
                aud_owner_cleared = true;
            }
        } else if (!now_tx) {
            if (s_rl.tx_owner_slot >= 0 && (now_ms - s_rl.tx_owner_set_ms) >= 2000U) {
                s_rl.tx_owner_slot = -1;
                aud_owner_cleared = true;
            }
            if (s_rl.tx_audio_owner_slot >= 0) {
                uint32_t limit = s_rl.tx_audio_owner_by_cat ? 2000U : RL_TX_AUD_IDLE_MS;
                uint32_t ref_ms = s_rl.tx_audio_owner_by_cat ? s_rl.tx_audio_owner_set_ms : s_rl.tx_audio_last_udp_ms;
                if ((now_ms - ref_ms) >= limit) {
                    s_rl.tx_audio_owner_slot   = -1;
                    s_rl.tx_audio_owner_by_cat = false;
                    aud_owner_cleared = true;
                }
            }
        }
        if (rig_now->dvs_in_tx && s_rl.tx_audio_owner_slot >= 0) {
            s_rl.tx_audio_owner_slot   = -1;
            s_rl.tx_audio_owner_by_cat = false;
            aud_owner_cleared = true;
        }
        s_rl.srv_prev_tx = now_tx;
        if (aud_owner_cleared) {
            srv_broadcast_rig_state_now(now_ms);
        }
        srv_update_tx_bridge_state(rig_now);
    }

    if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        poll_server_tcp_rx(now_ms, ready_fds, ready_cnt);
    } else if (s_rl.tcp_connecting || rl_fd_is_ready(s_rl.tcp_fd, ready_fds, ready_cnt)) {
        poll_client_tcp_rx(now_ms);
    }
    if (rl_fd_is_ready(s_rl.udp_fd, ready_fds, ready_cnt)) {
        poll_udp_rx(now_ms);
    }

    if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
            rl_srv_client_t *c = &s_rl.srv[i];
            if (c->tcp_fd < 0) continue;
            uint32_t tmo = c->welcomed ? timeout_ms_for_profile(c->profile) : RL_HELLO_TMO_MS;
            if ((now_ms - c->last_rx_ms) > tmo) {
                printf("[REMOTE] SERVER client #%d (%s) timeout (>%us) - dropping\n",
                       i + 1, c->peer_ip, (unsigned)(tmo / 1000U));
                fflush(stdout);
                drop_server_client(i, true);
            }
        }
    } else if (s_rl.tcp_fd >= 0) {
        uint32_t tmo = active_timeout_ms();
        if ((now_ms - s_rl.last_rx_ms) > tmo) {
            printf("[REMOTE] Session timeout (>%us) - dropping link\n", (unsigned)(tmo / 1000U));
            fflush(stdout);
            drop_client_session();
        }
    }

    if (s_rl.st.connected && s_rl.cfg.role == REMOTE_ROLE_CLIENT && s_rl.peer_udp_valid) {
        uint32_t hb_int = (s_rl.st.profile == REMOTE_PROF_WAN) ? RL_HB_WAN_MS : RL_HB_LAN_MS;
        if (s_rl.last_hb_tx_ms == 0U || (now_ms - s_rl.last_hb_tx_ms) >= hb_int) {
            s_rl.last_hb_tx_ms = now_ms;
            uint8_t ping[8];
            wire_wr_u32(ping + 0, now_ms);
            wire_wr_u16(ping + 4, s_rl.st.loss_pct_x10);
            wire_wr_u16(ping + 6, s_rl.st.jitter_ms);
            udp_send_client(RL_UDP_HB_PING, ping, sizeof(ping));
        }
    }

    if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        srv_update_tx_bridge_state(cat_engine_get_state());
    }
    update_cli_tx_gate(now_ms);
    pump_outgoing_audio();
    pump_server_scope(now_ms);

    if (s_rl.cfg.role == REMOTE_ROLE_SERVER && s_rl.st.connected) {
        if (s_rl.amp_state_dirty && (now_ms - s_rl.last_amp_state_tx_ms) >= 250U) {
            srv_broadcast_amp_state_tcp(amp_client_get_status(), now_ms);
        }

        for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
            rl_srv_client_t *c = &s_rl.srv[i];
            if (c->tcp_fd < 0 || !c->welcomed || !c->peer_udp_valid) continue;
            uint32_t min_m = (c->profile == REMOTE_PROF_WAN) ? RL_METER_WAN_MS : RL_METER_LAN_MS;

            if (c->meter_acc.pending &&
                (c->last_meter_tx_ms == 0U || (now_ms - c->last_meter_tx_ms) >= min_m)) {
                uint8_t m[8];
                m[0] = c->meter_acc.rm0_raw;
                m[1] = c->meter_acc.rm0_peak_raw;
                m[2] = c->meter_acc.po_raw;
                m[3] = c->meter_acc.swr_raw;
                m[4] = c->meter_acc.alc_raw;
                m[5] = c->meter_acc.po_peak_raw;
                m[6] = c->meter_acc.alc_peak_raw;
                m[7] = (uint8_t)((c->meter_acc.flags & 0x07U) | 0x80U |
                                 ((c->meter_acc.rx_mask & 0x0FU) << 3));
                c->last_meter_tx_ms = (now_ms == 0U) ? 1U : now_ms;
                c->meter_acc.pending = false;
                udp_send_slot(c, RL_UDP_FAST_METER, m, sizeof(m));
            }

            if (c->amp_rf_acc.pending &&
                (c->last_amp_rf_tx_ms == 0U || (now_ms - c->last_amp_rf_tx_ms) >= min_m)) {
                rl_amp_rf_acc_t *acc = &c->amp_rf_acc;
                uint8_t rf[10];
                wire_wr_u16(rf + 0, acc->in_fwd_x10);
                wire_wr_u16(rf + 2, acc->out_fwd_x10);
                wire_wr_u16(rf + 4, acc->out_rev_x10);
                wire_wr_u16(rf + 6, acc->out_fwd_peak_x10);
                wire_wr_u16(rf + 8, acc->swr_x100);
                c->last_amp_rf_tx_ms = (now_ms == 0U) ? 1U : now_ms;
                bool need_tail = acc->has_tail &&
                                 (acc->tail_in_fwd_x10 != acc->in_fwd_x10 ||
                                  acc->tail_out_fwd_x10 != acc->out_fwd_x10 ||
                                  acc->tail_out_rev_x10 != acc->out_rev_x10 ||
                                  acc->tail_out_fwd_peak_x10 != acc->out_fwd_peak_x10 ||
                                  acc->tail_swr_x100 != acc->swr_x100);
                if (need_tail) {
                    acc->in_fwd_x10       = acc->tail_in_fwd_x10;
                    acc->out_fwd_x10      = acc->tail_out_fwd_x10;
                    acc->out_rev_x10      = acc->tail_out_rev_x10;
                    acc->out_fwd_peak_x10 = acc->tail_out_fwd_peak_x10;
                    acc->swr_x100         = acc->tail_swr_x100;
                    acc->has_tail         = false;
                    acc->pending          = true;
                } else {
                    acc->has_tail         = false;
                    acc->pending          = false;
                }
                udp_send_slot(c, RL_UDP_AMP_RF, rf, sizeof(rf));
            }
        }
    }

    if ((now_ms - s_rl.last_stats_ms) >= 1000U) {
        s_rl.last_stats_ms = now_ms;
        if (s_rl.st.connected) {
            s_rl.st.uptime_sec = (now_ms - s_rl.connected_since_ms) / 1000U;
            s_rl.st.rx_kbps = (uint16_t)((s_rl.bytes_rx_win * 8U) / 1000U);
            s_rl.st.tx_kbps = (uint16_t)((s_rl.bytes_tx_win * 8U) / 1000U);

            if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
                uint16_t max_loss = 0U;
                for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
                    rl_srv_client_t *c = &s_rl.srv[i];
                    if (c->tcp_fd < 0 || !c->welcomed) continue;
                    uint16_t cl = rl_udp_loss_rollup(&c->udp_loss);
                    if (cl > max_loss) max_loss = cl;
                }
                s_rl.st.loss_pct_x10 = max_loss;
            } else {
                s_rl.st.loss_pct_x10 = rl_udp_loss_rollup(&s_rl.udp_loss);
            }
            s_rl.bytes_rx_win = 0;
            s_rl.bytes_tx_win = 0;
            recompute_quality();
        }
        if ((now_ms - s_rl.last_status_push_ms) >= 1000U) {
            s_rl.last_status_push_ms = now_ms;
            notify_status();
        }
    }
}

void remote_link_tick(uint32_t now_ms)
{
    remote_link_tick_ex(now_ms, NULL, -1);
}

uint32_t remote_link_next_timeout_ms(uint32_t now_ms)
{
    if (!s_rl.inited || s_rl.cfg.role == REMOTE_ROLE_LOCAL || !s_rl.st.connected) {
        return 25U;
    }
    if (s_rl.cfg.role != REMOTE_ROLE_SERVER) {
        return 10U;
    }

    if (s_rl.srv_audio_cnt > 0 && s_rl.rig_online && !s_rl.cfg.no_audio && !s_rl.srv_tx_bridge_on) {
        RL_LOCK(s_rl.aud_lock);
        uint32_t avail = s_rl.aud_wr - s_rl.aud_rd;
        RL_UNLOCK(s_rl.aud_lock);
        if (avail >= RL_LAN_FRAME_SMPS) {
            return 1U;
        }
    }

    uint32_t best = 25U;
    if (s_rl.amp_state_dirty) {
        uint32_t el = now_ms - s_rl.last_amp_state_tx_ms;
        uint32_t rem = (el >= 250U) ? 1U : (250U - el);
        if (rem < best) best = rem;
    }

    for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
        const rl_srv_client_t *c = &s_rl.srv[i];
        if (c->tcp_fd < 0 || !c->welcomed || !c->peer_udp_valid) continue;
        uint32_t min_m = (c->profile == REMOTE_PROF_WAN) ? RL_METER_WAN_MS : RL_METER_LAN_MS;

        if (c->meter_acc.pending) {
            uint32_t el = (c->last_meter_tx_ms == 0U) ? min_m : (now_ms - c->last_meter_tx_ms);
            uint32_t rem = (el >= min_m) ? 1U : (min_m - el);
            if (rem < best) best = rem;
        }
        if (c->amp_rf_acc.pending) {
            uint32_t el = (c->last_amp_rf_tx_ms == 0U) ? min_m : (now_ms - c->last_amp_rf_tx_ms);
            uint32_t rem = (el >= min_m) ? 1U : (min_m - el);
            if (rem < best) best = rem;
        }
        if (c->scope_cfg.active) {
            uint32_t min_s = c->scope_cfg.hi_res ? RL_SCOPE_HI_MS : RL_SCOPE_ECO_MS;
            uint32_t el = now_ms - c->last_scope_tx_ms;
            uint32_t rem = (el >= min_s) ? 1U : (min_s - el);
            if (rem < best) best = rem;
        }
    }
    return best;
}

void remote_link_shutdown(void)
{
    if (!s_rl.inited) return;
    if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        (void)srv_broadcast_tcp(RL_TCP_DISCONNECT, NULL, 0);
    } else if (s_rl.tcp_fd >= 0 && s_rl.st.connected) {
        (void)cli_send_tcp(RL_TCP_DISCONNECT, NULL, 0);
    }
    audio_bridge_set_rx_ring_enabled(true);
    audio_bridge_set_rx_tap(NULL, NULL);
    audio_bridge_set_tx_tap(NULL, NULL);
    close_all_sockets();
}

int remote_link_send_cat(const char *cmd, size_t len)
{
    if (!s_rl.inited || s_rl.cfg.role != REMOTE_ROLE_CLIENT ||
        !s_rl.st.connected || s_rl.tcp_fd < 0 || !cmd || len == 0) {
        return -1;
    }
    if (len > 120U) len = 120U;
    if (cat_cmd_keys_mic_tx(cmd, len)) {
        uint32_t until = s_rl.last_tick_ms + 1000U;
        s_rl.cli_tx_intent_until_ms = (until == 0U) ? 1U : until;
        update_cli_tx_gate(s_rl.last_tick_ms);
    } else if (len < 128U) {
        char tmp[128];
        memcpy(tmp, cmd, len);
        tmp[len] = '\0';
        if (cat_cmd_unkeys_tx(tmp)) {
            s_rl.cli_tx_intent_until_ms = 0U;
            update_cli_tx_gate(s_rl.last_tick_ms);
        }
    }
    (void)cli_send_tcp(RL_TCP_CAT_CMD, (const uint8_t *)cmd, (uint16_t)len);
    return 0;
}

bool remote_link_send_ctrl(uint8_t ctrl_type, uint32_t arg0, uint32_t arg1)
{
    if (!s_rl.inited || s_rl.cfg.role != REMOTE_ROLE_CLIENT ||
        !s_rl.st.connected || s_rl.tcp_fd < 0) {
        return false;
    }
    uint8_t pl[9];
    pl[0] = ctrl_type;
    wire_wr_u32(pl + 1, arg0);
    wire_wr_u32(pl + 5, arg1);
    (void)cli_send_tcp(RL_TCP_CTRL, pl, sizeof(pl));
    return true;
}

void remote_link_on_local_rig_state(const cat_rig_state_t *st, uint32_t now_ms)
{
    if (!s_rl.inited || s_rl.cfg.role != REMOTE_ROLE_SERVER || !s_rl.st.connected || !st) {
        return;
    }
    update_rig_online(st->online);
    {
        bool now_tx = (st->is_tx || st->dvs_active);
        if (s_rl.srv_prev_tx && !now_tx) {
            s_rl.tx_owner_slot         = -1;
            s_rl.tx_audio_owner_slot   = -1;
            s_rl.tx_audio_owner_by_cat = false;
        } else if (st->dvs_in_tx && s_rl.tx_audio_owner_slot >= 0) {
            s_rl.tx_audio_owner_slot   = -1;
            s_rl.tx_audio_owner_by_cat = false;
        }
        s_rl.srv_prev_tx = now_tx;
        srv_update_tx_bridge_state(st);
    }

    if (st->is_tx || st->analog_meter_mode || st->scope_mode) {
        uint8_t flags = (uint8_t)((st->is_tx ? 1U : 0U) | (st->is_busy ? 2U : 0U) | (st->online ? 4U : 0U));
        uint8_t rmask = st->meter_rx_mask & 0x0FU;

        for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
            rl_srv_client_t *c = &s_rl.srv[i];
            if (c->tcp_fd < 0 || !c->welcomed || !c->peer_udp_valid) continue;
            if (!st->is_tx && !c->analog_meter_active && !c->scope_cfg.active) {
                c->meter_acc.pending = false;
                continue;
            }

            rl_meter_acc_t *acc = &c->meter_acc;
            bool tx_flip = acc->pending && (((acc->flags ^ flags) & 1U) != 0U);
            if (!acc->pending || tx_flip) {
                acc->pending      = true;
                acc->rm0_raw      = st->rm0_raw;
                acc->rm0_peak_raw = st->rm0_peak_raw;
                acc->po_raw       = st->po_raw;
                acc->swr_raw      = st->swr_raw;
                acc->alc_raw      = st->alc_raw;
                acc->po_peak_raw  = st->po_peak_raw;
                acc->alc_peak_raw = st->alc_peak_raw;
                acc->flags        = flags;
                acc->rx_mask      = rmask;
            } else {
                if (rmask & CAT_METER_BIT_RM0) {
                    if (!(acc->rx_mask & CAT_METER_BIT_RM0) || st->rm0_raw > acc->rm0_raw) {
                        acc->rm0_raw = st->rm0_raw;
                    }
                }
                if (rmask & CAT_METER_BIT_PO) {
                    if (!(acc->rx_mask & CAT_METER_BIT_PO) || st->po_raw > acc->po_raw) {
                        acc->po_raw = st->po_raw;
                    }
                }
                if (rmask & CAT_METER_BIT_SWR) {
                    if (!(acc->rx_mask & CAT_METER_BIT_SWR) || st->swr_raw > acc->swr_raw) {
                        acc->swr_raw = st->swr_raw;
                    }
                }
                if (rmask & CAT_METER_BIT_ALC) {
                    if (!(acc->rx_mask & CAT_METER_BIT_ALC) || st->alc_raw > acc->alc_raw) {
                        acc->alc_raw = st->alc_raw;
                    }
                }
                acc->rm0_peak_raw = st->rm0_peak_raw;
                acc->po_peak_raw  = st->po_peak_raw;
                acc->alc_peak_raw = st->alc_peak_raw;
                acc->flags        = flags;
                acc->rx_mask     |= rmask;
            }

            if (tx_flip) {
                uint8_t m[8];
                m[0] = acc->rm0_raw;
                m[1] = acc->rm0_peak_raw;
                m[2] = acc->po_raw;
                m[3] = acc->swr_raw;
                m[4] = acc->alc_raw;
                m[5] = acc->po_peak_raw;
                m[6] = acc->alc_peak_raw;
                m[7] = (uint8_t)((acc->flags & 0x07U) | 0x80U | ((acc->rx_mask & 0x0FU) << 3));
                c->last_meter_tx_ms = (now_ms == 0U) ? 1U : now_ms;
                acc->pending = false;
                udp_send_slot(c, RL_UDP_FAST_METER, m, sizeof(m));
            }
        }
    } else {
        for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
            s_rl.srv[i].meter_acc.pending = false;
        }
    }

    uint32_t age_ms = now_ms - s_rl.last_state_tx_ms;
    if (st->dsp_rx_mask != 0U || age_ms >= RL_STATE_MIN_MS) {
        uint8_t rbuf[RL_RIG_WIRE_SZ];
        pack_rig_state(st, rbuf);
        bool changed = !s_rl.last_rig_wire_valid ||
                       (memcmp(rbuf, s_rl.last_rig_wire, RL_RIG_WIRE_SZ) != 0);
        if (st->dsp_rx_mask != 0U || changed || age_ms >= RL_STATE_KEEPALIVE_MS) {
            s_rl.last_state_tx_ms = now_ms;
            if (srv_broadcast_tcp(RL_TCP_RIG_STATE, rbuf, sizeof(rbuf))) {
                memcpy(s_rl.last_rig_wire, rbuf, RL_RIG_WIRE_SZ);
                s_rl.last_rig_wire_valid = true;
            }
        }
    }
}

void remote_link_on_local_cat_frame(const char *frame, size_t len)
{
    if (!s_rl.inited || s_rl.cfg.role != REMOTE_ROLE_SERVER ||
        !s_rl.st.connected || !frame || len < 2U) {
        return;
    }
    if (len > 120U) len = 120U;
    (void)srv_broadcast_tcp(RL_TCP_CAT_RX, (const uint8_t *)frame, (uint16_t)len);
}

void remote_link_set_scope_hw_cb(remote_scope_hw_cb_t cb, void *ctx)
{
    s_rl.scope_hw_cb  = cb;
    s_rl.scope_hw_ctx = ctx;
}

void remote_link_set_local_sdr_present(bool present)
{
    s_rl.local_sdr_present = present;
}

bool remote_link_send_scope_cfg(const remote_scope_cfg_t *cfg)
{
    if (!s_rl.inited || !cfg || s_rl.cfg.role != REMOTE_ROLE_CLIENT ||
        !s_rl.st.connected || s_rl.tcp_fd < 0) {
        return false;
    }
    uint8_t pl[RL_SCOPE_CFG_WIRE_SZ];
    pack_scope_cfg(cfg, pl);
    (void)cli_send_tcp(RL_TCP_SCOPE_CFG, pl, sizeof(pl));
    return true;
}

bool remote_link_get_scope_frame(remote_scope_frame_t *out, uint32_t *last_seq)
{
    if (!out || !last_seq) return false;
    if (s_cli_scope_frame.seq == *last_seq || s_cli_scope_frame.sample_rate_hz == 0U) {
        return false;
    }
    *out = s_cli_scope_frame;
    *last_seq = s_cli_scope_frame.seq;
    return true;
}

static void srv_broadcast_amp_state_tcp(const amp_status_t *st, uint32_t now_ms)
{
    if (!st) return;
    s_rl.last_amp_state_tx_ms = now_ms;
    uint8_t abuf[RL_AMP_WIRE_SZ];
    pack_amp_state(st, abuf);
    if (srv_broadcast_tcp(RL_TCP_AMP_STATE, abuf, sizeof(abuf))) {
        s_rl.amp_state_dirty       = false;
        s_rl.last_amp_sent_state   = (int)st->state;
        s_rl.last_amp_sent_pwr     = st->power_level;
        s_rl.last_amp_sent_flash   = st->disconnect_flash_on;
        s_rl.last_amp_sent_ws_conn   = st->ws_connected;
        s_rl.last_amp_sent_fast_link = st->fast_link;
        s_rl.last_amp_sent_fault     = st->fault_type;
        s_rl.last_amp_sent_block   = st->block_reason;
        s_rl.last_amp_sent_fval    = st->fault_val_x10;
    }
}

void remote_link_on_local_amp_state(const amp_status_t *st, uint32_t now_ms)
{
    if (!s_rl.inited || s_rl.cfg.role != REMOTE_ROLE_SERVER || !s_rl.st.connected || !st) {
        return;
    }

    /* Peak-preserving RF watts/SWR accumulator + trailing sample flushed in remote_link_tick() */
    if (st->state != AMP_STATE_OPERATE) {
        for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
            s_rl.srv[i].amp_rf_acc.pending  = false;
            s_rl.srv[i].amp_rf_acc.has_tail = false;
        }
    } else if (st->rf_seq != s_rl.last_amp_rf_seq) {
        s_rl.last_amp_rf_seq = st->rf_seq;
        for (int i = 0; i < RL_MAX_SRV_CLIENTS; i++) {
            rl_srv_client_t *c = &s_rl.srv[i];
            if (c->tcp_fd < 0 || !c->welcomed || !c->peer_udp_valid) continue;
            rl_amp_rf_acc_t *acc = &c->amp_rf_acc;
            if (!acc->pending) {
                acc->pending          = true;
                acc->has_tail         = false;
                acc->in_fwd_x10       = st->in_fwd_x10;
                acc->out_fwd_x10      = st->out_fwd_x10;
                acc->out_rev_x10      = st->out_rev_x10;
                acc->out_fwd_peak_x10 = st->out_fwd_peak_x10;
                acc->swr_x100         = st->swr_x100;
            } else {
                if (st->in_fwd_x10 > acc->in_fwd_x10)             acc->in_fwd_x10 = st->in_fwd_x10;
                if (st->out_fwd_x10 > acc->out_fwd_x10)           acc->out_fwd_x10 = st->out_fwd_x10;
                if (st->out_rev_x10 > acc->out_rev_x10)           acc->out_rev_x10 = st->out_rev_x10;
                if (st->out_fwd_peak_x10 > acc->out_fwd_peak_x10) acc->out_fwd_peak_x10 = st->out_fwd_peak_x10;
                if (st->out_fwd_x10 > 0U && st->swr_x100 > acc->swr_x100) {
                    acc->swr_x100 = st->swr_x100;
                }
                acc->tail_in_fwd_x10       = st->in_fwd_x10;
                acc->tail_out_fwd_x10      = st->out_fwd_x10;
                acc->tail_out_rev_x10      = st->out_rev_x10;
                acc->tail_out_fwd_peak_x10 = st->out_fwd_peak_x10;
                acc->tail_swr_x100         = st->swr_x100;
                acc->has_tail              = true;
            }
        }
    }

    /* Full amp status over reliable TCP (rate-limited with deferred dirty flush in tick) */
    bool urgent = ((int)st->state != s_rl.last_amp_sent_state) ||
                  (st->power_level != s_rl.last_amp_sent_pwr) ||
                  (st->disconnect_flash_on != s_rl.last_amp_sent_flash) ||
                  (st->ws_connected != s_rl.last_amp_sent_ws_conn) ||
                  (st->fast_link != s_rl.last_amp_sent_fast_link) ||
                  (st->fault_type != s_rl.last_amp_sent_fault) ||
                  (st->block_reason != s_rl.last_amp_sent_block) ||
                  (st->fault_val_x10 != s_rl.last_amp_sent_fval);
    if (urgent || (now_ms - s_rl.last_amp_state_tx_ms) >= 250U) {
        srv_broadcast_amp_state_tcp(st, now_ms);
    } else {
        s_rl.amp_state_dirty = true;
    }
}

int remote_link_get_poll_fds(int *out_fds, int max_fds)
{
    if (!s_rl.inited || !out_fds || max_fds <= 0) return 0;
    int cnt = 0;
    if (s_rl.tcp_listen_fd >= 0 && cnt < max_fds) out_fds[cnt++] = s_rl.tcp_listen_fd;
    if (s_rl.udp_fd >= 0 && cnt < max_fds)        out_fds[cnt++] = s_rl.udp_fd;
    if (s_rl.tcp_fd >= 0 && cnt < max_fds)        out_fds[cnt++] = s_rl.tcp_fd;
    if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        for (int i = 0; i < RL_MAX_SRV_CLIENTS && cnt < max_fds; i++) {
            if (s_rl.srv[i].tcp_fd >= 0) {
                out_fds[cnt++] = s_rl.srv[i].tcp_fd;
            }
        }
    }
    return cnt;
}

bool remote_link_is_other_tx_active(void)
{
    if (!s_rl.inited || s_rl.cfg.role != REMOTE_ROLE_CLIENT || !s_rl.st.connected) {
        return false;
    }
    return (s_rl.cli_tx_ctrl_owner_sid != 0U &&
            s_rl.cli_tx_ctrl_owner_sid != s_rl.session_id);
}

const remote_status_t *remote_link_get_status(void)
{
    return &s_rl.st;
}

const char *remote_link_role_str(remote_role_t role)
{
    switch (role) {
        case REMOTE_ROLE_SERVER: return "server";
        case REMOTE_ROLE_CLIENT: return "client";
        default:                 return "local";
    }
}

const char *remote_link_profile_str(remote_profile_t prof)
{
    return (prof == REMOTE_PROF_WAN) ? "wan" : "lan";
}

const char *remote_link_codec_str(remote_codec_t codec)
{
    switch (codec) {
        case REMOTE_CODEC_PCM16: return "PCM16";
        case REMOTE_CODEC_OPUS:  return "OPUS";
        case REMOTE_CODEC_ADPCM: return "ADPCM";
        case REMOTE_CODEC_NONE:  return "NO AUDIO";
        default:                 return "---";
    }
}



