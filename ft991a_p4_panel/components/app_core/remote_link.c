#if !defined(ESP_PLATFORM) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "remote_link.h"
#include "audio_bridge.h"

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
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
typedef struct {
    StaticSemaphore_t buf;
    SemaphoreHandle_t h;
} rl_mutex_t;
#define RL_MUTEX_INIT(m)   do { (m).h = xSemaphoreCreateMutexStatic(&(m).buf); } while (0)
#define RL_LOCK(m)         do { if ((m).h) xSemaphoreTake((m).h, portMAX_DELAY); } while (0)
#define RL_UNLOCK(m)       do { if ((m).h) xSemaphoreGive((m).h); } while (0)
#else
typedef int rl_mutex_t;
#define RL_MUTEX_INIT(m)   ((void)(m))
#define RL_LOCK(m)         ((void)(m))
#define RL_UNLOCK(m)       ((void)(m))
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
#define RL_METER_LAN_MS     40U
#define RL_METER_WAN_MS     80U
#define RL_STATE_MIN_MS     60U
#define RL_STATE_KEEPALIVE_MS 1000U
#define RL_RIG_WIRE_SZ      104U
#define RL_AMP_WIRE_SZ      28U
#define RL_SCOPE_CFG_WIRE_SZ 32U
#define RL_SCOPE_HI_MS      66U   /* ~15 fps */
#define RL_SCOPE_ECO_MS     100U  /* ~10 fps */

static uint16_t rd_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static int16_t rd_i16(const uint8_t *p)
{
    return (int16_t)rd_u16(p);
}
static uint32_t rd_u32(const uint8_t *p)
{
    return ((uint32_t)p[0]) | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void wr_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}
static void wr_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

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
    wr_u16(out, (uint16_t)st->pred);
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
    int pred = rd_i16(in);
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

static struct {
    bool               inited;
    panel_remote_cfg_t cfg;
    remote_status_t    st;

    remote_cat_rx_cb_t cat_rx_cb;
    void              *cat_ctx;
    remote_ctrl_cb_t   ctrl_cb;
    void              *ctrl_ctx;
    remote_status_cb_t status_cb;
    void              *status_ctx;
    remote_scope_hw_cb_t scope_hw_cb;
    void              *scope_hw_ctx;
    bool               local_sdr_present;
    volatile bool      rig_online;

    /* Rig & Amp proxy rate limiting / deduplication */
    uint32_t           last_amp_rf_tx_ms;
    uint32_t           last_amp_state_tx_ms;
    int                last_amp_sent_state;
    uint8_t            last_amp_sent_pwr;
    bool               last_amp_sent_flash;
    bool               last_amp_sent_ws_conn;
    uint8_t            last_rig_wire[RL_RIG_WIRE_SZ];
    bool               last_rig_wire_valid;

    /* Server-side remote scope streaming state */
    remote_scope_cfg_t srv_scope_cfg;
    scope_spectrum_t   srv_scope_snap;
    uint32_t           srv_scope_seq;
    uint32_t           last_scope_tx_ms;

    /* Client-side received remote scope frame */
    remote_scope_frame_t cli_scope_frame;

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
    uint32_t           last_meter_tx_ms;
    uint32_t           last_state_tx_ms;
    uint32_t           last_stats_ms;
    uint32_t           last_status_push_ms;

    uint8_t            tcp_rx_buf[RL_TCP_HDR_SZ + RL_MAX_TCP_PAYLOAD];
    size_t             tcp_rx_len;

    bool               udp_rx_seq_valid;
    uint16_t           udp_rx_last_seq;
    uint32_t           udp_rx_ok_win;
    uint32_t           udp_rx_lost_win;
    uint32_t           last_audio_rx_ms;
    float              jitter_est_ms;
    float              rtt_est_ms;
    uint32_t           bytes_rx_win;
    uint32_t           bytes_tx_win;

    rl_mutex_t         aud_lock;
    int16_t            aud_ring[RL_AUDIO_RING_SMPS];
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
    int16_t            audio_out48_tmp[RL_WAN_FRAME_SMPS * 3U * 2U];
    uint8_t            scope_levels_tmp[SCOPE_DISP_W];
    uint8_t            scope_valid_tmp[SCOPE_DISP_W];
    uint8_t            scope_pl_tmp[12U + SCOPE_DISP_W];
} s_rl;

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
    RL_UNLOCK(s_rl.aud_lock);
}

static void update_rig_online(bool online)
{
    if (s_rl.rig_online == online) return;
    s_rl.rig_online = online;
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

static void codecs_init_for_active(void)
{
    codecs_destroy();
    s_rl.ima_enc.pred = 0;
    s_rl.ima_enc.idx  = 0;
#if defined(HAVE_OPUS)
    if (s_rl.st.codec == REMOTE_CODEC_OPUS) {
        int err = 0;
        s_rl.opus_enc = opus_encoder_create((opus_int32)RL_AUDIO_RATE_HZ, 1, OPUS_APPLICATION_VOIP, &err);
        if (err != OPUS_OK || !s_rl.opus_enc) {
            s_rl.opus_enc = NULL;
            s_rl.st.codec = REMOTE_CODEC_ADPCM;
            return;
        }
        (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_BITRATE(20000));
        (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_COMPLEXITY(4));
        (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_INBAND_FEC(1));
        (void)opus_encoder_ctl(s_rl.opus_enc, OPUS_SET_PACKET_LOSS_PERC(5));

        s_rl.opus_dec = opus_decoder_create((opus_int32)RL_AUDIO_RATE_HZ, 1, &err);
        if (err != OPUS_OK || !s_rl.opus_dec) {
            opus_encoder_destroy(s_rl.opus_enc);
            s_rl.opus_enc = NULL;
            s_rl.opus_dec = NULL;
            s_rl.st.codec = REMOTE_CODEC_ADPCM;
        }
    }
#endif
}

static remote_codec_t negotiate_codec(remote_profile_t prof, uint8_t peer_caps)
{
    if (s_rl.cfg.no_audio || peer_caps == 0U) {
        return REMOTE_CODEC_NONE;
    }
    if (prof == REMOTE_PROF_LAN) {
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

static uint32_t active_timeout_ms(void)
{
    uint16_t sec = (s_rl.cfg.profile == REMOTE_PROF_WAN)
                       ? s_rl.cfg.wan_timeout_sec
                       : s_rl.cfg.lan_timeout_sec;
    if (sec < 1U)  sec = 1U;
    if (sec > 60U) sec = 60U;
    return (uint32_t)sec * 1000U;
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

    if (s_rl.cfg.profile == REMOTE_PROF_LAN) {
        if (rtt > 100U || los > 50U || jit > 40U)        s_rl.st.quality = REMOTE_QUAL_RED;
        else if (rtt >= 40U || los >= 10U || jit >= 15U) s_rl.st.quality = REMOTE_QUAL_YELLOW;
        else                                             s_rl.st.quality = REMOTE_QUAL_GREEN;
    } else {
        if (rtt > 250U || los > 50U || jit > 50U)         s_rl.st.quality = REMOTE_QUAL_RED;
        else if (rtt >= 120U || los >= 10U || jit >= 20U) s_rl.st.quality = REMOTE_QUAL_YELLOW;
        else                                              s_rl.st.quality = REMOTE_QUAL_GREEN;
    }
}

static void drop_active_session(bool disarm_if_server);

static bool tcp_send_frame(int fd, uint8_t type, const uint8_t *pl, uint16_t plen)
{
    if (fd < 0 || plen > RL_MAX_TCP_PAYLOAD) return false;
    uint8_t *buf = s_rl.tcp_tx_buf;
    buf[0] = RL_MAGIC0;
    buf[1] = RL_MAGIC1;
    buf[2] = RL_PROTO_VER;
    buf[3] = type;
    wr_u16(buf + 4, ++s_rl.tcp_tx_seq);
    wr_u16(buf + 6, plen);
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
        if (fd == s_rl.tcp_fd && type != RL_TCP_DISCONNECT) {
            drop_active_session(true);
        }
        return false;
    }
    return true;
}

static void udp_send_dgram(uint8_t type, const uint8_t *pl, uint16_t plen)
{
    if (s_rl.udp_fd < 0 || !s_rl.peer_udp_valid || plen > RL_MAX_UDP_PAYLOAD) return;
    uint8_t *buf = s_rl.udp_tx_buf;
    buf[0] = RL_MAGIC0;
    buf[1] = RL_MAGIC1;
    buf[2] = RL_PROTO_VER;
    buf[3] = type;
    wr_u32(buf + 4, s_rl.session_id);
    wr_u16(buf + 8, ++s_rl.udp_tx_seq);
    wr_u16(buf + 10, plen);
    if (plen > 0 && pl) {
        memcpy(buf + RL_UDP_HDR_SZ, pl, plen);
    }
    size_t total = RL_UDP_HDR_SZ + (size_t)plen;
    ssize_t n = sendto(s_rl.udp_fd, buf, total, 0,
                       (const struct sockaddr *)&s_rl.peer_udp, sizeof(s_rl.peer_udp));
    if (n > 0) {
        s_rl.bytes_tx_win += (uint32_t)n;
    }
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

static void drop_active_session(bool disarm_if_server)
{
    bool was_connected = s_rl.st.connected;
    if (s_rl.tcp_fd >= 0) {
        close(s_rl.tcp_fd);
        s_rl.tcp_fd = -1;
    }
    if (s_rl.cfg.role == REMOTE_ROLE_CLIENT && s_rl.udp_fd >= 0) {
        close(s_rl.udp_fd);
        s_rl.udp_fd = -1;
    }
    s_rl.tcp_connecting = false;
    s_rl.tcp_rx_len = 0;
    s_rl.peer_udp_valid = false;
    s_rl.st.connected = false;
    s_rl.rig_online = false;
    s_rl.last_rig_wire_valid = false;
    s_rl.last_amp_sent_state   = -1;
    s_rl.last_amp_sent_pwr     = 255U;
    s_rl.last_amp_sent_flash   = false;
    s_rl.last_amp_sent_ws_conn = false;

    if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        if (disarm_if_server && was_connected) {
            server_safety_disarm_if_tx();
        }
        cat_engine_set_qrm_console_mode(false);
        cat_engine_set_analog_meter_mode(false);
        if (s_rl.srv_scope_cfg.active) {
            s_rl.srv_scope_cfg.active = false;
            cat_engine_set_scope_mode(false);
            if (s_rl.scope_hw_cb) {
                s_rl.scope_hw_cb(false, s_rl.srv_scope_cfg.if_hz,
                                 s_rl.srv_scope_cfg.sample_rate_hz,
                                 s_rl.srv_scope_cfg.gain_db10,
                                 s_rl.srv_scope_cfg.ppm,
                                 s_rl.scope_hw_ctx);
            }
        }
    }
    s_rl.st.remote_sdr_present = false;
    s_rl.st.peer_ip[0] = '\0';
    s_rl.st.rtt_ms = 0;
    s_rl.st.jitter_ms = 0;
    s_rl.st.loss_pct_x10 = 0;
    s_rl.st.rx_kbps = 0;
    s_rl.st.tx_kbps = 0;
    s_rl.st.uptime_sec = 0;
    s_rl.udp_rx_seq_valid = false;
    s_rl.udp_rx_ok_win = 0;
    s_rl.udp_rx_lost_win = 0;
    s_rl.jitter_est_ms = 0.0f;
    s_rl.rtt_est_ms = 0.0f;
    audio_ring_reset();
    codecs_destroy();

    if (s_rl.cfg.role == REMOTE_ROLE_CLIENT) {
        cat_rig_state_t off;
        memset(&off, 0, sizeof(off));
        snprintf(off.mode_str, sizeof(off.mode_str), "---");
        snprintf(off.op_mode_str, sizeof(off.op_mode_str), "VFO");
        cat_engine_apply_remote_state(&off, s_rl.last_rx_ms);
        amp_status_t aoff;
        memset(&aoff, 0, sizeof(aoff));
        aoff.state = AMP_STATE_OFFLINE;
        aoff.swr_x100 = 100U;
        amp_client_apply_remote_state(&aoff);
        audio_bridge_reset();
    }

    recompute_quality();
    notify_status();
}

static void close_all_sockets(void)
{
    drop_active_session(true);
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
    wr_u32(out + 0, st->vfo_a_hz);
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
    wr_u16(out + 4, flags);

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
    wr_u16(out + 18, st->dvs_rem_sec);
    wr_u16(out + 20, st->swr_trip_x10);
    wr_u16(out + 22, st->mem_ch);

    wr_u16(out + 24, st->dsp_rx_mask);
    wr_u16(out + 26, (uint16_t)st->dsp_shift_hz);
    out[28] = st->dsp_width_idx;
    wr_u16(out + 30, st->dsp_contour_hz);
    wr_u16(out + 32, st->dsp_notch_hz);
    wr_u16(out + 34, (uint16_t)st->clar_offset_hz);

    memcpy(out + 36, st->mode_str, 12);
    memcpy(out + 48, st->op_mode_str, 12);
    memcpy(out + 60, st->mem_name, 16);
    out[76] = (uint8_t)st->dsp_contour_lvl;
    out[77] = (st->dsp_contour_width >= 1U && st->dsp_contour_width <= 11U)
                  ? st->dsp_contour_width : 10U;
}

static void unpack_rig_state(const uint8_t in[RL_RIG_WIRE_SZ], cat_rig_state_t *st)
{
    memset(st, 0, sizeof(*st));
    st->vfo_a_hz      = rd_u32(in + 0);
    uint16_t flags    = rd_u16(in + 4);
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
    st->dvs_rem_sec   = rd_u16(in + 18);
    st->swr_trip_x10  = rd_u16(in + 20);
    st->mem_ch        = rd_u16(in + 22);

    st->dsp_rx_mask   = rd_u16(in + 24);
    st->dsp_shift_hz  = rd_i16(in + 26);
    st->dsp_width_idx = in[28];
    st->dsp_contour_hz= rd_u16(in + 30);
    st->dsp_notch_hz  = rd_u16(in + 32);
    st->clar_offset_hz= rd_i16(in + 34);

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
}

static void pack_amp_state(const amp_status_t *st, uint8_t out[RL_AMP_WIRE_SZ])
{
    memset(out, 0, RL_AMP_WIRE_SZ);
    out[0] = (uint8_t)st->state;
    out[1] = (uint8_t)((st->ws_connected ? 1U : 0U) |
                       (st->disconnect_flash_active ? 2U : 0U) |
                       (st->disconnect_flash_on ? 4U : 0U));
    out[2] = st->power_level;
    out[3] = st->fan_pct;
    wr_u16(out + 4,  (uint16_t)st->temp_c_x10);
    wr_u16(out + 6,  st->psu_volts_x10);
    wr_u16(out + 8,  st->psu_amps_x10);
    wr_u16(out + 10, st->in_fwd_x10);
    wr_u16(out + 12, st->out_fwd_x10);
    wr_u16(out + 14, st->out_rev_x10);
    wr_u16(out + 16, st->out_fwd_peak_x10);
    wr_u16(out + 18, st->swr_x100);
}

static void unpack_amp_state(const uint8_t in[RL_AMP_WIRE_SZ], amp_status_t *st)
{
    memset(st, 0, sizeof(*st));
    st->state                   = (amp_op_state_t)in[0];
    st->ws_connected            = (in[1] & 1U) != 0U;
    st->disconnect_flash_active = (in[1] & 2U) != 0U;
    st->disconnect_flash_on     = (in[1] & 4U) != 0U;
    st->power_level             = in[2];
    st->fan_pct                 = in[3];
    st->temp_c_x10              = rd_i16(in + 4);
    st->psu_volts_x10           = rd_u16(in + 6);
    st->psu_amps_x10            = rd_u16(in + 8);
    st->in_fwd_x10              = rd_u16(in + 10);
    st->out_fwd_x10             = rd_u16(in + 12);
    st->out_rev_x10             = rd_u16(in + 14);
    st->out_fwd_peak_x10        = rd_u16(in + 16);
    st->swr_x100                = rd_u16(in + 18);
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
    wr_u32(out + 4,  c->if_hz);
    wr_u32(out + 8,  c->sample_rate_hz);
    wr_u32(out + 12, c->disp_min_hz);
    wr_u32(out + 16, c->disp_max_hz);
    wr_u32(out + 20, (uint32_t)c->mode_if_offset_hz);
    wr_u16(out + 24, (uint16_t)c->gain_db10);
    wr_u16(out + 26, (uint16_t)c->ppm);
}

static void unpack_scope_cfg(const uint8_t in[RL_SCOPE_CFG_WIRE_SZ], remote_scope_cfg_t *c)
{
    memset(c, 0, sizeof(*c));
    c->active            = (in[0] & 1U) != 0U;
    c->hi_res            = (in[0] & 2U) != 0U;
    c->invert_spectrum   = (in[0] & 4U) != 0U;
    c->floor_db          = (int8_t)in[1];
    c->span_db           = in[2];
    c->if_hz             = rd_u32(in + 4);
    c->sample_rate_hz    = rd_u32(in + 8);
    c->disp_min_hz       = rd_u32(in + 12);
    c->disp_max_hz       = rd_u32(in + 16);
    c->mode_if_offset_hz = (int32_t)rd_u32(in + 20);
    c->gain_db10         = rd_i16(in + 24);
    c->ppm               = rd_i16(in + 26);
}

static void pump_server_scope(uint32_t now_ms)
{
    if (s_rl.cfg.role != REMOTE_ROLE_SERVER || !s_rl.st.connected ||
        !s_rl.peer_udp_valid || !s_rl.srv_scope_cfg.active) {
        return;
    }

    uint32_t min_ms = s_rl.srv_scope_cfg.hi_res ? RL_SCOPE_HI_MS : RL_SCOPE_ECO_MS;
    if ((now_ms - s_rl.last_scope_tx_ms) < min_ms) return;

    if (!scope_dsp_get_snapshot(&s_rl.srv_scope_snap, &s_rl.srv_scope_seq)) return;
    s_rl.last_scope_tx_ms = now_ms;

    const cat_rig_state_t *rig = cat_engine_get_state();
    uint32_t vfo_hz = (rig && rig->vfo_a_hz > 0U) ? rig->vfo_a_hz : 14200000U;

    uint8_t *levels = s_rl.scope_levels_tmp;
    uint8_t *valid  = s_rl.scope_valid_tmp;
    scope_dsp_map_to_display(&s_rl.srv_scope_snap,
                             vfo_hz,
                             s_rl.srv_scope_cfg.mode_if_offset_hz,
                             s_rl.srv_scope_cfg.disp_min_hz,
                             s_rl.srv_scope_cfg.disp_max_hz,
                             s_rl.srv_scope_cfg.invert_spectrum,
                             (float)s_rl.srv_scope_cfg.floor_db,
                             (float)(s_rl.srv_scope_cfg.span_db ? s_rl.srv_scope_cfg.span_db : 60U),
                             levels, valid);

    uint16_t vx0 = SCOPE_DISP_W;
    uint16_t vx1 = 0U;
    for (uint16_t x = 0; x < SCOPE_DISP_W; x++) {
        if (valid[x]) {
            if (vx0 == SCOPE_DISP_W) vx0 = x;
            vx1 = x;
        }
    }

    uint8_t *pl = s_rl.scope_pl_tmp;
    wr_u32(pl + 0, s_rl.srv_scope_snap.sample_rate_hz);
    wr_u16(pl + 4, vx0);
    wr_u16(pl + 6, vx1);
    pl[8] = (uint8_t)((s_rl.srv_scope_snap.live_hw ? 1U : 0U) |
                      (s_rl.srv_scope_cfg.hi_res ? 2U : 0U));
    pl[9] = 0U;

    uint16_t n_cols;
    if (s_rl.srv_scope_cfg.hi_res) {
        n_cols = SCOPE_DISP_W;
        memcpy(pl + 12U, levels, SCOPE_DISP_W);
    } else {
        n_cols = SCOPE_DISP_W / 2U;
        for (uint16_t i = 0; i < n_cols; i++) {
            uint8_t a = levels[i * 2U];
            uint8_t b = levels[i * 2U + 1U];
            pl[12U + i] = (a > b) ? a : b; /* peak-hold decimation keeps narrow carriers bright */
        }
    }
    wr_u16(pl + 10, n_cols);
    udp_send_dgram(RL_UDP_SCOPE_ROW, pl, (uint16_t)(12U + n_cols));
}

void remote_link_audio_in_48k_stereo(const int16_t *pcm, size_t frames)
{
    if (!s_rl.inited || !s_rl.st.connected || !s_rl.rig_online ||
        s_rl.cfg.no_audio || s_rl.st.codec == REMOTE_CODEC_NONE || !pcm || frames == 0U) return;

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
            s_rl.aud_ring[s_rl.aud_wr & RL_AUDIO_RING_MASK] = mono;
            s_rl.aud_wr++;
        }
    }
    RL_UNLOCK(s_rl.aud_lock);
}

static void push_decoded_16k_mono_to_bridge(const int16_t *mono, size_t n_smps)
{
    if (!mono || n_smps == 0 || n_smps > RL_WAN_FRAME_SMPS) return;
    int16_t *out48 = s_rl.audio_out48_tmp;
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

static void pump_outgoing_audio(void)
{
    if (!s_rl.st.connected || !s_rl.peer_udp_valid || !s_rl.rig_online ||
        s_rl.cfg.no_audio || s_rl.st.codec == REMOTE_CODEC_NONE) return;

    size_t frame_smps = (s_rl.st.codec == REMOTE_CODEC_PCM16)
                            ? RL_LAN_FRAME_SMPS
                            : RL_WAN_FRAME_SMPS;
    int16_t *pcm = s_rl.audio_mono_tmp;

    for (int burst = 0; burst < 6; burst++) {
        bool have = false;
        RL_LOCK(s_rl.aud_lock);
        if ((s_rl.aud_wr - s_rl.aud_rd) >= frame_smps) {
            for (size_t i = 0; i < frame_smps; i++) {
                pcm[i] = s_rl.aud_ring[(s_rl.aud_rd + i) & RL_AUDIO_RING_MASK];
            }
            s_rl.aud_rd += (uint32_t)frame_smps;
            have = true;
        }
        RL_UNLOCK(s_rl.aud_lock);
        if (!have) break;

        if (s_rl.st.codec == REMOTE_CODEC_PCM16) {
            uint8_t pl[RL_LAN_FRAME_SMPS * 2U];
            for (size_t i = 0; i < frame_smps; i++) {
                wr_u16(pl + i * 2U, (uint16_t)pcm[i]);
            }
            udp_send_dgram(RL_UDP_AUDIO_PCM16, pl, (uint16_t)(frame_smps * 2U));
        }
#if defined(HAVE_OPUS)
        else if (s_rl.st.codec == REMOTE_CODEC_OPUS && s_rl.opus_enc) {
            uint8_t enc_buf[256];
            int n = opus_encode(s_rl.opus_enc, pcm, (int)frame_smps, enc_buf, (opus_int32)sizeof(enc_buf));
            if (n > 0 && n <= (int)sizeof(enc_buf)) {
                udp_send_dgram(RL_UDP_AUDIO_OPUS, enc_buf, (uint16_t)n);
            }
        }
#endif
        else {
            uint8_t adpcm_buf[4U + RL_WAN_FRAME_SMPS / 2U];
            size_t n = ima_encode_block(&s_rl.ima_enc, pcm, frame_smps, adpcm_buf);
            udp_send_dgram(RL_UDP_AUDIO_ADPCM, adpcm_buf, (uint16_t)n);
        }
    }
}

static void handle_tcp_frame(uint8_t type, const uint8_t *pl, uint16_t plen, uint32_t now_ms)
{
    s_rl.last_rx_ms = now_ms;

    if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
        if (type == RL_TCP_HELLO && plen >= 8U) {
            remote_profile_t cli_prof = (pl[0] == 1U) ? REMOTE_PROF_WAN : REMOTE_PROF_LAN;
            uint8_t cli_caps = pl[1];
            remote_profile_t eff_prof = (s_rl.cfg.profile == REMOTE_PROF_WAN || cli_prof == REMOTE_PROF_WAN)
                                            ? REMOTE_PROF_WAN : REMOTE_PROF_LAN;
            s_rl.st.profile = eff_prof;
            s_rl.st.codec   = negotiate_codec(eff_prof, cli_caps);
            const cat_rig_state_t *cur_rig = cat_engine_get_state();
            s_rl.rig_online = (cur_rig && cur_rig->online);
            s_rl.session_id = (now_ms ^ 0xA59911U) | 1U;
            s_rl.st.connected = true;
            s_rl.connected_since_ms = now_ms;
            s_rl.udp_rx_seq_valid = false;
            audio_ring_reset();
            codecs_init_for_active();

            uint8_t w[10];
            w[0] = 1U;
            w[1] = (uint8_t)eff_prof;
            w[2] = (uint8_t)s_rl.st.codec;
            w[3] = s_rl.local_sdr_present ? 1U : 0U;
            wr_u16(w + 4, (uint16_t)(active_timeout_ms() / 1000U));
            wr_u32(w + 6, s_rl.session_id);
            tcp_send_frame(s_rl.tcp_fd, RL_TCP_WELCOME, w, sizeof(w));

            uint8_t rbuf[RL_RIG_WIRE_SZ];
            pack_rig_state(cat_engine_get_state(), rbuf);
            if (tcp_send_frame(s_rl.tcp_fd, RL_TCP_RIG_STATE, rbuf, sizeof(rbuf))) {
                memcpy(s_rl.last_rig_wire, rbuf, RL_RIG_WIRE_SZ);
                s_rl.last_rig_wire_valid = true;
                s_rl.last_state_tx_ms = now_ms;
            }

            const amp_status_t *ast = amp_client_get_status();
            uint8_t abuf[RL_AMP_WIRE_SZ];
            pack_amp_state(ast, abuf);
            if (tcp_send_frame(s_rl.tcp_fd, RL_TCP_AMP_STATE, abuf, sizeof(abuf))) {
                s_rl.last_amp_sent_state   = (int)ast->state;
                s_rl.last_amp_sent_pwr     = ast->power_level;
                s_rl.last_amp_sent_flash   = ast->disconnect_flash_on;
                s_rl.last_amp_sent_ws_conn = ast->ws_connected;
                s_rl.last_amp_state_tx_ms = now_ms;
            }

            recompute_quality();
            notify_status();
        } else if (type == RL_TCP_CAT_CMD && plen > 0 && plen < 128U) {
            char cmd[128];
            memcpy(cmd, pl, plen);
            cmd[plen] = '\0';
            if (s_rl.cat_rx_cb) {
                s_rl.cat_rx_cb(cmd, s_rl.cat_ctx);
            } else {
                cat_engine_send_cmd(cmd);
            }
        } else if (type == RL_TCP_CTRL && plen >= 9U) {
            uint8_t ctype = pl[0];
            uint32_t a0 = rd_u32(pl + 1);
            uint32_t a1 = rd_u32(pl + 5);
            if (s_rl.ctrl_cb) {
                s_rl.ctrl_cb(ctype, a0, a1, s_rl.ctrl_ctx);
            } else {
                if (ctype == REMOTE_CTRL_ANALOG_METER)      cat_engine_set_analog_meter_mode(a0 != 0);
                else if (ctype == REMOTE_CTRL_TX_METER_SEL) cat_engine_set_tx_meter_sel((uint8_t)a0);
                else if (ctype == REMOTE_CTRL_QRM_CONSOLE)  cat_engine_set_qrm_console_mode(a0 != 0);
                else if (ctype == REMOTE_CTRL_QRM_SYNC)     cat_engine_request_qrm_sync();
                else if (ctype == REMOTE_CTRL_SWR_RESET)    cat_engine_reset_swr_trip();
                else if (ctype == REMOTE_CTRL_DVS_TOGGLE) {
                    bool mute_tx = ((a0 >> 24) & 0x01U) != 0U;
                    int bnk = (int)((a0 >> 16) & 0xFFU);
                    int btn = (int)((a0 >> 8) & 0xFFU);
                    uint8_t ch = (uint8_t)(a0 & 0xFFU);
                    cat_engine_dvs_toggle(bnk, btn, ch, (uint16_t)a1, mute_tx);
                } else if (ctype == REMOTE_CTRL_DVS_STOP) {
                    cat_engine_dvs_stop();
                } else if (ctype == REMOTE_CTRL_AMP_BYPASS) {
                    (void)amp_client_toggle_bypass();
                } else if (ctype == REMOTE_CTRL_AMP_PWR_LVL) {
                    (void)amp_client_toggle_power_level();
                } else if (ctype == REMOTE_CTRL_AMP_POWER_OFF) {
                    (void)amp_client_power_off();
                }
            }
        } else if (type == RL_TCP_SCOPE_CFG && plen >= RL_SCOPE_CFG_WIRE_SZ) {
            remote_scope_cfg_t nc;
            unpack_scope_cfg(pl, &nc);
            bool act_changed = (nc.active != s_rl.srv_scope_cfg.active);
            bool hw_changed = act_changed ||
                              (nc.if_hz != s_rl.srv_scope_cfg.if_hz) ||
                              (nc.sample_rate_hz != s_rl.srv_scope_cfg.sample_rate_hz) ||
                              (nc.gain_db10 != s_rl.srv_scope_cfg.gain_db10) ||
                              (nc.ppm != s_rl.srv_scope_cfg.ppm);
            s_rl.srv_scope_cfg = nc;
            if (act_changed) {
                cat_engine_set_scope_mode(nc.active);
            }
            if (hw_changed && s_rl.scope_hw_cb) {
                s_rl.scope_hw_cb(nc.active, nc.if_hz, nc.sample_rate_hz,
                                 nc.gain_db10, nc.ppm, s_rl.scope_hw_ctx);
            }
        } else if (type == RL_TCP_DISCONNECT) {
            drop_active_session(true);
        }
    } else if (s_rl.cfg.role == REMOTE_ROLE_CLIENT) {
        if (type == RL_TCP_WELCOME && plen >= 10U) {
            if (pl[0] == 0U) {
                drop_active_session(false);
                return;
            }
            if (pl[2] > (uint8_t)REMOTE_CODEC_ADPCM) {
                drop_active_session(false);
                return;
            }
            if (s_rl.cfg.no_audio && pl[2] != (uint8_t)REMOTE_CODEC_NONE) {
                printf("[REMOTE] WARNING: Server negotiated %s despite client NO AUDIO (rebuild server to v37+)\n",
                       remote_link_codec_str((remote_codec_t)pl[2]));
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
            s_rl.session_id            = rd_u32(pl + 6);
            s_rl.st.connected = true;
            s_rl.connected_since_ms = now_ms;
            s_rl.udp_rx_seq_valid = false;
            audio_ring_reset();
            codecs_init_for_active();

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
            update_rig_online(st.online);
            cat_engine_apply_remote_state(&st, now_ms);
        } else if (type == RL_TCP_CAT_RX && plen >= 2U && plen < 128U) {
            cat_engine_apply_remote_frame((const char *)pl, plen, now_ms);
        } else if (type == RL_TCP_AMP_STATE && plen >= RL_AMP_WIRE_SZ) {
            amp_status_t ast;
            unpack_amp_state(pl, &ast);
            amp_client_apply_remote_state(&ast);
        } else if (type == RL_TCP_DISCONNECT) {
            drop_active_session(false);
        }
    }
}

static void poll_tcp_rx(uint32_t now_ms)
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
                drop_active_session(false);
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
            drop_active_session(false);
            return;
        }
        s_rl.tcp_connecting = false;
        set_tcp_opts(s_rl.tcp_fd);
        uint8_t hello[8];
        hello[0] = (uint8_t)s_rl.cfg.profile;
        hello[1] = local_codec_caps();
        wr_u16(hello + 2, (uint16_t)(active_timeout_ms() / 1000U));
        wr_u32(hello + 4, 0U);
        if (tcp_send_frame(s_rl.tcp_fd, RL_TCP_HELLO, hello, sizeof(hello))) {
            s_rl.last_rx_ms = now_ms;
        }
        return;
    }

    for (int iter = 0; iter < 8; iter++) {
        size_t space = sizeof(s_rl.tcp_rx_buf) - s_rl.tcp_rx_len;
        if (space == 0) {
            s_rl.tcp_rx_len = 0;
            space = sizeof(s_rl.tcp_rx_buf);
        }
        ssize_t n = recv(s_rl.tcp_fd, s_rl.tcp_rx_buf + s_rl.tcp_rx_len, space, 0);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            drop_active_session(true);
            return;
        }
        if (n == 0) {
            drop_active_session(true);
            return;
        }
        s_rl.bytes_rx_win += (uint32_t)n;
        s_rl.tcp_rx_len += (size_t)n;

        while (s_rl.tcp_rx_len >= RL_TCP_HDR_SZ) {
            if (s_rl.tcp_rx_buf[0] != RL_MAGIC0 || s_rl.tcp_rx_buf[1] != RL_MAGIC1 ||
                s_rl.tcp_rx_buf[2] != RL_PROTO_VER) {
                printf("[REMOTE] Corrupt TCP frame header - dropping link\n");
                fflush(stdout);
                drop_active_session(true);
                return;
            }
            uint8_t  type = s_rl.tcp_rx_buf[3];
            uint16_t plen = rd_u16(s_rl.tcp_rx_buf + 6);
            if (plen > RL_MAX_TCP_PAYLOAD) {
                printf("[REMOTE] Oversized TCP frame (%u B) - dropping link\n", (unsigned)plen);
                fflush(stdout);
                drop_active_session(true);
                return;
            }
            size_t total = RL_TCP_HDR_SZ + (size_t)plen;
            if (s_rl.tcp_rx_len < total) break;

            handle_tcp_frame(type, s_rl.tcp_rx_buf + RL_TCP_HDR_SZ, plen, now_ms);
            if (s_rl.tcp_fd < 0) return;

            size_t rem = s_rl.tcp_rx_len - total;
            if (rem > 0) {
                memmove(s_rl.tcp_rx_buf, s_rl.tcp_rx_buf + total, rem);
            }
            s_rl.tcp_rx_len = rem;
        }
    }
}

static void poll_udp_rx(uint32_t now_ms)
{
    if (s_rl.udp_fd < 0) return;

    uint8_t *buf = s_rl.udp_rx_buf;
    for (int iter = 0; iter < 32; iter++) {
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
        uint32_t sid  = rd_u32(buf + 4);
        uint16_t seq  = rd_u16(buf + 8);
        uint16_t plen = rd_u16(buf + 10);
        if (plen > RL_MAX_UDP_PAYLOAD || (size_t)n < RL_UDP_HDR_SZ + (size_t)plen) continue;
        if (!s_rl.st.connected || sid != s_rl.session_id) continue;

        s_rl.bytes_rx_win += (uint32_t)n;
        s_rl.last_rx_ms = now_ms;

        if (s_rl.cfg.role == REMOTE_ROLE_SERVER) {
            s_rl.peer_udp = src;
            s_rl.peer_udp_valid = true;
        }

        uint16_t missed = 0;
        if (s_rl.udp_rx_seq_valid) {
            uint16_t diff = (uint16_t)(seq - s_rl.udp_rx_last_seq);
            if (diff == 0 || diff > 32768U) {
                continue;
            }
            if (diff > 1U) {
                missed = (uint16_t)(diff - 1U);
                if (missed > 10U) missed = 10U;
                s_rl.udp_rx_lost_win += missed;
            }
        }
        s_rl.udp_rx_seq_valid = true;
        s_rl.udp_rx_last_seq = seq;
        s_rl.udp_rx_ok_win++;

        const uint8_t *pl = buf + RL_UDP_HDR_SZ;

        if (type == RL_UDP_HB_PING && s_rl.cfg.role == REMOTE_ROLE_SERVER && plen >= 8U) {
            uint8_t pong[10];
            memcpy(pong, pl, 4);
            wr_u32(pong + 4, now_ms);
            wr_u16(pong + 8, s_rl.st.loss_pct_x10);
            udp_send_dgram(RL_UDP_HB_PONG, pong, sizeof(pong));
        } else if (type == RL_UDP_HB_PONG && s_rl.cfg.role == REMOTE_ROLE_CLIENT && plen >= 10U) {
            uint32_t sent_ms = rd_u32(pl);
            uint32_t rtt = now_ms - sent_ms;
            if (rtt < 5000U) {
                if (s_rl.rtt_est_ms <= 0.1f) s_rl.rtt_est_ms = (float)rtt;
                else s_rl.rtt_est_ms += 0.25f * ((float)rtt - s_rl.rtt_est_ms);
                s_rl.st.rtt_ms = (uint16_t)(s_rl.rtt_est_ms + 0.5f);
            }
            recompute_quality();
        } else if (type == RL_UDP_AUDIO_PCM16 && plen >= 4U && (plen & 1U) == 0U) {
            if (!s_rl.rig_online || s_rl.cfg.no_audio || s_rl.st.codec == REMOTE_CODEC_NONE) continue;
            size_t n_smps = plen / 2U;
            if (n_smps <= RL_WAN_FRAME_SMPS) {
                int16_t *mono = s_rl.audio_mono_tmp;
                for (size_t i = 0; i < n_smps; i++) {
                    mono[i] = rd_i16(pl + i * 2U);
                }
                if (s_rl.last_audio_rx_ms != 0U) {
                    float expected = (float)n_smps * 1000.0f / (float)RL_AUDIO_RATE_HZ;
                    float dt = (float)(now_ms - s_rl.last_audio_rx_ms);
                    float d = dt - expected;
                    if (d < 0.0f) d = -d;
                    if (d < 200.0f) {
                        s_rl.jitter_est_ms += (d - s_rl.jitter_est_ms) * 0.125f;
                        s_rl.st.jitter_ms = (uint16_t)(s_rl.jitter_est_ms + 0.5f);
                    }
                }
                s_rl.last_audio_rx_ms = now_ms;
                push_decoded_16k_mono_to_bridge(mono, n_smps);
            }
        }
#if defined(HAVE_OPUS)
        else if (type == RL_UDP_AUDIO_OPUS && s_rl.opus_dec && plen > 0) {
            if (!s_rl.rig_online || s_rl.cfg.no_audio || s_rl.st.codec == REMOTE_CODEC_NONE) continue;
            int16_t *mono = s_rl.audio_mono_tmp;
            if (missed > 0 && missed <= 2U) {
                int n_plc = opus_decode(s_rl.opus_dec, NULL, 0, mono, (int)RL_WAN_FRAME_SMPS, 0);
                if (n_plc > 0) push_decoded_16k_mono_to_bridge(mono, (size_t)n_plc);
            }
            int n_dec = opus_decode(s_rl.opus_dec, pl, (opus_int32)plen, mono, (int)RL_WAN_FRAME_SMPS, 0);
            if (n_dec > 0) {
                if (s_rl.last_audio_rx_ms != 0U) {
                    float dt = (float)(now_ms - s_rl.last_audio_rx_ms);
                    float d = dt - 20.0f;
                    if (d < 0.0f) d = -d;
                    if (d < 200.0f) {
                        s_rl.jitter_est_ms += (d - s_rl.jitter_est_ms) * 0.125f;
                        s_rl.st.jitter_ms = (uint16_t)(s_rl.jitter_est_ms + 0.5f);
                    }
                }
                s_rl.last_audio_rx_ms = now_ms;
                push_decoded_16k_mono_to_bridge(mono, (size_t)n_dec);
            }
        }
#endif
        else if (type == RL_UDP_AUDIO_ADPCM && plen >= 4U) {
            if (!s_rl.rig_online || s_rl.cfg.no_audio || s_rl.st.codec == REMOTE_CODEC_NONE) continue;
            int16_t *mono = s_rl.audio_mono_tmp;
            size_t n_dec = ima_decode_block(pl, plen, mono, RL_WAN_FRAME_SMPS);
            if (n_dec > 0) {
                if (s_rl.last_audio_rx_ms != 0U) {
                    float dt = (float)(now_ms - s_rl.last_audio_rx_ms);
                    float d = dt - 20.0f;
                    if (d < 0.0f) d = -d;
                    if (d < 200.0f) {
                        s_rl.jitter_est_ms += (d - s_rl.jitter_est_ms) * 0.125f;
                        s_rl.st.jitter_ms = (uint16_t)(s_rl.jitter_est_ms + 0.5f);
                    }
                }
                s_rl.last_audio_rx_ms = now_ms;
                push_decoded_16k_mono_to_bridge(mono, n_dec);
            }
        } else if (type == RL_UDP_FAST_METER && s_rl.cfg.role == REMOTE_ROLE_CLIENT && plen >= 8U) {
            uint8_t flags = pl[7];
            cat_engine_apply_remote_meters(pl[0], pl[1], pl[2], pl[3], pl[4], pl[5], pl[6],
                                           (flags & 1U) != 0, (flags & 2U) != 0, (flags & 4U) != 0,
                                           now_ms);
        } else if (type == RL_UDP_AMP_RF && s_rl.cfg.role == REMOTE_ROLE_CLIENT && plen >= 10U) {
            amp_client_apply_remote_rf(rd_u16(pl + 0), rd_u16(pl + 2),
                                       rd_u16(pl + 4), rd_u16(pl + 6),
                                       rd_u16(pl + 8));
        } else if (type == RL_UDP_SCOPE_ROW && s_rl.cfg.role == REMOTE_ROLE_CLIENT && plen >= 12U) {
            uint32_t srate  = rd_u32(pl + 0);
            uint16_t vx0    = rd_u16(pl + 4);
            uint16_t vx1    = rd_u16(pl + 6);
            uint8_t  sflags = pl[8];
            uint16_t n_cols = rd_u16(pl + 10);
            if ((size_t)plen >= 12U + (size_t)n_cols &&
                (n_cols == SCOPE_DISP_W || n_cols == SCOPE_DISP_W / 2U)) {
                const uint8_t *cols = pl + 12U;
                if (n_cols == SCOPE_DISP_W) {
                    memcpy(s_rl.cli_scope_frame.levels, cols, SCOPE_DISP_W);
                } else {
                    /* Linear 2x horizontal upscale from 480 -> 960 */
                    for (uint16_t i = 0; i < n_cols; i++) {
                        uint8_t c0 = cols[i];
                        uint8_t c1 = (i + 1U < n_cols) ? cols[i + 1U] : c0;
                        s_rl.cli_scope_frame.levels[i * 2U]      = c0;
                        s_rl.cli_scope_frame.levels[i * 2U + 1U] = (uint8_t)(((uint16_t)c0 + (uint16_t)c1) >> 1);
                    }
                }
                for (uint16_t x = 0; x < SCOPE_DISP_W; x++) {
                    s_rl.cli_scope_frame.valid[x] = (vx0 < SCOPE_DISP_W && x >= vx0 && x <= vx1) ? 1U : 0U;
                }
                s_rl.cli_scope_frame.sample_rate_hz = srate;
                s_rl.cli_scope_frame.live_hw        = (sflags & 1U) != 0U;
                s_rl.cli_scope_frame.hi_res         = (sflags & 2U) != 0U;
                s_rl.cli_scope_frame.seq++;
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

    if (bind(lfd, (struct sockaddr *)&addr, sizeof(addr)) != 0 || listen(lfd, 2) != 0) {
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
    printf("[REMOTE] SERVER listening on 0.0.0.0:%u (TCP + UDP)\n", (unsigned)port);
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
        wr_u16(hello + 2, (uint16_t)(active_timeout_ms() / 1000U));
        wr_u32(hello + 4, 0U);
        tcp_send_frame(s_rl.tcp_fd, RL_TCP_HELLO, hello, sizeof(hello));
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
    RL_MUTEX_INIT(s_rl.aud_lock);
    s_rl.tcp_listen_fd       = -1;
    s_rl.tcp_fd              = -1;
    s_rl.udp_fd              = -1;
    s_rl.last_amp_sent_state = -1;
    s_rl.last_amp_sent_pwr   = 255U;
    s_rl.cat_rx_cb     = cat_rx_cb;
    s_rl.cat_ctx       = cat_ctx;
    s_rl.inited        = true;
}

void remote_link_set_ctrl_cb(remote_ctrl_cb_t ctrl_cb, void *ctx)
{
    s_rl.ctrl_cb  = ctrl_cb;
    s_rl.ctrl_ctx = ctx;
}

void remote_link_set_status_cb(remote_status_cb_t st_cb, void *ctx)
{
    s_rl.status_cb  = st_cb;
    s_rl.status_ctx = ctx;
}

void remote_link_apply_config(const panel_remote_cfg_t *cfg, uint32_t now_ms)
{
    if (!s_rl.inited || !cfg) return;

    bool changed = (cfg->role != s_rl.cfg.role) ||
                   (cfg->profile != s_rl.cfg.profile) ||
                   (cfg->no_audio != s_rl.cfg.no_audio) ||
                   (cfg->port != s_rl.cfg.port) ||
                   (strncmp(cfg->server_ip, s_rl.cfg.server_ip, sizeof(s_rl.cfg.server_ip)) != 0);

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
        audio_bridge_set_rx_tap(s_rl.cfg.no_audio ? NULL : audio_tap_adapter, NULL);
        audio_bridge_set_tx_tap(NULL, NULL);
        cat_engine_set_remote_client_mode(false);
        amp_client_set_remote_client_mode(false);
        (void)open_server_sockets(s_rl.cfg.port);
    } else if (s_rl.cfg.role == REMOTE_ROLE_CLIENT) {
        audio_bridge_set_rx_tap(NULL, NULL);
        audio_bridge_set_tx_tap(s_rl.cfg.no_audio ? NULL : audio_tap_adapter, NULL);
        cat_engine_set_remote_client_mode(true);
        amp_client_set_remote_client_mode(true);
        start_client_connect(now_ms);
    } else {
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

void remote_link_tick(uint32_t now_ms)
{
    if (!s_rl.inited || s_rl.cfg.role == REMOTE_ROLE_LOCAL) return;

    if (s_rl.cfg.role == REMOTE_ROLE_SERVER && s_rl.tcp_listen_fd >= 0) {
        struct sockaddr_in cli;
        socklen_t clen = sizeof(cli);
        int cfd = accept(s_rl.tcp_listen_fd, (struct sockaddr *)&cli, &clen);
        if (cfd >= 0) {
            if (s_rl.tcp_fd >= 0) {
                uint8_t rej[10];
                memset(rej, 0, sizeof(rej));
                tcp_send_frame(cfd, RL_TCP_WELCOME, rej, sizeof(rej));
                close(cfd);
            } else {
                set_nonblock(cfd);
                set_tcp_opts(cfd);
                s_rl.tcp_fd = cfd;
                s_rl.tcp_connecting = false;
                s_rl.tcp_rx_len = 0;
                s_rl.last_rx_ms = now_ms;
                inet_ntop(AF_INET, &cli.sin_addr, s_rl.st.peer_ip, sizeof(s_rl.st.peer_ip));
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
    poll_tcp_rx(now_ms);
    poll_udp_rx(now_ms);

    if (s_rl.tcp_fd >= 0) {
        uint32_t tmo = active_timeout_ms();
        if ((now_ms - s_rl.last_rx_ms) > tmo) {
            printf("[REMOTE] Session timeout (>%us) - dropping link\n", (unsigned)(tmo / 1000U));
            fflush(stdout);
            drop_active_session(true);
        }
    }

    if (s_rl.st.connected && s_rl.cfg.role == REMOTE_ROLE_CLIENT && s_rl.peer_udp_valid) {
        uint32_t hb_int = (s_rl.st.profile == REMOTE_PROF_WAN) ? RL_HB_WAN_MS : RL_HB_LAN_MS;
        if (s_rl.last_hb_tx_ms == 0U || (now_ms - s_rl.last_hb_tx_ms) >= hb_int) {
            s_rl.last_hb_tx_ms = now_ms;
            uint8_t ping[8];
            wr_u32(ping + 0, now_ms);
            wr_u16(ping + 4, s_rl.st.loss_pct_x10);
            wr_u16(ping + 6, s_rl.st.jitter_ms);
            udp_send_dgram(RL_UDP_HB_PING, ping, sizeof(ping));
        }
    }

    pump_outgoing_audio();
    pump_server_scope(now_ms);

    if ((now_ms - s_rl.last_stats_ms) >= 1000U) {
        s_rl.last_stats_ms = now_ms;
        if (s_rl.st.connected) {
            s_rl.st.uptime_sec = (now_ms - s_rl.connected_since_ms) / 1000U;
            s_rl.st.rx_kbps = (uint16_t)((s_rl.bytes_rx_win * 8U) / 1000U);
            s_rl.st.tx_kbps = (uint16_t)((s_rl.bytes_tx_win * 8U) / 1000U);

            uint32_t tot = s_rl.udp_rx_ok_win + s_rl.udp_rx_lost_win;
            if (tot > 0U) {
                uint32_t l10 = (s_rl.udp_rx_lost_win * 1000U) / tot;
                if (l10 > 1000U) l10 = 1000U;
                s_rl.st.loss_pct_x10 = (uint16_t)l10;
            } else {
                s_rl.st.loss_pct_x10 = 0U;
            }
            s_rl.bytes_rx_win = 0;
            s_rl.bytes_tx_win = 0;
            s_rl.udp_rx_ok_win = 0;
            s_rl.udp_rx_lost_win = 0;
            recompute_quality();
        }
        if ((now_ms - s_rl.last_status_push_ms) >= 1000U) {
            s_rl.last_status_push_ms = now_ms;
            notify_status();
        }
    }
}

void remote_link_shutdown(void)
{
    if (!s_rl.inited) return;
    if (s_rl.tcp_fd >= 0 && s_rl.st.connected) {
        tcp_send_frame(s_rl.tcp_fd, RL_TCP_DISCONNECT, NULL, 0);
    }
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
    tcp_send_frame(s_rl.tcp_fd, RL_TCP_CAT_CMD, (const uint8_t *)cmd, (uint16_t)len);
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
    wr_u32(pl + 1, arg0);
    wr_u32(pl + 5, arg1);
    tcp_send_frame(s_rl.tcp_fd, RL_TCP_CTRL, pl, sizeof(pl));
    return true;
}

void remote_link_on_local_rig_state(const cat_rig_state_t *st, uint32_t now_ms)
{
    if (!s_rl.inited || s_rl.cfg.role != REMOTE_ROLE_SERVER || !s_rl.st.connected || !st) {
        return;
    }
    update_rig_online(st->online);

    if (s_rl.peer_udp_valid && (st->is_tx || st->analog_meter_mode || st->scope_mode)) {
        uint32_t min_m = (s_rl.st.profile == REMOTE_PROF_WAN) ? RL_METER_WAN_MS : RL_METER_LAN_MS;
        if ((now_ms - s_rl.last_meter_tx_ms) >= min_m) {
            s_rl.last_meter_tx_ms = now_ms;
            uint8_t m[8];
            m[0] = st->rm0_raw;
            m[1] = st->rm0_peak_raw;
            m[2] = st->po_raw;
            m[3] = st->swr_raw;
            m[4] = st->alc_raw;
            m[5] = st->po_peak_raw;
            m[6] = st->alc_peak_raw;
            m[7] = (uint8_t)((st->is_tx ? 1U : 0U) | (st->is_busy ? 2U : 0U) | (st->online ? 4U : 0U));
            udp_send_dgram(RL_UDP_FAST_METER, m, sizeof(m));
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
            if (tcp_send_frame(s_rl.tcp_fd, RL_TCP_RIG_STATE, rbuf, sizeof(rbuf))) {
                memcpy(s_rl.last_rig_wire, rbuf, RL_RIG_WIRE_SZ);
                s_rl.last_rig_wire_valid = true;
            }
        }
    }
}

void remote_link_on_local_cat_frame(const char *frame, size_t len)
{
    if (!s_rl.inited || s_rl.cfg.role != REMOTE_ROLE_SERVER ||
        !s_rl.st.connected || s_rl.tcp_fd < 0 || !frame || len < 2U) {
        return;
    }
    if (len > 120U) len = 120U;
    tcp_send_frame(s_rl.tcp_fd, RL_TCP_CAT_RX, (const uint8_t *)frame, (uint16_t)len);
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
    tcp_send_frame(s_rl.tcp_fd, RL_TCP_SCOPE_CFG, pl, sizeof(pl));
    return true;
}

bool remote_link_get_scope_frame(remote_scope_frame_t *out, uint32_t *last_seq)
{
    if (!out || !last_seq) return false;
    if (s_rl.cli_scope_frame.seq == *last_seq || s_rl.cli_scope_frame.sample_rate_hz == 0U) {
        return false;
    }
    *out = s_rl.cli_scope_frame;
    *last_seq = s_rl.cli_scope_frame.seq;
    return true;
}

void remote_link_on_local_amp_state(const amp_status_t *st, uint32_t now_ms)
{
    if (!s_rl.inited || s_rl.cfg.role != REMOTE_ROLE_SERVER || !s_rl.st.connected || !st) {
        return;
    }

    /* Fast RF watts/SWR stream over UDP during OPERATE */
    if (s_rl.peer_udp_valid && st->state == AMP_STATE_OPERATE) {
        uint32_t min_m = (s_rl.st.profile == REMOTE_PROF_WAN) ? RL_METER_WAN_MS : RL_METER_LAN_MS;
        if ((now_ms - s_rl.last_amp_rf_tx_ms) >= min_m) {
            s_rl.last_amp_rf_tx_ms = now_ms;
            uint8_t rf[10];
            wr_u16(rf + 0, st->in_fwd_x10);
            wr_u16(rf + 2, st->out_fwd_x10);
            wr_u16(rf + 4, st->out_rev_x10);
            wr_u16(rf + 6, st->out_fwd_peak_x10);
            wr_u16(rf + 8, st->swr_x100);
            udp_send_dgram(RL_UDP_AMP_RF, rf, sizeof(rf));
        }
    }

    /* Full amp status over reliable TCP (rate-limited, immediate on state/flash/ws change) */
    bool urgent = ((int)st->state != s_rl.last_amp_sent_state) ||
                  (st->power_level != s_rl.last_amp_sent_pwr) ||
                  (st->disconnect_flash_on != s_rl.last_amp_sent_flash) ||
                  (st->ws_connected != s_rl.last_amp_sent_ws_conn);
    if (urgent || (now_ms - s_rl.last_amp_state_tx_ms) >= 250U) {
        s_rl.last_amp_state_tx_ms = now_ms;
        uint8_t abuf[RL_AMP_WIRE_SZ];
        pack_amp_state(st, abuf);
        if (tcp_send_frame(s_rl.tcp_fd, RL_TCP_AMP_STATE, abuf, sizeof(abuf))) {
            s_rl.last_amp_sent_state   = (int)st->state;
            s_rl.last_amp_sent_pwr     = st->power_level;
            s_rl.last_amp_sent_flash   = st->disconnect_flash_on;
            s_rl.last_amp_sent_ws_conn = st->ws_connected;
        }
    }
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


