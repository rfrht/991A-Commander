#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE

#include "wire_le.h"
#include "web_mobile_html.h"
#include "web_tv_html.h"

#include <arpa/inet.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

/* Remote-link protocol constants (RL_PROTO_VER = 1, matches remote_link.c) */
#define RL_MAGIC0              0x46U /* 'F' */
#define RL_MAGIC1              0x39U /* '9' */
#define RL_PROTO_VER           1U
#define RL_TCP_HDR_SZ          8U
#define RL_UDP_HDR_SZ          12U
#define RL_MAX_TCP_PAYLOAD     512U
#define RL_MAX_UDP_PAYLOAD     1024U
#define RL_RIG_WIRE_SZ         104U
#define RL_AMP_WIRE_SZ         28U
#define RL_SCOPE_CFG_WIRE_SZ   32U

#define RL_TCP_HELLO           1U
#define RL_TCP_WELCOME         2U
#define RL_TCP_CAT_CMD         3U
#define RL_TCP_RIG_STATE       4U
#define RL_TCP_CTRL            5U
#define RL_TCP_DISCONNECT      6U
#define RL_TCP_CAT_RX          7U
#define RL_TCP_AMP_STATE       8U
#define RL_TCP_SCOPE_CFG       9U

#define RL_UDP_HB_PING         10U
#define RL_UDP_HB_PONG         11U
#define RL_UDP_AUDIO_PCM16     12U
#define RL_UDP_AUDIO_OPUS      13U
#define RL_UDP_AUDIO_ADPCM     14U
#define RL_UDP_FAST_METER      15U
#define RL_UDP_AMP_RF          16U
#define RL_UDP_SCOPE_ROW       17U

#define RL_CAP_PCM16           (1U << 0)
#define RL_CAP_OPUS            (1U << 1)
#define RL_CAP_ADPCM           (1U << 2)

#define WB_AUD_ADPCM           0U
#define WB_AUD_PCM16           1U
#define WB_AUD_OPUS            2U

#define RL_CODEC_NONE          0U
#define RL_CODEC_PCM16         1U
#define RL_CODEC_OPUS          2U
#define RL_CODEC_ADPCM         3U

#define RL_CTRL_ANALOG_METER   1U
#define RL_CTRL_SWR_RESET      5U
#define RL_CTRL_DVS_TOGGLE     6U
#define RL_CTRL_DVS_STOP       7U
#define RL_CTRL_AMP_BYPASS     8U
#define RL_CTRL_AMP_PWR_LVL    9U
#define RL_CTRL_AMP_POWER_OFF  10U

#define RL_AMP_OFFLINE         0U
#define RL_AMP_STANDBY         1U
#define RL_AMP_WAIT            2U
#define RL_AMP_OPERATE         3U
#define RL_AMP_QUIESCENT       4U

#define MAX_HTTP_CLIENTS       8
#define MAX_WS_SESSIONS        4
#define HTTP_RX_MAX            4096U
#define WS_RX_MAX              8192U
#define WS_TX_INIT_CAP         32768U
#define WS_TX_MAX_CAP          393216U
#define WS_TX_FLUSH_HWM        8192U
#define WS_TX_SCOPE_DROP_HWM   16384U
#define CFG_JSON_MAX           262144U
#define WS_TX_HB_TIMEOUT_MS    3000U
#define WS_RX_HB_TIMEOUT_MS    10000U
#define WS_PING_INTERVAL_MS    2000U
#define TX_HOLD_MS             2000U
#define MTR_PUSH_MS            80U
#define MTR_PUSH_TV_MS         40U
#define RL_RECONNECT_MS        1000U
#define RL_SESSION_TMO_MS      5000U
#define MAX_POLL_CMDS          16

static volatile sig_atomic_t s_quit = 0;

static void on_sig(int sig)
{
    (void)sig;
    s_quit = 1;
}

static uint32_t now_ms_mono(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L));
}

static void set_nonblock(int fd)
{
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0) {
        (void)fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    }
}

static void set_tcp_opts(int fd)
{
    int one = 1;
    (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    (void)setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
}

/* --- Pure-C FIPS 180-4 SHA-1 & Base64 for RFC 6455 WebSocket Accept --- */
static inline uint32_t sha1_rol(uint32_t v, unsigned n)
{
    return (v << n) | (v >> (32U - n));
}

static void sha1_transform(uint32_t st[5], const uint8_t blk[64])
{
    uint32_t w[80];
    for (int i = 0; i < 16; i++) {
        w[i] = ((uint32_t)blk[i * 4] << 24) | ((uint32_t)blk[i * 4 + 1] << 16) |
               ((uint32_t)blk[i * 4 + 2] << 8) | (uint32_t)blk[i * 4 + 3];
    }
    for (int i = 16; i < 80; i++) {
        w[i] = sha1_rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1U);
    }
    uint32_t a = st[0], b = st[1], c = st[2], d = st[3], e = st[4];
    for (int i = 0; i < 80; i++) {
        uint32_t f, k;
        if (i < 20)      { f = (b & c) | ((~b) & d); k = 0x5A827999U; }
        else if (i < 40) { f = b ^ c ^ d;            k = 0x6ED9EBA1U; }
        else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDCU; }
        else             { f = b ^ c ^ d;            k = 0xCA62C1D6U; }
        uint32_t t = sha1_rol(a, 5U) + f + e + k + w[i];
        e = d; d = c; c = sha1_rol(b, 30U); b = a; a = t;
    }
    st[0] += a; st[1] += b; st[2] += c; st[3] += d; st[4] += e;
}

static void sha1_digest(const uint8_t *data, size_t len, uint8_t out[20])
{
    uint32_t st[5] = { 0x67452301U, 0xEFCDAB89U, 0x98BADCFEU, 0x10325476U, 0xC3D2E1F0U };
    uint8_t blk[64];
    size_t pos = 0;
    while (pos + 64U <= len) {
        sha1_transform(st, data + pos);
        pos += 64U;
    }
    size_t rem = len - pos;
    memset(blk, 0, sizeof(blk));
    if (rem > 0U) memcpy(blk, data + pos, rem);
    blk[rem++] = 0x80U;
    if (rem > 56U) {
        sha1_transform(st, blk);
        memset(blk, 0, sizeof(blk));
    }
    uint64_t bits = (uint64_t)len * 8ULL;
    for (int i = 0; i < 8; i++) {
        blk[56 + i] = (uint8_t)((bits >> (56 - i * 8)) & 0xFFU);
    }
    sha1_transform(st, blk);
    for (int i = 0; i < 5; i++) {
        out[i * 4 + 0] = (uint8_t)((st[i] >> 24) & 0xFFU);
        out[i * 4 + 1] = (uint8_t)((st[i] >> 16) & 0xFFU);
        out[i * 4 + 2] = (uint8_t)((st[i] >> 8) & 0xFFU);
        out[i * 4 + 3] = (uint8_t)(st[i] & 0xFFU);
    }
}

static size_t b64_encode(const uint8_t *in, size_t len, char *out, size_t out_sz)
{
    static const char k_b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t o = 0;
    for (size_t i = 0; i < len && o + 4U < out_sz; i += 3U) {
        uint32_t v = ((uint32_t)in[i]) << 16;
        if (i + 1U < len) v |= ((uint32_t)in[i + 1U]) << 8;
        if (i + 2U < len) v |= (uint32_t)in[i + 2U];
        out[o++] = k_b64[(v >> 18) & 63U];
        out[o++] = k_b64[(v >> 12) & 63U];
        out[o++] = (i + 1U < len) ? k_b64[(v >> 6) & 63U] : '=';
        out[o++] = (i + 2U < len) ? k_b64[v & 63U] : '=';
    }
    out[o] = '\0';
    return o;
}

static void init_ws_token(char out_hex[33])
{
    uint8_t rnd[16];
    size_t got = 0U;
    int fd = open("/dev/urandom", O_RDONLY);
    if (fd >= 0) {
        while (got < sizeof(rnd)) {
            ssize_t n = read(fd, rnd + got, sizeof(rnd) - got);
            if (n > 0) got += (size_t)n;
            else if (n < 0 && errno == EINTR) continue;
            else break;
        }
        close(fd);
    }
    if (got < sizeof(rnd)) {
        struct timespec ts1, ts2;
        clock_gettime(CLOCK_MONOTONIC, &ts1);
        clock_gettime(CLOCK_REALTIME, &ts2);
        uint8_t seed[40];
        memset(seed, 0, sizeof(seed));
        memcpy(seed + 0, &ts1, sizeof(ts1) <= 16U ? sizeof(ts1) : 16U);
        memcpy(seed + 16, &ts2, sizeof(ts2) <= 16U ? sizeof(ts2) : 16U);
        uint32_t pid = (uint32_t)getpid();
        wire_wr_u32(seed + 32, pid);
        uint8_t dig[20];
        sha1_digest(seed, sizeof(seed), dig);
        memcpy(rnd, dig, sizeof(rnd));
    }
    static const char k_hex[] = "0123456789abcdef";
    for (size_t i = 0; i < sizeof(rnd); i++) {
        out_hex[i * 2U]      = k_hex[(rnd[i] >> 4) & 0x0FU];
        out_hex[i * 2U + 1U] = k_hex[rnd[i] & 0x0FU];
    }
    out_hex[32] = '\0';
}

static bool ct_streq(const char *a, const char *b, size_t len)
{
    uint8_t diff = 0U;
    for (size_t i = 0; i < len; i++) {
        diff |= (uint8_t)((uint8_t)a[i] ^ (uint8_t)b[i]);
    }
    return (diff == 0U);
}

/* --- Calibrated FT-991A meter LUTs matching cat_engine.c --- */
typedef struct { uint8_t raw; uint16_t val; } lut_pt_t;

static uint16_t lut_interp(uint8_t raw, const lut_pt_t *lut, size_t n)
{
    for (size_t i = 1; i < n; i++) {
        if (raw <= lut[i].raw) {
            uint32_t r0 = lut[i - 1].raw, r1 = lut[i].raw;
            uint32_t v0 = lut[i - 1].val, v1 = lut[i].val;
            return (uint16_t)(v0 + ((uint32_t)(raw - r0) * (v1 - v0) + (r1 - r0) / 2U) / (r1 - r0));
        }
    }
    return lut[n - 1].val;
}

static uint16_t meter_po_watts(uint8_t raw)
{
    static const lut_pt_t lut[] = {
        { 0, 0 }, { 35, 5 }, { 61, 10 }, { 85, 20 },
        { 111, 30 }, { 150, 50 }, { 204, 100 }, { 255, 150 }
    };
    return (raw == 0U) ? 0U : lut_interp(raw, lut, sizeof(lut) / sizeof(lut[0]));
}

static uint16_t meter_swr_x10(uint8_t raw)
{
    static const lut_pt_t lut[] = {
        { 0, 10 }, { 13, 11 }, { 24, 12 }, { 35, 13 },
        { 52, 15 }, { 89, 20 }, { 130, 30 }, { 170, 50 }, { 212, 99 }
    };
    if (raw == 0U) return 10U;
    if (raw >= 213U) return 999U;
    return lut_interp(raw, lut, sizeof(lut) / sizeof(lut[0]));
}

static uint8_t meter_alc_pct(uint8_t raw)
{
    if (raw <= 4U) return 0U;
    double norm = log(1.0 + (double)(raw - 4U) / 10.0) / log(1.0 + 251.0 / 10.0);
    int v = (int)(norm * 100.0 + 0.5);
    if (v < 0) v = 0;
    if (v > 100) v = 100;
    return (uint8_t)v;
}

static void format_smeter(uint8_t raw, char *out, size_t out_sz)
{
    static const uint8_t s_raw[] = { 0, 10, 23, 40, 50, 65, 80, 95, 114, 130 };
    static const lut_pt_t p_lut[] = {
        { 130, 0 }, { 150, 10 }, { 170, 20 }, { 190, 30 },
        { 215, 40 }, { 235, 50 }, { 255, 60 }
    };
    if (raw < 10U) { snprintf(out, out_sz, "S0"); return; }
    if (raw <= 130U) {
        uint8_t best = 1U, best_diff = 255U;
        for (size_t i = 1; i < sizeof(s_raw) / sizeof(s_raw[0]); i++) {
            uint8_t d = (raw >= s_raw[i]) ? (uint8_t)(raw - s_raw[i]) : (uint8_t)(s_raw[i] - raw);
            if (d <= best_diff) { best_diff = d; best = (uint8_t)i; }
        }
        snprintf(out, out_sz, "S%u", (unsigned)best);
        return;
    }
    uint16_t db = lut_interp(raw, p_lut, sizeof(p_lut) / sizeof(p_lut[0]));
    if (db == 0U) snprintf(out, out_sz, "S9");
    else snprintf(out, out_sz, "S9+%u", (unsigned)db);
}

/* --- Bridge state structures --- */
typedef struct {
    int      fd;
    uint8_t  rx[HTTP_RX_MAX];
    size_t   rx_len;
    uint32_t open_ms;
} http_cli_t;

typedef struct {
    char     cmd[16];
    uint16_t sec;
    uint32_t last_ms;
} poll_item_t;

typedef struct {
    uint32_t vfo_hz;
    bool     online, is_tx, is_busy, macro_busy, vox_on;
    bool     dvs_active, dvs_in_tx, swr_tripped, is_mem_mode, rev_active, clar_rx_on;
    uint8_t  po_raw, swr_raw, alc_raw, po_peak_raw, alc_peak_raw, rm0_raw, rm0_peak_raw;
    uint8_t  rpt_shift, dvs_ch;
    int8_t   dvs_bank, dvs_btn;
    uint16_t dvs_rem_sec, swr_trip_x10, mem_ch;
    int16_t  clar_offset_hz;
    char     mode_str[12], op_mode_str[12], mem_name[16];
    uint8_t  trx_state; /* 0=OFF, 1=SQ, 2=RX, 3=TX */
    uint32_t state_since_ms;
    uint32_t elapsed_sec;
    bool     tx_hold;
    uint32_t tx_hold_until_ms;
    uint32_t tx_owner_sid;
    uint32_t tx_ctrl_owner_sid;
} rig_mir_t;

typedef struct {
    uint8_t  state;
    bool     ws_conn, disc_flash, fast_link;
    uint8_t  pwr_lvl, fan_pct, fault_type, block_reason;
    int16_t  temp_c_x10;
    uint16_t volts_x10, amps_x10;
    uint16_t in_fwd_x10, out_fwd_x10, out_rev_x10, out_fwd_peak_x10, swr_x100;
    uint16_t fault_val_x10;
} amp_mir_t;

typedef struct {
    int        id; /* 1..MAX_WS_SESSIONS */

    /* Browser WebSocket session */
    int        ws_fd;
    uint8_t    ws_rx[WS_RX_MAX];
    size_t     ws_rx_len;
    uint8_t   *ws_tx;
    size_t     ws_tx_cap;
    size_t     ws_tx_len;
    uint32_t   ws_last_rx_ms;
    uint32_t   ws_last_ping_ms;
    bool       ws_tx_keyed;
    bool       ws_mic_keyed;

    /* Audio & S-meter session preferences */
    bool       want_audio;
    uint8_t    want_aud_mode;
    bool       audio_busy;
    bool       smeter_user_req;
    bool       smeter_sent_on;
    bool       is_tv;
    bool       rl_sdr_present;
    bool       scope_active;

    /* :9911 Remote-Link client */
    int                rl_tcp_fd;
    bool               rl_connecting;
    bool               rl_connected;
    int                rl_udp_fd;
    struct sockaddr_in rl_udp_dst;
    uint32_t           rl_sid;
    uint8_t            rl_profile;
    uint8_t            rl_codec;
    uint16_t           rl_tcp_seq;
    uint16_t           rl_udp_seq;
    uint32_t           rl_last_rx_ms;
    uint32_t           rl_last_hb_ms;
    uint32_t           rl_next_reconn_ms;
    uint16_t           rl_rtt_ms;
    uint8_t            rl_tcp_rx[RL_TCP_HDR_SZ + RL_MAX_TCP_PAYLOAD];
    size_t             rl_tcp_rx_len;

    /* Fast-UDP freshness guards & stale-RF watchdog (Gotcha #1 & #2) */
    uint32_t   rig_fast_udp_ms;
    uint32_t   amp_fast_udp_ms;
    uint32_t   amp_last_rf_ms;
    bool       amp_tcp_zero_pending;
    bool       mtr_dirty;
    uint32_t   last_mtr_push_ms;
    uint32_t   last_st_push_ms;
    bool       st_dirty;

    /* Active-bank & TX-deck button polls */
    poll_item_t rx_polls[MAX_POLL_CMDS];
    int         rx_poll_cnt;
    uint8_t     rx_poll_cur;
    poll_item_t tx_polls[MAX_POLL_CMDS];
    int         tx_poll_cnt;
    uint8_t     tx_poll_cur;
    uint32_t    last_btn_poll_ms;

    rig_mir_t   rig;
    amp_mir_t   amp;
} wb_sess_t;

static struct {
    /* CLI options */
    char     listen_ip[64];
    uint16_t listen_port;
    char     srv_host[64];
    uint16_t srv_port;
    char     cfg_http_host[64];
    uint16_t cfg_http_port;
    char     cfg_file_path[256];
    char     mox_off_cmd[64];
    char     ws_token[33];

    /* Listening + HTTP pool + multi-session browser slots */
    int        listen_fd;
    http_cli_t http[MAX_HTTP_CLIENTS];
    wb_sess_t  sess[MAX_WS_SESSIONS];
} s_wb;

static int wb_active_sessions(void)
{
    int cnt = 0;
    for (int i = 0; i < MAX_WS_SESSIONS; i++) {
        if (s_wb.sess[i].ws_fd >= 0) cnt++;
    }
    return cnt;
}

/* --- Minimal JSON helpers for flat incoming browser messages --- */
static bool json_get_str(const char *json, const char *key, char *out, size_t out_sz)
{
    char pat[48];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p += strlen(pat);
    while (*p == ' ' || *p == '\t' || *p == ':') p++;
    if (*p != '"') return false;
    p++;
    size_t o = 0;
    while (*p && *p != '"' && o + 1U < out_sz) {
        if (*p == '\\' && p[1]) {
            p++;
        }
        out[o++] = *p++;
    }
    out[o] = '\0';
    return true;
}

static bool json_get_u32(const char *json, const char *key, uint32_t *out)
{
    char pat[48];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p += strlen(pat);
    while (*p == ' ' || *p == '\t' || *p == ':') p++;
    if (!isdigit((unsigned char)*p) && *p != '-') return false;
    *out = (uint32_t)strtoul(p, NULL, 10);
    return true;
}

static bool json_get_i32(const char *json, const char *key, int32_t *out)
{
    char pat[48];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p += strlen(pat);
    while (*p == ' ' || *p == '\t' || *p == ':') p++;
    if (!isdigit((unsigned char)*p) && *p != '-' && *p != '+') return false;
    *out = (int32_t)strtol(p, NULL, 10);
    return true;
}

static void json_escape(const char *src, char *dst, size_t dst_sz)
{
    size_t o = 0;
    for (size_t i = 0; src && src[i] && o + 2U < dst_sz; i++) {
        unsigned char c = (unsigned char)src[i];
        if (c == '"' || c == '\\') {
            dst[o++] = '\\';
            dst[o++] = (char)c;
        } else if (c >= 0x20U && c < 0x7FU) {
            dst[o++] = (char)c;
        }
    }
    dst[o] = '\0';
}

/* --- WebSocket TX queue & framing --- */
static void ws_drop_session(wb_sess_t *s, uint32_t now_ms, bool disarm);

static bool ws_tx_reserve(wb_sess_t *s, size_t add)
{
    size_t need = s->ws_tx_len + add;
    if (need <= s->ws_tx_cap && s->ws_tx) return true;
    if (need > WS_TX_MAX_CAP) return false;
    size_t ncap = s->ws_tx_cap ? s->ws_tx_cap : WS_TX_INIT_CAP;
    while (ncap < need) ncap *= 2U;
    if (ncap > WS_TX_MAX_CAP) ncap = WS_TX_MAX_CAP;
    uint8_t *nb = (uint8_t *)realloc(s->ws_tx, ncap);
    if (!nb) return false;
    s->ws_tx = nb;
    s->ws_tx_cap = ncap;
    return true;
}

static void ws_tx_flush(wb_sess_t *s, uint32_t now_ms)
{
    if (s->ws_fd < 0 || s->ws_tx_len == 0U) return;
    ssize_t n = send(s->ws_fd, s->ws_tx, s->ws_tx_len, MSG_NOSIGNAL);
    if (n > 0) {
        size_t sent = (size_t)n;
        if (sent < s->ws_tx_len) {
            memmove(s->ws_tx, s->ws_tx + sent, s->ws_tx_len - sent);
        }
        s->ws_tx_len -= sent;
    } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        ws_drop_session(s, now_ms, true);
    }
}

static bool ws_queue_frame(wb_sess_t *s, uint8_t opcode, const uint8_t *pl, size_t plen, uint32_t now_ms)
{
    if (s->ws_fd < 0) return false;
    uint8_t hdr[10];
    size_t hlen = 0;
    hdr[0] = (uint8_t)(0x80U | (opcode & 0x0FU));
    if (plen < 126U) {
        hdr[1] = (uint8_t)plen;
        hlen = 2U;
    } else if (plen <= 65535U) {
        hdr[1] = 126U;
        hdr[2] = (uint8_t)((plen >> 8) & 0xFFU);
        hdr[3] = (uint8_t)(plen & 0xFFU);
        hlen = 4U;
    } else {
        hdr[1] = 127U;
        hdr[2] = 0; hdr[3] = 0; hdr[4] = 0; hdr[5] = 0;
        hdr[6] = (uint8_t)((plen >> 24) & 0xFFU);
        hdr[7] = (uint8_t)((plen >> 16) & 0xFFU);
        hdr[8] = (uint8_t)((plen >> 8) & 0xFFU);
        hdr[9] = (uint8_t)(plen & 0xFFU);
        hlen = 10U;
    }
    if (!ws_tx_reserve(s, hlen + plen)) {
        if (opcode == 0x02U) {
            return false;
        }
        ws_drop_session(s, now_ms, true);
        return false;
    }
    memcpy(s->ws_tx + s->ws_tx_len, hdr, hlen);
    s->ws_tx_len += hlen;
    if (plen > 0U && pl) {
        memcpy(s->ws_tx + s->ws_tx_len, pl, plen);
        s->ws_tx_len += plen;
    }
    if (s->ws_tx_len >= WS_TX_FLUSH_HWM) {
        ws_tx_flush(s, now_ms);
    }
    return true;
}

static void ws_send_text(wb_sess_t *s, const char *txt, size_t len, uint32_t now_ms)
{
    (void)ws_queue_frame(s, 0x01U, (const uint8_t *)txt, len, now_ms);
}

static void ws_send_close_immediate(int fd, uint16_t code, const char *reason)
{
    if (fd < 0) return;
    uint8_t frame[128];
    size_t rlen = reason ? strlen(reason) : 0U;
    if (rlen > 118U) rlen = 118U;
    size_t plen = 2U + rlen;
    frame[0] = 0x88U;
    frame[1] = (uint8_t)plen;
    frame[2] = (uint8_t)((code >> 8) & 0xFFU);
    frame[3] = (uint8_t)(code & 0xFFU);
    if (rlen > 0U) memcpy(frame + 4, reason, rlen);
    (void)send(fd, frame, 2U + plen, MSG_NOSIGNAL);
}

/* --- :9911 Remote-Link Client --- */
static void rl_close_sockets(wb_sess_t *s, bool polite_disc);

static bool rl_send_tcp(wb_sess_t *s, uint8_t type, const uint8_t *pl, uint16_t plen)
{
    if (s->rl_tcp_fd < 0 || plen > RL_MAX_TCP_PAYLOAD) return false;
    uint8_t buf[RL_TCP_HDR_SZ + RL_MAX_TCP_PAYLOAD];
    buf[0] = RL_MAGIC0;
    buf[1] = RL_MAGIC1;
    buf[2] = RL_PROTO_VER;
    buf[3] = type;
    wire_wr_u16(buf + 4, ++s->rl_tcp_seq);
    wire_wr_u16(buf + 6, plen);
    if (plen > 0U && pl) memcpy(buf + RL_TCP_HDR_SZ, pl, plen);

    size_t total = RL_TCP_HDR_SZ + (size_t)plen;
    size_t sent = 0;
    int retries = 0;
    while (sent < total) {
        ssize_t n = send(s->rl_tcp_fd, buf + sent, total - sent, MSG_NOSIGNAL);
        if (n > 0) {
            sent += (size_t)n;
            retries = 0;
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && ++retries <= 10) {
            struct pollfd p = { s->rl_tcp_fd, POLLOUT, 0 };
            (void)poll(&p, 1, 2);
            continue;
        }
        return false;
    }
    return true;
}

static void rl_send_udp(wb_sess_t *s, uint8_t type, const uint8_t *pl, uint16_t plen)
{
    if (s->rl_udp_fd < 0 || !s->rl_connected || plen > RL_MAX_UDP_PAYLOAD) return;
    uint8_t buf[RL_UDP_HDR_SZ + RL_MAX_UDP_PAYLOAD];
    buf[0] = RL_MAGIC0;
    buf[1] = RL_MAGIC1;
    buf[2] = RL_PROTO_VER;
    buf[3] = type;
    wire_wr_u32(buf + 4, s->rl_sid);
    wire_wr_u16(buf + 8, ++s->rl_udp_seq);
    wire_wr_u16(buf + 10, plen);
    if (plen > 0U && pl) memcpy(buf + RL_UDP_HDR_SZ, pl, plen);
    (void)sendto(s->rl_udp_fd, buf, RL_UDP_HDR_SZ + (size_t)plen, 0,
                 (const struct sockaddr *)&s->rl_udp_dst, sizeof(s->rl_udp_dst));
}

static void rl_send_ctrl(wb_sess_t *s, uint8_t ctype, uint32_t a0, uint32_t a1)
{
    if (!s->rl_connected) return;
    uint8_t pl[9];
    pl[0] = ctype;
    wire_wr_u32(pl + 1, a0);
    wire_wr_u32(pl + 5, a1);
    (void)rl_send_tcp(s, RL_TCP_CTRL, pl, sizeof(pl));
}

static void rl_send_cat(wb_sess_t *s, const char *cmd)
{
    if (!s->rl_connected || !cmd || !cmd[0]) return;
    size_t len = strlen(cmd);
    if (len > 120U) len = 120U;
    (void)rl_send_tcp(s, RL_TCP_CAT_CMD, (const uint8_t *)cmd, (uint16_t)len);
}

static bool cat_cmd_keys_mic_tx(const char *cmd)
{
    if (!cmd) return false;
    return (strstr(cmd, "TX1") != NULL || strstr(cmd, "TX2") != NULL || strstr(cmd, "MX1") != NULL);
}

static bool cat_cmd_keys_tx(const char *cmd)
{
    if (!cmd) return false;
    if (cat_cmd_keys_mic_tx(cmd)) return true;
    const char *p = strstr(cmd, "PB0");
    return (p && p[3] >= '1' && p[3] <= '5');
}

static void sync_smeter_mode(wb_sess_t *s)
{
    bool want_on = s->rl_connected && s->rig.online &&
                   s->smeter_user_req && !s->rig.is_tx && !s->rig.tx_hold;
    if (want_on != s->smeter_sent_on) {
        s->smeter_sent_on = want_on;
        rl_send_ctrl(s, RL_CTRL_ANALOG_METER, want_on ? 1U : 0U, 0U);
    }
}

static void rl_close_sockets(wb_sess_t *s, bool polite_disc)
{
    if (polite_disc && s->rl_connected && s->rl_tcp_fd >= 0) {
        if (s->smeter_sent_on) {
            s->smeter_sent_on = false;
            rl_send_ctrl(s, RL_CTRL_ANALOG_METER, 0U, 0U);
        }
        (void)rl_send_tcp(s, RL_TCP_DISCONNECT, NULL, 0U);
    }
    if (s->rl_tcp_fd >= 0) { close(s->rl_tcp_fd); s->rl_tcp_fd = -1; }
    if (s->rl_udp_fd >= 0) { close(s->rl_udp_fd); s->rl_udp_fd = -1; }
    s->rl_connecting = false;
    s->rl_connected = false;
    s->rl_tcp_rx_len = 0U;
    s->rl_sid = 0U;
    s->rl_codec = RL_CODEC_NONE;
    s->rl_rtt_ms = 0U;
    s->smeter_sent_on = false;
    s->rl_sdr_present = false;
    s->scope_active = false;
    s->rig_fast_udp_ms = 0U;
    s->amp_fast_udp_ms = 0U;
    s->amp_tcp_zero_pending = false;
    memset(&s->rig, 0, sizeof(s->rig));
    snprintf(s->rig.mode_str, sizeof(s->rig.mode_str), "---");
    snprintf(s->rig.op_mode_str, sizeof(s->rig.op_mode_str), "VFO");
    memset(&s->amp, 0, sizeof(s->amp));
    s->amp.swr_x100 = 100U;
    s->st_dirty = true;
}

static const char *wb_aud_mode_str(uint8_t mode)
{
    if (mode == WB_AUD_OPUS)  return "opus";
    if (mode == WB_AUD_PCM16) return "pcm16";
    return "adpcm";
}

static void rl_send_hello(wb_sess_t *s, uint32_t now_ms)
{
    uint8_t hello[8];
    if (s->is_tv) {
        hello[0] = 0U;
        hello[1] = 0U;
    } else if (!s->want_audio) {
        hello[0] = 1U;
        hello[1] = 0U;
    } else if (s->want_aud_mode == WB_AUD_OPUS) {
        hello[0] = 1U;
        hello[1] = (uint8_t)(RL_CAP_OPUS | RL_CAP_ADPCM);
    } else if (s->want_aud_mode == WB_AUD_PCM16) {
        hello[0] = 0U;
        hello[1] = (uint8_t)(RL_CAP_PCM16 | RL_CAP_ADPCM);
    } else {
        hello[0] = 1U;
        hello[1] = (uint8_t)RL_CAP_ADPCM;
    }
    wire_wr_u16(hello + 2, 5U);
    wire_wr_u32(hello + 4, 0U);
    if (rl_send_tcp(s, RL_TCP_HELLO, hello, sizeof(hello))) {
        s->rl_last_rx_ms = now_ms;
    } else {
        rl_close_sockets(s, false);
        s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
    }
}

static bool resolve_ipv4(const char *host, struct in_addr *out)
{
    if (inet_pton(AF_INET, host, out) == 1) return true;
    struct addrinfo hints, *res = NULL;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(host, NULL, &hints, &res) != 0 || !res) return false;
    *out = ((struct sockaddr_in *)res->ai_addr)->sin_addr;
    freeaddrinfo(res);
    return true;
}

static void rl_start_connect(wb_sess_t *s, uint32_t now_ms)
{
    if (s->rl_tcp_fd >= 0 || s->ws_fd < 0) return;

    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port = htons(s_wb.srv_port);
    if (!resolve_ipv4(s_wb.srv_host, &dst.sin_addr)) {
        s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
        return;
    }
    s->rl_udp_dst = dst;

    int ufd = socket(AF_INET, SOCK_DGRAM, 0);
    if (ufd < 0) {
        s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
        return;
    }
    set_nonblock(ufd);

    int tfd = socket(AF_INET, SOCK_STREAM, 0);
    if (tfd < 0) {
        close(ufd);
        s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
        return;
    }
    set_nonblock(tfd);

    int rc = connect(tfd, (struct sockaddr *)&dst, sizeof(dst));
    if (rc < 0 && errno != EINPROGRESS) {
        close(tfd);
        close(ufd);
        s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
        return;
    }

    s->rl_tcp_fd = tfd;
    s->rl_udp_fd = ufd;
    s->rl_connecting = (rc != 0);
    s->rl_connected = false;
    s->rl_tcp_rx_len = 0U;
    s->rl_last_rx_ms = now_ms;
    s->rl_last_hb_ms = 0U;

    if (!s->rl_connecting) {
        set_tcp_opts(tfd);
        rl_send_hello(s, now_ms);
    }
}

static void rl_reconnect_now(wb_sess_t *s, uint32_t now_ms)
{
    rl_close_sockets(s, true);
    s->rl_next_reconn_ms = now_ms;
    rl_start_connect(s, now_ms);
}

static void rig_update_trx_sm(wb_sess_t *s, uint32_t now_ms)
{
    uint8_t next = 0U;
    if (s->rig.online) {
        if (s->rig.is_tx) next = 3U;
        else if (s->rig.is_busy) next = 2U;
        else next = 1U;
    }
    if (next != s->rig.trx_state) {
        if (next == 3U) {
            s->rig.tx_hold = false;
            s->rig.po_raw = 0; s->rig.swr_raw = 0; s->rig.alc_raw = 0;
            s->rig.po_peak_raw = 0; s->rig.alc_peak_raw = 0;
            for (int i = 0; i < s->tx_poll_cnt; i++) s->tx_polls[i].last_ms = 0U;
        } else if (s->rig.trx_state == 3U) {
            s->rig.tx_hold = true;
            s->rig.tx_hold_until_ms = now_ms + TX_HOLD_MS;
            s->ws_tx_keyed = false;
            s->ws_mic_keyed = false;
        }
        s->rig.trx_state = next;
        s->rig.state_since_ms = now_ms;
        s->rig.elapsed_sec = 0U;
        s->st_dirty = true;
    } else if (next != 0U) {
        uint32_t el = (now_ms - s->rig.state_since_ms) / 1000U;
        if (el != s->rig.elapsed_sec) {
            s->rig.elapsed_sec = el;
            s->st_dirty = true;
        }
    }
    sync_smeter_mode(s);
}

static void rl_handle_tcp_frame(wb_sess_t *s, uint8_t type, const uint8_t *pl, uint16_t plen, uint32_t now_ms)
{
    s->rl_last_rx_ms = now_ms;

    if (type == RL_TCP_WELCOME && plen >= 10U) {
        if (pl[0] == 0U) {
            rl_close_sockets(s, false);
            s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
            return;
        }
        s->rl_profile     = pl[1];
        s->rl_codec       = pl[2];
        s->rl_sdr_present = (pl[3] != 0U);
        s->rl_sid         = wire_rd_u32(pl + 6);
        s->rl_connected = true;
        s->rl_last_hb_ms = 0U;
        if (s->want_audio && s->rl_codec == RL_CODEC_NONE) {
            s->audio_busy = true;
            s->want_audio = false;
        } else {
            s->audio_busy = false;
        }
        uint8_t ping[8];
        wire_wr_u32(ping, now_ms);
        wire_wr_u16(ping + 4, 0U);
        wire_wr_u16(ping + 6, 0U);
        rl_send_udp(s, RL_UDP_HB_PING, ping, sizeof(ping));
        s->rl_last_hb_ms = now_ms;
        for (int i = 0; i < s->rx_poll_cnt; i++) s->rx_polls[i].last_ms = 0U;
        s->st_dirty = true;
    } else if (type == RL_TCP_RIG_STATE && plen >= RL_RIG_WIRE_SZ) {
        uint16_t flags = wire_rd_u16(pl + 4);
        bool prev_on = s->rig.online;
        bool new_on = (flags & (1U << 0)) != 0U;
        bool new_tx = (flags & (1U << 1)) != 0U;
        bool fast_fresh = new_on && (new_tx == s->rig.is_tx) &&
                          (s->rig_fast_udp_ms != 0U) &&
                          ((now_ms - s->rig_fast_udp_ms) < 250U);
        if (!new_on) s->rig_fast_udp_ms = 0U;
        if (!prev_on && new_on) {
            for (int i = 0; i < s->rx_poll_cnt; i++) s->rx_polls[i].last_ms = 0U;
        }

        s->rig.vfo_hz      = wire_rd_u32(pl + 0);
        s->rig.online      = new_on;
        s->rig.is_tx       = new_tx;
        s->rig.is_busy     = (flags & (1U << 2)) != 0U;
        s->rig.macro_busy  = (flags & (1U << 3)) != 0U;
        s->rig.dvs_active  = (flags & (1U << 4)) != 0U;
        s->rig.dvs_in_tx   = (flags & (1U << 5)) != 0U;
        s->rig.swr_tripped = (flags & (1U << 6)) != 0U;
        s->rig.is_mem_mode = (flags & (1U << 8)) != 0U;
        s->rig.rev_active  = (flags & (1U << 9)) != 0U;
        s->rig.clar_rx_on  = (flags & (1U << 14)) != 0U;

        if (!fast_fresh) {
            s->rig.po_raw       = pl[6];
            s->rig.swr_raw      = pl[7];
            s->rig.alc_raw      = pl[8];
            s->rig.po_peak_raw  = pl[9];
            s->rig.alc_peak_raw = pl[10];
            s->rig.rm0_raw      = pl[11];
            s->rig.rm0_peak_raw = pl[12];
            s->mtr_dirty = true;
        }
        s->rig.rpt_shift      = pl[14];
        s->rig.dvs_ch         = pl[15];
        s->rig.dvs_bank       = (int8_t)pl[16];
        s->rig.dvs_btn        = (int8_t)pl[17];
        s->rig.dvs_rem_sec    = wire_rd_u16(pl + 18);
        s->rig.swr_trip_x10   = wire_rd_u16(pl + 20);
        s->rig.mem_ch         = wire_rd_u16(pl + 22);
        s->rig.clar_offset_hz = wire_rd_i16(pl + 34);
        memcpy(s->rig.mode_str, pl + 36, 11);    s->rig.mode_str[11] = '\0';
        memcpy(s->rig.op_mode_str, pl + 48, 11); s->rig.op_mode_str[11] = '\0';
        memcpy(s->rig.mem_name, pl + 60, 15);    s->rig.mem_name[15] = '\0';
        s->rig.vox_on = (pl[78] & 1U) != 0U;
        s->rig.tx_owner_sid = new_on ? wire_rd_u32(pl + 80) : 0U;
        uint32_t ctrl_sid = new_on ? wire_rd_u32(pl + 84) : 0U;
        s->rig.tx_ctrl_owner_sid = ctrl_sid ? ctrl_sid : s->rig.tx_owner_sid;

        rig_update_trx_sm(s, now_ms);
        s->st_dirty = true;
    } else if (type == RL_TCP_AMP_STATE && plen >= RL_AMP_WIRE_SZ) {
        uint8_t  new_st   = pl[0];
        bool     new_fast = (pl[1] & 8U) != 0U;
        uint32_t fresh_ms = (new_fast || s->amp.fast_link) ? 250U : 350U;
        bool     rf_fresh = (new_st == RL_AMP_OPERATE) && (s->amp.state == RL_AMP_OPERATE) &&
                            (s->amp_fast_udp_ms != 0U) &&
                            ((now_ms - s->amp_fast_udp_ms) < fresh_ms);

        uint16_t inc_in  = wire_rd_u16(pl + 10);
        uint16_t inc_fwd = wire_rd_u16(pl + 12);
        uint16_t inc_rev = wire_rd_u16(pl + 14);
        uint16_t inc_pk  = wire_rd_u16(pl + 16);
        uint16_t inc_swr = wire_rd_u16(pl + 18);

        s->amp.state         = new_st;
        s->amp.ws_conn       = (pl[1] & 1U) != 0U;
        s->amp.disc_flash    = (pl[1] & 2U) != 0U;
        s->amp.fast_link     = new_fast;
        s->amp.pwr_lvl       = pl[2];
        s->amp.fan_pct       = pl[3];
        s->amp.temp_c_x10    = wire_rd_i16(pl + 4);
        s->amp.volts_x10     = wire_rd_u16(pl + 6);
        s->amp.amps_x10      = wire_rd_u16(pl + 8);
        s->amp.fault_type    = pl[20];
        s->amp.block_reason  = pl[21];
        s->amp.fault_val_x10 = wire_rd_u16(pl + 22);

        if (rf_fresh) {
            bool inc_zero = (inc_in == 0U && inc_fwd == 0U && inc_rev == 0U);
            bool has_live = (s->amp.in_fwd_x10 != 0U || s->amp.out_fwd_x10 != 0U || s->amp.out_rev_x10 != 0U);
            s->amp_tcp_zero_pending = (inc_zero && has_live);
        } else {
            if (new_st != RL_AMP_OPERATE) s->amp_fast_udp_ms = 0U;
            s->amp_tcp_zero_pending = false;
            s->amp.in_fwd_x10       = inc_in;
            s->amp.out_fwd_x10      = inc_fwd;
            s->amp.out_rev_x10      = inc_rev;
            s->amp.out_fwd_peak_x10 = inc_pk;
            s->amp.swr_x100         = inc_swr ? inc_swr : 100U;
            if (inc_in || inc_fwd || inc_rev) s->amp_last_rf_ms = now_ms;
            s->mtr_dirty = true;
        }
        s->st_dirty = true;
    } else if (type == RL_TCP_CAT_RX && plen >= 2U && plen < 120U) {
        char raw[128], esc[256], msg[300];
        memcpy(raw, pl, plen);
        raw[plen] = '\0';
        size_t flen = plen;
        while (flen > 0U && (raw[flen - 1U] == ';' || raw[flen - 1U] == '\r' || raw[flen - 1U] == '\n')) {
            raw[--flen] = '\0';
        }
        if (flen >= 2U && s->ws_fd >= 0) {
            json_escape(raw, esc, sizeof(esc));
            int n = snprintf(msg, sizeof(msg), "{\"t\":\"rx\",\"f\":\"%s\"}", esc);
            if (n > 0) ws_send_text(s, msg, (size_t)n, now_ms);
        }
    } else if (type == RL_TCP_DISCONNECT) {
        rl_close_sockets(s, false);
        s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
    }
}

static void rl_poll_tcp(wb_sess_t *s, short revents, uint32_t now_ms)
{
    if (s->rl_tcp_fd < 0) return;
    if (s->rl_connecting) {
        if (!(revents & (POLLOUT | POLLERR | POLLHUP))) return;
        int err = 0;
        socklen_t elen = sizeof(err);
        if ((revents & (POLLERR | POLLHUP)) ||
            getsockopt(s->rl_tcp_fd, SOL_SOCKET, SO_ERROR, &err, &elen) != 0 ||
            err != 0) {
            rl_close_sockets(s, false);
            s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
            return;
        }
        s->rl_connecting = false;
        set_tcp_opts(s->rl_tcp_fd);
        rl_send_hello(s, now_ms);
        return;
    }

    for (int iter = 0; iter < 8 && s->rl_tcp_fd >= 0; iter++) {
        size_t sp = sizeof(s->rl_tcp_rx) - s->rl_tcp_rx_len;
        if (sp == 0U) { s->rl_tcp_rx_len = 0U; sp = sizeof(s->rl_tcp_rx); }
        ssize_t n = recv(s->rl_tcp_fd, s->rl_tcp_rx + s->rl_tcp_rx_len, sp, 0);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
            rl_close_sockets(s, false);
            s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
            return;
        }
        if (n == 0) {
            rl_close_sockets(s, false);
            s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
            return;
        }
        s->rl_tcp_rx_len += (size_t)n;
        while (s->rl_tcp_fd >= 0 && s->rl_tcp_rx_len >= RL_TCP_HDR_SZ) {
            if (s->rl_tcp_rx[0] != RL_MAGIC0 || s->rl_tcp_rx[1] != RL_MAGIC1 ||
                s->rl_tcp_rx[2] != RL_PROTO_VER) {
                rl_close_sockets(s, false);
                s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
                return;
            }
            uint8_t  type = s->rl_tcp_rx[3];
            uint16_t plen = wire_rd_u16(s->rl_tcp_rx + 6);
            if (plen > RL_MAX_TCP_PAYLOAD) {
                rl_close_sockets(s, false);
                s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
                return;
            }
            size_t tot = RL_TCP_HDR_SZ + (size_t)plen;
            if (s->rl_tcp_rx_len < tot) break;
            rl_handle_tcp_frame(s, type, s->rl_tcp_rx + RL_TCP_HDR_SZ, plen, now_ms);
            if (s->rl_tcp_fd < 0) break;
            size_t rem = s->rl_tcp_rx_len - tot;
            if (rem > 0U) memmove(s->rl_tcp_rx, s->rl_tcp_rx + tot, rem);
            s->rl_tcp_rx_len = rem;
        }
    }
}

static void rl_poll_udp(wb_sess_t *s, uint32_t now_ms)
{
    if (s->rl_udp_fd < 0 || !s->rl_connected) return;
    uint8_t buf[RL_UDP_HDR_SZ + RL_MAX_UDP_PAYLOAD];
    for (int iter = 0; iter < 32 && s->rl_udp_fd >= 0; iter++) {
        ssize_t n = recvfrom(s->rl_udp_fd, buf, sizeof(buf), 0, NULL, NULL);
        if (n < 0) break;
        if (n < (ssize_t)RL_UDP_HDR_SZ) continue;
        if (buf[0] != RL_MAGIC0 || buf[1] != RL_MAGIC1 || buf[2] != RL_PROTO_VER) continue;
        uint8_t  type = buf[3];
        uint32_t sid  = wire_rd_u32(buf + 4);
        uint16_t plen = wire_rd_u16(buf + 10);
        if (sid != s->rl_sid || plen > RL_MAX_UDP_PAYLOAD ||
            (size_t)n < RL_UDP_HDR_SZ + (size_t)plen) continue;

        s->rl_last_rx_ms = now_ms;
        const uint8_t *pl = buf + RL_UDP_HDR_SZ;

        if (type == RL_UDP_HB_PONG && plen >= 10U) {
            uint32_t sent = wire_rd_u32(pl);
            uint32_t rtt = now_ms - sent;
            if (rtt < 5000U) {
                s->rl_rtt_ms = (uint16_t)rtt;
            }
        } else if (type == RL_UDP_FAST_METER && plen >= 8U) {
            s->rig_fast_udp_ms  = (now_ms == 0U) ? 1U : now_ms;
            s->rig.rm0_raw      = pl[0];
            s->rig.rm0_peak_raw = pl[1];
            s->rig.po_raw       = pl[2];
            s->rig.swr_raw      = pl[3];
            s->rig.alc_raw      = pl[4];
            s->rig.po_peak_raw  = pl[5];
            s->rig.alc_peak_raw = pl[6];
            uint8_t fl = pl[7];
            s->rig.is_tx   = (fl & 1U) != 0U;
            s->rig.is_busy = (fl & 2U) != 0U;
            s->rig.online  = (fl & 4U) != 0U;
            rig_update_trx_sm(s, now_ms);
            s->mtr_dirty = true;
        } else if (type == RL_UDP_AMP_RF && plen >= 10U) {
            s->amp_fast_udp_ms      = (now_ms == 0U) ? 1U : now_ms;
            s->amp_last_rf_ms       = now_ms;
            s->amp_tcp_zero_pending = false;
            s->amp.in_fwd_x10       = wire_rd_u16(pl + 0);
            s->amp.out_fwd_x10      = wire_rd_u16(pl + 2);
            s->amp.out_rev_x10      = wire_rd_u16(pl + 4);
            s->amp.out_fwd_peak_x10 = wire_rd_u16(pl + 6);
            s->amp.swr_x100         = wire_rd_u16(pl + 8);
            s->mtr_dirty = true;
        } else if (type == RL_UDP_AUDIO_OPUS && plen >= 1U && s->want_audio && s->ws_fd >= 0) {
            uint8_t out[1 + RL_MAX_UDP_PAYLOAD];
            out[0] = 0x03U;
            memcpy(out + 1, pl, plen);
            (void)ws_queue_frame(s, 0x02U, out, 1U + (size_t)plen, now_ms);
        } else if (type == RL_UDP_AUDIO_ADPCM && plen >= 4U && s->want_audio && s->ws_fd >= 0) {
            uint8_t out[1 + RL_MAX_UDP_PAYLOAD];
            out[0] = 0x01U;
            memcpy(out + 1, pl, plen);
            (void)ws_queue_frame(s, 0x02U, out, 1U + (size_t)plen, now_ms);
        } else if (type == RL_UDP_AUDIO_PCM16 && plen >= 4U && s->want_audio && s->ws_fd >= 0) {
            uint8_t out[1 + RL_MAX_UDP_PAYLOAD];
            out[0] = 0x02U;
            memcpy(out + 1, pl, plen);
            (void)ws_queue_frame(s, 0x02U, out, 1U + (size_t)plen, now_ms);
        } else if (type == RL_UDP_SCOPE_ROW && plen >= 12U && s->scope_active && s->ws_fd >= 0) {
            if (s->ws_tx_len <= WS_TX_SCOPE_DROP_HWM) {
                uint8_t out[1 + RL_MAX_UDP_PAYLOAD];
                out[0] = 0x04U;
                memcpy(out + 1, pl, plen);
                (void)ws_queue_frame(s, 0x02U, out, 1U + (size_t)plen, now_ms);
            }
        }
    }
}

/* --- Config fetch from :8080/api/config with fallback to buttons.json --- */
static char *load_cfg_from_http(size_t *out_len)
{
    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port = htons(s_wb.cfg_http_port);
    if (!resolve_ipv4(s_wb.cfg_http_host, &dst.sin_addr)) return NULL;

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return NULL;
    set_nonblock(fd);

    int rc = connect(fd, (struct sockaddr *)&dst, sizeof(dst));
    if (rc < 0 && errno != EINPROGRESS) { close(fd); return NULL; }
    if (rc != 0) {
        struct pollfd p = { fd, POLLOUT, 0 };
        if (poll(&p, 1, 100) <= 0) { close(fd); return NULL; }
        int err = 0; socklen_t elen = sizeof(err);
        if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &elen) != 0 || err != 0) {
            close(fd); return NULL;
        }
    }

    char req[256];
    int rlen = snprintf(req, sizeof(req),
                        "GET /api/config HTTP/1.1\r\nHost: %s:%u\r\nConnection: close\r\n\r\n",
                        s_wb.cfg_http_host, (unsigned)s_wb.cfg_http_port);
    if (send(fd, req, (size_t)rlen, MSG_NOSIGNAL) != rlen) { close(fd); return NULL; }

    size_t cap = 32768U, len = 0U;
    char *buf = (char *)malloc(cap);
    if (!buf) { close(fd); return NULL; }

    uint32_t start = now_ms_mono();
    while ((now_ms_mono() - start) < 150U) {
        struct pollfd p = { fd, POLLIN, 0 };
        int pr = poll(&p, 1, 50);
        if (pr <= 0) break;
        if (len + 4096U >= cap) {
            if (cap >= CFG_JSON_MAX + 4096U) break;
            size_t nc = cap * 2U;
            if (nc > CFG_JSON_MAX + 4096U) nc = CFG_JSON_MAX + 4096U;
            char *nb = (char *)realloc(buf, nc);
            if (!nb) { free(buf); close(fd); return NULL; }
            buf = nb; cap = nc;
        }
        ssize_t n = recv(fd, buf + len, cap - 1U - len, 0);
        if (n > 0) len += (size_t)n;
        else break;
    }
    close(fd);
    buf[len] = '\0';

    char *body = strstr(buf, "\r\n\r\n");
    if (!body || strncmp(buf, "HTTP/1.", 7) != 0 || !strstr(buf, " 200 ")) {
        free(buf);
        return NULL;
    }
    body += 4;
    size_t blen = len - (size_t)(body - buf);
    while (blen > 0U && (*body == ' ' || *body == '\r' || *body == '\n')) { body++; blen--; }
    if (blen < 2U || body[0] != '{') { free(buf); return NULL; }

    char *res = (char *)malloc(blen + 1U);
    if (!res) { free(buf); return NULL; }
    memcpy(res, body, blen);
    res[blen] = '\0';
    free(buf);
    if (out_len) *out_len = blen;
    return res;
}

static char *load_cfg_from_file(size_t *out_len)
{
    FILE *fp = fopen(s_wb.cfg_file_path, "rb");
    if (!fp) return NULL;
    if (fseek(fp, 0, SEEK_END) != 0) { fclose(fp); return NULL; }
    long sz = ftell(fp);
    if (sz <= 2 || sz > (long)CFG_JSON_MAX) { fclose(fp); return NULL; }
    rewind(fp);
    char *buf = (char *)malloc((size_t)sz + 1U);
    if (!buf) { fclose(fp); return NULL; }
    size_t rd = fread(buf, 1, (size_t)sz, fp);
    fclose(fp);
    buf[rd] = '\0';
    if (out_len) *out_len = rd;
    return buf;
}

static void send_cfg_to_ws(wb_sess_t *s, uint32_t now_ms)
{
    if (s->ws_fd < 0) return;
    size_t jlen = 0;
    char *cfg = load_cfg_from_http(&jlen);
    if (!cfg) cfg = load_cfg_from_file(&jlen);
    if (!cfg) {
        const char *empty = "{\"t\":\"cfg\",\"data\":{\"banks\":[],\"tx_buttons\":[]}}";
        ws_send_text(s, empty, strlen(empty), now_ms);
        return;
    }

    char mox_off[64];
    if (json_get_str(cfg, "cmd_mox_off", mox_off, sizeof(mox_off)) && mox_off[0]) {
        snprintf(s_wb.mox_off_cmd, sizeof(s_wb.mox_off_cmd), "%s", mox_off);
    }

    size_t wrap_sz = jlen + 32U;
    char *msg = (char *)malloc(wrap_sz);
    if (msg) {
        int n = snprintf(msg, wrap_sz, "{\"t\":\"cfg\",\"data\":%s}", cfg);
        if (n > 0) ws_send_text(s, msg, (size_t)n, now_ms);
        free(msg);
    }
    free(cfg);
}

/* --- Push JSON snapshots to browser --- */
static bool wb_other_owns_tx(const wb_sess_t *s)
{
    return (s->rig.tx_ctrl_owner_sid != 0U && s->rig.tx_ctrl_owner_sid != s->rl_sid);
}

static bool wb_browser_owns_tx(const wb_sess_t *s)
{
    if (wb_other_owns_tx(s)) return false;
    return s->ws_tx_keyed ||
           (s->rig.tx_ctrl_owner_sid != 0U && s->rig.tx_ctrl_owner_sid == s->rl_sid);
}

static void push_state_json(wb_sess_t *s, uint32_t now_ms)
{
    if (s->ws_fd < 0) return;
    char m_esc[32], op_esc[32], mn_esc[40];
    json_escape(s->rig.mode_str, m_esc, sizeof(m_esc));
    json_escape(s->rig.op_mode_str, op_esc, sizeof(op_esc));
    json_escape(s->rig.mem_name, mn_esc, sizeof(mn_esc));

    bool amp_stby_ok = s->amp.ws_conn && (s->amp.fault_type == 0U) &&
                       (s->amp.state == RL_AMP_STANDBY || s->amp.state == RL_AMP_QUIESCENT);
    uint8_t tx_own = wb_other_owns_tx(s) ? 2U
                   : ((s->rig.tx_ctrl_owner_sid != 0U && s->rig.tx_ctrl_owner_sid == s->rl_sid) ? 1U : 0U);

    char msg[768];
    int n = snprintf(msg, sizeof(msg),
        "{\"t\":\"st\",\"uv\":%u,\"rl\":%u,\"on\":%u,\"hz\":%lu,\"md\":\"%s\",\"op\":\"%s\","
        "\"mm\":%u,\"mc\":%u,\"mn\":\"%s\",\"sh\":%u,\"rv\":%u,\"cl\":%u,\"co\":%d,"
        "\"tx\":%u,\"bz\":%u,\"mb\":%u,\"vx\":%u,\"to\":%u,\"ts\":%u,\"te\":%lu,\"th\":%u,"
        "\"da\":%u,\"db\":%d,\"di\":%d,\"dc\":%u,\"dt\":%u,\"dr\":%u,"
        "\"sw\":%u,\"sv\":%u,\"au\":%u,\"ab\":%u,\"am\":\"%s\",\"rtt\":%u,\"sm\":%u,\"sdr\":%u,"
        "\"a\":{\"s\":%u,\"w\":%u,\"fl\":%u,\"df\":%u,\"p\":%u,\"t\":%d,\"f\":%u,"
        "\"v\":%u,\"i\":%u,\"ft\":%u,\"br\":%u,\"fv\":%u,\"sa\":%u}}",
        (unsigned)WEB_MOBILE_UI_VER,
        s->rl_connected ? 1U : 0U,
        s->rig.online ? 1U : 0U,
        (unsigned long)s->rig.vfo_hz, m_esc, op_esc,
        s->rig.is_mem_mode ? 1U : 0U, (unsigned)s->rig.mem_ch, mn_esc,
        (unsigned)s->rig.rpt_shift, s->rig.rev_active ? 1U : 0U,
        s->rig.clar_rx_on ? 1U : 0U, (int)s->rig.clar_offset_hz,
        s->rig.is_tx ? 1U : 0U, s->rig.is_busy ? 1U : 0U, s->rig.macro_busy ? 1U : 0U, s->rig.vox_on ? 1U : 0U, (unsigned)tx_own,
        (unsigned)s->rig.trx_state, (unsigned long)s->rig.elapsed_sec,
        s->rig.tx_hold ? 1U : 0U,
        s->rig.dvs_active ? 1U : 0U, (int)s->rig.dvs_bank, (int)s->rig.dvs_btn,
        (unsigned)s->rig.dvs_ch, s->rig.dvs_in_tx ? 1U : 0U, (unsigned)s->rig.dvs_rem_sec,
        s->rig.swr_tripped ? 1U : 0U, (unsigned)s->rig.swr_trip_x10,
        (unsigned)s->rl_codec, s->audio_busy ? 1U : 0U,
        wb_aud_mode_str(s->want_aud_mode), (unsigned)s->rl_rtt_ms,
        s->smeter_user_req ? 1U : 0U, s->rl_sdr_present ? 1U : 0U,
        (unsigned)s->amp.state, s->amp.ws_conn ? 1U : 0U, s->amp.fast_link ? 1U : 0U,
        s->amp.disc_flash ? 1U : 0U, (unsigned)s->amp.pwr_lvl,
        (int)s->amp.temp_c_x10, (unsigned)s->amp.fan_pct,
        (unsigned)s->amp.volts_x10, (unsigned)s->amp.amps_x10,
        (unsigned)s->amp.fault_type, (unsigned)s->amp.block_reason,
        (unsigned)s->amp.fault_val_x10, amp_stby_ok ? 1U : 0U);
    if (n > 0 && (size_t)n < sizeof(msg)) {
        ws_send_text(s, msg, (size_t)n, now_ms);
    }
    s->st_dirty = false;
    s->last_st_push_ms = now_ms;
}

static void push_meter_json(wb_sess_t *s, uint32_t now_ms)
{
    if (s->ws_fd < 0) return;
    char stxt[12];
    format_smeter(s->rig.rm0_raw, stxt, sizeof(stxt));
    uint16_t po_w = meter_po_watts(s->rig.po_raw);
    uint16_t pp_w = meter_po_watts(s->rig.po_peak_raw);
    uint16_t sr10 = meter_swr_x10(s->rig.swr_raw);
    uint8_t  apct = meter_alc_pct(s->rig.alc_raw);
    uint8_t  aovr = (s->rig.alc_raw > 70U) ? 1U : 0U;

    char msg[256];
    int n = snprintf(msg, sizeof(msg),
        "{\"t\":\"mtr\",\"r0\":%u,\"r0p\":%u,\"stx\":\"%s\","
        "\"pw\":%u,\"ppw\":%u,\"sr\":%u,\"al\":%u,\"ao\":%u,"
        "\"ai\":%u,\"af\":%u,\"ar\":%u,\"ap\":%u,\"as\":%u}",
        (unsigned)s->rig.rm0_raw, (unsigned)s->rig.rm0_peak_raw, stxt,
        (unsigned)po_w, (unsigned)pp_w, (unsigned)sr10, (unsigned)apct, (unsigned)aovr,
        (unsigned)s->amp.in_fwd_x10, (unsigned)s->amp.out_fwd_x10,
        (unsigned)s->amp.out_rev_x10, (unsigned)s->amp.out_fwd_peak_x10,
        (unsigned)s->amp.swr_x100);
    if (n > 0 && (size_t)n < sizeof(msg)) {
        ws_send_text(s, msg, (size_t)n, now_ms);
    }
    s->mtr_dirty = false;
    s->last_mtr_push_ms = now_ms;
}

static void emergency_stop_tx(wb_sess_t *s)
{
    if (s->rl_connected) {
        if (s_wb.mox_off_cmd[0]) {
            rl_send_cat(s, s_wb.mox_off_cmd);
        }
        rl_send_cat(s, "TX0;MX0;PB00;");
        rl_send_ctrl(s, RL_CTRL_DVS_STOP, 0U, 0U);
    }
    s->ws_tx_keyed = false;
    s->ws_mic_keyed = false;
}

static void ws_drop_session(wb_sess_t *s, uint32_t now_ms, bool disarm)
{
    (void)now_ms;
    if (!s) return;
    bool was_open = (s->ws_fd >= 0);
    if (!s->is_tv && disarm && wb_browser_owns_tx(s) &&
        (s->rig.is_tx || s->rig.dvs_active || s->ws_tx_keyed)) {
        printf("[WEB] Session #%d dropped during TX -> disarming rig\n", s->id);
        fflush(stdout);
        emergency_stop_tx(s);
    }
    if (s->ws_fd >= 0) {
        close(s->ws_fd);
        s->ws_fd = -1;
    }
    free(s->ws_tx);
    s->ws_tx = NULL;
    s->ws_tx_cap = 0U;
    s->ws_tx_len = 0U;
    s->ws_rx_len = 0U;
    s->ws_tx_keyed = false;
    s->ws_mic_keyed = false;
    s->want_audio = false;
    s->want_aud_mode = WB_AUD_ADPCM;
    s->audio_busy = false;
    s->smeter_user_req = false;
    s->is_tv = false;
    s->rl_sdr_present = false;
    s->scope_active = false;
    s->rx_poll_cnt = 0;
    s->tx_poll_cnt = 0;
    rl_close_sockets(s, true);
    if (was_open) {
        printf("[WEB] Session #%d closed (:9911 released) [%d/%d active]\n",
               s->id, wb_active_sessions(), MAX_WS_SESSIONS);
        fflush(stdout);
    }
}

static void parse_poll_list(const char *csv, poll_item_t *dst, int *dst_cnt)
{
    *dst_cnt = 0;
    if (!csv || !csv[0]) return;
    const char *p = csv;
    while (*p && *dst_cnt < MAX_POLL_CMDS) {
        while (*p == ' ' || *p == ',') p++;
        if (!*p) break;
        const char *end = strchr(p, ',');
        size_t len = end ? (size_t)(end - p) : strlen(p);
        const char *col = memchr(p, ':', len);
        if (col && col > p) {
            size_t clen = (size_t)(col - p);
            if (clen >= sizeof(dst[0].cmd)) clen = sizeof(dst[0].cmd) - 1U;
            unsigned long sec = strtoul(col + 1, NULL, 10);
            if (clen > 0U && sec > 0UL) {
                poll_item_t *it = &dst[(*dst_cnt)++];
                memcpy(it->cmd, p, clen);
                it->cmd[clen] = '\0';
                it->sec = (sec > 3600UL) ? 3600U : (uint16_t)sec;
                it->last_ms = 0U;
            }
        }
        if (!end) break;
        p = end + 1;
    }
}

static void ws_handle_text(wb_sess_t *s, const char *txt, uint32_t now_ms)
{
    char typ[24];
    if (!json_get_str(txt, "t", typ, sizeof(typ))) return;

    if (strcmp(typ, "ping") == 0) {
        uint32_t seq = 0;
        if (json_get_u32(txt, "s", &seq) && seq > 0U) {
            char pong[48];
            int n = snprintf(pong, sizeof(pong), "{\"t\":\"pong\",\"s\":%lu}", (unsigned long)seq);
            if (n > 0 && (size_t)n < sizeof(pong)) {
                ws_send_text(s, pong, (size_t)n, now_ms);
            }
        } else {
            const char *pong = "{\"t\":\"pong\"}";
            ws_send_text(s, pong, strlen(pong), now_ms);
        }
    } else if (strcmp(typ, "scope") == 0) {
        uint32_t act = 0, hr = 1, inv = 0, sp = 60, if_hz = 69450000U;
        uint32_t sr = 1024000U, mn = 14000000U, mx = 14350000U;
        int32_t fl = -105, mo = 0, gn = 280, ppm = 0;
        (void)json_get_u32(txt, "act", &act);
        (void)json_get_u32(txt, "hr",  &hr);
        (void)json_get_u32(txt, "inv", &inv);
        (void)json_get_i32(txt, "fl",  &fl);
        (void)json_get_u32(txt, "sp",  &sp);
        (void)json_get_u32(txt, "if",  &if_hz);
        (void)json_get_u32(txt, "sr",  &sr);
        (void)json_get_u32(txt, "mn",  &mn);
        (void)json_get_u32(txt, "mx",  &mx);
        (void)json_get_i32(txt, "mo",  &mo);
        (void)json_get_i32(txt, "gn",  &gn);
        (void)json_get_i32(txt, "ppm", &ppm);
        if (fl < -125) fl = -125; else if (fl > -40) fl = -40;
        if (sp < 30U) sp = 30U; else if (sp > 90U) sp = 90U;
        if (gn < 0) gn = 0; else if (gn > 496) gn = 496;
        if (ppm < -200) ppm = -200; else if (ppm > 200) ppm = 200;
        s->scope_active = (act != 0U);
        if (s->rl_connected) {
            uint8_t pl[RL_SCOPE_CFG_WIRE_SZ];
            memset(pl, 0, sizeof(pl));
            pl[0] = (uint8_t)((act ? 1U : 0U) | (hr ? 2U : 0U) | (inv ? 4U : 0U));
            pl[1] = (uint8_t)(int8_t)fl;
            pl[2] = (uint8_t)sp;
            wire_wr_u32(pl + 4,  if_hz);
            wire_wr_u32(pl + 8,  sr);
            wire_wr_u32(pl + 12, mn);
            wire_wr_u32(pl + 16, mx);
            wire_wr_u32(pl + 20, (uint32_t)mo);
            wire_wr_u16(pl + 24, (uint16_t)(int16_t)gn);
            wire_wr_u16(pl + 26, (uint16_t)(int16_t)ppm);
            (void)rl_send_tcp(s, RL_TCP_SCOPE_CFG, pl, sizeof(pl));
        }
    } else if (strcmp(typ, "reload_cfg") == 0) {
        send_cfg_to_ws(s, now_ms);
    } else if (s->is_tv) {
        /* Strict read-only enforcement for TV panadapter sessions */
        return;
    } else if (strcmp(typ, "cat") == 0) {
        char cmd[128];
        if (json_get_str(txt, "c", cmd, sizeof(cmd)) && cmd[0]) {
            if (!wb_other_owns_tx(s)) {
                if (cat_cmd_keys_tx(cmd)) {
                    s->ws_tx_keyed = true;
                    if (cat_cmd_keys_mic_tx(cmd)) s->ws_mic_keyed = true;
                    if (s->smeter_sent_on) {
                        s->smeter_sent_on = false;
                        rl_send_ctrl(s, RL_CTRL_ANALOG_METER, 0U, 0U);
                    }
                } else if (strstr(cmd, "TX0") || strstr(cmd, "MX0")) {
                    s->ws_tx_keyed = false;
                    s->ws_mic_keyed = false;
                }
            }
            rl_send_cat(s, cmd);
        }
    } else if (strcmp(typ, "ctrl") == 0) {
        uint32_t id = 0, a0 = 0, a1 = 0;
        if (json_get_u32(txt, "id", &id)) {
            (void)json_get_u32(txt, "a0", &a0);
            (void)json_get_u32(txt, "a1", &a1);
            if (wb_other_owns_tx(s) &&
                (id == RL_CTRL_DVS_TOGGLE || id == RL_CTRL_DVS_STOP ||
                 id == RL_CTRL_AMP_BYPASS || id == RL_CTRL_AMP_PWR_LVL ||
                 id == RL_CTRL_AMP_POWER_OFF)) {
                return;
            }
            if (id == RL_CTRL_DVS_TOGGLE) {
                s->ws_tx_keyed = true;
                if (s->smeter_sent_on) {
                    s->smeter_sent_on = false;
                    rl_send_ctrl(s, RL_CTRL_ANALOG_METER, 0U, 0U);
                }
            } else if (id == RL_CTRL_DVS_STOP) {
                s->ws_tx_keyed = false;
            }
            rl_send_ctrl(s, (uint8_t)id, a0, a1);
        }
    } else if (strcmp(typ, "stop_tx") == 0) {
        if (wb_other_owns_tx(s)) return;
        emergency_stop_tx(s);
    } else if (strcmp(typ, "smeter") == 0) {
        uint32_t en = 0;
        if (json_get_u32(txt, "en", &en)) {
            s->smeter_user_req = (en != 0U);
            sync_smeter_mode(s);
            s->st_dirty = true;
        }
    } else if (strcmp(typ, "aud") == 0) {
        uint32_t en = 0;
        char mode[16] = "adpcm";
        if (json_get_u32(txt, "en", &en)) {
            (void)json_get_str(txt, "m", mode, sizeof(mode));
            bool new_en = (en != 0U);
            uint8_t new_mode = (strcmp(mode, "opus") == 0) ? WB_AUD_OPUS
                             : ((strcmp(mode, "pcm16") == 0) ? WB_AUD_PCM16 : WB_AUD_ADPCM);
            if (new_en != s->want_audio || (new_en && new_mode != s->want_aud_mode)) {
                s->want_audio = new_en;
                s->want_aud_mode = new_mode;
                s->audio_busy = false;
                rl_reconnect_now(s, now_ms);
            }
        }
    } else if (strcmp(typ, "polls") == 0) {
        uint32_t is_tx = 0;
        char csv[512] = "";
        (void)json_get_u32(txt, "tx", &is_tx);
        (void)json_get_str(txt, "p", csv, sizeof(csv));
        if (is_tx) {
            parse_poll_list(csv, s->tx_polls, &s->tx_poll_cnt);
            s->tx_poll_cur = 0U;
        } else {
            parse_poll_list(csv, s->rx_polls, &s->rx_poll_cnt);
            s->rx_poll_cur = 0U;
        }
    }
}

static void ws_handle_binary(wb_sess_t *s, const uint8_t *pl, size_t plen)
{
    if (s->is_tv || !s->rl_connected || !s->want_audio || s->rl_codec == RL_CODEC_NONE || plen < 2U) {
        return;
    }
    if (wb_other_owns_tx(s)) {
        return;
    }
    bool tx_allowed = s->ws_mic_keyed || s->rig.vox_on ||
                      (s->rig.is_tx && !s->rig.dvs_in_tx);
    if (!tx_allowed) {
        return;
    }
    uint8_t tag = pl[0];
    const uint8_t *data = pl + 1U;
    size_t dlen = plen - 1U;

    if (tag == 0x01U && dlen >= 4U && dlen <= RL_MAX_UDP_PAYLOAD) {
        if (s->rl_codec == RL_CODEC_ADPCM) {
            rl_send_udp(s, RL_UDP_AUDIO_ADPCM, data, (uint16_t)dlen);
        }
    } else if (tag == 0x02U && dlen >= 4U && (dlen & 1U) == 0U && dlen <= 640U) {
        if (s->rl_codec == RL_CODEC_PCM16) {
            rl_send_udp(s, RL_UDP_AUDIO_PCM16, data, (uint16_t)dlen);
        }
    } else if (tag == 0x03U && dlen >= 1U && dlen <= RL_MAX_UDP_PAYLOAD) {
        if (s->rl_codec == RL_CODEC_OPUS) {
            rl_send_udp(s, RL_UDP_AUDIO_OPUS, data, (uint16_t)dlen);
        }
    }
}

static void ws_consume_rx(wb_sess_t *s, uint32_t now_ms)
{
    while (s->ws_fd >= 0 && s->ws_rx_len >= 2U) {
        uint8_t b0 = s->ws_rx[0];
        uint8_t b1 = s->ws_rx[1];
        uint8_t op = b0 & 0x0FU;
        bool masked = (b1 & 0x80U) != 0U;
        size_t plen = (size_t)(b1 & 0x7FU);
        size_t hdr = 2U;
        if (plen == 126U) {
            if (s->ws_rx_len < 4U) break;
            plen = ((size_t)s->ws_rx[2] << 8) | (size_t)s->ws_rx[3];
            hdr = 4U;
        } else if (plen == 127U) {
            ws_drop_session(s, now_ms, true);
            return;
        }
        if (masked) hdr += 4U;
        if (hdr + plen >= sizeof(s->ws_rx)) {
            ws_drop_session(s, now_ms, true);
            return;
        }
        if (s->ws_rx_len < hdr + plen) break;

        uint8_t *pl = s->ws_rx + hdr;
        if (masked) {
            const uint8_t *mk = s->ws_rx + hdr - 4U;
            for (size_t i = 0; i < plen; i++) pl[i] ^= mk[i & 3U];
        }

        if (op == 0x01U) {
            uint8_t saved = pl[plen];
            pl[plen] = '\0';
            ws_handle_text(s, (const char *)pl, now_ms);
            if (s->ws_fd < 0) return;
            pl[plen] = saved;
        } else if (op == 0x02U) {
            ws_handle_binary(s, pl, plen);
        } else if (op == 0x08U) {
            ws_drop_session(s, now_ms, true);
            return;
        } else if (op == 0x09U) {
            (void)ws_queue_frame(s, 0x0AU, pl, (plen <= 125U) ? plen : 0U, now_ms);
            if (s->ws_fd < 0) return;
        } else if (op == 0x0AU) {
            /* Pong received (ws_last_rx_ms refreshed on recv) */
        }

        size_t tot = hdr + plen;
        if (tot < s->ws_rx_len) {
            memmove(s->ws_rx, s->ws_rx + tot, s->ws_rx_len - tot);
        }
        s->ws_rx_len -= tot;
    }
}

static void ws_poll_rx(wb_sess_t *s, uint32_t now_ms)
{
    if (s->ws_fd < 0) return;
    if (s->ws_rx_len >= 2U) {
        ws_consume_rx(s, now_ms);
    }
    for (int iter = 0; iter < 16 && s->ws_fd >= 0; iter++) {
        size_t sp = sizeof(s->ws_rx) - s->ws_rx_len;
        if (sp == 0U) { ws_drop_session(s, now_ms, true); return; }
        ssize_t n = recv(s->ws_fd, s->ws_rx + s->ws_rx_len, sp, 0);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
            ws_drop_session(s, now_ms, true);
            return;
        }
        if (n == 0) {
            ws_drop_session(s, now_ms, true);
            return;
        }
        s->ws_rx_len += (size_t)n;
        s->ws_last_rx_ms = now_ms;
        ws_consume_rx(s, now_ms);
    }
}

/* --- HTTP serving & RFC 6455 upgrade --- */
static void http_send_all(int fd, const char *data, size_t len)
{
    size_t sent = 0;
    int retries = 0;
    while (sent < len) {
        ssize_t n = send(fd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n > 0) { sent += (size_t)n; retries = 0; }
        else if (n < 0 && errno == EINTR) continue;
        else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && ++retries <= 200) {
            struct pollfd p = { fd, POLLOUT, 0 };
            (void)poll(&p, 1, 5);
        } else break;
    }
}

static void http_send_resp(int fd, const char *status, const char *ctype,
                           const char *extra_hdr, const char *body, size_t blen)
{
    char hdr[512];
    int hlen = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 %s\r\n"
        "Content-Type: %s\r\n"
        "Content-Length: %zu\r\n"
        "%s"
        "Connection: close\r\n\r\n",
        status, ctype, blen, extra_hdr ? extra_hdr : "");
    http_send_all(fd, hdr, (size_t)hlen);
    if (blen > 0U && body) http_send_all(fd, body, blen);
}

static bool http_extract_header_ci(const char *req, size_t rlen, const char *name,
                                   char *out, size_t out_sz)
{
    size_t nlen = strlen(name);
    const char *p = req;
    const char *end = req + rlen;
    while (p < end) {
        const char *nl = memchr(p, '\n', (size_t)(end - p));
        size_t llen = nl ? (size_t)(nl - p) : (size_t)(end - p);
        if (llen > nlen + 1U) {
            bool match = true;
            for (size_t i = 0; i < nlen; i++) {
                if (tolower((unsigned char)p[i]) != tolower((unsigned char)name[i])) {
                    match = false; break;
                }
            }
            if (match && p[nlen] == ':') {
                const char *v = p + nlen + 1U;
                const char *vend = p + llen;
                while (v < vend && (*v == ' ' || *v == '\t')) v++;
                while (vend > v && (vend[-1] == '\r' || vend[-1] == ' ' || vend[-1] == '\t')) vend--;
                size_t vl = (size_t)(vend - v);
                if (vl >= out_sz) vl = out_sz - 1U;
                memcpy(out, v, vl);
                out[vl] = '\0';
                return true;
            }
        }
        if (!nl) break;
        p = nl + 1;
    }
    return false;
}

static bool http_is_https_proxied(const char *req, size_t rlen)
{
    char proto[32];
    if (!http_extract_header_ci(req, rlen, "X-Forwarded-Proto", proto, sizeof(proto))) {
        return false;
    }
    size_t len = 0U;
    while (proto[len] && proto[len] != ',' && proto[len] != ' ' && proto[len] != '\t') {
        proto[len] = (char)tolower((unsigned char)proto[len]);
        len++;
    }
    return (len == 5U && memcmp(proto, "https", 5U) == 0);
}

static bool http_has_valid_ws_cookie(const char *req, size_t rlen)
{
    const char *p = req;
    const char *end = req + rlen;
    while (p < end) {
        const char *nl = memchr(p, '\n', (size_t)(end - p));
        size_t llen = nl ? (size_t)(nl - p) : (size_t)(end - p);
        if (llen > 7U &&
            tolower((unsigned char)p[0]) == 'c' &&
            tolower((unsigned char)p[1]) == 'o' &&
            tolower((unsigned char)p[2]) == 'o' &&
            tolower((unsigned char)p[3]) == 'k' &&
            tolower((unsigned char)p[4]) == 'i' &&
            tolower((unsigned char)p[5]) == 'e' &&
            p[6] == ':') {
            const char *v = p + 7U;
            const char *vend = p + llen;
            while (v < vend) {
                while (v < vend && (*v == ' ' || *v == '\t' || *v == ';')) v++;
                if (v >= vend) break;
                const char *semi = memchr(v, ';', (size_t)(vend - v));
                const char *tok_end = semi ? semi : vend;
                while (tok_end > v && (tok_end[-1] == '\r' || tok_end[-1] == ' ' || tok_end[-1] == '\t')) {
                    tok_end--;
                }
                size_t tlen = (size_t)(tok_end - v);
                if (tlen == 10U + 32U && memcmp(v, "ft991a_ws=", 10U) == 0) {
                    if (ct_streq(v + 10U, s_wb.ws_token, 32U)) {
                        return true;
                    }
                }
                if (!semi) break;
                v = semi + 1;
            }
        }
        if (!nl) break;
        p = nl + 1;
    }
    return false;
}

static void handle_ws_upgrade(http_cli_t *hc, size_t hdr_len, uint32_t now_ms)
{
    if (!http_has_valid_ws_cookie((const char *)hc->rx, hdr_len)) {
        http_send_resp(hc->fd, "403 Forbidden", "text/plain", NULL, "Auth cookie required", 20);
        close(hc->fd); hc->fd = -1; hc->rx_len = 0U;
        printf("[WEB] Rejected WS upgrade (403: missing/invalid cookie)\n");
        fflush(stdout);
        return;
    }

    char key[128];
    if (!http_extract_header_ci((const char *)hc->rx, hdr_len, "Sec-WebSocket-Key", key, sizeof(key))) {
        http_send_resp(hc->fd, "400 Bad Request", "text/plain", NULL, "Missing WS key", 14);
        close(hc->fd); hc->fd = -1; hc->rx_len = 0U;
        return;
    }

    char concat[200];
    int clen = snprintf(concat, sizeof(concat), "%s258EAFA5-E914-47DA-95CA-C5AB0DC85B11", key);
    uint8_t digest[20];
    char accept_b64[48];
    sha1_digest((const uint8_t *)concat, (size_t)clen, digest);
    (void)b64_encode(digest, 20U, accept_b64, sizeof(accept_b64));

    char resp[256];
    int rlen = snprintf(resp, sizeof(resp),
        "HTTP/1.1 101 Switching Protocols\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        "Sec-WebSocket-Accept: %s\r\n\r\n",
        accept_b64);

    int slot = -1;
    for (int i = 0; i < MAX_WS_SESSIONS; i++) {
        if (s_wb.sess[i].ws_fd < 0) {
            slot = i;
            break;
        }
    }
    if (slot < 0) {
        http_send_all(hc->fd, resp, (size_t)rlen);
        ws_send_close_immediate(hc->fd, 4003U, "All mobile sessions in use");
        close(hc->fd); hc->fd = -1; hc->rx_len = 0U;
        printf("[WEB] Rejected browser (4003: all %d mobile sessions in use)\n", MAX_WS_SESSIONS);
        fflush(stdout);
        return;
    }

    bool is_tv = false;
    if (hdr_len > 12U && hc->rx[7] == '?') {
        const char *q = (const char *)hc->rx + 8;
        const char *qend = memchr(q, ' ', hdr_len - 8U);
        if (qend) {
            while (q < qend) {
                const char *amp = memchr(q, '&', (size_t)(qend - q));
                const char *tend = amp ? amp : qend;
                if ((size_t)(tend - q) == 4U && memcmp(q, "tv=1", 4U) == 0) {
                    is_tv = true;
                    break;
                }
                if (!amp) break;
                q = amp + 1;
            }
        }
    }

    int fd = hc->fd;
    size_t extra = hc->rx_len - hdr_len;
    set_tcp_opts(fd);
    http_send_all(fd, resp, (size_t)rlen);

    wb_sess_t *s = &s_wb.sess[slot];
    memset(s, 0, sizeof(*s));
    s->id = slot + 1;
    s->ws_fd = fd;
    s->rl_tcp_fd = -1;
    s->rl_udp_fd = -1;
    s->ws_last_rx_ms = now_ms;
    s->ws_last_ping_ms = now_ms;
    s->want_aud_mode = WB_AUD_ADPCM;
    s->is_tv = is_tv;
    s->smeter_user_req = !is_tv;
    snprintf(s->rig.mode_str, sizeof(s->rig.mode_str), "---");
    snprintf(s->rig.op_mode_str, sizeof(s->rig.op_mode_str), "VFO");
    s->amp.swr_x100 = 100U;
    if (extra > 0U && extra < sizeof(s->ws_rx)) {
        memcpy(s->ws_rx, hc->rx + hdr_len, extra);
        s->ws_rx_len = extra;
    }

    hc->fd = -1;
    hc->rx_len = 0U;

    printf("[WEB] Session #%d %sWS connected -> opening :9911 (NO AUDIO) [%d/%d active]\n",
           s->id, is_tv ? "TV (read-only) " : "", wb_active_sessions(), MAX_WS_SESSIONS);
    fflush(stdout);
    send_cfg_to_ws(s, now_ms);
    if (s->ws_fd < 0) return;
    rl_start_connect(s, now_ms);
    push_state_json(s, now_ms);
    ws_tx_flush(s, now_ms);
}

static void poll_http_clients(const struct pollfd *pfds,
                              const int pfd_http[MAX_HTTP_CLIENTS],
                              bool poll_ok, uint32_t now_ms)
{
    for (int i = 0; i < MAX_HTTP_CLIENTS; i++) {
        http_cli_t *hc = &s_wb.http[i];
        if (hc->fd < 0) continue;
        if ((now_ms - hc->open_ms) >= 3000U) {
            close(hc->fd); hc->fd = -1; hc->rx_len = 0U;
            continue;
        }
        if (!poll_ok || pfd_http[i] < 0 ||
            !(pfds[pfd_http[i]].revents & (POLLIN | POLLHUP | POLLERR))) {
            continue;
        }
        ssize_t n = recv(hc->fd, hc->rx + hc->rx_len, sizeof(hc->rx) - 1U - hc->rx_len, 0);
        if (n > 0) {
            hc->rx_len += (size_t)n;
            hc->rx[hc->rx_len] = '\0';
        } else if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
            close(hc->fd); hc->fd = -1; hc->rx_len = 0U;
            continue;
        }

        if (hc->rx_len == 0U) continue;
        char *hend = strstr((char *)hc->rx, "\r\n\r\n");
        if (!hend) {
            if (hc->rx_len >= sizeof(hc->rx) - 1U) {
                close(hc->fd); hc->fd = -1; hc->rx_len = 0U;
            }
            continue;
        }
        size_t hdr_len = (size_t)(hend - (char *)hc->rx) + 4U;

        if (strncmp((char *)hc->rx, "GET /ws", 7) == 0 &&
            (hc->rx[7] == ' ' || hc->rx[7] == '?')) {
            handle_ws_upgrade(hc, hdr_len, now_ms);
            continue;
        }

        if (strncmp((char *)hc->rx, "GET /worklet.js ", 16) == 0) {
            http_send_resp(hc->fd, "200 OK", "application/javascript; charset=utf-8",
                           "Cache-Control: no-cache\r\n",
                           k_web_mobile_worklet_js, strlen(k_web_mobile_worklet_js));
        } else if (strncmp((char *)hc->rx, "GET /manifest.json ", 19) == 0) {
            http_send_resp(hc->fd, "200 OK", "application/manifest+json",
                           "Cache-Control: no-cache\r\n",
                           k_web_mobile_manifest, strlen(k_web_mobile_manifest));
        } else if (strncmp((char *)hc->rx, "GET /tv ", 8) == 0 ||
                   strncmp((char *)hc->rx, "GET /tv?", 8) == 0 ||
                   strncmp((char *)hc->rx, "GET /tv/ ", 9) == 0 ||
                   strncmp((char *)hc->rx, "GET /tv/?", 9) == 0) {
            bool is_https = http_is_https_proxied((const char *)hc->rx, hdr_len);
            char extra[192];
            snprintf(extra, sizeof(extra),
                     "Cache-Control: no-store\r\n"
                     "Set-Cookie: ft991a_ws=%s; Path=/; HttpOnly; SameSite=Strict%s\r\n",
                     s_wb.ws_token, is_https ? "; Secure" : "");
            http_send_resp(hc->fd, "200 OK", "text/html; charset=utf-8",
                           extra,
                           k_web_tv_html, strlen(k_web_tv_html));
        } else if (strncmp((char *)hc->rx, "GET / ", 6) == 0 ||
                   strncmp((char *)hc->rx, "GET /index.html ", 16) == 0 ||
                   strncmp((char *)hc->rx, "GET /?", 6) == 0) {
            bool is_https = http_is_https_proxied((const char *)hc->rx, hdr_len);
            char extra[192];
            snprintf(extra, sizeof(extra),
                     "Cache-Control: no-store\r\n"
                     "Set-Cookie: ft991a_ws=%s; Path=/; HttpOnly; SameSite=Strict%s\r\n",
                     s_wb.ws_token, is_https ? "; Secure" : "");
            http_send_resp(hc->fd, "200 OK", "text/html; charset=utf-8",
                           extra,
                           k_web_mobile_html, strlen(k_web_mobile_html));
        } else {
            http_send_resp(hc->fd, "404 Not Found", "text/plain", NULL, "Not Found", 9);
        }
        close(hc->fd);
        hc->fd = -1;
        hc->rx_len = 0U;
    }
}

/* --- Multi-state deck polling (mirrors cat_engine.c remote_client_mode) --- */
static void tick_deck_polls(wb_sess_t *s, uint32_t now_ms)
{
    if (s->is_tv || !s->rl_connected || !s->rig.online) return;

    if (s->rig.trx_state == 3U) {
        if (s->tx_poll_cnt <= 0 || (now_ms - s->last_btn_poll_ms) < 250U) return;
        for (int off = 0; off < s->tx_poll_cnt; off++) {
            int idx = (s->tx_poll_cur + off) % s->tx_poll_cnt;
            poll_item_t *it = &s->tx_polls[idx];
            if (it->last_ms == 0U || (now_ms - it->last_ms) >= (uint32_t)it->sec * 1000U) {
                it->last_ms = (now_ms == 0U) ? 1U : now_ms;
                s->tx_poll_cur = (uint8_t)((idx + 1) % s->tx_poll_cnt);
                s->last_btn_poll_ms = now_ms;
                rl_send_cat(s, it->cmd);
                return;
            }
        }
        return;
    }

    if (s->rx_poll_cnt <= 0) return;
    uint32_t prio_ms = 80U;
    uint32_t per_ms  = s->smeter_sent_on ? 750U : 350U;
    if ((now_ms - s->last_btn_poll_ms) >= prio_ms) {
        for (int i = 0; i < s->rx_poll_cnt; i++) {
            if (s->rx_polls[i].last_ms == 0U) {
                s->rx_polls[i].last_ms = (now_ms == 0U) ? 1U : now_ms;
                s->last_btn_poll_ms = now_ms;
                rl_send_cat(s, s->rx_polls[i].cmd);
                return;
            }
        }
    }
    if ((now_ms - s->last_btn_poll_ms) >= per_ms) {
        for (int off = 0; off < s->rx_poll_cnt; off++) {
            int idx = (s->rx_poll_cur + off) % s->rx_poll_cnt;
            poll_item_t *it = &s->rx_polls[idx];
            if ((now_ms - it->last_ms) >= (uint32_t)it->sec * 1000U) {
                it->last_ms = (now_ms == 0U) ? 1U : now_ms;
                s->rx_poll_cur = (uint8_t)((idx + 1) % s->rx_poll_cnt);
                s->last_btn_poll_ms = now_ms;
                rl_send_cat(s, it->cmd);
                return;
            }
        }
    }
}

static void bridge_tick(wb_sess_t *s, uint32_t now_ms)
{
    if (s->ws_fd < 0) return;

    bool tx_active = wb_browser_owns_tx(s) && (s->rig.is_tx || s->rig.dvs_active || s->ws_tx_keyed);
    uint32_t ws_tmo = tx_active ? WS_TX_HB_TIMEOUT_MS : WS_RX_HB_TIMEOUT_MS;
    if ((now_ms - s->ws_last_rx_ms) >= ws_tmo) {
        printf("[WEB] Session #%d heartbeat timeout (>%ums, %s) -> closing session\n",
               s->id, (unsigned)ws_tmo, tx_active ? "TX" : "RX");
        fflush(stdout);
        ws_drop_session(s, now_ms, true);
        return;
    }
    if ((now_ms - s->ws_last_ping_ms) >= WS_PING_INTERVAL_MS &&
        (now_ms - s->ws_last_rx_ms) >= WS_PING_INTERVAL_MS) {
        static const uint8_t k_ping[4] = { 'F', '9', 'K', 'A' };
        s->ws_last_ping_ms = now_ms;
        (void)ws_queue_frame(s, 0x09U, k_ping, sizeof(k_ping), now_ms);
        if (s->ws_fd < 0) return;
    }

    if (s->rl_tcp_fd < 0) {
        if ((int32_t)(now_ms - s->rl_next_reconn_ms) >= 0) {
            rl_start_connect(s, now_ms);
        }
    } else if ((now_ms - s->rl_last_rx_ms) > RL_SESSION_TMO_MS) {
        printf("[WEB] Session #%d :9911 server timeout -> reconnecting\n", s->id);
        fflush(stdout);
        rl_close_sockets(s, false);
        s->rl_next_reconn_ms = now_ms + RL_RECONNECT_MS;
    }

    if (s->rl_connected) {
        uint32_t hb = (s->rl_profile == 0U) ? 200U : 500U;
        if (s->rl_last_hb_ms == 0U || (now_ms - s->rl_last_hb_ms) >= hb) {
            s->rl_last_hb_ms = now_ms;
            uint8_t ping[8];
            wire_wr_u32(ping, now_ms);
            wire_wr_u16(ping + 4, 0U);
            wire_wr_u16(ping + 6, 0U);
            rl_send_udp(s, RL_UDP_HB_PING, ping, sizeof(ping));
        }
    }

    if (s->rig.tx_hold && (int32_t)(now_ms - s->rig.tx_hold_until_ms) >= 0) {
        s->rig.tx_hold = false;
        s->st_dirty = true;
        sync_smeter_mode(s);
    }
    rig_update_trx_sm(s, now_ms);

    bool has_amp_rf = (s->amp.in_fwd_x10 || s->amp.out_fwd_x10 ||
                       s->amp.out_rev_x10 || s->amp.out_fwd_peak_x10);
    if (has_amp_rf) {
        uint32_t fresh_ms = s->amp.fast_link ? 250U : 350U;
        uint32_t stale_ms = s->amp.fast_link ? 800U : 3000U;
        bool tcp_zero_due = s->amp_tcp_zero_pending &&
                            (s->amp_fast_udp_ms == 0U || (now_ms - s->amp_fast_udp_ms) >= fresh_ms);
        bool rf_stale = ((now_ms - s->amp_last_rf_ms) >= stale_ms);
        if (tcp_zero_due || rf_stale) {
            s->amp_tcp_zero_pending = false;
            s->amp.in_fwd_x10 = 0U; s->amp.out_fwd_x10 = 0U;
            s->amp.out_rev_x10 = 0U; s->amp.out_fwd_peak_x10 = 0U;
            s->amp.swr_x100 = 100U;
            s->mtr_dirty = true;
        }
    } else {
        s->amp_tcp_zero_pending = false;
    }

    tick_deck_polls(s, now_ms);

    if (s->st_dirty || (now_ms - s->last_st_push_ms) >= 1000U) {
        push_state_json(s, now_ms);
        if (s->ws_fd < 0) return;
    }
    uint32_t mtr_ms = s->is_tv ? MTR_PUSH_TV_MS : MTR_PUSH_MS;
    if (s->mtr_dirty && (s->rig.is_tx || s->rig.tx_hold || s->smeter_sent_on || s->scope_active || s->is_tv) &&
        (now_ms - s->last_mtr_push_ms) >= mtr_ms) {
        push_meter_json(s, now_ms);
        if (s->ws_fd < 0) return;
    }
    ws_tx_flush(s, now_ms);
}

static bool parse_host_port(const char *arg, char *host, size_t host_sz, uint16_t *port)
{
    if (!arg || !arg[0]) return false;
    const char *p = arg;
    if (strncmp(p, "http://", 7) == 0) p += 7;
    const char *slash = strchr(p, '/');
    size_t len = slash ? (size_t)(slash - p) : strlen(p);
    const char *col = memchr(p, ':', len);
    if (col) {
        size_t hlen = (size_t)(col - p);
        if (hlen > 0U && hlen < host_sz) {
            memcpy(host, p, hlen);
            host[hlen] = '\0';
        }
        unsigned long pt = strtoul(col + 1, NULL, 10);
        if (pt >= 1UL && pt <= 65535UL) *port = (uint16_t)pt;
        return true;
    }
    bool all_digits = (len > 0U);
    for (size_t i = 0; i < len; i++) {
        if (!isdigit((unsigned char)p[i])) { all_digits = false; break; }
    }
    if (all_digits) {
        unsigned long pt = strtoul(p, NULL, 10);
        if (pt >= 1UL && pt <= 65535UL) *port = (uint16_t)pt;
        return true;
    }
    if (len < host_sz) {
        memcpy(host, p, len);
        host[len] = '\0';
        return true;
    }
    return false;
}

static void print_usage(const char *prog)
{
    printf(
        "Usage: %s [OPTIONS]\n\n"
        "FT-991A Mobile WebSocket/HTTP Local Bridge Daemon\n\n"
        "Options:\n"
        "  --listen <IP:PORT>    HTTP/WS listen address (default 127.0.0.1:8081)\n"
        "  --server <IP:PORT>    ft991a_sim remote-link server (default 127.0.0.1:9911)\n"
        "  --http-cfg <URL>      ft991a_sim HTTP config endpoint (default 127.0.0.1:8080)\n"
        "  --config <PATH>       Fallback buttons.json path (default buttons.json)\n"
        "  -h, --help, -?        Show this help message and exit\n",
        prog);
}

int main(int argc, char **argv)
{
    memset(&s_wb, 0, sizeof(s_wb));
    snprintf(s_wb.listen_ip, sizeof(s_wb.listen_ip), "127.0.0.1");
    s_wb.listen_port = 8081U;
    snprintf(s_wb.srv_host, sizeof(s_wb.srv_host), "127.0.0.1");
    s_wb.srv_port = 9911U;
    snprintf(s_wb.cfg_http_host, sizeof(s_wb.cfg_http_host), "127.0.0.1");
    s_wb.cfg_http_port = 8080U;
    snprintf(s_wb.cfg_file_path, sizeof(s_wb.cfg_file_path), "buttons.json");
    snprintf(s_wb.mox_off_cmd, sizeof(s_wb.mox_off_cmd), "EX0450;EX0740;EX1060;MX0;");
    s_wb.listen_fd = -1;
    for (int i = 0; i < MAX_HTTP_CLIENTS; i++) s_wb.http[i].fd = -1;
    for (int i = 0; i < MAX_WS_SESSIONS; i++) {
        s_wb.sess[i].id = i + 1;
        s_wb.sess[i].ws_fd = -1;
        s_wb.sess[i].rl_tcp_fd = -1;
        s_wb.sess[i].rl_udp_fd = -1;
    }

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-?") == 0) {
            print_usage(argv[0]);
            return 0;
        } else if (strcmp(argv[i], "--listen") == 0 && i + 1 < argc) {
            (void)parse_host_port(argv[++i], s_wb.listen_ip, sizeof(s_wb.listen_ip), &s_wb.listen_port);
        } else if (strcmp(argv[i], "--server") == 0 && i + 1 < argc) {
            (void)parse_host_port(argv[++i], s_wb.srv_host, sizeof(s_wb.srv_host), &s_wb.srv_port);
        } else if (strcmp(argv[i], "--http-cfg") == 0 && i + 1 < argc) {
            (void)parse_host_port(argv[++i], s_wb.cfg_http_host, sizeof(s_wb.cfg_http_host), &s_wb.cfg_http_port);
        } else if (strcmp(argv[i], "--config") == 0 && i + 1 < argc) {
            snprintf(s_wb.cfg_file_path, sizeof(s_wb.cfg_file_path), "%s", argv[++i]);
        } else {
            fprintf(stderr, "Unknown or incomplete option: %s (try --help)\n", argv[i]);
            return 1;
        }
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);
    init_ws_token(s_wb.ws_token);

    s_wb.listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (s_wb.listen_fd < 0) { perror("socket"); return 1; }
    int one = 1;
    (void)setsockopt(s_wb.listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    set_nonblock(s_wb.listen_fd);

    struct sockaddr_in laddr;
    memset(&laddr, 0, sizeof(laddr));
    laddr.sin_family = AF_INET;
    laddr.sin_port = htons(s_wb.listen_port);
    if (inet_pton(AF_INET, s_wb.listen_ip, &laddr.sin_addr) != 1) {
        laddr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    }
    if (bind(s_wb.listen_fd, (struct sockaddr *)&laddr, sizeof(laddr)) != 0 ||
        listen(s_wb.listen_fd, 8) != 0) {
        perror("bind/listen");
        close(s_wb.listen_fd);
        return 1;
    }

    printf("[WEB] ft991a_web listening on http://%s:%u (server=%s:%u, max_sessions=%d, cfg=http://%s:%u -> %s)\n",
           s_wb.listen_ip, (unsigned)s_wb.listen_port,
           s_wb.srv_host, (unsigned)s_wb.srv_port, MAX_WS_SESSIONS,
           s_wb.cfg_http_host, (unsigned)s_wb.cfg_http_port, s_wb.cfg_file_path);
    fflush(stdout);

    while (!s_quit) {
        struct pollfd pfds[MAX_HTTP_CLIENTS + 1 + MAX_WS_SESSIONS * 3];
        int pfd_http[MAX_HTTP_CLIENTS];
        int pfd_ws[MAX_WS_SESSIONS];
        int pfd_tcp[MAX_WS_SESSIONS];
        int pfd_udp[MAX_WS_SESSIONS];
        int nfds = 0;
        bool any_ws = false;
        bool need_fast = false;

        int pfd_listen = nfds;
        pfds[nfds++] = (struct pollfd){ s_wb.listen_fd, POLLIN, 0 };
        for (int i = 0; i < MAX_HTTP_CLIENTS; i++) {
            if (s_wb.http[i].fd >= 0) {
                pfd_http[i] = nfds;
                pfds[nfds++] = (struct pollfd){ s_wb.http[i].fd, POLLIN, 0 };
            } else {
                pfd_http[i] = -1;
            }
        }
        for (int i = 0; i < MAX_WS_SESSIONS; i++) {
            wb_sess_t *s = &s_wb.sess[i];
            if (s->ws_fd >= 0) {
                any_ws = true;
                if (s->rig.is_tx || s->rig.tx_hold || s->smeter_sent_on || s->scope_active ||
                    s->mtr_dirty || s->st_dirty || s->ws_tx_len > 0U) {
                    need_fast = true;
                }
                short ev = (short)(POLLIN | (s->ws_tx_len > 0U ? POLLOUT : 0));
                pfd_ws[i] = nfds;
                pfds[nfds++] = (struct pollfd){ s->ws_fd, ev, 0 };
            } else {
                pfd_ws[i] = -1;
            }
            if (s->rl_tcp_fd >= 0) {
                short ev = s->rl_connecting ? POLLOUT : POLLIN;
                pfd_tcp[i] = nfds;
                pfds[nfds++] = (struct pollfd){ s->rl_tcp_fd, ev, 0 };
            } else {
                pfd_tcp[i] = -1;
            }
            if (s->rl_udp_fd >= 0) {
                pfd_udp[i] = nfds;
                pfds[nfds++] = (struct pollfd){ s->rl_udp_fd, POLLIN, 0 };
            } else {
                pfd_udp[i] = -1;
            }
        }

        int tmo_ms = !any_ws ? 500 : (need_fast ? 20 : 50);
        int pr = poll(pfds, (nfds_t)nfds, tmo_ms);
        bool poll_ok = (pr > 0);
        uint32_t now_ms = now_ms_mono();

        if (poll_ok && (pfds[pfd_listen].revents & POLLIN)) {
            for (;;) {
                int cfd = accept(s_wb.listen_fd, NULL, NULL);
                if (cfd < 0) break;
                int slot = -1;
                for (int i = 0; i < MAX_HTTP_CLIENTS; i++) {
                    if (s_wb.http[i].fd < 0) { slot = i; break; }
                }
                if (slot < 0) {
                    close(cfd);
                } else {
                    set_nonblock(cfd);
                    s_wb.http[slot].fd = cfd;
                    s_wb.http[slot].rx_len = 0U;
                    s_wb.http[slot].rx[0] = '\0';
                    s_wb.http[slot].open_ms = now_ms;
                }
            }
        }

        poll_http_clients(pfds, pfd_http, poll_ok, now_ms);
        for (int i = 0; i < MAX_WS_SESSIONS; i++) {
            wb_sess_t *s = &s_wb.sess[i];
            if (s->ws_fd < 0) continue;
            short ws_ev  = (poll_ok && pfd_ws[i] >= 0)  ? pfds[pfd_ws[i]].revents  : 0;
            short tcp_ev = (poll_ok && pfd_tcp[i] >= 0) ? pfds[pfd_tcp[i]].revents : 0;
            short udp_ev = (poll_ok && pfd_udp[i] >= 0) ? pfds[pfd_udp[i]].revents : 0;

            if (s->ws_rx_len >= 2U || (ws_ev & (POLLIN | POLLHUP | POLLERR))) {
                ws_poll_rx(s, now_ms);
            }
            if (s->ws_fd < 0) continue;
            if (s->rl_tcp_fd >= 0 &&
                ((s->rl_connecting && (tcp_ev & (POLLOUT | POLLHUP | POLLERR))) ||
                 (!s->rl_connecting && (tcp_ev & (POLLIN | POLLHUP | POLLERR))))) {
                rl_poll_tcp(s, tcp_ev, now_ms);
            }
            if (s->ws_fd < 0) continue;
            if (s->rl_udp_fd >= 0 && (udp_ev & (POLLIN | POLLERR))) {
                rl_poll_udp(s, now_ms);
            }
            if (s->ws_fd < 0) continue;
            bridge_tick(s, now_ms);
        }
    }

    printf("\n[WEB] Shutting down...\n");
    fflush(stdout);
    uint32_t shut_ms = now_ms_mono();
    for (int i = 0; i < MAX_WS_SESSIONS; i++) {
        ws_drop_session(&s_wb.sess[i], shut_ms, true);
    }
    for (int i = 0; i < MAX_HTTP_CLIENTS; i++) {
        if (s_wb.http[i].fd >= 0) close(s_wb.http[i].fd);
    }
    if (s_wb.listen_fd >= 0) close(s_wb.listen_fd);
    return 0;
}
