#define _DEFAULT_SOURCE
#include "sim_amp_ws.h"
#include "amp_client.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define WS_RX_BUF_SZ        4096U
#define WS_CONNECT_TMO_MS   7000U
#define WS_RETRY_MIN_MS     500U
#define WS_RETRY_MAX_MS     3000U
#define WS_PING_IDLE_MS     8000U
#define WS_PING_INTERVAL_MS 4000U
#define WAKE_DELAY_DOWN_MS 100U
#define WAKE_DELAY_UP_MS   80U
#define WAKE_DELAY_CLS_MS  150U

typedef enum {
    WS_IDLE = 0,
    WS_CONNECTING,
    WS_HANDSHAKE,
    WS_OPEN
} ws_state_t;

typedef enum {
    WAKE_IDLE = 0,
    WAKE_CONNECTING,
    WAKE_HANDSHAKE,
    WAKE_DELAY_DOWN,
    WAKE_DELAY_UP,
    WAKE_DELAY_CLOSE
} ws_wake_state_t;

static struct {
    bool       enabled;
    char       ip[40];
    int        fd;
    ws_state_t state;
    uint32_t   state_ms;
    uint32_t   last_now_ms;
    uint32_t   last_rx_ms;
    uint32_t   last_ping_ms;
    uint32_t   retry_delay_ms;
    uint32_t   next_retry_ms;
    uint8_t    rx[WS_RX_BUF_SZ];
    size_t     rx_len;
} s_ws;

static struct {
    bool            enabled;
    char            ip[40];
    int             fd;
    ws_wake_state_t state;
    uint32_t        state_ms;
    uint8_t         rx[512];
    size_t          rx_len;
} s_wake;

static const char *wake_resolve_ip(void)
{
    if (s_wake.enabled && s_wake.ip[0] != '\0') return s_wake.ip;
    if (s_ws.enabled && s_ws.ip[0] != '\0') return s_ws.ip;
    return NULL;
}

static void ws_arm_quickack(int fd)
{
#ifdef TCP_QUICKACK
    if (fd >= 0) {
        int one = 1;
        (void)setsockopt(fd, IPPROTO_TCP, TCP_QUICKACK, &one, sizeof(one));
    }
#else
    (void)fd;
#endif
}

static void ws_set_sock_opts(int fd)
{
    int one = 1;
    (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    (void)setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
    ws_arm_quickack(fd);
}

static int ws_open_nb_tcp(const char *ip)
{
    if (!ip || ip[0] == '\0') return -1;

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(80);
    if (inet_pton(AF_INET, ip, &addr.sin_addr) != 1) {
        return -1;
    }

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;

    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    ws_set_sock_opts(fd);

    int rc = connect(fd, (struct sockaddr *)&addr, sizeof(addr));
    if (rc < 0 && errno != EINPROGRESS) {
        close(fd);
        return -1;
    }
    return fd;
}

/* Returns: 1 = connected, 0 = still connecting, -1 = error */
static int ws_poll_connect_ready(int fd)
{
    struct timeval tv = { 0, 0 };
    fd_set wfds;
    FD_ZERO(&wfds);
    FD_SET(fd, &wfds);
    int r = select(fd + 1, NULL, &wfds, NULL, &tv);
    if (r <= 0) return 0;

    int err = 0;
    socklen_t elen = sizeof(err);
    if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &elen) == 0 && err == 0) {
        return 1;
    }
    return -1;
}

static bool ws_send_upgrade_req(int fd, const char *host, const char *path)
{
    char req[256];
    int n = snprintf(req, sizeof(req),
        "GET %s HTTP/1.1\r\n"
        "Host: %s\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
        "Sec-WebSocket-Version: 13\r\n\r\n",
        path, (host && host[0]) ? host : "localhost");
    if (n <= 0 || (size_t)n >= sizeof(req)) return false;

    ssize_t w;
    do {
        w = send(fd, req, (size_t)n, MSG_NOSIGNAL);
    } while (w < 0 && errno == EINTR);
    return (w == (ssize_t)n);
}

/* Scans rx buffer for HTTP/1.1 101 Switching Protocols header end.
 * Returns: 1 = valid 101 (header consumed from rx), 0 = incomplete, -1 = invalid */
static int ws_scan_handshake_101(uint8_t *rx, size_t *rx_len)
{
    for (size_t i = 0; i + 3U < *rx_len; i++) {
        if (rx[i] == '\r' && rx[i + 1U] == '\n' &&
            rx[i + 2U] == '\r' && rx[i + 3U] == '\n') {
            size_t hdr_len = i + 4U;
            if (hdr_len < 12U || memcmp(rx, "HTTP/1.1 101", 12U) != 0) {
                return -1;
            }
            if (hdr_len < *rx_len) {
                memmove(rx, rx + hdr_len, *rx_len - hdr_len);
            }
            *rx_len -= hdr_len;
            return 1;
        }
    }
    return 0;
}

/* Unified EINTR-safe RFC 6455 client masked frame sender (payload <= 125 B).
 * Returns: 0 = sent, 1 = would block (EAGAIN), -1 = error */
static int ws_send_masked_frame(int fd, uint8_t opcode, const uint8_t *payload, size_t plen)
{
    if (fd < 0 || plen > 125U) return -1;
    uint8_t mask[4] = { 0x5AU, 0xA5U, 0x3CU, 0xC3U };
    uint8_t out[132];
    out[0] = (uint8_t)(0x80U | (opcode & 0x0FU));
    out[1] = (uint8_t)(0x80U | (plen & 0x7FU));
    memcpy(out + 2, mask, 4);
    for (size_t i = 0; i < plen; i++) {
        out[6 + i] = payload[i] ^ mask[i & 3U];
    }
    ssize_t w;
    do {
        w = send(fd, out, 6U + plen, MSG_NOSIGNAL);
    } while (w < 0 && errno == EINTR);
    if (w == (ssize_t)(6U + plen)) return 0;
    if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return 1;
    return -1;
}

static void ws_schedule_retry(uint32_t now_ms, bool reset_backoff)
{
    if (reset_backoff || s_ws.retry_delay_ms < WS_RETRY_MIN_MS) {
        s_ws.retry_delay_ms = WS_RETRY_MIN_MS;
    }
    s_ws.next_retry_ms = now_ms + s_ws.retry_delay_ms;
    uint32_t next_d = s_ws.retry_delay_ms * 2U;
    if (next_d > WS_RETRY_MAX_MS) next_d = WS_RETRY_MAX_MS;
    s_ws.retry_delay_ms = next_d;
}

static void ws_close_fd_ex(uint32_t now_ms, bool notify, bool quiet)
{
    if (s_ws.fd >= 0) {
        close(s_ws.fd);
        s_ws.fd = -1;
    }
    bool was_open = (s_ws.state == WS_OPEN);
    s_ws.state = WS_IDLE;
    s_ws.rx_len = 0;
    ws_schedule_retry(now_ms, quiet);
    if (notify || was_open) {
        if (quiet) {
            amp_client_on_ws_close_quiet(now_ms);
        } else {
            amp_client_on_ws_close(now_ms);
        }
    }
}

static void ws_close_fd(uint32_t now_ms, bool notify)
{
    ws_close_fd_ex(now_ms, notify, false);
}

static void ws_start_connect(uint32_t now_ms)
{
    if (!s_ws.enabled) return;
    int fd = ws_open_nb_tcp(s_ws.ip);
    if (fd < 0) {
        ws_schedule_retry(now_ms, false);
        amp_client_on_ws_connect_fail(now_ms);
        return;
    }
    s_ws.fd = fd;
    s_ws.state = WS_CONNECTING;
    s_ws.state_ms = now_ms;
    s_ws.rx_len = 0;
}

static void ws_consume_frames(uint32_t now_ms)
{
    while (s_ws.state == WS_OPEN && s_ws.fd >= 0 && s_ws.rx_len >= 2U) {
        uint8_t b0 = s_ws.rx[0];
        uint8_t b1 = s_ws.rx[1];
        uint8_t opcode = b0 & 0x0FU;
        bool masked = (b1 & 0x80U) != 0U;
        size_t plen = (size_t)(b1 & 0x7FU);
        size_t hdr = 2U;

        if (plen == 126U) {
            if (s_ws.rx_len < 4U) return;
            plen = ((size_t)s_ws.rx[2] << 8) | (size_t)s_ws.rx[3];
            hdr = 4U;
        } else if (plen == 127U) {
            ws_close_fd(now_ms, true);
            return;
        }
        if (masked) hdr += 4U;
        if (hdr + plen > WS_RX_BUF_SZ) {
            ws_close_fd(now_ms, true);
            return;
        }
        if (s_ws.rx_len < hdr + plen) return;

        s_ws.last_rx_ms = now_ms;
        s_ws.retry_delay_ms = WS_RETRY_MIN_MS;

        if (opcode == 0x02U) { /* Binary frame */
            amp_client_on_ws_frame(s_ws.rx + hdr, plen, now_ms);
        } else if (opcode == 0x08U) { /* Close */
            ws_close_fd(now_ms, true);
            return;
        } else if (opcode == 0x09U) { /* Ping -> RFC 6455 Pong echoing payload */
            size_t echo_len = (plen <= 125U) ? plen : 0U;
            (void)ws_send_masked_frame(s_ws.fd, 0x0AU, s_ws.rx + hdr, echo_len);
            amp_client_on_ws_activity(now_ms);
        } else if (opcode == 0x0AU) { /* Pong */
            amp_client_on_ws_activity(now_ms);
        }

        size_t total = hdr + plen;
        if (total < s_ws.rx_len) {
            memmove(s_ws.rx, s_ws.rx + total, s_ws.rx_len - total);
        }
        s_ws.rx_len -= total;
    }
}

static void wake_close(void)
{
    if (s_wake.fd >= 0) {
        close(s_wake.fd);
        s_wake.fd = -1;
    }
    s_wake.state = WAKE_IDLE;
    s_wake.rx_len = 0;
}

static void wake_poll(uint32_t now_ms)
{
    if (s_wake.state == WAKE_IDLE) return;
    const char *wip = wake_resolve_ip();
    if (!wip || s_wake.fd < 0) {
        wake_close();
        return;
    }

    if (s_wake.state == WAKE_CONNECTING) {
        int ready = ws_poll_connect_ready(s_wake.fd);
        if (ready > 0) {
            if (ws_send_upgrade_req(s_wake.fd, wip, "/ws/screen")) {
                s_wake.state = WAKE_HANDSHAKE;
                s_wake.state_ms = now_ms;
                s_wake.rx_len = 0;
            } else {
                wake_close();
            }
        } else if (ready < 0 || (now_ms - s_wake.state_ms) >= WS_CONNECT_TMO_MS) {
            wake_close();
        }
        return;
    }

    if (s_wake.state == WAKE_HANDSHAKE) {
        ssize_t n = recv(s_wake.fd, s_wake.rx + s_wake.rx_len,
                         sizeof(s_wake.rx) - s_wake.rx_len, 0);
        if (n > 0) {
            s_wake.rx_len += (size_t)n;
            int hs = ws_scan_handshake_101(s_wake.rx, &s_wake.rx_len);
            if (hs > 0) {
                s_wake.state = WAKE_DELAY_DOWN;
                s_wake.state_ms = now_ms;
                s_wake.rx_len = 0;
            } else if (hs < 0 || s_wake.rx_len >= sizeof(s_wake.rx)) {
                wake_close();
            }
        } else if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
            wake_close();
        } else if ((now_ms - s_wake.state_ms) >= WS_CONNECT_TMO_MS) {
            wake_close();
        }
        return;
    }

    /* Non-blockingly drain any incoming screen tiles/JSON while waiting */
    for (int iter = 0; iter < 4; iter++) {
        ssize_t n = recv(s_wake.fd, s_wake.rx, sizeof(s_wake.rx), 0);
        if (n > 0) continue;
        if (n < 0 && errno == EINTR) continue;
        if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
            wake_close();
            return;
        }
        break;
    }

    if (s_wake.state == WAKE_DELAY_DOWN) {
        if ((now_ms - s_wake.state_ms) >= WAKE_DELAY_DOWN_MS) {
            static const char k_td[] = "touch:d:240:160";
            if (ws_send_masked_frame(s_wake.fd, 0x01U, (const uint8_t *)k_td, sizeof(k_td) - 1U) == 0) {
                s_wake.state = WAKE_DELAY_UP;
                s_wake.state_ms = now_ms;
            } else {
                wake_close();
            }
        }
    } else if (s_wake.state == WAKE_DELAY_UP) {
        if ((now_ms - s_wake.state_ms) >= WAKE_DELAY_UP_MS) {
            static const char k_tu[] = "touch:u:240:160";
            if (ws_send_masked_frame(s_wake.fd, 0x01U, (const uint8_t *)k_tu, sizeof(k_tu) - 1U) == 0) {
                s_wake.state = WAKE_DELAY_CLOSE;
                s_wake.state_ms = now_ms;
            } else {
                wake_close();
            }
        }
    } else if (s_wake.state == WAKE_DELAY_CLOSE) {
        if ((now_ms - s_wake.state_ms) >= WAKE_DELAY_CLS_MS) {
            (void)ws_send_masked_frame(s_wake.fd, 0x08U, NULL, 0U);
            wake_close();
        }
    }
}

void sim_amp_ws_init(void)
{
    memset(&s_ws, 0, sizeof(s_ws));
    s_ws.fd = -1;
    s_ws.retry_delay_ms = WS_RETRY_MIN_MS;
    memset(&s_wake, 0, sizeof(s_wake));
    s_wake.fd = -1;
}

void sim_amp_ws_configure(bool enabled, const char *ip)
{
    const char *safe_ip = ip ? ip : "";
    bool was_enabled = s_ws.enabled;
    bool ip_changed  = (strcmp(s_ws.ip, safe_ip) != 0);
    s_ws.enabled = enabled;
    snprintf(s_ws.ip, sizeof(s_ws.ip), "%s", safe_ip);
    if (!was_enabled && !enabled) {
        return;
    }
    if ((was_enabled != enabled) || ip_changed) {
        if (!s_wake.enabled) {
            wake_close();
        }
        s_ws.retry_delay_ms = WS_RETRY_MIN_MS;
        ws_close_fd_ex(s_ws.last_now_ms, true, !enabled);
        s_ws.retry_delay_ms = WS_RETRY_MIN_MS;
        s_ws.next_retry_ms = s_ws.last_now_ms;
    }
}

void sim_amp_ws_set_wake_target(bool enabled, const char *ip)
{
    const char *safe_ip = (ip && ip[0]) ? ip : "";
    bool eff_en = enabled && (safe_ip[0] != '\0');
    bool changed = (s_wake.enabled != eff_en) || (strcmp(s_wake.ip, safe_ip) != 0);
    s_wake.enabled = eff_en;
    snprintf(s_wake.ip, sizeof(s_wake.ip), "%s", safe_ip);
    if (changed && (!eff_en || !s_ws.enabled)) {
        wake_close();
    }
}

void sim_amp_ws_poll(uint32_t now_ms)
{
    s_ws.last_now_ms = now_ms;
    wake_poll(now_ms);
    if (!s_ws.enabled) {
        if (s_ws.fd >= 0) ws_close_fd_ex(now_ms, true, true);
        return;
    }

    if (s_ws.state == WS_IDLE) {
        if ((int32_t)(now_ms - s_ws.next_retry_ms) >= 0) {
            ws_start_connect(now_ms);
        }
        return;
    }

    if (s_ws.state == WS_CONNECTING) {
        int ready = ws_poll_connect_ready(s_ws.fd);
        if (ready > 0) {
            if (ws_send_upgrade_req(s_ws.fd, s_ws.ip, "/ws")) {
                s_ws.state = WS_HANDSHAKE;
                s_ws.state_ms = now_ms;
            } else {
                ws_close_fd(now_ms, false);
                amp_client_on_ws_connect_fail(now_ms);
            }
        } else if (ready < 0 || (now_ms - s_ws.state_ms) >= WS_CONNECT_TMO_MS) {
            ws_close_fd(now_ms, false);
            amp_client_on_ws_connect_fail(now_ms);
        }
        return;
    }

    bool got_rx = false;
    for (int iter = 0; iter < 16 && s_ws.fd >= 0; iter++) {
        if (s_ws.rx_len >= WS_RX_BUF_SZ) break;
        ssize_t n = recv(s_ws.fd, s_ws.rx + s_ws.rx_len, WS_RX_BUF_SZ - s_ws.rx_len, 0);
        if (n > 0) {
            got_rx = true;
            s_ws.rx_len += (size_t)n;
            if (s_ws.state == WS_HANDSHAKE) {
                int hs = ws_scan_handshake_101(s_ws.rx, &s_ws.rx_len);
                if (hs < 0) {
                    ws_close_fd(now_ms, false);
                    amp_client_on_ws_connect_fail(now_ms);
                    return;
                }
                if (hs > 0) {
                    s_ws.state = WS_OPEN;
                    s_ws.last_rx_ms = now_ms;
                    s_ws.last_ping_ms = now_ms;
                    printf("[AMP WS] Connected to ws://%s/ws\n", s_ws.ip);
                    fflush(stdout);
                    amp_client_on_ws_open(now_ms);
                    ws_consume_frames(now_ms);
                }
            } else if (s_ws.state == WS_OPEN) {
                ws_consume_frames(now_ms);
            }
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
            bool was_hs = (s_ws.state == WS_HANDSHAKE);
            ws_close_fd(now_ms, true);
            if (was_hs) {
                amp_client_on_ws_connect_fail(now_ms);
            }
            return;
        } else {
            break;
        }
    }
    if (got_rx && s_ws.fd >= 0) {
        ws_arm_quickack(s_ws.fd);
    }

    if (s_ws.state == WS_HANDSHAKE && (now_ms - s_ws.state_ms) >= WS_CONNECT_TMO_MS) {
        ws_close_fd(now_ms, false);
        amp_client_on_ws_connect_fail(now_ms);
    } else if (s_ws.state == WS_OPEN &&
               (now_ms - s_ws.last_rx_ms) >= WS_PING_IDLE_MS &&
               (now_ms - s_ws.last_ping_ms) >= WS_PING_INTERVAL_MS) {
        static const uint8_t k_ka[4] = { 'S', 'L', 'K', 'A' };
        s_ws.last_ping_ms = now_ms;
        if (ws_send_masked_frame(s_ws.fd, 0x09U, k_ka, sizeof(k_ka)) < 0) {
            ws_close_fd(now_ms, true);
        }
    }
}

int sim_amp_ws_send_bin(const uint8_t *data, size_t len, void *ctx)
{
    (void)ctx;
    if (s_ws.fd < 0 || s_ws.state != WS_OPEN || len > 125U) return -1;
    return (ws_send_masked_frame(s_ws.fd, 0x02U, data, len) == 0) ? 0 : -1;
}

bool sim_amp_ws_wake_screen(void *ctx)
{
    (void)ctx;
    const char *wip = wake_resolve_ip();
    if (!wip || s_wake.state != WAKE_IDLE) {
        return false;
    }

    int fd = ws_open_nb_tcp(wip);
    if (fd < 0) return false;

    s_wake.fd = fd;
    s_wake.state = WAKE_CONNECTING;
    s_wake.state_ms = s_ws.last_now_ms;
    s_wake.rx_len = 0;
    printf("[AMP WS] Waking screen via ws://%s/ws/screen\n", wip);
    fflush(stdout);
    return true;
}

void sim_amp_ws_force_close(void *ctx)
{
    (void)ctx;
    printf("[AMP WS] Watchdog timeout - closing stale socket for reconnect\n");
    fflush(stdout);
    ws_close_fd(s_ws.last_now_ms, true);
}

