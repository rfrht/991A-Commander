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
    int             fd;
    ws_wake_state_t state;
    uint32_t        state_ms;
    uint8_t         rx[512];
    size_t          rx_len;
} s_wake;

static void ws_set_sock_opts(int fd)
{
    int one = 1;
    (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    (void)setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
}

static int ws_send_ctrl_frame(int fd, uint8_t opcode, const uint8_t *payload, size_t plen)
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
    if (!s_ws.enabled || s_ws.ip[0] == '\0') return;

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(80);
    if (inet_pton(AF_INET, s_ws.ip, &addr.sin_addr) != 1) {
        ws_schedule_retry(now_ms, false);
        return;
    }

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        ws_schedule_retry(now_ms, false);
        return;
    }

    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    ws_set_sock_opts(fd);

    int rc = connect(fd, (struct sockaddr *)&addr, sizeof(addr));
    if (rc < 0 && errno != EINPROGRESS) {
        close(fd);
        ws_schedule_retry(now_ms, false);
        return;
    }

    s_ws.fd = fd;
    s_ws.state = WS_CONNECTING;
    s_ws.state_ms = now_ms;
    s_ws.rx_len = 0;
}

static void ws_send_handshake(uint32_t now_ms)
{
    char req[256];
    int n = snprintf(req, sizeof(req),
        "GET /ws HTTP/1.1\r\n"
        "Host: %s\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
        "Sec-WebSocket-Version: 13\r\n\r\n",
        s_ws.ip);
    ssize_t w = send(s_ws.fd, req, (size_t)n, MSG_NOSIGNAL);
    if (w != (ssize_t)n) {
        ws_close_fd(now_ms, false);
        return;
    }
    s_ws.state = WS_HANDSHAKE;
    s_ws.state_ms = now_ms;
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
            (void)ws_send_ctrl_frame(s_ws.fd, 0x0AU, s_ws.rx + hdr, echo_len);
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

static bool wake_send_text(const char *msg)
{
    if (s_wake.fd < 0 || !msg) return false;
    size_t len = strlen(msg);
    if (len > 125U) return false;

    uint8_t mask[4] = { 0x3AU, 0xC5U, 0x6EU, 0x91U };
    uint8_t out[132];
    out[0] = 0x81U; /* FIN + Text */
    out[1] = (uint8_t)(0x80U | (len & 0x7FU));
    memcpy(out + 2, mask, 4);
    for (size_t i = 0; i < len; i++) {
        out[6 + i] = ((uint8_t)msg[i]) ^ mask[i & 3U];
    }
    ssize_t w = send(s_wake.fd, out, 6U + len, MSG_NOSIGNAL);
    return (w == (ssize_t)(6U + len));
}

static void wake_poll(uint32_t now_ms)
{
    if (s_wake.state == WAKE_IDLE) return;
    if (!s_ws.enabled || s_wake.fd < 0) {
        wake_close();
        return;
    }

    if (s_wake.state == WAKE_CONNECTING) {
        struct timeval tv = { 0, 0 };
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(s_wake.fd, &wfds);
        int r = select(s_wake.fd + 1, NULL, &wfds, NULL, &tv);
        if (r > 0) {
            int err = 0;
            socklen_t elen = sizeof(err);
            if (getsockopt(s_wake.fd, SOL_SOCKET, SO_ERROR, &err, &elen) == 0 && err == 0) {
                char req[256];
                int n = snprintf(req, sizeof(req),
                    "GET /ws/screen HTTP/1.1\r\n"
                    "Host: %s\r\n"
                    "Upgrade: websocket\r\n"
                    "Connection: Upgrade\r\n"
                    "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
                    "Sec-WebSocket-Version: 13\r\n\r\n",
                    s_ws.ip);
                if (n > 0 && send(s_wake.fd, req, (size_t)n, MSG_NOSIGNAL) == (ssize_t)n) {
                    s_wake.state = WAKE_HANDSHAKE;
                    s_wake.state_ms = now_ms;
                    s_wake.rx_len = 0;
                } else {
                    wake_close();
                }
            } else {
                wake_close();
            }
        } else if ((now_ms - s_wake.state_ms) >= WS_CONNECT_TMO_MS) {
            wake_close();
        }
        return;
    }

    if (s_wake.state == WAKE_HANDSHAKE) {
        ssize_t n = recv(s_wake.fd, s_wake.rx + s_wake.rx_len,
                         sizeof(s_wake.rx) - s_wake.rx_len, 0);
        if (n > 0) {
            s_wake.rx_len += (size_t)n;
            for (size_t i = 0; i + 3 < s_wake.rx_len; i++) {
                if (s_wake.rx[i] == '\r' && s_wake.rx[i + 1] == '\n' &&
                    s_wake.rx[i + 2] == '\r' && s_wake.rx[i + 3] == '\n') {
                    size_t hdr_len = i + 4;
                    if (hdr_len >= 12 && memcmp(s_wake.rx, "HTTP/1.1 101", 12) == 0) {
                        s_wake.state = WAKE_DELAY_DOWN;
                        s_wake.state_ms = now_ms;
                        s_wake.rx_len = 0;
                    } else {
                        wake_close();
                    }
                    return;
                }
            }
            if (s_wake.rx_len >= sizeof(s_wake.rx)) {
                wake_close();
            }
        } else if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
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
        if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
            wake_close();
            return;
        }
        break;
    }

    if (s_wake.state == WAKE_DELAY_DOWN) {
        if ((now_ms - s_wake.state_ms) >= WAKE_DELAY_DOWN_MS) {
            if (wake_send_text("touch:d:240:160")) {
                s_wake.state = WAKE_DELAY_UP;
                s_wake.state_ms = now_ms;
            } else {
                wake_close();
            }
        }
    } else if (s_wake.state == WAKE_DELAY_UP) {
        if ((now_ms - s_wake.state_ms) >= WAKE_DELAY_UP_MS) {
            if (wake_send_text("touch:u:240:160")) {
                s_wake.state = WAKE_DELAY_CLOSE;
                s_wake.state_ms = now_ms;
            } else {
                wake_close();
            }
        }
    } else if (s_wake.state == WAKE_DELAY_CLOSE) {
        if ((now_ms - s_wake.state_ms) >= WAKE_DELAY_CLS_MS) {
            uint8_t cls[6] = { 0x88U, 0x80U, 0, 0, 0, 0 };
            (void)send(s_wake.fd, cls, sizeof(cls), MSG_NOSIGNAL);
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
    bool changed = (s_ws.enabled != enabled) || (strcmp(s_ws.ip, safe_ip) != 0);
    s_ws.enabled = enabled;
    snprintf(s_ws.ip, sizeof(s_ws.ip), "%s", safe_ip);
    if (changed) {
        wake_close();
        s_ws.retry_delay_ms = WS_RETRY_MIN_MS;
        ws_close_fd_ex(s_ws.last_now_ms, true, !enabled);
        s_ws.retry_delay_ms = WS_RETRY_MIN_MS;
        s_ws.next_retry_ms = s_ws.last_now_ms;
    }
}

void sim_amp_ws_poll(uint32_t now_ms)
{
    s_ws.last_now_ms = now_ms;
    if (!s_ws.enabled) {
        wake_close();
        if (s_ws.fd >= 0) ws_close_fd_ex(now_ms, true, true);
        return;
    }

    wake_poll(now_ms);

    if (s_ws.state == WS_IDLE) {
        if ((int32_t)(now_ms - s_ws.next_retry_ms) >= 0) {
            ws_start_connect(now_ms);
        }
        return;
    }

    if (s_ws.state == WS_CONNECTING) {
        struct timeval tv = { 0, 0 };
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(s_ws.fd, &wfds);
        int r = select(s_ws.fd + 1, NULL, &wfds, NULL, &tv);
        if (r > 0) {
            int err = 0;
            socklen_t elen = sizeof(err);
            if (getsockopt(s_ws.fd, SOL_SOCKET, SO_ERROR, &err, &elen) == 0 && err == 0) {
                ws_send_handshake(now_ms);
            } else {
                ws_close_fd(now_ms, false);
            }
        } else if ((now_ms - s_ws.state_ms) >= WS_CONNECT_TMO_MS) {
            ws_close_fd(now_ms, false);
        }
        return;
    }

    for (int iter = 0; iter < 8 && s_ws.fd >= 0; iter++) {
        if (s_ws.rx_len >= WS_RX_BUF_SZ) break;
        ssize_t n = recv(s_ws.fd, s_ws.rx + s_ws.rx_len, WS_RX_BUF_SZ - s_ws.rx_len, 0);
        if (n > 0) {
            s_ws.rx_len += (size_t)n;
            if (s_ws.state == WS_HANDSHAKE) {
                for (size_t i = 0; i + 3 < s_ws.rx_len; i++) {
                    if (s_ws.rx[i] == '\r' && s_ws.rx[i + 1] == '\n' &&
                        s_ws.rx[i + 2] == '\r' && s_ws.rx[i + 3] == '\n') {
                        size_t hdr_len = i + 4;
                        bool ok = (hdr_len >= 12 && memcmp(s_ws.rx, "HTTP/1.1 101", 12) == 0);
                        if (!ok) {
                            ws_close_fd(now_ms, false);
                            return;
                        }
                        if (hdr_len < s_ws.rx_len) {
                            memmove(s_ws.rx, s_ws.rx + hdr_len, s_ws.rx_len - hdr_len);
                        }
                        s_ws.rx_len -= hdr_len;
                        s_ws.state = WS_OPEN;
                        s_ws.last_rx_ms = now_ms;
                        s_ws.last_ping_ms = now_ms;
                        printf("[AMP WS] Connected to ws://%s/ws\n", s_ws.ip);
                        fflush(stdout);
                        amp_client_on_ws_open(now_ms);
                        ws_consume_frames(now_ms);
                        break;
                    }
                }
            } else if (s_ws.state == WS_OPEN) {
                ws_consume_frames(now_ms);
            }
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
            ws_close_fd(now_ms, true);
            return;
        } else {
            break;
        }
    }

    if (s_ws.state == WS_HANDSHAKE && (now_ms - s_ws.state_ms) >= WS_CONNECT_TMO_MS) {
        ws_close_fd(now_ms, false);
    } else if (s_ws.state == WS_OPEN &&
               (now_ms - s_ws.last_rx_ms) >= WS_PING_IDLE_MS &&
               (now_ms - s_ws.last_ping_ms) >= WS_PING_INTERVAL_MS) {
        static const uint8_t k_ka[4] = { 'S', 'L', 'K', 'A' };
        s_ws.last_ping_ms = now_ms;
        if (ws_send_ctrl_frame(s_ws.fd, 0x09U, k_ka, sizeof(k_ka)) < 0) {
            ws_close_fd(now_ms, true);
        }
    }
}

int sim_amp_ws_send_bin(const uint8_t *data, size_t len, void *ctx)
{
    (void)ctx;
    if (s_ws.fd < 0 || s_ws.state != WS_OPEN || len > 125U) return -1;

    uint8_t mask[4] = { 0x5AU, 0xA5U, 0x3CU, 0xC3U };
    uint8_t out[132];
    out[0] = 0x82U; /* FIN + Binary */
    out[1] = (uint8_t)(0x80U | (len & 0x7FU));
    memcpy(out + 2, mask, 4);
    for (size_t i = 0; i < len; i++) {
        out[6 + i] = data[i] ^ mask[i & 3U];
    }
    ssize_t w;
    do {
        w = send(s_ws.fd, out, 6U + len, MSG_NOSIGNAL);
    } while (w < 0 && errno == EINTR);
    return (w == (ssize_t)(6U + len)) ? 0 : -1;
}

bool sim_amp_ws_wake_screen(void *ctx)
{
    (void)ctx;
    if (!s_ws.enabled || s_ws.ip[0] == '\0' || s_wake.state != WAKE_IDLE) {
        return false;
    }

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(80);
    if (inet_pton(AF_INET, s_ws.ip, &addr.sin_addr) != 1) {
        return false;
    }

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;

    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    ws_set_sock_opts(fd);

    int rc = connect(fd, (struct sockaddr *)&addr, sizeof(addr));
    if (rc < 0 && errno != EINPROGRESS) {
        close(fd);
        return false;
    }

    s_wake.fd = fd;
    s_wake.state = WAKE_CONNECTING;
    s_wake.state_ms = s_ws.last_now_ms;
    s_wake.rx_len = 0;
    printf("[AMP WS] Waking screen via ws://%s/ws/screen\n", s_ws.ip);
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

