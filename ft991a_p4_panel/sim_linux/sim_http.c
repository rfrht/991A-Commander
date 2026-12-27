#define _DEFAULT_SOURCE
#include "sim_http.h"
#include "panel_json.h"
#include "web_ui_html.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define SIM_HTTP_INIT_CAP 32768U
#define SIM_HTTP_MAX_CAP  262144U /* 256 KB for large multi-bank decks */

static int s_listen_fd = -1;
static int s_client_fd = -1;
static uint16_t s_port = 8080;
static char *s_req_buf = NULL;
static size_t s_req_cap = 0;
static size_t s_req_len = 0;
static const char *s_json_path = "buttons.json";

static bool ensure_req_cap(size_t need)
{
    if (need <= s_req_cap && s_req_buf) return true;
    if (need > SIM_HTTP_MAX_CAP) return false;
    size_t next_cap = (s_req_cap > 0) ? s_req_cap : SIM_HTTP_INIT_CAP;
    while (next_cap < need) next_cap *= 2;
    if (next_cap > SIM_HTTP_MAX_CAP) next_cap = SIM_HTTP_MAX_CAP;
    char *nb = (char *)realloc(s_req_buf, next_cap);
    if (!nb) return false;
    s_req_buf = nb;
    s_req_cap = next_cap;
    return true;
}

static void set_nonblock(int fd)
{
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
}

static void send_all(int fd, const char *data, size_t len)
{
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = send(fd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n > 0) {
            sent += (size_t)n;
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            usleep(1000);
        } else {
            break;
        }
    }
}

static void send_http_response(int fd, const char *status, const char *ctype, const char *body)
{
    size_t blen = body ? strlen(body) : 0;
    char hdr[256];
    int hlen = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 %s\r\n"
        "Content-Type: %s\r\n"
        "Content-Length: %zu\r\n"
        "Connection: close\r\n\r\n",
        status, ctype, blen);
    send_all(fd, hdr, (size_t)hlen);
    if (blen > 0) {
        send_all(fd, body, blen);
    }
}

static int open_listen_socket(void)
{
    if (s_listen_fd >= 0) return 0;

    s_listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (s_listen_fd < 0) {
        perror("socket");
        return -1;
    }

    int opt = 1;
    setsockopt(s_listen_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    set_nonblock(s_listen_fd);

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(s_port);

    if (bind(s_listen_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind http");
        close(s_listen_fd);
        s_listen_fd = -1;
        return -1;
    }

    if (listen(s_listen_fd, 4) < 0) {
        perror("listen http");
        close(s_listen_fd);
        s_listen_fd = -1;
        return -1;
    }

    printf("Web Configurator listening at http://localhost:%u (backed by %s)\n",
           (unsigned)s_port, s_json_path);
    return 0;
}

int sim_http_init(uint16_t port, const char *json_path)
{
    s_port = port;
    if (json_path) s_json_path = json_path;
    return open_listen_socket();
}

int sim_http_get_poll_fds(int *out_fds, int max_fds)
{
    if (!out_fds || max_fds <= 0) return 0;
    int cnt = 0;
    if (s_listen_fd >= 0 && cnt < max_fds) out_fds[cnt++] = s_listen_fd;
    if (s_client_fd >= 0 && cnt < max_fds) out_fds[cnt++] = s_client_fd;
    return cnt;
}

void sim_http_set_enabled(bool enable)
{
    if (enable) {
        open_listen_socket();
    } else {
        if (s_client_fd >= 0) {
            close(s_client_fd);
            s_client_fd = -1;
        }
        if (s_listen_fd >= 0) {
            close(s_listen_fd);
            s_listen_fd = -1;
            printf("Web Configurator stopped\n");
        }
        s_req_len = 0;
    }
}

bool sim_http_poll(void)
{
    if (s_listen_fd < 0) return false;

    if (s_client_fd < 0) {
        s_client_fd = accept(s_listen_fd, NULL, NULL);
        if (s_client_fd < 0) return false;
        set_nonblock(s_client_fd);
        s_req_len = 0;
    }

    if (!ensure_req_cap(s_req_len + 4096U)) {
        send_http_response(s_client_fd, "413 Payload Too Large", "application/json", "{\"ok\":false}");
        close(s_client_fd);
        s_client_fd = -1;
        s_req_len = 0;
        return false;
    }

    ssize_t n = recv(s_client_fd, s_req_buf + s_req_len,
                     s_req_cap - 1 - s_req_len, 0);
    if (n > 0) {
        s_req_len += (size_t)n;
        s_req_buf[s_req_len] = '\0';
    } else if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
        close(s_client_fd);
        s_client_fd = -1;
        s_req_len = 0;
        return false;
    }

    if (s_req_len == 0) return false;

    char *hdr_end = strstr(s_req_buf, "\r\n\r\n");
    if (!hdr_end) return false;

    size_t hdr_bytes = (size_t)(hdr_end - s_req_buf) + 4;
    size_t content_len = 0;
    const char *cl = strstr(s_req_buf, "Content-Length:");
    if (!cl) cl = strstr(s_req_buf, "content-length:");
    if (cl && cl < hdr_end) {
        content_len = (size_t)strtoul(cl + 15, NULL, 10);
    }

    if (!ensure_req_cap(hdr_bytes + content_len + 1)) {
        send_http_response(s_client_fd, "413 Payload Too Large", "application/json", "{\"ok\":false}");
        close(s_client_fd);
        s_client_fd = -1;
        s_req_len = 0;
        return false;
    }

    if (s_req_len < hdr_bytes + content_len) {
        return false;
    }

    bool reloaded = false;
    const char *body = s_req_buf + hdr_bytes;

    if (strncmp(s_req_buf, "GET /api/config", 15) == 0) {
        char *json = panel_json_serialize_state(true);
        send_http_response(s_client_fd, "200 OK", "application/json", json ? json : "{}");
        free(json);
    } else if (strncmp(s_req_buf, "POST /api/config", 16) == 0) {
        if (panel_json_apply_config(body)) {
            panel_json_save_file(s_json_path);
            send_http_response(s_client_fd, "200 OK", "application/json", "{\"ok\":true}");
            reloaded = true;
        } else {
            send_http_response(s_client_fd, "400 Bad Request", "application/json", "{\"ok\":false}");
        }
    } else {
        send_http_response(s_client_fd, "200 OK", "text/html; charset=utf-8", k_web_ui_html);
    }

    close(s_client_fd);
    s_client_fd = -1;
    s_req_len = 0;
    return reloaded;
}
