#define _DEFAULT_SOURCE
#include "sim_amp_serial.h"
#include "amp_client.h"
#include "wire_le.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#define AMP_SER_RX_BUF_SZ   4096U
#define AMP_SER_MAX_PLEN    2048U
#define AMP_SER_RETRY_MIN   500U
#define AMP_SER_RETRY_MAX   2000U

#define SL_MAGIC0           0x53U
#define SL_MAGIC1           0x4CU
#define SL_VERSION          0x02U
#define SL_HDR_SIZE         8U
#define SL_CRC_SIZE         2U

static struct {
    bool     enabled;
    char     dev[128];
    int      fd;
    uint32_t last_now_ms;
    uint32_t retry_delay_ms;
    uint32_t next_retry_ms;
    uint8_t  rx[AMP_SER_RX_BUF_SZ];
    size_t   rx_len;
} s_ser;

static uint16_t ser_crc16(const uint8_t *buf, size_t len)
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

static bool ser_tail_nul_ok(uint8_t type)
{
    return (type == 2U || type == 3U || type == 10U || type == 11U || type == 12U);
}

static void ser_schedule_retry(uint32_t now_ms, bool reset_backoff)
{
    if (reset_backoff || s_ser.retry_delay_ms < AMP_SER_RETRY_MIN) {
        s_ser.retry_delay_ms = AMP_SER_RETRY_MIN;
    }
    s_ser.next_retry_ms = now_ms + s_ser.retry_delay_ms;
    uint32_t next_d = s_ser.retry_delay_ms * 2U;
    if (next_d > AMP_SER_RETRY_MAX) next_d = AMP_SER_RETRY_MAX;
    s_ser.retry_delay_ms = next_d;
}

static void ser_close_fd_ex(uint32_t now_ms, bool notify, bool quiet)
{
    bool was_open = (s_ser.fd >= 0);
    if (s_ser.fd >= 0) {
        close(s_ser.fd);
        s_ser.fd = -1;
    }
    s_ser.rx_len = 0;
    ser_schedule_retry(now_ms, quiet);
    if (notify || was_open) {
        if (quiet) {
            amp_client_on_ws_close_quiet(now_ms);
        } else {
            amp_client_on_ws_close(now_ms);
        }
    }
}

static int open_amp_serial_115200(const char *dev)
{
    if (!dev || dev[0] == '\0') return -1;

    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        return -1;
    }

    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(fd, &tty) != 0) {
        close(fd);
        return -1;
    }

    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);

    /* Clear HUPCL so closing the port never toggles DTR/RTS and resets the ESP32 */
    tty.c_cflag = (tty.c_cflag & ~(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS | HUPCL))
                  | CS8 | CLOCAL | CREAD;
    tty.c_iflag = 0;
    tty.c_lflag = 0;
    tty.c_oflag = 0;
    /* VMIN=1 with O_NONBLOCK ensures empty-buffer read() returns EAGAIN, not 0 */
    tty.c_cc[VMIN]  = 1;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        close(fd);
        return -1;
    }
    (void)tcflush(fd, TCIOFLUSH);
    return fd;
}

static void ser_try_open(uint32_t now_ms)
{
    if (!s_ser.enabled || s_ser.fd >= 0) return;
    int fd = open_amp_serial_115200(s_ser.dev);
    if (fd < 0) {
        ser_schedule_retry(now_ms, false);
        amp_client_on_ws_connect_fail(now_ms);
        return;
    }
    s_ser.fd = fd;
    s_ser.rx_len = 0;
    printf("[AMP SER] Opened %s @ 115200 8N1\n", s_ser.dev);
    fflush(stdout);
    amp_client_on_ws_open(now_ms);
}

static void ser_consume_frames(uint32_t now_ms)
{
    while (s_ser.fd >= 0 && s_ser.rx_len >= (SL_HDR_SIZE + SL_CRC_SIZE)) {
        size_t pos = 0;
        bool found = false;
        while (pos + 2U < s_ser.rx_len) {
            if (s_ser.rx[pos] == SL_MAGIC0 &&
                s_ser.rx[pos + 1U] == SL_MAGIC1 &&
                s_ser.rx[pos + 2U] == SL_VERSION) {
                found = true;
                break;
            }
            pos++;
        }
        if (!found) {
            /* Keep up to 2 trailing bytes in case a header straddles reads */
            size_t keep = (s_ser.rx_len >= 2U) ? 2U : s_ser.rx_len;
            if (keep > 0U && keep < s_ser.rx_len) {
                memmove(s_ser.rx, s_ser.rx + (s_ser.rx_len - keep), keep);
            }
            s_ser.rx_len = keep;
            return;
        }
        if (pos > 0U) {
            memmove(s_ser.rx, s_ser.rx + pos, s_ser.rx_len - pos);
            s_ser.rx_len -= pos;
        }
        if (s_ser.rx_len < (SL_HDR_SIZE + SL_CRC_SIZE)) {
            return;
        }

        uint8_t  type  = s_ser.rx[3];
        uint16_t plen  = wire_rd_u16(s_ser.rx + 6);
        size_t   total = (size_t)SL_HDR_SIZE + (size_t)plen + (size_t)SL_CRC_SIZE;
        if (plen > AMP_SER_MAX_PLEN || total > AMP_SER_RX_BUF_SZ) {
            memmove(s_ser.rx, s_ser.rx + 1U, s_ser.rx_len - 1U);
            s_ser.rx_len -= 1U;
            continue;
        }
        if (s_ser.rx_len < total) {
            return;
        }

        uint16_t exp_crc = wire_rd_u16(s_ser.rx + SL_HDR_SIZE + plen);
        uint16_t act_crc = ser_crc16(s_ser.rx, SL_HDR_SIZE + (size_t)plen);
        bool crc_ok = (act_crc == exp_crc) ||
                      (ser_tail_nul_ok(type) &&
                       s_ser.rx[SL_HDR_SIZE + plen] == (uint8_t)(act_crc & 0xFFU) &&
                       s_ser.rx[SL_HDR_SIZE + plen + 1U] == 0U);
        if (!crc_ok) {
            memmove(s_ser.rx, s_ser.rx + 1U, s_ser.rx_len - 1U);
            s_ser.rx_len -= 1U;
            continue;
        }

        s_ser.retry_delay_ms = AMP_SER_RETRY_MIN;
        amp_client_on_ws_frame(s_ser.rx, total, now_ms);
        if (s_ser.fd < 0) {
            return;
        }
        if (total < s_ser.rx_len) {
            memmove(s_ser.rx, s_ser.rx + total, s_ser.rx_len - total);
        }
        s_ser.rx_len -= total;
    }
}

void sim_amp_serial_init(void)
{
    memset(&s_ser, 0, sizeof(s_ser));
    s_ser.fd = -1;
    s_ser.retry_delay_ms = AMP_SER_RETRY_MIN;
}

void sim_amp_serial_configure(bool enabled, const char *dev_path)
{
    const char *safe_dev = (dev_path && dev_path[0]) ? dev_path : "";
    bool was_enabled = s_ser.enabled;
    bool dev_changed = (strcmp(s_ser.dev, safe_dev) != 0);
    s_ser.enabled = enabled;
    snprintf(s_ser.dev, sizeof(s_ser.dev), "%s", safe_dev);
    if (!was_enabled && !enabled) {
        return;
    }
    if ((was_enabled != enabled) || dev_changed) {
        s_ser.retry_delay_ms = AMP_SER_RETRY_MIN;
        ser_close_fd_ex(s_ser.last_now_ms, true, !enabled);
        s_ser.retry_delay_ms = AMP_SER_RETRY_MIN;
        s_ser.next_retry_ms = s_ser.last_now_ms;
    }
}

void sim_amp_serial_poll(uint32_t now_ms)
{
    s_ser.last_now_ms = now_ms;
    if (!s_ser.enabled) {
        if (s_ser.fd >= 0) {
            ser_close_fd_ex(now_ms, true, true);
        }
        return;
    }

    if (s_ser.fd < 0) {
        if ((int32_t)(now_ms - s_ser.next_retry_ms) >= 0) {
            ser_try_open(now_ms);
        }
        return;
    }

    struct pollfd pfd;
    pfd.fd = s_ser.fd;
    pfd.events = POLLIN;
    pfd.revents = 0;
    int pr = poll(&pfd, 1, 0);
    if (pr < 0) {
        if (errno == EINTR) return;
        printf("[AMP SER] Poll error on %s (err=%d)\n", s_ser.dev, errno);
        fflush(stdout);
        ser_close_fd_ex(now_ms, true, false);
        return;
    }
    if (pr == 0) {
        return;
    }
    if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) {
        printf("[AMP SER] Port %s disconnected (revents=0x%x)\n",
               s_ser.dev, (unsigned)pfd.revents);
        fflush(stdout);
        ser_close_fd_ex(now_ms, true, false);
        return;
    }
    if (!(pfd.revents & POLLIN)) {
        return;
    }

    for (int iter = 0; iter < 16 && s_ser.fd >= 0; iter++) {
        if (s_ser.rx_len >= AMP_SER_RX_BUF_SZ) {
            /* Defensive flush if garbage filled the buffer without a valid frame */
            s_ser.rx_len = 0;
        }
        ssize_t n = read(s_ser.fd, s_ser.rx + s_ser.rx_len, AMP_SER_RX_BUF_SZ - s_ser.rx_len);
        if (n > 0) {
            s_ser.rx_len += (size_t)n;
            ser_consume_frames(now_ms);
        } else if (n == 0) {
            /* TTY read() == 0 can occur on empty RX; disconnect only on real hangup/error */
            pfd.fd = s_ser.fd;
            pfd.events = POLLIN;
            pfd.revents = 0;
            if (poll(&pfd, 1, 0) > 0 && (pfd.revents & (POLLHUP | POLLERR | POLLNVAL))) {
                printf("[AMP SER] Port %s disconnected (revents=0x%x)\n",
                       s_ser.dev, (unsigned)pfd.revents);
                fflush(stdout);
                ser_close_fd_ex(now_ms, true, false);
                return;
            }
            break;
        } else if (errno == EINTR) {
            continue;
        } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
        } else {
            printf("[AMP SER] Port %s read error (err=%d)\n", s_ser.dev, errno);
            fflush(stdout);
            ser_close_fd_ex(now_ms, true, false);
            return;
        }
    }
}

int sim_amp_serial_send_raw(const uint8_t *data, size_t len, void *ctx)
{
    (void)ctx;
    if (s_ser.fd < 0 || !data || len == 0U) return -1;

    size_t sent = 0;
    int retries = 0;
    while (sent < len) {
        ssize_t w = write(s_ser.fd, data + sent, len - sent);
        if (w > 0) {
            sent += (size_t)w;
            retries = 0;
            continue;
        }
        if (w < 0 && errno == EINTR) {
            continue;
        }
        if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && ++retries <= 5) {
            fd_set wfds;
            FD_ZERO(&wfds);
            FD_SET(s_ser.fd, &wfds);
            struct timeval tv = { 0, 1000 };
            (void)select(s_ser.fd + 1, NULL, &wfds, NULL, &tv);
            continue;
        }
        return -1;
    }
    return 0;
}

void sim_amp_serial_force_close(void *ctx)
{
    (void)ctx;
    printf("[AMP SER] Watchdog timeout - reopening %s\n", s_ser.dev);
    fflush(stdout);
    ser_close_fd_ex(s_ser.last_now_ms, true, false);
}

int sim_amp_serial_get_fd(void)
{
    return s_ser.fd;
}
