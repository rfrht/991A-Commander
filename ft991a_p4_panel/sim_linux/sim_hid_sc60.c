#define _DEFAULT_SOURCE
#include "sim_hid_sc60.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/hidraw.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#define SC60_VID            0x1395
#define SC60_PID            0x0033
#define SC60_SCAN_MS        3000U
#define SC60_DEBOUNCE_MS    250U
#define SC60_ECHO_GUARD_MS  300U

/* Decoded from 1395:0033 HID descriptor (Usage Page 0x0B Telephony / 0x08 LEDs) */
#define SC60_RPT_TEL_IN     0x08U
#define SC60_BIT_HOOK_SW    0x02U
#define SC60_RPT_LED_OUT    0x09U
#define SC60_BIT_OFFHOOK    0x02U

static struct {
    int                fd;
    sim_hid_phone_cb_t cb;
    bool               tx_led_on;
    bool               last_hook_bit;
    bool               hook_known;
    uint32_t           last_now_ms;
    uint32_t           last_scan_ms;
    uint32_t           last_toggle_ms;
    uint32_t           ignore_echo_until_ms;
} s_hid = { .fd = -1 };

static void sc60_write_led(bool on)
{
    if (s_hid.fd < 0) return;
    /* Output Report ID 0x09: bit 1 (0x02) = Off-Hook green LED */
    uint8_t rep[2] = { SC60_RPT_LED_OUT, on ? SC60_BIT_OFFHOOK : 0x00U };
    (void)write(s_hid.fd, rep, sizeof(rep));
}

static void sc60_try_open(uint32_t now_ms)
{
    if (s_hid.fd >= 0) return;
    s_hid.last_scan_ms = now_ms;

    char path[32];
    for (int i = 0; i < 32; i++) {
        snprintf(path, sizeof(path), "/dev/hidraw%d", i);
        int fd = open(path, O_RDWR | O_NONBLOCK);
        if (fd < 0) {
            continue;
        }

        struct hidraw_devinfo info;
        memset(&info, 0, sizeof(info));
        if (ioctl(fd, HIDIOCGRAWINFO, &info) == 0 &&
            (uint16_t)info.vendor == SC60_VID &&
            (uint16_t)info.product == SC60_PID) {
            s_hid.fd = fd;
            s_hid.hook_known = true;
            s_hid.last_hook_bit = s_hid.tx_led_on;
            printf("[SC60 HID] Connected to %s (VID:PID 1395:0033)\n", path);
            fflush(stdout);
            sc60_write_led(s_hid.tx_led_on);
            s_hid.ignore_echo_until_ms = now_ms + SC60_ECHO_GUARD_MS;
            return;
        }
        close(fd);
    }
}

void sim_hid_sc60_init(sim_hid_phone_cb_t on_phone_toggle)
{
    s_hid.cb = on_phone_toggle;
    s_hid.fd = -1;
    s_hid.tx_led_on = false;
    s_hid.last_hook_bit = false;
    s_hid.hook_known = false;
    s_hid.last_now_ms = 0;
    s_hid.last_toggle_ms = 0;
    s_hid.ignore_echo_until_ms = 0;
    sc60_try_open(0);
}

void sim_hid_sc60_shutdown(void)
{
    if (s_hid.fd >= 0) {
        sc60_write_led(false);
        close(s_hid.fd);
        s_hid.fd = -1;
    }
}

void sim_hid_sc60_set_tx_led(bool tx_on)
{
    if (s_hid.tx_led_on == tx_on) return;
    s_hid.tx_led_on = tx_on;
    /* Sync expected hook state & guard against Lync headset LED state echo */
    s_hid.last_hook_bit = tx_on;
    s_hid.hook_known = true;
    s_hid.ignore_echo_until_ms = s_hid.last_now_ms + SC60_ECHO_GUARD_MS;
    if (s_hid.fd >= 0) {
        sc60_write_led(tx_on);
    }
}

void sim_hid_sc60_poll(uint32_t now_ms)
{
    s_hid.last_now_ms = now_ms;

    if (s_hid.fd < 0) {
        if ((now_ms - s_hid.last_scan_ms) >= SC60_SCAN_MS) {
            sc60_try_open(now_ms);
        }
        return;
    }

    uint8_t buf[64];
    for (;;) {
        ssize_t n = read(s_hid.fd, buf, sizeof(buf));
        if (n >= 2) {
            /* Strictly filter for Telephony Input Report ID 0x08 (ignore Vol+/Vol- on 0x19) */
            if (buf[0] != SC60_RPT_TEL_IN) {
                continue;
            }
            bool hook = ((buf[1] & SC60_BIT_HOOK_SW) != 0U);

            if (!s_hid.hook_known) {
                s_hid.last_hook_bit = hook;
                s_hid.hook_known = true;
                if (!hook) continue;
            }

            if (hook != s_hid.last_hook_bit) {
                s_hid.last_hook_bit = hook;
                if ((int32_t)(now_ms - s_hid.ignore_echo_until_ms) >= 0 &&
                    (now_ms - s_hid.last_toggle_ms) >= SC60_DEBOUNCE_MS) {
                    s_hid.last_toggle_ms = now_ms;
                    printf("[SC60 HID] Phone button pressed -> MOX toggle\n");
                    fflush(stdout);
                    if (s_hid.cb) s_hid.cb();
                }
            }
        } else if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
            printf("[SC60 HID] Disconnected\n");
            fflush(stdout);
            close(s_hid.fd);
            s_hid.fd = -1;
            s_hid.hook_known = false;
            s_hid.last_scan_ms = now_ms;
            break;
        } else {
            break;
        }
    }
}
