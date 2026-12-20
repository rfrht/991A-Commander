#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

#define P4_LCD_H_RES    1024
#define P4_LCD_V_RES    600

/* Initialize MIPI-DSI JD9165 1024x600 display, LEDC backlight (starts off),
 * GT911 I2C touch (non-fatal if absent), and esp_lvgl_port task. */
esp_err_t p4_display_init(void);

/* Thread-safe LVGL lock wrappers (always acquire OUTER to s_state_lock). */
bool p4_display_lock(uint32_t timeout_ms);
void p4_display_unlock(void);

/* Active-high MP3202 backlight control on GPIO23 (0..100%). */
void ft991a_set_backlight_pct(uint8_t pct);
void ft991a_set_backlight(bool on);

/* Put JD9165 LCD glass into DCS Sleep-In (0x28/0x10) or wake via Sleep-Out (0x11/0x29). */
void p4_display_set_sleep(bool sleep);

lv_display_t *p4_display_get_disp(void);
lv_indev_t   *p4_display_get_touch_indev(void);

#ifdef __cplusplus
}
#endif
