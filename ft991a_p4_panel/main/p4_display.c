#include "p4_display.h"

#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lcd_jd9165.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_touch_gt911.h"
#include "esp_ldo_regulator.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"

static const char *TAG = "p4_display";

/* JC1060P470C_I_W_Y (ESP32-P4 v3.2 / JD9165 1024x600 / GT911 / MP3202) */
#define P4_DSI_PHY_LDO_CHAN      3
#define P4_DSI_PHY_LDO_MV        2500
#define P4_DSI_LANE_NUM          2
#define P4_DSI_LANE_BITRATE_MBPS 750
#define P4_DPI_CLK_MHZ           52

#define P4_LCD_RST_GPIO          GPIO_NUM_0
#define P4_LCD_BL_GPIO           GPIO_NUM_23
#define P4_BL_LEDC_TIMER         LEDC_TIMER_1
#define P4_BL_LEDC_CH            LEDC_CHANNEL_0
#define P4_BL_LEDC_FREQ_HZ       1000 /* MP3202 EN pin requires <= 1 kHz PWM */
#define P4_BL_LEDC_MAX_DUTY      1023U
#define P4_BL_LEDC_MIN_DUTY      26U  /* ~25 us pulse @ 1 kHz for flicker-free MP3202 dimming */
#define P4_BL_GAMMA              2.2f

#define P4_I2C_PORT              I2C_NUM_0
#define P4_I2C_SDA_GPIO          GPIO_NUM_7
#define P4_I2C_SCL_GPIO          GPIO_NUM_8
#define P4_I2C_CLK_HZ            400000
#define P4_TP_INT_GPIO           GPIO_NUM_21
#define P4_TP_RST_GPIO           GPIO_NUM_22

#define P4_LVGL_DRAW_BUF_LINES_SRAM  24  /* 2 x 48 KB = 96 KB in internal DMA SRAM */
#define P4_LVGL_DRAW_BUF_LINES_PSRAM 50  /* Fallback if internal SRAM headroom is low */
#define P4_LVGL_SRAM_MIN_FREE_BYTES  196608U
#define P4_LVGL_SRAM_MIN_LARGEST     65536U

static esp_ldo_channel_handle_t s_dsi_ldo = NULL;
static esp_lcd_dsi_bus_handle_t s_dsi_bus = NULL;
static esp_lcd_panel_io_handle_t s_dbi_io = NULL;
static esp_lcd_panel_handle_t s_panel = NULL;
static i2c_master_bus_handle_t s_i2c_bus = NULL;
static esp_lcd_touch_handle_t s_tp = NULL;
static lv_display_t *s_disp = NULL;
static lv_indev_t *s_touch_indev = NULL;

static bool s_bl_inited = false;
static bool s_bl_on = false;
static bool s_panel_sleeping = false;
static uint8_t s_bl_saved_pct = 100;

/* Guition JC1060P470C_I_W_Y (P4V3X / New Panel) JD9165 init sequence */
static const jd9165_lcd_init_cmd_t k_jd9165_init_cmds[] = {
    {0x30, (uint8_t[]){0x00}, 1, 0},
    {0xF7, (uint8_t[]){0x49, 0x61, 0x02, 0x00}, 4, 0},
    {0x30, (uint8_t[]){0x01}, 1, 0},
    {0x04, (uint8_t[]){0x0C}, 1, 0},
    {0x05, (uint8_t[]){0x08}, 1, 0},
    {0x0B, (uint8_t[]){0x11}, 1, 0},
    {0x20, (uint8_t[]){0x04}, 1, 0},
    {0x1F, (uint8_t[]){0x05}, 1, 0},
    {0x23, (uint8_t[]){0x38}, 1, 0},
    {0x28, (uint8_t[]){0x18}, 1, 0},
    {0x29, (uint8_t[]){0x29}, 1, 0},
    {0x2A, (uint8_t[]){0x01}, 1, 0},
    {0x2B, (uint8_t[]){0x29}, 1, 0},
    {0x2C, (uint8_t[]){0x01}, 1, 0},
    {0x30, (uint8_t[]){0x02}, 1, 0},
    {0x00, (uint8_t[]){0x05}, 1, 0},
    {0x01, (uint8_t[]){0x22}, 1, 0},
    {0x02, (uint8_t[]){0x08}, 1, 0},
    {0x03, (uint8_t[]){0x12}, 1, 0},
    {0x04, (uint8_t[]){0x16}, 1, 0},
    {0x05, (uint8_t[]){0x64}, 1, 0},
    {0x06, (uint8_t[]){0x00}, 1, 0},
    {0x07, (uint8_t[]){0x00}, 1, 0},
    {0x08, (uint8_t[]){0x78}, 1, 0},
    {0x09, (uint8_t[]){0x00}, 1, 0},
    {0x0A, (uint8_t[]){0x04}, 1, 0},
    {0x0B, (uint8_t[]){0x16, 0x17, 0x0B, 0x0D, 0x0D, 0x0D, 0x11, 0x10, 0x07, 0x07, 0x09}, 11, 0},
    {0x0C, (uint8_t[]){0x09, 0x1E, 0x1E, 0x1C, 0x1C, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D}, 11, 0},
    {0x0D, (uint8_t[]){0x0A, 0x05, 0x0B, 0x0D, 0x0D, 0x0D, 0x11, 0x10, 0x06, 0x06, 0x08}, 11, 0},
    {0x0E, (uint8_t[]){0x08, 0x1F, 0x1F, 0x1D, 0x1D, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D}, 11, 0},
    {0x0F, (uint8_t[]){0x0A, 0x05, 0x0D, 0x0B, 0x0D, 0x0D, 0x11, 0x10, 0x1D, 0x1D, 0x1F}, 11, 0},
    {0x10, (uint8_t[]){0x1F, 0x08, 0x08, 0x06, 0x06, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D}, 11, 0},
    {0x11, (uint8_t[]){0x16, 0x17, 0x0D, 0x0B, 0x0D, 0x0D, 0x11, 0x10, 0x1C, 0x1C, 0x1E}, 11, 0},
    {0x12, (uint8_t[]){0x1E, 0x09, 0x09, 0x07, 0x07, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D}, 11, 0},
    {0x13, (uint8_t[]){0x00, 0x00, 0x00, 0x00}, 4, 0},
    {0x14, (uint8_t[]){0x00, 0x00, 0x41, 0x41}, 4, 0},
    {0x15, (uint8_t[]){0x00, 0x00, 0x00, 0x00}, 4, 0},
    {0x17, (uint8_t[]){0x00}, 1, 0},
    {0x18, (uint8_t[]){0x85}, 1, 0},
    {0x19, (uint8_t[]){0x06, 0x09}, 2, 0},
    {0x1A, (uint8_t[]){0x05, 0x08}, 2, 0},
    {0x1B, (uint8_t[]){0x0A, 0x04}, 2, 0},
    {0x26, (uint8_t[]){0x00}, 1, 0},
    {0x27, (uint8_t[]){0x00}, 1, 0},
    {0x30, (uint8_t[]){0x06}, 1, 0},
    {0x12, (uint8_t[]){0x3F, 0x25, 0x27, 0x35, 0x1D, 0x1B, 0x1B, 0x1A, 0x18, 0x0A, 0x2A, 0x21, 0x19, 0x30}, 14, 0},
    {0x13, (uint8_t[]){0x3F, 0x26, 0x27, 0x35, 0x1E, 0x1C, 0x1C, 0x1A, 0x18, 0x0B, 0x2A, 0x21, 0x19, 0x30}, 14, 0},
    {0x30, (uint8_t[]){0x0A}, 1, 0},
    {0x02, (uint8_t[]){0x4F}, 1, 0},
    {0x0B, (uint8_t[]){0x40}, 1, 0},
    {0x30, (uint8_t[]){0x0D}, 1, 0},
    {0x0D, (uint8_t[]){0x04}, 1, 0},
    {0x10, (uint8_t[]){0x05}, 1, 0},
    {0x11, (uint8_t[]){0x0C}, 1, 0},
    {0x12, (uint8_t[]){0x05}, 1, 0},
    {0x13, (uint8_t[]){0x0C}, 1, 0},
    {0x30, (uint8_t[]){0x00}, 1, 0},
    {0x3A, (uint8_t[]){0x55}, 1, 0},    /* RGB565 */
    {0x11, (uint8_t[]){0x00}, 1, 120},  /* Sleep Out */
    {0x29, (uint8_t[]){0x00}, 1, 20},   /* Display On */
};

static esp_err_t init_backlight_pwm(void)
{
    const ledc_timer_config_t timer_cfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num       = P4_BL_LEDC_TIMER,
        .freq_hz         = P4_BL_LEDC_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer_cfg), TAG, "LEDC timer config failed");

    const ledc_channel_config_t ch_cfg = {
        .gpio_num   = P4_LCD_BL_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = P4_BL_LEDC_CH,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = P4_BL_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ch_cfg), TAG, "LEDC channel config failed");
    s_bl_inited = true;
    return ESP_OK;
}

static uint32_t backlight_pct_to_gamma_duty(uint8_t pct)
{
    if (pct == 0U) return 0U;
    if (pct <= 10U) return P4_BL_LEDC_MIN_DUTY;
    if (pct >= 100U) return P4_BL_LEDC_MAX_DUTY;

    const float g_min = powf(0.10f, P4_BL_GAMMA);
    float g = powf((float)pct * 0.01f, P4_BL_GAMMA);
    float norm = (g - g_min) / (1.0f - g_min);
    uint32_t duty = P4_BL_LEDC_MIN_DUTY +
                    (uint32_t)(norm * (float)(P4_BL_LEDC_MAX_DUTY - P4_BL_LEDC_MIN_DUTY) + 0.5f);
    if (duty > P4_BL_LEDC_MAX_DUTY) duty = P4_BL_LEDC_MAX_DUTY;
    return duty;
}

static void apply_backlight_hw(uint8_t pct)
{
    if (!s_bl_inited) return;
    uint32_t duty = backlight_pct_to_gamma_duty(pct);
    ESP_ERROR_CHECK_WITHOUT_ABORT(ledc_set_duty(LEDC_LOW_SPEED_MODE, P4_BL_LEDC_CH, duty));
    ESP_ERROR_CHECK_WITHOUT_ABORT(ledc_update_duty(LEDC_LOW_SPEED_MODE, P4_BL_LEDC_CH));
}

void ft991a_set_backlight_pct(uint8_t pct)
{
    if (pct > 100U) pct = 100U;
    if (pct == 0U) {
        s_bl_on = false;
        apply_backlight_hw(0U);
        return;
    }
    s_bl_saved_pct = pct;
    if (s_bl_on && !s_panel_sleeping) {
        apply_backlight_hw(pct);
    }
}

void ft991a_set_backlight(bool on)
{
    s_bl_on = on;
    uint8_t eff_pct = (on && !s_panel_sleeping) ? s_bl_saved_pct : 0U;
    apply_backlight_hw(eff_pct);
    ESP_LOGI(TAG, "Backlight %s (%u%%)", on ? "ON" : "OFF", (unsigned)eff_pct);
}

void p4_display_set_sleep(bool sleep)
{
    if (s_panel_sleeping == sleep) return;
    s_panel_sleeping = sleep;

    if (sleep) {
        s_bl_on = false;
        apply_backlight_hw(0U);
        if (s_dbi_io) {
            const uint8_t page0 = 0x00U;
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_lcd_panel_io_tx_param(s_dbi_io, 0x30, &page0, 1));
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_lcd_panel_io_tx_param(s_dbi_io, 0x28, NULL, 0));
            vTaskDelay(pdMS_TO_TICKS(20));
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_lcd_panel_io_tx_param(s_dbi_io, 0x10, NULL, 0));
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        ESP_LOGI(TAG, "JD9165 panel entered sleep");
    } else {
        if (s_dbi_io) {
            const uint8_t page0 = 0x00U;
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_lcd_panel_io_tx_param(s_dbi_io, 0x30, &page0, 1));
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_lcd_panel_io_tx_param(s_dbi_io, 0x11, NULL, 0));
            vTaskDelay(pdMS_TO_TICKS(120));
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_lcd_panel_io_tx_param(s_dbi_io, 0x29, NULL, 0));
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        ESP_LOGI(TAG, "JD9165 panel resumed from sleep");
    }
}

static esp_err_t init_gt911_at_addr(uint8_t dev_addr, bool hw_reset, esp_lcd_touch_handle_t *out_tp)
{
    esp_lcd_panel_io_handle_t tp_io = NULL;
    esp_lcd_panel_io_i2c_config_t tp_io_cfg = ESP_LCD_TOUCH_IO_I2C_GT911_CONFIG();
    tp_io_cfg.dev_addr = dev_addr;
    tp_io_cfg.scl_speed_hz = P4_I2C_CLK_HZ;

    esp_err_t ret = esp_lcd_new_panel_io_i2c(s_i2c_bus, &tp_io_cfg, &tp_io);
    if (ret != ESP_OK) {
        return ret;
    }

    esp_lcd_touch_io_gt911_config_t gt911_cfg = {
        .dev_addr = dev_addr,
    };
    const esp_lcd_touch_config_t tp_cfg = {
        .x_max        = P4_LCD_H_RES,
        .y_max        = P4_LCD_V_RES,
        .rst_gpio_num = hw_reset ? P4_TP_RST_GPIO : GPIO_NUM_NC,
        .int_gpio_num = hw_reset ? P4_TP_INT_GPIO : GPIO_NUM_NC,
        .levels = {
            .reset     = 0,
            .interrupt = 0,
        },
        .flags = {
            .swap_xy  = 0,
            .mirror_x = 0,
            .mirror_y = 0,
        },
        .driver_data = &gt911_cfg,
    };

    ret = esp_lcd_touch_new_i2c_gt911(tp_io, &tp_cfg, out_tp);
    if (ret != ESP_OK) {
        (void)esp_lcd_panel_io_del(tp_io);
        *out_tp = NULL;
        return ret;
    }
    return ESP_OK;
}

static void init_touch_nonfatal(lv_display_t *disp)
{
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port          = P4_I2C_PORT,
        .sda_io_num        = P4_I2C_SDA_GPIO,
        .scl_io_num        = P4_I2C_SCL_GPIO,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false, /* 5.1K external pull-ups on PCB */
    };
    esp_err_t ret = i2c_new_master_bus(&bus_cfg, &s_i2c_bus);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "I2C master init failed (%s); continuing without touch", esp_err_to_name(ret));
        return;
    }

    uint8_t active_addr = ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS;
    ret = init_gt911_at_addr(active_addr, true, &s_tp);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "GT911 @ 0x%02X failed (%s); trying 0x%02X",
                 active_addr, esp_err_to_name(ret),
                 ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS_BACKUP);
        active_addr = ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS_BACKUP;
        ret = init_gt911_at_addr(active_addr, false, &s_tp);
    }
    if (ret != ESP_OK || !s_tp) {
        ESP_LOGW(TAG, "GT911 touch unavailable (%s); display will run without touch", esp_err_to_name(ret));
        return;
    }

    const lvgl_port_touch_cfg_t touch_cfg = {
        .disp   = disp,
        .handle = s_tp,
    };
    s_touch_indev = lvgl_port_add_touch(&touch_cfg);
    if (s_touch_indev) {
        ESP_LOGI(TAG, "GT911 touch ready @ 0x%02X (I2C SDA=%d SCL=%d INT=%d RST=%d)",
                 active_addr, P4_I2C_SDA_GPIO, P4_I2C_SCL_GPIO, P4_TP_INT_GPIO, P4_TP_RST_GPIO);
    } else {
        ESP_LOGW(TAG, "lvgl_port_add_touch() returned NULL");
    }
}

esp_err_t p4_display_init(void)
{
    ESP_RETURN_ON_ERROR(init_backlight_pwm(), TAG, "Backlight init failed");

    const esp_ldo_channel_config_t ldo_cfg = {
        .chan_id    = P4_DSI_PHY_LDO_CHAN,
        .voltage_mv = P4_DSI_PHY_LDO_MV,
    };
    ESP_RETURN_ON_ERROR(esp_ldo_acquire_channel(&ldo_cfg, &s_dsi_ldo), TAG, "DSI PHY LDO acquire failed");

    const esp_lcd_dsi_bus_config_t bus_cfg = {
        .bus_id             = 0,
        .num_data_lanes     = P4_DSI_LANE_NUM,
        .phy_clk_src        = 0,
        .lane_bit_rate_mbps = P4_DSI_LANE_BITRATE_MBPS,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_dsi_bus(&bus_cfg, &s_dsi_bus), TAG, "MIPI-DSI bus init failed");

    const esp_lcd_dbi_io_config_t dbi_cfg = {
        .virtual_channel = 0,
        .lcd_cmd_bits    = 8,
        .lcd_param_bits  = 8,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_dbi(s_dsi_bus, &dbi_cfg, &s_dbi_io), TAG, "DBI panel IO failed");

    esp_lcd_dpi_panel_config_t dpi_cfg = {
        .dpi_clk_src        = MIPI_DSI_DPI_CLK_SRC_DEFAULT,
        .dpi_clock_freq_mhz = P4_DPI_CLK_MHZ,
        .virtual_channel    = 0,
        .in_color_format    = LCD_COLOR_FMT_RGB565,
        .out_color_format   = LCD_COLOR_FMT_RGB565,
        .num_fbs            = 2,
        .video_timing = {
            .h_size            = P4_LCD_H_RES,
            .v_size            = P4_LCD_V_RES,
            .hsync_back_porch  = 136,
            .hsync_pulse_width = 24,
            .hsync_front_porch = 160,
            .vsync_back_porch  = 21,
            .vsync_pulse_width = 2,
            .vsync_front_porch = 12,
        },
    };

    jd9165_vendor_config_t vendor_cfg = {
        .init_cmds      = k_jd9165_init_cmds,
        .init_cmds_size = sizeof(k_jd9165_init_cmds) / sizeof(k_jd9165_init_cmds[0]),
        .mipi_config = {
            .dsi_bus    = s_dsi_bus,
            .dpi_config = &dpi_cfg,
        },
    };
    const esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = P4_LCD_RST_GPIO,
        .rgb_ele_order  = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config  = &vendor_cfg,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_jd9165(s_dbi_io, &panel_cfg, &s_panel), TAG, "JD9165 panel new failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(s_panel), TAG, "JD9165 reset failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_panel), TAG, "JD9165 init failed");

    const lvgl_port_cfg_t lvgl_cfg = {
        .task_priority     = 4,
        .task_stack        = 16384,
        .task_affinity     = -1,
        .task_max_sleep_ms = 500,
        .task_stack_caps   = MALLOC_CAP_INTERNAL | MALLOC_CAP_DEFAULT,
        .timer_period_ms   = 5,
    };
    ESP_RETURN_ON_ERROR(lvgl_port_init(&lvgl_cfg), TAG, "lvgl_port_init failed");

    size_t free_int    = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    size_t largest_int = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    ESP_LOGI(TAG, "Heap before LVGL disp: internal=%u KB (largest=%u KB), psram=%u KB",
             (unsigned)(free_int / 1024U),
             (unsigned)(largest_int / 1024U),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024U));

    bool use_sram = (free_int >= P4_LVGL_SRAM_MIN_FREE_BYTES) &&
                    (largest_int >= P4_LVGL_SRAM_MIN_LARGEST);

    lvgl_port_display_cfg_t disp_cfg = {
        .io_handle      = s_dbi_io,
        .panel_handle   = s_panel,
        .control_handle = NULL,
        .buffer_size    = P4_LCD_H_RES * (use_sram ? P4_LVGL_DRAW_BUF_LINES_SRAM
                                                   : P4_LVGL_DRAW_BUF_LINES_PSRAM),
        .double_buffer  = true,
        .hres           = P4_LCD_H_RES,
        .vres           = P4_LCD_V_RES,
        .monochrome     = false,
        .rotation = {
            .swap_xy  = false,
            .mirror_x = false,
            .mirror_y = false,
        },
        .color_format = LV_COLOR_FORMAT_RGB565,
        .flags = {
            .buff_dma    = use_sram,
            .buff_spiram = !use_sram,
            .swap_bytes  = false,
            .sw_rotate   = false,
        },
    };
    const lvgl_port_display_dsi_cfg_t dsi_cfg = {
        .flags = {
            .avoid_tearing = false,
        },
    };
    s_disp = lvgl_port_add_disp_dsi(&disp_cfg, &dsi_cfg);
    if (!s_disp && use_sram) {
        ESP_LOGW(TAG, "Internal SRAM LVGL draw buffer alloc failed; falling back to PSRAM");
        use_sram = false;
        disp_cfg.buffer_size       = P4_LCD_H_RES * P4_LVGL_DRAW_BUF_LINES_PSRAM;
        disp_cfg.flags.buff_dma    = false;
        disp_cfg.flags.buff_spiram = true;
        s_disp = lvgl_port_add_disp_dsi(&disp_cfg, &dsi_cfg);
    }
    ESP_RETURN_ON_FALSE(s_disp != NULL, ESP_FAIL, TAG, "lvgl_port_add_disp_dsi failed");
    ESP_LOGI(TAG, "LVGL draw buffers: 2 x %u lines in %s",
             (unsigned)(use_sram ? P4_LVGL_DRAW_BUF_LINES_SRAM : P4_LVGL_DRAW_BUF_LINES_PSRAM),
             use_sram ? "internal DMA SRAM" : "PSRAM");

    init_touch_nonfatal(s_disp);
    ESP_LOGI(TAG, "JD9165 1024x600 display & LVGL port ready");
    return ESP_OK;
}

bool p4_display_lock(uint32_t timeout_ms)
{
    return lvgl_port_lock(timeout_ms);
}

void p4_display_unlock(void)
{
    lvgl_port_unlock();
}

lv_display_t *p4_display_get_disp(void)
{
    return s_disp;
}

lv_indev_t *p4_display_get_touch_indev(void)
{
    return s_touch_indev;
}
