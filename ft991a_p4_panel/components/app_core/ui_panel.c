#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ui_panel.h"
#include "audio_bridge.h"
#include "btn_store.h"
#include "scope_dsp.h"
#if defined(ESP_PLATFORM)
#include "esp_heap_caps.h"
#endif

static void *scope_buf_calloc(size_t count, size_t size)
{
#if defined(ESP_PLATFORM)
    void *p = heap_caps_calloc(count, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p) return p;
#endif
    return calloc(count, size);
}

/* Radio-Only TX Segmented LED Bargraph Geometry */
#define RAD_PO_LEDS       48
#define RAD_SWR_LEDS      40
#define RAD_ALC_LEDS      40
#define RAD_ALC_BLUE_WIDE 25
#define RAD_DRV_LEDS      35
#define RAD_DSWR_LEDS     20
#define RAD_DALC_LEDS     30
#define RAD_ALC_BLUE_DUAL 19
#define RAD_ALC_LOG_KNEE  159.0f /* alc_to_log(70) */

/* VFO Odometer FX settings (tweak VFO_DIGIT_W if you change VFO_FONT) */
#define VFO_ODO_SLOTS     8
#define VFO_SLOT_H        44
#define VFO_DOT_W         8
#define VFO_ANIM_MS       80
#define VFO_ANIM_OFFSET   16

#if defined(LV_FONT_MONTSERRAT_14) && LV_FONT_MONTSERRAT_14
#define UI_FONT_14        (&lv_font_montserrat_14)
#else
#define UI_FONT_14        LV_FONT_DEFAULT
#endif
#if defined(LV_FONT_MONTSERRAT_18) && LV_FONT_MONTSERRAT_18
#define UI_FONT_18        (&lv_font_montserrat_18)
#else
#define UI_FONT_18        LV_FONT_DEFAULT
#endif
#if defined(LV_FONT_MONTSERRAT_24) && LV_FONT_MONTSERRAT_24
#define UI_FONT_24        (&lv_font_montserrat_24)
#else
#define UI_FONT_24        UI_FONT_18
#endif
#if defined(LV_FONT_MONTSERRAT_28) && LV_FONT_MONTSERRAT_28
#define UI_FONT_28        (&lv_font_montserrat_28)
#else
#define UI_FONT_28        UI_FONT_24
#endif
#if defined(LV_FONT_MONTSERRAT_32) && LV_FONT_MONTSERRAT_32
#define UI_FONT_32        (&lv_font_montserrat_32)
#else
#define UI_FONT_32        UI_FONT_28
#endif
#if defined(LV_FONT_MONTSERRAT_36) && LV_FONT_MONTSERRAT_36
#define UI_FONT_36        (&lv_font_montserrat_36)
#else
#define UI_FONT_36        UI_FONT_32
#endif
#if defined(LV_FONT_MONTSERRAT_40) && LV_FONT_MONTSERRAT_40
#define UI_FONT_40        (&lv_font_montserrat_40)
#define VFO_FONT          (&lv_font_montserrat_40)
#define VFO_DIGIT_W       24   /* ~17px for 24pt, ~22px for 32pt, ~24px for 40pt */
#else
#define UI_FONT_40        UI_FONT_36
#define VFO_FONT          LV_FONT_DEFAULT
#define VFO_DIGIT_W       17
#endif

/* Maps raw RM4; (0..255) with 004 idle floor onto a gentle log curve (0..255) */
static uint8_t alc_to_log(uint8_t raw)
{
    if (raw <= 4U) return 0;
    double adj = (double)(raw - 4U);
    double norm = log(1.0 + adj / 10.0) / log(1.0 + 251.0 / 10.0);
    int v = (int)(norm * 255.0 + 0.5);
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    return (uint8_t)v;
}

/* Unified bench-wattmeter peak-hold (600 ms hold + smooth decay) for numeric labels */
#define TXT_PEAK_HOLD_MS   600U
#define TXT_PEAK_DECAY_MS  220U

typedef struct {
    float    held_val;
    uint32_t hold_until_ms;
    uint32_t last_decay_ms;
} txt_peak_hold_t;

static void txt_peak_hold_reset(txt_peak_hold_t *ph, float floor_val, uint32_t now_ms)
{
    ph->held_val = floor_val;
    ph->hold_until_ms = now_ms;
    ph->last_decay_ms = now_ms;
}

static uint16_t txt_peak_hold_update_ex(txt_peak_hold_t *ph, uint16_t raw, uint32_t now_ms,
                                        uint32_t hold_ms, float decay_ms)
{
    float target = (float)raw;
    if (target >= ph->held_val) {
        ph->held_val = target;
        ph->hold_until_ms = now_ms + hold_ms;
        ph->last_decay_ms = now_ms;
    } else if ((int32_t)(now_ms - ph->hold_until_ms) >= 0) {
        uint32_t dt = now_ms - ph->last_decay_ms;
        if (dt > 0U) {
            if (dt > 200U) dt = 200U;
            float a = 1.0f - expf(-((float)dt) / decay_ms);
            ph->held_val += (target - ph->held_val) * a;
            if (fabsf(ph->held_val - target) < 0.6f) {
                ph->held_val = target;
            }
            ph->last_decay_ms = now_ms;
        }
    }
    if (ph->held_val < 0.0f) return 0U;
    return (uint16_t)(ph->held_val + 0.5f);
}

static uint16_t txt_peak_hold_update(txt_peak_hold_t *ph, uint16_t raw, uint32_t now_ms)
{
    return txt_peak_hold_update_ex(ph, raw, now_ms, TXT_PEAK_HOLD_MS, (float)TXT_PEAK_DECAY_MS);
}

static cat_tx_cb_t s_tx_cb = NULL;
static lv_obj_t *s_btn_pwr = NULL;
static lv_obj_t *s_lbl_pwr = NULL;
static lv_obj_t *s_lbl_vfo = NULL;
static lv_obj_t *s_lbl_mode = NULL;
static lv_obj_t *s_state_pill = NULL;
static lv_obj_t *s_lbl_state = NULL;
static lv_obj_t *s_lbl_ip = NULL;
static lv_obj_t *s_lbl_af_val = NULL;
static lv_obj_t *s_af_pill = NULL;
static uint16_t  s_af_saved_gain_pct = AUDIO_BRIDGE_RX_GAIN_DEFAULT_PCT;
static lv_obj_t *s_lbl_log = NULL;
static lv_obj_t *s_tab_cont = NULL;
static lv_obj_t *s_grid_cont = NULL;

static lv_obj_t *s_vfo_odo_cont = NULL;
static lv_obj_t *s_vfo_slots[VFO_ODO_SLOTS];
static lv_obj_t *s_vfo_slot_lbls[VFO_ODO_SLOTS];
static lv_obj_t *s_vfo_suffix = NULL;
static char      s_prev_vfo_num[VFO_ODO_SLOTS + 1] = "";
static uint32_t  s_prev_vfo_hz = 0;

/* TX Telemetry Dashboard + 5 TX Buttons */
static lv_obj_t *s_tx_cont = NULL;
static lv_obj_t *s_tx_btn_row = NULL;
static lv_obj_t *s_r_po_leds[RAD_PO_LEDS];
static uint8_t   s_r_po_led_st[RAD_PO_LEDS];
static lv_obj_t *s_r_swr_leds[RAD_SWR_LEDS];
static uint8_t   s_r_swr_led_st[RAD_SWR_LEDS];
static lv_obj_t *s_r_alc_leds[RAD_ALC_LEDS];
static uint8_t   s_r_alc_led_st[RAD_ALC_LEDS];
static lv_obj_t *s_lbl_po_val = NULL;
static lv_obj_t *s_lbl_swr_val = NULL;
static lv_obj_t *s_lbl_alc_val = NULL;

/* Dual-Stack TX Dashboard (Option A: Left=Radio, Right=Linear Amp) */
#define AMP_PO_LEDS         30
#define AMP_SWR_LEDS        20
#define AMP_PO_TICKS        7
#define AMP_LED_PEP_HOLD_MS 260U
#define AMP_LED_PEP_ATK_MS  25.0f
#define AMP_LED_PEP_DEC_MS  420.0f
#define AMP_SWR_HOLD_MS     400U
#define AMP_SWR_ATK_MS      35.0f
#define AMP_SWR_DEC_MS      350.0f
#define RAD_LED_ATK_MS      30U
#define RAD_LED_DEC_MS      125U
static lv_obj_t *s_tx_radio_only_cont = NULL;
static lv_obj_t *s_tx_dual_cont = NULL;
static lv_obj_t *s_d_rpo_leds[RAD_DRV_LEDS];
static uint8_t   s_d_rpo_led_st[RAD_DRV_LEDS];
static lv_obj_t *s_d_lbl_rpo = NULL;
static lv_obj_t *s_d_rswr_leds[RAD_DSWR_LEDS];
static uint8_t   s_d_rswr_led_st[RAD_DSWR_LEDS];
static lv_obj_t *s_d_lbl_rswr = NULL;
static lv_obj_t *s_d_ralc_leds[RAD_DALC_LEDS];
static uint8_t   s_d_ralc_led_st[RAD_DALC_LEDS];
static lv_obj_t *s_d_lbl_ralc = NULL;
static lv_obj_t *s_d_lbl_apo_title = NULL;
static lv_obj_t *s_d_apo_leds[AMP_PO_LEDS];
static lv_obj_t *s_d_apo_ticks[AMP_PO_TICKS];
static lv_obj_t *s_d_apo_tlbls[AMP_PO_TICKS - 1];
static uint8_t   s_d_apo_led_st[AMP_PO_LEDS];
static lv_obj_t *s_d_lbl_apo = NULL;
static lv_obj_t *s_d_lbl_apk = NULL;
static lv_obj_t *s_d_aswr_leds[AMP_SWR_LEDS];
static uint8_t   s_d_aswr_led_st[AMP_SWR_LEDS];
static lv_obj_t *s_d_lbl_aswr = NULL;
static lv_obj_t *s_d_lbl_arev = NULL;
static lv_obj_t *s_d_lbl_vitals = NULL;
static int       s_amp_led_high_mode = -1;
static float     s_amp_po_target = 0.0f;
static float     s_amp_po_env = 0.0f;
static float     s_amp_po_disp = 0.0f;
static float     s_amp_pk_w = 0.0f;
static uint16_t  s_amp_last_hw_pk_x10 = 0;
static uint32_t  s_amp_po_hold_until_ms = 0;
static float     s_amp_swr_target = 100.0f;
static float     s_amp_swr_env = 100.0f;
static float     s_amp_swr_disp = 100.0f;
static bool      s_amp_swr_has_rf = false;
static uint32_t  s_amp_swr_hold_until_ms = 0;
static uint32_t  s_amp_led_last_tick_ms = 0;
typedef struct {
    float    start;
    float    end;
    float    disp;
    uint32_t start_ms;
    uint32_t dur_ms;
    bool     active;
} rad_ramp_t;
static rad_ramp_t s_rad_po_ramp  = { 0.0f, 0.0f, 0.0f, 0, 0, false };
static rad_ramp_t s_rad_swr_ramp = { 10.0f, 10.0f, 10.0f, 0, 0, false };
static rad_ramp_t s_rad_alc_ramp = { 0.0f, 0.0f, 0.0f, 0, 0, false };
static float      s_rad_po_pk_w = 0.0f;
static float      s_rad_alc_pk_log = 0.0f;
static bool       s_rad_swr_has_rf = false;
static uint32_t   s_rad_led_last_tick_ms = 0;
static txt_peak_hold_t s_ph_rad_po = {0};
static txt_peak_hold_t s_ph_rad_swr = {0};
static txt_peak_hold_t s_ph_rad_alc = {0};
static txt_peak_hold_t s_ph_amp_po = {0};
static txt_peak_hold_t s_ph_amp_swr = { 100.0f, 0, 0 };
static txt_peak_hold_t s_ph_amp_rev = {0};
static txt_peak_hold_t s_ph_ameter_val = {0};
static int       s_ph_ameter_last_scale = -1;
static int       s_prev_amp_ui_state = -1;
static int       s_prev_amp_pwr_lvl = -1;
static bool      s_prev_amp_ws_conn = false;
static bool      s_prev_amp_flash_act = false;
static bool      s_prev_amp_flash_on = false;

static bool    s_in_tx_view = false;

static lv_obj_t *s_btn_objs[MAX_PANEL_BUTTONS];
static lv_obj_t *s_btn_state_lbls[MAX_PANEL_BUTTONS];
static lv_obj_t *s_tx_btn_objs[MAX_TX_BUTTONS];
static lv_obj_t *s_tx_btn_state_lbls[MAX_TX_BUTTONS];

/* Header Frequency Step Pill (DOWN / UP) */
static lv_obj_t *s_step_pill = NULL;
static lv_obj_t *s_btn_step_dn = NULL;
static lv_obj_t *s_btn_step_up = NULL;
static uint32_t  s_vfo_step_base_hz = 0;
static uint32_t  s_vfo_step_pending_hz = 0;
static uint32_t  s_vfo_step_last_ms = 0;

/* Remote Operation Wi-Fi Header Pill & Modal */
static lv_obj_t *s_btn_wifi = NULL;
static lv_obj_t *s_lbl_wifi = NULL;
static lv_obj_t *s_rem_modal = NULL;
static lv_obj_t *s_rem_card = NULL;
static lv_obj_t *s_rem_btn_mode = NULL;
static lv_obj_t *s_rem_lbl_mode_val = NULL;
static lv_obj_t *s_rem_btn_cap = NULL;
static lv_obj_t *s_rem_lbl_cap_val = NULL;
static lv_obj_t *s_rem_ta_ip = NULL;
static lv_obj_t *s_rem_kb = NULL;
static lv_obj_t *s_rem_btn_wifi_cfg = NULL;
static lv_obj_t *s_rem_lbl_target = NULL;
static lv_obj_t *s_rem_lbl_stats1 = NULL;
static lv_obj_t *s_rem_lbl_stats2 = NULL;
static ui_remote_cfg_cb_t s_remote_cfg_cb = NULL;
static remote_role_t    s_rem_draft_role = REMOTE_ROLE_LOCAL;
static remote_profile_t s_rem_draft_prof = REMOTE_PROF_LAN;
static remote_profile_t s_rem_saved_prof = REMOTE_PROF_LAN;
static bool             s_rem_draft_no_audio = false;

/* Embedded Network / Wi-Fi Setup Modal (ESP32-P4) */
static ui_net_ops_t   s_net_ops;
static bool           s_net_ops_set = false;
static ui_net_state_t s_net_state;
static bool           s_wifi_ui_syncing = false;
static lv_obj_t      *s_wifi_modal = NULL;
static lv_obj_t      *s_wifi_lbl_eth = NULL;
static lv_obj_t      *s_wifi_sw_en = NULL;
static lv_obj_t      *s_wifi_lbl_status = NULL;
static lv_obj_t      *s_wifi_btn_scan = NULL;
static lv_obj_t      *s_wifi_ap_list = NULL;
static lv_obj_t      *s_wifi_ta_ssid = NULL;
static lv_obj_t      *s_wifi_ta_pass = NULL;
static lv_obj_t      *s_wifi_lbl_show = NULL;
static lv_obj_t      *s_wifi_kb = NULL;
static bool           s_wifi_pass_shown = false;


/* RX Clarifier (CLAR) VFO Indicator & Long-Press Modal */
static lv_obj_t   *s_lbl_vfo_clar = NULL;
static lv_obj_t   *s_clar_modal = NULL;
static lv_obj_t   *s_clar_lbl_val = NULL;
static lv_obj_t   *s_clar_btn_toggle = NULL;
static lv_obj_t   *s_clar_lbl_toggle = NULL;
static lv_timer_t *s_clar_rep_timer = NULL;
static int8_t      s_clar_step_dir = 0;

/* Selectable HTTP server declarations & Panel/Web Config modal */
static lv_obj_t *s_btn_ip = NULL;
static lv_obj_t *s_cfg_ip_modal = NULL;
static lv_obj_t *s_cfg_ip_card = NULL;
static lv_obj_t *s_cfg_ip_lbl_ttl = NULL;
static lv_obj_t *s_cfg_ip_lbl_url = NULL;
static lv_obj_t *s_cfg_ip_lbl_st = NULL;
static lv_obj_t *s_cfg_bl_box = NULL;
static lv_obj_t *s_cfg_bl_slider = NULL;
static lv_obj_t *s_cfg_bl_lbl_val = NULL;
static char      s_net_ip_str[64] = "localhost:8080";
static ui_http_toggle_cb_t s_http_toggle_cb = NULL;
static ui_backlight_cb_t   s_backlight_cb = NULL;
static bool s_http_running = true;

/* Radio offline lockout (inactive at startup for demo; engages after rig drops offline) */
static bool s_rig_ever_online = false;
static bool s_rig_locked_offline = false;

/* Mode Selector overlay state */
static lv_obj_t *s_btn_mode = NULL;
static lv_obj_t *s_mode_cont = NULL;
static lv_obj_t *s_mode_btns[12];
static bool      s_in_mode_view = false;

/* Direct Frequency + Band Selector overlay state */
static lv_obj_t *s_freq_cont = NULL;
static lv_obj_t *s_lbl_freq_preview = NULL;
static lv_obj_t *s_lbl_freq_hint = NULL;
static lv_obj_t *s_band_btns[12];
static bool      s_in_freq_view = false;
static char      s_freq_digits[8] = "";

/* Dedicated Analog Multi-Scale Meter (RM0; + MS;) with cached RGB565 dial face */
#define AMETER_CX               494
#define AMETER_CY               470
#define AMETER_START_DEG        225.0f
#define AMETER_SPAN_DEG         90.0f
#define AMETER_R_S              412
#define AMETER_R_PO             348
#define AMETER_R_SWR            286
#define AMETER_R_ALC            228
#define AMETER_FB_X0            188
#define AMETER_FB_Y0            44
#define AMETER_FB_W             612
#define AMETER_FB_H             280
#define AMETER_MAX_LBLS         36
#define AMETER_BG_HEX           0x090D14U

/* Analog Meter PO Snappy PEP envelope + v37 2-stage S-curve mechanical needle ballistics */
#define AMETER_PO_PEP_HOLD_MS   150U
#define AMETER_PO_PEP_DECAY_MS  360.0f
#define AMETER_PO_ATK_MS        36.0f
#define AMETER_PO_DEC_MS        120.0f
#define AMETER_AMP_PEAK_HOLD_MS 2000U

typedef enum {
    AMETER_SCALE_S   = 0,
    AMETER_SCALE_PO  = 1,
    AMETER_SCALE_SWR = 2,
    AMETER_SCALE_ALC = 3,
    AMETER_SCALE_AMP = 4
} ameter_scale_t;

typedef struct {
    float    s1;
    float    pos;
    float    env;
    uint32_t hold_until_ms;
    uint32_t last_tick_ms;
    float    last_drawn_pos;
} meter_needle_phys_t;

static lv_obj_t *s_btn_ameter = NULL;
static lv_obj_t *s_lbl_ameter_btn = NULL;
static lv_obj_t *s_ameter_cont = NULL;
static lv_obj_t *s_ameter_dial = NULL;
static lv_obj_t *s_ameter_bg_img = NULL;
static uint16_t *s_ameter_bg_buf = NULL;
static lv_image_dsc_t s_ameter_bg_dsc;
static lv_obj_t *s_ameter_lbl_mode = NULL;
static lv_obj_t *s_ameter_lbl_val = NULL;
static lv_obj_t *s_ameter_needle = NULL;
static lv_obj_t *s_ameter_peak = NULL;
static lv_obj_t *s_ameter_btn_po = NULL;
static lv_obj_t *s_ameter_btn_swr = NULL;
static lv_obj_t *s_ameter_btn_alc = NULL;
static lv_obj_t *s_ameter_btn_amp = NULL;
static lv_obj_t *s_ameter_lbl_amp = NULL;

static lv_obj_t *s_ameter_lbl_objs[AMETER_MAX_LBLS];
static uint8_t   s_ameter_lbl_scale[AMETER_MAX_LBLS];
static uint32_t  s_ameter_lbl_col[AMETER_MAX_LBLS];
static int       s_ameter_lbl_cnt = 0;

/* Track PO ring labels so they dynamically switch: 0=Radio 5-150W, 1=Amp LOW 0-450W, 2=Amp HIGH 0-550W */
static int       s_ameter_po_tag_lbl_idx = -1;
static int       s_ameter_po_lbl_idx[7]  = { -1, -1, -1, -1, -1, -1, -1 };
static int       s_ameter_po_ring_mode = 0;

static lv_point_precise_t s_ameter_needle_pts[2];
static lv_point_precise_t s_ameter_peak_pts[2];

static bool      s_in_ameter_view = false;
static bool      s_ameter_amp_sel = false;
static meter_needle_phys_t s_ameter_phys;
static uint8_t   s_ameter_target_raw = 0;
static uint8_t   s_ameter_peak_raw = 0;
static uint8_t   s_ameter_last_drawn_peak = 255;
static int       s_ameter_last_peak_scale = -1;
static uint8_t   s_ameter_amp_peak_raw = 0;
static uint32_t  s_ameter_amp_peak_ms = 0;
static int       s_ameter_active_scale = -1;
static int       s_ameter_bg_rendered_scale = -1;
static int       s_ameter_bg_rendered_po_mode = -1;
static char      s_ameter_last_mode_txt[36] = "";
static uint32_t  s_ameter_last_mode_col = 0;
static char      s_ameter_last_val_txt[20] = "";
static uint32_t  s_ameter_last_val_col = 0;

/* Interactive QRM / Passband Console Overlay */
#define QRM_PLOT_X0        32
#define QRM_PLOT_X1        956
#define QRM_PLOT_W         (QRM_PLOT_X1 - QRM_PLOT_X0)
#define QRM_PLOT_Y_TOP     38
#define QRM_PLOT_Y_BASE    96
#define QRM_PLOT_Y_BOT     212
#define QRM_PLOT_BASE_H    (QRM_PLOT_Y_BOT - QRM_PLOT_Y_BASE)
#define QRM_CURVE_PTS      96
#define QRM_CONTOUR_PTS    25
#define QRM_GRID_MAX       8
#define QRM_THROTTLE_MS    70U

enum {
    QRM_SL_WIDTH = 0,
    QRM_SL_SHIFT,
    QRM_SL_CONTOUR,
    QRM_SL_NOTCH,
    QRM_SL_COUNT
};

static lv_obj_t *s_btn_amp = NULL;
static lv_obj_t *s_lbl_amp_btn = NULL;
static lv_obj_t *s_btn_amp_pwr = NULL;
static lv_obj_t *s_lbl_amp_pwr = NULL;
static bool      s_amp_long_press_consumed = false;
static bool      s_amp_pwr_long_press_consumed = false;
static bool      s_amp_wake_block_active = false;
static uint32_t  s_amp_wake_block_until_ms = 0;

/* Dedicated Amplifier Monitor Page (long-press LOW/HIGH pill; stays open during TX) */
#define AM_IN_LEDS          40
#define AM_VOLT_LEDS        30
#define AM_IDD_LEDS         30
#define AM_TEMP_LEDS        40
#define AM_FAN_LEDS         25
#define AM_VOLT_TICKS       6

/* Linear Management screen exclusive snappy single-stage decays & 2s zone-colored peak pips */
#define AM_PO_ATK_MS        25.0f
#define AM_PO_HOLD_MS       160U
#define AM_PO_DEC_MS        240.0f
#define AM_SWR_ATK_MS       30.0f
#define AM_SWR_HOLD_MS      220U
#define AM_SWR_DEC_MS       220.0f
#define AM_IN_ATK_MS        25.0f
#define AM_IN_HOLD_MS       160U
#define AM_IN_DEC_MS        220.0f
#define AM_IDD_ATK_MS       25.0f
#define AM_IDD_HOLD_MS      150U
#define AM_IDD_DEC_MS       220.0f
#define AM_DISP_GLIDE_MS    30.0f
#define AM_VOLT_GLIDE_MS    180.0f
#define AM_THERM_GLIDE_MS   180.0f
#define AM_PEAK_HOLD_MS     2000U
#define AM_PEAK_DEC_MS      180.0f
#define AM_TXT_HOLD_MS      250U
#define AM_TXT_DECAY_MS     180.0f

static lv_obj_t *s_amp_mon_cont = NULL;
static lv_obj_t *s_amp_mon_col_l = NULL;
static lv_obj_t *s_amp_mon_lbl_hdr = NULL;
static lv_obj_t *s_amp_mon_lbl_st = NULL;
static lv_obj_t *s_am_lbl_apo_title = NULL;
static lv_obj_t *s_am_lbl_apo = NULL;
static lv_obj_t *s_am_lbl_apk = NULL;
static lv_obj_t *s_am_apo_leds[AMP_PO_LEDS];
static uint8_t   s_am_apo_led_st[AMP_PO_LEDS];
static lv_obj_t *s_am_apo_ticks[AMP_PO_TICKS];
static lv_obj_t *s_am_apo_tlbls[AMP_PO_TICKS - 1];
static lv_obj_t *s_am_lbl_aswr = NULL;
static lv_obj_t *s_am_lbl_arev = NULL;
static lv_obj_t *s_am_aswr_leds[AMP_SWR_LEDS];
static uint8_t   s_am_aswr_led_st[AMP_SWR_LEDS];
static lv_obj_t *s_am_lbl_in = NULL;
static lv_obj_t *s_am_in_leds[AM_IN_LEDS];
static uint8_t   s_am_in_led_st[AM_IN_LEDS];
static lv_obj_t *s_am_lbl_volt = NULL;
static lv_obj_t *s_am_volt_leds[AM_VOLT_LEDS];
static uint8_t   s_am_volt_led_st[AM_VOLT_LEDS];
static lv_obj_t *s_am_volt_ticks[AM_VOLT_TICKS];
static lv_obj_t *s_am_volt_tlbls[AM_VOLT_TICKS];
static lv_obj_t *s_am_lbl_idd = NULL;
static lv_obj_t *s_am_idd_leds[AM_IDD_LEDS];
static uint8_t   s_am_idd_led_st[AM_IDD_LEDS];
static lv_obj_t *s_am_lbl_temp = NULL;
static lv_obj_t *s_am_temp_leds[AM_TEMP_LEDS];
static uint8_t   s_am_temp_led_st[AM_TEMP_LEDS];
static lv_obj_t *s_am_lbl_fan = NULL;
static lv_obj_t *s_am_fan_leds[AM_FAN_LEDS];
static uint8_t   s_am_fan_led_st[AM_FAN_LEDS];
static bool      s_in_amp_mon_view = false;
static int       s_am_scale_high_mode = -1;

/* RF bar ballistics + 2s peak pips */
static float     s_am_po_target = 0.0f;
static float     s_am_po_env = 0.0f;
static float     s_am_po_disp = 0.0f;
static float     s_am_po_pk = 0.0f;
static uint32_t  s_am_po_pk_until_ms = 0;
static uint16_t  s_am_last_hw_pk_x10 = 0;
static uint32_t  s_am_po_hold_until_ms = 0;

static float     s_am_swr_target = 100.0f;
static float     s_am_swr_env = 100.0f;
static float     s_am_swr_disp = 100.0f;
static float     s_am_swr_pk = 100.0f;
static uint32_t  s_am_swr_pk_until_ms = 0;
static bool      s_am_swr_has_rf = false;
static uint32_t  s_am_swr_hold_until_ms = 0;

static float     s_am_in_target = 0.0f;
static float     s_am_in_env = 0.0f;
static float     s_am_in_disp = 0.0f;
static float     s_am_in_pk = 0.0f;
static uint32_t  s_am_in_pk_until_ms = 0;
static uint32_t  s_am_in_hold_until_ms = 0;

/* PSU & Thermal bar ballistics (IDD has 2s peak pip) */
static float     s_am_idd_target = 0.0f;
static float     s_am_idd_env = 0.0f;
static float     s_am_idd_disp = 0.0f;
static float     s_am_idd_pk = 0.0f;
static uint32_t  s_am_idd_pk_until_ms = 0;
static uint32_t  s_am_idd_hold_until_ms = 0;

static float     s_am_volt_target = 0.0f;
static float     s_am_volt_disp = 0.0f;
static float     s_am_temp_target = 0.0f;
static float     s_am_temp_disp = 0.0f;
static float     s_am_fan_target = 0.0f;
static float     s_am_fan_disp = 0.0f;

static uint32_t  s_am_last_tick_ms = 0;
static txt_peak_hold_t s_ph_am_po = {0};
static txt_peak_hold_t s_ph_am_swr = { 100.0f, 0, 0 };
static txt_peak_hold_t s_ph_am_rev = {0};
static txt_peak_hold_t s_ph_am_in = {0};
static uint16_t  s_am_txt_po_raw = 0;
static uint16_t  s_am_txt_swr_raw = 100U;
static uint16_t  s_am_txt_rev_raw = 0;
static uint16_t  s_am_txt_in_raw = 0;
static uint16_t  s_am_lbl_apo_drawn = 0xFFFFU;
static uint16_t  s_am_lbl_apk_drawn = 0xFFFFU;
static uint16_t  s_am_lbl_aswr_drawn = 0xFFFFU;
static uint16_t  s_am_lbl_arev_drawn = 0xFFFFU;
static uint16_t  s_am_lbl_in_drawn = 0xFFFFU;
static int       s_am_lbl_scale_drawn = -1;

static lv_obj_t *s_btn_qrm = NULL;
static lv_obj_t *s_lbl_qrm_btn = NULL;
static lv_obj_t *s_qrm_cont = NULL;
static lv_obj_t *s_qrm_scope = NULL;
static lv_obj_t *s_qrm_lbl_mode = NULL;
static lv_obj_t *s_qrm_lbl_hud = NULL;
static lv_obj_t *s_qrm_lbl_na = NULL;
static lv_obj_t *s_qrm_pb_fill = NULL;
static lv_obj_t *s_qrm_ghost_line = NULL;
static lv_obj_t *s_qrm_curve_line = NULL;
static lv_obj_t *s_qrm_contour_line = NULL;
static lv_obj_t *s_qrm_notch_line = NULL;
static lv_obj_t *s_qrm_cw_line = NULL;

static lv_obj_t *s_qrm_grid_lines[QRM_GRID_MAX];
static lv_obj_t *s_qrm_grid_lbls[QRM_GRID_MAX];
static lv_point_precise_t s_qrm_grid_pts[QRM_GRID_MAX][2];
static lv_point_precise_t s_qrm_cw_pts[2];
static lv_point_precise_t s_qrm_ghost_pts[4];
static lv_point_precise_t s_qrm_curve_pts[QRM_CURVE_PTS];
static lv_point_precise_t s_qrm_contour_pts[QRM_CONTOUR_PTS];
static lv_point_precise_t s_qrm_notch_pts[5];

static lv_obj_t *s_qrm_sliders[QRM_SL_COUNT];
static lv_obj_t *s_qrm_val_lbls[QRM_SL_COUNT];
static lv_obj_t *s_qrm_btn_contour = NULL;
static lv_obj_t *s_qrm_btn_ctr_dn = NULL;
static lv_obj_t *s_qrm_btn_ctr_up = NULL;
static lv_obj_t *s_qrm_btn_notch = NULL;
static lv_obj_t *s_qrm_btn_nb = NULL;
static lv_obj_t *s_qrm_btn_dnf = NULL;
static lv_obj_t *s_qrm_lbl_p1 = NULL;
static lv_obj_t *s_qrm_lbl_p2 = NULL;

static bool      s_in_qrm_view = false;
static bool      s_qrm_last_cw = false;
static uint8_t   s_qrm_drag_mask = 0;
static uint32_t  s_qrm_last_tx_ms[QRM_SL_COUNT];

/* Local DSP mirror for instant 60 FPS scope response (synced on open & preset scans only) */
static struct {
    int16_t  shift_hz;
    uint8_t  width_idx;
    bool     contour_on;
    uint16_t contour_hz;
    int8_t   contour_lvl;
    uint8_t  contour_width;
    bool     notch_on;
    uint16_t notch_hz;
    bool     nb_on;
    bool     dnf_on;
    char     mode_str[12];
} s_qrm_loc = {
    .shift_hz = 0, .width_idx = 0, .contour_on = false, .contour_hz = 1500,
    .contour_lvl = -15, .contour_width = 10,
    .notch_on = false, .notch_hz = 1500, .nb_on = false, .dnf_on = false,
    .mode_str = "USB"
};

/* Volatile SSB DSP Scissor Quick-Recall (FLAT / DSP1 / DSP2) */
#define SCISSOR_SYNC_REQ_MASK (CAT_DSP_BIT_SHIFT | CAT_DSP_BIT_WIDTH | \
                               CAT_DSP_BIT_CONTOUR_ON | CAT_DSP_BIT_CONTOUR_HZ | \
                               CAT_DSP_BIT_CONTOUR_LVL | \
                               CAT_DSP_BIT_NOTCH_ON | CAT_DSP_BIT_NOTCH_HZ)
#define SCISSOR_SAVE_TMO_MS   1100U
#define SCISSOR_FLASH_MS      300U

typedef struct {
    bool     populated;
    uint8_t  width_idx;
    int16_t  shift_hz;
    bool     contour_on;
    uint16_t contour_hz;
    int8_t   contour_lvl;
    bool     notch_on;
    uint16_t notch_hz;
    bool     clar_rx_on;
    int16_t  clar_offset_hz;
} dsp_scissor_slot_t;

static dsp_scissor_slot_t s_scissor_slots[2];
static uint8_t   s_scissor_slot = 1;            /* 0 = FLAT, 1 = DSP1, 2 = DSP2 */
static uint8_t   s_scissor_save_slot = 0;       /* 0 = idle, 1..2 = readback pending */
static uint16_t  s_scissor_save_mask = 0;
static uint32_t  s_scissor_save_deadline_ms = 0;
static uint32_t  s_scissor_flash_until_ms = 0;
static lv_obj_t *s_qrm_btn_scissor = NULL;
static lv_obj_t *s_qrm_lbl_scissor = NULL;
static lv_obj_t *s_scope_btn_scissor = NULL;
static lv_obj_t *s_scope_lbl_scissor = NULL;

static void scissor_refresh_ui(void);
static void scissor_commit_save(const cat_rig_state_t *st, uint32_t now_ms);
static void set_qrm_overlay(bool open);
static void set_scope_overlay(bool open);
static void set_amp_mon_overlay(bool open);
static void amp_mon_tick(uint32_t now_ms);

/* RTL-SDR IF Panadapter & Waterfall Overlay */
#define SCOPE_SPEC_W       960
#define SCOPE_SPEC_H       80
#define SCOPE_WF_W         960
#define SCOPE_WF_H         256
#define SCOPE_AXIS_MAX_LBLS 32

static lv_obj_t *s_btn_scope = NULL;
static lv_obj_t *s_lbl_scope_btn = NULL;
static lv_obj_t *s_scope_cont = NULL;
static lv_obj_t *s_scope_lbl_hdr = NULL;
static lv_obj_t *s_scope_lbl_src = NULL;
static lv_obj_t *s_scope_spec_img = NULL;
static lv_obj_t *s_scope_wf_img = NULL;
static lv_obj_t *s_scope_axis_lbls[SCOPE_AXIS_MAX_LBLS];
static lv_obj_t *s_scope_btn_gain = NULL;
static lv_obj_t *s_scope_lbl_gain = NULL;
static lv_obj_t *s_scope_btn_floor = NULL;
static lv_obj_t *s_scope_lbl_floor = NULL;
static lv_obj_t *s_scope_btn_wf = NULL;
static lv_obj_t *s_scope_lbl_wf = NULL;
static lv_obj_t *s_scope_cfg_modal = NULL;
static lv_obj_t *s_scope_btn_hires = NULL;
static lv_obj_t *s_scope_lbl_hires = NULL;
static bool      s_scope_hi_res = true;
static bool      s_scope_hi_res_inited = false;
static uint32_t  s_scope_rem_last_seq = 0;
static remote_scope_frame_t s_scope_rem_frame;
static bool      s_scope_rem_avail = false;
static lv_obj_t *s_scope_btn_row = NULL;
static lv_obj_t *s_scope_btn_objs[MAX_SCOPE_BUTTONS];
static lv_obj_t *s_scope_btn_state_lbls[MAX_SCOPE_BUTTONS];
static bool      s_scope_available = true;
static void realign_footer_pills(void);
static void reload_scope_buttons(void);
static void refresh_scope_button_visuals(void);

/* Scope Bezel Mini RX S-Meter (cached RGB565 dial + 2-stage S-curve needle) */
#define SCOPE_SM_CX        135.0f
#define SCOPE_SM_CY        346.0f
#define SCOPE_SM_R         320.0f
#define SCOPE_SM_START_DEG 250.0f
#define SCOPE_SM_SPAN_DEG  40.0f
#define SCOPE_SM_FB_X0     18
#define SCOPE_SM_FB_Y0     16
#define SCOPE_SM_FB_W      234
#define SCOPE_SM_FB_H      40
static lv_obj_t *s_scope_sm_bg_img = NULL;
static uint16_t *s_scope_sm_bg_buf = NULL;
static lv_image_dsc_t s_scope_sm_bg_dsc;
static lv_obj_t *s_scope_sm_needle = NULL;
static lv_obj_t *s_scope_sm_peak = NULL;
static lv_point_precise_t s_scope_sm_needle_pts[2];
static lv_point_precise_t s_scope_sm_peak_pts[2];
static meter_needle_phys_t s_scope_sm_phys;
static uint8_t   s_scope_sm_target_raw = 0;
static uint8_t   s_scope_sm_peak_raw = 0;
static uint8_t   s_scope_sm_last_drawn_peak = 255;
static void scope_smeter_update_geom(bool force_needle, bool force_peak);
static void scope_smeter_ensure_bg(void);

static uint16_t *s_scope_spec_buf = NULL;
static uint16_t *s_scope_wf_buf = NULL;
static lv_image_dsc_t s_scope_spec_dsc;
static lv_image_dsc_t s_scope_wf_dsc;
static scope_spectrum_t s_scope_snap;
static uint32_t  s_scope_last_seq = 0;
static uint32_t  s_scope_wf_last_ms = 0;
static uint8_t   s_scope_wf_acc[SCOPE_DISP_W];
static uint8_t   s_scope_wf_acc_valid[SCOPE_DISP_W];
static bool      s_scope_wf_acc_has_data = false;
static uint32_t  s_scope_disp_min_hz = 14000000U;
static uint32_t  s_scope_disp_max_hz = 14350000U;
static uint32_t  s_scope_active_rate = 1024000U;
static int       s_scope_active_band = -1;
static bool      s_in_scope_view = false;
static bool      s_scope_open_pending = false;
static uint32_t  s_scope_open_due_ms = 0;
static bool      s_scope_ack_yellow = false;
static uint32_t  s_scope_ack_until_ms = 0;
static ui_scope_cfg_cb_t s_scope_cfg_cb = NULL;

static void scope_refresh_pill_style(void);

void ui_panel_set_scope_cfg_cb(ui_scope_cfg_cb_t cb)
{
    s_scope_cfg_cb = cb;
}

static void realign_footer_pills(void)
{
    if (!s_btn_ameter) return;
    const panel_cfg_t *cfg = btn_store_get_cfg();
    lv_obj_align(s_btn_ameter, LV_ALIGN_RIGHT_MID, -6, 0);
    lv_obj_t *prev = s_btn_ameter;

    if (s_btn_scope) {
        bool sc_ok = (cfg->remote.role == REMOTE_ROLE_LOCAL)  ? s_scope_available :
                     (cfg->remote.role == REMOTE_ROLE_CLIENT) ? s_scope_rem_avail : false;
        if (sc_ok) {
            lv_obj_remove_flag(s_btn_scope, LV_OBJ_FLAG_HIDDEN);
            lv_obj_align_to(s_btn_scope, prev, LV_ALIGN_OUT_LEFT_MID, -8, 0);
            prev = s_btn_scope;
        } else {
            lv_obj_add_flag(s_btn_scope, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (s_btn_qrm) {
        lv_obj_align_to(s_btn_qrm, prev, LV_ALIGN_OUT_LEFT_MID, -8, 0);
        prev = s_btn_qrm;
    }
    if (s_btn_amp_pwr) {
        if (cfg->amp.enabled) {
            lv_obj_remove_flag(s_btn_amp_pwr, LV_OBJ_FLAG_HIDDEN);
            lv_obj_align_to(s_btn_amp_pwr, prev, LV_ALIGN_OUT_LEFT_MID, -8, 0);
            prev = s_btn_amp_pwr;
        } else {
            lv_obj_add_flag(s_btn_amp_pwr, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (s_btn_amp) {
        if (cfg->amp.enabled) {
            lv_obj_remove_flag(s_btn_amp, LV_OBJ_FLAG_HIDDEN);
            lv_obj_align_to(s_btn_amp, prev, LV_ALIGN_OUT_LEFT_MID, -8, 0);
        } else {
            lv_obj_add_flag(s_btn_amp, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

void ui_panel_set_scope_available(bool available)
{
    s_scope_available = available;
    if (!available && s_scope_open_pending) {
        s_scope_open_pending = false;
        s_scope_ack_yellow = false;
        scope_refresh_pill_style();
    }
    realign_footer_pills();
}

/* High-SWR Disarm Flashing Alarm Overlay */
static lv_obj_t *s_swr_alarm_cont = NULL;
static lv_obj_t *s_lbl_swr_alarm_title = NULL;
static lv_obj_t *s_lbl_swr_alarm_val = NULL;
static lv_obj_t *s_lbl_swr_alarm_sub = NULL;
static bool      s_in_swr_alarm = false;

/* Touch-Only Display Standby Shield */
static lv_obj_t       *s_sleep_shield = NULL;
static ui_standby_cb_t s_standby_cb = NULL;
static bool            s_sleeping = false;

typedef struct {
    const char *label;      /* Button text */
    const char *match_alt;  /* Short alias in case cat_engine uses CW-L / DATA-U etc. */
    const char *cmd;        /* FT-991A CAT command */
    uint32_t    accent_hex; /* Family accent color */
} mode_def_t;

static const mode_def_t k_modes[12] = {
    /* Row 1: Voice (Blue / Teal) */
    { "LSB",      "LSB",     "MD01;", 0x29B6F6 },
    { "USB",      "USB",     "MD02;", 0x29B6F6 },
    { "AM",       "AM",      "MD05;", 0x26C6DA },
    /* Row 2: CW & FM (Amber / Cyan) */
    { "CW-LSB",   "CW-L",    "MD07;", 0xFFB300 },
    { "CW-USB",   "CW-U",    "MD03;", 0xFFB300 },
    { "FM",       "FM",      "MD04;", 0x26A69A },
    /* Row 3: RTTY & Digital Voice (Purple / Pink) */
    { "RTTY-LSB", "RTTY-L",  "MD06;", 0xAB47BC },
    { "RTTY-USB", "RTTY-U",  "MD09;", 0xAB47BC },
    { "C4FM",     "C4FM",    "MD0E;", 0xEC407A },
    /* Row 4: DATA Modes (Indigo) */
    { "DATA-LSB", "DATA-L",  "MD08;", 0x5C6BC0 },
    { "DATA-USB", "DATA-U",  "MD0C;", 0x5C6BC0 },
    { "DATA-FM",  "DATA-FM", "MD0A;", 0x5C6BC0 },
};

typedef struct {
    const char *label;      /* Button text (MHz) */
    const char *cmd;        /* FT-991A BS CAT command (BS02 & BS11..14 are non-ham/unused) */
    uint32_t    min_hz;     /* Lower band edge for active highlight */
    uint32_t    max_hz;     /* Upper band edge for active highlight */
    uint32_t    accent_hex; /* Band-group border color */
} band_def_t;

static const band_def_t k_bands[12] = {
    /* Row 1: Low HF (Sky Blue) */
    { "1.8", "BS00;",   1800000UL,   2000000UL, 0x29B6F6 },
    { "3.5", "BS01;",   3500000UL,   4000000UL, 0x29B6F6 },
    { "7.0", "BS03;",   7000000UL,   7300000UL, 0x29B6F6 },
    /* Row 2: Mid HF (Teal / Cyan) */
    { "10",  "BS04;",  10100000UL,  10150000UL, 0x26C6DA },
    { "14",  "BS05;",  14000000UL,  14350000UL, 0x26C6DA },
    { "18",  "BS06;",  18068000UL,  18168000UL, 0x26C6DA },
    /* Row 3: Upper HF (Indigo / Violet) */
    { "21",  "BS07;",  21000000UL,  21450000UL, 0x7E57C2 },
    { "24",  "BS08;",  24890000UL,  24990000UL, 0x7E57C2 },
    { "28",  "BS09;",  28000000UL,  29700000UL, 0x7E57C2 },
    /* Row 4: VHF / UHF (Amber / Coral) */
    { "50",  "BS10;",  50000000UL,  54000000UL, 0xFFB300 },
    { "144", "BS15;", 144000000UL, 148000000UL, 0xFF7043 },
    { "430", "BS16;", 420000000UL, 450000000UL, 0xEC407A },
};

static void set_standby_state(bool sleep_now)
{
    if (s_sleeping == sleep_now) return;
    s_sleeping = sleep_now;
    if (s_sleep_shield) {
        if (sleep_now) {
            lv_obj_remove_flag(s_sleep_shield, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(s_sleep_shield);
        } else {
            lv_obj_add_flag(s_sleep_shield, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (s_standby_cb) {
        s_standby_cb(sleep_now);
    }
}

void ui_panel_set_standby_cb(ui_standby_cb_t cb)
{
    s_standby_cb = cb;
}

static void ameter_update_needle_geom(bool force_needle, bool force_peak);
static bool meter_phys_step(meter_needle_phys_t *p, float raw_target, uint32_t now_ms,
                            bool use_pep, uint32_t hold_ms, float env_dec_ms,
                            float tau_atk, float tau_dec);

static void scope_render_tick(void);
static void dual_amp_led_tick(uint32_t now_ms);
static void radio_tx_led_tick(uint32_t now_ms);

void ui_panel_tick(void)
{
    if (lv_display_get_default() == NULL) {
        return;
    }
    if (s_scissor_save_slot > 0U || s_scissor_flash_until_ms != 0U) {
        uint32_t now_ms = lv_tick_get();
        if (s_scissor_save_slot > 0U && (int32_t)(now_ms - s_scissor_save_deadline_ms) >= 0) {
            scissor_commit_save(cat_engine_get_state(), now_ms);
        }
        if (s_scissor_flash_until_ms != 0U && (int32_t)(now_ms - s_scissor_flash_until_ms) >= 0) {
            s_scissor_flash_until_ms = 0U;
            scissor_refresh_ui();
        }
    }
    if (s_scope_open_pending) {
        uint32_t now_ms = lv_tick_get();
        if (s_rig_locked_offline || s_in_tx_view || s_in_swr_alarm) {
            s_scope_open_pending = false;
            s_scope_ack_yellow = false;
            scope_refresh_pill_style();
        } else if ((int32_t)(now_ms - s_scope_open_due_ms) >= 0) {
            s_scope_open_pending = false;
            set_scope_overlay(true);
        }
    }
    if (s_scope_ack_yellow && !s_scope_open_pending) {
        uint32_t now_ms = lv_tick_get();
        if ((int32_t)(now_ms - s_scope_ack_until_ms) >= 0) {
            s_scope_ack_yellow = false;
            scope_refresh_pill_style();
        }
    }
    if (s_in_scope_view && !s_in_tx_view) {
        scope_render_tick();
        if (s_scope_sm_needle) {
            uint32_t now_ms = lv_tick_get();
            if (meter_phys_step(&s_scope_sm_phys, (float)s_scope_sm_target_raw, now_ms,
                                false, 0U, 0.0f, 45.0f, 140.0f)) {
                scope_smeter_update_geom(false, false);
            }
        }
    }
    if (s_in_amp_mon_view) {
        amp_mon_tick(lv_tick_get());
    }
    if (s_in_tx_view) {
        uint32_t tx_now_ms = lv_tick_get();
        radio_tx_led_tick(tx_now_ms);
        if (s_tx_dual_cont && !lv_obj_has_flag(s_tx_dual_cont, LV_OBJ_FLAG_HIDDEN)) {
            dual_amp_led_tick(tx_now_ms);
        }
    }
    if (s_in_ameter_view && s_ameter_needle) {
        uint32_t now_ms = lv_tick_get();
        bool peak_dirty = false;
        if (s_ameter_active_scale == AMETER_SCALE_AMP &&
            s_ameter_amp_peak_raw > s_ameter_target_raw &&
            (now_ms - s_ameter_amp_peak_ms) >= AMETER_AMP_PEAK_HOLD_MS) {
            s_ameter_amp_peak_raw = s_ameter_target_raw;
            s_ameter_amp_peak_ms = now_ms;
            s_ameter_peak_raw = s_ameter_amp_peak_raw;
            peak_dirty = true;
        }

        bool     use_pep = (s_ameter_active_scale == AMETER_SCALE_PO ||
                            s_ameter_active_scale == AMETER_SCALE_AMP);
        uint32_t hold_ms = use_pep ? AMETER_PO_PEP_HOLD_MS : 0U;
        float    env_dec = use_pep ? AMETER_PO_PEP_DECAY_MS : 0.0f;
        float    tau_atk = use_pep ? AMETER_PO_ATK_MS : 45.0f;
        float    tau_dec = use_pep ? AMETER_PO_DEC_MS : 140.0f;

        bool moved = meter_phys_step(&s_ameter_phys, (float)s_ameter_target_raw, now_ms,
                                     use_pep, hold_ms, env_dec, tau_atk, tau_dec);
        if (moved || peak_dirty) {
            ameter_update_needle_geom(false, peak_dirty);
        }
    }

    uint32_t timeout_min = btn_store_get_cfg()->sleep_timeout_min;
    if (timeout_min == 0 || s_sleeping || s_in_tx_view || s_in_swr_alarm) {
        return;
    }

    /* LVGL tracks exact milliseconds since the last touch/pointer input */
    uint32_t inactive_ms = lv_display_get_inactive_time(NULL);
    uint32_t limit_ms = timeout_min * 60000UL;
    if (inactive_ms >= limit_ms) {
        set_standby_state(true);
    }
}

static void sleep_shield_event_cb(lv_event_t *e)
{
    (void)e;
    if (!s_sleeping) return;
    lv_indev_t *indev = lv_indev_active();
    if (indev) {
        lv_indev_wait_release(indev);
    }
    set_standby_state(false);
}

static void swr_alarm_reset_cb(lv_event_t *e)
{
    (void)e;
    cat_engine_reset_swr_trip();
}

static void refresh_tx_button_visuals(void)
{
    int count = 0;
    cat_btn_t *txb = btn_store_get_tx_buttons(&count);

    for (int i = 0; i < count && i < MAX_TX_BUTTONS; i++) {
        lv_obj_t *obj = s_tx_btn_objs[i];
        lv_obj_t *sub = s_tx_btn_state_lbls[i];
        if (!obj) continue;

        cat_btn_t *b = &txb[i];
        bool locked = b->amp_stby_only && !amp_client_is_standby_allowed();
        if (locked) {
            lv_obj_set_style_bg_color(obj, lv_color_hex(0x262B33), 0);
            lv_obj_set_style_border_color(obj, lv_color_hex(0x37474F), 0);
            lv_obj_set_style_border_width(obj, 1, 0);
            lv_obj_set_style_opa(obj, LV_OPA_50, 0);
            lv_obj_add_state(obj, LV_STATE_DISABLED);
            continue;
        }
        lv_obj_remove_state(obj, LV_STATE_DISABLED);
        lv_obj_set_style_opa(obj, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(obj, lv_color_hex(b->color_hex), 0);

        if (b->type == BTN_TYPE_MULTISTATE && b->state_count >= 2) {
            bool polled = (b->poll_sec > 0 && b->poll_cmd[0] != '\0');
            bool active = (b->cur_state > 0);
            if (active) {
                lv_obj_set_style_border_color(obj, lv_color_hex(0x00E676), 0);
                lv_obj_set_style_border_width(obj, 4, 0);
            } else {
                lv_obj_set_style_border_width(obj, 0, 0);
            }
            if (sub) {
                if (b->cur_state >= 0 && b->cur_state < b->state_count) {
                    lv_label_set_text(sub, b->states[b->cur_state].label);
                    lv_obj_set_style_text_color(sub,
                        active ? lv_color_hex(0x00E676) : lv_color_hex(0xCFD8DC), 0);
                } else if (!polled) {
                    lv_label_set_text(sub, b->states[0].label);
                    lv_obj_set_style_text_color(sub, lv_color_hex(0x90A4AE), 0);
                } else {
                    lv_label_set_text(sub, "---");
                    lv_obj_set_style_text_color(sub, lv_color_hex(0x90A4AE), 0);
                }
            }
        }
    }
}

static void refresh_button_visuals(void)
{
    int count = 0;
    cat_btn_t *btns = btn_store_get_all(&count);
    if (!btns) return;
    int active_bank = btn_store_get_active_bank();
    const cat_rig_state_t *st = cat_engine_get_state();

    for (int i = 0; i < count && i < MAX_PANEL_BUTTONS; i++) {
        lv_obj_t *obj = s_btn_objs[i];
        lv_obj_t *sub = s_btn_state_lbls[i];
        if (!obj) continue;

        cat_btn_t *b = &btns[i];
        bool locked = s_rig_locked_offline || (b->amp_stby_only && !amp_client_is_standby_allowed());
        if (locked) {
            lv_obj_set_style_bg_color(obj, lv_color_hex(0x262B33), 0);
            lv_obj_set_style_border_color(obj, lv_color_hex(0x37474F), 0);
            lv_obj_set_style_border_width(obj, 1, 0);
            lv_obj_set_style_opa(obj, LV_OPA_50, 0);
            lv_obj_add_state(obj, LV_STATE_DISABLED);
            continue;
        }
        lv_obj_remove_state(obj, LV_STATE_DISABLED);
        lv_obj_set_style_opa(obj, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(obj, lv_color_hex(b->color_hex), 0);

        if (b->type == BTN_TYPE_DVS) {
            bool running = st && st->dvs_active &&
                           st->dvs_bank == active_bank &&
                           st->dvs_btn == i;
            if (running) {
                lv_obj_add_state(obj, LV_STATE_CHECKED);
                lv_obj_set_style_border_color(obj,
                    st->dvs_in_tx ? lv_color_hex(0xFF3B30) : lv_color_hex(0x00E676), 0);
                lv_obj_set_style_border_width(obj, 4, 0);
                lv_obj_set_style_bg_opa(obj, LV_OPA_70, 0);
                if (sub) {
                    if (st->dvs_in_tx) {
                        lv_label_set_text_fmt(sub, "TX CH%u", (unsigned)b->dvs_channel);
                        lv_obj_set_style_text_color(sub, lv_color_hex(0xFF8A80), 0);
                    } else {
                        lv_label_set_text_fmt(sub, "NEXT %us", (unsigned)st->dvs_rem_sec);
                        lv_obj_set_style_text_color(sub, lv_color_hex(0x00E676), 0);
                    }
                }
            } else {
                lv_obj_remove_state(obj, LV_STATE_CHECKED);
                lv_obj_set_style_border_width(obj, 0, 0);
                lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, 0);
                if (sub) {
                    lv_label_set_text_fmt(sub, "CH%u  %us",
                                          (unsigned)b->dvs_channel,
                                          (unsigned)b->dvs_pause_sec);
                    lv_obj_set_style_text_color(sub, lv_color_hex(0xCFD8DC), 0);
                }
            }
        } else if (b->type == BTN_TYPE_MULTISTATE && b->state_count >= 2) {
            bool active = (b->cur_state > 0);
            if (active) {
                lv_obj_set_style_border_color(obj, lv_color_hex(0x00E676), 0);
                lv_obj_set_style_border_width(obj, 4, 0);
            } else {
                lv_obj_set_style_border_width(obj, 0, 0);
            }

            if (sub) {
                if (b->cur_state >= 0 && b->cur_state < b->state_count) {
                    lv_label_set_text(sub, b->states[b->cur_state].label);
                    lv_obj_set_style_text_color(sub,
                        active ? lv_color_hex(0x00E676) : lv_color_hex(0xCFD8DC), 0);
                } else {
                    lv_label_set_text(sub, "---");
                    lv_obj_set_style_text_color(sub, lv_color_hex(0x90A4AE), 0);
                }
            }
        } else if (b->state_count > 0 && (strcmp(b->states[0].cmd, "REV;") == 0 || strcmp(b->states[0].cmd, "REV") == 0)) {
            if (st && st->rev_active) {
                lv_obj_set_style_border_color(obj, lv_color_hex(0xFF9800), 0);
                lv_obj_set_style_border_width(obj, 4, 0);
            } else {
                lv_obj_set_style_border_width(obj, 0, 0);
            }
        }
    }
}

static void pwr_btn_event_cb(lv_event_t *e)
{
    (void)e;
    const panel_cfg_t *cfg = btn_store_get_cfg();
    const cat_rig_state_t *st = cat_engine_get_state();
    if (!cfg->pwr.enabled) return;

    const char *cmd = (st && st->online) ? cfg->pwr.cmd_off : cfg->pwr.cmd_on;
    if (cmd && cmd[0] != '\0') {
        if (s_tx_cb) s_tx_cb(cmd);
        else cat_engine_send_cmd(cmd);
    }
}

void ui_panel_set_http_toggle_cb(ui_http_toggle_cb_t cb)
{
    s_http_toggle_cb = cb;
}

static void realign_header_pills(void);
static void realign_vfo_and_clar(void);

static void refresh_cfg_ip_modal(void)
{
    bool has_bl = (s_backlight_cb != NULL);
    if (s_cfg_ip_card) {
        lv_obj_set_size(s_cfg_ip_card, has_bl ? 500 : 480, has_bl ? 320 : 220);
        lv_obj_center(s_cfg_ip_card);
    }
    if (s_cfg_ip_lbl_ttl) {
        lv_label_set_text(s_cfg_ip_lbl_ttl,
            has_bl ? "PANEL & WEB CONFIG" : "WEB CONFIGURATOR");
    }
    if (s_cfg_ip_lbl_url) {
        lv_label_set_text_fmt(s_cfg_ip_lbl_url, "http://%s", s_net_ip_str);
        lv_obj_set_style_text_color(s_cfg_ip_lbl_url,
            lv_color_hex(s_http_running ? 0x00E676 : 0x90A4AE), 0);
        if (has_bl) lv_obj_align(s_cfg_ip_lbl_url, LV_ALIGN_TOP_MID, 0, 36);
        else        lv_obj_align(s_cfg_ip_lbl_url, LV_ALIGN_CENTER, 0, -14);
    }
    if (s_cfg_ip_lbl_st) {
        lv_label_set_text(s_cfg_ip_lbl_st,
            s_http_running ? "Server: RUNNING" : "Server: STOPPED");
        lv_obj_set_style_text_color(s_cfg_ip_lbl_st,
            lv_color_hex(s_http_running ? 0x90CAF9 : 0x78909C), 0);
        if (has_bl) lv_obj_align(s_cfg_ip_lbl_st, LV_ALIGN_TOP_MID, 0, 76);
        else        lv_obj_align(s_cfg_ip_lbl_st, LV_ALIGN_CENTER, 0, 22);
    }
    if (s_cfg_bl_box) {
        if (has_bl) {
            lv_obj_remove_flag(s_cfg_bl_box, LV_OBJ_FLAG_HIDDEN);
            uint8_t pct = btn_store_get_cfg()->backlight_pct;
            if (pct < BACKLIGHT_MIN_PCT) pct = BACKLIGHT_MIN_PCT;
            if (pct > BACKLIGHT_MAX_PCT) pct = BACKLIGHT_MAX_PCT;
            if (s_cfg_bl_slider) {
                lv_slider_set_value(s_cfg_bl_slider, (int32_t)pct, LV_ANIM_OFF);
            }
            if (s_cfg_bl_lbl_val) {
                lv_label_set_text_fmt(s_cfg_bl_lbl_val, "%u%%", (unsigned)pct);
            }
        } else {
            lv_obj_add_flag(s_cfg_bl_box, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

void ui_panel_set_backlight_cb(ui_backlight_cb_t cb)
{
    s_backlight_cb = cb;
    refresh_cfg_ip_modal();
}

static void ui_panel_set_http_running(bool running)
{
    s_http_running = running;
    uint32_t col = running ? 0x00E676 : 0x78909C;
    uint32_t bg  = running ? 0x0B291B : 0x1C222D;

    if (s_lbl_ip) {
        lv_label_set_text(s_lbl_ip, LV_SYMBOL_SETTINGS);
        lv_obj_set_style_text_color(s_lbl_ip, lv_color_hex(col), 0);
    }
    if (s_btn_ip) {
        lv_obj_set_style_bg_color(s_btn_ip, lv_color_hex(bg), 0);
        lv_obj_set_style_border_color(s_btn_ip, lv_color_hex(col), 0);
    }
    realign_header_pills();
    refresh_cfg_ip_modal();
}

static void realign_header_pills(void)
{
    if (!s_btn_ip || !s_af_pill || !s_state_pill || !s_btn_mode) return;
    bool hide_af = btn_store_get_cfg()->remote.no_audio;
    lv_obj_update_layout(s_btn_ip);
    lv_obj_align(s_btn_ip, LV_ALIGN_RIGHT_MID, 0, 0);
    if (hide_af) {
        lv_obj_add_flag(s_af_pill, LV_OBJ_FLAG_HIDDEN);
        lv_obj_align_to(s_state_pill, s_btn_ip, LV_ALIGN_OUT_LEFT_MID, -8, 0);
    } else {
        lv_obj_remove_flag(s_af_pill, LV_OBJ_FLAG_HIDDEN);
        lv_obj_align_to(s_af_pill, s_btn_ip, LV_ALIGN_OUT_LEFT_MID, -8, 0);
        lv_obj_align_to(s_state_pill, s_af_pill, LV_ALIGN_OUT_LEFT_MID, -8, 0);
    }
    lv_obj_align_to(s_btn_mode, s_state_pill, LV_ALIGN_OUT_LEFT_MID, -8, 0);
    if (s_btn_wifi) {
        lv_obj_align_to(s_btn_wifi, s_btn_mode, LV_ALIGN_OUT_LEFT_MID, -8, 0);
        if (s_step_pill) {
            lv_obj_align_to(s_step_pill, s_btn_wifi, LV_ALIGN_OUT_LEFT_MID, -8, 0);
        }
    }
    realign_vfo_and_clar();
}

static bool vfo_step_is_fm_mode(const char *mode_str)
{
    if (!mode_str) return false;
    return (strcmp(mode_str, "FM") == 0 ||
            strcmp(mode_str, "FM-N") == 0 ||
            strcmp(mode_str, "DATA-FM") == 0 ||
            strcmp(mode_str, "C4FM") == 0);
}

static void vfo_step_btn_cb(lv_event_t *e)
{
    if (s_rig_locked_offline) return;
    const cat_rig_state_t *st = cat_engine_get_state();
    if (!st || !st->online || st->is_tx || st->swr_tripped || st->vfo_a_hz == 0U) return;

    int32_t dir = (int32_t)(intptr_t)lv_event_get_user_data(e);
    if (dir == 0) return;

    int32_t step_hz = vfo_step_is_fm_mode(st->mode_str) ? 10000 : 1000;
    uint32_t now_ms = lv_tick_get();
    uint32_t base_hz = st->vfo_a_hz;
    if (s_vfo_step_pending_hz != 0U &&
        st->vfo_a_hz == s_vfo_step_base_hz &&
        (now_ms - s_vfo_step_last_ms) < 500U) {
        base_hz = s_vfo_step_pending_hz;
    }

    int64_t next_hz = (int64_t)base_hz + (int64_t)dir * (int64_t)step_hz;
    if (next_hz < 30000)     next_hz = 30000;
    if (next_hz > 470000000) next_hz = 470000000;

    s_vfo_step_base_hz    = st->vfo_a_hz;
    s_vfo_step_pending_hz = (uint32_t)next_hz;
    s_vfo_step_last_ms    = now_ms;

    char cmd[24];
    snprintf(cmd, sizeof(cmd), "FA%09lu;IF;", (unsigned long)next_hz);
    if (s_tx_cb) s_tx_cb(cmd);
    else cat_engine_send_cmd(cmd);
}

static void refresh_af_gain_label(void)
{
    if (!s_lbl_af_val) return;
    uint16_t pct = audio_bridge_get_rx_gain_pct();
    uint32_t col;
    const char *sym;
    if (pct == 0U) {
        col = 0x90A4AEU;
        sym = LV_SYMBOL_PAUSE;
    } else if (pct <= 250U) {
        col = 0x90CAF9U;
        sym = LV_SYMBOL_MUTE;
    } else if (pct <= 500U) {
        col = 0xFFD54FU;
        sym = LV_SYMBOL_VOLUME_MID;
    } else {
        col = 0xFF8A65U;
        sym = LV_SYMBOL_VOLUME_MAX;
    }
    lv_label_set_text(s_lbl_af_val, sym);
    lv_obj_set_style_text_color(s_lbl_af_val, lv_color_hex(col), 0);
}

static void af_gain_step_cb(lv_event_t *e)
{
    int32_t delta = (int32_t)(intptr_t)lv_event_get_user_data(e);
    int32_t cur = (int32_t)audio_bridge_get_rx_gain_pct();
    int32_t next = cur + delta;
    if (next < (int32_t)AUDIO_BRIDGE_RX_GAIN_MIN_PCT) next = (int32_t)AUDIO_BRIDGE_RX_GAIN_MIN_PCT;
    if (next > (int32_t)AUDIO_BRIDGE_RX_GAIN_MAX_PCT) next = (int32_t)AUDIO_BRIDGE_RX_GAIN_MAX_PCT;
    if (next != cur) {
        if (next == 0 && cur > 0) {
            s_af_saved_gain_pct = (uint16_t)cur;
        }
        audio_bridge_set_rx_gain_pct((uint16_t)next);
        refresh_af_gain_label();
    }
}

static void af_mute_toggle_cb(lv_event_t *e)
{
    (void)e;
    uint16_t cur = audio_bridge_get_rx_gain_pct();
    if (cur > 0U) {
        s_af_saved_gain_pct = cur;
        audio_bridge_set_rx_gain_pct(0U);
    } else {
        uint16_t restore = (s_af_saved_gain_pct > 0U)
                               ? s_af_saved_gain_pct
                               : AUDIO_BRIDGE_RX_GAIN_DEFAULT_PCT;
        audio_bridge_set_rx_gain_pct(restore);
    }
    refresh_af_gain_label();
}

static void cfg_ip_modal_close_cb(lv_event_t *e)
{
    (void)e;
    if (s_cfg_ip_modal) {
        lv_obj_add_flag(s_cfg_ip_modal, LV_OBJ_FLAG_HIDDEN);
    }
}

static void cfg_ip_modal_backdrop_cb(lv_event_t *e)
{
    if (lv_event_get_target(e) == s_cfg_ip_modal) {
        lv_obj_add_flag(s_cfg_ip_modal, LV_OBJ_FLAG_HIDDEN);
    }
}

static void ip_btn_short_click_cb(lv_event_t *e)
{
    (void)e;
    bool next = !s_http_running;
    btn_store_get_cfg()->http_enabled = next;
    ui_panel_set_http_running(next);
    if (s_http_toggle_cb) {
        s_http_toggle_cb(next);
    }
}

static void ip_btn_long_press_cb(lv_event_t *e)
{
    (void)e;
    if (s_cfg_ip_modal) {
        refresh_cfg_ip_modal();
        lv_obj_remove_flag(s_cfg_ip_modal, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_cfg_ip_modal);
    }
}

static void tx_btn_event_cb(lv_event_t *e)
{
    const cat_rig_state_t *st = cat_engine_get_state();
    if (st && st->swr_tripped) return;

    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    int count = 0;
    cat_btn_t *txb = btn_store_get_tx_buttons(&count);
    if (idx < 0 || idx >= count || !txb[idx].enabled) return;

    cat_btn_t *btn = &txb[idx];
    if (btn->amp_stby_only && !amp_client_is_standby_allowed()) return;
    const char *cmd = NULL;

    if (btn->type == BTN_TYPE_MULTISTATE && btn->state_count >= 2) {
        int next = (btn->cur_state < 0) ? 0 : (btn->cur_state + 1) % btn->state_count;
        btn->cur_state = (int8_t)next;
        cmd = btn->states[next].cmd;
        btn->last_poll_ms = 0;
        refresh_tx_button_visuals();
    } else {
        cmd = btn->states[0].cmd;
    }

    if (!cmd || !cmd[0]) return;

    if (strstr(cmd, "PB00") != NULL) {
        cat_engine_dvs_stop();
    }

    if (s_tx_cb) s_tx_cb(cmd);
    else cat_engine_send_cmd(cmd);
}

static void btn_event_cb(lv_event_t *e)
{
    if (s_rig_locked_offline) return;
    const cat_rig_state_t *st = cat_engine_get_state();
    if (st && st->swr_tripped) return;

    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    int count = 0;
    cat_btn_t *btns = btn_store_get_all(&count);
    if (!btns || idx < 0 || idx >= count) return;

    cat_btn_t *btn = &btns[idx];
    if (!btn->enabled) return;
    if (btn->amp_stby_only && !amp_client_is_standby_allowed()) return;

    if (btn->type == BTN_TYPE_DVS) {
        cat_engine_dvs_toggle(btn_store_get_active_bank(), idx,
                              btn->dvs_channel, btn->dvs_pause_sec,
                              btn->dvs_mute_tx);
        refresh_button_visuals();
        return;
    }

    if (btn->state_count == 0) return;
    const char *cmd_to_send = NULL;

    if (btn->type == BTN_TYPE_MULTISTATE && btn->state_count >= 2) {
        int next = (btn->cur_state < 0) ? 1 : (btn->cur_state + 1) % btn->state_count;
        btn->cur_state = (int8_t)next;
        cmd_to_send = btn->states[next].cmd;
        btn->last_poll_ms = 0;
        refresh_button_visuals();
    } else {
        cmd_to_send = btn->states[0].cmd;
    }

    if (cmd_to_send && cmd_to_send[0] != '\0') {
        if (s_tx_cb) s_tx_cb(cmd_to_send);
        else cat_engine_send_cmd(cmd_to_send);
    }
}

static void bank_tab_event_cb(lv_event_t *e)
{
    if (s_rig_locked_offline) return;
    int bank_idx = (int)(intptr_t)lv_event_get_user_data(e);
    btn_store_set_active_bank(bank_idx);
    ui_panel_reload_all();
}

static void switch_bank_by_delta(int delta)
{
    int total = btn_store_get_bank_count();
    if (total <= 1) return;

    int cur = btn_store_get_active_bank();
    for (int step = 1; step <= total; step++) {
        int cand = (cur + delta * step + total * 4) % total;
        cat_bank_t *bk = btn_store_get_bank(cand);
        if (bk && bk->enabled) {
            if (cand != cur) {
                btn_store_set_active_bank(cand);
                ui_panel_reload_all();
            }
            return;
        }
    }
}

static void grid_gesture_event_cb(lv_event_t *e)
{
    (void)e;
    if (s_rig_locked_offline || s_in_tx_view || s_in_mode_view || s_in_freq_view || s_in_swr_alarm) return;

    lv_indev_t *indev = lv_indev_active();
    if (!indev) return;

    lv_dir_t dir = lv_indev_get_gesture_dir(indev);
    if (dir == LV_DIR_LEFT) {
        /* Swallow release so button underneath does not trigger a click */
        lv_indev_wait_release(indev);
        switch_bank_by_delta(1);
    } else if (dir == LV_DIR_RIGHT) {
        lv_indev_wait_release(indev);
        switch_bank_by_delta(-1);
    }
}

static void reload_bank_tabs(void)
{
    if (!s_tab_cont) return;
    lv_obj_clean(s_tab_cont);

    (void)btn_store_get_all(NULL);
    int total = btn_store_get_bank_count();
    int active = btn_store_get_active_bank();
    lv_obj_t *active_tab = NULL;

    for (int b = 0; b < total; b++) {
        cat_bank_t *bk = btn_store_get_bank(b);
        if (!bk || !bk->enabled) continue;

        lv_obj_t *tab = lv_button_create(s_tab_cont);
        lv_obj_set_height(tab, 38);
        lv_obj_set_style_min_width(tab, 148, 0);
        lv_obj_set_flex_grow(tab, 1);
        lv_obj_set_style_radius(tab, 8, 0);

        bool is_sel = (b == active);
        if (is_sel) active_tab = tab;

        lv_obj_set_style_bg_color(tab,
            is_sel ? lv_color_hex(0x1E88E5) : lv_color_hex(0x1D2432), 0);
        lv_obj_set_style_border_width(tab, is_sel ? 2 : 1, 0);
        lv_obj_set_style_border_color(tab,
            is_sel ? lv_color_hex(0x90CAF9) : lv_color_hex(0x2E384D), 0);

        lv_obj_add_event_cb(tab, bank_tab_event_cb, LV_EVENT_CLICKED,
                            (void *)(intptr_t)b);

        lv_obj_t *lbl = lv_label_create(tab);
        lv_label_set_text_fmt(lbl, "%d: %s", b + 1, bk->name);
        lv_obj_set_style_text_color(lbl,
            is_sel ? lv_color_hex(0xFFFFFF) : lv_color_hex(0xB0BEC5), 0);
        lv_obj_center(lbl);
    }

    if (active_tab) {
        lv_obj_scroll_to_view(active_tab, LV_ANIM_ON);
    }
}

static void reload_tx_buttons(void)
{
    if (!s_tx_btn_row) return;
    lv_obj_clean(s_tx_btn_row);
    memset(s_tx_btn_objs, 0, sizeof(s_tx_btn_objs));
    memset(s_tx_btn_state_lbls, 0, sizeof(s_tx_btn_state_lbls));

    int count = 0;
    cat_btn_t *txb = btn_store_get_tx_buttons(&count);

    for (int i = 0; i < count && i < MAX_TX_BUTTONS; i++) {
        if (!txb[i].enabled) continue;

        lv_obj_t *b = lv_button_create(s_tx_btn_row);
        lv_obj_set_size(b, 188, 124);
        lv_obj_set_style_bg_color(b, lv_color_hex(txb[i].color_hex), 0);
        lv_obj_set_style_radius(b, 12, 0);
        lv_obj_add_event_cb(b, tx_btn_event_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        s_tx_btn_objs[i] = b;

        lv_obj_t *lbl = lv_label_create(b);
        lv_obj_set_width(lbl, 174);
        lv_label_set_long_mode(lbl, LV_LABEL_LONG_WRAP);
        lv_label_set_text(lbl, txb[i].label);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_text_align(lbl, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(lbl, UI_FONT_36, 0);

        bool any_st_lbl = false;
        if (txb[i].type == BTN_TYPE_MULTISTATE && txb[i].state_count >= 2) {
            for (uint8_t s = 0; s < txb[i].state_count && s < MAX_BTN_STATES; s++) {
                if (txb[i].states[s].label[0] != '\0') {
                    any_st_lbl = true;
                    break;
                }
            }
        }
        if (any_st_lbl) {
            lv_obj_align(lbl, LV_ALIGN_CENTER, 0, -14);
            lv_obj_t *sub = lv_label_create(b);
            lv_label_set_text(sub, "");
            lv_obj_set_style_text_color(sub, lv_color_hex(0xCFD8DC), 0);
            lv_obj_align(sub, LV_ALIGN_BOTTOM_MID, 0, -10);
            s_tx_btn_state_lbls[i] = sub;
        } else {
            lv_obj_center(lbl);
        }
    }

    refresh_tx_button_visuals();
}

static lv_obj_t *create_radio_led_card(lv_obj_t *parent, int y_pos, const char *title_txt,
                                       uint32_t accent_hex, lv_obj_t **out_val_lbl,
                                       lv_obj_t **out_trk)
{
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_set_size(card, 1004, 102);
    lv_obj_set_pos(card, 0, y_pos);
    lv_obj_set_style_bg_color(card, lv_color_hex(0x141A24), 0);
    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_border_color(card, lv_color_hex(0x283548), 0);
    lv_obj_set_style_radius(card, 10, 0);
    lv_obj_set_style_pad_all(card, 0, 0);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *t = lv_label_create(card);
    lv_label_set_text(t, title_txt);
    lv_obj_set_style_text_color(t, lv_color_hex(0xB0BEC5), 0);
    lv_obj_set_style_text_font(t, UI_FONT_14, 0);
    lv_obj_set_pos(t, 18, 16);

    lv_obj_t *val = lv_label_create(card);
    lv_label_set_text(val, "---");
    lv_obj_set_style_text_color(val, lv_color_hex(accent_hex), 0);
    lv_obj_set_style_text_font(val, UI_FONT_28, 0);
    lv_obj_set_pos(val, 18, 42);
    *out_val_lbl = val;

    lv_obj_t *trk = lv_obj_create(card);
    lv_obj_set_size(trk, 771, 32);
    lv_obj_set_pos(trk, 195, 20);
    lv_obj_set_style_bg_color(trk, lv_color_hex(0x080B10), 0);
    lv_obj_set_style_border_color(trk, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_border_width(trk, 1, 0);
    lv_obj_set_style_radius(trk, 6, 0);
    lv_obj_set_style_pad_all(trk, 0, 0);
    lv_obj_remove_flag(trk, LV_OBJ_FLAG_SCROLLABLE);
    *out_trk = trk;

    return card;
}

static void refresh_mode_highlights(const char *cur_mode)
{
    if (!cur_mode) return;
    for (int i = 0; i < 12; i++) {
        lv_obj_t *b = s_mode_btns[i];
        if (!b) continue;

        bool active = (strcmp(cur_mode, k_modes[i].label) == 0) ||
                      (strcmp(cur_mode, k_modes[i].match_alt) == 0);

        if (active) {
            lv_obj_set_style_bg_color(b, lv_color_hex(0x0E2F20), 0);
            lv_obj_set_style_border_color(b, lv_color_hex(0x00E676), 0);
            lv_obj_set_style_border_width(b, 3, 0);
            lv_obj_set_style_shadow_width(b, 14, 0);
            lv_obj_set_style_shadow_color(b, lv_color_hex(0x00E676), 0);
            lv_obj_set_style_shadow_opa(b, LV_OPA_40, 0);
        } else {
            lv_obj_set_style_bg_color(b, lv_color_hex(0x1B2333), 0);
            lv_obj_set_style_border_color(b, lv_color_hex(k_modes[i].accent_hex), 0);
            lv_obj_set_style_border_width(b, 2, 0);
            lv_obj_set_style_shadow_width(b, 0, 0);
        }
    }
}

static void refresh_band_highlights(uint32_t cur_hz)
{
    for (int i = 0; i < 12; i++) {
        lv_obj_t *b = s_band_btns[i];
        if (!b) continue;

        bool active = (cur_hz >= k_bands[i].min_hz && cur_hz <= k_bands[i].max_hz);
        if (active) {
            lv_obj_set_style_bg_color(b, lv_color_hex(0x0E2F20), 0);
            lv_obj_set_style_border_color(b, lv_color_hex(0x00E676), 0);
            lv_obj_set_style_border_width(b, 3, 0);
            lv_obj_set_style_shadow_width(b, 14, 0);
            lv_obj_set_style_shadow_color(b, lv_color_hex(0x00E676), 0);
            lv_obj_set_style_shadow_opa(b, LV_OPA_40, 0);
        } else {
            lv_obj_set_style_bg_color(b, lv_color_hex(0x1B2333), 0);
            lv_obj_set_style_border_color(b, lv_color_hex(k_bands[i].accent_hex), 0);
            lv_obj_set_style_border_width(b, 2, 0);
            lv_obj_set_style_shadow_width(b, 0, 0);
        }
    }
}

static void set_mode_overlay(bool open)
{
    if (!s_mode_cont || !s_tab_cont || !s_grid_cont) return;
    if (open && (s_in_tx_view || s_in_swr_alarm)) return;

    s_in_mode_view = open;
    if (open) {
        if (s_in_freq_view) {
            s_in_freq_view = false;
            if (s_freq_cont) lv_obj_add_flag(s_freq_cont, LV_OBJ_FLAG_HIDDEN);
        }
        if (s_in_scope_view) set_scope_overlay(false);
        if (s_in_qrm_view) set_qrm_overlay(false);
        if (s_in_amp_mon_view) set_amp_mon_overlay(false);
        lv_obj_add_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_mode_cont, LV_OBJ_FLAG_HIDDEN);
        const cat_rig_state_t *st = cat_engine_get_state();
        if (st) refresh_mode_highlights(st->mode_str);
    } else {
        lv_obj_add_flag(s_mode_cont, LV_OBJ_FLAG_HIDDEN);
        if (!s_in_tx_view && !s_in_freq_view) {
            lv_obj_remove_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void mode_pill_event_cb(lv_event_t *e)
{
    (void)e;
    if (s_rig_locked_offline) return;
    set_mode_overlay(!s_in_mode_view);
}

static void mode_close_event_cb(lv_event_t *e)
{
    (void)e;
    set_mode_overlay(false);
}

static void mode_select_event_cb(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (idx < 0 || idx >= 12) return;

    const char *cmd = k_modes[idx].cmd;
    if (s_tx_cb) s_tx_cb(cmd);
    else cat_engine_send_cmd(cmd);

    set_mode_overlay(false);
}

static void build_mode_selector(lv_obj_t *scr)
{
    s_mode_cont = lv_obj_create(scr);
    lv_obj_set_size(s_mode_cont, 1004, 476);
    lv_obj_align(s_mode_cont, LV_ALIGN_TOP_MID, 0, 76);
    lv_obj_set_style_bg_color(s_mode_cont, lv_color_hex(0x141A24), 0);
    lv_obj_set_style_border_width(s_mode_cont, 1, 0);
    lv_obj_set_style_border_color(s_mode_cont, lv_color_hex(0x2B3547), 0);
    lv_obj_set_style_radius(s_mode_cont, 12, 0);
    lv_obj_set_style_pad_all(s_mode_cont, 14, 0);
    lv_obj_remove_flag(s_mode_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_mode_cont, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *title = lv_label_create(s_mode_cont);
    lv_label_set_text(title, "SELECT OPERATING MODE");
    lv_obj_set_style_text_color(title, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(title, UI_FONT_18, 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 8, 6);

    lv_obj_t *btn_x = lv_button_create(s_mode_cont);
    lv_obj_set_size(btn_x, 96, 36);
    lv_obj_align(btn_x, LV_ALIGN_TOP_RIGHT, -4, 0);
    lv_obj_set_style_bg_color(btn_x, lv_color_hex(0x263143), 0);
    lv_obj_set_style_border_width(btn_x, 1, 0);
    lv_obj_set_style_border_color(btn_x, lv_color_hex(0x455A64), 0);
    lv_obj_set_style_radius(btn_x, 8, 0);
    lv_obj_add_event_cb(btn_x, mode_close_event_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *lbl_x = lv_label_create(btn_x);
    lv_label_set_text(lbl_x, LV_SYMBOL_CLOSE " CLOSE");
    lv_obj_set_style_text_color(lbl_x, lv_color_hex(0xCFD8DC), 0);
    lv_obj_center(lbl_x);

    lv_obj_t *grid = lv_obj_create(s_mode_cont);
    lv_obj_set_size(grid, 972, 396);
    lv_obj_align(grid, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_opa(grid, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(grid, 0, 0);
    lv_obj_set_style_pad_all(grid, 4, 0);
    lv_obj_set_style_pad_row(grid, 14, 0);
    lv_obj_set_style_pad_column(grid, 18, 0);
    lv_obj_set_flex_flow(grid, LV_FLEX_FLOW_ROW_WRAP);
    lv_obj_set_flex_align(grid, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(grid, LV_OBJ_FLAG_SCROLLABLE);

    for (int i = 0; i < 12; i++) {
        lv_obj_t *b = lv_button_create(grid);
        lv_obj_set_size(b, 306, 84);
        lv_obj_set_style_radius(b, 12, 0);
        lv_obj_set_style_bg_color(b, lv_color_hex(0x1B2333), 0);
        lv_obj_set_style_border_width(b, 2, 0);
        lv_obj_set_style_border_color(b, lv_color_hex(k_modes[i].accent_hex), 0);
        lv_obj_add_event_cb(b, mode_select_event_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        s_mode_btns[i] = b;

        lv_obj_t *lbl = lv_label_create(b);
        lv_label_set_text(lbl, k_modes[i].label);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_text_font(lbl, UI_FONT_24, 0);
        lv_obj_center(lbl);
    }
}

static void update_freq_preview(void)
{
    if (!s_lbl_freq_preview || !s_lbl_freq_hint) return;

    size_t len = strlen(s_freq_digits);
    if (len == 0) {
        lv_label_set_text(s_lbl_freq_preview, "---.--- MHz");
        lv_obj_set_style_text_color(s_lbl_freq_preview, lv_color_hex(0x607D8B), 0);
        lv_label_set_text(s_lbl_freq_hint, "Enter kHz (e.g. 650, 7135, 145410)");
        lv_obj_set_style_text_color(s_lbl_freq_hint, lv_color_hex(0x78909C), 0);
        return;
    }

    uint32_t khz = (uint32_t)strtoul(s_freq_digits, NULL, 10);
    if (khz < 1000U) {
        lv_label_set_text_fmt(s_lbl_freq_preview, "%lu kHz", (unsigned long)khz);
    } else {
        lv_label_set_text_fmt(s_lbl_freq_preview, "%lu.%03lu MHz",
                              (unsigned long)(khz / 1000U), (unsigned long)(khz % 1000U));
    }

    bool valid = (khz >= 30U && khz <= 470000U);
    lv_obj_set_style_text_color(s_lbl_freq_preview,
        valid ? lv_color_hex(0x00E676) : lv_color_hex(0xFFB300), 0);
    lv_label_set_text(s_lbl_freq_hint,
        valid ? "Tap ENT to tune" : "Out of range (30 - 470000 kHz)");
    lv_obj_set_style_text_color(s_lbl_freq_hint,
        valid ? lv_color_hex(0x90CAF9) : lv_color_hex(0xFF7043), 0);
}

static void set_freq_overlay(bool open)
{
    if (!s_freq_cont || !s_tab_cont || !s_grid_cont) return;
    if (open && (s_in_tx_view || s_in_swr_alarm)) return;

    s_in_freq_view = open;
    if (open) {
        if (s_in_mode_view) {
            s_in_mode_view = false;
            if (s_mode_cont) lv_obj_add_flag(s_mode_cont, LV_OBJ_FLAG_HIDDEN);
        }
        if (s_in_scope_view) set_scope_overlay(false);
        if (s_in_qrm_view) set_qrm_overlay(false);
        if (s_in_amp_mon_view) set_amp_mon_overlay(false);
        s_freq_digits[0] = '\0';
        update_freq_preview();
        const cat_rig_state_t *st = cat_engine_get_state();
        refresh_band_highlights(st ? st->vfo_a_hz : 0);
        lv_obj_add_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_freq_cont, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(s_freq_cont, LV_OBJ_FLAG_HIDDEN);
        if (!s_in_tx_view && !s_in_mode_view) {
            lv_obj_remove_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void vfo_touch_event_cb(lv_event_t *e)
{
    (void)e;
    if (s_rig_locked_offline) return;
    set_freq_overlay(!s_in_freq_view);
}

static void freq_close_event_cb(lv_event_t *e)
{
    (void)e;
    set_freq_overlay(false);
}

static void freq_key_event_cb(lv_event_t *e)
{
    int code = (int)(intptr_t)lv_event_get_user_data(e);
    size_t len = strlen(s_freq_digits);

    if (code >= 0 && code <= 9) {
        if (len < 6) {
            s_freq_digits[len] = (char)('0' + code);
            s_freq_digits[len + 1] = '\0';
            update_freq_preview();
        }
    } else if (code == -1) {
        if (len > 0) {
            s_freq_digits[len - 1] = '\0';
            update_freq_preview();
        }
    } else if (code == -2) {
        if (len == 0) return;
        uint32_t khz = (uint32_t)strtoul(s_freq_digits, NULL, 10);
        if (khz < 30U || khz > 470000U) {
            update_freq_preview();
            return;
        }
        char cmd[20];
        snprintf(cmd, sizeof(cmd), "FA%09lu;", (unsigned long)(khz * 1000UL));
        if (s_tx_cb) s_tx_cb(cmd);
        else cat_engine_send_cmd(cmd);
        set_freq_overlay(false);
    }
}

static void band_select_event_cb(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (idx < 0 || idx >= 12) return;

    const char *cmd = k_bands[idx].cmd;
    if (s_tx_cb) s_tx_cb(cmd);
    else cat_engine_send_cmd(cmd);

    set_freq_overlay(false);
}

static void build_freq_keypad(lv_obj_t *scr)
{
    s_freq_cont = lv_obj_create(scr);
    lv_obj_set_size(s_freq_cont, 1004, 476);
    lv_obj_align(s_freq_cont, LV_ALIGN_TOP_MID, 0, 76);
    lv_obj_set_style_bg_color(s_freq_cont, lv_color_hex(0x141A24), 0);
    lv_obj_set_style_border_width(s_freq_cont, 1, 0);
    lv_obj_set_style_border_color(s_freq_cont, lv_color_hex(0x2B3547), 0);
    lv_obj_set_style_radius(s_freq_cont, 12, 0);
    lv_obj_set_style_pad_all(s_freq_cont, 12, 0);
    lv_obj_remove_flag(s_freq_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_freq_cont, LV_OBJ_FLAG_HIDDEN);

    /* Close Button (top right) */
    lv_obj_t *btn_x = lv_button_create(s_freq_cont);
    lv_obj_set_size(btn_x, 96, 36);
    lv_obj_align(btn_x, LV_ALIGN_TOP_RIGHT, -4, 0);
    lv_obj_set_style_bg_color(btn_x, lv_color_hex(0x263143), 0);
    lv_obj_set_style_border_width(btn_x, 1, 0);
    lv_obj_set_style_border_color(btn_x, lv_color_hex(0x455A64), 0);
    lv_obj_set_style_radius(btn_x, 8, 0);
    lv_obj_add_event_cb(btn_x, freq_close_event_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *lbl_x = lv_label_create(btn_x);
    lv_label_set_text(lbl_x, LV_SYMBOL_CLOSE " CLOSE");
    lv_obj_set_style_text_color(lbl_x, lv_color_hex(0xCFD8DC), 0);
    lv_obj_center(lbl_x);

    /* LEFT PANE (x = 0..492): Direct Frequency Entry + Wider 4x3 Keycaps */
    lv_obj_t *left_pane = lv_obj_create(s_freq_cont);
    lv_obj_set_size(left_pane, 492, 450);
    lv_obj_set_pos(left_pane, 0, 0);
    lv_obj_set_style_bg_opa(left_pane, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(left_pane, 0, 0);
    lv_obj_set_style_pad_all(left_pane, 0, 0);
    lv_obj_remove_flag(left_pane, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *l_title = lv_label_create(left_pane);
    lv_label_set_text(l_title, "DIRECT FREQUENCY");
    lv_obj_set_style_text_color(l_title, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(l_title, UI_FONT_18, 0);
    lv_obj_align(l_title, LV_ALIGN_TOP_MID, 0, 4);

    s_lbl_freq_preview = lv_label_create(left_pane);
    lv_label_set_text(s_lbl_freq_preview, "---.--- MHz");
    lv_obj_set_style_text_color(s_lbl_freq_preview, lv_color_hex(0x607D8B), 0);
    lv_obj_set_style_text_font(s_lbl_freq_preview, UI_FONT_40, 0);
    lv_obj_align(s_lbl_freq_preview, LV_ALIGN_TOP_MID, 0, 32);

    s_lbl_freq_hint = lv_label_create(left_pane);
    lv_label_set_text(s_lbl_freq_hint, "Enter kHz (e.g. 650, 7135, 145410)");
    lv_obj_set_style_text_color(s_lbl_freq_hint, lv_color_hex(0x78909C), 0);
    lv_obj_align(s_lbl_freq_hint, LV_ALIGN_TOP_MID, 0, 80);

    lv_obj_t *kp = lv_obj_create(left_pane);
    lv_obj_set_size(kp, 448, 346);
    lv_obj_align(kp, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_opa(kp, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(kp, 0, 0);
    lv_obj_set_style_pad_all(kp, 6, 0);
    lv_obj_set_style_pad_row(kp, 10, 0);
    lv_obj_set_style_pad_column(kp, 12, 0);
    lv_obj_set_flex_flow(kp, LV_FLEX_FLOW_ROW_WRAP);
    lv_obj_set_flex_align(kp, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(kp, LV_OBJ_FLAG_SCROLLABLE);

    static const struct { const char *txt; int code; } keys[12] = {
        { "7", 7 }, { "8", 8 }, { "9", 9 },
        { "4", 4 }, { "5", 5 }, { "6", 6 },
        { "1", 1 }, { "2", 2 }, { "3", 3 },
        { LV_SYMBOL_BACKSPACE, -1 }, { "0", 0 }, { "ENT", -2 },
    };

    for (int i = 0; i < 12; i++) {
        lv_obj_t *b = lv_button_create(kp);
        lv_obj_set_size(b, 136, 76);
        lv_obj_set_style_radius(b, 12, 0);
        lv_obj_set_style_bg_color(b, lv_color_hex(0xF8FAFC), 0);
        lv_obj_set_style_bg_color(b, lv_color_hex(0xCBD5E1), LV_STATE_PRESSED);
        lv_obj_set_style_border_width(b, 2, 0);
        lv_obj_set_style_border_color(b, lv_color_hex(0x94A3B8), 0);
        lv_obj_set_style_shadow_width(b, 6, 0);
        lv_obj_set_style_shadow_ofs_y(b, 4, 0);
        lv_obj_set_style_shadow_color(b, lv_color_hex(0x000000), 0);
        lv_obj_set_style_shadow_opa(b, LV_OPA_50, 0);

        lv_obj_add_event_cb(b, freq_key_event_cb, LV_EVENT_CLICKED,
                            (void *)(intptr_t)keys[i].code);

        lv_obj_t *lbl = lv_label_create(b);
        lv_label_set_text(lbl, keys[i].txt);

        if (keys[i].code == -2) {
            lv_obj_set_style_border_color(b, lv_color_hex(0x00C853), 0);
            lv_obj_set_style_text_color(lbl, lv_color_hex(0x008E3C), 0);
            lv_obj_set_style_text_font(lbl, UI_FONT_24, 0);
        } else if (keys[i].code == -1) {
            lv_obj_set_style_border_color(b, lv_color_hex(0xE57373), 0);
            lv_obj_set_style_text_color(lbl, lv_color_hex(0xC62828), 0);
            lv_obj_set_style_text_font(lbl, UI_FONT_32, 0);
        } else {
            lv_obj_set_style_text_color(lbl, lv_color_hex(0x0F172A), 0);
            lv_obj_set_style_text_font(lbl, UI_FONT_40, 0);
        }
        lv_obj_center(lbl);
    }

    /* Vertical Divider */
    lv_obj_t *div = lv_obj_create(s_freq_cont);
    lv_obj_set_size(div, 2, 434);
    lv_obj_set_pos(div, 502, 8);
    lv_obj_set_style_bg_color(div, lv_color_hex(0x2B3547), 0);
    lv_obj_set_style_border_width(div, 0, 0);
    lv_obj_set_style_radius(div, 1, 0);
    lv_obj_set_style_pad_all(div, 0, 0);
    lv_obj_remove_flag(div, LV_OBJ_FLAG_SCROLLABLE);

    /* RIGHT PANE (x = 516..976): Compact 4x3 Band Selector (138 x 84 px) */
    lv_obj_t *r_title = lv_label_create(s_freq_cont);
    lv_label_set_text(r_title, "BAND SELECT (MHz)");
    lv_obj_set_style_text_color(r_title, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(r_title, UI_FONT_18, 0);
    lv_obj_set_pos(r_title, 520, 4);

    lv_obj_t *bgrid = lv_obj_create(s_freq_cont);
    lv_obj_set_size(bgrid, 460, 396);
    lv_obj_set_pos(bgrid, 516, 52);
    lv_obj_set_style_bg_opa(bgrid, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(bgrid, 0, 0);
    lv_obj_set_style_pad_all(bgrid, 4, 0);
    lv_obj_set_style_pad_row(bgrid, 14, 0);
    lv_obj_set_style_pad_column(bgrid, 14, 0);
    lv_obj_set_flex_flow(bgrid, LV_FLEX_FLOW_ROW_WRAP);
    lv_obj_set_flex_align(bgrid, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(bgrid, LV_OBJ_FLAG_SCROLLABLE);

    for (int i = 0; i < 12; i++) {
        lv_obj_t *b = lv_button_create(bgrid);
        lv_obj_set_size(b, 138, 84);
        lv_obj_set_style_radius(b, 12, 0);
        lv_obj_set_style_bg_color(b, lv_color_hex(0x1B2333), 0);
        lv_obj_set_style_bg_color(b, lv_color_hex(0x28354D), LV_STATE_PRESSED);
        lv_obj_set_style_border_width(b, 2, 0);
        lv_obj_set_style_border_color(b, lv_color_hex(k_bands[i].accent_hex), 0);
        lv_obj_add_event_cb(b, band_select_event_cb, LV_EVENT_CLICKED,
                            (void *)(intptr_t)i);
        s_band_btns[i] = b;

        lv_obj_t *lbl = lv_label_create(b);
        lv_label_set_text(lbl, k_bands[i].label);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_text_font(lbl, UI_FONT_28, 0);
        lv_obj_center(lbl);
    }
}

/* Portable anti-aliased RGB565 dial rasterizer + critically damped needle physics */
static inline uint16_t dial_rgb565(uint32_t hex)
{
    uint32_t r = (hex >> 16) & 0xFFU;
    uint32_t g = (hex >> 8)  & 0xFFU;
    uint32_t b = hex & 0xFFU;
    return (uint16_t)(((r & 0xF8U) << 8) | ((g & 0xFCU) << 3) | (b >> 3));
}

static void dial_fb_fill(uint16_t *fb, int w, int h, uint32_t bg_hex)
{
    uint16_t px = dial_rgb565(bg_hex);
    size_t n = (size_t)w * (size_t)h;
    for (size_t i = 0; i < n; i++) {
        fb[i] = px;
    }
}

static inline void dial_blend_px(uint16_t *fb, int w, int h, int x, int y,
                                 uint32_t fg_hex, float alpha)
{
    if (x < 0 || x >= w || y < 0 || y >= h || alpha <= 0.01f) return;
    uint16_t *dst = &fb[(size_t)y * (size_t)w + (size_t)x];
    if (alpha >= 0.99f) {
        *dst = dial_rgb565(fg_hex);
        return;
    }
    uint32_t a = (uint32_t)(alpha * 256.0f + 0.5f);
    if (a > 256U) a = 256U;
    uint32_t ia = 256U - a;
    uint16_t bg = *dst;
    uint32_t br = ((uint32_t)(bg >> 11) * 255U) / 31U;
    uint32_t bgc = ((uint32_t)((bg >> 5) & 0x3FU) * 255U) / 63U;
    uint32_t bb = ((uint32_t)(bg & 0x1FU) * 255U) / 31U;
    uint32_t fr = (fg_hex >> 16) & 0xFFU;
    uint32_t fg = (fg_hex >> 8)  & 0xFFU;
    uint32_t fb_b = fg_hex & 0xFFU;
    uint32_t rr = (br * ia + fr * a) >> 8;
    uint32_t rg = (bgc * ia + fg * a) >> 8;
    uint32_t rb = (bb * ia + fb_b * a) >> 8;
    *dst = (uint16_t)(((rr & 0xF8U) << 8) | ((rg & 0xFCU) << 3) | (rb >> 3));
}

static void dial_fb_draw_arc(uint16_t *fb, int w, int h, int ox, int oy,
                             float cx, float cy, float r_mid, float stroke_w,
                             float deg0, float deg1, uint32_t col_hex)
{
    if (!fb || deg1 <= deg0) return;
    float half_w = stroke_w * 0.5f;
    float r_in  = r_mid - half_w - 1.5f;
    float r_out = r_mid + half_w + 1.5f;
    if (r_in < 0.0f) r_in = 0.0f;
    float r_in2  = r_in * r_in;
    float r_out2 = r_out * r_out;

    float rad0 = deg0 * 0.0174532925f;
    float rad1 = deg1 * 0.0174532925f;
    float xs[3] = { cx + r_out * cosf(rad0), cx + r_out * cosf(rad1), cx };
    float ys[3] = { cy + r_out * sinf(rad0), cy + r_out * sinf(rad1), cy - r_out };
    float xi[2] = { cx + r_in * cosf(rad0),  cx + r_in * cosf(rad1) };
    float yi[2] = { cy + r_in * sinf(rad0),  cy + r_in * sinf(rad1) };

    float fmin_x = xs[0], fmax_x = xs[0], fmin_y = ys[0], fmax_y = ys[0];
    int n_ext = (deg0 <= 270.0f && deg1 >= 270.0f) ? 3 : 2;
    for (int i = 1; i < n_ext; i++) {
        if (xs[i] < fmin_x) fmin_x = xs[i];
        if (xs[i] > fmax_x) fmax_x = xs[i];
        if (ys[i] < fmin_y) fmin_y = ys[i];
        if (ys[i] > fmax_y) fmax_y = ys[i];
    }
    for (int i = 0; i < 2; i++) {
        if (xi[i] < fmin_x) fmin_x = xi[i];
        if (xi[i] > fmax_x) fmax_x = xi[i];
        if (yi[i] < fmin_y) fmin_y = yi[i];
        if (yi[i] > fmax_y) fmax_y = yi[i];
    }

    int x0 = (int)floorf(fmin_x) - ox - 1;
    int x1 = (int)ceilf(fmax_x)  - ox + 1;
    int y0 = (int)floorf(fmin_y) - oy - 1;
    int y1 = (int)ceilf(fmax_y)  - oy + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 >= w) x1 = w - 1;
    if (y1 >= h) y1 = h - 1;

    for (int py = y0; py <= y1; py++) {
        float dy = (float)(oy + py) + 0.5f - cy;
        float dy2 = dy * dy;
        for (int px = x0; px <= x1; px++) {
            float dx = (float)(ox + px) + 0.5f - cx;
            float d2 = dx * dx + dy2;
            if (d2 < r_in2 || d2 > r_out2) continue;
            float ang = atan2f(dy, dx) * 57.2957795f;
            if (ang < 0.0f) ang += 360.0f;
            if (ang < deg0 || ang > deg1) continue;
            float dist = sqrtf(d2);
            float dr = fabsf(dist - r_mid) - half_w;
            if (dr >= 0.6f) continue;
            float alpha = (dr <= -0.5f) ? 1.0f : (0.5f - dr);
            dial_blend_px(fb, w, h, px, py, col_hex, alpha);
        }
    }
}

static void dial_fb_draw_seg(uint16_t *fb, int w, int h, int ox, int oy,
                             float ax, float ay, float bx, float by,
                             float stroke_w, uint32_t col_hex)
{
    if (!fb) return;
    float half_w = stroke_w * 0.5f;
    float vx = bx - ax;
    float vy = by - ay;
    float len2 = vx * vx + vy * vy;
    if (len2 < 1e-4f) return;

    int x0 = (int)floorf(((ax < bx) ? ax : bx) - half_w - 2.0f) - ox;
    int x1 = (int)ceilf(((ax > bx) ? ax : bx) + half_w + 2.0f) - ox;
    int y0 = (int)floorf(((ay < by) ? ay : by) - half_w - 2.0f) - oy;
    int y1 = (int)ceilf(((ay > by) ? ay : by) + half_w + 2.0f) - oy;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 >= w) x1 = w - 1;
    if (y1 >= h) y1 = h - 1;

    float inv_len2 = 1.0f / len2;
    for (int py = y0; py <= y1; py++) {
        float y = (float)(oy + py) + 0.5f;
        for (int px = x0; px <= x1; px++) {
            float x = (float)(ox + px) + 0.5f;
            float t = ((x - ax) * vx + (y - ay) * vy) * inv_len2;
            if (t < 0.0f) t = 0.0f;
            else if (t > 1.0f) t = 1.0f;
            float ex = x - (ax + t * vx);
            float ey = y - (ay + t * vy);
            float d = sqrtf(ex * ex + ey * ey) - half_w;
            if (d >= 0.6f) continue;
            float alpha = (d <= -0.5f) ? 1.0f : (0.5f - d);
            dial_blend_px(fb, w, h, px, py, col_hex, alpha);
        }
    }
}

static void meter_set_tight_line(lv_obj_t *line, lv_point_precise_t pts[2],
                                 float x0, float y0, float x1, float y1, int pad)
{
    int min_x = (int)floorf((x0 < x1) ? x0 : x1) - pad;
    int min_y = (int)floorf((y0 < y1) ? y0 : y1) - pad;
    if (min_x < 0) min_x = 0;
    if (min_y < 0) min_y = 0;
    pts[0].x = (lv_value_precise_t)(x0 - (float)min_x);
    pts[0].y = (lv_value_precise_t)(y0 - (float)min_y);
    pts[1].x = (lv_value_precise_t)(x1 - (float)min_x);
    pts[1].y = (lv_value_precise_t)(y1 - (float)min_y);
    lv_obj_set_pos(line, min_x, min_y);
    lv_line_set_points(line, pts, 2);
}

static void meter_phys_reset(meter_needle_phys_t *p, float val, uint32_t now_ms)
{
    p->s1 = val;
    p->pos = val;
    p->env = val;
    p->hold_until_ms = now_ms;
    p->last_tick_ms = now_ms;
    p->last_drawn_pos = -999.0f;
}

static void meter_phys_kick(meter_needle_phys_t *p, float val, uint32_t now_ms, uint32_t hold_ms)
{
    if (val >= p->env) {
        p->env = val;
        p->hold_until_ms = now_ms + hold_ms;
    }
}

static bool meter_phys_step(meter_needle_phys_t *p, float raw_target, uint32_t now_ms,
                            bool use_pep, uint32_t hold_ms, float env_dec_ms,
                            float tau_atk, float tau_dec)
{
    uint32_t dt_ms = now_ms - p->last_tick_ms;
    if (dt_ms < 16U) return false;
    p->last_tick_ms = now_ms;
    if (dt_ms > 100U) dt_ms = 100U;
    float dt = (float)dt_ms;

    float target = raw_target;
    if (use_pep) {
        if (raw_target >= p->env) {
            p->env = raw_target;
            p->hold_until_ms = now_ms + hold_ms;
        } else if ((int32_t)(now_ms - p->hold_until_ms) >= 0) {
            float a_env = 1.0f - expf(-dt / env_dec_ms);
            p->env += (raw_target - p->env) * a_env;
            if (fabsf(p->env - raw_target) < 0.2f) {
                p->env = raw_target;
            }
        }
        target = p->env;
    } else {
        p->env = raw_target;
    }

    float diff_pos = target - p->pos;
    float diff_s1  = target - p->s1;
    if (fabsf(diff_pos) > 0.15f || fabsf(diff_s1) > 0.15f) {
        float tau = (target > p->pos) ? tau_atk : tau_dec;
        float a = 1.0f - expf(-dt / (tau * 0.5f));
        p->s1  += (target - p->s1) * a;
        p->pos += (p->s1 - p->pos) * a;
        if (p->pos < 0.0f)   p->pos = 0.0f;
        if (p->pos > 255.0f) p->pos = 255.0f;
        return true;
    } else if (p->pos != target) {
        p->s1  = target;
        p->pos = target;
        return true;
    }
    return false;
}

static float ameter_raw_to_deg(float raw)
{
    if (raw < 0.0f) raw = 0.0f;
    if (raw > 255.0f) raw = 255.0f;
    return AMETER_START_DEG + (raw / 255.0f) * AMETER_SPAN_DEG;
}

static float ameter_raw_to_rad(float raw)
{
    return ameter_raw_to_deg(raw) * 0.0174532925f;
}

static int ameter_scale_radius(int scale)
{
    switch (scale) {
        case AMETER_SCALE_PO:
        case AMETER_SCALE_AMP: return AMETER_R_PO;
        case AMETER_SCALE_SWR: return AMETER_R_SWR;
        case AMETER_SCALE_ALC: return AMETER_R_ALC;
        default:               return AMETER_R_S;
    }
}

typedef struct {
    uint8_t     raw;
    bool        major;
    const char *lbl;
    uint32_t    col;
} ameter_pt_t;

typedef struct {
    uint8_t  raw0;
    uint8_t  raw1;
    uint32_t col;
} ameter_arc_def_t;

static const ameter_pt_t k_ameter_s_pts[15] = {
    {  10, true,  "S1",  0x00E676 },
    {  23, false, NULL,  0x00E676 },
    {  40, true,  "S3",  0x00E676 },
    {  50, false, NULL,  0x00E676 },
    {  65, true,  "S5",  0x00E676 },
    {  80, false, NULL,  0x00E676 },
    {  95, true,  "S7",  0x00E676 },
    { 114, false, NULL,  0x00E676 },
    { 130, true,  "S9",  0x00E676 },
    { 150, false, NULL,  0xFF3B30 },
    { 170, true,  "+20", 0xFF3B30 },
    { 190, false, NULL,  0xFF3B30 },
    { 215, true,  "+40", 0xFF3B30 },
    { 235, false, NULL,  0xFF3B30 },
    { 255, true,  "+60", 0xFF3B30 },
};

static const ameter_arc_def_t k_ameter_po_arcs[3][3] = {
    /* 0: Radio PO (5-150W) */
    { {   0, 111, 0x00E676 }, { 111, 204, 0xFFD54F }, { 204, 255, 0xFF3B30 } },
    /* 1: Amp LOW (0-450W: Green 0-360W, Amber 360-420W, Red 420-450W) */
    { {   0, 204, 0x00E676 }, { 204, 238, 0xFFD54F }, { 238, 255, 0xFF3B30 } },
    /* 2: Amp HIGH (0-550W: Green 0-420W, Amber 420-500W, Red 500-550W) */
    { {   0, 195, 0x00E676 }, { 195, 232, 0xFFD54F }, { 232, 255, 0xFF3B30 } },
};

static const ameter_pt_t k_ameter_po_pts[3][7] = {
    /* 0: Radio PO (6 points) */
    {
        {  35, true, "5",   0x00E676 },
        {  61, true, "10",  0x00E676 },
        { 111, true, "30",  0x00E676 },
        { 150, true, "50",  0xFFD54F },
        { 204, true, "100", 0xFFD54F },
        { 255, true, "150", 0xFF3B30 },
        { 255, false, NULL, 0xFF3B30 },
    },
    /* 1: Amp LOW (0-450W, 7 points) */
    {
        {  28, true, "50",  0x00E676 },
        {  57, true, "100", 0x00E676 },
        { 113, true, "200", 0x00E676 },
        { 170, true, "300", 0x00E676 },
        { 204, true, "360", 0xFFD54F },
        { 238, true, "420", 0xFF3B30 },
        { 255, true, "450", 0xFF3B30 },
    },
    /* 2: Amp HIGH (0-550W, 7 points) */
    {
        {  23, true, "50",  0x00E676 },
        {  46, true, "100", 0x00E676 },
        {  93, true, "200", 0x00E676 },
        { 139, true, "300", 0x00E676 },
        { 195, true, "420", 0xFFD54F },
        { 232, true, "500", 0xFF3B30 },
        { 255, true, "550", 0xFF3B30 },
    },
};

static const ameter_pt_t k_ameter_swr_pts[7] = {
    {   0, true, "1.0", 0x00E676 },
    {  35, true, "1.3", 0x00E676 },
    {  52, true, "1.5", 0xFFD54F },
    {  89, true, "2.0", 0xFF3B30 },
    { 130, true, "3.0", 0xFF3B30 },
    { 170, true, "5.0", 0xFF3B30 },
    { 213, true, "INF", 0xFF3B30 },
};

static const ameter_pt_t k_ameter_alc_pts[3] = {
    {   0, true, "0",   0x42A5F5 },
    {  70, true, "MAX", 0x42A5F5 },
    { 255, true, "OVR", 0xFF3B30 },
};

static void ameter_fb_draw_ring_ticks(uint16_t *fb, int r, const ameter_pt_t *pts, int count,
                                      bool active, uint32_t dim_col)
{
    for (int i = 0; i < count; i++) {
        float rad = ameter_raw_to_rad((float)pts[i].raw);
        float c = cosf(rad);
        float sn = sinf(rad);
        float half = pts[i].major ? 9.0f : 5.0f;
        float x0 = (float)AMETER_CX + ((float)r - half) * c;
        float y0 = (float)AMETER_CY + ((float)r - half) * sn;
        float x1 = (float)AMETER_CX + ((float)r + half) * c;
        float y1 = (float)AMETER_CY + ((float)r + half) * sn;
        dial_fb_draw_seg(fb, AMETER_FB_W, AMETER_FB_H, AMETER_FB_X0, AMETER_FB_Y0,
                         x0, y0, x1, y1, pts[i].major ? 3.0f : 2.0f,
                         active ? pts[i].col : dim_col);
    }
}

static void ameter_render_bg_bitmap(int active_scale, int po_mode)
{
    if (!s_ameter_bg_img) return;
    if (po_mode < 0 || po_mode > 2) po_mode = 0;
    if (s_ameter_bg_buf &&
        active_scale == s_ameter_bg_rendered_scale &&
        po_mode == s_ameter_bg_rendered_po_mode) {
        return;
    }

    if (!s_ameter_bg_buf) {
        s_ameter_bg_buf = (uint16_t *)scope_buf_calloc((size_t)AMETER_FB_W * AMETER_FB_H, sizeof(uint16_t));
        if (!s_ameter_bg_buf) return;
        memset(&s_ameter_bg_dsc, 0, sizeof(s_ameter_bg_dsc));
        s_ameter_bg_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
        s_ameter_bg_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
        s_ameter_bg_dsc.header.w = AMETER_FB_W;
        s_ameter_bg_dsc.header.h = AMETER_FB_H;
        s_ameter_bg_dsc.header.stride = AMETER_FB_W * 2U;
        s_ameter_bg_dsc.data_size = (uint32_t)((size_t)AMETER_FB_W * AMETER_FB_H * 2U);
        s_ameter_bg_dsc.data = (const uint8_t *)s_ameter_bg_buf;
        lv_image_set_src(s_ameter_bg_img, &s_ameter_bg_dsc);
    }

    int ring_scale = (active_scale == AMETER_SCALE_AMP) ? AMETER_SCALE_PO : active_scale;
    const uint32_t dim_arc = 0x2A3240U;

    dial_fb_fill(s_ameter_bg_buf, AMETER_FB_W, AMETER_FB_H, AMETER_BG_HEX);

    /* 1. S-Meter ring */
    bool s_on = (ring_scale == AMETER_SCALE_S);
    dial_fb_draw_arc(s_ameter_bg_buf, AMETER_FB_W, AMETER_FB_H, AMETER_FB_X0, AMETER_FB_Y0,
                     (float)AMETER_CX, (float)AMETER_CY, (float)AMETER_R_S, 6.0f,
                     ameter_raw_to_deg(0.0f), ameter_raw_to_deg(130.0f), s_on ? 0x00E676U : dim_arc);
    dial_fb_draw_arc(s_ameter_bg_buf, AMETER_FB_W, AMETER_FB_H, AMETER_FB_X0, AMETER_FB_Y0,
                     (float)AMETER_CX, (float)AMETER_CY, (float)AMETER_R_S, 6.0f,
                     ameter_raw_to_deg(130.0f), ameter_raw_to_deg(255.0f), s_on ? 0xFF3B30U : dim_arc);
    ameter_fb_draw_ring_ticks(s_ameter_bg_buf, AMETER_R_S, k_ameter_s_pts, 15, s_on, dim_arc);

    /* 2. PO / AMP ring (Radio 5-150W, Amp LOW 0-450W, or Amp HIGH 0-550W) */
    bool po_on = (ring_scale == AMETER_SCALE_PO);
    for (int i = 0; i < 3; i++) {
        const ameter_arc_def_t *seg = &k_ameter_po_arcs[po_mode][i];
        dial_fb_draw_arc(s_ameter_bg_buf, AMETER_FB_W, AMETER_FB_H, AMETER_FB_X0, AMETER_FB_Y0,
                         (float)AMETER_CX, (float)AMETER_CY, (float)AMETER_R_PO, 5.0f,
                         ameter_raw_to_deg((float)seg->raw0), ameter_raw_to_deg((float)seg->raw1),
                         po_on ? seg->col : dim_arc);
    }
    ameter_fb_draw_ring_ticks(s_ameter_bg_buf, AMETER_R_PO, k_ameter_po_pts[po_mode],
                              (po_mode == 0) ? 6 : 7, po_on, dim_arc);

    /* 3. SWR ring */
    bool swr_on = (ring_scale == AMETER_SCALE_SWR);
    dial_fb_draw_arc(s_ameter_bg_buf, AMETER_FB_W, AMETER_FB_H, AMETER_FB_X0, AMETER_FB_Y0,
                     (float)AMETER_CX, (float)AMETER_CY, (float)AMETER_R_SWR, 5.0f,
                     ameter_raw_to_deg(0.0f), ameter_raw_to_deg(35.0f), swr_on ? 0x00E676U : dim_arc);
    dial_fb_draw_arc(s_ameter_bg_buf, AMETER_FB_W, AMETER_FB_H, AMETER_FB_X0, AMETER_FB_Y0,
                     (float)AMETER_CX, (float)AMETER_CY, (float)AMETER_R_SWR, 5.0f,
                     ameter_raw_to_deg(35.0f), ameter_raw_to_deg(52.0f), swr_on ? 0xFFD54FU : dim_arc);
    dial_fb_draw_arc(s_ameter_bg_buf, AMETER_FB_W, AMETER_FB_H, AMETER_FB_X0, AMETER_FB_Y0,
                     (float)AMETER_CX, (float)AMETER_CY, (float)AMETER_R_SWR, 5.0f,
                     ameter_raw_to_deg(52.0f), ameter_raw_to_deg(213.0f), swr_on ? 0xFF3B30U : dim_arc);
    ameter_fb_draw_ring_ticks(s_ameter_bg_buf, AMETER_R_SWR, k_ameter_swr_pts, 7, swr_on, dim_arc);

    /* 4. ALC ring */
    bool alc_on = (ring_scale == AMETER_SCALE_ALC);
    dial_fb_draw_arc(s_ameter_bg_buf, AMETER_FB_W, AMETER_FB_H, AMETER_FB_X0, AMETER_FB_Y0,
                     (float)AMETER_CX, (float)AMETER_CY, (float)AMETER_R_ALC, 5.0f,
                     ameter_raw_to_deg(0.0f), ameter_raw_to_deg(70.0f), alc_on ? 0x42A5F5U : dim_arc);
    dial_fb_draw_arc(s_ameter_bg_buf, AMETER_FB_W, AMETER_FB_H, AMETER_FB_X0, AMETER_FB_Y0,
                     (float)AMETER_CX, (float)AMETER_CY, (float)AMETER_R_ALC, 5.0f,
                     ameter_raw_to_deg(70.0f), ameter_raw_to_deg(255.0f), alc_on ? 0xFF3B30U : dim_arc);
    ameter_fb_draw_ring_ticks(s_ameter_bg_buf, AMETER_R_ALC, k_ameter_alc_pts, 3, alc_on, dim_arc);

    s_ameter_bg_rendered_scale = active_scale;
    s_ameter_bg_rendered_po_mode = po_mode;
    lv_obj_invalidate(s_ameter_bg_img);
}

static void ameter_update_needle_geom(bool force_needle, bool force_peak)
{
    if (!s_ameter_needle) return;

    if (force_needle || fabsf(s_ameter_phys.pos - s_ameter_phys.last_drawn_pos) > 0.01f) {
        s_ameter_phys.last_drawn_pos = s_ameter_phys.pos;
        float rad = ameter_raw_to_rad(s_ameter_phys.pos);
        float c = cosf(rad);
        float sn = sinf(rad);
        float x0 = (float)AMETER_CX + 120.0f * c;
        float y0 = (float)AMETER_CY + 120.0f * sn;
        float x1 = (float)AMETER_CX + (float)(AMETER_R_S + 8) * c;
        float y1 = (float)AMETER_CY + (float)(AMETER_R_S + 8) * sn;
        meter_set_tight_line(s_ameter_needle, s_ameter_needle_pts, x0, y0, x1, y1, 4);
    }

    int cur_scale = (s_ameter_active_scale >= 0) ? s_ameter_active_scale : AMETER_SCALE_S;
    if (s_ameter_peak &&
        (force_peak || s_ameter_peak_raw != s_ameter_last_drawn_peak || cur_scale != s_ameter_last_peak_scale)) {
        s_ameter_last_drawn_peak = s_ameter_peak_raw;
        s_ameter_last_peak_scale = cur_scale;
        if (s_ameter_peak_raw > 2U) {
            int r = ameter_scale_radius(cur_scale);
            float prad = ameter_raw_to_rad((float)s_ameter_peak_raw);
            float pc = cosf(prad);
            float ps = sinf(prad);
            float px0 = (float)AMETER_CX + (float)(r - 12) * pc;
            float py0 = (float)AMETER_CY + (float)(r - 12) * ps;
            float px1 = (float)AMETER_CX + (float)(r + 12) * pc;
            float py1 = (float)AMETER_CY + (float)(r + 12) * ps;
            meter_set_tight_line(s_ameter_peak, s_ameter_peak_pts, px0, py0, px1, py1, 4);
            lv_obj_remove_flag(s_ameter_peak, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_ameter_peak, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void ameter_apply_active_scale(int active_scale)
{
    if (active_scale == s_ameter_active_scale) return;
    s_ameter_active_scale = active_scale;

    int ring_scale = (active_scale == AMETER_SCALE_AMP) ? AMETER_SCALE_PO : active_scale;
    const uint32_t dim_txt = 0x455064U;

    for (int i = 0; i < s_ameter_lbl_cnt; i++) {
        bool on = ((int)s_ameter_lbl_scale[i] == ring_scale);
        lv_obj_set_style_text_color(s_ameter_lbl_objs[i],
            lv_color_hex(on ? s_ameter_lbl_col[i] : dim_txt), 0);
    }
    ameter_render_bg_bitmap(active_scale, s_ameter_po_ring_mode);
    ameter_update_needle_geom(false, true);
}

static void ameter_set_po_ring_mode(int po_mode)
{
    if (po_mode < 0 || po_mode > 2) po_mode = 0;
    if (po_mode == s_ameter_po_ring_mode) return;
    s_ameter_po_ring_mode = po_mode;

    bool amp_mode = (po_mode > 0);
    if (s_ameter_po_tag_lbl_idx >= 0 && s_ameter_po_tag_lbl_idx < s_ameter_lbl_cnt) {
        lv_label_set_text(s_ameter_lbl_objs[s_ameter_po_tag_lbl_idx], amp_mode ? "AMP" : "PO");
        s_ameter_lbl_col[s_ameter_po_tag_lbl_idx] = amp_mode ? 0x00E676U : 0xFFD54FU;
    }

    int npts = amp_mode ? 7 : 6;
    for (int i = 0; i < 7; i++) {
        int lidx = s_ameter_po_lbl_idx[i];
        if (lidx < 0 || lidx >= s_ameter_lbl_cnt) continue;
        if (i >= npts) {
            lv_obj_add_flag(s_ameter_lbl_objs[lidx], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        const ameter_pt_t *pt = &k_ameter_po_pts[po_mode][i];
        float rad = ameter_raw_to_rad((float)pt->raw);
        float c = cosf(rad);
        float sn = sinf(rad);
        float r_lbl = (float)(AMETER_R_PO + 22);
        int lx = (int)(AMETER_CX + r_lbl * c) - 20;
        int ly = (int)(AMETER_CY + r_lbl * sn) - 9;
        lv_label_set_text(s_ameter_lbl_objs[lidx], pt->lbl ? pt->lbl : "");
        lv_obj_set_pos(s_ameter_lbl_objs[lidx], lx, ly);
        s_ameter_lbl_col[lidx] = pt->col;
        lv_obj_remove_flag(s_ameter_lbl_objs[lidx], LV_OBJ_FLAG_HIDDEN);
    }

    if (s_ameter_active_scale >= 0) {
        int cur = s_ameter_active_scale;
        s_ameter_active_scale = -1;
        ameter_apply_active_scale(cur);
    }
}

static void ameter_refresh_buttons(uint8_t meter_sel, bool amp_oper)
{
    bool amp_active = amp_oper && s_ameter_amp_sel;

    struct { lv_obj_t *btn; uint8_t code; uint32_t bg_on; uint32_t brd_on; } btns[3] = {
        { s_ameter_btn_po,  2, 0x1B3B28, 0x00E676 },
        { s_ameter_btn_swr, 3, 0x421418, 0xFF5252 },
        { s_ameter_btn_alc, 1, 0x102A45, 0x42A5F5 },
    };
    for (int i = 0; i < 3; i++) {
        if (!btns[i].btn) continue;
        bool sel = !amp_active && (meter_sel == btns[i].code);
        lv_obj_set_style_bg_color(btns[i].btn,
            lv_color_hex(sel ? btns[i].bg_on : 0x171D28), 0);
        lv_obj_set_style_border_color(btns[i].btn,
            lv_color_hex(sel ? btns[i].brd_on : 0x2F3A4D), 0);
        lv_obj_set_style_border_width(btns[i].btn, sel ? 3 : 1, 0);
    }

    if (s_ameter_btn_amp && s_ameter_lbl_amp) {
        if (!amp_oper) {
            lv_obj_add_state(s_ameter_btn_amp, LV_STATE_DISABLED);
            lv_obj_set_style_opa(s_ameter_btn_amp, LV_OPA_50, 0);
            lv_obj_set_style_bg_color(s_ameter_btn_amp, lv_color_hex(0x141820), 0);
            lv_obj_set_style_border_color(s_ameter_btn_amp, lv_color_hex(0x263143), 0);
            lv_obj_set_style_border_width(s_ameter_btn_amp, 1, 0);
            lv_obj_set_style_text_color(s_ameter_lbl_amp, lv_color_hex(0x607D8B), 0);
        } else {
            lv_obj_remove_state(s_ameter_btn_amp, LV_STATE_DISABLED);
            lv_obj_set_style_opa(s_ameter_btn_amp, LV_OPA_COVER, 0);
            lv_obj_set_style_bg_color(s_ameter_btn_amp,
                lv_color_hex(amp_active ? 0x1B3B28 : 0x171D28), 0);
            lv_obj_set_style_border_color(s_ameter_btn_amp,
                lv_color_hex(amp_active ? 0x00E676 : 0x2F3A4D), 0);
            lv_obj_set_style_border_width(s_ameter_btn_amp, amp_active ? 3 : 1, 0);
            lv_obj_set_style_text_color(s_ameter_lbl_amp,
                lv_color_hex(amp_active ? 0x00E676 : 0xFFFFFF), 0);
        }
    }
}

static void ameter_set_corner_labels(const char *mode_txt, uint32_t mode_col,
                                     const char *val_txt, uint32_t val_col)
{
    if (s_ameter_lbl_mode && mode_txt) {
        if (strcmp(s_ameter_last_mode_txt, mode_txt) != 0) {
            snprintf(s_ameter_last_mode_txt, sizeof(s_ameter_last_mode_txt), "%s", mode_txt);
            lv_label_set_text(s_ameter_lbl_mode, s_ameter_last_mode_txt);
        }
        if (s_ameter_last_mode_col != mode_col) {
            s_ameter_last_mode_col = mode_col;
            lv_obj_set_style_text_color(s_ameter_lbl_mode, lv_color_hex(mode_col), 0);
        }
    }
    if (s_ameter_lbl_val && val_txt) {
        if (strcmp(s_ameter_last_val_txt, val_txt) != 0) {
            snprintf(s_ameter_last_val_txt, sizeof(s_ameter_last_val_txt), "%s", val_txt);
            lv_label_set_text(s_ameter_lbl_val, s_ameter_last_val_txt);
        }
        if (s_ameter_last_val_col != val_col) {
            s_ameter_last_val_col = val_col;
            lv_obj_set_style_text_color(s_ameter_lbl_val, lv_color_hex(val_col), 0);
        }
    }
}

static uint8_t ameter_amp_watts_x10_to_raw(uint16_t w_x10, bool high_mode)
{
    uint32_t max_w_x10 = high_mode ? 5500U : 4500U;
    uint32_t r = ((uint32_t)w_x10 * 255U + max_w_x10 / 2U) / max_w_x10;
    if (r > 255U) r = 255U;
    return (uint8_t)r;
}

static void ameter_update_ui(const cat_rig_state_t *st)
{
    if (!st || !s_in_ameter_view) return;

    const amp_status_t *amp_st = amp_client_get_status();
    bool amp_oper = (amp_st && amp_st->state == AMP_STATE_OPERATE);
    if (s_ameter_amp_sel && !amp_oper) {
        /* Amp left OPER: clear persisted AMP selection and fall back to Radio PO */
        s_ameter_amp_sel = false;
        if (st->meter_sel != 2U) {
            cat_engine_set_tx_meter_sel(2U);
        }
    }

    bool amp_active = amp_oper && s_ameter_amp_sel;
    bool amp_high   = (amp_st && amp_st->power_level != 0U);
    int want_po_mode = !amp_active ? 0 : (amp_high ? 2 : 1);
    bool po_mode_changed = (want_po_mode != s_ameter_po_ring_mode);
    ameter_set_po_ring_mode(want_po_mode);

    int scale = AMETER_SCALE_S;
    if (st->is_tx) {
        if (amp_active)               scale = AMETER_SCALE_AMP;
        else if (st->meter_sel == 3U) scale = AMETER_SCALE_SWR;
        else if (st->meter_sel == 1U) scale = AMETER_SCALE_ALC;
        else                          scale = AMETER_SCALE_PO;
    }

    bool scale_changed = (scale != s_ameter_active_scale) || (scale == AMETER_SCALE_AMP && po_mode_changed);
    ameter_apply_active_scale(scale);
    ameter_refresh_buttons(st->meter_sel, amp_oper);

    uint32_t now_ms = lv_tick_get();
    uint8_t cur_raw = st->rm0_raw;
    uint8_t cur_pk  = st->rm0_peak_raw;

    if (scale_changed) {
        s_ameter_phys.env = 0.0f;
        s_ameter_phys.hold_until_ms = now_ms;
        s_ameter_amp_peak_raw = 0;
        s_ameter_amp_peak_ms = now_ms;
    }

    if (scale == AMETER_SCALE_AMP && amp_st) {
        cur_raw = ameter_amp_watts_x10_to_raw(amp_st->out_fwd_x10, amp_high);
        if (cur_raw >= s_ameter_amp_peak_raw) {
            s_ameter_amp_peak_raw = cur_raw;
            s_ameter_amp_peak_ms = now_ms;
        }
        cur_pk = s_ameter_amp_peak_raw;
    }

    s_ameter_target_raw = cur_raw;
    if (cur_pk != s_ameter_peak_raw) {
        s_ameter_peak_raw = cur_pk;
        ameter_update_needle_geom(false, true);
    }

    if (scale == AMETER_SCALE_PO || scale == AMETER_SCALE_AMP) {
        meter_phys_kick(&s_ameter_phys, (float)cur_raw, now_ms, AMETER_PO_PEP_HOLD_MS);
    }

    if (s_ameter_lbl_mode && s_ameter_lbl_val) {
        if (scale != s_ph_ameter_last_scale) {
            s_ph_ameter_last_scale = scale;
            txt_peak_hold_reset(&s_ph_ameter_val, 0.0f, now_ms);
        }

        char vbuf[20];
        if (scale == AMETER_SCALE_AMP && amp_st) {
            uint16_t out_w  = (uint16_t)((amp_st->out_fwd_x10 + 5U) / 10U);
            uint16_t held_w = txt_peak_hold_update(&s_ph_ameter_val, out_w, now_ms);
            uint16_t amb_w = amp_high ? 420U : 360U;
            uint16_t red_w = amp_high ? 500U : 420U;
            uint32_t col = (held_w > red_w) ? 0xFF3B30U : ((held_w > amb_w) ? 0xFFD54FU : 0x00E676U);
            snprintf(vbuf, sizeof(vbuf), "%u W", (unsigned)held_w);
            ameter_set_corner_labels(amp_high ? "TX  " LV_SYMBOL_CHARGE "  AMP HIGH"
                                              : "TX  " LV_SYMBOL_CHARGE "  AMP LOW",
                                     0x00E676U, vbuf, col);
        } else {
            uint8_t held_raw = (uint8_t)txt_peak_hold_update(&s_ph_ameter_val, cur_raw, now_ms);

            if (scale == AMETER_SCALE_S) {
                cat_format_smeter(held_raw, vbuf, sizeof(vbuf));
                uint32_t col = (held_raw > 130U) ? 0xFF5252U : 0x00E676U;
                ameter_set_corner_labels("RX  " LV_SYMBOL_VOLUME_MAX "  S-METER", 0x00E676U, vbuf, col);
            } else if (scale == AMETER_SCALE_PO) {
                uint16_t w = cat_meter_po_watts(held_raw);
                uint32_t col = (held_raw > 204U) ? 0xFF3B30U : ((held_raw > 111U) ? 0xFFD54FU : 0x00E676U);
                snprintf(vbuf, sizeof(vbuf), "%u W", (unsigned)w);
                ameter_set_corner_labels("TX  " LV_SYMBOL_WIFI "  RF POWER", 0xFF5252U, vbuf, col);
            } else if (scale == AMETER_SCALE_SWR) {
                uint16_t swr10 = cat_meter_swr_x10(held_raw);
                uint32_t col = (held_raw > 52U) ? 0xFF3B30U : ((held_raw > 35U) ? 0xFFD54FU : 0x00E676U);
                if (swr10 >= 999U) {
                    snprintf(vbuf, sizeof(vbuf), "INF");
                } else {
                    snprintf(vbuf, sizeof(vbuf), "%u.%u : 1",
                             (unsigned)(swr10 / 10U), (unsigned)(swr10 % 10U));
                }
                ameter_set_corner_labels("TX  " LV_SYMBOL_WIFI "  SWR", 0xFF5252U, vbuf, col);
            } else {
                uint32_t pct = ((uint32_t)alc_to_log(held_raw) * 100U) / 255U;
                uint32_t col = (held_raw > 70U) ? 0xFF3B30U : 0x42A5F5U;
                snprintf(vbuf, sizeof(vbuf), "%u%%", (unsigned)pct);
                ameter_set_corner_labels("TX  " LV_SYMBOL_WIFI "  ALC", 0x42A5F5U, vbuf, col);
            }
        }
    }
}

static void set_ameter_overlay(bool open)
{
    if (!s_ameter_cont || !s_tab_cont || !s_grid_cont) return;
    if (s_in_ameter_view == open) return;
    s_in_ameter_view = open;

    if (open) {
        if (s_in_mode_view) {
            s_in_mode_view = false;
            if (s_mode_cont) lv_obj_add_flag(s_mode_cont, LV_OBJ_FLAG_HIDDEN);
        }
        if (s_in_freq_view) {
            s_in_freq_view = false;
            if (s_freq_cont) lv_obj_add_flag(s_freq_cont, LV_OBJ_FLAG_HIDDEN);
        }
        if (s_in_scope_view) set_scope_overlay(false);
        if (s_in_qrm_view) set_qrm_overlay(false);
        if (s_in_amp_mon_view) set_amp_mon_overlay(false);
        if (s_tx_cont) lv_obj_add_flag(s_tx_cont, LV_OBJ_FLAG_HIDDEN);
        s_in_tx_view = false;

        lv_obj_add_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_ameter_cont, LV_OBJ_FLAG_HIDDEN);

        uint32_t now_ms = lv_tick_get();
        s_ameter_amp_sel = false;
        ameter_set_po_ring_mode(0);
        meter_phys_reset(&s_ameter_phys, 0.0f, now_ms);
        s_ameter_target_raw = 0;
        s_ameter_peak_raw = 0;
        s_ameter_last_drawn_peak = 255;
        s_ameter_last_peak_scale = -1;
        s_ameter_amp_peak_raw = 0;
        s_ameter_amp_peak_ms = now_ms;
        s_ameter_active_scale = -1;
        s_ameter_last_mode_txt[0] = '\0';
        s_ameter_last_val_txt[0] = '\0';
        cat_engine_set_analog_meter_mode(true);
        ameter_update_ui(cat_engine_get_state());
        ameter_update_needle_geom(true, true);
    } else {
        s_ameter_amp_sel = false;
        ameter_set_po_ring_mode(0);
        lv_obj_add_flag(s_ameter_cont, LV_OBJ_FLAG_HIDDEN);
        cat_engine_set_analog_meter_mode(false);
        if (!s_in_tx_view && !s_in_qrm_view && !s_in_mode_view && !s_in_freq_view && !s_in_amp_mon_view) {
            lv_obj_remove_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (s_btn_ameter && s_lbl_ameter_btn) {
        lv_obj_set_style_bg_color(s_btn_ameter,
            lv_color_hex(open ? 0x1E88E5 : 0x1D2535), 0);
        lv_obj_set_style_border_color(s_btn_ameter,
            lv_color_hex(open ? 0x90CAF9 : 0x37474F), 0);
        lv_obj_set_style_text_color(s_lbl_ameter_btn,
            lv_color_hex(open ? 0xFFFFFF : 0x90CAF9), 0);
    }
}

static void ameter_toggle_cb(lv_event_t *e)
{
    (void)e;
    if (s_rig_locked_offline) return;
    set_ameter_overlay(!s_in_ameter_view);
}

static void ameter_sel_cb(lv_event_t *e)
{
    uint8_t code = (uint8_t)(uintptr_t)lv_event_get_user_data(e);
    s_ameter_amp_sel = false;
    cat_engine_set_tx_meter_sel(code);
    ameter_update_ui(cat_engine_get_state());
}

static void ameter_amp_cb(lv_event_t *e)
{
    (void)e;
    const amp_status_t *amp_st = amp_client_get_status();
    if (!amp_st || amp_st->state != AMP_STATE_OPERATE) return;
    s_ameter_amp_sel = true;
    ameter_update_ui(cat_engine_get_state());
}

static void ameter_back_cb(lv_event_t *e)
{
    (void)e;
    set_ameter_overlay(false);
}

static void ameter_add_tick_lbl(uint8_t scale, int r, uint8_t raw, const char *txt, uint32_t col)
{
    if (!txt || !txt[0] || s_ameter_lbl_cnt >= AMETER_MAX_LBLS) return;
    float rad = ameter_raw_to_rad((float)raw);
    float c = cosf(rad);
    float sn = sinf(rad);
    float r_lbl = (float)(r + 22);
    int lx = (int)(AMETER_CX + r_lbl * c) - 20;
    int ly = (int)(AMETER_CY + r_lbl * sn) - 9;

    lv_obj_t *lbl = lv_label_create(s_ameter_dial);
    lv_label_set_text(lbl, txt);
    lv_obj_set_width(lbl, 40);
    lv_obj_set_style_text_align(lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(lbl, lv_color_hex(col), 0);
    lv_obj_set_style_text_font(lbl, UI_FONT_14, 0);
    lv_obj_set_pos(lbl, lx, ly);
    int idx = s_ameter_lbl_cnt++;
    s_ameter_lbl_objs[idx] = lbl;
    s_ameter_lbl_scale[idx] = scale;
    s_ameter_lbl_col[idx] = col;
}

static void ameter_add_scale_tag(uint8_t scale, int r, const char *txt, uint32_t col)
{
    if (s_ameter_lbl_cnt >= AMETER_MAX_LBLS) return;
    float rad = ameter_raw_to_rad(0.0f) - 0.08f;
    int lx = (int)(AMETER_CX + r * cosf(rad)) - 42;
    int ly = (int)(AMETER_CY + r * sinf(rad)) - 8;

    lv_obj_t *lbl = lv_label_create(s_ameter_dial);
    lv_label_set_text(lbl, txt);
    lv_obj_set_width(lbl, 42);
    lv_obj_set_style_text_align(lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_color(lbl, lv_color_hex(col), 0);
    lv_obj_set_style_text_font(lbl, UI_FONT_14, 0);
    lv_obj_set_pos(lbl, lx, ly);
    int idx = s_ameter_lbl_cnt++;
    s_ameter_lbl_objs[idx] = lbl;
    s_ameter_lbl_scale[idx] = scale;
    s_ameter_lbl_col[idx] = col;
}

static lv_obj_t *ameter_make_bezel_btn(lv_obj_t *parent, const char *txt, lv_event_cb_t cb, void *ud, lv_obj_t **out_lbl)
{
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_size(b, 178, 56);
    lv_obj_set_style_radius(b, 10, 0);
    lv_obj_set_style_bg_color(b, lv_color_hex(0x171D28), 0);
    lv_obj_set_style_border_width(b, 1, 0);
    lv_obj_set_style_border_color(b, lv_color_hex(0x2F3A4D), 0);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, ud);

    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(l, UI_FONT_18, 0);
    lv_obj_center(l);
    if (out_lbl) *out_lbl = l;
    return b;
}

static void build_analog_meter_overlay(lv_obj_t *scr)
{
    s_ameter_cont = lv_obj_create(scr);
    lv_obj_set_size(s_ameter_cont, 1004, 474);
    lv_obj_align(s_ameter_cont, LV_ALIGN_TOP_MID, 0, 76);
    lv_obj_set_style_bg_color(s_ameter_cont, lv_color_hex(0x0D1117), 0);
    lv_obj_set_style_border_width(s_ameter_cont, 0, 0);
    lv_obj_set_style_pad_all(s_ameter_cont, 0, 0);
    lv_obj_remove_flag(s_ameter_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_ameter_cont, LV_OBJ_FLAG_HIDDEN);

    /* Instrument Dial Face */
    s_ameter_dial = lv_obj_create(s_ameter_cont);
    lv_obj_set_size(s_ameter_dial, 988, 386);
    lv_obj_set_pos(s_ameter_dial, 8, 2);
    lv_obj_set_style_bg_color(s_ameter_dial, lv_color_hex(AMETER_BG_HEX), 0);
    lv_obj_set_style_border_width(s_ameter_dial, 2, 0);
    lv_obj_set_style_border_color(s_ameter_dial, lv_color_hex(0x232E40), 0);
    lv_obj_set_style_radius(s_ameter_dial, 14, 0);
    lv_obj_set_style_pad_all(s_ameter_dial, 0, 0);
    lv_obj_remove_flag(s_ameter_dial, LV_OBJ_FLAG_SCROLLABLE);

    /* Pre-rendered RGB565 dial arcs + ticks (eliminates per-frame lv_arc rasterization) */
    s_ameter_bg_img = lv_image_create(s_ameter_dial);
    lv_obj_set_size(s_ameter_bg_img, AMETER_FB_W, AMETER_FB_H);
    lv_obj_set_pos(s_ameter_bg_img, AMETER_FB_X0, AMETER_FB_Y0);
    lv_obj_remove_flag(s_ameter_bg_img, LV_OBJ_FLAG_CLICKABLE);

    /* 1. S-Meter labels */
    ameter_add_scale_tag(AMETER_SCALE_S, AMETER_R_S, "S", 0x00E676);
    for (int i = 0; i < 15; i++) {
        ameter_add_tick_lbl(AMETER_SCALE_S, AMETER_R_S, k_ameter_s_pts[i].raw,
                            k_ameter_s_pts[i].lbl, k_ameter_s_pts[i].col);
    }

    /* 2. PO / AMP labels (dynamically switches between Radio 5-150W, Amp LOW 0-450W, Amp HIGH 0-550W) */
    s_ameter_po_tag_lbl_idx = s_ameter_lbl_cnt;
    ameter_add_scale_tag(AMETER_SCALE_PO, AMETER_R_PO, "PO", 0xFFD54F);
    for (int i = 0; i < 6; i++) {
        s_ameter_po_lbl_idx[i] = s_ameter_lbl_cnt;
        ameter_add_tick_lbl(AMETER_SCALE_PO, AMETER_R_PO, k_ameter_po_pts[0][i].raw,
                            k_ameter_po_pts[0][i].lbl, k_ameter_po_pts[0][i].col);
    }
    /* 7th PO label slot used in AMP LOW (450W) / HIGH (550W) modes */
    s_ameter_po_lbl_idx[6] = s_ameter_lbl_cnt;
    ameter_add_tick_lbl(AMETER_SCALE_PO, AMETER_R_PO, 255, "550", 0xFF3B30);
    lv_obj_add_flag(s_ameter_lbl_objs[s_ameter_po_lbl_idx[6]], LV_OBJ_FLAG_HIDDEN);

    /* 3. SWR labels */
    ameter_add_scale_tag(AMETER_SCALE_SWR, AMETER_R_SWR, "SWR", 0xFF5252);
    for (int i = 0; i < 7; i++) {
        ameter_add_tick_lbl(AMETER_SCALE_SWR, AMETER_R_SWR, k_ameter_swr_pts[i].raw,
                            k_ameter_swr_pts[i].lbl, k_ameter_swr_pts[i].col);
    }

    /* 4. ALC labels */
    ameter_add_scale_tag(AMETER_SCALE_ALC, AMETER_R_ALC, "ALC", 0x42A5F5);
    for (int i = 0; i < 3; i++) {
        ameter_add_tick_lbl(AMETER_SCALE_ALC, AMETER_R_ALC, k_ameter_alc_pts[i].raw,
                            k_ameter_alc_pts[i].lbl, k_ameter_alc_pts[i].col);
    }

    /* Corner Digital Readouts */
    s_ameter_lbl_mode = lv_label_create(s_ameter_dial);
    lv_label_set_text(s_ameter_lbl_mode, "RX  " LV_SYMBOL_VOLUME_MAX "  S-METER");
    lv_obj_set_style_text_color(s_ameter_lbl_mode, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_ameter_lbl_mode, UI_FONT_18, 0);
    lv_obj_set_pos(s_ameter_lbl_mode, 22, 16);

    s_ameter_lbl_val = lv_label_create(s_ameter_dial);
    lv_label_set_text(s_ameter_lbl_val, "S0");
    lv_obj_set_style_text_color(s_ameter_lbl_val, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_ameter_lbl_val, UI_FONT_36, 0);
    lv_obj_align(s_ameter_lbl_val, LV_ALIGN_TOP_RIGHT, -24, 12);

    /* Peak-Hold Marker on Active Arc (tight bounding box) */
    s_ameter_peak = lv_line_create(s_ameter_dial);
    lv_obj_set_style_line_width(s_ameter_peak, 4, 0);
    lv_obj_set_style_line_color(s_ameter_peak, lv_color_hex(0x00E5FF), 0);
    lv_obj_set_style_line_rounded(s_ameter_peak, true, 0);
    lv_obj_add_flag(s_ameter_peak, LV_OBJ_FLAG_HIDDEN);

    /* Single Mechanical Needle (tight bounding box) */
    s_ameter_needle = lv_line_create(s_ameter_dial);
    lv_obj_set_style_line_width(s_ameter_needle, 4, 0);
    lv_obj_set_style_line_color(s_ameter_needle, lv_color_hex(0xFF5252), 0);
    lv_obj_set_style_line_rounded(s_ameter_needle, true, 0);

    /* Option A: Bottom Bezel Illuminated Bench Push-Buttons */
    lv_obj_t *bar = lv_obj_create(s_ameter_cont);
    lv_obj_set_size(bar, 988, 76);
    lv_obj_set_pos(bar, 8, 394);
    lv_obj_set_style_bg_color(bar, lv_color_hex(0x121721), 0);
    lv_obj_set_style_border_width(bar, 1, 0);
    lv_obj_set_style_border_color(bar, lv_color_hex(0x232E40), 0);
    lv_obj_set_style_radius(bar, 12, 0);
    lv_obj_set_style_pad_hor(bar, 14, 0);
    lv_obj_set_style_pad_column(bar, 16, 0);
    lv_obj_set_flex_flow(bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(bar, LV_OBJ_FLAG_SCROLLABLE);

    s_ameter_btn_po   = ameter_make_bezel_btn(bar, "PO",   ameter_sel_cb,  (void *)(uintptr_t)2, NULL);
    s_ameter_btn_swr  = ameter_make_bezel_btn(bar, "SWR",  ameter_sel_cb,  (void *)(uintptr_t)3, NULL);
    s_ameter_btn_alc  = ameter_make_bezel_btn(bar, "ALC",  ameter_sel_cb,  (void *)(uintptr_t)1, NULL);
    s_ameter_btn_amp  = ameter_make_bezel_btn(bar, "AMP",  ameter_amp_cb,  NULL, &s_ameter_lbl_amp);
    lv_obj_t *btn_bk  = ameter_make_bezel_btn(bar, "BACK", ameter_back_cb, NULL, NULL);
    lv_obj_set_style_bg_color(btn_bk, lv_color_hex(0x263238), 0);
    lv_obj_set_style_border_color(btn_bk, lv_color_hex(0x546E7A), 0);
}

static float qrm_hz_to_x(float hz, float f_max)
{
    if (hz < 0.0f) hz = 0.0f;
    if (hz > f_max) hz = f_max;
    return (float)QRM_PLOT_X0 + (hz / f_max) * (float)QRM_PLOT_W;
}

static void qrm_style_toggle(lv_obj_t *btn, bool on, uint32_t bg_on, uint32_t brd_on)
{
    if (!btn) return;
    lv_obj_set_style_bg_color(btn, lv_color_hex(on ? bg_on : 0x171D28), 0);
    lv_obj_set_style_border_color(btn, lv_color_hex(on ? brd_on : 0x2F3A4D), 0);
    lv_obj_set_style_border_width(btn, on ? 2 : 1, 0);
}

static void qrm_update_grid_axis(bool cw_mode)
{
    float f_max = cw_mode ? 1600.0f : 3200.0f;
    static const uint16_t k_ssb_ticks[QRM_GRID_MAX] = { 400, 800, 1200, 1600, 2000, 2400, 2800, 3200 };
    static const uint16_t k_cw_ticks[QRM_GRID_MAX]  = { 200, 400,  600,  800, 1000, 1200, 1400, 1600 };
    const uint16_t *ticks = cw_mode ? k_cw_ticks : k_ssb_ticks;

    for (int i = 0; i < QRM_GRID_MAX; i++) {
        float x = qrm_hz_to_x((float)ticks[i], f_max);
        s_qrm_grid_pts[i][0].x = (lv_value_precise_t)x;
        s_qrm_grid_pts[i][0].y = QRM_PLOT_Y_TOP;
        s_qrm_grid_pts[i][1].x = (lv_value_precise_t)x;
        s_qrm_grid_pts[i][1].y = QRM_PLOT_Y_BOT;
        if (s_qrm_grid_lines[i]) {
            lv_line_set_points(s_qrm_grid_lines[i], s_qrm_grid_pts[i], 2);
        }
        if (s_qrm_grid_lbls[i]) {
            if (ticks[i] >= 1000U) {
                lv_label_set_text_fmt(s_qrm_grid_lbls[i], "%u.%uk",
                                      (unsigned)(ticks[i] / 1000U),
                                      (unsigned)((ticks[i] % 1000U) / 100U));
            } else {
                lv_label_set_text_fmt(s_qrm_grid_lbls[i], "%u", (unsigned)ticks[i]);
            }
            lv_obj_set_pos(s_qrm_grid_lbls[i], (int)x - 22, QRM_PLOT_Y_BOT + 4);
        }
    }

    if (s_qrm_cw_line) {
        if (cw_mode) {
            float x = qrm_hz_to_x(700.0f, f_max);
            s_qrm_cw_pts[0].x = (lv_value_precise_t)x;
            s_qrm_cw_pts[0].y = QRM_PLOT_Y_TOP - 4;
            s_qrm_cw_pts[1].x = (lv_value_precise_t)x;
            s_qrm_cw_pts[1].y = QRM_PLOT_Y_BOT;
            lv_line_set_points(s_qrm_cw_line, s_qrm_cw_pts, 2);
            lv_obj_remove_flag(s_qrm_cw_line, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_qrm_cw_line, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static float qrm_eval_response(float f_hz, float f_center, float hw, float skirt,
                               bool contour_on, float c_hz, float c_sigma, int8_t c_lvl,
                               bool notch_on, float n_hz, float n_hw)
{
    float dist = fabsf(f_hz - f_center);
    float gain = 0.0f;
    if (dist <= hw) {
        gain = 1.0f;
    } else if (dist < hw + skirt) {
        gain = 1.0f - (dist - hw) / skirt;
    }

    /* EX112 (-40..+20 dB) & EX113 (Q width 01..11): symmetric boost (+15) and cut (-15) */
    if (contour_on && gain > 0.02f && c_lvl != 0) {
        float d = (f_hz - c_hz) / c_sigma;
        float shape = expf(-0.5f * d * d);
        float delta = (float)c_lvl * 0.025f;
        if (delta >  0.50f) delta =  0.50f;
        if (delta < -0.95f) delta = -0.95f;
        gain *= (1.0f + delta * shape);
    }

    /* Menu 114 (WIDE): sharp, deep crimson V-notch slicing to the floor */
    if (notch_on && gain > 0.02f) {
        float nd = fabsf(f_hz - n_hz);
        if (nd < n_hw) {
            float att = 1.0f - (nd / n_hw);
            gain *= (1.0f - 0.96f * att);
        }
    }

    if (gain < 0.0f) gain = 0.0f;
    if (gain > 1.50f) gain = 1.50f;
    return gain;
}

static void qrm_redraw_scope(void)
{
    if (!s_qrm_scope) return;

    bool cw = cat_dsp_is_cw_mode(s_qrm_loc.mode_str);
    bool if_ok = cat_dsp_is_if_supported(s_qrm_loc.mode_str);
    if (cw != s_qrm_last_cw) {
        s_qrm_last_cw = cw;
        qrm_update_grid_axis(cw);
    }

    float f_max    = cw ? 1600.0f : 3200.0f;
    float nom_ctr  = cw ? 700.0f  : 1500.0f;
    float nom_w    = cw ? 500.0f  : 2400.0f;
    float skirt    = cw ? 55.0f   : 150.0f;
    uint8_t c_q    = (s_qrm_loc.contour_width >= 1U && s_qrm_loc.contour_width <= 11U)
                         ? s_qrm_loc.contour_width : 10U;
    float c_wscale = 0.16f + 0.084f * (float)c_q; /* 01=narrowest .. 10=1.0x .. 11=widest */
    float c_sigma  = (cw ? 110.0f : 260.0f) * c_wscale;
    float n_hw     = cw ? 55.0f   : 120.0f;

    uint16_t cur_w_hz = cat_dsp_width_hz(s_qrm_loc.mode_str, s_qrm_loc.width_idx);
    float f_center = nom_ctr + (float)s_qrm_loc.shift_hz;
    float hw       = (float)cur_w_hz * 0.5f;

    /* 1. Ghost Reference Trapezoid (nominal 0 dB flat passband) */
    float g_hw = nom_w * 0.5f;
    s_qrm_ghost_pts[0].x = (lv_value_precise_t)qrm_hz_to_x(nom_ctr - g_hw - skirt, f_max);
    s_qrm_ghost_pts[0].y = QRM_PLOT_Y_BOT;
    s_qrm_ghost_pts[1].x = (lv_value_precise_t)qrm_hz_to_x(nom_ctr - g_hw, f_max);
    s_qrm_ghost_pts[1].y = QRM_PLOT_Y_BASE;
    s_qrm_ghost_pts[2].x = (lv_value_precise_t)qrm_hz_to_x(nom_ctr + g_hw, f_max);
    s_qrm_ghost_pts[2].y = QRM_PLOT_Y_BASE;
    s_qrm_ghost_pts[3].x = (lv_value_precise_t)qrm_hz_to_x(nom_ctr + g_hw + skirt, f_max);
    s_qrm_ghost_pts[3].y = QRM_PLOT_Y_BOT;
    lv_line_set_points(s_qrm_ghost_line, s_qrm_ghost_pts, 4);

    /* 2. Translucent Active Passband Fill (0 dB reference height) */
    float x_lo = qrm_hz_to_x(f_center - hw, f_max);
    float x_hi = qrm_hz_to_x(f_center + hw, f_max);
    int fill_w = (int)(x_hi - x_lo);
    if (fill_w < 4) fill_w = 4;
    if (s_qrm_pb_fill) {
        if (if_ok) {
            lv_obj_set_pos(s_qrm_pb_fill, (int)x_lo, QRM_PLOT_Y_BASE);
            lv_obj_set_size(s_qrm_pb_fill, fill_w, QRM_PLOT_BASE_H);
            lv_obj_remove_flag(s_qrm_pb_fill, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_qrm_pb_fill, LV_OBJ_FLAG_HIDDEN);
        }
    }

    /* 3. Composite Passband Response Curve */
    for (int i = 0; i < QRM_CURVE_PTS; i++) {
        float t = (float)i / (float)(QRM_CURVE_PTS - 1);
        float f = t * f_max;
        float g = if_ok ? qrm_eval_response(f, f_center, hw, skirt,
                                            s_qrm_loc.contour_on, (float)s_qrm_loc.contour_hz, c_sigma, s_qrm_loc.contour_lvl,
                                            s_qrm_loc.notch_on, (float)s_qrm_loc.notch_hz, n_hw)
                        : 0.0f;
        s_qrm_curve_pts[i].x = (lv_value_precise_t)(QRM_PLOT_X0 + t * (float)QRM_PLOT_W);
        s_qrm_curve_pts[i].y = (lv_value_precise_t)(QRM_PLOT_Y_BOT - g * (float)QRM_PLOT_BASE_H);
    }
    lv_line_set_points(s_qrm_curve_line, s_qrm_curve_pts, QRM_CURVE_PTS);
    if (if_ok) lv_obj_remove_flag(s_qrm_curve_line, LV_OBJ_FLAG_HIDDEN);
    else       lv_obj_add_flag(s_qrm_curve_line, LV_OBJ_FLAG_HIDDEN);

    /* 4. Glowing Amber Contour Boost/Dip Overlay (EX112 level / EX113 width) */
    if (s_qrm_contour_line) {
        if (if_ok && s_qrm_loc.contour_on) {
            float span = c_sigma * 2.2f;
            float f0 = (float)s_qrm_loc.contour_hz - span;
            float f1 = (float)s_qrm_loc.contour_hz + span;
            for (int i = 0; i < QRM_CONTOUR_PTS; i++) {
                float f = f0 + ((float)i / (float)(QRM_CONTOUR_PTS - 1)) * (f1 - f0);
                float g = qrm_eval_response(f, f_center, hw, skirt,
                                            true, (float)s_qrm_loc.contour_hz, c_sigma, s_qrm_loc.contour_lvl,
                                            false, 0.0f, 1.0f);
                s_qrm_contour_pts[i].x = (lv_value_precise_t)qrm_hz_to_x(f, f_max);
                s_qrm_contour_pts[i].y = (lv_value_precise_t)(QRM_PLOT_Y_BOT - g * (float)QRM_PLOT_BASE_H);
            }
            lv_line_set_points(s_qrm_contour_line, s_qrm_contour_pts, QRM_CONTOUR_PTS);
            lv_obj_remove_flag(s_qrm_contour_line, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_qrm_contour_line, LV_OBJ_FLAG_HIDDEN);
        }
    }

    /* 5. Glowing Crimson Manual Notch V-Cut Overlay (Menu 114 WIDE) */
    if (s_qrm_notch_line) {
        if (if_ok && s_qrm_loc.notch_on) {
            float nf = (float)s_qrm_loc.notch_hz;
            float f_pts[5] = { nf - n_hw, nf - n_hw * 0.45f, nf, nf + n_hw * 0.45f, nf + n_hw };
            for (int i = 0; i < 5; i++) {
                float g = qrm_eval_response(f_pts[i], f_center, hw, skirt,
                                            s_qrm_loc.contour_on, (float)s_qrm_loc.contour_hz, c_sigma, s_qrm_loc.contour_lvl,
                                            true, nf, n_hw);
                s_qrm_notch_pts[i].x = (lv_value_precise_t)qrm_hz_to_x(f_pts[i], f_max);
                s_qrm_notch_pts[i].y = (lv_value_precise_t)(QRM_PLOT_Y_BOT - g * (float)QRM_PLOT_BASE_H);
            }
            lv_line_set_points(s_qrm_notch_line, s_qrm_notch_pts, 5);
            lv_obj_remove_flag(s_qrm_notch_line, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_qrm_notch_line, LV_OBJ_FLAG_HIDDEN);
        }
    }

    /* 6. Scope Top HUD + N/A Banner */
    if (s_qrm_lbl_mode) {
        if (if_ok) {
            lv_label_set_text_fmt(s_qrm_lbl_mode, "IF DSP  %s", s_qrm_loc.mode_str);
            lv_obj_set_style_text_color(s_qrm_lbl_mode, lv_color_hex(0x00E676), 0);
        } else {
            lv_label_set_text_fmt(s_qrm_lbl_mode, "IF DSP N/A  %s", s_qrm_loc.mode_str);
            lv_obj_set_style_text_color(s_qrm_lbl_mode, lv_color_hex(0xFFB300), 0);
        }
    }
    if (s_qrm_lbl_na) {
        if (if_ok) lv_obj_add_flag(s_qrm_lbl_na, LV_OBJ_FLAG_HIDDEN);
        else       lv_obj_remove_flag(s_qrm_lbl_na, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_qrm_lbl_hud) {
        char hud[96];
        int pos = snprintf(hud, sizeof(hud), "W: %u Hz  |  S: %+d Hz",
                           (unsigned)cur_w_hz, (int)s_qrm_loc.shift_hz);
        if (s_qrm_loc.contour_on && pos > 0 && (size_t)pos < sizeof(hud)) {
            pos += snprintf(hud + pos, sizeof(hud) - (size_t)pos,
                            "  |  CTR: %u Hz", (unsigned)s_qrm_loc.contour_hz);
        }
        if (s_qrm_loc.notch_on && pos > 0 && (size_t)pos < sizeof(hud)) {
            snprintf(hud + pos, sizeof(hud) - (size_t)pos,
                     "  |  NOTCH: %u Hz", (unsigned)s_qrm_loc.notch_hz);
        }
        lv_label_set_text(s_qrm_lbl_hud, hud);
    }
}

static void qrm_refresh_preset_labels(void)
{
    const panel_cfg_t *cfg = btn_store_get_cfg();
    if (s_qrm_lbl_p1) {
        const char *l1 = cfg->qrm_presets[0].label;
        lv_label_set_text(s_qrm_lbl_p1, (l1 && l1[0]) ? l1 : "DX NAR");
    }
    if (s_qrm_lbl_p2) {
        const char *l2 = cfg->qrm_presets[1].label;
        lv_label_set_text(s_qrm_lbl_p2, (l2 && l2[0]) ? l2 : "TIGHT");
    }
}

static void qrm_refresh_controls(void)
{
    uint8_t max_w = cat_dsp_width_max_idx(s_qrm_loc.mode_str);
    if (s_qrm_sliders[QRM_SL_WIDTH]) {
        lv_slider_set_range(s_qrm_sliders[QRM_SL_WIDTH], 0, (int32_t)max_w);
    }

    if (!(s_qrm_drag_mask & (1U << QRM_SL_WIDTH))) {
        lv_slider_set_value(s_qrm_sliders[QRM_SL_WIDTH], s_qrm_loc.width_idx, LV_ANIM_OFF);
    }
    if (!(s_qrm_drag_mask & (1U << QRM_SL_SHIFT))) {
        lv_slider_set_value(s_qrm_sliders[QRM_SL_SHIFT], s_qrm_loc.shift_hz / 20, LV_ANIM_OFF);
    }
    if (!(s_qrm_drag_mask & (1U << QRM_SL_CONTOUR))) {
        lv_slider_set_value(s_qrm_sliders[QRM_SL_CONTOUR], s_qrm_loc.contour_hz / 10, LV_ANIM_OFF);
    }
    if (!(s_qrm_drag_mask & (1U << QRM_SL_NOTCH))) {
        lv_slider_set_value(s_qrm_sliders[QRM_SL_NOTCH], s_qrm_loc.notch_hz / 10, LV_ANIM_OFF);
    }

    uint16_t whz = cat_dsp_width_hz(s_qrm_loc.mode_str, s_qrm_loc.width_idx);
    if (s_qrm_loc.width_idx == 0) {
        lv_label_set_text_fmt(s_qrm_val_lbls[QRM_SL_WIDTH], "%u Hz (DEF)", (unsigned)whz);
    } else {
        lv_label_set_text_fmt(s_qrm_val_lbls[QRM_SL_WIDTH], "%u Hz", (unsigned)whz);
    }
    lv_label_set_text_fmt(s_qrm_val_lbls[QRM_SL_SHIFT],   "%+d Hz", (int)s_qrm_loc.shift_hz);
    lv_label_set_text_fmt(s_qrm_val_lbls[QRM_SL_CONTOUR], "%u Hz (%+d W%u)",
                          (unsigned)s_qrm_loc.contour_hz,
                          (int)s_qrm_loc.contour_lvl,
                          (unsigned)s_qrm_loc.contour_width);
    lv_label_set_text_fmt(s_qrm_val_lbls[QRM_SL_NOTCH],   "%u Hz",  (unsigned)s_qrm_loc.notch_hz);

    qrm_style_toggle(s_qrm_btn_contour, s_qrm_loc.contour_on,      0x3D2B00, 0xFFB300);
    qrm_style_toggle(s_qrm_btn_ctr_dn,  s_qrm_loc.contour_lvl < 0, 0x3D2B00, 0xFFB300);
    qrm_style_toggle(s_qrm_btn_ctr_up,  s_qrm_loc.contour_lvl > 0, 0x0B291B, 0x00E676);
    qrm_style_toggle(s_qrm_btn_notch,   s_qrm_loc.notch_on,   0x421418, 0xFF3B30);
    qrm_style_toggle(s_qrm_btn_nb,      s_qrm_loc.nb_on,      0x3D2B00, 0xFFB300);
    qrm_style_toggle(s_qrm_btn_dnf,     s_qrm_loc.dnf_on,     0x421418, 0xFF5252);
}

static void qrm_sync_from_rig(const cat_rig_state_t *st)
{
    if (!st || !s_in_qrm_view) return;

    bool changed = false;
    if (strcmp(s_qrm_loc.mode_str, st->mode_str) != 0) {
        snprintf(s_qrm_loc.mode_str, sizeof(s_qrm_loc.mode_str), "%s", st->mode_str);
        changed = true;
    }

    /* Apply ONLY DSP fields explicitly received in the latest CAT scan frame.
     * Routine IF;/TX;/BY; polls carry dsp_rx_mask == 0 so sliders never snap back. */
    uint16_t m = st->dsp_rx_mask;
    if ((m & CAT_DSP_BIT_WIDTH) && !(s_qrm_drag_mask & (1U << QRM_SL_WIDTH))) {
        s_qrm_loc.width_idx = st->dsp_width_idx;
        changed = true;
    }
    if ((m & CAT_DSP_BIT_SHIFT) && !(s_qrm_drag_mask & (1U << QRM_SL_SHIFT))) {
        s_qrm_loc.shift_hz = st->dsp_shift_hz;
        changed = true;
    }
    if ((m & CAT_DSP_BIT_CONTOUR_HZ) && !(s_qrm_drag_mask & (1U << QRM_SL_CONTOUR))) {
        s_qrm_loc.contour_hz = st->dsp_contour_hz;
        changed = true;
    }
    if ((m & CAT_DSP_BIT_NOTCH_HZ) && !(s_qrm_drag_mask & (1U << QRM_SL_NOTCH))) {
        s_qrm_loc.notch_hz = st->dsp_notch_hz;
        changed = true;
    }
    if (m & CAT_DSP_BIT_CONTOUR_ON) {
        s_qrm_loc.contour_on = st->dsp_contour_on;
        changed = true;
    }
    if (m & CAT_DSP_BIT_CONTOUR_LVL) {
        s_qrm_loc.contour_lvl = st->dsp_contour_lvl;
        changed = true;
    }
    if (m & CAT_DSP_BIT_CONTOUR_W) {
        s_qrm_loc.contour_width = st->dsp_contour_width;
        changed = true;
    }
    if (m & CAT_DSP_BIT_NOTCH_ON) {
        s_qrm_loc.notch_on = st->dsp_notch_on;
        changed = true;
    }
    if (m & CAT_DSP_BIT_NB_ON) {
        s_qrm_loc.nb_on = st->dsp_nb_on;
        changed = true;
    }
    if (m & CAT_DSP_BIT_DNF_ON) {
        s_qrm_loc.dnf_on = st->dsp_dnf_on;
        changed = true;
    }

    if (changed) {
        qrm_refresh_controls();
        qrm_redraw_scope();
    }
}

static void qrm_send_slider_cat(int id)
{
    char cmd[24];
    cmd[0] = '\0';
    switch (id) {
        case QRM_SL_WIDTH:
            snprintf(cmd, sizeof(cmd), "SH0%02u;", (unsigned)s_qrm_loc.width_idx);
            break;
        case QRM_SL_SHIFT: {
            char sign = (s_qrm_loc.shift_hz < 0) ? '-' : '+';
            int a = (s_qrm_loc.shift_hz < 0) ? -s_qrm_loc.shift_hz : s_qrm_loc.shift_hz;
            snprintf(cmd, sizeof(cmd), "IS0%c%04d;", sign, a);
            break;
        }
        case QRM_SL_CONTOUR:
            snprintf(cmd, sizeof(cmd), "CO01%04u;", (unsigned)s_qrm_loc.contour_hz);
            break;
        case QRM_SL_NOTCH:
            snprintf(cmd, sizeof(cmd), "BP01%03u;", (unsigned)(s_qrm_loc.notch_hz / 10U));
            break;
        default:
            return;
    }
    if (cmd[0]) {
        if (s_tx_cb) s_tx_cb(cmd);
        else cat_engine_send_cmd(cmd);
    }
}

static void qrm_slider_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    int id = (int)(intptr_t)lv_event_get_user_data(e);
    if (id < 0 || id >= QRM_SL_COUNT) return;

    lv_obj_t *sl = lv_event_get_target(e);
    int32_t val = lv_slider_get_value(sl);
    uint32_t now = lv_tick_get();

    if (code == LV_EVENT_PRESSED) {
        s_qrm_drag_mask |= (uint8_t)(1U << id);
        return;
    }

    if (code == LV_EVENT_VALUE_CHANGED || code == LV_EVENT_RELEASED) {
        switch (id) {
            case QRM_SL_WIDTH:   s_qrm_loc.width_idx  = (uint8_t)val; break;
            case QRM_SL_SHIFT:   s_qrm_loc.shift_hz   = (int16_t)(val * 20); break;
            case QRM_SL_CONTOUR: s_qrm_loc.contour_hz = (uint16_t)(val * 10); break;
            case QRM_SL_NOTCH:   s_qrm_loc.notch_hz   = (uint16_t)(val * 10); break;
            default: break;
        }

        qrm_refresh_controls();
        qrm_redraw_scope();

        if (code == LV_EVENT_RELEASED) {
            s_qrm_drag_mask &= (uint8_t)~(1U << id);
            s_qrm_last_tx_ms[id] = now;
            qrm_send_slider_cat(id);
        } else if ((now - s_qrm_last_tx_ms[id]) >= QRM_THROTTLE_MS) {
            s_qrm_last_tx_ms[id] = now;
            qrm_send_slider_cat(id);
        }
    }
}

static void qrm_toggle_event_cb(lv_event_t *e)
{
    int which = (int)(intptr_t)lv_event_get_user_data(e);
    const char *cmd = NULL;
    if (which == 0) {
        s_qrm_loc.contour_on = !s_qrm_loc.contour_on;
        cmd = s_qrm_loc.contour_on ? "CO000001;" : "CO000000;";
    } else if (which == 1) {
        s_qrm_loc.notch_on = !s_qrm_loc.notch_on;
        cmd = s_qrm_loc.notch_on ? "BP00001;" : "BP00000;";
    } else if (which == 3) {
        s_qrm_loc.nb_on = !s_qrm_loc.nb_on;
        cmd = s_qrm_loc.nb_on ? "NB01;" : "NB00;";
    } else if (which == 4) {
        s_qrm_loc.dnf_on = !s_qrm_loc.dnf_on;
        cmd = s_qrm_loc.dnf_on ? "BC01;" : "BC00;";
    }
    if (cmd) {
        if (s_tx_cb) s_tx_cb(cmd);
        else cat_engine_send_cmd(cmd);
    }
    qrm_refresh_controls();
    qrm_redraw_scope();
}

static void qrm_contour_lvl_cb(lv_event_t *e)
{
    int8_t lvl = (int8_t)(intptr_t)lv_event_get_user_data(e);
    s_qrm_loc.contour_lvl = lvl;
    s_qrm_loc.contour_on  = true;
    char cmd[24];
    char sign = (lvl < 0) ? '-' : '+';
    unsigned mag = (unsigned)((lvl < 0) ? -lvl : lvl);
    snprintf(cmd, sizeof(cmd), "EX112%c%02u;CO000001;", sign, mag);
    if (s_tx_cb) s_tx_cb(cmd);
    else cat_engine_send_cmd(cmd);
    qrm_refresh_controls();
    qrm_redraw_scope();
}

static void qrm_preset_event_cb(lv_event_t *e)
{
    int preset = (int)(intptr_t)lv_event_get_user_data(e);
    const panel_cfg_t *cfg = btn_store_get_cfg();

    if (preset == 0) { /* FLAT / RESET (3200 Hz Wide SSB) */
        s_qrm_loc.shift_hz   = 0;
        s_qrm_loc.width_idx  = 21;
        s_qrm_loc.contour_on = false;
        s_qrm_loc.notch_on   = false;
        const char *cmd = "IS0+0000;NA00;SH021;CO000000;BP00000;";
        if (s_tx_cb) s_tx_cb(cmd);
        else cat_engine_send_cmd(cmd);
        qrm_refresh_controls();
        qrm_redraw_scope();
        cat_engine_request_qrm_sync();
    } else if (preset == 1 || preset == 2) {
        const char *cmd = cfg->qrm_presets[preset - 1].cmd;
        if (cmd && cmd[0] != '\0') {
            if (s_tx_cb) s_tx_cb(cmd);
            else cat_engine_send_cmd(cmd);
            cat_engine_request_qrm_sync();
        }
    }
}

static bool scissor_mode_allowed(const char *mode_str)
{
    return (mode_str != NULL &&
            (strcmp(mode_str, "LSB") == 0 || strcmp(mode_str, "USB") == 0));
}

static void scissor_style_one(lv_obj_t *btn, lv_obj_t *lbl, bool show)
{
    if (!btn || !lbl) return;
    if (!show) {
        lv_obj_add_flag(btn, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    lv_obj_remove_flag(btn, LV_OBJ_FLAG_HIDDEN);

    const char *txt = LV_SYMBOL_CUT;
    uint32_t fg  = 0x90A4AE; /* FLAT: Gray */
    uint32_t bg  = 0x171D28;
    uint32_t brd = 0x455A64;
    int32_t  bw  = 1;

    if (s_scissor_slot == 1U) {
        txt = LV_SYMBOL_CUT " 1";
        fg  = 0xFFFFFF; /* DSP1: White */
        bg  = 0x253042;
        brd = 0xFFFFFF;
    } else if (s_scissor_slot == 2U) {
        txt = LV_SYMBOL_CUT " 2";
        fg  = 0x4FC3F7; /* DSP2: Light Blue */
        bg  = 0x102A45;
        brd = 0x4FC3F7;
    }

    if (s_scissor_flash_until_ms != 0U) {
        brd = 0x00E676; /* 300 ms green save-confirmed flash */
        bg  = 0x0B291B;
        bw  = 2;
    } else if (s_scissor_save_slot > 0U) {
        brd = 0xFFD54F; /* Pending readback before commit */
        bw  = 2;
    }

    lv_label_set_text(lbl, txt);
    lv_obj_set_style_text_color(lbl, lv_color_hex(fg), 0);
    lv_obj_set_style_bg_color(btn, lv_color_hex(bg), 0);
    lv_obj_set_style_border_color(btn, lv_color_hex(brd), 0);
    lv_obj_set_style_border_width(btn, bw, 0);
}

static void scissor_refresh_ui(void)
{
    const cat_rig_state_t *st = cat_engine_get_state();
    bool show = scissor_mode_allowed(st ? st->mode_str : NULL);
    if (!show) {
        s_scissor_save_slot = 0;
        s_scissor_save_mask = 0;
    }
    scissor_style_one(s_qrm_btn_scissor,   s_qrm_lbl_scissor,   show);
    scissor_style_one(s_scope_btn_scissor, s_scope_lbl_scissor, show);
}

static void scissor_commit_save(const cat_rig_state_t *st, uint32_t now_ms)
{
    if (s_scissor_save_slot < 1U || s_scissor_save_slot > 2U) return;
    dsp_scissor_slot_t *dst = &s_scissor_slots[s_scissor_save_slot - 1U];

    if (st && st->online) {
        dst->width_idx      = st->dsp_width_idx;
        dst->shift_hz       = st->dsp_shift_hz;
        dst->contour_on     = st->dsp_contour_on;
        dst->contour_hz     = st->dsp_contour_hz;
        dst->contour_lvl    = st->dsp_contour_lvl;
        dst->notch_on       = st->dsp_notch_on;
        dst->notch_hz       = st->dsp_notch_hz;
        dst->clar_rx_on     = st->clar_rx_on;
        dst->clar_offset_hz = st->clar_offset_hz;
    } else {
        dst->width_idx      = s_qrm_loc.width_idx;
        dst->shift_hz       = s_qrm_loc.shift_hz;
        dst->contour_on     = s_qrm_loc.contour_on;
        dst->contour_hz     = s_qrm_loc.contour_hz;
        dst->contour_lvl    = s_qrm_loc.contour_lvl;
        dst->notch_on       = s_qrm_loc.notch_on;
        dst->notch_hz       = s_qrm_loc.notch_hz;
        dst->clar_rx_on     = st ? st->clar_rx_on : false;
        dst->clar_offset_hz = st ? st->clar_offset_hz : 0;
    }
    dst->populated = true;
    s_scissor_save_slot = 0;
    s_scissor_save_mask = 0;
    s_scissor_flash_until_ms = now_ms + SCISSOR_FLASH_MS;
    if (s_scissor_flash_until_ms == 0U) s_scissor_flash_until_ms = 1U;
    scissor_refresh_ui();
}

static void scissor_apply_slot(uint8_t slot)
{
    char cmd[96];

    if (slot == 0U) {
        /* Explicit FLAT slot: revert to flat passband + zero CLAR */
        s_qrm_loc.shift_hz   = 0;
        s_qrm_loc.width_idx  = 21;
        s_qrm_loc.contour_on = false;
        s_qrm_loc.notch_on   = false;
        snprintf(cmd, sizeof(cmd), "IS0+0000;NA00;SH021;CO000000;BP00000;RC;RT0;IF;");
    } else if (slot > 2U || !s_scissor_slots[slot - 1U].populated) {
        /* Unpopulated DSP1/DSP2 slot: leave live filter untouched so user can long-press save */
        return;
    } else {
        const dsp_scissor_slot_t *p = &s_scissor_slots[slot - 1U];
        uint8_t  widx = (p->width_idx <= 21U) ? p->width_idx : 21U;
        int16_t  sh   = p->shift_hz;
        if (sh < -1200) sh = -1200;
        if (sh >  1200) sh =  1200;
        char     sh_sign = (sh < 0) ? '-' : '+';
        unsigned sh_abs  = (unsigned)((sh < 0) ? -sh : sh);

        uint16_t chz = p->contour_hz;
        if (chz < 10U)   chz = 10U;
        if (chz > 3200U) chz = 3200U;

        int8_t clvl = p->contour_lvl;
        if (clvl < -40) clvl = -40;
        if (clvl >  20) clvl =  20;
        char     cl_sign = (clvl < 0) ? '-' : '+';
        unsigned cl_abs  = (unsigned)((clvl < 0) ? -clvl : clvl);

        uint16_t nhz = p->notch_hz;
        if (nhz < 10U)   nhz = 10U;
        if (nhz > 3200U) nhz = 3200U;

        int16_t coff = p->clar_offset_hz;
        if (coff < -9999) coff = -9999;
        if (coff >  9999) coff =  9999;

        char clar_seg[24];
        if (coff > 0) {
            snprintf(clar_seg, sizeof(clar_seg), "RC;RU%04u;RT%u;IF;",
                     (unsigned)coff, p->clar_rx_on ? 1U : 0U);
        } else if (coff < 0) {
            snprintf(clar_seg, sizeof(clar_seg), "RC;RD%04u;RT%u;IF;",
                     (unsigned)(-coff), p->clar_rx_on ? 1U : 0U);
        } else {
            snprintf(clar_seg, sizeof(clar_seg), "RC;RT%u;IF;",
                     p->clar_rx_on ? 1U : 0U);
        }

        snprintf(cmd, sizeof(cmd),
                 "IS0%c%04u;NA00;SH0%02u;EX112%c%02u;CO00%04u;CO01%04u;BP00%03u;BP01%03u;%s",
                 sh_sign, sh_abs, (unsigned)widx,
                 cl_sign, cl_abs,
                 p->contour_on ? 1U : 0U, (unsigned)chz,
                 p->notch_on ? 1U : 0U, (unsigned)(nhz / 10U),
                 clar_seg);

        s_qrm_loc.shift_hz    = sh;
        s_qrm_loc.width_idx   = widx;
        s_qrm_loc.contour_on  = p->contour_on;
        s_qrm_loc.contour_hz  = chz;
        s_qrm_loc.contour_lvl = clvl;
        s_qrm_loc.notch_on    = p->notch_on;
        s_qrm_loc.notch_hz    = nhz;
    }

    if (s_tx_cb) s_tx_cb(cmd);
    else cat_engine_send_cmd(cmd);

    if (s_in_qrm_view) {
        qrm_refresh_controls();
        qrm_redraw_scope();
        cat_engine_request_qrm_sync();
    }
}

static void scissor_btn_short_click_cb(lv_event_t *e)
{
    (void)e;
    if (s_rig_locked_offline) return;
    const cat_rig_state_t *st = cat_engine_get_state();
    if (!scissor_mode_allowed(st ? st->mode_str : NULL)) return;

    s_scissor_save_slot = 0;
    s_scissor_save_mask = 0;
    s_scissor_flash_until_ms = 0;
    s_scissor_slot = (uint8_t)((s_scissor_slot + 1U) % 3U);
    scissor_refresh_ui();
    scissor_apply_slot(s_scissor_slot);
}

static void scissor_btn_long_press_cb(lv_event_t *e)
{
    (void)e;
    if (s_rig_locked_offline) return;
    if (s_scissor_slot == 0U) return; /* Hold on FLAT does nothing */
    const cat_rig_state_t *st = cat_engine_get_state();
    if (!scissor_mode_allowed(st ? st->mode_str : NULL)) return;

    s_scissor_save_slot = s_scissor_slot;
    s_scissor_save_mask = 0;
    s_scissor_flash_until_ms = 0;
    s_scissor_save_deadline_ms = lv_tick_get() + SCISSOR_SAVE_TMO_MS;
    cat_engine_request_qrm_sync();
    scissor_refresh_ui();
}

static lv_obj_t *scissor_create_pill(lv_obj_t *parent, int32_t y_ofs, lv_obj_t **out_lbl)
{
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_size(b, 56, 22);
    lv_obj_align(b, LV_ALIGN_TOP_MID, 0, y_ofs);
    lv_obj_set_style_bg_color(b, lv_color_hex(0x171D28), 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(b, 1, 0);
    lv_obj_set_style_border_color(b, lv_color_hex(0x455A64), 0);
    lv_obj_set_style_radius(b, 6, 0);
    lv_obj_set_style_pad_all(b, 0, 0);
    lv_obj_set_ext_click_area(b, 8);
    lv_obj_add_event_cb(b, scissor_btn_short_click_cb, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(b, scissor_btn_long_press_cb,  LV_EVENT_LONG_PRESSED,  NULL);
    lv_obj_add_flag(b, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, LV_SYMBOL_CUT);
    lv_obj_set_style_text_color(l, lv_color_hex(0x90A4AE), 0);
    lv_obj_set_style_text_font(l, UI_FONT_14, 0);
    lv_obj_center(l);
    if (out_lbl) *out_lbl = l;
    return b;
}

static void set_qrm_overlay(bool open)
{
    if (!s_qrm_cont || !s_tab_cont || !s_grid_cont) return;
    if (s_in_qrm_view == open) return;
    s_in_qrm_view = open;

    if (open) {
        if (s_in_ameter_view) set_ameter_overlay(false);
        if (s_in_scope_view) set_scope_overlay(false);
        if (s_in_amp_mon_view) set_amp_mon_overlay(false);
        if (s_in_mode_view) {
            s_in_mode_view = false;
            if (s_mode_cont) lv_obj_add_flag(s_mode_cont, LV_OBJ_FLAG_HIDDEN);
        }
        if (s_in_freq_view) {
            s_in_freq_view = false;
            if (s_freq_cont) lv_obj_add_flag(s_freq_cont, LV_OBJ_FLAG_HIDDEN);
        }

        lv_obj_add_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_qrm_cont, LV_OBJ_FLAG_HIDDEN);

        s_qrm_drag_mask = 0;
        const cat_rig_state_t *st = cat_engine_get_state();
        if (st) {
            snprintf(s_qrm_loc.mode_str, sizeof(s_qrm_loc.mode_str), "%s", st->mode_str);
            s_qrm_loc.width_idx  = st->dsp_width_idx;
            s_qrm_loc.shift_hz   = st->dsp_shift_hz;
            s_qrm_loc.contour_on    = st->dsp_contour_on;
            s_qrm_loc.contour_hz    = st->dsp_contour_hz;
            s_qrm_loc.contour_lvl   = st->dsp_contour_lvl;
            s_qrm_loc.contour_width = (st->dsp_contour_width >= 1U && st->dsp_contour_width <= 11U)
                                          ? st->dsp_contour_width : 10U;
            s_qrm_loc.notch_on   = st->dsp_notch_on;
            s_qrm_loc.notch_hz   = st->dsp_notch_hz;
            s_qrm_loc.nb_on      = st->dsp_nb_on;
            s_qrm_loc.dnf_on     = st->dsp_dnf_on;
        }
        qrm_refresh_preset_labels();
        qrm_refresh_controls();
        qrm_redraw_scope();
        scissor_refresh_ui();
        cat_engine_set_qrm_console_mode(true);
    } else {
        cat_engine_set_qrm_console_mode(false);
        lv_obj_add_flag(s_qrm_cont, LV_OBJ_FLAG_HIDDEN);
        if (!s_in_tx_view && !s_in_ameter_view && !s_in_mode_view && !s_in_freq_view && !s_in_amp_mon_view) {
            lv_obj_remove_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (s_btn_qrm && s_lbl_qrm_btn) {
        lv_obj_set_style_bg_color(s_btn_qrm,
            lv_color_hex(open ? 0x1E88E5 : 0x1D2535), 0);
        lv_obj_set_style_border_color(s_btn_qrm,
            lv_color_hex(open ? 0x90CAF9 : 0x37474F), 0);
        lv_obj_set_style_text_color(s_lbl_qrm_btn,
            lv_color_hex(open ? 0xFFFFFF : 0x90CAF9), 0);
    }
}

static void qrm_toggle_overlay_cb(lv_event_t *e)
{
    (void)e;
    if (s_rig_locked_offline) return;
    set_qrm_overlay(!s_in_qrm_view);
}

static void qrm_back_cb(lv_event_t *e)
{
    (void)e;
    set_qrm_overlay(false);
}

static lv_obj_t *qrm_create_slider_card(lv_obj_t *parent, int x, int y,
                                        const char *title, int sl_id,
                                        int32_t min_v, int32_t max_v,
                                        uint32_t accent_hex, bool symmetrical,
                                        int toggle_id, lv_obj_t **out_toggle_btn)
{
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_set_size(card, 488, 70);
    lv_obj_set_pos(card, x, y);
    lv_obj_set_style_bg_color(card, lv_color_hex(0x131924), 0);
    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_border_color(card, lv_color_hex(0x232E40), 0);
    lv_obj_set_style_radius(card, 10, 0);
    lv_obj_set_style_pad_all(card, 0, 0);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);

    if (toggle_id >= 0) {
        lv_obj_t *tb = lv_button_create(card);
        lv_obj_set_size(tb, 118, 28);
        lv_obj_set_pos(tb, 10, 6);
        lv_obj_set_style_radius(tb, 6, 0);
        lv_obj_set_style_bg_color(tb, lv_color_hex(0x171D28), 0);
        lv_obj_set_style_border_width(tb, 1, 0);
        lv_obj_set_style_border_color(tb, lv_color_hex(0x2F3A4D), 0);
        lv_obj_add_event_cb(tb, qrm_toggle_event_cb, LV_EVENT_CLICKED, (void *)(intptr_t)toggle_id);

        lv_obj_t *tl = lv_label_create(tb);
        lv_label_set_text(tl, title);
        lv_obj_set_style_text_color(tl, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_text_font(tl, UI_FONT_14, 0);
        lv_obj_center(tl);
        if (out_toggle_btn) *out_toggle_btn = tb;
    } else {
        lv_obj_t *tl = lv_label_create(card);
        lv_label_set_text(tl, title);
        lv_obj_set_style_text_color(tl, lv_color_hex(0x90CAF9), 0);
        lv_obj_set_style_text_font(tl, UI_FONT_14, 0);
        lv_obj_set_pos(tl, 14, 9);
    }

    lv_obj_t *vl = lv_label_create(card);
    lv_label_set_text(vl, "--");
    lv_obj_set_style_text_color(vl, lv_color_hex(accent_hex), 0);
    lv_obj_set_style_text_font(vl, UI_FONT_14, 0);
    lv_obj_align(vl, LV_ALIGN_TOP_RIGHT, -14, 9);
    s_qrm_val_lbls[sl_id] = vl;

    lv_obj_t *sl = lv_slider_create(card);
    lv_obj_set_size(sl, 444, 14);
    lv_obj_set_pos(sl, 22, 44);
    lv_slider_set_range(sl, min_v, max_v);
    if (symmetrical) {
        lv_slider_set_mode(sl, LV_SLIDER_MODE_SYMMETRICAL);
    }
    lv_obj_set_style_bg_color(sl, lv_color_hex(0x232E40), LV_PART_MAIN);
    lv_obj_set_style_bg_color(sl, lv_color_hex(accent_hex), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(sl, lv_color_hex(0xFFFFFF), LV_PART_KNOB);
    lv_obj_set_style_border_width(sl, 2, LV_PART_KNOB);
    lv_obj_set_style_border_color(sl, lv_color_hex(accent_hex), LV_PART_KNOB);
    lv_obj_set_style_pad_all(sl, 6, LV_PART_KNOB);
    lv_obj_set_ext_click_area(sl, 14);
    lv_obj_add_event_cb(sl, qrm_slider_event_cb, LV_EVENT_PRESSED, (void *)(intptr_t)sl_id);
    lv_obj_add_event_cb(sl, qrm_slider_event_cb, LV_EVENT_VALUE_CHANGED, (void *)(intptr_t)sl_id);
    lv_obj_add_event_cb(sl, qrm_slider_event_cb, LV_EVENT_RELEASED, (void *)(intptr_t)sl_id);
    s_qrm_sliders[sl_id] = sl;

    return card;
}

static lv_obj_t *qrm_make_bezel_btn(lv_obj_t *parent, const char *txt, uint32_t bg, uint32_t brd,
                                    lv_event_cb_t cb, void *ud, lv_obj_t **out_lbl)
{
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_size(b, 150, 50);
    lv_obj_set_style_radius(b, 10, 0);
    lv_obj_set_style_bg_color(b, lv_color_hex(bg), 0);
    lv_obj_set_style_border_width(b, 1, 0);
    lv_obj_set_style_border_color(b, lv_color_hex(brd), 0);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, ud);

    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(l, UI_FONT_18, 0);
    lv_obj_center(l);
    if (out_lbl) *out_lbl = l;
    return b;
}

static void build_qrm_console_overlay(lv_obj_t *scr)
{
    s_qrm_cont = lv_obj_create(scr);
    lv_obj_set_size(s_qrm_cont, 1004, 474);
    lv_obj_align(s_qrm_cont, LV_ALIGN_TOP_MID, 0, 76);
    lv_obj_set_style_bg_color(s_qrm_cont, lv_color_hex(0x0D1117), 0);
    lv_obj_set_style_border_width(s_qrm_cont, 0, 0);
    lv_obj_set_style_pad_all(s_qrm_cont, 0, 0);
    lv_obj_remove_flag(s_qrm_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_qrm_cont, LV_OBJ_FLAG_HIDDEN);

    /* 1. Top Hero: Enlarged Live Passband Scope (988 x 242) */
    s_qrm_scope = lv_obj_create(s_qrm_cont);
    lv_obj_set_size(s_qrm_scope, 988, 242);
    lv_obj_set_pos(s_qrm_scope, 8, 2);
    lv_obj_set_style_bg_color(s_qrm_scope, lv_color_hex(0x090D14), 0);
    lv_obj_set_style_border_width(s_qrm_scope, 2, 0);
    lv_obj_set_style_border_color(s_qrm_scope, lv_color_hex(0x232E40), 0);
    lv_obj_set_style_radius(s_qrm_scope, 12, 0);
    lv_obj_set_style_pad_all(s_qrm_scope, 0, 0);
    lv_obj_remove_flag(s_qrm_scope, LV_OBJ_FLAG_SCROLLABLE);

    /* Frequency Gridlines + Axis Labels */
    for (int i = 0; i < QRM_GRID_MAX; i++) {
        lv_obj_t *gl = lv_line_create(s_qrm_scope);
        lv_obj_set_style_line_width(gl, 1, 0);
        lv_obj_set_style_line_color(gl, lv_color_hex(0x1B2434), 0);
        s_qrm_grid_lines[i] = gl;

        lv_obj_t *lb = lv_label_create(s_qrm_scope);
        lv_obj_set_width(lb, 44);
        lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(lb, lv_color_hex(0x607D8B), 0);
        lv_obj_set_style_text_font(lb, UI_FONT_14, 0);
        s_qrm_grid_lbls[i] = lb;
    }

    /* CW Pitch Reference Line */
    s_qrm_cw_line = lv_line_create(s_qrm_scope);
    lv_obj_set_style_line_width(s_qrm_cw_line, 2, 0);
    lv_obj_set_style_line_color(s_qrm_cw_line, lv_color_hex(0xFFB300), 0);
    lv_obj_set_style_line_opa(s_qrm_cw_line, LV_OPA_50, 0);
    lv_obj_add_flag(s_qrm_cw_line, LV_OBJ_FLAG_HIDDEN);

    /* Translucent Active Passband Fill */
    s_qrm_pb_fill = lv_obj_create(s_qrm_scope);
    lv_obj_set_style_bg_color(s_qrm_pb_fill, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_bg_opa(s_qrm_pb_fill, LV_OPA_20, 0);
    lv_obj_set_style_border_width(s_qrm_pb_fill, 0, 0);
    lv_obj_set_style_radius(s_qrm_pb_fill, 0, 0);
    lv_obj_remove_flag(s_qrm_pb_fill, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);

    /* Ghost Reference Outline (Nominal Flat Passband) */
    s_qrm_ghost_line = lv_line_create(s_qrm_scope);
    lv_obj_set_style_line_width(s_qrm_ghost_line, 2, 0);
    lv_obj_set_style_line_color(s_qrm_ghost_line, lv_color_hex(0x3B4B63), 0);
    lv_obj_set_style_line_dash_width(s_qrm_ghost_line, 6, 0);
    lv_obj_set_style_line_dash_gap(s_qrm_ghost_line, 5, 0);

    /* Active Passband Composite Response Curve */
    s_qrm_curve_line = lv_line_create(s_qrm_scope);
    lv_obj_set_style_line_width(s_qrm_curve_line, 3, 0);
    lv_obj_set_style_line_color(s_qrm_curve_line, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_line_rounded(s_qrm_curve_line, true, 0);

    /* Glowing Amber Contour Dip Overlay */
    s_qrm_contour_line = lv_line_create(s_qrm_scope);
    lv_obj_set_style_line_width(s_qrm_contour_line, 4, 0);
    lv_obj_set_style_line_color(s_qrm_contour_line, lv_color_hex(0xFFB300), 0);
    lv_obj_set_style_line_rounded(s_qrm_contour_line, true, 0);
    lv_obj_add_flag(s_qrm_contour_line, LV_OBJ_FLAG_HIDDEN);

    /* Glowing Crimson Manual Notch V-Cut Overlay */
    s_qrm_notch_line = lv_line_create(s_qrm_scope);
    lv_obj_set_style_line_width(s_qrm_notch_line, 4, 0);
    lv_obj_set_style_line_color(s_qrm_notch_line, lv_color_hex(0xFF3B30), 0);
    lv_obj_set_style_line_rounded(s_qrm_notch_line, true, 0);
    lv_obj_add_flag(s_qrm_notch_line, LV_OBJ_FLAG_HIDDEN);

    /* Scope Top HUD */
    s_qrm_lbl_mode = lv_label_create(s_qrm_scope);
    lv_label_set_text(s_qrm_lbl_mode, "IF DSP  USB");
    lv_obj_set_style_text_color(s_qrm_lbl_mode, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_qrm_lbl_mode, UI_FONT_14, 0);
    lv_obj_set_pos(s_qrm_lbl_mode, 16, 8);

    s_qrm_lbl_hud = lv_label_create(s_qrm_scope);
    lv_label_set_text(s_qrm_lbl_hud, "W: 2400 Hz  |  S: +0 Hz");
    lv_obj_set_style_text_color(s_qrm_lbl_hud, lv_color_hex(0xCFD8DC), 0);
    lv_obj_set_style_text_font(s_qrm_lbl_hud, UI_FONT_14, 0);
    lv_obj_align(s_qrm_lbl_hud, LV_ALIGN_TOP_RIGHT, -16, 8);

    s_qrm_btn_scissor = scissor_create_pill(s_qrm_scope, 5, &s_qrm_lbl_scissor);

    s_qrm_lbl_na = lv_label_create(s_qrm_scope);
    lv_label_set_text(s_qrm_lbl_na, "IF SHIFT / WIDTH / NOTCH N/A IN FM & AM");
    lv_obj_set_style_text_color(s_qrm_lbl_na, lv_color_hex(0xFFB300), 0);
    lv_obj_set_style_text_font(s_qrm_lbl_na, UI_FONT_18, 0);
    lv_obj_center(s_qrm_lbl_na);
    lv_obj_add_flag(s_qrm_lbl_na, LV_OBJ_FLAG_HIDDEN);

    s_qrm_last_cw = true; /* Force initial SSB axis layout */
    qrm_update_grid_axis(false);

    /* 2. Middle: 2x2 Passband (Left) & QRM (Right) Slider Deck (y = 250..398) */
    qrm_create_slider_card(s_qrm_cont,   8, 250, "IF WIDTH (SH)",  QRM_SL_WIDTH,    0,  21, 0x00E676, false, -1, NULL);
    qrm_create_slider_card(s_qrm_cont,   8, 328, "IF SHIFT (IS)",  QRM_SL_SHIFT,  -60,  60, 0x00E5FF, true,  -1, NULL);

    lv_obj_t *ctr_card = qrm_create_slider_card(s_qrm_cont, 508, 250, "CONTOUR", QRM_SL_CONTOUR, 1, 320, 0xFFB300, false, 0, &s_qrm_btn_contour);
    {
        static const struct { const char *sym; int8_t lvl; int x; } k_ctr_btns[2] = {
            { LV_SYMBOL_DOWN, -15, 136 },
            { LV_SYMBOL_UP,    15, 176 },
        };
        lv_obj_t **ptrs[2] = { &s_qrm_btn_ctr_dn, &s_qrm_btn_ctr_up };
        for (int i = 0; i < 2; i++) {
            lv_obj_t *cb = lv_button_create(ctr_card);
            lv_obj_set_size(cb, 34, 28);
            lv_obj_set_pos(cb, k_ctr_btns[i].x, 6);
            lv_obj_set_style_radius(cb, 6, 0);
            lv_obj_set_style_bg_color(cb, lv_color_hex(0x171D28), 0);
            lv_obj_set_style_border_width(cb, 1, 0);
            lv_obj_set_style_border_color(cb, lv_color_hex(0x2F3A4D), 0);
            lv_obj_set_style_pad_all(cb, 0, 0);
            lv_obj_add_event_cb(cb, qrm_contour_lvl_cb, LV_EVENT_CLICKED,
                                (void *)(intptr_t)k_ctr_btns[i].lvl);
            lv_obj_t *cl = lv_label_create(cb);
            lv_label_set_text(cl, k_ctr_btns[i].sym);
            lv_obj_set_style_text_color(cl, lv_color_hex(0xFFFFFF), 0);
            lv_obj_set_style_text_font(cl, UI_FONT_14, 0);
            lv_obj_center(cl);
            *ptrs[i] = cb;
        }
    }
    qrm_create_slider_card(s_qrm_cont, 508, 328, "MAN NOTCH",      QRM_SL_NOTCH,    1, 320, 0xFF3B30, false,  1, &s_qrm_btn_notch);

    /* 3. Bottom Bench Bezel (6 Illuminated Buttons: FLAT, Preset 1, Preset 2, NB, DNF, BACK) */
    lv_obj_t *bar = lv_obj_create(s_qrm_cont);
    lv_obj_set_size(bar, 988, 64);
    lv_obj_set_pos(bar, 8, 406);
    lv_obj_set_style_bg_color(bar, lv_color_hex(0x121721), 0);
    lv_obj_set_style_border_width(bar, 1, 0);
    lv_obj_set_style_border_color(bar, lv_color_hex(0x232E40), 0);
    lv_obj_set_style_radius(bar, 12, 0);
    lv_obj_set_style_pad_hor(bar, 10, 0);
    lv_obj_set_style_pad_column(bar, 12, 0);
    lv_obj_set_flex_flow(bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(bar, LV_OBJ_FLAG_SCROLLABLE);

    qrm_make_bezel_btn(bar, "FLAT",   0x143322, 0x00E676, qrm_preset_event_cb, (void *)(intptr_t)0, NULL);
    qrm_make_bezel_btn(bar, "DX NAR", 0x102A45, 0x42A5F5, qrm_preset_event_cb, (void *)(intptr_t)1, &s_qrm_lbl_p1);
    qrm_make_bezel_btn(bar, "TIGHT",  0x2A1A45, 0xAB47BC, qrm_preset_event_cb, (void *)(intptr_t)2, &s_qrm_lbl_p2);
    s_qrm_btn_nb  = qrm_make_bezel_btn(bar, "NB",     0x171D28, 0x2F3A4D, qrm_toggle_event_cb, (void *)(intptr_t)3, NULL);
    s_qrm_btn_dnf = qrm_make_bezel_btn(bar, "DNF",    0x171D28, 0x2F3A4D, qrm_toggle_event_cb, (void *)(intptr_t)4, NULL);
    qrm_make_bezel_btn(bar, "BACK",   0x263238, 0x546E7A, qrm_back_cb, NULL, NULL);
    qrm_refresh_preset_labels();
}

static uint16_t scope_rgb565(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t)(((uint16_t)(r & 0xF8U) << 8) |
                      ((uint16_t)(g & 0xFCU) << 3) |
                      ((uint16_t)(b >> 3)));
}

static int scope_find_band_for_hz(uint32_t hz)
{
    const panel_scope_cfg_t *sc = &btn_store_get_cfg()->scope;
    uint32_t khz = hz / 1000U;
    for (int i = 0; i < MAX_SCOPE_BANDS; i++) {
        if (sc->bands[i].max_khz > sc->bands[i].min_khz &&
            khz >= sc->bands[i].min_khz && khz <= sc->bands[i].max_khz) {
            return i;
        }
    }
    return -1;
}

static void scope_notify_cfg(void);

static void scope_update_window_and_rate(bool force_notify)
{
    const panel_scope_cfg_t *sc = &btn_store_get_cfg()->scope;
    const cat_rig_state_t *st = cat_engine_get_state();
    uint32_t vfo_hz = (st && st->vfo_a_hz > 0U) ? st->vfo_a_hz : 14200000U;

    int bidx = scope_find_band_for_hz(vfo_hz);
    uint32_t new_min = 0, new_max = 0, new_rate = 250000U;

    if (bidx >= 0) {
        new_min = sc->bands[bidx].min_khz * 1000U;
        new_max = sc->bands[bidx].max_khz * 1000U;
        uint32_t bw_hz = (new_max > new_min) ? (new_max - new_min) : 250000U;
        new_rate = (bw_hz <= 155000U) ? 300000U : 1024000U;
    } else {
        /* Center Mode fallback (+/- 125 kHz) */
        new_rate = 250000U;
        new_min = (vfo_hz > 125000U) ? (vfo_hz - 125000U) : 0U;
        new_max = vfo_hz + 125000U;
    }

    bool win_changed = (new_min != s_scope_disp_min_hz) || (new_max != s_scope_disp_max_hz);
    bool rate_changed = (new_rate != s_scope_active_rate);
    s_scope_disp_min_hz = new_min;
    s_scope_disp_max_hz = new_max;
    s_scope_active_band = bidx;
    s_scope_active_rate = new_rate;

    if (win_changed && s_scope_wf_buf) {
        memset(s_scope_wf_buf, 0, (size_t)SCOPE_WF_W * SCOPE_WF_H * sizeof(uint16_t));
        s_scope_wf_acc_has_data = false;
    }

    if (win_changed || force_notify) {
        uint32_t span_hz = (new_max > new_min) ? (new_max - new_min) : 1U;
        uint32_t lbl_step_hz = 20000U;
        while ((span_hz / lbl_step_hz) > 28U) {
            lbl_step_hz *= 2U;
        }
        uint32_t f_hz = ((new_min + lbl_step_hz - 1U) / lbl_step_hz) * lbl_step_hz;
        int used = 0;
        int prev_right = -100;

        for (; f_hz <= new_max && used < SCOPE_AXIS_MAX_LBLS; f_hz += lbl_step_hz) {
            int gx = (int)(((uint64_t)(f_hz - new_min) * (uint64_t)(SCOPE_SPEC_W - 1)) / (uint64_t)span_hz);
            int lx = 12 + gx - 20;
            if (lx < 4) lx = 4;
            if (lx > 988 - 44) lx = 988 - 44;
            if (lx < prev_right + 2) continue;

            lv_obj_t *lb = s_scope_axis_lbls[used++];
            if (!lb) continue;
            uint32_t khz = (f_hz / 1000U) % 1000U;
            lv_label_set_text_fmt(lb, ".%03u", (unsigned)khz);
            lv_obj_set_pos(lb, lx, 106);
            lv_obj_remove_flag(lb, LV_OBJ_FLAG_HIDDEN);
            prev_right = lx + 40;
        }
        for (int i = used; i < SCOPE_AXIS_MAX_LBLS; i++) {
            if (s_scope_axis_lbls[i]) {
                lv_obj_add_flag(s_scope_axis_lbls[i], LV_OBJ_FLAG_HIDDEN);
            }
        }
    }

    if (s_scope_lbl_hdr) {
        if (bidx >= 0) {
            lv_label_set_text_fmt(s_scope_lbl_hdr, "SCOPE  FIXED  %s (%u.%03u - %u.%03u MHz)",
                                  sc->bands[bidx].name,
                                  (unsigned)(new_min / 1000000U), (unsigned)((new_min / 1000U) % 1000U),
                                  (unsigned)(new_max / 1000000U), (unsigned)((new_max / 1000U) % 1000U));
        } else {
            lv_label_set_text(s_scope_lbl_hdr, "SCOPE  CENTER  (+/- 125 kHz)");
        }
    }

    bool is_cli = (btn_store_get_cfg()->remote.role == REMOTE_ROLE_CLIENT);
    if (force_notify || rate_changed || (is_cli && win_changed)) {
        scope_notify_cfg();
    }
}

static int32_t scope_mode_if_offset_hz(const char *mode_str)
{
    const panel_scope_cfg_t *sc = &btn_store_get_cfg()->scope;
    if (!mode_str) return 0;
    if (strcmp(mode_str, "LSB") == 0 || strcmp(mode_str, "CW-L") == 0 ||
        strcmp(mode_str, "RTTY-L") == 0 || strcmp(mode_str, "DATA-L") == 0) {
        return (int32_t)sc->lsb_off_hz;
    }
    if (strcmp(mode_str, "USB") == 0 || strcmp(mode_str, "CW-U") == 0 ||
        strcmp(mode_str, "RTTY-U") == 0 || strcmp(mode_str, "DATA-U") == 0) {
        return (int32_t)sc->usb_off_hz;
    }
    return 0;
}

static void scope_refresh_hires_btn(void)
{
    if (!s_scope_btn_hires || !s_scope_lbl_hires) return;
    const panel_cfg_t *cfg = btn_store_get_cfg();
    if (cfg->remote.role == REMOTE_ROLE_CLIENT) {
        lv_obj_remove_flag(s_scope_btn_hires, LV_OBJ_FLAG_HIDDEN);
        uint32_t col = s_scope_hi_res ? 0x00E676 : 0x78909C;
        uint32_t bg  = s_scope_hi_res ? 0x0B291B : 0x171D28;
        lv_obj_set_style_bg_color(s_scope_btn_hires, lv_color_hex(bg), 0);
        lv_obj_set_style_bg_opa(s_scope_btn_hires, LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(s_scope_btn_hires, lv_color_hex(col), 0);
        lv_obj_set_style_text_color(s_scope_lbl_hires, lv_color_hex(col), 0);
    } else {
        lv_obj_add_flag(s_scope_btn_hires, LV_OBJ_FLAG_HIDDEN);
    }
}

static void scope_notify_cfg(void)
{
    const panel_cfg_t *cfg = btn_store_get_cfg();
    const panel_scope_cfg_t *sc = &cfg->scope;
    if (cfg->remote.role == REMOTE_ROLE_CLIENT) {
        const cat_rig_state_t *st = cat_engine_get_state();
        remote_scope_cfg_t rsc;
        memset(&rsc, 0, sizeof(rsc));
        rsc.active            = s_in_scope_view;
        rsc.hi_res            = s_scope_hi_res;
        rsc.invert_spectrum   = sc->invert_spectrum;
        rsc.if_hz             = sc->if_hz;
        rsc.sample_rate_hz    = s_scope_active_rate;
        rsc.disp_min_hz       = s_scope_disp_min_hz;
        rsc.disp_max_hz       = s_scope_disp_max_hz;
        rsc.mode_if_offset_hz = scope_mode_if_offset_hz(st ? st->mode_str : NULL);
        rsc.gain_db10         = sc->gain_db10;
        rsc.ppm               = sc->ppm;
        rsc.floor_db          = sc->floor_db;
        rsc.span_db           = sc->span_db ? sc->span_db : 60U;
        (void)remote_link_send_scope_cfg(&rsc);
    } else if (s_scope_cfg_cb) {
        s_scope_cfg_cb(s_in_scope_view, sc->if_hz, s_scope_active_rate, sc->gain_db10, sc->ppm);
    }
}

static void scope_hires_btn_cb(lv_event_t *e)
{
    (void)e;
    if (btn_store_get_cfg()->remote.role != REMOTE_ROLE_CLIENT) return;
    s_scope_hi_res = !s_scope_hi_res;
    s_scope_hi_res_inited = true;
    scope_refresh_hires_btn();
    scope_notify_cfg();
}

static void scope_refresh_bezel(void)
{
    const panel_scope_cfg_t *sc = &btn_store_get_cfg()->scope;
    if (s_scope_lbl_gain) {
        if (sc->gain_db10 <= 0) lv_label_set_text(s_scope_lbl_gain, "GAIN: AUTO");
        else lv_label_set_text_fmt(s_scope_lbl_gain, "GAIN: %d dB", (int)(sc->gain_db10 / 10));
    }
    if (s_scope_lbl_floor) {
        lv_label_set_text_fmt(s_scope_lbl_floor, "REF: %d dB", (int)sc->floor_db);
    }
    if (s_scope_lbl_wf) {
        static const char *const k_wf[4] = { "WF: FAST", "WF: MED", "WF: SLOW", "WF: V.SLOW" };
        lv_label_set_text(s_scope_lbl_wf, k_wf[sc->wf_speed % 4U]);
    }
}

static void scope_render_tick(void)
{
    if (!s_scope_spec_buf || !s_scope_wf_buf) return;

    const panel_cfg_t *cfg = btn_store_get_cfg();
    const panel_scope_cfg_t *sc = &cfg->scope;
    const cat_rig_state_t *st = cat_engine_get_state();
    uint32_t vfo_hz = (st && st->vfo_a_hz > 0U) ? st->vfo_a_hz : 14200000U;
    bool is_cli = (cfg->remote.role == REMOTE_ROLE_CLIENT);

    static uint8_t levels[SCOPE_DISP_W];
    static uint8_t valid[SCOPE_DISP_W];
    bool     src_live_hw = false;
    uint32_t src_rate_hz = 0U;

    if (is_cli) {
        scope_update_window_and_rate(false);
        if (!remote_link_get_scope_frame(&s_scope_rem_frame, &s_scope_rem_last_seq)) return;
        memcpy(levels, s_scope_rem_frame.levels, SCOPE_DISP_W);
        memcpy(valid,  s_scope_rem_frame.valid,  SCOPE_DISP_W);
        src_live_hw = s_scope_rem_frame.live_hw;
        src_rate_hz = s_scope_rem_frame.sample_rate_hz;
    } else {
        if (!scope_dsp_get_snapshot(&s_scope_snap, &s_scope_last_seq)) return;
        scope_update_window_and_rate(false);
        int32_t mode_off = scope_mode_if_offset_hz(st ? st->mode_str : NULL);
        scope_dsp_map_to_display(&s_scope_snap, vfo_hz, mode_off,
                                 s_scope_disp_min_hz, s_scope_disp_max_hz,
                                 sc->invert_spectrum,
                                 (float)sc->floor_db, (float)sc->span_db,
                                 levels, valid);
        src_live_hw = s_scope_snap.live_hw;
        src_rate_hz = s_scope_snap.sample_rate_hz;
    }

    /* 1. Draw Spectrum RGB565 Frame */
    const uint16_t col_bg      = scope_rgb565(7, 11, 18);
    const uint16_t col_bg_dim  = scope_rgb565(14, 16, 22);
    const uint16_t col_grid    = scope_rgb565(26, 36, 52);
    const uint16_t col_fill    = scope_rgb565(12, 72, 96);
    const uint16_t col_trace   = scope_rgb565(0, 230, 255);
    const uint16_t col_vfo     = scope_rgb565(255, 68, 68);

    for (int y = 0; y < SCOPE_SPEC_H; y++) {
        uint16_t *row = s_scope_spec_buf + (size_t)y * SCOPE_SPEC_W;
        bool hgrid = (y == 20 || y == 40 || y == 60);
        for (int x = 0; x < SCOPE_SPEC_W; x++) {
            row[x] = hgrid ? col_grid : (valid[x] ? col_bg : col_bg_dim);
        }
    }

    /* Vertical frequency bars every 10 kHz (20 kHz labeled bars brighter) */
    if (s_scope_disp_max_hz > s_scope_disp_min_hz) {
        const uint16_t col_grid_10k = scope_rgb565(22, 32, 48);
        const uint16_t col_grid_20k = scope_rgb565(46, 68, 98);
        uint32_t span_hz = s_scope_disp_max_hz - s_scope_disp_min_hz;
        uint32_t f_hz = ((s_scope_disp_min_hz + 9999U) / 10000U) * 10000U;
        for (; f_hz <= s_scope_disp_max_hz; f_hz += 10000U) {
            int gx = (int)(((uint64_t)(f_hz - s_scope_disp_min_hz) * (uint64_t)(SCOPE_SPEC_W - 1)) / (uint64_t)span_hz);
            if (gx < 0 || gx >= SCOPE_SPEC_W) continue;
            uint16_t gcol = ((f_hz % 20000U) == 0U) ? col_grid_20k : col_grid_10k;
            for (int y = 0; y < SCOPE_SPEC_H; y++) {
                s_scope_spec_buf[(size_t)y * SCOPE_SPEC_W + (size_t)gx] = gcol;
            }
        }
    }

    /* Filled spectrum + bright top trace */
    for (int x = 0; x < SCOPE_SPEC_W; x++) {
        if (!valid[x]) continue;
        int h = ((int)levels[x] * (SCOPE_SPEC_H - 4)) / 255;
        int y_top = (SCOPE_SPEC_H - 2) - h;
        if (y_top < 1) y_top = 1;
        for (int y = y_top + 2; y < SCOPE_SPEC_H; y++) {
            s_scope_spec_buf[(size_t)y * SCOPE_SPEC_W + (size_t)x] = col_fill;
        }
        s_scope_spec_buf[(size_t)y_top * SCOPE_SPEC_W + (size_t)x] = col_trace;
        if (y_top + 1 < SCOPE_SPEC_H) {
            s_scope_spec_buf[(size_t)(y_top + 1) * SCOPE_SPEC_W + (size_t)x] = col_trace;
        }
    }

    /* VFO Cursor Line */
    int vfo_x = -1;
    if (vfo_hz >= s_scope_disp_min_hz && vfo_hz <= s_scope_disp_max_hz &&
        s_scope_disp_max_hz > s_scope_disp_min_hz) {
        vfo_x = (int)(((uint64_t)(vfo_hz - s_scope_disp_min_hz) * (SCOPE_SPEC_W - 1)) /
                      (s_scope_disp_max_hz - s_scope_disp_min_hz));
        if (vfo_x >= 0 && vfo_x < SCOPE_SPEC_W) {
            for (int y = 0; y < SCOPE_SPEC_H; y++) {
                s_scope_spec_buf[(size_t)y * SCOPE_SPEC_W + (size_t)vfo_x] = col_vfo;
            }
        }
    }

    /* 2. Accumulate Peak-Hold for Waterfall & Scroll at Configured Cadence */
    if (!s_scope_wf_acc_has_data) {
        memcpy(s_scope_wf_acc, levels, SCOPE_DISP_W);
        memcpy(s_scope_wf_acc_valid, valid, SCOPE_DISP_W);
        s_scope_wf_acc_has_data = true;
    } else {
        for (int x = 0; x < SCOPE_WF_W; x++) {
            if (valid[x]) {
                if (!s_scope_wf_acc_valid[x] || levels[x] > s_scope_wf_acc[x]) {
                    s_scope_wf_acc[x] = levels[x];
                }
                s_scope_wf_acc_valid[x] = 1;
            }
        }
    }

    static const uint32_t k_wf_ms[4] = { 20U, 45U, 160U, 450U };
    uint32_t wf_period = k_wf_ms[sc->wf_speed % 4U];
    uint32_t now_ms = lv_tick_get();
    bool wf_scrolled = false;
    if ((now_ms - s_scope_wf_last_ms) >= wf_period) {
        s_scope_wf_last_ms = now_ms;
        memmove(s_scope_wf_buf + SCOPE_WF_W,
                s_scope_wf_buf,
                (size_t)(SCOPE_WF_H - 1) * SCOPE_WF_W * sizeof(uint16_t));
        for (int x = 0; x < SCOPE_WF_W; x++) {
            s_scope_wf_buf[x] = s_scope_wf_acc_valid[x]
                                ? scope_dsp_color_rgb565(s_scope_wf_acc[x])
                                : col_bg_dim;
        }
        if (vfo_x >= 0 && vfo_x < SCOPE_WF_W) {
            s_scope_wf_buf[vfo_x] = col_vfo;
        }
        s_scope_wf_acc_has_data = false;
        wf_scrolled = true;
    }

    if (s_scope_lbl_src) {
        if (is_cli) {
            lv_label_set_text_fmt(s_scope_lbl_src, "REM %s  |  %u ksps",
                                  s_scope_rem_frame.hi_res ? "HI" : "ECO",
                                  (unsigned)(src_rate_hz / 1000U));
        } else {
            lv_label_set_text_fmt(s_scope_lbl_src, "%s  |  %u ksps  |  4096-pt",
                                  src_live_hw ? "RTL-SDR LIVE" : "SIM RF",
                                  (unsigned)(src_rate_hz / 1000U));
        }
        lv_obj_set_style_text_color(s_scope_lbl_src,
            lv_color_hex(src_live_hw ? 0x00E676 : 0xFFB300), 0);
    }

    if (s_scope_spec_img) lv_obj_invalidate(s_scope_spec_img);
    if (wf_scrolled && s_scope_wf_img) lv_obj_invalidate(s_scope_wf_img);
}

static uint32_t scope_snap_step_hz(const char *mode_str)
{
    if (!mode_str) return 1000U;
    if (strncmp(mode_str, "FM", 2) == 0 || strcmp(mode_str, "C4FM") == 0 ||
        strcmp(mode_str, "DATA-FM") == 0) {
        return 10000U; /* 10 kHz for FM / C4FM */
    }
    if (strncmp(mode_str, "CW", 2) == 0 || strncmp(mode_str, "DATA", 4) == 0 ||
        strncmp(mode_str, "RTTY", 4) == 0) {
        return 100U;   /* 100 Hz for CW / DATA / RTTY */
    }
    if (strncmp(mode_str, "AM", 2) == 0) {
        return 5000U;  /* 5 kHz for AM */
    }
    return 1000U;      /* 1 kHz for SSB */
}

static void scope_tap_tune_cb(lv_event_t *e)
{
    lv_obj_t *obj = lv_event_get_target(e);
    lv_indev_t *indev = lv_indev_active();
    if (!obj || !indev || s_scope_disp_max_hz <= s_scope_disp_min_hz) return;

    lv_point_t pt;
    lv_indev_get_point(indev, &pt);
    lv_area_t area;
    lv_obj_get_coords(obj, &area);

    int rel_x = (int)pt.x - (int)area.x1;
    int w = (int)(area.x2 - area.x1);
    if (w <= 0) return;
    if (rel_x < 0) rel_x = 0;
    if (rel_x > w) rel_x = w;

    uint64_t raw_hz = (uint64_t)s_scope_disp_min_hz +
                      ((uint64_t)(s_scope_disp_max_hz - s_scope_disp_min_hz) * (uint64_t)rel_x) / (uint64_t)w;

    const cat_rig_state_t *st = cat_engine_get_state();
    uint32_t step = scope_snap_step_hz(st ? st->mode_str : "USB");
    uint32_t snapped_hz = (uint32_t)(((raw_hz + step / 2U) / step) * step);
    if (snapped_hz < 30000U) snapped_hz = 30000U;
    if (snapped_hz > 470000000U) snapped_hz = 470000000U;

    char cmd[20];
    snprintf(cmd, sizeof(cmd), "FA%09lu;", (unsigned long)snapped_hz);
    if (s_tx_cb) s_tx_cb(cmd);
    else cat_engine_send_cmd(cmd);
}

static void scope_gain_btn_cb(lv_event_t *e)
{
    (void)e;
    panel_scope_cfg_t *sc = &btn_store_get_cfg()->scope;
    static const int16_t k_gains[] = { 0, 140, 200, 280, 360, 440 };
    int idx = 0;
    for (int i = 0; i < 6; i++) {
        if (sc->gain_db10 == k_gains[i]) { idx = (i + 1) % 6; break; }
    }
    sc->gain_db10 = k_gains[idx];
    scope_refresh_bezel();
    scope_notify_cfg();
}

static void scope_floor_btn_cb(lv_event_t *e)
{
    (void)e;
    panel_scope_cfg_t *sc = &btn_store_get_cfg()->scope;
    static const int8_t k_floors[] = { -115, -105, -95, -85, -75 };
    int idx = 1;
    for (int i = 0; i < 5; i++) {
        if (sc->floor_db == k_floors[i]) { idx = (i + 1) % 5; break; }
    }
    sc->floor_db = k_floors[idx];
    scope_refresh_bezel();
    if (btn_store_get_cfg()->remote.role == REMOTE_ROLE_CLIENT) {
        scope_notify_cfg();
    }
}

static void scope_wf_btn_cb(lv_event_t *e)
{
    (void)e;
    panel_scope_cfg_t *sc = &btn_store_get_cfg()->scope;
    sc->wf_speed = (uint8_t)((sc->wf_speed + 1U) % 4U);
    scope_refresh_bezel();
}

static void scope_back_cb(lv_event_t *e)
{
    (void)e;
    set_scope_overlay(false);
}

static void scope_refresh_pill_style(void)
{
    if (!s_btn_scope || !s_lbl_scope_btn) return;
    if (s_scope_ack_yellow) {
        lv_obj_set_style_bg_color(s_btn_scope, lv_color_hex(0x3D2E00), 0);
        lv_obj_set_style_border_color(s_btn_scope, lv_color_hex(0xFFD54F), 0);
        lv_obj_set_style_text_color(s_lbl_scope_btn, lv_color_hex(0xFFD54F), 0);
    } else if (s_in_scope_view) {
        lv_obj_set_style_bg_color(s_btn_scope, lv_color_hex(0x1E88E5), 0);
        lv_obj_set_style_border_color(s_btn_scope, lv_color_hex(0x90CAF9), 0);
        lv_obj_set_style_text_color(s_lbl_scope_btn, lv_color_hex(0xFFFFFF), 0);
    } else {
        lv_obj_set_style_bg_color(s_btn_scope, lv_color_hex(0x1D2535), 0);
        lv_obj_set_style_border_color(s_btn_scope, lv_color_hex(0x37474F), 0);
        lv_obj_set_style_text_color(s_lbl_scope_btn, lv_color_hex(0x90CAF9), 0);
    }
}

static void scope_toggle_overlay_cb(lv_event_t *e)
{
    (void)e;
    const panel_cfg_t *cfg = btn_store_get_cfg();
    bool sc_ok = (cfg->remote.role == REMOTE_ROLE_LOCAL)  ? s_scope_available :
                 (cfg->remote.role == REMOTE_ROLE_CLIENT) ? s_scope_rem_avail : false;
    if (s_rig_locked_offline || !sc_ok) return;
    if (s_in_scope_view) {
        set_scope_overlay(false);
        return;
    }
    if (s_scope_open_pending || s_in_tx_view || s_in_swr_alarm) return;
    uint32_t now_ms = lv_tick_get();
    s_scope_open_pending = true;
    s_scope_open_due_ms  = now_ms + 20U;
    s_scope_ack_yellow   = true;
    s_scope_ack_until_ms = now_ms + 1000U;
    scope_refresh_pill_style();
}

static void set_scope_overlay(bool open)
{
    if (!s_scope_cont || !s_tab_cont || !s_grid_cont) return;
    if (!open) {
        s_scope_open_pending = false;
        s_scope_ack_yellow = false;
    } else {
        s_scope_open_pending = false;
    }
    if (s_in_scope_view == open) {
        scope_refresh_pill_style();
        return;
    }
    s_in_scope_view = open;

    if (open) {
        if (s_in_ameter_view) set_ameter_overlay(false);
        if (s_in_qrm_view) set_qrm_overlay(false);
        if (s_in_amp_mon_view) set_amp_mon_overlay(false);
        if (s_in_mode_view) {
            s_in_mode_view = false;
            if (s_mode_cont) lv_obj_add_flag(s_mode_cont, LV_OBJ_FLAG_HIDDEN);
        }
        if (s_in_freq_view) {
            s_in_freq_view = false;
            if (s_freq_cont) lv_obj_add_flag(s_freq_cont, LV_OBJ_FLAG_HIDDEN);
        }

        if (!s_scope_spec_buf) {
            s_scope_spec_buf = (uint16_t *)scope_buf_calloc((size_t)SCOPE_SPEC_W * SCOPE_SPEC_H, sizeof(uint16_t));
            if (s_scope_spec_buf) {
                memset(&s_scope_spec_dsc, 0, sizeof(s_scope_spec_dsc));
                s_scope_spec_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
                s_scope_spec_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
                s_scope_spec_dsc.header.w = SCOPE_SPEC_W;
                s_scope_spec_dsc.header.h = SCOPE_SPEC_H;
                s_scope_spec_dsc.header.stride = SCOPE_SPEC_W * 2U;
                s_scope_spec_dsc.data_size = (uint32_t)((size_t)SCOPE_SPEC_W * SCOPE_SPEC_H * 2U);
                s_scope_spec_dsc.data = (const uint8_t *)s_scope_spec_buf;
                lv_image_set_src(s_scope_spec_img, &s_scope_spec_dsc);
            }
        }
        if (!s_scope_wf_buf) {
            s_scope_wf_buf = (uint16_t *)scope_buf_calloc((size_t)SCOPE_WF_W * SCOPE_WF_H, sizeof(uint16_t));
            if (s_scope_wf_buf) {
                memset(&s_scope_wf_dsc, 0, sizeof(s_scope_wf_dsc));
                s_scope_wf_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
                s_scope_wf_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
                s_scope_wf_dsc.header.w = SCOPE_WF_W;
                s_scope_wf_dsc.header.h = SCOPE_WF_H;
                s_scope_wf_dsc.header.stride = SCOPE_WF_W * 2U;
                s_scope_wf_dsc.data_size = (uint32_t)((size_t)SCOPE_WF_W * SCOPE_WF_H * 2U);
                s_scope_wf_dsc.data = (const uint8_t *)s_scope_wf_buf;
                lv_image_set_src(s_scope_wf_img, &s_scope_wf_dsc);
            }
        } else {
            memset(s_scope_wf_buf, 0, (size_t)SCOPE_WF_W * SCOPE_WF_H * sizeof(uint16_t));
        }

        lv_obj_add_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_scope_cont, LV_OBJ_FLAG_HIDDEN);

        s_scope_wf_acc_has_data = false;
        s_scope_wf_last_ms = lv_tick_get();
        scope_smeter_ensure_bg();
        meter_phys_reset(&s_scope_sm_phys, 0.0f, s_scope_wf_last_ms);
        s_scope_sm_target_raw = 0;
        s_scope_sm_peak_raw = 0;
        s_scope_sm_last_drawn_peak = 255;
        scope_smeter_update_geom(true, true);
        cat_engine_set_scope_mode(true);
        if (!s_scope_hi_res_inited) {
            s_scope_hi_res = (btn_store_get_cfg()->remote.profile == REMOTE_PROF_LAN);
            s_scope_hi_res_inited = true;
        }
        scope_dsp_init();
        scope_refresh_hires_btn();
        scope_refresh_bezel();
        scissor_refresh_ui();
        scope_update_window_and_rate(true);
    } else {
        if (s_scope_cfg_modal) {
            lv_obj_add_flag(s_scope_cfg_modal, LV_OBJ_FLAG_HIDDEN);
        }
        cat_engine_set_scope_mode(false);
        lv_obj_add_flag(s_scope_cont, LV_OBJ_FLAG_HIDDEN);
        scope_notify_cfg();
        if (!s_in_tx_view && !s_in_ameter_view && !s_in_qrm_view && !s_in_mode_view && !s_in_freq_view && !s_in_amp_mon_view) {
            lv_obj_remove_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
        }
    }

    scope_refresh_pill_style();
}

static void scope_smeter_ensure_bg(void)
{
    if (!s_scope_sm_bg_img || s_scope_sm_bg_buf) return;
    s_scope_sm_bg_buf = (uint16_t *)scope_buf_calloc((size_t)SCOPE_SM_FB_W * SCOPE_SM_FB_H, sizeof(uint16_t));
    if (!s_scope_sm_bg_buf) return;

    dial_fb_fill(s_scope_sm_bg_buf, SCOPE_SM_FB_W, SCOPE_SM_FB_H, AMETER_BG_HEX);

    float d0 = SCOPE_SM_START_DEG;
    float d_mid = SCOPE_SM_START_DEG + (130.0f / 255.0f) * SCOPE_SM_SPAN_DEG;
    float d1 = SCOPE_SM_START_DEG + SCOPE_SM_SPAN_DEG;
    dial_fb_draw_arc(s_scope_sm_bg_buf, SCOPE_SM_FB_W, SCOPE_SM_FB_H, SCOPE_SM_FB_X0, SCOPE_SM_FB_Y0,
                     SCOPE_SM_CX, SCOPE_SM_CY, SCOPE_SM_R, 4.0f, d0, d_mid, 0x00E676U);
    dial_fb_draw_arc(s_scope_sm_bg_buf, SCOPE_SM_FB_W, SCOPE_SM_FB_H, SCOPE_SM_FB_X0, SCOPE_SM_FB_Y0,
                     SCOPE_SM_CX, SCOPE_SM_CY, SCOPE_SM_R, 4.0f, d_mid, d1, 0xFF3B30U);

    static const struct { uint8_t raw; uint32_t col; } k_sm_t[9] = {
        {  10, 0x00E676U }, {  40, 0x00E676U }, {  65, 0x00E676U },
        {  95, 0x00E676U }, { 130, 0x00E676U }, { 150, 0xFF3B30U },
        { 170, 0xFF3B30U }, { 215, 0xFF3B30U }, { 255, 0xFF3B30U }
    };
    for (int i = 0; i < 9; i++) {
        float deg = SCOPE_SM_START_DEG + ((float)k_sm_t[i].raw / 255.0f) * SCOPE_SM_SPAN_DEG;
        float rad = deg * 0.0174532925f;
        float c = cosf(rad), sn = sinf(rad);
        float x0 = SCOPE_SM_CX + (SCOPE_SM_R - 5.0f) * c;
        float y0 = SCOPE_SM_CY + (SCOPE_SM_R - 5.0f) * sn;
        float x1 = SCOPE_SM_CX + (SCOPE_SM_R + 5.0f) * c;
        float y1 = SCOPE_SM_CY + (SCOPE_SM_R + 5.0f) * sn;
        dial_fb_draw_seg(s_scope_sm_bg_buf, SCOPE_SM_FB_W, SCOPE_SM_FB_H, SCOPE_SM_FB_X0, SCOPE_SM_FB_Y0,
                         x0, y0, x1, y1, (k_sm_t[i].raw == 130U) ? 3.0f : 2.0f, k_sm_t[i].col);
    }

    memset(&s_scope_sm_bg_dsc, 0, sizeof(s_scope_sm_bg_dsc));
    s_scope_sm_bg_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
    s_scope_sm_bg_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
    s_scope_sm_bg_dsc.header.w = SCOPE_SM_FB_W;
    s_scope_sm_bg_dsc.header.h = SCOPE_SM_FB_H;
    s_scope_sm_bg_dsc.header.stride = SCOPE_SM_FB_W * 2U;
    s_scope_sm_bg_dsc.data_size = (uint32_t)((size_t)SCOPE_SM_FB_W * SCOPE_SM_FB_H * 2U);
    s_scope_sm_bg_dsc.data = (const uint8_t *)s_scope_sm_bg_buf;
    lv_image_set_src(s_scope_sm_bg_img, &s_scope_sm_bg_dsc);
    lv_obj_invalidate(s_scope_sm_bg_img);
}

static void scope_smeter_update_geom(bool force_needle, bool force_peak)
{
    if (!s_scope_sm_needle) return;
    if (force_needle || fabsf(s_scope_sm_phys.pos - s_scope_sm_phys.last_drawn_pos) > 0.01f) {
        s_scope_sm_phys.last_drawn_pos = s_scope_sm_phys.pos;
        float raw = s_scope_sm_phys.pos;
        if (raw < 0.0f) raw = 0.0f;
        if (raw > 255.0f) raw = 255.0f;
        float rad = (SCOPE_SM_START_DEG + (raw / 255.0f) * SCOPE_SM_SPAN_DEG) * 0.0174532925f;
        float c = cosf(rad), sn = sinf(rad);
        float x0 = SCOPE_SM_CX + (SCOPE_SM_R - 40.0f) * c;
        float y0 = SCOPE_SM_CY + (SCOPE_SM_R - 40.0f) * sn;
        float x1 = SCOPE_SM_CX + (SCOPE_SM_R + 6.0f) * c;
        float y1 = SCOPE_SM_CY + (SCOPE_SM_R + 6.0f) * sn;
        meter_set_tight_line(s_scope_sm_needle, s_scope_sm_needle_pts, x0, y0, x1, y1, 3);
    }

    if (s_scope_sm_peak && (force_peak || s_scope_sm_peak_raw != s_scope_sm_last_drawn_peak)) {
        s_scope_sm_last_drawn_peak = s_scope_sm_peak_raw;
        if (s_scope_sm_peak_raw > 2U) {
            float prad = (SCOPE_SM_START_DEG + ((float)s_scope_sm_peak_raw / 255.0f) * SCOPE_SM_SPAN_DEG) * 0.0174532925f;
            float pc = cosf(prad), ps = sinf(prad);
            float px0 = SCOPE_SM_CX + (SCOPE_SM_R - 8.0f) * pc;
            float py0 = SCOPE_SM_CY + (SCOPE_SM_R - 8.0f) * ps;
            float px1 = SCOPE_SM_CX + (SCOPE_SM_R + 8.0f) * pc;
            float py1 = SCOPE_SM_CY + (SCOPE_SM_R + 8.0f) * ps;
            meter_set_tight_line(s_scope_sm_peak, s_scope_sm_peak_pts, px0, py0, px1, py1, 3);
            lv_obj_remove_flag(s_scope_sm_peak, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_scope_sm_peak, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void scope_cfg_open_cb(lv_event_t *e)
{
    (void)e;
    if (!s_scope_cfg_modal) return;
    scope_refresh_bezel();
    lv_obj_remove_flag(s_scope_cfg_modal, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_scope_cfg_modal);
}

static void scope_cfg_close_cb(lv_event_t *e)
{
    (void)e;
    if (s_scope_cfg_modal) {
        lv_obj_add_flag(s_scope_cfg_modal, LV_OBJ_FLAG_HIDDEN);
    }
}

static void scope_cfg_backdrop_cb(lv_event_t *e)
{
    if (lv_event_get_target(e) == s_scope_cfg_modal) {
        lv_obj_add_flag(s_scope_cfg_modal, LV_OBJ_FLAG_HIDDEN);
    }
}

static void refresh_scope_button_visuals(void)
{
    int count = 0;
    cat_btn_t *scb = btn_store_get_scope_buttons(&count);
    const cat_rig_state_t *st = cat_engine_get_state();

    for (int i = 0; i < count && i < MAX_SCOPE_BUTTONS; i++) {
        lv_obj_t *obj = s_scope_btn_objs[i];
        lv_obj_t *sub = s_scope_btn_state_lbls[i];
        if (!obj) continue;

        cat_btn_t *b = &scb[i];
        bool locked = s_rig_locked_offline || (b->amp_stby_only && !amp_client_is_standby_allowed());
        if (locked) {
            lv_obj_set_style_bg_color(obj, lv_color_hex(0x262B33), 0);
            lv_obj_set_style_border_color(obj, lv_color_hex(0x37474F), 0);
            lv_obj_set_style_border_width(obj, 1, 0);
            lv_obj_set_style_opa(obj, LV_OPA_50, 0);
            lv_obj_add_state(obj, LV_STATE_DISABLED);
            continue;
        }
        lv_obj_remove_state(obj, LV_STATE_DISABLED);
        lv_obj_set_style_opa(obj, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(obj, lv_color_hex(b->color_hex), 0);

        if (b->type == BTN_TYPE_MULTISTATE && b->state_count >= 2) {
            bool polled = (b->poll_sec > 0 && b->poll_cmd[0] != '\0');
            bool active = (b->cur_state > 0);
            if (active) {
                lv_obj_set_style_border_color(obj, lv_color_hex(0x00E676), 0);
                lv_obj_set_style_border_width(obj, 3, 0);
            } else {
                lv_obj_set_style_border_color(obj, lv_color_hex(0x2F3A4D), 0);
                lv_obj_set_style_border_width(obj, 1, 0);
            }
            if (sub) {
                if (b->cur_state >= 0 && b->cur_state < b->state_count) {
                    lv_label_set_text(sub, b->states[b->cur_state].label);
                    lv_obj_set_style_text_color(sub,
                        active ? lv_color_hex(0x00E676) : lv_color_hex(0xCFD8DC), 0);
                } else if (!polled) {
                    lv_label_set_text(sub, b->states[0].label);
                    lv_obj_set_style_text_color(sub, lv_color_hex(0x90A4AE), 0);
                } else {
                    lv_label_set_text(sub, "---");
                    lv_obj_set_style_text_color(sub, lv_color_hex(0x90A4AE), 0);
                }
            }
        } else if (b->state_count > 0 &&
                   (strcmp(b->states[0].cmd, "REV;") == 0 || strcmp(b->states[0].cmd, "REV") == 0)) {
            if (st && st->rev_active) {
                lv_obj_set_style_border_color(obj, lv_color_hex(0xFF9800), 0);
                lv_obj_set_style_border_width(obj, 3, 0);
            } else {
                lv_obj_set_style_border_color(obj, lv_color_hex(0x2F3A4D), 0);
                lv_obj_set_style_border_width(obj, 1, 0);
            }
        } else {
            lv_obj_set_style_border_color(obj, lv_color_hex(0x2F3A4D), 0);
            lv_obj_set_style_border_width(obj, 1, 0);
        }
    }
}

static void scope_btn_event_cb(lv_event_t *e)
{
    if (s_rig_locked_offline) return;
    const cat_rig_state_t *st = cat_engine_get_state();
    if (st && st->swr_tripped) return;

    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    int count = 0;
    cat_btn_t *scb = btn_store_get_scope_buttons(&count);
    if (idx < 0 || idx >= count || !scb[idx].enabled) return;

    cat_btn_t *btn = &scb[idx];
    if (btn->amp_stby_only && !amp_client_is_standby_allowed()) return;
    const char *cmd = NULL;

    if (btn->type == BTN_TYPE_MULTISTATE && btn->state_count >= 2) {
        int next = (btn->cur_state < 0) ? 0 : (btn->cur_state + 1) % btn->state_count;
        btn->cur_state = (int8_t)next;
        cmd = btn->states[next].cmd;
        btn->last_poll_ms = 0;
        refresh_scope_button_visuals();
    } else {
        cmd = btn->states[0].cmd;
    }

    if (!cmd || !cmd[0]) return;
    if (strstr(cmd, "PB00") != NULL) {
        cat_engine_dvs_stop();
    }
    if (s_tx_cb) s_tx_cb(cmd);
    else cat_engine_send_cmd(cmd);
}

static void reload_scope_buttons(void)
{
    if (!s_scope_btn_row) return;
    lv_obj_clean(s_scope_btn_row);
    memset(s_scope_btn_objs, 0, sizeof(s_scope_btn_objs));
    memset(s_scope_btn_state_lbls, 0, sizeof(s_scope_btn_state_lbls));

    int count = 0;
    cat_btn_t *scb = btn_store_get_scope_buttons(&count);
    for (int i = 0; i < count && i < MAX_SCOPE_BUTTONS; i++) {
        if (!scb[i].enabled) continue;

        lv_obj_t *b = lv_button_create(s_scope_btn_row);
        lv_obj_set_size(b, 133, 62);
        lv_obj_set_style_bg_color(b, lv_color_hex(scb[i].color_hex), 0);
        lv_obj_set_style_radius(b, 10, 0);
        lv_obj_set_style_border_width(b, 1, 0);
        lv_obj_set_style_border_color(b, lv_color_hex(0x2F3A4D), 0);
        lv_obj_set_style_pad_all(b, 2, 0);
        lv_obj_add_event_cb(b, scope_btn_event_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        s_scope_btn_objs[i] = b;

        lv_obj_t *lbl = lv_label_create(b);
        lv_obj_set_width(lbl, 125);
        lv_label_set_long_mode(lbl, LV_LABEL_LONG_WRAP);
        lv_label_set_text(lbl, scb[i].label);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_text_align(lbl, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(lbl, UI_FONT_18, 0);

        bool any_st_lbl = false;
        if (scb[i].type == BTN_TYPE_MULTISTATE && scb[i].state_count >= 2) {
            for (uint8_t s = 0; s < scb[i].state_count && s < MAX_BTN_STATES; s++) {
                if (scb[i].states[s].label[0] != '\0') {
                    any_st_lbl = true;
                    break;
                }
            }
        }
        if (any_st_lbl) {
            lv_obj_align(lbl, LV_ALIGN_TOP_MID, 0, 8);
            lv_obj_t *sub = lv_label_create(b);
            lv_label_set_text(sub, "---");
            lv_obj_set_style_text_color(sub, lv_color_hex(0xCFD8DC), 0);
            lv_obj_set_style_text_font(sub, UI_FONT_14, 0);
            lv_obj_align(sub, LV_ALIGN_BOTTOM_MID, 0, -6);
            s_scope_btn_state_lbls[i] = sub;
        } else {
            lv_obj_center(lbl);
        }
    }
    refresh_scope_button_visuals();
}

static void build_scope_overlay(lv_obj_t *scr)
{
    s_scope_cont = lv_obj_create(scr);
    lv_obj_set_size(s_scope_cont, 1004, 474);
    lv_obj_align(s_scope_cont, LV_ALIGN_TOP_MID, 0, 76);
    lv_obj_set_style_bg_color(s_scope_cont, lv_color_hex(0x0D1117), 0);
    lv_obj_set_style_border_width(s_scope_cont, 0, 0);
    lv_obj_set_style_pad_all(s_scope_cont, 0, 0);
    lv_obj_remove_flag(s_scope_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_scope_cont, LV_OBJ_FLAG_HIDDEN);

    /* Main Scope Frame (988 x 396) */
    lv_obj_t *frame = lv_obj_create(s_scope_cont);
    lv_obj_set_size(frame, 988, 396);
    lv_obj_set_pos(frame, 8, 2);
    lv_obj_set_style_bg_color(frame, lv_color_hex(0x070B12), 0);
    lv_obj_set_style_border_width(frame, 2, 0);
    lv_obj_set_style_border_color(frame, lv_color_hex(0x232E40), 0);
    lv_obj_set_style_radius(frame, 12, 0);
    lv_obj_set_style_pad_all(frame, 0, 0);
    lv_obj_remove_flag(frame, LV_OBJ_FLAG_SCROLLABLE);

    s_scope_lbl_hdr = lv_label_create(frame);
    lv_label_set_text(s_scope_lbl_hdr, "SCOPE  FIXED");
    lv_obj_set_style_text_color(s_scope_lbl_hdr, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(s_scope_lbl_hdr, UI_FONT_14, 0);
    lv_obj_set_pos(s_scope_lbl_hdr, 14, 5);

    s_scope_btn_scissor = scissor_create_pill(frame, 1, &s_scope_lbl_scissor);

    s_scope_lbl_src = lv_label_create(frame);
    lv_label_set_text(s_scope_lbl_src, "SIM RF");
    lv_obj_set_style_text_color(s_scope_lbl_src, lv_color_hex(0xFFB300), 0);
    lv_obj_set_style_text_font(s_scope_lbl_src, UI_FONT_14, 0);
    lv_obj_align(s_scope_lbl_src, LV_ALIGN_TOP_RIGHT, -96, 5);

    /* Remote Scope Resolution Toggle (LV_SYMBOL_CHARGE: HI 960px@15fps vs ECO 480px@10fps) */
    s_scope_btn_hires = lv_button_create(frame);
    lv_obj_set_size(s_scope_btn_hires, 32, 22);
    lv_obj_align(s_scope_btn_hires, LV_ALIGN_TOP_RIGHT, -54, 1);
    lv_obj_set_style_bg_color(s_scope_btn_hires, lv_color_hex(0x0B291B), 0);
    lv_obj_set_style_border_width(s_scope_btn_hires, 1, 0);
    lv_obj_set_style_border_color(s_scope_btn_hires, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_radius(s_scope_btn_hires, 6, 0);
    lv_obj_set_style_pad_all(s_scope_btn_hires, 0, 0);
    lv_obj_set_ext_click_area(s_scope_btn_hires, 6);
    lv_obj_add_event_cb(s_scope_btn_hires, scope_hires_btn_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_flag(s_scope_btn_hires, LV_OBJ_FLAG_HIDDEN);

    s_scope_lbl_hires = lv_label_create(s_scope_btn_hires);
    lv_label_set_text(s_scope_lbl_hires, LV_SYMBOL_CHARGE);
    lv_obj_set_style_text_color(s_scope_lbl_hires, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_scope_lbl_hires, UI_FONT_14, 0);
    lv_obj_center(s_scope_lbl_hires);

    lv_obj_t *btn_sc_gear = lv_button_create(frame);
    lv_obj_set_size(btn_sc_gear, 32, 22);
    lv_obj_align(btn_sc_gear, LV_ALIGN_TOP_RIGHT, -6, 1);
    lv_obj_set_style_bg_opa(btn_sc_gear, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_color(btn_sc_gear, lv_color_hex(0x232E40), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(btn_sc_gear, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_set_style_border_width(btn_sc_gear, 0, 0);
    lv_obj_set_style_radius(btn_sc_gear, 6, 0);
    lv_obj_set_style_pad_all(btn_sc_gear, 0, 0);
    lv_obj_set_ext_click_area(btn_sc_gear, 8);
    lv_obj_add_event_cb(btn_sc_gear, scope_cfg_open_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *lbl_sc_gear = lv_label_create(btn_sc_gear);
    lv_label_set_text(lbl_sc_gear, LV_SYMBOL_SETTINGS);
    lv_obj_set_style_text_color(lbl_sc_gear, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(lbl_sc_gear, UI_FONT_18, 0);
    lv_obj_center(lbl_sc_gear);

    s_scope_spec_img = lv_image_create(frame);
    lv_obj_set_size(s_scope_spec_img, SCOPE_SPEC_W, SCOPE_SPEC_H);
    lv_obj_set_pos(s_scope_spec_img, 12, 24);
    lv_obj_add_flag(s_scope_spec_img, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_scope_spec_img, scope_tap_tune_cb, LV_EVENT_CLICKED, NULL);

    for (int i = 0; i < SCOPE_AXIS_MAX_LBLS; i++) {
        lv_obj_t *lb = lv_label_create(frame);
        lv_label_set_text(lb, ".000");
        lv_obj_set_width(lb, 40);
        lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(lb, lv_color_hex(0x90A4AE), 0);
        lv_obj_set_style_text_font(lb, UI_FONT_14, 0);
        lv_obj_add_flag(lb, LV_OBJ_FLAG_HIDDEN);
        s_scope_axis_lbls[i] = lb;
    }

    s_scope_wf_img = lv_image_create(frame);
    lv_obj_set_size(s_scope_wf_img, SCOPE_WF_W, SCOPE_WF_H);
    lv_obj_set_pos(s_scope_wf_img, 12, 126);
    lv_obj_add_flag(s_scope_wf_img, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_scope_wf_img, scope_tap_tune_cb, LV_EVENT_CLICKED, NULL);

    /* Bottom Row (unboxed): Far-left Mini RX S-Meter (270x62) + 4 Illuminated Pills (154x62) */
    lv_obj_t *bar = lv_obj_create(s_scope_cont);
    lv_obj_set_size(bar, 988, 66);
    lv_obj_set_pos(bar, 8, 404);
    lv_obj_set_style_bg_opa(bar, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(bar, 0, 0);
    lv_obj_set_style_pad_all(bar, 0, 0);
    lv_obj_set_flex_flow(bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(bar, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *sm_box = lv_obj_create(bar);
    lv_obj_set_size(sm_box, 270, 62);
    lv_obj_set_style_bg_color(sm_box, lv_color_hex(0x090D14), 0);
    lv_obj_set_style_border_width(sm_box, 1, 0);
    lv_obj_set_style_border_color(sm_box, lv_color_hex(0x2B374B), 0);
    lv_obj_set_style_radius(sm_box, 10, 0);
    lv_obj_set_style_pad_all(sm_box, 0, 0);
    lv_obj_remove_flag(sm_box, LV_OBJ_FLAG_SCROLLABLE);

    /* Pre-rendered RGB565 mini S-meter arcs + ticks (eliminates 640x640 lv_arc rasterization) */
    s_scope_sm_bg_img = lv_image_create(sm_box);
    lv_obj_set_size(s_scope_sm_bg_img, SCOPE_SM_FB_W, SCOPE_SM_FB_H);
    lv_obj_set_pos(s_scope_sm_bg_img, SCOPE_SM_FB_X0, SCOPE_SM_FB_Y0);
    lv_obj_remove_flag(s_scope_sm_bg_img, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t *sm_tag = lv_label_create(sm_box);
    lv_label_set_text(sm_tag, "S");
    lv_obj_set_style_text_color(sm_tag, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(sm_tag, UI_FONT_14, 0);
    lv_obj_set_pos(sm_tag, 8, 4);

    static const struct { uint8_t raw; const char *lbl; uint32_t col; } k_sm_lbls[7] = {
        {  40, "3",   0x00E676 }, {  65, "5",   0x00E676 }, {  95, "7",   0x00E676 },
        { 130, "9",   0x00E676 }, { 170, "+20", 0xFF3B30 }, { 215, "+40", 0xFF3B30 },
        { 255, "+60", 0xFF3B30 }
    };
    for (int i = 0; i < 7; i++) {
        float deg = SCOPE_SM_START_DEG + ((float)k_sm_lbls[i].raw / 255.0f) * SCOPE_SM_SPAN_DEG;
        float rad = deg * 0.0174532925f;
        float c = cosf(rad), sn = sinf(rad);
        int lx = (int)(SCOPE_SM_CX + (SCOPE_SM_R + 14.0f) * c) - 14;
        int ly = (int)(SCOPE_SM_CY + (SCOPE_SM_R + 14.0f) * sn) - 7;
        if (lx > 239) lx = 239;
        if (ly < 2) ly = 2;
        lv_obj_t *lb = lv_label_create(sm_box);
        lv_label_set_text(lb, k_sm_lbls[i].lbl);
        lv_obj_set_width(lb, 28);
        lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(lb, lv_color_hex(k_sm_lbls[i].col), 0);
        lv_obj_set_style_text_font(lb, UI_FONT_14, 0);
        lv_obj_set_pos(lb, lx, ly);
    }

    s_scope_sm_peak = lv_line_create(sm_box);
    lv_obj_set_style_line_width(s_scope_sm_peak, 3, 0);
    lv_obj_set_style_line_color(s_scope_sm_peak, lv_color_hex(0x00E5FF), 0);
    lv_obj_set_style_line_rounded(s_scope_sm_peak, true, 0);
    lv_obj_add_flag(s_scope_sm_peak, LV_OBJ_FLAG_HIDDEN);

    s_scope_sm_needle = lv_line_create(sm_box);
    lv_obj_set_style_line_width(s_scope_sm_needle, 3, 0);
    lv_obj_set_style_line_color(s_scope_sm_needle, lv_color_hex(0xFF5252), 0);
    lv_obj_set_style_line_rounded(s_scope_sm_needle, true, 0);
    meter_phys_reset(&s_scope_sm_phys, 0.0f, 0U);
    scope_smeter_update_geom(true, true);

    s_scope_btn_row = lv_obj_create(bar);
    lv_obj_set_size(s_scope_btn_row, 562, 62);
    lv_obj_set_style_bg_opa(s_scope_btn_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_scope_btn_row, 0, 0);
    lv_obj_set_style_pad_all(s_scope_btn_row, 0, 0);
    lv_obj_set_style_pad_column(s_scope_btn_row, 10, 0);
    lv_obj_set_flex_flow(s_scope_btn_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(s_scope_btn_row, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(s_scope_btn_row, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *btn_bk = ameter_make_bezel_btn(bar, "BACK", scope_back_cb, NULL, NULL);
    lv_obj_set_size(btn_bk, 133, 62);
    lv_obj_set_style_bg_color(btn_bk, lv_color_hex(0x263238), 0);
    lv_obj_set_style_border_color(btn_bk, lv_color_hex(0x546E7A), 0);

    /* Floating Live Scope Settings Overlay (transparent backdrop so scope stays visible) */
    s_scope_cfg_modal = lv_obj_create(scr);
    lv_obj_set_size(s_scope_cfg_modal, 1024, 600);
    lv_obj_center(s_scope_cfg_modal);
    lv_obj_set_style_bg_opa(s_scope_cfg_modal, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_scope_cfg_modal, 0, 0);
    lv_obj_set_style_radius(s_scope_cfg_modal, 0, 0);
    lv_obj_set_style_pad_all(s_scope_cfg_modal, 0, 0);
    lv_obj_remove_flag(s_scope_cfg_modal, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_scope_cfg_modal, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_scope_cfg_modal, scope_cfg_backdrop_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_flag(s_scope_cfg_modal, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *cfg_card = lv_obj_create(s_scope_cfg_modal);
    lv_obj_set_size(cfg_card, 540, 148);
    lv_obj_align(cfg_card, LV_ALIGN_CENTER, 0, 30);
    lv_obj_set_style_bg_color(cfg_card, lv_color_hex(0x161D29), 0);
    lv_obj_set_style_bg_opa(cfg_card, LV_OPA_90, 0);
    lv_obj_set_style_border_width(cfg_card, 2, 0);
    lv_obj_set_style_border_color(cfg_card, lv_color_hex(0x3B4A62), 0);
    lv_obj_set_style_radius(cfg_card, 14, 0);
    lv_obj_set_style_pad_all(cfg_card, 14, 0);
    lv_obj_remove_flag(cfg_card, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *cfg_ttl = lv_label_create(cfg_card);
    lv_label_set_text(cfg_ttl, "SCOPE SETTINGS");
    lv_obj_set_style_text_color(cfg_ttl, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(cfg_ttl, UI_FONT_18, 0);
    lv_obj_align(cfg_ttl, LV_ALIGN_TOP_LEFT, 4, 4);

    lv_obj_t *btn_cfg_x = lv_button_create(cfg_card);
    lv_obj_set_size(btn_cfg_x, 34, 34);
    lv_obj_align(btn_cfg_x, LV_ALIGN_TOP_RIGHT, 0, -2);
    lv_obj_set_style_radius(btn_cfg_x, 17, 0);
    lv_obj_set_style_bg_color(btn_cfg_x, lv_color_hex(0x263238), 0);
    lv_obj_set_style_border_width(btn_cfg_x, 1, 0);
    lv_obj_set_style_border_color(btn_cfg_x, lv_color_hex(0x546E7A), 0);
    lv_obj_set_style_pad_all(btn_cfg_x, 0, 0);
    lv_obj_add_event_cb(btn_cfg_x, scope_cfg_close_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *lbl_cfg_x = lv_label_create(btn_cfg_x);
    lv_label_set_text(lbl_cfg_x, LV_SYMBOL_CLOSE);
    lv_obj_set_style_text_color(lbl_cfg_x, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(lbl_cfg_x, UI_FONT_14, 0);
    lv_obj_center(lbl_cfg_x);

    lv_obj_t *cfg_row = lv_obj_create(cfg_card);
    lv_obj_set_size(cfg_row, 508, 66);
    lv_obj_align(cfg_row, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_opa(cfg_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(cfg_row, 0, 0);
    lv_obj_set_style_pad_all(cfg_row, 0, 0);
    lv_obj_set_style_pad_column(cfg_row, 14, 0);
    lv_obj_set_flex_flow(cfg_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(cfg_row, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(cfg_row, LV_OBJ_FLAG_SCROLLABLE);

    s_scope_btn_gain  = ameter_make_bezel_btn(cfg_row, "GAIN: 28 dB",  scope_gain_btn_cb,  NULL, &s_scope_lbl_gain);
    s_scope_btn_floor = ameter_make_bezel_btn(cfg_row, "REF: -105 dB", scope_floor_btn_cb, NULL, &s_scope_lbl_floor);
    s_scope_btn_wf    = ameter_make_bezel_btn(cfg_row, "WF: MED",      scope_wf_btn_cb,    NULL, &s_scope_lbl_wf);
    lv_obj_set_size(s_scope_btn_gain,  158, 58);
    lv_obj_set_size(s_scope_btn_floor, 158, 58);
    lv_obj_set_size(s_scope_btn_wf,    158, 58);
}

static void build_swr_alarm_overlay(lv_obj_t *scr)
{
    s_swr_alarm_cont = lv_obj_create(scr);
    lv_obj_set_size(s_swr_alarm_cont, 1024, 600);
    lv_obj_center(s_swr_alarm_cont);
    lv_obj_set_style_bg_color(s_swr_alarm_cont, lv_color_hex(0xD50000), 0);
    lv_obj_set_style_bg_opa(s_swr_alarm_cont, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_swr_alarm_cont, 12, 0);
    lv_obj_set_style_border_color(s_swr_alarm_cont, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_radius(s_swr_alarm_cont, 0, 0);
    lv_obj_remove_flag(s_swr_alarm_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_swr_alarm_cont, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_swr_alarm_cont, swr_alarm_reset_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_flag(s_swr_alarm_cont, LV_OBJ_FLAG_HIDDEN);

    s_lbl_swr_alarm_title = lv_label_create(s_swr_alarm_cont);
    lv_label_set_text(s_lbl_swr_alarm_title, LV_SYMBOL_WARNING "  HIGH SWR - TX DISARMED  " LV_SYMBOL_WARNING);
    lv_obj_set_style_text_color(s_lbl_swr_alarm_title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(s_lbl_swr_alarm_title, UI_FONT_40, 0);
    lv_obj_align(s_lbl_swr_alarm_title, LV_ALIGN_CENTER, 0, -90);

    s_lbl_swr_alarm_val = lv_label_create(s_swr_alarm_cont);
    lv_label_set_text(s_lbl_swr_alarm_val, "SWR --- : 1  |  RF POWER FOLDED TO 5W");
    lv_obj_set_style_text_color(s_lbl_swr_alarm_val, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(s_lbl_swr_alarm_val, UI_FONT_28, 0);
    lv_obj_align(s_lbl_swr_alarm_val, LV_ALIGN_CENTER, 0, 0);

    s_lbl_swr_alarm_sub = lv_label_create(s_swr_alarm_cont);
    lv_label_set_text(s_lbl_swr_alarm_sub, "CHECK ANTENNA / TUNER - TAP ANYWHERE TO RESET & RESUME");
    lv_obj_set_style_text_color(s_lbl_swr_alarm_sub, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(s_lbl_swr_alarm_sub, UI_FONT_24, 0);
    lv_obj_align(s_lbl_swr_alarm_sub, LV_ALIGN_CENTER, 0, 100);
}

static void build_sleep_shield(lv_obj_t *scr)
{
    s_sleep_shield = lv_obj_create(scr);
    lv_obj_set_size(s_sleep_shield, 1024, 600);
    lv_obj_center(s_sleep_shield);
    lv_obj_set_style_bg_color(s_sleep_shield, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s_sleep_shield, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_sleep_shield, 0, 0);
    lv_obj_set_style_radius(s_sleep_shield, 0, 0);
    lv_obj_remove_flag(s_sleep_shield, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_sleep_shield, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_sleep_shield, sleep_shield_event_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(s_sleep_shield, sleep_shield_event_cb, LV_EVENT_GESTURE, NULL);
    lv_obj_add_flag(s_sleep_shield, LV_OBJ_FLAG_HIDDEN);
}

void ui_panel_set_remote_cfg_cb(ui_remote_cfg_cb_t cb)
{
    s_remote_cfg_cb = cb;
}

static void rem_kb_set_visible(bool show)
{
    if (!s_rem_kb || !s_rem_card) return;
    if (show) {
        lv_obj_align(s_rem_card, LV_ALIGN_TOP_MID, 0, 8);
        lv_obj_remove_flag(s_rem_kb, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_rem_kb);
    } else {
        lv_obj_add_flag(s_rem_kb, LV_OBJ_FLAG_HIDDEN);
        lv_obj_center(s_rem_card);
    }
}

static void refresh_rem_modal_draft(void)
{
    const panel_cfg_t *cfg = btn_store_get_cfg();
    if (s_rem_btn_mode && s_rem_lbl_mode_val) {
        const char *mtxt = "LOCAL";
        uint32_t mbg = 0x1B2333U, mfg = 0xCFD8DCU, mbrd = 0x607D8BU;
        if (s_rem_draft_role == REMOTE_ROLE_SERVER) {
            mtxt = "SERVER";
            mbg = 0x0B291BU; mfg = 0x00E676U; mbrd = 0x00E676U;
        } else if (s_rem_draft_role == REMOTE_ROLE_CLIENT) {
            mtxt = "CLIENT";
            mbg = 0x102A45U; mfg = 0xFFFFFFU; mbrd = 0x42A5F5U;
        }
        lv_obj_set_style_bg_color(s_rem_btn_mode, lv_color_hex(mbg), 0);
        lv_obj_set_style_border_color(s_rem_btn_mode, lv_color_hex(mbrd), 0);
        lv_label_set_text(s_rem_lbl_mode_val, mtxt);
        lv_obj_set_style_text_color(s_rem_lbl_mode_val, lv_color_hex(mfg), 0);
    }
    if (s_rem_btn_cap && s_rem_lbl_cap_val) {
        const char *ctxt;
        uint32_t cbg, cfg_col, cbrd;
        if (s_rem_draft_no_audio) {
            ctxt = "NO AUDIO";
            cbg = 0x4E342EU; cfg_col = 0xFFD54FU; cbrd = 0xFFB300U;
        } else if (s_rem_draft_prof == REMOTE_PROF_WAN) {
            ctxt = "WAN (OPUS)";
            cbg = 0x0D2B4DU; cfg_col = 0xFFFFFFU; cbrd = 0x42A5F5U;
        } else {
            ctxt = "LAN (PCM16)";
            cbg = 0x0A2E36U; cfg_col = 0x80DEEAU; cbrd = 0x26C6DAU;
        }
        lv_obj_set_style_bg_color(s_rem_btn_cap, lv_color_hex(cbg), 0);
        lv_obj_set_style_border_color(s_rem_btn_cap, lv_color_hex(cbrd), 0);
        lv_label_set_text(s_rem_lbl_cap_val, ctxt);
        lv_obj_set_style_text_color(s_rem_lbl_cap_val, lv_color_hex(cfg_col), 0);
    }
    if (s_rem_btn_wifi_cfg) {
        if (s_net_ops_set) lv_obj_remove_flag(s_rem_btn_wifi_cfg, LV_OBJ_FLAG_HIDDEN);
        else               lv_obj_add_flag(s_rem_btn_wifi_cfg, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_rem_lbl_target) {
        uint16_t tmo = (s_rem_draft_prof == REMOTE_PROF_WAN)
                           ? cfg->remote.wan_timeout_sec
                           : cfg->remote.lan_timeout_sec;
        unsigned port = (unsigned)(cfg->remote.port ? cfg->remote.port : REMOTE_DEFAULT_PORT);
        const char *host = (s_rem_ta_ip && lv_textarea_get_text(s_rem_ta_ip)[0])
                               ? lv_textarea_get_text(s_rem_ta_ip)
                               : (cfg->remote.server_ip[0] ? cfg->remote.server_ip : "127.0.0.1");
        if (s_rem_draft_role == REMOTE_ROLE_SERVER) {
            lv_label_set_text_fmt(s_rem_lbl_target, "Listen: 0.0.0.0:%u  |  Timeout: %us%s",
                                  port, (unsigned)(tmo ? tmo : 2U),
                                  s_rem_draft_no_audio ? "  |  Control Only" : "");
        } else if (s_rem_draft_role == REMOTE_ROLE_CLIENT) {
            lv_label_set_text_fmt(s_rem_lbl_target, "Host: %s:%u  |  Timeout: %us%s",
                                  host, port, (unsigned)(tmo ? tmo : 2U),
                                  s_rem_draft_no_audio ? "  |  Control Only" : "");
        } else {
            lv_label_set_text(s_rem_lbl_target,
                s_rem_draft_no_audio ? "Mode: Local USB (Audio Disabled)" : "Mode: Local USB (Remote Disabled)");
        }
    }
}

void ui_panel_update_remote_state(const remote_status_t *st)
{
    if (!st) return;

    uint32_t fg = 0x78909C;
    uint32_t bg = 0x1C222D;
    if (st->quality == REMOTE_QUAL_GREEN) {
        fg = 0x00E676; bg = 0x0B291B;
    } else if (st->quality == REMOTE_QUAL_YELLOW) {
        fg = 0xFFD54F; bg = 0x3D2E00;
    } else if (st->quality == REMOTE_QUAL_RED) {
        fg = 0xFF3B30; bg = 0x3B0A0E;
    }

    if (s_btn_wifi && s_lbl_wifi) {
        lv_obj_set_style_bg_color(s_btn_wifi, lv_color_hex(bg), 0);
        lv_obj_set_style_border_color(s_btn_wifi, lv_color_hex(fg), 0);
        lv_obj_set_style_text_color(s_lbl_wifi, lv_color_hex(fg), 0);
    }

    if (st->role == REMOTE_ROLE_CLIENT) {
        bool avail = st->connected && st->remote_sdr_present;
        if (avail != s_scope_rem_avail) {
            s_scope_rem_avail = avail;
            if (!avail && (s_in_scope_view || s_scope_open_pending || s_scope_ack_yellow)) {
                set_scope_overlay(false);
            }
            realign_footer_pills();
        }
    } else if (s_scope_rem_avail) {
        s_scope_rem_avail = false;
        realign_footer_pills();
    }

    if (s_rem_lbl_stats1 && s_rem_lbl_stats2) {
        if (st->role == REMOTE_ROLE_LOCAL) {
            lv_label_set_text(s_rem_lbl_stats1, "Link: DISABLED (Local USB)");
            lv_label_set_text(s_rem_lbl_stats2, "RTT: --  |  Loss: --  |  Jit: --");
        } else if (!st->connected) {
            lv_label_set_text_fmt(s_rem_lbl_stats1, "Link: %s  (%s)",
                                  (st->role == REMOTE_ROLE_SERVER) ? "LISTENING" : "CONNECTING",
                                  st->peer_ip[0] ? st->peer_ip : "...");
            lv_label_set_text_fmt(s_rem_lbl_stats2, "Disarms: %lu", (unsigned long)st->tx_disarm_cnt);
        } else {
            lv_label_set_text_fmt(s_rem_lbl_stats1, "Peer: %s  |  %s  |  %u/%u kbps",
                                  st->peer_ip[0] ? st->peer_ip : "OK",
                                  remote_link_codec_str(st->codec),
                                  (unsigned)st->rx_kbps, (unsigned)st->tx_kbps);
            lv_label_set_text_fmt(s_rem_lbl_stats2, "RTT: %ums  |  Loss: %u.%u%%  |  Jit: %ums  |  Disarms: %lu",
                                  (unsigned)st->rtt_ms,
                                  (unsigned)(st->loss_pct_x10 / 10U), (unsigned)(st->loss_pct_x10 % 10U),
                                  (unsigned)st->jitter_ms,
                                  (unsigned long)st->tx_disarm_cnt);
        }
    }
}

static void wifi_modal_open(void);
static void wifi_modal_refresh_ui(void);

static void wifi_btn_click_cb(lv_event_t *e)
{
    (void)e;
    if (!s_rem_modal) return;
    const panel_cfg_t *cfg = btn_store_get_cfg();
    s_rem_draft_role     = cfg->remote.role;
    s_rem_draft_prof     = cfg->remote.profile;
    s_rem_saved_prof     = cfg->remote.profile;
    s_rem_draft_no_audio = cfg->remote.no_audio;
    if (s_rem_ta_ip) {
        lv_textarea_set_text(s_rem_ta_ip, cfg->remote.server_ip[0] ? cfg->remote.server_ip : "127.0.0.1");
    }
    rem_kb_set_visible(false);
    refresh_rem_modal_draft();
    ui_panel_update_remote_state(remote_link_get_status());
    lv_obj_remove_flag(s_rem_modal, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_rem_modal);
}

static void rem_modal_close_cb(lv_event_t *e)
{
    (void)e;
    rem_kb_set_visible(false);
    if (s_rem_modal) lv_obj_add_flag(s_rem_modal, LV_OBJ_FLAG_HIDDEN);
}

static void rem_modal_backdrop_cb(lv_event_t *e)
{
    if (lv_event_get_target(e) == s_rem_modal) {
        rem_kb_set_visible(false);
        lv_obj_add_flag(s_rem_modal, LV_OBJ_FLAG_HIDDEN);
    }
}

static void rem_mode_cycle_cb(lv_event_t *e)
{
    (void)e;
    s_rem_draft_role = (remote_role_t)(((int)s_rem_draft_role + 1) % 3);
    refresh_rem_modal_draft();
}

static void rem_cap_cycle_cb(lv_event_t *e)
{
    (void)e;
    if (s_rem_draft_no_audio) {
        s_rem_draft_no_audio = false;
        s_rem_draft_prof     = REMOTE_PROF_LAN;
    } else if (s_rem_draft_prof == REMOTE_PROF_LAN) {
        s_rem_draft_prof     = REMOTE_PROF_WAN;
    } else {
        s_rem_draft_no_audio = true;
        /* Preserve the saved LAN/WAN timeout profile when selecting NO AUDIO */
        s_rem_draft_prof     = s_rem_saved_prof;
    }
    refresh_rem_modal_draft();
}

static void rem_ta_ip_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED || code == LV_EVENT_FOCUSED) {
        if (s_rem_kb && s_rem_ta_ip) {
            lv_keyboard_set_textarea(s_rem_kb, s_rem_ta_ip);
            rem_kb_set_visible(true);
        }
    } else if (code == LV_EVENT_VALUE_CHANGED) {
        refresh_rem_modal_draft();
    }
}

static void rem_kb_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_READY || code == LV_EVENT_CANCEL) {
        rem_kb_set_visible(false);
        refresh_rem_modal_draft();
    }
}

static void rem_open_wifi_cb(lv_event_t *e)
{
    (void)e;
    rem_kb_set_visible(false);
    if (s_rem_modal) lv_obj_add_flag(s_rem_modal, LV_OBJ_FLAG_HIDDEN);
    wifi_modal_open();
}

static void trim_copy_str(char *dst, size_t dst_sz, const char *src)
{
    if (!dst || dst_sz == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    while (*src == ' ' || *src == '\t' || *src == '\r' || *src == '\n') src++;
    size_t len = strlen(src);
    while (len > 0 && (src[len - 1] == ' ' || src[len - 1] == '\t' ||
                       src[len - 1] == '\r' || src[len - 1] == '\n')) {
        len--;
    }
    if (len >= dst_sz) len = dst_sz - 1U;
    memcpy(dst, src, len);
    dst[len] = '\0';
}

static void rem_modal_apply_cb(lv_event_t *e)
{
    (void)e;
    panel_cfg_t *cfg = btn_store_get_cfg();
    cfg->remote.role     = s_rem_draft_role;
    cfg->remote.profile  = s_rem_draft_prof;
    cfg->remote.no_audio = s_rem_draft_no_audio;
    if (s_rem_ta_ip) {
        char host[sizeof(cfg->remote.server_ip)];
        trim_copy_str(host, sizeof(host), lv_textarea_get_text(s_rem_ta_ip));
        if (host[0] != '\0') {
            snprintf(cfg->remote.server_ip, sizeof(cfg->remote.server_ip), "%s", host);
        }
    }
    rem_kb_set_visible(false);
    if (s_rem_modal) lv_obj_add_flag(s_rem_modal, LV_OBJ_FLAG_HIDDEN);
    if (s_remote_cfg_cb) {
        s_remote_cfg_cb();
    }
    ui_panel_reload_all();
}

static void build_remote_modal(lv_obj_t *scr)
{
    s_rem_modal = lv_obj_create(scr);
    lv_obj_set_size(s_rem_modal, 1024, 600);
    lv_obj_center(s_rem_modal);
    lv_obj_set_style_bg_color(s_rem_modal, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s_rem_modal, LV_OPA_60, 0);
    lv_obj_set_style_border_width(s_rem_modal, 0, 0);
    lv_obj_set_style_radius(s_rem_modal, 0, 0);
    lv_obj_set_style_pad_all(s_rem_modal, 0, 0);
    lv_obj_remove_flag(s_rem_modal, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_rem_modal, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_rem_modal, rem_modal_backdrop_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_flag(s_rem_modal, LV_OBJ_FLAG_HIDDEN);

    s_rem_card = lv_obj_create(s_rem_modal);
    lv_obj_set_size(s_rem_card, 620, 356);
    lv_obj_center(s_rem_card);
    lv_obj_set_style_bg_color(s_rem_card, lv_color_hex(0x161D29), 0);
    lv_obj_set_style_border_width(s_rem_card, 2, 0);
    lv_obj_set_style_border_color(s_rem_card, lv_color_hex(0x3B4A62), 0);
    lv_obj_set_style_radius(s_rem_card, 14, 0);
    lv_obj_set_style_pad_all(s_rem_card, 14, 0);
    lv_obj_remove_flag(s_rem_card, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *ttl = lv_label_create(s_rem_card);
    lv_label_set_text(ttl, LV_SYMBOL_WIFI "  REMOTE OPERATION (TCP/UDP :9911)");
    lv_obj_set_style_text_color(ttl, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(ttl, UI_FONT_18, 0);
    lv_obj_align(ttl, LV_ALIGN_TOP_MID, 0, 0);

    /* Row 1: Two centered tri-state cycle buttons (MODE | CAPABILITIES) */
    s_rem_btn_mode = lv_button_create(s_rem_card);
    lv_obj_set_size(s_rem_btn_mode, 284, 62);
    lv_obj_set_pos(s_rem_btn_mode, 4, 34);
    lv_obj_set_style_radius(s_rem_btn_mode, 10, 0);
    lv_obj_set_style_border_width(s_rem_btn_mode, 2, 0);
    lv_obj_set_style_pad_all(s_rem_btn_mode, 0, 0);
    lv_obj_add_event_cb(s_rem_btn_mode, rem_mode_cycle_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *lbl_mcap = lv_label_create(s_rem_btn_mode);
    lv_label_set_text(lbl_mcap, "MODE");
    lv_obj_set_style_text_font(lbl_mcap, UI_FONT_14, 0);
    lv_obj_set_style_text_color(lbl_mcap, lv_color_hex(0x90CAF9), 0);
    lv_obj_align(lbl_mcap, LV_ALIGN_TOP_MID, 0, 8);

    s_rem_lbl_mode_val = lv_label_create(s_rem_btn_mode);
    lv_label_set_text(s_rem_lbl_mode_val, "LOCAL");
    lv_obj_set_style_text_font(s_rem_lbl_mode_val, UI_FONT_18, 0);
    lv_obj_set_style_text_color(s_rem_lbl_mode_val, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(s_rem_lbl_mode_val, LV_ALIGN_BOTTOM_MID, 0, -8);

    s_rem_btn_cap = lv_button_create(s_rem_card);
    lv_obj_set_size(s_rem_btn_cap, 284, 62);
    lv_obj_set_pos(s_rem_btn_cap, 300, 34);
    lv_obj_set_style_radius(s_rem_btn_cap, 10, 0);
    lv_obj_set_style_border_width(s_rem_btn_cap, 2, 0);
    lv_obj_set_style_pad_all(s_rem_btn_cap, 0, 0);
    lv_obj_add_event_cb(s_rem_btn_cap, rem_cap_cycle_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *lbl_ccap = lv_label_create(s_rem_btn_cap);
    lv_label_set_text(lbl_ccap, "CAPABILITIES");
    lv_obj_set_style_text_font(lbl_ccap, UI_FONT_14, 0);
    lv_obj_set_style_text_color(lbl_ccap, lv_color_hex(0x90CAF9), 0);
    lv_obj_align(lbl_ccap, LV_ALIGN_TOP_MID, 0, 8);

    s_rem_lbl_cap_val = lv_label_create(s_rem_btn_cap);
    lv_label_set_text(s_rem_lbl_cap_val, "LAN (PCM16)");
    lv_obj_set_style_text_font(s_rem_lbl_cap_val, UI_FONT_18, 0);
    lv_obj_set_style_text_color(s_rem_lbl_cap_val, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(s_rem_lbl_cap_val, LV_ALIGN_BOTTOM_MID, 0, -8);

    /* Row 2: Editable Server Host / IP */
    lv_obj_t *lbl_srv = lv_label_create(s_rem_card);
    lv_label_set_text(lbl_srv, "Server Host/IP:");
    lv_obj_set_style_text_color(lbl_srv, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(lbl_srv, UI_FONT_14, 0);
    lv_obj_set_pos(lbl_srv, 6, 123);

    s_rem_ta_ip = lv_textarea_create(s_rem_card);
    lv_obj_set_size(s_rem_ta_ip, 456, 38);
    lv_obj_set_pos(s_rem_ta_ip, 126, 112);
    lv_textarea_set_one_line(s_rem_ta_ip, true);
    lv_textarea_set_max_length(s_rem_ta_ip, 63);
    lv_textarea_set_placeholder_text(s_rem_ta_ip, "IP or hostname (e.g. 172.16.6.179)");
    lv_obj_set_style_bg_color(s_rem_ta_ip, lv_color_hex(0x0D121A), 0);
    lv_obj_set_style_text_color(s_rem_ta_ip, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_color(s_rem_ta_ip, lv_color_hex(0x3B4A62), 0);
    lv_obj_set_style_border_color(s_rem_ta_ip, lv_color_hex(0x42A5F5), LV_STATE_FOCUSED);
    lv_obj_set_style_border_width(s_rem_ta_ip, 1, 0);
    lv_obj_set_style_radius(s_rem_ta_ip, 6, 0);
    lv_obj_set_style_text_font(s_rem_ta_ip, UI_FONT_18, 0);
    lv_obj_set_style_pad_ver(s_rem_ta_ip, 6, 0);
    lv_obj_add_event_cb(s_rem_ta_ip, rem_ta_ip_event_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(s_rem_ta_ip, rem_ta_ip_event_cb, LV_EVENT_FOCUSED, NULL);
    lv_obj_add_event_cb(s_rem_ta_ip, rem_ta_ip_event_cb, LV_EVENT_VALUE_CHANGED, NULL);

    /* Row 3: Target / Stats box (leaves space below for future settings) */
    lv_obj_t *sbox = lv_obj_create(s_rem_card);
    lv_obj_set_size(sbox, 578, 86);
    lv_obj_set_pos(sbox, 4, 162);
    lv_obj_set_style_bg_color(sbox, lv_color_hex(0x0D121A), 0);
    lv_obj_set_style_border_width(sbox, 1, 0);
    lv_obj_set_style_border_color(sbox, lv_color_hex(0x232E40), 0);
    lv_obj_set_style_radius(sbox, 8, 0);
    lv_obj_set_style_pad_all(sbox, 8, 0);
    lv_obj_remove_flag(sbox, LV_OBJ_FLAG_SCROLLABLE);

    s_rem_lbl_target = lv_label_create(sbox);
    lv_label_set_text(s_rem_lbl_target, "Host: 127.0.0.1:9911  |  Timeout: 2s");
    lv_obj_set_style_text_color(s_rem_lbl_target, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(s_rem_lbl_target, UI_FONT_14, 0);
    lv_obj_set_pos(s_rem_lbl_target, 2, 0);

    s_rem_lbl_stats1 = lv_label_create(sbox);
    lv_label_set_text(s_rem_lbl_stats1, "Link: DISABLED (Local USB)");
    lv_obj_set_style_text_color(s_rem_lbl_stats1, lv_color_hex(0xECEFF1), 0);
    lv_obj_set_style_text_font(s_rem_lbl_stats1, UI_FONT_14, 0);
    lv_obj_set_pos(s_rem_lbl_stats1, 2, 24);

    s_rem_lbl_stats2 = lv_label_create(sbox);
    lv_label_set_text(s_rem_lbl_stats2, "RTT: --  |  Loss: --  |  Jit: --");
    lv_obj_set_style_text_color(s_rem_lbl_stats2, lv_color_hex(0xCFD8DC), 0);
    lv_obj_set_style_text_font(s_rem_lbl_stats2, UI_FONT_14, 0);
    lv_obj_set_pos(s_rem_lbl_stats2, 2, 48);

    /* Bottom Row: Action buttons (WI-FI | APPLY & SAVE | CLOSE) */
    s_rem_btn_wifi_cfg = lv_button_create(s_rem_card);
    lv_obj_set_size(s_rem_btn_wifi_cfg, 186, 44);
    lv_obj_align(s_rem_btn_wifi_cfg, LV_ALIGN_BOTTOM_LEFT, 4, 0);
    lv_obj_set_style_radius(s_rem_btn_wifi_cfg, 8, 0);
    lv_obj_set_style_bg_color(s_rem_btn_wifi_cfg, lv_color_hex(0x1565C0), 0);
    lv_obj_set_style_border_width(s_rem_btn_wifi_cfg, 1, 0);
    lv_obj_set_style_border_color(s_rem_btn_wifi_cfg, lv_color_hex(0x42A5F5), 0);
    lv_obj_add_event_cb(s_rem_btn_wifi_cfg, rem_open_wifi_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lbl_wc = lv_label_create(s_rem_btn_wifi_cfg);
    lv_label_set_text(lbl_wc, LV_SYMBOL_WIFI " WI-FI");
    lv_obj_set_style_text_color(lbl_wc, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(lbl_wc, UI_FONT_18, 0);
    lv_obj_center(lbl_wc);
    if (!s_net_ops_set) {
        lv_obj_add_flag(s_rem_btn_wifi_cfg, LV_OBJ_FLAG_HIDDEN);
    }

    lv_obj_t *btn_ap = lv_button_create(s_rem_card);
    lv_obj_set_size(btn_ap, 186, 44);
    lv_obj_align(btn_ap, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_radius(btn_ap, 8, 0);
    lv_obj_set_style_bg_color(btn_ap, lv_color_hex(0x00C853), 0);
    lv_obj_add_event_cb(btn_ap, rem_modal_apply_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lbl_ap = lv_label_create(btn_ap);
    lv_label_set_text(lbl_ap, "APPLY & SAVE");
    lv_obj_set_style_text_color(lbl_ap, lv_color_hex(0x081C0F), 0);
    lv_obj_set_style_text_font(lbl_ap, UI_FONT_18, 0);
    lv_obj_center(lbl_ap);

    lv_obj_t *btn_cl = lv_button_create(s_rem_card);
    lv_obj_set_size(btn_cl, 186, 44);
    lv_obj_align(btn_cl, LV_ALIGN_BOTTOM_RIGHT, -4, 0);
    lv_obj_set_style_radius(btn_cl, 8, 0);
    lv_obj_set_style_bg_color(btn_cl, lv_color_hex(0x263238), 0);
    lv_obj_set_style_border_width(btn_cl, 1, 0);
    lv_obj_set_style_border_color(btn_cl, lv_color_hex(0x546E7A), 0);
    lv_obj_add_event_cb(btn_cl, rem_modal_close_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lbl_cl = lv_label_create(btn_cl);
    lv_label_set_text(lbl_cl, "CLOSE");
    lv_obj_set_style_text_color(lbl_cl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(lbl_cl, UI_FONT_18, 0);
    lv_obj_center(lbl_cl);

    /* Docked on-screen keyboard for Server Host/IP editing */
    s_rem_kb = lv_keyboard_create(s_rem_modal);
    lv_obj_set_size(s_rem_kb, 1004, 224);
    lv_obj_align(s_rem_kb, LV_ALIGN_BOTTOM_MID, 0, -4);
    lv_obj_add_event_cb(s_rem_kb, rem_kb_event_cb, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(s_rem_kb, rem_kb_event_cb, LV_EVENT_CANCEL, NULL);
    lv_obj_add_flag(s_rem_kb, LV_OBJ_FLAG_HIDDEN);
}

/* --- Embedded Network & Wi-Fi Configuration Modal --- */
static void wifi_kb_set_visible(bool show)
{
    if (!s_wifi_kb) return;
    if (show) {
        lv_obj_remove_flag(s_wifi_kb, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_wifi_kb);
    } else {
        lv_obj_add_flag(s_wifi_kb, LV_OBJ_FLAG_HIDDEN);
    }
}

static void wifi_ap_item_click_cb(lv_event_t *e)
{
    const char *ssid = (const char *)lv_event_get_user_data(e);
    if (ssid && s_wifi_ta_ssid) {
        lv_textarea_set_text(s_wifi_ta_ssid, ssid);
        if (s_wifi_ta_pass && s_wifi_kb) {
            lv_keyboard_set_textarea(s_wifi_kb, s_wifi_ta_pass);
            wifi_kb_set_visible(true);
        }
    }
}

static ui_wifi_ap_t s_wifi_ap_cache[UI_WIFI_SCAN_MAX];

static void wifi_populate_ap_list(void)
{
    if (!s_wifi_ap_list) return;
    lv_obj_clean(s_wifi_ap_list);

    int cnt = 0;
    if (s_net_ops_set && s_net_ops.get_scan_results) {
        cnt = s_net_ops.get_scan_results(s_wifi_ap_cache, UI_WIFI_SCAN_MAX, s_net_ops.ctx);
    }
    if (cnt <= 0) {
        lv_obj_t *empty = lv_label_create(s_wifi_ap_list);
        lv_label_set_text(empty, s_net_state.wifi_scanning ? "Scanning nearby networks..."
                                 : (s_net_state.wifi_enabled ? "Tap SCAN to list Wi-Fi APs"
                                                             : "Turn Wi-Fi ON to scan"));
        lv_obj_set_style_text_color(empty, lv_color_hex(0x78909C), 0);
        lv_obj_set_style_text_font(empty, UI_FONT_14, 0);
        return;
    }

    for (int i = 0; i < cnt && i < UI_WIFI_SCAN_MAX; i++) {
        lv_obj_t *row = lv_button_create(s_wifi_ap_list);
        lv_obj_set_size(row, 412, 36);
        lv_obj_set_style_radius(row, 6, 0);
        lv_obj_set_style_bg_color(row, lv_color_hex(0x1B2434), 0);
        lv_obj_set_style_bg_color(row, lv_color_hex(0x283852), LV_STATE_PRESSED);
        lv_obj_set_style_border_width(row, 1, 0);
        lv_obj_set_style_border_color(row, lv_color_hex(0x2B374B), 0);
        lv_obj_set_style_pad_hor(row, 10, 0);
        lv_obj_add_event_cb(row, wifi_ap_item_click_cb, LV_EVENT_CLICKED, s_wifi_ap_cache[i].ssid);

        lv_obj_t *ls = lv_label_create(row);
        lv_label_set_text(ls, s_wifi_ap_cache[i].ssid);
        lv_obj_set_style_text_color(ls, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_text_font(ls, UI_FONT_14, 0);
        lv_obj_align(ls, LV_ALIGN_LEFT_MID, 0, 0);

        lv_obj_t *lr = lv_label_create(row);
        lv_label_set_text_fmt(lr, "%s%d dBm",
                              s_wifi_ap_cache[i].secure ? "* " : "",
                              (int)s_wifi_ap_cache[i].rssi);
        lv_obj_set_style_text_color(lr,
            lv_color_hex((s_wifi_ap_cache[i].rssi >= -65) ? 0x00E676 :
                         ((s_wifi_ap_cache[i].rssi >= -78) ? 0xFFD54F : 0xFF7043)), 0);
        lv_obj_set_style_text_font(lr, UI_FONT_14, 0);
        lv_obj_align(lr, LV_ALIGN_RIGHT_MID, 0, 0);
    }
}

static void wifi_modal_refresh_ui(void)
{
    if (!s_wifi_modal) return;
    if (s_wifi_lbl_eth) {
        if (s_net_state.eth_has_ip && s_net_state.eth_ip[0]) {
            lv_label_set_text_fmt(s_wifi_lbl_eth, "ETH: %s", s_net_state.eth_ip);
            lv_obj_set_style_text_color(s_wifi_lbl_eth, lv_color_hex(0x00E676), 0);
        } else if (s_net_state.eth_link_up) {
            lv_label_set_text(s_wifi_lbl_eth, "ETH: LINK UP (DHCP...)");
            lv_obj_set_style_text_color(s_wifi_lbl_eth, lv_color_hex(0xFFD54F), 0);
        } else {
            lv_label_set_text(s_wifi_lbl_eth, "ETH: UNPLUGGED");
            lv_obj_set_style_text_color(s_wifi_lbl_eth, lv_color_hex(0x78909C), 0);
        }
    }
    if (s_wifi_sw_en) {
        s_wifi_ui_syncing = true;
        if (s_net_state.wifi_enabled) lv_obj_add_state(s_wifi_sw_en, LV_STATE_CHECKED);
        else                          lv_obj_remove_state(s_wifi_sw_en, LV_STATE_CHECKED);
        s_wifi_ui_syncing = false;
    }
    if (s_wifi_lbl_status) {
        if (!s_net_state.wifi_enabled) {
            lv_label_set_text(s_wifi_lbl_status, "Wi-Fi: DISABLED (Radio Off)");
            lv_obj_set_style_text_color(s_wifi_lbl_status, lv_color_hex(0x90A4AE), 0);
        } else if (s_net_state.wifi_connected && s_net_state.wifi_ip[0]) {
            lv_label_set_text_fmt(s_wifi_lbl_status, "Wi-Fi: %s (%s) %d dBm",
                                  s_net_state.wifi_ssid, s_net_state.wifi_ip,
                                  (int)s_net_state.wifi_rssi);
            lv_obj_set_style_text_color(s_wifi_lbl_status, lv_color_hex(0x00E676), 0);
        } else if (s_net_state.wifi_status[0]) {
            lv_label_set_text_fmt(s_wifi_lbl_status, "Wi-Fi: %s", s_net_state.wifi_status);
            lv_obj_set_style_text_color(s_wifi_lbl_status, lv_color_hex(0xFFD54F), 0);
        } else {
            lv_label_set_text(s_wifi_lbl_status, "Wi-Fi: IDLE");
            lv_obj_set_style_text_color(s_wifi_lbl_status, lv_color_hex(0x90CAF9), 0);
        }
    }
    if (s_wifi_btn_scan) {
        if (!s_net_state.wifi_enabled || s_net_state.wifi_scanning) {
            lv_obj_add_state(s_wifi_btn_scan, LV_STATE_DISABLED);
            lv_obj_set_style_opa(s_wifi_btn_scan, LV_OPA_50, 0);
        } else {
            lv_obj_remove_state(s_wifi_btn_scan, LV_STATE_DISABLED);
            lv_obj_set_style_opa(s_wifi_btn_scan, LV_OPA_COVER, 0);
        }
    }
    wifi_populate_ap_list();
}

static void wifi_modal_open(void)
{
    if (!s_wifi_modal) return;
    if (s_net_ops_set && s_net_ops.get_saved_creds && s_wifi_ta_ssid && s_wifi_ta_pass) {
        char ssid[33] = "";
        char pass[65] = "";
        s_net_ops.get_saved_creds(ssid, sizeof(ssid), pass, sizeof(pass), s_net_ops.ctx);
        lv_textarea_set_text(s_wifi_ta_ssid, ssid);
        lv_textarea_set_text(s_wifi_ta_pass, pass);
    }
    s_wifi_pass_shown = false;
    if (s_wifi_ta_pass) lv_textarea_set_password_mode(s_wifi_ta_pass, true);
    if (s_wifi_lbl_show) lv_label_set_text(s_wifi_lbl_show, "SHOW");
    wifi_kb_set_visible(false);
    wifi_modal_refresh_ui();
    lv_obj_remove_flag(s_wifi_modal, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_wifi_modal);
}

static void wifi_modal_close_cb(lv_event_t *e)
{
    (void)e;
    wifi_kb_set_visible(false);
    if (s_wifi_modal) lv_obj_add_flag(s_wifi_modal, LV_OBJ_FLAG_HIDDEN);
}

static void wifi_modal_back_to_rem_cb(lv_event_t *e)
{
    (void)e;
    wifi_kb_set_visible(false);
    if (s_wifi_modal) lv_obj_add_flag(s_wifi_modal, LV_OBJ_FLAG_HIDDEN);
    if (s_rem_modal) {
        lv_obj_remove_flag(s_rem_modal, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_rem_modal);
    }
}

static void wifi_modal_backdrop_cb(lv_event_t *e)
{
    if (lv_event_get_target(e) == s_wifi_modal) {
        wifi_kb_set_visible(false);
        lv_obj_add_flag(s_wifi_modal, LV_OBJ_FLAG_HIDDEN);
    }
}

static void wifi_switch_cb(lv_event_t *e)
{
    if (s_wifi_ui_syncing) return;
    lv_obj_t *sw = lv_event_get_target(e);
    bool en = lv_obj_has_state(sw, LV_STATE_CHECKED);
    if (s_net_ops_set && s_net_ops.set_wifi_enabled) {
        s_net_ops.set_wifi_enabled(en, s_net_ops.ctx);
    }
}

static void wifi_scan_btn_cb(lv_event_t *e)
{
    (void)e;
    if (s_net_ops_set && s_net_ops.start_scan) {
        s_net_ops.start_scan(s_net_ops.ctx);
    }
}

static void wifi_ta_focus_cb(lv_event_t *e)
{
    lv_obj_t *ta = lv_event_get_target(e);
    if (s_wifi_kb && ta) {
        lv_keyboard_set_textarea(s_wifi_kb, ta);
        wifi_kb_set_visible(true);
    }
}

static void wifi_kb_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_READY || code == LV_EVENT_CANCEL) {
        wifi_kb_set_visible(false);
    }
}

static void wifi_show_pass_cb(lv_event_t *e)
{
    (void)e;
    s_wifi_pass_shown = !s_wifi_pass_shown;
    if (s_wifi_ta_pass) lv_textarea_set_password_mode(s_wifi_ta_pass, !s_wifi_pass_shown);
    if (s_wifi_lbl_show) lv_label_set_text(s_wifi_lbl_show, s_wifi_pass_shown ? "HIDE" : "SHOW");
}

static void wifi_connect_btn_cb(lv_event_t *e)
{
    (void)e;
    wifi_kb_set_visible(false);
    if (!s_net_ops_set || !s_net_ops.connect_wifi || !s_wifi_ta_ssid || !s_wifi_ta_pass) return;
    char ssid[33];
    trim_copy_str(ssid, sizeof(ssid), lv_textarea_get_text(s_wifi_ta_ssid));
    if (ssid[0] == '\0') return;
    const char *pass = lv_textarea_get_text(s_wifi_ta_pass);
    s_net_ops.connect_wifi(ssid, pass ? pass : "", s_net_ops.ctx);
}

static void build_wifi_modal(lv_obj_t *scr)
{
    s_wifi_modal = lv_obj_create(scr);
    lv_obj_set_size(s_wifi_modal, 1024, 600);
    lv_obj_center(s_wifi_modal);
    lv_obj_set_style_bg_color(s_wifi_modal, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s_wifi_modal, LV_OPA_70, 0);
    lv_obj_set_style_border_width(s_wifi_modal, 0, 0);
    lv_obj_set_style_radius(s_wifi_modal, 0, 0);
    lv_obj_set_style_pad_all(s_wifi_modal, 0, 0);
    lv_obj_remove_flag(s_wifi_modal, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_wifi_modal, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_wifi_modal, wifi_modal_backdrop_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_flag(s_wifi_modal, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *card = lv_obj_create(s_wifi_modal);
    lv_obj_set_size(card, 980, 352);
    lv_obj_align(card, LV_ALIGN_TOP_MID, 0, 8);
    lv_obj_set_style_bg_color(card, lv_color_hex(0x161D29), 0);
    lv_obj_set_style_border_width(card, 2, 0);
    lv_obj_set_style_border_color(card, lv_color_hex(0x3B4A62), 0);
    lv_obj_set_style_radius(card, 14, 0);
    lv_obj_set_style_pad_all(card, 14, 0);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);

    /* Top bar: Title + Ethernet status + Wi-Fi flip switch + Close */
    lv_obj_t *ttl = lv_label_create(card);
    lv_label_set_text(ttl, LV_SYMBOL_WIFI "  NETWORK & WI-FI");
    lv_obj_set_style_text_color(ttl, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(ttl, UI_FONT_18, 0);
    lv_obj_set_pos(ttl, 4, 6);

    s_wifi_lbl_eth = lv_label_create(card);
    lv_label_set_text(s_wifi_lbl_eth, "ETH: UNPLUGGED");
    lv_obj_set_style_text_color(s_wifi_lbl_eth, lv_color_hex(0x78909C), 0);
    lv_obj_set_style_text_font(s_wifi_lbl_eth, UI_FONT_14, 0);
    lv_obj_set_pos(s_wifi_lbl_eth, 250, 8);

    lv_obj_t *lbl_sw = lv_label_create(card);
    lv_label_set_text(lbl_sw, "WI-FI RADIO");
    lv_obj_set_style_text_color(lbl_sw, lv_color_hex(0xCFD8DC), 0);
    lv_obj_set_style_text_font(lbl_sw, UI_FONT_14, 0);
    lv_obj_align(lbl_sw, LV_ALIGN_TOP_RIGHT, -190, 8);

    s_wifi_sw_en = lv_switch_create(card);
    lv_obj_set_size(s_wifi_sw_en, 62, 32);
    lv_obj_align(s_wifi_sw_en, LV_ALIGN_TOP_RIGHT, -114, 0);
    lv_obj_set_style_bg_color(s_wifi_sw_en, lv_color_hex(0x2B3547), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_wifi_sw_en, lv_color_hex(0x00C853), LV_PART_INDICATOR | LV_STATE_CHECKED);
    lv_obj_add_event_cb(s_wifi_sw_en, wifi_switch_cb, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t *btn_x = lv_button_create(card);
    lv_obj_set_size(btn_x, 96, 34);
    lv_obj_align(btn_x, LV_ALIGN_TOP_RIGHT, -2, 0);
    lv_obj_set_style_bg_color(btn_x, lv_color_hex(0x263238), 0);
    lv_obj_set_style_border_width(btn_x, 1, 0);
    lv_obj_set_style_border_color(btn_x, lv_color_hex(0x546E7A), 0);
    lv_obj_set_style_radius(btn_x, 8, 0);
    lv_obj_add_event_cb(btn_x, wifi_modal_close_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lx = lv_label_create(btn_x);
    lv_label_set_text(lx, LV_SYMBOL_CLOSE " CLOSE");
    lv_obj_set_style_text_color(lx, lv_color_hex(0xCFD8DC), 0);
    lv_obj_set_style_text_font(lx, UI_FONT_14, 0);
    lv_obj_center(lx);

    /* Left column: Wi-Fi status + Scan button + Scrollable AP list */
    s_wifi_lbl_status = lv_label_create(card);
    lv_label_set_text(s_wifi_lbl_status, "Wi-Fi: DISABLED (Radio Off)");
    lv_obj_set_style_text_color(s_wifi_lbl_status, lv_color_hex(0x90A4AE), 0);
    lv_obj_set_style_text_font(s_wifi_lbl_status, UI_FONT_14, 0);
    lv_obj_set_pos(s_wifi_lbl_status, 4, 46);

    lv_obj_t *lbl_aps = lv_label_create(card);
    lv_label_set_text(lbl_aps, "NEARBY NETWORKS");
    lv_obj_set_style_text_color(lbl_aps, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(lbl_aps, UI_FONT_14, 0);
    lv_obj_set_pos(lbl_aps, 4, 78);

    s_wifi_btn_scan = lv_button_create(card);
    lv_obj_set_size(s_wifi_btn_scan, 108, 32);
    lv_obj_set_pos(s_wifi_btn_scan, 336, 70);
    lv_obj_set_style_radius(s_wifi_btn_scan, 6, 0);
    lv_obj_set_style_bg_color(s_wifi_btn_scan, lv_color_hex(0x1E88E5), 0);
    lv_obj_add_event_cb(s_wifi_btn_scan, wifi_scan_btn_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lsc = lv_label_create(s_wifi_btn_scan);
    lv_label_set_text(lsc, LV_SYMBOL_REFRESH " SCAN");
    lv_obj_set_style_text_color(lsc, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(lsc, UI_FONT_14, 0);
    lv_obj_center(lsc);

    s_wifi_ap_list = lv_obj_create(card);
    lv_obj_set_size(s_wifi_ap_list, 440, 210);
    lv_obj_set_pos(s_wifi_ap_list, 4, 108);
    lv_obj_set_style_bg_color(s_wifi_ap_list, lv_color_hex(0x0D121A), 0);
    lv_obj_set_style_border_width(s_wifi_ap_list, 1, 0);
    lv_obj_set_style_border_color(s_wifi_ap_list, lv_color_hex(0x232E40), 0);
    lv_obj_set_style_radius(s_wifi_ap_list, 8, 0);
    lv_obj_set_style_pad_all(s_wifi_ap_list, 8, 0);
    lv_obj_set_style_pad_row(s_wifi_ap_list, 6, 0);
    lv_obj_set_flex_flow(s_wifi_ap_list, LV_FLEX_FLOW_COLUMN);

    /* Right column: SSID + Password inputs + Connect / Back buttons */
    lv_obj_t *lbl_ssid = lv_label_create(card);
    lv_label_set_text(lbl_ssid, "SSID (Network Name)");
    lv_obj_set_style_text_color(lbl_ssid, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(lbl_ssid, UI_FONT_14, 0);
    lv_obj_set_pos(lbl_ssid, 466, 74);

    s_wifi_ta_ssid = lv_textarea_create(card);
    lv_obj_set_size(s_wifi_ta_ssid, 480, 42);
    lv_obj_set_pos(s_wifi_ta_ssid, 466, 98);
    lv_textarea_set_one_line(s_wifi_ta_ssid, true);
    lv_textarea_set_max_length(s_wifi_ta_ssid, 32);
    lv_textarea_set_placeholder_text(s_wifi_ta_ssid, "Tap network on left or enter SSID");
    lv_obj_set_style_bg_color(s_wifi_ta_ssid, lv_color_hex(0x0D121A), 0);
    lv_obj_set_style_text_color(s_wifi_ta_ssid, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_color(s_wifi_ta_ssid, lv_color_hex(0x3B4A62), 0);
    lv_obj_set_style_border_color(s_wifi_ta_ssid, lv_color_hex(0x42A5F5), LV_STATE_FOCUSED);
    lv_obj_set_style_border_width(s_wifi_ta_ssid, 1, 0);
    lv_obj_set_style_radius(s_wifi_ta_ssid, 6, 0);
    lv_obj_set_style_text_font(s_wifi_ta_ssid, UI_FONT_18, 0);
    lv_obj_set_style_pad_ver(s_wifi_ta_ssid, 8, 0);
    lv_obj_add_event_cb(s_wifi_ta_ssid, wifi_ta_focus_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(s_wifi_ta_ssid, wifi_ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    lv_obj_t *lbl_pw = lv_label_create(card);
    lv_label_set_text(lbl_pw, "Password (leave blank for Open AP)");
    lv_obj_set_style_text_color(lbl_pw, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(lbl_pw, UI_FONT_14, 0);
    lv_obj_set_pos(lbl_pw, 466, 152);

    s_wifi_ta_pass = lv_textarea_create(card);
    lv_obj_set_size(s_wifi_ta_pass, 396, 42);
    lv_obj_set_pos(s_wifi_ta_pass, 466, 176);
    lv_textarea_set_one_line(s_wifi_ta_pass, true);
    lv_textarea_set_password_mode(s_wifi_ta_pass, true);
    lv_textarea_set_max_length(s_wifi_ta_pass, 63);
    lv_textarea_set_placeholder_text(s_wifi_ta_pass, "Wi-Fi Password");
    lv_obj_set_style_bg_color(s_wifi_ta_pass, lv_color_hex(0x0D121A), 0);
    lv_obj_set_style_text_color(s_wifi_ta_pass, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_color(s_wifi_ta_pass, lv_color_hex(0x3B4A62), 0);
    lv_obj_set_style_border_color(s_wifi_ta_pass, lv_color_hex(0x42A5F5), LV_STATE_FOCUSED);
    lv_obj_set_style_border_width(s_wifi_ta_pass, 1, 0);
    lv_obj_set_style_radius(s_wifi_ta_pass, 6, 0);
    lv_obj_set_style_text_font(s_wifi_ta_pass, UI_FONT_18, 0);
    lv_obj_set_style_pad_ver(s_wifi_ta_pass, 8, 0);
    lv_obj_add_event_cb(s_wifi_ta_pass, wifi_ta_focus_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(s_wifi_ta_pass, wifi_ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    lv_obj_t *btn_show = lv_button_create(card);
    lv_obj_set_size(btn_show, 74, 42);
    lv_obj_set_pos(btn_show, 872, 176);
    lv_obj_set_style_radius(btn_show, 6, 0);
    lv_obj_set_style_bg_color(btn_show, lv_color_hex(0x263238), 0);
    lv_obj_set_style_border_width(btn_show, 1, 0);
    lv_obj_set_style_border_color(btn_show, lv_color_hex(0x546E7A), 0);
    lv_obj_add_event_cb(btn_show, wifi_show_pass_cb, LV_EVENT_CLICKED, NULL);
    s_wifi_lbl_show = lv_label_create(btn_show);
    lv_label_set_text(s_wifi_lbl_show, "SHOW");
    lv_obj_set_style_text_color(s_wifi_lbl_show, lv_color_hex(0xCFD8DC), 0);
    lv_obj_set_style_text_font(s_wifi_lbl_show, UI_FONT_14, 0);
    lv_obj_center(s_wifi_lbl_show);

    lv_obj_t *btn_conn = lv_button_create(card);
    lv_obj_set_size(btn_conn, 232, 48);
    lv_obj_set_pos(btn_conn, 466, 268);
    lv_obj_set_style_radius(btn_conn, 8, 0);
    lv_obj_set_style_bg_color(btn_conn, lv_color_hex(0x00C853), 0);
    lv_obj_add_event_cb(btn_conn, wifi_connect_btn_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lco = lv_label_create(btn_conn);
    lv_label_set_text(lco, "CONNECT & SAVE");
    lv_obj_set_style_text_color(lco, lv_color_hex(0x081C0F), 0);
    lv_obj_set_style_text_font(lco, UI_FONT_18, 0);
    lv_obj_center(lco);

    lv_obj_t *btn_bk = lv_button_create(card);
    lv_obj_set_size(btn_bk, 232, 48);
    lv_obj_set_pos(btn_bk, 714, 268);
    lv_obj_set_style_radius(btn_bk, 8, 0);
    lv_obj_set_style_bg_color(btn_bk, lv_color_hex(0x263238), 0);
    lv_obj_set_style_border_width(btn_bk, 1, 0);
    lv_obj_set_style_border_color(btn_bk, lv_color_hex(0x546E7A), 0);
    lv_obj_add_event_cb(btn_bk, wifi_modal_back_to_rem_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lbk = lv_label_create(btn_bk);
    lv_label_set_text(lbk, "BACK TO REMOTE");
    lv_obj_set_style_text_color(lbk, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(lbk, UI_FONT_18, 0);
    lv_obj_center(lbk);

    /* Docked full-width QWERTY keyboard */
    s_wifi_kb = lv_keyboard_create(s_wifi_modal);
    lv_obj_set_size(s_wifi_kb, 1004, 228);
    lv_obj_align(s_wifi_kb, LV_ALIGN_BOTTOM_MID, 0, -4);
    lv_obj_add_event_cb(s_wifi_kb, wifi_kb_event_cb, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(s_wifi_kb, wifi_kb_event_cb, LV_EVENT_CANCEL, NULL);
    lv_obj_add_flag(s_wifi_kb, LV_OBJ_FLAG_HIDDEN);
}

void ui_panel_set_net_ops(const ui_net_ops_t *ops)
{
    if (ops) {
        s_net_ops = *ops;
        s_net_ops_set = true;
    } else {
        memset(&s_net_ops, 0, sizeof(s_net_ops));
        s_net_ops_set = false;
    }
    if (s_rem_btn_wifi_cfg) {
        if (s_net_ops_set) lv_obj_remove_flag(s_rem_btn_wifi_cfg, LV_OBJ_FLAG_HIDDEN);
        else               lv_obj_add_flag(s_rem_btn_wifi_cfg, LV_OBJ_FLAG_HIDDEN);
    }
}

void ui_panel_update_net_state(const ui_net_state_t *st)
{
    if (!st) return;
    s_net_state = *st;
    if (s_wifi_modal && !lv_obj_has_flag(s_wifi_modal, LV_OBJ_FLAG_HIDDEN)) {
        wifi_modal_refresh_ui();
    }
}


static void clar_stop_repeat(void)
{
    s_clar_step_dir = 0;
    if (s_clar_rep_timer) {
        lv_timer_pause(s_clar_rep_timer);
    }
}

static void clar_send_step(int8_t dir)
{
    if (dir == 0 || s_rig_locked_offline) return;
    const char *cmd = (dir > 0) ? "RU0010;IF;" : "RD0010;IF;";
    if (s_tx_cb) s_tx_cb(cmd);
    else cat_engine_send_cmd(cmd);
}

static void clar_rep_timer_cb(lv_timer_t *t)
{
    (void)t;
    if (s_clar_step_dir == 0 || !s_clar_modal || lv_obj_has_flag(s_clar_modal, LV_OBJ_FLAG_HIDDEN)) {
        clar_stop_repeat();
        return;
    }
    clar_send_step(s_clar_step_dir);
}

static void refresh_clar_modal(const cat_rig_state_t *st)
{
    if (!st) return;
    if (s_clar_lbl_val) {
        lv_label_set_text_fmt(s_clar_lbl_val, "%+d Hz", (int)st->clar_offset_hz);
        lv_obj_set_style_text_color(s_clar_lbl_val,
            lv_color_hex(st->clar_rx_on ? 0xFFB300 : 0x90A4AE), 0);
    }
    if (s_clar_btn_toggle && s_clar_lbl_toggle) {
        if (st->clar_rx_on) {
            lv_obj_set_style_bg_color(s_clar_btn_toggle, lv_color_hex(0x0B291B), 0);
            lv_obj_set_style_border_color(s_clar_btn_toggle, lv_color_hex(0x00E676), 0);
            lv_obj_set_style_border_width(s_clar_btn_toggle, 2, 0);
            lv_obj_set_style_text_color(s_clar_lbl_toggle, lv_color_hex(0x00E676), 0);
            lv_label_set_text(s_clar_lbl_toggle, "CLAR: ON");
        } else {
            lv_obj_set_style_bg_color(s_clar_btn_toggle, lv_color_hex(0x1B2333), 0);
            lv_obj_set_style_border_color(s_clar_btn_toggle, lv_color_hex(0x455A64), 0);
            lv_obj_set_style_border_width(s_clar_btn_toggle, 1, 0);
            lv_obj_set_style_text_color(s_clar_lbl_toggle, lv_color_hex(0xCFD8DC), 0);
            lv_label_set_text(s_clar_lbl_toggle, "CLAR: OFF");
        }
    }
}

static void clar_modal_close_cb(lv_event_t *e)
{
    (void)e;
    clar_stop_repeat();
    if (s_clar_modal) lv_obj_add_flag(s_clar_modal, LV_OBJ_FLAG_HIDDEN);
}

static void clar_modal_backdrop_cb(lv_event_t *e)
{
    if (lv_event_get_target(e) == s_clar_modal) {
        clar_stop_repeat();
        lv_obj_add_flag(s_clar_modal, LV_OBJ_FLAG_HIDDEN);
    }
}

static void vfo_clar_long_press_cb(lv_event_t *e)
{
    (void)e;
    if (s_rig_locked_offline || s_in_tx_view || s_in_swr_alarm || !s_clar_modal) return;
    refresh_clar_modal(cat_engine_get_state());
    lv_obj_remove_flag(s_clar_modal, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_clar_modal);
}

static void clar_step_btn_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    int8_t dir = (int8_t)(intptr_t)lv_event_get_user_data(e);
    if (code == LV_EVENT_PRESSED) {
        s_clar_step_dir = dir;
        clar_send_step(dir);
        if (!s_clar_rep_timer) {
            s_clar_rep_timer = lv_timer_create(clar_rep_timer_cb, 250U, NULL);
        } else {
            lv_timer_reset(s_clar_rep_timer);
            lv_timer_resume(s_clar_rep_timer);
        }
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        clar_stop_repeat();
    }
}

static void clar_toggle_btn_cb(lv_event_t *e)
{
    (void)e;
    if (s_rig_locked_offline) return;
    const cat_rig_state_t *st = cat_engine_get_state();
    const char *cmd = (st && st->clar_rx_on) ? "RT0;IF;" : "RT1;IF;";
    if (s_tx_cb) s_tx_cb(cmd);
    else cat_engine_send_cmd(cmd);
}

static void clar_clear_btn_cb(lv_event_t *e)
{
    (void)e;
    if (s_rig_locked_offline) return;
    const char *cmd = "RC;IF;";
    if (s_tx_cb) s_tx_cb(cmd);
    else cat_engine_send_cmd(cmd);
}

static void build_clar_modal(lv_obj_t *scr)
{
    s_clar_modal = lv_obj_create(scr);
    lv_obj_set_size(s_clar_modal, 1024, 600);
    lv_obj_center(s_clar_modal);
    lv_obj_set_style_bg_opa(s_clar_modal, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_clar_modal, 0, 0);
    lv_obj_set_style_radius(s_clar_modal, 0, 0);
    lv_obj_set_style_pad_all(s_clar_modal, 0, 0);
    lv_obj_remove_flag(s_clar_modal, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_clar_modal, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_clar_modal, clar_modal_backdrop_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_flag(s_clar_modal, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *card = lv_obj_create(s_clar_modal);
    lv_obj_set_size(card, 440, 250);
    lv_obj_center(card);
    lv_obj_set_style_bg_color(card, lv_color_hex(0x161D29), 0);
    lv_obj_set_style_bg_opa(card, LV_OPA_90, 0);
    lv_obj_set_style_border_width(card, 2, 0);
    lv_obj_set_style_border_color(card, lv_color_hex(0x3B4A62), 0);
    lv_obj_set_style_radius(card, 14, 0);
    lv_obj_set_style_pad_all(card, 16, 0);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *ttl = lv_label_create(card);
    lv_label_set_text(ttl, "RX CLARIFIER (CLAR)");
    lv_obj_set_style_text_color(ttl, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(ttl, UI_FONT_18, 0);
    lv_obj_align(ttl, LV_ALIGN_TOP_LEFT, 4, 4);

    lv_obj_t *btn_x = lv_button_create(card);
    lv_obj_set_size(btn_x, 34, 34);
    lv_obj_align(btn_x, LV_ALIGN_TOP_RIGHT, 0, -2);
    lv_obj_set_style_radius(btn_x, 17, 0);
    lv_obj_set_style_bg_color(btn_x, lv_color_hex(0x263238), 0);
    lv_obj_set_style_border_width(btn_x, 1, 0);
    lv_obj_set_style_border_color(btn_x, lv_color_hex(0x546E7A), 0);
    lv_obj_set_style_pad_all(btn_x, 0, 0);
    lv_obj_add_event_cb(btn_x, clar_modal_close_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *lbl_x = lv_label_create(btn_x);
    lv_label_set_text(lbl_x, LV_SYMBOL_CLOSE);
    lv_obj_set_style_text_color(lbl_x, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(lbl_x, UI_FONT_14, 0);
    lv_obj_center(lbl_x);

    /* Center row: Round (-) button, live offset readout, Round (+) button */
    lv_obj_t *btn_dn = lv_button_create(card);
    lv_obj_set_size(btn_dn, 68, 68);
    lv_obj_align(btn_dn, LV_ALIGN_LEFT_MID, 14, -4);
    lv_obj_set_style_radius(btn_dn, 34, 0);
    lv_obj_set_style_bg_color(btn_dn, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_bg_color(btn_dn, lv_color_hex(0x334155), LV_STATE_PRESSED);
    lv_obj_set_style_border_width(btn_dn, 2, 0);
    lv_obj_set_style_border_color(btn_dn, lv_color_hex(0x42A5F5), 0);
    lv_obj_add_event_cb(btn_dn, clar_step_btn_cb, LV_EVENT_PRESSED, (void *)(intptr_t)-1);
    lv_obj_add_event_cb(btn_dn, clar_step_btn_cb, LV_EVENT_RELEASED, (void *)(intptr_t)-1);
    lv_obj_add_event_cb(btn_dn, clar_step_btn_cb, LV_EVENT_PRESS_LOST, (void *)(intptr_t)-1);

    lv_obj_t *lbl_dn = lv_label_create(btn_dn);
    lv_label_set_text(lbl_dn, "-");
    lv_obj_set_style_text_color(lbl_dn, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(lbl_dn, UI_FONT_36, 0);
    lv_obj_center(lbl_dn);

    s_clar_lbl_val = lv_label_create(card);
    lv_label_set_text(s_clar_lbl_val, "+0 Hz");
    lv_obj_set_style_text_color(s_clar_lbl_val, lv_color_hex(0x90A4AE), 0);
    lv_obj_set_style_text_font(s_clar_lbl_val, UI_FONT_36, 0);
    lv_obj_align(s_clar_lbl_val, LV_ALIGN_CENTER, 0, -4);

    lv_obj_t *btn_up = lv_button_create(card);
    lv_obj_set_size(btn_up, 68, 68);
    lv_obj_align(btn_up, LV_ALIGN_RIGHT_MID, -14, -4);
    lv_obj_set_style_radius(btn_up, 34, 0);
    lv_obj_set_style_bg_color(btn_up, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_bg_color(btn_up, lv_color_hex(0x334155), LV_STATE_PRESSED);
    lv_obj_set_style_border_width(btn_up, 2, 0);
    lv_obj_set_style_border_color(btn_up, lv_color_hex(0x42A5F5), 0);
    lv_obj_add_event_cb(btn_up, clar_step_btn_cb, LV_EVENT_PRESSED, (void *)(intptr_t)1);
    lv_obj_add_event_cb(btn_up, clar_step_btn_cb, LV_EVENT_RELEASED, (void *)(intptr_t)1);
    lv_obj_add_event_cb(btn_up, clar_step_btn_cb, LV_EVENT_PRESS_LOST, (void *)(intptr_t)1);

    lv_obj_t *lbl_up = lv_label_create(btn_up);
    lv_label_set_text(lbl_up, "+");
    lv_obj_set_style_text_color(lbl_up, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(lbl_up, UI_FONT_36, 0);
    lv_obj_center(lbl_up);

    /* Bottom row: CLAR ON/OFF toggle + CLEAR */
    s_clar_btn_toggle = lv_button_create(card);
    lv_obj_set_size(s_clar_btn_toggle, 184, 46);
    lv_obj_align(s_clar_btn_toggle, LV_ALIGN_BOTTOM_LEFT, 4, 0);
    lv_obj_set_style_radius(s_clar_btn_toggle, 8, 0);
    lv_obj_set_style_bg_color(s_clar_btn_toggle, lv_color_hex(0x1B2333), 0);
    lv_obj_set_style_border_width(s_clar_btn_toggle, 1, 0);
    lv_obj_set_style_border_color(s_clar_btn_toggle, lv_color_hex(0x455A64), 0);
    lv_obj_add_event_cb(s_clar_btn_toggle, clar_toggle_btn_cb, LV_EVENT_CLICKED, NULL);

    s_clar_lbl_toggle = lv_label_create(s_clar_btn_toggle);
    lv_label_set_text(s_clar_lbl_toggle, "CLAR: OFF");
    lv_obj_set_style_text_color(s_clar_lbl_toggle, lv_color_hex(0xCFD8DC), 0);
    lv_obj_set_style_text_font(s_clar_lbl_toggle, UI_FONT_18, 0);
    lv_obj_center(s_clar_lbl_toggle);

    lv_obj_t *btn_clr = lv_button_create(card);
    lv_obj_set_size(btn_clr, 184, 46);
    lv_obj_align(btn_clr, LV_ALIGN_BOTTOM_RIGHT, -4, 0);
    lv_obj_set_style_radius(btn_clr, 8, 0);
    lv_obj_set_style_bg_color(btn_clr, lv_color_hex(0x263238), 0);
    lv_obj_set_style_border_width(btn_clr, 1, 0);
    lv_obj_set_style_border_color(btn_clr, lv_color_hex(0xFFB300), 0);
    lv_obj_add_event_cb(btn_clr, clar_clear_btn_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *lbl_clr = lv_label_create(btn_clr);
    lv_label_set_text(lbl_clr, "CLEAR");
    lv_obj_set_style_text_color(lbl_clr, lv_color_hex(0xFFB300), 0);
    lv_obj_set_style_text_font(lbl_clr, UI_FONT_18, 0);
    lv_obj_center(lbl_clr);
}

static void cfg_backlight_slider_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_VALUE_CHANGED && code != LV_EVENT_RELEASED) return;
    lv_obj_t *sl = lv_event_get_target(e);
    int32_t v = lv_slider_get_value(sl);
    if (v < (int32_t)BACKLIGHT_MIN_PCT) v = (int32_t)BACKLIGHT_MIN_PCT;
    if (v > (int32_t)BACKLIGHT_MAX_PCT) v = (int32_t)BACKLIGHT_MAX_PCT;
    uint8_t pct = (uint8_t)v;
    btn_store_get_cfg()->backlight_pct = pct;
    if (s_cfg_bl_lbl_val) {
        lv_label_set_text_fmt(s_cfg_bl_lbl_val, "%u%%", (unsigned)pct);
    }
    if (s_backlight_cb) {
        s_backlight_cb(pct, code == LV_EVENT_RELEASED);
    }
}

static void build_cfg_ip_modal(lv_obj_t *scr)
{
    s_cfg_ip_modal = lv_obj_create(scr);
    lv_obj_set_size(s_cfg_ip_modal, 1024, 600);
    lv_obj_center(s_cfg_ip_modal);
    lv_obj_set_style_bg_opa(s_cfg_ip_modal, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_cfg_ip_modal, 0, 0);
    lv_obj_set_style_radius(s_cfg_ip_modal, 0, 0);
    lv_obj_set_style_pad_all(s_cfg_ip_modal, 0, 0);
    lv_obj_remove_flag(s_cfg_ip_modal, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_cfg_ip_modal, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_cfg_ip_modal, cfg_ip_modal_backdrop_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_flag(s_cfg_ip_modal, LV_OBJ_FLAG_HIDDEN);

    s_cfg_ip_card = lv_obj_create(s_cfg_ip_modal);
    lv_obj_set_size(s_cfg_ip_card, 480, 220);
    lv_obj_center(s_cfg_ip_card);
    lv_obj_set_style_bg_color(s_cfg_ip_card, lv_color_hex(0x161D29), 0);
    lv_obj_set_style_bg_opa(s_cfg_ip_card, LV_OPA_90, 0);
    lv_obj_set_style_border_width(s_cfg_ip_card, 2, 0);
    lv_obj_set_style_border_color(s_cfg_ip_card, lv_color_hex(0x3B4A62), 0);
    lv_obj_set_style_radius(s_cfg_ip_card, 14, 0);
    lv_obj_set_style_pad_all(s_cfg_ip_card, 18, 0);
    lv_obj_remove_flag(s_cfg_ip_card, LV_OBJ_FLAG_SCROLLABLE);

    s_cfg_ip_lbl_ttl = lv_label_create(s_cfg_ip_card);
    lv_label_set_text(s_cfg_ip_lbl_ttl, "WEB CONFIGURATOR");
    lv_obj_set_style_text_color(s_cfg_ip_lbl_ttl, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(s_cfg_ip_lbl_ttl, UI_FONT_18, 0);
    lv_obj_align(s_cfg_ip_lbl_ttl, LV_ALIGN_TOP_MID, 0, 2);

    s_cfg_ip_lbl_url = lv_label_create(s_cfg_ip_card);
    lv_label_set_text(s_cfg_ip_lbl_url, "http://localhost:8080");
    lv_obj_set_style_text_color(s_cfg_ip_lbl_url, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_cfg_ip_lbl_url, UI_FONT_28, 0);
    lv_obj_align(s_cfg_ip_lbl_url, LV_ALIGN_CENTER, 0, -14);

    s_cfg_ip_lbl_st = lv_label_create(s_cfg_ip_card);
    lv_label_set_text(s_cfg_ip_lbl_st, "Server: RUNNING");
    lv_obj_set_style_text_color(s_cfg_ip_lbl_st, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(s_cfg_ip_lbl_st, UI_FONT_14, 0);
    lv_obj_align(s_cfg_ip_lbl_st, LV_ALIGN_CENTER, 0, 22);

    /* Backlight brightness box (shown on embedded targets with PWM callback) */
    s_cfg_bl_box = lv_obj_create(s_cfg_ip_card);
    lv_obj_set_size(s_cfg_bl_box, 460, 102);
    lv_obj_align(s_cfg_bl_box, LV_ALIGN_TOP_MID, 0, 112);
    lv_obj_set_style_bg_color(s_cfg_bl_box, lv_color_hex(0x0D121A), 0);
    lv_obj_set_style_border_width(s_cfg_bl_box, 1, 0);
    lv_obj_set_style_border_color(s_cfg_bl_box, lv_color_hex(0x232E40), 0);
    lv_obj_set_style_radius(s_cfg_bl_box, 10, 0);
    lv_obj_set_style_pad_all(s_cfg_bl_box, 12, 0);
    lv_obj_remove_flag(s_cfg_bl_box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_cfg_bl_box, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *bl_ttl = lv_label_create(s_cfg_bl_box);
    lv_label_set_text(bl_ttl, "BACKLIGHT");
    lv_obj_set_style_text_color(bl_ttl, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(bl_ttl, UI_FONT_14, 0);
    lv_obj_align(bl_ttl, LV_ALIGN_TOP_LEFT, 4, 2);

    s_cfg_bl_lbl_val = lv_label_create(s_cfg_bl_box);
    lv_label_set_text(s_cfg_bl_lbl_val, "100%");
    lv_obj_set_style_text_color(s_cfg_bl_lbl_val, lv_color_hex(0xFFD54F), 0);
    lv_obj_set_style_text_font(s_cfg_bl_lbl_val, UI_FONT_18, 0);
    lv_obj_align(s_cfg_bl_lbl_val, LV_ALIGN_TOP_RIGHT, -4, 0);

    s_cfg_bl_slider = lv_slider_create(s_cfg_bl_box);
    lv_obj_set_size(s_cfg_bl_slider, 412, 18);
    lv_obj_align(s_cfg_bl_slider, LV_ALIGN_BOTTOM_MID, 0, -10);
    lv_slider_set_range(s_cfg_bl_slider, (int32_t)BACKLIGHT_MIN_PCT, (int32_t)BACKLIGHT_MAX_PCT);
    lv_slider_set_value(s_cfg_bl_slider, (int32_t)BACKLIGHT_DEFAULT_PCT, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_cfg_bl_slider, lv_color_hex(0x232E40), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_cfg_bl_slider, lv_color_hex(0xFFB300), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_cfg_bl_slider, lv_color_hex(0xFFFFFF), LV_PART_KNOB);
    lv_obj_set_style_border_width(s_cfg_bl_slider, 2, LV_PART_KNOB);
    lv_obj_set_style_border_color(s_cfg_bl_slider, lv_color_hex(0xFFB300), LV_PART_KNOB);
    lv_obj_set_style_pad_all(s_cfg_bl_slider, 7, LV_PART_KNOB);
    lv_obj_set_ext_click_area(s_cfg_bl_slider, 16);
    lv_obj_add_event_cb(s_cfg_bl_slider, cfg_backlight_slider_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_add_event_cb(s_cfg_bl_slider, cfg_backlight_slider_cb, LV_EVENT_RELEASED, NULL);

    lv_obj_t *btn_cls = lv_button_create(s_cfg_ip_card);
    lv_obj_set_size(btn_cls, 140, 42);
    lv_obj_align(btn_cls, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_radius(btn_cls, 8, 0);
    lv_obj_set_style_bg_color(btn_cls, lv_color_hex(0x263238), 0);
    lv_obj_set_style_border_width(btn_cls, 1, 0);
    lv_obj_set_style_border_color(btn_cls, lv_color_hex(0x546E7A), 0);
    lv_obj_add_event_cb(btn_cls, cfg_ip_modal_close_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *lbl_cls = lv_label_create(btn_cls);
    lv_label_set_text(lbl_cls, "CLOSE");
    lv_obj_set_style_text_color(lbl_cls, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(lbl_cls, UI_FONT_18, 0);
    lv_obj_center(lbl_cls);

    refresh_cfg_ip_modal();
}

static void build_tx_dashboard(lv_obj_t *scr)
{
    s_tx_cont = lv_obj_create(scr);
    lv_obj_set_size(s_tx_cont, 1004, 476);
    lv_obj_align(s_tx_cont, LV_ALIGN_TOP_MID, 0, 76);
    lv_obj_set_style_bg_opa(s_tx_cont, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_tx_cont, 0, 0);
    lv_obj_set_style_pad_all(s_tx_cont, 0, 0);
    lv_obj_remove_flag(s_tx_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_tx_cont, LV_OBJ_FLAG_HIDDEN);

    /* Radio-Only Segmented LED Container (shown when Amp is not in OPERATE) */
    s_tx_radio_only_cont = lv_obj_create(s_tx_cont);
    lv_obj_set_size(s_tx_radio_only_cont, 1004, 336);
    lv_obj_set_pos(s_tx_radio_only_cont, 0, 0);
    lv_obj_set_style_bg_opa(s_tx_radio_only_cont, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_tx_radio_only_cont, 0, 0);
    lv_obj_set_style_pad_all(s_tx_radio_only_cont, 0, 0);
    lv_obj_remove_flag(s_tx_radio_only_cont, LV_OBJ_FLAG_SCROLLABLE);

    /* 1. Radio-Only RF Power LED Card (0-120W: Green 0-79W, Yellow 80-99W, Red 100-120W) */
    {
        lv_obj_t *po_trk = NULL;
        lv_obj_t *c_po = create_radio_led_card(s_tx_radio_only_cont, 0, "RF POWER (0-120W)",
                                               0x00E676, &s_lbl_po_val, &po_trk);
        for (int i = 0; i < RAD_PO_LEDS; i++) {
            uint32_t dim_c = (i >= 40) ? 0x2A1012 : ((i >= 32) ? 0x29210C : 0x0C2418);
            lv_obj_t *seg = lv_obj_create(po_trk);
            lv_obj_set_size(seg, 13, 24);
            lv_obj_set_pos(seg, 2 + i * 16, 3);
            lv_obj_set_style_bg_color(seg, lv_color_hex(dim_c), 0);
            lv_obj_set_style_border_width(seg, 0, 0);
            lv_obj_set_style_radius(seg, 2, 0);
            lv_obj_set_style_pad_all(seg, 0, 0);
            lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
            s_r_po_leds[i] = seg;
            s_r_po_led_st[i] = 0xFFU;
        }
        static const struct { int w; const char *txt; uint32_t col; int align_mode; } k_rpo_tk[7] = {
            {   0, "0",   0x00E676, 0 },
            {  20, "20",  0x00E676, 1 },
            {  40, "40",  0x00E676, 1 },
            {  60, "60",  0x00E676, 1 },
            {  80, "80",  0xFFD54F, 1 },
            { 100, "100", 0xFF3B30, 1 },
            { 120, "120", 0xFF3B30, 2 },
        };
        for (int i = 0; i < 7; i++) {
            int tx = 197 + (k_rpo_tk[i].w * 765) / 120;
            if (k_rpo_tk[i].w == 120) tx -= 1;
            lv_obj_t *tk = lv_obj_create(c_po);
            lv_obj_set_size(tk, 2, 8);
            lv_obj_set_pos(tk, tx, 55);
            lv_obj_set_style_bg_color(tk, lv_color_hex(k_rpo_tk[i].col), 0);
            lv_obj_set_style_border_width(tk, 0, 0);
            lv_obj_set_style_radius(tk, 0, 0);
            lv_obj_set_style_pad_all(tk, 0, 0);
            lv_obj_remove_flag(tk, LV_OBJ_FLAG_SCROLLABLE);

            lv_obj_t *lb = lv_label_create(c_po);
            lv_label_set_text(lb, k_rpo_tk[i].txt);
            lv_obj_set_width(lb, 36);
            int lx = tx - 17;
            if (k_rpo_tk[i].align_mode == 0) {
                lx = 196;
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_LEFT, 0);
            } else if (k_rpo_tk[i].align_mode == 2) {
                lx = 964 - 36;
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_RIGHT, 0);
            } else {
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_CENTER, 0);
            }
            lv_obj_set_style_text_font(lb, UI_FONT_14, 0);
            lv_obj_set_style_text_color(lb, lv_color_hex(k_rpo_tk[i].col), 0);
            lv_obj_set_pos(lb, lx, 65);
        }
    }

    /* 2. Radio-Only SWR LED Card (1.0-3.0: Green 1.0-1.3, Yellow 1.4-1.9, Red >=2.0) */
    {
        lv_obj_t *swr_trk = NULL;
        lv_obj_t *c_swr = create_radio_led_card(s_tx_radio_only_cont, 112, "SWR RATIO (1.0-3.0)",
                                                0x00E676, &s_lbl_swr_val, &swr_trk);
        for (int i = 0; i < RAD_SWR_LEDS; i++) {
            uint32_t dim_c = (i >= 20) ? 0x2A1012 : ((i >= 8) ? 0x29210C : 0x0C2418);
            lv_obj_t *seg = lv_obj_create(swr_trk);
            lv_obj_set_size(seg, 16, 24);
            lv_obj_set_pos(seg, 6 + i * 19, 3);
            lv_obj_set_style_bg_color(seg, lv_color_hex(dim_c), 0);
            lv_obj_set_style_border_width(seg, 0, 0);
            lv_obj_set_style_radius(seg, 2, 0);
            lv_obj_set_style_pad_all(seg, 0, 0);
            lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
            s_r_swr_leds[i] = seg;
            s_r_swr_led_st[i] = 0xFFU;
        }
        static const struct { int seg_idx; const char *txt; uint32_t col; int align_mode; } k_rswr_tk[5] = {
            {  0, "1.0", 0x00E676, 0 },
            {  8, "1.4", 0xFFD54F, 1 },
            { 20, "2.0", 0xFF3B30, 1 },
            { 30, "2.5", 0xFF3B30, 1 },
            { 40, "3.0", 0xFF3B30, 2 },
        };
        for (int i = 0; i < 5; i++) {
            int tx = 201 + k_rswr_tk[i].seg_idx * 19;
            if (k_rswr_tk[i].seg_idx > 0) tx -= 1;
            if (k_rswr_tk[i].seg_idx == RAD_SWR_LEDS) tx -= 1;
            lv_obj_t *tk = lv_obj_create(c_swr);
            lv_obj_set_size(tk, 2, 8);
            lv_obj_set_pos(tk, tx, 55);
            lv_obj_set_style_bg_color(tk, lv_color_hex(k_rswr_tk[i].col), 0);
            lv_obj_set_style_border_width(tk, 0, 0);
            lv_obj_set_style_radius(tk, 0, 0);
            lv_obj_set_style_pad_all(tk, 0, 0);
            lv_obj_remove_flag(tk, LV_OBJ_FLAG_SCROLLABLE);

            lv_obj_t *lb = lv_label_create(c_swr);
            lv_label_set_text(lb, k_rswr_tk[i].txt);
            lv_obj_set_width(lb, 36);
            int lx = tx - 17;
            if (k_rswr_tk[i].align_mode == 0) {
                lx = 200;
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_LEFT, 0);
            } else if (k_rswr_tk[i].align_mode == 2) {
                lx = 960 - 36;
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_RIGHT, 0);
            } else {
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_CENTER, 0);
            }
            lv_obj_set_style_text_font(lb, UI_FONT_14, 0);
            lv_obj_set_style_text_color(lb, lv_color_hex(k_rswr_tk[i].col), 0);
            lv_obj_set_pos(lb, lx, 65);
        }
    }

    /* 3. Radio-Only ALC LED Card (Blue OK zone LEDs 1-25, Red OVER LEDs 26-40) */
    {
        lv_obj_t *alc_trk = NULL;
        lv_obj_t *c_alc = create_radio_led_card(s_tx_radio_only_cont, 224, "ALC LEVEL",
                                                0x42A5F5, &s_lbl_alc_val, &alc_trk);
        for (int i = 0; i < RAD_ALC_LEDS; i++) {
            uint32_t dim_c = (i >= RAD_ALC_BLUE_WIDE) ? 0x2A1012 : 0x0E1F33;
            lv_obj_t *seg = lv_obj_create(alc_trk);
            lv_obj_set_size(seg, 16, 24);
            lv_obj_set_pos(seg, 6 + i * 19, 3);
            lv_obj_set_style_bg_color(seg, lv_color_hex(dim_c), 0);
            lv_obj_set_style_border_width(seg, 0, 0);
            lv_obj_set_style_radius(seg, 2, 0);
            lv_obj_set_style_pad_all(seg, 0, 0);
            lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
            s_r_alc_leds[i] = seg;
            s_r_alc_led_st[i] = 0xFFU;
        }

        int alc_zone_w = RAD_ALC_BLUE_WIDE * 19 - 3;
        lv_obj_t *alc_zone = lv_obj_create(c_alc);
        lv_obj_set_size(alc_zone, alc_zone_w, 18);
        lv_obj_set_pos(alc_zone, 201, 60);
        lv_obj_set_style_bg_color(alc_zone, lv_color_hex(0x1E88E5), 0);
        lv_obj_set_style_border_width(alc_zone, 0, 0);
        lv_obj_set_style_radius(alc_zone, 9, 0);
        lv_obj_set_style_pad_all(alc_zone, 0, 0);
        lv_obj_remove_flag(alc_zone, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t *alc_lcap = lv_obj_create(c_alc);
        lv_obj_set_size(alc_lcap, 9, 18);
        lv_obj_set_pos(alc_lcap, 201, 60);
        lv_obj_set_style_bg_color(alc_lcap, lv_color_hex(0x1E88E5), 0);
        lv_obj_set_style_border_width(alc_lcap, 0, 0);
        lv_obj_set_style_radius(alc_lcap, 0, 0);
        lv_obj_set_style_pad_all(alc_lcap, 0, 0);
        lv_obj_remove_flag(alc_lcap, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t *alc_lbl = lv_label_create(alc_zone);
        lv_label_set_text(alc_lbl, "ALC");
        lv_obj_set_style_text_color(alc_lbl, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_text_font(alc_lbl, UI_FONT_14, 0);
        lv_obj_center(alc_lbl);

        lv_obj_t *ovr_lbl = lv_label_create(c_alc);
        lv_label_set_text(ovr_lbl, "OVER");
        lv_obj_set_style_text_color(ovr_lbl, lv_color_hex(0xFF3B30), 0);
        lv_obj_set_style_text_font(ovr_lbl, UI_FONT_14, 0);
        lv_obj_set_pos(ovr_lbl, 201 + alc_zone_w + 14, 61);
    }

    /* Dual-Stack Two-Column Container (Option A: Left=Radio, Right=Linear Amp) */
    s_tx_dual_cont = lv_obj_create(s_tx_cont);
    lv_obj_set_size(s_tx_dual_cont, 1004, 336);
    lv_obj_set_pos(s_tx_dual_cont, 0, 0);
    lv_obj_set_style_bg_opa(s_tx_dual_cont, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_tx_dual_cont, 0, 0);
    lv_obj_set_style_pad_all(s_tx_dual_cont, 0, 0);
    lv_obj_remove_flag(s_tx_dual_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_tx_dual_cont, LV_OBJ_FLAG_HIDDEN);

    /* LEFT COLUMN: RADIO (FT-991A Segmented LEDs: Drive 0-35W, SWR 1.0-3.0, ALC) */
    lv_obj_t *col_rad = lv_obj_create(s_tx_dual_cont);
    lv_obj_set_size(col_rad, 494, 332);
    lv_obj_set_pos(col_rad, 0, 0);
    lv_obj_set_style_bg_color(col_rad, lv_color_hex(0x141A24), 0);
    lv_obj_set_style_border_color(col_rad, lv_color_hex(0x283548), 0);
    lv_obj_set_style_border_width(col_rad, 1, 0);
    lv_obj_set_style_radius(col_rad, 12, 0);
    lv_obj_set_style_pad_all(col_rad, 0, 0);
    lv_obj_remove_flag(col_rad, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *rad_hdr = lv_label_create(col_rad);
    lv_label_set_text(rad_hdr, "RADIO  FT-991A");
    lv_obj_set_style_text_color(rad_hdr, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(rad_hdr, UI_FONT_18, 0);
    lv_obj_set_pos(rad_hdr, 20, 12);

    /* Row 0: DRIVE POWER (0-35W: Green 0-19W, Yellow 20-29W, Red 30-35W) */
    {
        lv_obj_t *t = lv_label_create(col_rad);
        lv_label_set_text(t, "DRIVE POWER (0-35W)");
        lv_obj_set_style_text_color(t, lv_color_hex(0xB0BEC5), 0);
        lv_obj_set_style_text_font(t, UI_FONT_14, 0);
        lv_obj_set_pos(t, 20, 44);

        s_d_lbl_rpo = lv_label_create(col_rad);
        lv_label_set_text(s_d_lbl_rpo, "0 W");
        lv_obj_set_style_text_color(s_d_lbl_rpo, lv_color_hex(0x00E676), 0);
        lv_obj_set_style_text_font(s_d_lbl_rpo, UI_FONT_24, 0);
        lv_obj_align(s_d_lbl_rpo, LV_ALIGN_TOP_RIGHT, -22, 38);

        lv_obj_t *trk = lv_obj_create(col_rad);
        lv_obj_set_size(trk, 458, 28);
        lv_obj_set_pos(trk, 17, 68);
        lv_obj_set_style_bg_color(trk, lv_color_hex(0x080B10), 0);
        lv_obj_set_style_border_color(trk, lv_color_hex(0x1E293B), 0);
        lv_obj_set_style_border_width(trk, 1, 0);
        lv_obj_set_style_radius(trk, 6, 0);
        lv_obj_set_style_pad_all(trk, 0, 0);
        lv_obj_remove_flag(trk, LV_OBJ_FLAG_SCROLLABLE);

        for (int i = 0; i < RAD_DRV_LEDS; i++) {
            uint32_t dim_c = (i >= 29) ? 0x2A1012 : ((i >= 19) ? 0x29210C : 0x0C2418);
            lv_obj_t *seg = lv_obj_create(trk);
            lv_obj_set_size(seg, 10, 20);
            lv_obj_set_pos(seg, 2 + i * 13, 3);
            lv_obj_set_style_bg_color(seg, lv_color_hex(dim_c), 0);
            lv_obj_set_style_border_width(seg, 0, 0);
            lv_obj_set_style_radius(seg, 2, 0);
            lv_obj_set_style_pad_all(seg, 0, 0);
            lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
            s_d_rpo_leds[i] = seg;
            s_d_rpo_led_st[i] = 0xFFU;
        }

        static const struct { int w; const char *txt; uint32_t col; int align_mode; } k_drv_tk[6] = {
            {  0, "0",  0x00E676, 0 },
            { 10, "10", 0x00E676, 1 },
            { 20, "20", 0xFFD54F, 1 },
            { 25, "25", 0xFFD54F, 1 },
            { 30, "30", 0xFF3B30, 1 },
            { 35, "35", 0xFF3B30, 2 },
        };
        for (int i = 0; i < 6; i++) {
            int tx = 19 + (k_drv_tk[i].w * 452) / 35;
            if (k_drv_tk[i].w == 35) tx -= 1;
            lv_obj_t *tk = lv_obj_create(col_rad);
            lv_obj_set_size(tk, 2, 5);
            lv_obj_set_pos(tk, tx, 98);
            lv_obj_set_style_bg_color(tk, lv_color_hex(k_drv_tk[i].col), 0);
            lv_obj_set_style_border_width(tk, 0, 0);
            lv_obj_set_style_radius(tk, 0, 0);
            lv_obj_set_style_pad_all(tk, 0, 0);
            lv_obj_remove_flag(tk, LV_OBJ_FLAG_SCROLLABLE);

            lv_obj_t *lb = lv_label_create(col_rad);
            lv_label_set_text(lb, k_drv_tk[i].txt);
            lv_obj_set_width(lb, 28);
            int lx = tx - 13;
            if (k_drv_tk[i].align_mode == 0) {
                lx = 18;
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_LEFT, 0);
            } else if (k_drv_tk[i].align_mode == 2) {
                lx = 473 - 28;
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_RIGHT, 0);
            } else {
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_CENTER, 0);
            }
            lv_obj_set_style_text_font(lb, UI_FONT_14, 0);
            lv_obj_set_style_text_color(lb, lv_color_hex(k_drv_tk[i].col), 0);
            lv_obj_set_pos(lb, lx, 104);
        }
    }

    /* Row 1: RIG SWR (1.0-3.0: Green 1.0-1.3, Yellow 1.4-1.9, Red >=2.0) */
    {
        lv_obj_t *t = lv_label_create(col_rad);
        lv_label_set_text(t, "RIG SWR (1.0-3.0)");
        lv_obj_set_style_text_color(t, lv_color_hex(0xB0BEC5), 0);
        lv_obj_set_style_text_font(t, UI_FONT_14, 0);
        lv_obj_set_pos(t, 20, 138);

        s_d_lbl_rswr = lv_label_create(col_rad);
        lv_label_set_text(s_d_lbl_rswr, "1.0 : 1");
        lv_obj_set_style_text_color(s_d_lbl_rswr, lv_color_hex(0x00E676), 0);
        lv_obj_set_style_text_font(s_d_lbl_rswr, UI_FONT_24, 0);
        lv_obj_align(s_d_lbl_rswr, LV_ALIGN_TOP_RIGHT, -22, 132);

        lv_obj_t *trk = lv_obj_create(col_rad);
        lv_obj_set_size(trk, 452, 28);
        lv_obj_set_pos(trk, 19, 162);
        lv_obj_set_style_bg_color(trk, lv_color_hex(0x080B10), 0);
        lv_obj_set_style_border_color(trk, lv_color_hex(0x1E293B), 0);
        lv_obj_set_style_border_width(trk, 1, 0);
        lv_obj_set_style_radius(trk, 6, 0);
        lv_obj_set_style_pad_all(trk, 0, 0);
        lv_obj_remove_flag(trk, LV_OBJ_FLAG_SCROLLABLE);

        for (int i = 0; i < RAD_DSWR_LEDS; i++) {
            uint32_t dim_c = (i >= 10) ? 0x2A1012 : ((i >= 4) ? 0x29210C : 0x0C2418);
            lv_obj_t *seg = lv_obj_create(trk);
            lv_obj_set_size(seg, 20, 20);
            lv_obj_set_pos(seg, 6 + i * 22, 3);
            lv_obj_set_style_bg_color(seg, lv_color_hex(dim_c), 0);
            lv_obj_set_style_border_width(seg, 0, 0);
            lv_obj_set_style_radius(seg, 2, 0);
            lv_obj_set_style_pad_all(seg, 0, 0);
            lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
            s_d_rswr_leds[i] = seg;
            s_d_rswr_led_st[i] = 0xFFU;
        }

        static const struct { int seg_idx; const char *txt; uint32_t col; int align_mode; } k_dswr_tk[5] = {
            {  0, "1.0", 0x00E676, 0 },
            {  4, "1.4", 0xFFD54F, 1 },
            { 10, "2.0", 0xFF3B30, 1 },
            { 15, "2.5", 0xFF3B30, 1 },
            { 20, "3.0", 0xFF3B30, 2 },
        };
        for (int i = 0; i < 5; i++) {
            int tx = 25 + k_dswr_tk[i].seg_idx * 22;
            if (k_dswr_tk[i].seg_idx > 0) tx -= 1;
            if (k_dswr_tk[i].seg_idx == RAD_DSWR_LEDS) tx -= 1;
            lv_obj_t *tk = lv_obj_create(col_rad);
            lv_obj_set_size(tk, 2, 5);
            lv_obj_set_pos(tk, tx, 192);
            lv_obj_set_style_bg_color(tk, lv_color_hex(k_dswr_tk[i].col), 0);
            lv_obj_set_style_border_width(tk, 0, 0);
            lv_obj_set_style_radius(tk, 0, 0);
            lv_obj_set_style_pad_all(tk, 0, 0);
            lv_obj_remove_flag(tk, LV_OBJ_FLAG_SCROLLABLE);

            lv_obj_t *lb = lv_label_create(col_rad);
            lv_label_set_text(lb, k_dswr_tk[i].txt);
            lv_obj_set_width(lb, 32);
            int lx = tx - 15;
            if (k_dswr_tk[i].align_mode == 0) {
                lx = 24;
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_LEFT, 0);
            } else if (k_dswr_tk[i].align_mode == 2) {
                lx = 464 - 32;
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_RIGHT, 0);
            } else {
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_CENTER, 0);
            }
            lv_obj_set_style_text_font(lb, UI_FONT_14, 0);
            lv_obj_set_style_text_color(lb, lv_color_hex(k_dswr_tk[i].col), 0);
            lv_obj_set_pos(lb, lx, 198);
        }
    }

    /* Row 2: ALC LEVEL (Blue OK LEDs 1-19, Red OVER LEDs 20-30) */
    {
        lv_obj_t *t = lv_label_create(col_rad);
        lv_label_set_text(t, "ALC LEVEL");
        lv_obj_set_style_text_color(t, lv_color_hex(0xB0BEC5), 0);
        lv_obj_set_style_text_font(t, UI_FONT_14, 0);
        lv_obj_set_pos(t, 20, 232);

        s_d_lbl_ralc = lv_label_create(col_rad);
        lv_label_set_text(s_d_lbl_ralc, "OK");
        lv_obj_set_style_text_color(s_d_lbl_ralc, lv_color_hex(0x42A5F5), 0);
        lv_obj_set_style_text_font(s_d_lbl_ralc, UI_FONT_24, 0);
        lv_obj_align(s_d_lbl_ralc, LV_ALIGN_TOP_RIGHT, -22, 226);

        lv_obj_t *trk = lv_obj_create(col_rad);
        lv_obj_set_size(trk, 452, 28);
        lv_obj_set_pos(trk, 19, 256);
        lv_obj_set_style_bg_color(trk, lv_color_hex(0x080B10), 0);
        lv_obj_set_style_border_color(trk, lv_color_hex(0x1E293B), 0);
        lv_obj_set_style_border_width(trk, 1, 0);
        lv_obj_set_style_radius(trk, 6, 0);
        lv_obj_set_style_pad_all(trk, 0, 0);
        lv_obj_remove_flag(trk, LV_OBJ_FLAG_SCROLLABLE);

        for (int i = 0; i < RAD_DALC_LEDS; i++) {
            uint32_t dim_c = (i >= RAD_ALC_BLUE_DUAL) ? 0x2A1012 : 0x0E1F33;
            lv_obj_t *seg = lv_obj_create(trk);
            lv_obj_set_size(seg, 12, 20);
            lv_obj_set_pos(seg, 2 + i * 15, 3);
            lv_obj_set_style_bg_color(seg, lv_color_hex(dim_c), 0);
            lv_obj_set_style_border_width(seg, 0, 0);
            lv_obj_set_style_radius(seg, 2, 0);
            lv_obj_set_style_pad_all(seg, 0, 0);
            lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
            s_d_ralc_leds[i] = seg;
            s_d_ralc_led_st[i] = 0xFFU;
        }

        int dalc_w = RAD_ALC_BLUE_DUAL * 15 - 3;
        lv_obj_t *d_zone = lv_obj_create(col_rad);
        lv_obj_set_size(d_zone, dalc_w, 16);
        lv_obj_set_pos(d_zone, 21, 290);
        lv_obj_set_style_bg_color(d_zone, lv_color_hex(0x1E88E5), 0);
        lv_obj_set_style_border_width(d_zone, 0, 0);
        lv_obj_set_style_radius(d_zone, 8, 0);
        lv_obj_set_style_pad_all(d_zone, 0, 0);
        lv_obj_remove_flag(d_zone, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t *d_cap = lv_obj_create(col_rad);
        lv_obj_set_size(d_cap, 8, 16);
        lv_obj_set_pos(d_cap, 21, 290);
        lv_obj_set_style_bg_color(d_cap, lv_color_hex(0x1E88E5), 0);
        lv_obj_set_style_border_width(d_cap, 0, 0);
        lv_obj_set_style_radius(d_cap, 0, 0);
        lv_obj_set_style_pad_all(d_cap, 0, 0);
        lv_obj_remove_flag(d_cap, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t *d_albl = lv_label_create(d_zone);
        lv_label_set_text(d_albl, "ALC");
        lv_obj_set_style_text_color(d_albl, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_text_font(d_albl, UI_FONT_14, 0);
        lv_obj_center(d_albl);

        lv_obj_t *d_olbl = lv_label_create(col_rad);
        lv_label_set_text(d_olbl, "OVER");
        lv_obj_set_style_text_color(d_olbl, lv_color_hex(0xFF3B30), 0);
        lv_obj_set_style_text_font(d_olbl, UI_FONT_14, 0);
        lv_obj_set_pos(d_olbl, 21 + dalc_w + 10, 290);
    }

    /* RIGHT COLUMN: LINEAR AMPLIFIER (VENTURE 500/H) */
    lv_obj_t *col_amp = lv_obj_create(s_tx_dual_cont);
    lv_obj_set_size(col_amp, 494, 332);
    lv_obj_set_pos(col_amp, 510, 0);
    lv_obj_set_style_bg_color(col_amp, lv_color_hex(0x141A24), 0);
    lv_obj_set_style_border_color(col_amp, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_border_width(col_amp, 2, 0);
    lv_obj_set_style_radius(col_amp, 12, 0);
    lv_obj_set_style_pad_all(col_amp, 0, 0);
    lv_obj_remove_flag(col_amp, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *amp_hdr = lv_label_create(col_amp);
    lv_label_set_text(amp_hdr, "LINEAR  VENTURE 500/H");
    lv_obj_set_style_text_color(amp_hdr, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(amp_hdr, UI_FONT_18, 0);
    lv_obj_set_pos(amp_hdr, 20, 12);

    /* AMP OUT (Auto-scaled Segmented LED Bargraph: LOW 0-450W / HIGH 0-550W) */
    s_d_lbl_apo_title = lv_label_create(col_amp);
    lv_label_set_text(s_d_lbl_apo_title, "AMP OUTPUT (HIGH 0-550W)");
    lv_obj_set_style_text_color(s_d_lbl_apo_title, lv_color_hex(0xB0BEC5), 0);
    lv_obj_set_style_text_font(s_d_lbl_apo_title, UI_FONT_14, 0);
    lv_obj_set_pos(s_d_lbl_apo_title, 20, 50);

    s_d_lbl_apk = lv_label_create(col_amp);
    lv_label_set_text(s_d_lbl_apk, "PK 0 W");
    lv_obj_set_style_text_color(s_d_lbl_apk, lv_color_hex(0x00E5FF), 0);
    lv_obj_set_style_text_font(s_d_lbl_apk, UI_FONT_14, 0);
    lv_obj_align(s_d_lbl_apk, LV_ALIGN_TOP_RIGHT, -138, 50);

    s_d_lbl_apo = lv_label_create(col_amp);
    lv_label_set_text(s_d_lbl_apo, "0 W");
    lv_obj_set_style_text_color(s_d_lbl_apo, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_d_lbl_apo, UI_FONT_28, 0);
    lv_obj_align(s_d_lbl_apo, LV_ALIGN_TOP_RIGHT, -22, 42);

    lv_obj_t *apo_trk = lv_obj_create(col_amp);
    lv_obj_set_size(apo_trk, 452, 30);
    lv_obj_set_pos(apo_trk, 19, 80);
    lv_obj_set_style_bg_color(apo_trk, lv_color_hex(0x080B10), 0);
    lv_obj_set_style_border_color(apo_trk, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_border_width(apo_trk, 1, 0);
    lv_obj_set_style_radius(apo_trk, 6, 0);
    lv_obj_set_style_pad_all(apo_trk, 0, 0);
    lv_obj_remove_flag(apo_trk, LV_OBJ_FLAG_SCROLLABLE);

    for (int i = 0; i < AMP_PO_LEDS; i++) {
        lv_obj_t *seg = lv_obj_create(apo_trk);
        lv_obj_set_size(seg, 12, 22);
        lv_obj_set_pos(seg, 2 + i * 15, 3);
        lv_obj_set_style_bg_color(seg, lv_color_hex(0x0C2418), 0);
        lv_obj_set_style_border_width(seg, 0, 0);
        lv_obj_set_style_radius(seg, 2, 0);
        lv_obj_set_style_pad_all(seg, 0, 0);
        lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
        s_d_apo_leds[i] = seg;
        s_d_apo_led_st[i] = 0xFFU;
    }

    for (int i = 0; i < AMP_PO_TICKS; i++) {
        lv_obj_t *tk = lv_obj_create(col_amp);
        lv_obj_set_size(tk, 2, (i < AMP_PO_TICKS - 1) ? 6 : 5);
        lv_obj_set_pos(tk, 21, 112);
        lv_obj_set_style_bg_color(tk, lv_color_hex(0x00E676), 0);
        lv_obj_set_style_border_width(tk, 0, 0);
        lv_obj_set_style_radius(tk, 0, 0);
        lv_obj_set_style_pad_all(tk, 0, 0);
        lv_obj_remove_flag(tk, LV_OBJ_FLAG_SCROLLABLE);
        s_d_apo_ticks[i] = tk;

        if (i < AMP_PO_TICKS - 1) {
            lv_obj_t *lb = lv_label_create(col_amp);
            lv_label_set_text(lb, "0");
            lv_obj_set_width(lb, 36);
            lv_obj_set_style_text_align(lb, (i == 0) ? LV_TEXT_ALIGN_LEFT : LV_TEXT_ALIGN_CENTER, 0);
            lv_obj_set_style_text_font(lb, UI_FONT_14, 0);
            lv_obj_set_style_text_color(lb, lv_color_hex(0x00E676), 0);
            lv_obj_set_pos(lb, 21, 119);
            s_d_apo_tlbls[i] = lb;
        }
    }

    /* AMP SWR (1.0 - 3.0 Segmented LED Bargraph: Green <1.4, Yellow 1.4-2.0, Red >=2.0) */
    lv_obj_t *t_aswr = lv_label_create(col_amp);
    lv_label_set_text(t_aswr, "AMP SWR (1.0-3.0)");
    lv_obj_set_style_text_color(t_aswr, lv_color_hex(0xB0BEC5), 0);
    lv_obj_set_style_text_font(t_aswr, UI_FONT_14, 0);
    lv_obj_set_pos(t_aswr, 20, 150);

    s_d_lbl_arev = lv_label_create(col_amp);
    lv_label_set_text(s_d_lbl_arev, "REF 0.0W");
    lv_obj_set_style_text_color(s_d_lbl_arev, lv_color_hex(0x90A4AE), 0);
    lv_obj_set_style_text_font(s_d_lbl_arev, UI_FONT_14, 0);
    lv_obj_align(s_d_lbl_arev, LV_ALIGN_TOP_RIGHT, -138, 150);

    s_d_lbl_aswr = lv_label_create(col_amp);
    lv_label_set_text(s_d_lbl_aswr, "1.00 : 1");
    lv_obj_set_style_text_color(s_d_lbl_aswr, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_d_lbl_aswr, UI_FONT_28, 0);
    lv_obj_align(s_d_lbl_aswr, LV_ALIGN_TOP_RIGHT, -22, 142);

    lv_obj_t *aswr_trk = lv_obj_create(col_amp);
    lv_obj_set_size(aswr_trk, 452, 30);
    lv_obj_set_pos(aswr_trk, 19, 180);
    lv_obj_set_style_bg_color(aswr_trk, lv_color_hex(0x080B10), 0);
    lv_obj_set_style_border_color(aswr_trk, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_border_width(aswr_trk, 1, 0);
    lv_obj_set_style_radius(aswr_trk, 6, 0);
    lv_obj_set_style_pad_all(aswr_trk, 0, 0);
    lv_obj_remove_flag(aswr_trk, LV_OBJ_FLAG_SCROLLABLE);

    for (int i = 0; i < AMP_SWR_LEDS; i++) {
        uint32_t dim_c = (i >= 10) ? 0x2A1012 : ((i >= 4) ? 0x29210C : 0x0C2418);
        lv_obj_t *seg = lv_obj_create(aswr_trk);
        lv_obj_set_size(seg, 20, 22);
        lv_obj_set_pos(seg, 6 + i * 22, 3);
        lv_obj_set_style_bg_color(seg, lv_color_hex(dim_c), 0);
        lv_obj_set_style_border_width(seg, 0, 0);
        lv_obj_set_style_radius(seg, 2, 0);
        lv_obj_set_style_pad_all(seg, 0, 0);
        lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
        s_d_aswr_leds[i] = seg;
        s_d_aswr_led_st[i] = 0xFFU;
    }

    {
        static const struct { int seg_idx; const char *txt; uint32_t col; int align_mode; } k_swr_tk[5] = {
            {  0, "1.0", 0x00E676, 0 },
            {  4, "1.4", 0xFFD54F, 1 },
            { 10, "2.0", 0xFF3B30, 1 },
            { 15, "2.5", 0xFF3B30, 1 },
            { 20, "3.0", 0xFF3B30, 2 },
        };
        for (int i = 0; i < 5; i++) {
            int tx = 25 + k_swr_tk[i].seg_idx * 22;
            if (k_swr_tk[i].seg_idx > 0) tx -= 1;
            if (k_swr_tk[i].seg_idx == AMP_SWR_LEDS) tx -= 1;
            lv_obj_t *tk = lv_obj_create(col_amp);
            lv_obj_set_size(tk, 2, 6);
            lv_obj_set_pos(tk, tx, 212);
            lv_obj_set_style_bg_color(tk, lv_color_hex(k_swr_tk[i].col), 0);
            lv_obj_set_style_border_width(tk, 0, 0);
            lv_obj_set_style_radius(tk, 0, 0);
            lv_obj_set_style_pad_all(tk, 0, 0);
            lv_obj_remove_flag(tk, LV_OBJ_FLAG_SCROLLABLE);

            lv_obj_t *lb = lv_label_create(col_amp);
            lv_label_set_text(lb, k_swr_tk[i].txt);
            lv_obj_set_width(lb, 32);
            int lx = tx - 15;
            if (k_swr_tk[i].align_mode == 0) {
                lx = 24;
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_LEFT, 0);
            } else if (k_swr_tk[i].align_mode == 2) {
                lx = 464 - 32;
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_RIGHT, 0);
            } else {
                lv_obj_set_style_text_align(lb, LV_TEXT_ALIGN_CENTER, 0);
            }
            lv_obj_set_style_text_font(lb, UI_FONT_14, 0);
            lv_obj_set_style_text_color(lb, lv_color_hex(k_swr_tk[i].col), 0);
            lv_obj_set_pos(lb, lx, 219);
        }
    }

    /* AMP VITALS STRIP */
    lv_obj_t *vstrip = lv_obj_create(col_amp);
    lv_obj_set_size(vstrip, 450, 62);
    lv_obj_set_pos(vstrip, 20, 246);
    lv_obj_set_style_bg_color(vstrip, lv_color_hex(0x0D121A), 0);
    lv_obj_set_style_border_color(vstrip, lv_color_hex(0x232E40), 0);
    lv_obj_set_style_border_width(vstrip, 1, 0);
    lv_obj_set_style_radius(vstrip, 8, 0);
    lv_obj_set_style_pad_all(vstrip, 0, 0);
    lv_obj_remove_flag(vstrip, LV_OBJ_FLAG_SCROLLABLE);

    s_d_lbl_vitals = lv_label_create(vstrip);
    lv_label_set_text(s_d_lbl_vitals, "IN 0.0W  |  0.0V  |  0.0A  |  0C  |  FAN 0%");
    lv_obj_set_style_text_color(s_d_lbl_vitals, lv_color_hex(0xCFD8DC), 0);
    lv_obj_set_style_text_font(s_d_lbl_vitals, UI_FONT_14, 0);
    lv_obj_center(s_d_lbl_vitals);

    /* 4. Bottom Row: 5 Configurable TX Buttons */
    s_tx_btn_row = lv_obj_create(s_tx_cont);
    lv_obj_set_size(s_tx_btn_row, 1004, 134);
    lv_obj_set_pos(s_tx_btn_row, 0, 340);
    lv_obj_set_style_bg_opa(s_tx_btn_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_tx_btn_row, 0, 0);
    lv_obj_set_style_pad_all(s_tx_btn_row, 2, 0);
    lv_obj_set_style_pad_column(s_tx_btn_row, 14, 0);
    lv_obj_set_flex_flow(s_tx_btn_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(s_tx_btn_row, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(s_tx_btn_row, LV_OBJ_FLAG_SCROLLABLE);
}

static int rad_po_wide_watts_to_leds(float watts)
{
    if (watts <= 0.5f) return 0;
    int lit = (int)((watts * (float)RAD_PO_LEDS) / 120.0f + 0.5f);
    if (lit < 1) lit = 1;
    if (lit > RAD_PO_LEDS) lit = RAD_PO_LEDS;
    if (watts < 80.0f && lit > 32)       lit = 32;
    else if (watts >= 80.0f && lit <= 32) lit = 33;
    if (watts < 100.0f && lit > 40)      lit = 40;
    else if (watts >= 100.0f && lit <= 40) lit = 41;
    return lit;
}

static int rad_po_dual_watts_to_leds(float watts)
{
    if (watts <= 0.5f) return 0;
    int lit = (int)(watts + 0.5f);
    if (lit < 1) lit = 1;
    if (lit > RAD_DRV_LEDS) lit = RAD_DRV_LEDS;
    if (watts < 20.0f && lit > 19)       lit = 19;
    else if (watts >= 20.0f && lit <= 19) lit = 20;
    if (watts < 30.0f && lit > 29)       lit = 29;
    else if (watts >= 30.0f && lit <= 29) lit = 30;
    return lit;
}

static int rad_alc_log_to_leds(float alc_log, int total_leds, int blue_leds)
{
    if (alc_log <= 1.0f) return 0;
    int lit = (int)((alc_log * (float)total_leds) / 255.0f + 0.5f);
    if (lit < 1) lit = 1;
    if (lit > total_leds) lit = total_leds;
    if (alc_log <= RAD_ALC_LOG_KNEE && lit > blue_leds)       lit = blue_leds;
    else if (alc_log > RAD_ALC_LOG_KNEE && lit <= blue_leds)  lit = blue_leds + 1;
    return lit;
}

static void radio_tx_led_invalidate(void)
{
    memset(s_r_po_led_st,   0xFF, sizeof(s_r_po_led_st));
    memset(s_r_swr_led_st,  0xFF, sizeof(s_r_swr_led_st));
    memset(s_r_alc_led_st,  0xFF, sizeof(s_r_alc_led_st));
    memset(s_d_rpo_led_st,  0xFF, sizeof(s_d_rpo_led_st));
    memset(s_d_rswr_led_st, 0xFF, sizeof(s_d_rswr_led_st));
    memset(s_d_ralc_led_st, 0xFF, sizeof(s_d_ralc_led_st));
}

static void radio_tx_led_render(void)
{
    bool dual_vis = (s_tx_dual_cont && !lv_obj_has_flag(s_tx_dual_cont, LV_OBJ_FLAG_HIDDEN));

    if (!dual_vis) {
        /* Radio-Only Wide View: PO 0-120W (48), SWR 1.0-3.0 (40), ALC (40) */
        int lit_po = rad_po_wide_watts_to_leds(s_rad_po_ramp.disp);
        int pk_po  = (s_rad_po_pk_w > 0.5f) ? (rad_po_wide_watts_to_leds(s_rad_po_pk_w) - 1) : -1;
        for (int i = 0; i < RAD_PO_LEDS; i++) {
            if (!s_r_po_leds[i]) continue;
            uint8_t st = (pk_po >= 0 && i == pk_po && pk_po >= lit_po) ? 2U : ((i < lit_po) ? 1U : 0U);
            if (st == s_r_po_led_st[i]) continue;
            s_r_po_led_st[i] = st;
            uint32_t col = (st == 2U) ? 0x00E5FF :
                           (st == 1U) ? ((i >= 40) ? 0xFF3B30 : ((i >= 32) ? 0xFFD54F : 0x00E676)) :
                                        ((i >= 40) ? 0x2A1012 : ((i >= 32) ? 0x29210C : 0x0C2418));
            lv_obj_set_style_bg_color(s_r_po_leds[i], lv_color_hex(col), 0);
        }

        int lit_swr = 0;
        if (s_rad_swr_has_rf && s_rad_swr_ramp.disp >= 10.0f) {
            float swr_d = s_rad_swr_ramp.disp;
            lit_swr = (int)((swr_d - 10.0f) * 2.0f) + 1;
            if (lit_swr < 1) lit_swr = 1;
            if (lit_swr > RAD_SWR_LEDS) lit_swr = RAD_SWR_LEDS;
            if (swr_d < 14.0f && lit_swr > 8)        lit_swr = 8;
            else if (swr_d >= 14.0f && lit_swr <= 8) lit_swr = 9;
            if (swr_d < 20.0f && lit_swr > 20)       lit_swr = 20;
            else if (swr_d >= 20.0f && lit_swr <= 20) lit_swr = 21;
        }
        for (int i = 0; i < RAD_SWR_LEDS; i++) {
            if (!s_r_swr_leds[i]) continue;
            uint8_t st = (i < lit_swr) ? 1U : 0U;
            if (st == s_r_swr_led_st[i]) continue;
            s_r_swr_led_st[i] = st;
            uint32_t col = (st == 1U) ? ((i >= 20) ? 0xFF3B30 : ((i >= 8) ? 0xFFD54F : 0x00E676)) :
                                        ((i >= 20) ? 0x2A1012 : ((i >= 8) ? 0x29210C : 0x0C2418));
            lv_obj_set_style_bg_color(s_r_swr_leds[i], lv_color_hex(col), 0);
        }

        int lit_alc = rad_alc_log_to_leds(s_rad_alc_ramp.disp, RAD_ALC_LEDS, RAD_ALC_BLUE_WIDE);
        int pk_alc  = (s_rad_alc_pk_log > 1.0f)
                          ? (rad_alc_log_to_leds(s_rad_alc_pk_log, RAD_ALC_LEDS, RAD_ALC_BLUE_WIDE) - 1)
                          : -1;
        for (int i = 0; i < RAD_ALC_LEDS; i++) {
            if (!s_r_alc_leds[i]) continue;
            uint8_t st = (pk_alc >= 0 && i == pk_alc && pk_alc >= lit_alc) ? 2U : ((i < lit_alc) ? 1U : 0U);
            if (st == s_r_alc_led_st[i]) continue;
            s_r_alc_led_st[i] = st;
            uint32_t col = (st == 2U) ? 0x00E5FF :
                           (st == 1U) ? ((i >= RAD_ALC_BLUE_WIDE) ? 0xFF3B30 : 0x42A5F5) :
                                        ((i >= RAD_ALC_BLUE_WIDE) ? 0x2A1012 : 0x0E1F33);
            lv_obj_set_style_bg_color(s_r_alc_leds[i], lv_color_hex(col), 0);
        }
    } else {
        /* Dual-Stack Left Column (Amp OPER): Drive 0-35W (35), SWR 1.0-3.0 (20), ALC (30) */
        int lit_po = rad_po_dual_watts_to_leds(s_rad_po_ramp.disp);
        int pk_po  = (s_rad_po_pk_w > 0.5f) ? (rad_po_dual_watts_to_leds(s_rad_po_pk_w) - 1) : -1;
        for (int i = 0; i < RAD_DRV_LEDS; i++) {
            if (!s_d_rpo_leds[i]) continue;
            uint8_t st = (pk_po >= 0 && i == pk_po && pk_po >= lit_po) ? 2U : ((i < lit_po) ? 1U : 0U);
            if (st == s_d_rpo_led_st[i]) continue;
            s_d_rpo_led_st[i] = st;
            uint32_t col = (st == 2U) ? 0x00E5FF :
                           (st == 1U) ? ((i >= 29) ? 0xFF3B30 : ((i >= 19) ? 0xFFD54F : 0x00E676)) :
                                        ((i >= 29) ? 0x2A1012 : ((i >= 19) ? 0x29210C : 0x0C2418));
            lv_obj_set_style_bg_color(s_d_rpo_leds[i], lv_color_hex(col), 0);
        }

        int lit_swr = 0;
        if (s_rad_swr_has_rf && s_rad_swr_ramp.disp >= 10.0f) {
            float swr_d = s_rad_swr_ramp.disp;
            lit_swr = (int)(swr_d - 10.0f) + 1;
            if (lit_swr < 1) lit_swr = 1;
            if (lit_swr > RAD_DSWR_LEDS) lit_swr = RAD_DSWR_LEDS;
            if (swr_d < 14.0f && lit_swr > 4)        lit_swr = 4;
            else if (swr_d >= 14.0f && lit_swr <= 4) lit_swr = 5;
            if (swr_d < 20.0f && lit_swr > 10)       lit_swr = 10;
            else if (swr_d >= 20.0f && lit_swr <= 10) lit_swr = 11;
        }
        for (int i = 0; i < RAD_DSWR_LEDS; i++) {
            if (!s_d_rswr_leds[i]) continue;
            uint8_t st = (i < lit_swr) ? 1U : 0U;
            if (st == s_d_rswr_led_st[i]) continue;
            s_d_rswr_led_st[i] = st;
            uint32_t col = (st == 1U) ? ((i >= 10) ? 0xFF3B30 : ((i >= 4) ? 0xFFD54F : 0x00E676)) :
                                        ((i >= 10) ? 0x2A1012 : ((i >= 4) ? 0x29210C : 0x0C2418));
            lv_obj_set_style_bg_color(s_d_rswr_leds[i], lv_color_hex(col), 0);
        }

        int lit_alc = rad_alc_log_to_leds(s_rad_alc_ramp.disp, RAD_DALC_LEDS, RAD_ALC_BLUE_DUAL);
        int pk_alc  = (s_rad_alc_pk_log > 1.0f)
                          ? (rad_alc_log_to_leds(s_rad_alc_pk_log, RAD_DALC_LEDS, RAD_ALC_BLUE_DUAL) - 1)
                          : -1;
        for (int i = 0; i < RAD_DALC_LEDS; i++) {
            if (!s_d_ralc_leds[i]) continue;
            uint8_t st = (pk_alc >= 0 && i == pk_alc && pk_alc >= lit_alc) ? 2U : ((i < lit_alc) ? 1U : 0U);
            if (st == s_d_ralc_led_st[i]) continue;
            s_d_ralc_led_st[i] = st;
            uint32_t col = (st == 2U) ? 0x00E5FF :
                           (st == 1U) ? ((i >= RAD_ALC_BLUE_DUAL) ? 0xFF3B30 : 0x42A5F5) :
                                        ((i >= RAD_ALC_BLUE_DUAL) ? 0x2A1012 : 0x0E1F33);
            lv_obj_set_style_bg_color(s_d_ralc_leds[i], lv_color_hex(col), 0);
        }
    }
}

static void rad_ramp_reset(rad_ramp_t *r, float val, uint32_t now_ms)
{
    r->start = val;
    r->end = val;
    r->disp = val;
    r->start_ms = now_ms;
    r->dur_ms = 0U;
    r->active = false;
}

static bool rad_ramp_step(rad_ramp_t *r, uint32_t now_ms)
{
    if (!r->active) return false;
    uint32_t elapsed = now_ms - r->start_ms;
    if (r->dur_ms == 0U || elapsed >= r->dur_ms) {
        r->disp = r->end;
        r->active = false;
        return true;
    }
    float t = (float)elapsed / (float)r->dur_ms;
    r->disp = r->start + (r->end - r->start) * t;
    return true;
}

static void rad_ramp_set_target(rad_ramp_t *r, float target, uint32_t now_ms)
{
    (void)rad_ramp_step(r, now_ms);
    if (fabsf(target - r->end) <= 0.01f && (r->active || fabsf(target - r->disp) <= 0.01f)) {
        return;
    }
    r->start = r->disp;
    r->end = target;
    r->start_ms = now_ms;
    r->dur_ms = (target >= r->disp) ? RAD_LED_ATK_MS : RAD_LED_DEC_MS;
    r->active = true;
}

static void radio_tx_led_reset(uint32_t now_ms)
{
    rad_ramp_reset(&s_rad_po_ramp,  0.0f,  now_ms);
    rad_ramp_reset(&s_rad_swr_ramp, 10.0f, now_ms);
    rad_ramp_reset(&s_rad_alc_ramp, 0.0f,  now_ms);
    s_rad_po_pk_w = 0.0f;
    s_rad_alc_pk_log = 0.0f;
    s_rad_swr_has_rf = false;
    s_rad_led_last_tick_ms = now_ms;
    radio_tx_led_invalidate();
    radio_tx_led_render();
}

static void radio_tx_led_tick(uint32_t now_ms)
{
    const cat_rig_state_t *rig_st = cat_engine_get_state();
    if (!rig_st || rig_st->trx_state != CAT_TRX_TX) {
        /* Freeze LEDs cleanly during 2-second post-TX hold */
        s_rad_led_last_tick_ms = now_ms;
        return;
    }

    if ((now_ms - s_rad_led_last_tick_ms) < 16U) return;
    s_rad_led_last_tick_ms = now_ms;

    bool moved = rad_ramp_step(&s_rad_po_ramp, now_ms);
    moved = rad_ramp_step(&s_rad_swr_ramp, now_ms) || moved;
    moved = rad_ramp_step(&s_rad_alc_ramp, now_ms) || moved;

    if (s_rad_swr_has_rf && !s_rad_po_ramp.active && s_rad_po_ramp.disp <= 0.5f &&
        !s_rad_swr_ramp.active && s_rad_swr_ramp.disp <= 10.05f) {
        s_rad_swr_has_rf = false;
        moved = true;
    }

    if (moved) {
        radio_tx_led_render();
    }
}

static void ui_panel_reload_buttons(void)
{
    if (!s_grid_cont) return;
    lv_obj_clean(s_grid_cont);
    memset(s_btn_objs, 0, sizeof(s_btn_objs));
    memset(s_btn_state_lbls, 0, sizeof(s_btn_state_lbls));

    int count = 0;
    cat_btn_t *btns = btn_store_get_all(&count);
    if (!btns) return;

    for (int i = 0; i < count && i < MAX_PANEL_BUTTONS; i++) {
        if (!btns[i].enabled) continue;

        lv_obj_t *b = lv_button_create(s_grid_cont);
        lv_obj_set_size(b, 188, 128);
        lv_obj_set_style_bg_color(b, lv_color_hex(btns[i].color_hex), 0);
        lv_obj_set_style_radius(b, 12, 0);
        lv_obj_add_flag(b, LV_OBJ_FLAG_GESTURE_BUBBLE);
        lv_obj_add_event_cb(b, btn_event_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        s_btn_objs[i] = b;

        lv_obj_t *lbl = lv_label_create(b);
        lv_obj_set_width(lbl, 174);
        lv_label_set_long_mode(lbl, LV_LABEL_LONG_WRAP);
        lv_label_set_text(lbl, btns[i].label);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_text_align(lbl, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(lbl, UI_FONT_32, 0);

        bool has_bottom = (btns[i].type == BTN_TYPE_DVS) ||
                          (btns[i].type == BTN_TYPE_MULTISTATE && btns[i].state_count >= 2);
        if (has_bottom) {
            lv_obj_align(lbl, LV_ALIGN_CENTER, 0, -14);
            lv_obj_t *sub = lv_label_create(b);
            lv_label_set_text(sub, "---");
            lv_obj_set_style_text_color(sub, lv_color_hex(0xCFD8DC), 0);
            lv_obj_set_style_text_font(sub, UI_FONT_24, 0);
            lv_obj_align(sub, LV_ALIGN_BOTTOM_MID, 0, 0);
            s_btn_state_lbls[i] = sub;
        } else {
            lv_obj_center(lbl);
        }
    }

    refresh_button_visuals();
}

static void amp_btn_press_cb(lv_event_t *e)
{
    (void)e;
    s_amp_long_press_consumed = false;
}

static void amp_btn_event_cb(lv_event_t *e)
{
    (void)e;
    if (s_amp_long_press_consumed) return;
    if (s_amp_wake_block_active) {
        if ((int32_t)(lv_tick_get() - s_amp_wake_block_until_ms) < 0) {
            return;
        }
        s_amp_wake_block_active = false;
    }
    amp_client_toggle_bypass();
}

static void amp_btn_long_press_cb(lv_event_t *e)
{
    (void)e;
    s_amp_long_press_consumed = true;
    lv_indev_t *indev = lv_indev_active();
    if (indev) {
        lv_indev_wait_release(indev);
    }
    if (amp_client_power_off()) {
        s_amp_wake_block_active = true;
        s_amp_wake_block_until_ms = lv_tick_get() + 2000U;
        if (s_btn_amp && s_lbl_amp_btn) {
            lv_obj_set_style_border_color(s_btn_amp, lv_color_hex(0xFFD54F), 0);
            lv_obj_set_style_border_width(s_btn_amp, 2, 0);
            lv_label_set_text(s_lbl_amp_btn, "AMP: OFF...");
            s_prev_amp_ui_state = -1;
        }
    }
}

static void amp_pwr_btn_press_cb(lv_event_t *e)
{
    (void)e;
    s_amp_pwr_long_press_consumed = false;
}

static void amp_pwr_btn_short_click_cb(lv_event_t *e)
{
    (void)e;
    if (s_amp_pwr_long_press_consumed) return;
    const amp_status_t *st = amp_client_get_status();
    if (!st || !st->ws_connected || st->state == AMP_STATE_OFFLINE || st->state == AMP_STATE_QUIESCENT) {
        return;
    }
    amp_client_toggle_power_level();
}

static void amp_pwr_btn_long_press_cb(lv_event_t *e)
{
    (void)e;
    s_amp_pwr_long_press_consumed = true;
    lv_indev_t *indev = lv_indev_active();
    if (indev) {
        lv_indev_wait_release(indev);
    }
    if (!btn_store_get_cfg()->amp.enabled) return;
    set_amp_mon_overlay(!s_in_amp_mon_view);
}

static void amp_mon_close_cb(lv_event_t *e)
{
    (void)e;
    set_amp_mon_overlay(false);
}

static int dual_amp_po_watts_to_leds(float watts, bool high_mode)
{
    if (watts <= 1.0f) return 0;
    float max_w   = high_mode ? 550.0f : 450.0f;
    float amber_w = high_mode ? 420.0f : 360.0f;
    float red_w   = high_mode ? 500.0f : 420.0f;
    int   amb_i   = high_mode ? 23 : 24;
    int   red_i   = high_mode ? 27 : 28;

    int lit = (int)((watts * (float)AMP_PO_LEDS) / max_w + 0.5f);
    if (lit < 1) lit = 1;
    if (lit > AMP_PO_LEDS) lit = AMP_PO_LEDS;

    /* Align LED zone boundaries strictly with amber/red watt knees */
    if (watts <= amber_w && lit > amb_i)       lit = amb_i;
    else if (watts > amber_w && lit <= amb_i)  lit = amb_i + 1;
    if (watts <= red_w && lit > red_i)         lit = red_i;
    else if (watts > red_w && lit <= red_i)    lit = red_i + 1;

    return lit;
}

static void dual_amp_led_render(void)
{
    bool high = (s_amp_led_high_mode != 0);
    int amb_i = high ? 23 : 24;
    int red_i = high ? 27 : 28;

    int lit_po = dual_amp_po_watts_to_leds(s_amp_po_disp, high);
    int pk_idx = (s_amp_pk_w > 2.0f) ? (dual_amp_po_watts_to_leds(s_amp_pk_w, high) - 1) : -1;
    if (pk_idx >= AMP_PO_LEDS) pk_idx = AMP_PO_LEDS - 1;

    for (int i = 0; i < AMP_PO_LEDS; i++) {
        if (!s_d_apo_leds[i]) continue;
        uint8_t st;
        if (pk_idx >= 0 && i == pk_idx && pk_idx >= lit_po) {
            st = 2U; /* Cyan peak-hold LED ahead of active bar */
        } else if (i < lit_po) {
            st = 1U; /* Lit zone LED */
        } else {
            st = 0U; /* Pre-tinted dim slot */
        }
        if (st == s_d_apo_led_st[i]) continue;
        s_d_apo_led_st[i] = st;

        uint32_t col;
        if (st == 2U) {
            col = 0x00E5FF;
        } else if (st == 1U) {
            col = (i >= red_i) ? 0xFF3B30 : ((i >= amb_i) ? 0xFFD54F : 0x00E676);
        } else {
            col = (i >= red_i) ? 0x2A1012 : ((i >= amb_i) ? 0x29210C : 0x0C2418);
        }
        lv_obj_set_style_bg_color(s_d_apo_leds[i], lv_color_hex(col), 0);
    }

    int lit_swr = 0;
    if (s_amp_swr_has_rf && s_amp_swr_disp >= 100.0f) {
        lit_swr = (int)((s_amp_swr_disp - 100.0f) / 10.0f) + 1;
        if (lit_swr < 1) lit_swr = 1;
        if (lit_swr > AMP_SWR_LEDS) lit_swr = AMP_SWR_LEDS;
    }

    for (int i = 0; i < AMP_SWR_LEDS; i++) {
        if (!s_d_aswr_leds[i]) continue;
        uint8_t st = (i < lit_swr) ? 1U : 0U;
        if (st == s_d_aswr_led_st[i]) continue;
        s_d_aswr_led_st[i] = st;

        uint32_t col;
        if (st == 1U) {
            col = (i >= 10) ? 0xFF3B30 : ((i >= 4) ? 0xFFD54F : 0x00E676);
        } else {
            col = (i >= 10) ? 0x2A1012 : ((i >= 4) ? 0x29210C : 0x0C2418);
        }
        lv_obj_set_style_bg_color(s_d_aswr_leds[i], lv_color_hex(col), 0);
    }
}

static void dual_amp_apply_scale(bool high_mode)
{
    int want = high_mode ? 1 : 0;
    if (want == s_amp_led_high_mode) return;
    s_amp_led_high_mode = want;

    if (s_d_lbl_apo_title) {
        lv_label_set_text(s_d_lbl_apo_title,
            high_mode ? "AMP OUTPUT (HIGH 0-550W)" : "AMP OUTPUT (LOW 0-450W)");
    }

    static const struct { uint16_t w; const char *txt; uint32_t col; } k_low[AMP_PO_TICKS] = {
        {   0, "0",   0x00E676 },
        { 100, "100", 0x00E676 },
        { 200, "200", 0x00E676 },
        { 300, "300", 0x00E676 },
        { 360, "360", 0xFFD54F },
        { 420, "420", 0xFF3B30 },
        { 450, NULL,  0xFF3B30 },
    };
    static const struct { uint16_t w; const char *txt; uint32_t col; } k_high[AMP_PO_TICKS] = {
        {   0, "0",   0x00E676 },
        { 100, "100", 0x00E676 },
        { 200, "200", 0x00E676 },
        { 300, "300", 0x00E676 },
        { 420, "420", 0xFFD54F },
        { 500, "500", 0xFF3B30 },
        { 550, NULL,  0xFF3B30 },
    };
    const uint16_t max_w = high_mode ? 550U : 450U;

    for (int i = 0; i < AMP_PO_TICKS; i++) {
        uint16_t w   = high_mode ? k_high[i].w   : k_low[i].w;
        const char *t = high_mode ? k_high[i].txt : k_low[i].txt;
        uint32_t col = high_mode ? k_high[i].col : k_low[i].col;
        int tx = 21 + ((int)w * 447) / (int)max_w;
        if (s_d_apo_ticks[i]) {
            lv_obj_set_pos(s_d_apo_ticks[i], tx, 112);
            lv_obj_set_style_bg_color(s_d_apo_ticks[i], lv_color_hex(col), 0);
        }
        if (i < AMP_PO_TICKS - 1 && s_d_apo_tlbls[i] && t) {
            int lx = (i == 0) ? 20 : (tx - 17);
            lv_label_set_text(s_d_apo_tlbls[i], t);
            lv_obj_set_pos(s_d_apo_tlbls[i], lx, 119);
            lv_obj_set_style_text_color(s_d_apo_tlbls[i], lv_color_hex(col), 0);
        }
    }

    memset(s_d_apo_led_st, 0xFF, sizeof(s_d_apo_led_st));
    dual_amp_led_render();
}

static void dual_amp_led_reset(uint32_t now_ms)
{
    s_amp_po_target = 0.0f;
    s_amp_po_env = 0.0f;
    s_amp_po_disp = 0.0f;
    s_amp_pk_w = 0.0f;
    s_amp_last_hw_pk_x10 = 0;
    s_amp_po_hold_until_ms = now_ms;
    s_amp_swr_target = 100.0f;
    s_amp_swr_env = 100.0f;
    s_amp_swr_disp = 100.0f;
    s_amp_swr_has_rf = false;
    s_amp_swr_hold_until_ms = now_ms;
    s_amp_led_last_tick_ms = now_ms;
    memset(s_d_apo_led_st, 0xFF, sizeof(s_d_apo_led_st));
    memset(s_d_aswr_led_st, 0xFF, sizeof(s_d_aswr_led_st));
    dual_amp_led_render();
}

static void dual_amp_led_tick(uint32_t now_ms)
{
    const cat_rig_state_t *rig_st = cat_engine_get_state();
    if (!rig_st || rig_st->trx_state != CAT_TRX_TX) {
        /* Freeze meters cleanly during 2-second post-TX hold */
        s_amp_led_last_tick_ms = now_ms;
        return;
    }

    uint32_t dt_ms = now_ms - s_amp_led_last_tick_ms;
    if (dt_ms < 16U) return;
    s_amp_led_last_tick_ms = now_ms;
    if (dt_ms > 100U) dt_ms = 100U;
    float dt = (float)dt_ms;

    /* 1. Output PEP envelope hold + smooth exponential glide */
    if (s_amp_po_target >= s_amp_po_env) {
        s_amp_po_env = s_amp_po_target;
        s_amp_po_hold_until_ms = now_ms + AMP_LED_PEP_HOLD_MS;
    } else if ((int32_t)(now_ms - s_amp_po_hold_until_ms) >= 0) {
        float a_env = 1.0f - expf(-dt / AMP_LED_PEP_DEC_MS);
        s_amp_po_env += (s_amp_po_target - s_amp_po_env) * a_env;
        if (fabsf(s_amp_po_env - s_amp_po_target) < 0.8f) {
            s_amp_po_env = s_amp_po_target;
        }
    }

    float tau_po = (s_amp_po_env > s_amp_po_disp) ? AMP_LED_PEP_ATK_MS : AMP_LED_PEP_DEC_MS;
    float a_po = 1.0f - expf(-dt / tau_po);
    s_amp_po_disp += (s_amp_po_env - s_amp_po_disp) * a_po;
    if (fabsf(s_amp_po_disp - s_amp_po_env) < 0.5f) {
        s_amp_po_disp = s_amp_po_env;
    }

    /* 2. SWR smooth hold + glide */
    if (s_amp_swr_target >= s_amp_swr_env) {
        s_amp_swr_env = s_amp_swr_target;
        if (s_amp_swr_has_rf) {
            s_amp_swr_hold_until_ms = now_ms + AMP_SWR_HOLD_MS;
        }
    } else if ((int32_t)(now_ms - s_amp_swr_hold_until_ms) >= 0) {
        float a_senv = 1.0f - expf(-dt / AMP_SWR_DEC_MS);
        s_amp_swr_env += (s_amp_swr_target - s_amp_swr_env) * a_senv;
        if (fabsf(s_amp_swr_env - s_amp_swr_target) < 0.5f) {
            s_amp_swr_env = s_amp_swr_target;
        }
    }

    float tau_swr = (s_amp_swr_env > s_amp_swr_disp) ? AMP_SWR_ATK_MS : AMP_SWR_DEC_MS;
    float a_swr = 1.0f - expf(-dt / tau_swr);
    s_amp_swr_disp += (s_amp_swr_env - s_amp_swr_disp) * a_swr;
    if (fabsf(s_amp_swr_disp - s_amp_swr_env) < 0.4f) {
        s_amp_swr_disp = s_amp_swr_env;
    }
    if (s_amp_po_disp <= 1.0f && s_amp_po_target <= 1.0f && s_amp_swr_disp <= 100.5f) {
        s_amp_swr_has_rf = false;
    }

    dual_amp_led_render();
}

/* Logarithmic Input Power (1-40W across 40 LEDs; expands 1-20W, compresses 20-40W) */
static int amp_mon_in_watts_to_leds(float watts)
{
    if (watts <= 0.4f) return 0;
    if (watts > 40.0f) watts = 40.0f;
    static const float k_denom = 1.79175947f; /* ln(1 + 40 / 8) = ln(6) */
    int lit = (int)((40.0f * logf(1.0f + watts / 8.0f)) / k_denom + 0.5f);
    if (lit < 1) lit = 1;
    if (lit > AM_IN_LEDS) lit = AM_IN_LEDS;
    if (watts <= 20.0f && lit > 28)       lit = 28;
    else if (watts > 20.0f && lit <= 28)  lit = 29;
    if (watts < 30.0f && lit > 34)        lit = 34;
    else if (watts >= 30.0f && lit <= 34) lit = 35;
    return lit;
}

static int amp_mon_swr_to_leds(float swr_x100)
{
    if (swr_x100 < 100.0f) return 0;
    int lit = (int)((swr_x100 - 100.0f) / 10.0f) + 1;
    if (lit < 1) lit = 1;
    if (lit > AMP_SWR_LEDS) lit = AMP_SWR_LEDS;
    return lit;
}

static int amp_mon_idd_to_leds(float amps)
{
    if (amps <= 0.05f) return 0;
    int lit = (int)(amps / 0.2f + 0.5f);
    if (lit < 1) lit = 1;
    if (lit > AM_IDD_LEDS) lit = AM_IDD_LEDS;
    if (amps < 4.5f && lit > 22)        lit = 22;
    else if (amps >= 4.5f && lit <= 22) lit = 23;
    return lit;
}

static void amp_mon_led_render_all(void)
{
    bool high = (s_am_scale_high_mode != 0);
    int amb_i = high ? 23 : 24;
    int red_i = high ? 27 : 28;

    /* 1. AMP OUTPUT (30 LEDs + zone-colored peak pip) */
    int lit_po = dual_amp_po_watts_to_leds(s_am_po_disp, high);
    int pk_po  = (s_am_po_pk > 2.0f) ? (dual_amp_po_watts_to_leds(s_am_po_pk, high) - 1) : -1;
    if (pk_po >= AMP_PO_LEDS) pk_po = AMP_PO_LEDS - 1;
    for (int i = 0; i < AMP_PO_LEDS; i++) {
        if (!s_am_apo_leds[i]) continue;
        uint8_t on = (i < lit_po || (pk_po >= 0 && i == pk_po)) ? 1U : 0U;
        if (on == s_am_apo_led_st[i]) continue;
        s_am_apo_led_st[i] = on;
        uint32_t col = on ? ((i >= red_i) ? 0xFF3B30U : ((i >= amb_i) ? 0xFFD54FU : 0x00E676U))
                          : ((i >= red_i) ? 0x2A1012U : ((i >= amb_i) ? 0x29210CU : 0x0C2418U));
        lv_obj_set_style_bg_color(s_am_apo_leds[i], lv_color_hex(col), 0);
    }

    /* 2. AMP SWR (20 LEDs + zone-colored peak pip) */
    int lit_swr = (s_am_swr_has_rf && s_am_swr_disp >= 100.0f) ? amp_mon_swr_to_leds(s_am_swr_disp) : 0;
    int pk_swr  = (s_am_swr_pk > 100.5f) ? (amp_mon_swr_to_leds(s_am_swr_pk) - 1) : -1;
    if (pk_swr >= AMP_SWR_LEDS) pk_swr = AMP_SWR_LEDS - 1;
    for (int i = 0; i < AMP_SWR_LEDS; i++) {
        if (!s_am_aswr_leds[i]) continue;
        uint8_t on = (i < lit_swr || (pk_swr >= 0 && i == pk_swr)) ? 1U : 0U;
        if (on == s_am_aswr_led_st[i]) continue;
        s_am_aswr_led_st[i] = on;
        uint32_t col = on ? ((i >= 10) ? 0xFF3B30U : ((i >= 4) ? 0xFFD54FU : 0x00E676U))
                          : ((i >= 10) ? 0x2A1012U : ((i >= 4) ? 0x29210CU : 0x0C2418U));
        lv_obj_set_style_bg_color(s_am_aswr_leds[i], lv_color_hex(col), 0);
    }

    /* 3. INPUT POWER (40 log LEDs + zone-colored peak pip) */
    int lit_in = amp_mon_in_watts_to_leds(s_am_in_disp);
    int pk_in  = (s_am_in_pk > 0.4f) ? (amp_mon_in_watts_to_leds(s_am_in_pk) - 1) : -1;
    if (pk_in >= AM_IN_LEDS) pk_in = AM_IN_LEDS - 1;
    for (int i = 0; i < AM_IN_LEDS; i++) {
        if (!s_am_in_leds[i]) continue;
        uint8_t on = (i < lit_in || (pk_in >= 0 && i == pk_in)) ? 1U : 0U;
        if (on == s_am_in_led_st[i]) continue;
        s_am_in_led_st[i] = on;
        uint32_t col = on ? ((i >= 34) ? 0xFF3B30U : ((i >= 28) ? 0xFFD54FU : 0x00E676U))
                          : ((i >= 34) ? 0x2A1012U : ((i >= 28) ? 0x29210CU : 0x0C2418U));
        lv_obj_set_style_bg_color(s_am_in_leds[i], lv_color_hex(col), 0);
    }

    /* 4. IDD CURRENT (30 LEDs, 0.1-6.0A + zone-colored peak pip) */
    int lit_idd = amp_mon_idd_to_leds(s_am_idd_disp);
    int pk_idd  = (s_am_idd_pk > 0.05f) ? (amp_mon_idd_to_leds(s_am_idd_pk) - 1) : -1;
    if (pk_idd >= AM_IDD_LEDS) pk_idd = AM_IDD_LEDS - 1;
    for (int i = 0; i < AM_IDD_LEDS; i++) {
        if (!s_am_idd_leds[i]) continue;
        uint8_t on = (i < lit_idd || (pk_idd >= 0 && i == pk_idd)) ? 1U : 0U;
        if (on == s_am_idd_led_st[i]) continue;
        s_am_idd_led_st[i] = on;
        bool is_r = (i >= 22);
        uint32_t col = on ? (is_r ? 0xFF3B30U : 0x00E676U)
                          : (is_r ? 0x2A1012U : 0x0C2418U);
        lv_obj_set_style_bg_color(s_am_idd_leds[i], lv_color_hex(col), 0);
    }

    /* 5. VOLTAGE (30 LEDs, 30-60V; LOW green 40-45V, HIGH green 50-55V) */
    {
        float volts = s_am_volt_disp;
        int g_lo = high ? 19 : 9;
        int g_hi = high ? 24 : 14;
        float v_lo = high ? 50.0f : 40.0f;
        float v_hi = high ? 55.0f : 45.0f;
        int lit_v = 0;
        if (volts >= 30.0f) {
            lit_v = (int)(volts - 30.0f + 0.5f);
            if (lit_v < 1) lit_v = 1;
            if (lit_v > AM_VOLT_LEDS) lit_v = AM_VOLT_LEDS;
            if (volts < v_lo && lit_v > g_lo)           lit_v = g_lo;
            else if (volts >= v_lo && lit_v <= g_lo)    lit_v = g_lo + 1;
            if (volts <= v_hi && lit_v > g_hi + 1)      lit_v = g_hi + 1;
            else if (volts > v_hi && lit_v <= g_hi + 1) lit_v = g_hi + 2;
        }
        for (int i = 0; i < AM_VOLT_LEDS; i++) {
            if (!s_am_volt_leds[i]) continue;
            uint8_t on = (i < lit_v) ? 1U : 0U;
            if (on == s_am_volt_led_st[i]) continue;
            s_am_volt_led_st[i] = on;
            bool is_g = (i >= g_lo && i <= g_hi);
            uint32_t col = on ? (is_g ? 0x00E676U : 0xFFD54FU)
                              : (is_g ? 0x0C2418U : 0x29210CU);
            lv_obj_set_style_bg_color(s_am_volt_leds[i], lv_color_hex(col), 0);
        }
    }

    /* 6. TEMPERATURE (40 LEDs, 20-60 C) */
    {
        float tc = s_am_temp_disp;
        int lit_t = 0;
        if (tc >= 20.0f) {
            lit_t = (int)(tc - 20.0f + 0.5f);
            if (lit_t < 1) lit_t = 1;
            if (lit_t > AM_TEMP_LEDS) lit_t = AM_TEMP_LEDS;
            if (tc <= 30.0f && lit_t > 10)       lit_t = 10;
            else if (tc > 30.0f && lit_t <= 10)  lit_t = 11;
            if (tc <= 40.0f && lit_t > 20)       lit_t = 20;
            else if (tc > 40.0f && lit_t <= 20)  lit_t = 21;
            if (tc <= 45.0f && lit_t > 25)       lit_t = 25;
            else if (tc > 45.0f && lit_t <= 25)  lit_t = 26;
        }
        for (int i = 0; i < AM_TEMP_LEDS; i++) {
            if (!s_am_temp_leds[i]) continue;
            uint8_t on = (i < lit_t) ? 1U : 0U;
            if (on == s_am_temp_led_st[i]) continue;
            s_am_temp_led_st[i] = on;
            uint32_t col;
            if (on) col = (i >= 25) ? 0xFF3B30U : ((i >= 20) ? 0xFFD54FU : ((i >= 10) ? 0x00E676U : 0x42A5F5U));
            else    col = (i >= 25) ? 0x2A1012U : ((i >= 20) ? 0x29210CU : ((i >= 10) ? 0x0C2418U : 0x0E1F33U));
            lv_obj_set_style_bg_color(s_am_temp_leds[i], lv_color_hex(col), 0);
        }
    }

    /* 7. FAN (25 LEDs, 0-100%) */
    {
        float fan = s_am_fan_disp;
        if (fan < 0.0f) fan = 0.0f;
        if (fan > 100.0f) fan = 100.0f;
        int lit_f = 0;
        if (fan >= 0.5f) {
            lit_f = (int)((fan * (float)AM_FAN_LEDS) / 100.0f + 0.5f);
            if (lit_f < 1) lit_f = 1;
            if (lit_f > AM_FAN_LEDS) lit_f = AM_FAN_LEDS;
            if (fan <= 30.0f && lit_f > 8)       lit_f = 8;
            else if (fan > 30.0f && lit_f <= 8)  lit_f = 9;
            if (fan <= 60.0f && lit_f > 15)      lit_f = 15;
            else if (fan > 60.0f && lit_f <= 15) lit_f = 16;
            if (fan <= 70.0f && lit_f > 18)      lit_f = 18;
            else if (fan > 70.0f && lit_f <= 18) lit_f = 19;
        }
        for (int i = 0; i < AM_FAN_LEDS; i++) {
            if (!s_am_fan_leds[i]) continue;
            uint8_t on = (i < lit_f) ? 1U : 0U;
            if (on == s_am_fan_led_st[i]) continue;
            s_am_fan_led_st[i] = on;
            uint32_t col;
            if (on) col = (i >= 18) ? 0xFF3B30U : ((i >= 15) ? 0xFFD54FU : ((i >= 8) ? 0x00E676U : 0x42A5F5U));
            else    col = (i >= 18) ? 0x2A1012U : ((i >= 15) ? 0x29210CU : ((i >= 8) ? 0x0C2418U : 0x0E1F33U));
            lv_obj_set_style_bg_color(s_am_fan_leds[i], lv_color_hex(col), 0);
        }
    }
}

static void amp_mon_apply_scale(bool high_mode)
{
    int want = high_mode ? 1 : 0;
    if (want == s_am_scale_high_mode) return;
    s_am_scale_high_mode = want;

    if (s_am_lbl_apo_title) {
        lv_label_set_text(s_am_lbl_apo_title,
            high_mode ? "AMP OUTPUT (HIGH 0-550W)" : "AMP OUTPUT (LOW 0-450W)");
    }

    static const struct { uint16_t w; const char *txt; uint32_t col; } k_low[AMP_PO_TICKS] = {
        {   0, "0",   0x00E676 }, { 100, "100", 0x00E676 }, { 200, "200", 0x00E676 },
        { 300, "300", 0x00E676 }, { 360, "360", 0xFFD54F }, { 420, "420", 0xFF3B30 },
        { 450, NULL,  0xFF3B30 },
    };
    static const struct { uint16_t w; const char *txt; uint32_t col; } k_high[AMP_PO_TICKS] = {
        {   0, "0",   0x00E676 }, { 100, "100", 0x00E676 }, { 200, "200", 0x00E676 },
        { 300, "300", 0x00E676 }, { 420, "420", 0xFFD54F }, { 500, "500", 0xFF3B30 },
        { 550, NULL,  0xFF3B30 },
    };
    const uint16_t max_w = high_mode ? 550U : 450U;
    for (int i = 0; i < AMP_PO_TICKS; i++) {
        uint16_t w    = high_mode ? k_high[i].w   : k_low[i].w;
        const char *t = high_mode ? k_high[i].txt : k_low[i].txt;
        uint32_t col  = high_mode ? k_high[i].col : k_low[i].col;
        int tx = 21 + ((int)w * 447) / (int)max_w;
        if (s_am_apo_ticks[i]) {
            lv_obj_set_pos(s_am_apo_ticks[i], tx, 118);
            lv_obj_set_style_bg_color(s_am_apo_ticks[i], lv_color_hex(col), 0);
        }
        if (i < AMP_PO_TICKS - 1 && s_am_apo_tlbls[i] && t) {
            int lx = (i == 0) ? 20 : (tx - 17);
            lv_label_set_text(s_am_apo_tlbls[i], t);
            lv_obj_set_pos(s_am_apo_tlbls[i], lx, 125);
            lv_obj_set_style_text_color(s_am_apo_tlbls[i], lv_color_hex(col), 0);
        }
    }

    /* Recolor Voltage ticks to highlight active LOW (40-45V) or HIGH (50-55V) green band */
    static const uint16_t k_v_vals[AM_VOLT_TICKS] = { 30, 40, 45, 50, 55, 60 };
    for (int i = 0; i < AM_VOLT_TICKS; i++) {
        uint16_t v = k_v_vals[i];
        bool in_green = high_mode ? (v >= 50U && v <= 55U) : (v >= 40U && v <= 45U);
        uint32_t vc = in_green ? 0x00E676U : 0xFFD54FU;
        if (s_am_volt_ticks[i]) lv_obj_set_style_bg_color(s_am_volt_ticks[i], lv_color_hex(vc), 0);
        if (s_am_volt_tlbls[i]) lv_obj_set_style_text_color(s_am_volt_tlbls[i], lv_color_hex(vc), 0);
    }

    memset(s_am_apo_led_st,  0xFF, sizeof(s_am_apo_led_st));
    memset(s_am_volt_led_st, 0xFF, sizeof(s_am_volt_led_st));
    amp_mon_led_render_all();
}

static void amp_mon_render_vitals(const amp_status_t *st, uint32_t now_ms)
{
    if (!st || !s_amp_mon_cont) return;
    bool high_mode = (st->power_level != 0U);
    amp_mon_apply_scale(high_mode);

    /* Header badge & left-column accent */
    if (s_amp_mon_lbl_st && s_amp_mon_lbl_hdr && s_amp_mon_col_l) {
        const char *sname = "OFFLINE";
        uint32_t scol = 0x90A4AEU;
        uint32_t brd  = 0x283548U;
        if (st->state == AMP_STATE_OPERATE) {
            sname = high_mode ? "OPERATE  HIGH" : "OPERATE  LOW";
            scol = 0x00E676U; brd = 0x00E676U;
        } else if (st->state == AMP_STATE_STANDBY) {
            sname = high_mode ? "BYPASS  HIGH" : "BYPASS  LOW";
            scol = 0x26C6DAU; brd = 0x26C6DAU;
        } else if (st->state == AMP_STATE_WAIT) {
            sname = "WAIT";
            scol = 0xFFD54FU; brd = 0xFFD54FU;
        } else if (st->state == AMP_STATE_QUIESCENT) {
            sname = "QUIESCENT";
            scol = 0x42A5F5U; brd = 0x42A5F5U;
        }
        lv_label_set_text_fmt(s_amp_mon_lbl_st, "%s%s", sname,
                              (!st->ws_connected && st->state != AMP_STATE_OFFLINE) ? "~" : "");
        lv_obj_set_style_text_color(s_amp_mon_lbl_st, lv_color_hex(scol), 0);
        lv_obj_set_style_text_color(s_amp_mon_lbl_hdr, lv_color_hex(scol), 0);
        lv_obj_set_style_border_color(s_amp_mon_col_l, lv_color_hex(brd), 0);
    }

    /* 1. IDD CURRENT (0.1-6.0A; 60 FPS envelope + 2s zone-colored peak pip) */
    {
        float amps = (float)st->psu_amps_x10 * 0.1f;
        s_am_idd_target = amps;
        if (amps >= s_am_idd_env) {
            s_am_idd_env = amps;
            s_am_idd_hold_until_ms = now_ms + AM_IDD_HOLD_MS;
        }
        if (amps >= s_am_idd_pk) {
            s_am_idd_pk = amps;
            s_am_idd_pk_until_ms = now_ms + AM_PEAK_HOLD_MS;
        }
        if (s_am_lbl_idd) {
            uint32_t acol = (amps >= 4.5f) ? 0xFF3B30U : 0x00E676U;
            lv_label_set_text_fmt(s_am_lbl_idd, "%u.%u A",
                                  (unsigned)(st->psu_amps_x10 / 10U),
                                  (unsigned)(st->psu_amps_x10 % 10U));
            lv_obj_set_style_text_color(s_am_lbl_idd, lv_color_hex(acol), 0);
        }
    }

    /* 2. VOLTAGE (30-60V; smooth bidirectional glide) */
    {
        float volts = (float)st->psu_volts_x10 * 0.1f;
        float v_lo = high_mode ? 50.0f : 40.0f;
        float v_hi = high_mode ? 55.0f : 45.0f;
        s_am_volt_target = volts;
        if (s_am_lbl_volt) {
            uint32_t vcol = (st->psu_volts_x10 < 50U) ? 0x90A4AEU
                          : ((volts >= v_lo && volts <= v_hi) ? 0x00E676U : 0xFFD54FU);
            lv_label_set_text_fmt(s_am_lbl_volt, "%u.%u V",
                                  (unsigned)(st->psu_volts_x10 / 10U),
                                  (unsigned)(st->psu_volts_x10 % 10U));
            lv_obj_set_style_text_color(s_am_lbl_volt, lv_color_hex(vcol), 0);
        }
    }

    /* 3. TEMPERATURE (20-60 C) */
    {
        float tc = (float)st->temp_c_x10 * 0.1f;
        s_am_temp_target = tc;
        if (s_am_lbl_temp) {
            uint32_t tcol = (tc >= 46.0f) ? 0xFF3B30U
                          : ((tc > 40.0f) ? 0xFFD54FU : ((tc > 30.0f) ? 0x00E676U : 0x42A5F5U));
            int16_t raw_t = st->temp_c_x10;
            int t_whole = raw_t / 10;
            int t_frac  = (raw_t < 0 ? -raw_t : raw_t) % 10;
            lv_label_set_text_fmt(s_am_lbl_temp, "%d.%d C", t_whole, t_frac);
            lv_obj_set_style_text_color(s_am_lbl_temp, lv_color_hex(tcol), 0);
        }
    }

    /* 4. FAN (0-100%) */
    {
        uint8_t fan = (st->fan_pct > 100U) ? 100U : st->fan_pct;
        s_am_fan_target = (float)fan;
        if (s_am_lbl_fan) {
            uint32_t fcol = (fan > 70U) ? 0xFF3B30U
                          : ((fan > 60U) ? 0xFFD54FU : ((fan > 30U) ? 0x00E676U : 0x42A5F5U));
            lv_label_set_text_fmt(s_am_lbl_fan, "%u%%", (unsigned)fan);
            lv_obj_set_style_text_color(s_am_lbl_fan, lv_color_hex(fcol), 0);
        }
    }
}

static void amp_mon_render_rf_labels(uint16_t po_in, uint16_t swr_in,
                                     uint16_t rev_in, uint16_t in_x10_in,
                                     uint32_t now_ms)
{
    bool high_mode = (s_am_scale_high_mode != 0);
    bool scale_dirty = (s_am_scale_high_mode != s_am_lbl_scale_drawn);
    s_am_lbl_scale_drawn = s_am_scale_high_mode;

    uint16_t amb_w = high_mode ? 420U : 360U;
    uint16_t red_w = high_mode ? 500U : 420U;

    uint16_t held_apo = txt_peak_hold_update_ex(&s_ph_am_po, po_in, now_ms,
                                                AM_TXT_HOLD_MS, AM_TXT_DECAY_MS);
    if (s_am_lbl_apo && (held_apo != s_am_lbl_apo_drawn || scale_dirty)) {
        s_am_lbl_apo_drawn = held_apo;
        uint32_t apo_col = (held_apo > red_w) ? 0xFF3B30U : ((held_apo > amb_w) ? 0xFFD54FU : 0x00E676U);
        lv_label_set_text_fmt(s_am_lbl_apo, "%u W", (unsigned)held_apo);
        lv_obj_set_style_text_color(s_am_lbl_apo, lv_color_hex(apo_col), 0);
    }

    uint16_t pk_w = (s_am_po_pk > 0.5f) ? (uint16_t)(s_am_po_pk + 0.5f) : 0U;
    if (s_am_lbl_apk && (pk_w != s_am_lbl_apk_drawn || scale_dirty)) {
        s_am_lbl_apk_drawn = pk_w;
        uint32_t pk_col = (pk_w > red_w) ? 0xFF3B30U : ((pk_w > amb_w) ? 0xFFD54FU : 0x00E676U);
        lv_label_set_text_fmt(s_am_lbl_apk, "PK %u W", (unsigned)pk_w);
        lv_obj_set_style_text_color(s_am_lbl_apk, lv_color_hex(pk_w > 0U ? pk_col : 0x90A4AEU), 0);
    }

    uint16_t held_aswr = txt_peak_hold_update_ex(&s_ph_am_swr, swr_in, now_ms,
                                                 AM_TXT_HOLD_MS, AM_TXT_DECAY_MS);
    if (held_aswr < 100U) held_aswr = 100U;
    if (s_am_lbl_aswr && held_aswr != s_am_lbl_aswr_drawn) {
        s_am_lbl_aswr_drawn = held_aswr;
        uint32_t aswr_col = (held_aswr >= 200U) ? 0xFF3B30U : ((held_aswr >= 140U) ? 0xFFD54FU : 0x00E676U);
        if (held_aswr >= 999U) lv_label_set_text(s_am_lbl_aswr, "INF");
        else lv_label_set_text_fmt(s_am_lbl_aswr, "%u.%02u : 1",
                                   (unsigned)(held_aswr / 100U), (unsigned)(held_aswr % 100U));
        lv_obj_set_style_text_color(s_am_lbl_aswr, lv_color_hex(aswr_col), 0);
    }

    uint16_t held_arev = txt_peak_hold_update_ex(&s_ph_am_rev, rev_in, now_ms,
                                                 AM_TXT_HOLD_MS, AM_TXT_DECAY_MS);
    if (s_am_lbl_arev && held_arev != s_am_lbl_arev_drawn) {
        s_am_lbl_arev_drawn = held_arev;
        lv_label_set_text_fmt(s_am_lbl_arev, "REF %u.%uW",
                              (unsigned)(held_arev / 10U), (unsigned)(held_arev % 10U));
    }

    uint16_t held_in_x10 = txt_peak_hold_update_ex(&s_ph_am_in, in_x10_in, now_ms,
                                                   AM_TXT_HOLD_MS, AM_TXT_DECAY_MS);
    if (s_am_lbl_in && held_in_x10 != s_am_lbl_in_drawn) {
        s_am_lbl_in_drawn = held_in_x10;
        uint32_t in_col = (held_in_x10 >= 300U) ? 0xFF3B30U : ((held_in_x10 > 200U) ? 0xFFD54FU : 0x00E676U);
        lv_label_set_text_fmt(s_am_lbl_in, "%u.%u W",
                              (unsigned)(held_in_x10 / 10U), (unsigned)(held_in_x10 % 10U));
        lv_obj_set_style_text_color(s_am_lbl_in, lv_color_hex(in_col), 0);
    }
}

static void amp_mon_update_rf(const amp_status_t *st, uint32_t now_ms)
{
    if (!st || !s_in_amp_mon_view || !s_am_apo_leds[0]) return;
    bool high_mode = (st->power_level != 0U);
    amp_mon_apply_scale(high_mode);

    uint16_t out_w = (uint16_t)((st->out_fwd_x10 + 5U) / 10U);
    uint16_t pk_w  = (uint16_t)((st->out_fwd_peak_x10 + 5U) / 10U);
    float out_w_f  = (float)st->out_fwd_x10 * 0.1f;
    float pk_w_f   = (float)st->out_fwd_peak_x10 * 0.1f;

    float kick_w_f = out_w_f;
    uint16_t kick_w = out_w;
    if (st->out_fwd_peak_x10 > s_am_last_hw_pk_x10 && pk_w_f > kick_w_f) {
        kick_w_f = pk_w_f;
        kick_w = pk_w;
    }
    s_am_last_hw_pk_x10 = st->out_fwd_peak_x10;

    s_am_po_target = out_w_f;
    if (kick_w_f >= s_am_po_env) {
        s_am_po_env = kick_w_f;
        s_am_po_hold_until_ms = now_ms + AM_PO_HOLD_MS;
    }
    if (kick_w_f >= s_am_po_pk) {
        s_am_po_pk = kick_w_f;
        s_am_po_pk_until_ms = now_ms + AM_PEAK_HOLD_MS;
    }

    uint16_t swr = (st->swr_x100 < 100U) ? 100U : st->swr_x100;
    if (st->out_fwd_x10 > 0U) {
        s_am_swr_has_rf = true;
        float swr_f = (swr > 300U) ? 300.0f : (float)swr;
        s_am_swr_target = swr_f;
        if (swr_f >= s_am_swr_env) {
            s_am_swr_env = swr_f;
            s_am_swr_hold_until_ms = now_ms + AM_SWR_HOLD_MS;
        }
        if (swr_f >= s_am_swr_pk) {
            s_am_swr_pk = swr_f;
            s_am_swr_pk_until_ms = now_ms + AM_PEAK_HOLD_MS;
        }
    } else {
        s_am_swr_target = 100.0f;
    }

    float in_w_f = (float)st->in_fwd_x10 * 0.1f;
    s_am_in_target = in_w_f;
    if (in_w_f >= s_am_in_env) {
        s_am_in_env = in_w_f;
        s_am_in_hold_until_ms = now_ms + AM_IN_HOLD_MS;
    }
    if (in_w_f >= s_am_in_pk) {
        s_am_in_pk = in_w_f;
        s_am_in_pk_until_ms = now_ms + AM_PEAK_HOLD_MS;
    }

    s_am_txt_po_raw  = out_w;
    s_am_txt_swr_raw = (st->out_fwd_x10 > 0U) ? swr : 100U;
    s_am_txt_rev_raw = st->out_rev_x10;
    s_am_txt_in_raw  = st->in_fwd_x10;

    amp_mon_render_rf_labels(kick_w, s_am_txt_swr_raw, s_am_txt_rev_raw, s_am_txt_in_raw, now_ms);
    amp_mon_led_render_all();
}

static void amp_mon_step_bar(float target, float *env, float *disp,
                             uint32_t *hold_until_ms, uint32_t now_ms, float dt,
                             uint32_t hold_ms, float atk_ms, float dec_ms, float eps)
{
    if (target >= *env) {
        *env = target;
        *hold_until_ms = now_ms + hold_ms;
    } else if ((int32_t)(now_ms - *hold_until_ms) >= 0) {
        *env += (target - *env) * (1.0f - expf(-dt / dec_ms));
        if (fabsf(*env - target) < eps) *env = target;
    }
    float tau = (*env > *disp) ? atk_ms : AM_DISP_GLIDE_MS;
    *disp += (*env - *disp) * (1.0f - expf(-dt / tau));
    if (fabsf(*disp - *env) < eps) *disp = *env;
}

static void amp_mon_step_peak(float floor_val, float *pk, uint32_t *pk_until_ms,
                              uint32_t now_ms, float dt, float eps)
{
    if (floor_val >= *pk) {
        *pk = floor_val;
        *pk_until_ms = now_ms + AM_PEAK_HOLD_MS;
    } else if ((int32_t)(now_ms - *pk_until_ms) >= 0) {
        *pk += (floor_val - *pk) * (1.0f - expf(-dt / AM_PEAK_DEC_MS));
        if (fabsf(*pk - floor_val) < eps) *pk = floor_val;
    }
}

static void amp_mon_tick(uint32_t now_ms)
{
    uint32_t dt_ms = now_ms - s_am_last_tick_ms;
    if (dt_ms < 16U) return;
    s_am_last_tick_ms = now_ms;
    if (dt_ms > 100U) dt_ms = 100U;
    float dt = (float)dt_ms;

    /* 1. AMP OUTPUT */
    amp_mon_step_bar(s_am_po_target, &s_am_po_env, &s_am_po_disp,
                     &s_am_po_hold_until_ms, now_ms, dt,
                     AM_PO_HOLD_MS, AM_PO_ATK_MS, AM_PO_DEC_MS, 0.5f);
    amp_mon_step_peak(s_am_po_disp, &s_am_po_pk, &s_am_po_pk_until_ms, now_ms, dt, 0.5f);

    /* 2. AMP SWR */
    if (s_am_swr_target >= s_am_swr_env) {
        s_am_swr_env = s_am_swr_target;
        if (s_am_swr_has_rf) s_am_swr_hold_until_ms = now_ms + AM_SWR_HOLD_MS;
    } else if ((int32_t)(now_ms - s_am_swr_hold_until_ms) >= 0) {
        s_am_swr_env += (s_am_swr_target - s_am_swr_env) * (1.0f - expf(-dt / AM_SWR_DEC_MS));
        if (fabsf(s_am_swr_env - s_am_swr_target) < 0.4f) s_am_swr_env = s_am_swr_target;
    }
    float tau_swr = (s_am_swr_env > s_am_swr_disp) ? AM_SWR_ATK_MS : AM_DISP_GLIDE_MS;
    s_am_swr_disp += (s_am_swr_env - s_am_swr_disp) * (1.0f - expf(-dt / tau_swr));
    if (fabsf(s_am_swr_disp - s_am_swr_env) < 0.4f) s_am_swr_disp = s_am_swr_env;
    if (s_am_po_disp <= 1.0f && s_am_po_target <= 1.0f && s_am_swr_disp <= 100.5f) {
        s_am_swr_has_rf = false;
    }
    amp_mon_step_peak(s_am_swr_has_rf ? s_am_swr_disp : 100.0f,
                      &s_am_swr_pk, &s_am_swr_pk_until_ms, now_ms, dt, 0.4f);

    /* 3. INPUT POWER */
    amp_mon_step_bar(s_am_in_target, &s_am_in_env, &s_am_in_disp,
                     &s_am_in_hold_until_ms, now_ms, dt,
                     AM_IN_HOLD_MS, AM_IN_ATK_MS, AM_IN_DEC_MS, 0.12f);
    amp_mon_step_peak(s_am_in_disp, &s_am_in_pk, &s_am_in_pk_until_ms, now_ms, dt, 0.12f);

    /* 4. IDD CURRENT */
    amp_mon_step_bar(s_am_idd_target, &s_am_idd_env, &s_am_idd_disp,
                     &s_am_idd_hold_until_ms, now_ms, dt,
                     AM_IDD_HOLD_MS, AM_IDD_ATK_MS, AM_IDD_DEC_MS, 0.03f);
    amp_mon_step_peak(s_am_idd_disp, &s_am_idd_pk, &s_am_idd_pk_until_ms, now_ms, dt, 0.03f);

    /* 5. FAN, TEMPERATURE, VOLTAGE smooth glide */
    float a_v = 1.0f - expf(-dt / AM_VOLT_GLIDE_MS);
    s_am_volt_disp += (s_am_volt_target - s_am_volt_disp) * a_v;
    if (fabsf(s_am_volt_disp - s_am_volt_target) < 0.05f) s_am_volt_disp = s_am_volt_target;

    float a_th = 1.0f - expf(-dt / AM_THERM_GLIDE_MS);
    s_am_temp_disp += (s_am_temp_target - s_am_temp_disp) * a_th;
    if (fabsf(s_am_temp_disp - s_am_temp_target) < 0.05f) s_am_temp_disp = s_am_temp_target;

    s_am_fan_disp += (s_am_fan_target - s_am_fan_disp) * a_th;
    if (fabsf(s_am_fan_disp - s_am_fan_target) < 0.1f) s_am_fan_disp = s_am_fan_target;

    /* Continuously step RF text peak-hold readouts so labels settle cleanly to 0 after unkey */
    amp_mon_render_rf_labels(s_am_txt_po_raw, s_am_txt_swr_raw, s_am_txt_rev_raw, s_am_txt_in_raw, now_ms);
    amp_mon_led_render_all();
}

static void set_amp_mon_overlay(bool open)
{
    if (!s_amp_mon_cont || !s_tab_cont || !s_grid_cont) return;
    if (s_in_amp_mon_view == open) return;
    s_in_amp_mon_view = open;

    if (open) {
        if (s_in_mode_view) {
            s_in_mode_view = false;
            if (s_mode_cont) lv_obj_add_flag(s_mode_cont, LV_OBJ_FLAG_HIDDEN);
        }
        if (s_in_freq_view) {
            s_in_freq_view = false;
            if (s_freq_cont) lv_obj_add_flag(s_freq_cont, LV_OBJ_FLAG_HIDDEN);
        }
        if (s_in_ameter_view) set_ameter_overlay(false);
        if (s_in_qrm_view)    set_qrm_overlay(false);
        if (s_in_scope_view)  set_scope_overlay(false);
        if (s_tx_cont) lv_obj_add_flag(s_tx_cont, LV_OBJ_FLAG_HIDDEN);
        s_in_tx_view = false;

        lv_obj_add_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_amp_mon_cont, LV_OBJ_FLAG_HIDDEN);

        uint32_t now_ms = lv_tick_get();
        const amp_status_t *ast = amp_client_get_status();

        s_am_po_target = 0.0f; s_am_po_env = 0.0f; s_am_po_disp = 0.0f;
        s_am_po_pk = 0.0f; s_am_po_pk_until_ms = now_ms;
        s_am_last_hw_pk_x10 = 0; s_am_po_hold_until_ms = now_ms;

        s_am_swr_target = 100.0f; s_am_swr_env = 100.0f; s_am_swr_disp = 100.0f;
        s_am_swr_pk = 100.0f; s_am_swr_pk_until_ms = now_ms;
        s_am_swr_has_rf = false; s_am_swr_hold_until_ms = now_ms;

        s_am_in_target = 0.0f; s_am_in_env = 0.0f; s_am_in_disp = 0.0f;
        s_am_in_pk = 0.0f; s_am_in_pk_until_ms = now_ms;
        s_am_in_hold_until_ms = now_ms;

        float cur_a = ast ? ((float)ast->psu_amps_x10 * 0.1f) : 0.0f;
        float cur_v = ast ? ((float)ast->psu_volts_x10 * 0.1f) : 0.0f;
        float cur_t = ast ? ((float)ast->temp_c_x10 * 0.1f) : 0.0f;
        float cur_f = ast ? (float)((ast->fan_pct > 100U) ? 100U : ast->fan_pct) : 0.0f;
        s_am_idd_target = cur_a; s_am_idd_env = cur_a; s_am_idd_disp = cur_a;
        s_am_idd_pk = cur_a; s_am_idd_pk_until_ms = now_ms; s_am_idd_hold_until_ms = now_ms;
        s_am_volt_target = cur_v; s_am_volt_disp = cur_v;
        s_am_temp_target = cur_t; s_am_temp_disp = cur_t;
        s_am_fan_target  = cur_f; s_am_fan_disp  = cur_f;

        s_am_txt_po_raw  = 0;
        s_am_txt_swr_raw = 100U;
        s_am_txt_rev_raw = 0;
        s_am_txt_in_raw  = 0;
        s_am_lbl_apo_drawn   = 0xFFFFU;
        s_am_lbl_apk_drawn   = 0xFFFFU;
        s_am_lbl_aswr_drawn  = 0xFFFFU;
        s_am_lbl_arev_drawn  = 0xFFFFU;
        s_am_lbl_in_drawn    = 0xFFFFU;
        s_am_lbl_scale_drawn = -1;

        s_am_last_tick_ms = now_ms;
        txt_peak_hold_reset(&s_ph_am_po,  0.0f,   now_ms);
        txt_peak_hold_reset(&s_ph_am_swr, 100.0f, now_ms);
        txt_peak_hold_reset(&s_ph_am_rev, 0.0f,   now_ms);
        txt_peak_hold_reset(&s_ph_am_in,  0.0f,   now_ms);
        memset(s_am_apo_led_st,  0xFF, sizeof(s_am_apo_led_st));
        memset(s_am_aswr_led_st, 0xFF, sizeof(s_am_aswr_led_st));
        memset(s_am_in_led_st,   0xFF, sizeof(s_am_in_led_st));
        memset(s_am_volt_led_st, 0xFF, sizeof(s_am_volt_led_st));
        memset(s_am_idd_led_st,  0xFF, sizeof(s_am_idd_led_st));
        memset(s_am_temp_led_st, 0xFF, sizeof(s_am_temp_led_st));
        memset(s_am_fan_led_st,  0xFF, sizeof(s_am_fan_led_st));
        if (ast) {
            amp_mon_render_vitals(ast, now_ms);
            amp_mon_update_rf(ast, now_ms);
        }
    } else {
        lv_obj_add_flag(s_amp_mon_cont, LV_OBJ_FLAG_HIDDEN);
        if (!s_in_tx_view && !s_in_ameter_view && !s_in_qrm_view && !s_in_scope_view && !s_in_mode_view && !s_in_freq_view) {
            lv_obj_remove_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
        }
    }
    s_prev_amp_ui_state = -1;
    ui_panel_update_amp_state(amp_client_get_status());
}

static lv_obj_t *amp_mon_make_track(lv_obj_t *parent, int x, int y, int w, int h)
{
    lv_obj_t *trk = lv_obj_create(parent);
    lv_obj_set_size(trk, w, h);
    lv_obj_set_pos(trk, x, y);
    lv_obj_set_style_bg_color(trk, lv_color_hex(0x080B10), 0);
    lv_obj_set_style_border_color(trk, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_border_width(trk, 1, 0);
    lv_obj_set_style_radius(trk, 6, 0);
    lv_obj_set_style_pad_all(trk, 0, 0);
    lv_obj_remove_flag(trk, LV_OBJ_FLAG_SCROLLABLE);
    return trk;
}

static void amp_mon_add_tick(lv_obj_t *parent, int tx, int ty, int tw, int th,
                             const char *txt, int lx, int ly, int lw,
                             lv_text_align_t align, uint32_t col,
                             lv_obj_t **out_tk, lv_obj_t **out_lb)
{
    lv_obj_t *tk = lv_obj_create(parent);
    lv_obj_set_size(tk, tw, th);
    lv_obj_set_pos(tk, tx, ty);
    lv_obj_set_style_bg_color(tk, lv_color_hex(col), 0);
    lv_obj_set_style_border_width(tk, 0, 0);
    lv_obj_set_style_radius(tk, 0, 0);
    lv_obj_set_style_pad_all(tk, 0, 0);
    lv_obj_remove_flag(tk, LV_OBJ_FLAG_SCROLLABLE);
    if (out_tk) *out_tk = tk;

    if (txt) {
        lv_obj_t *lb = lv_label_create(parent);
        lv_label_set_text(lb, txt);
        lv_obj_set_width(lb, lw);
        lv_obj_set_style_text_align(lb, align, 0);
        lv_obj_set_style_text_font(lb, UI_FONT_14, 0);
        lv_obj_set_style_text_color(lb, lv_color_hex(col), 0);
        lv_obj_set_pos(lb, lx, ly);
        if (out_lb) *out_lb = lb;
    }
}

static void build_amp_mon_overlay(lv_obj_t *scr)
{
    s_amp_mon_cont = lv_obj_create(scr);
    lv_obj_set_size(s_amp_mon_cont, 1004, 474);
    lv_obj_align(s_amp_mon_cont, LV_ALIGN_TOP_MID, 0, 76);
    lv_obj_set_style_bg_color(s_amp_mon_cont, lv_color_hex(0x0D1117), 0);
    lv_obj_set_style_border_width(s_amp_mon_cont, 0, 0);
    lv_obj_set_style_pad_all(s_amp_mon_cont, 0, 0);
    lv_obj_remove_flag(s_amp_mon_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_amp_mon_cont, LV_OBJ_FLAG_HIDDEN);

    /* LEFT COLUMN: RF METERING (AMP OUTPUT, SWR, LOG INPUT POWER) */
    s_amp_mon_col_l = lv_obj_create(s_amp_mon_cont);
    lv_obj_set_size(s_amp_mon_col_l, 494, 470);
    lv_obj_set_pos(s_amp_mon_col_l, 0, 2);
    lv_obj_set_style_bg_color(s_amp_mon_col_l, lv_color_hex(0x141A24), 0);
    lv_obj_set_style_border_color(s_amp_mon_col_l, lv_color_hex(0x283548), 0);
    lv_obj_set_style_border_width(s_amp_mon_col_l, 2, 0);
    lv_obj_set_style_radius(s_amp_mon_col_l, 12, 0);
    lv_obj_set_style_pad_all(s_amp_mon_col_l, 0, 0);
    lv_obj_remove_flag(s_amp_mon_col_l, LV_OBJ_FLAG_SCROLLABLE);

    s_amp_mon_lbl_hdr = lv_label_create(s_amp_mon_col_l);
    lv_label_set_text(s_amp_mon_lbl_hdr, "LINEAR  VENTURE 500/H");
    lv_obj_set_style_text_color(s_amp_mon_lbl_hdr, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_amp_mon_lbl_hdr, UI_FONT_18, 0);
    lv_obj_set_pos(s_amp_mon_lbl_hdr, 20, 12);

    s_amp_mon_lbl_st = lv_label_create(s_amp_mon_col_l);
    lv_label_set_text(s_amp_mon_lbl_st, "OFFLINE");
    lv_obj_set_style_text_color(s_amp_mon_lbl_st, lv_color_hex(0x90A4AE), 0);
    lv_obj_set_style_text_font(s_amp_mon_lbl_st, UI_FONT_14, 0);
    lv_obj_align(s_amp_mon_lbl_st, LV_ALIGN_TOP_RIGHT, -20, 15);

    /* L1: AMP OUTPUT (30 LEDs, LOW 0-450W / HIGH 0-550W) */
    s_am_lbl_apo_title = lv_label_create(s_amp_mon_col_l);
    lv_label_set_text(s_am_lbl_apo_title, "AMP OUTPUT (HIGH 0-550W)");
    lv_obj_set_style_text_color(s_am_lbl_apo_title, lv_color_hex(0xB0BEC5), 0);
    lv_obj_set_style_text_font(s_am_lbl_apo_title, UI_FONT_14, 0);
    lv_obj_set_pos(s_am_lbl_apo_title, 20, 56);

    s_am_lbl_apk = lv_label_create(s_amp_mon_col_l);
    lv_label_set_text(s_am_lbl_apk, "PK 0 W");
    lv_obj_set_style_text_color(s_am_lbl_apk, lv_color_hex(0x90A4AE), 0);
    lv_obj_set_style_text_font(s_am_lbl_apk, UI_FONT_14, 0);
    lv_obj_align(s_am_lbl_apk, LV_ALIGN_TOP_RIGHT, -138, 56);

    s_am_lbl_apo = lv_label_create(s_amp_mon_col_l);
    lv_label_set_text(s_am_lbl_apo, "0 W");
    lv_obj_set_style_text_color(s_am_lbl_apo, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_am_lbl_apo, UI_FONT_28, 0);
    lv_obj_align(s_am_lbl_apo, LV_ALIGN_TOP_RIGHT, -20, 48);

    lv_obj_t *t_apo = amp_mon_make_track(s_amp_mon_col_l, 19, 86, 452, 30);
    for (int i = 0; i < AMP_PO_LEDS; i++) {
        lv_obj_t *seg = lv_obj_create(t_apo);
        lv_obj_set_size(seg, 12, 22);
        lv_obj_set_pos(seg, 2 + i * 15, 3);
        lv_obj_set_style_bg_color(seg, lv_color_hex(0x0C2418), 0);
        lv_obj_set_style_border_width(seg, 0, 0);
        lv_obj_set_style_radius(seg, 2, 0);
        lv_obj_set_style_pad_all(seg, 0, 0);
        lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
        s_am_apo_leds[i] = seg;
        s_am_apo_led_st[i] = 0xFFU;
    }
    for (int i = 0; i < AMP_PO_TICKS; i++) {
        amp_mon_add_tick(s_amp_mon_col_l, 21, 118, 2, (i < AMP_PO_TICKS - 1) ? 6 : 5,
                         (i < AMP_PO_TICKS - 1) ? "0" : NULL, 21, 125, 36,
                         (i == 0) ? LV_TEXT_ALIGN_LEFT : LV_TEXT_ALIGN_CENTER,
                         0x00E676U, &s_am_apo_ticks[i],
                         (i < AMP_PO_TICKS - 1) ? &s_am_apo_tlbls[i] : NULL);
    }

    /* L2: AMP SWR (20 LEDs, 1.0-3.0) */
    lv_obj_t *lbl_swr_t = lv_label_create(s_amp_mon_col_l);
    lv_label_set_text(lbl_swr_t, "AMP SWR (1.0-3.0)");
    lv_obj_set_style_text_color(lbl_swr_t, lv_color_hex(0xB0BEC5), 0);
    lv_obj_set_style_text_font(lbl_swr_t, UI_FONT_14, 0);
    lv_obj_set_pos(lbl_swr_t, 20, 190);

    s_am_lbl_arev = lv_label_create(s_amp_mon_col_l);
    lv_label_set_text(s_am_lbl_arev, "REF 0.0W");
    lv_obj_set_style_text_color(s_am_lbl_arev, lv_color_hex(0x90A4AE), 0);
    lv_obj_set_style_text_font(s_am_lbl_arev, UI_FONT_14, 0);
    lv_obj_align(s_am_lbl_arev, LV_ALIGN_TOP_RIGHT, -138, 190);

    s_am_lbl_aswr = lv_label_create(s_amp_mon_col_l);
    lv_label_set_text(s_am_lbl_aswr, "1.00 : 1");
    lv_obj_set_style_text_color(s_am_lbl_aswr, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_am_lbl_aswr, UI_FONT_28, 0);
    lv_obj_align(s_am_lbl_aswr, LV_ALIGN_TOP_RIGHT, -20, 182);

    lv_obj_t *t_swr = amp_mon_make_track(s_amp_mon_col_l, 19, 220, 452, 30);
    for (int i = 0; i < AMP_SWR_LEDS; i++) {
        uint32_t dim_c = (i >= 10) ? 0x2A1012U : ((i >= 4) ? 0x29210CU : 0x0C2418U);
        lv_obj_t *seg = lv_obj_create(t_swr);
        lv_obj_set_size(seg, 20, 22);
        lv_obj_set_pos(seg, 6 + i * 22, 3);
        lv_obj_set_style_bg_color(seg, lv_color_hex(dim_c), 0);
        lv_obj_set_style_border_width(seg, 0, 0);
        lv_obj_set_style_radius(seg, 2, 0);
        lv_obj_set_style_pad_all(seg, 0, 0);
        lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
        s_am_aswr_leds[i] = seg;
        s_am_aswr_led_st[i] = 0xFFU;
    }
    {
        static const struct { int seg; const char *txt; uint32_t col; int am; } k_st[5] = {
            { 0, "1.0", 0x00E676, 0 }, { 4, "1.4", 0xFFD54F, 1 }, { 10, "2.0", 0xFF3B30, 1 },
            { 15, "2.5", 0xFF3B30, 1 }, { 20, "3.0", 0xFF3B30, 2 },
        };
        for (int i = 0; i < 5; i++) {
            int tx = 25 + k_st[i].seg * 22 - (k_st[i].seg > 0 ? 1 : 0) - (k_st[i].seg == AMP_SWR_LEDS ? 1 : 0);
            int lx = (k_st[i].am == 0) ? 24 : ((k_st[i].am == 2) ? (464 - 32) : (tx - 15));
            lv_text_align_t al = (k_st[i].am == 0) ? LV_TEXT_ALIGN_LEFT
                               : ((k_st[i].am == 2) ? LV_TEXT_ALIGN_RIGHT : LV_TEXT_ALIGN_CENTER);
            amp_mon_add_tick(s_amp_mon_col_l, tx, 252, 2, 6, k_st[i].txt, lx, 259, 32, al, k_st[i].col, NULL, NULL);
        }
    }

    /* L3: INPUT POWER (40 log LEDs, 1-40W: Green 1-20W [L1-28], Yellow 21-29W [L29-34], Red 30+ [L35-40]) */
    lv_obj_t *lbl_in_t = lv_label_create(s_amp_mon_col_l);
    lv_label_set_text(lbl_in_t, "INPUT POWER");
    lv_obj_set_style_text_color(lbl_in_t, lv_color_hex(0xB0BEC5), 0);
    lv_obj_set_style_text_font(lbl_in_t, UI_FONT_14, 0);
    lv_obj_set_pos(lbl_in_t, 20, 324);

    s_am_lbl_in = lv_label_create(s_amp_mon_col_l);
    lv_label_set_text(s_am_lbl_in, "0.0 W");
    lv_obj_set_style_text_color(s_am_lbl_in, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_am_lbl_in, UI_FONT_28, 0);
    lv_obj_align(s_am_lbl_in, LV_ALIGN_TOP_RIGHT, -20, 316);

    lv_obj_t *t_in = amp_mon_make_track(s_amp_mon_col_l, 19, 354, 452, 30);
    for (int i = 0; i < AM_IN_LEDS; i++) {
        uint32_t dim_c = (i >= 34) ? 0x2A1012U : ((i >= 28) ? 0x29210CU : 0x0C2418U);
        lv_obj_t *seg = lv_obj_create(t_in);
        lv_obj_set_size(seg, 9, 22);
        lv_obj_set_pos(seg, 6 + i * 11, 3);
        lv_obj_set_style_bg_color(seg, lv_color_hex(dim_c), 0);
        lv_obj_set_style_border_width(seg, 0, 0);
        lv_obj_set_style_radius(seg, 2, 0);
        lv_obj_set_style_pad_all(seg, 0, 0);
        lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
        s_am_in_leds[i] = seg;
        s_am_in_led_st[i] = 0xFFU;
    }
    {
        static const struct { float w; const char *txt; uint32_t col; int am; } k_it[7] = {
            {  0.0f, "0",  0x00E676, 0 }, {  5.0f, "5",  0x00E676, 1 }, { 10.0f, "10", 0x00E676, 1 },
            { 15.0f, "15", 0x00E676, 1 }, { 20.0f, "20", 0x00E676, 1 }, { 30.0f, "30", 0xFF3B30, 1 },
            { 40.0f, "40", 0xFF3B30, 2 },
        };
        const float k_denom = 1.79175947f; /* ln(6) */
        for (int i = 0; i < 7; i++) {
            float pos = (40.0f * logf(1.0f + k_it[i].w / 8.0f)) / k_denom;
            int tx = 25 + (int)(pos * 11.0f + 0.5f) - (k_it[i].w > 0.0f ? 1 : 0) - (k_it[i].w >= 40.0f ? 1 : 0);
            int lx = (k_it[i].am == 0) ? 24 : ((k_it[i].am == 2) ? (463 - 30) : (tx - 14));
            lv_text_align_t al = (k_it[i].am == 0) ? LV_TEXT_ALIGN_LEFT
                               : ((k_it[i].am == 2) ? LV_TEXT_ALIGN_RIGHT : LV_TEXT_ALIGN_CENTER);
            amp_mon_add_tick(s_amp_mon_col_l, tx, 386, 2, 6, k_it[i].txt, lx, 393, 30, al, k_it[i].col, NULL, NULL);
        }
    }

    /* RIGHT COLUMN: PSU & THERMAL (IDD, FAN, TEMPERATURE, VOLTAGE) */
    lv_obj_t *col_r = lv_obj_create(s_amp_mon_cont);
    lv_obj_set_size(col_r, 494, 470);
    lv_obj_set_pos(col_r, 510, 2);
    lv_obj_set_style_bg_color(col_r, lv_color_hex(0x141A24), 0);
    lv_obj_set_style_border_color(col_r, lv_color_hex(0x283548), 0);
    lv_obj_set_style_border_width(col_r, 1, 0);
    lv_obj_set_style_radius(col_r, 12, 0);
    lv_obj_set_style_pad_all(col_r, 0, 0);
    lv_obj_remove_flag(col_r, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *rhdr = lv_label_create(col_r);
    lv_label_set_text(rhdr, "PSU & THERMAL");
    lv_obj_set_style_text_color(rhdr, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(rhdr, UI_FONT_18, 0);
    lv_obj_set_pos(rhdr, 20, 12);

    lv_obj_t *btn_cls = lv_button_create(col_r);
    lv_obj_set_size(btn_cls, 90, 30);
    lv_obj_align(btn_cls, LV_ALIGN_TOP_RIGHT, -14, 8);
    lv_obj_set_style_bg_color(btn_cls, lv_color_hex(0x263143), 0);
    lv_obj_set_style_border_width(btn_cls, 1, 0);
    lv_obj_set_style_border_color(btn_cls, lv_color_hex(0x455A64), 0);
    lv_obj_set_style_radius(btn_cls, 6, 0);
    lv_obj_set_style_pad_all(btn_cls, 0, 0);
    lv_obj_add_event_cb(btn_cls, amp_mon_close_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *l_cls = lv_label_create(btn_cls);
    lv_label_set_text(l_cls, LV_SYMBOL_CLOSE " CLOSE");
    lv_obj_set_style_text_color(l_cls, lv_color_hex(0xCFD8DC), 0);
    lv_obj_set_style_text_font(l_cls, UI_FONT_14, 0);
    lv_obj_center(l_cls);

    /* R1 (TOP): IDD CURRENT (0.1-6.0A, 30 LEDs, 0.2 A/LED; Red >= 4.5A, Green otherwise) */
    lv_obj_t *lbl_at = lv_label_create(col_r);
    lv_label_set_text(lbl_at, "IDD CURRENT (0.1-6.0A)");
    lv_obj_set_style_text_color(lbl_at, lv_color_hex(0xB0BEC5), 0);
    lv_obj_set_style_text_font(lbl_at, UI_FONT_14, 0);
    lv_obj_set_pos(lbl_at, 20, 54);

    s_am_lbl_idd = lv_label_create(col_r);
    lv_label_set_text(s_am_lbl_idd, "0.0 A");
    lv_obj_set_style_text_color(s_am_lbl_idd, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_am_lbl_idd, UI_FONT_24, 0);
    lv_obj_align(s_am_lbl_idd, LV_ALIGN_TOP_RIGHT, -20, 48);

    lv_obj_t *t_a = amp_mon_make_track(col_r, 19, 78, 452, 26);
    for (int i = 0; i < AM_IDD_LEDS; i++) {
        uint32_t dim_c = (i >= 22) ? 0x2A1012U : 0x0C2418U;
        lv_obj_t *seg = lv_obj_create(t_a);
        lv_obj_set_size(seg, 12, 18);
        lv_obj_set_pos(seg, 2 + i * 15, 3);
        lv_obj_set_style_bg_color(seg, lv_color_hex(dim_c), 0);
        lv_obj_set_style_border_width(seg, 0, 0);
        lv_obj_set_style_radius(seg, 2, 0);
        lv_obj_set_style_pad_all(seg, 0, 0);
        lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
        s_am_idd_leds[i] = seg;
        s_am_idd_led_st[i] = 0xFFU;
    }
    {
        static const struct { int a10; const char *txt; uint32_t col; int am; } k_at[8] = {
            { 0, "0", 0x00E676, 0 }, { 10, "1", 0x00E676, 1 }, { 20, "2", 0x00E676, 1 },
            { 30, "3", 0x00E676, 1 }, { 40, "4", 0x00E676, 1 }, { 45, "4.5", 0xFF3B30, 1 },
            { 50, "5", 0xFF3B30, 1 }, { 60, "6", 0xFF3B30, 2 },
        };
        for (int i = 0; i < 8; i++) {
            int tx = 21 + (k_at[i].a10 * 447) / 60;
            if (k_at[i].a10 == 60) tx -= 1;
            int lx = (k_at[i].am == 0) ? 20 : ((k_at[i].am == 2) ? (468 - 26) : (tx - 14));
            lv_text_align_t al = (k_at[i].am == 0) ? LV_TEXT_ALIGN_LEFT
                               : ((k_at[i].am == 2) ? LV_TEXT_ALIGN_RIGHT : LV_TEXT_ALIGN_CENTER);
            amp_mon_add_tick(col_r, tx, 106, 2, 5, k_at[i].txt, lx, 112, 28, al, k_at[i].col, NULL, NULL);
        }
    }

    /* R2: FAN (0-100%, 25 LEDs; Blue 0-30, Green 31-60, Yellow 61-70, Red 71+) */
    lv_obj_t *lbl_ft = lv_label_create(col_r);
    lv_label_set_text(lbl_ft, "FAN (0-100%)");
    lv_obj_set_style_text_color(lbl_ft, lv_color_hex(0xB0BEC5), 0);
    lv_obj_set_style_text_font(lbl_ft, UI_FONT_14, 0);
    lv_obj_set_pos(lbl_ft, 20, 158);

    s_am_lbl_fan = lv_label_create(col_r);
    lv_label_set_text(s_am_lbl_fan, "0%");
    lv_obj_set_style_text_color(s_am_lbl_fan, lv_color_hex(0x42A5F5), 0);
    lv_obj_set_style_text_font(s_am_lbl_fan, UI_FONT_24, 0);
    lv_obj_align(s_am_lbl_fan, LV_ALIGN_TOP_RIGHT, -20, 152);

    lv_obj_t *t_f = amp_mon_make_track(col_r, 19, 182, 452, 26);
    for (int i = 0; i < AM_FAN_LEDS; i++) {
        uint32_t dim_c = (i >= 18) ? 0x2A1012U : ((i >= 15) ? 0x29210CU : ((i >= 8) ? 0x0C2418U : 0x0E1F33U));
        lv_obj_t *seg = lv_obj_create(t_f);
        lv_obj_set_size(seg, 15, 18);
        lv_obj_set_pos(seg, 2 + i * 18, 3);
        lv_obj_set_style_bg_color(seg, lv_color_hex(dim_c), 0);
        lv_obj_set_style_border_width(seg, 0, 0);
        lv_obj_set_style_radius(seg, 2, 0);
        lv_obj_set_style_pad_all(seg, 0, 0);
        lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
        s_am_fan_leds[i] = seg;
        s_am_fan_led_st[i] = 0xFFU;
    }
    {
        static const struct { int pct; const char *txt; uint32_t col; int am; } k_ft[5] = {
            { 0, "0", 0x42A5F5, 0 }, { 30, "30", 0x42A5F5, 1 }, { 60, "60", 0x00E676, 1 },
            { 70, "70", 0xFFD54F, 1 }, { 100, "100", 0xFF3B30, 2 },
        };
        for (int i = 0; i < 5; i++) {
            int tx = 21 + (k_ft[i].pct * 447) / 100;
            if (k_ft[i].pct == 100) tx -= 1;
            int lx = (k_ft[i].am == 0) ? 20 : ((k_ft[i].am == 2) ? (468 - 32) : (tx - 14));
            lv_text_align_t al = (k_ft[i].am == 0) ? LV_TEXT_ALIGN_LEFT
                               : ((k_ft[i].am == 2) ? LV_TEXT_ALIGN_RIGHT : LV_TEXT_ALIGN_CENTER);
            amp_mon_add_tick(col_r, tx, 210, 2, 5, k_ft[i].txt, lx, 216, 32, al, k_ft[i].col, NULL, NULL);
        }
    }

    /* R3: TEMPERATURE (20-60 C, 40 LEDs; Blue 20-30, Green 31-40, Yellow 41-45, Red 46+) */
    lv_obj_t *lbl_tt = lv_label_create(col_r);
    lv_label_set_text(lbl_tt, "TEMPERATURE (20-60 C)");
    lv_obj_set_style_text_color(lbl_tt, lv_color_hex(0xB0BEC5), 0);
    lv_obj_set_style_text_font(lbl_tt, UI_FONT_14, 0);
    lv_obj_set_pos(lbl_tt, 20, 262);

    s_am_lbl_temp = lv_label_create(col_r);
    lv_label_set_text(s_am_lbl_temp, "0.0 C");
    lv_obj_set_style_text_color(s_am_lbl_temp, lv_color_hex(0x42A5F5), 0);
    lv_obj_set_style_text_font(s_am_lbl_temp, UI_FONT_24, 0);
    lv_obj_align(s_am_lbl_temp, LV_ALIGN_TOP_RIGHT, -20, 256);

    lv_obj_t *t_tp = amp_mon_make_track(col_r, 19, 286, 452, 26);
    for (int i = 0; i < AM_TEMP_LEDS; i++) {
        uint32_t dim_c = (i >= 25) ? 0x2A1012U : ((i >= 20) ? 0x29210CU : ((i >= 10) ? 0x0C2418U : 0x0E1F33U));
        lv_obj_t *seg = lv_obj_create(t_tp);
        lv_obj_set_size(seg, 9, 18);
        lv_obj_set_pos(seg, 6 + i * 11, 3);
        lv_obj_set_style_bg_color(seg, lv_color_hex(dim_c), 0);
        lv_obj_set_style_border_width(seg, 0, 0);
        lv_obj_set_style_radius(seg, 2, 0);
        lv_obj_set_style_pad_all(seg, 0, 0);
        lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
        s_am_temp_leds[i] = seg;
        s_am_temp_led_st[i] = 0xFFU;
    }
    {
        static const struct { int c; const char *txt; uint32_t col; int am; } k_tt[5] = {
            { 20, "20", 0x42A5F5, 0 }, { 30, "30", 0x42A5F5, 1 }, { 40, "40", 0x00E676, 1 },
            { 45, "45", 0xFFD54F, 1 }, { 60, "60", 0xFF3B30, 2 },
        };
        for (int i = 0; i < 5; i++) {
            int seg_i = k_tt[i].c - 20;
            int tx = 25 + seg_i * 11 - (seg_i > 0 ? 1 : 0) - (seg_i == AM_TEMP_LEDS ? 1 : 0);
            int lx = (k_tt[i].am == 0) ? 24 : ((k_tt[i].am == 2) ? (463 - 28) : (tx - 13));
            lv_text_align_t al = (k_tt[i].am == 0) ? LV_TEXT_ALIGN_LEFT
                               : ((k_tt[i].am == 2) ? LV_TEXT_ALIGN_RIGHT : LV_TEXT_ALIGN_CENTER);
            amp_mon_add_tick(col_r, tx, 314, 2, 5, k_tt[i].txt, lx, 320, 28, al, k_tt[i].col, NULL, NULL);
        }
    }

    /* R4: VOLTAGE (30-60V, 30 LEDs; LOW green 40-45V, HIGH green 50-55V) */
    lv_obj_t *lbl_vt = lv_label_create(col_r);
    lv_label_set_text(lbl_vt, "VOLTAGE (30-60V)");
    lv_obj_set_style_text_color(lbl_vt, lv_color_hex(0xB0BEC5), 0);
    lv_obj_set_style_text_font(lbl_vt, UI_FONT_14, 0);
    lv_obj_set_pos(lbl_vt, 20, 366);

    s_am_lbl_volt = lv_label_create(col_r);
    lv_label_set_text(s_am_lbl_volt, "0.0 V");
    lv_obj_set_style_text_color(s_am_lbl_volt, lv_color_hex(0x90A4AE), 0);
    lv_obj_set_style_text_font(s_am_lbl_volt, UI_FONT_24, 0);
    lv_obj_align(s_am_lbl_volt, LV_ALIGN_TOP_RIGHT, -20, 360);

    lv_obj_t *t_v = amp_mon_make_track(col_r, 19, 390, 452, 26);
    for (int i = 0; i < AM_VOLT_LEDS; i++) {
        lv_obj_t *seg = lv_obj_create(t_v);
        lv_obj_set_size(seg, 12, 18);
        lv_obj_set_pos(seg, 2 + i * 15, 3);
        lv_obj_set_style_bg_color(seg, lv_color_hex(0x29210C), 0);
        lv_obj_set_style_border_width(seg, 0, 0);
        lv_obj_set_style_radius(seg, 2, 0);
        lv_obj_set_style_pad_all(seg, 0, 0);
        lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
        s_am_volt_leds[i] = seg;
        s_am_volt_led_st[i] = 0xFFU;
    }
    {
        static const struct { int v; const char *txt; int am; } k_vt[AM_VOLT_TICKS] = {
            { 30, "30", 0 }, { 40, "40", 1 }, { 45, "45", 1 },
            { 50, "50", 1 }, { 55, "55", 1 }, { 60, "60", 2 },
        };
        for (int i = 0; i < AM_VOLT_TICKS; i++) {
            int tx = 21 + ((k_vt[i].v - 30) * 447) / 30;
            if (k_vt[i].v == 60) tx -= 1;
            int lx = (k_vt[i].am == 0) ? 20 : ((k_vt[i].am == 2) ? (468 - 28) : (tx - 13));
            lv_text_align_t al = (k_vt[i].am == 0) ? LV_TEXT_ALIGN_LEFT
                               : ((k_vt[i].am == 2) ? LV_TEXT_ALIGN_RIGHT : LV_TEXT_ALIGN_CENTER);
            amp_mon_add_tick(col_r, tx, 418, 2, 5, k_vt[i].txt, lx, 424, 28, al,
                             0xFFD54FU, &s_am_volt_ticks[i], &s_am_volt_tlbls[i]);
        }
    }
}

void ui_panel_update_amp_state(const amp_status_t *st)
{
    if (!st) return;

    bool state_changed = ((int)st->state != s_prev_amp_ui_state) ||
                         ((int)st->power_level != s_prev_amp_pwr_lvl) ||
                         (st->ws_connected != s_prev_amp_ws_conn) ||
                         (st->disconnect_flash_active != s_prev_amp_flash_act) ||
                         (st->disconnect_flash_on != s_prev_amp_flash_on);

    if (state_changed) {
        int prev_state = s_prev_amp_ui_state;
        s_prev_amp_ui_state = (int)st->state;
        s_prev_amp_pwr_lvl = (int)st->power_level;
        s_prev_amp_ws_conn = st->ws_connected;
        s_prev_amp_flash_act = st->disconnect_flash_active;
        s_prev_amp_flash_on = st->disconnect_flash_on;
        bool reconnecting = (!st->ws_connected && st->state != AMP_STATE_OFFLINE);

        if (s_btn_amp && s_lbl_amp_btn) {
        if (st->disconnect_flash_active) {
            uint32_t bg  = st->disconnect_flash_on ? 0xD50000 : 0xFFFFFF;
            uint32_t fg  = st->disconnect_flash_on ? 0xFFFFFF : 0xB71C1C;
            lv_obj_set_style_bg_color(s_btn_amp, lv_color_hex(bg), 0);
            lv_obj_set_style_border_color(s_btn_amp, lv_color_hex(fg), 0);
            lv_obj_set_style_border_width(s_btn_amp, 2, 0);
            lv_obj_set_style_text_color(s_lbl_amp_btn, lv_color_hex(fg), 0);
            lv_label_set_text(s_lbl_amp_btn, "AMP: LOST");
        } else if (st->state == AMP_STATE_QUIESCENT) {
            /* Blue -> Soft-Off / Quiescent (48V off, Wi-Fi alive; tap to wake) */
            if (prev_state != (int)AMP_STATE_QUIESCENT) {
                s_amp_wake_block_active = true;
                s_amp_wake_block_until_ms = lv_tick_get() + 1200U;
            }
            lv_obj_set_style_bg_color(s_btn_amp, lv_color_hex(0x0D2B4D), 0);
            lv_obj_set_style_border_color(s_btn_amp, lv_color_hex(reconnecting ? 0xFFB300 : 0x42A5F5), 0);
            lv_obj_set_style_border_width(s_btn_amp, reconnecting ? 2 : 1, 0);
            lv_obj_set_style_text_color(s_lbl_amp_btn, lv_color_hex(reconnecting ? 0xFFD54F : 0x90CAF9), 0);
            lv_label_set_text(s_lbl_amp_btn, reconnecting ? "AMP: OFF~" : "AMP: OFF");
        } else if (st->state == AMP_STATE_STANDBY) {
            /* Cyan -> Bypass (48V on, RF bypassed) */
            lv_obj_set_style_bg_color(s_btn_amp, lv_color_hex(0x0A2E36), 0);
            lv_obj_set_style_border_color(s_btn_amp, lv_color_hex(reconnecting ? 0xFFB300 : 0x26C6DA), 0);
            lv_obj_set_style_border_width(s_btn_amp, reconnecting ? 2 : 1, 0);
            lv_obj_set_style_text_color(s_lbl_amp_btn, lv_color_hex(reconnecting ? 0xFFD54F : 0x80DEEA), 0);
            lv_label_set_text(s_lbl_amp_btn, reconnecting ? "AMP: BYP~" : "AMP: BYP");
        } else if (st->state == AMP_STATE_WAIT) {
            /* Yellow -> Wait (amp warming up / PSU stabilizing) */
            lv_obj_set_style_bg_color(s_btn_amp, lv_color_hex(0x3D2E00), 0);
            lv_obj_set_style_border_color(s_btn_amp, lv_color_hex(reconnecting ? 0xFFB300 : 0xFFD54F), 0);
            lv_obj_set_style_border_width(s_btn_amp, 2, 0);
            lv_obj_set_style_text_color(s_lbl_amp_btn, lv_color_hex(0xFFD54F), 0);
            lv_label_set_text(s_lbl_amp_btn, reconnecting ? "WAIT~" : "WAIT");
        } else if (st->state == AMP_STATE_OPERATE) {
            /* Green -> Operation */
            lv_obj_set_style_bg_color(s_btn_amp, lv_color_hex(0x0B291B), 0);
            lv_obj_set_style_border_color(s_btn_amp, lv_color_hex(reconnecting ? 0xFFB300 : 0x00E676), 0);
            lv_obj_set_style_border_width(s_btn_amp, reconnecting ? 2 : 1, 0);
            lv_obj_set_style_text_color(s_lbl_amp_btn, lv_color_hex(reconnecting ? 0xFFD54F : 0x00E676), 0);
            lv_label_set_text(s_lbl_amp_btn, reconnecting ? "AMP: OPER~" : "AMP: OPER");
        } else {
            /* Gray -> No comm */
            lv_obj_set_style_bg_color(s_btn_amp, lv_color_hex(0x1F2630), 0);
            lv_obj_set_style_border_color(s_btn_amp, lv_color_hex(0x455A64), 0);
            lv_obj_set_style_border_width(s_btn_amp, 1, 0);
            lv_obj_set_style_text_color(s_lbl_amp_btn, lv_color_hex(0x90A4AE), 0);
            lv_label_set_text(s_lbl_amp_btn, "AMP: OFF");
        }
    }

        if (s_btn_amp_pwr && s_lbl_amp_pwr) {
            if (st->state == AMP_STATE_OFFLINE || st->state == AMP_STATE_QUIESCENT) {
                lv_obj_set_style_bg_color(s_btn_amp_pwr, lv_color_hex(0x1F2630), 0);
                lv_obj_set_style_border_color(s_btn_amp_pwr,
                    lv_color_hex(s_in_amp_mon_view ? 0x90CAF9 : 0x455A64), 0);
                lv_obj_set_style_border_width(s_btn_amp_pwr, s_in_amp_mon_view ? 2 : 1, 0);
                lv_obj_set_style_text_color(s_lbl_amp_pwr, lv_color_hex(0x90A4AE), 0);
                lv_label_set_text(s_lbl_amp_pwr, "---");
            } else if (reconnecting) {
                lv_obj_set_style_bg_color(s_btn_amp_pwr, lv_color_hex((st->power_level == 0U) ? 0x0B291B : 0x3B0D0C), 0);
                lv_obj_set_style_border_color(s_btn_amp_pwr,
                    lv_color_hex(s_in_amp_mon_view ? 0x90CAF9 : 0xFFB300), 0);
                lv_obj_set_style_border_width(s_btn_amp_pwr, 2, 0);
                lv_obj_set_style_text_color(s_lbl_amp_pwr, lv_color_hex(0xFFD54F), 0);
                lv_label_set_text(s_lbl_amp_pwr, (st->power_level == 0U) ? "LOW" : "HIGH");
            } else if (st->power_level == 0U) {
                lv_obj_set_style_bg_color(s_btn_amp_pwr, lv_color_hex(0x0B291B), 0);
                lv_obj_set_style_border_color(s_btn_amp_pwr,
                    lv_color_hex(s_in_amp_mon_view ? 0x90CAF9 : 0x00E676), 0);
                lv_obj_set_style_border_width(s_btn_amp_pwr, s_in_amp_mon_view ? 2 : 1, 0);
                lv_obj_set_style_text_color(s_lbl_amp_pwr, lv_color_hex(0x00E676), 0);
                lv_label_set_text(s_lbl_amp_pwr, "LOW");
            } else {
                lv_obj_set_style_bg_color(s_btn_amp_pwr, lv_color_hex(0x3B0D0C), 0);
                lv_obj_set_style_border_color(s_btn_amp_pwr,
                    lv_color_hex(s_in_amp_mon_view ? 0x90CAF9 : 0xFF3B30), 0);
                lv_obj_set_style_border_width(s_btn_amp_pwr, s_in_amp_mon_view ? 2 : 1, 0);
                lv_obj_set_style_text_color(s_lbl_amp_pwr, lv_color_hex(0xFF5252), 0);
                lv_label_set_text(s_lbl_amp_pwr, "HIGH");
            }
        }

    if (s_tx_radio_only_cont && s_tx_dual_cont) {
        bool dual = (st->state == AMP_STATE_OPERATE);
        if (dual) {
            lv_obj_add_flag(s_tx_radio_only_cont, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_tx_dual_cont, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_tx_dual_cont, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_tx_radio_only_cont, LV_OBJ_FLAG_HIDDEN);
        }
        radio_tx_led_invalidate();
        radio_tx_led_render();
    }

        dual_amp_apply_scale(st->power_level != 0U);
        refresh_button_visuals();
        refresh_tx_button_visuals();
        refresh_scope_button_visuals();
    }

    /* Update Dual-Stack Amp Segmented LEDs & Vitals only while actively transmitting
     * (frozen symmetrically with Radio column during 2s post-TX hold) */
    const cat_rig_state_t *rig_st = cat_engine_get_state();
    if (s_in_tx_view && rig_st && rig_st->trx_state == CAT_TRX_TX &&
        st->state == AMP_STATE_OPERATE &&
        s_d_apo_leds[0] && s_d_aswr_leds[0] && s_d_lbl_vitals) {
        uint32_t now_ms = lv_tick_get();
        bool high_mode = (st->power_level != 0U);
        dual_amp_apply_scale(high_mode);

        uint16_t out_w = (uint16_t)((st->out_fwd_x10 + 5U) / 10U);
        uint16_t pk_w  = (uint16_t)((st->out_fwd_peak_x10 + 5U) / 10U);
        float out_w_f  = (float)st->out_fwd_x10 * 0.1f;
        float pk_w_f   = (float)st->out_fwd_peak_x10 * 0.1f;

        /* Catch real SSB syllable peaks captured by the amp between 150 ms Wi-Fi frames */
        float kick_w_f = out_w_f;
        uint16_t kick_w = out_w;
        if (st->out_fwd_peak_x10 > s_amp_last_hw_pk_x10 && pk_w_f > kick_w_f) {
            kick_w_f = pk_w_f;
            kick_w = pk_w;
        }
        s_amp_last_hw_pk_x10 = st->out_fwd_peak_x10;

        s_amp_po_target = out_w_f;
        s_amp_pk_w      = pk_w_f;
        if (kick_w_f >= s_amp_po_env) {
            s_amp_po_env = kick_w_f;
            s_amp_po_hold_until_ms = now_ms + AMP_LED_PEP_HOLD_MS;
        }

        uint16_t held_apo = txt_peak_hold_update(&s_ph_amp_po, kick_w, now_ms);
        uint16_t amb_w = high_mode ? 420U : 360U;
        uint16_t red_w = high_mode ? 500U : 420U;
        uint32_t apo_col = (held_apo > red_w) ? 0xFF3B30 : ((held_apo > amb_w) ? 0xFFD54F : 0x00E676);
        lv_label_set_text_fmt(s_d_lbl_apo, "%u W", (unsigned)held_apo);
        lv_obj_set_style_text_color(s_d_lbl_apo, lv_color_hex(apo_col), 0);
        lv_label_set_text_fmt(s_d_lbl_apk, "PK %u W", (unsigned)pk_w);

        uint16_t swr = (st->swr_x100 < 100U) ? 100U : st->swr_x100;
        if (st->out_fwd_x10 > 0U) {
            s_amp_swr_has_rf = true;
            float swr_f = (swr > 300U) ? 300.0f : (float)swr;
            s_amp_swr_target = swr_f;
            if (swr_f >= s_amp_swr_env) {
                s_amp_swr_env = swr_f;
                s_amp_swr_hold_until_ms = now_ms + AMP_SWR_HOLD_MS;
            }
        } else {
            s_amp_swr_target = 100.0f;
        }

        uint16_t held_aswr = txt_peak_hold_update(&s_ph_amp_swr,
                                 (st->out_fwd_x10 > 0U) ? swr : 100U, now_ms);
        if (held_aswr < 100U) held_aswr = 100U;
        uint16_t held_arev = txt_peak_hold_update(&s_ph_amp_rev, st->out_rev_x10, now_ms);

        uint32_t aswr_col = (held_aswr >= 200U) ? 0xFF3B30 : ((held_aswr >= 140U) ? 0xFFD54F : 0x00E676);
        if (held_aswr >= 999U) {
            lv_label_set_text(s_d_lbl_aswr, "INF");
        } else {
            lv_label_set_text_fmt(s_d_lbl_aswr, "%u.%02u : 1",
                                  (unsigned)(held_aswr / 100U), (unsigned)(held_aswr % 100U));
        }
        lv_obj_set_style_text_color(s_d_lbl_aswr, lv_color_hex(aswr_col), 0);
        lv_label_set_text_fmt(s_d_lbl_arev, "REF %u.%uW",
                              (unsigned)(held_arev / 10U), (unsigned)(held_arev % 10U));

        int temp_c = st->temp_c_x10 / 10;
        lv_label_set_text_fmt(s_d_lbl_vitals,
                              "IN %u.%uW  |  %u.%uV  |  %u.%uA  |  %dC  |  FAN %u%%",
                              (unsigned)(st->in_fwd_x10 / 10U), (unsigned)(st->in_fwd_x10 % 10U),
                              (unsigned)(st->psu_volts_x10 / 10U), (unsigned)(st->psu_volts_x10 % 10U),
                              (unsigned)(st->psu_amps_x10 / 10U), (unsigned)(st->psu_amps_x10 % 10U),
                              temp_c, (unsigned)st->fan_pct);
        dual_amp_led_render();
    }

    if (s_in_amp_mon_view) {
        uint32_t now_ms = lv_tick_get();
        amp_mon_render_vitals(st, now_ms);
        amp_mon_update_rf(st, now_ms);
    }

    if (s_in_ameter_view) {
        ameter_update_ui(cat_engine_get_state());
    }
}

static void set_obj_offline_dim(lv_obj_t *obj, bool locked)
{
    if (!obj) return;
    if (locked) {
        lv_obj_add_state(obj, LV_STATE_DISABLED);
        lv_obj_set_style_opa(obj, LV_OPA_40, 0);
    } else {
        lv_obj_remove_state(obj, LV_STATE_DISABLED);
        lv_obj_set_style_opa(obj, LV_OPA_COVER, 0);
    }
}

static void apply_rig_offline_lock(bool locked)
{
    set_obj_offline_dim(s_step_pill, locked);
    set_obj_offline_dim(s_btn_step_dn, locked);
    set_obj_offline_dim(s_btn_step_up, locked);
    set_obj_offline_dim(s_btn_mode, locked);
    set_obj_offline_dim(s_btn_amp, locked);
    set_obj_offline_dim(s_btn_amp_pwr, locked);
    set_obj_offline_dim(s_btn_qrm, locked);
    set_obj_offline_dim(s_btn_scope, locked);
    set_obj_offline_dim(s_btn_ameter, locked);

    if (s_tab_cont) {
        uint32_t cnt = lv_obj_get_child_count(s_tab_cont);
        for (uint32_t i = 0; i < cnt; i++) {
            set_obj_offline_dim(lv_obj_get_child(s_tab_cont, (int32_t)i), locked);
        }
    }
    refresh_button_visuals();
}

void ui_panel_reload_all(void)
{
    const panel_cfg_t *cfg = btn_store_get_cfg();
    if (s_btn_amp) {
        if (cfg->amp.enabled) lv_obj_remove_flag(s_btn_amp, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_btn_amp, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_btn_amp_pwr) {
        if (cfg->amp.enabled) lv_obj_remove_flag(s_btn_amp_pwr, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_btn_amp_pwr, LV_OBJ_FLAG_HIDDEN);
    }
    if (!cfg->amp.enabled && s_in_amp_mon_view) {
        set_amp_mon_overlay(false);
    }
    if (s_btn_pwr) {
        if (cfg->pwr.enabled) lv_obj_remove_flag(s_btn_pwr, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_btn_pwr, LV_OBJ_FLAG_HIDDEN);
    }
    if (cfg->remote.role == REMOTE_ROLE_SERVER &&
        (s_in_scope_view || s_scope_open_pending || s_scope_ack_yellow)) {
        set_scope_overlay(false);
    }
    ui_panel_set_http_running(cfg->http_enabled);
    realign_footer_pills();
    reload_bank_tabs();
    ui_panel_reload_buttons();
    reload_tx_buttons();
    reload_scope_buttons();
    qrm_refresh_preset_labels();
    if (s_in_scope_view) {
        scope_refresh_bezel();
        scope_update_window_and_rate(true);
    }
    s_prev_amp_ui_state = -1;
    ui_panel_update_amp_state(amp_client_get_status());
    if (s_rig_locked_offline) {
        apply_rig_offline_lock(true);
    }
}

static void vfo_odo_anim_y_cb(void *var, int32_t v)
{
    lv_obj_set_style_translate_y((lv_obj_t *)var, v, 0);
}

static void update_vfo_odometer(const char *freq_str, uint32_t new_hz, uint32_t color_hex)
{
    if (!s_vfo_odo_cont) return;

    char num[VFO_ODO_SLOTS + 1];
    const char *sp = strchr(freq_str, ' ');
    size_t nlen = sp ? (size_t)(sp - freq_str) : strlen(freq_str);
    if (nlen > VFO_ODO_SLOTS) nlen = VFO_ODO_SLOTS;
    memcpy(num, freq_str, nlen);
    num[nlen] = '\0';

    int dir = 0;
    if (s_prev_vfo_hz != 0 && new_hz != s_prev_vfo_hz) {
        dir = (new_hz > s_prev_vfo_hz) ? 1 : -1;
    }

    size_t prev_len = strlen(s_prev_vfo_num);

    for (int i = 0; i < VFO_ODO_SLOTS; i++) {
        lv_obj_t *slot = s_vfo_slots[i];
        lv_obj_t *lbl  = s_vfo_slot_lbls[i];
        if (!slot || !lbl) continue;

        if ((size_t)i < nlen) {
            char ch = num[i];
            lv_obj_remove_flag(slot, LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_width(slot, (ch == '.') ? VFO_DOT_W : VFO_DIGIT_W);
            lv_obj_set_style_text_color(lbl, lv_color_hex(color_hex), 0);

            bool changed = ((size_t)i >= prev_len) || (s_prev_vfo_num[i] != ch);
            if (changed) {
                char cstr[2] = { ch, '\0' };
                lv_label_set_text(lbl, cstr);

                lv_anim_delete(lbl, vfo_odo_anim_y_cb);
                if (dir != 0 && ch != '.') {
                    lv_anim_t a;
                    lv_anim_init(&a);
                    lv_anim_set_var(&a, lbl);
                    lv_anim_set_exec_cb(&a, vfo_odo_anim_y_cb);
                    lv_anim_set_values(&a, dir > 0 ? -VFO_ANIM_OFFSET : VFO_ANIM_OFFSET, 0);
                    lv_anim_set_duration(&a, VFO_ANIM_MS);
                    lv_anim_set_path_cb(&a, lv_anim_path_ease_out);
                    lv_anim_start(&a);
                } else {
                    lv_obj_set_style_translate_y(lbl, 0, 0);
                }
            }
        } else {
            lv_obj_add_flag(slot, LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (s_vfo_suffix) {
        lv_label_set_text(s_vfo_suffix, sp ? sp : "");
        lv_obj_set_style_text_color(s_vfo_suffix, lv_color_hex(color_hex), 0);
    }

    snprintf(s_prev_vfo_num, sizeof(s_prev_vfo_num), "%s", num);
    s_prev_vfo_hz = new_hz;
    if (nlen != prev_len) {
        realign_vfo_and_clar();
    }
}

/* Option A: right-align VFO 70 px left of s_step_pill so 'CLAR +xxxx' fits cleanly above 'z' */
static void realign_vfo_and_clar(void)
{
    if (!s_step_pill) return;
    lv_obj_update_layout(s_step_pill);
    if (s_vfo_odo_cont) {
        lv_obj_update_layout(s_vfo_odo_cont);
        lv_obj_align_to(s_vfo_odo_cont, s_step_pill, LV_ALIGN_OUT_LEFT_MID, -70, 0);
    }
    if (s_lbl_vfo) {
        lv_obj_update_layout(s_lbl_vfo);
        lv_obj_align_to(s_lbl_vfo, s_step_pill, LV_ALIGN_OUT_LEFT_MID, -70, 0);
    }
    if (s_lbl_vfo_clar) {
        /* Align left edge of CLAR above 'z' (22 px left of MHz right edge) at y = 2 in hdr */
        lv_obj_align_to(s_lbl_vfo_clar, s_step_pill, LV_ALIGN_TOP_LEFT, -92, -9);
    }
}

void ui_panel_init(cat_tx_cb_t tx_cb)
{
    s_tx_cb = tx_cb;

    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x12161F), 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    /* --- 1. Top Header Bar (1004 x 64) --- */
    lv_obj_t *hdr = lv_obj_create(scr);
    lv_obj_set_size(hdr, 1004, 64);
    lv_obj_align(hdr, LV_ALIGN_TOP_MID, 0, 6);
    lv_obj_set_style_bg_color(hdr, lv_color_hex(0x1D2432), 0);
    lv_obj_set_style_border_width(hdr, 0, 0);
    lv_obj_set_style_radius(hdr, 10, 0);
    lv_obj_set_style_pad_hor(hdr, 10, 0);
    lv_obj_set_style_pad_ver(hdr, 0, 0);
    lv_obj_remove_flag(hdr, LV_OBJ_FLAG_SCROLLABLE);

    s_btn_pwr = lv_button_create(hdr);
    lv_obj_set_size(s_btn_pwr, 44, 44);
    lv_obj_align(s_btn_pwr, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_style_radius(s_btn_pwr, 22, 0);
    lv_obj_set_style_bg_color(s_btn_pwr, lv_color_hex(0x3B0A0E), 0);
    lv_obj_set_style_border_width(s_btn_pwr, 2, 0);
    lv_obj_set_style_border_color(s_btn_pwr, lv_color_hex(0xFF3B30), 0);
    lv_obj_add_event_cb(s_btn_pwr, pwr_btn_event_cb, LV_EVENT_CLICKED, NULL);

    s_lbl_pwr = lv_label_create(s_btn_pwr);
    lv_label_set_text(s_lbl_pwr, LV_SYMBOL_POWER);
    lv_obj_set_style_text_color(s_lbl_pwr, lv_color_hex(0xFF3B30), 0);
    lv_obj_set_style_text_font(s_lbl_pwr, UI_FONT_24, 0);
    lv_obj_center(s_lbl_pwr);

    s_lbl_vfo = lv_label_create(hdr);
    lv_label_set_text(s_lbl_vfo, "--.--- MHz");
    lv_obj_set_style_text_color(s_lbl_vfo, lv_color_hex(0x00E676), 0);
    lv_obj_set_style_text_font(s_lbl_vfo, UI_FONT_24, 0);
    lv_obj_align(s_lbl_vfo, LV_ALIGN_LEFT_MID, 56, 0);
    lv_obj_add_flag(s_lbl_vfo, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_lbl_vfo, vfo_touch_event_cb, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(s_lbl_vfo, vfo_clar_long_press_cb, LV_EVENT_LONG_PRESSED, NULL);

    s_vfo_odo_cont = lv_obj_create(hdr);
    lv_obj_set_size(s_vfo_odo_cont, LV_SIZE_CONTENT, VFO_SLOT_H);
    lv_obj_align(s_vfo_odo_cont, LV_ALIGN_LEFT_MID, 56, 0);
    lv_obj_set_style_bg_opa(s_vfo_odo_cont, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_vfo_odo_cont, 0, 0);
    lv_obj_set_style_pad_all(s_vfo_odo_cont, 0, 0);
    lv_obj_set_style_pad_column(s_vfo_odo_cont, 0, 0);
    lv_obj_set_flex_flow(s_vfo_odo_cont, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(s_vfo_odo_cont, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(s_vfo_odo_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_vfo_odo_cont, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_vfo_odo_cont, vfo_touch_event_cb, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(s_vfo_odo_cont, vfo_clar_long_press_cb, LV_EVENT_LONG_PRESSED, NULL);
    lv_obj_add_flag(s_vfo_odo_cont, LV_OBJ_FLAG_HIDDEN);

    for (int i = 0; i < VFO_ODO_SLOTS; i++) {
        lv_obj_t *slot = lv_obj_create(s_vfo_odo_cont);
        lv_obj_set_size(slot, VFO_DIGIT_W, VFO_SLOT_H);
        lv_obj_set_style_bg_opa(slot, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(slot, 0, 0);
        lv_obj_set_style_pad_all(slot, 0, 0);
        lv_obj_remove_flag(slot, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_remove_flag(slot, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(slot, LV_OBJ_FLAG_EVENT_BUBBLE);
        lv_obj_add_flag(slot, LV_OBJ_FLAG_HIDDEN);

        lv_obj_t *dl = lv_label_create(slot);
        lv_label_set_text(dl, "0");
        lv_obj_set_style_text_font(dl, VFO_FONT, 0);
        lv_obj_set_style_text_color(dl, lv_color_hex(0x00E676), 0);
        lv_obj_add_flag(dl, LV_OBJ_FLAG_EVENT_BUBBLE);
        lv_obj_center(dl);

        s_vfo_slots[i] = slot;
        s_vfo_slot_lbls[i] = dl;
    }

    s_vfo_suffix = lv_label_create(s_vfo_odo_cont);
    lv_label_set_text(s_vfo_suffix, " MHz");
    lv_obj_set_style_text_font(s_vfo_suffix, VFO_FONT, 0);
    lv_obj_set_style_text_color(s_vfo_suffix, lv_color_hex(0x00E676), 0);
    lv_obj_add_flag(s_vfo_suffix, LV_OBJ_FLAG_EVENT_BUBBLE);

    /* CLAR tag tucked cleanly above the 'z' in 'MHz' on hdr */
    s_lbl_vfo_clar = lv_label_create(hdr);
    lv_label_set_text(s_lbl_vfo_clar, "");
    lv_obj_set_style_text_font(s_lbl_vfo_clar, UI_FONT_14, 0);
    lv_obj_set_style_text_color(s_lbl_vfo_clar, lv_color_hex(0xFFB300), 0);
    lv_obj_align(s_lbl_vfo_clar, LV_ALIGN_TOP_LEFT, 260, 2);
    lv_obj_add_flag(s_lbl_vfo_clar, LV_OBJ_FLAG_HIDDEN);

    /* Quick Frequency Step Pill (DOWN / UP: +/-10 kHz in FM/C4FM, +/-1 kHz otherwise) */
    s_step_pill = lv_obj_create(hdr);
    lv_obj_set_size(s_step_pill, 108, 42);
    lv_obj_set_style_bg_color(s_step_pill, lv_color_hex(0x141A24), 0);
    lv_obj_set_style_border_width(s_step_pill, 1, 0);
    lv_obj_set_style_border_color(s_step_pill, lv_color_hex(0x3B4A62), 0);
    lv_obj_set_style_radius(s_step_pill, 8, 0);
    lv_obj_set_style_pad_hor(s_step_pill, 6, 0);
    lv_obj_set_style_pad_ver(s_step_pill, 0, 0);
    lv_obj_set_flex_flow(s_step_pill, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(s_step_pill, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(s_step_pill, LV_OBJ_FLAG_SCROLLABLE);

    s_btn_step_dn = lv_button_create(s_step_pill);
    lv_obj_set_size(s_btn_step_dn, 38, 34);
    lv_obj_set_style_radius(s_btn_step_dn, 6, 0);
    lv_obj_set_style_bg_color(s_btn_step_dn, lv_color_hex(0x222C3C), 0);
    lv_obj_set_style_border_width(s_btn_step_dn, 0, 0);
    lv_obj_set_style_pad_all(s_btn_step_dn, 0, 0);
    lv_obj_add_event_cb(s_btn_step_dn, vfo_step_btn_cb, LV_EVENT_SHORT_CLICKED, (void *)(intptr_t)-1);
    lv_obj_add_event_cb(s_btn_step_dn, vfo_step_btn_cb, LV_EVENT_LONG_PRESSED, (void *)(intptr_t)-1);
    lv_obj_add_event_cb(s_btn_step_dn, vfo_step_btn_cb, LV_EVENT_LONG_PRESSED_REPEAT, (void *)(intptr_t)-1);
    lv_obj_t *lbl_sdn = lv_label_create(s_btn_step_dn);
    lv_label_set_text(lbl_sdn, LV_SYMBOL_DOWN);
    lv_obj_set_style_text_font(lbl_sdn, UI_FONT_18, 0);
    lv_obj_set_style_text_color(lbl_sdn, lv_color_hex(0xECEFF1), 0);
    lv_obj_center(lbl_sdn);

    s_btn_step_up = lv_button_create(s_step_pill);
    lv_obj_set_size(s_btn_step_up, 38, 34);
    lv_obj_set_style_radius(s_btn_step_up, 6, 0);
    lv_obj_set_style_bg_color(s_btn_step_up, lv_color_hex(0x222C3C), 0);
    lv_obj_set_style_border_width(s_btn_step_up, 0, 0);
    lv_obj_set_style_pad_all(s_btn_step_up, 0, 0);
    lv_obj_add_event_cb(s_btn_step_up, vfo_step_btn_cb, LV_EVENT_SHORT_CLICKED, (void *)(intptr_t)1);
    lv_obj_add_event_cb(s_btn_step_up, vfo_step_btn_cb, LV_EVENT_LONG_PRESSED, (void *)(intptr_t)1);
    lv_obj_add_event_cb(s_btn_step_up, vfo_step_btn_cb, LV_EVENT_LONG_PRESSED_REPEAT, (void *)(intptr_t)1);
    lv_obj_t *lbl_sup = lv_label_create(s_btn_step_up);
    lv_label_set_text(lbl_sup, LV_SYMBOL_UP);
    lv_obj_set_style_text_font(lbl_sup, UI_FONT_18, 0);
    lv_obj_set_style_text_color(lbl_sup, lv_color_hex(0xECEFF1), 0);
    lv_obj_center(lbl_sup);

    /* Remote Operation Wi-Fi Status Pill (44x44, same size as Power button) */
    s_btn_wifi = lv_button_create(hdr);
    lv_obj_set_size(s_btn_wifi, 44, 44);
    lv_obj_set_style_radius(s_btn_wifi, 22, 0);
    lv_obj_set_style_bg_color(s_btn_wifi, lv_color_hex(0x1C222D), 0);
    lv_obj_set_style_border_width(s_btn_wifi, 2, 0);
    lv_obj_set_style_border_color(s_btn_wifi, lv_color_hex(0x78909C), 0);
    lv_obj_set_style_pad_all(s_btn_wifi, 0, 0);
    lv_obj_add_event_cb(s_btn_wifi, wifi_btn_click_cb, LV_EVENT_CLICKED, NULL);

    s_lbl_wifi = lv_label_create(s_btn_wifi);
    lv_label_set_text(s_lbl_wifi, LV_SYMBOL_WIFI);
    lv_obj_set_style_text_color(s_lbl_wifi, lv_color_hex(0x78909C), 0);
    lv_obj_set_style_text_font(s_lbl_wifi, UI_FONT_24, 0);
    lv_obj_center(s_lbl_wifi);

    /* Clickable Mode Pill */
    s_btn_mode = lv_button_create(hdr);
    lv_obj_set_size(s_btn_mode, 96, 42);
    lv_obj_set_style_pad_hor(s_btn_mode, 2, 0);
    lv_obj_set_style_radius(s_btn_mode, 8, 0);
    lv_obj_set_style_bg_color(s_btn_mode, lv_color_hex(0x141A24), 0);
    lv_obj_set_style_border_width(s_btn_mode, 1, 0);
    lv_obj_set_style_border_color(s_btn_mode, lv_color_hex(0x3B4A62), 0);
    lv_obj_add_event_cb(s_btn_mode, mode_pill_event_cb, LV_EVENT_CLICKED, NULL);

    s_lbl_mode = lv_label_create(s_btn_mode);
    lv_label_set_text(s_lbl_mode, "---");
    lv_obj_set_style_text_color(s_lbl_mode, lv_color_hex(0xFFD54F), 0);
    lv_obj_set_style_text_font(s_lbl_mode, UI_FONT_18, 0);
    lv_obj_center(s_lbl_mode);

    /* Timer / State Pill */
    s_state_pill = lv_obj_create(hdr);
    lv_obj_set_size(s_state_pill, 120, 42);
    lv_obj_set_style_bg_color(s_state_pill, lv_color_hex(0x141A24), 0);
    lv_obj_set_style_border_width(s_state_pill, 2, 0);
    lv_obj_set_style_border_color(s_state_pill, lv_color_hex(0x455A64), 0);
    lv_obj_set_style_radius(s_state_pill, 8, 0);
    lv_obj_set_style_pad_all(s_state_pill, 0, 0);
    lv_obj_remove_flag(s_state_pill, LV_OBJ_FLAG_SCROLLABLE);

    s_lbl_state = lv_label_create(s_state_pill);
    lv_label_set_text(s_lbl_state, "WAIT --:--");
    lv_obj_set_style_text_color(s_lbl_state, lv_color_hex(0x90A4AE), 0);
    lv_obj_center(s_lbl_state);

    /* RX Audio Bridge AF Gain Control (0% - 800%, 50% steps, boot default 200%) */
    s_af_pill = lv_obj_create(hdr);
    lv_obj_set_size(s_af_pill, 112, 42);
    lv_obj_set_style_bg_color(s_af_pill, lv_color_hex(0x141A24), 0);
    lv_obj_set_style_border_width(s_af_pill, 1, 0);
    lv_obj_set_style_border_color(s_af_pill, lv_color_hex(0x3B4A62), 0);
    lv_obj_set_style_radius(s_af_pill, 8, 0);
    lv_obj_set_style_pad_hor(s_af_pill, 4, 0);
    lv_obj_set_style_pad_ver(s_af_pill, 0, 0);
    lv_obj_set_flex_flow(s_af_pill, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(s_af_pill, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(s_af_pill, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *btn_af_dn = lv_button_create(s_af_pill);
    lv_obj_set_size(btn_af_dn, 34, 34);
    lv_obj_set_style_radius(btn_af_dn, 6, 0);
    lv_obj_set_style_bg_color(btn_af_dn, lv_color_hex(0x222C3C), 0);
    lv_obj_set_style_border_width(btn_af_dn, 0, 0);
    lv_obj_set_style_pad_all(btn_af_dn, 0, 0);
    lv_obj_add_event_cb(btn_af_dn, af_gain_step_cb, LV_EVENT_CLICKED,
                        (void *)(intptr_t)(-(int32_t)AUDIO_BRIDGE_RX_GAIN_STEP_PCT));
    lv_obj_add_event_cb(btn_af_dn, af_gain_step_cb, LV_EVENT_LONG_PRESSED_REPEAT,
                        (void *)(intptr_t)(-(int32_t)AUDIO_BRIDGE_RX_GAIN_STEP_PCT));
    lv_obj_t *lbl_dn = lv_label_create(btn_af_dn);
    lv_label_set_text(lbl_dn, "-");
    lv_obj_set_style_text_font(lbl_dn, UI_FONT_18, 0);
    lv_obj_set_style_text_color(lbl_dn, lv_color_hex(0xECEFF1), 0);
    lv_obj_center(lbl_dn);

    lv_obj_t *btn_af_mute = lv_button_create(s_af_pill);
    lv_obj_set_size(btn_af_mute, 34, 34);
    lv_obj_set_style_radius(btn_af_mute, 6, 0);
    lv_obj_set_style_bg_opa(btn_af_mute, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_color(btn_af_mute, lv_color_hex(0x222C3C), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(btn_af_mute, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_set_style_border_width(btn_af_mute, 0, 0);
    lv_obj_set_style_pad_all(btn_af_mute, 0, 0);
    lv_obj_add_event_cb(btn_af_mute, af_mute_toggle_cb, LV_EVENT_CLICKED, NULL);
    s_lbl_af_val = lv_label_create(btn_af_mute);
    lv_obj_set_style_text_font(s_lbl_af_val, UI_FONT_18, 0);
    lv_obj_center(s_lbl_af_val);
    refresh_af_gain_label();

    lv_obj_t *btn_af_up = lv_button_create(s_af_pill);
    lv_obj_set_size(btn_af_up, 34, 34);
    lv_obj_set_style_radius(btn_af_up, 6, 0);
    lv_obj_set_style_bg_color(btn_af_up, lv_color_hex(0x222C3C), 0);
    lv_obj_set_style_border_width(btn_af_up, 0, 0);
    lv_obj_set_style_pad_all(btn_af_up, 0, 0);
    lv_obj_add_event_cb(btn_af_up, af_gain_step_cb, LV_EVENT_CLICKED,
                        (void *)(intptr_t)(int32_t)AUDIO_BRIDGE_RX_GAIN_STEP_PCT);
    lv_obj_add_event_cb(btn_af_up, af_gain_step_cb, LV_EVENT_LONG_PRESSED_REPEAT,
                        (void *)(intptr_t)(int32_t)AUDIO_BRIDGE_RX_GAIN_STEP_PCT);
    lv_obj_t *lbl_up = lv_label_create(btn_af_up);
    lv_label_set_text(lbl_up, "+");
    lv_obj_set_style_text_font(lbl_up, UI_FONT_18, 0);
    lv_obj_set_style_text_color(lbl_up, lv_color_hex(0xECEFF1), 0);
    lv_obj_center(lbl_up);

    s_btn_ip = lv_button_create(hdr);
    lv_obj_set_size(s_btn_ip, 44, 44);
    lv_obj_set_style_pad_all(s_btn_ip, 0, 0);
    lv_obj_set_style_radius(s_btn_ip, 22, 0);
    lv_obj_set_style_border_width(s_btn_ip, 2, 0);
    lv_obj_align(s_btn_ip, LV_ALIGN_RIGHT_MID, 0, 0);
    lv_obj_add_event_cb(s_btn_ip, ip_btn_short_click_cb, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(s_btn_ip, ip_btn_long_press_cb, LV_EVENT_LONG_PRESSED, NULL);

    s_lbl_ip = lv_label_create(s_btn_ip);
    lv_label_set_text(s_lbl_ip, LV_SYMBOL_SETTINGS);
    lv_obj_set_style_text_font(s_lbl_ip, UI_FONT_24, 0);
    lv_obj_center(s_lbl_ip);
    ui_panel_set_http_running(btn_store_get_cfg()->http_enabled);
    realign_header_pills();

    /* --- 2. Switchable Bank Tab Bar (horizontally scrollable for on-demand banks) --- */
    s_tab_cont = lv_obj_create(scr);
    lv_obj_set_size(s_tab_cont, 1004, 44);
    lv_obj_align(s_tab_cont, LV_ALIGN_TOP_MID, 0, 76);
    lv_obj_set_style_bg_opa(s_tab_cont, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_tab_cont, 0, 0);
    lv_obj_set_style_pad_all(s_tab_cont, 0, 0);
    lv_obj_set_style_pad_column(s_tab_cont, 10, 0);
    lv_obj_set_flex_flow(s_tab_cont, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(s_tab_cont, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_scroll_dir(s_tab_cont, LV_DIR_HOR);
    lv_obj_set_scrollbar_mode(s_tab_cont, LV_SCROLLBAR_MODE_OFF);

    /* --- 3. Center 5x3 Button Matrix Area (swipe left/right to switch banks) --- */
    s_grid_cont = lv_obj_create(scr);
    lv_obj_set_size(s_grid_cont, 1004, 428);
    lv_obj_align(s_grid_cont, LV_ALIGN_TOP_MID, 0, 124);
    lv_obj_set_style_bg_opa(s_grid_cont, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_grid_cont, 0, 0);
    lv_obj_set_style_pad_all(s_grid_cont, 2, 0);
    lv_obj_set_style_pad_row(s_grid_cont, 12, 0);
    lv_obj_set_style_pad_column(s_grid_cont, 14, 0);
    lv_obj_set_flex_flow(s_grid_cont, LV_FLEX_FLOW_ROW_WRAP);
    lv_obj_set_flex_align(s_grid_cont, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(s_grid_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(s_grid_cont, grid_gesture_event_cb, LV_EVENT_GESTURE, NULL);

    /* --- 3B. Overlays: TX Telemetry Dashboard, Mode Selector, Frequency + Band --- */
    build_tx_dashboard(scr);
    build_mode_selector(scr);
    build_freq_keypad(scr);
    build_analog_meter_overlay(scr);
    build_qrm_console_overlay(scr);
    build_scope_overlay(scr);
    build_amp_mon_overlay(scr);

    ui_panel_reload_all();

    /* --- 4. Bottom Status Bar (1004 x 36) --- */
    lv_obj_t *ftr = lv_obj_create(scr);
    lv_obj_set_size(ftr, 1004, 36);
    lv_obj_align(ftr, LV_ALIGN_BOTTOM_MID, 0, -6);
    lv_obj_set_style_bg_color(ftr, lv_color_hex(0x171C26), 0);
    lv_obj_set_style_border_width(ftr, 0, 0);
    lv_obj_set_style_radius(ftr, 8, 0);
    lv_obj_remove_flag(ftr, LV_OBJ_FLAG_SCROLLABLE);

    s_lbl_log = lv_label_create(ftr);
    lv_label_set_text(s_lbl_log, "OFFLINE");
    lv_obj_set_style_text_color(s_lbl_log, lv_color_hex(0x90CAF9), 0);
    lv_obj_align(s_lbl_log, LV_ALIGN_LEFT_MID, 10, 0);

    s_btn_amp = lv_button_create(ftr);
    lv_obj_set_size(s_btn_amp, 118, 28);
    lv_obj_align(s_btn_amp, LV_ALIGN_RIGHT_MID, -430, 0);
    lv_obj_set_style_radius(s_btn_amp, 6, 0);
    lv_obj_set_style_bg_color(s_btn_amp, lv_color_hex(0x1F2630), 0);
    lv_obj_set_style_border_width(s_btn_amp, 1, 0);
    lv_obj_set_style_border_color(s_btn_amp, lv_color_hex(0x455A64), 0);
    lv_obj_add_event_cb(s_btn_amp, amp_btn_press_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(s_btn_amp, amp_btn_event_cb, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(s_btn_amp, amp_btn_long_press_cb, LV_EVENT_LONG_PRESSED, NULL);

    s_lbl_amp_btn = lv_label_create(s_btn_amp);
    lv_label_set_text(s_lbl_amp_btn, "AMP: OFF");
    lv_obj_set_style_text_color(s_lbl_amp_btn, lv_color_hex(0x90A4AE), 0);
    lv_obj_set_style_text_font(s_lbl_amp_btn, UI_FONT_14, 0);
    lv_obj_center(s_lbl_amp_btn);
    if (!btn_store_get_cfg()->amp.enabled) {
        lv_obj_add_flag(s_btn_amp, LV_OBJ_FLAG_HIDDEN);
    }

    s_btn_amp_pwr = lv_button_create(ftr);
    lv_obj_set_size(s_btn_amp_pwr, 72, 28);
    lv_obj_align(s_btn_amp_pwr, LV_ALIGN_RIGHT_MID, -350, 0);
    lv_obj_set_style_radius(s_btn_amp_pwr, 6, 0);
    lv_obj_set_style_bg_color(s_btn_amp_pwr, lv_color_hex(0x1F2630), 0);
    lv_obj_set_style_border_width(s_btn_amp_pwr, 1, 0);
    lv_obj_set_style_border_color(s_btn_amp_pwr, lv_color_hex(0x455A64), 0);
    lv_obj_add_event_cb(s_btn_amp_pwr, amp_pwr_btn_press_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(s_btn_amp_pwr, amp_pwr_btn_short_click_cb, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(s_btn_amp_pwr, amp_pwr_btn_long_press_cb, LV_EVENT_LONG_PRESSED, NULL);

    s_lbl_amp_pwr = lv_label_create(s_btn_amp_pwr);
    lv_label_set_text(s_lbl_amp_pwr, "---");
    lv_obj_set_style_text_color(s_lbl_amp_pwr, lv_color_hex(0x90A4AE), 0);
    lv_obj_set_style_text_font(s_lbl_amp_pwr, UI_FONT_14, 0);
    lv_obj_center(s_lbl_amp_pwr);
    if (!btn_store_get_cfg()->amp.enabled) {
        lv_obj_add_flag(s_btn_amp_pwr, LV_OBJ_FLAG_HIDDEN);
    }

    s_btn_qrm = lv_button_create(ftr);
    lv_obj_set_size(s_btn_qrm, 112, 28);
    lv_obj_align(s_btn_qrm, LV_ALIGN_RIGHT_MID, -230, 0);
    lv_obj_set_style_radius(s_btn_qrm, 6, 0);
    lv_obj_set_style_bg_color(s_btn_qrm, lv_color_hex(0x1D2535), 0);
    lv_obj_set_style_border_width(s_btn_qrm, 1, 0);
    lv_obj_set_style_border_color(s_btn_qrm, lv_color_hex(0x37474F), 0);
    lv_obj_add_event_cb(s_btn_qrm, qrm_toggle_overlay_cb, LV_EVENT_CLICKED, NULL);

    s_lbl_qrm_btn = lv_label_create(s_btn_qrm);
    lv_label_set_text(s_lbl_qrm_btn, "DSP / QRM");
    lv_obj_set_style_text_color(s_lbl_qrm_btn, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(s_lbl_qrm_btn, UI_FONT_14, 0);
    lv_obj_center(s_lbl_qrm_btn);

    s_btn_scope = lv_button_create(ftr);
    lv_obj_set_size(s_btn_scope, 104, 28);
    lv_obj_align(s_btn_scope, LV_ALIGN_RIGHT_MID, -118, 0);
    lv_obj_set_style_radius(s_btn_scope, 6, 0);
    lv_obj_set_style_bg_color(s_btn_scope, lv_color_hex(0x1D2535), 0);
    lv_obj_set_style_border_width(s_btn_scope, 1, 0);
    lv_obj_set_style_border_color(s_btn_scope, lv_color_hex(0x37474F), 0);
    lv_obj_add_event_cb(s_btn_scope, scope_toggle_overlay_cb, LV_EVENT_CLICKED, NULL);

    s_lbl_scope_btn = lv_label_create(s_btn_scope);
    lv_label_set_text(s_lbl_scope_btn, "SCOPE");
    lv_obj_set_style_text_color(s_lbl_scope_btn, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(s_lbl_scope_btn, UI_FONT_14, 0);
    lv_obj_center(s_lbl_scope_btn);

    s_btn_ameter = lv_button_create(ftr);
    lv_obj_set_size(s_btn_ameter, 104, 28);
    lv_obj_align(s_btn_ameter, LV_ALIGN_RIGHT_MID, -6, 0);
    lv_obj_set_style_radius(s_btn_ameter, 6, 0);
    lv_obj_set_style_bg_color(s_btn_ameter, lv_color_hex(0x1D2535), 0);
    lv_obj_set_style_border_width(s_btn_ameter, 1, 0);
    lv_obj_set_style_border_color(s_btn_ameter, lv_color_hex(0x37474F), 0);
    lv_obj_add_event_cb(s_btn_ameter, ameter_toggle_cb, LV_EVENT_CLICKED, NULL);

    s_lbl_ameter_btn = lv_label_create(s_btn_ameter);
    lv_label_set_text(s_lbl_ameter_btn, "METER");
    lv_obj_set_style_text_color(s_lbl_ameter_btn, lv_color_hex(0x90CAF9), 0);
    lv_obj_set_style_text_font(s_lbl_ameter_btn, UI_FONT_14, 0);
    lv_obj_center(s_lbl_ameter_btn);
    realign_footer_pills();

    /* --- 5. Top-Layer Full-Screen Overlays (Remote/Wi-Fi + CFG IP + Clarifier + High-SWR Alarm + Sleep Shield) --- */
    build_remote_modal(scr);
    build_wifi_modal(scr);
    build_cfg_ip_modal(scr);
    build_clar_modal(scr);
    build_swr_alarm_overlay(scr);
    build_sleep_shield(scr);
}

void ui_panel_update_rig_state(const cat_rig_state_t *st)
{
    if (!st) return;

    /* Track rig online/offline transitions: active at startup for demo,
     * revert to Page 1 + gray out when rig drops offline after being online */
    if (st->online) {
        s_rig_ever_online = true;
        if (s_rig_locked_offline) {
            s_rig_locked_offline = false;
            apply_rig_offline_lock(false);
            s_prev_amp_ui_state = -1;
            ui_panel_update_amp_state(amp_client_get_status());
        }
    } else if (s_rig_ever_online && !s_rig_locked_offline) {
        s_rig_locked_offline = true;
        if (s_in_ameter_view)  set_ameter_overlay(false);
        if (s_in_amp_mon_view) set_amp_mon_overlay(false);
        if (s_in_qrm_view)     set_qrm_overlay(false);
        if (s_in_scope_view || s_scope_open_pending || s_scope_ack_yellow) set_scope_overlay(false);
        if (s_in_mode_view)   set_mode_overlay(false);
        if (s_in_freq_view)   set_freq_overlay(false);
        s_scissor_save_slot = 0;
        s_scissor_save_mask = 0;
        clar_stop_repeat();
        if (s_clar_modal)     lv_obj_add_flag(s_clar_modal, LV_OBJ_FLAG_HIDDEN);

        int bc = btn_store_get_bank_count();
        int first_en = 0;
        for (int b = 0; b < bc; b++) {
            cat_bank_t *bk = btn_store_get_bank(b);
            if (bk && bk->enabled) { first_en = b; break; }
        }
        if (btn_store_get_active_bank() != first_en) {
            btn_store_set_active_bank(first_en);
            ui_panel_reload_all();
        } else {
            apply_rig_offline_lock(true);
        }
    }

    /* High-SWR Disarm Flashing Full-Screen Overlay */
    if (s_swr_alarm_cont) {
        if (st->swr_tripped) {
            if (s_sleeping) {
                set_standby_state(false);
            }
            if (!s_in_swr_alarm) {
                s_in_swr_alarm = true;
                lv_obj_remove_flag(s_swr_alarm_cont, LV_OBJ_FLAG_HIDDEN);
                lv_obj_move_foreground(s_swr_alarm_cont);
            }
            if (s_lbl_swr_alarm_val) {
                if (st->swr_trip_x10 >= 999U) {
                    lv_label_set_text(s_lbl_swr_alarm_val, "SWR INF  |  RF POWER FOLDED TO 5W");
                } else {
                    lv_label_set_text_fmt(s_lbl_swr_alarm_val,
                                          "SWR %u.%u : 1  |  RF POWER FOLDED TO 5W",
                                          (unsigned)(st->swr_trip_x10 / 10U),
                                          (unsigned)(st->swr_trip_x10 % 10U));
                }
            }
            uint32_t bg = st->swr_flash_on ? 0xD50000 : 0xFFFFFF;
            uint32_t fg = st->swr_flash_on ? 0xFFFFFF : 0xB71C1C;
            lv_obj_set_style_bg_color(s_swr_alarm_cont, lv_color_hex(bg), 0);
            lv_obj_set_style_border_color(s_swr_alarm_cont, lv_color_hex(fg), 0);
            if (s_lbl_swr_alarm_title) lv_obj_set_style_text_color(s_lbl_swr_alarm_title, lv_color_hex(fg), 0);
            if (s_lbl_swr_alarm_val)   lv_obj_set_style_text_color(s_lbl_swr_alarm_val, lv_color_hex(fg), 0);
            if (s_lbl_swr_alarm_sub)   lv_obj_set_style_text_color(s_lbl_swr_alarm_sub, lv_color_hex(fg), 0);
        } else if (s_in_swr_alarm) {
            s_in_swr_alarm = false;
            lv_obj_add_flag(s_swr_alarm_cont, LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (s_btn_pwr && s_lbl_pwr) {
        if (st->macro_busy) {
            lv_obj_set_style_bg_color(s_btn_pwr, lv_color_hex(0x3D2E00), 0);
            lv_obj_set_style_border_color(s_btn_pwr, lv_color_hex(0xFFC107), 0);
            lv_obj_set_style_text_color(s_lbl_pwr, lv_color_hex(0xFFC107), 0);
        } else if (st->online) {
            lv_obj_set_style_bg_color(s_btn_pwr, lv_color_hex(0x0B291B), 0);
            lv_obj_set_style_border_color(s_btn_pwr, lv_color_hex(0x00E676), 0);
            lv_obj_set_style_text_color(s_lbl_pwr, lv_color_hex(0x00E676), 0);
        } else {
            lv_obj_set_style_bg_color(s_btn_pwr, lv_color_hex(0x3B0A0E), 0);
            lv_obj_set_style_border_color(s_btn_pwr, lv_color_hex(0xFF3B30), 0);
            lv_obj_set_style_text_color(s_lbl_pwr, lv_color_hex(0xFF3B30), 0);
        }
    }

    if (s_lbl_vfo && s_vfo_odo_cont) {
        if (!st->online) {
            bool was_hidden = lv_obj_has_flag(s_lbl_vfo, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_vfo_odo_cont, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_lbl_vfo, LV_OBJ_FLAG_HIDDEN);
            lv_label_set_text(s_lbl_vfo, "CAT OFFLINE");
            lv_obj_set_style_text_color(s_lbl_vfo, lv_color_hex(0xFF5555), 0);
            if (was_hidden || s_prev_vfo_hz != 0U) {
                realign_vfo_and_clar();
            }
            s_prev_vfo_hz = 0;
            s_prev_vfo_num[0] = '\0';
        } else {
            char fbuf[32];
            cat_format_freq_mhz(st->vfo_a_hz, fbuf, sizeof(fbuf));
            lv_obj_add_flag(s_lbl_vfo, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_vfo_odo_cont, LV_OBJ_FLAG_HIDDEN);
            uint32_t fcol = st->is_tx ? 0xFF3B30 : 0x00E676;
            update_vfo_odometer(fbuf, st->vfo_a_hz, fcol);
        }
    }

    if (s_lbl_vfo_clar) {
        if (st->online && st->clar_rx_on) {
            lv_label_set_text_fmt(s_lbl_vfo_clar, "CLAR %+d", (int)st->clar_offset_hz);
            realign_vfo_and_clar();
            lv_obj_remove_flag(s_lbl_vfo_clar, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_lbl_vfo_clar, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (s_clar_modal && !lv_obj_has_flag(s_clar_modal, LV_OBJ_FLAG_HIDDEN)) {
        refresh_clar_modal(st);
    }

    if (s_lbl_mode) {
        lv_label_set_text(s_lbl_mode, st->mode_str);
        lv_obj_set_style_text_color(s_lbl_mode,
            st->is_tx ? lv_color_hex(0xFF3B30) : lv_color_hex(0xFFD54F), 0);
    }

    if (s_scissor_save_slot > 0U && st->dsp_rx_mask != 0U) {
        s_scissor_save_mask |= st->dsp_rx_mask;
        if ((s_scissor_save_mask & SCISSOR_SYNC_REQ_MASK) == SCISSOR_SYNC_REQ_MASK) {
            scissor_commit_save(st, lv_tick_get());
        }
    }
    scissor_refresh_ui();

    if (s_state_pill && s_lbl_state) {
        char tbuf[24];
        cat_format_state_timer(st->state_elapsed_sec, tbuf, sizeof(tbuf));

        if (st->trx_state == CAT_TRX_TX) {
            lv_obj_set_style_text_font(s_lbl_state, UI_FONT_24, 0);
            lv_label_set_text_fmt(s_lbl_state, "TX %s", tbuf);
            if (st->tx_alarm_flash_on) {
                lv_obj_set_style_bg_color(s_state_pill, lv_color_hex(0xFF1744), 0);
                lv_obj_set_style_border_color(s_state_pill, lv_color_hex(0xFFFFFF), 0);
                lv_obj_set_style_text_color(s_lbl_state, lv_color_hex(0xFFFFFF), 0);
            } else {
                lv_obj_set_style_bg_color(s_state_pill, lv_color_hex(0x3B0A0E), 0);
                lv_obj_set_style_border_color(s_state_pill, lv_color_hex(0xFF3B30), 0);
                lv_obj_set_style_text_color(s_lbl_state, lv_color_hex(0xFF3B30), 0);
            }
        } else if (st->trx_state == CAT_TRX_RX) {
            lv_obj_set_style_text_font(s_lbl_state, UI_FONT_18, 0);
            lv_label_set_text_fmt(s_lbl_state, "RX  %s", tbuf);
            lv_obj_set_style_bg_color(s_state_pill, lv_color_hex(0x0B291B), 0);
            lv_obj_set_style_border_color(s_state_pill, lv_color_hex(0x00E676), 0);
            lv_obj_set_style_text_color(s_lbl_state, lv_color_hex(0x00E676), 0);
        } else if (st->trx_state == CAT_TRX_SQ) {
            lv_obj_set_style_text_font(s_lbl_state, UI_FONT_18, 0);
            lv_label_set_text_fmt(s_lbl_state, "SQ  %s", tbuf);
            lv_obj_set_style_bg_color(s_state_pill, lv_color_hex(0x0D253F), 0);
            lv_obj_set_style_border_color(s_state_pill, lv_color_hex(0x42A5F5), 0);
            lv_obj_set_style_text_color(s_lbl_state, lv_color_hex(0x42A5F5), 0);
        } else {
            lv_obj_set_style_text_font(s_lbl_state, LV_FONT_DEFAULT, 0);
            lv_label_set_text(s_lbl_state, "OFFLINE");
            lv_obj_set_style_bg_color(s_state_pill, lv_color_hex(0x141A24), 0);
            lv_obj_set_style_border_color(s_state_pill, lv_color_hex(0x455A64), 0);
            lv_obj_set_style_text_color(s_lbl_state, lv_color_hex(0x90A4AE), 0);
        }
    }

    /* Wake display immediately if TX begins while in standby */
    if (st->trx_state == CAT_TRX_TX && s_sleeping) {
        set_standby_state(false);
    }

    if (s_in_ameter_view) {
        ameter_update_ui(st);
    }
    if (s_in_scope_view && !st->is_tx) {
        s_scope_sm_target_raw = st->rm0_raw;
        if (s_scope_sm_peak_raw != st->rm0_peak_raw) {
            s_scope_sm_peak_raw = st->rm0_peak_raw;
            scope_smeter_update_geom(false, true);
        }
    }
    if (s_in_qrm_view && !s_in_tx_view) {
        qrm_sync_from_rig(st);
    }

    /* Show TX Dashboard during TX AND for 2s after unkeying (unless in Analog Meter or Amp Monitor view) */
    bool show_tx = !s_in_ameter_view && !s_in_amp_mon_view &&
                   ((st->trx_state == CAT_TRX_TX) || st->tx_screen_hold);
    if (show_tx != s_in_tx_view) {
        if (show_tx) {
            if (s_in_mode_view) {
                s_in_mode_view = false;
                if (s_mode_cont) lv_obj_add_flag(s_mode_cont, LV_OBJ_FLAG_HIDDEN);
            }
            if (s_in_freq_view) {
                s_in_freq_view = false;
                if (s_freq_cont) lv_obj_add_flag(s_freq_cont, LV_OBJ_FLAG_HIDDEN);
            }
            if (s_in_qrm_view && s_qrm_cont) {
                lv_obj_add_flag(s_qrm_cont, LV_OBJ_FLAG_HIDDEN);
            }
            if (s_scope_open_pending) {
                s_scope_open_pending = false;
                s_scope_ack_yellow = false;
                scope_refresh_pill_style();
            }
            if (s_scope_cfg_modal) {
                lv_obj_add_flag(s_scope_cfg_modal, LV_OBJ_FLAG_HIDDEN);
            }
            clar_stop_repeat();
            if (s_clar_modal) {
                lv_obj_add_flag(s_clar_modal, LV_OBJ_FLAG_HIDDEN);
            }
            if (s_in_scope_view && s_scope_cont) {
                lv_obj_add_flag(s_scope_cont, LV_OBJ_FLAG_HIDDEN);
            }
            lv_obj_add_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_tx_cont, LV_OBJ_FLAG_HIDDEN);
            {
                /* Reset unpolled TX multistate buttons on page load so Tap 1 sends State 0 */
                int tx_cnt = 0;
                cat_btn_t *txb = btn_store_get_tx_buttons(&tx_cnt);
                if (txb) {
                    for (int i = 0; i < tx_cnt; i++) {
                        cat_btn_t *b = &txb[i];
                        if (b->type == BTN_TYPE_MULTISTATE && b->state_count >= 2 &&
                            !(b->poll_sec > 0 && b->poll_cmd[0] != '\0')) {
                            b->cur_state = -1;
                        }
                    }
                }
            }
            {
                uint32_t now_ms = lv_tick_get();
                radio_tx_led_reset(now_ms);
                dual_amp_led_reset(now_ms);
                txt_peak_hold_reset(&s_ph_rad_po,  0.0f,   now_ms);
                txt_peak_hold_reset(&s_ph_rad_swr, 0.0f,   now_ms);
                txt_peak_hold_reset(&s_ph_rad_alc, 0.0f,   now_ms);
                txt_peak_hold_reset(&s_ph_amp_po,  0.0f,   now_ms);
                txt_peak_hold_reset(&s_ph_amp_swr, 100.0f, now_ms);
                txt_peak_hold_reset(&s_ph_amp_rev, 0.0f,   now_ms);
            }
        } else {
            lv_obj_add_flag(s_tx_cont, LV_OBJ_FLAG_HIDDEN);
            if (s_in_qrm_view && s_qrm_cont) {
                lv_obj_remove_flag(s_qrm_cont, LV_OBJ_FLAG_HIDDEN);
                qrm_sync_from_rig(st);
            } else if (s_in_scope_view && s_scope_cont) {
                lv_obj_remove_flag(s_scope_cont, LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_remove_flag(s_tab_cont, LV_OBJ_FLAG_HIDDEN);
                lv_obj_remove_flag(s_grid_cont, LV_OBJ_FLAG_HIDDEN);
            }
        }
        s_in_tx_view = show_tx;
        if (show_tx) {
            ui_panel_update_amp_state(amp_client_get_status());
        }
    }

    if (s_in_mode_view) {
        refresh_mode_highlights(st->mode_str);
    }
    if (s_in_freq_view) {
        refresh_band_highlights(st->vfo_a_hz);
    }

    /* Update live Radio Segmented LEDs & readouts only while actively transmitting (frozen during 2s hold) */
    if (st->trx_state == CAT_TRX_TX && s_r_po_leds[0] && s_r_swr_leds[0] && s_r_alc_leds[0]) {
        uint32_t now_ms = lv_tick_get();
        uint8_t held_po_raw  = (uint8_t)txt_peak_hold_update(&s_ph_rad_po, st->po_raw, now_ms);
        uint8_t held_swr_raw = (uint8_t)txt_peak_hold_update(&s_ph_rad_swr,
                                   (st->po_raw > 0U || st->swr_raw > 0U) ? st->swr_raw : 0U, now_ms);
        uint8_t held_alc_raw = (uint8_t)txt_peak_hold_update(&s_ph_rad_alc, st->alc_raw, now_ms);

        uint16_t r_w      = cat_meter_po_watts(st->po_raw);
        uint16_t r_w_held = cat_meter_po_watts(held_po_raw);
        uint16_t r_pk     = cat_meter_po_watts(st->po_peak_raw);

        rad_ramp_set_target(&s_rad_po_ramp, (float)r_w, now_ms);
        s_rad_po_pk_w = (float)r_pk;

        uint16_t swr_live = cat_meter_swr_x10(st->swr_raw);
        if (st->po_raw > 0U || st->swr_raw > 0U) {
            s_rad_swr_has_rf = true;
            float swr_f = (swr_live > 30U) ? 30.0f : (float)swr_live;
            if (swr_f < 10.0f) swr_f = 10.0f;
            rad_ramp_set_target(&s_rad_swr_ramp, swr_f, now_ms);
        } else {
            rad_ramp_set_target(&s_rad_swr_ramp, 10.0f, now_ms);
        }

        uint8_t alc_log = alc_to_log(st->alc_raw);
        uint8_t alc_pk  = alc_to_log(st->alc_peak_raw);
        rad_ramp_set_target(&s_rad_alc_ramp, (float)alc_log, now_ms);
        s_rad_alc_pk_log = (float)alc_pk;

        /* Radio-Only readouts (0-120W: Yellow 80-99W, Red >=100W; SWR: Yellow 1.4-1.9, Red >=2.0) */
        uint32_t po_col = (r_w_held >= 100U) ? 0xFF3B30 : ((r_w_held >= 80U) ? 0xFFD54F : 0x00E676);
        lv_label_set_text_fmt(s_lbl_po_val, "%u W", (unsigned)r_w_held);
        lv_obj_set_style_text_color(s_lbl_po_val, lv_color_hex(po_col), 0);

        uint16_t swr10 = cat_meter_swr_x10(held_swr_raw);
        uint32_t swr_col = (swr10 >= 20U) ? 0xFF3B30 : ((swr10 >= 14U) ? 0xFFD54F : 0x00E676);
        if (swr10 >= 999U) {
            lv_label_set_text(s_lbl_swr_val, "INF");
        } else {
            lv_label_set_text_fmt(s_lbl_swr_val, "%u.%u : 1", (unsigned)(swr10 / 10U), (unsigned)(swr10 % 10U));
        }
        lv_obj_set_style_text_color(s_lbl_swr_val, lv_color_hex(swr_col), 0);

        uint32_t alc_col = (held_alc_raw > 70U) ? 0xFF3B30 : 0x42A5F5;
        lv_label_set_text(s_lbl_alc_val, (held_alc_raw > 70U) ? "OVER" : "OK");
        lv_obj_set_style_text_color(s_lbl_alc_val, lv_color_hex(alc_col), 0);

        /* Dual-Stack Left Column readouts (Drive 0-35W: Yellow >=20W, Red >=30W; SWR unified) */
        if (s_d_lbl_rpo && s_d_lbl_rswr && s_d_lbl_ralc) {
            uint32_t rpo_col = (r_w_held >= 30U) ? 0xFF3B30 : ((r_w_held >= 20U) ? 0xFFD54F : 0x00E676);
            lv_label_set_text_fmt(s_d_lbl_rpo, "%u W", (unsigned)r_w_held);
            lv_obj_set_style_text_color(s_d_lbl_rpo, lv_color_hex(rpo_col), 0);

            if (swr10 >= 999U) lv_label_set_text(s_d_lbl_rswr, "INF");
            else lv_label_set_text_fmt(s_d_lbl_rswr, "%u.%u : 1", (unsigned)(swr10 / 10U), (unsigned)(swr10 % 10U));
            lv_obj_set_style_text_color(s_d_lbl_rswr, lv_color_hex(swr_col), 0);

            lv_label_set_text(s_d_lbl_ralc, (held_alc_raw > 70U) ? "OVER" : "OK");
            lv_obj_set_style_text_color(s_d_lbl_ralc, lv_color_hex(alc_col), 0);
        }

        radio_tx_led_render();
    }

    if (s_lbl_log) {
        if (!st->online) {
            lv_label_set_text(s_lbl_log, "OFFLINE");
        } else if (st->is_mem_mode) {
            if (st->mem_name[0] != '\0') {
                lv_label_set_text_fmt(s_lbl_log, "MEM %03u  |  %s",
                                      (unsigned)st->mem_ch, st->mem_name);
            } else {
                lv_label_set_text_fmt(s_lbl_log, "MEM %03u", (unsigned)st->mem_ch);
            }
        } else {
            lv_label_set_text(s_lbl_log, st->op_mode_str[0] ? st->op_mode_str : "VFO");
        }
    }

    if (!show_tx) {
        refresh_button_visuals();
        if (s_in_scope_view) {
            refresh_scope_button_visuals();
        }
    } else {
        refresh_tx_button_visuals();
    }
}

void ui_panel_set_net_status(const char *ip_str)
{
    if (ip_str && ip_str[0] != '\0') {
        snprintf(s_net_ip_str, sizeof(s_net_ip_str), "%s", ip_str);
        refresh_cfg_ip_modal();
    }
}





