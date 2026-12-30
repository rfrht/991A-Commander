#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef int (*cat_tx_fn_t)(const char *data, size_t len, void *user_ctx);

typedef enum {
    CAT_TRX_OFFLINE = 0,
    CAT_TRX_SQ,
    CAT_TRX_RX,
    CAT_TRX_TX
} cat_trx_state_t;

typedef struct {
    uint32_t        vfo_a_hz;
    char            mode_str[12];
    bool            is_tx;
    bool            is_busy;
    bool            online;
    bool            macro_busy;
    bool            vox_on;            /* VX0/VX1 state for remote TX audio gating */
    cat_trx_state_t trx_state;
    uint32_t        state_since_ms;
    uint32_t        state_elapsed_sec;
    bool            tx_alarm_flash_on;
    uint32_t        last_rx_ms;

    /* DVS contest repeater live state */
    bool            dvs_active;
    int8_t          dvs_bank;
    int8_t          dvs_btn;
    uint8_t         dvs_ch;
    bool            dvs_in_tx;
    bool            dvs_mute_tx;
    uint16_t        dvs_rem_sec;

    /* Live TX RF telemetry (raw 0..255 from RM5/RM6/RM4 + 2s peak hold) */
    uint8_t         po_raw;
    uint8_t         swr_raw;
    uint8_t         alc_raw;
    uint8_t         po_peak_raw;
    uint8_t         alc_peak_raw;
    uint8_t         meter_rx_mask;     /* Bitmask of meter(s) updated by latest RX frame */
    bool            tx_screen_hold;    /* True for 2s after unkeying TX */

    /* High-SWR protection trip state */
    bool            swr_tripped;
    uint16_t        swr_trip_x10;
    bool            swr_flash_on;

    /* Operating mode from IF; (VFO/MEM/MTUNE/QMB/PMS/HOME) & on-demand MT; tag */
    char            op_mode_str[12];
    bool            is_mem_mode;
    uint16_t        mem_ch;
    char            mem_name[16];
    uint8_t         rpt_shift;         /* IF P10: 0=Simplex, 1=Plus(+), 2=Minus(-) */
    bool            rev_active;        /* True while REV; repeater-input listen is active */

    /* RX Clarifier (CLAR) state from IF; */
    bool            clar_rx_on;
    int16_t         clar_offset_hz;    /* -9999 .. +9999 Hz */

    /* Dedicated Analog Meter, Scope S-Meter & Amp Monitor modes */
    bool            analog_meter_mode;
    bool            scope_mode;
    bool            amp_mon_mode;
    uint8_t         rm0_raw;
    uint8_t         rm0_peak_raw;
    uint8_t         meter_sel;         /* FT-991A MS: 0=COMP 1=ALC 2=PO 3=SWR 4=ID 5=VDD */

    /* Interactive QRM / Passband Console DSP state */
    bool            qrm_console_mode;
    uint16_t        dsp_rx_mask;       /* Bitmask of DSP field(s) updated by the latest RX frame */
    int16_t         dsp_shift_hz;      /* IS0: -1200 .. +1200 Hz (20 Hz steps) */
    uint8_t         dsp_width_idx;     /* SH0: 0..21 (0 = mode default) */
    bool            dsp_contour_on;    /* CO00 */
    uint16_t        dsp_contour_hz;    /* CO01: 10..3200 Hz */
    int8_t          dsp_contour_lvl;   /* EX112: -40..+20 dB (default -15) */
    uint8_t         dsp_contour_width; /* EX113: 1..11 Q width (default 10) */
    bool            dsp_notch_on;      /* BP00 */
    uint16_t        dsp_notch_hz;      /* BP01: 10..3200 Hz */
    bool            dsp_nb_on;         /* NB0 */
    bool            dsp_dnf_on;        /* BC0 (Auto Notch / DNF) */
} cat_rig_state_t;

#define CAT_DSP_BIT_SHIFT       (1U << 0)
#define CAT_DSP_BIT_WIDTH       (1U << 1)
#define CAT_DSP_BIT_CONTOUR_ON  (1U << 2)
#define CAT_DSP_BIT_CONTOUR_HZ  (1U << 3)
#define CAT_DSP_BIT_NOTCH_ON    (1U << 4)
#define CAT_DSP_BIT_NOTCH_HZ    (1U << 5)
#define CAT_DSP_BIT_NB_ON       (1U << 6)
#define CAT_DSP_BIT_DNF_ON      (1U << 7)
#define CAT_DSP_BIT_CONTOUR_LVL (1U << 8)
#define CAT_DSP_BIT_CONTOUR_W   (1U << 9)

#define CAT_METER_BIT_RM0       (1U << 0)
#define CAT_METER_BIT_PO        (1U << 1)
#define CAT_METER_BIT_SWR       (1U << 2)
#define CAT_METER_BIT_ALC       (1U << 3)

typedef void (*cat_state_cb_t)(const cat_rig_state_t *state, void *user_ctx);

void cat_engine_init(cat_tx_fn_t tx_fn, void *tx_ctx);
void cat_engine_set_state_cb(cat_state_cb_t cb, void *cb_ctx);
void cat_engine_set_polling(bool enable, uint32_t interval_ms);

int  cat_engine_send_cmd(const char *cmd);
void cat_engine_rx_bytes(const uint8_t *buf, size_t len, uint32_t now_ms);
void cat_engine_tick(uint32_t now_ms);

void cat_engine_dvs_toggle(int bank_idx, int btn_idx, uint8_t ch, uint16_t pause_sec, bool mute_tx);
void cat_engine_dvs_stop(void);
void cat_engine_rev_toggle(void);
void cat_engine_rev_cancel(void);
void cat_engine_reset_swr_trip(void);
void cat_engine_request_ntp_sync(void);
void cat_engine_set_analog_meter_mode(bool enable);
void cat_engine_set_scope_mode(bool enable);
void cat_engine_set_amp_mon_mode(bool enable);
void cat_engine_set_tx_meter_sel(uint8_t ms_code);
void cat_engine_set_qrm_console_mode(bool enable);
void cat_engine_request_qrm_sync(void);

typedef void (*cat_remote_ctrl_fn_t)(uint8_t ctrl_type, uint32_t arg0, uint32_t arg1, void *user_ctx);
typedef void (*cat_rx_frame_cb_t)(const char *frame, size_t len, void *user_ctx);

void cat_engine_set_remote_client_mode(bool enable);
void cat_engine_set_remote_ctrl_cb(cat_remote_ctrl_fn_t cb, void *cb_ctx);
void cat_engine_set_remote_cat_tx_cb(cat_tx_fn_t cb, void *cb_ctx);
void cat_engine_set_rx_frame_cb(cat_rx_frame_cb_t cb, void *cb_ctx);
void cat_engine_apply_remote_frame(const char *frame, size_t len, uint32_t now_ms);
void cat_engine_apply_remote_state(const cat_rig_state_t *remote_st, uint32_t now_ms);
void cat_engine_apply_remote_meters(uint8_t rm0, uint8_t rm0_pk,
                                    uint8_t po, uint8_t swr, uint8_t alc,
                                    uint8_t po_pk, uint8_t alc_pk,
                                    bool is_tx, bool is_busy, bool online,
                                    uint8_t meter_mask, uint32_t now_ms);

const cat_rig_state_t *cat_engine_get_state(void);
void cat_format_freq_mhz(uint32_t hz, char *out, size_t out_sz);
void cat_format_state_timer(uint32_t elapsed_sec, char *out, size_t out_sz);

/* Calibrated FT-991A meter converters */
uint16_t cat_meter_po_watts(uint8_t raw);
/* Returns SWR * 10 (e.g. 12 => 1.2:1), or 999 for INF (>= 213) */
uint16_t cat_meter_swr_x10(uint8_t raw);
void     cat_format_smeter(uint8_t raw, char *out, size_t out_sz);

/* Mode-aware FT-991A IF DSP helpers */
uint16_t cat_dsp_width_hz(const char *mode_str, uint8_t idx);
uint8_t  cat_dsp_width_max_idx(const char *mode_str);
bool     cat_dsp_is_cw_mode(const char *mode_str);
bool     cat_dsp_is_fm_mode(const char *mode_str);
bool     cat_dsp_is_if_supported(const char *mode_str);

#ifdef __cplusplus
}
#endif




