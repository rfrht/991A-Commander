#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAX_PANEL_BANKS_CAP   64
#define MAX_PANEL_BUTTONS     15
#define MAX_TX_BUTTONS        5
#define MAX_SCOPE_BUTTONS     4
#define MAX_BTN_STATES        5
#define BANK_NAME_MAX         24
#define BTN_LABEL_MAX         24
#define BTN_STATE_LBL_MAX     12
#define BTN_CMD_MAX           48
#define BTN_POLL_CMD_MAX      16
#define BTN_MATCH_MAX         32
#define DEFAULT_TX_WARN_SEC   480U  /* 8 minutes */
#define DEFAULT_SWR_PROT_X10  30U   /* 3.0 : 1 */
#define BACKLIGHT_MIN_PCT     10U
#define BACKLIGHT_MAX_PCT     100U
#define BACKLIGHT_DEFAULT_PCT 100U
#define MAX_QRM_PRESETS       2
#define QRM_PRESET_LBL_MAX    16
#define QRM_PRESET_CMD_MAX    64
#define MAX_SCOPE_BANDS       12
#define SCOPE_BAND_NAME_MAX   8

typedef enum {
    BTN_TYPE_MOMENTARY  = 0,
    BTN_TYPE_MULTISTATE = 1,
    BTN_TYPE_DVS        = 2
} cat_btn_type_t;

typedef struct {
    char label[BTN_STATE_LBL_MAX];
    char cmd[BTN_CMD_MAX];
    char match[BTN_MATCH_MAX];
} cat_btn_state_t;

typedef struct {
    char            label[BTN_LABEL_MAX];
    uint32_t        color_hex;
    bool            enabled;
    bool            amp_stby_only;     /* Grayed out unless Amp is in Standby */
    cat_btn_type_t  type;

    uint8_t         state_count;
    cat_btn_state_t states[MAX_BTN_STATES];
    char            poll_cmd[BTN_POLL_CMD_MAX];
    uint16_t        poll_sec;

    uint8_t         dvs_channel;
    uint16_t        dvs_pause_sec;
    bool            dvs_mute_tx;

    int8_t          cur_state;
    uint32_t        last_poll_ms;
} cat_btn_t;

typedef struct {
    char      name[BANK_NAME_MAX];
    bool      enabled;
    cat_btn_t buttons[MAX_PANEL_BUTTONS];
} cat_bank_t;

typedef struct {
    bool enabled;
    char cmd_on[BTN_CMD_MAX];
    char cmd_off[BTN_CMD_MAX];
} panel_pwr_cfg_t;

typedef enum {
    AMP_TRANSPORT_WS     = 0,
    AMP_TRANSPORT_SERIAL = 1
} amp_transport_t;

typedef struct {
    bool            enabled;
    amp_transport_t transport;
    char            ip[40];
    char            serial_dev[128];
    char            cmd_on_operate[64];
    char            cmd_on_standby[64];
} panel_amp_cfg_t;

typedef struct {
    bool enabled;
    char cmd_mox_on[64];
    char cmd_mox_off[64];
} panel_headset_cfg_t;

typedef struct {
    char label[QRM_PRESET_LBL_MAX];
    char cmd[QRM_PRESET_CMD_MAX];
} panel_qrm_preset_t;

typedef struct {
    char     name[SCOPE_BAND_NAME_MAX];
    uint32_t min_khz;
    uint32_t max_khz;
} panel_scope_band_t;

typedef struct {
    uint32_t           if_hz;
    bool               invert_spectrum;
    int16_t            ppm;
    int16_t            gain_db10;      /* 0 = Auto, else dB * 10 (e.g. 280 = 28.0 dB) */
    int8_t             floor_db;       /* Waterfall/spectrum noise floor (-120..-50 dB) */
    uint8_t            span_db;        /* Dynamic range (40..80 dB) */
    int16_t            lsb_off_hz;     /* IF offset (Hz) for LSB / CW-L / RTTY-L / DATA-L */
    int16_t            usb_off_hz;     /* IF offset (Hz) for USB / CW-U / RTTY-U / DATA-U */
    uint8_t            wf_speed;       /* 0 = FAST, 1 = MED, 2 = SLOW, 3 = V.SLOW */
    panel_scope_band_t bands[MAX_SCOPE_BANDS];
} panel_scope_cfg_t;

typedef enum {
    REMOTE_ROLE_LOCAL  = 0,
    REMOTE_ROLE_SERVER = 1,
    REMOTE_ROLE_CLIENT = 2
} remote_role_t;

typedef enum {
    REMOTE_PROF_LAN = 0,
    REMOTE_PROF_WAN = 1
} remote_profile_t;

#define REMOTE_DEFAULT_PORT        9911U
#define REMOTE_DEFAULT_LAN_TMO_SEC 2U
#define REMOTE_DEFAULT_WAN_TMO_SEC 5U

typedef struct {
    remote_role_t    role;
    remote_profile_t profile;
    bool             no_audio;
    char             server_ip[64];
    uint16_t         port;
    uint16_t         lan_timeout_sec;
    uint16_t         wan_timeout_sec;
} panel_remote_cfg_t;

typedef struct {
    uint32_t           tx_warn_sec;
    int                active_bank;
    bool               http_enabled;
    int16_t            gmt_offset_min;     /* Local GMT offset in minutes (e.g. -180 = UTC-3) */
    bool               swr_prot_enabled;   /* Disarm TX + foldback 5W on high SWR */
    uint16_t           swr_prot_x10;       /* Threshold * 10 (e.g. 30 => 3.0:1) */
    uint16_t           sleep_timeout_min;  /* Touch inactivity standby in minutes (0 = off) */
    uint8_t            backlight_pct;      /* Display backlight brightness (10..100%) */
    panel_pwr_cfg_t    pwr;
    panel_amp_cfg_t    amp;
    panel_headset_cfg_t headset;
    panel_qrm_preset_t qrm_presets[MAX_QRM_PRESETS];
    panel_scope_cfg_t  scope;
    panel_remote_cfg_t remote;
    cat_bank_t        *banks;
    int             bank_count;
    int             bank_cap;
    cat_btn_t       tx_buttons[MAX_TX_BUTTONS];
    cat_btn_t       scope_buttons[MAX_SCOPE_BUTTONS];
} panel_cfg_t;

void         btn_store_init_blank_btn(cat_btn_t *b, int idx);
void         btn_store_init_defaults(void);
panel_cfg_t *btn_store_get_cfg(void);

int          btn_store_get_bank_count(void);
bool         btn_store_resize_banks(int new_count);

int          btn_store_get_active_bank(void);
void         btn_store_set_active_bank(int bank_idx);

cat_bank_t  *btn_store_get_bank(int bank_idx);
cat_btn_t   *btn_store_get_all(int *out_count);
cat_btn_t   *btn_store_get_tx_buttons(int *out_count);
cat_btn_t   *btn_store_get_scope_buttons(int *out_count);

void         btn_store_invalidate_active_polls(void);

uint32_t     btn_store_get_tx_warn_sec(void);

#ifdef __cplusplus
}
#endif



