#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AMP_STATE_OFFLINE   = 0,
    AMP_STATE_STANDBY   = 1, /* Bypass (48V PSU on, RF bypassed) */
    AMP_STATE_WAIT      = 2,
    AMP_STATE_OPERATE   = 3,
    AMP_STATE_QUIESCENT = 4  /* Quiescent (48V PSU off, Wi-Fi alive) */
} amp_op_state_t;

/* ControlLink v2 protection fault types (SL_MSG_BACKEND_EVENT flags & 0x0002) */
#define AMP_FAULT_NONE        0U
#define AMP_FAULT_HIGH_INPUT  1U
#define AMP_FAULT_HIGH_OUTPUT 2U
#define AMP_FAULT_HIGH_SWR    3U
#define AMP_FAULT_LOW_GAIN    4U
#define AMP_FAULT_HIGH_TEMP   5U
#define AMP_FAULT_PSU_VOLT    6U
#define AMP_FAULT_OVER_CURR   7U
#define AMP_FAULT_TEMP_SENS   8U
#define AMP_FAULT_FAN_STALL   9U
#define AMP_FAULT_PSU_UNAVAIL 10U
#define AMP_FAULT_PSU_LINK    11U

/* ControlLink v2 TX block reasons (SL_MSG_BACKEND_STATE flags & 0x0002, pl[12]) */
#define AMP_BLOCK_NONE        0U
#define AMP_BLOCK_UNK_BAND    1U
#define AMP_BLOCK_NO_BAND     2U
#define AMP_BLOCK_SETTINGS    3U
#define AMP_BLOCK_STANDBY     4U
#define AMP_BLOCK_POWER_OFF   5U
#define AMP_BLOCK_PSU_WAIT    6U

typedef enum {
    AMP_LINK_WS     = 0,
    AMP_LINK_SERIAL = 1
} amp_link_mode_t;

typedef struct {
    amp_op_state_t state;
    bool           ws_connected;
    bool           fast_link;        /* true when backed by low-latency USB serial */
    bool           disconnect_flash_active;
    bool           disconnect_flash_on;
    uint8_t        power_level;      /* 0 = Low, 2 = High */
    int16_t        temp_c_x10;       /* Heatsink C * 10 */
    uint8_t        fan_pct;
    uint16_t       psu_volts_x10;    /* DC output Volts * 10 */
    uint16_t       psu_amps_x10;     /* DC current Amps * 10 */
    uint16_t       in_fwd_x10;       /* Input drive Watts * 10 */
    uint16_t       out_fwd_x10;      /* Forward output Watts * 10 */
    uint16_t       out_rev_x10;      /* Reflected Watts * 10 */
    uint16_t       out_fwd_peak_x10; /* Peak forward Watts * 10 */
    uint16_t       swr_x100;         /* Output SWR * 100 (100=1.00, 999=INF) */
    uint8_t        fault_type;       /* 0 = none, 1..11 = latched protection fault */
    uint8_t        block_reason;     /* 0 = none, 1..10 = TX block reason */
    uint16_t       fault_val_x10;    /* Protection trip value * 10 */
    uint32_t       rf_seq;           /* Incremented only on fresh RF telemetry/clear */
    uint32_t       state_seq;        /* Incremented on PSU/thermal/state updates */
} amp_status_t;

typedef int  (*amp_ws_send_fn_t)(const uint8_t *data, size_t len, void *ctx);
typedef void (*amp_ws_close_fn_t)(void *ctx);
typedef bool (*amp_wake_fn_t)(void *ctx);
typedef void (*amp_cat_tx_fn_t)(const char *cat_cmd, void *ctx);
typedef void (*amp_state_cb_t)(const amp_status_t *st, void *ctx);
typedef void (*amp_remote_ctrl_fn_t)(uint8_t ctrl_type, void *ctx);

void amp_client_init(amp_ws_send_fn_t ws_send, void *ws_ctx,
                     amp_cat_tx_fn_t cat_tx, void *cat_ctx);
void amp_client_set_ws_close_cb(amp_ws_close_fn_t ws_close, void *ctx);
void amp_client_set_wake_cb(amp_wake_fn_t wake_cb, void *ctx);
void amp_client_set_state_cb(amp_state_cb_t cb, void *cb_ctx);
void amp_client_set_transport(amp_link_mode_t mode,
                              amp_ws_send_fn_t send_fn, void *send_ctx,
                              amp_ws_close_fn_t close_fn, void *close_ctx,
                              amp_wake_fn_t wake_fn, void *wake_ctx);

/* Called by WebSocket transport layer */
void amp_client_on_ws_open(uint32_t now_ms);
void amp_client_on_ws_close(uint32_t now_ms);
void amp_client_on_ws_close_quiet(uint32_t now_ms);
void amp_client_on_ws_connect_fail(uint32_t now_ms);
void amp_client_on_ws_frame(const uint8_t *data, size_t len, uint32_t now_ms);
void amp_client_on_ws_activity(uint32_t now_ms);

/* Periodic tick (silence watchdog + 2x disconnect flash cadence) */
void amp_client_tick(uint32_t now_ms);

/* Sends ControlLink v2 bypass.toggle (cmd = 6), or triggers wake_cb from Quiescent */
bool amp_client_toggle_bypass(void);
bool amp_client_toggle_power_level(void);
/* Sends ControlLink v2 power.off (cmd = 11) to enter Quiescent soft-off */
bool amp_client_power_off(void);

void amp_client_set_remote_client_mode(bool enable);
void amp_client_set_remote_ctrl_cb(amp_remote_ctrl_fn_t cb, void *ctx);
void amp_client_apply_remote_state(const amp_status_t *remote_st, uint32_t now_ms);
void amp_client_apply_remote_rf(uint16_t in_fwd_x10, uint16_t out_fwd_x10,
                                uint16_t out_rev_x10, uint16_t out_fwd_peak_x10,
                                uint16_t swr_x100, uint32_t now_ms);

const amp_status_t *amp_client_get_status(void);
bool amp_client_is_standby_allowed(void);

#ifdef __cplusplus
}
#endif


