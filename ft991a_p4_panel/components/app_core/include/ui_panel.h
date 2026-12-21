#pragma once

#include <stdbool.h>
#include "lvgl.h"
#include "cat_engine.h"
#include "amp_client.h"
#include "remote_link.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*cat_tx_cb_t)(const char *cat_cmd);
typedef void (*ui_http_toggle_cb_t)(bool enable);
typedef void (*ui_standby_cb_t)(bool sleeping);
typedef void (*ui_quiesce_cb_t)(bool quiesce);
typedef void (*ui_backlight_cb_t)(uint8_t pct, bool commit);
typedef void (*ui_scope_cfg_cb_t)(bool active, uint32_t if_hz, uint32_t sample_rate_hz, int16_t gain_db10, int16_t ppm);
typedef void (*ui_remote_cfg_cb_t)(void);
typedef void (*ui_lock_fn_t)(void);

#define UI_WIFI_SCAN_MAX 12

typedef struct {
    char   ssid[33];
    int8_t rssi;
    bool   secure;
} ui_wifi_ap_t;

typedef struct {
    bool   eth_link_up;
    bool   eth_has_ip;
    char   eth_ip[20];

    bool   wifi_enabled;
    bool   wifi_connected;
    bool   wifi_connecting;
    bool   wifi_scanning;
    int8_t wifi_rssi;
    char   wifi_ssid[33];
    char   wifi_ip[20];
    char   wifi_status[48];
} ui_net_state_t;

typedef struct {
    void (*set_wifi_enabled)(bool enable, void *ctx);
    void (*connect_wifi)(const char *ssid, const char *pass, void *ctx);
    void (*start_scan)(void *ctx);
    int  (*get_scan_results)(ui_wifi_ap_t *out, int max_count, void *ctx);
    void (*get_saved_creds)(char *ssid_out, size_t ssid_sz, char *pass_out, size_t pass_sz, void *ctx);
    void *ctx;
} ui_net_ops_t;

void ui_panel_init(cat_tx_cb_t tx_cb);
void ui_panel_set_net_status(const char *ip_str);
void ui_panel_set_net_ops(const ui_net_ops_t *ops);
void ui_panel_update_net_state(const ui_net_state_t *st);
void ui_panel_reload_all(void);
void ui_panel_update_rig_state(const cat_rig_state_t *st);
void ui_panel_update_amp_state(const amp_status_t *st);
void ui_panel_update_remote_state(const remote_status_t *st);
void ui_panel_set_http_toggle_cb(ui_http_toggle_cb_t cb);
void ui_panel_set_standby_cb(ui_standby_cb_t cb);
void ui_panel_set_quiesce_cb(ui_quiesce_cb_t cb);
void ui_panel_set_backlight_cb(ui_backlight_cb_t cb);
void ui_panel_set_scope_cfg_cb(ui_scope_cfg_cb_t cb);
void ui_panel_set_scope_available(bool available);
void ui_panel_set_remote_cfg_cb(ui_remote_cfg_cb_t cb);
void ui_panel_set_state_lock_cb(ui_lock_fn_t lock_cb, ui_lock_fn_t unlock_cb);
void ui_panel_tick(void);

#ifdef __cplusplus
}
#endif



