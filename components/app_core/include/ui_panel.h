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
typedef void (*ui_scope_cfg_cb_t)(bool active, uint32_t if_hz, uint32_t sample_rate_hz, int16_t gain_db10, int16_t ppm);
typedef void (*ui_remote_cfg_cb_t)(void);

void ui_panel_init(cat_tx_cb_t tx_cb);
void ui_panel_set_net_status(const char *ip_str);
void ui_panel_reload_all(void);
void ui_panel_update_rig_state(const cat_rig_state_t *st);
void ui_panel_update_amp_state(const amp_status_t *st);
void ui_panel_update_remote_state(const remote_status_t *st);
void ui_panel_set_http_toggle_cb(ui_http_toggle_cb_t cb);
void ui_panel_set_standby_cb(ui_standby_cb_t cb);
void ui_panel_set_scope_cfg_cb(ui_scope_cfg_cb_t cb);
void ui_panel_set_scope_available(bool available);
void ui_panel_set_remote_cfg_cb(ui_remote_cfg_cb_t cb);
void ui_panel_tick(void);

#ifdef __cplusplus
}
#endif



