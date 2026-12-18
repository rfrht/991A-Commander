#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "ui_panel.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize ESP-NETIF, default event loop, RJ45 IP101 Ethernet (preferred route),
 * and NVS-backed optional ESP32-C6 Wi-Fi (starts disabled unless enabled in NVS). */
esp_err_t p4_net_init(void);

/* Fill ui_net_ops_t for ui_panel_set_net_ops(). */
void p4_net_get_ui_ops(ui_net_ops_t *out_ops);

/* Poll network state changes from app_main (call inside LVGL + state lock).
 * Returns true if network state or active IP changed. */
bool p4_net_poll_state(ui_net_state_t *out_state, char *active_ip, size_t active_ip_sz);

#ifdef __cplusplus
}
#endif
