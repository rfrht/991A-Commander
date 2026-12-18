#include "p4_net.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_check.h"
#include "esp_eth.h"
#include "esp_eth_mac_esp.h"
#include "esp_eth_netif_glue.h"
#include "esp_eth_phy_ip101.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs.h"

static const char *TAG = "p4_net";

/* JC1060P470C_I_W_Y (JC-ESP32P4-M3) IP101GRI RJ45 Ethernet pinout */
#define P4_ETH_PHY_ADDR         1
#define P4_ETH_PHY_RST_GPIO     51
#define P4_ETH_MDC_GPIO         31
#define P4_ETH_MDIO_GPIO        52
#define P4_ETH_RMII_CLK_GPIO    50
#define P4_ETH_RMII_TX_EN_GPIO  49
#define P4_ETH_RMII_TXD0_GPIO   34
#define P4_ETH_RMII_TXD1_GPIO   35
#define P4_ETH_RMII_CRS_DV_GPIO 28
#define P4_ETH_RMII_RXD0_GPIO   29
#define P4_ETH_RMII_RXD1_GPIO   30

#define P4_WIFI_NVS_NS          "ft991a_wifi"
#define P4_WIFI_MAX_RETRIES     5

typedef enum {
    WCMD_SET_ENABLE = 1,
    WCMD_CONNECT    = 2,
    WCMD_SCAN       = 3,
} wifi_cmd_type_t;

typedef struct {
    wifi_cmd_type_t type;
    bool            enable;
    char            ssid[33];
    char            pass[65];
} wifi_cmd_t;

static StaticSemaphore_t s_lock_buf;
static SemaphoreHandle_t s_lock = NULL;
static QueueHandle_t     s_cmd_q = NULL;

static esp_eth_handle_t  s_eth_hdl = NULL;
static esp_netif_t      *s_eth_netif = NULL;
static esp_netif_t      *s_wifi_netif = NULL;
static bool              s_wifi_inited = false;
static bool              s_wifi_started = false;
static bool              s_wifi_user_stop = false;
static int               s_wifi_retries = 0;

static ui_net_state_t    s_state;
static ui_wifi_ap_t      s_scan_aps[UI_WIFI_SCAN_MAX];
static int               s_scan_cnt = 0;
static bool              s_dirty = true;

static char              s_saved_ssid[33] = "";
static char              s_saved_pass[65] = "";

static void net_lock(void)
{
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
}

static void net_unlock(void)
{
    if (s_lock) xSemaphoreGive(s_lock);
}

static void wifi_nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open(P4_WIFI_NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    uint8_t en = 0;
    if (nvs_get_u8(h, "en", &en) == ESP_OK) {
        s_state.wifi_enabled = (en != 0U);
    }
    size_t slen = sizeof(s_saved_ssid);
    if (nvs_get_str(h, "ssid", s_saved_ssid, &slen) != ESP_OK) {
        s_saved_ssid[0] = '\0';
    }
    size_t plen = sizeof(s_saved_pass);
    if (nvs_get_str(h, "pass", s_saved_pass, &plen) != ESP_OK) {
        s_saved_pass[0] = '\0';
    }
    nvs_close(h);
}

static void wifi_nvs_save(bool en, const char *ssid, const char *pass)
{
    nvs_handle_t h;
    if (nvs_open(P4_WIFI_NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    (void)nvs_set_u8(h, "en", en ? 1U : 0U);
    if (ssid) (void)nvs_set_str(h, "ssid", ssid);
    if (pass) (void)nvs_set_str(h, "pass", pass);
    (void)nvs_commit(h);
    nvs_close(h);
}

static void eth_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)data;
    net_lock();
    if (id == ETHERNET_EVENT_CONNECTED) {
        s_state.eth_link_up = true;
        s_dirty = true;
        ESP_LOGI(TAG, "Ethernet link UP");
    } else if (id == ETHERNET_EVENT_DISCONNECTED || id == ETHERNET_EVENT_STOP) {
        s_state.eth_link_up = false;
        s_state.eth_has_ip = false;
        s_state.eth_ip[0] = '\0';
        s_dirty = true;
        ESP_LOGI(TAG, "Ethernet link DOWN");
    }
    net_unlock();
}

static int cmp_ap_rssi_desc(const void *a, const void *b)
{
    const ui_wifi_ap_t *pa = (const ui_wifi_ap_t *)a;
    const ui_wifi_ap_t *pb = (const ui_wifi_ap_t *)b;
    return (int)pb->rssi - (int)pa->rssi;
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    if (id == WIFI_EVENT_STA_START) {
        net_lock();
        s_wifi_started = true;
        bool has_ssid = (s_saved_ssid[0] != '\0');
        if (has_ssid) {
            s_state.wifi_connecting = true;
            snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "Connecting to %.28s...", s_saved_ssid);
        } else {
            snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "Ready (tap SCAN)");
        }
        s_dirty = true;
        net_unlock();
        if (has_ssid) {
            (void)esp_wifi_connect();
        }
    } else if (id == WIFI_EVENT_STA_CONNECTED) {
        wifi_ap_record_t ap;
        memset(&ap, 0, sizeof(ap));
        (void)esp_wifi_sta_get_ap_info(&ap);
        net_lock();
        s_wifi_retries = 0;
        s_state.wifi_rssi = ap.rssi;
        snprintf(s_state.wifi_ssid, sizeof(s_state.wifi_ssid), "%s", (const char *)ap.ssid);
        snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "DHCP...");
        s_dirty = true;
        net_unlock();
    } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *ev = (const wifi_event_sta_disconnected_t *)data;
        bool retry = false;
        net_lock();
        s_state.wifi_connected = false;
        s_state.wifi_ip[0] = '\0';
        if (!s_wifi_user_stop && s_state.wifi_enabled && s_saved_ssid[0] != '\0' &&
            s_wifi_retries < P4_WIFI_MAX_RETRIES) {
            s_wifi_retries++;
            s_state.wifi_connecting = true;
            snprintf(s_state.wifi_status, sizeof(s_state.wifi_status),
                     "Retry %d/%d (r=%u)", s_wifi_retries, P4_WIFI_MAX_RETRIES,
                     ev ? (unsigned)ev->reason : 0U);
            retry = true;
        } else {
            s_state.wifi_connecting = false;
            snprintf(s_state.wifi_status, sizeof(s_state.wifi_status),
                     s_state.wifi_enabled ? "Disconnected" : "Radio Off");
        }
        s_dirty = true;
        net_unlock();
        if (retry) {
            (void)esp_wifi_connect();
        }
    } else if (id == WIFI_EVENT_SCAN_DONE) {
        uint16_t num = 0;
        (void)esp_wifi_scan_get_ap_num(&num);
        if (num > 24U) num = 24U;
        wifi_ap_record_t *recs = num ? (wifi_ap_record_t *)calloc(num, sizeof(wifi_ap_record_t)) : NULL;
        if (recs && esp_wifi_scan_get_ap_records(&num, recs) == ESP_OK) {
            ui_wifi_ap_t tmp[UI_WIFI_SCAN_MAX];
            int out_cnt = 0;
            for (uint16_t i = 0; i < num; i++) {
                const char *ss = (const char *)recs[i].ssid;
                if (!ss[0]) continue;
                int dup = -1;
                for (int j = 0; j < out_cnt; j++) {
                    if (strcmp(tmp[j].ssid, ss) == 0) { dup = j; break; }
                }
                if (dup >= 0) {
                    if (recs[i].rssi > tmp[dup].rssi) tmp[dup].rssi = recs[i].rssi;
                } else if (out_cnt < UI_WIFI_SCAN_MAX) {
                    snprintf(tmp[out_cnt].ssid, sizeof(tmp[out_cnt].ssid), "%s", ss);
                    tmp[out_cnt].rssi   = recs[i].rssi;
                    tmp[out_cnt].secure = (recs[i].authmode != WIFI_AUTH_OPEN);
                    out_cnt++;
                }
            }
            if (out_cnt > 1) {
                qsort(tmp, (size_t)out_cnt, sizeof(tmp[0]), cmp_ap_rssi_desc);
            }
            net_lock();
            memcpy(s_scan_aps, tmp, (size_t)out_cnt * sizeof(tmp[0]));
            s_scan_cnt = out_cnt;
            s_state.wifi_scanning = false;
            if (!s_state.wifi_connected && !s_state.wifi_connecting) {
                snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "Found %d APs", out_cnt);
            }
            s_dirty = true;
            net_unlock();
        } else {
            net_lock();
            s_state.wifi_scanning = false;
            s_dirty = true;
            net_unlock();
        }
        free(recs);
    }
}

static void ip_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    if (id == IP_EVENT_ETH_GOT_IP) {
        const ip_event_got_ip_t *ev = (const ip_event_got_ip_t *)data;
        net_lock();
        s_state.eth_link_up = true;
        s_state.eth_has_ip = true;
        snprintf(s_state.eth_ip, sizeof(s_state.eth_ip), IPSTR, IP2STR(&ev->ip_info.ip));
        s_dirty = true;
        ESP_LOGI(TAG, "Ethernet IP: %s", s_state.eth_ip);
        net_unlock();
    } else if (id == IP_EVENT_ETH_LOST_IP) {
        net_lock();
        s_state.eth_has_ip = false;
        s_state.eth_ip[0] = '\0';
        s_dirty = true;
        net_unlock();
    } else if (id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *ev = (const ip_event_got_ip_t *)data;
        wifi_ap_record_t ap;
        memset(&ap, 0, sizeof(ap));
        (void)esp_wifi_sta_get_ap_info(&ap);
        net_lock();
        s_state.wifi_connected = true;
        s_state.wifi_connecting = false;
        s_state.wifi_rssi = ap.rssi;
        snprintf(s_state.wifi_ip, sizeof(s_state.wifi_ip), IPSTR, IP2STR(&ev->ip_info.ip));
        snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "Connected");
        s_dirty = true;
        ESP_LOGI(TAG, "Wi-Fi IP: %s (SSID=%s)", s_state.wifi_ip, s_state.wifi_ssid);
        net_unlock();
    } else if (id == IP_EVENT_STA_LOST_IP) {
        net_lock();
        s_state.wifi_connected = false;
        s_state.wifi_ip[0] = '\0';
        s_dirty = true;
        net_unlock();
    }
}

static esp_err_t wifi_ensure_init(void)
{
    if (s_wifi_inited) return ESP_OK;

    if (!s_wifi_netif) {
        s_wifi_netif = esp_netif_create_default_wifi_sta();
        if (!s_wifi_netif) return ESP_FAIL;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t ret = esp_wifi_init(&cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL),
                        TAG, "wifi event reg failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "wifi storage failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "wifi mode failed");

    s_wifi_inited = true;
    return ESP_OK;
}

static void wifi_apply_sta_creds(const char *ssid, const char *pass)
{
    wifi_config_t wc;
    memset(&wc, 0, sizeof(wc));
    snprintf((char *)wc.sta.ssid, sizeof(wc.sta.ssid), "%s", ssid ? ssid : "");
    snprintf((char *)wc.sta.password, sizeof(wc.sta.password), "%s", pass ? pass : "");
    wc.sta.threshold.authmode = (pass && pass[0]) ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    (void)esp_wifi_set_config(WIFI_IF_STA, &wc);
}

static void wifi_worker_task(void *arg)
{
    (void)arg;
    wifi_cmd_t cmd;

    while (xQueueReceive(s_cmd_q, &cmd, portMAX_DELAY) == pdTRUE) {
        if (cmd.type == WCMD_SET_ENABLE) {
            if (cmd.enable) {
                net_lock();
                s_state.wifi_enabled = true;
                s_wifi_user_stop = false;
                s_wifi_retries = 0;
                snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "Starting C6 radio...");
                s_dirty = true;
                char cur_ssid[33];
                char cur_pass[65];
                snprintf(cur_ssid, sizeof(cur_ssid), "%s", s_saved_ssid);
                snprintf(cur_pass, sizeof(cur_pass), "%s", s_saved_pass);
                net_unlock();

                wifi_nvs_save(true, NULL, NULL);

                esp_err_t ret = wifi_ensure_init();
                if (ret != ESP_OK) {
                    net_lock();
                    s_state.wifi_enabled = false;
                    snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "C6 init failed (%s)", esp_err_to_name(ret));
                    s_dirty = true;
                    net_unlock();
                    wifi_nvs_save(false, NULL, NULL);
                    continue;
                }
                if (cur_ssid[0]) {
                    wifi_apply_sta_creds(cur_ssid, cur_pass);
                }
                if (!s_wifi_started) {
                    ret = esp_wifi_start();
                    if (ret != ESP_OK) {
                        net_lock();
                        snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "Start err (%s)", esp_err_to_name(ret));
                        s_dirty = true;
                        net_unlock();
                    }
                } else if (cur_ssid[0]) {
                    (void)esp_wifi_connect();
                }
            } else {
                net_lock();
                s_wifi_user_stop = true;
                s_state.wifi_enabled = false;
                s_state.wifi_connected = false;
                s_state.wifi_connecting = false;
                s_state.wifi_scanning = false;
                s_state.wifi_ip[0] = '\0';
                s_scan_cnt = 0;
                snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "Radio Off");
                s_dirty = true;
                net_unlock();

                wifi_nvs_save(false, NULL, NULL);

                if (s_wifi_inited && s_wifi_started) {
                    (void)esp_wifi_disconnect();
                    (void)esp_wifi_stop();
                    s_wifi_started = false;
                }
            }
        } else if (cmd.type == WCMD_CONNECT) {
            net_lock();
            snprintf(s_saved_ssid, sizeof(s_saved_ssid), "%s", cmd.ssid);
            snprintf(s_saved_pass, sizeof(s_saved_pass), "%s", cmd.pass);
            snprintf(s_state.wifi_ssid, sizeof(s_state.wifi_ssid), "%s", cmd.ssid);
            s_state.wifi_enabled = true;
            s_state.wifi_connecting = true;
            s_wifi_user_stop = false;
            s_wifi_retries = 0;
            snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "Connecting to %.28s...", cmd.ssid);
            s_dirty = true;
            net_unlock();

            wifi_nvs_save(true, cmd.ssid, cmd.pass);

            esp_err_t ret = wifi_ensure_init();
            if (ret != ESP_OK) {
                net_lock();
                s_state.wifi_connecting = false;
                snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "C6 init failed");
                s_dirty = true;
                net_unlock();
                continue;
            }
            if (s_wifi_started) {
                (void)esp_wifi_disconnect();
            }
            wifi_apply_sta_creds(cmd.ssid, cmd.pass);
            if (!s_wifi_started) {
                (void)esp_wifi_start();
            } else {
                (void)esp_wifi_connect();
            }
        } else if (cmd.type == WCMD_SCAN) {
            if (!s_wifi_inited || !s_wifi_started) continue;
            net_lock();
            s_state.wifi_scanning = true;
            snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "Scanning...");
            s_dirty = true;
            net_unlock();

            wifi_scan_config_t sc;
            memset(&sc, 0, sizeof(sc));
            sc.show_hidden = false;
            if (esp_wifi_scan_start(&sc, false) != ESP_OK) {
                net_lock();
                s_state.wifi_scanning = false;
                snprintf(s_state.wifi_status, sizeof(s_state.wifi_status), "Scan busy");
                s_dirty = true;
                net_unlock();
            }
        }
    }
}

static void init_ethernet_nonfatal(void)
{
    esp_netif_inherent_config_t eth_base = ESP_NETIF_INHERENT_DEFAULT_ETH();
    eth_base.route_prio = 100; /* Preferred over Wi-Fi (prio 50) when RJ45 is plugged in */
    esp_netif_config_t eth_netif_cfg = {
        .base  = &eth_base,
        .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH,
    };
    s_eth_netif = esp_netif_new(&eth_netif_cfg);
    if (!s_eth_netif) {
        ESP_LOGW(TAG, "Failed to allocate Ethernet netif");
        return;
    }

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t emac_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac_cfg.interface                    = EMAC_DATA_INTERFACE_RMII;
    emac_cfg.smi_gpio.mdc_num             = P4_ETH_MDC_GPIO;
    emac_cfg.smi_gpio.mdio_num            = P4_ETH_MDIO_GPIO;
    emac_cfg.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;
    emac_cfg.clock_config.rmii.clock_gpio = P4_ETH_RMII_CLK_GPIO;
    emac_cfg.emac_dataif_gpio.rmii.tx_en_num  = P4_ETH_RMII_TX_EN_GPIO;
    emac_cfg.emac_dataif_gpio.rmii.txd0_num   = P4_ETH_RMII_TXD0_GPIO;
    emac_cfg.emac_dataif_gpio.rmii.txd1_num   = P4_ETH_RMII_TXD1_GPIO;
    emac_cfg.emac_dataif_gpio.rmii.crs_dv_num = P4_ETH_RMII_CRS_DV_GPIO;
    emac_cfg.emac_dataif_gpio.rmii.rxd0_num   = P4_ETH_RMII_RXD0_GPIO;
    emac_cfg.emac_dataif_gpio.rmii.rxd1_num   = P4_ETH_RMII_RXD1_GPIO;

    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac_cfg, &mac_cfg);
    if (!mac) {
        ESP_LOGW(TAG, "esp_eth_mac_new_esp32 failed");
        return;
    }

    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr       = P4_ETH_PHY_ADDR;
    phy_cfg.reset_gpio_num = P4_ETH_PHY_RST_GPIO;
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_cfg);
    if (!phy) {
        ESP_LOGW(TAG, "esp_eth_phy_new_ip101 failed");
        return;
    }

    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    esp_err_t ret = esp_eth_driver_install(&eth_cfg, &s_eth_hdl);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_eth_driver_install failed: %s", esp_err_to_name(ret));
        return;
    }

    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_attach(s_eth_netif, esp_eth_new_netif_glue(s_eth_hdl)));
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, &eth_event_handler, NULL));
    ret = esp_eth_start(s_eth_hdl);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_eth_start failed: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "IP101 RJ45 Ethernet started (PHY addr=%d, MDC=%d, MDIO=%d, RST=%d, CLK=%d)",
             P4_ETH_PHY_ADDR, P4_ETH_MDC_GPIO, P4_ETH_MDIO_GPIO,
             P4_ETH_PHY_RST_GPIO, P4_ETH_RMII_CLK_GPIO);
}

static void ui_cb_set_wifi_enabled(bool enable, void *ctx)
{
    (void)ctx;
    if (!s_cmd_q) return;
    wifi_cmd_t c;
    memset(&c, 0, sizeof(c));
    c.type   = WCMD_SET_ENABLE;
    c.enable = enable;
    (void)xQueueSend(s_cmd_q, &c, 0);
}

static void ui_cb_connect_wifi(const char *ssid, const char *pass, void *ctx)
{
    (void)ctx;
    if (!s_cmd_q || !ssid || !ssid[0]) return;
    wifi_cmd_t c;
    memset(&c, 0, sizeof(c));
    c.type = WCMD_CONNECT;
    snprintf(c.ssid, sizeof(c.ssid), "%s", ssid);
    snprintf(c.pass, sizeof(c.pass), "%s", pass ? pass : "");
    (void)xQueueSend(s_cmd_q, &c, 0);
}

static void ui_cb_start_scan(void *ctx)
{
    (void)ctx;
    if (!s_cmd_q) return;
    wifi_cmd_t c;
    memset(&c, 0, sizeof(c));
    c.type = WCMD_SCAN;
    (void)xQueueSend(s_cmd_q, &c, 0);
}

static int ui_cb_get_scan_results(ui_wifi_ap_t *out, int max_count, void *ctx)
{
    (void)ctx;
    if (!out || max_count <= 0) return 0;
    net_lock();
    int n = (s_scan_cnt < max_count) ? s_scan_cnt : max_count;
    if (n > 0) memcpy(out, s_scan_aps, (size_t)n * sizeof(out[0]));
    net_unlock();
    return n;
}

static void ui_cb_get_saved_creds(char *ssid_out, size_t ssid_sz, char *pass_out, size_t pass_sz, void *ctx)
{
    (void)ctx;
    net_lock();
    if (ssid_out && ssid_sz > 0) snprintf(ssid_out, ssid_sz, "%s", s_saved_ssid);
    if (pass_out && pass_sz > 0) snprintf(pass_out, pass_sz, "%s", s_saved_pass);
    net_unlock();
}

void p4_net_get_ui_ops(ui_net_ops_t *out_ops)
{
    if (!out_ops) return;
    memset(out_ops, 0, sizeof(*out_ops));
    out_ops->set_wifi_enabled = ui_cb_set_wifi_enabled;
    out_ops->connect_wifi     = ui_cb_connect_wifi;
    out_ops->start_scan       = ui_cb_start_scan;
    out_ops->get_scan_results = ui_cb_get_scan_results;
    out_ops->get_saved_creds  = ui_cb_get_saved_creds;
    out_ops->ctx              = NULL;
}

esp_err_t p4_net_init(void)
{
    memset(&s_state, 0, sizeof(s_state));
    s_lock  = xSemaphoreCreateMutexStatic(&s_lock_buf);
    s_cmd_q = xQueueCreate(8, sizeof(wifi_cmd_t));
    if (!s_lock || !s_cmd_q) {
        return ESP_ERR_NO_MEM;
    }

    wifi_nvs_load();

    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "esp_netif_init failed");
    esp_err_t ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }
    ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, &ip_event_handler, NULL),
                        TAG, "ip event reg failed");

    init_ethernet_nonfatal();

    if (xTaskCreate(wifi_worker_task, "p4_wifi_wk", 8192, NULL, 3, NULL) != pdPASS) {
        ESP_LOGW(TAG, "Failed to start Wi-Fi worker task");
    } else if (s_state.wifi_enabled) {
        ui_cb_set_wifi_enabled(true, NULL);
    }

    return ESP_OK;
}

bool p4_net_poll_state(ui_net_state_t *out_state, char *active_ip, size_t active_ip_sz)
{
    bool changed = false;
    net_lock();
    if (s_dirty) {
        s_dirty = false;
        changed = true;
        if (out_state) *out_state = s_state;
        if (active_ip && active_ip_sz > 0) {
            if (s_state.eth_has_ip && s_state.eth_ip[0]) {
                snprintf(active_ip, active_ip_sz, "%s", s_state.eth_ip);
            } else if (s_state.wifi_connected && s_state.wifi_ip[0]) {
                snprintf(active_ip, active_ip_sz, "%s", s_state.wifi_ip);
            } else {
                active_ip[0] = '\0';
            }
        }
    }
    net_unlock();
    return changed;
}
