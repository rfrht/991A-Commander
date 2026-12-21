#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_sntp.h"
#include "esp_spiffs.h"
#include "nvs_flash.h"

#include "amp_client.h"
#include "audio_bridge.h"
#include "btn_store.h"
#include "cat_engine.h"
#include "panel_json.h"
#include "p4_display.h"
#include "p4_net.h"
#include "remote_link.h"
#include "ui_panel.h"
#include "web_ui_html.h"

static const char *TAG = "ft991a_p4";

#define CAT_UART_PORT       UART_NUM_1
#define CAT_UART_TX_GPIO    20
#define CAT_UART_RX_GPIO    47
#define CAT_UART_BAUD       38400
#define CAT_UART_BUF_SZ     512
#define CFG_JSON_PATH       "/spiffs/buttons.json"
#define HTTP_MAX_POST_SZ    262144U /* 256 KB for multi-bank decks */
#define HTTP_RECV_MAX_TMO   5
#define CFG_APPLY_TMO_MS    3000U
#define HTTP_SERVER_PORT    8080U

static httpd_handle_t s_httpd = NULL;
static bool           s_net_has_ip = false;
static char           s_active_ip[24] = "";
static bool           s_quiesced = false;
static bool           s_quiesce_req_pending = false;
static bool           s_quiesce_req_val = false;

/* Deferred UI dirty state (produced under s_state_lock, flushed under p4_display_lock) */
static bool            s_ui_rig_dirty = false;
static uint16_t        s_ui_rig_dsp_mask = 0;
static uint8_t         s_ui_rig_meter_mask = 0;
static bool            s_ui_amp_dirty = false;
static bool            s_ui_rem_dirty = false;
static remote_status_t s_ui_rem_snap;
static bool            s_ui_net_dirty = false;
static ui_net_state_t  s_ui_net_snap;

/* Synchronizes btn_store/cat_engine access between httpd task and app_main */
static SemaphoreHandle_t s_state_lock = NULL;
static SemaphoreHandle_t s_cfg_req_lock = NULL;
static SemaphoreHandle_t s_cfg_done_sem = NULL;
static const char       *s_pending_cfg_json = NULL;
static bool              s_pending_cfg_done = false;
static bool              s_pending_cfg_ok = false;

static void on_esp_standby(bool sleeping)
{
    ft991a_set_backlight(!sleeping);
}

static void on_esp_state_lock(void)
{
    if (s_state_lock) {
        xSemaphoreTakeRecursive(s_state_lock, portMAX_DELAY);
    }
}

static void on_esp_state_unlock(void)
{
    if (s_state_lock) {
        xSemaphoreGiveRecursive(s_state_lock);
    }
}

static void on_esp_quiesce(bool quiesce)
{
    if (quiesce) {
        /* Immediate visual cue at the 400 ms long-press threshold */
        ft991a_set_backlight(false);
    }
    on_esp_state_lock();
    s_quiesce_req_val     = quiesce;
    s_quiesce_req_pending = true;
    on_esp_state_unlock();
}

static void on_esp_backlight_changed(uint8_t pct, bool commit)
{
    ft991a_set_backlight_pct(pct);
    if (commit) {
        if (s_state_lock) {
            xSemaphoreTakeRecursive(s_state_lock, portMAX_DELAY);
        }
        panel_json_save_file(CFG_JSON_PATH);
        if (s_state_lock) {
            xSemaphoreGiveRecursive(s_state_lock);
        }
    }
}

static void init_nvs(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
}

static void init_spiffs_storage(void)
{
    esp_vfs_spiffs_conf_t conf = {
        .base_path = "/spiffs",
        .partition_label = "storage",
        .max_files = 4,
        .format_if_mount_failed = true,
    };
    esp_err_t ret = esp_vfs_spiffs_register(&conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPIFFS mount failed: %s", esp_err_to_name(ret));
        return;
    }
    if (!panel_json_load_file(CFG_JSON_PATH)) {
        panel_json_save_file(CFG_JSON_PATH);
        ESP_LOGI(TAG, "Created default %s", CFG_JSON_PATH);
    } else {
        ESP_LOGI(TAG, "Loaded config from %s", CFG_JSON_PATH);
    }
}

static void init_cat_uart(void)
{
    const uart_config_t uart_cfg = {
        .baud_rate  = CAT_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(CAT_UART_PORT, CAT_UART_BUF_SZ, CAT_UART_BUF_SZ, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(CAT_UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(CAT_UART_PORT, CAT_UART_TX_GPIO, CAT_UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

void ft991a_init_sntp(void)
{
    if (esp_sntp_enabled()) return;
    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org");
    esp_sntp_setservername(1, "time.google.com");
    esp_sntp_init();
    ESP_LOGI(TAG, "SNTP client started (pool.ntp.org)");
}

void ft991a_stop_sntp(void)
{
    if (!esp_sntp_enabled()) return;
    esp_sntp_stop();
    ESP_LOGI(TAG, "SNTP client stopped");
}

static esp_err_t http_root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, k_web_ui_html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t http_cfg_get_handler(httpd_req_t *req)
{
    if (s_state_lock &&
        xSemaphoreTakeRecursive(s_state_lock, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return httpd_resp_send_500(req);
    }
    char *json = panel_json_serialize_state(true);
    if (s_state_lock) {
        xSemaphoreGiveRecursive(s_state_lock);
    }
    if (!json) {
        return httpd_resp_send_500(req);
    }
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    return err;
}

static esp_err_t http_cfg_post_handler(httpd_req_t *req)
{
    if (req->content_len == 0 || req->content_len > HTTP_MAX_POST_SZ) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid size");
    }
    if (!s_cfg_req_lock || !s_state_lock || !s_cfg_done_sem) {
        return httpd_resp_send_500(req);
    }

    char *buf = (char *)malloc(req->content_len + 1);
    if (!buf) {
        return httpd_resp_send_500(req);
    }

    size_t off = 0;
    int timeouts = 0;
    while (off < req->content_len) {
        int r = httpd_req_recv(req, buf + off, req->content_len - off);
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts <= HTTP_RECV_MAX_TMO) {
                continue;
            }
            free(buf);
            return httpd_resp_send_500(req);
        }
        off += (size_t)r;
    }
    buf[off] = '\0';

    if (xSemaphoreTake(s_cfg_req_lock, pdMS_TO_TICKS(CFG_APPLY_TMO_MS)) != pdTRUE) {
        free(buf);
        return httpd_resp_send_500(req);
    }

    /* Drain any stale completion token before handing payload to app_main */
    (void)xSemaphoreTake(s_cfg_done_sem, 0);

    xSemaphoreTakeRecursive(s_state_lock, portMAX_DELAY);
    if (s_quiesced) {
        xSemaphoreGiveRecursive(s_state_lock);
        xSemaphoreGive(s_cfg_req_lock);
        free(buf);
        return httpd_resp_send_500(req);
    }
    s_pending_cfg_json = buf;
    s_pending_cfg_done = false;
    s_pending_cfg_ok   = false;
    xSemaphoreGiveRecursive(s_state_lock);

    (void)xSemaphoreTake(s_cfg_done_sem, pdMS_TO_TICKS(CFG_APPLY_TMO_MS));

    bool ok = false;
    bool timed_out = false;
    xSemaphoreTakeRecursive(s_state_lock, portMAX_DELAY);
    if (s_pending_cfg_done) {
        ok = s_pending_cfg_ok;
    } else {
        /* Retract pointer under lock before freeing so app_main cannot dereference it */
        s_pending_cfg_json = NULL;
        timed_out = true;
    }
    xSemaphoreGiveRecursive(s_state_lock);

    xSemaphoreGive(s_cfg_req_lock);
    free(buf);

    if (timed_out) {
        return httpd_resp_send_500(req);
    }
    if (!ok) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON");
    }

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

void ft991a_start_http_server(void)
{
    if (s_httpd != NULL) return;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = HTTP_SERVER_PORT;
    if (httpd_start(&s_httpd, &config) == ESP_OK) {
        const httpd_uri_t u_root = { .uri = "/",           .method = HTTP_GET,  .handler = http_root_get_handler };
        const httpd_uri_t u_get  = { .uri = "/api/config", .method = HTTP_GET,  .handler = http_cfg_get_handler };
        const httpd_uri_t u_post = { .uri = "/api/config", .method = HTTP_POST, .handler = http_cfg_post_handler };
        httpd_register_uri_handler(s_httpd, &u_root);
        httpd_register_uri_handler(s_httpd, &u_get);
        httpd_register_uri_handler(s_httpd, &u_post);
        ESP_LOGI(TAG, "HTTP Web Configurator started on port %u", (unsigned)config.server_port);
    }
}

void ft991a_stop_http_server(void)
{
    if (s_httpd != NULL) {
        httpd_stop(s_httpd);
        s_httpd = NULL;
        ESP_LOGI(TAG, "HTTP Web Configurator stopped");
    }
}

static void on_esp_http_toggle(bool enable)
{
    if (enable) {
        if (s_net_has_ip && !s_quiesced) {
            ft991a_start_http_server();
        }
    } else {
        ft991a_stop_http_server();
    }
    if (s_state_lock) {
        xSemaphoreTakeRecursive(s_state_lock, portMAX_DELAY);
    }
    panel_json_save_file(CFG_JSON_PATH);
    if (s_state_lock) {
        xSemaphoreGiveRecursive(s_state_lock);
    }
}

static int esp_cat_transport_tx(const char *data, size_t len, void *user_ctx)
{
    (void)user_ctx;
    int written = uart_write_bytes(CAT_UART_PORT, data, len);
    return (written == (int)len) ? 0 : -1;
}

static void on_esp_ui_cat_tx(const char *cat_cmd)
{
    if (!cat_cmd || !cat_cmd[0]) return;
    if (s_state_lock) {
        xSemaphoreTakeRecursive(s_state_lock, portMAX_DELAY);
    }
    if (btn_store_get_cfg()->remote.role == REMOTE_ROLE_CLIENT) {
        (void)remote_link_send_cat(cat_cmd, strlen(cat_cmd));
    } else {
        (void)cat_engine_send_cmd(cat_cmd);
    }
    if (s_state_lock) {
        xSemaphoreGiveRecursive(s_state_lock);
    }
}

static void on_esp_remote_cat_rx(const char *cat_cmd, void *user_ctx)
{
    (void)user_ctx;
    cat_engine_send_cmd(cat_cmd);
}

static void on_esp_remote_status(const remote_status_t *st, void *user_ctx)
{
    (void)user_ctx;
    if (!st) return;
    s_ui_rem_snap  = *st;
    s_ui_rem_dirty = true;
}

static void on_esp_cat_remote_ctrl(uint8_t ctrl_type, uint32_t arg0, uint32_t arg1, void *user_ctx)
{
    (void)user_ctx;
    on_esp_state_lock();
    (void)remote_link_send_ctrl(ctrl_type, arg0, arg1);
    on_esp_state_unlock();
}

static int on_esp_cat_remote_tx(const char *data, size_t len, void *user_ctx)
{
    (void)user_ctx;
    on_esp_state_lock();
    int rc = remote_link_send_cat(data, len);
    on_esp_state_unlock();
    return rc;
}

static void on_esp_cat_rx_frame(const char *frame, size_t len, void *user_ctx)
{
    (void)user_ctx;
    remote_link_on_local_cat_frame(frame, len);
}

static void update_dvs_rx_mute(const cat_rig_state_t *st)
{
    const panel_cfg_t *cfg = btn_store_get_cfg();
    bool mute = (cfg->remote.role != REMOTE_ROLE_CLIENT) &&
                st && st->online && st->dvs_in_tx && st->dvs_mute_tx;
    audio_bridge_set_rx_mute(mute);
}

static void apply_esp_remote_config(uint32_t now_ms)
{
    const panel_remote_cfg_t *rcfg = &btn_store_get_cfg()->remote;
    if (!s_quiesced && (rcfg->role == REMOTE_ROLE_LOCAL || s_net_has_ip)) {
        remote_link_apply_config(rcfg, now_ms);
    } else {
        panel_remote_cfg_t idle_cfg = *rcfg;
        idle_cfg.role = REMOTE_ROLE_LOCAL;
        remote_link_apply_config(&idle_cfg, now_ms);
    }
}

static void on_esp_remote_cfg_changed(void)
{
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    if (s_state_lock) {
        xSemaphoreTakeRecursive(s_state_lock, portMAX_DELAY);
    }
    apply_esp_remote_config(now_ms);
    update_dvs_rx_mute(cat_engine_get_state());
    panel_json_save_file(CFG_JSON_PATH);
    if (s_state_lock) {
        xSemaphoreGiveRecursive(s_state_lock);
    }
}

static void on_rig_state_changed(const cat_rig_state_t *st, void *user_ctx)
{
    (void)user_ctx;
    if (!st) return;
    update_dvs_rx_mute(st);
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    remote_link_on_local_rig_state(st, now_ms);
    s_ui_rig_dsp_mask   |= st->dsp_rx_mask;
    s_ui_rig_meter_mask |= st->meter_rx_mask;
    s_ui_rig_dirty       = true;
}

static void on_esp_amp_cat_tx(const char *cat_cmd, void *user_ctx)
{
    (void)user_ctx;
    cat_engine_send_cmd(cat_cmd);
}

static void on_esp_amp_remote_ctrl(uint8_t ctrl_type, void *user_ctx)
{
    (void)user_ctx;
    on_esp_state_lock();
    (void)remote_link_send_ctrl(ctrl_type, 0, 0);
    on_esp_state_unlock();
}

static void on_esp_amp_state_changed(const amp_status_t *st, void *user_ctx)
{
    (void)user_ctx;
    if (!st) return;
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    remote_link_on_local_amp_state(st, now_ms);
    s_ui_amp_dirty = true;
}

/* Flush deferred UI updates (caller must hold p4_display_lock OUTER and s_state_lock INNER) */
static void flush_deferred_ui_locked(void)
{
    if (s_ui_net_dirty) {
        s_ui_net_dirty = false;
        ui_panel_update_net_state(&s_ui_net_snap);
        if (s_net_has_ip && s_active_ip[0] != '\0') {
            char url[40];
            snprintf(url, sizeof(url), "%s:%u", s_active_ip, (unsigned)HTTP_SERVER_PORT);
            ui_panel_set_net_status(url);
        } else {
            ui_panel_set_net_status("NO LINK");
        }
    }
    if (s_ui_rem_dirty) {
        s_ui_rem_dirty = false;
        ui_panel_update_remote_state(&s_ui_rem_snap);
    }
    if (s_ui_rig_dirty) {
        cat_rig_state_t rig_copy = *cat_engine_get_state();
        rig_copy.dsp_rx_mask     = s_ui_rig_dsp_mask;
        rig_copy.meter_rx_mask   = s_ui_rig_meter_mask;
        s_ui_rig_dirty           = false;
        s_ui_rig_dsp_mask        = 0;
        s_ui_rig_meter_mask      = 0;
        ui_panel_update_rig_state(&rig_copy);
    }
    if (s_ui_amp_dirty) {
        s_ui_amp_dirty = false;
        ui_panel_update_amp_state(amp_client_get_status());
    }
}

void app_main(void)
{
    s_state_lock   = xSemaphoreCreateRecursiveMutex();
    s_cfg_req_lock = xSemaphoreCreateMutex();
    s_cfg_done_sem = xSemaphoreCreateBinary();
    if (!s_state_lock || !s_cfg_req_lock || !s_cfg_done_sem) {
        ESP_LOGE(TAG, "Failed to allocate FreeRTOS sync primitives");
    }

    init_nvs();
    init_cat_uart();

    btn_store_init_defaults();
    init_spiffs_storage();
    ESP_ERROR_CHECK(p4_display_init());
    ESP_ERROR_CHECK_WITHOUT_ABORT(p4_net_init());

    ui_net_ops_t net_ops;
    p4_net_get_ui_ops(&net_ops);

    /* Lock order invariant: p4_display_lock() is always OUTER, s_state_lock INNER. */
    p4_display_lock(0);
    if (s_state_lock) {
        xSemaphoreTakeRecursive(s_state_lock, portMAX_DELAY);
    }
    ui_panel_init(on_esp_ui_cat_tx);
    ui_panel_set_net_ops(&net_ops);
    ui_panel_set_net_status("NO LINK");
    ui_panel_set_http_toggle_cb(on_esp_http_toggle);
    ui_panel_set_standby_cb(on_esp_standby);
    ui_panel_set_quiesce_cb(on_esp_quiesce);
    ui_panel_set_backlight_cb(on_esp_backlight_changed);
    ui_panel_set_remote_cfg_cb(on_esp_remote_cfg_changed);
    ui_panel_set_state_lock_cb(on_esp_state_lock, on_esp_state_unlock);
    ui_panel_set_scope_available(false);

    cat_engine_init(esp_cat_transport_tx, NULL);
    cat_engine_set_state_cb(on_rig_state_changed, NULL);
    cat_engine_set_remote_ctrl_cb(on_esp_cat_remote_ctrl, NULL);
    cat_engine_set_remote_cat_tx_cb(on_esp_cat_remote_tx, NULL);
    cat_engine_set_rx_frame_cb(on_esp_cat_rx_frame, NULL);
    cat_engine_set_polling(true, 125);
    amp_client_init(NULL, NULL, on_esp_amp_cat_tx, NULL);
    amp_client_set_remote_ctrl_cb(on_esp_amp_remote_ctrl, NULL);
    amp_client_set_state_cb(on_esp_amp_state_changed, NULL);

    remote_link_init(on_esp_remote_cat_rx, NULL);
    remote_link_set_status_cb(on_esp_remote_status, NULL);
    apply_esp_remote_config((uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));
    flush_deferred_ui_locked();
    bool is_client = (btn_store_get_cfg()->remote.role == REMOTE_ROLE_CLIENT);
    if (s_state_lock) {
        xSemaphoreGiveRecursive(s_state_lock);
    }
    p4_display_unlock();

    ESP_LOGI(TAG, "Heap after UI init: internal=%u KB (largest=%u KB), psram=%u KB",
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024U),
             (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024U),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024U));

    ft991a_set_backlight_pct(btn_store_get_cfg()->backlight_pct);
    ft991a_set_backlight(true);

    uint8_t rx_buf[128];
    while (1) {
        int n = 0;
        if (s_quiesced) {
            vTaskDelay(pdMS_TO_TICKS(50));
        } else if (is_client) {
            vTaskDelay(pdMS_TO_TICKS(4));
        } else {
            n = uart_read_bytes(CAT_UART_PORT, rx_buf, sizeof(rx_buf), pdMS_TO_TICKS(5));
        }
        uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        /* --- Phase A: Network / CAT / Amp poll under s_state_lock ONLY (never stalled by LVGL) --- */
        bool do_quiesce     = false;
        bool do_wake        = false;
        bool net_start_sntp = false;
        bool net_start_http = false;
        bool net_stop_http  = false;
        bool has_cfg_req    = false;
        bool need_ui_flush  = false;

        on_esp_state_lock();

        if (s_quiesce_req_pending) {
            s_quiesce_req_pending = false;
            if (s_quiesce_req_val && !s_quiesced) {
                s_quiesced = true;
                remote_link_shutdown();
                cat_engine_set_polling(false, 125);
                do_quiesce = true;
            } else if (!s_quiesce_req_val && s_quiesced) {
                do_wake = true;
            }
        }

        if (!do_quiesce && !do_wake) {
            ui_net_state_t nst;
            char active_ip[24];
            if (p4_net_poll_state(&nst, active_ip, sizeof(active_ip))) {
                s_ui_net_snap  = nst;
                s_ui_net_dirty = true;
                bool prev_has_ip = s_net_has_ip;
                bool has_ip = (active_ip[0] != '\0');
                bool ip_changed = (strcmp(active_ip, s_active_ip) != 0);
                s_net_has_ip = has_ip;
                snprintf(s_active_ip, sizeof(s_active_ip), "%s", active_ip);
                if (has_ip) {
                    if (!s_quiesced) {
                        net_start_sntp = true;
                        if (btn_store_get_cfg()->http_enabled) {
                            net_start_http = true;
                        }
                    }
                } else if (!s_quiesced) {
                    net_stop_http = true;
                }
                if (!s_quiesced) {
                    if (has_ip != prev_has_ip) {
                        apply_esp_remote_config(now_ms);
                    } else if (has_ip && ip_changed) {
                        remote_link_force_reconnect(now_ms);
                    }
                }
            }

            if (!s_quiesced) {
                if (n > 0) {
                    cat_engine_rx_bytes(rx_buf, (size_t)n, now_ms);
                }
                remote_link_tick(now_ms);
                amp_client_tick(now_ms);
                cat_engine_tick(now_ms);
            }

            is_client     = (btn_store_get_cfg()->remote.role == REMOTE_ROLE_CLIENT);
            has_cfg_req   = (s_pending_cfg_json != NULL);
            need_ui_flush = (!s_quiesced) || s_ui_net_dirty || has_cfg_req;
        }

        on_esp_state_unlock();

        if (do_quiesce) {
            /* Stop HTTP/SNTP and sleep JD9165 outside display/state locks to prevent deadlocks */
            ft991a_stop_http_server();
            ft991a_stop_sntp();
            p4_display_set_sleep(true);
            ESP_LOGI(TAG, "Unit quiesced (panel sleep, :9911 closed, HTTP/SNTP stopped)");
            continue;
        }

        if (do_wake) {
            /* Wake JD9165 glass before restoring network services and backlight */
            p4_display_set_sleep(false);

            uint32_t wake_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
            p4_display_lock(0);
            on_esp_state_lock();
            s_quiesced = false;
            is_client = (btn_store_get_cfg()->remote.role == REMOTE_ROLE_CLIENT);
            if (!is_client) {
                (void)uart_flush_input(CAT_UART_PORT);
            }
            cat_engine_set_polling(true, 125);
            apply_esp_remote_config(wake_ms);
            flush_deferred_ui_locked();
            lv_display_t *disp = p4_display_get_disp();
            if (disp) {
                lv_refr_now(disp);
            }
            bool want_sntp = s_net_has_ip;
            bool want_http = s_net_has_ip && btn_store_get_cfg()->http_enabled;
            on_esp_state_unlock();
            p4_display_unlock();

            ft991a_set_backlight(true);
            if (want_sntp) {
                ft991a_init_sntp();
            }
            if (want_http) {
                ft991a_start_http_server();
            }
            ESP_LOGI(TAG, "Unit resumed from quiesce");
            continue;
        }

        /* Start/stop HTTP & SNTP strictly outside both locks */
        if (net_start_sntp) ft991a_init_sntp();
        if (net_start_http) ft991a_start_http_server();
        if (net_stop_http)  ft991a_stop_http_server();

        /* --- Phase B: Non-blocking UI flush (2 ms try-lock; 50 ms for HTTP POST config) --- */
        if (need_ui_flush && p4_display_lock(has_cfg_req ? 50U : 2U)) {
            on_esp_state_lock();

            flush_deferred_ui_locked();
            if (!s_quiesced) {
                ui_panel_tick();
            }

            if (s_pending_cfg_json != NULL) {
                bool ok = panel_json_apply_config(s_pending_cfg_json);
                if (ok) {
                    panel_json_save_file(CFG_JSON_PATH);
                    ft991a_set_backlight_pct(btn_store_get_cfg()->backlight_pct);
                    apply_esp_remote_config(now_ms);
                    update_dvs_rx_mute(cat_engine_get_state());
                    ui_panel_reload_all();
                    flush_deferred_ui_locked();
                }
                s_pending_cfg_ok   = ok;
                s_pending_cfg_done = true;
                s_pending_cfg_json = NULL;
                if (s_cfg_done_sem) {
                    xSemaphoreGive(s_cfg_done_sem);
                }
            }

            is_client = (btn_store_get_cfg()->remote.role == REMOTE_ROLE_CLIENT);

            on_esp_state_unlock();
            p4_display_unlock();
        }
    }
}

