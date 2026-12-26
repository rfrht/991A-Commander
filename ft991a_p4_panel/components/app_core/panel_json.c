#include "panel_json.h"
#include "btn_store.h"
#include "cat_engine.h"
#include "remote_link.h"
#include "cJSON.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PANEL_JSON_MAX_FILE_SZ 262144L /* 256 KB for large multi-bank decks */

static void safe_copy_str(char *dst, size_t dst_sz, const cJSON *item)
{
    if (cJSON_IsString(item) && item->valuestring) {
        snprintf(dst, dst_sz, "%.*s", (int)(dst_sz - 1), item->valuestring);
    }
}

static void json_read_str(const cJSON *obj, const char *key, char *dst, size_t dst_sz)
{
    safe_copy_str(dst, dst_sz, cJSON_GetObjectItemCaseSensitive(obj, key));
}

static void json_read_bool(const cJSON *obj, const char *key, bool *dst)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (cJSON_IsBool(it)) *dst = cJSON_IsTrue(it);
}

static bool json_read_int_clamp(const cJSON *obj, const char *key, int min_v, int max_v, int *out)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (!cJSON_IsNumber(it)) return false;
    int v = it->valueint;
    if (v < min_v) v = min_v;
    if (v > max_v) v = max_v;
    *out = v;
    return true;
}

static bool json_read_int_range(const cJSON *obj, const char *key, int min_v, int max_v, int *out)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (!cJSON_IsNumber(it) || it->valueint < min_v || it->valueint > max_v) return false;
    *out = it->valueint;
    return true;
}

static bool json_read_scaled_clamp(const cJSON *obj, const char *key, double scale,
                                   int min_v, int max_v, int *out)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (!cJSON_IsNumber(it)) return false;
    int v = (int)llround(it->valuedouble * scale);
    if (v < min_v) v = min_v;
    if (v > max_v) v = max_v;
    *out = v;
    return true;
}

static const char *btn_type_to_str(cat_btn_type_t t, bool is_tx)
{
    if (!is_tx && t == BTN_TYPE_DVS) return "dvs";
    if (t == BTN_TYPE_MULTISTATE) return "multistate";
    return "momentary";
}

static cJSON *serialize_btn_json(const cat_btn_t *btn, bool is_tx)
{
    cJSON *obj = cJSON_CreateObject();
    if (!obj) return NULL;

    cJSON_AddStringToObject(obj, "label", btn->label);
    cJSON_AddStringToObject(obj, "type", btn_type_to_str(btn->type, is_tx));

    char hex_str[10];
    snprintf(hex_str, sizeof(hex_str), "#%06X", (unsigned)(btn->color_hex & 0xFFFFFFU));
    cJSON_AddStringToObject(obj, "color", hex_str);
    cJSON_AddBoolToObject(obj, "enabled", btn->enabled);
    cJSON_AddBoolToObject(obj, "amp_stby_only", btn->amp_stby_only);
    cJSON_AddStringToObject(obj, "poll_cmd", btn->poll_cmd);
    cJSON_AddNumberToObject(obj, "poll_sec", (double)btn->poll_sec);
    if (!is_tx) {
        cJSON_AddNumberToObject(obj, "dvs_ch", (double)(btn->dvs_channel ? btn->dvs_channel : 1));
        cJSON_AddNumberToObject(obj, "dvs_sec", (double)btn->dvs_pause_sec);
        cJSON_AddBoolToObject(obj, "dvs_mute", btn->dvs_mute_tx);
    }

    cJSON *st_arr = cJSON_AddArrayToObject(obj, "states");
    uint8_t sc = (btn->state_count >= 1 && btn->state_count <= MAX_BTN_STATES)
                 ? btn->state_count : 1;
    for (uint8_t s = 0; s < sc; s++) {
        cJSON *so = cJSON_CreateObject();
        cJSON_AddStringToObject(so, "label", btn->states[s].label);
        cJSON_AddStringToObject(so, "cmd",   btn->states[s].cmd);
        if (btn->states[s].match[0] != '\0') {
            cJSON_AddStringToObject(so, "match", btn->states[s].match);
        }
        cJSON_AddItemToArray(st_arr, so);
    }
    return obj;
}

static void serialize_btn_deck(cJSON *parent, const char *key,
                               const cat_btn_t *btns, int count, bool is_tx)
{
    cJSON *arr = cJSON_AddArrayToObject(parent, key);
    for (int i = 0; i < count; i++) {
        cJSON_AddItemToArray(arr, serialize_btn_json(&btns[i], is_tx));
    }
}

static void parse_btn_json(cat_btn_t *btn, const cJSON *obj, bool is_tx)
{
    json_read_str(obj, "label", btn->label, sizeof(btn->label));

    const cJSON *j_col = cJSON_GetObjectItemCaseSensitive(obj, "color");
    if (cJSON_IsString(j_col) && j_col->valuestring) {
        const char *cs = j_col->valuestring;
        if (cs[0] == '#') cs++;
        btn->color_hex = (uint32_t)strtoul(cs, NULL, 16) & 0xFFFFFFU;
    } else if (cJSON_IsNumber(j_col)) {
        btn->color_hex = (uint32_t)j_col->valuedouble & 0xFFFFFFU;
    }

    json_read_bool(obj, "enabled", &btn->enabled);

    const cJSON *j_as = cJSON_GetObjectItemCaseSensitive(obj, "amp_stby_only");
    btn->amp_stby_only = cJSON_IsBool(j_as) ? cJSON_IsTrue(j_as) : false;

    const cJSON *j_pcmd = cJSON_GetObjectItemCaseSensitive(obj, "poll_cmd");
    if (cJSON_IsString(j_pcmd)) {
        safe_copy_str(btn->poll_cmd, sizeof(btn->poll_cmd), j_pcmd);
    } else if (is_tx) {
        btn->poll_cmd[0] = '\0';
    }

    const cJSON *j_psec = cJSON_GetObjectItemCaseSensitive(obj, "poll_sec");
    if (cJSON_IsNumber(j_psec) && j_psec->valuedouble >= 0) {
        btn->poll_sec = (uint16_t)j_psec->valuedouble;
    } else if (is_tx) {
        btn->poll_sec = 0;
    }

    if (!is_tx) {
        int dch = 0;
        if (json_read_int_range(obj, "dvs_ch", 1, 5, &dch)) {
            btn->dvs_channel = (uint8_t)dch;
        } else if (btn->dvs_channel < 1 || btn->dvs_channel > 5) {
            btn->dvs_channel = 1;
        }

        const cJSON *j_dsec = cJSON_GetObjectItemCaseSensitive(obj, "dvs_sec");
        if (cJSON_IsNumber(j_dsec) && j_dsec->valuedouble >= 0) {
            btn->dvs_pause_sec = (uint16_t)j_dsec->valuedouble;
        }

        const cJSON *j_dmute = cJSON_GetObjectItemCaseSensitive(obj, "dvs_mute");
        btn->dvs_mute_tx = cJSON_IsBool(j_dmute) ? cJSON_IsTrue(j_dmute) : false;
    }

    const cJSON *st_arr = cJSON_GetObjectItemCaseSensitive(obj, "states");
    if (cJSON_IsArray(st_arr)) {
        memset(btn->states, 0, sizeof(btn->states));
        uint8_t sc = 0;
        const cJSON *so = NULL;
        cJSON_ArrayForEach(so, st_arr) {
            if (sc >= MAX_BTN_STATES) break;
            json_read_str(so, "label", btn->states[sc].label, BTN_STATE_LBL_MAX);
            json_read_str(so, "cmd",   btn->states[sc].cmd,   BTN_CMD_MAX);
            json_read_str(so, "match", btn->states[sc].match, BTN_MATCH_MAX);
            sc++;
        }
        btn->state_count = (sc >= 1) ? sc : 1;
    } else if (is_tx) {
        memset(btn->states, 0, sizeof(btn->states));
        btn->state_count = 1;
        json_read_str(obj, "cmd", btn->states[0].cmd, BTN_CMD_MAX);
    }

    const cJSON *j_type = cJSON_GetObjectItemCaseSensitive(obj, "type");
    if (is_tx) {
        btn->type = (cJSON_IsString(j_type) && j_type->valuestring &&
                     strcmp(j_type->valuestring, "multistate") == 0 && btn->state_count >= 2)
                    ? BTN_TYPE_MULTISTATE : BTN_TYPE_MOMENTARY;
        btn->cur_state = (btn->type == BTN_TYPE_MULTISTATE && btn->state_count >= 2) ? -1 : 0;
    } else {
        if (cJSON_IsString(j_type) && j_type->valuestring) {
            if (strcmp(j_type->valuestring, "dvs") == 0) btn->type = BTN_TYPE_DVS;
            else if (strcmp(j_type->valuestring, "multistate") == 0) btn->type = BTN_TYPE_MULTISTATE;
            else btn->type = BTN_TYPE_MOMENTARY;
        } else {
            btn->type = (btn->state_count >= 2) ? BTN_TYPE_MULTISTATE : BTN_TYPE_MOMENTARY;
        }
        btn->cur_state = (btn->type == BTN_TYPE_MULTISTATE &&
                          btn->state_count >= 2 && btn->poll_sec > 0 && btn->poll_cmd[0])
                         ? -1 : 0;
    }
    btn->last_poll_ms = 0;
}

static void parse_btn_deck(const cJSON *parent, const char *key,
                           cat_btn_t *dst, int max_count, bool is_tx)
{
    const cJSON *arr = cJSON_GetObjectItemCaseSensitive(parent, key);
    if (!cJSON_IsArray(arr)) return;
    int i = 0;
    const cJSON *o = NULL;
    cJSON_ArrayForEach(o, arr) {
        if (i >= max_count) break;
        parse_btn_json(&dst[i++], o, is_tx);
    }
}

char *panel_json_serialize_state(bool include_rig_telemetry)
{
    const panel_cfg_t *cfg = btn_store_get_cfg();
    cJSON *root = cJSON_CreateObject();
    if (!root) return NULL;

    cJSON_AddNumberToObject(root, "tx_warn_sec", (double)cfg->tx_warn_sec);
    cJSON_AddNumberToObject(root, "active_bank", (double)cfg->active_bank);
    cJSON_AddBoolToObject(root, "http_enabled", cfg->http_enabled);
    cJSON_AddNumberToObject(root, "gmt_offset_min", (double)cfg->gmt_offset_min);
    cJSON_AddNumberToObject(root, "sleep_hours", (double)cfg->sleep_timeout_min / 60.0);
    uint8_t bl = cfg->backlight_pct;
    if (bl < BACKLIGHT_MIN_PCT) bl = BACKLIGHT_MIN_PCT;
    if (bl > BACKLIGHT_MAX_PCT) bl = BACKLIGHT_MAX_PCT;
    cJSON_AddNumberToObject(root, "backlight_pct", (double)bl);

    cJSON *swr_prot = cJSON_AddObjectToObject(root, "swr_prot");
    cJSON_AddBoolToObject(swr_prot, "enabled", cfg->swr_prot_enabled);
    cJSON_AddNumberToObject(swr_prot, "threshold", (double)cfg->swr_prot_x10 / 10.0);

    cJSON *pwr = cJSON_AddObjectToObject(root, "power");
    cJSON_AddBoolToObject(pwr, "enabled", cfg->pwr.enabled);
    cJSON_AddStringToObject(pwr, "cmd_on", cfg->pwr.cmd_on);
    cJSON_AddStringToObject(pwr, "cmd_off", cfg->pwr.cmd_off);

    cJSON *amp = cJSON_AddObjectToObject(root, "amp");
    cJSON_AddBoolToObject(amp, "enabled", cfg->amp.enabled);
    cJSON_AddStringToObject(amp, "transport",
                            (cfg->amp.transport == AMP_TRANSPORT_SERIAL) ? "serial" : "ws");
    cJSON_AddStringToObject(amp, "ip", cfg->amp.ip);
    cJSON_AddStringToObject(amp, "serial_dev", cfg->amp.serial_dev);
    cJSON_AddStringToObject(amp, "cmd_on_operate", cfg->amp.cmd_on_operate);
    cJSON_AddStringToObject(amp, "cmd_on_standby", cfg->amp.cmd_on_standby);

    cJSON *hs = cJSON_AddObjectToObject(root, "headset");
    cJSON_AddBoolToObject(hs, "enabled", cfg->headset.enabled);
    cJSON_AddStringToObject(hs, "cmd_mox_on", cfg->headset.cmd_mox_on);
    cJSON_AddStringToObject(hs, "cmd_mox_off", cfg->headset.cmd_mox_off);

    cJSON *qrm_arr = cJSON_AddArrayToObject(root, "qrm_presets");
    for (int i = 0; i < MAX_QRM_PRESETS; i++) {
        cJSON *po = cJSON_CreateObject();
        cJSON_AddStringToObject(po, "label", cfg->qrm_presets[i].label);
        cJSON_AddStringToObject(po, "cmd",   cfg->qrm_presets[i].cmd);
        cJSON_AddItemToArray(qrm_arr, po);
    }

    cJSON *rem = cJSON_AddObjectToObject(root, "remote");
    cJSON_AddStringToObject(rem, "role", remote_link_role_str(cfg->remote.role));
    cJSON_AddStringToObject(rem, "profile", remote_link_profile_str(cfg->remote.profile));
    cJSON_AddBoolToObject(rem, "no_audio", cfg->remote.no_audio);
    cJSON_AddStringToObject(rem, "server_ip", cfg->remote.server_ip);
    cJSON_AddNumberToObject(rem, "port", (double)(cfg->remote.port ? cfg->remote.port : REMOTE_DEFAULT_PORT));
    cJSON_AddNumberToObject(rem, "lan_timeout_sec", (double)(cfg->remote.lan_timeout_sec ? cfg->remote.lan_timeout_sec : REMOTE_DEFAULT_LAN_TMO_SEC));
    cJSON_AddNumberToObject(rem, "wan_timeout_sec", (double)(cfg->remote.wan_timeout_sec ? cfg->remote.wan_timeout_sec : REMOTE_DEFAULT_WAN_TMO_SEC));

    cJSON *sc = cJSON_AddObjectToObject(root, "scope");
    cJSON_AddNumberToObject(sc, "if_hz", (double)cfg->scope.if_hz);
    cJSON_AddBoolToObject(sc, "invert", cfg->scope.invert_spectrum);
    cJSON_AddNumberToObject(sc, "ppm", (double)cfg->scope.ppm);
    cJSON_AddNumberToObject(sc, "gain_db", (double)cfg->scope.gain_db10 / 10.0);
    cJSON_AddNumberToObject(sc, "floor_db", (double)cfg->scope.floor_db);
    cJSON_AddNumberToObject(sc, "span_db", (double)cfg->scope.span_db);
    cJSON_AddNumberToObject(sc, "lsb_off_hz", (double)cfg->scope.lsb_off_hz);
    cJSON_AddNumberToObject(sc, "usb_off_hz", (double)cfg->scope.usb_off_hz);
    cJSON_AddNumberToObject(sc, "wf_speed", (double)cfg->scope.wf_speed);
    cJSON *sb_arr = cJSON_AddArrayToObject(sc, "bands");
    for (int i = 0; i < MAX_SCOPE_BANDS; i++) {
        cJSON *bo = cJSON_CreateObject();
        cJSON_AddStringToObject(bo, "name", cfg->scope.bands[i].name);
        cJSON_AddNumberToObject(bo, "min_khz", (double)cfg->scope.bands[i].min_khz);
        cJSON_AddNumberToObject(bo, "max_khz", (double)cfg->scope.bands[i].max_khz);
        cJSON_AddItemToArray(sb_arr, bo);
    }

    cJSON *banks_arr = cJSON_AddArrayToObject(root, "banks");
    int bank_count = btn_store_get_bank_count();
    for (int b = 0; b < bank_count; b++) {
        const cat_bank_t *bk = btn_store_get_bank(b);
        if (!bk) continue;

        cJSON *bk_obj = cJSON_CreateObject();
        cJSON_AddStringToObject(bk_obj, "name", bk->name);
        cJSON_AddBoolToObject(bk_obj, "enabled", bk->enabled);
        serialize_btn_deck(bk_obj, "buttons", bk->buttons, MAX_PANEL_BUTTONS, false);
        cJSON_AddItemToArray(banks_arr, bk_obj);
    }

    serialize_btn_deck(root, "tx_buttons", cfg->tx_buttons, MAX_TX_BUTTONS, true);
    serialize_btn_deck(root, "scope_buttons", cfg->scope_buttons, MAX_SCOPE_BUTTONS, true);

    if (include_rig_telemetry) {
        const cat_rig_state_t *st = cat_engine_get_state();
        cJSON *rig = cJSON_AddObjectToObject(root, "rig");
        char freq_txt[32], tmr_txt[24];
        cat_format_freq_mhz(st->vfo_a_hz, freq_txt, sizeof(freq_txt));
        cat_format_state_timer(st->state_elapsed_sec, tmr_txt, sizeof(tmr_txt));

        const char *sname = "OFFLINE";
        if (st->trx_state == CAT_TRX_TX) sname = "TX";
        else if (st->trx_state == CAT_TRX_RX) sname = "RX";
        else if (st->trx_state == CAT_TRX_SQ) sname = "SQ";

        cJSON_AddBoolToObject(rig, "online", st->online);
        cJSON_AddStringToObject(rig, "freq", freq_txt);
        cJSON_AddStringToObject(rig, "mode", st->mode_str);
        cJSON_AddStringToObject(rig, "trx_state", sname);
        cJSON_AddStringToObject(rig, "timer", tmr_txt);
        cJSON_AddBoolToObject(rig, "swr_tripped", st->swr_tripped);

        const remote_status_t *rs = remote_link_get_status();
        if (rs) {
            cJSON *rlink = cJSON_AddObjectToObject(root, "remote_status");
            cJSON_AddStringToObject(rlink, "role", remote_link_role_str(rs->role));
            cJSON_AddStringToObject(rlink, "profile", remote_link_profile_str(rs->profile));
            cJSON_AddStringToObject(rlink, "codec", remote_link_codec_str(rs->codec));
            cJSON_AddBoolToObject(rlink, "connected", rs->connected);
            cJSON_AddNumberToObject(rlink, "quality", (double)rs->quality);
            cJSON_AddNumberToObject(rlink, "rtt_ms", (double)rs->rtt_ms);
            cJSON_AddNumberToObject(rlink, "jitter_ms", (double)rs->jitter_ms);
            cJSON_AddNumberToObject(rlink, "loss_pct", (double)rs->loss_pct_x10 / 10.0);
            cJSON_AddNumberToObject(rlink, "rx_kbps", (double)rs->rx_kbps);
            cJSON_AddNumberToObject(rlink, "tx_kbps", (double)rs->tx_kbps);
        }
    }

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return out;
}

bool panel_json_apply_config(const char *json_str)
{
    if (!json_str) return false;
    cJSON *root = cJSON_Parse(json_str);
    if (!root) return false;

    panel_cfg_t *cfg = btn_store_get_cfg();
    int tmp = 0;

    const cJSON *j_warn = cJSON_GetObjectItemCaseSensitive(root, "tx_warn_sec");
    if (cJSON_IsNumber(j_warn) && j_warn->valuedouble >= 0) {
        cfg->tx_warn_sec = (uint32_t)j_warn->valuedouble;
    }

    json_read_bool(root, "http_enabled", &cfg->http_enabled);

    if (json_read_int_clamp(root, "gmt_offset_min", -720, 840, &tmp) &&
        cfg->gmt_offset_min != (int16_t)tmp) {
        cfg->gmt_offset_min = (int16_t)tmp;
        cat_engine_request_ntp_sync();
    }

    const cJSON *j_sleep = cJSON_GetObjectItemCaseSensitive(root, "sleep_hours");
    if (cJSON_IsNumber(j_sleep) && j_sleep->valuedouble >= 0.0) {
        double mins = j_sleep->valuedouble * 60.0;
        if (mins > 4320.0) mins = 4320.0; /* cap 72 hours */
        cfg->sleep_timeout_min = (uint16_t)llround(mins);
    }

    if (json_read_scaled_clamp(root, "backlight_pct", 1.0,
                               (int)BACKLIGHT_MIN_PCT, (int)BACKLIGHT_MAX_PCT, &tmp)) {
        cfg->backlight_pct = (uint8_t)tmp;
    }

    const cJSON *j_swr = cJSON_GetObjectItemCaseSensitive(root, "swr_prot");
    if (cJSON_IsObject(j_swr)) {
        json_read_bool(j_swr, "enabled", &cfg->swr_prot_enabled);
        if (json_read_scaled_clamp(j_swr, "threshold", 10.0, 15, 50, &tmp)) {
            cfg->swr_prot_x10 = (uint16_t)tmp;
        }
    }

    const cJSON *j_pwr = cJSON_GetObjectItemCaseSensitive(root, "power");
    if (cJSON_IsObject(j_pwr)) {
        json_read_bool(j_pwr, "enabled", &cfg->pwr.enabled);
        json_read_str(j_pwr, "cmd_on",  cfg->pwr.cmd_on,  sizeof(cfg->pwr.cmd_on));
        json_read_str(j_pwr, "cmd_off", cfg->pwr.cmd_off, sizeof(cfg->pwr.cmd_off));
    }

    const cJSON *j_amp = cJSON_GetObjectItemCaseSensitive(root, "amp");
    if (cJSON_IsObject(j_amp)) {
        json_read_bool(j_amp, "enabled", &cfg->amp.enabled);
        const cJSON *at = cJSON_GetObjectItemCaseSensitive(j_amp, "transport");
        if (cJSON_IsString(at) && at->valuestring) {
            cfg->amp.transport = (strcmp(at->valuestring, "serial") == 0)
                                     ? AMP_TRANSPORT_SERIAL : AMP_TRANSPORT_WS;
        }
        json_read_str(j_amp, "ip",             cfg->amp.ip,             sizeof(cfg->amp.ip));
        json_read_str(j_amp, "serial_dev",     cfg->amp.serial_dev,     sizeof(cfg->amp.serial_dev));
        json_read_str(j_amp, "cmd_on_operate", cfg->amp.cmd_on_operate, sizeof(cfg->amp.cmd_on_operate));
        json_read_str(j_amp, "cmd_on_standby", cfg->amp.cmd_on_standby, sizeof(cfg->amp.cmd_on_standby));
    }

    const cJSON *j_hs = cJSON_GetObjectItemCaseSensitive(root, "headset");
    if (cJSON_IsObject(j_hs)) {
        json_read_bool(j_hs, "enabled", &cfg->headset.enabled);
        json_read_str(j_hs, "cmd_mox_on",  cfg->headset.cmd_mox_on,  sizeof(cfg->headset.cmd_mox_on));
        json_read_str(j_hs, "cmd_mox_off", cfg->headset.cmd_mox_off, sizeof(cfg->headset.cmd_mox_off));
    }

    const cJSON *j_qrm = cJSON_GetObjectItemCaseSensitive(root, "qrm_presets");
    if (cJSON_IsArray(j_qrm)) {
        int qi = 0;
        const cJSON *po = NULL;
        cJSON_ArrayForEach(po, j_qrm) {
            if (qi >= MAX_QRM_PRESETS) break;
            json_read_str(po, "label", cfg->qrm_presets[qi].label, sizeof(cfg->qrm_presets[qi].label));
            json_read_str(po, "cmd",   cfg->qrm_presets[qi].cmd,   sizeof(cfg->qrm_presets[qi].cmd));
            qi++;
        }
    }

    const cJSON *j_rem = cJSON_GetObjectItemCaseSensitive(root, "remote");
    if (cJSON_IsObject(j_rem)) {
        const cJSON *rv = cJSON_GetObjectItemCaseSensitive(j_rem, "role");
        if (cJSON_IsString(rv) && rv->valuestring) {
            if (strcmp(rv->valuestring, "server") == 0)      cfg->remote.role = REMOTE_ROLE_SERVER;
            else if (strcmp(rv->valuestring, "client") == 0) cfg->remote.role = REMOTE_ROLE_CLIENT;
            else                                             cfg->remote.role = REMOTE_ROLE_LOCAL;
        }
        rv = cJSON_GetObjectItemCaseSensitive(j_rem, "profile");
        if (cJSON_IsString(rv) && rv->valuestring) {
            cfg->remote.profile = (strcmp(rv->valuestring, "wan") == 0) ? REMOTE_PROF_WAN : REMOTE_PROF_LAN;
        }
        json_read_bool(j_rem, "no_audio", &cfg->remote.no_audio);
        json_read_str(j_rem, "server_ip", cfg->remote.server_ip, sizeof(cfg->remote.server_ip));
        if (json_read_int_range(j_rem, "port", 1024, 65535, &tmp))        cfg->remote.port = (uint16_t)tmp;
        if (json_read_int_range(j_rem, "lan_timeout_sec", 1, 30, &tmp))   cfg->remote.lan_timeout_sec = (uint16_t)tmp;
        if (json_read_int_range(j_rem, "wan_timeout_sec", 1, 60, &tmp))   cfg->remote.wan_timeout_sec = (uint16_t)tmp;
    }

    const cJSON *j_sc = cJSON_GetObjectItemCaseSensitive(root, "scope");
    if (cJSON_IsObject(j_sc)) {
        const cJSON *v = cJSON_GetObjectItemCaseSensitive(j_sc, "if_hz");
        if (cJSON_IsNumber(v) && v->valuedouble >= 1000000.0) cfg->scope.if_hz = (uint32_t)llround(v->valuedouble);
        json_read_bool(j_sc, "invert", &cfg->scope.invert_spectrum);
        if (json_read_int_clamp(j_sc, "ppm", -200, 200, &tmp))               cfg->scope.ppm = (int16_t)tmp;
        if (json_read_scaled_clamp(j_sc, "gain_db", 10.0, 0, 496, &tmp))     cfg->scope.gain_db10 = (int16_t)tmp;
        if (json_read_int_clamp(j_sc, "floor_db", -125, -40, &tmp))          cfg->scope.floor_db = (int8_t)tmp;
        if (json_read_int_clamp(j_sc, "span_db", 30, 90, &tmp))              cfg->scope.span_db = (uint8_t)tmp;
        if (json_read_int_clamp(j_sc, "lsb_off_hz", -10000, 10000, &tmp))    cfg->scope.lsb_off_hz = (int16_t)tmp;
        if (json_read_int_clamp(j_sc, "usb_off_hz", -10000, 10000, &tmp))    cfg->scope.usb_off_hz = (int16_t)tmp;
        if (json_read_int_range(j_sc, "wf_speed", 0, 3, &tmp))               cfg->scope.wf_speed = (uint8_t)tmp;

        const cJSON *sb_arr = cJSON_GetObjectItemCaseSensitive(j_sc, "bands");
        if (cJSON_IsArray(sb_arr)) {
            int bi = 0;
            const cJSON *bo = NULL;
            cJSON_ArrayForEach(bo, sb_arr) {
                if (bi >= MAX_SCOPE_BANDS) break;
                json_read_str(bo, "name", cfg->scope.bands[bi].name, SCOPE_BAND_NAME_MAX);
                const cJSON *mn = cJSON_GetObjectItemCaseSensitive(bo, "min_khz");
                const cJSON *mx = cJSON_GetObjectItemCaseSensitive(bo, "max_khz");
                if (cJSON_IsNumber(mn) && cJSON_IsNumber(mx) &&
                    mn->valuedouble >= 30.0 && mx->valuedouble > mn->valuedouble &&
                    mx->valuedouble <= 470000.0) {
                    cfg->scope.bands[bi].min_khz = (uint32_t)llround(mn->valuedouble);
                    cfg->scope.bands[bi].max_khz = (uint32_t)llround(mx->valuedouble);
                }
                bi++;
            }
        }
    }

    const cJSON *banks_arr = cJSON_GetObjectItemCaseSensitive(root, "banks");
    if (cJSON_IsArray(banks_arr)) {
        int arr_sz = cJSON_GetArraySize(banks_arr);
        if (arr_sz >= 1) {
            if (arr_sz > MAX_PANEL_BANKS_CAP) arr_sz = MAX_PANEL_BANKS_CAP;
            if (!btn_store_resize_banks(arr_sz)) {
                cJSON_Delete(root);
                return false;
            }

            int b_idx = 0;
            const cJSON *bk_obj = NULL;
            cJSON_ArrayForEach(bk_obj, banks_arr) {
                if (b_idx >= arr_sz) break;
                cat_bank_t *bk = btn_store_get_bank(b_idx++);
                if (!bk) break;

                json_read_str(bk_obj, "name", bk->name, sizeof(bk->name));
                json_read_bool(bk_obj, "enabled", &bk->enabled);

                const cJSON *btns_arr = cJSON_GetObjectItemCaseSensitive(bk_obj, "buttons");
                if (cJSON_IsArray(btns_arr)) {
                    int i = 0;
                    const cJSON *btn_obj = NULL;
                    cJSON_ArrayForEach(btn_obj, btns_arr) {
                        if (i >= MAX_PANEL_BUTTONS) break;
                        parse_btn_json(&bk->buttons[i++], btn_obj, false);
                    }
                    while (i < MAX_PANEL_BUTTONS) {
                        btn_store_init_blank_btn(&bk->buttons[i], i);
                        i++;
                    }
                }
            }
        }
    }

    const cJSON *j_active = cJSON_GetObjectItemCaseSensitive(root, "active_bank");
    if (cJSON_IsNumber(j_active)) {
        int ab = j_active->valueint;
        int bc = btn_store_get_bank_count();
        if (ab >= 0 && ab < bc) cfg->active_bank = ab;
        else if (bc > 0) cfg->active_bank = 0;
    }

    parse_btn_deck(root, "tx_buttons", cfg->tx_buttons, MAX_TX_BUTTONS, true);
    parse_btn_deck(root, "scope_buttons", cfg->scope_buttons, MAX_SCOPE_BUTTONS, true);

    int bc = btn_store_get_bank_count();
    bool any_bank = false;
    for (int b = 0; b < bc; b++) {
        cat_bank_t *bk = btn_store_get_bank(b);
        if (bk && bk->enabled) { any_bank = true; break; }
    }
    if (!any_bank && bc > 0) {
        cat_bank_t *b0 = btn_store_get_bank(0);
        if (b0) b0->enabled = true;
        cfg->active_bank = 0;
    }

    /* Stop DVS if its bank was deleted */
    const cat_rig_state_t *st = cat_engine_get_state();
    if (st && st->dvs_active && (st->dvs_bank < 0 || st->dvs_bank >= bc)) {
        cat_engine_dvs_stop();
    }

    cJSON_Delete(root);
    return true;
}

bool panel_json_load_file(const char *filepath)
{
    if (!filepath) return false;
    FILE *fp = fopen(filepath, "rb");
    if (!fp) return false;

    if (fseek(fp, 0, SEEK_END) != 0) { fclose(fp); return false; }
    long sz = ftell(fp);
    if (sz <= 0 || sz > PANEL_JSON_MAX_FILE_SZ) { fclose(fp); return false; }
    rewind(fp);

    char *buf = (char *)malloc((size_t)sz + 1);
    if (!buf) { fclose(fp); return false; }

    size_t rd = fread(buf, 1, (size_t)sz, fp);
    fclose(fp);
    buf[rd] = '\0';

    bool ok = panel_json_apply_config(buf);
    free(buf);
    return ok;
}

bool panel_json_save_file(const char *filepath)
{
    if (!filepath) return false;
    char *json = panel_json_serialize_state(false);
    if (!json) return false;

    FILE *fp = fopen(filepath, "wb");
    if (!fp) {
        free(json);
        return false;
    }
    size_t len = strlen(json);
    size_t wr = fwrite(json, 1, len, fp);
    fclose(fp);
    free(json);
    return (wr == len);
}



