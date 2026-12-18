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

static void parse_btn_json(cat_btn_t *btn, const cJSON *obj, bool is_tx)
{
    safe_copy_str(btn->label, sizeof(btn->label),
                  cJSON_GetObjectItemCaseSensitive(obj, "label"));

    const cJSON *j_col = cJSON_GetObjectItemCaseSensitive(obj, "color");
    if (cJSON_IsString(j_col) && j_col->valuestring) {
        const char *cs = j_col->valuestring;
        if (cs[0] == '#') cs++;
        btn->color_hex = (uint32_t)strtoul(cs, NULL, 16) & 0xFFFFFFU;
    } else if (cJSON_IsNumber(j_col)) {
        btn->color_hex = (uint32_t)j_col->valuedouble & 0xFFFFFFU;
    }

    const cJSON *j_en = cJSON_GetObjectItemCaseSensitive(obj, "enabled");
    if (cJSON_IsBool(j_en)) btn->enabled = cJSON_IsTrue(j_en);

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
        const cJSON *j_dch = cJSON_GetObjectItemCaseSensitive(obj, "dvs_ch");
        if (cJSON_IsNumber(j_dch) && j_dch->valueint >= 1 && j_dch->valueint <= 5) {
            btn->dvs_channel = (uint8_t)j_dch->valueint;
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
            safe_copy_str(btn->states[sc].label, BTN_STATE_LBL_MAX,
                          cJSON_GetObjectItemCaseSensitive(so, "label"));
            safe_copy_str(btn->states[sc].cmd, BTN_CMD_MAX,
                          cJSON_GetObjectItemCaseSensitive(so, "cmd"));
            safe_copy_str(btn->states[sc].match, BTN_MATCH_MAX,
                          cJSON_GetObjectItemCaseSensitive(so, "match"));
            sc++;
        }
        btn->state_count = (sc >= 1) ? sc : 1;
    } else if (is_tx) {
        memset(btn->states, 0, sizeof(btn->states));
        btn->state_count = 1;
        safe_copy_str(btn->states[0].cmd, BTN_CMD_MAX,
                      cJSON_GetObjectItemCaseSensitive(obj, "cmd"));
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
    cJSON_AddStringToObject(amp, "ip", cfg->amp.ip);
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

        cJSON *btns_arr = cJSON_AddArrayToObject(bk_obj, "buttons");
        for (int i = 0; i < MAX_PANEL_BUTTONS; i++) {
            cJSON_AddItemToArray(btns_arr, serialize_btn_json(&bk->buttons[i], false));
        }
        cJSON_AddItemToArray(banks_arr, bk_obj);
    }

    cJSON *tx_arr = cJSON_AddArrayToObject(root, "tx_buttons");
    for (int i = 0; i < MAX_TX_BUTTONS; i++) {
        cJSON_AddItemToArray(tx_arr, serialize_btn_json(&cfg->tx_buttons[i], true));
    }

    cJSON *sc_btn_arr = cJSON_AddArrayToObject(root, "scope_buttons");
    for (int i = 0; i < MAX_SCOPE_BUTTONS; i++) {
        cJSON_AddItemToArray(sc_btn_arr, serialize_btn_json(&cfg->scope_buttons[i], true));
    }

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

    const cJSON *j_warn = cJSON_GetObjectItemCaseSensitive(root, "tx_warn_sec");
    if (cJSON_IsNumber(j_warn) && j_warn->valuedouble >= 0) {
        cfg->tx_warn_sec = (uint32_t)j_warn->valuedouble;
    }

    const cJSON *j_http = cJSON_GetObjectItemCaseSensitive(root, "http_enabled");
    if (cJSON_IsBool(j_http)) {
        cfg->http_enabled = cJSON_IsTrue(j_http);
    }

    const cJSON *j_gmt = cJSON_GetObjectItemCaseSensitive(root, "gmt_offset_min");
    if (cJSON_IsNumber(j_gmt)) {
        int off = j_gmt->valueint;
        if (off < -720) off = -720;
        if (off > 840)  off = 840;
        if (cfg->gmt_offset_min != (int16_t)off) {
            cfg->gmt_offset_min = (int16_t)off;
            cat_engine_request_ntp_sync();
        }
    }

    const cJSON *j_sleep = cJSON_GetObjectItemCaseSensitive(root, "sleep_hours");
    if (cJSON_IsNumber(j_sleep) && j_sleep->valuedouble >= 0.0) {
        double mins = j_sleep->valuedouble * 60.0;
        if (mins > 4320.0) mins = 4320.0; /* cap 72 hours */
        cfg->sleep_timeout_min = (uint16_t)llround(mins);
    }

    const cJSON *j_bl = cJSON_GetObjectItemCaseSensitive(root, "backlight_pct");
    if (cJSON_IsNumber(j_bl)) {
        int bl = (int)llround(j_bl->valuedouble);
        if (bl < (int)BACKLIGHT_MIN_PCT) bl = (int)BACKLIGHT_MIN_PCT;
        if (bl > (int)BACKLIGHT_MAX_PCT) bl = (int)BACKLIGHT_MAX_PCT;
        cfg->backlight_pct = (uint8_t)bl;
    }

    const cJSON *j_swr = cJSON_GetObjectItemCaseSensitive(root, "swr_prot");
    if (cJSON_IsObject(j_swr)) {
        const cJSON *se = cJSON_GetObjectItemCaseSensitive(j_swr, "enabled");
        if (cJSON_IsBool(se)) cfg->swr_prot_enabled = cJSON_IsTrue(se);
        const cJSON *st = cJSON_GetObjectItemCaseSensitive(j_swr, "threshold");
        if (cJSON_IsNumber(st)) {
            int x10 = (int)llround(st->valuedouble * 10.0);
            if (x10 < 15) x10 = 15;
            if (x10 > 50) x10 = 50;
            cfg->swr_prot_x10 = (uint16_t)x10;
        }
    }

    const cJSON *j_pwr = cJSON_GetObjectItemCaseSensitive(root, "power");
    if (cJSON_IsObject(j_pwr)) {
        const cJSON *pe = cJSON_GetObjectItemCaseSensitive(j_pwr, "enabled");
        if (cJSON_IsBool(pe)) cfg->pwr.enabled = cJSON_IsTrue(pe);
        safe_copy_str(cfg->pwr.cmd_on,  sizeof(cfg->pwr.cmd_on),
                      cJSON_GetObjectItemCaseSensitive(j_pwr, "cmd_on"));
        safe_copy_str(cfg->pwr.cmd_off, sizeof(cfg->pwr.cmd_off),
                      cJSON_GetObjectItemCaseSensitive(j_pwr, "cmd_off"));
    }

    const cJSON *j_amp = cJSON_GetObjectItemCaseSensitive(root, "amp");
    if (cJSON_IsObject(j_amp)) {
        const cJSON *ae = cJSON_GetObjectItemCaseSensitive(j_amp, "enabled");
        if (cJSON_IsBool(ae)) cfg->amp.enabled = cJSON_IsTrue(ae);
        safe_copy_str(cfg->amp.ip, sizeof(cfg->amp.ip),
                      cJSON_GetObjectItemCaseSensitive(j_amp, "ip"));
        safe_copy_str(cfg->amp.cmd_on_operate, sizeof(cfg->amp.cmd_on_operate),
                      cJSON_GetObjectItemCaseSensitive(j_amp, "cmd_on_operate"));
        safe_copy_str(cfg->amp.cmd_on_standby, sizeof(cfg->amp.cmd_on_standby),
                      cJSON_GetObjectItemCaseSensitive(j_amp, "cmd_on_standby"));
    }

    const cJSON *j_hs = cJSON_GetObjectItemCaseSensitive(root, "headset");
    if (cJSON_IsObject(j_hs)) {
        const cJSON *he = cJSON_GetObjectItemCaseSensitive(j_hs, "enabled");
        if (cJSON_IsBool(he)) cfg->headset.enabled = cJSON_IsTrue(he);
        safe_copy_str(cfg->headset.cmd_mox_on, sizeof(cfg->headset.cmd_mox_on),
                      cJSON_GetObjectItemCaseSensitive(j_hs, "cmd_mox_on"));
        safe_copy_str(cfg->headset.cmd_mox_off, sizeof(cfg->headset.cmd_mox_off),
                      cJSON_GetObjectItemCaseSensitive(j_hs, "cmd_mox_off"));
    }

    const cJSON *j_qrm = cJSON_GetObjectItemCaseSensitive(root, "qrm_presets");
    if (cJSON_IsArray(j_qrm)) {
        int qi = 0;
        const cJSON *po = NULL;
        cJSON_ArrayForEach(po, j_qrm) {
            if (qi >= MAX_QRM_PRESETS) break;
            safe_copy_str(cfg->qrm_presets[qi].label, sizeof(cfg->qrm_presets[qi].label),
                          cJSON_GetObjectItemCaseSensitive(po, "label"));
            safe_copy_str(cfg->qrm_presets[qi].cmd, sizeof(cfg->qrm_presets[qi].cmd),
                          cJSON_GetObjectItemCaseSensitive(po, "cmd"));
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
        rv = cJSON_GetObjectItemCaseSensitive(j_rem, "no_audio");
        if (cJSON_IsBool(rv)) {
            cfg->remote.no_audio = cJSON_IsTrue(rv);
        }
        safe_copy_str(cfg->remote.server_ip, sizeof(cfg->remote.server_ip),
                      cJSON_GetObjectItemCaseSensitive(j_rem, "server_ip"));
        rv = cJSON_GetObjectItemCaseSensitive(j_rem, "port");
        if (cJSON_IsNumber(rv) && rv->valueint >= 1024 && rv->valueint <= 65535) {
            cfg->remote.port = (uint16_t)rv->valueint;
        }
        rv = cJSON_GetObjectItemCaseSensitive(j_rem, "lan_timeout_sec");
        if (cJSON_IsNumber(rv) && rv->valueint >= 1 && rv->valueint <= 30) {
            cfg->remote.lan_timeout_sec = (uint16_t)rv->valueint;
        }
        rv = cJSON_GetObjectItemCaseSensitive(j_rem, "wan_timeout_sec");
        if (cJSON_IsNumber(rv) && rv->valueint >= 1 && rv->valueint <= 60) {
            cfg->remote.wan_timeout_sec = (uint16_t)rv->valueint;
        }
    }

    const cJSON *j_sc = cJSON_GetObjectItemCaseSensitive(root, "scope");
    if (cJSON_IsObject(j_sc)) {
        const cJSON *v = cJSON_GetObjectItemCaseSensitive(j_sc, "if_hz");
        if (cJSON_IsNumber(v) && v->valuedouble >= 1000000.0) cfg->scope.if_hz = (uint32_t)llround(v->valuedouble);
        v = cJSON_GetObjectItemCaseSensitive(j_sc, "invert");
        if (cJSON_IsBool(v)) cfg->scope.invert_spectrum = cJSON_IsTrue(v);
        v = cJSON_GetObjectItemCaseSensitive(j_sc, "ppm");
        if (cJSON_IsNumber(v)) {
            int p = v->valueint;
            if (p < -200) p = -200;
            if (p > 200) p = 200;
            cfg->scope.ppm = (int16_t)p;
        }
        v = cJSON_GetObjectItemCaseSensitive(j_sc, "gain_db");
        if (cJSON_IsNumber(v)) {
            int g10 = (int)llround(v->valuedouble * 10.0);
            if (g10 < 0) g10 = 0;
            if (g10 > 496) g10 = 496;
            cfg->scope.gain_db10 = (int16_t)g10;
        }
        v = cJSON_GetObjectItemCaseSensitive(j_sc, "floor_db");
        if (cJSON_IsNumber(v)) {
            int fl = v->valueint;
            if (fl < -125) fl = -125;
            if (fl > -40) fl = -40;
            cfg->scope.floor_db = (int8_t)fl;
        }
        v = cJSON_GetObjectItemCaseSensitive(j_sc, "span_db");
        if (cJSON_IsNumber(v)) {
            int sp = v->valueint;
            if (sp < 30) sp = 30;
            if (sp > 90) sp = 90;
            cfg->scope.span_db = (uint8_t)sp;
        }
        v = cJSON_GetObjectItemCaseSensitive(j_sc, "lsb_off_hz");
        if (cJSON_IsNumber(v)) {
            int o = v->valueint;
            if (o < -10000) o = -10000;
            if (o > 10000) o = 10000;
            cfg->scope.lsb_off_hz = (int16_t)o;
        }
        v = cJSON_GetObjectItemCaseSensitive(j_sc, "usb_off_hz");
        if (cJSON_IsNumber(v)) {
            int o = v->valueint;
            if (o < -10000) o = -10000;
            if (o > 10000) o = 10000;
            cfg->scope.usb_off_hz = (int16_t)o;
        }
        v = cJSON_GetObjectItemCaseSensitive(j_sc, "wf_speed");
        if (cJSON_IsNumber(v) && v->valueint >= 0 && v->valueint <= 3) {
            cfg->scope.wf_speed = (uint8_t)v->valueint;
        }

        const cJSON *sb_arr = cJSON_GetObjectItemCaseSensitive(j_sc, "bands");
        if (cJSON_IsArray(sb_arr)) {
            int bi = 0;
            const cJSON *bo = NULL;
            cJSON_ArrayForEach(bo, sb_arr) {
                if (bi >= MAX_SCOPE_BANDS) break;
                safe_copy_str(cfg->scope.bands[bi].name, SCOPE_BAND_NAME_MAX,
                              cJSON_GetObjectItemCaseSensitive(bo, "name"));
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

                safe_copy_str(bk->name, sizeof(bk->name),
                              cJSON_GetObjectItemCaseSensitive(bk_obj, "name"));

                const cJSON *j_ben = cJSON_GetObjectItemCaseSensitive(bk_obj, "enabled");
                if (cJSON_IsBool(j_ben)) bk->enabled = cJSON_IsTrue(j_ben);

                const cJSON *btns_arr = cJSON_GetObjectItemCaseSensitive(bk_obj, "buttons");
                if (cJSON_IsArray(btns_arr)) {
                    int i = 0;
                    const cJSON *btn_obj = NULL;
                    cJSON_ArrayForEach(btn_obj, btns_arr) {
                        if (i >= MAX_PANEL_BUTTONS) break;
                        parse_btn_json(&bk->buttons[i++], btn_obj, false);
                    }
                    while (i < MAX_PANEL_BUTTONS) {
                        cat_btn_t *btn = &bk->buttons[i];
                        memset(btn, 0, sizeof(*btn));
                        snprintf(btn->label, sizeof(btn->label), "BTN %d", i + 1);
                        btn->color_hex = 0x263238;
                        btn->enabled = false;
                        btn->type = BTN_TYPE_MOMENTARY;
                        btn->state_count = 1;
                        btn->dvs_channel = 1;
                        btn->dvs_pause_sec = 5;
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

    const cJSON *tx_arr = cJSON_GetObjectItemCaseSensitive(root, "tx_buttons");
    if (cJSON_IsArray(tx_arr)) {
        int i = 0;
        const cJSON *to = NULL;
        cJSON_ArrayForEach(to, tx_arr) {
            if (i >= MAX_TX_BUTTONS) break;
            parse_btn_json(&cfg->tx_buttons[i++], to, true);
        }
    }

    const cJSON *sc_btn_arr = cJSON_GetObjectItemCaseSensitive(root, "scope_buttons");
    if (cJSON_IsArray(sc_btn_arr)) {
        int i = 0;
        const cJSON *so = NULL;
        cJSON_ArrayForEach(so, sc_btn_arr) {
            if (i >= MAX_SCOPE_BUTTONS) break;
            parse_btn_json(&cfg->scope_buttons[i++], so, true);
        }
    }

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



