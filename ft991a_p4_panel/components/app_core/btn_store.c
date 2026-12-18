#include "btn_store.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static panel_cfg_t s_cfg;

static void set_momentary(cat_btn_t *b, const char *label, const char *cmd, uint32_t color)
{
    memset(b, 0, sizeof(*b));
    snprintf(b->label, sizeof(b->label), "%s", label);
    b->color_hex = color;
    b->enabled = true;
    b->type = BTN_TYPE_MOMENTARY;
    b->state_count = 1;
    snprintf(b->states[0].cmd, sizeof(b->states[0].cmd), "%s", cmd);
    b->dvs_channel = 1;
    b->dvs_pause_sec = 5;
    b->cur_state = 0;
}

static void set_toggle_sync(cat_btn_t *b, const char *label, uint32_t color,
                            const char *poll_cmd, uint16_t poll_sec,
                            const char *lbl0, const char *cmd0,
                            const char *lbl1, const char *cmd1)
{
    memset(b, 0, sizeof(*b));
    snprintf(b->label, sizeof(b->label), "%s", label);
    b->color_hex = color;
    b->enabled = true;
    b->type = BTN_TYPE_MULTISTATE;
    b->state_count = 2;
    snprintf(b->poll_cmd, sizeof(b->poll_cmd), "%s", poll_cmd);
    b->poll_sec = poll_sec;
    snprintf(b->states[0].label, sizeof(b->states[0].label), "%s", lbl0);
    snprintf(b->states[0].cmd, sizeof(b->states[0].cmd), "%s", cmd0);
    snprintf(b->states[1].label, sizeof(b->states[1].label), "%s", lbl1);
    snprintf(b->states[1].cmd, sizeof(b->states[1].cmd), "%s", cmd1);
    b->dvs_channel = 1;
    b->dvs_pause_sec = 5;
    b->cur_state = (poll_sec > 0 && poll_cmd[0]) ? -1 : 0;
}

static void init_blank_bank(cat_bank_t *bk, const char *name)
{
    memset(bk, 0, sizeof(*bk));
    snprintf(bk->name, BANK_NAME_MAX, "%s", (name && name[0]) ? name : "NEW BANK");
    bk->enabled = true;
    for (int i = 0; i < MAX_PANEL_BUTTONS; i++) {
        cat_btn_t *b = &bk->buttons[i];
        snprintf(b->label, sizeof(b->label), "BTN %d", i + 1);
        b->color_hex = 0x263238;
        b->enabled = false;
        b->type = BTN_TYPE_MOMENTARY;
        b->state_count = 1;
        b->dvs_channel = 1;
        b->dvs_pause_sec = 5;
    }
}

bool btn_store_resize_banks(int new_count)
{
    if (new_count < 1) new_count = 1;
    if (new_count > MAX_PANEL_BANKS_CAP) new_count = MAX_PANEL_BANKS_CAP;

    if (new_count > s_cfg.bank_cap) {
        int next_cap = (s_cfg.bank_cap > 0) ? s_cfg.bank_cap : 4;
        while (next_cap < new_count) next_cap *= 2;
        if (next_cap > MAX_PANEL_BANKS_CAP) next_cap = MAX_PANEL_BANKS_CAP;

        cat_bank_t *nb = (cat_bank_t *)realloc(s_cfg.banks, (size_t)next_cap * sizeof(cat_bank_t));
        if (!nb) return false;
        s_cfg.banks = nb;
        s_cfg.bank_cap = next_cap;
    }

    for (int i = s_cfg.bank_count; i < new_count; i++) {
        char nm[BANK_NAME_MAX];
        snprintf(nm, sizeof(nm), "BANK %d", i + 1);
        init_blank_bank(&s_cfg.banks[i], nm);
    }

    s_cfg.bank_count = new_count;
    if (s_cfg.active_bank >= s_cfg.bank_count) {
        s_cfg.active_bank = s_cfg.bank_count - 1;
    }
    if (s_cfg.active_bank < 0) s_cfg.active_bank = 0;
    return true;
}

void btn_store_init_defaults(void)
{
    cat_bank_t *old_banks = s_cfg.banks;
    int old_cap = s_cfg.bank_cap;

    memset(&s_cfg, 0, sizeof(s_cfg));
    s_cfg.banks = old_banks;
    s_cfg.bank_cap = old_cap;
    s_cfg.bank_count = 0;

    s_cfg.tx_warn_sec = DEFAULT_TX_WARN_SEC;
    s_cfg.active_bank = 0;
    s_cfg.http_enabled = true;
    s_cfg.gmt_offset_min = 0;
    s_cfg.swr_prot_enabled = true;
    s_cfg.swr_prot_x10 = DEFAULT_SWR_PROT_X10;
    s_cfg.sleep_timeout_min = 0;
    s_cfg.backlight_pct = BACKLIGHT_DEFAULT_PCT;

    s_cfg.remote.role = REMOTE_ROLE_LOCAL;
    s_cfg.remote.profile = REMOTE_PROF_LAN;
#if defined(ESP_PLATFORM)
    s_cfg.remote.no_audio = true;
#else
    s_cfg.remote.no_audio = false;
#endif
    snprintf(s_cfg.remote.server_ip, sizeof(s_cfg.remote.server_ip), "127.0.0.1");
    s_cfg.remote.port = REMOTE_DEFAULT_PORT;
    s_cfg.remote.lan_timeout_sec = REMOTE_DEFAULT_LAN_TMO_SEC;
    s_cfg.remote.wan_timeout_sec = REMOTE_DEFAULT_WAN_TMO_SEC;

    s_cfg.pwr.enabled = true;
    snprintf(s_cfg.pwr.cmd_on,  sizeof(s_cfg.pwr.cmd_on),  "PS1;WAIT1200;PS1;");
    snprintf(s_cfg.pwr.cmd_off, sizeof(s_cfg.pwr.cmd_off), "PS0;");

    s_cfg.amp.enabled = true;
    snprintf(s_cfg.amp.ip,             sizeof(s_cfg.amp.ip),             "172.16.6.182");
    snprintf(s_cfg.amp.cmd_on_operate, sizeof(s_cfg.amp.cmd_on_operate), "PC005;EX137025;EX138025;");
    snprintf(s_cfg.amp.cmd_on_standby, sizeof(s_cfg.amp.cmd_on_standby), "EX137100;EX138100;");

    s_cfg.headset.enabled = true;
    snprintf(s_cfg.headset.cmd_mox_on,  sizeof(s_cfg.headset.cmd_mox_on),  "EX0451;EX0741;EX1061;MX1;");
    snprintf(s_cfg.headset.cmd_mox_off, sizeof(s_cfg.headset.cmd_mox_off), "EX0450;EX0740;EX1060;MX0;");

    snprintf(s_cfg.qrm_presets[0].label, sizeof(s_cfg.qrm_presets[0].label), "DX NAR");
    snprintf(s_cfg.qrm_presets[0].cmd,   sizeof(s_cfg.qrm_presets[0].cmd),   "SH009;IS0+0200;");
    snprintf(s_cfg.qrm_presets[1].label, sizeof(s_cfg.qrm_presets[1].label), "TIGHT");
    snprintf(s_cfg.qrm_presets[1].cmd,   sizeof(s_cfg.qrm_presets[1].cmd),   "SH007;IS0+0260;");

    s_cfg.scope.if_hz = 69450000U;
    s_cfg.scope.invert_spectrum = false;
    s_cfg.scope.ppm = 0;
    s_cfg.scope.gain_db10 = 280;
    s_cfg.scope.floor_db = -105;
    s_cfg.scope.span_db = 60;
    s_cfg.scope.lsb_off_hz = 0;
    s_cfg.scope.usb_off_hz = 0;
    s_cfg.scope.wf_speed = 1;
    static const struct { const char *name; uint32_t min_k; uint32_t max_k; } k_def_bands[MAX_SCOPE_BANDS] = {
        { "160m",   1800,   2000 },
        { "80m",    3500,   4000 },
        { "40m",    7000,   7300 },
        { "30m",   10100,  10150 },
        { "20m",   14000,  14350 },
        { "17m",   18068,  18168 },
        { "15m",   21000,  21450 },
        { "12m",   24890,  24990 },
        { "10m",   28300,  28700 },
        { "6m",    50000,  50500 },
        { "2m",   144000, 144500 },
        { "70cm", 432000, 432500 },
    };
    for (int i = 0; i < MAX_SCOPE_BANDS; i++) {
        snprintf(s_cfg.scope.bands[i].name, SCOPE_BAND_NAME_MAX, "%s", k_def_bands[i].name);
        s_cfg.scope.bands[i].min_khz = k_def_bands[i].min_k;
        s_cfg.scope.bands[i].max_khz = k_def_bands[i].max_k;
    }

    if (!btn_store_resize_banks(4)) return;

    /* --- Bank 1: Main Deck --- */
    snprintf(s_cfg.banks[0].name, BANK_NAME_MAX, "MAIN / BANDS");
    s_cfg.banks[0].enabled = true;
    cat_btn_t *b0 = s_cfg.banks[0].buttons;
    set_momentary(&b0[0], "20m FT8",  "FA014074000;MD0C;", 0x1E88E5);
    set_momentary(&b0[1], "40m FT8",  "FA007074000;MD0C;", 0x1E88E5);
    set_momentary(&b0[2], "10m SSB",  "FA028400000;MD02;", 0x00897B);
    set_momentary(&b0[3], "2m CALL",  "FA146520000;MD04;", 0x00897B);
    set_momentary(&b0[4], "PWR 5W",   "PC005;",            0x43A047);
    set_momentary(&b0[5], "PWR 50W",  "PC050;",            0xFB8C00);
    set_momentary(&b0[6], "PWR 100W", "PC100;",            0xE53935);
    b0[6].amp_stby_only = true;
    set_momentary(&b0[7], "ATU TUNE", "AC002;",            0x8E24AA);
    set_toggle_sync(&b0[8],  "NB",  0x3949AB, "NB0;", 2, "OFF", "NB00;", "ON", "NB01;");
    set_toggle_sync(&b0[9],  "DNR", 0x3949AB, "NR0;", 2, "OFF", "NR00;", "ON", "NR01;");

    memset(&b0[10], 0, sizeof(b0[10]));
    snprintf(b0[10].label, sizeof(b0[10].label), "PREAMP");
    b0[10].color_hex = 0x546E7A;
    b0[10].enabled = true;
    b0[10].type = BTN_TYPE_MULTISTATE;
    b0[10].state_count = 3;
    snprintf(b0[10].poll_cmd, sizeof(b0[10].poll_cmd), "PA0;");
    b0[10].poll_sec = 3;
    snprintf(b0[10].states[0].label, BTN_STATE_LBL_MAX, "IPO");
    snprintf(b0[10].states[0].cmd,   BTN_CMD_MAX,       "PA00;");
    snprintf(b0[10].states[1].label, BTN_STATE_LBL_MAX, "AMP 1");
    snprintf(b0[10].states[1].cmd,   BTN_CMD_MAX,       "PA01;");
    snprintf(b0[10].states[2].label, BTN_STATE_LBL_MAX, "AMP 2");
    snprintf(b0[10].states[2].cmd,   BTN_CMD_MAX,       "PA02;");
    b0[10].dvs_channel = 1;
    b0[10].dvs_pause_sec = 5;
    b0[10].cur_state = -1;

    set_momentary(&b0[11], "VFO A=B", "AB;", 0x6D4C41);

    /* --- Bank 2: Modes & VFO Operations --- */
    snprintf(s_cfg.banks[1].name, BANK_NAME_MAX, "MODES & VFO");
    s_cfg.banks[1].enabled = true;
    cat_btn_t *b1 = s_cfg.banks[1].buttons;
    set_momentary(&b1[0], "LSB",      "MD01;", 0x1565C0);
    set_momentary(&b1[1], "USB",      "MD02;", 0x1565C0);
    set_momentary(&b1[2], "CW-U",     "MD03;", 0x283593);
    set_momentary(&b1[3], "FM",       "MD04;", 0x00695C);
    set_momentary(&b1[4], "AM",       "MD05;", 0x4E342E);
    set_momentary(&b1[5], "DATA-U",   "MD0C;", 0x0277BD);
    set_momentary(&b1[6], "C4FM",     "MD0E;", 0x6A1B9A);
    set_momentary(&b1[7], "SWAP A/B", "SV;",   0x546E7A);
    set_toggle_sync(&b1[8],  "SPLIT",     0xD84315, "FT;", 2, "OFF", "FT0;", "ON", "FT1;");
    set_toggle_sync(&b1[9],  "FAST STEP", 0x455A64, "FS;", 3, "OFF", "FS0;", "ON", "FS1;");
    set_toggle_sync(&b1[10], "LOCK DIAL", 0xC62828, "LK;", 3, "OFF", "LK0;", "ON", "LK1;");
    set_toggle_sync(&b1[11], "VOX",       0x37474F, "VX;", 2, "OFF", "VX0;", "ON", "VX1;");

    /* --- Bank 3: DSP, Filters & Front End --- */
    snprintf(s_cfg.banks[2].name, BANK_NAME_MAX, "DSP & FRONTEND");
    s_cfg.banks[2].enabled = true;
    cat_btn_t *b2 = s_cfg.banks[2].buttons;

    memset(&b2[0], 0, sizeof(b2[0]));
    snprintf(b2[0].label, sizeof(b2[0].label), "AGC");
    b2[0].color_hex = 0x455A64;
    b2[0].enabled = true;
    b2[0].type = BTN_TYPE_MULTISTATE;
    b2[0].state_count = 5;
    snprintf(b2[0].poll_cmd, sizeof(b2[0].poll_cmd), "GT0;");
    b2[0].poll_sec = 3;
    snprintf(b2[0].states[0].label, BTN_STATE_LBL_MAX, "OFF");
    snprintf(b2[0].states[0].cmd,   BTN_CMD_MAX,       "GT00;");
    snprintf(b2[0].states[1].label, BTN_STATE_LBL_MAX, "FAST");
    snprintf(b2[0].states[1].cmd,   BTN_CMD_MAX,       "GT01;");
    snprintf(b2[0].states[2].label, BTN_STATE_LBL_MAX, "MID");
    snprintf(b2[0].states[2].cmd,   BTN_CMD_MAX,       "GT02;");
    snprintf(b2[0].states[3].label, BTN_STATE_LBL_MAX, "SLOW");
    snprintf(b2[0].states[3].cmd,   BTN_CMD_MAX,       "GT03;");
    snprintf(b2[0].states[4].label, BTN_STATE_LBL_MAX, "AUTO");
    snprintf(b2[0].states[4].cmd,   BTN_CMD_MAX,       "GT04;");
    snprintf(b2[0].states[4].match, BTN_MATCH_MAX,     "GT04,GT05,GT06");
    b2[0].dvs_channel = 1;
    b2[0].dvs_pause_sec = 5;
    b2[0].cur_state = -1;

    set_toggle_sync(&b2[1], "ATT 12dB",   0xAD1457, "RA0;", 3, "OFF", "RA00;", "12dB", "RA01;");
    set_toggle_sync(&b2[2], "AUTO NOTCH", 0x3949AB, "BC0;", 2, "OFF", "BC00;", "ON",   "BC01;");
    set_toggle_sync(&b2[3], "CONTOUR",    0x00838F, "CO00;",3, "OFF", "CO000000;", "ON", "CO000001;");
    set_toggle_sync(&b2[4], "APF (CW)",   0x00695C, "CO02;",3, "OFF", "CO020000;", "ON", "CO020001;");
    set_toggle_sync(&b2[5], "NAR FILTER", 0x5D4037, "NA0;", 2, "WIDE","NA00;", "NAR",  "NA01;");
    set_toggle_sync(&b2[6], "ATU ENABLE", 0x7B1FA2, "AC;",  3, "OFF", "AC000;", "ON",  "AC001;");
    set_toggle_sync(&b2[7], "MOX",        0xC62828, "MX;",  1, "RX",  "MX0;",   "TX",  "MX1;");
    set_toggle_sync(&b2[8], "MONI",       0x546E7A, "ML0;", 3, "OFF", "ML000;", "ON",  "ML001;");
    set_momentary(&b2[9],  "IPO",   "PA00;", 0x2E7D32);
    set_momentary(&b2[10], "AMP 1", "PA01;", 0xF9A825);
    set_momentary(&b2[11], "AMP 2", "PA02;", 0xEF6C00);

    /* --- Bank 4: Band Hopping & Shack Quick Presets --- */
    snprintf(s_cfg.banks[3].name, BANK_NAME_MAX, "HF / VHF BANDS");
    s_cfg.banks[3].enabled = true;
    cat_btn_t *b3 = s_cfg.banks[3].buttons;
    set_momentary(&b3[0],  "80m LSB",   "FA003750000;MD01;", 0x37474F);
    set_momentary(&b3[1],  "40m LSB",   "FA007100000;MD01;", 0x37474F);
    set_momentary(&b3[2],  "20m USB",   "FA014200000;MD02;", 0x1565C0);
    set_momentary(&b3[3],  "17m USB",   "FA018130000;MD02;", 0x1565C0);
    set_momentary(&b3[4],  "15m USB",   "FA021250000;MD02;", 0x1565C0);
    set_momentary(&b3[5],  "12m USB",   "FA024950000;MD02;", 0x00838F);
    set_momentary(&b3[6],  "10m FT8",   "FA028074000;MD0C;", 0x1E88E5);
    set_momentary(&b3[7],  "6m FT8",    "FA050313000;MD0C;", 0x1E88E5);
    set_momentary(&b3[8],  "6m CALL",   "FA050110000;MD02;", 0x00897B);
    set_momentary(&b3[9],  "70cm CALL", "FA433500000;MD04;", 0x6A1B9A);
    set_momentary(&b3[10], "PWR 25W",   "PC025;",            0x43A047);
    set_momentary(&b3[11], "PWR 10W",   "PC010;",            0x2E7D32);

    /* --- Dedicated TX Bottom Row (5 configurable buttons, zero polling) --- */
    set_momentary(&s_cfg.tx_buttons[0], "STOP DVS / RX", "PB00;TX0;", 0xC62828);
    set_momentary(&s_cfg.tx_buttons[1], "PWR 5W",        "PC005;",    0x1565C0);
    set_momentary(&s_cfg.tx_buttons[2], "PWR 10W",       "PC010;",    0x2E7D32);
    set_momentary(&s_cfg.tx_buttons[3], "PWR 50W",       "PC050;",    0xFB8C00);
    set_momentary(&s_cfg.tx_buttons[4], "PWR 100W",      "PC100;",    0xD84315);
    s_cfg.tx_buttons[4].amp_stby_only = true;

    /* --- Dedicated Scope Bottom Row (4 configurable buttons) --- */
    set_momentary(&s_cfg.scope_buttons[0], "A/B", "SV;", 0x546E7A);
    set_momentary(&s_cfg.scope_buttons[1], "A=B", "AB;", 0x6D4C41);
    {
        cat_btn_t *pb = &s_cfg.scope_buttons[2];
        memset(pb, 0, sizeof(*pb));
        snprintf(pb->label, sizeof(pb->label), "POWER");
        pb->color_hex = 0x1E88E5;
        pb->enabled = true;
        pb->type = BTN_TYPE_MULTISTATE;
        pb->state_count = 5;
        snprintf(pb->poll_cmd, sizeof(pb->poll_cmd), "PC;");
        pb->poll_sec = 3;
        snprintf(pb->states[0].label, BTN_STATE_LBL_MAX, "5W");
        snprintf(pb->states[0].cmd,   BTN_CMD_MAX,       "PC005;");
        snprintf(pb->states[1].label, BTN_STATE_LBL_MAX, "10W");
        snprintf(pb->states[1].cmd,   BTN_CMD_MAX,       "PC010;");
        snprintf(pb->states[2].label, BTN_STATE_LBL_MAX, "15W");
        snprintf(pb->states[2].cmd,   BTN_CMD_MAX,       "PC015;");
        snprintf(pb->states[3].label, BTN_STATE_LBL_MAX, "20W");
        snprintf(pb->states[3].cmd,   BTN_CMD_MAX,       "PC020;");
        snprintf(pb->states[4].label, BTN_STATE_LBL_MAX, "25W");
        snprintf(pb->states[4].cmd,   BTN_CMD_MAX,       "PC025;");
        pb->dvs_channel = 1;
        pb->dvs_pause_sec = 5;
        pb->cur_state = -1;
    }
    set_momentary(&s_cfg.scope_buttons[3], "V/M", "VM;", 0x00897B);
}

panel_cfg_t *btn_store_get_cfg(void)
{
    return &s_cfg;
}

int btn_store_get_bank_count(void)
{
    return s_cfg.bank_count;
}

int btn_store_get_active_bank(void)
{
    if (s_cfg.bank_count <= 0) return 0;
    if (s_cfg.active_bank < 0 || s_cfg.active_bank >= s_cfg.bank_count) {
        s_cfg.active_bank = 0;
    }
    return s_cfg.active_bank;
}

void btn_store_set_active_bank(int bank_idx)
{
    if (bank_idx >= 0 && bank_idx < s_cfg.bank_count && s_cfg.banks[bank_idx].enabled) {
        s_cfg.active_bank = bank_idx;
        btn_store_invalidate_active_polls();
    }
}

void btn_store_invalidate_active_polls(void)
{
    if (!s_cfg.banks || s_cfg.bank_count <= 0) return;
    int ab = btn_store_get_active_bank();
    cat_btn_t *btns = s_cfg.banks[ab].buttons;
    for (int i = 0; i < MAX_PANEL_BUTTONS; i++) {
        btns[i].last_poll_ms = 0;
    }
}

cat_bank_t *btn_store_get_bank(int bank_idx)
{
    if (!s_cfg.banks || bank_idx < 0 || bank_idx >= s_cfg.bank_count) return NULL;
    return &s_cfg.banks[bank_idx];
}

cat_btn_t *btn_store_get_all(int *out_count)
{
    if (!s_cfg.banks || s_cfg.bank_count <= 0) {
        if (out_count) *out_count = 0;
        return NULL;
    }
    int ab = btn_store_get_active_bank();
    if (!s_cfg.banks[ab].enabled) {
        for (int i = 0; i < s_cfg.bank_count; i++) {
            if (s_cfg.banks[i].enabled) {
                s_cfg.active_bank = i;
                ab = i;
                break;
            }
        }
    }
    if (out_count) *out_count = MAX_PANEL_BUTTONS;
    return s_cfg.banks[ab].buttons;
}

cat_btn_t *btn_store_get_tx_buttons(int *out_count)
{
    if (out_count) *out_count = MAX_TX_BUTTONS;
    return s_cfg.tx_buttons;
}

cat_btn_t *btn_store_get_scope_buttons(int *out_count)
{
    if (out_count) *out_count = MAX_SCOPE_BUTTONS;
    return s_cfg.scope_buttons;
}

uint32_t btn_store_get_tx_warn_sec(void)
{
    return s_cfg.tx_warn_sec;
}



