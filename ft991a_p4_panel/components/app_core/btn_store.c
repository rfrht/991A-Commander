#include "btn_store.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static panel_cfg_t s_cfg;

typedef struct {
    uint8_t     slot;
    uint8_t     stby_only;
    uint32_t    color;
    const char *label;
    const char *cmd;
} def_mom_t;

typedef struct {
    uint8_t     slot;
    uint16_t    poll_sec;
    uint32_t    color;
    const char *label;
    const char *poll_cmd;
    const char *lbl0;
    const char *cmd0;
    const char *lbl1;
    const char *cmd1;
} def_tog_t;

typedef struct {
    const char *label;
    const char *cmd;
    const char *match;
} def_st_t;

void btn_store_init_blank_btn(cat_btn_t *b, int idx)
{
    if (!b) return;
    memset(b, 0, sizeof(*b));
    snprintf(b->label, sizeof(b->label), "BTN %d", idx + 1);
    b->color_hex = 0x263238;
    b->enabled = false;
    b->type = BTN_TYPE_MOMENTARY;
    b->state_count = 1;
    b->dvs_channel = 1;
    b->dvs_pause_sec = 5;
}

static void apply_mom_table(cat_btn_t *dst, const def_mom_t *tbl, size_t count)
{
    for (size_t i = 0; i < count; i++) {
        cat_btn_t *b = &dst[tbl[i].slot];
        memset(b, 0, sizeof(*b));
        snprintf(b->label, sizeof(b->label), "%s", tbl[i].label);
        b->color_hex = tbl[i].color;
        b->enabled = true;
        b->amp_stby_only = (tbl[i].stby_only != 0U);
        b->type = BTN_TYPE_MOMENTARY;
        b->state_count = 1;
        snprintf(b->states[0].cmd, sizeof(b->states[0].cmd), "%s", tbl[i].cmd);
        b->dvs_channel = 1;
        b->dvs_pause_sec = 5;
        b->cur_state = 0;
    }
}

static void apply_tog_table(cat_btn_t *dst, const def_tog_t *tbl, size_t count)
{
    for (size_t i = 0; i < count; i++) {
        cat_btn_t *b = &dst[tbl[i].slot];
        memset(b, 0, sizeof(*b));
        snprintf(b->label, sizeof(b->label), "%s", tbl[i].label);
        b->color_hex = tbl[i].color;
        b->enabled = true;
        b->type = BTN_TYPE_MULTISTATE;
        b->state_count = 2;
        snprintf(b->poll_cmd, sizeof(b->poll_cmd), "%s", tbl[i].poll_cmd);
        b->poll_sec = tbl[i].poll_sec;
        snprintf(b->states[0].label, sizeof(b->states[0].label), "%s", tbl[i].lbl0);
        snprintf(b->states[0].cmd,   sizeof(b->states[0].cmd),   "%s", tbl[i].cmd0);
        snprintf(b->states[1].label, sizeof(b->states[1].label), "%s", tbl[i].lbl1);
        snprintf(b->states[1].cmd,   sizeof(b->states[1].cmd),   "%s", tbl[i].cmd1);
        b->dvs_channel = 1;
        b->dvs_pause_sec = 5;
        b->cur_state = (tbl[i].poll_sec > 0 && tbl[i].poll_cmd[0]) ? -1 : 0;
    }
}

static void set_multistate_btn(cat_btn_t *b, const char *label, uint32_t color,
                               const char *poll_cmd, uint16_t poll_sec,
                               const def_st_t *sts, uint8_t sc)
{
    memset(b, 0, sizeof(*b));
    snprintf(b->label, sizeof(b->label), "%s", label);
    b->color_hex = color;
    b->enabled = true;
    b->type = BTN_TYPE_MULTISTATE;
    b->state_count = (sc <= MAX_BTN_STATES) ? sc : MAX_BTN_STATES;
    snprintf(b->poll_cmd, sizeof(b->poll_cmd), "%s", poll_cmd);
    b->poll_sec = poll_sec;
    for (uint8_t s = 0; s < b->state_count; s++) {
        snprintf(b->states[s].label, BTN_STATE_LBL_MAX, "%s", sts[s].label);
        snprintf(b->states[s].cmd,   BTN_CMD_MAX,       "%s", sts[s].cmd);
        if (sts[s].match) {
            snprintf(b->states[s].match, BTN_MATCH_MAX, "%s", sts[s].match);
        }
    }
    b->dvs_channel = 1;
    b->dvs_pause_sec = 5;
    b->cur_state = -1;
}

static void init_blank_bank(cat_bank_t *bk, const char *name)
{
    memset(bk, 0, sizeof(*bk));
    snprintf(bk->name, BANK_NAME_MAX, "%s", (name && name[0]) ? name : "NEW BANK");
    bk->enabled = true;
    for (int i = 0; i < MAX_PANEL_BUTTONS; i++) {
        btn_store_init_blank_btn(&bk->buttons[i], i);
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
    s_cfg.amp.transport = AMP_TRANSPORT_WS;
    snprintf(s_cfg.amp.ip,             sizeof(s_cfg.amp.ip),             "172.16.6.182");
    snprintf(s_cfg.amp.serial_dev,     sizeof(s_cfg.amp.serial_dev),     "/dev/ttyAMP0");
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

    static const panel_scope_band_t k_def_bands[MAX_SCOPE_BANDS] = {
        { "160m",   1800,   2000 }, { "80m",    3500,   4000 },
        { "40m",    7000,   7300 }, { "30m",   10100,  10150 },
        { "20m",   14000,  14350 }, { "17m",   18068,  18168 },
        { "15m",   21000,  21450 }, { "12m",   24890,  24990 },
        { "10m",   28300,  28700 }, { "6m",    50000,  50500 },
        { "2m",   144000, 144500 }, { "70cm", 432000, 432500 },
    };
    memcpy(s_cfg.scope.bands, k_def_bands, sizeof(k_def_bands));

    if (!btn_store_resize_banks(4)) return;

    /* --- Bank 1: Main Deck --- */
    static const def_mom_t k_b0_mom[] = {
        {  0, 0, 0x1E88E5, "20m FT8",  "FA014074000;MD0C;" },
        {  1, 0, 0x1E88E5, "40m FT8",  "FA007074000;MD0C;" },
        {  2, 0, 0x00897B, "10m SSB",  "FA028400000;MD02;" },
        {  3, 0, 0x00897B, "2m CALL",  "FA146520000;MD04;" },
        {  4, 0, 0x43A047, "PWR 5W",   "PC005;"            },
        {  5, 0, 0xFB8C00, "PWR 50W",  "PC050;"            },
        {  6, 1, 0xE53935, "PWR 100W", "PC100;"            },
        {  7, 0, 0x8E24AA, "ATU TUNE", "AC002;"            },
        { 11, 0, 0x6D4C41, "VFO A=B",  "AB;"               },
    };
    static const def_tog_t k_b0_tog[] = {
        { 8, 2, 0x3949AB, "NB",  "NB0;", "OFF", "NB00;", "ON", "NB01;" },
        { 9, 2, 0x3949AB, "DNR", "NR0;", "OFF", "NR00;", "ON", "NR01;" },
    };
    static const def_st_t k_preamp_st[] = {
        { "IPO",   "PA00;", NULL },
        { "AMP 1", "PA01;", NULL },
        { "AMP 2", "PA02;", NULL },
    };
    snprintf(s_cfg.banks[0].name, BANK_NAME_MAX, "MAIN / BANDS");
    s_cfg.banks[0].enabled = true;
    apply_mom_table(s_cfg.banks[0].buttons, k_b0_mom, sizeof(k_b0_mom) / sizeof(k_b0_mom[0]));
    apply_tog_table(s_cfg.banks[0].buttons, k_b0_tog, sizeof(k_b0_tog) / sizeof(k_b0_tog[0]));
    set_multistate_btn(&s_cfg.banks[0].buttons[10], "PREAMP", 0x546E7A, "PA0;", 3, k_preamp_st, 3);

    /* --- Bank 2: Modes & VFO Operations --- */
    static const def_mom_t k_b1_mom[] = {
        { 0, 0, 0x1565C0, "LSB",      "MD01;" },
        { 1, 0, 0x1565C0, "USB",      "MD02;" },
        { 2, 0, 0x283593, "CW-U",     "MD03;" },
        { 3, 0, 0x00695C, "FM",       "MD04;" },
        { 4, 0, 0x4E342E, "AM",       "MD05;" },
        { 5, 0, 0x0277BD, "DATA-U",   "MD0C;" },
        { 6, 0, 0x6A1B9A, "C4FM",     "MD0E;" },
        { 7, 0, 0x546E7A, "SWAP A/B", "SV;"   },
    };
    static const def_tog_t k_b1_tog[] = {
        {  8, 2, 0xD84315, "SPLIT",     "FT;", "OFF", "FT0;", "ON", "FT1;" },
        {  9, 3, 0x455A64, "FAST STEP", "FS;", "OFF", "FS0;", "ON", "FS1;" },
        { 10, 3, 0xC62828, "LOCK DIAL", "LK;", "OFF", "LK0;", "ON", "LK1;" },
        { 11, 2, 0x37474F, "VOX",       "VX;", "OFF", "VX0;", "ON", "VX1;" },
    };
    snprintf(s_cfg.banks[1].name, BANK_NAME_MAX, "MODES & VFO");
    s_cfg.banks[1].enabled = true;
    apply_mom_table(s_cfg.banks[1].buttons, k_b1_mom, sizeof(k_b1_mom) / sizeof(k_b1_mom[0]));
    apply_tog_table(s_cfg.banks[1].buttons, k_b1_tog, sizeof(k_b1_tog) / sizeof(k_b1_tog[0]));

    /* --- Bank 3: DSP, Filters & Front End --- */
    static const def_st_t k_agc_st[] = {
        { "OFF",  "GT00;", NULL             },
        { "FAST", "GT01;", NULL             },
        { "MID",  "GT02;", NULL             },
        { "SLOW", "GT03;", NULL             },
        { "AUTO", "GT04;", "GT04,GT05,GT06" },
    };
    static const def_tog_t k_b2_tog[] = {
        { 1, 3, 0xAD1457, "ATT 12dB",   "RA0;",  "OFF",  "RA00;",     "12dB", "RA01;"     },
        { 2, 2, 0x3949AB, "AUTO NOTCH", "BC0;",  "OFF",  "BC00;",     "ON",   "BC01;"     },
        { 3, 3, 0x00838F, "CONTOUR",    "CO00;", "OFF",  "CO000000;", "ON",   "CO000001;" },
        { 4, 3, 0x00695C, "APF (CW)",   "CO02;", "OFF",  "CO020000;", "ON",   "CO020001;" },
        { 5, 2, 0x5D4037, "NAR FILTER", "NA0;",  "WIDE", "NA00;",     "NAR",  "NA01;"     },
        { 6, 3, 0x7B1FA2, "ATU ENABLE", "AC;",   "OFF",  "AC000;",    "ON",   "AC001;"    },
        { 7, 1, 0xC62828, "MOX",        "MX;",   "RX",   "MX0;",      "TX",   "MX1;"      },
        { 8, 3, 0x546E7A, "MONI",       "ML0;",  "OFF",  "ML000;",    "ON",   "ML001;"    },
    };
    static const def_mom_t k_b2_mom[] = {
        {  9, 0, 0x2E7D32, "IPO",   "PA00;" },
        { 10, 0, 0xF9A825, "AMP 1", "PA01;" },
        { 11, 0, 0xEF6C00, "AMP 2", "PA02;" },
    };
    snprintf(s_cfg.banks[2].name, BANK_NAME_MAX, "DSP & FRONTEND");
    s_cfg.banks[2].enabled = true;
    set_multistate_btn(&s_cfg.banks[2].buttons[0], "AGC", 0x455A64, "GT0;", 3, k_agc_st, 5);
    apply_tog_table(s_cfg.banks[2].buttons, k_b2_tog, sizeof(k_b2_tog) / sizeof(k_b2_tog[0]));
    apply_mom_table(s_cfg.banks[2].buttons, k_b2_mom, sizeof(k_b2_mom) / sizeof(k_b2_mom[0]));

    /* --- Bank 4: Band Hopping & Shack Quick Presets --- */
    static const def_mom_t k_b3_mom[] = {
        {  0, 0, 0x37474F, "80m LSB",   "FA003750000;MD01;" },
        {  1, 0, 0x37474F, "40m LSB",   "FA007100000;MD01;" },
        {  2, 0, 0x1565C0, "20m USB",   "FA014200000;MD02;" },
        {  3, 0, 0x1565C0, "17m USB",   "FA018130000;MD02;" },
        {  4, 0, 0x1565C0, "15m USB",   "FA021250000;MD02;" },
        {  5, 0, 0x00838F, "12m USB",   "FA024950000;MD02;" },
        {  6, 0, 0x1E88E5, "10m FT8",   "FA028074000;MD0C;" },
        {  7, 0, 0x1E88E5, "6m FT8",    "FA050313000;MD0C;" },
        {  8, 0, 0x00897B, "6m CALL",   "FA050110000;MD02;" },
        {  9, 0, 0x6A1B9A, "70cm CALL", "FA433500000;MD04;" },
        { 10, 0, 0x43A047, "PWR 25W",   "PC025;"            },
        { 11, 0, 0x2E7D32, "PWR 10W",   "PC010;"            },
    };
    snprintf(s_cfg.banks[3].name, BANK_NAME_MAX, "HF / VHF BANDS");
    s_cfg.banks[3].enabled = true;
    apply_mom_table(s_cfg.banks[3].buttons, k_b3_mom, sizeof(k_b3_mom) / sizeof(k_b3_mom[0]));

    /* --- Dedicated TX Bottom Row (5 configurable buttons, zero polling) --- */
    static const def_mom_t k_tx_mom[] = {
        { 0, 0, 0xC62828, "STOP DVS / RX", "PB00;TX0;" },
        { 1, 0, 0x1565C0, "PWR 5W",        "PC005;"    },
        { 2, 0, 0x2E7D32, "PWR 10W",       "PC010;"    },
        { 3, 0, 0xFB8C00, "PWR 50W",       "PC050;"    },
        { 4, 1, 0xD84315, "PWR 100W",      "PC100;"    },
    };
    apply_mom_table(s_cfg.tx_buttons, k_tx_mom, sizeof(k_tx_mom) / sizeof(k_tx_mom[0]));

    /* --- Dedicated Scope Bottom Row (4 configurable buttons) --- */
    static const def_mom_t k_sc_mom[] = {
        { 0, 0, 0x546E7A, "A/B", "SV;" },
        { 1, 0, 0x6D4C41, "A=B", "AB;" },
        { 3, 0, 0x00897B, "V/M", "VM;" },
    };
    static const def_st_t k_sc_pwr_st[] = {
        { "5W",  "PC005;", NULL },
        { "10W", "PC010;", NULL },
        { "15W", "PC015;", NULL },
        { "20W", "PC020;", NULL },
        { "25W", "PC025;", NULL },
    };
    apply_mom_table(s_cfg.scope_buttons, k_sc_mom, sizeof(k_sc_mom) / sizeof(k_sc_mom[0]));
    set_multistate_btn(&s_cfg.scope_buttons[2], "POWER", 0x1E88E5, "PC;", 3, k_sc_pwr_st, 5);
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



