#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "amp_client.h"
#include "btn_store.h"
#include "cat_engine.h"
#include "scope_dsp.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    REMOTE_QUAL_GRAY   = 0, /* LOCAL mode, or SERVER waiting for client */
    REMOTE_QUAL_GREEN  = 1, /* Good link quality */
    REMOTE_QUAL_YELLOW = 2, /* Regular / degraded link quality */
    REMOTE_QUAL_RED    = 3  /* Poor link quality or lost/reconnecting */
} remote_qual_t;

typedef enum {
    REMOTE_CODEC_NONE  = 0,
    REMOTE_CODEC_PCM16 = 1, /* 16 kHz mono signed 16-bit PCM (LAN) */
    REMOTE_CODEC_OPUS  = 2, /* 16 kHz mono Opus VoIP (WAN when HAVE_OPUS) */
    REMOTE_CODEC_ADPCM = 3  /* 16 kHz mono IMA-ADPCM 4:1 (WAN fallback) */
} remote_codec_t;

typedef struct {
    remote_role_t    role;
    remote_profile_t profile;
    remote_qual_t    quality;
    remote_codec_t   codec;
    bool             connected;
    bool             remote_sdr_present;
    char             peer_ip[40];
    uint16_t         rtt_ms;
    uint16_t         jitter_ms;
    uint16_t         loss_pct_x10;   /* Packet loss * 10 (e.g. 15 => 1.5%) */
    uint16_t         rx_kbps;
    uint16_t         tx_kbps;
    uint32_t         tx_disarm_cnt;
    uint32_t         uptime_sec;
} remote_status_t;

typedef struct {
    bool     active;
    bool     hi_res;          /* true = 960px @ ~15fps, false = 480px @ ~10fps */
    bool     invert_spectrum;
    uint32_t if_hz;
    uint32_t sample_rate_hz;
    uint32_t disp_min_hz;
    uint32_t disp_max_hz;
    int32_t  mode_if_offset_hz;
    int16_t  gain_db10;
    int16_t  ppm;
    int8_t   floor_db;
    uint8_t  span_db;
} remote_scope_cfg_t;

typedef struct {
    uint8_t  levels[SCOPE_DISP_W];
    uint8_t  valid[SCOPE_DISP_W];
    uint32_t sample_rate_hz;
    uint32_t seq;
    bool     live_hw;
    bool     hi_res;
} remote_scope_frame_t;

typedef void (*remote_cat_rx_cb_t)(const char *cat_cmd, void *ctx);
typedef void (*remote_status_cb_t)(const remote_status_t *st, void *ctx);
typedef void (*remote_scope_hw_cb_t)(bool active, uint32_t if_hz, uint32_t sample_rate_hz,
                                     int16_t gain_db10, int16_t ppm, void *ctx);

#define REMOTE_CTRL_ANALOG_METER   1U /* arg0 = enable (0/1) */
#define REMOTE_CTRL_TX_METER_SEL   2U /* arg0 = ms_code (0..5) */
#define REMOTE_CTRL_QRM_CONSOLE    3U /* arg0 = enable (0/1) */
#define REMOTE_CTRL_QRM_SYNC       4U /* no args */
#define REMOTE_CTRL_SWR_RESET      5U /* no args */
#define REMOTE_CTRL_DVS_TOGGLE     6U /* arg0 = (mute<<24)|(bank<<16)|(btn<<8)|ch, arg1 = pause_sec */
#define REMOTE_CTRL_DVS_STOP       7U /* no args */
#define REMOTE_CTRL_AMP_BYPASS     8U /* no args */
#define REMOTE_CTRL_AMP_PWR_LVL    9U /* no args */
#define REMOTE_CTRL_AMP_POWER_OFF  10U /* no args */

void remote_link_init(remote_cat_rx_cb_t cat_rx_cb, void *cat_ctx);
void remote_link_set_status_cb(remote_status_cb_t st_cb, void *ctx);
void remote_link_set_scope_hw_cb(remote_scope_hw_cb_t cb, void *ctx);
void remote_link_set_local_sdr_present(bool present);

void remote_link_apply_config(const panel_remote_cfg_t *cfg, uint32_t now_ms);
void remote_link_force_reconnect(uint32_t now_ms);
void remote_link_tick(uint32_t now_ms);
void remote_link_tick_ex(uint32_t now_ms, const int *ready_fds, int ready_cnt);
uint32_t remote_link_next_timeout_ms(uint32_t now_ms);
void remote_link_shutdown(void);

int  remote_link_send_cat(const char *cmd, size_t len);
bool remote_link_send_ctrl(uint8_t ctrl_type, uint32_t arg0, uint32_t arg1);
bool remote_link_send_scope_cfg(const remote_scope_cfg_t *cfg);
bool remote_link_get_scope_frame(remote_scope_frame_t *out, uint32_t *last_seq);

void remote_link_on_local_rig_state(const cat_rig_state_t *st, uint32_t now_ms);
void remote_link_on_local_cat_frame(const char *frame, size_t len);
void remote_link_on_local_amp_state(const amp_status_t *st, uint32_t now_ms);
void remote_link_audio_in_48k_stereo(const int16_t *pcm, size_t frames);

int  remote_link_get_poll_fds(int *out_fds, int max_fds);
bool remote_link_is_other_tx_active(void);

const remote_status_t *remote_link_get_status(void);
const char *remote_link_role_str(remote_role_t role);
const char *remote_link_profile_str(remote_profile_t prof);
const char *remote_link_codec_str(remote_codec_t codec);

#ifdef __cplusplus
}
#endif
