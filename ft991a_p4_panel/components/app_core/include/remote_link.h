#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "btn_store.h"
#include "cat_engine.h"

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
    char             peer_ip[40];
    uint16_t         rtt_ms;
    uint16_t         jitter_ms;
    uint16_t         loss_pct_x10;   /* Packet loss * 10 (e.g. 15 => 1.5%) */
    uint16_t         rx_kbps;
    uint16_t         tx_kbps;
    uint32_t         tx_disarm_cnt;
    uint32_t         uptime_sec;
} remote_status_t;

typedef void (*remote_cat_rx_cb_t)(const char *cat_cmd, void *ctx);
typedef void (*remote_ctrl_cb_t)(uint8_t ctrl_type, uint32_t arg0, uint32_t arg1, void *ctx);
typedef void (*remote_status_cb_t)(const remote_status_t *st, void *ctx);

#define REMOTE_CTRL_ANALOG_METER   1U /* arg0 = enable (0/1) */
#define REMOTE_CTRL_TX_METER_SEL   2U /* arg0 = ms_code (0..5) */
#define REMOTE_CTRL_QRM_CONSOLE    3U /* arg0 = enable (0/1) */
#define REMOTE_CTRL_QRM_SYNC       4U /* no args */
#define REMOTE_CTRL_SWR_RESET      5U /* no args */
#define REMOTE_CTRL_DVS_TOGGLE     6U /* arg0 = (bank<<16)|(btn<<8)|ch, arg1 = pause_sec */
#define REMOTE_CTRL_DVS_STOP       7U /* no args */

void remote_link_init(remote_cat_rx_cb_t cat_rx_cb, void *cat_ctx);
void remote_link_set_ctrl_cb(remote_ctrl_cb_t ctrl_cb, void *ctx);
void remote_link_set_status_cb(remote_status_cb_t st_cb, void *ctx);
void remote_link_apply_config(const panel_remote_cfg_t *cfg, uint32_t now_ms);
void remote_link_tick(uint32_t now_ms);
void remote_link_shutdown(void);

int  remote_link_send_cat(const char *cmd, size_t len);
bool remote_link_send_ctrl(uint8_t ctrl_type, uint32_t arg0, uint32_t arg1);
void remote_link_on_local_rig_state(const cat_rig_state_t *st, uint32_t now_ms);
void remote_link_on_local_cat_frame(const char *frame, size_t len);
void remote_link_audio_in_48k_stereo(const int16_t *pcm, size_t frames);

const remote_status_t *remote_link_get_status(void);
const char *remote_link_role_str(remote_role_t role);
const char *remote_link_profile_str(remote_profile_t prof);
const char *remote_link_codec_str(remote_codec_t codec);

#ifdef __cplusplus
}
#endif
