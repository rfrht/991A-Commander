#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Portable 48 kHz 16-bit stereo bidirectional audio bridge with
 * lightweight drift-compensating fractional resampler (ASRC).
 * Shared between Fedora 45 SDL2 simulator and ESP32-P4 USB Host UAC. */

#define AUDIO_BRIDGE_RATE_HZ             48000U
#define AUDIO_BRIDGE_CHANNELS            2U
#define AUDIO_BRIDGE_RX_GAIN_DEFAULT_PCT 200U
#define AUDIO_BRIDGE_RX_GAIN_MIN_PCT     0U
#define AUDIO_BRIDGE_RX_GAIN_MAX_PCT     800U
#define AUDIO_BRIDGE_RX_GAIN_STEP_PCT    50U

void audio_bridge_init(void);
void audio_bridge_reset(void);

/* RX path: FT-991A CODEC capture -> Sennheiser SC-60 playback */
void     audio_bridge_rx_push(const int16_t *pcm, size_t frames);
void     audio_bridge_rx_pull(int16_t *pcm_out, size_t frames);
void     audio_bridge_set_rx_gain_pct(uint16_t pct);
uint16_t audio_bridge_get_rx_gain_pct(void);
void     audio_bridge_set_rx_mute(bool mute);
bool     audio_bridge_get_rx_mute(void);
/* Disable local RX playback ring in SERVER mode (remote tap only, skips copy/lock) */
void     audio_bridge_set_rx_ring_enabled(bool enable);

/* TX path: Sennheiser SC-60 capture -> FT-991A CODEC playback (always live for VOX) */
void audio_bridge_tx_push(const int16_t *pcm, size_t frames);
void audio_bridge_tx_pull(int16_t *pcm_out, size_t frames);

/* Optional capture tap for remote audio streaming (48 kHz stereo PCM) */
typedef void (*audio_bridge_tap_cb_t)(const int16_t *pcm, size_t frames, void *ctx);
void audio_bridge_set_rx_tap(audio_bridge_tap_cb_t cb, void *ctx);
void audio_bridge_set_tx_tap(audio_bridge_tap_cb_t cb, void *ctx);

#ifdef __cplusplus
}
#endif

