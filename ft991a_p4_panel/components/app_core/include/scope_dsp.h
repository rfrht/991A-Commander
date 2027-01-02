#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SCOPE_FFT_MIN_SIZE  4096U
#if defined(ESP_PLATFORM) || (defined(__arm__) && !defined(__ARM_NEON))
#define SCOPE_FFT_MAX_SIZE  4096U
#else
#define SCOPE_FFT_MAX_SIZE  16384U
#endif
#define SCOPE_FFT_SIZE      SCOPE_FFT_MAX_SIZE
#define SCOPE_DISP_W        960U

typedef struct {
    float    bins_db[SCOPE_FFT_MAX_SIZE]; /* FFT-shifted power spectrum in dBFS (0 = -Fs/2, fft_size-1 = +Fs/2) */
    uint32_t fft_size;                    /* Active FFT bin count (4096 or 16384) */
    uint32_t sample_rate_hz;
    uint32_t seq;
    bool     live_hw;                     /* true = real RTL-SDR, false = synthetic test RF */
} scope_spectrum_t;

void scope_dsp_init(void);
void scope_dsp_reset_avg(void);

/* Process one block of interleaved uint8_t I/Q samples (at least 2 * SCOPE_FFT_MIN_SIZE bytes;
 * automatically upgrades to SCOPE_FFT_MAX_SIZE when sample_rate_hz >= 1.024 Msps and enough bytes are supplied).
 * Thread-safe: may be called from an RTL-SDR background thread while UI reads snapshots. */
void scope_dsp_process_iq(const uint8_t *iq_u8, size_t byte_len,
                          uint32_t sample_rate_hz, bool live_hw);

/* Copy latest FFT frame if seq != *last_seq. Returns true if a new frame was copied. */
bool scope_dsp_get_snapshot(scope_spectrum_t *out, uint32_t *last_seq);

/* Map FFT-shifted spectrum onto SCOPE_DISP_W display columns (0..255 intensity + valid mask).
 * In Fixed mode: maps [disp_min_hz, disp_max_hz] using current vfo_hz as IF center.
 * Columns outside [vfo_hz - Fs/2, vfo_hz + Fs/2] have out_valid[x] = 0. */
void scope_dsp_map_to_display(const scope_spectrum_t *spec,
                              uint32_t vfo_hz,
                              int32_t if_offset_hz,
                              uint32_t disp_min_hz,
                              uint32_t disp_max_hz,
                              bool invert_spectrum,
                              float floor_db,
                              float span_db,
                              uint8_t out_level[SCOPE_DISP_W],
                              uint8_t out_valid[SCOPE_DISP_W]);

/* RGB565 waterfall color LUT (0..255 -> RGB565) */
uint16_t scope_dsp_color_rgb565(uint8_t level);

#ifdef __cplusplus
}
#endif
