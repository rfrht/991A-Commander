#include "scope_dsp.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#if defined(__linux__) || defined(__unix__)
#include <pthread.h>
static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;
#define SCOPE_LOCK()   pthread_mutex_lock(&s_lock)
#define SCOPE_UNLOCK() pthread_mutex_unlock(&s_lock)
#elif defined(ESP_PLATFORM)
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
static StaticSemaphore_t s_lock_buf;
static SemaphoreHandle_t s_lock = NULL;
#define SCOPE_LOCK()   do { if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY); } while (0)
#define SCOPE_UNLOCK() do { if (s_lock) xSemaphoreGive(s_lock); } while (0)
#define SCOPE_EXT_BSS  EXT_RAM_BSS_ATTR
#else
#define SCOPE_LOCK()   ((void)0)
#define SCOPE_UNLOCK() ((void)0)
#endif

#ifndef SCOPE_EXT_BSS
#define SCOPE_EXT_BSS
#endif

static SCOPE_EXT_BSS float s_hann_4k[SCOPE_FFT_MIN_SIZE];
#if SCOPE_FFT_MAX_SIZE > SCOPE_FFT_MIN_SIZE
static SCOPE_EXT_BSS float s_hann_max[SCOPE_FFT_MAX_SIZE];
#endif
static SCOPE_EXT_BSS float s_tw_re[SCOPE_FFT_MAX_SIZE / 2U];
static SCOPE_EXT_BSS float s_tw_im[SCOPE_FFT_MAX_SIZE / 2U];
static SCOPE_EXT_BSS float s_fft_re[SCOPE_FFT_MAX_SIZE];
static SCOPE_EXT_BSS float s_fft_im[SCOPE_FFT_MAX_SIZE];
static SCOPE_EXT_BSS float s_avg_db[SCOPE_FFT_MAX_SIZE];
static uint16_t s_lut565[256];
static bool     s_inited = false;
static bool     s_avg_valid = false;
static uint32_t s_avg_fft_size = 0U;
#define SCOPE_AVG_ALPHA_MED 0.42f

static SCOPE_EXT_BSS scope_spectrum_t s_latest;

static uint16_t pack_rgb565(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t)(((uint16_t)(r & 0xF8U) << 8) |
                      ((uint16_t)(g & 0xFCU) << 3) |
                      ((uint16_t)(b >> 3)));
}

static void build_waterfall_lut(void)
{
    /* Classic SDR palette: deep navy -> blue -> cyan -> green -> yellow -> red -> white */
    static const struct { uint8_t idx; uint8_t r, g, b; } stops[] = {
        {   0,   6,  10,  22 },
        {  48,  10,  32,  96 },
        {  96,   0, 120, 210 },
        { 144,   0, 215, 165 },
        { 188, 220, 235,  30 },
        { 228, 255,  70,  15 },
        { 255, 255, 255, 255 },
    };
    const int n = (int)(sizeof(stops) / sizeof(stops[0]));
    for (int s = 0; s < n - 1; s++) {
        int i0 = stops[s].idx;
        int i1 = stops[s + 1].idx;
        int span = (i1 > i0) ? (i1 - i0) : 1;
        for (int i = i0; i <= i1; i++) {
            float t = (float)(i - i0) / (float)span;
            uint8_t r = (uint8_t)(stops[s].r + t * (stops[s + 1].r - stops[s].r));
            uint8_t g = (uint8_t)(stops[s].g + t * (stops[s + 1].g - stops[s].g));
            uint8_t b = (uint8_t)(stops[s].b + t * (stops[s + 1].b - stops[s].b));
            s_lut565[i] = pack_rgb565(r, g, b);
        }
    }
}

void scope_dsp_init(void)
{
    if (s_inited) return;
#if defined(ESP_PLATFORM)
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutexStatic(&s_lock_buf);
    }
#endif
    for (uint32_t i = 0; i < SCOPE_FFT_MIN_SIZE; i++) {
        s_hann_4k[i] = 0.5f * (1.0f - cosf((2.0f * (float)M_PI * (float)i) / (float)(SCOPE_FFT_MIN_SIZE - 1U)));
    }
#if SCOPE_FFT_MAX_SIZE > SCOPE_FFT_MIN_SIZE
    for (uint32_t i = 0; i < SCOPE_FFT_MAX_SIZE; i++) {
        s_hann_max[i] = 0.5f * (1.0f - cosf((2.0f * (float)M_PI * (float)i) / (float)(SCOPE_FFT_MAX_SIZE - 1U)));
    }
#endif
    for (uint32_t i = 0; i < SCOPE_FFT_MAX_SIZE / 2U; i++) {
        double ang = -2.0 * M_PI * (double)i / (double)SCOPE_FFT_MAX_SIZE;
        s_tw_re[i] = (float)cos(ang);
        s_tw_im[i] = (float)sin(ang);
    }
    for (uint32_t i = 0; i < SCOPE_FFT_MAX_SIZE; i++) {
        s_avg_db[i] = -120.0f;
    }
    build_waterfall_lut();
    memset(&s_latest, 0, sizeof(s_latest));
    s_avg_valid = false;
    s_avg_fft_size = 0U;
    s_inited = true;
}

void scope_dsp_reset_avg(void)
{
    SCOPE_LOCK();
    s_avg_valid = false;
    SCOPE_UNLOCK();
}

/* Portable in-place radix-2 Cooley-Tukey FFT (4096-pt or 16384-pt via precomputed LUT) */
static void fft_radix2(float *re, float *im, uint32_t n)
{
    uint32_t j = 0;
    for (uint32_t i = 1; i < n; i++) {
        uint32_t bit = n >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            float tr = re[i]; re[i] = re[j]; re[j] = tr;
            float ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }

    for (uint32_t len = 2; len <= n; len <<= 1) {
        uint32_t half = len >> 1;
        uint32_t step = SCOPE_FFT_MAX_SIZE / len;
        for (uint32_t i = 0; i < n; i += len) {
            for (uint32_t k = 0; k < half; k++) {
                uint32_t u = i + k;
                uint32_t v = u + half;
                uint32_t tw = k * step;
                float wr = s_tw_re[tw];
                float wi = s_tw_im[tw];
                float vr = re[v] * wr - im[v] * wi;
                float vi = re[v] * wi + im[v] * wr;
                re[v] = re[u] - vr;
                im[v] = im[u] - vi;
                re[u] += vr;
                im[u] += vi;
            }
        }
    }
}

void scope_dsp_process_iq(const uint8_t *iq_u8, size_t byte_len,
                          uint32_t sample_rate_hz, bool live_hw)
{
    if (!iq_u8 || byte_len < (size_t)(SCOPE_FFT_MIN_SIZE * 2U)) return;
    if (!s_inited) scope_dsp_init();

    uint32_t n_fft = SCOPE_FFT_MIN_SIZE;
    const float *hann = s_hann_4k;
#if SCOPE_FFT_MAX_SIZE > SCOPE_FFT_MIN_SIZE
    if (sample_rate_hz >= 1024000U && byte_len >= (size_t)(SCOPE_FFT_MAX_SIZE * 2U)) {
        n_fft = SCOPE_FFT_MAX_SIZE;
        hann  = s_hann_max;
    }
#endif

    /* Remove DC offset & apply Hann window */
    float mean_i = 0.0f;
    float mean_q = 0.0f;
    for (uint32_t k = 0; k < n_fft; k++) {
        mean_i += (float)iq_u8[2U * k] - 127.5f;
        mean_q += (float)iq_u8[2U * k + 1U] - 127.5f;
    }
    mean_i /= (float)n_fft;
    mean_q /= (float)n_fft;

    const float scale = 1.0f / 127.5f;
    for (uint32_t k = 0; k < n_fft; k++) {
        float i_s = ((float)iq_u8[2U * k] - 127.5f - mean_i) * scale;
        float q_s = ((float)iq_u8[2U * k + 1U] - 127.5f - mean_q) * scale;
        float w = hann[k];
        s_fft_re[k] = i_s * w;
        s_fft_im[k] = q_s * w;
    }

    fft_radix2(s_fft_re, s_fft_im, n_fft);

    /* Magnitude -> dBFS with FFT-shift (DC at n_fft / 2) */
    const float norm = 1.0f / ((float)n_fft * 0.5f);
    const float norm2 = norm * norm;
    const uint32_t half = n_fft / 2U;
    const uint32_t mask = n_fft - 1U;

    SCOPE_LOCK();
    if (s_avg_fft_size != n_fft || s_latest.sample_rate_hz != sample_rate_hz) {
        s_avg_valid = false;
        s_avg_fft_size = n_fft;
    }
    const float alpha = SCOPE_AVG_ALPHA_MED;
    for (uint32_t k = 0; k < n_fft; k++) {
        uint32_t src = (k + half) & mask;
        float p = (s_fft_re[src] * s_fft_re[src] + s_fft_im[src] * s_fft_im[src]) * norm2;
        float db = 10.0f * log10f(p + 1e-12f);
        if (!s_avg_valid) {
            s_avg_db[k] = db;
        } else {
            s_avg_db[k] += alpha * (db - s_avg_db[k]);
        }
        s_latest.bins_db[k] = s_avg_db[k];
    }
    /* Suppress residual DC spike at center bin by interpolating neighbors */
    s_latest.bins_db[half] = 0.5f * (s_latest.bins_db[half - 1U] + s_latest.bins_db[half + 1U]);

    s_avg_valid = true;
    s_latest.fft_size = n_fft;
    s_latest.sample_rate_hz = sample_rate_hz;
    s_latest.live_hw = live_hw;
    s_latest.seq++;
    SCOPE_UNLOCK();
}

bool scope_dsp_get_snapshot(scope_spectrum_t *out, uint32_t *last_seq)
{
    if (!out || !last_seq) return false;
    bool updated = false;
    SCOPE_LOCK();
    if (s_latest.seq != *last_seq && s_latest.sample_rate_hz > 0U && s_latest.fft_size > 0U) {
        uint32_t n = (s_latest.fft_size <= SCOPE_FFT_MAX_SIZE) ? s_latest.fft_size : SCOPE_FFT_MAX_SIZE;
        memcpy(out->bins_db, s_latest.bins_db, (size_t)n * sizeof(float));
        out->fft_size       = n;
        out->sample_rate_hz = s_latest.sample_rate_hz;
        out->seq            = s_latest.seq;
        out->live_hw        = s_latest.live_hw;
        *last_seq = s_latest.seq;
        updated = true;
    }
    SCOPE_UNLOCK();
    return updated;
}

void scope_dsp_map_to_display(const scope_spectrum_t *spec,
                              uint32_t vfo_hz,
                              int32_t if_offset_hz,
                              uint32_t disp_min_hz,
                              uint32_t disp_max_hz,
                              bool invert_spectrum,
                              float floor_db,
                              float span_db,
                              uint8_t out_level[SCOPE_DISP_W],
                              uint8_t out_valid[SCOPE_DISP_W])
{
    if (!spec || !out_level || !out_valid || disp_max_hz <= disp_min_hz || spec->sample_rate_hz == 0U) {
        if (out_level) memset(out_level, 0, SCOPE_DISP_W);
        if (out_valid) memset(out_valid, 0, SCOPE_DISP_W);
        return;
    }

    uint32_t n_fft = spec->fft_size;
    if (n_fft < SCOPE_FFT_MIN_SIZE) n_fft = SCOPE_FFT_MIN_SIZE;
    if (n_fft > SCOPE_FFT_MAX_SIZE) n_fft = SCOPE_FFT_MAX_SIZE;

    if (span_db < 20.0f) span_db = 20.0f;
    double fs = (double)spec->sample_rate_hz;
    double half_fs = fs * 0.5;
    double d_min = (double)disp_min_hz;
    double d_span = (double)(disp_max_hz - disp_min_hz);
    double inv_span_db = 255.0 / (double)span_db;

    for (uint32_t x = 0; x < SCOPE_DISP_W; x++) {
        double f_lo = d_min + ((double)x / (double)SCOPE_DISP_W) * d_span;
        double f_hi = d_min + ((double)(x + 1U) / (double)SCOPE_DISP_W) * d_span;
        double f_mid = 0.5 * (f_lo + f_hi);
        double vfo_eff = (double)vfo_hz + (double)if_offset_hz;
        double df = f_mid - vfo_eff;

        if (fabs(df) > half_fs * 0.98) {
            out_level[x] = 0;
            out_valid[x] = 0;
            continue;
        }

        double df0 = (invert_spectrum ? -(f_hi - vfo_eff) : (f_lo - vfo_eff));
        double df1 = (invert_spectrum ? -(f_lo - vfo_eff) : (f_hi - vfo_eff));

        double bf0 = ((df0 + half_fs) / fs) * (double)n_fft;
        double bf1 = ((df1 + half_fs) / fs) * (double)n_fft;
        if (bf0 > bf1) { double t = bf0; bf0 = bf1; bf1 = t; }

        float peak_db;
        if ((bf1 - bf0) < 1.0) {
            /* Zoomed in (< 1 FFT bin per pixel): smooth linear interpolation */
            double bf_mid = 0.5 * (bf0 + bf1) - 0.5;
            if (bf_mid < 0.0) bf_mid = 0.0;
            if (bf_mid > (double)(n_fft - 1U)) bf_mid = (double)(n_fft - 1U);
            int i0 = (int)floor(bf_mid);
            int i1 = (i0 + 1 < (int)n_fft) ? (i0 + 1) : i0;
            float frac = (float)(bf_mid - (double)i0);
            peak_db = spec->bins_db[i0] + frac * (spec->bins_db[i1] - spec->bins_db[i0]);
        } else {
            /* Zoomed out (>= 1 FFT bin per pixel): peak-hold so narrow carriers stay visible */
            int b0 = (int)floor(bf0);
            int b1 = (int)floor(bf1);
            if (b0 < 0) b0 = 0;
            if (b1 >= (int)n_fft) b1 = (int)n_fft - 1;
            peak_db = spec->bins_db[b0];
            for (int b = b0 + 1; b <= b1; b++) {
                if (spec->bins_db[b] > peak_db) peak_db = spec->bins_db[b];
            }
        }

        double norm = (peak_db - floor_db) * inv_span_db;
        if (norm < 0.0) norm = 0.0;
        if (norm > 255.0) norm = 255.0;
        out_level[x] = (uint8_t)(norm + 0.5);
        out_valid[x] = 1;
    }
}

uint16_t scope_dsp_color_rgb565(uint8_t level)
{
    if (!s_inited) scope_dsp_init();
    return s_lut565[level];
}
