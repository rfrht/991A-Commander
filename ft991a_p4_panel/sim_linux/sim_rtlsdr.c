#define _DEFAULT_SOURCE
#include "sim_rtlsdr.h"
#include "scope_dsp.h"

#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#ifdef HAVE_LIBRTLSDR
#include <rtl-sdr.h>
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static struct {
    bool     active;
    bool     live_hw;
    uint32_t if_hz;
    uint32_t sample_rate_hz;
    int16_t  gain_db10;
    int16_t  ppm;
    uint32_t last_sim_ms;
    float    sim_phase;
#ifdef HAVE_LIBRTLSDR
    rtlsdr_dev_t *dev;
    pthread_t     thr;
    bool          thr_running;
#endif
} s_sdr;

#ifdef HAVE_LIBRTLSDR
static void rtlsdr_rx_cb(unsigned char *buf, uint32_t len, void *ctx)
{
    (void)ctx;
    if (!s_sdr.active || !buf || len < SCOPE_FFT_SIZE * 2U) return;
    scope_dsp_process_iq(buf, len, s_sdr.sample_rate_hz, true);
}

static void *rtlsdr_thread_fn(void *arg)
{
    (void)arg;
    /* 16384 bytes = 8192 I/Q samples (~8ms at 1.024 Msps, ~32ms at 250 ksps) */
    rtlsdr_read_async(s_sdr.dev, rtlsdr_rx_cb, NULL, 4, 16384);
    return NULL;
}

static void rtlsdr_stop_hw(void)
{
    if (s_sdr.dev) {
        if (s_sdr.thr_running) {
            rtlsdr_cancel_async(s_sdr.dev);
            pthread_join(s_sdr.thr, NULL);
            s_sdr.thr_running = false;
        }
        rtlsdr_close(s_sdr.dev);
        s_sdr.dev = NULL;
    }
    s_sdr.live_hw = false;
}

static bool rtlsdr_start_hw(void)
{
    rtlsdr_stop_hw();
    if (rtlsdr_get_device_count() == 0) {
        printf("[RTL-SDR] No dongle found - using synthetic RF test generator\n");
        fflush(stdout);
        return false;
    }
    if (rtlsdr_open(&s_sdr.dev, 0) != 0 || !s_sdr.dev) {
        printf("[RTL-SDR] Failed to open device 0 - using synthetic RF\n");
        fflush(stdout);
        s_sdr.dev = NULL;
        return false;
    }

    rtlsdr_set_sample_rate(s_sdr.dev, s_sdr.sample_rate_hz);
    rtlsdr_set_center_freq(s_sdr.dev, s_sdr.if_hz);
    if (s_sdr.ppm != 0) {
        rtlsdr_set_freq_correction(s_sdr.dev, s_sdr.ppm);
    }
    if (s_sdr.gain_db10 <= 0) {
        rtlsdr_set_tuner_gain_mode(s_sdr.dev, 0); /* Auto */
    } else {
        rtlsdr_set_tuner_gain_mode(s_sdr.dev, 1); /* Manual */
        rtlsdr_set_tuner_gain(s_sdr.dev, s_sdr.gain_db10);
    }
    rtlsdr_reset_buffer(s_sdr.dev);

    if (pthread_create(&s_sdr.thr, NULL, rtlsdr_thread_fn, NULL) != 0) {
        rtlsdr_close(s_sdr.dev);
        s_sdr.dev = NULL;
        return false;
    }
    s_sdr.thr_running = true;
    s_sdr.live_hw = true;
    printf("[RTL-SDR] LIVE: IF=%lu Hz Fs=%lu Hz Gain=%d.%d dB PPM=%d\n",
           (unsigned long)s_sdr.if_hz, (unsigned long)s_sdr.sample_rate_hz,
           s_sdr.gain_db10 / 10, abs(s_sdr.gain_db10 % 10), s_sdr.ppm);
    fflush(stdout);
    return true;
}
#endif

void sim_rtlsdr_init(void)
{
    memset(&s_sdr, 0, sizeof(s_sdr));
    s_sdr.if_hz = 69450000U;
    s_sdr.sample_rate_hz = 1024000U;
    s_sdr.gain_db10 = 280;
    scope_dsp_init();
}

void sim_rtlsdr_shutdown(void)
{
    s_sdr.active = false;
#ifdef HAVE_LIBRTLSDR
    rtlsdr_stop_hw();
#endif
}

void sim_rtlsdr_configure(bool active, uint32_t if_hz, uint32_t sample_rate_hz,
                          int16_t gain_db10, int16_t ppm)
{
    if (sample_rate_hz < 225000U) sample_rate_hz = 250000U;
    if (if_hz < 1000000U) if_hz = 69450000U;

    bool need_reopen = (active && !s_sdr.active) ||
                       (active && s_sdr.sample_rate_hz != sample_rate_hz);
    bool params_changed = (s_sdr.if_hz != if_hz) ||
                          (s_sdr.gain_db10 != gain_db10) ||
                          (s_sdr.ppm != ppm);

    s_sdr.active = active;
    s_sdr.if_hz = if_hz;
    s_sdr.sample_rate_hz = sample_rate_hz;
    s_sdr.gain_db10 = gain_db10;
    s_sdr.ppm = ppm;

    if (!active) {
#ifdef HAVE_LIBRTLSDR
        rtlsdr_stop_hw();
#endif
        return;
    }

#ifdef HAVE_LIBRTLSDR
    if (need_reopen || !s_sdr.live_hw) {
        scope_dsp_reset_avg();
        rtlsdr_start_hw();
    } else if (params_changed && s_sdr.dev) {
        rtlsdr_set_center_freq(s_sdr.dev, s_sdr.if_hz);
        if (s_sdr.ppm != 0) rtlsdr_set_freq_correction(s_sdr.dev, s_sdr.ppm);
        if (s_sdr.gain_db10 <= 0) {
            rtlsdr_set_tuner_gain_mode(s_sdr.dev, 0);
        } else {
            rtlsdr_set_tuner_gain_mode(s_sdr.dev, 1);
            rtlsdr_set_tuner_gain(s_sdr.dev, s_sdr.gain_db10);
        }
    }
#else
    (void)need_reopen;
    (void)params_changed;
#endif
}

void sim_rtlsdr_poll(uint32_t now_ms, uint32_t vfo_hz)
{
    if (!s_sdr.active || s_sdr.live_hw) return;
    if ((now_ms - s_sdr.last_sim_ms) < 20U) return; /* 50 FPS synthetic RF */
    s_sdr.last_sim_ms = now_ms;

    static uint8_t iq[SCOPE_FFT_SIZE * 2U];
    static uint32_t rng = 0x12345678U;
    double fs = (double)s_sdr.sample_rate_hz;

    /* Fixed-RF synthetic beacons so spinning the VFO glides them across the IF properly */
    static const struct { uint32_t freq_hz; float amp; } beacons[] = {
        { 14074000U, 26.0f }, /* 20m FT8 */
        { 14195000U, 18.0f }, /* 20m DX */
        { 14230000U, 22.0f }, /* 20m SSTV */
        {  7074000U, 28.0f }, /* 40m FT8 */
        {  7135000U, 20.0f }, /* 40m SSB */
        { 28400000U, 24.0f }, /* 10m SSB */
        { 28490000U, 16.0f }, /* 10m DX */
    };
    const int n_b = (int)(sizeof(beacons) / sizeof(beacons[0]));
    float t_sec = (float)now_ms * 0.001f;

    for (uint32_t k = 0; k < SCOPE_FFT_SIZE; k++) {
        rng = rng * 1664525U + 1013904223U;
        float ni = ((float)((int32_t)(rng >> 16) & 0xFF) - 127.5f) * 0.03f;
        rng = rng * 1664525U + 1013904223U;
        float nq = ((float)((int32_t)(rng >> 16) & 0xFF) - 127.5f) * 0.03f;

        float si = ni;
        float sq = nq;
        for (int b = 0; b < n_b; b++) {
            double df = (double)beacons[b].freq_hz - (double)vfo_hz;
            if (fabs(df) < fs * 0.48) {
                float mod = 0.7f + 0.3f * sinf(t_sec * (2.0f + (float)b));
                float ph = (float)(2.0 * M_PI * df * ((double)k / fs)) + s_sdr.sim_phase;
                si += beacons[b].amp * mod * cosf(ph);
                sq += beacons[b].amp * mod * sinf(ph);
            }
        }
        int vi = (int)(127.5f + si);
        int vq = (int)(127.5f + sq);
        if (vi < 0) vi = 0; else if (vi > 255) vi = 255;
        if (vq < 0) vq = 0; else if (vq > 255) vq = 255;
        iq[2U * k]      = (uint8_t)vi;
        iq[2U * k + 1U] = (uint8_t)vq;
    }
    s_sdr.sim_phase += 0.37f;
    scope_dsp_process_iq(iq, sizeof(iq), s_sdr.sample_rate_hz, false);
}

bool sim_rtlsdr_is_live_hw(void)
{
    return s_sdr.live_hw;
}

bool sim_rtlsdr_is_present(void)
{
    if (s_sdr.live_hw) return true;
#ifdef HAVE_LIBRTLSDR
    return (rtlsdr_get_device_count() > 0);
#else
    return false;
#endif
}

