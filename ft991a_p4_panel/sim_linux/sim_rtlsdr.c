#define _DEFAULT_SOURCE
#include "sim_rtlsdr.h"
#include "scope_dsp.h"

#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#ifdef HAVE_LIBRTLSDR
#include <rtl-sdr.h>
#define RTLSDR_FFT_MIN_MS 30U /* ~33 Hz max FFT rate to bound CPU at 2.4 Msps */
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static struct {
    volatile bool active;
    volatile bool live_hw;
    uint32_t      if_hz;
    uint32_t      sample_rate_hz;
    int16_t       gain_db10;
    int16_t       ppm;
    uint32_t      last_sim_ms;
    float         sim_phase;
#ifdef HAVE_LIBRTLSDR
    pthread_mutex_t lock;
    pthread_cond_t  cond;
    pthread_t       worker;
    bool            worker_started;
    bool            quit;
    bool            cfg_dirty;
    bool            req_active;
    uint32_t        req_if_hz;
    uint32_t        req_rate_hz;
    int16_t         req_gain_db10;
    int16_t         req_ppm;
    bool            hw_open_failed;
    volatile bool   hw_busy;
    volatile bool   cancel_req;
    uint32_t        stream_rate_hz;
    uint32_t        last_fft_ms;
    rtlsdr_dev_t   *active_dev;
#endif
} s_sdr;

#ifdef HAVE_LIBRTLSDR
static uint32_t rtlsdr_now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L));
}

static void rtlsdr_rx_cb(unsigned char *buf, uint32_t len, void *ctx)
{
    if (s_sdr.cancel_req || !s_sdr.active) {
        if (ctx) {
            rtlsdr_cancel_async((rtlsdr_dev_t *)ctx);
        }
        return;
    }
    if (!buf || len < SCOPE_FFT_MIN_SIZE * 2U) return;
    uint32_t now_ms = rtlsdr_now_ms();
    if (s_sdr.last_fft_ms != 0U && (now_ms - s_sdr.last_fft_ms) < RTLSDR_FFT_MIN_MS) {
        return;
    }
    s_sdr.last_fft_ms = (now_ms == 0U) ? 1U : now_ms;
    scope_dsp_process_iq(buf, len, s_sdr.stream_rate_hz, true);
}

static void *rtlsdr_worker_fn(void *arg)
{
    (void)arg;
    rtlsdr_dev_t *dev = NULL;
    uint32_t cur_if = 0;
    uint32_t cur_rate = 0;
    int16_t  cur_gain = 0;
    int16_t  cur_ppm = 0;

    for (;;) {
        pthread_mutex_lock(&s_sdr.lock);
        while (!s_sdr.quit &&
               dev == NULL &&
               (!s_sdr.req_active || (s_sdr.hw_open_failed && !s_sdr.cfg_dirty))) {
            pthread_cond_wait(&s_sdr.cond, &s_sdr.lock);
        }
        bool     quit     = s_sdr.quit;
        bool     want_act = s_sdr.req_active;
        uint32_t w_if     = s_sdr.req_if_hz;
        uint32_t w_rt     = s_sdr.req_rate_hz;
        int16_t  w_gn     = s_sdr.req_gain_db10;
        int16_t  w_ppm    = s_sdr.req_ppm;
        s_sdr.cfg_dirty   = false;
        s_sdr.cancel_req  = false;
        if (!quit && want_act) {
            s_sdr.hw_busy = true;
        }
        pthread_mutex_unlock(&s_sdr.lock);

        if (quit || !want_act) {
            if (dev) {
                rtlsdr_close(dev);
                dev = NULL;
            }
            pthread_mutex_lock(&s_sdr.lock);
            s_sdr.live_hw = false;
            s_sdr.hw_busy = false;
            pthread_mutex_unlock(&s_sdr.lock);
            if (quit) break;
            continue;
        }

        bool need_open = (dev == NULL);
        if (need_open) {
            scope_dsp_reset_avg();
            if (rtlsdr_get_device_count() == 0) {
                printf("[RTL-SDR] No dongle found - using synthetic RF test generator\n");
                fflush(stdout);
                pthread_mutex_lock(&s_sdr.lock);
                s_sdr.hw_open_failed = true;
                s_sdr.live_hw = false;
                s_sdr.hw_busy = false;
                pthread_mutex_unlock(&s_sdr.lock);
                continue;
            }
            if (rtlsdr_open(&dev, 0) != 0 || !dev) {
                printf("[RTL-SDR] Failed to open device 0 - using synthetic RF\n");
                fflush(stdout);
                dev = NULL;
                pthread_mutex_lock(&s_sdr.lock);
                s_sdr.hw_open_failed = true;
                s_sdr.live_hw = false;
                s_sdr.hw_busy = false;
                pthread_mutex_unlock(&s_sdr.lock);
                continue;
            }

            rtlsdr_set_sample_rate(dev, w_rt);
            rtlsdr_set_center_freq(dev, w_if);
            if (w_ppm != 0) {
                rtlsdr_set_freq_correction(dev, w_ppm);
            }
            if (w_gn <= 0) {
                rtlsdr_set_tuner_gain_mode(dev, 0); /* Auto */
            } else {
                rtlsdr_set_tuner_gain_mode(dev, 1); /* Manual */
                rtlsdr_set_tuner_gain(dev, w_gn);
            }
            rtlsdr_reset_buffer(dev);
            cur_if   = w_if;
            cur_rate = w_rt;
            cur_gain = w_gn;
            cur_ppm  = w_ppm;
            printf("[RTL-SDR] LIVE: IF=%lu Hz Fs=%lu Hz Gain=%d.%d dB PPM=%d\n",
                   (unsigned long)cur_if, (unsigned long)cur_rate,
                   cur_gain / 10, abs(cur_gain % 10), cur_ppm);
            fflush(stdout);
        } else {
            if (cur_rate != w_rt) {
                rtlsdr_set_sample_rate(dev, w_rt);
                rtlsdr_reset_buffer(dev);
                scope_dsp_reset_avg();
                cur_rate = w_rt;
                printf("[RTL-SDR] Rate -> %lu Hz\n", (unsigned long)cur_rate);
                fflush(stdout);
            }
            if (cur_if != w_if) {
                rtlsdr_set_center_freq(dev, w_if);
                cur_if = w_if;
            }
            if (cur_ppm != w_ppm) {
                rtlsdr_set_freq_correction(dev, w_ppm);
                cur_ppm = w_ppm;
            }
            if (cur_gain != w_gn) {
                if (w_gn <= 0) {
                    rtlsdr_set_tuner_gain_mode(dev, 0);
                } else {
                    rtlsdr_set_tuner_gain_mode(dev, 1);
                    rtlsdr_set_tuner_gain(dev, w_gn);
                }
                cur_gain = w_gn;
            }
        }

        pthread_mutex_lock(&s_sdr.lock);
        if (s_sdr.quit || !s_sdr.req_active || s_sdr.cfg_dirty) {
            pthread_mutex_unlock(&s_sdr.lock);
            continue;
        }
        s_sdr.hw_open_failed = false;
        s_sdr.live_hw        = true;
        s_sdr.stream_rate_hz = cur_rate;
        s_sdr.last_fft_ms    = 0U;
        s_sdr.active_dev     = dev;
        pthread_mutex_unlock(&s_sdr.lock);

        /* 32768 B (16384 I/Q) @ >=1.024 Msps for 16K FFT; 16384 B (8192 I/Q) @ 300 ksps */
        uint32_t async_buf_len = (cur_rate >= 1024000U)
                                     ? (uint32_t)(SCOPE_FFT_MAX_SIZE * 2U)
                                     : (uint32_t)(SCOPE_FFT_MIN_SIZE * 4U);
        int rc = rtlsdr_read_async(dev, rtlsdr_rx_cb, dev, 4, async_buf_len);

        pthread_mutex_lock(&s_sdr.lock);
        s_sdr.active_dev = NULL;
        bool unexpected = (rc != 0 && !s_sdr.quit && s_sdr.req_active && !s_sdr.cfg_dirty);
        if (unexpected) {
            s_sdr.live_hw        = false;
            s_sdr.hw_busy        = false;
            s_sdr.hw_open_failed = true;
        }
        pthread_mutex_unlock(&s_sdr.lock);

        if (unexpected) {
            rtlsdr_close(dev);
            dev = NULL;
        }
    }

    return NULL;
}
#endif

void sim_rtlsdr_init(void)
{
    memset(&s_sdr, 0, sizeof(s_sdr));
    s_sdr.if_hz = 69450000U;
    s_sdr.sample_rate_hz = 1024000U;
    s_sdr.gain_db10 = 280;
    scope_dsp_init();
#ifdef HAVE_LIBRTLSDR
    pthread_mutex_init(&s_sdr.lock, NULL);
    pthread_cond_init(&s_sdr.cond, NULL);
    s_sdr.req_if_hz     = s_sdr.if_hz;
    s_sdr.req_rate_hz   = s_sdr.sample_rate_hz;
    s_sdr.req_gain_db10 = s_sdr.gain_db10;
    s_sdr.req_ppm       = s_sdr.ppm;
    if (pthread_create(&s_sdr.worker, NULL, rtlsdr_worker_fn, NULL) == 0) {
        s_sdr.worker_started = true;
    }
#endif
}

void sim_rtlsdr_shutdown(void)
{
    s_sdr.active = false;
#ifdef HAVE_LIBRTLSDR
    if (s_sdr.worker_started) {
        pthread_mutex_lock(&s_sdr.lock);
        s_sdr.quit       = true;
        s_sdr.req_active = false;
        s_sdr.cfg_dirty  = true;
        s_sdr.cancel_req = true;
        if (s_sdr.active_dev) {
            rtlsdr_cancel_async(s_sdr.active_dev);
        }
        pthread_cond_signal(&s_sdr.cond);
        pthread_mutex_unlock(&s_sdr.lock);

        pthread_join(s_sdr.worker, NULL);
        s_sdr.worker_started = false;
    }
    s_sdr.live_hw = false;
    s_sdr.hw_busy = false;
#endif
}

void sim_rtlsdr_configure(bool active, uint32_t if_hz, uint32_t sample_rate_hz,
                          int16_t gain_db10, int16_t ppm)
{
    if (sample_rate_hz < 225000U) sample_rate_hz = 250000U;
    if (sample_rate_hz > 2560000U) sample_rate_hz = 2400000U;
    if (if_hz < 1000000U) if_hz = 69450000U;

    s_sdr.active         = active;
    s_sdr.if_hz          = if_hz;
    s_sdr.sample_rate_hz = sample_rate_hz;
    s_sdr.gain_db10      = gain_db10;
    s_sdr.ppm            = ppm;

#ifdef HAVE_LIBRTLSDR
    if (!s_sdr.worker_started) return;

    pthread_mutex_lock(&s_sdr.lock);
    bool changed = (s_sdr.req_active != active) ||
                   (s_sdr.req_if_hz != if_hz) ||
                   (s_sdr.req_rate_hz != sample_rate_hz) ||
                   (s_sdr.req_gain_db10 != gain_db10) ||
                   (s_sdr.req_ppm != ppm);

    if (!changed && (!active || s_sdr.live_hw || s_sdr.hw_busy)) {
        pthread_mutex_unlock(&s_sdr.lock);
        return;
    }

    s_sdr.req_active    = active;
    s_sdr.req_if_hz     = if_hz;
    s_sdr.req_rate_hz   = sample_rate_hz;
    s_sdr.req_gain_db10 = gain_db10;
    s_sdr.req_ppm       = ppm;
    s_sdr.cfg_dirty     = true;
    if (active) {
        s_sdr.hw_open_failed = false;
    }
    if (s_sdr.active_dev) {
        s_sdr.cancel_req = true;
        rtlsdr_cancel_async(s_sdr.active_dev);
    }
    pthread_cond_signal(&s_sdr.cond);
    pthread_mutex_unlock(&s_sdr.lock);
#endif
}

void sim_rtlsdr_poll(uint32_t now_ms, uint32_t vfo_hz)
{
    if (!s_sdr.active || s_sdr.live_hw) return;
#ifdef HAVE_LIBRTLSDR
    if (s_sdr.hw_busy) return;
#endif
    if ((now_ms - s_sdr.last_sim_ms) < 20U) return; /* 50 FPS synthetic RF */
    s_sdr.last_sim_ms = now_ms;

    static uint8_t iq[SCOPE_FFT_MAX_SIZE * 2U];
    static uint32_t rng = 0x12345678U;
    uint32_t n_pts = (s_sdr.sample_rate_hz >= 1024000U) ? SCOPE_FFT_MAX_SIZE : SCOPE_FFT_MIN_SIZE;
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

    for (uint32_t k = 0; k < n_pts; k++) {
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
    scope_dsp_process_iq(iq, (size_t)n_pts * 2U, s_sdr.sample_rate_hz, false);
}

bool sim_rtlsdr_is_live_hw(void)
{
    return s_sdr.live_hw;
}

bool sim_rtlsdr_is_present(void)
{
    if (s_sdr.live_hw) return true;
#ifdef HAVE_LIBRTLSDR
    if (s_sdr.hw_busy) return true;
    return (rtlsdr_get_device_count() > 0);
#else
    return false;
#endif
}
