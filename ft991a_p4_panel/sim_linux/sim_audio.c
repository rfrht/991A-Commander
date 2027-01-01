#define _DEFAULT_SOURCE
#include "sim_audio.h"
#include "audio_bridge.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static bool s_active = false;
static bool s_enabled = false;
static remote_role_t s_role = REMOTE_ROLE_LOCAL;

static uint16_t desired_period_frames(void)
{
#ifdef HEADLESS_ONLY
    uint32_t def = 960U; /* 20 ms @ 48 kHz (exact 3:1 multiple for 16 kHz remote link) */
#else
    uint32_t def = 240U; /* 5 ms @ 48 kHz for low-latency desktop LOCAL/CLIENT */
#endif
    const char *env = getenv("FT991A_AUDIO_SAMPLES");
    if (env && env[0] != '\0') {
        unsigned long v = strtoul(env, NULL, 10);
        if (v >= 240UL && v <= 2400UL) {
            def = (uint32_t)v;
        }
    }
    /* Keep divisible by 3 so 48 kHz <-> 16 kHz decimation aligns cleanly */
    def = (def / 3U) * 3U;
    if (def < 240U) def = 240U;
    return (uint16_t)def;
}

#if defined(HEADLESS_ONLY) && defined(HAVE_ALSA)

#include <alsa/asoundlib.h>
#include <fcntl.h>
#include <pthread.h>
#include <time.h>

#define ALSA_PERIODS_COUNT 4U /* 4 x 20 ms = 80 ms hardware ring buffer */
#define ALSA_MAX_PERIOD    2400U

static snd_pcm_t        *s_cap_pcm = NULL;
static snd_pcm_t        *s_play_pcm = NULL;
static pthread_t         s_cap_thr;
static pthread_t         s_play_thr;
static bool              s_cap_thr_ok = false;
static bool              s_play_thr_ok = false;
static volatile bool     s_stop = false;
static volatile bool     s_hw_fault = false;
static snd_pcm_uframes_t s_cap_period = 960U;
static snd_pcm_uframes_t s_play_period = 960U;
static int               s_wake_pipe[2] = { -1, -1 };

static void alsa_wake_pipe_open(void)
{
    if (s_wake_pipe[0] >= 0) return;
    if (pipe(s_wake_pipe) != 0) {
        s_wake_pipe[0] = -1;
        s_wake_pipe[1] = -1;
        return;
    }
    for (int i = 0; i < 2; i++) {
        int fl = fcntl(s_wake_pipe[i], F_GETFL, 0);
        if (fl >= 0) (void)fcntl(s_wake_pipe[i], F_SETFL, fl | O_NONBLOCK);
        int fdfl = fcntl(s_wake_pipe[i], F_GETFD, 0);
        if (fdfl >= 0) (void)fcntl(s_wake_pipe[i], F_SETFD, fdfl | FD_CLOEXEC);
    }
}

static void alsa_wake_pipe_close(void)
{
    if (s_wake_pipe[0] >= 0) { close(s_wake_pipe[0]); s_wake_pipe[0] = -1; }
    if (s_wake_pipe[1] >= 0) { close(s_wake_pipe[1]); s_wake_pipe[1] = -1; }
}

static uint32_t alsa_now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L));
}

static bool alsa_find_rig_device(char *out_name, size_t out_sz)
{
    const char *env_dev = getenv("FT991A_AUDIO_DEV");
    if (env_dev && env_dev[0] != '\0') {
        snprintf(out_name, out_sz, "%s", env_dev);
        return true;
    }

    FILE *fp = fopen("/proc/asound/cards", "r");
    if (!fp) {
        out_name[0] = '\0';
        return false;
    }

    int primary_card = -1;
    int fallback_card = -1;
    char line[256];
    while (fgets(line, sizeof(line), fp) != NULL) {
        char *endp = NULL;
        const char *p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (*p < '0' || *p > '9') continue;
        long idx = strtol(p, &endp, 10);
        if (endp == p || idx < 0 || idx > 64) continue;
        if (strstr(line, "USB Audio CODEC") || strstr(line, "PCM2903")) {
            primary_card = (int)idx;
            break;
        }
        if (fallback_card < 0 && strstr(line, "CODEC")) {
            fallback_card = (int)idx;
        }
    }
    fclose(fp);

    int card = (primary_card >= 0) ? primary_card : fallback_card;
    if (card >= 0) {
        snprintf(out_name, out_sz, "plughw:%d,0", card);
        return true;
    }

    out_name[0] = '\0';
    return false;
}

static void alsa_log_cards(void)
{
    FILE *fp = fopen("/proc/asound/cards", "r");
    if (!fp) return;
    printf("[AUDIO] Available ALSA cards (/proc/asound/cards):\n");
    char line[256];
    while (fgets(line, sizeof(line), fp) != NULL) {
        printf("[AUDIO]   %s", line);
    }
    fclose(fp);
}

static snd_pcm_t *alsa_open_pcm(const char *dev, snd_pcm_stream_t stream,
                                snd_pcm_uframes_t want_period,
                                snd_pcm_uframes_t *out_period,
                                snd_pcm_uframes_t *out_buf)
{
    snd_pcm_t *pcm = NULL;
    int err = snd_pcm_open(&pcm, dev, stream, 0);
    if (err < 0) {
        printf("[AUDIO] ALSA open %s (%s) failed: %s\n",
               (stream == SND_PCM_STREAM_CAPTURE) ? "capture" : "playback",
               dev, snd_strerror(err));
        return NULL;
    }

    snd_pcm_hw_params_t *hw = NULL;
    snd_pcm_hw_params_malloc(&hw);
    if (!hw) {
        snd_pcm_close(pcm);
        return NULL;
    }

    unsigned int rate = AUDIO_BRIDGE_RATE_HZ;
    snd_pcm_uframes_t period = want_period;
    snd_pcm_uframes_t buf_sz = want_period * ALSA_PERIODS_COUNT;

    if ((err = snd_pcm_hw_params_any(pcm, hw)) < 0 ||
        (err = snd_pcm_hw_params_set_access(pcm, hw, SND_PCM_ACCESS_RW_INTERLEAVED)) < 0 ||
        (err = snd_pcm_hw_params_set_format(pcm, hw, SND_PCM_FORMAT_S16_LE)) < 0 ||
        (err = snd_pcm_hw_params_set_channels(pcm, hw, AUDIO_BRIDGE_CHANNELS)) < 0 ||
        (err = snd_pcm_hw_params_set_rate_near(pcm, hw, &rate, NULL)) < 0 ||
        (err = snd_pcm_hw_params_set_period_size_near(pcm, hw, &period, NULL)) < 0 ||
        (err = snd_pcm_hw_params_set_buffer_size_near(pcm, hw, &buf_sz)) < 0 ||
        (err = snd_pcm_hw_params(pcm, hw)) < 0) {
        printf("[AUDIO] ALSA hw_params %s (%s) failed: %s\n",
               (stream == SND_PCM_STREAM_CAPTURE) ? "capture" : "playback",
               dev, snd_strerror(err));
        snd_pcm_hw_params_free(hw);
        snd_pcm_close(pcm);
        return NULL;
    }
    snd_pcm_hw_params_free(hw);

    if (period == 0U || period > ALSA_MAX_PERIOD) {
        period = want_period;
    }

    if (stream == SND_PCM_STREAM_PLAYBACK) {
        snd_pcm_sw_params_t *sw = NULL;
        snd_pcm_sw_params_malloc(&sw);
        if (sw) {
            if (snd_pcm_sw_params_current(pcm, sw) == 0) {
                snd_pcm_uframes_t start_th = period * 2U;
                if (start_th > buf_sz) start_th = buf_sz;
                (void)snd_pcm_sw_params_set_start_threshold(pcm, sw, start_th);
                (void)snd_pcm_sw_params_set_avail_min(pcm, sw, period);
                (void)snd_pcm_sw_params(pcm, sw);
            }
            snd_pcm_sw_params_free(sw);
        }
    }

    if ((err = snd_pcm_prepare(pcm)) < 0) {
        printf("[AUDIO] ALSA prepare %s failed: %s\n",
               (stream == SND_PCM_STREAM_CAPTURE) ? "capture" : "playback",
               snd_strerror(err));
        snd_pcm_close(pcm);
        return NULL;
    }

    if (out_period) *out_period = period;
    if (out_buf)    *out_buf    = buf_sz;
    return pcm;
}

static bool alsa_is_fatal_err(int err)
{
    return (err == -ENODEV || err == -EIO || err == -EBADFD || err == -ENXIO);
}

static void *alsa_cap_thread(void *arg)
{
    (void)arg;
    int16_t buf[ALSA_MAX_PERIOD * AUDIO_BRIDGE_CHANNELS];
    snd_pcm_uframes_t period = s_cap_period;
    if (period == 0U || period > ALSA_MAX_PERIOD) period = 960U;

    uint32_t last_xrun_log_ms = 0;
    uint32_t xrun_cnt = 0;

    (void)snd_pcm_start(s_cap_pcm);

    while (!s_stop) {
        int w = snd_pcm_wait(s_cap_pcm, 50);
        if (s_stop) break;
        if (w == 0) continue;
        if (w < 0) {
            if (alsa_is_fatal_err(w)) {
                printf("[AUDIO] ALSA capture device lost: %s\n", snd_strerror(w));
                fflush(stdout);
                s_hw_fault = true;
                break;
            }
            if (snd_pcm_recover(s_cap_pcm, w, 1) < 0) {
                s_hw_fault = true;
                break;
            }
            (void)snd_pcm_start(s_cap_pcm);
            continue;
        }

        snd_pcm_sframes_t n = snd_pcm_readi(s_cap_pcm, buf, period);
        if (n > 0) {
            audio_bridge_rx_push(buf, (size_t)n);
            if (s_wake_pipe[1] >= 0) {
                uint8_t b = 1U;
                ssize_t wr = write(s_wake_pipe[1], &b, 1U);
                (void)wr;
            }
        } else if (n == -EPIPE || n == -ESTRPIPE || n == -EINTR) {
            if (n == -EPIPE) {
                xrun_cnt++;
                uint32_t now_ms = alsa_now_ms();
                if (last_xrun_log_ms == 0U || (now_ms - last_xrun_log_ms) >= 5000U) {
                    last_xrun_log_ms = now_ms;
                    printf("[AUDIO] ALSA capture overrun recovered (count=%lu)\n",
                           (unsigned long)xrun_cnt);
                    fflush(stdout);
                }
            }
            if (snd_pcm_recover(s_cap_pcm, (int)n, 1) < 0) {
                s_hw_fault = true;
                break;
            }
            (void)snd_pcm_start(s_cap_pcm);
        } else if (n < 0 && alsa_is_fatal_err((int)n)) {
            printf("[AUDIO] ALSA capture disconnected: %s\n", snd_strerror((int)n));
            fflush(stdout);
            s_hw_fault = true;
            break;
        }
    }
    return NULL;
}

static void *alsa_play_thread(void *arg)
{
    (void)arg;
    int16_t buf[ALSA_MAX_PERIOD * AUDIO_BRIDGE_CHANNELS];
    snd_pcm_uframes_t period = s_play_period;
    if (period == 0U || period > ALSA_MAX_PERIOD) period = 960U;

    uint32_t last_xrun_log_ms = 0;
    uint32_t xrun_cnt = 0;

    /* Pre-fill 2 silent periods to satisfy start_threshold cleanly */
    memset(buf, 0, (size_t)period * AUDIO_BRIDGE_CHANNELS * sizeof(int16_t));
    for (int i = 0; i < 2 && !s_stop; i++) {
        (void)snd_pcm_writei(s_play_pcm, buf, period);
    }

    while (!s_stop) {
        int w = snd_pcm_wait(s_play_pcm, 50);
        if (s_stop) break;
        if (w == 0) continue;
        if (w < 0) {
            if (alsa_is_fatal_err(w)) {
                printf("[AUDIO] ALSA playback device lost: %s\n", snd_strerror(w));
                fflush(stdout);
                s_hw_fault = true;
                break;
            }
            if (snd_pcm_recover(s_play_pcm, w, 1) < 0) {
                s_hw_fault = true;
                break;
            }
            continue;
        }

        audio_bridge_tx_pull(buf, (size_t)period);
        snd_pcm_sframes_t n = snd_pcm_writei(s_play_pcm, buf, period);
        if (n == -EPIPE || n == -ESTRPIPE || n == -EINTR) {
            if (n == -EPIPE) {
                xrun_cnt++;
                uint32_t now_ms = alsa_now_ms();
                if (last_xrun_log_ms == 0U || (now_ms - last_xrun_log_ms) >= 5000U) {
                    last_xrun_log_ms = now_ms;
                    printf("[AUDIO] ALSA playback underrun recovered (count=%lu)\n",
                           (unsigned long)xrun_cnt);
                    fflush(stdout);
                }
            }
            if (snd_pcm_recover(s_play_pcm, (int)n, 1) < 0) {
                s_hw_fault = true;
                break;
            }
            /* Re-prime playback ring with current period after underrun */
            (void)snd_pcm_writei(s_play_pcm, buf, period);
        } else if (n < 0 && alsa_is_fatal_err((int)n)) {
            printf("[AUDIO] ALSA playback disconnected: %s\n", snd_strerror((int)n));
            fflush(stdout);
            s_hw_fault = true;
            break;
        }
    }
    return NULL;
}

void sim_audio_shutdown(void)
{
    s_stop = true;
    if (s_cap_thr_ok) {
        (void)pthread_join(s_cap_thr, NULL);
        s_cap_thr_ok = false;
    }
    if (s_play_thr_ok) {
        (void)pthread_join(s_play_thr, NULL);
        s_play_thr_ok = false;
    }
    if (s_cap_pcm) {
        (void)snd_pcm_drop(s_cap_pcm);
        (void)snd_pcm_close(s_cap_pcm);
        s_cap_pcm = NULL;
    }
    if (s_play_pcm) {
        (void)snd_pcm_drop(s_play_pcm);
        (void)snd_pcm_close(s_play_pcm);
        s_play_pcm = NULL;
    }
    alsa_wake_pipe_close();
    s_active   = false;
    s_hw_fault = false;
}

static bool try_start_bridge_once(remote_role_t role)
{
    (void)role;
    sim_audio_shutdown();
    audio_bridge_reset();

    char dev[128];
    if (!alsa_find_rig_device(dev, sizeof(dev))) {
        printf("[AUDIO] Native ALSA standby (missing rig CODEC)\n");
        alsa_log_cards();
        fflush(stdout);
        return false;
    }

    snd_pcm_uframes_t want_p = desired_period_frames();
    snd_pcm_uframes_t cap_buf = 0, play_buf = 0;

    s_cap_pcm  = alsa_open_pcm(dev, SND_PCM_STREAM_CAPTURE,  want_p, &s_cap_period,  &cap_buf);
    s_play_pcm = alsa_open_pcm(dev, SND_PCM_STREAM_PLAYBACK, want_p, &s_play_period, &play_buf);
    if (!s_cap_pcm || !s_play_pcm) {
        sim_audio_shutdown();
        fflush(stdout);
        return false;
    }

    alsa_wake_pipe_open();
    s_stop     = false;
    s_hw_fault = false;
    if (pthread_create(&s_cap_thr, NULL, alsa_cap_thread, NULL) == 0) {
        s_cap_thr_ok = true;
    }
    if (s_cap_thr_ok && pthread_create(&s_play_thr, NULL, alsa_play_thread, NULL) == 0) {
        s_play_thr_ok = true;
    }
    if (!s_cap_thr_ok || !s_play_thr_ok) {
        sim_audio_shutdown();
        return false;
    }

    s_active = true;
    printf("[AUDIO] SERVER Rig CODEC (native ALSA): [%s] @ %uHz (period=%lu, buf=%lu/%lu)\n",
           dev, (unsigned)AUDIO_BRIDGE_RATE_HZ,
           (unsigned long)s_cap_period, (unsigned long)cap_buf, (unsigned long)play_buf);
    fflush(stdout);
    return true;
}

bool sim_audio_is_active(void)
{
    if (s_hw_fault && s_active) {
        sim_audio_shutdown();
    }
    return s_active;
}

int sim_audio_get_wake_fd(void)
{
    return s_active ? s_wake_pipe[0] : -1;
}

void sim_audio_drain_wake(void)
{
    if (s_wake_pipe[0] < 0) return;
    uint8_t tmp[64];
    while (read(s_wake_pipe[0], tmp, sizeof(tmp)) > 0) {
    }
}

#else /* SDL2 audio backend (Fedora GUI + non-ALSA fallback) */

#include <SDL2/SDL.h>

static SDL_AudioDeviceID s_rig_cap  = 0;
static SDL_AudioDeviceID s_hs_play  = 0;
static SDL_AudioDeviceID s_hs_cap   = 0;
static SDL_AudioDeviceID s_rig_play = 0;
static bool s_sdl_audio_inited = false;

static void cb_rig_cap(void *ud, Uint8 *stream, int len)
{
    (void)ud;
    if (len > 0) {
        audio_bridge_rx_push((const int16_t *)stream, (size_t)len / (sizeof(int16_t) * AUDIO_BRIDGE_CHANNELS));
    }
}

static void cb_hs_play(void *ud, Uint8 *stream, int len)
{
    (void)ud;
    if (len > 0) {
        audio_bridge_rx_pull((int16_t *)stream, (size_t)len / (sizeof(int16_t) * AUDIO_BRIDGE_CHANNELS));
    }
}

static void cb_hs_cap(void *ud, Uint8 *stream, int len)
{
    (void)ud;
    if (len > 0) {
        audio_bridge_tx_push((const int16_t *)stream, (size_t)len / (sizeof(int16_t) * AUDIO_BRIDGE_CHANNELS));
    }
}

static void cb_rig_play(void *ud, Uint8 *stream, int len)
{
    (void)ud;
    if (len > 0) {
        audio_bridge_tx_pull((int16_t *)stream, (size_t)len / (sizeof(int16_t) * AUDIO_BRIDGE_CHANNELS));
    }
}

static bool is_digital_spdif_device(const char *name)
{
    if (!name) return false;
    return (strstr(name, "IEC958") != NULL ||
            strstr(name, "iec958") != NULL ||
            strstr(name, "S/PDIF") != NULL ||
            strstr(name, "spdif")  != NULL);
}

static bool find_audio_device_pass(int is_capture, const char *kw1, const char *kw2,
                                   bool skip_spdif, char *out_name, size_t out_sz)
{
    int n = SDL_GetNumAudioDevices(is_capture);
    for (int i = 0; i < n; i++) {
        const char *name = SDL_GetAudioDeviceName(i, is_capture);
        if (!name) continue;
        if (skip_spdif && is_digital_spdif_device(name)) continue;
        if ((kw1 && strstr(name, kw1)) || (kw2 && strstr(name, kw2))) {
            snprintf(out_name, out_sz, "%s", name);
            return true;
        }
    }
    out_name[0] = '\0';
    return false;
}

static bool find_rig_audio_device(int is_capture, char *out_name, size_t out_sz)
{
    const char *env_dev = getenv("FT991A_AUDIO_DEV");
    if (env_dev && env_dev[0] != '\0') {
        if (find_audio_device_pass(is_capture, env_dev, NULL, false, out_name, out_sz)) {
            return true;
        }
        /* Allow raw ALSA PCM names (e.g. plughw:CARD=CODEC,DEV=0) directly */
        snprintf(out_name, out_sz, "%s", env_dev);
        return true;
    }

    if (find_audio_device_pass(is_capture, "USB Audio CODEC", "PCM2903", true, out_name, out_sz)) {
        return true;
    }
    if (find_audio_device_pass(is_capture, "USB Audio CODEC", "PCM2903", false, out_name, out_sz)) {
        return true;
    }
    return find_audio_device_pass(is_capture, "CODEC", NULL, true, out_name, out_sz);
}

static void log_audio_devices(int is_capture)
{
    int n = SDL_GetNumAudioDevices(is_capture);
    const char *drv = SDL_GetCurrentAudioDriver();
    printf("[AUDIO] Available %s devices (driver=%s, count=%d):\n",
           is_capture ? "capture" : "playback", drv ? drv : "unknown", n);
    for (int i = 0; i < n; i++) {
        const char *name = SDL_GetAudioDeviceName(i, is_capture);
        printf("[AUDIO]   [%d] %s\n", i, name ? name : "(null)");
    }
}

static SDL_AudioDeviceID open_stream(const char *dev_name, int is_capture, SDL_AudioCallback cb,
                                     SDL_AudioSpec *out_have)
{
    SDL_AudioSpec want, have;
    memset(&want, 0, sizeof(want));
    want.freq     = (int)AUDIO_BRIDGE_RATE_HZ;
    want.format   = AUDIO_S16SYS;
    want.channels = (Uint8)AUDIO_BRIDGE_CHANNELS;
    want.samples  = desired_period_frames();
    want.callback = cb;

    SDL_AudioDeviceID id = SDL_OpenAudioDevice(dev_name, is_capture, &want, &have,
                                               SDL_AUDIO_ALLOW_SAMPLES_CHANGE);
    if (id == 0) {
        printf("[AUDIO] Failed to open %s (%s): %s\n",
               is_capture ? "capture" : "playback", dev_name ? dev_name : "System Default", SDL_GetError());
    } else if (out_have) {
        *out_have = have;
    }
    return id;
}

void sim_audio_shutdown(void)
{
    if (s_rig_cap)  { SDL_CloseAudioDevice(s_rig_cap);  s_rig_cap  = 0; }
    if (s_hs_play)  { SDL_CloseAudioDevice(s_hs_play);  s_hs_play  = 0; }
    if (s_hs_cap)   { SDL_CloseAudioDevice(s_hs_cap);   s_hs_cap   = 0; }
    if (s_rig_play) { SDL_CloseAudioDevice(s_rig_play); s_rig_play = 0; }
    s_active = false;
}

static bool try_start_bridge_once(remote_role_t role)
{
    sim_audio_shutdown();
    audio_bridge_reset();

    if (!s_sdl_audio_inited) {
        /* Stabilize PulseAudio USB CODEC capture/playback on RHEL 8 (still overridable via env) */
        setenv("PULSE_LATENCY_MSEC", "30", 0);
        if (SDL_InitSubSystem(SDL_INIT_AUDIO) != 0) {
            printf("[AUDIO] SDL_INIT_AUDIO failed: %s\n", SDL_GetError());
            fflush(stdout);
            return false;
        }
        s_sdl_audio_inited = true;
    }

    char rig_in[256], rig_out[256];
    bool need_rig = (role == REMOTE_ROLE_LOCAL || role == REMOTE_ROLE_SERVER);
    bool need_hs  = (role == REMOTE_ROLE_LOCAL || role == REMOTE_ROLE_CLIENT);

    bool ok_ri = need_rig ? find_rig_audio_device(1, rig_in, sizeof(rig_in)) : true;
    bool ok_ro = need_rig ? find_rig_audio_device(0, rig_out, sizeof(rig_out)) : true;

    if (!ok_ri || !ok_ro) {
        const char *drv = SDL_GetCurrentAudioDriver();
        printf("[AUDIO] Bridge standby (missing rig CODEC, driver=%s): rig_in=%s rig_out=%s\n",
               drv ? drv : "unknown", ok_ri ? "OK" : "NO", ok_ro ? "OK" : "NO");
        if (!ok_ri) log_audio_devices(1);
        if (!ok_ro) log_audio_devices(0);
        fflush(stdout);
        return false;
    }

    SDL_AudioSpec have_spec;
    memset(&have_spec, 0, sizeof(have_spec));
    bool ok = true;

    /* Open & wake Rig CODEC first (fixes RHEL 8 PulseAudio/ALSA cold-start in LOCAL mode) */
    if (need_rig) {
        s_rig_cap  = open_stream(rig_in,  1, cb_rig_cap,  &have_spec);
        s_rig_play = open_stream(rig_out, 0, cb_rig_play, NULL);
        if (!s_rig_cap || !s_rig_play) ok = false;
        if (ok && role == REMOTE_ROLE_LOCAL) {
            SDL_PauseAudioDevice(s_rig_cap,  0);
            SDL_PauseAudioDevice(s_rig_play, 0);
            usleep(60000); /* 60 ms settle so PulseAudio/ALSA profile activates before opening SC60 */
        }
    }
    if (ok && need_hs) {
        /* Use system default audio chain (PipeWire/PulseAudio) for operator playback/capture */
        s_hs_play = open_stream(NULL, 0, cb_hs_play, need_rig ? NULL : &have_spec);
        s_hs_cap  = open_stream(NULL, 1, cb_hs_cap,  NULL);
        if (!s_hs_play || !s_hs_cap) ok = false;
    }

    if (ok) {
        if (s_rig_cap)  SDL_PauseAudioDevice(s_rig_cap,  0);
        if (s_rig_play) SDL_PauseAudioDevice(s_rig_play, 0);
        if (s_hs_play)  SDL_PauseAudioDevice(s_hs_play,  0);
        if (s_hs_cap)   SDL_PauseAudioDevice(s_hs_cap,   0);
        s_active = true;
        const char *drv = SDL_GetCurrentAudioDriver();
        if (role == REMOTE_ROLE_SERVER) {
            printf("[AUDIO] SERVER Rig CODEC (%s): [%s] @ %dHz (%u smps)\n",
                   drv ? drv : "unknown", rig_in, have_spec.freq, (unsigned)have_spec.samples);
        } else if (role == REMOTE_ROLE_CLIENT) {
            printf("[AUDIO] CLIENT Audio: [System Default] @ %dHz (%u smps)\n",
                   have_spec.freq, (unsigned)have_spec.samples);
        } else {
            printf("[AUDIO] LIVE Bridge: [System Default] <-> [%s] @ %dHz (%u smps, VOX always-live)\n",
                   rig_in, have_spec.freq, (unsigned)have_spec.samples);
        }
        fflush(stdout);
        return true;
    }

    sim_audio_shutdown();
    fflush(stdout);
    return false;
}

bool sim_audio_is_active(void)
{
    return s_active;
}

int sim_audio_get_wake_fd(void)
{
    return -1;
}

void sim_audio_drain_wake(void)
{
}

#endif /* HEADLESS_ONLY && HAVE_ALSA */

static void start_bridge(remote_role_t role)
{
    if (try_start_bridge_once(role)) {
        return;
    }
    /* One-time automatic retry after brief settle (handles cold-start USB CODEC wake on RHEL 8) */
    printf("[AUDIO] Retrying audio bridge open after 150ms settle...\n");
    fflush(stdout);
    usleep(150000);
    (void)try_start_bridge_once(role);
}
void sim_audio_init(bool enabled, remote_role_t role)
{
    audio_bridge_init();
    s_enabled = enabled;
    s_role    = role;
    if (enabled) {
        start_bridge(role);
    }
}

void sim_audio_configure(bool enabled, remote_role_t role)
{
    if (!enabled) {
        s_enabled = false;
        s_role    = role;
        if (s_active) {
            sim_audio_shutdown();
            printf("[AUDIO] Bridge stopped\n");
            fflush(stdout);
        }
        return;
    }

    if (!s_active || !s_enabled || role != s_role) {
        s_enabled = true;
        s_role    = role;
        start_bridge(role);
    }
}



