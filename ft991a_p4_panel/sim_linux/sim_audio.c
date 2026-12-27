#define _DEFAULT_SOURCE
#include "sim_audio.h"
#include "audio_bridge.h"

#include <SDL2/SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static SDL_AudioDeviceID s_rig_cap  = 0;
static SDL_AudioDeviceID s_hs_play  = 0;
static SDL_AudioDeviceID s_hs_cap   = 0;
static SDL_AudioDeviceID s_rig_play = 0;
static bool s_active = false;
static bool s_enabled = false;
static remote_role_t s_role = REMOTE_ROLE_LOCAL;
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
    want.samples  = 240; /* Exact 5 ms @ 48 kHz; allow backend adjustment (e.g. 256 on RHEL 8) */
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



