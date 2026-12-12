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

static bool find_audio_device(int is_capture, const char *kw1, const char *kw2,
                              char *out_name, size_t out_sz)
{
    int n = SDL_GetNumAudioDevices(is_capture);
    for (int i = 0; i < n; i++) {
        const char *name = SDL_GetAudioDeviceName(i, is_capture);
        if (!name) continue;
        if ((kw1 && strstr(name, kw1)) || (kw2 && strstr(name, kw2))) {
            snprintf(out_name, out_sz, "%s", name);
            return true;
        }
    }
    out_name[0] = '\0';
    return false;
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
               is_capture ? "capture" : "playback", dev_name, SDL_GetError());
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

    char rig_in[256], rig_out[256], hs_in[256], hs_out[256];
    bool need_rig = (role == REMOTE_ROLE_LOCAL || role == REMOTE_ROLE_SERVER);
    bool need_hs  = (role == REMOTE_ROLE_LOCAL || role == REMOTE_ROLE_CLIENT);

    bool ok_ri = need_rig ? find_audio_device(1, "USB Audio CODEC", "PCM2903", rig_in, sizeof(rig_in)) : true;
    bool ok_ro = need_rig ? find_audio_device(0, "USB Audio CODEC", "PCM2903", rig_out, sizeof(rig_out)) : true;
    bool ok_hi = need_hs  ? find_audio_device(1, "SC60", "Sennheiser", hs_in, sizeof(hs_in)) : true;
    bool ok_ho = need_hs  ? find_audio_device(0, "SC60", "Sennheiser", hs_out, sizeof(hs_out)) : true;

    if (!ok_ri || !ok_ro || !ok_hi || !ok_ho) {
        printf("[AUDIO] Bridge standby (missing device): rig_in=%s rig_out=%s hs_in=%s hs_out=%s\n",
               ok_ri ? "OK" : "NO", ok_ro ? "OK" : "NO",
               ok_hi ? "OK" : "NO", ok_ho ? "OK" : "NO");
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
        s_hs_play = open_stream(hs_out, 0, cb_hs_play, need_rig ? NULL : &have_spec);
        s_hs_cap  = open_stream(hs_in,  1, cb_hs_cap,  NULL);
        if (!s_hs_play || !s_hs_cap) ok = false;
    }

    if (ok) {
        if (s_rig_cap)  SDL_PauseAudioDevice(s_rig_cap,  0);
        if (s_rig_play) SDL_PauseAudioDevice(s_rig_play, 0);
        if (s_hs_play)  SDL_PauseAudioDevice(s_hs_play,  0);
        if (s_hs_cap)   SDL_PauseAudioDevice(s_hs_cap,   0);
        s_active = true;
        if (role == REMOTE_ROLE_SERVER) {
            printf("[AUDIO] SERVER Rig CODEC: [%s] @ %dHz (%u smps)\n",
                   rig_in, have_spec.freq, (unsigned)have_spec.samples);
        } else if (role == REMOTE_ROLE_CLIENT) {
            printf("[AUDIO] CLIENT Headset: [%s] @ %dHz (%u smps)\n",
                   hs_in, have_spec.freq, (unsigned)have_spec.samples);
        } else {
            printf("[AUDIO] LIVE Bridge: [%s] <-> [%s] @ %dHz (%u smps, VOX always-live)\n",
                   hs_in, rig_in, have_spec.freq, (unsigned)have_spec.samples);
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

void sim_audio_set_enabled(bool enabled)
{
    sim_audio_configure(enabled, s_role);
}

bool sim_audio_is_active(void)
{
    return s_active;
}
