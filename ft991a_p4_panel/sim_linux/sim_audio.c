#define _DEFAULT_SOURCE
#include "sim_audio.h"
#include "audio_bridge.h"

#include <SDL2/SDL.h>
#include <stdio.h>
#include <string.h>

static SDL_AudioDeviceID s_rig_cap  = 0;
static SDL_AudioDeviceID s_hs_play  = 0;
static SDL_AudioDeviceID s_hs_cap   = 0;
static SDL_AudioDeviceID s_rig_play = 0;
static bool s_active = false;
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

static SDL_AudioDeviceID open_stream(const char *dev_name, int is_capture, SDL_AudioCallback cb)
{
    SDL_AudioSpec want, have;
    memset(&want, 0, sizeof(want));
    want.freq     = (int)AUDIO_BRIDGE_RATE_HZ;
    want.format   = AUDIO_S16SYS;
    want.channels = (Uint8)AUDIO_BRIDGE_CHANNELS;
    want.samples  = 256;
    want.callback = cb;

    SDL_AudioDeviceID id = SDL_OpenAudioDevice(dev_name, is_capture, &want, &have, 0);
    if (id == 0) {
        printf("[AUDIO] Failed to open %s (%s): %s\n",
               is_capture ? "capture" : "playback", dev_name, SDL_GetError());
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

static void start_bridge(void)
{
    sim_audio_shutdown();
    audio_bridge_reset();

    if (!s_sdl_audio_inited) {
        if (SDL_InitSubSystem(SDL_INIT_AUDIO) != 0) {
            printf("[AUDIO] SDL_INIT_AUDIO failed: %s\n", SDL_GetError());
            fflush(stdout);
            return;
        }
        s_sdl_audio_inited = true;
    }

    char rig_in[256], rig_out[256], hs_in[256], hs_out[256];
    bool ok_ri = find_audio_device(1, "USB Audio CODEC", "PCM2903", rig_in, sizeof(rig_in));
    bool ok_ro = find_audio_device(0, "USB Audio CODEC", "PCM2903", rig_out, sizeof(rig_out));
    bool ok_hi = find_audio_device(1, "SC60", "Sennheiser", hs_in, sizeof(hs_in));
    bool ok_ho = find_audio_device(0, "SC60", "Sennheiser", hs_out, sizeof(hs_out));

    if (!ok_ri || !ok_ro || !ok_hi || !ok_ho) {
        printf("[AUDIO] Bridge standby (missing device): rig_in=%s rig_out=%s hs_in=%s hs_out=%s\n",
               ok_ri ? "OK" : "NO", ok_ro ? "OK" : "NO",
               ok_hi ? "OK" : "NO", ok_ho ? "OK" : "NO");
        fflush(stdout);
        return;
    }

    s_rig_cap  = open_stream(rig_in,  1, cb_rig_cap);
    s_hs_play  = open_stream(hs_out,  0, cb_hs_play);
    s_hs_cap   = open_stream(hs_in,   1, cb_hs_cap);
    s_rig_play = open_stream(rig_out, 0, cb_rig_play);

    if (s_rig_cap && s_hs_play && s_hs_cap && s_rig_play) {
        SDL_PauseAudioDevice(s_rig_cap,  0);
        SDL_PauseAudioDevice(s_hs_play,  0);
        SDL_PauseAudioDevice(s_hs_cap,   0);
        SDL_PauseAudioDevice(s_rig_play, 0);
        s_active = true;
        printf("[AUDIO] LIVE Bridge: [%s] <-> [%s] @ 48kHz (VOX always-live)\n", hs_in, rig_in);
    } else {
        sim_audio_shutdown();
    }
    fflush(stdout);
}

void sim_audio_init(bool enabled)
{
    audio_bridge_init();
    if (enabled) {
        start_bridge();
    }
}

void sim_audio_set_enabled(bool enabled)
{
    if (enabled && !s_active) {
        start_bridge();
    } else if (!enabled && s_active) {
        sim_audio_shutdown();
        printf("[AUDIO] Bridge stopped\n");
        fflush(stdout);
    }
}

bool sim_audio_is_active(void)
{
    return s_active;
}
