#include "audio_bridge.h"
#include <string.h>

#if defined(__linux__) || defined(__unix__)
#include <pthread.h>
typedef pthread_mutex_t ab_mutex_t;
#define AB_MUTEX_INIT(m)   pthread_mutex_init(&(m), NULL)
#define AB_LOCK(m)         pthread_mutex_lock(&(m))
#define AB_UNLOCK(m)       pthread_mutex_unlock(&(m))
#elif defined(ESP_PLATFORM)
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
typedef struct {
    StaticSemaphore_t buf;
    SemaphoreHandle_t h;
} ab_mutex_t;
#define AB_MUTEX_INIT(m)   do { (m).h = xSemaphoreCreateMutexStatic(&(m).buf); } while (0)
#define AB_LOCK(m)         do { if ((m).h) xSemaphoreTake((m).h, portMAX_DELAY); } while (0)
#define AB_UNLOCK(m)       do { if ((m).h) xSemaphoreGive((m).h); } while (0)
#define AB_EXT_BSS         EXT_RAM_BSS_ATTR
#else
typedef int ab_mutex_t;
#define AB_MUTEX_INIT(m)   ((void)(m))
#define AB_LOCK(m)         ((void)(m))
#define AB_UNLOCK(m)       ((void)(m))
#endif

#ifndef AB_EXT_BSS
#define AB_EXT_BSS
#endif

/* 16384 stereo frames (~341 ms @ 48 kHz); target fill = 2048 frames (~42.6 ms) */
#define AB_RING_FRAMES       16384U
#define AB_RING_MASK         (AB_RING_FRAMES - 1U)
#define AB_TARGET_FILL       2048U
#define AB_ZERO_CHUNK_FRAMES 256U
#define AB_RING_SAMPLES      (AB_RING_FRAMES * AUDIO_BRIDGE_CHANNELS)

/* Q15 fixed-point ASRC (1.0 == 32768; max diff*frac = 65535*32767 < INT32_MAX) */
#define AB_FRAC_BITS         15U
#define AB_FRAC_ONE          (1U << AB_FRAC_BITS)
#define AB_FRAC_MASK         (AB_FRAC_ONE - 1U)
#define AB_STEP_MIN_Q15      32604 /* ~0.995 * 32768 */
#define AB_STEP_MAX_Q15      32932 /* ~1.005 * 32768 */

typedef struct {
    ab_mutex_t lock;
    int16_t   *ring;
    uint32_t   wr_idx;
    uint32_t   rd_idx;
    uint32_t   frac_q15;
    int16_t    prev_l;
    int16_t    prev_r;
    bool       primed;
} ab_stream_t;

static AB_EXT_BSS int16_t s_rx_ring[AB_RING_SAMPLES];
static AB_EXT_BSS int16_t s_tx_ring[AB_RING_SAMPLES];
static ab_stream_t s_rx;
static ab_stream_t s_tx;
static bool s_inited = false;
static volatile uint16_t s_rx_gain_pct = AUDIO_BRIDGE_RX_GAIN_DEFAULT_PCT;
static volatile bool     s_rx_muted = false;
static volatile bool     s_rx_ring_enabled = true;
static const int16_t     s_zero_pcm[AB_ZERO_CHUNK_FRAMES * AUDIO_BRIDGE_CHANNELS];
static audio_bridge_tap_cb_t s_rx_tap_cb = NULL;
static void                 *s_rx_tap_ctx = NULL;
static audio_bridge_tap_cb_t s_tx_tap_cb = NULL;
static void                 *s_tx_tap_ctx = NULL;

static void stream_reset(ab_stream_t *st)
{
    AB_LOCK(st->lock);
    st->wr_idx = 0;
    st->rd_idx = 0;
    st->frac_q15 = 0U;
    st->prev_l = 0;
    st->prev_r = 0;
    st->primed = false;
    if (st->ring) {
        memset(st->ring, 0, AB_RING_SAMPLES * sizeof(int16_t));
    }
    AB_UNLOCK(st->lock);
}

static void stream_push(ab_stream_t *st, const int16_t *pcm, size_t frames)
{
    if (!pcm || frames == 0) return;
    AB_LOCK(st->lock);
    uint32_t used = st->wr_idx - st->rd_idx;
    if (used + (uint32_t)frames >= AB_RING_FRAMES - 4U) {
        /* Drop oldest frames on extreme overrun to keep latency bounded */
        uint32_t drop = (used + (uint32_t)frames) - (AB_RING_FRAMES / 2U);
        st->rd_idx += drop;
    }
    for (size_t i = 0; i < frames; i++) {
        uint32_t pos = (st->wr_idx & AB_RING_MASK) * AUDIO_BRIDGE_CHANNELS;
        st->ring[pos]      = pcm[i * 2U];
        st->ring[pos + 1U] = pcm[i * 2U + 1U];
        st->wr_idx++;
    }
    if (!st->primed && (st->wr_idx - st->rd_idx) >= AB_TARGET_FILL) {
        st->primed = true;
    }
    AB_UNLOCK(st->lock);
}

static void stream_pull(ab_stream_t *st, int16_t *pcm_out, size_t frames)
{
    if (!pcm_out || frames == 0) return;
    AB_LOCK(st->lock);

    uint32_t avail = st->wr_idx - st->rd_idx;
    if (!st->primed || avail < 4U) {
        memset(pcm_out, 0, frames * AUDIO_BRIDGE_CHANNELS * sizeof(int16_t));
        st->primed = false;
        AB_UNLOCK(st->lock);
        return;
    }

    /* Proportional drift control (Q15 integer): +/- 0.5% max step adjustment around 1.0 */
    int32_t err = (int32_t)avail - (int32_t)AB_TARGET_FILL;
    int32_t step_q15 = (int32_t)AB_FRAC_ONE + ((err * 33) / 256);
    if (step_q15 < AB_STEP_MIN_Q15) step_q15 = AB_STEP_MIN_Q15;
    if (step_q15 > AB_STEP_MAX_Q15) step_q15 = AB_STEP_MAX_Q15;

    for (size_t i = 0; i < frames; i++) {
        avail = st->wr_idx - st->rd_idx;
        if (avail < 2U) {
            pcm_out[i * 2U]      = st->prev_l;
            pcm_out[i * 2U + 1U] = st->prev_r;
            continue;
        }

        uint32_t p0 = (st->rd_idx & AB_RING_MASK) * AUDIO_BRIDGE_CHANNELS;
        uint32_t p1 = ((st->rd_idx + 1U) & AB_RING_MASK) * AUDIO_BRIDGE_CHANNELS;
        int32_t f   = (int32_t)st->frac_q15;
        int32_t l0  = (int32_t)st->ring[p0];
        int32_t r0  = (int32_t)st->ring[p0 + 1U];

        int32_t l = l0 + (((int32_t)(st->ring[p1] - l0) * f) >> AB_FRAC_BITS);
        int32_t r = r0 + (((int32_t)(st->ring[p1 + 1U] - r0) * f) >> AB_FRAC_BITS);
        if (l > 32767) l = 32767; else if (l < -32768) l = -32768;
        if (r > 32767) r = 32767; else if (r < -32768) r = -32768;

        st->prev_l = (int16_t)l;
        st->prev_r = (int16_t)r;
        pcm_out[i * 2U]      = st->prev_l;
        pcm_out[i * 2U + 1U] = st->prev_r;

        st->frac_q15 += (uint32_t)step_q15;
        uint32_t adv = st->frac_q15 >> AB_FRAC_BITS;
        st->frac_q15 &= AB_FRAC_MASK;
        if (adv >= avail) adv = avail - 1U;
        st->rd_idx += adv;
    }

    AB_UNLOCK(st->lock);
}

void audio_bridge_init(void)
{
    if (s_inited) return;
    memset(&s_rx, 0, sizeof(s_rx));
    memset(&s_tx, 0, sizeof(s_tx));
    memset(s_rx_ring, 0, sizeof(s_rx_ring));
    memset(s_tx_ring, 0, sizeof(s_tx_ring));
    s_rx.ring = s_rx_ring;
    s_tx.ring = s_tx_ring;
    AB_MUTEX_INIT(s_rx.lock);
    AB_MUTEX_INIT(s_tx.lock);
    s_inited = true;
}

void audio_bridge_reset(void)
{
    if (!s_inited) audio_bridge_init();
    stream_reset(&s_rx);
    stream_reset(&s_tx);
}

void audio_bridge_rx_push(const int16_t *pcm, size_t frames)
{
    if (!s_inited) audio_bridge_init();
    if (!pcm || frames == 0) return;

    audio_bridge_tap_cb_t cb = s_rx_tap_cb;
    void *ctx = s_rx_tap_ctx;

    bool use_ring = s_rx_ring_enabled;

    if (s_rx_muted) {
        size_t rem = frames;
        while (rem > 0) {
            size_t chunk = (rem > AB_ZERO_CHUNK_FRAMES) ? AB_ZERO_CHUNK_FRAMES : rem;
            if (use_ring) {
                stream_push(&s_rx, s_zero_pcm, chunk);
            }
            if (cb) {
                cb(s_zero_pcm, chunk, ctx);
            }
            rem -= chunk;
        }
        return;
    }

    if (use_ring) {
        stream_push(&s_rx, pcm, frames);
    }
    if (cb) {
        cb(pcm, frames, ctx);
    }
}

void audio_bridge_rx_pull(int16_t *pcm_out, size_t frames)
{
    if (!s_inited) audio_bridge_init();
    stream_pull(&s_rx, pcm_out, frames);

    if (!pcm_out || frames == 0) return;
    uint16_t gain = s_rx_gain_pct;
    if (gain == 100U) return;

    size_t n_samples = frames * AUDIO_BRIDGE_CHANNELS;
    if (gain == 0U) {
        memset(pcm_out, 0, n_samples * sizeof(int16_t));
        return;
    }

    for (size_t i = 0; i < n_samples; i++) {
        int32_t v = ((int32_t)pcm_out[i] * (int32_t)gain) / 100;
        if (v > 32767) v = 32767;
        else if (v < -32768) v = -32768;
        pcm_out[i] = (int16_t)v;
    }
}

void audio_bridge_set_rx_gain_pct(uint16_t pct)
{
    if (pct > AUDIO_BRIDGE_RX_GAIN_MAX_PCT) {
        pct = AUDIO_BRIDGE_RX_GAIN_MAX_PCT;
    }
    s_rx_gain_pct = pct;
}

uint16_t audio_bridge_get_rx_gain_pct(void)
{
    return s_rx_gain_pct;
}

void audio_bridge_set_rx_mute(bool mute)
{
    s_rx_muted = mute;
}

bool audio_bridge_get_rx_mute(void)
{
    return s_rx_muted;
}

void audio_bridge_set_rx_ring_enabled(bool enable)
{
    s_rx_ring_enabled = enable;
}

void audio_bridge_tx_push(const int16_t *pcm, size_t frames)
{
    if (!s_inited) audio_bridge_init();
    stream_push(&s_tx, pcm, frames);
    audio_bridge_tap_cb_t cb = s_tx_tap_cb;
    if (cb && pcm && frames > 0) {
        cb(pcm, frames, s_tx_tap_ctx);
    }
}

void audio_bridge_set_rx_tap(audio_bridge_tap_cb_t cb, void *ctx)
{
    s_rx_tap_cb  = cb;
    s_rx_tap_ctx = ctx;
}

void audio_bridge_set_tx_tap(audio_bridge_tap_cb_t cb, void *ctx)
{
    s_tx_tap_cb  = cb;
    s_tx_tap_ctx = ctx;
}

void audio_bridge_tx_pull(int16_t *pcm_out, size_t frames)
{
    if (!s_inited) audio_bridge_init();
    stream_pull(&s_tx, pcm_out, frames);
}

