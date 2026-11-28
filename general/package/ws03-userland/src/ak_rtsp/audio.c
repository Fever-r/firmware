#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <stdint.h>
#include <pthread.h>

#include "ak_rtsp.h"
#include "ak_ioctls.h"
#include "audio.h"

static int g_audio_fd = -1;
static int g_audio_playback_fd = -1;
static volatile int g_audio_running = 0;
static volatile int g_audio_thread_started = 0;
static pthread_t    g_audio_tid;

static volatile audio_codec_t g_codec   = AUDIO_CODEC_PCMU;
static volatile int           g_gain_db = 0;
static volatile int           g_mute    = 0;

/* Fixed-point gain table for -20..+20 dB (scaled by 256: 256 = 0 dB = 1.0x) */
static const uint16_t GAIN_Q8[41] = {
    26,  29,  32,  36,  41,  46,  51,  57,  64,  72,
    81,  91, 102, 114, 128, 144, 162, 181, 204, 228,
   256, 287, 322, 362, 406, 456, 511, 574, 643, 722,
   810, 909,1020,1144,1284,1440,1616,1813,2034,2282, 2560
};

#define AUDIO_RING_SLOTS 16
struct audio_slot {
    int16_t samples[AUDIO_PERIOD_SAMPLES];
    size_t  n_samples;
};
static struct audio_slot g_ring[AUDIO_RING_SLOTS];
static volatile uint32_t g_ring_write = 0;

void audio_set_codec(audio_codec_t c) { g_codec = c; }
audio_codec_t audio_get_codec(void)   { return g_codec; }

const char *audio_codec_name(audio_codec_t c) {
    switch (c) {
    case AUDIO_CODEC_PCMU: return "pcmu";
    case AUDIO_CODEC_PCMA: return "pcma";
    case AUDIO_CODEC_L16:  return "l16";
    default:               return "off";
    }
}

int audio_parse_codec(const char *s, audio_codec_t *out) {
    if (!strcmp(s, "pcmu")) { *out = AUDIO_CODEC_PCMU; return 0; }
    if (!strcmp(s, "pcma")) { *out = AUDIO_CODEC_PCMA; return 0; }
    if (!strcmp(s, "l16"))  { *out = AUDIO_CODEC_L16;  return 0; }
    if (!strcmp(s, "off"))  { *out = AUDIO_CODEC_OFF;  return 0; }
    return -1;
}

void audio_set_gain_db(int db) {
    if (db < -20) db = -20;
    if (db > 20)  db = 20;
    g_gain_db = db;
}
int  audio_get_gain_db(void) { return g_gain_db; }
void audio_set_mute(int m)   { g_mute = m ? 1 : 0; }
int  audio_get_mute(void)    { return g_mute; }

#define AUDIO_IOC(step_name, expr) \
    do { \
        if ((expr) < 0) { \
            fprintf(stderr, "audio_init: step '%s' failed: %s (errno=%d)\n", \
                    step_name, strerror(errno), errno); \
            goto fail; \
        } \
    } while (0)

#define AUDIO_MAX_CONSECUTIVE_FAILS 5

static int audio_init_capture(void)
{
    g_audio_fd = open(DEV_PCM_CAPTURE, O_RDONLY | O_CLOEXEC);
    if (g_audio_fd < 0) {
        perror("audio_init: open " DEV_PCM_CAPTURE);
        return -1;
    }

    int32_t v;
    struct akpcm_pars pars;

    v = 2;
    AUDIO_IOC("SET_STATE(2)", ioctl(g_audio_fd, AKPCM_IOC_SET_STATE, &v));
    (void)ioctl(g_audio_fd, AKPCM_IOC_GET_PERIODS, &v);

    memset(&pars, 0, sizeof(pars));
    pars.format       = 0;
    pars.rate         = AUDIO_SAMPLE_RATE;
    pars.channels     = AUDIO_CHANNELS;
    pars.bits         = AUDIO_BITS;
    pars.period_size  = AUDIO_PERIOD_BYTES;
    pars.period_count = 16;
    AUDIO_IOC("IOC_PREPARE", ioctl(g_audio_fd, AKPCM_IOC_GET_PARS, &pars));

    AUDIO_IOC("RESET_BUF(-1)", ioctl(g_audio_fd, AKPCM_IOC_RESET_BUF, (void *)(long)-1));
    AUDIO_IOC("IOC_RESUME", ioctl(g_audio_fd, AKPCM_IOC_SET_MODE, 0));

    v = AUDIO_SAMPLE_RATE;
    AUDIO_IOC("SET_RATE(8000)", ioctl(g_audio_fd, AKPCM_IOC_SET_RATE, &v));
    v = 2;
    AUDIO_IOC("SET_STATE(2)#2", ioctl(g_audio_fd, AKPCM_IOC_SET_STATE, &v));
    v = 2;
    AUDIO_IOC("SET_PERIODS(2)", ioctl(g_audio_fd, AKPCM_IOC_SET_PERIODS, &v));

    printf("[ak_rtsp] audio: %s capture active (%dHz/%dch/%dbit, codec=%s)\n",
           DEV_PCM_CAPTURE, AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS,
           audio_codec_name(g_codec));
    return 0;

fail:
    close(g_audio_fd);
    g_audio_fd = -1;
    return -1;
}

static void *audio_capture_loop(void *arg)
{
    (void)arg;
    int consecutive_fails = 0;

    while (g_audio_running) {
        uint32_t w = g_ring_write;
        struct audio_slot *slot = &g_ring[w % AUDIO_RING_SLOTS];
        ssize_t n = read(g_audio_fd, slot->samples, sizeof(slot->samples));
        if (n < 0) {
            if (errno == EINTR) continue;
            perror("[audio] read");
            if (++consecutive_fails >= AUDIO_MAX_CONSECUTIVE_FAILS) {
                fprintf(stderr, "[audio] read failed %d times — stopping capture thread\n",
                        consecutive_fails);
                g_audio_running = 0;
                break;
            }
            usleep(200000);
            continue;
        }
        consecutive_fails = 0;
        if (n == 0) {
            usleep(10000);
            continue;
        }
        size_t ns = (size_t)n / sizeof(int16_t);
        if (g_mute) {
            memset(slot->samples, 0, ns * sizeof(int16_t));
        } else {
            int db = g_gain_db;
            if (db != 0) {
                int q8 = GAIN_Q8[db + 20];
                for (size_t i = 0; i < ns; i++) {
                    int32_t v = ((int32_t)slot->samples[i] * q8) >> 8;
                    if (v > 32767) v = 32767;
                    if (v < -32768) v = -32768;
                    slot->samples[i] = (int16_t)v;
                }
            }
        }
        slot->n_samples = ns;
        __sync_synchronize();
        g_ring_write = w + 1;
    }
    return NULL;
}

int audio_start(void)
{
    if (!g_cfg_enable_audio) {
        g_codec = AUDIO_CODEC_OFF;
        printf("[ak_rtsp] audio disabled via --no-audio\n");
        return 0;
    }
    if (audio_init_capture() < 0) return -1;

    /* Optional peer playback open ONLY when explicitly requested (--audio-peer-playback).
     * By default /dev/pcmC0D0p is left closed so ws03-audio can play tones/WAVs anytime! */
    if (g_cfg_audio_peer_pb) {
        g_audio_playback_fd = open(DEV_PCM_PLAYBACK, O_WRONLY | O_CLOEXEC);
    }

    g_ring_write = 0;
    g_audio_running = 1;
    if (pthread_create(&g_audio_tid, NULL, audio_capture_loop, NULL) != 0) {
        perror("[audio] pthread_create");
        g_audio_running = 0;
        if (g_audio_playback_fd >= 0) { close(g_audio_playback_fd); g_audio_playback_fd = -1; }
        close(g_audio_fd);
        g_audio_fd = -1;
        return -1;
    }
    g_audio_thread_started = 1;
    return 0;
}

void audio_stop(void)
{
    g_audio_running = 0;
    if (g_audio_thread_started) {
        pthread_join(g_audio_tid, NULL);
        g_audio_thread_started = 0;
    }
    if (g_audio_playback_fd >= 0) { close(g_audio_playback_fd); g_audio_playback_fd = -1; }
    if (g_audio_fd >= 0) { close(g_audio_fd); g_audio_fd = -1; }
}

int audio_read_seq(uint32_t *io_seq, int16_t *buf, size_t max_samples, size_t *out_samples)
{
    if (!g_audio_running || g_codec == AUDIO_CODEC_OFF) return -1;
    uint32_t w = g_ring_write;
    if (*io_seq == 0 && w > 0) *io_seq = (w > 2) ? (w - 2) : w;
    if (*io_seq >= w) return 0;
    if (w - *io_seq > AUDIO_RING_SLOTS / 2)
        *io_seq = w - (AUDIO_RING_SLOTS / 2);

    struct audio_slot *slot = &g_ring[*io_seq % AUDIO_RING_SLOTS];
    size_t n = slot->n_samples;
    if (n > max_samples) n = max_samples;
    memcpy(buf, slot->samples, n * sizeof(int16_t));
    *out_samples = n;
    (*io_seq)++;
    return 1;
}
