#pragma once
#include <stdint.h>
#include <stddef.h>

#define AUDIO_SAMPLE_RATE    8000
#define AUDIO_CHANNELS       1
#define AUDIO_BITS           16
#define AUDIO_PERIOD_SAMPLES 256
#define AUDIO_PERIOD_BYTES   (AUDIO_PERIOD_SAMPLES * (AUDIO_BITS / 8) * AUDIO_CHANNELS)

typedef enum {
    AUDIO_CODEC_PCMU = 0,
    AUDIO_CODEC_PCMA = 1,
    AUDIO_CODEC_L16  = 2,
    AUDIO_CODEC_OFF  = 3,
} audio_codec_t;

int  audio_start(void);
void audio_stop(void);

/* Multi-consumer sequence-based read: pass *io_seq = 0 on first call.
 * Returns 1 if a period was copied (and advances *io_seq), 0 if none ready, -1 if stopped. */
int  audio_read_seq(uint32_t *io_seq, int16_t *buf, size_t max_samples, size_t *out_samples);

void          audio_set_codec(audio_codec_t c);
audio_codec_t audio_get_codec(void);
const char   *audio_codec_name(audio_codec_t c);
int           audio_parse_codec(const char *s, audio_codec_t *out);

void audio_set_gain_db(int db);
int  audio_get_gain_db(void);
void audio_set_mute(int mute);
int  audio_get_mute(void);
