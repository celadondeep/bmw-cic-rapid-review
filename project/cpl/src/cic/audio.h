/* Takes the CarPlay audio streams to the DRA300's decoder 3 (audio_dsp.c, audio_dra300.c): the only
 * output for CarPlay's sound. */
#ifndef CIC_AUDIO_H
#define CIC_AUDIO_H

#include <stddef.h>
#include <stdint.h>

enum audio_codec { AUDIO_AAC_LC, AUDIO_OPUS, AUDIO_LPCM, AUDIO_AAC_ELD };

struct audio;
struct audio_stream;
struct dra_out_cfg;

/* Starts the output: the DRA300 writer (audio_dra300.h: decoder 3, the jitter buffer and its
 * thread). NULL if it could not start (logged). */
struct audio *audio_start(const struct dra_out_cfg *cfg);
/* Plays out what the streams still hold, then closes the device. */
void audio_stop(struct audio *a);

/* Adds a stream. Streams overlap, each with its own codec and rate; one owns the output at a time
 * (audio_dsp.c). label names the stream in the log. */
struct audio_stream *audio_stream_open(struct audio *a, const char *label, enum audio_codec codec,
                                       int sample_rate, int channels);
/* Queues one packet as the stream delivers it: interleaved signed 16-bit
 * big-endian PCM, or one raw AAC-LC or AAC-ELD access unit, in sequence order (other
 * codecs are dropped at the open). An access unit is decoded in this call
 * (about 2 ms on the SH4, estimated). Never blocks: when the FIFO is full its
 * oldest frames are dropped. */
void audio_stream_packet(struct audio_stream *s, const uint8_t *data, size_t len);
/* Returns at once; what is queued still plays. */
void audio_stream_close(struct audio_stream *s);

#endif
