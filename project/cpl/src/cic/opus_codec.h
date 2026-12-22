/* Opus for wireless CarPlay's low-latency audio (streams 100 and 101, and the microphone), on libopus
 * (third_party/opus). Every call works on one mono packet. Decoding always gives 16 kHz, whatever rate the stream was
 * negotiated at: libopus decodes to any of its rates, and 16 kHz is what FABSDS and the prompt mixer take.
 * Not thread-safe: one thread at a time per decoder or encoder. */
#ifndef OPUS_CODEC_H
#define OPUS_CODEC_H

#include <stddef.h>
#include <stdint.h>

#define CP_OPUS_OUT_RATE 16000
#define CP_OPUS_MAX_FRAMES 1920     /* the longest Opus packet, 120 ms, at CP_OPUS_OUT_RATE */
#define CP_OPUS_PACKET_MS 20        /* what we send; Apple's kAudioMillisecondsPerPacket_Opus */
#define CP_OPUS_MAX_PACKET 240      /* the largest packet cp_opus_encode writes */
/* Stack a thread needs for these calls, with room to spare (measured on SH4 code: encoder 20 KB, decoder 8 KB). */
#define CP_OPUS_STACK (128 * 1024)

struct cp_opus_decoder;
/* NULL without memory. */
struct cp_opus_decoder *cp_opus_decoder_open(void);
void cp_opus_decoder_close(struct cp_opus_decoder *d);
/* One packet to 16 kHz mono. cap must be CP_OPUS_MAX_FRAMES or more. Samples written, or -1 if it is not an Opus
 * packet (nothing is written, the decoder goes on with the next one). */
int cp_opus_decode(struct cp_opus_decoder *d, const uint8_t *data, size_t len, int16_t *out, int cap);
/* In place of one lost packet: the sound before it carried on, fading, as long as the last packet was. Samples
 * written; 0 if nothing was decoded before. */
int cp_opus_conceal(struct cp_opus_decoder *d, int16_t *out, int cap);

struct cp_opus_encoder;
/* rate: the negotiated one, 16000, 24000 or 48000. NULL on another or without memory. */
struct cp_opus_encoder *cp_opus_encoder_open(int rate);
void cp_opus_encoder_close(struct cp_opus_encoder *e);
/* Samples of one packet at the encoder's rate (20 ms): what cp_opus_encode takes, and what the packet adds to the RTP
 * timestamp. */
int cp_opus_encoder_frame(const struct cp_opus_encoder *e);
/* One frame to one packet of at most CP_OPUS_MAX_PACKET bytes. Its length, or -1. */
int cp_opus_encode(struct cp_opus_encoder *e, const int16_t *pcm, uint8_t *out, size_t cap);

#endif
