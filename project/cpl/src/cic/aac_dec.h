/* AAC decoder: raw access units (no ADTS) in, interleaved native S16 out. AAC-LC is CarPlay's compressed media
 * (stream 102 over Wi-Fi, buffered stream 103); AAC-ELD with 480 samples a unit is what iOS sends as the sound of
 * AirPlay screen mirroring (44.1 kHz stereo, AudioSpecificConfig f8 e8 50 00). A thin layer over FAAD2
 * (third_party/faad2, float, AAC-LC and, by patches/faad2-2.11.4-aac-eld.patch, AAC-ELD).
 * One instance per stream; not thread safe. */
#ifndef CIC_AAC_DEC_H
#define CIC_AAC_DEC_H

#include <stddef.h>
#include <stdint.h>

enum aac_dec_type { AAC_DEC_LC, AAC_DEC_ELD };

#define AAC_DEC_FRAMES 1024            /* PCM frames per access unit: AAC-LC, and the most there are */
#define AAC_DEC_ELD_FRAMES 480         /* AAC-ELD */

struct aac_dec;

/* 44100 or 48000 Hz, 1 or 2 channels, as SETUP names them (the phone sends no AudioSpecificConfig).
 * NULL: another format, or no memory. */
struct aac_dec *aac_dec_open(enum aac_dec_type type, int sample_rate, int channels);

/* PCM frames per access unit of d. */
int aac_dec_frames(const struct aac_dec *d);

/* Decodes one access unit. Returns the PCM frames in *pcm (interleaved, the open's channel count,
 * valid until the next call): aac_dec_frames, or, AAC-LC only, 0 for the first unit after the open or
 * a reset (its first half has no predecessor to overlap with). < 0: the unit is damaged, nothing decoded;
 * the next good one decodes again. */
int aac_dec_run(struct aac_dec *d, const uint8_t *au, size_t len, const int16_t **pcm);

/* Stands in for one lost access unit: an empty one is decoded, so the sound fades out over the last
 * good unit's overlap and the next one fades in, and time goes on. Same return as aac_dec_run. */
int aac_dec_conceal(struct aac_dec *d, const int16_t **pcm);

/* The next unit does not follow the last one (flush, seek, another stream played meanwhile). */
void aac_dec_reset(struct aac_dec *d);

/* FAAD2's message for the last aac_dec_run that returned < 0. */
const char *aac_dec_error(const struct aac_dec *d);

void aac_dec_close(struct aac_dec *d);

#endif
