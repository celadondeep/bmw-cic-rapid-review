/* Opus packets <-> PCM (opus_codec.h). */
#include "opus_codec.h"

#include <stdlib.h>

#include "cp_log.h"
#include "opus.h"

#define TAG "opus"

/* 3: without the pitch pre-filter, which comes with 5 and more than doubles the cost on the SH4. */
#define ENC_COMPLEXITY 3

struct cp_opus_decoder {
    OpusDecoder *dec;
    int last_frames;               /* of the last packet decoded, at CP_OPUS_OUT_RATE */
};

struct cp_opus_decoder *cp_opus_decoder_open(void)
{
    int err = OPUS_OK;
    struct cp_opus_decoder *d = calloc(1, sizeof(*d));
    if (!d)
        return NULL;
    d->dec = opus_decoder_create(CP_OPUS_OUT_RATE, 1, &err);
    if (!d->dec) {
        LOGE(TAG, "decoder: %s", opus_strerror(err));
        free(d);
        return NULL;
    }
    return d;
}

void cp_opus_decoder_close(struct cp_opus_decoder *d)
{
    if (!d)
        return;
    opus_decoder_destroy(d->dec);
    free(d);
}

int cp_opus_decode(struct cp_opus_decoder *d, const uint8_t *data, size_t len, int16_t *out, int cap)
{
    int n;
    /* libopus takes an empty packet as a lost one: here it is an error, cp_opus_conceal is for the lost ones. */
    if (!data || len < 1 || len > 65535 || cap < CP_OPUS_MAX_FRAMES)
        return -1;
    n = opus_decode(d->dec, data, (opus_int32)len, out, cap, 0);
    if (n <= 0)
        return -1;
    d->last_frames = n;
    return n;
}

int cp_opus_conceal(struct cp_opus_decoder *d, int16_t *out, int cap)
{
    int n;
    if (d->last_frames <= 0 || d->last_frames > cap)
        return 0;
    n = opus_decode(d->dec, NULL, 0, out, d->last_frames, 0);
    return n > 0 ? n : 0;
}

struct cp_opus_encoder {
    OpusEncoder *enc;
    int frame, max_bytes;
};

struct cp_opus_encoder *cp_opus_encoder_open(int rate)
{
    /* Apple's receiver: 48 kbit/s up to 24 kHz, 96 at 48, and no packet larger than that rate gives in 20 ms
     * (AirPlayCommon.h kAirPlayAudioBitrateLowLatency*, kAudioCodecPropertyPacketSizeLimitForVBR). */
    const int bitrate = rate <= 24000 ? 48000 : 96000;
    int err = OPUS_OK;
    struct cp_opus_encoder *e;
    if (rate != 16000 && rate != 24000 && rate != 48000)
        return NULL;
    e = calloc(1, sizeof(*e));
    if (!e)
        return NULL;
    /* RESTRICTED_LOWDELAY is CELT only. VOIP would take SILK at this bit rate, which costs the SH4 nearly three times
     * as much and is no better for speech at 48 kbit/s. */
    e->enc = opus_encoder_create(rate, 1, OPUS_APPLICATION_RESTRICTED_LOWDELAY, &err);
    if (!e->enc || opus_encoder_ctl(e->enc, OPUS_SET_BITRATE(bitrate)) != OPUS_OK ||
        opus_encoder_ctl(e->enc, OPUS_SET_COMPLEXITY(ENC_COMPLEXITY)) != OPUS_OK) {
        LOGE(TAG, "encoder %d Hz: %s", rate, opus_strerror(err));
        cp_opus_encoder_close(e);
        return NULL;
    }
    e->frame = rate * CP_OPUS_PACKET_MS / 1000;
    e->max_bytes = bitrate / 8 * CP_OPUS_PACKET_MS / 1000;
    return e;
}

void cp_opus_encoder_close(struct cp_opus_encoder *e)
{
    if (!e)
        return;
    if (e->enc)
        opus_encoder_destroy(e->enc);
    free(e);
}

int cp_opus_encoder_frame(const struct cp_opus_encoder *e)
{
    return e->frame;
}

int cp_opus_encode(struct cp_opus_encoder *e, const int16_t *pcm, uint8_t *out, size_t cap)
{
    int n = opus_encode(e->enc, pcm, e->frame, out,
                        cap < (size_t)e->max_bytes ? (opus_int32)cap : e->max_bytes);
    return n > 0 ? n : -1;
}
