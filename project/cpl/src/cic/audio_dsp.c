/* CarPlay audio -> the DRA300's decoder 3 (implements audio.h): the only path for CarPlay's sound.
 *
 * The stream rules live here; audio_dra300.c is the jitter buffer and writer that feeds decoder 3
 * (WAVE 48 kHz / 16 bit / 2 ch):
 *   - streams that play: LPCM 8..96 kHz mono or stereo, AAC-LC and AAC-ELD 44.1 / 48 kHz mono or stereo
 *     (decoded here, aac_dec.h, but for stereo AAC-LC: below). 48 kHz goes straight in, other rates
 *     are resampled to 48 kHz stereo; mono is doubled to stereo. Over the cable the phone sends its media as LPCM 48 kHz
 *     stereo big-endian S16 on stream 100 (audio.h), over Wi-Fi as AAC-LC on 102. AAC-ELD is the
 *     sound of AirPlay screen mirroring (CarPlay is never offered it). Everything else
 *     (Opus, > 2 ch) is dropped with one log line when it opens: decoder 3 takes WAVE only
 *     (dra300_pcm's guard);
 *   - AAC-LC stereo at 44.1 / 48 kHz is decoded by decoder 3 itself: the stream's units go to it as they are
 *     (dra_out_push_aac), and no decoder is made here; mono AAC-LC and AAC-ELD are decoded here (aac_dec.h);
 *   - one stream at a time owns the output. A stream that sends a packet takes it if nobody owns
 *     it, if the owner has sent nothing for OWNER_IDLE_US, or if it ranks higher: main audio 100
 *     (calls, Siri) over alt audio 101 (prompts) over media (102, 103, and 100/101 with audioType
 *     "media"). Each change of owner restarts the DRA300 FIFO (the old owner's rest is dropped);
 *   - audio_dsp_flush (dsp_hooks.h) does the same for the owner (buffered audio paused, flushed or
 *     seeking);
 *   - prompts never come here: voice_qnx.c plays them on FABNavi under connection 0x58 and the CIC mixes them over
 *     decoder 3.
 * There is no other output: cicaalive sends the DM642 no audio track for CarPlay. */
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aac_dec.h"
#include "cp_log.h"
#include "dsp_hooks.h"
#include "dsp_ring.h"
#include "pcm_resample.h"
#include "audio.h"
#include "audio_dra300.h"

#define TAG "audio-dsp"

#define OUT_RATE DRA_RATE        /* what decoder 3 is started with: WAVE 48 kHz stereo */
#define OUT_CHANNELS 2
#define PCM_RATE_MIN 8000
#define PCM_RATE_MAX 96000
#define RS_IN_MAX 256u           /* input frames per resample chunk (bounds scratch size) */
#define OWNER_IDLE_US 500000u
#define PCM_GAP_US 100000u
#define PCM_GAP_LOG_US 10000000u
#define AAC_BAD_LOG_EVERY 100u

struct audio {
    struct dra_out *dra;
    pthread_mutex_t lock;
    struct audio_stream *owner;
    unsigned long switches;
};

struct audio_stream {
    struct audio *audio;
    char label[40];
    const char *codec;           /* for the log */
    int plays;                   /* 0: dropped (format) */
    struct aac_dec *aac;         /* AAC-LC, AAC-ELD: the decoder; NULL: LPCM, or on_dsp */
    int on_dsp;                  /* AAC-LC that the DSP decodes */
    int rate;
    int channels;
    int rank;                    /* higher takes the output from lower */
    struct pcm_resampler *rs[2]; /* non-NULL only when rate != OUT_RATE */
    int16_t *rs_in[2];           /* RS_IN_MAX samples per channel */
    int16_t *rs_out[2];          /* rs_out_cap samples per channel */
    int rs_out_cap;
    uint64_t last_us, gap_log_us;
    unsigned long packets, written, skipped, bad, flushes, gaps, concealed;
    uint64_t dec_us, dec_max_us; /* AAC: decode, resample and FIFO write; only with the log on */
    unsigned long long frames;   /* 48 kHz stereo frames into the DRA300 FIFO */
};

static const char *const codec_names[] = {"AAC-LC", "Opus", "LPCM", "AAC-ELD"};

struct audio *audio_start(const struct dra_out_cfg *cfg)
{
    struct audio *a;
    if (!cfg)
        return NULL;
    a = calloc(1, sizeof(*a));
    if (!a)
        return NULL;
    a->dra = dra_out_start(cfg);
    if (!a->dra) {
        LOGE(TAG, "[audio-dsp.no_output] the DRA300 writer did not start: no CarPlay sound (no other path)");
        free(a);
        return NULL;
    }
    pthread_mutex_init(&a->lock, NULL);
    LOGI(TAG, "output: LPCM %d..%d Hz, AAC-LC and AAC-ELD 44100/48000 Hz, 1..2 ch (to %d Hz stereo), goes to the "
              "DRA300's decoder 3, anything else is dropped",
         PCM_RATE_MIN, PCM_RATE_MAX, OUT_RATE);
    return a;
}

void audio_stop(struct audio *a)
{
    if (!a)
        return;
    pthread_mutex_lock(&a->lock);
    a->owner = NULL;
    pthread_mutex_unlock(&a->lock);
    dra_out_stop(a->dra);
    LOGI(TAG, "stopped after %lu owner changes", a->switches);
    pthread_mutex_destroy(&a->lock);
    free(a);
}

/* cicplay.c labels streams "stream <type> <audioType>". Media ranks lowest
 * whatever its stream type (the phone puts LPCM media on 100). */
static int rank_of(const char *label)
{
    int type = 0;
    char audio_type[24] = "";
    if (!label || sscanf(label, "stream %d %23s", &type, audio_type) < 1)
        return 0;
    if (!strcmp(audio_type, "media") && type >= 100 && type <= 103)
        return 1;
    return type == 100 ? 3 : type == 101 ? 2 : type == 102 || type == 103 ? 1 : 0;
}

static void stream_free_resampler(struct audio_stream *s)
{
    int c;
    for (c = 0; c < 2; c++) {
        pcm_resampler_free(s->rs[c]);
        free(s->rs_in[c]);
        free(s->rs_out[c]);
        s->rs[c] = NULL;
        s->rs_in[c] = NULL;
        s->rs_out[c] = NULL;
    }
    s->rs_out_cap = 0;
}

/* One resampler per channel, s->rate -> 48 kHz. 0, or -1 (what was made is the caller's to free). */
static int stream_alloc_resampler(struct audio_stream *s)
{
    int c;
    for (c = 0; c < s->channels; c++) {
        s->rs[c] = pcm_resampler_new(s->rate, OUT_RATE);
        if (!s->rs[c])
            return -1;
    }
    s->rs_out_cap = pcm_resampler_max_out(s->rs[0], (int)RS_IN_MAX);
    if (s->rs_out_cap <= 0)
        return -1;
    for (c = 0; c < s->channels; c++) {
        s->rs_in[c] = malloc(sizeof(int16_t) * RS_IN_MAX);
        s->rs_out[c] = malloc(sizeof(int16_t) * (size_t)s->rs_out_cap);
        if (!s->rs_in[c] || !s->rs_out[c])
            return -1;
    }
    return 0;
}

struct audio_stream *audio_stream_open(struct audio *a, const char *label, enum audio_codec codec,
                                       int sample_rate, int channels)
{
    struct audio_stream *s;
    const char *name = (unsigned)codec < sizeof(codec_names) / sizeof(codec_names[0]) ? codec_names[codec] : "?";
    int rs_failed = 0;
    if (!a)
        return NULL;
    s = calloc(1, sizeof(*s));
    if (!s)
        return NULL;
    s->audio = a;
    snprintf(s->label, sizeof(s->label), "%s", label ? label : "stream ?");
    s->rank = rank_of(label);
    s->codec = name;
    s->rate = sample_rate;
    s->channels = channels;
    if (codec == AUDIO_LPCM) {
        s->plays = (channels == 1 || channels == 2) && sample_rate >= PCM_RATE_MIN && sample_rate <= PCM_RATE_MAX;
    } else if (codec == AUDIO_AAC_LC && channels == 2 && dra_out_takes_aac(a->dra, sample_rate)) {
        s->plays = s->on_dsp = 1;
    } else if (codec == AUDIO_AAC_LC || codec == AUDIO_AAC_ELD) {
        s->aac = aac_dec_open(codec == AUDIO_AAC_LC ? AAC_DEC_LC : AAC_DEC_ELD, sample_rate, channels);
        s->plays = s->aac != NULL;
    }
    if (s->plays && !s->on_dsp && sample_rate != OUT_RATE && stream_alloc_resampler(s) != 0) {
        stream_free_resampler(s);
        s->plays = 0;
        rs_failed = 1;
    }
    if (s->on_dsp)
        LOGI(TAG, "%s: %s %d Hz %d ch -> DRA300 as it is, decoded there (rank %d)", s->label, name,
             sample_rate, channels, s->rank);
    else if (s->plays)
        LOGI(TAG, "%s: %s %d Hz %d ch -> DRA300 as PCM S16 stereo (rank %d)%s%s%s", s->label, name, sample_rate,
             channels, s->rank, s->aac ? ", decoded on the SH4" : "", s->rs[0] ? ", resampled to 48000 Hz" : "",
             channels == 1 ? ", mono doubled" : "");
    else if (rs_failed)
        LOGE(TAG, "[audio-dsp.resampler] %s: %s %d Hz %d ch dropped: resampler init failed", s->label, name,
             sample_rate, channels);
    else if (codec == AUDIO_LPCM)
        LOGW(TAG, "[audio-dsp.format] %s: %s %d Hz %d ch dropped: the DRA300 path takes %d..%d Hz 1..2 ch",
             s->label, name, sample_rate, channels, PCM_RATE_MIN, PCM_RATE_MAX);
    else if (codec == AUDIO_AAC_LC || codec == AUDIO_AAC_ELD)
        LOGW(TAG, "[audio-dsp.format] %s: %s %d Hz %d ch dropped: the decoder takes 44100/48000 Hz 1..2 ch (or had no "
                  "memory)",
             s->label, name, sample_rate, channels);
    else
        LOGW(TAG, "[audio-dsp.format] %s: %s %d Hz %d ch dropped: the DRA300 path plays LPCM, AAC-LC and AAC-ELD",
             s->label, name, sample_rate, channels);
    return s;
}

/* Resamples the n frames in s->rs_in (n <= RS_IN_MAX) to 48 kHz stereo into the DRA300 FIFO.
 * Returns the 48 kHz frames; first (if not NULL) gets the first of them, when there is one. */
static size_t push_resampled(struct audio_stream *s, size_t n, int16_t *first)
{
    const int16_t *l = s->rs_out[0], *r = s->rs_out[s->channels - 1];
    int out = pcm_resampler_run(s->rs[0], s->rs_in[0], (int)n, s->rs_out[0], s->rs_out_cap);
    if (s->channels == 2) {
        int out_r = pcm_resampler_run(s->rs[1], s->rs_in[1], (int)n, s->rs_out[1], s->rs_out_cap);
        if (out_r < out)
            out = out_r;
    }
    if (out <= 0)
        return 0;
    if (first) {
        first[0] = l[0];
        first[1] = r[0];
    }
    dra_out_push_lr(s->audio->dra, l, r, (size_t)out);
    return (size_t)out;
}

/* LPCM, interleaved S16 big-endian, into the FIFO. Returns the 48 kHz frames. */
static size_t put_lpcm(struct audio_stream *s, const uint8_t *be, size_t frames, int16_t first[2])
{
    size_t off, n, i, total = 0;
    if (!s->rs[0]) {
        const uint8_t *r = s->channels == 2 ? be + 2 : be;
        first[0] = (int16_t)(uint16_t)(be[0] << 8 | be[1]);
        first[1] = (int16_t)(uint16_t)(r[0] << 8 | r[1]);
        dra_out_push_be(s->audio->dra, be, frames, s->channels);
        return frames;
    }
    for (off = 0; off < frames; off += n) {
        n = frames - off < RS_IN_MAX ? frames - off : RS_IN_MAX;
        for (i = 0; i < n; i++) {
            const uint8_t *p = be + (off + i) * 2u * (size_t)s->channels;
            s->rs_in[0][i] = (int16_t)(uint16_t)(p[0] << 8 | p[1]);
            if (s->channels == 2)
                s->rs_in[1][i] = (int16_t)(uint16_t)(p[2] << 8 | p[3]);
        }
        total += push_resampled(s, n, total ? NULL : first);
    }
    return total;
}

/* Decoded PCM, interleaved native S16, into the FIFO. Returns the 48 kHz frames. */
static size_t put_native(struct audio_stream *s, const int16_t *pcm, size_t frames, int16_t first[2])
{
    int16_t left[RS_IN_MAX], right[RS_IN_MAX];
    const size_t ch = (size_t)s->channels;
    size_t off, n, i, total = 0;
    for (off = 0; off < frames; off += n) {
        int16_t *l = s->rs[0] ? s->rs_in[0] : left, *r = s->rs[0] ? s->rs_in[ch - 1] : right;
        n = frames - off < RS_IN_MAX ? frames - off : RS_IN_MAX;
        for (i = 0; i < n; i++) {
            l[i] = pcm[(off + i) * ch];
            r[i] = pcm[(off + i) * ch + ch - 1];
        }
        if (s->rs[0]) {
            total += push_resampled(s, n, total ? NULL : first);
        } else {
            if (!total) {
                first[0] = l[0];
                first[1] = r[0];
            }
            dra_out_push_lr(s->audio->dra, l, r, n);
            total += n;
        }
    }
    return total;
}

/* One access unit (au NULL: a lost one, concealed) into the FIFO. Returns the 48 kHz frames. */
static size_t put_aac(struct audio_stream *s, const uint8_t *au, size_t len, int16_t first[2])
{
    const int16_t *pcm;
    const uint64_t t0 = CP_LOG_ON(CP_LOG_INFO) ? dsp_now_us() : 0;
    size_t out;
    int n = au ? aac_dec_run(s->aac, au, len, &pcm) : aac_dec_conceal(s->aac, &pcm);
    if (n < 0) {
        if (s->bad++ % AAC_BAD_LOG_EVERY == 0)
            LOGW(TAG, "[audio-dsp.aac] %s: access unit %lu (%lu bytes) not decoded: %s (%lu so far); concealed",
                 s->label, s->packets, (unsigned long)len, aac_dec_error(s->aac), s->bad);
        n = aac_dec_conceal(s->aac, &pcm);
        if (n < 0)
            return 0;
    }
    out = n > 0 ? put_native(s, pcm, (size_t)n, first) : 0;
    if (t0) {
        const uint64_t us = dsp_now_us() - t0;
        s->dec_us += us;
        if (us > s->dec_max_us)
            s->dec_max_us = us;
    }
    return out;
}

/* One access unit (au NULL: a lost one) for the DSP's decoder. Returns its length in 48 kHz frames. */
static size_t put_unit(struct audio_stream *s, const uint8_t *au, size_t len)
{
    dra_out_push_aac(s->audio->dra, s->rate, au, len);
    return (size_t)(AAC_DEC_FRAMES * OUT_RATE / s->rate);
}

/* a->lock held. s takes the output if the rules (top of the file) let it. 1: it has it. */
static int take_output(struct audio_stream *s, uint64_t now)
{
    struct audio *a = s->audio;
    if (a->owner == s)
        return 1;
    if (a->owner && s->rank <= a->owner->rank && now - a->owner->last_us <= OWNER_IDLE_US)
        return 0;
    LOGI(TAG, "%s takes the output%s%s", s->label, a->owner ? " from " : "", a->owner ? a->owner->label : "");
    a->owner = s;
    a->switches++;
    aac_dec_reset(s->aac);               /* units skipped meanwhile: no overlap with the last one decoded */
    dra_out_restart(a->dra, s->label);   /* the old owner's rest is dropped */
    return 1;
}

void audio_stream_packet(struct audio_stream *s, const uint8_t *data, size_t len)
{
    struct audio *a;
    uint64_t now;
    size_t frames = 0;
    if (!s)
        return;
    s->packets++;
    if (!s->plays)
        return;
    if (s->aac || s->on_dsp) {
        if (!data || !len) {
            s->bad++;
            return;
        }
    } else {
        const size_t frame_bytes = (size_t)s->channels * 2;
        frames = data ? len / frame_bytes : 0;
        if (!frames || len % frame_bytes) {
            if (s->bad++ == 0)
                LOGW(TAG, "%s: LPCM packet of %lu bytes is not whole %d-channel S16 frames: %s", s->label,
                     (unsigned long)len, s->channels, frames ? "the partial frame is dropped" : "dropped");
            if (!frames)
                return;
        }
    }
    a = s->audio;
    now = dsp_now_us();
    pthread_mutex_lock(&a->lock);
    if (take_output(s, now)) {
        int16_t first[2] = {0, 0};
        size_t out;
        if (s->written && now - s->last_us > PCM_GAP_US && now - s->last_us <= OWNER_IDLE_US) {
            s->gaps++;
            if (s->gaps == 1 || now - s->gap_log_us > PCM_GAP_LOG_US) {
                s->gap_log_us = now;
                LOGI(TAG, "%s: %lu ms without packets (gap %lu): the DRA300 FIFO covers its target", s->label,
                     (unsigned long)((now - s->last_us) / 1000), s->gaps);
            }
        }
        out = s->on_dsp ? put_unit(s, data, len)
              : s->aac  ? put_aac(s, data, len, first)
                        : put_lpcm(s, data, frames, first);
        if (!s->frames && out && s->on_dsp)
            LOGI(TAG, "%s: first unit for the DRA300's decoder: %lu bytes", s->label, (unsigned long)len);
        else if (!s->frames && out)
            LOGI(TAG, "%s: first PCM into the DRA300 FIFO: %lu bytes = %lu frames at %d Hz, first L/R %d %d", s->label,
                 (unsigned long)len, (unsigned long)out, OUT_RATE, first[0], first[1]);
        s->frames += out;
        s->written++;
    } else {
        s->skipped++;
    }
    s->last_us = now;
    pthread_mutex_unlock(&a->lock);
}

void audio_dsp_lost(struct audio_stream *s, unsigned count)
{
    struct audio *a;
    int16_t first[2];
    if (!s || (!s->aac && !s->on_dsp))
        return;
    a = s->audio;
    pthread_mutex_lock(&a->lock);
    if (a->owner == s) {
        s->concealed += count;
        while (count--)
            s->frames += s->on_dsp ? put_unit(s, NULL, 0) : put_aac(s, NULL, 0, first);
    }
    pthread_mutex_unlock(&a->lock);
}

void audio_dsp_flush(struct audio_stream *s)
{
    struct audio *a;
    if (!s)
        return;
    a = s->audio;
    pthread_mutex_lock(&a->lock);
    s->flushes++;
    if (a->owner == s) {
        LOGI(TAG, "%s: flush %lu", s->label, s->flushes);
        aac_dec_reset(s->aac);
        dra_out_restart(a->dra, "flush");
    } else {
        LOGI(TAG, "%s: flush %lu while not owning the output", s->label, s->flushes);
    }
    pthread_mutex_unlock(&a->lock);
}

void audio_stream_close(struct audio_stream *s)
{
    struct audio *a;
    if (!s)
        return;
    a = s->audio;
    pthread_mutex_lock(&a->lock);
    if (a->owner == s)
        a->owner = NULL;          /* what the FIFO holds still plays */
    pthread_mutex_unlock(&a->lock);
    if (s->plays)
        LOGI(TAG, "%s closed: %lu packets, %lu to the DRA300 (%llu ms of PCM), %lu skipped for another stream, %lu bad, "
                  "%lu gaps over 100 ms, %lu flushes",
             s->label, s->packets, s->written, s->frames * 1000u / OUT_RATE, s->skipped, s->bad, s->gaps,
             s->flushes);
    else
        LOGI(TAG, "%s closed: %lu packets dropped (format)", s->label, s->packets);
    if (s->aac && s->written)
        LOGI(TAG, "%s: %s decode avg %lu us, max %lu us a unit (of %d us), %lu lost units concealed", s->label,
             s->codec, (unsigned long)(s->dec_us / (s->written + s->concealed)), (unsigned long)s->dec_max_us,
             aac_dec_frames(s->aac) * 1000000 / s->rate, s->concealed);
    stream_free_resampler(s);
    aac_dec_close(s->aac);
    free(s);
}
