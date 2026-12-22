/* Windowed-sinc polyphase PCM resampler (mono S16, arbitrary rate pair up to
 * 192 kHz with <= 512 output phases). Shared by voice_qnx.c (to/from 16 kHz)
 * and audio_dsp.c (non-48 kHz LPCM -> 48 kHz DSP PCMV). Header-only static
 * helpers so standalone host tests need no extra link unit. */
#ifndef CIC_PCM_RESAMPLE_H
#define CIC_PCM_RESAMPLE_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define PCM_RS_ZERO_CROSSINGS 8        /* filter half-width, in samples of the lower rate */
#define PCM_RS_MAX_PHASES 512
#define PCM_RS_MAX_TAPS 128
#define PCM_RS_CHUNK 1024
#define PCM_RS_Q 14                    /* coefficients: 1.0 = 16384 */
#define PCM_RS_PI 3.14159265358979323846

struct pcm_resampler {
    int copy;                      /* in == out */
    int L, M, taps;                /* out = in * L / M */
    int16_t *coef;                 /* L phases x taps; phase p, tap j multiplies x[n - j] */
    int16_t *buf;                  /* taps - 1 samples of history, then new input */
    int buf_len, buf_cap;
    int n_rel, p;                  /* next output: input index in buf, phase */
};

static int16_t pcm_rs_sat16(int32_t v)
{
    return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

static int pcm_rs_gcd(int a, int b)
{
    while (b) {
        int t = a % b;
        a = b;
        b = t;
    }
    return a;
}

static void pcm_resampler_free(struct pcm_resampler *r)
{
    if (!r)
        return;
    free(r->coef);
    free(r->buf);
    free(r);
}

static struct pcm_resampler *pcm_resampler_new(int in_rate, int out_rate)
{
    struct pcm_resampler *r;
    int g, lower, p, j;
    double fc, fs_up, center;
    if (in_rate < 1000 || out_rate < 1000 || in_rate > 192000 || out_rate > 192000)
        return NULL;
    r = calloc(1, sizeof(*r));
    if (!r)
        return NULL;
    if (in_rate == out_rate) {
        r->copy = 1;
        return r;
    }
    g = pcm_rs_gcd(in_rate, out_rate);
    r->L = out_rate / g;
    r->M = in_rate / g;
    if (r->L > PCM_RS_MAX_PHASES) {
        free(r);
        return NULL;
    }
    lower = in_rate < out_rate ? in_rate : out_rate;
    r->taps = (int)ceil(2.0 * PCM_RS_ZERO_CROSSINGS * in_rate / lower);
    if (r->taps > PCM_RS_MAX_TAPS)
        r->taps = PCM_RS_MAX_TAPS;
    if (r->taps < 4)
        r->taps = 4;
    r->coef = malloc(sizeof(int16_t) * (size_t)r->L * (size_t)r->taps);
    r->buf_cap = r->taps - 1 + PCM_RS_CHUNK;
    r->buf = calloc((size_t)r->buf_cap, sizeof(int16_t));
    if (!r->coef || !r->buf) {
        pcm_resampler_free(r);
        return NULL;
    }
    /* Prototype low-pass at in_rate * L: cutoff 0.45 of the lower rate
     * (0.9 of its Nyquist), Blackman window over taps * L points. Each
     * phase is normalised to unity gain at DC. */
    fc = 0.45 * lower;
    fs_up = (double)in_rate * r->L;
    {
        int n_total = r->taps * r->L;
        center = (n_total - 1) / 2.0;
        for (p = 0; p < r->L; p++) {
            double h[PCM_RS_MAX_TAPS], sum = 0;
            for (j = 0; j < r->taps; j++) {
                int i = j * r->L + p;
                double t = (i - center) * 2.0 * fc / fs_up;
                double sinc = t == 0 ? 1.0 : sin(PCM_RS_PI * t) / (PCM_RS_PI * t);
                double w = 0.42 - 0.5 * cos(2 * PCM_RS_PI * i / (n_total - 1)) +
                           0.08 * cos(4 * PCM_RS_PI * i / (n_total - 1));
                h[j] = sinc * w;
                sum += h[j];
            }
            for (j = 0; j < r->taps; j++) {
                double c = sum != 0 ? h[j] / sum : 0;
                r->coef[p * r->taps + j] = (int16_t)floor(c * (1 << PCM_RS_Q) + 0.5);
            }
        }
    }
    r->buf_len = r->taps - 1;      /* zeros as history */
    r->n_rel = r->taps - 1;
    r->p = 0;
    return r;
}

static int pcm_resampler_max_out(const struct pcm_resampler *r, int n)
{
    if (!r || n <= 0)
        return 0;
    if (r->copy)
        return n;
    return (int)(((int64_t)n * r->L) / r->M) + 2;
}

static int pcm_resampler_run(struct pcm_resampler *r, const int16_t *in, int n, int16_t *out, int cap)
{
    int w = 0;
    if (!r || n <= 0 || cap <= 0)
        return 0;
    if (r->copy) {
        int m = n < cap ? n : cap;
        memcpy(out, in, sizeof(int16_t) * (size_t)m);
        return m;
    }
    while (n > 0) {
        int take = r->buf_cap - r->buf_len, drop;
        if (take > n)
            take = n;
        if (take <= 0)
            break;
        memcpy(r->buf + r->buf_len, in, sizeof(int16_t) * (size_t)take);
        r->buf_len += take;
        in += take;
        n -= take;
        while (r->n_rel < r->buf_len && w < cap) {
            const int16_t *c = r->coef + r->p * r->taps;
            const int16_t *x = r->buf + r->n_rel;
            int32_t acc = 0;
            int j;
            for (j = 0; j < r->taps; j++)
                acc += (int32_t)c[j] * x[-j];
            out[w++] = pcm_rs_sat16((acc + (1 << (PCM_RS_Q - 1))) >> PCM_RS_Q);
            r->p += r->M;
            r->n_rel += r->p / r->L;
            r->p %= r->L;
        }
        /* Keep taps - 1 samples of history before the next output. */
        drop = r->n_rel - (r->taps - 1);
        if (drop > r->buf_len)
            drop = r->buf_len;
        if (drop > 0) {
            memmove(r->buf, r->buf + drop, sizeof(int16_t) * (size_t)(r->buf_len - drop));
            r->buf_len -= drop;
            r->n_rel -= drop;
        }
        if (w >= cap)
            break;
    }
    return w;
}

#endif
