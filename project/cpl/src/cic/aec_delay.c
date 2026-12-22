/* The echo delay tracker (aec_delay.h). */
#include "aec_delay.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "aac_fb.h"
#include "aec_fast.h"

#define DEC 4                       /* 16 kHz -> 4 kHz */
#define TAPS 63                     /* the decimation's low-pass, cut at 1.8 kHz */
#define LINE (TAPS + 1 + 256)       /* samples of its input kept in one go: a multiple of DEC, as TAPS + 1 */
#define WIN 8000                    /* 2 s at 4 kHz */
#define HOP 4000                    /* an estimate a second */
#define HOP_SEEK 2000               /* ... every 0.5 s until the echo is found, from 1 s of sound on (WIN / 2) */
#define NFFT 16384                  /* >= WIN + 2 * MAXLAG: no wrap within the lags looked at */
#define MAXLAG 2400                 /* 600 ms at 4 kHz */
#define BAND_LO 150                 /* Hz: below, road rumble; above BAND_HI the 4 kHz signal ends (and a call's audio, */
#define BAND_HI 1900                /* 8 kHz on the wire, has nothing past 4 kHz; whitened empty bins make a false peak) */
#define REF_RMS_MIN 150.0f          /* the reference must carry sound in the window */
#define CONF_MIN 8.0f               /* peak over mean |correlation|: typically 11..60 on far-end speech windows */
#define AGREE 16                    /* 4 ms: two estimates this close agree */
#define CONF_ONE 14.0f              /* not found yet: accept a single high-confidence estimate immediately rather than
                                       waiting several seconds for two agreeing ones while echo passes through */
#define DRIFT_MAX 160               /* 40 ms: once trusted, a move this small is taken at once (drift); larger ones need
                                       two estimates that agree (a timeline placed again after an xrun) */

typedef struct {
    float re, im;
} cpx;

struct aec_delay {
    float *h;                       /* a 0, then the TAPS values */
    float *line_m, *line_r;         /* the last samples at 16 kHz, n_line of them */
    int n_line;
    cpx win[WIN];                   /* ring of the last WIN decimated samples: (mic, reference) */
    int wpos, filled, since;
    struct aec_fft fft;
    cpx *a, *b;                     /* NFFT each */
    cpx s[NFFT / 2];                /* smoothed cross-spectrum (band bins only) */
    int have_s;
    /* decision */
    int locked, delay4, prev4, have_prev, last4;
    float conf;
    unsigned long estimates, rejected, quiet;
};

struct aec_delay *aec_delay_new(void)
{
    struct aec_delay *d = calloc(1, sizeof(*d));
    int i;
    if (!d)
        return NULL;
    d->h = aac_fb_alloc(sizeof(float) * (TAPS + 1));
    d->line_m = aac_fb_alloc(sizeof(float) * LINE);
    d->line_r = aac_fb_alloc(sizeof(float) * LINE);
    d->a = aac_fb_alloc(sizeof(cpx) * NFFT);
    d->b = aac_fb_alloc(sizeof(cpx) * NFFT);
    if (!d->h || !d->line_m || !d->line_r || !d->a || !d->b || aec_fft_open(&d->fft, NFFT) != 0) {
        aec_delay_free(d);
        return NULL;
    }
    memset(d->line_m, 0, sizeof(float) * LINE);
    memset(d->line_r, 0, sizeof(float) * LINE);
    d->n_line = TAPS + 1;
    d->h[0] = 0;
    for (i = 0; i < TAPS; i++) {   /* windowed sinc, cut-off 1800 Hz at 16 kHz, unity gain at DC */
        double x = i - (TAPS - 1) / 2.0, fc = 1800.0 / 16000.0;
        double s = x == 0 ? 2 * fc : sin(2 * M_PI * fc * x) / (M_PI * x);
        d->h[i + 1] = (float)(s * (0.54 - 0.46 * cos(2 * M_PI * i / (TAPS - 1))));
    }
    {
        double sum = 0;
        for (i = 0; i < TAPS; i++)
            sum += d->h[i + 1];
        for (i = 0; i < TAPS; i++)
            d->h[i + 1] = (float)(d->h[i + 1] / sum);
    }
    return d;
}

void aec_delay_free(struct aec_delay *d)
{
    if (!d)
        return;
    aac_fb_free(d->h);
    aac_fb_free(d->line_m);
    aac_fb_free(d->line_r);
    aac_fb_free(d->a);
    aac_fb_free(d->b);
    aec_fft_close(&d->fft);
    free(d);
}

static int iabs(int v)
{
    return v < 0 ? -v : v;
}

/* Correlation over the window; 1 when an estimate was made. */
static int estimate(struct aec_delay *d)
{
    int i, k, lo = BAND_LO * NFFT / 4000, hi = BAND_HI * NFFT / 4000, best = 0;
    float e = 0, peak = -1e30f, mean = 0;
    const cpx *z;                   /* aec_fft_run's sign is the other one: value k of the transform is z[-k] */
    for (i = 0; i < WIN; i++)
        e += d->win[i].im * d->win[i].im;
    if (sqrtf(e / WIN) < REF_RMS_MIN) {
        d->quiet++;
        return 0;
    }
    /* both windows in one FFT: z = mic + i ref, oldest first */
    memcpy(d->a, d->win + d->wpos, sizeof(cpx) * (size_t)(WIN - d->wpos));
    memcpy(d->a + WIN - d->wpos, d->win, sizeof(cpx) * (size_t)d->wpos);
    memset(d->a + WIN, 0, sizeof(cpx) * (NFFT - WIN));
    z = (const cpx *)aec_fft_run(&d->fft, &d->a->re, &d->b->re);
    /* whitened, band only, Hermitian, into a; the inverse as conj(fft(conj)). z may be a: each k reads z[k] and z[NFFT - k]
     * before it writes a[k] and a[NFFT - k], and no other k reads them */
    memset(d->a, 0, sizeof(cpx) * (size_t)lo);
    memset(d->a + hi + 1, 0, sizeof(cpx) * (size_t)(NFFT - 2 * hi - 1));
    memset(d->a + NFFT - lo + 1, 0, sizeof(cpx) * (size_t)(lo - 1));
    for (k = lo; k <= hi; k++) {   /* floats, not cpx: gcc keeps those in integer registers */
        const float zr = z[NFFT - k].re, zi = z[NFFT - k].im, cr = z[k].re, ci = -z[k].im;
        const float mr = (zr + cr) / 2, mi = (zi + ci) / 2;
        const float rr = (zi - ci) / 2, ri = -(zr - cr) / 2;   /* (zk - conj z[k]) / 2i */
        float sr = mr * rr + mi * ri, si = mi * rr - mr * ri;   /* m conj(r) */
        float mag;
        if (d->have_s) {
            sr = 0.5f * d->s[k].re + 0.5f * sr;
            si = 0.5f * d->s[k].im + 0.5f * si;
        }
        d->s[k].re = sr;
        d->s[k].im = si;
        mag = sqrtf(sr * sr + si * si) + 1e-9f;
        sr /= mag;
        si /= mag;
        d->a[k].re = sr;
        d->a[k].im = -si;
        d->a[NFFT - k].re = sr;
        d->a[NFFT - k].im = si;
    }
    d->have_s = 1;
    z = (const cpx *)aec_fft_run(&d->fft, &d->a->re, &d->b->re);
    for (i = -MAXLAG; i <= MAXLAG; i++) {
        float v = z[i > 0 ? NFFT - i : -i].re;
        mean += fabsf(v);
        if (v > peak) {
            peak = v;
            best = i;
        }
    }
    mean /= 2 * MAXLAG + 1;
    d->conf = mean > 0 ? peak / mean : 0;
    d->last4 = best;
    d->estimates++;
    if (d->conf < CONF_MIN) {
        d->rejected++;
        return 1;
    }
    if (d->locked && iabs(best - d->delay4) <= DRIFT_MAX) {
        d->delay4 = best;
        d->have_prev = 0;
    } else if ((d->have_prev && iabs(best - d->prev4) <= AGREE) || (!d->locked && d->conf >= CONF_ONE)) {
        d->delay4 = best;
        d->locked = 1;
        d->have_prev = 0;
    } else {
        d->prev4 = best;
        d->have_prev = 1;
    }
    return 1;
}

int aec_delay_push(struct aec_delay *d, const int16_t *mic, const int16_t *ref, int n)
{
    int i = 0, made = 0;
    if (!d)
        return 0;
    while (i < n) {
        float *m, *r;
        int k, j, end;
        if (d->n_line == LINE) {    /* only the filter's length is needed again */
            memcpy(d->line_m, d->line_m + LINE - (TAPS + 1), sizeof(float) * (TAPS + 1));
            memcpy(d->line_r, d->line_r + LINE - (TAPS + 1), sizeof(float) * (TAPS + 1));
            d->n_line = TAPS + 1;
        }
        k = LINE - d->n_line < n - i ? LINE - d->n_line : n - i;
        m = d->line_m + d->n_line;
        r = d->line_r + d->n_line;
        for (j = 0; j < k; j++) {
            m[j] = mic[i + j];
            r[j] = ref[i + j];
        }
        end = d->n_line + k;
        i += k;
        /* a decimated sample each time the line reaches a multiple of DEC (LINE and TAPS + 1 are: the phase stays) */
        for (j = (d->n_line / DEC + 1) * DEC; j <= end; j += DEC) {
            aec_k_dot2(&d->win[d->wpos].re, d->line_m + j - (TAPS + 1), d->line_r + j - (TAPS + 1), d->h, (TAPS + 1) / 4);
            if (++d->wpos == WIN)
                d->wpos = 0;
            if (d->filled < WIN)
                d->filled++;
            if (++d->since >= (d->locked ? HOP : HOP_SEEK) && d->filled >= (d->locked ? WIN : WIN / 2)) {
                d->since = 0;
                made |= estimate(d);
            }
        }
        d->n_line = end;
    }
    return made;
}

void aec_delay_get(const struct aec_delay *d, struct aec_delay_est *out)
{
    memset(out, 0, sizeof(*out));
    if (!d)
        return;
    out->locked = d->locked;
    out->delay = d->delay4 * DEC;
    out->conf = d->conf;
    out->last = d->last4 * DEC;
    out->estimates = d->estimates;
    out->rejected = d->rejected;
    out->quiet = d->quiet;
}
