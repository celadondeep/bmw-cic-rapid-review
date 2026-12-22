#include "aac_fb.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "aac_fb_kernels.h"

/* The inverse MDCT of n coefficients by a complex FFT of n / 2 points. With n8 = n / 4, j = 0 .. n8 - 1 and the two
 * points k1 = n8 + j and k2 = n8 - 1 - j, whose results land next to each other in the output:
 *   aac_k_pre     z[k] = (x[n - 1 - 2k] + i x[2k]) e(k), e(k) = sqrt(1 / n) exp(2 pi i (k + 1/8) / (2 n))
 *   FFT           out of place, pass by pass, the twiddles of a pass in the order it reads them
 *   aac_k_half    z[k] e(k), and the middle half of the 2 n outputs:
 *                 half[n8 * 2 + 2j] = re z[k1], [+ 1] = im z[k2], half[n8 * 2 - 2 - 2j] = re z[k2], [+ 1] = im z[k1]
 * The odd ones of `half` have the opposite sign of the transform's output ("raw" below). The rest of the 2 n outputs
 * mirrors it: the first quarter is minus the second, the last is the third. So n values are all that overlap-add needs:
 * the older half of a unit is raw[n / 2 ..] and a history of n / 2 values, unwindowed, does for n. */

#define PI 3.14159265358979323846

enum { LONG = 1024, SHORT = 128, FLAT = (LONG - SHORT) / 2, ELD = 480 };
enum { ONLY_LONG, LONG_START, EIGHT_SHORT, LONG_STOP };
/* history[0]: what the rest is. QUIET: nothing. After a long or stop unit: 512 raw values, for the long window. After a
 * start or short unit: 448 finished samples, then 64 raw values for the short window, then nothing. */
enum { QUIET, RAW_LONG, RAW_SHORT };

struct transform {
    int n8;
    float *t;                          /* aac_k_pre / aac_k_half */
    float *w[4];                       /* per FFT pass */
};

struct aac_fb {
    struct transform tl, ts;           /* 1024 (or 480), 128 */
    float *vl[2], *vs[2], *ve;         /* windows, as the loops read them */
    float *a, *b;                      /* the FFT goes from one to the other */
    float *half;
};

void *aac_fb_alloc(size_t size)
{
    char *p = malloc(size + 2 * AAC_FB_ROOM + 31 + 2 * sizeof(void *)), *q;
    if (!p)
        return NULL;
    q = (char *)(((uintptr_t)p + sizeof(void *) + AAC_FB_ROOM + 31) & ~(uintptr_t)31);
    memcpy(q - AAC_FB_ROOM - sizeof(void *), &p, sizeof(p));
    return q;
}

void aac_fb_free(void *q)
{
    void *p;
    if (!q)
        return;
    memcpy(&p, (char *)q - AAC_FB_ROOM - sizeof(void *), sizeof(p));
    free(p);
}

static float *floats(int n)
{
    float *p = aac_fb_alloc((size_t)n * sizeof(*p));
    if (p)
        memset((char *)p - AAC_FB_ROOM, 0, (size_t)n * sizeof(*p) + 2 * AAC_FB_ROOM);
    return p;
}

/* Twiddles of a pass of radix p over ido points with l1 before it: for every i the factors `order` names, (sin, cos). */
static float *twiddles(int n, int l1, int ido, int p, const char *order)
{
    float *w = floats(2 * (p - 1) * ido), *o = w;
    int i, j;
    for (i = 0; w && i < ido; i++)
        for (j = 0; j < p - 1; j++) {
            const double a = 2.0 * PI * (order[j] - '0') * l1 * i / n;
            *o++ = (float)sin(a);
            *o++ = (float)cos(a);
        }
    return w;
}

static float *angles(int n, double phase)
{
    const int n8 = n / 4;
    const double scale = sqrt(1.0 / n);
    float *t = floats(4 * n8), *o = t;
    int j;
    for (j = 0; t && j < n8; j++) {
        const double a = PI * (n8 + j + 0.125) / n + phase, b = PI * (n8 - 1 - j + 0.125) / n + phase;
        *o++ = (float)(scale * sin(a));
        *o++ = (float)(scale * cos(b));
        *o++ = (float)(scale * sin(b));
        *o++ = (float)(scale * cos(a));
    }
    return t;
}

/* A window of 2 n: for every pair of output samples k (2k and 2k + 1, n - 1 - 2k and n - 2 - 2k): w[2k], -w[n - 2 - 2k],
 * -w[2k + 1], w[n - 1 - 2k]. */
static float *window(const float *w, int n)
{
    float *v = floats(n), *o = v;
    int k;
    for (k = 0; v && k < n / 4; k++) {
        *o++ = w[2 * k];
        *o++ = -w[n - 2 - 2 * k];
        *o++ = -w[2 * k + 1];
        *o++ = w[n - 1 - 2 * k];
    }
    return v;
}

static struct aac_fb *opened(struct aac_fb *f, int ok)
{
    if (ok)
        return f;
    aac_fb_close(f);
    return NULL;
}

struct aac_fb *aac_fb_open_lc(const float *const long_window[2], const float *const short_window[2])
{
    struct aac_fb *f = calloc(1, sizeof(*f));
    int i, ok;
    if (!f)
        return NULL;
    f->tl.n8 = LONG / 4;
    f->ts.n8 = SHORT / 4;
    ok = (f->a = floats(LONG)) && (f->b = floats(LONG)) && (f->half = floats(LONG)) &&
         (f->tl.t = angles(LONG, 0.0)) && (f->tl.w[0] = twiddles(512, 1, 256, 2, "1")) &&
         (f->tl.w[1] = twiddles(512, 2, 64, 4, "231")) && (f->tl.w[2] = twiddles(512, 8, 16, 4, "231")) &&
         (f->tl.w[3] = twiddles(512, 32, 4, 4, "231")) &&
         (f->ts.t = angles(SHORT, 0.0)) && (f->ts.w[0] = twiddles(64, 1, 16, 4, "231")) &&
         (f->ts.w[1] = twiddles(64, 4, 4, 4, "231"));
    for (i = 0; ok && i < 2; i++)
        ok = (f->vl[i] = window(long_window[i], LONG)) && (f->vs[i] = window(short_window[i], SHORT));
    return opened(f, ok);
}

/* AAC-ELD's inverse transform is the IMDCT of the coefficients in reverse order, the even ones negated (Chivukula, Reznik
 * and Devarajan, "Efficient algorithms for MPEG-4 AAC-ELD, AAC-LD and AAC-LC filterbanks"). That multiplies every z[k] by
 * -i, so e(k) has a factor of exp(-i pi / 4), twice. Its output then wants the even ones negated, which makes one sign of
 * the raw values' two; that sign, and those of the terms, are in the window.
 * A sample is a sum over this unit and the three before, two of which are read upwards (u0, u1) and two downwards (d0,
 * d1); the window has the factors in that order. */
static const struct { short first, count, up, down, older_up; } eld_part[3] = {
    {0, ELD / 4, 3 * ELD / 4, ELD / 4 - 1, 1},                  /* up: 1 and 3 units ago, down: this one and 2 ago */
    {ELD / 4, ELD / 2, 0, ELD - 1, 0},                          /* the other way round */
    {3 * ELD / 4, ELD / 4, ELD / 2, ELD / 2 - 1, 0},
};

struct aac_fb *aac_fb_open_eld(const float *w)
{
    struct aac_fb *f = calloc(1, sizeof(*f));
    float *o;
    int p, i, ok;
    if (!f)
        return NULL;
    f->tl.n8 = ELD / 4;
    ok = (f->a = floats(ELD)) && (f->b = floats(ELD)) && (f->tl.t = angles(ELD, -PI / 4.0)) &&
         (f->tl.w[0] = twiddles(240, 1, 80, 3, "12")) && (f->tl.w[1] = twiddles(240, 3, 20, 4, "231")) &&
         (f->tl.w[2] = twiddles(240, 12, 5, 4, "231")) && (f->ve = floats(4 * ELD));
    o = f->ve;
    for (p = 0; ok && p < 3; p++)
        for (i = eld_part[p].first; i < eld_part[p].first + eld_part[p].count; i++) {
            const float w0 = -w[i], w1 = p ? w[ELD + i] : -w[ELD + i], w2 = w[2 * ELD + i];
            const float w3 = p == 0 ? w[3 * ELD + i] : p == 1 ? -w[3 * ELD + i] : 0.0f;
            *o++ = p ? w0 : w1;
            *o++ = p ? w2 : w3;
            *o++ = p ? w1 : w0;
            *o++ = p ? w3 : w2;
        }
    return opened(f, ok);
}

static void transform_free(struct transform *t)
{
    int i;
    aac_fb_free(t->t);
    for (i = 0; i < 4; i++)
        aac_fb_free(t->w[i]);
}

void aac_fb_close(struct aac_fb *f)
{
    int i;
    if (!f)
        return;
    transform_free(&f->tl);
    transform_free(&f->ts);
    for (i = 0; i < 2; i++) {
        aac_fb_free(f->vl[i]);
        aac_fb_free(f->vs[i]);
    }
    aac_fb_free(f->ve);
    aac_fb_free(f->a);
    aac_fb_free(f->b);
    aac_fb_free(f->half);
    free(f);
}

/* Up to the FFT's output. */
static const float *fft_long(struct aac_fb *f, const float *x)
{
    const struct transform *t = &f->tl;
    aac_k_pre(f->a, x, t->t, 256);
    aac_k_r2(f->a, f->b, t->w[0], 256);
    aac_k_r4(f->b, f->a, t->w[1], 64, 2);
    aac_k_r4(f->a, f->b, t->w[2], 16, 8);
    aac_k_r4(f->b, f->a, t->w[3], 4, 32);
    aac_k_r4_last(f->a, f->b, 128);
    return f->b;
}

static const float *fft_short(struct aac_fb *f, const float *x)
{
    const struct transform *t = &f->ts;
    aac_k_pre(f->a, x, t->t, 32);
    aac_k_r4(f->a, f->b, t->w[0], 16, 1);
    aac_k_r4(f->b, f->a, t->w[1], 4, 4);
    aac_k_r4_last(f->a, f->b, 16);
    return f->b;
}

static void inverse_short(struct aac_fb *f, const float *x, float *half)
{
    aac_k_half(half + SHORT / 2, half + SHORT / 2, fft_short(f, x), f->ts.t, 32);
}

/* Raw values to samples. */
static void plain(float *to, const float *raw, int n)
{
    int i;
    for (i = 0; i < n; i += 2) {
        to[i] = raw[i];
        to[i + 1] = -raw[i + 1];
    }
}

/* The older unit's part of the output, all 1024 samples of it, from any history (the rare cases). */
static void older(struct aac_fb *f, float *out, const float *history)
{
    static const float none[LONG / 2 + 2 * AAC_FB_ROOM] __attribute__((aligned(8)));
    const float *h = history + 8;
    const int kind = (int)history[0], shape = (int)history[1];
    if (kind == RAW_LONG) {
        aac_k_rotate(out, h, none + AAC_FB_ROOM, f->vl[shape], LONG / 2);
        return;
    }
    memset(out, 0, LONG * sizeof(*out));
    if (kind == RAW_SHORT) {
        memcpy(out, h, FLAT * sizeof(*out));
        aac_k_rotate(out + FLAT, h + FLAT, none + AAC_FB_ROOM, f->vs[shape], SHORT / 2);
    }
}

void aac_fb_lc(struct aac_fb *f, int sequence, int shape, int shape_prev, const float *spec, float *time, float *history)
{
    static const float none[LONG / 2 + 2 * AAC_FB_ROOM] __attribute__((aligned(8)));
    float *h = history + 8, *half = f->half;
    const int kind = (int)history[0];
    const int rises_long = sequence == ONLY_LONG || sequence == LONG_START;
    const int fits = rises_long ? kind == RAW_LONG : kind == RAW_SHORT;
    int i;

    if (sequence == ONLY_LONG && kind == RAW_LONG && (int)history[1] == shape_prev) {
        aac_k_long(time, h, fft_long(f, spec), f->tl.t, f->vl[shape_prev]);
        history[1] = (float)shape;
        return;
    }
    if (sequence == EIGHT_SHORT)
        for (i = 0; i < 8; i++)
            inverse_short(f, spec + SHORT * i, half + SHORT * i);
    else
        aac_k_half(half + LONG / 2, half + LONG / 2, fft_long(f, spec), f->tl.t, LONG / 4);

    if (fits && (int)history[1] == shape_prev) {
        if (rises_long)
            aac_k_rotate(time, h, half, f->vl[shape_prev], LONG / 2);
        else {
            memcpy(time, h, FLAT * sizeof(*time));
            aac_k_rotate(time + FLAT, h + FLAT, half, f->vs[shape_prev], SHORT / 2);
        }
    } else {                           /* after a start, a seek or damaged units: the two parts by themselves */
        float *const sum = f->a;
        older(f, time, history);
        memset(sum, 0, LONG * sizeof(*sum));
        if (rises_long)
            aac_k_rotate(sum, none + AAC_FB_ROOM, half, f->vl[shape_prev], LONG / 2);
        else
            aac_k_rotate(sum + FLAT, none + AAC_FB_ROOM, half, f->vs[shape_prev], SHORT / 2);
        for (i = 0; i < LONG; i++)
            time[i] += sum[i];
    }
    if (sequence == LONG_STOP) {
        if (fits && (int)history[1] == shape_prev)
            plain(time + FLAT + SHORT, half + SHORT / 2, FLAT);
        else {
            plain(f->a, half + SHORT / 2, FLAT);
            for (i = 0; i < FLAT; i++)
                time[FLAT + SHORT + i] += f->a[i];
        }
    }

    if (sequence == EIGHT_SHORT) {
        /* the blocks overlap each other: 64 samples of the fourth pair end this unit, the rest is history */
        float *const s = f->a, *const b = half + SHORT / 2;
        for (i = 0; i < 7; i++)
            aac_k_rotate(s + SHORT * i, b + SHORT * i, half + SHORT * (i + 1), f->vs[shape], SHORT / 2);
        if (fits && (int)history[1] == shape_prev)
            memcpy(time + FLAT + SHORT, s, FLAT * sizeof(*time));
        else
            for (i = 0; i < FLAT; i++)
                time[FLAT + SHORT + i] += s[i];
        memcpy(h, s + FLAT, FLAT * sizeof(*h));
        memcpy(h + FLAT, b + SHORT * 7, SHORT / 2 * sizeof(*h));
    } else if (sequence == LONG_START) {
        plain(h, half + LONG / 2, FLAT);
        memcpy(h + FLAT, half + LONG / 2 + FLAT, SHORT / 2 * sizeof(*h));
    } else
        memcpy(h, half + LONG / 2, LONG / 2 * sizeof(*h));
    history[0] = sequence == EIGHT_SHORT || sequence == LONG_START ? RAW_SHORT : RAW_LONG;
    history[1] = (float)shape;
}

/* history: which of the four is next, then four units' raw values in turn. */
void aac_fb_eld(struct aac_fb *f, const float *spec, float *time, float *history)
{
    const struct transform *t = &f->tl;
    const int now = (int)history[0] & 3;
    const float *raw[4];
    float *half = history + 8 + now * (ELD + 8);
    int i, p;

    aac_k_pre(f->a, spec, t->t, ELD / 4);
    aac_k_r3(f->a, f->b, t->w[0], 80);
    aac_k_r4(f->b, f->a, t->w[1], 20, 3);
    aac_k_r4(f->a, f->b, t->w[2], 5, 12);
    aac_k_r5_last(f->b, f->a, 48);
    aac_k_half(half + ELD / 2, half + ELD / 2, f->a, t->t, ELD / 4);
    for (i = 0; i < 4; i++)
        raw[i] = history + 8 + ((now - i) & 3) * (ELD + 8);
    for (p = 2; p >= 0; p--) {         /* backwards: aac_k_eld spoils the samples below its own */
        const int up = eld_part[p].older_up;
        const float *r[4];
        r[0] = raw[up] + eld_part[p].up;
        r[1] = raw[up + 2] + eld_part[p].up;
        r[2] = raw[1 - up] + eld_part[p].down;
        r[3] = raw[3 - up] + eld_part[p].down;
        aac_k_eld(time + eld_part[p].first, r, f->ve + 4 * eld_part[p].first, eld_part[p].count);
    }
    history[0] = (float)((now + 1) & 3);
}

void aac_fb_forget(float *history, int eld)
{
    if (eld)
        memset(history + 8 + (((int)history[0] - 1) & 3) * (ELD + 8), 0, ELD * sizeof(*history));
    else
        history[0] = QUIET;
}

#ifndef __SH4__
/* The loops of aac_fb_sh4.S, operation by operation. */

static void cmul(float *o, float re, float im, const float *w)
{
    o[0] = fmaf(w[0], -im, re * w[1]);
    o[1] = fmaf(w[0], re, im * w[1]);
}

void aac_k_pre(float *z, const float *x, const float *t, int n8)
{
    int j;
    for (j = 0; j < n8; j++, t += 4) {
        const float *u = x + 2 * (n8 + j), *d = x + 2 * (n8 - 1 - j);
        float *z1 = z + 2 * (n8 + j), *z2 = z + 2 * (n8 - 1 - j);
        z1[0] = fmaf(t[3], d[1], u[0] * -t[0]);
        z1[1] = fmaf(t[3], u[0], d[1] * t[0]);
        z2[0] = fmaf(t[1], u[1], d[0] * -t[2]);
        z2[1] = fmaf(t[1], d[0], u[1] * t[2]);
    }
}

void aac_k_r2(const float *cc, float *ch, const float *w, int ido)
{
    int i;
    for (i = 0; i < 2 * ido; i += 2, w += 2) {
        const float *a = cc + i, *b = a + 2 * ido;
        ch[i] = a[0] + b[0];
        ch[i + 1] = a[1] + b[1];
        cmul(ch + 2 * ido + i, a[0] - b[0], a[1] - b[1], w);
    }
}

void aac_k_r3(const float *cc, float *ch, const float *w, int ido)
{
    const float half = -0.5f, root = 0.866025403784439f;
    int i, k;
    for (i = 0; i < 2 * ido; i += 2, w += 4) {
        const float *a = cc + i, *b = a + 2 * ido, *c = b + 2 * ido;
        float t[2], s[2], m[2];
        for (k = 0; k < 2; k++) {
            t[k] = b[k] + c[k];
            s[k] = b[k] - c[k];
            ch[i + k] = a[k] + t[k];
            m[k] = fmaf(half, t[k], a[k]);
        }
        cmul(ch + 2 * ido + i, fmaf(root, -s[1], m[0]), fmaf(root, s[0], m[1]), w);
        cmul(ch + 4 * ido + i, fmaf(root, s[1], m[0]), fmaf(root, -s[0], m[1]), w + 2);
    }
}

static void butterfly4(const float *a, const float *b, const float *c, const float *d, float o[4][2])
{
    const float tr = a[0] - c[0], ti = a[1] - c[1], sr = a[0] + c[0], si = a[1] + c[1];
    const float ur = b[0] - d[0], ui = b[1] - d[1], vr = b[0] + d[0], vi = b[1] + d[1];
    o[0][0] = sr + vr;
    o[0][1] = si + vi;
    o[1][0] = tr - ui;
    o[1][1] = ti + ur;
    o[2][0] = sr - vr;
    o[2][1] = si - vi;
    o[3][0] = tr + ui;
    o[3][1] = ti - ur;
}

void aac_k_r4(const float *cc, float *ch, const float *w, int ido, int l1)
{
    const int in = 2 * ido, out = 2 * ido * l1;
    int i, k;
    for (k = 0; k < l1; k++, cc += 3 * in) {
        const float *f = w;
        for (i = 0; i < ido; i++, cc += 2, ch += 2, f += 6) {
            float o[4][2];
            butterfly4(cc, cc + in, cc + 2 * in, cc + 3 * in, o);
            ch[0] = o[0][0];
            ch[1] = o[0][1];
            cmul(ch + 2 * out, o[2][0], o[2][1], f);
            cmul(ch + 3 * out, o[3][0], o[3][1], f + 2);
            cmul(ch + out, o[1][0], o[1][1], f + 4);
        }
    }
}

void aac_k_r4_last(const float *cc, float *ch, int l1)
{
    int i, k;
    for (i = 0; i < l1; i++, cc += 8, ch += 2) {
        float o[4][2];
        butterfly4(cc, cc + 2, cc + 4, cc + 6, o);
        for (k = 0; k < 4; k++) {
            ch[2 * l1 * k] = o[k][0];
            ch[2 * l1 * k + 1] = o[k][1];
        }
    }
}

void aac_k_r5_last(const float *cc, float *ch, int l1)
{
    const float c1 = 0.309016994374947f, s1 = 0.951056516295154f, c2 = -0.809016994374947f, s2 = 0.587785252292473f;
    int i, k;
    for (i = 0; i < l1; i++, cc += 10, ch += 2) {
        float p[2], q[2], u[2], v[2];
        for (k = 0; k < 2; k++) {
            const float a = cc[k], b = cc[2 + k] + cc[8 + k], c = cc[4 + k] + cc[6 + k];
            const float d = cc[2 + k] - cc[8 + k], e = cc[4 + k] - cc[6 + k];
            ch[k] = a + b + c;
            p[k] = fmaf(c2, c, fmaf(c1, b, a));
            q[k] = fmaf(c2, b, fmaf(c1, c, a));
            u[k] = fmaf(s2, e, d * s1);
            v[k] = fmaf(s1, -e, d * s2);
        }
        ch[2 * l1] = p[0] - u[1];
        ch[2 * l1 + 1] = p[1] + u[0];
        ch[4 * l1] = q[0] - v[1];
        ch[4 * l1 + 1] = q[1] + v[0];
        ch[6 * l1] = q[0] + v[1];
        ch[6 * l1 + 1] = q[1] - v[0];
        ch[8 * l1] = p[0] + u[1];
        ch[8 * l1 + 1] = p[1] - u[0];
    }
}

/* x = (re z1, im z2), y = (re z2, im z1) of the two points, times e(k). */
static void post(const float *z, const float *t, int n8, int j, float *x, float *y)
{
    const float *z1 = z + 2 * (n8 + j), *z2 = z + 2 * (n8 - 1 - j);
    x[0] = fmaf(z1[0], t[3], -z1[1] * t[0]);
    x[1] = fmaf(z2[0], t[2], z2[1] * t[1]);
    y[0] = fmaf(z2[0], t[1], -z2[1] * t[2]);
    y[1] = fmaf(z1[0], t[0], z1[1] * t[3]);
}

void aac_k_half(float *up, float *down, const float *z, const float *t, int n8)
{
    int j;
    for (j = 0; j < n8; j++, t += 4, up += 2)
        post(z, t, n8, j, up, down -= 2);
}

/* Four samples from the older unit's p and the newer one's y, both raw. */
static void rotate(float *up, float *down, const float *p, const float *y, const float *v)
{
    const float p0 = p[0], p1 = p[1];
    up[0] = fmaf(p0, v[3], y[1] * v[0]);
    up[1] = fmaf(y[0], v[2], p1 * v[1]);
    down[0] = fmaf(y[0], -v[1], p1 * v[2]);
    down[1] = fmaf(p0, v[0], -y[1] * v[3]);
}

void aac_k_rotate(float *time, const float *p, const float *y, const float *v, int n)
{
    int k;
    for (k = 0; k < n; k += 2, v += 4)
        rotate(time + k, time + 2 * n - 2 - k, p + k, y + n - 2 - k, v);
}

void aac_k_long(float *time, float *p, const float *z, const float *t, const float *v)
{
    int j;
    for (j = 0; j < 256; j++, t += 4, v += 4) {
        float x[2], y[2];
        post(z, t, 256, j, x, y);
        rotate(time + 2 * j, time + 1022 - 2 * j, p + 2 * j, y, v);
        p[2 * j] = x[0];
        p[2 * j + 1] = x[1];
    }
}

void aac_k_eld(float *time, const float *const r[4], const float *w, int n)
{
    int i;
    for (i = 0; i < n; i++, w += 4)
        time[i] = fmaf(w[3], r[3][-i], fmaf(w[2], r[2][-i], fmaf(w[1], r[1][i], w[0] * r[0][i])));
}

void aac_pcm16(int16_t *out, const float *left, const float *right, int n)
{
    const int step = right ? 2 : 1;
    int i, c;
    for (c = 0; c < step; c++) {
        const float *x = c ? right : left;
        for (i = 0; i < n; i++) {
            union { float f; uint32_t u; } v;
            v.f = x[i] + 12582912.0f;  /* 1.5 * 2^23: the integer is in the low bits, rounded to the nearest, even */
            if (v.u - 0x4B3F8000u < 0x10000u)
                out[step * i + c] = (int16_t)v.u;
            else
                out[step * i + c] = x[i] > 0.0f ? 32767 : x[i] < 0.0f ? -32768 : 0;
        }
    }
}

void aac_mid_side(float *l, float *r, int n)
{
    while (n--) {
        const float m = l[n], s = r[n];
        l[n] = m + s;
        r[n] = m - s;
    }
}
#endif
