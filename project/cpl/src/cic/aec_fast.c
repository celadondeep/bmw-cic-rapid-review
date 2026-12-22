/* aec_fast.h. The FFT's passes are the AAC filterbank's (aac_fb_kernels.h). */
#include "aec_fast.h"

#include <math.h>
#include <string.h>

#include "aac_fb.h"
#include "aac_fb_kernels.h"

#define PI 3.14159265358979323846

int aec_fft_open(struct aec_fft *f, int n)
{
    static const int order[3] = {2, 3, 1};           /* as aac_k_r4 reads them: (sin, cos) of each */
    int p, i, j, l1, ido;
    memset(f, 0, sizeof(*f));
    for (p = 2, i = 16; i < n && p < AEC_FFT_PASSES; p++)
        i *= 4;
    if (i != n)
        return -1;
    f->n = n;
    f->passes = p;
    for (p = 0, l1 = 1, ido = n / 4; p < f->passes - 1; p++, l1 *= 4, ido /= 4) {
        float *o = f->w[p] = aac_fb_alloc(sizeof(float) * 6 * (size_t)ido);
        if (!o) {
            aec_fft_close(f);
            return -1;
        }
        for (i = 0; i < ido; i++)
            for (j = 0; j < 3; j++) {
                const double a = 2.0 * PI * order[j] * l1 * i / n;
                *o++ = (float)sin(a);
                *o++ = (float)cos(a);
            }
    }
    return 0;
}

void aec_fft_close(struct aec_fft *f)
{
    int p;
    for (p = 0; p < AEC_FFT_PASSES - 1; p++)
        aac_fb_free(f->w[p]);
    memset(f, 0, sizeof(*f));
}

float *aec_fft_run(const struct aec_fft *f, float *a, float *b)
{
    int p, l1, ido;
    float *t;
    for (p = 0, l1 = 1, ido = f->n / 4; p < f->passes - 1; p++, l1 *= 4, ido /= 4) {
        aac_k_r4(a, b, f->w[p], ido, l1);
        t = a;
        a = b;
        b = t;
    }
    aac_k_r4_last(a, b, l1);
    return b;
}

enum { HALF = AEC_REAL / 2 };
static struct {
    int ok;
    struct aec_fft fft;
    float *h, *a, *b;                                /* h: cos, sin of pi k / HALF, halved, k = 1 .. HALF / 2 - 1 */
} real;

int aec_real_open(void)
{
    int k;
    if (real.ok)
        return 0;
    if (aec_fft_open(&real.fft, HALF) != 0)
        return -1;
    real.h = aac_fb_alloc(sizeof(float) * HALF);
    real.a = aac_fb_alloc(sizeof(float) * 2 * HALF);
    real.b = aac_fb_alloc(sizeof(float) * 2 * HALF);
    if (!real.h || !real.a || !real.b) {
        aac_fb_free(real.h);
        aac_fb_free(real.a);
        aac_fb_free(real.b);
        aec_fft_close(&real.fft);
        return -1;
    }
    for (k = 1; k < HALF / 2; k++) {
        real.h[2 * k - 2] = (float)(0.5 * cos(PI * k / HALF));
        real.h[2 * k - 1] = (float)(0.5 * sin(PI * k / HALF));
    }
    real.ok = 1;
    return 0;
}

void aec_real_forward(const float *x, float *spec)
{
    const float *z;
    aec_k_copy(real.a, x, HALF);
    z = aec_fft_run(&real.fft, real.a, real.b);
    aec_k_real(spec, z, real.h, HALF);
    spec[0] = z[0] + z[1];
    spec[1] = 0;
    spec[HALF] = z[HALF];
    spec[HALF + 1] = -z[HALF + 1];
    spec[2 * HALF] = z[0] - z[1];
    spec[2 * HALF + 1] = 0;
}

void aec_real_inverse(const float *spec, float *x)
{
    float *z = real.a;
    aec_k_herm(z, spec, real.h, HALF);
    z[0] = 0.5f * (spec[0] + spec[2 * HALF]);
    z[1] = 0.5f * (spec[0] - spec[2 * HALF]);
    z[HALF] = spec[HALF];
    z[HALF + 1] = -spec[HALF + 1];
    aec_k_copy(x, aec_fft_run(&real.fft, z, real.b), HALF);
}

#ifndef __SH4__
/* The loops of aec_fast_sh4.S, operation by operation. */

void aec_k_mac(float *sum, const float *a, const float *b, int n)
{
    for (; n > 0; n--, sum += 2, a += 2, b += 2) {
        sum[0] = fmaf(a[0], b[0], sum[0]) - a[1] * b[1];
        sum[1] = fmaf(a[0], b[1], sum[1]) + a[1] * b[0];
    }
}

void aec_k_mac_conj(float *sum, const float *a, const float *b, int n)
{
    for (; n > 0; n--, sum += 2, a += 2, b += 2) {
        sum[0] = fmaf(b[0], a[0], sum[0]) + b[1] * a[1];
        sum[1] = fmaf(b[0], a[1], sum[1]) - b[1] * a[0];
    }
}

void aec_k_real(float *x, const float *z, const float *h, int m)
{
    int k;
    for (k = 1; k < m / 2; k++, h += 2) {
        const float *a = z + 2 * (m - k), *b = z + 2 * k;
        const float er = 0.5f * (a[0] + b[0]), ei = 0.5f * (a[1] - b[1]), dr = a[1] + b[1], di = b[0] - a[0];
        const float tr = fmaf(h[0], dr, di * h[1]), ti = fmaf(h[0], di, -(dr * h[1]));
        x[2 * k] = er + tr;
        x[2 * k + 1] = ti + ei;
        x[2 * (m - k)] = er - tr;
        x[2 * (m - k) + 1] = ti - ei;
    }
}

void aec_k_herm(float *z, const float *x, const float *h, int m)
{
    int k;
    for (k = 1; k < m / 2; k++, h += 2) {
        const float *a = x + 2 * k, *b = x + 2 * (m - k);
        const float pr = 0.5f * (a[0] + b[0]), pi = 0.5f * (a[1] - b[1]), qr = a[0] - b[0], qi = a[1] + b[1];
        const float u = fmaf(h[0], qr, -(qi * h[1])), v = fmaf(h[0], qi, qr * h[1]);
        z[2 * k] = pr - v;
        z[2 * k + 1] = u + pi;
        z[2 * (m - k)] = pr + v;
        z[2 * (m - k) + 1] = u - pi;
    }
}

void aec_k_dot2(float *sum, const float *x, const float *y, const float *h, int n4)
{
    float s[4] = {0, 0, 0, 0}, t[4] = {0, 0, 0, 0};
    int i;
    for (; n4 > 0; n4--, x += 4, y += 4, h += 4)
        for (i = 0; i < 4; i++) {
            s[i] = fmaf(h[i], x[i], s[i]);
            t[i] = fmaf(h[i], y[i], t[i]);
        }
    sum[0] = (s[0] + s[1]) + (s[2] + s[3]);
    sum[1] = (t[0] + t[1]) + (t[2] + t[3]);
}

void aec_k_copy(float *dst, const float *src, int n)
{
    for (; n > 0; n--, dst += 2, src += 2) {
        dst[0] = src[0];
        dst[1] = src[1];
    }
}

void aec_k_filter(float *y, const float *const *x, const float *const *w, int blocks, int n)
{
    int i, k;
    for (i = 0; i < n; i++, y += 2) {
        float re = 0, im = 0;
        for (k = 0; k < blocks; k++) {
            const float *a = x[k] + 2 * i, *b = w[k] + 2 * i;
            re = fmaf(a[0], b[0], re) - a[1] * b[1];
            im = fmaf(a[0], b[1], im) + a[1] * b[0];
        }
        y[0] = re;
        y[1] = im;
    }
}

void aec_k_smooth(const float *x, float *y, int n, float up, float down)
{
    for (; n > 0; n--, x += 2, y++) {
        const float d = (fabsf(x[0]) + fabsf(x[1])) - *y;
        if (d > 0x1.203afap-50f)
            *y += d * up;
        else if (d < -0x1.203afap-50f)
            *y += d * down;
    }
}
#endif
