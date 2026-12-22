/*
 * hscale: horizontal downscale for Wide mode (definition and filter in hscale.h). Our own file (bmw-cic).
 * The C64x rows use one 64-bit table load per output (weights + start), an unaligned 4-byte (Y) or 8-byte
 * (CbCr) load of the taps and one DOTPU4; MUST_ITERATE maxima keep the loops pipelined under -mi2000.
 */
#include <stdint.h>

#include "c6x_host.h"
#include "hscale.h"

#define HSCALE_PIECE 128

static int32_t iabs32(int32_t v) { return v < 0 ? -v : v; }

int hscale_init(hscale_t *t, int32_t win, int32_t wout)
{
    int32_t x, k;

    if (wout <= 0 || wout > HSCALE_MAX_OUT || win > HSCALE_MAX_IN || win <= wout || win > 2 * wout)
        return -1;
    t->win = win;
    t->wout = wout;
    t->x_lo = wout;
    t->x_hi = -1;
    for (x = 0; x < wout; x++) {
        int32_t raw[6], w[4], start = 0, n = 0, i, i0, s = 0, sum = 0, best = 0;
        /* the taps lie around the centre c = ((2x + 1) W - W_out) / (2 W_out); look from c - 3 to c + 3 */
        i0 = ((2 * x + 1) * win - wout) / (2 * wout) - 3;
        for (i = i0; i < i0 + 7; i++) {
            int32_t r = 2 * win - iabs32((2 * i + 1) * wout - (2 * x + 1) * win);
            if (r > 0) {
                if (n == 0)
                    start = i;
                if (n < 6)
                    raw[n] = r;
                n++;
            }
        }
        if (n < 1 || n > 4)
            return -1;
        for (k = 0; k < 4; k++) {
            int32_t r = k < n ? raw[k] : 0;
            s += r;
            w[k] = r;
        }
        for (k = 0; k < 4; k++) {
            w[k] = (2 * 128 * w[k] + s) / (2 * s);
            sum += w[k];
            if (w[k] > w[best])
                best = k;
        }
        w[best] += 128 - sum;
        t->tab[2 * x] = (uint32_t)w[0] | ((uint32_t)w[1] << 8) | ((uint32_t)w[2] << 16) | ((uint32_t)w[3] << 24);
        t->tab[2 * x + 1] = (uint32_t)start;
        if (start >= 0 && start + 3 <= win - 1) {
            if (x < t->x_lo)
                t->x_lo = x;
            t->x_hi = x;
        }
    }
    return 0;
}

static uint8_t one_ref(const uint8_t *src, int32_t step, const hscale_t *t, int32_t x)
{
    uint32_t wts = t->tab[2 * x];
    int32_t start = (int32_t)t->tab[2 * x + 1], k, acc = 64;
    for (k = 0; k < 4; k++) {
        int32_t i = start + k;
        if (i < 0)
            i = 0;
        if (i > t->win - 1)
            i = t->win - 1;
        acc += (int32_t)((wts >> (8 * k)) & 0xffu) * src[i * step];
    }
    return (uint8_t)(acc >> 7);
}

void hscale_row_ref(const uint8_t *src, int32_t step, uint8_t *dst, const hscale_t *t)
{
    int32_t x;
    for (x = 0; x < t->wout; x++)
        dst[x] = one_ref(src, step, t, x);
}

void hscale_row_y(const uint8_t *src, uint8_t *dst, const hscale_t *t)
{
    const uint32_t *tab = t->tab;
    int32_t x, lo = t->x_lo, hi = t->x_hi;

    if (hi < lo) {
        hscale_row_ref(src, 1, dst, t);
        return;
    }
    for (x = 0; x < lo; x++)
        dst[x] = one_ref(src, 1, t, x);
    {
        const uint8_t *restrict s = src;
        uint8_t *restrict d = dst;
        int32_t x0, n, j;
        /* in pieces of at most HSCALE_PIECE outputs: a bounded inner loop stays pipelined under -mi2000 */
        for (x0 = lo; x0 <= hi; x0 += HSCALE_PIECE) {
            const uint32_t *restrict tb = tab + 2 * x0;
            uint8_t *restrict dd = d + x0;
            n = hi - x0 + 1 < HSCALE_PIECE ? hi - x0 + 1 : HSCALE_PIECE;
            #pragma MUST_ITERATE(1, HSCALE_PIECE, 1)
            for (j = 0; j < n; j++) {
                long long e = _mem8_const(&tb[2 * j]);
                dd[j] = (uint8_t)((_dotpu4(_mem4_const(s + (int32_t)_hill(e)), _loll(e)) + 64u) >> 7);
            }
        }
    }
    for (x = hi + 1; x < t->wout; x++)
        dst[x] = one_ref(src, 1, t, x);
}

void hscale_row_uv(const uint8_t *src_uv, uint8_t *dst_u, uint8_t *dst_v, const hscale_t *t)
{
    const uint32_t *tab = t->tab;
    int32_t x, lo = t->x_lo, hi = t->x_hi;

    if (hi < lo) {
        hscale_row_ref(src_uv, 2, dst_u, t);
        hscale_row_ref(src_uv + 1, 2, dst_v, t);
        return;
    }
    for (x = 0; x < lo; x++) {
        dst_u[x] = one_ref(src_uv, 2, t, x);
        dst_v[x] = one_ref(src_uv + 1, 2, t, x);
    }
    {
        const uint8_t *restrict s = src_uv;
        int32_t x0, n, j;
        for (x0 = lo; x0 <= hi; x0 += HSCALE_PIECE) {
            const uint32_t *restrict tb = tab + 2 * x0;
            uint8_t *restrict du = dst_u + x0;
            uint8_t *restrict dv = dst_v + x0;
            n = hi - x0 + 1 < HSCALE_PIECE ? hi - x0 + 1 : HSCALE_PIECE;
            #pragma MUST_ITERATE(1, HSCALE_PIECE, 1)
            for (j = 0; j < n; j++) {
                long long e = _mem8_const(&tb[2 * j]);
                long long p = _mem8_const(s + 2 * (int32_t)_hill(e));      /* Cb Cr Cb Cr Cb Cr Cb Cr */
                unsigned w = _loll(e);
                du[j] = (uint8_t)((_dotpu4(_packl4(_hill(p), _loll(p)), w) + 64u) >> 7);
                dv[j] = (uint8_t)((_dotpu4(_packh4(_hill(p), _loll(p)), w) + 64u) >> 7);
            }
        }
    }
    for (x = hi + 1; x < t->wout; x++) {
        dst_u[x] = one_ref(src_uv, 2, t, x);
        dst_v[x] = one_ref(src_uv + 1, 2, t, x);
    }
}

void hscale_picture(const uint8_t *src_y, const uint8_t *src_uv, uint32_t src_y_strd, uint32_t src_uv_strd,
                    uint8_t *y, uint8_t *cb, uint8_t *cr, uint32_t y_pitch, uint32_t c_pitch, uint32_t rows,
                    const hscale_t *ty, const hscale_t *tc)
{
    uint32_t r;
    for (r = 0; r < rows; r++)
        hscale_row_y(src_y + r * src_y_strd, y + r * y_pitch, ty);
    for (r = 0; r < rows / 2u; r++)
        hscale_row_uv(src_uv + r * src_uv_strd, cb + r * c_pitch, cr + r * c_pitch, tc);
}
