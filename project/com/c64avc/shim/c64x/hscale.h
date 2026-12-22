/*
 * hscale: horizontal downscale of a decoded picture into vdd's frame (Wide mode, bmw-cic port): each row of
 * W input pixels becomes W_out output pixels (1280 -> 720, 640 -> 360 for chroma), rows unchanged.
 *
 * Filter: a tent scaled to the output grid (swscale's "bilinear" when downscaling), at most 4 taps, weights in
 * Q7 summing to 128, integer-only so that any reimplementation gets the same bytes:
 *   for output x and input i:  D = (2i + 1) * W_out - (2x + 1) * W        (centre distance, 2*W_out units)
 *                              raw_i = max(0, 2W - |D|)                    (tent of half-width W/W_out)
 *   taps: the (at most 4) consecutive i with raw_i > 0, the first is `start`;
 *   w_k = (2 * 128 * raw_k + S) / (2 S), S = sum raw; 128 - sum w_k is added to the first largest w_k;
 *   out = (sum_k w_k * in[clamp(start + k, 0, W - 1)] + 64) >> 7.
 * Needs W_out < W <= 2 W_out (W / W_out < 2 keeps it at 4 taps); hscale_init refuses anything else.
 * Chroma is interleaved CbCr in the decoder's buffer: the same table on the even (Cb) and odd (Cr) bytes.
 *
 * hscale_row_ref is the plain C definition; hscale_row_y / hscale_row_uv compute the outputs whose taps lie
 * inside the row with C64x intrinsics (c6x_host.h on the PC) and the edge outputs with the plain C.
 * kernel_test checks them against each other; hscale_ref.py is an independent implementation used
 * by shim_test.sh.
 */
#ifndef HSCALE_H
#define HSCALE_H

#include <stdint.h>

#define HSCALE_MAX_OUT 1024     /* output pixels per row */
#define HSCALE_MAX_IN  2048

typedef struct hscale {
    uint32_t tab[2 * HSCALE_MAX_OUT];   /* per output x: [2x] = weights w0 | w1 << 8 | w2 << 16 | w3 << 24,
                                         * [2x + 1] = start (signed); read as one 8-byte load */
    int32_t  win, wout;
    int32_t  x_lo, x_hi;                /* outputs with start >= 0 and start + 3 <= win - 1 */
} hscale_t;

/* 0, or -1 if the sizes are not supported (then nothing in t is valid) */
int  hscale_init(hscale_t *t, int32_t win, int32_t wout);
/* one row: src has win pixels at src[0], src[step], ...; dst gets wout pixels */
void hscale_row_ref(const uint8_t *src, int32_t step, uint8_t *dst, const hscale_t *t);
void hscale_row_y(const uint8_t *src, uint8_t *dst, const hscale_t *t);
void hscale_row_uv(const uint8_t *src_uv, uint8_t *dst_u, uint8_t *dst_v, const hscale_t *t);
/* a whole 4:2:0 picture: Y (ty: W -> W_out) and interleaved CbCr (tc: W/2 -> W_out/2), rows unchanged */
void hscale_picture(const uint8_t *src_y, const uint8_t *src_uv, uint32_t src_y_strd, uint32_t src_uv_strd,
                    uint8_t *y, uint8_t *cb, uint8_t *cr, uint32_t y_pitch, uint32_t c_pitch, uint32_t rows,
                    const hscale_t *ty, const hscale_t *tc);

#endif
