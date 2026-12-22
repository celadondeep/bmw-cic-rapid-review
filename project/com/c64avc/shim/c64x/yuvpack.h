/*
 * yuvpack: 4:2:0 (Y plane + interleaved CbCr, the decoder's picture buffer) -> packed YCbCr 4:2:2 (UYVY and its
 * byte orders), always BT.601, for the L1 route's displayable (rgbout fmt 0x10, the shim's only output format).
 * Also the stream's colour as the SPS gives it (yuvpack_stream), which picks the transform. Our own file
 * (bmw-cic port).
 *
 * Output: 2 bytes per pixel, 4 bytes per pair of pixels (one 2x2 block's chroma sample used for both rows of
 * the block, no interpolation). With C1, C2 = Cb, Cr (swapc: Cr, Cb), the bytes of each pixel pair in
 * increasing addresses are, by order:
 *   0: C1 Y0 C2 Y1 (UYVY)   1: Y0 C1 Y1 C2 (YUYV)   2: C2 Y1 C1 Y0   3: Y1 C2 Y0 C1
 *
 * The definition (integer only, so the C64x version and any re-implementation give the same bytes), with
 * du = Cb - 128, dv = Cr - 128 of the block, B = YUVPACK_BIAS, Q = 14, KB = B / 2^14:
 *   cb' = sat8(((a * du + b * dv + 2^13 + B) >> 14) - KB + 128)
 *   cr' = sat8(((c * du + d * dv + 2^13 + B) >> 14) - KB + 128)
 *   yt  = ((ey * du + fy * dv + 2^13 + B) >> 14) - KB + yo          (per block)
 *   per luma sample Y:  Y' = sat8((((ky * Y + 2^13 + B) >> 14) - KB) + yt)
 * The bias keeps every shifted value non-negative (no implementation-defined shift of a negative number).
 * The identity (ky = a = d = 2^14, the rest 0) gives Y' = Y, cb' = Cb, cr' = Cr exactly: a pure repack.
 * Luma and its chroma term are rounded separately: |Y' - exact| <= 1, chroma <= 0.5.
 *
 * yuvpack_rows_ref is the plain C definition; yuvpack_rows is the C64x version (intrinsics, c6x_host.h on the
 * PC), bit-exact with it for every (Y, Cb, Cr) (kernel_test). Rows and width must be even. The fast paths need
 * dst and dst_strd 8-byte aligned, w <= YUVPACK_MAX_W and the coefficients in the ranges of yuvpack.c (all five
 * transforms here are); y and uv may have any alignment and stride. Otherwise yuvpack_rows gives the same bytes
 * through the definition, slower, and counts the call (yuvpack_fallbacks).
 */
#ifndef YUVPACK_H
#define YUVPACK_H

#include <stdint.h>

#define YUVPACK_BIAS   (1024 << 14)
#define YUVPACK_MAX_W  2048u
#define YUVPACK_SWAPC  4u            /* layout bit: Cb and Cr exchanged (before the order) */
#define YUVPACK_SRC_L2 8u            /* layout bit, yuvpack_rows only: y and uv are in L2 SRAM (or already in L1D):
                                        the source lines are not touched first. The same bytes either way. */

/* The stream's colour from the SPS's VUI (shim.c after_sps): its range and whether its matrix is BT.709; what
 * yuvpack_xform takes. Static constants: two streams of the same colour give the same pointer. */
typedef struct yuvpack_stream {
    int32_t full;                /* 1 full range, 0 limited */
    int32_t bt709;               /* 1 BT.709 (matrix_coefficients 1), 0 BT.601 (2, 5, 6, or a value we have no table for) */
    const char *name;            /* "BT.601 full" ... for the log */
} yuvpack_stream_t;
/* full_range = video_full_range_flag, mc = matrix_coefficients. *known = 0 when mc is none of 1, 2, 5, 6 (BT.601
 * is used then; the caller logs it). */
const yuvpack_stream_t *yuvpack_stream(int full_range, uint32_t mc, int *known);

typedef struct yuvpack_xform {
    int32_t ky, yo;              /* luma: Q14 scale, integer offset (added to the block's term) */
    int32_t ey, fy;              /* luma term from the block's chroma: Q14 coefficients of du, dv */
    int32_t a, b, c, d;          /* cb' from du, dv; cr' from du, dv; Q14 */
    const char *name;
} yuvpack_xform_t;

/* The transform into BT.601 for a stream of range in_full (1 full) and matrix in_709 (1: BT.709, 0: BT.601 or
 * unknown), output limited range when lim, else the stream's range. *flags: YUVPACK_F_* below. */
#define YUVPACK_F_OUT_FULL  1u       /* output full range */
#define YUVPACK_F_REMATRIX  2u       /* BT.709 -> BT.601 */
#define YUVPACK_F_COMPRESS  4u       /* full -> limited range */
const yuvpack_xform_t *yuvpack_xform(int in_full, int in_709, int lim, uint32_t *flags);
/* 1: the transform is the identity (yuvpack_rows repacks) */
int yuvpack_is_identity(const yuvpack_xform_t *t);

/* rows (even) luma rows from y (stride y_strd) with their rows / 2 chroma rows from uv (stride uv_strd, Cb at
 * even bytes), w (even) pixels each, into dst (stride dst_strd bytes, 2 * w bytes per row). layout: order
 * (0..3) | YUVPACK_SWAPC (| YUVPACK_SRC_L2 for yuvpack_rows). */
void yuvpack_rows_ref(const uint8_t *y, const uint8_t *uv, uint32_t y_strd, uint32_t uv_strd, uint32_t w,
                      uint32_t rows, uint8_t *dst, uint32_t dst_strd, const yuvpack_xform_t *t, uint32_t layout);
void yuvpack_rows(const uint8_t *y, const uint8_t *uv, uint32_t y_strd, uint32_t uv_strd, uint32_t w,
                  uint32_t rows, uint8_t *dst, uint32_t dst_strd, const yuvpack_xform_t *t, uint32_t layout);

/* yuvpack_rows, and adds a sum of the SOURCE bytes it converted (the rows' luma and CbCr, w columns) to sum[0..3]
 * (the caller zeroes them; several calls may add to the same sum). The sum depends only on those bytes and on w,
 * not on the path taken, the transform, the layout or the alignment: two calls that give different sums had
 * different sources; equal sums do NOT prove equal sources (a caller that needs certainty compares the output).
 * For full -> limited of BT.601 the sum is made in the conversion loop itself (no second pass). */
void yuvpack_rows_sum(const uint8_t *y, const uint8_t *uv, uint32_t y_strd, uint32_t uv_strd, uint32_t w,
                      uint32_t rows, uint8_t *dst, uint32_t dst_strd, const yuvpack_xform_t *t, uint32_t layout,
                      uint32_t sum[4]);

/* calls of yuvpack_rows that took the definition instead of a fast path (since load; wraps) */
uint32_t yuvpack_fallbacks(void);

#endif
