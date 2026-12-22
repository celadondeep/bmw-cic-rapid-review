/*
 * c64avc_intra.c: H.264 High Profile intra prediction (Clause 8.3) & intra MB reconstruction.
 * Supports I_4x4 (9 modes), I_8x8 (9 modes + mandatory 1-2-1 ref filter), I_16x16 (4 modes),
 * Chroma 8x8 NV12 (4 modes), constrained_intra_pred, and slice boundaries.
 * Strict C89 + <stdint.h>, zero malloc/stdio/float.
 * C64x SIMD fast paths under #ifdef _TMS320C6X (100% bit-exact with portable C).
 */
#include "c64avc_internal.h"
#include <stddef.h>
#ifdef _TMS320C6X
#include <c6x.h>
#endif

#define AVG2(a, b)    ((uint8_t)(((int)(a) + (int)(b) + 1) >> 1))
#define AVG3(a, b, c) ((uint8_t)(((int)(a) + 2 * (int)(b) + (int)(c) + 2) >> 2))

#ifdef _TMS320C6X

/*
 * On C64x, c64avc_intra_pred_{4x4,8x8,16x16,chroma} and c64avc_reconstruct_intra_mb
 * are implemented in hand-scheduled C64x assembly (src/c64x/c64avc_intra_c64x.asm).
 * Plane modes (rare) tail-jump to the compact C64x SIMD helpers below (.text).
 */
typedef char c64avc_chk_intra_asm[(offsetof(c64avc_dec_t, intra_top_y) == 4u &&
                                   offsetof(c64avc_dec_t, intra_top_uv) == 1284u &&
                                   offsetof(c64avc_dec_t, top_mb) == 10244u &&
                                   offsetof(c64avc_dec_t, cur_cip) == 14185u &&
                                   offsetof(c64avc_dec_t, cur_slice_id) == 14186u &&
                                   offsetof(c64avc_dec_t, cur_mb_w) == 14190u &&
                                   offsetof(c64avc_dec_t, scr) == 15552u &&
                                   offsetof(c64avc_dec_t, scale4x4) == 15592u &&
                                   offsetof(c64avc_dec_t, scale8x8) == 15616u &&
                                   offsetof(c64avc_l2scr_t, row_y) == 0u &&
                                   offsetof(c64avc_l2scr_t, row_uv) == 20480u &&
                                   offsetof(c64avc_l2scr_t, next_top) == 56368u &&
                                   sizeof(c64avc_mb_nb_t) == 48u &&
                                   offsetof(c64avc_mb_nb_t, flags) == 40u &&
                                   offsetof(c64avc_mb_nb_t, slice_id) == 44u &&
                                   offsetof(c64avc_mb_t, mb_type) == 6u &&
                                   offsetof(c64avc_mb_t, i16_pred_mode) == 11u &&
                                   offsetof(c64avc_mb_t, chroma_pred_mode) == 12u &&
                                   offsetof(c64avc_mb_t, cbp_luma) == 14u &&
                                   offsetof(c64avc_mb_t, cbp_chroma) == 15u &&
                                   offsetof(c64avc_mb_t, qp_y) == 16u &&
                                   offsetof(c64avc_mb_t, qp_cb) == 17u &&
                                   offsetof(c64avc_mb_t, qp_cr) == 18u &&
                                   offsetof(c64avc_mb_t, intra4x4_mode) == 19u &&
                                   offsetof(c64avc_mb_t, cbf_y) == 164u &&
                                   offsetof(c64avc_mb_t, cbf_cb) == 168u &&
                                   offsetof(c64avc_mb_t, cbf_cr) == 169u &&
                                   offsetof(c64avc_mb_t, cbf_dc) == 170u &&
                                   offsetof(c64avc_mb_t, dc_y) == 172u &&
                                   offsetof(c64avc_mb_t, dc_cb) == 204u &&
                                   offsetof(c64avc_mb_t, dc_cr) == 212u &&
                                   offsetof(c64avc_mb_t, coeff_y) == 220u &&
                                   offsetof(c64avc_mb_t, coeff_cb) == 732u &&
                                   offsetof(c64avc_mb_t, coeff_cr) == 860u) ? 1 : -1];
void c64avc_intra_pred_16x16_plane(uint8_t *dst, uint32_t stride,
                                   const uint8_t *top, const uint8_t *left, uint8_t top_left);
void c64avc_intra_pred_chroma_plane(uint8_t *dst_uv, uint32_t stride,
                                    const uint8_t *top_uv, const uint8_t *left_uv,
                                    uint8_t tl_cb, uint8_t tl_cr);

/* Cold helper (in .text SDRAM): Intra_16x16 Plane mode (Clause 8.3.3.4) */
#pragma FUNC_CANNOT_INLINE(c64avc_intra_pred_16x16_plane)
void c64avc_intra_pred_16x16_plane(uint8_t *dst, uint32_t stride,
                                   const uint8_t *top, const uint8_t *left, uint8_t top_left)
{
    uint8_t *o = dst;
    int32_t H = 0, V = 0;
    int32_t a, b, c, b4, b4_2;
    int x, y;

    for (x = 0; x < 7; x++) {
        H += (x + 1) * ((int32_t)top[8 + x]  - (int32_t)top[6 - x]);
        V += (x + 1) * ((int32_t)left[8 + x] - (int32_t)left[6 - x]);
    }
    H += 8 * ((int32_t)top[15]  - (int32_t)top_left);
    V += 8 * ((int32_t)left[15] - (int32_t)top_left);

    a = 16 * ((int32_t)left[15] + (int32_t)top[15]);
    b = (5 * H + 32) >> 6;
    c = (5 * V + 32) >> 6;
    b4 = 4 * b;
    b4_2 = (int32_t)_pack2((uint32_t)b4, (uint32_t)b4);

    for (y = 0; y < 16; y++) {
        int32_t v0 = a + c * (y - 7) + 16 - 7 * b;
        int32_t p01 = (int32_t)_pack2((uint32_t)(v0 + b), (uint32_t)v0);
        int32_t p23 = (int32_t)_pack2((uint32_t)(v0 + 3 * b), (uint32_t)(v0 + 2 * b));
        for (x = 0; x < 16; x += 4) {
            _mem4(o + x) = _spacku4(_shr2(p23, 5), _shr2(p01, 5));
            p01 = _add2(p01, b4_2);
            p23 = _add2(p23, b4_2);
        }
        o += stride;
    }
}

/* Cold helper (in .text SDRAM): Intra_Chroma Plane mode (Clause 8.3.4.4, NV12) */
#pragma FUNC_CANNOT_INLINE(c64avc_intra_pred_chroma_plane)
void c64avc_intra_pred_chroma_plane(uint8_t *dst_uv, uint32_t stride,
                                    const uint8_t *top_uv, const uint8_t *left_uv,
                                    uint8_t tl_cb, uint8_t tl_cr)
{
    uint8_t *o = dst_uv;
    int32_t a[2], b[2], c[2];
    int32_t b0_4, b1_4;
    int x, y, p;

    for (p = 0; p < 2; p++) {
        uint8_t tl = (p == 0) ? tl_cb : tl_cr;
        int32_t H = 0, V = 0;
        for (x = 0; x < 3; x++) {
            H += (x + 1) * ((int32_t)top_uv[(4 + x) * 2 + p]  - (int32_t)top_uv[(2 - x) * 2 + p]);
            V += (x + 1) * ((int32_t)left_uv[(4 + x) * 2 + p] - (int32_t)left_uv[(2 - x) * 2 + p]);
        }
        H += 4 * ((int32_t)top_uv[7 * 2 + p]  - (int32_t)tl);
        V += 4 * ((int32_t)left_uv[7 * 2 + p] - (int32_t)tl);
        a[p] = 16 * ((int32_t)left_uv[7 * 2 + p] + (int32_t)top_uv[7 * 2 + p]);
        b[p] = (34 * H + 32) >> 6;
        c[p] = (34 * V + 32) >> 6;
    }

    b0_4 = (int32_t)_pack2((uint32_t)(4 * b[0]), (uint32_t)(4 * b[0]));
    b1_4 = (int32_t)_pack2((uint32_t)(4 * b[1]), (uint32_t)(4 * b[1]));
    for (y = 0; y < 8; y++) {
        int32_t u0 = a[0] + c[0] * (y - 3) + 16 - 3 * b[0];
        int32_t v0 = a[1] + c[1] * (y - 3) + 16 - 3 * b[1];
        int32_t u01 = (int32_t)_pack2((uint32_t)(u0 + b[0]),     (uint32_t)u0);
        int32_t u23 = (int32_t)_pack2((uint32_t)(u0 + 3 * b[0]), (uint32_t)(u0 + 2 * b[0]));
        int32_t v01 = (int32_t)_pack2((uint32_t)(v0 + b[1]),     (uint32_t)v0);
        int32_t v23 = (int32_t)_pack2((uint32_t)(v0 + 3 * b[1]), (uint32_t)(v0 + 2 * b[1]));
        uint32_t cb0 = _spacku4(_shr2(u23, 5), _shr2(u01, 5));
        uint32_t cr0 = _spacku4(_shr2(v23, 5), _shr2(v01, 5));
        uint32_t cb1 = _spacku4(_shr2(_add2(u23, b0_4), 5), _shr2(_add2(u01, b0_4), 5));
        uint32_t cr1 = _spacku4(_shr2(_add2(v23, b1_4), 5), _shr2(_add2(v01, b1_4), 5));
        _mem8(o)     = _itoll(_unpkhu4(cb0) | (_unpkhu4(cr0) << 8),
                              _unpklu4(cb0) | (_unpklu4(cr0) << 8));
        _mem8(o + 8) = _itoll(_unpkhu4(cb1) | (_unpkhu4(cr1) << 8),
                              _unpklu4(cb1) | (_unpklu4(cr1) << 8));
        o += stride;
    }
}

#else /* Portable C */

C64_INLINE uint8_t clip_u8(int32_t v)
{
    if (v < 0) {
        return 0u;
    }
    if (v > 255) {
        return 255u;
    }
    return (uint8_t)v;
}

/*
 * Clause 8.3.1.2: Intra_4x4 sample prediction (modes 0..8).
 */
C64_HOT void c64avc_intra_pred_4x4(uint8_t *dst, uint32_t stride,
                                   const uint8_t *top, const uint8_t *left, uint8_t top_left,
                                   int mode, int avail_top, int avail_left, int avail_tr)
{
    uint8_t t[8];
    uint8_t l[4];
    uint8_t lt = top_left;
    int x, y;

    if (avail_top && top) {
        t[0] = top[0];
        t[1] = top[1];
        t[2] = top[2];
        t[3] = top[3];
        if (avail_tr) {
            t[4] = top[4];
            t[5] = top[5];
            t[6] = top[6];
            t[7] = top[7];
        } else {
            t[4] = t[3];
            t[5] = t[3];
            t[6] = t[3];
            t[7] = t[3];
        }
    } else {
        for (x = 0; x < 8; x++) {
            t[x] = 128u;
        }
    }

    if (avail_left && left) {
        l[0] = left[0];
        l[1] = left[1];
        l[2] = left[2];
        l[3] = left[3];
    } else {
        l[0] = 128u;
        l[1] = 128u;
        l[2] = 128u;
        l[3] = 128u;
    }

    switch (mode) {
    case 0: /* Vertical */
        for (y = 0; y < 4; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            r[0] = t[0];
            r[1] = t[1];
            r[2] = t[2];
            r[3] = t[3];
        }
        break;

    case 1: /* Horizontal */
        for (y = 0; y < 4; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            uint8_t v = l[y];
            r[0] = v;
            r[1] = v;
            r[2] = v;
            r[3] = v;
        }
        break;

    case 2: /* DC */
        {
            uint8_t dc;
            if (avail_top && avail_left) {
                int s = (int)t[0] + t[1] + t[2] + t[3] + l[0] + l[1] + l[2] + l[3];
                dc = (uint8_t)((s + 4) >> 3);
            } else if (avail_top) {
                int s = (int)t[0] + t[1] + t[2] + t[3];
                dc = (uint8_t)((s + 2) >> 2);
            } else if (avail_left) {
                int s = (int)l[0] + l[1] + l[2] + l[3];
                dc = (uint8_t)((s + 2) >> 2);
            } else {
                dc = 128u;
            }
            for (y = 0; y < 4; y++) {
                uint8_t *r = dst + (uint32_t)y * stride;
                r[0] = dc;
                r[1] = dc;
                r[2] = dc;
                r[3] = dc;
            }
        }
        break;

    case 3: /* Diagonal Down-Left */
        {
            uint8_t d0 = AVG3(t[0], t[1], t[2]);
            uint8_t d1 = AVG3(t[1], t[2], t[3]);
            uint8_t d2 = AVG3(t[2], t[3], t[4]);
            uint8_t d3 = AVG3(t[3], t[4], t[5]);
            uint8_t d4 = AVG3(t[4], t[5], t[6]);
            uint8_t d5 = AVG3(t[5], t[6], t[7]);
            uint8_t d6 = AVG3(t[6], t[7], t[7]);
            uint8_t *r0 = dst;
            uint8_t *r1 = dst + stride;
            uint8_t *r2 = dst + 2u * stride;
            uint8_t *r3 = dst + 3u * stride;
            r0[0] = d0; r0[1] = d1; r0[2] = d2; r0[3] = d3;
            r1[0] = d1; r1[1] = d2; r1[2] = d3; r1[3] = d4;
            r2[0] = d2; r2[1] = d3; r2[2] = d4; r2[3] = d5;
            r3[0] = d3; r3[1] = d4; r3[2] = d5; r3[3] = d6;
        }
        break;

    case 4: /* Diagonal Down-Right */
        {
            uint8_t m3 = AVG3(l[1], l[2], l[3]);
            uint8_t m2 = AVG3(l[0], l[1], l[2]);
            uint8_t m1 = AVG3(lt,   l[0], l[1]);
            uint8_t z0 = AVG3(l[0], lt,   t[0]);
            uint8_t p1 = AVG3(lt,   t[0], t[1]);
            uint8_t p2 = AVG3(t[0], t[1], t[2]);
            uint8_t p3 = AVG3(t[1], t[2], t[3]);
            uint8_t *r0 = dst;
            uint8_t *r1 = dst + stride;
            uint8_t *r2 = dst + 2u * stride;
            uint8_t *r3 = dst + 3u * stride;
            r0[0] = z0; r0[1] = p1; r0[2] = p2; r0[3] = p3;
            r1[0] = m1; r1[1] = z0; r1[2] = p1; r1[3] = p2;
            r2[0] = m2; r2[1] = m1; r2[2] = z0; r2[3] = p1;
            r3[0] = m3; r3[1] = m2; r3[2] = m1; r3[3] = z0;
        }
        break;

    case 5: /* Vertical-Right */
        {
            uint8_t vr0 = AVG2(lt,   t[0]);
            uint8_t vr2 = AVG2(t[0], t[1]);
            uint8_t vr4 = AVG2(t[1], t[2]);
            uint8_t vr6 = AVG2(t[2], t[3]);
            uint8_t vr1 = AVG3(lt,   t[0], t[1]);
            uint8_t vr3 = AVG3(t[0], t[1], t[2]);
            uint8_t vr5 = AVG3(t[1], t[2], t[3]);
            uint8_t vm1 = AVG3(l[0], lt,   t[0]);
            uint8_t vm2 = AVG3(lt,   l[0], l[1]);
            uint8_t vm3 = AVG3(l[0], l[1], l[2]);
            uint8_t *r0 = dst;
            uint8_t *r1 = dst + stride;
            uint8_t *r2 = dst + 2u * stride;
            uint8_t *r3 = dst + 3u * stride;
            r0[0] = vr0; r0[1] = vr2; r0[2] = vr4; r0[3] = vr6;
            r1[0] = vm1; r1[1] = vr1; r1[2] = vr3; r1[3] = vr5;
            r2[0] = vm2; r2[1] = vr0; r2[2] = vr2; r2[3] = vr4;
            r3[0] = vm3; r3[1] = vm1; r3[2] = vr1; r3[3] = vr3;
        }
        break;

    case 6: /* Horizontal-Down */
        {
            uint8_t hd0 = AVG2(lt,   l[0]);
            uint8_t hd2 = AVG2(l[0], l[1]);
            uint8_t hd4 = AVG2(l[1], l[2]);
            uint8_t hd6 = AVG2(l[2], l[3]);
            uint8_t hd1 = AVG3(lt,   l[0], l[1]);
            uint8_t hd3 = AVG3(l[0], l[1], l[2]);
            uint8_t hd5 = AVG3(l[1], l[2], l[3]);
            uint8_t hm1 = AVG3(t[0], lt,   l[0]);
            uint8_t hm2 = AVG3(lt,   t[0], t[1]);
            uint8_t hm3 = AVG3(t[0], t[1], t[2]);
            uint8_t *r0 = dst;
            uint8_t *r1 = dst + stride;
            uint8_t *r2 = dst + 2u * stride;
            uint8_t *r3 = dst + 3u * stride;
            r0[0] = hd0; r0[1] = hm1; r0[2] = hm2; r0[3] = hm3;
            r1[0] = hd2; r1[1] = hd1; r1[2] = hd0; r1[3] = hm1;
            r2[0] = hd4; r2[1] = hd3; r2[2] = hd2; r2[3] = hd1;
            r3[0] = hd6; r3[1] = hd5; r3[2] = hd4; r3[3] = hd3;
        }
        break;

    case 7: /* Vertical-Left */
        {
            uint8_t e0 = AVG2(t[0], t[1]);
            uint8_t e1 = AVG2(t[1], t[2]);
            uint8_t e2 = AVG2(t[2], t[3]);
            uint8_t e3 = AVG2(t[3], t[4]);
            uint8_t e4 = AVG2(t[4], t[5]);
            uint8_t o0 = AVG3(t[0], t[1], t[2]);
            uint8_t o1 = AVG3(t[1], t[2], t[3]);
            uint8_t o2 = AVG3(t[2], t[3], t[4]);
            uint8_t o3 = AVG3(t[3], t[4], t[5]);
            uint8_t o4 = AVG3(t[4], t[5], t[6]);
            uint8_t *r0 = dst;
            uint8_t *r1 = dst + stride;
            uint8_t *r2 = dst + 2u * stride;
            uint8_t *r3 = dst + 3u * stride;
            r0[0] = e0; r0[1] = e1; r0[2] = e2; r0[3] = e3;
            r1[0] = o0; r1[1] = o1; r1[2] = o2; r1[3] = o3;
            r2[0] = e1; r2[1] = e2; r2[2] = e3; r2[3] = e4;
            r3[0] = o1; r3[1] = o2; r3[2] = o3; r3[3] = o4;
        }
        break;

    case 8: /* Horizontal-Up */
        {
            uint8_t hu0 = AVG2(l[0], l[1]);
            uint8_t hu1 = AVG3(l[0], l[1], l[2]);
            uint8_t hu2 = AVG2(l[1], l[2]);
            uint8_t hu3 = AVG3(l[1], l[2], l[3]);
            uint8_t hu4 = AVG2(l[2], l[3]);
            uint8_t hu5 = AVG3(l[2], l[3], l[3]);
            uint8_t hu6 = l[3];
            uint8_t *r0 = dst;
            uint8_t *r1 = dst + stride;
            uint8_t *r2 = dst + 2u * stride;
            uint8_t *r3 = dst + 3u * stride;
            r0[0] = hu0; r0[1] = hu1; r0[2] = hu2; r0[3] = hu3;
            r1[0] = hu2; r1[1] = hu3; r1[2] = hu4; r1[3] = hu5;
            r2[0] = hu4; r2[1] = hu5; r2[2] = hu6; r2[3] = hu6;
            r3[0] = hu6; r3[1] = hu6; r3[2] = hu6; r3[3] = hu6;
        }
        break;

    default:
        for (y = 0; y < 4; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            r[0] = 128u; r[1] = 128u; r[2] = 128u; r[3] = 128u;
        }
        break;
    }
}

/*
 * Clause 8.3.2.2: Intra_8x8 sample prediction (modes 0..8), including the mandatory
 * 1-2-1 low-pass reference sample filtering (Clause 8.3.2.2.1).
 */
C64_HOT void c64avc_intra_pred_8x8(uint8_t *dst, uint32_t stride,
                                   const uint8_t *top, const uint8_t *left, uint8_t top_left,
                                   int mode, int avail_top, int avail_left, int avail_tl, int avail_tr)
{
    uint8_t raw_t[16];
    uint8_t raw_l[8];
    /* pt[0] = filtered p'[-1,-1], pt[1..16] = filtered p'[0..15,-1] */
    uint8_t pt[17];
    /* pl[0] = filtered p'[-1,-1], pl[1..8]  = filtered p'[-1,0..7] */
    uint8_t pl[9];
    uint8_t *ft = &pt[1];
    uint8_t *fl = &pl[1];
    uint8_t ftl;
    int x, y;

    if (avail_top && top) {
        for (x = 0; x < 8; x++) {
            raw_t[x] = top[x];
        }
        if (avail_tr) {
            for (x = 8; x < 16; x++) {
                raw_t[x] = top[x];
            }
        } else {
            for (x = 8; x < 16; x++) {
                raw_t[x] = raw_t[7];
            }
        }
    } else {
        for (x = 0; x < 16; x++) {
            raw_t[x] = 128u;
        }
    }

    if (avail_left && left) {
        for (y = 0; y < 8; y++) {
            raw_l[y] = left[y];
        }
    } else {
        for (y = 0; y < 8; y++) {
            raw_l[y] = 128u;
        }
    }

    /* Clause 8.3.2.2.1: Reference sample filtering */
    if (avail_top) {
        if (avail_tl) {
            ft[0] = AVG3(top_left, raw_t[0], raw_t[1]);
        } else {
            ft[0] = (uint8_t)((3 * (int)raw_t[0] + (int)raw_t[1] + 2) >> 2);
        }
        for (x = 1; x <= 14; x++) {
            ft[x] = AVG3(raw_t[x - 1], raw_t[x], raw_t[x + 1]);
        }
        ft[15] = (uint8_t)(((int)raw_t[14] + 3 * (int)raw_t[15] + 2) >> 2);
    } else {
        for (x = 0; x < 16; x++) {
            ft[x] = 128u;
        }
    }

    if (avail_tl) {
        if (avail_top && avail_left) {
            ftl = AVG3(raw_t[0], top_left, raw_l[0]);
        } else if (avail_top) {
            ftl = (uint8_t)((3 * (int)top_left + (int)raw_t[0] + 2) >> 2);
        } else if (avail_left) {
            ftl = (uint8_t)((3 * (int)top_left + (int)raw_l[0] + 2) >> 2);
        } else {
            ftl = top_left;
        }
    } else {
        ftl = 128u;
    }

    if (avail_left) {
        if (avail_tl) {
            fl[0] = AVG3(top_left, raw_l[0], raw_l[1]);
        } else {
            fl[0] = (uint8_t)((3 * (int)raw_l[0] + (int)raw_l[1] + 2) >> 2);
        }
        for (y = 1; y <= 6; y++) {
            fl[y] = AVG3(raw_l[y - 1], raw_l[y], raw_l[y + 1]);
        }
        fl[7] = (uint8_t)(((int)raw_l[6] + 3 * (int)raw_l[7] + 2) >> 2);
    } else {
        for (y = 0; y < 8; y++) {
            fl[y] = 128u;
        }
    }

    pt[0] = ftl;
    pl[0] = ftl;

    switch (mode) {
    case 0: /* Vertical */
        for (y = 0; y < 8; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            for (x = 0; x < 8; x++) {
                r[x] = ft[x];
            }
        }
        break;

    case 1: /* Horizontal */
        for (y = 0; y < 8; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            uint8_t v = fl[y];
            for (x = 0; x < 8; x++) {
                r[x] = v;
            }
        }
        break;

    case 2: /* DC */
        {
            uint8_t dc;
            int sum = 0;
            if (avail_top && avail_left) {
                for (x = 0; x < 8; x++) {
                    sum += (int)ft[x] + (int)fl[x];
                }
                dc = (uint8_t)((sum + 8) >> 4);
            } else if (avail_top) {
                for (x = 0; x < 8; x++) {
                    sum += (int)ft[x];
                }
                dc = (uint8_t)((sum + 4) >> 3);
            } else if (avail_left) {
                for (y = 0; y < 8; y++) {
                    sum += (int)fl[y];
                }
                dc = (uint8_t)((sum + 4) >> 3);
            } else {
                dc = 128u;
            }
            for (y = 0; y < 8; y++) {
                uint8_t *r = dst + (uint32_t)y * stride;
                for (x = 0; x < 8; x++) {
                    r[x] = dc;
                }
            }
        }
        break;

    case 3: /* Diagonal Down-Left */
        for (y = 0; y < 8; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            for (x = 0; x < 8; x++) {
                if (x == 7 && y == 7) {
                    r[x] = AVG3(ft[14], ft[15], ft[15]);
                } else {
                    r[x] = AVG3(ft[x + y], ft[x + y + 1], ft[x + y + 2]);
                }
            }
        }
        break;

    case 4: /* Diagonal Down-Right */
        for (y = 0; y < 8; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            for (x = 0; x < 8; x++) {
                if (x > y) {
                    int d = x - y;
                    r[x] = AVG3(pt[d - 1], pt[d], pt[d + 1]);
                } else if (x < y) {
                    int d = y - x;
                    r[x] = AVG3(pl[d - 1], pl[d], pl[d + 1]);
                } else {
                    r[x] = AVG3(pl[1], pt[0], pt[1]);
                }
            }
        }
        break;

    case 5: /* Vertical-Right */
        for (y = 0; y < 8; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            for (x = 0; x < 8; x++) {
                int zvr = 2 * x - y;
                if (zvr >= 0) {
                    int idx = x - (y >> 1);
                    if ((zvr & 1) == 0) {
                        r[x] = AVG2(pt[idx], pt[idx + 1]);
                    } else {
                        r[x] = AVG3(pt[idx - 1], pt[idx], pt[idx + 1]);
                    }
                } else if (zvr == -1) {
                    r[x] = AVG3(pl[1], pt[0], pt[1]);
                } else {
                    int k = -zvr;
                    r[x] = AVG3(pl[k], pl[k - 1], pl[k - 2]);
                }
            }
        }
        break;

    case 6: /* Horizontal-Down */
        for (y = 0; y < 8; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            for (x = 0; x < 8; x++) {
                int zhd = 2 * y - x;
                if (zhd >= 0) {
                    int idx = y - (x >> 1);
                    if ((zhd & 1) == 0) {
                        r[x] = AVG2(pl[idx], pl[idx + 1]);
                    } else {
                        r[x] = AVG3(pl[idx - 1], pl[idx], pl[idx + 1]);
                    }
                } else if (zhd == -1) {
                    r[x] = AVG3(pt[1], pl[0], pl[1]);
                } else {
                    int k = -zhd;
                    r[x] = AVG3(pt[k], pt[k - 1], pt[k - 2]);
                }
            }
        }
        break;

    case 7: /* Vertical-Left */
        for (y = 0; y < 8; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            int y2 = y >> 1;
            if ((y & 1) == 0) {
                for (x = 0; x < 8; x++) {
                    r[x] = AVG2(ft[x + y2], ft[x + y2 + 1]);
                }
            } else {
                for (x = 0; x < 8; x++) {
                    r[x] = AVG3(ft[x + y2], ft[x + y2 + 1], ft[x + y2 + 2]);
                }
            }
        }
        break;

    case 8: /* Horizontal-Up */
        for (y = 0; y < 8; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            for (x = 0; x < 8; x++) {
                int zhu = x + 2 * y;
                if (zhu < 13) {
                    int idx = y + (x >> 1);
                    if ((zhu & 1) == 0) {
                        r[x] = AVG2(fl[idx], fl[idx + 1]);
                    } else {
                        r[x] = AVG3(fl[idx], fl[idx + 1], fl[idx + 2]);
                    }
                } else if (zhu == 13) {
                    r[x] = AVG3(fl[6], fl[7], fl[7]);
                } else {
                    r[x] = fl[7];
                }
            }
        }
        break;

    default:
        for (y = 0; y < 8; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            for (x = 0; x < 8; x++) {
                r[x] = 128u;
            }
        }
        break;
    }
}

/*
 * Clause 8.3.3: Intra_16x16 sample prediction (0=Vert, 1=Horiz, 2=DC, 3=Plane).
 */
C64_HOT void c64avc_intra_pred_16x16(uint8_t *dst, uint32_t stride,
                                     const uint8_t *top, const uint8_t *left, uint8_t top_left,
                                     int mode, int avail_top, int avail_left)
{
    int x, y;

    switch (mode) {
    case 0: /* Vertical */
        if (avail_top && top) {
            for (y = 0; y < 16; y++) {
                uint8_t *r = dst + (uint32_t)y * stride;
                for (x = 0; x < 16; x++) {
                    r[x] = top[x];
                }
            }
        } else {
            for (y = 0; y < 16; y++) {
                uint8_t *r = dst + (uint32_t)y * stride;
                for (x = 0; x < 16; x++) {
                    r[x] = 128u;
                }
            }
        }
        break;

    case 1: /* Horizontal */
        if (avail_left && left) {
            for (y = 0; y < 16; y++) {
                uint8_t *r = dst + (uint32_t)y * stride;
                uint8_t v = left[y];
                for (x = 0; x < 16; x++) {
                    r[x] = v;
                }
            }
        } else {
            for (y = 0; y < 16; y++) {
                uint8_t *r = dst + (uint32_t)y * stride;
                for (x = 0; x < 16; x++) {
                    r[x] = 128u;
                }
            }
        }
        break;

    case 2: /* DC */
        {
            uint8_t dc;
            int sum = 0;
            if (avail_top && avail_left && top && left) {
                for (x = 0; x < 16; x++) {
                    sum += (int)top[x] + (int)left[x];
                }
                dc = (uint8_t)((sum + 16) >> 5);
            } else if (avail_top && top) {
                for (x = 0; x < 16; x++) {
                    sum += (int)top[x];
                }
                dc = (uint8_t)((sum + 8) >> 4);
            } else if (avail_left && left) {
                for (y = 0; y < 16; y++) {
                    sum += (int)left[y];
                }
                dc = (uint8_t)((sum + 8) >> 4);
            } else {
                dc = 128u;
            }
            for (y = 0; y < 16; y++) {
                uint8_t *r = dst + (uint32_t)y * stride;
                for (x = 0; x < 16; x++) {
                    r[x] = dc;
                }
            }
        }
        break;

    case 3: /* Plane (Clause 8.3.3.4) */
        if (avail_top && avail_left && top && left) {
            int32_t H = 0;
            int32_t V = 0;
            int32_t a, b, c;
            for (x = 0; x < 7; x++) {
                H += (x + 1) * ((int32_t)top[8 + x] - (int32_t)top[6 - x]);
                V += (x + 1) * ((int32_t)left[8 + x] - (int32_t)left[6 - x]);
            }
            H += 8 * ((int32_t)top[15] - (int32_t)top_left);
            V += 8 * ((int32_t)left[15] - (int32_t)top_left);

            a = 16 * ((int32_t)left[15] + (int32_t)top[15]);
            b = (5 * H + 32) >> 6;
            c = (5 * V + 32) >> 6;

            for (y = 0; y < 16; y++) {
                uint8_t *r = dst + (uint32_t)y * stride;
                int32_t base = a + c * (y - 7) + 16;
                for (x = 0; x < 16; x++) {
                    r[x] = clip_u8((base + b * (x - 7)) >> 5);
                }
            }
        } else {
            for (y = 0; y < 16; y++) {
                uint8_t *r = dst + (uint32_t)y * stride;
                for (x = 0; x < 16; x++) {
                    r[x] = 128u;
                }
            }
        }
        break;

    default:
        for (y = 0; y < 16; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            for (x = 0; x < 16; x++) {
                r[x] = 128u;
            }
        }
        break;
    }
}

/*
 * Clause 8.3.4: Intra_Chroma 8x8 prediction on NV12 interleaved CbCr
 * (0=DC, 1=Horiz, 2=Vert, 3=Plane).
 */
C64_HOT void c64avc_intra_pred_chroma(uint8_t *dst_uv, uint32_t stride,
                                      const uint8_t *top_uv, const uint8_t *left_uv,
                                      uint8_t tl_cb, uint8_t tl_cr,
                                      int mode, int avail_top, int avail_left)
{
    int x, y, p;

    switch (mode) {
    case 0: /* DC (Clause 8.3.4.1, 4x4 sub-block rules) */
        for (p = 0; p < 2; p++) {
            int t0 = 0, t1 = 0, l0 = 0, l1 = 0;
            uint8_t dc00, dc10, dc01, dc11;

            if (avail_top && top_uv) {
                t0 = (int)top_uv[0 * 2 + p] + top_uv[1 * 2 + p] + top_uv[2 * 2 + p] + top_uv[3 * 2 + p];
                t1 = (int)top_uv[4 * 2 + p] + top_uv[5 * 2 + p] + top_uv[6 * 2 + p] + top_uv[7 * 2 + p];
            }
            if (avail_left && left_uv) {
                l0 = (int)left_uv[0 * 2 + p] + left_uv[1 * 2 + p] + left_uv[2 * 2 + p] + left_uv[3 * 2 + p];
                l1 = (int)left_uv[4 * 2 + p] + left_uv[5 * 2 + p] + left_uv[6 * 2 + p] + left_uv[7 * 2 + p];
            }

            /* Top-left 4x4 (0,0) */
            if (avail_top && avail_left && top_uv && left_uv) {
                dc00 = (uint8_t)((t0 + l0 + 4) >> 3);
            } else if (avail_top && top_uv) {
                dc00 = (uint8_t)((t0 + 2) >> 2);
            } else if (avail_left && left_uv) {
                dc00 = (uint8_t)((l0 + 2) >> 2);
            } else {
                dc00 = 128u;
            }

            /* Top-right 4x4 (4,0) */
            if (avail_top && top_uv) {
                dc10 = (uint8_t)((t1 + 2) >> 2);
            } else if (avail_left && left_uv) {
                dc10 = (uint8_t)((l0 + 2) >> 2);
            } else {
                dc10 = 128u;
            }

            /* Bottom-left 4x4 (0,4) */
            if (avail_left && left_uv) {
                dc01 = (uint8_t)((l1 + 2) >> 2);
            } else if (avail_top && top_uv) {
                dc01 = (uint8_t)((t0 + 2) >> 2);
            } else {
                dc01 = 128u;
            }

            /* Bottom-right 4x4 (4,4) */
            if (avail_top && avail_left && top_uv && left_uv) {
                dc11 = (uint8_t)((t1 + l1 + 4) >> 3);
            } else if (avail_top && top_uv) {
                dc11 = (uint8_t)((t1 + 2) >> 2);
            } else if (avail_left && left_uv) {
                dc11 = (uint8_t)((l1 + 2) >> 2);
            } else {
                dc11 = 128u;
            }

            for (y = 0; y < 4; y++) {
                uint8_t *r = dst_uv + (uint32_t)y * stride + (uint32_t)p;
                r[0] = dc00; r[2] = dc00; r[4] = dc00; r[6] = dc00;
                r[8] = dc10; r[10] = dc10; r[12] = dc10; r[14] = dc10;
            }
            for (y = 4; y < 8; y++) {
                uint8_t *r = dst_uv + (uint32_t)y * stride + (uint32_t)p;
                r[0] = dc01; r[2] = dc01; r[4] = dc01; r[6] = dc01;
                r[8] = dc11; r[10] = dc11; r[12] = dc11; r[14] = dc11;
            }
        }
        break;

    case 1: /* Horizontal (Clause 8.3.4.2) */
        if (avail_left && left_uv) {
            for (y = 0; y < 8; y++) {
                uint8_t *r = dst_uv + (uint32_t)y * stride;
                uint8_t cb = left_uv[2 * y + 0];
                uint8_t cr = left_uv[2 * y + 1];
                for (x = 0; x < 8; x++) {
                    r[2 * x + 0] = cb;
                    r[2 * x + 1] = cr;
                }
            }
        } else {
            for (y = 0; y < 8; y++) {
                uint8_t *r = dst_uv + (uint32_t)y * stride;
                for (x = 0; x < 16; x++) {
                    r[x] = 128u;
                }
            }
        }
        break;

    case 2: /* Vertical (Clause 8.3.4.3) */
        if (avail_top && top_uv) {
            for (y = 0; y < 8; y++) {
                uint8_t *r = dst_uv + (uint32_t)y * stride;
                for (x = 0; x < 16; x++) {
                    r[x] = top_uv[x];
                }
            }
        } else {
            for (y = 0; y < 8; y++) {
                uint8_t *r = dst_uv + (uint32_t)y * stride;
                for (x = 0; x < 16; x++) {
                    r[x] = 128u;
                }
            }
        }
        break;

    case 3: /* Plane (Clause 8.3.4.4, 4:2:0) */
        if (avail_top && avail_left && top_uv && left_uv) {
            for (p = 0; p < 2; p++) {
                uint8_t tl = (p == 0) ? tl_cb : tl_cr;
                int32_t H = 0;
                int32_t V = 0;
                int32_t a, b, c;

                for (x = 0; x < 3; x++) {
                    H += (x + 1) * ((int32_t)top_uv[(4 + x) * 2 + p] - (int32_t)top_uv[(2 - x) * 2 + p]);
                    V += (x + 1) * ((int32_t)left_uv[(4 + x) * 2 + p] - (int32_t)left_uv[(2 - x) * 2 + p]);
                }
                H += 4 * ((int32_t)top_uv[7 * 2 + p] - (int32_t)tl);
                V += 4 * ((int32_t)left_uv[7 * 2 + p] - (int32_t)tl);

                a = 16 * ((int32_t)left_uv[7 * 2 + p] + (int32_t)top_uv[7 * 2 + p]);
                b = (34 * H + 32) >> 6;
                c = (34 * V + 32) >> 6;

                for (y = 0; y < 8; y++) {
                    uint8_t *r = dst_uv + (uint32_t)y * stride + (uint32_t)p;
                    int32_t base = a + c * (y - 3) + 16;
                    for (x = 0; x < 8; x++) {
                        r[2 * x] = clip_u8((base + b * (x - 3)) >> 5);
                    }
                }
            }
        } else {
            for (y = 0; y < 8; y++) {
                uint8_t *r = dst_uv + (uint32_t)y * stride;
                for (x = 0; x < 16; x++) {
                    r[x] = 128u;
                }
            }
        }
        break;

    default:
        for (y = 0; y < 8; y++) {
            uint8_t *r = dst_uv + (uint32_t)y * stride;
            for (x = 0; x < 16; x++) {
                r[x] = 128u;
            }
        }
        break;
    }
}

/* Compact branchless neighbor availability check for intra MB reconstruction */
C64_INLINE int nb_intra_ok(const c64avc_mb_nb_t *nb, uint16_t cur_sid, int cip)
{
    return (nb->slice_id == cur_sid) & ((!cip) | ((nb->flags & MBF_INTRA) != 0u));
}

/* Load a vertical column of n luma bytes from row_y[by..by+n-1][lx] */
#ifdef _TMS320C6X
#pragma FUNC_CANNOT_INLINE(load_left_col)
#pragma FUNCTION_OPTIONS(load_left_col, "-ms3")
#endif
C64_HOT static void load_left_col(uint8_t *dst, const uint8_t *col, int n)
{
    int k;
#ifdef _TMS320C6X
#pragma UNROLL(1)
#endif
    for (k = 0; k < n; k++) {
        dst[k] = *col;
        col += C64AVC_MAX_WIDTH;
    }
}

/*
 * Reconstruct an Intra macroblock (I_4x4, I_8x8, I_16x16; I_PCM is already written by CABAC)
 * directly into L2SCR row_y / row_uv.
 */
#ifdef _TMS320C6X
#pragma FUNCTION_OPTIONS(c64avc_reconstruct_intra_mb, "-ms3")
#endif
C64_HOT void c64avc_reconstruct_intra_mb(c64avc_dec_t *dec, c64avc_mb_t *mb, uint32_t mb_x, uint32_t mb_y)
{
    c64avc_l2scr_t *scr = dec->scr;
    uint32_t mb_x16 = mb_x * 16u;
    uint8_t *mb_y_dst;
    uint8_t *mb_uv_dst;
    const uint8_t *intra_top_y = &dec->intra_top_y[mb_x16];
    uint16_t cur_sid = dec->cur_slice_id;
    int cip = (int)dec->cur_cip;
    int mb_avail_left, mb_avail_top, mb_avail_tl, mb_avail_tr;
    uint8_t left_uv[16];
    const uint8_t *top_uv;
    uint8_t tl_y, tl_cb, tl_cr;
    int b, r;

    if (mb->mb_type == MB_I_PCM) {
        return;
    }

    mb_y_dst  = &scr->row_y[0][mb_x16];
    mb_uv_dst = &scr->row_uv[0][mb_x16];

    /* Use next_top[mb_x - 1] and top_mb[mb_x - 1] (immutable during row, safe for multi-MB batching) */
    mb_avail_left = (mb_x > 0u) ? nb_intra_ok(&scr->next_top[mb_x - 1u], cur_sid, cip) : 0;
    mb_avail_top  = (mb_y > 0u) ? nb_intra_ok(&dec->top_mb[mb_x], cur_sid, cip) : 0;
    mb_avail_tl   = (mb_x > 0u && mb_y > 0u) ? nb_intra_ok(&dec->top_mb[mb_x - 1u], cur_sid, cip) : 0;
    mb_avail_tr   = (mb_y > 0u && mb_x + 1u < (uint32_t)dec->cur_mb_w)
                  ? nb_intra_ok(&dec->top_mb[mb_x + 1u], cur_sid, cip) : 0;
    if (mb_x > 0u && mb_y > 0u) {
        tl_y  = dec->intra_top_y[mb_x16 - 1u];
        tl_cb = dec->intra_top_uv[mb_x16 - 2u];
        tl_cr = dec->intra_top_uv[mb_x16 - 1u];
    } else {
        tl_y  = 128u;
        tl_cb = 128u;
        tl_cr = 128u;
    }

    /* ---- Luma reconstruction ---- */
    if (mb->mb_type == MB_I_4x4) {
        int scan;
#ifdef _TMS320C6X
#pragma UNROLL(1)
#endif
        for (scan = 0; scan < 16; scan++) {
            uint8_t blk4 = c64avc_scan4x4_to_raster[scan];
            uint32_t bx = (uint32_t)(blk4 & 3u) * 4u;
            uint32_t by = (uint32_t)(blk4 >> 2) * 4u;
            int avail_top  = (by > 0u) ? 1 : mb_avail_top;
            int avail_left = (bx > 0u) ? 1 : mb_avail_left;
            int avail_tr;
            const uint8_t *top_ptr = NULL;
            uint8_t left_px[4];
            uint8_t tl_px;
            uint8_t *blk_dst = mb_y_dst + by * C64AVC_MAX_WIDTH + bx;

            if (by == 0u) {
                avail_tr = (bx == 12u) ? mb_avail_tr : mb_avail_top;
            } else {
                avail_tr = (bx != 12u && blk4 != 5u && blk4 != 13u);
            }

            if (avail_top) {
                top_ptr = (by == 0u) ? (intra_top_y + bx) : (blk_dst - C64AVC_MAX_WIDTH);
            }
            if (avail_left) {
                load_left_col(left_px, blk_dst - 1, 4);
            }

            if (bx == 0u && by == 0u) {
                tl_px = tl_y;
            } else if (by == 0u) {
                tl_px = avail_top ? intra_top_y[bx - 1u] : 128u;
            } else if (bx == 0u) {
                tl_px = avail_left ? *(blk_dst - C64AVC_MAX_WIDTH - 1) : 128u;
            } else {
                tl_px = *(blk_dst - C64AVC_MAX_WIDTH - 1);
            }

            c64avc_intra_pred_4x4(blk_dst, C64AVC_MAX_WIDTH,
                                  top_ptr,
                                  avail_left ? left_px : NULL,
                                  tl_px,
                                  (int)mb->intra4x4_mode[blk4],
                                  avail_top, avail_left, avail_tr);

            if ((mb->cbf_y & (uint16_t)(1u << blk4)) != 0u) {
                c64avc_iq_idct_4x4_add(blk_dst, C64AVC_MAX_WIDTH,
                                       mb->coeff_y[blk4], (int)mb->qp_y,
                                       dec->scale4x4[0], 0, 0);
            }
        }
    } else if (mb->mb_type == MB_I_8x8) {
        int blk8;
#ifdef _TMS320C6X
#pragma UNROLL(1)
#endif
        for (blk8 = 0; blk8 < 4; blk8++) {
            uint32_t bx = (uint32_t)(blk8 & 1) * 8u;
            uint32_t by = (uint32_t)(blk8 >> 1) * 8u;
            int mode = (int)mb->intra4x4_mode[(blk8 >> 1) * 8 + (blk8 & 1) * 2];
            int avail_top  = (blk8 >= 2) ? 1 : mb_avail_top;
            int avail_left = (blk8 & 1)  ? 1 : mb_avail_left;
            int avail_tl   = (blk8 == 0) ? mb_avail_tl : (blk8 == 1) ? mb_avail_top : (blk8 == 2) ? mb_avail_left : 1;
            int avail_tr   = (blk8 == 0) ? mb_avail_top : (blk8 == 1) ? mb_avail_tr : (blk8 == 2) ? 1 : 0;
            const uint8_t *top_ptr = NULL;
            uint8_t left_px[8];
            uint8_t tl_px = 128u;
            uint8_t *blk_dst = mb_y_dst + by * C64AVC_MAX_WIDTH + bx;

            if (avail_top) {
                top_ptr = (by == 0u) ? (intra_top_y + bx) : (blk_dst - C64AVC_MAX_WIDTH);
            }
            if (avail_left) {
                load_left_col(left_px, blk_dst - 1, 8);
            }

            if (blk8 == 0) {
                tl_px = tl_y;
            } else if (avail_tl) {
                tl_px = (blk8 == 1) ? intra_top_y[7] : *(blk_dst - C64AVC_MAX_WIDTH - 1);
            }

            c64avc_intra_pred_8x8(blk_dst, C64AVC_MAX_WIDTH,
                                  top_ptr,
                                  avail_left ? left_px : NULL,
                                  tl_px, mode,
                                  avail_top, avail_left, avail_tl, avail_tr);

            if ((mb->cbp_luma & (uint8_t)(1u << blk8)) != 0u) {
                const int16_t *c8 = ((const int16_t *)mb->coeff_y) + blk8 * 64;
                c64avc_iq_idct_8x8_add(blk_dst, C64AVC_MAX_WIDTH,
                                       c8, (int)mb->qp_y, dec->scale8x8[0]);
            }
        }
    } else if (mb->mb_type == MB_I_16x16) {
        uint8_t left_px[16];
        int has_y_dc = (mb->cbf_dc & 1u) != 0u;
        int blk4;

        if (mb_avail_left) {
            load_left_col(left_px, mb_y_dst - 1, 16);
        }

        c64avc_intra_pred_16x16(mb_y_dst, C64AVC_MAX_WIDTH,
                                mb_avail_top ? intra_top_y : NULL,
                                mb_avail_left ? left_px : NULL,
                                tl_y,
                                (int)mb->i16_pred_mode,
                                mb_avail_top, mb_avail_left);

        if (has_y_dc) {
            c64avc_idct_dc_4x4(mb->dc_y, (int)mb->qp_y, dec->scale4x4[0]);
        }

#ifdef _TMS320C6X
#pragma UNROLL(1)
#endif
        for (blk4 = 0; blk4 < 16; blk4++) {
            int has_ac = (mb->cbf_y & (uint16_t)(1u << blk4)) != 0u;
            int16_t dc_val = has_y_dc ? mb->dc_y[blk4] : (int16_t)0;
            if (has_ac || (((int32_t)dc_val + 32) >> 6) != 0) {
                uint32_t bx = (uint32_t)(blk4 & 3) * 4u;
                uint32_t by = (uint32_t)(blk4 >> 2) * 4u;
                c64avc_iq_idct_4x4_add(mb_y_dst + by * C64AVC_MAX_WIDTH + bx,
                                       C64AVC_MAX_WIDTH,
                                       has_ac ? mb->coeff_y[blk4] : NULL,
                                       (int)mb->qp_y, dec->scale4x4[0],
                                       1, dc_val);
            }
        }
    }

    /* ---- Chroma reconstruction (NV12) ---- */
    top_uv = mb_avail_top ? &dec->intra_top_uv[mb_x16] : NULL;
    if (mb_avail_left) {
        const uint8_t *luv = mb_uv_dst - 2;
#ifdef _TMS320C6X
#pragma UNROLL(1)
#endif
        for (r = 0; r < 8; r++) {
            left_uv[2 * r + 0] = luv[0];
            left_uv[2 * r + 1] = luv[1];
            luv += C64AVC_MAX_WIDTH;
        }
    }

    c64avc_intra_pred_chroma(mb_uv_dst, C64AVC_MAX_WIDTH,
                             top_uv,
                             mb_avail_left ? left_uv : NULL,
                             tl_cb, tl_cr,
                             (int)mb->chroma_pred_mode,
                             mb_avail_top, mb_avail_left);

    if (mb->cbp_chroma > 0u) {
        int p;
#ifdef _TMS320C6X
#pragma UNROLL(1)
#endif
        for (p = 0; p < 2; p++) {
            int has_dc = (mb->cbf_dc & (uint8_t)(2u << p)) != 0u;
            int16_t *dc_p = (p == 0) ? mb->dc_cb : mb->dc_cr;
            uint8_t cbf_p = (p == 0) ? mb->cbf_cb : mb->cbf_cr;
            int qp_c = (p == 0) ? (int)mb->qp_cb : (int)mb->qp_cr;
            const uint8_t *sl = dec->scale4x4[1 + p];

            if (has_dc) {
                c64avc_idct_dc_2x2(dc_p, qp_c, sl);
            }
#ifdef _TMS320C6X
#pragma UNROLL(1)
#endif
            for (b = 0; b < 4; b++) {
                int has_ac = (mb->cbp_chroma >= 2u) && ((cbf_p & (uint8_t)(1u << b)) != 0u);
                int16_t dc_val = has_dc ? dc_p[b] : (int16_t)0;
                if (has_ac || (((int32_t)dc_val + 32) >> 6) != 0) {
                    uint32_t bx = (uint32_t)(b & 1) * 4u;
                    uint32_t by = (uint32_t)(b >> 1) * 4u;
                    const int16_t *ac_p = (p == 0) ? mb->coeff_cb[b] : mb->coeff_cr[b];
                    c64avc_iq_idct_4x4_chroma_add(mb_uv_dst + by * C64AVC_MAX_WIDTH + bx * 2u,
                                                  C64AVC_MAX_WIDTH, p,
                                                  has_ac ? ac_p : NULL,
                                                  qp_c, sl, dc_val);
                }
            }
        }
    }
}

#endif /* _TMS320C6X */
