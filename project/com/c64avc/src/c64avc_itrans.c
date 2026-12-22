/*
 * c64avc_itrans.c: H.264 High Profile inverse quantization & transforms (Clauses 8.5.10-8.5.13).
 * Strict C89 + <stdint.h>, zero malloc/stdio/float, UBSan-clean (no left-shift of negative ints).
 * C64x SIMD fast paths under #ifdef _TMS320C6X (100% bit-exact with portable C).
 */
#include "c64avc_internal.h"
#include <stddef.h>
#ifdef _TMS320C6X
#include <c6x.h>
#endif

/* Packed (qp/6)<<3 | (qp%6) for qp = 0..51: avoids integer division in hot transform paths */
static const uint8_t qp_per_rem[52] = {
    0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u,
    0x08u, 0x09u, 0x0Au, 0x0Bu, 0x0Cu, 0x0Du,
    0x10u, 0x11u, 0x12u, 0x13u, 0x14u, 0x15u,
    0x18u, 0x19u, 0x1Au, 0x1Bu, 0x1Cu, 0x1Du,
    0x20u, 0x21u, 0x22u, 0x23u, 0x24u, 0x25u,
    0x28u, 0x29u, 0x2Au, 0x2Bu, 0x2Cu, 0x2Du,
    0x30u, 0x31u, 0x32u, 0x33u, 0x34u, 0x35u,
    0x38u, 0x39u, 0x3Au, 0x3Bu, 0x3Cu, 0x3Du,
    0x40u, 0x41u, 0x42u, 0x43u
};

#ifndef _TMS320C6X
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
#endif

C64_INLINE int clamp_qp(int qp)
{
    if (qp < 0) {
        return 0;
    }
    if (qp > 51) {
        return 51;
    }
    return qp;
}

/*
 * Clause 8.5.10: Inverse 4x4 Hadamard transform + scaling for Intra_16x16 luma DC.
 * Input/output dc[16] is in 4x4 raster order.
 */
#ifdef _TMS320C6X
#pragma FUNCTION_OPTIONS(c64avc_idct_dc_4x4, "-ms2")
#endif
C64_HOT void c64avc_idct_dc_4x4(int16_t dc[16], int qp, const uint8_t *scale_list)
{
    uint8_t qpr;
    int qp_c, qp_per, qp_rem;
    int32_t ls0;

    qp_c = clamp_qp(qp);
    qpr = qp_per_rem[qp_c];
    qp_per = (int)(qpr >> 3);
    qp_rem = (int)(qpr & 7u);
    if (!scale_list) {
        scale_list = c64avc_flat_scale_4x4;
    }
    ls0 = (int32_t)scale_list[0] * (int32_t)c64avc_dequant_4x4[qp_rem][0];

#ifdef _TMS320C6X
    {
        /* 2-lane 16-bit SIMD 4x4 Hadamard (8-bit H.264 DC sums always fit in int16) */
        uint32_t d0 = _mem4(dc + 0),  d1 = _mem4(dc + 2);
        uint32_t d2 = _mem4(dc + 4),  d3 = _mem4(dc + 6);
        uint32_t d4 = _mem4(dc + 8),  d5 = _mem4(dc + 10);
        uint32_t d6 = _mem4(dc + 12), d7 = _mem4(dc + 14);
        int32_t c0, c1, c2, c3, s0, s1, s2, s3;
        int32_t t01_0, t01_1, t01_2, t01_3;
        int32_t t23_0, t23_1, t23_2, t23_3;
        int32_t f[8];
        uint32_t ls2 = _pack2((uint32_t)ls0, (uint32_t)ls0);
        int i;

        /* Horizontal rows 0 & 1 */
        c0 = (int32_t)_pack2(d2, d0);  c1 = (int32_t)_packh2(d2, d0);
        c2 = (int32_t)_pack2(d3, d1);  c3 = (int32_t)_packh2(d3, d1);
        s0 = _add2(c0, c2); s1 = _sub2(c0, c2);
        s2 = _add2(c1, c3); s3 = _sub2(c1, c3);
        t01_0 = _add2(s0, s2); t01_1 = _add2(s1, s3);
        t01_2 = _sub2(s1, s3); t01_3 = _sub2(s0, s2);

        /* Horizontal rows 2 & 3 */
        c0 = (int32_t)_pack2(d6, d4);  c1 = (int32_t)_packh2(d6, d4);
        c2 = (int32_t)_pack2(d7, d5);  c3 = (int32_t)_packh2(d7, d5);
        s0 = _add2(c0, c2); s1 = _sub2(c0, c2);
        s2 = _add2(c1, c3); s3 = _sub2(c1, c3);
        t23_0 = _add2(s0, s2); t23_1 = _add2(s1, s3);
        t23_2 = _sub2(s1, s3); t23_3 = _sub2(s0, s2);

        /* Vertical cols 0 & 1 */
        c0 = (int32_t)_pack2((uint32_t)t01_1, (uint32_t)t01_0);
        c1 = (int32_t)_packh2((uint32_t)t01_1, (uint32_t)t01_0);
        c2 = (int32_t)_pack2((uint32_t)t23_1, (uint32_t)t23_0);
        c3 = (int32_t)_packh2((uint32_t)t23_1, (uint32_t)t23_0);
        s0 = _add2(c0, c2); s1 = _sub2(c0, c2);
        s2 = _add2(c1, c3); s3 = _sub2(c1, c3);
        f[0] = _add2(s0, s2); f[2] = _add2(s1, s3);
        f[4] = _sub2(s1, s3); f[6] = _sub2(s0, s2);

        /* Vertical cols 2 & 3 */
        c0 = (int32_t)_pack2((uint32_t)t01_3, (uint32_t)t01_2);
        c1 = (int32_t)_packh2((uint32_t)t01_3, (uint32_t)t01_2);
        c2 = (int32_t)_pack2((uint32_t)t23_3, (uint32_t)t23_2);
        c3 = (int32_t)_packh2((uint32_t)t23_3, (uint32_t)t23_2);
        s0 = _add2(c0, c2); s1 = _sub2(c0, c2);
        s2 = _add2(c1, c3); s3 = _sub2(c1, c3);
        f[1] = _add2(s0, s2); f[3] = _add2(s1, s3);
        f[5] = _sub2(s1, s3); f[7] = _sub2(s0, s2);

        {
            int32_t rnd = (qp_per >= 6) ? 0 : (1 << (5 - qp_per));
            int sh = (qp_per >= 6) ? (qp_per - 6) : (6 - qp_per);
#pragma UNROLL(1)
            for (i = 0; i < 8; i++) {
                long long p = _mpy2ll(f[i], (int)ls2);
                int32_t lo = (int32_t)_loll(p);
                int32_t hi = (int32_t)_hill(p);
                if (qp_per >= 6) {
                    _mem4(dc + 2 * i) = _pack2((uint32_t)hi << sh, (uint32_t)lo << sh);
                } else {
                    _mem4(dc + 2 * i) = _pack2((uint32_t)((hi + rnd) >> sh), (uint32_t)((lo + rnd) >> sh));
                }
            }
        }
    }
#else
    {
        int32_t tmp[16];
        int32_t f[16];
        int i;

        /* Horizontal 4-point Hadamard */
        for (i = 0; i < 4; i++) {
            int32_t x0 = (int32_t)dc[i * 4 + 0];
            int32_t x1 = (int32_t)dc[i * 4 + 1];
            int32_t x2 = (int32_t)dc[i * 4 + 2];
            int32_t x3 = (int32_t)dc[i * 4 + 3];
            int32_t s0 = x0 + x2;
            int32_t s1 = x0 - x2;
            int32_t s2 = x1 + x3;
            int32_t s3 = x1 - x3;
            tmp[i * 4 + 0] = s0 + s2;
            tmp[i * 4 + 1] = s1 + s3;
            tmp[i * 4 + 2] = s1 - s3;
            tmp[i * 4 + 3] = s0 - s2;
        }

        /* Vertical 4-point Hadamard */
        for (i = 0; i < 4; i++) {
            int32_t x0 = tmp[0 + i];
            int32_t x1 = tmp[4 + i];
            int32_t x2 = tmp[8 + i];
            int32_t x3 = tmp[12 + i];
            int32_t s0 = x0 + x2;
            int32_t s1 = x0 - x2;
            int32_t s2 = x1 + x3;
            int32_t s3 = x1 - x3;
            f[0 + i]  = s0 + s2;
            f[4 + i]  = s1 + s3;
            f[8 + i]  = s1 - s3;
            f[12 + i] = s0 - s2;
        }

        /* Scaling (eq. 8-329 & 8-330) */
        if (qp_per >= 6) {
            int32_t mul = (int32_t)1 << (qp_per - 6);
            for (i = 0; i < 16; i++) {
                dc[i] = (int16_t)((f[i] * ls0) * mul);
            }
        } else {
            int32_t rnd = (int32_t)1 << (5 - qp_per);
            int sh = 6 - qp_per;
            for (i = 0; i < 16; i++) {
                dc[i] = (int16_t)((f[i] * ls0 + rnd) >> sh);
            }
        }
    }
#endif
}

#ifdef _TMS320C6X
/* Compile-time layout assertions for com/c64avc/src/c64x/c64avc_itrans_c64x.asm */
typedef char itrans_dec_off_check[(
    offsetof(c64avc_dec_t, scr) == 15552u &&
    offsetof(c64avc_dec_t, scale4x4) == 15592u &&
    offsetof(c64avc_dec_t, scale8x8) == 15616u &&
    offsetof(c64avc_dec_t, flat_scaling) == 15624u
) ? 1 : -1];
typedef char itrans_scr_off_check[(
    offsetof(c64avc_l2scr_t, row_y) == 0u &&
    offsetof(c64avc_l2scr_t, row_uv) == 20480u &&
    C64AVC_MAX_WIDTH == 1280u
) ? 1 : -1];
typedef char itrans_mb_off_check[(
    offsetof(c64avc_mb_t, transform_8x8) == 13u &&
    offsetof(c64avc_mb_t, cbp_luma) == 14u &&
    offsetof(c64avc_mb_t, cbp_chroma) == 15u &&
    offsetof(c64avc_mb_t, qp_y) == 16u &&
    offsetof(c64avc_mb_t, qp_cb) == 17u &&
    offsetof(c64avc_mb_t, qp_cr) == 18u &&
    offsetof(c64avc_mb_t, cbf_y) == 164u &&
    offsetof(c64avc_mb_t, cbf_cb) == 168u &&
    offsetof(c64avc_mb_t, cbf_cr) == 169u &&
    offsetof(c64avc_mb_t, cbf_dc) == 170u &&
    offsetof(c64avc_mb_t, dc_cb) == 204u &&
    offsetof(c64avc_mb_t, dc_cr) == 212u &&
    offsetof(c64avc_mb_t, coeff_y) == 220u &&
    offsetof(c64avc_mb_t, coeff_cb) == 732u &&
    offsetof(c64avc_mb_t, coeff_cr) == 860u
) ? 1 : -1];
#endif

#ifndef _TMS320C6X
/*
 * Clause 8.5.11: Inverse 2x2 Hadamard transform + scaling for 4:2:0 chroma DC.
 * Input/output dc[4] is in 2x2 raster order. (On C64x: c64x/c64avc_itrans_c64x.asm)
 */
C64_HOT void c64avc_idct_dc_2x2(int16_t dc[4], int qp, const uint8_t *scale_list)
{
    int32_t c00 = (int32_t)dc[0];
    int32_t c01 = (int32_t)dc[1];
    int32_t c10 = (int32_t)dc[2];
    int32_t c11 = (int32_t)dc[3];
    int32_t s0 = c00 + c01;
    int32_t s1 = c00 - c01;
    int32_t s2 = c10 + c11;
    int32_t s3 = c10 - c11;
    int32_t f0 = s0 + s2;
    int32_t f1 = s1 + s3;
    int32_t f2 = s0 - s2;
    int32_t f3 = s1 - s3;
    int32_t ls0;
    uint8_t qpr;
    int qp_c, qp_per, qp_rem;

    qp_c = clamp_qp(qp);
    qpr = qp_per_rem[qp_c];
    qp_per = (int)(qpr >> 3);
    qp_rem = (int)(qpr & 7u);
    if (!scale_list) {
        scale_list = c64avc_flat_scale_4x4;
    }
    ls0 = (int32_t)scale_list[0] * (int32_t)c64avc_dequant_4x4[qp_rem][0];

    /* Scaling (eq. 8-334): ((f * ls0) << qp_per) >> 5, split to prevent overflow/UB */
    if (qp_per >= 5) {
        int32_t mul = (int32_t)1 << (qp_per - 5);
        dc[0] = (int16_t)((f0 * ls0) * mul);
        dc[1] = (int16_t)((f1 * ls0) * mul);
        dc[2] = (int16_t)((f2 * ls0) * mul);
        dc[3] = (int16_t)((f3 * ls0) * mul);
    } else {
        int sh = 5 - qp_per;
        dc[0] = (int16_t)((f0 * ls0) >> sh);
        dc[1] = (int16_t)((f1 * ls0) >> sh);
        dc[2] = (int16_t)((f2 * ls0) >> sh);
        dc[3] = (int16_t)((f3 * ls0) >> sh);
    }
}
#endif

#ifdef _TMS320C6X

/* Cold SDRAM (.text) helper for rare non-flat 4x4 scaling lists */
static void iq_idct_4x4_nonflat_core(int32_t res_p[8], const int16_t *C64_RESTRICT coeff,
                                     int qp, const uint8_t *C64_RESTRICT scale_list,
                                     int has_dc, int16_t dc_val)
{
    int32_t dt[8];
    uint8_t qpr = qp_per_rem[clamp_qp(qp)];
    int qp_per = (int)(qpr >> 3);
    int qp_rem = (int)(qpr & 7u);
    const uint8_t *C64_RESTRICT dq = c64avc_dequant_4x4[qp_rem];
    int32_t d0, d1, d2, d3, d4, d5, d6, d7;
    int32_t c0, c1, c2, c3, e0, e1, e2, e3;
    int32_t f01_0, f01_1, f01_2, f01_3;
    int32_t f23_0, f23_1, f23_2, f23_3;
    int32_t v0, v1, v2, v3, g0, g1, g2, g3;
    int i;

    if (qp_per >= 4) {
        int sh = qp_per - 4;
        for (i = 0; i < 8; i++) {
            int32_t a = ((int32_t)coeff[2 * i + 0] * (int32_t)scale_list[2 * i + 0] * (int32_t)dq[2 * i + 0]) << sh;
            int32_t b = ((int32_t)coeff[2 * i + 1] * (int32_t)scale_list[2 * i + 1] * (int32_t)dq[2 * i + 1]) << sh;
            dt[i] = (int32_t)_pack2((uint32_t)b, (uint32_t)a);
        }
    } else {
        int32_t rnd = 1 << (3 - qp_per);
        int sh = 4 - qp_per;
        for (i = 0; i < 8; i++) {
            int32_t a = ((int32_t)coeff[2 * i + 0] * (int32_t)scale_list[2 * i + 0] * (int32_t)dq[2 * i + 0] + rnd) >> sh;
            int32_t b = ((int32_t)coeff[2 * i + 1] * (int32_t)scale_list[2 * i + 1] * (int32_t)dq[2 * i + 1] + rnd) >> sh;
            dt[i] = (int32_t)_pack2((uint32_t)b, (uint32_t)a);
        }
    }

    d0 = dt[0]; d1 = dt[1]; d2 = dt[2]; d3 = dt[3];
    d4 = dt[4]; d5 = dt[5]; d6 = dt[6]; d7 = dt[7];
    if (has_dc) {
        d0 = (int32_t)_packhl2((uint32_t)d0, (uint32_t)(uint16_t)dc_val);
    }

    c0 = (int32_t)_pack2((uint32_t)d2, (uint32_t)d0);
    c1 = (int32_t)_packh2((uint32_t)d2, (uint32_t)d0);
    c2 = (int32_t)_pack2((uint32_t)d3, (uint32_t)d1);
    c3 = (int32_t)_packh2((uint32_t)d3, (uint32_t)d1);
    e0 = _add2(c0, c2); e1 = _sub2(c0, c2);
    e2 = _sub2(_shr2(c1, 1), c3); e3 = _add2(c1, _shr2(c3, 1));
    f01_0 = _add2(e0, e3); f01_1 = _add2(e1, e2);
    f01_2 = _sub2(e1, e2); f01_3 = _sub2(e0, e3);

    c0 = (int32_t)_pack2((uint32_t)d6, (uint32_t)d4);
    c1 = (int32_t)_packh2((uint32_t)d6, (uint32_t)d4);
    c2 = (int32_t)_pack2((uint32_t)d7, (uint32_t)d5);
    c3 = (int32_t)_packh2((uint32_t)d7, (uint32_t)d5);
    e0 = _add2(c0, c2); e1 = _sub2(c0, c2);
    e2 = _sub2(_shr2(c1, 1), c3); e3 = _add2(c1, _shr2(c3, 1));
    f23_0 = _add2(e0, e3); f23_1 = _add2(e1, e2);
    f23_2 = _sub2(e1, e2); f23_3 = _sub2(e0, e3);

    v0 = (int32_t)_pack2((uint32_t)f01_1, (uint32_t)f01_0);
    v1 = (int32_t)_packh2((uint32_t)f01_1, (uint32_t)f01_0);
    v2 = (int32_t)_pack2((uint32_t)f23_1, (uint32_t)f23_0);
    v3 = (int32_t)_packh2((uint32_t)f23_1, (uint32_t)f23_0);
    g0 = _add2(_add2(v0, v2), 0x00200020);
    g1 = _add2(_sub2(v0, v2), 0x00200020);
    g2 = _sub2(_shr2(v1, 1), v3); g3 = _add2(v1, _shr2(v3, 1));
    res_p[0] = _shr2(_add2(g0, g3), 6); res_p[2] = _shr2(_add2(g1, g2), 6);
    res_p[4] = _shr2(_sub2(g1, g2), 6); res_p[6] = _shr2(_sub2(g0, g3), 6);

    v0 = (int32_t)_pack2((uint32_t)f01_3, (uint32_t)f01_2);
    v1 = (int32_t)_packh2((uint32_t)f01_3, (uint32_t)f01_2);
    v2 = (int32_t)_pack2((uint32_t)f23_3, (uint32_t)f23_2);
    v3 = (int32_t)_packh2((uint32_t)f23_3, (uint32_t)f23_2);
    g0 = _add2(_add2(v0, v2), 0x00200020);
    g1 = _add2(_sub2(v0, v2), 0x00200020);
    g2 = _sub2(_shr2(v1, 1), v3); g3 = _add2(v1, _shr2(v3, 1));
    res_p[1] = _shr2(_add2(g0, g3), 6); res_p[3] = _shr2(_add2(g1, g2), 6);
    res_p[5] = _shr2(_sub2(g1, g2), 6); res_p[7] = _shr2(_sub2(g0, g3), 6);
}

void c64avc_itrans_nonflat_4x4_add(uint8_t *dst, uint32_t stride,
                                   const int16_t coeff[16], int qp,
                                   const uint8_t *scale_list, int has_dc, int16_t dc_val)
{
    int32_t res_p[8];
    uint8_t *o0 = dst;
    uint8_t *o1 = o0 + stride;
    uint8_t *o2 = o1 + stride;
    uint8_t *o3 = o2 + stride;
    uint32_t p0, p1, p2, p3;

    iq_idct_4x4_nonflat_core(res_p, coeff, qp, scale_list, has_dc, dc_val);
    p0 = _mem4(o0); p1 = _mem4(o1); p2 = _mem4(o2); p3 = _mem4(o3);
    _mem4(o0) = _spacku4(_add2((int)_unpkhu4(p0), res_p[1]), _add2((int)_unpklu4(p0), res_p[0]));
    _mem4(o1) = _spacku4(_add2((int)_unpkhu4(p1), res_p[3]), _add2((int)_unpklu4(p1), res_p[2]));
    _mem4(o2) = _spacku4(_add2((int)_unpkhu4(p2), res_p[5]), _add2((int)_unpklu4(p2), res_p[4]));
    _mem4(o3) = _spacku4(_add2((int)_unpkhu4(p3), res_p[7]), _add2((int)_unpklu4(p3), res_p[6]));
}

void c64avc_itrans_nonflat_4x4_chroma_add(uint8_t *dst_uv, uint32_t stride, int plane,
                                          const int16_t coeff[16], int qp,
                                          const uint8_t *scale_list, int16_t dc_val)
{
    int32_t res_p[8];
    uint8_t *o0 = dst_uv;
    uint8_t *o1 = o0 + stride;
    uint8_t *o2 = o1 + stride;
    uint8_t *o3 = o2 + stride;
    long long w0, w1, w2, w3;
    uint32_t sh = (uint32_t)plane << 3;
    uint32_t km = plane ? 0x00FF00FFu : 0xFF00FF00u;

    iq_idct_4x4_nonflat_core(res_p, coeff, qp, scale_list, 1, dc_val);
    w0 = _mem8(o0); w1 = _mem8(o1); w2 = _mem8(o2); w3 = _mem8(o3);
    {
        uint32_t l0 = _loll(w0), h0 = _hill(w0), c0 = _packl4(h0 >> sh, l0 >> sh);
        uint32_t l1 = _loll(w1), h1 = _hill(w1), c1 = _packl4(h1 >> sh, l1 >> sh);
        uint32_t l2 = _loll(w2), h2 = _hill(w2), c2 = _packl4(h2 >> sh, l2 >> sh);
        uint32_t l3 = _loll(w3), h3 = _hill(w3), c3 = _packl4(h3 >> sh, l3 >> sh);
        uint32_t n0 = _spacku4(_add2((int)_unpkhu4(c0), res_p[1]), _add2((int)_unpklu4(c0), res_p[0]));
        uint32_t n1 = _spacku4(_add2((int)_unpkhu4(c1), res_p[3]), _add2((int)_unpklu4(c1), res_p[2]));
        uint32_t n2 = _spacku4(_add2((int)_unpkhu4(c2), res_p[5]), _add2((int)_unpklu4(c2), res_p[4]));
        uint32_t n3 = _spacku4(_add2((int)_unpkhu4(c3), res_p[7]), _add2((int)_unpklu4(c3), res_p[6]));
        _mem8(o0) = _itoll((_unpkhu4(n0) << sh) | (h0 & km), (_unpklu4(n0) << sh) | (l0 & km));
        _mem8(o1) = _itoll((_unpkhu4(n1) << sh) | (h1 & km), (_unpklu4(n1) << sh) | (l1 & km));
        _mem8(o2) = _itoll((_unpkhu4(n2) << sh) | (h2 & km), (_unpklu4(n2) << sh) | (l2 & km));
        _mem8(o3) = _itoll((_unpkhu4(n3) << sh) | (h3 & km), (_unpklu4(n3) << sh) | (l3 & km));
    }
}

/* Cold helper (placed in .text SDRAM) for rare non-flat or QP<12 8x8 dequantization */
#pragma FUNC_CANNOT_INLINE(dequant_8x8_slow)
static void dequant_8x8_slow(int32_t d[32], const int16_t *C64_RESTRICT ps,
                             const uint8_t *C64_RESTRICT sl,
                             const uint8_t *C64_RESTRICT dq, int qp_per)
{
    int i;
    if (qp_per >= 6) {
        int sh = qp_per - 6;
        for (i = 0; i < 32; i++) {
            int32_t a = ((int32_t)ps[2 * i + 0] * (int32_t)sl[2 * i + 0] * (int32_t)dq[2 * i + 0]) << sh;
            int32_t b = ((int32_t)ps[2 * i + 1] * (int32_t)sl[2 * i + 1] * (int32_t)dq[2 * i + 1]) << sh;
            d[i] = (int32_t)_pack2((uint32_t)b, (uint32_t)a);
        }
    } else {
        int32_t rnd = 1 << (5 - qp_per);
        int sh = 6 - qp_per;
        for (i = 0; i < 32; i++) {
            int32_t a = ((int32_t)ps[2 * i + 0] * (int32_t)sl[2 * i + 0] * (int32_t)dq[2 * i + 0] + rnd) >> sh;
            int32_t b = ((int32_t)ps[2 * i + 1] * (int32_t)sl[2 * i + 1] * (int32_t)dq[2 * i + 1] + rnd) >> sh;
            d[i] = (int32_t)_pack2((uint32_t)b, (uint32_t)a);
        }
    }
}

/* Cold SDRAM (.text) helper for rare non-flat 8x8 scaling lists */
static void idct_8x8_passes_cold(int32_t *C64_RESTRICT d)
{
    int i;

    /* Clause 8.5.13.2: Horizontal 1D 8-point transform, 2 rows per iteration (in place) */
    for (i = 0; i < 4; i++) {
        int32_t *r0 = d + 8 * i;
        int32_t *r1 = r0 + 4;
        uint32_t a01 = (uint32_t)r0[0], a23 = (uint32_t)r0[1], a45 = (uint32_t)r0[2], a67 = (uint32_t)r0[3];
        uint32_t b01 = (uint32_t)r1[0], b23 = (uint32_t)r1[1], b45 = (uint32_t)r1[2], b67 = (uint32_t)r1[3];
        int32_t w0 = (int32_t)_pack2(b01, a01);
        int32_t w1 = (int32_t)_packh2(b01, a01);
        int32_t w2 = (int32_t)_pack2(b23, a23);
        int32_t w3 = (int32_t)_packh2(b23, a23);
        int32_t w4 = (int32_t)_pack2(b45, a45);
        int32_t w5 = (int32_t)_packh2(b45, a45);
        int32_t w6 = (int32_t)_pack2(b67, a67);
        int32_t w7 = (int32_t)_packh2(b67, a67);

        int32_t e0 = _add2(w0, w4);
        int32_t e2 = _sub2(w0, w4);
        int32_t e4 = _sub2(_shr2(w2, 1), w6);
        int32_t e6 = _add2(w2, _shr2(w6, 1));

        int32_t g0 = _add2(e0, e6);
        int32_t g2 = _add2(e2, e4);
        int32_t g4 = _sub2(e2, e4);
        int32_t g6 = _sub2(e0, e6);

        int32_t e1 = _sub2(_sub2(w5, w3), _add2(w7, _shr2(w7, 1)));
        int32_t e3 = _sub2(_add2(w1, w7), _add2(w3, _shr2(w3, 1)));
        int32_t e5 = _add2(_sub2(w7, w1), _add2(w5, _shr2(w5, 1)));
        int32_t e7 = _add2(_add2(w3, w5), _add2(w1, _shr2(w1, 1)));

        int32_t g1 = _add2(e1, _shr2(e7, 2));
        int32_t g3 = _add2(e3, _shr2(e5, 2));
        int32_t g5 = _sub2(_shr2(e3, 2), e5);
        int32_t g7 = _sub2(e7, _shr2(e1, 2));

        uint32_t o0 = (uint32_t)_add2(g0, g7);
        uint32_t o1 = (uint32_t)_add2(g2, g5);
        uint32_t o2 = (uint32_t)_add2(g4, g3);
        uint32_t o3 = (uint32_t)_add2(g6, g1);
        uint32_t o4 = (uint32_t)_sub2(g6, g1);
        uint32_t o5 = (uint32_t)_sub2(g4, g3);
        uint32_t o6 = (uint32_t)_sub2(g2, g5);
        uint32_t o7 = (uint32_t)_sub2(g0, g7);

        r0[0] = (int32_t)_pack2(o1, o0);
        r0[1] = (int32_t)_pack2(o3, o2);
        r0[2] = (int32_t)_pack2(o5, o4);
        r0[3] = (int32_t)_pack2(o7, o6);
        r1[0] = (int32_t)_packh2(o1, o0);
        r1[1] = (int32_t)_packh2(o3, o2);
        r1[2] = (int32_t)_packh2(o5, o4);
        r1[3] = (int32_t)_packh2(o7, o6);
    }

    /* Clause 8.5.13.2: Vertical 1D 8-point transform, 2 columns per iteration (in place) */
    for (i = 0; i < 4; i++) {
        int32_t *col = d + i;
        int32_t w0 = col[0],  w1 = col[4],  w2 = col[8],  w3 = col[12];
        int32_t w4 = col[16], w5 = col[20], w6 = col[24], w7 = col[28];

        int32_t e0 = _add2(w0, w4);
        int32_t e2 = _sub2(w0, w4);
        int32_t e4 = _sub2(_shr2(w2, 1), w6);
        int32_t e6 = _add2(w2, _shr2(w6, 1));

        int32_t g0 = _add2(_add2(e0, e6), 0x00200020);
        int32_t g2 = _add2(_add2(e2, e4), 0x00200020);
        int32_t g4 = _add2(_sub2(e2, e4), 0x00200020);
        int32_t g6 = _add2(_sub2(e0, e6), 0x00200020);

        int32_t e1 = _sub2(_sub2(w5, w3), _add2(w7, _shr2(w7, 1)));
        int32_t e3 = _sub2(_add2(w1, w7), _add2(w3, _shr2(w3, 1)));
        int32_t e5 = _add2(_sub2(w7, w1), _add2(w5, _shr2(w5, 1)));
        int32_t e7 = _add2(_add2(w3, w5), _add2(w1, _shr2(w1, 1)));

        int32_t g1 = _add2(e1, _shr2(e7, 2));
        int32_t g3 = _add2(e3, _shr2(e5, 2));
        int32_t g5 = _sub2(_shr2(e3, 2), e5);
        int32_t g7 = _sub2(e7, _shr2(e1, 2));

        col[0]  = _shr2(_add2(g0, g7), 6);
        col[4]  = _shr2(_add2(g2, g5), 6);
        col[8]  = _shr2(_add2(g4, g3), 6);
        col[12] = _shr2(_add2(g6, g1), 6);
        col[16] = _shr2(_sub2(g6, g1), 6);
        col[20] = _shr2(_sub2(g4, g3), 6);
        col[24] = _shr2(_sub2(g2, g5), 6);
        col[28] = _shr2(_sub2(g0, g7), 6);
    }
}

/*
 * Cold SDRAM (.text) fallback for rare non-flat 8x8 scaling lists.
 * Called by tail-call from c64avc_iq_idct_8x8_add in c64x/c64avc_itrans_c64x.asm.
 */
void c64avc_itrans_nonflat_8x8_add(uint8_t *dst, uint32_t stride,
                                   const int16_t coeff[64], int qp,
                                   const uint8_t *scale_list)
{
    int32_t d[32];
    const uint8_t *C64_RESTRICT dq;
    const int16_t *C64_RESTRICT ps = coeff;
    uint8_t *C64_RESTRICT o = dst;
    uint8_t qpr;
    int qp_per, qp_rem;
    int i;

    qpr = qp_per_rem[clamp_qp(qp)];
    qp_per = (int)(qpr >> 3);
    qp_rem = (int)(qpr & 7u);
    dq = c64avc_dequant_8x8[qp_rem];

    dequant_8x8_slow(d, ps, scale_list, dq, qp_per);
    idct_8x8_passes_cold(d);

    /* Saturate-add residuals into 8x8 prediction block (2 rows x 8 pixels per iter) */
#pragma UNROLL(1)
#pragma MUST_ITERATE(4, 4, 4)
    for (i = 0; i < 4; i++) {
        uint8_t *o0 = o;
        uint8_t *o1 = o + stride;
        long long p0 = _mem8(o0);
        long long p1 = _mem8(o1);
        const int32_t *q0 = d + 8 * i;
        const int32_t *q1 = q0 + 4;
        uint32_t r0l = _spacku4(_add2((int)_unpkhu4(_loll(p0)), q0[1]),
                                _add2((int)_unpklu4(_loll(p0)), q0[0]));
        uint32_t r0h = _spacku4(_add2((int)_unpkhu4(_hill(p0)), q0[3]),
                                _add2((int)_unpklu4(_hill(p0)), q0[2]));
        uint32_t r1l = _spacku4(_add2((int)_unpkhu4(_loll(p1)), q1[1]),
                                _add2((int)_unpklu4(_loll(p1)), q1[0]));
        uint32_t r1h = _spacku4(_add2((int)_unpkhu4(_hill(p1)), q1[3]),
                                _add2((int)_unpklu4(_hill(p1)), q1[2]));
        _mem8(o0) = _itoll(r0h, r0l);
        _mem8(o1) = _itoll(r1h, r1l);
        o += 2u * stride;
    }
}

#else /* Portable C */

/*
 * Internal helper: dequantize 4x4 block and run H.264 Clause 8.5.12.2 4x4 integer IDCT
 * into res[16] (final residual values after (h + 32) >> 6).
 */
C64_HOT static void iq_idct_4x4_core(int32_t res[16], const int16_t *coeff, int qp,
                                     const uint8_t *scale_list, int has_dc, int16_t dc_val)
{
    int32_t d[16];
    int32_t f[16];
    const uint8_t *dq;
    uint8_t qpr;
    int qp_c, qp_per, qp_rem;
    int i;

    if (!coeff) {
        int32_t v = has_dc ? (((int32_t)dc_val + 32) >> 6) : 0;
        for (i = 0; i < 16; i++) {
            res[i] = v;
        }
        return;
    }

    qp_c = clamp_qp(qp);
    qpr = qp_per_rem[qp_c];
    qp_per = (int)(qpr >> 3);
    qp_rem = (int)(qpr & 7u);
    if (!scale_list) {
        scale_list = c64avc_flat_scale_4x4;
    }
    dq = c64avc_dequant_4x4[qp_rem];

    /* Clause 8.5.12.1 scaling (eq. 8-341 & 8-342) */
    if (qp_c >= 24) {
        int32_t mul = (int32_t)1 << (qp_per - 4);
        for (i = 0; i < 16; i++) {
            int32_t c = (int32_t)coeff[i];
            if (c != 0) {
                d[i] = (c * (int32_t)scale_list[i] * (int32_t)dq[i]) * mul;
            } else {
                d[i] = 0;
            }
        }
    } else {
        int32_t rnd = (int32_t)1 << (3 - qp_per);
        int sh = 4 - qp_per;
        for (i = 0; i < 16; i++) {
            int32_t c = (int32_t)coeff[i];
            if (c != 0) {
                d[i] = (c * (int32_t)scale_list[i] * (int32_t)dq[i] + rnd) >> sh;
            } else {
                d[i] = 0;
            }
        }
    }

    if (has_dc) {
        d[0] = (int32_t)dc_val;
    }

    /* Clause 8.5.12.2: Horizontal 1D transform (rows i = 0..3) */
    for (i = 0; i < 4; i++) {
        int32_t d0 = d[i * 4 + 0];
        int32_t d1 = d[i * 4 + 1];
        int32_t d2 = d[i * 4 + 2];
        int32_t d3 = d[i * 4 + 3];
        int32_t e0 = d0 + d2;
        int32_t e1 = d0 - d2;
        int32_t e2 = (d1 >> 1) - d3;
        int32_t e3 = d1 + (d3 >> 1);
        f[i * 4 + 0] = e0 + e3;
        f[i * 4 + 1] = e1 + e2;
        f[i * 4 + 2] = e1 - e2;
        f[i * 4 + 3] = e0 - e3;
    }

    /* Clause 8.5.12.2: Vertical 1D transform (cols j = 0..3) */
    for (i = 0; i < 4; i++) {
        int32_t f0 = f[0 + i];
        int32_t f1 = f[4 + i];
        int32_t f2 = f[8 + i];
        int32_t f3 = f[12 + i];
        int32_t g0 = f0 + f2;
        int32_t g1 = f0 - f2;
        int32_t g2 = (f1 >> 1) - f3;
        int32_t g3 = f1 + (f3 >> 1);
        res[0 + i]  = (g0 + g3 + 32) >> 6;
        res[4 + i]  = (g1 + g2 + 32) >> 6;
        res[8 + i]  = (g1 - g2 + 32) >> 6;
        res[12 + i] = (g0 - g3 + 32) >> 6;
    }
}

/*
 * Clause 8.5.12: 4x4 inverse quant + IDCT + saturate-add into luma dst.
 */
C64_HOT void c64avc_iq_idct_4x4_add(uint8_t *dst, uint32_t stride,
                                    const int16_t coeff[16], int qp,
                                    const uint8_t *scale_list, int has_dc, int16_t dc_val)
{
    int32_t res[16];
    int y, x;

    if (!coeff) {
        int32_t v = has_dc ? (((int32_t)dc_val + 32) >> 6) : 0;
        if (v == 0) {
            return;
        }
        for (y = 0; y < 4; y++) {
            uint8_t *row = dst + (uint32_t)y * stride;
            for (x = 0; x < 4; x++) {
                row[x] = clip_u8((int32_t)row[x] + v);
            }
        }
        return;
    }

    iq_idct_4x4_core(res, coeff, qp, scale_list, has_dc, dc_val);

    for (y = 0; y < 4; y++) {
        uint8_t *row = dst + (uint32_t)y * stride;
        for (x = 0; x < 4; x++) {
            row[x] = clip_u8((int32_t)row[x] + res[y * 4 + x]);
        }
    }
}

/*
 * Clause 8.5.12: 4x4 inverse quant + IDCT + saturate-add into NV12 chroma plane (0=Cb, 1=Cr).
 */
C64_HOT void c64avc_iq_idct_4x4_chroma_add(uint8_t *dst_uv, uint32_t stride, int plane,
                                           const int16_t coeff[16], int qp,
                                           const uint8_t *scale_list, int16_t dc_val)
{
    int32_t res[16];
    int y, x;

    if (!coeff) {
        int32_t v = ((int32_t)dc_val + 32) >> 6;
        if (v == 0) {
            return;
        }
        for (y = 0; y < 4; y++) {
            uint8_t *row = dst_uv + (uint32_t)y * stride + (uint32_t)plane;
            for (x = 0; x < 4; x++) {
                row[x * 2] = clip_u8((int32_t)row[x * 2] + v);
            }
        }
        return;
    }

    iq_idct_4x4_core(res, coeff, qp, scale_list, 1, dc_val);

    for (y = 0; y < 4; y++) {
        uint8_t *row = dst_uv + (uint32_t)y * stride + (uint32_t)plane;
        for (x = 0; x < 4; x++) {
            row[x * 2] = clip_u8((int32_t)row[x * 2] + res[y * 4 + x]);
        }
    }
}

/*
 * Clause 8.5.13: High Profile 8x8 inverse quant + 8x8 integer IDCT + saturate-add into luma dst.
 */
C64_HOT void c64avc_iq_idct_8x8_add(uint8_t *dst, uint32_t stride,
                                    const int16_t coeff[64], int qp,
                                    const uint8_t *scale_list)
{
    int32_t d[64];
    int32_t h[64];
    const uint8_t *dq;
    uint8_t qpr;
    int qp_c, qp_per, qp_rem;
    int i, j;

    if (!coeff) {
        return;
    }

    qp_c = clamp_qp(qp);
    qpr = qp_per_rem[qp_c];
    qp_per = (int)(qpr >> 3);
    qp_rem = (int)(qpr & 7u);
    if (!scale_list) {
        scale_list = c64avc_flat_scale_8x8;
    }
    dq = c64avc_dequant_8x8[qp_rem];

    /* Clause 8.5.13.1 scaling (eq. 8-358 & 8-359) */
    if (qp_c >= 36) {
        int32_t mul = (int32_t)1 << (qp_per - 6);
        for (i = 0; i < 64; i++) {
            int32_t c = (int32_t)coeff[i];
            if (c != 0) {
                d[i] = (c * (int32_t)scale_list[i] * (int32_t)dq[i]) * mul;
            } else {
                d[i] = 0;
            }
        }
    } else {
        int32_t rnd = (int32_t)1 << (5 - qp_per);
        int sh = 6 - qp_per;
        for (i = 0; i < 64; i++) {
            int32_t c = (int32_t)coeff[i];
            if (c != 0) {
                d[i] = (c * (int32_t)scale_list[i] * (int32_t)dq[i] + rnd) >> sh;
            } else {
                d[i] = 0;
            }
        }
    }

    /* Clause 8.5.13.2: Horizontal 1D 8-point transform (rows i = 0..7) */
    for (i = 0; i < 8; i++) {
        int32_t d0 = d[i * 8 + 0];
        int32_t d1 = d[i * 8 + 1];
        int32_t d2 = d[i * 8 + 2];
        int32_t d3 = d[i * 8 + 3];
        int32_t d4 = d[i * 8 + 4];
        int32_t d5 = d[i * 8 + 5];
        int32_t d6 = d[i * 8 + 6];
        int32_t d7 = d[i * 8 + 7];

        int32_t e0 = d0 + d4;
        int32_t e2 = d0 - d4;
        int32_t e4 = (d2 >> 1) - d6;
        int32_t e6 = d2 + (d6 >> 1);

        int32_t g0 = e0 + e6;
        int32_t g2 = e2 + e4;
        int32_t g4 = e2 - e4;
        int32_t g6 = e0 - e6;

        int32_t e1 = -d3 + d5 - d7 - (d7 >> 1);
        int32_t e3 =  d1 + d7 - d3 - (d3 >> 1);
        int32_t e5 = -d1 + d7 + d5 + (d5 >> 1);
        int32_t e7 =  d3 + d5 + d1 + (d1 >> 1);

        int32_t g1 = e1 + (e7 >> 2);
        int32_t g3 = e3 + (e5 >> 2);
        int32_t g5 = (e3 >> 2) - e5;
        int32_t g7 = e7 - (e1 >> 2);

        h[i * 8 + 0] = g0 + g7;
        h[i * 8 + 1] = g2 + g5;
        h[i * 8 + 2] = g4 + g3;
        h[i * 8 + 3] = g6 + g1;
        h[i * 8 + 4] = g6 - g1;
        h[i * 8 + 5] = g4 - g3;
        h[i * 8 + 6] = g2 - g5;
        h[i * 8 + 7] = g0 - g7;
    }

    /* Clause 8.5.13.2: Vertical 1D 8-point transform (cols j = 0..7) + clip-add */
    for (j = 0; j < 8; j++) {
        int32_t h0 = h[0 * 8 + j];
        int32_t h1 = h[1 * 8 + j];
        int32_t h2 = h[2 * 8 + j];
        int32_t h3 = h[3 * 8 + j];
        int32_t h4 = h[4 * 8 + j];
        int32_t h5 = h[5 * 8 + j];
        int32_t h6 = h[6 * 8 + j];
        int32_t h7 = h[7 * 8 + j];

        int32_t e0 = h0 + h4;
        int32_t e2 = h0 - h4;
        int32_t e4 = (h2 >> 1) - h6;
        int32_t e6 = h2 + (h6 >> 1);

        int32_t g0 = e0 + e6;
        int32_t g2 = e2 + e4;
        int32_t g4 = e2 - e4;
        int32_t g6 = e0 - e6;

        int32_t e1 = -h3 + h5 - h7 - (h7 >> 1);
        int32_t e3 =  h1 + h7 - h3 - (h3 >> 1);
        int32_t e5 = -h1 + h7 + h5 + (h5 >> 1);
        int32_t e7 =  h3 + h5 + h1 + (h1 >> 1);

        int32_t g1 = e1 + (e7 >> 2);
        int32_t g3 = e3 + (e5 >> 2);
        int32_t g5 = (e3 >> 2) - e5;
        int32_t g7 = e7 - (e1 >> 2);

        dst[0u * stride + (uint32_t)j] = clip_u8((int32_t)dst[0u * stride + (uint32_t)j] + ((g0 + g7 + 32) >> 6));
        dst[1u * stride + (uint32_t)j] = clip_u8((int32_t)dst[1u * stride + (uint32_t)j] + ((g2 + g5 + 32) >> 6));
        dst[2u * stride + (uint32_t)j] = clip_u8((int32_t)dst[2u * stride + (uint32_t)j] + ((g4 + g3 + 32) >> 6));
        dst[3u * stride + (uint32_t)j] = clip_u8((int32_t)dst[3u * stride + (uint32_t)j] + ((g6 + g1 + 32) >> 6));
        dst[4u * stride + (uint32_t)j] = clip_u8((int32_t)dst[4u * stride + (uint32_t)j] + ((g6 - g1 + 32) >> 6));
        dst[5u * stride + (uint32_t)j] = clip_u8((int32_t)dst[5u * stride + (uint32_t)j] + ((g4 - g3 + 32) >> 6));
        dst[6u * stride + (uint32_t)j] = clip_u8((int32_t)dst[6u * stride + (uint32_t)j] + ((g2 - g5 + 32) >> 6));
        dst[7u * stride + (uint32_t)j] = clip_u8((int32_t)dst[7u * stride + (uint32_t)j] + ((g0 - g7 + 32) >> 6));
    }
}

#endif /* _TMS320C6X */

/* Add decoded luma + chroma inter residuals for one MB into L2SCR row_y / row_uv.
 * On C64x, the flat-scaling fast path is in c64x/c64avc_itrans_c64x.asm; this cold SDRAM
 * fallback handles rare custom (non-flat) scaling matrices. */
#ifdef _TMS320C6X
void c64avc_itrans_add_inter_mb_nonflat(c64avc_dec_t *dec, c64avc_mb_t *mb, uint32_t mb_x)
#else
C64_HOT void c64avc_itrans_add_inter_mb(c64avc_dec_t *dec, c64avc_mb_t *mb, uint32_t mb_x)
#endif
{
    uint8_t *mb_y_dst  = &dec->scr->row_y[0][mb_x * 16u];
    uint8_t *mb_uv_dst = &dec->scr->row_uv[0][mb_x * 16u];
    int b;

    /* ---- Luma residual ---- */
    if (mb->cbp_luma != 0u) {
        if (mb->transform_8x8) {
            int blk8;
            for (blk8 = 0; blk8 < 4; blk8++) {
                if ((mb->cbp_luma & (uint8_t)(1u << blk8)) != 0u) {
                    uint32_t bx = (uint32_t)(blk8 & 1) * 8u;
                    uint32_t by = (uint32_t)(blk8 >> 1) * 8u;
                    const int16_t *c8 = ((const int16_t *)mb->coeff_y) + blk8 * 64;
                    c64avc_iq_idct_8x8_add(mb_y_dst + by * C64AVC_MAX_WIDTH + bx,
                                           C64AVC_MAX_WIDTH,
                                           c8, (int)mb->qp_y, dec->scale8x8[1]);
                }
            }
        } else {
#ifdef _TMS320C6X
            uint32_t cbf = (uint32_t)mb->cbf_y;
            while (cbf != 0u) {
                uint32_t lsb = cbf & (0u - cbf);
                uint32_t blk4 = 31u - _lmbd(1u, lsb);
                uint32_t bx = (blk4 & 3u) * 4u;
                uint32_t by = (blk4 >> 2) * 4u;
                cbf ^= lsb;
                c64avc_iq_idct_4x4_add(mb_y_dst + by * C64AVC_MAX_WIDTH + bx,
                                       C64AVC_MAX_WIDTH,
                                       mb->coeff_y[blk4], (int)mb->qp_y,
                                       dec->scale4x4[3], 0, 0);
            }
#else
            int blk4;
            for (blk4 = 0; blk4 < 16; blk4++) {
                if ((mb->cbf_y & (uint16_t)(1u << blk4)) != 0u) {
                    uint32_t bx = (uint32_t)(blk4 & 3) * 4u;
                    uint32_t by = (uint32_t)(blk4 >> 2) * 4u;
                    c64avc_iq_idct_4x4_add(mb_y_dst + by * C64AVC_MAX_WIDTH + bx,
                                           C64AVC_MAX_WIDTH,
                                           mb->coeff_y[blk4], (int)mb->qp_y,
                                           dec->scale4x4[3], 0, 0);
                }
            }
#endif
        }
    }

    /* ---- Chroma residual (NV12) ---- */
    if (mb->cbp_chroma > 0u) {
        int plane;
        for (plane = 0; plane < 2; plane++) {
            int has_dc = (mb->cbf_dc & (uint8_t)(2u << plane)) != 0u;
            uint8_t cbf_ac = (plane == 0) ? mb->cbf_cb : mb->cbf_cr;
            int16_t *dc_p = (plane == 0) ? mb->dc_cb : mb->dc_cr;
            int qp_c = (plane == 0) ? (int)mb->qp_cb : (int)mb->qp_cr;
            const uint8_t *sc_c = dec->scale4x4[4 + plane];
            int16_t (*coeff_c)[16] = (plane == 0) ? mb->coeff_cb : mb->coeff_cr;

            if (!has_dc && (mb->cbp_chroma < 2u || cbf_ac == 0u)) {
                continue;
            }
            if (has_dc) {
                c64avc_idct_dc_2x2(dc_p, qp_c, sc_c);
            }
            for (b = 0; b < 4; b++) {
                int has_ac = (mb->cbp_chroma >= 2u) && ((cbf_ac & (uint8_t)(1u << b)) != 0u);
                int16_t dc_val = has_dc ? dc_p[b] : (int16_t)0;
                if (has_ac || dc_val != 0) {
                    uint32_t bx = (uint32_t)(b & 1) * 4u;
                    uint32_t by = (uint32_t)(b >> 1) * 4u;
                    c64avc_iq_idct_4x4_chroma_add(mb_uv_dst + by * C64AVC_MAX_WIDTH + bx * 2u,
                                                  C64AVC_MAX_WIDTH, plane,
                                                  has_ac ? coeff_c[b] : NULL,
                                                  qp_c, sc_c, dc_val);
                }
            }
        }
    }
}
