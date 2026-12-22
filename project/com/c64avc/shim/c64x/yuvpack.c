/*
 * yuvpack: 4:2:0 -> packed YCbCr 4:2:2 (definition in yuvpack.h). Our own file (bmw-cic port).
 *
 * The C64x rows (yuvpack_rows) do 2 rows x 8 pixels per iteration: LDNDW of 8 luma bytes of
 * each row and of 8 CbCr bytes (4 chroma samples, one per 2x2 block); no source alignment needed; two STDW per
 * row (dst 8-byte aligned). One function per byte order (the order is in the packing instructions); Cb/Cr
 * exchange (swapc) costs nothing in the general path (the coefficient rows are exchanged) and one ROTL per
 * block in the repack.
 *   - repack (the identity transform: the stream is BT.601 and its range is kept): MPYU4 by 0x01010101 spreads
 *     4 bytes into two words of [0 b1 0 b0]; a pixel pair's word is chroma | luma << 8 (orders 0, 2) or
 *     luma | chroma << 8 (orders 1, 3), the chroma spread rotated by 16 for C2 first (swapc xor orders 2, 3),
 *     the luma bytes swapped (SWAP4) for Y1 first (orders 2, 3);
 *   - general (re-matrix and / or range compression): per block, s = [4Cr:4Cb] (MPYU4 by 4); the three terms
 *     are 32-bit DOTP2(s, [q:p]) + K, K holding the -128 offsets, the rounding and the output offset, so that
 *     the high halfword (PACKH2) is the definition's floor exactly: [c2':c1'] and [yt:yt]; per luma pair
 *     [yv1:yv0] by MPYLIR / MPYHIR with 2 ky (= the definition's rounding, SPRU732J), ADD2 [yt:yt]; the word is SPACKU4 of PACK2 / PACKH2 of the luma and chroma lanes (which lane goes
 *     high gives the order), saturating all four bytes;
 *   - full -> limited of a BT.601 stream (X_F2L, the car's case: no cross terms), 2 samples per multiply: MPYU4
 *     spreads 4 bytes into 16-bit lanes of m v, ADD2 adds c, MPY2 by K gives per sample a 32-bit product whose
 *     high halfword is the definition's byte exactly (F2L_* below: the only (m, K, c) that are, found by search
 *     over all 256 values; kernel_test checks every value); the word is PACKL4 of two PACKH2 (which product goes
 *     where gives the order and swapc: one function per layout). No saturation needed (16..235, 16..240).
 * Before each row pair the source lines are touched (two loads to different lines per cycle, no stores pending),
 * so that L1D can pipeline those misses (SPRU610C 3.2.4) and the loop then runs on L1D hits (not with
 * YUVPACK_SRC_L2: a source in L2 SRAM has no L2 misses to pipeline). Widths that
 * are not a multiple of 8 end with the definition's 2x2 blocks; anything outside the coefficient ranges below,
 * odd sizes, w > YUVPACK_MAX_W or a dst / dst stride that is not 8-byte aligned use the definition
 * (yuvpack_rows_ref), counted (yuvpack_fallbacks). The inner loops run in chunks of CHUNK iterations so cl6x
 * can bound them under --interrupt_threshold=2000 (interrupts are taken between chunks).
 */
#include <stdint.h>

#include "c6x_host.h"
#include "yuvpack.h"

#define Q      14
#define HALF   (1 << (Q - 1))
#define KB     (YUVPACK_BIAS >> Q)

#define CHUNK  80u     /* iterations (8 pixels x 2 rows each) per call of an inner loop = its MUST_ITERATE maximum */

#ifndef _TMS320C6X
/* PC models of MPYLIR / MPYHIR (SPRU732J): lsb32(((src2 * signed 16 bits of src1) + 0x4000) >> 15); c6x_host.h
 * has the rest */
static inline long long yp_mpylill(int a, int b) { return (long long)(int16_t)(uint16_t)(uint32_t)a * b; }
static inline long long yp_mpyhill(int a, int b) { return (long long)(int16_t)(uint16_t)((uint32_t)a >> 16) * b; }
static inline int _mpylir(int a, int b) { return (int)(uint32_t)((yp_mpylill(a, b) + 0x4000) >> 15); }
static inline int _mpyhir(int a, int b) { return (int)(uint32_t)((yp_mpyhill(a, b) + 0x4000) >> 15); }
#endif

/* Q14, rounded to nearest, from Kr/Kb (BT.601 0.299/0.114, BT.709 0.2126/0.0722): the 709 -> 601 matrix in
 * normalized Y'PbPr is A601 * inverse(A709): Y' = Y + 0.101579 Pb + 0.196076 Pr, Pb' = 0.989854 Pb - 0.110653 Pr,
 * Pr' = -0.072453 Pb + 0.983398 Pr. 8-bit: full range Y and C - 128 have the same scale (255); limited range
 * scales the luma term by 219/224; full -> limited scales luma by 219/255 (+16) and chroma by 224/255. */
static const yuvpack_xform_t X_ID     = { 16384,  0,    0,    0, 16384,     0,     0, 16384, "repack" };
static const yuvpack_xform_t X_F2L    = { 14071, 16,    0,    0, 14392,     0,     0, 14392, "full->limited" };
static const yuvpack_xform_t X_709F   = { 16384,  0, 1664, 3213, 16218, -1813, -1187, 16112, "709->601 full" };
static const yuvpack_xform_t X_709L   = { 16384,  0, 1627, 3141, 16218, -1813, -1187, 16112, "709->601 limited" };
static const yuvpack_xform_t X_709F2L = { 14071, 16, 1429, 2759, 14246, -1593, -1043, 14153, "709 full->601 limited" };

/* The stream's colour (yuvpack.h); the names are the shim's `avc: colour` log */
static const yuvpack_stream_t S601F = { 1, 0, "BT.601 full" };
static const yuvpack_stream_t S601L = { 0, 0, "BT.601 limited" };
static const yuvpack_stream_t S709F = { 1, 1, "BT.709 full" };
static const yuvpack_stream_t S709L = { 0, 1, "BT.709 limited" };

/* the touch loop's sum: stored so that its loads are not removed */
static volatile uint32_t yuvpack_touch_sum;
static uint32_t n_fallback;   /* yuvpack_fallbacks */

const yuvpack_stream_t *yuvpack_stream(int full_range, uint32_t mc, int *known)
{
    *known = mc == 1u || mc == 2u || mc == 5u || mc == 6u;
    if (mc == 1u)
        return full_range ? &S709F : &S709L;
    return full_range ? &S601F : &S601L;
}

const yuvpack_xform_t *yuvpack_xform(int in_full, int in_709, int lim, uint32_t *flags)
{
    int compress = lim && in_full;
    *flags = (in_full && !compress ? YUVPACK_F_OUT_FULL : 0u) | (in_709 ? YUVPACK_F_REMATRIX : 0u) |
             (compress ? YUVPACK_F_COMPRESS : 0u);
    if (in_709)
        return compress ? &X_709F2L : in_full ? &X_709F : &X_709L;
    return compress ? &X_F2L : &X_ID;
}

int yuvpack_is_identity(const yuvpack_xform_t *t)
{
    return t->ky == 1 << Q && t->yo == 0 && t->ey == 0 && t->fy == 0 && t->a == 1 << Q && t->b == 0 && t->c == 0 &&
           t->d == 1 << Q;
}

static uint32_t sat8(int32_t v)
{
    return v < 0 ? 0u : (v > 255 ? 255u : (uint32_t)v);
}

/* floor((p * du + q * dv + 2^13) / 2^14) through the bias */
static inline int32_t term(int32_t p, int32_t q, int32_t du, int32_t dv)
{
    return ((p * du + q * dv + HALF + YUVPACK_BIAS) >> Q) - KB;
}

/* the definition for one 2x2 block at column x (even) of the row pair y0 / y1 with chroma row c */
static inline void block_ref(const uint8_t *y0, const uint8_t *y1, const uint8_t *c, uint8_t *d0, uint8_t *d1,
                             uint32_t x, const yuvpack_xform_t *t, uint32_t layout)
{
    int32_t du = (int32_t)c[x] - 128, dv = (int32_t)c[x + 1u] - 128;
    int32_t yt = term(t->ey, t->fy, du, dv) + t->yo;
    uint32_t cb = sat8(term(t->a, t->b, du, dv) + 128), cr = sat8(term(t->c, t->d, du, dv) + 128);
    uint32_t c1 = layout & YUVPACK_SWAPC ? cr : cb, c2 = layout & YUVPACK_SWAPC ? cb : cr, k;
    for (k = 0; k < 2u; k++) {
        const uint8_t *yr = k ? y1 : y0;
        uint8_t *dr = (k ? d1 : d0) + 2u * x;
        uint32_t ya = sat8(((t->ky * (int32_t)yr[x] + HALF + YUVPACK_BIAS) >> Q) - KB + yt);
        uint32_t yb = sat8(((t->ky * (int32_t)yr[x + 1u] + HALF + YUVPACK_BIAS) >> Q) - KB + yt);
        switch (layout & 3u) {
        case 0:  dr[0] = (uint8_t)c1; dr[1] = (uint8_t)ya; dr[2] = (uint8_t)c2; dr[3] = (uint8_t)yb; break;
        case 1:  dr[0] = (uint8_t)ya; dr[1] = (uint8_t)c1; dr[2] = (uint8_t)yb; dr[3] = (uint8_t)c2; break;
        case 2:  dr[0] = (uint8_t)c2; dr[1] = (uint8_t)yb; dr[2] = (uint8_t)c1; dr[3] = (uint8_t)ya; break;
        default: dr[0] = (uint8_t)yb; dr[1] = (uint8_t)c2; dr[2] = (uint8_t)ya; dr[3] = (uint8_t)c1; break;
        }
    }
}

void yuvpack_rows_ref(const uint8_t *y, const uint8_t *uv, uint32_t y_strd, uint32_t uv_strd, uint32_t w,
                      uint32_t rows, uint8_t *dst, uint32_t dst_strd, const yuvpack_xform_t *t, uint32_t layout)
{
    uint32_t r, x;
    for (r = 0; r + 2u <= rows; r += 2u)
        for (x = 0; x + 2u <= w; x += 2u)
            block_ref(y + r * y_strd, y + (r + 1u) * y_strd, uv + (r / 2u) * uv_strd, dst + r * dst_strd,
                      dst + (r + 1u) * dst_strd, x, t, layout);
}

/* Loads one byte of every 64-byte line of [0, n) of three rows, two lines per cycle (n >= 1). In groups of
 * 8 columns: a pipelined loop runs with interrupts off, and its L2 misses (SDRAM, ~0.5 us each) count in that
 * time, so one group (24 lines) keeps it to tens of us. */
static uint32_t touch_rows(const uint8_t *restrict a, const uint8_t *restrict b, const uint8_t *restrict c,
                           uint32_t n)
{
    uint32_t i, k, cols = n / 64u, s = 0;
    for (i = 0; i < cols; i += 8u) {
        uint32_t e = cols - i < 8u ? cols - i : 8u;
        #pragma MUST_ITERATE(1, 8, 1)
        for (k = i; k < i + e; k++)
            s += (uint32_t)a[64u * k] + b[64u * k] + c[64u * k];
    }
    return s + a[n - 1u] + b[n - 1u] + c[n - 1u];
}

/* ---- repack: loop body for luma words LSW(x) (x or _swap4(x)) and the pair word WORD(chroma, luma) ---- */
#define LSW_N(x)       (x)
#define LSW_S(x)       _swap4(x)
#define WORD_CL(c, l)  ((c) | (l) << 8)          /* orders 0, 2: chroma at even bytes */
#define WORD_LC(c, l)  ((l) | (c) << 8)          /* orders 1, 3: luma at even bytes */
#define RP_ROW(q, yw, LSW, WORD) do {                                                                     \
    long long l0_ = _mpyu4ll(LSW(_loll(yw)), 0x01010101u), l1_ = _mpyu4ll(LSW(_hill(yw)), 0x01010101u);  \
    _amem8((q) + 0) = _itoll(WORD(k1, _hill(l0_)), WORD(k0, _loll(l0_)));                                 \
    _amem8((q) + 8) = _itoll(WORD(k3, _hill(l1_)), WORD(k2, _loll(l1_)));                                 \
} while (0)
#define RP_BODY(LSW, WORD) do {                                                                           \
    long long ya_ = _mem8_const(pa + 8u * i), yb_ = _mem8_const(pb + 8u * i);                             \
    long long cc_ = _mem8_const(pc + 8u * i);                                                             \
    long long c01_ = _mpyu4ll(_loll(cc_), 0x01010101u), c23_ = _mpyu4ll(_hill(cc_), 0x01010101u);         \
    uint32_t k0 = _rotl(_loll(c01_), rc), k1 = _rotl(_hill(c01_), rc);                                    \
    uint32_t k2 = _rotl(_loll(c23_), rc), k3 = _rotl(_hill(c23_), rc);                                    \
    RP_ROW(qa + 16u * i, ya_, LSW, WORD);                                                                 \
    RP_ROW(qb + 16u * i, yb_, LSW, WORD);                                                                 \
} while (0)

/* n (1..CHUNK) iterations of 2 rows x 8 pixels: luma rows pa / pb, chroma row pc, output rows qa / qb (8-byte
 * aligned); rc = 0 or 16 (the chroma spread rotated: C2 first) */
static void rp_0(const uint8_t *restrict pa, const uint8_t *restrict pb, const uint8_t *restrict pc,
                 uint8_t *restrict qa, uint8_t *restrict qb, uint32_t n, uint32_t rc)
{
    uint32_t i;
    #pragma MUST_ITERATE(1, 80, 1)
    for (i = 0; i < n; i++)
        RP_BODY(LSW_N, WORD_CL);
}
static void rp_1(const uint8_t *restrict pa, const uint8_t *restrict pb, const uint8_t *restrict pc,
                 uint8_t *restrict qa, uint8_t *restrict qb, uint32_t n, uint32_t rc)
{
    uint32_t i;
    #pragma MUST_ITERATE(1, 80, 1)
    for (i = 0; i < n; i++)
        RP_BODY(LSW_N, WORD_LC);
}
static void rp_2(const uint8_t *restrict pa, const uint8_t *restrict pb, const uint8_t *restrict pc,
                 uint8_t *restrict qa, uint8_t *restrict qb, uint32_t n, uint32_t rc)
{
    uint32_t i;
    #pragma MUST_ITERATE(1, 80, 1)
    for (i = 0; i < n; i++)
        RP_BODY(LSW_S, WORD_CL);
}
static void rp_3(const uint8_t *restrict pa, const uint8_t *restrict pb, const uint8_t *restrict pc,
                 uint8_t *restrict qa, uint8_t *restrict qb, uint32_t n, uint32_t rc)
{
    uint32_t i;
    #pragma MUST_ITERATE(1, 80, 1)
    for (i = 0; i < n; i++)
        RP_BODY(LSW_S, WORD_LC);
}

/* ---- general: per block [c2':c1'] (cw) and [yt:yt] (yt) from s = [4Cr:4Cb] ---- */
#define G_BLOCK(s, cw, yt) do {                                                                           \
    int32_t t_ = _dotp2((int)(s), (int)ke) + kte;                                                         \
    (cw) = _packh2((uint32_t)(_dotp2((int)(s), (int)k2) + kt2), (uint32_t)(_dotp2((int)(s), (int)k1) + kt1)); \
    (yt) = _packh2((uint32_t)t_, (uint32_t)t_);                                                           \
} while (0)
/* [yv1:yv0] of a luma pair u = [Y1:Y0] */
#define G_YV(u) _pack2((uint32_t)_mpyhir((int)(u), ky2), (uint32_t)_mpylir((int)(u), ky2))
/* the pair word from yy = [Y1':Y0'] and cw = [C2':C1'] (16-bit lanes, saturated by SPACKU4) */
#define PAIR_0(yy, cw) _spacku4((int)_packh2((yy), (cw)), (int)_pack2((yy), (cw)))   /* C1 Y0 C2 Y1 */
#define PAIR_1(yy, cw) _spacku4((int)_packh2((cw), (yy)), (int)_pack2((cw), (yy)))   /* Y0 C1 Y1 C2 */
#define PAIR_2(yy, cw) _spacku4((int)_pack2((yy), (cw)), (int)_packh2((yy), (cw)))   /* C2 Y1 C1 Y0 */
#define PAIR_3(yy, cw) _spacku4((int)_pack2((cw), (yy)), (int)_packh2((cw), (yy)))   /* Y1 C2 Y0 C1 */
#define G_ROW(q, yw, PAIR) do {                                                                           \
    uint32_t u0_ = _unpklu4(_loll(yw)), u1_ = _unpkhu4(_loll(yw));                                        \
    uint32_t u2_ = _unpklu4(_hill(yw)), u3_ = _unpkhu4(_hill(yw));                                        \
    uint32_t w0_ = PAIR(_add2(G_YV(u0_), yt0), cw0), w1_ = PAIR(_add2(G_YV(u1_), yt1), cw1);              \
    uint32_t w2_ = PAIR(_add2(G_YV(u2_), yt2), cw2), w3_ = PAIR(_add2(G_YV(u3_), yt3), cw3);              \
    _amem8((q) + 0) = _itoll(w1_, w0_);                                                                   \
    _amem8((q) + 8) = _itoll(w3_, w2_);                                                                   \
} while (0)
#define G_BODY(PAIR) do {                                                                                 \
    long long ya_ = _mem8_const(pa + 8u * i), yb_ = _mem8_const(pb + 8u * i);                             \
    long long cc_ = _mem8_const(pc + 8u * i);                                                             \
    long long s01_ = _mpyu4ll(_loll(cc_), 0x04040404u), s23_ = _mpyu4ll(_hill(cc_), 0x04040404u);         \
    uint32_t cw0, yt0, cw1, yt1, cw2, yt2, cw3, yt3;                                                      \
    G_BLOCK(_loll(s01_), cw0, yt0);                                                                       \
    G_BLOCK(_hill(s01_), cw1, yt1);                                                                       \
    G_BLOCK(_loll(s23_), cw2, yt2);                                                                       \
    G_BLOCK(_hill(s23_), cw3, yt3);                                                                       \
    G_ROW(qa + 16u * i, ya_, PAIR);                                                                       \
    G_ROW(qb + 16u * i, yb_, PAIR);                                                                       \
} while (0)

/* the general loop's constants: k1 / k2 / ke = [q:p] halfword pairs of C1, C2 and the luma term (lane 0
 * multiplies 4Cb, lane 1 4Cr), kt* the 32-bit constants, ky2 = 2 ky */
typedef struct { uint32_t k1, k2, ke; int32_t kt1, kt2, kte, ky2; } gen_k_t;

#define G_FUNC_HEAD                                                                                       \
    uint32_t i, k1 = g->k1, k2 = g->k2, ke = g->ke;                                                       \
    int32_t kt1 = g->kt1, kt2 = g->kt2, kte = g->kte, ky2 = g->ky2

static void gx_0(const uint8_t *restrict pa, const uint8_t *restrict pb, const uint8_t *restrict pc,
                 uint8_t *restrict qa, uint8_t *restrict qb, uint32_t n, const gen_k_t *g)
{
    G_FUNC_HEAD;
    #pragma MUST_ITERATE(1, 80, 1)
    for (i = 0; i < n; i++)
        G_BODY(PAIR_0);
}
static void gx_1(const uint8_t *restrict pa, const uint8_t *restrict pb, const uint8_t *restrict pc,
                 uint8_t *restrict qa, uint8_t *restrict qb, uint32_t n, const gen_k_t *g)
{
    G_FUNC_HEAD;
    #pragma MUST_ITERATE(1, 80, 1)
    for (i = 0; i < n; i++)
        G_BODY(PAIR_1);
}
static void gx_2(const uint8_t *restrict pa, const uint8_t *restrict pb, const uint8_t *restrict pc,
                 uint8_t *restrict qa, uint8_t *restrict qb, uint32_t n, const gen_k_t *g)
{
    G_FUNC_HEAD;
    #pragma MUST_ITERATE(1, 80, 1)
    for (i = 0; i < n; i++)
        G_BODY(PAIR_2);
}
static void gx_3(const uint8_t *restrict pa, const uint8_t *restrict pb, const uint8_t *restrict pc,
                 uint8_t *restrict qa, uint8_t *restrict qb, uint32_t n, const gen_k_t *g)
{
    G_FUNC_HEAD;
    #pragma MUST_ITERATE(1, 80, 1)
    for (i = 0; i < n; i++)
        G_BODY(PAIR_3);
}

/* The source sum (yuvpack_rows_sum) of one iteration: the 8 luma bytes of each row and the 8 CbCr bytes as
 * little-endian words; h0 and h1 are sums of three of the six words each, h2 and h3 the sums of h0 / h1 after
 * each iteration, so that the same change in another column gives another sum (plain sums alone are equal when an
 * encoder moves one sample up and another down by 1, which the phone's streams do in many pictures) */
#define SRC_SUM(ya, yb, cc) do {                                                                          \
    h0 += _loll(ya) + _hill(yb) + _loll(cc);                                                              \
    h1 += _hill(ya) + _loll(yb) + _hill(cc);                                                              \
    h2 += h0;                                                                                             \
    h3 += h1;                                                                                             \
} while (0)

/* ---- full -> limited (X_F2L): Y' = ((53 Y + 1018) * 1062) >> 16, C' = ((7 C + 128) * 8224) >> 16 ---- */
#define F2L_KY   14071
#define F2L_YO   16
#define F2L_KC   14392
#define F2L_YM   0x35353535u     /* MPYU4: 53 Y */
#define F2L_YC   0x03fa03fau     /* + 1018 */
#define F2L_YK   0x04260426      /* MPY2: * 1062 (<= 15434046) */
#define F2L_CM   0x07070707u     /* 7 C */
#define F2L_CC   0x00800080u     /* + 128 */
#define F2L_CK   0x20202020      /* * 8224 (<= 15732512) */
/* a pair word from the luma products p1 / p0 and the chroma products q1 (C1) / q2 (C2), each byte in bits 16..23 */
#define FW_0(p1, p0, q1, q2) _packl4(_packh2((p1), (q2)), _packh2((p0), (q1)))   /* C1 Y0 C2 Y1 */
#define FW_1(p1, p0, q1, q2) _packl4(_packh2((q2), (p1)), _packh2((q1), (p0)))   /* Y0 C1 Y1 C2 */
#define FW_2(p1, p0, q1, q2) _packl4(_packh2((p0), (q1)), _packh2((p1), (q2)))   /* C2 Y1 C1 Y0 */
#define FW_3(p1, p0, q1, q2) _packl4(_packh2((q1), (p0)), _packh2((q2), (p1)))   /* Y1 C2 Y0 C1 */
/* Q1 / Q2: which product of a chroma lane word [Cr:Cb] is C1 / C2: _loll / _hill (Cb, Cr), with swapc _hill / _loll */
#define F_LP(x)  _mpy2ll((int)_add2((uint32_t)(x), F2L_YC), F2L_YK)
#define F_CP(x)  _mpy2ll((int)_add2((uint32_t)(x), F2L_CC), F2L_CK)
#define F_W(p, q, FW, Q1, Q2)  FW((uint32_t)_hill(p), (uint32_t)_loll(p), (uint32_t)Q1(q), (uint32_t)Q2(q))
#define F_ROW(q, yw, FW, Q1, Q2) do {                                                                     \
    long long x01_ = _mpyu4ll(_loll(yw), F2L_YM), x23_ = _mpyu4ll(_hill(yw), F2L_YM);                     \
    long long p0_ = F_LP(_loll(x01_)), p1_ = F_LP(_hill(x01_));                                           \
    long long p2_ = F_LP(_loll(x23_)), p3_ = F_LP(_hill(x23_));                                           \
    _amem8((q) + 0) = _itoll(F_W(p1_, q1_, FW, Q1, Q2), F_W(p0_, q0_, FW, Q1, Q2));                       \
    _amem8((q) + 8) = _itoll(F_W(p3_, q3_, FW, Q1, Q2), F_W(p2_, q2_, FW, Q1, Q2));                       \
} while (0)
#define F_BODY(FW, Q1, Q2) do {                                                                           \
    long long ya_ = _mem8_const(pa + 8u * i), yb_ = _mem8_const(pb + 8u * i);                             \
    long long cc_ = _mem8_const(pc + 8u * i);                                                             \
    long long c01_ = _mpyu4ll(_loll(cc_), F2L_CM), c23_ = _mpyu4ll(_hill(cc_), F2L_CM);                   \
    long long q0_ = F_CP(_loll(c01_)), q1_ = F_CP(_hill(c01_));                                           \
    long long q2_ = F_CP(_loll(c23_)), q3_ = F_CP(_hill(c23_));                                           \
    SRC_SUM(ya_, yb_, cc_);                                                                               \
    F_ROW(qa + 16u * i, ya_, FW, Q1, Q2);                                                                 \
    F_ROW(qb + 16u * i, yb_, FW, Q1, Q2);                                                                 \
} while (0)
#define F_FUNC(name, FW, Q1, Q2)                                                                          \
static void name(const uint8_t *restrict pa, const uint8_t *restrict pb, const uint8_t *restrict pc,      \
                 uint8_t *restrict qa, uint8_t *restrict qb, uint32_t n, uint32_t *restrict sum)          \
{                                                                                                         \
    uint32_t i, h0 = sum[0], h1 = sum[1], h2 = sum[2], h3 = sum[3];                                       \
    _Pragma("MUST_ITERATE(1, 80, 1)")                                                                     \
    for (i = 0; i < n; i++)                                                                               \
        F_BODY(FW, Q1, Q2);                                                                               \
    sum[0] = h0; sum[1] = h1; sum[2] = h2; sum[3] = h3;                                                   \
}
F_FUNC(fl_0, FW_0, _loll, _hill)
F_FUNC(fl_1, FW_1, _loll, _hill)
F_FUNC(fl_2, FW_2, _loll, _hill)
F_FUNC(fl_3, FW_3, _loll, _hill)
F_FUNC(fl_0s, FW_0, _hill, _loll)
F_FUNC(fl_1s, FW_1, _hill, _loll)
F_FUNC(fl_2s, FW_2, _hill, _loll)
F_FUNC(fl_3s, FW_3, _hill, _loll)

typedef void (*fl_fn)(const uint8_t *restrict, const uint8_t *restrict, const uint8_t *restrict,
                      uint8_t *restrict, uint8_t *restrict, uint32_t, uint32_t *restrict);
static const fl_fn fl_tab[8] = { fl_0, fl_1, fl_2, fl_3, fl_0s, fl_1s, fl_2s, fl_3s };   /* order | YUVPACK_SWAPC */

static int is_f2l(const yuvpack_xform_t *t)
{
    return t->ky == F2L_KY && t->yo == F2L_YO && t->ey == 0 && t->fy == 0 && t->a == F2L_KC && t->b == 0 &&
           t->c == 0 && t->d == F2L_KC;
}

typedef void (*rp_fn)(const uint8_t *restrict, const uint8_t *restrict, const uint8_t *restrict,
                      uint8_t *restrict, uint8_t *restrict, uint32_t, uint32_t);
typedef void (*gx_fn)(const uint8_t *restrict, const uint8_t *restrict, const uint8_t *restrict,
                      uint8_t *restrict, uint8_t *restrict, uint32_t, const gen_k_t *);
static const rp_fn rp_tab[4] = { rp_0, rp_1, rp_2, rp_3 };
static const gx_fn gx_tab[4] = { gx_0, gx_1, gx_2, gx_3 };

static int c16(int32_t v) { return v >= -32768 && v <= 32767; }

/* the 32-bit constant of a term p * du + q * dv (+ off after the shift) for DOTP2(4 * [Cr:Cb], [q:p]) */
static int32_t kterm(int32_t p, int32_t q, int32_t off)
{
    return 4 * (HALF - 128 * (p + q)) + (int32_t)((uint32_t)off << 16);
}

/* SRC_SUM over n (1..CHUNK) iterations, for the paths that do not sum while they convert */
static void sum_blocks(const uint8_t *restrict pa, const uint8_t *restrict pb, const uint8_t *restrict pc,
                       uint32_t n, uint32_t *restrict sum)
{
    uint32_t i, h0 = sum[0], h1 = sum[1], h2 = sum[2], h3 = sum[3];
    #pragma MUST_ITERATE(1, 80, 1)
    for (i = 0; i < n; i++) {
        long long ya_ = _mem8_const(pa + 8u * i), yb_ = _mem8_const(pb + 8u * i);
        long long cc_ = _mem8_const(pc + 8u * i);
        SRC_SUM(ya_, yb_, cc_);
    }
    sum[0] = h0; sum[1] = h1; sum[2] = h2; sum[3] = h3;
}

/* the source sum of row pairs whose bytes come from the definition: whole iterations, then per 2x2 block */
static void sum_ref(const uint8_t *y0, const uint8_t *y1, const uint8_t *c, uint32_t x, uint32_t w, uint32_t *sum)
{
    for (; x + 8u <= w; x += 8u)
        sum_blocks(y0 + x, y1 + x, c + x, 1u, sum);
    for (; x < w; x += 2u) {
        sum[0] += (uint32_t)y0[x] | (uint32_t)y0[x + 1u] << 8 | (uint32_t)y1[x] << 16 | (uint32_t)y1[x + 1u] << 24;
        sum[1] += (uint32_t)c[x] | (uint32_t)c[x + 1u] << 8;
        sum[2] += sum[0];
        sum[3] += sum[1];
    }
}

/* yuvpack_rows / yuvpack_rows_sum (want: 1 the caller's sum is wanted, 0 sum is a dummy) */
static void rows_do(const uint8_t *y, const uint8_t *uv, uint32_t y_strd, uint32_t uv_strd, uint32_t w,
                    uint32_t rows, uint8_t *dst, uint32_t dst_strd, const yuvpack_xform_t *t, uint32_t layout,
                    uint32_t *sum4, int want)
{
    uint32_t r, x, n8 = w / 8u, sum = 0, order = layout & 3u, swapc = (layout & YUVPACK_SWAPC) != 0u, rc;
    int f2l = is_f2l(t), ident = !f2l && yuvpack_is_identity(t), touch = !(layout & YUVPACK_SRC_L2);
    gen_k_t g;

    /* Within these ranges the 16-bit lanes hold |yv| <= 510, |yt| <= 1536, the chroma lanes |c'| <= 640 (no
     * wrap) and the 32-bit terms stay below 2^28; outside them, for odd sizes or a dst (stride) that is not
     * 8-byte aligned, the definition (same bytes, counted). */
    if (w > YUVPACK_MAX_W || (w & 1u) || (rows & 1u) || (dst_strd & 7u) || ((uint32_t)(uintptr_t)dst & 7u) ||
        (layout & ~15u) ||
        (!f2l && (t->ky < 0 || t->ky > 32767 || t->yo < -1024 || t->yo > 1024 || !c16(t->ey) || !c16(t->fy) ||
                  !c16(t->a) || !c16(t->b) || !c16(t->c) || !c16(t->d)))) {
        n_fallback++;
        yuvpack_rows_ref(y, uv, y_strd, uv_strd, w, rows, dst, dst_strd, t, layout & 7u);
        for (r = 0; want && r + 2u <= rows; r += 2u)
            sum_ref(y + r * y_strd, y + (r + 1u) * y_strd, uv + (r / 2u) * uv_strd, 0u, w & ~1u, sum4);
        return;
    }
    if (w == 0u)
        return;
    /* repack: the chroma spread rotated (C2 in the low half) when exactly one of swapc / orders 2, 3 asks */
    rc = (swapc ^ (order >= 2u)) ? 16u : 0u;
    /* general: C1 = Cb (row a, b) or, with swapc, Cr (row c, d) */
    if (!ident && !f2l) {
        g.k1 = swapc ? _pack2((uint32_t)t->d, (uint32_t)t->c) : _pack2((uint32_t)t->b, (uint32_t)t->a);
        g.k2 = swapc ? _pack2((uint32_t)t->b, (uint32_t)t->a) : _pack2((uint32_t)t->d, (uint32_t)t->c);
        g.ke = _pack2((uint32_t)t->fy, (uint32_t)t->ey);
        g.kt1 = swapc ? kterm(t->c, t->d, 128) : kterm(t->a, t->b, 128);
        g.kt2 = swapc ? kterm(t->a, t->b, 128) : kterm(t->c, t->d, 128);
        g.kte = kterm(t->ey, t->fy, t->yo);
        g.ky2 = 2 * t->ky;
    }
    for (r = 0; r < rows; r += 2u) {
        const uint8_t *y0 = y + r * y_strd, *y1 = y0 + y_strd, *c = uv + (r / 2u) * uv_strd;
        uint8_t *d0 = dst + r * dst_strd, *d1 = d0 + dst_strd;
        uint32_t x0;
        if (touch)
            sum += touch_rows(y0, y1, c, w);
        for (x0 = 0; x0 < n8; x0 += CHUNK) {
            uint32_t n = n8 - x0 < CHUNK ? n8 - x0 : CHUNK;
            if (f2l) {
                fl_tab[layout & 7u](y0 + 8u * x0, y1 + 8u * x0, c + 8u * x0, d0 + 16u * x0, d1 + 16u * x0, n,
                                    sum4);
                continue;
            }
            if (want)
                sum_blocks(y0 + 8u * x0, y1 + 8u * x0, c + 8u * x0, n, sum4);
            if (ident)
                rp_tab[order](y0 + 8u * x0, y1 + 8u * x0, c + 8u * x0, d0 + 16u * x0, d1 + 16u * x0, n, rc);
            else
                gx_tab[order](y0 + 8u * x0, y1 + 8u * x0, c + 8u * x0, d0 + 16u * x0, d1 + 16u * x0, n, &g);
        }
        for (x = 8u * n8; x < w; x += 2u)   /* the last 2, 4 or 6 columns */
            block_ref(y0, y1, c, d0, d1, x, t, layout);
        if (want && 8u * n8 < w)
            sum_ref(y0, y1, c, 8u * n8, w, sum4);
    }
    if (touch)
        yuvpack_touch_sum = sum;
}

void yuvpack_rows(const uint8_t *y, const uint8_t *uv, uint32_t y_strd, uint32_t uv_strd, uint32_t w,
                  uint32_t rows, uint8_t *dst, uint32_t dst_strd, const yuvpack_xform_t *t, uint32_t layout)
{
    uint32_t dummy[4] = { 0u, 0u, 0u, 0u };
    rows_do(y, uv, y_strd, uv_strd, w, rows, dst, dst_strd, t, layout, dummy, 0);
}

void yuvpack_rows_sum(const uint8_t *y, const uint8_t *uv, uint32_t y_strd, uint32_t uv_strd, uint32_t w,
                      uint32_t rows, uint8_t *dst, uint32_t dst_strd, const yuvpack_xform_t *t, uint32_t layout,
                      uint32_t sum[4])
{
    rows_do(y, uv, y_strd, uv_strd, w, rows, dst, dst_strd, t, layout, sum, 1);
}

uint32_t yuvpack_fallbacks(void)
{
    return n_fallback;
}
