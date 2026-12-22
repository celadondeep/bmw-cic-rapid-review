/*
 * c64avc_cabac.c: CABAC arithmetic decoder (H.264 9.3.1 / 9.3.3.2) and the macroblock-layer parser for
 * progressive 8-bit 4:2:0 High Profile I and P slices (7.3.5, 9.3.2, 9.3.3.1).
 *
 * Engine representation (same as JM's DbitsLeft scheme):
 *   low  = codIOffset << bits_left | look-ahead bits, with 0 <= bits_left <= 23 and codIOffset < range <= 510,
 *   so low always fits in 32 bits. Renormalisation only shifts range and decrements bits_left; when bits_left
 *   drops below 8 after a bin, 16 more bits are fetched. Bits consumed in the spec's sense are
 *   8 * bytes_fetched - bits_left, which gives the exact byte position for I_PCM.
 *   Past c->end the engine feeds zero bytes and counts them in c->pad[0]; consuming bits beyond the buffer is
 *   reported per MB (c64avc_parse_mb_cabac() returns C64AVC_ERR_BITSTREAM; look-ahead past the end at a
 *   slice's last MB is normal). The hot decoders keep the state in registers (CAB_LOCALS / CAB_LOAD / CAB_SAVE).
 *
 * Conventions shared with the other modules:
 *   - All per-4x4 arrays of c64avc_mb_t are raster order (y * 4 + x); intra4x4_mode holds the 8x8 mode
 *     replicated over its four 4x4s for I_8x8, and 2 (DC) for every other MB type.
 *   - coeff_y[r] is the 4x4 block at raster r, coefficients un-zig-zagged to raster [y * 4 + x]; index 0 of
 *     I_16x16 AC blocks is 0 (DC lives in dc_y). dc_y[y * 4 + x] is the luma DC matrix c[y][x] (8.5.10),
 *     whose element belongs to raster block y * 4 + x. For 8x8 transform, ((int16_t *)coeff_y) + b8 * 64
 *     holds 8x8 block b8 (0 TL, 1 TR, 2 BL, 3 BR) in raster [y * 8 + x]. dc_cb/dc_cr are c[0..3] = raster 2x2.
 *   - Coefficients are levels (not de-quantised). A block's coefficients are cleared only when the block is
 *     coded; recon (c64avc_intra.c, c64avc_mc.c) reads a block only when its cbf_y / cbf_cb / cbf_cr / cbf_dc
 *     bit, or with the 8x8 transform its cbp_luma bit, is set.
 *   - Motion vector prediction (8.4.1) is done here as the mvds are parsed, and mv_l0 holds the final MVs.
 *   - Neighbour availability: left_mb when mb_x > 0 and top_mb[mb_x] when mb_y > 0, each only if its
 *     slice_id == dec->cur_slice_id; for MV prediction also top_mb[mb_x - 1] (top-left) and top_mb[mb_x + 1]
 *     (top-right, when mb_x + 1 < dec->cur_mb_w) under the same rule. The parser only reads left_mb / top_mb
 *     (c64avc_dec.c writes them). Fields read: flags (MBF_SKIP/INTRA/INTRA_NXN/I_PCM/CHROMA_NZ/8X8_DCT),
 *     cbp (luma | chroma << 4; 0x2F for I_PCM and 0 for P_Skip, as the CABAC contexts need), cbf_y_edge,
 *     cbf_uv_edge, cbf_dc, mvd_abs, ref_l0, mv_l0, intra_mode, slice_id.
 *   - Before a slice's first MB the caller calls c64avc_cabac_slice_start(): QP_Y,PRED = SliceQP_Y with its
 *     chroma QPs (dec->cur_qp_y / cur_qp_cb / cur_qp_cr), last_mb_qp_delta_nz = 0, dec->cur_slice_i.
 *   - end_of_slice_flag is not decoded here (the caller decodes it with c64avc_cabac_decode_terminate()).
 */
#include <stddef.h>
#include <string.h>
#include "c64avc_internal.h"

/* ctxIdxOffset values (Table 9-34) */
#define CTX_MB_TYPE_I       3
#define CTX_MB_SKIP_P       11
#define CTX_MB_TYPE_P       14
#define CTX_MB_TYPE_P_INTRA 17
#define CTX_SUB_MB_TYPE_P   21
#define CTX_MVD_X           40
#define CTX_MVD_Y           47
#define CTX_REF_IDX         54
#define CTX_MB_QP_DELTA     60
#define CTX_CHROMA_PRED     64
#define CTX_PREV_INTRA      68
#define CTX_REM_INTRA       69
#define CTX_CBP_LUMA        73
#define CTX_CBP_CHROMA      77
#define CTX_CBF             85
#define CTX_SIG             105
#define CTX_LAST            166
#define CTX_ABS             227
#define CTX_TRANSFORM_8X8   399
#define CTX_SIG_8X8         402
#define CTX_LAST_8X8        417
#define CTX_ABS_8X8         426

/* Table 9-43 ctxIdxInc for significant_coeff_flag (frame) and last_significant_coeff_flag, ctxBlockCat 5.
 * Equal to libavc gau1_ih264d_sigcoeff_context_inc_frame / gau1_ih264d_lastcoeff_context_inc and FFmpeg. */
static const uint8_t sig_inc_8x8[64] = {
     0,  1,  2,  3,  4,  5,  5,  4,  4,  3,  3,  4,  4,  4,  5,  5,
     4,  4,  4,  4,  3,  3,  6,  7,  7,  7,  8,  9, 10,  9,  8,  7,
     7,  6, 11, 12, 13, 11,  6,  7,  8,  9, 14, 10,  9,  8,  6, 11,
    12, 13, 11,  6,  9, 14, 10,  9, 11, 12, 13, 11, 14, 10, 12,
    15  /* not a position: read-ahead entry for position 63, never decoded */
};
static const uint8_t last_inc_8x8[63] = {
     0,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,
     2,  2,  2,  2,  2,  2,  2,  2,  2,  2,  2,  2,  2,  2,  2,  2,
     3,  3,  3,  3,  3,  3,  3,  3,  4,  4,  4,  4,  4,  4,  4,  4,
     5,  5,  5,  5,  6,  6,  6,  6,  7,  7,  7,  7,  8,  8,  8
};

/* 4:2:0 chroma DC: scan position = raster c[0..3] */
static const uint8_t ident4[4] = { 0, 1, 2, 3 };

#define MVD_ABS_CLAMP 33

/* restrict (C99; a cl6x extension in its default C mode) lets cl6x reorder context-byte stores and bitstream loads */
#if defined(_TMS320C6X) || (defined(__STDC_VERSION__) && __STDC_VERSION__ >= 199901L)
#define CAB_RESTRICT restrict
#elif defined(__GNUC__)
#define CAB_RESTRICT __restrict__
#else
#define CAB_RESTRICT
#endif

/* Hot-path helpers. -DC64AVC_CABAC_PROF makes them global so the C64x simulator profiles them separately. */
#if defined(C64AVC_CABAC_PROF)
#define HOT_STATIC C64_HOT
#else
#define HOT_STATIC C64_HOT static
#endif

/* ======================================================================================= */
/*                                  Arithmetic decoding engine                             */
/* ======================================================================================= */

/*
 * Indexed by the context byte s = pStateIdx << 1 | valMPS (generated from c64avc_cabac_lps_range / trans_lps /
 * trans_mps in c64avc_tables.c):
 *   cab_row[s]  rangeTabLPS[pStateIdx][q] in byte q (Table 9-44)
 *   cab_tr[s]   bits 0..7: s after an MPS (transIdxMPS, Table 9-45);
 *               bits 8..15: s after an LPS (transIdxLPS, valMPS flipped when pStateIdx == 0)
 * Both loads depend on s only, so they run in parallel with the codIRange arithmetic.
 */
#define cab_row c64avc_cab_row
#define cab_tr  c64avc_cab_tr
const uint32_t cab_row[128] = {
    0xf0d0b080u, 0xf0d0b080u, 0xe3c5a780u, 0xe3c5a780u, 0xd8bb9e80u, 0xd8bb9e80u,
    0xcdb2967bu, 0xcdb2967bu, 0xc3a98e74u, 0xc3a98e74u, 0xb9a0876fu, 0xb9a0876fu,
    0xaf988069u, 0xaf988069u, 0xa6907a64u, 0xa6907a64u, 0x9e89745fu, 0x9e89745fu,
    0x96826e5au, 0x96826e5au, 0x8e7b6855u, 0x8e7b6855u, 0x87756351u, 0x87756351u,
    0x806f5e4du, 0x806f5e4du, 0x7a695949u, 0x7a695949u, 0x74645545u, 0x74645545u,
    0x6e5f5042u, 0x6e5f5042u, 0x685a4c3eu, 0x685a4c3eu, 0x6356483bu, 0x6356483bu,
    0x5e514538u, 0x5e514538u, 0x594d4135u, 0x594d4135u, 0x55493e33u, 0x55493e33u,
    0x50453b30u, 0x50453b30u, 0x4c42382eu, 0x4c42382eu, 0x483f352bu, 0x483f352bu,
    0x453b3229u, 0x453b3229u, 0x41383027u, 0x41383027u, 0x3e362d25u, 0x3e362d25u,
    0x3b332b23u, 0x3b332b23u, 0x38302921u, 0x38302921u, 0x352e2720u, 0x352e2720u,
    0x322b251eu, 0x322b251eu, 0x3029231du, 0x3029231du, 0x2d27211bu, 0x2d27211bu,
    0x2b251f1au, 0x2b251f1au, 0x29231e18u, 0x29231e18u, 0x27211c17u, 0x27211c17u,
    0x25201b16u, 0x25201b16u, 0x231e1a15u, 0x231e1a15u, 0x211d1814u, 0x211d1814u,
    0x1f1b1713u, 0x1f1b1713u, 0x1e1a1612u, 0x1e1a1612u, 0x1c191511u, 0x1c191511u,
    0x1b171410u, 0x1b171410u, 0x1916130fu, 0x1916130fu, 0x1815120eu, 0x1815120eu,
    0x1714110eu, 0x1714110eu, 0x1613100du, 0x1613100du, 0x15120f0cu, 0x15120f0cu,
    0x14110e0cu, 0x14110e0cu, 0x13100e0bu, 0x13100e0bu, 0x120f0d0bu, 0x120f0d0bu,
    0x110f0c0au, 0x110f0c0au, 0x100e0c0au, 0x100e0c0au, 0x0f0d0b09u, 0x0f0d0b09u,
    0x0e0c0b09u, 0x0e0c0b09u, 0x0e0c0a08u, 0x0e0c0a08u, 0x0d0b0908u, 0x0d0b0908u,
    0x0c0b0907u, 0x0c0b0907u, 0x0c0a0907u, 0x0c0a0907u, 0x0b0a0807u, 0x0b0a0807u,
    0x0b090806u, 0x0b090806u, 0x0a090706u, 0x0a090706u, 0x09080706u, 0x09080706u,
    0x02020202u, 0x02020202u
};
const uint16_t cab_tr[128] = {
    0x0102u, 0x0003u, 0x0004u, 0x0105u, 0x0206u, 0x0307u, 0x0408u, 0x0509u,
    0x040au, 0x050bu, 0x080cu, 0x090du, 0x080eu, 0x090fu, 0x0a10u, 0x0b11u,
    0x0c12u, 0x0d13u, 0x0e14u, 0x0f15u, 0x1016u, 0x1117u, 0x1218u, 0x1319u,
    0x121au, 0x131bu, 0x161cu, 0x171du, 0x161eu, 0x171fu, 0x1820u, 0x1921u,
    0x1a22u, 0x1b23u, 0x1a24u, 0x1b25u, 0x1e26u, 0x1f27u, 0x1e28u, 0x1f29u,
    0x202au, 0x212bu, 0x202cu, 0x212du, 0x242eu, 0x252fu, 0x2430u, 0x2531u,
    0x2632u, 0x2733u, 0x2634u, 0x2735u, 0x2a36u, 0x2b37u, 0x2a38u, 0x2b39u,
    0x2c3au, 0x2d3bu, 0x2c3cu, 0x2d3du, 0x2e3eu, 0x2f3fu, 0x3040u, 0x3141u,
    0x3042u, 0x3143u, 0x3244u, 0x3345u, 0x3446u, 0x3547u, 0x3448u, 0x3549u,
    0x364au, 0x374bu, 0x364cu, 0x374du, 0x384eu, 0x394fu, 0x3a50u, 0x3b51u,
    0x3a52u, 0x3b53u, 0x3c54u, 0x3d55u, 0x3c56u, 0x3d57u, 0x3c58u, 0x3d59u,
    0x3e5au, 0x3f5bu, 0x405cu, 0x415du, 0x405eu, 0x415fu, 0x4260u, 0x4361u,
    0x4262u, 0x4363u, 0x4264u, 0x4365u, 0x4466u, 0x4567u, 0x4468u, 0x4569u,
    0x466au, 0x476bu, 0x466cu, 0x476du, 0x466eu, 0x476fu, 0x4870u, 0x4971u,
    0x4872u, 0x4973u, 0x4874u, 0x4975u, 0x4a76u, 0x4b77u, 0x4a78u, 0x4b79u,
    0x4a7au, 0x4b7bu, 0x4c7cu, 0x4d7du, 0x4c7cu, 0x4d7du, 0x7e7eu, 0x7f7fu
};

/* Renormalisation shift: number of left shifts that bring r (1..511) to >= 256 */
#if defined(_TMS320C6X)
#define NORM_SHIFT(r) ((uint32_t)_lmbd(1u, (r)) - 23u)
#elif defined(__GNUC__)
#define NORM_SHIFT(r) ((uint32_t)__builtin_clz(r) - 23u)
#else
static uint32_t norm_shift_c(uint32_t r)
{
    uint32_t n = 0;
    while (r < 256u) {
        r <<= 1;
        n++;
    }
    return n;
}
#define NORM_SHIFT(r) norm_shift_c(r)
#endif

/*
 * Register-resident engine. A function declares CAB_LOCALS, CAB_LOAD()s the state at entry and CAB_SAVE()s it
 * before returning or calling anything that uses the engine. low = codIOffset << bits | look-ahead as in
 * c64avc_cabac_t; the read position is kept as rel = offset of the next byte from c->end, which is negative
 * inside the buffer and equal to the number of zero bytes fed past it otherwise (c->pad[0]), so a refill is
 * rel += 2 with no pointer arithmetic on the dependency chain.
 * Invariant between bins: 8 <= bits <= 23 (a decision consumes at most 6 bits, bypass 1).
 */
#define CAB_LOCALS uint32_t rng, low; int32_t bits, rel; const uint8_t *end

/* c->ptr < c->end implies c->pad[0] == 0 (zero bytes are only fed at the end) */
#define CAB_LOAD(c) do { rng = (c)->range; low = (c)->low; bits = (c)->bits_left; end = (c)->end;    \
                         rel = (int32_t)((c)->ptr - end) + (int32_t)(c)->pad[0]; } while (0)

/* c->overflow is not set here: c64avc_parse_mb_cabac() ends every successful MB with cabac_consumed_past_end(),
 * which tests the same condition (pad * 8 > bits), and c64avc_dec.c reads overflow only after it. */
#define CAB_SAVE(c) do { (c)->range = rng; (c)->low = low; (c)->bits_left = bits;                   \
                         (c)->ptr = (rel < 0) ? end + rel : end;                                       \
                         (c)->pad[0] = (uint8_t)((rel <= 0) ? 0 : ((rel > 255) ? 255 : rel)); } while (0)

/*
 * Refill: the next two bytes (zero past end) are loaded every bin, independent of the arithmetic, and merged
 * only when bits < 8, so the refill is predicated rather than branched.
 */
#if defined(_TMS320C6X)
#define CAB_FETCH(w) do { (w) = _swap4((uint32_t)_mem4((void *)(end + rel))); } while (0)

#define CAB_MERGE(w) do {                                                               \
        if (bits < 8) {                                                                 \
            low = _pack2(low, (w));                                                     \
            bits += 16;                                                                 \
            rel += 2;                                                                   \
        }                                                                               \
    } while (0)
#else
#define CAB_FETCH(w) do {                                                               \
        uint32_t b0_ = (rel < 0) ? (uint32_t)end[rel] : 0u;                             \
        uint32_t b1_ = (rel < -1) ? (uint32_t)end[rel + 1] : 0u;                        \
        (w) = (b0_ << 8) | b1_;                                                         \
    } while (0)

#define CAB_MERGE(w) do {                                                               \
        if (bits < 8) {                                                                 \
            low = (low << 16) | (w);                                                    \
            bits += 16;                                                                 \
            rel += 2;                                                                   \
        }                                                                               \
    } while (0)
#endif

/*
 * 9.3.3.2.1 DecodeDecision on the context byte in variable sv (updated), with row = cab_row[sv] and
 * tr = cab_tr[sv] already loaded. Both renormalisations are computed before the comparison
 * (rMPS >= 128 needs at most one shift), so the codIRange dependency chain is
 * extract rLPS -> rMPS -> scale -> compare -> select.
 */
#define CAB_CORE_T(sv, row, tr, out) do {                                               \
        uint32_t fw_, rl_, rm_, sc_, lp_, shl_, shm_;                                   \
        CAB_FETCH(fw_);                                                                 \
        rl_ = ((row) >> ((rng >> 3) & 24u)) & 0xffu;                                    \
        rm_ = rng - rl_;                                                                \
        sc_ = rm_ << bits;                                                              \
        shl_ = NORM_SHIFT(rl_);                                                         \
        shm_ = (rm_ < 256u) ? 1u : 0u;                                                  \
        lp_ = (low >= sc_) ? 1u : 0u;                                                   \
        (out) = (int)(((sv) & 1u) ^ lp_);                                               \
        if (lp_) {                                                                      \
            low -= sc_;                                                                 \
            rng = rl_ << shl_;                                                          \
            bits -= (int32_t)shl_;                                                      \
            (sv) = (tr) >> 8;                                                           \
        } else {                                                                        \
            rng = rm_ << shm_;                                                          \
            bits -= (int32_t)shm_;                                                      \
            (sv) = (tr) & 0xffu;                                                        \
        }                                                                               \
        CAB_MERGE(fw_);                                                                 \
    } while (0)

#define CAB_CORE(sv, out) do {                                                          \
        uint32_t rw_ = cab_row[(sv)];                                                   \
        uint32_t tw_ = cab_tr[(sv)];                                                    \
        CAB_CORE_T(sv, rw_, tw_, out);                                                  \
    } while (0)

/* Decision on the context byte at ctxp */
#define CAB_DECIDE(c, ctxp, out) do {                                                   \
        uint8_t *cp_ = (ctxp);                                                          \
        uint32_t sv_ = *cp_;                                                            \
        CAB_CORE(sv_, out);                                                             \
        *cp_ = (uint8_t)sv_;                                                            \
    } while (0)

/* 9.3.3.2.3 DecodeBypass */
#define CAB_BYPASS(c, out) do {                                                         \
        uint32_t fw_, bs_;                                                              \
        CAB_FETCH(fw_);                                                                 \
        bits--;                                                                         \
        bs_ = rng << bits;                                                              \
        (out) = (low >= bs_) ? 1 : 0;                                                   \
        low = (out) ? low - bs_ : low;                                                  \
        CAB_MERGE(fw_);                                                            \
    } while (0)

/* Byte-wise refill up to 16..23 bits; c->pad[0] counts zero bytes fed after c->end (saturating). */
static void cabac_refill(c64avc_cabac_t *c)
{
    while (c->bits_left <= 15) {
        uint32_t b;
        if (c->ptr < c->end) {
            b = *c->ptr++;
        } else {
            b = 0;
            if (c->pad[0] < 255u) {
                c->pad[0]++;
            }
        }
        c->low = (c->low << 8) | b;
        c->bits_left += 8;
    }
    if ((int32_t)c->pad[0] * 8 > c->bits_left) {
        c->overflow = 1;
    }
}

/* 9.3.1.2: codIRange = 510, codIOffset = read_bits(9). */
static void cabac_engine_start(c64avc_cabac_t *c, const uint8_t *p, const uint8_t *end)
{
    c->ptr = p;
    c->end = end;
    c->pad[0] = 0;
    c->range = 510;
    c->low = 0;
    c->bits_left = -9;          /* 4 bytes fetched -> bits_left = 23, codIOffset = low >> 23 */
    cabac_refill(c);
}

HOT_STATIC int cabac_consumed_past_end(const c64avc_cabac_t *c)
{
    return c->overflow || ((int32_t)c->pad[0] * 8 > c->bits_left);
}

/* floor(v / 16) without relying on implementation-defined >> of negative values */
static int floor_div16(int v)
{
    return (v >= 0) ? (v >> 4) : -((-v + 15) >> 4);
}

void c64avc_cabac_init(c64avc_cabac_t *c, const uint8_t *buf, uint32_t len,
                       int slice_type, int slice_qp, int cabac_init_idc)
{
    const int8_t (*tab)[2];
    int qp = slice_qp;
    int i;

    if (qp < 0) {
        qp = 0;
    } else if (qp > 51) {
        qp = 51;
    }
    if ((slice_type % 5) == SLICE_I) {
        tab = c64avc_cabac_init_i;
    } else {
        if (cabac_init_idc < 0 || cabac_init_idc > 2) {
            cabac_init_idc = 0;
        }
        tab = c64avc_cabac_init_p[cabac_init_idc];
    }

    /* 9.3.1.1 */
    for (i = 0; i < 460; i++) {
        int pre = floor_div16((int)tab[i][0] * qp) + (int)tab[i][1];
        if (pre < 1) {
            pre = 1;
        } else if (pre > 126) {
            pre = 126;
        }
        if (pre <= 63) {
            c->ctx[i] = (uint8_t)((63 - pre) << 1);             /* valMPS = 0 */
        } else {
            c->ctx[i] = (uint8_t)(((pre - 64) << 1) | 1);       /* valMPS = 1 */
        }
    }

    c->overflow = 0;
    c->sdram_ptr = 0;
    c->sdram_end = 0;
    c->l2_cur = 0;
    c->pad[1] = 0;
    cabac_engine_start(c, buf, buf + len);
}

/* 9.3.3.2.1 DecodeDecision (out-of-line form for rare syntax elements and for c64avc_dec.c) */
C64_HOT int c64avc_cabac_decode_decision(c64avc_cabac_t *c, uint8_t *ctx)
{
    CAB_LOCALS;
    int bin;

    CAB_LOAD(c);
    CAB_DECIDE(c, ctx, bin);
    CAB_SAVE(c);
    return bin;
}

/* 9.3.3.2.3 DecodeBypass */
C64_HOT int c64avc_cabac_decode_bypass(c64avc_cabac_t *c)
{
    CAB_LOCALS;
    int bin;

    CAB_LOAD(c);
    CAB_BYPASS(c, bin);
    CAB_SAVE(c);
    return bin;
}

#if defined(_TMS320C6X) && !defined(C64AVC_MV_C)
#define MV_ASM 1
#endif

/* The MB parser's entry (c64x/c64avc_cabac_mb.asm) and tail (c64x/c64avc_cabac_tail.asm) are hand-scheduled on
 * the DSP unless -DC64AVC_PARSE_C; the C versions below are the host build's and what the assembly follows. */
#if defined(MV_ASM) && !defined(C64AVC_PARSE_C)
#define PARSE_ASM 1
#endif

/* 9.3.3.2.2.3 DecodeTerminate: no renormalisation when 1 is decoded */
#if !defined(MV_ASM)
C64_HOT int c64avc_cabac_decode_terminate(c64avc_cabac_t *c)
{
    uint32_t scaled;

    c->range -= 2;
    scaled = c->range << c->bits_left;
    if (c->low >= scaled) {
        return 1;
    }
    if (c->range < 256u) {      /* range >= 254: at most one shift */
        c->range <<= 1;
        c->bits_left--;
        if (c->bits_left < 8) {
            cabac_refill(c);
        }
    }
    return 0;
}
#endif

#define DECISION(c, idx) c64avc_cabac_decode_decision((c), &(c)->ctx[(idx)])
#define BYPASS(c)        c64avc_cabac_decode_bypass(c)

/* ======================================================================================= */
/*                                  Syntax element decoders                                */
/* ======================================================================================= */

/* mb_type suffix for intra types (Table 9-36), I slice (ctxIdxOffset 3) or P-slice suffix (17).
 * Returns 0 = I_NxN, 1..24 = I_16x16_<pred>_<cbpC>_<cbpL>, 25 = I_PCM. */
HOT_STATIC int dec_mb_type_intra(c64avc_cabac_t *c, int intra_slice, int inc0)
{
    /* ctxIdx of bins 2..6 (bin 1 is the terminate), and the weight of each bin in mb_type 1..24; bin 3 is only
     * present when bin 2 (cbp chroma != 0) is 1 */
    static const uint8_t bctx[2][5] = {
        { CTX_MB_TYPE_P_INTRA + 1, CTX_MB_TYPE_P_INTRA + 2, CTX_MB_TYPE_P_INTRA + 2, CTX_MB_TYPE_P_INTRA + 3,
          CTX_MB_TYPE_P_INTRA + 3 },
        { CTX_MB_TYPE_I + 3, CTX_MB_TYPE_I + 4, CTX_MB_TYPE_I + 5, CTX_MB_TYPE_I + 6, CTX_MB_TYPE_I + 7 }
    };
    static const uint8_t bw[5] = { 12, 4, 4, 2, 1 };
    const uint8_t *ct = bctx[intra_slice ? 1 : 0];
    int t = 1, j, bin = 0;

    if (!DECISION(c, intra_slice ? CTX_MB_TYPE_I + inc0 : CTX_MB_TYPE_P_INTRA)) {
        return 0;
    }
    if (c64avc_cabac_decode_terminate(c)) {
        return 25;
    }
    for (j = 0; j < 5; j++) {
        if (j == 2 && !bin) {
            continue;
        }
        bin = DECISION(c, ct[j]);
        t += bin * bw[j];
    }
    return t;
}

/* ref_idx_l0: U binarisation, ctxIdxInc 0..3 / 4 / 5. Returns value or -1 if implausibly long. */
HOT_STATIC int dec_ref_idx(c64avc_cabac_t *c, int inc0)
{
    int ref = 0, idx = CTX_REF_IDX + inc0;

    while (DECISION(c, idx)) {
        if (++ref >= 32) {
            return -1;
        }
        idx = CTX_REF_IDX + ((ref == 1) ? 4 : 5);
    }
    return ref;
}

/* ======================================================================================= */
/*                                  Neighbour helpers                                      */
/* ======================================================================================= */

/* 32-bit load from any alignment, little-endian (byte 0 lowest) */
#if defined(_TMS320C6X)
#define LD4(p) ((uint32_t)_mem4((void *)(p)))
#else
static uint32_t ld4_host(const void *p)
{
    uint32_t w;
    memcpy(&w, p, 4);
    return w;
}
#define LD4(p) ld4_host(p)
#endif

/* Intra4x4PredMode / Intra8x8PredMode of a neighbouring MB's four edge 4x4s (8.3.1.1 / 8.3.2.1), one byte each
 * (edge index 0 in the low byte); 0xff where dcPredModePredictedFlag is set by this neighbour. */
HOT_STATIC uint32_t intra_mode_nb4(const c64avc_mb_nb_t *n, int constrained)
{
    if (!n) {
        return 0xffffffffu;
    }
    if (!(n->flags & MBF_INTRA)) {
        return constrained ? 0xffffffffu : 0x02020202u;
    }
    if (!(n->flags & MBF_INTRA_NXN)) {
        return 0x02020202u;
    }
    return LD4(n->intra_mode);
}

/*
 * absMvdComp of neighbours A and B of the 4x4 at (x, y) in the current MB (9.3.3.1.1.7), both components at
 * once: the mvd_abs pairs (x in the low byte) of A and B added as 16-bit words. Each byte is at most
 * MVD_ABS_CLAMP, so the sum cannot carry from the x byte into the y byte. Returns sum_x | sum_y << 8.
 */
#if defined(_TMS320C6X)
#define LD_PAIR(p) ((uint32_t)_mem2((void *)(p)))
#else
#define LD_PAIR(p) ((uint32_t)(p)[0] | ((uint32_t)(p)[1] << 8))
#endif
#if !defined(MV_ASM)
HOT_STATIC uint32_t amvd_pair(const c64avc_mb_t *mb, const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb,
                              int x, int y)
{
    uint32_t a = 0, b = 0;

    if (x > 0) {
        a = LD_PAIR(mb->mvd_abs[y * 4 + x - 1]);
    } else if (na && !(na->flags & (MBF_INTRA | MBF_SKIP))) {
        a = LD_PAIR(na->mvd_abs[y]);
    }
    if (y > 0) {
        b = LD_PAIR(mb->mvd_abs[(y - 1) * 4 + x]);
    } else if (nb && !(nb->flags & (MBF_INTRA | MBF_SKIP))) {
        b = LD_PAIR(nb->mvd_abs[x]);
    }
    return a + b;
}
#endif

/* ref_idx_l0 ctxIdxInc for the partition whose top-left 4x4 is at (x, y) (9.3.3.1.1.6) */
HOT_STATIC int ref_idx_inc(const int8_t *refs, const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb, int x, int y)
{
    int a, b;

    if (x > 0) {
        a = refs[y * 4 + x - 1] > 0;
    } else {
        a = na && !(na->flags & (MBF_INTRA | MBF_SKIP)) && na->ref_l0[y] > 0;
    }
    if (y > 0) {
        b = refs[(y - 1) * 4 + x] > 0;
    } else {
        b = nb && !(nb->flags & (MBF_INTRA | MBF_SKIP)) && nb->ref_l0[x] > 0;
    }
    return a + 2 * b;
}

/* ======================================================================================= */
/*                                  Residual                                               */
/* ======================================================================================= */

/* Clear n (multiple of 4) int16 coefficients */
#if defined(_TMS320C6X)
#define ZERO_COEFFS(p, n) do { int z_; for (z_ = 0; z_ < (n); z_ += 4) { _mem8((void *)&(p)[z_]) = 0; } } while (0)
#else
#define ZERO_COEFFS(p, n) do { int z_; for (z_ = 0; z_ < (n); z_++) { (p)[z_] = 0; } } while (0)
#endif

/*
 * The blocks of residual() in bitstream order (7.3.5.3, 4:2:0, frame MBs), one table for I_16x16 (luma 4x4
 * entries are Intra16x16ACLevel, ctxBlockCat 1) and one for other MBs (ctxBlockCat 2). Each entry carries its
 * ctxBlockCat constants: ctxIdx of coded_block_flag for ctxIdxInc 0 (0 = no flag: 4:2:0 8x8 blocks), the
 * significant / last / coeff_abs_level_minus1 bases (Tables 9-34, 9-40), the last scan position, the Min()
 * bound of the gt1 ctxIdxInc, the int16s cleared, and the scan (scan pos -> raster).
 * Neighbour flags for coded_block_flag live in two bordered bit grids: word 0 is luma, 5 x 5 with the left
 * neighbour column at x = -1 and the top row at y = -1 (k = 5 * (y + 1) + x + 1); word 1 holds the Cb and Cr
 * 3 x 3 grids (k = 9 * p + 3 * (y + 1) + x + 1) and three 2 x 2 DC grids (top, left, self) at bits 18..21 (luma),
 * 22..25 (Cb), 26..29 (Cr). condTermFlagA = bit sa = k - 1, condTermFlagB = bit sb = k - w.
 * When a block is coded, bit k = sa + 1 of its grid is set (all four 4x4s of an 8x8: k, k + 1, k + 5, k + 6).
 * The layout is also read by c64x/c64avc_cabac_res.asm (20 bytes on the C64x; the offsets are checked below).
 */
typedef struct res_blk {
    uint16_t cbf, sig, last, abs;   /* 0, 2, 4, 6 */
    uint16_t off;               /* 8: byte offset of the block's coefficients in c64avc_mb_t */
    uint8_t  word, sa, sb;      /* 10, 11, 12 */
    uint8_t  n1, gt1max, nzero; /* 13, 14, 15 */
    const uint8_t *scan;        /* 16 */
} res_blk_t;

#define CAT_DC_Y   (CTX_CBF + 0),  (CTX_SIG + 0),  (CTX_LAST + 0),  (CTX_ABS + 0)
#define CAT_AC_Y   (CTX_CBF + 4),  (CTX_SIG + 15), (CTX_LAST + 15), (CTX_ABS + 10)
#define CAT_4X4_Y  (CTX_CBF + 8),  (CTX_SIG + 29), (CTX_LAST + 29), (CTX_ABS + 20)
#define CAT_DC_C   (CTX_CBF + 12), (CTX_SIG + 44), (CTX_LAST + 44), (CTX_ABS + 30)
#define CAT_AC_C   (CTX_CBF + 16), (CTX_SIG + 47), (CTX_LAST + 47), (CTX_ABS + 39)
#define CAT_8X8_Y  0,              CTX_SIG_8X8,    CTX_LAST_8X8,    CTX_ABS_8X8
#define SHAPE_16   15, 4, 16, c64avc_zigzag_4x4
#define SHAPE_15   14, 4, 16, c64avc_zigzag_4x4 + 1
#define SHAPE_DC_C 3,  3, 4,  ident4
#define SHAPE_64   63, 4, 64, c64avc_zigzag_8x8

#define BLK(cat, word, k, w, off, shape) { cat, (uint16_t)(off), word, (uint8_t)((k) - 1), (uint8_t)((k) - (w)), shape }
#define KY(r)          (5 * ((r) >> 2) + ((r) & 3) + 6)
#define OFF_Y(r)       (offsetof(c64avc_mb_t, coeff_y) + (r) * 32u)
#define OFF_CB(b)      (offsetof(c64avc_mb_t, coeff_cb) + (b) * 32u)
#define OFF_CR(b)      (offsetof(c64avc_mb_t, coeff_cr) + (b) * 32u)
#define L4(r)          BLK(CAT_4X4_Y, 0, KY(r), 5, OFF_Y(r), SHAPE_16)
#define L4_I16(r)      BLK(CAT_AC_Y, 0, KY(r), 5, OFF_Y(r), SHAPE_15)
#define L8(b8, r)      BLK(CAT_8X8_Y, 0, KY(r), 5, OFF_Y((b8) * 4), SHAPE_64)
#define CB_AC(b)       BLK(CAT_AC_C, 1, 3 * ((b) >> 1) + ((b) & 1) + 4, 3, OFF_CB(b), SHAPE_15)
#define CR_AC(b)       BLK(CAT_AC_C, 1, 3 * ((b) >> 1) + ((b) & 1) + 13, 3, OFF_CR(b), SHAPE_15)

#define RES_BLK_TABLE(L) {                                                                          \
    BLK(CAT_DC_Y, 1, 21, 2, offsetof(c64avc_mb_t, dc_y), SHAPE_16),                                 \
    L(0), L(1), L(4), L(5), L(2), L(3), L(6), L(7), L(8), L(9), L(12), L(13), L(10), L(11), L(14), L(15), \
    L8(0, 0), L8(1, 2), L8(2, 8), L8(3, 10),                                                        \
    BLK(CAT_DC_C, 1, 25, 2, offsetof(c64avc_mb_t, dc_cb), SHAPE_DC_C),                              \
    BLK(CAT_DC_C, 1, 29, 2, offsetof(c64avc_mb_t, dc_cr), SHAPE_DC_C),                              \
    CB_AC(0), CB_AC(1), CB_AC(2), CB_AC(3), CR_AC(0), CR_AC(1), CR_AC(2), CR_AC(3) }

static const res_blk_t res_blk[2][31] = { RES_BLK_TABLE(L4), RES_BLK_TABLE(L4_I16) };

#if defined(_TMS320C6X) && !defined(C64AVC_RES_C)
/* c64x/c64avc_cabac_res.asm: the block loop of dec_residual() (from CAB_LOAD to CAB_SAVE) in C64x assembly
 * (compiled from linear assembly, c64avc_cabac_res.sa, not in this repo, then partly scheduled by hand).
 * g[0], g[1] are the flag grids in and out; aux = { cab_row, cab_tr, sig_inc_8x8, last_inc_8x8 }.
 * Returns 0 or C64AVC_ERR_BITSTREAM. */
extern int c64avc_res_c64x(c64avc_cabac_t *c, c64avc_mb_t *mb, uint32_t need, uint32_t *g,
                           const res_blk_t *tab, uint8_t *pos, const void *const *aux);
#define RES_ASM 1
typedef char res_blk_size_check[(sizeof(res_blk_t) == 20u && offsetof(res_blk_t, off) == 8u
                                 && offsetof(res_blk_t, word) == 10u && offsetof(res_blk_t, n1) == 13u
                                 && offsetof(res_blk_t, scan) == 16u) ? 1 : -1];
#endif
#if defined(RES_ASM) || defined(MV_ASM)
static const void *const res_aux[4] = { cab_row, cab_tr, sig_inc_8x8, last_inc_8x8 };
typedef char cabac_layout_check[(offsetof(c64avc_cabac_t, range) == 0u && offsetof(c64avc_cabac_t, low) == 4u
                                 && offsetof(c64avc_cabac_t, bits_left) == 8u && offsetof(c64avc_cabac_t, ptr) == 12u
                                 && offsetof(c64avc_cabac_t, end) == 16u && offsetof(c64avc_cabac_t, overflow) == 37u
                                 && offsetof(c64avc_cabac_t, pad) == 38u && offsetof(c64avc_cabac_t, ctx) == 40u) ? 1 : -1];
#endif

/* Index of the lowest set bit of x != 0 */
#if defined(_TMS320C6X)
#define LOW_BIT(x) (31u - (uint32_t)_lmbd(1u, (x) & (0u - (x))))
#elif defined(__GNUC__)
#define LOW_BIT(x) ((uint32_t)__builtin_ctz(x))
#else
static uint32_t low_bit_c(uint32_t x)
{
    uint32_t n = 0;
    while (!(x & 1u)) {
        x >>= 1;
        n++;
    }
    return n;
}
#define LOW_BIT(x) low_bit_c(x)
#endif

/* coded_block_flag condTermFlagN source bits of a neighbouring MB (9.3.3.1.1.9): unavailable -> cur_intra,
 * I_PCM -> 1, P_Skip -> 0, else the stored flags */
#define NB_FLAGS(n, field, all1) ((!(n)) ? (cur_intra ? (all1) : 0u)                          \
                                  : ((n)->flags & MBF_I_PCM) ? (all1)                         \
                                  : ((n)->flags & MBF_SKIP) ? 0u : (uint32_t)(n)->field)

/* residual( 0, 15 ) for 4:2:0 (7.3.5.3): coded_block_flag + residual_block_cabac() (7.3.5.3.3, 9.3.3.1.3) of
 * every block, with the engine in registers throughout. Levels go to the block's coefficients at the raster
 * position of each scan position; a block is cleared only when it is coded. */
#if defined(PARSE_ASM)
int dec_residual(c64avc_dec_t *dec, c64avc_mb_t *mb,             /* global: c64avc_cabac_tail.asm ends in it */
                 const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb, int cur_intra);
#endif
#if defined(PARSE_ASM) && defined(RES_ASM)
/*
 * c64x/c64avc_cabac_resw.asm is dec_residual() on the DSP: the C below up to c64avc_res_c64x() and after it, in
 * about 31 cycles (the C wrapper took 138). Its constants:
 *   need_c[cbp_chroma], need_l[cbp_luma]: need's chroma and (without transform_size_8x8_flag) luma bits;
 *   mask: the luma border flags of the left MB at bits 5 i + 3 after (flags & 15) * 0x8888;
 *   tab: res_blk[0] (res_blk[1] is 620 bytes on); aux: res_aux.
 */
#define DRES_ASM 1
#define NEED_L(l) (((((l) & 1) ? 0x000fu : 0u) | (((l) & 2) ? 0x00f0u : 0u)                       \
                    | (((l) & 4) ? 0x0f00u : 0u) | (((l) & 8) ? 0xf000u : 0u)) << 1)
typedef struct res_k {
    uint32_t need_c[3];         /* 0 */
    uint32_t mask;              /* 12 */
    const res_blk_t *tab;       /* 16 */
    uint32_t unused[3];         /* 20 */
    uint32_t need_l[16];        /* 32 */
    const void *aux[4];         /* 96 */
} res_k_t;
extern const res_k_t c64avc_res_k;
const res_k_t c64avc_res_k = {
    { 0u, 3u << 21, (3u << 21) | (0xffu << 23) }, 0x42108u, res_blk[0], { 0u, 0u, 0u },
    { NEED_L(0), NEED_L(1), NEED_L(2), NEED_L(3), NEED_L(4), NEED_L(5), NEED_L(6), NEED_L(7),
      NEED_L(8), NEED_L(9), NEED_L(10), NEED_L(11), NEED_L(12), NEED_L(13), NEED_L(14), NEED_L(15) },
    { cab_row, cab_tr, sig_inc_8x8, last_inc_8x8 }
};
#undef NEED_L
typedef char dres_layout_check[(offsetof(res_k_t, mask) == 12u && offsetof(res_k_t, tab) == 16u
                                && offsetof(res_k_t, need_l) == 32u && offsetof(res_k_t, aux) == 96u
                                && sizeof(res_blk[0]) == 620u
                                && offsetof(c64avc_mb_t, mb_type) == 6u && offsetof(c64avc_mb_t, transform_8x8) == 13u
                                && offsetof(c64avc_mb_t, cbp_luma) == 14u && offsetof(c64avc_mb_t, cbp_chroma) == 15u
                                && offsetof(c64avc_mb_t, cbf_y) == 164u && offsetof(c64avc_mb_t, nz_y) == 166u
                                && offsetof(c64avc_mb_t, cbf_cb) == 168u && offsetof(c64avc_mb_t, cbf_cr) == 169u
                                && offsetof(c64avc_mb_t, cbf_dc) == 170u
                                && offsetof(c64avc_mb_nb_t, cbf_y_edge) == 36u
                                && offsetof(c64avc_mb_nb_t, cbf_uv_edge) == 37u
                                && offsetof(c64avc_mb_nb_t, cbf_dc) == 39u && offsetof(c64avc_mb_nb_t, flags) == 40u
                                && offsetof(c64avc_dec_t, cabac) == 14196u && MB_I_16x16 == 2
                                && MBF_SKIP == 1u && MBF_I_PCM == 8u) ? 1 : -1];
#else
#if defined(PARSE_ASM)
C64_HOT int dec_residual(c64avc_dec_t *dec, c64avc_mb_t *mb,
                         const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb, int cur_intra)
#else
HOT_STATIC int dec_residual(c64avc_dec_t *dec, c64avc_mb_t *mb,
                        const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb, int cur_intra)
#endif
{
    c64avc_cabac_t *c = &dec->cabac;
#if !defined(RES_ASM)
    CAB_LOCALS;
    int bin;
#endif
    const int is_i16 = (mb->mb_type == MB_I_16x16);
    const uint32_t cbp_l = mb->cbp_luma;
    const uint32_t cbp_c = mb->cbp_chroma;
    uint32_t need, g0, g1, cbf_y, nz_y;
    uint8_t pos[64];

    /* blocks present: bit j = res_blk[j] */
    {
        uint32_t q = 0;
        if (!mb->transform_8x8) {
            q = ((cbp_l & 1u) ? 0x000fu : 0u) | ((cbp_l & 2u) ? 0x00f0u : 0u)
              | ((cbp_l & 4u) ? 0x0f00u : 0u) | ((cbp_l & 8u) ? 0xf000u : 0u);
            q <<= 1;
        } else {
            q = cbp_l << 17;
        }
        need = q | (is_i16 ? 1u : 0u) | (cbp_c ? (3u << 21) : 0u) | ((cbp_c == 2u) ? (0xffu << 23) : 0u);
    }

    /* neighbour borders of the flag grids */
    {
        const uint32_t ly = NB_FLAGS(na, cbf_y_edge, 0xfu), ty = NB_FLAGS(nb, cbf_y_edge, 0xfu);
        const uint32_t luv = NB_FLAGS(na, cbf_uv_edge, 0xfu), tuv = NB_FLAGS(nb, cbf_uv_edge, 0xfu);
        const uint32_t ldc = NB_FLAGS(na, cbf_dc, 7u), tdc = NB_FLAGS(nb, cbf_dc, 7u);
        g0 = ((ly & 1u) << 5) | ((ly & 2u) << 9) | ((ly & 4u) << 13) | ((ly & 8u) << 17) | ((ty & 0xfu) << 1);
        g1 = ((luv & 1u) << 3) | ((luv & 2u) << 5) | ((tuv & 3u) << 1)                 /* Cb */
           | ((luv & 4u) << 10) | ((luv & 8u) << 12) | ((tuv & 0xcu) << 8)             /* Cr */
           | ((tdc & 1u) << 19) | ((ldc & 1u) << 20)                                    /* luma DC */
           | ((tdc & 2u) << 22) | ((ldc & 2u) << 23)                                    /* Cb DC */
           | ((tdc & 4u) << 25) | ((ldc & 4u) << 26);                                   /* Cr DC */
    }

#if defined(RES_ASM)
    {
        uint32_t g[2];
        int e;
        g[0] = g0;
        g[1] = g1;
        e = c64avc_res_c64x(c, mb, need, g, res_blk[is_i16], pos, res_aux);
        if (e) {
            return e;
        }
        g0 = g[0];
        g1 = g[1];
    }
#else
#define CBF_INC(d) ((((((d)->word ? g1 : g0) >> (d)->sa) & 1u))                                         \
                    + (((((d)->word ? g1 : g0) >> (d)->sb) & 1u) << 1))
    CAB_LOAD(c);
    {
        const res_blk_t *const tab = res_blk[is_i16];
        while (need) {
            const res_blk_t *const d = &tab[LOW_BIT(need)];
            int16_t *const dst = (int16_t *)((uint8_t *)mb + d->off);
            uint8_t *CAB_RESTRICT const sig = &c->ctx[d->sig];
            uint8_t *CAB_RESTRICT const last = &c->ctx[d->last];
            uint8_t *CAB_RESTRICT const absc = &c->ctx[d->abs];
            const uint8_t *const scan = d->scan;
            const int n1 = d->n1;
            const int gt1max = d->gt1max;
            int nsig = 0, gt1 = 0;
            int i, k;

            need &= need - 1u;
            if (d->cbf) {
                CAB_DECIDE(c, &c->ctx[d->cbf + CBF_INC(d)], bin);
                if (!bin) {
                    continue;
                }
                if (d->word) {
                    g1 |= 1u << (d->sa + 1u);
                } else {
                    g0 |= 1u << (d->sa + 1u);
                }
            } else {
                g0 |= 0x63u << (d->sa + 1u);    /* the four 4x4s of the 8x8: k, k + 1, k + 5, k + 6 */
            }
            ZERO_COEFFS(dst, d->nzero);

            /*
             * Significance map. The inner do-while runs over insignificant positions; its only loop-carried
             * dependency is the engine state, so cl6x can software-pipeline it. A significant coefficient leaves it
             * for its last_significant_coeff_flag. Reaching n1 means coefficient n1 is significant (7.3.5.3.3).
             */
            i = 0;
            if (!d->cbf) {
                /* The next position's context is loaded before this one is decoded. When both use the same
                 * context (adjacent equal sig_inc_8x8 entries), the successor state of this decision is used. */
                uint32_t ss = sig[0], rs = cab_row[ss], ts = cab_tr[ss];
                for (;;) {
                    do {
                        const uint32_t ki = sig_inc_8x8[i];
                        const uint32_t kn = sig_inc_8x8[i + 1];
                        uint32_t sn = sig[kn];
                        uint32_t rn = cab_row[sn], tn = cab_tr[sn];
                        const uint32_t sm = ts & 0xffu, sl = ts >> 8;
                        const uint32_t rm = cab_row[sm], tm = cab_tr[sm], rl = cab_row[sl], tl = cab_tr[sl];
                        CAB_CORE_T(ss, rs, ts, bin);
                        sig[ki] = (uint8_t)ss;
                        if (kn == ki) {
                            sn = ss;
                            rn = (ss == sm) ? rm : rl;
                            tn = (ss == sm) ? tm : tl;
                        }
                        ss = sn;
                        rs = rn;
                        ts = tn;
                        i++;
                    } while (!bin && i < n1);
                    if (!bin) {
                        break;
                    }
                    pos[nsig++] = (uint8_t)(i - 1);
                    CAB_DECIDE(c, last + last_inc_8x8[i - 1], bin);
                    if (bin) {
                        goto levels;
                    }
                    if (i >= n1) {
                        break;
                    }
                }
            } else {
                /* ctxIdxInc = scan position; sig[i + 1] (at most sig[n1], an initialised context of the next
                 * syntax element) is loaded before position i is decoded */
                uint32_t ss = sig[0], rs = cab_row[ss], ts = cab_tr[ss];
                uint32_t ls = 0, lr = 0, lt = 0;
                for (;;) {
                    do {
                        uint32_t sn = sig[i + 1];
                        uint32_t rn = cab_row[sn], tn = cab_tr[sn];
                        ls = last[i];
                        lr = cab_row[ls];
                        lt = cab_tr[ls];
                        CAB_CORE_T(ss, rs, ts, bin);
                        sig[i] = (uint8_t)ss;
                        ss = sn;
                        rs = rn;
                        ts = tn;
                        i++;
                    } while (!bin && i < n1);
                    if (!bin) {
                        break;
                    }
                    pos[nsig++] = (uint8_t)(i - 1);
                    CAB_CORE_T(ls, lr, lt, bin);
                    last[i - 1] = (uint8_t)ls;
                    if (bin) {
                        goto levels;
                    }
                    if (i >= n1) {
                        break;
                    }
                }
            }
            pos[nsig++] = (uint8_t)n1;

        levels:
            /*
             * coeff_abs_level_minus1 (prefix TU cMax 14 + UEG0 suffix) and coeff_sign_flag, reverse scan order.
             * The first prefix bin uses ctxIdxInc idx = (numDecodAbsLevelGt1 ? 0 : Min(4, 1 + numDecodAbsLevelEq1)).
             * Both possible contexts of the next coefficient's first bin (after a 0: idx_a; after a 1: 0) and the
             * successor states of the current context (used when the next context is the same one) are loaded
             * before the current bin is decoded, so no context load sits on the engine's dependency chain.
             */
            {
                uint32_t s = absc[1], r = cab_row[s], t = cab_tr[s];
                int idx = 1;
                for (k = nsig - 1; k >= 0; k--) {
                    const int idx_a = (idx == 0) ? 0 : ((idx < 4) ? idx + 1 : 4);
                    const uint32_t sa = absc[idx_a], sb = absc[0];
                    const uint32_t ra = cab_row[sa], ta = cab_tr[sa], rb = cab_row[sb], tb = cab_tr[sb];
                    const uint32_t sm = t & 0xffu, sl = t >> 8;
                    const uint32_t rm = cab_row[sm], tm = cab_tr[sm], rl = cab_row[sl], tl = cab_tr[sl];
                    uint32_t rsu, tsu;
                    int a;
                    CAB_CORE_T(s, r, t, bin);
                    absc[idx] = (uint8_t)s;
                    rsu = (s == sm) ? rm : rl;      /* table words of the updated state */
                    tsu = (s == sm) ? tm : tl;
                    if (!bin) {
                        a = 1;
                        if (idx_a == idx) {
                            r = rsu;
                            t = tsu;
                        } else {
                            s = sa;
                            r = ra;
                            t = ta;
                        }
                        idx = idx_a;
                    } else {
                        /* prefix bins 1..13 on one context: successor states preloaded the same way */
                        uint8_t *const cg = absc + 5 + ((gt1 < gt1max) ? gt1 : gt1max);
                        uint32_t gs = *cg, gr = cab_row[gs], gt = cab_tr[gs];
                        if (idx == 0) {
                            r = rsu;
                            t = tsu;
                        } else {
                            s = sb;
                            r = rb;
                            t = tb;
                        }
                        idx = 0;
                        a = 2;
                        while (a < 15) {
                            const uint32_t gm = gt & 0xffu, gl = gt >> 8;
                            const uint32_t grm = cab_row[gm], gtm = cab_tr[gm], grl = cab_row[gl], gtl = cab_tr[gl];
                            CAB_CORE_T(gs, gr, gt, bin);
                            gr = (gs == gm) ? grm : grl;
                            gt = (gs == gm) ? gtm : gtl;
                            if (!bin) {
                                break;
                            }
                            a++;
                        }
                        *cg = (uint8_t)gs;
                        if (a >= 15) {
                            int j = 0;
                            int v = 1;
                            for (;;) {
                                CAB_BYPASS(c, bin);
                                if (!bin) {
                                    break;
                                }
                                if (++j > 22) {
                                    CAB_SAVE(c);
                                    return C64AVC_ERR_BITSTREAM;
                                }
                            }
                            while (j--) {
                                CAB_BYPASS(c, bin);
                                v = 2 * v + bin;
                            }
                            a = v + 14;     /* 15 + (2^j - 1 + bits) */
                            if (a > 32768) {
                                a = 32768;
                            }
                        }
                        gt1++;
                    }
                    CAB_BYPASS(c, bin);
                    dst[scan[pos[k]]] = (int16_t)(bin ? -a : ((a > 32767) ? 32767 : a));
                }
            }
        }
    }
#undef CBF_INC
    CAB_SAVE(c);
#endif

    cbf_y = ((g0 >> 6) & 0xfu) | (((g0 >> 11) & 0xfu) << 4) | (((g0 >> 16) & 0xfu) << 8)
          | (((g0 >> 21) & 0xfu) << 12);
    nz_y = (g1 & (1u << 21)) ? 0xffffu : cbf_y;  /* I_16x16 DC spreads into every 4x4 (intra: bS >= 3 anyway) */
    mb->cbf_y = (uint16_t)cbf_y;
    mb->nz_y = (uint16_t)nz_y;
    mb->cbf_cb = (uint8_t)(((g1 >> 4) & 3u) | (((g1 >> 7) & 3u) << 2));
    mb->cbf_cr = (uint8_t)(((g1 >> 13) & 3u) | (((g1 >> 16) & 3u) << 2));
    mb->cbf_dc = (uint8_t)(((g1 >> 21) & 1u) | (((g1 >> 25) & 1u) << 1) | (((g1 >> 29) & 1u) << 2));
    /* the MB's last syntax element is decoded: its status (c64avc_cabac_tail.asm ends in this function) */
    return cabac_consumed_past_end(c) ? C64AVC_ERR_BITSTREAM : C64AVC_OK;
}
#endif /* !DRES_ASM */

/* ======================================================================================= */
/*                                  Macroblock helpers                                     */
/* ======================================================================================= */

HOT_STATIC uint8_t chroma_qp_of(int qp_y, int offset)
{
    int q = qp_y + offset;
    if (q < 0) {
        q = 0;
    } else if (q > 51) {
        q = 51;
    }
    return c64avc_chroma_qp[q];
}

HOT_STATIC void set_mb_qp(c64avc_mb_t *mb, const c64avc_pps_t *pps, int qp_y)
{
    mb->qp_y = (uint8_t)qp_y;
    mb->qp_cb = chroma_qp_of(qp_y, pps->chroma_qp_index_offset);
    mb->qp_cr = chroma_qp_of(qp_y, pps->second_chroma_qp_index_offset);
}

/* QP_Y,PRED for the MBs that follow, with its two chroma QPs: they change only with a non-zero mb_qp_delta, so
 * an MB copies three bytes instead of clamping and looking up twice */
HOT_STATIC void set_cur_qp(c64avc_dec_t *dec, const c64avc_pps_t *pps, int qp_y)
{
    dec->cur_qp_y = (int8_t)qp_y;
    dec->cur_qp_cb = chroma_qp_of(qp_y, pps->chroma_qp_index_offset);
    dec->cur_qp_cr = chroma_qp_of(qp_y, pps->second_chroma_qp_index_offset);
}

#define MB_QP_FROM_CUR(mb, dec) do { (mb)->qp_y = (uint8_t)(dec)->cur_qp_y; (mb)->qp_cb = (dec)->cur_qp_cb; \
                                     (mb)->qp_cr = (dec)->cur_qp_cr; } while (0)

/* Start of a slice's data (7.4.5, 9.3.3.1.1.5): QP_Y,PRED = SliceQP_Y, no previous mb_qp_delta */
void c64avc_cabac_slice_start(c64avc_dec_t *dec, const c64avc_pps_t *pps)
{
    set_cur_qp(dec, pps, dec->sh.slice_qp_y);
    dec->last_mb_qp_delta_nz = 0;
    dec->cur_slice_i = (uint8_t)(dec->sh.slice_type == SLICE_I || dec->sh.slice_type == SLICE_I + 5);
}

/* Store n bytes (multiple of 8) of the 32-bit pattern w at p (any alignment) */
#if defined(_TMS320C6X)
#define FILL_BYTES(p, n, w) do { int f_; long long d_ = _itoll((w), (w)); \
        for (f_ = 0; f_ < (n); f_ += 8) { _mem8((void *)((uint8_t *)(p) + f_)) = d_; } } while (0)
#else
#define FILL_BYTES(p, n, w) do { int f_; for (f_ = 0; f_ < (n); f_++) { \
        ((uint8_t *)(p))[f_] = (uint8_t)(w); } } while (0)
#endif

/*
 * Per-MB defaults. Coefficient arrays are not cleared here: dec_res_block() clears each block it decodes, and
 * recon (c64avc_intra.c, c64avc_mc.c) reads a block only when its cbf_y / cbf_cb / cbf_cr / cbf_dc bit (or, with
 * the 8x8 transform, its cbp_luma bit, which always has its block decoded) is set.
 */
#if defined(MV_ASM)
extern void c64avc_mb_reset_c64x(c64avc_mb_t *mb);
typedef char mb_reset_layout_check[(offsetof(c64avc_mb_t, sub_mb_type) == 7u
                                    && offsetof(c64avc_mb_t, cbp_chroma) == 15u
                                    && offsetof(c64avc_mb_t, qp_y) == 16u
                                    && offsetof(c64avc_mb_t, intra4x4_mode) == 19u
                                    && offsetof(c64avc_mb_t, mv_l0) == 36u
                                    && offsetof(c64avc_mb_t, ref_l0) == 100u
                                    && offsetof(c64avc_mb_t, dpb_slot) == 116u
                                    && offsetof(c64avc_mb_t, mvd_abs) == 132u
                                    && offsetof(c64avc_mb_t, cbf_y) == 164u
                                    && offsetof(c64avc_mb_t, flags) == 171u) ? 1 : -1];
typedef char nb_mv_layout_check[(offsetof(c64avc_mb_nb_t, mvd_abs) == 24u
                                 && offsetof(c64avc_mb_nb_t, flags) == 40u) ? 1 : -1];
#define mb_reset(mb) c64avc_mb_reset_c64x(mb)
#else
HOT_STATIC void mb_reset(c64avc_mb_t *mb)
{
    mb->sub_mb_type[0] = mb->sub_mb_type[1] = mb->sub_mb_type[2] = mb->sub_mb_type[3] = 0;
    mb->i16_pred_mode = 0;
    mb->chroma_pred_mode = 0;
    mb->transform_8x8 = 0;
    mb->cbp_luma = 0;
    mb->cbp_chroma = 0;
    mb->cbf_y = 0;
    mb->nz_y = 0;
    mb->cbf_cb = 0;
    mb->cbf_cr = 0;
    mb->cbf_dc = 0;
    mb->flags = 0;
    FILL_BYTES(mb->intra4x4_mode, 16, 0x02020202u);
    FILL_BYTES(mb->mv_l0, 64, 0u);
    FILL_BYTES(mb->ref_l0, 16, 0xffffffffu);
    FILL_BYTES(mb->dpb_slot, 16, 0xffffffffu);
    FILL_BYTES(mb->mvd_abs, 32, 0u);
}
#endif

/*
 * Partition fills, a row of the 4x4 grid at a time: a w4-wide row is w4 bytes of ref_l0 / dpb_slot, 2 * w4 of
 * mvd_abs and 4 * w4 of mv_l0. PUTn stores the first n bytes (in memory order) of the repeated 4-byte pattern w at
 * p (any alignment; c64avc_mb_t is only 2-byte aligned). The rows are unrolled and predicated on h4, the width
 * picks one of three store sets, so there is no loop.
 */
#if defined(_TMS320C6X)
#define PUT2(p, w) (_mem2((void *)(p)) = (uint16_t)(w))
#define PUT4(p, w) (_mem4((void *)(p)) = (uint32_t)(w))
#define PUT8(p, w) (_mem8((void *)(p)) = _itoll((w), (w)))
#else
static void put_rep(void *p, uint32_t w, int n)
{
    uint8_t b[8];
    memcpy(b, &w, 4);
    memcpy(b + 4, &w, 4);
    memcpy(p, b, (size_t)n);
}
#define PUT2(p, w) put_rep((p), (w), 2)
#define PUT4(p, w) put_rep((p), (w), 4)
#define PUT8(p, w) put_rep((p), (w), 8)
#endif

/* Fill a w4 x h4 rectangle of 4x4s starting at raster r0 with ref / DPB slot */
HOT_STATIC void fill_ref(c64avc_mb_t *mb, int r0, int w4, int h4, int ref, int slot)
{
    const uint32_t rw = (uint32_t)(uint8_t)ref * 0x01010101u, sw = (uint32_t)(uint8_t)slot * 0x01010101u;
    int8_t *const rp = &mb->ref_l0[r0];
    int8_t *const sp = &mb->dpb_slot[r0];
    int y;

    if (w4 == 4) {
        for (y = 0; y < 4; y++) {
            if (y < h4) {
                PUT4(rp + 4 * y, rw);
                PUT4(sp + 4 * y, sw);
            }
        }
    } else if (w4 == 2) {
        for (y = 0; y < 4; y++) {
            if (y < h4) {
                PUT2(rp + 4 * y, rw);
                PUT2(sp + 4 * y, sw);
            }
        }
    } else {
        for (y = 0; y < 4; y++) {
            if (y < h4) {
                rp[4 * y] = (int8_t)ref;
                sp[4 * y] = (int8_t)slot;
            }
        }
    }
}

HOT_STATIC void fill_mv(c64avc_mb_t *mb, int r0, int w4, int h4, int mvx, int mvy, int amx, int amy)
{
    uint32_t mw, aw;
    uint8_t *const mp = (uint8_t *)&mb->mv_l0[r0][0];
    uint8_t *const ap = &mb->mvd_abs[r0][0];
    int y;

    if (amx > MVD_ABS_CLAMP) {
        amx = MVD_ABS_CLAMP;
    }
    if (amy > MVD_ABS_CLAMP) {
        amy = MVD_ABS_CLAMP;
    }
#if defined(_TMS320C6X)
    /* little-endian: x / amx at the lower address */
    mw = _pack2((uint32_t)mvy, (uint32_t)mvx);
    aw = (uint32_t)amx | ((uint32_t)amy << 8);
    aw = _pack2(aw, aw);
#else
    {
        int16_t mv[2];
        uint8_t am[4];
        mv[0] = (int16_t)mvx;
        mv[1] = (int16_t)mvy;
        am[0] = am[2] = (uint8_t)amx;
        am[1] = am[3] = (uint8_t)amy;
        memcpy(&mw, mv, 4);
        memcpy(&aw, am, 4);
    }
#endif
    if (w4 == 4) {
        for (y = 0; y < 4; y++) {
            if (y < h4) {
                PUT8(mp + 16 * y, mw);
                PUT8(mp + 16 * y + 8, mw);
                PUT8(ap + 8 * y, aw);
            }
        }
    } else if (w4 == 2) {
        for (y = 0; y < 4; y++) {
            if (y < h4) {
                PUT8(mp + 16 * y, mw);
                PUT4(ap + 8 * y, aw);
            }
        }
    } else {
        for (y = 0; y < 4; y++) {
            if (y < h4) {
                PUT4(mp + 16 * y, mw);
                PUT2(ap + 8 * y, aw);
            }
        }
    }
}

/* ======================================================================================= */
/*                     Motion vector prediction (8.4.1.3, P_Skip 8.4.1.1)                  */
/* ======================================================================================= */

/*
 * The neighbours of every partition of an inter MB in one bordered grid: column x = -1..4, row y = -1..3 in 4x4
 * units, cell (x, y) at MVP_CELL(x, y). Row -1 holds the top-left MB's bottom-right 4x4, the top MB's bottom row
 * and the top-right MB's bottom-left 4x4; column -1 the left MB's right column. A cell is
 *   ref -2, mv 0: not available (outside the picture or the slice, column 4 below row -1, or a 4x4 of the
 *                 current MB not decoded yet: dec_part_mv() fills each partition after predicting it, and the
 *                 partitions come in decoding order, which equals the availability rule of 6.4.11.7);
 *   ref -1, mv 0: available but intra;
 *   ref >= 0:     ref_idx_l0 and its MV.
 * MVs are packed: x in the low half, y in the high half.
 */
#define MVP_NA (-2)
#define MVP_CELL(x, y) (((y) + 1) * 8 + (x) + 1)

typedef struct {
    uint32_t mv[40];
    int8_t   ref[40];
} mvp_grid_t;

#if defined(_TMS320C6X)
#define LD_MV(p) ((uint32_t)_mem4((void *)(p)))
#else
static uint32_t ld_mv_host(const int16_t *p)
{
    return (uint32_t)(uint16_t)p[0] | ((uint32_t)(uint16_t)p[1] << 16);
}
#define LD_MV(p) ld_mv_host(p)
#endif

#if defined(MV_ASM)
extern void c64avc_mvp_grid_init_c64x(mvp_grid_t *g, const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb,
                                      const c64avc_mb_nb_t *tl, const c64avc_mb_nb_t *tr);
typedef char nb_mvp_layout_check[(offsetof(c64avc_mb_nb_t, mv_l0) == 0u
                                  && offsetof(c64avc_mb_nb_t, ref_l0) == 16u) ? 1 : -1];
#else
static void mvp_set_nb(mvp_grid_t *g, int cell, const c64avc_mb_nb_t *n, int i)
{
    const int r = n->ref_l0[i];
    g->ref[cell] = (int8_t)r;
    g->mv[cell] = (r >= 0) ? LD_MV(n->mv_l0[i]) : 0u;
}
#endif

/* Neighbour availability as in c64avc_parse_mb_cabac(): na / nb are the left / top MB when in the slice */
HOT_STATIC void mvp_grid_init(const c64avc_dec_t *dec, uint32_t mb_x, uint32_t mb_y,
                              const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb, mvp_grid_t *g)
{
    const uint16_t sid = dec->cur_slice_id;
#if defined(MV_ASM)
    const c64avc_mb_nb_t *tl = (mb_y > 0u && mb_x > 0u && dec->top_mb[mb_x - 1u].slice_id == sid)
                               ? &dec->top_mb[mb_x - 1u] : 0;
    const c64avc_mb_nb_t *tr = (mb_y > 0u && mb_x + 1u < (uint32_t)dec->cur_mb_w
                                && dec->top_mb[mb_x + 1u].slice_id == sid)
                               ? &dec->top_mb[mb_x + 1u] : 0;
    c64avc_mvp_grid_init_c64x(g, na, nb, tl, tr);
#else
    int i;

    FILL_BYTES(g->mv, 160, 0u);
    FILL_BYTES(g->ref, 40, 0xfefefefeu);
    if (na) {
        for (i = 0; i < 4; i++) {
            mvp_set_nb(g, MVP_CELL(-1, i), na, i);
        }
    }
    if (nb) {
        for (i = 0; i < 4; i++) {
            mvp_set_nb(g, MVP_CELL(i, -1), nb, i);
        }
    }
    if (mb_y > 0u) {
        if (mb_x > 0u && dec->top_mb[mb_x - 1u].slice_id == sid) {
            mvp_set_nb(g, MVP_CELL(-1, -1), &dec->top_mb[mb_x - 1u], 3);
        }
        if (mb_x + 1u < (uint32_t)dec->cur_mb_w && dec->top_mb[mb_x + 1u].slice_id == sid) {
            mvp_set_nb(g, MVP_CELL(4, -1), &dec->top_mb[mb_x + 1u], 0);
        }
    }
#endif
}

/* Median of each half (8.4.1.3.1) */
static uint32_t mvp_median(uint32_t a, uint32_t b, uint32_t c)
{
#if defined(_TMS320C6X)
    return (uint32_t)_max2((int)_min2((int)a, (int)b), (int)_min2((int)_max2((int)a, (int)b), (int)c));
#else
    uint32_t out = 0;
    int h;
    for (h = 0; h < 32; h += 16) {
        const int va = (int16_t)(a >> h), vb = (int16_t)(b >> h), vc = (int16_t)(c >> h);
        const int lo = (va < vb) ? va : vb, hi = (va < vb) ? vb : va;
        const int m = (hi < vc) ? hi : vc;
        out |= (uint32_t)(uint16_t)((lo > m) ? lo : m) << h;
    }
    return out;
#endif
}

/*
 * 8.4.1.3: mvpLX of the partition whose top-left 4x4 is (bx, by), bw4 4x4s wide, with refIdxLX ref, given
 * neighbours A (left), B (above), C (above right, D above left when C is not available).
 */
static uint32_t mvp_predict(int ra, int rb, int rc, uint32_t ma, uint32_t mb, uint32_t mc, int ref)
{
    int n;

    if (rb == MVP_NA && rc == MVP_NA && ra != MVP_NA) {
        return ma;
    }
    n = (ra == ref) + (rb == ref) + (rc == ref);
    if (n == 1) {
        return (ra == ref) ? ma : ((rb == ref) ? mb : mc);
    }
    return mvp_median(ma, mb, mc);
}

#if !defined(MV_ASM)
HOT_STATIC uint32_t mvp_partition(const mvp_grid_t *g, int mb_type, int r0, int bw4, int ref)
{
    const int bx = r0 & 3, by = r0 >> 2;
    const int ia = MVP_CELL(bx - 1, by), ib = MVP_CELL(bx, by - 1);
    int ic = MVP_CELL(bx + bw4, by - 1);
    const int ra = g->ref[ia], rb = g->ref[ib];
    int rc;

    if (g->ref[ic] == MVP_NA) {
        ic = MVP_CELL(bx - 1, by - 1);
    }
    rc = g->ref[ic];
    /* directional prediction of 16x8 and 8x16 (a match implies the neighbour is available) */
    if (mb_type == MB_P_16x8) {
        if (r0 == 0 && rb == ref) {
            return g->mv[ib];
        }
        if (r0 == 8 && ra == ref) {
            return g->mv[ia];
        }
    } else if (mb_type == MB_P_8x16) {
        if (r0 == 0 && ra == ref) {
            return g->mv[ia];
        }
        if (r0 == 2 && rc == ref) {
            return g->mv[ic];
        }
    }
    return mvp_predict(ra, rb, rc, g->mv[ia], g->mv[ib], g->mv[ic], ref);
}

/* Fill the partition's cells after its MV is known, making them available to the later partitions. A grid row
 * is w4 bytes of ref and w4 words of mv; rows are unrolled and predicated on h4 as in fill_mv(). */
HOT_STATIC void mvp_fill(mvp_grid_t *g, int r0, int w4, int h4, int ref, uint32_t mv)
{
    const int c0 = MVP_CELL(r0 & 3, r0 >> 2);
    const uint32_t rw = (uint32_t)(uint8_t)ref * 0x01010101u;
    int8_t *const rp = &g->ref[c0];
    uint8_t *const mp = (uint8_t *)&g->mv[c0];
    int y;

    if (w4 == 4) {
        for (y = 0; y < 4; y++) {
            if (y < h4) {
                PUT4(rp + 8 * y, rw);
                PUT8(mp + 32 * y, mv);
                PUT8(mp + 32 * y + 8, mv);
            }
        }
    } else if (w4 == 2) {
        for (y = 0; y < 4; y++) {
            if (y < h4) {
                PUT2(rp + 8 * y, rw);
                PUT8(mp + 32 * y, mv);
            }
        }
    } else {
        for (y = 0; y < 4; y++) {
            if (y < h4) {
                rp[8 * y] = (int8_t)ref;
                PUT4(mp + 32 * y, mv);
            }
        }
    }
}
#endif

/* 8.4.1.1: P_Skip mvL0 (refIdxL0 0, 16x16); na / nb as in c64avc_parse_mb_cabac() */
HOT_STATIC uint32_t mvp_pskip(const c64avc_dec_t *dec, uint32_t mb_x,
                              const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb)
{
    const uint16_t sid = dec->cur_slice_id;
    const c64avc_mb_nb_t *nc;
    int ra, rb, rc;
    uint32_t ma, mb, mc;

    if (!na || !nb) {
        return 0u;
    }
    ra = na->ref_l0[0];
    rb = nb->ref_l0[0];
    ma = (ra >= 0) ? LD_MV(na->mv_l0[0]) : 0u;
    mb = (rb >= 0) ? LD_MV(nb->mv_l0[0]) : 0u;
    if ((ra == 0 && ma == 0u) || (rb == 0 && mb == 0u)) {
        return 0u;
    }
    /* C: top-right MB's bottom-left 4x4, else D: top-left MB's bottom-right 4x4 (mb_y > 0 as nb exists) */
    rc = MVP_NA;
    mc = 0u;
    if (mb_x + 1u < (uint32_t)dec->cur_mb_w && dec->top_mb[mb_x + 1u].slice_id == sid) {
        nc = &dec->top_mb[mb_x + 1u];
        rc = nc->ref_l0[0];
        mc = (rc >= 0) ? LD_MV(nc->mv_l0[0]) : 0u;
    } else if (mb_x > 0u && dec->top_mb[mb_x - 1u].slice_id == sid) {
        nc = &dec->top_mb[mb_x - 1u];
        rc = nc->ref_l0[3];
        mc = (rc >= 0) ? LD_MV(nc->mv_l0[3]) : 0u;
    }
    return mvp_predict(ra, rb, rc, ma, mb, mc, 0);
}

#if defined(MV_ASM)
extern int c64avc_dec_part_mv_c64x(c64avc_cabac_t *c, c64avc_mb_t *mb, mvp_grid_t *g,
                                   const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb,
                                   uint32_t rwhr, uint32_t slot_mbt, const void *const *aux);
typedef char mvp_grid_layout_check[(offsetof(mvp_grid_t, mv) == 0u
                                    && offsetof(mvp_grid_t, ref) == 160u) ? 1 : -1];
#endif

/* mvd_l0 for one (sub-)partition, then MV prediction and fill */
HOT_STATIC int dec_part_mv(c64avc_dec_t *dec, c64avc_mb_t *mb, mvp_grid_t *g,
                       const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb,
                       int r0, int w4, int h4, int ref)
{
#if defined(MV_ASM)
    const uint32_t rwhr = (uint32_t)r0 | ((uint32_t)w4 << 8) | ((uint32_t)h4 << 16) | ((uint32_t)ref << 24);
    const uint32_t slot_mbt = (uint32_t)dec->dpb.ref_list_l0[ref] | ((uint32_t)mb->mb_type << 8);
    return c64avc_dec_part_mv_c64x(&dec->cabac, mb, g, na, nb, rwhr, slot_mbt, res_aux);
#else
    c64avc_cabac_t *c = &dec->cabac;
    CAB_LOCALS;
    const int x = r0 & 3, y = r0 >> 2;
    int mvd[2], comp;
    int mvdx, mvdy;
    uint32_t pmv;
    int16_t mvx, mvy;

    /* mvd_l0[0], mvd_l0[1]: UEG3, signedValFlag = 1, uCoff = 9 (9.3.2.3), the engine in registers for both */
    uint32_t amvd2 = amvd_pair(mb, na, nb, x, y);

    CAB_LOAD(c);
    for (comp = 0; comp < 2; comp++) {
        const int base = comp ? CTX_MVD_Y : CTX_MVD_X;
        const int amvd = (int)(amvd2 & 0xffu);
        uint8_t *ctx = &c->ctx[base + ((amvd < 3) ? 0 : ((amvd <= 32) ? 1 : 2))];
        int v = 0, bin;

        CAB_DECIDE(c, ctx, bin);
        if (bin) {
            /* TU prefix bins 1..8: ctxIdxInc 3, 4, 5, 6, 6, ... */
            v = 1;
            ctx = &c->ctx[base + 3];
            for (;;) {
                CAB_DECIDE(c, ctx, bin);
                if (!bin) {
                    break;
                }
                if (v < 4) {
                    ctx++;
                }
                if (++v >= 9) {
                    break;
                }
            }
            if (v >= 9) {
                int k = 3;
                for (;;) {
                    CAB_BYPASS(c, bin);
                    if (!bin) {
                        break;
                    }
                    v += 1 << k;
                    if (++k > 24) {
                        CAB_SAVE(c);
                        return C64AVC_ERR_BITSTREAM;
                    }
                }
                while (k--) {
                    CAB_BYPASS(c, bin);
                    v += bin << k;
                }
            }
            CAB_BYPASS(c, bin);
            if (bin) {
                v = -v;
            }
        }
        mvd[comp] = v;
        amvd2 >>= 8;
    }
    CAB_SAVE(c);
    mvdx = mvd[0];
    mvdy = mvd[1];
    fill_ref(mb, r0, w4, h4, ref, dec->dpb.ref_list_l0[ref]);
    pmv = mvp_partition(g, mb->mb_type, r0, w4, ref);
    mvx = (int16_t)((int16_t)pmv + mvdx);
    mvy = (int16_t)((int16_t)(pmv >> 16) + mvdy);
    mvp_fill(g, r0, w4, h4, ref, (uint32_t)(uint16_t)mvx | ((uint32_t)(uint16_t)mvy << 16));
    fill_mv(mb, r0, w4, h4, mvx, mvy, (mvdx < 0) ? -mvdx : mvdx, (mvdy < 0) ? -mvdy : mvdy);
    return 0;
#endif
}

/* Check a decoded ref_idx_l0 against the active list */
HOT_STATIC int check_ref(const c64avc_dec_t *dec, int ref)
{
    if (ref < 0 || ref >= (int)dec->sh.num_ref_idx_l0_active) {
        return C64AVC_ERR_CORRUPT;
    }
    if (ref >= (int)dec->dpb.ref_list_l0_len) {
        return C64AVC_ERR_NO_REF;
    }
    return 0;
}

/* I_PCM: pcm_alignment_zero_bits + 384 raw samples, then re-init of the decoding engine (9.3.1.2). Rare, so kept
 * out of c64avc_parse_mb_cabac(), whose code is in L2 (cl6x inlined it, with cabac_refill, for ~1 KB). */
#if defined(_TMS320C6X)
#pragma FUNC_CANNOT_INLINE(parse_pcm)
#endif
static int parse_pcm(c64avc_dec_t *dec, c64avc_mb_t *mb, const c64avc_pps_t *pps, uint32_t mb_x)
{
    c64avc_cabac_t *c = &dec->cabac;
    c64avc_l2scr_t *scr = dec->scr;
    uint32_t back = (uint32_t)c->bits_left >> 3;   /* whole fetched bytes not consumed */
    uint32_t zeros = c->pad[0];
    const uint8_t *p;
    uint32_t x, y;
    int i;

    if (zeros > back) {
        c->overflow = 1;
        return C64AVC_ERR_BITSTREAM;
    }
    p = c->ptr - (back - zeros);                    /* first byte after the aligned CABAC bits */
    if ((uint32_t)(c->end - p) < 384u) {
        c->overflow = 1;
        return C64AVC_ERR_BITSTREAM;
    }
    for (y = 0; y < 16; y++) {
        uint8_t *d = &scr->row_y[y][mb_x * 16u];
        for (x = 0; x < 16; x++) {
            d[x] = *p++;
        }
    }
    for (y = 0; y < 8; y++) {
        uint8_t *d = &scr->row_uv[y][mb_x * 16u];
        for (x = 0; x < 8; x++) {
            d[2 * x] = *p++;                        /* Cb */
        }
    }
    for (y = 0; y < 8; y++) {
        uint8_t *d = &scr->row_uv[y][mb_x * 16u];
        for (x = 0; x < 8; x++) {
            d[2 * x + 1] = *p++;                    /* Cr */
        }
    }
    cabac_engine_start(c, p, c->end);

    mb->mb_type = MB_I_PCM;
    mb->flags = MBF_INTRA | MBF_I_PCM;
    /* CABAC neighbour semantics of I_PCM: all cbp / coded_block_flag bits set */
    mb->cbp_luma = 15;
    mb->cbp_chroma = 2;
    mb->cbf_y = 0xffffu;
    mb->cbf_cb = 0xf;
    mb->cbf_cr = 0xf;
    mb->cbf_dc = 7;
    mb->nz_y = 0xffffu;
    for (i = 0; i < 16; i++) {
        mb->intra4x4_mode[i] = 2;
    }
    /* Deblocking uses qPp = 0 for I_PCM (8.7.2.2); QP_Y,PRED for the next MB stays dec->cur_qp_y */
    set_mb_qp(mb, pps, 0);
    dec->last_mb_qp_delta_nz = 0;
    return cabac_consumed_past_end(c) ? C64AVC_ERR_BITSTREAM : C64AVC_OK;
}

/* Partitions as (raster index of the top-left 4x4, width, height in 4x4s): P_L0_16x16, P_L0_L0_16x8, P_L0_L0_8x16,
 * and the four 8x8s of P_8x8 */
static const uint8_t mb_part_tab[4][4][3] = {
    { { 0, 4, 4 } },
    { { 0, 4, 2 }, { 8, 4, 2 } },
    { { 0, 2, 4 }, { 2, 2, 4 } },
    { { 0, 2, 2 }, { 2, 2, 2 }, { 8, 2, 2 }, { 10, 2, 2 } }
};
/* Sub-macroblock partitions of P_L0_8x8, P_L0_8x4, P_L0_4x8, P_L0_4x4, relative to the 8x8 */
static const uint8_t sub_part_tab[4][4][3] = {
    { { 0, 2, 2 } },
    { { 0, 2, 1 }, { 4, 2, 1 } },
    { { 0, 1, 2 }, { 1, 1, 2 } },
    { { 0, 1, 1 }, { 1, 1, 1 }, { 4, 1, 1 }, { 5, 1, 1 } }
};
static const uint8_t sub_part_n[4] = { 1, 2, 2, 4 };

/* ======================================================================================= */
/*                                  Macroblock layer                                       */
/* ======================================================================================= */

/*
 * The engine is in registers (CAB_LOCALS) for the frequent syntax elements decoded here: mb_skip_flag, the P mb_type
 * prefix, sub_mb_type, the intra prediction modes, intra_chroma_pred_mode, coded_block_pattern, transform_size_8x8_flag
 * and mb_qp_delta. Each is one CAB_DECIDE site (loops where a syntax element has several bins), to keep the code
 * small. Around every call that decodes from c (dec_mb_type_intra, dec_ref_idx, dec_part_mv, dec_residual,
 * parse_pcm), the state is saved to c and loaded again after.
 */
#define DEC_IN(idx, out) CAB_DECIDE(c, &c->ctx[(idx)], out)

/*
 * The entry c64avc_parse_mb_cabac() is hand-scheduled on the DSP (c64x/c64avc_cabac_mb.asm) unless
 * -DC64AVC_PARSE_C; it reads these fields at fixed offsets.
 */
#if defined(PARSE_ASM)
typedef char parse_asm_layout_check[(offsetof(c64avc_dec_t, top_mb) == 10244u
                                     && offsetof(c64avc_dec_t, left_mb) == 14084u
                                     && offsetof(c64avc_dec_t, last_mb_qp_delta_nz) == 14183u
                                     && offsetof(c64avc_dec_t, cur_qp_y) == 14184u
                                     && offsetof(c64avc_dec_t, cur_slice_id) == 14186u
                                     && offsetof(c64avc_dec_t, cur_mb_w) == 14190u
                                     && offsetof(c64avc_dec_t, cur_qp_cb) == 14194u
                                     && offsetof(c64avc_dec_t, cur_qp_cr) == 14195u
                                     && offsetof(c64avc_dec_t, cabac) == 14196u
                                     && offsetof(c64avc_dec_t, dpb.ref_list_l0) == 14936u
                                     && offsetof(c64avc_dec_t, dpb.ref_list_l0_len) == 14952u
                                     && offsetof(c64avc_dec_t, cur_slice_i) == 14995u
                                     && offsetof(c64avc_cabac_t, range) == 0u
                                     && offsetof(c64avc_cabac_t, low) == 4u
                                     && offsetof(c64avc_cabac_t, bits_left) == 8u
                                     && offsetof(c64avc_cabac_t, ptr) == 12u
                                     && offsetof(c64avc_cabac_t, end) == 16u
                                     && offsetof(c64avc_cabac_t, overflow) == 37u
                                     && offsetof(c64avc_cabac_t, pad) == 38u
                                     && offsetof(c64avc_cabac_t, ctx) == 40u
                                     && CTX_MB_SKIP_P == 11
                                     && sizeof(c64avc_mb_nb_t) == 48u
                                     && offsetof(c64avc_mb_nb_t, mv_l0) == 0u
                                     && offsetof(c64avc_mb_nb_t, ref_l0) == 16u
                                     && offsetof(c64avc_mb_nb_t, flags) == 40u
                                     && offsetof(c64avc_mb_nb_t, slice_id) == 44u
                                     && offsetof(c64avc_mb_t, mb_x) == 0u
                                     && offsetof(c64avc_mb_t, mb_y) == 2u
                                     && offsetof(c64avc_mb_t, mb_idx) == 4u
                                     && offsetof(c64avc_mb_t, mb_type) == 6u
                                     && MB_P_SKIP == 4 && MBF_SKIP == 1u
                                     && C64AVC_OK == 0 && C64AVC_ERR_BITSTREAM == -3) ? 1 : -1];
#endif

/*
 * Everything after mb_skip_flag = 0 (P slices) or from mb_type on (I slices). The caller has done mb_reset() and
 * stored mb_x / mb_y / mb_idx.
 */
#if defined(_TMS320C6X)
#pragma FUNC_CANNOT_INLINE(c64avc_parse_mb_rest)
#endif
C64_HOT int c64avc_parse_mb_rest(c64avc_dec_t *dec, c64avc_mb_t *mb, const c64avc_mb_nb_t *na,
                                 const c64avc_mb_nb_t *nb, uint32_t mb_x, uint32_t mb_y)
{
    c64avc_cabac_t *c = &dec->cabac;
    CAB_LOCALS;
    const c64avc_pps_t *pps = &dec->pps[dec->active_pps];
    const int constrained = dec->cur_cip;
    int itype = -1;             /* intra mb_type 0..25 (Table 7-11) or -1 for inter */
    int cur_intra;
    int e, i, bin;

    /* ---------------- mb_type ---------------- */
    if (!dec->cur_slice_i) {
        CAB_LOAD(c);
        DEC_IN(CTX_MB_TYPE_P + 0, bin);
        if (!bin) {
            /* 0 0 0: P_L0_16x16, 0 0 1: P_8x8, 0 1 1: P_L0_L0_16x8, 0 1 0: P_L0_L0_8x16 */
            int b1, b2;
            DEC_IN(CTX_MB_TYPE_P + 1, b1);
            DEC_IN(CTX_MB_TYPE_P + (b1 ? 3 : 2), b2);
            mb->mb_type = b1 ? (b2 ? MB_P_16x8 : MB_P_8x16) : (b2 ? MB_P_8x8 : MB_P_16x16);
        } else {
            CAB_SAVE(c);
            itype = dec_mb_type_intra(c, 0, 0);
            CAB_LOAD(c);
        }
    } else {
        int inc = (na && !(na->flags & MBF_INTRA_NXN)) + (nb && !(nb->flags & MBF_INTRA_NXN));
        itype = dec_mb_type_intra(c, 1, inc);
        CAB_LOAD(c);
    }
    cur_intra = (itype >= 0);

    /* ---------------- I_PCM ---------------- */
    if (itype == 25) {
        CAB_SAVE(c);
        return parse_pcm(dec, mb, pps, mb_x);
    }

    /* ---------------- mb_pred / sub_mb_pred ---------------- */
    if (itype == 0) {
        /* I_NxN: transform_size_8x8_flag, then 4 Intra8x8PredModes or 16 Intra4x4PredModes, each
         * prev_intra_pred_mode_flag + rem_intra_pred_mode against the predicted mode */
        int t8 = 0, n, k;
        mb->flags = MBF_INTRA | MBF_INTRA_NXN;
        if (pps->transform_8x8_mode) {
            int inc = (na && (na->flags & MBF_8X8_DCT)) + (nb && (nb->flags & MBF_8X8_DCT));
            DEC_IN(CTX_TRANSFORM_8X8 + inc, t8);
        }
        if (t8) {
            mb->mb_type = MB_I_8x8;
            mb->transform_8x8 = 1;
            mb->flags |= MBF_8X8_DCT;
            n = 4;
        } else {
            mb->mb_type = MB_I_4x4;
            n = 16;
        }
        {
            /* Modes on a bordered grid of stride 6, cell (x, y) at 7 + 6 * y + x for x = -1..4, y = -1..4: row -1
             * / column -1 are the upper / left MB's edge modes (-1 where dcPredModePredictedFlag is set), so both
             * neighbours of every block are plain loads. Each mode is also written to the right, lower and
             * lower-right cells: for 8x8 blocks that fills the block, for 4x4 blocks those cells are blocks not
             * decoded yet (z-scan order) or the spare column 4 / row 4, and are overwritten before being read.
             * ipos: grid cell of each block in decoding order (16 4x4s, then 4 8x8s). */
            static const uint8_t ipos[20] = { 7, 8, 13, 14, 9, 10, 15, 16, 19, 20, 25, 26, 21, 22, 27, 28,
                                              7, 9, 19, 21 };
            const uint8_t *const pos = t8 ? ipos + 16 : ipos;
            int8_t mg[36];
            const uint32_t wl = intra_mode_nb4(na, constrained), wt = intra_mode_nb4(nb, constrained);
            int i;
            PUT4(&mg[1], wt);
            for (i = 0; i < 4; i++) {
                mg[6 * i + 6] = (int8_t)(wl >> (8 * i));
            }
            for (k = 0; k < n; k++) {
                const int gi = pos[k];
                const int a = mg[gi - 1], b = mg[gi - 6];
                int m = ((a | b) < 0) ? 2 : ((a < b) ? a : b);
                DEC_IN(CTX_PREV_INTRA, bin);
                if (!bin) {
                    int rem = 0, j;
                    for (j = 0; j < 3; j++) {
                        DEC_IN(CTX_REM_INTRA, bin);
                        rem |= bin << j;
                    }
                    m = (rem < m) ? rem : rem + 1;
                }
                mg[gi] = (int8_t)m;
                mg[gi + 1] = (int8_t)m;
                mg[gi + 6] = (int8_t)m;
                mg[gi + 7] = (int8_t)m;
            }
            for (i = 0; i < 4; i++) {
                PUT4(&mb->intra4x4_mode[4 * i], LD4(&mg[7 + 6 * i]));
            }
        }
    } else if (itype > 0) {
        /* I_16x16_<pred>_<cbpC>_<cbpL> (Table 7-11) */
        mb->mb_type = MB_I_16x16;
        mb->flags = MBF_INTRA;
        mb->i16_pred_mode = (uint8_t)((itype - 1) & 3);
        mb->cbp_chroma = (uint8_t)(((itype - 1) >> 2) % 3);
        mb->cbp_luma = (uint8_t)((itype >= 13) ? 15 : 0);
    } else {
        /* Inter: ref_idx_l0 for every MB partition (8x8 for P_8x8), then mvd_l0 for every (sub-)partition */
        const int num_ref = dec->sh.num_ref_idx_l0_active;
        const uint8_t (*pt)[3];
        int8_t refs[16];
        int ref[4];
        int nref, p, q;
        mvp_grid_t g;
        for (i = 0; i < 16; i++) {
            refs[i] = 0;
        }
        ref[0] = ref[1] = ref[2] = ref[3] = 0;

        if (mb->mb_type == MB_P_8x8) {
            /* sub_mb_type (Table 9-38): 1 -> 8x8, 0 0 -> 8x4, 0 1 1 -> 4x8, 0 1 0 -> 4x4 */
            for (p = 0; p < 4; p++) {
                int k, s = SUB_P_8x8;
                for (k = 0; k < 3; k++) {
                    DEC_IN(CTX_SUB_MB_TYPE_P + k, bin);
                    if (k == 0 && bin) {
                        s = SUB_P_8x8;
                        break;
                    }
                    if (k == 1 && !bin) {
                        s = SUB_P_8x4;
                        break;
                    }
                    if (k == 2) {
                        s = bin ? SUB_P_4x8 : SUB_P_4x4;
                    }
                }
                mb->sub_mb_type[p] = (uint8_t)s;
            }
            nref = 4;
            pt = mb_part_tab[3];
        } else {
            nref = (mb->mb_type == MB_P_16x16) ? 1 : 2;
            pt = mb_part_tab[mb->mb_type - MB_P_16x16];
        }
        CAB_SAVE(c);
        if (num_ref > 1) {
            for (p = 0; p < nref; p++) {
                const int r0 = pt[p][0], w4 = pt[p][1], h4 = pt[p][2];
                int x, y;
                ref[p] = dec_ref_idx(c, ref_idx_inc(refs, na, nb, r0 & 3, r0 >> 2));
                e = check_ref(dec, ref[p]);
                if (e) {
                    return e;
                }
                for (y = 0; y < h4; y++) {
                    for (x = 0; x < w4; x++) {
                        refs[r0 + y * 4 + x] = (int8_t)ref[p];
                    }
                }
            }
        }
        mvp_grid_init(dec, mb_x, mb_y, na, nb, &g);
        for (p = 0; p < nref; p++) {
            const uint8_t (*st)[3] = (nref == 4) ? sub_part_tab[mb->sub_mb_type[p]] : &pt[p];
            const int n = (nref == 4) ? sub_part_n[mb->sub_mb_type[p]] : 1;
            const int r0 = (nref == 4) ? pt[p][0] : 0;
            for (q = 0; q < n; q++) {
                e = dec_part_mv(dec, mb, &g, na, nb, r0 + st[q][0], st[q][1], st[q][2], ref[p]);
                if (e) {
                    return e;
                }
            }
        }
#if !defined(PARSE_ASM)
        CAB_LOAD(c);                /* (the assembly tail takes the engine from dec->cabac) */
#endif
    }

    /* intra_chroma_pred_mode (ChromaArrayType 1): TU cMax 3, bin 0 on ctxIdxInc 0..2, bins 1, 2 on 3 */
    if (cur_intra) {
        int inc = (na && (na->flags & MBF_CHROMA_NZ) && (na->flags & MBF_INTRA) && !(na->flags & MBF_I_PCM))
                + (nb && (nb->flags & MBF_CHROMA_NZ) && (nb->flags & MBF_INTRA) && !(nb->flags & MBF_I_PCM));
        int m;
        for (m = 0; m < 3; m++) {
            DEC_IN(CTX_CHROMA_PRED + (m ? 3 : inc), bin);
            if (!bin) {
                break;
            }
        }
        mb->chroma_pred_mode = (uint8_t)m;
        if (m) {
            mb->flags |= MBF_CHROMA_NZ;
        }
    }

#if defined(PARSE_ASM)
    /* coded_block_pattern, transform_size_8x8_flag, mb_qp_delta and dec_residual(): the C below, in
     * c64x/c64avc_cabac_tail.asm, which takes the engine from dec->cabac (an inter MB's was saved before its
     * motion vectors) and returns the MB's status. */
    if (cur_intra) {
        CAB_SAVE(c);
    }
    return c64avc_parse_tail_c64x(dec, mb, na, nb, cur_intra, pps->transform_8x8_mode);
#else
    /* ---------------- coded_block_pattern (not for I_16x16) ---------------- */
    if (mb->mb_type != MB_I_16x16) {
        /* Neighbour cbp words (luma bits 0..3, chroma << 4) as c64avc_dec.c stores them: 0x2F for I_PCM and 0
         * for P_Skip, which are already the condTerm semantics of 9.3.3.1.1.4; a missing neighbour counts as
         * luma all coded (condTermFlag 0) and chroma 0 */
        const uint32_t la = na ? na->cbp : 0x0fu, ta = nb ? nb->cbp : 0x0fu;
        const uint32_t ca = la >> 4, cb = ta >> 4;
        uint32_t cbp = 0;
        int b8;
        /* luma prefix: 4 FL bins, b8 = 0..3, ctxIdxInc = condTermFlagA + 2 * condTermFlagB. Bit b8 of ma / mb is
         * the cbp bit of b8's left / upper 8x8: left MB bits 1, 3 or bins 0, 2; upper MB bits 2, 3 or bins 0, 1 */
        for (b8 = 0; b8 < 4; b8++) {
            const uint32_t ma = ((la >> 1) & 5u) | ((cbp << 1) & 10u);
            const uint32_t mb2 = ((ta >> 2) & 3u) | ((cbp << 2) & 12u);
            const int inc = (int)((~ma >> b8) & 1u) + 2 * (int)((~mb2 >> b8) & 1u);
            DEC_IN(CTX_CBP_LUMA + inc, bin);
            cbp |= (uint32_t)bin << b8;
        }
        mb->cbp_luma = (uint8_t)cbp;

        /* chroma suffix: TU cMax 2 */
        DEC_IN(CTX_CBP_CHROMA + (ca != 0) + 2 * (cb != 0), bin);
        if (bin) {
            DEC_IN(CTX_CBP_CHROMA + 4 + (ca == 2) + 2 * (cb == 2), bin);
            mb->cbp_chroma = (uint8_t)(1 + bin);
        } else {
            mb->cbp_chroma = 0;
        }

        /* transform_size_8x8_flag for inter MBs */
        if (!cur_intra && mb->cbp_luma && pps->transform_8x8_mode) {
            int small = 0;
            if (mb->mb_type == MB_P_8x8) {
                for (i = 0; i < 4; i++) {
                    if (mb->sub_mb_type[i] != SUB_P_8x8) {
                        small = 1;
                    }
                }
            }
            if (!small) {
                int inc = (na && (na->flags & MBF_8X8_DCT)) + (nb && (nb->flags & MBF_8X8_DCT));
                DEC_IN(CTX_TRANSFORM_8X8 + inc, bin);
                if (bin) {
                    mb->transform_8x8 = 1;
                    mb->flags |= MBF_8X8_DCT;
                }
            }
        }
    }

    /* ---------------- mb_qp_delta: U, bin 0 on ctxIdxInc 0/1, bin 1 on 2, the rest on 3 ---------------- */
    if (mb->cbp_luma || mb->cbp_chroma || mb->mb_type == MB_I_16x16) {
        int k = 0;
        int idx = CTX_MB_QP_DELTA + (dec->last_mb_qp_delta_nz ? 1 : 0);
        int delta, qp;
        for (;;) {
            DEC_IN(idx, bin);
            if (!bin) {
                break;
            }
            if (++k > 102) {
                CAB_SAVE(c);
                return C64AVC_ERR_BITSTREAM;
            }
            idx = CTX_MB_QP_DELTA + ((k == 1) ? 2 : 3);
        }
        /* Table 9-3 mapping of se(v) */
        delta = (k & 1) ? (k + 1) >> 1 : -(k >> 1);
        qp = dec->cur_qp_y + delta;
        if (qp < 0) {
            qp += 52;
        } else if (qp > 51) {
            qp -= 52;
        }
        if (delta != 0) {
            set_cur_qp(dec, pps, qp);
        }
        dec->last_mb_qp_delta_nz = (uint8_t)(delta != 0);
    } else {
        dec->last_mb_qp_delta_nz = 0;
    }
    CAB_SAVE(c);
    MB_QP_FROM_CUR(mb, dec);

    /* ---------------- residual ---------------- */
    if (mb->cbp_luma || mb->cbp_chroma || mb->mb_type == MB_I_16x16) {
        e = dec_residual(dec, mb, na, nb, cur_intra);
        if (e) {
            return e;
        }
    }

    return cabac_consumed_past_end(c) ? C64AVC_ERR_BITSTREAM : C64AVC_OK;
#endif /* !PARSE_ASM */
}

#if defined(PARSE_ASM)
typedef char parse_tail_layout_check[(offsetof(c64avc_cabac_t, end) == 16u
                                      && offsetof(c64avc_cabac_t, pad) == 38u
                                      && offsetof(c64avc_cabac_t, ctx) == 40u
                                      && offsetof(c64avc_mb_nb_t, flags) == 40u
                                      && offsetof(c64avc_mb_nb_t, cbp) == 41u
                                      && offsetof(c64avc_mb_t, transform_8x8) == 13u
                                      && offsetof(c64avc_mb_t, cbp_luma) == 14u
                                      && offsetof(c64avc_mb_t, cbp_chroma) == 15u
                                      && offsetof(c64avc_mb_t, qp_y) == 16u
                                      && offsetof(c64avc_mb_t, qp_cb) == 17u
                                      && offsetof(c64avc_mb_t, qp_cr) == 18u
                                      && offsetof(c64avc_mb_t, flags) == 171u
                                      && CTX_MB_QP_DELTA == 60 && CTX_CBP_LUMA == 73 && CTX_CBP_CHROMA == 77
                                      && CTX_TRANSFORM_8X8 == 399 && MBF_8X8_DCT == 0x20u
                                      && MB_I_16x16 == 2) ? 1 : -1];

#if defined(PARSE_ASM) && defined(DRES_ASM)
/* c64x/c64avc_cabac_p.asm (c64avc_parse_p_c64x, the P MB after mb_skip_flag = 0) reads these at fixed offsets and
 * hard-codes mb_part_tab's three single-reference partitionings and the 200-byte grid in its 256-byte frame */
typedef char parse_p_layout_check[(offsetof(c64avc_dec_t, top_mb) == 10244u
                                   && sizeof(c64avc_mb_nb_t) == 48u && offsetof(c64avc_mb_nb_t, slice_id) == 44u
                                   && offsetof(c64avc_dec_t, cur_qp_y) == 14184u
                                   && offsetof(c64avc_dec_t, cur_slice_id) == 14186u
                                   && offsetof(c64avc_dec_t, cur_mb_w) == 14190u
                                   && offsetof(c64avc_dec_t, cabac) == 14196u
                                   && offsetof(c64avc_dec_t, dpb.ref_list_l0) == 14936u
                                   && offsetof(c64avc_dec_t, pps) == 14988u && sizeof(((c64avc_dec_t *)0)->pps) == 4u
                                   && offsetof(c64avc_dec_t, active_pps) == 14993u
                                   && offsetof(c64avc_dec_t, sh.num_ref_idx_l0_active) == 15016u
                                   && sizeof(c64avc_pps_t) == 242u && offsetof(c64avc_pps_t, transform_8x8_mode) == 15u
                                   && offsetof(c64avc_mb_t, mb_type) == 6u
                                   && sizeof(mvp_grid_t) <= 200u
                                   && CTX_MB_TYPE_P == 14 && MB_P_16x16 == 5 && MB_P_16x8 == 6 && MB_P_8x16 == 7)
                                  ? 1 : -1];
#endif

/*
 * mb_qp_delta whose first bin was 1 (c64avc_cabac_tail.asm decoded it and saved the engine): the remaining bins
 * (ctxIdxInc 2, then 3), the new QPs, then the residual. Cold: CarPlay streams have a constant QP per slice.
 */
int c64avc_parse_qp_rest(c64avc_dec_t *dec, c64avc_mb_t *mb, const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb,
                         int cur_intra)
{
    c64avc_cabac_t *c = &dec->cabac;
    CAB_LOCALS;
    const c64avc_pps_t *pps = &dec->pps[dec->active_pps];
    int k = 1;
    int idx = CTX_MB_QP_DELTA + 2;
    int bin, delta, qp;

    CAB_LOAD(c);
    for (;;) {
        DEC_IN(idx, bin);
        if (!bin) {
            break;
        }
        if (++k > 102) {
            CAB_SAVE(c);
            return C64AVC_ERR_BITSTREAM;
        }
        idx = CTX_MB_QP_DELTA + 3;
    }
    delta = (k & 1) ? (k + 1) >> 1 : -(k >> 1);
    qp = dec->cur_qp_y + delta;
    if (qp < 0) {
        qp += 52;
    } else if (qp > 51) {
        qp -= 52;
    }
    set_cur_qp(dec, pps, qp);
    dec->last_mb_qp_delta_nz = 1;
    CAB_SAVE(c);
    MB_QP_FROM_CUR(mb, dec);
    return dec_residual(dec, mb, na, nb, cur_intra);
}
#endif

/*
 * P_Skip whose motion vector is not zero at first sight (8.4.1.1 needs the median): the hand-scheduled entry has
 * stored the whole MB with a zero MV and saved the engine, this fills in the MV. Returns the MB's status.
 */
C64_HOT int c64avc_parse_pskip_mv(c64avc_dec_t *dec, c64avc_mb_t *mb, const c64avc_mb_nb_t *na,
                                  const c64avc_mb_nb_t *nb, uint32_t mb_x)
{
    const uint32_t mv = mvp_pskip(dec, mb_x, na, nb);
    fill_mv(mb, 0, 4, 4, (int16_t)mv, (int16_t)(mv >> 16), 0, 0);
    return cabac_consumed_past_end(&dec->cabac) ? C64AVC_ERR_BITSTREAM : C64AVC_OK;
}

/*
 * One macroblock, in C: neighbours, then in P slices mb_skip_flag and the whole of P_Skip; everything else is
 * c64avc_parse_mb_rest(). On the DSP c64x/c64avc_cabac_mb.asm does this for P slices with a reference and comes
 * here only for I slices and for a P slice without a reference picture.
 */
C64_HOT int c64avc_parse_mb_cabac_c(c64avc_dec_t *dec, c64avc_mb_t *mb, uint32_t mb_x, uint32_t mb_y)
{
    const uint32_t sid = dec->cur_slice_id;
    const c64avc_mb_nb_t *na = 0;
    const c64avc_mb_nb_t *nb = 0;

    if (mb_x > 0 && dec->left_mb.slice_id == sid) {
        na = &dec->left_mb;
    }
    if (mb_y > 0 && dec->top_mb[mb_x].slice_id == sid) {
        nb = &dec->top_mb[mb_x];
    }

    mb->mb_x = (uint16_t)mb_x;
    mb->mb_y = (uint16_t)mb_y;
    mb->mb_idx = (uint16_t)(mb_y * dec->cur_mb_w + mb_x);
    mb_reset(mb);

    if (!dec->cur_slice_i) {
        c64avc_cabac_t *c = &dec->cabac;
        CAB_LOCALS;
        int bin;
        int inc = (na && !(na->flags & MBF_SKIP)) + (nb && !(nb->flags & MBF_SKIP));
        if (dec->dpb.ref_list_l0_len == 0) {
            return C64AVC_ERR_NO_REF;
        }
        CAB_LOAD(c);
        DEC_IN(CTX_MB_SKIP_P + inc, bin);
        CAB_SAVE(c);
        if (bin) {
            uint32_t mv;
            mb->mb_type = MB_P_SKIP;
            mb->flags = MBF_SKIP;
            fill_ref(mb, 0, 4, 4, 0, dec->dpb.ref_list_l0[0]);
            mv = mvp_pskip(dec, mb_x, na, nb);
            fill_mv(mb, 0, 4, 4, (int16_t)mv, (int16_t)(mv >> 16), 0, 0);
            MB_QP_FROM_CUR(mb, dec);
            dec->last_mb_qp_delta_nz = 0;
            return cabac_consumed_past_end(c) ? C64AVC_ERR_BITSTREAM : C64AVC_OK;
        }
    }
    return c64avc_parse_mb_rest(dec, mb, na, nb, mb_x, mb_y);
}

#if !defined(PARSE_ASM)
C64_HOT int c64avc_parse_mb_cabac(c64avc_dec_t *dec, c64avc_mb_t *mb, uint32_t mb_x, uint32_t mb_y)
{
    return c64avc_parse_mb_cabac_c(dec, mb, mb_x, mb_y);
}
#endif
