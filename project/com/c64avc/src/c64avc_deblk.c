/*
 * c64avc_deblk.c: H.264 Clause 8.7 in-place L2 SRAM deblocking filter for one MB row.
 * Strict C89 + <stdint.h> for TI CGT 7.4.24 (-mv6400 --gcc) and host gcc.
 *
 * Under _TMS320C6X: 4-lane SIMD for luma (H & V via 4x4 byte transpose) and combined
 * Cb+Cr NV12 SIMD for chroma (2 chroma samples = 4 bytes per word), fast bS derivation
 * with 16x16 uniform-inter fast path, and zero stack arrays/spills in the MB loop.
 */
#include <stddef.h>
#include "c64avc_internal.h"

#ifdef _TMS320C6X
#include <c6x.h>
#endif

/* Flags packed into c64avc_row_dbk_mb_t.is_intra by c64avc_dec.c */
#define DBK_FLAG_INTRA   0x01u
#define DBK_FLAG_8X8DCT  0x02u
#define DBK_FLAG_UNIFORM 0x04u

/* All row_y / row_uv / dbk_top_y / dbk_top_uv buffers share this constant stride */
#define DBK_STRIDE       C64AVC_MAX_WIDTH

/* Compile-time layout assertions for constant buffer offsets (saves 2 live ptr regs on DSP) */
#define DBK_ROW_UV_OFF   (16u * DBK_STRIDE)  /* offsetof(row_uv) - offsetof(row_y) = 20480 */
#define DBK_TOP_UV_OFF   (2u  * DBK_STRIDE)  /* offsetof(dbk_top_uv[1]) - offsetof(dbk_top_y[3]) = 2560 */

typedef char dbk_chk_row_uv[(offsetof(c64avc_l2scr_t, row_uv) - offsetof(c64avc_l2scr_t, row_y) == DBK_ROW_UV_OFF) ? 1 : -1];
typedef char dbk_chk_top_uv[((offsetof(c64avc_dec_t, dbk_top_uv) + DBK_STRIDE) -
                             (offsetof(c64avc_dec_t, dbk_top_y) + 3u * DBK_STRIDE) == DBK_TOP_UV_OFF) ? 1 : -1];

/* Bit-pack helpers to keep function argument counts <= 5 and register pressure minimal */
#define DBK_PACK_AB(a, b)     ((uint32_t)(uint8_t)(a) | ((uint32_t)(uint8_t)(b) << 8))
#define DBK_UNPACK_A(ab)      ((int)(int8_t)((ab) & 0xFFu))
#define DBK_UNPACK_B(ab)      ((int)(int8_t)(((ab) >> 8) & 0xFFu))
#define DBK_PACK_QP2(cb, cr)  ((uint32_t)(uint8_t)(cb) | ((uint32_t)(uint8_t)(cr) << 8))
#define DBK_UNPACK_QPCB(q)    ((int)((q) & 0xFFu))
#define DBK_UNPACK_QPCR(q)    ((int)(((q) >> 8) & 0xFFu))
#define DBK_BIT(x, b)         (((x) >> (b)) & 1u)

C64_INLINE int dbk_clip3(int x, int lo, int hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* Pack bits 0, 4, 8, 12 of a 16-bit mask into bits 0, 1, 2, 3 */
C64_INLINE uint32_t dbk_pack_nz_col(uint32_t nz_v)
{
    return ((nz_v * 0x1248u) >> 12) & 0x0Fu;
}

/* Expand a 4-bit mask (bits 0..3) to 4 bytes of {0, 2} for uniform-inter bS=2 edges */
C64_INLINE uint32_t dbk_m4_to_bs2(uint32_t m4)
{
#ifdef _TMS320C6X
    return _xpnd4(m4) & 0x02020202u;
#else
    return ((m4 & 1u) ? 0x00000002u : 0u) |
           ((m4 & 2u) ? 0x00000200u : 0u) |
           ((m4 & 4u) ? 0x00020000u : 0u) |
           ((m4 & 8u) ? 0x02000000u : 0u);
#endif
}

/* ---------------- Fast bS Derivation (Inter Edges, bS in {0, 1, 2}) ---------------- */

#ifdef _TMS320C6X

/* ---------------- C64x Hand-Scheduled Assembly Kernels & bS Helpers ----------------
 * Implemented in src/c64x/c64avc_deblk_c64x.asm (DM642 -mv6400, 0 B14, 0 SPLOOP).
 * Note: _dbk_luma_v_bs4 and _dbk_luma_h_bs4 are routed to .c64avc_intra_cold by linker script. */
extern int dbk_inter_mb_uniform(const c64avc_row_dbk_mb_t *cur);
extern uint32_t dbk_skip_low_qp(const c64avc_row_dbk_mb_t *cur,
                                const c64avc_mb_nb_t *top,
                                int eff_thr, uint32_t rem);
extern uint32_t dbk_bs_h_inter(uint32_t nz_m,
                               const int8_t *slot_p, const int8_t *slot_q,
                               const int16_t (*mv_p)[2], const int16_t (*mv_q)[2]);
extern uint32_t dbk_bs_v_inter(uint32_t nz_m,
                               const int8_t *slot_p, const int8_t *slot_q,
                               const int16_t (*mv_p)[2], const int16_t (*mv_q)[2]);
extern void dbk_luma_v_lt4(uint8_t * C64_RESTRICT q0_col,
                           uint32_t bs_packed, int qp_avg, uint32_t ab_off);
extern void dbk_luma_v_bs4(uint8_t * C64_RESTRICT q0_col,
                           int qp_avg, uint32_t ab_off);
extern void dbk_luma_h_lt4(uint8_t * C64_RESTRICT p0_row,
                           uint8_t * C64_RESTRICT q0_row,
                           uint32_t bs_packed, int qp_avg, uint32_t ab_off);
extern void dbk_luma_h_bs4(uint8_t * C64_RESTRICT p0_row,
                           uint8_t * C64_RESTRICT q0_row,
                           int qp_avg, uint32_t ab_off);
extern void dbk_chroma_v(uint8_t * C64_RESTRICT q0_col,
                         uint32_t bs_packed, uint32_t qp_cbcr, uint32_t ab_off);
extern void dbk_chroma_h(uint8_t * C64_RESTRICT p0_row,
                         uint8_t * C64_RESTRICT q0_row,
                         uint32_t bs_packed, uint32_t qp_cbcr, uint32_t ab_off);

#else /* Portable C reference implementation for host gcc */

C64_INLINE int dbk_abs(int x)
{
    return x < 0 ? -x : x;
}

C64_INLINE uint8_t dbk_clip_u8(int x)
{
    if (x < 0) return 0u;
    if (x > 255) return 255u;
    return (uint8_t)x;
}

static int dbk_inter_mb_uniform(const c64avc_row_dbk_mb_t *cur)
{
    int8_t s0 = cur->dpb_slot[0];
    int16_t mx = cur->mv_l0[0][0];
    int16_t my = cur->mv_l0[0][1];
    int i;
    for (i = 1; i < 16; i++) {
        if (cur->dpb_slot[i] != s0 ||
            cur->mv_l0[i][0] != mx ||
            cur->mv_l0[i][1] != my) {
            return 0;
        }
    }
    return 1;
}

static uint32_t dbk_bs_h_inter(uint32_t nz_m,
                               const int8_t *slot_p, const int8_t *slot_q,
                               const int16_t (*mv_p)[2], const int16_t (*mv_q)[2])
{
    uint32_t bs = 0u;
    int seg;
    for (seg = 0; seg < 4; seg++) {
        uint32_t b;
        if ((nz_m >> seg) & 1u) {
            b = 2u;
        } else if (slot_p[seg] != slot_q[seg] ||
                   dbk_abs((int)mv_p[seg][0] - (int)mv_q[seg][0]) >= 4 ||
                   dbk_abs((int)mv_p[seg][1] - (int)mv_q[seg][1]) >= 4) {
            b = 1u;
        } else {
            b = 0u;
        }
        bs |= b << (seg * 8);
    }
    return bs;
}

static uint32_t dbk_bs_v_inter(uint32_t nz_m,
                               const int8_t *slot_p, const int8_t *slot_q,
                               const int16_t (*mv_p)[2], const int16_t (*mv_q)[2])
{
    uint32_t bs = 0u;
    int seg;
    for (seg = 0; seg < 4; seg++) {
        int k = seg * 4;
        uint32_t b;
        if ((nz_m >> seg) & 1u) {
            b = 2u;
        } else if (slot_p[k] != slot_q[k] ||
                   dbk_abs((int)mv_p[k][0] - (int)mv_q[k][0]) >= 4 ||
                   dbk_abs((int)mv_p[k][1] - (int)mv_q[k][1]) >= 4) {
            b = 1u;
        } else {
            b = 0u;
        }
        bs |= b << (seg * 8);
    }
    return bs;
}

static void dbk_luma_v_lt4(uint8_t *q0_col, uint32_t bs_packed, int qp_avg, uint32_t ab_off)
{
    int index_a = dbk_clip3(qp_avg + DBK_UNPACK_A(ab_off), 0, 51);
    int index_b = dbk_clip3(qp_avg + DBK_UNPACK_B(ab_off), 0, 51);
    int alpha = (int)c64avc_dbk_alpha[index_a];
    int beta  = (int)c64avc_dbk_beta[index_b];

    if (alpha == 0 || beta == 0) {
        return;
    }
    for (; bs_packed != 0u; bs_packed >>= 8) {
        uint32_t b = bs_packed & 0xFFu;
        int tc0, i;

        if (b == 0u) {
            q0_col += 4u * DBK_STRIDE;
            continue;
        }
        tc0 = (int)c64avc_dbk_tc0[index_a][b - 1u];
        for (i = 0; i < 4; i++) {
            uint8_t *p = q0_col;
            int p2 = (int)p[-3], p1 = (int)p[-2], p0 = (int)p[-1];
            int q0 = (int)p[0],  q1 = (int)p[1],  q2 = (int)p[2];

            if (dbk_abs(p0 - q0) < alpha &&
                dbk_abs(p1 - p0) < beta &&
                dbk_abs(q1 - q0) < beta) {
                int ap = dbk_abs(p2 - p0);
                int aq = dbk_abs(q2 - q0);
                int tc = tc0 + (ap < beta ? 1 : 0) + (aq < beta ? 1 : 0);
                int delta = dbk_clip3((((q0 - p0) * 4) + (p1 - q1) + 4) >> 3, -tc, tc);

                p[-1] = dbk_clip_u8(p0 + delta);
                p[0]  = dbk_clip_u8(q0 - delta);
                if (ap < beta) {
                    int dp1 = dbk_clip3((p2 + ((p0 + q0 + 1) >> 1) - (p1 * 2)) >> 1, -tc0, tc0);
                    p[-2] = dbk_clip_u8(p1 + dp1);
                }
                if (aq < beta) {
                    int dq1 = dbk_clip3((q2 + ((p0 + q0 + 1) >> 1) - (q1 * 2)) >> 1, -tc0, tc0);
                    p[1] = dbk_clip_u8(q1 + dq1);
                }
            }
            q0_col += DBK_STRIDE;
        }
    }
}

static void dbk_luma_v_bs4(uint8_t *q0_col, int qp_avg, uint32_t ab_off)
{
    int index_a = dbk_clip3(qp_avg + DBK_UNPACK_A(ab_off), 0, 51);
    int index_b = dbk_clip3(qp_avg + DBK_UNPACK_B(ab_off), 0, 51);
    int alpha = (int)c64avc_dbk_alpha[index_a];
    int beta  = (int)c64avc_dbk_beta[index_b];
    int small_thr, i;

    if (alpha == 0 || beta == 0) {
        return;
    }
    small_thr = (alpha >> 2) + 2;
    for (i = 0; i < 16; i++) {
        uint8_t *p = q0_col;
        int p3 = (int)p[-4], p2 = (int)p[-3], p1 = (int)p[-2], p0 = (int)p[-1];
        int q0 = (int)p[0],  q1 = (int)p[1],  q2 = (int)p[2],  q3 = (int)p[3];
        int d0 = dbk_abs(p0 - q0);

        if (d0 < alpha && dbk_abs(p1 - p0) < beta && dbk_abs(q1 - q0) < beta) {
            int ap = dbk_abs(p2 - p0);
            int aq = dbk_abs(q2 - q0);
            int small_gap = (d0 < small_thr);

            if (small_gap && ap < beta) {
                p[-1] = (uint8_t)((p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3);
                p[-2] = (uint8_t)((p2 + p1 + p0 + q0 + 2) >> 2);
                p[-3] = (uint8_t)((2 * p3 + 3 * p2 + p1 + p0 + q0 + 4) >> 3);
            } else {
                p[-1] = (uint8_t)((2 * p1 + p0 + q1 + 2) >> 2);
            }
            if (small_gap && aq < beta) {
                p[0] = (uint8_t)((p1 + 2 * p0 + 2 * q0 + 2 * q1 + q2 + 4) >> 3);
                p[1] = (uint8_t)((p0 + q0 + q1 + q2 + 2) >> 2);
                p[2] = (uint8_t)((2 * q3 + 3 * q2 + q1 + q0 + p0 + 4) >> 3);
            } else {
                p[0] = (uint8_t)((2 * q1 + q0 + p1 + 2) >> 2);
            }
        }
        q0_col += DBK_STRIDE;
    }
}

static void dbk_luma_h_lt4(uint8_t *p0_row, uint8_t *q0_row,
                           uint32_t bs_packed, int qp_avg, uint32_t ab_off)
{
    int index_a = dbk_clip3(qp_avg + DBK_UNPACK_A(ab_off), 0, 51);
    int index_b = dbk_clip3(qp_avg + DBK_UNPACK_B(ab_off), 0, 51);
    int alpha = (int)c64avc_dbk_alpha[index_a];
    int beta  = (int)c64avc_dbk_beta[index_b];
    uint8_t *p2_r = p0_row - 2u * DBK_STRIDE;
    uint8_t *p1_r = p0_row - DBK_STRIDE;
    uint8_t *q1_r = q0_row + DBK_STRIDE;
    uint8_t *q2_r = q0_row + 2u * DBK_STRIDE;
    int x0;

    if (alpha == 0 || beta == 0) {
        return;
    }
    for (x0 = 0; bs_packed != 0u; bs_packed >>= 8, x0 += 4) {
        uint32_t b = bs_packed & 0xFFu;
        int tc0, i;

        if (b == 0u) {
            continue;
        }
        tc0 = (int)c64avc_dbk_tc0[index_a][b - 1u];
        for (i = 0; i < 4; i++) {
            int x  = x0 + i;
            int p2 = (int)p2_r[x], p1 = (int)p1_r[x], p0 = (int)p0_row[x];
            int q0 = (int)q0_row[x], q1 = (int)q1_r[x], q2 = (int)q2_r[x];

            if (dbk_abs(p0 - q0) < alpha &&
                dbk_abs(p1 - p0) < beta &&
                dbk_abs(q1 - q0) < beta) {
                int ap = dbk_abs(p2 - p0);
                int aq = dbk_abs(q2 - q0);
                int tc = tc0 + (ap < beta ? 1 : 0) + (aq < beta ? 1 : 0);
                int delta = dbk_clip3((((q0 - p0) * 4) + (p1 - q1) + 4) >> 3, -tc, tc);

                p0_row[x] = dbk_clip_u8(p0 + delta);
                q0_row[x] = dbk_clip_u8(q0 - delta);
                if (ap < beta) {
                    int dp1 = dbk_clip3((p2 + ((p0 + q0 + 1) >> 1) - (p1 * 2)) >> 1, -tc0, tc0);
                    p1_r[x] = dbk_clip_u8(p1 + dp1);
                }
                if (aq < beta) {
                    int dq1 = dbk_clip3((q2 + ((p0 + q0 + 1) >> 1) - (q1 * 2)) >> 1, -tc0, tc0);
                    q1_r[x] = dbk_clip_u8(q1 + dq1);
                }
            }
        }
    }
}

static void dbk_luma_h_bs4(uint8_t *p0_row, uint8_t *q0_row, int qp_avg, uint32_t ab_off)
{
    int index_a = dbk_clip3(qp_avg + DBK_UNPACK_A(ab_off), 0, 51);
    int index_b = dbk_clip3(qp_avg + DBK_UNPACK_B(ab_off), 0, 51);
    int alpha = (int)c64avc_dbk_alpha[index_a];
    int beta  = (int)c64avc_dbk_beta[index_b];
    uint8_t *p3_r = p0_row - 3u * DBK_STRIDE;
    uint8_t *p2_r = p0_row - 2u * DBK_STRIDE;
    uint8_t *p1_r = p0_row - DBK_STRIDE;
    uint8_t *q1_r = q0_row + DBK_STRIDE;
    uint8_t *q2_r = q0_row + 2u * DBK_STRIDE;
    uint8_t *q3_r = q0_row + 3u * DBK_STRIDE;
    int small_thr, x;

    if (alpha == 0 || beta == 0) {
        return;
    }
    small_thr = (alpha >> 2) + 2;
    for (x = 0; x < 16; x++) {
        int p3 = (int)p3_r[x], p2 = (int)p2_r[x], p1 = (int)p1_r[x], p0 = (int)p0_row[x];
        int q0 = (int)q0_row[x], q1 = (int)q1_r[x], q2 = (int)q2_r[x], q3 = (int)q3_r[x];
        int d0 = dbk_abs(p0 - q0);

        if (d0 < alpha && dbk_abs(p1 - p0) < beta && dbk_abs(q1 - q0) < beta) {
            int ap = dbk_abs(p2 - p0);
            int aq = dbk_abs(q2 - q0);
            int small_gap = (d0 < small_thr);

            if (small_gap && ap < beta) {
                p0_row[x] = (uint8_t)((p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3);
                p1_r[x]   = (uint8_t)((p2 + p1 + p0 + q0 + 2) >> 2);
                p2_r[x]   = (uint8_t)((2 * p3 + 3 * p2 + p1 + p0 + q0 + 4) >> 3);
            } else {
                p0_row[x] = (uint8_t)((2 * p1 + p0 + q1 + 2) >> 2);
            }
            if (small_gap && aq < beta) {
                q0_row[x] = (uint8_t)((p1 + 2 * p0 + 2 * q0 + 2 * q1 + q2 + 4) >> 3);
                q1_r[x]   = (uint8_t)((p0 + q0 + q1 + q2 + 2) >> 2);
                q2_r[x]   = (uint8_t)((2 * q3 + 3 * q2 + q1 + q0 + p0 + 4) >> 3);
            } else {
                q0_row[x] = (uint8_t)((2 * q1 + q0 + p1 + 2) >> 2);
            }
        }
    }
}

static void dbk_chroma_v_1p(uint8_t *q0_col, uint32_t bs_packed, int qp_avg, uint32_t ab_off)
{
    int index_a = dbk_clip3(qp_avg + DBK_UNPACK_A(ab_off), 0, 51);
    int index_b = dbk_clip3(qp_avg + DBK_UNPACK_B(ab_off), 0, 51);
    int alpha = (int)c64avc_dbk_alpha[index_a];
    int beta  = (int)c64avc_dbk_beta[index_b];

    if (alpha == 0 || beta == 0) {
        return;
    }
    for (; bs_packed != 0u; bs_packed >>= 8) {
        uint32_t b = bs_packed & 0xFFu;
        int i;

        if (b == 0u) {
            q0_col += 2u * DBK_STRIDE;
            continue;
        }
        if (b < 4u) {
            int tc = (int)c64avc_dbk_tc0[index_a][b - 1u] + 1;
            for (i = 0; i < 2; i++) {
                uint8_t *p = q0_col;
                int p1 = (int)p[-4], p0 = (int)p[-2], q0 = (int)p[0], q1 = (int)p[2];
                if (dbk_abs(p0 - q0) < alpha &&
                    dbk_abs(p1 - p0) < beta &&
                    dbk_abs(q1 - q0) < beta) {
                    int delta = dbk_clip3((((q0 - p0) * 4) + (p1 - q1) + 4) >> 3, -tc, tc);
                    p[-2] = dbk_clip_u8(p0 + delta);
                    p[0]  = dbk_clip_u8(q0 - delta);
                }
                q0_col += DBK_STRIDE;
            }
        } else {
            for (i = 0; i < 2; i++) {
                uint8_t *p = q0_col;
                int p1 = (int)p[-4], p0 = (int)p[-2], q0 = (int)p[0], q1 = (int)p[2];
                if (dbk_abs(p0 - q0) < alpha &&
                    dbk_abs(p1 - p0) < beta &&
                    dbk_abs(q1 - q0) < beta) {
                    p[-2] = (uint8_t)((2 * p1 + p0 + q1 + 2) >> 2);
                    p[0]  = (uint8_t)((2 * q1 + q0 + p1 + 2) >> 2);
                }
                q0_col += DBK_STRIDE;
            }
        }
    }
}

static void dbk_chroma_v(uint8_t *q0_col, uint32_t bs_packed, uint32_t qp_cbcr, uint32_t ab_off)
{
    dbk_chroma_v_1p(q0_col,     bs_packed, DBK_UNPACK_QPCB(qp_cbcr), ab_off);
    dbk_chroma_v_1p(q0_col + 1, bs_packed, DBK_UNPACK_QPCR(qp_cbcr), ab_off);
}

static void dbk_chroma_h_1p(uint8_t *p0_row, uint8_t *q0_row,
                            uint32_t bs_packed, int qp_avg, uint32_t ab_off)
{
    int index_a = dbk_clip3(qp_avg + DBK_UNPACK_A(ab_off), 0, 51);
    int index_b = dbk_clip3(qp_avg + DBK_UNPACK_B(ab_off), 0, 51);
    int alpha = (int)c64avc_dbk_alpha[index_a];
    int beta  = (int)c64avc_dbk_beta[index_b];
    uint8_t *p1_r = p0_row - DBK_STRIDE;
    uint8_t *q1_r = q0_row + DBK_STRIDE;
    int seg;

    if (alpha == 0 || beta == 0) {
        return;
    }
    for (seg = 0; bs_packed != 0u; bs_packed >>= 8, seg++) {
        uint32_t b = bs_packed & 0xFFu;
        int i;

        if (b == 0u) {
            continue;
        }
        if (b < 4u) {
            int tc = (int)c64avc_dbk_tc0[index_a][b - 1u] + 1;
            for (i = 0; i < 2; i++) {
                int off = (seg * 2 + i) * 2;
                int p1 = (int)p1_r[off], p0 = (int)p0_row[off];
                int q0 = (int)q0_row[off], q1 = (int)q1_r[off];
                if (dbk_abs(p0 - q0) < alpha &&
                    dbk_abs(p1 - p0) < beta &&
                    dbk_abs(q1 - q0) < beta) {
                    int delta = dbk_clip3((((q0 - p0) * 4) + (p1 - q1) + 4) >> 3, -tc, tc);
                    p0_row[off] = dbk_clip_u8(p0 + delta);
                    q0_row[off] = dbk_clip_u8(q0 - delta);
                }
            }
        } else {
            for (i = 0; i < 2; i++) {
                int off = (seg * 2 + i) * 2;
                int p1 = (int)p1_r[off], p0 = (int)p0_row[off];
                int q0 = (int)q0_row[off], q1 = (int)q1_r[off];
                if (dbk_abs(p0 - q0) < alpha &&
                    dbk_abs(p1 - p0) < beta &&
                    dbk_abs(q1 - q0) < beta) {
                    p0_row[off] = (uint8_t)((2 * p1 + p0 + q1 + 2) >> 2);
                    q0_row[off] = (uint8_t)((2 * q1 + q0 + p1 + 2) >> 2);
                }
            }
        }
    }
}

static void dbk_chroma_h(uint8_t *p0_row, uint8_t *q0_row,
                         uint32_t bs_packed, uint32_t qp_cbcr, uint32_t ab_off)
{
    dbk_chroma_h_1p(p0_row,     q0_row,     bs_packed, DBK_UNPACK_QPCB(qp_cbcr), ab_off);
    dbk_chroma_h_1p(p0_row + 1, q0_row + 1, bs_packed, DBK_UNPACK_QPCR(qp_cbcr), ab_off);
}

static uint32_t dbk_skip_low_qp(const c64avc_row_dbk_mb_t *cur,
                                const c64avc_mb_nb_t *top,
                                int eff_thr, uint32_t rem)
{
    uint32_t n = 0u;
    if (top != NULL) {
        while (n < rem && (int)cur[n].qp_y < eff_thr && (int)top[n].qp_y < eff_thr) {
            n++;
        }
    } else {
        while (n < rem && (int)cur[n].qp_y < eff_thr) {
            n++;
        }
    }
    return n;
}

#endif /* _TMS320C6X */

/* ---------------- Compact Internal-Edge Helpers (0 Auto Spills on DSP) ---------------- */

#ifdef _TMS320C6X
#pragma FUNC_CANNOT_INLINE(dbk_internal_v)
#endif
static C64_HOT void dbk_internal_v(uint8_t * C64_RESTRICT row_y,
                                   const c64avc_row_dbk_mb_t * C64_RESTRICT cur,
                                   uint32_t cfg)
{
    uint32_t flags = (uint32_t)cur->is_intra;
    uint32_t nz = (uint32_t)cur->nz_y;
    int qp_y = (int)cur->qp_y;
    uint32_t qp_c = DBK_PACK_QP2(cur->qp_cb, cur->qp_cr);
    int step = (flags & DBK_FLAG_8X8DCT) ? 2 : 1;
    int e = (step == 2) ? 1 : 0;

    for (; e < 3; e += step) {
        uint32_t bs;
        if (flags & DBK_FLAG_INTRA) {
            bs = 0x03030303u;
        } else {
            uint32_t m = dbk_pack_nz_col(((nz >> e) | (nz >> (e + 1))) & 0x1111u);
            bs = DBK_BIT(cfg, 19) ? dbk_m4_to_bs2(m)
                                  : dbk_bs_v_inter(m, &cur->dpb_slot[e], &cur->dpb_slot[e + 1],
                                                   &cur->mv_l0[e], &cur->mv_l0[e + 1]);
        }
        if (bs != 0u) {
            dbk_luma_v_lt4(row_y + (uint32_t)((e + 1) * 4), bs, qp_y, cfg);
            if (e == 1) {
                dbk_chroma_v(row_y + (DBK_ROW_UV_OFF + 8u), bs, qp_c, cfg);
            }
        }
    }
}

#ifdef _TMS320C6X
#pragma FUNC_CANNOT_INLINE(dbk_internal_h)
#endif
static C64_HOT void dbk_internal_h(uint8_t * C64_RESTRICT row_y,
                                   const c64avc_row_dbk_mb_t * C64_RESTRICT cur,
                                   uint32_t cfg)
{
    uint32_t flags = (uint32_t)cur->is_intra;
    uint32_t nz = (uint32_t)cur->nz_y;
    int qp_y = (int)cur->qp_y;
    uint32_t qp_c = DBK_PACK_QP2(cur->qp_cb, cur->qp_cr);
    int step = (flags & DBK_FLAG_8X8DCT) ? 2 : 1;
    int e = (step == 2) ? 1 : 0;

    for (; e < 3; e += step) {
        uint32_t bs;
        int r4 = e * 4;
        if (flags & DBK_FLAG_INTRA) {
            bs = 0x03030303u;
        } else {
            uint32_t m = ((nz >> r4) | (nz >> (r4 + 4))) & 0x0Fu;
            bs = DBK_BIT(cfg, 19) ? dbk_m4_to_bs2(m)
                                  : dbk_bs_h_inter(m, &cur->dpb_slot[r4], &cur->dpb_slot[r4 + 4],
                                                   &cur->mv_l0[r4], &cur->mv_l0[r4 + 4]);
        }
        if (bs != 0u) {
            uint32_t q_off = (uint32_t)((e + 1) * 4) * DBK_STRIDE;
            dbk_luma_h_lt4(row_y + (q_off - DBK_STRIDE), row_y + q_off, bs, qp_y, cfg);
            if (e == 1) {
                dbk_chroma_h(row_y + (DBK_ROW_UV_OFF + 3u * DBK_STRIDE),
                             row_y + (DBK_ROW_UV_OFF + 4u * DBK_STRIDE),
                             bs, qp_c, cfg);
            }
        }
    }
}

/* ---------------- Per-MB Row Deblocking Driver ---------------- */

C64_HOT void c64avc_deblock_mb_row(c64avc_dec_t *dec, uint32_t mb_y)
{
    const c64avc_pps_t *pps = &dec->pps[dec->active_pps];
    const c64avc_slice_hdr_t *sh = &dec->sh;
    c64avc_l2scr_t *scr = dec->scr;
    uint8_t *row_y = &scr->row_y[0][0];
    uint8_t *row_y_end = row_y + (uint32_t)dec->cur_mb_w * 16u;
    uint8_t *top_y = &dec->dbk_top_y[3][0];
    const c64avc_row_dbk_mb_t *cur = &scr->row_dbk[0];
    const c64avc_mb_nb_t *top = (mb_y > 0u) ? &dec->top_mb[0] : NULL;
    uint32_t cfg;
    int eff_thr;
    int prev_qp = 0;

    if (sh->disable_deblocking_idc == 1u) {
        return;
    }

    /* Table 8-16: alpha[0..15] == 0 and beta[0..15] == 0, so any edge with
     * qp_avg < 16 - min(alpha_off, beta_off) produces zero filtering.
     * Subtract max(0, chroma_qp_offsets) so qp_y < eff_thr guarantees luma,
     * Cb, and Cr all have indexA < 16 or indexB < 16 (exact, zero pixel diff). */
    {
        int min_ab = ((int)sh->alpha_c0_offset < (int)sh->beta_offset)
                     ? (int)sh->alpha_c0_offset : (int)sh->beta_offset;
        int max_c  = 0;
        if ((int)pps->chroma_qp_index_offset > max_c) {
            max_c = (int)pps->chroma_qp_index_offset;
        }
        if ((int)pps->second_chroma_qp_index_offset > max_c) {
            max_c = (int)pps->second_chroma_qp_index_offset;
        }
        eff_thr = 16 - min_ab - max_c;
        if (eff_thr < 0) {
            eff_thr = 0;
        }
    }

    /* Pack slice/PPS & per-MB flags into ONE register (keeps live regs low, 0 spills):
     *   bits  0..15: ab_off (alpha_off | beta_off << 8)
     *   bits 16..17: disable_deblocking_idc (0 or 2)
     *   bit      18: has_left (0 for mb_x == 0, set to 1 after first MB)
     *   bit      19: cur_uniform (per-MB flag: inter MB with identical 16 MVs & dpb_slots)
     *   bit      20: same_c_off (second_chroma_qp_index_offset == chroma_qp_index_offset)
     *   bit      21: do_int_edges (per-MB flag: internal V/H edges may filter)
     *   bits 24..31: second_chroma_qp_index_offset (int8_t) */
    cfg = DBK_PACK_AB(sh->alpha_c0_offset, sh->beta_offset) |
          (((uint32_t)sh->disable_deblocking_idc & 3u) << 16) |
          ((pps->second_chroma_qp_index_offset == pps->chroma_qp_index_offset) ? (1u << 20) : 0u) |
          ((uint32_t)(uint8_t)pps->second_chroma_qp_index_offset << 24);

    for (; row_y < row_y_end; row_y += 16u, top_y += 16u, cur++) {
        int cur_qp = (int)cur->qp_y;
        uint32_t bs;

        /* Fast-skip runs of low-QP MBs (II=2 cyc/MB in asm; handles top==NULL too) */
        if (cur_qp < eff_thr && prev_qp < eff_thr) {
            uint32_t n = dbk_skip_low_qp(cur, top, eff_thr, (uint32_t)(row_y_end - row_y) >> 4);
            if (n != 0u) {
                row_y += n << 4;
                top_y += n << 4;
                cur += n;
                if (top != NULL) {
                    top += n;
                }
                prev_qp = (int)(cur - 1)->qp_y;
                cfg |= (1u << 18);
                if (row_y >= row_y_end) {
                    break;
                }
                cur_qp = (int)cur->qp_y;
            }
        }

        /* Classify inter MB uniformity & internal-edge activity once into cfg bits 19 & 21 */
        cfg &= ~((1u << 19) | (1u << 21));
        if (cur_qp >= eff_thr) {
            if (cur->is_intra & DBK_FLAG_INTRA) {
                cfg |= (1u << 21);
            } else if ((cur->is_intra & DBK_FLAG_UNIFORM) || dbk_inter_mb_uniform(cur)) {
                cfg |= (1u << 19);
                if (cur->nz_y != 0u) {
                    cfg |= (1u << 21);
                }
            } else {
                cfg |= (1u << 21);
            }
        }

        /* 1. Left MB boundary vertical edge (x = 0) */
        if (DBK_BIT(cfg, 18)) {
            const c64avc_row_dbk_mb_t *left = cur - 1;
            int qp_avg = ((int)left->qp_y + cur_qp + 1) >> 1;
            if (qp_avg >= eff_thr &&
                (((cfg >> 16) & 3u) == 0u || left->slice_id == cur->slice_id)) {
                if ((left->is_intra | cur->is_intra) & DBK_FLAG_INTRA) {
                    dbk_luma_v_bs4(row_y, qp_avg, cfg);
                    bs = 0x04040404u;
                } else {
                    bs = dbk_bs_v_inter(dbk_pack_nz_col((((uint32_t)left->nz_y >> 3) | (uint32_t)cur->nz_y) & 0x1111u),
                                        &left->dpb_slot[3], &cur->dpb_slot[0],
                                        &left->mv_l0[3], &cur->mv_l0[0]);
                    if (bs != 0u) {
                        dbk_luma_v_lt4(row_y, bs, qp_avg, cfg);
                    }
                }
                if (bs != 0u) {
                    dbk_chroma_v(row_y + DBK_ROW_UV_OFF, bs,
                                 DBK_PACK_QP2(((int)left->qp_cb + (int)cur->qp_cb + 1) >> 1,
                                              ((int)left->qp_cr + (int)cur->qp_cr + 1) >> 1),
                                 cfg);
                }
            }
        }

        /* 2. Internal vertical edges (x = 4, 8, 12) */
        if (DBK_BIT(cfg, 21)) {
            dbk_internal_v(row_y, cur, cfg);
        }

        /* 3. Top MB boundary horizontal edge (y = 0) */
        if (top != NULL) {
            int qp_avg = ((int)top->qp_y + cur_qp + 1) >> 1;
            if (qp_avg >= eff_thr &&
                (((cfg >> 16) & 3u) == 0u || top->slice_id == cur->slice_id)) {
                if ((top->flags & MBF_INTRA) || (cur->is_intra & DBK_FLAG_INTRA)) {
                    dbk_luma_h_bs4(top_y, row_y, qp_avg, cfg);
                    bs = 0x04040404u;
                } else {
                    bs = dbk_bs_h_inter(((uint32_t)top->nz_y_edge | (uint32_t)cur->nz_y) & 0x0Fu,
                                        top->dpb_slot, cur->dpb_slot,
                                        top->mv_l0, cur->mv_l0);
                    if (bs != 0u) {
                        dbk_luma_h_lt4(top_y, row_y, bs, qp_avg, cfg);
                    }
                }
                if (bs != 0u) {
                    int top_cb = (int)top->qp_c;
                    int top_cr = DBK_BIT(cfg, 20)
                                 ? top_cb
                                 : (int)c64avc_chroma_qp[dbk_clip3((int)top->qp_y + (int)(int8_t)(cfg >> 24), 0, 51)];
                    dbk_chroma_h(top_y + DBK_TOP_UV_OFF, row_y + DBK_ROW_UV_OFF, bs,
                                 DBK_PACK_QP2((top_cb + (int)cur->qp_cb + 1) >> 1,
                                              (top_cr + (int)cur->qp_cr + 1) >> 1),
                                 cfg);
                }
            }
            top++;
        }

        /* 4. Internal horizontal edges (y = 4, 8, 12) */
        if (DBK_BIT(cfg, 21)) {
            dbk_internal_h(row_y, cur, cfg);
        }

        prev_qp = cur_qp;
        cfg |= (1u << 18); /* has_left = 1 for mb_x >= 1 */
    }
}
