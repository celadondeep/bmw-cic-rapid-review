/*
 * c64avc_mc.c: H.264 6-tap quarter-pel luma MC & bilinear NV12 chroma MC (Clause 8.4.2.2), P-slice
 * weighted prediction (Clause 8.4.2.3.2), and inter MB reconstruction via QDMA prefetch into L2SCR.
 * Motion vector prediction (Clause 8.4.1) is in c64avc_cabac.c, next to the mvd parsing that uses it.
 * Strict C89 + <stdint.h>, zero malloc/stdio/float.
 */
#include "c64avc_internal.h"
#include <stddef.h>

#ifdef _TMS320C6X
#include <c6x.h>
#define C64_NOINLINE __attribute__((noinline))
#else
#define C64_NOINLINE
#endif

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

#ifdef _TMS320C6X

/* c64avc_mc_luma and c64avc_mc_chroma_nv12 are implemented in hand-scheduled C64x asm
 * (src/c64x/c64avc_mc_c64x.asm). */

#else /* Portable C reference */

C64_INLINE int32_t tap6_u8_h(const uint8_t *p)
{
    return (int32_t)p[-2] - 5 * (int32_t)p[-1] + 20 * (int32_t)p[0]
         + 20 * (int32_t)p[1] - 5 * (int32_t)p[2] + (int32_t)p[3];
}

C64_INLINE int32_t tap6_u8_v(const uint8_t *p, ptrdiff_t s)
{
    return (int32_t)p[-2 * s] - 5 * (int32_t)p[-s] + 20 * (int32_t)p[0]
         + 20 * (int32_t)p[s] - 5 * (int32_t)p[2 * s] + (int32_t)p[3 * s];
}

C64_INLINE int32_t tap6_i16_v(const int16_t *p, ptrdiff_t s)
{
    return (int32_t)p[-2 * s] - 5 * (int32_t)p[-s] + 20 * (int32_t)p[0]
         + 20 * (int32_t)p[s] - 5 * (int32_t)p[2 * s] + (int32_t)p[3 * s];
}

/*
 * Clause 8.4.2.2.1: Luma quarter-pel MC for all 16 (dx, dy) in 0..3 x 0..3.
 * src points to integer position (ix, iy) with >= 2 px left/top and >= 3 px right/bottom padding.
 */
C64_HOT C64_NOINLINE void c64avc_mc_luma(const uint8_t *src, uint32_t src_stride,
                            uint8_t *dst, uint32_t dst_stride,
                            int w, int h, int dx, int dy, int16_t *tmp)
{
    ptrdiff_t s = (ptrdiff_t)src_stride;
    ptrdiff_t d = (ptrdiff_t)dst_stride;
    int x, y;

    if (dy == 0) {
        if (dx == 0) {
            /* (0, 0): integer copy G */
            for (y = 0; y < h; y++) {
                const uint8_t *sr = src + y * s;
                uint8_t *dr = dst + y * d;
                for (x = 0; x < w; x++) {
                    dr[x] = sr[x];
                }
            }
        } else if (dx == 2) {
            /* (2, 0): half-pel b */
            for (y = 0; y < h; y++) {
                const uint8_t *sr = src + y * s;
                uint8_t *dr = dst + y * d;
                for (x = 0; x < w; x++) {
                    dr[x] = clip_u8((tap6_u8_h(sr + x) + 16) >> 5);
                }
            }
        } else {
            /* (1, 0): a = (G + b + 1) >> 1; (3, 0): c = (H + b + 1) >> 1 */
            int off = (dx == 3) ? 1 : 0;
            for (y = 0; y < h; y++) {
                const uint8_t *sr = src + y * s;
                uint8_t *dr = dst + y * d;
                for (x = 0; x < w; x++) {
                    uint8_t b = clip_u8((tap6_u8_h(sr + x) + 16) >> 5);
                    dr[x] = (uint8_t)(((int)sr[x + off] + (int)b + 1) >> 1);
                }
            }
        }
        return;
    }

    if (dx == 0) {
        if (dy == 2) {
            /* (0, 2): half-pel h */
            for (y = 0; y < h; y++) {
                const uint8_t *sr = src + y * s;
                uint8_t *dr = dst + y * d;
                for (x = 0; x < w; x++) {
                    dr[x] = clip_u8((tap6_u8_v(sr + x, s) + 16) >> 5);
                }
            }
        } else {
            /* (0, 1): d = (G + h + 1) >> 1; (0, 3): n = (M + h + 1) >> 1 */
            ptrdiff_t roff = (dy == 3) ? s : 0;
            for (y = 0; y < h; y++) {
                const uint8_t *sr = src + y * s;
                uint8_t *dr = dst + y * d;
                for (x = 0; x < w; x++) {
                    uint8_t hv = clip_u8((tap6_u8_v(sr + x, s) + 16) >> 5);
                    dr[x] = (uint8_t)(((int)sr[x + roff] + (int)hv + 1) >> 1);
                }
            }
        }
        return;
    }

    if ((dx & 1) != 0 && (dy & 1) != 0) {
        /* (1,1)=e, (3,1)=g, (1,3)=p, (3,3)=r: diagonal avg of clipped half-pels b/s and h/m */
        ptrdiff_t yoff = (dy == 3) ? s : 0;
        int xoff = (dx == 3) ? 1 : 0;
        for (y = 0; y < h; y++) {
            const uint8_t *sr = src + y * s;
            uint8_t *dr = dst + y * d;
            for (x = 0; x < w; x++) {
                uint8_t hb = clip_u8((tap6_u8_h(sr + yoff + x) + 16) >> 5);
                uint8_t hv = clip_u8((tap6_u8_v(sr + x + xoff, s) + 16) >> 5);
                dr[x] = (uint8_t)(((int)hb + (int)hv + 1) >> 1);
            }
        }
        return;
    }

    /* Remaining 5 positions need center half-pel j: (2,2)=j, (2,1)=f, (2,3)=q, (1,2)=i, (3,2)=k */
    {
        int r;
        int rows = h + 5;
        for (r = 0; r < rows; r++) {
            const uint8_t *sr = src + (ptrdiff_t)(r - 2) * s;
            int16_t *tr = tmp + r * w;
            for (x = 0; x < w; x++) {
                tr[x] = (int16_t)tap6_u8_h(sr + x);
            }
        }

        if (dx == 2 && dy == 2) {
            /* (2, 2): j */
            for (y = 0; y < h; y++) {
                const int16_t *tr = tmp + (y + 2) * w;
                uint8_t *dr = dst + y * d;
                for (x = 0; x < w; x++) {
                    dr[x] = clip_u8((tap6_i16_v(tr + x, (ptrdiff_t)w) + 512) >> 10);
                }
            }
        } else if (dx == 2) {
            /* (2, 1): f = (b + j + 1) >> 1; (2, 3): q = (s + j + 1) >> 1 */
            int troff = (dy == 3) ? w : 0;
            for (y = 0; y < h; y++) {
                const int16_t *tr = tmp + (y + 2) * w;
                uint8_t *dr = dst + y * d;
                for (x = 0; x < w; x++) {
                    uint8_t jv = clip_u8((tap6_i16_v(tr + x, (ptrdiff_t)w) + 512) >> 10);
                    uint8_t bv = clip_u8(((int32_t)tr[x + troff] + 16) >> 5);
                    dr[x] = (uint8_t)(((int)bv + (int)jv + 1) >> 1);
                }
            }
        } else {
            /* (1, 2): i = (h + j + 1) >> 1; (3, 2): k = (m + j + 1) >> 1 */
            int xoff = (dx == 3) ? 1 : 0;
            for (y = 0; y < h; y++) {
                const uint8_t *sr = src + y * s;
                const int16_t *tr = tmp + (y + 2) * w;
                uint8_t *dr = dst + y * d;
                for (x = 0; x < w; x++) {
                    uint8_t jv = clip_u8((tap6_i16_v(tr + x, (ptrdiff_t)w) + 512) >> 10);
                    uint8_t hv = clip_u8((tap6_u8_v(sr + x + xoff, s) + 16) >> 5);
                    dr[x] = (uint8_t)(((int)hv + (int)jv + 1) >> 1);
                }
            }
        }
    }
}

/*
 * Clause 8.4.2.2.2: Bilinear 1/8-pel chroma MC on NV12 interleaved CbCr.
 * w, h are in chroma samples (each sample = 2 bytes Cb, Cr); dx, dy in 0..7.
 */
C64_HOT C64_NOINLINE void c64avc_mc_chroma_nv12(const uint8_t *src, uint32_t src_stride,
                                   uint8_t *dst, uint32_t dst_stride,
                                   int w, int h, int dx, int dy)
{
    int x, y;
    int w_bytes = w * 2;

    if (dx == 0 && dy == 0) {
        for (y = 0; y < h; y++) {
            const uint8_t *sr = src + (uint32_t)y * src_stride;
            uint8_t *dr = dst + (uint32_t)y * dst_stride;
            for (x = 0; x < w_bytes; x++) {
                dr[x] = sr[x];
            }
        }
        return;
    }

    if (dy == 0) {
        int w0 = 8 - dx;
        int w1 = dx;
        for (y = 0; y < h; y++) {
            const uint8_t *sr = src + (uint32_t)y * src_stride;
            uint8_t *dr = dst + (uint32_t)y * dst_stride;
            for (x = 0; x < w_bytes; x++) {
                dr[x] = (uint8_t)((w0 * (int)sr[x] + w1 * (int)sr[x + 2] + 4) >> 3);
            }
        }
        return;
    }

    if (dx == 0) {
        int w0 = 8 - dy;
        int w1 = dy;
        for (y = 0; y < h; y++) {
            const uint8_t *sr0 = src + (uint32_t)y * src_stride;
            const uint8_t *sr1 = sr0 + src_stride;
            uint8_t *dr = dst + (uint32_t)y * dst_stride;
            for (x = 0; x < w_bytes; x++) {
                dr[x] = (uint8_t)((w0 * (int)sr0[x] + w1 * (int)sr1[x] + 4) >> 3);
            }
        }
        return;
    }

    {
        int w00 = (8 - dx) * (8 - dy);
        int w01 = dx * (8 - dy);
        int w10 = (8 - dx) * dy;
        int w11 = dx * dy;
        for (y = 0; y < h; y++) {
            const uint8_t *sr0 = src + (uint32_t)y * src_stride;
            const uint8_t *sr1 = sr0 + src_stride;
            uint8_t *dr = dst + (uint32_t)y * dst_stride;
            for (x = 0; x < w_bytes; x++) {
                int v = w00 * (int)sr0[x]     + w01 * (int)sr0[x + 2]
                      + w10 * (int)sr1[x]     + w11 * (int)sr1[x + 2] + 32;
                dr[x] = (uint8_t)(v >> 6);
            }
        }
    }
}

#endif /* _TMS320C6X */

/*
 * Cold error-concealment fill (missing reference) and P-slice weighted prediction.
 * Kept out-of-line in .text (SDRAM) so mc_partition stays compact in .c64avc_hot.
 */
static C64_NOINLINE void mc_fill_gray(uint8_t *dst_y, uint8_t *dst_uv,
                                      int pw, int ph, int cpw, int cph)
{
    int x, y;
    for (y = 0; y < ph; y++) {
        for (x = 0; x < pw; x++) {
            dst_y[(uint32_t)y * C64AVC_MAX_WIDTH + (uint32_t)x] = 128u;
        }
    }
    for (y = 0; y < cph; y++) {
        for (x = 0; x < cpw * 2; x++) {
            dst_uv[(uint32_t)y * C64AVC_MAX_WIDTH + (uint32_t)x] = 128u;
        }
    }
}

/*
 * Clause 8.4.2.3.2: Explicit P-slice weighted prediction (in-place on predicted block).
 */
static C64_NOINLINE void apply_wp_luma(uint8_t *dst, uint32_t stride, int w, int h,
                                       int32_t weight, int32_t offset, int log2_wd)
{
    int x, y;
    if (log2_wd >= 1) {
        int32_t rnd = (int32_t)1 << (log2_wd - 1);
        for (y = 0; y < h; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            for (x = 0; x < w; x++) {
                r[x] = clip_u8((((int32_t)r[x] * weight + rnd) >> log2_wd) + offset);
            }
        }
    } else {
        for (y = 0; y < h; y++) {
            uint8_t *r = dst + (uint32_t)y * stride;
            for (x = 0; x < w; x++) {
                r[x] = clip_u8((int32_t)r[x] * weight + offset);
            }
        }
    }
}

static C64_NOINLINE void apply_wp_chroma_nv12(uint8_t *dst_uv, uint32_t stride, int cw, int ch,
                                              int32_t w_cb, int32_t o_cb,
                                              int32_t w_cr, int32_t o_cr, int log2_wd)
{
    int x, y;
    if (log2_wd >= 1) {
        int32_t rnd = (int32_t)1 << (log2_wd - 1);
        for (y = 0; y < ch; y++) {
            uint8_t *r = dst_uv + (uint32_t)y * stride;
            for (x = 0; x < cw; x++) {
                r[2 * x + 0] = clip_u8((((int32_t)r[2 * x + 0] * w_cb + rnd) >> log2_wd) + o_cb);
                r[2 * x + 1] = clip_u8((((int32_t)r[2 * x + 1] * w_cr + rnd) >> log2_wd) + o_cr);
            }
        }
    } else {
        for (y = 0; y < ch; y++) {
            uint8_t *r = dst_uv + (uint32_t)y * stride;
            for (x = 0; x < cw; x++) {
                r[2 * x + 0] = clip_u8((int32_t)r[2 * x + 0] * w_cb + o_cb);
                r[2 * x + 1] = clip_u8((int32_t)r[2 * x + 1] * w_cr + o_cr);
            }
        }
    }
}

/*
 * Motion-compensate one partition (px, py, pw, ph) in luma coords using MV/ref from mb[blk4].
 */
typedef c64avc_mc_job_t mc_job_t;

/* Compile-time layout assertions for fast C64x loads, asm offsets, and inline QDMA */
/* ES32 fetch from src & ~3 + in-place realign in 64 B blocks (c64avc_mc_c64x.asm _jr_slow): luma <= 72 * 21 B
 * -> 24 blocks = 1536 B, chroma <= 72 * 9 B -> 11 blocks = 704 B at +1536 */
typedef char mc_chk_ref_slot[(C64AVC_REF_SLOT_BYTES == 2816u &&
                              ((72u * 21u + 60u) >> 6) * 64u <= 1536u &&
                              C64AVC_REF_SLOT_BYTES >= 1536u + ((72u * 9u + 60u) >> 6) * 64u + 3u) ? 1 : -1];
/* pic->y / pic->uv are 128 B aligned bases + these offsets: sy & 3 == (ref_x - pad_l) & 3, su & 3 == (cref_x*2) & 3 */
typedef char mc_chk_dpb_align[((C64AVC_PAD_Y * C64AVC_DPB_STRIDE_Y + C64AVC_PAD_Y) % 4u == 0u &&
                               (C64AVC_PAD_UV * C64AVC_DPB_STRIDE_UV + C64AVC_PAD_Y) % 4u == 0u &&
                               C64AVC_DPB_STRIDE_Y % 4u == 0u && C64AVC_PAD_Y >= 20u + 2u + 3u) ? 1 : -1];
typedef char mc_chk_dpb_stride[(C64AVC_DPB_STRIDE_Y == 1344u &&
                                C64AVC_DPB_STRIDE_Y == C64AVC_DPB_STRIDE_UV &&
                                C64AVC_MAX_WIDTH == 1280u &&
                                C64AVC_MAX_DPB == 5u) ? 1 : -1];
typedef char mc_chk_mb_layout[(sizeof(c64avc_mb_t) == 988u &&
                               offsetof(c64avc_mb_t, mb_type) == 6u &&
                               offsetof(c64avc_mb_t, cbp_luma) == 14u &&
                               offsetof(c64avc_mb_t, cbp_chroma) == 15u &&
                               offsetof(c64avc_mb_t, mv_l0) == 36u &&
                               offsetof(c64avc_mb_t, ref_l0) == 100u &&
                               MB_P_SKIP == 4) ? 1 : -1];
#ifdef _TMS320C6X
typedef char mc_chk_dec_offsets[(offsetof(c64avc_dec_t, cur_mb_w) == 14190u &&
                                 offsetof(c64avc_dec_t, cur_mb_h) == 14192u &&
                                 offsetof(c64avc_dec_t, dpb.pics) == 14696u &&
                                 sizeof(c64avc_dpb_pic_t) == 48u &&
                                 offsetof(c64avc_dpb_pic_t, y) == 8u &&
                                 offsetof(c64avc_dpb_pic_t, uv) == 12u &&
                                 offsetof(c64avc_dec_t, dpb.ref_list_l0) == 14936u &&
                                 offsetof(c64avc_dec_t, dpb.ref_list_l0_len) == 14952u &&
                                 offsetof(c64avc_dec_t, sh.wp_active) == 15342u &&
                                 offsetof(c64avc_dec_t, scr) == 15552u) ? 1 : -1];
typedef char mc_chk_scr_offsets[(offsetof(c64avc_l2scr_t, row_y) == 0u &&
                                 offsetof(c64avc_l2scr_t, row_uv) == 20480u &&
                                 offsetof(c64avc_l2scr_t, ref_buf) == 30720u &&
                                 offsetof(c64avc_l2scr_t, mc_tmp) == 55536u) ? 1 : -1];
typedef char mc_chk_job_offsets[(offsetof(c64avc_mc_job_t, dst_y) == 0u &&
                                 offsetof(c64avc_mc_job_t, dst_uv) == 4u &&
                                 offsetof(c64avc_mc_job_t, ref_y_buf) == 8u &&
                                 offsetof(c64avc_mc_job_t, ref_uv_buf) == 12u &&
                                 offsetof(c64avc_mc_job_t, buf_stride) == 16u &&
                                 offsetof(c64avc_mc_job_t, cbuf_stride) == 20u &&
                                 offsetof(c64avc_mc_job_t, pw) == 24u &&
                                 offsetof(c64avc_mc_job_t, ph) == 28u &&
                                 offsetof(c64avc_mc_job_t, cpw) == 32u &&
                                 offsetof(c64avc_mc_job_t, cph) == 36u &&
                                 offsetof(c64avc_mc_job_t, dx) == 40u &&
                                 offsetof(c64avc_mc_job_t, dy) == 44u &&
                                 offsetof(c64avc_mc_job_t, cdx) == 48u &&
                                 offsetof(c64avc_mc_job_t, cdy) == 52u &&
                                 offsetof(c64avc_mc_job_t, ra) == 56u &&
                                 offsetof(c64avc_mc_job_t, ref_idx) == 64u &&
                                 offsetof(c64avc_mc_job_t, valid) == 68u) ? 1 : -1];

extern uint32_t c64avc_mc_count_run_c64x(const c64avc_dec_t *dec, const c64avc_mb_t *mb0,
                                         uint32_t max_run, uint32_t cx, uint32_t mb_y);
extern void c64avc_mc_job_run_c64x(c64avc_dec_t *dec, const c64avc_mc_job_t *job);
#ifndef C64AVC_QDMA_CPU
extern void c64avc_mc_job_submit_c64x(c64avc_dec_t *dec, const c64avc_mb_t *mb,
                                      uint32_t mb_x, uint32_t mb_y,
                                      uint32_t pos, uint32_t dim, c64avc_mc_job_t *job);
#endif

/* Cold SDRAM helpers tail-called from c64avc_mc_job_run_c64x on missing ref / weighted pred */
C64_NOINLINE void c64avc_mc_job_cold_gray(const c64avc_mc_job_t *job)
{
    mc_fill_gray(job->dst_y, job->dst_uv, job->pw, job->ph, job->cpw, job->cph);
}

C64_NOINLINE void c64avc_mc_job_cold_wp(c64avc_dec_t *dec, const c64avc_mc_job_t *job)
{
    const c64avc_slice_hdr_t *sh = &dec->sh;
    int ref_idx = job->ref_idx;
    apply_wp_luma(job->dst_y, C64AVC_MAX_WIDTH, job->pw, job->ph,
                  (int32_t)sh->luma_weight[ref_idx],
                  (int32_t)sh->luma_offset[ref_idx],
                  (int)sh->luma_log2_weight_denom);
    apply_wp_chroma_nv12(job->dst_uv, C64AVC_MAX_WIDTH, job->cpw, job->cph,
                         (int32_t)sh->chroma_weight[ref_idx][0],
                         (int32_t)sh->chroma_offset[ref_idx][0],
                         (int32_t)sh->chroma_weight[ref_idx][1],
                         (int32_t)sh->chroma_offset[ref_idx][1],
                         (int)sh->chroma_log2_weight_denom);
}
#endif

#define MC_POS(blk4, px, py)    (((uint32_t)(blk4) << 16) | ((uint32_t)(py) << 8) | (uint32_t)(px))
#define MC_DIM(buf, pw, ph)     (((uint32_t)(buf) << 16) | ((uint32_t)(ph) << 8) | (uint32_t)(pw))

C64_INLINE void mc_qdma_wait(c64avc_l2scr_t *scr)
{
#if defined(_TMS320C6X) && !defined(C64AVC_QDMA_CPU)
    volatile uint32_t *msrc = (volatile uint32_t *)&scr->qdma_marker_src[0];
    volatile uint32_t *mdst = (volatile uint32_t *)&scr->qdma_marker_dst[0];
    uint32_t seq = *msrc + 1u;
    uint32_t csr;
    if (seq == 0u) {
        seq = 1u;
    }
    *msrc = seq;
    csr = CSR;
    CSR = csr & ~1u;
    *(volatile uint32_t *)0x02000004u = (uint32_t)(uintptr_t)msrc;
    *(volatile uint32_t *)0x02000008u = 1u;
    *(volatile uint32_t *)0x0200000cu = (uint32_t)(uintptr_t)mdst;
    *(volatile uint32_t *)0x02000010u = 0u;
    *(volatile uint32_t *)0x02000020u = 0x61200001u;
    if (csr & 1u) {
        CSR = csr;
    }
    while (*mdst != seq) {
    }
#else
    c64avc_qdma_wait(scr);
#endif
}

/*
 * Stage 1 of inter MC partition: clamp coordinates, submit luma + chroma 2D QDMA into ref_buf[buf_idx].
 * Packs (blk4, px, py) and (buf_idx, pw, ph) into 2 args so all 7 args pass in registers (zero FP/stack args),
 * and uses hand-scheduled C64x asm on DM642 hardware QDMA builds.
 */
#if defined(_TMS320C6X) && !defined(C64AVC_QDMA_CPU)
#define mc_job_submit c64avc_mc_job_submit_c64x
#else
C64_HOT static C64_NOINLINE void mc_job_submit(c64avc_dec_t *dec, const c64avc_mb_t *mb,
                                  uint32_t mb_x, uint32_t mb_y,
                                  uint32_t pos, uint32_t dim, mc_job_t *job)
{
    c64avc_l2scr_t *scr = dec->scr;
    uint32_t px      = pos & 0xffu;
    uint32_t py      = (pos >> 8) & 0xffu;
    uint32_t blk4    = pos >> 16;
    uint32_t pw      = dim & 0xffu;
    uint32_t ph      = (dim >> 8) & 0xffu;
    uint32_t buf_idx = dim >> 16;
    uint32_t x_off   = mb_x * 16u + px;
    uint8_t *dst_y   = &scr->row_y[0][0]  + py * C64AVC_MAX_WIDTH + x_off;
    uint8_t *dst_uv  = &scr->row_uv[0][0] + (py >> 1) * C64AVC_MAX_WIDTH + x_off;
    int cpw = (int)(pw >> 1);
    int cph = (int)(ph >> 1);
    int ref_idx = (int)mb->ref_l0[blk4];
    int slot;
    const c64avc_dpb_pic_t *pic;
    int32_t mvx, mvy;
    int32_t pic_w = (int32_t)dec->cur_mb_w << 4;
    int32_t pic_h = (int32_t)dec->cur_mb_h << 4;
    int32_t pic_cw = pic_w >> 1;
    int32_t pic_ch = pic_h >> 1;
    int32_t ref_x, ref_y, cref_x, cref_y;
    int dx, dy, cdx, cdy;
    int pad_l, pad_t;
    uint32_t fetch_w, fetch_h, cfetch_w, cfetch_h;
    uint32_t buf_stride, cbuf_stride;
    uint8_t *ref_y_buf  = scr->ref_buf[0] + (buf_idx ? C64AVC_REF_SLOT_BYTES : 0u);
    uint8_t *ref_uv_buf = ref_y_buf + 1536u;
    const uint8_t *src_y;
    const uint8_t *src_uv;

    job->dst_y = dst_y;
    job->dst_uv = dst_uv;
    job->pw = (int)pw;
    job->ph = (int)ph;
    job->cpw = cpw;
    job->cph = cph;

    if (ref_idx < 0 || (uint8_t)ref_idx >= dec->dpb.ref_list_l0_len) {
        ref_idx = 0;
    }
    if (dec->dpb.ref_list_l0_len == 0u) {
        job->ra = 0x10u;
        job->valid = 0;
        return;
    }

    slot = (int)dec->dpb.ref_list_l0[ref_idx];
    if (slot < 0 || slot >= (int)C64AVC_MAX_DPB || !dec->dpb.pics[slot].y || !dec->dpb.pics[slot].uv) {
        job->ra = 0x10u;
        job->valid = 0;
        return;
    }
    pic = &dec->dpb.pics[slot];

#ifdef _TMS320C6X
    {
        int32_t mv = (int32_t)_amem4_const(&mb->mv_l0[blk4][0]);
        mvx = _ext(mv, 16, 16);
        mvy = mv >> 16;
    }
#else
    mvx = (int32_t)mb->mv_l0[blk4][0];
    mvy = (int32_t)mb->mv_l0[blk4][1];
#endif

    /* Luma integer coordinate clamping ([-20, pic_w + 1], [-20, pic_h + 1]) */
    ref_x = (int32_t)x_off + (mvx >> 2);
    ref_y = (int32_t)(mb_y * 16u + py) + (mvy >> 2);
    dx = (int)(mvx & 3);
    dy = (int)(mvy & 3);

    if (ref_x < -20) {
        ref_x = -20;
    } else if (ref_x > pic_w + 1) {
        ref_x = pic_w + 1;
    }
    if (ref_y < -20) {
        ref_y = -20;
    } else if (ref_y > pic_h + 1) {
        ref_y = pic_h + 1;
    }

    pad_l = (dx != 0) ? 2 : 0;
    pad_t = (dy != 0) ? 2 : 0;
    fetch_w = pw + ((dx != 0) ? 5u : 0u);
    fetch_h = ph + ((dy != 0) ? 5u : 0u);
    buf_stride = (fetch_w + 3u) & ~3u;

    src_y = pic->y + (ptrdiff_t)(ref_y - pad_t) * (ptrdiff_t)C64AVC_DPB_STRIDE_Y
                   + (ptrdiff_t)(ref_x - pad_l);

    /* Chroma integer coordinate clamping ([-10, pic_cw], [-10, pic_ch]) */
    cref_x = (int32_t)(x_off >> 1) + (mvx >> 3);
    cref_y = (int32_t)(mb_y * 8u + (py >> 1)) + (mvy >> 3);
    cdx = (int)(mvx & 7);
    cdy = (int)(mvy & 7);

    if (cref_x < -10) {
        cref_x = -10;
    } else if (cref_x > pic_cw) {
        cref_x = pic_cw;
    }
    if (cref_y < -10) {
        cref_y = -10;
    } else if (cref_y > pic_ch) {
        cref_y = pic_ch;
    }

    cfetch_w = (uint32_t)((cpw + ((cdx != 0) ? 1 : 0)) << 1);
    cfetch_h = (uint32_t)(cph + ((cdy != 0) ? 1 : 0));
    cbuf_stride = (cfetch_w + 3u) & ~3u;

    src_uv = pic->uv + (ptrdiff_t)cref_y * (ptrdiff_t)C64AVC_DPB_STRIDE_UV
                     + (ptrdiff_t)(cref_x << 1);

    c64avc_qdma_copy_2d(ref_y_buf, buf_stride, src_y, C64AVC_DPB_STRIDE_Y, buf_stride, fetch_h);
    c64avc_qdma_copy_2d(ref_uv_buf, cbuf_stride, src_uv, C64AVC_DPB_STRIDE_UV, cbuf_stride, cfetch_h);

    /* Pre-offset ref_y_buf to integer (0,0) sample so mc_job_run avoids pad_t * buf_stride multiply */
    job->ref_y_buf = ref_y_buf + (pad_t ? (buf_stride << 1) : 0u) + (uint32_t)pad_l;
    job->ref_uv_buf = ref_uv_buf;
    job->buf_stride = buf_stride;
    job->cbuf_stride = cbuf_stride;
    job->dx = dx;
    job->dy = dy;
    job->cdx = cdx;
    job->cdy = cdy;
    job->ref_idx = ref_idx;
    job->ra = 0u;   /* rows fetched aligned: c64avc_mc_job_run_c64x needs no realign */
    job->valid = 1;
}
#endif

/* Stage 2 of inter MC partition: run luma + chroma SIMD interpolation from L2 ref_buf.
 * Supports coalesced multi-MB runs (pw = 32, 48, 64 with ph = 16) in 16-wide strips. */
#ifdef _TMS320C6X
#define mc_job_run c64avc_mc_job_run_c64x
#else
C64_HOT static C64_NOINLINE void mc_job_run(c64avc_dec_t *dec, const mc_job_t *job)
{
    int16_t *mc_tmp = dec->scr->mc_tmp;
    const uint8_t *ys = job->ref_y_buf;
    const uint8_t *uvs = job->ref_uv_buf;
    uint8_t *dy_p = job->dst_y;
    uint8_t *duv_p = job->dst_uv;
    int pw = job->pw;

    if (!job->valid) {
        mc_fill_gray(dy_p, duv_p, pw, job->ph, job->cpw, job->cph);
        return;
    }

    if (pw <= 16) {
        c64avc_mc_luma(ys, job->buf_stride, dy_p, C64AVC_MAX_WIDTH,
                       pw, job->ph, job->dx, job->dy, mc_tmp);
        c64avc_mc_chroma_nv12(uvs, job->cbuf_stride, duv_p, C64AVC_MAX_WIDTH,
                              job->cpw, job->cph, job->cdx, job->cdy);
    } else {
        uint32_t bs = job->buf_stride;
        uint32_t cbs = job->cbuf_stride;
        int dx = job->dx, dy = job->dy;
        int cdx = job->cdx, cdy = job->cdy;
        int rem = pw;
        do {
            c64avc_mc_luma(ys, bs, dy_p, C64AVC_MAX_WIDTH, 16, 16, dx, dy, mc_tmp);
            c64avc_mc_chroma_nv12(uvs, cbs, duv_p, C64AVC_MAX_WIDTH, 8, 8, cdx, cdy);
            ys += 16;
            dy_p += 16;
            uvs += 16;
            duv_p += 16;
            rem -= 16;
        } while (rem > 0);
    }

    if (dec->sh.wp_active) {
        const c64avc_slice_hdr_t *sh = &dec->sh;
        int ref_idx = job->ref_idx;
        apply_wp_luma(job->dst_y, C64AVC_MAX_WIDTH, pw, job->ph,
                      (int32_t)sh->luma_weight[ref_idx],
                      (int32_t)sh->luma_offset[ref_idx],
                      (int)sh->luma_log2_weight_denom);
        apply_wp_chroma_nv12(job->dst_uv, C64AVC_MAX_WIDTH, job->cpw, job->cph,
                             (int32_t)sh->chroma_weight[ref_idx][0],
                             (int32_t)sh->chroma_offset[ref_idx][0],
                             (int32_t)sh->chroma_weight[ref_idx][1],
                             (int32_t)sh->chroma_offset[ref_idx][1],
                             (int)sh->chroma_log2_weight_denom);
    }
}
#endif

/* Inter residual add moved to c64avc_itrans_add_inter_mb() in c64avc_itrans.c */

/*
 * Reconstruct an Inter macroblock (P_Skip, P_16x16, P_16x8, P_8x16, P_8x8, P_8x8ref0)
 * into L2SCR row_y / row_uv using ping-pong QDMA prefetch, then add decoded residuals.
 */
C64_HOT C64_NOINLINE void c64avc_reconstruct_inter_mb(c64avc_dec_t *dec, c64avc_mb_t *mb, uint32_t mb_x, uint32_t mb_y)
{
    c64avc_l2scr_t *scr = dec->scr;
    uint32_t mbt = (uint32_t)mb->mb_type;
    int sub;

    /* ---- Fast path: P_Skip & P_16x16 (1 partition) ---- */
    if ((mbt & ~1u) == (uint32_t)MB_P_SKIP) {
        mc_job_t j0;
        mc_job_submit(dec, mb, mb_x, mb_y, MC_POS(0, 0, 0), MC_DIM(0, 16, 16), &j0);
        if (j0.valid) {
            mc_qdma_wait(scr);
        }
        mc_job_run(dec, &j0);
        if (mbt == (uint32_t)MB_P_SKIP || (mb->cbp_luma | mb->cbp_chroma) == 0u) {
            return;
        }
    } else if (mbt == (uint32_t)MB_P_16x8 || mbt == (uint32_t)MB_P_8x16) {
        /* 2 partitions: ping-pong slot 0 and slot 1 so partition 1 QDMA overlaps partition 0 MC */
        mc_job_t j0, j1;
        if (mbt == (uint32_t)MB_P_16x8) {
            mc_job_submit(dec, mb, mb_x, mb_y, MC_POS(0, 0, 0), MC_DIM(0, 16, 8), &j0);
            if (j0.valid) {
                mc_qdma_wait(scr);
            }
            mc_job_submit(dec, mb, mb_x, mb_y, MC_POS(8, 0, 8), MC_DIM(1, 16, 8), &j1);
        } else {
            mc_job_submit(dec, mb, mb_x, mb_y, MC_POS(0, 0, 0), MC_DIM(0, 8, 16), &j0);
            if (j0.valid) {
                mc_qdma_wait(scr);
            }
            mc_job_submit(dec, mb, mb_x, mb_y, MC_POS(2, 8, 0), MC_DIM(1, 8, 16), &j1);
        }
        mc_job_run(dec, &j0);
        if (j1.valid) {
            mc_qdma_wait(scr);
        }
        mc_job_run(dec, &j1);
        if ((mb->cbp_luma | mb->cbp_chroma) == 0u) {
            return;
        }
    } else if (mbt == (uint32_t)MB_P_8x8 || mbt == (uint32_t)MB_P_8x8ref0) {
        /* 4..16 sub-partitions: ping-pong slot 0 / slot 1 across consecutive sub-partitions */
        mc_job_t jobs[2];
        int has_prev = 0;
        uint32_t cur_slot = 0u;
        for (sub = 0; sub < 4; sub++) {
            uint32_t sx = (uint32_t)((sub & 1) << 3);
            uint32_t sy = (uint32_t)((sub >> 1) << 3);
            uint32_t b0 = (uint32_t)(((sub >> 1) << 3) + ((sub & 1) << 1));
            uint32_t st = (uint32_t)mb->sub_mb_type[sub];
            uint32_t pw = (st <= 3u && (st & 2u)) ? 4u : 8u;
            uint32_t ph = (st <= 3u && (st & 1u)) ? 4u : 8u;
            uint32_t dy8, dx8;
            for (dy8 = 0u; dy8 < 8u; dy8 += ph) {
                for (dx8 = 0u; dx8 < 8u; dx8 += pw) {
                    uint32_t next_slot = cur_slot;
                    mc_job_submit(dec, mb, mb_x, mb_y,
                                  MC_POS(b0 + dy8 + (dx8 >> 2), sx + dx8, sy + dy8),
                                  MC_DIM(next_slot, pw, ph), &jobs[next_slot]);
                    if (has_prev) {
                        /* Overlap next_slot QDMA with prev_slot MC compute! */
                        mc_job_run(dec, &jobs[next_slot ^ 1u]);
                    }
                    if (jobs[next_slot].valid) {
                        mc_qdma_wait(scr);
                    }
                    has_prev = 1;
                    cur_slot = next_slot ^ 1u;
                }
            }
        }
        if (has_prev) {
            mc_job_run(dec, &jobs[cur_slot ^ 1u]);
        }
        if ((mb->cbp_luma | mb->cbp_chroma) == 0u) {
            return;
        }
    } else {
        return;
    }

    c64avc_itrans_add_inter_mb(dec, mb, mb_x);
}

/* Pre-submit a single 16x16 inter MB's QDMA into ref_buf[0] (overlaps CABAC of MBs 1..3 in batch) */
C64_HOT void c64avc_mc_prefetch_mb(c64avc_dec_t *dec, const c64avc_mb_t *mb, uint32_t mb_x, uint32_t mb_y,
                                   c64avc_mc_job_t *job_out)
{
    mc_job_submit(dec, mb, mb_x, mb_y, MC_POS(0, 0, 0), MC_DIM(0, 16, 16), job_out);
}

/* Count consecutive P_Skip/P_16x16 MBs starting at mb0 (up to max_run) sharing identical ref_idx and unclamped MV */
#ifdef _TMS320C6X
#define mc_count_run c64avc_mc_count_run_c64x
#else
C64_HOT static C64_NOINLINE uint32_t mc_count_run(const c64avc_dec_t *dec, const c64avc_mb_t *mb0,
                                                  uint32_t max_run, uint32_t cx, uint32_t mb_y)
{
    int8_t ref0;
    int32_t mvx, mvy, pic_w, pic_h, rx, ry, rem_x;
    uint32_t limit, run;
    const c64avc_mb_t *nm;

    if (max_run <= 1u) {
        return 1u;
    }
    mvx = (int32_t)mb0->mv_l0[0][0];
    mvy = (int32_t)mb0->mv_l0[0][1];
    pic_w = (int32_t)dec->cur_mb_w << 4;
    pic_h = (int32_t)dec->cur_mb_h << 4;
    rx = (int32_t)(cx << 4) + (mvx >> 2);
    ry = (int32_t)(mb_y << 4) + (mvy >> 2);
    rem_x = pic_w - rx;

    if (rx < 0 || ry < 0 || ry + 16 > pic_h || rem_x < 32) {
        return 1u;
    }
    limit = (uint32_t)(rem_x >> 4);
    if (limit > max_run) {
        limit = max_run;
    }

    ref0 = mb0->ref_l0[0];
    nm = mb0 + 1;
    for (run = 1u; run < limit; run++, nm++) {
        if (((uint32_t)nm->mb_type & ~1u) != (uint32_t)MB_P_SKIP ||
            nm->ref_l0[0] != ref0 ||
            (int32_t)nm->mv_l0[0][0] != mvx ||
            (int32_t)nm->mv_l0[0][1] != mvy) {
            break;
        }
    }
    return run;
}
#endif

/*
 * Reconstruct a batch of n (1..C64AVC_MB_BATCH) parsed MBs at (mb_x0..mb_x0+n-1, mb_y) with:
 *   - inter-MB ping-pong QDMA prefetch overlapping previous MB's MC+IDCT / Intra recon,
 *   - wide 2D QDMA coalescing across consecutive identical-MV P_Skip/P_16x16 MBs,
 *   - zero struct copy of job0 (pointer-based ping-pong), pointer-walked MB loop.
 */
C64_HOT void c64avc_reconstruct_mb_batch(c64avc_dec_t *dec, uint32_t mb_x0, uint32_t mb_y, uint32_t n,
                                         int has_pref0, const c64avc_mc_job_t *job0)
{
    c64avc_l2scr_t *scr = dec->scr;
    c64avc_mb_t *mb = scr->mb;
    mc_job_t jobs[2];
    const mc_job_t *pref_job = has_pref0 ? job0 : NULL;
    uint32_t cur_slot = 0u;
    uint32_t pref_run = 1u;
    uint32_t cx = mb_x0;
    uint32_t rem = n;

    while (rem > 0u) {
        uint32_t mbt = (uint32_t)mb->mb_type;

        if (mbt <= (uint32_t)MB_I_PCM) {
            /* Pre-submit next MB's QDMA before Intra recon (Intra never touches ref_buf) */
            if (rem > 1u) {
                const c64avc_mb_t *nmb = mb + 1;
                if (((uint32_t)nmb->mb_type & ~1u) == (uint32_t)MB_P_SKIP) {
                    pref_run = mc_count_run(dec, nmb, rem - 1u, cx + 1u, mb_y);
                    mc_job_submit(dec, nmb, cx + 1u, mb_y, MC_POS(0, 0, 0),
                                  MC_DIM(cur_slot, pref_run << 4, 16u), &jobs[cur_slot]);
                    pref_job = &jobs[cur_slot];
                }
            }
            c64avc_reconstruct_intra_mb(dec, mb, cx, mb_y);
            mb++;
            cx++;
            rem--;
        } else if ((mbt & ~1u) == (uint32_t)MB_P_SKIP) {
            uint32_t run, j;
            uint32_t next_slot = cur_slot ^ 1u;
            const mc_job_t *cur_job;
            c64avc_mb_t *rmb;

            if (pref_job) {
                cur_job = pref_job;
                run = pref_run;
                pref_job = NULL;
            } else {
                run = mc_count_run(dec, mb, rem, cx, mb_y);
                mc_job_submit(dec, mb, cx, mb_y, MC_POS(0, 0, 0),
                              MC_DIM(cur_slot, run << 4, 16u), &jobs[cur_slot]);
                cur_job = &jobs[cur_slot];
            }

            if (cur_job->valid) {
                mc_qdma_wait(scr);
            }

            /* Overlap next MB/run QDMA fetch into next_slot with this run's MC + IDCT! */
            if (run < rem) {
                const c64avc_mb_t *nmb = mb + run;
                if (((uint32_t)nmb->mb_type & ~1u) == (uint32_t)MB_P_SKIP) {
                    pref_run = mc_count_run(dec, nmb, rem - run, cx + run, mb_y);
                    mc_job_submit(dec, nmb, cx + run, mb_y, MC_POS(0, 0, 0),
                                  MC_DIM(next_slot, pref_run << 4, 16u), &jobs[next_slot]);
                    pref_job = &jobs[next_slot];
                }
            }

            mc_job_run(dec, cur_job);
            rmb = mb;
            for (j = 0u; j < run; j++, rmb++) {
#ifdef _TMS320C6X
                if (rmb->mb_type != MB_P_SKIP && _amem2_const(&rmb->cbp_luma) != 0u) {
                    c64avc_itrans_add_inter_mb(dec, rmb, cx + j);
                }
#else
                if (rmb->mb_type != MB_P_SKIP && (rmb->cbp_luma | rmb->cbp_chroma) != 0u) {
                    c64avc_itrans_add_inter_mb(dec, rmb, cx + j);
                }
#endif
            }

            cur_slot = next_slot;
            mb += run;
            cx += run;
            rem -= run;
        } else {
            /* Multi-partition inter MB (P_16x8, P_8x16, P_8x8): uses both ref_buf slots internally */
            c64avc_reconstruct_inter_mb(dec, mb, cx, mb_y);
            mb++;
            cx++;
            rem--;
        }
    }
}
