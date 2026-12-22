/*
 * c64avc_qdma.c: QDMA memory transfer abstraction.
 *   - PC (!defined(_TMS320C6X)) or DSP with -DC64AVC_QDMA_CPU: synchronous memcpy.
 *   - DM642 DSP (_TMS320C6X): hardware QDMA (QSRC/QCNT/QDST/QIDX/QSOPT at 0x02000004..0x02000020)
 *     with GIE interrupt protection and L2-SRAM marker completion (zero B14 globals).
 * Strict C89 + <stdint.h> for TI CGT 7.4.24 (-mv6400 --gcc) and host gcc.
 */
#include <stddef.h>
#include <string.h>

#include "c64avc_internal.h"

/* Compile-time layout assertions for c64avc_qdma_c64x.asm */
#ifdef _TMS320C6X
typedef char c64avc_chk_qdma_marker[
    (offsetof(c64avc_l2scr_t, qdma_marker_src) == 56304u &&
     offsetof(c64avc_l2scr_t, qdma_marker_dst) == 56336u) ? 1 : -1];
#endif

#if defined(_TMS320C6X) && !defined(C64AVC_QDMA_CPU)

#include <c6x.h>

/* DM642 QDMA registers (SPRU234C 4.9); writing QSOPT submits the transfer */
#define QDMA_QSRC       0x02000004u
#define QDMA_QCNT       0x02000008u
#define QDMA_QDST       0x0200000cu
#define QDMA_QIDX       0x02000010u
#define QDMA_QSOPT      0x02000020u
#define QDMA_WR(a, v)   (*(volatile uint32_t *)(uintptr_t)(a) = (v))

/*
 * QOPT base (SPRU234C Table 4-26):
 *   PRI=3 (low, 0x60000000), ESIZE=00b (32-bit), 2DS=0, SUM=01b (inc, 0x01000000),
 *   2DD=0, DUM=01b (inc, 0x00200000), TCINT=0, FS=1 (0x00000001).
 */
#define QDMA_OPT_BASE   0x61200001u
#define QDMA_OPT_ES16   0x08000000u  /* ESIZE = 01b (16-bit) */
#define QDMA_OPT_ES8    0x10000000u  /* ESIZE = 10b (8-bit)  */
#define QDMA_OPT_2DS    0x04000000u  /* 2D source            */
#define QDMA_OPT_2DD    0x00800000u  /* 2D destination       */

C64_INLINE void qdma_submit(uint32_t src, uint32_t dst,
                            uint32_t cnt, uint32_t idx, uint32_t opt)
{
    uint32_t csr = CSR;
    CSR = csr & ~1u;
    QDMA_WR(QDMA_QSRC,  src);
    QDMA_WR(QDMA_QCNT,  cnt);
    QDMA_WR(QDMA_QDST,  dst);
    QDMA_WR(QDMA_QIDX,  idx);
    QDMA_WR(QDMA_QSOPT, opt);
    if (csr & 1u)
        CSR |= 1u;
}

void c64avc_qdma_init(c64avc_l2scr_t *scr)
{
    if (!scr)
        return;
    *(volatile uint32_t *)&scr->qdma_marker_src[0] = 0u;
    *(volatile uint32_t *)&scr->qdma_marker_dst[0] = 0u;
}

C64_HOT void c64avc_qdma_copy_1d(void *dst, const void *src, uint32_t bytes)
{
    uint32_t s = (uint32_t)(uintptr_t)src;
    uint32_t d = (uint32_t)(uintptr_t)dst;

    while (bytes > 0u) {
        uint32_t align = (s | d | bytes) & 3u;
        uint32_t es_opt;
        uint32_t shift;
        uint32_t max_bytes;
        uint32_t chunk;

        if (align == 0u) {
            es_opt    = 0u;
            shift     = 2u;
            max_bytes = 65535u << 2;
        } else if ((align & 1u) == 0u) {
            es_opt    = QDMA_OPT_ES16;
            shift     = 1u;
            max_bytes = 65535u << 1;
        } else {
            es_opt    = QDMA_OPT_ES8;
            shift     = 0u;
            max_bytes = 65535u;
        }

        chunk = (bytes > max_bytes) ? max_bytes : bytes;
        qdma_submit(s, d, chunk >> shift, 0u, QDMA_OPT_BASE | es_opt);
        s     += chunk;
        d     += chunk;
        bytes -= chunk;
    }
}

#if 0 /* Implemented in hand-scheduled C64x asm (src/c64x/c64avc_qdma_c64x.asm) */
C64_HOT void c64avc_qdma_copy_2d(void *dst, uint32_t dst_stride,
                                 const void *src, uint32_t src_stride,
                                 uint32_t row_bytes, uint32_t n_rows)
{
    uint32_t s;
    uint32_t d;
    uint32_t dim_opt = 0u;
    uint32_t pitch   = 0u;

    if (row_bytes == 0u || n_rows == 0u)
        return;

    if (n_rows == 1u || (src_stride == row_bytes && dst_stride == row_bytes)) {
        c64avc_qdma_copy_1d(dst, src, row_bytes * n_rows);
        return;
    }

    s = (uint32_t)(uintptr_t)src;
    d = (uint32_t)(uintptr_t)dst;

    /*
     * DM642 EDMA2 QDMA 2D transfers are always block-synchronized (FS=1, SPRU234C 1.4.2.2 / 1.16.1):
     * SUM/DUM=01 increments by row_bytes within each array, then adds signed 16-bit FRMIDX (gap = stride - row_bytes).
     *   - dst packed (MC prefetch SDRAM -> L2): 2DS=1, 2DD=0, FRMIDX=src_stride - row_bytes
     *   - src packed (row flush L2 -> SDRAM):   2DS=0, 2DD=1, FRMIDX=dst_stride - row_bytes
     *   - equal strides:                        2DS=1, 2DD=1, FRMIDX=src_stride - row_bytes
     *   - distinct non-packed strides:          submit one 1D QDMA per row
     */
    if (dst_stride == row_bytes && src_stride >= row_bytes && (src_stride - row_bytes) <= 32767u) {
        dim_opt = QDMA_OPT_2DS;
        pitch   = src_stride - row_bytes;
    } else if (src_stride == row_bytes && dst_stride >= row_bytes && (dst_stride - row_bytes) <= 32767u) {
        dim_opt = QDMA_OPT_2DD;
        pitch   = dst_stride - row_bytes;
    } else if (src_stride == dst_stride && src_stride >= row_bytes && (src_stride - row_bytes) <= 32767u) {
        dim_opt = QDMA_OPT_2DS | QDMA_OPT_2DD;
        pitch   = src_stride - row_bytes;
    }

    if (dim_opt != 0u && row_bytes <= 65535u && n_rows <= 65536u) {
        uint32_t align = (s | d | row_bytes | pitch) & 3u;
        uint32_t es_opt;
        uint32_t elecnt;
        uint32_t cnt;

        if (align == 0u) {
            es_opt = 0u;
            elecnt = row_bytes >> 2;
        } else if ((align & 1u) == 0u) {
            es_opt = QDMA_OPT_ES16;
            elecnt = row_bytes >> 1;
        } else {
            es_opt = QDMA_OPT_ES8;
            elecnt = row_bytes;
        }

        cnt = ((n_rows - 1u) << 16) | elecnt;
        qdma_submit(s, d, cnt, pitch << 16, QDMA_OPT_BASE | es_opt | dim_opt);
        return;
    }

    /* Fallback: two distinct non-packed strides -> per-row 1D QDMA */
    {
        const uint8_t *sp = (const uint8_t *)src;
        uint8_t       *dp = (uint8_t *)dst;
        uint32_t       r;
        for (r = 0u; r < n_rows; r++) {
            c64avc_qdma_copy_1d(dp, sp, row_bytes);
            sp += src_stride;
            dp += dst_stride;
        }
    }
}
#endif /* c64avc_qdma_c64x.asm */

void c64avc_qdma_rep_row(void *dst, uint32_t dst_stride,
                         const void *src_row, uint32_t row_bytes, uint32_t n_rows)
{
    uint32_t s, d;

    if (row_bytes == 0u || n_rows == 0u)
        return;

    s = (uint32_t)(uintptr_t)src_row;
    d = (uint32_t)(uintptr_t)dst;

    /*
     * Single 2D QDMA row replication (SPRU234C 1.4.2.2, FS=1):
     * With 2DS=1, SUM=01, FS=1, hardware advances src by row_bytes + (int16_t)FRMIDX after each array.
     * Setting FRMIDX = -(int32_t)row_bytes re-reads src_row for every array while 2DD=0 increments
     * dst by row_bytes each array (requires dst_stride == row_bytes <= 32768).
     */
    if (dst_stride == row_bytes && ((s | d | row_bytes) & 3u) == 0u &&
        row_bytes <= 32768u && n_rows <= 65536u) {
        uint32_t cnt = ((n_rows - 1u) << 16) | (row_bytes >> 2);
        uint32_t idx = ((uint32_t)(-(int32_t)row_bytes) & 0xffffu) << 16;
        qdma_submit(s, d, cnt, idx, QDMA_OPT_BASE | QDMA_OPT_2DS);
        return;
    }

    {
        uint8_t *dp = (uint8_t *)dst;
        uint32_t r;
        for (r = 0u; r < n_rows; r++) {
            c64avc_qdma_copy_1d(dp, src_row, row_bytes);
            dp += dst_stride;
        }
    }
}

#if 0 /* Implemented in hand-scheduled C64x asm (src/c64x/c64avc_qdma_c64x.asm) */
C64_HOT void c64avc_qdma_wait(c64avc_l2scr_t *scr)
{
    volatile uint32_t *msrc;
    volatile uint32_t *mdst;
    uint32_t           seq;

    if (!scr)
        return;

    msrc = (volatile uint32_t *)&scr->qdma_marker_src[0];
    mdst = (volatile uint32_t *)&scr->qdma_marker_dst[0];
    seq  = *msrc + 1u;
    if (seq == 0u)
        seq = 1u;
    *msrc = seq;

    /* Requests on one priority level (PRI=3) complete in order (SPRU234C 4.5) */
    qdma_submit((uint32_t)(uintptr_t)msrc, (uint32_t)(uintptr_t)mdst, 1u, 0u, QDMA_OPT_BASE);
    while (*mdst != seq)
        ;
}
#endif /* c64avc_qdma_c64x.asm */

#else /* PC or DSP with -DC64AVC_QDMA_CPU */

void c64avc_qdma_init(c64avc_l2scr_t *scr)
{
    if (!scr)
        return;
    scr->qdma_marker_src[0] = 0u;
    scr->qdma_marker_dst[0] = 0u;
}

C64_HOT void c64avc_qdma_copy_1d(void *dst, const void *src, uint32_t bytes)
{
    if (bytes > 0u)
        memcpy(dst, src, bytes);
}

C64_HOT void c64avc_qdma_copy_2d(void *dst, uint32_t dst_stride,
                                 const void *src, uint32_t src_stride,
                                 uint32_t row_bytes, uint32_t n_rows)
{
    const uint8_t *sp;
    uint8_t       *dp;
    uint32_t       r;

    if (row_bytes == 0u || n_rows == 0u)
        return;

    if (src_stride == row_bytes && dst_stride == row_bytes) {
        memcpy(dst, src, row_bytes * n_rows);
        return;
    }

    sp = (const uint8_t *)src;
    dp = (uint8_t *)dst;
    for (r = 0u; r < n_rows; r++) {
        memcpy(dp, sp, row_bytes);
        sp += src_stride;
        dp += dst_stride;
    }
}

void c64avc_qdma_rep_row(void *dst, uint32_t dst_stride,
                         const void *src_row, uint32_t row_bytes, uint32_t n_rows)
{
    uint8_t *dp = (uint8_t *)dst;
    uint32_t r;

    if (row_bytes == 0u || n_rows == 0u)
        return;
    for (r = 0u; r < n_rows; r++) {
        memcpy(dp, src_row, row_bytes);
        dp += dst_stride;
    }
}

C64_HOT void c64avc_qdma_wait(c64avc_l2scr_t *scr)
{
    (void)scr;
}

#endif /* _TMS320C6X && !C64AVC_QDMA_CPU */
