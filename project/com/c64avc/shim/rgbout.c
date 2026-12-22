/*
 * rgbout: SEI bootstrap, host-RAM mailbox handshake, changed-row conversion into an SDRAM staging frame and
 * asynchronous PCI master writes (pcim jobs) into the displayable's VRAM buffers. Contract and design:
 * rgbout.h. C89 + stdint.
 *
 * Per picture (get-picture call, task context):
 *   1. collect the previous job if it ended (done_seq, or its error / its rows back into the dirty map);
 *   2. master-read the host block (52 B, twice until two reads agree) into L2; magic, version and session
 *      must match, else the pool path; enable 0: the pool path (a running job is stopped first);
 *   3. checks: fmt YCbCr 4:2:2 (yuvpack; any other format is refused), geometry and addresses (last_err 2 / 3);
 *      a change of fmt marks all buffers dirty whole;
 *   4. a picture that waits (below) is started if the bus is free by now (pump);
 *   5. the decision: backlog = sent - decoded >= RGBOUT_SKIP_BACKLOG and a job runs or a picture waits -> not
 *      converted, skipped; else convert the picture and compare it with the newest staging frame (stage_*: the strips
 *      that differ are written into a staging frame nothing else needs: in place, or another one while a job reads
 *      the newest or a picture waits in it; their 4-row groups are dirty for all three buffers); the buffer queued
 *      last has no dirty row, or the picture equals the one that waits -> "same" (counted, the DSP block written
 *      if no job runs); else the picture is the one that waits now (W; one that waited before is replaced: "latest
 *      wins", counted skipped);
 *   6. pump: no job runs (one at a time) and the host acked the picture before the last done (ack >= done_seq - 1)
 *      -> the job starts: state = 1, the target buffer's dirty rows in <= 40 KB segments from frame newest, the DSP
 *      block +0x48..+0x7f, then +0x40..+0x47 (magic, done_seq). Else the picture waits: get-picture returns at once
 *      if the host has sent more to decode (the next get-picture or rgbout_pump starts it), and waits for the job
 *      and the ack itself only when it has not (RGBOUT_JOB_WAIT_MS, RGBOUT_ACK_WAIT_MS, then given up);
 *   7. the job runs while the next pictures decode and convert; done_seq counts when it has ended.
 * Three staging frames: frame R.newest holds every row's last conversion; stale[i] has the 2-row strips in
 * which frame i may differ from it. Three displayable buffers: pend[b] has every 4-row group in which buffer b
 * may differ from frame R.newest, so a group that changed reaches every buffer when it is next written. The buffer
 * written is the one after the last picture done (0, 1, 2, 0, ...): never one of the two that got the last two
 * done_seqs, which are the only ones the host can show or flip to once it acked done_seq - 1. Changes are found by
 * pixel comparison rather than macroblock-level dirty flags (which can mark every row on streams with periodic
 * intra refresh columns or zero-MV residual blocks).
 * The mailbox address is written only after a host block from it had the right magic, version and session.
 */
#include <stdint.h>
#include <string.h>

#include "rgbout.h"
#include "pcim.h"
#include "clkpub.h"
#include "shim.h"
#include "shim_image.h"

rgbout_stats_t rgbout_stats;
#ifndef _TMS320C6X
void (*rgbout_host_on_picture)(const avcd_out_t *o, const yuvpack_stream_t *m);
const void *(*rgbout_host_dma_src)(const void *src, uint32_t bytes);
uint32_t (*rgbout_host_partial)(uint32_t quads);
void (*rgbout_host_on_wait)(int what);
#define WAIT_EV(x) do { if (rgbout_host_on_wait) rgbout_host_on_wait(x); } while (0)
#else
#define WAIT_EV(x) ((void)0)
#endif

#ifdef _TMS320C6X
typedef int (*dbg_printf_fn)(int level, const char *fmt, ...);
typedef void (*cache_fn)(void *addr, uint32_t bytes, int wait);
typedef uint32_t (*htime_fn)(void);
typedef uint32_t (*hwi_off_fn)(void);
typedef void (*hwi_restore_fn)(uint32_t key);
#define LOG(args)             (((dbg_printf_fn)IMG_DBG_PRINTF) args)
#define CACHE_WBINV_L1D(a, n) (((cache_fn)IMG_CACHE_WBINV_L1D)((a), (n), 1))
#define CACHE_WB(a, n)        (((cache_fn)IMG_CACHE_WB_RANGE)((a), (n), 1))
#define CACHE_INV_L2(a, n)    (((cache_fn)IMG_CACHE_INV_L2)((a), (n), 1))
#define HTIME()               (((htime_fn)IMG_HTIME)())
#define HWI_OFF()             (((hwi_off_fn)IMG_HWI_DISABLE)())
#define HWI_RESTORE(k)        (((hwi_restore_fn)IMG_HWI_RESTORE)(k))
#define STAGE                 ((uint32_t *)RGBOUT_STAGE_ADDR)
#define WR(a, v)              (*(volatile uint32_t *)(a) = (v))
/* QDMA (SPRU234C 4.9): QSRC, QCNT, QDST, QIDX are written, the write of the pseudo-register QSOPT submits. BMW's
 * own QDMA users (e.g. 0x81f25f60..0x81f25f90) write all of them with GIE off each time, so ours never meet a
 * half-written set and never change theirs. */
#define QDMA_QSRC             0x02000004u
#define QDMA_QCNT             0x02000008u
#define QDMA_QDST             0x0200000cu
#define QDMA_QIDX             0x02000010u
#define QDMA_QSOPT            0x02000020u
#else
#define LOG(args)             (shim_host_printf args)
#define CACHE_WBINV_L1D(a, n) ((void)(a), (void)(n))
#define CACHE_WB(a, n)        (shim_host_cache_wb((a), (n), 1))
#define CACHE_INV_L2(a, n)    ((void)(a), (void)(n))
#define HTIME()               (shim_host_htime())
static uint32_t stage_host[RGBOUT_STAGE_BYTES / 4u] __attribute__((aligned(128)));
#define STAGE                 stage_host
const uint8_t *rgbout_host_stage(uint32_t *bytes)
{
    *bytes = RGBOUT_STAGE_BYTES;
    return (const uint8_t *)stage_host;
}
#endif
/* QOPT: PRI 3 (low), ESIZE 32-bit, 1D source and destination, both incrementing, TCINT 0 (no CIPR bit, so no
 * transfer-complete code is taken from anyone), FS 1 (QDMA: one frame). SPRU234C table 4-26. */
#define QDMA_OPT              0x61200001u
#define QDMA_OPT_ES16         0x08000000u  /* ESIZE = 01b (16-bit) */
#define QDMA_OPT_ES8          0x10000000u  /* ESIZE = 10b (8-bit)  */
#define QDMA_OPT_2DS          0x04000000u  /* 2D source (SDRAM -> packed L2) */
#define L 10
#define HT_PER_MS 62500u           /* htime counts per ms (inferred, shim_image.h) */
#define CACHE_PIECE 0x20000u       /* cache_wb_range covers at most 65535 words per call (shim.c) */

/* host block words (+0x30 sent, +0x34 flags: not read, +0x38 third displayable buffer) */
enum { H_MAGIC, H_VERSION, H_CFG, H_ENABLE, H_FMT, H_W, H_H, H_STRIDE, H_BUF0, H_BUF1, H_ACK, H_SESSION, H_SENT,
       H_FLAGS, H_BUF2, H_WORDS };
/* DSP block words, at mailbox + 0x40 (+0x4c same, +0x70 decoded, +0x74 skipped, +0x78 ycc, +0x7c dsp_ver) */
enum { D_MAGIC, D_DONE, D_BUF, D_SAME, D_PICS, D_DROPS, D_STATE, D_ERR, D_CONV, D_PCI, D_SESSION, D_CFG,
       D_DECODED, D_SKIPPED, D_YCC, D_VER, D_WORDS };
#define MB_DSP   0x40u
#define IO_HOST  0x000u        /* in the L2 io area: host block read here */
#define IO_HOST2 0x080u        /* the second read of the host block */
#define IO_QSRC  0x0c0u        /* QDMA completion marker: the word copied ... */
#define IO_QDST  0x0e0u        /* ... here (L2 SRAM: EDMA and CPU are coherent there, SPRU610C table 31) */
/* the SDRAM block image (written back before a transfer reads it): DSP block, then the state word */
#define BLK_STATE 17u

#define QUADS  (RGBOUT_MAX_ROWS / 4u)          /* dirty maps: one bit per 4 picture rows */
#define QW     (QUADS / 32u)
/* staging maps: one bit per RGBOUT_QDMA_ROWS-row strip, the unit the conversion compares and writes (two per group) */
#define STRIPS (RGBOUT_MAX_ROWS / RGBOUT_QDMA_ROWS)
#define SW     (STRIPS / 32u)
#define MAX_SEGS (RGBOUT_MAX_ROWS + 4u)
/* staging frame i, byte addressed (rows of w * RGBOUT_BPP bytes) */
#define SF(i)  ((uint8_t *)STAGE + (i) * RGBOUT_STAGE_FRAME)

/* one picture's conversion: the host's fmt (YCbCr 4:2:2), and what it takes */
typedef struct conv {
    uint32_t fmt;                  /* the host's fmt, RGBOUT_FMT_OK */
    const yuvpack_xform_t *x;      /* the transform into BT.601, from the stream's colour and lim */
    uint32_t layout;               /* yuvpack layout (order | YUVPACK_SWAPC) */
    uint32_t ycc;                  /* the DSP block's ycc word for a picture converted so */
} conv_t;

#ifdef _TMS320C6X
#pragma DATA_ALIGN(blk, 128)
static uint32_t blk[32];
#else
static uint32_t blk[32] __attribute__((aligned(128)));
#endif
static pcim_seg_t segs[MAX_SEGS];

static struct {
    int have;                  /* a valid SEI was seen */
    uint32_t session, mbox;
    uint32_t done_seq, done_buf, next_buf, pictures, drops, last_err, conv_us, pci_us;
    uint32_t decoded, skipped, same;
    int cfg_valid;
    uint32_t cfg_seq;
    int pcim_state;            /* 0 not tried, 1 ok, -1 failed */
    uint32_t warned_hooks, warned_l2, warned_block, warned_read, warned_geo, warned_ver, logged_first;
    /* the job in flight (queued, not yet collected); job_stage: the staging frame it reads */
    int job;
    uint32_t job_buf, job_bytes, job_rows[QW], job_stage;
    /* staging: frame newest holds every row's last conversion; stale[i]: the strips in which frame i may differ from
     * it (stale[newest] is empty); the picture size the frames' rows are laid out for */
    int stage_init;
    uint32_t newest, prev, stale[RGBOUT_STAGES][SW], geo_w, geo_ht;    /* prev: the frame that was the newest before */
    int geo_rot;               /* 1: geo_w x geo_ht holds 90-deg CCW rotated portrait frames */
    /* 4-row groups in which buffer k may differ from staging frame newest; the buffer of the newest output */
    uint32_t pend[RGBOUT_BUFS][QW];
    int have_out;
    uint32_t last_buf;
    /* the RGBOUT_LOG_EVERY window (w_chg / w_cmp: rows of changed groups / rows compared) */
    uint32_t w_n, w_errs, w_cv, w_conv, w_jobs, w_pci, w_bytes, w_bl, w_rows, w_all, w_outs, w_wait, w_ack;
    uint32_t w_chg, w_cmp;
    uint32_t w_qpics, w_qwait, w_alt, w_rpics;
    /* the newest host block (a copy: the L2 io area may be taken by others while the pool is handed on) */
    uint32_t hb[H_WORDS];
    rgbout_pool_fn pool_fn;
    /* QDMA strips: off for the session after a failed check or a timeout; marker sequence; pictures since the
     * last self-check */
    int qdma_off;
    int q_used;                /* QDMA wrote the staging frame since the CPU path last invalidated it */
    uint32_t qseq, q_since_check;
    /* active format: the accepted fmt the buffers were last written in (0: none yet),
     * the last fmt described in the log, and the ycc word of the job in flight / done_seq / logged */
    uint32_t fmt_buf, fmt_logged, ycc_job, ycc_done, ycc_logged;
    int vui_have;
    uint32_t vui_mc;           /* rgbout_vui */
} R;


/* ---- rows converted during the decode ----
 * The decoder (c64avc) hands over every macroblock row once it is deblocked, while its pixels are in L2 SRAM
 * (rgbout_rows): they are converted there and brought into the picture's staging frame V.t at once, so that
 * get-picture finds the picture converted (it never reads the decoder's picture in SDRAM through the cache) and
 * only commits it. Speculative: the conversion, size and format are those of the last get-picture; if get-picture
 * finds another (or the picture is never output, or not this one), the rows are given up (stage_abandon) and the
 * picture is converted as before.
 * Which strips are written is decided without reading the staging frame where possible. Per staging frame and strip:
 * a valid bit and the 4-word sum of the SOURCE pixels (yuvpack_rows_sum) of the conversion the frame's strip holds
 * (key: transform, layout, width; whoever else writes a strip of a frame clears its bit: stage_refresh). For frame
 * t = V.t and frame newest N:
 *   t holds N's strip (t == N, or the strip is not stale in t): the sum is valid and differs -> the strip is written
 *     and counts as changed (the bytes may be equal all the same: a strip too many for the buffers, never one too
 *     few); else t's strip is read by QDMA and compared: written and changed if it differs.
 *   t lacks the strip (stale): it is written, unless its sum in t is valid and equal and the read of t's strip
 *     confirms it; it counts as changed unless the sum equals N's valid one and a read of N's strip confirms that.
 * So a frame's strip always ends as the picture's conversion, byte for byte, and V.sc never misses a strip.
 * Queue rule: at most one transfer of ours and its marker outstanding (L2ALLOC3), none at return (the decoder
 * queues its own next). */
static struct {
    int on;                    /* the running decode call's pictures may be converted by rows */
    const yuvpack_stream_t *m;
    uint32_t serial;           /* the picture the fields below belong to (the decoder's serial; 0: none) */
    int live;                  /* its rows are in V (V.open is this picture's) */
    int bad;                   /* no rows for this picture (not possible, or given up) */
    int final;                 /* the decode call returned it whole: get-picture may commit */
    uint32_t want;             /* the picture get-picture is about to be called for (rgbout_row_fetch) */
    conv_t cv;
    uint32_t w, ht, cfg;
    const uint8_t *src_y, *src_uv;     /* the returned picture */
    uint32_t next_y;           /* rows [0, next_y) are converted */
    uint32_t conv;             /* htime of its rows' conversion */
    uint32_t ack_n;            /* calls since the pump last asked the host for its ack */
    uint32_t ticks;            /* htime spent converting rows, all pictures (rgbout_row_ticks) */
    uint32_t part, skip;       /* PC test (rgbout_host_partial): give the rows up at this group; the picture to skip */
    /* the sums' key, the valid bits and the sums */
    const yuvpack_xform_t *kx;
    uint32_t kl, kw;
    uint32_t valid[RGBOUT_STAGES][SW];
    uint32_t sum[RGBOUT_STAGES][STRIPS][4];
} RW;
static void (*src_fn)(void);

void rgbout_set_src_fn(void (*f)(void)) { src_fn = f; }

/* htime counts -> microseconds (62.5 counts per us, inferred) */
static uint32_t ht_us(uint32_t t) { return t / 125u * 2u + (t % 125u) * 2u / 125u; }
/* htime since t0, 0 if the clock reads earlier than t0. htime = BIOS tick x 62500 + TIMER0.CNT is read without
 * a lock, so it can step back by up to one tick */
static uint32_t ht_since(uint32_t t0) { uint32_t d = HTIME() - t0; return d >= 0x80000000u ? 0u : d; }

void rgbout_set_pool_fn(rgbout_pool_fn f) { R.pool_fn = f; }
/* hand vdd's Scratch pool on (0) around a wait; take it back (1) */
static void pool(int take)
{
    if (R.pool_fn)
        R.pool_fn(take);
}

static void map_all(uint32_t *m) { memset(m, 0xff, QW * 4u); }
static int map_empty(const uint32_t *m, uint32_t quads)
{
    uint32_t q;
    for (q = 0; q < quads; q += 32u) {
        uint32_t w = m[q / 32u];
        if (quads - q < 32u)
            w &= (1u << (quads - q)) - 1u;
        if (w)
            return 0;
    }
    return 1;
}
static int quad_set(const uint32_t *m, uint32_t q) { return (int)((m[q >> 5] >> (q & 31u)) & 1u); }
static int strip_set(const uint32_t *m, uint32_t s) { return (int)((m[s >> 5] >> (s & 31u)) & 1u); }

/* The waiting picture ("latest wins"): converted, in staging frame R.newest, its transfer not started
 * because the one before still runs or the host's ack is too old. pump() starts it; a newer picture replaces it. */
static struct {
    int on;
    uint32_t w, ht, stride, ycc;
    int ack;                   /* the last pump found only the host's ack in its way */
    int late;                  /* it outlived its own get-picture call */
} W;

/* the picture that waits is not sent after all. counted: as skipped (decoded, never sent), or as a drop when only the
 * host's ack was in its way; not counted: the caller says what became of it (an error, the pool) */
static void wait_drop(int counted)
{
    if (!W.on)
        return;
    W.on = 0;
    WAIT_EV(0);
    if (!counted)
        return;
    if (W.ack) {
        R.drops++;
        rgbout_stats.drops++;
    } else {
        R.skipped++;
        rgbout_stats.skipped++;
    }
}

/* every buffer must be written whole next time (new session / cfg, enable 0, a foreign block, another fmt or picture
 * size): a picture that waits is the old configuration's */
static void all_dirty(void)
{
    uint32_t b;
    wait_drop(1);
    for (b = 0; b < RGBOUT_BUFS; b++)
        map_all(R.pend[b]);
    R.have_out = 0;
}

/* buf_bus[k] of the host block (+0x20, +0x24, +0x38) */
static uint32_t buf_bus(const uint32_t *h, uint32_t k) { return k < 2u ? h[H_BUF0 + k] : h[H_BUF2]; }
/* 1: a buffer address is missing, unaligned, or height rows of stride bytes from it pass the end of the bus */
static int bufs_bad(const uint32_t *h, uint32_t stride)
{
    uint32_t k;
    if (!h[H_H])
        return 1;
    for (k = 0; k < RGBOUT_BUFS; k++) {
        uint32_t b = buf_bus(h, k);
        if (!b || (b & 3u) || stride > (0xffffffffu - b) / h[H_H])
            return 1;
    }
    return 0;
}

static int hexval(const uint8_t *p, uint32_t n, uint32_t *out)
{
    uint32_t v = 0, i;
    for (i = 0; i < n; i++) {
        uint8_t c = p[i];
        v <<= 4;
        if (c >= '0' && c <= '9') v |= (uint32_t)(c - '0');
        else if (c >= 'A' && c <= 'F') v |= (uint32_t)(c - 'A' + 10);
        else if (c >= 'a' && c <= 'f') v |= (uint32_t)(c - 'a' + 10);
        else return -1;
    }
    *out = v;
    return 0;
}

static int pci_err(int e)
{
    return e == PCIM_E_ABORT ? RGBOUT_E_PCI_ABORT : e == PCIM_E_TIMEOUT ? RGBOUT_E_PCI_TIMEOUT : RGBOUT_E_PCI_OTHER;
}

static void cache_wb_all(void *a, uint32_t n)
{
    uint8_t *p = (uint8_t *)a;
    while (n) {
        uint32_t k = n > CACHE_PIECE ? CACHE_PIECE : n;
        CACHE_WB(p, k);
        p += k;
        n -= k;
    }
}

/* invalidate (no write-back) in L2 and L1D; only for ranges the CPU has written back already */
static void cache_inv_all(void *a, uint32_t n)
{
    uint8_t *p = (uint8_t *)a;
    while (n) {
        uint32_t k = n > CACHE_PIECE ? CACHE_PIECE : n;
        CACHE_INV_L2(p, k);
        CACHE_WBINV_L1D(p, k);
        p += k;
        n -= k;
    }
}

/* the DSP block image in SDRAM: blk[0..D_WORDS). ycc: the ycc word of the picture of done_seq. */
static void fill_block(uint32_t done_seq, uint32_t done_buf, uint32_t pictures, uint32_t state, uint32_t ycc)
{
    blk[D_MAGIC] = RGBOUT_DSP_MAGIC;
    blk[D_DONE] = done_seq;
    blk[D_BUF] = done_buf;
    blk[D_SAME] = R.same;
    blk[D_PICS] = pictures;
    blk[D_DROPS] = R.drops;
    blk[D_STATE] = state;
    blk[D_ERR] = R.last_err;
    blk[D_CONV] = R.conv_us;
    blk[D_PCI] = R.pci_us;
    blk[D_SESSION] = R.session;
    blk[D_CFG] = R.cfg_seq;
    blk[D_DECODED] = R.decoded;
    blk[D_SKIPPED] = R.skipped;
    blk[D_YCC] = ycc;
    blk[D_VER] = RGBOUT_VERSION;
    blk[BLK_STATE] = 1u;
}

/* The conversion for host fmt and the stream's colour m: 0, or -1 for any fmt that is not YCbCr 4:2:2
 * (refused: the caller answers last_err 2). The stream's range as the shim takes it (m->full: a stream without
 * a video signal type counts as full range, shim.c after_sps); BT.709 when matrix_coefficients == 1, else BT.601. */
static int conv_setup(conv_t *c, uint32_t fmt, const yuvpack_stream_t *m)
{
    uint32_t fl;
    c->fmt = fmt;
    c->x = 0;
    c->layout = 0;
    c->ycc = 0;
    if (!RGBOUT_FMT_OK(fmt))
        return -1;
    c->x = yuvpack_xform(m->full != 0, m->bt709 != 0, (fmt & RGBOUT_FMT_LIM) != 0u, &fl);
    c->layout = RGBOUT_FMT_ORDER(fmt) | ((fmt & RGBOUT_FMT_SWAPC) ? YUVPACK_SWAPC : 0u);
    c->ycc = RGBOUT_YCC_VALID | ((fl & YUVPACK_F_OUT_FULL) ? RGBOUT_YCC_OUT_FULL : 0u) |
             ((R.vui_have ? R.vui_mc : 2u) & 0xffu) << RGBOUT_YCC_MC_SHIFT | (m->full ? RGBOUT_YCC_IN_FULL : 0u) |
             ((fl & YUVPACK_F_REMATRIX) ? RGBOUT_YCC_REMATRIX : 0u) | ((fl & YUVPACK_F_COMPRESS) ? RGBOUT_YCC_COMPRESS : 0u);
    return 0;
}

void rgbout_vui(uint32_t matrix_coeffs)
{
    R.vui_have = 1;
    R.vui_mc = matrix_coeffs;
}

static void blk_wb(void)
{
    CACHE_WBINV_L1D(blk, sizeof(blk));
    CACHE_WB(blk, sizeof(blk));
}

static void stage_abandon(void);
/* DSP block, synchronously (no job may be running: it would race the job's own block): the body first,
 * then magic + done_seq, so done_seq changes last */
static int write_block(void)
{
    int e;
    fill_block(R.done_seq, R.done_buf, R.pictures, 0, R.ycc_done);
    blk_wb();
    e = pcim_xfer(1, blk + D_BUF, R.mbox + MB_DSP + 8u, (D_WORDS - 2u) * 4u);
    if (!e)
        e = pcim_xfer(1, blk, R.mbox + MB_DSP, 8u);
    if (e && R.warned_read++ < 4u)
        LOG((L, "rgb: DSP block write failed (pcim %d)", e));
    return e;
}

/* state = 0 alone (a job stopped before its block: the host waits for state 0) */
static void write_state0(void)
{
    blk[BLK_STATE] = 0;
    blk_wb();
    if (pcim_xfer(1, blk + BLK_STATE, R.mbox + MB_DSP + 4u * D_STATE, 4u) && R.warned_read++ < 4u)
        LOG((L, "rgb: state write failed"));
}


/* The job ended? Collect it: done_seq on success; else its rows back into the map, last_err and the DSP
 * block (state 0, done_seq unchanged). Returns the job's pcim error, or -1 (no job / still running). */
static int job_collect(void)
{
    pcim_job_result_t r;
    uint32_t i;
    if (!R.job || pcim_job_poll() != PCIM_JOB_ENDED || pcim_job_end(&r) != PCIM_OK)
        return -1;
    R.job = 0;
    R.pci_us = ht_us(r.ticks);
    if (r.err == PCIM_OK) {
        R.done_seq++;
        R.done_buf = R.job_buf;
        R.ycc_done = R.ycc_job;
        R.next_buf = (R.job_buf + 1u) % RGBOUT_BUFS;    /* never a buffer of the last two done_seqs */
        R.pictures++;
        rgbout_stats.pictures++;
        R.w_jobs++;
        R.w_pci += r.ticks;
        R.w_bytes += R.job_bytes;
        return PCIM_OK;
    }
    for (i = 0; i < QW; i++)            /* the buffer holds a mix now: those rows again next time */
        R.pend[R.job_buf][i] |= R.job_rows[i];
    R.last_buf = R.done_buf;            /* the screen still shows the buffer done before */
    if (r.err == PCIM_E_CANCELLED) {
        rgbout_stats.cancelled++;
        return r.err;
    }
    R.last_err = (uint32_t)pci_err(r.err);
    R.w_errs++;
    rgbout_stats.errors++;
    if (rgbout_stats.errors <= 8u || rgbout_stats.errors % 256u == 0)
        LOG((L, "rgb: picture %d: PCI error %d in segment %d (aborts %d timeouts %d busy %d)", R.pictures + 1u,
             r.err, r.done, pcim_stats.aborts, pcim_stats.timeouts, pcim_stats.busy));
    write_block();
    return r.err;
}


/* stop a running job between two segments and collect it. 1: it was stopped before its end (the DSP block
 * still says state 1: the caller writes it), 0: no job or it ended by itself, -1: it does not stop */
static int job_stop(void)
{
    int e;
    if (!R.job)
        return 0;
    pcim_job_cancel();
    pcim_job_wait(RGBOUT_JOB_WAIT_MS);
    e = job_collect();
    if (e < 0) {
        LOG((L, "rgb: transfer does not stop (pcim busy %d timeouts %d)", pcim_stats.busy, pcim_stats.timeouts));
        return -1;
    }
    return e == PCIM_E_CANCELLED;
}

int rgbout_sei(const uint8_t *nal, uint32_t len)
{
    const uint8_t *t;
    uint32_t ver, session, mbox;
    if (len < 19u || nal[0] != 0x06u || nal[1] != 0x05u || memcmp(nal + 3, RGBOUT_UUID, 16) != 0)
        return 0;
    rgbout_stats.n_sei++;
    t = nal + 19;
    if (len != RGBOUT_SEI_BYTES || nal[2] != 41u || memcmp(t, "CPRB:", 5) != 0 || t[7] != ':' || t[16] != ':' ||
        nal[44] != 0x80u || hexval(t + 5, 2, &ver) || hexval(t + 8, 8, &session) || hexval(t + 17, 8, &mbox) ||
        ver != 1u || (mbox & 3u) || mbox == 0) {
        if (rgbout_stats.n_sei_bad++ < 4u)
            LOG((L, "rgb: SEI with our UUID but bad payload (len %d): ignored", len));
        return 1;
    }
    if (!R.have || session != R.session) {
        /* the old session's transfer ends here: its state word to its own mailbox */
        if (R.have && job_stop() > 0)
            write_state0();
        wait_drop(1);                   /* (the old session's count) */
        R.have = 1;
        R.session = session;
        R.done_seq = 0;
        R.done_buf = RGBOUT_BUFS - 1u;
        R.next_buf = 0;
        R.pictures = R.drops = R.decoded = R.skipped = R.same = 0;
        R.ycc_job = R.ycc_done = 0;     /* the host cleared +0x78 with the rest of the DSP block */
        R.last_err = 0;
        R.cfg_valid = 0;
        R.qdma_off = 0;             /* a new session tries the QDMA strips again, with a self-check first */
        R.q_since_check = RGBOUT_QDMA_CHECK_EVERY;
        R.warned_block = R.warned_read = R.warned_ver = R.logged_first = 0;
        if (!R.stage_init) {
            /* what SDRAM holds at the first session: nothing of one frame is known to equal the other */
            R.stage_init = 1;
            R.newest = R.prev = 0;
            memset(R.stale[1], 0xff, sizeof(R.stale[0]) * (RGBOUT_STAGES - 1u));
        }
        all_dirty();
        rgbout_stats.sessions++;
        LOG((L, "rgb: session %x mailbox 0x%x (SEI %d)", session, mbox, rgbout_stats.n_sei));
        clkpub_session(session, mbox);      /* the clock block (clkpub.h) follows the session */
    } else if (mbox != R.mbox) {
        LOG((L, "rgb: session %x mailbox moved 0x%x -> 0x%x", session, R.mbox, mbox));
        R.warned_read = 0;
        clkpub_session(session, mbox);
    }
    R.mbox = mbox;
    return 1;
}

void rgbout_decoded(void)
{
    if (!R.have)
        return;
    R.decoded++;
    rgbout_stats.decoded++;
}

/* host block into io; 0 ok, else a pcim error. Read twice until two reads agree (at most 4 reads): the host
 * rewrites the block word by word while the DSP may be reading it (enable 0, fields, cfg_seq, enable 1),
 * and one 52-byte burst could see half of that. */
static int read_host(uint8_t *io)
{
    uint32_t i;
    int e = 0;
    for (i = 0; i < 4u; i++) {
        uint8_t *dst = io + (i & 1u ? IO_HOST2 : IO_HOST);
        CACHE_WBINV_L1D(dst, H_WORDS * 4u);
        e = pcim_xfer(0, dst, R.mbox, H_WORDS * 4u);
        CACHE_WBINV_L1D(dst, H_WORDS * 4u);
        if (e)
            return e;
        if (i && memcmp(io + IO_HOST, io + IO_HOST2, H_WORDS * 4u) == 0)
            break;
    }
    if (i == 4u)
        rgbout_stats.torn_reads++;
    /* the later of two that agree, or the last read; kept outside L2 (R.hb) */
    memcpy(R.hb, io + ((i & 1u) || i == 4u ? IO_HOST2 : IO_HOST), H_WORDS * 4u);
    return 0;
}

static int host_ok(const uint32_t *h)
{
    return h[H_MAGIC] == RGBOUT_HOST_MAGIC && h[H_VERSION] == RGBOUT_VERSION && h[H_SESSION] == R.session;
}

static void window_log(void)
{
    uint32_t n, wall_ms, kbs, ovl, dirty, sent;
    if (++R.w_n < RGBOUT_LOG_EVERY)
        return;
    n = R.w_jobs ? R.w_jobs : 1u;
    wall_ms = ht_us(R.w_pci) / 1000u;
    /* 32-bit only (the blob has no 64-bit division): bytes per ms of our transfers, then KB/s */
    kbs = wall_ms ? R.w_bytes / wall_ms * 1000u / 1024u : 0u;
    ovl = R.w_pci ? (R.w_wait < R.w_pci ? 100u - R.w_wait / (R.w_pci / 100u + 1u) : 0u) : 0u;
    /* dirty: rows of the 4-row groups that differed from the staging frame / rows compared (every converted
     * picture, "same" ones too); sent: rows written / rows of the pictures written. Both <= RGBOUT_LOG_EVERY x
     * RGBOUT_MAX_ROWS, so x 100 stays in 32 bits. */
    dirty = R.w_cmp ? R.w_chg * 100u / R.w_cmp : 0u;
    sent = R.w_all ? R.w_rows * 100u / R.w_all : 0u;
    /* short: the debug channel cuts lines at ~95 characters. Line 1: throughput and conversion stats (pci = bus
     * time of a transfer alongside decoding; KB/s = bytes over that time; f = yuvpack_fallbacks, slow-path calls;
     * fmt = what the buffers hold: uyvy = any YCbCr 4:2:2 fmt, - = nothing accepted yet); 2: lag cap, dirty
     * and sent rows, waits of the decode task; 3: PCI master sharing */
    LOG((L, "rgb: out %d drop %d err %d | conv %d pci %d us %d KB/s lock %d e%d f%d fmt %s", R.pictures, R.drops,
         R.w_errs, ht_us(R.w_conv / (R.w_cv ? R.w_cv : 1u)), ht_us(R.w_pci / n), kbs, pcim_stats.lock_waits,
         R.last_err, yuvpack_fallbacks(), R.fmt_buf ? "uyvy" : "-"));
    LOG((L, "rgb: dec %d skip %d same %d bl %d dirty %d%% sent %d%% | wait %d ack %d us ovl %d%%", R.decoded,
         R.skipped, rgbout_stats.same, R.w_bl, dirty, sent, ht_us(R.w_wait / (R.w_outs ? R.w_outs : 1u)),
         ht_us(R.w_ack / (R.w_outs ? R.w_outs : 1u)), ovl));
    /* hr = synchronous transfers whose lock the MASTEROK handler released directly (total) */
    LOG((L, "rgb: ipc max %d us tmo %d lost %d | abort %d tmo %d busy %d yield %d hr %d", ht_us(pcim_stats.ipc_wait_max),
         pcim_stats.ipc_lock_timeouts, pcim_stats.lost_ok, pcim_stats.aborts, pcim_stats.timeouts, pcim_stats.busy,
         pcim_stats.yields, pcim_stats.hwi_releases));
    /* window conversions (q = L2 strips + QDMA, c = through the cache), QDMA wait per QDMA picture,
     * self-checks / failed / timeouts (totals); alt = conversions into another staging frame under
     * a running transfer; late = jobs started before the host acked the previous picture (total) */
    LOG((L, "rgb: conv q %d c %d alt %d | qwait %d us chk %d bad %d tmo %d%s | late %d", R.w_qpics,
         R.w_cv - R.w_qpics, R.w_alt, ht_us(R.w_qwait / (R.w_qpics ? R.w_qpics : 1u)), rgbout_stats.qdma_checks,
         rgbout_stats.qdma_bad, rgbout_stats.qdma_tmo, R.qdma_off ? " OFF" : "", rgbout_stats.ack_late));
    /* pictures that waited for the bus: started by a later call / replaced by a newer one; not sent while the
     * previous transfer was still running (totals) */
    LOG((L, "rgb: waited: started %d replaced %d | busy %d", rgbout_stats.wait_starts, rgbout_stats.replaced,
         rgbout_stats.busy));
    /* pictures of the window converted by rows during decode; totals: such pictures, given up part-way,
     * strips read from a staging frame for them, strips written by QDMA (all paths) */
    LOG((L, "rgb: rows %d | all %d drop %d rd %d wr %d", R.w_rpics, rgbout_stats.row_pics, rgbout_stats.row_drops,
         rgbout_stats.row_reads, rgbout_stats.qdma_strips));
    pcim_stats.ipc_wait_max = 0;
    R.w_n = R.w_errs = R.w_cv = R.w_conv = R.w_jobs = R.w_pci = R.w_bytes = R.w_bl = 0;
    R.w_rows = R.w_all = R.w_outs = R.w_wait = R.w_ack = R.w_qpics = R.w_qwait = R.w_chg = R.w_cmp = R.w_alt = 0;
    R.w_rpics = 0;
}

static void refuse(uint32_t err)
{
    R.last_err = err;
    R.w_errs++;
    rgbout_stats.errors++;
    if (!R.job)
        write_block();
}

static void skip(void)
{
    R.skipped++;
    rgbout_stats.skipped++;
    if (!R.job)
        write_block();          /* decoded / skipped for the host; done_seq unchanged */
}

/* the host block says stop / not ours: a running job ends between two segments, with last_err 9 */
static void stop_for_host(const char *why)
{
    int s = job_stop();
    all_dirty();
    if (s > 0) {
        R.last_err = RGBOUT_E_STOPPED;
        LOG((L, "rgb: stopped (%s) in the transfer of picture %d", why, R.pictures + 1u));
        write_block();
    }
}

/* the next run of set quads at or after *q: rows [*y0, *y1); 0 when there is none */
static int next_run(const uint32_t *rows, uint32_t quads, uint32_t ht, uint32_t *q, uint32_t *y0, uint32_t *y1)
{
    uint32_t q1;
    while (*q < quads && !quad_set(rows, *q))
        (*q)++;
    if (*q >= quads)
        return 0;
    for (q1 = *q + 1u; q1 < quads && quad_set(rows, q1); q1++)
        ;
    *y0 = *q * 4u;
    *y1 = q1 * 4u < ht ? q1 * 4u : ht;
    *q = q1;
    return 1;
}

/* 90-degree CCW portrait rotation state (used only when picture height > display height and height > width).
 * Transposes source columns into a cache-friendly horizontal band in L2 scratch (or rot_fb when no L2 scratch),
 * then runs yuvpack_rows straight out of L2 into the existing staging frames (zero extra SDRAM frames). On the QDMA
 * path, each source column strip is 2D-QDMA-fetched into L2 (raw) first so the transpose runs entirely inside L2. */
typedef struct rot {
    int on;
    uint32_t src_w, src_h;     /* cropped even source dimensions */
    uint32_t src_x0;           /* even horizontal crop offset when src_w > display height (0 otherwise) */
    uint32_t pad_top, rot_h;   /* even vertical centering offset and active rotated height (= min(src_w, ht)) */
    uint8_t *band_y, *band_uv; /* band_h rows x w bytes luma, (band_h / 2) rows x w bytes NV12 chroma */
    uint8_t *raw;              /* optional L2 scratch (band_h * w bytes) for 2D QDMA source fetch */
    uint32_t band_h;           /* band capacity in output rows (even: 2..32) */
    uint32_t band_y0;          /* first rotated-image row cached in band (0xffffffffu = empty) */
    uint32_t band_len;         /* number of rotated-image rows populated in band */
} rot_t;
static rot_t RT;
#ifdef _TMS320C6X
#pragma DATA_ALIGN(rot_fb, 8)
static uint8_t rot_fb[3u * YUVPACK_MAX_W];
#else
static uint8_t rot_fb[3u * YUVPACK_MAX_W] __attribute__((aligned(8)));
#endif

static void rot_setup_band(uint32_t w, uint8_t *scr, uint32_t scr_bytes, uint32_t used, int use_qdma)
{
    static const uint32_t qheights[] = { 16u, 8u, 4u, 2u };
    static const uint32_t heights[] = { 32u, 16u, 8u, 4u, 2u };
    uint32_t i;
    RT.band_y0 = 0xffffffffu;
    RT.band_len = 0u;
    RT.raw = NULL;
    if (scr && scr_bytes > used) {
        uint32_t off = (used + 7u) & ~7u;
        if (scr_bytes > off) {
            uint32_t avail = scr_bytes - off;
            if (use_qdma) {
                for (i = 0; i < sizeof(qheights) / sizeof(qheights[0]); i++) {
                    uint32_t bh = qheights[i];
                    uint32_t y_sz = (bh * w + 7u) & ~7u;
                    uint32_t uv_sz = ((bh / 2u) * w + 7u) & ~7u;
                    if (y_sz + uv_sz + y_sz <= avail) {
                        RT.band_y = scr + off;
                        RT.band_uv = RT.band_y + y_sz;
                        RT.raw = RT.band_uv + uv_sz;
                        RT.band_h = bh;
                        return;
                    }
                }
            }
            for (i = 0; i < sizeof(heights) / sizeof(heights[0]); i++) {
                uint32_t bh = heights[i];
                uint32_t y_sz = (bh * w + 7u) & ~7u;
                uint32_t uv_sz = ((bh / 2u) * w + 7u) & ~7u;
                if (y_sz + uv_sz <= avail) {
                    RT.band_y = scr + off;
                    RT.band_uv = RT.band_y + y_sz;
                    RT.band_h = bh;
                    return;
                }
            }
        }
    }
    RT.band_y = rot_fb;
    RT.band_uv = rot_fb + 2u * w;
    RT.band_h = 2u;
}

static int rot_need_band(uint32_t oy)
{
    uint32_t ry;
    if (oy < RT.pad_top || oy >= RT.pad_top + RT.rot_h)
        return 0;
    ry = oy - RT.pad_top;
    return RT.band_y0 == 0xffffffffu || ry < RT.band_y0 || ry >= RT.band_y0 + RT.band_len;
}

static void rot_transpose_luma(const uint8_t *raw, uint32_t src_strd, uint8_t *dst_y, uint32_t w, uint32_t bh)
{
    uint32_t sy, k;
    int aligned4 = !(((uintptr_t)dst_y | w) & 3u);
    for (sy = 0; sy + 4u <= w; sy += 4u) {
        const uint8_t *r0 = raw + sy * src_strd;
        const uint8_t *r1 = r0 + src_strd;
        const uint8_t *r2 = r1 + src_strd;
        const uint8_t *r3 = r2 + src_strd;
        for (k = 0; k < bh; k++) {
            uint32_t j = bh - 1u - k;
            uint8_t *d = dst_y + k * w + sy;
            if (aligned4) {
                uint32_t pack = (uint32_t)r0[j] | ((uint32_t)r1[j] << 8) | ((uint32_t)r2[j] << 16) |
                                ((uint32_t)r3[j] << 24);
#ifdef _TMS320C6X
                _amem4(d) = pack;
#else
                memcpy(d, &pack, 4u);
#endif
            } else {
                d[0] = r0[j];
                d[1] = r1[j];
                d[2] = r2[j];
                d[3] = r3[j];
            }
        }
    }
    for (; sy < w; sy++) {
        const uint8_t *src = raw + sy * src_strd;
        uint8_t *dst = dst_y + sy;
        for (k = 0; k < bh; k++)
            dst[k * w] = src[bh - 1u - k];
    }
}

static void rot_transpose_uv(const uint8_t *raw, uint32_t src_strd, uint8_t *dst_uv, uint32_t w, uint32_t bh)
{
    uint32_t cy, k, cbh = bh / 2u, cw = w / 2u;
    int aligned4 = !(((uintptr_t)dst_uv | w) & 3u);
    for (cy = 0; cy + 2u <= cw; cy += 2u) {
        const uint8_t *r0 = raw + cy * src_strd;
        const uint8_t *r1 = r0 + src_strd;
        for (k = 0; k < cbh; k++) {
            uint32_t s = 2u * (cbh - 1u - k);
            uint8_t *d = dst_uv + k * w + 2u * cy;
            if (aligned4) {
                uint32_t pack = (uint32_t)r0[s] | ((uint32_t)r0[s + 1u] << 8) | ((uint32_t)r1[s] << 16) |
                                ((uint32_t)r1[s + 1u] << 24);
#ifdef _TMS320C6X
                _amem4(d) = pack;
#else
                memcpy(d, &pack, 4u);
#endif
            } else {
                d[0] = r0[s];
                d[1] = r0[s + 1u];
                d[2] = r1[s];
                d[3] = r1[s + 1u];
            }
        }
    }
    for (; cy < cw; cy++) {
        const uint8_t *src = raw + cy * src_strd;
        uint8_t *dst = dst_uv + 2u * cy;
        for (k = 0; k < cbh; k++) {
            uint32_t s = 2u * (cbh - 1u - k);
            dst[k * w] = src[s];
            dst[k * w + 1u] = src[s + 1u];
        }
    }
}

/* Transpose one horizontal band of the 90-deg CCW rotated image (source columns -> L2 rows, CPU-read fallback).
 * 90-deg CCW: rotated (dx, dy) reads source (sx = src_x0 + rot_h - 1 - dy, sy = dx).
 * Each 2x2 rotated block maps to an exact 2x2 NV12 chroma block: (cx = (src_x0 + rot_h)/2 - 1 - dy/2, cy = dx/2). */
static void rot_fill_band(const avcd_out_t *o, uint32_t w, uint32_t ry0)
{
    uint32_t by0 = (ry0 / RT.band_h) * RT.band_h;
    uint32_t bh = RT.rot_h - by0;
    uint32_t sx_lo;
    if (bh > RT.band_h)
        bh = RT.band_h;
    sx_lo = RT.src_x0 + RT.rot_h - by0 - bh;
    rot_transpose_luma(o->src_y + sx_lo, o->src_y_strd, RT.band_y, w, bh);
    rot_transpose_uv(o->src_uv + sx_lo, o->src_uv_strd, RT.band_uv, w, bh);
    RT.band_y0 = by0;
    RT.band_len = bh;
}

static void rot_fill_black(uint8_t *dst, uint32_t rb, uint32_t x0, uint32_t wc, const conv_t *c)
{
    uint32_t y_blk = (c->ycc & RGBOUT_YCC_OUT_FULL) ? 0u : 16u;
    uint8_t b0 = (uint8_t)((c->layout & 1u) ? y_blk : 128u);
    uint8_t b1 = (uint8_t)((c->layout & 1u) ? 128u : y_blk);
    uint32_t r, i;
    for (r = 0; r < 2u; r++) {
        uint8_t *p = dst + r * rb + x0 * RGBOUT_BPP;
        for (i = 0; i < wc; i++) {
            p[2u * i] = b0;
            p[2u * i + 1u] = b1;
        }
    }
}

/* columns x0..x0+wc-1 of rows y..y+n-1 of a picture w wide into dst (rows of w * RGBOUT_BPP bytes, 8-byte
 * aligned; x0 a multiple of 4, so the columns' bytes are too) */
static void conv_cols(const avcd_out_t *o, const conv_t *c, uint32_t w, uint32_t x0, uint32_t wc, uint32_t y,
                      uint32_t n, uint8_t *dst)
{
    const uint8_t *sy, *suv;
    if (!wc)
        return;
    if (RT.on) {
        uint32_t rb = w * RGBOUT_BPP, ry_end = RT.pad_top + RT.rot_h, dy;
        for (dy = 0; dy < n; dy += 2u) {
            uint32_t oy = y + dy;
            uint8_t *d = dst + dy * rb;
            if (oy < RT.pad_top || oy >= ry_end) {
                rot_fill_black(d, rb, x0, wc, c);
            } else {
                uint32_t ry = oy - RT.pad_top, off;
                if (RT.band_y0 == 0xffffffffu || ry < RT.band_y0 || ry >= RT.band_y0 + RT.band_len)
                    rot_fill_band(o, w, ry);
                off = ry - RT.band_y0;
                yuvpack_rows(RT.band_y + off * w + x0, RT.band_uv + (off / 2u) * w + x0, w, w, wc, 2u,
                             d + x0 * RGBOUT_BPP, rb, c->x, c->layout | YUVPACK_SRC_L2);
            }
        }
        return;
    }
    sy = o->src_y + y * o->src_y_strd + x0;
    suv = o->src_uv + (y / 2u) * o->src_uv_strd + x0;
    yuvpack_rows(sy, suv, o->src_y_strd, o->src_uv_strd, wc, n, dst + x0 * RGBOUT_BPP, w * RGBOUT_BPP, c->x,
                 c->layout);
}

/* rows y..y+n-1 of the picture into dst (rows of w * RGBOUT_BPP bytes, 8-byte aligned) */
static void conv_rows(const avcd_out_t *o, const conv_t *c, uint32_t w, uint32_t y, uint32_t n, uint8_t *dst)
{
    conv_cols(o, c, w, 0, w, y, n, dst);
}

/* the L2 refresh_qdma needs at rb bytes per row: four strips, the staging frame's two 8 bytes on (L1D banks) */
#define SCR_NEED(rb)  (4u * RGBOUT_QDMA_ROWS * (rb) + 16u)

/* 4-row groups q0..q1-1 of a picture of ht rows: rows [*y0, *y1) */
static void quad_rows(uint32_t q0, uint32_t q1, uint32_t ht, uint32_t *y0, uint32_t *y1)
{
    *y0 = q0 * 4u;
    *y1 = q1 * 4u < ht ? q1 * 4u : ht;
}

/* the strips of rows [y0, y1) (y0 a multiple of RGBOUT_QDMA_ROWS) */
static void mark_strips(uint32_t *m, uint32_t y0, uint32_t y1)
{
    uint32_t s;
    for (s = y0 / RGBOUT_QDMA_ROWS; s * RGBOUT_QDMA_ROWS < y1; s++)
        m[s >> 5] |= 1u << (s & 31u);
}

/* 0: the n bytes at a and b are equal. Both 8-byte aligned and n a multiple of 8 on the fast path (a strip: 2 rows
 * of 4 * (w / 2) bytes, rgbout's strips start at even rows); anything else compares bytes. The fast path: two LDDW
 * per iteration at ii 2 (cl6x 7.4.24), in chunks of DIFFER_CHUNK iterations so that the loop has a bound and is
 * pipelined (an unbounded one must stay interruptible under --interrupt_threshold=2000: ii 6); a difference ends it
 * at the next chunk. The callers keep a and b 8 bytes apart modulo 32 (different L1D banks: no stall per cycle). */
#define DIFFER_CHUNK 256u
static int differ(const uint8_t *a, const uint8_t *b, uint32_t n)
{
#ifdef _TMS320C6X
    if (!(((uintptr_t)a | (uintptr_t)b | n) & 7u)) {
        uint32_t i, j, e, m = n / 8u, d0 = 0, d1 = 0;
        for (i = 0; i < m && !(d0 | d1); i += e) {
            const uint8_t *pa = a + 8u * i, *pb = b + 8u * i;
            e = m - i < DIFFER_CHUNK ? m - i : DIFFER_CHUNK;
#pragma MUST_ITERATE(1, 256, 1)
            for (j = 0; j < e; j++) {
                double x = _amemd8_const(pa + 8u * j), y = _amemd8_const(pb + 8u * j);
                d0 |= _lo(x) ^ _lo(y);
                d1 |= _hi(x) ^ _hi(y);
            }
        }
        return (d0 | d1) != 0u;
    }
#endif
    return memcmp(a, b, n) != 0;
}

/* Fallback conversion when there is no L2 scratch for strips or QDMA failed in this picture: convert rows
 * straight into the cacheable staging frame dst, then write back, marking every strip as changed (sc). Each
 * 128-byte line written causes an L2 write-allocate line fill from SDRAM first (SPRU610C 5.4, 3.2.3), which is
 * why the L2-strip QDMA path is preferred when available. */
static void conv_all(const avcd_out_t *o, const conv_t *c, uint32_t w, uint32_t ht, uint32_t q0, uint32_t q1,
                     uint8_t *dst, uint32_t *sc)
{
    uint32_t y0, y1, rb = w * RGBOUT_BPP;
    if (R.q_used) {
        /* the QDMA wrote SDRAM under lines L2 may still hold (clean): drop them before the CPU writes there
         * again, so no stale byte of a line is ever written back (both staging frames: whatever geometry the
         * QDMA wrote in) */
        cache_inv_all(STAGE, RGBOUT_STAGE_BYTES);
        R.q_used = 0;
    }
    quad_rows(q0, q1, ht, &y0, &y1);
    if (y1 > y0) {
        conv_rows(o, c, w, y0, y1 - y0, dst + y0 * rb);
        cache_wb_all(dst + y0 * rb, (y1 - y0) * rb);
    }
    mark_strips(sc, y0, y1);
    rgbout_stats.cpu_pics++;
}

/* The comparison through the cache (QDMA off for the session): each strip converted
 * into L2 (scr), compared with staging frame ref read through the cache (differs: set in sc), copied into staging
 * frame dst when it differs or dst lacks it (wr). */
static void refresh_cpu(const avcd_out_t *o, const conv_t *c, uint32_t w, uint32_t ht, uint32_t q0, uint32_t q1,
                        uint8_t *scr, const uint8_t *ref, uint8_t *dst, const uint32_t *wr, uint32_t *sc)
{
    uint32_t y, y0, y1, r, rb = w * RGBOUT_BPP;
    if (R.q_used) {
        /* lines L2 may hold from before the QDMA wrote SDRAM under them: the comparison must read SDRAM */
        cache_inv_all(STAGE, RGBOUT_STAGE_BYTES);
        R.q_used = 0;
    }
    quad_rows(q0, q1, ht, &y0, &y1);
    for (y = y0; y < y1; y += r) {
        uint8_t *d = dst + y * rb;
        uint32_t si = y / RGBOUT_QDMA_ROWS;
        int df;
        r = y1 - y < RGBOUT_QDMA_ROWS ? y1 - y : RGBOUT_QDMA_ROWS;
        conv_rows(o, c, w, y, r, scr);
        df = differ(scr, ref + y * rb, r * rb);
        if (df)
            sc[si >> 5] |= 1u << (si & 31u);
        if (df || strip_set(wr, si)) {
            memcpy(d, scr, r * rb);
            CACHE_WBINV_L1D(d, r * rb);     /* in place the comparison read these lines into L1D: the copy hit them there */
            cache_wb_all(d, r * rb);
        }
    }
    rgbout_stats.cpu_pics++;
}

#ifndef _TMS320C6X
/* PC: the queued QDMA transfers run when the CPU waits for a marker, so a strip reused before its transfer ran
 * shows in host_shim_test's byte-for-byte VRAM check. A source in the staging frame is read where the harness says
 * SDRAM holds it (rgbout_host_dma_src: its copy of what was written back), as the QDMA reads SDRAM, not the cache. */
static struct { const void *src; void *dst; uint32_t n; } qpend[4];
static uint32_t nq;
static void q_run(void)
{
    uint32_t i;
    for (i = 0; i < nq; i++) {
        const void *src = qpend[i].src;
        if (rgbout_host_dma_src)
            src = rgbout_host_dma_src(src, qpend[i].n);
        memcpy(qpend[i].dst, src, qpend[i].n);
        shim_host_cache_wb(qpend[i].dst, qpend[i].n, 1);   /* it is in SDRAM now: the test's "written back" */
    }
    nq = 0;
}
#endif

/* one QDMA transfer of bytes (multiple of 4, <= 4 x 65535) */
static void qdma(const void *src, void *dst, uint32_t bytes)
{
#ifdef _TMS320C6X
    uint32_t key = HWI_OFF();
    WR(QDMA_QSRC, (uint32_t)(uintptr_t)src);
    WR(QDMA_QCNT, bytes / 4u);                  /* FRMCNT 0 (one frame), ELECNT words */
    WR(QDMA_QDST, (uint32_t)(uintptr_t)dst);
    WR(QDMA_QIDX, 0u);
    WR(QDMA_QSOPT, QDMA_OPT);                   /* submits */
    HWI_RESTORE(key);
#else
    if (nq >= 4u)
        q_run();
    qpend[nq].src = src;
    qpend[nq].dst = dst;
    qpend[nq].n = bytes;
    nq++;
#endif
}

/* a transfer: its data, then the marker word (requests on one priority level are served serially and in order,
 * SPRU234C 4.5, so the marker lands after the data); returns the marker's value */
static uint32_t q_strip(uint8_t *io, const void *src, void *dst, uint32_t bytes)
{
    qdma(src, dst, bytes);
    if (++R.qseq == 0u)
        R.qseq = 1u;
    *(volatile uint32_t *)(io + IO_QSRC) = R.qseq;
    qdma(io + IO_QSRC, io + IO_QDST, 4u);
    return R.qseq;
}

/* wait until marker seq has landed: 0, or -1 after RGBOUT_QDMA_WAIT_MS */
static int q_wait(uint8_t *io, uint32_t seq)
{
    volatile uint32_t *d = (volatile uint32_t *)(io + IO_QDST);
    uint32_t t0 = HTIME();
#ifndef _TMS320C6X
    q_run();
#endif
    while (*d != seq)
        if (ht_since(t0) >= RGBOUT_QDMA_WAIT_MS * HT_PER_MS)
            return -1;
    R.w_qwait += ht_since(t0);
    return 0;
}

/* 2D QDMA read from SDRAM (stride src_strd) into packed L2 (row_bytes per row, n_rows rows) + completion marker.
 * Caller must ensure no other QDMA transfer of ours is in flight (L2ALLOC3 = 2). */
static uint32_t q_read_2d(uint8_t *io, const uint8_t *src, uint32_t src_strd, uint8_t *dst, uint32_t row_bytes,
                          uint32_t n_rows)
{
#ifdef _TMS320C6X
    uint32_t s = (uint32_t)(uintptr_t)src;
    uint32_t d = (uint32_t)(uintptr_t)dst;
    uint32_t gap = src_strd - row_bytes;
    uint32_t align = (s | d | row_bytes | gap) & 3u;
    uint32_t es_opt = 0u, elecnt = row_bytes >> 2;
    uint32_t opt = QDMA_OPT, cnt, idx = 0u;
    uint32_t key;
    if (align != 0u) {
        if ((align & 1u) == 0u) {
            es_opt = QDMA_OPT_ES16;
            elecnt = row_bytes >> 1;
        } else {
            es_opt = QDMA_OPT_ES8;
            elecnt = row_bytes;
        }
    }
    if (n_rows > 1u && gap != 0u) {
        opt |= QDMA_OPT_2DS | es_opt;
        cnt = ((n_rows - 1u) << 16) | elecnt;
        idx = gap << 16;
    } else {
        opt |= es_opt;
        cnt = (n_rows * row_bytes) >> (es_opt == 0u ? 2u : (es_opt == QDMA_OPT_ES16 ? 1u : 0u));
    }
    key = HWI_OFF();
    WR(QDMA_QSRC, s);
    WR(QDMA_QCNT, cnt);
    WR(QDMA_QDST, d);
    WR(QDMA_QIDX, idx);
    WR(QDMA_QSOPT, opt);
    HWI_RESTORE(key);
    if (++R.qseq == 0u)
        R.qseq = 1u;
    *(volatile uint32_t *)(io + IO_QSRC) = R.qseq;
    qdma(io + IO_QSRC, io + IO_QDST, 4u);
    return R.qseq;
#else
    uint32_t r;
    for (r = 0; r < n_rows; r++)
        memcpy(dst + r * row_bytes, src + r * src_strd, row_bytes);
    if (++R.qseq == 0u)
        R.qseq = 1u;
    *(volatile uint32_t *)(io + IO_QDST) = R.qseq;
    return R.qseq;
#endif
}

/* 2D QDMA fetch + L2 transpose of one horizontal rotated band. Returns 0 on success, -1 on QDMA timeout.
 * On return (0 or -1), *seq_out holds the latest submitted marker seq (already landed when 0). */
static int rot_fill_band_qdma(const avcd_out_t *o, uint32_t w, uint32_t ry0, uint8_t *io, uint32_t *seq_out)
{
    uint32_t by0 = (ry0 / RT.band_h) * RT.band_h;
    uint32_t bh = RT.rot_h - by0;
    uint32_t sx_lo, mseq;
    if (bh > RT.band_h)
        bh = RT.band_h;
    sx_lo = RT.src_x0 + RT.rot_h - by0 - bh;
    mseq = q_read_2d(io, o->src_y + sx_lo, o->src_y_strd, RT.raw, bh, w);
    *seq_out = mseq;
    if (q_wait(io, mseq))
        return -1;
    rot_transpose_luma(RT.raw, bh, RT.band_y, w, bh);
    mseq = q_read_2d(io, o->src_uv + sx_lo, o->src_uv_strd, RT.raw, bh, w / 2u);
    *seq_out = mseq;
    if (q_wait(io, mseq))
        return -1;
    rot_transpose_uv(RT.raw, bh, RT.band_uv, w, bh);
    RT.band_y0 = by0;
    RT.band_len = bh;
    return 0;
}

/* the strip in SDRAM equals its L2 copy? (the cached copy dropped first, so the reads come from SDRAM) */
static int q_check(const void *l2, uint8_t *stage, uint32_t bytes)
{
    int same;
    CACHE_INV_L2(stage, bytes);
    CACHE_WBINV_L1D(stage, bytes);
    same = memcmp(stage, l2, bytes) == 0;
    CACHE_INV_L2(stage, bytes);
    CACHE_WBINV_L1D(stage, bytes);
    rgbout_stats.qdma_checks++;
    return same;
}

/* Conversion and comparison using L2 strips and QDMA: per RGBOUT_QDMA_ROWS-row strip, the staging frame's rows
 * are fetched into L2 by QDMA (ob) while the CPU converts the picture's rows into L2 (cb); the two are compared
 * there, and a strip that differs is written to the staging frame by QDMA. At most two of our requests are
 * outstanding (one transfer and its marker: L2ALLOC3 is 2, and beyond it the L2 controller stalls, SPRU234C
 * 4.5.1.3), so the transfers take turns: strip k is converted in two column halves, and between them the write of
 * strip k - 1 (queued at the end of k - 1) has landed and the read of strip k + 1 is queued; it lands while the
 * second half converts, allowing the write of strip k to overlap without waiting on every read. Compared rows come
 * from staging frame ref (the newest) and written strips go to staging frame dst (ref itself, or another frame
 * while a PCI job reads ref; the job only reads, so QDMA reads of ref do not conflict). A strip is written when it
 * differs from ref (set in sc) or when dst lacks it (wr: dst is older than ref there). The staging frames are never
 * read through the cache here, so lines L2 holds (from conv_all / refresh_cpu) cannot be stale because those paths
 * write every line back. Self-check on a check picture verifies the first read (L2 against SDRAM read through the
 * invalidated cache) and the first write. Returns 0 on success, or -1 on timeout or failed self-check (disables
 * QDMA for the session; caller reconverts through the cache with all strips marked changed). */
static int refresh_qdma(const avcd_out_t *o, const conv_t *c, uint32_t w, uint32_t ht, uint32_t q0, uint32_t q1,
                        uint8_t *io, uint8_t *scr, uint8_t *ref, uint8_t *dst, const uint32_t *wr, uint32_t *sc)
{
    uint32_t rb = w * RGBOUT_BPP, sb = RGBOUT_QDMA_ROWS * rb, y, y0, y1, yn, r, rn, k, seq, si, wk_y = 0, wk_n = 0;
    uint8_t *cb[2], *ob[2];
    int df, check = R.q_since_check >= RGBOUT_QDMA_CHECK_EVERY, rd_ok = !check, wr_ok = !check, bad = 0;
    uint32_t wl = (w / 2u) & ~3u;                  /* the first half's columns (a multiple of 4: 8-byte aligned) */
    cb[0] = scr;
    cb[1] = scr + sb;
    ob[0] = scr + 2u * sb + 8u;                     /* 8 bytes on: other L1D banks than cb (differ) */
    ob[1] = scr + 3u * sb + 8u;
    quad_rows(q0, q1, ht, &y0, &y1);
    *(volatile uint32_t *)(io + IO_QDST) = 0u;      /* nothing of ours is outstanding here */
    R.q_used = 1;
    if (y1 <= y0)
        return 0;
    r = y1 - y0 < RGBOUT_QDMA_ROWS ? y1 - y0 : RGBOUT_QDMA_ROWS;
    seq = q_strip(io, ref + y0 * rb, ob[0], r * rb);
    for (y = y0, k = 0; y < y1; y += r, k++) {
        uint8_t *b = cb[k & 1u], *ol = ob[k & 1u];
        int waited = 0;
        r = y1 - y < RGBOUT_QDMA_ROWS ? y1 - y : RGBOUT_QDMA_ROWS;
        if (RT.on && RT.raw && rot_need_band(y)) {
            if (q_wait(io, seq)) {
                bad = 1;
                break;
            }
            waited = 1;
            if (rot_fill_band_qdma(o, w, y - RT.pad_top, io, &seq)) {
                bad = 1;
                break;
            }
        }
        conv_cols(o, c, w, 0, wl, y, r, b);         /* cb[k & 1]: its last reader, the write of strip k - 2, landed */
        if (!waited && q_wait(io, seq)) {           /* the read of strip k, and the write of strip k - 1 if any */
            bad = 1;
            break;
        }
        if (wk_n) {
            if (!q_check(cb[(k - 1u) & 1u], dst + wk_y * rb, wk_n * rb)) {
                bad = 2;
                break;
            }
            wr_ok = 1;
            wk_n = 0;
        }
        if (!rd_ok) {
            if (!q_check(ol, ref + y * rb, r * rb)) {
                bad = 2;
                break;
            }
            rd_ok = 1;
        }
        yn = y + r;
        if (yn < y1) {                              /* strip k + 1's staging rows into the other ob */
            rn = y1 - yn < RGBOUT_QDMA_ROWS ? y1 - yn : RGBOUT_QDMA_ROWS;
            seq = q_strip(io, ref + yn * rb, ob[(k + 1u) & 1u], rn * rb);
        }
        conv_cols(o, c, w, wl, w - wl, y, r, b);
        si = y / RGBOUT_QDMA_ROWS;
        df = differ(b, ol, r * rb);
        if (df)
            sc[si >> 5] |= 1u << (si & 31u);
        if (df || strip_set(wr, si)) {
            if (yn < y1 && q_wait(io, seq)) {       /* one transfer of ours at a time */
                bad = 1;
                break;
            }
            seq = q_strip(io, b, dst + y * rb, r * rb);
            rgbout_stats.qdma_strips++;
            if (!wr_ok) {
                wk_y = y;
                wk_n = r;
            }
        }
    }
    if (!bad) {
        if (q_wait(io, seq)) {
            bad = 1;
        } else if (wk_n) {
            if (q_check(cb[(k - 1u) & 1u], dst + wk_y * rb, wk_n * rb))
                wr_ok = 1;
            else
                bad = 2;
        }
    }
    if (bad) {
        uint32_t t0 = HTIME();
        R.qdma_off = 1;
        if (bad == 2)
            rgbout_stats.qdma_bad++;
        else
            rgbout_stats.qdma_tmo++;
        /* whatever is still queued must land before the strips are reused (best effort: 50 ms) */
        while (*(volatile uint32_t *)(io + IO_QDST) != seq && ht_since(t0) < 50u * HT_PER_MS)
            ;
        LOG((L, "rgb: QDMA strips %s at picture %d: off for this session, conversion through the cache",
             bad == 2 ? "differ in SDRAM (self-check)" : "did not land in 5 ms", R.pictures + 1u));
        return -1;
    }
    if (!check)
        R.q_since_check++;
    else if (rd_ok && wr_ok)
        R.q_since_check = 0;        /* else (nothing written) the next picture checks again */
    rgbout_stats.qdma_pics++;
    R.w_qpics++;
    return 0;
}

/* The picture's 4-row groups q0..q1-1 into staging frame dst: converted, compared with staging frame ref; the strips
 * that differ from ref are set in sc (zero on entry) and written into dst, and so are the strips of wr (those dst
 * lacks of ref). ref == dst (wr empty): the frame is brought to this picture in place. 0, or -1 when the QDMA failed
 * (QDMA off for the session; the groups were converted again through the cache and all their strips are set in sc).
 * Counts the window's compared and changed rows (by group, as the buffers' maps do). */
static int refresh(const avcd_out_t *o, const conv_t *c, uint32_t w, uint32_t ht, uint32_t q0, uint32_t q1,
                   uint8_t *io, uint8_t *scr, uint32_t scr_bytes, uint8_t *ref, uint8_t *dst, const uint32_t *wr,
                   uint32_t *sc)
{
    uint32_t rb = w * RGBOUT_BPP, y0, y1, q, n = 0;
    int e = 0;
    quad_rows(q0, q1, ht, &y0, &y1);
    if (y1 <= y0)
        return 0;
    if (!scr || ((uintptr_t)scr & 7u) || SCR_NEED(rb) > scr_bytes) {
        if (RT.on)
            rot_setup_band(w, scr, scr_bytes, 0u, 0);
        conv_all(o, c, w, ht, q0, q1, dst, sc);
    } else if (R.qdma_off) {
        if (RT.on)
            rot_setup_band(w, scr, scr_bytes, RGBOUT_QDMA_ROWS * rb, 0);
        refresh_cpu(o, c, w, ht, q0, q1, scr, ref, dst, wr, sc);
    } else {
        if (RT.on)
            rot_setup_band(w, scr, scr_bytes, SCR_NEED(rb), 1);
        if (refresh_qdma(o, c, w, ht, q0, q1, io, scr, ref, dst, wr, sc)) {
            if (RT.on)
                rot_setup_band(w, scr, scr_bytes, 0u, 0);
            conv_all(o, c, w, ht, q0, q1, dst, sc);
            e = -1;
        }
    }
    for (q = q0; q < q1; q++)
        if (strip_set(sc, 2u * q) || strip_set(sc, 2u * q + 1u))
            n += q * 4u + 4u <= ht ? 4u : ht - q * 4u;
    R.w_chg += n;
    R.w_cmp += y1 - y0;
    rgbout_stats.rows_chg += n;
    rgbout_stats.rows_cmp += y1 - y0;
    return e;
}

/* ---- Conversion of one picture into a staging frame ----
 * stage_begin picks the target frame: the newest frame in place when nothing reads it and no picture waits in it,
 * otherwise a free frame (three frames exist and at most two are in use by a running job and a waiting picture).
 * The picture's groups are then converted in one or several stage_refresh calls in row order (get-picture or
 * row-wise decode callback), and stage_commit publishes the frame as the newest. In-place updates apply
 * immediately (the frame holds a mix of two pictures until the last call, reflected in the maps). Updates into
 * another frame do not take effect until stage_commit: frame newest, the buffers' maps, and a running job's rows
 * stay untouched, so abandoning a picture part-way (stage_abandon) only updates that frame's stale map. */
static struct {
    int open;
    uint32_t t;                /* the staging frame the picture goes into */
    uint32_t quads;            /* its groups [0, quads) are there */
    uint32_t sc[SW];           /* of those, the strips in which the picture differs from frame newest (as it was
                                * when the picture began) */
} V;

static void stage_begin(void)
{
    uint32_t i, f;
    if (V.open)
        return;
    memset(&V, 0, sizeof(V));
    V.open = 1;
    V.t = R.newest;
    if (!(R.job && R.job_stage == R.newest) && !W.on)
        return;                 /* nothing reads frame newest and no picture waits in it: in place */
    /* another frame, not the one a job reads (there is always one: three frames, at most two taken); the one that
     * was the newest before first: it lacks least */
    for (i = 0; i < RGBOUT_STAGES; i++) {
        f = i ? (R.newest + i) % RGBOUT_STAGES : R.prev;
        if (f != R.newest && !(R.job && f == R.job_stage)) {
            V.t = f;
            return;
        }
    }
}

/* frame R.newest changed in the strips sc: the other frames and every buffer lack them now */
static void stage_apply(const uint32_t *sc)
{
    uint32_t i, q, b;
    for (b = 0; b < RGBOUT_STAGES; b++)
        if (b != R.newest)
            for (i = 0; i < SW; i++)
                R.stale[b][i] |= sc[i];
    for (q = 0; q < QUADS; q++)
        if (strip_set(sc, 2u * q) || strip_set(sc, 2u * q + 1u))
            for (b = 0; b < RGBOUT_BUFS; b++)
                R.pend[b][q >> 5] |= 1u << (q & 31u);
}

/* groups q0..q1-1 of the picture (q0: where the last call ended, or 0). 0, or -1: the QDMA failed (refresh) */
static int stage_refresh(const avcd_out_t *o, const conv_t *c, uint32_t w, uint32_t ht, uint32_t q0, uint32_t q1,
                         uint8_t *io, uint8_t *scr, uint32_t scr_bytes)
{
    uint32_t sc[SW], i;
    int e;
    memset(sc, 0, sizeof(sc));
    for (i = 2u * q0; i < 2u * q1 && i < STRIPS; i++)
        RW.valid[V.t][i >> 5] &= ~(1u << (i & 31u));        /* written here, if at all, without its sum */
    e = refresh(o, c, w, ht, q0, q1, io, scr, scr_bytes, SF(R.newest), SF(V.t), R.stale[V.t], sc);
    if (q1 > V.quads)
        V.quads = q1;
    if (V.t == R.newest)
        stage_apply(sc);
    for (i = 0; i < SW; i++)
        V.sc[i] |= sc[i];
    return e;
}

/* every group of the picture is converted: its frame is the newest one now. Returns 1 if the picture differs from
 * what frame newest held when it began, 0 if not. */
static int stage_commit(void)
{
    uint32_t i, any = 0;
    if (!V.open)
        return 1;
    V.open = 0;
    for (i = 0; i < SW; i++)
        any |= V.sc[i];
    if (V.t == R.newest)
        return any != 0u;
    /* frame t got every strip that differs from frame newest or that it lacked: it is the picture. The frame that
     * was the newest differs from it exactly in sc, the third in what it lacked before and sc, and so may every
     * buffer. */
    memset(R.stale[V.t], 0, sizeof(R.stale[V.t]));
    R.prev = R.newest;
    R.newest = V.t;
    stage_apply(V.sc);
    rgbout_stats.stage_alt++;
    R.w_alt++;
    return any != 0u;
}

/* the picture is given up with groups [0, V.quads) converted */
static void stage_abandon(void)
{
    uint32_t s;
    if (!V.open)
        return;
    V.open = 0;
    if (V.t == R.newest || !V.quads)
        return;
    /* frame t holds the picture in those strips: it differs from frame newest there exactly where the picture does
     * (a strip was written if it differs or if the frame lacked it; one not written equals frame newest in both) */
    for (s = 0; s < 2u * V.quads; s++) {
        R.stale[V.t][s >> 5] &= ~(1u << (s & 31u));
        R.stale[V.t][s >> 5] |= V.sc[s >> 5] & (1u << (s & 31u));
    }
    rgbout_stats.stage_abandoned++;
}

/* the rows of the picture are given up: what they wrote stays in the frame, accounted for by stage_abandon (another
 * frame) or already (in place) */
static void rows_drop(void)
{
    if (RW.live) {
        stage_abandon();
        rgbout_stats.row_drops++;
    }
    RW.live = RW.final = 0;
    RW.bad = 1;
}

void rgbout_row_begin(int on, const yuvpack_stream_t *m)
{
    RW.on = on && m != NULL;
    RW.m = m;
}

void rgbout_row_fetch(uint32_t serial) { RW.want = serial; }
uint32_t rgbout_row_ticks(void) { return RW.ticks; }

#define SUM_NE(a, b) ((((a)[0] ^ (b)[0]) | ((a)[1] ^ (b)[1]) | ((a)[2] ^ (b)[2]) | ((a)[3] ^ (b)[3])) != 0u)
#define ROW_Q(src, dst)   (seq = q_strip(io, (src), (dst), sb))
#define ROW_WAIT()        do { if (q_wait(io, seq)) goto tmo; } while (0)
/* strip at picture row y was written into frame t. It differs from frame newest too, unless t lacked it (lk): then
 * whether it does was settled when it was converted */
#define ROW_WROTE(y, lk)  do { rgbout_stats.qdma_strips++; if (!(lk)) sc[((y) / 2u) >> 5] |= 1u << (((y) / 2u) & 31u); } while (0)

/* one call's rows: 0, or -1 (a transfer did not land: QDMA off for the session) */
static int rows_conv(const rgbout_rows_t *a, uint32_t n, uint32_t *sc)
{
    const uint32_t w = RW.w, rb = w * RGBOUT_BPP, sb = RGBOUT_QDMA_ROWS * rb, ns = n / RGBOUT_QDMA_ROWS;
    const uint32_t f = V.t, nw = R.newest;
    uint8_t *io = a->io, *cb[2], *ob = a->scr_ref, *st = SF(f) + a->y_start * rb;
    uint32_t k, seq = 0, t = 0;     /* t: the transfer outstanding: 0 none, 1 a write, 2 a read to compare */
    uint32_t lack = 0, plack = 0;   /* frame f lacked strip k (k - 1) */
    cb[0] = a->scr_main;
    cb[1] = a->scr_main + sb;
    *(volatile uint32_t *)(io + IO_QDST) = 0u;      /* nothing of ours is outstanding here */
    R.q_used = 1;
    for (k = 0; k < ns; k++) {
        uint8_t *b = cb[k & 1u], *pb = cb[(k - 1u) & 1u];
        uint32_t r = RGBOUT_QDMA_ROWS * k, y = a->y_start + r, si = y / RGBOUT_QDMA_ROWS, bit = 1u << (si & 31u), h[4];
        uint32_t *hk = RW.sum[f][si];
        const uint8_t *sy, *suv;
        int wr, v;
        if (r < a->n_top) {
            sy = a->y_top + r * a->stride;
            suv = a->uv_top + (r / 2u) * a->stride;
        } else {
            sy = a->y_cur + (r - a->n_top) * a->stride;
            suv = a->uv_cur + ((r - a->n_top) / 2u) * a->stride;
        }
        h[0] = h[1] = h[2] = h[3] = 0u;
        yuvpack_rows_sum(sy, suv, a->stride, a->stride, w, RGBOUT_QDMA_ROWS, b, rb, RW.cv.x, RW.cv.layout | YUVPACK_SRC_L2, h);
        v = (RW.valid[f][si >> 5] & bit) != 0u;
        lack = f != nw && (R.stale[f][si >> 5] & bit) != 0u;
        /* written for sure (nothing read): the frame holds frame newest's strip and the source is another; or it
         * lacks the strip and nothing says it holds this one */
        wr = lack ? !v || SUM_NE(h, hk) : v && SUM_NE(h, hk);
        /* the frame's strip is this conversion when the strip is settled (written, or read and found equal) */
        hk[0] = h[0];
        hk[1] = h[1];
        hk[2] = h[2];
        hk[3] = h[3];
        RW.valid[f][si >> 5] |= bit;
        if (t)
            ROW_WAIT();
        if (lack) {
            const uint32_t *hn = RW.sum[nw][si];
            if ((RW.valid[nw][si >> 5] & bit) && !SUM_NE(h, hn)) {
                /* probably frame newest's strip (one that changed in the picture before and not in this one):
                 * settle strip k - 1, then read frame newest's strip and compare */
                if (t == 2u && differ(pb, ob, sb)) {
                    ROW_Q(pb, st + (r - RGBOUT_QDMA_ROWS) * rb);
                    ROW_WAIT();
                    ROW_WROTE(y - RGBOUT_QDMA_ROWS, plack);
                }
                ROW_Q(SF(nw) + y * rb, ob);
                ROW_WAIT();
                rgbout_stats.row_reads++;
                t = 0u;
                if (differ(b, ob, sb))
                    sc[si >> 5] |= bit;
            } else {
                sc[si >> 5] |= bit;
            }
        }
        if (t == 2u && wr) {
            /* strip k is written for sure: start it, and compare strip k - 1 (read just now) under it */
            ROW_Q(b, st + r * rb);
            t = 1u;
            if (differ(pb, ob, sb)) {
                ROW_WAIT();
                ROW_Q(pb, st + (r - RGBOUT_QDMA_ROWS) * rb);
                ROW_WAIT();                 /* pb is the next strip's buffer */
                ROW_WROTE(y - RGBOUT_QDMA_ROWS, plack);
                t = 0u;
            }
        } else {
            if (t == 2u && differ(pb, ob, sb)) {
                ROW_Q(pb, st + (r - RGBOUT_QDMA_ROWS) * rb);
                ROW_WAIT();
                ROW_WROTE(y - RGBOUT_QDMA_ROWS, plack);
            }
            if (wr) {
                ROW_Q(b, st + r * rb);
                t = 1u;
            } else {
                ROW_Q(st + r * rb, ob);     /* the frame's strip, compared when it has landed */
                rgbout_stats.row_reads++;
                t = 2u;
            }
        }
        if (wr)
            ROW_WROTE(y, lack);
        plack = lack;
    }
    if (t) {
        ROW_WAIT();
        if (t == 2u && differ(cb[(ns - 1u) & 1u], ob, sb)) {
            ROW_Q(cb[(ns - 1u) & 1u], st + (ns - 1u) * RGBOUT_QDMA_ROWS * rb);
            ROW_WAIT();
            ROW_WROTE(a->y_start + (ns - 1u) * RGBOUT_QDMA_ROWS, plack);
        }
    }
    return 0;
tmo:
    {
        uint32_t t0 = HTIME();
        /* whatever is still queued must land before the L2 it reads or writes is the decoder's again (best effort) */
        while (*(volatile uint32_t *)(io + IO_QDST) != seq && ht_since(t0) < 50u * HT_PER_MS)
            ;
    }
    return -1;
}

void rgbout_rows(const rgbout_rows_t *a)
{
    uint32_t sc[SW], i, n, y1, q, t0, nchg = 0;
    if (!R.have)
        return;
    if (RW.on && a->serial && (a->serial != RW.serial || !a->y_start)) {
        /* the first row of a picture that reaches us. One before it that was never output or fetched is given up. */
        uint32_t rb, sb;
        rows_drop();
        RW.serial = a->serial;
        RW.bad = 1;
        RW.next_y = RW.conv = 0;
        RW.w = R.geo_w;
        RW.ht = R.geo_ht;
        RW.cfg = R.cfg_seq;
        rb = RW.w * RGBOUT_BPP;
        sb = RGBOUT_QDMA_ROWS * rb;
        /* only into frames set up for this size by a get-picture of this session and cfg, with QDMA, with L2 for two
         * strips and one read; not beside a conversion left open */
        if (!a->y_start && R.pcim_state > 0 && R.cfg_valid && R.fmt_buf && !R.qdma_off && !R.geo_rot && RW.w &&
            RW.ht && !(RW.w & 7u) && a->width >= RW.w &&
            !V.open &&
            a->io && a->io_bytes >= RGBOUT_IO_BYTES && a->scr_main && a->scr_ref &&
            !(((uintptr_t)a->scr_main | (uintptr_t)a->scr_ref) & 7u) && a->main_bytes >= 2u * sb &&
            a->ref_bytes >= sb && !conv_setup(&RW.cv, R.fmt_buf, RW.m)) {
            if (RW.kx != RW.cv.x || RW.kl != RW.cv.layout || RW.kw != RW.w) {
                memset(RW.valid, 0, sizeof(RW.valid));      /* other bytes for the same source: no sum holds */
                RW.kx = RW.cv.x;
                RW.kl = RW.cv.layout;
                RW.kw = RW.w;
            }
            stage_begin();
            RW.live = 1;
            RW.bad = 0;
#ifndef _TMS320C6X
            RW.part = rgbout_host_partial ? rgbout_host_partial((RW.ht + 3u) / 4u) : 0u;
#endif
        }
    }
    if (RW.live && !RW.final && a->serial == RW.serial) {
        t0 = HTIME();
        n = a->n_top + a->n_cur;
        if (a->y_start != RW.next_y || ((a->y_start | a->n_top | a->n_cur) & 3u) || a->y_start >= RGBOUT_MAX_ROWS ||
            n > RGBOUT_MAX_ROWS - a->y_start) {
            rows_drop();                /* rows out of order (not the decoder's way) */
        } else {
            y1 = a->y_start + n < RW.ht ? a->y_start + n : RW.ht;
            n = y1 > a->y_start ? y1 - a->y_start : 0u;     /* (ht is even: whole strips) */
            memset(sc, 0, sizeof(sc));
            if (n && rows_conv(a, n, sc)) {
                /* a transfer did not land: what this call's strips hold is not known */
                mark_strips(sc, a->y_start, y1);
                memset(RW.valid[V.t], 0, sizeof(RW.valid[0]));
                R.qdma_off = 1;
                rgbout_stats.qdma_tmo++;
                LOG((L, "rgb: QDMA strips (rows) did not land in 5 ms at picture %d: off for this session",
                     R.pictures + 1u));
                RW.bad = 2;
            }
            q = y1 >= RW.ht ? (RW.ht + 3u) / 4u : y1 / 4u;
            if (q > V.quads)
                V.quads = q;
            if (V.t == R.newest)
                stage_apply(sc);
            for (i = 0; i < SW; i++)
                V.sc[i] |= sc[i];
            for (q = a->y_start / 4u; q * 4u < y1; q++)
                if (strip_set(sc, 2u * q) || strip_set(sc, 2u * q + 1u))
                    nchg += q * 4u + 4u <= RW.ht ? 4u : RW.ht - q * 4u;
            R.w_chg += nchg;
            R.w_cmp += n;
            rgbout_stats.rows_chg += nchg;
            rgbout_stats.rows_cmp += n;
            RW.next_y = a->y_start + a->n_top + a->n_cur;
            if (RW.part && V.quads >= RW.part) {
                RW.bad = 1;             /* PC test: as a decode error here; get-picture skips the picture */
                RW.skip = RW.serial;
                RW.part = 0;
            }
            if (RW.bad)
                rows_drop();
            else
                RW.conv += ht_since(t0);
        }
        RW.ticks += ht_since(t0);
    }
    /* a picture that waits for the bus goes as soon as the transfer before has ended (asking the host for its ack
     * costs two reads on the bus: not at every row) */
    if (W.on && a->io && (!W.ack || ++RW.ack_n >= RGBOUT_ROW_ACK_EVERY)) {
        RW.ack_n = 0;
        rgbout_pump(a->io, a->io_bytes);
    }
}

void rgbout_row_end(const avcd_out_t *o, uint32_t serial, int good)
{
    if (!RW.live || RW.final)
        return;                         /* (a call that returns no picture leaves an open one as it is) */
    if (!o || !(o->frame_decoded || o->output_present))
        return;
    if (good && serial == RW.serial && RW.next_y >= RW.ht) {
        RW.final = 1;
        RW.src_y = o->src_y;
        RW.src_uv = o->src_uv;
    } else {
        rows_drop();
    }
}


/* the segments of the job for the rows of map rows (quads; staging frame st holds them: stage_commit): state = 1,
 * the rows, the block body, magic + done_seq. Returns the segment count; rows and bytes out. */
static uint32_t build(const uint32_t *rows, uint32_t w, uint32_t ht, uint32_t stride, uint32_t bus,
                      const uint8_t *st, uint32_t *n_rows, uint32_t *bytes)
{
    uint32_t row_bytes = w * RGBOUT_BPP, quads = (ht + 3u) / 4u, q = 0, n = 0, per, y0, y1, y;
    int contiguous = stride == row_bytes;
    per = RGBOUT_CHUNK_BYTES / row_bytes;
    if (per < 1u)
        per = 1u;
    *n_rows = *bytes = 0;
    segs[n].dsp = blk + BLK_STATE;
    segs[n].bus = R.mbox + MB_DSP + 4u * D_STATE;
    segs[n++].n = 4u;
    while (next_run(rows, quads, ht, &q, &y0, &y1)) {
        for (y = y0; y < y1;) {
            uint32_t r = contiguous ? (y1 - y < per ? y1 - y : per) : 1u;
            segs[n].dsp = st + y * row_bytes;
            segs[n].bus = bus + y * stride;
            segs[n++].n = r * row_bytes;
            y += r;
        }
        *n_rows += y1 - y0;
    }
    *bytes = *n_rows * row_bytes;
    segs[n].dsp = blk + D_BUF;
    segs[n].bus = R.mbox + MB_DSP + 8u;
    segs[n++].n = (D_WORDS - 2u) * 4u;
    segs[n].dsp = blk;
    segs[n].bus = R.mbox + MB_DSP;
    segs[n++].n = 8u;
    return n;
}

/* Queue the transfer of the picture that waits: the groups buffer next_buf lacks from staging frame newest, then
 * the DSP block. h: a host block read with no job running.
 * 0, or the pcim error (refused: the picture is lost, its rows stay dirty for the buffer). */
static int start_job(const uint32_t *h)
{
    uint32_t k = R.next_buf, bus = buf_bus(h, k), rest[QW], i, nseg, n_rows, bytes;
    int e;
    for (i = 0; i < QW; i++)
        rest[i] = R.pend[k][i];
    nseg = build(rest, W.w, W.ht, W.stride, bus, SF(R.newest), &n_rows, &bytes);
    if (!R.logged_first) {
        R.logged_first = 1;
        LOG((L, "rgb: first picture %dx%d -> buf %d 0x%x, %s, staging 0x%x", W.w, W.ht, k, bus,
             W.stride == W.w * RGBOUT_BPP ? "40 KB segments" : "one segment per row",
             (uint32_t)(uintptr_t)SF(R.newest)));
    }
    if (h[H_ACK] != R.done_seq)
        rgbout_stats.ack_late++;        /* the host is still flipping the picture before: not waited for */
    fill_block(R.done_seq + 1u, k, R.pictures + 1u, 0, W.ycc);
    R.last_err = RGBOUT_OK;
    blk[D_ERR] = RGBOUT_OK;
    blk_wb();
    e = pcim_job_start(segs, nseg);
    if (e) {
        wait_drop(0);
        refuse((uint32_t)pci_err(e));
        return e;
    }
    R.job = 1;
    R.job_buf = k;
    R.job_stage = R.newest;
    R.job_bytes = bytes;
    R.ycc_job = W.ycc;
    for (i = 0; i < QW; i++) {
        R.job_rows[i] = R.pend[k][i];
        R.pend[k][i] = 0;
    }
    R.have_out = 1;
    R.last_buf = k;
    R.w_rows += n_rows;
    R.w_all += W.ht;
    R.w_outs++;
    rgbout_stats.rows_out += n_rows;
    rgbout_stats.rows_all += W.ht;
    if (W.late)
        rgbout_stats.wait_starts++;
    W.on = 0;
    WAIT_EV(2);
    return 0;
}

/* The host block again (no job of ours should be reading it: two short reads). 0: ours, enabled, the same cfg;
 * -1: not readable (counted, last_err); -2: the host stopped, changed the cfg or is not ours */
static int host_now(uint8_t *io)
{
    const uint32_t *h = R.hb;
    int e = read_host(io);
    if (e) {
        refuse((uint32_t)pci_err(e));
        return -1;
    }
    return host_ok(h) && h[H_ENABLE] && h[H_CFG] == R.cfg_seq ? 0 : -2;
}

/* Start the transfer of the picture that waits if nothing is in its way. fresh: R.hb was read in this call and
 * checked. 1: started (or lost to a PCI error), 0: it waits on (W.ack: for the host's ack, else for the job
 * before), -1 / -2 as host_now: it is given up, not counted (the caller says as what). */
static int pump(uint8_t *io, int fresh)
{
    const uint32_t *h = R.hb;
    int e;
    if (!W.on)
        return 1;
    if (R.job) {
        /* one job at a time, and the buffer this picture goes to is known only when the one before has ended (the
         * next one if it ended well, the same one again if not). This is where the PCI bus bounds the picture
         * rate. */
        job_collect();
        if (R.job) {
            W.ack = 0;
            return 0;
        }
    }
    if (!fresh && (e = host_now(io)) != 0) {
        wait_drop(0);
        return e;
    }
    /* buffer next_buf got the picture three done_seqs ago: the host must have flipped away from it, i.e. acked the
     * picture before the last one done or a later one (it shows or flips to the buffers of its ack and later only) */
    if (R.done_seq - h[H_ACK] > 1u) {
        W.ack = 1;
        return 0;
    }
    start_job(h);
    return 1;
}

void rgbout_pump(uint8_t *io, uint32_t io_bytes)
{
    if (!W.on || !R.have || R.pcim_state <= 0 || !io || io_bytes < RGBOUT_IO_BYTES)
        return;
    if (pump(io, 0) < 0) {
        /* the host went away under a picture that waited: never sent (get-picture deals with the host) */
        R.skipped++;
        rgbout_stats.skipped++;
    }
}

/* Nothing else to decode: wait for the transfer before (RGBOUT_JOB_WAIT_MS) and for the host's ack
 * (RGBOUT_ACK_WAIT_MS) here, rather than leave the last picture of a burst unsent; back to the decoder as soon as
 * the host has sent more. 1: started or given up (counted), 0: it waits on, < 0 as pump. */
static int idle_wait(uint8_t *io)
{
    const uint32_t *h = R.hb;
    uint32_t tj = HTIME(), ta = 0, t;
    int acking = 0, r;
    for (;;) {
        if (R.job) {
            if (ht_since(tj) >= RGBOUT_JOB_WAIT_MS * HT_PER_MS) {
                rgbout_stats.busy++;
                W.ack = 0;
                wait_drop(1);
                return 1;
            }
            t = HTIME();
            pool(0);                    /* vdd's Scratch pool to whoever waits for it (the audio decoder) meanwhile */
            pcim_job_wait(RGBOUT_IDLE_STEP_MS);
            pool(1);
            R.w_wait += ht_since(t);
        } else {
            if (!acking) {
                acking = 1;
                ta = HTIME();
            }
            if (ht_since(ta) >= RGBOUT_ACK_WAIT_MS * HT_PER_MS) {
                W.ack = 1;
                wait_drop(1);
                write_block();
                return 1;
            }
            t = HTIME();
            pool(0);
            pcim_sleep(1);
            pool(1);
            R.w_ack += ht_since(t);
        }
        r = pump(io, 0);
        if (r)
            return r;
        if (R.job && (r = host_now(io)) != 0) {
            wait_drop(0);
            return r;
        }
        if (h[H_SENT] && (int32_t)(h[H_SENT] - R.decoded) > 0)
            return 0;
    }
}

int rgbout_picture(const avcd_out_t *o, uint8_t *io, uint32_t io_bytes, uint8_t *scr, uint32_t scr_bytes,
                   const yuvpack_stream_t *m)
{
    const uint32_t *h;
    uint32_t w, ht, stride, row_bytes, t0, t_conv, i, q0, quads;
    int32_t backlog;
    int e, r, chg, new_cfg = 0, rows = 0, rot = 0;
    conv_t cv;

    if (!R.have)
        return 0;
    /* rows converted during the decode count only for the picture of this call, decoded whole */
    if (RW.live && !(RW.final && RW.serial == RW.want && o->src_y == RW.src_y && o->src_uv == RW.src_uv && m == RW.m))
        rows_drop();
#ifndef _TMS320C6X
    if (rgbout_host_on_picture && o->src_y && o->src_uv)
        rgbout_host_on_picture(o, m);
#endif
    if (!io || io_bytes < RGBOUT_IO_BYTES || !o->src_y || !o->src_uv) {
        if (!R.warned_l2++)
            LOG((L, "rgb: no L2 io area (%d B, need %d) or no picture: RGB output off", io_bytes, RGBOUT_IO_BYTES));
        return 0;
    }
    if (R.pcim_state == 0) {
        R.pcim_state = pcim_init() == PCIM_OK ? 1 : -1;
        LOG((L, "rgb: PCI master lock %s", R.pcim_state > 0 ? "installed" : "FAILED: RGB output off"));
    }
    if (R.pcim_state < 0)
        return 0;
    if (!pcim_hooks_seen()) {
        /* without dspload's hook words the IPC would not take the lock: never touch the master then */
        if (!R.warned_hooks++)
            LOG((L, "rgb: IPC hooks not seen (dspload without them?): RGB output waits"));
        return 0;
    }
    job_collect();
    e = read_host(io);
    if (e) {
        if (R.warned_read++ < 4u)
            LOG((L, "rgb: host block read at 0x%x failed (pcim %d): pool output", R.mbox, e));
        rgbout_stats.pool_fallbacks++;
        return 0;
    }
    h = R.hb;
    if (h[H_MAGIC] == RGBOUT_HOST_MAGIC && h[H_SESSION] == R.session && h[H_VERSION] != RGBOUT_VERSION) {
        /* matching magic and session, but incompatible contract version: no output, and report last_err 1 */
        if (!R.warned_ver++)
            LOG((L, "rgb: host block version %d: this DSP needs %d: refused (last_err 1)", h[H_VERSION],
                 RGBOUT_VERSION));
        if (job_stop() > 0)
            write_state0();
        all_dirty();
        refuse(RGBOUT_E_HOSTBLOCK);
        window_log();
        return 1;
    }
    if (!host_ok(h)) {
        if (R.warned_block++ < 4u)
            LOG((L, "rgb: host block magic %x version %d session %x: not ours, pool output", h[H_MAGIC], h[H_VERSION],
                 h[H_SESSION]));
        stop_for_host("not ours");
        rgbout_stats.pool_fallbacks++;
        return 0;
    }
    if (!h[H_ENABLE]) {
        stop_for_host("enable 0");
        return 0;
    }
    if (!R.cfg_valid || h[H_CFG] != R.cfg_seq) {
        if (job_stop() > 0)
            write_state0();
        R.cfg_valid = 1;
        R.cfg_seq = h[H_CFG];
        R.next_buf = 0;
        all_dirty();
        new_cfg = 1;
        LOG((L, "rgb: cfg %d %dx%d stride %d fmt 0x%x buf 0x%x 0x%x 0x%x", h[H_CFG], h[H_W], h[H_H], h[H_STRIDE],
             h[H_FMT], h[H_BUF0], h[H_BUF1], h[H_BUF2]));
        LOG((L, "rgb: picture %dx%d, %s, sent %d (0: old host, no lag cap)", o->y_wd, o->y_ht, m->name, h[H_SENT]));
    }
    e = conv_setup(&cv, h[H_FMT], m);
    if (new_cfg || h[H_FMT] != R.fmt_logged) {
        R.fmt_logged = h[H_FMT];
        if (e)      /* the refusal's one line per change of fmt (or new cfg); last_err 2 is its code */
            LOG((L, "rgb: cfg %d fmt 0x%x not supported: refused (last_err 2)", h[H_CFG], h[H_FMT]));
        else
            LOG((L, "rgb: cfg %d fmt 0x%x YCbCr 4:2:2 order %d swapc %d range %s", h[H_CFG], h[H_FMT],
                 RGBOUT_FMT_ORDER(h[H_FMT]), (h[H_FMT] & RGBOUT_FMT_SWAPC) != 0u,
                 (h[H_FMT] & RGBOUT_FMT_LIM) ? "limited" : "stream"));
    }
    if (e) {
        wait_drop(1);                   /* (a picture that waits is in the fmt of before) */
        refuse(RGBOUT_E_FMT);
        window_log();
        return 1;
    }
    rot = o->y_ht > h[H_H] && o->y_ht > o->y_wd;
    if (rot) {
        uint32_t src_w = o->y_wd & ~1u;
        uint32_t src_h = o->y_ht & ~1u;
        w = (src_h < h[H_W] ? src_h : h[H_W]) & ~1u;
        ht = h[H_H] & ~1u;
        if (w > YUVPACK_MAX_W)
            w = YUVPACK_MAX_W;
        RT.on = 1;
        RT.src_w = src_w;
        RT.src_h = src_h;
        if (src_w <= ht) {
            RT.rot_h = src_w;
            RT.pad_top = ((ht - src_w) / 2u) & ~1u;
            RT.src_x0 = 0u;
        } else {
            RT.rot_h = ht;
            RT.pad_top = 0u;
            RT.src_x0 = ((src_w - ht) / 2u) & ~1u;
        }
        RT.band_y0 = 0xffffffffu;
        RT.band_len = 0u;
    } else {
        RT.on = 0;
        w = (o->y_wd < h[H_W] ? o->y_wd : h[H_W]) & ~1u;
        ht = (o->y_ht < h[H_H] ? o->y_ht : h[H_H]) & ~1u;
        if (w > YUVPACK_MAX_W)
            w = YUVPACK_MAX_W;
    }
    stride = h[H_STRIDE];
    row_bytes = w * RGBOUT_BPP;
    if (!w || !ht || ht > RGBOUT_MAX_ROWS || row_bytes * ht > RGBOUT_STAGE_FRAME || (stride & 3u) ||
        stride < row_bytes || bufs_bad(h, stride) || (rot && !RT.rot_h)) {
        if (!R.warned_geo++)
            LOG((L, "rgb: geometry %dx%d stride %d (picture %dx%d) refused", h[H_W], h[H_H], stride, o->y_wd, o->y_ht));
        RT.on = 0;
        wait_drop(1);
        refuse(RGBOUT_E_GEOMETRY);
        window_log();
        return 1;
    }

    if (RW.live && (rot || w != RW.w || ht != RW.ht || R.cfg_seq != RW.cfg || cv.fmt != RW.cv.fmt || cv.x != RW.cv.x ||
                    cv.layout != RW.cv.layout || cv.fmt != R.fmt_buf || w != R.geo_w || ht != R.geo_ht ||
                    rot != R.geo_rot))
        rows_drop();                    /* converted for another size, format, rotation or cfg */
    rows = RW.live && V.open;
    if (cv.fmt != R.fmt_buf) {
        /* another format: every row of every buffer is written in it before anything is called "same" */
        all_dirty();
        R.fmt_buf = cv.fmt;
    }
    if (w != R.geo_w || ht != R.geo_ht || rot != R.geo_rot) {
        /* another picture size or orientation: the staging frames' rows lie elsewhere, so nothing in the other frames
         * or in the buffers counts as known (the newest frame is compared byte for byte as it is), and a picture that
         * waits is given up. A job that runs keeps its frame: the conversion below goes into another one. */
        if (rot != R.geo_rot && rot)
            LOG((L, "rgb: portrait %dx%d -> rot90 %dx%d (active %dx%d, pad_top %d)", o->y_wd, o->y_ht, w, ht, w,
                 RT.rot_h, RT.pad_top));
        stage_abandon();
        R.geo_w = w;
        R.geo_ht = ht;
        R.geo_rot = rot;
        for (i = 0; i < RGBOUT_STAGES; i++)
            if (i != R.newest)
                memset(R.stale[i], 0xff, sizeof(R.stale[0]));
        all_dirty();
    }
    if (cv.ycc != R.ycc_logged) {
        R.ycc_logged = cv.ycc;
        if (cv.ycc)
            LOG((L, "rgb: ycc out %s, stream mc %d full %d, rematrix 709->601 %s, compress %s",
                 (cv.ycc & RGBOUT_YCC_OUT_FULL) ? "full" : "limited", (cv.ycc >> RGBOUT_YCC_MC_SHIFT) & 0xffu,
                 (cv.ycc & RGBOUT_YCC_IN_FULL) != 0u, (cv.ycc & RGBOUT_YCC_REMATRIX) ? "yes" : "no",
                 (cv.ycc & RGBOUT_YCC_COMPRESS) ? "yes" : "no"));
    }
    /* how far the decoder is behind the host's feed (sent 0 = a host without the counter: never behind) */
    backlog = h[H_SENT] ? (int32_t)(h[H_SENT] - R.decoded) : 0;
    if (backlog < 0)
        backlog = 0;
    if ((uint32_t)backlog > R.w_bl)
        R.w_bl = (uint32_t)backlog;
    /* a picture that waits goes first if the bus is free by now (the host block was read and checked above) */
    pump(io, 1);
    if (backlog >= RGBOUT_SKIP_BACKLOG && (R.job || W.on) && !rows
        ) {
        /* behind, and this picture could not start now: its conversion is what a skip still saves (a picture that
         * waits stays: it is older, but it is converted). Not when the conversion runs inside the decode. */
        if (R.job)
            rgbout_stats.busy++;
        skip();
        window_log();
        return 1;
    }

    /* bring a staging frame to this picture: the newest one in place, or another frame while a job reads it or a
     * picture waits in it (so conversion overlaps the previous transfer); changed groups become dirty for every buffer */
    if (!rows
        )
        stage_abandon();        /* (batches converted for a picture whose rows were never sent) */
    if (!rows && src_fn)
        src_fn();               /* the decoder's picture is read through the cache from here on */
#ifndef _TMS320C6X
    if (RW.skip) {
        i = RW.skip;
        RW.skip = 0;
        if (i == RW.want) {             /* its rows were given up part-way (rgbout_rows) */
            skip();
            window_log();
            return 1;
        }
    }
    if (rgbout_host_partial && !rows
        && (i = rgbout_host_partial((ht + 3u) / 4u)) != 0u) {
        /* PC test: as a row-wise conversion that a decode error ends part-way */
        stage_begin();
        stage_refresh(o, &cv, w, ht, 0, i < (ht + 3u) / 4u ? i : (ht + 3u) / 4u, io, scr, scr_bytes);
        stage_abandon();
        skip();
        window_log();
        return 1;
    }
#endif
    t0 = HTIME();
    q0 = 0;
    quads = (ht + 3u) / 4u;
    if (rows) {
        /* every group was brought to this picture by its rows (RW.final: all of them) */
        q0 = quads;
        rgbout_stats.row_pics++;
        rgbout_stats.qdma_pics++;
        R.w_qpics++;
        R.w_rpics++;
    }
    stage_begin();
    stage_refresh(o, &cv, w, ht, q0, quads, io, scr, scr_bytes);
    RT.on = 0;
    chg = stage_commit();
    t_conv = ht_since(t0);
    if (rows)
        t_conv += RW.conv;
    RW.live = RW.final = 0;
    RW.serial = 0;
    R.conv_us = ht_us(t_conv);
    R.w_conv += t_conv;
    R.w_cv++;
    if (W.on ? !chg : R.have_out && map_empty(R.pend[R.last_buf], quads)) {
        /* nothing to send: the picture equals the one that waits, or the buffer queued last already shows it (or
         * will, when its job has ended): no flip of its own. The DSP block tells the host: decoded and same counted,
         * done_seq unchanged (the host's stall watch counts same); while a job runs the block is the job's, and the
         * counts go out with the next write */
        rgbout_stats.same++;
        R.same++;
        if (!R.job)
            write_block();
        if (!W.on) {
            window_log();
            return 1;
        }
    } else {
        /* this picture is the one that waits now; one that did is replaced (latest wins) */
        if (W.on) {
            rgbout_stats.replaced++;
            wait_drop(1);
        }
        memset(&W, 0, sizeof(W));
        W.on = 1;
        W.w = w;
        W.ht = ht;
        W.stride = stride;
        W.ycc = cv.ycc | RGBOUT_YCC_W(w);   /* the width goes with the picture: the host sets L1's window at its flip */
        WAIT_EV(1);
    }

        r = pump(io, 0);
    if (r == 0 && backlog == 0)
        r = idle_wait(io);
    if (r == -2) {
        stop_for_host("changed while converting");
        return 0;
    }
    if (W.on)
        W.late = 1;                     /* the host has more to decode: the next call that finds the bus free starts it */
    window_log();
    return 1;
}

void rgbout_stop(void)
{
    if (R.have && job_stop() > 0)
        write_state0();
    wait_drop(1);
}
