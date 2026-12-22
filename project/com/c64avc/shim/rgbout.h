/*
 * rgbout: the shim's video output to a layermanager displayable in Carmine VRAM (native 1280x480 L1 route,
 * packed YCbCr 4:2:2 output).
 * Contract with the host: SEI bootstrap + 4 KiB host-RAM mailbox (version 2, three displayable buffers,
 * lag cap, YCbCr 4:2:2 only).
 *
 * Per picture: the picture is converted (yuvpack) and compared with the newest of three staging frames in SDRAM; the
 * strips that differ are written into a free staging frame (so conversion runs while the previous picture's transfer
 * still reads another frame), and their 4-row groups become dirty for the three buffers. The groups the target
 * buffer lacks go to a pcim job, which writes them into the displayable buffer and then the DSP block while the next
 * picture decodes; the target is the buffer that got neither of the last two pictures, so the job starts without
 * waiting for the host's flip of the previous one. A picture with nothing to send ("same") only updates the DSP
 * block (+0x4c same, +0x70 decoded). Changes are detected by pixel comparison rather than macroblock-level dirty
 * flags.
 * Output policy ("latest wins"): a converted picture whose transfer cannot start yet (the one before still runs, or
 * the host's ack is too old) waits in its staging frame; it starts at the next call that finds the bus free
 * (get-picture, rgbout_pump) and is replaced by a newer picture that is converted first (counted skipped). rgbout
 * waits for the bus or the ack only when the host's `sent` counter says nothing else is there to decode. A picture
 * that arrives RGBOUT_SKIP_BACKLOG behind and could not start anyway is not converted (skipped).
 */
#ifndef RGBOUT_H
#define RGBOUT_H

#include <stdint.h>

#include "avcd.h"
#include "yuvpack.h"

/* SEI user_data_unregistered: 06 05 29 | UUID | "CPRB:01:SSSSSSSS:AAAAAAAA" | 80 */
#define RGBOUT_UUID        "bmw-cic-rgb-mbx1"
#define RGBOUT_SEI_BYTES   45u
#define RGBOUT_HOST_MAGIC  0x48525043u   /* "CPRH" */
#define RGBOUT_DSP_MAGIC   0x44525043u   /* "CPRD" */
#define RGBOUT_VERSION     2u            /* host block +0x04 and DSP block +0x7c (three buffers); no other accepted */
#define RGBOUT_BUFS        3u            /* displayable buffers: host block +0x20, +0x24, +0x38 */
/* Host block +0x10 fmt: YCbCr 4:2:2 only: 0x10 | order << 8 | swapc << 10 | lim << 12, every other bit 0.
 * Anything else is refused: last_err 2, nothing written into the buffers, one log line per change of fmt.
 * 2 bytes per pixel, rows of 2 * width bytes. order: the bytes of a pixel pair, yuvpack.h (0 = UYVY); swapc:
 * Cb and Cr exchanged first; lim: output BT.601 limited range (else the stream's range). Always BT.601: a
 * BT.709 stream is re-matrixed (yuvpack.h). */
#define RGBOUT_FMT_YCC422  0x10u
#define RGBOUT_FMT_ORDER(f) (((f) >> 8) & 3u)
#define RGBOUT_FMT_SWAPC   0x400u
#define RGBOUT_FMT_LIM     0x1000u
#define RGBOUT_FMT_YCC_ANY (RGBOUT_FMT_YCC422 | 0x300u | RGBOUT_FMT_SWAPC | RGBOUT_FMT_LIM)
/* the fmt rgbout accepts: exactly the YCbCr 4:2:2 values */
#define RGBOUT_FMT_OK(f)   (!((f) & ~RGBOUT_FMT_YCC_ANY) && ((f) & RGBOUT_FMT_YCC422))
#define RGBOUT_BPP         2u            /* bytes per pixel of the output */
/* DSP block +0x78 ycc: the YCbCr conversion of the picture of done_seq; 0 before any picture of the session */
#define RGBOUT_YCC_VALID     0x80000000u
#define RGBOUT_YCC_OUT_FULL  0x1u        /* output full range (else limited) */
#define RGBOUT_YCC_MC_SHIFT  8           /* bits 8..15: the stream's matrix_coefficients (2 if absent) */
#define RGBOUT_YCC_IN_FULL   0x10000u    /* the stream's range as taken: full (rgbout.c conv_setup) */
#define RGBOUT_YCC_REMATRIX  0x20000u    /* BT.709 -> BT.601 */
#define RGBOUT_YCC_COMPRESS  0x40000u    /* full -> limited range */
#define RGBOUT_YCC_W_SHIFT   19          /* bits 19..30: the picture's width as written (the host's L1 window) */
#define RGBOUT_YCC_W_MASK    (0xfffu << RGBOUT_YCC_W_SHIFT)
#define RGBOUT_YCC_W(w)      (((uint32_t)(w) << RGBOUT_YCC_W_SHIFT) & RGBOUT_YCC_W_MASK)

/* DSP block last_err */
/* RGBOUT_E_HOSTBLOCK: matching magic and session, but version != RGBOUT_VERSION: nothing is output */
enum { RGBOUT_OK = 0, RGBOUT_E_HOSTBLOCK = 1, RGBOUT_E_FMT = 2, RGBOUT_E_GEOMETRY = 3, RGBOUT_E_PCI_ABORT = 4,
       RGBOUT_E_PCI_TIMEOUT = 5, RGBOUT_E_PCI_OTHER = 6, RGBOUT_E_STOPPED = 9 };

/* L2 (the shim's memTab 4, vdd's Scratch pool, ours during the process call): RGBOUT_IO_BYTES after the
 * L2 code for the mailbox blocks the DSP reads (host block, twice) and the QDMA completion words. */
#define RGBOUT_IO_BYTES    256u
/* The conversion: rows go into two RGBOUT_QDMA_ROWS-row strips in L2 (the L2 code area: the
 * get-picture call may overwrite it, the next decode call copies the code back) and QDMA copies each strip to
 * the staging frame while the next one converts, so the converter's writes never miss into cacheable SDRAM
 * (L2 write-allocate: a line fill per 128 bytes, SPRU610C). One data transfer + one 4-byte completion marker
 * per strip on the low-priority queue, at most two outstanding (L2ALLOC3). The staging frame's rows
 * of each strip come into L2 by QDMA too, and only a strip that differs from them is written (rgbout.c
 * refresh_qdma); the self-check covers the first read and the first write. */
#define RGBOUT_QDMA_ROWS   2u
#define RGBOUT_QDMA_WAIT_MS 5u           /* a strip that has not landed by then: QDMA off for the session */
#define RGBOUT_QDMA_CHECK_EVERY 128u     /* compare one strip in SDRAM with its L2 source every N QDMA pictures */
/* The staging frames: SDRAM after the blob record (0x81b002c0..0x81ec0000 is free in the DSP images),
 * cacheable (written back before a job reads it). Rows of w * RGBOUT_BPP bytes, contiguous. Three frames of
 * 1280x480 YCbCr each (0x81b00400..0x81e84400): one a transfer reads, one whose picture waits for the bus, one the
 * next picture is converted into. A frame's size bounds the geometry the host may ask for (last_err 3). */
#define RGBOUT_STAGE_ADDR  0x81b00400u
#define RGBOUT_STAGES      3u
#define RGBOUT_STAGE_FRAME (1280u * 480u * 2u)
#define RGBOUT_STAGE_BYTES (RGBOUT_STAGE_FRAME * RGBOUT_STAGES)
#define RGBOUT_MAX_ROWS    1024u         /* picture rows the dirty maps cover (and the segment list) */
#define RGBOUT_CHUNK_BYTES 40960u        /* bytes per job segment: 16 rows of 1280 (~1 ms at 40 MB/s) */
#define RGBOUT_LOG_EVERY   50u
/* lag cap (contract: host +0x30 sent, DSP +0x70 decoded, +0x74 skipped) */
#define RGBOUT_SKIP_BACKLOG 2            /* sent - decoded >= this and the picture could not start now: not converted */
#define RGBOUT_JOB_WAIT_MS 120u          /* wait for the previous transfer (one job at a time), with nothing else to decode */
#define RGBOUT_ACK_WAIT_MS 50u           /* wait for the host's ack of the picture before the previous one, likewise; then a drop */
#define RGBOUT_IDLE_STEP_MS 4u           /* ... looking at the host's `sent` this often while the transfer runs */

/* Rows converted during the decode (c64avc's row callback, rgbout.c "rows converted during the decode").
 * rgbout_row_begin: before every decode call; on: its pictures may be converted so, m: the colour get-picture will
 * use. rgbout_rows: one macroblock row of picture `serial` (never 0), deblocked, in L2: picture rows y_start ..
 * y_start + n_top + n_cur - 1 (n_top rows at y_top / uv_top, then n_cur rows at y_cur / uv_cur, CbCr interleaved,
 * `stride` bytes per row for both), `width` wide; every picture's rows from 0, in order. io: the L2 io area; scr_main
 * (two strips of RGBOUT_QDMA_ROWS rows) and scr_ref (one): L2 the call may overwrite, 8-byte aligned. No transfer of
 * the call is outstanding when it returns. It also starts a picture that waits for the bus (rgbout_pump).
 * rgbout_row_end: after the decode call; o its output, serial the picture it returned, good: one whole picture
 * without error. rgbout_row_fetch: before rgbout_picture, the serial of the picture it is called for.
 * Nothing here reads the decoder's picture in SDRAM. rgbout_picture does, when the rows were not converted or do not
 * count: it calls the function of rgbout_set_src_fn first (the caller's cache invalidate for a picture written
 * behind the cache). */
typedef struct rgbout_rows {
    uint32_t serial, y_start, width, n_top, n_cur, stride;
    const uint8_t *y_top, *uv_top, *y_cur, *uv_cur;
    uint8_t *io, *scr_main, *scr_ref;
    uint32_t io_bytes, main_bytes, ref_bytes;
} rgbout_rows_t;
void rgbout_row_begin(int on, const yuvpack_stream_t *m);
void rgbout_rows(const rgbout_rows_t *a);
void rgbout_row_end(const avcd_out_t *o, uint32_t serial, int good);
void rgbout_row_fetch(uint32_t serial);
void rgbout_set_src_fn(void (*f)(void));
uint32_t rgbout_row_ticks(void);         /* htime spent in rgbout_rows' conversions so far (wraps) */
#define RGBOUT_ROW_ACK_EVERY 8u          /* rows between two looks at the host's ack for a picture that waits for it */

/* One NAL from vdd. 1: it was our SEI (consumed; never pass to the decoder), 0: not ours. */
int rgbout_sei(const uint8_t *nal, uint32_t len);

/* After each SPS: the stream's matrix_coefficients (2 when the SPS has no VUI / no colour description), for the
 * DSP block's ycc word only (the conversion follows the stream colour given to rgbout_picture). */
void rgbout_vui(uint32_t matrix_coeffs);

/* Every picture the decoder decoded (decode order), shown or not: counts `decoded` (the lag cap). Which rows
 * changed is found by rgbout_picture's comparison, not here. */
void rgbout_decoded(void);

/* Get-picture call with a picture (o: the decoder's deferred output, the newest decoded picture). 1: handled here
 * (queued for VRAM, identical to the screen, skipped, dropped, or refused with last_err): vdd's pool frame is
 * not written. 0: no mailbox / enable 0 / host block unreadable: the caller copies into the pool frame as
 * before. io: RGBOUT_IO_BYTES of L2 (may be 0: always 0). scr, scr_bytes: L2 this call may overwrite for the
 * strips (8-byte aligned, four strips of RGBOUT_QDMA_ROWS rows: two converted, two read from the staging frame;
 * less: fallback conversion through the cache, every row counted as changed). m: the stream's colour
 * (yuvpack_stream). */
int rgbout_picture(const avcd_out_t *o, uint8_t *io, uint32_t io_bytes, uint8_t *scr, uint32_t scr_bytes,
                   const yuvpack_stream_t *m);
/* A picture that waits for the bus is started if the transfer before has ended and the host's ack allows it.
 * For the decode task between get-picture calls (the row hook, the end of a decode call; io as for rgbout_picture,
 * the pool held): cheap when nothing waits or the transfer still runs, one read of the host block otherwise. */
void rgbout_pump(uint8_t *io, uint32_t io_bytes);

/* The shim's hand-over of vdd's Scratch pool around rgbout's waits: f(0) lets others take it, f(1) takes it
 * back (the L2 contents are then unknown). NULL: no hand-over. */
typedef void (*rgbout_pool_fn)(int take);
void rgbout_set_pool_fn(rgbout_pool_fn f);

/* The decoder instance goes away (algFree, task context, outside process): a transfer still running is
 * stopped between two segments and the DSP block's state set to 0. */
void rgbout_stop(void);

typedef struct rgbout_stats {
    uint32_t n_sei, n_sei_bad, sessions, pictures, drops, errors, pool_fallbacks;
    uint32_t torn_reads;        /* 4 reads of the host block, no two consecutive ones equal: the last used */
    uint32_t decoded, skipped, same, busy, cancelled;   /* skipped: decoded, never sent (busy: of those, given up
                                                         * or not converted with the transfer before still running) */
    uint32_t rows_out, rows_all;   /* rows written / rows of the pictures written (sent fraction) */
    uint32_t rows_chg, rows_cmp;   /* rows of the 4-row groups that differed from the staging frame / rows compared */
    uint32_t qdma_pics, cpu_pics;  /* pictures converted through the L2 strips + QDMA / through the cache */
    uint32_t qdma_strips, qdma_checks, qdma_bad, qdma_tmo;  /* strips, self-checks, failed checks, timeouts */
    /* Pictures converted into another staging frame because a transfer read the newest one or a picture waited
     * in it; jobs started while the host had not acked the picture before (ack == done_seq - 1); conversions given
     * up part-way; pictures that waited for the bus: started by a later call / replaced by a newer picture (those
     * count in skipped, or in drops when only the host's ack was in the way) */
    uint32_t stage_alt, ack_late, stage_abandoned, wait_starts, replaced;
    /* rows converted during the decode: pictures committed from them, pictures whose rows were given up, strips
     * read from a staging frame to compare */
    uint32_t row_pics, row_drops, row_reads;
} rgbout_stats_t;
extern rgbout_stats_t rgbout_stats;
#ifndef _TMS320C6X
/* PC test: every picture rgbout_picture is given (decoder's buffer, valid during the call) and its colour */
extern void (*rgbout_host_on_picture)(const avcd_out_t *o, const yuvpack_stream_t *m);
/* PC test: where a QDMA transfer reads src (bytes): the harness's copy of what SDRAM holds (written back) for the
 * staging frame; NULL or src itself elsewhere. rgbout_host_stage: the staging frame and its size. */
extern const void *(*rgbout_host_dma_src)(const void *src, uint32_t bytes);
const uint8_t *rgbout_host_stage(uint32_t *bytes);
/* PC test: asked at every picture that would be converted; a return of n > 0 makes rgbout convert only the first n
 * 4-row groups, give that conversion up (as a row-wise conversion does at a decode error) and skip the picture. */
extern uint32_t (*rgbout_host_partial)(uint32_t quads);
/* PC test: the waiting picture. 1: the picture of this get-picture call waits now (one that waited is replaced),
 * 2: its transfer was queued just now, 0: it was given up */
extern void (*rgbout_host_on_wait)(int what);
#endif

#endif
