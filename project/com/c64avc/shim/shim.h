/* shim: the XDAIS/IVIDDEC function set that replaces cal_viddec_fxns' 12 function words. See shim.c. */
#ifndef SHIM_H
#define SHIM_H

#include <stdint.h>
#include "xdais_min.h"
#include "avcd.h"

/* Our tables: the image patch copies their function words into the image's .cinit records. */
extern const IALG_Fxns  shim_fxns;
extern const IDMA2_Fxns shim_idma2_fxns;

/* The original tables the shim forwards non-H.264 instances to. On the DSP these point at constant
 * copies of the stock DSP image's words (shim_image.h); the PC test points them at its own fakes. */
extern const IALG_Fxns  *shim_orig_fxns;
extern const IDMA2_Fxns *shim_orig_idma2;

/* Counters, readable through the blob header word +0x20 (memory peek). The layout may grow at the end;
 * it is not part of the header contract. */
typedef struct shim_stats {
    uint32_t n_alloc_h264, n_alloc_fwd;
    uint32_t n_init_h264, n_init_fail;
    uint32_t n_process, n_decode_calls, n_frames_out, n_decode_errors;
    uint32_t last_error;            /* last nonzero decoder error code */
    uint32_t n_control, last_control_cmd;
    uint32_t n_bad_input;           /* calls refused (no buffer / bad length) */
    uint32_t n_free;
    /* feeding, flushing, and timing counters */
    uint32_t n_nals, n_vcl, n_pics_decoded, n_getpic, n_getpic_empty;
    uint32_t n_dropped;             /* pictures replaced before vdd fetched them */
    uint32_t n_flush, n_restart, accumulate;
    uint32_t dec_time_max;          /* htime counts (62.5 per us, inferred) */
    /* L2 code management */
    uint32_t n_l2_copy;             /* copies of the L2 code into the Scratch pool (memTab 4) */
    uint32_t n_l2_fail;             /* checksum still wrong after a copy: decode call refused */
    uint32_t n_l2_check;            /* l2_ensure calls (each decode call); never outside process */
    /* vdd's Scratch pool hand-overs inside our calls (shim.c "Scratch pool") */
    uint32_t n_pool_yield;          /* times handed on and taken back (row hook and rgbout's waits) */
    uint32_t n_pool_copy;           /* of which the L2 code had to be copied back after a row-hook yield */
    uint32_t pool_hold_max;         /* longest stretch we held the pool in one go, htime counts (all session) */
    uint32_t n_l2_bad_run;          /* PC only: decoder ran with a corrupted L2 image (a bug) */
    uint32_t n_row_hook;            /* decoder row hook calls */
} shim_stats_t;
extern shim_stats_t shim_stats;

/* Lazy one-time init (blob_init on the DSP); called by every entry point. */
void shim_ensure_init(void);

#ifndef _TMS320C6X
/* PC test hooks standing in for the image's dbg_printf, cache_wb_range and htime. */
extern int (*shim_host_printf)(int level, const char *fmt, ...);
extern void (*shim_host_cache_wb)(void *addr, uint32_t bytes, int wait);
extern uint32_t (*shim_host_htime)(void);
/* called while the Scratch pool is handed on (take 0) and when it is taken back (take 1): the test can
 * scribble over the L2 area there, as the audio decoder does on the DSP */
extern void (*shim_host_on_pool)(int take);
/* the row hook's threshold in htime counts (0: at every MB row); 0xffffffff (default): SHIM_POOL_YIELD_MS */
extern uint32_t shim_host_pool_yield_ticks;
/* L2 code restore: the L1D write-back (0) and L1P invalidate (1) calls; each piece copied back, right after
 * the memcpy (a test may damage it there); what the CPU would fetch is the image (checked where n_l2_bad_run is
 * counted); the stand-in image; 1: partial copies as with RGBOUT_HF_L2_PART */
extern void (*shim_host_l1)(int l1p, const void *a, uint32_t n);
extern void (*shim_host_on_l2_copy)(uint8_t *dst, uint32_t ofs, uint32_t n);
extern int (*shim_host_l2_fetch_ok)(const uint8_t *img, uint32_t n);
extern const uint8_t *shim_host_l2_image;
extern uint32_t shim_host_l2_bytes;
extern int shim_host_l2_part;
extern int (*shim_host_waiter)(void);   /* somebody waits for the pool (the DSP: the semaphore's queue) */
/* right before every decode call and at the end of every row hook: decoder runs next. L2 code region check */
extern void (*shim_host_on_run)(void *codec, int start);
/* c64avc: at every row callback of the decoder (shim.c row_fn), before rgbout converts the rows y_start ..
 * y_start + n_rows - 1 (a test can let its clock run there: jobs end and acks land inside the decode call) */
extern void (*shim_host_on_row)(uint32_t y_start, uint32_t n_rows);
#endif

#endif
