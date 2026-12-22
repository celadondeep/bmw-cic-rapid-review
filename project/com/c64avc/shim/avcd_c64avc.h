/*
 * avcd_c64avc.h: what the c64avc adapter (avcd_c64avc.c) offers beyond avcd.h. Our own file (bmw-cic port).
 * Includes row-wise conversion hooks for deblocked macroblock rows in L2 SRAM.
 */
#ifndef AVCD_C64AVC_H
#define AVCD_C64AVC_H

#include <stdint.h>

#include "avcd.h"

/* The decoder's L2 scratch for the next decode call (and again after the pool came back inside one) */
void avcd_c64avc_set_scratch(avcd_t *d, void *l2_scratch, uint32_t l2_scratch_bytes);

/* Called by the decoder once per macroblock row of a picture, in order, after the row's deblocking, while the
 * finished rows are in L2 SRAM: picture rows y_start .. y_start + n_top + n_cur - 1 (even counts; n_top rows at
 * y_top / uv_top, then n_cur rows at y_cur / uv_cur, CbCr interleaved, one chroma row per two luma rows, both
 * with `stride` bytes per row), `width` the coded width. serial: the picture (never 0; the same number is
 * avcd_c64avc_out_serial after the decode call that returns it; a picture that fails has no such call).
 * Every picture that is output had every row here (the decoder conceals nothing). Inside the call the areas of
 * avcd_c64avc_row_scratch are free; a transfer started into or out of them must be complete at return, and none
 * of the callee's QDMA transfers may be outstanding at return (the decoder queues its own next). */
typedef void (*avcd_c64avc_row_fn)(void *user, uint32_t serial, uint32_t y_start, uint32_t width,
                                   const uint8_t *y_top, const uint8_t *uv_top, uint32_t n_top,
                                   const uint8_t *y_cur, const uint8_t *uv_cur, uint32_t n_cur, uint32_t stride);
/* fn = 0: none (the default) */
void avcd_c64avc_set_row_fn(avcd_t *d, avcd_c64avc_row_fn fn, void *user);

/* which 0: at least 11,760 B, 1: 5,632 B (c64avc.h C64AVC_ROW_SCRATCH_*); 8-byte aligned; NULL if there is none.
 * Only inside an avcd_c64avc_row_fn call. */
uint8_t *avcd_c64avc_row_scratch(avcd_t *d, uint32_t which, uint32_t *bytes);

/* the serial of the picture the last avcd_decode call returned (frame_decoded), 0 before the first */
uint32_t avcd_c64avc_out_serial(avcd_t *d);

/* The decoder writes its pictures by QDMA, behind the cache: before the CPU reads one (src_y / src_uv of
 * avcd_out_t) the cache lines over it must be dropped. Default (lazy 0): avcd_decode does it for every picture
 * it returns. lazy 1: nobody does until avcd_c64avc_src_cpu is called (once per picture is enough; more calls
 * cost nothing): for a caller that reads only some pictures through the cache. A picture copied out by
 * avcd_decode itself (planes given) is always handled there. */
void avcd_c64avc_set_lazy_inv(avcd_t *d, int lazy);
void avcd_c64avc_src_cpu(avcd_t *d);

#endif
