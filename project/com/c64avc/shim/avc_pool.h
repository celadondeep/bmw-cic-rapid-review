/*
 * avc_pool: bump allocator backing the decoder's aligned allocation callbacks.
 *
 * A bump allocator over one caller-supplied region (on the DSP: an XDAIS memTab that vdd allocates from
 * its SDRAM heap; on the PC: a malloc'd arena). The decoder allocates its static buffers at create and its
 * dynamic (per-sequence) buffers after the first SPS, and frees them only at a resolution change, a reset
 * or delete. So the pool takes a mark after create; when every allocation above the mark has been freed,
 * the bump pointer goes back to the mark, and when everything is freed, back to 0.
 *
 * Internal memory: the decoder marks allocations of its small persistent state structures
 * with AVC_POOL_HINT_INTERNAL in the alignment. If the pool has an `in` pool (on the DSP: a memTab in
 * vdd's L2 "State" pool), those go there while they fit, else to the main region like the rest.
 *
 * Plain C89 + stdint, no libc beyond nothing: builds with gcc and with TI cl6x.
 */
#ifndef AVC_POOL_H
#define AVC_POOL_H

#include <stdint.h>

#define AVC_POOL_HINT_INTERNAL 0x10000  /* alignment hint: prefer the internal L2 pool if available */

typedef struct avc_pool {
    uint8_t *base;          /* region start */
    uint32_t size;          /* region length in bytes */
    uint32_t used;          /* bump offset */
    uint32_t peak;          /* highest bump offset seen */
    uint32_t mark;          /* offset taken by avc_pool_mark() (after create) */
    uint32_t live;          /* allocations not yet freed */
    uint32_t live_above;    /* of those, at or above the mark */
    uint32_t n_alloc;       /* allocation calls */
    uint32_t n_fail;        /* allocation calls that did not fit */
    uint32_t req_bytes;     /* sum of requested sizes (no alignment padding) */
    struct avc_pool *in;    /* optional pool for AVC_POOL_HINT_INTERNAL allocations, or NULL */
    uint32_t n_hint;        /* hinted allocations; n_hint_in of them went to `in` */
    uint32_t n_hint_in;
} avc_pool_t;

void  avc_pool_init(avc_pool_t *p, void *base, uint32_t size);     /* in = NULL */
void  avc_pool_mark(avc_pool_t *p);                                 /* and its `in` pool */
/* Signatures match avcd_alloc_fn / avcd_free_fn; ctx is the avc_pool_t. */
void *avc_pool_alloc(void *ctx, int32_t alignment, int32_t size);
void  avc_pool_free(void *ctx, void *buf);

#endif
