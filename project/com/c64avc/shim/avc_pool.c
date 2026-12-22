/* avc_pool: see avc_pool.h. */
#include "avc_pool.h"

void avc_pool_init(avc_pool_t *p, void *base, uint32_t size)
{
    p->base = (uint8_t *)base;
    p->size = size;
    p->used = 0;
    p->peak = 0;
    p->mark = 0;
    p->live = 0;
    p->live_above = 0;
    p->n_alloc = 0;
    p->n_fail = 0;
    p->req_bytes = 0;
    p->in = 0;
    p->n_hint = 0;
    p->n_hint_in = 0;
}

void avc_pool_mark(avc_pool_t *p)
{
    p->mark = p->used;
    p->live_above = 0;
    if (p->in)
        avc_pool_mark(p->in);
}

void *avc_pool_alloc(void *ctx, int32_t alignment, int32_t size)
{
    avc_pool_t *p = (avc_pool_t *)ctx;
    uint32_t align, start, addr;

    if (alignment > 0 && (alignment & AVC_POOL_HINT_INTERNAL)) {
        alignment &= ~AVC_POOL_HINT_INTERNAL;
        p->n_hint++;
        if (p->in) {
            void *r = avc_pool_alloc(p->in, alignment, size);
            if (r) {
                p->n_hint_in++;
                return r;
            }
        }
    }
    p->n_alloc++;
    if (size <= 0) {
        p->n_fail++;
        return 0;
    }
    align = (alignment > 0) ? (uint32_t)alignment : 1u;
    /* alignment is applied to the address, not the offset: the region base need not be aligned */
    addr = (uint32_t)(uintptr_t)(p->base + p->used);
    addr = (addr + align - 1u) / align * align;
    start = addr - (uint32_t)(uintptr_t)p->base;
    if (start > p->size || (uint32_t)size > p->size - start) {
        p->n_fail++;
        return 0;
    }
    p->used = start + (uint32_t)size;
    if (p->used > p->peak)
        p->peak = p->used;
    p->live++;
    if (start >= p->mark)
        p->live_above++;
    p->req_bytes += (uint32_t)size;
    return p->base + start;
}

void avc_pool_free(void *ctx, void *buf)
{
    avc_pool_t *p = (avc_pool_t *)ctx;
    uint8_t *b = (uint8_t *)buf;

    if (p->in && b >= p->in->base && b < p->in->base + p->in->size) {
        avc_pool_free(p->in, buf);
        return;
    }

    if (b == 0 || b < p->base || b >= p->base + p->size || p->live == 0)
        return;
    p->live--;
    if ((uint32_t)(b - p->base) >= p->mark && p->live_above > 0) {
        p->live_above--;
        if (p->live_above == 0)
            p->used = p->mark;
    }
    if (p->live == 0) {
        p->used = 0;
        p->mark = 0;
    }
}
