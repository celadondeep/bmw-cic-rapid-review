/* Writer for cicaalive's shared-memory video ring (dsp_ring.h). The algorithms
 * are libcicaa's aa_video_native.c (ring_put, worker's config store), so
 * cicaalive sees the same bytes. */
#include <fcntl.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "dsp_ring.h"

#define BARRIER() __asm__ __volatile__("" ::: "memory")

uint64_t dsp_now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

static void *map(const char *name, size_t bytes)
{
    void *m;
    int fd = shm_open(name, O_RDWR | O_CREAT, 0666);
    if (fd < 0)
        return NULL;
    if (ftruncate(fd, (off_t)bytes)) {
        close(fd);
        return NULL;
    }
    m = mmap(0, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    return m == MAP_FAILED ? NULL : m;
}

dsp_vring_hdr *dsp_vring_map(const char *name)
{
    dsp_vring_hdr *r = map(name, DSP_VRING_BYTES);
    if (r && r->magic != DSP_VRING_MAGIC) {
        memset(r, 0, sizeof(*r));
        r->size = DSP_VRING_DATA;
        r->magic = DSP_VRING_MAGIC;
    }
    return r;
}

int dsp_vring_put(dsp_vring_hdr *r, const uint8_t *frame, uint32_t len, int idr, uint64_t pts_us)
{
    return dsp_vring_put_tag(r, frame, len, idr, pts_us, 0);
}

int dsp_vring_put_tag(dsp_vring_hdr *r, const uint8_t *frame, uint32_t len, int idr, uint64_t pts_us, uint32_t tag)
{
    return dsp_vring_put_parts(r, NULL, 0, frame, len, idr, pts_us, tag);
}

int dsp_vring_put_parts(dsp_vring_hdr *r, const uint8_t *prefix, uint32_t prefix_len,
                        const uint8_t *frame, uint32_t frame_len, int idr, uint64_t pts_us, uint32_t tag)
{
    return dsp_vring_put_spans(r, prefix, prefix_len, frame, frame_len, NULL, 0, idr, pts_us, tag);
}

int dsp_vring_put_spans(dsp_vring_hdr *r, const uint8_t *prefix, uint32_t prefix_len,
                        const uint8_t *first, uint32_t first_len, const uint8_t *tail, uint32_t tail_len,
                        int idr, uint64_t pts_us, uint32_t tag)
{
    dsp_vring_rec h;
    uint32_t total, need, w, rd;
    size_t need_sz;
    uint8_t *data;
    if (!r || !r->reader_pid)
        return 1;                                   /* nobody listening */
    if ((prefix_len && !prefix) || (first_len && !first) || (tail_len && !tail))
        return 1;
    if (!r->size || r->size > DSP_VRING_DATA || prefix_len > r->size ||
        first_len > r->size - prefix_len || tail_len > r->size - prefix_len - first_len)
        return 1;
    total = prefix_len + first_len + tail_len;
    need_sz = (sizeof(h) + (size_t)total + 3u) & ~(size_t)3u;
    if (need_sz > r->size / 2)
        return 1;
    need = (uint32_t)need_sz;
    w = r->wpos;
    rd = r->rpos;
    if (w >= r->size || rd >= r->size)
        return 1;
    data = (uint8_t *)(r + 1);
    if (w >= rd) {
        if (need + (rd == 0 ? 4u : 0u) <= r->size - w)
            ;                                       /* fits at the end */
        else if (need + 4 <= rd) {                  /* wrap to the start */
            uint32_t m = DSP_REC_WRAP;
            if (r->size - w >= 4)
                memcpy(data + w, &m, 4);
            w = 0;
        } else
            return 1;
    } else if (need + 4 > rd - w)
        return 1;
    memset(&h, 0, sizeof(h));
    h.kind = DSP_REC_FRAME;
    h.len = total;
    h.idr = idr ? 1u : 0u;
    h.pad = tag;
    h.pts_us = pts_us;
    memcpy(data + w, &h, sizeof(h));
    if (prefix_len)
        memcpy(data + w + sizeof(h), prefix, prefix_len);
    if (first_len)
        memcpy(data + w + sizeof(h) + prefix_len, first, first_len);
    if (tail_len)
        memcpy(data + w + sizeof(h) + prefix_len + first_len, tail, tail_len);
    /* Placement above guarantees w + need <= size, including after wrap. */
    BARRIER();
    r->wpos = w + need == r->size ? 0 : w + need;
    return 0;
}

int dsp_vring_set_config(dsp_vring_hdr *r, const uint8_t *avcc, uint32_t len)
{
    if (!len || len > DSP_VRING_CFGMAX)
        return -1;
    memcpy(r->cfg, avcc, len);
    r->cfg_len = len;
    BARRIER();
    r->cfg_gen++;
    return 0;
}
