/* The shared-memory video ring that cicaalive (aa/src/cicaalive)
 * reads and feeds to the DM642 DSP, written here by CarPlay's video backend
 * (video_dsp.c) instead of libcicaa. CarPlay writes no audio ring: its sound
 * goes through the DRA300 (audio_dsp.c).
 *
 * The layout is a copy of libcicaa's aa_ring.h (LIVE1, /cicaa_live), field
 * for field, so that cicaalive reads it unchanged. Do not change it here alone.
 * Its name is CarPlay's own (CPL_LIVE_RING in cpl_paths.h, RING_NAME in
 * src/dsp/include/aa_ring.h for CarPlay's cicaalive), not libcicaa's
 * /cicaa_live: AAPlugin would take a stream config there for its own picture.
 * One producer: CarPlay and Android Auto must not run at the same time. */
#ifndef CIC_DSP_RING_H
#define CIC_DSP_RING_H

#include <stddef.h>
#include <stdint.h>

/* ---- /cpl_live: H.264 for cicaalive (aa_ring.h) ---- */
#define DSP_VRING_NAME   "/cpl_live"
#define DSP_VRING_MAGIC  0x4c495631u   /* 'LIV1' */
#define DSP_VRING_DATA   (2u * 1024u * 1024u)
#define DSP_VRING_CFGMAX 512u
#define DSP_REC_FRAME    2u
#define DSP_REC_WRAP     0xffffu

typedef struct {
    uint32_t magic, size;
    volatile uint32_t wpos, rpos;     /* byte offsets in data[]; rpos is the reader's */
    volatile uint32_t reader_pid;     /* set by cicaalive while attached, 0 when gone */
    volatile uint32_t want_idr;       /* reader asks the producer for a fresh IDR: 1 references lost, 2 behind
                                       * (dsp_hooks.h KEY_FRAME_*); any other non-zero value counts as 1 */
    volatile uint32_t cfg_gen, cfg_len;
    volatile uint32_t frames_in, frames_drop, width, height;
    uint8_t cfg[DSP_VRING_CFGMAX];    /* avcC */
    uint32_t pad[8];                  /* [0..2] clock offer, [3] what cicaalive dropped (cpr_reader_dropped) */
} dsp_vring_hdr;

/* One record: header + len bytes of 4-byte-length-prefixed NAL units, padded
 * to 4 bytes. pts_us is CLOCK_MONOTONIC at arrival, the clock cicaalive's
 * now_us() reads. */
typedef struct { uint32_t kind, len, idr, pad; uint64_t pts_us; } dsp_vring_rec;
#define DSP_VRING_BYTES (sizeof(dsp_vring_hdr) + DSP_VRING_DATA)

/* Maps the ring as libcicaa does (shm_open O_CREAT 0666, ftruncate, mmap) and
 * initialises its header if the magic does not match. NULL on failure. Never
 * unmapped: libcicaa keeps its mapping too. */
dsp_vring_hdr *dsp_vring_map(const char *name);

/* Writes one frame record exactly as libcicaa's ring_put() does: 4-aligned
 * records, a wrap marker when the record does not fit at the end, a 4-byte
 * gap so that wpos == rpos means empty, never more than half the ring.
 * Returns 0 written, 1 dropped (no reader, or no room). Never blocks. */
int dsp_vring_put(dsp_vring_hdr *r, const uint8_t *frame, uint32_t len, int idr, uint64_t pts_us);
/* The same with the record's pad word (older readers leave it 0 / ignore it):
 * tag = cpr_frame_tag(). */
int dsp_vring_put_tag(dsp_vring_hdr *r, const uint8_t *frame, uint32_t len, int idr, uint64_t pts_us, uint32_t tag);
/* Scatter-writes an optional prefix (e.g. the RGB route's 49-byte bootstrap SEI on an IDR)
 * followed immediately by frame as one atomic ring record (h.len = prefix_len + frame_len).
 * Avoids reserving unaligned headroom ahead of the decrypted frame buffer. */
int dsp_vring_put_parts(dsp_vring_hdr *r, const uint8_t *prefix, uint32_t prefix_len,
                        const uint8_t *frame, uint32_t frame_len, int idr, uint64_t pts_us, uint32_t tag);

/* Optional bootstrap prefix and two payload spans in one record. All
 * source bytes are copied before publishing wpos. No ring layout change. */
int dsp_vring_put_spans(dsp_vring_hdr *r, const uint8_t *prefix, uint32_t prefix_len,
                        const uint8_t *first, uint32_t first_len, const uint8_t *tail, uint32_t tail_len,
                        int idr, uint64_t pts_us, uint32_t tag);

/* Stores an avcC record in the header: cfg, cfg_len, then cfg_gen++ (the
 * reader re-sends its stream header when cfg_gen changes). -1 if too long. */
int dsp_vring_set_config(dsp_vring_hdr *r, const uint8_t *avcc, uint32_t len);

/* CLOCK_MONOTONIC in microseconds, as cicaalive's now_us(). */
uint64_t dsp_now_us(void);

#endif
