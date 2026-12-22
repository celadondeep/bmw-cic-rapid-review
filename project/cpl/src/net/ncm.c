#include "ncm.h"

#include <string.h>

#define MAX_NDPS 16     /* NDP16 tables followed per block */
#define MAX_BLOCKS 64   /* NTBs per transfer */

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put16(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

int ncm_params_parse(const uint8_t *b, size_t len, struct ncm_params *out)
{
    if (len < NCM_NTB_PARAMETERS_LEN)
        return -1;
    memset(out, 0, sizeof(*out));
    /* b[0..1] wLength */
    out->formats = le16(b + 2);
    out->in_max = le32(b + 4);
    out->in_divisor = le16(b + 8);
    out->in_remainder = le16(b + 10);
    out->in_alignment = le16(b + 12);
    /* b[14..15] reserved */
    out->out_max = le32(b + 16);
    out->out_divisor = le16(b + 20);
    out->out_remainder = le16(b + 22);
    out->out_alignment = le16(b + 24);
    out->out_max_datagrams = le16(b + 26);
    if (!(out->formats & 1))
        return -1;
    if (!out->out_divisor)
        out->out_divisor = 1;
    if (out->out_remainder >= out->out_divisor)
        out->out_remainder = (uint16_t)(out->out_remainder % out->out_divisor);
    if (out->out_alignment < 4)
        out->out_alignment = 4;
    return 0;
}

/* One NTB16 at b (len bytes available). Returns its block length (0 if it
 * is not an NTB16) and adds the datagrams found to *count. */
static size_t parse_block(const uint8_t *b, size_t len, ncm_datagram_fn fn, void *user, int *count)
{
    size_t block, ndp;
    int tables;
    if (len < NCM_NTH16_LEN || memcmp(b, "NCMH", 4) != 0 || le16(b + 4) != NCM_NTH16_LEN)
        return 0;
    block = le16(b + 8);
    /* 0 or a length past the transfer: take what was received. */
    if (block == 0 || block > len)
        block = len;
    ndp = le16(b + 10);
    for (tables = 0; ndp && tables < MAX_NDPS; tables++) {
        size_t ndp_len, pos;
        int crc;
        if (ndp < NCM_NTH16_LEN || ndp + 8 > block)
            break;
        if (memcmp(b + ndp, "NCM0", 4) == 0)
            crc = 0;
        else if (memcmp(b + ndp, "NCM1", 4) == 0)
            crc = 1;
        else
            break;
        ndp_len = le16(b + ndp + 4);
        if (ndp_len < NCM_NDP16_MIN_LEN || ndp + ndp_len > block)
            break;
        for (pos = ndp + 8; pos + 4 <= ndp + ndp_len; pos += 4) {
            size_t at = le16(b + pos), n = le16(b + pos + 2);
            if (at == 0 || n == 0)
                break;
            if (crc) {
                if (n <= 4)
                    continue;
                n -= 4;  /* the CRC-32 after the frame */
            }
            if (at + n > block || n < 14)
                continue;
            fn(user, b + at, n);
            (*count)++;
        }
        if (le16(b + ndp + 6) == ndp)  /* points at itself; longer loops end at MAX_NDPS */
            break;
        ndp = le16(b + ndp + 6);
    }
    return block;
}

int ncm_parse_transfer(const uint8_t *buf, size_t len, ncm_datagram_fn fn, void *user)
{
    int count = 0, blocks;
    size_t off = 0;
    for (blocks = 0; blocks < MAX_BLOCKS && off < len; blocks++) {
        size_t used = parse_block(buf + off, len - off, fn, user, &count);
        if (!used)
            return blocks ? count : -1;
        off += used;
    }
    return count;
}

int ncm_build_ntb16(const struct ncm_params *p, uint16_t sequence, size_t len, uint8_t *out,
                    size_t cap, size_t *frame_offset)
{
    size_t align = p->out_alignment >= 4 ? p->out_alignment : 4;
    size_t divisor = p->out_divisor ? p->out_divisor : 1;
    size_t ndp = (NCM_NTH16_LEN + align - 1) / align * align;
    size_t frame = ndp + NCM_NDP16_MIN_LEN;  /* one entry + the (0, 0) end */
    size_t total, limit = p->out_max ? p->out_max : 0xffff;
    if (limit > 0xffff)
        limit = 0xffff;
    while (frame % divisor != p->out_remainder % divisor)
        frame++;
    total = frame + len;
    if (len == 0 || total > cap || total > limit)
        return -1;
    memset(out, 0, frame);
    memcpy(out, "NCMH", 4);
    put16(out + 4, NCM_NTH16_LEN);
    put16(out + 6, sequence);
    put16(out + 8, (uint32_t)total);
    put16(out + 10, (uint32_t)ndp);
    memcpy(out + ndp, "NCM0", 4);
    put16(out + ndp + 4, NCM_NDP16_MIN_LEN);
    put16(out + ndp + 6, 0);
    put16(out + ndp + 8, (uint32_t)frame);
    put16(out + ndp + 10, (uint32_t)len);
    /* out + ndp + 12..15: the terminating (0, 0), already zero */
    *frame_offset = frame;
    return (int)total;
}

/* The block length of k frames laid out as ncm_build_ntb16_multi does, or 0 if they do not fit. */
static size_t multi_len(const struct ncm_params *p, const size_t *lens, int k, size_t cap)
{
    size_t align = p->out_alignment >= 4 ? p->out_alignment : 4;
    size_t divisor = p->out_divisor ? p->out_divisor : 1;
    size_t ndp = (NCM_NTH16_LEN + align - 1) / align * align;
    size_t limit = p->out_max ? p->out_max : 0xffff, at;
    int i;
    if (k < 1 || k > NCM_NTB_FRAMES_MAX || (p->out_max_datagrams && k > p->out_max_datagrams))
        return 0;
    if (limit > 0xffff)
        limit = 0xffff;
    if (cap < limit)
        limit = cap;
    at = ndp + 8 + 4 * ((size_t)k + 1);             /* NDP16: k entries + the (0, 0) end */
    for (i = 0; i < k; i++) {
        while (at % divisor != p->out_remainder % divisor)
            at++;
        if (!lens[i] || at + lens[i] > limit)
            return 0;
        at += lens[i];
    }
    return at;
}

int ncm_ntb16_fit(const struct ncm_params *p, const size_t *lens, int k, size_t cap)
{
    /* Each more frame lengthens the NDP16 and so moves every datagram: lay out 1, 2, ... frames until one does not
     * fit (if n do not fit, more do not either). Sizes only, no copy; k <= NCM_NTB_FRAMES_MAX. */
    int n = 0;
    while (n < k && multi_len(p, lens, n + 1, cap))
        n++;
    return n;
}

int ncm_build_ntb16_multi(const struct ncm_params *p, uint16_t sequence, const uint8_t *const *frames,
                          const size_t *lens, int k, uint8_t *out, size_t cap)
{
    size_t align = p->out_alignment >= 4 ? p->out_alignment : 4;
    size_t divisor = p->out_divisor ? p->out_divisor : 1;
    size_t ndp = (NCM_NTH16_LEN + align - 1) / align * align;
    size_t ndp_len = 8 + 4 * ((size_t)k + 1);      /* k entries + the (0, 0) end */
    size_t at, total = multi_len(p, lens, k, cap);
    int i;
    if (!total)
        return -1;
    memset(out, 0, ndp + ndp_len);
    memcpy(out, "NCMH", 4);
    put16(out + 4, NCM_NTH16_LEN);
    put16(out + 6, sequence);
    put16(out + 8, (uint32_t)total);
    put16(out + 10, (uint32_t)ndp);
    memcpy(out + ndp, "NCM0", 4);
    put16(out + ndp + 4, (uint32_t)ndp_len);
    at = ndp + ndp_len;
    for (i = 0; i < k; i++) {
        while (at % divisor != p->out_remainder % divisor)
            out[at++] = 0;
        put16(out + ndp + 8 + 4 * (size_t)i, (uint32_t)at);
        put16(out + ndp + 10 + 4 * (size_t)i, (uint32_t)lens[i]);
        memcpy(out + at, frames[i], lens[i]);
        at += lens[i];
    }
    return (int)total;
}
