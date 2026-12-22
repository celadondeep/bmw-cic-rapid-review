/*
 * One-shot IETF ChaCha20-Poly1305 (RFC 8439) for the audio and screen streams
 * and the control channel, with portable C kernels and, on the SH4, the
 * hand-written ones of ap_chacha20_sh4.S / ap_poly1305_sh4.S (interface:
 * ap_chacha_sh4.h).
 *
 * The ChaCha20 state is built once per call; the Poly1305 key is taken from
 * block 0's words as they come out of the block function (no bytes in between);
 * open checks the tag before it writes a byte of the output.
 *
 * Poly1305 uses 32-bit limbs (radix 2^32, h[4] <= 4), the same arithmetic as
 * monocypher's poly_blocks, which the tests cross-check against.
 */
#include "ap_chacha_sh4.h"

#include <string.h>

#if (defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) &&                               \
     __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__) ||                                                \
    defined(__LITTLE_ENDIAN__)
#define AP_LE 1
#else
#define AP_LE 0
#endif

#if !AP_CHACHA_HAVE_SH4_ASM
/* A 32-bit word that may alias the bytes it is read from (GCC 3.3+). */
typedef uint32_t ap_u32a __attribute__((__may_alias__));
#endif

#if AP_CHACHA_HAVE_SH4_ASM
#define chacha_block ap_chacha20_block_sh4
#define chacha_xor_blocks ap_chacha20_xor_blocks_sh4
#define poly_blocks ap_poly1305_blocks_sh4
#else
#define chacha_block ap_chacha20_block_c
#define chacha_xor_blocks ap_chacha20_xor_blocks_c
#define poly_blocks ap_poly1305_blocks_c
#endif

static uint32_t load32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void store32_le(uint8_t *p, uint32_t w)
{
    p[0] = (uint8_t)w;
    p[1] = (uint8_t)(w >> 8);
    p[2] = (uint8_t)(w >> 16);
    p[3] = (uint8_t)(w >> 24);
}

/* Word wipe that the compiler cannot drop as a dead store. */
static void wipe_words(void *p, size_t nwords)
{
    volatile uint32_t *w = (volatile uint32_t *)p;
    size_t i;
    for (i = 0; i < nwords; i++)
        w[i] = 0;
}

/* ---------------- ChaCha20 ---------------- */

/* out[0..n) = in[0..n) ^ keystream bytes of ks (n <= 64); out may be in. */
static void xor_keystream_bytes(uint8_t *out, const uint8_t *in, const uint32_t ks[16], size_t n)
{
    size_t i;
    for (i = 0; i < n; i++)
        out[i] = (uint8_t)(in[i] ^ (uint8_t)(ks[i >> 2] >> (8 * (i & 3))));
}

#if !AP_CHACHA_HAVE_SH4_ASM
#define ROTL32(x, n) (((x) << (n)) | ((x) >> (32 - (n))))
#define QR(a, b, c, d)                                                                             \
    do {                                                                                           \
        a += b; d ^= a; d = ROTL32(d, 16);                                                         \
        c += d; b ^= c; b = ROTL32(b, 12);                                                         \
        a += b; d ^= a; d = ROTL32(d, 8);                                                          \
        c += d; b ^= c; b = ROTL32(b, 7);                                                          \
    } while (0)

void ap_chacha20_block_c(uint32_t out[16], const uint32_t in[16])
{
    uint32_t x0 = in[0], x1 = in[1], x2 = in[2], x3 = in[3];
    uint32_t x4 = in[4], x5 = in[5], x6 = in[6], x7 = in[7];
    uint32_t x8 = in[8], x9 = in[9], x10 = in[10], x11 = in[11];
    uint32_t x12 = in[12], x13 = in[13], x14 = in[14], x15 = in[15];
    int i;
    for (i = 0; i < 10; i++) {
        QR(x0, x4, x8, x12);
        QR(x1, x5, x9, x13);
        QR(x2, x6, x10, x14);
        QR(x3, x7, x11, x15);
        QR(x0, x5, x10, x15);
        QR(x1, x6, x11, x12);
        QR(x2, x7, x8, x13);
        QR(x3, x4, x9, x14);
    }
    /* Index by index: out may be in. */
    out[0] = x0 + in[0];
    out[1] = x1 + in[1];
    out[2] = x2 + in[2];
    out[3] = x3 + in[3];
    out[4] = x4 + in[4];
    out[5] = x5 + in[5];
    out[6] = x6 + in[6];
    out[7] = x7 + in[7];
    out[8] = x8 + in[8];
    out[9] = x9 + in[9];
    out[10] = x10 + in[10];
    out[11] = x11 + in[11];
    out[12] = x12 + in[12];
    out[13] = x13 + in[13];
    out[14] = x14 + in[14];
    out[15] = x15 + in[15];
}

void ap_chacha20_xor_blocks_c(uint8_t *out, const uint8_t *in, uint32_t state[16], size_t nblocks)
{
    uint32_t ks[16];
    if (nblocks == 0)
        return;
    while (nblocks--) {
        ap_chacha20_block_c(ks, state);
        state[12]++;
#if AP_LE
        if (((((uintptr_t)in) | ((uintptr_t)out)) & 3) == 0) {
            const ap_u32a *src = (const ap_u32a *)(const void *)in;
            ap_u32a *dst = (ap_u32a *)(void *)out;
            int j;
            for (j = 0; j < 16; j++)
                dst[j] = src[j] ^ ks[j];
        } else
#endif
            xor_keystream_bytes(out, in, ks, 64);
        in += 64;
        out += 64;
    }
    wipe_words(ks, 16);
}

/* ---------------- Poly1305 ---------------- */

void ap_poly1305_blocks_c(struct ap_poly1305_state *st, const uint8_t *in, size_t nblocks,
                          uint32_t hibit)
{
    const uint32_t r0 = st->r[0], r1 = st->r[1], r2 = st->r[2], r3 = st->r[3];
    const uint32_t rr0 = (r0 >> 2) * 5; /* r0's low 2 bits are not clamped: rr4 has them */
    const uint32_t rr1 = st->s[0], rr2 = st->s[1], rr3 = st->s[2];
    const uint32_t rr4 = r0 & 3;
    uint32_t h0 = st->h[0], h1 = st->h[1], h2 = st->h[2], h3 = st->h[3], h4 = st->h[4];
    if (nblocks == 0)
        return;
    while (nblocks--) {
        uint32_t m0, m1, m2, m3;
#if AP_LE
        if ((((uintptr_t)in) & 3) == 0) {
            const ap_u32a *w = (const ap_u32a *)(const void *)in;
            m0 = w[0];
            m1 = w[1];
            m2 = w[2];
            m3 = w[3];
        } else
#endif
        {
            m0 = load32_le(in);
            m1 = load32_le(in + 4);
            m2 = load32_le(in + 8);
            m3 = load32_le(in + 12);
        }
        in += 16;
        {
            /* h + m, no carry propagation */
            const uint64_t s0 = (uint64_t)h0 + m0;
            const uint64_t s1 = (uint64_t)h1 + m1;
            const uint64_t s2 = (uint64_t)h2 + m2;
            const uint64_t s3 = (uint64_t)h3 + m3;
            const uint32_t s4 = h4 + hibit;
            /* (h + m) * r, no carry propagation */
            const uint64_t x0 = s0 * r0 + s1 * rr3 + s2 * rr2 + s3 * rr1 + (uint64_t)(s4 * rr0);
            const uint64_t x1 = s0 * r1 + s1 * r0 + s2 * rr3 + s3 * rr2 + (uint64_t)(s4 * rr1);
            const uint64_t x2 = s0 * r2 + s1 * r1 + s2 * r0 + s3 * rr3 + (uint64_t)(s4 * rr2);
            const uint64_t x3 = s0 * r3 + s1 * r2 + s2 * r1 + s3 * r0 + (uint64_t)(s4 * rr3);
            const uint32_t x4 = s4 * rr4;
            /* partial reduction mod 2^130 - 5 */
            const uint32_t u5 = x4 + (uint32_t)(x3 >> 32);
            const uint64_t u0 = (uint64_t)((u5 >> 2) * 5) + (x0 & 0xffffffffu);
            const uint64_t u1 = (u0 >> 32) + (x1 & 0xffffffffu) + (x0 >> 32);
            const uint64_t u2 = (u1 >> 32) + (x2 & 0xffffffffu) + (x1 >> 32);
            const uint64_t u3 = (u2 >> 32) + (x3 & 0xffffffffu) + (x2 >> 32);
            const uint32_t u4 = (uint32_t)(u3 >> 32) + (u5 & 3);
            h0 = (uint32_t)u0;
            h1 = (uint32_t)u1;
            h2 = (uint32_t)u2;
            h3 = (uint32_t)u3;
            h4 = u4;
        }
    }
    st->h[0] = h0;
    st->h[1] = h1;
    st->h[2] = h2;
    st->h[3] = h3;
    st->h[4] = h4;
}
#endif /* !AP_CHACHA_HAVE_SH4_ASM */

/* MACs len bytes as RFC 8439's AEAD does: full blocks, then the tail zero
 * padded to a full block (hibit 1 for every block). */
static void poly_padded(struct ap_poly1305_state *st, const uint8_t *p, size_t len)
{
    size_t full = len >> 4, tail = len & 15;
    if (full)
        poly_blocks(st, p, full, 1);
    if (tail) {
        uint32_t block[4] = {0, 0, 0, 0};
        memcpy(block, p + (full << 4), tail);
        poly_blocks(st, (const uint8_t *)block, 1, 1);
    }
}

/* State for block counter 0 of key/nonce; Poly1305 keyed from that block. */
static void aead_init(uint32_t state[16], struct ap_poly1305_state *st, uint32_t pad[4],
                      const uint8_t key[32], const uint8_t nonce[12])
{
    uint32_t block[16];
    int i;
    state[0] = 0x61707865; /* "expand 32-byte k" */
    state[1] = 0x3320646e;
    state[2] = 0x79622d32;
    state[3] = 0x6b206574;
    for (i = 0; i < 8; i++)
        state[4 + i] = load32_le(key + 4 * i);
    state[12] = 0;
    state[13] = load32_le(nonce);
    state[14] = load32_le(nonce + 4);
    state[15] = load32_le(nonce + 8);

    chacha_block(block, state);
    st->h[0] = st->h[1] = st->h[2] = st->h[3] = st->h[4] = 0;
    st->r[0] = block[0] & 0x0fffffff;
    st->r[1] = block[1] & 0x0ffffffc;
    st->r[2] = block[2] & 0x0ffffffc;
    st->r[3] = block[3] & 0x0ffffffc;
    st->s[0] = st->r[1] + (st->r[1] >> 2);
    st->s[1] = st->r[2] + (st->r[2] >> 2);
    st->s[2] = st->r[3] + (st->r[3] >> 2);
    pad[0] = block[4];
    pad[1] = block[5];
    pad[2] = block[6];
    pad[3] = block[7];
    wipe_words(block, 16);
}

/* aad, ciphertext and the length block into st, then the tag as 4 words. */
static void aead_mac(uint32_t tag[4], struct ap_poly1305_state *st, const uint32_t pad[4],
                     const uint8_t *aad, size_t aad_len, const uint8_t *ct, size_t ct_len)
{
    uint32_t lengths[4];
    uint64_t c;
    int i;
    poly_padded(st, aad, aad_len);
    poly_padded(st, ct, ct_len);
#if AP_LE
    lengths[0] = (uint32_t)aad_len;
    lengths[1] = (uint32_t)((uint64_t)aad_len >> 32);
    lengths[2] = (uint32_t)ct_len;
    lengths[3] = (uint32_t)((uint64_t)ct_len >> 32);
#else
    store32_le((uint8_t *)lengths, (uint32_t)aad_len);
    store32_le((uint8_t *)lengths + 4, (uint32_t)((uint64_t)aad_len >> 32));
    store32_le((uint8_t *)lengths + 8, (uint32_t)ct_len);
    store32_le((uint8_t *)lengths + 12, (uint32_t)((uint64_t)ct_len >> 32));
#endif
    poly_blocks(st, (const uint8_t *)lengths, 1, 1);

    /* h + 5 carries into bit 130 iff h >= 2^130 - 5: then subtract p once. */
    c = 5;
    for (i = 0; i < 4; i++) {
        c += st->h[i];
        c >>= 32;
    }
    c += st->h[4];
    c = (c >> 2) * 5;
    for (i = 0; i < 4; i++) {
        c += (uint64_t)st->h[i] + pad[i];
        tag[i] = (uint32_t)c;
        c >>= 32;
    }
}

/* out[0..len) = in[0..len) ^ ChaCha20 from state (counter already set). */
static void chacha_xor(uint8_t *out, const uint8_t *in, uint32_t state[16], size_t len)
{
    size_t nblocks = len >> 6, tail = len & 63;
    if (nblocks)
        chacha_xor_blocks(out, in, state, nblocks);
    if (tail) {
        uint32_t ks[16];
        chacha_block(ks, state);
        state[12]++;
        xor_keystream_bytes(out + (nblocks << 6), in + (nblocks << 6), ks, tail);
        wipe_words(ks, 16);
    }
}

int ap_chacha_ietf_seal(const uint8_t key[32], const uint8_t nonce[12], const uint8_t *aad,
                        size_t aad_len, const uint8_t *plain, size_t len, uint8_t *out)
{
    uint32_t state[16], pad[4], tag[4];
    struct ap_poly1305_state st;
    int i;
    aead_init(state, &st, pad, key, nonce);
    state[12] = 1;
    if (len)
        chacha_xor(out, plain, state, len);
    aead_mac(tag, &st, pad, aad, aad_len, out, len);
    for (i = 0; i < 4; i++)
        store32_le(out + len + 4 * i, tag[i]);
    wipe_words(state, 16);
    wipe_words(&st, sizeof(st) / 4);
    wipe_words(pad, 4);
    wipe_words(tag, 4);
    return 0;
}

int ap_chacha_ietf_open(const uint8_t key[32], const uint8_t nonce[12], const uint8_t *aad,
                        size_t aad_len, const uint8_t *sealed, size_t len, uint8_t *out)
{
    uint32_t state[16], pad[4], tag[4], got[4], diff = 0;
    struct ap_poly1305_state st;
    size_t plain_len;
    int i;
    if (len < 16)
        return -1;
    plain_len = len - 16;
    /* Load the tag words out first: nothing written to out can disturb it. */
    for (i = 0; i < 4; i++)
        got[i] = load32_le(sealed + plain_len + 4 * i);
    aead_init(state, &st, pad, key, nonce);
    aead_mac(tag, &st, pad, aad, aad_len, sealed, plain_len);
    for (i = 0; i < 4; i++)
        diff |= tag[i] ^ got[i];
    wipe_words(&st, sizeof(st) / 4);
    wipe_words(pad, 4);
    wipe_words(tag, 4);
    if (diff != 0) {
        wipe_words(state, 16);
        return -1;
    }
    state[12] = 1;
    if (plain_len)
        chacha_xor(out, sealed, state, plain_len);
    wipe_words(state, 16);
    return 0;
}
