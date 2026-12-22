/*
 * Fast IETF ChaCha20-Poly1305 (RFC 8439) AEAD with hand-written SH4 assembly
 * kernels for the BMW CIC (SH7785, QNX 6.3.2, little-endian, PIC).
 *
 * Interface frozen for:
 *   - ap_chacha20_sh4.S  (ap_chacha20_block_sh4, ap_chacha20_xor_blocks_sh4)
 *   - ap_poly1305_sh4.S  (ap_poly1305_blocks_sh4)
 *   - ap_chacha_aead.c   (C fallbacks + one-shot IETF AEAD seal/open)
 */
#ifndef AP_CHACHA_SH4_H
#define AP_CHACHA_SH4_H

#include <stddef.h>
#include <stdint.h>

/*
 * Poly1305 32-bit limb state (mod 2^130 - 5).
 *
 * Exact struct layout relied upon by ap_poly1305_sh4.S (every offset <= 44,
 * directly addressable via SH4 mov.l @(disp, r4)):
 *   offset  0..16: h[0..4]   130-bit accumulator (h[0..3] full u32, h[4] <= 4)
 *   offset 20..32: r[0..3]   clamped key: r[0] &= 0x0fffffff, r[1..3] &= 0x0ffffffc
 *   offset 36..44: s[0..2]   precomputed: s[0] = r[1] + (r[1] >> 2),
 *                                         s[1] = r[2] + (r[2] >> 2),
 *                                         s[2] = r[3] + (r[3] >> 2)
 */
struct ap_poly1305_state {
    uint32_t h[5];
    uint32_t r[4];
    uint32_t s[3];
};

#define AP_POLY_OFF_H0 0
#define AP_POLY_OFF_H1 4
#define AP_POLY_OFF_H2 8
#define AP_POLY_OFF_H3 12
#define AP_POLY_OFF_H4 16
#define AP_POLY_OFF_R0 20
#define AP_POLY_OFF_R1 24
#define AP_POLY_OFF_R2 28
#define AP_POLY_OFF_R3 32
#define AP_POLY_OFF_S1 36
#define AP_POLY_OFF_S2 40
#define AP_POLY_OFF_S3 44

#if defined(__SH4__) && defined(__LITTLE_ENDIAN__)
#define AP_CHACHA_HAVE_SH4_ASM 1

/*
 * SH4 QNX 32-bit LE ABI for all three leaf assembly functions:
 *   - Args in r4, r5, r6, r7 (no stack args).
 *   - Must preserve callee-saved registers r8..r14 and pr (and r15).
 *   - Leaf functions: no external calls, no GOT/global references (100% PIC).
 */

/* Computes out[i] = chacha20_rounds(in)[i] + in[i] for i = 0..15.
 * out and in are 4-byte aligned; out may alias in. */
void ap_chacha20_block_sh4(uint32_t out[16], const uint32_t in[16]);

/* XORs nblocks full 64-byte blocks from in into out using IETF ChaCha20
 * starting at state[0..15]. Increments state[12] by nblocks (mod 2^32).
 * in and out may be equal (in-place) and may have any alignment.
 * If nblocks == 0, returns immediately without touching in/out/state. */
void ap_chacha20_xor_blocks_sh4(uint8_t *out, const uint8_t *in, uint32_t state[16],
                                size_t nblocks);

/* Processes nblocks 16-byte blocks of Poly1305 into st->h[0..4].
 * hibit is 1 for full blocks, 0 for a padded final block.
 * in may have any alignment. If nblocks == 0, returns immediately.
 * Precondition: st->h[4] <= 4, hibit <= 1. Postcondition: st->h[4] <= 4. */
void ap_poly1305_blocks_sh4(struct ap_poly1305_state *st, const uint8_t *in, size_t nblocks,
                            uint32_t hibit);
#else
#define AP_CHACHA_HAVE_SH4_ASM 0

/* Portable C implementations (used on host and for differential testing). */
void ap_chacha20_block_c(uint32_t out[16], const uint32_t in[16]);
void ap_chacha20_xor_blocks_c(uint8_t *out, const uint8_t *in, uint32_t state[16], size_t nblocks);
void ap_poly1305_blocks_c(struct ap_poly1305_state *st, const uint8_t *in, size_t nblocks,
                          uint32_t hibit);
#endif

/* One-shot RFC 8439 ChaCha20-Poly1305 AEAD (IETF 96-bit nonce).
 * Seal writes len + 16 bytes to out (ciphertext || tag).
 * Open verifies the trailing 16-byte tag first; on mismatch returns -1 and
 * leaves out untouched. In-place operation (out == plain / out == sealed) is supported. */
int ap_chacha_ietf_seal(const uint8_t key[32], const uint8_t nonce[12], const uint8_t *aad,
                        size_t aad_len, const uint8_t *plain, size_t len, uint8_t *out);
int ap_chacha_ietf_open(const uint8_t key[32], const uint8_t nonce[12], const uint8_t *aad,
                        size_t aad_len, const uint8_t *sealed, size_t len, uint8_t *out);

#endif
