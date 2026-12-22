/*
 * Crypto used by the AirPlay receiver, mirroring DiPlay's AirPlayCrypto,
 * Tlv8Codec, Srp6a and ControlCipher. Primitives come from mbedTLS
 * (SHA, HKDF, ChaCha20-Poly1305, AES, bignum) and Monocypher (X25519, Ed25519).
 */
#ifndef AP_CRYPTO_H
#define AP_CRYPTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define AP_KEY_LEN 32
#define AP_TAG_LEN 16
#define AP_NONCE_LEN 12

/* Cryptographically secure random bytes. Aborts if the entropy source fails. */
void ap_random(uint8_t *out, size_t len);

/* Hash of the concatenation of up to four parts; unused parts are NULL/0. */
struct ap_part {
    const uint8_t *data;
    size_t len;
};
void ap_sha512(uint8_t out[64], const struct ap_part *parts, size_t nparts);
void ap_sha256(uint8_t out[32], const struct ap_part *parts, size_t nparts);
void ap_sha1(uint8_t out[20], const struct ap_part *parts, size_t nparts);

/* HKDF-SHA-512 with ASCII salt and info, as every AirPlay key derivation uses. */
int ap_hkdf(const uint8_t *ikm, size_t ikm_len, const char *salt, const char *info,
            uint8_t *out, size_t out_len);

/* ChaCha20-Poly1305. Seal writes len + 16 bytes; open writes len - 16 bytes and
 * returns -1 if the tag does not verify. In-place operation is allowed. */
int ap_chacha_seal(const uint8_t key[32], const uint8_t nonce[12], const uint8_t *aad,
                   size_t aad_len, const uint8_t *plain, size_t len, uint8_t *out);
int ap_chacha_open(const uint8_t key[32], const uint8_t nonce[12], const uint8_t *aad,
                   size_t aad_len, const uint8_t *sealed, size_t len, uint8_t *out);
/* 4 zero bytes then the counter, little endian. */
void ap_nonce64(uint8_t nonce[12], uint64_t counter);
/* 4 zero bytes then up to 8 ASCII characters, e.g. "PS-Msg05". */
void ap_nonce_label(uint8_t nonce[12], const char *label);

int ap_aes_ctr128(const uint8_t key[16], const uint8_t iv[16], const uint8_t *in, size_t len,
                  uint8_t *out);

void ap_x25519_generate(uint8_t secret[32], uint8_t public_key[32]);
void ap_x25519_shared(uint8_t shared[32], const uint8_t secret[32], const uint8_t peer[32]);
/* Ed25519 keys are handled as BouncyCastle encodes them: a 32-byte seed. */
void ap_ed25519_public(uint8_t public_key[32], const uint8_t seed[32]);
void ap_ed25519_sign(uint8_t sig[64], const uint8_t seed[32], const uint8_t *msg, size_t len);
bool ap_ed25519_verify(const uint8_t sig[64], const uint8_t public_key[32], const uint8_t *msg,
                       size_t len);

void ap_hex(char *out, const uint8_t *data, size_t len); /* writes 2*len + 1 chars */

/* ---- TLV8 ---- */

struct ap_buf {
    uint8_t *data;
    size_t len, cap;
};
int ap_buf_append(struct ap_buf *b, const void *data, size_t len);
void ap_buf_consume(struct ap_buf *b, size_t len);
void ap_buf_free(struct ap_buf *b);

/* Appends one item, fragmenting values over 255 bytes. Call in wire order. */
int ap_tlv8_put(struct ap_buf *out, uint8_t type, const uint8_t *value, size_t len);
/* Finds an item and joins its fragments into a malloc'd buffer. Returns false
 * if absent. As in DiPlay, a repeated type that is not a continuation replaces
 * the earlier value. */
bool ap_tlv8_get(const uint8_t *buf, size_t len, uint8_t type, uint8_t **value, size_t *value_len);

/* ---- SRP-6a, 3072-bit group, SHA-512 (server side) ---- */

#define AP_SRP_N_BYTES 384
#define AP_SRP_SALT_BYTES 16
#define AP_SRP_PRIVATE_BYTES 32
#define AP_SRP_HASH_BYTES 64

struct ap_srp;
/* salt and private_b are random when NULL; tests pass fixed values. */
struct ap_srp *ap_srp_start(const char *username, const char *password, const uint8_t *salt,
                            const uint8_t *private_b);
const uint8_t *ap_srp_salt(const struct ap_srp *srp);     /* 16 bytes */
/* B as sent in M2: big-endian without leading zero bytes, *len of them (at most
 * 384), as Apple's HomeKitADK sends it. */
const uint8_t *ap_srp_public(const struct ap_srp *srp, size_t *len);
/* Checks the client's public key and proof. On success writes the session key
 * K = SHA-512(S) and the server proof M2, and returns true. */
bool ap_srp_verify(struct ap_srp *srp, const uint8_t *client_public, size_t client_public_len,
                   const uint8_t *client_proof, size_t proof_len, uint8_t session_key[64],
                   uint8_t server_proof[64]);
void ap_srp_free(struct ap_srp *srp);

/* ---- framed channel cipher (control and event connections) ---- */

#define AP_CIPHER_MAX_PAYLOAD 16384

struct ap_cipher {
    uint8_t read_key[32], write_key[32];
    uint64_t read_counter, write_counter;
};
void ap_cipher_init(struct ap_cipher *c, const uint8_t read_key[32], const uint8_t write_key[32]);
/* Appends [len u16 LE][ciphertext][tag] frames of at most 16384 bytes each. */
int ap_cipher_encrypt(struct ap_cipher *c, const uint8_t *plain, size_t len, struct ap_buf *out);
/* Decrypts every complete frame at the start of in, appends the plaintext to
 * out and removes the consumed bytes from in. Returns -1 on a bad tag. */
int ap_cipher_decrypt(struct ap_cipher *c, struct ap_buf *in, struct ap_buf *out);

#endif
