#include "ap_crypto.h"

#include <pthread.h>
#include <stdlib.h>
#include <string.h>

#include <mbedtls/aes.h>
#include <mbedtls/bignum.h>
#include <mbedtls/ctr_drbg.h>
#include <mbedtls/entropy.h>
#include <mbedtls/hkdf.h>
#include <mbedtls/md.h>
#include <mbedtls/sha1.h>
#include <mbedtls/sha256.h>
#include <mbedtls/sha512.h>

#include "ap_chacha_sh4.h"
#include "cp_log.h"
#include "monocypher-ed25519.h"
#include "monocypher.h"

#define TAG "ap-crypt"

/* ---- random ---- */

static pthread_mutex_t rng_lock = PTHREAD_MUTEX_INITIALIZER;
static mbedtls_entropy_context rng_entropy;
static mbedtls_ctr_drbg_context rng_drbg;
static bool rng_ready;

void ap_random(uint8_t *out, size_t len)
{
    pthread_mutex_lock(&rng_lock);
    if (!rng_ready) {
        mbedtls_entropy_init(&rng_entropy);
        mbedtls_ctr_drbg_init(&rng_drbg);
        if (mbedtls_ctr_drbg_seed(&rng_drbg, mbedtls_entropy_func, &rng_entropy,
                                  (const unsigned char *)"airplay", 7) != 0) {
            LOGE(TAG, "random generator could not be seeded");
            abort();
        }
        rng_ready = true;
    }
    /* Keys must never be predictable, so a failing generator is fatal. */
    if (mbedtls_ctr_drbg_random(&rng_drbg, out, len) != 0) {
        LOGE(TAG, "random generator failed");
        abort();
    }
    pthread_mutex_unlock(&rng_lock);
}

/* ---- hashes ---- */

void ap_sha512(uint8_t out[64], const struct ap_part *parts, size_t nparts)
{
    mbedtls_sha512_context ctx;
    mbedtls_sha512_init(&ctx);
    mbedtls_sha512_starts(&ctx, 0);
    for (size_t i = 0; i < nparts; i++)
        mbedtls_sha512_update(&ctx, parts[i].data, parts[i].len);
    mbedtls_sha512_finish(&ctx, out);
    mbedtls_sha512_free(&ctx);
}

void ap_sha256(uint8_t out[32], const struct ap_part *parts, size_t nparts)
{
    mbedtls_sha256_context ctx;
    mbedtls_sha256_init(&ctx);
    mbedtls_sha256_starts(&ctx, 0);
    for (size_t i = 0; i < nparts; i++)
        mbedtls_sha256_update(&ctx, parts[i].data, parts[i].len);
    mbedtls_sha256_finish(&ctx, out);
    mbedtls_sha256_free(&ctx);
}

void ap_sha1(uint8_t out[20], const struct ap_part *parts, size_t nparts)
{
    mbedtls_sha1_context ctx;
    mbedtls_sha1_init(&ctx);
    mbedtls_sha1_starts(&ctx);
    for (size_t i = 0; i < nparts; i++)
        mbedtls_sha1_update(&ctx, parts[i].data, parts[i].len);
    mbedtls_sha1_finish(&ctx, out);
    mbedtls_sha1_free(&ctx);
}

int ap_hkdf(const uint8_t *ikm, size_t ikm_len, const char *salt, const char *info,
            uint8_t *out, size_t out_len)
{
    const mbedtls_md_info_t *md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA512);
    if (!md)
        return -1;
    return mbedtls_hkdf(md, (const unsigned char *)salt, strlen(salt), ikm, ikm_len,
                        (const unsigned char *)info, strlen(info), out, out_len) == 0
               ? 0
               : -1;
}

/* ---- AEAD ---- */

/* RFC 8439 ChaCha20-Poly1305, one shot: ap_chacha_aead.c (SH4 assembly kernels
 * on the car, portable C elsewhere). */
int ap_chacha_seal(const uint8_t key[32], const uint8_t nonce[12], const uint8_t *aad,
                   size_t aad_len, const uint8_t *plain, size_t len, uint8_t *out)
{
    return ap_chacha_ietf_seal(key, nonce, aad, aad_len, plain, len, out);
}

/* The tag is checked before out is written: on failure out is untouched. */
int ap_chacha_open(const uint8_t key[32], const uint8_t nonce[12], const uint8_t *aad,
                   size_t aad_len, const uint8_t *sealed, size_t len, uint8_t *out)
{
    return ap_chacha_ietf_open(key, nonce, aad, aad_len, sealed, len, out);
}

void ap_nonce64(uint8_t nonce[12], uint64_t counter)
{
    memset(nonce, 0, 4);
    for (int i = 4; i < 12; i++) {
        nonce[i] = (uint8_t)counter;
        counter >>= 8;
    }
}

void ap_nonce_label(uint8_t nonce[12], const char *label)
{
    size_t len = strlen(label);
    memset(nonce, 0, 12);
    memcpy(nonce + 4, label, len < 8 ? len : 8);
}

int ap_aes_ctr128(const uint8_t key[16], const uint8_t iv[16], const uint8_t *in, size_t len,
                  uint8_t *out)
{
    mbedtls_aes_context ctx;
    uint8_t counter[16], stream[16];
    size_t offset = 0;
    memcpy(counter, iv, 16);
    mbedtls_aes_init(&ctx);
    int rc = mbedtls_aes_setkey_enc(&ctx, key, 128);
    if (rc == 0)
        rc = mbedtls_aes_crypt_ctr(&ctx, len, &offset, counter, stream, in, out);
    mbedtls_aes_free(&ctx);
    return rc == 0 ? 0 : -1;
}

/* ---- curve25519 ---- */

void ap_x25519_generate(uint8_t secret[32], uint8_t public_key[32])
{
    ap_random(secret, 32);
    crypto_x25519_public_key(public_key, secret);
}

void ap_x25519_shared(uint8_t shared[32], const uint8_t secret[32], const uint8_t peer[32])
{
    crypto_x25519(shared, secret, peer);
}

void ap_ed25519_public(uint8_t public_key[32], const uint8_t seed[32])
{
    uint8_t secret[64], copy[32];
    memcpy(copy, seed, 32); /* key_pair wipes the seed it is given */
    crypto_ed25519_key_pair(secret, public_key, copy);
    crypto_wipe(secret, sizeof(secret));
}

void ap_ed25519_sign(uint8_t sig[64], const uint8_t seed[32], const uint8_t *msg, size_t len)
{
    uint8_t secret[64], public_key[32], copy[32];
    memcpy(copy, seed, 32);
    crypto_ed25519_key_pair(secret, public_key, copy);
    crypto_ed25519_sign(sig, secret, msg, len);
    crypto_wipe(secret, sizeof(secret));
}

bool ap_ed25519_verify(const uint8_t sig[64], const uint8_t public_key[32], const uint8_t *msg,
                       size_t len)
{
    return crypto_ed25519_check(sig, public_key, msg, len) == 0;
}

void ap_hex(char *out, const uint8_t *data, size_t len)
{
    static const char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < len; i++) {
        out[i * 2] = digits[data[i] >> 4];
        out[i * 2 + 1] = digits[data[i] & 15];
    }
    out[len * 2] = 0;
}

/* ---- byte buffer ---- */

int ap_buf_append(struct ap_buf *b, const void *data, size_t len)
{
    if (b->len + len > b->cap) {
        size_t cap = b->cap ? b->cap : 256;
        while (cap < b->len + len)
            cap *= 2;
        uint8_t *grown = realloc(b->data, cap);
        if (!grown)
            return -1;
        b->data = grown;
        b->cap = cap;
    }
    if (len)
        memcpy(b->data + b->len, data, len);
    b->len += len;
    return 0;
}

void ap_buf_consume(struct ap_buf *b, size_t len)
{
    if (len >= b->len) {
        b->len = 0;
        return;
    }
    memmove(b->data, b->data + len, b->len - len);
    b->len -= len;
}

void ap_buf_free(struct ap_buf *b)
{
    free(b->data);
    memset(b, 0, sizeof(*b));
}

/* ---- TLV8 ---- */

int ap_tlv8_put(struct ap_buf *out, uint8_t type, const uint8_t *value, size_t len)
{
    size_t done = 0;
    do {
        size_t chunk = len - done > 255 ? 255 : len - done;
        uint8_t head[2] = {type, (uint8_t)chunk};
        if (ap_buf_append(out, head, 2) != 0 || ap_buf_append(out, value + done, chunk) != 0)
            return -1;
        done += chunk;
    } while (done < len);
    return 0;
}

bool ap_tlv8_get(const uint8_t *buf, size_t len, uint8_t type, uint8_t **value, size_t *value_len)
{
    struct ap_buf acc = {0};
    bool found = false;
    int prev_type = -1;
    size_t prev_len = 0, pos = 0;
    while (pos + 2 <= len) {
        uint8_t t = buf[pos];
        size_t l = buf[pos + 1];
        if (pos + 2 + l > len)
            break;
        if (t == type) {
            /* Only a fragment directly after a full 255-byte one continues it. */
            if (!(found && prev_type == t && prev_len == 255))
                acc.len = 0;
            if (ap_buf_append(&acc, buf + pos + 2, l) != 0) {
                ap_buf_free(&acc);
                return false;
            }
            found = true;
        }
        prev_type = t;
        prev_len = l;
        pos += 2 + l;
    }
    if (!found) {
        ap_buf_free(&acc);
        return false;
    }
    if (!acc.data)
        acc.data = malloc(1);
    *value = acc.data;
    *value_len = acc.len;
    return acc.data != NULL;
}

/* ---- SRP-6a ---- */

static const char SRP_N_HEX[] =
    "FFFFFFFFFFFFFFFFC90FDAA22168C234C4C6628B80DC1CD129024E088A67CC74020BBEA63B139B22514A0879"
    "8E3404DDEF9519B3CD3A431B302B0A6DF25F14374FE1356D6D51C245E485B576625E7EC6F44C42E9A637ED6B"
    "0BFF5CB6F406B7EDEE386BFB5A899FA5AE9F24117C4B1FE649286651ECE45B3DC2007CB8A163BF0598DA4836"
    "1C55D39A69163FA8FD24CF5F83655D23DCA3AD961C62F356208552BB9ED529077096966D670C354E4ABC9804"
    "F1746C08CA18217C32905E462E36CE3BE39E772C180E86039B2783A2EC07A28FB5C55DF06F4C52C9DE2BCBF6"
    "955817183995497CEA956AE515D2261898FA051015728E5A8AAAC42DAD33170D04507A33A85521ABDF1CBA64"
    "ECFB850458DBEF0A8AEA71575D060C7DB3970F85A6E1E4C7ABF5AE8CDB0933D71E8C94E04A25619DCEE3D226"
    "1AD2EE6BF12FFA06D98A0864D87602733EC86A64521F2B18177B200CBBE117577A615D6C770988C0BAD946E2"
    "08E24FA074E5AB3143DB5BFCE0FD108E4B82D120A93AD2CAFFFFFFFFFFFFFFFF";

struct ap_srp {
    mbedtls_mpi n, g, v, b, B;
    uint8_t salt[AP_SRP_SALT_BYTES];
    uint8_t public_b[AP_SRP_N_BYTES];
    uint8_t identity_hash[64];
};

/* Big-endian bytes without leading zeros; zero is a single 0x00 (Srp6a.toBytes). */
static size_t mpi_bytes(const mbedtls_mpi *x, uint8_t out[AP_SRP_N_BYTES])
{
    size_t len = mbedtls_mpi_size(x);
    if (len == 0) {
        out[0] = 0;
        return 1;
    }
    if (len > AP_SRP_N_BYTES || mbedtls_mpi_write_binary(x, out, len) != 0)
        return 0;
    return len;
}

/* Left-padded to the size of N (Srp6a.pad). Values are always reduced mod N. */
static int mpi_pad(const mbedtls_mpi *x, uint8_t out[AP_SRP_N_BYTES])
{
    return mbedtls_mpi_write_binary(x, out, AP_SRP_N_BYTES);
}

struct ap_srp *ap_srp_start(const char *username, const char *password, const uint8_t *salt,
                            const uint8_t *private_b)
{
    struct ap_srp *srp = calloc(1, sizeof(*srp));
    if (!srp)
        return NULL;
    mbedtls_mpi k, x, t;
    uint8_t n_bytes[AP_SRP_N_BYTES], g_pad[AP_SRP_N_BYTES], hash[64], inner[64];
    uint8_t b_bytes[AP_SRP_PRIVATE_BYTES];
    mbedtls_mpi_init(&srp->n);
    mbedtls_mpi_init(&srp->g);
    mbedtls_mpi_init(&srp->v);
    mbedtls_mpi_init(&srp->b);
    mbedtls_mpi_init(&srp->B);
    mbedtls_mpi_init(&k);
    mbedtls_mpi_init(&x);
    mbedtls_mpi_init(&t);

    if (salt)
        memcpy(srp->salt, salt, AP_SRP_SALT_BYTES);
    else
        ap_random(srp->salt, AP_SRP_SALT_BYTES);
    if (private_b)
        memcpy(b_bytes, private_b, sizeof(b_bytes));
    else
        ap_random(b_bytes, sizeof(b_bytes));

    int rc = mbedtls_mpi_read_string(&srp->n, 16, SRP_N_HEX);
    if (rc == 0)
        rc = mbedtls_mpi_lset(&srp->g, 5);
    if (rc == 0)
        rc = mpi_pad(&srp->n, n_bytes);
    if (rc == 0)
        rc = mpi_pad(&srp->g, g_pad);
    if (rc == 0) {
        /* k = H(N | pad(g)) */
        struct ap_part parts[] = {{n_bytes, sizeof(n_bytes)}, {g_pad, sizeof(g_pad)}};
        ap_sha512(hash, parts, 2);
        rc = mbedtls_mpi_read_binary(&k, hash, sizeof(hash));
    }
    if (rc == 0) {
        /* x = H(salt | H(username ":" password)) */
        struct ap_part id[] = {{(const uint8_t *)username, strlen(username)},
                               {(const uint8_t *)":", 1},
                               {(const uint8_t *)password, strlen(password)}};
        ap_sha512(inner, id, 3);
        struct ap_part parts[] = {{srp->salt, sizeof(srp->salt)}, {inner, sizeof(inner)}};
        ap_sha512(hash, parts, 2);
        rc = mbedtls_mpi_read_binary(&x, hash, sizeof(hash));
    }
    if (rc == 0)
        rc = mbedtls_mpi_exp_mod(&srp->v, &srp->g, &x, &srp->n, NULL);
    if (rc == 0)
        rc = mbedtls_mpi_read_binary(&srp->b, b_bytes, sizeof(b_bytes));
    /* B = (k*v + g^b) mod N */
    if (rc == 0)
        rc = mbedtls_mpi_exp_mod(&t, &srp->g, &srp->b, &srp->n, NULL);
    if (rc == 0)
        rc = mbedtls_mpi_mul_mpi(&k, &k, &srp->v);
    if (rc == 0)
        rc = mbedtls_mpi_add_mpi(&k, &k, &t);
    if (rc == 0)
        rc = mbedtls_mpi_mod_mpi(&srp->B, &k, &srp->n);
    if (rc == 0)
        rc = mpi_pad(&srp->B, srp->public_b);
    struct ap_part user[] = {{(const uint8_t *)username, strlen(username)}};
    ap_sha512(srp->identity_hash, user, 1);

    mbedtls_mpi_free(&k);
    mbedtls_mpi_free(&x);
    mbedtls_mpi_free(&t);
    crypto_wipe(b_bytes, sizeof(b_bytes));
    if (rc != 0) {
        ap_srp_free(srp);
        return NULL;
    }
    return srp;
}

const uint8_t *ap_srp_salt(const struct ap_srp *srp)
{
    return srp->salt;
}

/* Leading zero bytes of a 384-byte big-endian value (all 384 if it is zero). */
static size_t lead_zeros(const uint8_t x[AP_SRP_N_BYTES])
{
    size_t z = 0;
    while (z < AP_SRP_N_BYTES && x[z] == 0)
        z++;
    return z;
}

const uint8_t *ap_srp_public(const struct ap_srp *srp, size_t *len)
{
    size_t z = lead_zeros(srp->public_b);
    *len = AP_SRP_N_BYTES - z;
    return srp->public_b + z;
}

bool ap_srp_verify(struct ap_srp *srp, const uint8_t *client_public, size_t client_public_len,
                   const uint8_t *client_proof, size_t proof_len, uint8_t session_key[64],
                   uint8_t server_proof[64])
{
    mbedtls_mpi A, u, S, t;
    uint8_t a_pad[AP_SRP_N_BYTES], bytes[AP_SRP_N_BYTES], hash[64], hn[64], hg[64], expect[64];
    bool ok = false;
    mbedtls_mpi_init(&A);
    mbedtls_mpi_init(&u);
    mbedtls_mpi_init(&S);
    mbedtls_mpi_init(&t);

    if (mbedtls_mpi_read_binary(&A, client_public, client_public_len) != 0 ||
        mbedtls_mpi_mod_mpi(&t, &A, &srp->n) != 0 || mbedtls_mpi_cmp_int(&t, 0) == 0)
        goto done;
    /* DiPlay pads A as received; a client never sends A >= N, so reject that
     * instead of reproducing its unpadded fallback. */
    if (mbedtls_mpi_cmp_mpi(&A, &srp->n) >= 0 || mpi_pad(&A, a_pad) != 0)
        goto done;

    /* u = H(pad(A) | pad(B));  S = (A * v^u)^b mod N */
    struct ap_part up[] = {{a_pad, sizeof(a_pad)}, {srp->public_b, AP_SRP_N_BYTES}};
    ap_sha512(hash, up, 2);
    if (mbedtls_mpi_read_binary(&u, hash, sizeof(hash)) != 0 ||
        mbedtls_mpi_exp_mod(&t, &srp->v, &u, &srp->n, NULL) != 0 ||
        mbedtls_mpi_mul_mpi(&t, &t, &A) != 0 || mbedtls_mpi_mod_mpi(&t, &t, &srp->n) != 0 ||
        mbedtls_mpi_exp_mod(&S, &t, &srp->b, &srp->n, NULL) != 0)
        goto done;

    /* K = H(S) over the minimal encoding of S. */
    size_t len = mpi_bytes(&S, bytes);
    if (len == 0)
        goto done;
    struct ap_part sp[] = {{bytes, len}};
    ap_sha512(session_key, sp, 1);

    /* M1 = H(H(N) xor H(g) | H(I) | salt | A | B | K), with A and B stripped of
     * leading zero bytes (matching Apple's HomeKitADK HAP_srp_proof_m1; padding
     * them breaks verification whenever the iPhone's A starts with 0x00 and is
     * sent as 383 bytes). u keeps pad(A). */
    size_t za = lead_zeros(a_pad), zb = lead_zeros(srp->public_b);
    if (mpi_pad(&srp->n, bytes) != 0)
        goto done;
    struct ap_part np[] = {{bytes, AP_SRP_N_BYTES}};
    ap_sha512(hn, np, 1);
    const uint8_t g_byte = 5;
    struct ap_part gp[] = {{&g_byte, 1}};
    ap_sha512(hg, gp, 1);
    for (size_t i = 0; i < sizeof(hn); i++)
        hn[i] ^= hg[i];
    struct ap_part m1[] = {{hn, sizeof(hn)},
                           {srp->identity_hash, 64},
                           {srp->salt, sizeof(srp->salt)},
                           {a_pad + za, sizeof(a_pad) - za},
                           {srp->public_b + zb, AP_SRP_N_BYTES - zb},
                           {session_key, 64}};
    ap_sha512(expect, m1, 6);
    if (proof_len != sizeof(expect))
        goto done;
    uint8_t diff = 0;
    for (size_t i = 0; i < sizeof(expect); i++)
        diff |= (uint8_t)(expect[i] ^ client_proof[i]);
    if (diff != 0)
        goto done;

    /* M2 = H(A | M1 | K), A again without leading zero bytes. HomeKitADK's
     * HAP_srp_proof_m2 hashes pad(A), but the iPhone's AirPlay pair-setup does
     * not: with pad(A) it closes the connection after M4 whenever its A starts
     * with 0x00 (the same 1 in 256 as M1). */
    struct ap_part m2[] = {{a_pad + za, sizeof(a_pad) - za},
                           {client_proof, proof_len},
                           {session_key, 64}};
    ap_sha512(server_proof, m2, 3);
    ok = true;
done:
    mbedtls_mpi_free(&A);
    mbedtls_mpi_free(&u);
    mbedtls_mpi_free(&S);
    mbedtls_mpi_free(&t);
    return ok;
}

void ap_srp_free(struct ap_srp *srp)
{
    if (!srp)
        return;
    mbedtls_mpi_free(&srp->n);
    mbedtls_mpi_free(&srp->g);
    mbedtls_mpi_free(&srp->v);
    mbedtls_mpi_free(&srp->b);
    mbedtls_mpi_free(&srp->B);
    free(srp);
}

/* ---- framed channel cipher ---- */

void ap_cipher_init(struct ap_cipher *c, const uint8_t read_key[32], const uint8_t write_key[32])
{
    memcpy(c->read_key, read_key, 32);
    memcpy(c->write_key, write_key, 32);
    c->read_counter = 0;
    c->write_counter = 0;
}

int ap_cipher_encrypt(struct ap_cipher *c, const uint8_t *plain, size_t len, struct ap_buf *out)
{
    size_t done = 0;
    /* An empty message still produces one empty frame, as ControlCipher does. */
    do {
        size_t chunk = len - done > AP_CIPHER_MAX_PAYLOAD ? AP_CIPHER_MAX_PAYLOAD : len - done;
        uint8_t head[2] = {(uint8_t)chunk, (uint8_t)(chunk >> 8)};
        uint8_t nonce[AP_NONCE_LEN];
        static const uint8_t tag_room[AP_TAG_LEN];
        size_t start = out->len;
        ap_nonce64(nonce, c->write_counter);
        if (ap_buf_append(out, head, 2) != 0 || ap_buf_append(out, plain + done, chunk) != 0 ||
            ap_buf_append(out, tag_room, AP_TAG_LEN) != 0)
            return -1;
        if (ap_chacha_seal(c->write_key, nonce, head, 2, out->data + start + 2, chunk,
                           out->data + start + 2) != 0)
            return -1;
        c->write_counter++;
        done += chunk;
    } while (done < len);
    return 0;
}

int ap_cipher_decrypt(struct ap_cipher *c, struct ap_buf *in, struct ap_buf *out)
{
    size_t pos = 0;
    int rc = 0;
    while (in->len - pos >= 2) {
        size_t len = (size_t)in->data[pos] | ((size_t)in->data[pos + 1] << 8);
        size_t frame = 2 + len + AP_TAG_LEN;
        if (in->len - pos < frame)
            break;
        uint8_t nonce[AP_NONCE_LEN];
        size_t start = out->len;
        ap_nonce64(nonce, c->read_counter);
        if (ap_buf_append(out, in->data + pos + 2, len) != 0 ||
            ap_chacha_open(c->read_key, nonce, in->data + pos, 2, in->data + pos + 2,
                           len + AP_TAG_LEN, out->data + start) != 0) {
            out->len = start;
            rc = -1;
            break;
        }
        c->read_counter++;
        pos += frame;
    }
    ap_buf_consume(in, pos);
    return rc;
}
