/*
 * File-backed MFi identity: signs with a P-256 private key held in memory.
 * Mirrors DiPlay's LocalMfiAuthenticationClient (protocol major 3, raw ECDSA
 * over a 32-byte digest, signature as r || s).
 */
#include "cp_mfi.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <mbedtls/ctr_drbg.h>
#include <mbedtls/ecdsa.h>
#include <mbedtls/entropy.h>
#include <mbedtls/pk.h>

#include "cp_log.h"
#include "cp_mem.h"

#define TAG "mfi"
#define MAX_FILE_BYTES 16384

struct mfi_local {
    struct cp_mfi base;
    uint8_t *certificate;
    mbedtls_ecp_group grp;
    mbedtls_mpi d;
    mbedtls_entropy_context entropy;
    mbedtls_ctr_drbg_context drbg;
};

static uint8_t *read_file(const char *dir, const char *name, size_t *len)
{
    char path[PATH_MAX];
    snprintf(path, sizeof(path), "%s/%s", dir, name);
    FILE *f = fopen(path, "rb");
    if (!f)
        return NULL;
    uint8_t *buf = malloc(MAX_FILE_BYTES);
    *len = buf ? fread(buf, 1, MAX_FILE_BYTES, f) : 0;
    fclose(f);
    if (*len == 0) {
        free(buf);
        return NULL;
    }
    return buf;
}

static int local_sign(struct cp_mfi *mfi, const uint8_t digest[32], uint8_t signature[64])
{
    struct mfi_local *m = (struct mfi_local *)mfi;
    mbedtls_mpi r, s;
    mbedtls_mpi_init(&r);
    mbedtls_mpi_init(&s);
    int rc = mbedtls_ecdsa_sign(&m->grp, &r, &s, &m->d, digest, 32, mbedtls_ctr_drbg_random,
                                &m->drbg);
    if (rc == 0)
        rc = mbedtls_mpi_write_binary(&r, signature, 32);
    if (rc == 0)
        rc = mbedtls_mpi_write_binary(&s, signature + 32, 32);
    mbedtls_mpi_free(&r);
    mbedtls_mpi_free(&s);
    return rc == 0 ? 0 : -1;
}

/* Derives the public point from the private key and looks for it inside the
 * certificate file. Avoids parsing PKCS#7 just to compare two keys. */
static int check_key_matches(struct mfi_local *m)
{
    mbedtls_ecp_point q;
    mbedtls_ecp_point_init(&q);
    uint8_t pub[65];
    size_t pub_len = 0;
    int rc = -1;
    if (mbedtls_ecp_mul(&m->grp, &q, &m->d, &m->grp.G, mbedtls_ctr_drbg_random, &m->drbg) == 0 &&
        mbedtls_ecp_point_write_binary(&m->grp, &q, MBEDTLS_ECP_PF_UNCOMPRESSED, &pub_len, pub,
                                       sizeof(pub)) == 0 &&
        pub_len == sizeof(pub) &&
        cp_memfind(m->certificate, m->base.certificate_len, pub, pub_len))
        rc = 0;
    mbedtls_ecp_point_free(&q);
    return rc;
}

/* identity.pk8: an unencrypted PKCS#8 key (`openssl pkcs8 -topk8 -nocrypt -outform DER`). Writes its P-256
 * private scalar. The DRBG is for the public point, which mbed TLS derives when the file has none. */
static int pk8_scalar(const uint8_t *der, size_t len, mbedtls_ctr_drbg_context *drbg, uint8_t d[32])
{
    mbedtls_pk_context pk;
    mbedtls_pk_init(&pk);
    size_t olen = 0;
    int rc = -1;
    if (mbedtls_pk_parse_key(&pk, der, len, NULL, 0, mbedtls_ctr_drbg_random, drbg) == 0 &&
        mbedtls_pk_get_type(&pk) == MBEDTLS_PK_ECKEY &&
        mbedtls_ecp_keypair_get_group_id(mbedtls_pk_ec(pk)) == MBEDTLS_ECP_DP_SECP256R1 &&
        mbedtls_ecp_write_key_ext(mbedtls_pk_ec(pk), &olen, d, 32) == 0 && olen == 32)
        rc = 0;
    mbedtls_pk_free(&pk);
    return rc;
}

/* The private key, from identity.pk8. Returns 0 on success. */
static int read_identity(const char *dir, mbedtls_ctr_drbg_context *drbg, uint8_t d[32])
{
    size_t len = 0;
    uint8_t *buf = read_file(dir, "identity.pk8", &len);
    if (!buf) {
        LOGE(TAG, "no identity.pk8 in %s", dir);
        return -1;
    }
    int rc = pk8_scalar(buf, len, drbg, d);
    if (rc != 0)
        LOGE(TAG, "identity.pk8 is not an unencrypted PKCS#8 P-256 key");
    memset(buf, 0, len);
    free(buf);
    return rc;
}

struct cp_mfi *cp_mfi_local_load(const char *directory)
{
    struct mfi_local *m = calloc(1, sizeof(*m));
    if (!m)
        return NULL;
    mbedtls_ecp_group_init(&m->grp);
    mbedtls_mpi_init(&m->d);
    mbedtls_entropy_init(&m->entropy);
    mbedtls_ctr_drbg_init(&m->drbg);

    uint8_t d[32];
    m->certificate = read_file(directory, "certificate.p7b", &m->base.certificate_len);
    if (!m->certificate) {
        LOGE(TAG, "no certificate.p7b in %s", directory);
        goto fail;
    }
    if (mbedtls_ctr_drbg_seed(&m->drbg, mbedtls_entropy_func, &m->entropy, NULL, 0) != 0 ||
        mbedtls_ecp_group_load(&m->grp, MBEDTLS_ECP_DP_SECP256R1) != 0) {
        LOGE(TAG, "DRBG seed or P-256 group load failed");
        goto fail;
    }
    if (read_identity(directory, &m->drbg, d) != 0)
        goto fail;
    int bad_key = mbedtls_mpi_read_binary(&m->d, d, sizeof(d)) != 0 ||
                  mbedtls_ecp_check_privkey(&m->grp, &m->d) != 0;
    memset(d, 0, sizeof(d));
    if (bad_key) {
        LOGE(TAG, "identity.pk8 is not a valid P-256 private key");
        goto fail;
    }

    m->base.certificate = m->certificate;
    m->base.protocol_major = 3;
    m->base.sign = local_sign;

    if (check_key_matches(m) != 0) {
        LOGE(TAG, "identity.pk8 does not match the key in certificate.p7b");
        goto fail;
    }
    LOGI(TAG, "loaded identity from %s (certificate %zu bytes)", directory,
         m->base.certificate_len);
    return &m->base;

fail:
    cp_mfi_local_free(&m->base);
    return NULL;
}

void cp_mfi_local_free(struct cp_mfi *mfi)
{
    struct mfi_local *m = (struct mfi_local *)mfi;
    if (!m)
        return;
    mbedtls_mpi_free(&m->d);
    mbedtls_ecp_group_free(&m->grp);
    mbedtls_ctr_drbg_free(&m->drbg);
    mbedtls_entropy_free(&m->entropy);
    free(m->certificate);
    free(m);
}
