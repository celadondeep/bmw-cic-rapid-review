/*
 * MFi accessory identity: the certificate the phone asks for and a signer for
 * its challenges. Used by iAP2 authentication and by AirPlay /auth-setup.
 */
#ifndef CP_MFI_H
#define CP_MFI_H

#include <stddef.h>
#include <stdint.h>

struct cp_mfi {
    /* The certificate exactly as it goes on the wire (the PKCS#7 file). */
    const uint8_t *certificate;
    size_t certificate_len;
    /* MFi authentication protocol major version. 3 = P-256 ECDSA. */
    int protocol_major;
    /* Signs a 32-byte digest as-is (no further hashing). Writes r || s.
     * Returns 0 on success. */
    int (*sign)(struct cp_mfi *mfi, const uint8_t digest[32], uint8_t signature[64]);
};

/* Loads certificate.p7b and identity.pk8 (the P-256 private key, unencrypted
 * PKCS#8 DER) from a directory and checks they match. Returns NULL on failure. */
struct cp_mfi *cp_mfi_local_load(const char *directory);
void cp_mfi_local_free(struct cp_mfi *mfi);

#endif
