/* MBEDTLS_USER_CONFIG_FILE for the CIC build (tools/build.py), applied on top
 * of mbed TLS's default configuration. libcarplay needs only the crypto
 * (AES-CTR, ChaCha20-Poly1305, ECDSA/ECP P-256, bignum, HKDF, SHA-1/256/512,
 * CTR-DRBG); TLS is for lockdown's carkit service once that is ported. */
#undef MBEDTLS_NET_C          /* BSD sockets wrapper: unused, net_sockets.c not built */
#undef MBEDTLS_TIMING_C       /* timing.c not built */
#undef MBEDTLS_DEBUG_C        /* TLS debug messages: no mbedtls_ssl_conf_dbg callback is set, so they never print */
#define MBEDTLS_NO_PLATFORM_ENTROPY   /* no /dev/urandom on the CIC */
#define MBEDTLS_ENTROPY_HARDWARE_ALT  /* src/cic/cic_entropy.c */
