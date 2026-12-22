/*
 * TLS client over a usbmux connection, as lockdown asks for it
 * (EnableSessionSSL, EnableServiceSSL): the pair record's root certificate
 * and key are the client's (as libimobiledevice does), the phone's
 * certificate is not checked. TLS 1.2.
 *
 * The result is a cp_stream that one thread may read while others write: an
 * mbed TLS context is not safe for that, so reads are non-blocking under a
 * lock and wait with usbmux_wait_readable outside it.
 */
#ifndef TLS_STREAM_H
#define TLS_STREAM_H

#include <stddef.h>

#include "cp_stream.h"

/* Handshakes over `mux` (a usbmux_connect stream, not owned: close the TLS
 * stream first, then nothing else reads mux). cert/key are PEM. Returns NULL
 * (logged) on failure. */
struct cp_stream *tls_stream_start(struct cp_stream *mux, const char *cert_pem, size_t cert_len,
                                   const char *key_pem, size_t key_len, int timeout_ms);
/* Frees a stream from tls_stream_start once no thread uses it. */
void tls_stream_free(struct cp_stream *s);

#endif
