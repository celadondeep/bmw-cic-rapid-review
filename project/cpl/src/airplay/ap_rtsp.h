/*
 * RTSP/HTTP-style message parsing and serialising, mirroring DiPlay's
 * RtspMessage. The same parser handles requests from the phone and, on the
 * event connection, its responses to our own requests (their "method" then
 * starts with "RTSP/" or "HTTP/").
 */
#ifndef AP_RTSP_H
#define AP_RTSP_H

#include <stddef.h>
#include <stdint.h>

#include "ap_crypto.h"

#define AP_RTSP_MAX_HEADERS 24

struct ap_rtsp_msg {
    char method[32];
    char path[256];
    char protocol[16];
    /* Header names are lower-cased; names and values are trimmed. */
    struct {
        char name[40];
        char value[160];
    } headers[AP_RTSP_MAX_HEADERS];
    int nheaders;
    const uint8_t *body; /* points into the buffer passed to the parser */
    size_t body_len;
};

/* Parses one message from the start of buf. Returns the number of bytes it
 * occupies, or 0 if the message is not complete yet. */
size_t ap_rtsp_parse(const uint8_t *buf, size_t len, struct ap_rtsp_msg *msg);
const char *ap_rtsp_header(const struct ap_rtsp_msg *msg, const char *lower_name);
/* The path for the log, without the "rtsp://<address>" in front. */
const char *ap_rtsp_log_path(const struct ap_rtsp_msg *msg);

/* Appends a response: status line in the request's protocol, the optional
 * Content-Type, the request's CSeq, Content-Length, and the body. */
int ap_rtsp_response(struct ap_buf *out, const struct ap_rtsp_msg *request, int status,
                     const char *content_type, const uint8_t *body, size_t body_len);

#endif
