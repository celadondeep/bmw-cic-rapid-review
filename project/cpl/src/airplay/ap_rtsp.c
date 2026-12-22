#include "ap_rtsp.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cp_mem.h"

/* Copies [start, end) into dst, trimmed, truncating to fit. */
static void copy_trimmed(char *dst, size_t dst_len, const char *start, const char *end, int lower)
{
    while (start < end && isspace((unsigned char)*start))
        start++;
    while (end > start && isspace((unsigned char)end[-1]))
        end--;
    size_t n = (size_t)(end - start);
    if (n >= dst_len)
        n = dst_len - 1;
    for (size_t i = 0; i < n; i++)
        dst[i] = lower ? (char)tolower((unsigned char)start[i]) : start[i];
    dst[n] = 0;
}

const char *ap_rtsp_log_path(const struct ap_rtsp_msg *msg)
{
    const char *host = strstr(msg->path, "://");
    const char *path = host ? strchr(host + 3, '/') : msg->path;
    return path ? path : "/";
}

const char *ap_rtsp_header(const struct ap_rtsp_msg *msg, const char *lower_name)
{
    /* Like the HashMap in RtspMessage, a repeated header keeps its last value. */
    for (int i = msg->nheaders - 1; i >= 0; i--)
        if (strcmp(msg->headers[i].name, lower_name) == 0)
            return msg->headers[i].value;
    return NULL;
}

size_t ap_rtsp_parse(const uint8_t *buf, size_t len, struct ap_rtsp_msg *msg)
{
    const char *text = (const char *)buf;
    const char *end = cp_memfind(buf, len, "\r\n\r\n", 4);
    if (!end)
        return 0;
    memset(msg, 0, sizeof(*msg));
    strcpy(msg->protocol, "RTSP/1.0");

    const char *line_end = cp_memfind(text, (size_t)(end - text), "\r\n", 2);
    if (!line_end)
        line_end = end;
    /* "METHOD path protocol": split on the first two spaces only. */
    const char *sp1 = memchr(text, ' ', (size_t)(line_end - text));
    const char *sp2 = sp1 ? memchr(sp1 + 1, ' ', (size_t)(line_end - sp1 - 1)) : NULL;
    copy_trimmed(msg->method, sizeof(msg->method), text, sp1 ? sp1 : line_end, 0);
    if (sp1)
        copy_trimmed(msg->path, sizeof(msg->path), sp1 + 1, sp2 ? sp2 : line_end, 0);
    if (sp2)
        copy_trimmed(msg->protocol, sizeof(msg->protocol), sp2 + 1, line_end, 0);

    const char *p = line_end;
    while (p < end) {
        p += 2;
        const char *next = cp_memfind(p, (size_t)(end - p), "\r\n", 2);
        if (!next)
            next = end;
        const char *colon = memchr(p, ':', (size_t)(next - p));
        if (colon && msg->nheaders < AP_RTSP_MAX_HEADERS) {
            copy_trimmed(msg->headers[msg->nheaders].name, sizeof(msg->headers[0].name), p, colon,
                         1);
            copy_trimmed(msg->headers[msg->nheaders].value, sizeof(msg->headers[0].value),
                         colon + 1, next, 0);
            msg->nheaders++;
        }
        p = next;
    }

    size_t header_len = (size_t)(end - text) + 4;
    const char *cl = ap_rtsp_header(msg, "content-length");
    long body_len = cl ? strtol(cl, NULL, 10) : 0;
    if (body_len < 0)
        body_len = 0;
    if (header_len + (size_t)body_len > len)
        return 0;
    msg->body = buf + header_len;
    msg->body_len = (size_t)body_len;
    return header_len + (size_t)body_len;
}

static const char *status_text(int status)
{
    switch (status) {
    case 400:
        return "Bad Request";
    case 404:
        return "Not Found";
    case 500:
        return "Internal Server Error";
    default:
        return "OK";
    }
}

int ap_rtsp_response(struct ap_buf *out, const struct ap_rtsp_msg *request, int status,
                     const char *content_type, const uint8_t *body, size_t body_len)
{
    char head[512];
    int n = snprintf(head, sizeof(head), "%s %d %s\r\n", request->protocol, status,
                     status_text(status));
    if (content_type)
        n += snprintf(head + n, sizeof(head) - (size_t)n, "Content-Type: %s\r\n", content_type);
    const char *cseq = ap_rtsp_header(request, "cseq");
    if (cseq)
        n += snprintf(head + n, sizeof(head) - (size_t)n, "CSeq: %s\r\n", cseq);
    n += snprintf(head + n, sizeof(head) - (size_t)n, "Content-Length: %zu\r\n\r\n", body_len);
    if (ap_buf_append(out, head, (size_t)n) != 0 || ap_buf_append(out, body, body_len) != 0)
        return -1;
    return 0;
}
