#include "iap2_wire.h"

#include <stdlib.h>
#include <string.h>

void iap2_buf_init(struct iap2_buf *b)
{
    memset(b, 0, sizeof(*b));
}

void iap2_buf_free(struct iap2_buf *b)
{
    free(b->data);
    memset(b, 0, sizeof(*b));
}

static uint8_t *buf_reserve(struct iap2_buf *b, size_t extra)
{
    if (b->failed)
        return NULL;
    if (b->len + extra > b->cap) {
        size_t cap = b->cap ? b->cap * 2 : 128;
        while (cap < b->len + extra)
            cap *= 2;
        uint8_t *grown = realloc(b->data, cap);
        if (!grown) {
            b->failed = 1;
            return NULL;
        }
        b->data = grown;
        b->cap = cap;
    }
    uint8_t *at = b->data + b->len;
    b->len += extra;
    return at;
}

void iap2_buf_append(struct iap2_buf *b, const void *data, size_t len)
{
    uint8_t *at = buf_reserve(b, len);
    if (at && len)
        memcpy(at, data, len);
}

static void wr16(uint8_t *p, unsigned value)
{
    p[0] = (uint8_t)(value >> 8);
    p[1] = (uint8_t)value;
}

static unsigned rd16(const uint8_t *p)
{
    return ((unsigned)p[0] << 8) | p[1];
}

/* Writes a parameter header and returns where its payload goes. */
static uint8_t *put_param(struct iap2_buf *b, uint16_t id, size_t payload_len)
{
    if (payload_len > IAP2_CSM_MAX_FRAME_BYTES - IAP2_PARAM_HEADER_BYTES) {
        b->failed = 1;
        return NULL;
    }
    uint8_t *at = buf_reserve(b, IAP2_PARAM_HEADER_BYTES + payload_len);
    if (!at)
        return NULL;
    wr16(at, (unsigned)(IAP2_PARAM_HEADER_BYTES + payload_len));
    wr16(at + 2, id);
    return at + IAP2_PARAM_HEADER_BYTES;
}

void iap2_put_void(struct iap2_buf *b, uint16_t id)
{
    put_param(b, id, 0);
}

void iap2_put_u8(struct iap2_buf *b, uint16_t id, uint8_t value)
{
    uint8_t *p = put_param(b, id, 1);
    if (p)
        p[0] = value;
}

void iap2_put_u16(struct iap2_buf *b, uint16_t id, uint16_t value)
{
    uint8_t *p = put_param(b, id, 2);
    if (p)
        wr16(p, value);
}

void iap2_put_u32(struct iap2_buf *b, uint16_t id, uint32_t value)
{
    uint8_t *p = put_param(b, id, 4);
    if (p) {
        wr16(p, value >> 16);
        wr16(p + 2, value & 0xFFFF);
    }
}

void iap2_put_bytes(struct iap2_buf *b, uint16_t id, const uint8_t *data, size_t len)
{
    uint8_t *p = put_param(b, id, len);
    if (p && len)
        memcpy(p, data, len);
}

void iap2_put_string(struct iap2_buf *b, uint16_t id, const char *text)
{
    size_t len = strlen(text) + 1;
    uint8_t *p = put_param(b, id, len);
    if (p)
        memcpy(p, text, len);
}

void iap2_put_u16_list(struct iap2_buf *b, uint16_t id, const uint16_t *values, size_t count)
{
    uint8_t *p = put_param(b, id, count * 2);
    for (size_t i = 0; p && i < count; i++)
        wr16(p + i * 2, values[i]);
}

size_t iap2_group_begin(struct iap2_buf *b, uint16_t id)
{
    size_t mark = b->len;
    put_param(b, id, 0);
    return mark;
}

void iap2_group_end(struct iap2_buf *b, size_t mark)
{
    if (b->failed)
        return;
    size_t total = b->len - mark;
    if (total > IAP2_CSM_MAX_FRAME_BYTES) {
        b->failed = 1;
        return;
    }
    wr16(b->data + mark, (unsigned)total);
}

int iap2_param_next(const uint8_t *body, size_t len, size_t *offset, struct iap2_param *out)
{
    size_t at = *offset;
    if (at >= len)
        return 0;
    if (len - at < IAP2_PARAM_HEADER_BYTES)
        return -1;
    size_t total = rd16(body + at);
    if (total < IAP2_PARAM_HEADER_BYTES || total > len - at)
        return -1;
    out->id = (uint16_t)rd16(body + at + 2);
    out->data = body + at + IAP2_PARAM_HEADER_BYTES;
    out->len = total - IAP2_PARAM_HEADER_BYTES;
    *offset = at + total;
    return 1;
}

int iap2_params_validate(const uint8_t *body, size_t len)
{
    size_t offset = 0;
    struct iap2_param p;
    int rc;
    while ((rc = iap2_param_next(body, len, &offset, &p)) == 1)
        ;
    return rc;
}

int iap2_param_find(const uint8_t *body, size_t len, uint16_t id, struct iap2_param *out)
{
    /* Validate first: Java parses the whole list before looking anything up,
     * so a malformed tail fails the lookup even if the id comes earlier. */
    if (iap2_params_validate(body, len) != 0)
        return -1;
    size_t offset = 0;
    struct iap2_param p;
    while (iap2_param_next(body, len, &offset, &p) == 1) {
        if (p.id == id) {
            *out = p;
            return 1;
        }
    }
    return 0;
}

int iap2_param_u8(const struct iap2_param *p, uint8_t *value)
{
    if (p->len != 1)
        return -1;
    *value = p->data[0];
    return 0;
}

int iap2_param_u16(const struct iap2_param *p, uint16_t *value)
{
    if (p->len != 2)
        return -1;
    *value = (uint16_t)rd16(p->data);
    return 0;
}

int iap2_param_string(const struct iap2_param *p, char *out, size_t out_size)
{
    if (p->len == 0 || p->data[p->len - 1] != 0 || p->len > out_size)
        return -1;
    memcpy(out, p->data, p->len);
    return 0;
}

uint8_t *iap2_frame_encode(uint16_t message_id, const uint8_t *body, size_t body_len,
                           size_t *frame_len)
{
    if (body_len > IAP2_CSM_MAX_BODY_BYTES)
        return NULL;
    size_t total = IAP2_CSM_HEADER_BYTES + body_len;
    uint8_t *frame = malloc(total);
    if (!frame)
        return NULL;
    wr16(frame, IAP2_CSM_START);
    wr16(frame + 2, (unsigned)total);
    wr16(frame + 4, message_id);
    if (body_len)
        memcpy(frame + IAP2_CSM_HEADER_BYTES, body, body_len);
    *frame_len = total;
    return frame;
}

void iap2_deframer_init(struct iap2_deframer *d)
{
    memset(d, 0, sizeof(*d));
}

void iap2_deframer_free(struct iap2_deframer *d)
{
    free(d->bytes);
    memset(d, 0, sizeof(*d));
}

static void deframer_discard(struct iap2_deframer *d, size_t count)
{
    d->head += count;
    if (d->head == d->tail)
        d->head = d->tail = 0;
}

static void deframer_drain(struct iap2_deframer *d, iap2_frame_cb cb, void *user)
{
    for (;;) {
        size_t size = d->tail - d->head;
        const uint8_t *p = d->bytes + d->head;
        if (size >= 2 && !(p[0] == 0x40 && p[1] == 0x40)) {
            deframer_discard(d, 1);
            continue;
        }
        if (size < IAP2_CSM_HEADER_BYTES)
            return;
        size_t total = rd16(p + 2);
        if (total < IAP2_CSM_HEADER_BYTES) {
            deframer_discard(d, 1);
            continue;
        }
        if (size < total)
            return;
        cb(user, (uint16_t)rd16(p + 4), p + IAP2_CSM_HEADER_BYTES, total - IAP2_CSM_HEADER_BYTES);
        deframer_discard(d, total);
    }
}

int iap2_deframer_feed(struct iap2_deframer *d, const uint8_t *chunk, size_t len, iap2_frame_cb cb,
                       void *user)
{
    if (len == 0)
        return 0;
    if (!d->bytes) {
        d->bytes = malloc(IAP2_CSM_MAX_FRAME_BYTES);
        if (!d->bytes)
            return -1;
    }
    size_t fed = 0;
    while (fed < len) {
        deframer_drain(d, cb, user);
        if (d->head > 0) {
            memmove(d->bytes, d->bytes + d->head, d->tail - d->head);
            d->tail -= d->head;
            d->head = 0;
        }
        /* After a drain the buffer holds less than one maximum frame, so
         * there is always room to make progress. */
        size_t room = IAP2_CSM_MAX_FRAME_BYTES - d->tail;
        size_t take = len - fed < room ? len - fed : room;
        memcpy(d->bytes + d->tail, chunk + fed, take);
        d->tail += take;
        fed += take;
    }
    deframer_drain(d, cb, user);
    return 0;
}

const char *iap2_message_name(uint16_t message_id)
{
    switch (message_id) {
    case 0x1D00: return "start-identification";
    case 0x1D01: return "identification-information";
    case 0x1D02: return "identification-accepted";
    case 0x1D03: return "identification-rejected";
    case 0x4154: return "start-call-state-updates";
    case 0x4155: return "call-state-update";
    case 0x4157: return "start-communications-updates";
    case 0x4158: return "communications-update";
    case 0x4300: return "carplay-availability";
    case 0x4301: return "carplay-start-session";
    case 0x4E09: return "device-information-update";
    case 0x4E0A: return "device-language-update";
    case 0x4E0B: return "device-time-update";
    case 0x4E0C: return "device-uuid-update";
    case 0x4E0D: return "wireless-carplay-update";
    case 0x4E0E: return "device-transport-identifier";
    case 0x5000: return "start-now-playing-updates";
    case 0x5001: return "now-playing-update";
    case 0x5200: return "start-route-guidance-updates";
    case 0x5201: return "route-guidance-update";
    case 0x5202: return "route-guidance-maneuver-update";
    case 0x5702: return "request-wifi-configuration";
    case 0x5703: return "accessory-wifi-configuration";
    case 0xAA00: return "request-certificate";
    case 0xAA01: return "certificate";
    case 0xAA02: return "request-challenge-response";
    case 0xAA03: return "challenge-response";
    case 0xAA04: return "authentication-failed";
    case 0xAA05: return "authentication-succeeded";
    case 0xAE00: return "start-power-updates";
    case 0xAE01: return "power-update";
    case 0xEA00: return "ea-open-session";
    case 0xEA01: return "ea-close-session";
    default: return "";
    }
}
