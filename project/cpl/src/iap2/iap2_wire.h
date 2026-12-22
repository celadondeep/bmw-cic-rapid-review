/*
 * iAP2 control session message ("CSM") codec: the 0x4040 frame, its typed
 * parameters and nested parameter groups. Ports DiPlay's iap2/wire and
 * iap2/body packages.
 *
 *   frame      = 0x40 0x40 | u16 total length | u16 message id | parameters
 *   parameter  = u16 total length | u16 parameter id | payload
 *
 * All integers are big-endian and both lengths include their own header. A
 * group is a parameter whose payload is itself a parameter list. Frames travel
 * as the payload of control-session link packets (see iap2_link.h) and may be
 * split across several of them.
 */
#ifndef IAP2_WIRE_H
#define IAP2_WIRE_H

#include <stddef.h>
#include <stdint.h>

#define IAP2_CSM_START 0x4040
#define IAP2_CSM_HEADER_BYTES 6
#define IAP2_CSM_MAX_FRAME_BYTES 65535
#define IAP2_CSM_MAX_BODY_BYTES 65529
#define IAP2_PARAM_HEADER_BYTES 4

/* Growable byte buffer used to build parameter lists. A failed allocation or
 * an oversized parameter latches `failed`; later calls become no-ops, so a
 * builder only needs one check at the end. */
struct iap2_buf {
    uint8_t *data;
    size_t len;
    size_t cap;
    int failed;
};

void iap2_buf_init(struct iap2_buf *b);
void iap2_buf_free(struct iap2_buf *b);
void iap2_buf_append(struct iap2_buf *b, const void *data, size_t len);

/* Each appends one parameter in call order (DiPlay never sorts them). */
void iap2_put_void(struct iap2_buf *b, uint16_t id);
void iap2_put_u8(struct iap2_buf *b, uint16_t id, uint8_t value);
void iap2_put_u16(struct iap2_buf *b, uint16_t id, uint16_t value);
void iap2_put_u32(struct iap2_buf *b, uint16_t id, uint32_t value);
void iap2_put_bytes(struct iap2_buf *b, uint16_t id, const uint8_t *data, size_t len);
/* UTF-8 text followed by one NUL. */
void iap2_put_string(struct iap2_buf *b, uint16_t id, const char *text);
/* Array of big-endian u16, no count prefix. */
void iap2_put_u16_list(struct iap2_buf *b, uint16_t id, const uint16_t *values, size_t count);
/* Opens a group parameter; the returned mark goes to iap2_group_end, which
 * patches the length once the children are appended. Groups nest. */
size_t iap2_group_begin(struct iap2_buf *b, uint16_t id);
void iap2_group_end(struct iap2_buf *b, size_t mark);

/* One decoded parameter. `data` points into the body it was parsed from. */
struct iap2_param {
    uint16_t id;
    const uint8_t *data;
    size_t len;
};

/* Walks a parameter list. Start with *offset = 0. Returns 1 and fills `out`,
 * 0 at the end, -1 if the list is malformed (truncated header, length < 4 or
 * past the end), matching Iap2ParameterList.parse. */
int iap2_param_next(const uint8_t *body, size_t len, size_t *offset, struct iap2_param *out);
/* Returns 0 if the whole list is well formed, else -1. */
int iap2_params_validate(const uint8_t *body, size_t len);
/* First parameter with this id: 1 found, 0 absent, -1 malformed list. */
int iap2_param_find(const uint8_t *body, size_t len, uint16_t id, struct iap2_param *out);
/* Typed reads of a found parameter. Return 0, or -1 on a size mismatch. */
int iap2_param_u8(const struct iap2_param *p, uint8_t *value);
int iap2_param_u16(const struct iap2_param *p, uint16_t *value);
/* Copies a NUL-terminated string parameter. -1 if it lacks the terminator or
 * does not fit. */
int iap2_param_string(const struct iap2_param *p, char *out, size_t out_size);

/* Encodes a complete frame into a malloc'd buffer. NULL if the body exceeds
 * 65529 bytes or on allocation failure. */
uint8_t *iap2_frame_encode(uint16_t message_id, const uint8_t *body, size_t body_len,
                           size_t *frame_len);

/* Reassembles frames from control-session payload chunks. Resynchronises on
 * 0x4040 one byte at a time and drops frames whose length field is below 6,
 * as Iap2CsmFramer does. */
struct iap2_deframer {
    uint8_t *bytes; /* IAP2_CSM_MAX_FRAME_BYTES, allocated on first use */
    size_t head;
    size_t tail;
};

typedef void (*iap2_frame_cb)(void *user, uint16_t message_id, const uint8_t *body, size_t len);

void iap2_deframer_init(struct iap2_deframer *d);
void iap2_deframer_free(struct iap2_deframer *d);
/* Feeds a chunk and calls cb for every completed frame. Returns 0, or -1 on
 * allocation failure. */
int iap2_deframer_feed(struct iap2_deframer *d, const uint8_t *chunk, size_t len, iap2_frame_cb cb,
                       void *user);

/* Short name for a message id, for logs. Never NULL. */
const char *iap2_message_name(uint16_t message_id);

#endif
