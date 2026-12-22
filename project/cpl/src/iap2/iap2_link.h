/*
 * iAP2 link layer as a pure state machine: bytes in, bytes out, no I/O and no
 * clock of its own. Ports DiPlay's transport/Iap2LinkEngine line for line; the
 * thread that drives it is in iap2_channel.c.
 *
 * Wire format of one link packet:
 *
 *   FF 5A | u16 length | control | seq | ack | session id | header checksum
 *         | payload ... | payload checksum          (only if length > 9)
 *
 * `length` covers the whole packet. Each checksum makes the bytes it covers
 * sum to zero mod 256 (the header checksum covers the first 8 bytes, the
 * payload checksum the payload). Control bits: 0x80 SYN, 0x40 ACK, 0x20 EAK,
 * 0x10 RST. A data packet is control 0x40 with a payload.
 *
 * Bring-up: both sides first send the 6-byte marker FF 55 02 00 EE 10. Then
 * the accessory sends SYN carrying its link parameters, the phone answers
 * SYN+ACK with the parameters to use, and the accessory ACKs.
 */
#ifndef IAP2_LINK_H
#define IAP2_LINK_H

#include <stddef.h>
#include <stdint.h>

#define IAP2_LINK_HEADER_BYTES 9
#define IAP2_LINK_MAX_PACKET_BYTES 65535
/* Largest session payload: 65535 minus header and payload checksum. */
#define IAP2_LINK_MAX_PAYLOAD_BYTES 65525

#define IAP2_CTL_SYN 0x80
#define IAP2_CTL_ACK 0x40
#define IAP2_CTL_EAK 0x20
#define IAP2_CTL_RST 0x10

/* Session ids DiPlay declares in its SYN (id, type, version). */
#define IAP2_SESSION_CONTROL 10       /* type 0 */
#define IAP2_SESSION_EA 11            /* type 2, version 1 */
#define IAP2_SESSION_FILE_TRANSFER 12 /* type 1, version 2 */

#define IAP2_LINK_INITIAL_SEQUENCE 99
#define IAP2_LINK_MAX_SESSIONS 8

extern const uint8_t IAP2_LINK_MARKER[6];

/* Iap2LinkConfig. Use one of the two presets below. */
struct iap2_link_config {
    int max_outgoing;             /* window we advertise */
    int max_outgoing_delta;       /* ack this many packets before the peer's window fills */
    int ack_timeout_ms;           /* cumulative-ack timeout we advertise */
    int zero_ack;                 /* advertise 0 retransmissions/acks: lossless transport */
    int control_session_version;
    int max_queued_packets;       /* outbound packets waiting for window space */
    int max_out_of_order_packets;
    size_t max_pending_output_bytes;
    int max_pending_events;
};

/* Bluetooth RFCOMM: window 4, acks and retransmission on, control session v2. */
extern const struct iap2_link_config IAP2_LINK_CONFIG_WIRELESS;
/* USB and the AirPlay iAP tunnel: window 4, zero-ack, control session v2. */
extern const struct iap2_link_config IAP2_LINK_CONFIG_WIRED;

struct iap2_session_descriptor {
    uint8_t id, type, version;
};

/* The SYN payload: 01 | maxOutgoing | u16 maxLength | u16 retransmit timeout
 * | u16 ack timeout | maxRetransmissions | maxAcks | 3 bytes per session. */
struct iap2_sync_payload {
    int max_outgoing;
    int max_length;
    int retransmission_timeout_ms;
    int ack_timeout_ms;
    int max_retransmissions;
    int max_acks;
    struct iap2_session_descriptor sessions[IAP2_LINK_MAX_SESSIONS];
    int session_count;
};

size_t iap2_sync_encode(const struct iap2_sync_payload *sync, uint8_t *out, size_t out_size);
/* Returns 0, or -1 if shorter than 10 bytes or the version byte is not 1. */
int iap2_sync_decode(const uint8_t *bytes, size_t len, struct iap2_sync_payload *sync);

enum iap2_link_state {
    IAP2_LINK_IDLE,
    IAP2_LINK_DETECTING,   /* marker sent, waiting for the peer's marker */
    IAP2_LINK_NEGOTIATING, /* SYN sent (and resent every 500 ms) */
    IAP2_LINK_NORMAL,
    IAP2_LINK_DEAD,
};

enum iap2_link_event_type {
    IAP2_EVENT_NONE,
    IAP2_EVENT_WRITABLE, /* value: 1 link ready / window open, 0 window full */
    IAP2_EVENT_SESSION,  /* in-order payload for session_id */
    IAP2_EVENT_DEAD,     /* reason, or NULL for a plain end of stream */
};

struct iap2_link_event {
    enum iap2_link_event_type type;
    int value;
    int session_id;
    uint8_t *bytes; /* owned by the receiver of the event: free() it */
    size_t len;
    const char *reason;
};

struct iap2_link_engine;

struct iap2_link_engine *iap2_link_engine_new(const struct iap2_link_config *config);
void iap2_link_engine_free(struct iap2_link_engine *e);

/* Sends the marker. With `initiator` the SYN follows immediately (USB,
 * tunnel); without it the engine waits for the peer's marker first (Bluetooth). */
void iap2_link_start(struct iap2_link_engine *e, int initiator, int64_t now_ms);
void iap2_link_feed(struct iap2_link_engine *e, const uint8_t *bytes, size_t len, int64_t now_ms);
void iap2_link_feed_eof(struct iap2_link_engine *e);
/* Runs every timer that is due: marker and SYN resend, delayed ack, retransmit. */
void iap2_link_advance_time(struct iap2_link_engine *e, int64_t now_ms);
/* Earliest timer, or INT64_MAX when none is armed. */
int64_t iap2_link_next_deadline(const struct iap2_link_engine *e);
/* Queues a session payload. Returns -1 if it cannot be sent at all (too large
 * for the peer's negotiated maxLength); otherwise 0. */
int iap2_link_send(struct iap2_link_engine *e, int session_id, const uint8_t *bytes, size_t len,
                   int64_t now_ms);

/* Bytes to write to the transport. The pointer is valid until the next call
 * into the engine; taking them empties the buffer. */
const uint8_t *iap2_link_take_output(struct iap2_link_engine *e, size_t *len);
/* Next event in order. Returns 0 when the queue is empty. */
int iap2_link_poll_event(struct iap2_link_engine *e, struct iap2_link_event *event);

enum iap2_link_state iap2_link_state(const struct iap2_link_engine *e);
int iap2_link_writable(const struct iap2_link_engine *e);
/* The peer's SYN parameters; our own until one is received. */
const struct iap2_sync_payload *iap2_link_peer_sync(const struct iap2_link_engine *e);

/* Optional packet log: one short line per link packet sent or received
 * ("tx ctl=40 seq=100 ack=7 session=10 len=120"), plus dropped input. */
typedef void (*iap2_link_trace_cb)(void *user, const char *line);
void iap2_link_set_trace(struct iap2_link_engine *e, iap2_link_trace_cb cb, void *user);

uint8_t iap2_link_checksum(const uint8_t *bytes, size_t len);

#endif
