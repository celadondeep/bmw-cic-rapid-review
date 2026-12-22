/*
 * usbmux, the device side of what usbmuxd does: TCP-like connections to the
 * iPhone's services (lockdown on port 62078, then the ones lockdown starts),
 * carried over the usbmux bulk endpoints. Written from the protocol as
 * usbmuxd's src/device.c implements it:
 *
 *   header v1 (8 bytes):  u32 protocol, u32 length (whole packet), big-endian
 *   header v2 (16 bytes): + u32 magic 0xfeedface, u16 tx_seq, u16 rx_seq
 *   protocol 0 version {u32 major, u32 minor, u32 0}, sent with a v1 header;
 *            1 control (device messages: 3 error, 5 warning, 7 info + text);
 *            2 setup (v2: one byte 0x07 after the version exchange);
 *            6 TCP: a 20-byte BSD tcphdr (ports, seq, ack, data offset 5,
 *              flags SYN 0x02 / RST 0x04 / ACK 0x10, window >> 8), payload.
 * No checksums, no retransmission: USB is reliable. Sequence numbers start at
 * 0 on both sides.
 */
#ifndef USBMUX_H
#define USBMUX_H

#include <stdint.h>

#include "cp_stream.h"
#include "cp_usb.h"

#define USBMUX_LOCKDOWN_PORT 62078

struct usbmux;

/* Exchanges versions with the phone and starts the reader thread. Does not
 * own usb. Returns NULL (logged) if the phone does not answer in timeout_ms. */
struct usbmux *usbmux_start(struct cp_usb *usb, int timeout_ms);
/* Connects to a service port on the phone. Returns a stream, or NULL if the
 * phone refused or did not answer. The stream's close() resets the
 * connection; its memory stays with the mux until usbmux_stop. */
struct cp_stream *usbmux_connect(struct usbmux *m, uint16_t port, int timeout_ms);
/* Waits up to timeout_ms (negative: forever) until a read on the stream
 * would not block. Returns 1 if readable (data, or closed), 0 on timeout. */
int usbmux_wait_readable(struct cp_stream *s, int timeout_ms);
/* 1 while the phone is answering (the reader has not seen it go). */
int usbmux_alive(const struct usbmux *m);
/* Resets every connection, joins the reader and frees the mux and its
 * streams. Call once no other thread uses any of them. */
void usbmux_stop(struct usbmux *m);

#endif
