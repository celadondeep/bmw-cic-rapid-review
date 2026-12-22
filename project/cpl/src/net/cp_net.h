/*
 * A user-space network to the iPhone over its CDC NCM function: NTB16 framing
 * on the NCM bulk pipes (struct cp_usb_ncm) and an lwIP IPv6 interface with a
 * link-local address, so AirPlay can run where the OS has no NCM driver or no
 * IPv6 (the CIC: QNX 6.3 for SH ships neither). The AirPlay code reaches it
 * through src/airplay/ap_net_lwip.c.
 *
 * What DiPlay does on Android (NcmUsbBridge): it moves the NTB16 frames itself.
 */
#ifndef CP_NET_H
#define CP_NET_H

#include <stddef.h>

#include "wired/cp_usb.h"

struct cp_net;

/* Starts lwIP and its tcpip thread, once per process; later calls return at
 * once. ap_net_lwip.c calls it before its first socket, because AirPlay
 * listens on [::] before the phone is open; cp_net_start calls it too.
 * Returns 0, or -1 (logged). */
int cp_net_init(void);

/* Starts lwIP (once per process), the NCM link on ncm and an IPv6 interface
 * whose link-local address is fe80::/64 + the EUI-64 of a MAC made for this
 * accessory (not the phone's). Writes that address, without %scope, to
 * address. Does not own ncm. Returns NULL (logged) on failure. */
struct cp_net *cp_net_start(struct cp_usb_ncm *ncm, char *address, size_t size);
/* Our MAC on the link, "aa:bb:cc:dd:ee:ff". */
const char *cp_net_mac(const struct cp_net *n);
/* Takes the interface down and stops the NCM reader. Sockets on it fail.
 * Call before ncm->free. */
void cp_net_stop(struct cp_net *n);

/* How TCP data is acknowledged: once lwIP has handled all frames of one bulk IN transfer (in the NCM reader, under
 * the core lock), one ACK for everything not yet acknowledged, instead of lwIP's fast timer; no ACK within the
 * transfer. No segment waits for the timer. Duplicate ACKs (a segment out of order), a FIN's ACK and window updates
 * are not held.
 * lwipopts.h's LWIP_HOOK_TCP_INPACKET_PCB, for a segment with data on an ESTABLISHED pcb, before lwIP handles it:
 * clears TF_ACK_DELAY so that lwIP's tcp_ack() only marks the ACK, for frames the NCM reader hands in (its flush
 * follows); segments from any other netif keep lwIP's own rule. */
struct tcp_pcb;
void cp_net_ack_hook(struct tcp_pcb *pcb);

#endif
