/*
 * Generic raw-Ethernet lwIP network interface for the wireless SoftAP
 * (dual-stack IPv4 + IPv6 link-local, with batched RX delivery and TCP ACKs
 * flushed when the receiver says the phone has gone quiet).
 */
#ifndef CP_NET_ETH_H
#define CP_NET_ETH_H

#include <stddef.h>
#include <stdint.h>

struct netif;
struct cp_net_eth;

/* Called by lwIP linkoutput (under the core lock, so implementations should
 * queue to a writer thread rather than blocking on USB I/O). Returns 0 on OK. */
typedef int (*cp_net_eth_tx_fn)(void *user, const uint8_t *frame, size_t len);

struct cp_net_eth_cfg {
    uint8_t mac[6];
    uint8_t ipv4[4];    /* e.g. {192, 168, 50, 1} */
    uint8_t netmask[4]; /* e.g. {255, 255, 255, 0} */
    uint16_t mtu;       /* 0 -> 1500 */
    cp_net_eth_tx_fn tx;
    void *tx_user;
};

struct cp_net_eth *cp_net_eth_start(const struct cp_net_eth_cfg *cfg);
void cp_net_eth_stop(struct cp_net_eth *e);

/* Hands one received 802.3 Ethernet frame (without FCS) into lwIP.
 * Safe to call from the Wi-Fi RX thread; acquires the lwIP core lock. */
void cp_net_eth_rx(struct cp_net_eth *e, const uint8_t *frame, size_t len);

/* Batched RX: copies frames into pool pbufs, then delivers the whole batch under one core lock. */
void cp_net_eth_rx_batch(struct cp_net_eth *e, const uint8_t *const *frames, const size_t *lens,
                         size_t count);

/* TCP ACKs. lwIP acknowledges every second data segment at once and only marks the other one (TF_ACK_DELAY), for its
 * 250 ms timer. The receiver calls cp_net_eth_flush_acks() once the phone has gone quiet, so a burst of segments costs
 * about one ACK per two, and the last one is not left for the timer. Neither rx call flushes.
 * cp_net_eth_acks_held: TCP data has come in since the last flush (an ACK may be marked but not sent).
 * cp_net_eth_flush_acks: sends every marked ACK now (takes the core lock); nothing if none can be held. Both from
 * the thread that calls the rx functions. */
int cp_net_eth_acks_held(const struct cp_net_eth *e);
void cp_net_eth_flush_acks(struct cp_net_eth *e);

/* What went through the netif. The TCP ones come from the headers of the frames themselves (per connection, the next
 * sequence number expected), not from lwIP: nothing changes in lwIP or on the wired netif. */
struct cp_net_eth_counters {
    unsigned long rx_frames, rx_dropped, tx_frames, tx_failed;
    unsigned long rx_tcp;        /* TCP segments with data (or SYN/FIN) from the phone */
    unsigned long rx_tcp_ahead;  /* of those, starting past the next byte expected: one before it is missing */
    unsigned long rx_tcp_behind; /* of those, starting before it: the phone sent it again (a gap filled, or a duplicate) */
    unsigned long tx_tcp;        /* TCP segments with data (or SYN/FIN) to the phone */
    unsigned long tx_tcp_again;  /* of those, starting before the highest byte sent: our retransmissions */
};
void cp_net_eth_counters(const struct cp_net_eth *e, struct cp_net_eth_counters *out);

struct netif *cp_net_eth_netif(struct cp_net_eth *e);
void cp_net_eth_ipv6(const struct cp_net_eth *e, uint8_t out[16]);
const char *cp_net_eth_ipv6_text(const struct cp_net_eth *e);
const char *cp_net_eth_ipv4_text(const struct cp_net_eth *e);

#endif
