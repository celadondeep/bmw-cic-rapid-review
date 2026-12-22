/*
 * The only place the AirPlay code touches the socket API (lwIP's,
 * ap_net_lwip.c). Every blocking call takes a timeout so
 * that threads can notice shutdown without relying on close() waking them.
 */
#ifndef AP_NET_H
#define AP_NET_H

#include <stddef.h>
#include <stdint.h>

/* An opaque peer address (IPv4 or IPv6 with port). */
struct ap_addr {
    uint8_t storage[128];
    uint32_t len;
};

/* Result codes shared by the calls below. */
#define AP_NET_TIMEOUT 0
#define AP_NET_CLOSED (-1)

/* Binds and listens. address NULL means the dual-stack wildcard ("::", falling
 * back to 0.0.0.0), which is what DiPlay binds; port 0 picks a free port.
 * Returns the socket or -1, and the bound port through bound_port. */
int ap_net_tcp_listen(const char *address, int port, int *bound_port);
int ap_net_udp_open(const char *address, int *bound_port);
/* Opens a connection to addr (16 bytes, or 4 for IPv4; network order). Returns the socket, or -1 also when it is
 * not open after timeout_ms. */
int ap_net_tcp_connect(const uint8_t *addr, int is_v6, int port, int timeout_ms);
#define AP_NET_ACCEPT_TIMEOUT (-2)
/* Returns the connection, -1 on error, or AP_NET_ACCEPT_TIMEOUT. */
int ap_net_accept(int fd, int timeout_ms, struct ap_addr *peer);

/* Receives up to len bytes: > 0 bytes read, AP_NET_TIMEOUT, or AP_NET_CLOSED on
 * EOF or error. */
int ap_net_recv(int fd, void *buf, size_t len, int timeout_ms);
int ap_net_recvfrom(int fd, void *buf, size_t len, int timeout_ms, struct ap_addr *from);
/* Sends everything. Returns 0 or -1. */
int ap_net_send_all(int fd, const void *buf, size_t len);
int ap_net_sendto(int fd, const void *buf, size_t len, const struct ap_addr *to);

/* Unblocks a peer and any reader; the descriptor stays valid until closed. */
void ap_net_shutdown(int fd);
void ap_net_close(int fd);

/* TCP_NODELAY plus the keep-alive probing DiPlay's TcpLiveness configures
 * (idle 10 s, interval 3 s, 3 probes, 20 s user timeout). */
void ap_net_tcp_tune(int fd);
/* Receive buffer for bursty UDP audio. */
void ap_net_set_rcvbuf(int fd, int bytes);

void ap_addr_set_port(struct ap_addr *addr, int port);

#endif
