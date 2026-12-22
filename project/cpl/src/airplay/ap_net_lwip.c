/*
 * ap_net.h on lwIP's sockets (src/net, third_party/lwip), the only socket
 * layer there is:
 *   - Dual-stack (IPv4 + IPv6): wildcard NULL / "::" binds AF_INET6 with
 *     IPV6_V6ONLY=0 so both wired IPv6 link-local (NCM) and wireless IPv4/IPv6
 *     (RTL8821CU SoftAP) clients connect through the same sockets.
 *   - No TCP_USER_TIMEOUT in lwIP; the keep-alive probing is the same.
 *   - lwIP raises no SIGPIPE, so nothing like MSG_NOSIGNAL is needed.
 * Only lwIP's socket header here, never the system's: they define the same
 * structures.
 */
#include "ap_net.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "lwip/sockets.h"

#include "cp_log.h"
#include "net/cp_net.h"

#define TAG "ap-net"

static int bound_port_of(int fd)
{
    struct sockaddr_storage ss;
    socklen_t len = sizeof(ss);
    if (lwip_getsockname(fd, (struct sockaddr *)&ss, &len) != 0)
        return -1;
    if (ss.ss_family == AF_INET)
        return lwip_ntohs(((const struct sockaddr_in *)&ss)->sin_port);
    if (ss.ss_family == AF_INET6)
        return lwip_ntohs(((const struct sockaddr_in6 *)&ss)->sin6_port);
    return -1;
}

static int open_bound(const char *address, int port, int type)
{
    struct sockaddr_storage ss;
    socklen_t slen;
    int family, fd, on = 1, off = 0;
    if (cp_net_init() != 0)
        return -1;
    memset(&ss, 0, sizeof(ss));
    if (address && !strchr(address, ':')) {
        struct sockaddr_in *sa4 = (struct sockaddr_in *)&ss;
        sa4->sin_len = sizeof(*sa4);
        sa4->sin_family = AF_INET;
        sa4->sin_port = lwip_htons((u16_t)port);
        if (strcmp(address, "0.0.0.0") != 0 &&
            lwip_inet_pton(AF_INET, address, &sa4->sin_addr) != 1) {
            LOGE(TAG, "bad IPv4 bind address %s", address);
            return -1;
        }
        family = AF_INET;
        slen = sizeof(*sa4);
    } else {
        struct sockaddr_in6 *sa6 = (struct sockaddr_in6 *)&ss;
        sa6->sin6_len = sizeof(*sa6);
        sa6->sin6_family = AF_INET6;
        sa6->sin6_port = lwip_htons((u16_t)port);
        if (address && strcmp(address, "::") != 0 &&
            lwip_inet_pton(AF_INET6, address, &sa6->sin6_addr) != 1) {
            LOGE(TAG, "bad IPv6 bind address %s", address);
            return -1;
        }
        family = AF_INET6;
        slen = sizeof(*sa6);
    }
    fd = lwip_socket(family, type, 0);
    if (fd < 0) {
        LOGE(TAG, "lwIP has no free socket (errno %d)", errno);
        return -1;
    }
    lwip_setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
    if (family == AF_INET6 && (!address || strcmp(address, "::") == 0))
        lwip_setsockopt(fd, IPPROTO_IPV6, IPV6_V6ONLY, &off, sizeof(off));
    if (lwip_bind(fd, (struct sockaddr *)&ss, slen) != 0 ||
        (type == SOCK_STREAM && lwip_listen(fd, 8) != 0)) {
        lwip_close(fd);
        return -1;
    }
    return fd;
}

static int open_any(const char *address, int port, int type, int *bound_port)
{
    int fd = open_bound(address, port, type);
    if (fd < 0)
        return -1;
    if (bound_port)
        *bound_port = bound_port_of(fd);
    return fd;
}

int ap_net_tcp_listen(const char *address, int port, int *bound_port)
{
    return open_any(address, port, SOCK_STREAM, bound_port);
}

int ap_net_udp_open(const char *address, int *bound_port)
{
    return open_any(address, 0, SOCK_DGRAM, bound_port);
}

/* 1 readable, 0 timeout, -1 error. */
static int wait_readable(int fd, int timeout_ms)
{
    struct pollfd p;
    for (;;) {
        int rc;
        p.fd = fd;
        p.events = POLLIN;
        p.revents = 0;
        rc = lwip_poll(&p, 1, timeout_ms);
        if (rc < 0 && errno == EINTR)
            continue;
        if (rc <= 0)
            return rc;
        return (p.revents & POLLNVAL) ? -1 : 1;
    }
}

int ap_net_tcp_connect(const uint8_t *addr, int is_v6, int port, int timeout_ms)
{
    struct sockaddr_storage ss;
    struct pollfd p;
    socklen_t len;
    int on = 1, off = 0, err = 0, fd;
    memset(&ss, 0, sizeof(ss));
    if (is_v6) {
        struct sockaddr_in6 *sa6 = (struct sockaddr_in6 *)&ss;
        len = sizeof(*sa6);
        sa6->sin6_len = (u8_t)len;
        sa6->sin6_family = AF_INET6;
        sa6->sin6_port = lwip_htons((u16_t)port);
        memcpy(&sa6->sin6_addr, addr, 16);
    } else {
        struct sockaddr_in *sa4 = (struct sockaddr_in *)&ss;
        len = sizeof(*sa4);
        sa4->sin_len = (u8_t)len;
        sa4->sin_family = AF_INET;
        sa4->sin_port = lwip_htons((u16_t)port);
        memcpy(&sa4->sin_addr, addr, 4);
    }
    fd = lwip_socket(is_v6 ? AF_INET6 : AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        LOGE(TAG, "lwIP has no free socket (errno %d)", errno);
        return -1;
    }
    lwip_ioctl(fd, FIONBIO, &on);
    if (lwip_connect(fd, (struct sockaddr *)&ss, len) != 0) {
        if (errno != EINPROGRESS)
            goto fail;
        p.fd = fd;
        p.events = POLLOUT;
        p.revents = 0;
        len = sizeof(err);
        if (lwip_poll(&p, 1, timeout_ms) <= 0 || lwip_getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len) != 0 || err)
            goto fail;
    }
    lwip_ioctl(fd, FIONBIO, &off);
    return fd;
fail:
    lwip_close(fd);
    return -1;
}

static int would_block(int e)
{
    return e == EAGAIN || e == EWOULDBLOCK || e == EINTR;
}

int ap_net_accept(int fd, int timeout_ms, struct ap_addr *peer)
{
    struct sockaddr_storage sa;
    socklen_t len = sizeof(sa);
    int conn, rc = wait_readable(fd, timeout_ms);
    if (rc == 0)
        return AP_NET_ACCEPT_TIMEOUT;
    if (rc < 0)
        return -1;
    conn = lwip_accept(fd, (struct sockaddr *)&sa, &len);
    if (conn < 0)
        return would_block(errno) || errno == ECONNABORTED ? AP_NET_ACCEPT_TIMEOUT : -1;
    if (peer) {
        memset(peer, 0, sizeof(*peer));
        if (len > sizeof(peer->storage))
            len = sizeof(peer->storage);
        memcpy(peer->storage, &sa, len);
        peer->len = len;
    }
    return conn;
}

int ap_net_recv(int fd, void *buf, size_t len, int timeout_ms)
{
    /* Fast path: drain queued pbufs without lwip_poll() select_cb setup. */
    ssize_t n = lwip_recv(fd, buf, len, MSG_DONTWAIT);
    if (n > 0)
        return (int)n;
    if (n == 0 || !would_block(errno))
        return AP_NET_CLOSED;
    int rc = wait_readable(fd, timeout_ms);
    if (rc == 0)
        return AP_NET_TIMEOUT;
    if (rc < 0)
        return AP_NET_CLOSED;
    n = lwip_recv(fd, buf, len, MSG_DONTWAIT);
    if (n < 0 && would_block(errno))
        return AP_NET_TIMEOUT;
    return n > 0 ? (int)n : AP_NET_CLOSED;
}

int ap_net_recvfrom(int fd, void *buf, size_t len, int timeout_ms, struct ap_addr *from)
{
    struct sockaddr_storage sa;
    socklen_t slen = sizeof(sa);
    ssize_t n = lwip_recvfrom(fd, buf, len, MSG_DONTWAIT, (struct sockaddr *)&sa, &slen);
    if (n < 0) {
        if (errno == ECONNREFUSED)
            return AP_NET_TIMEOUT;
        if (!would_block(errno))
            return AP_NET_CLOSED;
        int rc = wait_readable(fd, timeout_ms);
        if (rc == 0)
            return AP_NET_TIMEOUT;
        if (rc < 0)
            return AP_NET_CLOSED;
        slen = sizeof(sa);
        n = lwip_recvfrom(fd, buf, len, MSG_DONTWAIT, (struct sockaddr *)&sa, &slen);
        if (n < 0)
            return would_block(errno) || errno == ECONNREFUSED ? AP_NET_TIMEOUT : AP_NET_CLOSED;
    }
    if (from) {
        memset(from, 0, sizeof(*from));
        if (slen > sizeof(from->storage))
            slen = sizeof(from->storage);
        memcpy(from->storage, &sa, slen);
        from->len = slen;
    }
    /* An empty datagram is legal; report it as nothing received. */
    return n > 0 ? (int)n : AP_NET_TIMEOUT;
}

int ap_net_send_all(int fd, const void *buf, size_t len)
{
    const uint8_t *p = buf;
    while (len > 0) {
        ssize_t n = lwip_send(fd, p, len, 0);
        if (n < 0 && errno == EINTR)
            continue;
        if (n <= 0)
            return -1;
        p += n;
        len -= (size_t)n;
    }
    return 0;
}

int ap_net_sendto(int fd, const void *buf, size_t len, const struct ap_addr *to)
{
    ssize_t n = lwip_sendto(fd, buf, len, 0, (const struct sockaddr *)to->storage, to->len);
    return n == (ssize_t)len ? 0 : -1;
}

void ap_net_shutdown(int fd)
{
    if (fd >= 0)
        lwip_shutdown(fd, SHUT_RDWR);
}

void ap_net_close(int fd)
{
    if (fd >= 0)
        lwip_close(fd);
}

void ap_net_tcp_tune(int fd)
{
    int on = 1, idle = 10, interval = 3, count = 3;
    lwip_setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
    lwip_setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
    lwip_setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    lwip_setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval));
    lwip_setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count));
}

void ap_net_set_rcvbuf(int fd, int bytes)
{
    lwip_setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &bytes, sizeof(bytes));
}

void ap_addr_set_port(struct ap_addr *addr, int port)
{
    struct sockaddr_storage *ss = (struct sockaddr_storage *)addr->storage;
    if (ss->ss_family == AF_INET)
        ((struct sockaddr_in *)ss)->sin_port = lwip_htons((u16_t)port);
    else if (ss->ss_family == AF_INET6)
        ((struct sockaddr_in6 *)ss)->sin6_port = lwip_htons((u16_t)port);
}
