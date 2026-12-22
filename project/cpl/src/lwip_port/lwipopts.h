/*
 * lwIP configuration for the user-space network to the iPhone (src/net):
 * one Ethernet-like interface (the phone's CDC NCM function), IPv6 link-local
 * only, BSD-style sockets under their lwip_* names for src/airplay/ap_net_lwip.c.
 * The same file builds on Linux (gcc, the host tests) and on the
 * CIC (QNX 6.3.2, SH4, gcc 3.3.5 -std=gnu99).
 *
 * What it has to carry: the phone sends H.264 at a few Mbit/s on one TCP
 * connection (the screen stream) plus AAC/Opus audio on UDP, and we send
 * little (RTSP replies, timing, events). So the receive side is sized up: a
 * 63 KB TCP window (no window scaling) held in pool pbufs, which over a USB
 * link with well under a millisecond of round trip is far more than a few
 * Mbit/s need.
 */
#ifndef CP_LWIPOPTS_H
#define CP_LWIPOPTS_H

/* ---- OS ---- */
#define NO_SYS                          0
#define SYS_LIGHTWEIGHT_PROT            1   /* the NCM reader allocates pbufs outside the core */
#define LWIP_TCPIP_CORE_LOCKING         1   /* socket calls take the core lock, no message round trip */
#define LWIP_TCPIP_CORE_LOCKING_INPUT   0
#define TCPIP_THREAD_NAME               "lwip"
#define TCPIP_THREAD_STACKSIZE          0   /* sys_arch: the OS default */
#define TCPIP_THREAD_PRIO               13  /* QNX: above HmiMain prio-12 UI threads, below Root (14) */
#define TCPIP_MBOX_SIZE                 256
#define DEFAULT_THREAD_STACKSIZE        0
#define LWIP_TIMERS                     1

/* ---- memory ---- */
#define MEM_ALIGNMENT                   4
#define MEM_SIZE                        (256 * 1024)  /* PBUF_RAM: TX segments, ND/ICMP replies */
#define MEMP_NUM_PBUF                   64
#define MEMP_NUM_UDP_PCB                20
#define MEMP_NUM_TCP_PCB                16
#define MEMP_NUM_TCP_PCB_LISTEN         8
#define MEMP_NUM_TCP_SEG                256
#define MEMP_NUM_REASSDATA              8
#define MEMP_NUM_FRAG_PBUF              16
#define MEMP_NUM_NETBUF                 64
#define MEMP_NUM_NETCONN                32  /* AirPlay opens ~20 sockets in a session */
#define MEMP_NUM_TCPIP_MSG_API          32
#define MEMP_NUM_TCPIP_MSG_INPKT        256
#define MEMP_NUM_SYS_TIMEOUT            (LWIP_NUM_SYS_TIMEOUT_INTERNAL + 8)
/* One pool pbuf holds one Ethernet frame (1514 bytes) plus headroom. The
 * pool must hold the whole TCP window plus UDP audio in flight. */
#define PBUF_POOL_SIZE                  192
#define PBUF_POOL_BUFSIZE               LWIP_MEM_ALIGN_SIZE(1536 + PBUF_LINK_ENCAPSULATION_HLEN + PBUF_LINK_HLEN)
#define PBUF_LINK_HLEN                  14
#define ETH_PAD_SIZE                    0

/* ---- IP ---- */
#define LWIP_IPV4                       1   /* wireless CarPlay AP (DHCPv4 + mDNS + AirPlay); wired NCM stays IPv6-only */
#define LWIP_ARP                        1
#define ARP_TABLE_SIZE                  8
#define ARP_QUEUEING                    1
#define LWIP_ICMP                       1
#define LWIP_DHCP                       0   /* we run our own DHCP server (cp_dhcpd.c), not a client */
/* ip4_input drops every packet from 0.0.0.0 unless this is defined, and that is the source of a phone's DHCP
 * DISCOVER and REQUEST: without it our server never sees them. Port 67, in network order. */
#define LWIP_IP_ACCEPT_UDP_PORT(port)   ((port) == PP_NTOHS(67))
#define LWIP_AUTOIP                     0
#define LWIP_IGMP                       0   /* with IGMP off, ip4_input accepts 224.0.0.251 mDNS automatically */
#define IP_REASSEMBLY                   1
#define IP_FRAG                         1
#define LWIP_IPV6                       1
#define LWIP_IPV6_NUM_ADDRESSES         2
#define LWIP_IPV6_SCOPES                0   /* one interface: no zones needed, fe80:: routes to it */
#define LWIP_IPV6_FORWARD               0
#define LWIP_IPV6_FRAG                  1
#define LWIP_IPV6_REASS                 1
#define LWIP_IPV6_AUTOCONFIG            0   /* src/net sets the link-local address itself */
#define LWIP_IPV6_ADDRESS_LIFETIMES     0
#define LWIP_IPV6_DUP_DETECT_ATTEMPTS   0   /* only the phone is on the link */
#define LWIP_IPV6_SEND_ROUTER_SOLICIT   0
#define LWIP_IPV6_MLD                   1   /* joins the solicited-node group the phone's NS goes to */
#define LWIP_IPV6_DHCP6                 0
#define LWIP_ICMP6                      1
#define LWIP_ND6_QUEUEING               1
#define MEMP_NUM_ND6_QUEUE              32
#define LWIP_ND6_NUM_NEIGHBORS          4
#define LWIP_ND6_NUM_DESTINATIONS       8
#define LWIP_ND6_NUM_PREFIXES           2
#define LWIP_ND6_NUM_ROUTERS            1
#define LWIP_ND6_ALLOW_RA_UPDATES       0
#define LWIP_RAW                        0
#define LWIP_DNS                        0
#define LWIP_ETHERNET                   1

/* ---- UDP / TCP ---- */
#define LWIP_UDP                        1
#define LWIP_TCP                        1
#define TCP_MSS                         1440                    /* 1500 - 40 (IPv6) - 20 (TCP) */
#define TCP_WND                         (44 * TCP_MSS)           /* 63360, under 64 KB: no scaling */
#define TCP_SND_BUF                     (16 * TCP_MSS)
#define TCP_SND_QUEUELEN                ((4 * (TCP_SND_BUF) + (TCP_MSS - 1)) / (TCP_MSS))
#define TCP_QUEUE_OOSEQ                 1
#define TCP_OVERSIZE                    TCP_MSS
#define LWIP_TCP_KEEPALIVE              1   /* TCP_KEEPIDLE/KEEPINTVL/KEEPCNT, in seconds */
/* When lwIP acknowledges data (src/net/cp_net.c cp_net_ack_hook). lwIP's tcp_ack() acks every second segment
 * (TF_ACK_DELAY already set: send now) and leaves an odd last one to the fast timer, up to TCP_TMR_INTERVAL
 * (250 ms) later. On a USB link each ACK is one bulk OUT, so per-segment or every-second ACKs add heavy bulk OUT
 * traffic during high-bitrate video. The hook sets TF_ACK_DELAY before lwIP handles a segment (this one's ACK
 * goes at once) or clears it (tcp_ack() only marks it; the NCM reader sends one ACK for the whole USB transfer at
 * its end). Only pcbs in ESTABLISHED with payload (p is the payload here); the hook runs where the frames go into
 * lwIP (the NCM reader, core lock held) and changes no pcb state but this flag. ACKs lwIP sends itself at once
 * (TF_ACK_NOW: a segment out of order, a duplicate, a FIN) are not affected. */
struct tcp_pcb;
void cp_net_ack_hook(struct tcp_pcb *pcb);
#define LWIP_HOOK_TCP_INPACKET_PCB(pcb, hdr, optlen, opt1len, opt2, p)                     \
    (((p)->tot_len != 0 && (pcb)->state == ESTABLISHED) ? (cp_net_ack_hook(pcb), ERR_OK) : ERR_OK)
/* A standalone window update (tcp_recved, when the app's read moves the window's right edge this far past what
 * was last announced) costs an extra bulk OUT. lwIP's default, min(TCP_WND / 4, 4 * TCP_MSS) = 5760 bytes,
 * fires frequently during heavy video on top of the once-per-transfer ACKs. Every ACK still carries the current
 * window. The screen thread reads what is there in one lwip_recv, so a closed window reopens with one large read
 * (a window closed by a slow reader that then reads under 31 KB would wait for the phone's window probe). */
#define TCP_WND_UPDATE_THRESHOLD        (TCP_WND / 2)           /* 31680 */
#define LWIP_TCP_TIMESTAMPS             0
#define TCP_LISTEN_BACKLOG              1
#define TCP_DEFAULT_LISTEN_BACKLOG      8
#define LWIP_CALLBACK_API               1

/* ---- sockets ---- */
#define LWIP_NETCONN                    1
#define LWIP_SOCKET                     1
#define LWIP_COMPAT_SOCKETS             0   /* lwip_* names only: no clash with libc */
#define LWIP_POSIX_SOCKETS_IO_NAMES     0
#define LWIP_SOCKET_SELECT              1
#define LWIP_SOCKET_POLL                1
#define LWIP_SOCKET_OFFSET              0
#define LWIP_SO_RCVTIMEO                1
#define LWIP_SO_SNDTIMEO                1
#define LWIP_SO_RCVBUF                  1
#define LWIP_SO_LINGER                  0
#define SO_REUSE                        1
#define RECV_BUFSIZE_DEFAULT            (256 * 1024)
#define LWIP_TCP_CLOSE_TIMEOUT_MS_DEFAULT 2000
/* One thread may read a socket while another writes or closes it (AirPlay
 * does both); needs a semaphore per thread (sys_arch.c). */
#define LWIP_NETCONN_FULLDUPLEX         1
#define LWIP_NETCONN_SEM_PER_THREAD     1
#define DEFAULT_RAW_RECVMBOX_SIZE       8
#define DEFAULT_UDP_RECVMBOX_SIZE       128
#define DEFAULT_TCP_RECVMBOX_SIZE       256
#define DEFAULT_ACCEPTMBOX_SIZE         16
#define LWIP_NETIF_API                  1
#define LWIP_NETIF_LINK_CALLBACK        0
#define LWIP_NETIF_STATUS_CALLBACK      0
#define LWIP_SINGLE_NETIF               0
#define LWIP_HAVE_LOOPIF                0
#define LWIP_NETIF_LOOPBACK             0

/* ---- checks, stats, debug ---- */
/* Only TCP's and UDP's counters: the NCM reader logs their checksum errors (frames damaged on the way into
 * lwIP, e.g. a stale cache line of the USB buffer: src/cic/usb_qnx.c reads it through a cached view). An increment
 * per segment, nothing else. */
#define LWIP_STATS                      1
#define LWIP_STATS_DISPLAY              0
#define TCP_STATS                       1
#define UDP_STATS                       1
#define LINK_STATS                      0
#define ETHARP_STATS                    0
#define IP_STATS                        0
#define IPFRAG_STATS                    0
#define ICMP_STATS                      0
#define IGMP_STATS                      0
#define MEM_STATS                       0
#define MEMP_STATS                      0
#define SYS_STATS                       0
#define IP6_STATS                       0
#define ICMP6_STATS                     0
#define IP6_FRAG_STATS                  0
#define MLD6_STATS                      0
#define ND6_STATS                       0
#define MIB2_STATS                      0
/* LWIP_DEBUG is tested with #ifdef: leave it undefined for no debug code. */
#define LWIP_CHECKSUM_ON_COPY           1
/* The Internet checksum: lwIP's algorithm 3 (32-bit words, 17 SH4 instructions per 8 bytes at -Os against
 * algorithm 2's 7 per 2: ~2000 fewer per 1440-byte segment; same result). Every call goes through
 * cp_lwip_chksum (src/net/cp_net.c), which times those over 512 bytes for the timing net rx line and calls
 * lwip_standard_chksum. */
#define LWIP_CHKSUM_ALGORITHM           3
unsigned short cp_lwip_chksum(const void *dataptr, int len);
#define LWIP_CHKSUM                     cp_lwip_chksum

/* The reassembly helper (a pointer and two u16) overlays the 8-byte fragment
 * header: it fits with the CIC's 32-bit pointers, not on the 64-bit test host. */
#ifdef __LP64__
#define IPV6_FRAG_COPYHEADER            1
#endif

#endif
