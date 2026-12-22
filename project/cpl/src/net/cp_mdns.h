/*
 * Minimal mDNS / Bonjour responder (RFC 6762 / 6763) for wireless CarPlay.
 *
 * Advertises _airplay._tcp.local. with the accessory's instance name (exact
 * car name from CPL_NAME_TXT), sanitized .local. hostname, SRV port, A/AAAA
 * records, and CarPlay TXT keys (deviceid, features, flags, model, srcvers,
 * pi, pk, protovers, vv, pw).
 *
 * Pure DNS codec functions are exposed for host unit tests.
 */
#ifndef CP_MDNS_H
#define CP_MDNS_H

#include <stddef.h>
#include <stdint.h>

struct netif;
struct cp_mdns;

/* The phone's _carplay-ctrl._tcp service, as an mDNS answer gave it. */
struct cp_mdns_ctrl {
    char instance[64];
    uint16_t port;      /* 0: the answer names the service without its SRV record */
    int is_v6;
    uint8_t addr[16];   /* where the answer came from; IPv4 in the first 4 bytes */
};

/* Another service on the same host (e.g. a screen mirroring receiver beside CarPlay): its own instance, port and
 * TXT record. Answered and announced in packets of its own, after the main service's. */
#define CP_MDNS_EXTRA_MAX 2
struct cp_mdns_extra {
    char service[16];  /* "_airplay" or "_raop": "._tcp.local" is added */
    char instance[96]; /* instance label */
    uint16_t port;
    uint8_t txt[512];  /* TXT rdata: length-prefixed "key=value" strings */
    uint16_t txt_len;
};

struct cp_mdns_cfg {
    char instance_name[64]; /* e.g. "My BMW" */
    char hostname[64];      /* sanitized label without ".local.", e.g. "My-BMW" (auto if empty) */
    uint16_t port;          /* AirPlay RTSP TCP port (e.g. 7000) */
    uint8_t ipv4[4];        /* e.g. {192, 168, 50, 1} */
    int has_ipv4;
    uint8_t ipv6[16];       /* fe80::... */
    int has_ipv6;
    char deviceid[24];      /* "AA:BB:CC:DD:EE:FF" */
    uint64_t features;      /* formatted as "0x<low>,0x<high>" */
    uint8_t flags;          /* e.g. 0x04 */
    char model[32];         /* e.g. "CIC HIGH" */
    char srcvers[24];       /* e.g. "950.7.1" */
    char pi[48];            /* pairing UUID */
    char pk[68];            /* 64-char hex Ed25519 public key */
    /* Each answer that carries the phone's control service with its port. Called with the lwIP core lock held. */
    void (*on_ctrl)(void *user, const struct cp_mdns_ctrl *ctrl);
    void *user;
    struct cp_mdns_extra extra[CP_MDNS_EXTRA_MAX];
    int extra_count;
};

/* Sanitizes an arbitrary car name ("My BMW") into a valid mDNS hostname label ("My-BMW"). */
void cp_mdns_sanitize_host(const char *name, char *out, size_t out_size);

/* Builds an unsolicited mDNS announcement response containing PTR, SRV, TXT,
 * A and/or AAAA records. ttl=0 builds a goodbye packet. Returns packet length or 0. */
size_t cp_mdns_build_announce(const struct cp_mdns_cfg *cfg, uint32_t ttl, uint8_t *out,
                              size_t out_cap);

/* Handles an incoming mDNS UDP payload. If any question matches our service,
 * instance, or host, writes an mDNS response into out and returns its length
 * (> 0); sets *unicast to 1 if the querier requested a unicast response (QU).
 * Returns 0 if no response is needed. */
size_t cp_mdns_handle_query(const struct cp_mdns_cfg *cfg, const uint8_t *pkt, size_t len,
                            uint8_t *out, size_t out_cap, int *unicast);

/* The same for extra service i (cfg->extra[i]): PTR, SRV, TXT, and A/AAAA with the SRV. 0: nothing asked of it. */
size_t cp_mdns_handle_query_extra(const struct cp_mdns_cfg *cfg, int i, const uint8_t *pkt, size_t len,
                                  uint8_t *out, size_t out_cap, int *unicast);
/* The announcement of extra service i (ttl 0: its goodbye). */
size_t cp_mdns_build_announce_extra(const struct cp_mdns_cfg *cfg, int i, uint32_t ttl, uint8_t *out,
                                    size_t out_cap);

/* Builds the question for the phone's control service: PTR _carplay-ctrl._tcp.local, or with an instance its SRV. */
size_t cp_mdns_build_ctrl_query(const char *instance, uint8_t *out, size_t out_cap);
/* Finds the phone's control service in an mDNS answer. Returns 1 and fills instance and port, or 0. */
int cp_mdns_parse_ctrl(const uint8_t *pkt, size_t len, struct cp_mdns_ctrl *out);

/* Starts the mDNS responder on lwIP UDP port 5353 (IPv4 224.0.0.251 + IPv6 ff02::fb). */
struct cp_mdns *cp_mdns_start(struct netif *netif, const struct cp_mdns_cfg *cfg);
/* Sends an immediate announcement packet (e.g. when the phone joins the AP). */
void cp_mdns_announce(struct cp_mdns *m);
/* Asks for the phone's control service; the answer goes to on_ctrl. */
void cp_mdns_browse_ctrl(struct cp_mdns *m);
/* Sends a goodbye packet (TTL=0) and closes the PCB. */
void cp_mdns_stop(struct cp_mdns *m);

#endif
