/*
 * Minimal mDNS / Bonjour responder (RFC 6762 / 6763) over lwIP raw UDP.
 */
#include "cp_mdns.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lwip/ip_addr.h"
#include "lwip/mld6.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/tcpip.h"
#include "lwip/udp.h"

#include "cp_log.h"

#define TAG "mdns"

#define MDNS_PORT 5353
#define DNS_TYPE_A 1
#define DNS_TYPE_PTR 12
#define DNS_TYPE_TXT 16
#define DNS_TYPE_AAAA 28
#define DNS_TYPE_SRV 33
#define DNS_TYPE_ANY 255
#define DNS_CLASS_IN 1
#define DNS_CACHE_FLUSH 0x8000u
#define DNS_QU_BIT 0x8000u

#define MDNS_TTL_DEFAULT 120u

void cp_mdns_sanitize_host(const char *name, char *out, size_t out_size)
{
    size_t j = 0;
    if (!out || out_size == 0)
        return;
    if (name) {
        for (size_t i = 0; name[i] && j + 1 < out_size && j < 63; i++) {
            unsigned char c = (unsigned char)name[i];
            if (isalnum(c) || c == '-')
                out[j++] = (char)c;
            else if (c == ' ' || c == '_') {
                if (j > 0 && out[j - 1] != '-')
                    out[j++] = '-';
            }
        }
    }
    while (j > 0 && out[j - 1] == '-')
        j--;
    if (j == 0) {
        snprintf(out, out_size, "BMW-CIC");
        return;
    }
    out[j] = '\0';
}

/* ---- DNS wire helpers ---- */

struct dns_buf {
    uint8_t *p;
    size_t len, cap;
    int err;
};

static void db_u8(struct dns_buf *b, uint8_t v)
{
    if (b->len + 1 > b->cap) {
        b->err = 1;
        return;
    }
    b->p[b->len++] = v;
}

static void db_u16(struct dns_buf *b, uint16_t v)
{
    db_u8(b, (uint8_t)(v >> 8));
    db_u8(b, (uint8_t)v);
}

static void db_u32(struct dns_buf *b, uint32_t v)
{
    db_u8(b, (uint8_t)(v >> 24));
    db_u8(b, (uint8_t)(v >> 16));
    db_u8(b, (uint8_t)(v >> 8));
    db_u8(b, (uint8_t)v);
}

static void db_bytes(struct dns_buf *b, const void *data, size_t n)
{
    if (b->len + n > b->cap) {
        b->err = 1;
        return;
    }
    memcpy(b->p + b->len, data, n);
    b->len += n;
}

static void db_label(struct dns_buf *b, const char *s)
{
    size_t n = strlen(s);
    if (n > 63)
        n = 63;
    db_u8(b, (uint8_t)n);
    db_bytes(b, s, n);
}

static void db_name_service(struct dns_buf *b)
{
    db_label(b, "_airplay");
    db_label(b, "_tcp");
    db_label(b, "local");
    db_u8(b, 0);
}

static void db_name_instance(struct dns_buf *b, const struct cp_mdns_cfg *cfg)
{
    db_label(b, cfg->instance_name[0] ? cfg->instance_name : "BMW CIC");
    db_name_service(b);
}

static void db_name_host(struct dns_buf *b, const struct cp_mdns_cfg *cfg)
{
    char host[64];
    if (cfg->hostname[0])
        snprintf(host, sizeof(host), "%s", cfg->hostname);
    else
        cp_mdns_sanitize_host(cfg->instance_name, host, sizeof(host));
    db_label(b, host);
    db_label(b, "local");
    db_u8(b, 0);
}

static void db_txt_kv(struct dns_buf *b, const char *k, const char *v)
{
    char kv[160];
    int n;
    if (!v || !v[0])
        return;
    n = snprintf(kv, sizeof(kv), "%s=%s", k, v);
    if (n <= 0)
        return;
    if (n > 255)
        n = 255;
    db_u8(b, (uint8_t)n);
    db_bytes(b, kv, (size_t)n);
}

static void append_ptr(struct dns_buf *b, const struct cp_mdns_cfg *cfg, uint32_t ttl)
{
    size_t rdlen_pos, start;
    db_name_service(b);
    db_u16(b, DNS_TYPE_PTR);
    db_u16(b, DNS_CLASS_IN);
    db_u32(b, ttl);
    rdlen_pos = b->len;
    db_u16(b, 0);
    start = b->len;
    db_name_instance(b, cfg);
    if (!b->err) {
        uint16_t rdl = (uint16_t)(b->len - start);
        b->p[rdlen_pos] = (uint8_t)(rdl >> 8);
        b->p[rdlen_pos + 1] = (uint8_t)rdl;
    }
}

static void append_srv(struct dns_buf *b, const struct cp_mdns_cfg *cfg, uint32_t ttl)
{
    size_t rdlen_pos, start;
    db_name_instance(b, cfg);
    db_u16(b, DNS_TYPE_SRV);
    db_u16(b, (uint16_t)(DNS_CLASS_IN | DNS_CACHE_FLUSH));
    db_u32(b, ttl);
    rdlen_pos = b->len;
    db_u16(b, 0);
    start = b->len;
    db_u16(b, 0); /* priority */
    db_u16(b, 0); /* weight */
    db_u16(b, cfg->port ? cfg->port : 7000);
    db_name_host(b, cfg);
    if (!b->err) {
        uint16_t rdl = (uint16_t)(b->len - start);
        b->p[rdlen_pos] = (uint8_t)(rdl >> 8);
        b->p[rdlen_pos + 1] = (uint8_t)rdl;
    }
}

static void append_txt(struct dns_buf *b, const struct cp_mdns_cfg *cfg, uint32_t ttl)
{
    char feat[32], flg[16];
    size_t rdlen_pos, start;
    uint32_t lo = (uint32_t)(cfg->features & 0xffffffffu);
    uint32_t hi = (uint32_t)(cfg->features >> 32);
    snprintf(feat, sizeof(feat), "0x%X,0x%X", (unsigned)lo, (unsigned)hi);
    snprintf(flg, sizeof(flg), "0x%x", (unsigned)(cfg->flags ? cfg->flags : 0x04));

    db_name_instance(b, cfg);
    db_u16(b, DNS_TYPE_TXT);
    db_u16(b, (uint16_t)(DNS_CLASS_IN | DNS_CACHE_FLUSH));
    db_u32(b, ttl);
    rdlen_pos = b->len;
    db_u16(b, 0);
    start = b->len;
    db_txt_kv(b, "deviceid", cfg->deviceid);
    db_txt_kv(b, "features", feat);
    db_txt_kv(b, "flags", flg);
    db_txt_kv(b, "model", cfg->model[0] ? cfg->model : "CIC HIGH");
    db_txt_kv(b, "protovers", "1.1");
    db_txt_kv(b, "srcvers", cfg->srcvers[0] ? cfg->srcvers : "950.7.1");
    db_txt_kv(b, "pi", cfg->pi);
    db_txt_kv(b, "pk", cfg->pk);
    db_txt_kv(b, "vv", "2");
    db_txt_kv(b, "pw", "false");
    if (!b->err) {
        uint16_t rdl = (uint16_t)(b->len - start);
        b->p[rdlen_pos] = (uint8_t)(rdl >> 8);
        b->p[rdlen_pos + 1] = (uint8_t)rdl;
    }
}

static void append_a(struct dns_buf *b, const struct cp_mdns_cfg *cfg, uint32_t ttl)
{
    db_name_host(b, cfg);
    db_u16(b, DNS_TYPE_A);
    db_u16(b, (uint16_t)(DNS_CLASS_IN | DNS_CACHE_FLUSH));
    db_u32(b, ttl);
    db_u16(b, 4);
    db_bytes(b, cfg->ipv4, 4);
}

static void append_aaaa(struct dns_buf *b, const struct cp_mdns_cfg *cfg, uint32_t ttl)
{
    db_name_host(b, cfg);
    db_u16(b, DNS_TYPE_AAAA);
    db_u16(b, (uint16_t)(DNS_CLASS_IN | DNS_CACHE_FLUSH));
    db_u32(b, ttl);
    db_u16(b, 16);
    db_bytes(b, cfg->ipv6, 16);
}

static size_t build_response(const struct cp_mdns_cfg *cfg, uint32_t ttl, int want_ptr,
                             int want_srv, int want_txt, int want_a, int want_aaaa, uint8_t *out,
                             size_t out_cap)
{
    struct dns_buf b;
    uint16_t ancount = 0;
    if (!cfg || !out || out_cap < 12)
        return 0;
    b.p = out;
    b.len = 0;
    b.cap = out_cap;
    b.err = 0;

    db_u16(&b, 0);      /* ID = 0 for mDNS */
    db_u16(&b, 0x8400); /* QR=1, AA=1 */
    db_u16(&b, 0);      /* QDCOUNT */
    db_u16(&b, 0);      /* ANCOUNT (patched below) */
    db_u16(&b, 0);      /* NSCOUNT */
    db_u16(&b, 0);      /* ARCOUNT */

    if (want_ptr) {
        append_ptr(&b, cfg, ttl);
        ancount++;
    }
    if (want_srv) {
        append_srv(&b, cfg, ttl);
        ancount++;
    }
    if (want_txt) {
        append_txt(&b, cfg, ttl);
        ancount++;
    }
    if (want_a && cfg->has_ipv4) {
        append_a(&b, cfg, ttl);
        ancount++;
    }
    if (want_aaaa && cfg->has_ipv6) {
        append_aaaa(&b, cfg, ttl);
        ancount++;
    }
    if (b.err || ancount == 0)
        return 0;
    out[6] = (uint8_t)(ancount >> 8);
    out[7] = (uint8_t)ancount;
    return b.len;
}

size_t cp_mdns_build_announce(const struct cp_mdns_cfg *cfg, uint32_t ttl, uint8_t *out,
                              size_t out_cap)
{
    return build_response(cfg, ttl, 1, 1, 1, 1, 1, out, out_cap);
}

/* Decodes a DNS name (handling RFC 1035 compression pointers) into dotted text.
 * Updates *off to the first byte after the name in the packet. Returns 0 or -1. */
static int dns_read_name(const uint8_t *pkt, size_t len, size_t *off, char *out, size_t out_cap)
{
    size_t pos = *off, next_off = 0, w = 0;
    int jumped = 0, hops = 0;
    if (out_cap == 0)
        return -1;
    out[0] = '\0';
    while (pos < len) {
        uint8_t l = pkt[pos];
        if (l == 0) {
            pos++;
            if (!jumped)
                next_off = pos;
            *off = next_off;
            return 0;
        }
        if ((l & 0xc0) == 0xc0) {
            if (pos + 1 >= len || ++hops > 16)
                return -1;
            uint16_t ptr = (uint16_t)(((l & 0x3f) << 8) | pkt[pos + 1]);
            if (ptr >= len)
                return -1;
            if (!jumped) {
                next_off = pos + 2;
                jumped = 1;
            }
            pos = ptr;
            continue;
        }
        if (l > 63 || pos + 1 + l > len)
            return -1;
        if (w > 0) {
            if (w + 1 >= out_cap)
                return -1;
            out[w++] = '.';
        }
        if (w + l >= out_cap)
            return -1;
        memcpy(out + w, pkt + pos + 1, l);
        w += l;
        out[w] = '\0';
        pos += 1 + l;
    }
    return -1;
}

static int ci_eq(const char *a, const char *b)
{
    while (*a && *b) {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b))
            return 0;
        a++;
        b++;
    }
    return *a == '\0' && *b == '\0';
}

size_t cp_mdns_handle_query(const struct cp_mdns_cfg *cfg, const uint8_t *pkt, size_t len,
                            uint8_t *out, size_t out_cap, int *unicast)
{
    char inst_fqdn[128], host_fqdn[96], host_lbl[64];
    uint16_t flags, qdcount, q;
    size_t off = 12;
    int want_ptr = 0, want_srv = 0, want_txt = 0, want_a = 0, want_aaaa = 0;
    int any_qu = 0;

    if (unicast)
        *unicast = 0;
    if (!cfg || !pkt || len < 12)
        return 0;
    flags = (uint16_t)((pkt[2] << 8) | pkt[3]);
    if (flags & 0x8000u)
        return 0; /* ignore responses (QR=1) */
    qdcount = (uint16_t)((pkt[4] << 8) | pkt[5]);
    if (qdcount == 0)
        return 0;

    if (cfg->hostname[0])
        snprintf(host_lbl, sizeof(host_lbl), "%s", cfg->hostname);
    else
        cp_mdns_sanitize_host(cfg->instance_name, host_lbl, sizeof(host_lbl));
    snprintf(inst_fqdn, sizeof(inst_fqdn), "%s._airplay._tcp.local",
             cfg->instance_name[0] ? cfg->instance_name : "BMW CIC");
    snprintf(host_fqdn, sizeof(host_fqdn), "%s.local", host_lbl);

    for (q = 0; q < qdcount && off < len; q++) {
        char qname[256];
        uint16_t qtype, qclass;
        if (dns_read_name(pkt, len, &off, qname, sizeof(qname)) != 0 || off + 4 > len)
            break;
        qtype = (uint16_t)((pkt[off] << 8) | pkt[off + 1]);
        qclass = (uint16_t)((pkt[off + 2] << 8) | pkt[off + 3]);
        off += 4;
        if ((qclass & 0x7fffu) != DNS_CLASS_IN && (qclass & 0x7fffu) != DNS_TYPE_ANY)
            continue;
        if (ci_eq(qname, "_airplay._tcp.local") || ci_eq(qname, "_services._dns-sd._udp.local")) {
            if (qtype == DNS_TYPE_PTR || qtype == DNS_TYPE_ANY) {
                want_ptr = want_srv = want_txt = want_a = want_aaaa = 1;
                if (qclass & DNS_QU_BIT)
                    any_qu = 1;
            }
        } else if (ci_eq(qname, inst_fqdn)) {
            if (qtype == DNS_TYPE_SRV || qtype == DNS_TYPE_ANY)
                want_srv = want_a = want_aaaa = 1;
            if (qtype == DNS_TYPE_TXT || qtype == DNS_TYPE_ANY)
                want_txt = 1;
            if (qclass & DNS_QU_BIT)
                any_qu = 1;
        } else if (ci_eq(qname, host_fqdn)) {
            if (qtype == DNS_TYPE_A || qtype == DNS_TYPE_ANY)
                want_a = 1;
            if (qtype == DNS_TYPE_AAAA || qtype == DNS_TYPE_ANY)
                want_aaaa = 1;
            if (qclass & DNS_QU_BIT)
                any_qu = 1;
        }
    }

    if (!want_ptr && !want_srv && !want_txt && !want_a && !want_aaaa)
        return 0;
    if (unicast)
        *unicast = any_qu;
    return build_response(cfg, MDNS_TTL_DEFAULT, want_ptr, want_srv, want_txt, want_a, want_aaaa,
                          out, out_cap);
}

/* ---- extra services (cfg->extra) ---- */

static void db_name_extra_service(struct dns_buf *b, const struct cp_mdns_extra *ex)
{
    db_label(b, ex->service);
    db_label(b, "_tcp");
    db_label(b, "local");
    db_u8(b, 0);
}

static void db_name_extra_instance(struct dns_buf *b, const struct cp_mdns_extra *ex)
{
    db_label(b, ex->instance);
    db_name_extra_service(b, ex);
}

static void patch_rdlen(struct dns_buf *b, size_t rdlen_pos, size_t start)
{
    if (!b->err) {
        uint16_t rdl = (uint16_t)(b->len - start);
        b->p[rdlen_pos] = (uint8_t)(rdl >> 8);
        b->p[rdlen_pos + 1] = (uint8_t)rdl;
    }
}

static size_t build_extra(const struct cp_mdns_cfg *cfg, const struct cp_mdns_extra *ex, uint32_t ttl,
                          int want_ptr, int want_srv, int want_txt, uint8_t *out, size_t out_cap)
{
    struct dns_buf b;
    size_t rdlen_pos, start;
    uint16_t ancount = 0;
    if (out_cap < 12)
        return 0;
    b.p = out;
    b.len = 0;
    b.cap = out_cap;
    b.err = 0;
    db_u16(&b, 0);
    db_u16(&b, 0x8400);
    db_u16(&b, 0);
    db_u16(&b, 0);
    db_u16(&b, 0);
    db_u16(&b, 0);
    if (want_ptr) {
        db_name_extra_service(&b, ex);
        db_u16(&b, DNS_TYPE_PTR);
        db_u16(&b, DNS_CLASS_IN);
        db_u32(&b, ttl);
        rdlen_pos = b.len;
        db_u16(&b, 0);
        start = b.len;
        db_name_extra_instance(&b, ex);
        patch_rdlen(&b, rdlen_pos, start);
        ancount++;
    }
    if (want_srv) {
        db_name_extra_instance(&b, ex);
        db_u16(&b, DNS_TYPE_SRV);
        db_u16(&b, (uint16_t)(DNS_CLASS_IN | DNS_CACHE_FLUSH));
        db_u32(&b, ttl);
        rdlen_pos = b.len;
        db_u16(&b, 0);
        start = b.len;
        db_u16(&b, 0);
        db_u16(&b, 0);
        db_u16(&b, ex->port);
        db_name_host(&b, cfg);
        patch_rdlen(&b, rdlen_pos, start);
        ancount++;
    }
    if (want_txt) {
        db_name_extra_instance(&b, ex);
        db_u16(&b, DNS_TYPE_TXT);
        db_u16(&b, (uint16_t)(DNS_CLASS_IN | DNS_CACHE_FLUSH));
        db_u32(&b, ttl);
        db_u16(&b, ex->txt_len);
        db_bytes(&b, ex->txt, ex->txt_len);
        ancount++;
    }
    /* The host's addresses with the SRV that names it. */
    if (want_srv && cfg->has_ipv4) {
        append_a(&b, cfg, ttl);
        ancount++;
    }
    if (want_srv && cfg->has_ipv6) {
        append_aaaa(&b, cfg, ttl);
        ancount++;
    }
    if (b.err || ancount == 0)
        return 0;
    out[6] = (uint8_t)(ancount >> 8);
    out[7] = (uint8_t)ancount;
    return b.len;
}

size_t cp_mdns_build_announce_extra(const struct cp_mdns_cfg *cfg, int i, uint32_t ttl, uint8_t *out,
                                    size_t out_cap)
{
    if (!cfg || i < 0 || i >= cfg->extra_count || !out)
        return 0;
    return build_extra(cfg, &cfg->extra[i], ttl, 1, 1, 1, out, out_cap);
}

size_t cp_mdns_handle_query_extra(const struct cp_mdns_cfg *cfg, int i, const uint8_t *pkt, size_t len,
                                  uint8_t *out, size_t out_cap, int *unicast)
{
    char svc_fqdn[64], inst_fqdn[192];
    const struct cp_mdns_extra *ex;
    uint16_t flags, qdcount, q;
    size_t off = 12;
    int want_ptr = 0, want_srv = 0, want_txt = 0, any_qu = 0;
    if (unicast)
        *unicast = 0;
    if (!cfg || i < 0 || i >= cfg->extra_count || !pkt || len < 12)
        return 0;
    ex = &cfg->extra[i];
    flags = (uint16_t)((pkt[2] << 8) | pkt[3]);
    if (flags & 0x8000u)
        return 0;
    qdcount = (uint16_t)((pkt[4] << 8) | pkt[5]);
    snprintf(svc_fqdn, sizeof(svc_fqdn), "%s._tcp.local", ex->service);
    snprintf(inst_fqdn, sizeof(inst_fqdn), "%s.%s", ex->instance, svc_fqdn);
    for (q = 0; q < qdcount && off < len; q++) {
        char qname[256];
        uint16_t qtype, qclass;
        if (dns_read_name(pkt, len, &off, qname, sizeof(qname)) != 0 || off + 4 > len)
            break;
        qtype = (uint16_t)((pkt[off] << 8) | pkt[off + 1]);
        qclass = (uint16_t)((pkt[off + 2] << 8) | pkt[off + 3]);
        off += 4;
        if ((qclass & 0x7fffu) != DNS_CLASS_IN && (qclass & 0x7fffu) != DNS_TYPE_ANY)
            continue;
        if (ci_eq(qname, svc_fqdn) && (qtype == DNS_TYPE_PTR || qtype == DNS_TYPE_ANY)) {
            want_ptr = want_srv = want_txt = 1;
        } else if (ci_eq(qname, inst_fqdn)) {
            if (qtype == DNS_TYPE_SRV || qtype == DNS_TYPE_ANY)
                want_srv = 1;
            if (qtype == DNS_TYPE_TXT || qtype == DNS_TYPE_ANY)
                want_txt = 1;
        } else {
            continue;
        }
        if (qclass & DNS_QU_BIT)
            any_qu = 1;
    }
    if (!want_ptr && !want_srv && !want_txt)
        return 0;
    if (unicast)
        *unicast = any_qu;
    return build_extra(cfg, ex, MDNS_TTL_DEFAULT, want_ptr, want_srv, want_txt, out, out_cap);
}

/* ---- the phone's _carplay-ctrl._tcp ---- */

#define CTRL_SERVICE "_carplay-ctrl._tcp.local"

size_t cp_mdns_build_ctrl_query(const char *instance, uint8_t *out, size_t out_cap)
{
    struct dns_buf b = {out, 0, out_cap, 0};
    static const uint8_t hdr[12] = {0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0};
    db_bytes(&b, hdr, sizeof(hdr));
    if (instance)
        db_label(&b, instance);
    db_label(&b, "_carplay-ctrl");
    db_label(&b, "_tcp");
    db_label(&b, "local");
    db_u8(&b, 0);
    db_u16(&b, instance ? DNS_TYPE_SRV : DNS_TYPE_PTR);
    db_u16(&b, DNS_CLASS_IN);
    return b.err ? 0 : b.len;
}

/* name = "<instance>._carplay-ctrl._tcp.local": the instance, cut to out. */
static int ctrl_instance(const char *name, char *out, size_t out_cap)
{
    size_t n = strlen(name), s = strlen(CTRL_SERVICE);
    if (n < s + 2 || name[n - s - 1] != '.' || !ci_eq(name + n - s, CTRL_SERVICE))
        return 0;
    snprintf(out, out_cap, "%.*s", (int)(n - s - 1), name);
    return 1;
}

int cp_mdns_parse_ctrl(const uint8_t *pkt, size_t len, struct cp_mdns_ctrl *out)
{
    size_t off = 12;
    unsigned i, qd, rr;
    int found = 0;
    char name[256];

    if (!pkt || !out || len < 12 || !(pkt[2] & 0x80u))
        return 0;
    qd = (unsigned)pkt[4] << 8 | pkt[5];
    rr = ((unsigned)pkt[6] << 8 | pkt[7]) + ((unsigned)pkt[8] << 8 | pkt[9]) + ((unsigned)pkt[10] << 8 | pkt[11]);
    for (i = 0; i < qd; i++) {
        if (dns_read_name(pkt, len, &off, name, sizeof(name)) != 0)
            return 0;
        off += 4;
    }
    out->port = 0;
    for (i = 0; i < rr; i++) {
        unsigned type, rdlen;
        int alive;
        size_t rd;
        if (dns_read_name(pkt, len, &off, name, sizeof(name)) != 0 || off + 10 > len)
            break;
        type = (unsigned)pkt[off] << 8 | pkt[off + 1];
        alive = (pkt[off + 4] | pkt[off + 5] | pkt[off + 6] | pkt[off + 7]) != 0; /* TTL 0: it says goodbye */
        rdlen = (unsigned)pkt[off + 8] << 8 | pkt[off + 9];
        rd = off + 10;
        off = rd + rdlen;
        if (off > len)
            break;
        if (!alive)
            continue;
        if (type == DNS_TYPE_SRV && rdlen >= 7 && ctrl_instance(name, out->instance, sizeof(out->instance))) {
            out->port = (uint16_t)((unsigned)pkt[rd + 4] << 8 | pkt[rd + 5]);
            return out->port != 0;
        }
        if (type == DNS_TYPE_PTR && ci_eq(name, CTRL_SERVICE) &&
            dns_read_name(pkt, len, &rd, name, sizeof(name)) == 0 &&
            ctrl_instance(name, out->instance, sizeof(out->instance)))
            found = 1;
    }
    return found;
}

/* ---- lwIP UDP binding ---- */

struct cp_mdns {
    struct udp_pcb *pcb;
    struct netif *netif;
    struct cp_mdns_cfg cfg;
    ip6_addr_t v6_group;
    int v6_joined;
    unsigned logged;
};

static void mdns_send_buf(struct cp_mdns *m, const uint8_t *buf, size_t len, const ip_addr_t *dst,
                          u16_t port)
{
    struct pbuf *q = pbuf_alloc(PBUF_TRANSPORT, (u16_t)len, PBUF_RAM);
    if (!q)
        return;
    pbuf_take(q, buf, (u16_t)len);
    udp_sendto_if(m->pcb, q, dst, port, m->netif);
    pbuf_free(q);
}

static void mdns_send_mcast(struct cp_mdns *m, const uint8_t *buf, size_t len)
{
    if (m->cfg.has_ipv4) {
        ip_addr_t v4;
        IP_ADDR4(&v4, 224, 0, 0, 251);
        mdns_send_buf(m, buf, len, &v4, MDNS_PORT);
    }
    if (m->cfg.has_ipv6) {
        ip_addr_t v6;
        ip_addr_copy_from_ip6(v6, m->v6_group);
        mdns_send_buf(m, buf, len, &v6, MDNS_PORT);
    }
}

static void mdns_recv(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr,
                      u16_t port)
{
    struct cp_mdns *m = arg;
    uint8_t in[1500];
    uint8_t out[1200];
    int unicast = 0;
    size_t rlen;

    (void)pcb;
    if (!p)
        return;
    if (p->tot_len >= 12 && p->tot_len <= sizeof(in)) {
        pbuf_copy_partial(p, in, p->tot_len, 0);
        if (m->logged < 40) { /* what the phone asks for and publishes after it joined */
            m->logged++;
            /* Counts only. */
            LOGD(TAG, "%s from the phone: %u bytes, %u questions, %u answers, %u authority, %u additional",
                 (in[2] & 0x80) ? "answer" : "question", (unsigned)p->tot_len, in[4] << 8 | in[5], in[6] << 8 | in[7],
                 in[8] << 8 | in[9], in[10] << 8 | in[11]);
        }
        struct cp_mdns_ctrl ctrl;
        memset(&ctrl, 0, sizeof(ctrl));
        if (m->cfg.on_ctrl && addr && cp_mdns_parse_ctrl(in, p->tot_len, &ctrl)) {
            if (ctrl.port) {
                ctrl.is_v6 = IP_IS_V6(addr) ? 1 : 0;
                if (ctrl.is_v6)
                    memcpy(ctrl.addr, ip_2_ip6(addr)->addr, 16);
                else
                    memcpy(ctrl.addr, &ip_2_ip4(addr)->addr, 4);
                m->cfg.on_ctrl(m->cfg.user, &ctrl);
            } else if ((rlen = cp_mdns_build_ctrl_query(ctrl.instance, out, sizeof(out))) > 0) {
                mdns_send_mcast(m, out, rlen);
            }
        }
        for (int i = -1; i < m->cfg.extra_count; i++) {
            rlen = i < 0 ? cp_mdns_handle_query(&m->cfg, in, p->tot_len, out, sizeof(out), &unicast)
                         : cp_mdns_handle_query_extra(&m->cfg, i, in, p->tot_len, out, sizeof(out), &unicast);
            if (rlen == 0)
                continue;
            if (unicast && addr && port)
                mdns_send_buf(m, out, rlen, addr, port);
            else
                mdns_send_mcast(m, out, rlen);
        }
    }
    pbuf_free(p);
}

struct cp_mdns *cp_mdns_start(struct netif *netif, const struct cp_mdns_cfg *cfg)
{
    struct cp_mdns *m;
    if (!netif || !cfg)
        return NULL;
    m = calloc(1, sizeof(*m));
    if (!m)
        return NULL;
    m->netif = netif;
    m->cfg = *cfg;
    if (!m->cfg.hostname[0])
        cp_mdns_sanitize_host(m->cfg.instance_name, m->cfg.hostname, sizeof(m->cfg.hostname));
    IP6_ADDR(&m->v6_group, PP_HTONL(0xff020000u), 0, 0, PP_HTONL(0x000000fbu));

    LOCK_TCPIP_CORE();
    if (m->cfg.has_ipv6 && mld6_joingroup_netif(netif, &m->v6_group) == ERR_OK)
        m->v6_joined = 1;
    m->pcb = udp_new_ip_type(IPADDR_TYPE_ANY);
    if (!m->pcb) {
        if (m->v6_joined)
            mld6_leavegroup_netif(netif, &m->v6_group);
        UNLOCK_TCPIP_CORE();
        LOGE(TAG, "no UDP PCB for mDNS");
        free(m);
        return NULL;
    }
    ip_set_option(m->pcb, SOF_REUSEADDR);
    udp_bind_netif(m->pcb, netif);
    if (udp_bind(m->pcb, IP_ANY_TYPE, MDNS_PORT) != ERR_OK) {
        udp_remove(m->pcb);
        if (m->v6_joined)
            mld6_leavegroup_netif(netif, &m->v6_group);
        UNLOCK_TCPIP_CORE();
        LOGE(TAG, "cannot bind mDNS UDP port 5353");
        free(m);
        return NULL;
    }
    udp_recv(m->pcb, mdns_recv, m);
    UNLOCK_TCPIP_CORE();

    LOGI(TAG, "mDNS responder up: '%s'._airplay._tcp.local. (%s.local:%u)", m->cfg.instance_name,
         m->cfg.hostname, (unsigned)m->cfg.port);
    for (int i = 0; i < m->cfg.extra_count; i++)
        LOGI(TAG, "mDNS also: '%s'.%s._tcp.local. (port %u, TXT %u bytes)", m->cfg.extra[i].instance,
             m->cfg.extra[i].service, (unsigned)m->cfg.extra[i].port, (unsigned)m->cfg.extra[i].txt_len);
    cp_mdns_announce(m);
    return m;
}

void cp_mdns_announce(struct cp_mdns *m)
{
    uint8_t out[1200];
    size_t rlen;
    if (!m || !m->pcb)
        return;
    rlen = cp_mdns_build_announce(&m->cfg, MDNS_TTL_DEFAULT, out, sizeof(out));
    LOCK_TCPIP_CORE();
    if (rlen > 0)
        mdns_send_mcast(m, out, rlen);
    for (int i = 0; i < m->cfg.extra_count; i++) {
        rlen = cp_mdns_build_announce_extra(&m->cfg, i, MDNS_TTL_DEFAULT, out, sizeof(out));
        if (rlen > 0)
            mdns_send_mcast(m, out, rlen);
        else
            LOGW(TAG, "[mdns.extra.too_big] '%s'.%s does not fit one packet: not announced", m->cfg.extra[i].instance,
                 m->cfg.extra[i].service);
    }
    UNLOCK_TCPIP_CORE();
}

void cp_mdns_browse_ctrl(struct cp_mdns *m)
{
    uint8_t out[64];
    size_t n = cp_mdns_build_ctrl_query(NULL, out, sizeof(out));
    if (!m || !m->pcb || n == 0)
        return;
    LOCK_TCPIP_CORE();
    mdns_send_mcast(m, out, n);
    UNLOCK_TCPIP_CORE();
}

void cp_mdns_stop(struct cp_mdns *m)
{
    uint8_t out[1200];
    size_t rlen;
    if (!m)
        return;
    rlen = cp_mdns_build_announce(&m->cfg, 0, out, sizeof(out));
    LOCK_TCPIP_CORE();
    if (m->pcb) {
        if (rlen > 0)
            mdns_send_mcast(m, out, rlen);
        for (int i = 0; i < m->cfg.extra_count; i++) {
            rlen = cp_mdns_build_announce_extra(&m->cfg, i, 0, out, sizeof(out));
            if (rlen > 0)
                mdns_send_mcast(m, out, rlen);
        }
        udp_recv(m->pcb, NULL, NULL);
        udp_remove(m->pcb);
        m->pcb = NULL;
    }
    if (m->v6_joined) {
        mld6_leavegroup_netif(m->netif, &m->v6_group);
        m->v6_joined = 0;
    }
    UNLOCK_TCPIP_CORE();
    free(m);
}
