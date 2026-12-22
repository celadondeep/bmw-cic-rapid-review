/*
 * Minimal Bluetooth SDP server & client for Wireless CarPlay iAP2.
 */
#include "bt_sdp.h"

#include <string.h>

#define SDP_ERROR_RSP 0x01u
#define SDP_SERVICE_SEARCH_REQ 0x02u
#define SDP_SERVICE_SEARCH_RSP 0x03u
#define SDP_SERVICE_ATTR_REQ 0x04u
#define SDP_SERVICE_ATTR_RSP 0x05u
#define SDP_SERVICE_SEARCH_ATTR_REQ 0x06u
#define SDP_SERVICE_SEARCH_ATTR_RSP 0x07u

#define IAP2_RECORD_HANDLE 0x00010001u

const uint8_t BT_UUID_IAP2_ACCESSORY[16] = {
    0x00, 0x00, 0x00, 0x00, 0xde, 0xca, 0xfa, 0xde,
    0xde, 0xca, 0xde, 0xaf, 0xde, 0xca, 0xca, 0xff,
};

const uint8_t BT_UUID_IAP2_IPHONE[16] = {
    0x00, 0x00, 0x00, 0x00, 0xde, 0xca, 0xfa, 0xde,
    0xde, 0xca, 0xde, 0xaf, 0xde, 0xca, 0xca, 0xfe,
};

static void put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static uint16_t get_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

/* ---- Data elements ---- */

struct elem {
    uint8_t type; /* 1 uint, 3 UUID, 6 sequence, ... */
    const uint8_t *data;
    size_t len;
};

/* Reads the element at p; returns the bytes it takes, 0 if it does not fit. */
static size_t elem_read(const uint8_t *p, size_t avail, struct elem *e)
{
    size_t h = 1;
    if (avail < 1)
        return 0;
    e->type = p[0] >> 3;
    switch (p[0] & 0x07u) {
    case 5:
        if (avail < 2)
            return 0;
        e->len = p[1];
        h = 2;
        break;
    case 6:
        if (avail < 3)
            return 0;
        e->len = get_be16(p + 1);
        h = 3;
        break;
    case 7:
        return 0; /* 32-bit lengths: nothing we exchange needs one */
    default:
        e->len = e->type == 0 ? 0 : (size_t)1 << (p[0] & 0x07u);
        break;
    }
    if (h + e->len > avail)
        return 0;
    e->data = p + h;
    return h + e->len;
}

/* ---- Our records: iAP2 (as catplay_bt/src/iap2.rs) and Device ID ---- */

#define PNP_RECORD_HANDLE 0x00010002u
#define RECORDS 2
static const uint32_t HANDLES[RECORDS] = {IAP2_RECORD_HANDLE, PNP_RECORD_HANDLE};

/* Attribute values, each one whole data element. */
static const uint8_t A_IAP2_CLASS[] = {0x35, 17, 0x1c, 0x00, 0x00, 0x00, 0x00, 0xde, 0xca, 0xfa,
                                       0xde, 0xde, 0xca, 0xde, 0xaf, 0xde, 0xca, 0xca, 0xff};
static const uint8_t A_IAP2_PROTO[] = {0x35, 12, 0x35, 3, 0x19, 0x01, 0x00, /* L2CAP */
                                       0x35, 5, 0x19, 0x00, 0x03, 0x08, BT_SDP_IAP2_SERVER_CH};
static const uint8_t A_BROWSE[] = {0x35, 3, 0x19, 0x10, 0x02};
static const uint8_t A_AVAIL[] = {0x08, 0xff};
static const uint8_t A_IAP2_PROFILE[] = {0x35, 8, 0x35, 6, 0x19, 0x11, 0x01, 0x09, 0x01, 0x02};
static const uint8_t A_IAP2_NAME[] = {0x25, 12, 'W', 'i', 'r', 'e', 'l', 'e', 's', 's', ' ', 'i', 'A', 'P'};
static const uint8_t A_PNP_CLASS[] = {0x35, 3, 0x19, 0x12, 0x00};
static const uint8_t A_PNP_PROFILE[] = {0x35, 8, 0x35, 6, 0x19, 0x12, 0x00, 0x09, 0x01, 0x03};
static const uint8_t A_PNP_SPEC[] = {0x09, 0x01, 0x03};    /* Device ID 1.3 */
static const uint8_t A_PNP_VENDOR[] = {0x09, 0x0b, 0xda};  /* the adapter's own USB ids: Realtek, */
static const uint8_t A_PNP_PRODUCT[] = {0x09, 0xc8, 0x20}; /* RTL8821CU */
static const uint8_t A_PNP_VERSION[] = {0x09, 0x01, 0x00};
static const uint8_t A_PNP_PRIMARY[] = {0x28, 0x01};
static const uint8_t A_PNP_SOURCE[] = {0x09, 0x00, 0x02};  /* vendor id from the USB Implementers Forum */

struct attr {
    uint16_t id;
    const uint8_t *val;
    size_t len;
};
#define A(id, v) {id, v, sizeof(v)}
static const struct attr IAP2_ATTRS[] = {
    A(0x0001, A_IAP2_CLASS), A(0x0004, A_IAP2_PROTO),   A(0x0005, A_BROWSE),
    A(0x0008, A_AVAIL),      A(0x0009, A_IAP2_PROFILE), A(0x0100, A_IAP2_NAME),
};
static const struct attr PNP_ATTRS[] = {
    A(0x0001, A_PNP_CLASS),   A(0x0005, A_BROWSE),      A(0x0009, A_PNP_PROFILE),
    A(0x0200, A_PNP_SPEC),    A(0x0201, A_PNP_VENDOR),  A(0x0202, A_PNP_PRODUCT),
    A(0x0203, A_PNP_VERSION), A(0x0204, A_PNP_PRIMARY), A(0x0205, A_PNP_SOURCE),
};

/* Is attribute id in the request's AttributeIDList (uint16 ids and uint32 ranges)? */
static int attr_wanted(const struct elem *ids, uint16_t id)
{
    size_t o = 0, n;
    struct elem e;
    while ((n = elem_read(ids->data + o, ids->len - o, &e)) != 0) {
        if (e.type == 1 && e.len == 2 && get_be16(e.data) == id)
            return 1;
        if (e.type == 1 && e.len == 4 && id >= get_be16(e.data) && id <= get_be16(e.data + 2))
            return 1;
        o += n;
    }
    return 0;
}

/* The wanted attributes of record r as one sequence. Both records are under 256 bytes. */
static size_t build_record(int r, const struct elem *ids, uint8_t *out)
{
    const struct attr *a = r == 0 ? IAP2_ATTRS : PNP_ATTRS;
    size_t n = r == 0 ? sizeof(IAP2_ATTRS) / sizeof(a[0]) : sizeof(PNP_ATTRS) / sizeof(a[0]);
    size_t o = 2;
    if (attr_wanted(ids, 0x0000)) { /* ServiceRecordHandle */
        static const uint8_t h[4] = {0x09, 0x00, 0x00, 0x0a}; /* id 0x0000, then a uint32 */
        memcpy(out + o, h, 4);
        put_be32(out + o + 4, HANDLES[r]);
        o += 8;
    }
    for (size_t i = 0; i < n; i++) {
        if (!attr_wanted(ids, a[i].id))
            continue;
        out[o++] = 0x09;
        put_be16(out + o, a[i].id);
        memcpy(out + o + 2, a[i].val, a[i].len);
        o += 2 + a[i].len;
    }
    out[0] = 0x35;
    out[1] = (uint8_t)(o - 2);
    return o;
}

/* A record matches a search pattern when it contains every UUID of it. */
static int record_matches(int r, const struct elem *pattern)
{
    static const uint8_t base[12] = {0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0x80, 0x5f, 0x9b, 0x34, 0xfb};
    size_t o = 0, n;
    int uuids = 0;
    struct elem e;
    while ((n = elem_read(pattern->data + o, pattern->len - o, &e)) != 0) {
        uint32_t u = 0;
        int is_short = 1, ok;
        o += n;
        if (e.type != 3)
            return 0;
        if (e.len == 2)
            u = get_be16(e.data);
        else if (e.len == 4)
            u = ((uint32_t)get_be16(e.data) << 16) | get_be16(e.data + 2);
        else if (e.len == 16 && memcmp(e.data + 4, base, 12) == 0)
            u = ((uint32_t)get_be16(e.data) << 16) | get_be16(e.data + 2);
        else
            is_short = 0;
        if (r == 0)
            ok = is_short ? (u == 0x0100 || u == 0x0003 || u == 0x1101 || u == 0x1002)
                          : (e.len == 16 && memcmp(e.data, BT_UUID_IAP2_ACCESSORY, 16) == 0);
        else
            ok = is_short && (u == 0x1200 || u == 0x1002);
        if (!ok)
            return 0;
        uuids++;
    }
    return uuids > 0;
}

static size_t sdp_error(uint8_t *out, uint16_t tid, uint16_t code)
{
    out[0] = SDP_ERROR_RSP;
    put_be16(out + 1, tid);
    put_be16(out + 3, 2);
    put_be16(out + 5, code);
    return 7;
}

size_t bt_sdp_server_handle(const uint8_t *req, size_t req_len, uint8_t *out, size_t out_cap)
{
    struct elem pattern = {0, NULL, 0}, ids = {0, NULL, 0};
    uint8_t list[640];
    size_t list_len = 0, o = 0, n;

    if (!req || !out || req_len < 5 || out_cap < 64)
        return 0;
    uint8_t pdu = req[0];
    uint16_t tid = get_be16(req + 1);
    size_t plen = get_be16(req + 3);
    const uint8_t *p = req + 5;
    if (plen + 5u > req_len)
        return sdp_error(out, tid, 0x0004); /* invalid PDU size */

    if (pdu != SDP_SERVICE_SEARCH_REQ && pdu != SDP_SERVICE_ATTR_REQ && pdu != SDP_SERVICE_SEARCH_ATTR_REQ)
        return sdp_error(out, tid, 0x0003); /* invalid request syntax */
    int only = -1;
    if (pdu == SDP_SERVICE_ATTR_REQ) {
        if (plen < 4)
            return sdp_error(out, tid, 0x0003);
        uint32_t h = ((uint32_t)get_be16(p) << 16) | get_be16(p + 2);
        for (int r = 0; r < RECORDS; r++)
            if (HANDLES[r] == h)
                only = r;
        if (only < 0)
            return sdp_error(out, tid, 0x0002); /* invalid service record handle */
        o = 4;
    } else {
        if (!(n = elem_read(p, plen, &pattern)) || pattern.type != 6)
            return sdp_error(out, tid, 0x0003);
        o = n;
    }
    if (o + 2 > plen)
        return sdp_error(out, tid, 0x0003);
    size_t max = get_be16(p + o); /* MaximumServiceRecordCount or MaximumAttributeByteCount */
    o += 2;

    if (pdu == SDP_SERVICE_SEARCH_REQ) {
        unsigned count = 0;
        for (int r = 0; r < RECORDS; r++) {
            if (count < max && record_matches(r, &pattern)) {
                put_be32(out + 9 + 4 * count, HANDLES[r]);
                count++;
            }
        }
        put_be16(out + 5, (uint16_t)count);
        put_be16(out + 7, (uint16_t)count);
        o = 9 + 4 * count;
        out[o++] = 0; /* no continuation */
        out[0] = SDP_SERVICE_SEARCH_RSP;
        put_be16(out + 1, tid);
        put_be16(out + 3, (uint16_t)(o - 5));
        return o;
    }

    if (!(n = elem_read(p + o, plen - o, &ids)) || ids.type != 6 || max < 7)
        return sdp_error(out, tid, 0x0003);
    o += n;
    /* Continuation state: ours is the 2-byte offset into the list, which is the same each time it is built. */
    size_t from = 0;
    if (o < plen && p[o] == 2 && o + 3 <= plen)
        from = get_be16(p + o + 1);
    else if (o < plen && p[o] != 0)
        return sdp_error(out, tid, 0x0005); /* invalid continuation state */

    if (only >= 0) {
        list_len = build_record(only, &ids, list);
    } else {
        list_len = 3; /* a sequence with a 16-bit length: two records can pass 255 bytes */
        for (int r = 0; r < RECORDS; r++)
            if (record_matches(r, &pattern))
                list_len += build_record(r, &ids, list + list_len);
        list[0] = 0x36;
        put_be16(list + 1, (uint16_t)(list_len - 3));
    }
    if (from > list_len)
        return sdp_error(out, tid, 0x0005);
    size_t part = list_len - from;
    if (part > max)
        part = max;
    if (part > out_cap - 10)
        part = out_cap - 10;
    out[0] = pdu == SDP_SERVICE_ATTR_REQ ? SDP_SERVICE_ATTR_RSP : SDP_SERVICE_SEARCH_ATTR_RSP;
    put_be16(out + 1, tid);
    put_be16(out + 5, (uint16_t)part);
    memcpy(out + 7, list + from, part);
    o = 7 + part;
    if (from + part < list_len) {
        out[o++] = 2;
        put_be16(out + o, (uint16_t)(from + part));
        o += 2;
    } else {
        out[o++] = 0;
    }
    put_be16(out + 3, (uint16_t)(o - 5));
    return o;
}

size_t bt_sdp_client_build_iap2_req(uint16_t tid, uint8_t *out, size_t out_cap)
{
    size_t o = 5;
    if (!out || out_cap < 40)
        return 0;

    /* ServiceSearchPattern: DES { UUID128(BT_UUID_IAP2_IPHONE) } */
    out[o++] = 0x35;
    out[o++] = 17;
    out[o++] = 0x1c;
    memcpy(out + o, BT_UUID_IAP2_IPHONE, 16);
    o += 16;

    /* MaximumAttributeByteCount */
    put_be16(out + o, 512);
    o += 2;

    /* AttributeIDList: DES { uint16 0x0004 (ProtocolDescriptorList) } */
    out[o++] = 0x35;
    out[o++] = 3;
    out[o++] = 0x09;
    put_be16(out + o, 0x0004);
    o += 2;

    /* ContinuationState = 0 */
    out[o++] = 0;

    out[0] = SDP_SERVICE_SEARCH_ATTR_REQ;
    put_be16(out + 1, tid);
    put_be16(out + 3, (uint16_t)(o - 5));
    return o;
}

/* Recursively scans SDP Data Elements for DES { UUID16(0x0003), uint8(ch) }. */
static int scan_rfcomm_ch(const uint8_t *p, size_t len)
{
    size_t i = 0;
    while (i < len) {
        uint8_t hdr = p[i++];
        uint8_t type = hdr >> 3;
        uint8_t sz_idx = hdr & 0x07u;
        size_t elen = 0;

        if (type == 0)
            continue;
        if (sz_idx <= 4) {
            elen = (size_t)1u << sz_idx;
        } else if (sz_idx == 5) {
            if (i + 1 > len)
                return -1;
            elen = p[i++];
        } else if (sz_idx == 6) {
            if (i + 2 > len)
                return -1;
            elen = get_be16(p + i);
            i += 2;
        } else {
            if (i + 4 > len)
                return -1;
            elen = ((size_t)p[i] << 24) | ((size_t)p[i + 1] << 16) | ((size_t)p[i + 2] << 8) |
                   p[i + 3];
            i += 4;
        }
        if (i + elen > len)
            return -1;

        /* DES (type 6): check if it is { UUID16(0x0003), uint8(ch) } or recurse. */
        if (type == 6) {
            if (elen >= 5 && p[i] == 0x19 && get_be16(p + i + 1) == 0x0003u && p[i + 3] == 0x08) {
                int ch = p[i + 4];
                if (ch >= 1 && ch <= 30)
                    return ch;
            }
            int nested = scan_rfcomm_ch(p + i, elen);
            if (nested > 0)
                return nested;
        }
        i += elen;
    }
    return -1;
}

int bt_sdp_client_parse_rfcomm_ch(const uint8_t *rsp, size_t rsp_len)
{
    if (!rsp || rsp_len < 7 || rsp[0] != SDP_SERVICE_SEARCH_ATTR_RSP)
        return -1;
    uint16_t plen = get_be16(rsp + 3);
    if ((size_t)plen + 5u > rsp_len || plen < 3)
        return -1;
    uint16_t list_bytes = get_be16(rsp + 5);
    if ((size_t)list_bytes + 2u > plen)
        return -1;
    return scan_rfcomm_ch(rsp + 7, list_bytes);
}
