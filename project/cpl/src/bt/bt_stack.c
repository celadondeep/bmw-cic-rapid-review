/*
 * Minimal Classic BR/EDR Bluetooth stack (HCI + SSP + L2CAP + SDP + RFCOMM).
 */
#include "bt_stack.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "bt_l2cap.h"
#include "bt_rfcomm.h"
#include "bt_rtl_fw.h"
#include "bt_sdp.h"
#include "cp_log.h"

#define TAG "bt-stack"

#define BT_MAX_BONDS 16
#define BT_ACL_REASS_MAX 2048
#define RETIRED_MAX 64

/* HCI opcodes */
#define HCI_OP_CREATE_CONN 0x0405u
#define HCI_OP_DISCONNECT 0x0406u
#define HCI_OP_ACCEPT_CONN 0x0409u
#define HCI_OP_LINK_KEY_REPLY 0x040bu
#define HCI_OP_LINK_KEY_NEG_REPLY 0x040cu
#define HCI_OP_AUTH_REQUESTED 0x0411u
#define HCI_OP_SET_CONN_ENCRYPT 0x0413u
#define HCI_OP_IO_CAP_REPLY 0x042bu
#define HCI_OP_USER_CFM_REPLY 0x042cu
#define HCI_OP_PIN_CODE_NEG_REPLY 0x040eu
#define HCI_OP_WRITE_DEF_LINK_POLICY 0x080fu
#define HCI_OP_SET_EVENT_MASK 0x0c01u
#define HCI_OP_RESET 0x0c03u
#define HCI_OP_WRITE_LOCAL_NAME 0x0c13u
#define HCI_OP_WRITE_SCAN_ENABLE 0x0c1au
#define HCI_OP_WRITE_CLASS_OF_DEV 0x0c24u
#define HCI_OP_WRITE_EIR 0x0c52u
#define HCI_OP_WRITE_SSP_MODE 0x0c56u
#define HCI_OP_READ_BUFFER_SIZE 0x1005u
#define HCI_OP_READ_BD_ADDR 0x1009u

/* HCI event codes */
#define HCI_EVT_CONN_COMPLETE 0x03u
#define HCI_EVT_CONN_REQUEST 0x04u
#define HCI_EVT_DISCONN_COMPLETE 0x05u
#define HCI_EVT_AUTH_COMPLETE 0x06u
#define HCI_EVT_ENCRYPT_CHANGE 0x08u
#define HCI_EVT_CMD_COMPLETE 0x0eu
#define HCI_EVT_CMD_STATUS 0x0fu
#define HCI_EVT_NUM_COMP_PKTS 0x13u
#define HCI_EVT_PIN_CODE_REQ 0x16u
#define HCI_EVT_LINK_KEY_REQ 0x17u
#define HCI_EVT_LINK_KEY_NOTIFY 0x18u
#define HCI_EVT_IO_CAP_REQ 0x31u
#define HCI_EVT_IO_CAP_RSP 0x32u
#define HCI_EVT_USER_CFM_REQ 0x33u
#define HCI_EVT_SSP_COMPLETE 0x36u

/* CarPlay accessory EIR UUID ec884348-cd41-40a2-9727-575d50bf1fd3 in little-endian wire order. */
static const uint8_t CARPLAY_EIR_UUID_LE[16] = {
    0xd3, 0x1f, 0xbf, 0x50, 0x5d, 0x57, 0x27, 0x97,
    0xa2, 0x40, 0x41, 0xcd, 0x48, 0x43, 0x88, 0xec,
};

/* The phone opens iAP2 itself after pairing, or we do: this long after the link is encrypted, then again. */
#define IAP2_OPEN_AFTER_MS 3000
#define IAP2_OPEN_AGAIN_MS 5000
#define IAP2_OPEN_TRIES 4
#define PAGE_AGAIN_MS 4000      /* a call that failed is made again: the first PAGE_OFTEN times after this, then */
#define PAGE_SELDOM_MS 30000    /* after this. The phone may be away, or still hold a link that we lost. */
#define PAGE_OFTEN 8

struct bt_bond {
    uint8_t addr[6]; /* MSB first (AA:BB:CC:DD:EE:FF) */
    uint8_t key[16];
    uint8_t key_type;
    int manual_disconnect;
};

struct bt_stack {
    struct bt_hci_usb *usb;
    struct bt_stack_cfg cfg;
    char local_name[64];
    char state_dir[256];

    uint8_t bd_addr[6]; /* MSB first */
    char mac_text[18];
    uint16_t acl_mtu;

    pthread_mutex_t cmd_lock;
    pthread_mutex_t lock;
    pthread_cond_t init_cond;
    volatile int stop;
    int running;
    pthread_t evt_thread;
    pthread_t acl_thread;

    /* Synchronous init command waiter */
    int wait_cmd_op;
    int wait_cmd_done;
    uint8_t wait_rp[32];
    size_t wait_rp_len;

    /* Bond table */
    struct bt_bond bonds[BT_MAX_BONDS];
    int nbonds;

    /* Active ACL connection + L2CAP / SDP / RFCOMM */
    int connected;
    int paging;
    int outgoing;
    uint16_t acl_handle;
    uint8_t peer_addr[6]; /* MSB first */
    char peer_mac[18];
    struct bt_l2cap *l2cap;
    struct bt_rfcomm *rfcomm;
    uint16_t sdp_cid;
    uint16_t rfcomm_cid;
    uint16_t sdp_tid;
    int target_rfcomm_ch;
    int64_t iap2_open_at; /* when to look for the phone's iAP2 service ourselves, 0: not */
    int iap2_open_tries;
    int64_t page_at; /* when to call the phone again, 0: not */
    int page_fails, page_force;

    /* Held for all of the above: the event and ACL threads, and whoever writes to the RFCOMM stream. Recursive: an
     * incoming frame's answer is sent from inside its handler. It also keeps ACL writes one at a time. */
    pthread_mutex_t link_lock;
    /* Sessions whose stream was handed out: iAP2's thread may still be in it when the link goes, so they are only
     * freed at bt_stack_stop, which the callers reach after stopping iAP2. */
    struct bt_rfcomm *retired[RETIRED_MAX];
    int nretired;
    int rfcomm_handed_out;

    /* ACL L2CAP reassembly buffer */
    uint8_t reass[BT_ACL_REASS_MAX];
    size_t reass_len;
    size_t reass_need;
};

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void fmt_mac(const uint8_t addr[6], char out[18])
{
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X", addr[0], addr[1], addr[2], addr[3], addr[4],
             addr[5]);
}

static void bd_from_le(const uint8_t le[6], uint8_t msb[6])
{
    for (int i = 0; i < 6; i++)
        msb[i] = le[5 - i];
}

static void bd_to_le(const uint8_t msb[6], uint8_t le[6])
{
    for (int i = 0; i < 6; i++)
        le[i] = msb[5 - i];
}

static int parse_mac(const char *s, uint8_t out[6])
{
    unsigned b[6];
    if (!s || sscanf(s, "%2x:%2x:%2x:%2x:%2x:%2x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6)
        return -1;
    for (int i = 0; i < 6; i++)
        out[i] = (uint8_t)b[i];
    return 0;
}

/* ---- Bond persistence ---- */

static void bonds_load(struct bt_stack *bt)
{
    char path[300];
    FILE *f;
    char line[160];
    if (!bt->state_dir[0])
        return;
    snprintf(path, sizeof(path), "%s/bt_bonds.txt", bt->state_dir);
    f = fopen(path, "r");
    if (!f)
        return;
    while (fgets(line, sizeof(line), f) && bt->nbonds < BT_MAX_BONDS) {
        char mstr[24], kstr[40];
        unsigned ktype = 0;
        if (sscanf(line, "%23s %39s %u", mstr, kstr, &ktype) != 3 || strlen(kstr) != 32)
            continue;
        struct bt_bond b;
        memset(&b, 0, sizeof(b));
        if (parse_mac(mstr, b.addr) != 0)
            continue;
        int ok = 1;
        for (int i = 0; i < 16; i++) {
            unsigned v = 0;
            if (sscanf(kstr + i * 2, "%2x", &v) != 1) {
                ok = 0;
                break;
            }
            b.key[i] = (uint8_t)v;
        }
        if (!ok)
            continue;
        b.key_type = (uint8_t)ktype;
        bt->bonds[bt->nbonds++] = b;
    }
    fclose(f);
    if (bt->nbonds > 0)
        LOGI(TAG, "loaded %d bonded Bluetooth device(s)", bt->nbonds);
}

static void bonds_save_locked(struct bt_stack *bt)
{
    char path[300];
    FILE *f;
    if (!bt->state_dir[0])
        return;
    mkdir(bt->state_dir, 0755);
    snprintf(path, sizeof(path), "%s/bt_bonds.txt", bt->state_dir);
    f = fopen(path, "w");
    if (!f) {
        LOGW(TAG, "cannot write %s", path);
        return;
    }
    for (int i = 0; i < bt->nbonds; i++) {
        char m[18];
        fmt_mac(bt->bonds[i].addr, m);
        fprintf(f, "%s ", m);
        for (int j = 0; j < 16; j++)
            fprintf(f, "%02x", bt->bonds[i].key[j]);
        fprintf(f, " %u\n", (unsigned)bt->bonds[i].key_type);
    }
    fclose(f);
}

static struct bt_bond *bond_find_locked(struct bt_stack *bt, const uint8_t addr[6])
{
    for (int i = 0; i < bt->nbonds; i++)
        if (memcmp(bt->bonds[i].addr, addr, 6) == 0)
            return &bt->bonds[i];
    return NULL;
}

static void bond_put_locked(struct bt_stack *bt, const uint8_t addr[6], const uint8_t key[16],
                            uint8_t key_type)
{
    struct bt_bond *b = bond_find_locked(bt, addr);
    if (b) {
        memcpy(b->key, key, 16);
        b->key_type = key_type;
        b->manual_disconnect = 0;
        /* Move to index 0 (most recently used). */
        struct bt_bond tmp = *b;
        int idx = (int)(b - bt->bonds);
        if (idx > 0) {
            memmove(&bt->bonds[1], &bt->bonds[0], (size_t)idx * sizeof(bt->bonds[0]));
            bt->bonds[0] = tmp;
        }
    } else {
        if (bt->nbonds < BT_MAX_BONDS)
            bt->nbonds++;
        if (bt->nbonds > 1)
            memmove(&bt->bonds[1], &bt->bonds[0], (size_t)(bt->nbonds - 1) * sizeof(bt->bonds[0]));
        memset(&bt->bonds[0], 0, sizeof(bt->bonds[0]));
        memcpy(bt->bonds[0].addr, addr, 6);
        memcpy(bt->bonds[0].key, key, 16);
        bt->bonds[0].key_type = key_type;
    }
    bonds_save_locked(bt);
}

/* The phone no longer has this key (it was told to forget us): the next connection must pair anew. */
static void bond_drop_locked(struct bt_stack *bt, const uint8_t addr[6])
{
    struct bt_bond *b = bond_find_locked(bt, addr);
    if (!b)
        return;
    int idx = (int)(b - bt->bonds);
    memmove(b, b + 1, (size_t)(bt->nbonds - 1 - idx) * sizeof(*b));
    bt->nbonds--;
    bonds_save_locked(bt);
}

/* ---- HCI command helpers ---- */

static int hci_send_cmd(struct bt_stack *bt, uint16_t opcode, const void *params, uint8_t plen)
{
    uint8_t buf[258];
    buf[0] = (uint8_t)(opcode & 0xffu);
    buf[1] = (uint8_t)(opcode >> 8);
    buf[2] = plen;
    if (plen && params)
        memcpy(buf + 3, params, plen);
    pthread_mutex_lock(&bt->cmd_lock);
    int rc = bt->usb->send_cmd(bt->usb, buf, (size_t)plen + 3u);
    pthread_mutex_unlock(&bt->cmd_lock);
    return rc;
}

static int hci_cmd_sync(struct bt_stack *bt, uint16_t opcode, const void *params, uint8_t plen,
                        uint8_t *rp, size_t rp_cap, int timeout_ms)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts.tv_sec += timeout_ms / 1000;
    ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&bt->lock);
    bt->wait_cmd_op = (int)opcode;
    bt->wait_cmd_done = 0;
    bt->wait_rp_len = 0;
    pthread_mutex_unlock(&bt->lock);

    if (hci_send_cmd(bt, opcode, params, plen) != 0)
        return -1;

    pthread_mutex_lock(&bt->lock);
    while (!bt->wait_cmd_done && !bt->stop) {
        if (pthread_cond_timedwait(&bt->init_cond, &bt->lock, &ts) != 0)
            break;
    }
    int ok = bt->wait_cmd_done;
    size_t got = bt->wait_rp_len;
    if (ok && rp && rp_cap) {
        size_t c = got < rp_cap ? got : rp_cap;
        memcpy(rp, bt->wait_rp, c);
    }
    bt->wait_cmd_op = -1;
    pthread_mutex_unlock(&bt->lock);
    return ok ? (int)got : -1;
}

/* ---- ACL TX fragmentation ---- */

static int acl_tx_l2cap(void *user, const uint8_t *pdu, size_t len)
{
    struct bt_stack *bt = user;
    uint16_t handle = bt->acl_handle;
    size_t mtu = bt->acl_mtu ? bt->acl_mtu : 672u;
    size_t off = 0;

    if (!bt->connected)
        return -1;

    while (off < len) {
        uint8_t pkt[1032];
        size_t chunk = len - off;
        if (chunk > mtu)
            chunk = mtu;
        if (chunk > sizeof(pkt) - 4u)
            chunk = sizeof(pkt) - 4u;
        /* PB=0x02 (first auto-flushable) on first fragment, PB=0x01 (continuation) after. */
        uint16_t h = (uint16_t)((handle & 0x0fffu) | ((off == 0 ? 2u : 1u) << 12));
        pkt[0] = (uint8_t)(h & 0xffu);
        pkt[1] = (uint8_t)(h >> 8);
        pkt[2] = (uint8_t)(chunk & 0xffu);
        pkt[3] = (uint8_t)(chunk >> 8);
        memcpy(pkt + 4, pdu + off, chunk);
        if (bt->usb->send_acl(bt->usb, pkt, chunk + 4u) != 0)
            return -1;
        off += chunk;
    }
    return 0;
}

/* ---- RFCOMM + L2CAP callbacks ---- */

static int rfcomm_l2cap_tx(void *user, const uint8_t *frame, size_t len)
{
    struct bt_stack *bt = user;
    pthread_mutex_lock(&bt->link_lock);
    int rc = bt->l2cap && bt->rfcomm_cid ? bt_l2cap_send(bt->l2cap, bt->rfcomm_cid, frame, len) : -1;
    pthread_mutex_unlock(&bt->link_lock);
    return rc;
}

/* Ends the RFCOMM session of a link that is gone or replaced. */
static void rfcomm_drop(struct bt_stack *bt)
{
    if (!bt->rfcomm)
        return;
    bt_rfcomm_link_down(bt->rfcomm); /* its readers and writers get -1 from here on */
    if (!bt->rfcomm_handed_out)
        bt_rfcomm_destroy(bt->rfcomm);
    else if (bt->nretired < RETIRED_MAX)
        bt->retired[bt->nretired++] = bt->rfcomm;
    /* else: leaked rather than freed under a reader */
    bt->rfcomm = NULL;
    bt->rfcomm_handed_out = 0;
}

static void on_rfcomm_ready(void *user, struct cp_stream *stream)
{
    struct bt_stack *bt = user;
    bt->rfcomm_handed_out = 1;
    bt->iap2_open_at = 0;
    if (bt->cfg.on_rfcomm_ready)
        bt->cfg.on_rfcomm_ready(bt->cfg.user, stream, bt->peer_mac);
}

static void on_rfcomm_closed(void *user)
{
    struct bt_stack *bt = user;
    if (bt->cfg.on_rfcomm_closed)
        bt->cfg.on_rfcomm_closed(bt->cfg.user, bt->peer_mac);
}

static void on_l2cap_open(void *user, uint16_t lcid, uint16_t psm, int initiator)
{
    struct bt_stack *bt = user;
    if (psm == BT_L2CAP_PSM_SDP && initiator) {
        uint8_t req[64];
        bt->sdp_cid = lcid;
        size_t n = bt_sdp_client_build_iap2_req(++bt->sdp_tid, req, sizeof(req));
        if (n > 0) {
            LOGI(TAG, "querying iPhone SDP for iAP2 RFCOMM channel");
            (void)bt_l2cap_send(bt->l2cap, lcid, req, n);
        }
    } else if (psm == BT_L2CAP_PSM_RFCOMM) {
        struct bt_rfcomm_ops rops;
        rops.tx = rfcomm_l2cap_tx;
        rops.on_ready = on_rfcomm_ready;
        rops.on_closed = on_rfcomm_closed;
        rops.user = bt;
        rfcomm_drop(bt);
        bt->iap2_open_at = 0;
        bt->rfcomm_cid = lcid;
        bt->rfcomm = bt_rfcomm_create(initiator, &rops);
        if (bt->rfcomm && initiator && bt->target_rfcomm_ch > 0) {
            LOGI(TAG, "opening RFCOMM to iPhone channel %d", bt->target_rfcomm_ch);
            (void)bt_rfcomm_connect(bt->rfcomm, (uint8_t)bt->target_rfcomm_ch);
        }
    }
}

static void on_l2cap_data(void *user, uint16_t lcid, uint16_t psm, const uint8_t *data, size_t len)
{
    struct bt_stack *bt = user;
    if (psm == BT_L2CAP_PSM_SDP) {
        if (lcid == bt->sdp_cid && len > 0 && data[0] == 0x07u) {
            int ch = bt_sdp_client_parse_rfcomm_ch(data, len);
            LOGI(TAG, "SDP client found iPhone iAP2 RFCOMM channel=%d", ch);
            bt_l2cap_disconnect(bt->l2cap, lcid);
            bt->sdp_cid = 0;
            if (ch > 0 && !bt->rfcomm) { /* unless the phone opened its own meanwhile */
                bt->target_rfcomm_ch = ch;
                (void)bt_l2cap_connect(bt->l2cap, BT_L2CAP_PSM_RFCOMM);
            }
        } else {
            uint8_t rsp[672];
            size_t rlen = bt_sdp_server_handle(data, len, rsp, sizeof(rsp));
            char hex[3 * 40 + 1] = "";
            for (size_t i = 0; i < len && i < 40; i++)
                snprintf(hex + 3 * i, 4, "%02x ", data[i]);
            LOGI(TAG, "SDP request (%u bytes): %s-> answer 0x%02x, %u bytes", (unsigned)len, hex,
                 rlen ? rsp[0] : 0, (unsigned)rlen);
            if (rlen > 0)
                (void)bt_l2cap_send(bt->l2cap, lcid, rsp, rlen);
        }
    } else if (psm == BT_L2CAP_PSM_RFCOMM && bt->rfcomm) {
        bt_rfcomm_input(bt->rfcomm, data, len);
    }
}

static void on_l2cap_close(void *user, uint16_t lcid, uint16_t psm)
{
    struct bt_stack *bt = user;
    if (psm == BT_L2CAP_PSM_RFCOMM && lcid == bt->rfcomm_cid) {
        bt->rfcomm_cid = 0;
        if (bt->rfcomm)
            bt_rfcomm_link_down(bt->rfcomm);
    } else if (lcid == bt->sdp_cid) {
        bt->sdp_cid = 0;
    }
}

static void reset_link_state(struct bt_stack *bt)
{
    int had_rf = bt->rfcomm != NULL;
    char peer[18];
    snprintf(peer, sizeof(peer), "%s", bt->peer_mac);
    bt->connected = 0;
    bt->paging = 0;
    bt->outgoing = 0;
    bt->acl_handle = 0;
    bt->sdp_cid = 0;
    bt->rfcomm_cid = 0;
    bt->target_rfcomm_ch = 0;
    bt->iap2_open_at = 0;
    bt->iap2_open_tries = 0;
    bt->reass_len = 0;
    bt->reass_need = 0;
    rfcomm_drop(bt);
    if (bt->l2cap) {
        bt_l2cap_destroy(bt->l2cap);
        bt->l2cap = NULL;
    }
    if (had_rf && bt->cfg.on_rfcomm_closed)
        bt->cfg.on_rfcomm_closed(bt->cfg.user, peer);
}

/* ---- HCI event handler ---- */

static void handle_hci_event(struct bt_stack *bt, const uint8_t *evt, size_t len)
{
    if (len < 2)
        return;
    uint8_t code = evt[0];
    size_t plen = evt[1];
    if (plen + 2u > len)
        return;
    const uint8_t *p = evt + 2;

    if (code == HCI_EVT_CMD_COMPLETE && plen >= 3) {
        uint16_t op = le16(p + 1);
        if (plen >= 4 && p[3] != 0 && op != 0)
            LOGW(TAG, "HCI command 0x%04x failed (status=0x%02x)", (unsigned)op, (unsigned)p[3]);
        pthread_mutex_lock(&bt->lock);
        if (bt->wait_cmd_op == (int)op) {
            size_t rlen = plen - 3u;
            if (rlen > sizeof(bt->wait_rp))
                rlen = sizeof(bt->wait_rp);
            if (rlen)
                memcpy(bt->wait_rp, p + 3, rlen);
            bt->wait_rp_len = rlen;
            bt->wait_cmd_done = 1;
            pthread_cond_broadcast(&bt->init_cond);
        }
        pthread_mutex_unlock(&bt->lock);
    } else if (code == HCI_EVT_CONN_REQUEST && plen >= 10) {
        uint8_t p_le[6];
        memcpy(p_le, p, 6);
        LOGI(TAG, "incoming BT connection (link_type=%u)", (unsigned)p[9]);
        bt->outgoing = 0; /* also when our own call is on its way: this one comes first */
        uint8_t reply[7];
        memcpy(reply, p_le, 6);
        reply[6] = 0x01; /* remain peripheral */
        (void)hci_send_cmd(bt, HCI_OP_ACCEPT_CONN, reply, sizeof(reply));
    } else if (code == HCI_EVT_CONN_COMPLETE && plen >= 11) {
        uint8_t status = p[0];
        uint16_t handle = le16(p + 1) & 0x0fffu;
        uint8_t p_msb[6];
        bd_from_le(p + 3, p_msb);
        char m[18];
        fmt_mac(p_msb, m);
        int ours = bt->paging && bt->outgoing;
        bt->paging = 0;
        if (status != 0) {
            LOGW(TAG, "BT connection failed (status=0x%02x)", (unsigned)status);
            if (!bt->connected)
                bt->outgoing = 0;
            if (ours && !bt->connected)
                bt->page_at = mono_ms() + (++bt->page_fails <= PAGE_OFTEN ? PAGE_AGAIN_MS : PAGE_SELDOM_MS);
            return;
        }
        bt->page_at = 0;
        bt->page_fails = 0;
        LOGI(TAG, "BT ACL connected handle=0x%04x (%s)", (unsigned)handle,
             bt->outgoing ? "outgoing" : "incoming");
        bt->connected = 1;
        bt->acl_handle = handle;
        memcpy(bt->peer_addr, p_msb, 6);
        snprintf(bt->peer_mac, sizeof(bt->peer_mac), "%s", m);
        struct bt_l2cap_ops lops;
        lops.acl_tx = acl_tx_l2cap;
        lops.on_open = on_l2cap_open;
        lops.on_data = on_l2cap_data;
        lops.on_close = on_l2cap_close;
        lops.user = bt;
        if (bt->l2cap)
            bt_l2cap_destroy(bt->l2cap);
        bt->l2cap = bt_l2cap_create(&lops);
        if (bt->outgoing) {
            uint8_t h[2] = {(uint8_t)(handle & 0xffu), (uint8_t)(handle >> 8)};
            (void)hci_send_cmd(bt, HCI_OP_AUTH_REQUESTED, h, 2);
        }
    } else if (code == HCI_EVT_DISCONN_COMPLETE && plen >= 4) {
        uint16_t handle = le16(p + 1) & 0x0fffu;
        LOGI(TAG, "BT ACL disconnected handle=0x%04x reason=0x%02x", (unsigned)handle,
             (unsigned)p[3]);
        if (bt->connected && handle == bt->acl_handle)
            reset_link_state(bt);
    } else if (code == HCI_EVT_AUTH_COMPLETE && plen >= 3) {
        uint8_t status = p[0];
        uint16_t handle = le16(p + 1) & 0x0fffu;
        if (status == 0 && bt->connected && handle == bt->acl_handle) {
            uint8_t enc[3] = {(uint8_t)(handle & 0xffu), (uint8_t)(handle >> 8), 0x01};
            (void)hci_send_cmd(bt, HCI_OP_SET_CONN_ENCRYPT, enc, sizeof(enc));
        } else {
            LOGW(TAG, "BT authentication failed status=0x%02x", (unsigned)status);
            if (status == 0x05 || status == 0x06) { /* authentication failure, key missing */
                pthread_mutex_lock(&bt->lock);
                bond_drop_locked(bt, bt->peer_addr);
                pthread_mutex_unlock(&bt->lock);
            }
        }
    } else if (code == HCI_EVT_ENCRYPT_CHANGE && plen >= 4) {
        uint8_t status = p[0];
        uint16_t handle = le16(p + 1) & 0x0fffu;
        if (status == 0 && p[3] != 0 && bt->connected && handle == bt->acl_handle && bt->l2cap) {
            LOGI(TAG, "BT link encrypted (handle=0x%04x)", (unsigned)handle);
            if (!bt->rfcomm) /* our own connection: now; the phone's: it may open iAP2 itself first */
                bt->iap2_open_at = mono_ms() + (bt->outgoing ? 0 : IAP2_OPEN_AFTER_MS);
        } else {
            LOGW(TAG, "BT encryption change: status=0x%02x on=%u", (unsigned)status, (unsigned)p[3]);
        }
    } else if (code == HCI_EVT_PIN_CODE_REQ && plen >= 6) {
        LOGW(TAG, "the phone asks for a PIN (pairing without Simple Pairing): refused");
        (void)hci_send_cmd(bt, HCI_OP_PIN_CODE_NEG_REPLY, p, 6);
    } else if (code == HCI_EVT_IO_CAP_RSP && plen >= 9) {
        LOGI(TAG, "pairing: the phone's IO capability %u, OOB %u, authentication 0x%02x", (unsigned)p[6],
             (unsigned)p[7], (unsigned)p[8]);
    } else if (code == HCI_EVT_SSP_COMPLETE && plen >= 7) {
        if (p[0] == 0)
            LOGI(TAG, "pairing complete");
        else
            LOGW(TAG, "pairing failed (status=0x%02x)", (unsigned)p[0]);
    } else if (code == HCI_EVT_IO_CAP_REQ && plen >= 6) {
        LOGI(TAG, "pairing: IO capability asked -> no input, no output");
        uint8_t reply[9];
        memcpy(reply, p, 6);
        reply[6] = 0x03; /* NoInputNoOutput (Just Works) */
        reply[7] = 0x00; /* OOB data not present */
        reply[8] = 0x04; /* General Bonding, No MITM */
        (void)hci_send_cmd(bt, HCI_OP_IO_CAP_REPLY, reply, sizeof(reply));
    } else if (code == HCI_EVT_USER_CFM_REQ && plen >= 6) {
        LOGI(TAG, "pairing: confirmed");
        (void)hci_send_cmd(bt, HCI_OP_USER_CFM_REPLY, p, 6);
    } else if (code == HCI_EVT_LINK_KEY_REQ && plen >= 6) {
        uint8_t p_msb[6];
        bd_from_le(p, p_msb);
        pthread_mutex_lock(&bt->lock);
        struct bt_bond *b = bond_find_locked(bt, p_msb);
        if (b) {
            uint8_t reply[22];
            memcpy(reply, p, 6);
            memcpy(reply + 6, b->key, 16);
            pthread_mutex_unlock(&bt->lock);
            (void)hci_send_cmd(bt, HCI_OP_LINK_KEY_REPLY, reply, sizeof(reply));
        } else {
            pthread_mutex_unlock(&bt->lock);
            LOGI(TAG, "no link key for this phone: it has to pair");
            (void)hci_send_cmd(bt, HCI_OP_LINK_KEY_NEG_REPLY, p, 6);
        }
    } else if (code == HCI_EVT_LINK_KEY_NOTIFY && plen >= 23) {
        uint8_t p_msb[6];
        bd_from_le(p, p_msb);
        pthread_mutex_lock(&bt->lock);
        bond_put_locked(bt, p_msb, p + 6, p[22]);
        pthread_mutex_unlock(&bt->lock);
        LOGI(TAG, "saved the phone's Bluetooth link key (type=%u)", (unsigned)p[22]);
    } else if (code == HCI_EVT_CMD_STATUS && plen >= 4) {
        uint8_t st = p[0];
        uint16_t op = le16(p + 2);
        if (st != 0)
            LOGW(TAG, "HCI cmd 0x%04x status=0x%02x", (unsigned)op, (unsigned)st);
        if (op == HCI_OP_CREATE_CONN && st != 0) {
            bt->paging = 0;
            bt->outgoing = 0;
            if (!bt->connected)
                bt->page_at = mono_ms() + PAGE_AGAIN_MS;
        }
    }
}

/* ---- ACL RX reassembly ---- */

static void handle_acl_rx(struct bt_stack *bt, const uint8_t *pkt, size_t len)
{
    if (len < 4 || !bt->connected || !bt->l2cap)
        return;
    uint16_t h = le16(pkt);
    uint16_t handle = h & 0x0fffu;
    uint8_t pb = (uint8_t)((h >> 12) & 0x03u);
    uint16_t dlen = le16(pkt + 2);
    if (handle != bt->acl_handle || (size_t)dlen + 4u > len)
        return;
    const uint8_t *d = pkt + 4;

    if (pb == 2u) {
        /* Start of L2CAP PDU */
        if (dlen < 4)
            return;
        size_t need = (size_t)le16(d) + 4u;
        if (need > sizeof(bt->reass)) {
            bt->reass_len = bt->reass_need = 0;
            return;
        }
        memcpy(bt->reass, d, dlen);
        bt->reass_len = dlen;
        bt->reass_need = need;
    } else if (pb == 1u && bt->reass_need > 0) {
        /* Continuation */
        if (bt->reass_len + dlen > bt->reass_need) {
            bt->reass_len = bt->reass_need = 0;
            return;
        }
        memcpy(bt->reass + bt->reass_len, d, dlen);
        bt->reass_len += dlen;
    } else {
        return;
    }

    if (bt->reass_need > 0 && bt->reass_len >= bt->reass_need) {
        size_t total = bt->reass_need;
        bt->reass_len = 0;
        bt->reass_need = 0;
        bt_l2cap_input(bt->l2cap, bt->reass, total);
    }
}

/* Opens iAP2 from our side when it is time: the phone's SDP is asked for its channel (on_l2cap_data goes on). */
static void iap2_open_tick(struct bt_stack *bt)
{
    int64_t now = mono_ms();
    if (!bt->iap2_open_at || now < bt->iap2_open_at || !bt->connected || !bt->l2cap || bt->rfcomm)
        return;
    if (++bt->iap2_open_tries > IAP2_OPEN_TRIES) {
        LOGW(TAG, "the phone's iAP2 service did not open in %d tries", IAP2_OPEN_TRIES);
        bt->iap2_open_at = 0;
        return;
    }
    bt->iap2_open_at = now + IAP2_OPEN_AGAIN_MS;
    (void)bt_l2cap_connect(bt->l2cap, BT_L2CAP_PSM_SDP);
}

static void *evt_thread_main(void *arg)
{
    struct bt_stack *bt = arg;
    uint8_t buf[264];
    while (!bt->stop) {
        int n = bt->usb->recv_evt(bt->usb, buf, sizeof(buf), 200);
        if (n < 0) {
            LOGW(TAG, "Bluetooth events ended (unplugged?)");
            break;
        }
        pthread_mutex_lock(&bt->link_lock);
        if (n > 0)
            handle_hci_event(bt, buf, (size_t)n);
        iap2_open_tick(bt);
        if (bt->page_at && !bt->stop && mono_ms() >= bt->page_at) {
            bt->page_at = 0;
            (void)bt_stack_page_bonded(bt, bt->page_force);
        }
        pthread_mutex_unlock(&bt->link_lock);
    }
    return NULL;
}

static void *acl_thread_main(void *arg)
{
    struct bt_stack *bt = arg;
    uint8_t buf[1040];
    while (!bt->stop) {
        int n = bt->usb->recv_acl(bt->usb, buf, sizeof(buf), 200);
        if (n < 0)
            break;
        if (n > 0) {
            pthread_mutex_lock(&bt->link_lock);
            /* Events and data come over two USB pipes: a new link's first data can be here before its Connection
             * Complete. Dropped, the phone would wait seconds before it asks again. */
            for (int i = 0; i < 20 && !bt->connected && !bt->stop; i++) {
                struct timespec ts = {0, 10 * 1000000L};
                pthread_mutex_unlock(&bt->link_lock);
                nanosleep(&ts, NULL);
                pthread_mutex_lock(&bt->link_lock);
            }
            handle_acl_rx(bt, buf, (size_t)n);
            pthread_mutex_unlock(&bt->link_lock);
        }
    }
    return NULL;
}

/* Inquiry + Page scan enabled so iPhones can discover & pair. */
void bt_stack_open(struct bt_stack *bt)
{
    uint8_t scan = 0x03, rp[16];
    if (bt)
        (void)hci_cmd_sync(bt, HCI_OP_WRITE_SCAN_ENABLE, &scan, 1, rp, sizeof(rp), 2000);
}

static int hci_init_controller(struct bt_stack *bt)
{
    uint8_t rp[16];
    int rlen;

    rlen = hci_cmd_sync(bt, HCI_OP_RESET, NULL, 0, rp, sizeof(rp), 2000);
    if (rlen < 1 || rp[0] != 0) {
        LOGE(TAG, "HCI Reset failed");
        return -1;
    }

    /* After a reset the controller reports only events up to bit 44. Simple Pairing's (IO Capability, User Confirmation,
     * Simple Pairing Complete: bits 48 to 53) must be asked for: without them it refuses every pairing by itself.
     * Linux's hci_set_event_mask_sync, all its BR/EDR bits. */
    static const uint8_t mask[8] = {0xff, 0xff, 0xfb, 0xff, 0x07, 0xf8, 0xbf, 0x1d};
    rlen = hci_cmd_sync(bt, HCI_OP_SET_EVENT_MASK, mask, sizeof(mask), rp, sizeof(rp), 2000);
    if (rlen < 1 || rp[0] != 0) {
        LOGE(TAG, "HCI Set Event Mask failed: phones could not pair");
        return -1;
    }

    /* Role switch and sniff mode, which the phone may ask for and must get. */
    static const uint8_t policy[2] = {0x05, 0x00};
    (void)hci_cmd_sync(bt, HCI_OP_WRITE_DEF_LINK_POLICY, policy, sizeof(policy), rp, sizeof(rp), 2000);

    rlen = hci_cmd_sync(bt, HCI_OP_READ_BD_ADDR, NULL, 0, rp, sizeof(rp), 2000);
    if (rlen < 7 || rp[0] != 0) {
        LOGE(TAG, "HCI Read BD_ADDR failed");
        return -1;
    }
    bd_from_le(rp + 1, bt->bd_addr);
    fmt_mac(bt->bd_addr, bt->mac_text);

    bt->acl_mtu = 672;
    rlen = hci_cmd_sync(bt, HCI_OP_READ_BUFFER_SIZE, NULL, 0, rp, sizeof(rp), 2000);
    if (rlen >= 3 && rp[0] == 0) {
        uint16_t mtu = le16(rp + 1);
        if (mtu >= 256 && mtu <= 1021)
            bt->acl_mtu = mtu;
    }

    /* Local name (248 bytes NUL-padded). */
    uint8_t name_buf[248];
    memset(name_buf, 0, sizeof(name_buf));
    snprintf((char *)name_buf, sizeof(name_buf), "%s", bt->local_name);
    (void)hci_cmd_sync(bt, HCI_OP_WRITE_LOCAL_NAME, name_buf, sizeof(name_buf), rp, sizeof(rp),
                       2000);

    /* Class of Device: 0x200408 (Audio | Hands-free / Car Audio). */
    uint8_t cod[3] = {0x08, 0x04, 0x20};
    (void)hci_cmd_sync(bt, HCI_OP_WRITE_CLASS_OF_DEV, cod, sizeof(cod), rp, sizeof(rp), 2000);

    /* Enable Secure Simple Pairing (SSP). */
    uint8_t ssp = 1;
    (void)hci_cmd_sync(bt, HCI_OP_WRITE_SSP_MODE, &ssp, 1, rp, sizeof(rp), 2000);

    /* Extended Inquiry Response: name, TX power, and the iAP2 accessory and CarPlay UUIDs. */
    uint8_t eir[241];
    memset(eir, 0, sizeof(eir));
    eir[0] = 1; /* FEC required */
    size_t o = 1;
    size_t nlen = strlen(bt->local_name);
    if (nlen > 31)
        nlen = 31;
    eir[o++] = (uint8_t)(nlen + 1u);
    eir[o++] = 0x09; /* Complete Local Name */
    memcpy(eir + o, bt->local_name, nlen);
    o += nlen;
    eir[o++] = 2;
    eir[o++] = 0x0a; /* TX Power Level */
    eir[o++] = 0x04; /* 4 dBm, class 2's maximum */
    eir[o++] = 33;
    eir[o++] = 0x07; /* Complete List of 128-bit Service Class UUIDs */
    for (int i = 0; i < 16; i++)
        eir[o++] = BT_UUID_IAP2_ACCESSORY[15 - i];
    memcpy(eir + o, CARPLAY_EIR_UUID_LE, 16);
    (void)hci_cmd_sync(bt, HCI_OP_WRITE_EIR, eir, sizeof(eir), rp, sizeof(rp), 2000);

    if (!bt->cfg.closed) /* else off, as the reset left it */
        bt_stack_open(bt);

    LOGI(TAG, "BT controller ready: name='%s' acl_mtu=%u bonds=%d", bt->local_name,
         (unsigned)bt->acl_mtu, bt->nbonds);
    return 0;
}

struct bt_stack *bt_stack_start(struct bt_hci_usb *usb, const struct bt_stack_cfg *cfg)
{
    struct bt_stack *bt;
    pthread_condattr_t ca;

    if (!usb || !cfg)
        return NULL;
    if (cfg->fw_dir && cfg->fw_dir[0]) {
        if (bt_rtl_usb_load_dir(usb, cfg->fw_dir) != 0)
            return NULL;
    }

    bt = calloc(1, sizeof(*bt));
    if (!bt)
        return NULL;
    bt->usb = usb;
    bt->cfg = *cfg;
    bt->wait_cmd_op = -1;
    snprintf(bt->local_name, sizeof(bt->local_name), "%s",
             (cfg->local_name && cfg->local_name[0]) ? cfg->local_name : "BMW CIC");
    if (cfg->state_dir && cfg->state_dir[0])
        snprintf(bt->state_dir, sizeof(bt->state_dir), "%s", cfg->state_dir);

    pthread_mutex_init(&bt->cmd_lock, NULL);
    pthread_mutex_init(&bt->lock, NULL);
    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    pthread_mutexattr_settype(&ma, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&bt->link_lock, &ma);
    pthread_mutexattr_destroy(&ma);
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&bt->init_cond, &ca);
    pthread_condattr_destroy(&ca);

    bonds_load(bt);

    if (pthread_create(&bt->evt_thread, NULL, evt_thread_main, bt) != 0)
        goto fail;
    if (pthread_create(&bt->acl_thread, NULL, acl_thread_main, bt) != 0) {
        bt->stop = 1;
        pthread_join(bt->evt_thread, NULL);
        goto fail;
    }
    bt->running = 1;

    if (hci_init_controller(bt) != 0) {
        bt_stack_stop(bt);
        return NULL;
    }
    return bt;

fail:
    pthread_cond_destroy(&bt->init_cond);
    pthread_mutex_destroy(&bt->lock);
    pthread_mutex_destroy(&bt->cmd_lock);
    pthread_mutex_destroy(&bt->link_lock);
    free(bt);
    return NULL;
}

void bt_stack_stop(struct bt_stack *bt)
{
    if (!bt)
        return;
    pthread_mutex_lock(&bt->link_lock);
    bt->page_at = 0;
    pthread_mutex_unlock(&bt->link_lock);
    bt_stack_drop_link(bt);
    /* The reset must not overtake the goodbye: a phone that still holds this link refuses the next call (0x0b) until
     * its own timeout. */
    for (int i = 0; i < 50 && bt->running && bt->connected; i++) {
        struct timespec ts = {0, 20000000L};
        nanosleep(&ts, NULL);
    }
    /* Reset Realtek BT MCU on shutdown so reopen starts cleanly (btrtl.c:936-953). */
    (void)hci_send_cmd(bt, HCI_OP_RESET, NULL, 0);
    bt->stop = 1;
    pthread_mutex_lock(&bt->lock);
    pthread_cond_broadcast(&bt->init_cond);
    pthread_mutex_unlock(&bt->lock);
    if (bt->running) {
        pthread_join(bt->evt_thread, NULL);
        pthread_join(bt->acl_thread, NULL);
        bt->running = 0;
    }
    reset_link_state(bt);
    for (int i = 0; i < bt->nretired; i++)
        bt_rfcomm_destroy(bt->retired[i]);
    pthread_cond_destroy(&bt->init_cond);
    pthread_mutex_destroy(&bt->lock);
    pthread_mutex_destroy(&bt->cmd_lock);
    pthread_mutex_destroy(&bt->link_lock);
    free(bt);
}

const char *bt_stack_mac(const struct bt_stack *bt)
{
    return bt ? bt->mac_text : "";
}

void bt_stack_bd_addr(const struct bt_stack *bt, uint8_t out[6])
{
    if (bt && out)
        memcpy(out, bt->bd_addr, 6);
}

int bt_stack_page_bonded(struct bt_stack *bt, int force)
{
    uint8_t target[6];
    int found = 0;
    if (!bt || bt->connected || bt->paging)
        return -1;
    pthread_mutex_lock(&bt->lock);
    bt->page_force = force;
    for (int n = 0; n < bt->nbonds && !found; n++) { /* each phone in turn, when the one before did not answer */
        int i = (n + bt->page_fails) % bt->nbonds;
        if (!force && bt->bonds[i].manual_disconnect)
            continue;
        memcpy(target, bt->bonds[i].addr, 6);
        found = 1;
    }
    pthread_mutex_unlock(&bt->lock);
    if (!found)
        return -1;

    uint8_t p[13];
    bd_to_le(target, p);
    p[6] = 0x18; /* DM1/DH1/DM3/DH3/DM5/DH5 packet types */
    p[7] = 0xcc;
    p[8] = 0x02; /* Page Scan Repetition Mode R2 */
    p[9] = 0x00; /* Reserved */
    p[10] = 0x00;
    p[11] = 0x00; /* Clock offset */
    p[12] = 0x01; /* Allow role switch */
    bt->paging = 1;
    bt->outgoing = 1;
    LOGI(TAG, "paging the bonded iPhone");
    if (hci_send_cmd(bt, HCI_OP_CREATE_CONN, p, sizeof(p)) != 0) {
        bt->paging = 0;
        bt->outgoing = 0;
        return -1;
    }
    return 0;
}

void bt_stack_drop_link(struct bt_stack *bt)
{
    if (!bt || !bt->connected)
        return;
    uint8_t p[3];
    p[0] = (uint8_t)(bt->acl_handle & 0xffu);
    p[1] = (uint8_t)(bt->acl_handle >> 8);
    p[2] = 0x13; /* Remote User Terminated Connection */
    (void)hci_send_cmd(bt, HCI_OP_DISCONNECT, p, sizeof(p));
}

void bt_stack_mark_manual_disconnect(struct bt_stack *bt, const char *peer_mac)
{
    uint8_t addr[6];
    if (!bt || parse_mac(peer_mac, addr) != 0)
        return;
    pthread_mutex_lock(&bt->lock);
    struct bt_bond *b = bond_find_locked(bt, addr);
    if (b)
        b->manual_disconnect = 1;
    pthread_mutex_unlock(&bt->lock);
    LOGI(TAG, "the phone marked manually disconnected (no auto-page until Connect or reboot)");
}

void bt_stack_clear_manual_disconnect(struct bt_stack *bt)
{
    if (!bt)
        return;
    pthread_mutex_lock(&bt->lock);
    for (int i = 0; i < bt->nbonds; i++)
        bt->bonds[i].manual_disconnect = 0;
    pthread_mutex_unlock(&bt->lock);
}

int bt_stack_is_manually_disconnected(const struct bt_stack *bt, const char *peer_mac)
{
    uint8_t addr[6];
    int res = 0;
    if (!bt || parse_mac(peer_mac, addr) != 0)
        return 0;
    for (int i = 0; i < bt->nbonds; i++) {
        if (memcmp(bt->bonds[i].addr, addr, 6) == 0) {
            res = bt->bonds[i].manual_disconnect;
            break;
        }
    }
    return res;
}

int bt_stack_bond_count(const struct bt_stack *bt)
{
    return bt ? bt->nbonds : 0;
}
