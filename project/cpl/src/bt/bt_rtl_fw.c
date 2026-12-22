/*
 * Realtek RTL8821C USB Bluetooth firmware downloader (btrtl.c wire protocol).
 */
#include "bt_rtl_fw.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "cp_log.h"

#define TAG "bt-rtl"

#define HCI_OP_RESET 0x0c03u
#define HCI_OP_READ_LOCAL_VERSION 0x1001u
#define HCI_OP_RTL_DOWNLOAD 0xfc20u
#define HCI_OP_RTL_DROP_FW 0xfc66u
#define HCI_OP_RTL_READ_ROM_VER 0xfc6du

#define HCI_EVT_CMD_COMPLETE 0x0eu
#define RTL_ROM_LMP_8821A 0x8821u
#define RTL_CHIP_ID_8821C 10u
#define RTL_FRAG_LEN 252u

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void sleep_ms(int ms)
{
    struct timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (long)(ms % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}

/* Synchronous HCI command expecting Command Complete for opcode.
 * Writes return parameters (after num_pkts + opcode) into rp. Returns rp len or -1. */
static int hci_cmd_sync(struct bt_hci_usb *u, uint16_t opcode, const uint8_t *params, uint8_t plen,
                        uint8_t *rp, size_t rp_cap, int timeout_ms)
{
    uint8_t cmd[258];
    uint8_t evt[260];
    int tries = 0;

    cmd[0] = (uint8_t)(opcode & 0xffu);
    cmd[1] = (uint8_t)(opcode >> 8);
    cmd[2] = plen;
    if (plen && params)
        memcpy(cmd + 3, params, plen);

    if (u->send_cmd(u, cmd, (size_t)plen + 3u) != 0)
        return -1;

    while (tries++ < 32) {
        int n = u->recv_evt(u, evt, sizeof(evt), timeout_ms);
        if (n <= 0)
            return -1;
        if (n >= 5 && evt[0] == HCI_EVT_CMD_COMPLETE) {
            uint16_t rop = le16(evt + 3);
            if (rop == opcode) {
                size_t got = (size_t)(n - 5);
                if (rp && rp_cap) {
                    size_t c = got < rp_cap ? got : rp_cap;
                    memcpy(rp, evt + 5, c);
                }
                return (int)got;
            }
        }
    }
    return -1;
}

int bt_rtl_extract_patch(const uint8_t *fw_data, size_t fw_len, const uint8_t *cfg_data,
                         size_t cfg_len, uint8_t rom_version, uint8_t **out_buf, size_t *out_len)
{
    static const uint8_t ext_sig[4] = {0x51, 0x04, 0xfd, 0x77};
    static const uint8_t epatch_sig[8] = {'R', 'e', 'a', 'l', 't', 'e', 'c', 'h'};
    const uint8_t *p;
    int project_id = -1;
    uint32_t fw_version;
    uint16_t num_patches, i;
    size_t min_hdr;
    uint16_t match_len = 0;
    uint32_t match_off = 0;
    int found = 0;

    if (!fw_data || fw_len < 32 || !out_buf || !out_len)
        return -1;
    *out_buf = NULL;
    *out_len = 0;

    if (memcmp(fw_data + fw_len - 4, ext_sig, 4) != 0) {
        LOGE(TAG, "RTL BT firmware missing tail signature");
        return -1;
    }

    /* Walk backwards over TLV extension records before the 4-byte signature. */
    p = fw_data + fw_len - 4;
    while (p > fw_data + 14) {
        uint8_t op = *--p;
        if (op == 0xffu)
            break;
        if (p <= fw_data + 14)
            return -1;
        uint8_t len = *--p;
        if (len == 0 || (size_t)(p - fw_data) < len)
            return -1;
        if (op == 0x00u && len == 1u) {
            project_id = *--p;
            break;
        }
        p -= len;
    }
    if (project_id != (int)RTL_CHIP_ID_8821C) {
        LOGE(TAG, "RTL BT firmware project_id=%d (expected %u for RTL8821C)", project_id,
             RTL_CHIP_ID_8821C);
        return -1;
    }

    if (memcmp(fw_data, epatch_sig, 8) != 0) {
        LOGE(TAG, "RTL BT firmware missing Realtech header");
        return -1;
    }
    fw_version = le32(fw_data + 8);
    num_patches = le16(fw_data + 12);
    min_hdr = 14u + (size_t)num_patches * 8u;
    if (num_patches == 0 || min_hdr > fw_len) {
        LOGE(TAG, "RTL BT firmware invalid num_patches=%u", (unsigned)num_patches);
        return -1;
    }

    for (i = 0; i < num_patches; i++) {
        uint16_t chip_id = le16(fw_data + 14u + (size_t)i * 2u);
        if (chip_id == (uint16_t)rom_version + 1u) {
            match_len = le16(fw_data + 14u + (size_t)num_patches * 2u + (size_t)i * 2u);
            match_off = le32(fw_data + 14u + (size_t)num_patches * 4u + (size_t)i * 4u);
            found = 1;
            break;
        }
    }
    if (!found || match_len < 4 || (size_t)match_off + (size_t)match_len > fw_len) {
        LOGE(TAG, "RTL BT firmware has no valid patch for rom_version=%u", (unsigned)rom_version);
        return -1;
    }

    size_t total = (size_t)match_len + (cfg_data ? cfg_len : 0u);
    uint8_t *buf = malloc(total);
    if (!buf)
        return -1;
    memcpy(buf, fw_data + match_off, match_len);
    /* Overwrite final 4 bytes of patch with LE32 fw_version (btrtl.c:489-498). */
    buf[match_len - 4] = (uint8_t)(fw_version & 0xffu);
    buf[match_len - 3] = (uint8_t)((fw_version >> 8) & 0xffu);
    buf[match_len - 2] = (uint8_t)((fw_version >> 16) & 0xffu);
    buf[match_len - 1] = (uint8_t)((fw_version >> 24) & 0xffu);
    if (cfg_data && cfg_len)
        memcpy(buf + match_len, cfg_data, cfg_len);

    *out_buf = buf;
    *out_len = total;
    LOGI(TAG, "RTL8821C BT patch selected: rom=%u fw_ver=0x%08x patch=%u + cfg=%u = %u B",
         (unsigned)rom_version, (unsigned)fw_version, (unsigned)match_len,
         (unsigned)(cfg_data ? cfg_len : 0u), (unsigned)total);
    return 0;
}

int bt_rtl_usb_load(struct bt_hci_usb *u, const uint8_t *fw_data, size_t fw_len,
                    const uint8_t *cfg_data, size_t cfg_len)
{
    uint8_t rp[16];
    int rlen;
    uint16_t hci_rev, lmp_subver;
    uint8_t rom_ver;
    uint8_t *patch = NULL;
    size_t patch_len = 0;

    if (!u || !fw_data || !fw_len)
        return -1;

    rlen = hci_cmd_sync(u, HCI_OP_READ_LOCAL_VERSION, NULL, 0, rp, sizeof(rp), 2000);
    if (rlen < 9 || rp[0] != 0) {
        LOGE(TAG, "HCI Read Local Version failed (rlen=%d status=0x%02x)", rlen, rlen > 0 ? rp[0] : 0xff);
        return -1;
    }
    hci_rev = le16(rp + 2);
    lmp_subver = le16(rp + 7);
    LOGI(TAG, "BT local version: hci_ver=0x%02x hci_rev=0x%04x lmp_subver=0x%04x", rp[1],
         (unsigned)hci_rev, (unsigned)lmp_subver);

    /* Warm boot with firmware already in RAM: drop_fw (0xFC66) to reload cleanly. */
    if (lmp_subver != RTL_ROM_LMP_8821A) {
        uint8_t drop[3] = {(uint8_t)(HCI_OP_RTL_DROP_FW & 0xffu),
                           (uint8_t)(HCI_OP_RTL_DROP_FW >> 8), 0};
        LOGI(TAG, "BT firmware already loaded (0x%04x): sending drop_fw (0xFC66)",
             (unsigned)lmp_subver);
        (void)u->send_cmd(u, drop, 2);
        sleep_ms(200);
        rlen = hci_cmd_sync(u, HCI_OP_READ_LOCAL_VERSION, NULL, 0, rp, sizeof(rp), 2000);
        if (rlen < 9 || rp[0] != 0)
            return -1;
        lmp_subver = le16(rp + 7);
        if (lmp_subver != RTL_ROM_LMP_8821A) {
            LOGI(TAG, "BT lmp_subver=0x%04x after drop_fw; keeping active firmware",
                 (unsigned)lmp_subver);
            return hci_cmd_sync(u, HCI_OP_RESET, NULL, 0, rp, sizeof(rp), 2000) >= 1 && rp[0] == 0
                       ? 0
                       : -1;
        }
    }

    rlen = hci_cmd_sync(u, HCI_OP_RTL_READ_ROM_VER, NULL, 0, rp, sizeof(rp), 2000);
    if (rlen < 2 || rp[0] != 0) {
        LOGE(TAG, "RTL Read ROM Version (0xFC6D) failed");
        return -1;
    }
    rom_ver = rp[1];

    if (bt_rtl_extract_patch(fw_data, fw_len, cfg_data, cfg_len, rom_ver, &patch, &patch_len) != 0)
        return -1;

    size_t frag_num = patch_len / RTL_FRAG_LEN + 1u;
    size_t off = 0;
    for (size_t i = 0; i < frag_num; i++) {
        uint8_t dl[1 + RTL_FRAG_LEN];
        uint8_t idx = (i <= 0x7fu) ? (uint8_t)i : (uint8_t)((i & 0x7fu) + 1u);
        size_t flen = (i + 1u == frag_num) ? (patch_len - off) : RTL_FRAG_LEN;
        if (i + 1u == frag_num)
            idx |= 0x80u;
        dl[0] = idx;
        if (flen)
            memcpy(dl + 1, patch + off, flen);
        off += flen;

        rlen = hci_cmd_sync(u, HCI_OP_RTL_DOWNLOAD, dl, (uint8_t)(flen + 1u), rp, sizeof(rp), 2000);
        if (rlen < 2 || rp[0] != 0) {
            LOGE(TAG, "RTL BT download frag %u/%u (idx=0x%02x) failed (rlen=%d status=0x%02x)",
                 (unsigned)i, (unsigned)frag_num, (unsigned)idx, rlen, rlen > 0 ? rp[0] : 0xff);
            free(patch);
            return -1;
        }
    }
    free(patch);

    rlen = hci_cmd_sync(u, HCI_OP_READ_LOCAL_VERSION, NULL, 0, rp, sizeof(rp), 2000);
    if (rlen >= 9 && rp[0] == 0) {
        LOGI(TAG, "RTL8821C BT firmware running: hci_rev=0x%04x lmp_subver=0x%04x",
             (unsigned)le16(rp + 2), (unsigned)le16(rp + 7));
    }

    rlen = hci_cmd_sync(u, HCI_OP_RESET, NULL, 0, rp, sizeof(rp), 2000);
    if (rlen < 1 || rp[0] != 0) {
        LOGE(TAG, "HCI Reset after RTL BT patchram failed");
        return -1;
    }
    return 0;
}

static uint8_t *read_whole_file(const char *path, size_t *out_len)
{
    FILE *f = fopen(path, "rb");
    long sz;
    uint8_t *buf;
    if (!f)
        return NULL;
    if (fseek(f, 0, SEEK_END) != 0 || (sz = ftell(f)) <= 0 || sz > 512 * 1024 ||
        fseek(f, 0, SEEK_SET) != 0) {
        fclose(f);
        return NULL;
    }
    buf = malloc((size_t)sz);
    if (!buf || fread(buf, 1, (size_t)sz, f) != (size_t)sz) {
        free(buf);
        fclose(f);
        return NULL;
    }
    fclose(f);
    *out_len = (size_t)sz;
    return buf;
}

int bt_rtl_usb_load_dir(struct bt_hci_usb *u, const char *fw_dir)
{
    char fw_path[256], cfg_path[256];
    uint8_t *fw = NULL, *cfg = NULL;
    size_t fw_len = 0, cfg_len = 0;
    int rc;

    if (!u || !fw_dir)
        return -1;
    snprintf(fw_path, sizeof(fw_path), "%s/rtl8821c_fw.bin", fw_dir);
    snprintf(cfg_path, sizeof(cfg_path), "%s/rtl8821c_config.bin", fw_dir);

    fw = read_whole_file(fw_path, &fw_len);
    if (!fw) {
        LOGE(TAG, "cannot read %s", fw_path);
        return -1;
    }
    cfg = read_whole_file(cfg_path, &cfg_len);
    rc = bt_rtl_usb_load(u, fw, fw_len, cfg, cfg_len);
    free(cfg);
    free(fw);
    return rc;
}
