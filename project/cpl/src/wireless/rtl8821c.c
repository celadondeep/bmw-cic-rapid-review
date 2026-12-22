/*
 * Realtek RTL8821CU USB 5 GHz SoftMAC hardware driver (port of mainline Linux
 * rtw88 for single-client 5 GHz WPA2-PSK AP operation under QNX 16 KB EHCI).
 */
#include "rtl8821c.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "cp_log.h"
#include "net/cp_cycles.h"
#include "rtl8821c_tables.h"

#define TAG "rtl8821c"

/* Key RTL8821C registers (from lwfinger/rtw88/reg.h & rtw8821c.h) */
#define REG_SYS_FUNC_EN 0x0002u
#define REG_SYS_PW_CTRL 0x0004u
#define REG_RSV_CTRL 0x001cu
#define REG_RF_CTRL 0x001fu
#define REG_AFE_XTAL_CTRL 0x0024u
#define REG_AFE_PLL_CTRL 0x0028u
#define REG_EFUSE_CTRL 0x0030u
#define REG_LDO_EFUSE_CTRL 0x0034u
#define REG_GPIO_MUXCFG 0x0040u
#define REG_LED_CFG 0x004cu
#define REG_PAD_CTRL1 0x0064u
#define REG_CTRL_TYPE 0x0067u
#define REG_SYS_SDIO_CTRL 0x0070u
#define REG_MCUFW_CTRL 0x0080u
#define REG_WIFI_BT_INFO 0x00aau
#define REG_WLRF1 0x00ecu
#define REG_SYS_CFG1 0x00f0u
#define REG_SYS_STATUS1 0x00f4u
#define REG_CR 0x0100u
#define REG_TXDMA_PQ_MAP 0x010cu
#define REG_TRXFF_BNDY 0x0114u
#define REG_RXFF_BNDY 0x011cu
#define REG_HMETFR 0x01ccu
#define REG_HMEBOX0 0x01d0u
#define REG_FIFOPAGE_CTRL_2 0x0204u
#define REG_AUTO_LLT_V1 0x0208u
#define REG_TXDMA_OFFSET_CHK 0x020cu
#define REG_TXDMA_STATUS 0x0210u
#define REG_RQPN_CTRL_2 0x022cu
#define REG_FIFOPAGE_INFO_1 0x0230u
#define REG_FIFOPAGE_INFO_2 0x0234u
#define REG_FIFOPAGE_INFO_3 0x0238u
#define REG_FIFOPAGE_INFO_4 0x023cu
#define REG_FIFOPAGE_INFO_5 0x0240u
#define REG_H2C_HEAD 0x0244u
#define REG_H2C_TAIL 0x0248u
#define REG_H2C_READ_ADDR 0x024cu
#define REG_H2C_INFO 0x0254u
#define REG_RXDMA_AGG_PG_TH 0x0280u
#define REG_H2C_PKT_READADDR 0x10d0u
#define REG_H2C_PKT_WRITEADDR 0x10d4u
#define REG_RXDMA_MODE 0x0290u
#define REG_FWHW_TXQ_CTRL 0x0420u
#define REG_BCNQ_BDNY_V1 0x0424u
#define REG_RRSR 0x0440u
#define REG_CCK_CHECK 0x0454u
#define REG_BCNQ1_BDNY_V1 0x0456u
#define REG_AMPDU_MAX_TIME_V1 0x0455u
#define REG_DATA_SC 0x0483u
#define REG_QUEUE_CTRL 0x04c6u
#define REG_PROT_MODE_CTRL 0x04c8u
#define REG_BAR_MODE_CTRL 0x04ccu
#define REG_BCN_CTRL 0x0550u
#define REG_ATIMWND 0x055au
#define REG_USTIME_TSF 0x055cu
#define REG_TSFTR 0x0560u
#define REG_DTIM_COUNTER_ROOT 0x05a8u
#define REG_TCR 0x0604u
#define REG_RCR 0x0608u
#define REG_RX_PKT_LIMIT 0x060cu
#define REG_RX_DRVINFO_SZ 0x060fu
#define REG_MACID_PORT0 0x0610u
#define REG_BSSID_PORT0 0x0618u
#define REG_USTIME_EDCA 0x0638u
#define REG_WMAC_TRXPTCL_CTL 0x0668u
#define REG_SEC_CMD 0x0670u
#define REG_SEC_WRITE 0x0674u
#define REG_SEC_CONFIG 0x0680u
#define REG_BT_COEX_TABLE0 0x06c0u
#define REG_BT_COEX_TABLE1 0x06c4u
#define REG_BT_COEX_BRK_TABLE 0x06c8u
#define REG_BT_COEX_TABLE_H 0x06ccu
#define REG_BT_COEX_V2 0x0762u
#define REG_BT_STAT_CTRL 0x0778u
#define REG_BT_TDMA_TIME 0x0790u
#define REG_RXPSEL 0x0808u
#define REG_RXCCAMSK 0x0814u
#define REG_CLKTRK 0x0860u
#define REG_ADCCLK 0x08acu
#define REG_ADC160 0x08c4u
#define REG_RXSB 0x0a00u
#define REG_ENTXCCK 0x0a80u
#define REG_TXSCALE_A 0x0c1cu
#define REG_RF_SIPI_A 0x0c90u
#define REG_RFE_CTRL8 0x0cb4u
#define REG_RFECTL 0x0cb8u
#define REG_CPU_DMEM_CON 0x1080u
#define REG_CR_EXT 0x1100u
#define REG_DDMA_CH0SA 0x1200u
#define REG_DDMA_CH0DA 0x1204u
#define REG_DDMA_CH0CTRL 0x1208u
#define REG_H2CQ_CSR 0x1330u
#define REG_LTECOEX_CTRL 0x1700u
#define REG_LTECOEX_WRITE 0x1704u
#define REG_LTECOEX_READ 0x1708u
#define REG_TXPWR_BASE 0x1d00u
#define REG_RF_DIRECT_A 0x2800u

#define TX_PAGE_SHIFT 7u /* 128-byte TX FIFO pages */
#define RSVD_BOUNDARY 460u
#define RSVD_H2CQ_ADDR 500u
#define RSVD_H2CQ_PAGES 8u
#define RSVD_FW_TXBUF_ADDR 508u
#define OCPBASE_TXBUF_88XX 0x18780000u

static void usleep_wait(unsigned us)
{
    struct timespec ts;
    ts.tv_sec = (time_t)(us / 1000000u);
    ts.tv_nsec = (long)((us % 1000000u) * 1000u);
    nanosleep(&ts, NULL);
}

static void msleep_wait(unsigned ms)
{
    usleep_wait(ms * 1000u);
}

/* The chip's settling times of some microseconds. nanosleep() wakes at a clock tick, on the CIC 1 to 2 ms later
 * however little was asked, and the RF table alone has some 580 writes with 13 us after each: so these are spun on the
 * cycle counter. Without a usable counter, or if it does not move, it sleeps. */
static void settle_us(unsigned us)
{
    if (cp_cycles_valid()) {
        uint64_t t0 = cp_cycles_ns();
        for (unsigned i = 0; i < 100000u; i++)
            if (cp_cycles_diff(cp_cycles_ns(), t0) >= (uint64_t)(us + 1u) * 1000u)
                return;
    }
    usleep_wait(us);
}

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

/* Mandatory RTL8821C USB register quirk (lwfinger/rtw88/usb.c:44-73):
 * after any read/write to the always-on section (0x00..0xFF or 0x1000..0x10FF),
 * perform a 1-byte vendor write to 0x04E0. */
static void reg_sec_quirk(struct rtl8821c_dev *d, uint16_t addr, uint32_t val)
{
    if (addr > 0x00ffu && (addr < 0x1000u || addr > 0x10ffu))
        return;
    (void)d->usb->reg_write(d->usb, 0x04e0u, 1, val & 0xffu);
}

uint8_t rtl8821c_read8(struct rtl8821c_dev *d, uint16_t addr)
{
    uint32_t v = 0;
    if (d->usb->reg_read(d->usb, addr, 1, &v) != 0)
        d->io_errors++;
    reg_sec_quirk(d, addr, v);
    return (uint8_t)(v & 0xffu);
}

uint16_t rtl8821c_read16(struct rtl8821c_dev *d, uint16_t addr)
{
    uint32_t v = 0;
    if (d->usb->reg_read(d->usb, addr, 2, &v) != 0)
        d->io_errors++;
    reg_sec_quirk(d, addr, v);
    return (uint16_t)(v & 0xffffu);
}

uint32_t rtl8821c_read32(struct rtl8821c_dev *d, uint16_t addr)
{
    uint32_t v = 0;
    if (d->usb->reg_read(d->usb, addr, 4, &v) != 0)
        d->io_errors++;
    reg_sec_quirk(d, addr, v);
    return v;
}

int rtl8821c_write8(struct rtl8821c_dev *d, uint16_t addr, uint8_t val)
{
    int rc = d->usb->reg_write(d->usb, addr, 1, val);
    if (rc != 0)
        d->io_errors++;
    reg_sec_quirk(d, addr, val);
    return rc;
}

int rtl8821c_write16(struct rtl8821c_dev *d, uint16_t addr, uint16_t val)
{
    int rc = d->usb->reg_write(d->usb, addr, 2, val);
    if (rc != 0)
        d->io_errors++;
    reg_sec_quirk(d, addr, val);
    return rc;
}

int rtl8821c_write32(struct rtl8821c_dev *d, uint16_t addr, uint32_t val)
{
    int rc = d->usb->reg_write(d->usb, addr, 4, val);
    if (rc != 0)
        d->io_errors++;
    reg_sec_quirk(d, addr, val);
    return rc;
}

static int write8_rmw(struct rtl8821c_dev *d, uint16_t addr, uint8_t mask, uint8_t val)
{
    uint8_t cur = rtl8821c_read8(d, addr);
    return rtl8821c_write8(d, addr, (uint8_t)((cur & (uint8_t)~mask) | (val & mask)));
}

static unsigned mask_shift(uint32_t mask)
{
    unsigned s = 0;
    if (!mask)
        return 0;
    while ((mask & 1u) == 0) {
        mask >>= 1;
        s++;
    }
    return s;
}

int rtl8821c_write32_mask(struct rtl8821c_dev *d, uint16_t addr, uint32_t mask, uint32_t val)
{
    unsigned s = mask_shift(mask);
    uint32_t cur = rtl8821c_read32(d, addr);
    return rtl8821c_write32(d, addr, (cur & ~mask) | ((val << s) & mask));
}

static int poll8(struct rtl8821c_dev *d, uint16_t addr, uint8_t mask, uint8_t want, int tries)
{
    unsigned errs = d->io_errors;
    for (int i = 0; i < tries; i++) {
        uint8_t v = rtl8821c_read8(d, addr);
        if (d->io_errors != errs)
            return -1; /* the transfer failed: v is not the register */
        if ((v & mask) == (want & mask))
            return 0;
        usleep_wait(50);
    }
    return -1;
}

static int poll32(struct rtl8821c_dev *d, uint16_t addr, uint32_t mask, uint32_t want, int tries,
                  unsigned delay_us)
{
    unsigned errs = d->io_errors;
    for (int i = 0; i < tries; i++) {
        uint32_t v = rtl8821c_read32(d, addr);
        if (d->io_errors != errs)
            return -1;
        if ((v & mask) == (want & mask))
            return 0;
        usleep_wait(delay_us);
    }
    return -1;
}

/* RF register access (Path A: SIPI write at 0x0C90, direct read at 0x2800 + (addr<<2)). */
static uint32_t rf_read(struct rtl8821c_dev *d, uint8_t addr)
{
    return rtl8821c_read32(d, (uint16_t)(REG_RF_DIRECT_A + ((uint16_t)addr << 2))) & 0xfffffu;
}

static void rf_write(struct rtl8821c_dev *d, uint8_t addr, uint32_t mask, uint32_t data)
{
    uint32_t val = data;
    if (mask != 0xfffffu) {
        unsigned s = mask_shift(mask);
        uint32_t orig = rf_read(d, addr);
        val = (orig & ~mask) | ((data << s) & mask);
    }
    rtl8821c_write32(d, REG_RF_SIPI_A, (((uint32_t)addr << 20) | (val & 0xfffffu)));
    settle_us(13);
}

/* Indirect LTECOEX register access via 0x1700/0x1704/0x1708. */
static uint32_t ltecoex_read(struct rtl8821c_dev *d, uint16_t addr)
{
    (void)poll32(d, REG_LTECOEX_CTRL, 1u << 29, 1u << 29, 200, 50);
    rtl8821c_write32(d, REG_LTECOEX_CTRL, 0x800f0000u | addr);
    return rtl8821c_read32(d, REG_LTECOEX_READ);
}

static void ltecoex_write(struct rtl8821c_dev *d, uint16_t addr, uint32_t val)
{
    (void)poll32(d, REG_LTECOEX_CTRL, 1u << 29, 1u << 29, 200, 50);
    rtl8821c_write32(d, REG_LTECOEX_WRITE, val);
    rtl8821c_write32(d, REG_LTECOEX_CTRL, 0xc00f0000u | addr);
}

/* ---- Pure EFUSE logical map unpacker ---- */

#define EFUSE_SZ 512u
#define EFUSE_END 416u /* physical size 512, protected size 96 (efuse.c) */

/* The logical map (0xff: not programmed) from the first `have` physical bytes, as rtw_dump_logical_efuse_map makes it.
 * Returns 0 when the map ends within them; else nothing in log is final, and the value is how many physical bytes it
 * takes to go on. where (may be NULL): the physical place of each logical byte, 0xffff for none. */
static size_t efuse_walk(const uint8_t *phys, size_t have, uint8_t log[EFUSE_SZ], uint16_t *where)
{
    size_t idx = 0;

    memset(log, 0xff, EFUSE_SZ);
    if (where)
        memset(where, 0xff, EFUSE_SZ * sizeof(*where));
    while (idx < EFUSE_END) {
        if (idx >= have)
            return idx + 1u;
        uint8_t hdr1 = phys[idx++];
        if (hdr1 == 0xffu)
            break;
        uint8_t blk, w_en;
        if ((hdr1 & 0x1fu) == 0x0fu) {
            if (idx >= EFUSE_END)
                break;
            if (idx >= have)
                return idx + 1u;
            uint8_t hdr2 = phys[idx++];
            if (hdr2 == 0xffu)
                break;
            blk = (uint8_t)(((hdr2 & 0xf0u) >> 1) | ((hdr1 >> 5) & 0x07u));
            w_en = hdr2 & 0x0fu;
        } else {
            blk = (hdr1 >> 4) & 0x0fu;
            w_en = hdr1 & 0x0fu;
        }
        size_t base = (size_t)blk * 8u;
        for (int w = 0; w < 4; w++) {
            if ((w_en & (1u << w)) == 0) {
                size_t l = base + (size_t)w * 2u;
                if (idx + 2u > EFUSE_END)
                    break;
                if (idx + 2u > have)
                    return idx + 2u;
                if (l + 1u < EFUSE_SZ) {
                    log[l] = phys[idx];
                    log[l + 1u] = phys[idx + 1u];
                    if (where) {
                        where[l] = (uint16_t)idx;
                        where[l + 1u] = (uint16_t)(idx + 1u);
                    }
                }
                idx += 2u;
            }
        }
    }
    return 0;
}

static void efuse_fields(const uint8_t log[EFUSE_SZ], struct rtl8821c_efuse *out)
{
    memset(out, 0, sizeof(*out));
    memcpy(out->mac, log + 0x107, 6);
    /* Path A at 0x10: struct rtw_2g_txpwr_idx (18 bytes), then the 5 GHz BW40 bases, one per channel group. */
    memcpy(out->txpwr_5g_bw40_base, log + 0x22, 14);
    out->xtal_k = (log[0xb9] == 0xffu) ? 0u : (log[0xb9] & 0x3fu);
    out->thermal_meter = log[0xba];
    out->share_ant = (log[0xc3] & 1u) ? 1u : 0u;
    out->tx_bb_swing_5g = log[0xc7];
    out->rfe_option_full = log[0xca];
    out->rfe_option = log[0xca] & 0x1fu;
    out->pkg_type = (log[0xca] & (1u << 5)) ? 1u : 0u;
    out->rfe_btg = (out->rfe_option == 2 || out->rfe_option == 4 || out->rfe_option == 7 ||
                    out->rfe_option == 10 || out->rfe_option == 12 || out->rfe_option == 15)
                       ? 1
                       : 0;
}

int rtl8821c_unpack_efuse(const uint8_t phys[512], struct rtl8821c_efuse *out)
{
    uint8_t log[EFUSE_SZ];
    if (!phys || !out)
        return -1;
    (void)efuse_walk(phys, EFUSE_SZ, log, NULL);
    efuse_fields(log, out);
    return 0;
}

/* ---- Pure TX / RX descriptor codecs ---- */

void rtl8821c_fill_tx_desc(const struct rtl8821c_tx_meta *m, uint16_t frame_len,
                           uint8_t desc[RTL8821C_TX_DESC_SZ])
{
    uint32_t w[10];
    memset(w, 0, sizeof(w));
    memset(desc, 0, RTL8821C_TX_DESC_SZ);

    w[0] = (uint32_t)frame_len;
    if (m->qsel != RTL_QSEL_H2C) /* rtw_usb_write_data_h2c sets only the size and the queue */
        w[0] |= ((uint32_t)RTL8821C_TX_DESC_SZ << 16) | (m->bmc ? (1u << 24) : 0u) |
                (1u << 26) /* LS */ | (m->dis_qselseq ? (1u << 31) : 0u);
    w[1] = ((uint32_t)m->mac_id & 0xffu) | (((uint32_t)m->qsel & 0x1fu) << 8) |
           (((uint32_t)m->rate_id & 0x1fu) << 16) | (((uint32_t)m->sec_type & 0x03u) << 22) |
           (m->qsel == RTL_QSEL_HIGH ? (1u << 29) : 0u); /* MORE_DATA: the phone stays awake for the rest */
    w[2] = m->report ? (1u << 19) : 0u; /* SPE_RPT (rtw88 tx.c rtw_tx_report_enable) */
    w[3] = (m->use_rate ? (1u << 8) : 0u) | (m->dis_rate_fb ? (1u << 10) : 0u);
    w[4] = (uint32_t)m->rate & 0x7fu;
    w[5] = (((uint32_t)m->bw & 0x03u) << 5);
    w[6] = m->report ? ((uint32_t)m->sw_seq & 0xfcu) : 0u; /* SW_DEFINE: the report's sequence number */
    w[8] = m->en_hwseq ? (1u << 15) : 0u;
    w[9] = (((uint32_t)m->seq & 0x0fffu) << 12) |
           (m->tim_en ? ((1u << 7) | ((uint32_t)m->tim_offset & 0x7fu)) : 0u);

    for (int i = 0; i < 10; i++)
        put_le32(desc + i * 4, w[i]);

    /* 16-word XOR checksum over first 32 bytes (w0..w7) with w7[15:0]=0. */
    uint16_t chk = 0;
    for (int i = 0; i < 16; i++)
        chk ^= le16(desc + i * 2);
    desc[28] = (uint8_t)(chk & 0xffu);
    desc[29] = (uint8_t)(chk >> 8);
}

int rtl8821c_parse_rx_desc(const uint8_t *buf, size_t len, struct rtl8821c_rx_info *info,
                           size_t *payload_off, size_t *next_off)
{
    if (!buf || !info || len < RTL8821C_RX_DESC_SZ)
        return -1;
    uint32_t w0 = le32(buf + 0);
    uint32_t w1 = le32(buf + 4);
    uint32_t w2 = le32(buf + 8);
    uint32_t w3 = le32(buf + 12);
    uint32_t w4 = le32(buf + 16);

    memset(info, 0, sizeof(*info));
    info->pkt_len = (uint16_t)(w0 & 0x3fffu);
    info->crc32_err = (w0 & (1u << 14)) ? 1 : 0;
    info->icv_err = (w0 & (1u << 15)) ? 1 : 0;
    info->drv_info_sz = (uint8_t)(((w0 >> 16) & 0x0fu) * 8u);
    info->enc_type = (uint8_t)((w0 >> 20) & 0x07u);
    info->shift = (uint8_t)((w0 >> 24) & 0x03u);
    info->physt = (w0 & (1u << 26)) ? 1 : 0;
    info->swdec = (w0 & (1u << 27)) ? 1 : 0;
    info->mac_id = (uint8_t)(w1 & 0x7fu);
    info->is_c2h = (w2 & (1u << 28)) ? 1 : 0;
    info->rx_rate = (uint8_t)(w3 & 0x7fu);
    info->bw = (uint8_t)((w4 >> 4) & 0x03u);
    info->rssi_dbm = -50;

    size_t poff = RTL8821C_RX_DESC_SZ + info->drv_info_sz + info->shift;
    size_t total = poff + info->pkt_len;
    if (info->pkt_len == 0 || total > len)
        return -1;
    if (info->physt && info->drv_info_sz >= 8) {
        /* OFDM/HT/VHT status page 1: pwdb_a in byte 1, dBm + 110 (query_phy_status_page1). */
        const uint8_t *ps = buf + RTL8821C_RX_DESC_SZ + info->shift;
        if ((ps[0] & 0x0fu) == 1u)
            info->rssi_dbm = (int8_t)((int)ps[1] - 110);
    }
    if (payload_off)
        *payload_off = poff;
    if (next_off)
        *next_off = (total + 7u) & ~(size_t)7u;
    return 0;
}

size_t rtl8821c_rx_cut(const uint8_t *buf, size_t len, size_t off, int full)
{
    if (!buf || !full || off >= len)
        return 0;
    size_t rest = len - off;
    if (rest < RTL8821C_RX_DESC_SZ) /* the descriptor itself was cut */
        return rest;
    uint32_t w0 = le32(buf + off);
    size_t pkt_len = w0 & 0x3fffu;
    size_t total = RTL8821C_RX_DESC_SZ + ((w0 >> 16) & 0x0fu) * 8u + ((w0 >> 24) & 0x03u) + pkt_len;
    /* A packet that would have fitted was refused for another reason; one longer than any packet is not one. */
    if (pkt_len == 0 || total <= rest || total > RTL8821C_RX_KEEP_MAX)
        return 0;
    return rest;
}

/* C2H packet: id, sequence, payload (fw.h struct rtw_c2h_cmd). Two report forms (rtw88 tx.c rtw_tx_report_handle):
 * id 0x03 (CCX_TX_RPT): sequence number payload[6] & 0xfc, status payload[0] & 0xc0;
 * id 0xFF sub 0x0F (halmac CCX_RPT, morrownr halmac_fw_offload_c2h_nic.h): macid c2h[6], missed reports c2h[5] bits 5..7,
 * sequence number c2h[10], TX state c2h[11] bits 6..7 (0 = acknowledged), data retries c2h[12] bits 0..5,
 * final rate c2h[13] bits 0..6. */
int rtl8821c_parse_tx_report(const uint8_t *c2h, size_t len, struct rtl8821c_tx_report *out)
{
    if (!c2h || !out || len < 2u)
        return 0;
    memset(out, 0, sizeof(*out));
    if (c2h[0] == 0x03u && len >= 2u + 7u) {
        out->sw_seq = (uint8_t)(c2h[2 + 6] & 0xfcu);
        out->acked = (c2h[2] & 0xc0u) == 0;
        return 1;
    }
    if (c2h[0] == 0xffu && len >= 14u && c2h[2] == 0x0fu) {
        out->v1 = 1;
        out->mac_id = (uint8_t)(c2h[6] & 0x7fu);
        out->missed = (uint8_t)(c2h[5] >> 5);
        out->sw_seq = (uint8_t)(c2h[10] & 0xfcu);
        out->acked = (c2h[11] & 0xc0u) == 0;
        out->retries = (uint8_t)(c2h[12] & 0x3fu);
        out->final_rate = (uint8_t)(c2h[13] & 0x7fu);
        return 1;
    }
    return 0;
}

void rtl8821c_handle_c2h(struct rtl8821c_dev *d, const uint8_t *c2h, size_t len)
{
    struct rtl8821c_tx_report r;
    if (!d || !rtl8821c_parse_tx_report(c2h, len, &r))
        return;
    d->tx_stats.reports++;
    if (r.acked)
        d->tx_stats.acked++;
    else
        d->tx_stats.failed++;
    if (r.retries) {
        d->tx_stats.retried++;
        d->tx_stats.retries += r.retries;
    }
    d->tx_stats.missed += r.missed;
    if (r.v1)
        d->tx_stats.last_rate = r.final_rate;
}

/* ---- Queue-to-endpoint mapping ---- */

static void setup_ep_map(struct rtl8821c_dev *d)
{
    int n = d->usb->num_out_eps;
    /* dma_mapping_to_ep: HIGH=0, NORMAL=1, LOW=2, EXTRA=3 (rtw8821c.c:1626-1643). */
    int vo, vi, be, bk, mg, hi;
    if (n <= 2) {
        vo = vi = be = (n >= 2 ? 1 : 0);
        bk = mg = hi = 0;
    } else if (n == 3) {
        vo = vi = 1;
        be = bk = 2;
        mg = hi = 0;
    } else {
        vo = vi = 1;
        be = bk = 2;
        mg = 3;
        hi = 0;
    }
    for (int i = 0; i < 20; i++)
        d->qsel_to_ep[i] = be;
    d->qsel_to_ep[0] = be;
    d->qsel_to_ep[1] = bk;
    d->qsel_to_ep[2] = bk;
    d->qsel_to_ep[3] = be;
    d->qsel_to_ep[4] = vi;
    d->qsel_to_ep[5] = vi;
    d->qsel_to_ep[6] = vo;
    d->qsel_to_ep[7] = vo;
    d->qsel_to_ep[RTL_QSEL_BEACON] = hi;
    d->qsel_to_ep[RTL_QSEL_HIGH] = hi;
    d->qsel_to_ep[RTL_QSEL_MGMT] = mg;
    d->qsel_to_ep[RTL_QSEL_H2C] = hi;
}

/* ---- Power-on sequence ---- */

static void pre_system_cfg(struct rtl8821c_dev *d) /* mac.c rtw_mac_pre_system_cfg */
{
    rtl8821c_write8(d, REG_RSV_CTRL, 0);
    rtl8821c_write32_mask(d, REG_PAD_CTRL1, (1u << 29) | (1u << 28), 3u);
    rtl8821c_write32_mask(d, REG_LED_CFG, (1u << 25) | (1u << 26), 0u);
    rtl8821c_write32_mask(d, REG_GPIO_MUXCFG, 1u << 2, 1u);
    write8_rmw(d, REG_SYS_FUNC_EN, 0x03u, 0x00u);
    write8_rmw(d, REG_RF_CTRL, 0x07u, 0x00u);
    write8_rmw(d, REG_WLRF1 + 3u, 0x07u, 0x00u);
}

/* rtw_mac_power_switch's test: 1 when the MAC is powered, e.g. left on by an earlier session of this car start. */
static int mac_powered(struct rtl8821c_dev *d)
{
    if (rtl8821c_read16(d, REG_MCUFW_CTRL) == 0xc078u) /* firmware alive: wake it */
        rtl8821c_write8(d, 0xfe58u, (uint8_t)((rtl8821c_read8(d, 0xfe58u) ^ 0x80u) & 0x80u));
    if (rtl8821c_read8(d, REG_CR) == 0xeau)
        return 0;
    return (rtl8821c_read8(d, REG_SYS_STATUS1 + 1u) & 0x01u) ? 0 : 1;
}

/* card_disable_flow_8821c, USB entries (rtw8821c.c:1381-1560) */
static int power_off_seq(struct rtl8821c_dev *d)
{
    write8_rmw(d, 0x0093u, 0x08u, 0x00u);
    rtl8821c_write8(d, 0x001fu, 0x00u);
    write8_rmw(d, 0x0049u, 0x02u, 0x00u);
    write8_rmw(d, 0x0006u, 0x01u, 0x01u);
    write8_rmw(d, 0x0002u, 0x02u, 0x00u);
    write8_rmw(d, 0x10c3u, 0x01u, 0x00u);
    write8_rmw(d, 0x0005u, 0x02u, 0x02u);
    if (poll8(d, 0x0005u, 0x02u, 0x00u, 2000) != 0) {
        LOGW(TAG, "power-off: 0x0005 bit 1 did not clear");
        return -1;
    }
    write8_rmw(d, 0x0020u, 0x08u, 0x00u);
    write8_rmw(d, 0x0000u, 0x20u, 0x20u);
    rtl8821c_write8(d, 0x0007u, 0x20u);
    write8_rmw(d, 0x0067u, 0x20u, 0x00u);
    write8_rmw(d, 0x004au, 0x01u, 0x00u);
    write8_rmw(d, 0x0081u, 0xc0u, 0x00u);
    write8_rmw(d, 0x0005u, 0x18u, 0x08u);
    write8_rmw(d, 0x0090u, 0x02u, 0x00u);
    return 0;
}

static int power_on_seq(struct rtl8821c_dev *d)
{
    (void)rtl8821c_read32(d, REG_SYS_CFG1);
    if (d->io_errors) {
        LOGE(TAG, "the dongle does not answer register reads");
        return -1;
    }
    pre_system_cfg(d);
    if (mac_powered(d)) {
        LOGI(TAG, "MAC already powered: power-cycling it");
        (void)power_off_seq(d);
        pre_system_cfg(d);
    }
    if (d->io_errors) {
        LOGE(TAG, "register access fails (%u transfers)", d->io_errors);
        return -1;
    }

    /* card_enable_flow_8821c (USB path, rtw8821c.c:1239-1379) */
    write8_rmw(d, 0x004au, 0x01u, 0x00u);
    write8_rmw(d, 0x0005u, 0x98u, 0x00u);
    write8_rmw(d, 0x0020u, 0x01u, 0x01u);
    msleep_wait(1);
    write8_rmw(d, 0x0000u, 0x20u, 0x00u);
    write8_rmw(d, 0x0005u, 0x1cu, 0x00u);
    if (poll8(d, 0x0006u, 0x02u, 0x02u, 2000) != 0) {
        LOGE(TAG, "power-on: 0x0006 bit 1 (power ready) did not set");
        return -1;
    }
    write8_rmw(d, 0x0006u, 0x01u, 0x01u);
    write8_rmw(d, 0x0005u, 0x80u, 0x00u);
    write8_rmw(d, 0x0005u, 0x18u, 0x00u);
    write8_rmw(d, 0x10c3u, 0x01u, 0x01u);
    write8_rmw(d, 0x0005u, 0x01u, 0x01u);
    if (poll8(d, 0x0005u, 0x01u, 0x00u, 2000) != 0) {
        LOGE(TAG, "power-on: 0x0005 bit 0 did not clear");
        return -1;
    }
    write8_rmw(d, 0x0020u, 0x08u, 0x08u);
    write8_rmw(d, 0x007cu, 0x02u, 0x00u);

    /* Post-switch USB fixup & system cfg (mac.c:314-353) */
    write8_rmw(d, REG_SYS_STATUS1 + 1u, 0x01u, 0x00u);
    rtl8821c_write32(d, REG_CPU_DMEM_CON,
                     rtl8821c_read32(d, REG_CPU_DMEM_CON) | (1u << 16) | (1u << 8));
    write8_rmw(d, REG_SYS_FUNC_EN + 1u, 0xd8u, 0xd8u);
    write8_rmw(d, REG_CR_EXT + 3u, 0x0fu, 0x0cu);
    if (rtl8821c_read32(d, REG_MCUFW_CTRL) & (1u << 20)) {
        rtl8821c_write32_mask(d, REG_MCUFW_CTRL, 1u << 20, 0);
        rtl8821c_write32_mask(d, REG_GPIO_MUXCFG, 1u << 19, 0);
    }
    d->cut_version = (uint8_t)((rtl8821c_read32(d, REG_SYS_CFG1) >> 12) & 0x0fu);
    return 0;
}

/* ---- EFUSE ----
 * Each byte costs at least four register transfers, and the whole chip 2,000 of them: 1.3 s on the CIC, over 2 s while
 * it starts up. So the map is read only as far as it goes, and a copy of it is kept in a file. The copy is used when
 * this chip has the same bytes where it counts: the map's first ones, its end (data is only ever appended to an EFUSE),
 * the MAC address, which no two dongles share, the crystal's trim and the RFE type. Else, or if the file is damaged,
 * the map is read from the chip. */

#define EFUSE_FILE_MAGIC "RTLEFUS1"

static uint32_t crc32_of(const uint8_t *p, size_t n)
{
    uint32_t c = 0xffffffffu;
    while (n--) {
        c ^= *p++;
        for (int i = 0; i < 8; i++)
            c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1u)));
    }
    return ~c;
}

/* File: magic, length (LE16), the physical bytes up to the map's end, CRC-32 of all before it. Returns the length. */
static size_t efuse_file_load(const char *path, uint8_t phys[EFUSE_SZ])
{
    uint8_t b[10u + EFUSE_END + 4u + 1u];
    FILE *f = fopen(path, "rb");
    if (!f)
        return 0;
    size_t got = fread(b, 1, sizeof(b), f), n;
    fclose(f);
    if (got < 15u || memcmp(b, EFUSE_FILE_MAGIC, 8) != 0)
        return 0;
    n = le16(b + 8);
    if (n == 0 || n > EFUSE_END || got != 10u + n + 4u || crc32_of(b, 10u + n) != le32(b + 10u + n))
        return 0;
    memcpy(phys, b + 10, n);
    return n;
}

static void efuse_file_save(const char *path, const uint8_t *phys, size_t n)
{
    uint8_t b[10u + EFUSE_END + 4u];
    FILE *f = fopen(path, "wb");
    int ok;
    if (!f) {
        LOGW(TAG, "cannot write %s: the EFUSE is read again at the next start", path);
        return;
    }
    memcpy(b, EFUSE_FILE_MAGIC, 8);
    b[8] = (uint8_t)n;
    b[9] = (uint8_t)(n >> 8);
    memcpy(b + 10, phys, n);
    put_le32(b + 10u + n, crc32_of(b, 10u + n));
    ok = fwrite(b, 1, 10u + n + 4u, f) == 10u + n + 4u;
    if (fclose(f) != 0 || !ok) {
        LOGW(TAG, "cannot write %s: the EFUSE is read again at the next start", path);
        remove(path);
    }
}

/* One physical byte. *ctl: EFUSE_CTRL as last read. */
static int efuse_byte(struct rtl8821c_dev *d, uint32_t *ctl, size_t addr, uint8_t *out)
{
    unsigned errs = d->io_errors;
    int tries = 2000;
    uint32_t v;
    rtl8821c_write32(d, REG_EFUSE_CTRL, (*ctl & ~0x8003ffffu) | ((uint32_t)addr << 8));
    do {
        v = rtl8821c_read32(d, REG_EFUSE_CTRL);
    } while (!(v & (1u << 31)) && d->io_errors == errs && --tries > 0);
    if (!(v & (1u << 31)) || d->io_errors != errs) {
        LOGE(TAG, "EFUSE read failed at 0x%03x (%u transfer errors)", (unsigned)addr, d->io_errors);
        return -1;
    }
    *ctl = v;
    *out = (uint8_t)(v & 0xffu);
    return 0;
}

/* Whether the kept copy (n bytes) is this chip's: 1, 0, or -1 if the EFUSE does not read. */
static int efuse_same(struct rtl8821c_dev *d, uint32_t *ctl, const uint8_t *phys, size_t n)
{
    static const uint16_t logical[] = {0x107, 0x108, 0x109, 0x10a, 0x10b, 0x10c, 0xb9, 0xca};
    uint8_t log[EFUSE_SZ], v;
    uint16_t where[EFUSE_SZ];
    size_t i;
    if (efuse_walk(phys, n, log, where) != 0)
        return 0;
    for (i = 0; i < 6u; i++)
        if (where[logical[i]] == 0xffffu)
            return 0; /* no MAC address to know it by */
    for (i = 0; i < 4u + sizeof(logical) / sizeof(logical[0]) + 1u; i++) {
        size_t at = i < 4u ? i : i < 4u + sizeof(logical) / sizeof(logical[0]) ? where[logical[i - 4u]] : n - 1u;
        if (at == 0xffffu || at >= n)
            continue;
        if (efuse_byte(d, ctl, at, &v) != 0)
            return -1;
        if (v != phys[at])
            return 0;
    }
    return 1;
}

static int read_efuse_hw(struct rtl8821c_dev *d, const char *file)
{
    uint8_t phys[EFUSE_SZ], log[EFUSE_SZ];
    size_t have = 0, need, kept;
    int same;
    rtl8821c_write32_mask(d, REG_LDO_EFUSE_CTRL, 0x300u, 0u); /* Wi-Fi bank */
    write8_rmw(d, 0x0037u, 0x80u, 0x00u);                     /* disable 2.5V LDO */

    uint32_t ctl = rtl8821c_read32(d, REG_EFUSE_CTRL);
    memset(phys, 0xff, sizeof(phys));
    if (file && (kept = efuse_file_load(file, phys)) != 0) {
        same = efuse_same(d, &ctl, phys, kept);
        if (same < 0)
            return -1;
        if (same) {
            have = kept;
            d->efuse_from_file = 1;
        } else {
            LOGI(TAG, "the kept EFUSE copy is not this dongle's: reading its own");
            memset(phys, 0xff, sizeof(phys));
        }
    }
    while ((need = efuse_walk(phys, have, log, NULL)) != 0)
        for (; have < need; have++)
            if (efuse_byte(d, &ctl, have, &phys[have]) != 0)
                return -1;
    efuse_fields(log, &d->efuse);
    if (file && !d->efuse_from_file && have)
        efuse_file_save(file, phys, have);
    return 0;
}

/* ---- 3081 MCU Firmware Download (mac.c:459-833) ---- */

/* use_saved: BCN_CTRL and CR+1 are not read but taken from the last upload that read them (a TIM update: nothing else
 * writes them while the AP runs). */
static int write_rsvd_page_x(struct rtl8821c_dev *d, uint16_t pg_addr, const struct rtl8821c_tx_meta *m,
                             const uint8_t *data, size_t len, int use_saved)
{
    /* fw.c rtw_fw_write_data_rsvd_page */
    uint8_t pkt[RTL8821C_TX_DESC_SZ + 4100u];
    int rc = 0;
    if (len > 4097u)
        return -1;
    uint8_t b_bcn = use_saved ? d->rsvd_bcn_ctrl : rtl8821c_read8(d, REG_BCN_CTRL);
    rtl8821c_write16(d, REG_FIFOPAGE_CTRL_2, (uint16_t)((pg_addr & 0x0fffu) | 0x8000u));
    uint8_t b_cr1 = use_saved ? d->rsvd_cr1 : rtl8821c_read8(d, REG_CR + 1u);
    d->rsvd_bcn_ctrl = b_bcn;
    d->rsvd_cr1 = b_cr1;
    rtl8821c_write8(d, REG_CR + 1u, (uint8_t)(b_cr1 | 0x01u)); /* BIT_ENSWBCN */
    rtl8821c_write8(d, REG_BCN_CTRL, (uint8_t)((b_bcn & ~0x08u) | 0x10u));

    rtl8821c_fill_tx_desc(m, (uint16_t)len, pkt);
    memcpy(pkt + RTL8821C_TX_DESC_SZ, data, len);
    int ep = d->qsel_to_ep[RTL_QSEL_BEACON];
    if (d->usb->bulk_out(d->usb, ep, pkt, RTL8821C_TX_DESC_SZ + len) != 0) {
        LOGE(TAG, "reserved page: bulk OUT of %u bytes on endpoint %d failed",
             (unsigned)(RTL8821C_TX_DESC_SZ + len), ep);
        rc = -1;
    } else if (poll8(d, REG_FIFOPAGE_CTRL_2 + 1u, 0x80u, 0x80u, 1000) != 0) { /* BIT_BCN_VALID_V1 */
        LOGE(TAG, "reserved page: the chip did not take it (page %u, %u bytes)", (unsigned)pg_addr,
             (unsigned)len);
        rc = -1;
    }
    rtl8821c_write16(d, REG_FIFOPAGE_CTRL_2, (uint16_t)(RSVD_BOUNDARY | 0x8000u));
    rtl8821c_write8(d, REG_BCN_CTRL, b_bcn);
    rtl8821c_write8(d, REG_CR + 1u, b_cr1);
    return rc;
}

static int write_rsvd_page(struct rtl8821c_dev *d, uint16_t pg_addr,
                           const struct rtl8821c_tx_meta *m, const uint8_t *data, size_t len)
{
    return write_rsvd_page_x(d, pg_addr, m, data, len, 0);
}

static int download_fw_section(struct rtl8821c_dev *d, const uint8_t *sec, uint32_t len,
                               uint32_t dst_addr)
{
    struct rtl8821c_tx_meta m;
    memset(&m, 0, sizeof(m));
    m.qsel = RTL_QSEL_BEACON;

    dst_addr &= 0x7fffffffu;
    rtl8821c_write32_mask(d, REG_DDMA_CH0CTRL, 1u << 25, 1u); /* clear chksum */
    uint32_t off = 0;
    int first = 1;
    while (off < len) {
        uint32_t chunk = len - off;
        if (chunk > 4096u)
            chunk = 4096u;
        uint32_t tx_len = chunk;
        /* USB 512-byte multiple workaround (mac.c:550-552). */
        uint8_t tmp[4098];
        memcpy(tmp, sec + off, chunk);
        if (((tx_len + RTL8821C_TX_DESC_SZ) & 511u) == 0) {
            tmp[tx_len++] = 0;
        }
        if (write_rsvd_page(d, 0, &m, tmp, tx_len) != 0)
            return -1;

        /* Trigger internal DDMA from TX FIFO page 0 (+48B desc) to MCU RAM. */
        rtl8821c_write32(d, REG_DDMA_CH0SA, OCPBASE_TXBUF_88XX + RTL8821C_TX_DESC_SZ);
        rtl8821c_write32(d, REG_DDMA_CH0DA, dst_addr + off);
        uint32_t ctrl = (1u << 31) | (1u << 29) | (first ? 0u : (1u << 24)) | chunk;
        rtl8821c_write32(d, REG_DDMA_CH0CTRL, ctrl);
        if (poll32(d, REG_DDMA_CH0CTRL, 1u << 31, 0, 2000, 50) != 0) {
            LOGE(TAG, "DDMA timeout at dst=0x%08x off=%u", (unsigned)dst_addr, (unsigned)off);
            return -1;
        }
        off += chunk;
        first = 0;
    }
    /* check_fw_checksum: IMEM and EMEM (below DMEM's 0x200000) set IMEM_DW_OK | IMEM_CHKSUM_OK, DMEM its own two. */
    uint8_t dw_ok = dst_addr < 0x00200000u ? 0x08u : 0x20u;
    uint8_t ck_ok = dst_addr < 0x00200000u ? 0x10u : 0x40u;
    uint8_t ctl = rtl8821c_read8(d, REG_MCUFW_CTRL);
    if (rtl8821c_read32(d, REG_DDMA_CH0CTRL) & (1u << 27)) {
        rtl8821c_write8(d, REG_MCUFW_CTRL, (uint8_t)((ctl | dw_ok) & ~ck_ok));
        LOGE(TAG, "DDMA checksum failed for dst=0x%08x", (unsigned)dst_addr);
        return -1;
    }
    rtl8821c_write8(d, REG_MCUFW_CTRL, (uint8_t)(ctl | dw_ok | ck_ok));
    return 0;
}

/* struct rtw_fw_hdr (fw.h:316): 64 bytes, then DMEM, IMEM and EMEM, each followed by an 8-byte checksum that is not in
 * the header's size. The three sections fill the file exactly (mac.c check_firmware_size). */
int rtl8821c_parse_fw(const uint8_t *fw, size_t fw_len, struct rtl8821c_fw_layout *out)
{
    if (!fw || !out || fw_len < 64u)
        return -1;
    if ((le16(fw) & 0xfff0u) != 0x8820u)
        return -1;
    out->dmem_addr = le32(fw + 0x20);
    out->dmem_size = le32(fw + 0x24);
    out->imem_size = le32(fw + 0x30);
    out->emem_size = (fw[0x18] & (1u << 4)) ? le32(fw + 0x34) : 0u; /* mem_usage: has EMEM */
    out->emem_addr = le32(fw + 0x38);
    out->imem_addr = le32(fw + 0x3c);
    if (out->dmem_size > fw_len || out->imem_size > fw_len || out->emem_size > fw_len)
        return -1;
    out->dmem_size += 8u;
    out->imem_size += 8u;
    if (out->emem_size)
        out->emem_size += 8u;
    return 64u + (size_t)out->dmem_size + out->imem_size + out->emem_size == fw_len ? 0 : -1;
}

static int download_firmware(struct rtl8821c_dev *d, const uint8_t *fw, size_t fw_len)
{
    struct rtl8821c_fw_layout l;
    if (rtl8821c_parse_fw(fw, fw_len, &l) != 0) {
        LOGE(TAG, "WLAN firmware file is not an RTL8821C image (%u bytes)", (unsigned)fw_len);
        return -1;
    }

    uint32_t lte_bak = ltecoex_read(d, 0x38u);
    /* Disable WLAN CPU */
    write8_rmw(d, REG_SYS_FUNC_EN + 1u, 0x04u, 0x00u);
    write8_rmw(d, REG_RSV_CTRL + 1u, 0x01u, 0x00u);

    /* Backup & set download regs (download_firmware_reg_backup) */
    uint8_t b_pq = rtl8821c_read8(d, REG_TXDMA_PQ_MAP + 1u);
    uint8_t b_cr = rtl8821c_read8(d, REG_CR);
    rtl8821c_write8(d, REG_TXDMA_PQ_MAP + 1u, 0xc0u); /* HIQ -> high */
    rtl8821c_write8(d, REG_CR, 0x05u);                /* HCI_TXDMA_EN | TXDMA_EN */
    rtl8821c_write32(d, REG_H2CQ_CSR, 1u << 31);
    uint16_t b_pg1 = rtl8821c_read16(d, REG_FIFOPAGE_INFO_1);
    uint32_t b_rqpn = rtl8821c_read32(d, REG_RQPN_CTRL_2) | (1u << 31);
    rtl8821c_write16(d, REG_FIFOPAGE_INFO_1, 0x200u);
    rtl8821c_write32(d, REG_RQPN_CTRL_2, b_rqpn);
    uint8_t b_bcn = rtl8821c_read8(d, REG_BCN_CTRL);
    rtl8821c_write8(d, REG_BCN_CTRL, (uint8_t)((b_bcn & ~0x08u) | 0x10u));

    /* Reset CPU platform */
    write8_rmw(d, REG_CPU_DMEM_CON + 2u, 0x01u, 0x00u);
    write8_rmw(d, 0x0009u, 0x40u, 0x00u);
    write8_rmw(d, REG_CPU_DMEM_CON + 2u, 0x01u, 0x01u);
    write8_rmw(d, 0x0009u, 0x40u, 0x40u);

    rtl8821c_write16(d, REG_MCUFW_CTRL,
                     (uint16_t)((rtl8821c_read16(d, REG_MCUFW_CTRL) & 0x3800u) | 0x0001u));

    const uint8_t *p = fw + 64u;
    if (download_fw_section(d, p, l.dmem_size, l.dmem_addr) != 0 ||
        download_fw_section(d, p + l.dmem_size, l.imem_size, l.imem_addr) != 0 ||
        (l.emem_size && download_fw_section(d, p + l.dmem_size + l.imem_size, l.emem_size,
                                            l.emem_addr) != 0)) {
        write8_rmw(d, REG_MCUFW_CTRL, 0x01u, 0x00u);
        write8_rmw(d, REG_SYS_FUNC_EN + 1u, 0x04u, 0x04u);
        return -1;
    }

    /* Restore regs */
    rtl8821c_write8(d, REG_TXDMA_PQ_MAP + 1u, b_pq);
    rtl8821c_write8(d, REG_CR, b_cr);
    rtl8821c_write32(d, REG_H2CQ_CSR, 1u << 31);
    rtl8821c_write16(d, REG_FIFOPAGE_INFO_1, b_pg1);
    rtl8821c_write32(d, REG_RQPN_CTRL_2, b_rqpn);
    rtl8821c_write8(d, REG_BCN_CTRL, b_bcn);

    /* download_firmware_end_flow: FW_DW_RDY=1, MCUFWDL_EN=0; then start the WLAN CPU */
    rtl8821c_write32(d, REG_TXDMA_STATUS, 0x04u);
    uint16_t ctl = rtl8821c_read16(d, REG_MCUFW_CTRL);
    if ((ctl & 0x0050u) == 0x0050u)
        rtl8821c_write16(d, REG_MCUFW_CTRL, (uint16_t)((ctl | (1u << 14)) & ~1u));
    write8_rmw(d, REG_RSV_CTRL + 1u, 0x01u, 0x01u);
    write8_rmw(d, REG_SYS_FUNC_EN + 1u, 0x04u, 0x04u);
    ltecoex_write(d, 0x38u, lte_bak);

    for (int i = 0; i < 400; i++) {
        ctl = rtl8821c_read16(d, REG_MCUFW_CTRL);
        if ((ctl & 0xcfffu) == 0xc078u) { /* FW_READY_MASK, FW_READY */
            LOGI(TAG, "RTL8821C WLAN firmware running (ver %u.%u)", (unsigned)le16(fw + 4),
                 (unsigned)fw[6]);
            return 0;
        }
        msleep_wait(5);
    }
    LOGE(TAG, "RTL8821C WLAN firmware did not reach 0xC078 (got 0x%04x)", (unsigned)ctl);
    return -1;
}

/* ---- H2C commands (both 8-byte mailbox and 32-byte PKT H2C) ---- */

static int send_h2c_cmd(struct rtl8821c_dev *d, const uint8_t cmd[8])
{
    uint8_t box = d->h2c_seq++ & 3u;
    if (poll8(d, REG_HMETFR, (uint8_t)(1u << box), 0, 200) != 0)
        return -1;
    /* The extension word first: writing the box itself hands the command to the firmware. */
    rtl8821c_write32(d, (uint16_t)(0x01f0u + (uint16_t)box * 4u), le32(cmd + 4));
    rtl8821c_write32(d, (uint16_t)(REG_HMEBOX0 + (uint16_t)box * 4u), le32(cmd));
    return 0;
}

/* A 32-byte H2C packet: category 0x01, command 0xFF, the sub-command, total length (8-byte header + body), sequence,
 * then the body at byte 8 (fw.h rtw_h2c_pkt_set_header). */
static int send_h2c_pkt(struct rtl8821c_dev *d, uint8_t sub_cmd, const uint8_t *body, size_t body_len)
{
    struct rtl8821c_tx_meta m;
    uint8_t pkt[32];
    if (body_len > sizeof(pkt) - 8u)
        return -1;
    memset(pkt, 0, sizeof(pkt));
    pkt[0] = 0x01u;
    pkt[1] = 0xffu;
    pkt[2] = sub_cmd;
    pkt[4] = (uint8_t)(8u + body_len);
    pkt[6] = (uint8_t)(d->h2c_pkt_seq & 0xffu);
    pkt[7] = (uint8_t)(d->h2c_pkt_seq >> 8);
    d->h2c_pkt_seq++;
    memcpy(pkt + 8, body, body_len);
    memset(&m, 0, sizeof(m));
    m.qsel = RTL_QSEL_H2C;
    return rtl8821c_tx_frame(d, &m, pkt, sizeof(pkt));
}

/* ---- Conditional PHY table loader (phy.c:1195-1281) ---- */

static void run_phy_table(struct rtl8821c_dev *d, const uint32_t *tbl, size_t count, int kind)
{
    /* kind: 0 = BB/AGC (32-bit MMIO), 1 = RF Path A (SIPI). */
    uint8_t drv_cut = d->cut_version ? d->cut_version : 15u;
    uint8_t drv_pkg = d->efuse.pkg_type ? d->efuse.pkg_type : 15u;
    uint8_t drv_intf = 2u; /* INTF_USB */
    uint8_t drv_rfe = d->efuse.rfe_option_full >> 3;

    uint32_t pos_w = 0;
    int matched = 1, skipped = 0;

    for (size_t i = 0; i + 1u < count; i += 2u) {
        uint32_t a = tbl[i], v = tbl[i + 1u];
        if (a & (1u << 31)) { /* pos */
            uint8_t br = (uint8_t)((a >> 28) & 3u);
            if (br == 3u) { /* ENDIF */
                matched = 1;
                skipped = 0;
            } else if (br == 2u) { /* ELSE */
                matched = skipped ? 0 : 1;
            } else { /* IF / ELIF */
                pos_w = a;
            }
        } else if (a & (1u << 30)) { /* neg */
            if (!skipped) {
                uint8_t c_cut = (uint8_t)((pos_w >> 24) & 0x0fu);
                uint8_t c_pkg = (uint8_t)((pos_w >> 12) & 0x0fu);
                uint8_t c_intf = (uint8_t)((pos_w >> 8) & 0x0fu);
                uint8_t c_rfe = (uint8_t)(pos_w & 0xffu);
                int ok = 1;
                if (c_cut && c_cut != drv_cut)
                    ok = 0;
                if (c_pkg && c_pkg != drv_pkg)
                    ok = 0;
                if (c_intf && c_intf != drv_intf)
                    ok = 0;
                if (c_rfe != drv_rfe)
                    ok = 0;
                matched = ok;
                skipped = ok;
            } else {
                matched = 0;
            }
        } else if (matched) {
            if (kind == 0) {
                if (a == 0xfeu)
                    msleep_wait(50);
                else if (a == 0xfdu)
                    msleep_wait(5);
                else if (a == 0xfcu)
                    msleep_wait(1);
                else if (a == 0xfbu)
                    settle_us(50);
                else if (a == 0xfau)
                    settle_us(5);
                else if (a == 0xf9u)
                    settle_us(1);
                else
                    rtl8821c_write32(d, (uint16_t)a, v);
            } else {
                if (a == 0xffeu)
                    msleep_wait(50);
                else if (a == 0xfeu)
                    settle_us(100);
                else
                    rf_write(d, (uint8_t)a, 0xfffffu, v);
            }
        }
    }
}

/* ---- 5 GHz BT coexistence & DPDT switch ---- */

static void coex_init_5g(struct rtl8821c_dev *d)
{
    uint8_t rfe = d->efuse.rfe_option;
    int ant_sw = !(rfe == 5 || rfe == 6 || rfe == 13 || rfe == 14);
    int polarity = (rfe == 3 || rfe == 4 || rfe == 11 || rfe == 12);

    /* Clear debug pin overrides */
    rtl8821c_write32_mask(d, REG_PAD_CTRL1, (1u << 24) | (1u << 20) | (1u << 15), 0);
    rtl8821c_write32_mask(d, REG_GPIO_MUXCFG, 1u << 19, 0);
    rtl8821c_write32_mask(d, REG_SYS_SDIO_CTRL, (1u << 27) | (1u << 18), 0);
    rtl8821c_write32(d, REG_GPIO_MUXCFG,
                     rtl8821c_read32(d, REG_GPIO_MUXCFG) | (1u << 9) | (1u << 5)); /* 3-wire PTA */
    rtl8821c_write8(d, 0xff1au, 0x00u);
    write8_rmw(d, REG_BCN_CTRL, 0x08u, 0x08u);
    write8_rmw(d, REG_BT_TDMA_TIME, 0x3fu, 5u);
    rtl8821c_write8(d, REG_BT_STAT_CTRL, 1u);
    write8_rmw(d, REG_QUEUE_CTRL, 0x30u, 0x10u);
    rtl8821c_write16(d, REG_BT_COEX_V2, (uint16_t)(rtl8821c_read16(d, REG_BT_COEX_V2) | (1u << 12)));
    rtl8821c_write32(d, REG_BT_COEX_TABLE_H, /* TX response, beacon, beacon queue: high priority */
                     rtl8821c_read32(d, REG_BT_COEX_TABLE_H) | (1u << 3) | (1u << 4) | (1u << 27));
    /* Scoreboard: active + on/off + FIX2M=1 (8821c legacy def) */
    rtl8821c_write16(d, REG_WIFI_BT_INFO, 0x8403u);

    /* LTECOEX 0x38: GNT_WL = SW_HIGH (3), GNT_BT = HW_PTA (0) */
    uint32_t v38 = ltecoex_read(d, 0x38u);
    v38 &= ~0x0000ff00u;
    v38 |= (3u << 12) | (3u << 8);
    ltecoex_write(d, 0x38u, v38);
    write8_rmw(d, REG_SYS_SDIO_CTRL + 3u, 0x04u, 0x04u);

    if (ant_sw) {
        rtl8821c_write32_mask(d, REG_LED_CFG, (1u << 23) | (1u << 24), 2u);
        uint32_t regval;
        if (!d->efuse.rfe_btg)
            regval = polarity ? 0x2u : 0x1u;
        else if (rfe == 7 || rfe == 10 || rfe == 15)
            regval = 0x3u;
        else
            regval = 0x2u;
        rtl8821c_write32_mask(d, REG_RFE_CTRL8, 0xf00000ffu, (regval << 28) | 0x77u);
        write8_rmw(d, REG_CTRL_TYPE, 0x30u, 0x30u);
    }

    /* PTA tables + TDMA OFF */
    uint32_t pta = d->efuse.share_ant ? 0x55555555u : 0xffffffffu;
    rtl8821c_write32(d, REG_BT_COEX_TABLE0, pta);
    rtl8821c_write32(d, REG_BT_COEX_TABLE1, pta);
    rtl8821c_write32(d, REG_BT_COEX_BRK_TABLE, 0xf0ffffffu);
    uint8_t tdma[8] = {0x60, 0x00, 0x00, 0x00, (uint8_t)(d->efuse.share_ant ? 0x00 : 0x40), 0, 0, 0};
    (void)send_h2c_cmd(d, tdma);
}

/* ---- MAC, FIFO, PHY init ---- */

static int mac_phy_init(struct rtl8821c_dev *d)
{
    int n = d->usb->num_out_eps;
    /* RQPN page counts from page_table_8821c[n] (rtw8821c.c:1617-1624). */
    static const uint16_t pg_tbl[5][5] = {
        {16, 16, 16, 14, 1}, {16, 16, 16, 14, 1}, {16, 16, 0, 0, 1},
        {16, 16, 16, 0, 1},  {16, 16, 16, 14, 1},
    };
    if (n < 2 || n > 4) {
        LOGE(TAG, "%d bulk OUT endpoints: the RTL8821C's queue maps are for 2 to 4", n);
        return -1;
    }
    /* rqpn_table_8821c through BIT_TXDMA_*Q_MAP (EXTRA 0, LOW 1, NORMAL 2, HIGH 3): the queue map setup_ep_map has. */
    static const uint16_t pq_map[5] = {0, 0, 0xfea0u, 0xf5a0u, 0xc5a0u};

    /* txdma_queue_mapping */
    rtl8821c_write16(d, REG_TXDMA_PQ_MAP, pq_map[n]);
    rtl8821c_write8(d, REG_CR, 0x00u);
    rtl8821c_write8(d, REG_CR, 0xffu); /* MAC_TRX_ENABLE */
    rtl8821c_write32(d, REG_H2CQ_CSR, 1u << 31);
    write8_rmw(d, REG_TXDMA_PQ_MAP, 0x01u, 0x01u); /* BIT_RXDMA_ARBBW_EN */

    /* __priority_queue_cfg */
    uint16_t hq = pg_tbl[n][0], nq = pg_tbl[n][1], lq = pg_tbl[n][2], exq = pg_tbl[n][3];
    uint16_t pubq = (uint16_t)(RSVD_BOUNDARY - hq - nq - lq - exq - pg_tbl[n][4]);
    rtl8821c_write16(d, REG_FIFOPAGE_INFO_1, hq);
    rtl8821c_write16(d, REG_FIFOPAGE_INFO_2, lq);
    rtl8821c_write16(d, REG_FIFOPAGE_INFO_3, nq);
    rtl8821c_write16(d, REG_FIFOPAGE_INFO_4, exq);
    rtl8821c_write16(d, REG_FIFOPAGE_INFO_5, pubq);
    rtl8821c_write32_mask(d, REG_RQPN_CTRL_2, 1u << 31, 1u);
    rtl8821c_write16(d, REG_FIFOPAGE_CTRL_2, RSVD_BOUNDARY);
    write8_rmw(d, REG_FWHW_TXQ_CTRL + 2u, 0x10u, 0x10u); /* BIT_EN_WR_FREE_TAIL */
    rtl8821c_write16(d, REG_BCNQ_BDNY_V1, RSVD_BOUNDARY);
    rtl8821c_write16(d, REG_FIFOPAGE_CTRL_2 + 2u, RSVD_BOUNDARY);
    rtl8821c_write16(d, REG_BCNQ1_BDNY_V1, RSVD_BOUNDARY);
    rtl8821c_write32(d, REG_RXFF_BNDY, 0x3effu);

    /* USB TX agg & LLT init */
    write8_rmw(d, REG_AUTO_LLT_V1, 0xf0u, 0x30u);
    rtl8821c_write8(d, REG_AUTO_LLT_V1 + 3u, 3u);
    write8_rmw(d, REG_TXDMA_OFFSET_CHK + 1u, 0x02u, 0x02u);
    write8_rmw(d, REG_AUTO_LLT_V1, 0x01u, 0x01u);
    if (poll8(d, REG_AUTO_LLT_V1, 0x01u, 0x00u, 1000) != 0) {
        LOGE(TAG, "TX FIFO link list init did not finish");
        return -1;
    }
    rtl8821c_write8(d, REG_CR + 3u, 0x00u);

    /* init_h2c: the H2C packet ring, in bytes of the TX FIFO */
    uint32_t ring = RSVD_H2CQ_ADDR << TX_PAGE_SHIFT, ring_sz = RSVD_H2CQ_PAGES << TX_PAGE_SHIFT;
    rtl8821c_write32(d, REG_H2C_HEAD, (rtl8821c_read32(d, REG_H2C_HEAD) & 0xfffc0000u) | ring);
    rtl8821c_write32(d, REG_H2C_READ_ADDR, (rtl8821c_read32(d, REG_H2C_READ_ADDR) & 0xfffc0000u) | ring);
    rtl8821c_write32(d, REG_H2C_TAIL,
                     (rtl8821c_read32(d, REG_H2C_TAIL) & 0xfffc0000u) | (ring + ring_sz));
    write8_rmw(d, REG_H2C_INFO, 0x03u, 0x01u);
    write8_rmw(d, REG_H2C_INFO, 0x04u, 0x04u);
    write8_rmw(d, REG_TXDMA_OFFSET_CHK + 1u, 0x80u, 0x80u);
    uint32_t wp = rtl8821c_read32(d, REG_H2C_PKT_WRITEADDR) & 0x3ffffu;
    uint32_t rp = rtl8821c_read32(d, REG_H2C_PKT_READADDR) & 0x3ffffu;
    if ((wp >= rp ? ring_sz - (wp - rp) : rp - wp) != ring_sz) {
        LOGE(TAG, "H2C ring mismatch (write 0x%05x, read 0x%05x)", (unsigned)wp, (unsigned)rp);
        return -1;
    }

    /* rtw8821c_mac_init: protocol */
    rtl8821c_write8(d, REG_AMPDU_MAX_TIME_V1, 0x70u);
    write8_rmw(d, 0x045eu, 0x04u, 0x04u);  /* TX_HANG_CTRL: EN_EOF_V1 */
    rtl8821c_write8(d, 0x04e5u, 0xe4u);    /* PRECNT_CTRL = 0x1e4 | EN_PRECNT */
    rtl8821c_write8(d, 0x04e6u, 0x09u);
    rtl8821c_write32(d, REG_PROT_MODE_CTRL, 0x202008ffu);
    rtl8821c_write16(d, REG_BAR_MODE_CTRL + 2u, 0x0801u);
    rtl8821c_write8(d, 0x1448u, 0x06u);    /* FAST_EDCA VO, VI, BE, BK */
    rtl8821c_write8(d, 0x144au, 0x06u);
    rtl8821c_write8(d, 0x144cu, 0x06u);
    rtl8821c_write8(d, 0x144eu, 0x06u);
    write8_rmw(d, 0x0480u, 0x20u, 0x20u);  /* INIRTS_RATE_SEL */
    /* EDCA */
    write8_rmw(d, 0x05b4u, 0x70u, 0x00u);  /* TIMER0_SRC_SEL */
    rtl8821c_write16(d, 0x0522u, 0x0000u); /* TXPAUSE */
    rtl8821c_write8(d, 0x051bu, 0x09u);    /* SLOT */
    rtl8821c_write8(d, 0x0512u, 0x19u);    /* PIFS */
    rtl8821c_write32(d, 0x0514u, 0x10100e0au); /* SIFS */
    rtl8821c_write16(d, 0x0502u, 0x0186u); /* VO TXOP */
    rtl8821c_write16(d, 0x0506u, 0x03bcu); /* VI TXOP */
    rtl8821c_write32(d, 0x0544u, 0x001b0005u); /* RD_NAV_NXT */
    rtl8821c_write16(d, 0x055eu, 0x3030u); /* RXTSF_OFFSET_CCK */
    /* beacon */
    write8_rmw(d, REG_BCN_CTRL, 0x08u, 0x08u);
    rtl8821c_write32(d, 0x0540u, 0x00006404u); /* TBTT_PROHIBIT */
    rtl8821c_write8(d, 0x0558u, 0x04u);    /* DRVERLYINT */
    rtl8821c_write8(d, 0x0559u, 0x02u);    /* BCNDMATIM */
    write8_rmw(d, 0x0521u, 0x10u, 0x00u);  /* TX_PTCL_CTRL: SIFS_BK_EN */
    /* WMAC: every management, control (but reserved) and data subtype through */
    rtl8821c_write16(d, 0x06a0u, 0xffffu); /* RXFLTMAP0..2 */
    rtl8821c_write16(d, 0x06a2u, 0x0fffu);
    rtl8821c_write16(d, 0x06a4u, 0xffffu);
    rtl8821c_write8(d, REG_RX_PKT_LIMIT, 8u); /* ours, not rtw88's 24: 8 * 512 = 4096 B max MPDU */
    rtl8821c_write8(d, REG_TCR + 2u, 0x30u);
    rtl8821c_write8(d, REG_TCR + 1u, 0x30u);
    rtl8821c_write8(d, 0x0639u, 0x40u);    /* ACKTO_CCK */
    write8_rmw(d, 0x066cu, 0x02u, 0x02u);  /* WMAC_TRXPTCL_CTL_H */
    write8_rmw(d, 0x0718u, 0x40u, 0x40u);  /* SND_PTCL_CTRL: DIS_CHK_VHTSIGB_CRC */
    rtl8821c_write32(d, 0x07d8u, 0xb0810041u); /* WMAC_OPTION_FUNCTION + 8, + 4 */
    rtl8821c_write8(d, 0x07d4u, 0x98u);

    /* rtw_drv_info_cfg */
    rtl8821c_write8(d, REG_RX_DRVINFO_SZ, 4u); /* 32 B PHY status */
    write8_rmw(d, REG_TRXFF_BNDY + 1u, 0x0fu, 0x0fu);
    rtl8821c_write32_mask(d, 0x07d4u, (1u << 8) | (1u << 9), 0u);

    /* USB burst: DMA_MODE | BURST_CNT 3 | 512-byte bursts (High Speed) */
    rtl8821c_write8(d, REG_RXDMA_MODE, 0x1eu);
    rtl8821c_write16(d, REG_TXDMA_OFFSET_CHK,
                     (uint16_t)(rtl8821c_read16(d, REG_TXDMA_OFFSET_CHK) | (1u << 9)));
    /* RX aggregation in USB mode (bit 31 of RXDMA_AGG_PG_TH clear, as halmac's cfg_usb_rx_agg_88xx and rtw88's
     * rtw_usb_dynamic_rx_agg_v1 have it): the chip puts the packets waiting in its RX FIFO into one bulk IN transfer
     * until they reach the size threshold or the timeout runs out. With BIT_EN_PRE_CALC (halmac sets it always) the
     * size does not scale as the drivers' comments suggest; measured on an RTL8821CU with CarPlay traffic: size 1
     * gives transfers of at most ~1 KB (a longer packet alone), size 2 at most ~2 KB, so two full-size data frames
     * never share a transfer; size 3 went to 8.5 KB, size 4 to 12.9 KB. Size 3: full-size frames share transfers,
     * with room under the 16 KB of one bulk IN here (RTL_USB_MAX_BULK_SZ). Its ceiling is not known; a transfer that
     * fills the 16 KB ends inside a packet and rtl8821c_rx_cut carries that packet into the next one. Timeout 0x10,
     * half of what rtw88 and halmac use on High Speed. Off: size 0, timeout 1, one packet a transfer. */
    write8_rmw(d, REG_TXDMA_PQ_MAP, 0x04u, 0x04u); /* BIT_RXDMA_AGG_EN */
    write8_rmw(d, REG_RXDMA_AGG_PG_TH + 3u, 0x80u, 0x00u);
    if (d->rx_agg_enable) {
        rtl8821c_write32_mask(d, REG_RXDMA_AGG_PG_TH, 1u << 29, 1u); /* BIT_EN_PRE_CALC */
        rtl8821c_write16(d, REG_RXDMA_AGG_PG_TH, 0x1003u);           /* timeout 0x10, size 3 */
    } else {
        rtl8821c_write16(d, REG_RXDMA_AGG_PG_TH, 0x0100u); /* size=0, timeout=1 (1 MPDU/URB) */
    }

    /* rtw8821c_phy_set_param: BB & RF on, BB reset toggled, then the MAC/BB/AGC/RF tables */
    write8_rmw(d, REG_SYS_FUNC_EN, 0x40u, 0x40u);
    write8_rmw(d, REG_SYS_FUNC_EN, 0x03u, 0x03u);
    write8_rmw(d, REG_SYS_FUNC_EN, 0x03u, 0x00u);
    write8_rmw(d, REG_SYS_FUNC_EN, 0x03u, 0x03u);
    rtl8821c_write8(d, REG_RF_CTRL, 0x07u);
    settle_us(10);
    rtl8821c_write8(d, REG_WLRF1 + 3u, 0x07u);
    settle_us(10);
    rtl8821c_write32_mask(d, REG_RXPSEL, (1u << 28) | (1u << 29), 0u);

    for (size_t i = 0; i + 1u < RTL8821C_TBL_MAC_LEN; i += 2u)
        rtl8821c_write8(d, (uint16_t)rtl8821c_tbl_mac[i], (uint8_t)rtl8821c_tbl_mac[i + 1u]);
    run_phy_table(d, rtl8821c_tbl_bb, RTL8821C_TBL_BB_LEN, 0);
    run_phy_table(d, rtl8821c_tbl_agc, RTL8821C_TBL_AGC_LEN, 0);
    if (d->efuse.rfe_option == 2 || d->efuse.rfe_option == 4)
        run_phy_table(d, rtl8821c_tbl_agc_btg_type2, RTL8821C_TBL_AGC_BTG_TYPE2_LEN, 0);

    uint32_t rfe8 = 0x10000077u;
    if (d->efuse.rfe_option_full >= 0x28u && d->efuse.rfe_option_full <= 0x2fu)
        rfe8 = 0x00000073u;
    else if (d->efuse.rfe_option_full == 4u)
        rfe8 = 0x20000077u;
    rtl8821c_write32(d, REG_RFE_CTRL8, rfe8);

    run_phy_table(d, rtl8821c_tbl_rf_a, RTL8821C_TBL_RF_A_LEN, 1);

    /* Crystal cap */
    rtl8821c_write32_mask(d, REG_AFE_XTAL_CTRL, 0x7e000000u, d->efuse.xtal_k);
    rtl8821c_write32_mask(d, REG_AFE_PLL_CTRL, 0x0000007eu, d->efuse.xtal_k);
    rtl8821c_write32_mask(d, 0x0a2cu, (1u << 18) | (1u << 22), 0u); /* CCK0_FAREPORT */
    rtl8821c_write32_mask(d, REG_RXPSEL, (1u << 28) | (1u << 29), 3u);
    rtl8821c_write32(d, 0x1c94u, 0xafffafffu);

    /* H2C packets General Info (0x0D) and PHYDM Info (0x11) */
    uint8_t gen[4] = {0, 0, (uint8_t)(RSVD_FW_TXBUF_ADDR - RSVD_BOUNDARY), 0};
    /* RFE type, FW_RF_1T1R, cut, RX and TX antenna A */
    uint8_t pdm[8] = {d->efuse.rfe_option, 4u, d->cut_version, 0x11u, 0, 0, 0, 0};
    if (send_h2c_pkt(d, 0x0du, gen, sizeof(gen)) != 0 || send_h2c_pkt(d, 0x11u, pdm, sizeof(pdm)) != 0) {
        LOGE(TAG, "H2C packets not sent");
        return -1;
    }

    coex_init_5g(d);

    /* Enable Security CAM engine (sec.c:124-145): default_key_search + HW TX/RX decrypt/encrypt */
    rtl8821c_write16(d, REG_CR, (uint16_t)(rtl8821c_read16(d, REG_CR) | (1u << 9)));
    rtl8821c_write16(d, REG_SEC_CONFIG, (uint16_t)(rtl8821c_read16(d, REG_SEC_CONFIG) | 0x00cfu));

    /* RCR as rtw88's (main.c:2308, VHT_DACK, CBSSID_BCN) but without APP_FCS: pkt_len then has no FCS.
     * APP_MIC | APP_ICV | APP_PHYSTS | VHT_DACK | PKTCTL_DLEN | HTC_LOC_CTRL | CBSSID_BCN | AB | AM | APM */
    rtl8821c_write32(d, REG_RCR, 0x7410408eu);
    if (d->io_errors) {
        LOGE(TAG, "MAC/PHY init: %u register transfers failed", d->io_errors);
        return -1;
    }
    return 0;
}

int rtl8821c_boot(struct rtl8821c_dev *d, struct rtl_usb *usb, const uint8_t *fw, size_t fw_len,
                  const char *efuse_file)
{
    if (!d || !usb || !fw || !fw_len)
        return -1;
    memset(d, 0, sizeof(*d));
    d->usb = usb;
    d->rx_agg_enable = 1; /* several packets per bulk IN transfer: fewer transfers for the host to take */
    setup_ep_map(d);

    d->failed = "Wi-Fi power-on";
    if (power_on_seq(d) != 0)
        return -1;
    d->failed = "Wi-Fi EFUSE read";
    if (read_efuse_hw(d, efuse_file) != 0)
        return -1;
    LOGI(TAG, "RTL8821CU cut=%u rfe=%u (full=0x%02x) share_ant=%u",
         (unsigned)d->cut_version, (unsigned)d->efuse.rfe_option,
         (unsigned)d->efuse.rfe_option_full, (unsigned)d->efuse.share_ant);

    d->failed = "Wi-Fi firmware load";
    if (download_firmware(d, fw, fw_len) != 0)
        return -1;
    d->failed = NULL;
    return 0;
}

int rtl8821c_radio_init(struct rtl8821c_dev *d)
{
    d->failed = "Wi-Fi radio setup";
    if (mac_phy_init(d) != 0)
        return -1;
    d->failed = NULL;
    return 0;
}

int rtl8821c_init(struct rtl8821c_dev *d, struct rtl_usb *usb, const uint8_t *fw, size_t fw_len)
{
    return rtl8821c_boot(d, usb, fw, fw_len, NULL) == 0 ? rtl8821c_radio_init(d) : -1;
}

int rtl8821c_boot_dir(struct rtl8821c_dev *d, struct rtl_usb *usb, const char *fw_dir, const char *efuse_file)
{
    char path[256];
    FILE *f;
    long sz;
    uint8_t *buf;
    int rc;

    if (!d || !usb || !fw_dir)
        return -1;
    d->failed = "Wi-Fi firmware file";
    snprintf(path, sizeof(path), "%s/rtw8821c_fw.bin", fw_dir);
    f = fopen(path, "rb");
    if (!f) {
        LOGE(TAG, "cannot open %s", path);
        return -1;
    }
    if (fseek(f, 0, SEEK_END) != 0 || (sz = ftell(f)) <= 0 || sz > 512 * 1024 ||
        fseek(f, 0, SEEK_SET) != 0) {
        fclose(f);
        return -1;
    }
    buf = malloc((size_t)sz);
    if (!buf || fread(buf, 1, (size_t)sz, f) != (size_t)sz) {
        free(buf);
        fclose(f);
        return -1;
    }
    fclose(f);
    rc = rtl8821c_boot(d, usb, buf, (size_t)sz, efuse_file);
    free(buf);
    return rc;
}

void rtl8821c_deinit(struct rtl8821c_dev *d)
{
    if (!d || !d->usb)
        return;
    unsigned errs = d->io_errors;
    (void)rtl8821c_read32(d, REG_SYS_CFG1);
    if (d->io_errors != errs) { /* unplugged or hung: nothing to switch off, and each transfer could take its timeout */
        d->ap_running = 0;
        return;
    }
    /* Disable beaconing & hand antenna control back to BT (COEX_SET_ANT_WOFF). */
    rtl8821c_write32_mask(d, REG_FWHW_TXQ_CTRL, 1u << 22, 0u);
    write8_rmw(d, REG_BCN_CTRL, 0x08u, 0x00u);
    write8_rmw(d, REG_SYS_SDIO_CTRL + 3u, 0x04u, 0x00u);
    write8_rmw(d, REG_CTRL_TYPE, 0x30u, 0x00u);
    (void)power_off_seq(d); /* so the next start finds it as after plugging in */
    d->ap_running = 0;
}

/* ---- 5 GHz Channel Switch, TX Power & FW IQK ---- */

static void set_channel_5g(struct rtl8821c_dev *d, uint8_t ch, uint8_t bw_mhz)
{
    uint8_t bw = (bw_mhz == 80) ? 2u : (bw_mhz == 40 ? 1u : 0u);
    uint8_t center = ch;
    uint8_t pri_idx = 0;
    if (bw == 1u) {
        /* 40 MHz: ch 36 -> center 38 (LOWER=2), ch 149 -> center 151 (LOWER=2). */
        center = (uint8_t)(ch + 2u);
        pri_idx = 2u;
    } else if (bw == 2u) {
        center = (uint8_t)(ch + 6u);
        pri_idx = 4u;
    }

    /* BB 5 GHz config (rtw8821c.c:446-555) */
    rtl8821c_write32_mask(d, REG_ENTXCCK, 1u << 18, 1u);
    write8_rmw(d, REG_CCK_CHECK, 0x80u, 0x80u);
    rtl8821c_write32_mask(d, REG_RXPSEL, 1u << 28, 0u);
    rtl8821c_write32_mask(d, REG_RXCCAMSK, 0x0000fc00u, 15u);
    uint32_t txsc = (center <= 64) ? 1u : (center <= 144 ? 2u : 3u);
    rtl8821c_write32_mask(d, REG_TXSCALE_A, 0x00000f00u, txsc);
    uint32_t clktrk = (center <= 48) ? 0x494u : (center <= 64 ? 0x453u : (center <= 116 ? 0x452u : 0x412u));
    rtl8821c_write32_mask(d, REG_CLKTRK, 0x1ffe0000u, clktrk);

    if (bw == 0u) {
        uint32_t v = rtl8821c_read32(d, REG_ADCCLK);
        rtl8821c_write32(d, REG_ADCCLK, (v & 0xffcffc00u) | 0x10010000u);
    } else if (bw == 1u) {
        rtl8821c_write32_mask(d, REG_RXSB, 1u << 4, pri_idx == 1u ? 1u : 0u);
        uint32_t v = rtl8821c_read32(d, REG_ADCCLK);
        rtl8821c_write32(d, REG_ADCCLK, (v & 0xff3ff300u) | 0x20020001u | ((uint32_t)pri_idx << 2));
    } else {
        uint32_t v = rtl8821c_read32(d, REG_ADCCLK);
        rtl8821c_write32(d, REG_ADCCLK, (v & 0xfcffcf00u) | 0x40040002u | ((uint32_t)pri_idx << 2));
    }
    rtl8821c_write32_mask(d, REG_ADC160, 1u << 30, 1u);

    /* BB swing 5G */
    static const uint32_t swing_tbl[4] = {0x200u, 0x16au, 0x101u, 0x0b6u};
    uint8_t sidx = d->efuse.tx_bb_swing_5g > 9u ? 0u : d->efuse.tx_bb_swing_5g / 3u; /* 0xff: not programmed */
    rtl8821c_write32_mask(d, REG_TXSCALE_A, 0xffe00000u, swing_tbl[sidx]);

    /* MAC channel/BW */
    rtl8821c_write8(d, REG_DATA_SC, (uint8_t)(pri_idx | (bw == 2u ? 0xa0u : 0u)));
    rtl8821c_write32_mask(d, REG_WMAC_TRXPTCL_CTL, 0x180u, bw);
    rtl8821c_write32_mask(d, REG_AFE_XTAL_CTRL, 0x00300000u, 0u);
    rtl8821c_write8(d, REG_USTIME_TSF, 80u);
    rtl8821c_write8(d, REG_USTIME_EDCA, 80u);
    rtl8821c_write16(d, REG_RRSR, 0x0150u); /* RRSR_INIT_5G */

    /* RF switch to WLA & RF_CFGCH (0x18) */
    rtl8821c_write32(d, REG_CPU_DMEM_CON, rtl8821c_read32(d, REG_CPU_DMEM_CON) | (1u << 16));
    rtl8821c_write32(d, 0x0000u, rtl8821c_read32(d, 0x0000u) | (1u << 26));
    uint32_t rfectl = rtl8821c_read32(d, REG_RFECTL);
    rfectl &= ~((1u << 16) | (1u << 18) | (1u << 21));
    rtl8821c_write32(d, REG_RFECTL, rfectl | (1u << 20) | (1u << 22) | (1u << 23));
    rf_write(d, 0xdfu, 1u << 6, 0u);
    uint32_t rf18 = (rf_read(d, 0x18u) & ~0x00070fffu) | (1u << 16) | (1u << 8) | center;
    if (center >= 100 && center <= 140)
        rf18 |= (1u << 17);
    else if (center > 140)
        rf18 |= (1u << 18);
    if (bw == 0u)
        rf18 |= (3u << 10);
    else if (bw == 1u)
        rf18 |= (2u << 10);
    else
        rf18 |= (1u << 10);
    rf_write(d, 0x18u, 0xfffffu, rf18);
    rf_write(d, 0xb8u, 1u << 19, 0u);
    rf_write(d, 0xb8u, 1u << 19, 1u);

    /* RX DFIR (rtw8821c_set_channel_rxdfir) */
    rtl8821c_write32_mask(d, 0x0948u, 3u << 28, 2u);
    rtl8821c_write32_mask(d, 0x094cu, 3u << 28, bw == 2u ? 1u : 2u);
    rtl8821c_write32_mask(d, 0x0c20u, 1u << 31, bw == 0u ? 1u : 0u);
    rtl8821c_write32_mask(d, 0x08f0u, 1u << 31, bw == 2u ? 1u : 0u);

    /* Set conservative 5 GHz TX power index across OFDM/HT/VHT rates (0x1D00..0x1D40).
     * Base from the channel's EFUSE group (fallback 0x26 = ~14 dBm, plenty for < 1 m cabin range). */
    unsigned grp = center <= 42 ? 0u : center <= 50 ? 1u : center <= 58 ? 2u : center <= 64 ? 3u
                 : center <= 106 ? 4u : center <= 114 ? 5u : center <= 122 ? 6u : center <= 130 ? 7u
                 : center <= 138 ? 8u : center <= 144 ? 9u : center <= 155 ? 10u : center <= 161 ? 11u
                 : center <= 171 ? 12u : 13u;
    uint8_t base = d->efuse.txpwr_5g_bw40_base[grp];
    if (base == 0xffu || base < 0x10u || base > 0x3au)
        base = 0x26u;
    uint32_t packed = (uint32_t)base | ((uint32_t)base << 8) | ((uint32_t)base << 16) |
                      ((uint32_t)base << 24);
    for (uint16_t off = 0; off < 0x40u; off += 4u)
        rtl8821c_write32(d, (uint16_t)(REG_TXPWR_BASE + off), packed);

    d->channel = ch;
    d->bw_mhz = bw_mhz;
}

static void do_fw_iqk(struct rtl8821c_dev *d)
{
    uint8_t para = 0; /* clear = 0, segment_iqk = 0 (not associated) */
    if (send_h2c_pkt(d, 0x0eu, &para, 1) != 0) {
        LOGW(TAG, "IQK request not sent (continuing)");
        return;
    }
    int i;
    for (i = 0; i < 300 && rf_read(d, 0x08u) != 0xabcdeu; i++)
        msleep_wait(20);
    rf_write(d, 0x08u, 0xfffffu, 0u);
    if (i < 300)
        LOGI(TAG, "RTL8821C FW IQK completed (fail mask 0x%02x)",
             (unsigned)(rtl8821c_read32(d, 0x1bf0u) & 0xffu));
    else
        LOGW(TAG, "RTL8821C FW IQK poll timed out (continuing)");
}

int rtl8821c_start_ap(struct rtl8821c_dev *d, const uint8_t bssid[6], uint8_t channel,
                      uint8_t bw_mhz)
{
    if (!d || !d->usb || !bssid || channel < 36)
        return -1;
    set_channel_5g(d, channel, bw_mhz);

    /* Port 0 MAC & BSSID */
    for (int i = 0; i < 6; i++) {
        rtl8821c_write8(d, (uint16_t)(REG_MACID_PORT0 + i), bssid[i]);
        rtl8821c_write8(d, (uint16_t)(REG_BSSID_PORT0 + i), bssid[i]);
    }
    /* RTW_NET_AP_MODE (3) in REG_CR[17:16] */
    rtl8821c_write32_mask(d, REG_CR, 0x00030000u, 3u);
    rtl8821c_write8(d, REG_BCN_CTRL, 0x18u); /* EN_BCN_FUNCTION | DIS_TSF_UDT */
    rtl8821c_write32_mask(d, REG_TCR, (1u << 4) | (1u << 5), 3u); /* UPDATE_HGQMD | UPDATE_TIMIE */
    rtl8821c_write8(d, REG_DTIM_COUNTER_ROOT, 0u);                /* DTIM = 1 */
    rtl8821c_write16(d, REG_ATIMWND, 0x000au);

    do_fw_iqk(d);
    d->ap_running = 1;
    LOGI(TAG, "RTL8821CU 5 GHz AP started on ch %u (%u MHz)", (unsigned)channel, (unsigned)bw_mhz);
    return 0;
}

static void beacon_meta(struct rtl8821c_tx_meta *m, uint8_t tim_ie_offset)
{
    /* Fix for lwfinger/rtw88 usb.c bug: explicitly set 5 GHz OFDM 6M rate,
     * use_rate, dis_rate_fb, bmc, en_hwseq, dis_qselseq, and TIM offset! */
    memset(m, 0, sizeof(*m));
    m->qsel = RTL_QSEL_BEACON;
    m->rate_id = 7u; /* RTW_RATEID_G */
    m->rate = RTL_RATE_6M;
    m->use_rate = 1;
    m->dis_rate_fb = 1;
    m->bmc = 1;
    m->en_hwseq = 1;
    m->dis_qselseq = 1;
    if (tim_ie_offset >= 24u) {
        m->tim_en = 1;
        m->tim_offset = (uint8_t)(tim_ie_offset - 24u);
    }
}

int rtl8821c_update_beacon(struct rtl8821c_dev *d, const uint8_t *bcn, size_t bcn_len,
                           uint8_t tim_ie_offset)
{
    struct rtl8821c_tx_meta m;
    if (!d || !d->usb || !bcn || bcn_len < 36 || bcn_len > 1024)
        return -1;
    if (!d->rsvd_regs_valid)
        return rtl8821c_set_beacon(d, bcn, bcn_len, tim_ie_offset);
    beacon_meta(&m, tim_ie_offset);
    if (write_rsvd_page_x(d, RSVD_BOUNDARY, &m, bcn, bcn_len, 1) != 0)
        return -1;
    d->beacon_updates++;
    return 0;
}

int rtl8821c_set_beacon(struct rtl8821c_dev *d, const uint8_t *bcn, size_t bcn_len,
                        uint8_t tim_ie_offset)
{
    struct rtl8821c_tx_meta m;
    if (!d || !bcn || bcn_len < 36 || bcn_len > 1024)
        return -1;
    beacon_meta(&m, tim_ie_offset);
    d->rsvd_regs_valid = 0;
    if (write_rsvd_page(d, RSVD_BOUNDARY, &m, bcn, bcn_len) != 0)
        return -1;
    d->rsvd_regs_valid = 1;
    rtl8821c_write32_mask(d, REG_FWHW_TXQ_CTRL, 1u << 22, 1u); /* BIT_EN_BCNQ_DL: beacon from that page */
    return 0;
}


void rtl8821c_log_state(struct rtl8821c_dev *d)
{
    uint32_t tsf = rtl8821c_read32(d, REG_TSFTR);
    uint32_t cr = rtl8821c_read32(d, REG_CR);
    LOGI(TAG,
         "chip: TSF %u ms, CR %08x, BCN_CTRL %02x, TXQ_CTRL %08x, beacon page %04x, TXPAUSE %04x, TXDMA_STATUS %08x, "
         "RCR %08x, MCUFW %04x, RF18 %05x, RFE %08x, IGI %02x, RX aggregation: PQ_MAP %04x, AGG_PG_TH %08x, "
         "RXDMA_MODE %02x; %u transfer errors",
         (unsigned)(tsf / 1000u), (unsigned)cr, rtl8821c_read8(d, REG_BCN_CTRL),
         (unsigned)rtl8821c_read32(d, REG_FWHW_TXQ_CTRL), rtl8821c_read16(d, REG_FIFOPAGE_CTRL_2),
         rtl8821c_read16(d, 0x0522u), (unsigned)rtl8821c_read32(d, REG_TXDMA_STATUS),
         (unsigned)rtl8821c_read32(d, REG_RCR), rtl8821c_read16(d, REG_MCUFW_CTRL),
         (unsigned)rf_read(d, 0x18u), (unsigned)rtl8821c_read32(d, REG_RFE_CTRL8),
         rtl8821c_read8(d, 0x0c50u) & 0x7fu, rtl8821c_read16(d, REG_TXDMA_PQ_MAP),
         (unsigned)rtl8821c_read32(d, REG_RXDMA_AGG_PG_TH), rtl8821c_read8(d, REG_RXDMA_MODE), d->io_errors);
}

/* The TX queues as the chip sees them: free/reserved pages of each (FIFOPAGE_INFO_1..5, bits 27:16 free and 11:0
 * reserved: halmac_bit_8821c.h BIT_*_AVAL_PG_V1), TXPAUSE, TXDMA_STATUS and RXDMA_STATUS. For diagnosing a bulk OUT
 * the chip does not take. */
void rtl8821c_log_tx_queues(struct rtl8821c_dev *d, const char *why)
{
    uint32_t q[5];
    unsigned errs = d->io_errors;
    q[0] = rtl8821c_read32(d, REG_FIFOPAGE_INFO_1);
    if (d->io_errors != errs) { /* the control endpoint does not answer either: no more reads (each waits 2 s) */
        LOGW(TAG, "TX queues (%s): register read failed, the dongle's control endpoint does not answer either",
             why ? why : "");
        return;
    }
    for (unsigned i = 1; i < 5u; i++)
        q[i] = rtl8821c_read32(d, (uint16_t)(REG_FIFOPAGE_INFO_1 + 4u * i));
    LOGW(TAG,
         "TX queues (%s): pages free/reserved high %u/%u, low %u/%u, normal %u/%u, extra %u/%u, public %u/%u; "
         "TXPAUSE %04x, TXDMA_STATUS %08x, RXDMA_STATUS %08x, %u transfer errors",
         why ? why : "", (unsigned)((q[0] >> 16) & 0xfffu), (unsigned)(q[0] & 0xfffu), (unsigned)((q[1] >> 16) & 0xfffu),
         (unsigned)(q[1] & 0xfffu), (unsigned)((q[2] >> 16) & 0xfffu), (unsigned)(q[2] & 0xfffu),
         (unsigned)((q[3] >> 16) & 0xfffu), (unsigned)(q[3] & 0xfffu), (unsigned)((q[4] >> 16) & 0xfffu),
         (unsigned)(q[4] & 0xfffu), rtl8821c_read16(d, 0x0522u), (unsigned)rtl8821c_read32(d, REG_TXDMA_STATUS),
         (unsigned)rtl8821c_read32(d, 0x0288u), d->io_errors);
}

/* ---- Security CAM (sec.c:22-101) ---- */

int rtl8821c_cam_set_key(struct rtl8821c_dev *d, uint8_t cam_idx, uint8_t key_idx, int is_group,
                         const uint8_t addr[6], const uint8_t key[16])
{
    if (!d || cam_idx >= 32u || !addr || !key)
        return -1;
    uint32_t base = (uint32_t)cam_idx << 3;
    for (int i = 7; i >= 0; i--) {
        uint32_t content = 0;
        if (i == 0) {
            content = ((uint32_t)(key_idx & 3u)) | ((uint32_t)(RTL_CAM_AES & 7u) << 2) |
                      ((is_group ? 1u : 0u) << 6) | (1u << 15) | ((uint32_t)addr[0] << 16) |
                      ((uint32_t)addr[1] << 24);
        } else if (i == 1) {
            content = (uint32_t)addr[2] | ((uint32_t)addr[3] << 8) | ((uint32_t)addr[4] << 16) |
                      ((uint32_t)addr[5] << 24);
        } else if (i >= 2 && i <= 5) {
            int j = (i - 2) * 4;
            content = (uint32_t)key[j] | ((uint32_t)key[j + 1] << 8) |
                      ((uint32_t)key[j + 2] << 16) | ((uint32_t)key[j + 3] << 24);
        }
        rtl8821c_write32(d, REG_SEC_WRITE, content);
        rtl8821c_write32(d, REG_SEC_CMD, 0x80010000u | (base + (uint32_t)i));
    }
    LOGI(TAG, "CAM[%u] installed %s AES-CCMP key_idx=%u", (unsigned)cam_idx,
         is_group ? "GTK" : "PTK", (unsigned)key_idx);
    return 0;
}

int rtl8821c_cam_clear_key(struct rtl8821c_dev *d, uint8_t cam_idx)
{
    if (!d || cam_idx >= 32u)
        return -1;
    rtl8821c_write32(d, REG_SEC_WRITE, 0u);
    rtl8821c_write32(d, REG_SEC_CMD, 0x80010000u | ((uint32_t)cam_idx << 3));
    return 0;
}

/* ---- Firmware Rate Control (H2C 0x40 / 0x01 / 0x42) ---- */

int rtl8821c_sta_ra_init(struct rtl8821c_dev *d, uint8_t mac_id, uint8_t bw_mhz, int vht_en,
                         int sgi_en)
{
    uint8_t cmd[8];
    uint8_t bw = (bw_mhz == 80) ? 2u : (bw_mhz == 40 ? 1u : 0u);
    /* RA mask: 5G OFDM (bits 4..11) + HT 1SS MCS0..7 (bits 12..19) + VHT 1SS (bits 12..21). */
    uint32_t mask = 0x000ffff0u;
    if (vht_en)
        mask = 0x003ffff0u;
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = 0x40u; /* H2C_CMD_RA_INFO */
    cmd[1] = mac_id;
    cmd[2] = (uint8_t)((vht_en ? RTL_RATEID_VHT_1SS : RTL_RATEID_HT_1SS) | (1u << 5) /* init_ra_lv */ |
                       (sgi_en ? 0x80u : 0u));
    cmd[3] = (uint8_t)((bw & 3u) | (vht_en ? (1u << 4) : 0u) | (1u << 6) /* dis_pt */);
    cmd[4] = (uint8_t)(mask & 0xffu);
    cmd[5] = (uint8_t)((mask >> 8) & 0xffu);
    cmd[6] = (uint8_t)((mask >> 16) & 0xffu);
    cmd[7] = (uint8_t)((mask >> 24) & 0xffu);
    return send_h2c_cmd(d, cmd);
}

int rtl8821c_sta_media_status(struct rtl8821c_dev *d, uint8_t mac_id, int connected)
{
    uint8_t cmd[8] = {0x01u /* H2C_CMD_MEDIA_STATUS_RPT */, (uint8_t)(connected ? 1u : 0u),
                      mac_id, 0, 0, 0, 0, 0};
    return send_h2c_cmd(d, cmd);
}

int rtl8821c_send_rssi_monitor(struct rtl8821c_dev *d, uint8_t mac_id, uint8_t rssi_pct)
{
    uint8_t cmd[8] = {0x42u /* H2C_CMD_RSSI_MONITOR */, mac_id, 0, rssi_pct, 0, 0, 0, 0};
    return send_h2c_cmd(d, cmd);
}

/* ---- TX ---- */

int rtl8821c_tx_frame(struct rtl8821c_dev *d, const struct rtl8821c_tx_meta *m,
                      const uint8_t *frame, size_t len)
{
    uint8_t buf[RTL8821C_TX_DESC_SZ + 2400u];
    if (!d || !d->usb || !m || !frame || len == 0 || len > 2400u)
        return -1;
    rtl8821c_fill_tx_desc(m, (uint16_t)len, buf);
    memcpy(buf + RTL8821C_TX_DESC_SZ, frame, len);
    int ep = (m->qsel < 20u) ? d->qsel_to_ep[m->qsel] : 0;
    return d->usb->bulk_out(d->usb, ep, buf, RTL8821C_TX_DESC_SZ + len);
}
