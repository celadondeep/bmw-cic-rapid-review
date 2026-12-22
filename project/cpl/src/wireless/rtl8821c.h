/*
 * Realtek RTL8821CU USB 5 GHz SoftMAC hardware driver (following mainline
 * Linux rtw88).
 */
#ifndef RTL8821C_H
#define RTL8821C_H

#include <stddef.h>
#include <stdint.h>

#include "rtl_usb.h"

#define RTL8821C_TX_DESC_SZ 48u
#define RTL8821C_RX_DESC_SZ 24u

/* TX descriptor rate indices (5 GHz OFDM / HT / VHT). */
#define RTL_RATE_6M 0x04u
#define RTL_RATE_24M 0x08u
#define RTL_RATE_MCS7 0x13u
#define RTL_RATE_VHT1SS_MCS7 0x33u

/* TX descriptor QSEL values. */
#define RTL_QSEL_TID0 0u
#define RTL_QSEL_BEACON 16u
#define RTL_QSEL_HIGH 17u
#define RTL_QSEL_MGMT 18u
#define RTL_QSEL_H2C 19u

/* TX descriptor SEC_TYPE values. */
#define RTL_SEC_NONE 0u
#define RTL_SEC_CCMP 3u

/* Firmware rate table ids for one spatial stream at 5 GHz (rtw88 RTW_RATEID_*). */
#define RTL_RATEID_HT_1SS 5u   /* GN_N1SS */
#define RTL_RATEID_OFDM 7u     /* G */
#define RTL_RATEID_VHT_1SS 10u /* ARFR1_AC_1SS */

/* Security CAM algorithm id. */
#define RTL_CAM_AES 4u

struct rtl8821c_efuse {
    uint8_t mac[6];
    uint8_t txpwr_5g_bw40_base[14];
    uint8_t xtal_k;
    uint8_t thermal_meter;
    uint8_t rfe_option;      /* low 5 bits of 0xCA */
    uint8_t rfe_option_full; /* raw 0xCA */
    uint8_t pkg_type;
    uint8_t share_ant;
    uint8_t tx_bb_swing_5g;
    int rfe_btg;
};

struct rtl8821c_dev {
    struct rtl_usb *usb;
    uint8_t cut_version;
    struct rtl8821c_efuse efuse;
    int qsel_to_ep[20];
    uint8_t h2c_seq;      /* mailbox commands sent: the next box */
    uint16_t h2c_pkt_seq; /* 32-byte H2C packets sent */
    unsigned io_errors;   /* register transfers that failed */
    int efuse_from_file;  /* the EFUSE came from the kept copy, checked against the chip */
    uint8_t rx_agg_enable; /* 1 (rtl8821c_boot) = several packets per bulk IN (size 3, mac_init); 0 = one per transfer */
    const char *failed;   /* the init step that failed, or NULL */
    int ap_running;
    uint8_t channel;
    uint8_t bw_mhz; /* 20, 40, or 80 */
    /* BCN_CTRL and CR+1 as the last full beacon upload found them: a TIM update (rtl8821c_update_beacon) puts them
     * back without reading them first. */
    int rsvd_regs_valid;
    uint8_t rsvd_bcn_ctrl, rsvd_cr1;
    unsigned beacon_updates; /* beacon re-uploads (TIM changes) */
    struct rtl8821c_tx_stats {
        unsigned reports;  /* TX reports (CCX) from the firmware */
        unsigned acked;    /* of those, frames the phone acknowledged */
        unsigned failed;   /* frames given up after the retry limit (or dropped by the chip) */
        unsigned retried;  /* acknowledged or not, frames that needed at least one retry (V1 reports only) */
        unsigned retries;  /* data retries summed (V1 reports only) */
        unsigned missed;   /* reports the firmware says it could not send */
        uint8_t last_rate; /* final data rate of the last V1 report (descriptor rate index) */
    } tx_stats;
};

struct rtl8821c_tx_meta {
    uint8_t qsel;
    uint8_t mac_id;
    uint8_t rate_id;
    uint8_t rate;
    uint8_t sec_type; /* RTL_SEC_NONE or RTL_SEC_CCMP */
    uint8_t bw;       /* 0=20M, 1=40M, 2=80M */
    uint16_t seq;     /* 12-bit 802.11 seq num (for data) */
    int use_rate;
    int dis_rate_fb;
    int bmc;
    int en_hwseq;
    int dis_qselseq;
    int tim_en;
    uint8_t tim_offset;
    int report;     /* SPE_RPT: the firmware sends a TX report (C2H CCX) for this frame */
    uint8_t sw_seq; /* SW_DEFINE: [7:2] the report's sequence number, [1:0] zero (firmware's) */
};

/* One TX report (C2H 0x03 CCX_TX_RPT, or 0xFF sub 0x0F CCX_RPT of halmac firmware). */
struct rtl8821c_tx_report {
    uint8_t sw_seq;
    uint8_t acked;
    uint8_t retries;    /* data retries: V1 only, else 0 */
    uint8_t final_rate; /* V1 only, else 0 */
    uint8_t mac_id;     /* V1 only, else 0 */
    uint8_t missed;     /* V1 only: reports lost before this one */
    uint8_t v1;
};

struct rtl8821c_rx_info {
    uint16_t pkt_len;
    uint8_t drv_info_sz; /* bytes */
    uint8_t shift;       /* bytes */
    uint8_t enc_type;    /* 4 = AES-CCMP */
    uint8_t mac_id;
    uint8_t rx_rate;
    uint8_t bw;
    int crc32_err;
    int icv_err;
    int swdec;
    int is_c2h;
    int physt;
    int8_t rssi_dbm; /* rough RSSI if physt present */
};

/* ---- Low-level register helpers (including mandatory 0x04E0 quirk) ---- */
uint8_t rtl8821c_read8(struct rtl8821c_dev *d, uint16_t addr);
uint16_t rtl8821c_read16(struct rtl8821c_dev *d, uint16_t addr);
uint32_t rtl8821c_read32(struct rtl8821c_dev *d, uint16_t addr);
int rtl8821c_write8(struct rtl8821c_dev *d, uint16_t addr, uint8_t val);
int rtl8821c_write16(struct rtl8821c_dev *d, uint16_t addr, uint16_t val);
int rtl8821c_write32(struct rtl8821c_dev *d, uint16_t addr, uint32_t val);
int rtl8821c_write32_mask(struct rtl8821c_dev *d, uint16_t addr, uint32_t mask, uint32_t val);

/* Sizes include each section's 8-byte checksum. */
struct rtl8821c_fw_layout {
    uint32_t dmem_addr, dmem_size;
    uint32_t imem_addr, imem_size;
    uint32_t emem_addr, emem_size; /* size 0: none */
};

/* ---- Pure helpers (unit-testable without USB) ---- */
int rtl8821c_parse_fw(const uint8_t *fw, size_t fw_len, struct rtl8821c_fw_layout *out);
int rtl8821c_unpack_efuse(const uint8_t phys[512], struct rtl8821c_efuse *out);
void rtl8821c_fill_tx_desc(const struct rtl8821c_tx_meta *m, uint16_t frame_len,
                           uint8_t desc[RTL8821C_TX_DESC_SZ]);
int rtl8821c_parse_rx_desc(const uint8_t *buf, size_t len, struct rtl8821c_rx_info *info,
                           size_t *payload_off, size_t *next_off);
/* The most of a packet a bulk IN transfer can leave for the next one: a received packet is at most RX_PKT_LIMIT's
 * 4 KB with its descriptor, PHY status and shift. */
#define RTL8821C_RX_KEEP_MAX 8192u
/* After the packets of a bulk IN transfer (buf, len bytes) were taken up to off: how many bytes from off on are the
 * start of a packet the transfer cut off, to be put before the next transfer's bytes; 0 to drop them. Only a transfer
 * as long as was asked for (full) can end inside a packet: the chip sends the rest in the next transfer. A full
 * transfer (16 KB, a multiple of 8) never ends inside a packet's padding: packets start 8-aligned. */
size_t rtl8821c_rx_cut(const uint8_t *buf, size_t len, size_t off, int full);
/* A C2H packet (RX descriptor's C2H bit; c2h at the payload offset): 1 and *out if it is a TX report, else 0. */
int rtl8821c_parse_tx_report(const uint8_t *c2h, size_t len, struct rtl8821c_tx_report *out);
/* Counts a C2H packet's TX report in d->tx_stats (other C2H packets are ignored). */
void rtl8821c_handle_c2h(struct rtl8821c_dev *d, const uint8_t *c2h, size_t len);

/* ---- Lifecycle & AP control ---- */
/* Power-on, EFUSE and the WLAN MCU's firmware (fw_dir/rtw8821c_fw.bin). After it the chip's power sequence is done and
 * its EFUSE no longer used: Bluetooth's firmware may load beside the rest. efuse_file: where a copy of the EFUSE's map
 * is kept, so that the next start reads only a few bytes of it (NULL: read whole, no copy). */
int rtl8821c_boot(struct rtl8821c_dev *d, struct rtl_usb *usb, const uint8_t *fw, size_t fw_len,
                  const char *efuse_file);
int rtl8821c_boot_dir(struct rtl8821c_dev *d, struct rtl_usb *usb, const char *fw_dir, const char *efuse_file);
/* Then MAC, baseband, RF and coexistence. rtl8821c_init: both, without an EFUSE copy. */
int rtl8821c_radio_init(struct rtl8821c_dev *d);
int rtl8821c_init(struct rtl8821c_dev *d, struct rtl_usb *usb, const uint8_t *fw, size_t fw_len);
void rtl8821c_deinit(struct rtl8821c_dev *d);

int rtl8821c_start_ap(struct rtl8821c_dev *d, const uint8_t bssid[6], uint8_t channel,
                      uint8_t bw_mhz);
int rtl8821c_set_beacon(struct rtl8821c_dev *d, const uint8_t *bcn, size_t bcn_len,
                        uint8_t tim_ie_offset);
/* The same beacon page again with a new TIM (rtw88: mac80211 set_tim -> update_beacon_work -> reserved page download),
 * after rtl8821c_set_beacon: 7 register transfers and one bulk OUT. Call under the lock every TX takes. */
int rtl8821c_update_beacon(struct rtl8821c_dev *d, const uint8_t *bcn, size_t bcn_len,
                           uint8_t tim_ie_offset);

/* One log line of what beaconing and the radio hang on, as the chip has it now. */
void rtl8821c_log_state(struct rtl8821c_dev *d);
/* One warning line of the TX queues (free and reserved pages of each, TXPAUSE, TX/RX DMA status), with why. */
void rtl8821c_log_tx_queues(struct rtl8821c_dev *d, const char *why);

/* ---- Hardware AES-CCMP Security CAM ---- */
int rtl8821c_cam_set_key(struct rtl8821c_dev *d, uint8_t cam_idx, uint8_t key_idx, int is_group,
                         const uint8_t addr[6], const uint8_t key[16]);
int rtl8821c_cam_clear_key(struct rtl8821c_dev *d, uint8_t cam_idx);

/* ---- Firmware Rate Control (H2C 0x40 / 0x01 / 0x42) ---- */
int rtl8821c_sta_ra_init(struct rtl8821c_dev *d, uint8_t mac_id, uint8_t bw_mhz, int vht_en,
                         int sgi_en);
int rtl8821c_sta_media_status(struct rtl8821c_dev *d, uint8_t mac_id, int connected);
int rtl8821c_send_rssi_monitor(struct rtl8821c_dev *d, uint8_t mac_id, uint8_t rssi_pct);

/* ---- TX ---- */
/* Fills the TX descriptor and sends one frame with one bulk OUT. Touches no state of d but the USB ops and the queue
 * map, so it may run without the lock the rest takes (cp_wireless's sender thread). */
int rtl8821c_tx_frame(struct rtl8821c_dev *d, const struct rtl8821c_tx_meta *m,
                      const uint8_t *frame, size_t len);

#endif
