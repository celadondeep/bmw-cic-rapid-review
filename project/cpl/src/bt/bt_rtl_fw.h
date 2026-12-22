/*
 * Realtek RTL8821C USB Bluetooth firmware & config patchram loader
 * (following Linux drivers/bluetooth/btrtl.c).
 */
#ifndef BT_RTL_FW_H
#define BT_RTL_FW_H

#include <stddef.h>
#include <stdint.h>

#include "bt_hci_usb.h"

/* Parses rtl8821c_fw.bin ("Realtech" epatch + trailing 51 04 fd 77 extension
 * with project_id == 10), selects the patch matching chip_id == rom_version+1,
 * overwrites its last 4 bytes with fw_version, and appends optional cfg_data
 * (rtl8821c_config.bin). Allocates *out_buf (caller frees). Returns 0 or -1. */
int bt_rtl_extract_patch(const uint8_t *fw_data, size_t fw_len, const uint8_t *cfg_data,
                         size_t cfg_len, uint8_t rom_version, uint8_t **out_buf, size_t *out_len);

/* Runs the full RTL8821C USB HCI patchram sequence over u:
 *   0x1001 Read Local Version (with optional 0xFC66 drop_fw if warm-booted) ->
 *   0xFC6D Read ROM Version -> extract patch + config ->
 *   0xFC20 download in 252-byte fragments -> 0x1001 verify -> 0x0C03 Reset.
 * Returns 0 on success, -1 on failure. */
int bt_rtl_usb_load(struct bt_hci_usb *u, const uint8_t *fw_data, size_t fw_len,
                    const uint8_t *cfg_data, size_t cfg_len);

/* Convenience wrapper reading <fw_dir>/rtl8821c_fw.bin and optional
 * <fw_dir>/rtl8821c_config.bin from disk. */
int bt_rtl_usb_load_dir(struct bt_hci_usb *u, const char *fw_dir);

#endif
