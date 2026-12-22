/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright(c) 2018-2019 Realtek Corporation
 *
 * Extracted verbatim from mainline Linux rtw88 (rtw8821c_table.c, dual
 * GPL-2.0 OR BSD-3-Clause) under BSD-3-Clause.
 */
#ifndef RTL8821C_TABLES_H
#define RTL8821C_TABLES_H

#include <stddef.h>
#include <stdint.h>

extern const uint32_t rtl8821c_tbl_mac[276];
#define RTL8821C_TBL_MAC_LEN 276u

extern const uint32_t rtl8821c_tbl_agc[2400];
#define RTL8821C_TBL_AGC_LEN 2400u

extern const uint32_t rtl8821c_tbl_agc_btg_type2[780];
#define RTL8821C_TBL_AGC_BTG_TYPE2_LEN 780u

extern const uint32_t rtl8821c_tbl_bb[3360];
#define RTL8821C_TBL_BB_LEN 3360u

extern const uint32_t rtl8821c_tbl_rf_a[5424];
#define RTL8821C_TBL_RF_A_LEN 5424u

#endif
