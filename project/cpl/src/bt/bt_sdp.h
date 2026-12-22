/*
 * Minimal Bluetooth SDP server & client for Wireless CarPlay iAP2:
 *   - Server advertises accessory UUID 00000000-deca-fade-deca-deafdecacaff
 *     on RFCOMM channel BT_SDP_IAP2_SERVER_CH (19) with SPP 0x1101 + L2CAP/RFCOMM.
 *   - Client queries the iPhone's iAP2 service UUID
 *     00000000-deca-fade-deca-deafdecacafe and extracts its RFCOMM channel.
 */
#ifndef BT_SDP_H
#define BT_SDP_H

#include <stddef.h>
#include <stdint.h>

#define BT_SDP_IAP2_SERVER_CH 19u

/* Accessory UUID (00000000-deca-fade-deca-deafdecacaff) &
 * iPhone UUID    (00000000-deca-fade-deca-deafdecacafe). */
extern const uint8_t BT_UUID_IAP2_ACCESSORY[16];
extern const uint8_t BT_UUID_IAP2_IPHONE[16];

/* Handles an incoming SDP request PDU from the remote phone and writes an SDP
 * response PDU into out. Returns response length (> 0) or 0 on malformed PDU. */
size_t bt_sdp_server_handle(const uint8_t *req, size_t req_len, uint8_t *out, size_t out_cap);

/* Builds an SDP ServiceSearchAttributeRequest (0x06) querying the remote phone
 * for BT_UUID_IAP2_IPHONE's ProtocolDescriptorList (0x0004). Returns PDU length. */
size_t bt_sdp_client_build_iap2_req(uint16_t tid, uint8_t *out, size_t out_cap);

/* Parses an SDP ServiceSearchAttributeResponse (0x07) and extracts the RFCOMM
 * channel (1..30) associated with Protocol UUID 0x0003.
 * Returns channel (1..30), or -1 if not found / error. */
int bt_sdp_client_parse_rfcomm_ch(const uint8_t *rsp, size_t rsp_len);

#endif
