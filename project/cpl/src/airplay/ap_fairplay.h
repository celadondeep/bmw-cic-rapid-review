/*
 * FairPlay v3 for AirPlay screen mirroring (POST /fp-setup and the 72-byte "ekey" of SETUP), as UxPlay answers it:
 * four fixed replies to the first message, the second message's last 20 bytes echoed, and the AES key decrypted with
 * playfair (third_party/playfair). Only v3 (iOS); v2 (some macOS senders) is refused.
 */
#ifndef AP_FAIRPLAY_H
#define AP_FAIRPLAY_H

#include <stddef.h>
#include <stdint.h>

#define AP_FP_SETUP1_LEN 16
#define AP_FP_REPLY1_LEN 142
#define AP_FP_SETUP2_LEN 164
#define AP_FP_REPLY2_LEN 32
#define AP_FP_EKEY_LEN 72

struct ap_fairplay {
    /* The second message, kept for the key decrypt. playfair reads it as 32-bit words: aligned. */
    uint32_t keymsg_words[AP_FP_SETUP2_LEN / 4 + 1];
    int have_keymsg;
};

/* The first message (16 bytes): writes the 142-byte reply. Returns 0, or -1 for a message that is not v3. */
int ap_fairplay_setup(struct ap_fairplay *fp, const uint8_t *req, size_t len, uint8_t reply[AP_FP_REPLY1_LEN]);
/* The second message (164 bytes): keeps it and writes the 32-byte reply. Returns 0 or -1. */
int ap_fairplay_handshake(struct ap_fairplay *fp, const uint8_t *req, size_t len, uint8_t reply[AP_FP_REPLY2_LEN]);
/* The 72-byte ekey to the 16-byte AES key. Returns 0, or -1 without a handshake or for another size. */
int ap_fairplay_decrypt(struct ap_fairplay *fp, const uint8_t *ekey, size_t len, uint8_t key[16]);

#endif
