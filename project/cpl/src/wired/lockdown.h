/*
 * lockdown, the iPhone's service broker on usbmux port 62078: requests and
 * replies are XML property lists, each preceded by its length (u32
 * big-endian). Every request carries "Request" and "Label"; the reply echoes
 * "Request" and has "Error" when it failed.
 *
 * Pairing (as libimobiledevice does it): the accessory makes an RSA root key
 * and certificate, a host key and certificate, and a certificate for the
 * phone's own public key (DevicePublicKey), all signed by the root; it sends
 * the three certificates with a HostID and SystemBUID in "Pair". The phone
 * asks its user to trust the accessory and answers with an EscrowBag.
 * "StartSession" with HostID and SystemBUID then turns on TLS (EnableSessionSSL)
 * and "StartService" hands out a port, with TLS too if EnableServiceSSL.
 */
#ifndef LOCKDOWN_H
#define LOCKDOWN_H

#include "cp_stream.h"
#include "plist_xml.h"
#include "usbmux.h"

struct lockdown;

/* A pair record: what the accessory keeps per phone (PEM certificates and
 * keys, HostID, SystemBUID, EscrowBag), in usbmuxd's key names. */
struct pair_record {
    struct pl *dict;
};

/* Connects to lockdown and checks QueryType. label names us in the phone's
 * logs. Returns NULL (logged) on failure. */
struct lockdown *lockdown_open(struct usbmux *mux, const char *label, int timeout_ms);
void lockdown_close(struct lockdown *ld);

/* Sends `request` (a dict; Label is added, the dict is not freed) and waits
 * for the reply. Returns the reply dict (the caller frees it), or NULL if the
 * connection failed. A reply with "Error" is returned as it is. */
struct pl *lockdown_call(struct lockdown *ld, struct pl *request, int timeout_ms);
/* GetValue. Returns the "Value" node (the caller frees it), or NULL. */
struct pl *lockdown_get_value(struct lockdown *ld, const char *domain, const char *key);

/* Generates keys and certificates for the phone's DevicePublicKey (PEM, as
 * GetValue returns it) plus a fresh HostID; system_buid goes in as given.
 * Slow: two 2048-bit RSA keys. Returns 0 or -1. */
int pair_record_generate(struct pair_record *pr, const uint8_t *device_public_key, size_t len,
                         const char *system_buid);
/* Reads and writes the record as an XML plist file. */
int pair_record_load(struct pair_record *pr, const char *path);
int pair_record_save(const struct pair_record *pr, const char *path);
void pair_record_free(struct pair_record *pr);

/* "Pair" with the record. Returns NULL on success (the EscrowBag is added to
 * the record), else lockdown's Error string ("PairingDialogResponsePending",
 * "PasswordProtected", "UserDeniedPairing", ...) or "ConnectionFailed". */
const char *lockdown_pair(struct lockdown *ld, struct pair_record *pr);
/* "StartSession", and TLS on the lockdown connection when the phone asks.
 * Returns NULL on success, else the Error string ("InvalidHostID", ...). */
const char *lockdown_start_session(struct lockdown *ld, const struct pair_record *pr);
/* "StartService". Returns 0 and fills *port and *ssl, or -1 (logged). */
int lockdown_start_service(struct lockdown *ld, const char *service, uint16_t *port, int *ssl);

#endif
