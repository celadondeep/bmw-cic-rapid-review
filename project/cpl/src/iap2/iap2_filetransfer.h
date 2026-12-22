/*
 * Receiver for the iAP2 file transfer session (session id 12). The phone uses
 * it to push now-playing artwork once the accessory has subscribed to
 * now-playing updates; every transfer must be answered or the phone stalls.
 * Ports DiPlay's transport/Iap2FileTransferReceiver.
 *
 * Datagram: transfer id | flags/opcode | data. Opcode is the low nibble:
 * 0 data (0x40 = last), 1 start, 2 cancel, 4 setup, 5 success. Setup carries a
 * u64 size at offset 2 and a u16 file type at offset 10; only type 2
 * (now-playing artwork) is accepted.
 */
#ifndef IAP2_FILETRANSFER_H
#define IAP2_FILETRANSFER_H

#include <stddef.h>
#include <stdint.h>

#define IAP2_FT_MAX_PENDING 4
#define IAP2_FT_MAX_ARTWORK_BYTES 2097152
#define IAP2_FT_MAX_REPLIES 2

struct iap2_ft_pending {
    int used;
    int id;
    uint64_t order; /* insertion order, to evict the oldest */
    size_t expected;
    size_t received;
    uint8_t *data;
};

struct iap2_ft_receiver {
    struct iap2_ft_pending pending[IAP2_FT_MAX_PENDING + 1];
    uint64_t next_order;
};

/* What to do after one datagram. Replies are two-byte datagrams for session
 * 12, in order. `completed` is set when a transfer ended; `data` is then the
 * malloc'd artwork (caller frees) or NULL with len 0 for a cancelled, rejected
 * or empty transfer, which DiPlay reports as "artwork cleared". */
struct iap2_ft_outcome {
    uint8_t replies[IAP2_FT_MAX_REPLIES][2];
    int reply_count;
    int completed;
    int id;
    uint8_t *data;
    size_t len;
};

void iap2_ft_init(struct iap2_ft_receiver *r);
void iap2_ft_clear(struct iap2_ft_receiver *r);
void iap2_ft_accept(struct iap2_ft_receiver *r, const uint8_t *datagram, size_t len,
                    struct iap2_ft_outcome *out);

#endif
