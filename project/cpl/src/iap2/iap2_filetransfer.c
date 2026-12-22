#include "iap2_filetransfer.h"

#include <stdlib.h>
#include <string.h>

#define OPCODE_MASK 0x0F
#define OPCODE_DATA 0
#define OPCODE_START 1
#define OPCODE_CANCEL 2
#define OPCODE_SETUP 4
#define OPCODE_SUCCESS 5
#define FLAG_LAST 0x40
#define SETUP_BYTES 12
#define FILE_TYPE_NOW_PLAYING_ARTWORK 2

void iap2_ft_init(struct iap2_ft_receiver *r)
{
    memset(r, 0, sizeof(*r));
}

static void pending_drop(struct iap2_ft_pending *p)
{
    free(p->data);
    memset(p, 0, sizeof(*p));
}

void iap2_ft_clear(struct iap2_ft_receiver *r)
{
    for (size_t i = 0; i < sizeof(r->pending) / sizeof(r->pending[0]); i++)
        pending_drop(&r->pending[i]);
}

static struct iap2_ft_pending *pending_find(struct iap2_ft_receiver *r, int id)
{
    for (size_t i = 0; i < sizeof(r->pending) / sizeof(r->pending[0]); i++)
        if (r->pending[i].used && r->pending[i].id == id)
            return &r->pending[i];
    return NULL;
}

static void reply(struct iap2_ft_outcome *out, int id, int opcode)
{
    out->replies[out->reply_count][0] = (uint8_t)id;
    out->replies[out->reply_count][1] = (uint8_t)opcode;
    out->reply_count++;
}

static void complete_empty(struct iap2_ft_outcome *out, int id)
{
    out->completed = 1;
    out->id = id;
}

static void rejected(struct iap2_ft_outcome *out, int id)
{
    reply(out, id, OPCODE_CANCEL);
    complete_empty(out, id);
}

static void setup(struct iap2_ft_receiver *r, int id, const uint8_t *d, size_t len,
                  struct iap2_ft_outcome *out)
{
    struct iap2_ft_pending *old = pending_find(r, id);
    if (old)
        pending_drop(old);
    if (len < SETUP_BYTES) {
        reply(out, id, OPCODE_CANCEL);
        return;
    }
    uint64_t size = 0;
    for (int i = 0; i < 8; i++)
        size = (size << 8) | d[2 + i];
    if (((d[10] << 8) | d[11]) != FILE_TYPE_NOW_PLAYING_ARTWORK) {
        reply(out, id, OPCODE_CANCEL);
        return;
    }
    if (size > IAP2_FT_MAX_ARTWORK_BYTES) {
        rejected(out, id);
        return;
    }
    if (size == 0) {
        reply(out, id, OPCODE_START);
        reply(out, id, OPCODE_SUCCESS);
        complete_empty(out, id);
        return;
    }
    struct iap2_ft_pending *slot = NULL, *oldest = NULL;
    int used = 0;
    for (size_t i = 0; i < sizeof(r->pending) / sizeof(r->pending[0]); i++) {
        struct iap2_ft_pending *p = &r->pending[i];
        if (!p->used) {
            if (!slot)
                slot = p;
            continue;
        }
        used++;
        if (!oldest || p->order < oldest->order)
            oldest = p;
    }
    uint8_t *data = malloc((size_t)size);
    if (!slot || !data) {
        free(data);
        rejected(out, id);
        return;
    }
    slot->used = 1;
    slot->id = id;
    slot->order = r->next_order++;
    slot->expected = (size_t)size;
    slot->received = 0;
    slot->data = data;
    /* More than four in flight: the oldest is dropped without a reply. */
    if (used + 1 > IAP2_FT_MAX_PENDING && oldest)
        pending_drop(oldest);
    reply(out, id, OPCODE_START);
}

static void data(struct iap2_ft_receiver *r, int id, int flags, const uint8_t *d, size_t len,
                 struct iap2_ft_outcome *out)
{
    struct iap2_ft_pending *p = pending_find(r, id);
    if (!p)
        return;
    size_t chunk = len - 2;
    if (chunk > p->expected - p->received) {
        pending_drop(p);
        rejected(out, id);
        return;
    }
    memcpy(p->data + p->received, d + 2, chunk);
    p->received += chunk;
    if (!(flags & FLAG_LAST) && p->received < p->expected)
        return;
    if (p->received != p->expected) {
        pending_drop(p);
        rejected(out, id);
        return;
    }
    reply(out, id, OPCODE_SUCCESS);
    out->completed = 1;
    out->id = id;
    out->data = p->data;
    out->len = p->received;
    p->data = NULL;
    pending_drop(p);
}

void iap2_ft_accept(struct iap2_ft_receiver *r, const uint8_t *d, size_t len,
                    struct iap2_ft_outcome *out)
{
    memset(out, 0, sizeof(*out));
    if (len < 2)
        return;
    int id = d[0];
    int flags = d[1];
    switch (flags & OPCODE_MASK) {
    case OPCODE_DATA:
        data(r, id, flags, d, len, out);
        break;
    case OPCODE_CANCEL: {
        struct iap2_ft_pending *p = pending_find(r, id);
        if (p) {
            pending_drop(p);
            complete_empty(out, id);
        }
        break;
    }
    case OPCODE_SETUP:
        setup(r, id, d, len, out);
        break;
    default:
        break;
    }
}
