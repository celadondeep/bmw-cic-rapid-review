/* The echo canceller's reference: what FABSDS plays, on a 16 kHz slot timeline (aec.h). */
#include "aec.h"

#include <pthread.h>
#include <string.h>

#define BLK_SHIFT 6                                   /* 64 samples per tagged block */
#define BLK (1 << BLK_SHIFT)
#define NBLK (AEC_REF_SLOTS / BLK)

static struct {
    pthread_mutex_t lock;
    int16_t s[AEC_REF_SLOTS];
    uint64_t tag[NBLK];                               /* slot >> BLK_SHIFT the block holds, + 1; 0 = empty */
} R = {.lock = PTHREAD_MUTEX_INITIALIZER};

uint64_t aec_slot(uint64_t us)
{
    return us / 1000u * (AEC_RATE / 1000u) + (us % 1000u) * (AEC_RATE / 1000u) / 1000u;
}

void aec_ref_put(uint64_t slot, const int16_t *s, int n, uint64_t now_slot)
{
    int i;
    pthread_mutex_lock(&R.lock);
    for (i = 0; i < n; i++) {
        uint64_t t = slot + (uint64_t)i;
        uint64_t b = t >> BLK_SHIFT;
        unsigned k = (unsigned)(b % NBLK);
        if (t > now_slot + AEC_REF_AHEAD)
            break;
        if (R.tag[k] != b + 1) {                      /* a block of an earlier round: start it empty */
            memset(R.s + (size_t)k * BLK, 0, sizeof(int16_t) * BLK);
            R.tag[k] = b + 1;
        }
        R.s[t % AEC_REF_SLOTS] = s[i];
    }
    pthread_mutex_unlock(&R.lock);
}

int aec_ref_get(uint64_t slot, int16_t *out, int n)
{
    int i, got = 0;
    pthread_mutex_lock(&R.lock);
    for (i = 0; i < n; i++) {
        uint64_t t = slot + (uint64_t)i;
        if (R.tag[(t >> BLK_SHIFT) % NBLK] == (t >> BLK_SHIFT) + 1) {
            out[i] = R.s[t % AEC_REF_SLOTS];
            got++;
        } else {
            out[i] = 0;
        }
    }
    pthread_mutex_unlock(&R.lock);
    return got;
}

void aec_ref_reset(void)
{
    pthread_mutex_lock(&R.lock);
    memset(R.tag, 0, sizeof(R.tag));
    pthread_mutex_unlock(&R.lock);
}
