/* Test the actual writer with an in-memory ring and an independent
 * byte-level model. Exercise every pair of aligned cursors in a small ring. */
#include <stdio.h>
#include <string.h>
#include "dsp_ring.h"

#define SIZE 192u
struct fixture { dsp_vring_hdr h; uint8_t bytes[SIZE + 8]; };
static struct fixture actual, expected;
static uint8_t pattern[SIZE];
static unsigned cases;

static int check(unsigned w, unsigned rd, unsigned pre, unsigned a, unsigned b)
{
    dsp_vring_rec rec;
    unsigned n = pre + a + b, need = (sizeof(rec) + n + 3u) & ~3u;
    unsigned free_bytes = (rd + SIZE - w - 4u) % SIZE;
    unsigned skip = (w + need > SIZE ? SIZE - w : 0);
    int reject = need > SIZE / 2 || need + skip > free_bytes;
    unsigned pos = skip ? 0 : w;
    int result;
    memset(&actual, 0, sizeof actual);
    memset(actual.bytes, 0xa5, sizeof actual.bytes);
    actual.h.size = SIZE;
    actual.h.reader_pid = 1;
    actual.h.wpos = w;
    actual.h.rpos = rd;
    memcpy(&expected, &actual, sizeof actual);
    if (!reject) {
        uint32_t marker = DSP_REC_WRAP;
        if (skip) memcpy(expected.bytes + w, &marker, sizeof marker);
        memset(&rec, 0, sizeof rec);
        rec.kind = DSP_REC_FRAME;
        rec.len = n;
        rec.idr = 1;
        rec.pts_us = 1234567890123ULL;
        rec.pad = 99;
        memcpy(expected.bytes + pos, &rec, sizeof rec);
        memcpy(expected.bytes + pos + sizeof rec, pattern, pre);
        memcpy(expected.bytes + pos + sizeof rec + pre, pattern + 52, a);
        memcpy(expected.bytes + pos + sizeof rec + pre + a, pattern + 103, b);
        expected.h.wpos = (pos + need) % SIZE;
    }
    result = dsp_vring_put_spans(&actual.h, pre ? pattern : NULL, pre,
                                pattern + 52, a, b ? pattern + 103 : NULL, b,
                                1, 1234567890123ULL, 99);
    ++cases;
    if (result != reject || memcmp(&actual, &expected, sizeof actual)) {
        printf("FAIL w=%u rd=%u lengths=%u/%u/%u expected=%d got=%d\n",
               w,rd,pre,a,b,reject,result);
        return 1;
    }
    return 0;
}

int main(void)
{
    unsigned i, w, rd;
    static const unsigned lengths[][3] = {
        {0, 5, 0}, {0, 5, 7}, {49, 5, 7}, {49, 10, 13}, {49, 10, 14}, {0, 72, 0}
    };
    for (i = 0; i < SIZE; ++i) pattern[i] = (uint8_t)(i + 1);
    for (w = 0; w < SIZE; w += 4)
        for (rd = 0; rd < SIZE; rd += 4)
            for (i = 0; i < sizeof lengths / sizeof lengths[0]; ++i)
                if (check(w,rd,lengths[i][0],lengths[i][1],lengths[i][2])) return 1;
    memset(&actual, 0, sizeof actual);
    actual.h.size = SIZE;
    if (!dsp_vring_put(&actual.h, pattern, 5, 0, 1)) return 1;
    actual.h.reader_pid = 1;
    memcpy(&expected, &actual, sizeof actual);
    if (!dsp_vring_put_spans(&actual.h, NULL, 0, pattern, 5, NULL, 1, 0, 1, 0) ||
        !dsp_vring_put_spans(&actual.h, NULL, 0, pattern, 5, pattern, UINT32_MAX, 0, 1, 0) ||
        memcmp(&actual, &expected, sizeof actual)) return 1;
    printf("Ring: %u cursor/layout combinations and 3 rejected submissions passed\n", cases);
    return 0;
}
