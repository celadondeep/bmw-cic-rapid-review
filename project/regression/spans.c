/* Compare every sequence of 1..5 NALs from eight representative classes
 * against the existing copy filter. No DSP or handset is required. */
#include <stdio.h>
#include <string.h>
#include "dsp_h264.h"

static int check_case(unsigned code, unsigned count)
{
    static const uint8_t types[] = {1, 5, 6, 7, 8, 0, 24, 23};
    struct dsp_au a, ref;
    uint8_t data[96], output[96];
    uint8_t *in = data + (code & 3);
    size_t len = 0, first = 0, second = 0, split = 0;
    int runs = 0, keeping = 0;
    unsigned i;
    for (i = 0; i < count; ++i, code >>= 3) {
        uint8_t type = types[code & 7];
        int keep = type && type < 24 && type != 7 && type != 8;
        unsigned n = 1 + ((code + i) % 9);
        if (keep && !keeping) {
            ++runs;
            if (runs == 1) first = len;
            if (runs == 2) second = len;
        }
        if (keeping && !keep && runs == 1) split = len - first;
        keeping = keep;
        memset(in + len, 0, 3);
        in[len + 3] = (uint8_t)n;
        in[len + 4] = type;
        memset(in + len + 5, (int)i + 1, n - 1);
        len += 4 + n;
    }
    if (dsp_au_inspect_length4(in, len, &a) ||
        dsp_au_filter_length4(in, len, output, sizeof output, &ref))
        return 1;
    if (a.out_len != ref.out_len || a.vcl != ref.vcl || a.idr != ref.idr ||
        a.nals != ref.nals || a.dropped != ref.dropped || a.max_nal != ref.max_nal ||
        a.sps != ref.sps || a.pps != ref.pps ||
        a.sps_len != ref.sps_len || a.pps_len != ref.pps_len)
        return 2;
    if (a.view != ((runs == 1 || runs == 2) ? in + first : NULL) ||
        a.tail != (runs == 2 ? in + second : NULL) ||
        a.tail_len != (runs == 2 ? a.out_len - split : 0) ||
        (a.view && memcmp(a.view, output, a.out_len - a.tail_len)) ||
        (a.tail && memcmp(a.tail, output + split, a.tail_len)))
        return 3;
    /* Truncate the final NAL and ensure no partial view escapes. */
    if (!dsp_au_inspect_length4(in, len - 1, &a) || a.view || a.tail || a.tail_len)
        return 4;
    in[len] = 0;
    if (!dsp_au_inspect_length4(in, len + 1, &a) || a.view || a.tail || a.tail_len)
        return 5;
    return 0;
}

int main(void)
{
    unsigned count, code, passed = 0;
    for (count = 1; count <= 5; ++count) {
        for (code = 0; code < (1u << (count * 3)); ++code) {
            int rc = check_case(code, count);
            if (rc) {
                printf("FAIL count=%u code=%u check=%d\n", count, code, rc);
                return 1;
            }
            ++passed;
        }
    }
    printf("Length4: %u sequences matched, %u incomplete inputs rejected\n", passed, 2 * passed);
    return 0;
}
