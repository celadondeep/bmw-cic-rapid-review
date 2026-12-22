/*
 * Run-time init for a blob linked with -c (ROM model) and no RTS: zero .bss/.far, then copy the COFF
 * .cinit records (the walk of RTS autoinit.c: {len, addr, data}, aligned to 8, ending at len 0).
 * From ti-cgt/proof/blob_init.c, made C89 (declarations first).
 */
#include <stdint.h>
extern far int __cinit__;                           /* linker: start of .cinit, -1 if none */
extern far char blob_bss_start[], blob_bss_end[];   /* from blob.cmd */

void blob_init(void)
{
    char *p;
    const uint32_t *rec;
    uint32_t len;

    for (p = blob_bss_start; p < blob_bss_end; p++)
        *p = 0;
    rec = (const uint32_t *)_symval(&__cinit__);
    if ((int)rec == -1)
        return;
    while ((len = *rec++) != 0) {
        uint8_t *to = (uint8_t *)*rec++;
        const uint8_t *from = (const uint8_t *)rec;
        uint32_t i;
        for (i = 0; i < len; i++)
            to[i] = from[i];
        rec = (const uint32_t *)(((uint32_t)(from + len) + 7) & ~7u);
    }
}
