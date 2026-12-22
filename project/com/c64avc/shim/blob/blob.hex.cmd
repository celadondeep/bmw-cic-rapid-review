/* hex6x: one raw little-endian image of the BLOB range, gaps and .bss/.far filled with 0.
 * scripts/wordswap.py trims it to blob_end and makes the big-endian-word copy for the boot table. */
blob.out
--binary
--image
--fill=0
--order=L
-o blob.bin
ROMS
{
    BLOB: origin = 0x819f30e0, length = 0x004ccf20, romwidth = 32
}
