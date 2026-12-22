/*
 * Fixed header at the start of the blob (0x819f30e0). The image patch and its tools read these words;
 * their offsets never move when the code changes.
 *   +0x00 magic 'AVCB' (bytes 41 56 43 42)     +0x04 version
 *   +0x08 init: blob_init (zero .bss/.far, copy .cinit). Optional: every shim entry point runs it once.
 *   +0x0c fxns: the shim's 13-word table; words 1..12 replace the image's cal_viddec_fxns .cinit words
 *         (file 0x134eb0..0x134edc). Word 0 is not copied.
 *   +0x10 idma2: the shim's 5-word IDMA2 table; words 1..4 replace the image's cal_idma2_fxns .cinit
 *         words (file 0x134ef0..0x134efc).
 *   +0x14 orig_cal, +0x18 orig_idma2: the original words the shim forwards to (13 and 5); the patch tool
 *         must check them against the image before patching.
 *   +0x1c blob_end: first address after the blob (.bss/.far included).
 *   +0x20 stats: shim_stats_t, for peeking at the shim's counters.
 * Version 2 (native 1280 RGB route) adds:
 *   +0x24 ipc_read_hook, +0x28 ipc_write_hook: pcim_ipc_read / pcim_ipc_write (src/pcim.c). dspload points the
 *         IPC's only pci_master_read call (0x81eed4d4) and only pci_master_write call (0x81eed594) at them; they
 *         lie in .ipchook, within B reach (+-4 MiB) of both (blob.cmd). 0 = no hooks.
 */
#include <stdint.h>
#include "shim.h"

void blob_init(void);
int pcim_ipc_read(uint32_t cnt, uint32_t pci_src, void *dsp_dst);
int pcim_ipc_write(uint32_t cnt, const void *dsp_src, uint32_t pci_dst);
extern const uint32_t *const shim_orig_cal_words_p;
extern const uint32_t *const shim_orig_idma2_words_p;
extern far char blob_end[];

typedef struct {
    uint32_t magic;
    uint32_t version;
    void (*init)(void);
    const IALG_Fxns *fxns;
    const IDMA2_Fxns *idma2;
    const uint32_t *const *orig_cal;
    const uint32_t *const *orig_idma2;
    const char *blob_end;
    shim_stats_t *stats;
    int (*ipc_read_hook)(uint32_t, uint32_t, void *);
    int (*ipc_write_hook)(uint32_t, const void *, uint32_t);
} blob_header_t;

#pragma DATA_SECTION(blob_header, ".blobhdr")
const blob_header_t blob_header = {
    0x42435641u, 2u, blob_init, &shim_fxns, &shim_idma2_fxns,
    &shim_orig_cal_words_p, &shim_orig_idma2_words_p, blob_end, &shim_stats, pcim_ipc_read, pcim_ipc_write
};
