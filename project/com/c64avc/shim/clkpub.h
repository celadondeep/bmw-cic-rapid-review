/*
 * clkpub: the DSP clock block in the RGB mailbox page.
 *
 * A BIOS task of our own (made at the first mailbox SEI) wakes every period_ms (host control +0x090, default 20),
 * snapshots avSync's clock words (base_pts, base_tick, dsp_ms_tick, mode, speed) and a few status words with
 * interrupts off, once it holds the PCI master lock, and writes them into the page: +0x0a4 seq odd, the body
 * +0x0a8..+0x0df, then +0x0a0..+0x0a7 magic + seq even (a seqlock for the host). It re-reads the host's clock
 * control (+0x080..+0x09f) every 16th pass and publishes only while its magic, version and session match and
 * enable is 1. It does not depend on video decoding (audio-only sessions keep it).
 */
#ifndef CLKPUB_H
#define CLKPUB_H

#include <stdint.h>

#define CLKPUB_CTL_MAGIC   0x48435043u   /* "CPCH" */
#define CLKPUB_BLK_MAGIC   0x44435043u   /* "CPCD" */
#define CLKPUB_VERSION     1u
#define CLKPUB_CTL         0x080u        /* host clock control, 32 B */
#define CLKPUB_BLK         0x0a0u        /* DSP clock block, 64 B */
#define CLKPUB_PERIOD_MS   20u           /* default; the host may ask for 10..100 */
#define CLKPUB_CTL_EVERY   16u           /* passes between reads of the control */
#define CLKPUB_TSK_PRI     14            /* above the decoder and IPC tasks (theirs not read: 15 is BIOS' top) */

/* control words (+0x080) and block words (+0x0a0) */
enum { CLK_C_MAGIC, CLK_C_VERSION, CLK_C_SESSION, CLK_C_ENABLE, CLK_C_PERIOD, CLK_C_WORDS = 8 };
enum { CLK_K_MAGIC, CLK_K_SEQ, CLK_K_TICK, CLK_K_BASE_PTS, CLK_K_BASE_TICK, CLK_K_REF, CLK_K_MODE, CLK_K_SPEED,
       CLK_K_APTS, CLK_K_AERR, CLK_K_AES, CLK_K_DISP, CLK_K_READY, CLK_K_REBASES, CLK_K_SESSION, CLK_K_LOCKWAIT,
       CLK_K_WORDS };

/* A mailbox SEI (rgbout_sei, task context): the page and session to publish into. The first call makes the task
 * (DSP) after pcim_init; a new session or address restarts seq and reads the control at the next pass. */
void clkpub_session(uint32_t session, uint32_t mbox);
/* One pass of the task (the PC tests call it directly). */
void clkpub_pass(void);
/* The period the task sleeps (ms). */
uint32_t clkpub_period(void);

typedef struct clkpub_stats {
    uint32_t task;              /* 1 made, 0 not yet, -1 TSK_create failed */
    uint32_t passes, publishes, ctl_reads, ctl_bad, errors, rebases;
    uint32_t wait_max;          /* longest lock wait of a publish, htime ticks */
} clkpub_stats_t;
extern clkpub_stats_t clkpub_stats;

#ifndef _TMS320C6X
/* PC: the image words the snapshot reads, by address (IMG_AVS_* etc.); unknown addresses read 0. */
void clkpub_host_set(uint32_t addr, uint32_t value);
#endif

#endif
