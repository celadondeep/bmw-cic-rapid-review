/*
 * pcim: the DM642's PCI master, shared between BMW's IPC engine and the shim (native 1280 RGB route).
 *
 *  - One lock (a BIOS semaphore, count 1) for the master. BMW's IPC engine takes it through two hooks: dspload
 *    re-points its only pci_master_read call (0x81eed4d4) and its only pci_master_write call (0x81eed594) to
 *    pcim_ipc_read / pcim_ipc_write (blob header v2 words +0x24 / +0x28). Until pcim_init ran the hooks pass
 *    straight through (the lock pointer is 0 in the loaded .bss).
 *  - The MASTEROK handler slot [1] of pci_event_handlers (0x8191e1b0) is replaced at pcim_init by a dispatcher:
 *    a completion of the IPC's transfer goes to BMW's handler and then frees the master, one of ours wakes the
 *    shim or starts the next piece of a job. So a completion is never given to the wrong owner.
 *  - Synchronous transfers of the shim: pcim_start (takes the lock, starts one transfer through BMW's own
 *    pci_master_*), then pcim_wait (waits for its completion, frees the master). Task context only.
 *  - Jobs (asynchronous): pcim_job_start takes the lock and starts a list of DSP -> PCI writes; the dispatcher
 *    (HWI) starts each next segment from the previous one's MASTEROK while the shim's task decodes. Between
 *    two segments the job gives the master to anyone waiting for the lock (the IPC hooks, a synchronous
 *    transfer of the shim) and takes it back when that transfer ends, so a waiter waits at most one segment.
 *    One job at a time; its segment list and source memory (SDRAM, written back) must stay valid until it
 *    ended. pcim_job_poll / _wait / _cancel / _end follow it from the task. A lost MASTEROK, a segment that
 *    does not finish (50 ms) and a job left suspended with a free lock are caught by pcim_job_poll and by the
 *    IPC hook while it waits for the lock.
 * On the PC (no _TMS320C6X, no PCIM_SIM) the same API is a fake PCI target: memory regions registered by the
 * test (pcim_host_*), jobs advanced by the test (pcim_host_job_step) or by waiting (pcim_sleep), so the
 * shim's RGB output can be checked byte for byte.
 */
#ifndef PCIM_H
#define PCIM_H

#include <stdint.h>

enum {
    PCIM_OK = 0,
    PCIM_E_INIT = 1,        /* semaphores could not be created / no hook */
    PCIM_E_LOCK = 2,        /* the lock was not free within the wait */
    PCIM_E_BUSY = 3,        /* the master was busy although we held the lock (an IPC transfer from before
                               the hooks, or hooks missing): nothing started; or ours was flushed */
    PCIM_E_TIMEOUT = 4,     /* our transfer did not finish in time: flushed */
    PCIM_E_ABORT = 5,       /* master or target abort */
    PCIM_E_ARG = 6,         /* count 0, > 0xFFFC or not a multiple of 4, unaligned address; job: none / two */
    PCIM_E_CANCELLED = 7    /* job: pcim_job_cancel stopped it between two segments */
};

#define PCIM_MAX_BYTES 0xfffcu

/* Once, in task context: create the lock and the completion semaphores, install the MASTEROK dispatcher.
 * 0 or PCIM_E_INIT. Idempotent. */
int pcim_init(void);
/* 1 when dspload put our hooks into the IPC's call sites (seen by a hook call since pcim_init), else 0 */
int pcim_hooks_seen(void);

/* dir 0 = PCI -> DSP (prefetchable read), 1 = DSP -> PCI (write). dsp: DSP-side buffer (L2 or SDRAM, word
 * aligned; SDRAM sources must be written back first), bus: PCI address, n: bytes (4..0xFFFC, multiple of 4). */
int pcim_start(int dir, void *dsp, uint32_t bus, uint32_t n);
/* Wait for the transfer pcim_start began (at most ~50 ms), free the master. PCIM_OK or an error. The
 * MASTEROK handler frees the master (gives the lock to a waiter or a suspended job) as soon as the transfer ends,
 * so a waiter does not wait until the calling task runs again; pcim_wait then only collects the result. Every
 * successful pcim_start must be followed by its pcim_wait in the same task: until then pcim_start and
 * pcim_sync_list of other tasks wait (at most ~20 ms, then PCIM_E_LOCK); the IPC and jobs do not. */
int pcim_wait(void);
/* both */
int pcim_xfer(int dir, void *dsp, uint32_t bus, uint32_t n);

/* ---- jobs: a list of DSP -> PCI writes, chained by the MASTEROK dispatcher ---- */
typedef struct pcim_seg {
    const void *dsp;            /* SDRAM, word aligned, written back from the cache */
    uint32_t bus, n;            /* PCI address (word aligned), bytes (4..PCIM_MAX_BYTES, multiple of 4) */
} pcim_seg_t;
enum { PCIM_JOB_IDLE = 0, PCIM_JOB_RUNNING = 1, PCIM_JOB_ENDED = 2 };
typedef struct pcim_job_result {
    int err;                    /* PCIM_OK, PCIM_E_ABORT / TIMEOUT / BUSY (flushed by the IPC) / CANCELLED */
    uint32_t done;              /* segments that completed */
    uint32_t ticks;             /* htime from the start to the end (the bus time including the IPC's turns) */
    uint32_t yields;            /* times it gave the master to a waiter */
} pcim_job_result_t;
/* Task: take the lock and start segment 0. PCIM_OK, or PCIM_E_ARG (n 0, a bad segment, a job not ended),
 * PCIM_E_LOCK / PCIM_E_BUSY / PCIM_E_INIT (nothing started). */
int pcim_job_start(const pcim_seg_t *segs, uint32_t n);
/* Task: the job's state (PCIM_JOB_*), after catching a lost completion / a stuck segment / a suspended job
 * whose lock is free. Cheap; call it often. */
int pcim_job_poll(void);
/* Task: until the job is not running or about ms milliseconds passed. Returns the state. */
int pcim_job_wait(uint32_t ms);
/* Task: start no further segment (the one on the bus finishes); then pcim_job_wait. */
void pcim_job_cancel(void);
/* Task: an ENDED job -> IDLE, its result in r. PCIM_OK, or PCIM_E_ARG when no job ended. */
int pcim_job_end(pcim_job_result_t *r);
/* Task: block for about ms milliseconds (BIOS ticks). */
void pcim_sleep(uint32_t ms);

/* Task: n DSP -> PCI writes back to back under one hold of the lock (an IPC call or a job waits for all n);
 * fill(ctx, wait) runs first, once the lock is held (wait: htime ticks spent waiting for it), to take a snapshot
 * into the sources and write them back. PCIM_OK or the first error (the rest is not written). */
typedef void (*pcim_fill_fn)(void *ctx, uint32_t wait_ticks);
int pcim_sync_list(const pcim_seg_t *segs, uint32_t n, pcim_fill_fn fill, void *ctx);

typedef struct pcim_stats {
    uint32_t xfers, bytes;
    uint32_t lock_waits;        /* pcim_start / pcim_job_start had to wait for the lock */
    uint32_t ipc_locked;        /* IPC transfers that went through the lock */
    uint32_t ipc_unlocked;      /* IPC transfers that passed before pcim_init */
    uint32_t ipc_lock_timeouts; /* IPC hook gave up waiting (100 ms) and went on without the lock */
    uint32_t ipc_wait_max;      /* longest wait of an IPC hook for the lock, htime ticks (reset by the reader) */
    uint32_t lost_ok;           /* our completion found without its MASTEROK interrupt (poll fallback) */
    uint32_t stale_ok;          /* MASTEROK already set when we started (W1C'd) */
    uint32_t aborts, timeouts, busy;
    uint32_t jobs, job_segs, yields;
    uint32_t hwi_releases;      /* pcim_start transfers whose lock the MASTEROK handler released directly */
} pcim_stats_t;
extern pcim_stats_t pcim_stats;


#ifndef _TMS320C6X
/* PC fake target: bus [bus, bus + n) is the memory at mem. fail_k: the k-th transfer from now (synchronous or
 * a job segment) fails (k = 1 the next one) with err; 0 = never. */
void pcim_host_reset(void);
int pcim_host_region(uint32_t bus, void *mem, uint32_t n);
void pcim_host_fail(uint32_t k, int err);
/* Run up to n segments of the job (the bus working while the DSP decodes); returns the segments run. */
uint32_t pcim_host_job_step(uint32_t n);
/* Segments a pcim_sleep(1) runs (default 2); a callback after every slept millisecond (the host side). */
void pcim_host_sleep_rate(uint32_t segs_per_ms);
extern void (*pcim_host_on_sleep)(void);
/* a callback after every transfer of pcim_sync_list (a host read between two of them) */
extern void (*pcim_host_on_xfer)(void);
/* The current (or last) job's segment list, and jobs started so far. */
const pcim_seg_t *pcim_host_job_segs(uint32_t *n);
uint32_t pcim_host_jobs(void);
#endif

#endif
