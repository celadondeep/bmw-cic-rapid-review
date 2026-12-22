/*
 * pcim: the PCI master shared between BMW's IPC engine and the shim. Design and contract: pcim.h.
 * C89 + stdint.
 */
#include <stdint.h>
#include <string.h>

#include "pcim.h"
#include "shim_image.h"

pcim_stats_t pcim_stats;

#if defined(_TMS320C6X) || defined(PCIM_SIM)

typedef void (*evt_fn)(int a4, void *arg);
#ifdef PCIM_SIM
/* Host simulation of the PCI port, DSP/BIOS semaphores and IPC (header supplied by caller) */
#include "pcim_sim.h"
#else
typedef void *(*sem_create_fn)(int count, void *attrs);
typedef int (*sem_pend_fn)(void *sem, uint32_t timeout);
typedef void (*sem_post_fn)(void *sem);
typedef int (*mread_fn)(uint32_t cnt, uint32_t pci_src, void *dsp_dst);
typedef int (*mwrite_fn)(uint32_t cnt, const void *dsp_src, uint32_t pci_dst);
typedef uint32_t (*hwi_off_fn)(void);
typedef void (*hwi_restore_fn)(uint32_t key);
typedef uint32_t (*htime_fn)(void);

#define SEM_CREATE(c)   (((sem_create_fn)IMG_SEM_CREATE)((c), 0))
#define SEM_PEND(s, t)  (((sem_pend_fn)IMG_SEM_PEND)((s), (t)))
#define SEM_POST(s)     (((sem_post_fn)IMG_SEM_POST)(s))
#define HWI_OFF()       (((hwi_off_fn)IMG_HWI_DISABLE)())
#define HWI_RESTORE(k)  (((hwi_restore_fn)IMG_HWI_RESTORE)(k))
#define HTIME()         (((htime_fn)IMG_HTIME)())
#define RD(a)           (*(volatile uint32_t *)(a))
#define WR(a, v)        (*(volatile uint32_t *)(a) = (v))
#define MREAD(n, bus, dsp)  (((mread_fn)IMG_PCI_MASTER_READ)((n), (bus), (dsp)))
#define MWRITE(n, dsp, bus) (((mwrite_fn)IMG_PCI_MASTER_WRITE)((n), (dsp), (bus)))
#define EVT1_GET()      (*(evt_fn volatile *)IMG_PCI_EVT1_FXN)
#define EVT1_SET(f)     (*(evt_fn volatile *)IMG_PCI_EVT1_FXN = (f))
#endif

#define HT_PER_MS       62500u      /* htime counts per ms (1 ms tick, inferred: shim_image.h) */
#define WAIT_TICKS      5u          /* completion semaphore, then the poll fallback */
#define XFER_MAX_MS     50u
#define LOCK_TICKS      20u
#define IPC_LOCK_TICKS  100u
#ifndef PCIM_HANDLER_OK
/* BMW's handler (pciipc_on_master_done 0x81eec8f0) lives in its main code section */
#define PCIM_HANDLER_OK(f) ((uint32_t)(f) >= 0x81ec0000u && (uint32_t)(f) < IMG_MAIN_CODE_END)
#endif

/* htime since t0, 0 if the clock reads earlier than t0: htime (BIOS tick x 62500 + TIMER0.CNT) is read without
 * a lock and can step back by up to one tick; an unsigned wraparound then reads as ~68.7 s and would fire every
 * timeout below at once */
static uint32_t ht_since(uint32_t t0)
{
    uint32_t d = HTIME() - t0;
    return d >= 0x80000000u ? 0u : d;
}

enum { OWNER_NONE = 0, OWNER_SHIM = 1, OWNER_IPC = 2, OWNER_IPC_NOLOCK = 3, OWNER_JOB = 4 };
/* job states: RUN = a segment on the bus (owner JOB, the job holds the lock); SUSP = between two segments,
 * the master given to a waiter (the lock posted); END = finished, not yet collected by pcim_job_end */
enum { J_IDLE = 0, J_RUN = 1, J_SUSP = 2, J_END = 3 };
/* what to post after the interrupts are back on (SEM_post never runs with interrupts off in task context) */
#define POST_LOCK  1
#define POST_JDONE 2

/* .bss: zero in the loaded image, so the IPC hooks pass through until pcim_init */
static volatile struct {
    void *lock;         /* count 1: whoever holds it may program the master */
    void *done;         /* count 0: posted by the dispatcher for our synchronous completions */
    void *jdone;        /* count 0: posted when a job ends */
    void *nap;          /* count 0, never posted: pcim_sleep */
    /* count 1: held by a calling task from the start of its synchronous transfer(s) until the result is
     * collected; the IPC hooks and jobs never take it. Because the MASTEROK handler releases the master lock
     * before the calling task wakes to collect the result, P.lock alone does not serialize shared synchronous
     * state (done, started, overrun, hwi_*) between concurrent tasks (e.g. clock task and video decode task).
     * Always taken before P.lock, never while holding it. */
    void *txn;
    int owner;          /* whose transfer the next MASTEROK completes */
    int passing;        /* IPC hook calls between "no lock yet" and the return of BMW's function */
    int hook_seen;
    evt_fn saved;       /* BMW's MASTEROK handler (pciipc_on_master_done) */
    int started;        /* pcim_start began a transfer that pcim_wait has not ended */
    int overrun;        /* the IPC went on without the lock (100 ms) while ours ran: ours was flushed */
    int waiters;        /* tasks waiting for the lock (IPC hooks, the shim): a job yields to them */
    /* Synchronous transfer state for pcim_start (not pcim_sync_list, which keeps the lock across its list):
     * hwi_release = MASTEROK handler releases the lock immediately; hwi_done = handler already released it
     * (the master may already carry another owner's transfer); hwi_err = its result */
    int hwi_release, hwi_done, hwi_err;
} P;
static volatile struct {
    const pcim_seg_t *seg;
    uint32_t n, i;      /* segments, the one on the bus / next */
    int state, cancel, err;
    uint32_t t0, t_seg, t_end, yields;
} J;


static void posts(int f)
{
    if (f & POST_LOCK)
        SEM_POST(P.lock);
    if (f & POST_JDONE)
        SEM_POST(P.jdone);
}

/* interrupts off, the lock held for the job: segment J.i onto the bus through BMW's pci_master_write */
static void seg_go(void)
{
    const pcim_seg_t *s = J.seg + J.i;
    P.owner = OWNER_JOB;
    J.state = J_RUN;
    J.t_seg = HTIME();
    MWRITE(s->n, s->dsp, s->bus);
    pcim_stats.xfers++;
    pcim_stats.bytes += s->n;
    pcim_stats.job_segs++;
}

static int job_finish(int err)
{
    J.err = err;
    J.state = J_END;
    J.t_end = HTIME();
    return POST_LOCK | POST_JDONE;
}

/* Interrupts off; the master is free and the lock is held by whoever's transfer just ended. A suspended job
 * gets it back when nobody else waits (the lock stays taken), else it goes to the lock. Returns the posts. */
static int master_release(void)
{
    if (J.state == J_SUSP) {
        if (J.cancel)
            return job_finish(PCIM_E_CANCELLED);
        if (P.waiters == 0) {
            seg_go();
            return 0;
        }
    }
    return POST_LOCK;
}

/* interrupts off; segment J.i ended (its MASTEROK taken, owner reset): the next one, a yield or the end */
static int seg_done(void)
{
    uint32_t is = RD(PCI_REG_PCIIS) & (PCI_IS_PCIMASTER | PCI_IS_PCITARGET);
    if (is) {
        WR(PCI_REG_PCIIS, is);
        pcim_stats.aborts++;
        return job_finish(PCIM_E_ABORT);
    }
    J.i++;
    if (J.i >= J.n)
        return job_finish(PCIM_OK);
    if (J.cancel)
        return job_finish(PCIM_E_CANCELLED);
    if (P.waiters > 0) {
        J.state = J_SUSP;
        J.yields++;
        pcim_stats.yields++;
        return POST_LOCK;
    }
    seg_go();
    return 0;
}

/* MASTEROK (HWI context, called by pci_isr through pci_event_handlers[1]) */
static void pcim_masterok(int a4, void *arg)
{
    uint32_t key = HWI_OFF();
    int o = P.owner, f = 0;
    if (o == OWNER_SHIM) {
        P.owner = OWNER_NONE;
        if (P.hwi_release) {
            /* the master is idle and nobody else's transfer has started yet: take this one's abort bits now
             * (later they could be another owner's), then free the master here so higher-priority waiters
             * (such as the IPC task) do not wait for the lower-priority calling task to be scheduled again */
            uint32_t is = RD(PCI_REG_PCIIS) & (PCI_IS_PCIMASTER | PCI_IS_PCITARGET);
            if (is) {
                WR(PCI_REG_PCIIS, is);
                pcim_stats.aborts++;
            }
            P.hwi_err = is ? PCIM_E_ABORT : PCIM_OK;
            P.hwi_release = 0;
            P.hwi_done = 1;
            pcim_stats.hwi_releases++;
            f = master_release();
        }
        HWI_RESTORE(key);
        posts(f);
        SEM_POST(P.done);
        return;
    }
    if (o == OWNER_JOB) {
        P.owner = OWNER_NONE;
        f = seg_done();
        HWI_RESTORE(key);
        posts(f);
        return;
    }
    HWI_RESTORE(key);
    P.saved(a4, arg);
    key = HWI_OFF();
    if (o == OWNER_IPC) {
        P.owner = OWNER_NONE;
        f = master_release();
    } else if (o == OWNER_IPC_NOLOCK) {
        P.owner = OWNER_NONE;
        if (P.started && !P.hwi_done)       /* ours had not ended when this one started: it was flushed */
            P.overrun = 1;
        if (J.state == J_RUN) {     /* the IPC flushed the job's segment: the job ends, its lock is freed */
            pcim_stats.busy++;
            f = job_finish(PCIM_E_BUSY);
        }
    }
    HWI_RESTORE(key);
    posts(f);
}

/* Task context: a job's lost MASTEROK (one-event ISR), a segment that does not end, a suspended job whose
 * lock nobody took (a waiter that timed out). */
static void job_kick(void)
{
    uint32_t key;
    int f = 0;
    if (J.state != J_RUN && J.state != J_SUSP)
        return;
    key = HWI_OFF();
    if (J.state == J_RUN && P.owner == OWNER_JOB) {
        if (!(RD(PCI_REG_PCIMC) & PCI_MC_START_MASK)) {
            /* ended, its interrupt not (yet) served: take it here, a late ISR entry then finds nothing */
            if (RD(PCI_REG_PCIIS) & PCI_IS_MASTEROK)
                WR(PCI_REG_PCIIS, PCI_IS_MASTEROK);
            P.owner = OWNER_NONE;
            pcim_stats.lost_ok++;
            f = seg_done();
        } else if (ht_since(J.t_seg) > XFER_MAX_MS * HT_PER_MS) {
            WR(PCI_REG_PCIMC, RD(PCI_REG_PCIMC) & ~PCI_MC_START_MASK);   /* START = 0: flush */
            if (RD(PCI_REG_PCIIS) & PCI_IS_MASTEROK)
                WR(PCI_REG_PCIIS, PCI_IS_MASTEROK);
            P.owner = OWNER_NONE;
            pcim_stats.timeouts++;
            f = job_finish(PCIM_E_TIMEOUT);
        }
    }
    HWI_RESTORE(key);
    posts(f);
    if (J.state == J_SUSP && P.waiters == 0 && SEM_PEND(P.lock, 0)) {
        key = HWI_OFF();
        f = master_release();
        HWI_RESTORE(key);
        posts(f);
    }
}

/* Task context: the lock within about `ticks` ms, catching a stuck job meanwhile. 1 got it. */
static int lock_take(uint32_t ticks, uint32_t *waited)
{
    uint32_t key, i;
    int got;
    key = HWI_OFF();
    P.waiters++;
    HWI_RESTORE(key);
    got = SEM_PEND(P.lock, 0);
    *waited = !got;
    for (i = 0; !got && i < ticks; i++) {
        job_kick();
        got = SEM_PEND(P.lock, 1);
    }
    key = HWI_OFF();
    P.waiters--;
    HWI_RESTORE(key);
    return got;
}

/* Task context, before lock_take: the synchronous transfer state (P.txn) for this task. 1 got it. */
static int txn_take(void)
{
    return SEM_PEND(P.txn, 0) || SEM_PEND(P.txn, LOCK_TICKS);
}

/* The IPC side (ipcTx / ipcDma task context): returns 1 if the call passes without the lock. */
int pcim_ipc_enter(void)
{
    void *lk;
    uint32_t key = HWI_OFF(), t0, w, waited;
    P.hook_seen = 1;
    lk = P.lock;
    if (!lk)
        P.passing++;
    HWI_RESTORE(key);
    if (!lk) {
        pcim_stats.ipc_unlocked++;
        return 1;
    }
    t0 = HTIME();
    if (lock_take(IPC_LOCK_TICKS, &waited)) {
        P.owner = OWNER_IPC;
        pcim_stats.ipc_locked++;
    } else {
        /* the master stayed taken for 100 ms (a stuck transfer): go on, as the IPC did before the hooks */
        P.owner = OWNER_IPC_NOLOCK;
        pcim_stats.ipc_lock_timeouts++;
    }
    w = ht_since(t0);
    if (waited && w > pcim_stats.ipc_wait_max)
        pcim_stats.ipc_wait_max = w;
    return 0;
}

void pcim_ipc_leave(int passed)
{
    if (passed) {
        uint32_t key = HWI_OFF();
        if (P.passing > 0)      /* blob_init (first shim call) may have zeroed it under a running hook */
            P.passing--;
        HWI_RESTORE(key);
    }
}

/* The two hooks dspload points the IPC's call sites at (blob header v2 +0x24 / +0x28). They must lie within
 * +-4 MiB of 0x81eed4c0 / 0x81eed580 (a B displacement): section .ipchook, placed by blob.cmd. Same
 * arguments and result as BMW's functions. */
#pragma CODE_SECTION(pcim_ipc_read, ".ipchook")
int pcim_ipc_read(uint32_t cnt, uint32_t pci_src, void *dsp_dst)
{
    int passed = pcim_ipc_enter(), r;
    r = MREAD(cnt, pci_src, dsp_dst);
    pcim_ipc_leave(passed);
    return r;
}

#pragma CODE_SECTION(pcim_ipc_write, ".ipchook")
int pcim_ipc_write(uint32_t cnt, const void *dsp_src, uint32_t pci_dst)
{
    int passed = pcim_ipc_enter(), r;
    r = MWRITE(cnt, dsp_src, pci_dst);
    pcim_ipc_leave(passed);
    return r;
}

int pcim_init(void)
{
    void *lock, *done, *jdone, *nap, *txn;
    uint32_t key;
    evt_fn cur;
    if (P.lock)
        return PCIM_OK;
    cur = EVT1_GET();
    if (!PCIM_HANDLER_OK(cur))
        return PCIM_E_INIT;
    done = SEM_CREATE(0);
    lock = SEM_CREATE(1);
    jdone = SEM_CREATE(0);
    nap = SEM_CREATE(0);
    txn = SEM_CREATE(1);
    if (!done || !jdone || !nap || !lock || !txn)
        return PCIM_E_INIT;
    key = HWI_OFF();
    P.saved = cur;
    P.owner = OWNER_NONE;
    EVT1_SET(pcim_masterok);
    P.done = done;
    P.jdone = jdone;
    P.nap = nap;
    P.txn = txn;
    P.lock = lock;      /* published last: from here on the hooks take the lock */
    HWI_RESTORE(key);
    return PCIM_OK;
}

int pcim_hooks_seen(void)
{
    return P.hook_seen;
}

static int arg_ok(const void *dsp, uint32_t bus, uint32_t n)
{
    return n != 0 && n <= PCIM_MAX_BYTES && !(n & 3u) && !((uintptr_t)dsp & 3u) && !(bus & 3u);
}

/* interrupts off, lock held: the master must be idle and no hook mid-pass; clear stale status bits */
static int master_ready(void)
{
    if (P.passing > 0 || (RD(PCI_REG_PCIMC) & PCI_MC_START_MASK))
        return 0;
    if (RD(PCI_REG_PCIIS) & PCI_IS_MASTEROK) {
        WR(PCI_REG_PCIIS, PCI_IS_MASTEROK);               /* write 1 to clear */
        pcim_stats.stale_ok++;
    }
    if (RD(PCI_REG_PCIIS) & (PCI_IS_PCIMASTER | PCI_IS_PCITARGET))
        WR(PCI_REG_PCIIS, RD(PCI_REG_PCIIS) & (PCI_IS_PCIMASTER | PCI_IS_PCITARGET));
    return 1;
}

/* lock held: start one synchronous transfer, PCIM_OK or PCIM_E_BUSY (nothing started, lock still held).
 * hwi_release: its MASTEROK handler frees the master (pcim_start); 0: the lock stays ours (pcim_sync_list) */
static int start_locked(int dir, void *dsp, uint32_t bus, uint32_t n, int hwi_release)
{
    uint32_t key;
    while (SEM_PEND(P.done, 0))
        ;                                                   /* no stale post (none can come: we hold the lock) */
    key = HWI_OFF();
    if (!master_ready()) {
        HWI_RESTORE(key);
        pcim_stats.busy++;
        return PCIM_E_BUSY;
    }
    P.owner = OWNER_SHIM;
    P.started = 1;
    P.overrun = 0;
    P.hwi_done = 0;
    P.hwi_release = hwi_release;
    HWI_RESTORE(key);
    /* BMW's own functions, as the IPC calls them: they program DSPMA/PCIMA/PCIMC, clear a stale MASTEROK,
     * enable it, START */
    if (dir)
        MWRITE(n, dsp, bus);
    else
        MREAD(n, bus, dsp);
    pcim_stats.xfers++;
    pcim_stats.bytes += n;
    return PCIM_OK;
}

/* the master goes on (a suspended job first), from task context */
static void release(void)
{
    uint32_t key = HWI_OFF();
    int f;
    f = master_release();
    HWI_RESTORE(key);
    posts(f);
}

int pcim_start(int dir, void *dsp, uint32_t bus, uint32_t n)
{
    uint32_t waited;
    int e;
    if (!P.lock)
        return PCIM_E_INIT;
    if (!arg_ok(dsp, bus, n))
        return PCIM_E_ARG;
    if (!txn_take())
        return PCIM_E_LOCK;
    if (!lock_take(LOCK_TICKS, &waited)) {
        SEM_POST(P.txn);
        return PCIM_E_LOCK;
    }
    if (waited)
        pcim_stats.lock_waits++;
    e = start_locked(dir, dsp, bus, n, 1);
    if (e) {
        release();
        SEM_POST(P.txn);
    }
    return e;
}

/* interrupts off: the MASTEROK handler ended and released our transfer? Then collect its result: 1 */
static int hwi_collect(int *err)
{
    if (!P.hwi_done)
        return 0;
    P.hwi_done = 0;
    P.overrun = 0;
    *err = P.hwi_err;
    return 1;
}

/* the transfer start_locked began has ended (or is flushed). *released (when not NULL) = 1: the MASTEROK
 * handler has freed the master already (hwi_release); else the lock stays held for the caller. */
static int finish_locked(int *released)
{
    int err = PCIM_OK;
    uint32_t is, key;
    if (released)
        *released = 0;
    if (!P.started)
        return PCIM_E_ARG;
    P.started = 0;
    if (SEM_PEND(P.done, WAIT_TICKS)) {
        key = HWI_OFF();
        if (hwi_collect(&err)) {
            HWI_RESTORE(key);
            if (released)
                *released = 1;
            return err;
        }
        HWI_RESTORE(key);
    } else {
        /* no completion interrupt yet (busy bus, or a MASTEROK served late by the one-event ISR): poll. If the
         * handler comes meanwhile and frees the master, the master is not ours any more: stop at once (the
         * next owner's transfer must not be polled, let alone flushed) */
        uint32_t t0 = HTIME();
        while (!P.hwi_done && (RD(PCI_REG_PCIMC) & PCI_MC_START_MASK) && ht_since(t0) < XFER_MAX_MS * HT_PER_MS)
            ;
        key = HWI_OFF();
        if (hwi_collect(&err)) {
            P.hwi_release = 0;
            HWI_RESTORE(key);
            while (SEM_PEND(P.done, 0))
                ;
            if (released)
                *released = 1;
            return err;
        }
        P.hwi_release = 0;              /* from here on the handler must not free it: we decide below */
        if (RD(PCI_REG_PCIMC) & PCI_MC_START_MASK) {
            WR(PCI_REG_PCIMC, RD(PCI_REG_PCIMC) & ~PCI_MC_START_MASK);   /* START = 0: flush */
            pcim_stats.timeouts++;
            err = PCIM_E_TIMEOUT;
        }
        if (P.owner == OWNER_SHIM) {
            /* ours and not yet seen by the ISR: take it here, so it can never reach BMW's handler */
            if (RD(PCI_REG_PCIIS) & PCI_IS_MASTEROK)
                WR(PCI_REG_PCIIS, PCI_IS_MASTEROK);
            P.owner = OWNER_NONE;
            if (!err)
                pcim_stats.lost_ok++;
        }
        HWI_RESTORE(key);
        while (SEM_PEND(P.done, 0))
            ;
    }
    is = RD(PCI_REG_PCIIS) & (PCI_IS_PCIMASTER | PCI_IS_PCITARGET);
    if (is) {
        WR(PCI_REG_PCIIS, is);
        pcim_stats.aborts++;
        if (!err)
            err = PCIM_E_ABORT;
    }
    if (P.overrun && !err)
        err = PCIM_E_BUSY;      /* our transfer was flushed by the IPC's (see pcim_ipc_enter) */
    P.overrun = 0;
    return err;
}

int pcim_wait(void)
{
    int err, released;
    if (!P.started)
        return PCIM_E_ARG;
    err = finish_locked(&released);
    if (!released)
        release();              /* a job suspended for this transfer goes on */
    SEM_POST(P.txn);            /* the result is ours and collected: the next task's transfer may start */
    return err;
}

int pcim_sync_list(const pcim_seg_t *segs, uint32_t n, pcim_fill_fn fill, void *ctx)
{
    uint32_t i, waited, t0;
    int e = PCIM_OK;
    if (!P.lock)
        return PCIM_E_INIT;
    if (!segs || n == 0)
        return PCIM_E_ARG;
    for (i = 0; i < n; i++)
        if (!arg_ok(segs[i].dsp, segs[i].bus, segs[i].n))
            return PCIM_E_ARG;
    t0 = HTIME();
    if (!txn_take())
        return PCIM_E_LOCK;
    if (!lock_take(LOCK_TICKS, &waited)) {
        SEM_POST(P.txn);
        return PCIM_E_LOCK;
    }
    if (waited)
        pcim_stats.lock_waits++;
    if (fill)
        fill(ctx, ht_since(t0));
    for (i = 0; i < n && !e; i++) {
        e = start_locked(1, (void *)(uintptr_t)segs[i].dsp, segs[i].bus, segs[i].n, 0);
        if (!e)
            e = finish_locked(0);
    }
    release();
    SEM_POST(P.txn);
    return e;
}

int pcim_job_start(const pcim_seg_t *segs, uint32_t n)
{
    uint32_t key, i, waited;
    int f;
    if (!P.lock)
        return PCIM_E_INIT;
    if (J.state != J_IDLE || !segs || n == 0)
        return PCIM_E_ARG;
    for (i = 0; i < n; i++)
        if (!arg_ok(segs[i].dsp, segs[i].bus, segs[i].n))
            return PCIM_E_ARG;
    if (!lock_take(LOCK_TICKS, &waited))
        return PCIM_E_LOCK;
    if (waited)
        pcim_stats.lock_waits++;
    while (SEM_PEND(P.jdone, 0))
        ;
    key = HWI_OFF();
    if (!master_ready()) {
        f = master_release();
        HWI_RESTORE(key);
        posts(f);
        pcim_stats.busy++;
        return PCIM_E_BUSY;
    }
    J.seg = segs;
    J.n = n;
    J.i = 0;
    J.cancel = 0;
    J.err = PCIM_OK;
    J.yields = 0;
    J.t0 = HTIME();
    pcim_stats.jobs++;
    seg_go();
    HWI_RESTORE(key);
    return PCIM_OK;
}

int pcim_job_poll(void)
{
    job_kick();
    return J.state == J_IDLE ? PCIM_JOB_IDLE : J.state == J_END ? PCIM_JOB_ENDED : PCIM_JOB_RUNNING;
}

int pcim_job_wait(uint32_t ms)
{
    uint32_t t0 = HTIME();
    int st;
    for (;;) {
        st = pcim_job_poll();
        if (st != PCIM_JOB_RUNNING || ht_since(t0) >= ms * HT_PER_MS)
            return st;
        SEM_PEND(P.jdone, 1);
    }
}

void pcim_job_cancel(void)
{
    J.cancel = 1;
}

int pcim_job_end(pcim_job_result_t *r)
{
    if (J.state != J_END)
        return PCIM_E_ARG;
    r->err = J.err;
    r->done = J.i < J.n ? J.i : J.n;
    r->ticks = J.t_end - J.t0 >= 0x80000000u ? 0u : J.t_end - J.t0;   /* htime may step back (ht_since) */
    r->yields = J.yields;
    J.state = J_IDLE;
    return PCIM_OK;
}

void pcim_sleep(uint32_t ms)
{
    if (P.nap)
        SEM_PEND(P.nap, ms);
}

#else /* PC: fake PCI target ------------------------------------------------------------------------- */

#define NREG 8
static struct { uint32_t bus, n; uint8_t *mem; } regs[NREG];
static int nregs, started, pend_err;
static uint32_t fail_k;
static int fail_err;
static struct {
    const pcim_seg_t *seg;
    uint32_t n, i, yields;
    int state, cancel, err;
} FJ;
static uint32_t sleep_rate = 2, n_jobs;
void (*pcim_host_on_sleep)(void);
void (*pcim_host_on_xfer)(void);

void pcim_host_reset(void)
{
    nregs = 0;
    started = 0;
    fail_k = 0;
    memset(&FJ, 0, sizeof(FJ));
    memset(&pcim_stats, 0, sizeof(pcim_stats));
}

int pcim_host_region(uint32_t bus, void *mem, uint32_t n)
{
    if (nregs >= NREG)
        return -1;
    regs[nregs].bus = bus;
    regs[nregs].n = n;
    regs[nregs].mem = (uint8_t *)mem;
    nregs++;
    return 0;
}

void pcim_host_fail(uint32_t k, int err)
{
    fail_k = k;
    fail_err = err;
}

int pcim_init(void) { return PCIM_OK; }
int pcim_hooks_seen(void) { return 1; }

/* one transfer on the fake bus: PCIM_OK or the error it ends with */
static int bus_xfer(int dir, void *dsp, uint32_t bus, uint32_t n)
{
    int i;
    pcim_stats.xfers++;
    pcim_stats.bytes += n;
    if (fail_k && --fail_k == 0)
        return fail_err;
    for (i = 0; i < nregs; i++)
        if (bus >= regs[i].bus && n <= regs[i].n && bus - regs[i].bus <= regs[i].n - n) {
            uint8_t *m = regs[i].mem + (bus - regs[i].bus);
            if (dir)
                memcpy(m, dsp, n);
            else
                memcpy(dsp, m, n);
            return PCIM_OK;
        }
    return PCIM_E_ABORT;            /* nobody claims the address: master abort */
}

int pcim_start(int dir, void *dsp, uint32_t bus, uint32_t n)
{
    if (started)
        return PCIM_E_BUSY;
    if (n == 0 || n > PCIM_MAX_BYTES || (n & 3u) || ((uintptr_t)dsp & 3u) || (bus & 3u))
        return PCIM_E_ARG;
    started = 1;
    pend_err = bus_xfer(dir, dsp, bus, n);
    return PCIM_OK;
}

int pcim_wait(void)
{
    if (!started)
        return PCIM_E_ARG;
    started = 0;
    if (pend_err == PCIM_E_ABORT)
        pcim_stats.aborts++;
    if (pend_err == PCIM_E_TIMEOUT)
        pcim_stats.timeouts++;
    return pend_err;
}

int pcim_sync_list(const pcim_seg_t *segs, uint32_t n, pcim_fill_fn fill, void *ctx)
{
    uint32_t i;
    int e = PCIM_OK;
    if (!segs || n == 0)
        return PCIM_E_ARG;
    for (i = 0; i < n; i++)
        if (segs[i].n == 0 || segs[i].n > PCIM_MAX_BYTES || (segs[i].n & 3u) || ((uintptr_t)segs[i].dsp & 3u) ||
            (segs[i].bus & 3u))
            return PCIM_E_ARG;
    if (fill)
        fill(ctx, 0);
    for (i = 0; i < n && !e; i++) {
        e = bus_xfer(1, (void *)(uintptr_t)segs[i].dsp, segs[i].bus, segs[i].n);
        if (pcim_host_on_xfer)
            pcim_host_on_xfer();
    }
    if (e == PCIM_E_ABORT)
        pcim_stats.aborts++;
    return e;
}

int pcim_job_start(const pcim_seg_t *segs, uint32_t n)
{
    uint32_t i;
    if (FJ.state != PCIM_JOB_IDLE || !segs || n == 0)
        return PCIM_E_ARG;
    for (i = 0; i < n; i++)
        if (segs[i].n == 0 || segs[i].n > PCIM_MAX_BYTES || (segs[i].n & 3u) || ((uintptr_t)segs[i].dsp & 3u) ||
            (segs[i].bus & 3u))
            return PCIM_E_ARG;
    FJ.seg = segs;
    FJ.n = n;
    FJ.i = 0;
    FJ.cancel = 0;
    FJ.err = PCIM_OK;
    FJ.state = PCIM_JOB_RUNNING;
    pcim_stats.jobs++;
    n_jobs++;
    return PCIM_OK;
}

uint32_t pcim_host_job_step(uint32_t n)
{
    uint32_t k = 0;
    while (k < n && FJ.state == PCIM_JOB_RUNNING) {
        const pcim_seg_t *s;
        int e;
        if (FJ.cancel) {
            FJ.err = PCIM_E_CANCELLED;
            FJ.state = PCIM_JOB_ENDED;
            break;
        }
        s = FJ.seg + FJ.i;
        e = bus_xfer(1, (void *)(uintptr_t)s->dsp, s->bus, s->n);
        pcim_stats.job_segs++;
        k++;
        if (e) {
            if (e == PCIM_E_ABORT)
                pcim_stats.aborts++;
            FJ.err = e;
            FJ.state = PCIM_JOB_ENDED;
            break;
        }
        if (++FJ.i == FJ.n)
            FJ.state = PCIM_JOB_ENDED;
    }
    return k;
}

void pcim_host_sleep_rate(uint32_t segs_per_ms) { sleep_rate = segs_per_ms; }
const pcim_seg_t *pcim_host_job_segs(uint32_t *n) { *n = FJ.n; return FJ.seg; }
uint32_t pcim_host_jobs(void) { return n_jobs; }

int pcim_job_poll(void) { return FJ.state; }

void pcim_sleep(uint32_t ms)
{
    while (ms--) {
        pcim_host_job_step(sleep_rate);
        if (pcim_host_on_sleep)
            pcim_host_on_sleep();
    }
}

int pcim_job_wait(uint32_t ms)
{
    uint32_t i;
    for (i = 0; i < ms && FJ.state == PCIM_JOB_RUNNING; i++)
        pcim_sleep(1);
    return FJ.state;
}

void pcim_job_cancel(void) { FJ.cancel = 1; }

int pcim_job_end(pcim_job_result_t *r)
{
    if (FJ.state != PCIM_JOB_ENDED)
        return PCIM_E_ARG;
    r->err = FJ.err;
    r->done = FJ.i;
    r->ticks = FJ.i * 1000u;        /* 16 us per segment: only for the logs */
    r->yields = FJ.yields;
    FJ.state = PCIM_JOB_IDLE;
    return PCIM_OK;
}

#endif

int pcim_xfer(int dir, void *dsp, uint32_t bus, uint32_t n)
{
    int e = pcim_start(dir, dsp, bus, n);
    return e ? e : pcim_wait();
}
