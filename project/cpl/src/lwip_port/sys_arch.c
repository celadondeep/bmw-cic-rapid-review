/*
 * lwIP's OS layer on POSIX threads, for Linux and QNX 6.3.2 (gcc 3.3.5,
 * -std=gnu99). Semaphores and mailboxes are a mutex plus condition
 * variables; SYS_ARCH_PROTECT is one recursive lock made by hand (no
 * PTHREAD_MUTEX_RECURSIVE needed); time is CLOCK_MONOTONIC.
 *
 * A condition variable is signalled only when a thread waits on it (the waiters are counted under the same
 * mutex). On QNX 6.3 pthread_cond_signal is a kernel call every time (SyncCondvarSignal, even with no waiter),
 * and AirPlay never waits on a socket's mailbox (ap_net_lwip.c polls, then reads with MSG_DONTWAIT), so skipping
 * unwaited signals avoids a kernel call on every frame handed to or read from a socket.
 *
 * Written for this project (not the contrib unix port).
 */
#include <errno.h>
#include <pthread.h>
#ifdef __QNXNTO__
#include <sched.h>
#endif
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "lwip/opt.h"
#include "lwip/sys.h"

#include "cp_log.h"

#define TAG "lwip"

/* Condition variable signals made and left out (no waiter), for src/net/cp_net.c's timing line. Not locked: a
 * count lost to two threads at once only makes the line a little low. */
volatile unsigned long cp_lwip_signals, cp_lwip_signals_skipped;

static void signal_if(pthread_cond_t *c, int waiters)
{
    if (waiters) {
        cp_lwip_signals++;
        pthread_cond_signal(c);
    } else {
        cp_lwip_signals_skipped++;
    }
}

/* ---------------- time ---------------- */

static uint64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

u32_t sys_now(void)
{
    return (u32_t)mono_ms();
}

/* Condition variables wait on CLOCK_MONOTONIC where the system lets us
 * choose (Linux); elsewhere on CLOCK_REALTIME, the POSIX default. */
#if defined(__linux__)
#define WAIT_CLOCK CLOCK_MONOTONIC
#else
#define WAIT_CLOCK CLOCK_REALTIME
#endif

static void cond_init(pthread_cond_t *c)
{
    pthread_condattr_t a;
    pthread_condattr_init(&a);
#if defined(__linux__)
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
#endif
    pthread_cond_init(c, &a);
    pthread_condattr_destroy(&a);
}

static void deadline_in(struct timespec *ts, u32_t ms)
{
    clock_gettime(WAIT_CLOCK, ts);
    ts->tv_sec += ms / 1000;
    ts->tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec++;
        ts->tv_nsec -= 1000000000L;
    }
}

/* ---------------- diagnostics, random ---------------- */

void cp_lwip_diag(const char *fmt, ...)
{
    char line[256];
    va_list ap;
    size_t n;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    n = strlen(line);
    while (n && (line[n - 1] == '\n' || line[n - 1] == '\r'))
        line[--n] = '\0';
    cp_log(CP_LOG_DEBUG, TAG, "%s", line);
}

/* An lwIP assertion is a bug in lwIP's use or configuration. On the host it
 * stops the process so it is seen; on the CIC lwIP runs inside HmiMain, so
 * it is logged and lwIP carries on. */
void cp_lwip_assert(const char *msg, const char *file, int line)
{
    cp_log(CP_LOG_ERROR, TAG, "assertion \"%s\" failed at %s:%d", msg, file, line);
#ifndef __QNX__
    abort();
#endif
}

static pthread_mutex_t rand_lock = PTHREAD_MUTEX_INITIALIZER;
static uint32_t rand_state;

unsigned int cp_lwip_rand(void)
{
    uint32_t x;
    pthread_mutex_lock(&rand_lock);
    if (!rand_state) {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        rand_state = (uint32_t)ts.tv_nsec ^ ((uint32_t)ts.tv_sec << 7) ^ (uint32_t)mono_ms() ^
                     (uint32_t)(uintptr_t)&ts;
        if (!rand_state)
            rand_state = 0x2545f491u;
    }
    x = rand_state; /* xorshift32 */
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rand_state = x;
    pthread_mutex_unlock(&rand_lock);
    return x;
}

/* ---------------- SYS_ARCH_PROTECT ---------------- */

static pthread_mutex_t protect_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_t protect_owner;
static int protect_depth;

sys_prot_t sys_arch_protect(void)
{
    pthread_t self = pthread_self();
    /* protect_depth is only non-zero while protect_owner is valid, and only
     * the owner reads its own id there, so this test needs no lock. */
    if (protect_depth > 0 && pthread_equal(protect_owner, self)) {
        protect_depth++;
        return 0;
    }
    pthread_mutex_lock(&protect_lock);
    protect_owner = self;
    protect_depth = 1;
    return 0;
}

void sys_arch_unprotect(sys_prot_t pval)
{
    (void)pval;
    if (--protect_depth == 0)
        pthread_mutex_unlock(&protect_lock);
}

/* ---------------- semaphores ---------------- */

struct sys_sem {
    pthread_mutex_t lock;
    pthread_cond_t cond;
    unsigned count;
    int waiters;        /* threads in sys_arch_sem_wait's wait (lock held to read or change) */
};

static struct sys_sem *sem_make(u8_t count)
{
    struct sys_sem *s = calloc(1, sizeof(*s));
    if (!s)
        return NULL;
    pthread_mutex_init(&s->lock, NULL);
    cond_init(&s->cond);
    s->count = count;
    return s;
}

static void sem_destroy(struct sys_sem *s)
{
    pthread_cond_destroy(&s->cond);
    pthread_mutex_destroy(&s->lock);
    free(s);
}

err_t sys_sem_new(sys_sem_t *sem, u8_t count)
{
    *sem = sem_make(count);
    return *sem ? ERR_OK : ERR_MEM;
}

void sys_sem_signal(sys_sem_t *sem)
{
    struct sys_sem *s = *sem;
    pthread_mutex_lock(&s->lock);
    s->count++;
    signal_if(&s->cond, s->waiters);
    pthread_mutex_unlock(&s->lock);
}

/* timeout 0: forever. Returns the milliseconds waited or SYS_ARCH_TIMEOUT. */
u32_t sys_arch_sem_wait(sys_sem_t *sem, u32_t timeout)
{
    struct sys_sem *s = *sem;
    uint64_t start = mono_ms();
    struct timespec until;
    if (timeout)
        deadline_in(&until, timeout);
    pthread_mutex_lock(&s->lock);
    while (s->count == 0) {
        int rc = 0;
        s->waiters++;
        if (!timeout)
            pthread_cond_wait(&s->cond, &s->lock);
        else
            rc = pthread_cond_timedwait(&s->cond, &s->lock, &until);
        s->waiters--;
        if (rc == ETIMEDOUT && s->count == 0) {
            pthread_mutex_unlock(&s->lock);
            return SYS_ARCH_TIMEOUT;
        }
    }
    s->count--;
    pthread_mutex_unlock(&s->lock);
    return (u32_t)(mono_ms() - start);
}

void sys_sem_free(sys_sem_t *sem)
{
    if (sem && *sem) {
        sem_destroy(*sem);
        *sem = NULL;
    }
}

/* ---------------- mutexes ---------------- */

struct sys_mutex {
    pthread_mutex_t m;
};

err_t sys_mutex_new(sys_mutex_t *mutex)
{
    struct sys_mutex *m = calloc(1, sizeof(*m));
    if (!m)
        return ERR_MEM;
    pthread_mutex_init(&m->m, NULL);
    *mutex = m;
    return ERR_OK;
}

void sys_mutex_lock(sys_mutex_t *mutex)
{
    pthread_mutex_lock(&(*mutex)->m);
}

void sys_mutex_unlock(sys_mutex_t *mutex)
{
    pthread_mutex_unlock(&(*mutex)->m);
}

void sys_mutex_free(sys_mutex_t *mutex)
{
    if (mutex && *mutex) {
        pthread_mutex_destroy(&(*mutex)->m);
        free(*mutex);
        *mutex = NULL;
    }
}

/* ---------------- mailboxes ---------------- */

struct sys_mbox {
    pthread_mutex_t lock;
    pthread_cond_t not_empty, not_full;
    void **slot;
    int size, head, count;
    int getters, putters;   /* threads waiting for a message / for room (lock held to read or change) */
};

err_t sys_mbox_new(sys_mbox_t *mbox, int size)
{
    struct sys_mbox *b = calloc(1, sizeof(*b));
    if (size <= 0)
        size = 32;
    if (!b || !(b->slot = calloc((size_t)size, sizeof(void *)))) {
        free(b);
        return ERR_MEM;
    }
    pthread_mutex_init(&b->lock, NULL);
    cond_init(&b->not_empty);
    cond_init(&b->not_full);
    b->size = size;
    *mbox = b;
    return ERR_OK;
}

static void put(struct sys_mbox *b, void *msg)
{
    b->slot[(b->head + b->count) % b->size] = msg;
    b->count++;
    signal_if(&b->not_empty, b->getters);
}

void sys_mbox_post(sys_mbox_t *mbox, void *msg)
{
    struct sys_mbox *b = *mbox;
    pthread_mutex_lock(&b->lock);
    while (b->count == b->size) {
        b->putters++;
        pthread_cond_wait(&b->not_full, &b->lock);
        b->putters--;
    }
    put(b, msg);
    pthread_mutex_unlock(&b->lock);
}

err_t sys_mbox_trypost(sys_mbox_t *mbox, void *msg)
{
    struct sys_mbox *b = *mbox;
    err_t rc = ERR_MEM;
    pthread_mutex_lock(&b->lock);
    if (b->count < b->size) {
        put(b, msg);
        rc = ERR_OK;
    }
    pthread_mutex_unlock(&b->lock);
    return rc;
}

err_t sys_mbox_trypost_fromisr(sys_mbox_t *mbox, void *msg)
{
    return sys_mbox_trypost(mbox, msg);
}

static void *take(struct sys_mbox *b)
{
    void *msg = b->slot[b->head];
    b->head = (b->head + 1) % b->size;
    b->count--;
    signal_if(&b->not_full, b->putters);
    return msg;
}

u32_t sys_arch_mbox_fetch(sys_mbox_t *mbox, void **msg, u32_t timeout)
{
    struct sys_mbox *b = *mbox;
    uint64_t start = mono_ms();
    struct timespec until;
    void *m;
    if (timeout)
        deadline_in(&until, timeout);
    pthread_mutex_lock(&b->lock);
    while (b->count == 0) {
        int rc = 0;
        b->getters++;
        if (!timeout)
            pthread_cond_wait(&b->not_empty, &b->lock);
        else
            rc = pthread_cond_timedwait(&b->not_empty, &b->lock, &until);
        b->getters--;
        if (rc == ETIMEDOUT && b->count == 0) {
            pthread_mutex_unlock(&b->lock);
            if (msg)
                *msg = NULL;
            return SYS_ARCH_TIMEOUT;
        }
    }
    m = take(b);
    pthread_mutex_unlock(&b->lock);
    if (msg)
        *msg = m;
    return (u32_t)(mono_ms() - start);
}

u32_t sys_arch_mbox_tryfetch(sys_mbox_t *mbox, void **msg)
{
    struct sys_mbox *b = *mbox;
    void *m;
    pthread_mutex_lock(&b->lock);
    if (b->count == 0) {
        pthread_mutex_unlock(&b->lock);
        return SYS_MBOX_EMPTY;
    }
    m = take(b);
    pthread_mutex_unlock(&b->lock);
    if (msg)
        *msg = m;
    return 0;
}

void sys_mbox_free(sys_mbox_t *mbox)
{
    struct sys_mbox *b;
    if (!mbox || !*mbox)
        return;
    b = *mbox;
    if (b->count)
        cp_log(CP_LOG_WARN, TAG, "mailbox freed with %d messages in it", b->count);
    pthread_cond_destroy(&b->not_empty);
    pthread_cond_destroy(&b->not_full);
    pthread_mutex_destroy(&b->lock);
    free(b->slot);
    free(b);
    *mbox = NULL;
}

/* ---------------- threads ---------------- */

struct thread_start {
    lwip_thread_fn fn;
    void *arg;
    const char *name;
    int prio;
};

static void *thread_main(void *p)
{
    struct thread_start start = *(struct thread_start *)p;
    free(p);
#ifdef __QNXNTO__
    if (start.prio > 0) {
        struct sched_param sp;
        int policy = -1, was, rc;
        memset(&sp, 0, sizeof(sp));
        pthread_getschedparam(pthread_self(), &policy, &sp);
        was = sp.sched_priority;
        if (was < start.prio) {
            sp.sched_priority = start.prio;
            rc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
            pthread_getschedparam(pthread_self(), &policy, &sp);
            if (rc)
                cp_log(CP_LOG_WARN, TAG, "%s priority %d refused (rc %d): stays at %d (policy %d)",
                       start.name ? start.name : "lwip", start.prio, rc, sp.sched_priority, policy);
            else
                cp_log(CP_LOG_INFO, TAG, "%s priority %d -> %d (policy %d)",
                       start.name ? start.name : "lwip", was, sp.sched_priority, policy);
        }
    }
#endif
    start.fn(start.arg);
    return NULL;
}

/* lwIP's own threads (tcpip) take no signals: the host process and HmiMain
 * on the CIC keep theirs where they expect them. */
sys_thread_t sys_thread_new(const char *name, lwip_thread_fn thread, void *arg, int stacksize,
                            int prio)
{
    pthread_t t;
    pthread_attr_t attr;
    sigset_t all, old;
    struct thread_start *start = malloc(sizeof(*start));
    int rc;
    if (!start)
        return NULL;
    start->fn = thread;
    start->arg = arg;
    start->name = name;
    start->prio = prio;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    if (stacksize > 0)
        pthread_attr_setstacksize(&attr, (size_t)stacksize);
    sigfillset(&all);
    pthread_sigmask(SIG_SETMASK, &all, &old);
    rc = pthread_create(&t, &attr, thread_main, start);
    pthread_sigmask(SIG_SETMASK, &old, NULL);
    pthread_attr_destroy(&attr);
    if (rc != 0) {
        cp_log(CP_LOG_ERROR, TAG, "cannot start thread %s: %s", name ? name : "?", strerror(rc));
        free(start);
        return NULL;
    }
    /* Never joined; lwIP only checks the value against NULL. */
    return (sys_thread_t)(uintptr_t)1;
}

/* ---------------- per-thread netconn semaphore ---------------- */

static pthread_key_t sem_key;
static pthread_once_t sem_once = PTHREAD_ONCE_INIT;

static void sem_key_free(void *p)
{
    sys_sem_t *sem = p;
    sys_sem_free(sem);
    free(sem);
}

static void sem_key_make(void)
{
    pthread_key_create(&sem_key, sem_key_free);
}

void sys_arch_netconn_sem_alloc(void)
{
    sys_sem_t *sem;
    pthread_once(&sem_once, sem_key_make);
    if (pthread_getspecific(sem_key))
        return;
    sem = malloc(sizeof(*sem));
    if (!sem)
        return;
    if (sys_sem_new(sem, 0) != ERR_OK) {
        free(sem);
        return;
    }
    pthread_setspecific(sem_key, sem);
}

/* Threads lwIP did not start (all of AirPlay's) get theirs on first use. */
sys_sem_t *sys_arch_netconn_sem_get(void)
{
    sys_sem_t *sem;
    pthread_once(&sem_once, sem_key_make);
    sem = pthread_getspecific(sem_key);
    if (!sem) {
        sys_arch_netconn_sem_alloc();
        sem = pthread_getspecific(sem_key);
    }
    return sem;
}

void sys_arch_netconn_sem_free(void)
{
    sys_sem_t *sem;
    pthread_once(&sem_once, sem_key_make);
    sem = pthread_getspecific(sem_key);
    if (sem) {
        pthread_setspecific(sem_key, NULL);
        sem_key_free(sem);
    }
}

void sys_init(void)
{
    pthread_once(&sem_once, sem_key_make);
}
