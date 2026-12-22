/* file_writer.h. The thread polls every 20 ms (no signal per line: a wake-up per log line would
 * cost more than the line). One producer lock, held only for the copy. */
#include "file_writer.h"

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

#define POLL_NS 20000000L
#define CHUNK 16384u

struct cp_fw {
    int fd;
    pthread_t thread;
    pthread_mutex_t lock;          /* head, stats */
    char *buf;
    size_t cap;
    volatile size_t head, tail;    /* bytes put / written, both only grow */
    volatile int quit;
    struct cp_fw_stats st;
};

static unsigned long long now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (unsigned long long)t.tv_sec * 1000000u + (unsigned long long)t.tv_nsec / 1000u;
}

/* Writer thread only. */
static void drain(struct cp_fw *w)
{
    for (;;) {
        size_t n, o, done = 0;
        int err = 0;
        unsigned long long t0;
        pthread_mutex_lock(&w->lock);
        n = w->head - w->tail;
        pthread_mutex_unlock(&w->lock);
        if (!n)
            return;
        o = w->tail % w->cap;
        if (n > w->cap - o)
            n = w->cap - o;
        if (n > CHUNK)
            n = CHUNK;
        t0 = now_us();
        while (done < n && !w->st.err) {
            ssize_t k = write(w->fd, w->buf + o + done, n - done);
            if (k > 0)
                done += (size_t)k;
            else if (k == 0 || errno != EINTR) {
                err = k ? errno : ENOSPC;
                break;
            }
        }
        t0 = now_us() - t0;
        pthread_mutex_lock(&w->lock);
        if (t0 > w->st.write_max_us)
            w->st.write_max_us = (unsigned)t0;
        if (err)
            w->st.err = err;       /* from here on everything is thrown away */
        w->tail += n;
        pthread_mutex_unlock(&w->lock);
    }
}

static void *writer_main(void *arg)
{
    struct cp_fw *w = arg;
    struct timespec t = {0, POLL_NS};
    while (!w->quit) {
        drain(w);
        nanosleep(&t, NULL);
    }
    drain(w);
    return NULL;
}

struct cp_fw *cp_fw_open(int fd, size_t cap, int prio)
{
    struct cp_fw *w = calloc(1, sizeof(*w));
    pthread_attr_t a;
    struct sched_param sp;
    int rc = -1;
    if (!w || fd < 0 || !cap || !(w->buf = malloc(cap))) {
        free(w);
        return NULL;
    }
    w->fd = fd;
    w->cap = cap;
    pthread_mutex_init(&w->lock, NULL);
    if (prio > 0) {
        memset(&sp, 0, sizeof(sp));
        sp.sched_priority = prio;
        pthread_attr_init(&a);
        pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&a, SCHED_RR);
        pthread_attr_setschedparam(&a, &sp);
        rc = pthread_create(&w->thread, &a, writer_main, w);
        pthread_attr_destroy(&a);
    }
    if (rc)
        rc = pthread_create(&w->thread, NULL, writer_main, w);
    if (rc) {
        pthread_mutex_destroy(&w->lock);
        free(w->buf);
        free(w);
        return NULL;
    }
    return w;
}

int cp_fw_put(struct cp_fw *w, const struct iovec *iov, int k)
{
    size_t total = 0, at;
    int i, rc = -1;
    for (i = 0; i < k; i++)
        total += iov[i].iov_len;
    pthread_mutex_lock(&w->lock);
    if (w->st.err)
        ;
    else if (total > w->cap - (w->head - w->tail)) {
        w->st.refused++;
    } else {
        at = w->head;
        for (i = 0; i < k; i++) {
            const char *p = iov[i].iov_base;
            size_t o = at % w->cap, n = iov[i].iov_len, m = w->cap - o < n ? w->cap - o : n;
            memcpy(w->buf + o, p, m);
            memcpy(w->buf, p + m, n - m);
            at += n;
        }
        w->head = at;
        if (w->head - w->tail > w->st.fill_max)
            w->st.fill_max = w->head - w->tail;
        rc = 0;
    }
    pthread_mutex_unlock(&w->lock);
    return rc;
}

void cp_fw_flush(struct cp_fw *w)
{
    struct timespec t = {0, 1000000L};
    size_t until;
    pthread_mutex_lock(&w->lock);
    until = w->head;
    pthread_mutex_unlock(&w->lock);
    for (;;) {
        int done;
        pthread_mutex_lock(&w->lock);
        done = w->tail >= until;
        pthread_mutex_unlock(&w->lock);
        if (done)
            return;
        nanosleep(&t, NULL);
    }
}

int cp_fw_is_file(struct cp_fw *w, const char *path)
{
    struct stat a, b;
    return w && fstat(w->fd, &a) == 0 && stat(path, &b) == 0 && a.st_dev == b.st_dev && a.st_ino == b.st_ino;
}

void cp_fw_close(struct cp_fw *w)
{
    if (!w)
        return;
    w->quit = 1;
    pthread_join(w->thread, NULL);
    close(w->fd);
    pthread_mutex_destroy(&w->lock);
    free(w->buf);
    free(w);
}

void cp_fw_get_stats(struct cp_fw *w, struct cp_fw_stats *s, int reset)
{
    pthread_mutex_lock(&w->lock);
    *s = w->st;
    if (reset) {
        w->st.refused = 0;
        w->st.write_max_us = 0;
        w->st.fill_max = 0;
    }
    pthread_mutex_unlock(&w->lock);
}
