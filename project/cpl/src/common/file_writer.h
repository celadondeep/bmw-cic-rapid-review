/* A file written by a thread of its own: cp_fw_put copies the bytes into a buffer and returns, so
 * the caller never waits for the file system. On the CIC, periodic HDD writes can stall for
 * tens to hundreds of milliseconds; offloading log and stream-dump writes keeps receive threads
 * and media locks from blocking on disk I/O. */
#ifndef CP_FILE_WRITER_H
#define CP_FILE_WRITER_H

#include <stddef.h>

struct iovec;
struct cp_fw;

/* Takes over fd (closed by cp_fw_close; not if it fails). cap: buffer bytes. prio: the writer
 * thread's priority, 0 or refused = the caller's. NULL if there is no memory or no thread. */
struct cp_fw *cp_fw_open(int fd, size_t cap, int prio);
/* All of the k pieces or nothing. 0, or -1: no room now (counted), or a write failed (*err of
 * cp_fw_stats). Any thread. */
int cp_fw_put(struct cp_fw *w, const struct iovec *iov, int k);
/* Waits until everything put so far is written (or a write failed). */
void cp_fw_flush(struct cp_fw *w);
/* 1 if path is the file w writes to; 0 if path is gone or another file (the install stick moves the logs away: what
 * is written after that goes into a file without a name). */
int cp_fw_is_file(struct cp_fw *w, const char *path);
/* Writes what is left, ends the thread, closes the file. NULL is allowed. */
void cp_fw_close(struct cp_fw *w);
struct cp_fw_stats {
    unsigned long refused;         /* cp_fw_put calls without room */
    unsigned write_max_us;         /* longest write() */
    size_t fill_max;               /* most bytes waiting */
    int err;                       /* errno of the write that failed, 0 = none */
};
/* Since the last call with reset set. */
void cp_fw_get_stats(struct cp_fw *w, struct cp_fw_stats *s, int reset);

#endif
