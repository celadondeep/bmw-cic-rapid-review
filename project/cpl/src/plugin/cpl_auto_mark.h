/* The marker of an automatic start (CPL_AUTO_MARK), written by libcicplay (cpl_hmi.cpp) and judged at the next CIC start
 * by the shim (CPPlugin.cpp). It holds which HmiMain.core was there when the start began. Every HmiMain crash writes a
 * new HmiMain.core (older ones are renamed), so another one at the next CIC start means HmiMain crashed since. Told by
 * inode, size and time together, not by comparing times: the CIC's clock may not be set yet.
 * Included after open, read, write, fsync and close are declared. */
#ifndef CPL_AUTO_MARK_H
#define CPL_AUTO_MARK_H

#if defined(__QNX__) || defined(__SH__) || defined(CPL_HMI_HOST_TEST)
/* QNX 6.3's struct stat (32-bit offsets, little endian) as words: st_ino 0, st_size 2, st_mtime 8; 128 bytes hold it. */
extern "C" int stat(const char*, void*);
static void auto_core_id(unsigned* id) {
    unsigned st[32];
    id[0] = id[1] = id[2] = 0;   /* no core: all 0 */
    if (stat(CPL_HMI_CORE, st) == 0) { id[0] = st[0]; id[1] = st[2]; id[2] = st[8]; }
}
#else
static void auto_core_id(unsigned* id) { id[0] = id[1] = id[2] = 0; }   /* the host link check: no HmiMain there */
#endif

/* 1: the marker is on the HDD. */
static inline int auto_mark_write() {
    unsigned id[3];
    auto_core_id(id);
    int f = open(CPL_AUTO_MARK, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (f < 0) return 0;
    int ok = write(f, id, sizeof id) == (int)sizeof id;
    if (ok) fsync(f);
    close(f);
    return ok;
}
/* 1: HmiMain.core is not the one the marker names. 0 also for a marker that names none (an older version's). */
static inline int auto_mark_core_new() {
    unsigned was[3], now[3];
    int f = open(CPL_AUTO_MARK, 0 /* O_RDONLY */);
    if (f < 0) return 0;
    int n = read(f, was, sizeof was);
    close(f);
    if (n != (int)sizeof was) return 0;
    auto_core_id(now);
    return now[2] != 0 && (now[0] != was[0] || now[1] != was[1] || now[2] != was[2]);
}
#endif
