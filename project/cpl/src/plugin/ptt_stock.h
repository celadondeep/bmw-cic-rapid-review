#ifndef PTT_STOCK_H
#define PTT_STOCK_H
/* HmiMain's own voice-key handler (CPxyControlElementsMFL::CPTTButton1, vtable entry 8), remembered across boots in
 * CPL_PTT_STOCK for when a CarPlay session finds another plugin's hook in the entry (AAPlugin hooks the voice key at
 * its first Connect, autoconnect ~10 s after boot, which is before any CarPlay session of that boot).
 * File: 4 words, magic, the vtable's address, an FNV-1a of its first 8 words (the same HmiMain build), the handler.
 * Read back only for that vtable and build; libcicplay uses it only if ptt_scan accepts the handler again.
 *
 * Written by libcicplay (a session that finds the entry free) and by CPPlugin.so: the entry is read at plugin
 * create (memory only, no file I/O on the HMI thread) and written from the auto-open thread, which runs before
 * AAPlugin's first Connect can hook the entry. Used by both, so it needs only open/read/write/fsync/close/unlink and
 * O_WRONLY/O_CREAT/O_TRUNC from the includer (CPPlugin.cpp has no libc headers). */
#define CPL_PTT_VTABLE_SYM "_ZTVN22CPxyControlElementsMFL11CPTTButton1E"
#define CPL_STOCK_MAGIC 0x54505043UL                       /* "CPPT" */
static unsigned long vt_sig(const unsigned long* vt) {
    unsigned long h = 0x811c9dc5UL;
    for (int i = 0; i < 8; ++i) h = (h ^ vt[i]) * 0x01000193UL;
    return h;
}
static unsigned long stock_load(const char* path, const unsigned long* vt) {
    unsigned long w[4];
    int f = open(path, 0 /* O_RDONLY */);
    if (f < 0) return 0;
    int n = read(f, w, sizeof w);
    close(f);
    if (n != (int)sizeof w || w[0] != CPL_STOCK_MAGIC || w[1] != (unsigned long)vt || w[2] != vt_sig(vt)) return 0;
    return w[3];
}
/* 1: the file holds h (already did, or written now), 0: not written. */
static int stock_save(const char* path, const unsigned long* vt, unsigned long h) {
    if (stock_load(path, vt) == h) return 1;
    unsigned long w[4];
    w[0] = CPL_STOCK_MAGIC; w[1] = (unsigned long)vt; w[2] = vt_sig(vt); w[3] = h;
    int f = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (f < 0) return 0;
    int ok = write(f, w, sizeof w) == (int)sizeof w;
    if (ok) fsync(f);
    close(f);
    if (!ok) unlink(path);
    return ok;
}
/* HmiMain's text (where its handlers are; plugins' hooks are in shared libraries, outside it). */
static int stock_code_ptr(unsigned long a) {
    return !(a & 1UL) && a >= 0x08000000UL && a < 0x0a000000UL;
}
#endif
