/* Finding and changing AuxIn's input name in the CIC's Second process
 * (CicHigh*Second): the part that needs no QNX (it runs on a host too).
 *
 * Second keeps the name as a CHBString body on its heap (same layout on B1009
 * and B1107): +0 reference count, +4 capacity, +8 length in bytes, +12 length
 * in characters, +16 a byte, +17 the text and its 0. "AUX1" (4) becomes "DEC2"
 * (4, the DRA300's decoder 3): the 14 bytes +8..+21 in one write, byte +16 as
 * it was. "CD1" (3, the DM642's input) is not set (CarPlay audio routes through
 * the DRA300), though a body left as CD1 by an older auxsrc is still recognised
 * from the state file so dec2 switches it and aux1 restores it. Nothing else is
 * touched. Only persistent shared bodies (references >= AX_MIN_REF) are
 * matched; 1-ref live-connection copies are left alone.
 * Only "AUX1" is ever searched for: other devices hold "CD1" and "DEC2" bodies
 * of their own (IBA, disc, HDD, USB), so a body set by us is known only by its
 * address in the state file and is put back only from there. The scan covers
 * only the AX_WIN bytes after the end of Second's own image (its highest
 * PT_LOAD), read from its ELF header in memory (ax_image_end, ax_window). The
 * persistent bodies lie on the early heap ~0.53..0.65 MB past that end on B1009
 * and B1107, avoiding a multi-second scan of all writable memory. Nothing
 * outside the window is looked at: a body that is not there returns AX_NONE. */
#ifndef AUXSRC_CORE_H
#define AUXSRC_CORE_H
#include <string.h>
typedef unsigned int u32;
enum {
  AX_MAX = 4,
  AX_BODY = 22,
  AX_OFF = 8,
  AX_LEN = 14,
  AX_CHUNK = 262144,
  AX_OVER = 32,
  AX_MIN_REF = 2,
  AX_PAUSE_BYTES = 4 << 20,
  AX_WIN = 4 << 20, /* bytes looked through after Second's image: ~6 x the
                       farthest body seen (0.65 MB) */
  AX_PHNUM_MAX = 32
};
/* Exit codes. 10..12 come only from probe: what the state file's bodies say now
 * (10: CD1, left by an older auxsrc). 13: Second's ELF header or program
 * headers could not be read at its base, so there is no window to search. */
enum {
  AX_OK = 0,
  AX_NOPROC = 2,
  AX_ACCESS = 3,
  AX_NONE = 4,
  AX_MANY = 5,
  AX_CHANGED = 6,
  AX_WRITE = 7,
  AX_STATE = 8,
  AX_USAGE = 9,
  AX_IS_CD1 = 10,
  AX_IS_DEC2 = 11,
  AX_MIXED = 12,
  AX_IMAGE = 13
};
#define AX_AUX1 "AUX1"
/* The names auxsrc knows besides AUX1; index + 1 is the name's class in
 * ax_name_class. The first AX_NTARGETS are the ones it sets (DEC2); the rest
 * only an older auxsrc set (CD1), recognised in the state file to be switched
 * or put back. */
static const char *const ax_names[] = {"DEC2", "CD1"};
enum { AX_NTARGETS = 1, AX_NNAMES = 2, AX_CLASS_DEC2 = 1, AX_CLASS_CD1 = 2 };
typedef struct {
  void *ctx;
  int (*rd)(void *ctx, u32 addr, void *buf, u32 n); /* bytes read, < 0 error */
  int (*wr)(void *ctx, u32 addr, const void *buf, u32 n);
  void (*pause)(void *ctx, int ms);
  void (*say)(void *ctx, const char *what, u32 a, u32 b);
} ax_io;
/* Match the CIC High Second process basename across regions:
 * CicHigh<Region>Second (e.g. CicHighEceUsaSecond, CicHighAsnSecond).
 * The middle region tag must be ASCII letters/digits/underscore only. */
static int ax_is_second_name(const char *name) {
  size_t len, i;
  if (!name)
    return 0;
  len = strlen(name);
  if (len < 13) /* 7 ("CicHigh") + 6 ("Second") */
    return 0;
  if (memcmp(name, "CicHigh", 7))
    return 0;
  if (memcmp(name + len - 6, "Second", 6))
    return 0;
  for (i = 7; i < len - 6; ++i) {
    unsigned char c = (unsigned char)name[i];
    int ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
             (c >= '0' && c <= '9') || c == '_';
    if (!ok)
      return 0;
  }
  return 1;
}
static u32 ax_le(const unsigned char *p) {
  return p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
}
static void ax_put(unsigned char *p, u32 v) {
  p[0] = v;
  p[1] = v >> 8;
  p[2] = v >> 16;
  p[3] = v >> 24;
}
/* Is b (AX_BODY bytes) a string body holding text (length n) with references in
 * [min_ref, 256]? */
static int ax_match(const unsigned char *b, const char *text, u32 n,
                    u32 min_ref) {
  u32 ref = ax_le(b), cap = ax_le(b + 4);
  return n >= 1 && n <= AX_BODY - 18 && ref >= min_ref && ref <= 256 &&
         cap >= 4 && cap <= 256 && ax_le(b + 8) == n && ax_le(b + 12) == n &&
         !memcmp(b + 17, text, n + 1);
}
/* Is b (AX_BODY bytes) a persistent shared string body holding text? The
 * capacity must hold the longer of the two names. */
static int ax_is(const unsigned char *b, const char *text) {
  return ax_match(b, text, (u32)strlen(text), AX_MIN_REF);
}
/* Every persistent body with the text in [from, from + size), word aligned;
 * found holds up to AX_MAX, *n counts them all. A chunk that cannot be read is
 * skipped (pages not mapped). Pauses 1 ms every AX_PAUSE_BYTES scanned across
 * calls (tracked in *since_pause when non-NULL). */
static void ax_scan(const ax_io *io, u32 from, u32 size, const char *text,
                    u32 *found, int *n, unsigned char *buf, u32 *since_pause) {
  u32 a = from, end = from + size, tlen = (u32)strlen(text), local_budget = 0;
  u32 *budget = since_pause ? since_pause : &local_budget;
  unsigned char t0, t1;
  if (!tlen || tlen > AX_BODY - 18)
    return;
  t0 = (unsigned char)text[0];
  t1 = (unsigned char)text[1];
  while (a < end) {
    u32 want = end - a < (u32)AX_CHUNK ? end - a : (u32)AX_CHUNK;
    u32 step, defer_from;
    int got = io->rd(io->ctx, a, buf, want);
    if (got <= 0) {
      if (want < (u32)AX_CHUNK || (u32)(AX_CHUNK - AX_OVER) >= end - a)
        break;
      a += AX_CHUNK - AX_OVER;
      continue;
    }
    if ((u32)got == want && want < (u32)AX_CHUNK) {
      step = want;
      defer_from = (u32)got;
    } else if ((u32)got > (u32)(AX_OVER + 3)) {
      step = ((u32)got - AX_OVER) & ~3u;
      defer_from = step < end - a ? step : (u32)got;
    } else {
      step = ((u32)got + 3u) & ~3u;
      defer_from = (u32)got;
    }
    if (got >= AX_BODY) {
      const unsigned char *q, *qend = buf + 17 + ((u32)got - AX_BODY);
      for (q = buf + 17; q <= qend; q += 4) {
        const unsigned char *b;
        u32 i, ref;
        if (q[0] != t0 || q[1] != t1)
          continue;
        b = q - 17;
        if (!ax_match(b, text, tlen, 1))
          continue;
        i = (u32)(b - buf);
        if (i >= defer_from)
          continue; /* the next chunk has it too */
        ref = ax_le(b);
        if (ref < (u32)AX_MIN_REF) {
          io->say(io->ctx, "skipped ref=1: address, cap", a + i, ax_le(b + 4));
          continue;
        }
        if (*n < AX_MAX)
          found[*n] = a + i;
        ++*n;
      }
    }
    *budget += (u32)got;
    if (*budget >= (u32)AX_PAUSE_BYTES) {
      *budget -= (u32)AX_PAUSE_BYTES;
      if (*budget >= (u32)AX_PAUSE_BYTES)
        *budget = 0;
      io->pause(io->ctx, 1);
    }
    if ((u32)got == want && want < (u32)AX_CHUNK)
      break;
    if (step >= end - a)
      break;
    a += step;
  }
}
static u32 ax_le16(const unsigned char *p) { return p[0] | (u32)p[1] << 8; }
/* Image bounds from the ELF header at base in the process's memory: returns
 * the highest PT_LOAD's vaddr + memsz (0 unless it is a 32-bit little-endian
 * ET_EXEC whose first PT_LOAD starts at base with file offset 0, so the
 * program headers are mapped at base + e_phoff). When text_va and text_sz are
 * non-NULL, also reports the first executable (PF_X) PT_LOAD's vaddr and size.
 * Second, both tested CIC builds (from static analysis): base 0x08040000, end
 * 0x0a020574 (B1009-500-1019C), 0x0a1332fc (B1107-501-1121A / M11222A, E89
 * 9283417A). */
static u32 ax_elf_info(const ax_io *io, u32 base, u32 *text_va, u32 *text_sz) {
  unsigned char h[52], p[32];
  u32 phoff, phent, phnum, i, end = 0, loads = 0, tva = 0, tsz = 0;
  if (text_va)
    *text_va = 0;
  if (text_sz)
    *text_sz = 0;
  if (io->rd(io->ctx, base, h, sizeof h) != (int)sizeof h ||
      memcmp(h, "\177ELF\1\1", 6) || ax_le16(h + 16) != 2)
    return 0;
  phoff = ax_le(h + 28);
  phent = ax_le16(h + 42);
  phnum = ax_le16(h + 44);
  if (phent < sizeof p || !phnum || phnum > AX_PHNUM_MAX || phoff > 0x10000)
    return 0;
  for (i = 0; i < phnum; ++i) {
    u32 va, fs, ms, fl;
    if (io->rd(io->ctx, base + phoff + i * phent, p, sizeof p) != (int)sizeof p)
      return 0;
    if (ax_le(p) != 1)
      continue; /* PT_LOAD only */
    va = ax_le(p + 8);
    fs = ax_le(p + 16);
    ms = ax_le(p + 20);
    fl = ax_le(p + 24);
    if (!loads++ && (va != base || ax_le(p + 4) != 0))
      return 0;
    if (ms > 0xffffffffu - va)
      return 0;
    if (!tsz && (fl & 1u)) {
      tva = va;
      tsz = fs < ms ? fs : ms;
    }
    if (va + ms > end)
      end = va + ms;
  }
  if (text_va)
    *text_va = tva;
  if (text_sz)
    *text_sz = tsz;
  return end;
}
static u32 ax_image_end(const ax_io *io, u32 base) {
  return ax_elf_info(io, base, 0, 0);
}
/* The window searched: [the image end's page, + AX_WIN). 0 when there is no
 * image end or it would wrap. */
static int ax_window(u32 image_end, u32 *lo, u32 *hi) {
  u32 l = image_end & ~0xfffu;
  if (!image_end || l > 0xffffffffu - (u32)AX_WIN)
    return 0;
  *lo = l;
  *hi = l + (u32)AX_WIN;
  return 1;
}
/* ax_scan over the parts of the mappings addr[i], size[i] (already picked:
 * writable, not device memory) inside [lo, hi). A body must lie wholly inside
 * the window. *maps, *bytes: what was looked through. */
static void ax_scan_window(const ax_io *io, const u32 *addr, const u32 *size,
                           int nmaps, u32 lo, u32 hi, const char *text,
                           u32 *found, int *n, unsigned char *buf, u32 *maps,
                           u32 *bytes) {
  u32 budget = 0;
  int i;
  for (i = 0; i < nmaps; ++i) {
    u32 a = addr[i],
        e = size[i] > 0xffffffffu - addr[i] ? 0xffffffffu : addr[i] + size[i];
    if (!size[i] || e <= lo || a >= hi)
      continue;
    if (a < lo)
      a = lo;
    if (e > hi)
      e = hi;
    ++*maps;
    *bytes += e - a;
    ax_scan(io, a, e - a, text, found, n, buf, &budget);
  }
}
static int ax_at(const ax_io *io, u32 addr, const char *text) {
  unsigned char b[AX_BODY];
  return io->rd(io->ctx, addr, b, AX_BODY) == AX_BODY && ax_is(b, text);
}
/* Change one body from one name to the other; AX_OK only if it reads back. */
static int ax_set(const ax_io *io, u32 addr, const char *from, const char *to) {
  unsigned char b[AX_BODY], w[AX_LEN];
  u32 n = (u32)strlen(to);
  if (io->rd(io->ctx, addr, b, AX_BODY) != AX_BODY || !ax_is(b, from))
    return AX_CHANGED;
  memset(w, 0, sizeof w);
  ax_put(w, n);
  ax_put(w + 4, n);
  w[8] = b[16];
  memcpy(w + 9, to, n);
  if (io->wr(io->ctx, addr + AX_OFF, w, AX_LEN) != AX_LEN)
    return AX_WRITE;
  return ax_at(io, addr, to) ? AX_OK : AX_WRITE;
}
/* All of them, or none: body i goes from from[i] to `to`; what was changed
 * before a failure is put back to its own name. Each is looked at twice, 100 ms
 * apart, first. */
static int ax_set_list(const ax_io *io, const u32 *addrs,
                       const char *const *from, int n, const char *to) {
  int i, rc = AX_OK;
  for (i = 0; i < n; ++i)
    if (!ax_at(io, addrs[i], from[i]))
      return AX_CHANGED;
  io->pause(io->ctx, 100);
  for (i = 0; i < n; ++i)
    if (!ax_at(io, addrs[i], from[i]))
      return AX_CHANGED;
  for (i = 0; i < n; ++i) {
    rc = ax_set(io, addrs[i], from[i], to);
    io->say(io->ctx, "set: address, rc", addrs[i], rc);
    if (rc)
      break;
  }
  if (rc) {
    int k;
    for (k = 0; k <= i; ++k)
      if (ax_at(io, addrs[k], to) && ax_set(io, addrs[k], to, from[k]) != AX_OK)
        io->say(io->ctx, "could not put back: address", addrs[k], 0);
  }
  return rc;
}
static int ax_set_all(const ax_io *io, const u32 *found, int n,
                      const char *from, const char *to) {
  const char *f[AX_MAX];
  int i;
  if (n < 0 || n > AX_MAX)
    return AX_MANY;
  for (i = 0; i < n; ++i)
    f[i] = from;
  return ax_set_list(io, found, f, n, to);
}
/* Class of a persistent body at addr: 0 "AUX1", 1 + k ax_names[k], -1 none of
 * them (gone, changed, 1 reference). */
static int ax_name_class(const ax_io *io, u32 addr) {
  int k;
  if (ax_at(io, addr, AX_AUX1))
    return 0;
  for (k = 0; k < AX_NNAMES; ++k)
    if (ax_at(io, addr, ax_names[k]))
      return 1 + k;
  return -1;
}
static const char *ax_class_name(int c) {
  return c == 0 ? AX_AUX1 : c > 0 && c <= AX_NNAMES ? ax_names[c - 1] : "?";
}
/* What the state file's bodies say now. Duplicates count as stale. */
typedef struct {
  u32 set[AX_MAX];
  const char *set_from[AX_MAX];
  int n_set; /* bodies we changed: DEC2 (or an older auxsrc's CD1) */
  u32 aux1[AX_MAX];
  int n_aux1;                 /* remembered bodies that say AUX1 */
  int n_class[1 + AX_NNAMES]; /* per class: AUX1, DEC2, CD1 */
  int n_stale;
} ax_state_view;
static void ax_check_state(const ax_io *io, const u32 *state, int n,
                           ax_state_view *v) {
  int i, j;
  memset(v, 0, sizeof *v);
  for (i = 0; i < n && i < AX_MAX; ++i) {
    int dup = 0, c;
    for (j = 0; j < i; ++j)
      if (state[j] == state[i]) {
        dup = 1;
        break;
      }
    c = dup ? -1 : ax_name_class(io, state[i]);
    if (c < 0) {
      ++v->n_stale;
      continue;
    }
    ++v->n_class[c];
    if (c == 0)
      v->aux1[v->n_aux1++] = state[i];
    else {
      v->set[v->n_set] = state[i];
      v->set_from[v->n_set++] = ax_class_name(c);
    }
  }
  for (; i < n; ++i)
    ++v->n_stale;
}
/* Is `to` a name auxsrc sets (DEC2), or AX_AUX1 (back)? */
static int ax_valid_target(const char *to) {
  int k;
  for (k = 0; k < AX_NTARGETS; ++k)
    if (!strcmp(to, ax_names[k]))
      return 1;
  return !strcmp(to, AX_AUX1);
}
/* Bring the state file's n > 0 bodies to `to`: the target name (dec2) or
 * AX_AUX1 (aux1, back). save(save_ctx, addrs, k) persists k > 0 addresses or
 * removes the state file when k == 0; returns 1 on success, 0 on fail. A body
 * an older auxsrc set to CD1 is switched straight to DEC2 (from its own name,
 * all or none). Returns -1 when `to` is the target and no remembered body says
 * DEC2 or CD1 (the caller then searches for AUX1 anew); otherwise an AX_* exit
 * code. */
static int ax_state_apply(const ax_io *io,
                          int (*save)(void *ctx, const u32 *addrs, int n),
                          void *save_ctx, const char *to, const u32 *state,
                          int n) {
  ax_state_view v;
  u32 change[AX_MAX], keep[AX_MAX];
  const char *change_from[AX_MAX];
  int n_change = 0, n_keep = 0, i, rc;
  if (n <= 0 || n > AX_MAX || !ax_valid_target(to))
    return AX_STATE;
  ax_check_state(io, state, n, &v);
  io->say(io->ctx, "state file: AUX1, DEC2", (u32)v.n_class[0],
          (u32)v.n_class[AX_CLASS_DEC2]);
  io->say(io->ctx, "state file: CD1 (older auxsrc), stale",
          (u32)v.n_class[AX_CLASS_CD1], (u32)v.n_stale);
  if (!strcmp(to, AX_AUX1)) {
    if (v.n_set > 0) {
      rc = ax_set_list(io, v.set, v.set_from, v.n_set, AX_AUX1);
      if (!rc && !save(save_ctx, 0, 0))
        io->say(io->ctx, "put back, but the state file stays", 0, 0);
      return rc;
    }
    if (v.n_aux1 == n) {
      io->say(io->ctx, "already AUX1, strings", (u32)v.n_aux1, 0);
      if (!save(save_ctx, 0, 0))
        return AX_STATE;
      return AX_OK;
    }
    io->say(io->ctx, "state file does not fit the memory any more", state[0],
            (u32)v.n_stale);
    return AX_STATE;
  }
  if (v.n_set == 0) {
    io->say(io->ctx, "state file does not fit the memory any more", state[0],
            (u32)v.n_stale);
    return -1;
  }
  for (i = 0; i < v.n_set; ++i) {
    keep[n_keep++] = v.set[i];
    if (strcmp(v.set_from[i], to)) {
      change[n_change] = v.set[i];
      change_from[n_change++] = v.set_from[i];
    }
  }
  for (i = 0; i < v.n_aux1; ++i) {
    change[n_change] = v.aux1[i];
    change_from[n_change++] = AX_AUX1;
  }
  if (n_change == 0) {
    io->say(io->ctx, "already set, strings", (u32)v.n_set, 0);
    if (v.n_stale && !save(save_ctx, keep, n_keep))
      return AX_STATE; /* drop the stale ones */
    return AX_OK;
  }
  /* every body that may say anything but AUX1 afterwards is in the file before
   * the write */
  for (i = 0; i < v.n_aux1; ++i)
    keep[n_keep++] = v.aux1[i];
  if ((v.n_stale || v.n_aux1) && !save(save_ctx, keep, n_keep))
    return AX_STATE;
  rc = ax_set_list(io, change, change_from, n_change, to);
  if (rc && v.n_aux1 &&
      !save(save_ctx, v.set,
            v.n_set)) /* put back: the AUX1 ones are not ours to remember */
    io->say(io->ctx, "state file kept with AUX1 entries", (u32)v.n_aux1, 0);
  return rc;
}
/* probe: what the state file's bodies say now, as an exit code. n_scan_aux1:
 * persistent AUX1 bodies the search found. Returns -1 when the state file has
 * no body we set (the caller then reports the search alone). */
static int ax_probe_state(const ax_io *io, const u32 *state, int n,
                          int n_scan_aux1) {
  ax_state_view v;
  if (n <= 0)
    return -1;
  ax_check_state(io, state, n, &v);
  io->say(io->ctx, "probe state: AUX1, DEC2", (u32)v.n_class[0],
          (u32)v.n_class[AX_CLASS_DEC2]);
  io->say(io->ctx, "probe state: CD1 (older auxsrc), stale",
          (u32)v.n_class[AX_CLASS_CD1], (u32)v.n_stale);
  if (v.n_set == 0)
    return -1;
  if (v.n_aux1 || n_scan_aux1)
    return AX_MIXED; /* some AuxIn body still says AUX1 */
  if (v.n_class[AX_CLASS_CD1] == v.n_set)
    return AX_IS_CD1;
  if (v.n_class[AX_CLASS_DEC2] == v.n_set)
    return AX_IS_DEC2;
  return AX_MIXED;
}

enum { AX_NOSVS_LEN = 0x54, AX_NOSVS_TAIL = 64, AX_NOSVS_CHUNK = 16384 };
static const u32 ax_nosvs_addrs[] = {
    0x082d7e94u /* B1107-501-1121A / M11222A, E89 9283417A (ECE/US) */,
    0x082c3124u /* B1009-500-1019C (ECE/US) */,
    0x0821f158u /* B1107-501-1123L / B1203-490-1143A (Asia) */};
static const unsigned char ax_nosvs_orig[4] = {0xe6, 0x2f, 0x10, 0xd0};
static const unsigned char ax_nosvs_body[60] = {
    0x22, 0x4f, 0x0b, 0x40, 0xf3, 0x6e, 0x19, 0x91, 0x10, 0x30, 0x0a, 0x8d,
    0x17, 0x30, 0x05, 0x8d, 0xfc, 0x71, 0x10, 0x30, 0x05, 0x89, 0x01, 0xe0,
    0x0c, 0xa0, 0x09, 0x00, 0x09, 0xd1, 0x10, 0x30, 0x07, 0x8b, 0x09, 0xd0,
    0x00, 0xe5, 0x09, 0xd1, 0x0b, 0x40, 0x12, 0x64, 0x08, 0x20, 0x01, 0xa0,
    0x29, 0x00, 0x01, 0xe0, 0xe3, 0x6f, 0x26, 0x4f, 0x0b, 0x00, 0xf6, 0x6e};
static const unsigned char ax_nosvs_c1[4] = {0x38, 0x75, 0x09, 0x00};
static const unsigned char ax_nosvs_c2[4] = {0x79, 0xb0, 0x00, 0x00};
static const char ax_nosvs_path[] = "/mnt/persistency/00170001.swt";
static const char ax_nosvs_fake[] = "/mnt/persistency/00190001.swt";

static int ax_nosvs_str_eq(const ax_io *io, u32 str_ptr, const char *want,
                           u32 n) {
  unsigned char s[32];
  if (n > sizeof s)
    return 0;
  return io->rd(io->ctx, str_ptr, s, n) == (int)n && !memcmp(s, want, n);
}

/* Unused tail of Second's writable .bss page: page_end - AX_NOSVS_TAIL,
 * requiring room past image_end. */
static u32 ax_nosvs_buf(u32 image_end) {
  u32 page_end;
  if (!image_end || image_end > 0xfffff000u)
    return 0;
  page_end = (image_end + 0xfffu) & ~0xfffu;
  if (page_end - image_end < (u32)AX_NOSVS_TAIL)
    return 0;
  return page_end - (u32)AX_NOSVS_TAIL;
}

/* Returns 1 if b (AX_NOSVS_LEN bytes) is isSpeechActivatedBySwt() with original
 * pointer, 2 if already pointing at buf_addr holding ax_nosvs_fake, 0 else. */
static int ax_nosvs_match(const ax_io *io, const unsigned char *b, u32 buf_addr,
                          u32 *slot_out, u32 *ptr_out) {
  unsigned char sp[4];
  u32 slot, str_ptr;
  if (memcmp(b, ax_nosvs_orig, 4) ||
      memcmp(b + 4, ax_nosvs_body, sizeof ax_nosvs_body))
    return 0;
  if (memcmp(b + 0x40, ax_nosvs_c1, 4) || memcmp(b + 0x48, ax_nosvs_c2, 4))
    return 0;
  slot = ax_le(b + 0x50);
  if (io->rd(io->ctx, slot, sp, 4) != 4)
    return 0;
  str_ptr = ax_le(sp);
  *slot_out = slot;
  *ptr_out = str_ptr;
  if (ax_nosvs_str_eq(io, str_ptr, ax_nosvs_path, (u32)sizeof ax_nosvs_path))
    return 1;
  if (str_ptr == buf_addr &&
      ax_nosvs_str_eq(io, str_ptr, ax_nosvs_fake, (u32)sizeof ax_nosvs_fake))
    return 2;
  return 0;
}

static int ax_nosvs_check(const ax_io *io, u32 addr, u32 buf_addr,
                          u32 *slot_out, u32 *ptr_out) {
  unsigned char b[AX_NOSVS_LEN];
  if (io->rd(io->ctx, addr, b, sizeof b) != (int)sizeof b)
    return 0;
  return ax_nosvs_match(io, b, buf_addr, slot_out, ptr_out);
}

/* Fallback scan of Second's executable PT_LOAD [from, from + size) for
 * isSpeechActivatedBySwt() on CIC builds not in ax_nosvs_addrs[]. Returns 1 if
 * found unpatched (*slot -> ax_nosvs_path), 2 if already patched (*slot ==
 * buf_addr -> ax_nosvs_fake), 0 if not found. */
static int ax_nosvs_scan(const ax_io *io, u32 from, u32 size, u32 buf_addr,
                         u32 *addr_out, u32 *slot_out, u32 *ptr_out) {
  unsigned char chunk[AX_NOSVS_CHUNK];
  u32 a, end, budget = 0;
  if (from & 3u) {
    u32 pad = 4u - (from & 3u);
    if (size <= pad)
      return 0;
    from += pad;
    size -= pad;
  }
  if (size < (u32)AX_NOSVS_LEN || size > 0xffffffffu - from)
    return 0;
  a = from;
  end = from + size;
  while (a < end) {
    u32 want = end - a < (u32)AX_NOSVS_CHUNK ? end - a : (u32)AX_NOSVS_CHUNK;
    u32 step, off;
    int got = io->rd(io->ctx, a, chunk, want);
    if (got <= 0) {
      step = (u32)(AX_NOSVS_CHUNK - AX_NOSVS_LEN);
      if (want < (u32)AX_NOSVS_CHUNK || step >= end - a)
        break;
      a += step;
      continue;
    }
    if ((u32)got >= (u32)AX_NOSVS_LEN) {
      for (off = 0; off + (u32)AX_NOSVS_LEN <= (u32)got; off += 4) {
        const unsigned char *b = chunk + off;
        int st;
        if (b[0] != ax_nosvs_orig[0] || b[1] != ax_nosvs_orig[1] ||
            b[2] != ax_nosvs_orig[2] || b[3] != ax_nosvs_orig[3])
          continue;
        st = ax_nosvs_match(io, b, buf_addr, slot_out, ptr_out);
        if (st) {
          *addr_out = a + off;
          return st;
        }
      }
      step = (((u32)got - (u32)AX_NOSVS_LEN) & ~3u) + 4u;
    } else {
      step = ((u32)got + 3u) & ~3u;
    }
    budget += (u32)got;
    if (budget >= (u32)AX_PAUSE_BYTES) {
      budget -= (u32)AX_PAUSE_BYTES;
      if (budget >= (u32)AX_PAUSE_BYTES)
        budget = 0;
      if (io->pause)
        io->pause(io->ctx, 1);
    }
    if ((u32)got == want && want < (u32)AX_NOSVS_CHUNK)
      break;
    if (step >= end - a)
      break;
    a += step;
  }
  return 0;
}

static int ax_nosvs(const ax_io *io, u32 base) {
  unsigned i;
  u32 text_va = 0, text_sz = 0;
  u32 image_end = ax_elf_info(io, base, &text_va, &text_sz);
  u32 buf = ax_nosvs_buf(image_end);
  u32 addr = 0, slot = 0, str_ptr = 0, k;
  unsigned char cur[sizeof ax_nosvs_fake], w[4], rb[4];
  int st = 0;
  if (!buf) {
    io->say(io->ctx, "nosvs: no free .bss tail space: base, image_end", base,
            image_end);
    return AX_IMAGE;
  }
  for (i = 0; i < sizeof ax_nosvs_addrs / sizeof ax_nosvs_addrs[0]; ++i) {
    addr = ax_nosvs_addrs[i];
    st = ax_nosvs_check(io, addr, buf, &slot, &str_ptr);
    if (st)
      break;
  }
  if (!st && text_sz >= (u32)AX_NOSVS_LEN) {
    st = ax_nosvs_scan(io, text_va, text_sz, buf, &addr, &slot, &str_ptr);
    if (st)
      io->say(io->ctx, "nosvs: scanned .text, found: fn, slot", addr, slot);
    else
      io->say(io->ctx, "nosvs: scanned .text, no match: from, size", text_va,
              text_sz);
  }
  if (!st) {
    io->say(io->ctx, "nosvs: isSpeechActivatedBySwt not recognised", 0, 0);
    return AX_NONE;
  }
  if (st == 2) {
    io->say(io->ctx, "nosvs: already patched: slot, ptr", slot, str_ptr);
    return AX_OK;
  }
  if (io->rd(io->ctx, buf, cur, (u32)sizeof cur) != (int)sizeof cur) {
    io->say(io->ctx, "nosvs: cannot read .bss tail at", buf, 0);
    return AX_WRITE;
  }
  for (k = 0; k < sizeof cur; ++k)
    if (cur[k] != 0)
      break;
  if (k < sizeof cur && memcmp(cur, ax_nosvs_fake, sizeof ax_nosvs_fake)) {
    io->say(io->ctx, "nosvs: .bss tail not zero at, byte", buf, k);
    return AX_CHANGED;
  }
  if (io->wr(io->ctx, buf, ax_nosvs_fake, (u32)sizeof ax_nosvs_fake) !=
          (int)sizeof ax_nosvs_fake ||
      !ax_nosvs_str_eq(io, buf, ax_nosvs_fake, (u32)sizeof ax_nosvs_fake)) {
    io->say(io->ctx, "nosvs: string write failed at", buf, 0);
    return AX_WRITE;
  }
  ax_put(w, buf);
  if (io->wr(io->ctx, slot, w, 4) != 4 || io->rd(io->ctx, slot, rb, 4) != 4 ||
      ax_le(rb) != buf) {
    io->say(io->ctx, "nosvs: pointer write failed: slot, buf", slot, buf);
    return AX_WRITE;
  }
  io->say(io->ctx, "nosvs: patched marker ptr: slot, buf", slot, buf);
  return AX_OK;
}
#endif
