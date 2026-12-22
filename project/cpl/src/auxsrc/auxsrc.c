/* auxsrc: which input CarPlay's 0x80 (AUX IN of the head unit) plays. Run by
 * CPPlugin (dec2, once per session, started at Connect, or with an automatic
 * start just ahead of it, without waiting: the plugin waits for it only before
 * the display start, which requests 0x80).
 *   auxsrc dec2   AuxIn's name AUX1 -> DEC2 (the DRA300's decoder 3, input
 *                 0x1a) in the CIC's Second process (CicHigh*Second). Again:
 *                 checks only. A CD1 left by an older auxsrc (state file) is
 *                 switched straight over.
 *   auxsrc aux1   back to AUX1 from DEC2 or an older CD1 (the addresses are in
 *                 CPL_AUXSRC_STATE); by hand only.
 *   auxsrc probe  looks only, writes nothing; exit 0 AUX1, 10 CD1 (older
 *                 auxsrc), 11 DEC2, 12 mixed, and one line on stdout.
 * The search looks only at the AX_WIN bytes after Second's image
 * (auxsrc_core.h); nothing else, even when it finds nothing. Runs at priority
 * AUXSRC_PRIO round robin, libcicplay's own: while the CIC starts, the SH4 is
 * fully busy with threads at 10 and 11, and one run at 9 took 21 s around a
 * search of 0.3 s. Its whole work is about 0.3 s of CPU, once per CIC start.
 * Memory only: a restart of the CIC
 * undoes it. The process is not stopped. Exit code: AX_* (auxsrc_core.h). Log:
 * CPL_LOGDIR/auxsrc.log while logs.on exists; written to the disk before the
 * first change and at the end, not line by line (the disk is as busy as the SH4
 * then). */
#include "auxsrc_core.h"
#include "cpl_paths.h"
#include <devctl.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/procfs.h>
#include <time.h>
#include <unistd.h>

#define MAX_MAPS 2048
#define AUXSRC_PRIO 11
static FILE *g_log;
static char g_log_buf[8192];
static unsigned long now_ms(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (unsigned long)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}
static void say(void *c, const char *w, u32 a, u32 b) {
  (void)c;
  if (g_log)
    fprintf(g_log, "%s 0x%08x 0x%x\n", w, a, b);
}
static void pause_ms(void *c, int ms) {
  struct timespec t;
  (void)c;
  t.tv_sec = ms / 1000;
  t.tv_nsec = (ms % 1000) * 1000000L;
  nanosleep(&t, 0);
}
static int rd(void *c, u32 a, void *b, u32 n) {
  int fd = *(int *)c;
  if (lseek(fd, (off_t)a, SEEK_SET) == (off_t)-1)
    return -1;
  return read(fd, b, n);
}
static int wr(void *c, u32 a, const void *b, u32 n) {
  int fd = *(int *)c, r;
  if (lseek(fd, (off_t)a, SEEK_SET) == (off_t)-1) {
    say(0, "wr lseek failed: addr, errno", a, (u32)errno);
    return -1;
  }
  r = write(fd, b, n);
  if (r != (int)n)
    say(0, "wr write failed: addr, errno", a, r < 0 ? (u32)errno : (u32)r);
  return r;
}

/* The one process whose executable matches ax_is_second_name(); 0 none, -1
 * more than one. *base: where its executable is mapped. */
static int second_pid(u32 *base) {
  DIR *d = opendir("/proc");
  struct dirent *e;
  int pid = 0, seen = 0;
  if (!d) {
    say(0, "opendir /proc, errno", errno, 0);
    return 0;
  }
  while ((e = readdir(d)) != 0) {
    int p = atoi(e->d_name), fd;
    char path[40];
    union {
      procfs_debuginfo i;
      char room[1100];
    } u;
    if (p <= 1)
      continue;
    sprintf(path, "/proc/%d/as", p);
    fd = open(path, O_RDONLY);
    if (fd < 0)
      continue;
    memset(&u, 0, sizeof u);
    if (devctl(fd, DCMD_PROC_MAPDEBUG_BASE, &u, sizeof u, 0) == EOK) {
      const char *s, *name;
      u.room[sizeof u - 1] = 0;
      s = strrchr(u.i.path, '/');
      name = s ? s + 1 : u.i.path;
      if (ax_is_second_name(name)) {
        ++seen;
        pid = p;
        *base = (u32)u.i.vaddr;
        if (g_log)
          fprintf(g_log, "matched process: %s pid=%d\n", name, p);
      }
    }
    close(fd);
  }
  closedir(d);
  say(0, "process: pid, count", pid, seen);
  if (seen == 1)
    say(0, "executable at", *base, 0);
  return seen > 1 ? -1 : pid;
}
static procfs_mapinfo g_maps[MAX_MAPS];
static u32 g_addr[MAX_MAPS], g_size[MAX_MAPS];
static unsigned char g_buf[AX_CHUNK];
/* The persistent AUX1 bodies in the window after Second's image
 * (auxsrc_core.h). -1 MAPINFO failed, -2 no image end. */
static int scan_window(const ax_io *io, int fd, u32 base, u32 *found) {
  int nm = 0, i, k = 0, n = 0;
  u32 lo, hi, maps = 0, bytes = 0;
  unsigned long t0 = now_ms();
  if (!ax_window(ax_image_end(io, base), &lo, &hi)) {
    say(0, "FAILED: no ELF image end of Second at its base (code 13)", base, 0);
    return -2;
  }
  say(0, "window after Second's image: from, to", lo, hi);
  if (devctl(fd, DCMD_PROC_MAPINFO, g_maps, sizeof g_maps, &nm) != EOK) {
    say(0, "MAPINFO failed", 0, 0);
    return -1;
  }
  if (nm > MAX_MAPS) {
    say(0, "more mappings than room", nm, MAX_MAPS);
    nm = MAX_MAPS;
  }
  for (i = 0; i < nm; ++i) {
    u32 a = (u32)g_maps[i].vaddr, s = (u32)g_maps[i].size, f = g_maps[i].flags;
    if (!(f & PROT_WRITE) || (f & (PROT_NOCACHE | MAP_PHYS)) ||
        g_maps[i].vaddr >= 0x7fff0000ULL || !s)
      continue;
    if (s > 0x7fff0000u - a) {
      say(0, "mapping left out: address, size", a, s);
      continue;
    }
    if (a < hi && a + s > lo) {
      say(0, "  mapping in the window: address, size", a, s);
      say(0, "    flags", f, 0);
    }
    g_addr[k] = a;
    g_size[k++] = s;
  }
  ax_scan_window(io, g_addr, g_size, k, lo, hi, "AUX1", found, &n, g_buf, &maps,
                 &bytes);
  say(0, "looked through: mappings, bytes", maps, bytes);
  say(0, "AUX1 strings found", n, 0);
  say(0, "search ms", (u32)(now_ms() - t0), 0);
  if (!n)
    say(0,
        "FAILED: no AUX1 body in the window (nothing outside it is searched; "
        "code 4): from, to",
        lo, hi);
  for (i = 0; i < n && i < AX_MAX; ++i) {
    unsigned char b[AX_BODY];
    if (io->rd(io->ctx, found[i], b, AX_BODY) == AX_BODY) {
      say(0, "  at, references", found[i], ax_le(b));
      say(0, "  capacity, byte +16", ax_le(b + 4), b[16]);
    }
  }
  return n;
}
/* state file: pid, count, addresses */
static int state_read(int pid, u32 *found) {
  int v[2 + AX_MAX], fd = open(CPL_AUXSRC_STATE, O_RDONLY), n, i;
  if (fd < 0)
    return 0;
  n = read(fd, v, sizeof v);
  close(fd);
  if (n != sizeof v || v[0] != pid || v[1] < 1 || v[1] > AX_MAX)
    return 0;
  for (i = 0; i < v[1]; ++i)
    found[i] = (u32)v[2 + i];
  return v[1];
}
static int state_put(int pid, const u32 *found, int n) {
  int v[2 + AX_MAX], fd, i, ok;
  memset(v, 0, sizeof v);
  v[0] = pid;
  v[1] = n;
  for (i = 0; i < n; ++i)
    v[2 + i] = (int)found[i];
  fd = open(CPL_AUXSRC_STATE, O_WRONLY | O_CREAT | O_TRUNC, 0600);
  if (fd < 0)
    return 0;
  ok = write(fd, v, sizeof v) == sizeof v;
  close(fd);
  return ok;
}
static int state_write(int pid, const u32 *found, int n) {
  /* right before AuxIn's name is changed: what was found is on the disk */
  if (g_log)
    fflush(g_log);
  say(0, "log written to the disk", 0, 0);
  return state_put(pid, found, n);
}
static int state_save(void *ctx, const u32 *found, int n) {
  int pid = *(int *)ctx;
  if (n <= 0)
    return unlink(CPL_AUXSRC_STATE) == 0 || errno == ENOENT;
  return state_write(pid, found, n);
}
/* probe's answer, on stdout and in the log */
static void probe_report(int rc, int n_scan) {
  const char *what = rc == AX_OK        ? "AUX1 (not changed)"
                     : rc == AX_IS_CD1  ? "CD1 (left by an older auxsrc)"
                     : rc == AX_IS_DEC2 ? "DEC2"
                     : rc == AX_MIXED   ? "mixed (see auxsrc.log)"
                     : rc == AX_NONE    ? "no AUX1 body found"
                     : rc == AX_MANY    ? "too many AUX1 bodies"
                                        : "not known (error)";
  printf("auxsrc probe: AuxIn input %s, AUX1 bodies found %d, code %d\n", what,
         n_scan, rc);
  say(0, "probe: code, AUX1 bodies found", (u32)rc, (u32)n_scan);
}
/* what: dec2 (the name to set), aux1 (back), probe, nosvs */
static int run(const char *what) {
  char path[40];
  int pid, fd, n, n_state, rc, probe = !strcmp(what, "probe"),
                               back = !strcmp(what, "aux1"),
                               nosvs = !strcmp(what, "nosvs");
  const char *to = back ? AX_AUX1 : !strcmp(what, "dec2") ? "DEC2" : 0;
  u32 found[AX_MAX], state[AX_MAX], base = 0;
  ax_io io;
  if (!probe && !nosvs && !to)
    return AX_USAGE;
  pid = second_pid(&base);
  if (pid <= 0)
    return AX_NOPROC;
  sprintf(path, "/proc/%d/as", pid);
  fd = open(path, probe ? O_RDONLY : O_RDWR);
  if (fd < 0) {
    say(0, "open as, errno", errno, 0);
    return AX_ACCESS;
  }
  io.ctx = &fd;
  io.rd = rd;
  io.wr = wr;
  io.pause = pause_ms;
  io.say = say;
  if (nosvs) {
    rc = ax_nosvs(&io, base);
    close(fd);
    return rc;
  }
  n_state = state_read(pid, state);
  if (n_state && !probe) {
    rc = ax_state_apply(&io, state_save, &pid, to, state, n_state);
    if (rc >= 0) {
      close(fd);
      return rc;
    }
  }
  if (back) {
    close(fd);
    return AX_OK;
  } /* nothing of ours to put back */
  n = scan_window(&io, fd, base, found);
  if (probe) {
    if (n == -2)
      rc = AX_IMAGE;
    else if (n < 0)
      rc = AX_ACCESS;
    else if ((rc = ax_probe_state(&io, state, n_state, n)) < 0)
      rc = !n ? AX_NONE : n > AX_MAX ? AX_MANY : AX_OK;
    probe_report(rc, n);
  } else if (n == -2)
    rc = AX_IMAGE;
  else if (n < 0)
    rc = AX_ACCESS;
  else if (!n)
    rc = AX_NONE;
  else if (n > AX_MAX)
    rc = AX_MANY;
  else if (!state_write(pid, found, n))
    rc = AX_STATE; /* without it there is no way back: not changed */
  else if ((rc = ax_set_all(&io, found, n, AX_AUX1, to)) != 0) {
    int i, still_set = 0;
    for (i = 0; i < n; ++i)
      if (ax_at(&io, found[i], to))
        still_set = 1;
    if (still_set)
      say(0, "not all put back: state file kept for aux1", 0,
          0); /* aux1 finds them there */
    else if (!state_save(&pid, 0, 0))
      say(0, "state file could not be removed, errno", errno, 0);
  }
  close(fd);
  return rc;
}
int main(int argc, char **argv) {
  int rc, prc;
  unsigned long t0 = now_ms();
  struct sched_param sp;
  if (access(CPL_LOGS_ON, 0) == 0)
    g_log = fopen(CPL_LOGDIR "/auxsrc.log", "a");
  if (g_log) {
    setvbuf(g_log, g_log_buf, _IOFBF, sizeof g_log_buf);
    fprintf(g_log, "=== auxsrc %s\n", argc > 1 ? argv[1] : "?");
  }
  memset(&sp, 0, sizeof sp);
  sp.sched_priority = AUXSRC_PRIO;
  prc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
  say(0, "priority (round robin), error", AUXSRC_PRIO, (u32)prc);
  rc = argc == 2 ? run(argv[1]) : AX_USAGE;
  say(0, "result, ms", rc, (u32)(now_ms() - t0));
  return rc;
}
