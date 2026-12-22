/* instmenu_cic.h: what instmenu reads and changes on the CIC, host-testable.
 *
 * - Whether the CIC supports the plugins: BMW's own /opt/bin/codingtool reads REMOTE_HMI (HmiMain loads plugins only
 *   with it aktiv). Read only: nothing here writes the coding.
 * - CarPlay's switch files the Config menu turns on and off (Auto-open, nosvs.on, the drive side). With CarPlay on the
 *   CIC: its file in /mnt/hbdebug/cpl, mirrored in the stick's CPLSET/ so the next CarPlay install keeps the choice.
 *   Not on the CIC yet: the stick's CPLSET/ alone, which CarPlay's install puts on the CIC (cpl_switches in
 *   cpl/installer/cpl_install.sh), so the first install comes with the choice in its one restart. */
#ifndef INSTMENU_CIC_H
#define INSTMENU_CIC_H

#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "instmenu_text.h"

typedef struct {
    const char *codingtool_path; /* e.g. "/opt/bin/codingtool" */
    const char *cpl_dir;         /* e.g. "/mnt/hbdebug/cpl" */
    const char *stick_cplset;    /* e.g. "/fs/usb0/CPLSET" */
    FILE *(*popen_fn)(const char *cmd, const char *mode);
    int (*pclose_fn)(FILE *f);
    void (*log_fn)(void *ctx, const char *msg);
    void *ctx;
} im_cic_env;

typedef struct {
    int on_cic;      /* cpl_dir exists as a directory: the states below are the CIC's, else the stick's CPLSET/ */
    int autoopen_on; /* neither autostart.off nor autostart.run there (the stick: no autostart.off) */
    int nosvs_on;    /* nosvs.on there */
    int rhd;         /* drive.txt there and reads 1 (CarPlay tells the phone right-hand drive); else LHD */
} im_cpl_info;

static void im_cic_log(const im_cic_env *env, const char *fmt, ...) {
    char buf[256];
    va_list ap;
    if (!env || !env->log_fn) return;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    env->log_fn(env->ctx, buf);
}

/* ---- REMOTE_HMI, as codingtool reads it ---- */

enum { IM_SUPPORT_UNKNOWN = -1, IM_SUPPORT_NO = 0, IM_SUPPORT_YES = 1 };

/* IM_SUPPORT_YES when codingtool reads REMOTE_HMI aktiv, IM_SUPPORT_NO when it reads another value, IM_SUPPORT_UNKNOWN
 * when there is no codingtool or its answer is not the one line it prints ("codingtool set  gHMI fREMOTE_HMI vAKTIV
 * # 0x1"). */
static int im_remote_hmi_support(const im_cic_env *env) {
    char cmd[300], line[160], first[160], value[64], code[32], extra;
    FILE *p;
    int lines = 0, rc;
    if (!env->codingtool_path || !env->popen_fn || !env->pclose_fn) return IM_SUPPORT_UNKNOWN;
    if (access(env->codingtool_path, X_OK) != 0) {
        im_cic_log(env, "support: no codingtool at %s (errno %d)", env->codingtool_path, errno);
        return IM_SUPPORT_UNKNOWN;
    }
    if (snprintf(cmd, sizeof cmd, "%s get gHMI fREMOTE_HMI", env->codingtool_path) >= (int)sizeof cmd)
        return IM_SUPPORT_UNKNOWN;
    if (!(p = env->popen_fn(cmd, "r"))) {
        im_cic_log(env, "support: codingtool popen errno %d", errno);
        return IM_SUPPORT_UNKNOWN;
    }
    first[0] = 0;
    while (fgets(line, sizeof line, p)) {
        line[strcspn(line, "\r\n")] = 0;
        if (!line[0]) continue;
        if (!lines++) memcpy(first, line, sizeof first);
        im_cic_log(env, "support: codingtool: %s", line);
    }
    rc = env->pclose_fn(p);
    if (rc != 0) {
        im_cic_log(env, "support: codingtool exit %d", rc);
        return IM_SUPPORT_UNKNOWN;
    }
    if (lines != 1 || sscanf(first, " codingtool set gHMI fREMOTE_HMI %63s # %31s %c", value, code, &extra) != 2) {
        im_cic_log(env, "support: codingtool gave %d lines, not one REMOTE_HMI value", lines);
        return IM_SUPPORT_UNKNOWN;
    }
    return strcmp(value, "vAKTIV") ? IM_SUPPORT_NO : IM_SUPPORT_YES;
}

/* The text after the version on the main menu. */
static const char *im_support_text(int support) {
    return support == IM_SUPPORT_YES ? T_SUPPORT_YES : support == IM_SUPPORT_NO ? T_SUPPORT_NO : T_SUPPORT_UNKNOWN;
}

/* ---- CarPlay's switch files ---- */

/* CarPlay is on the CIC: its folder on the hard disk is there. */
static int im_cpl_on_cic(const im_cic_env *env) {
    struct stat st;
    return env->cpl_dir && stat(env->cpl_dir, &st) == 0 && S_ISDIR(st.st_mode);
}

static int im_file_there(const char *dir, const char *name) {
    char path[256];
    return dir && snprintf(path, sizeof path, "%s/%s", dir, name) < (int)sizeof path && access(path, F_OK) == 0;
}

/* <dir>/drive.txt reads 1: right-hand drive. No file, or anything else in it, is LHD, as CarPlay reads it (an
 * integer, 0 or 1). */
static int im_drive_rhd(const char *dir) {
    char path[256];
    FILE *f;
    int v = 0;
    if (!dir || snprintf(path, sizeof path, "%s/drive.txt", dir) >= (int)sizeof path || !(f = fopen(path, "r")))
        return 0;
    if (fscanf(f, "%d", &v) != 1) v = 0;
    fclose(f);
    return v == 1;
}

static void im_cpl_read_info(const im_cic_env *env, im_cpl_info *info) {
    const char *dir;
    memset(info, 0, sizeof *info);
    info->on_cic = im_cpl_on_cic(env);
    dir = info->on_cic ? env->cpl_dir : env->stick_cplset;
    info->nosvs_on = im_file_there(dir, "nosvs.on");
    info->rhd = im_drive_rhd(dir);
    /* autostart.run: CarPlay's mark of an automatic start under way, on the CIC only */
    info->autoopen_on = !im_file_there(dir, "autostart.off") && !(info->on_cic && im_file_there(dir, "autostart.run"));
}

static int im_cic_touch_file(const char *path) {
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    int ok;
    if (fd < 0) return -1;
    ok = (fsync(fd) == 0);
    if (close(fd) != 0 || !ok) return -1;
    return 0;
}

/* CarPlay not on the CIC yet: the stick's CPLSET/<file> alone (on: the file there), which CarPlay's install puts on
 * the CIC. 0, or -1 with the error. */
static int im_cplset_set(const im_cic_env *env, const char *file, int on, const char *write_failed,
                         const char *remove_failed, const char **err_code, const char **err_why) {
    static char why[96];
    char path[256];
    if (snprintf(path, sizeof path, "%s/%s", env->stick_cplset, file) >= (int)sizeof path) {
        *err_code = write_failed;
        *err_why = T_PATH_TOO_LONG;
        return -1;
    }
    if (on) {
        if (mkdir(env->stick_cplset, 0777) != 0 && errno != EEXIST) {
            im_cic_log(env, "%s: mkdir %s failed errno %d", file, env->stick_cplset, errno);
            *err_code = write_failed;
            *err_why = T_NO_CPLSET;
            return -1;
        }
        if (im_cic_touch_file(path) != 0) {
            im_cic_log(env, "%s: create %s failed errno %d", file, path, errno);
            snprintf(why, sizeof why, T_CREATE_ON_STICK, file);
            *err_code = write_failed;
            *err_why = why;
            return -1;
        }
    } else if (unlink(path) != 0 && errno != ENOENT) {
        im_cic_log(env, "%s: unlink %s failed errno %d", file, path, errno);
        snprintf(why, sizeof why, T_REMOVE_ON_STICK, file);
        *err_code = remove_failed;
        *err_why = why;
        return -1;
    }
    im_cic_log(env, "%s: %s %s, the stick only (CarPlay not on the CIC: its install takes it)", file,
               on ? "created" : "removed", path);
    return 0;
}

/* A CarPlay switch file the Config menu turns on and off: present = on. */
typedef struct {
    const char *file;          /* in cpl_dir and in the stick's CPLSET, e.g. "nosvs.on" */
    const char *name;          /* on the screen (instmenu_text.h) */
    const char *write_failed;  /* error codes */
    const char *remove_failed;
} im_cpl_switch;

static const im_cpl_switch im_sw_nosvs = {
    "nosvs.on", T_NOSVS, "instmenu.nosvs.write_failed", "instmenu.nosvs.remove_failed"};

/* Toggle <cpl_dir>/<file> and mirror it to <stick>/CPLSET/<file> so the next CarPlay install keeps the chosen
 * state (the installer copies the stick's, or removes the CIC's when the stick has none); CarPlay not on the CIC
 * yet: the stick's file alone. Returns 0 on success (*new_state = 1 for ON, 0 for OFF), -1 on error. The error text
 * is in a static buffer. */
static int im_cpl_switch_toggle(const im_cic_env *env, const im_cpl_switch *sw, int *new_state,
                                const char **err_code, const char **err_why) {
    static char why[96];
    char cic_path[256], stick_path[256];
    int currently_on;

    *err_code = "";
    *err_why = "";
    if (!im_cpl_on_cic(env)) {
        currently_on = im_file_there(env->stick_cplset, sw->file);
        if (im_cplset_set(env, sw->file, !currently_on, sw->write_failed, sw->remove_failed, err_code, err_why) != 0)
            return -1;
        *new_state = !currently_on;
        return 0;
    }
    if (snprintf(cic_path, sizeof cic_path, "%s/%s", env->cpl_dir, sw->file) >= (int)sizeof cic_path ||
        snprintf(stick_path, sizeof stick_path, "%s/%s", env->stick_cplset, sw->file) >= (int)sizeof stick_path) {
        *err_code = sw->write_failed;
        *err_why = T_PATH_TOO_LONG;
        return -1;
    }
    currently_on = (access(cic_path, F_OK) == 0);
    if (!currently_on) {
        if (im_cic_touch_file(cic_path) != 0) {
            im_cic_log(env, "%s: create %s failed errno %d", sw->file, cic_path, errno);
            snprintf(why, sizeof why, T_CREATE_ON_CIC, sw->file);
            *err_code = sw->write_failed;
            *err_why = why;
            return -1;
        }
        if (mkdir(env->stick_cplset, 0777) != 0 && errno != EEXIST) {
            im_cic_log(env, "%s: mkdir %s failed errno %d", sw->file, env->stick_cplset, errno);
            unlink(cic_path);
            *err_code = sw->write_failed;
            *err_why = T_NO_CPLSET;
            return -1;
        }
        if (im_cic_touch_file(stick_path) != 0) {
            im_cic_log(env, "%s: create %s failed errno %d", sw->file, stick_path, errno);
            unlink(cic_path);
            snprintf(why, sizeof why, T_CREATE_ON_STICK, sw->file);
            *err_code = sw->write_failed;
            *err_why = why;
            return -1;
        }
        *new_state = 1;
        im_cic_log(env, "%s: ON (%s and %s)", sw->file, cic_path, stick_path);
    } else {
        if (unlink(cic_path) != 0 && errno != ENOENT) {
            im_cic_log(env, "%s: unlink %s failed errno %d", sw->file, cic_path, errno);
            snprintf(why, sizeof why, T_REMOVE_ON_CIC, sw->file);
            *err_code = sw->remove_failed;
            *err_why = why;
            return -1;
        }
        if (unlink(stick_path) != 0 && errno != ENOENT) {
            im_cic_log(env, "%s: unlink %s failed errno %d", sw->file, stick_path, errno);
            im_cic_touch_file(cic_path);
            snprintf(why, sizeof why, T_REMOVE_ON_STICK, sw->file);
            *err_code = sw->remove_failed;
            *err_why = why;
            return -1;
        }
        *new_state = 0;
        im_cic_log(env, "%s: OFF (removed %s and %s)", sw->file, cic_path, stick_path);
    }
    return 0;
}

static int im_nosvs_toggle(const im_cic_env *env, int *new_state, const char **err_code, const char **err_why) {
    return im_cpl_switch_toggle(env, &im_sw_nosvs, new_state, err_code, err_why);
}

/* path holds exactly text, on the disk. 0, or -1 (errno). */
static int im_cic_write_text(const char *path, const char *text) {
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    size_t len = strlen(text);
    int ok;
    if (fd < 0) return -1;
    ok = write(fd, text, len) == (ssize_t)len && fsync(fd) == 0;
    if (close(fd) != 0 || !ok) return -1;
    return 0;
}

/* Switch the drive side CarPlay tells the phone (drive.txt: 0 LHD, 1 RHD; libcicplay reads it at each Connect) and
 * write it to <stick>/CPLSET/drive.txt too: the CarPlay install copies the stick's drive.txt onto the CIC
 * (CPL_SET_ONLY in cpl_install.sh), and the stick as built carries 0. CarPlay not on the CIC yet: the stick's alone.
 * Returns 0 (*new_rhd = 1 for RHD, 0 for LHD), or -1 with the error; a failed stick write puts the CIC's file back. */
static int im_drive_toggle(const im_cic_env *env, int *new_rhd, const char **err_code, const char **err_why) {
    static char why[96];
    char cic_path[256], stick_path[256];
    int on_cic = im_cpl_on_cic(env), rhd, had_cic = 0;
    const char *text;

    *err_code = "instmenu.drive.write_failed";
    *err_why = "";
    if ((on_cic && snprintf(cic_path, sizeof cic_path, "%s/drive.txt", env->cpl_dir) >= (int)sizeof cic_path) ||
        snprintf(stick_path, sizeof stick_path, "%s/drive.txt", env->stick_cplset) >= (int)sizeof stick_path) {
        *err_why = T_PATH_TOO_LONG;
        return -1;
    }
    rhd = !im_drive_rhd(on_cic ? env->cpl_dir : env->stick_cplset);
    text = rhd ? "1\n" : "0\n";
    if (on_cic) {
        had_cic = (access(cic_path, F_OK) == 0);
        if (im_cic_write_text(cic_path, text) != 0) {
            im_cic_log(env, "drive.txt: write %s failed errno %d", cic_path, errno);
            snprintf(why, sizeof why, T_WRITE_ON_CIC, "drive.txt");
            *err_why = why;
            return -1;
        }
    }
    if (mkdir(env->stick_cplset, 0777) != 0 && errno != EEXIST) {
        im_cic_log(env, "drive.txt: mkdir %s failed errno %d", env->stick_cplset, errno);
        *err_why = T_NO_CPLSET;
    } else if (im_cic_write_text(stick_path, text) != 0) {
        im_cic_log(env, "drive.txt: write %s failed errno %d", stick_path, errno);
        snprintf(why, sizeof why, T_WRITE_ON_STICK, "drive.txt");
        *err_why = why;
    }
    if (*err_why[0]) {
        if (on_cic && (had_cic ? im_cic_write_text(cic_path, rhd ? "0\n" : "1\n") : unlink(cic_path)) != 0)
            im_cic_log(env, "drive.txt: putting %s back failed errno %d", cic_path, errno);
        return -1;
    }
    *err_code = "";
    *new_rhd = rhd;
    if (on_cic) im_cic_log(env, "drive.txt: %s (%s and %s)", rhd ? "RHD" : "LHD", cic_path, stick_path);
    else im_cic_log(env, "drive.txt: %s in %s, the stick only (CarPlay not on the CIC: its install takes it)",
                    rhd ? "RHD" : "LHD", stick_path);
    return 0;
}


/* Toggle CarPlay auto-open (/mnt/hbdebug/cpl/autostart.off, plus clearing a stale
 * autostart.run crash marker and autostart.retry when enabling) and mirror autostart.off in
 * <stick>/CPLSET/autostart.off so the next CarPlay install keeps the chosen state. CarPlay not on the CIC yet: the
 * stick's CPLSET/autostart.off alone. Returns 0 on success (*new_state = 1 for ON, 0 for OFF), -1 on error. */
static int im_autoopen_toggle(const im_cic_env *env, int *new_state,
                              const char **err_code, const char **err_why) {
    static char why[96];
    char cic_off[256], cic_run[256], cic_retry[256], stick_off[256];
    int had_off, had_run, currently_on;

    *err_code = "";
    *err_why = "";
    if (!im_cpl_on_cic(env)) {
        currently_on = !im_file_there(env->stick_cplset, "autostart.off");
        if (im_cplset_set(env, "autostart.off", currently_on, "instmenu.autoopen.write_failed",
                          "instmenu.autoopen.remove_failed", err_code, err_why) != 0)
            return -1;
        *new_state = !currently_on;
        return 0;
    }
    if (snprintf(cic_off, sizeof cic_off, "%s/autostart.off", env->cpl_dir) >= (int)sizeof cic_off ||
        snprintf(cic_run, sizeof cic_run, "%s/autostart.run", env->cpl_dir) >= (int)sizeof cic_run ||
        snprintf(cic_retry, sizeof cic_retry, "%s/autostart.retry", env->cpl_dir) >= (int)sizeof cic_retry ||
        snprintf(stick_off, sizeof stick_off, "%s/autostart.off", env->stick_cplset) >= (int)sizeof stick_off) {
        *err_code = "instmenu.autoopen.write_failed";
        *err_why = T_PATH_TOO_LONG;
        return -1;
    }
    had_off = (access(cic_off, F_OK) == 0);
    had_run = (access(cic_run, F_OK) == 0);
    currently_on = (!had_off && !had_run);
    if (!currently_on) {
        if (unlink(cic_off) != 0 && errno != ENOENT) {
            im_cic_log(env, "autoopen: unlink %s failed errno %d", cic_off, errno);
            *err_code = "instmenu.autoopen.remove_failed";
            snprintf(why, sizeof why, T_REMOVE_ON_CIC, "autostart.off");
            *err_why = why;
            return -1;
        }
        if (unlink(cic_run) != 0 && errno != ENOENT) {
            im_cic_log(env, "autoopen: unlink %s failed errno %d", cic_run, errno);
            if (had_off) im_cic_touch_file(cic_off);
            *err_code = "instmenu.autoopen.remove_failed";
            snprintf(why, sizeof why, T_REMOVE_ON_CIC, "autostart.run");
            *err_why = why;
            return -1;
        }
        if (unlink(stick_off) != 0 && errno != ENOENT) {
            im_cic_log(env, "autoopen: unlink %s failed errno %d", stick_off, errno);
            if (had_off) im_cic_touch_file(cic_off);
            if (had_run) im_cic_touch_file(cic_run);
            *err_code = "instmenu.autoopen.remove_failed";
            snprintf(why, sizeof why, T_REMOVE_ON_STICK, "autostart.off");
            *err_why = why;
            return -1;
        }
        /* CarPlay's note that one automatic start did not finish: should it stay, Auto-open is on all the same */
        if (unlink(cic_retry) != 0 && errno != ENOENT)
            im_cic_log(env, "autoopen: unlink %s failed errno %d", cic_retry, errno);
        *new_state = 1;
        im_cic_log(env, "autoopen: ON (removed %s, %s, %s)", cic_off, cic_run, stick_off);
    } else {
        if (im_cic_touch_file(cic_off) != 0) {
            im_cic_log(env, "autoopen: create %s failed errno %d", cic_off, errno);
            *err_code = "instmenu.autoopen.write_failed";
            snprintf(why, sizeof why, T_CREATE_ON_CIC, "autostart.off");
            *err_why = why;
            return -1;
        }
        if (mkdir(env->stick_cplset, 0777) != 0 && errno != EEXIST) {
            im_cic_log(env, "autoopen: mkdir %s failed errno %d", env->stick_cplset, errno);
            unlink(cic_off);
            *err_code = "instmenu.autoopen.write_failed";
            *err_why = T_NO_CPLSET;
            return -1;
        }
        if (im_cic_touch_file(stick_off) != 0) {
            im_cic_log(env, "autoopen: create %s failed errno %d", stick_off, errno);
            unlink(cic_off);
            *err_code = "instmenu.autoopen.write_failed";
            snprintf(why, sizeof why, T_CREATE_ON_STICK, "autostart.off");
            *err_why = why;
            return -1;
        }
        *new_state = 0;
        im_cic_log(env, "autoopen: OFF (%s and %s)", cic_off, stick_off);
    }
    return 0;
}

#endif
