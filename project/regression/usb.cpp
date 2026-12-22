
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int count, errors;
#define CHECK(test) do { ++count; if (!(test)) { printf("FAIL %s\n",#test); ++errors; } } while(0)

#include "cpl_paths.h"
enum {AO_ON,AO_NOLIB,AO_WAIT,AO_OFF,AO_CRASH,AO_PAUSED};
static int g_ao_lib_failed, g_ao_usb_tries, g_cp_polling, g_ao_ahead;
static int watching,pending,early,last,first=1,waiting,attempts,usb_ok,lib_ok=1;
static long usb_ms,tried,armed,clock_ms;
static int load_lib(int) {return lib_ok;}
static int start_watch() {++attempts; return usb_ok?0:-1;}
static int (*g_cp_watch_start)()=start_watch;
static long mono_ms() {return clock_ms;}
static void clog(const char*) {}
static void clog_val(const char*,int) {}
static int g_cp_present(){return 0;}
static int g_cp_arrivals(){return 0;}
static int wired(){return 0;}
static int (*g_cp_wired)()=wired;
static void g_cp_watch_stop(){}
static int probe(long ms, int usb, int st=AO_ON) {
    clock_ms=ms;
        if (!usb) { g_ao_usb_tries = 0; usb_ms = 0; }      /* io-usb's next start counts anew */
        else if (!usb_ms) {
            usb_ms = mono_ms(); if (!usb_ms) usb_ms = 1;
            if (!first) clog("[cpl.iousb.up] io-usb up");   /* there at the loop's start: CPPlugin has said it */
        }
        first = 0;
        /* A failed library load stays latched. Watch failures belong to
           one io-usb lifetime and are reset above only when it goes away. */
        if (st == AO_ON && !watching && !g_ao_lib_failed && g_ao_usb_tries < CPL_AUTO_USB_TRIES &&
            !g_cp_polling && usb &&
            (!g_ao_usb_tries || (unsigned long)(mono_ms() - tried) >= (unsigned long)CPL_AUTO_USB_RETRY_MS)) {
            if (!load_lib(0) || !g_cp_watch_start) { g_ao_lib_failed = 1; clog("auto-open: libcicplay not usable"); }
            else if (g_cp_watch_start() != 0) {
                tried = mono_ms();
                clog_val("auto-open: io-usb is up but no USB watch, attempt", ++g_ao_usb_tries);
            } else {
                watching = 1; g_ao_usb_tries = 0; armed = mono_ms();
                last = g_cp_arrivals(); pending = g_cp_present(); clog_val("auto-open armed, iPhone present", pending);
                /* Only a cabled iPhone is started early: with just the wireless dongle listed, the cabled phone's
                   report may still come during the settle, and a Connect before it would go wireless. */
                early = pending && g_cp_wired && g_cp_wired();
            }
        } else if (watching && st != AO_ON) { g_cp_watch_stop(); watching = 0; pending = early = 0; clog("auto-open disarmed"); }
        /* io-usb gone: the connection to it is dead (a Connect would reuse it). Not under a session. */
        else if (watching && !usb && !g_cp_polling && !g_ao_ahead) { g_cp_watch_stop(); watching = 0; pending = early = 0; clog("auto-open: io-usb gone, disarmed"); }
        if (st == AO_ON && !watching && !usb) { if (!waiting) { waiting = 1; clog("auto-open: waiting for io-usb"); } }
        else waiting = 0;
        if (st == AO_ON && (g_ao_lib_failed || g_ao_usb_tries >= CPL_AUTO_USB_TRIES)) st = AO_NOLIB;
        else if (st == AO_ON && !watching) st = AO_WAIT;

    return st;
}
int main() {
    CHECK(probe(1,1)==AO_WAIT && attempts==1);
    CHECK(probe(10000,1)==AO_WAIT && attempts==1);
    CHECK(probe(10001,1)==AO_WAIT && attempts==2);
    CHECK(probe(20001,1)==AO_NOLIB && attempts==3);
    CHECK(probe(40000,1)==AO_NOLIB && attempts==3);
    probe(41000,0); usb_ok=1;
    CHECK(probe(42000,1,AO_OFF)==AO_OFF && attempts==3);
    CHECK(probe(43000,1,AO_CRASH)==AO_CRASH && attempts==3);
    CHECK(probe(44000,1,AO_PAUSED)==AO_PAUSED && attempts==3);
    g_cp_polling=1; probe(45000,1); CHECK(attempts==3);
    g_cp_polling=0;
    CHECK(probe(46000,1)==AO_ON && attempts==4 && watching);
    int armedAttempts=attempts;
    probe(47000,1); CHECK(attempts==armedAttempts);
    probe(48000,0); CHECK(!watching);
    g_ao_lib_failed=0; lib_ok=0;
    CHECK(probe(49000,1)==AO_NOLIB && g_ao_lib_failed);
    probe(50000,0); lib_ok=1;
    CHECK(probe(51000,1)==AO_NOLIB && g_ao_lib_failed && !watching);
    printf("USB: %d/%d passed\n",count-errors,count); return errors!=0;
}
