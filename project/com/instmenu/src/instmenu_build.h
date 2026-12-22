/* instmenu_build.h: whether CarPlay supports the running HmiMain build, host-testable.
 *
 * The plugin's own test, on the plugin's own list (cpl/src/plugin/iba_profiles.h): a build is supported when one of
 * its build profiles has every fingerprint (iba_firmware.h's anchors, iba_marshal.h's executor code: 32 bytes each,
 * at the profile's address with the profile's bytes) in HmiMain's code. The menu reads that code through its reader
 * of HmiMain's memory; a build the plugin would not find a profile for is one the menu calls unsupported. A build
 * added to iba_profiles.h is supported here with no change. */
#ifndef INSTMENU_BUILD_H
#define INSTMENU_BUILD_H

#include <string.h>
#include "instmenu_core.h"

/* The plugin's headers name their structs the C++ way: these make the names types in C too. */
typedef struct IbaAnchor IbaAnchor;
typedef struct IbaMarshalSig IbaMarshalSig;
typedef struct IbaXlat IbaXlat;
typedef struct IbaSigFix IbaSigFix;
typedef struct IbaProfile IbaProfile;
#include "iba_firmware.h"
#include "iba_marshal.h"
#include "iba_profiles.h"

#define IM_BUILD_SIG 32 /* bytes in a fingerprint */

/* The fingerprint at base-build address a, as profile p has it: the address it moved to and its bytes there. */
static void im_build_sig(const IbaProfile *p, unsigned long a, const unsigned char *bytes, im_u32 *at,
                         const unsigned char **want) {
    unsigned i;
    *at = (im_u32)a;
    *want = bytes;
    for (i = 0; i < p->nxlat; i++)
        if (p->xlat[i].from == a) { *at = (im_u32)p->xlat[i].to; break; }
    for (i = 0; i < p->nfix; i++)
        if (p->fix[i].from == a) { *want = p->fix[i].bytes; break; }
}

/* 1 if HmiMain has the fingerprint there; 0 if not, or it cannot be read (an address an unknown build does not map). */
static int im_build_sig_ok(const im_io *io, const IbaProfile *p, unsigned long a, const unsigned char *bytes) {
    unsigned char got[IM_BUILD_SIG];
    const unsigned char *want;
    im_u32 at;
    im_build_sig(p, a, bytes, &at, &want);
    return io->rd(io->ctx, at, got, IM_BUILD_SIG) == IM_BUILD_SIG && !memcmp(got, want, IM_BUILD_SIG);
}

/* The first profile whose fingerprints all match the running HmiMain, as the plugin chooses it; 0 for none. */
static const IbaProfile *im_build_profile(const im_io *io) {
    unsigned p, i;
    for (p = 0; p < IBA_N(kIbaProfiles); p++) {
        const IbaProfile *pr = &kIbaProfiles[p];
        int ok = 1;
        for (i = 0; ok && i < IBA_N(kIbaAnchors); i++) ok = im_build_sig_ok(io, pr, kIbaAnchors[i].address, kIbaAnchors[i].bytes);
        for (i = 0; ok && i < IBA_N(kIbaMarshalSigs); i++)
            ok = im_build_sig_ok(io, pr, kIbaMarshalSigs[i].address, kIbaMarshalSigs[i].bytes);
        if (ok) return pr;
    }
    return 0;
}

#endif
