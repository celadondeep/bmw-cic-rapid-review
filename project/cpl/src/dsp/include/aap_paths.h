/* Shared paths and switches. Every component (plugin, libcicaa, cicaalive,
 * dspload) uses only these. Nothing under AAP_DIR is written at runtime except
 * logs (only while AAP_LOGS_ON exists, "Logging" button) and the small mode files of
 * the plugin's buttons (zoom.on / wide.on / aaaudio.on), and the auto-open marker
 * autoopen.run. */
#ifndef AAP_PATHS_H
#define AAP_PATHS_H
#define AAP_VERSION   "1.1.1-ao1"                   /* 1.1.1 + auto-open support */
#define AAP_DIR       "/mnt/hbdebug/aap"            /* HDD: binaries + certificate (installer) */
#define AAP_LOGS_ON   AAP_DIR "/logs.on"            /* exists = logging enabled */
#define AAP_LOGDIR    AAP_DIR "/logs"               /* log files (only when enabled) */
#define AAP_ZOOM_ON   AAP_DIR "/zoom.on"            /* screen mode Fullscreen (Zoom Mode button) */
#define AAP_WIDE_ON   AAP_DIR "/wide.on"            /* screen mode Stretched */
#define AAP_AAUDIO_ON AAP_DIR "/aaaudio.on"         /* exists = AA audio over USB; missing = BT audio */
#define AAP_LIB       AAP_DIR "/libcicaa.so"
#define AAP_LIVE      AAP_DIR "/cicaalive"
#define AAP_DSPLOAD   AAP_DIR "/dspload"
#define AAP_DSP_IMG   AAP_DIR "/dvd_dm642_aa.bin"   /* DSP image patched at install from the car's own copy */
#define AAP_DSP_ORIG  "/mnt/EFS_RO/DSP/DM642/dvd_dm642.bin"
#define AAP_DSP_BLOB  AAP_DIR "/h264blob.bin"       /* optional H.264 decoder dspload puts into the image */
#define AAP_STOP      "/dev/shmem/cpl.live.stop"    /* RAM: asks cicaalive to stop (CarPlay's own, cpl_paths.h CPL_LIVE_STOP) */
#define AAP_SEED      "/dev/shmem/aap.seed"         /* RAM: entropy chaining (CIC has no /dev/random) */
/* Optional read-only overrides (never created by the plugin): */
#define AAP_KEYMAP    AAP_DIR "/keymap.txt"         /* lines "cic_key android_key" */
#define AAP_VLEAD_TXT AAP_DIR "/vlead_ms.txt"       /* video lead in ms */
/* Video layout requested from the phone: 800x480 stream, AA draws its UI in a 720x360
 * area. width/height margin shrink the UI area, ui_config.margins (bottom/right) place
 * it in the top-left corner, so the plugin crops exactly (0,0,720,360).
 * Why 720 wide: the stock DM642 DVD decoder outputs at most 720 columns (the rightmost
 * 80 columns of an 800-px frame are clipped or corrupted without custom DSP decoding).
 * 720x360 with the AA status bar at the side avoids letterboxing while staying sharp.
 * The source rectangle is scaled 4:3 horizontally to 960x480 so the picture is not
 * distorted on the 1280x480 (wide pixel) CIC display. */
#define AAP_MARGIN_W  80
#define AAP_MARGIN_H  120
#define AAP_DPI       140
#define AAP_UI_MARGIN_BOTTOM 120
#define AAP_UI_MARGIN_RIGHT  80
/* sx sy sw sh (crop in the 800x480 stream), dx dy dw dh (on the 1280x480 display).
 * x = 256 leaves the CIC's left arc/menu column visible and centres the picture. */
#define AAP_GEOM_NORMAL     {0, 0, 720, 360, 256, 0,  960, 480}
#define AAP_GEOM_FULLSCREEN {0, 0, 720, 360,   0, 0,  960, 480}   /* same size, no CIC menu */
#define AAP_GEOM_STRETCHED  {0, 0, 720, 360,   0, 0, 1280, 480}   /* full width, distorted */
/* Video lead: PTS = arrival + lead. 50 ms minimizes latency while keeping frame pacing
 * smooth (larger values only add display delay). vlead_ms.txt can override it. */
#define AAP_VLEAD_MS  50
/* cicaa_input(kind, code, value) kinds (plugin -> libcicaa queue) */
#define CICAA_IN_KEY      1   /* code = Android keycode, value 1 down / 0 up */
#define CICAA_IN_REL      2   /* rotary: code 65536, value = signed steps */
#define CICAA_IN_BYEBYE   7   /* Disconnect button: end the AA session properly */
#define CICAA_IN_LOCATION 9   /* code = latitude, value = longitude, CIC units (2^32 = 360 deg) */
#define AAP_GEOM_TXT  AAP_DIR "/geom.txt"           /* "sx sy sw sh dx dy dw dh": overrides the built-in geometry */
#define AAP_VIDEO_TXT AAP_DIR "/video.txt"          /* "margin_w margin_h [dpi]" asked from the phone */
#define AAP_DRIVER_TXT AAP_DIR "/driver.txt"        /* "left" (default) or "right": driver seat */
#define AAP_GPS_TXT   AAP_DIR "/gps.txt"            /* "off": do not send the CIC position to the phone */
/* Auto-open: a plugged-in Android phone runs Connect by itself. */
#define AAP_AUTOOPEN_TXT AAP_DIR "/autoopen.txt"    /* "off": auto-open off */
#define AAP_AUTOOPEN_RUN AAP_DIR "/autoopen.run"    /* exists during an automatic start; at boot = auto-open off */
#define AAP_AUTOOPEN_DELAY_S 20                     /* watcher starts this long after plugin create */
#define AAP_CPL_ROUTE "/dev/shmem/cpl.route"        /* exists while CarPlay (CPPlugin) holds the video route */
#endif
