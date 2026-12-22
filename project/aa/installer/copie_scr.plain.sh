#!/bin/ksh
# AAPlugin installer for the BMW CIC HIGH. Runs from the USB stick at CIC boot
# (the CIC executes /fs/usb0/copie_scr.sh, encoded, when the stick is plugged
# in after the CIC has fully started; a stick already in at boot is not run).
#
#  1. Copies existing AAPlugin logs from the CIC to the stick (AALOGS/) and
#     deletes them from the CIC.
#  2. Installs every file that differs from the stick payload (AAP/):
#       HDD   /mnt/hbdebug/aap : libcicaa.so cicaalive dspload hu.crt hu.key
#                                dvd_dm642_aa.bin (patched from the car's own DSP image)
#       flash /mnt/EFS_RO/Hmi/data/ro/Plugins/AAP : AAPlugin.so .xml .manifest
#       alt   /mnt/hbuser/*/ro/Plugins/AAP (if present) : AAPlugin.xml .manifest
#  3. Removes the old development plugin (Plugins/CMD with CicMenuDemo.so),
#     backing it up to the stick (AALEGACY/).
#  4. Reboots the CIC only if something changed (so it never loops).
# Its own report goes to the stick only: AAINSTALL.TXT.
# Progress is shown on the CIC screen by AAP/aapsplash (independent of the HMI,
# shows its own layer-manager displayable); it reads /tmp/aap_progress and quits on its own.
PATH=/bin:/usr/bin:/sbin:/usr/sbin:/opt/bin:/mnt/EFS_RO/opt/bin:/mnt/EFS_RO/bin:/proc/boot
export PATH
umask 022
USB=/fs/usb0
PAY="$USB/AAP"
LOG="$USB/AAINSTALL.TXT"
DIR=/mnt/hbdebug/aap
PLUG=/mnt/EFS_RO/Hmi/data/ro/Plugins
TARGET="$PLUG/AAP"
LEGACY="$PLUG/CMD"
V=/tmp/aap_dspload
[ -d "$PAY" ] || exit 0
echo "AAPlugin installer @VERSION@" > "$LOG" || exit 80
exec >> "$LOG" 2>&1
flush() { /bin/sync 2>/dev/null; sync 2>/dev/null; }
prog() { echo "$*" > /tmp/aap_progress; }
# Any exit with an error code shows it on screen (the splash then quits by itself).
trap 'RC=$?; if [ "$RC" != 0 ]; then prog "ERR ERROR $RC - SEE AAINSTALL.TXT"; sleep 3; fi; flush' EXIT
date 2>/dev/null
prog "2 STARTING"
if [ -f "$PAY/aapsplash" ]; then
 cp "$PAY/aapsplash" /tmp/aapsplash && chmod 755 /tmp/aapsplash && { LD_LIBRARY_PATH=/usr/lib:/lib:/lib/dll:/proc/boot:$LD_LIBRARY_PATH /tmp/aapsplash </dev/null >/dev/null 2>&1 & echo "SPLASH_STARTED"; }
fi

# ---- 1. logs CIC -> stick ----
prog "5 SAVING LOGS"
if [ -d "$DIR/logs" ]; then
 mkdir -p "$USB/AALOGS"
 for F in "$DIR"/logs/*; do
  [ -f "$F" ] || continue
  B=${F##*/}
  cp "$F" "$USB/AALOGS/$B" && rm -f "$F" && echo "LOG_COPIED $B"
 done
fi

# ---- helper tool (byte compare, DSP patch, reboot) from the stick ----
cp "$PAY/dspload" "$V" && chmod 755 "$V" || { echo NO_HELPER; flush; exit 81; }
"$V" verify "$V" "$PAY/dspload" || { echo HELPER_BAD; flush; exit 81; }
CHANGED=0
prog "10 CHECKING FILES"
# inst SRC DST MODE: copy only if different, verify, atomic rename
inst() {
 if "$V" verify "$2" "$1"; then echo "SAME $2"; return 0; fi
 cp "$1" "$2.new" || { echo "CP_FAIL $2"; return 1; }
 "$V" verify "$2.new" "$1" || { echo "VERIFY_FAIL $2"; rm -f "$2.new"; return 1; }
 chmod "$3" "$2.new"
 mv -f "$2.new" "$2" || { echo "MV_FAIL $2"; return 1; }
 "$V" verify "$2" "$1" || { echo "FINAL_FAIL $2"; return 1; }
 echo "INSTALLED $2"; CHANGED=1
}

# ---- 2a. HDD files ----
mkdir -p "$DIR" || { echo NO_HDD_DIR; flush; exit 82; }
prog "20 INSTALLING LIBCICAA"
inst "$PAY/libcicaa.so" "$DIR/libcicaa.so" 644 || { flush; exit 82; }
prog "30 INSTALLING CICAALIVE"
inst "$PAY/cicaalive" "$DIR/cicaalive" 755 || { flush; exit 82; }
inst "$PAY/dspload" "$DIR/dspload" 755 || { flush; exit 82; }
if [ -f "$USB/AAHU.CRT" ] && [ -f "$USB/AAHU.KEY" ]; then
 inst "$USB/AAHU.CRT" "$DIR/hu.crt" 600 || { flush; exit 82; }
 inst "$USB/AAHU.KEY" "$DIR/hu.key" 600 || { flush; exit 82; }
elif [ ! -f "$DIR/hu.crt" ]; then
 echo "WARNING no AAHU.CRT/AAHU.KEY on the stick and none installed: Android Auto will not connect"
fi
# Optional settings from the stick root (geom.txt, keymap.txt, vlead_ms.txt,
# video.txt, driver.txt, gps.txt, any letter case).
# File on the stick -> installed; not on the stick (or first word "default") -> the
# copy on the CIC is removed and the built-in default applies.
# geom.txt overrides the built-in geometry (Zoom Mode button) when present.
# Settings are read at each AA start: they never trigger a reboot.
for N in geom keymap vlead_ms video driver gps fullscreen; do
 typeset -u U=$N
 F=
 for S in "$USB/$N.txt" "$USB/$N.TXT" "$USB/$U.TXT"; do
  [ -f "$S" ] && { F=$S; break; }
 done
 if [ -z "$F" ]; then
  [ -f "$DIR/$N.txt" ] && { rm -f "$DIR/$N.txt"; echo "SETTING_REMOVED $N.txt (not on stick -> built-in default)"; }
  continue
 fi
 read W < "$F"
 case "$W" in
 default*) rm -f "$DIR/$N.txt"; echo "SETTING_REMOVED $N.txt"; continue;;
 esac
 if "$V" verify "$DIR/$N.txt" "$F"; then echo "SETTING_SAME $N.txt"
 else cp "$F" "$DIR/$N.txt" && echo "SETTING_INSTALLED $N.txt: $W"; fi
done
for N in geomzoom geomwide; do
 [ -f "$DIR/$N.txt" ] && { rm -f "$DIR/$N.txt"; echo "SETTING_REMOVED $N.txt (geometry is built in)"; }
done
prog "45 PATCHING DSP"
# DSP image: always rebuilt from the car's own copy, installed only if different
# Unknown image: copy the car's DSP image to the stick (AADUMP/) so support can be added.
dump() {   # dump SRC NAME PCT LABEL: copy to the stick once, keep an existing copy
 mkdir -p "$USB/AADUMP"
 if [ -f "$USB/AADUMP/$2" ]; then echo "DUMP_EXISTS AADUMP/$2"; return 0; fi
 # copy in the background and show the MB written so far on the splash
 cp "$1" "$USB/AADUMP/$2.part" & CP=$!
 DP="$3"; DL="$4"; DF="$USB/AADUMP/$2.part"
 TOT=$(set -- $(ls -l "$1" 2>/dev/null); echo "$5"); echo "DUMP_SIZE $1 ${TOT:-?}"
 while kill -0 $CP 2>/dev/null; do
  SZ=$(set -- $(ls -l "$DF" 2>/dev/null); echo "$5")
  if [ -n "$SZ" ] && [ -n "$DL" ]; then
   if [ "${TOT:-0}" -gt 0 ]; then   # bar from DP to DP+19 % while copying
    prog "$(( DP + SZ * 19 / TOT )) $DL $(( SZ / 1048576 ))/$(( TOT / 1048576 )) MB"
   else prog "$DP $DL $(( SZ / 1048576 )) MB"; fi
  fi
  sleep 2
 done
 wait $CP && CPRC=0 || CPRC=1
 if [ "$CPRC" = 0 ] && mv -f "$USB/AADUMP/$2.part" "$USB/AADUMP/$2"; then
  echo "DUMP_COPIED $1 -> AADUMP/$2"; ls -l "$USB/AADUMP/$2"
 else rm -f "$USB/AADUMP/$2.part"; echo "DUMP_FAILED $1 (stick full?)"; fi
 flush
}
if ! "$V" patch /tmp/aap_dsp.bin; then
 echo DSP_PATCH_FAILED_UNKNOWN_DSP_IMAGE
 prog "46 COPYING DSP IMAGE TO USB"
 dump /mnt/EFS_RO/DSP/DM642/dvd_dm642.bin dvd_dm642.bin 46 "COPYING DSP IMAGE"
 flush; exit 83
fi
inst /tmp/aap_dsp.bin "$DIR/dvd_dm642_aa.bin" 644 || { flush; exit 83; }
rm -f /tmp/aap_dsp.bin

# ---- 2a'. flash copy for HmiMain support: always (once per stick, an existing copy is kept).
# HmiMain is not a file on the CIC (it lives in the second boot image), so the raw flash
# is copied (read only): tools/hmi_profile.py --extract fs0.img HmiMain
# hmi_profile.txt (written by the plugin) says which profile matched at its last run.
[ -f "$DIR/hmi_profile.txt" ] && { read HP < "$DIR/hmi_profile.txt"; echo "HMI_PROFILE $HP"; }
# Slow (minutes): only when the stick asks for it with an AAP/dumpflash file.
if [ -f "$PAY/dumpflash" ]; then
 prog "50 COPYING FLASH TO USB"
 dump /dev/fs0 fs0.img 50 "COPYING FLASH"
fi

# ---- 2b. plugin on flash ----
prog "70 INSTALLING PLUGIN"
PCHG=0
for S in so xml manifest; do "$V" verify "$TARGET/AAPlugin.$S" "$PAY/AAPlugin.$S" || PCHG=1; done
LCHG=0
[ -f "$LEGACY/CicMenuDemo.so" ] && LCHG=1
if [ "$PCHG" = 1 ] || [ "$LCHG" = 1 ]; then
 if [ "$LCHG" = 1 ]; then
  mkdir -p "$USB/AALEGACY"
  cp "$LEGACY"/* "$USB/AALEGACY/" || { echo LEGACY_BACKUP_FAILED_NO_CHANGE; flush; exit 84; }
  echo "LEGACY_BACKED_UP"
 fi
 flush
 mount -uw /mnt/EFS_RO || mount -u -w /dev/fs0p3 /mnt/EFS_RO || { echo REMOUNT_RW_FAIL_NO_CHANGE; flush; exit 85; }
 OK=1
 if [ "$PCHG" = 1 ]; then
  mkdir -p "$TARGET" || OK=0
  for S in so xml manifest; do
   [ "$OK" = 1 ] || break
   cp "$PAY/AAPlugin.$S" "$TARGET/.AAPlugin.$S.new" && "$V" verify "$TARGET/.AAPlugin.$S.new" "$PAY/AAPlugin.$S" || OK=0
  done
  if [ "$OK" = 1 ]; then
   for S in so xml manifest; do
    chmod 555 "$TARGET/.AAPlugin.$S.new"
    mv -f "$TARGET/.AAPlugin.$S.new" "$TARGET/AAPlugin.$S" && "$V" verify "$TARGET/AAPlugin.$S" "$PAY/AAPlugin.$S" || OK=0
   done
  fi
  rm -f "$TARGET"/.AAPlugin.*.new
 fi
 if [ "$OK" = 1 ] && [ "$LCHG" = 1 ]; then
  rm -f "$LEGACY"/* && rmdir "$LEGACY" && echo "LEGACY_REMOVED" || echo "LEGACY_REMOVE_FAILED"
 fi
 flush; mount -ur /mnt/EFS_RO || mount -u -r /dev/fs0p3 /mnt/EFS_RO; flush
 if [ "$OK" != 1 ]; then echo "PLUGIN_WRITE_FAILED (old files left in place)"; ls -l "$TARGET"; flush; exit 86; fi
 echo PLUGIN_INSTALLED; CHANGED=1
else
 echo PLUGIN_SAME
fi
# ---- 2c. alternative HmiMain from /mnt/hbuser (e.g. F30 Rev 76617, run with
# -ro=/mnt/hbuser/f30/ro): it reads plugin manifests from its own ro/Plugins.
# The manifest points to the flash .so, so only .xml/.manifest are needed.
# Skipped when that folder does not exist.
for ALT in /mnt/hbuser/*/ro/Plugins; do
 [ -d "$ALT" ] || continue
 mkdir -p "$ALT/AAP" || { echo "ALT_DIR_FAIL $ALT"; continue; }
 for S in xml manifest; do inst "$PAY/AAPlugin.$S" "$ALT/AAP/AAPlugin.$S" 644; done
 ls -l "$ALT/AAP"
done
ls -l "$TARGET" "$DIR"
flush
if [ "$CHANGED" = 1 ]; then
 echo "INSTALLED_REBOOTING"
 prog "100 DONE - RESTARTING CIC"
 sleep 4
 flush
 "$DIR/dspload" sysreboot
else
 echo "UP_TO_DATE_NO_REBOOT"
 prog "100 ALREADY UP TO DATE"
fi
flush
exit 0
