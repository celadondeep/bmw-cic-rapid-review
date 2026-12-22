#!/bin/ksh
# AAPlugin UNINSTALLER for the BMW CIC HIGH. Runs from the USB stick like the
# installer (/fs/usb0/copie_scr.sh, encoded; plug the stick in after the CIC
# has fully started). Only acts when the stick has the AAPUNINST folder.
#
#  1. Copies AAPlugin logs from the CIC to the stick (AALOGS/).
#  2. Removes the plugin from flash  /mnt/EFS_RO/Hmi/data/ro/Plugins/AAP
#     and from any alt HmiMain       /mnt/hbuser/*/ro/Plugins/AAP
#  3. Removes the HDD folder         /mnt/hbdebug/aap (libs, DSP image, keys, settings)
#  4. Reboots the CIC only if something was removed.
# Report: AAUNINSTALL.TXT on the stick. Nothing else on the CIC is touched.
PATH=/bin:/usr/bin:/sbin:/usr/sbin:/opt/bin:/mnt/EFS_RO/opt/bin:/mnt/EFS_RO/bin:/proc/boot
export PATH
USB=/fs/usb0
MARK="$USB/AAPUNINST"
LOG="$USB/AAUNINSTALL.TXT"
DIR=/mnt/hbdebug/aap
TARGET=/mnt/EFS_RO/Hmi/data/ro/Plugins/AAP
V=/tmp/aap_dspload
[ -d "$MARK" ] || exit 0
echo "AAPlugin uninstaller @VERSION@" > "$LOG" || exit 80
exec >> "$LOG" 2>&1
flush() { /bin/sync 2>/dev/null; sync 2>/dev/null; }
trap 'flush' EXIT
date 2>/dev/null
CHANGED=0

# reboot helper: keep a copy in /tmp before the HDD folder goes away
if [ -f "$DIR/dspload" ]; then cp "$DIR/dspload" "$V" && chmod 755 "$V"
elif [ -f "$MARK/dspload" ]; then cp "$MARK/dspload" "$V" && chmod 755 "$V"; fi

# ---- 1. logs ----
if [ -d "$DIR/logs" ]; then
 mkdir -p "$USB/AALOGS"
 for F in "$DIR"/logs/*; do
  [ -f "$F" ] || continue
  cp "$F" "$USB/AALOGS/${F##*/}" && echo "LOG_COPIED ${F##*/}"
 done
fi
flush

# ---- 2. plugin on flash ----
if [ -d "$TARGET" ]; then
 ls -l "$TARGET"
 mount -uw /mnt/EFS_RO || mount -u -w /dev/fs0p3 /mnt/EFS_RO || { echo REMOUNT_RW_FAIL; flush; exit 85; }
 rm -f "$TARGET"/* "$TARGET"/.AAPlugin.* 2>/dev/null
 rmdir "$TARGET" && { echo "PLUGIN_REMOVED $TARGET"; CHANGED=1; } || echo "PLUGIN_REMOVE_FAILED $TARGET"
 flush; mount -ur /mnt/EFS_RO || mount -u -r /dev/fs0p3 /mnt/EFS_RO; flush
else
 echo "PLUGIN_NOT_PRESENT"
fi
for ALT in /mnt/hbuser/*/ro/Plugins/AAP; do
 [ -d "$ALT" ] || continue
 rm -f "$ALT"/* && rmdir "$ALT" && { echo "ALT_REMOVED $ALT"; CHANGED=1; } || echo "ALT_REMOVE_FAILED $ALT"
done

# ---- 3. HDD folder ----
if [ -d "$DIR" ]; then
 rm -rf "$DIR" && { echo "HDD_REMOVED $DIR"; CHANGED=1; } || echo "HDD_REMOVE_FAILED $DIR"
else
 echo "HDD_NOT_PRESENT"
fi
rm -f /tmp/aap_progress /tmp/aapsplash 2>/dev/null
flush

# ---- 4. reboot ----
if [ "$CHANGED" = 1 ]; then
 echo "UNINSTALLED_REBOOTING"
 flush
 sleep 2
 if [ -x "$V" ]; then "$V" sysreboot
 else echo "NO_REBOOT_HELPER - restart the CIC by hand (hold the volume knob ~30 s)"; fi
else
 echo "NOTHING_TO_REMOVE"
fi
flush
exit 0
