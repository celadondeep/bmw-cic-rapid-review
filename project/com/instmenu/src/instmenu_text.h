/* instmenu_text.h: every text the install menu draws on the CIC's screen, in
 * one place to read them all.
 *
 * Not here: the error codes (instmenu.*) drawn in brackets after a reason,
 * which the log uses too and stay beside the code that gives them; and an
 * install's progress lines (the title and the line under the bar), which the
 * installers write into /tmp/inst_progress (installer/copie_scr.plain.sh,
 * installer/uninstall.plain.sh and each plugin's own installer). Nor the
 * line bottom left (instmenu.c).
 *
 * The font (kChars in instmenu.c) has A-Z, a-z, 0-9 and . , : - % / ( ) _ > ! +
 * and the space; any other character is left blank. */
#ifndef INSTMENU_TEXT_H
#define INSTMENU_TEXT_H

/* every screen */
#define T_TITLE "CIC MMI"
#define T_LOADING                                                              \
  "Loading..." /* while the menu looks for the iDrive controller */

/* the main menu: the line under the title is T_VERSION, " - " and one of
 * T_SUPPORT_* */
#define T_VERSION "v" IM_VERSION
#define T_SUPPORT_YES "CIC Supported"  /* codingtool reads REMOTE_HMI aktiv */
#define T_SUPPORT_NO "CIC Unsupported" /* codingtool reads another value, or CarPlay has no profile for the HmiMain build */
#define T_SUPPORT_UNKNOWN                                                      \
  "CIC Unsupported" /* no codingtool, or an answer it does not give */
#define T_INSTALL_BOTH "Install both"
#define T_UPDATE_BOTH "Update both" /* both plugins are on the CIC */
#define T_INSTALL_CPL "Install CarPlay"
#define T_UPDATE_CPL "Update CarPlay"
#define T_INSTALL_AA "Install Android Auto"
#define T_UPDATE_AA "Update Android Auto"
#define T_UNINSTALL_CPL "Uninstall CarPlay" /* also the title of its question  \
                                             */
#define T_UNINSTALL_AA "Uninstall Android Auto"
#define T_CONFIG "Config"
#define T_CLOSE "Close"

/* Uninstall's question */
#define T_BACK "Back"
#define T_UNINSTALL "Uninstall"

/* Config (title T_CONFIG; the switches only when CarPlay is on the CIC or the stick) */
#define T_AUTOOPEN_ON "Auto-open: ON"
#define T_AUTOOPEN_OFF "Auto-open: OFF"
#define T_NOSVS_ON "nosvs.on: ON"
#define T_NOSVS_OFF "nosvs.on: OFF"
#define T_DRIVE_LHD "Drive side: LHD" /* what CarPlay tells the phone: left-hand drive */
#define T_DRIVE_RHD "Drive side: RHD" /* right-hand drive */
#define T_EXTRACT_FS0 "Extract FS0" /* also the title of its screen */

/* a switch that could not be changed: title the switch's name, then
 * T_TOGGLE_FAILED, then the reason */
#define T_AUTOOPEN "Auto-open"
#define T_NOSVS "nosvs.on"
#define T_DRIVE "Drive side"
#define T_TOGGLE_FAILED "Toggle failed"
#define T_PATH_TOO_LONG "Path too long"
#define T_CREATE_ON_CIC "Cannot create %s on CIC" /* %s: the switch's file */
#define T_REMOVE_ON_CIC "Cannot remove %s on CIC"
#define T_CREATE_ON_STICK "Cannot create %s on stick"
#define T_REMOVE_ON_STICK "Cannot remove %s on stick"
#define T_WRITE_ON_CIC "Cannot write %s on CIC"
#define T_WRITE_ON_STICK "Cannot write %s on stick"
#define T_NO_CPLSET "Cannot create CPLSET on stick"

/* Close after a switch on the CIC was changed: the question */
#define T_RESTART_TITLE "Restart CIC"
#define T_RESTART_NOW "Restart now"
#define T_RESTART_LATER "Later"

/* the menu's last screen when nothing is installed, after Close */
#define T_NOTHING_CHANGED "Nothing changed"
#define T_SAVED_ON_STICK "Saved on the stick" /* CarPlay not installed yet: its install takes them */
#define T_APPLIES_LATER "Applies after the next restart" /* Later, or no answer */
#define T_NOTHING_INSTALLED                                                    \
  "Nothing installed" /* also over the reason when the menu cannot run */
#define T_RESTARTING "Restarting CIC"

/* the menu cannot run: T_NOTHING_INSTALLED, then one of these with its code */
#define T_HMI_NOT_FOUND "HmiMain not found"
#define T_HMI_NO_ACCESS "No access to HmiMain"
#define T_HMI_UNKNOWN "Unknown HmiMain"
#define T_CTRL_NOT_FOUND "iDrive controller not found"
#define T_CTRL_BUSY "iDrive controller busy"
#define T_CTRL_CANNOT_READ "Cannot read the iDrive controller"
#define T_CTRL_LOST "iDrive controller lost"
#define T_CANNOT_START "Cannot start the installer"

/* an install's progress: the line over the bar */
#define T_INSTALLING "Installing..."
#define T_UPDATING "Updating..."
#define T_UNINSTALLING "Uninstalling..."
#define T_INSTALL_FAILED "Install failed"
#define T_UPDATE_FAILED "Update failed"
#define T_UNINSTALL_FAILED "Uninstall failed"
#define T_DONE "Done"
#define T_STARTING                                                             \
  "Starting" /* under the bar until the installer writes its first line */

/* bottom right: the copy of the plugins' logs to the stick */
#define T_LOGS_COPYING "Copying logs"
#define T_LOGS_COPIED "Logs copied (%d)" /* %d: how many */
#define T_LOGS_NONE "No new logs"
#define T_LOGS_FAILED "Log copy failed"

/* Extract FS0 */
#define T_COPYING "Copying..."
#define T_COPIED "Copied"
#define T_EXTRACT_FAILED "Extract failed"
#define T_FS0_MB_OF "%llu / %llu MB" /* copied / all */
#define T_FS0_MB "%llu MB"           /* copied, the size not known */
#define T_FS0_DONE "%llu MB in CICVER/fs0.img"
#define T_FS0_NO_DIR "No CICVER folder on the stick"
#define T_FS0_OPEN "Cannot open the flash"
#define T_FS0_READ "Cannot read the flash"
#define T_FS0_WRITE "Cannot write to the stick"
#define T_FS0_FULL "Stick full"
#define T_STOPPED "Stopped"

#endif
