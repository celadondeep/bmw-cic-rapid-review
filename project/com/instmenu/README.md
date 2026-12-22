# instmenu: one stick for CarPlay and Android Auto

An install stick that carries both plugins. When it is plugged into the running CIC, a menu comes up on the screen:
turn the iDrive knob to choose **Install both**, **Install CarPlay**, **Install Android Auto**, **Config** or
**Close**, and press to confirm. A progress bar follows each plugin's install, then the CIC restarts once.

Under the title the menu shows the stick's version and **CIC Supported** when the CIC's own `codingtool` reads
`REMOTE_HMI` aktiv (HmiMain loads plugins only then), else **CIC Unsupported** (another value, or no answer from
`codingtool`). The menu only reads the coding; code the CIC as the main README says.

The menu also checks the running HmiMain against the builds CarPlay supports, the way the plugin does (the build
profiles in `cpl/src/plugin/iba_profiles.h`, their code fingerprints read from HmiMain). On a build that is not
among them the menu offers only **Extract FS0** (its flash copy is what adding the build takes, see CarPlay's
README) and **Close**, under **CIC Unsupported**.

A plugin already on the CIC (its `.so` in the flash's `Plugins/` folder; files left on the hard disk alone do not count)
has **Update CarPlay** or **Update Android Auto** instead (its installer replaces only the files that differ; **Update both** when both are there), and **Uninstall CarPlay** or **Uninstall Android Auto**.
Uninstall asks once more, then removes that plugin (flash and hard disk, with its settings and pairing) and restarts
the CIC; the other plugin stays. Logs not yet on the stick are saved to `UNINSTALL/` first.

**Config** offers:

- **Auto-open: ON / OFF** (shown when CarPlay is installed or on the stick) — toggles `/mnt/hbdebug/cpl/autostart.off` (clearing any
  stale `autostart.run` crash marker and `autostart.retry` when enabling) and mirrors it in `CPLSET/autostart.off` on the stick.
- **nosvs.on: ON / OFF** (shown as Auto-open) — toggles `/mnt/hbdebug/cpl/nosvs.on` and mirrors it in `CPLSET/` on
  the stick.
- **Drive side: LHD / RHD** (shown as Auto-open) — the side CarPlay tells the phone the driver sits on: writes
  `/mnt/hbdebug/cpl/drive.txt` (`0` LHD, `1` RHD) and the same in `CPLSET/drive.txt` on the stick, whose copy CarPlay's
  install puts on the CIC.
- **Extract FS0** — raw copy of `/dev/fs0` to `CICVER/` on the stick (no restart).

The switches apply from the next CIC start: **Close** after changing one on the CIC asks **Restart now** or **Later**.
Before CarPlay is installed they are set on the stick only, and CarPlay's install takes them (no restart of its own);
**Close** with nothing changed just says so.

Every text the menu shows is in `src/instmenu_text.h`.

Nothing of the menu is installed. While it is on screen the BMW screen behind it does not react to the
knob or the buttons around it; the knob goes back to normal when the menu closes, and at the
latest when the CIC restarts. If the menu cannot find the iDrive controller, it says so and installs nothing.

Each plugin is installed by its own stick's installer, unchanged, so the result is the same as with the separate
sticks.

## Use

Copy the install stick's files to the root of a FAT32 stick. Plug it into the glove box USB port after the CIC has
fully started.

Reports on the stick: `INSTALL.TXT` (the menu's launcher and uninstall), `INSTMENU.TXT` (the menu), `CPLINSTALL.TXT` and
`AAINSTALL.TXT` (each plugin's installer).

Licence: PolyForm Noncommercial 1.0.0 (`LICENSE.md`, `NOTICE.md`).
