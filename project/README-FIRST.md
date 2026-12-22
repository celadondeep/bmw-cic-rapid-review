# BMW F11 | CIC HIGH CarPlay | Experimental SH-4 build

**Bench test package. Compatibility with your car is still unknown.** Nothing was installed or coded on your vehicle. Keep this folder off the car's USB stick until you have checked compatibility and have a recovery plan.

## Before considering installation

1. Confirm CIC HIGH (Navigation Professional), the exact HmiMain build, its DSP image and REMOTE_HMI status. A wide display or VIN alone cannot verify the running firmware. Compare against the [project's support table](https://github.com/wdijahah/bmw-cic-mmi/tree/0c9c3b160d7c8b5ddc32083ad2b8d2b08844048f/cpl#supported-hmimain-builds). Some listed builds have limited testing. If you already have CICINFO.TXT, the useful fields are the build and DSP image. Keep identifiers, full dumps and keys private.
2. The project requires an authorized MFi identity. This package contains none. Without one on the system, the iPhone will not connect even if the plugin installs. QNX development tools and MFi serve different purposes.
3. For the existing hardware, the intended connection is a data cable to the glovebox USB port. Wireless mode requires a compatible USB Wi-Fi/Bluetooth adapter. This package does not change BMW Bluetooth music source selection.
4. The upstream menu requires iDrive selection for installation. It can write to CIC flash and disk. Stop if support is uncertain or the menu shows CIC Unsupported. The menu's Uninstall action removes settings and pairing too. It is not a guaranteed recovery method if the head unit cannot boot.

## Files

- CIC-F11-CarPlay-SH4-TEST.zip contains the experimental plugin and upstream iDrive menu. The menu displays upstream version 2026.12.16. This is a local build. The menu release defaults to Auto-open ON and a 25 fps cap. Existing settings and crash protection may affect startup.
- CIC-F11-SH4-source.zip contains the patched sources, build adapter, tests, and rebuild notes. The four patches in review/ are already applied.
- logs/ includes build warnings, ELF inspection, ABI results and emulated tests. SHA256SUMS.txt covers the delivered files.

## Changes and evidence

The four patches request a fresh video frame sooner after conversion failures, retry automatic startup after a detected USB service restart, batch wired PCM buffer writes, and synchronize video drop accounting. These changes do not raise the frame cap or guarantee a higher frame rate.

- Five ELF32 little-endian SH-4 files passed the toolchain's static ELF checks. The upstream menu, scripts, five DSP images, firmware and other files (32 in total) match the [menu release](https://github.com/wdijahah/bmw-cic-mmi/releases/tag/2026.12.16) byte for byte.
- Toolchain ABI reference checks matched 796/796 layout values and 1,049/1,049 declarations. These describe the toolchain's reference libraries. The car's own libraries were not examined.
- QEMU SH-4 tests passed 13/13 video cases and 14/14 USB cases. The counter returned 98 for 100 submissions with 2 drops. All 1,280 PCM buffer comparisons matched the reference.
- These tests use selected code paths, mocked hardware and a compatibility library. They do not run the complete plugin on QNX. Installer behavior, real iPhone pairing, sound, sleep/wake, frame rate and latency remain unverified.
- GCC emitted warnings including potential pointer lifetime in FAAD2, possible uninitialized data in Opus and indentation in cicaalive. See logs/build.log. The tests do not rule out problems in those paths.

