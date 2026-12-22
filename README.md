# BMW CIC HIGH | Rapid maintainer review

Private review snapshot of Rapid revision 0fccd41 based on [wdijahah/bmw-cic-mmi](https://github.com/wdijahah/bmw-cic-mmi) at 0c9c3b1. Review the [upstream notices](project/NOTICE). All original licenses apply.

- [Source and dependencies](project/) include the existing MFi implementation. No authentication changes, device identities or credentials are supplied. The separate Android Auto sample key and certificate are omitted.
- [Five patches](patches/) apply in numerical order to the upstream revision. The source already contains these changes.
- [Build instructions](project/REBUILD.md) and [test logs](build/rapid/logs/) are included. Historical PC benchmark revisions live in the original development checkout.
- For an authorized test receiver only. Confirm HmiMain, DSP, coding, stable power and recovery options before installation. Read the [compatibility notes](build/README-FIRST.md). Use only your own authorized provisioning. Never commit keys, certificates, vehicle dumps, VINs or pairing data.
- Test parked. Start with 25 fps. Confirm iPhone connection, audio, microphone, steering wheel controls, iDrive, camera and parking display priority. Stop on any faults. Repeat with 30 fps only after a stable baseline. Report sanitized observations and aggregate timings.

**Experimental SH-4 build.** No on-car tests yet. The [25 fps package](build/rapid/CIC-F11-RAPID-25fps-TEST.zip) is the comparison build. The [30 fps package](build/rapid/CIC-F11-RAPID-30fps-TEST.zip) raises the requested frame cap. Actual throughput depends on the phone and CIC. Neither package includes an MFi identity. Check the [compatibility notes](build/README-FIRST.md) before considering installation.

## What changed in rapid

The [H.264 parser](project/cpl/src/cic/dsp_h264.c) can now borrow one or two spans of a length-prefixed frame. When parameter sets or reserved units separate two useful regions, [video submission](project/cpl/src/cic/video_dsp.c) sends both to the [ring writer](project/cpl/src/cic/dsp_ring.c) without building a temporary frame. The writer copies the optional bootstrap prefix and both regions into a single record before publishing it. Three or more regions still use the copy filter. The shared memory layout, DSP binaries and Annex B conversion are unchanged.

### Measured results

The [x64 benchmark](build/rapid/logs/bench-spans.txt) compares the parser and memory copies for synthetic 16 KiB frames. Values are median nanoseconds over 15 runs per version. The first rapid revision is [31f4769](https://github.com/celadondeep/bmw-cic-f11-carplay/commit/31f476972740962b2e32190a09038c5f84c6719a).

| Input | main | First rapid | Current rapid |
|---|---:|---:|---:|
| IDR | 106.28 | 105.03 | 105.19 |
| SPS + PPS + IDR | 233.03 | 109.02 | 107.48 |
| SEI + SPS + PPS + IDR | 238.55 | 246.53 | 112.86 |

The two-span case took about 54% less time than in the first rapid revision. Actual frame mix and on-car display latency are unknown. The benchmark excludes decoding and device I/O.

- [SH-4 emulation](build/rapid/logs/regression.log) passed 23 video checks, 37,448 synthetic layouts, 74,896 incomplete inputs, and 13,824 ring layouts plus three invalid submissions at both `-Os` and `-O2`. USB, frame counter and PCM checks also passed.
- The combined text size for three SH-4 video object files increased from 12,519 to 13,955 bytes at `-O2`. Both packages retain `-Os` for these files until real hardware timings justify changing the compiler options.
- The 25 fps ZIP differs from [main at dd348d0](https://github.com/celadondeep/bmw-cic-f11-carplay/tree/dd348d001d443341541c11cf8aa79c5cef5f8119) only in CPL/libcicplay.so after extraction. The two rapid packages differ only in CPLSET/maxfps.txt. Both carry the upstream menu version 2026.12.16. Use the [checksums](build/rapid/SHA256SUMS.txt) to identify them.

## Comparing the profiles

For a compatible test unit, compare main and rapid at 25 first. Then compare rapid at 25 and 30 with the same phone, cable and map movements. Check the logged maxFPS offer, ring backlog, dropped frames, slow flips and arrival-to-flip times. The five-second timing line adds counts for successful writes. `trimmed` means one span after edge removal, `split` means two spans, and `copied` means a temporary buffer was used (including Annex B conversion). The remaining successful writes passed through intact. These counts indicate how often each optimization could matter. A higher requested frame rate may increase latency or stutter on a busy decoder. No measured improvement on CIC is claimed.
