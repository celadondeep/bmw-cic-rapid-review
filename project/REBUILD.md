# Rebuild the experimental CarPlay package

Upstream commit 0c9c3b160d7c8b5ddc32083ad2b8d2b08844048f in https://github.com/wdijahah/bmw-cic-mmi
The four patches in review/ are already applied. Submodule references are in versions.txt.

This build used GCC 13.5.0 from https://github.com/ubis/qnx6-sh4-toolchain at 3ccb111e0feb5b37f51cd12d7a3d2bba37b38ef3, using the linux/amd64 image ghcr.io/ubis/qnx6-sh4-toolchain@sha256:a067e151559850ab49dab3365facc3863903de59217d9f2c9d6bb5559770edfd. No QNX Momentics installation was used.

Use a fresh writable source copy at /work/cic-review inside a disposable Linux environment with this toolchain in /opt/qnx6-sh4. Set HOME=/home/cicbuilder, PATH=/opt/qnx6-sh4/bin:$PATH and LC_ALL=C.UTF-8. Create writable /output and $HOME. Run from the source root.

    python3 -u port.py > /output/run.log 2>&1

Check the exit status and the final 'SH-4 build checked' line. port.py adapts build_f11.py to the new tool names, C++ options and PIC runtime. It uses the SDK's timespec, fixes two buffer bounds in the working copy and supplies the asinfo layout via compat.h. See https://qnx.com/developers/docs/6.3.2/neutrino/building/startup.html for the system page reference. DSP payloads are checked against pinned hashes. The output under /output/build is an intermediate standalone installer. Do not use it as the menu edition.

Get the original menu release from https://github.com/wdijahah/bmw-cic-mmi/releases/download/2026.12.16/cic_install-2026.12.16.zip and place it at /output/upstream.zip. Run the following to make a new menu ZIP. The script verifies the upstream hash and checks the five changed files.

    python3 menu.py /output/upstream.zip /output/build/cic_cpl-2026.12.16.zip /output/new-menu.zip

The rapid branch defaults to the 25 fps cap in the command above. To create the separate 30 fps variant from the same binaries, supply the final argument shown below. The packager checks that only the five executables/libraries and the optional FPS setting differ from the pinned upstream menu.

    python3 menu.py /output/upstream.zip /output/build/cic_cpl-2026.12.16.zip /output/rapid-30.zip 30

To benchmark the parser and memory copies on x64, run the following in a Windows MSVC developer shell with the main and first rapid commits available.

    python regression/bench_spans.py

To repeat the SH-4 logic tests, place the toolchain project tree including tools/ and test/ at /toolsrc. Use the same environment with qemu-sh4 and the SH glibc runtime. From the writable source root run the following command and check logs in /output. The video harness checks its embedded source against the production code. Update the snapshots when editing those functions. The script runs the video, span and ring tests at both optimization levels. The ring test links the production writer to in-memory test buffers.

    sh regression/run.sh

Tests exercise selected code with stubs. The build is experimental. See the accompanying README-FIRST.md.

