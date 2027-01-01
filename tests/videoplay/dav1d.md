# Optional AV1 playback with dav1d

Use this build for AV1 inter frames and 10-bit clips. It selects dav1d for AV1
in the player only. Other codecs and the default player keep their built-in
decoders. The adapter expects one visible picture per temporal unit.

After building the AArch64 image with full Rivr tools, run
`tests/videoplay/build-dav1d.sh`. Install Meson, Ninja, curl, xz and LLVM
(including Clang and LLD) on the host first. The build script fetches the
dav1d 1.5.5 source archive on demand and verifies its SHA-256 before unpacking.
It builds the static library with AArch64 NEON support. Distribute
`build/aarch64/videoplay-dav1d/videoplay` with the accompanying
`COPYING.dav1d` file.

Run `tests/host/media-test/av1.sh` with FFmpeg and libaom installed to
compare 8-bit BT.601 and 10-bit BT.709 output pixel by pixel. This host test
uses a portable dav1d build. Pass an optional IVF clip, matrix and bit depth
to check additional material, for example
`tests/host/media-test/av1.sh sample.ivf 709 10`.
