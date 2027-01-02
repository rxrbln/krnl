# Video playback checks

The test player decodes silent video through the shared software media API and
presents frames at their original size through SDL and DRM. VP9 uses krnl's
native decoder by default. With `--hardware` the player submits H.264 or
VP9 (profile 0 or 10-bit profile 2) access units to a DRM decoder and requests
XRGB presentation. With `--overlay` it asks the driver
to present the native image directly. Both modes report an error if the
device cannot handle the request.

## Build

Build an AArch64 kernel with the full Rivr toolset and put Clang, Clang++
and LLD on PATH. From the repository root run

```sh
tests/videoplay/build.sh
```

The script uses the existing AArch64 libraries and writes
`build/aarch64/videoplay/videoplay`. The default build needs no external codec
library or source downloads.

## Run

Use short clips up to 16 MiB with one displayed picture per video packet.
The player reads the entire clip before starting the timer. The argument
after the filename sets a fixed frame rate from 1 to 240. Omit it for 30 FPS or use
zero to measure unpaced playback. The player ignores audio and variable frame
timing.

```sh
videoplay motion.webm
videoplay motion.ivf 0
videoplay --hardware motion.mp4
videoplay --hardware motion.h264 0
videoplay --hardware motion.webm 0
videoplay --overlay motion.mp4
```

All modes report frame count, elapsed time including pacing and missed
deadlines. Software mode also reports decode time, draw time and a sampled
RGBA fingerprint. Hardware mode reports submission and presentation times.
Presentation time includes synchronization with the display. With
`--hardware` the player can write to the primary scanout if a back buffer
is unavailable and DRM permissions allow it. Playback is silent, and a fingerprint alone cannot establish
correctness.

## Host checks

Use a C++20 compiler and FFmpeg with the H.264 and VP9 encoders enabled.
The H.264 test checks MP4 and Annex B framing by comparing the resulting
decoded NV12 images. Pass extra clips as arguments to test other inputs.
The VP9 hardware input test exercises IVF packets, superframes, hidden
references, repeated pictures and queue retries on a mock backend.
The VP9 software test uses FFmpeg to generate WebM fixtures and reference YUV planes.
It compares every output pixel from the native decoder and repeats the
first frame after a reset.

```sh
tests/videoplay/test-hardware.sh
tests/videoplay/test-vp9.sh
tests/host/media-test/vp9.sh
```

The generated VP9 clips are under `build/vp9-test/`. To check another
studio-range 8-bit YUV420 clip, pass its path and matrix (`601` or `709`).
