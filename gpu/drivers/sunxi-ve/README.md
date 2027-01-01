# H.264 playback on the Allwinner A64

Build the Pine A64+ image with the full Rivr toolset. Then run
`tests/videoplay/build.sh` and copy the player and test clips to the board.
Run `videoplay --hardware motion.mp4` and `videoplay --overlay motion.mp4`
to check both presentation paths.

On a Pine A64+, enable the VE with `pine.ve=1` or `pine.mali=1` in the
kernel command line. The override `pine.ve=0` disables the automatic
enablement. Verify the VE version at boot and the decoded frame count
on close in `/dev/klog`. The A64 backend accepts 8-bit progressive AVC
4:2:0 up to 2048×1088 coded pixels with up to six references and 1 MiB
per access unit. It decodes into linear NV12.

The `--hardware` path uses NEON for XRGB conversion. The `--overlay` path
requires the DE2 mixer, a spare scanout buffer and permission to present
on the primary display. Use a clip matching the screen aspect ratio and
no larger than the screen. The driver alternates two NV12 frames in the
reserved spare at vblank. The mixer switches back to the inherited UI on
decoder close. Check that the console returns after the test.

Use an MP4 with one active SPS and PPS, or an Annex B stream with access
unit delimiters. For example, to generate a short test clip on the host

```sh
ffmpeg -f lavfi -i testsrc2=size=1280x720:rate=30 -frames:v 90 \
    -c:v libx264 -profile:v baseline -x264-params aud=1 motion.mp4
ffmpeg -i motion.mp4 -c:v copy -bsf:v h264_mp4toannexb motion.h264
```

The following host checks use FFmpeg with libx264 and a C++20 compiler.
The first sends the converted samples through krnl's parser and compares
their FFmpeg-decoded NV12 output with the input clip. The second checks
device discovery, simulated command submission, frame ownership and color
conversion. Actual VE decoding still needs a board test.

```sh
tests/videoplay/test-hardware.sh motion.mp4 motion.h264
gpu/drivers/sunxi-ve/test/run.sh motion.h264
```
