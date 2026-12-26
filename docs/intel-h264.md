# Intel H.264 decode and encode

Build the Intel backend with the shared video core. The sample player also
requires the video client library. No AMD driver changes are required.

On Haswell ULT GT2 (`8086:0a16`) or Kaby Lake (`8086:5916`), add
`intel.vcs=1` to the kernel command line.
Check `/dev/fb0/ctl` for `vcs=up`. The driver probes VCS0 with a fenced
submission before exposing H.264. Other PCI IDs and the default boot path
leave the video engine alone. Haswell requires unswizzled Y tiles and runs
driver-built batches on the legacy GGTT ring. Its video waits poll the status
page. See [hardware H.264 encoding](video.md#hardware-h264-encoding) for
the NV12 input format, independent IDR frames and size limits.

Use `h264dec clip.h264 output.nv12` for packed output, or omit the output
argument to discard frames after decode. The player expects Annex B access
unit delimiters. Compare the raw output against
`ffmpeg -i clip.h264 -pix_fmt nv12 -f rawvideo reference.nv12` with `cmp`.

The shared parser handles progressive 8-bit 4:2:0 AVC. The Intel backend
supports short-term references and up to 64 slices per picture in a 4 KiB
batch. It allocates tiled surfaces and scratch memory on first submission
and releases them on close after checking the fence. Haswell waits for each
picture before returning from submission. Kaby Lake can have one submission
pending while the client drains reordered pictures.
For XRGB output the render engine samples Y-tiled NV12 directly, scales it
and converts colour using the shared video shader. The driver waits for the
compute fence before returning the output buffer. Native NV12 readback
uses CPU detiling. Engine completion
does not report individual bitstream errors.

Run `sh gpu/drivers/intel-gen6/test/run_lost.sh` for Haswell ring recovery
and `sh gpu/drivers/intel-gen6/test/run_video.sh clip.h264` for Haswell
packet tests. Pass an AUD-delimited stream with multiple slices and P and
B pictures to check reference handling.

Run `sh gpu/drivers/intel-gen8/test/run_gen8.sh` for the engine model and
packet tests. Optional arguments are paths to small AUD-delimited H.264
fixtures below 1 MiB each.

Run `sh gpu/drivers/intel-gen8/test/run_video_output.sh` with the shared
core and rivr checkout available. It compiles the shader for Gen7.5 and Gen9 and checks
tile boundaries and output padding with the shader interpreter.
