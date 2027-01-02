# Intel HEVC decode

On Kaby Lake HD Graphics 620 (`8086:5916`), boot with `intel.vcs=1` and
check for `vcs=up` in `/dev/fb0/ctl`. Applications should check
`kDrmCapHevc` before opening a [video session](video.md). HEVC uses HCP
on the same video engine as [H.264](intel-h264.md). The CPU parses the
headers. The engine decodes the slice data into Y-tiled NV12 or P010 surfaces.
The driver can detile the result for readback or use the render engine
for XRGB presentation.

The Intel path accepts progressive Main and Main 10 (8- or 10-bit 4:2:0) with a single temporal
layer and one independent slice per Annex B access unit. Start with
SPS, PPS and an IDR. The shared parser supports I, P and B pictures,
explicit short-term reference sets with up to six references, weighted
prediction, temporal motion vector prediction, SAO and wavefront coding.
It excludes tiles, custom scaling lists, long-term references and open
GOP random access pictures. For 10-bit input, check
`kDrmCapHevcP010` and set `kVideoAllowP010` on each submission. The
C++ client does this automatically. Readback preserves all ten bits in
the upper bits of little-endian words. XRGB presentation rounds after
the colour matrix and does not perform HDR tone mapping.

## Verification

Run the host packet tests with a C++20 compiler and FFmpeg with libx265.
The optional directory retains the clips and their NV12 and P010 references.

```sh
sh gpu/drivers/intel-gen8/test/run_hevc.sh /tmp/hevc
```

Use the AUD-delimited clips with the existing video client on the target.

```sh
h264dec main.hevc main.hw
h264dec fade.hevc fade.hw
h264dec main10.hevc main10.hw
h264dec main.hevc --display
h264dec main.hevc
```

The [videoplay probe](../tests/videoplay/README.md) also accepts
`videoplay --hardware main.hevc 0` and MP4 files with HEVC configuration
records. Run `sh tests/videoplay/test-hardware.sh` to compare software
decodes of the original and converted samples.

Compare all 40 frames per clip with `cmp main.hw main.nv12`,
`cmp fade.hw fade.nv12` and `cmp main10.hw main10.p010le`. All contain
I, P and B pictures with an IDR reset. The clips exercise cropping,
weighted prediction and wavefront entry points. Running without an output file measures decode
with the pictures discarded. Fence completion alone does not establish
pixel correctness.

## Specifications

* [Intel Kaby Lake PRM](https://www.intel.com/content/www/us/en/docs/graphics-for-linux/developer-reference/1-0/kaby-lake.html),
  volume 2a (HCP commands), volume 2c (fuse mirrors) and volume 10
  (long-format command order and buffer sizes).
* [ITU-T H.265](https://www.itu.int/rec/T-REC-H.265-202108-S),
  sections 7.3.6 and 7.4.7 (slice headers and weighting) and 8.3.4
  (reference list construction).
