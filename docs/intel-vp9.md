# Intel VP9 decode

On Kaby Lake HD 620 (`8086:5916`), boot with `intel.vcs=1`. Check for
`vcs=up` in `/dev/fb0/ctl` and `kDrmCapVp9` in the DRM capabilities.
The Intel backend accepts profile 0 (8-bit) and the 10-bit subset of
profile 2, both 4:2:0. Keep one even frame size and bit depth per session.
The limits are 3840 × 2160 and 1 MiB per coded frame. The parser rejects
12-bit streams. For 10-bit output, check `kDrmCapVp9P010` and set
`kVideoAllowP010` on each submission. The C++ client does this
automatically. Native readback preserves all ten bits in P010. XRGB
presentation rounds after colour conversion without HDR tone mapping.

The [video client](video.md) takes individual coded frames in decode
order. Start with a key frame. Split superframes before submitting them.
A hidden frame updates references without queuing output. A
`show_existing_frame` queues a reference without issuing a decode job.
The driver retains eight reference map entries and a reconstruction
surface. Motion vectors alternate between two buffers in decode order.

The HCP reads the compressed header and tile data from a single BSD
object. The driver supplies segment quantizers, filter levels and four
persistent probability tables. A scratch table protects non-refreshing
frames and holds the fixed intra partition and chroma probabilities.
After the fence, only the transform, coefficient and skip probabilities
from a refreshing intra frame carry over to context zero.

The packet definitions follow the Intel Kaby Lake PRM, volumes 2a and
10, and the [VP9 specification, version 0.7](https://storage.googleapis.com/downloads.webmproject.org/docs/vp9/vp9-bitstream-specification-v0.7-20170222-draft.pdf).
For motion-vector fractions and high-precision bits the HD 620 consumes
the component order in `mv_probs()`. Using the printed offsets in the
PRM stream-in table for bytes 1851–1872 corrupts inter pictures.

## Verification

Run `sh gpu/drivers/intel-gen8/test/run_vp9.sh` on the host for packet
bounds, segment values, probability layout and context transitions.
Run `sh tests/videoplay/test-vp9.sh` for the bitstream and queue tests.

For a hardware comparison, generate a short clip and reference on the host.

```sh
ffmpeg -f lavfi -i testsrc2=size=640x358:rate=30 -frames:v 48 \
    -c:v libvpx-vp9 -frame-parallel 0 -tile-columns 1 -g 24 -f ivf clip.ivf
ffmpeg -i clip.ivf -fps_mode passthrough -pix_fmt nv12 -f rawvideo reference.nv12
```

Run `h264dec clip.ivf output.nv12` on krnl. Check that `vcs_seqno`
advances and `vcs_resets` stays unchanged in `/dev/fb0/ctl`. Compare
the complete packed output with `cmp reference.nv12 output.nv12`.
For profile 2, add `-pix_fmt yuv420p10le -profile:v 2` to the encoder
options, use `-pix_fmt p010le` for the reference and compare the full
P010 files, including both low sample bits.
A completed fence alone does not establish that the pictures are correct.
