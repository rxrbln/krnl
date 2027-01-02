# Video in gpu-srv

## C++ client

Include `common/video.h`, link `user/common/video.cc`, and pass an initialized I/O ring to
`video::Decoder`. The ring must outlive the decoder. Each instance owns
one DRM file and closes it and its mappings on destruction. Calling
`open` again closes the previous stream. Use `Codec::H264`, `Codec::Hevc`,
`Codec::Av1`, `Codec::Vp9` or `Codec::Jpeg`. The wrapper opts into all native formats
advertised for the requested codec.

The following example decodes one JPEG into a borrowed native frame.
The callback must consume or copy the pixels before it returns.

```cpp
#include "common/video.h"

int decode_jpeg(abi::IoRing& ring, const void* data, uint32_t bytes,
                void (*consume)(const video::Frame&)) {
    video::Decoder decoder(ring);
    if (int rc = decoder.open(video::Codec::Jpeg)) return rc;
    if (int rc = decoder.submit(data, bytes)) return rc;
    decoder.drain();
    video::Frame frame{};
    int rc;
    do rc = decoder.receive(frame); while (rc == abi::kErrAgain);
    if (!rc) consume(frame);
    return rc;
}
```

For playback, feed complete access units while `can_submit()` is true.
A successful submit copies the input. Retry the same unit on `kErrAgain`.
Receive when the queue is full. At end of input call `drain()` and keep
receiving until `pending()` reaches zero. Calls return zero on success.
A receive returning `kErrAgain` leaves the frame queued. On other errors
close or reopen the stream. See `user/ext2bin/h264dec.cc` for the loop.

* `receive(frame)` lazily allocates a reusable native buffer. The
  `pixels` pointer is valid until the next native receive or close.
* `receive_into(frame, surface)` converts directly to a linear XRGB
  surface. Use `decoder.display_surface()` for a screen-sized buffer
  or import a handle through `decoder.device()`.
  Call `device().page_flip(surface)` to present a scanout-sized target.
* `discard(frame)` retires the picture without transferring pixels.

All three return native metadata, submission sequence and nominal duration
in microseconds. Only native receive supplies a CPU pixel pointer.
`read_xrgb` reads back an RGB surface in bands for testing.

## Device protocol

Open `/dev/dri/card0` once per stream. Use `kGetResources` to discover
`kDrmCapH264`, `kDrmCapHevc`, `kDrmCapAv1`, `kDrmCapVp9` and `kDrmCapJpeg`.
Check `kDrmCapHevcP010`, `kDrmCapVp9P010` and `kDrmCapAv1P010` for 10-bit output and
`kDrmCapAv1Mono` for 8-bit monochrome. The first accepted submission
claims a session and selects the codec. Close to release it. Reopen to
change codec, resolution or native layout. A third concurrent session
gets `kErrBusy`. Each access unit may contain up to 1 MiB.

Submit one access unit at a time in **decode order** using `cs_shm_id`,
`cs_shm_off` and `cs_bytes`. The server takes a private snapshot before
parsing. Reuse the input after the reply.

* `kH264Submit` and `kHevcSubmit` accept Annex B. Begin with SPS, PPS and
  an IDR picture. Include the HEVC VPS if present.
* `kAv1Submit` accepts sized low-overhead OBUs containing one shown frame.
  Begin with a sequence header and key frame. Remove IVF headers first.
  Set `kVideoAllowMono` on each submit to accept monochrome AV1 as Y8.
* `kVp9Submit` accepts one VP9 profile 0 or 10-bit profile 2 coded frame.
  Start with a key frame and keep the same even dimensions throughout the session. Split
  demuxed IVF or WebM packets with `abi::Vp9Packet::split()` from
  `abi/vp9.h`. Submit `data()` and `size()`, then call `next()` after
  each success. Hidden pictures update the reference map and return
  a zero `fence_seq`. They leave `pending()` unchanged. A
  `show_existing_frame` request queues the saved reference without
  decoding it again. See
  [Intel VP9 decode](intel-vp9.md) for the hardware checks.
* `kJpegSubmit` accepts one complete baseline JPEG from SOI through EOI.
  Use `abi::jpeg_size` to split concatenated MJPEG frames.

Set `kVideoAllowP010` on each HEVC, VP9 or AV1 submit if the client accepts
10-bit input. Without that opt-in, 10-bit streams return `kErrNotImpl`.
The bitstream determines the output format. The flag leaves 8-bit 4:2:0 output in NV12.

The submit response gives `fence_seq`, visible dimensions, native output
format in `video_format`, pitch and size, and an outstanding picture count in `handle`.
Feed up to that count to overlap decode and presentation. Both submit and
receive describe the native frame, including when requesting XRGB.

| Native output | `bpp` | `pitch` (bytes) | `size` (bytes) |
| --- | --- | --- | --- |
| NV12 | 12 | width | width × height × 3 / 2 |
| P010 | 24 | width × 2 | width × height × 3 |
| Y8 | 8 | width | width × height |
| YUYV | 16 | width × 2 | width × height × 2 |
| YUV440 | 16 | width | width × height × 2 |
| YUV444 | 24 | width | width × height × 3 |

Y8 contains only luma. YUYV packs 4:2:2 as Y0, Cb, Y1, Cr. Planar
YUV440 and YUV444 store Y, Cb, Cr consecutively with the same pitch.
YUV440 chroma planes have half the luma height.

NV12 and P010 use a full-resolution luma plane followed by interleaved
Cb and Cr at half horizontal and vertical resolution. P010 stores each
10-bit sample in bits 15 through 6 of a little-endian 16-bit word.
The chroma plane starts at `pitch * height` in packed readback.

* For **display order**, call `kVideoReceive` with `handle=0`. The server
  selects the lowest picture order count before the next IDR. It keeps
  the signalled reorder depth buffered until a new IDR or end of stream.
  At EOF set `kVideoDrain` on each receive until all queued pictures
  have been delivered.
* For **decode order**, pass the oldest pending `fence_seq` as `handle`
  and omit `kVideoDrain`. Use one ordering policy throughout the stream.
* A successful receive returns the actual picture's submission sequence,
  visible geometry, packed native size and nominal frame duration in
  microseconds in `handle` (zero when unknown). A full submit queue or
  a receive needing more pictures or hardware time returns `kErrAgain`.
  Close the file on a decoder failure. Reuse waits for a destroy fence.

## Output choices

* For display, set `kVideoXrgb` on receive and put a linear 32-bit VRAM
  surface handle in `x`. Leave the SHM fields zero. One compute dispatch
  reads the decoder's native planes directly and writes opaque
  XRGB into the target, with centred nearest-neighbour scaling and black
  bars to preserve aspect ratio. It uses the VUI range and matrix
  (BT.601, BT.709 or BT.2020 non-constant luminance). Unspecified matrix
  selects BT.709 at 720 lines and above, otherwise BT.601. P010 conversion
  keeps all ten bits through the matrix multiply and rounds to 8-bit
  XRGB. HDR tone mapping and 10-bit scanout are unsupported.
  Use `kPageFlip` with `kPageFlipFlagVsync`. The sample alternates one
  display-sized BO with the boot framebuffer (`x=0`) to fit the visible
  VRAM aperture at 1080p. Without flips it renders directly to the boot
  framebuffer. Both paths enforce the existing scanout access checks.
* For packed native output set `x` to an accessible linear `kGemFlagBuffer`
  handle. GPU copies require a byte pitch divisible by four. For fast CPU
  access enable `pipe3d` then `shm` before opening clients and
  allocate with `kGemFlagBuffer | kGemFlagShm`. CPU-only shared buffers
  use aperture readback. Alternatively leave `x` zero and provide writable
  SHM, or pass zero bytes to discard. Success means all planes are ready.

## RGB to YUV conversion

Check `kDrmCapRgbToYuv` on `kGetResources`. The compute path works
independently of the VCN firmware and decoder sessions. Submit one
`kRgbToYuv` request for a whole surface. A successful reply means the
destination is ready. The source and destination must be distinct,
GPU-accessible linear GEM objects owned by or shared with the caller.

| Request field | Value |
| --- | --- |
| `handle` | Nonzero XRGB8888 or ARGB8888 source surface, alpha ignored |
| `x` | Destination created with `kGemFlagBuffer` |
| `fmt` | Numeric value of any `abi::VideoFormat` |
| `y` | Matrix 1 for BT.709, 5 or 6 for BT.601, 9 for BT.2020 non-constant luminance. 0 or 2 selects BT.709 at 720 lines and above, otherwise BT.601 |
| `flags` | Zero for limited range or `kRgbFullRange` for full range |

The conversion preserves the source dimensions up to 3840×2160.
Subsampled axes must be even. The output uses the native layouts above
with each row rounded up to a multiple of four bytes. Allocate using
that aligned pitch for every plane. The reply gives `width`, `height`,
`video_format`, `pitch`, `bpp` and total `size` including padding.
For CPU access use a GPU-mapped shared buffer with `pipe3d` and `shm`
enabled. CPU-only destinations are unsupported.

The shader averages each chroma footprint before rounding, with no
intermediate surface. P010 uses the original 8-bit RGB input and computes
10-bit YUV directly. Conversion assumes the input already has the desired
transfer function and primaries.

## Sample player

Build the sample with `make ARCH=x86_64 build/x86_64/user/ext2_h264dec.elf`.
Put the binary and inputs on the guest filesystem and run

```sh
echo set pipe3d 1 > /dev/fb0/ctl
echo set shm 1 > /dev/fb0/ctl
h264dec j444.jpg --display
h264dec mono.ivf decoded.gray
h264dec main.hevc --display
h264dec main.ivf --display
h264dec vp9.ivf vp9.nv12
h264dec yuv420p10le.hevc decoded.p010
h264dec yuv420p10le.ivf --display
h264dec pyramid.h264 --display
h264dec pyramid.h264 decoded.nv12
h264dec pyramid.h264 --xrgb display.bgrx
h264dec pyramid.h264 --readback
h264dec pyramid.h264
```

Compare `decoded.nv12` against `pyramid.nv12` and `decoded.p010` against
`yuv420p10le.hevc.p010` with `cmp`. The XRGB dump
reads back the display-sized shader output for testing. The last two
commands measure delivery to memory and decode with output discarded.
The sample loads clips smaller than 16 MiB before timing and expects
four-byte start codes on AVC and HEVC access unit delimiters. HEVC clips
must start with an AUD. AV1 and VP9 clips use IVF. Playback uses nominal VUI
timing or the IVF frame rate and defaults to 30 fps without timing. For a longer test generate a clip with

```sh
ffmpeg -f lavfi -i testsrc2=size=1920x1080:rate=30 -frames:v 300 \
  -c:v libx264 -preset veryfast -profile:v high \
  -x264-params ref=4:bframes=3:aud=1:keyint=60:slices=4:colormatrix=bt709 -f h264 test.h264
```

## Hardware H.264 encoding

Build the example with `make ARCH=x86_64 build/x86_64/user/ext2_h264enc.elf`.
Start gpu-srv with [Intel video](intel-h264.md) enabled by `intel.vcs=1` or use a
fresh Navi 23 boot with `rdna.vcn=1` and the VCN firmware. The example
reads tightly packed 8-bit NV12 (Y, then interleaved UV) and writes an
Annex B elementary stream. The last argument is QP, 1–51, default 26.

```
h264enc 1920 1080 input.nv12 output.h264 26
h264dec output.h264 decoded.nv12
```

Each call produces an independent Main Profile IDR with an access unit
delimiter, SPS and PPS. Width must be a multiple of 16 from 16 to 1920.
Height must be even from 16 to 1088. The hardware sees padded rows and
the SPS specifies the visible crop. No frame rate, container, audio,
inter-frame prediction or bitrate control is provided. A single access
unit is limited to 4 MiB. The decoder has its own 1 MiB input limit,
so large high-detail frames may need a higher QP for local playback.

Use `video::Encoder` in `user/common/video.h` with an initialized ring.
Call `open(width, height)`, fill `input_size()` bytes at `input()`, and
call `encode(packet, size, qp)`. Consume the borrowed packet before the
next encode or close. Both calls return zero on success. The synchronous
interface reuses one client mapping and releases driver scratch after
each completed picture. It does not require a display or DRM master.

At the DRM layer an empty `kH264Encode` request returns the required
height alignment in `handle` or an unsupported-operation error. To encode,
set width, height, x (QP), fmt (NV12) and cs_shm_id/off/bytes. The window
starts with the input pixels followed by exactly `abi::kAvcOutputBytes`
of output capacity. The reply's size is the number of valid output bytes.
The client must leave the mapping untouched until the reply.
