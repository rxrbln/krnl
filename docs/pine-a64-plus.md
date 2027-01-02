# PINE A64+ first boot

The microSD image boots the PINE A64+ with all four Cortex-A53 cores. It contains
Allwinner SPL, Trusted Firmware-A, U-Boot, krnl, and the board device tree.
Run `cat /proc/cpuinfo` to check how many cores are online.

## Boot with an HDMI KVM

1. Write `krnl-pine-a64-plus.img` to the entire microSD card using a raw disk
   imaging tool. This overwrites the card's existing contents.
2. Connect the KVM's HDMI input and USB keyboard connection to the board. Select
   the board on the KVM before applying power so U-Boot can read display timings.
3. Insert the card and power on. U-Boot starts krnl automatically after a
   three-second countdown. The first krnl screen line reads `krnl on PINE A64+`.
   The shell displays the `krnl$` prompt when ready.

A USB keyboard can interrupt the countdown to reach the U-Boot prompt. Run
`boot` there to try again. Krnl starts the OHCI/EHCI and HID services to feed
USB keyboard input to the console shell, and mirrors shell output to HDMI.
If HDMI remains blank, try connecting a display directly before powering on.

## Using the onboard microSD card

The onboard socket uses the Allwinner MMC0 controller and appears as
`/dev/blk0`. Its number stays reserved while the socket is empty, even
when USB disks are attached. MMC1 (SDIO Wi-Fi) and eMMC are separate.

Check the card and partition listing before choosing a volume. For a
supported filesystem on the first partition, a read-only session looks
like this.

```sh
cat /dev/blk0.ctl
cat /dev/blk0.parts
mount /dev/blk0p1 /sd
ls /sd
umount /sd
```

For a filesystem on the whole card, use `/dev/blk0` instead. Mounts default
to read only. Add `rw` to the mount command for a writable filesystem.
See [mounting filesystems](mounting.md) for supported formats.

### Swapping cards

After krnl boots into RAM you can swap cards without restarting `blk-srv`.
Close open files and unmount all partitions on the card first. Wait for
the unmount to succeed. Removing a mounted card can lose pending writes
and leave the filesystem inconsistent.

The block service checks the active-low PF6 socket switch every 100 ms.
It also uses CMD13 to detect a card that changed between switch samples.
On removal it withdraws the disk and partition paths, ends old opens and
discards the card's cached pages. `cat /dev/blk0.ctl` reports `drv=none`
while the socket is empty. After insertion, check `/dev/blk0.parts` again
before mounting. The service does not automatically mount a filesystem.
Put the boot card back before a cold boot if it supplies U-Boot.

### Transfers and tests

The driver supports byte-addressed and block-addressed SD memory cards.
It negotiates up to four data lines and 50 MHz, and uses internal DMA for
transfers up to 64 KiB. It can fall back to single-block PIO. Partial
writes preserve the rest of the sector. The driver checks programming
status before acknowledging writes and never retries a failed write.
Locked cards and cards reporting write protection are exposed read only.

Run the following from the repository root with a C++20 compiler and
`qemu-system-aarch64` installed. Both tests use the Orange Pi PC SD
controller and disposable sparse images.

```sh
python3 blk/drivers/sunxi-mmc/test/run.py
python3 blk/drivers/sunxi-mmc/test/dma.py
```

The host test in `scripts/test-blk-media.cc` covers cache and open-handle
cleanup across swaps. Physical socket detection and A64 clock timing
need a board test.

## Graphical terminal

Set `pine_gui` to `1` at the bundled U-Boot prompt, then run `boot`. The
`pine.gui=1` kernel argument hands U-Boot's HDMI framebuffer to `gpu-srv` and
starts `term`. The terminal uses the USB keyboard and runs `sh` on a PTY.
Look for the `krnl term` title and the `$` prompt. Booting without the option
uses the text console.

Press Space during the U-Boot countdown to stop at its `=>` prompt. If HDMI
stays blank after `reboot`, power-cycle the board to get the U-Boot screen.

## CPU frequency and temperature

On the stock 816 MHz, 1.10 V boot configuration the four cores share a
clock and voltage rail. Every 100 ms the shared CPU governor estimates
the speed needed by each core from the same counters as `/proc/cpuidle`.
The balanced policy targets 75% utilisation and counts short waits as
busy. The highest request determines the cluster speed, rounded up to
816, 1008 or 1152 MHz. The highest setting uses 1.30 V.
Boost requires a recognized AXP803 supply and calibrated thermal sensors.
At 70 °C the cluster drops to 816 MHz until all sensors are below 62 °C.
Missing or stale samples also limit the clock.

For each DCDC2 voltage step the driver waits for the AXP803 to report
completion and checks the selector. If the regulator still holds the
previous setting, the driver retries one step per ramp.
A failed ramp stops scaling and attempts to restore 1.10 V only after
confirming that the CPU clock is locked at 816 MHz. A failed clock
switch leaves the voltage alone. With `fault=1`, `mv` shows the last
regulator readback at the fault, or zero when it could not be verified.

Read `/proc/cpuidle` for the cluster clock, voltage, hottest sensor in
millidegrees Celsius, busiest-core load, thermal limit and fault flags.
Run `tests/host/pine-power-test/run.sh` to check sequencing and failures
with a simulated regulator, clock and sensors.

## Headphone playback

Set `pine_audio` to `1` before running `boot` in the bundled U-Boot, or add
`pine.audio=1` to the kernel command line. This enables the 3.5 mm output
through the A64 codec. `snd-srv` reports `drv=sun50i-a64-headphone` in
`/dev/snd/controlC0`. Use `play` with any supported audio file to test stereo playback.
The hardware stream uses 48 kHz signed 16-bit stereo PCM. `snd-srv` converts
other supported PCM formats to that stream.

## Mali-400 bring-up

Set `pine_gui` and `pine_mali` to `1` before `boot` in the bundled U-Boot,
or add `pine.gui=1 pine.mali=1` to the kernel command line. The A64 HAL
starts the GPU clock at the device tree's 432 MHz operating point and releases
the GPU bus reset. The Mali-400 driver uses the boot framebuffer for HDMI.

For fullscreen page flips, also set `pine_de2` to `1` or add `pine.de2=1`.
The kernel reserves two frames outside the allocator. At 1920×1080 each
has 1088 rows so the last tile write stays inside the allocation. The
driver checks the inherited mixer, address, format, pitch and register
latch before enabling flips. Look for `scanout_dma=1` and the DE2 message
in the kernel log. An incompatible handoff keeps the fixed framebuffer.
The console keeps its original buffer and returns when the client exits.

The driver checks the Utgard core IDs. It clears two off-screen tiles
with a gap between them and verifies the color and packed depth/stencil
of the two tiles and the untouched gap. Two separate jobs then draw
overlapping triangles. Each job reloads the previous color and packed
depth/stencil, then checks all 256 pixels after writeback.
The driver also verifies attribute fetch, register forwarding, arithmetic,
varying export and a copy with padding and a partial last tile row.
Look for `info=mali400-raster`, `pp=2` and `fb_dma=1` in `/dev/fb0/ctl`
and `vertex processor=1` in `/dev/klog`. The shared software pipe remains
available if hardware verification fails.

To check rendering on a quiet display, run

```sh
glgears --verify
cat /dev/fb0/ctl
glgears 600 --size 1024 768
cat /dev/fb0/ctl
glgears 600
cat /dev/fb0/ctl
glgears 3 --stress 4 --vsync
cat /dev/fb0/ctl
```

The reference check reads pixels explicitly. It should pass all three poses.
For each 600-frame animation on the Pine's 1920×1080 display, expect
`gp_vs` and `pipe_hw` to increase by 5400, `geo_uploads` by nine and
`geo_hits` by 5391. The windowed run uses 600 `raster_copies`. With DE2,
libGL keeps smaller windows in private buffers even when their backing
store has the screen’s pitch and height. Mali copies the retained tiles
into the window rectangle. The fullscreen run adds 600 `direct_frames`
and no copies.

On the first fullscreen swap without vsync, libGL requests two more
frames from the shared DMA pool. At 1080p the two frames use 16,320 KiB.
They stay with the context across swap interval changes and return to
the pool when their last references close and the display is done with
them. A vsync-only context never requests them. Check `scanout_extra`
in `/dev/fb0/ctl` for the current number of extra frames. If contiguous
DMA memory is tight, one extra frame allows fenced flips and none leaves
synchronous double buffering.

With both extra frames, fullscreen swaps without vsync use mailbox
presentation. DE2 can be
displaying one frame and latching a second while a completed third frame
waits in software and Mali draws a fourth. A newer completed frame can
replace only the one waiting in software. The mixer must acknowledge its
pending address before the previous display buffer is reused. Explicit
vsync swaps and display reads drain both slots.

Compare `buffered` and `dropped` in `/dev/fb0/ctl` before and after a run.
The difference between their increases counts the submitted mailbox
frames that reached the display. The `flips` counter also includes
restoring the console. Without DE2
the fullscreen run also uses 600 GPU copies. In both timed runs
`host_vs`, `pipe_sw`, `color_readbacks` and `depth_readbacks` should stay
unchanged. Vertex counters count draws and readback counters count DMA
windows copied to host memory. The driver name remains `boot-fb` because
U-Boot set up the scanout. To test the compiler and input assembly on the
host, run `sh gpu/drivers/mali-400/test/gp_test.sh`.

### Scope of acceleration

The Utgard driver lowers a subset of the shared shader IR to geometry
processor instructions. It handles float attributes, uniforms, vector
arithmetic, dot products, reciprocal and inverse square root, comparisons
and simple conditionals. The CPU assembles indices, stages inputs and
selects provoking attributes for flat shading on a cache miss. Unchanged
inputs and index data stay in the GP DMA buffers. A different batch layout
invalidates the following entries. The GP transforms vertices,
computes lighting, divides by clip W and applies the viewport. Its outputs
feed culling and tile binning directly. Cached programs rebind uniforms
on every draw and are rebuilt if a value used for specialization changes.

The driver propagates attribute bounds through the position expression.
Draws that may need near or far clipping, or whose vertex programs exceed
the GP subset, can use shared vertex processing and hardware rasterization.
The A64 uses the shared raster hook. A textured batch can mix indexed GP
draws with triangles clipped by the shared CPU vertex path. Each varying
selects its own smooth or flat input. The GP writes interleaved values
directly into the pixel processors' input buffer. For a specialized
fragment shader, both geometry paths use the same ordered subset of
the original inputs. The GP fetches only the attributes needed by
position and the selected outputs. Unused slots retain their offsets
and contain zeros. This allows a draw to use the GP after a flat
integer input has been resolved by the shared shader code.

For each used vertex attribute the driver resolves the base address,
stride and last complete element once per draw. It checks each referenced
index against that limit. Instance attributes reuse one element.

A batch can hold up to 240 GP vertex draws. Code and uniforms grow
from the start of a 195 KiB area, with descriptors growing from the end.
Draws can reuse uploaded code within the same submission. A program
that cannot fit in the remaining space uses the shared vertex path.
The startup checks cover both single and multiple outputs. The driver
keeps two compiled variants per varying count. After repeated
failures to prove that perspective draws fit, it periodically retries
that layout. Every draw sent to the GP
still requires a successful check. For recognized projective transforms
the driver checks each packed vertex with a rounding allowance. It
recognizes a homogeneous vector or a three-component position with
implicit W of one. If a separate model transform feeds the projection,
the check evaluates them in order and propagates the first transform's
rounding error through the second. This preserves the relation between
clip-space depth and W that independent attribute ranges can lose.

The shared path reuses indexed vertex storage across draws. A generation
counter keeps previous results out of the next batch. Each shader stage
initializes texture units on first use in the current draw.

The pixel shader compiler tracks each color component through the shared
shader IR. A matching clamped texture modulation can sample the texture,
multiply RGB and handle alpha in the same instruction. A decal stage
retains the previous alpha and interpolates RGB with the sampled alpha.
On CPU-prepared geometry, the compiler can omit a modulation input if
every primary color component is exactly one and the operation has
unit scale. A texture fetch can also feed a uniform multiply directly
when no later instruction needs the original sample. For an in-place
RGB multiply, the scalar unit copies the sampled alpha in parallel.

The pixel compiler also handles power, conditional discard and up to
eight texture units. If ordinary compilation fails, the shared shader
code can resolve branches and bounded loops for one draw. It reads
uniforms and checks flat integer attributes across the full vertex range.
Independent triangles with differing flat values can be retried in
order. The rasterizer proposes a boundary before it writes anything.
The shared service advances only on success and can run the entire
remaining suffix in software. Retries stop after 64 boundaries. A
primitive ID input, a restart before the proposed split, or a split
inside a triangle prevents this optimization.

The limit is eight loop back edges and 512 expanded instructions. A
normalized sample with a uniform positive-zero weight can be omitted
when the sample has no other use and the sampler cannot read a border.
The shared pass can drop the resulting add when the running sum is
known to be nonnegative and can discard an unused constant move.
For both ordinary and specialized draws, an exact FP32 exponent of one
in every written lane lets the compiler replace a power with a move.
It retains channel selection and clamping and leaves precise operations
alone. Cached programs cannot assume a particular uniform value.
The driver can retry a straight-line shader of up to 176 instructions
using per-component register lifetimes. Each fragment program has
room for 768 encoded words within the existing allocation. These limits
allow up to eight active lights in the tested lightmap programs.
The driver never caches draw-specific decisions by shader ID.

The shared vertex path supplies up to four remaining fragment inputs
to Mali. It can also turn aliased points into triangles and supply point
coordinates. Draws with unresolved control flow, excessive register
pressure or unsupported state keep the original shader for software
execution. This accelerates individual draws from GL3 programs. It
does not establish OpenGL 3 conformance.

The driver expands BC1, BC2 and BC3 blocks during upload. Mipmaps occupy
16 by 16 U-interleaved tiles. Ordinary textures in a draw share a 1 MiB
staging bank. A batch can acquire eight extra banks. Frequently used
images can also stay in a 12 MiB cache. Each of its twelve windows is
allocated on demand and holds up to 1 MiB, including the tiled mip chain.
When every suitable range is in use, a draw can still stage its own copy.
Large single-level private RGBA8
and BGRA8 textures can span multiple banks mapped contiguously for Mali.
Four 2 MiB slots and one 4 MiB slot use up to 12 MiB of DMA memory on
demand. After posted work finishes, idle staging banks can become
part of a large texture. The active batch keeps every bank it has
already used. If a later batch needs staging space, a large slot can
be reclaimed after 256 other texture accesses. Pending batches and
posted frames protect these mappings.

The GPU service versions private sampled-only textures and invalidates
the version on writes. A synchronous host blit, including mipmap generation,
revokes the previous version. The next sampler can obtain a fresh version
because the blit retains no writable binding. A texture with a persistent
writable alias remains ineligible. Mutable images require a
byte comparison against an exact snapshot. Pending draws pin their images.
Unused banks and cache windows can be reclaimed for display buffers.

Supported targets are single-sample RGBA8 or BGRA8 UNORM with optional
Z24S8 depth. Stencil survives depth writes. Stencil tests, unsupported
sampler state and fragment shaders that exceed the six hardware registers
can use the shared software path.

Compare counters in `/dev/fb0/ctl` before and after a run. `pp_fs` counts
draws using programmable fragment shaders, `pp_tex` counts draws sampling a texture,
`pp_multi` counts draws sampling multiple textures and `pp_blend` counts
blended draws. These counters overlap. Check `pipe_sw` and the individual
fallback reasons alongside them. `tex_hits` and `tex_fills` count cache
reuse and uploads into the cache. `tex_verified` counts version hits.
`tex_staged_bytes` measures temporary texture storage written outside
the cache, including alignment padding.
`batches`, `windows` and `bin_jobs` count draw groups, rendering submissions
and binning passes. A full-frame submission counts as one window.
`pp_jobs` counts submitted PP jobs, including separate presentation jobs
and startup checks. `mirrored` counts passes that also write the display.
`bin_us` and `pixel_us` measure elapsed host time waiting for binning and
pixel completion. `present_us` measures separate full-frame copies and
overlaps `pixel_us`. Subtract the counters collected before the workload.
`queued` counts independent copy binning jobs and `reused` counts
presentations using the retained copy geometry. The counters overlap.
Check `gp_vs` separately from `pipe_hw` to see how many draws used the GP
for vertex processing.

The driver batches compatible draws in order. It can retain a cleared
private back buffer across command submissions after copying all input
data. Overlapping host access, software drawing, presentation or release
of an attachment finishes pending work. GPU jobs use private DMA memory.
The kernel can also supply the address of the reserved boot framebuffer.
The driver maps destination pages write-only for the duration of a copy.

For compatible private BGRA8 targets, the driver maps page-aligned strips
of color and depth storage into contiguous GPU addresses. One pixel job
covers the frame, with tiles in Hilbert order split between two processors.
The CPU can build the tile list while the GP transforms the vertices.
Binning waits for those positions. The GP can bin an independent copy
rectangle during pixel processing and reuse it until the dimensions change.
Both engines retire before the batch releases its mappings.

If the draw list fills while rendering a private attachment, the driver
can prepare the next list in the second staging set while pixel processing
continues. A separate GP directory maps only the vertex job and the new
staging set. The pixel processors still need vertex positions after
binning. Each staging set holds its own positions and varyings, with
separate ranges for GP and CPU draws. For a shifted tile window, the
driver rebases a copy in the GP scratch buffer and keeps the original
positions intact. The GP can start the next vertex job while the old pixel job
is still pending, including during the last writeback of the preceding
frame. Both must complete before the next binning pass. Only a completed
presentation can flip the display. `posted_splits` counts deferred batches
and `concurrent_vs` counts vertex launches with pixel work outstanding.

For tiled depth storage, partial windows can share a 256 KiB allocation.
Each window starts on a page boundary and includes whole 16-row tiles.
The driver maps each range separately and uses the same offset on readback.
A 1920×1080 pass in row order fits 40 windows in 34 allocations, saving
1.5 MiB. Linear depth strips keep their own allocations.

A full tile stream for a matching private window can use another PP
writeback unit to update the visible rectangle and the retained attachment
in one job. A partial tile stream still needs a separate copy so the
display includes untouched tiles. A window using the scanout buffers
can post this copy and defer the flip until its pixels are ready.
The GPU service defers flushing only
for eligible copy paths, with no queued flip in the way. The draw list
holds up to 240 textured draws and 16,380 positions. Compact programs
share space for 150 maximum-size fragment programs. When GP input or
code storage fills, additional draws can use the shared CPU vertex path
while the PP job still has room. The separate plain triangle path fits
2,940 vertices in the same fixed-size job allocation.

Unsynchronized partial presents can let the CPU prepare the next frame
while Mali completes the current one. The Pine A64 reserves 64 MiB of DMA
memory for scanout, rendering and other devices. The second set of PP
descriptors, varyings and texture staging takes 3 MiB before extra banks.
Live texture snapshots stay pinned through completion. Mappings change
only after the previous submission has retired. The display can rotate
the two reserved scanout buffers and the original framebuffer. The
driver can initialize both scanout buffers with GPU copies when the
layout permits. It preserves pixels outside the window and restores the last image
to the original framebuffer before another display access.
A separate flag tracks queued flips because offset zero selects the
original framebuffer. A video overlay can take over once the last
flip has completed.

When another client needs contiguous display memory, the driver first
finishes pending work. Between batches it can then release the extra
staging buffers, unused geometry inputs and tile stream storage. The
next batch rebuilds those mappings on demand.

`posted` counts asynchronous PP submissions. `posted_us` measures time
before checking their completion, including CPU work. `pixel_us` only
counts time still spent waiting. Neither counter measures GPU cycles.
`window_starts` counts reservations of the scanout pair and
`window_flips` counts completed images queued to the display.
`window_replaced` counts images superseded before they could be queued.

The smaller window path handles other layouts and allocation pressure.
Its render windows are at most 256 by 256 pixels. Same-position copies
can cover two adjacent windows, including an overlapping final strip
at 1080p. Fullscreen native passes can write directly into an aligned,
padded DE2 frame of up to 8 MiB. Explicit reads or incompatible layouts
can require a linear copy on the CPU.

The [A64 manual](https://files.pine64.org/doc/datasheet/pine64/Allwinner_A64_User_Manual_V1.0.pdf)
describes the clock controller. The
[Linux Lima driver](https://github.com/torvalds/linux/tree/master/drivers/gpu/drm/lima)
and [Mesa Lima](https://gitlab.freedesktop.org/mesa/mesa/-/tree/main/src/gallium/drivers/lima)
describe Utgard registers, page tables and rendering jobs.

## Build

Initialize the Rivr submodule and use the normal krnl LLVM tools. Firmware needs
the `aarch64-linux-gnu-` toolchain, standard U-Boot build dependencies including
SWIG and Python ELF tools, and a toolchain for TF-A. The SD image step needs
`mkfs.fat` and `mcopy`.

```sh
git submodule update --init rivr
sh scripts/build-pine-firmware.sh
make ARCH=aarch64 PLATFORM=pine-a64-plus INTERACTIVE=1 pine-sd
```

For a longer countdown, run `PINE_BOOTDELAY=15 sh scripts/build-pine-firmware.sh`
in place of the firmware command above. The delay is in seconds and defaults to
three. Rebuild the SD image after changing it.

The image is `build/aarch64-pine-a64-plus/krnl-pine-a64-plus.img`.
U-Boot initializes the DE2 HDMI output and sets the framebuffer geometry in
the device tree. The FIT enters the kernel at `0x40200000`. The boot script
keeps the relocated device tree within krnl's initial DRAM mapping. Krnl
reserves the framebuffer and uses a non-cacheable mapping to write boot text.

## NFS and booting without a card

U-Boot loads the FIT from SD or over TFTP. Krnl initializes the Allwinner A64
Ethernet MAC and uses the board's RTL8211E RGMII link. The kernel command line
option `nfs=<IPv4-address>:/export` starts the NFSv4.1 service and mounts the
export at `/nfs`. The boot image contains the kernel and the services required
to reach the export. The shell also searches `/nfs/aarch64/bin` for programs.

To publish the normal ARM64 tools to an existing NFS export:

```sh
make ARCH=aarch64 PLATFORM=pine-a64-plus INTERACTIVE=1 NFS_DIR=/path/to/export deploy-nfs
```

For a cold boot without a card, remove the microSD and use a USB OTG A-to-A
data cable to connect the board's upper port to a Linux host running
`sunxi-fel`. Use the lower USB port for the keyboard. Power on the board and
check that `sunxi-fel -l` detects it, then run:

```sh
sh scripts/pine-fel-boot.sh 192.0.2.10:/export
```

The script transfers SPL, U-Boot, and krnl to RAM. The board uses Ethernet to
mount NFS after handoff. Set `PINE_GUI=1` in the host environment for the
graphical terminal. The host must supply the boot firmware again at the next
cold boot. Set `PINE_AUDIO=1` on the host to enable headphone playback.
