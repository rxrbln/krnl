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

## Graphical terminal

Set `pine_gui` to `1` at the bundled U-Boot prompt, then run `boot`. The
`pine.gui=1` kernel argument hands U-Boot's HDMI framebuffer to `gpu-srv` and
starts `term`. The terminal uses the USB keyboard and runs `sh` on a PTY.
Look for the `krnl term` title and the `$` prompt. Booting without the option
uses the text console.

Press Space during the U-Boot countdown to stop at its `=>` prompt. If HDMI
stays blank after `reboot`, power-cycle the board to get the U-Boot screen.

## Headphone playback

Set `pine_audio` to `1` before running `boot` in the bundled U-Boot, or add
`pine.audio=1` to the kernel command line. This enables the 3.5 mm output
through the A64 codec. `snd-srv` reports `drv=sun50i-a64-headphone` in
`/dev/snd/controlC0`. Use `aplay` with a WAV file to test stereo playback.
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
`geo_hits` by 5391. The windowed run uses 600 `raster_copies`. With DE2
enabled the fullscreen run adds 600 `direct_frames` and no copies. Each
flip waits for the display to latch its new address before reusing the
old buffer, even when the application does not request vsync. Without DE2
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
Both pixel processors interpolate one color, test depth and write disjoint
sets of tiles. Supported targets are single-sample RGBA8 or BGRA8 UNORM
with optional Z24S8 depth. Stencil survives depth writes. Blending,
application texture sampling, stencil tests and more complex fragment
shaders use the shared software path. Native Vulkan support is unchanged.

The driver batches compatible draws in order. It can retain a cleared
private back buffer across command submissions after copying all input
data. Overlapping host access, software drawing, presentation or release
of an attachment finishes pending work. GPU jobs use private DMA memory.
The kernel can also supply the address of the reserved boot framebuffer.
The driver maps destination pages write-only for the duration of a copy.

Each render pass or copy batch attaches the private address space once.
The driver resets the engines it used and invalidates translations between
jobs. Each render window spans up to 256 by 256 pixels. A single grid of
polygon lists covers the whole native pass. The pixel processors start
with clear values or reload existing pixels for other passes. Two private
BGRA8 back buffers and a depth cache grow on demand. Depth has a 10 MiB
limit. A new clear can replace a retained image without resolving it.
Compatible same-position presents copy pairs of adjacent windows to HDMI
in jobs of up to 512 by 256 pixels, including an overlapping final 16-row
strip at 1080p. Fullscreen native passes can instead write directly into
an aligned, padded DE2 frame of up to 8 MiB, including clear-only tiles. Explicit reads, incompatible
layouts and allocation pressure can require a linear copy on the CPU.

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
