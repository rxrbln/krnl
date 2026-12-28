# AMD RDNA driver

The first hardware target is Navi 23 (PCI `1002:73ff`, tested on an RX 6600 XT).
Navi 33 (PCI `1002:7480`, RX 7600, GC 11.0.2) runs wave32 compute and the
graphics ring; its triangle probe draws on hardware, and the GFX11 draws are
being brought up through the pipe_draw backend.
The driver keeps the boot firmware's 32-bit linear scanout. The GPU executes wave32 compute,
aligned framebuffer fills and copies, and a subset of single-sample graphics
draws. The shared software renderer handles other draws, composition and text. Navi 23 can flip a matching firmware plane.
Navi 23, Raphael and Navi 33 can use the DCN hardware cursor on a matching firmware plane.

## Renoir display

Renoir (PCI `1002:1636`, GFX9) uses the shared display code for DCN 2.1.
The `amd-renoir` driver keeps the UEFI panel timings and supports page
flips and a hardware cursor on a single matching output. It checks the
MMHUB and DCN apertures, plane format and output routing before reserving
cursor images. Other configurations keep the firmware framebuffer.
Hardware 3D requires the graphics firmware described below. Resolution changes remain unsupported.

On a ThinkPad at 1920×1080, check `drv=amd-renoir`, `hw_cursor=1` and
`info=DCN_2.1_scanout` in `/dev/fb0/ctl`. Run `glgears --verify` and
`glgears 8 --vsync` with the window manager stopped. The `flips` count
should increase with `timeouts=00000000` and `hubp_inuse` should return
to the boot framebuffer offset on exit.

### Renoir SDMA 2D

For a diskless x86_64 build, pass
`RENOIR_SDMA_FW=/path/to/amdgpu/renoir_sdma.bin` to make. Use the
uncompressed [linux-firmware image](https://gitlab.com/kernel-firmware/linux-firmware/-/tree/main/amdgpu).
The driver checks `/boot/renoir_sdma.bin` first, then the usual
`/nfs/firmware/amdgpu/` and `/lib/firmware/amdgpu/` directories.
Without firmware, scanout and the hardware cursor still work.

The platform PSP authenticates SDMA0. The driver requests SDMA power
through the Renoir SMU, then tests a fence, a patterned fill, a copy
between different pitches and, when scratch space is available, a
scroll in private memory. Only successful readback enables the raw 2D
hooks. A service restart can reuse a completed PSP load at the expected
addresses. No graphics command processor or shader firmware is needed.

Aligned fills and copies use an SDMA 4.1.2 ring. Overlapping copies
snapshot the source in up to 8 MiB of private VRAM before writing the
destination. Unaligned rectangles, taller surfaces than 2160 rows and
overlaps exceeding the scratch space fall back to the CPU. Each batch
waits for a fence and a timeout disables the queue.

On a 1920×1080 console, the following changes the screen contents.
Check for `sdma=ready`, two additional `sdma_fills`, one `sdma_copies`
and one `sdma_staged` in the second status line. SDMA counters are hex.

```sh
cat /dev/fb0/ctl
echo rect 0 600 128 64 112233 > /dev/fb0/ctl
echo scroll 16 000000 > /dev/fb0/ctl
cat /dev/fb0/ctl
```

### Renoir GFX9 graphics

For diskless boots, build with both `RENOIR_SDMA_FW=/path/to/amdgpu/renoir_sdma.bin`
and `RENOIR_GFX_FW_DIR=/path/to/amdgpu`. The directory must contain uncompressed
`renoir_ce.bin`, `renoir_pfp.bin`, `renoir_me.bin`, `renoir_mec.bin` and
`renoir_rlc.bin`. The firmware stays outside the source tree. The driver
also checks the same runtime firmware directories as SDMA.

The PSP loads the graphics firmware after SDMA. The driver starts MEC before
the graphics ring and checks a scratch register, a fence, triangle coverage
and a filtered texture blit by readback. Look for `gfx9=cp-ready` and
`cp=ready` in `/dev/fb0/ctl`. The driver uses batched PM4 submissions,
wave64 vertex and fragment programs, a single linear or tiled RGBA8 or BGRA8 target,
tiled floating-point depth and 2D textures. Use uncompressed textures and
linear filtering for the Quake ports. Compressed textures, stencil tests
and general mipmapped non-power-of-two sampling are unsupported.

On Renoir the driver switches the known firmware address layout
`0x24000011` to four pipes with 256-byte interleave while the queue is
stopped. Both `gbaddr` and `gbread` must read back `24000042` for
compression. Other layouts retain the uncompressed path. The driver
restores the original registers on shutdown.

[Renoir layouts](../gpu/drivers/amd-gcn/renoir_layout.h) support
single-sample targets up to 8192 pixels per axis, subject to VRAM.
Z-only HTILE uses 8 KiB per 512×256 region, rounded up to 32 KiB
for the whole array. Full depth clears to 1.0 can use a fast clear.
CPU transfers expand depth first and CPU writes reset the bounds.
Stencil stays separate.

Tiled BGRA8 mailbox targets pad both axes to 128 pixels. DCC uses
4 KiB per 512×512 region, rounded up to 64 KiB for the array.
At 1920×1080 this gives 160 KiB of HTILE and 64 KiB of DCC.
The GPU resolves to a linear display buffer with its own pitch.
This requires a 256-byte aligned display pitch up to 65536 bytes,
a 64 KiB aligned framebuffer base and space for two display buffers
of at most 64 MiB each. CPU access to compressed color uses a staging
blit. These calculations do not change the firmware display mode.

Build the hardware test from the repository root with
`make -f gpu/drivers/amd-gcn/test/renoir_metadata.mk` after building the
x86_64 SDK. Run `build/x86_64/renoir_metadata` on krnl at 1920×1080.
Expect 180 passing color and depth checks over 12 frames. Check that
the hexadecimal counters `htile`, `hclear`, `hexpand` and `dcc` in
`/dev/fb0/ctl` advance for depth draws, fast clears, depth expansions
and color draws respectively. They count operations with metadata
enabled, not the compression ratio.

The graphics ring retires a batch at a time. The driver publishes complete
packets after at least 320 dwords or at batch end so rasterization can
overlap CPU work on later draws. Native color and depth clears append
their own shader code to the batch. An SDMA clear still waits for pending
graphics work. The driver skips repeated shader program and primitive
register writes within a batch, but always refreshes per-draw shader
arguments. Only the final fence allows reuse of the batch. Each batch shares shader
uploads and snapshots the vertex and index data it needs in a 2 MiB
private arena. An individual draw must fit in that arena. The hexadecimal
`batches` counter tracks these submissions separately from direct blits.

For direct full-screen swaps with the swap interval disabled, GL tries to
allocate four scanout buffers for mailbox presentation. On Renoir, a
fifth buffer lets GL start the next frame before the server returns the
previous swap result. At most one submission awaits a reply. If the fifth
allocation fails, GL waits for the mailbox response at swap time. DCN latches the queued address at vertical
blank. A newer completed frame can replace a waiting frame while the GPU
renders into a separate buffer. Watch `flips` and `dropped` in
`/dev/fb0/ctl` during `glgears 500`. With only three buffers the client
uses buffered flips without replacement. Explicit vsync still waits.

When SMU12 responds, `gfxclk_mhz`, `gfxmin_mhz`, `gfxmax_mhz` and
`fclk_mhz` report decimal graphics clock, graphics limits and fabric
clock. Clock selection stays under firmware control.

Run `glgears --verify` and check `hw3d=1` and `verify=PASS`. For timedemos,
compare `/dev/fb0/ctl` before and after each run. Require increasing
`pipe_hw` and `sampled`, unchanged zero `pipe_sw` and `draw_sw`, no
`pipe_fail` entries and no faults or timeouts. The native driver rejects
unsupported draws. Check for failures even when a demo prints a frame rate.
The driver reports its draw, blit, clear and texture counters in hexadecimal.

## Hardware cursor

The [DCN driver](../gpu/drivers/amd-rdna/rdna_dcn.cc) checks that exactly one
active linear plane reads the boot framebuffer in VMID 0. It checks the
display memory aperture, viewport, pitch and output routing before claiming
the cursor. Unsupported configurations, an occupied cursor or insufficient
private VRAM leave the window manager on its software path. The cursor
does not require enabling `pipe3d`.

The driver alternates between two 64×64 ARGB8888 images in private VRAM.
Shape updates flush the upload before switching the address. Motion updates
the position, hotspot and fetch timing under the output's cursor lock without
copying pixels into the framebuffer. Both the HUBP fetcher and DPP blender
are disabled on hide or orderly shutdown.

Check `hw_cursor=1` in `cat /dev/fb0/ctl`. With the window manager running,
`cat /dev/wmctl` should report `cursor=hw`. To exercise the display directly
while other pointer writers are idle, run these commands one at a time.

```sh
echo cursor_shape 2 > /dev/fb0/ctl
echo cursor 100 100 1 > /dev/fb0/ctl
echo cursor 0 0 1 > /dev/fb0/ctl
echo cursor_shape 0 > /dev/fb0/ctl
echo cursor 0 0 0 > /dev/fb0/ctl
```

Check the crosshair, clipping at the top left, the switch to an arrow and
the final hide on the physical display. Framebuffer readback excludes the
cursor. Also check movement during page flips and after a server restart.
The [host test](../gpu/drivers/amd-rdna/test/cursor_test.cc) uses simulated
registers and VRAM for all four chips.

On 2026-12-19, JetKVM capture of Navi 23 at 1920×1080 confirmed all four
shapes, movement, edge clipping and hide. Moving the pointer through
`/dev/wmctl` left `redraws` unchanged. Reloading the GPU server removed the
old pointer and the new instance could display it again. With the cursor
visible, `glgears --verify` passed. A shape change and a move during
`glgears 300 --vsync` were visible at 60 fps with no flip timeouts or
framebuffer copies. Raphael and Navi 33 still need physical display checks.

## Startup and ownership

The firmware reader is shared with [GCN](amd-gcn.md). Install uncompressed AMD
firmware in `/nfs/firmware/amdgpu/` or `/lib/firmware/amdgpu/` before starting
`gpu-srv`. For Navi 23 the required files are

```text
dimgrey_cavefish_sos.bin    dimgrey_cavefish_smc.bin
dimgrey_cavefish_sdma.bin   dimgrey_cavefish_rlc.bin
dimgrey_cavefish_ce.bin     dimgrey_cavefish_pfp.bin
dimgrey_cavefish_me.bin     dimgrey_cavefish_mec.bin
```

The probe checks the boot framebuffer bounds, the VMID 0 memory-controller
aperture and the command processor state. All firmware files are parsed before
starting the PSP bootloader. The PSP authenticates the images. On this part the
SMU must start after the table of contents and before trusted memory setup.
RLC autoload completes before the compute queue is started.

The top 32 MiB of the usable CPU-visible range are reserved for firmware. The
queue, its writebacks and the dispatch arena live below that reservation and
above scanout. The server keeps these private regions out of the client buffer
allocator. On restart the driver checks the resident PSP ring address and last
successful autoload fence. It can recover a halted, drained queue with matching
ring and MQD addresses and a disabled doorbell. A busy or unfamiliar device is
left alone.

Read `/dev/fb0/ctl`. A successful probe reports `drv=amd-navi23` and
`info=wave32_compute` after both a queue fence and a shader test with two
partial waves and an out-of-bounds store. Firmware or compute setup failures
leave the boot framebuffer usable. The `info` field shows the failing stage.
The presence of a framebuffer alone does not establish GPU execution.

## Shared execution path

* libGL and Vulkan use the existing GLSL and SPIR-V frontends. The RDNA
  compiler consumes the same validated shader IR as the other backends.
  No graphics API version or extension is enabled by a PCI ID.
* `pipe_compute_host` lets a driver use the server's validated CPU
  buffer ranges independently of graphics memory placement. `pipe_dispatch_supported` checks
  the resolved bindings before submission. A refused dispatch uses the
  software interpreter. An error after submission is returned to the caller.
  Retrying an atomic operation after a fence timeout could apply it twice.
* One synchronous PM4 queue on MEC1 executes the dispatches. The 16 MiB
  arena holds raw descriptors, code and staged bindings. Validated, aligned
  VRAM ranges use direct descriptors. Staged stores are copied back after
  RELEASE_MEM. Identical direct SSBO views may alias. Other writable
  overlaps, oversized staging layouts, unsupported instructions and excessive
  register pressure use the software path. GFX10.3 also handles non-shadow 2D compute gathers
  with IMAGE_GATHER4_LZ, including constant texel offsets.
* `pipe::linear_image` computes level and layer bounds for both the interpreter
  and native lowering. `shader::LinearImages` converts image coordinates to
  checked byte addresses using free storage-buffer slots. It handles 32-bit
  float and integer components and RGBA8 UNORM, UINT and SINT. Atomics require
  R32 integer storage or R32 float exchange. A new layout triggers recompilation.
  On GFX10.3, shaders with packed storage formats outside the raw path can
  use typed buffer loads and stores. Each descriptor covers whole texels of
  the bound view. The shader checks each coordinate before calculating the
  record index, so invalid accesses cannot wrap into the next row or layer.
  In the raw compute path, unbound images read as zero and discard writes.
  Unsupported formats, unbound typed views and insufficient free slots fall back.
* [2D](gpu-2d.md) fills and disjoint copies use small programs built from the
  same IR. The first pixel, pitch and row length must be dword aligned. Other
  areas use the CPU. Streaming framebuffer reads require a write-combined PCI
  mapping and SSE4.1 on x86-64.

## Triangle rasterization and texture sampling

The graphics command processor uses its own ring. Startup checks ring ownership,
sets up the clear-state buffer and draws a triangle into private memory. The
driver checks an inside pixel, an outside pixel and the tiled depth result before
advertising acceleration. Look for `gfx=raster` in `/dev/fb0/ctl`. The `rasters`
and `sampled` fields are hexadecimal counts of completed user draws and the
subset using the texture unit. The probe is excluded. Other draw counters
report direct colour writes (`direct`), compiled vertex programs (`native_vs`),
indexed hardware draws (`indexed`) and direct vertex and index buffer fetches
(`direct_vb`, `direct_ib`). Current attribute values can accompany a direct
vertex stream.

* The server allocates linear buffers and single-sample render, depth and
  storage targets from the visible VRAM heap when available. Shader code,
  queues, descriptors, private depth tiles and firmware stay outside it.
  Sampled textures also prefer CPU-visible VRAM so software draws and
  blits can access them. When that heap fills, allocations can spill into
  GPU-only VRAM where software fallback may fail.
  Host pointers are translated to GPU addresses only for validated ranges.
* A change of fragment program starts a new draw batch even if the target
  format is unchanged. This avoids losing intermittent alpha-tested draws.
* The GFX10.x wave32 vertex compiler shares IR validation, arithmetic,
  constant buffers, flow control and register allocation with compute.
  It supports float attributes and current values, exports homogeneous
  position and one linked varying, and leaves clipping, culling, viewport
  transformation and interpolation to hardware. Eligible resident 16-bit
  and 32-bit index buffers feed DRAW_INDEX_2 directly. Each vertex load has
  a bounded descriptor and a guard against byte-offset multiplication overflow.
  Staged indices are range checked and rebased.
* For unsupported vertex programs the shared vertex interpreter can still
  supply clipped window coordinates, reciprocal W and a varying for GPU
  rasterization. Nonresident colour targets use a staged bounding rectangle.
* The depth buffer uses 64 KiB Z-order tiles and Z32 float. Complete depth
  clears can fill the tiles directly. The driver retains tiles across draws
  and resolves dirty data before overlapping linear access or reuse. Compute
  programs convert Z24S8 or Z32F and preserve the linear stencil byte.
  `z_loads` and `z_stores` count these conversions. Z32F comparisons can
  differ from fixed-point depth at ties.
* The shared shader IR matcher accepts a colour varying or a 2D float sample
  through identity moves. The pixel shader uses IMAGE_SAMPLE_LZ when only
  level zero can be selected and the minification and magnification filters
  match. Supported sources are linear RGBA8 and BGRA8 UNORM with normalized
  coordinates and nearest or bilinear filtering. The descriptor incorporates
  the view swizzle, wrap modes and physical channel order.
* A draw uses one unblended RGBA8 or BGRA8 UNORM colour attachment. Other
  fragment programs, mip selection, multisampling, stencil, queries and
  unsupported state use the shared fallback. A failed submission is reported
  to the client. It is never replayed. Software stencil draws can use a bulk
  transfer of the packed plane to avoid scalar reads over PCIe.

## Generation boundaries

`rdna_isa.h` selects instruction encodings, waits and generation-specific
hazard handling. `rdna_cg.cc` shares operand selection, control flow, storage,
atomics, workgroup memory and ALU lowering. The shader ABI is in `rdna_cg.h`.
`rdna_regs.h` holds the registers whose offsets differ per generation: fixed
GC 10.1 and 10.3 maps, and a GC 11 map built from the bases in the IP
discovery table (`rdna_discovery.cc`). The queue code has GFX10.1, GFX10.3
and GFX11 resource allocation variants. RDNA1 has host compiler coverage
only. On GFX11 the vertex stage is an NGG passthrough primitive shader
(`isa::Encoder::ngg_begin`): it exports the primitive and position and
stores the varying to the attribute ring. Export data is read after issue,
so the prologue waits for expcnt(0) before it reuses v0; without the wait
the primitive carries vertex ids and the setup unit culls it as zero area. Pixel shaders interpolate with
LDS_PARAM_LOAD and V_INTERP_P10/P2_F32 in whole quads. `emit_draw` programs
the NGG stage without GS_ALLOC_REQ (PRIMGEN_PASSTHRU_NO_MSG), radeonsi's GE
ring registers and an attribute ring of 1408 KiB per shader engine, whose
descriptor follows the four vertex user SGPRs. On Navi 33 the raster path
only runs the triangle probe (`triangle_ok`); the GFX11 draws come with the
pipe_draw backend. The GFX11 depth
equations come from AMD's addrlib (`Gfx11Lib`, SW_64KB_Z_X). Adding a chip requires independent verification of its firmware
sequence, address layout, doorbells, queue and resource descriptors before
enabling its PCI ID.

The instruction references are AMD's RDNA, RDNA 2 and RDNA 3 Shader ISA
manuals. The firmware and queue code uses the wire formats documented by
AMD's Linux amdgpu headers `amdgpu_ucode.h` and `psp_gfx_if.h`, and the
sequences in `psp_v11_0.c`, `amdgpu_psp.c`, `gfx_v10_0.c` and
`amdgpu_amdkfd_gfx_v10.c`.

## Navi 33 startup

The GC is unpowered at boot, so all checks before the firmware load use the
MP0, NBIO and MMHUB registers:

1. Wait for the IFWI (MP0 C2PMSG_33 bit 31), read the IP discovery table
   from the last 64 KiB of VRAM through MM_INDEX and require GC 11.0.2. The
   board reports MP0/MP1 13.0.7, SDMA 6.0.2, MMHUB 3.0.2, HDP 6.0.1,
   NBIF 4.3.1, DCN 3.2.1 and 2 SE × 2 SA × 4 WGP.
2. Take the VRAM aperture from the MMHUB. The PSP boots from its bootloader
   (KDB, SPL, system driver, secure OS; `psp_v13_0.c` hands the KDB to the
   SPL step). The KM ring loads the TOC, the SMU, the TMR and 26 IP images in
   `AMDGPU_UCODE_ID` order, then starts the RLC autoload.
3. The RLC autoload completes only after the SMU powers the GC through its
   GFX_IMU feature. `rdna_smu.cc` sends GetSmuVersion, EnableAllSmuFeatures
   (the allowed mask only without SCPM) and DisallowGfxOff. MP1_FIRMWARE_FLAGS
   reads 0 through RSMU on this board, so the mailbox reply is the liveness check.
4. `rdna_gfx11.cc` sets the RS64 PFP, ME and MEC start addresses, gives VMID 0
   the MMHUB system aperture and routes the GC doorbells (S2A entries in NBIO
   segment 3, written through RSMU_INDEX/DATA). The compute queue is a direct
   HQD on MEC pipe 0 without MES or KIQ. The MES images are loaded but MES
   stays halted.

Firmware, from `/nfs/firmware/amdgpu` or `/lib/firmware/amdgpu`:
`psp_13_0_7_sos.bin`, `smu_13_0_7.bin`, `sdma_6_0_2.bin` and
`gc_11_0_2_{pfp,me,mec,rlc,imu,mes_2,mes1}.bin` (`mes.bin` if `mes_2` is missing).
A warm reboot resets the PSP. A server restart in the same boot finds the
secure OS alive and adopts the firmware if the KM ring is its own.

Results: `info=wave32_compute`, all four MEC pipes active, and the
compute self-test passes. The triangle probe reports `gfx=triangle_ok`: a
64×64 red triangle with depth 0.5, 2016 pixel shader invocations.

INTERACTIVE=1 images start neither `nfs-srv` nor `gpu-srv`. Without the NFS
mount the driver reports `info=missing_firmware`, so start them in order:

    svc start nfs-srv
    echo mount 192.168.0.1 2049 /srv/nfsroot/krnl > /nfs/ctl
    svc start gpu-srv

Use `svc restart gpu-srv` to restart all GPU instances, or `svc restart gpu-srv@0` for card zero.

For draws that complete without output, the PA_SU, PA_SC and SX performance
counters (`soc21_enum.h` event names, selects in uconfig 0x364xx-0x36axx,
CP_PERFMON_CNTL 0x36020, read per SE through GRBM_GFX_INDEX) locate where
the primitive is dropped. SU_INPUT_PRIM versus SU_ZERO_AREA_CULL_PRIM found
the export hazard above.

## Test order

1. Run the host tests below. They check firmware bounds and mailbox order,
   ownership, timeouts, fence rollover, staging, aliasing, depth tile addresses,
   PM4 draw packets, shader selection and texture descriptors.
   LLVM independently disassembles and reassembles the shaders for gfx1010,
   gfx1032 and gfx1100 for compute, and gfx1010, gfx1032 and gfx1102 for
   vertex and pixel shaders. A small decoder checks selected wave results.
2. Build the server, the test clients and the system image. Check the
   software path without firmware before the first firmware startup.
3. Check the PCI identity and scanout, then the firmware, queue and shader
   self-tests. Inspect the status again after a service restart.
4. Use [glgears](glgears.md) to check three poses with `--verify`. Check for
   `hw3d=1`, `zbuf=1`, 27 additional `pipe_hw` draws and no additional
   `pipe_sw` draws. Check that `native_vs`, `direct`, `direct_vb` and `direct_ib`
   each advance by 27. Also exercise `--info`, `--once`, stress and animation.
5. Run `glsuite`, `vksuite` and `2dsuite` separately. Record the exit status
   and deltas in `cs_hw`, `cs_sw`, `pipe_hw`, `pipe_sw`, `draw_hw` and
   `draw_sw`. Keep other screen writers idle during framebuffer readback.
   Check the actual HDMI display when validating visible output.

```sh
LLVM_MC=llvm-mc-19 gpu/drivers/amd-rdna/test/run.sh
# Optional additional arguments are firmware directories (dimgrey_cavefish or gc_11_0_2 sets).
make -j8 ARCH=x86_64 INTERACTIVE=1 build/x86_64/user/gpu-srv.elf build/x86_64/user/glgears.elf \
    build/x86_64/tests/glsuite.elf build/x86_64/tests/vksuite.elf build/x86_64/tests/2dsuite.elf
```

## RX 6600 XT results

On 2026-12-18, with base `7dc3e21e` and the 1920×1080 boot display,
`glgears --verify` passed. Its three hashes were `e37022e2`, `149c2faa` and
`e37022e2`, matching the software run. The pose checks reported 9, 10 and
9 mismatches against the reference masks (limit 20), with no unreadable
pixels. All 27 draws used compiled vertex shaders and direct buffers.

With double buffering and vsync off, `glgears 600` rendered 600 frames in
1,578 ms (380.0 FPS). All 5,400 draws used native vertex shaders, direct
vertex and index fetches and direct colour writes. The software draw and
depth conversion counters stayed at zero. The previous staged implementation
took 236,951 ms (2.5 FPS). These timings measure rendering throughput.
That run copied the back buffer to the boot scanout.

| Suite | Passed | Hardware draws | Native VS | Sampled on GPU | Software draws | Compute (GPU / CPU) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| OpenGL | 197 | 50 | 44 | 5 | 2,068 | 98 / 14 |
| Vulkan | 4,543 | 2 | 0 | 2 | 263 | 63 / 10 |

The 2D suite passed 2,203 checks and issued 22 GPU and 2,118 CPU commands.
The graphics tests ran after restarting the GPU service on resident firmware.
These are project regression tests. Khronos conformance has not been established.

## Opt-in pipe_draw backend on GFX10.3 and GFX11

[rdna_pipe3d.cc](../gpu/drivers/amd-rdna/rdna_pipe3d.cc) provides the
general graphics path. Navi 23 starts in the legacy raster path
(`gfx=raster`). Navi 33 reports `gfx=triangle_ok` after the probe.
Before opening any graphics clients, run

```sh
echo set pipe3d 1 > /dev/fb0/ctl
cat /dev/fb0/ctl
```

Check for `gfx=pipe_draw`. The server grows its VRAM heap on attachment.
Clients read capabilities and layouts at open. Setting `pipe3d` to zero
does not detach the backend.

### OpenGL 4.6 on Navi 23

With pipe_draw enabled, the RX 6600 XT reports OpenGL 4.6 and GLSL 4.60.
The GFX10.3 sampler exposes up to 16× anisotropic filtering. The shader
selects a mip level from the shorter texture gradient, limited by the
requested ratio. It preserves gradients when sampling each level so
the hardware can filter along the longer axis. An explicit LOD still
selects a level directly. Software fallback uses isotropic filtering.

Run `glsuite` and check `anisotropic_filter` for the stripe readback and
`compute_group_vote` for a GLSL 4.60 core shader. The latter also runs
on older contexts using the extension names alone. Vulkan shares the
sampler descriptors and has its own stripe test in `vksuite`.

### Transform feedback on GFX10.3

The driver selects a path according to primitive order and shader inputs.

- With rasterizer discard, compute shaders can capture point output from
  one instance and up to 65,536 input vertices or indices. The CPU assembles
  indices, including restart boundaries. Each GPU invocation handles one
  primitive and writes its fixed record range directly into the buffer.
- For non-indexed point, line and triangle lists, the graphics vertex
  shader can write one interleaved buffer while rasterizing. The vertex
  index within the draw selects the record. The whole draw must fit.
  Unlinked scalar outputs can share a smaller register allocation.
- Short point lists (up to 64 inputs, no attributes or constants) can use
  one compute lane for conditional geometry emissions and multiple
  invocations. Each stream has its own cursor and at most one buffer.
  The GPU returns generated counts even for streams without a buffer.
- For triangular patches with the default control shader and fixed point
  emission, the CPU tessellator supplies domain coordinates. Compute runs
  the vertex, evaluation and geometry shaders and writes feedback directly.
  The rasterization copy goes through host staging into the graphics queue.

These paths synchronize before publishing capture counts. Other layouts
and shaders can still fall back. Check the draw reasons in `/dev/fb0/ctl`
after `glsuite`. The multisample, FP64, SPIR-V, GPU shader 5 and tessellation
tests exercise capture alongside the transform feedback object tests.

### Experimental shared buffers on Navi 23 (x86-64)

After enabling `pipe3d`, before opening clients, run

```sh
echo set shm 1 > /dev/fb0/ctl
cat /dev/fb0/ctl
shmbuf
```

Check for `gfx=pipe_draw shm=1` and `shared buffers 1`. A zero from
`shmbuf` alone is inconclusive because it skips unavailable hardware.
Enabling the feature runs two compute copies across shared pages, with
a CPU rewrite between them, then submits a graphics ring NOP. Only
passing devices advertise the capability.
A timeout can leave the device offline with DMA pages held until reset.
Use a fresh boot for the baseline and omit the `shm` command. There is
no live disable while clients may own mappings.

The [GFXHUB driver](../gpu/drivers/amd-rdna/rdna_gart.cc) reserves 520 KiB
of VRAM. A flat VMID 0 table maps 256 MiB of client space starting at
GPU address 2 MiB. Server offsets still follow the framebuffer. The
command processor accesses address zero even on a NOP, so the first
entry maps a private zeroed VRAM page. The rest of the gap is unmapped.
Use NC for both local VRAM and snooped client pages. On the RX 6600 XT,
UC on the aperture slows down VRAM-only draws, and UC on the client
pages breaks shader atomics. Run `vksuite` to check atomics in addition
to the startup copy test.
After probe, x86-64 Navi 23 takes shader code, query memory, geometry and
tessellation rings from the same server VRAM heap as the table and client
buffers. A failed allocation cannot fall back to the probe allocator.
The server pins the client pages, checks buffer ranges and owns the queues.
If the device is lost during a transfer, the server stops the copy and
rejects new shared allocations. Pages whose DMA status is uncertain still
count against the allocation limits until recovery.
The existing GL stream and Vulkan host-visible paths can use these pages
directly. GPU reads still cross PCIe. Textures retain their normal placement.
Unaligned copies and unsupported draws can use the CPU fallback.

After the correctness checks pass, run `shmbuf speed`, `xferbench -t 500`
and `xferbench vk -t 500`. Compare the latter two and the same game timedemo
against the baseline with matching clocks, resolution and affinity. Check
that `shm_maps` increases on the shared run. It counts successful client
mappings in hexadecimal, excluding the startup test. Check `shared_kib`
after clients close and fences retire.

### Multisampling

GFX10.3 uses native 2×, 4× and 8× MSAA by default for supported
multisample images. The driver allocates 64 KiB tiles for these images.
Storage images stay linear. On GFX10.3, sampled Z24S8 images can use
native tiles even above 4 MiB. A stencil-only blit fetches the matching
sample (sample zero for resolves) and exports it as the stencil reference
with depth testing disabled. Sampled Z32F_S8X24 images above 4 MiB stay
linear to avoid converting two large images during a software blit.
If a draw, clear or blit requires software
access, the driver copies every layer and sample into linear planes,
including both aspects of packed depth/stencil images. The image stays
linear for its remaining lifetime. This transition can be expensive.

On GFX10.3 the fragment shader can fetch a linear Z24S8 sample from
a single 2D multisample layer using a bounded buffer descriptor. The
descriptor carries the padded pitch and sample count. This handles
depth replicated to RGB and stencil in red. Other views retain the
software path. GFX10.3 uses compute for linear Z24S8 clears and nearest
blits between linear Z24S8 and Z32F_S8X24 surfaces. The blits support
clipping, scaling, mirroring, individual aspects and sample-zero resolves.
A 2:1 depth mipmap reduction averages each 2×2 block and preserves stencil.
Integer blits can expand R32 to RGBA32 of matching signedness and unsigned
R16 or RG16 to RGBA16. Overlapping blits stay on the fallback path. Scissored packed stencil clears on
single-sample surfaces use the same tile cache as stencil draws.

Use `echo set msaa 0 > /dev/fb0/ctl` before starting a client to request
linear allocation, or `echo set msaa 1 > /dev/fb0/ctl` to restore native
allocation. The switch affects new allocations only. GFX11 keeps its
existing layout policy.

GFX10.3 vertex, fragment and image-free compute shaders use native FP64
arithmetic and the
shared double-precision lowering pass for division and roots. Vertex and
fragment shaders fetch uniform texel buffers through typed descriptors.
Cube-array sampling projects explicit direction gradients onto the
selected face. Integer samplers can use a per-draw border color table
that preserves all 32 bits of each component. Fragment helper invocations
are identified from the live mask saved before whole-quad execution.

RGBA8 blending uses packed FP16 exports per target, including two exports
for dual-source blending. RGBA32F blending keeps full precision. Clip and cull
distances share the eight hardware distance slots.

For shaders selecting a layer or viewport per primitive, the CPU prepares
geometry and groups primitives by layer, viewport and point size. The GPU
rasterizes and shades those groups. These draws count toward `pipe_hw`.
The `pipe_sw` draw count measures software rasterization.

Memory offsets are relative to the front buffer (hardware mode,
`host_address`). Shader objects carry a
`ShaderBase` tag: compute programs stay in `rdna_pipe.cc`, graphics stages
keep a variant cache. Pixel variants are keyed by `PixelKey`, vertex variants
by the linked FS inputs, fetch formats, strides and raster flags. Code goes
to a VRAM heap that is reset as a whole (`code_gen`). Each draw builds its
input, constant buffer and image tables after the resident depth tiles in
the render arena: the input table ends with the dword gl_VertexID adds.
InstanceID counts from zero in VGPR3 of the GFX10.x VS (VGPR_COMP_CNT 3) and
VGPR8 of the GFX11 NGG stage (ES_VGPR_COMP_CNT 3), as radv lays them out;
`DrawState::instance_id` selects it and `isa::instance_vgpr` names it.
Bound attributes are fetched with BUFFER_LOAD_FORMAT_XYZW by record index
(IDXEN) from a typed V# (`vertex_descriptor`): STRIDE, the buffer FORMAT
and DST_SEL convert normalized, scaled, integer, half and packed formats and
supply (0, 0, 0, 1), and OOB_SELECT_STRUCTURED bounds the index by whole
elements. Per-vertex descriptors start at the draw's first record,
instance rate ones at the base instance; the VS divides the instance index
by the divisor (shift, or a round-up multiply). Components must be aligned
to their size, packed formats to 4 bytes, strides below 16384. Unbound
inputs read their current value raw. The VS variant key holds only which
inputs are bound and their divisors. On GFX10.3 an aligned 16- or 32-bit index buffer can
stay resident with a negative base vertex. GE_INDX_OFFSET applies the base
once. Eight-bit and misaligned indices still require rewriting. Formats, T#, S#, blend and
ROP3 encodings are in [rdna_format.cc](../gpu/drivers/amd-rdna/rdna_format.cc),
from AMD's register database for both generations.

Targets and textures stay in the gpu::pipe linear layout, so gpu-srv can
still render what the backend declines in software. The colour block takes
linear rows only at the hardware pitch (multiples of 256 bytes), so the
driver sets `pipe_tex_row_align` to 256: gpu-srv pads texture rows of every
level to it. Linear surfaces with other pitches are still declined
(`target pitch`). The native layouts (tiling, DCC, HTILE through
`pipe_tex_size`, `pipe_zs_size` and `color_layout`) replace this once the
draw coverage is high. Until then narrow levels cost memory: an R8 texture
of width 1 takes 256 times its size, and narrow tall images can exceed
gpu-srv's BO size limit. Copies between buffers and such textures leave the
GPU, as amd-rdna has no `pipe_copy_rows` yet. The compilers report
the refused construct (`FragmentShader::why`, `VertexShader::why`) as
`pipe_reason`. `draws`, `draw_clears` and `draw_noop` in `/dev/fb0/ctl`
count submitted, cleared and skipped operations.

The host probe in the workspace (`tmp/piglit-host/rdna_probe.cc`,
`RDNA_PROBE=1`) plans every draw of the host glsuite and vksuite against a
fake GFX11 device and lists the decline reasons.

## RX 6600 XT handoff

### Submission and presentation

Follow `track_draw` and `pipe_write` in `rdna_pipe3d.cc` when changing
streamed uploads. Disjoint CPU writes can proceed while draws are live.
An overlapping upload uses WRITE_DATA when aligned or a staged DMA_DATA
for short byte tails. The CPU must wait before rewriting overlapping
indices. Keep dirty depth resident across unrelated writes. Resolve it
before host access and preserve untouched pixels on scissored clears.

In `rdna_gfx_ring.cc`, a confirmed upload can feed a draw after an ME
cache acquire and PFP_SYNC_ME. A draw followed by a write still needs
an end-of-pipe boundary. Reclaim ring space from the RELEASE_MEM fence.
The read pointer can advance before writes finish. Each tracked range
records the last submission that uses it, including unpublished work.
A completed prefix frees only the ranges whose last use has retired.
If the table fills, all uploads are treated as overlapping until the
fence covering that prefix completes.

On devices with buffered flips, GL rotates GPU copies of small mutable
stream and dynamic buffers on full replacement. The ordinary overlap
checks still apply on reuse. A buffer can grow to three frames of its
observed replacement rate, capped at 96 generations. Only whole replacements
of buffers up to 64 KiB qualify. A context can hold up to 512 spare handles
and 8 MiB of spare storage, charging each allocation in 4 KiB pages.
If a required allocation runs out of memory, GL releases the spare copies
and retries once.

Switching between active GLSL programs on this path emits any pending
vertices before the previous program can be freed. The command stream
retains the program order without submitting at every switch. Transitions
to or from the fixed-function path still submit the pending commands.

A full-screen, non-vsynced final present can use `kDrmCapBufferedFlip`.
This includes private linear scanout buffers when another client holds
the fixed framebuffer. A fallback allocation without the scanout hint
stays on the two-buffer path.
The displayed buffer, the pending buffer and the next render target must
remain distinct. Acknowledgement means the server accepted the submission.
The server waits for the pending image's fence and checks the plane's
in-use address before reuse. Check `buffered`, `two_frames`, `copies` and
`flip_timeouts` in `/dev/fb0/ctl`. Immediate flips can tear. Test both
immediate and vsynced scanout with `glsuite --present` and verify the
submitted and displayed buffers independently.

### Navi 23 power management

Power initialization runs at driver startup, before the optional
`pipe3d` switch. See `smu_init_navi23` and `smu_board_table` in
[rdna_smu.cc](../gpu/drivers/amd-rdna/rdna_smu.cc). On the tested board
MP1 11.0.12 was at dword base `0x16000`, firmware `0x3b3200`, interface
`0x13`. The driver checks for inactive features, SCPM off and a matching
ROM table with `ppt_id=0`. It copies the board wiring from ATOM SMC DPM
4.9 into the PowerPlay table. The firmware controls graphics clocks
within the board's limits. Required features include fan control,
temperature protection and power and current limits.

Read the hexadecimal status fields with the same server PID before and
during load. On a fresh start `dpm_step=6` means feature verification
completed. Earlier steps identify the last operation attempted (1 ROM
validation, 2 table upload, 3 DC calibration, 4 allowed masks, 5 enable
and verify). Check `smu_resp` and both `smu_feat_*` words as well. A
restart with features already active skips setup. The tested card reported
500 MHz graphics and 97 MHz memory as ROM boot defaults. The SMU current
clock fields are `gfx_mhz`, `mem_mhz` and `soc_mhz`. The firmware can
report zero for current UCLK. In that case read `avg_mem_mhz` and
`avg_fabric_mhz`, the post-deep-sleep averages.

#### Dynamic fabric and memory clocks

On x86-64, the RX 6600 XT (PCI 1002:73ff revision c1) defaults to
firmware-managed fabric and memory clocks with a 541 MHz soft memory
ceiling. Other Navi 23 revisions still require `rdna.memory=1`.
Use `rdna.memory=0` to disable the combined policy. To enable fabric
alone, use `rdna.memory=0 rdna.fabric=1`. The `rdna.fabric=0` switch
disables both because memory transitions require fabric DPM.

With this policy active, three graphics submissions with state setup
within 40 ms trigger a temporary boost. The driver requests the stock
SoC maximum and a fabric soft minimum of up to 1678 MHz, bounded by the
firmware range. Each qualifying submission extends a one-shot 100 ms
deadline in gpu-srv. Unrelated client traffic does not extend the
deadline. At expiry the driver restores the firmware minima. Read
`fabric_floor` and `soc_floor` for the last accepted minima. The SMU
still chooses the actual frequencies.

The combined policy applies on fresh firmware startup only. It requires
the Navi 23 ROM and SMU checks above, four increasing stock memory
levels with VDDCI and MVDD entries, and a single validated 1920×1080
boot plane with matching timing totals and firmware watermarks. If these
checks fail, the driver skips the memory request. An explicit
`rdna.fabric=1` can still enable fabric DPM.

The driver leaves the display watermarks intact, enables the two voltage
scaling features with UCLK and sets only a soft maximum. The SMU chooses
the memory clock based on load. On the tested RX 6600 XT, `mem_mhz`
reached `0000021d` (541 MHz) under sustained load and returned to
`00000060` (96 MHz) at idle. Sample it again after two idle seconds.
`mem_target=0000021d` is the accepted ceiling. `avg_mem_mhz` reports the
firmware average and can lag a transition. Check `dpm_step=6` and
`smu_resp=1` as well. If a request fails after feature enablement,
reboot with `rdna.memory=0 rdna.fabric=0` to skip both requests.

Earlier experiments with a replacement watermark table stalled the SMU.
Requesting the top stock memory level also caused a machine hang. Neither
operation is part of this path. Keep a known-good boot entry available
when testing on a different board.

### Reproducing the Quake II measurements

Use the same client, game data and GL library across runs. Start gpu-srv,
enable pipe_draw as above, run `glgears --verify`, then launch each demo
separately. The tested client maps mode 21 to 1920×1080.

```sh
yquake2 +set vid_renderer gl3 +set gl_texturemode GL_LINEAR +set r_mode 21 +set timedemo 1 +demomap demo1.dm2
yquake2 +set vid_renderer gl3 +set gl_texturemode GL_LINEAR +set r_mode 21 +set timedemo 1 +demomap demo2.dm2
```

Check `GL_RENDERER: amd-navi23`, the resolution and 689/618 frames.
Compare `pipe_sw`, `ring_drains`, `space_waits`, `upload_waits`,
`z_loads` and `z_stores` deltas. Launch-to-exit counters include menus.
Divide the changes in `vs_dw`, `ps_dw`, `vs_regs` and `ps_regs` by the
change in `shader_draws` for draw-weighted averages. Use
`GL_LINEAR_MIPMAP_LINEAR` to exercise mip selection separately.

For corruption reports, sample the completed XRGB8888 buffer at
`self->pixels` plus the byte offset in `switch_plane` after its fence and
before `plane_flip`. Respect pitch and invalidate the CPU read cache.
Keep instrumented readbacks out of throughput measurements. Eight full
gameplay samples showed no green blocks. Five additional captures
triggered by bright green pixels showed console text. Readback changed
timing, so an intermittent fault at full rate remains possible.

## Continuing the legacy raster path

Start with Vulkan graphics coverage. The two sampled Vulkan draws above
ran the rasterizer but used CPU vertex processing and staged targets.
A passing suite alone cannot show which stage moved to the GPU.

1. **Trace one sampled draw.** Start with `test_texture` in
   [vksuite](../tests/vksuite/main.cc). Check the combined and separate
   sampler cases against the four expected quadrant colours. In
   [rdna_raster.cc](../gpu/drivers/amd-rdna/rdna_raster.cc), follow
   `raster`, `direct_draw` and `native_vertices` in that order. Check
   attachment residency and pitch before diagnosing the vertex compiler.
   A staged draw bypasses native vertex compilation. Record the first
   rejected condition and the draw's IR, formats and strides.
2. **Extend fragment shading through the shared IR.** The current
   [matcher](../gpu/core/shader/simple_fragment.h) recognizes one varying
   or one texture lookup. General arithmetic, more varyings and multiple
   samples need fragment lowering in the RDNA compiler. Reuse the operand
   and control-flow code in `rdna_cg.cc`. Keep interpolation, image
   descriptors and exports in the graphics backend. Add paired GLSL and
   SPIR-V cases and compare readback with the interpreter. Exercise
   `glsl_perspective_uv` and `glsl_bilinear_center` when changing sampling.
3. **Expand vertex and render state coverage.** Compare indexed and sequential draws, including negative base vertices.
   Blending, stencil, multisampling and query accounting still need native
   implementations. Check `depth_stencil_visibility` after changing depth
   ownership. Test Z24 ties and masked clears across a 128-pixel tile edge.
4. **Reduce CPU work per submission.** `native_vertices` currently calls
   `compile_vertex` for each draw. Cache variants by shader lifetime, ISA,
   linked varying and vertex input layout. Keep addresses, constants and
   current attribute values in per-draw descriptors. Test shader deletion,
   rebinding and stride changes before batching submissions. Both rings
   currently wait for completion before reusing their scratch memory.
5. **Bring up additional chips separately.** GFX10.1 has host graphics
   and compute tests. GFX11 has compute compiler tests only. Keep the PCI
   probe restricted to verified devices until firmware, queue ownership,
   descriptors and the private triangle test pass on each target. Validate
   mode setting, page flips and the cursor separately on each new display controller.

### Checking a change

Read `/dev/fb0/ctl` before and after a workload with the same server PID.
Driver counters are hexadecimal, while `pipe_hw`, `pipe_sw`, `cs_hw` and
`cs_sw` are decimal. A rise in `rasters` without `native_vs` indicates
shared vertex processing. A rise in `rasters` without `direct` indicates
staged colour. `sampled` counts draws using the texture unit. Run
`glgears --verify` for correctness and `glgears 600` for throughput, then
repeat the three suites above and compare counter deltas as well as pixels.

In [pipe_srv.cc](../gpu/gpu-srv/pipe_srv.cc), only `kDeclined` permits
software fallback. Propagate `kFailed` without replay. Resolve dirty depth
before any overlapping linear access, including software draws and clears.
Discard tiles on buffer release. Test those transitions with
`gpu/drivers/amd-rdna/test/depth_test.sh` and on hardware. The host tests
cover shader encoding and ownership but cannot establish device coherency.

## 2D status (notes for the generic 2D work)

Baseline on the RX 7600 (Navi 33, 800×600 boot display, no 2D changes):
2dsuite passed 2,203 checks and reported "composition on the CPU". The
counters went from `draw_hw=0 draw_sw=0` to `draw_hw=22 draw_sw=2118`.
`2dsuite --bench` (offscreen, average per operation): fill 127 µs, scroll by
16 rows 152 µs, over with a scaled 512×512 source 9,228 µs (nearest) and
19,163 µs (linear), text over all character cells 870 µs.

Why almost everything runs on the CPU:

* The driver has `pipe_raster` but no `pipe_draw`. `bo_home` in gpu-srv
  therefore places 2D surfaces in system memory, and the 2D hooks only reach
  the screen and `kGemFlagVram` surfaces.
* `kComposite`, `kText` and format-converting `kBlit2d` use
  `composite_pipe`/`text_pipe` in `draw2d.cc`. These require `pipe_draw` and
  `pipe_2d_pitch`. If `pipe_draw` is set, gpu-srv switches GL and Vulkan to
  `hw_mode` (VRAM offsets, no `pipe_raster`), so the driver cannot add
  `pipe_draw` as a 2D-only adapter.
* The draw2d programs need what the RDNA graphics path does not provide yet:
  general fragment programs (FragCoord, Floor, F2I/F2U, integer and bit
  operations, Min/Max/Mad, one constant buffer, up to three float4 varyings
  plus two RGBA8 colour attributes for text); two sampled textures with
  `kTxf` and `kTex`, nearest and linear filtering, clamp to edge and view
  swizzles; the 13 Porter-Duff blend factor sets of `kOps`; R8, B5G6R5,
  B5G5R5A1, B4G4R4A4, R10G10B10A2 and RGBA/BGRA8 targets and linear sources
  at the `pipe_2d_pitch` multiple; and R32G32B32A32_FLOAT and R8G8B8A8_UNORM
  vertex attributes from one non-indexed stream.

SDMA has not been implemented. Findings for a later queue, from AMD's
`sdma_v6_0.c` and `gc_11_0_0_offset.h`, not yet checked on hardware:

* The kernel SDMA ring on GC 11 is programmed directly, even when MES is
  enabled (`sdma_v6_0_gfx_resume_instance`). Without a doorbell, the write
  pointer is written to `QUEUE0_RB_WPTR`/`_HI` in bytes. Lowering it requires
  `MINOR_PTR_UPDATE=1`.
* SDMA0 registers are in GC segment 0: CNTL 0x1c, STATUS_REG 0x25,
  WATCHDOG_CNTL 0x2e, UTCL1_CNTL 0x3c, UTCL1_PAGE 0x3f, QUEUE0_RB_CNTL 0x80
  (RB_ENABLE bit 0, RB_SIZE log2 dwords from bit 1, F32_WPTR_POLL_ENABLE bit 11,
  RPTR_WRITEBACK_ENABLE bit 12, RB_PRIV bit 23), RB_BASE/HI 0x81/0x82 (>>8, >>40),
  RB_RPTR/HI 0x83/0x84, RB_WPTR/HI 0x85/0x86, RPTR_ADDR_HI/LO 0x88/0x89,
  IB_CNTL 0x8a, DOORBELL 0x92, DOORBELL_OFFSET 0xab, WPTR_POLL_ADDR_HI/LO
  0xb2/0xb3, MINOR_PTR_UPDATE 0xb5. F32_CNTL (HALT bit 0, TH1_RESET bit 13)
  is in GC segment 1 at 0x589a. SDMA1 adds 0x600 in segment 0 and 0x20 in
  segment 1.
* `sdma_6_0_2.bin` is already loaded by the PSP. SDMA 5.2 (Navi 23) offsets
  were not extracted.
* For overlapping copies, an in-queue barrier is a FENCE followed by
  POLL_REGMEM on the fence address, as in `emit_pipeline_sync`. Copy through
  a staging range with such a barrier, or copy row bands away from the overlap.
* Before choosing SDMA or compute for each operation, measure the submission
  latency of both. The compute queue currently waits for every dispatch.

### H.264, HEVC, AV1 and JPEG decode and display on Navi 23 (x86-64)

Cold boot with `rdna.vcn=1` and `dimgrey_cavefish_vcn.bin` alongside the
other AMD firmware. This reserves 1 MiB of private VRAM for firmware
state and command rings. The PSP loads the firmware and dynamic power
gating register list. The video and JPEG rings must each pass a fence
test before the driver enables the corresponding decoder. Check
`/dev/fb0/ctl` for `jpeg_stage=00000005`,
`vcn_stage=00000006` and `vcn_lost=00000000`. Decode requires a fresh
boot after a GPU server restart. If a previous instance left active
video DMA, the driver also withholds acceleration until reboot.

With fabric DPM enabled, the JPEG power request raises fabric and SoC
clocks for video work. The driver releases it after probing and restores
it before the first encode or decode job. It releases it again after the
last session retires, including pending decoder fences. VCN keeps its own
dynamic power gating. Without fabric DPM, the driver requests the stock
SoC maximum as a soft minimum during video work and restores the stock
minimum on release. Inherited SMU policies are left alone.

The shared `gpu/video` layer inside gpu-srv parses streams, validates
frame dimensions and reference slots, and manages display order and file
ownership. Backends provide their coded row pitch to `FrameInfo::copy_planes`
to copy visible pixels to packed output. `Conversion` supplies the shader
IR, constants, buffer sizes and workgroup counts for both colour conversion
directions. The RDNA driver checks GPU address ranges, compiles and caches
the shaders, dispatches work and manages the VCN and JPEG firmware rings.
The kernel provides its existing IPC, PCI and memory services.

#### H.264 encode

On Navi 23 the same cold boot option and firmware enable the VCN3 general
purpose encode ring. Check `vcn_enc_stage=00000004` in `/dev/fb0/ctl` for a
successful fence probe. Stages 1 and 2 cover power gating transitions and
stage 3 waits for ring writeback. The probe verifies command transport only.

Each call accepts one tightly packed NV12 picture and a constant QP. It
creates a session, encodes an independent IDR picture and destroys the
session. The output is an Annex B stream with parameter sets. The firmware
uses private addresses for all three tasks. The driver copies input into
pitched VRAM, pads incomplete macroblock rows and reads back only the bytes
reported by firmware after checking the output bounds. The encode rings
share the existing 1 MiB reservation. Temporary allocation size is visible
as `vcn_enc_kib` and returns to zero on completion. A timeout during session
creation, encoding or teardown (stages 5, 6 and 7) quarantines that VRAM and
disables further VCN submissions until reboot.

#### Stream memory

Each stream has its own session. JPEG uses a separate FIFO from the other codecs. Each has its own
reference surfaces, sequence numbers, fences and output queue. Each
session queues the initial reorder depth plus two frames, capped at
eight H.264 or HEVC pictures or two AV1 or JPEG pictures. JPEG allocates
only the two job slots with their input and output buffers. Its final job
fence protects the buffers until the engine stops using them.

The first valid submission allocates a codec context, reference pictures
and output slots sized for the coded dimensions. Enabling `pipe3d` before
opening the stream lets VCN store reference pictures outside the CPU-visible
aperture. Otherwise all allocations use visible VRAM. A stream that cannot
fit returns `kErrNoMem` without claiming a session. This can happen with
two large streams or a fragmented aperture.

Close the file to release memory. The server polls the destroy fence
without blocking other clients. An engine timeout quarantines the ranges
until reset. The hexadecimal `vcn_session_kib` and `vcn_high_kib` fields
in `/dev/fb0/ctl` report the visible and high VRAM in use by sessions.
Both return to zero after the last destroy completes.

#### Supported streams and tests

H.264, HEVC and AV1 accept progressive 8-bit 4:2:0. HEVC and AV1 also
accept 10-bit 4:2:0. AV1 adds 8-bit monochrome. Only JPEG accepts
4:2:2, 4:4:0 and 4:4:4. Coded dimensions range
from 64x64 through 3840x2160 with at most 1 MiB per access unit. Reopen
the file to change codec, resolution or native layout. Use trusted clips for this experimental
path. Header checks do not validate the entropy-coded payload.

**H.264** supports Baseline, Main or High through level 5.2, I/P/B
pictures, hierarchical B frames, multiple slices in increasing macroblock
order, weighted prediction, up to six short-term references, POC types 0
and 2, sliding window marking and MMCO 1. Long-term references, interlaced
streams, custom scaling lists, slice groups and left/top crops are unsupported.

**HEVC Main and Main 10** support closed GOPs with I/P/B pictures, one independent
slice per frame, one temporal layer and up to six explicit short-term
references. Tiles, SPS reference sets, long-term references and custom
scaling lists are unsupported.

**AV1 Main** supports single-tile key and inter frames in display order,
including the realtime libaom configuration in the tests. Hidden frames,
show-existing-frame, segmentation, loop restoration, film grain, super
resolution and non-identity global motion are unsupported.

**JPEG and MJPEG** require self-contained baseline 8-bit frames with
quantization and Huffman tables and one scan. Grayscale maps to Y8.
YCbCr maps to NV12, YUYV, YUV440 or YUV444 with full-range BT.601
presentation. Use 1×1 chroma sampling factors with 2×2, 2×1, 1×2 or
1×1 luma respectively. The engine also handles FFmpeg's 2×2/1×2/1×2
4:2:2 layout. Equal 1×2 factors for 4:4:4 produce a completion fence
without valid pixels on Navi 23 and are rejected. Subsampled axes must
be even. Progressive JPEG and streams that omit tables are unsupported.

Run `scripts/test-h264.sh /tmp/clips` with FFmpeg, libx264, libx265, libaom,
libjpeg development headers and a C++20
compiler for sanitizer tests, shader checks and reference output. Add
`--large` after the directory to generate 2560x1440, 3440x1440 and
3840x2160 clips for each codec. Compare packed output with the corresponding
reference file. JPEG samples can differ from libjpeg by one value.
