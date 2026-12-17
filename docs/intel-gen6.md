# Intel Gen6 to Gen7.5 driver (`intel-gen6`)

`gpu/drivers/intel-gen6` drives integrated Intel graphics between G45 (`intel-i965`) and Broadwell. The generations
share the GTT format, ring buffer submission, the blitter and vec4 vertex shaders; Gen8 changes all of them.

| Chip | verx10 | State |
|---|---|---|
| Haswell GT1 to GT3, ULT, ULX | 75 | 2D, 3D and display, tested on `8086:0a26` (HD 5000) |
| Ivy Bridge, Bay Trail | 70 | no PCI IDs yet: the display differs |
| Sandy Bridge GT2, desktop and mobile | 60 | 2D on the firmware scanout, tested on `8086:0112` (HD 3000) at 800×600 and `8086:0116` (MacBook Air 2011) at 1366×768; 3D tested on `8086:0116` with `glsuite` and `gltest` |

Facts come from Linux i915 (`gt/intel_ring_submission.c`, `gt/intel_ggtt.c`, `gt/gen6_engine_cs.c`, `display/`).

## Memory (`gtt.cc`)

- BAR0: registers in the lower half, GTT entries (32 bits each) in the upper half. BAR2: CPU aperture, 256 MiB here.
- `FbDev::pixels` starts at the firmware framebuffer, whose entries stay. Behind it the aperture maps the rest of
  stolen memory and then system memory, at most an eighth of it.
- Pool entries are uncached: the display does not see the last level cache. The pages are flushed from the CPU caches
  first, as dirty lines would overwrite them later.
- All entries that nobody has allocated point to one zeroed scratch page, after the start and again when memory is freed,
  so GPU accesses outside of all allocations do no harm. Before entries change, the engines are stopped and reset
  (`engines_stop()`), as an earlier instance of the driver may have left them running. Equal ring pointers do not mean
  idle: shaders may still run. An idle engine keeps state, too.
- The bus master bit does not stop the engines of Sandy Bridge (the Ivy Bridge PRM, volume 1 part 6, says that it only
  enables MSI there). Measured on the MacBook Air: a batch writes a counter to system memory, the CPU reads it every
  millisecond, and the kernel clears the bit for 100 ms by an unbind, `PCICMD` 0x407 to 0x403.

  | Engine | Samples with the bit clear | Memory changed | `ACTHD` moved | Steps per ms, bit set and clear | Whole run, bit left set and cleared |
  |---|---|---|---|---|---|
  | blitter, fills of 1024x256 | 101 | 100 of 100 | 100 of 100 | 14.6, 14.6 | 275 ms, 275 ms |
  | render, `PIPE_CONTROL` writes | 101 | 100 of 100 | 100 of 100 | 4820, 4820 | 333 ms, 333 ms |

  The render engine also finished two requests in that time and started the next ones, so it goes on fetching commands.
  Memory of a driver that was killed is therefore safe only after the next one has reset the engines.
- What planes, sprites and cursors read comes from their registers (`display_used()`) and keeps its entries: the pool ends
  before such a surface and does not use its stolen pages, allocations go around it. The plane first moves back
  to the firmware framebuffer, as it may show a surface of an earlier instance.
- Rings, status pages and the readback buffer live behind the aperture. Sandy Bridge uses uncached GTT entries
  for the blitter ring and its empty batch. The CPU flushes new commands before each tail update. The status
  page and readback buffer use the shared last level cache.

## Engines (`ring.cc`)

- On Sandy Bridge each tail update starts with an empty batch. A NOOP that writes the identification register
  follows the final flush (Sandy Bridge PRM, vol. 1 part 5, sections 2.1.5 and 2.2.5).
- Each hook writes its commands and moves the tail. A fence (`MI_FLUSH_DW` with a status page write) is only emitted
  when somebody waits, or after 32 KiB of commands. Gen7 repeats the write 32 times, as i915 does, because the flush can be
  announced too early.
- Free space in the ring is counted from the positions of the fences that were reached, not from `RING_HEAD`: on the
  MacBook Air (HD 3000) that register returned a wrong value in 41 of 1.6 million reads while the ring was full, with
  forcewake held. `RING_START` and `RING_CTL`, read in the same loop, were never wrong. The reason is not known.
  Haswell ran the test that failed there 30 times each with and without this change, all runs passed. A wrong value made the driver overwrite commands that had not run, or refuse new ones.
- An engine without progress for 2 s is locked up: its registers are dumped and that engine alone is reset. Progress
  (`intel-common/hang.h`) is a new fence, a change of `ACTHD`, a unit in `INSTDONE` that gets done for the first time, or
  a pipeline counter that moves, so a long batch or draw goes on. The windower counts started pixel threads for this in
  all draws, except in those outside of an open samples query.
- A request that makes progress has 10 s (`kRequestUs`), from when the one before it was done. Then it counts as locked up, too
  (`request takes too long`): an endless loop in a shader must not keep the GPU from all other programs.
- It is checked when somebody waits for a fence or polls one, and by `rest_hook` while work is unfinished. `recover()` names
  the request that hung and the last one that was lost; see "GPU resets" in `gpu-3d-interface.md`.
- The kernel ends a call to the server after 5 s. libGL and libvk poll a fence before they read pixels, textures, buffers
  or query results, so longer draws are fine.
- After a reset the ring runs before the setup commands of the engine go in, then drawing goes on (`rcs: restarted`).
- The GT clock is RP0 from a submission until gpu-srv had no request for 50 ms and both engines are done, then RPn.
- Then the GT may sleep (RC6). The first access to a GT register takes forcewake (`Device::wake`), `rest_hook` releases
  it. No state of the pipeline is kept, so the next command is preceded by the setup of the engine again.
- Shaders and buffers that a client gives back are released when the fence of the work queued by then has passed
  (`fence_hook()`), by the next request or 50 ms after the last one. The server waits for the GPU only when it needs their
  memory. MacBook Air, a client that uses and deletes 32 programs while another one draws a second at a time: 2.9 ms for each
  and 3.7 ms at most, before 121 and 985 ms. Writes to buffers and textures still wait for the GPU.
- GTT entries, display registers, fences in memory and the residency counter (`0x138108`) do not wake the GT. The
  timestamp runs on in RC6 on Sandy Bridge.
- `/dev/fb0/ctl` shows `gt_mhz` (only while awake), `gt_request_mhz` and `rc6_ms`. Written there, `set clock_saving 0`
  and `set rc6 0` turn both off.
- On Haswell the render engine locks up after every sleep when it goes to sleep with the state that draws leave: the restore
  never ends, with `IPEHR` at a `3DSTATE_VF`. So it has two contexts. `rcs_park` switches to one that has never drawn before
  the GT may sleep, and the setup after the wake switches back, as i915 does with its kernel context.
- Up to Gen7 the ring to the cache and the memory runs at the clock of the CPUs, which is low while they wait for the GT.
  `clock_floor` tells the power controller the lowest CPU clock for each GT clock. A 1024x768 clear on the MacBook Air
  went from 1.40 to 1.29 ms on the GPU. `set clock_floor 0` turns it off; it starts off on Haswell, too.
- `set watermarks 1` lets the memory refresh itself while the display reads from its FIFO (`watermark.cc`, with
  one pipe and no scaling). It is off by default. `underrun=1` in the status line: the FIFO ran empty since then. The firmware
  of the Surface Pro 3 leaves these levels off. The levels have room for a cursor. So far they were only written to registers
  in memory, never to hardware: until the driver read the timing of Sandy Bridge, it refused the command there.
- Writes to GT registers (below `0x40000`) pass a queue that drops them when it is full. `Device::wr` waits for room.

## Blitter (`blt.cc`)

- 8, 16 and 32 bpp fills and copies, 1 bpp text, pixel reads through a cached buffer.
- The engine orders overlapping copies within one surface itself, in all 8 directions.
- Rows of `XY_MONO_SRC_COPY_IMMEDIATE` are padded to 16 bits, the command to 8 bytes.
- The self-test at the start checks all of this with the CPU. What fails stays on the CPU.
- Y tiles are copied by the render engine. The blitter can do it after a switch (`BCS_SWCTRL`, 1 to 16 bytes per texel
  were correct), but the two engines wait for each other: glgears at 2160x1440 fell from 126 to 55 frames per second.

## X-tiled windows (`tiles.cc`)

Buffers with the hints target and scanout in a format of the plane (BGRA8, also sRGB) get X tiles from `color_layout`, 512 bytes x
8 rows each. Other buffers stay linear for now. They are drawn to, sampled and copied as they are, without a copy in Y tiles.
`tile_scanout` starts on for Haswell and off for Sandy Bridge, where `tiletest` did not run yet. The firmware's framebuffer
stays linear. The first buffer with `kGemFlagScanout` is placed there; while a program holds it, windows have two tiled buffers.
`tiled=` in the status counts the buffers in tiles.

Surface Pro 3, glgears at 2160x1440 with both buffers linear and in tiles: 194 and 330 frames per second, 60.0 each with vsync.

Surface Pro 3, `glbench raster` with `tile_scanout` 0 and 1, in us: clear colour 968 and 716, large texture along rows 2161 and 1711,
along columns 5290 and 3649, magnified 2065 and 828, trilinear 3317 and 2712, 16 layers back to front 2562 and 2455, frame with swap
46394 and 41878. One run each, the clock of the CPU was not noted. Depth, stencil and 4 samples did not change.

- `color_show` writes pitch, offset and `DSPCNTR` only if they change, then `DSPSURF`, which takes up all of them at the next
  vertical blank. `hw_set_scanout`, a mode change and the stop of gpu-srv go back to linear rows in the same way.
- An instance that was killed may leave tiles on the screen. `display_take` finds them by their address, which is not that of the
  firmware's framebuffer, and makes the plane linear before any memory is given back. Tiles at that
  address are the firmware's if a fence shows them as rows (Apple), else they are left from half a flip.
- A gpu-srv from before X tiles stops on such a plane (`the plane shows a tiled surface`) and goes on with `boot-fb`, so the screen
  cannot be read. Load the present one over rshd: `echo load gpu-srv <file> > /proc/svc`. Tried on the Surface.
- `color_2d`: the blitter fills, copies (linear to tiles and back, too) and draws text in X tiles, with the pitch in dwords.
  Pixels of 64 and 128 bits are copied as several, fills of them are refused.
- `color_cpu_begin` waits for the GPU and returns the aperture behind a fence register, 16 on Gen6 and 32 on Gen7.5. The least
  recently used one is taken, freeing the buffer gives its register back. All are cleared at the start.
- The self-test of the blitter runs again in X tiles, with the CPU behind a fence. If both do not see the same tiles, or if
  the GPU swizzles address bits in another way than the display (`tiling:` in the log), all buffers stay linear.
- `plane_tiled`, `plane_stride` and `plane_offset` (in the pool) in `/dev/fb0/ctl` are read from the registers of the plane.
- `set crc 1` has the pipe calculate a checksum of each frame of the plane (`set crc 2`: behind cursor and colour conversion), until
  `set crc 0`. Each read of the status then waits for the end of a frame and shows `crc_frame` and `crc`. Haswell has one sum,
  Sandy Bridge three, which were not tried yet. `set plane_tiled 0` shows tiles as rows, to prove that the sum sees it.
- `tiletest [flips]` compares a tiled buffer with a linear one after the same commands, read through a fence and through a copy by the
  GPU, then the registers of the plane and the checksums after each flip. `tiletest hold` shows tiles for a minute.

## Display (`display.cc`)

Sandy Bridge validates a single active XRGB8888 primary plane on pipe A or B against the firmware
framebuffer before changing the GTT. It keeps the firmware mode. Apple's firmware scans out an X-tiled surface that a
fence shows linear in the aperture. The driver checks that fence, saves the image, turns off framebuffer compression and
the fences, and switches the plane to linear. Check `pipe`, `scanline`, `bcs` and
`bcs_seqno` in `/dev/fb0/ctl`. The blitter handles overlapping copies with a 64-byte aligned pitch.
On Sandy Bridge, immediate monochrome blits split glyphs into groups of whole rows up to 64 bytes
per command. Larger payloads corrupted terminal text on HD 3000. Wider rows use the CPU.

- Page flips write `DSPSURF`, with the linear offset at 0 and no fence left; with vsync they wait for `DSPSURFLIVE`.
- The cursor of pipe B has its registers at `0x700c0`, not a pipe further. There is no `CUR_FBC_CTL`, and i915 switches
  trickle feed off for it. The watermark field has 5 bits (i915 sets 6 for 64 pixels, the driver 16).
- A start finds the cursor and the surface of an instance that was killed, and puts the firmware's framebuffer back.
- Flips and cursor work on the MacBook Air: 60 frames per second over 900 flips, `glsuite --present`, the cursor looked right.

### Haswell

- The driver keeps the pipe, link and timing of the firmware. It shows the native size of the panel; smaller modes go
  through the panel fitter, which keeps their shape.
- The plane is off while size and fitter change. IPS and the LP watermarks are switched off before that.
- Page flips write `DSPSURF`; with vsync they wait for `DSPSURFLIVE`.
- Open: link training and mode setting from cold, HDMI and DisplayPort hotplug, backlight, EDID of the panel.

## 3D on Haswell (`rcs.cc`, `render_state.cc`, `layout.cc`)

`drivers/intel-common` holds the pipe hooks, batches, surface copies and internal draws, shared with `intel-xe`.
`intel-xe/eu` compiles the shaders; [intel-xe.md](intel-xe.md), "Gfx7.5 programs", lists the state they need.

- Batches run from the global GTT. Vertex and geometry shaders are SIMD4x2, fragment shaders SIMD8 and SIMD16.
- A vertex shader without inputs still needs a URB read length of 1. With 0 the engine locks up at the next
  `PIPE_CONTROL` (`ipehr 0x7a000003`).
- The pool may start at GPU address 0, where the framebuffer is. `HwSurf::bound()` tells from the pitch whether a surface
  is there, not from the address.
- Array slices: the hardware derives the rows between them (`ARYSPC_LOD0` or `ARYSPC_FULL`, depth and stencil always the
  latter), so `layer_of()` selects a layer by number and not by address.
- Stencil buffers are W tiles. Draws read and write them as Y tiles twice as wide and half as high, with the swizzle in
  the shader (`tile_swizzle()` in `render_rect.cc`). That view, and samples of depth seen as texels next to each other,
  may be larger than the 16384 texels of a surface: copies are drawn in parts then, whose surfaces start at a tile
  (`TileParts`). Gfx12 takes the same way for depth and stencil with several samples.
- Multisampling has 4 and 8 samples. Colour samples are array slices, depth and stencil samples are interleaved. There is
  no compression (MCS, HiZ). The PRM forbids signed integer targets with several samples when a channel is masked. The
  driver does not handle that case, and it was not tested.
- There is no viewport extents test before Gen8. The scissor rectangle is always on and cut at the viewport, as drawing
  inside the guardband would reach the pixels around it.
- Tiled copies of textures and targets come from the pool. When it is full and no copy can go, they use system memory
  (`HwCaps::system_copies`).
- Stream output keeps its write offsets in registers, saved to memory after each draw.
- Compute shaders run through the media pipeline (`render_compute.cc`): `MEDIA_VFE_STATE`, push constants by `MEDIA_CURBE_LOAD`,
  `GPGPU_WALKER`, shared memory in an L3 partition. Images are raw buffers (`HwCaps::raw_images`), the program packs and unpacks
  the texels: typed reads do not have all formats. The PRM (3D-Media-GPGPU Engine, p. 213) has two lists with the same title and an
  empty project column. The first ends at 64 bits (`R16G16B16A16_UINT`) and fits what Mesa does on Haswell, the second has 128 bit
  formats, too. Which one is for Haswell is open. Such a surface has at most 1 GiB (`HwCaps::raw_range`, Haswell PRM,
  `RENDER_SURFACE_STATE`, Height). Sandy Bridge counts 16 bytes an entry, up to 2 GiB.
- The counts of an indirect dispatch must not be 0 (Haswell PRM volume 7, "MMIO Registers for GPGPU Indirect Dispatch"). With
  0 x 5 x 5 groups the render engine of a Surface Pro 3 did not get done within minutes. A predicate skips such a walker.
- All graphics stages read and write storage buffers and images (`HwCaps::storage_range`, `gfx_stores`), as compute shaders do.
  From the Haswell PRM (2b: command reference, 2d: structures, 7: 3D media GPGPU engine):
  - Raw buffer surfaces have 1 to 2^30 bytes (2d, `RENDER_SURFACE_STATE`), which is the limit of a storage buffer.
  - Untyped messages need no header outside of pixel shaders, and without one only the execution mask selects the channels
    (7, data port messages). Pixel shaders leave out helper and discarded pixels with a predicate instead of the header.
  - `VS accesses UAV`, `GS accesses UAV` and `PS Accesses UAV` are set for stages that store, `PS UAV-only` when no target and no
    depth is written. With `UAV Coherency Required` in `3DPRIMITIVE` the hardware would flush between draws. The driver does not
    set it: a draw that reads or writes what an earlier one of the batch wrote starts a new batch, behind a flush.
  - `Early Depth/Stencil Control` is `EDSC_PREPS` with `early_fragment_tests`, and `EDSC_PSEXEC` for others that store: they
    run for pixels that fail the tests, too.
  - Vertex and geometry threads hold two vertices or primitives, four channels each, and all four have the same values. The
    first channel stores for them and its answer goes to the others. The VS unit switches off the half without a vertex in the
    execution mask (7, "Vertex Shader Stage"), the GS unit in its dispatch mask (2b, `3DSTATE_GS`, Dispatch Mode).
- Without a geometry shader the hardware counts the triangles of quads and polygons in `gl_PrimitiveID`
  (`HwCaps::polygon_ids`); a fragment program variant shifts the id.
- `gather4` cannot select green of R32G32 surfaces. Programs gather from surfaces of their own (`kBtGather`) with the format
  for `ld` messages, where green is in blue.

### Results on the HD 5000 (Surface Pro 3)

| Test | Result |
|---|---|
| 2dsuite | 2195 passed, nothing on the CPU (`draw_sw=0`) |
| glsuite, gltest | 101 and 30 passed, no draw or blit on the CPU (`pipe_sw=0`) |
| vksuite | 1336 checks, 0 failures, 59 dispatches on the GPU (`cs_sw=0`) |
| piglit, every fourth test, multisampling, geometry shaders and OpenGL 3.3 (2102), commit b753d612 with RC6 | 1887 pass, 207 skip, 4 warn, 4 fail: `large-float-texture` |
| piglit, depth and stencil blits, copies and mipmaps (221), commit a72d48fa | 189 pass, 32 skip, no blit on the CPU |
| piglit, viewport, scissor, clip, line and 3D texture tests (293), older | 252 pass, 37 skip, 4 fail |

DG1 fails the same 4 of the last row: smooth line coverage (2) and shaders over the instruction limit after inlining (2).
The warnings are `gl-2.1-point-smooth` and `ext_transform_feedback/tessellation` with `flat_first` for quads, quad strips and triangle
fans. The latter test warns by design: the order in which decomposed primitives are recorded is not defined.

`arb_texture_multisample-large-float-texture` takes the largest texture that can be created, 128 MB here, and adds a target of
8 to 64 MB for each of its 4 to 16 samples or layers without freeing any: 256 to 384 MB. The pool is the 256 MB aperture. A larger
pool does not help, as the first texture grows with it; this needs buffers that are bound on demand.

## 3D on Sandy Bridge (`render_state60.cc`)

`render_gen.cc` holds the limits of each generation (`HwCaps`) and calls the state packets through a `StateGen` table.
What differs from Gen7.5:

- Depth and stencil share one Y-tiled buffer, `D24_UNORM_S8_UINT` or `D32_FLOAT_S8X24_UINT`, with the same texels as the
  linear surface. A separate stencil buffer forces the hierarchical depth buffer on, which would need its own memory
  and resolves, and neither has a layout for array layers. The price is no hierarchical depth test.
- Stencil views read the byte out of these texels, also with 4 samples, and the shader moves it to red. Haswell has no
  stencil views: its multisampled stencil is a W-tiled surface of its own, which the sampler cannot read.
- Multisampled draws without targets (`HwCaps::empty_samples`) use the null surface in `R32_UINT`. An old Mesa commit
  (bac43b8bb7a) saw lock-ups with such surfaces on Gen6; the tests here, with 4 samples, ran without one.
- Surfaces have no channel selects and the command streamer cannot copy constants from memory. Both go into the
  shader variant: `CgOptions::tex_swizzle` and `pull_bufs`.
- Primitive restart works with an index of all ones and with points, lines, triangles and strips. Logic operations
  need UNORM targets. Other draws are declined with the reason.
- Textures use `VALIGN_2`, compressed ones, depth and layered targets `VALIGN_4`. Array layers are always `h0 + h1 + 11 *
  valign` rows apart.
- Every flush of the render cache and every depth stall follows a stall and a write without flush bits.
- 4x multisampling keeps the colour samples interleaved: resolves fetch by sample number, clears draw with all samples.
  Formats up to 64 bits a pixel and surfaces up to 4096×4094.
- Render targets of 128 bits a pixel cannot be Y-tiled and stay linear, layered ones through a linear shadow.
- `gather4` is only right for texels up to 32 bits. Texture gather becomes four samples in the shader.
- Barycentrics at the centroid are invalid for unlit pixels; those take the values at the pixel centre, which
  derivatives need.
- Geometry shaders get the odd triangles of a strip as vertices i, i+1, i+2 and reorder them themselves. With adjacency
  the parity comes from the primitive id, so primitive restart inside such strips is declined.
- The hardware has no geometry shader instances: the invocations run in a loop of one thread and collect their vertices in
  scratch memory. Together they may emit up to 1024, the most primitives FF_SYNC counts for a thread (Sandy Bridge PRM,
  volume 4 part 2, 2.4.4.1). Above that the draw runs in software, counted as `geometry shader invocations`.
- Stores of graphics stages are not implemented for Sandy Bridge. What its PRM says about them:
  - `DWord Scattered Write` has 8 or 16 channels (volume 4 part 1, 3.9.7), `DWord Atomic write` has 8, 13 operations and returns
    the old value (3.9.8). Both go through the render cache to buffer surfaces that are not tiled, take the channels from the
    execution mask and check sizes in units of 16 bytes. The list of render cache messages has no typed surface write for it.
  - Vertex shaders may write to memory; with the vertex cache disabled every vertex is processed by a thread (volume 2 part 1,
    3.1.1).
  - `Thread Dispatch Enable` in `3DSTATE_WM` says that the program may write a target; without it no pixel threads start.
  - The early depth test is always on, and how it works is "not visible to software". It discards pixels that would have no impact
    on the colour and depth buffers (volume 2 part 1, 7.5.2). `3DSTATE_WM` has no field that moves the tests.
  - The pixel mask of a thread is in its payload (R1.7, with a copy for kills).
- Compute shaders of Sandy Bridge run through the media pipeline, too (`render_compute60.cc`). The PRM documents threads,
  16 barriers and atomics on buffers with the old value returned. There is no shared local memory, no typed image access, no
  write below 32 bits and no `GPGPU_WALKER`. Mesa has compute from Gfx7 on.
  Measured with a probe on the MacBook Air, one `MEDIA_OBJECT` a thread:
  - All 13 atomic operations from 480 lanes on one dword: old values and result are those of one order of the operations.
  - Barriers of 8 and 48 threads, eight in a row: no thread went on early. Without them 375 of 384 checks were early.
  - Workgroups side by side, at most 48 threads: 2 of 24, 3 of 16, 6 of 8, 12 of 4 and 16 of 3, their threads started in
    turns or one group after the other. Each of the 16 barriers and 16 interface descriptors works, also in pairs that differ.
  - The next workgroup may use a barrier again after `MEDIA_STATE_FLUSH` has waited for all threads to be free: 150 groups of
    8 on 6 barriers, 40 groups of 48 on one. `n0` was 0 at every start and after every barrier.
  - Shared memory in a buffer, a part for each barrier id: writes, an atomic counter and reads of all other threads' values
    between barriers, up to 200 groups of 8 in 6 parts and 40 groups of 48 in one. No value was wrong.
  - Between the draws of a 3D program, 120 times: its picture stayed the same to the pixel.
  - A workgroup of 60 threads, all a GT2 has (12 units of 5, a GT1 has 6 of 4: PRM volume 1 part 1, 3.2.1), did not end twice,
    each time the first such group after a load of the driver. Since the driver resets the engine at its start, 36 of 36
    ended in three loads.
  - After draws, workgroups with a barrier and 52 threads or more never ended, 50 did. Unit numbers in `sr0.0` showed that
    unit 0 of both rows got no media threads. Sleep in RC6, the clock, an engine reset and `3DSTATE_VS` or `3DSTATE_WM` made no
    difference, an empty `3DSTATE_GS` did: all 12 units run threads after it. The state that draws leave keeps the units,
    although it enables no GS. The driver sends an empty one ahead of the media pipeline. Probably the groups of 60 that did
    not end after a load had the same cause, the state of the driver before; that was not checked.
    Draws do not get faster with an empty `3DSTATE_GS`: 39.0 ms for pixels and 6.45 ms for vertices with a long loop, both ways.
  - Threads start with 16 lanes on, dispatch mask `0xffff`. Instructions for lanes 16 to 31 were executed, too, although
    the mask has no bits for them. Programs of 32 lanes were not tried. Programs of 8 lanes have to switch lanes 8 to 15 off:
    a loop that only the lower 8 had left never ended.
  - 32 lanes are not worth building: 16 lanes instead of 8 saved 0 to 2 % with real work and 7 to 14 % with short programs.
    They would halve the registers per lane on top, which is an estimate, not a measurement.
  - Constants of `MEDIA_CURBE_LOAD` come behind `g0`, the inline data behind them.
  - A read of one OWORD block from a null surface never returns, the engine locks up, with the formats `R8G8B8A8_UNORM` and
    `R32_UINT`. The PRM says that it returns zeros.
  - The scratch space of `MEDIA_VFE_STATE` counts in KB, 4, 8 and 12 for the codes 3, 7 and 11. Its slots are numbered up to 71
    with 48 threads allowed, and they are not free again after a thread has ended: after the first 72, nearly all threads of
    a workgroup got slot 71, also in later batches. The end message was the one of the PRM. So this space is not used.
    Unit and thread number in `sr0.0` are different for all threads that run at the same time, 60 of 60 below 128. Programs
    find their part of the scratch memory with them.
  - Writes of 64 dwords, a fence, a barrier, reads of another thread's: no old data with a read of the same or another surface
    as the fence nor with the commit bit, 4 runs of 20 workgroups of 48 each. But the runs without any fence had none either,
    so this does not show that a fence is needed or which one works.
  - 3D to media and back takes 1.9 µs, 2.3 µs with a thread, the same flushes alone 1.2 µs, without setting 3D state again.
  - Data port messages have to have a header, as the PRM says: without it writes are lost and replies never come. It is
    `g0` with dword 2 cleared. A media thread has its barrier id (bits 27:24) and interface descriptor (8:4) there, the
    message takes them as global offset in dwords: barrier 1 moves every access by 64 MiB. Through a surface with a size
    such writes are dropped, with absolute addresses they hit other memory; the machine stopped in a run that did that.
  - An engine reset ends a thread that never ends, and the test suites pass after it.

  The shader compiler builds such threads (`eu/compute60.cc`, payload in `eu/cg.h`), the driver starts one `MEDIA_OBJECT` for
  each. Workgroups have at most 60 threads on a GT2 and 24 on a GT1, so 960 and 384 invocations with 16 lanes; larger ones are
  refused when the pipeline is made. OpenGL asks for 1024, so `GL_ARB_compute_shader` must not be announced. GT1 ran in the
  host test only. What the programs rely on beyond the probe:
  - Accesses of a thread are processed in order (PRM volume 4 part 1, 3.4), also on different surfaces. A fence is therefore one
    read whose answer is waited for, before each barrier and at the end of the thread.
  - Storage buffers that are not bound need a surface of 16 bytes for the fence, and the program knows that they are empty.
  - Surfaces check sizes in units of 16 bytes. The program compares every access with the size in dwords from the driver.
  - Shared memory is a part of a buffer, its start comes with the thread. It is not cleared.

  Counts of indirect dispatches are read by the CPU (`HwCaps::cs_indirect`), as each thread needs a command of its own. The
  server waits for the GPU before that. Without the wait a dispatch saw the counts from before the one that wrote them.

  Images are raw buffers as on Haswell (`HwCaps::raw_images`), read and written dword by dword. A texel of 8 or 16 bits is written
  by two atomics, which clear its bits and then set them, so texels beside it are not touched. A read of the same texel at the
  same time may see 0 and two different writes may mix; both need synchronisation in the API anyway. The base of a surface is
  aligned to 16 bytes, the program adds the rest. Gfx6 has no `f16to32` and `f32to16`, integer instructions convert half floats.
- `:uv` immediates do not work, although Mesa lists them for Gfx6: lanes 4 to 7 numbered with one shared the scratch memory
  of lanes 0 to 3. `:v` does, and the encoder refuses `:uv`. Scattered dword messages work for scratch memory, where Mesa
  uses them from Gfx7 on only.
- The sampler filters in steps of 1/64, 65 levels between two texels in the three formats measured.
- `gl_PrimitiveID` without a geometry shader counts the triangles of quads and polygons (`HwCaps::polygon_ids`). Behind the
  program for stream output it is 0 for triangles, so that program writes the ids itself.

Results on the MacBook Air (`8086:0116`), 1366×768, piglit with commit dd801b8b, the others with the geometry shader invocations:

| Test | Result |
|---|---|
| `2dsuite` | 2195 pass |
| `gltest` | 30 pass |
| `glsuite` | 96 pass |
| `vksuite` (2026-12-17) | 1405 checks, 0 failures, 57 dispatches on the GPU (`cs_sw=0`) |
| piglit, every fourth test, multisampling, geometry shaders and OpenGL 3.3 (2102) | 1745 pass, 347 skip, 4 warn, 6 fail |

The failures, from the logs of that run unless stated:

- `arb_framebuffer_object-blit-scaled-linear`: up to 4/255 away from a filter calculated in the shader. The filter steps of 1/64
  were measured with a program of their own (see above). Volumes 1, 2 and 4 of the PRM give no precision, Mesa gives 8 bits for
  Gfx7 and 8 (`anv_device.c` of hasvk) and nothing for Gfx6. That the steps are the cause here is inferred.
- `arb_texture_multisample-large-float-texture`: RGBA32F cannot be created with samples, it has too many bits to multisample
  here. Both `--array` variants report `GL_OUT_OF_MEMORY`. `--fp16` alone reads zeros and reports no error. Inferred from its
  source: it runs out of memory as well, and `create_float4_tex()` takes the error.
- `gl-3.3/fb-null-attachment` wants a window of 1920×1080 and fails at x = 1366, the width of the screen.

Haswell passes 140 tests that are skipped here. 54 ask for `GL_ARB_texture_cube_map_array`, 80 for 6 or 8 samples, and
`blit-mismatched-samples` for more than one sample count. 5 print no reason, by name they want 8 samples.

## Votes, helper invocations, derivatives, own targets and exchanges

`caps_hook()` reports these for every Intel chip. Checked for Haswell and Sandy Bridge against the PRM, the compiler in the EU
simulator and the batches of host tests, not yet on hardware.

- `kPipeFeat2GroupVote`: a thread is the group. That is 8 or 16 pixels or work items, 8 vertices on Sandy Bridge, and the two
  vertices or primitives of a SIMD4x2 thread on Haswell.
- `kPipeFeat2HelperInput`: R1.7 of the pixel payload has the mask of the lit pixels, with a copy in bits 15:0 that kills may
  change (Haswell PRM, 3D-Media-GPGPU Engine, page 622; Sandy Bridge PRM, volume 2 part 1, page 342).
- `kPipeFeat2FineDerivatives`: one `Align16` add whose swizzles take both operands from the pixel's own row or column. Sandy
  Bridge does it for 8 pixels at a time.
- `kPipeFeat2FloatExchange`: images are raw buffers here, so there is no surface format that limits atomics, and the surface that
  samples the same texture keeps its own.
- `kPipeFeat2TargetReads`: a draw that reads a range which open draws write starts a batch. The fence behind a batch flushes
  colour and depth, and the next one starts by invalidating the texture cache (`emit_fence()`, `emit_invalidate()`). Depth with a
  hierarchical buffer is resolved before it is sampled.
  - With a shadow in between (all of Sandy Bridge, linear textures on Haswell) the texture makes the shadow of its own target
    write back its texels. The draw then goes into the shadow again, which `shadow_drawn()` notes. Without that the linear
    texels counted as current, and what depth, layered and mipmapped targets had got from the draw was lost.
  - Stencil in one buffer with depth counts as a write to the depth buffer.
- Conversions to integers round toward zero, saturate and make 0 of NaN in one move (Sandy Bridge PRM, volume 4 part 2, 4.4.1;
  the same table in the Haswell PRM, Type Conversion).

## Native layouts of Haswell

Textures and depth buffers exist once, in the layout of the hardware (`HwCaps::native_layout`, `render_native.cc`). There is no
linear copy and no shadow that has to follow. `layout.cc` places them; a host test compares it with Mesa's `isl` for formats, sizes,
levels, layers and 3D (583311 checks).

| Surface | Layout |
|---|---|
| colour, 2D and cubes, arrays | Y tiles; levels and layers are named by number in the surface state |
| 3D textures | Y tiles, level l has 2^l slices beside each other |
| 1D textures | linear |
| depth | Y tiles, `HALIGN_8` for D16 |
| stencil | W tiles of their own behind the depth, 8 row alignment |

- `RENDER_SURFACE_STATE` knows X and Y tiles only. Copies of stencil take the Y view of the W tiles with swizzled coordinates.
- A 3D render target is a 3D surface with the depth of level 0 (`HwSurf::volume`) and names its slice. When such a surface is
  sampled, `MinimumArrayElement` does not count, so a blit takes a slice as a 2D surface with `X Offset` and `Y Offset`
  (`native_source()`). The PRM allows those for tiled surfaces, in steps of 4 and 2 texels.
- Images stay raw buffers for all formats. The program calculates the byte in the Y tiles (`Isel::y_tiled()`) from the place of
  the level and the distance of its layers, which are pushed for each image.
- The sampler reads no W tiles. A texture that samples the stencil (`HwCaps::stencil_views`, `GL_ARB_stencil_texturing`) gets a
  copy of it as R8_UINT in Y tiles (`r8_surface()`), a shadow made at the first use. Everything that writes stencil marks it as
  stale (`stencil_wrote()`), then the next use copies all levels and layers again. With samples it keeps their interleaving
  (`MSFMT_DEPTH_STENCIL`), which the PRM allows for `ld2dms`.

Surface Pro 3, the same tree (20565f1b), kernel and clients, with and without `native_layout`. Quake as in "Quake on the Surface",
modes as the game reports them, three runs each; `glbench raster` at 2160x1440 with a texture of 4096x4096:

| Test | without | with |
|---|---|---|
| Quake 640 x 480 windowed, linear window | 448.9, 449.5, 449.6 fps | 450.3, 452.9, 451.8 fps |
| Quake 640 x 480 windowed, X-tiled window | 558.7, 501.1, 557.7 fps | 579.0, 572.7, 577.2 fps |
| Quake 2160 x 1440 windowed, linear window | 106.7, 106.7, 106.7 fps | 106.8, 106.9, 106.7 fps |
| Quake 2160 x 1440 windowed, X-tiled window | 140.0, 140.2, 140.3 fps | 140.4, 140.3, 140.5 fps |
| sample 1:1 along rows | 1742 us | 1597 us |
| sample 1:1 along columns | 3637 us | 1725 us |
| sample minified, trilinear | 3383 us | 2014 us |
| sample magnified, linear | 874 us | 867 us |
| 16 layers, back to front | 2432 us | 2460 us |

So sampling gets faster where the texels are far apart in rows. Quake gains 3 % in the small window and nothing in the large one,
where depth and colour take the time; its textures are small. `glsuite` 142 pass, 1 skipped; `vksuite` 1677 checks, `2dsuite` 2203
pass, all without failures.

### Hierarchical depth

Depth buffers have a hierarchical buffer behind depth and stencil (`hiz_size()`, `hiz_place()`, `emit_hiz75()`).
`render_hiz.cc` in intel-common knows which levels and layers are current; `set hiz 0` in `/dev/fb0/ctl` turns it off.

- It has 16 bytes for 8x4 pixels in Y tiles. The hardware derives the place of layers from the depth buffer, with an alignment
  of 8 (Haswell PRM, "Hierarchical Depth Buffer"); the host test compares pitch, size and distance with `isl`.
- Clear, depth resolve and ambiguate are `RECTLIST` draws of whole 8x4 blocks. Level 0 is enlarged to them if that moves no
  layer; a smaller level whose size is no multiple of 8x4 has no hierarchical depth.
- Depth flush and depth stall are `PIPE_CONTROL`s of their own.
- A clear of a part of the buffer is a draw. Written as colour it needed a resolve and an ambiguate of the whole buffer, and
  Quake, which clears 640x480 of 2160x1440, went from 577 to 513 fps.
- With 4 or 8 samples a block has 8x4 samples, so sizes count the samples of each axis, and rectangles are aligned to 4x2 or 2x2
  pixels (PRM, "Depth Buffer Clear"). The host test compares them with `isl` as well.
- Not yet: the fast clear of aligned parts.

Surface Pro 3, one build, `set hiz 0` and 1; Quake X-tiled, modes as the game reports them, `glbench raster` at 2160x1440:

| Test | hiz 0 | hiz 1 |
|---|---|---|
| Quake 2160 x 1440 windowed | 140.9, 140.9, 140.9 fps | 213.8, 215.1, 214.4 fps |
| Quake 640 x 480 windowed | 577.3, 573.5, 578.3 fps | 608.3, 610.5, 608.2, 594.3, 603.1 fps |
| clear depth | 1079 us | 111 us |
| clear depth and stencil | 1332 us | 274 us |
| 16 layers, front to back | 837 us | 152 us |
| 16 layers, back to front | 2418 us | 1038 us |
| frame: clear, 16 layers, swap | 43.6 ms | 15.0 ms |
| 4 samples, 16 layers | 10534 us | 4464 us |

`glsuite` `depth_clears` and `depth_samples` compare clears, draws, blits and reads in random order with a model.

## Native layouts (design)

Textures and depth are built for Haswell, see above. This section stays as the plan for Gen6 and for fast colour clears on both.

The rule is in coding-style.md, "GPU Data Paths". The shared part (`intel-common`: surfaces only in the native layout, no
`render_shadow.cc`) belongs to the intel-xe work. This section says what Gen6 and Gen7.5 need from it, in its four steps.

Sources: [P] Sandy Bridge PRM, [M] Mesa 27 (`isl`, `blorp`, `crocus`), [L] Linux i915, [C] our code. Nothing here was tried on
hardware when it was written. "To check" marks what no source settles.

### Gen6 today [C]

| Surface | Linear original | Second copy |
|---|---|---|
| texture, one level | sampled linear | none, or the tiled target it was drawn in |
| texture with levels, layers, cube, 3D | filled by uploads | Intel level layout, but **linear**; all levels are copied again after any write |
| colour target above 128x128 texels | page flips, CPU, copies | Y tiles after a full clear, until the first write back |
| depth, stencil | gpu-srv allocates it | Y tiles, W tiles for the stencil of Haswell |
| multisampled | none | none: in the driver's layout already (`pipe_tex_size`) |

So no texture is tiled today unless it was a target. A window that flips is copied from Y tiles to linear once a frame. A
target that is written back stays linear until the next full clear.

What still needs linear rows: buffers and buffer textures, storage images (raw buffers, see below), 1D textures (one row gains
nothing), the rows of uploads and reads, and the firmware's framebuffer for text and panics.

### Step 1: sampled textures

- Y tiles for everything the sampler reads, with the layout of `tex_layout()`, which is right for both generations. Only the
  pitch (128 bytes) and the size (32 rows) are rounded up to whole tiles.
- The base of a surface is a page. Levels and layers are named by number in the surface state (as `layer_of()` does), no
  longer by an address inside the surface: that only works for linear ones.
- Uploads: staging rows in cached GTT pages, then a copy draw into the tiles (`rect_copies()`). The blitter copies Y tiles
  only after a switch that makes the engines wait for each other (see Blitter). It copies X tiles without one [L].
- Storage images of both generations are raw buffers (`HwCaps::raw_images`), the program calculates the address. In tiles it
  has to calculate the tile address, too. Until then a texture that is bound as an image is the one case for a linear layout.
  With the usage hint `kTexUseStorage` it starts linear. As that is only a hint, the conversion hook below
  stays necessary.

### Step 2: colour targets

| | Gen6 | Gen7.5 |
|---|---|---|
| up to 64 bits a pixel | Y tiles | Y tiles |
| 128 bits a pixel | X tiles or linear only [P, M] | Y tiles |
| `VALIGN_4` | depth, 4 samples; we use it for layered targets, too | all targets in Y tiles [M] |
| fast clear | none: no MCS before Gen7 [M] | see step 4 |

- `max_tiled_bytes` (8 on Gen6) becomes "which tiling for this format": RGBA32F targets go into X tiles, not linear.
- Scanout takes X tiles or linear, never Y [M, L]. Window buffers are therefore X-tiled on both, see "Scanout".

### Step 3: depth with separate stencil

| | Gen6 | Gen7.5 |
|---|---|---|
| packed depth and stencil | possible, but without HiZ [P] | not possible |
| separate stencil | only together with HiZ, both bits have to be equal [P] | independent |
| tiling of stencil | W | W |
| levels of stencil and HiZ | hardware knows level 0 only [P] | as for depth |
| sampler reads W tiles | no | no |

So on Gen6 steps 3 and 4 are one step. Haswell has step 3 already, in `create_tiled()`.

- Placement on Gen6 [M]: one image per level, each starting at a tile. Level 1 is below level 0, the others follow to its
  right. The driver gives the hardware the address of the level. Width and height stay those of level 0, so the layers of each
  level are `align(height of level 0, 2)` rows apart in stencil and `ceil(height / 8) * 4` rows in HiZ (`HZ_Height` in [P]).
  Depth itself keeps the normal level layout. This replaces the sentence above that neither has a layout for array layers.
- The PRM contradicts itself: volume 2 part 1, 7.5.4.1 names Y tiles for separate stencil, volume 1 part 2, 4.5.2.1 W tiles.
  Mesa uses W tiles. To check first, by reading a drawn stencil buffer back.
- Haswell keeps its layout: rows between layers for 8 row alignment, level named by number.
- Reading the stencil in shaders: crocus copies it into an `R8_UINT` texture before it is sampled (Gen7) [M]. We take the same
  way on both generations, only for textures that are really sampled as stencil, and again only after the stencil was written.
  Haswell gets stencil views by this, Gen6 keeps those it has. The copy uses the W swizzle of `tile_swizzle()`. Reading W
  tiles in the shader without a copy is the alternative; it costs a program variant and has no wrap modes or levels.
- `pipe_tex_read`/`pipe_tex_write` have to join and split packed texels: Z24 and S8 lie in two surfaces.

### Step 4: HiZ, fast clear, MCS

HiZ takes 16 bytes for 8x4 samples, an eighth of 32-bit depth [P, M]. Operations are a rectangle with a bit in `3DSTATE_WM`:

| Operation | When | Cost |
|---|---|---|
| clear | full depth clear | writes HiZ only |
| depth resolve | before anything else reads depth: sampler, copies, CPU | a pass over the surface |
| HiZ resolve | after depth was written other than by drawing | a pass over the surface |

- State per level and layer: clear, compressed with clear, compressed, resolved, HiZ invalid. A shadow map costs one depth
  resolve per use after drawing. The sampler reads the tiles in place, without today's copy.
- One clear value per surface. Another value needs a resolve of all levels and layers that still use the old one.
- Rectangles cover whole 8x4 blocks. Level 0 can be rounded up. Further levels: crocus uses HiZ there on Haswell only if their
  size is a multiple of 8x4, on Gen6 always. We start with the rule of Haswell on both.
- Gen6: no fast clear of D16 when the width is not a multiple of 16, and a valid clear value in `3DSTATE_CLEAR_PARAMS` before
  the first use [P].
- The PRM forbids HiZ while `3DSTATE_SF` antialiases lines, from Sandy Bridge on. Our smooth lines use that bit. On Gen6 a
  separate stencil needs HiZ, so it cannot just be turned off for them. crocus sets the bit and has no check for this. To
  check on the Air; if it matters, such lines need their coverage from the fragment program, which we do not have yet.
- Flushes around each operation differ: Gen6 wants a write cache flush before, then a depth stall and a depth flush after it.
  On Haswell flush and stall must be two commands, together they lock up the engine [M].

Colour on Gen7.5 only:

- Fast clear of single-sampled targets: 1 bit for 8x4 pixels of 32 bits in Y tiles, 16x2 in X tiles. Only 2D with one level
  and one layer, tiled, 32 bits a pixel and more [M].
- The clear colour has one bit per channel, 0 or 1, no integer formats. Other colours are cleared as today.
- Neither the sampler nor the display understands it, so a resolve comes before both. A window that is cleared and then
  covered by drawing has few blocks left to resolve, but the pass still runs.
- MCS for 4 and 8 samples: 8 and 32 bits a pixel. It must be cleared before the first draw. The sampler can use it, but our
  fetch has to read the MCS texel first (`ld_mcs`), as intel-xe will need, too.

### Scanout

- Both planes show X tiles (`DSPCNTR` bit 10), 4 KiB aligned, 512 byte pitch, at most 32 KiB and on Gen6 4096 pixels [L]. The
  offset of Gen6 moves from `DSPLINOFF` to `DSPTILEOFF`. Flips stay a write of `DSPSURF`. All buffers of a chain have to have
  the same tiling; a change of `DSPCNTR` takes effect with the same `DSPSURF` write (to check on the Air).
- The CPU sees such a buffer linear through a fence register. There are 16 on Gen6 and 32 on Gen7.5, for X and Y, not W, with
  a pitch in multiples of 128 bytes, and only in the aperture [L]. So fences are for plain colour buffers alone
  (gpu-3d-interface.md). All other CPU access goes through staging. Memory outside the aperture (`system_copies`) cannot be
  drawn by the CPU.
- The framebuffer for text can stay linear at first. Later it gets a fence, as Apple's firmware does it.
- **Address swizzling**: with two equal memory channels Linux lets GPU and display XOR address bits into bit 6 of tiled
  surfaces, 9 and 10 for X tiles, 9 for Y tiles (`TILECTL` 0x101000, `ARB_MODE` 0x4030, `DISP_ARB_CTL` 0x45000 bit 13). The
  driver does not set these, it uses what the firmware left. As long as all three agree, nobody notices. Before X tiles are
  shown they have to be read and set together. CPU access without a fence has to do the XOR itself, a reason not to do it at
  all.

### What the shared part has to offer

For intel-xe to agree to:

1. Tiling per surface instead of `tiled_y`: linear, X, Y, W, chosen by a hook of the generation from format, use and samples.
2. Layout per aspect, also a hook: address, pitch, rows between layers and tile offset for (aspect, level, layer), with the
   aspects colour, depth, stencil, HiZ, MCS. A formula with one level layout for all aspects does not fit Gen6.
3. Aspects bind separately, with "stencil needs HiZ" as a property of the generation.
4. State per level and layer with one function "prepare for this use" (draw, sample, copy, CPU, display), which calls
   `resolve` hooks. Generations without HiZ or MCS leave them empty.
5. A copy for reading of one aspect (stencil as R8), updated when it is used.
6. Conversion of a texture to another layout when it is first bound as a raw image.
7. Staging for uploads and reads behind `pipe_tex_write`/`pipe_tex_read`, with a place for the shared buffers of
   gpu-shared-memory.md as the source.

For gpu-srv: colour BOs of windows have no layout hook today, only depth has one (`pipe_zs_size`), and the software paths for
text and 2D write linear rows. They need a tiling that the driver chooses, and the driver has to provide the CPU view.

### Order, gain and switches

Each step gets a setting in `/dev/fb0/ctl` that returns to the simple path for new surfaces, to compare on one boot. No gain
has been measured on these chips. The one number we have is from DG1 (commit 71257773): the same fill takes 101 µs on Y-tiled
depth and 279 µs on linear colour.

| Order | Step | What should get faster | Measured with | Switch |
|---|---|---|---|---|
| 1 | textures in Y tiles | sampling; no second copy in memory; more work for small uploads | Quake; glbench `sample ...`, `update ... + draw` | `tile_tex` |
| 2 | X-tiled windows and flips | the copy per frame goes: 4 MB at 1366x768, 12 MB at 2160x1440 | glgears, Quake, `glsuite --present` | `tile_scanout` |
| 3 | colour targets always tiled | targets without a full clear, or after a write back | glbench `quad`, `blended`, 16 layers | `tile_rt` |
| 4 | separate stencil and HiZ | depth clears, hidden pixels, shadow maps without a copy | glbench `clear depth, window`, `16 layers, ...`; Quake | `hiz` |
| 5 | fast colour clear on Haswell | clears to 0 and 1; may lose by the resolve before each flip | glbench `clear colour ..., window`, `frame`; glgears | `fast_clear` |
| 6 | MCS on Haswell | multisampled drawing | glbench `4 samples`, `8 samples` | `mcs` |

- `glbench raster` runs the tests for these steps at window size: full clears, sampling along rows and columns, magnified and
  minified, 16 layers front to back and back to front, 4 and 8 samples, and frames with swap. It reads each picture back and
  reports wrong ones, so that no time comes from work that was skipped. `glbench` runs all tests.
- On Gen6 a Z24S8 window gains nothing from step 4 until the stencil is separate. libGL always takes Z24S8, so nearly all
  programs wait for it.
- X-tiled windows are second because they do not depend on the shared part as much as the rest: the display, gpu-srv and the
  choice of tiling.
- Risk: step 4 is the most likely one to lock up the engine, by its flush rules. It needs the Air and the Surface and somebody
  beside them.

To read on both machines before step 2, without changing anything: the three swizzle registers, the sizes of the memory
channels (`MAD_DIMM_C0` and `C1`), the fences the firmware left. gpu-srv logs them at its start, in lines with "tiling:".

Read on the Surface Pro 3, by the second gpu-srv after the boot: `TILECTL` 0, `ARB_MODE` 0, `DISP_ARB_CTL` 0x16661056 (bit 13
is clear), both channels 0x7a0010, no valid fence. So GPU and display agree there: no swizzling, although both memory
channels have the same size. Our driver writes none of these registers on Haswell, so they should still be the firmware's; that
the reset of the engines by the first gpu-srv changed them is not ruled out. On the Air: not read yet.

### Before the layout work

`glbench` of commit c87f0d11 on the Surface Pro 3 (HD 5000, 2160x1440), gpu-srv 7b491ed7, kernel ada2b6fe. Two runs, 0 wrong
pictures in both. The GPU ran at 750 to 850 MHz in the first part of the plain run. Times in µs; with layers and samples
for one layer of the whole window, 3.1 million pixels.

| Test | Plain run | `raster` run |
|---|---|---|
| clear colour 0 | 886 | 876 |
| clear colour 0.4 | 873 | 828 |
| clear depth | 1100 | 1070 |
| clear stencil | 248 | 240 |
| clear depth and stencil | 1359 | 1295 |
| sample 1:1 along rows, texture 4096x4096 | 2183 | 2123 |
| sample 1:1 along columns | 3845 | 3775 |
| sample magnified, linear | 2101 | 2024 |
| sample minified, trilinear | 3104 | 3221 |
| 16 layers, front to back | 834 | 852 |
| 16 layers, back to front | 2550 | 2555 |
| 4 samples, 16 layers | 10548 | 10462 |
| 4 samples, resolve | 3874 | 3868 |
| 8 samples | not supported | not supported |
| frame: clear, 16 layers back to front, swap without vsync | 47824 | 46378 |

- Along columns the linear texture takes 1.8 times as long as along rows. This is what step 1 should remove.
- The 16 layers of a frame alone take 41 ms, the clears of colour and stencil 1 ms. That leaves 4 to 6 ms for the swap with
  its copy from tiles to linear, the part that step 2 can save. Calculated from the other rows, not measured.
- 8 samples: the framebuffer was refused. Colour and depth would need 190 MiB of the 255 MiB pool; whether that is the
  reason was not checked.

Some tests of plain `glbench`, 1024x768: clear colour 207, clear depth 287, 16 layers of `quad` 181, `blended` 364 and `depth`
170 for each, `update 16x16 + draw` 27, `update 256x256 + draw` 164.

The Air has no numbers yet.

### Quake on the Surface

TyrQuake (NQ, GL) without changes to its renderer, linked to the libGL of the same commit. `demo1` of the registered game, 969
frames, three runs each, started at 60 °C or less. Main of 17 December 2026: gpu-srv 308dec3f, libGL d8a200af; i7-4650U, HD 5000.
Later numbers are in "Native layouts of Haswell".

```
echo set tile_scanout 1 > /dev/fb0/ctl      # or 0, for new windows
tyr-glquake -basedir /nfs -nosound -mem 64 -window -width 2160 -height 1440 +vid_vsync 0 \
    +vid_width 2160 +vid_height 1440 +vid_restart +vid_describecurrentmode +timedemo demo1
```

`vid_restart` is needed for `vid_vsync` and takes the size from `vid_width` and `vid_height`, not from the command line: without them
the game draws 800x600. `vid_describecurrentmode` prints the mode, and `flips` and `copies` in `/dev/fb0/ctl` count the frames.

| Mode the game reports | Linear window | X-tiled window |
|---|---|---|
| 2160 x 1440 windowed, flipped | 103.8, 104.3, 105.3 fps | 140.9, 141.3, 141.2 fps |
| 640 x 480 windowed, copied | 413.0, 414.7, 409.9 fps | 498.7, 497.7, 500.3 fps |

The package takes 16.9 W, 1.9 W over its TDP, of which the GPU has 10.6 to 10.8 W. It runs at 550 to 800 MHz with 1100 MHz
requested, most likely held down by the power limit. That is not proven: `GT0_PERF_LIMIT_REASONS` exists from Gen11 on (Linux,
`intel_gt.c`) and reads 0 here, the MSR for it (0x6b0) is not read yet. Of the CPUs one is asked for 1700 MHz, the others for 759
to 1200 MHz; their real clock was not measured.

Time on the GPU for a frame at 2160x1440, tiled, from timestamps around each batch. This and the rest of this section come from
servers built for the measurement, so compare their rates only with each other:

| Part | ms |
|---|---|
| drawing, 27 draws in 5.5 batches | 4.75 |
| clear of colour and of depth | 1.76 |
| uploads and small writes | 0.17 |
| idle | 0.53 |
| frame | 7.21 |

With one thing taken away, drawing takes: one pixel as scissor 0.06 ms, no depth test and no depth writes 3.12 ms, no colour writes
2.45 ms. So vertices, state and flushes do not matter, pixels and their memory do. Each draw in its own batch: world 3.74 ms, draws
without depth test 1.16 ms, blended ones 0.08 ms, models 0.04 ms.

- A flip waits for the GPU. Without that the GPU is idle for 0.7 instead of 6.8 % of the time, but the rate only goes from 138.4 to
  139.4 fps, most likely as the power limit then lowers its clock. At 640x480 it goes from 526 to 557 fps.
- No fast colour clears. The surface state of Haswell has one bit per channel for the clear value, so 0 or 1, and Quake clears to
  0.5. They also need a whole tiled surface of 32 bits per pixel or more without mip levels and layers, and a resolve before the
  surface is sampled, shown or read. What a program that clears to black would gain is not measured. MCS for samples is another matter.
- gpu-srv polls the fence for 90 % of a CPU. Sleeping until the interrupt of the fence saves 1.6 W and is slower: 114.9 instead of
  139.4 fps, 132.5 with `clock_floor`. A CPU that sleeps slows the ring between the GPU and the memory.

## Testing without a reboot

`echo load gpu-srv /nfs/<path>/gpu-srv > /proc/svc` replaces a running `gpu-srv`. Init asks the old one to stop first: it shows
the firmware's framebuffer, gives the engines a second to finish and stops them. The new one stops them again. The wait for a
draw ends when init asks: under a draw of 30 s on the Surface Pro 3 a `load` took 1.8 and 3.7 s.
Not tested on Sandy Bridge yet.

Open: a client does not learn that its draw was cut off. Its wait returns without an error; its contexts and buffers are gone
with the old server, so later GL calls fail with `GL_INVALID_OPERATION` and later Vulkan calls with `VK_ERROR_DEVICE_LOST`.
libGL does not read the reset status at all, and the new server counts from zero.

A `gpu-srv` that crashes or is killed leaves its engines running, and those of Sandy Bridge and Haswell ignore the bus master
bit: with the bit cleared, the memory a long draw wrote to still changed in all of 100 samples. Such writes once hit a page table.
So the kernel keeps the DMA memory of the driver (`kDevMapPciDmaKeep`, see device-model.md) until the next one has stopped the
engines and the planes show the firmware's framebuffer again.

Measured on the Surface Pro 3 (9ef52ac5) with a `gpu-srv` that ends at once, under a draw of 30 s: the kernel kept 251284 KiB
and nothing was written into 7.6 GB of other memory, which test processes held and watched for 40 s. The next `gpu-srv`, started at
once, met a busy render engine, reset it and released the memory. Two crashes in a row left as much free memory as before.
