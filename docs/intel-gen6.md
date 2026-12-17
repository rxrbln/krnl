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
  before such a surface and does not use its stolen pages, allocations go around it. On Haswell the plane first moves back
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
  of the Surface Pro 3 leaves these levels off; on Haswell the code has run only against registers in memory so far.
- Writes to GT registers (below `0x40000`) pass a queue that drops them when it is full. `Device::wr` waits for room.

## Blitter (`blt.cc`)

- 8, 16 and 32 bpp fills and copies, 1 bpp text, pixel reads through a cached buffer.
- The engine orders overlapping copies within one surface itself, in all 8 directions.
- Rows of `XY_MONO_SRC_COPY_IMMEDIATE` are padded to 16 bits, the command to 8 bytes.
- The self-test at the start checks all of this with the CPU. What fails stays on the CPU.
- Y tiles are copied by the render engine. The blitter can do it after a switch (`BCS_SWCTRL`, 1 to 16 bytes per texel
  were correct), but the two engines wait for each other: glgears at 2160x1440 fell from 126 to 55 frames per second.

## Display (`display.cc`)

Sandy Bridge validates a single active XRGB8888 primary plane on pipe A or B against the firmware
framebuffer before changing the GTT. It keeps the firmware mode. Apple's firmware scans out an X-tiled surface that a
fence shows linear in the aperture. The driver checks that fence, saves the image, turns off framebuffer compression and
the fences, and switches the plane to linear. Check `pipe`, `scanline`, `bcs` and
`bcs_seqno` in `/dev/fb0/ctl`. The blitter handles overlapping copies with a 64-byte aligned pitch.
On Sandy Bridge, immediate monochrome blits split glyphs into groups of whole rows up to 64 bytes
per command. Larger payloads corrupted terminal text on HD 3000. Wider rows use the CPU.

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
  the shader (`tile_swizzle()` in `render_rect.cc`). That view is limited to 16384 bytes, which is a pixel width of
  8192 with one sample, 4096 with 4 and 2048 with 8, for copies only.
- Multisampling has 4 and 8 samples. Colour samples are array slices, depth and stencil samples are interleaved. There is
  no compression (MCS, HiZ). The PRM forbids signed integer targets with several samples when a channel is masked. The
  driver does not handle that case, and it was not tested.
- There is no viewport extents test before Gen8. The scissor rectangle is always on and cut at the viewport, as drawing
  inside the guardband would reach the pixels around it.
- Tiled copies of textures and targets come from the pool. When it is full and no copy can go, they use system memory
  (`HwCaps::system_copies`).
- Stream output keeps its write offsets in registers, saved to memory after each draw.
- Compute shaders run through the media pipeline (`render_compute.cc`): `MEDIA_VFE_STATE`, push constants by `MEDIA_CURBE_LOAD`,
  `GPGPU_WALKER`, shared memory in an L3 partition. Images are raw buffers (`HwCaps::raw_images`), as there are no typed
  reads but of 32 bit formats; the program packs and unpacks the texels.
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
