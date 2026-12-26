# Intel Gen6 to Gen7.5 driver (`intel-gen6`)

`gpu/drivers/intel-gen6` drives integrated Intel graphics between G45 (`intel-i965`) and Broadwell. The generations
share the GTT format, ring buffer submission, the blitter and vec4 vertex shaders; Gen8 changes all of them.

| Chip | verx10 | State |
|---|---|---|
| Haswell GT1 to GT3, ULT, ULX | 75 | 2D, 3D and display, tested on `8086:0a26` (HD 5000) |
| Ivy Bridge GT1, GT2 | 70 | 2D, 3D, compute and display written for `INTEL_IVB_IDS`; nothing tested on hardware |
| Sandy Bridge GT2, desktop and mobile | 60 | 2D on the firmware scanout, tested on `8086:0112` (HD 3000) at 800×600 and `8086:0116` (MacBook Air 2011) at 1366×768; 3D tested on `8086:0116` with `glsuite` and `gltest` |

Facts come from Linux i915 (`gt/intel_ring_submission.c`, `gt/intel_ggtt.c`, `gt/gen6_engine_cs.c`, `display/`). What Sandy
Bridge can do after Intel's manual, with the state of the driver, is in [intel-gen6-prm.md](intel-gen6-prm.md).

On Haswell ULT GT2 (`8086:0a16`), `intel.vcs=1` enables
[hardware H.264 decode and IDR encode](intel-h264.md).

## Memory (`gtt.cc`)

- BAR0: registers in the lower half, GTT entries (32 bits each) in the upper half, mapped uncached (write-combining
  could merge or reorder register writes). BAR2: CPU aperture, 256 MiB here, write-combining.
- `FbDev::pixels` starts at the firmware framebuffer, whose entries stay. Behind it the aperture maps the rest of
  stolen memory and then system memory, at most an eighth of it.
- A BO the pool has no room for gets system pages of its own behind the aperture (`hw_sys_take`), and the system has them back
  when it is closed and the GPU is done with it. The limits are free memory, `sys_limit` and the free range of the GTT. The
  entries are cached, as those of shared buffers. Textures, depth and colour buffers keep their tiles there; what a plane, the cursor
  or a fence register reads stays in the pool, so a window buffer behind the aperture gets Y tiles and its flips are copies.
  SURFACE_STATE (PRM volume 4 part 1) allows tiles in "Main Memory", not in "System Memory (cacheable, snooped)". The entries of
  Sandy Bridge have no snooped kind, only uncached and LLC, so we read that as a rule for older chips; the tests below agree.
  Run on both generations, on Sandy Bridge with pages above 4 GiB, too; host test: `gpu/drivers/intel-gen6/test/run_sysmem.sh`.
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
  all draws except the rectangles of the driver.
- Pipeline statistics (`kPipeFeat2PipelineStats`, registers 0x2290 and 0x2300 to 0x2348, the same on both chips) are read before
  and after the draws of a query. Measured on Haswell with vksuite, not yet on Sandy Bridge; a host test runs the batches on a
  model of the counters.
  - The rectangles, clears, blits and HiZ operations of the driver have the statistics off in all stages. Before, they
    counted in `kPrimsGenerated` when they came between two draws of the query.
  - An interval ends where a draw of the program must not count: without a geometry shader (the driver's own program for stream
    output runs in that stage on Sandy Bridge), and for the clipper and fragments when the draw discards.
  - Sandy Bridge runs all invocations of a geometry shader in one thread and counts threads: the driver multiplies.
  - Haswell's `PS_INVOCATION_COUNT` is divided by 4. The PRM does not say so, only that helper pixels count; the factor is
    `WaDividePSInvocationCountBy4` in Mesa. Measured: 1024 for a triangle over 1024 pixels, 3840 for 960 triangles of one pixel.
  - Compute invocations: dispatches with counts known to the CPU are added up there, as all of Sandy Bridge, which has no
    such counter. `TS_GPGPU_THREADS_DISPATCHED` counts the active channels of indirect ones on Haswell.
  - The VS counter depends on the vertex cache. The last line of a line loop is not in `IA_PRIMITIVES_COUNT` (PRM, "Objects Generated").
  - Neither PRM knows a depth bounds test, so it is not reported.
- A request that makes progress has 10 s (`kRequestUs`), from when the one before it was done. Then it counts as locked up, too
  (`request takes too long`): an endless loop in a shader must not keep the GPU from all other programs.
- It is checked when somebody waits for a fence or polls one, and by `rest_hook` while work is unfinished. `recover()` names
  the request that hung and the last one that was lost; see "GPU resets" in `gpu-3d-interface.md`.
- The kernel ends a call to the server after 5 s. libGL and libvk poll a fence before they read pixels, textures, buffers
  or query results, so longer draws are fine.
- After a reset the ring runs before the setup commands of the engine go in, then drawing goes on (`rcs: restarted`). The
  engine counts as back when a fence behind the setup is answered within 100 ms.
- Otherwise the device is lost (`rcs: disabled`, `FbDev::hw_lost`): fences are not passed, queries are lost, pixels are not
  read, the CPU may still write the screen. `rest_hook` resets the lost engine again after 1 s, 2 s, 4 s and so on, 8 times,
  and ends the state when all engines answer (`gt: the engines answer again`). It needs a pause of 50 ms without requests.
  - A reset during the copy for a read ends the fence, not the copy, so the read fails instead of returning old pixels.
  - `gpu/drivers/intel-gen6/test/run_lost.sh` runs the driver on a model of the engines: resets that work, that do not end, after
    which the ring answers nothing, and that never work, for both engines and chips.
  - Surface Pro 3, a test build that took the first two resets of the render engine as failed: the client got errors,
    the third reset brought the engine back, then gltest and glsuite passed. Sandy Bridge ran only the host test.
- The GT clock is RP0 from a submission until gpu-srv had no request for 50 ms and both engines are done, then RPn.
- Then the GT may sleep (RC6). The first access to a GT register takes forcewake (`Device::wake`), `rest_hook` releases
  it. No state of the pipeline is kept, so the next command is preceded by the setup of the engine again.
- Shaders and buffers that a client gives back are released when the fence of the work queued by then has passed
  (`fence_hook()`), by the next request or 50 ms after the last one. The server waits for the GPU only when it needs their
  memory. MacBook Air, a client that uses and deletes 32 programs while another one draws a second at a time: 2.9 ms for each
  and 3.7 ms at most, before 121 and 985 ms. Writes to buffers and textures still wait for the GPU.
- GTT entries, display registers, fences in memory and the residency counter (`0x138108`) do not wake the GT. The
  timestamp runs on in RC6 on Sandy Bridge.
- The driver asks for RP0 itself and does not use the thresholds of the hardware (`RP_CONTROL`). HD 3000, sampled every 10 ms: 1200 MHz
  while awake, in glgears as in single clears and reads. Twelve runs of `glbench raster` in a row once brought it down to 500 to 1100 MHz
  with 1200 requested, the same runs later only to 1100. What held it down is not known, the power limit is likely.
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
- Y tiles are copied by the render engine. The blitter of Sandy Bridge has none (PRM volume 1 part 2, 4.5.5: "Linear and X-Major
  only"). That of Haswell can do it after a switch (`BCS_SWCTRL`, 1 to 16 bytes per texel were correct), for which the manual asks
  for a flush, so the two engines wait for each other: glgears at 2160x1440 fell from 126 to 55 frames per second.
- Large reads go through 2 MB of cached memory. The GPU writes one half while the CPU copies from the other (`read_bands()`).

## Tiled colour buffers (`tiles.cc`)

Buffers with the hints target and scanout in a format of the plane (BGRA8, also sRGB) get X tiles from `color_layout`, 512 bytes x
8 rows each. Buffers with the hint target alone (renderbuffers, windows that are copied to the screen) get Y tiles.
`tile_scanout` starts on, `set tile_scanout 0` makes new buffers linear. The firmware's framebuffer stays linear. The first buffer
with `kGemFlagScanout` is placed there, as `kDrmCapBoScanout` in the answer tells the client. On a machine with a
console that is the terminal, for as long as it runs. A program that gets the screen itself was not tried on this hardware since. Windows have two tiled buffers. `tiled=` in the status counts the
buffers in tiles.

Surface Pro 3, glgears at 2160x1440 with both buffers linear and in tiles: 194 and 330 frames per second, 60.0 each with vsync.

Surface Pro 3, `glbench raster` with `tile_scanout` 0 and 1, in us: clear colour 968 and 716, large texture along rows 2161 and 1711,
along columns 5290 and 3649, magnified 2065 and 828, trilinear 3317 and 2712, 16 layers back to front 2562 and 2455, frame with swap
46394 and 41878. One run each, the clock of the CPU was not noted. Depth, stencil and 4 samples did not change.

MacBook Air at 1366x768: `tiletest 300` has 62 checks and none failed, glgears shows 59.8 frames per second with vsync. Without vsync it
shows 320 to 378 linear and 772 to 971 in tiles. `glbench raster`, medians of six runs each with the GPU at 1200 MHz (1100 at least):

| us | linear | X tiles |
|---|---|---|
| clear colour | 296 | 291 |
| large texture along rows, along columns | 1719, 1720 | 621, 631 |
| magnified, trilinear | 1719, 1726 | 401, 1018 |
| 16 layers back to front, front to back | 1721, 155 | 399, 75 |
| frame with swap | 8455 | 6876 |

Off the screen, buffers are in Y tiles (`tile_rt`, on): 128 bytes x 32 rows, the fastest for the render engine and the sampler. There
is no second copy. Draws, reads, uploads, 2D commands and blits use these tiles:

| Access | Unit |
|---|---|
| draws, sampling, blits | render engine |
| fills and copies of 2D commands, also between tiles and rows (`tiles_2d()`) | render engine; a copy within the same pixels goes through `staging` |
| text of 1 bpp | pipe of gpu-srv |
| reads by the CPU | render engine to cached memory, fewer than 24 texels one by one |
| pixels the CPU only writes | aperture behind a fence with the bit Tile Walk |

`glbench` in us, before (linear rows and a Y-tiled copy from a full clear to the first read) and now, both on the same kernel. MacBook Air: one
run each, GPU at 1200 MHz. Surface Pro 3: means of two alternating runs, each started at 58 °C or less.

| us | Air before | Air now | Surface before | Surface now |
|---|---|---|---|---|
| copy of a 1024x1024 texture to a renderbuffer | 582 | 588 | 494 | 490 |
| the same after `glReadPixels` read the renderbuffer | 1769 | 587 | 787 | 492 |
| `glReadPixels` of the renderbuffer | 3806 | 3242 | 3536 | 2250 |
| `glReadPixels` of the window (1366x768, 2160x1440) | 4099 | 2639 | 11063 | 6773 |

glgears (529 frames per second at 2160x1440) and Quake did not change (Air, `timedemo demo1`, 1366x768: 312 to 321 before, 313 to 321 now).
4 of 12 runs of `sample magnified` and `sample 1:1` on the Air took up to three times as long as the others: not reproduced in 40
later runs (spread up to 6 %), cause unknown. The slow runs were on kernel 903193cc, with the battery charging and read errors of the
SSD in the log, the later ones on 30d26f65. Above 90 °C the GT clock fell to 1100 MHz although 1200 MHz were requested.

Linear are: the firmware's framebuffer, where the kernel writes its log; buffers shared with clients; buffer objects and buffer
textures; 1D textures, as one row gains nothing; 2D surfaces without a hint; and all of them if the GPU swizzles address bits.
Draws and the sampler use these rows where they are (`HwCaps::color_shadows` is off). `shadows` and `shadow_kib` in
`/dev/fb0/ctl` count copies of surfaces and what was converted to and from them, and have to stay 0 unless the GPU swizzles
or `tile_tex` is 0. One copy is left: the sampler reads no W tiles, so a program that samples the stencil
(`GL_ARB_stencil_texturing`) gets it as R8_UINT, see "Native layouts of Haswell". `stencil_copies` and `stencil_copy_kib` count these.
To see them: `cat /dev/fb0/ctl` before and after a program; they count from the start of gpu-srv.

Buffers may have pages of their own behind the aperture. Draws, copies, blits and reads of tiles work there. These paths take only buffers in
the pool and refuse others: the screen (`show()`), `hw_read_rect`, and fences, so the rows that the CPU writes to tiles go through cached memory.

- `color_show` writes pitch, offset and `DSPCNTR` only if they change, then `DSPSURF`, which takes up all of them at the next
  vertical blank. `hw_set_scanout`, a mode change and the stop of gpu-srv go back to linear rows in the same way.
- An instance that was killed may leave tiles on the screen. `display_take` finds them by their address, which is not that of the
  firmware's framebuffer, and makes the plane linear before any memory is given back. Tiles at that
  address are the firmware's if a fence shows them as rows (Apple), else they are left from half a flip.
- A gpu-srv from before X tiles stops on such a plane (`the plane shows a tiled surface`) and goes on with `boot-fb`, so the screen
  cannot be read. Load the present one over rshd: `echo load gpu-srv <file> > /proc/svc`. Tried on the Surface.
- `color_2d` in X tiles: the blitter fills, copies (linear to tiles and back, too) and draws text in X tiles, with the pitch in dwords.
  Pixels of 64 and 128 bits are copied as several, fills of them are refused.
- `color_cpu_begin` copies what the CPU reads from X tiles to cached memory with the blitter, and `color_cpu_end` copies it back if the CPU wrote.
  Fewer than 24 texels are read one by one without a fence. An uncached read of 32 bits takes 83 ns on the HD 3000, with a fence or without.
  On a Surface Pro 3 both ways take the same time at 16 texels, about 9 us for a request (8 texels: 7.5 to 8.2 us one by one, 32: 11).
  Reading the window of 1366x768 took 94 ms that way and takes 3.2 ms now, 3.0 ms from linear rows (`glbench read`).
- Pixels that the CPU only writes go to the aperture behind a fence register, 16 on Gen6 and 32 on Gen7.5. The least
  recently used one is taken, freeing the buffer gives its register back. A reset of the
  engines keeps the registers (PRM volume 1 part 2), so they are cleared when the driver stops, and at the start before the
  entries of the GTT change.
- The self-test of the blitter runs again in X tiles, with the CPU behind a fence. If both do not see the same tiles, or if
  the GPU swizzles address bits in another way than the display (`tiling:` in the log), all buffers stay linear.
- `plane_tiled`, `plane_stride` and `plane_offset` (in the pool) in `/dev/fb0/ctl` are read from the registers of the plane.
- `set crc 1` has the pipe calculate a checksum of each frame of the plane (`set crc 2`: behind cursor and colour conversion), until
  `set crc 0`. Each read of the status then waits for the end of a frame and shows `crc_frame` and `crc`. Haswell has one sum,
  Sandy Bridge three. `set plane_tiled 0` shows tiles as rows, to prove that the sum sees it.
- `tiletest [flips]` compares tiled buffers, for the screen and off it, with a linear one after the same commands, read through a fence and through a copy by the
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

### Connectors and EDID (`outputs.cc`)

- Sandy and Ivy Bridge (CPT/PPT) find their ports by the PCH straps: LVDS bit 1 of `0xe1180`, "port detected" bit 2 of HDMI
  B/C/D (`0xe1140`, `0xe1150`, `0xe1160`), of DP B/C/D (`0xe4100` + 0x100 n) and of DP A (`0x64000`). The DAC is always probed.
  Haswell reads the Lynx Point fuse straps (`SFUSE_STRAP` `0xc2014`: DDI B bit 2, C bit 1, D bit 0, DAC off bit 6); DDI D and
  the DAC exist on LPT-H only, the ULT parts (device IDs 0x0Axx) have LPT-LP.
- GMBUS pin pairs (GMBUS0, SNB vol. 3 part 3, IVB vol. 3 part 4): 2 analog, 3 LVDS, 4 port C, 5 port B, 6 port D. The SNB text
  lacks the 101b row (port B); IVB and i915 have it. The same numbers hold for LPT (2 is LPT-H only).
- A digital EDID on the DAC (DVI-D behind DVI-I) and an analog one on a digital port are not taken.
- DP and eDP answer over AUX first: DP A at `0x64010`, the PCH ports at `0xe4110` + 0x100 n, data at control + 4. Send bits:
  400 us timeout, the PRM default precharge (DP A 3, PCH 5, in 2 us), a 2 MHz bit clock: cdclk / 2 = 200 for DP A (400 MHz on
  SNB/IVB), raw clock / 2 for the PCH (`RAWCLK_FREQ` `0xc6204` in MHz, 125 → 63). Ports with both straps try AUX, then GMBUS,
  so a DP++ port with an HDMI sink works. The link rate is capped at 2.7 GHz.
- eDP is DP A, or DP C/D when `PP_ON_DELAYS` bits 31:30 select them. While the panel is off, AUX needs VDD: `PP_CONTROL` bit
  3, every write with the key `0xabcd` in 31:16, then the power-up delay of `PP_ON_DELAYS` 28:16 (100 us units). After VDD
  goes off the next VDD waits the power cycle delay of `PP_DIVISOR` 4:0 (100 ms units, programmed + 1).
- gpu-srv gets the EDID of the lit port. Monitors list their EDID timings within the sink, 350 MHz and the pool; panels the
  native timing and the sizes the fitter shows.

### Mode setting on Sandy and Ivy Bridge (`modeset.cc`)

Monitors get a timing of their own when gpu-srv asks for another size; panels keep their timing and the fitter scales.
A failed mode set falls back to the EDID's preferred timing. The sequence is that of the PRM "Display Mode Set Sequence"
(SNB vol. 3 part 2 section 1.1.2, IVB vol. 3 part 3 section 2.1):

- Disable: backlight and panel power off (wait for the sequencer), planes, pipe (wait for its state bit), PCH DP port, fitter;
  then either the eDP port, its PLL and the 120 MHz CPU reference, or FDI TX/RX (IVB clears auto-train in the same write), the
  PCH port, the transcoder (wait, IVB clears the timing override of `TRANS_CHICKEN2` `0xf0064`), `TRANS_DP_CTL` with port none,
  the `DPLL_SEL` enable, the PLL if no other transcoder uses it, PCDCLK, the FDI PLLs.
- Enable: the non-spread reference (SSC only for a panel the firmware ran on SSC); for eDP the CPU output and its PLL
  (`DP_A` 17:16 frequency, bit 14); else the FDI RX PLL, PCDCLK, the TX PLL. Then pipe timings and M/N, WM0, the pipe, the
  plane; FDI training; the LVDS port (before its PLL, PRM LVDS register); the PCH PLL, `DPLL_SEL`, transcoder timings and DP
  M/N, `TRANS_DP_CTL`, IVB timing override, the transcoder; the port (DP in pattern 1); panel power (after the power cycle
  delay); DP link training (`dp_link_train` of intel-common); the eDP backlight bit.
- PCH PLL: ref 120 MHz, dot = ref (5 (M1 + 2) + M2 + 2) / (N + 2) / (P1 P2); limits of i915 (`intel_dpll.c:201`, `:214`, `:227`)
  within the PRM table; the closest dividers within 0.5 %. PCH DP uses the fixed dividers of `g4x_dp.c:39`. CB tune follows
  the PRM rule M / N < 21 with the actual N divisor (example 1: N 4, M 83); i915 compares with the programmed N (`intel_dpll.c`
  `ilk_needs_fb_cb_tune()`), which sets it far less often.
- FDI: lanes for the clock with 5 % headroom at 2.7 GHz (`ilk_fdi_compute_config()`). Sandy Bridge trains pattern 1 until bit
  lock and pattern 2 until symbol lock through the vswing entries 0x00, 0x3a, 0x39, 0x38 (no SNB FDI_TX_CTL in the PRM; entries
  of i915 `intel_fdi_regs.h:56`, the same codes as the IVB PRM), pattern 2 going on from the entry of the bit lock. Ivy Bridge
  trains by hand (each entry twice, links off between attempts, composite sync, FDI delay 0x90) for all steppings, as i915
  does; the PRM auto-train is not used.
- Ivy Bridge pipes B and C share FDI lanes (`SOUTH_CHICKEN1` `0xc2000` bit 12): B gets 4 lanes only with C off, C at most
  2; the share is set for B with up to 2 lanes and for C, and changes only with FDI B and C off. A mode that does not fit is
  refused before anything goes dark.
- The CPU eDP port drives at most swing 2 and pre-emphasis 2 (i915 `g4x_dp.c:1374-1380`); the codes are those of the PRM
  DP_A tables. SNB pairs swing 0/1 and 1/2 on one code ("400/600 mV"), IVB has no 0.6 V + 6 dB code.
- WM0 for a new timing: plane by rate, cursor by lines at the WM0 latency (bits 5:0 of `0x145d10`), as `ilk_compute_wm_level()`;
  clamped to 127 and 31 (SNB) or 63. The LP watermarks are off during the mode set.
- Sandy Bridge now has `hw_set_mode` as Haswell: the panel of the MacBook Air goes through the fitter.
- Host model and tests in `tmp/gen6-disp` (not committed).
- Ivy Bridge takes over the firmware's display as Haswell does (`display_init()`: the firmware timing stays when a size fits),
  the pipe is the one whose `PIPECONF` and plane are on (`find_pipe_ivb()`). Planes have `DSPLINOFF` and `DSPTILEOFF` as on
  Sandy Bridge, trickle feed off in plane and cursor (i915 `i9xx_plane.c:165`, `intel_cursor.c:405`), cursors at the pipe
  stride with `CUR_FBC_CTL` as on Haswell. Underruns and CRC completion are in `GEN7_ERR_INT` `0x44040`, the CRC of the pipe
  is that of the fitter (2 at bits 30:29, result `0x60064`, i915 `intel_pipe_crc.c:337`). No LP watermarks yet.
- Open: interlaced modes; HDMI 12 bpc and audio; HDMI clocks below 25 MHz
  (multiplier); the IVB "enable during vertical active with inverted VSYNC" HDMI workaround; backlight PWM (the firmware's is
  kept); eDP on PCH port D without the VBT.

### Haswell (`modeset_hsw.cc`, `iclk.cc`)

- The firmware's pipe, link and timing are kept as long as gpu-srv asks for nothing else; the panel shows its native size,
  smaller modes go through the fitter. The plane is off while size and fitter change; IPS and the LP watermarks are off.
- Page flips write `DSPSURF`; with vsync they wait for `DSPSURFLIVE`.
- Ports: eDP is DDI A when its strap (`DDI_BUF_CTL_A` bit 0) is set; it has 4 lanes with the lane capability bit 4, else
  2 and DDI E has the other 2 for FDI. DP or HDMI on DDI B to D from the fuse straps. AUX: DDI A on the CD clock / 2 MHz,
  the PCH ports on 125 MHz (LPT-H) or 24 MHz (LPT-LP) / 2 MHz, precharge 3, timeout 1600 us; LPT-H retries a failed DPCD
  read with divider 72 (PRM AUX_CH_CTL note). Rates up to HBR2 (ULX HBR); pixel clock limits: the CD clock
  (450 MHz, 540 alternate, ULX 337.5), DVI 165, HDMI 300, VGA 171.4 (FDI x2 at 2.7 GHz) and 180.
- Mode set (vol. 11a "Display Mode Set Sequence" for DP, HDMI/DVI and CRT, p.166-178): power well 2 (`PWR_WELL_CTL2`
  request, wait for the state), off on the pipe and on any other pipe on the same DDI, then on. Disable: backlight, planes,
  `PIPE_CONF` (2 frames), `TRANS_DDI_FUNC_CTL` with DDI select none, fitter, `TRANS_CLK_SEL`; for VGA the DAC, the PCH
  transcoder, the timing override, the VGA clock and FDI RX before DDI E (PRM workaround); `DDI_BUF_CTL`, `DP_TP_CTL`,
  wait for idle, panel power, `PORT_CLK_SEL` none; PLLs no port selects are disabled, `CLKOUT_DP` only when no PLL uses the
  PCH SSC reference any more.
- DP: `PORT_CLK_SEL` on the LCPLL output for the rate, DDI translations (vol. 11a p.222-224), `DP_TP_CTL` pattern 1 and the
  buffer, training through `dp_link_train` (swing at most 2), idle pattern, then `DP_TP_STATUS` min idles and normal for
  DDI B to D; DDI A has no status register and goes to normal after `PIPE_CONF`. eDP uses the EDP transcoder (`0x6f000`) with
  input A on/off (pipe A) or B/C, `PIPE_VTOTAL` copied for B/C. MSA: synchronous clock, 8 bpc.
- HDMI/DVI: a free WRPLL (`wrpll.h` of intel-common, LCPLL reference), `DDI_BUF_CTL` enabled after `PIPE_CONF`.
- VGA (LPT-H only, refused if DDI A has 4 lanes or another DDI runs on the SPLL or on the PCH SSC): `CLKOUT_DP` over the
  sideband (`SBI_*` `0xc6000`, iCLK `SSCCTL1`, FDI mPHY reset in `SOUTH_CHICKEN2` and the mPHY table, `GEN0`), SPLL on the
  SSC at 1350 MHz, `FDI_RX_MISC` power down, TP1-to-TP2 time and delay 0x90, RX PLL and PCDCLK, DDI E with the FDI
  translations and the TX BMU workaround (`0x6c01c` 24:12 = 0x1a28), auto training at each translation entry twice; then
  the VGA pixel clock (iCLK `SSCDIVINTPHASE5`/`SSCAUXDIV5`: divisor 172.8 GHz / f in 64 phase steps, 20 MHz with the final
  /2), `PIXCLK_GATE`, the PCH transcoder with the timing override, the DAC.
- WM0 latency from the new field of `SSKPD` (bits 63:56, else 3:0), cursor up to 63; `WM_LINETIME` (`0x45270`) gets the line
  time and on pipe A the IPS line time. With one other pipe running, the planes wait for 2 of its vertical blanks.
- Open: backlight PWM (the firmware's is kept), interlaced modes, HDMI 12 bpc and audio, power well 2 is never released,
  the HSW-X0 `TRANS_DDI_FUNC_CTL` workaround, LPT:H:A stepping (FDI RX power down always programmed), hotplug.
- DDI C trains at pre-emphasis 0 only: vol. 2c p.614 `DDI_BUF_CTL` "Only the 0dB selections can be used for DDI C" (no
  project tag; not in the BDW PRM, i915 does not limit it).

### Boot policy and hardware tests

- Fastset is the default: the firmware's pipe, port and timing stay when its plane is linear and its size fits; gpu-srv's
  size requests then get a timing of their own (monitors) or the fitter (panels).
- `intel_gen6_modeset=1` on the kernel command line (`usr::cmdline_has()`, `user/common/cmdline.h`) sets the preferred EDID
  timing of the lit port's sink at boot (Sandy Bridge and Haswell); without a known lit port the first port with a sink.
  Haswell does the same when the firmware's plane shows X tiles or no size fits. A DDI the firmware left on without a
  transcoder goes off before it is enabled.
- Without a firmware framebuffer the driver finds the sinks first, maps the scanout for the preferred timing at GTT offset 0
  to the start of stolen memory (below `0x1082c0` reserved, else the last MiB), or to system pages when stolen memory is too
  small, and anchors the pool there; the mode set follows. The plane reads through the GTT, so the pages need not be
  contiguous; the base is 4 KiB aligned (256 KiB at 0), the 128 PTEs behind the surface are mapped with the pool, the linear
  stride is a multiple of 64 bytes and at most 32 KiB (HSW vol. 2c p.725-727, the same limit in SNB/IVB `DSPSTRIDE`).
- After a mode set WM0 and the line time are those of the new timing; the LP watermarks of self refresh are computed again
  when self refresh was on.
- Order on hardware (TWO, desktop Haswell with LPT-H; Surface Pro 3 for eDP on DDI A):
  1. Fastset: boot unchanged, the firmware's picture stays, `/dev/fb0/ctl` lists the modes of the sink.
  2. `intel_gen6_modeset=1`: full mode set at boot ("full mode set at boot on port" in the log), picture at the preferred
     timing, DP links trained ("dp: link trained").
  3. Mode changes through gpu-srv on the same port (HDMI on a WRPLL, DP at HBR2, VGA over FDI).
  4. Port switches: HDMI, DP and VGA in turn on pipe A and next to each other; a DP sink on DDI C trains at pre-emphasis 0.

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
- 16 viewports with scissors, chosen by the last stage before the rasterizer. The index and the layer are in the vertex
  header whatever stage wrote it (PRM: the GS unit reads them "even if disabled"), so vertex shaders choose them, too.
- Cull distances have a mask of their own in `3DSTATE_CLIP`, with the clip distances eight in all.
- Sample shading (PRM, `MSDISPMODE_PERSAMPLE`): subspans of a thread hold consecutive samples, from the pair in bits 7:6
  of g0.0 on, so the number of a sample follows from its slot. Only one of the SIMD8 and SIMD16 programs may run. The
  coverage of the pixel is in the payload, a sample mask goes with the colours in either width, and the pixel interpolator
  gives the barycentrics for `interpolateAtSample()` and `interpolateAtOffset()`, as on Gfx12. Those of the centroid
  may be wrong for unlit pixels (PRM, `3DSTATE_WM`, Barycentric Interpolation Mode), which take the pixel centre. This follows
  the PRM only: on a Surface Pro 3 `centroid_inputs()` of glsuite gives the same largest error with and without it.
- There is no viewport extents test before Gen8. The scissor rectangle is always on and cut at the viewport, as drawing
  inside the guardband would reach the pixels around it.
- Tiled copies of textures and targets come from the pool. When it is full and no copy can go, they use system memory
  (`HwCaps::system_copies`).
- Stream output keeps its write offsets in registers, saved to memory after each draw.
- Four vertex streams. The control data of a geometry program holds two bits of stream for each vertex instead of the strip
  ends, and the topology has to be points (PRM, `3DSTATE_GS`, Control Data Format). The stream output stage stays on for such
  a program also without buffers: off, it ignores Render Stream Select and points of all streams are drawn. It ignores
  a stream without declarations, also for the counters (PRM, Stream Output Function), so that one gets a declaration for
  a buffer that is off. With all four buffers in use there is none, and the primitives of such a stream are not counted:
  a declaration for a buffer in use would move its offset by the pitch for each vertex, also without data (PRM,
  `SO_WRITE_OFFSET`). The PRM does not say what an empty one without any buffer does.
- Tessellation uses the hull shader, tessellator and domain shader (`emit_tessellation()`). It runs on a Surface Pro 3 (GT3). From the PRM:
  - The semaphores of the hull shader are a region of the URB of 16 rows of 64 bytes (2b, `3DSTATE_HS`, Semaphore Handle: "64 DWs
    (16 - 512b URB entries)"; `3DSTATE_GS` says 256 dwords for the same 16 rows, so the larger size is reserved). `urb_split()` puts it
    behind the entries of the hull shader. A batch that draws patches clears it with `MI_URB_CLEAR` behind a pipeline flush, each
    patch leaves its semaphore at 0.
  - Hull shader entries are limited to 128 (GT1: 64), those of the domain shader to 10 up to 960 (GT1: 384), in multiples of 8 below
    9 rows. Where the stages want more than there is, each gets its minimum and a share of the rest. Programs at all announced
    limits at once need entries of 10, 305, 10 and 409 rows (VS, HS, DS, GS), which just fit on GT1. Larger ones together would
    be refused (`UrbSplit::fits`).
- Haswell reads pulled constants with sampler LD from a buffer of R32G32B32A32_UINT texels. Each index selects one
  16-byte vector. The L3 partition in `l3_partitions()` gives ways to read-only data and sets `ConvertDC_UC`, so
  repeated untyped data port reads of the same constant miss out on that cache. Storage and scratch still use raw buffers.
- Scratch memory on Haswell is a raw buffer in the binding table of the stage, entry 240 (`eu::kBtScratch`), not the stateless
  surface of index 255. The PRM allows that one (volume 7, Stateless Model), but byte scattered reads on it now and then used the
  surface state behind entry 255 of the table instead of the base in their header:
  - Proof: with an entry 255 that pointed to a page with a known pattern, the failing reads returned that page, and followed when
    it was moved. Without one they used old state memory behind the table. The header was right before and after the message.
  - On a Surface Pro 3, 31 to 78 of 900 draws with 1920 bytes of scratch memory in the hull shader were wrong. The render engine
    also stopped in 4 of 19,871 draws and in none of 21,600 with null surfaces in the whole table, so wrong surface states were most
    likely the cause of that, too. With the surface: none wrong and no stop in 130,000 draws.
  - What makes a message go wrong is open. Dword scattered messages showed no error in 1800 draws, a compute shader with byte
    scattered ones none in 6500 dispatches. OWord blocks (spills) were not tested on the stateless surface.
  - The scratch pointer in the commands is 0, so that g0.5 is the offset of the thread in the buffer (`scratch_surface()`). Accesses
    outside of it read 0 and write nothing. Scattered messages need no header then.
  - The table of a stage with scratch memory has all 256 entries, with null surfaces where nothing is used. The entry count in the
    commands is only for prefetching (PRM volume 2b) and stays at the used ones.
- Compute shaders run through the media pipeline (`render_compute.cc`): `MEDIA_VFE_STATE`, push constants by `MEDIA_CURBE_LOAD`,
  `GPGPU_WALKER`, shared memory in an L3 partition. Images are raw buffers (`HwCaps::raw_images`), the program packs and unpacks
  the texels: typed reads do not have all formats. The PRM (3D-Media-GPGPU Engine, p. 213) has two lists with the same title and an
  empty project column. The first ends at 64 bits (`R16G16B16A16_UINT`) and fits what Mesa does on Haswell, the second has 128 bit
  formats, too. Which one is for Haswell is open. Such a surface has at most 1 GiB (`HwCaps::raw_range`, Haswell PRM,
  `RENDER_SURFACE_STATE`, Height). Sandy Bridge counts 16 bytes an entry, up to 2 GiB, for storage buffers; its images have
  one byte an entry and end at 2^27 bytes (V4P1 2.11.2.1.1).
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
  - On Haswell HD 4400, `PS_DEPTH_COUNT` omits samples discarded by the shader even with `EDSC_PREPS`.
    With an active occlusion query and an early-test shader that can discard, the shader counts samples at entry
    in a separate query slot. Depth and stencil stay in hardware. `glsuite --gl43 fs_early_tests` checks both
    discarded samples and a query spanning draws with early and late tests.
  - Vertex and geometry threads hold two vertices or primitives, four channels each, and all four have the same values. The
    first channel stores for them and its answer goes to the others. The VS unit switches off the half without a vertex in the
    execution mask (7, "Vertex Shader Stage"), the GS unit in its dispatch mask (2b, `3DSTATE_GS`, Dispatch Mode).
- Without a geometry shader the hardware counts the triangles of quads and polygons in `gl_PrimitiveID`
  (`HwCaps::polygon_ids`); a fragment program variant shifts the id.
- Depth and stencil from two images (`HwCaps::stencil_target`, `State::stencil`): the surfaces are apart anyway, but
  `3DSTATE_STENCIL_BUFFER` has only an address and a pitch. Level, layers and size of both come from `3DSTATE_DEPTH_BUFFER`
  (`zs_fit()`), so libGL asks for images that are alike. Hierarchical depth works as with one image. Off for Sandy Bridge, which
  has both in one buffer or ties stencil to hierarchical depth, and for DG1, where nobody has tested it.
- "Smooth lines": the antialiasing of the rasterizer gives short segments full pixels, GL wants the covered area (GL 4.6
  compatibility 14.5.2.2). So lines are quads from a geometry program with the coverage in the fragment program
  (`core/util/prim_aa.h`, `line_quads()` in `render_pipe.cc`), only while `GL_LINE_SMOOTH` is on. The hardware still draws those
  with another geometry or evaluation program, stream output, several viewports, stippled strips, integer targets, and while
  a query counts primitives or statistics. `set line_quads 0` in `/dev/fb0/ctl` leaves all to the hardware.
  Surface Pro 3, ns for each smooth line, width 1: 54 instead of 20 (2 pixels long), 172 instead of 111 (20), 1243 instead of
  936 (200). MacBook Air: 121 instead of 21, 178 instead of 106, 1093 instead of 862. Lines that are not smooth take the
  same time as before on both. Not run on DG1 yet.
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

| piglit, all 4867, commit 7814c21e | 4617 pass, 236 skip, 5 warn, 9 fail. Of these, smooth lines (2) and `general-vs-point_size-zero` are fixed since; left are `large-float-texture` (4) and the instruction limit after inlining (2) |

Of the 236 skipped, 112 ask for what the hardware does not have: 110 for 16 samples, 2 for a stencil value of the fragment
program (no such output found in the PRM). 73 ask for depth and stencil
from two buffers and pass since, 30 for the open work on libGL in `piglit.md`. The other 21 need arguments, another GL version or something else of the test environment.

DG1 fails the same 4 of the row before: smooth line coverage (2) and shaders over the instruction limit after inlining (2).
The warnings are `gl-2.1-point-smooth` and `ext_transform_feedback/tessellation` with `flat_first` for quads, quad strips and triangle
fans. The latter test warns by design: the order in which decomposed primitives are recorded is not defined.

`arb_texture_multisample-large-float-texture` takes the largest texture that can be created, 128 MB here, and adds a target of
8 to 64 MB for each of its 4 to 16 samples or layers without freeing any: 256 to 384 MB. The pool is the 256 MB aperture. More
memory does not help, as the first texture grows with it: with BOs in system memory the Surface creates 1 GiB, and the targets
of 64 or 128 MiB behind it then reach `sys_limit`, 1344 MiB of the 2 GiB GTT. It passes with sizes that fit, such as `--width 2048
--height 2048 --samples 8`. The default size needs buffers that are bound on demand.

With BOs in system memory these pass on the Surface, commit 109649f5: `texturing-large-tex` (28 s, 105 s before colour buffers had
native tiles), `arb_texture_multisample-teximage-3d-multisample`, `arb_texture_buffer_object-max-size` and
`-texture-buffer-size-clamp`. All 477 multisample and texture buffer tests but `large-float-texture`: 301 pass, 176 skip. glsuite:
189 passed, vksuite: 3783 checks, 0 failures.

A client with 512 MiB of render targets, killed ten times while it drew, left the same number of free pages each time. The pages of
a dead client go back with the next allocation after its work, not at once.

On the Air (9eda5633) 1 GiB of render targets that were drawn to, sampled, copied, uploaded to and read back had no wrong texel. After
five such kills the next client waited 10 s each time; free pages: 938599 before, then 938314, 938313, 938241, 938240, 938240. The
same program ended normally five times: 938370 each time after the next allocation. What took the pages of the first round is not known.

`dbits` draws triangles with the depth of the fixed function, then again with `gl_FragDepth = gl_FragCoord.z` and `GL_EQUAL`, and
counts the samples. It covers 24 and 32F bits, 1 and 4 samples (these shaded per sample), two polygon offsets, depth clamping
alone and with an offset, a reversed depth range, and triangles of 3 to 256 pixels or clipped ones. On the MacBook Air
(`8086:0116`) with the server of main c74b1f31, one run of 1.15 s, all samples were equal. A control one step beside the right
depth passed for none. 60 of the 180 cases of that run were named 16 bit, but libGL stores `GL_DEPTH_COMPONENT16` with 24 bits, so
they are a repetition. Not covered: 4 samples shaded per pixel. Added later and not run on hardware yet: lines and points, how the
fixed function rounds to 24 bits, and `depth-coord` of `vksuite`, which does the same with the 16 bit depth of Vulkan.

`bigbuf [MiB [held MiB [kind [seconds]]]]` draws to, copies, uploads to and reads back more targets than the pool holds. Before colour
and depth buffers got system pages, each draw to a renderbuffer failed with GL_INVALID_OPERATION once the pool was full. Now 640 MiB of
renderbuffers with a depth buffer have no wrong texel on the Air, also while the program holds 1792 MiB more, and `fbsuite`, `glsuite` and `gltest`
pass while another client keeps the pool full.

That client's blits of 2048×2048 RGBA32F take 13.2 ms each on the Surface and the ring holds about 2000 of them, so the server once
answered nobody for 26 to 28 s. It now limits the unfinished work of each client, see "Unfinished work of a client" in
`docs/gpu-3d-interface.md`: the next client after such a kill waits 0.1 s.

## 3D on Ivy Bridge (`render_state70.cc`, `render_compute70.cc`)

`render_state.cc` and `render_compute.cc` are built twice: `GEN6_VERX10` 75 gives namespace `gen6::hsw` with gen75 packets,
70 gives `gen6::ivb` with gen70 (`render_cmd7.h`). The Ivy Bridge differences, after the IVB PRM and crocus:

- Surfaces have no channel selects and no integer flag, samplers only float borders: `HwCaps::surface_swizzle` and
  `int_borders` are false, as on Sandy Bridge, and the programs select channels and make integer borders.
- No `3DSTATE_VF`: restart is `CutIndexEnable` of `3DSTATE_INDEX_BUFFER` with all ones only (volume 2 part 1), other
  restart indices are rewritten (`any_restart`).
- No general purpose registers, `MI_MATH` or `MI_LOAD_REGISTER_REG`. Constants in GPU memory are copied through
  `3DPRIM_BASE_VERTEX` (`crocus_copy_mem_mem`); indirect dispatches are refused (`cs_indirect`). The end of pipe sync
  has no read after the flush, which only Haswell needs.
- No UAV bits in the stage packets, no `PSUAVonly`, sample mask only in `3DSTATE_SAMPLE_MASK`, the line stipple only in
  `3DSTATE_WM`, no `StencilBufferEnable` (the address decides).
- Compute: no constants for all threads. Each thread's CURBE part has the push constants in front of its local ids
  (`ComputeThreads::copies`), `ConstantURBEntryReadLength` covers both. Scratch memory of compute counts in 1 KiB steps up
  to 12 KiB a thread (`MEDIA_VFE_STATE`), larger programs are refused; it is indexed by thread up to `max_cs_threads`.
- Threads and URB: Mesa `intel_device_info.c` (GT1 36 VS and 48 PS threads, GT2 128 and 172), 16 KB of push constants in
  128 or 256 KB of URB (volume 2 part 1, 1.11). 16 samplers a stage. No tessellation, `ps_count_shift` 0.
- Gathers of R32G32 surfaces use the FLOAT_LD format like Haswell; the programs ask for blue in place of green
  (`CgOptions::kGatherBlue`) and make the ones of integer formats (`gather_ones()` in `render_pipe.cc`).
- L3: the same partitions as Haswell with gen70's credit fields. `rcs.cc` sets the workarounds of `ivb_init_clock_gating()`,
  `ivb_gt_workarounds_init()`, `gen7_ctx_workarounds_init()` and `rcs_engine_wa_init()`, and uses two hardware contexts
  of the size `GEN7_CXT_SIZE` reports, switched without the sleep messages of Haswell's other engines.
- Doubles are 32-bit code for now, see "Doubles of Haswell" and [intel-xe.md](intel-xe.md), "Gfx7.0 programs".

`tmp/gen6-test/ivb_test.cc` (host, Mesa 21.3.9 decoder for `8086:0162`) draws and dispatches on GT2 and GT1 and checks the
points above; `ivb_mutate.sh` breaks each of them. Not yet run on an Ivy Bridge: everything in this section.

To check on an Ivy Bridge, first those no PRM table settles:

- The render engine comes up: the context size read from `GEN7_CXT_SIZE`, the self-test, the context switches.
- The L3 credits of `L3SQCREG1` (`0xb010`): high priority 3 at bits 19:16 and general priority 7 at bits 23:20, the
  defaults of Mesa's `gen7.xml` and `IVB_L3SQCREG1_SQGHPCI_DEFAULT` 0x00730000 in `crocus_state.c:1058` (Haswell: 4 and
  12). Then `L3CNTLREG2` with and without shared memory.
- Draws, primitive restart with 2 and 4 byte indices, constants in GPU memory (the copies through `3DPRIM_BASE_VERTEX`).
- Gathers of green from R32G32 Float and Uint, with and without view swizzles.
- Compute: the per-thread constants with 8, 64 and 200 invocations, shared memory, scratch memory up to 12 KiB.
- The program side: split CMP (WaCMPInstFlagDepClearedEarly), untyped messages on DC0.

## 3D on Sandy Bridge (`render_state60.cc`)

`render_gen.cc` holds the limits of each generation (`HwCaps`) and calls the state packets through a `StateGen` table.
What differs from Gen7.5:

- Depth and stencil of linear surfaces and with 4 samples share one Y-tiled buffer, `D24_UNORM_S8_UINT` or
  `D32_FLOAT_S8X24_UINT`, with the same texels as the linear surface. Textures have them apart, see below.
- Stencil views read the byte out of these texels, also with 4 samples, and the shader moves it to red. Haswell has no
  stencil views: its multisampled stencil is a W-tiled surface of its own, which the sampler cannot read.
- Multisampled draws without targets (`HwCaps::empty_samples`) use the null surface in `R32_UINT`. An old Mesa commit
  (bac43b8bb7a) saw lock-ups with such surfaces on Gen6; the tests here, with 4 samples, ran without one.
- Surfaces have no channel selects and the command streamer cannot copy constants from memory. Both go into the
  shader variant: `CgOptions::tex_swizzle` and `pull_bufs`.
- The index fetch restarts at an index of all ones with points, lines, triangles and strips, and has no edge flags for quads
  (PRM volume 2 part 1, 2.2.1 and VERTEX_ELEMENT_STATE). For other draws the CPU waits for the engine and writes other indices
  (`render_index.cc`): all ones where the restart was, lists instead of fans, loops and quad strips, one polygon for each quad
  with edge flags. `gl_PrimitiveID` counts on, except that of polygons without a geometry shader, which is 0.
- Logic operations need UNORM targets. Other draws are declined with the reason.
- Textures use `VALIGN_2`, compressed ones, depth and layered targets `VALIGN_4`. Array layers are always `h0 + h1 + 11 *
  valign` rows apart.
- Every flush of the render cache and every depth stall follows a stall and a write without flush bits.
- 4x multisampling keeps the colour samples interleaved: resolves fetch by sample number, clears draw with all samples.

**Left out: tessellation and 64 bit numbers.** The pipeline goes from the vertex shader to the geometry shader, with no hull
shader, tessellator or domain shader (PRM volume 2 part 1, 1.2.1). Register operands have no type for doubles (volume 4 part 2,
fields `SrcType` and `DstType`). The text names doubles twice, for `NibCtrl` and as opcode `dim`, but describes no arithmetic.
Tessellation would need its own passes that write patches and vertices to memory and read them again, and each double operation
would be a sequence of 32 bit integer ones. Both are large, and neither was measured. Without them the driver stays at OpenGL
3.3. The rule is in coding-style.md, "Features the Hardware Has Only in Part".
  Formats up to 64 bits a pixel and surfaces up to 4096×4094.
- RGBA32F, RGBA32UI and RGBA32I have one sample only: the PRM allows no "format with greater than 64 bits per element" on
  surfaces with several (volume 4 part 1, SURFACE_STATE). `GL_MAX_COLOR_TEXTURE_SAMPLES`, `GL_MAX_INTEGER_SAMPLES` and
  `GL_MAX_SAMPLES` stay at 4 for the other formats, though GL 4.6 section 22.3 then asks for 4 samples in every one.
  `glGetInternalformativ` with `GL_SAMPLES` returns the right count for each format.
- Render targets of 128 bits a pixel cannot be Y-tiled and are X-tiled.
- From the errata of the PRM, in use on the MacBook Air: at most 28 GS threads, a draw of one point after
  power up (`power_up60()`), and a rejected draw before the VS takes URB space of the GS (`emit_gs_fence()`).
- The draw after power up goes ahead of the first batch, whoever sends it, as `request_batch()` runs it. The start of the
  driver draws nothing. It is logged before it runs, has a second, and is given up with a reset of the engine after that. Once
  for each start is enough: a reset does not switch the voltage off, RC6 keeps 450 mV at least, and there is no S3.
- 3D textures have no border colour in R: samples outside read 0 (PRM volume 4 part 1, 2.11.3.1.1). Not handled, see
  [intel-gen6-prm.md](intel-gen6-prm.md).
- `gather4` is only right for texels up to 32 bits. Texture gather becomes four samples in the shader.
- Barycentrics at the centroid are invalid for unlit pixels; those take the values at the pixel centre, which
  derivatives need.
- Geometry shaders get the odd triangles of a strip as vertices i, i+1, i+2 and reorder them themselves. With adjacency
  the parity comes from the primitive id, so with primitive restart inside such strips the CPU writes a list.
- Only one GS thread at a time can output vertices. `FF_SYNC` waits for its turn, so the PRM wants it behind the rest of the
  program (volume 2 part 1, 4.5). Up to 64 components of vertices are held in registers until then (`hold()` in
  `eu/geom60.cc`), an unknown number in scratch memory, which is slower: the program for smooth lines took 665 ns for each
  line that way and takes 121 ns now. Programs with more components and a known number write them as they come.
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
  16 barriers and atomics on buffers with the old value returned. There is no shared local memory, no write below 32 bits and
  no `GPGPU_WALKER`. `SIMD8_IMAGE_WR` and `MEDIA_OBJECT_WALKER` exist (volume 4 part 1, 3.9.9.2.1; volume 2 part 2, 1.7.9),
  but are not used. Mesa has compute from Gfx7 on.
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
  each. Workgroups have at most 60 threads on a GT2 and 24 on a GT1, so 960 and 384 invocations with 16 lanes. In larger ones
  a thread runs several sets of 16 one after the other, see below. GT1 ran in the host test only. OpenGL still has no compute
  shaders here: libGL offers them together with the stores of fragment shaders, which are missing. What the programs rely on
  beyond the probe:
  - Accesses of a thread are processed in order (PRM volume 4 part 1, 3.4), also on different surfaces. A fence is therefore one
    read whose answer is waited for, before each barrier and at the end of the thread.
  - Surfaces of the data port have the Render Cache Read Write Mode on, which volume 4 part 1 (3.9.3, 3.9.7) asks for when it reads
    through the render cache. For scratch memory it names a register, `SVG_WORK_CTL`, without saying where that is. Haswell does
    not need the mode: its messages use the data cache, for which the bit is "reserved and MBZ" in its SURFACE_STATE.
  - Storage buffers that are not bound need a surface of 16 bytes for the fence, and the program knows that they are empty.
  - Surfaces check sizes in units of 16 bytes. The program compares every access with the size in dwords from the driver.
  - Shared memory is a part of a buffer, its start comes with the thread. It is not cleared.

  **Several sets a thread** (`lower_cs_sets()` in `shader/ir.cc`, for any hardware with too few threads; not yet run on the
  hardware). 1024 invocations are 32 threads with 2 sets on GT2 and 22 with 3 on GT1. Set k of thread n is k * threads + n.
  - The module is split at its barriers. Each part comes once per set with temps and arrays of its own, the barrier once behind
    them. A value that lives over a barrier takes 2 or 3 times the registers; the code grows as much.
  - Barriers may be in branches and loops, as GLSL 4.60 (8.16) allows for compute shaders. The thread enters these once for all
    sets, as long as any channel of any set does, and flags keep which channels run. `break`, `continue` and `return` clear
    them, so channels of their own may go on with a loop or leave it. A part they leave early is a loop that runs once.
  - The group of `anyInvocation()` is a set. The specification leaves the grouping to the implementation (GLSL 4.60, 8.19).
  - Channels without an invocation have the local id 0xffff, and only the last set of a thread can have them.
  - A loop with a barrier whose body is longer than 16384 instructions with all its sets cannot be compiled, as a loop of that
    length without sets. The compiler returns "branch or loop longer than a jump reaches", which the driver logs. IF, ELSE, WHILE,
    BREAK and CONT have 16 bits in units of 64 bits (PRM volume 4 part 2, 8.3.5, 8.3.15, 8.3.20, 8.3.49). Only JMPI has 32 bits, as
    an immediate or from a register (8.3.21). It moves the whole thread on the flag of one channel and does not touch the
    instruction pointers of the channels, so it could replace these jumps where all channels agree, as around barriers. Not built.

  Counts of indirect dispatches are read by the CPU (`HwCaps::cs_indirect`), as each thread needs a command of its own. The
  server waits for the GPU before that. Without the wait a dispatch saw the counts from before the one that wrote them.

  Images are raw buffers as on Haswell (`HwCaps::raw_images`), read and written dword by dword. A texel of 8 or 16 bits is written
  by two atomics, which clear its bits and then set them, so texels beside it are not touched. A read of the same texel at the
  same time may see 0 and two different writes may mix; both need synchronisation in the API anyway. The base of a surface is
  aligned to 16 bytes, the program adds the rest. Gfx6 has no `f16to32` and `f32to16`, integer instructions convert half floats.
- The sampler has no border colour for integer textures: with nearest filtering it returns 0 outside, and also for the outer half
  of every edge texel. The PRM does not mention it, all eight formats of `integer_border` in `glsuite` show it. The sampler
  clamps to the edge and the program selects the colour (`HwCaps::int_borders`, `int_tex_borders()` in `shader/ir.cc`). Texel
  offsets count at the base level there, so `textureOffset()` is wrong beside the edge of the other levels.
- `:uv` immediates do not work, although Mesa lists them for Gfx6: lanes 4 to 7 numbered with one shared the scratch memory
  of lanes 0 to 3. `:v` does, and the encoder refuses `:uv`. Scattered dword messages work for scratch memory, where Mesa
  uses them from Gfx7 on only.
- The sampler filters in steps of 1/64, 65 levels between two texels in the three formats measured.
- `gl_PrimitiveID` without a geometry shader counts the triangles of quads and polygons (`HwCaps::polygon_ids`). Behind the
  program for stream output it is 0 for triangles, so that program writes the ids itself.

Results on the MacBook Air (`8086:0116`), 1366×768, 2026-12-17:

| Test | Result |
|---|---|
| `2dsuite`, commit dd801b8b | 2195 pass |
| `gltest` | 30 pass |
| `glsuite` | 155 pass, 39 skip |
| `vksuite` | 3920 checks, 0 failures, 111 dispatches on the GPU (`cs_sw=0`) |
| piglit, all 4867 tests of the Haswell run, commit c74b1f31 | 4488 pass, 336 skip, 5 warn, 38 fail |

No test drew in software. 33 of the failures are fixed since, each commit names its tests. Left are 5:

- `arb_framebuffer_object-blit-scaled-linear`: up to 4/255 away from a filter calculated in the shader. The filter steps of 1/64
  were measured with a program of their own (see above). Volumes 1, 2 and 4 of the PRM give no precision, Mesa gives 8 bits for
  Gfx7 and 8 (`anv_device.c` of hasvk) and nothing for Gfx6. That the steps are the cause here is inferred.
- These fail on Haswell as well: `arb_texture_multisample-large-float-texture` with `--array --fp16` and without arguments,
  `glsl-fs-inline-explosion` and `glsl-vs-inline-explosion`. RGBA32F has too many bits for samples here, which is why the first two fail (inferred for
  `--fp16`, whose test does not look at the error).

Haswell passes more tests that are skipped here: they ask for 6 or 8 samples, more than one sample count,
`GL_ARB_gpu_shader5`, `GL_ARB_compute_shader`, GLSL 4.30 or a context newer than 3.3.

## Votes, helper invocations, derivatives, own targets and exchanges

`caps_hook()` reports these for every Intel chip. Checked for Haswell and Sandy Bridge against the PRM, programs of the compiler
in the EU simulator and the batches of host tests, not yet on hardware. The simulator ran votes in all graphics stages, helper
invocations, derivatives and conversions for both chips, and their compute programs with votes and the exchange of floats.

The simulator runs all threads of a workgroup up to each barrier in a random order (`cs_test 60` and `75` of `tmp/xe-cg-test75`).
It has shared memory, the fences before a barrier, scratch memory and raw images, also in the tiles of the native layout. On
Haswell it has doubles and messages for bytes, too. 29 faults seeded in the compiler for Haswell were all found, the last one
after a change of the test: a missing fence shows only in programs without storage buffers.

- `kPipeFeat2GroupVote`: a thread is the group. That is 8 or 16 pixels or work items, and two vertices, also of
  evaluation shaders. Two control shader invocations. Two primitives in geometry shaders of Haswell, or one where a thread has
  one: with instances, with many registers, and always on Sandy Bridge.
- `kPipeFeat2HelperInput`: R1.7 of the pixel payload has the mask of the lit pixels, with a copy in bits 15:0 that kills may
  change (Haswell PRM, 3D-Media-GPGPU Engine, page 622; Sandy Bridge PRM, volume 2 part 1, page 342).
- `kPipeFeat2FineDerivatives`: one `Align16` add whose swizzles take both operands from the pixel's own row or column. Sandy
  Bridge does it for 8 pixels at a time.
- `kPipeFeat2FloatExchange`: images are raw buffers here, so there is no surface format that limits atomics, and the surface that
  samples the same texture keeps its own.
- `kPipeFeat2TargetReads`: a draw that reads a range which open draws write starts a batch. The fence behind a batch flushes
  colour and depth, and the next one starts by invalidating the texture cache (`emit_fence()`, `emit_invalidate()`). Depth with a
  hierarchical buffer is resolved before it is sampled.
  - With a shadow in between (linear textures, `tile_tex` 0) the texture makes the shadow of its own target
    write back its texels. The draw then goes into the shadow again, which `shadow_drawn()` notes. Without that the linear
    texels counted as current, and what depth, layered and mipmapped targets had got from the draw was lost.
  - Stencil in one buffer with depth counts as a write to the depth buffer. One of its own does not.
- Conversions to integers round toward zero, saturate and make 0 of NaN in one move (Sandy Bridge PRM, volume 4 part 2, 4.4.1;
  the same table in the Haswell PRM, Type Conversion).

## Doubles of Haswell (`../intel-xe/eu/fp64.cc`)

The driver reports `kPipeFeat2Doubles` and `kPipeFeat2DoubleFma` for Haswell, which makes it OpenGL 4.5 (read on a Surface
Pro 3). All six stages have run on the hardware. The random programs of the host test run in the EU simulator for all of
them, those of compute with barriers and shared memory in threads of 8 and 16 invocations.

- The EU has 15 operations: addition, multiplication, MAD, minimum, maximum, the comparisons, and conversions from and to floats
  and integers. `lower_doubles()` makes the others of these. MAD is `kDMad` and `kDFma`: the PRM does not say whether it
  rounds once, the hardware does (below).
- The IR keeps a double as two dwords, in two registers for 8 channels. The EU wants them side by side. An operation therefore
  packs its operands, which takes 4 instructions each, and unpacks its result with 2. `fp.held` remembers the packed form of
  temps and inputs up to their next write, so a chain of operations packs nothing. Dwords that nobody reads are dead code.
- Where control flow brings values together, the packed form would be lost, for example in every turn of a loop. `dbl_plan()`
  counts for each double of a temp the instructions of both ways, those in loops with more weight. Temps that win live in
  packed form only, and access to their dwords costs an instruction. The loop of a Mandelbrot shader takes 18 instructions
  instead of 30 for 8 pixels.
- An instruction writes two registers at most, thus 8 doubles. Conversions from 32 bits and MAD run as halves of 4 channels.
  MAD has no region that repeats one double, so constants are copied to all channels for it.
- Packed doubles have their channels elsewhere than dwords. The register allocator lets them share registers only where no
  channel is missing between them, as it does for messages (`lanes()` in `ra.cc`).

Instructions of one operation for 8 doubles, operands packed: 1 for addition, multiplication, minimum and maximum, 2 for MAD,
comparisons and conversions, 14 to 36 for the kinds of rounding. In a chain of the same operation each `kDRsq` takes 38,
`kDSqrt` 41, `kDRcp` 49 and `kDDiv` 69.

Denormal doubles follow bit 6 of cr0.0, which thread dispatch sets (Haswell PRM, 3D-Media-GPGPU Engine, "Control Register"):

- Pixel shaders: bit 26 of 3DSTATE_PS DW 2, Denormal Mode. The field is in no other command or structure of the PRM: bits 15:14
  beside the floating point mode are reserved in 3DSTATE_VS, HS and GS, and INTERFACE_DESCRIPTOR_DATA has a rounding mode only.
- All other stages, compute included, have to set the bit themselves, with the thread control of the instruction at switch.
- Programs on doubles keep denormals in every stage: `Program::denormals` for 3DSTATE_PS, `keep_denormals()` as the first
  instruction elsewhere. All others are left alone.
- Floats always flush denormals in arithmetic. Conversions and raw moves keep those of either type in any mode.

Measured on a Surface Pro 3 (GT2, 0x0a26) in all six stages, 4096 operands each with all special cases:

- With denormals kept every result is that of the CPU: addition, multiplication, MAD, minimum, maximum, comparisons and
  conversions. Doubles out of range saturate in the conversion to integers, NaN gives 0.
- MAD rounds once, in 2000 of 2000 cases that tell the difference.
- With denormals flushed, a result becomes 0 when it is below the smallest normal number before rounding, also when rounding
  would lift it there: 0x0010000000000000 times 0xbfefffffffffffff is -0.
- The PRM states no accuracy for INV, RSQ and SQRT of floats. The largest relative errors of all floats of 0.5 to 2 are
  1.9814 x 2^-24 for INV (at 0x3f7eff80), 1.7452 x 2^-24 for RSQ (0x3f74fff1) and 1.6254 x 2^-24 for SQRT (0x3f8eff75).
  16777216 samples each with exponents of -125 to 124 have the same maxima. `start_error()` states 2^-22, twice that.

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

## Native layouts of Sandy Bridge

Like those of Haswell, with what the PRM has in another way (volume 1 part 1, 7.18; volume 4 part 1, 2.11.2). The suites
pass on the MacBook Air.

| Surface | Layout |
|---|---|
| colour with texels up to 8 bytes, blocks of compressed formats | Y tiles |
| colour with texels of 16 bytes | X tiles; the PRM has no targets of 128 bits in Y tiles |
| depth | Y tiles, hierarchical buffers behind it |
| stencil of textures with one level | W tiles behind the depth |
| stencil of textures with several levels, with layers whose height is no multiple of 8, or wider than 4096 | in the depth buffer |

- Levels of colour are aligned to 4x2 texels, those of depth to 4x4.
- All targets of a draw have to have the same size unless they have one level and one layer. So a level or a slice of a volume
  is bound as a surface of its own with `X Offset` and `Y Offset` (`HwCaps::level_targets`, `slice_surface()`).
- A lower level of depth needs the same level of colour textures of the same size, then both are bound with their level. Else the
  draw gets a copy of the level in a buffer of its own, which is written back behind it (`borrow()`).
- Layered draws have all targets as they are when level, texture size, number of layers and type agree. Else those that differ
  from the first level 0 of a 2D array are copies of its size for the draw, colour as well (`fit_targets()`). Targets with
  several samples cannot be copied that way, such draws are refused.
- The PRM allows separate stencil only together with hierarchical depth, and that only with separate stencil (volume 2 part 1,
  3DSTATE_DEPTH_BUFFER). Neither has levels. So `zs_combined()` chooses for each texture from its format and size, and
  `set hiz 0` turns hierarchical depth off just where no stencil depends on it.
- A draw with a stencil test whose shader discards, writes depth or a sample mask, or has alpha to coverage, must not have
  hierarchical depth. The PRM (volume 2 part 1, 7.5.3.3) says so for stepping A0 only. The HD 3000 of the MacBook Air
  (revision 9) stopped in such draws as well, after some thousand of them, with only the HiZ unit busy in `INSTDONE`. Ten
  thousand draws each with discard alone, with stencil alone, and with both in a buffer without hierarchical depth did not.
- Before such a draw `zs_combine()` resolves depth and moves stencil into its free byte. Both stay together until a clear of the
  whole buffer, so a frame pays for it once: 1.1 ms at 1024x1024. 32 bit float depth with stencil has no room for that and
  is always one buffer, without hierarchical depth.
- Each level has a hierarchical buffer of its own, with 16 bytes for 8x4 pixels. Its layers are apart by the height of level 0 (7.5.3).
  A smaller level whose size is no multiple of 8x4 has none, nor has `Z16` of a width that is no multiple of 16 (7.5.3.1), nor
  have buffers with 4 samples.
- Antialiased lines must not have hierarchical depth. Where they use stencil, `zs_combine()` comes first as well. Other
  draws with `GL_LINE_SMOOTH` draw no lines and go without the bit.
- A draw that does not count samples while others do has to set bit 7 of 0x2084 with an idle pipeline (3DSTATE_WM, DevSNBCO+).
- Copies of compressed blocks of 16 bytes draw them as two texels of 64 bits.
- The host test computes the place of each texel with the formulas of the PRM, for random sizes, levels and layers, and compares
  samplers, targets, copies, stores and images with it. Another one reads the state of each primitive back and follows what depth
  and its hierarchical buffer hold through random clears, draws and accesses.

## Native layouts (design)

Textures and depth are built for Haswell, see above. This section stays as the plan for Gen6 and for fast colour clears on both.

The rule is in coding-style.md, "GPU Data Paths". The shared part (`intel-common`: surfaces only in the native layout, no
`render_shadow.cc`) belongs to the intel-xe work. This section says what Gen6 and Gen7.5 need from it, in its four steps.

Sources: [P] Sandy Bridge PRM, [M] Mesa 27 (`isl`, `blorp`, `crocus`), [L] Linux i915, [C] our code. Nothing here was tried on
hardware when it was written. "To check" marks what no source settles.

### Gen6 before this work [C]

What the layouts are now is in "Tiled colour buffers" and "Native layouts of Sandy Bridge".

| Surface | Linear original | Second copy |
|---|---|---|
| texture, one level | sampled linear | none, or the tiled target it was drawn in |
| texture with levels, layers, cube, 3D | filled by uploads | Intel level layout, but **linear**; all levels are copied again after any write |
| colour target above 128x128 texels | page flips, CPU, copies | Y tiles after a full clear, until the first write back |
| depth, stencil | gpu-srv allocates it | Y tiles, W tiles for the stencil of Haswell |
| multisampled | none | none: in the driver's layout already (`pipe_tex_size`) |

So no texture was tiled unless it was a target. A window that flips is copied from Y tiles to linear once a frame. A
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
- The PRM forbids HiZ while `3DSTATE_SF` antialiases lines, from Sandy Bridge on. Smooth lines that the hardware
  draws use that bit, see "Smooth lines". On Gen6 a separate stencil needs HiZ, so those draw into a copy with both in one
  buffer, see "Native layouts of Sandy Bridge".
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
  the same tiling; a change of `DSPCNTR` takes effect with the same `DSPSURF` write (Air: 300
  flips among tiled and linear buffers, no checksum of a wrong frame).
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

Store commands and shaders with raw buffers write tiles at plain addresses. `swizzle_off()` in `tiles.cc` therefore clears the
three switches at start, after the fences and before any tiled use. Where the firmware left them clear it writes nothing. The log
has the values before and after; if those of the GPU do not change, textures stay linear (`Device::swizzled`).

Planes of the firmware with X tiles: the one of the driver is made linear first, with its picture copied (`display_make_linear()`),
on Haswell the driver does not start. The Air boots with a linear one as far as known. Others, of a second pipe or a sprite, are
left alone, then the display keeps its swizzling and windows have no X tiles (`swizzle_agrees()`).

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
- gpu-srv polls the fence for 80 to 90 % of a CPU. `set fence_irq 1` lets it sleep until the interrupt of each fence or flip instead.
  Quake demo1 at 2160x1440, flipped, two runs each (8a62f4b1):

  | waits | no vsync | package | vsync | package |
  |---|---|---|---|---|
  | poll (default) | 214 fps | 16.9 W | 59.9 fps | 15.2 and 15.6 W |
  | sleep, `clock_floor` | 193 fps | 16.9 W | 59.8 fps | 14.1 W |
  | sleep | 168 fps | 16.9 W | 59.8 fps | 13.7 and 13.8 W |

  - A CPU that sleeps slows the ring between the GPU and the memory. Without vsync the package is at its limit either way, so a game
    that draws as fast as it can saves no energy: 79 mJ per frame polling, 88 with interrupts and `clock_floor`.
  - Measured before, at 139 fps: a frame has 22 fences and the server sleeps 15 times, as each of them wakes it. Only the last one
    ends the wait. The GPU has nothing to do then until the flip is written, so the time that the CPU takes to wake adds to it.
  - With `clock_floor` the ring has at least 1.8 GHz for a GT clock of 750 MHz, more than the 1.7 GHz of a polling CPU. So it does not
    explain the last 5 % (0.37 ms per frame). The time to wake does if the CPU leaves C7, 166 us by the table of the kernel, once
    or twice per frame: not measured yet.
  - A short poll before the sleep does not help, as waits last most of the frame. Polling after it does if the CPU knows that the end
    is near: `irq_sleep()` sleeps until only the last request is left. That gained nothing (193 fps). Sleeping only for the flip
    with vsync may keep most of the saving: not measured yet.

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
