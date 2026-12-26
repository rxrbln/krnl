# NVIDIA Tesla (NV50 family, G80–GT21x, MCP7x/MCP89): probe, display, PFIFO/PGRAPH, 2D and 3D

Copyright (C) 2026 René Rebe <rene@exactco.de>

Scope: `gpu/drivers/nv-tesla/` (probe, VM, PFIFO, PGRAPH, 2D, 3D; the 3D class, uploads and the G80
shader code generator are specified in `docs/nv-tesla-3d.md`) and the Tesla use of the shared NV50-family
code in `gpu/drivers/nv-common/` (VBIOS/BIT/DCB, init-script interpreter, PLLs, EVO display, cursor, DDC).
Primary target: GeForce 8400 GS/8400M (G86 0x86, G98 0x98, GT218 0xa8). Every chipset nouveau runs as
`NV_50` is accepted; the variant is taken from `PMC_BOOT_0`, never assumed.

Citation root: `N/` = `linux/drivers/gpu/drm/nouveau/`. **UNVERIFIED** = nouveau does not establish it, or
this driver departs from nouveau; check it on the hardware.

## 0. Layout: shared vs. Tesla-specific

| Shared (`nv-common/`, also used by `nv-fermi`) | Tesla only (`nv-tesla/`) |
|---|---|
| `gpu.h`: `nv::Gpu` base (MMIO, PRAMIN, BAR1, heaps, `vwr32`/`vrd32`, `ChipOps` hook table) | `nvt.h`: chip table entry, channel/GR/VM state |
| `bios.cc`: VBIOS shadow (PRAMIN, PROM), BIT, DCB 4.x, CCB, IED, PLL limits | `driver.cc`: chip table, ops tables, devinit trigger, FB init, probe |
| `init.cc`: VBIOS init-script interpreter, `devinit_post` | `vm.cc`: VRAM size, BAR VM, channel VM |
| `pll.cc`: nv04 single/two-stage MNP, gt215 fractional-N, `ChipOps::pll_prog` | `fifo.cc`: PFIFO, runlist, channel, RAMHT, IB, fences |
| `ddc.cc`: NV50 GPIO/I2C pads on the generic bit-bang I2C core | `gr.cc`, `grctx.cc`: PGRAPH init, ctxnv50 port |
| `disp.cc`: EVO core/cursor channels, supervisor, modeset, flips, cursor; `DispClass` table | `accel.cc`: 2D class 0x502d fill/blit; `accel3d.cc`, `accel.h`: 3D class, colour/zeta copies, fixed-function hooks; `cg/`: G80 code generator; `pipe.cc`: programmable `gpu::pipe` tier |

Architecture differences go through the `ChipOps` table (BAR flush register, PLL map, I2C pad
switching, PLL programming, init-script MMIO quirks) and the `DispClass` table; there are no `#ifdef`s.

## 1. Chip table (`driver.cc`, from `N/nvkm/engine/device/base.c`)

| chipset | name | ops (bar flush, PLL) | display class | PFIFO | GR TLB flush | 3D class |
|---|---|---|---|---|---|---|
| 0x50 | G80 | nv50: 0x330c, nv50 map | 507d (`nv50`) | nv50 | MMU (id 0) | 5097 |
| 0x84/86/92 | G84/G86/G92 | g84: 0x070000, g84 map | 827d (`g84`) | g84 | g84 idle wait | 8297 |
| 0x94/96/98 | G94/G96/G98 | g94: + I2C pad switch | 887d (`g94`, SOR WAR) | g84 | g84 | 8297 |
| 0xa0 | GT200 | g84 | 837d (`gt200`) | g84 | g84 | 8397 |
| 0xa3/a5/a8 | GT215/216/218 | gt215: fractional-N PLL | 857d (`gt215`) | g84 | g84 | 8597 |
| 0xaa | MCP77/78 (IGP) | g94 | 887d (`mcp77`) | g84 | g84 | 8397 |
| 0xac | MCP79/7A (IGP) | g94 | 887d (`mcp77`) | g84 | MMU (id 0) | 8397 |
| 0xaf | MCP89 (IGP) | mcp89 | 857d (`mcp89`) | g84 | g84 | 8697 |

The 3D class is recorded for a later pipe backend; no 3D object is created yet (§6).

## 2. Probe and memory (`driver.cc`, `vm.cc`)

1. BAR0 ≥ 16 MiB, BAR1 mapped; `PMC_BOOT_1` forced to little-endian MMIO; chipset `(BOOT_0 >> 20) & 0x1ff`.
2. PTIMER must run (`nv::timer_init`); otherwise the probe fails (no busy-wait fallback).
3. Devinit (`N/nvkm/subdev/devinit/nv50.c`): `devinit_needed()` (VGA CR00 / CR1A zero, the
   `nv50_devinit_preinit` heuristic) → VBIOS from PROM,
   DCB, `devinit_post()` runs the init tables. A card POSTed here has no boot framebuffer to adopt.
4. `0x000200 = ~0` (nv50_mc_init). VRAM size `0x10020c` (IGP: stolen base/size `0x100e10/0x100e14 << 12`).
5. BAR VM (`N/nvkm/subdev/bar/nv50.c`): 0x20000-byte instance, page directory at `pd_offset`
   (0x1400 G80, 0x200 others), BAR1 mapped linearly over the visible VRAM with 64 KiB pages, BAR1/BAR3
   context DMAs at +0x8020/+0x8000, `0x1704/0x1708/0x170c`, flush engine 6.
   Before the switch the driver checks that BAR1 already reads VRAM linearly (`bar1_linear`, PRAMIN
   write vs. BAR1 read); otherwise all CPU access goes through PRAMIN.
6. Channel VM: all usable VRAM mapped linearly at `kVmBase` (0x0100000000) with kind 0 (pitch);
   IGP PTEs point to stolen system memory (`aperture 3`, nouveau `nv50_vmm_pgt_pte`).
7. FB init (`N/nvkm/subdev/fb/nv50.c`): trap enable `0x100c90` (per-chip value); MCP7x/MCP89 poller.
8. A firmware framebuffer in BAR1 or BAR3 is adopted at the VRAM address measured behind it
   (`fb_vram_find`: PRAMIN marker writes read back at the first and last word of the framebuffer, the
   BAR offset first, then each MiB). The G86 VESA BIOS puts its framebuffer at BAR3 + 16 MiB, which
   shows VRAM 0: the lower half of the legacy BAR3 window is instance memory. Without an adoptable
   framebuffer the display is brought up cold at 1 MiB.
9. Every probe exit logs its reason on the console (`[nv-tesla] probe: ...`, `nv::Gpu::log`/`fail`).

## 3. Display (`nv-common/disp.cc`, see also `docs/nv-fermi-display.md`)

Same EVO path as GF100 with the class table entry: core class 507d/827d/837d/887d/857d, 2 or 4 SORs
(SOR state at `0x610b70` vs. `0x610794`), g94 SOR workaround around TMDS clock changes, DAC and TMDS
outputs. VPLL programming: G80–GT200/MCP7x use the nv04-style single/two-stage MNP calculation
(`N/nvkm/subdev/clk/pllnv04.c`, two-stage ratio check for BIT chip version < 0x60) with the nv50/g84
register map; GT21x/MCP89 use the gt215 fractional-N path. I2C pad switching (`0x00e500 + n*0x50`,
`N/nvkm/subdev/i2c/padg94.c`) only on g94+.

Takeover of a VBIOS mode: the VESA BIOS scales its framebuffer to the monitor's native raster (G86:
1024x768 on a 1920x1200 head). When the EVO core mirrors do not hold a raster of the framebuffer size,
the fallback timing is the EDID or DMT mode for that size (`modes::mode_pick`); the EDID preferred mode
is set first in either case.

A firmware-trained DisplayPort panel can stay on even without a boot framebuffer. The driver
matches the armed SOR protocol and link to a DCB output, checks for a single allowed head and
reconstructs its timing from the EVO registers. It changes the scanout surface at that resolution
and checks the armed offset after the update. The firmware retains responsibility for link training
and panel power. Other resolutions and inactive DP connectors are unsupported.

On the HP EliteBook 8440p (GT218, 10de:0a6c) the PRAMIN image starts at 0x1ffe0000
in 512 MiB of VRAM. The armed SOR control is 0x23801 while the assembly register is zero.
The first update must submit the route along with the head timing and surface. The internal
panel runs at 1600×900 with a 6400-byte pitch. Keep BAR0 uncached and enable write
combining only on BAR1. Combining MMIO writes can lose PFIFO runlist updates and
PGRAPH context program words. With ordered register access, GLGears verification
and the TyrQuake GL1 demo1 timedemo both completed using hardware rendering.
If the channel is lost, the terminal can still upload glyphs to a linear 2D surface
in system memory.

Cold start without a usable firmware DP route: the first TMDS/CRT DCB output with a valid OR, a head and a monitor EDID
is lit; the EDID preferred mode is tried first, then every other EDID mode. No EDID → no cold display
(the probe fails rather than guessing a mode).

## 4. PFIFO and channel (`fifo.cc`, `N/nvkm/engine/fifo/{nv50,g84}.c`)

- Init: `0x200` bit 8 reset, `0x250c = 0x6f3cfc34`, `0x2044 = 0x01003fff`, interrupts acked/enabled,
  `0x2600[]` cleared, empty runlist, `0x3200/0x3250/0x2500 = 1`.
- Runlist: two 4 KiB segments alternated per commit (`0x32f4 = addr >> 12`, `0x32ec = count`, wait bit 8).
- Channel 1, 64 KiB instance. Sub-allocation in nouveau's order:
  G80: RAMFC +0, engine contexts +0x200, page directory +0x1400. G84+: engine contexts +0,
  page directory +0x200, cache +0x4400, RAMFC +0x5400 (`ramfc+0x88`, `+0x98` set).
  RAMHT (4 KiB, 9 bits) +0x6000; objects from +0x7000.
- Objects: push DMA (`NV_DMA_FROM_MEMORY`, VM target, VM access, flags0 `0x7fc00002`),
  `NV_DMA_IN_MEMORY` over the whole VM (`0x7fc0003d`, handle `0xbeef0000`), 2D object `0x502d` (handle
  `0xbeef502d`). RAMHT context `engine << 20 | offset >> 4` (DMA 0, GR 1).
- GR context: generated size, filled with the default values, bound at `eng + 0` (G80) / `eng + 0x20`
  (G84+) with flags `0x00190000` (word 3 low bits copy nouveau verbatim).
- Bind `0x2600 + id*4` (G80 `ramfc >> 12`, G84+ `ramfc >> 8`), start bit 31, runlist with the channel.
- Submission: 1024-entry IB in VRAM, 1 MiB push ring, USERD in BAR0 `0xc00000 + id*0x2000`
  (`IB_GET 0x88`, `IB_PUT 0x8c`). Fences: method 0x50 (`SET_REFERENCE`), read back at USERD `0x48`
  (`REF`, G80:GF100 per envytools `g80_pfifo.xml`; nouveau `nv10_fence`).
- Errors (`0x2100 & 0x2140`: cache error, DMA pusher, semaphore) and PGRAPH errors (`0x400100`:
  data error, trap, illegal method) are reported in `hw_info` on a fence timeout; no recovery.

## 5. PGRAPH (`gr.cc`, `grctx.cc`, `N/nvkm/engine/gr/{nv50,g84,ctxnv50}.c`)

- Reset through `PMC_ENABLE` (G80 bit 12; G84+ bits 12 and 21, `nv17`/`g84_mc_reset`), then the
  `nv50_gr_init` sequence: trap enables per TP (`0x1540` unit mask, G80–G9x vs. GT200+ strides),
  interrupt enables, ctxprog upload via `0x400324/0x400328`, zcull setup per chipset.
- `grctx.cc` is a runtime port of `ctxnv50.c` (MIT, notice kept) with the `ctxnv40.h` helpers; it produces
  both the context program and the default context values for the detected chipset and unit mask,
  including the GDDR5 variant (`0x100714 & 7 == 4`).
- TLB flush: G80 and MCP79 use the MMU flush (engine 0); all others wait for PGRAPH idle around it
  (`g84_gr_tlb_flush`).

## 6. 2D acceleration (`accel.cc`) and what is not implemented

Subchannel 4 (Mesa `SUBC_2D`). Setup as Mesa `nv50_screen_init_hwctx`: DMA NOTIFY/DST/SRC/COND = VM
handle, SRCCOPY, no clip, no colour key, safe overlap, COND ALWAYS. Surfaces are linear BGRA8
(`0xcf`) addressed through the VM (`kVmBase + vram`).
- `hw_fill_rect`: `DRAW_SHAPE RECTANGLES` + `DRAW_POINT32` (as xf86-video-nouveau `NV50EXASolid`).
- `hw_blit_2d`: unit-scale `BLIT_*`; overlapping copies within one surface are split into
  non-overlapping bands with `SERIALIZE` in between.
- `hw_blit_mono1bpp`: SIFC with `BITMAP_ENABLE` (I1, MSB first, rows padded to a byte, `WRITE_BIT0` for the
  background), the bitmap streamed as non-incrementing `SIFC_DATA` words, 1792 per header. No available
  reference states the byte order of a bitmap data word: `accel_init` expands a 13x3 pattern, a 24x16 run at an odd x
  (3-byte rows straddling data words) and 8x16 glyphs around a fill, submitted back to back, into scratch VRAM
  for both orders and keeps the one that matches the CPU expansion
  (`Device::sifc_order`). If neither matches, the hook stays unset and gpu-srv expands glyphs in software.
- `hw_wait_idle`: fence round trip, then `0x400700 == 0`.
- Lost channel: a fence that does not signal within 2 s of the channel's last progress (GP_GET or the reference
  word, `chan_progress`; also at a ring wrap) marks the channel lost,
  reports the PFIFO/PGRAPH error, and withdraws all 2D hooks, so gpu-srv continues in software instead of
  waiting 2 s per request. Nothing is submitted afterwards.

3D (`accel3d.cc`, spec `docs/nv-tesla-3d.md`): the fixed-function gpu-srv hooks (Gouraud, one and two
textures, depth/stencil, alpha test, fog, blend) draw with programs built from the shader IR and compiled
by `cg/`. Depth draws render into block-linear colour and zeta copies that are written back to the pitch
surfaces at the end of each command buffer, before 2D operations and flips, and before any draw falls back to
software. The device reports `hw_depth24`, so libGL allocates Z24S8 depth buffers.

The programmable `gpu::pipe` tier (`pipe.cc`, `docs/nv-tesla-3d.md` §12) runs GLSL and Vulkan draws on the
3D class with programs from `cg/`; state outside its tier runs in software per draw.

Known Vulkan non-conformance (hardware limit, reported truthfully): VP_RESULT_MAP entries name VP results
0x00-0x3f only, since 0x40 and 0x41 are the constants 0 and 1 (`gp_input_map`, Mesa nv50_vp_gp_mapping). A
vertex shader therefore passes 64 result components including gl_Position, 60 user components on to the
GP or FP. `maxVertexOutputComponents`, `maxFragmentInputComponents` and `maxGeometryInputComponents` are
60, below Vulkan's minimum of 64; Mesa nv50 reports the same 15 vec4 inputs. GP results reach 0x7f, so
`maxGeometryOutputComponents` is 64. Programs past 60 are refused, never truncated.

Known GL limit (hardware): targets of 16-bit UNORM/SNORM and 8-bit SNORM components render but do not
blend; the colour is written without blending. `pipe_fmt_caps` leaves out `kFmtCapBlend` for them, as Mesa nv50
leaves out PIPE_BIND_BLENDABLE (nv50_formats.c U_IC and U_TC without blending below NVC0). Piglit
fbo-blending-formats (the 12- and 16-bit formats) and fbo-blending-snorm fail for this reason; they skip
such formats only when GL_ARB_internalformat_query2 reports GL_FRAMEBUFFER_BLEND as GL_NONE.

Not implemented: interrupts (everything is polled), channel recovery after an error (the channel is
abandoned).

## 7. Host test

`tmp/nvt-test/` (`build.sh`, run from `tmp/run_tests.sh nvt_test`):
- Builds nouveau's original `ctxnv50.c` against a small shim and compares the context program, context
  size and all default values with the port for 15 chipset/unit-mask/GDDR5 combinations.
- Full probe per chipset on a simulator (registers, VRAM, NV50 MMU walk, RAMFC/RAMHT decode,
  GPFIFO/method interpreter, 2D fill/blit executor): BAR instance and context DMAs, BAR1 identity,
  channel VM, RAMFC constants and placement, engine context, runlist, ctxprog upload, then fill, blit and
  overlapping blits compared pixel by pixel against a CPU reference; SIFC mono expansion (rows straddling
  data words, short bitmaps refused) with the simulator using either word byte order, or neither (hook
  unset); out-of-range requests refused; an injected PGRAPH error leaves the boot framebuffer
  unaccelerated; a stalled channel withdraws the hooks after one timeout and submits nothing more.
- 3D (G86, G80, GT200 unit masks): the simulator executes 3D clears (pitch and block-linear colour, Z24S8
  zeta through the 0x20 view, zeta writes dropped while RT 0 is linear as measured), draws (state checks,
  no depth with a linear target), M2MF copies, pixel SIFC and 2D blits between pitch and block-linear views.
  Checked: the boot self-test, a depth draw through colour and zeta copies with the write-back at flush, a
  colour-only draw into the pitch target, a 2D fill after a depth draw, a refused Z16 draw writing the copies
  back, and the lost channel dropping the fixed-function hooks; hw_lost is set and the pipe hooks stay,
  gpu-srv refuses their work (docs/gpu-3d-interface.md, GPU resets).
- `tmp/g80-test` (`run_tests.sh g80_test`) covers the code generator: golden encodings, the driver contract
  and differential execution against the IR interpreter on a quad simulator.
- `tmp/nvdisp-test` covers the Tesla display path (G80 EVO, cold G94 start with EDID, nv50/gt215 PLLs,
  init scripts).

## 8. Bring-up checklist

**Hardware results, 2026-12-14:** GeForce 8400 GS, G86 (`PMC_BOOT_0` 0x086200a2), primary card POSTed
by the BIOS, 256 MiB, krnl 32-bit on an AMD K8 board (`docs/hardware-testing.md`). Final probe line
`ok G86, 2d, display`; `fbtest` passes (`fb_gfx OK`, hardware fill read back, glyphs, scroll blit,
GEM blit and page flip).

**Hardware results, 2026-12-15 (3D):** same machine. Boot lines:
`[nv-tesla] accel3d: 3D class 0x8297 TPs/MPs 0x102` (1 TP, 2 MPs),
`[nv-tesla] accel3d: self-test pitch clear 0xffff7f00 stencil/stale bytes 0x4000000`,
`[nv-tesla] accel3d: self-test block copy 0xffff7f00`,
`[nv-tesla] accel3d: self-test block clear 0xff0000ff stencil/stale bytes 0x4000000`,
`[nv-tesla] ok G86, 2d, mono, 3d, display`. `fbtest` passes; `gldemo --once` renders with `hw3d=1`;
`glgears --verify` passes with `hw3d=1` (mismatches 15/11/15 within tolerance); `glgears 1000` at
1920x1200, double-buffered: 23.07 ms/frame (43.3 fps) with depth copies loaded and stored per command
buffer; 9.03 ms/frame (110.7 fps) once only the colour copy resolves at the command buffer end; 6.63 ms/frame
(150.7 fps) with block-linear scanout of the colour copy (`glgears 600`, `verify=PASS`), against
680 ms/frame in software
(`glgears --once`, `hw3d=0`). `glgears --once` reports 0 ms for its single frame (submission only, below
the clock resolution).

**Quake, 2026-12-15:** TyrQuake GL (`tyr-glquake -nosound -mem 48 +timedemo demo1`) at 1920x1200 on the same
machine: about 7 fps at the start, 30.9 fps after the warp copies, 52.3 fps after clean colour copies and
resolving only the displayed surface, 109.0 fps with block-linear scanout (`+vid_vsync 0 +vid_restart`) and
59.7 fps with the default vsync. The steps and what each one removed are in BUGS.md. With the programmable
tier enabled: 105.9 fps (libGL mirrors texture uploads for GLSL, written through BAR1).

**Programmable tier, 2026-12-15:** `glsuite` 54 of 65 (the 11 failures are fixed-function cases that fail on
main too), `vksuite` 22 of 22, `gldemo --once` and `vkdemo --once` draw their GLSL/SPIR-V programs on the GPU.

| Step | Result |
|---|---|
| 1 detection | verified |
| 2 PTIMER | verified on the POSTed card |
| 3 devinit | not exercised (card POSTed by the BIOS) |
| 4-5 BAR1 linearity, BAR VM switch | verified; the adopted framebuffer stays visible |
| 6 IGP | not applicable |
| 7 display takeover | verified: VESA framebuffer in BAR3 adopted, EDID preferred 1920x1200 set, hardware cursor enabled |
| 8 VPLL | verified for 1920x1200 through the nv04 path |
| 9-10 PFIFO, PGRAPH | verified (2D channel up) |
| 11 2D | fill verified by readback; scroll and GEM blit pass `fbtest`; notifier not used; SIFC mono expansion verified (probe check passes, `fbtest` term rendering OK) |
| 12 error paths | not exercised |
| 13 3D | verified: init, clears, Gouraud/textured fixed-function draws with depth (gldemo, glgears); GLSL/SPIR-V pipe draws (glsuite, vksuite) |

The original order of the bring-up:

1. `lspci -nn` / `PMC_BOOT_0`: which 8400 variant (G86, G98, GT218) is present; boot log line
   `nv-tesla: ok <chip>, ...` shows what was detected and what failed.
2. PTIMER running at probe time on an un-POSTed card (devinit is only attempted after the timer check).
3. Devinit on a secondary/un-POSTed card: VBIOS from PROM, init tables (opcodes missing from the
   interpreter abort the script), and the CR00/CR1A POST detection taken from nouveau.
4. BAR1 linearity before the BAR VM switch (`bar1_linear`); PRAMIN fallback if it fails.
5. BAR VM switch: page directory offset per chipset, `0x1704` instance write sequence, flush engine 6;
   the adopted framebuffer must stay visible across the switch.
6. IGP (MCP7x/MCP89): stolen memory base from `0x100e10`, aperture-3 PTEs, `+0x1000` reserve
   (**UNVERIFIED**, no IGP host coverage beyond the simulator).
7. Display takeover on the lit output; DAC load detection is not implemented (CRT is chosen by EDID only).
8. VPLL: nv04 two-stage calculation on G8x/G9x, gt215 path on GT218.
9. PFIFO: runlist commit, channel start, first `REF` update after the init fence.
10. PGRAPH: ctxprog load, first context switch into the generated context, `0x400700` idle.
11. 2D: the notifier DMA is the VM ctxdma (**UNVERIFIED**: Mesa uses a dedicated notifier buffer; the
    driver never requests notifies), fill colour format, blit with SAFE_OVERLAP.
12. Error paths: a failed accel bring-up leaves the channel and PGRAPH as they are (no teardown);
    only the display continues.
