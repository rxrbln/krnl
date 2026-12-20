# PowerVR Rogue / BXE on VisionFive 2

Copyright (C) 2026 René Rebe <rene@exactco.de>
SPDX-License-Identifier: GPL-2.0-only

This page collects the JH7110 GPU facts and describes the opt-in Phase 0
identification probe, Phase 1 MIPS firmware boot bring-up, the Phase 2
GPU MMU / TQ shader-memory foundation, the Phase 3 client-context job
submission proof, the Phase 4 TQ_3D clear proof, the Phase 5 blit proof,
the Phase 6 persistent runtime and the programmable hardware rasterization
path (including depth and perspective-correct multi-varying shading).
The driver still does not expose scanout, DRM/KMS or GL/Vulkan capability
advertising beyond its raster tier; the DC8200 boot framebuffer and the
software GL/Vulkan pipe remain the active display and rendering path for
unsupported state.

## Hardware

| | |
|---|---|
| GPU | Imagination PowerVR Rogue BXE-4-32 (StarFive JH7110) |
| MMIO | `0x18000000`, 1 MiB aperture (`0x100000`) |
| IRQ | PLIC source 82 |
| BVNC | 36.50.54.182 (`B=36, V=50, N=54, C=182`) |
| Packed BVNC | `0x00240032003600B6` |
| PBVNC registers | little-endian 32-bit words at `+0x20` (low) and `+0x24` (high); expected `lo=0x003600B6`, `hi=0x00240032` |
| Clocks | StarFive SYSCRG at `0x13020000`: GPU APB, AXI/NOC bus, RTC toggle, core and system clock gates (`0xC0`, `0xC8`, `0xC4`, `0xB8`, `0xBC`; enable is bit 31) |
| Resets | StarFive SYSCRG reset assert/status (`0x2F8` / `0x308`), GPU APB/DOMA bits 21 and 22; deasserted together after the clocks are enabled, and the status bits (`0x308`) are polled until set (released) |
| Power | StarFive PMU at `0x17030000`, GPU power domain bit 2 (`1 << 2`) in the power control/status registers; the GPU requires this domain on before register access |
| Firmware | `rgx.fw.36.50.54.182` (MIPS firmware for the GPU's on-chip controller, 126976 bytes) and `rgx.sh.36.50.54.182` (companion TQ shader firmware, 383136 bytes); both are required before any Phase 2 work |

`hal/riscv64/visionfive2/board.cc` contains `vf2_gpu_probe()`, which snapshots and
then sequences the PMU power-domain request, the SYSCRG clock gates and the reset
deassertion, rolling everything back if the PMU handshake or reset release times out.
`vf2_devices()` exposes the result as one platform device with
`kind = abi::kPlatformPvrRogue` (`include/abi/platform.h`), MMIO `0x18000000`, size
`0x100000` and IRQ 82. This is gated by the kernel command line:

- `vf2.gpu=1`, or the bare `vf2.gpu` token, opts in to the probe and boot.
- Without either token the GPU is neither powered nor mapped, the platform-device
  list stays empty, and boot behavior is unchanged.

## Phase 0 probe

`gpu/drivers/pvr-rogue/regs.h` holds the register offsets and the expected BVNC;
`gpu/drivers/pvr-rogue/driver.cc` implements
`fb::attach_pvr_rogue(abi::IoRing&, FbDev&)`. On the boot-framebuffer path
`gpu/drivers/probe.cc` calls it after `attach_mali400()`. The probe:

1. Iterates `kDevMapPlatform` slots (`aux[0] = i`, `aux[1] = kPlatformPvrRogue`)
   starting at 0, stops silently on `abi::kErrNoEnt`, and skips slots that fail or
   report another device kind. With no `vf2.gpu` opt-in this is a no-op.
2. Requires a nonzero `mmio_va` and `mmio_size >= 0x28` (through `PBVNC` high).
3. Issues `fence iorw, iorw` before touching MMIO, then reads the two PBVNC words
   from a `volatile uint32_t*` with `abi::le32_to_cpu()`.
4. Logs the raw words, assembled BVNC and expected value with `usr::KlogLine`.
   The match is accepted only for `36.50.54.182` (`0x00240032003600B6`).
5. On a match sets `display.hw_info = "pvr-rogue-detected"` and proceeds to the
   Phase 1 firmware boot path below. On a mismatch sets
   `display.hw_info = "pvr-rogue-unknown"` and logs the mismatch without crashing.
   `display.hw_status = status` reports cached probe/boot values via
   `/dev/fb0/ctl`; `status()` never performs live MMIO reads.

The probe deliberately does not modify the scanout, geometry, `name`, `pixels`,
`fb_bytes`, `hw_present` or any acceleration/pipe hook. If the probe is disabled,
missing, fails or sees an unexpected BVNC, the boot framebuffer and software
GL/Vulkan pipe continue to work exactly as before.

## Phase 1 firmware boot

`gpu/drivers/pvr-rogue/fw_image.h` parses the StarFive DDK 1.19 firmware footer
(`FW_INFO_VERSION 2`, 4 KiB footer, six layout entries, BVNC
`0x00240032003600B6`, page size 4096, PVR 1.19 build 6345021) and loads the
32-bit little-endian MIPS ELF segments into the code/data heap buffers.
`gpu/drivers/pvr-rogue/fw_defs.h` carries the exact DDK 1.19-32-bit layouts for
the BXE-4-32 build: 32 MiB firmware heap at MIPS `0xc0000000`, 192 KiB config heap
at offset `0x1fd0000` (`CONNECTION_CTL` at +0, `OSINIT` at +`0x10000`, `SYSINIT`
at +`0x20000`), a 32 KiB MIPS page table mapped as two 16 KiB chunks
(`pt_log2_page_size=14`), and the interface structure offsets/sizes. Host tests
check every transcribed constant and reject malformed footer/ELF/shader inputs.

`gpu/drivers/pvr-rogue/boot.cc` implements `pvr::rogue::boot_firmware()`:

1. Reads `rgx.fw.36.50.54.182` (and validates `rgx.sh.36.50.54.182` when present)
   from the VFS search paths `/lib/firmware`, `/fat/firmware`, `/fat`,
   `/ext2/lib/firmware`, `/ext2/firmware` and `/ext2`.
2. Allocates contiguous cached DMA blocks through `kDmaAlloc`: 26 pages for code
   at heap offset 0, 5 pages for private/boot data at `0x32000`, 128 KiB of
   auxiliary structures at `0x100000`, the 48-page config heap at `0x1fd0000`,
   and an 11-page block aligned down to a 16 KiB boundary for the 32 KiB page
   table.
3. Populates the page table with uncached/dirty/valid/global PTEs (`0x17`),
   writes `RGXMIPSFW_BOOT_DATA` (stack physical address, GPU register base
   `0x18000000`, PT physical chunks, `pt_log2_page_size=14`, `pt_num_pages=2`),
   initializes `CONNECTION_CTL`, `OSINIT` (KCCB/return slots/FWCCB/HWR/Trace/OS
   data pointers plus layout-version-3 compatibility blocks), `SYSINIT` (MIPS
   state, fault page, fixed heaps, runtime/trace/sysdata/GPU-util addresses,
   clock speed 594 MHz, marker), `OSDATA`, `SYSDATA`, `RUNTIME_CFG`, CCB controls,
   and a `0xDEADBEE0` fault page.
4. Flushes all DMA blocks (mapped uncached with `abi::kDmaWc`, so the flush is
   an `iorw` fence) and runs the vendor MIPS start sequence: `SYS_BUS_SECURE=0`, soft-reset assert/release, SLC
   `PVR_HASH1` + bypass burst combiner, `MIPS_WRAPPER_CONFIG` for the register
   bank and microMIPS boot, boot/data/code remaps plus the BRN 63553 remap5,
   GARTEN idle metadata, MIPS debug config, AXI-ACE Lite config, then release
   `SOFT_RESET` and wait.
5. Polls `SYSINIT.bFirmwareStarted` (cleaning/invalidating the cache line on each
   sample), waits briefly for the compatibility block, and records/logs the
   firmware processor version, DDK version/build, hardware and firmware BVNCs,
   power/connection states and fault-stage registers. On timeout it logs the
   bootloader stage, boot error state, MIPS state and wrapper error registers.

Hardware validation with opt-in `vf2.gpu=1` boot and the hot-reloaded
`gpu-srv`:

```
[pvr-rogue] pbvnc lo=0x003600b6 hi=0x00240032 bvnc=0x00240032003600b6 expected=0x00240032003600b6
[pvr-rogue] detected BXE-4-32
[pvr-rogue] fw /fat/rgx.fw.36.50.54.182 version=1.19 build=6345021 bvnc=0x00240032003600b6 code=0x0001a000 data=0x00005000 data_off=0x00032000
[pvr-rogue] shader /fat/rgx.sh.36.50.54.182 version=0x00010113 bytes=383136
[pvr-rogue] boot: starting MIPS fw code_pa=0x000000004a258000 data_pa=0x000000004a25c000 pt_pa=0x000000004a2b0000
[pvr-rogue] firmware boot ok ts=01104ce5 comp=1 fwproc=0x00000001 ddk=0x00010013 build=6345021 hw_bvnc=0x00240032003600b6 fw_bvnc=0x00240032003600b6 pow=1 fw_state=2 os_state=0 irq=82
```

After the firmware reports `bFirmwareStarted`, `boot.cc` runs
`runtime_health_check()`: it claims IRQ 82, records
`MIPS_WRAPPER_IRQ_ENABLE` and `MTS_DM0_INTERRUPT_ENABLE`, clears any pending
wrapper interrupt, writes a `RGXFWIF_KCCB_CMD_HEALTH_CHECK` (`0x2abc006f`)
command into the kernel CCB, advances the KCCB write offset, kicks
`MTS_SCHEDULE` for DM_GP, and polls the CCB read offset/return slot and wrapper
IRQ status. HEALTH_CHECK is fire-and-forget in the DDK firmware: completion may
be signalled by the KCCB read-offset advance (and/or wrapper IRQ) without a
return-slot bit, so the driver accepts either.

On VisionFive 2 with opt-in `vf2.gpu=1` boot the runtime check logs:

```
[pvr-rogue] runtime irq=82 claim=ok enable=0x00000001 mts_dm0=0x00089200 irq_before=0x00000000 irq_after=0x00000000 health=ok consumed=1 slot=0 rtn=0x00000000 rd=1 wr=1 fired=0 polls=0 poll_ms=0
```

`/dev/fb0/ctl` reports `drv=boot-fb info=pvr-rogue-fw-booted pvr_boot=booted
pvr_fw_major=1 pvr_fw_minor=19 pvr_fw_build=6345021 pvr_fw_started=1
pvr_comp_updated=1 pvr_fw_bvnc_hi=0x00240032 pvr_fw_bvnc_lo=0x003600b6
pvr_shader_ok=1 pvr_irq_claimed=1 pvr_irq_enable=0x00000001 pvr_mts_dm0_irq=0x00089200 pvr_kccb_rd=1 pvr_kccb_wr=1 pvr_health=ok pvr_kccb_consumed=1`
alongside the probe fields; the scanout remains `boot-fb` and no acceleration
hooks are exposed. With the normal command line the probe does not run and
`/dev/fb0/ctl` stays on `drv=boot-fb` with no `pvr_*` fields.

## Phase 2 GPU MMU and TQ shader memory

`gpu/drivers/pvr-rogue/mmu.h` carries the DDK 1.19 Rogue GPU MMU layout:
40-bit device virtual addresses with a 4-byte page catalogue (1024 entries),
8-byte page-directory and page-table entries (512 entries each), and 4 KiB
data pages.  Host tests cover the index extraction, PC/PD/PTE encodings and
the protection bits (`SLC bypass`, cache coherent, read-only, PM/FW protect).

After the Phase 1 health check, `boot.cc` runs `runtime_phase2()`:

1. The `rgx.sh` TQ shader image is split into the client section
   (`size_client`, 167568 bytes / 41 DMA pages) and the fragment/USC section
   (`size_fragment`, 215568 bytes / 53 DMA pages), matching the DDK page
   rounding `(size / 4096) + 1`, copied into separate cached DMA blocks and
   flushed.
2. Three 4 KiB DMA pages hold the client GPU page catalogue, page directory
   and page table.  A fourth page is a test buffer.  The client page table
   maps the CLI block at GPU VA `0x100000000`, the USC block at `0x100040000`
   and the test page at `0x100080000` (95 mapped pages in one 2 MiB PD
   window) with valid + SLC-bypass PTEs.
3. A `RGXFWIF_FWMEMCONTEXT` (32 bytes) is written into the free tail of the
   auxiliary firmware heap at `0xC0110000`, with the page-catalogue physical
   address and `uiPageCatBaseRegSet = 0xFFFFFFFF`.  The unused tail also
   reserves space for the TDM firmware context, client CCB control and an
   8 KiB client CCB for the next Phase 2 step.
4. All page tables, the test page and the firmware memory context are flushed
   (uncached `kDmaWc` DMA mappings; cached mappings still use
   `kAdvise(kAdvCacheFlush)`).  The driver writes `0xFFFFFFF6` to the
   MMU-cache sync primitive at `0xC010F100` and submits
   `RGXFWIF_KCCB_CMD_MMUCACHE` (`0x2abc0066`, flags `PC|PD|PT|TLB = 0x1f`,
   update value `0xFFFFFFF7`) through the kernel CCB.  Completion is verified
   both by the KCCB read offset advancing and by the firmware updating the
   sync primitive to `0xFFFFFFF7`.

Hardware validation on VisionFive 2 with opt-in `vf2.gpu=1` boot and
hot-reloaded `/fat/gpu-srv.elf` produced:

```
[pvr-rogue] runtime irq=82 claim=ok enable=0x00000001 mts_dm0=0x00089200 irq_before=0x00000000 irq_after=0x00000000 health=ok consumed=1 slot=0 rtn=0x00000000 rd=1 wr=1 fired=1 polls=1 poll_ms=0
[pvr-rogue] phase2 shader_cli=167568/41 shader_usc=215568/53 mmu_pages=95 pc=0x000000004aa81000 cache=ok sync=0xfffffff7 consumed=1 slot=1 rtn=0x00000000 rd=2 wr=2 poll_ms=0 submit_ms=0
```

`/dev/fb0/ctl` then reports `pvr_shader_mem=1`,
`pvr_shader_cli_bytes=167568`, `pvr_shader_usc_bytes=215568`,
`pvr_mmu_ready=1`, `pvr_mmu_pages=95`, `pvr_mmu_pc=0x...`,
`pvr_mmu_test_pa=0x...`, `pvr_mmu_cache=ok`, `pvr_mmu_sync=0xfffffff7`,
`pvr_mmu_cache_consumed=1` alongside the Phase 0/1 fields; the scanout still
reports `drv=boot-fb` and no acceleration hooks are exposed.  With the normal
command line the probe does not run and `/dev/fb0/ctl` stays on `drv=boot-fb`
with no `pvr_*` fields.

## Phase 3 client context and KICK submission

The BXE-4-32 DDK build has neither `RGX_FEATURE_FASTRENDER_DM` nor
`RGX_FEATURE_TLA`, so the first client transfer context uses the 3D data
master (`eDM = 3`) and TQ_3D commands rather than TDM/2D.  `boot.cc` now runs
`runtime_phase3()` after the Phase 2 setup:

1. It zeroes the TQ context-state page at `aux+0x14000` and a 176-byte
   `RGXFWIF_FWTRANSFERCONTEXT` at `aux+0x10100` (common context: client CCB
   control at `0xC0110200`, CCB at `0xC0110400`, context state at
   `0xC0114000`, priority 1, `HAS_DEFER_COUNT` misc flag, eDM = 3, max
   deadline 40000 ms, memory context at `0xC0110000`).
2. It initializes the 24-byte client `RGXFWIF_CCCB_CTL` at `aux+0x10200`
   with wrap mask `0x1FFF` and zero write/read/dep/second-read offsets.  The
   normal DDK path leaves the ctl write offset at zero and passes the host
   write offset in the KICK command.
3. It writes a 40-byte client CCB stream at `aux+0x10400`: a NULL task
   (`0x2abc80d2`, size 0) followed by an UPDATE (`0x2abc00d5`, size 8) with
   one UFO entry writing `0x12345678` to the aux UFO word at `0xC011F000`
   (pre-filled with `0xDEADBEEF` as a sentinel).
4. It flushes the context/CCB/ctl state, submits `RGXFWIF_KCCB_CMD_KICK`
   (`0x2abc0065`: context, write offset 40, wrap `0x1FFF`, no cleanup
   controls), drains the firmware CCB (logging and advancing the read offset
   when firmware posts notifications), and polls the client CCB read/dep
   offsets and the UFO word with cache clean/invalidate before each sample.

Hardware validation on VisionFive 2 with opt-in `vf2.gpu=1` boot and
hot-reloaded `/fat/gpu-srv.elf`:

```
[pvr-rogue] phase3 ctx=0xc0110100 kick=ok submitted=1 consumed=1 slot=2 rtn=0x00000000 cco_rd=40 cco_dep=40 ufo=0x12345678 poll_ms=0 fwccb=0
```

`/dev/fb0/ctl` additionally reports `pvr_kick=ok`, `pvr_kick_submitted=1`,
`pvr_kick_consumed=1`, `pvr_kick_slot=2`, `pvr_kick_cco_rd=40`,
`pvr_kick_cco_dep=40`, `pvr_kick_ufo=0x12345678`, `pvr_kick_ms=0` and
`pvr_fwccb_drained=0` while scanout remains `drv=boot-fb`.  This proves
firmware context scheduling, client CCB consumption and UFO/fence writeback;
the actual TQ_3D/3D command payload and shader/PDS mappings are next.

Host checks run on the build host:

```sh
sh gpu/drivers/pvr-rogue/test/probe_test.sh
sh gpu/drivers/pvr-rogue/test/fw_test.sh
```

`sh scripts/test.sh riscv64` and the VisionFive 2 build also pass.

## Phase 4 TQ_3D clear

The BXE-4-32 DDK has no 2D/TDM fast-render path, so `runtime_phase4()`
validates the 3D data master with a shader-independent TQ_3D solid-color
clear:

1. Allocates DMA pages for the PDS program (`0xDA0000010000`), the USC EOT
   program (`0xE00000010000`), and their page tables; maps the PDS page at
   `kPdsExecHeapBase + 0x10000` and the USC page at
   `kUscExecHeapBase + 0x10000` into the client page catalogue built in
   Phase 2, then cycles the MMU cache sync primitive (`0xFFFFFFF7` to
   `0xFFFFFFF8`).
2. Writes a 10-dword PDS clear/EOT kick program and a 20-dword vendor USC EOT
   blob (`kTq3dClearEotCode`) plus NOPs at the USC page.
3. Appends a 160-byte TQ_3D CCB record at client CCB offset `0x28` (frame
   header at `+0x38`, the 144-byte `sTransRegs` block at `+0x40` with
   `BGOBJVALS`, `USC_PIXEL_OUTPUT_CTRL=0x1ff8`, `CLEAR_REGISTER0=0xff4080ff`,
   `ISP_MTILE_SIZE=0x00010001`, `ISP_CTL=0x00023000`, `EVENT_PIXEL_PDS_*`
   offsets, `ISP_RENDER=3`, `FRAG_SCREEN=0x000f000f`, and
   `PBE_WORDX_MRTY`), followed by an UPDATE command with a `0x55aa1234` UFO
   at `0xD8`.  The KICK carries client CCB write offset `0xF0`.
4. Waits for the UPDATE completion and checks the 16x16 RGBA8 target buffer
   (GPU VA `0x100080000`): all 256 words must equal `0xff4080ff`.

`RGXFWIF_SYSDATA.ui32ConfigFlags` is left clear so the firmware runs its full
`GPUInit` sequence.  Enabling `RGXFWIF_INICFG_POW_RASCALDUST` (`0x10`, plus
the DDK default `CTXSWITCH_PROFILE_MEDIUM` `0x20000`) sets firmware global
`g168c` bit 16 and selects the alternate RD power path, which skips `GPUInit`,
clears the PDS/USC execution-base registers after each job and leaves the
sampling control registers with a half-pixel offset.  The first bring-up used
`0x20010`; that path avoids the GPU init sequence but cannot be mixed with the
persistent TA/3D raster path.  The firmware timeout tracker fields are at
SYSDATA offsets `0xdd4`/`0xdd8`/`0xddc`.

Hardware validation on VisionFive 2 (hot-reloaded `gpu-srv`, opt-in
`vf2.gpu=1` boot):

```
[pvr-rogue] phase4 kick p4v=1 cfg=0x008d7000 ok=1 consumed=1 slot=4 rtn=0x00000000 ms=0 irq=0
[pvr-rogue] phase4 clear=ok dest_va=0x0000000100080000 pds=0x000000004a327000 usc=0x000000004a326000 mmu=ok sync=0xfffffff8 submitted=1 consumed=1 slot=4 rtn=0x00000000 cco_rd=240 cco_dep=240 ufo=0x55aa1234 word=0xff4080ff mismatch=0 poll_ms=0
```

`/dev/fb0/ctl` reports `pvr_clear=ok`, `pvr_clear_mismatch=0`,
`pvr_clear_word=0xff4080ff`, `pvr_clear_ufo=0x55aa1234`,
`pvr_clear_cco_rd=240`, `pvr_clear_cco_dep=240`, `pvr_clear_ms=0` and
`pvr_pow_state=1`, while scanout remains `drv=boot-fb`.

## Phase 5 TQ_3D blit / RGBA8 copy

The vendor `TQ_3DCopyBlitCore` payload was reversed under qemu-riscv64
(`/tmp/opencode/pvr/blit_capture/`): a 16x16 linear RGBA8 blit uses the
precompiled USC fragment from `rgx.sh.36.50.54.182` (shader index 372 at
USC offset `0xb888`, mapped at `0xE00004b000`) plus a PDS page containing:

- `+0x000` texture-state DMA descriptor pointing at a General-heap image
  state block (`0x1000c0000` for the test),
- `+0x100` PDS shader task referencing the USC fragment,
- `+0x200` pixel-event program referencing the EOT page at `0xE000010040`,
- `+0x300` static 2-word PDS UniTex program.

The General state block holds the source surface address/format/stride; the
destination surface is programmed through `PBE_WORDX_MRTY` and the pixel-event
program words 2/3.  The test copies a 16x16 pattern from
`0x100080000` to `0x100090000`.

**PDS/USC execution bases:** with the config flags clear, the firmware's
`GPUInit` routine runs and writes `RGX_CR_PDS_EXEC_BASE` (`0x610`) and the
three USC code-base registers (`0x4008`, `0x4010`, `0x4028`) from SYSINIT
`sPDSExecBase`/`sUSCExecBase`.  The TDM context switch still leaves them
cleared between jobs on this minimal bring-up, so the host programs them
immediately before each TQ_3D or TA/3D KICK; when zero, PDS/USC fetches fault
at their 32-bit offsets (`0x10000`, `0x4b880`, ...).

Hardware validation on VisionFive 2 (hot-reloaded `gpu-srv`):

```
[pvr-rogue] phase4 clear=ok dest_va=0x0000000100080000 ... word=0xff4080ff mismatch=0
[pvr-rogue] phase5 blit=ok dst_va=0x0000000100090000 mmu=ok sync=0xfffffff9 submitted=1 slot=6 rtn=0x00000000 cco_rd=440 cco_dep=440 ufo=0x55aa1234 word=0xa5000000 mismatch=0 poll_ms=0
```

`/dev/fb0/ctl` reports `pvr_blit=ok`, `pvr_blit_mismatch=0`,
`pvr_blit_word=0xa5000000`.  Scanout still remains `drv=boot-fb`.

## Phase 6 persistent runtime and gpu-srv pipe integration

`runtime_selftest()` in `boot.cc` creates system BOs through the persistent
runtime (`rt.cc`), clears four RGBA8 targets (16x16, 64x64, 256x128 with a
320-texel stride, and 1280x1024) with the TQ_3D solid-clear path and verifies
every pixel:

```
[pvr-rogue] phase6 clear=ok w=16 h=16 stride=16 ... mismatch=0
[pvr-rogue] phase6 clear=ok w=64 h=64 stride=64 ... mismatch=0
[pvr-rogue] phase6 clear=ok w=256 h=128 stride=320 ... mismatch=0
[pvr-rogue] phase6 clear=ok w=1280 h=1024 stride=1280 ... mismatch=0
```

The system-BO arena maps SHM pages through a dedicated client GPU VA window
(PC slot `0x100`, base `0x4000000000`, 512 MiB) with per-page `kPteSlcBypass`.
VisionFive 2 has no RISC-V MAE attribute bits, so CPU caches are not coherent
with the GPU.  JH7110 exposes an uncached DRAM alias at `pa + 0x4_00000000`
(the `uncached-offset` in the `cache-controller@2010000` device-tree node; the
framebuffer path already uses it).  The kernel direct/identity map includes
that alias, maps `kMapWc` user SHM pages in the alias range, and maps
`kDmaAlloc` buffers requested with `abi::kDmaWc` through the same alias.  The
PVR DMA and system-BO flush hooks then only issue the `iorw` fence instead of
`kAdvCacheFlush`; cached mappings still take the `kAdvCacheFlush` path.
Because SHM pages are zeroed through the cached direct map (`phys_zero`) and
may still be dirty in L1/L2, the map path cleans and invalidates each
contiguous base-physical run once before returning the `kMapWc` mapping;
without that clean, sparse dirty lines wrote back over GPU clears (for example
48/32768 and 3232/1310720 mismatches).  The GPU sees the base physical address
and the CPU sees the uncached view.

Without the uncached mapping the flush cost dominates: `vf2_cache_clean`
(512 KiB L1 evict plus one MMIO `FLUSH64` per 64 bytes) takes roughly a second
per 5 MiB, giving ~69.2 s for `gltest` and ~4.3 s per `glgears` frame.  With
the uncached alias and base-page clean, `gltest` reports `29 passed, 0 failed`
and `glgears 10` takes ~1.1 s (~110 ms/frame, ~9.1 fps) after busy-polling the
firmware completion loops and moving the clear and scanout present to the
GPU.  The remaining time is dominated by the per-draw TA/3D firmware job
execution (~8 ms/draw), the GPU present copy (~13 ms/frame) and colour clear
(~9 ms/frame).

The client CCB wraps with a `RGXFWIF_CCB_CMD_TYPE_PADDING` header whose size is
the remaining bytes minus the 16-byte header, followed by the next command at
offset 0; the TQ_3D clear block is `0xB0` bytes plus a `0x18`-byte UPDATE.

`pipe.cc` installs the gpu-srv raster-tier hooks only after the runtime
self-test passes:

- `hw_sys_take/give` hand out system BOs with `sys_used` accounting and
  `sys_reach = 512 MiB`; OOM is declined before writes.
- `pipe_raster_clear` accepts single-sample 16-aligned linear RGBA8/BGRA8
  targets without a partial scissor.  It prefers one hardware raster draw for
  colour clear, depth/stencil clear or combined colour+depth clear, and keeps
  the synchronous TQ_3D colour clear plus CPU packed depth/stencil clear as
  fallbacks for surfaces or masks the raster clear cannot cover.  Anything
  else returns `kDeclined` so gpu-srv clears it in software.
- `pipe_raster_present` maps the scanout framebuffer into the PVR MMU and
  copies the presented surface to it with a full-screen textured GPU draw when
  the surface is a full-screen linear 32-bit image; other presents use the
  2D copy path.
- `pipe_raster` accepts programmable draws for the supported shader subset
  (below) and declines unsupported state to the software fallback.
- `pipe_caps` reports `kSm3` with `kPipeFeatHw | kPipeFeatFallback` and
  conservative limits; no unsupported features are advertised.

The runtime selftest also runs 45 consecutive 16x16 clears to cross the 8 KiB
client CCB wrap (`phase6 wrap=ok`).  With `GPUInit` active the firmware still
finishes a post-job context switch after the UFO write.  The host busy-polls
the UFO, both client CCB read/dependency cursors and the firmware cleanup
counter instead of sleeping 1 ms per iteration, and re-programs the execution
bases immediately before each kick.  Clear and raster submissions retry a job
up to four times when a transient context reset is observed; `/dev/fb0/ctl`
reports the counters as `pvr_rt_clear_retry` and `pvr_raster_retry`.  In
`glsuite` this produced `pvr_rt_clear_fail=0` with no retries on the final
GPUInit path.

Hardware validation via `gltest.elf` and `glsuite.elf` over gpu-srv:

```
[gltest] SUMMARY: 29 passed, 0 failed
[glsuite] SUMMARY: 100 passed, 5 failed, 96 skipped
```

The five remaining `glsuite` failures are also present on the pre-FBO build:
stencil, S3TC RGB DXT1, cube-map edge filtering and a sticky client
`GL_INVALID_OPERATION` in `stream_replacement` (its pixel checks pass).
`gltest` runs its window clears on the legacy path, while `glsuite` exercised
`pipe_raster_clear` and hardware draws (`/dev/fb0/ctl` reported
`pvr_rt_clears=137 pvr_rt_clear_fail=0 pvr_rt_clear_retry=12`,
`pipe_hw=277 pipe_sw=132` and `pvr_sys_used_kib=0` after the client exits;
the 49 boot clears are included in the count).  `/dev/fb0/ctl` reports
`info=pvr-rogue-raster` and `pvr_sys_limit_kib=524288`.
The synchronous driver leaves `hw_fence/hw_fence_passed` null: with
synchronous completion there is no pending GPU work, and omitting them lets
`gem_close` release system BOs immediately instead of deferring them until a
reap that needs `hw_rest`.

## Phase 7 programmable 3D rasterization

`gpu/drivers/pvr-rogue/tri.cc` (alias `raster::selftest`) initializes the
programmable render tier after the Phase 6 clears pass.  The renderer builds
and submits TA/3D jobs from host-addressed linear BOs:

- `raster.cc` owns the per-draw general state page (`0x200000000`): VDM state
  at `+0x34000`, TA state at `+0x35000`, index/vertex buffer pages, region
  headers, TPC array, PM freelists and PPP state at `+0x17000`; the PDS code
  page is at `kPdsExecHeapBase + 0x4000`, the USC code page at
  `kUscExecHeapBase + 0x18000` (vertex program at +0, fragment program at
  +0x1000).  The static capture fixtures in `tri_capture.cc` / `cs_data.cc`
  provide the vendor context-switch, VDM state, PPP baseline, index/vertex
  state and terminate blobs; per-draw code fills in the dynamic fields.
- `pds.cc` builds the PDS programs: vertex passthrough attribute fetch from
  the per-draw vertex buffer, triangle pixel-kick, pixel-event/EOT target
  state and the generic varying coefficient program.
- `usc.cc` compiles the supported fragment subset (one `kColor0` output, zero
  to four vec4 varying inputs, up to two 2D/rectangle float samplers,
  `Mov`/`Max`/`Min`/`Mul`/`Add`/`Mad`/`Fma`/`Dp2`/`Dp3`/`Dp4`,
  `Rcp`/`Rsq`/`Sqrt`/`Log2`/`Exp2`/`Floor`/`Fract`/`Div`/`Pow` and
  `Tex`/`Txp`, swizzles, immediates, `kConst` constant-buffer sources, masked
  and saturated texture destinations and saturate), lowers fixed-function
  blending/colour mask into the fragment program, and emits
  `DITR`/pixel-output code.  Dot products are lowered to a `mul` plus `fma`
  chain and replicated to the destination mask; `Txp` divides coordinates by
  `w` with `rcp`+`mul` before sampling; single-source `sngl` ops use the
  compact 8-byte PCO form (or the extended register form), `Floor` uses the
  `fmul` source-0 floor modifier and `Fract`/`Sqrt`/`Pow`/`Div` are lowered
  with those primitives.  Negated/absolute source operands are lowered by
  `apply_src_modifiers()`: immediate operands use the instruction modifier
  bits when present, while register neg/abs uses cached 1.0/0.0 scratch temps
  and a single FMA with source-0 modifier bits (`byte2 |= 0x04` for abs and
  `0x08` for neg, verified against the vendor disassembler).
- `sw_pipe` prepares host vertices, triangles, clipping and up to four
  varying inputs (or one zero dummy varying when the fragment shader has no
  inputs).  `Sem::kFragCoord` inputs are synthesized as a non-perspective
  varying from the interpolated window coordinates (`win.x`, `fc`-mapped
  `win.y`, `win.z`, `inv_w`); hardware batch vertices are shifted by (-0.5,
  -0.5) because the coefficient interpolator evaluates at integer pixel
  coordinates while GL/Vulkan fragments are specified at pixel centres.
  `pipe.cc::hook_raster` validates the target/depth surfaces and state, then
  calls `raster::submit`.  FBO colour textures created by `gpu-srv` are
  GPU-addressable through `FbDev::pipe_tex_sys` (texture BOs are allocated via
  `hw_sys_take` and PVR MMU mappings even when created sample-only), so FBO
  clears and draws stay on hardware.

### Vertex/output layout and state

The vertex shader is constructed per draw at USC+0.  It copies the input
`vi0..viN` (vertex-buffer dwords `x, y, z, inv_w`, then each vec4 varying) to
logical output dwords `0..`, using the 12-byte template
`66 60 08 <out> d0 3f 87 <0x80|input> 04 00 00 00`, and appends the original
`usc.cpu[0x48..0x68]` tail (output 1, padding and output 0 END).  Outputs
`0..3` are the clip position; perspective draws add `inv_w` at output 4 and
put the N varying inputs at `5+4j`; non-perspective draws put them at
`4+4j`.  Input/vertex stride is `16 + 16*N` bytes and
`out_count = 4 + 4*N + (perspective ? 1 : 0)`.

The dynamic state fields are:

- VDM state 0 `0x4c000000 | (cam_size << 7)`; state 4 is `out_count`; state 5
  packs `max_inst`, `unified = (4 + 4*N + 3) / 4`, and the phase word, using
  the Mesa pvr_calculate_common_geometry_state sizing for the output count.
- PPP `OUTPUT_SEL` at `kGenPppOff + 0x40` is `out_count << 24`;
  `TA_STATE_VARYING0` at `+0x44` is `out_count - 4` (`f32_linear`); the
  varying-size word at `+0x28` carries `pds_varyingsize` and `usc_varyingsize`;
  `ppp_terminate()` supplies `+0x5c`/`+0x60`; PDS data +0x08/+0x0c and USC
  +0x486/+0x498 carry the PBE target address; USC +0x550/+0x558 carry the
  target texture state used by the background/load-op program.
- For perspective draws, the generic PDS coefficient program emits a W
  iterator (`0x03000000`, destination 0) and one 4D Gouraud perspective
  iterator per input (`0x030d0000 | (off << 8) | off`, `off = 2 + 8*j`,
  destination `1 + 4*j`).  Non-perspective draws use
  `0x030c0000 | (off << 8) | off`, `off = 8*j`, destination `4*j`; the data
  block is rounded to `ALIGN(2 * niter, 4)` dwords.  USC coefficients map
  input `j` component `c` to `4 + 16*j + 4*c` for perspective (the
  `DITR` mode is 2 for component 0 and 3 for the other components) or
  `16*j + 4*c` for non-perspective; PPP `usc_varyingsize =
  ceil(((perspective ? 4 : 0) + 16*N) / 16)` and `pds_varyingsize =
  coeff_dwords / 4`.

### Depth testing, clears and render state

Depth targets are linear, 16-aligned `width`/`height` buffers with tight
`pitch == width * bpp` and the same size as the colour target.  The supported
formats are Z24S8 (low 24 bits depth, high 8 bits stencil), Z16 and Z32F.
The TQ_3D clear path programs `ISP_ZLSCTL` with the tile extents
`((w/16 - 1) << 3) | ((h/16 - 1) << 27)`, load/store format bits 23/25
(1 = 24BITINT, 2 = 16BITINT, 0 = F32Z), load/store enables bits 15/19 and
`forcezload`/`forcezstore` bits 1/2; twiddled bits 13/17 stay zero for
linear memory and `RENDERFLAGS_DEPTHBUFFER` (`ui32Flags = 0x80`) enables the
depth buffer.  The per-draw PPP ISPA words at `kGenPppOff + 0x0c` (front)
and `+0x14` (back) encode the depth compare and write-disable mask as
`(cmp << 17) | (write ? 0 : 1 << 21)`; the TA compare order matches
`abi::PipeCompare`.  The Z24 clear conversion computes `depth * 16777215 + 0.5`
in double precision: doing it in float rounds `16777215.5f` to `2^24` and masks
to zero, which previously made depth clears not match fragment depth.

Hardware scissor/clipping uses the IPF scissor table at General+`0x17100`
(`scissor_word0/1`, inclusive min / exclusive max pixels), the per-job
`ISP_SCISSOR_BASE` in the 3D CCB payload, `TA_STATE_ISPCTL.scenable`,
`TA_STATE_ISPDBSC` (`scindex=0`, inserting one word into the PPP baseline so
the main VDM update is 21 words) and `TA_REGION_CLIP0/1` in 16-pixel blocks
(`region_clip0/1`).  `pipe.cc` passes the render-area clip rectangle into
`raster::Target` and declines out-of-target clips before submission.

### Depth/stencil, textures and background load-op

Stencil uses packed Z24S8: `ISP_ZLSCTL` sets `sloaden`/`sstoreen` and uses the
same base address with stencil enable zero, `RENDERFLAGS` is `0x180`, PPP
front ISPA/ISPB carry the stencil reference/compare/ops, and the CPU packed
clear preserves the opposite aspect (depth or stencil) while updating only
the selected mask.  Only single-sided front stencil state is advertised.

Textures are linear STRIDE image state descriptors for RGBA8/BGRA8, 16-bit
R5G6B5 (alpha read as one), A4R4G4B4 and A1R5G5B5, with the hardware swizzle
mapping the memory field order (low field first) to logical RGBA and
`alpha_msb`/`stride` set per format.  Mipmapped 2D textures support tight
linear chains of up to 15 levels: `STRIDE_IMAGE_WORD1` carries
`mipmaps_present` and the accessible level count, the base-level address and
stride come from `Texture::base_level`, and the sampler word carries the
6-bit fractional `minlod`/`maxlod` clamps, nearest/linear `mipfilter` and the
5.8 signed `dadjust` LOD bias (zero encoded as 4095).  Multi-level layouts
with padded rows or custom pitch are declined because the hardware derives
successive level offsets from the base stride and dimensions.  GL rectangle
textures (`PipeTexTarget::kRect`, single-level) map to the same linear STRIDE
image state with `non_normalized_coords` in the sampler word and the `nncoords`
bit in the `smp2d` instruction, so texel-unit coordinates sample directly.
Texture destinations may be partial-masked, `kColor0` output or saturated:
the compiler applies `max`/`min` clamps before writing the output/register.
Up to two fragment sampler units are supported: each unit's sampler/image state occupies eight shared dwords (sh0..3
sampler and sh4..7 image for unit 0, sh8..15 for unit 1), loaded by the PDS
texture-state DOUTD program at `TA_STATE_PDS_TEXUNICODEBASE` /
`TA_STATE_PDS_TEXTUREDATABASE` (PPP `pres_pds_state_ptr2` and
`pds_texturestatesize`).  The PPP `usc_sharedsize` field must cover all loaded
shared dwords (value 16 for textured draws); smaller values corrupt the sampler
state when the background/load-op shader is active.  Non-textured draws keep
`usc_sharedsize`/`pds_texturestatesize` zero.

Target preservation uses the captured background/load-op program: PDS_PR_BGND
is mirrored into PDS_BGND, `ISP_BGOBJVALS` enables the background tag
(`0x300`), and the target image descriptor is patched at USC +0x550/+0x558 so
background pixels load the old target contents instead of the clear register.
Without it background pixels get `USC_CLEAR_REGISTER[0]` (`0xff214161`) rather
than preserving the target.

Fragment shaders may source `kConst` values from `st.cb[1]` inline constant
buffers: `pipe.cc` passes the CPU-mapped bytes as `usc::FragConsts` and the
compiler materializes each referenced scalar as an immediate (with source
negate/abs applied).  Constant buffers without a CPU mapping (large bound BO
uniform blocks) are still declined as unsupported sources.

Fixed-function blending and colour mask are lowered into the fragment program
rather than using the vendor PFO linker (BXE-4-32 has no fixed PBE/PPP blend
registers).  Before packing the colour, the compiler emits the repeat-4
`unpck.u8888.scale` from PIXOUT `o0` into a 4-aligned temporary group to read
the preserved destination, computes each component with scalar `mul`/`fma`
(and `min`/`max` for min/max equations), and copies the unpacked destination
for masked-off channels.  Supported blend factors are Zero, One, SrcColor,
OneMinusSrcColor, DstColor, OneMinusDstColor, SrcAlpha, OneMinusSrcAlpha,
DstAlpha, OneMinusDstAlpha, ConstColor, OneMinusConstColor, ConstAlpha,
OneMinusConstAlpha and SrcAlphaSaturate with Add, Subtract, ReverseSubtract,
Min and Max equations and separate RGB/alpha factors/equations; blend
constants are materialized as immediates.  Logic ops, dual-source factors and
additional blend slots/render targets are declined before submission.

The render context, HWRTDATA, HWRTDATA_COMMON, freelists and context-switch
state are initialized once and persist across draws; only the per-draw CCB
controls/payloads, CCB commands, target HWRTDATA_COMMON fields, PPP/VDM/PDS/USC
state and geometry buffers are rewritten.  Firmware-owned fields in HWRTDATA
(PM page-catalogue bases, stack pointers, HWRTData flags/state, cleanup
counters, freelist cursors and the `sLastFailedUFO` context state) must not be
cleared per draw.  Freelist IDs are 1..3 (0 is the "none" sentinel).

With `GPUInit` active the firmware allocates new PM page-catalogue bases into
PM bank 0 (`0x1248`/`0x1250`/`0x1260`) after each TA job, but does not copy
them into the 3D `HWRTDATA` (`0x15408`/`0x15418`/`0x15428`) or PM bank 1
(`0x1268`/`0x1270`/`0x1280`).  The second 3D job then faults through PM-TE1 at
GPU VA 0.  `sync_ta_pm_state()` copies the bank-0 PM catalogue bases into
HWRTDATA and PM bank 1 after each TA kick, which fixes repeated 3D jobs.

`GPUInit` also leaves `0xc78=0x88`, `0x708=1` and `0xfa0=0x88`, placing the
rasterizer at a half-pixel offset relative to the pipeline's pixel centres;
`raster::init()` clears those three sampling control registers.  The host
busy-polls the UFO, CCB cursors and cleanup counter rather than sleeping
between reads, and waits for the cleanup counter after each kick.  Render
target clipping is narrowed to the generated vertex bounding box (with a
small guard band) so the rasterizer only walks the affected tiles; this is
required for correct background preservation on multi-draw scenes such as
`glgears`.

BXE-4-32 (36.50.54.182) does not advertise SLC_VIVT, but the GPU SLC is not
coherent with CPU writes and stale lines persist across service loads.  A
`RGXFWIF_KCCB_CMD_SLCFLUSHINVAL` (`0x2abc0068`) is therefore issued before the
first raster job and before every raster submit; target/rgn/TPC/General/PDS/USC
PTEs use SLC bypass.  The same SLC flush/invalidate is required around TQ_3D
clears and pixel draws.

`hook_resolve` waits for the GPU to go idle and flushes the GPU range before
CPU reads; `hook_discard` flushes CPU writes before the GPU reads them.
`pipe_srv` calls `discard_host_targets()` after a software draw or clear so
the next hardware operation sees the CPU result in the alias/DRAM view.

### Hardware validation and current limits

The raster selftest in `raster.cc` validates (all on hardware):

```
[pvr-rogue] raster case=0..2 ok ...
[pvr-rogue] raster big small=ok px=0xff404080 full=ok px=0x80008000
[pvr-rogue] raster depth=ok sub=111 ...
[pvr-rogue] raster stencil=ok sub=111 ...
[pvr-rogue] raster persp=ok sub=ok grad=0xffd41515 want=0xffd51515 cnst=0xff407fbf wantc=0xff4080bf bbox=8,4-119,55
[pvr-rogue] raster persp2=ok sub=ok got=0xff1515d4 want=0xff1515d5
[pvr-rogue] raster persp2n=ok sub=ok got=0xff20409f want=0xff20409f
[pvr-rogue] raster tex=ok sub=ok bad=0
[pvr-rogue] raster noinput=ok sub=ok got=0xffbf8040 want=0xffbf8040
[pvr-rogue] raster cbuf=ok sub=ok got=0xffbf8040 want=0xffbf8040
[pvr-rogue] raster dot=ok sub=ok got=0x40404040 want=0x40404040
[pvr-rogue] raster alu=ok sub=ok got=0x40bf8080 want~0x40bf8080
[pvr-rogue] raster txp=ok sub=ok bad=0
[pvr-rogue] raster rect=ok sub=ok bad=0
[pvr-rogue] raster tex16=ok sub=ok cases=3 bad=0
[pvr-rogue] raster mtex=ok sub=ok bad=0
[pvr-rogue] raster mip lod=0..3 ok bad=0
[pvr-rogue] raster mip=ok sub=ok bad=0
[pvr-rogue] raster blend=ok cases=12 bad=0
[pvr-rogue] raster selftest=ok draws=44 fail=0
```

The texture selftest scans all 64x64 target pixels against the four 8x8
quadrants after a full-screen textured quad and requires zero mismatches; the
16-bit format selftest checks full-target quadrant colours for R5G6B5,
A4R4G4B4 and A1R5G5B5, the mipmap selftest samples a four-level 8x8 chain at
explicit LOD clamps 0..3 and checks every target pixel, the projective-texture
and rectangle-texture selftests scan every target pixel, the ALU selftest
checks `Rcp`/`Sqrt`/`Fract`/`Log2` via `exp2`/`rcp`/`floor`/`fract` lowering
within +/-2 LSB, the two-sampler selftest multiplies two textures through
units 0 and 1 with a +/-2 LSB tolerance, the no-input selftest draws a
constant-colour fragment shader, the constant-buffer selftest draws the same
colour from a `kConst` source, the dot-product selftest checks a replicated
DP4 result, and the blend selftest checks alpha-over, additive,
multiplicative 2x, subtract, reverse-subtract, min, max, constant factors,
source-alpha-saturate, colour mask only, blending with a partial mask and an
all-masked draw against a CPU reference (within +/-2 LSB); the first two
perspective lines are within +/-1 LSB of the software reference.

`gltest.elf` reports `29 passed, 0 failed`; `glsuite.elf` reports
`104 passed, 1 failed, 96 skipped` with only the pre-existing `cube_edge`
failure (an earlier run also hit `stream_replacement` and `cube_edge`;
S3TC DXT1 remains a pre-existing limit), and `glgears --verify` passes
(`verify=PASS frames=3`, 9-10 tolerance pixels per frame).  `glgears 10`
renders at ~110 ms/frame (~9.1 fps).  Counters after `glsuite`:
`pvr_rt_clears=142`, `pvr_rt_clear_fail=0`, `pvr_rt_clear_retry=0`,
`pvr_raster_retry=0`, `pvr_sys_used_kib=0`.  The expected software fallbacks
remain `unsupported_shader_op=17`, `fragment_shader_inputs=6`,
`vertex_or_primitive_setup=11`, `fragment_sampler_target_or_return_type=4`,
`fragment_code_too_large=1` and the colour-format clear cases; the remaining
`fragment_shader_inputs` draws are the point-sprite tests
(`kPointCoord`/`kFrontFace`); the remaining `unsupported_shader_op` draws are
alpha test/discard/loops requiring comparisons and control flow.

Blending and colour mask stay on hardware for the supported factors and
equations; logic ops, dual-source factors and multiple colour targets are
still declined to software.  Texture support is limited to two 2D/rectangle
float samplers per fragment shader and linear RGBA8/BGRA8 or packed 16-bit
STRIDE targets (with mipmaps for 2D); more samplers, cube map, S3TC and other
layouts are declined and covered by `gltest`/software paths.

The driver does not advertise GL/Vulkan capabilities it cannot execute:
`pipe_caps` reports level `kSm3`, `kPipeFeatHw | kPipeFeatFallback` and
conservative limits (`max_tex_size=4096`, one colour target, 16
attributes/varyings, 256 cbuf vec4s, 32 temps, sample count 1, no vertex
shader units), and unsupported states are declined before any GPU write.
Scanout remains `drv=boot-fb` and software GL/Vulkan remains the fallback.
The remaining frame time is dominated by the per-draw TA/3D job execution and
the full-screen GPU present/clear passes; further speedups need batching or a
more direct present path rather than per-frame full-target draws.
