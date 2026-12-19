# PowerVR Rogue / BXE on VisionFive 2

Copyright (C) 2026 René Rebe <rene@exactco.de>
SPDX-License-Identifier: GPL-2.0-only

This page collects the JH7110 GPU facts and describes the opt-in Phase 0
identification probe and Phase 1 MIPS firmware boot bring-up. The driver still
does not expose scanout, 2D/3D acceleration, MMU, rings or IRQ handling. The
DC8200 boot framebuffer and the software GL/Vulkan pipe remain the active
display and rendering path.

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
4. Flushes all DMA blocks through `kAdvise(kAdvCacheFlush)` and runs the vendor
   MIPS start sequence: `SYS_BUS_SECURE=0`, soft-reset assert/release, SLC
   `PVR_HASH1` + bypass burst combiner, `MIPS_WRAPPER_CONFIG` for the register
   bank and microMIPS boot, boot/data/code remaps plus the BRN 63553 remap5,
   GARTEN idle metadata, MIPS debug config, AXI-ACE Lite config, then release
   `SOFT_RESET` and wait.
5. Polls `SYSINIT.bFirmwareStarted` (cleaning/invalidating the cache line on each
   sample), waits briefly for the compatibility block, and records/logs the
   firmware processor version, DDK version/build, hardware and firmware BVNCs,
   power/connection states and fault-stage registers. On timeout it logs the
   bootloader stage, boot error state, MIPS state and wrapper error registers.

Hardware validation with the temporary `vf2.gpu=1` DTB and the hot-reloaded
`gpu-srv`:

```
[pvr-rogue] pbvnc lo=0x003600b6 hi=0x00240032 bvnc=0x00240032003600b6 expected=0x00240032003600b6
[pvr-rogue] detected BXE-4-32
[pvr-rogue] fw /fat/rgx.fw.36.50.54.182 version=1.19 build=6345021 bvnc=0x00240032003600b6 code=0x0001a000 data=0x00005000 data_off=0x00032000
[pvr-rogue] shader /fat/rgx.sh.36.50.54.182 version=0x00010113 bytes=383136
[pvr-rogue] boot: starting MIPS fw code_pa=0x000000004a258000 data_pa=0x000000004a25c000 pt_pa=0x000000004a2b0000
[pvr-rogue] firmware boot ok ts=01104ce5 comp=1 fwproc=0x00000001 ddk=0x00010013 build=6345021 hw_bvnc=0x00240032003600b6 fw_bvnc=0x00240032003600b6 pow=1 fw_state=2 os_state=0 irq=82
```

`/dev/fb0/ctl` reports `drv=boot-fb info=pvr-rogue-fw-booted pvr_boot=booted
pvr_fw_major=1 pvr_fw_minor=19 pvr_fw_build=6345021 pvr_fw_started=1
pvr_comp_updated=1 pvr_fw_bvnc_hi=0x00240032 pvr_fw_bvnc_lo=0x003600b6
pvr_shader_ok=1` alongside the probe fields; the scanout remains `boot-fb` and
no acceleration hooks are exposed. With the normal command line the probe does
not run and `/dev/fb0/ctl` stays on `drv=boot-fb` with no `pvr_*` fields.

Host checks run on the build host:

```sh
sh gpu/drivers/pvr-rogue/test/probe_test.sh
sh gpu/drivers/pvr-rogue/test/fw_test.sh
```

`sh scripts/test.sh riscv64` and the VisionFive 2 build also pass.

## Source references

- `hal/riscv64/visionfive2/board.cc` — `vf2_gpu_probe()`, `vf2_devices()` and the
  `vf2.gpu` command-line gate.
- `gpu/drivers/pvr-rogue/regs.h`, `fw_defs.h`, `fw_image.h`, `boot.h`, `boot.cc`,
  `driver.cc`, `gpu/drivers/probe.cc` — Phase 0 probe and Phase 1 firmware boot.
- `include/abi/platform.h` — `kPlatformPvrRogue = 13`, `PlatformDevInfo` and
  `kDevMapPlatform`.
- StarFive DDK 1.19 reference under the StarFive kernel tree's
  `drivers/gpu/drm/img/img-rogue/`:
  `services/server/devices/rogue/{rgxstartstop.c,rgxpower.c,rgxinit.c,rgxsrvinit.c}`,
  `services/server/devices/{rgxfwimageutils.c,rgxshader.c}` and
  `include/{rgx_mips.h,rogue/rgx_fwif_km.h}`.
- Linux mainline `drivers/gpu/drm/imagination/` (PowerVR Rogue DRM driver:
  BVNC tables, firmware loading, MMU and job submission) and Mesa
  `src/imagination/` (PowerVR Vulkan driver and UAPI usage).
- StarFive JH7110 datasheet/TRM (memory map, SYSCRG, PMU and PLIC).

## Next phases

| Phase | Scope |
|---|---|
| 0 | Opt-in power/clock/reset bring-up in the platform layer and read-only BVNC identification probe (done) |
| 1 | MIPS firmware image parsing/loading, page table and boot handshake; fault register logging; IRQ 82 claim/clear and runtime handshake are next |
| 2 | GPU MMU/page tables, DMA memory management through `gpu-srv`, command buffers and job submission |
| 3 | Hardware 2D/3D pipe hooks (render targets, shader/fragment and vertex stages, textures), fence/completion and recovery |
| 4 | Scanout/display integration and KMS/DRM capability exposure; GL/Vulkan validation and performance/power management |

Until those phases land, keep `vf2.gpu` off for normal boots and treat the
firmware boot log/status as a bring-up aid.
