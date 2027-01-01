# VisionFive 2 (StarFive JH7110) Port

Copyright (C) 2026 René Rebe <rene@exactco.de>
SPDX-License-Identifier: GPL-2.0-only

The first board port beyond QEMU `virt`. It brings up the microkernel, user space, SMP and
the real-time scheduler on the 4× SiFive U74 cores, with Ethernet, microSD/FAT, USB/PCIe,
HDMI display and SSH/SCP access.

## Shared HAL

All RISC-V boards use `hal/riscv64/common/`: boot entry, traps, linker script, page tables,
SBI, PLIC, UART and PCIe ECAM. `platform.h` reads the board from the device tree: RAM, timer
frequency, the UART with `reg-shift` and `reg-io-width`, and the PLIC with the supervisor
context of the boot hart from `interrupts-extended`. A board adds

- `hal/riscv64/<board>/board.cc`: name, values for a missing device tree, board-only devices
  and hooks (VisionFive 2: HDMI reconfigure/splash, PCIe ECAM/quirks, GMAC and microSD
  platform addresses, watchdog reset), and its `KRNL_BASE` in the `Makefile`.

## Hardware

| | |
|---|---|
| CPU | 4× SiFive U74 (RV64GC, Sv39, `Zba`/`Zbb`) on harts 1..4; S7 hart 0 is `status = "disabled"` and runs OpenSBI in M-mode |
| RAM | 2/4/8 GiB from `0x40000000` (from the device tree) |
| Console | UART0 at `0x10000000`, Synopsys DW-APB UART (`snps,dw-apb-uart`, `reg-shift = 2`, `reg-io-width = 4`), IRQ 32, 115200 8N1 |
| Interrupts | PLIC at `0x0c000000`, `sifive,plic-1.0.0`, 136 sources. `interrupts-extended` has cpu0 M at context 0, then M/S pairs for harts 1..4; the U74 S-mode context is `2 * hw_hart` |
| Timer | `/cpus/timebase-frequency = <4000000>` (250 ns) |
| Display | DC8200/HDMI TX initialized by U-Boot; kernel reconfigures it to native 1280×1024@60 (108 MHz pixel clock) and draws the `assets/LogoRopa.png` boot splash (`hal/riscv64/visionfive2/boot_logo.S`) |
| GPU | PowerVR BXE-4-32 (Rogue) at `0x18000000` (1 MiB), IRQ 82, BVNC 36.50.54.182; opt-in behind the `vf2.gpu=1` / `vf2.gpu` kernel command line (and `gpu-srv`), with firmware boot running GPUInit, TQ_3D clears, hardware raster colour/depth clears and scanout present, linear RGBA8/BGRA8 programmable rasterization, FBO texture targets, hardware scissor/clipping, negated/absolute shader operands, depth/stencil test/write/clear, 2D RGBA8/BGRA8 and packed 16-bit texture sampling (up to two sampler units), fixed-function blending/colour mask and perspective-correct multi-varying/constant fragment shaders in a raster tier; scanout and unsupported GL/Vulkan state still stay on boot-fb and the software fallback, and no unsupported GL/Vulkan caps are advertised; see `docs/pvr-rogue.md` |
| Storage | microSD on SDIO1 (`0x16020000`, IRQ 75) with the DesignWare MSHC block driver in `blk/drivers/starfive-mmc`; GPT partitions appear as `/dev/blk0p*`, and partition 3 (the FAT boot volume) is auto-mounted at `/fat` rw |
| Ethernet | GMAC0 at `0x16030000`, IRQ 7, external YT8531 PHY (RGMII, vendor tuning and PCB-rev-B TX clock mux), DHCP via `net-srv` |
| USB/PCIe | pcie0 ECAM at `0x9_40000000` (pcie1 unused); U-Boot `pci enum` brings up the VL805 xHCI controller before `go` |
| Reboot | `/dev/power` `reboot` resets via the JH7110 watchdog; `poweroff` uses SBI SRST shutdown (AXP15060 PMIC) |
| Not supported yet | eMMC, PWM, RTC (the clock-free `/dev/rtc` stays at the default epoch), GPU scanout/DRI and full GL/Vulkan acceleration (the opt-in Rogue raster tier handles linear programmable draws, depth/stencil and clears, FBO texture targets, 2D RGBA8/BGRA8 and packed 16-bit texture sampling with up to two samplers, fixed-function blending/colour mask, hardware scissor/clipping and negated/absolute operands; >2 samplers, logic/dual-source blending and non-linear texture formats still fall back to software on boot-fb; `glgears` runs at ~9 fps in the raster tier, with the remaining cost in per-draw TA/3D job execution and full-screen clear/present draws) |

## Building

```sh
make ARCH=riscv64 PLATFORM=visionfive2 INTERACTIVE=1 all
```

Outputs:

- `build/riscv64-visionfive2/krnl.elf` — linked at `0x48000000`
- `build/riscv64-visionfive2/krnl.bin` — flat kernel image
- `build/riscv64-visionfive2/visionfive2.dtb` — board device tree, built with `dtc` from the
  vendored mainline JH7110 sources in `hal/riscv64/visionfive2/dts/`, so the build needs no
  Linux tree. The memory node says 8 GiB; U-Boot is expected to enter the real size. Compare
  `usable_kib` in the boot log on 2 and 4 GiB boards, and adjust `visionfive2.dts` if it is wrong
- `build/riscv64-visionfive2/vf2go.bin` — small U-Boot `go` trampoline at `0x47000000` that
  keeps the DC8200/HDMI scanout alive, sets `a0`/`a1` and jumps to the kernel
- `build/riscv64-visionfive2/vf2.itb` — U-Boot FIT image with kernel (`load`/`entry`
  `0x48000000`) and FDT (`load` `0x46000000`), built by `scripts/mkfit.py` from
  `scripts/vf2.its.in` with `dtc`

The splash bitmap is generated from `assets/LogoRopa.png` by `scripts/mk_boot_logo.py` and
linked into the kernel as `boot_logo.o`.

`make ... run` refuses to launch QEMU for this platform and prints the image path.
The QEMU `virt` target (`PLATFORM=qemu-virt`, the default) is unchanged.

## Booting

The card uses a GPT layout: p1 `spl`, p2 `uboot`, p3 FAT (`BOOT`) holding `krnl.bin`,
`visionfive2.dtb`, `vf2go.bin` and `vf2_uEnv.txt`. Stock U-Boot reads `vf2_uEnv.txt` from
partition 3 and runs:

```
boot2=pci enum; fatload ${bootdev} ${devnum}:${bootpart} 0x48000000 krnl.bin; \
      fatload ${bootdev} ${devnum}:${bootpart} 0x46000000 visionfive2.dtb; \
      fatload ${bootdev} ${devnum}:${bootpart} 0x47000000 vf2go.bin; go 0x47000000
```

The kernel is entered in S-mode with `a0` = boot hart id and `a1` = FDT address. OpenSBI
stays resident in low DRAM; the HAL reserves everything from `0x40000000` through the
aligned kernel end plus the DTB and `/reserved-memory` nodes, so only the remaining RAM
reaches the page allocator.

`scripts/mk_vf2_sd.sh DEVICE [BUILD_DIR] [FIRMWARE_DIR]` recreates the whole GPT SD card
(downloading the StarFive SPL/U-Boot payloads if needed) and copies `krnl.bin`,
`visionfive2.dtb`, `vf2go.bin`, `vf2_uEnv.txt` and `vf2.itb` to the FAT partition.
Downloaded payloads must have the SHA-256 digests of the v6.0.0 release; files that are there already are taken as they are.

## What the HAL/board does

- Reads the platform and the CPUs from the device tree, and the kernel command line from
  `/chosen/bootargs`, which U-Boot sets from its `bootargs` variable.
- Reserves the RAM up to the end of the kernel image, the device tree, its memory reservation
  block and all ranges of `/reserved-memory`.
- Maps `[0, 0x40000000)` and a PCIe ECAM slot above the first GiB as supervisor MMIO in the
  identity map, maps DRAM from `0x40000000` with 2 MiB pages, and maps all RAM into the kernel
  direct map (Sv48 if supported, Sv39 otherwise; the U74 uses Sv39).  The JH7110 uncached
  DRAM alias (`pa + 0x4_00000000`) is mapped alongside it so `kMapWc` pages (framebuffer and
  Rogue system BOs) can use the uncached view without L2 cache flushes.
- Reconfigures the DC8200 pixel clock/PLL and HDMI timing to 1280×1024@60, flushes the SiFive
  L2 cache lines covering the framebuffer and paints the boot logo.
- Enables the PLIC IRQs and delegates device MMIO through `/dev/bus`/`kDevMap`.
- Registers GMAC0 and SDIO1 as platform devices in `BootInfo` so `net-srv`/`blk-srv` can map
  their MMIO windows without PCI.
- Implements the VF2 board reset hook by enabling the JH7110 watchdog clocks and triggering
  its reset output; SBI cold reboot on this firmware set both PMIC power-off and reset bits
  and powered the board off instead.
- Enables `scounteren.TM` on all harts so user mode can read `rdtime`.

The microSD driver (`blk/drivers/starfive-mmc/driver.cc`) resets the DesignWare MSHC
controller, enumerates the SD card at 400 kHz (CMD0/CMD8/ACMD41/CMD2/CMD3/CMD7/CMD16/ACMD6),
uses the 4-bit bus at 25 MHz and transfers blocks through the controller FIFO (no DMA).
`fat-srv` mounts `/fat` read-write; `sync` flushes the FAT and block caches to the card.

## Networking, SSH and SCP

`net-srv` configures the GMAC0 interface by DHCP; the board obtains e.g. `192.168.10.210`
on a local `192.168.10.0/24` LAN. `sshd` is started by `init` as a boot module and listens on
TCP port 22, or that of `sshd.port=`, with the password `test` unless there is another ([remote-login.md](remote-login.md)).
Example with `sshd.port=2222`:

```sh
ssh -p 2222 -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
    root@192.168.10.210 'echo hi'
```

`sshd` runs `sftp-server` from the root file system for the SFTP subsystem (version 3), which `sftp`
and the `scp` of OpenSSH 9+ use. The legacy protocol (`scp -O`) needs `scp` there instead:

```sh
scp -q -P 2222 -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
    -o PreferredAuthentications=none build/riscv64-visionfive2/krnl.bin \
    root@192.168.10.210:/fat/krnl.new
```

Update the kernel/DTB/trampoline over the network without moving the SD card:

```sh
# upload to a temporary name on the FAT boot partition
scp -P 2222 ... build/riscv64-visionfive2/krnl.bin root@<board>:/fat/krnl.new
# optionally verify by downloading it back and comparing hashes
scp -P 2222 ... root@<board>:/fat/krnl.new /tmp/krnl.check
# swap into place and flush the FAT + block caches, then reboot
ssh -p 2222 ... root@<board> 'mv /fat/krnl.new /fat/krnl.bin'
ssh -p 2222 ... root@<board> 'sync'
ssh -p 2222 ... root@<board> 'reboot'
```

The same pattern works for `visionfive2.dtb` and `vf2go.bin` (keep a working copy until the
new files are verified). `/fat` is FAT32 and case-insensitive; U-Boot loads `krnl.bin`.

## Testing without hardware

- `hal/riscv64/test/run.sh` checks on the host what `platform.h` reads from the device trees
  of this board, QEMU and Milk-V Duo S.
- `scripts/test.sh riscv64` runs the full QEMU `virt` check (only `board.cc`, the link
  address and the UART configuration differ).
- `bench_rt` is embedded in `/boot` (and `/ext2/bin`) to measure the RT loop as soon as the
  board boots.

## Real-time support

See `docs/scheduling.md`. In short: `kSetSched` (opcode 62) sets FIFO real-time priority
1..8 on a task (uid 0 or `kCapSuper`), `kSetAffinity` pins it to a CPU, and `kSleepAbs`
(opcode 63) blocks to an absolute deadline in raw timer ticks (read with `rdtime`, which
is 4 MHz = 250 ns on this board). `/dev/time` reports `freq_hz` and `now` for conversion.
