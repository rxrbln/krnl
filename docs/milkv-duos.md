# Milk-V Duo S (Sophgo SG2000) Port

`hal/riscv64/milkv-duos/board.cc` is the board entry for the Milk-V Duo S (Sophgo SG2000 /
XuanTie C906) on the shared RISC-V HAL in `hal/riscv64/common/`. It brings up the
microkernel, user space and the real-time scheduler on the single RV64GC hart.

## Hardware

| | |
|---|---|
| CPU | 1× XuanTie C906 (RV64IMAFDC, Sv39) at hart 0; board vendor U-Boot/OpenSBI loads the kernel in S-mode |
| RAM | 512 MiB at `0x80000000` (from `/memory@80000000`) |
| Console | UART0 at `0x04140000`, Synopsys DW-APB UART (`reg-shift = 2`, `reg-io-width = 4`), PLIC IRQ 44, 115200 8N1 |
| Interrupts | SG2000/C900 PLIC at `0x70000000`, 101 sources; hart 0 M context 0, S context 1 |
| Timer | `/cpus/timebase-frequency = <25000000>` (40 ns); SBI timer for scheduling |
| Not supported yet | SD/eMMC, GMAC0 Ethernet (DWMAC 3.70a + internal EPHY), USB, I2C, GPIO/PWM, RTC, WiFi |

## Building

```sh
make ARCH=riscv64 PLATFORM=milkv-duos INTERACTIVE=1 all
```

Outputs:

- `build/riscv64-milkv-duos/krnl.elf` — linked at `0x80200000`
- `build/riscv64-milkv-duos/krnl.bin` — flat kernel image
- `build/riscv64-milkv-duos/sg2000-milkv-duo-s.dtb` — board device tree, built with `dtc`
  from the vendored mainline Linux `arch/riscv/boot/dts/sophgo/` sources in
  `hal/riscv64/milkv-duos/dts/`
- `build/riscv64-milkv-duos/milkv-duos.itb` — U-Boot FIT image with kernel
  (`load`/`entry` `0x80200000`) and FDT, built by `scripts/mkfit.py` from
  `scripts/milkv-duos.its.in`. Its config node is named
  `config-cv1813h_milkv_duos_sd`, matching the stock Duo S U-Boot `sdboot` command.

`make ... run` refuses to launch QEMU and prints the image path.

## Booting

Milk-V Duo S needs the stock board boot chain on the microSD card (`fip.bin` with
FSBL + OpenSBI + U-Boot on the boot FAT partition). The kernel image is linked at
`0x80200000`, the standard Sophgo Linux load address, with OpenSBI resident at
`0x80000000`.

1. The stock Milk-V Duo S boot FAT partition holds `fip.bin` (FSBL/OpenSBI/U-Boot)
   and `boot.sd`. Copy `build/riscv64-milkv-duos/milkv-duos.itb` over `boot.sd`
   (same filename) on the boot FAT partition; the FIT configuration is named
   `config-cv1813h_milkv_duos_sd`, which the stock U-Boot's automatic
   `bootm ${uImage_addr}#config-cv1813h_milkv_duos_sd` expects.
2. Power on with the microSD card inserted; the stock U-Boot runs `sdboot`:

```
mmc dev 0 && fatload mmc 0 ${uImage_addr} boot.sd
bootm ${uImage_addr}#config-cv1813h_milkv_duos_sd
```

The board's U-Boot numbers the microSD card as `mmc 0` on a standard Duo S image;
`mmc list` shows which device number it has. `bootm` loads the kernel to
`0x80200000` and passes the FIT FDT address, then enters the kernel in S-mode with
`a0` = boot hart id and `a1` = FDT address.

## What the HAL/board does

- The shared parser reads the device tree with `include/hal/fdt.h`: memory ranges,
  `timebase-frequency`, the first enabled DW-APB UART (`uart0`, debug console), the
  SG2000/C900 PLIC (`sophgo,sg2000-plic`/`thead,c900-plic`) base, source count
  (`riscv,ndev`) and registers, and derives the supervisor context (1) from
  `interrupts-extended`.
- `milkv-duos/board.cc` supplies the board defaults (512 MiB at `0x80000000`, UART0,
  PLIC, 25 MHz timer) and sets the `mae_pt_bits` and `sv39_only` board flags.
- The shared HAL identity-maps everything below RAM (`[0, 0x80000000)`, covering UARTs,
  PLIC and CLINT) as supervisor MMIO, maps the 512 MiB DDR at `0x80000000` with 2 MiB
  pages, and builds the Sv39 direct map (the C906 has no Sv48).
- When `sxstatus.MAEE` is on, it sets the T-Head MAE PTE memory-type bits: cacheable PMA
  (`01110`) for RAM and strongly-ordered IO (`10010`) for MMIO. Without them C906
  atomics (`amoswap.w`) fault, and PTE-to-physical conversion masks PPN bits `[53:10]`.
- Drives the DW-APB UART with 32-bit stride-4 accesses and advertises
  `kConsoleDwApbMmio` to `cons-srv`.
- Routes PLIC interrupts through the hart-0 S-mode context (context 1).
- Enables `scounteren.TM` for user-mode `rdtime`.
- Leaves networking to a future SG2000 DWMAC 3.70a driver (`net_mmio_phys = 0`).

## Verification

The port boots on a Milk-V Duo S from the stock v1.1.4 boot chain (OpenSBI 0.9 +
U-Boot 2021.10 `sdboot`) to the interactive `krnl$` shell over UART0, with the user-space
init, console, `blk-srv`/`ext2-srv` fallback, `hello`, `sh`, `rshd` and `sshd` running.

## Testing without hardware

- Host device-tree check: `hal/riscv64/test/run.sh` also parses
  `build/riscv64-milkv-duos/sg2000-milkv-duo-s.dtb`; expected memory
  `0x80000000`/512 MiB, timebase 25000000, UART0 `0x04140000` IRQ 44, PLIC
  `0x70000000` ndev 101, supervisor context 1, 1 CPU (hart 0).
- `scripts/test.sh riscv64` still covers the shared kernel and user space on QEMU
  `virt`.

## Real-time support

The RT class (`kSetSched`, `kSleepAbs`) is shared with the other RISC-V targets;
the C906 timebase runs at 25 MHz (40 ns ticks). See `docs/scheduling.md`.
