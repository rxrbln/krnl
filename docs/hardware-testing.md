# Building, QEMU and Real-Hardware Testing

Copyright (C) 2026 René Rebe <rene@exactco.de>

How to build krnl, run it in QEMU, and put a build on the lab test machine with its serial
console and remote reset.

## 1. Building

- **Toolchain:** `clang++`, `clang` (assembler) and `ld.lld` for every target; the `rivr`
  submodule builds its own compiler (`git submodule update --init rivr`).
- **Command:** `make ARCH=<arch> all`. `all` is the default goal; `ARCH` defaults to `riscv64`.
  Architectures: `x86_64`, `x86`, `aarch64`, `riscv64`, `mips64`, `ppc64`, `ppc`, `sparc64`.
  `ppc` currently stops on `-Watomic-alignment` in `kern/main.cc` and `sparc64` on an undefined
  `__multi3`; both fail the same way on `main`.
- **Variables:**
  - `INTERACTIVE=1`: boot to the shell instead of running the built-in self-tests and powering off.
    Use it for every hardware build.
  - `GUI=1`: graphical session (`run-gui`).
  - `DISK_IMG=<file>`: disk image to build and boot.
  - On the AArch64 and RISC-V QEMU virt targets, `VIRT_CPUS` and `VIRT_RAM` default to
    `2` and `128M`. Run `make ARCH=riscv64 VIRT_CPUS=3 VIRT_RAM=256M run` to exercise
    an odd CPU count and a device tree above the first 128 MiB of RAM.
  - AArch64 QEMU virt uses GICv2 and starts at EL1 by default. Run
    `make ARCH=aarch64 VIRT_EL2=on run` to start at EL2. The boot CPU and secondary
    CPUs switch to EL1 before enabling the kernel MMU. The device tree selects the
    PSCI call method for CPU startup and poweroff.
- **Outputs:**
  - `build/<arch>-<platform>/`: kernel images, e.g. `build/x86-pc-bios/krnl.elf` (Multiboot),
    `krnl.bzImage`, `build/x86_64-efi/krnl64.elf` and `esp/EFI/BOOT/BOOTX64.EFI`.
  - `build/<arch>/user/*.elf`: servers, drivers and programs; most are also built into the kernel
    image as boot modules (`ls /boot` on the target).
  - `build/<arch>/disk.img`: ext2 disk image.
- **Rebuild check:** after a change, confirm the object was rebuilt (timestamps, or `strings` on
  the ELF for a new message) before trusting a test result.

### Worktrees

Work on a topic in its own git worktree, not in the primary checkout, which other sessions may be
using:

```
git worktree add -b <topic> ../krnl-<topic> main
cd ../krnl-<topic> && git submodule update --init rivr
```

Verify there, merge to `main`, then `git worktree remove ../krnl-<topic>`.

## 2. QEMU

| Target | What it does |
|---|---|
| `make ARCH=<a> run` | Headless boot with the self-tests (or the shell with `INTERACTIVE=1`) |
| `make ARCH=<a> run-sh` | Same as `run` with `INTERACTIVE=1` |
| `make ARCH=x86_64 run-gui` | Graphical boot, serial on stdio |
| `make ARCH=x86_64 run-kvm` | KVM with `-cpu host` |
| `make ARCH=<a> gdb` | Paused QEMU with a GDB stub on tcp::1234 |
| `make test` | All QEMU and GXemul targets through `scripts/test.sh` |
| `make ARCH=<a> test-rivr` | rivr tool tests on a snapshot disk |
| `make ARCH=x86_64 run-pxe` | UEFI PXE boot from `build/pxe` |

Self-test results print as `[sh] <name> OK` or `FAIL`. Several tests also fail on `main`; compare
against a `main` build before attributing a failure to a change.

The host-side unit tests (GPU compiler, NVIDIA and Intel display simulators, I2C, CPU temperature)
live untracked in the primary checkout's `tmp/`; `tmp/run_tests.sh` runs the GPU set.

## 3. The test machine

| | |
|---|---|
| Board | AMD K8 with NVIDIA nForce3 and ULi M1695 PCIe; krnl reports 1 CPU and 248 MiB usable |
| Devices | GeForce 8400 GS (G86, `10de:0422`) at `03:00.0`, RTL8111 at `02:00.0`, JMicron AHCI at `01:00.0` |
| Firmware | Legacy BIOS; boots krnl 32-bit (`ARCH=x86`, pc-bios) |
| Boot | PXE netboot of `TWO/krnl.elf` (Multiboot) from the server tree below |
| Console | COM1 on the host's `/dev/ttyUSB0`, 115200 8N1 |
| Reset/power | NanoKVM ATX control, `~/nanokvm.sh` |

### Deploying

The server exports `/srv/nfsroot/krnl`, mounted on the development host at `/mnt`. Builds for this
machine go to `/mnt/TWO`:

```
make -j16 ARCH=x86 INTERACTIVE=1 all
make ARCH=x86 INTERACTIVE=1 NFS_DIR=/mnt/TWO deploy-nfs
cmp /mnt/TWO/x86/krnl.elf build/x86-pc-bios/krnl.elf
```

`deploy-nfs` copies the kernel images to `/mnt/TWO/<arch>/` and the programs to
`/mnt/TWO/<arch>/bin/`. The boot loader reads `TWO/krnl.elf`, a link to `x86/krnl.elf`. The
`x86_64` images and the `TWO/BOOTX64.EFI` link are deployed the same way, but this machine does not
boot them.

### Console and reset

- `scripts/hw-serial.sh <seconds> <command>` types one shell command (or several, separated by
  newlines) in one burst and prints the reply. `HW_PACE=<ms>` spaces the characters instead.
- `~/nanokvm.sh status|reset|power|power-off [s]` drives the ATX reset and power buttons.
- `scripts/hw-cycle.sh <tag> [command...]` resets the machine, waits for the `krnl$` prompt and runs
  the commands. The boot and command logs go to `tmp/hw/boot-<tag>.log` and `run-<tag>.log`.
  A cold boot with PXE takes about 30-40 s.

Example, GPU bring-up after a deploy:

```
WAIT=45 scripts/hw-cycle.sh gpu "svc start gpu-srv" "cat /dev/fb0/ctl" fbtest
```

Drivers report bring-up progress and failures on the console (`[nv-tesla] ...`). `devmgr` and
`gpu-srv` are not started at boot: use `svc start devmgr` and `svc start gpu-srv`.

### Remote login

`rshd` gives a full shell over telnet when the kernel command line carries `rshd.password=`
(`docs/remote-login.md`). This machine's PXE entry passes no command line, so the serial console is
the access path until that entry is changed.

## 4. Console limitations

- The serial console takes pasted input at the full 115200 baud (tested with 15 lines of 100
  characters in one burst). `cons-srv` drains the UART on its interrupt (FIFO trigger 8 bytes) and
  while it transmits.
- Text files and reports are read to their end: the shell's `cat`, `dmesg` and `lspci` loop over the
  read offset, which the kernel and the servers honour.
