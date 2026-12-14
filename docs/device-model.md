# Device Discovery & User-Space Driver Architecture

## Design Principle
In `krnl`, the kernel + HAL layer only **enumerates buses** and **enforces least-privilege hardware isolation**. Device matching, driver lifecycle management, and actual I/O protocol handling live in user-space services communicating over the planB namespace and `io_uring` IPC.

## 1. Bus Enumeration Layer (Kernel + HAL)
- **PCI / PCIe (`/dev/pci`):** Each HAL implements `hal::HalOps::pci_read32` / `pci_write32` with 12-bit offsets: ECAM on `riscv64` / `aarch64` (DT bus range) and on `x86_64` / `x86` (ACPI MCFG bus range); legacy `0xCF8`/`0xCFC` for offsets < 0x100 on x86; UniNorth on `ppc`; a stub on `mips64`.
- The kernel walks bus 0 and every bridge it finds, including multi-function devices. For each function it:
  - sizes all BARs, 64-bit ones included (`kern/pci.cc`);
  - reads the IRQ line, subsystem IDs, and the PCI and PCIe extended capabilities;
  - grows Resizable BARs inside their upstream bridge window.
  The device table is dynamic (`kern::Vec`). The kernel exposes a parseable text table at `/dev/pci`.
- `kDevMap` op 3 returns `abi::PciDevInfo` and maps every memory BAR into the caller's device VA window. Register BARs are uncached; prefetchable BARs can be write-combining on request. Each mapping is reported in `bar[n].{va,map_size,flags}`, so drivers pick their own BARs.
- Writing `bind <bus>:<slot>.<func> <driver>` to `/dev/pci` (requiring `kCapSuper` or `kCapServer`) enables PCI Bus Master + I/O/MEM decode in the device's Command register and records the bound driver name.
- **Platform / Non-PCI Buses (`/dev/bus`):** Exports non-PCI hardware (e.g., VirtIO-MMIO on `riscv64`/`aarch64`, console UARTs, SGI MACE/IOC3) using the same uniform discovery model.

## 2. User-Space Device Manager (`devmgr`)
- Spawned by `init` at boot with server capabilities.
- Reads `/dev/pci`, decodes each device's `vendor:device` and `class:subclass`, and matches it against a declarative driver table (exact `vendor:device` match first, then `class:subclass` fallback):
  - `1af4:1001` / `1af4:1042` (`virtio-blk`), `8086:7010` (`piix3-ide`), `8086:2922` (`ich9-ahci`), `1b36:0010` (`qemu-nvme`) → `blk-srv`
  - `1af4:1000` / `1af4:1041` (`virtio-net`), `8086:100e` (`intel-e1000`), `10ec:8139` (`rtl8139`), `106b:0021` (`apple-sungem`) → `net-srv`
  - `1234:1111` (`qemu-vga`), `1af4:1050` (`virtio-gpu`) → `fb-srv`
  - `106b:0022` (`keylargo-macio`) → `macio`
- Binds active drivers via `/dev/pci` (enabling Bus Master + BAR decode) and serves `/dev/drivers` for live inspection of every discovered device, its matched driver, and binding status (`bound`, `available`, `unmatched`).

### Boot devices and isolated driver tests

On PCI systems, `net-srv` and `blk-srv` bind the e1000 NIC and AHCI controller they successfully probe. Each binding names the PCI address, service and owner PID. The AHCI backend has one command engine per process, so the block service stops probing AHCI controllers after its first successful attach. Other storage backends can still provide a second disk.

`devmgr` selects an unbound PCI function for `autospawn`. The isolated driver runs with `kCapServer` and obtains access to that function through its PID binding. When the owner exits, the kernel clears both the PID and the driver name. On a machine with only the boot controller, `pcitest` leaves it running and skips the corresponding standalone probe.

Run `bash scripts/test.sh --intel-pci` from the repository root to exercise e1000, Bochs VBE with VirtIO input, ICH9 AHCI and four-core Q35. Set `OVMF` to the x86_64 firmware image when it is installed outside the default QEMU directory. The isolated NIC has a different MAC address from the boot NIC. The isolated AHCI controller uses a copy of the disk image. This lets each driver program its own hardware queues while the boot services continue to serve clients.

## 3. Planned Next Step: Scoped Per-Device Hardware Capabilities
To move device register I/O completely out of the HAL into standalone user-space PCI drivers (`virtio-blk-drv`, `virtio-net-drv`, `e1000-drv`, `fb-drv`):
1. `kMapMmio` — map only a bound device's BAR physical range (uncached/device memory) into the driver's address space.
2. `kAllocDma` — allocate contiguous physical pages returning `(va, pa)` for descriptor rings / virtqueues.
3. `kIrqBind` / `kIrqAck` — forward the device's IRQ line as a pollable fd (`kPoll`).
4. Dynamic driver spawning by `devmgr` from `/boot` or `/ext2/sbin` with only that device's scoped handle.
