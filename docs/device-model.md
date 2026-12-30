# Device Discovery & User-Space Driver Architecture

## Design Principle
In `krnl`, the kernel + HAL layer only **enumerates buses** and **enforces least-privilege hardware isolation**. Device matching, driver lifecycle management, and actual I/O protocol handling live in user-space services communicating over the planB namespace and `io_uring` IPC.

## 1. Bus Enumeration Layer (Kernel + HAL)
- **PCI / PCIe (`/dev/pci`):** Each HAL implements `hal::HalOps::pci_read32` / `pci_write32` with 12-bit offsets: ECAM on `riscv64` / `aarch64` (DT bus range) and on `x86_64` / `x86` (ACPI MCFG bus range); legacy `0xCF8`/`0xCFC` for offsets < 0x100 on x86; UniNorth on `ppc`; a stub on `mips64`.
- The kernel walks bus 0 and every bridge it finds, including multi-function devices. For each function it:
  - sizes all BARs, 64-bit ones included (`kern/pci.cc`);
  - reads the IRQ line, subsystem IDs, and the PCI and PCIe extended capabilities;
  - grows Resizable BARs inside their upstream bridge window.
  The device table is dynamic (`kern::Vec`). The kernel exposes a parseable text table at `/dev/pci`. A function that no longer responds, switched off by the firmware or unplugged, stays in it with `enabled=0` in place of its resources and driver; all others have `enabled=1`.
- `kDevMap` op 3 returns `abi::PciDevInfo` and maps every memory BAR into the caller's device VA window. Register BARs are uncached; prefetchable BARs can be write-combining on request. Each mapping is reported in `bar[n].{va,map_size,flags}`, so drivers pick their own BARs.
- Port I/O of op 3. A driver with `kCapConsole`, `kCapBlk`, `kCapNet` or `kCapSuper` gets all ports except the PIC, PIT, CMOS and PCI configuration ports, as with op 5. Any other driver gets only the ports of the I/O BARs of the functions bound to it (`bind ... <pid>`):
  - On x86 the HAL keeps an 8 KiB I/O bitmap per address space (`aspace_io_allow`, `hal/common/x86_iomap.h`). Every CPU's TSS holds a second bitmap for it, beside the one for full grants. A CPU copies only the byte span with grants, and only when it switches to another address space or to a newer state.
  - A BAR that reaches the legacy VGA ports 0x3B0-0x3DF or the bochs VBE ports 0x1CE-0x1CF is never granted this way. Only the console card decodes them, and its gpu-srv has `kCapConsole`.
  - `unbind`, a `bind` to another process and the end of the process take the ports away at once, also on CPUs that run the driver at that moment. The bitmap belongs to the address space, so `exec` and `fork` start without ports. After `exec` a driver gets them back with op 3, because the binding stays.
  - Without port instructions, an I/O BAR is a page of the I/O window. Op 3 maps it to such a driver only if the page holds no legacy display ports and no I/O BAR of a function bound to another process.
  - Bound SMBus functions (0C:05), other bridges (06:80) and CardBus bridges (06:07) also get the ports they decode outside BARs. The kernel reads them once per binding (`pci_side_spans` in `kern/bus.cc`):
    - the PIIX4 SMBus base at config 0x90, 16 ports, also on ATI SB600/SB700 and ServerWorks; the SB700 auxiliary host at 0x58;
    - on SB800 and later FCH (1002:4385 from revision 0x40, 1022/1d94:780b/790b): the SMBus bases from the PM registers (0x20 ports each) and, on a KERNCZ (790b) with an active IMC (bit 7 of config 0x40 in 00:14.3), the IMC mailbox 0x3E/0x3F. The IMC firmware uses the SMBus itself for fan and temperature control; like Linux i2c-piix4, the driver asks it through the mailbox to stay off the bus during block transfers, which take long enough to collide with it. Older chips have no IMC mailbox;
    - the two I/O windows of a CardBus bridge (base and limit at 0x2C-0x38).
    Such a span is not granted if it lies below 0x100 (except for the IMC), reaches the legacy display ports, or overlaps the I/O BAR of a function bound to another process. Without `kCapSuper`, op 10 refuses writes to 0x58 and 0x90 of these functions, so a driver cannot move its SMBus base onto other ports. Functions with an I/O BAR (Intel ICH SMBus, BAR 4) get no side ports.
  - The PM index 0xCD6/0xCD7 of SB800/FCH stays with the kernel, since it reaches every power management register. The driver of the SMBus function uses `kDevMapSmbusPm` (op 26): a masked byte write, or a read with mask 0, of one PM register. It may read the registers with the SMBus base and enable (0x00/0x01 on newer FCH, else 0x2C/0x2D and on ATI SB800 the auxiliary host at 0x28/0x29) and the port select register, and write only the port select bits (0x2C or 0x2E bits 2:1, chosen by 0x2F bit 0 on ATI SB800; 0x2E on early Hudson-2; 0x02 bits 4:3 on later FCH). So the SMBus base the kernel granted stays where it is. Other registers need `kCapSuper`. With register `kSmbusPmQuery` (0x100) the owner of any SMBus host learns whether a KERNCZ IMC runs (`kSmbusPmImcActive`) and whether its mailbox is open to it (`kSmbusPmImcMailbox`); the piix4 driver notifies the IMC around block transfers when it has the mailbox, does no block transfers when an IMC runs without it, and needs no config rights on 00:14.3. The op looks devices up by bus, slot and function in the one PCI segment, like the other `kDevMap` ops; multi-segment PCI adds a segment check. The rules are in `include/hw/amd_fch_pm.h`, with the Linux i2c-piix4 lines they follow; the host test `fch_pm` checks them. On AMD FCH 1022:790b, the exact PCI match lets devmgr enable the controller when PCI decoding starts off. On newer AMD FCH parts the query also reports whether the auxiliary I/O window was granted (`kSmbusPmAuxGranted`). The driver exposes port 1 at base + 0x20 only when ACPI reports SMB0001 and the namespace has no `\_SB.ASFC` owner. It leaves peripheral probes on this port to the caller. The Renoir hardware test exposed ports 0 and 2 at 0x0b00. The tested addresses returned no acknowledgment, so successful peripheral reads and IMC mailbox coordination remain unverified.
  - `tasktest` checks this with QEMU's `pci-testdev` and, on `-machine pc`, the PIIX4 SMBus: a driver without rights reads the first and last port of the SMBus base, cannot move it and is ended by the next port. A forked driver without rights reads the first and last port of its BAR. It is ended by the port after the BAR, the port before it, 0x3C0, 0x3DA and 0x1CE. A driver without a binding, one that is unbound while it runs, and one after `exec` are ended as well.
- Writing `bind <bus>:<slot>.<func> <driver>` to `/dev/pci` (requiring `kCapSuper` or `kCapServer`) enables I/O and memory decode in the device's Command register and records the bound driver name. Displays also get the Bus Master bit, all other devices wait for their driver to ask for it.
- The driver turns Bus Master on with `kDevMap` op `kDevMapPciDmaOn` (`usr::pci_dma_on()` in `user/common/pci_client.h`), after the last reset of the device in its start and before it starts a ring. An earlier driver that crashed, the firmware or a boot loader may have left the device running, with rings in memory that has a new owner by now. `bind` and mapping therefore turn the bit off until the driver has asked for it. USB controllers keep it, since the firmware may serve its keyboard until the driver takes over. If a reset clears the Command register (tg3), the driver asks again once its rings are set up. For devices that are not on a PCI bus the helper does nothing.
- A driver that claims the interrupt of its storage, network, sound, USB, FireWire or VirtIO device without having asked is reported in the kernel log ("has not asked for DMA"). `/dev/pci` shows the bit as `bm=`, also for drivers that poll (`pata`, `hda`).
- When the driver process of a function ends, the kernel clears the Bus Master bit. For devices that ignore it, the driver calls `kDevMap` op `kDevMapPciDmaKeep` with 1 once it has stopped what an earlier driver left running, and with 0 once it has stopped the device itself. If it ends in between, its DMA memory (`kDmaAlloc` buffers, pinned and contiguous SHM) stays allocated until the next driver of the function calls the op, so a series of crashes keeps the memory of one driver only. `/dev/pci` shows the amount as `kept_kib=`.
- **AGP GART (`kDevMapAgpGart`, `kern/gart.cc`, generic part `kern/agp.h`/`kern/agp.cc`, chipsets `kern/agp/*.cc`).** The driver of a bound display device with an AGP capability asks the kernel for the GART of its chipset. All AGP display drivers use this one interface; the chipset registers belong to the kernel, op 10 does not reach them.
  - Chipset: the first host bridge with an entry among the families built for the architecture. The display device must have an AGP capability and sit at that chipset's AGP port: behind a PCI-PCI bridge on the chipset's bus (PC chipsets), on its bus (Apple), or on a root bus of its own (ServerWorks, whose AGP port is function 1 of the host bridge, Linux 7.3 `sworks-agp.c:472-481`; unverified). The kernel checks this along the bridge chain of the enumeration.
  - Enable: the chipset entry's probe reads the aperture (the firmware's size stays on PC chipsets), the partner devices and the errata. The kernel then allocates the table levels below the chipset's reach: one naturally aligned table, or a directory page with one page per 4 MiB leaf. Free entries point at a scratch page, unused directory entries at a scratch leaf of free entries. The kernel writes the AGP command, negotiated from both status registers and the modes the caller allows, to the bridge first, then to the device. AGP 3.0 bridges in 3.0 mode use the 8x/4x rate encoding, side band and the larger ARQSZ and the shorter calibration cycle of both ends; in 2.0 mode the calibration cycle goes off. Only one process holds the GART; the answer gives the aperture's bus address, size and the command. `aper_pa` = 0 means no CPU view of the aperture, and drivers then bind and use bus addresses only.
  - Bind: pages of shared memory that the caller pinned with `kDmaShmPages` itself, given by object and first page, below the chipset's page reach. The kernel writes the entries with the chipset's encoding and byte order, writes back the CPU caches of the table and the pages (`cache_clean`, `cache_wb_other_cpus`; chipsets with their own cache, the ALi M1541, flush every changed page), then flushes the bridge. Each bound page holds a reference of its object until it is unbound, so the pages stay while the device can reach them. Unbind takes any range.
  - Disable, `unbind` or a `bind` to another process, and the end of the driver unbind everything, set the AGP command of device and bridge to 0, turn translation off, give back CPU state the chipset took, invalidate every directory entry and then free the tables and unmap the bridge registers.
  - Chipsets whose disable cannot turn translation off (VIA, ServerWorks: Linux never does) keep their tables after revoke: unbind has pointed every entry at the scratch page and flushed the bridge before the shared memory references go, so the kept tables reach no user memory; the directory stays intact. The kept tables stay allocated until the next enable, at most one set. Until the next enable has pointed the bridge at new tables and flushed it, the aperture is closed to every process and nothing binds; then the old tables are freed.
  - The nForce and nForce2 (Athlon) need an IORR that sends CPU accesses to the aperture to the bus, on every CPU. The kernel saves each CPU's IORR and SYSCFG before the first write, writes the same values on every online CPU through a kernel-only HAL op (`cpu_reg_kernel`, never reachable from a user request), puts everything back when any CPU refuses (and refuses the enable), and restores each CPU's values on disable. Unverified on hardware.
  - Enable refuses an aperture with a CPU view that overlaps usable RAM in the boot memory map (`aperture_valid` in Linux's `arch/x86/include/asm/gart.h`), for every chipset; on K8 the aperture comes from the northbridge, not from a BAR.
  - The aperture is not mappable by anyone else while a GART with a CPU view is on: op 3 leaves it out of the bridge's BARs and `kDevMapPhys` refuses it. Enable fails while any mapping of it exists. Drivers write the pages through their shared memory mapping.
  - Without an IOMMU a bus master reaches all memory anyway, so the GART adds no reach. It must only not point at pages that went back to the allocator.
  - Chipset entries: each row of a family has probe, enable, flush, disable, the entry encoding and optional directory encoding, page sync and command hooks, and its aperture sizes as a list. Register use as Linux 7.3 `drivers/char/agp` documents it, cited by file and line; the chipset code reaches the hardware only through `agp::Hw` (config space with 8/16 bit writes or a read-modify-write that keeps W1C bits, kernel-only register mappings). Families build as Linux's Kconfig gates them:
    - x86 and x86_64: Intel 440LX/BX/GX and the i8xx/E7x05 hubs (`intel.cc`), SiS 5591/530/540/550/6xx/7xx (`sis.cc`, AGP 3.5 bridges through the registers of the AGP 3.0 capability, the 648/746 with 10 ms after the bridge's command), VIA Apollo/KT/KM/PM/PT/P4 (`via.cc`, AGP 2.0 and the VIA AGP 3.0 register set). The on-CPU GART of AMD K8 and families 10h/15h (`amd64.cc`) with the AMD-8151, VIA K8T800/K8M800/K8T890, nForce3, SiS 755/760 and ULi M1689/M1695 bridges: every node's northbridge (function 3 of devices 00:18-00:1f) gets the same aperture, table and flush; the bridge only carries the AGP capability and, on nForce3 and ULi, copies of the aperture. This GART serves AGP only and never shares the aperture with an IOMMU: probe refuses one that already translates on any node, nothing else in krnl programs it, and each node's aperture, table and flush registers go back to their earlier values after disable. Linux's fallback to unlisted AGP bridges on K8 (`agp_try_unsupported`) is not taken. The integrated GTT of i810 to Ironlake is no AGP bridge and stays with the GPU drivers.
    - ppc and ppc64: Apple UniNorth, Pangea, Intrepid2 and U3 (`uninorth.cc`): the aperture at bus address 0 without a CPU view (`aper_pa` = 0), 256 MiB as Linux's default, UniNorth entries little-endian and U3 entries in CPU order. The revision is the `device-rev` of the uni-n/u3 node of the boot device tree (ppc32 and ppc64 mac99), 0 without one as in Linux. The U3's DART (IOMMU) is not touched.
    - x86 only: ALi M1541 and M16xx (`ali.cc`), AMD-751/761/760MP (`amd_k7.cc`, two-level table by bus address), ATI IGP 320-9100 (`ati.cc`, two-level by bus address), Transmeta Efficeon (`efficeon.cc`, leaves in on-chip slots), nVidia nForce/nForce2 (`nvidia.cc`, eight directory slots, IORR), ServerWorks CNB20LE/HE (`sworks.cc`, two-level relative to the aperture; the CNB20HE 0006 is refused as Linux does).
  - No rows for alpha, parisc and ia64: Linux 7.3 dropped ia64 (HP zx1, i460); its alpha driver (`alpha-agp.c`, Titan and Marvel) sits on the core logic code of those machines, its parisc driver (`parisc-agp.c`) on the SBA IOMMU of 64-bit PA-RISC. Each HAL would first need its chipset's PCI host and IOMMU code and a way to reach the AGP port.
  - `tests/host/agp-gart` runs every chipset entry against a register model of its family with the accesses Linux makes, and checks that each case fails with the ops of every other entry; also the negotiation, the table and directory rules, the nForce IORR saves with a CPU that refuses a write, the rule of who reaches an aperture (sealed tables: nobody) and the x86 cache choice. `tasktest super` tests the refusals: callers that do not own the device, devices without AGP, shared memory the caller has not pinned, and actions without an enabled GART. Rows marked unverified have not run on hardware yet.
- **Platform / Non-PCI Buses (`/dev/bus`):** Exports non-PCI hardware (e.g., VirtIO-MMIO on `riscv64`/`aarch64`, console UARTs, SGI MACE/IOC3) using the same uniform discovery model.
- **Boot device tree (`BootInfo::platform_blob`, `/dev/dt`):** the HAL passes a flattened device tree when the platform has one: the firmware's FDT, or the Open Firmware tree flattened at boot. On ppc32 and ppc64 mac99 `hal/common/ofw_claim.h` flattens it into memory it claims from Open Firmware (right after the kernel when free, else any range outside the kernel and the low pages, below 128 MiB on ppc32), doubling the buffer from 64 KiB until the tree fits or no claim succeeds, rather than cutting the tree. The shared flattener `hal/common/ofw_fdt.h` keeps every node and property complete and needs nothing but the buffer: values at their `getproplen` size, string table and node stack growing in the buffer; a tree that does not fit gives no blob. The HAL then keeps the blob right behind the kernel image and starts usable memory after it, or passes none when it does not fit. ppc64 does this first in `hal_main`. On ppc32 `start.S` leaves Open Firmware before `hal_main`, so it calls `hal_prom_init` (`hal/ppc/mac99/prom_init.cc`) first, still at the load address under Open Firmware: built position independent, its GOT moved to the load address around the call, no calls outside the file and no absolute addresses outside the GOT (the build checks both); `hal_main` moves the blob behind the relocated kernel before it clears the page table. Other ppc32 Open Firmware machines can use the same path. sun4m (Sun PROM v2, no claim among its node operations) still flattens into a fixed 32 KiB buffer, so a larger tree gives no blob there.
- **Platform devices (`kDevMapPlatform`, `include/abi/platform.h`):** the HAL's boot table, by index. `abi::PlatformDevInfo` maps the first reg entry and gives its physical address in `mmio_phys`, so a driver tells instances of one block apart (Tegra display controller A at 0x54200000 from B at 0x54240000). A device found in the Devicetree keeps its node: `kDevMapDtProp` reads any property of it raw, `kDevMapDtPhandle` resolves an entry of a phandle list such as `clocks` or `nvidia,hpd-gpio` to the first reg address, kind and platform index of the target plus the specifier cells. The property name `/` gives the path of the node, so its subnodes can be read below `/dev/dt`. Both need the capability that maps the device and return no mapping of a target. Devices of static tables and boots without a Devicetree answer `kErrNotImpl`. `user/common/fdt_prop.h` wraps them with dynamically sized buffers.

### The files of `/dev`

`/dev`, `/proc`, `/boot` and `/srv` are directories of the kernel (`kern/kernfs.cc`). One table per directory names its files with their type and
permissions, and lookup, listing and attributes all use it. The paths that servers register with `kServe` appear in between, with every directory
on the way to them: `/dev/snd` exists because `snd-srv` serves `/dev/snd/seq`.

| File | Type |
|------|------|
| `null`, `zero`, `random`, `klog`, `rtc` and others that are no text | character device |
| exact path of a server | character device; block device with `kServeBlock` |
| path below a prefix that a server registered | directory or file as the server answers `kStat`, otherwise character device |
| text of the kernel: `pci`, `ticks`, `bus/*/*/*`, `cpu/*/*`, `dt/**` | regular file |

- Only servers add names: `mkdir`, `rm`, `mv` and `ln` fail with `kErrPerm`, and opening a missing name with `kOpenCreate` does too.
- `chmod`, `chown` and `touch` work on the exact paths of servers, for root and the owner, until the server ends. The files of the kernel keep
  their permissions.
- `/proc/mounts` lists the servers of directories, not each device.

`scripts/test-dev.py` tests this in QEMU.

### AMD-Vi DMA faults

Detaching a device from a translated AMD-Vi domain blocks further DMA. A driver exit with no domain leaves the existing permissions in place, so a subsequent driver can restart a passthrough device after PCI bus mastering is re-enabled.

On AMD-Vi, `cat /dev/iommu` shows the total number of I/O page faults and the most recent fault
(`last_code=0x2`). After the two summary lines, each `DMA` row identifies a requester by PCI
segment, bus, device and function. For example, `0000:02:00.0` is device 0 on bus 2 of segment 0.
Compare `faults` before and after exercising the device. The latest fault for that requester
supplies `info` (the second 32-bit event word) and `addr` (the faulting DMA address).

The first eight requesters keep their rows. `untracked_faults` counts faults from additional
requesters. Reading the file leaves the counts intact.

### Who may open a device

Only uid 0 may open a path in `/dev`, unless its server passes other permissions to `kServe` (`usr::with_mode()`): sensors, battery and `/dev/drivers` are readable for all, screens and cameras belong to the group `video`, sound to `audio`, and keyboard, mouse and joystick to `input`. The kernel checks this when the file is opened. A new driver is therefore closed to normal users until somebody decides otherwise. See [users.md](users.md).

## 2. User-Space Device Manager (`devmgr`)
- Spawned by `init` at boot with server capabilities.
- Reads `/dev/pci`, decodes each device's `vendor:device` and `class:subclass`, and matches it against a declarative driver table (exact `vendor:device` match first, then `class:subclass` fallback):
  - `1af4:1001` / `1af4:1042` (`virtio-blk`), `8086:7010` (`piix3-ide`), `8086:2922` (`ich9-ahci`), `1b36:0010` (`qemu-nvme`) → `blk-srv`
  - `1af4:1000` / `1af4:1041` (`virtio-net`), `8086:100e` (`intel-e1000`), `10ec:8139` (`rtl8139`), `106b:0021` (`apple-sungem`), `14e4:1682` (`tg3`) → `net-srv`
  - `1234:1111` (`qemu-vga`), `1af4:1050` (`virtio-gpu`) → `gpu-srv`
  - `106b:0022` (`keylargo-macio`) → `macio`
- Binds active drivers via `/dev/pci` (enabling BAR decode) and serves `/dev/drivers` for live inspection of every discovered device, its matched driver, and binding status (`bound`, `available`, `unmatched`).

### Boot devices and isolated driver tests

On PCI systems, `net-srv` binds every NIC and `blk-srv` up to two disk controllers they successfully probe. Each binding names the PCI address, service and owner PID. `detach eth1` in `/net/ctl` and `detach blk1` in `/dev/blk0.ctl` hand a device back; a disk that is open stays, one that is not is written back first, its drive writes its own cache, and the controller is stopped before its DMA memory is freed. That works for AHCI, NVMe, IDE, VirtIO and SCSI adapters and for USB disks, not for FireWire disks and VirtIO disks that are not on a PCI bus. `scan` in either file looks again for everything that is not in use, also for what was detached; a disk gets the lowest free number.

`devmgr` selects an unbound PCI function for `autospawn`. The isolated driver runs with `kCapServer` and obtains access to that function through its PID binding. When the owner exits, the kernel clears both the PID and the driver name. `pcitest` detaches the second NIC and the second AHCI disk for the isolated drivers. On a machine with only the boot controller, it leaves it running and skips the corresponding standalone probe.

Run `bash scripts/test.sh --intel-pci` from the repository root to exercise e1000, Bochs VBE with VirtIO input, ICH9 AHCI and four-core Q35. Set `OVMF` to the x86_64 firmware image when it is installed outside the default QEMU directory. The isolated NIC has a different MAC address from the boot NIC. The isolated AHCI controller uses a copy of the disk image. This lets each driver program its own hardware queues while the boot services continue to serve clients.

### USB devices

`usb-srv` (`usb/usb-srv/`) owns all USB host controllers, PCI class `0c:03`. It enumerates root ports and hubs, notices devices that come and go, and lends interfaces to the class drivers in the other services. One controller can therefore serve a keyboard, a disk, an Ethernet adapter and a sound card at the same time. `init` starts it if `/dev/pci` lists a controller; `/dev/usb` appears once the devices present at boot are enumerated.

| File | Use |
|------|-----|
| `/dev/usb/devices` | one line per device: `<controller>-<port>[.<port>...] id= <vendor>:<product> <speed> cfg=<selected>/<number> if=<interface>:<service>,...` |
| `/dev/usb/ports` | live xHCI root port connection, link state and PORTSC register, including empty ports |
| `/dev/usb/ctl` | protocol of the class drivers (`include/abi/usb.h`), uid 0 only; every open file is a client |

On systems with an eligible PCIe root port, the running USB service checks for newly visible xHCI controllers once a second with `kDevMapPciUsbScan`. It supports a controller directly under a hotplug port and the internal USB branch of the Intel 15d3 Thunderbolt switch (15d4 xHCI). It uses the bus range and memory window reserved by firmware. The firmware must power the switch and bring up the PCIe link. External PCIe tunnels are outside the scope of the scan.

A newly detected controller requests one MSI or MSI-X vector after the kernel restores its BAR. The USB service falls back to polling if allocation or interrupt setup fails. Unbinding releases the vector for reuse. When it disappears, the server disconnects its devices and signals the clients with open pipes. PCI table entries keep their indices for reattachment. The kernel log records controller addition and removal. To check a USB-C Ethernet adapter, boot without it, connect it, and look for the new controller with `cat /dev/klog | grep hotplug`, then check `lsusb` and `ifconfig`.

A client claims the interfaces it uses. Pipes, class requests and requests that change a device need a claim, reading descriptors does not, and only the service selects addresses and configurations. Interfaces and pipes are given back when the file is closed, also by the end of the process.

Requests and control transfers are writes that wait for the reply. Bulk, interrupt and isochronous transfers go through a ring in shared memory, one per pipe, together with the buffers the controller reads and writes, so data is not copied between the processes:

1. The client queues transfers in the ring. It notifies the service only while `UsbEvents::idle` says that the service sleeps.
2. The service checks each entry once, against its own copy, and passes it to the controller. The controller's descriptors are not visible to the client.
3. On completion the service fills in length and status, changes the event word of the client and wakes it. `kIpcRecvWakeFutex` lets a service wait for that word and for its own clients at once.

`usb/core/usb_client.cc` presents a device of the service as a `UsbHcd`, the interface of the host controller drivers (`usb/hcd/`), so `usb_pipe_*()` works in both places. After a restart of `usb-srv` its clients have to be restarted, too.

| Device | Service | Controllers |
|--------|---------|-------------|
| HID keyboards, mice, tablets, touch screens, pens | `hid-srv` | UHCI, OHCI, EHCI, xHCI |
| Mass storage with 512-byte sectors: Bulk-Only (`usb-msc`), USB Attached SCSI (`usb-uas`) | `blk-srv` | UHCI, OHCI, EHCI, xHCI |
| Audio | `snd-srv`, started at boot when there is a sound controller on PCI or one that a board has built in | UHCI, OHCI, xHCI |
| Ethernet: CDC NCM (`usb-ncm`), CDC ECM (`usb-ecm`), RNDIS (`usb-rndis`), ASIX AX88179 (`usb-ax88179`), SMSC LAN95xx (`usb-smsc95xx`), Microchip LAN78xx (`usb-lan78xx`) | `net-srv` | UHCI, OHCI, EHCI, xHCI |

A bulk pipe can have streams (`UsbPipe::streams`, xHCI only): every transfer names its stream, the device picks the stream it works on, and each has a transfer ring of its own. Transfers of different streams finish in any order and are reported in the order queued.

`usb-msc` sends up to 64 KiB in a single READ(10) or WRITE(10) command.
Its data stage uses the largest available pipe buffer (up to 16 KiB on
EHCI and xHCI, 8 KiB on OHCI and 4 KiB on UHCI). If the allocation fails,
the pipe retries with smaller buffers down to 4 KiB. A partial final
sector uses a full block on the wire, preserving unwritten bytes on writes.

`usb-uas` is preferred where a device offers both storage protocols. It splits a request into commands of up to 16 KiB and runs four of them at once through the SCSI core (`ScsiHba::exec_queue`). At SuperSpeed the tag of a command is its stream ID; UAS requires streams there, so without them the disk runs in Bulk-Only mode if it can. At high speed the device announces each data stage instead. Bridges that Linux reports to fail in UAS mode are listed in the driver and use Bulk-Only.

A command without an answer for 20 s, or a failed transfer, ends all commands: the pipes are stopped and the logical unit is reset. If that fails, the interface setting is selected again and the reset repeated, and at last the device is reset through its port. `usb-msc` goes from its Bulk-Only reset to the port directly. A disk that does not come back reports errors until it is plugged in again. Only LUN 0 is used.

`UsbOp::kReset` (`usb::client_reset()`) resets a device through its root or hub port. It needs a claim, and nobody else may have one. Pipes end, interface settings go back to 0; the device keeps its id, address, configuration and claims. If its descriptors have changed it is removed and shows up as a new device.

`blk-srv` takes every USB disk, also those plugged in later, as the lowest free `/dev/blk<n>` with its partitions `/dev/blk<n>p<m>` and their list `/dev/blk<n>.parts`. All disks share one cache; a disk is written back when its last descriptor is closed. When it is unplugged its paths end (`kUnserve`), open descriptors get errors, and the kernel log tells how much was not written. `echo detach blk2 > /dev/blk0.ctl` writes a disk back and gives it up before that; it returns when it is plugged in again or with `echo scan > /dev/blk0.ctl`. Bulk-Only disks are not told to write their own cache, since many sticks do not know that command. File systems are not mounted by themselves. `blk-srv` has one thread: while a new disk spins up, the others wait. A card reader without a card is looked at only once.

`hid-srv` serves every HID interface of every device. `hid/core/hid_report.cc` parses the report descriptor and `hid/core/hid_input.cc` turns reports into events; neither depends on USB. A device without a usable descriptor runs in the boot protocol, described by a built-in descriptor.

| Reports | Events |
|---------|--------|
| Keyboard, keypad, consumer and system control keys | `/dev/kbd`: Set-1 scancodes, Linux key codes for keys without one |
| Mouse: buttons, motion, wheel, tilt | `/dev/mouse`: `kBtn`, `kRel` |
| Tablet, touch screen, pen | `/dev/mouse`: `kAbs` on a scale of 0..65535; the first finger or the tip is the left button, the barrel switch the right one |
| Touchpad | works as a mouse, the mode it starts in; gestures are not implemented |

`scripts/test-hid-report.cc` tests the parser on the host and takes a file with further descriptors. `scripts/usb-hid-device.cc` emulates a composite input device for QEMU.

For Ethernet, enumeration reads every configuration of a device and selects a network function in this order: NCM, ECM, RNDIS, then the adapters with a protocol of their own, which are known by their USB IDs. A function that fails to start leaves the choice to the next kind. Realtek RTL8152/RTL8153 adapters need this: their first configuration is vendor specific and a later one is ECM. The AX88179 driver matches the vendor interface on ASIX `0b95:1790`.

`net-srv` takes every supported USB adapter, also those plugged in later, and waits for `usb-srv` at boot only if it finds no other NIC. `net=usb` on the kernel command line puts USB adapters first, and a driver name such as `net=usb-ax88179` allows only that driver (`docs/networking.md`). Each driver can also run in isolation and serve an unused adapter as `/dev/etherN`: `echo detach eth1 > /net/ctl`, `echo spawn usb usb-ecm-drv > /dev/drivers`, `echo scan > /net/ctl`.

The drivers share the transfer queues, notifications and link handling in `net/drivers/usb-net.cc`:

| Driver | Transfer | Setup |
|--------|----------|-------|
| `usb-ecm` | one frame; a transfer that fills its last packet is followed by an empty one | packet filter |
| `usb-ncm` | NTB16 block with many frames, up to 16 KiB, aligned as the device asks | NTB parameters, input size, CRC and datagram size |
| `usb-rndis` | packet messages, several per transfer if the device allows it | initialize, query and set messages; later status messages and keepalives |
| `usb-ax88179` | a frame with an ASIX header on transmit; aligned frames with a packet table on receive | vendor requests for the MAC and PHY, link interrupts |
| `usb-smsc95xx` | a frame with two command words on transmit; frames with a status word on receive, several per transfer | register requests, internal PHY, link interrupts |
| `usb-lan78xx` | the same with several frames per transfer in both directions and three status words | register requests, internal gigabit PHY, link interrupts. No LAN7801, which has an external PHY |

`usb-smsc95xx` and `usb-lan78xx` share `net/drivers/usb-lan.cc`. The adapters soldered to a Raspberry Pi 1 to 3 have no EEPROM: their MAC address comes from the device tree, where the firmware stores it as `local-mac-address` of the node that an `ethernetN` alias names. Without one the driver generates a local address, new at every start.
Frames leave at once while fewer than two transfers are under way. Behind those they are collected, and the next transfer takes all that fit.

`scripts/usb-net-device.cc` emulates such adapters for QEMU's `usb-redir` and reports every message of the host that breaks the protocol. `scripts/test.sh` uses it if `QEMU_REDIR` names a QEMU (i386 or x86_64) built with `--enable-usb-redir`, and otherwise reports these tests as skipped.

## Waits of the disk drivers

`wait_done()` in `blk/drivers/blk_drv.h` is the only wait for a disk. A driver passes what "done" and "acknowledge the interrupt" mean for its device.

- The limit is 20 s by the clock (`kIoTimeoutMs`), as a drive may take 10 to 15 s to spin up. Counts of looks or of interrupts say nothing
  about time: other devices on the line use them up. Resets have the limits of their specification, such as `CAP.TO` of NVMe.
- `kIrqWait` that blocks returns `kErrAgain`; only the repeated call tells whether the interrupt or the time ended it. After four requests in
  a row without their interrupt the driver polls every millisecond.
- While it waits, the driver says that it works (`usr::still_working()`), so clients go on waiting, for 30 s in all.
- A request ends only with its own completion: the command identifier of NVMe, the used index that reaches the available one of VirtIO, the tag of
  USB mass storage, the ORB address of SBP-2.
- After the limit the driver resets the device before it returns, since only that ends the DMA into the buffers. The request fails. A device
  that does not come back is off: its requests fail at once.

`blk-srv` keeps a page that the disk refuses in its cache and answers a sync (a read of length 0, or a write to `/dev/blk0.ctl`) with
`kErrIo`. `ext2-srv` does the same with its blocks, and `fsync()` returns `EIO`. `fsync()` on a block device itself (`/dev/blk1`,
`/dev/blk0p2`) reaches `blk-srv` as `kFileControl` with `kSync`, writes the cache of that disk and of the drive, and returns `EIO` too.
`write()` and `close()` do not report a failed write-back: the write ends in the cache, and a close is a note without a reply. `dd` therefore
calls `fsync` when its output is a block device, or with `conv=fsync`, and ends with `dd: fsync failed for '/dev/blk1': Input/output error` and
status 1.

A page that the disk refused stays in the cache while that disk is attached, so every later sync of it fails too. It is dropped when the
disk goes: `blk1: floppy removed, 120 KiB were not written`. A floppy drive shows a change only while it is selected, so the change is
found at the next access. Reads, writes and syncs through descriptors of the old disk fail with `kErrIo`. An open that finds the disk
changed is held back: `blk-srv` retires the old disk, takes up the one that is in the drive now and then answers `kErrAgain`, so the
client asks again and opens the new disk.

An AHCI controller without any disk at boot is not bound: it stays free for other drivers (a standalone `ahci-drv`), and a
`scan` in `/dev/blk0.ctl` takes it up once a disk is plugged in. The empty sockets of a controller with a disk stay with `blk-srv`,
which polls them, so a disk plugged in there appears by itself.

A removable drive keeps its name while it is empty, as its number stays reserved (SATA sockets that were empty at boot have none yet):
`blk-srv` serves `/dev/blk1` itself then and answers an open with `kErrNoMedium`, which is `ENOMEDIUM`, "No medium found". This holds
for floppy drives and for optical drives (SCSI and ATAPI), which are found at the start without a disc, too. Such a drive is not asked by
the clock: an open asks it (`media_look` of the driver), takes up the disk that is in and then opens that one; a command that finds its
medium gone retires the disk. `optical <n> load` and `eject` in `/dev/blk0.ctl` reach a drive without a disc as well. A SCSI adapter
gives every disk, optical drive and tape drive of its bus (LUN 0 of each target); it is released with the last of them.

### Raw flash

NAND flash without a controller of its own (`blk/nand`) is not a disk: bits go bad, blocks go bad, and data is erased by the block.
`blk-srv` shows it in two ways:

- `/dev/blk<n>` and its partitions, which the board defines (`FixedPart`, scheme `fixed`), are read only: an open for writing gets
  `EPERM`. The errors of the data are corrected. A sector lies where it is in the flash: bad blocks are not skipped, their sectors and
  those the ECC cannot correct give `EIO`. The partitions are the `fixed-partitions` below the chip in the devicetree
  (`blk/drivers/flash_parts.h`), of the CI20 a table in its driver.
- `/dev/blk<n>.flash` (`include/abi/flash.h`) is for uid 0 only and tells the geometry, the state of the blocks and the stored pages with
  OOB. It is the only way to change the flash: a `FlashRequest` erases one block, programs erased pages or marks a block bad. It is refused
  for blocks that are bad, hold the bad block tables or belong to the boot ROM, while the range is held exclusively, and for flash
  whose layout is not certain or whose ECC corrects less than the chip's maker asks for. Programmed data is read back.
- What a request changes has to lie in one partition that is not `read-only`. So without partitions nothing can be changed, nor can
  what is between them, and a table with an entry that makes no sense counts as none.

The ECC is that of the controller where other software of the board uses it (`ingenic-nand`), otherwise a BCH code in software
(`nand::soft_ecc`): 4 or 8 bits per 512 bytes, as the chip asks for, its 7 or 13 bytes for each step at the end of the OOB, all as
U-Boot's software BCH has it. A chip that needs less gets the same, and an ECC of the chip itself (Micron) is turned off.

`bus-nand` drives a chip on a memory bus whose address lines are its CLE and ALE (compatible `krnl,bus-nand`). `reg` is the window with
the data at its start, `command-offset` and `address-offset` are the other two places in it; `reg-io-width = <2>` is for a bus of 16
bits with the chip on the lower eight, the only one on Blackfin. Ready comes from the status of the chip. The loader sets the timing of the bus.

SPI NOR flash (`jedec,spi-nor`, up to 16 MiB) is a disk of the driver `spi-nor`, which has `spi-srv` for its bus ([spi.md](spi.md)).
Size and erase commands come from the chip's own parameters (SFDP), or by its ID from a table for chips without them
(`blk/nor/nor_id.cc`). A chip in neither is in the log with its ID and not served, as nothing tells its size. NOR has the same two
ways, without the ECC and the bad blocks; an erase is read back, too. As it takes up to some seconds, the request only starts it and gives
`EAGAIN` until it is asked again after the end. A read of the same chip waits for that, and the server with it. Numonyx chips, which
protect all blocks at power-up, are open for the time of a request; protection that others have on stays, and the request is refused.
Chips that program single bytes only (SST) are read only.

No probe, open or mount programs or erases. The tool `flash` (`info`, `erase`, `program`, and for NAND `bad`, `dump`, `markbad`) wants
`--yes` for what changes something.

### Tapes

A SCSI tape drive (peripheral type 1, `blk/scsi/ssc.h`) is not a block device. `blk-srv` serves it as `/dev/tape<n>`, which rewinds when
it is closed, and `/dev/tape<n>.nr`, which stays where it is; one client has it open at a time. An open without a tape says `ENOMEDIUM`,
one while the drive rewinds or loads `EBUSY`.

- The node is a stream of bytes, because the client libraries move data in pieces of a few KiB. `blk-srv` forms the records
  (`blk/blk-srv/tape_stream.h`): writes are collected to records of 10240 bytes, as tar writes them, the last one of a file is shorter;
  a read hands out the bytes of one record of any length up to what the adapter moves in one command (at most 64 KiB), and returns 0
  at a filemark and at the end of the data. `tape <n> record <bytes>` in `/dev/blk0.ctl` sets another length.
- A drive that takes records of any length is used that way; one with a single block length gets records that are multiples of it,
  the last block filled up with zeros.
- A close after writing ends the file with one filemark. A write at the end of the tape says `ENOSPC`, the first time after the
  early warning of the drive, so that a trailer still fits.
- `mt` moves the tape through `tape <n> <command>` in the control file: `rewind`, `fsf`, `bsf`, `fsr`, `bsr`, `eod`, `weof`, `erase`,
  `offline`, `load`, `retension` and `status`. Rewind, load, retension and erase return at once and the drive is busy until it is
  done; `mt` waits for that. Spacing, reading and writing keep `blk-srv` busy until the drive answers.
- `tests/host/tape-test/build.sh` runs the commands and the record layer against a model of a drive. QEMU emulates no tape. No server writes to fixed raw sectors of a disk: file systems are found
through the partition table and mounted only on request ([mounting.md](mounting.md)), so disks of other systems keep their data.

`ext2-srv` mounts an ext2, ext3 or ext4 volume without writing to it. It stays read only, with the reason in the kernel log ("[ext2]
mounted read only: ..."), if it was not unmounted cleanly and has no journal, if its journal cannot be used (below), or if it has features that
writes would break: RO_COMPAT flags that the server does not keep up to date, such as `uninit_bg`, `quota` and `bigalloc`. `metadata_csum` and
`orphan_file` are supported, so the usual ext4 of Linux can be written. A volume with unknown INCOMPAT flags or with more than 2^32 blocks is not
mounted. Requests that would change a read only volume fail with `kErrPerm`.

### Journal of ext3 and ext4

`fs/ext2-srv/journal.h` replays and writes the journal (jbd2). `include/fs/jbd2.h` has its format.

- **Replay**: a mount reads the log and notes the last copy of each block. Reads take such blocks from the log, so a read only mount shows the
  replayed volume, too. The first change copies them to their places, then releases the orphans that Linux or `ext2-srv` left.
- **Transactions**: changed metadata blocks stay in memory until a commit writes them to the log. The content of files goes to its place before the
  commit of the metadata that refers to it (`data=ordered` of Linux). A commit holds many requests. It happens on `fsync()`,
  `echo sync > <directory>/.ctl` and `umount`, 5 s after the first change, and when a quarter of the log or half of the cache would be in use.
  `sync` reaches only the volume on `/ext2`.
- **Power cuts**: a commit flushes the disk before and after the commit block. Freed blocks are not used again before the commit that frees them,
  and are trimmed only after it. What was changed after the last commit is lost; the volume is consistent.
- **Checkpoints** write the blocks to their places when half of the log is in use, and at `umount`. In between the volume has the flag
  `needs_recovery`, for `e2fsck` and Linux as well.
- The volume stays read only, with the replayed content where there is one, if the journal is on another device, is damaged, has recorded an
  error, is of version 1, has unknown features or is too small for the groups of the volume, or if it has fast commits that are not replayed
  (`fast_commit` is off by default in Linux; Linux and `e2fsck` replay them). An error while the journal is written ends all writing until the next mount.
- ext2, and ext4 without a journal, are written as before: there a power cut can leave a volume for `e2fsck`.

`scripts/test-ext4-journal.cc` runs the server on the host on volumes of `mke2fs`, cuts the power between any two writes, with writes lost,
reordered or torn, and compares the replay with the requests and with `e2fsck`. It also replays journals of `debugfs`, and damaged ones.
`scripts/test-ext4-crash.py` kills QEMU while a guest writes.

`scripts/test-nvme.cc` and `scripts/test-virtio-blk.cc` run the drivers on the host against a device that answers late, out of order or never, with a
clock of their own (`scripts/fake-kernel.h`). `/ext2/bin/bench_disk` reads and writes a known pattern from several processes; to see late
answers, slow the disk of QEMU down once it is loaded (`block_set_io_throttle`).

## Serial ports

`cons-srv` holds no UART code. The drivers in `serial/drivers/<vendor>-<function>` are linked into
it and hand out `serial::SerialDev` instances (`serial/drivers/serial_drv.h`): send one byte or
report the transmitter busy, take one received byte, and optionally enable the receive interrupt,
set speed and format, or move to another port of the bus. `probe_ports()` in
`serial/drivers/probe.cc` turns the console the kernel reports (`abi::ConsoleDevInfo`, filled by
the HAL) into the first port and adds the further ones of the machine; `cons-srv` serves them as
`/dev/ttyS<n>` with its line discipline and uses the first as `/dev/cons`. Without a port, or with
one that does not answer, console text goes to the kernel log.

| Driver | Hardware |
|---|---|
| `ns-16550` | 16450/16550 in memory with a register spacing of 1, 4, 8 or 256 bytes, 8-bit or 32-bit accesses (DW-APB, Ingenic), and the PC ports COM1 to COM4 |
| `arm-pl011` | ARM PrimeCell PL011 |
| `zilog-z8530` | Z8530 SCC and Z85C30 ESCC channels (Power Mac, Sun4m, NeXT, X68030) |
| `apple-s5l` | Apple Silicon UART |

Every port has its own interrupt or shares one with others. Output waits in a queue for the transmit
interrupt while the server goes on, and its writer gets the answer once all of it is with the port; drivers
without that interrupt (`zilog-z8530`, `apple-s5l`) make the server wait, which takes the input of all ports
meanwhile. `/dev/ttyS<n>ctl` sets a port (`baud 9600`, `fmt 8n1`, `dtr 0`, `rts 1`) and answers with an error
what it cannot do: only 16550s with a known clock take a speed and format so far, the PC ports and those that a
HAL lists beside the console (`kPlatform16550`, as Malta's second port); the others keep what the firmware or
the HAL set. Input that no task has read waits, up to 64 KB for each port. Reading the file shows the settings
and what was lost: `overruns` in the port, `dropped` for lack of a reader. `com <n>` in `/dev/consctl` moves the
console to the n-th port. `scripts/test-serial.py` runs the four ports of a PC at once.

## 3. Planned Next Step: Scoped Per-Device Hardware Capabilities

To move device register I/O completely out of the HAL into standalone user-space PCI drivers (`virtio-blk-drv`, `virtio-net-drv`, `e1000-drv`, `fb-drv`):
1. `kMapMmio` — map only a bound device's BAR physical range (uncached/device memory) into the driver's address space.
2. `kAllocDma` — allocate contiguous physical pages returning `(va, pa)` for descriptor rings / virtqueues.
3. `kIrqBind` / `kIrqAck` — forward the device's IRQ line as a pollable fd (`kPoll`).
4. Dynamic driver spawning by `devmgr` from `/boot` or `/ext2/sbin` with only that device's scoped handle.

## Descriptors of a server that ended

- A descriptor names its server by endpoint and epoch (`service_of()` in `kern/main.cc`). Once the server has ended it
  reaches no server of another path, even when one takes the endpoint.
- A descriptor without a fid (exact path without `kServeOpenNotify`, such as `/dev/cons`) goes on with the next server of
  the same path. While there are such descriptors, no server of another path takes the endpoint.
- A descriptor with a fid (`kServePrefix`, `kServeOpenNotify`) ends with its server, as fids mean nothing to the next one.
- A server can end one of its endpoints itself (`kUnserve`), for example that of an unplugged disk.
  Once there is one, reads and writes fail with `kErrReset`; closing it tells the new server nothing. Open the file again.
- `kIpcRecvAny` hands out the messages of all endpoints of a server in the order of arrival. A read of one file thus
  sees what the same program wrote to another file of the server before, also when it did not wait for the write.
- Test: `libctest serve`, part of the shell's `libctest` (`[sh] server_descriptors OK`). It needs the right to run servers.

## Supervision and replacement

Use `svc` or `cat /proc/svc` for the compact PID list. Use `svc status` or `cat /proc/services`
for the state of each service, including stopped services, additional GPU cards and mounted volumes.
For example, the following commands start a server, check the result and take it down again.

```sh
svc start nfs-srv
svc status
svc stop nfs-srv
```

The interactive shell handles changes as a builtin so that the request retains the shell's capabilities.
It sends one synchronous write and returns a nonzero status on failure. A subshell or external command
normally lacks `kCapSuper`, even for uid 0. Use `svc` directly in the privileged shell for changes.
Both the boot and disk versions of the Rivr shell include the builtin. The standalone `svc` program
provides the two read operations.

| Command | Effect |
| --- | --- |
| `svc start NAME`, `svc stop NAME` | Start or stop a named daemon. Stopping it also cancels scheduled retries. |
| `svc restart NAME` | Restart a core service or daemon. A successful restart resets its crash budget. |
| `svc load NAME /path/to/image` | Replace the service with the specified executable. |
| `svc kill NAME` | Simulate a core service crash for recovery testing. |

Use `gpu-srv@0` for card zero or `gpu-srv` for the group. Root filesystem protections apply to all
commands, including restart. Unknown targets and unsupported operations return an error.

In `svc status`, WANT records whether init expects the service to run. RESTARTS counts relaunches,
RETRIES shows the current crash budget used and LAST shows the last exit, command error or restart limit.
IMAGE distinguishes the default executable from a retained replacement. ENDPOINT is the exact registered
path required for readiness. A dash means there is no endpoint probe. A one-shot can show `completed`.
A service in `backoff` has a retry scheduled. A row marked `changing` is under the worker's control.

A client in `waiting` needs the provider in DEPENDS. Init defers its next attempt until the provider
is ready, without spending retries while waiting. When net-srv changes PID, init replaces active httpd,
rshd and sshd listeners. It also renews wm-srv after a change of the primary GPU server and uvc-srv
after a change of usb-srv. An explicit stop stays in effect. NFS and SMB starts and retries require
net-srv, but init leaves live file servers in place to preserve open files. Bluetooth can also run over UART.

Init reaps its children, including one-shot programs and file servers that have acknowledged an unmount.
A clean exit ends supervision. A failed resident service gets the same delayed retries as blk-srv below.
The boot ext2 server and syslogd are exceptions. Init leaves a failed file system down for inspection and
runs syslogd once per request. A successful manual start, restart or replacement resets the crash count.
A failed spawn uses a retry and does not increase the count of completed restarts.

Init accepts one change at a time on `/proc/svc`. While the worker reads a file, waits for a device or ends a task,
the main loop answers status reads and supervises unrelated processes. Another change gets `kErrBusy`.
Use a synchronous write to see the result. With `kServeWriteMode` the kernel marks synchronous writes
with `kIpcFlagWaitReply`, so init can check that the client still waits before it starts a replacement.
Posted writes have no waiting client. Both have a 25 s work budget, leaving time before the 30 s IPC limit
for cleanup. Recovery after a failed switch can outlive the client.

For `load`, the kernel first creates a stopped task from the complete image. A rejected ELF leaves the old
task running. After stopping the old task, init binds any assigned PCI function and continues the candidate.
It waits up to 10 s for the candidate to own the expected endpoint. For example, net-srv must own
`/dev/net` and a GPU server must own its own card path. `kWaitPeek | kWaitNoHang` takes an optional
path in addr and len and reports a match in
`kCqeFlagServing` without collecting an exit. The same check applies to manual starts and restarts.
Resident programs without a registered path must stay alive for 100 ms. This checks liveness only.
During automatic recovery, init polls readiness without blocking. A server still missing its path after
10 s shows `unready` and cannot unblock clients until its path appears.
A failed activation stops the candidate and relaunches the previous image. Init keeps the last successful
image in memory for crash recovery and rollback, shared by the instances of a group load. Each instance
switches separately. A group stops at the first error and earlier successful switches remain in effect.
The final kexec device shutdown and jump still run exclusively on the main thread.

Run `scripts/test-init.sh` after building the interactive x86_64 test image. The test uses snapshot
disks, including a rate-limited disk for the timeout and concurrent supervision checks. It also tests
the shell builtin, permission failures, client recovery and a replacement serving the wrong path.

## blk-srv started again

- `init` starts a core service that ended with an error again after 50 ms, twice as long with each further end up to 1 s, at most 5 times;
  a service that ran for 60 s starts its count anew. Each start goes to the kernel log:
  `[init] blk-srv #2 ended with 9, started again as #20 after 50 ms (1 of 5)`, and the last `[init] blk-srv ended 6 times, not started again`.
  `init` looks at the core services at least once a second while it waits for requests. From a shell with kCapSuper, `echo restart blk-srv > /proc/svc` ends and
  starts it at once. `/proc/svc` lists only services that run: when another task took the exit status of one (a test that kills
  and starts tmpfs-srv itself), init drops it and logs `[init] tmpfs-srv #4 ended, another task took its exit status`.
- Clients of blk-srv keep their descriptor with `usr::BlkLink` (`user/common/blk_link.h`): ext2-srv (ext2, ext3, ext4), btrfs-srv, fat-srv
  (FAT, exFAT), hfs-srv, iso9660-srv, squashfs-srv, udf-srv, and the mkfs and fsck programs (`usr::BlockDev`). A request that fails with
  `kErrReset` (the server ended) or `kErrInval` (no server of the path yet) opens the path again every 50 ms for up to 30 s, and `kDup2` puts
  the new descriptor at the old number. The message `[blk] /dev/blk0p2: new server, writing 659 writes again` tells it.
- blk-srv acknowledges writes of up to 4 KiB from its write-back cache, which ends with it. A writer therefore keeps a copy of each write that
  was acknowledged since its last successful flush. After the reconnect it writes them again and flushes, and only then repeats the request that
  failed. A flush in progress thus returns only once the writes before it are on the disk again, and a read in progress sees them. When the
  copies exceed 4 MiB (`BlkLink::kLogLimit`), the link flushes by itself and drops them, so the bound does not depend on the size of the
  cache of blk-srv. A server that ends again during the replay gets the whole copy anew; after 16 servers for one request it fails.
- Kernel swap on a block device with a swap header waits for the next blk-srv, which init hands over with `kSwapReattach`; swapfiles and
  areas without a header end with their server ([memory-management.md](memory-management.md), `swap_on_service_close()` in `kern/swap.cc`).
- Not covered: cdda-srv, `cdburn`, `bench_disk` and `vrtl` keep plain descriptors.
- Tests: in `scripts/test-ext4-journal.cc` the volumes `ext4-blk-srv-ends`, `ext4-4k-blk-srv-ends` and `ext2-blk-srv-ends` end blk-srv after
  random requests, also in the flush after a commit block, in other flushes and again during the replay, and lose the writes since the last
  flush, all of them or the newer ones; the files, the states the requests allow, and `e2fsck` must agree. Without the replay these fail.
  `scripts/test-blk-restart.sh` (x86_64, `INTERACTIVE=1` test image) kills blk-srv with `echo kill blk-srv > /proc/svc` while `blkload`
  (`tests/blkload.cc`) writes and checks a pattern in files or, through `BlockDev`, on a second disk, also twice at once and during an
  `fsync` of every 4 KiB; the files are checked again after a reboot, and `e2fsck` on the host. Without the replay `/b1` and the disk differ.
