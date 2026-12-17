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
- Writing `bind <bus>:<slot>.<func> <driver>` to `/dev/pci` (requiring `kCapSuper` or `kCapServer`) enables PCI Bus Master + I/O/MEM decode in the device's Command register and records the bound driver name.
- When the driver process of a function ends, the kernel clears the Bus Master bit. For devices that ignore it, the driver calls `kDevMap` op `kDevMapPciDmaKeep` with 1 once it has stopped what an earlier driver left running, and with 0 once it has stopped the device itself. If it ends in between, its DMA memory (`kDmaAlloc` buffers, pinned and contiguous SHM) stays allocated until the next driver of the function calls the op, so a series of crashes keeps the memory of one driver only. `/dev/pci` shows the amount as `kept_kib=`.
- **Platform / Non-PCI Buses (`/dev/bus`):** Exports non-PCI hardware (e.g., VirtIO-MMIO on `riscv64`/`aarch64`, console UARTs, SGI MACE/IOC3) using the same uniform discovery model.

## 2. User-Space Device Manager (`devmgr`)
- Spawned by `init` at boot with server capabilities.
- Reads `/dev/pci`, decodes each device's `vendor:device` and `class:subclass`, and matches it against a declarative driver table (exact `vendor:device` match first, then `class:subclass` fallback):
  - `1af4:1001` / `1af4:1042` (`virtio-blk`), `8086:7010` (`piix3-ide`), `8086:2922` (`ich9-ahci`), `1b36:0010` (`qemu-nvme`) → `blk-srv`
  - `1af4:1000` / `1af4:1041` (`virtio-net`), `8086:100e` (`intel-e1000`), `10ec:8139` (`rtl8139`), `106b:0021` (`apple-sungem`), `14e4:1682` (`tg3`) → `net-srv`
  - `1234:1111` (`qemu-vga`), `1af4:1050` (`virtio-gpu`) → `gpu-srv`
  - `106b:0022` (`keylargo-macio`) → `macio`
- Binds active drivers via `/dev/pci` (enabling Bus Master + BAR decode) and serves `/dev/drivers` for live inspection of every discovered device, its matched driver, and binding status (`bound`, `available`, `unmatched`).

### Boot devices and isolated driver tests

On PCI systems, `net-srv` binds every NIC and `blk-srv` up to two disk controllers they successfully probe. Each binding names the PCI address, service and owner PID. `detach eth1` in `/net/ctl` and `detach blk1` in `/dev/blk0.ctl` hand a device back; a disk that is open stays.

`devmgr` selects an unbound PCI function for `autospawn`. The isolated driver runs with `kCapServer` and obtains access to that function through its PID binding. When the owner exits, the kernel clears both the PID and the driver name. `pcitest` detaches the second NIC and the second AHCI disk for the isolated drivers. On a machine with only the boot controller, it leaves it running and skips the corresponding standalone probe.

Run `bash scripts/test.sh --intel-pci` from the repository root to exercise e1000, Bochs VBE with VirtIO input, ICH9 AHCI and four-core Q35. Set `OVMF` to the x86_64 firmware image when it is installed outside the default QEMU directory. The isolated NIC has a different MAC address from the boot NIC. The isolated AHCI controller uses a copy of the disk image. This lets each driver program its own hardware queues while the boot services continue to serve clients.

### USB devices

`usb-srv` (`usb/usb-srv/`) owns all USB host controllers, PCI class `0c:03`. It enumerates root ports and hubs, notices devices that come and go, and lends interfaces to the class drivers in the other services. One controller can therefore serve a keyboard, a disk, an Ethernet adapter and a sound card at the same time. `init` starts it if `/dev/pci` lists a controller; `/dev/usb` appears once the devices present at boot are enumerated.

| File | Use |
|------|-----|
| `/dev/usb/devices` | one line per device: `<controller>-<port>[.<port>...] id= <vendor>:<product> <speed> cfg=<selected>/<number> if=<interface>:<service>,...` |
| `/dev/usb/ctl` | protocol of the class drivers (`include/abi/usb.h`), uid 0 only; every open file is a client |

A client claims the interfaces it uses. Pipes, class requests and requests that change a device need a claim, reading descriptors does not, and only the service selects addresses and configurations. Interfaces and pipes are given back when the file is closed, also by the end of the process.

Requests and control transfers are writes that wait for the reply. Bulk, interrupt and isochronous transfers go through a ring in shared memory, one per pipe, together with the buffers the controller reads and writes, so data is not copied between the processes:

1. The client queues transfers in the ring. It notifies the service only while `UsbEvents::idle` says that the service sleeps.
2. The service checks each entry once, against its own copy, and passes it to the controller. The controller's descriptors are not visible to the client.
3. On completion the service fills in length and status, changes the event word of the client and wakes it. `kIpcRecvWakeFutex` lets a service wait for that word and for its own clients at once.

`usb/core/usb_client.cc` presents a device of the service as a `UsbHcd`, the interface of the host controller drivers (`usb/hcd/`), so `usb_pipe_*()` works in both places. After a restart of `usb-srv` its clients have to be restarted, too.

| Device | Service | Controllers |
|--------|---------|-------------|
| HID keyboards, mice, tablets, touch screens, pens | `hid-srv` | UHCI, OHCI, EHCI, xHCI |
| Mass storage with 512-byte sectors | `blk-srv`, at boot only | UHCI, OHCI, EHCI, xHCI |
| Audio | `snd-srv`, started at boot when there is a PCI sound controller | UHCI, OHCI, xHCI |
| Ethernet: CDC NCM (`usb-ncm`), CDC ECM (`usb-ecm`), RNDIS (`usb-rndis`) | `net-srv` | UHCI, OHCI, EHCI, xHCI |

`hid-srv` serves every HID interface of every device. `hid/core/hid_report.cc` parses the report descriptor and `hid/core/hid_input.cc` turns reports into events; neither depends on USB. A device without a usable descriptor runs in the boot protocol, described by a built-in descriptor.

| Reports | Events |
|---------|--------|
| Keyboard, keypad, consumer and system control keys | `/dev/kbd`: Set-1 scancodes, Linux key codes for keys without one |
| Mouse: buttons, motion, wheel, tilt | `/dev/mouse`: `kBtn`, `kRel` |
| Tablet, touch screen, pen | `/dev/mouse`: `kAbs` on a scale of 0..65535; the first finger or the tip is the left button, the barrel switch the right one |
| Touchpad | works as a mouse, the mode it starts in; gestures are not implemented |

`scripts/test-hid-report.cc` tests the parser on the host and takes a file with further descriptors. `scripts/usb-hid-device.cc` emulates a composite input device for QEMU.

For Ethernet, enumeration reads every configuration of a device and selects the best network function: NCM before ECM before RNDIS. A function that fails to start leaves the choice to the next kind. Realtek RTL8152/RTL8153 adapters need this: their first configuration is vendor specific and a later one is ECM.

`net-srv` takes every USB adapter, also those plugged in later, and waits for `usb-srv` at boot only if it finds no other NIC. `net=usb` on the kernel command line (x86 and x86_64) puts USB adapters first, `net=usb-ncm`, `net=usb-ecm` and `net=usb-rndis` also allow only that driver (`docs/networking.md`). The isolated drivers `usb-ncm-drv`, `usb-ecm-drv` and `usb-rndis-drv` serve an adapter that no service uses as `/dev/etherN`: `echo detach eth1 > /net/ctl`, `echo spawn usb usb-ecm-drv > /dev/drivers`, `echo scan > /net/ctl`.

The three drivers share one engine (`net/drivers/usb-net.cc`: transfer queues, notifications, link state) and differ in how they set a function up and pack frames into transfers:

| Driver | Transfer | Setup |
|--------|----------|-------|
| `usb-ecm` | one frame; a transfer that fills its last packet is followed by an empty one | packet filter |
| `usb-ncm` | NTB16 block with many frames, up to 16 KiB, aligned as the device asks | NTB parameters, input size, CRC and datagram size |
| `usb-rndis` | packet messages, several per transfer if the device allows it | initialize, query and set messages; later status messages and keepalives |

Frames leave at once while fewer than two transfers are under way. Behind those they are collected, and the next transfer takes all that fit.

`scripts/usb-net-device.cc` emulates such adapters for QEMU's `usb-redir` and reports every message of the host that breaks the protocol. `scripts/test.sh` uses it if `QEMU_REDIR` names a QEMU (i386 or x86_64) built with `--enable-usb-redir`, and otherwise reports these tests as skipped.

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
  the same path.
- A descriptor with a fid (`kServePrefix`, `kServeOpenNotify`) ends with its server, as fids mean nothing to the next one.
  Once there is one, reads and writes fail with `kErrReset`; closing it tells the new server nothing. Open the file again.
- `kIpcRecvAny` hands out the messages of all endpoints of a server in the order of arrival. A read of one file thus
  sees what the same program wrote to another file of the server before, also when it did not wait for the write.
- Test: `libctest serve`, part of the shell's `libctest` (`[sh] server_descriptors OK`). It needs the right to run servers.
