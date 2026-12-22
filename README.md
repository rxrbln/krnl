# krnl

A minimal, portable, **multi-server, multi-kernel** operating system written in freestanding C++ (no exceptions, no RTTI) with Plan 9-style namespaces and batched `io_uring`-style ring IPC.

## Design Principles

- **Minimal TCB:** Keep kernel responsibilities strictly limited to address spaces, scheduling, capability enforcement, IRQ/MMIO delegation, and IPC.
- **No Legacy Bloat:** Expose one clean, canonical interface per subsystem rather than duplicating compatibility shims (e.g., ALSA-style `/dev/snd/pcmC<N>D0p` + `/dev/snd/controlC<N>` without legacy OSS aliases).
- **Per-ISA Portability:** A single microkernel (`libkern.a`) compiles once per ISA and links against board-specific HALs through a fixed-width, word-size-agnostic ABI (`hal::HalOps`, `hal::BootInfo`).
- **Capability Security:** Isolated user-space servers with kernel-enforced capability FDs (`OpCode::kCap`), monotonic privilege attenuation, and per-process private namespaces (`bind`/`mount`).

## Architecture

- **Pre-Loaded HAL:** A thin, platform-specific HAL runs at the same privilege level as the microkernel with zero trap overhead, normalizing boot memory maps, CPU/NUMA topology, IRQ controllers, timers, and IPIs.
- **Higher-Half Microkernel (`kern`):** Runs in upper virtual memory with NULL-page guards, per-process address spaces, dynamic ELF loading, multiplexed waits (`kPoll`), and user-process debugging.
- **Multi-Kernel SMP:** Each core runs a local kernel instance coordinating over lock-free cross-core IPIs rather than globally locked shared kernel state.
- **Batched Ring IPC:** User processes and servers communicate through lock-free shared-memory Submission/Completion Queue rings (`Sqe`/`Cqe`), supporting synchronous wrappers as well as zero-copy batched I/O.
- **Plan 9-Style Multi-Server User Space:** Drivers, filesystems, networking, graphics, and platform services run as unprivileged servers mounted into a unified file hierarchy (`/dev`, `/net`, `/proc`, `/ext2`, `/tmp`, `/boot`).

## Supported Architectures

| `ARCH` | Platforms & Boot | Virtual Memory | Quick Run |
| :--- | :--- | :--- | :--- |
| `x86_64` | UEFI (`BOOTX64.EFI`), Linux `bzImage`, ACPI | 4-level paging, higher-half direct map, NULL guard | `make ARCH=x86_64 run` |
| `x86` | PC BIOS (Multiboot), 8259A/APIC, PCI | Higher-half (`0xC0000000`), `PD[0]` free for VM86 | `make ARCH=x86 run` |
| `aarch64` | QEMU `virt`, PINE A64+ (PSCI, GICv2/v3) | Higher-half `TTBR1`, pure user `TTBR0` | `make ARCH=aarch64 run` |
| `arm` | QEMU `virt` (Cortex-A15, GICv2), Raspberry Pi Zero (`raspi0`, BCM2835 ARM1176JZF-S) | Higher-half `TTBR1` (`0xC0000000`), `TTBR0` (`TTBCR.N=2`, ASID-tagged) | `make ARCH=arm [PLATFORM=raspi0] run` |
| `riscv64` | QEMU `virt`, StarFive VisionFive 2 (OpenSBI) | Higher-half Sv48/Sv39 (`0xFFFFFFFF80000000`) | `make ARCH=riscv64 run` |
| `ppc` | Apple PowerBook / Mac99 G4 (OF3, GRUB2) | Higher-half (`0xC0000000` BAT + Hashed PT) | `make ARCH=ppc run` |
| `ppc64` | PowerMac G5 / Mac99 970, POWER8 `pseries` (PAPR) | 64-bit Book-S Hashed PT / SLB (PAPR HPT on `pseries`) | `make ARCH=ppc64 [PLATFORM=pseries] run` |
| `ppc64le` | POWER8 `pseries` (PAPR, ELFv2 little-endian) | 64-bit Book-S PAPR HPT / SLB (LE exceptions) | `make ARCH=ppc64le run` |
| `mips64` | SGI O2 IP32 (RM5200 / R10000, ARCS, GXemul) | `KSEG0` kernel, ASID-tagged `XUSEG` | `make ARCH=mips64 run` |
| `sparc64` | UltraSPARC `sun4u` (OpenBIOS) | Software-managed TLB, sun4u MMU | `make ARCH=sparc64 run` |

On `riscv64`, krnl preserves all 32 vector registers and vector control state across scheduling, `fork`, and signal delivery (requiring `v` in `riscv,isa-extensions` on all enabled harts and uniform VLEN 128–1024 bits; exercise with `EXT2_TOOLS=rvvtest` under QEMU `-cpu rv64,v=true,vlen=256`).

## Subsystems

- **Graphics, 3D & Compositing:** User-space `gpu-srv` with drivers for AMD (RDNA 2/3, GCN), Intel (Gen6, DG1/Xe), NVIDIA (Tesla, Fermi), VirGL, and software rasterization; native OpenGL and Vulkan stacks with an in-tree shader compiler; cross-process capability-backed shared GEM BOs; and the `wm-srv` compositing window manager with fullscreen direct scanout.
- **Virtualization & IOMMU:** Unified capability-based VM interface (`OpCode::kVm`) spanning `x86` VM86 (1 MiB + HMA), `x86_64` AMD SVM + NPT, and Intel VT-x + EPT (Unrestricted Guest plus transparent guest-VM86 real-mode fallback on pre-Westmere CPUs), alongside an AMD-Vi IOMMU driver (`IVRS`, 4-level I/O page tables, `/proc/iommu`).
- **Storage & Filesystems:** User-space block drivers for NVMe, AHCI, PATA, SCSI, VirtIO-blk, USB MSC/UAS, and SD/MMC; ext2/ext4, FAT, tmpfs, and NFS filesystems with write-back caching and firmware loading.
- **Networking & Wireless:** Plan 9 `/net` stack (IPv4/IPv6, TCP, UDP, ICMP, DHCP, DNS) with drivers for VirtIO-net, e1000, RTL8111/8126/8139, SunGEM, tg3, USB NCM/ECM/RNDIS, Wi-Fi (ath9k, Orinoco/AirPort), and PCMCIA/CardBus (Yenta).
- **Peripherals & Platform:** USB host controllers (UHCI, OHCI, EHCI with HS isochronous, xHCI), HID input, UVC camera service (`uvc-srv`), Bluetooth (`bt-srv`), ALSA-style audio (`snd-srv`), I2C/hwmon, ACPI AML interpreter, and CPU idle states (`/proc/cpuidle`).
- **Userland:** Interactive Plan 9 shell (`sh`), native [Rivr utilities](docs/rivr-utilities.md), job control and pipelines, `/proc` introspection, and a fault-recovering capability supervisor.

## Building & Testing

```sh
make test                      # Host unit tests + multi-arch smoke suite
make ARCH=x86 test-rivr        # Guest utilities, including POSIX cases when supplied by Rivr
make ARCH=x86_64 run-sh        # Interactive shell over serial console
make ARCH=aarch64 PLATFORM=pine-a64-plus  # Board-specific image build
```

- **OpenGL & Vulkan:** Run `make test-gl-lists` / `make test-glgears`, `python3 scripts/test-glgears.py [--virgl]`, or `glgears --verify` in-guest. See [docs/glgears.md](docs/glgears.md), [docs/piglit.md](docs/piglit.md), and [docs/vulkan-conformance.md](docs/vulkan-conformance.md).
- **Bare-Metal & Lab Testing:** See [docs/hardware-testing.md](docs/hardware-testing.md) for worktrees, netboot/deployment, and serial console workflows.

## Documentation

- **Core:** [Memory Management](docs/memory-management.md) · [Scheduling](docs/scheduling.md) · [Poll / Multiplexed I/O](docs/poll.md) · [Power Management](docs/power-management.md) · [ACPI](docs/acpi.md) · [Debugging](docs/debugging.md) · [Coding Style](docs/coding-style.md)
- **Subsystems:** [Device Model](docs/device-model.md) · [Networking](docs/networking.md) · [GPU 3D Interface](docs/gpu-3d-interface.md) · [GPU Shared Memory](docs/gpu-shared-memory.md) · [Rivr Utilities](docs/rivr-utilities.md)
- **Boards:** [VisionFive 2](docs/visionfive2.md) · [PINE A64+](docs/pine-a64-plus.md) · [Hardware Testing](docs/hardware-testing.md)
