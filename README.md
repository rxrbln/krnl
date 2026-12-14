# krnl

A high-performance, **multi-server, multi-kernel** operating system focused on **minimalism, portability, and security**.

## Goals

- **Minimalism:** Keep the trusted computing base (TCB) as small and auditable as possible.
- **No Legacy Bloat:** Do not add redundant backward-compatibility aliases or old-fashioned compatibility shims; expose one clean, canonical interface per subsystem (e.g., ALSA-style multi-card `/dev/snd/pcmC<N>D0p` + `/dev/snd/controlC<N>` + `/dev/snd/seq` rather than duplicating legacy OSS `/dev/dsp` + `/dev/mixer`).
- **Portability:** Run a single microkernel per ISA across widely varying hardware platforms—from modern RISC-V, ARM64, and x86_64 machines to classic workstation architectures such as SGI MIPS.
- **Security:** Enforce strong isolation via capability-based IPC and isolated user-space servers.
- **Performance:** Zero-overhead HAL invocation, fast register-passing IPC, and lock-free/shared-nothing multi-kernel scaling across cores.

## Architecture

### 1. Pre-loaded HAL (Hardware Abstraction Layer)
A thin, board- and platform-specific HAL is pre-loaded at boot and runs at the **same privilege level** as the microkernel. Because it shares the microkernel's privilege level, the microkernel calls into it directly (with zero trap/mode-switch overhead) through a small, stable interface.

The HAL normalizes hardware and boot-time platform variations so the microkernel remains platform-agnostic:

- **x86 / x86_64:** PC BIOS vs. UEFI boot, interrupt controllers, and platform discovery
- **SGI MIPS:** IP27, IP30, IP32 bus, topology, and IRQ controller variants
- **ARM / RISC-V:** SoC-specific IRQ controllers, pinctrl, timers, and boot environments

Responsibilities kept in the HAL are strictly minimal:
- Boot-time memory map and CPU/NUMA topology normalization
- Low-level IRQ controller masking, routing, and acknowledgement
- Timers and inter-processor interrupts (IPIs)
- Minimal early platform hooks (e.g., early console / unavoidable boot-time pinctrl or bus quirks)

### 2. Microkernel (`kern`)
A minimal, ISA-specific microkernel built on top of the HAL contract. It provides:
- Address space and memory protection primitives
- Thread/execution contexts and scheduling
- Capability-based, fast-path IPC
- IRQ and MMIO delegation to user-space servers

### 3. Multi-Kernel Model
Rather than sharing mutable kernel data structures across CPUs with global locks, each core runs a local kernel instance that coordinates with other cores through explicit message passing over the HAL's IPI/messaging transport.

### 4. Multi-Server User Space & Uniform Plan 9-Style API
Device drivers, filesystems, networking, and higher-level platform services run as unprivileged, isolated user-space servers. Resources are exposed through a uniform, Plan 9-inspired file/namespace interface (`open`, `read`, `write`, `close`, `stat`, `bind`/`mount`) rather than ad-hoc syscall proliferation (e.g., `/dev/cons`, `/dev/ticks`).

### 5. Batched `io_uring`-Style IPC
To avoid per-operation trap and context-switch overhead, user processes communicate with their local kernel instance (and peer servers) over lock-free shared-memory **Submission Queue (SQ)** and **Completion Queue (CQ)** rings:

- Multiple `open`/`read`/`write`/`close` operations are queued as fixed-width **SQEs** and submitted with a single `ring_enter` doorbell (or polled without trapping under high load).
- Completions are returned asynchronously as **CQEs**, matching requests via `user_data`.
- Standard synchronous `open`/`read`/`write`/`close` wrappers sit directly on top of the ring, while high-throughput servers can batch operations and use registered zero-copy buffers directly.
- Fixed-width ring structures (`Sqe`, `Cqe`) keep the binary ABI identical across 32-bit and 64-bit targets.

## Implementation & Targets

See [Rivr utilities on krnl](docs/rivr-utilities.md) for the native command list, build instructions, guest tests and remaining platform limits.

- **Language:** Lightweight (embedded / freestanding) C++ — no exceptions, no RTTI, and no dynamic runtime dependencies, leveraging strong types, `constexpr`, and zero-overhead abstractions. See [docs/coding-style.md](docs/coding-style.md) for coding conventions.
- **Current Bring-Up Targets:**
  - `riscv64` / `qemu-virt` (OpenSBI, 2-core SMP via SBI HSM/IPI + Core 1 U-mode, Sv39 paging, user-space 16550A UART TX/RX + VirtIO-MMIO v2 blk & net RX/TX ARP/IPv4/UDP DMA): `make ARCH=riscv64 run`
  - `aarch64` / `qemu-virt` (2-core SMP via PSCI/GICv2 SGI + Core 1 U-mode, 39-bit paging, user-space PL011 UART TX/RX + VirtIO-MMIO v2 blk & net RX/TX ARP/IPv4/UDP DMA): `make ARCH=aarch64 run`
  - `x86` (32-bit `i386`) / `pc-bios` (Multiboot, GDT/TSS, per-process paging, 8259A PIC, 8253/8254 PIT, PCI bus discovery, user-space COM1 + VirtIO-PCI legacy blk & net RX/TX ARP/IPv4/UDP DMA): `make ARCH=x86 run`
  - `x86_64` / `efi` (UEFI `BOOTX64.EFI` via OVMF, `ExitBootServices`, 64-bit GDT/TSS, 4-level paging, PCI bus discovery, user-space COM1 + VirtIO-PCI legacy blk & net RX/TX ARP/IPv4/UDP DMA): `make ARCH=x86_64 run`
  - `ppc` (32-bit big-endian PowerPC G4) / `mac99` (OpenBIOS, Book-S BAT + 64 KiB Hashed Page Table + Segment Register VSID aspaces, Decrementer timer, user-space KeyLargo ESCC Z8530 UART TX/RX, CUDA poweroff): `make ARCH=ppc run`
  - `mips64` (64-bit big-endian MIPS IV RM5200 or R10000) / `sgi-ip32` (SGI O2 ARCS SPB memory discovery, software-managed XTLB/TLB refill with ASID-tagged 64-bit `XUSEG` aspaces, `CP0_Count`/`CP0_Compare` `IP7` timer, user-space MACE ISA 16550A UART TX/RX, ARCS `PowerDown`, tested in GXemul): `make ARCH=mips64 run`
- **CPU idle:** Run `make ARCH=x86 run-sh` (or substitute another target) and leave the shell at its prompt. Host CPU use should drop while `ticks` continues advancing. Try `sleep 50` and `sigtest` to check timer and alarm wakeups. PowerPC and MIPS64 sample serial input on timer ticks.
  - GXemul uses `-C RM5200 -I 50000000` so the timer can wake the CPU from `WAIT`. To test the original R10000, use `make ARCH=mips64 GXEMULFLAGS="-E sgi -e ip32 -C R10000 -M 64 -q" run-sh`. That model lacks `WAIT` and polls the timer while idle.
- **Automated Smoke Test & Interactive Shell:** `make test` runs all six targets (QEMU + GXemul), and `make ARCH=riscv64 run-sh` (or `INTERACTIVE=1`) launches the interactive Plan 9 shell REPL over IRQ-driven UART RX. Verified features: PMM (single, contiguous DMA, and lock-free Core 1 per-core PMM cache), reference-counted SHM (`kShmUnmap` + auto-release on reap) & `/proc/meminfo` (`free`), ELF loading & dynamic ELF execution from memory/disk (`kSpawnElfBuf`, `cp`, `exec /fs/bin/...`, standalone `/fs/bin/wc` + `sh` `PATH` lookup), per-process address spaces with `aspace_destroy` + `kUnmap` PMM page reclamation, 2-core multi-kernel SMP scheduler on Core 1 hosting `tmpfs-srv` over lock-free cross-core IPI IPC + dynamic `kSpawnCore1` & cross-core `kWait`, server-priority IPC scheduling, per-task CPU/switch/fd accounting (`/proc/top`, `top`, `/proc/<pid>/fds`, `kYield`), multiplexed I/O (`kPoll`), event-driven IPC & blocking pipe wakeups, user fault isolation, least-privilege capability-delegating supervisor (`kCapSuper`, `kKill`, `kWaitAny`, `audit`, automatic fault-crash watchdog recovery for `tmpfs-srv`), per-process Plan 9 private namespaces (`kBind`), per-process `cwd` (`kChdir`, `/proc/cwd`, `cd`/`pwd`/`ls`, relative paths), longest-prefix mount routing (`kServe`), virtual directory listings (`ls /`, `/proc`, `/dev`, `/net`, `/tmp`, `/etc`, `/boot`), `/proc/mounts` (`mounts`), `/proc/ps`, `/proc/<pid>/status`, `/dev/bus` device registry, monotonic `/dev/time` & non-busy `kSleep`, `kSpawn`/`kWait` with monotonic capability attenuation (`kCapSuper`/`kCapSpawn`/`kCapBind`/`kSpawnNoCaps`/`kSpawnServer`), stdin/stdout pipe inheritance & generic `<cmd> | <cmd> [> <file>]` pipelines + `<cmd> &`/`wait` jobs, `kMap` dynamic heap & freestanding `libusr.a` (`malloc`/`free`/coalesce), anonymous `kPipe`, PLIC/GICv2/8259A-PIC IRQ delegation (`kIrqWait` + shared PCI IRQs), zero-copy SHM IPC, user-space UART (`cons-srv` with IRQ-driven RX line ring buffer + `/dev/consctl`), multi-file USTAR + persistent KPFS v4 direct/single-indirect FS (up to 130 KiB/file) with directory listing, POSIX `mv`/`kRename`, `>>` append (`kOpenAppend`), `/fs/statfs` (`df`), `kStat`/`kMkdir`/`kUnlink`, & LRU block cache (`fs-srv`), IRQ-driven VirtIO-MMIO & VirtIO-PCI block (`blk-srv` + RAM-disk fallback), IRQ-driven VirtIO-MMIO & VirtIO-PCI net with continuous RX ring replenishment, ARP/IPv4/UDP, ICMP ping, real wire UDP DNS with RFC 1035 A-record parsing, `/net/ip`, and Plan 9 `/net/tcp/clone` (real wire IPv4/TCP `PSH+ACK` streams + `announce`/`listen`/`accept` server sockets) & `/net/udp/clone` (`net-srv`), and Plan 9 shell (`sh`).
- **Per-ISA Decoupled Build:** `kern` compiles once per ISA into `build/<arch>/libkern.a` and links against board-specific HALs strictly through `hal::HalOps` and `hal::BootInfo`.
- **32-Bit & Cross-Architecture Portability:** Built from day one with explicit fixed-width types (`uint32_t`, `uint64_t`, `uintptr_t`, `size_t`) and word-size-agnostic HAL/microkernel interfaces so 32-bit targets remain first-class alongside 64-bit targets.

## Native OpenGL gears

See [Running glgears](docs/glgears.md) for the build, headless QEMU checks,
interactive controls and frame statistics. Run `make test-gl-lists` for the
host-only recorder test and `make test-glgears` to exercise the pixel checker.
In the guest, `glgears --verify` checks three deterministic reference frames
and returns a failing exit status on a mismatch. With an interactive x86_64 EFI image built, run
`python3 scripts/test-glgears.py` for the software framebuffer or add
`--virgl` for the virtual 3D driver.

## Prototyping Roadmap

1. Define the minimal **HAL ↔ microkernel** boot handoff and operations table (`hal_ops`), keeping ABI layouts clean for both 32-bit and 64-bit targets.
2. Bring up an initial **`riscv64`** prototype in QEMU (`virt`) to iterate quickly on IPC, scheduling, and multi-kernel messaging.
3. Validate portability early against a contrasting second ISA/platform (e.g., **MIPS64**, **AArch64**, or a **32-bit** target) to ensure platform and word-size assumptions do not leak across the HAL boundary.

## Status

Early architecture and prototyping phase.
