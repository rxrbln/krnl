# krnl Coding Style

## File Headers
Every source, header, assembly, linker script, rivr, build, and script file begins with a 3-line header containing a one-line title describing the file's main function, the copyright notice, and the SPDX license identifier, followed by a blank line:
```cpp
// <One-line title describing the main function of the file>
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
```
Use `#` comments for `Makefile` and shell scripts (placed immediately after the `#!/...` shebang), and `/* ... */` comments for `.S` assembly files and `.ld` linker scripts.

## Language & Portability
- **Freestanding C++20**: Compiled with `-ffreestanding -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -fno-c++-static-destructors -Wall -Wextra -Werror`.
- **Globals**: no destructor runs for any global or static, so a global may hold a dynamic container (`constinit gpu::Vec<T>`); nothing registers with `atexit`.
- **Fixed-width types**: Use explicit fixed-width types (`uint8_t`, `uint16_t`, `uint32_t`, `uint64_t`, `int32_t`, `uintptr_t`, `size_t`, `ssize_t`) so 32-bit and 64-bit targets share identical ABI layouts.
- **Floating point**:
  - Kernel (`kern/`) and HAL (`hal/`) are strictly soft-float / no-FP.
  - User space (`user/`, `gpu/`, `blk/`, `net/`, `fs/`, `hid/`, `srv/`) uses hardware floating-point (`float`/`double`, `user/common/math.h`) with per-task FPU/SIMD context save/restore in every HAL.
- **User-space APIs**:
  - Normal user utilities and examples use the POSIX C API (`include/libc/*`, `libc.a`), including batched `readfile()`/`writefile()` for small/attribute file I/O.
  - System servers and hardware drivers may use `abi::IoRing` (`user/common/ring_client.h`) directly for zero-copy SHM rings and IPC.

## Byte Order (Big-Endian Support)
Every component (kernel, HAL, servers, libraries and all drivers, including GPU drivers, gpu-srv, GL/VK and the shader compilers) should work on big-endian systems as well as little-endian ones. Four of the eight targets (`ppc`, `ppc64`, `mips64`, `sparc64`) are big-endian, and the same PCI devices (GPUs, NICs, storage) are used on both.
- **Data with a defined byte order should be converted at the boundary**, not assumed to match the CPU. This covers device registers, DMA descriptors and rings, GPU command/push buffers, shader binaries, vertex/index/uniform buffers and texel data in device memory, PCI config space, firmware tables (VBIOS, ACPI, device trees), on-disk and network formats.
- **Code should use the global helpers in `include/abi/endian.h`** (`cpu_to_le32`/`le32_to_cpu`, `cpu_to_be32`/`be32_to_cpu`, the 16/64-bit forms, `rd_le16`/`rd_le32` for unaligned byte streams), with no open-coded byte fiddling: no hand-written shifts and masks to assemble or split ordered words, and no local byte-swap macros or functions. A missing conversion should be added to `endian.h` for everyone.
- **Byte buffers should not be reinterpreted as wider types, nor structs copied to devices as raw memory,** when the layout has a defined byte order; the words should be built explicitly. `memcpy` is fine only for data already in the target's byte order (e.g. a byte stream or an image whose format is defined per byte).
- **Register access should go through the driver/HAL MMIO accessors**, which own any swapping for the platform; drivers should not dereference raw register pointers. A device with a hardware byte-swap mode (aperture or surface swapping) should have it configured explicitly by its driver and documented, not left at a default that happens to match one CPU.
- **Pixel and vertex formats should state whether they are defined per byte in memory or as a packed native integer**, and conversions (GL/VK client data, pipe formats, scanout) should follow that definition on both byte orders.
- **Process-local data and IPC between tasks on the same machine use native order**; anything that leaves the machine or persists should have a fixed order.
- **Verification**: all eight architectures should build with zero warnings, checked in turn and not for each change (see Git Workflow); host tests and tools should avoid byte-order assumptions so they can also run on a big-endian host or emulator.

## Declarations & Formatting
- **Group consecutive identical-type variable initializations on one line** when clear and readable (scalar types; avoid mixing pointer declarators like `T* a, b;` where `*` binds to the declarator):
  ```cpp
  // Prefer:
  uint64_t lines = 0, words = 0, bytes = 0;
  uint32_t lo = 0, hi = 0;

  // Avoid:
  uint64_t lines = 0;
  uint64_t words = 0;
  uint64_t bytes = 0;
  ```
- **Indentation**: 4 spaces, no tabs (except Makefiles).
- **Braces & control flow**: K&R opening braces on the same line; single-line `if (...) return ...;` / `break;` / `continue;` allowed for concise guards.
- **Constants & namespaces**: Prefer `constexpr` over `#define` in C++ code; keep file-local helpers in anonymous `namespace { ... }`.
- **Zero warnings**: All 8 architectures (`riscv64`, `aarch64`, `x86`, `x86_64`, `ppc`, `ppc64`, `mips64`, `sparc64`) must compile cleanly with `-Wall -Wextra -Werror`.

## Memory, Buffers & Dynamic Scaling
- **Avoid statically sized buffers**: Do not bake large fixed-size arrays (e.g. static `.bss` ring buffers, socket/RPC buffers, caches, or formatted-string scratch buffers) into the kernel, servers, or drivers.
- **Scale dynamically to system resources & hardware capabilities**: Size DMA/descriptor rings, I/O windows, block/page caches, and SHM/socket buffers dynamically at runtime using `kMap` / `kDmaAlloc` / `kShmCreate` (or `kern::String` / dynamic allocators) based on available system RAM, `user_vsize`, and queried hardware capabilities (e.g., NIC/NVMe/VirtIO/AHCI queue depths, maximum transfer sizes, and negotiated protocol limits) rather than hardcoded compile-time constants.

## GPU Data Paths (Zero Copy)
Project goal, decided by the maintainer on 2026-12-17. The plan and its steps are in `docs/gpu-shared-memory.md`.
- **Avoid expensive copies**: GPU drivers, gpu-srv, libGL and libvk should not copy bulk data with the CPU wherever the hardware can fetch it. One copy made by the GPU (DMA) is preferred to one made by the CPU.
- **No double shadow copies**: the same data should not be held in the program, in the library and in gpu-srv at once. Where a copy is still needed, only its changed ranges move, and the code says what would make the copy unnecessary.
- **Long-term target is zero copy**: the GPU reads and writes the pages of the program through its own page tables (GTT, GART, PPGTT, channel VM), or DMAs straight from and to them. New interfaces should not stand in the way of that: pass handles, offsets and fences, not data.
- **Safety comes first**: pages stay held until the fence of their last use has passed, also when the program ends or the GPU is reset. What gpu-srv checks, it copies before checking; commands, descriptors and shaders never come from memory that the program can still write.
- **Measure**: changes of upload, streaming and read paths are checked with `glbench`.
- **Fastest native layout and features by default** (maintainer, 2026-12-17): drivers use the hardware's native tiling (macro/2D tiling, block-linear, X/Y/Tile4) for textures, render targets and depth buffers, and the fastest formats and features the hardware has (compression such as CMASK/HiZ, native formats over converted ones) throughout the stack. Linear layouts and simpler paths stay as fallbacks for cases the hardware cannot do, or as a debug switch to compare, never as the default.

## Git Workflow
- **Always develop in an isolated `git worktree`**: Create a dedicated worktree and branch (`git worktree add -b <topic> ../krnl-<topic> main`) for every task so the primary checkout (`main`) stays clean and concurrent peer agents never collide.
- **Verify, merge to `main`, and clean up**: Build and test inside the worktree, commit cleanly on the topic branch, merge into `main` once verified, and remove the temporary worktree and merged branch (`git worktree remove` / `git branch -d`) so stale build trees do not accumulate on disk.
- **Run only tests that cover the change**: Compute is scarce and shared by all agents. Run the affected test on one architecture, others only for code that depends on them, and never repeat a passed run on the same code. The whole suite is for large changes to the kernel, libc or HAL.
- **Two architectures at most for GPU work**: Build and test changes for modern, current and last generation GPUs on `x86_64` and at most one other architecture. Take a different RISC in turn (`ppc64`, `riscv64`, `aarch64`, then the others), so that all get covered over time. Do not build or test all of them for each change.
- **No whole suite for minor merges without conflicts**: When `main` moved after the branch was tested, rebase or merge, build, and merge into `main`. Repeat tests only after conflicts or when both sides changed the same code, and then only those that cover it.
