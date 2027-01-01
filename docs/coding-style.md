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

## Alignment of Messages and Shared Memory
`sparc64`, `mips` and older ARM cores trap on misaligned loads that x86 and AArch64 accept. `IpcMsg::data` starts at a
multiple of 8, but a payload at a client-chosen offset (`shm_offset`, `cs_shm_off`, a field after a variable-length part)
may sit anywhere: copy wider fields out with `memcpy`, or refuse misaligned offsets, instead of casting the pointer.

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
- **American English in API names** (maintainer, 2026-12-23): types, functions, constants, fields and options are spelled `color`, `gray`, `center`, `initialize`, not `colour`, `grey`, `centre`, `initialise`.
- **Private members** (maintainer, 2026-12-23): where a data member needs a mark to tell it from locals, parameters and its accessor, it is a leading `_` and a lower-case letter: `_caps` with `caps()`, not `caps_`. Public fields of plain structs have none. The C++ standard reserves such names only in the global namespace, so globals and macros never start with `_`. Older code with a trailing `_` (`kern/`, `hal/`, drivers) changes when its owner works on it.
- **Indentation**: 4 spaces, no tabs (except Makefiles).
- **Braces & control flow**: K&R opening braces on the same line; single-line `if (...) return ...;` / `break;` / `continue;` allowed for concise guards.
- **Kernel command line**: read it with `usr::cmdline_has()` (`user/common/cmdline.h`), not a private `/proc/cmdline` parser. Still open-coded, for their owners to move: `blk/drivers/nvme/driver.cc` (`cmdline_has_token`), `net/drivers/atl1c/driver.cc`, `net/drivers/probe.cc`.
- **Constants & namespaces**: Prefer `constexpr` over `#define` in C++ code; keep file-local helpers in anonymous `namespace { ... }`.
- **Zero warnings**: All 8 architectures (`riscv64`, `aarch64`, `x86`, `x86_64`, `ppc`, `ppc64`, `mips64`, `sparc64`) must compile cleanly with `-Wall -Wextra -Werror`.

## Small Code, Shared Between Components
Decided by the maintainer on 2026-12-17, for the kernel, servers, libraries, compilers and drivers.
- **Design and build minimal code**: Solve the task with the least code that is complete and correct. No layers, options or abstractions without a present use, and no code kept for later. When a change replaces something, the old code goes in the same change.
- **Share instead of copying**: Common algorithms, compiler passes, support code and glue exist once and are used by the drivers of all vendors and by other components. Look for an existing version first, and extend it rather than writing a second one.
- **Globally share standard crypto, compression, hash, and utility libraries** (maintainer, 2026-12-28): Never embed private copies of standard primitives inside a single kernel module, HAL, server, filesystem, driver, or tool. Always reuse and extend the project-wide freestanding libraries:
  - **Cryptography & hashes**: `include/crypto/` (`sha1.h`, `sha256.h`, `sha512.h`, `blake2.h`, `blake2s.h`, `md4.h`, `md5.h`, `hmac.h`, `aes.h`, `aes_modes.h`, `aead.h`, `chacha20.h`, `x25519.h`, `xts.h`, `argon2.h`, `siphash.h`, `rc4.h`, `wipe.h`, etc.) and `user/common/crc32c.h`.
  - **Compression & decompression**: `user/common/compress.h` and `user/common/decompress.h` (zlib/DEFLATE, LZO1X, LZ4, Zstandard, Adler-32, XXH64) shared across filesystems (`btrfs-srv`, `squashfs-srv`), boot loaders (`hal/`), tools (`zstd`), and servers.
  - **Core ABI, text, byte order & containers**: `include/abi/` (`endian.h`, `utf8.h`, `cp437.h`, `fmt.h`, `ring.h`, etc.), `user/common/` (`vec.h`, `sort.h`, `lru_cache.h`, `json.h`, `parse_num.h`, `math.h`, `cmdline.h`, etc.), and `rivr/lib/` for Rivr code.
  - Adding a new standard algorithm (cipher, digest, codec, parser) means placing it directly in the appropriate global library from the start, with host differential tests, and wiring every consumer in the tree to it.
- **Share low-level headers and libraries between user-space servers and tools** (maintainer, 2026-12-28): Because all servers, drivers, and utilities run in user space, never duplicate on-disk layouts, hardware register definitions, protocol framing, or core format/tree/journal/allocator engines between a server and its companion tools. Put on-disk and hardware definitions in shared headers (`include/fs/*.h`, `include/abi/*.h`, `user/common/*.h`, driver/subsystem headers) and reuse the server's core headers directly from tools (e.g. `mkfs.*`, `fsck.*`, `btrfs`, `luks`, `lspci`, `i2c*`, `sensors`, `cpupower`, `wg`, `ifconfig`) so servers and tools always agree on every bit of the format.
- **Where shared code lives**: `include/crypto/`, `include/fs/`, and `include/abi/` for kernel + user freestanding headers, `user/common/` for servers and user-space tools, `fs/<fs>-srv/*.h` for filesystem core engines shared with `mkfs.*`/`fsck.*`, `gpu/core/` for everything independent of the vendor (shader IR and its passes, formats, allocators, software paths), `gpu/drivers/common/` for what several drivers use, `gpu/drivers/<vendor>-common/` for one vendor. A driver's or service's own directory only has what is specific to its hardware or format: registers, command and instruction encodings, on-disk layout, limits.
- **Move code up with its second user**: When a second driver or service needs something (or a first user introduces a standard crypto/compression/codec primitive), put it in the shared place in that change and convert existing users. Differences between chips are data (tables, capabilities), not copies of functions.
- **Shared code stays neutral**: No special cases for one vendor or format in it, and no sharing that makes both sides more complicated than two short versions would be.

## Text Is UTF-8

Decided by the maintainer on 2026-12-24: krnl is natively UTF-8 throughout its API and codebase — in the kernel ABI, services, file systems,
consoles, shells, libc and the tools of rivr. There is no locale and no other encoding to choose. `lib/unicode/` is the canonical upstream
library (mirrored byte-for-byte into `rivr/lib/unicode/` via `rivr/tests/unicode-copy.sh` and guarded by `lib/unicode/copy.h`).

- Never drop, replace or stop at bytes from 0x80 on. A filter for what a terminal or a log can show is `utf8::printable()`, not `c >= 32 && c < 127`.
- The kernel passes names and text on as bytes. Only code that shows, edits, matches or converts text looks at characters.
- `lib/unicode/utf8.h` has decoder, encoder, checks, order, UTF-16 and its offsets; `columns.h` counts columns; kernel and programs include
  both as `abi/utf8.h`. Use them instead of further copies. In rivr it is `std.utf8`. Text that is not valid is cut in one way everywhere,
  that of the Encoding Standard: `utf8::Decoder`.
- Count characters (`?` in a pattern, `${#v}`, `wc -m`) or columns (cursor, tables, line breaks), not bytes, unless the standard says bytes.
  A wide character takes two columns, a combining mark none, a picture of several Emoji two. Shell, console and terminals count with
  `utf8::Columns`; the cursor and erasing go by characters as people see them (`utf8::next()`, `utf8::last()`).
- Other encodings exist only at the boundary to what defines them, and are converted there: UTF-16 of FAT, exFAT, HFS+, UDF, SMB and UEFI,
  code page 437 (`include/abi/cp437.h`) of FAT short names and VGA text. A name that such a volume cannot hold is an error (EINVAL), not a
  name with `?` in it. Names that HFS+ stores decomposed read composed.
- `lib/encoding` converts the encodings of the web and of files, UTF-16 and those of East Asia among them, for programs that must read
  them. `scripts/make-encodings.py` makes its tables from the files of the Encoding Standard (`make test-encoding`).
- Where a font has no glyph, U+FFFD is shown in the columns of the character.
- `lib/unicode/case.h` maps and folds capital and small letters, `normalize.h` makes the forms C, D, KC and KD, `segments.h` finds the ends of
  words, sentences and lines. They need no memory and pass their output on. For programs with
  `std::string` there are `text.h` and, for international names of hosts, `host.h`.
- `lib/unicode/bidi.h` has the order in which a line with right-to-left text is shown (`utf8::Paragraph`). Text is always kept as it is read;
  who draws it asks for the runs of each line, and turns glyphs round, not characters. `shaping.h` has the runs of one script and how
  Arabic letters join.
- `lib/unicode/properties.h` has the properties of characters, `sets.h` finds them by name. `scripts/make-unicode.py` makes `lib/unicode/data/`
  from the files in ICU's source; nobody edits them by hand (`make test-unicode`).
- Tables are generated: compositions by `scripts/make-utf8-compose.py`, fonts by `scripts/make-fonts.py`.
- Tests: `make test-unicode UNICODE_SOURCE=icu/source` on the host, `scripts/test-utf8.py` in a guest. New tests of names and input include a name such as `Größe €`.

## Platform Drivers per Architecture
Decided by the maintainer on 2026-12-24.
- **Built only on the arches of their platforms**: SoC and machine-specific display drivers and render engines (Broadcom, Allwinner, Rockchip, Mali, Adreno, Tegra, Sun FFB, NuBus, NeXT, X68030, SGI, MAGIC Station II) are compiled into gpu-srv and probed only on the architectures that have a HAL for boards with that hardware. `FB_PLATFORM_<arch>` in the Makefile names them. Each driver defines `FB_OBJS_<driver>` and its probe.cc entry: `FB_PROBE_<driver>` for a display, `X(kind,probe)`, or `FB_RENDER_<driver>` for a render engine, `X(attach,displays)`. Apple DCP and AGX only list their objects: gpu-srv main.cc probes them through weak symbols. A new board on another arch adds the driver to that arch's list.
- **Bus drivers stay generic**: PCI drivers, virtio-gpu, bochs-vbe and boot-fb are built on every arch with the bus.

## Vendor Firmware
Decided by the maintainer on 2026-12-26.
- **Redistributable vendor firmware is welcome in-tree**: Keeping vendor firmware binaries alongside their redistribution `LICENSE`/`LICENCE` file under `lib/firmware/` (installed into root/ext2/NFS images or bundled for boot when a driver requires firmware before storage is mounted) is permitted for this project so supported hardware works out of the box.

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

## Features the Hardware Has Only in Part
Decided by the maintainer on 2026-12-17, for GPU drivers and all others.
- **Build it when the hardware can carry it**: If a feature can be done halfway efficiently with what the hardware has, implement it, even if the hardware has no direct support or other drivers (Mesa, Linux) do not offer it. The vendor's manual decides what the hardware can do.
- **Not at any price**: Leave it out, and do not report it, if it needs excessively complex code or does not perform reasonably. Write down what was considered and why it was left out, so that nobody starts again from zero.
- **Measure first**: Before a larger emulation, a small probe on the real hardware shows that the idea works and what it costs. Normal paths must not get slower; only the cases that need the emulation pay for it.
- **Offer it only when it works**: An extension or capability is reported when all of its functions and limits work. Where it goes beyond the version that a specification asks for, the driver's document says so.

## Standards Conformance
Decided by the maintainer on 2026-12-23, for libGL, libvk, the shader compilers, gpu-srv, the drivers and every other implementation of a published specification (POSIX, network protocols, file systems, buses).
- **Follow the specification wherever that performs well**: Results should be what the specification defines, including the rarely used paths (feedback, selection, raster position, edge cases of formats and rounding). Cite the section in the code where the behaviour is not obvious.
- **Performance is the only reason to deviate**: A deviation is acceptable only where the conformant way would cost noticeably on a common path, and only within what the specification leaves open or what real applications do not observe. Write down each deviation, its reason and what it costs to fix, in the component's document.
- **Rare paths have no excuse**: Paths that are not performance critical (state queries, feedback, error checks) are always conformant; there is no "close enough" there.
- **Early fixed-function cards prefer speed** (maintainer, 2026-12-24): Where an early-generation fixed-function card cannot draw a state exactly, its driver draws the closest mode in hardware and names it; exact software draws of such state are opt-in (`set fixed_sw 1`, docs/gpu-3d-interface.md). Missing features of programmable cards, which would otherwise fail, still go to software.
- **Tests check the specification, not the implementation**: Expected values come from the specification or a reference, not from what the code happens to produce.

## Git Workflow
- **Always develop in an isolated `git worktree`**: Create a dedicated worktree and branch (`git worktree add -b <topic> ../krnl-<topic> main`) for every task so the primary checkout (`main`) stays clean and concurrent peer agents never collide.
- **Verify, rebase onto `main`, fast-forward, and clean up**: Build and test inside the worktree, commit cleanly on the topic branch, rebase onto `main` once verified, fast-forward `main` (`git merge --ff-only <topic>`), and remove the temporary worktree and merged branch (`git worktree remove` / `git branch -d`) so stale build trees do not accumulate on disk.
- **Rebase branches onto `main` for a linear history** (maintainer, 2026-12-23): Keep `main` linear—always rebase topic branches onto `main` (`git rebase main`) and fast-forward `main` (`git merge --ff-only <topic>`) rather than back-merging `main` into topic branches (`git merge main`) or creating unnecessary merge commits. Do not leave `Merge branch 'main' into <topic>` commits in history; if a multi-commit series is merged with `--no-ff`, rebase it onto `main` first so it sits cleanly on top of `main`.
- **Merge fixes for vital regressions at once** (maintainer, 2026-12-17): A fix for a broken boot, network, disk, `sync` or build goes into `main` as soon as it works in one relevant test, on its own and before the rest of the branch, so that nobody spends time and tokens on finding the same fault again. Further tests follow on `main`. Look at the latest commits of `main` before you search for a regression, and tell the other agents about the fix.
- **Run only tests that cover the change**: Compute is scarce and shared by all agents. Run the affected test on one architecture, others only for code that depends on them, and never repeat a passed run on the same code. The whole suite is for large changes to the kernel, libc or HAL.
- **Two architectures at most, the second in turn** (maintainer, 2026-12-23): Build and test a change on `x86_64` and at most one other architecture, never on all of them. The number of commits, counted after your own, chooses it, so that everybody takes turns without keeping a list and all get covered over time:

      set -- riscv64 x86 aarch64 ppc64 mips64 ppc sparc64; shift $(($(git rev-list --count HEAD) % 7)); echo $1

  Take another one only if the change concerns it, for instance `x86` (i586) for shared GPU code with 64-bit atomics or `__int128`.
- **No whole suite for minor rebases without conflicts**: When `main` moved after the branch was tested, rebase onto `main` (`git rebase main`), build, and fast-forward `main` (`git merge --ff-only <topic>`). Repeat tests only after conflicts or when both sides changed the same code, and then only those that cover it.
- **No local handover or session notes in git**: Never commit local handover files, session summaries, or scratch notes (e.g., `docs/RDNA.md`, `docs/MGA.md`, temporary test logs, or WIP patch dumps) to git or push them upstream. Keep them local and untracked (or under `tmp/`); only commit permanent technical documentation (architecture, register/hardware references, design specs, and test procedures).
