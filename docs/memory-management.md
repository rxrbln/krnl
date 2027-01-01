# Memory Management: Design, Limits, and Target

## Why

A 32-bit x86 shell that mapped and unmapped a ~1.8 MB buffer per test binary
ran out of address space after ~1,560 runs (~2.8 GB in total): `kMap` without
an address hint searched from a per-task cursor (`mmap_next`, or `heap_next`
without VMAs) that only ever moved up, so VA released by `kUnmap` was never
handed out again. This note records how VA, VMAs, SHM, physical pages and page
faults work, what limits remain, and where the design should go.

## Layers

| Layer | Where | State |
|---|---|---|
| Physical pages | `kern/pmm.cc` | bitmap + per-page refcount for each RAM segment, per-CPU order-0 magazines |
| Kernel metadata | `kern/vec.h`, `kern/page_array.h`, `kern/bytebuf.h` | page-granular, doubling, physically contiguous arrays from the PMM |
| Address-space map | `kern/vm.h` (`kern::VmMap`) | sorted VMA list, SHM references, mmap base |
| VM syscalls and faults | `kern/main.cc` | `handle_map/unmap/protect/remap/advise`, `fault_user_page`, `handle_shm_*` |
| Page tables | `hal/<arch>/<platform>/hal.cc` | `aspace_create/destroy/map_page/query_page`, PT pages from the kernel PMM via `alloc_pt_page/free_pt_page` |

## Address-space map (`kern::VmMap`)

One `VmMap` per address space, embedded in the process leader's `Task`.
Threads (`kThreadSpawn`) record their leader in `vm_slot`, and every VM path
resolves the map through `process_of(t)` (DESIGN.md section 38). When two threads
fault on one page, the second finds it in order and repeats its access
(`fault_was_raced`).

- `vmas`: `kern::Vec<Vma>` sorted by `start`. Extents `[start, end + guard)`
  never overlap, so both `start` and extent end are monotonic, and lookups are
  bisections: `find(va)`, `first_overlap(lo, hi)`, `first_end_above(va)`.
  Insert/erase are O(n) moves in a contiguous array. That is cheap for the
  hundreds of VMAs a process has today.
- `shms`: `kern::Vec<ShmRef>` sorted by SHM id, one record per object the
  process maps or pins (`owned`: creator or `kDmaAlloc` pin reference). It
  replaces the fixed `shm_vas[64]`, `shm_map_pages[64]`, `shm_mask` and
  `shm_owned_mask` bitmasks.
- `mmap_base`: lowest VA for automatic placement (above the ELF image).

Drivers give shared memory to devices by bus address. `kShmCreate` with
`kShmDmaPages` makes an object of single pages that end at or below an address
the device can reach, of any size; `kShmDma` makes a contiguous one of at most
`kDmaAllocMaxPages`. `kDmaAlloc` with `kDmaShmPages` pins an object and returns
the addresses of a range in one call. Both need the rights of a driver.

A `kShmLazy` object, for the memory of a virtual machine, begins without pages.
A page comes with the first access of the process (`fault_shm_page`), of the
kernel for it, or of a guest (`vm_fill`): with its whole block of 2 MiB if none
of the block is there yet and an aligned one is free (`Pmm::alloc_aligned`),
else alone. `kAdvise` with `kAdvDontNeed` takes pages out of the process and
of all guests and frees them, unless others use the object. Devices cannot pin it.

Storage grows on demand from the PMM and is returned by `VmMap::release()`
when the process exits or is killed: the scheduler releases the address space,
pages, SHM references, PCI bindings and IRQs of an exited process that no CPU
runs (`reclaim_exited_tasks`), whether or not its parent ever waits. Only the
task record with the exit code stays until the reap. The exit of a process stops
all its threads first. `exec` keeps the storage, so the new image's two
VMAs (BSS, stack) cannot fail to insert after the old address space is gone.

### Free-range search

`find_free_va_range()` is a first fit from `mmap_base`: it returns the lowest
VA where the request plus its optional guard page is free. Each step either
succeeds or jumps past the conflicting mapping (VMA extent, SHM mapping,
device mapping, or a mapped page found by probing the page tables). The VA
strictly increases, so the loop terminates without an iteration cap, and the
result depends only on the current layout, not on history. There is no
cursor. Freed space is reused immediately, and repeated map/unmap of the same
size always returns the same VA.

Page-table probing is still needed because some mappings exist only in the
page tables or the `owned` page list: ELF segments, IoRing pages, `kDmaAlloc`
buffers, fixed MMIO. The probe walks the candidate range forward and resumes
after the first mapped page. Total cost is linear in the distance advanced
plus the size of the final candidate.

`kRemap` grows in place when the range behind the VMA is free, and relocates
otherwise. `kProtect` splits VMAs at the range boundaries, so a partial
protection change also changes how later demand faults map pages. Before, VMA
flags were only updated when the whole VMA was covered.

A first access that finds no free page ends the program. The kernel log then says
`no free page: killing task #N`, and `user fault isolated!` for an access that is
not allowed.

## SHM objects

`g_shm` is a `kern::Vec<ShmObject>`. The index is `shm_id - 1`. A slot is
free when `pa0 == 0`. `g_shm_free_hint` keeps the allocation lowest-free, so
ids stay dense and small. Each object stores its first page inline and pages
1..n-1 in its own `Vec`. That removes both the 64-object limit and the
16-page (64 KiB) object size limit. Object size is bounded by free memory.
Page lookups take `g_shm_lock` per page (`shm_page_pa()`) instead of copying
a fixed-size page list to the stack.

ABI: SHM ids are still small dense integers, but no process indexes a table
by id or derives a VA from it any more.

### Kernel-placed SHM mappings

`kShmMap` with `addr == 0` lets the kernel choose the VA: the same
`find_free_va_range()` first fit from `mmap_base` up to the stack guard as
`kMap`. Like `kMap`, the VA is written as a `uint64_t` to `aux[0]` (if
non-zero), so 64-bit VAs are never truncated by the `int32_t` result.
`op_flags = kMapGuard` keeps one unmapped page after the mapping
(`ShmRef::guard`); the free-range search and explicit-address checks treat it
as occupied. An explicit `addr` keeps working. Mapping an already mapped id
again with `addr == 0` (or its current VA) returns the existing VA.

User space (`user/common/shm_map.h`, included by `ring_client.h`):

- `usr::shm_map()` / `usr::shm_unmap()`: map at a kernel-chosen VA, release.
- `usr::IdMap<T>`: sorted, growable id -> T map. Storage comes directly from
  `kMap`, so it needs no heap and no static constructor.
- `usr::ShmVaMap`: persistent id -> VA cache on top of `IdMap` (servers and
  drivers that keep client objects mapped: `blk-srv`, `gpu-srv`, `hid-srv`,
  `snd-srv`, `init`, `devmgr`, NIC/HID/GPU/I2C/hwmon drivers).
  When a new object comes, it looks at up to eight others in turn and unmaps
  those whose creator has ended or dropped them (`kShmUnmap` with
  `kShmGivenUp`). What a driver pins for DMA has to be mapped here too, so that
  the pin ends with it. Entries with an `owner` tag stay until the server
  unmaps them: `gpu-srv` tags with the client pid and drops them with the last
  open of `/dev/dri/card0` of that process; per-open allowed SHM ids are a sorted
  `gpu::Vec` instead of a 64-bit mask.
- `usr::ClientShmWindow` / `usr::map_client_shm<Bytes>()`: one live client
  mapping, swapped when another id arrives (fat, hfs, iso9660, p9, nfs,
  ext2, fs, tmpfs, cons, wm). `net-srv` keeps eight such windows, one on 32-bit
  targets.

`abi::kMaxShmObjects`, `usr::kShmStride`, `usr::kClientShmVa` and every
per-server SHM base address are gone. Fixed VAs remain only for non-SHM
mappings: `kDmaAlloc` buffers and MMIO windows in drivers. On the 4 MiB
window of mips64 some of them lie above `mmap_base`, so they must be set up at driver
start, before kernel-chosen mappings can grow into them.

## Page faults and demand-zero memory

`fault_user_page()` bisects the VMA list. It covers demand-zero (anonymous
and lazy), demand-paged boot-module files, pages of program files (below),
CoW write faults, and guard pages.
Kernel user copies (`copy_from_user`/`copy_to_user`) fault in missing pages
through `fault_user_range()`. Lazy mappings therefore also work as syscall
buffers.

libc `mmap()` maps private anonymous memory with `kMapLazy` (demand-zero)
and `MAP_SHARED` anonymous memory with `kMapShared` (eager, survives fork
without CoW). The heap of libc grows with `kMapLazy` too, and `calloc()` of
128 KiB or more asks for absent pages (`kAdvDontNeed`) instead of writing
zeroes. Like BSS and the stack, a lazy mapping is not charged against free
memory when it is created: the kernel overcommits. Running out of memory
surfaces at the first touch, not as `MAP_FAILED` or a null pointer, and ends
the process that touches, with SIGKILL and `no free page: killing task` in the
log. That is so as well when the kernel touches for it, as `read()` does for a
new buffer (`fault_user_range`). No other process is chosen.

Requests that can return an error (eager `kMap`, SHM, DMA) therefore leave the
last pages alone: `Pmm::can_spare()` keeps 1/16 of the memory, 16 MiB at most,
for first touches of memory a program already has. Without it the heaps took
the last free page and the program was killed at its next stack or BSS page.
Processes below 1 MiB (own pages and SHM) and the path buffers of the kernel
may use the margin (`may_take()`), so that a shell still opens files, starts
programs and ends the one that took the memory.
First touches stop at half of the margin (`Pmm::can_touch()`) unless a server
or a process below 1 MiB makes them: so the program that uses up the memory is
the one that ends, not a server that needs its next page then. With swap space
the program waits instead while a page goes out. Below the emergency reserve,
when swapping has nothing to free (pages shared after a fork are not swapped
out), the faulting program ends ("no free page"). A fault whose page,
or page table, cannot be allocated waits as well; once swap is full, or the
area is gone, nothing waits and the program ends. A swap-in without a free page
waits for the swap-out that runs. If none runs, the slot and its data stay:
the task waits for a swap-out or 10 ms (`swap_wait_page_memory()`) and reads
the page again, a call is made again. A page is lost only by a read error or
a wrong hash. After `g_swap_wait_ms` (30 s) without a page the program ends
("no free page"), also in a call, before the call has any effect. A call does
not fail with `kErrNoMem` there: libc maps that by call, to `EMFILE` (open,
pipe2, dup), `ENOSPC` (mkdir), `EAGAIN` (fork), `ENOBUFS` (sockets), `ENOLCK`
(fcntl locks), so a page that cannot come in would read as another error.
`tests/oomtest.cc` checks this, with and without swap. It is a margin, not
accounting.

### Programs from files

`kSpawn` and `kExec` with `kSpawnElfFile` take a descriptor of the program.
What the program only reads (code and constants) comes from the file when it is
first used, and all processes that run the file share those pages
(`kern/program.cc`). The start itself loads the headers, the interpreter's name
and the segments that are written, which are private as before.

- The file has to be opened with `kOpenExec` on a server with `kServeExec`
  (ext2-srv, tmpfs-srv). The server checks the permission to execute, and
  refuses to open the file for writing as long as it runs, or to run it while
  somebody writes (`kErrTextBusy`, `ETXTBSY`). The kernel keeps the file open,
  so a deleted or replaced program goes on with its own pages.
- A fault reads 64 KiB, aligned in the file, through the service queue, one
  request per server at a time, and the program waits (`WaitOn::kFile`). It maps
  up to 16 pages around the address that are there already. A call with an
  operand in such a page waits before it has any effect, as for swapped pages.
- Loaded whole at the start: servers and programs that are never swapped out
  (they may be what the file comes from), static PIEs (they relocate
  themselves), segments that share a page or lie differently in the file than
  in memory, programs on other file servers, and machines without an MMU.
- When the server ends, or a read fails, the program goes on with the pages it
  has. The next one it misses ends it (`page of the program file lost`).
- When memory is full, a start and the first use of a page wait for swap. Without
  it the start fails (`ENOMEM`), and the missing page ends the program.
- The pages stay until the last process that runs the file ends. They are not
  written to swap, nor dropped and read again when memory is short.

The kernel has no floor of its own beneath the margin yet: allocations of the
kernel and those for programs take the same last pages. A first attempt, a
quarter of the margin that only servers, `no_swap` processes and the swap path
may take, did not hold under 64 small processes and a full area:
- an allocation failed at 149 free pages, above that floor of 108: the spared
  pages below 16 MiB for ISA DMA count as free, so `free_pages()` is the wrong
  measure for a floor;
- kernel allocations made for a program (kernel stack and structures of a
  fork, `kKernel`) are not under it, and they are what took the pages;
- a rivr shell that gets `kErrNoMem` ends ("std.string: out of memory"), so
  who may take the floor decides whether the console survives.
A floor needs a measure of usable free pages, accounting of kernel allocations
by the program they are for, and a rule for who may take it.

**Calls and swapping.** The kernel holds its lock in a copy from or to a
program and cannot wait for the disk there. `swap_await_operands()` brings in
the pages of a call before it starts, or makes room for new ones: the task
waits with the call still in its ring and makes it again (`kSigReturn` never
waits). Exact are the buffer (`addr`, `len`) and the arguments of a spawn; any
other operand may be the address of a structure or a path, so a swapped-out
page it points to comes in as well. Until the next call these pages and the
ring are not swapped out. A copy that still finds a page missing, through a
pointer in a structure, fails the call and `swap_repeat_call()` repeats it. If
the page cannot be read, the call ends with `kErrIo`. While there is swap space
one `read()` or `write()` moves at most 256 KiB, and `fork()`, `exec()`,
`pipe()` and `socketpair()` wait for pages instead of failing.
`tests/swaptest.cc` checks this; it needs a machine with little memory
(56 MiB) to swap at all.

**Swap areas.** As in Linux, the first page of an area is never written: slot
n is page n, so a mkswap header, or the boot sector of a partition, stays. At
swapon the kernel reads the first page and the one with the btrfs superblock
(64 KiB) and refuses with `kErrExists` an area that holds a file system, an
encrypted volume or a partition table and no swap header (`include/fs/volume.h`,
the detectors of the mkfs tools); the swapon tool names what it found.
A block device has to be opened with `kOpenExclusive`, so no mount or mkfs
claims it beside swap; plain opens (`dd`) still can write there. So the kernel
keeps a keyed hash of each slot as it went out (SipHash-2-4 with a random key
per swapon, 8 bytes per page) and checks it at every swap-in: a slot that
another writer or the disk changed is not loaded, its page is lost, the owner
faults ("swapped-out page lost: killing task") and the log names the slot. The
hash takes about 1 µs per 4 KiB page, a swap-in through blk-srv about 450 µs.
Nothing that swapping itself depends on waits for a swapped-out page: init,
servers and drivers (`kSpawnServer`), programs spawned with `kSpawnNoSwap` (by
kCapSuper) and their forks are marked `no_swap` at spawn; an `exec()` keeps
it for servers only, so what a `kSpawnNoSwap` shell runs swaps. The victim
selection skips them, the backing server and every task with kCapServer, which
serving a path needs (users have only kCapSpawn and kCapBind). `/proc/<pid>/status`
shows `swapped=` (pages in swap) and `noswap`.

**When the server of an area ends.** An area on a block device with a swap
header stays when its blk-srv ends: it is detached (`/proc/swaps` State),
keeps its pages and slots, and swap-outs pause. The kernel writes swap pages
with `kIpcFlagWriteThrough`, so blk-srv answers only once a page went to the
drive, past its own cache (any client may set the flag, it only costs speed);
the one write without an
answer stays in the kernel's buffer. After a restart init finds the area
detached and hands the device over with `kSwapReattach` (an exclusive writable
descriptor). The kernel reads the first page: another UUID or size refuses the
server and the area stays detached; otherwise the unanswered page is written
again before any page-in of its slot, then swapping goes on. A page-in waits
for a successor up to `swapon -w <ms>` (`kSwapWait`, default 30 s, 0.1 s to
1 h); then the call fails with `kErrIo` or the task faults. A server that ends
during the reattach leaves the area detached. Every state change and timeout
is logged. Swapfiles and areas without a header end with their server as
before; their entries are lost, and each swap entry carries the generation of
its area, so an old entry never resolves against a new swapon of the same
device. Pages are lost only there: an area on a file or without a header, a
swapoff of a detached area, or an expired wait.

`scripts/test-swap.py`, part of `scripts/test.sh x86_64`, runs `swaptest` and
`oomtest` on a 64 MiB machine with a mkswap area, a raw area and an ext2
volume, starts programs while `swaptest <dev> hold <s>` keeps memory full, ends
blk-srv under pressure (twice in a row, with another UUID or size in the
header, with a 2 s wait, on the raw area followed by a new swapon) and last
overwrites slots while pages are out (`swaptest <dev> lose`).

## Physical memory (`kern::Pmm`)

- Order-0: one magazine (32 pages) per CPU in front of a bitmap. The magazines
  are sized at boot and stored behind the reference counts. Refills scan
  from `next_hint_` (lowered on free). The cost is O(1) amortized, and O(N/32)
  only when memory is nearly exhausted. `free_pages()` is exact, including
  magazine contents.
- Segments: bitmap and reference counts exist only for address ranges with RAM.
  Gaps of up to 64 MiB, or 1/16 of the segment, are included. The tables are
  stored in the highest region they fit in.
- Two zones, below and above 4 GiB, each with one search hint per allocation
  size. Pages above 4 GiB are used first, and the last quarter of the low
  memory is kept for devices that need 32-bit addresses.
- RAM beyond the direct map of a 32-bit kernel (`BootInfo::high_mem`) is the upper zone there. Its pages are for
  programs and shared memory only, which get them first; the lower zone keeps a reserve for the kernel, an eighth of the
  smaller zone. The kernel reads and writes such a page through `HalOps::high_page` (`PageHeap::ptr` for any page): the
  address is this CPU's own and good until its next call. x86, riscv32 and ppc have two pages of address space per CPU
  for it, one of them for the HAL's own copies, and change the entry and this CPU's TLB when another page is asked for;
  MIPS maps all of the RAM through the TLB. The kernel runs with interrupts off, so nothing comes in between. The page
  of an `IoRing` needs an address that stays: it moves into the direct map when it is pinned.
- A reserve below `BootInfo::isa_dma_end` (and below `dma_limit`, where a platform sets one): its pages are handed out
  only to requests that name an address limit, and a request whose limit is above the reserve takes them only when
  nothing else is free. On x86 and x86_64 the reserve is the conventional memory from 64 KiB to the end of the free range
  below 640 KiB (0x10000 – 0x9f000 in QEMU). It is the only RAM below 16 MiB when the kernel image, which a boot loader
  places at 1 MiB, is larger than 15 MiB, and `kDmaAlloc` with `kDmaIsa` (below 16 MiB, inside one 64 KiB page, for the
  8237) gets its buffers there. The memory joins the map after the loader's tables have been read, as they can be in it.
  On x86_64 the free pages from 4 KiB to 64 KiB join the reserve too, once the other CPUs run: their start code and
  mailbox are at 0x8000 (`BootInfo::held_ram`; there is no CPU hotplug or S3 resume that needs it again; a CPU that did
  not come up keeps them taken). Page 0 (IVT, BDA), the EBDA and all that E820 or UEFI does not call free stay unused.
  The boot log tells it once: `[kern] memory: +60 KiB after the CPUs started`. Linux leaves the whole first MiB alone
  since f1d4d47c5851 ("x86/setup: Always reserve the first 1M of RAM"), as some firmware writes there; for such a
  machine the boot option `lowmem=off` keeps these pages unused.
- The firmware's memory map (`hal::MemMap`) has no maximum number of entries.
- Startup takes 146 ms for 1 TiB and 223 ms for 2 TiB (host test). One page
  takes about 20 ns, 8 pages between holes about 1.1 us.
- Contiguous: first fit over the bitmap. It now consumes whole free or used
  32-page words at once, a 32x shorter scan through used or free stretches.
  It is used for kernel metadata arrays (`Vec`, `PageArray`, `ByteBuf`,
  power-of-two page counts) and DMA buffers.
- Page-table pages come from the PMM and return to it in `aspace_destroy`
  (x86, x86_64, aarch64, riscv64). They are not freed when a range is
  unmapped. Because VA is now reused, a process's page tables stop growing
  once its working layout is established, and they are bounded by its window
  (x86: 2.75 GiB window -> at most 704 PT pages).
- TLB shootdown: `tlb_shootdown_broadcast()` reaches the CPUs that run an address space; the others flush it when they
  load it again (PCID generations on x86_64). `tlb_shootdown_all()`, for kernel mappings that went away or lost rights,
  reaches every online CPU, idle ones too, and waits for each: they drop global entries as well
  (`HalOps::tlb_flush_global_cpu`; x86_64: INVPCID type 2 or a toggle of CR4.PGE). A kernel built with `SELFTEST=1` checks it with the boot option `tlbtest`:
  a global kernel page that every CPU has read must fault on every CPU after the unmap (`scripts/test.sh x86_64`, TCG).
- W^X for kernel memory on x86_64: the HAL turns on EFER.NXE where the CPU has it. Before the kernel tables are
  loaded, every leaf of the identity map gets NX, and with it the direct map, which shares those tables. The direct
  map above 64 GiB, map_mmio and the early framebuffer get NX too. The image's own pages follow its PE section table:
  UEFI loads the headers, and `mk_bzimage64.py` puts a copy at 0x100 of the bzImage payload with its offset at 0x3C. Code sections are read-only and
  executable. The header and the sections without write access (.rdata, .rodata, .reloc) are read-only. Large pages
  across section ends are split down to 4 KiB. `release_packed_modules` (EFI) makes the zstd module frames writable
  again before they go to the PMM. The image's alias in the direct map shares these entries, so it has the same
  rights; nxtest stores through it. Without a section table the HAL warns
  (`[hal] nx: WARNING: ... kernel memory unprotected`) and drops every NX bit; nxtest then fails.
  - The AP start code at 0x8000 is executable from the first `cpu_start` until `HalOps::cpus_started`. That hook
    makes it NX and runs `tlb_shootdown_all()`, before pages 1..15 go to the PMM.
  - `kexec` makes the page of its copied trampoline executable on the boot CPU right before the jump.
  - The boot log shows `[hal] nx: kernel code <start>..<end>, header and <n> data sections read-only, the rest not
    executable`.
  - `SELFTEST=1` with `nxtest` checks every CPU: a fresh RAM page and the held start code pages, each holding a
    `ret`, must not execute, and stores into the HAL's code and read-only data must fault.

### Memory of the UEFI firmware (x86_64)

The boot log has a line with the size of each type of the UEFI memory map (`[efi] memory: ...`). The kernel gets the free ranges
and those of the boot services (43 to 61 MiB with OVMF, at every RAM size), in `take_boot_services_memory()`, as UEFI
allows after `ExitBootServices()`. krnl calls no runtime services, so no firmware code runs that could still use them.
The boot option `efi=keep` leaves them alone, for firmware that turns out to need it. The firmware's page tables, stack, GDT, IDT and the wait loop of the other CPUs are in
there. By then the kernel runs on its own ones, and an INIT has taken the other CPUs out of that loop. Before that,
page tables come from free ranges only. Never taken are the first MiB, ranges that hold an ACPI table or the
framebuffer, and the memory of the loader and the runtime services.

Firmware may leave devices running, such as a network card with its receive ring after a start over the network.
`stop_firmware_dma()` clears the bus master bit of all PCI functions first, except bridges, interrupt controllers and
displays, and the log names them (`[efi] dma stopped: ...`). All of the memory is left alone when a device, a CPU or a
VT-d unit may be out of reach, or without a local APIC.

It is also left alone when the DSDT or an SSDT names a controller that writes memory and that firmware may take off the
PCI bus (ACPI mode): the DMA engines of the serial buses and SD host controllers, `kAcpiDmaIds`. Where their registers
are and whether they are on takes AML to tell, which runs much later, so the name is enough. The Surface Pro 3 is such a
machine: the DMA engine INTL9C60 of its I2C controllers has `_STA` 0xF and is not on the PCI bus. The log then says
`[efi] boot services memory left alone, may not be able to stop INTL9C60`. A MacBook Air 2011 names none.

GRUB passes the option on: `chainloader /BOOTX64.EFI efi=keep`.

OVMF holds `BOOTX64.EFI` about three times while it loads it (the blob from fw_cfg, the file buffer and the image).
With 34 MiB of embedded modules the image did not load below 176 MiB of RAM ("Out of Resources"). Boot modules of
512 KiB and more (gpu-srv, the GL demos, net-srv, blk-srv) are therefore zstd frames in `BOOTX64.EFI`, 16 MiB in all, and
`unpack_boot_modules()` unpacks them into loader memory before the boot services end. `krnl.bzImage` keeps them as they are.
A frame without a content size, or one that does not unpack, drops its module with a message on the firmware console.
The unpacked modules stay for the life of the system, like the image: every spawn and every page fault of a program
started from `/boot` reads them again (init restarts servers, the shell starts tools). Freeing them after the first spawn
would take a copy of each into the page cache or on disk. The compressed frames inside the image, about 10 MiB, are
freed once unpacked: their whole pages go to the page allocator (`release_packed_modules()`), once for modules with
several names (su and passwd). Nothing may read the frames after that, only their addresses.
On q35 with 128 MiB the kernel gets 89 MiB, 33 MiB with `efi=keep`.

A kexec passes on the RAM the kernel was started with (`remember_efi_ram()`, `remember_ram()`): free and boot-services
ranges, the PE image and the unpacked modules. With 256 MiB the usable memory went 220440, 219640, 219216 KiB in two
cycles (`scripts/test-kexec.py --ovmf`). That is no leak: the first kexec drops the RAM below 1 MiB (476 KiB,
`remember_ram()` starts at 1 MiB) and 56 KiB of handover data, and the bzImage needs 0.8 MiB more than the EFI image
and its unpacked modules. Each bzImage boot after that keeps its image up to the next MiB (`kern_end` in
`bzimage_main()`), so up to 1 MiB depends on where the previous kernel put it: 492 KiB between cycles two and three.

### Memory of the Open Firmware (sparc64 sun4u)

`hal/sparc64/sun4u/hal.cc` takes RAM from the `available` property of `/memory` in the flattened tree
(`hal::fdt::discover_available_memory`), without physical page 0, the kernel image and the tree. The kernel reaches
all RAM at `kDirectBase` (0xfffff80000000000, above the VA hole) + PA: the DTLB miss handler in `trap.S` maps it, so
RAM above 256 MiB no longer collides with the user window at 0x10000000. Facts from QEMU 11.1.4 and its OpenBIOS:

- QEMU loads the kernel ELF at its physical address, at most up to the end of RAM (`hw/sparc64/sun4u.c:172`
  `load_elf`); OpenBIOS maps it at VA 0x40000000 too (`roms/openbios/arch/sparc64/openbios.c:568`), but does not claim
  it: `OFMEM_FILL_RANGE` is off (`libopenbios/ofmem_common.c:28`), so `available` includes the image.
- OpenBIOS runs from ROM and keeps its data and heap at the top of RAM (`arch/sparc64/entry.S:135-160`), claimed, so
  outside `available` (1.5 MiB with 128 MiB, the tree included).
- Client `claim` with an alignment takes memory from the top of RAM, mapped at VA = PA
  (`libopenbios/ofmem_common.c:634-638`). The tree goes there, in a buffer doubled until it fits, as on ppc32 mac99.
  A range released or mapped over is demapped page by page, which also drops locked 4 MiB entries over it
  (`ofmem_common.c:713`, `target/sparc/ldst_helper.c:186`): nothing is claimed next to the kernel.
- Each TLB of the UltraSPARC IIi has 64 entries (`target/sparc/cpu.h:498`); the lock bit keeps an entry from
  replacement, except entry 63 when all are locked (`target/sparc/ldst_helper.c:231-299`). OpenBIOS leaves 2 ITLB and
  5 DTLB entries locked; `start.S` locks one 4 MiB entry per 4 MiB of kernel image in both.

## Remaining limits

| Limit | Where | Effect |
|---|---|---|
| task slots: usable RAM / 128 KiB, 64 to 4194303 | `kern/main.cc` `init_limits()` | process and thread count |
| user window 256 GiB on x86_64 and aarch64, 128 GiB on riscv64, 4 GiB on alpha and ia64, 1.5 GiB on sparc, 1 GiB on ppc64, sparc64 and hppa, 736 MiB on ppc | each `hal.cc` | `user_vsize`: one process cannot map more, whatever the RAM |
| user window 4 MiB on mips64 | each `hal.cc` | `user_vsize` |
| RAM of 32-bit kernels | each `hal.cc` | x86: 4 GiB (no PAE); ppc chrp, mac99, prep: 2 GiB, PCI is above; ppc nubus: 128 MiB without a BootX memory map, 24 MiB on the 601; arm virt: 3068 MiB, Tegra: 2044 MiB; mips: the window of 1008 MiB beside KSEG0; sun4m: 256 MiB; hppa: 3840 MiB |
| page probing in the free-range search | `va_range_conflict()` | O(request pages) per successful lazy placement |
| `kRemap` new size capped at 64 MiB | `handle_remap()` | |
| contiguous metadata arrays | `Vec`, `PageArray` | large VMA lists or owned lists need physically contiguous pages |
| SHM mapping lookups during the free-range search | `VmMap::shm_overlap()` | linear in mapped SHM objects per step |
| persistent server SHM caches | `usr::ShmVaMap` users | objects of ended clients stay pinned until other clients come (gpu-srv: until the client exits) |
| kernel device mappings (`map_mmio`) on i386: 12 MiB | `hal/x86/pc-bios/hal.cc` | they grow into free kernel PDEs, but the 3G/1G layout leaves only one beside the two boot PDEs: the direct map runs to PDE 1017. Ending the direct map at the top of RAM lifts this |
| no kernel floor beneath the margin | `kern::Pmm` | under many small processes kernel allocations and programs take the same last pages (see Page faults) |
| sparc64 kernel image: 40 locked 4 MiB TLB entries (160 MiB from 0x400000) | `hal/sparc64/sun4u/linker.ld` | 64 entries, up to 8 for OpenBIOS, 16 kept unlocked; the link fails beyond. The embedded programs in `.rodata` count, but need no locked entry |

## Target design

1. **All user mappings in the VMA map.** Record ELF segments, IoRing pages,
   DMA buffers and fixed MMIO as VMAs (or as a reservation kind), so the
   free-range search needs no page-table probing and `owned` becomes a plain
   page list for freeing.
2. **Gap-augmented VMA index** once processes have thousands of VMAs: a
   balanced tree (or B-tree) whose nodes cache the largest free gap in their
   subtree, for O(log n) first fit. The `VmMap` interface (`find`,
   `first_overlap`, `insert`, `erase`) already isolates the representation.
3. **Range unmap in the HAL** (`aspace_unmap_range`) that skips absent
   page-table levels and frees empty PT pages, instead of one
   `aspace_query_page` per page.
4. **PMM**: a free-run summary (one bit per bitmap word) or a buddy allocator
   for contiguous requests once DMA and metadata pressure grows. Kernel
   metadata arrays should not need physically contiguous memory: a
   page-vector or a small slab for `Vma`/`ShmObject`-sized records.
5. **SHM mappings in the VA index**: keep mapped SHM ranges sorted by VA (or
   as a VMA kind), so the free-range search skips them by bisection instead
   of a linear scan over the process's SHM references.
6. **Server cache eviction**: release cached client SHM mappings when the
   client closes or exits (as gpu-srv does by pid), so long-running servers
   do not pin every object a client ever passed.

## Tests

- Boot: `hello` mode 20 (`vmstress`, run by `sh` at boot, checked by
  `scripts/test.sh`). It churns lazy map/unmap through more than 5 GiB of
  VA, requiring the same VA every time, and churns eager 2 MiB buffers. It
  maps up to 256 concurrent guarded mappings, then frees every other one and
  requires the holes to be refilled in address order. It also covers a hole
  punch (VMA split), partial protect, fixed-address refill and remap growth,
  80 live SHM objects at explicit VAs plus a 32-page object, 256
  SHM objects at kernel-chosen VAs (every 8th guarded) with
  ids above 200, verified through tmpfs-srv's client window and a forked
  child's own kernel-chosen mappings, and 16 spawn/exit plus
  fork/exit cycles. A killed child and a faulting child, each holding up to 2 MiB,
  must give their pages back before they are reaped. Free pages are compared after a warm-up round (at most
  64 pages of drift allowed).
- `oomtest fill [percent]`: processes of 64 MiB that fill so much of the free memory (90) at once and check all of it,
  a shared object, copies by the kernel and copy on write; above 100 it also needs swap or ends processes. For
  machines with more RAM than the direct map.
- `usertest program <path>` (`scripts/test-users.py`, on ext4 and tmpfs): pages
  shared by processes, one made writable, an operand of a call in a page not
  read yet, a deleted program, and writing to one that runs.
- libctest: 64 rounds of a 512 KiB demand-zero private `mmap` (same VA every
  round) and `MAP_SHARED` anonymous memory across `fork`.
- Host: `tmp/vmmap_test.cc` (randomized `VmMap` insert, first fit and
  split/unmap against a page bitmap) and `tmp/pmm_test.cc` (randomized
  single and contiguous PMM allocations).

## A smaller kernel

A system with little memory leaves out parts of the kernel, each with a switch of the Makefile. All are on, except on chips that
cannot use them (Blackfin has only `TRACE`). The operations of a part that is out answer `kErrNotImpl`, and the linker drops the code
that only they use.

| Switch | Without it |
|---|---|
| `PCI=0` | no PCI devices, message signaled interrupts, AGP |
| `SUSPEND=0` | no suspend to memory or to disk |
| `SWAP=0` | no swap areas, pages of programs stay in memory |
| `VM=0` | no virtual machines (`kVm`) |
| `TRACE=0` | no tracing (`/dev/trace`), no checks for it on the hot paths |

The first line of the boot messages names them (`0.16-SWAP-VM`), and such a kernel has its own objects (`build/riscv64/kern-SWAP-VM`).

## Heaps of a program

- libc has its heap (`malloc`), libusr has another one (`usr::malloc`): that of programs without libc, and of libGL, libvk and the
  shader compilers in all programs. Both are TLSF (`user/common/tlsf.h`) with a lock that takes no system call when it is free.
- The heap of libusr grows and waits with `usr::heap_ring()`, the ring of the calling thread. libusr has a weak function for
  programs with one thread, libc replaces it. The build checks that in all programs with both libraries (`heap-ring.ok`).
- Each growth maps a pool. One that has been without a block for 4096 allocations is unmapped (`Tlsf::take_idle()`), so a server does
  not keep the memory of its largest request. Pools in regular use stay, such as the one of a buffer for each frame. A program that
  allocates nothing any more keeps what it has. Host test: `tmp/tlsf-test/tlsf_test.cc`.
- A fork child finds both heaps unlocked, also when another thread of the parent was in one.
- A session (`usr::Session::run()`, `user/common/session.h`) is work that gives up as a whole when an allocation fails: all blocks that
  the thread allocated in it are freed, and `run()` returns false. The code in it needs no checks. No destructor runs, so it may own
  nothing but such blocks, hold no lock, and not free or grow blocks from before.
  - The blocks are in a list with its links at the end of each block, and a flag in the block header: 16 bytes per block on 64 bits,
    nothing outside of a session. A block that grows or moves stays in the list.
  - The list changes under the heap lock, so another thread may free a block of a session. It may not keep one: if the session
    fails later, the block is freed.
  - In a session inside another one, a failure ends only the inner one. If it succeeds, its blocks belong to the outer one.
  - Each thread has its own session, `heap_session()` works like `heap_ring()`.
- `threadtest` covers it. A `usr::malloc` with its `usr::free` took 21 ns, 11 ns without the lock (x86_64, QEMU with KVM).
