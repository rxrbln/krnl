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
and lazy), demand-paged boot-module files, CoW write faults, and guard pages.
Kernel user copies (`copy_from_user`/`copy_to_user`) fault in missing pages
through `fault_user_range()`. Lazy mappings therefore also work as syscall
buffers.

libc `mmap()` maps private anonymous memory with `kMapLazy` (demand-zero)
and `MAP_SHARED` anonymous memory with `kMapShared` (eager, survives fork
without CoW). Like BSS, the stack and every other `kMapLazy` user, a lazy
mapping is not charged against free memory when it is created. Running out
of memory surfaces at the first touch (the task is killed), not as
`MAP_FAILED`.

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

## Remaining limits

| Limit | Where | Effect |
|---|---|---|
| task slots: usable RAM / 128 KiB, 64 to 4194303 | `kern/main.cc` `init_limits()` | process and thread count |
| user window 1 GiB on x86_64, aarch64, riscv64 | each `hal.cc` | `user_vsize`: one process cannot use more, whatever the RAM |
| user window 4 MiB on mips64 | each `hal.cc` | `user_vsize` |
| page probing in the free-range search | `va_range_conflict()` | O(request pages) per successful lazy placement |
| `kRemap` new size capped at 64 MiB | `handle_remap()` | |
| contiguous metadata arrays | `Vec`, `PageArray` | large VMA lists or owned lists need physically contiguous pages |
| SHM mapping lookups during the free-range search | `VmMap::shm_overlap()` | linear in mapped SHM objects per step |
| persistent server SHM caches | `usr::ShmVaMap` users | objects of ended clients stay pinned until other clients come (gpu-srv: until the client exits) |
| `mprotect()` in libc is a no-op | `user/libc/libc.cc` | |
| libc heap (`grow_heap`) maps eagerly and never unmaps | `user/libc/libc.cc` | |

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
4. **Commit accounting** for lazy private writable mappings, so a
   demand-zero `mmap` can fail with `ENOMEM` up front instead of the task
   being killed on first touch (policy decision: strict or overcommit).
5. **PMM**: a free-run summary (one bit per bitmap word) or a buddy allocator
   for contiguous requests once DMA and metadata pressure grows. Kernel
   metadata arrays should not need physically contiguous memory: a
   page-vector or a small slab for `Vma`/`ShmObject`-sized records.
6. **SHM mappings in the VA index**: keep mapped SHM ranges sorted by VA (or
   as a VMA kind), so the free-range search skips them by bisection instead
   of a linear scan over the process's SHM references.
7. **Server cache eviction**: release cached client SHM mappings when the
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
- libctest: 64 rounds of a 512 KiB demand-zero private `mmap` (same VA every
  round) and `MAP_SHARED` anonymous memory across `fork`.
- Host: `tmp/vmmap_test.cc` (randomized `VmMap` insert, first fit and
  split/unmap against a page bitmap) and `tmp/pmm_test.cc` (randomized
  single and contiguous PMM allocations).

## Heaps of a program

- libc has its heap (`malloc`), libusr has another one (`usr::malloc`): that of programs without libc, and of libGL, libvk and the
  shader compilers in all programs. Both are TLSF (`user/common/tlsf.h`) with a lock that takes no system call when it is free.
- The heap of libusr grows and waits with `usr::heap_ring()`, the ring of the calling thread. libusr has a weak function for
  programs with one thread, libc replaces it. The build checks that in all programs with both libraries (`heap-ring.ok`).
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
