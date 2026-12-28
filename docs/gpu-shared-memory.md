# GPU access to the memory of programs

Status: decided as the direction of the project (2026-12-17): avoid expensive copies and double shadow copies wherever possible,
in the long run zero copy, with DMA straight from and to the pages of programs, which the GPU reaches through its page tables. It
applies to all GPU drivers, old and new. Steps 0 and 1 are done. Step 2 is built in gpu-srv, libvk, intel-gen6 and the
software pipe; intel-xe has it on the branch xe-shm, not tested on the hardware yet.
"To check" marks what has not been verified in our code, in Linux or on hardware.

## Today

The ring only carries the request (`DrmReq`). The data is in a shared memory object of the client: 64 KiB for command
streams, up to `kDrmShmBulkBytes` (16 MiB) for large uploads, one round trip each. The cost is in the copies:

| Path | Copies by the CPU |
|---|---|
| `glBufferData`, then a draw | program -> copy in libGL -> shared memory -> GPU memory by gpu-srv |
| `glTexImage2D` | program -> copy in libGL -> converted into shared memory -> GPU memory by gpu-srv |
| Vulkan, host visible memory | program writes `Memory::shadow` -> shared memory -> GPU memory by gpu-srv |
| Reads | GPU memory -> shared memory -> program, after a wait |

- Writes between draws cost a copy by the GPU on top (`rect_upload()` of the Intel drivers), so that they stay in order.
- Vulkan compares mapped memory with a second copy (`Memory::known`) and sends only the bytes that changed. That replaced sending
  all of it with every submit, but it is a double shadow copy, and the comparison reads the whole object. Shared buffers remove both.
- Measured on the G86 (nv-tesla) by its session: with the piglit test streaming-texture-leak about 30 % of the samples are in the copy of
  gpu-srv from the shared memory into the staging memory of the driver.
- A BO with `kGemFlagShm` can be mapped by the client, but it has one page and the GPU does not see it.

## Goal

Memory that the program and the GPU both use, with no copy, or with one copy that the GPU makes. Three kinds:

1. **Shared staging**: the program writes into shared memory, the GPU copies from there to its place. Works for every card
   that can read system memory, also without page tables.
2. **Shared buffers**: the GPU uses the shared memory itself as vertex, index, uniform or storage buffer.
3. **User memory**: the GPU reads pages that the program has allocated itself.

## What the cards can do

| Driver | Way to system memory | Today | Usable for |
|---|---|---|---|
| intel-gen6 | global GTT, any page below 2^40 (2^39 on Haswell), cached entries see the CPU cache | shared buffers, BOs in system memory (`hw_sys_take`) | 1, 2, 3 |
| intel-xe | page tables, 4 KiB pages over PCIe, snooped | BOs in system memory (`hw_sys_take`), each below 4 GiB | 1, 2, 3 |
| amd-gcn | GART, 4 KiB pages below 2^40, snooped; at most 8 times the size of the video memory | shared buffers (not yet run on hardware) | 1, 2, 3 |
| nv-tesla | page tables of the channel, 4 KiB pages, snooped | own staging memory, one page table of 32 MiB | 1, 2, 3 |
| nv-fermi | page tables of the channel | none: staging memory is in video memory | 1, 2, 3 once system pages are mapped |
| amd-r600, amd-r300 | PCIe GART (only known from Linux, `r600.c`, `r300.c`) | no code | 1, 2 to check |
| ati-radeon | PCI GART, 32-bit addresses (only known from Linux, `RADEON_AIC_*` in `r100.c`) | no code | 1, 2 to check |
| intel-i915, intel-i965 | GTT; all their memory is system memory, 32 and 36-bit addresses | own pages only | 1, 2 |
| matrox-mga | no page table: bus master with physical addresses; `TEXORG` can name system memory | commands, vertices, uploads and reads by staging | 1, in contiguous pieces |
| virtio-gpu | page lists (`RESOURCE_ATTACH_BACKING`), the host copies | own window | 1 |
| no GPU (boot-fb, bochs) | the CPU draws | reads shared memory | 2 without any copy |

The GPUs of Gen6 and Gen7.5 have a page table per program as well (PPGTT: 2 GB, 4 KiB pages), in a format of its own. The
table of the CPU cannot be shared. Memory has to be present while the GPU uses it, as it cannot wait for a page (to check).

## Interface

**Kernel**
- Shared memory objects already consist of single pages, and `kDmaAlloc` with `op_flags` 1 returns the bus address of one
  page and keeps the object alive. Needed: the same for a range, with an array of addresses. 64 MiB are 16384 calls now.
- `kShmCreate` with a highest address without `kShmDma`, so that single pages can come from below 4 GiB for old cards.
- Kind 3: a call that gives a server the pages of a range of the calling client and holds them until it lets go.
  Copy on write after `fork()`, `kUnmap` and lazy pages have to be settled first: the held pages stay with the GPU, and
  the program must not get other pages for the same range unnoticed.

**gpu-srv and drivers**
- `kGemCreate` with `kGemFlagBuffer | kGemFlagShm` returns a BO of any size with `shm_id`; the client maps it. gpu-srv allocates the
  pages. For kinds 1 and 2 a client never names memory to hold, and it never sees bus or GPU addresses.
- A pair of hooks beside `hw_sys_take`/`hw_sys_give`: `hw_sys_map` and `hw_sys_unmap` (see Shared buffers). The BO gets
  an offset past the end of video memory like those of `hw_sys_take`, so draws and copies need no change.
- `hw_sys_unmap` does not wait. gpu-srv calls it once the token of `hw_fence` has passed; a driver needs that pair of hooks first.
- A flag for memory that the GPU only reads. It is a wish, not a guarantee: not every page table has a bit for it (to check on Gfx12).
- No new commands for uploads: `kPipeCopyTexBuffer` and `kPipeCopyBuffer` with the shared BO as the source, and as the target for reads.
  A driver without the hooks copies with the CPU from the shared memory, one copy less than today.
- A cap bit, `kDrmCapShmBuffer`, tells the client that such BOs exist. CPU and GPU always see each other's writes in them.
- The fence of `kPipeQuery` tells the client when a piece of staging memory is free again.

**libGL and libvk**
- Vulkan: `vkMapMemory` returns the address in the shared BO. The shadow copy and the upload at each submit go away.
  Drivers without shared BOs keep them.
- GL buffers: `GlBuffer::ptr` points into the shared BO. `glBufferData` on a buffer in use takes a new BO, the old one is
  released by its fence. Persistent mappings (`GL_ARB_buffer_storage`, branch `gl4`) are the first user: libGL compares them with
  their last state before each draw there, which shared buffers make unnecessary.
- Textures: converted once, straight into a staging ring. Pixel buffer objects are the source without any copy.

## Shared buffers

The interface of step 2 (`include/abi/drm.h`, `gpu/drivers/fb_drv.h`), built in `gpu/gpu-srv/shared_buf.h`.

**Create.** `kGemCreate` with `kGemFlagBuffer | kGemFlagShm` and `width` bytes. The client may ask for it when `DrmResp::caps` of
`kGetResources` has `kDrmCapShmBuffer`.
- The answer has the handle and `shm_id`. The client maps that with `kShmMap`. The object has whole pages, filled with 0.
- `kErrInval`: no size, or more than a BO can have. `kErrNoMem`: no pages, no room in the page table of the GPU, or the limit
  of the client is reached. The client can then create a buffer without `kGemFlagShm`.
- Without the cap bit gpu-srv ignores the flag, as it does today: the buffer is an ordinary one and `shm_id` is 0.
- With `kGemFlagTexture` the flag is ignored in every case.

**Use.** The handle works in every command that takes a buffer: vertices, indices, constants, storage, texel buffers, stream output,
indirect arguments, both sides of copies, `kBufWrite`, `kBufRead`. There are no new commands.
- `shm_id` is no `cs_shm_id`: gpu-srv refuses it for commands and results.

**Order between CPU and GPU.** Commands among each other keep their order as with any buffer. For the CPU:
- What the client wrote before `kCsSubmit` is seen by the commands of that submit.
- From then until a fence behind the last command that uses a byte, gpu-srv and the GPU may read it at any time and more than once.
  The client does not write bytes that those commands read, and does not touch bytes that they write. If it does, the
  values are undefined for this client, and nothing else is harmed.
- What commands wrote is in memory for the CPU once the result of a later `kPipeQuery` of type `kFence` is available.
- A client that wants to write earlier takes other memory. gpu-srv does not copy a shared buffer because it is in use.
- There is no flush and no invalidation, so Vulkan can report the memory as `HOST_COHERENT` and `HOST_CACHED`.

**Life.** The pages stay until three things are done: `kGemClose`, the fence of the last work that uses the buffer, and the `kShmUnmap`
of the client. The order of the first and the last does not matter.
- The end of the client counts as `kGemClose` and `kShmUnmap`.
- The object is never used for a second buffer, as a client may still have the first one mapped.
- After a reset that failed, no fence passes. gpu-srv holds the pages, and they still count for the limits (see Rules).
- When gpu-srv ends, the kernel holds the pages until the next driver has stopped the GPU, if the driver has asked for that with
  `kDevMapPciDmaKeep` (see Rules). This covers every object whose bus addresses gpu-srv has asked for, also while a client has it
  mapped: `release_task_shm()` moves the reference of gpu-srv, and the client only has one of its own. An object without that
  request is freed, and the GPU cannot know it. tasktest has a client with such a mapping when the driver ends or is killed.

**Limits.** Both end in `kErrNoMem`, and gpu-srv checks both before it creates the object.
- All clients: `sys_limit`, half of the RAM, is one budget for shared buffers and `hw_sys_take` together. `sys_used` is the only count
  of it. gpu-srv adds the shared buffers, the driver what `hw_sys_take` holds, its own uses included, and both compare with it.
- intel-xe counts in a `sys_bytes` of its own today. It changes to `sys_used` in the commit that adds its `hw_sys_map`;
  before that the driver has no shared buffers that could be missing in its count. amd-gcn has made this change.
- A driver whose page table reaches less than that sets `sys_reach`, and `sys_limit` is at most this. On intel-gen6 it is three
  quarters of the global GTT behind the aperture; the rest is for the driver.
- One client: half of `sys_limit` in shared buffers, at most a quarter of the RAM, counted by gpu-srv alone.
  `kGetResources` reports it in MiB (`DrmResp::vram_off`), and libvk as the size of the heap of host-visible memory.
- Bytes count until gpu-srv has let go of the pages, not only until `kGemClose`. Whole pages count.

**Who may map it.** gpu-srv creates the object (`kShmCreate` with `kShmDmaPages`) and grants it to one client, the one that sent
`kGemCreate`. No other program can map it.

**Driver.**
- `hw_sys_map(bus, count, page, cpu, off)`: `bus` has the address of each page. No page ends above `sys_max_addr`. `page` is the
  page size of the CPU, so 8 KiB need two entries of 4 KiB. When it returns `false`, also after some of the pages, the driver has
  left no entry behind and the TLB is clear; gpu-srv then frees the pages and answers `kErrNoMem`.
- `hw_sys_unmap(off)`: called once the token of `hw_fence` has passed, and the pages go back to the kernel when it returns. The
  entries are clear by then, and no request that starts later uses old ones from a TLB. Running work cannot name the pages.
- What the client wrote before `kCsSubmit` has to be seen by that submit, even if the GPU read other bytes of the same cache line in
  an earlier one. So a driver with `hw_sys_map` invalidates the read caches of the GPU (vertex, index, constant, texture, data)
  between two submits of which the first read shared memory, and keeps no copy of the contents of a shared buffer across submits.
- A reset of the GPU keeps the mappings. After one that failed, `hw_sys_unmap` is not called any more.
- gpu-srv sets `kDrmCapShmBuffer` when the driver has the pair and `hw_fence`, or when the pipe runs in software, which reads the
  pages directly. A driver with neither keeps the paths of today. A fixed-function driver (`draw_tris`) with `hw_sys_map`
  gets its shared buffers mapped like a `pipe_draw` driver; one without it shares them with the CPU, as tnl reads the
  vertices there.

**Not part of this step**
- A flag for memory that the GPU only reads: nothing would use it yet.
- Shared memory only as the source and target of copies, for cards that cannot draw from it (step 4). It needs a cap bit
  of its own, as `kDrmCapShmBuffer` promises all uses.

## Rules

- **gpu-srv never trusts shared memory twice.** The program can change it at any time. What is checked (indirect
  arguments) is copied first. Commands, descriptors and shaders never come from memory that the client can still write.
- **Sizes and offsets** come from the checked command and are compared with the BO without overflow.
- **Completion** is written by gpu-srv or the GPU only, not to memory that the client can write.
- **The hardware limits what it fetches**: each vertex, index and storage buffer is given to it with its size. An index range from the
  client or from shared indices only helps to order the work; it is never a limit, as the program can make it untrue.
- **Pages are free again only after the fence**, also when the client ends, and after a driver crash only when the next
  driver has stopped the GPU. After a reset that failed (`kResetGpuDown`) no fence passes any more: the pages stay held until a
  reset of the device works. The kernel part for a crash exists (`kDevMapPciDmaKeep`) and covers shared memory whose
  bus addresses the driver has asked for.
- **Whole pages only.** The GPU sees the rest of a page too, so nothing of gpu-srv or another program may be in it.
- **A limit per client** that counts held pages of all kinds, beside `sys_limit` for all clients together (see Shared buffers).
- **Addresses.** A page above the limit of the card is not mapped but goes through staging.
- **Page size.** A CPU page of 8 KiB needs two GPU entries.
- **Byte order.** Shared buffers hold what the program wrote. On big-endian machines the card must swap, or the data goes
  through staging with a swap. Comes with the big-endian work.
- **Caches.** Where the GPU does not see the CPU cache, the driver has no `hw_sys_map`, and nothing is shared.
  The caches of the GPU itself are flushed between batches: it may miss what the CPU writes during one, which GL and Vulkan allow.

## Measured

See also [Checking GPU core, memory and fabric clocks](device-performance.md#gpu-clocks-and-rendering).

Microseconds for one transfer, until the GPU is done. The program checks the data of every transfer. Median over at least 500 ms per line,
from `xferbench -t 500`.

**Without shared buffers.** Surface Pro 3 (Haswell GT3, 8 GiB), kernel ada2b6fe, gpu-srv, libGL and libvk of 7b491ed7.
The CPU ran at 759 MHz before and at 759 to 1700 MHz after the series. 64 copies of 4 KiB, a line for the speed of the CPU alone, took
6 us at the start, 8 us before the Vulkan half and 9 us at the end: the later lines are slower for this reason, too.

| Path | 4 KiB | 64 KiB | 1 MiB | 16 MiB | 64 MiB | CPU time at 16 MiB: program, gpu-srv |
|---|---|---|---|---|---|---|
| `glBufferData` | 62 | 98 | 810 | 13704 | 53286 | 7297, 6757 |
| `glBufferSubData`, buffer in use | 88 | 124 | 854 | 14027 | 53856 | 7222, 6667 |
| 16 writes of 4 KiB into a buffer of this size, a draw after each | 528 | 539 | 539 | 550 | 551 | 341, 441 |
| `glTexImage2D` RGBA | 62 | 84 | 582 | 9641 | 37699 | 4038, 5577 |
| `glTexImage2D` RGB | 66 | 144 | 1175 | 18322 | 71568 | 10370, 9630 |
| `glReadPixels` RGBA | 17 | 67 | 851 | 15376 | 58578 | 2941, 14118 |
| `glGetBufferSubData` | 13 | 47 | 670 | 12178 | 47641 | 6341, 5854 |
| Vulkan, mapped memory, 4 KiB changed | 53 | 68 | 280 | 4079 | 13535 | 4062, 39 |
| Vulkan, mapped memory, all written | 53 | 139 | 1689 | 31830 | 132072 | 15625, 15625 |
| Vulkan, staging buffer to image | 46 | 128 | 1823 | 32032 | 132342 | 18125, 14375 |
| Vulkan, read back | 40 | 97 | 1379 | 24159 | 95631 | 15714, 9048 |

- A draw that the program waits for takes 31 us without any data. This is the floor of each line for small sizes.
- From 1 MiB on it is the CPU that copies, at 1.2 to 1.8 GB/s in libGL and 0.5 GB/s in libvk, which also compares and copies its shadow.

**With a shared buffer**, same machine, kernel and gpu-srv. `shmbuf speed` writes every texel with the CPU and has the GPU copy them into an
image, then has the GPU copy them back and reads every texel. The staging lines of `xferbench` ran directly after it. Both programs do not
fill and check the data in the same way, so this shows the order of magnitude, not an exact factor.

| Size | Staging buffer of libvk to image | Shared buffer to image | Image to shared buffer, read |
|---|---|---|---|
| 4 KiB | 53 | 33 | 33 |
| 64 KiB | 127 | 37 | 41 |
| 256 KiB | 439 | 81 | 97 |
| 1 MiB | 1929 | 273 | 362 |
| 4 MiB | 7846 | 1155 | 1423 |
| 16 MiB | 28478 | 5201 | 5508 |

**libvk with shared buffers**, same machine and kernel, `xferbench vk -t 250` with the programs and gpu-srv of b5267f96. Median in us, in
brackets the values of the first table:

| Path | 4 KiB | 64 KiB | 1 MiB | 16 MiB | 64 MiB |
|---|---|---|---|---|---|
| Mapped memory, 4 KiB changed | 27 (53) | 28 (68) | 25 (280) | 27 (4079) | 26 (13535) |
| Mapped memory, all written | 25 (53) | 32 (139) | 306 (1689) | 6470 (31830) | 26763 (132072) |
| Staging buffer to image | 26 (46) | 36 (128) | 307 (1823) | 6593 (32032) | 26812 (132342) |
| Read back | 25 (40) | 36 (97) | 378 (1379) | 6566 (24159) | 26129 (95631) |

- 64 copies of 4 KiB by the CPU alone took 6 us at the start and at the end, so the clock did not drop.

- The CPU and the GPU share a limit for heat. Under load for minutes the clock drops, so a series needs pauses, and the speed of the CPU
  with it. `/dev/cpupower` shows the clock.
- Stores by a compute shader against draws, for small writes into buffers in use: draws are faster above 1 KiB on Gen7.5 and above 2 KiB
  on Gen6 (`HwCaps::max_store`).
- One small part that the driver refused used to send a whole read through the uncached window: Vulkan needed 8070 us to read back
  256 KiB. Since fec643a8 only that part goes there, and it takes 378 us.

## Steps

Each step can be merged on its own and is measured against step 0.

0. **Measure**: a test program for buffer and texture uploads, streaming, and reads from 4 KiB to 64 MiB, in MB/s and CPU time.
1. **Kernel**: addresses of a range, highest address for single pages. Tests in tasktest.
2. **Shared buffers** in gpu-srv with the software path, then `hw_sys_map` for intel-gen6. Vulkan first, it gains the most. This
   was waiting for the rework of `VkFence` and `vkQueueSubmit`, which is in main now: a fence signals when the GPU is done.
3. **Buffers of libGL**, with new memory for buffers in use.
4. **Staging** for textures and reads from a BO, intel-gen6 and the CPU copy for all others.
5. **Other new cards**, each by the session that owns the driver: intel-xe; amd-gcn (built, with pipe_tex_copy from a buffer;
   needs a run on the Kabini);
   nv-tesla, which needs more page tables and an allocator for the window; nv-fermi, which needs system pages first.
6. **Old cards**: i965 and i915 with the GTT, r600 and r300 with the PCIe GART, radeon with the PCI GART, then mga with
   contiguous staging pieces of at most `kDmaAllocMaxPages`. A card of each kind has to be at hand for the test.
7. **User memory**: the kernel call, then `VK_EXT_external_memory_host` and large `glTexImage2D` calls. Here the client does name the
   memory, against the rule for kinds 1 and 2. It is part of the goal; how the pages are held safely (see Interface, kind 3)
   has to be settled before it is built.
8. **Page tables per program** (PPGTT on Gen6 and Gen7.5, VMIDs on GCN, a VM per client on NVIDIA). They keep shaders out of the
   memory of others and are the condition for command buffers written by the program itself.

## Open

- **The kernel ends a request after 5 s** (`kIpcReplyTimeoutTicks`). gpu-srv serves other clients between the pieces of a long copy, but
  the client that copies still waits in one request. A copy that takes longer is reported as failed although it goes on.
- Vertex data in system memory over PCIe is slower for the GPU than video memory. Cards with their own memory should keep
  static buffers there and use shared memory for data that changes. Step 0 has to show where the limit is.
- Whether the driver of a card may read pages that the program is writing at the same time without harm: the result may be
  wrong for this program, but the GPU must not lock up. Index buffers are the case to test.
