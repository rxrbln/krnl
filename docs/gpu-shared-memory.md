# GPU access to the memory of programs

Status: decided as the direction of the project (2026-12-17): avoid expensive copies and double shadow copies wherever possible,
in the long run zero copy, with DMA straight from and to the pages of programs, which the GPU reaches through its page tables. It
applies to all GPU drivers, old and new. The kernel part of step 1 is in main, the rest is not built yet.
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
| intel-gen6 | global GTT, any page below 2^40 (2^39 on Haswell), cached entries see the CPU cache | own pages only | 1, 2, 3 |
| intel-xe | page tables, 4 KiB pages over PCIe, snooped | BOs in system memory (`hw_sys_take`), each below 4 GiB | 1, 2, 3 |
| amd-gcn | GART, 4 KiB pages below 2^40, snooped; at most 8 times the size of the video memory | BOs in system memory (`hw_sys_take`) | 1, 2, 3 |
| nv-tesla | page tables of the channel, 4 KiB pages, snooped | own staging memory, one page table of 32 MiB | 1, 2, 3 |
| nv-fermi | page tables of the channel | none: staging memory is in video memory | 1, 2, 3 once system pages are mapped |
| amd-r600, amd-r300 | PCIe GART (only known from Linux, `r600.c`, `r300.c`) | no code | 1, 2 to check |
| ati-radeon | PCI GART, 32-bit addresses (only known from Linux, `RADEON_AIC_*` in `r100.c`) | no code | 1, 2 to check |
| intel-i915, intel-i965 | GTT; all their memory is system memory, 32 and 36-bit addresses | own pages only | 1, 2 |
| matrox-mga | no page table: bus master with physical addresses; `TEXORG` can name system memory | command DMA only | 1, in contiguous pieces |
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
- A pair of hooks beside `hw_sys_take`/`hw_sys_give`: `hw_sys_map(pages, count, flags, off)` and `hw_sys_unmap(off)`. The BO gets
  an offset past the end of video memory like those of `hw_sys_take`, so draws and copies need no change.
- `hw_sys_unmap` does not wait. gpu-srv calls it once the token of `hw_fence` has passed; a driver needs that pair of hooks first.
- A flag for memory that the GPU only reads. It is a wish, not a guarantee: not every page table has a bit for it (to check on Gfx12).
- No new commands for uploads: `kPipeCopyTexBuffer` and `kPipeCopyBuffer` with the shared BO as the source, and as the target for reads.
  A driver without the hooks copies with the CPU from the shared memory, one copy less than today.
- A cap bit tells the client that such BOs exist, a second one that CPU and GPU see each other's writes without a flush.
- The fence of `kPipeQuery` tells the client when a piece of staging memory is free again.

**libGL and libvk**
- Vulkan: `vkMapMemory` returns the address in the shared BO. The shadow copy and the upload at each submit go away.
  Drivers without shared BOs keep them.
- GL buffers: `GlBuffer::ptr` points into the shared BO. `glBufferData` on a buffer in use takes a new BO, the old one is
  released by its fence. Persistent mappings (`GL_ARB_buffer_storage`, branch `gl4`) are the first user: libGL compares them with
  their last state before each draw there, which shared buffers make unnecessary.
- Textures: converted once, straight into a staging ring. Pixel buffer objects are the source without any copy.

## Rules

- **gpu-srv never trusts shared memory twice.** The program can change it at any time. What is checked (indirect
  arguments) is copied first. Commands, descriptors and shaders never come from memory that the client can still write.
- **Sizes and offsets** come from the checked command and are compared with the BO without overflow.
- **Completion** is written by gpu-srv or the GPU only, not to memory that the client can write.
- **The hardware limits what it fetches**: each vertex, index and storage buffer is given to it with its size. An index range from the
  client or from shared indices only helps to order the work; it is never a limit, as the program can make it untrue.
- **Pages are free again only after the fence**, also when the client ends, and after a driver crash only when the next
  driver has stopped the GPU. After a reset that failed (`kResetGpuDown`) no fence passes any more: the pages stay held until a
  reset of the device works. The kernel part for a crash exists (`kDevMapPciDmaKeep`, branch `hsw-dma`) and covers pinned
  shared memory.
- **Whole pages only.** The GPU sees the rest of a page too, so nothing of gpu-srv or another program may be in it.
- **A limit per client** that counts held pages of all kinds, beside `sys_limit` for all clients together.
- **Addresses.** A page above the limit of the card is not mapped but goes through staging.
- **Page size.** A CPU page of 8 KiB needs two GPU entries.
- **Byte order.** Shared buffers hold what the program wrote. On big-endian machines the card must swap, or the data goes
  through staging with a swap. Comes with the big-endian work.
- **Caches.** Where the GPU does not see the CPU cache, the client flushes the range before the submit.
  The caches of the GPU itself are flushed between batches: it may miss what the CPU writes during one, which GL and Vulkan allow.

## Steps

Each step can be merged on its own and is measured against step 0.

0. **Measure**: a test program for buffer and texture uploads, streaming, and reads from 4 KiB to 64 MiB, in MB/s and CPU time.
1. **Kernel**: addresses of a range, highest address for single pages. Tests in tasktest.
2. **Shared buffers** in gpu-srv with the software path, then `hw_sys_map` for intel-gen6. Vulkan first, it gains the most. This
   was waiting for the rework of `VkFence` and `vkQueueSubmit`, which is in main now: a fence signals when the GPU is done.
3. **Buffers of libGL**, with new memory for buffers in use.
4. **Staging** for textures and reads from a BO, intel-gen6 and the CPU copy for all others.
5. **Other new cards**, each by the session that owns the driver: intel-xe; amd-gcn, where `sys_take()` already maps single pages;
   nv-tesla, which needs more page tables and an allocator for the window; nv-fermi, which needs system pages first.
6. **Old cards**: i965 and i915 with the GTT, r600 and r300 with the PCIe GART, radeon with the PCI GART, then mga with
   contiguous staging pieces of at most `kDmaAllocMaxPages`. A card of each kind has to be at hand for the test.
7. **User memory**: the kernel call, then `VK_EXT_external_memory_host` and large `glTexImage2D` calls. Here the client does name the
   memory, against the rule for kinds 1 and 2. It is part of the goal; how the pages are held safely (see Interface, kind 3)
   has to be settled before it is built.
8. **Page tables per program** (PPGTT on Gen6 and Gen7.5, VMIDs on GCN, a VM per client on NVIDIA). They keep shaders out of the
   memory of others and are the condition for command buffers written by the program itself.

## Open

- Vertex data in system memory over PCIe is slower for the GPU than video memory. Cards with their own memory should keep
  static buffers there and use shared memory for data that changes. Step 0 has to show where the limit is.
- Whether the driver of a card may read pages that the program is writing at the same time without harm: the result may be
  wrong for this program, but the GPU must not lock up. Index buffers are the case to test.
