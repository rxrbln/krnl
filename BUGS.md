# krnl: API design & security findings

Copyright (C) 2026 René Rebe <rene@exactco.de>

Static review of `kern/`, `include/abi/`, `include/hal/`, all six HALs, and
spot checks of `fs/ext2-srv`, `user/init`, `user/rshd` (2026-12-11, nothing
executed). Line numbers refer to commit `8dc23ae`.

Severity: **C** = critical (reachable from an unprivileged task), **H** = high,
**M** = medium, **D** = API design.

### Remediation status (2026-12-14, branch `bugs-fix`)
- **Kernel & HAL Critical (`C1`–`C6`)**: **Fixed** — unified bounds-checked `emit_read_result`/`validate_shm_range` (`C1`, `M5`, `D4`), per-SHM ACL + unmap/refcount + Core 1 CAS retain (`C2`, `C3`), `CR0.WP` + `handle_protect` `kPageFlagCow` propagation + D/W-bit checks in `copy_to_user` across x86/x86_64/ppc64/mips64/sparc64 (`C4`), `cld` + user-mode-only trap frame save + supervisor stack-switch guards across x86/x86_64/riscv64/aarch64/ppc/ppc64/mips64 (`C5`), and authenticated IPC replies (`C6`).
- **Kernel & HAL High (`H1`–`H10`)**: **Fixed** — uid/gid inheritance on all spawn paths incl. Core 1 (`H1`), zeroed IPC msg credentials (`H2`), normalized path resolution (`H3`), saved `pending_open_flags` (`H4`), `kill_aspace_threads` on reap/exec (`H5`), isolated Core 1 fault handling + free-slot handoff (`H6`), exclusive PCI bind + MSI vector/arch validation + IRQ owner cleanup (`H7`), service squatting & global bind guards (`H8`), overflow-safe/cross-page ELF loader (`H9`), and full 64-entry MIPS64 TLB flush (`H10`).
- **Kernel & Server Medium**: **Fixed** `M1`–`M6`, `M8` (CQ overflow guards), `M10`–`M11`, `M16` (RISC-V SUM), `M17` (x86 error-code stubs), `M18` (`rshd` now authenticates; see M18). Remaining lower-priority items: `M7` (`/proc` info filtering), `M13`, `M15`, and long-term `D1`–`D3`, `D5`, `D6`.
- **PCI BAR infrastructure (DESIGN.md §27)**: `M10` now fully resolved — every BAR mapping is sized from the probed BAR in a per-arch device VA window (no fixed page counts, no `fb_vsize`). `G-M3` Intel part resolved — i915/i965 map the whole BAR0, so the GTT inspection path is live. GART remains open.
- **GPU Critical & High (`G-C1`–`G-C5`, `G-H1`–`G-H9`)**: **Fixed** — BO/Z size validation & scissor clamping (`G-C1`), i965 mono length cap (`G-C2`), virtio-gpu lazy backing buffer (`G-C3`), int64/NaN-safe `sw_rast` (`G-C4`), exclusive PCI device ownership (`G-C5`), DRM master scanout/readback/modeset gating (`G-H1`), per-client SHM allowlist (`G-H2`), `RangeHeap` reclamation + GPU idle wait + `kClose` cleanup + no slot-0 eviction (`G-H3`), per-client shader ID namespacing & restore (`G-H4`), 64B-rounded pitch bounds checks (`G-H5`), 2 KiB i965 shader slots + overflow guard (`G-H6`), r300/r600 CP microcode guards (`G-H7`), GCN per-batch ring commits (`G-H8`), and a real GLSL 1.10/1.20 implementation on the programmable pipe ABI (`G-H9`, see below).
- **GPU Medium**: **Fixed** `G-M1`, `G-M2`, `G-M5`, `G-M7`, `G-M9`, `G-M14`. Partially fixed: `G-M10` (`GL_POSITION` eye transform, scissor / colour mask honoured by clears on the pipe path), `G-M11` (GLSL object tables, uniforms, VBO GPU copies and streaming are dynamically sized). Remaining: `G-M3` (GART), `G-M4` (big-endian wire format), `G-M6`, `G-M8`, `G-M12`, `G-M13`.

### SMB client and boot image (2026-12-23)
- **Small boot images**: m68k, sparc32, PReP and NuBus leave out `smb-srv`, `btrfs-srv`, `squashfs-srv` and `udf-srv`,
  as they do `gpu-srv`.

### Open after the PR #14–#24 merge (2026-12-14)
- **Rivr nc over loopback**: `printf 'GET ...' | /ext2/bin/nc 127.0.0.1 8082` exits 1 against the
  loopback httpd with an empty capture; ext2test uses `httpget` until this is understood.
- **Legacy write status** (`M9`): for writes without `kSqeFlagWaitReply` the kernel still maps a server
  status of 0 to `sqe.len`, so a server cannot report a zero-byte write.
- **Programs that a driver refuses**: libGL links a program before the driver compiles it, and the command that sends it has
  no answer. A shader beyond a limit of the driver, such as a loop longer than a jump reaches on Intel Gen6 and Gen7.5, links
  without an error, and its draws or dispatches fail with a line in the driver's log. The link should fail with that text in
  the info log (GL 4.6 section 7.3). Idea: compile at link time through a request that returns the result and the message.
  Variants that depend on later state can still fail at the draw.

---

## Critical

### C1. SHM read offset overflow: arbitrary physical memory write
- `kern/main.cc` all `kSqeFlagShm` read paths, e.g. 1752, 1803, 1852, 1869,
  1892, 1997, 2024, 2052, 2090, 2120, 2164, 2216, 2265, 2320, 2359, 2422,
  2509, 2545.
- Check `sqe.offset + sqe.len > page_size` wraps in 64-bit for
  `offset >= 2^64 - 2^32`; then `phys_write(g_shm_pages[id-1] + offset, ...)`
  is a raw identity store (`hal/riscv64/qemu-virt/hal.cc:333`,
  `hal/x86/pc-bios/hal.cc:417`).
- Content is attacker-controlled: write payload to `/proc/env`, read
  `/proc/env` with SHM flag. `kShmCreate` requires no capability.
- Same paths never check `g_shm_pages[idx] != 0` (freed SHM) → writes near PA 0.
- Read paths bound by `page_size`, write path (1625) by `shm_cap`: inconsistent.

### C2. SHM has no access control
- `handle_shm_map` (`kern/main.cc:3333`) maps any global `shm_id` for any task:
  all IPC buffers, fs block cache, DMA buffers are readable/writable.
- Servers map any `shm_id` named by a client (`fs/ext2-srv/main.cc:30`,
  `user/common/ring_client.h:117`) → confused deputy: client A makes a server
  read B's buffer into a file or write file data into B's buffer.

### C3. SHM use-after-free
- `handle_shm_unmap` / `release_task_shm` (`kern/main.cc:3358-3397`) free the
  pages but never remove the mappings from any aspace; the freed frame can be
  reused as page table or another task's memory while still mapped RW.
- SHM created with `refs = 0` and never mapped is leaked forever.
- Core 1 `kShmMap` (`kern/main.cc:5327`) maps without any refcount.

### C4. CoW / shared page protection bypass
- `handle_protect` (`kern/main.cc:4232-4235`) overwrites `owned_flags` and drops
  `kPageFlagCow`; RO pages shared at fork without CoW (`kern/main.cc:4489`) can
  be made writable → child writes parent's frames. Fork child lacks
  `kCapSuper`, parent (`sh`/`init`) has it → privilege escalation.
- i386: `CR0.WP` never set (`hal/x86/pc-bios/hal.cc:336-338`); mips64:
  `copy_to_user` checks only the V bit, not D (`hal/mips64/sgi-ip32/hal.cc:279-308`)
  → kernel writes through RO/CoW pages, `read()` in a child modifies the parent.
- x86_64: `CR0.WP` also never set explicitly (depends on firmware state).

### C5. Kernel-mode faults inside user copies are mishandled (all HALs)
- `copy_*_user` range-checks the user window but dereferences without a PTE
  walk, so a lazy / CoW / unmapped in-window page faults in kernel mode:
  - ppc32: trap always uses the SPRG2 stack top → nested DSI overwrites the live
    syscall frame; supervisor frame copied into task ctx
    (`hal/ppc32/mac99/trap.S`, `hal.cc:399`).
  - riscv64: `*g_current_task = *frame` also for S-mode traps
    (`hal/riscv64/qemu-virt/hal.cc:525`) → user ctx replaced by kernel frame
    (SPP=1), later `sret` into S-mode; `sscratch` re-armed with nested sp
    (`trap.S:90`) leaks stack.
  - aarch64: EL1 fault handled as user fault, eret to EL0 abandons the syscall
    without resetting SP_EL1 → stack depth lost each time, overflow into .bss
    (`hal/aarch64/qemu-virt/hal.cc:512-518`).
  - x86_64: `halt()` on any kernel-mode fault, even when resolved
    (`hal/x86_64/efi/hal.cc:1209-1220`) → any task stops the machine.
  - i386: kernel #PF frame (cs=0x08) stored into ctx, iret to ring 0; 8 bytes
    beyond the 68-byte frame accessed.
- x86 / x86_64: no `cld` on trap entry (`hal/x86/pc-bios/trap.S`,
  `hal/x86_64/efi/trap.S`) → `std; int $0x80` reverses kernel `rep movs`
  (i386 `hal_trap_handler` uses `rep movsl`).

### C6. Unauthenticated IPC replies
- `handle_ipc_reply` (`kern/main.cc:2939`) wakes whoever waits on
  `sqe.handle`; `req_id` is a global sequential counter → any `kCapServer` task
  forges replies (fids, stat results, status) for any other server's clients.
- `req_id 0` wakes every task blocked with `blocked_req_id == 0` (sleep, pipe,
  wait, irq waiters).
- Core 1 `kIpcReply` (`kern/main.cc:5338`) has no capability check at all.

---

## High

### H1. Stale / default uid
- `spawn_elf_task` (`kern/main.cc:5614-5757`) never sets `uid`/`gid`: child gets
  the previous occupant's values of the task slot (0 in fresh BSS); setuid drop
  is not inherited for boot-module spawns.
- All tasks default to uid 0; uid 0 may `kSetUid`, `kSetPrio`, `kSetAffinity`
  on any task (`kern/main.cc:4778`, `4799`, `4826`).

### H2. Stale credentials in IPC messages
- `handle_rename` (`kern/main.cc:1458-1470`) and `handle_close`
  (`kern/main.cc:2699-2707`) reuse the queue slot without setting
  `client_uid`/`client_gid`/`reserved` → server sees the previous request's uid.

### H3. Namespace bypass
- `handle_prefix_meta_op` (unlink/stat/mkdir, `kern/main.cc:1338`) and
  `handle_rename` (`kern/main.cc:1413`) ignore binds, whiteouts and
  `private_ns`; unlink/stat/mkdir also ignore cwd.
- Absolute paths are not normalized (`kern/main.cc:1126`): `/ext2/./x` escapes a
  whiteout on `/ext2/x`; `..` components are passed to servers.

### H4. Open mode bypass via resubmission
- Blocked `kOpen` completes on resubmit with the *new* SQE's `op_flags`
  (`kern/main.cc:1112`); ext2-srv checks write permission only at open
  (`fs/ext2-srv/main.cc:1073`) → open read-only, resubmit with `kOpenWrite`,
  get a writable fd on a read-only file.
- `pending_ipc_done` is consumed by whatever opcode comes next
  (`handle_chdir` 3928, `handle_prefix_meta_op` 1339, `handle_rename` 1414).

### H5. Threads outlive their address space
- `reap_task` (`kern/main.cc:3449`), kill/exit of the main task and
  `handle_exec` (`kern/main.cc:4610`) destroy the aspace and free its pages while
  threads sharing it stay runnable → execution on freed frames.

### H6. Core 1 multi-kernel path
- `on_user_fault` uses Core 0 `current_task()` and calls `schedule_next()` even
  when the fault comes from Core 1 (`kern/main.cc:5457-5545`) → wrong task
  killed, Core 0 state mutated concurrently from Core 1.
- Core 1 dispatch (`kern/main.cc:5253`) has no capability checks; `kServe`
  overwrites `g_c1.services[0]` and registers an arbitrary path on Core 0 via
  unsynchronized `g_xcore_mount_path`.
- Single handoff slots `g_xcore_spawn_task` / `g_c1_remote_rec`
  (`kern/main.cc:3691`, `5120`): a second `kSpawnCore1` overwrites the record
  (leaks first task's pages); first task's exit (`kern/main.cc:687-708`) then
  destroys the second task's aspace while it runs. Slot choice 2/3 can
  overwrite a live task.
- riscv: `sfence` on destroy is local to the hart while Core 0 destroys Core 1
  aspaces (mitigated by per-switch ASID flush on non-boot harts).

### H7. Device delegation equals kernel privilege
- No IOMMU. Any `kCapServer` task writes `bind BB:SS.F drv <pid>` to
  `/dev/pci` (`kern/main.cc:1493-1572`) → takes ownership of any device and
  enables bus mastering → DMA to all physical memory.
- MSI setup (`kern/main.cc:3114-3153`) writes x86 address `0xFEE00000` on every
  arch with a user-chosen vector (can target arbitrary IDT vectors).
- `kIrqClaim` accepts any IRQ number for console/blk/net caps
  (`kern/main.cc:4650`); `g_irq_owner` is a slot bitmask never cleared on reap →
  next task in the slot inherits IRQ ownership.
- `task_grant_io` on i386/x86_64 sets IOPL 3 without a TSS I/O bitmap
  (`hal/x86/pc-bios/hal.cc:572`, `hal/x86_64/efi/hal.cc:853`): all ports,
  `cli`/`sti`, PCI config 0xCF8/0xCFC, reset via 0xCF9. Also granted to threads
  (`kern/main.cc:4321`), for any PCI device with an I/O BAR and `kDevMap`
  `op_flags == 5`.

### H8. Service squatting / global binds
- `kServe` (`kern/main.cc:880`) has no uniqueness or authority check over the
  path; any `kCapServer` task can take `/dev/cons` before the real server or
  after it exits.
- `kBind` by a server writes the global `g_binds` (`kern/main.cc:912`),
  affecting every non-private task.

### H9. ELF loader trusts user-supplied images (`kSpawnElfBuf`, `kExec`)
- `load_segment` (`kern/elf.cc`): `p_offset + p_filesz` overflow → copies kernel
  memory before `g_elf_stage` into a user page (disclosure); same for
  `PT_DYNAMIC` `p_offset + p_filesz`, `vaddr_to_file_off`, 64-bit
  `e_phoff + i * phentsize`.
- Relocation write at page offset `0xFFC` (8-byte word) spills into the adjacent
  physical page (`find_loaded_pa` + `phys_write`).
- `ElfLoadResult` tracks 16 pages only (`kern/elf.h`): extra pages leak on exit,
  relocations into them fail; a huge `p_memsz` exhausts RAM permanently.
- Pages allocated before a failure in `load_elf` are not freed.

### H10. HAL: stale TLB entries on mips64
- `aspace_destroy` scans 48 TLB entries while `tlb_init` uses 64 (R10000)
  (`hal/mips64/sgi-ip32/hal.cc:175`); ASID reused without flush → new process can
  reach the previous owner's freed frames.

### H11. ext2-srv ignores permission bits on open
- **Fixed** (2026-12-23): all file servers check owner, group and other bits with the same code (`user/common/access.h`,
  `user/common/path_walk.h`, docs/users.md). `scripts/test-access.cc` and `scripts/test-users.py` cover it, and the
  `uid_perm` self-test is back.

### H12. No file locks
- **Fixed** for `fcntl()`: `ext2-srv` has record locks (`FileControl::kSetLock`); servers without locks return an error. There
  is no `flock()`.

---

## Medium

- **M1** Spawn fd inheritance does not bump socket refcounts
  (`kern/main.cc:3751-3762`). Shared `kService` fds (fork/dup2/spawn): every
  close sends `kClose` for the same server fid (`kern/main.cc:2695`) → server
  frees and reuses the fid while another holder still uses it.
- **M2** Fork error path calls `reap_task(child)` on a slot still holding the
  previous occupant's fd table (`kern/main.cc:4452`, `4457`, `4463`, ...) → closes
  foreign pipe ends.
- **M3** No process relationship: `kWait`/`kWaitAny` reap any task
  (`kern/main.cc:4034`); `kSignal` with `kCapConsole`/`kCapSpawn` hits any
  non-server task regardless of uid (`kern/main.cc:3882`).
- **M4** Servers space SHM slots by 4 KiB per `shm_id`
  (`fs/ext2-srv/main.cc:33`, `user/common/ring_client.h:119`) while `kShmMap`
  maps up to 4 pages → mappings of `shm_id+1..+3` overlaid. Servers use
  `msg.shm_offset` unchecked (`fs/ext2-srv/main.cc:1129` ff.).
- **M5** SHM write path truncates the 64-bit offset to `uint32_t shm_offset`
  after the (wrapping) check (`kern/main.cc:1633`, `2637`).
- **M6** `/dev/urandom` is xoshiro256** seeded from timer/RTC, not a CSPRNG
  (`kern/main.cc:2229`).
  *Resolved: ChaCha20, seeded from RDSEED/RDRAND and interrupt timing (`kern/random.cc`); `/dev/random` waits for a good
  seed.*
- **M7** Information exposure to every task: `/proc/<pid>/status` incl. caps,
  `/proc/<pid>/fds`, `/proc/top`, `/dev/klog`, `/dev/pci`, `/boot/*`.
  *`/proc/cmdline` is for uid 0 only since 2026-12-23, and paths in `/dev` that a server opens to nobody else.*
- **M8** Fallback ring path writes back user-owned `sq_tail`/`cq_head`
  (`kern/main.cc:5096`) → lost updates; neither ring path checks CQ overflow.
- **M9** Service `kRead` returns `sqe.len` regardless of server result
  (`kern/main.cc:2658`); `kWrite` returns before the server processed it →
  errors and short reads are lost.
  *Reads resolved (2026-12-29): a server's 0 is the end of the file. Writes: see "Legacy write status".*
- **M10** MMIO/framebuffer mappings use fixed page counts (8/4/2/1, 80 FB pages,
  `fb_vsize`) independent of BAR size (`kern/main.cc:3024-3069`, `3174`) → may
  map neighbouring devices' registers.
  *Resolved (`pci-bars`): BAR-sized mappings via `pci_map_bar()` / `dev_map_alloc()`.*
- **M11** `kDmaAlloc` pages not tracked in `owned_pages` → leaked on exit; mapped
  at an unchecked caller VA (`kern/main.cc:3289-3296`).
- **M12** FPU/SIMD state not saved: x86_64 XMM and i386 x87 leak across tasks;
  aarch64 depends on reset CPACR_EL1.
  *Resolved: every HAL with an FPU saves and restores it, and a new task starts with a zero image.*
- **M13** ppc32 installs only vectors 0x300/0x400/0x700/0x900/0xC00
  (`hal/ppc32/mac99/hal.cc:437-441`); FP-unavailable, alignment and external
  interrupt vectors run firmware leftovers.
- **M14** Shared framebuffer page table `g_fb_pt` on i386/x86_64
  (`hal/x86/pc-bios/hal.cc:243/381`, `hal/x86_64/efi/hal.cc:393/516`): mappings
  outlive processes, unmap in one aspace affects all.
  *Resolved: the framebuffer is mapped into each address space (`dev_map_alloc()`).*
- **M15** Kernel register values leak on first user entry
  (`hal_enter_user_mode_asm` sets only pc/sp/arg on all arches; mips `k0` holds
  `&TrapFrame` after every eret).
- **M16** No SMEP/SMAP/PAN/PXN; riscv kernel RAM mapped RWX
  (`hal/riscv64/qemu-virt/hal.cc:250`); riscv SUM left set if a copy faults;
  `aspace_map_page` never validates the PA.
  *SMEP and SMAP, RISC-V's SUM and AArch64's PAN are in use (2026-12-29). Open: W^X for the memory of the kernel on ARM and RISC-V.*
- **M17** x86 default exception stub pushes a dummy error code also for vectors
  8/10/11/12/17/21 → misaligned frames.
- **M18** `rshd` (unauthenticated TCP 2323) holds `kCapSpawn | kCapBind` but only
  echoes; `sh` receives `kCapSuper` (`user/init/main.cc:87`, `122`).
  **Resolved (2026-12-14, DESIGN.md §31):** rshd is a password-authenticated remote login. init
  starts it only when the kernel command line carries `rshd.password=`, with
  `kCapSuper | kCapSpawn | kCapBind`, the capabilities of the console `sh`. Each login gets
  `sh --pty` with exactly those capabilities, so a login equals console access. The comparison is
  constant-time, failures are delayed by 2 s and logged with the peer, three failures close the
  connection, idle logins time out after 60 s. Residual risk: telnet is clear text. With `rshd.login`
  users log in with their own account and without root's capabilities (docs/users.md).
- **M19** ~~Console tools truncate and drop data on real hardware~~ **Fixed** (2026-12-14, verified on
  the K8 test machine): the shell's `cat`, `dmesg`, `lspci` and term read to EOF; the kernel applied
  the `/dev/klog` and boot-module read offset twice; devmgr, init, tmpfs-srv, net-srv, wm-srv,
  snd-srv, hid-srv, bochs-vbe, virtio-gpu and the NIC drivers ignored it (`usr::read_slice`).
  Input loss had three causes: cons-srv polled the UART every 10 ms (16-byte FIFO overruns after
  1.4 ms; now woken by its IRQ through `kIpcRecvWakeIrq`), the shell dropped bytes after a newline
  in a 32-byte read, and `sh_print` reused an output chunk still queued at cons-srv (17 writes in
  flight for 16 chunks; it now waits for each reply).

---

## API design

- **D1** "Capabilities" are a 7-bit ambient privilege mask; all object handles
  (`shm_id`, service index, `req_id`, task id, IRQ number, PCI BDF) are global
  guessable integers. Root cause of C2, C3, C6, H6–H8. Proposal: per-task handle
  table of kernel objects with rights (SHM, endpoint, IRQ, device, one-shot
  reply), explicit transfer over IPC.
- **D2** Completion-by-resubmission with a single per-task `pending_ipc_*` slot
  (root cause of H4). Proposal: kernel keeps the in-flight request and posts the
  CQE on reply, correlated by `user_data` (true async as the README describes).
- **D3** TCB size: `kern/main.cc` (5.9k lines) contains `/proc` & `/dev`
  formatting, RTC calendar, PCI enumeration/config, path normalization,
  mount/bind tables, pipes, sockets, PRNG. Most belongs into user-space servers.
- **D4** 18 duplicated SHM/user output blocks in `handle_read` (why C1 exists 18
  times). Proposal: one checked `emit_read_result(sqe, buf, len)` helper.
  *Resolved: `emit_read_span()` and `emit_read_result()` (`kern/vfs.cc`).*
- **D5** Overloaded opcodes: `kDevMap` `op_flags` 1–7 with different permission
  rules; `/dev/pci` write as privileged control channel. Split into explicit,
  separately gated operations.
- **D6** Static limits that silently truncate: `ElfLoadResult` 16 pages,
  `kMaxTaskPages` 128 (`kern/main.cc:5685` drops pages → leak), PMM 128 MiB
  (`kern/pmm.h`), 32 tasks, `RemoteExitRecord` 16 pages, 104-byte inline IPC
  payload, 64-byte paths, 16-bit uid in `IpcMsg`.
- **D7** Pathname semantics split between kernel and servers (normalization only
  for relative paths, raw subpaths with `..` forwarded).
  *Resolved: `call_path()` normalizes all paths (`kern/vfs.cc`).*

---

## Suggested fix order

1. One bounds-checked SHM/user output helper (`off <= cap && len <= cap - off`,
   SHM alive check); remove the 18 copies (C1, M5).
2. Fault-tolerant user copies in every HAL (fixup table or U/W/D page walk);
   save trap frame into task ctx only for user-mode traps; `cld`; `CR0.WP` (C4, C5).
3. Bind SHM and replies to owners (ACL or handle table), unmap SHM on unmap,
   reply tokens tied to endpoint + request (C2, C3, C6).
4. Keep `kPageFlagCow` in `kProtect`, refuse or copy shared frames on write (C4).
5. Set uid/gid on every spawn path; build IPC messages in one function that sets
   all credential fields (H1, H2).
6. Overflow-safe, page-bounded ELF loader with dynamic page tracking (H9).
7. Kill threads with their aspace; per-core fault handling and queued Core 1
   spawn handoff (H5, H6).
8. Gate `/dev/pci` bind, IRQ claim and MSI on real device ownership; TSS I/O
   bitmap instead of IOPL (H7).

---

# GPU subsystem (`gpu/`, `include/abi/drm.h`, display BAR delegation)

Static review of `gpu-srv`, `wm-srv`, all drivers, libGL/Vulkan/libSDL and the
kernel display BAR path (2026-12-14, nothing executed). Line numbers refer to
commit `a51b5141`. Register/bit claims marked *unverified* were checked from
memory of Linux/Mesa, not against datasheets.

Root cause of most GPU findings: `fb::FbDev` hooks (`gpu/drivers/fb_drv.h:51-83`)
receive only a VRAM start offset and pitch, never the destination or Z BO
size, and gpu-srv forwards raw client vertices and scissor values. No driver
can clip to the BO, and every driver places its ring / shader / vertex pools
directly above the client BO space in GPU-reachable memory. Without an IOMMU,
GPU memory corruption equals physical memory access.

## Critical

### G-C1. 3D rendering not bounded to the destination BO, reaches driver rings and shader pools
- Drivers check only `dst_vram_off < vram_bytes`: `ati-radeon/driver.cc:1342`,
  `amd-r300/driver.cc:2298`, `amd-r600/driver.cc:1759`, `amd-gcn/driver.cc:2260`.
  Default clip is screen size (`ati-radeon:1194-1197`, `r300:2175`, `r600:1239,1250,1316`,
  `intel-i915:1513-1516`, `intel-i965:1201`, `matrox-mga:1045-1061`).
- Client scissor is stored unclamped (`gpu-srv/main.cc:527-530`) and passed to
  hardware (`r300:1311,2182`, `r600:1703,1321`, `i965:1428-1436`, up to 65535x65535).
- Pools above `vram_bytes`: r300 CP ring + cursor (`r300:322-332`), r600/GCN
  vertex/shader/ring/fence (`r600:238-256`, `gcn:292-310`), i915 ring
  (`i915:2092-2095`), i965 VB/state/EU kernels/ring (`i965:1951-1957`).
- A client allocates the last BO, sets a large scissor and draws flat triangles:
  chosen ARGB values become PM4/MI commands or EU/GCN ISA, the command processor
  executes them (DMA, MMIO writes) -> arbitrary physical memory access. Short of
  that, it overwrites other clients' BOs. Z buffer reuses colour pitch
  (`ati-radeon:1204`, `r300:2139`) and Z size is never compared to dst
  (`gpu-srv/main.cc:663-668,712-718`).

### G-C2. i965 mono blit length field wraps: ring command injection
- `intel-i965/driver.cc:1064` allows `imm_dwords <= 256`, `:1068` encodes
  `(5 + imm_dwords) & 0xFF`. 251..256 dwords wrap to length 0..5, the rest of
  the client bitmap is parsed as ring commands (`kBlitMono1bpp` w=64 h=126).
  i915 limits this correctly (`intel-i915/driver.cc:919-923`).

### G-C3. virtio-gpu maps 4 KiB but reports 64 MiB VRAM
- `virtio-gpu/driver.cc:1326-1344`: `pixels` = one dummy page, `vram_bytes` = 64 MiB.
  gpu-srv treats `dev->pixels + voff/4` as VRAM BOs (`gpu-srv/main.cc:1100`) and
  takes software paths for mono blit (no hook), `surf_blit_2d`, `kTexUpload16`
  (always software) and textured tris without a texture slot (`driver.cc:797`).
  An 8x16 glyph blit at width >= 1024 faults gpu-srv or corrupts adjacent mappings.

### G-C4. Software rasterizer integer overflow / divide trap kills gpu-srv
- `gpu/core/util/sw_rast.cc:133-137`: `dy02 = p2.y - p0.y` and
  `((p2.x - p0.x) * t02) / dy02` in int32 on raw client vertices
  (`gpu-srv/main.cc:563-568`). (0,INT_MIN),(0,0),(1,INT_MAX) gives INT_MIN / -1
  -> #DE on x86, task killed, display server down for all clients. Float paths
  `static_cast<int32_t>(v.x)` on client floats are UB (`main.cc:776-784`), as is
  `warp_z_to_z16(NaN)` (`main.cc:420-424`).

### G-C5. `kCapConsole` grants raw GPU and I/O port access
- `kern/main.cc:3299` lets any `kCapConsole` task map display BARs; `:3378-3380`
  grants IOPL for every display device. cons-srv, hid-srv, snd-srv, wm-srv and
  gpu-srv all hold `kCapConsole` (`user/init/main.cc:144-164`), and there is no
  exclusive device ownership, so two tasks can drive the same GPU. Any of them
  compromised -> GPU DMA -> kernel. Extends H7.

## High

### G-H1. No display ownership (no DRM master)
- Scanout handle 0 resolves for every client without a permission check
  (`gpu-srv/main.cc:209-221`): any client can draw over, present to, mode-set
  (`:1176-1188`) and read back the whole screen (`kReadPixels` `:1239`,
  `/dev/fb0/data` read `:1363`), i.e. screen scraping of other applications.
  BOs with `owner_pid == 0` are shared with everyone (`:170-172`).

### G-H2. Client-supplied SHM ids in the command payload (confused deputy, DoS)
- `DrmReq.cs_shm_id/cs_shm_off` are not validated by the kernel; gpu-srv maps
  any id < 64 it has ever been granted (`main.cc:34-44,1226-1229,1244`), so a
  client can make gpu-srv read another client's command stream or write screen
  pixels into another client's SHM (`kReadPixels`).
- Offsets are checked against a fixed `kFbShmMaxBytes` (64 KiB, `:24`), not the
  object size; a 1-page SHM with offset 60000 faults gpu-srv.

### G-H3. No client lifetime tracking: leaks, PID reuse, stale scanout
- BOs and `DrmClientCtx` are keyed by pid and never released on client exit.
  A new process reusing the pid inherits BOs and state.
- The texture slab is a bump allocator that is never reclaimed (`main.cc:1052-1054`):
  after 64 MiB of slab allocations all creates fail, even with `kGemClose`.
- VRAM bump allocator only shrinks from the top (`:1161-1171`), fragmentation is permanent.
- `kGemClose` of the active scanout BO resets the handle variable but not the
  hardware scanout (`:1153`) and does not wait for GPU idle; the freed VRAM is
  reallocated while still displayed or rendered into.
- `kModeSetCrtc` changes `fb_bytes`/pitch without relocating existing BOs placed
  after the old scanout (`:1034`).
- 9th client evicts slot 0 (`:186-189`): client 0 then reads client 9's `last_resp`.

### G-H4. Shared GPU state across clients
- Shader ids are client-chosen and global per device; no destroy op; full
  tables evict slot 0 (`i915:1983-1988`, `i965:1838-1843`, `r300:1894-1921`,
  `r600:2009-2130`). gpu-srv restores 3D state on client switch but not the
  bound shader (`main.cc:441-462`). Each GL process starts ids at 1
  (`gl_ctx.cc:1358,2858`), so two GL apps overwrite each other's programs.
- virtio: every `vram_off != 0` maps to one back resource and one depth resource
  (`virtio-gpu/driver.cc:639-641,931`); texture slots keyed by (off,w,h) are never
  freed (`:565-573`), a new client's BO at a reused offset gets the previous
  client's host texture.
- i965 rewrites surface/sampler/WM state in place while earlier primitives are
  still queued (`i965:1193-1343`); r600/GCN vertex and descriptor pools wrap to 0
  without a fence (`r600:1020-1029`, `gcn:1544-1551,1988`), letting vertex data
  overwrite an in-flight texture descriptor.

### G-H5. 2D pitch rounding defeats bounds check (Radeon/R300)
- `radeon_pitch_offset_bpp` rounds pitch up to 64 B (`ati-radeon:653-657`,
  `r300:1123-1127`), the check uses `pitch_px*4` (`ati-radeon:683`, `r300:1145`).
  A 100-px BO gets a 448 B hardware stride, overrunning the next BO by 48 B/row.

### G-H6. i965 shader slot overflow
- 1024 B slots (`i965:166-167`) vs `EuProg` of 96 x 16 B (`:529-533`); a long
  TGSI program overwrites the next kernel, possibly without EOT -> GPU hang.

### G-H7. R300/R600 never load CP microcode
- No ME/PFP upload in either driver. r300 enables the ring anyway
  (`r300:725-755`), every flush times out and `r300_engine_reset` drops queued
  commands after the hooks already returned true. r600 unhalts ME without
  microcode (`r600:799`) and `wait_idle` spins and resets forever (`:849-859`).

### G-H8. GCN ring and mode-setting
- Per-row DMA packets are committed only at the end (`gcn:2084-2160`); > ~1166
  rows overrun ring space and `gcn_ring_disable` turns acceleration off permanently.
- `gcn_hw_set_mode` programs CRTC timings without PLL/encoder (`:1391-1463`);
  `GB_ADDR_CONFIG` hardcoded to Kabini for all CIK/VI (`:1024`).
- GCN loads CP firmware from `/nfs/firmware/amdgpu/` first (`:958-961`), unauthenticated.

### G-H9. libGL GLSL is faked
- `glShaderSource` greps for "texture2D"/"sampler2D"/"1.0 -" (`gl_ctx.cc:2797-2806`),
  `glCompileShader` lowers fixed-function instead (`:2817-2826`), vertex shaders
  are never uploaded, `glLinkProgram` reports success when the driver fails
  (`:2876`). `GL_VERSION` "2.0" and `GL_ARB_shader_objects`/`fragment_shader`
  are advertised (`:1819,1825`).
- **Resolved (2026-12-14)**: `gl/gl_glsl.cc` compiles and links with `gpu/core/shader/glsl` (GLSL 1.10/1.20,
  info logs, `glBindAttribLocation`, uniforms incl. structs/arrays/matrices, built-in state uniforms, generic
  attributes) and draws through the pipe ABI (0x0200+). `GL_VERSION` reports 2.1 and
  `GL_ARB_shading_language_100` only when the server offers `kDrmCapPipe` at `PipeLevel::kSm2` or above;
  otherwise 1.5 without shader entry points. Host test: `tmp/gl-glsl-test` (gl_glsl.cc + pipe_srv + sw_pipe).

## Medium

- **G-M1** virtio controlq timeout leaves the descriptor in flight; all later
  completions are off by one (`virtio-gpu/driver.cc:359-370,417-425`).
- **G-M2** Ring space under-reserved: i915 ~147 dwords worst case vs 96-128+16
  (`i915:1632,1692,1745`); r600 first draw after reset (`r600:1075-1123,1416`).
- **G-M3** GPU addresses = CPU physical addresses with no GART
  (`ati-radeon:1695`, `r300:2607`, `r600:2264`); MC base falls back to BAR0
  (`r300:2539`, `r600:2191`, `gcn:2732`). Intel GTT inspection is dead code
  (BAR0 map capped at 0x80000, `i915:82,2054-2063`, `i965:87,1909-1918`).
  *GTT part resolved (`pci-bars`): BAR0 is mapped whole and reported in `bar[0].map_size`.*
- **G-M4** Big-endian: aperture byte swapping plus `cpu_to_le32` swaps twice
  (`ati-radeon:919-923`, `r300:983-987`); vertex structs read natively by drivers
  and by `main.cc:689,717,759,799` while args use `rd_le32`; the wire format's
  byte order is undefined.
- **G-M5** Matrox `vram_bytes` = BAR size, not installed VRAM; cursor at
  `vram_bytes-4096` aliases on 8/16 MiB boards (`matrox-mga:2585,2663-2673`).
- **G-M6** boot-fb accepts any bpp but gpu-srv assumes 32 bpp scanout
  (`boot-fb/driver.cc:27-32`, `gpu-srv/main.cc:210-214`).
- **G-M7** GCN Z24S8 is Z16 + S8 plane sized from screen height, overruns small
  Z BOs; DMA byte count masked to 0x1FFFFF (`gcn:1894-1903,2068,2184-2187`).
- **G-M8** Vulkan: GL clip conventions (`sw_tnl.cc:33-37,86`), `front_ccw` ignored,
  vertex shader never executed, non-Khronos signatures (`vulkan.h:518`), textures
  > 256 wide blank (`vk_core.cc:380-385`), `kCopyBufferToImage` reads past
  `g_mem_arena` (`:46`), `vkFreeMemory` never reclaims (`:653`).
- **G-M9** SPIR-V: OpDot uses result type for vec length (`parse_spirv.cc:271`),
  unknown opcodes skipped yet success returned (`:296,302`), 128 ids max.
- **G-M10** GL correctness: display lists record 15 ops, truncate at 256 and
  8 lists (`gl_ctx.cc:53,128-132,301`); `GL_POSITION` not eye-transformed
  (`:2055`); modelview stack depth 8 (GL requires 32); `glPixelStorei` no-op
  (`:1805`); `glClear` ignores scissor and colour mask; `glScissor` clamps x/y
  without shrinking w/h (`:1519-1523`); advertised extensions return NULL
  procs (`:3249-3302`); submit errors ignored (`:361,2286`).
- **G-M11** Static containers against project policy: VBO 16 MiB arena + 1024
  slots with leaking grow (`gl_ctx.cc:35-50,2606-2611`), `kMaxGemBos` 512,
  `kMaxDrmClients` 8, 4 wm-srv windows, `fw_buf[20480]`,
  virtio `cb[3072]` silent drop, 512 texture slots with slot-0 eviction.
- **G-M12** libSDL: audio pumped only from `SDL_GL_SwapWindow`.
  *Resolved: `SDL_OpenAudio` takes the format of the program and reports errors, `SDL_RenderCopy` draws.*
- **G-M13** gpu-srv is single-threaded: large software-rasterized batches and
  `hw_wait_idle` stall every client; no time slicing per client.
- **G-M14** wm-srv has no window ownership: any client can move, focus or print
  into any window (`wm-srv/main.cc:336-366`).

## Low

- PLL reference hardcoded to 27 MHz, no PPLL atomic update, AVIVO/GCN CRTC
  register offsets possibly wrong (*unverified*: `r300:74-77`, `gcn:99-103`).
- Probe error paths leave IRQ claimed, DMA allocated and CP running
  (`ati-radeon:1741`, `r300:2635`, `r600:2286`); FIFO waits time out silently.
- Hardcoded DMA VAs collide between drivers (`matrox-mga:132` = `virtio-gpu:272`,
  Matrox WARP = `i965:172`); failed probes do not free DMA.
- Standalone `virtio-gpu/main.cc` is a stub that resets the device and reports `hw=1`.
- TGSI register index unbounded in `common/gpu_util.h:163-166`.
- Quake on nv-tesla (2026-12-15): fixed the per-frame CPU readback of warp textures. libGL now sends
  `glCopyTexSubImage2D` (level 0) as `kTexCopy` and `glGenerateMipmap`/GL_GENERATE_MIPMAP as `kTexGenMips`;
  the GLSL pipe copy of such textures refreshes lazily when a program samples it. Clipped triangles go
  through the float warp path (clip-space Sutherland-Hodgman) instead of per-triangle software draws with a
  sync each. libc `fread` buffers 4K to 64K per stream; unbuffered small reads over NFS took 25-50 ms each.
  Pipe BOs stay in system memory for drivers without `pipe_draw`, so pipe texture writes need no GPU sync.
- nv-tesla fixed-function textures (`accel3d.cc`, fixed 2026-12-15): narrow textures (8x8 BGRA, 16-wide
  16-bit) rendered black. The 2D engine writes only the first row into a pitch surface whose pitch is below 64
  bytes (measured: readback after `hw_upload_tex` showed row 1 zero), so SIFC uploads to such textures now go row by
  row through a one-row surface at the 256-byte boundary below each row. The sampler gets a 64-byte-pitch copy
  (`TexPad`), made row by row the same way and dropped when the range is written. `glsuite` 54 -> 59 of 65.
- Generic GL, not driver specific: `clip_right_wall_*` and `clip_mtex_decal_*` fail identically with
  `hw3d 0` (the right wall crossing the near plane is not drawn), as do `tex_wrap_clamp` and
  `tex_filter_linear` (2x2 textures go to gpu-srv's software sampler, which has no clamp state). Open.
- `tmp/gl-glsl-test` builds again (GlBuffer/GlTexture tables are DynArrays, `texel_src_bpp` moved to
  gl_ctx.cc) but 27 of 90 checks fail identically with main's `pipe_srv.cc`: nothing reaches the
  framebuffer BO the harness reads. Open (harness drift).
- gpu-srv: in hardware mode a failed `pipe_clear` or `pipe_blit` (or a missing `pipe_blit`) now runs in
  software when the driver keeps linear layouts (`sw_fallback`), as draws already did.
- NFS round trips on TWO take 25-50 ms each: nfs-srv yields and then sleeps 2 ms with timer-tick
  granularity, and net-srv falls back to 10-20 ms waits because the onboard NIC raises few IRQ wakeups. Open.
- `scripts/test.sh` fails on main as well (checked 2026-12-15): x86 `ls` multi-file output, ppc `fb_gfx`
  (no framebuffer geometry), bochs-vbe `fb_gfx` `term=FAIL`; `vkdemo_test` reports 3 unexpected results.
- NVIDIA Tesla (`nv-tesla`, 2026-12-14, display and 2D verified on a G86, `docs/nv-tesla.md` §8): a failed acceleration bring-up leaves
  PFIFO, the channel and PGRAPH as far as they got (no teardown, `fifo.cc`/`gr.cc`); errors are only
  read on a fence timeout, without interrupt handling or channel recovery, so one bad submission
  disables acceleration until gpu-srv restarts. The 2D notifier DMA is the VM ctxdma (*unverified*).
  Cold display start needs a monitor EDID (no DAC load detection). IGP (MCP7x/MCP89) stolen-memory
  PTEs are only covered by the host simulator.
  3D (2026-12-15): flips scan out the block-linear colour copy, and only the displayed surface resolves at a
  command buffer end (zeta stays resident until a software path or 2D work needs the BO). The flip waits
  for the frame's fence on the CPU (no GPU-ordered flip). The block-linear picture is not yet confirmed on
  the monitor. Z16 depth BOs that clients create stay in software; M2MF copies took a VM fault and are
  unused. The programmable tier (2026-12-15, `docs/nv-tesla-3d.md` §12) covers one colour target, Z24S8 and
  single-level 64-byte-pitch 2D textures; everything else runs in software per draw. Code generator items marked UNVERIFIED in
  `docs/nv-tesla-3d.md` Part S (exit/join flags, quadop operand order, min/max NaN) have only the
  fixed-function programs as hardware coverage.
- `/dev/fb0/ctl` is written anew for every read. If a number gets a digit longer between two reads of one open file, the
  second part starts at the wrong byte and a value is wrong (seen: `draw_sw=00`). A copy of the text per open file would
  fix it. Open.

## Design

- `gpu::core::GpuDriverOps`, `caps.h`, `variant_cache.h`, `PipelineDesc`/`DirtyMask`
  are unused; the real interface is the 40-hook `FbDev` table shaped after the
  Matrox G400 (fixed-function flag bits in the ABI).
- Every request is write + read (two IPCs); CS submit is synchronous.
- Duplication: i915/i965 (ring, I2C, blitter, cursor, modes, already drifted),
  ati-radeon/r300 (DDC, CRTC/PPLL, 2D, CP reset), r300-R500/r600 (AVIVO mode set),
  r600/GCN (VRAM layout, probe, alloc_vb, state maps), vk_core/gl_ctx (drm calls).
- DESIGN.md stale: `fb-srv`, missing r300/r600/GCN/i915/i965, nonexistent
  `parse_glsl.cc`/`vram_alloc.h`/`cmd_ring.h`, virtio resource ids, EDID
  preferred-mode claim, GL 1.5 / 64 VBO / 512 KiB numbers.

## GPU fix order

1. Pass destination and Z BO width/height/size to every `FbDev` draw hook; clamp
   draw rect, scissor and vertex range in gpu-srv and drivers; move rings,
   shader and vertex pools out of the client-allocatable range (G-C1, G-H5, G-M7).
2. Fix i965 mono length (G-C2), virtio `pixels`/`vram_bytes` (G-C3), int64
   interpolation and coordinate/NaN rejection in sw_rast (G-C4).
3. Per-device exclusive ownership and I/O bitmap instead of IOPL; separate
   GPU capability from `kCapConsole` (G-C5).
4. Display master / compositor ownership of scanout, mode set and readback (G-H1).
5. Kernel-validated SHM references in payloads (or handle table), real object
   size checks (G-H2).
6. Client exit notification from the kernel; release BOs, shaders, texture slots;
   real VRAM/slab allocator with free (G-H3, G-H4).
7. Per-client shader namespace with destroy op; fence before reusing state and
   vertex pools (G-H4, G-H6).
8. Load CP microcode or disable CP paths on r300/r600; GCN ring commit per
   packet batch (G-H7, G-H8).
9. Stop advertising GL 2.0 / shader extensions until a GLSL frontend exists (G-H9).

## intel-xe (DG1) 3D: known gaps

Host-tested only (`tmp/xe-test`, `tmp/xe-cg-test`, `tmp/eu-test`); nothing has run on DG1 hardware yet.

- **Software per draw** (`pipe_draw_supported`):
  - Stencil testing. Z24S8 depth works, but `3DSTATE_STENCIL_BUFFER` is null; it needs a separate Y-tiled
    S8 shadow.
  - Smooth lines.
  - 1D arrays and mipmapped 1D textures.
  - Vertex or render target formats without a Gen12 equivalent.
- **Performance:**
  - Every draw is one batch with full state, and its shadows are checked per draw.
  - `hw_wait_idle` resolves every dirty depth shadow and marks all shadows stale. gpu-srv calls it before any
    CPU or software access, so the next draw re-uploads textures and depth.
  - Clears and blits are rect draws, not fast clears. A partial stencil write-mask clear on Z24S8 runs on the
    CPU after idle.
- **Fixed URB layout:** 8-row VS entries (at most 32 VUE slots). Larger VS outputs fall back to software.
- **Unverified hardware facts** (marked `UNVERIFIED` in the code; details in `docs/intel-xe.md`):
  - colour/depth Y-tile aliasing for the depth shadow copies;
  - `MI_COPY_MEM_MEM` ordering before the push constant fetch;
  - linear render target base alignment at mip and slice offsets;
  - seamless cube edges compared with the software pipe;
  - DG1 pixel hashing, binding table pool, Wa_16011448509 and the gen12 A0 buffer workaround (not applied).
- **Shader backend items that follow Mesa but are untested on hardware:**
  - FS setup data dword 2 (unused, as in Mesa);
  - native `MATH POW` (avoided: lowered to exp2/log2 as Mesa does on Gfx12);
  - PointCoord orientation;
  - FragCoord +0.5 pixel centre;
  - SEL / min / max with NaN inputs (handled explicitly per the IR);
  - shadow compare result channels.
- **Test coverage gaps:**
  - The hazard model checks the SWSB pass only within the scope of `tmp/eu-test/hazard.h`.
  - `RET` inside flow control is lowered to BREAK / guard IFs; deep nesting is covered only by the random
    programs of `tmp/xe-cg-test`.
