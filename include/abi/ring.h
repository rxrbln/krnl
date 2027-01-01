// IoRing submission/completion queue entries, opcodes, and error codes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace abi {

inline constexpr uint32_t kRingCapacity = 16; // Power of two
inline constexpr uint32_t kRingMask = kRingCapacity - 1;
inline constexpr bool ring_counters_valid(uint32_t sq_head, uint32_t sq_tail, uint32_t cq_head, uint32_t cq_tail) {
    return sq_tail - sq_head <= kRingCapacity && cq_tail - cq_head <= kRingCapacity;
}
inline constexpr uint32_t kDmaAllocMaxPages = 256; // largest kDmaAlloc, in pages of at least 4 KiB (1 MiB)
inline constexpr size_t   kPathMax = 4096;    // POSIX PATH_MAX (including NUL)
inline constexpr size_t   kNameMax = 255;     // POSIX NAME_MAX
inline constexpr uint32_t kIpcRecvAny = 0xFFFFFFFFu; // Receive from any owned service endpoint, in the order of arrival
inline constexpr uint32_t kIpcRecvNoWait = 1u;  // kIpcRecvAny op_flags: poll, kErrAgain when idle
inline constexpr uint32_t kIpcRecvWakeIrq = 2u; // kIpcRecvAny op_flags: claimed IRQ aux[0] also ends the wait; 0 if it was pending already
inline constexpr uint32_t kIrqAny = 0xFFFFFFFFu; // kIrqWait handle, kIpcRecvWakeIrq aux[0]: every line the task claimed
inline constexpr uint32_t kIpcRecvTimeout = 4u; // kIpcRecvAny op_flags: wait at most aux[1] ms -> kErrAgain. A call that blocked
                                                // returns that, too, see usr::ipc_recv()
inline constexpr uint32_t kIpcRecvLazy = 32u; // with kIpcRecvTimeout: the timeout wakes no idle CPU, it waits for one that has work
inline constexpr uint32_t kIpcRecvWakeFutex = 16u; // kIpcRecvAny op_flags: a change of the uint32_t at aux[2] from `offset`, with kFutexWake, ends the wait -> 0
inline constexpr uint32_t kIpcRecvWakeClock = 64u; // kIpcRecvAny op_flags: the clock was set (/dev/rtc), for servers of clock chips, ends the wait -> 0
inline constexpr uint32_t kShmDma = 1u; // kShmCreate op_flags: contiguous memory, of any length while there is a free run
inline constexpr uint32_t kShmDmaPages = 2u; // kShmCreate op_flags: single pages that a device can reach, of any number
inline constexpr uint32_t kShmPrivate = 4u; // kShmCreate: no implicit grant to a server's last client
inline constexpr uint32_t kShmLazy = 8u; // kShmCreate: zeroed pages come with their first use, by a process or a VM; kAdvDontNeed gives them back
inline constexpr uint32_t kShmDmaGroup = 16u; // with kShmDmaPages: physically contiguous groups of aux[1] pages (a power of two, at most kDmaAllocMaxPages) at a multiple of their size, for 16 KiB GPU pages
inline constexpr uint32_t kShmPageBusy = 2u; // kShmUnmap: query only, is a file mapping holding the page?
inline constexpr uint32_t kShmGivenUp = 1u; // kShmUnmap op_flags
inline constexpr uint32_t kDmaShm = 1u, kDmaIsa = 2u, kDmaShmPages = 3u; // kDmaAlloc op_flags
inline constexpr uint32_t kDmaWc = 1u << 2; // kDmaAlloc op_flags: map write-combining/uncached for DMA coherence
inline constexpr uint32_t kDmaUncached = 1u << 3; // kDmaAlloc op_flags: never cached, for descriptors; some CPUs cache write-combining memory
inline constexpr uint32_t kIpcRecvWakeKlog = 8u; // kIpcRecvAny op_flags, /dev/kcons owner: unprinted kernel log text ends the wait -> 0

enum class Syscall : uint32_t {
    kRingEnter = 1, // arg0 = user ring addr, arg1 = flags
};

// Plan 9-style uniform operations + capability-gated device/SHM/IPC opcodes.
enum class OpCode : uint8_t {
    kNop       = 0,
    kOpen      = 1,  // addr = path ptr, len = path len, op_flags = OpenFlags -> fd
    kRead      = 2,  // handle = fd, addr = buf ptr, len = max bytes -> bytes read
    kWrite     = 3,  // handle = fd, addr = buf ptr (or flags=kSqeFlagShm, aux[0]=shm_id, offset=off), len -> bytes
    kClose     = 4,  // handle = fd -> 0
    kExit      = 5,  // op_flags = exit code
    kServe     = 6,  // addr = service path, len = path len -> endpoint handle
    kIpcRecv   = 7,  // handle = endpoint, addr = IpcMsg* buf, len = sizeof(IpcMsg) -> bytes or kErrAgain
    kIpcReply  = 8,  // handle = req_id, op_flags = status -> 0; aux[0] = kReplyQuery only asks -> 1 if a client waits for it;
                     // aux[0] = kReplyWorking: nobody is answered now as the server works, see there -> 0
    kDevMap    = 9,  // capability-gated: op_flags=0 console, op_flags=1 virtio-blk
    kShmCreate = 10, // allocates a shared memory object of len bytes (min one page) -> shm_id
                     // op_flags = kShmDma, needs the rights of kDmaAlloc: for the caller and task `handle` alone,
                     // writes uint64_t phys to aux[0], aux[2] = highest end address (0 = any)
                     // op_flags = kShmDmaPages: the same without phys, each page ends at or below aux[2]
    kShmMap    = 11, // handle = shm_id, addr = VA or 0 (kernel first fit), len = bytes (0 = all), op_flags = kMapGuard,
                     // aux[0] = uint64_t* va_out, aux[1] = uint64_t* bytes_out (mapped length) -> 0;
                     // re-mapping a mapped id returns its VA
    kBind      = 12, // Plan 9 namespace bind: addr=alias, len=alias_len, aux[0]=target, aux[1]=target_len
    kDmaAlloc  = 13, // capability-gated: maps len bytes of contiguous DMA memory at addr, writes uint64_t phys to aux[0];
                     // addr 0 = kernel first fit, uint64_t VA to aux[1]; aux[2] = highest end address (0 = any)
                     // kDmaWc: map the CPU view uncached/write-combining (no cache maintenance before device access)
                     // kDmaIsa: below 16 MiB, within 64 KiB. kDmaShm: pins shm `handle` until kShmUnmap or exit, phys of
                     // byte `offset`, len ends in that page. kDmaShmPages: the same for whole pages, aux[0] = uint64_t[len / page]
    kSpawn     = 14, // spawns a new user task from boot module name (addr, len) -> task_id
    kIrqClaim  = 15, // capability-gated: claims hardware IRQ (handle = irq) -> 0
    kIrqPoll   = 16, // returns pending IRQ count for claimed IRQ (handle = irq)
    kWait      = 17, // waits for task (handle = task_id) to exit -> exit_code; handle 0: any -> task_id, aux[0] = uint32_t* exit code;
                     // aux[1] = uint32_t* that receives the signal that ended it, 0 = it exited itself. 0 = not wanted
    kMap       = 18, // maps anonymous zeroed heap pages (addr=va or 0, len=bytes, aux[0]=uint64_t* va_out) -> 0
    kPipe      = 19, // creates anonymous pipe, writes int32_t[2]{rfd, wfd} to addr, op_flags = 0 or kOpenCloseOnExec -> 0
    kUnlink    = 20, // deletes file via prefix-mounted server (addr=path, len=path_len) -> 0 or kErrNoEnt
    kUnmap     = 21, // unmaps & frees anonymous heap pages previously mapped via kMap (addr=va, len=bytes) -> 0
    kIrqWait   = 22, // blocks until claimed hardware IRQ (handle = irq) fires -> pending count
    kStat      = 23, // queries metadata via prefix-mounted server (addr=path, len=path_len, aux[0]=StatInfo*) -> 0;
                     // addr = 0: of the open file handle
    kMkdir     = 24, // creates directory via prefix-mounted server (addr=path, len=path_len) -> 0
    kKill      = 25, // kCapSuper, or kCapSpawn for own children: terminates task (handle = task_id), cleans up its services -> 0
    kSleep     = 26, // blocks task for op_flags milliseconds (woken by timer tick) -> 0
    kChdir     = 27, // updates per-task working directory (addr = path, len = path_len) -> 0
    kShmUnmap  = 28, // handle = shm_id: drops the caller's mapping and creator/pin reference, frees at refcount 0 -> 0
                     // op_flags = kShmGivenUp: only if the creator has dropped the object or ended, else kErrBusy
    kRename    = 29, // renames file via prefix-mounted server (addr/len=src, aux[0]/aux[1]=dst) -> 0
    kPoll      = 30, // waits for events of descriptors (addr = PollFd*, len = count) for op_flags ms, 0 = only looks,
                     // kPollForever = no limit -> ready count, kErrIntr: a signal was handled
    kYield     = 31, // voluntarily yields CPU to scheduler -> 0
    kSignal    = 32, // delivers asynchronous signal (handle = task_id, op_flags = Signal) -> 0; the caller may name itself; signal 0 only asks,
                      // with kCapConsole for the task in aux[0]
    kProtect   = 33, // updates page protections (addr=va, len=bytes, op_flags=ProtFlags, W^X enforced) -> 0;
                       // no flags: no access, for demand-zero pages that were not touched yet
    kThreadSpawn = 34, // new thread of the process (addr = entry, aux[0] = stack_top, aux[1] = arg0, aux[2] = thread pointer;
                       // offset = uint32_t* that receives the id before the thread runs, 0 = none) -> tid
    kFutexWait   = 35, // blocks if *(uint32_t*)addr == op_flags until kFutexWake or for aux[0] ms + aux[1] us (0 = no limit) -> 0 if
                       // it differs, kErrAgain after a wait of any end. Each call has its own timeout
    kFutexWake   = 36, // wakes up to op_flags (0=all) waiters on addr in caller's aspace, or on the same word of shared memory -> woken count
    kMount       = 37, // Plan 9 dynamic mount: addr/len = mountpoint, aux[0]/aux[1] = /srv/<name> -> 0
    kUnmount     = 38, // Plan 9 dynamic unmount: addr/len = mountpoint -> 0 or kErrNoEnt
    kSetUid      = 39, // sets/queries task credentials: handle=uid (or 0xFFFFFFFF to query), op_flags=gid. Another uid than 0
                       // leaves the process without capabilities, except kCapSpawn and kCapBind; kGroups keeps its groups.
                       // aux[0] = request that waits for a server of uid 0: its client changes instead, with the groups
                       // uint16_t[len] at addr, and as uid 0 gets kCapSuper, kCapSpawn and kCapBind if the server has them
    kAlarm       = 40, // schedules SIGALRM after op_flags ms (0 cancels) -> 0
    kFork        = 41, // clones current task (aspace, pages, fds, creds): parent gets child tid, child gets 0
    kExec        = 42, // replaces current task image in-place from boot module/ELF buffer (preserving PID & fds without kOpenCloseOnExec)
    kSigAction   = 43, // registers signal handler: handle=sig, addr=handler_va (0=dfl,1=ign), aux[0]=sig_stack_top
                       // If aux[1] points to a user callback slot, exchange it with offset and write its old value to aux[2].
    kSigReturn   = 44, // restores interrupted user context after a user-space signal handler
    kSocketPair  = 45, // creates bidirectional local stream socket pair (int32_t[2] at addr, op_flags as kPipe) with SHM passing
    kSetPrio     = 46, // gets/sets task nice value [-20..19] (handle=tid or 0=self, op_flags=nice or 0x7FFFFFFF=query)
    kSetAffinity = 47, // gets/sets task CPU affinity (handle=tid or 0=self). addr = 0: op_flags = mask of CPUs 0..31, 0 = query
                       // (kErrTooBig when it has CPUs above 30). Else addr/len = uint32_t[] mask, op_flags = kAffinityGet/Set;
                       // get returns the full mask size in bytes
    kUnshare     = 48, // detaches task into a private planB mount/bind namespace (copy-on-unshare)
    kDup2        = 49, // duplicates fd handle -> op_flags (closing op_flags if open; kDupLowest = lowest free from aux[0] on), aux[1] = 0 or kOpenCloseOnExec -> newfd
    kRemap       = 50, // mremap: addr=old_va, len=old_len, aux[0]=new_len, aux[1]=out_new_va_ptr -> 0
    kAdvise      = 51, // madvise/msync: addr=va, len=bytes, op_flags=AdviseOp -> 0
    kFtruncate   = 52, // handle = writable fd, offset = new byte length
    kIsatty      = 53, // handle = fd -> 1 for a terminal, 0 otherwise (asked of kServeTerminal servers)
    kSetTls      = 54, // addr = thread pointer of the calling thread, in the register the architecture's ABI defines -> 0
    kThreadExit  = 55, // ends the calling thread, not for the first one; *(uint32_t*)addr = 0 and kFutexWake there (0 = none).
                       // kExit, faults and fatal signals end the whole process
    kGetId       = 56, // op_flags = 0: id of the process, 1: of the calling thread -> id
    kDebug       = 57, // op_flags = DebugOp: controls another process, see docs/debugging.md
    kReady       = 58, // kServePoll servers: handle = endpoint, addr = file_offset and len = fid of the kPoll message,
                       // op_flags = the PollEvents that are true now -> 0, kErrNoEnt once nobody has the file open
    kFileStatus  = 59, // handle = fd, op_flags = kStatusGet, or kStatusSet with the StatusFlags the open file shall have, or kStatusSetFd
                       // -> its OpenFlags and StatusFlags
    kFilePosition = 60, // handle = fd, addr = uint64_t*: gets the position of the open file there. op_flags = kPositionHold: others wait
                       // until the thread sets it, for files of kServeFiles servers and of /boot; kPositionSet: sets it from there -> 0,
                       // kErrInval for pipes and terminals
    kUnserve = 61, // handle = endpoint of the caller, which ends as if its server had: waiting requests fail, descriptors
                   // of kServePrefix and kServeOpenNotify paths stay dead -> 0
    kSetSched    = 62, // handle = tid (0 or 0xFFFFFFFF = self); op_flags = real-time priority 1..8 (8 highest, FIFO, no
                       // time slice), 0 = back to nice scheduling, 0x7FFFFFFF = query -> current RT priority (0 = none).
                       // Setting needs uid 0 or kCapSuper. Without RT_CLASS (build option), non-zero priorities return kErrNotImpl
    kSleepAbs    = 63, // aux[0] = absolute deadline in timer counter ticks (rdtime on RISC-V, /dev/time freq_hz): blocks
                       // until timer_now() >= aux[0]; returns kErrAgain while waiting like kSleep, repeat the same SQE -> 0
    kTtyControl  = 64, // handle = fd, op_flags = TtyControl, SHM payload as for kRead
    kShmCache    = 65, // immutable shared-segment cache for dynamic libraries:
                       // op_flags = kShmCacheLookup (0): addr/len = key, offset = tag -> shm_id or kErrNoEnt
                       // op_flags = kShmCachePublish (1): handle = shm_id, addr/len = key, offset = tag -> canonical shm_id
    kClock       = 66, // op_flags = 0: monotonic clock -> writes abi::ClockTime {sec, nsec} to addr -> 0
    kKexec = 67,       // init with kCapSuper, op_flags = KexecOp. Staging copies the entire image from addr/len.
    kCap        = 68,  // Kernel-enforced capability descriptors (op_flags = CapOp: kCapMint, kCapInspect)
    kVm         = 69,  // Hardware virtualization (AMD SVM + NPT + IOMMU, op_flags = VmOp)
    kFileControl = 70, // FileControl in op_flags, path or fd as for kStat, aux[0] = 4 KiB data SHM
    kDropLocks   = 71, // kernel to filesystem only: client closed a descriptor but the fid remains open
    kSwap        = 72, // kCapSuper / uid 0: op_flags = SwapOp (kSwapOn: handle=open writable fd, offset=bytes, addr/len=optional label;
                       // the first page is never written, it holds a swap header or a boot sector; kErrExists if the
                       // start holds a file system, encrypted volume or partition table and no swap header; kErrBusy
                       // for a block device not opened with kOpenExclusive; kSwapOff)
    kGroups      = 73, // supplementary groups, op_flags = GroupOp
    kUmask       = 74, // handle = permissions to leave out of the kCreateMode of new files, or 0xFFFFFFFF to query -> old mask.
                       // 022 at first; children inherit it
    kLink        = 75, // another name for a file (addr/len = file, aux[0]/aux[1] = new name), paths as kRename; a link is not
                       // followed -> 0, kErrNotImpl from file systems without hard links
    kEventSet    = 76, // persistent epoll-style event set (op_flags = EventSetOp): O(ready) readiness delivery
    kRoot        = 77, // per-process root and cwd = directory at addr/len; optional aux[0]/aux[1] path for the old root
    kBindMount   = 78, // op_flags = BindMountOp. Shell namespace inherited across fork/spawn.
    kUname       = 79, // flags 0: read SystemName, 1: set the node name from addr/len (root)
    kShmClone    = 80, // CoW-clones an existing SHM object (handle = src_shm_id) sharing present pages -> new shm_id
    kDmaRing     = 81, // DMA controllers that the devices of a chip share: handle = the channel's IRQ, which the caller has claimed,
                       // op_flags = DmaRingOp
    kOpenAt      = 82, // handle = open directory, addr/len = one name in it, op_flags = kOpen flags with kOpenNoFollow;
                       // kErrNotImpl: open the path
};

enum DmaRingOp : uint32_t {
    kDmaRingOpen  = 0, // addr/len = DmaRing -> 0; kErrBusy if it is open
    kDmaRingClose = 1, // the end of the process does it, too -> 0
};

enum DmaRingFlags : uint32_t {
    kDmaRingWidth      = 3,      // log2 of the bytes that the device takes or gives at a time
    kDmaRingFromDevice = 1 << 2, // else to the device
};

// A ring in contiguous memory (kShmDma) that the caller has mapped, cached or not. The channel goes round without end, with an interrupt
// after each part; who is too slow loses parts. The kernel owns the channel.
struct DmaRing {
    uint32_t shm, flags;
    uint32_t offset, part, parts; // of the ring in the memory, the bytes of a part, how many
    uint32_t state;               // offset of a DmaRingState, which each interrupt brings up to date
};

struct DmaRingState {
    uint32_t done;   // parts since the ring was opened
    uint32_t errors; // of the controller; they stop the channel
    uint64_t time;   // of the last interrupt, in ticks of the timer
};

enum EventSetOp : uint32_t {
    kEventSetCreate = 0, // aux[0] = 0 or kOpenCloseOnExec -> set_fd
    kEventSetAdd    = 1, // handle = set_fd, aux[0] = target_fd, aux[1] = PollEvents, offset = user_data -> 0
    kEventSetMod    = 2, // handle = set_fd, aux[0] = target_fd, aux[1] = PollEvents, offset = user_data -> 0
    kEventSetDel    = 3, // handle = set_fd, aux[0] = target_fd -> 0
    kEventSetWait   = 4, // handle = set_fd, addr = EventItem*, len = max_events, aux[0] = timeout_ms -> ready count
};

struct SystemName {
    static constexpr size_t kField = 65;
    char sysname[kField], nodename[kField], release[kField], version[kField], machine[kField], domainname[kField];
};

enum BindMountOp : uint32_t {
    kMountSession = 0, // start a session if the caller has not inherited one
    kMountBind = 1,    // addr/len = mountpoint, aux[0]/aux[1] = source
    kMountDetach = 2,  // addr/len = existing bind mount
};

enum GroupOp : uint32_t {
    kGroupsGet  = 0, // addr = uint16_t[len], len = 0 only counts -> count
    kGroupsSet  = 1, // uid 0 or kCapSuper: addr = uint16_t[len] -> 0
    kGroupsTest = 2, // handle = process id, len = gid -> 1 if the process is in that supplementary group, else 0
};

// Every SwapOp needs uid 0 or kCapSuper (kErrPerm), kSwapWait too: it sets how long faulting tasks wait.
enum SwapOp : uint32_t {
    kSwapOn  = 0,
    kSwapOff = 1,
    // An area whose server ended (detached in /proc/swaps) goes on with a successor: handle = descriptor of the same
    // area (writable, exclusive), offset = its size or 0. kErrExists if its swap header has another UUID or size.
    kSwapReattach = 2,
    kSwapWait = 3, // handle = ms (100..3600000) that page-ins of a detached area wait, then kErrIo (default 30000)
};

enum CapOp : uint32_t {
    kCapMint    = 0, // Mint capability fd: aux[0] = 64-bit tag, aux[1] = 32-bit rights -> local fd
    kCapInspect = 1, // Inspect own minted cap fd: handle = fd, addr = uint64_t* out_tag -> rights (or kErrPerm/kErrBadFd)
    kCapDerive  = 2, // Derive attenuated cap fd: handle = fd, aux[1] = rights_mask -> new local fd with rights & mask
};

enum KexecOp : uint32_t {
    kKexecStage = 0,
    kKexecExecute = 1, // on the boot CPU, by the task that staged the image
    kKexecAbort = 2,
};

struct ClockTime {
    uint64_t sec;
    uint32_t nsec;
    uint32_t reserved;
};

enum ClockOp : uint32_t {
    kClockRead       = 0, // addr -> abi::ClockTime {sec, nsec}
    kClockRealtime   = 3, // UTC, including /dev/rtc adjustments
    kClockScaleBegin = 1, // kCapSuper: pause vDSO TSC before a CPU frequency change
    kClockScaleEnd   = 2, // kCapSuper: aux[0]=new_mhz, aux[1]=nominal_mhz -> re-anchor & rescale vDSO TSC
};

enum ShmCacheOp : uint32_t {
    kShmCacheLookup  = 0u,
    kShmCachePublish = 1u,
};

// kServe op_flags.
enum ServeFlags : uint32_t {
    kServePrefix   = 1u, // serves every path below the registered one
    kServeBatch    = 2u, // accepts linked request batches
    kServeTerminal = 4u, // answers kIsatty for its descriptors
    kServeOpenNotify = 8u, // exact path: receives kOpen (file_offset = op_flags), replies fid or error
    kServeStreaming = 16u, // replies take as long as it takes, e.g. until an event: they do not time out
    kServePoll = 32u, // tells when its files are ready: gets one kPoll message without reply for a file that is polled
                      // (fid, file_offset) and calls kReady at once and on every change, before a reply that causes
                      // one; requests may have kIpcFlagNonBlock
    kServeFsSpace = 128u, // serves a binary FsSpace record at /.fsinfo relative to the mount; aux[0]/aux[1] = optional fstype string
    kServeFileControl = 512u, // accepts kFileControl and releases process locks on kClose and kDropLocks
    kServeMap = 1024u, // kMap: fid, len in bytes, file_offset = offset | write bit, page size in high half.
                       // Reply addr points to len (reply count) single-page SHM ids. kAdvise syncs, kUnmap drops idle pages.
    kServeReadOnly = 256u, // the mounted filesystem is read-only
    kServeFiles = 64u, // a file system: its files have a size and a position. kStat with a fid asks for the open file,
                       // writes with kIpcFlagAppend go to its end
    kServeBlock = 2048u, // exact path: a block device
    kServeWriteMode = 4096u, // tell this server which writes wait for a reply
    kServeOpenAt = 16384u, // kOpen with the fid of a directory: the name is in it, whatever its path is by now
    kServeExec = 8192u, // honours kOpenExec: the kernel reads the pages of programs from its files when they are used
};

// kServe offset: kServeMode | permissions (rw for owner, group, others) | gid << 16. The owner is root, and kOpen
// fails with kErrPerm for others without permission. With 0 only root may open paths in /dev, and everyone all others.
inline constexpr uint64_t kServeMode = 1u << 12;
// Groups of devices, as in /etc/group of T2
inline constexpr uint32_t kGidVideo = 16, kGidAudio = 17, kGidInput = 31;

enum ProtFlags : uint32_t {
    kProtRead  = 1u << 0,
    kProtWrite = 1u << 1,
    kProtExec  = 1u << 2,
    kMapShared = 1u << 3, // MAP_SHARED: preserve shared writable physical frame across kFork (no CoW)
    kMapFile   = 1u << 4, // File-backed kMap: handle = open fd, aux[1] = file offset
    kMapLazy   = 1u << 5, // Demand-zero lazy reservation: allocate & zero page on first fault
    kMapGuard  = 1u << 6, // Reserve an unmapped guard page immediately after the VMA
    kMapWc     = 1u << 7, // kShmMap: map DMA buffer write-combining (PCI/DMA owners only)
};

enum AdviseOp : uint32_t {
    kAdvDontNeed = 1, // Release resident anonymous pages back to PMM (re-fault as zero), and pages of the caller's own
                      // kShmLazy objects, also from VMs; kErrBusy if other processes or devices use the object
    kAdvWillNeed = 2, // Prefault lazy pages into physical memory
    kAdvSync     = 3, // Flush dirty MAP_SHARED file-backed pages
    kAdvCacheFlush = 4, // Write back CPU cache for mapped pages/devices that scanout reads directly
};

// A read of length 0 on a disk writes out what blk-srv has cached of it; at this position (aux[1]) the drive does it with its own cache, too.
constexpr uint64_t kBlkSyncDrive = 1ull << 62;
// A write at this position (aux[1]) discards (TRIMs) byte ranges described by BlkDiscardRange[] in the payload.
constexpr uint64_t kBlkDiscard = 1ull << 61;

struct BlkDiscardRange {
    uint64_t offset; // byte offset relative to disk or partition
    uint64_t length; // byte length to discard
};
// A write at this position (aux[1]) by uid 0 opens the disk or partition as an encrypted volume, /dev/mapper/<name>. The payload,
// in shared memory only, is a BlkCryptMap, the key (AES-XTS, 32 or 64 bytes) and the name. "crypt close <name>" in /dev/blk0.ctl ends it.
constexpr uint64_t kBlkCrypt = 1ull << 60;

struct BlkCryptMap {
    uint64_t offset;      // of the data in the disk or partition, in bytes
    uint64_t size;        // in bytes, 0 = all that follows
    uint64_t iv;          // number of the first sector, which always counts units of 512 bytes
    uint32_t sector_size; // 512 to 4096: what is encrypted as one
    uint32_t flags;       // kCryptDiscards
    uint32_t key_len, name_len;
};
inline constexpr uint32_t kCryptDiscards = 1u << 0; // pass discards on, which shows what is unused

enum SqeFlags : uint8_t {
    kSqeFlagShm       = 1u << 0, // Zero-copy read/write: aux[0] = shm_id, offset = byte offset
    kSqeFlagLink      = 1u << 1, // Linked SQE chain: retry on kErrAgain in-place, cancel rest on error
    kSqeFlagLastFd    = 1u << 2, // Substitute handle with fd produced by preceding kOpen in chain
    kSqeFlagWaitReply = 1u << 3, // Synchronous kWrite: block until server sends kIpcReply
    kSqeFlagNonBlock  = 1u << 4, // kRead, kWrite: kErrWouldBlock instead of waiting, as on a kStatusNonBlock file
    kSqeFlagPassFd    = 1u << 5, // kWrite to service: transfer local cap fd in aux[2] into server's fd table (msg.file_offset)
};

enum OpenFlags : uint32_t {
    kOpenRead   = 1u << 0,
    kOpenWrite  = 1u << 1,
    kOpenCreate = 1u << 2,
    kOpenAppend = 1u << 3,
    kOpenTrunc  = 1u << 4,
    kOpenExclusive = 1u << 5, // with kOpenCreate, fail if the directory entry exists
    kOpenNoFollow  = 1u << 7, // do not follow a trailing symbolic link
    kOpenNonBlock = 1u << 18, // do not wait for a FIFO peer
    kOpenCloseOnExec = 1u << 17, // kExec closes the descriptor; copies do not have the flag, except those of kFork
    kOpenExec = 1u << 19, // to run the file: needs the permission to execute it, and nobody writes to it meanwhile (kErrTextBusy)
};

// kFileStatus result above the OpenFlags. Descriptors made by kDup2, kFork and kSpawn share the status.
enum StatusFlags : uint32_t {
    kStatusNonBlock = 1u << 24,
    kStatusPipe     = 1u << 25, // a pipe or socket pair
    kStatusServer   = 1u << 26, // a file of a service: reads and longer writes need kSqeFlagShm
    kStatusTerminal = 1u << 27, // and its service has kServeTerminal
};
inline constexpr uint32_t kStatusGet = 0u;
inline constexpr uint32_t kStatusSet = 1u << 31;
inline constexpr uint32_t kStatusSetFd = 1u << 30; // for this descriptor alone, with kOpenCloseOnExec or without

// kFilePosition op_flags. A thread holds one position at most and gets its signals once it has set it.
enum PositionOp : uint32_t { kPositionGet = 0, kPositionHold = 1, kPositionSet = 2 };

// Optional creation permissions for kOpen and kMkdir. Older clients use server defaults.
inline constexpr uint32_t kCreateMode = 1u << 6;
inline constexpr uint32_t kCreateModeShift = 8;
inline constexpr uint32_t kCreateModeMask = 0777u;
static_assert(((kCreateMode | kCreateModeMask << kCreateModeShift) &
               (kOpenRead | kOpenWrite | kOpenCreate | kOpenAppend | kOpenTrunc | kOpenExclusive | kOpenNoFollow | kOpenCloseOnExec)) == 0);
inline constexpr uint32_t kUnlinkDir = 1u << 0; // kUnlink: only if it is a directory
inline constexpr uint32_t kStatNoFollow = 1u << 0;
// Optional aux[1] points to a ClockTime for mtime. Keeps the original StatInfo size.
inline constexpr uint32_t kStatMtime = 1u << 3;
// kStat on a path: writes its resolved filesystem mount point (including NUL) to aux[0], of capacity aux[1].
inline constexpr uint32_t kStatMount = 1u << 1;
// Opt in to a positive success result when the server supplies permissions.
// A zero result still means success with no mode information.
inline constexpr uint32_t kStatMode = 1u << 2;
inline constexpr uint32_t kStatModeValid = 1u << 12; // low 12 bits are POSIX permissions

inline constexpr bool must_create(uint32_t flags) {
    return (flags & (kOpenCreate | kOpenExclusive)) == (kOpenCreate | kOpenExclusive);
}
inline constexpr bool follow_open(uint32_t flags) {
    return !must_create(flags) && (flags & kOpenNoFollow) == 0u;
}
inline constexpr uint16_t creation_mode(uint32_t flags, uint16_t fallback) {
    return (flags & kCreateMode) ? static_cast<uint16_t>((flags >> kCreateModeShift) & kCreateModeMask)
                                 : fallback;
}

enum CapBits : uint32_t {
    kCapConsole = 1u << 0,
    kCapServer  = 1u << 1,
    kCapBlk     = 1u << 2,
    kCapNet     = 1u << 3,
    kCapSpawn   = 1u << 4,
    kCapBind    = 1u << 5,
    kCapSuper   = 1u << 6, // Supervisor capability: gates kKill and kSpawnServer
    kCapHwmon   = 1u << 7, // Read-only hardware monitoring: allow-listed CPU/sideband registers, host bridge config
    kCapHwCtl   = 1u << 8, // Hardware control writes in servers: I2C writes and scans, CPU speed and power controllers.
                           // Spawn and fork keep it, setuid to root by a server that holds it adds it, another uid drops it
    kCapsEnd,              // after the last bit: a new bit goes above and into one class below
};

// Role caps only let a server do its own job; privilege caps reach beyond the process: devices of a whole class,
// port I/O and DMA (Console, Blk, Net), other processes (Spawn, Super), hardware registers (Hwmon, HwCtl).
inline constexpr uint32_t kRoleCaps = kCapServer | kCapBind;
inline constexpr uint32_t kPrivilegeCaps = kCapConsole | kCapBlk | kCapNet | kCapSpawn | kCapSuper | kCapHwmon | kCapHwCtl;
static_assert((kRoleCaps & kPrivilegeCaps) == 0 && (kRoleCaps | kPrivilegeCaps) == ((kCapsEnd - 1u) << 1) - 1u,
              "every capability bit is in exactly one class");

inline constexpr uint32_t kAffinityGet = 0u; // kSetAffinity op_flags with a mask buffer
inline constexpr uint32_t kAffinitySet = 1u;

inline constexpr uint32_t kSpawnNoCaps = 1u << 8; // op_flags bit: attenuate child caps to 0
inline constexpr uint32_t kSpawnElfBuf = 1u << 9; // op_flags bit: addr/len is raw ELF binary in user memory
inline constexpr uint32_t kSpawnCore1  = 1u << 10;// op_flags bit: schedule dynamically on Core 1 (SMP)
inline constexpr uint32_t kSpawnServer = 1u << 11;// op_flags bit: grant kCapServer & is_server=true (requires kCapSpawn)
// kSpawnElfBuf: aux[0..1] gives the address and byte length of consecutive
// NUL-terminated strings (including argv[0]). Otherwise it is a command line.
// There is no fixed argument count or per-argument limit: the kernel copies the
// block into per-task storage sized at runtime. Arguments plus the inherited
// environment must fit the kernel's ARG_MAX budget (a quarter of the per-task
// stack reservation, further bounded by installed memory, like Linux), else
// the spawn fails with kErrTooBig. Children read the exact NUL-separated block
// back from /proc/argv; /proc/args keeps the legacy space-joined text form.
inline constexpr uint32_t kSpawnArgv = 1u << 12;
inline constexpr uint32_t kSpawnStopped = 1u << 13; // op_flags bit: the child first runs after kSignal with kSigCont
// Inherit the controlling terminal independently of stdio unless explicitly
// changed. kSpawnTty takes a read/write terminal descriptor in Sqe::offset.
inline constexpr uint32_t kSpawnTty = 1u << 14;
inline constexpr uint32_t kSpawnDetach = 1u << 15;
// The child's pages never go to swap (kCapSuper, ignored without it): for programs that swap itself depends on.
// Servers (kSpawnServer) are so anyway.
inline constexpr uint32_t kSpawnNoSwap = 1u << 16;
// op_flags bit, also of kExec: addr is a descriptor of the program, len the size of the file. What is only read comes
// from the file on first use if it was opened with kOpenExec on a server with kServeExec, else all is loaded at once.
inline constexpr uint32_t kSpawnElfFile = 1u << 17;
// kSpawn aux[2] stdio inheritance: kSpawnStdio passes the caller's fd (bits 16-31) as the child's
// fd 0 and fd (bits 0-15) as fd 1, kSpawnStderr passes fd (bits 48-63) as fd 2. 0xFFFF skips a slot.
inline constexpr uint64_t kSpawnStdio  = 1ULL << 32;
inline constexpr uint32_t kDupLowest = 0xFFFFFFFFu;
inline constexpr uint64_t kSpawnStderr = 1ULL << 33;
inline constexpr uint64_t spawn_stdio(int32_t in_fd, int32_t out_fd, int32_t err_fd = -1) {
    return kSpawnStdio | (static_cast<uint64_t>(static_cast<uint16_t>(in_fd)) << 16) |
           static_cast<uint16_t>(out_fd) |
           (err_fd >= 0 ? kSpawnStderr | (static_cast<uint64_t>(static_cast<uint16_t>(err_fd)) << 48) : 0u);
}

enum ConsoleDevKind : uint32_t {
    kConsole16550Mmio      = 1,
    kConsolePl011Mmio      = 2,
    kConsoleCom1Io         = 3,
    kConsoleEsccMmio       = 4,
    kConsole16550Stride256 = 5, // SGI O2 MACE ISA 16550A (0x100 register stride)
    kConsoleDwApbMmio      = 6, // Synopsys DW-APB UART: 32-bit registers, reg-shift=2 (JH7110 / VisionFive 2)
    kConsoleZ8530Sun4m     = 7, // Sun4m Slavio Zilog Z8530 SCC: Channel A ctrl=+4, data=+6
    kConsoleZ8530Stride2   = 8, // Zilog Z8530 SCC with 2-byte stride: Channel A ctrl=+0, data=+2 (NeXT, Sharp X68030)
    kConsoleZ8530Stride4   = 9, // Zilog Z85C30 SCC with 4-byte stride: Channel A ctrl=+0, data=+4 (NuBus PowerMac)
    kConsole16550Stride8   = 10, // 16450 with 8-byte register stride (Samsung MAGIC Station II)
    kConsoleAppleS5lMmio   = 11, // Apple Silicon Samsung S5L-derived UART (apple,s5l-uart)
    kConsoleIngenicMmio    = 12, // Ingenic JZ47xx UART: 16550 with 32-bit registers, reg-shift=2; FCR bit 4 keeps it running
    kConsoleBcmAuxMmio     = 13, // Mini UART of the BCM2835 to BCM2711: as kConsoleDwApbMmio, IER bit 2 lets its interrupts out
    kConsoleBfinUart       = 14, // on-chip UART of an ADSP-BF5xx Blackfin
    kConsoleHvTerm         = 15, // terminal of a hypervisor, by the kernel: /dev/hvterm
};

inline constexpr uint32_t kConsoleScreenKeyboard = 1u << 0;

struct ConsoleDevInfo {
    uint32_t kind;
    uint32_t io_port;
    uint64_t mmio_va;
    uint32_t irq;
    uint32_t flags;
};

struct BlkDevInfo {
    uint32_t present;
    uint32_t io_port; // Non-zero for VirtIO-PCI legacy I/O-port transport
    uint64_t mmio_va; // Mapped VA including sub-page offset (e.g., 0x200 on aarch64)
    uint32_t irq;     // Delegated hardware IRQ (or 0 if polled)
    uint32_t pci_bdf; // pci_encode_bdf address + 1 if the device is a PCI function (0 = none)
};

struct FbBootInfo {
    uint64_t fb_va;
    uint32_t width;
    uint32_t height;
    uint32_t pitch;
    uint32_t bpp;
    uint32_t mapped_bytes;
    uint32_t present;
    uint64_t fb_dma; // Optional platform GPU bus address of the first pixel, zero without DMA access
    // If nonzero, scanout_count frames of scanout_span bytes each follow the
    // original mapped_bytes in virtual memory. Their DMA addresses start here.
    uint64_t scanout_dma;
    uint32_t scanout_span;
    uint32_t scanout_count; // Zero on older kernels means two.
};
static_assert(offsetof(FbBootInfo, fb_dma) == 32 && offsetof(FbBootInfo, scanout_dma) == 40 && sizeof(FbBootInfo) == 56);

// kFork: a self-reaping process whose remaining descendants end with it.
// A nested detached fork starts an independent session.
inline constexpr uint32_t kForkSession = 1u;

// kWait on a specific child can copy its CPU ticks, including its waited-for descendants, to addr.
inline constexpr uint32_t kWaitNoHang = 1u;
// Probe a specific task without collecting its exit. With kWaitNoHang, a live
// task returns kErrAgain and sets kCqeFlagServing if it owns an endpoint.
// A nonempty addr/len restricts the check to that exact registered path.
inline constexpr uint32_t kWaitPeek = 8u;
inline constexpr uint32_t kCqeFlagServing = 1u << 1;
inline constexpr uint32_t kWaitCpuTicks = 2u;
// A server that answers a read later maps the client's memory, asks whether the client still waits, then writes.
inline constexpr uint64_t kReplyQuery = 1u;
// Clients get kErrTimedOut after 5 s. While a server says at least every 5 s that it works, all that wait for it, also behind
// other servers or with a request it has not taken yet, go on waiting, for 30 s in all.
inline constexpr uint64_t kReplyWorking = 2u;
// kIpcReply aux[0] = kReplyPassFd: transfer server's local cap fd in aux[1] into client's fd table;
// the new client fd + 1 is returned in Cqe::flags (0 if none).
inline constexpr uint64_t kReplyPassFd = 3u;
// kStat keeps kind and low 28 size bits in status. aux[1] supplies the remaining four size bits.
// Optional aux[2] = kStatModeValid | permissions, including for mode 0000.
inline constexpr uint64_t kReplyStat = 4u;
// Bit 4 of aux[1] indicates mtime in offset (seconds) and len (nanoseconds).
inline constexpr uint32_t kReplyStatMtime = 1u << 4;
// Terminal kOpen: aux[1] gives a nonzero generation for a controllable slave.
// Reopen sends the original fid and generation in the high half of file_offset.
inline constexpr uint64_t kReplyTerminal = 5u;
// With status kErrLink: the path leads through a symbolic link, whose target is at addr/len. aux[1] = length of the path behind
// the link, aux[2] = 1 for the second path of kRename and kLink. The kernel goes on with the new path, maybe at another server.
inline constexpr uint64_t kReplyLink = 6u;
inline constexpr uint64_t kReplyFifo = 7u; // kOpen returned a fid, aux[1] is its filesystem inode
inline constexpr uint64_t kReplyRegular = 8u; // kOpen returned a regular file, aux[1] is its filesystem inode
inline constexpr uint32_t kWaitChildren = 4u; // handle 0: children only, kErrNoEnt without any

// The payload SHM id travels in the high half of IpcMsg::file_offset, leaving
// shm_id available for long paths. The low half carries the operation.
// Stat and Lstat return the mount id and fill FileAttributes. Readlink returns
// the byte count and raw target. GetLock and SetLock exchange FileLock.
enum class FileControl : uint32_t {
    kStat, kLstat, kReadlink, kSetTimes, kChmod, kChown, kSync, kGetLock, kSetLock,
    kSymlink, // makes the path a symbolic link to the NUL-terminated payload
    kMkfifo   // FileAttributes::mode contains the masked permissions
};
struct FileAttributes {
    uint32_t inode, mode, size, blocks, block_size, links, uid, gid;
    uint32_t atime, mtime, ctime;
};
struct FileLock {
    uint64_t first, last; // inclusive offsets, INT64_MAX for the rest of the file
    uint32_t type, pid;   // 0 read, 1 write, 2 unlock. pid is output only
};

struct StatInfo {
    uint32_t inode;
    uint32_t kind;   // 1 = file, 2 = directory, 3 = symbolic link, 4 = unsized stream or generated text, 5 = FIFO
    uint32_t size;   // byte size
    uint32_t blocks; // 512-byte sectors allocated
};

struct FsSpace {
    uint64_t blocks = 0, free_blocks = 0, available_blocks = 0;
    uint64_t inodes = 0, free_inodes = 0; // inodes == 0 when the filesystem has no inode limit
    uint32_t block_size = 0;
    uint32_t type = 0; // optional statfs filesystem magic
    char source[64]{};
};
static_assert(sizeof(FsSpace) == 112);

// kPollHup of an open /proc/<pid>/status: the process has ended and kWait can collect it, or has done so.
enum PollEvents : uint16_t {
    kPollIn      = 1u << 0,
    kPollOut     = 1u << 1,
    kPollHup     = 1u << 2,
    kPollNval    = 1u << 3,
    kPollEdge    = 1u << 8, // kEventSet: edge-triggered delivery (re-armed only on state transition)
    kPollOneShot = 1u << 9, // kEventSet: disarm after one delivery until kEventSetMod re-arms it
};

inline constexpr uint32_t kPollForever = 0xFFFFFFFFu;

struct PollFd {
    int32_t  fd;
    uint16_t events;
    uint16_t revents;
};

struct EventItem {
    uint64_t user_data;
    int32_t  fd;
    uint16_t events;
    uint16_t reserved;
};

inline constexpr uint32_t kIsattyPosix = 1u; // queries actual descriptors, including PTY masters

enum Signal : uint32_t {
    kSigHup  = 1,
    kSigInt  = 2,
    kSigAbrt = 6,
    kSigKill = 9,
    kSigUsr1 = 10,
    kSigSegv = 11, // also stands for the other faults
    kSigPipe = 13,
    kSigAlrm = 14,
    kSigTerm = 15,
    kSigCont = 18,
    kSigTstp = 20,
    kSigWinch = 28,
};

// kDebug op_flags. handle = id of the process, or of one of its threads; attaching needs kCapSuper, or the process
// is a child with no rights beyond those of the caller. All else needs the attachment. docs/debugging.md
enum class DebugOp : uint32_t {
    kAttach = 1, // becomes the debugger and stops the process -> 0
    kDetach = 2, // resumes it without a debugger, an event is dropped -> 0
    kStop   = 3, // stops all threads -> 0; kWait tells when they are
    kCont   = 4, // resumes the thread `handle`, with len = kDebugAll all, the next one first, for one instruction with kDebugStep -> 0;
                 // kErrBusy: kWait has an event to report, kErrNotImpl: the CPU cannot step
    kWait   = 5, // addr = DebugEvent*, aux[0] = ms (0 = no limit), len = kDebugNoWait; handle 0 = any debugged process
                 // -> 0 with the process stopped, kErrAgain: call again, kErrTimedOut, kErrNoEnt: no such process
    kInfo   = 6, // addr = DebugInfo*, aux[0] = DebugThread*, aux[1] = entries there -> threads of the process
    kRegs   = 7, // addr = DebugReg*, len = entries there -> registers of the stopped thread `handle`
    kSetReg = 8, // len = index of the register, offset = value; bits with effect on privileges stay -> 0
    kRead   = 9, // offset = address in the process, addr = buffer, len = bytes -> bytes copied, up to the first hole
    kWrite  = 10, // the reverse, also to read-only pages; not to shared memory -> bytes copied
    kMaps   = 11, // addr = DebugMap*, len = max entries -> total map count
    kWatch  = 12, // aux[0] = slot (0..3), offset = addr, len = bytes (0 clears), aux[1] = DebugWatchKind -> 0
};

inline constexpr uint32_t kDebugAll    = 1u; // kCont
inline constexpr uint32_t kDebugStep   = 2u; // kCont, only the thread `handle` steps
inline constexpr uint32_t kDebugNoWait = 1u; // kWait

enum DebugEventKind : uint32_t {
    kDebugStopped = 1, // after kAttach or kStop
    kDebugFault   = 2, // the thread did something it would be ended for; code = cause, of the architecture
    kDebugExit    = 3, // the process has ended and is no longer debugged; code = exit code
    kDebugFork    = 4, // a new child of a debugged process, also debugged, before its first instruction; code = parent
    kDebugExec    = 5, // the process runs another program, before its first instruction
    kDebugBreak   = 6, // the thread is at a breakpoint instruction, pc is its address
    kDebugStepped = 7, // after kDebugStep; a system call that waits counts as done
    kDebugWatch   = 8, // the thread accessed a watched address; addr = access addr, code = DebugWatchKind
};

enum DebugMapFlags : uint32_t {
    kDebugMapRead   = 1u << 0,
    kDebugMapWrite  = 1u << 1,
    kDebugMapExec   = 1u << 2,
    kDebugMapShared = 1u << 3,
};

struct DebugMap {
    uint64_t start;
    uint64_t end;
    uint32_t flags;
    uint32_t pad;
};

enum DebugWatchKind : uint32_t {
    kDebugWatchOff       = 0,
    kDebugWatchWrite     = 1,
    kDebugWatchReadWrite = 2,
};

struct DebugEvent {
    uint32_t pid, tid, kind, code;
    uint64_t pc, addr; // addr: of the access that failed
};

struct DebugInfo {
    uint32_t pid, parent, caps, threads;
    uint64_t code_lo, code_hi; // executable part of the program
    char name[16];
};

struct DebugThread {
    uint32_t tid;
    char state; // as in /proc/<pid>/status; B: also while stopped, in a system call that waits
    uint8_t pad[3];
};

enum DebugRegRole : uint32_t { kDebugRegGeneral, kDebugRegPc, kDebugRegSp, kDebugRegFp, kDebugRegRa, kDebugRegStatus };

struct DebugReg {
    char name[8];
    uint32_t role, pad;
    uint64_t value;
};

inline constexpr uint64_t kSigDfl = 0;
inline constexpr uint64_t kSigIgn = 1;

inline constexpr uint32_t kSegvMapErr = 1; // address not mapped to object
inline constexpr uint32_t kSegvAccErr = 2; // invalid permissions for mapped object

inline constexpr uint32_t kSaSigInfo   = 4u;
inline constexpr uint32_t kSaOnStack   = 0x08000000u;
inline constexpr uint32_t kSaRestart   = 0x10000000u;
inline constexpr uint32_t kSaNodefer   = 0x40000000u;
inline constexpr uint32_t kSaResethand = 0x80000000u;

struct SigInfo {
    int32_t  si_signo;
    int32_t  si_errno;
    int32_t  si_code;
    uint32_t si_error;  // arch fault error code (x86_64 #PF: bit 0=P, bit 1=W/R, bit 2=U/S, bit 4=I/D)
    uint64_t si_addr;   // faulting virtual address
    uint64_t si_trapno; // arch exception vector / cause
};
static_assert(sizeof(SigInfo) == 32, "SigInfo layout");

// Register slots matching Linux x86_64 ucontext_t::uc_mcontext.gregs[]
enum SigRegX64 : uint32_t {
    kSigRegR8 = 0,
    kSigRegR9 = 1,
    kSigRegR10 = 2,
    kSigRegR11 = 3,
    kSigRegR12 = 4,
    kSigRegR13 = 5,
    kSigRegR14 = 6,
    kSigRegR15 = 7,
    kSigRegRdi = 8,
    kSigRegRsi = 9,
    kSigRegRbp = 10,
    kSigRegRbx = 11,
    kSigRegRdx = 12,
    kSigRegRax = 13,
    kSigRegRcx = 14,
    kSigRegRsp = 15,
    kSigRegRip = 16,
    kSigRegEfl = 17,
    kSigRegCsGsFs = 18,
    kSigRegErr = 19,
    kSigRegTrapno = 20,
    kSigRegOldmask = 21,
    kSigRegCr2 = 22,
    kSigRegCount = 23,
};

struct SigMContext {
    uint64_t gregs[kSigRegCount];
};

struct SigUContext {
    uint64_t    uc_flags;
    uint64_t    uc_link;
    uint64_t    uc_sigmask;
    SigMContext uc_mcontext;
};
static_assert(sizeof(SigUContext) == 208, "SigUContext layout");

enum ErrCode : int32_t {
    kErrOk       = 0,
    kErrInval    = -1,
    kErrNoEnt    = -2,
    kErrBadFd    = -3,
    kErrPerm     = -4,
    kErrNoMem    = -5,
    kErrNotImpl  = -6,
    kErrAgain    = -7,
    kErrReset    = -8,
    kErrExists   = -9,
    kErrIo       = -10, // hardware access faulted
    kErrTooBig   = -11, // argument list/environment exceeds the kernel's ARG_MAX budget (E2BIG)
    kErrIntr     = -12, // a signal handler ran during the wait (EINTR)
    kErrWouldBlock = -13, // the file is non-blocking and the operation would have to wait
    kErrNotTty   = -14,
    kErrNoXio    = -15, // no controlling terminal (ENXIO)
    kErrBusy     = -16, // resource held by another client (EBUSY), e.g. exclusive device open
    kErrXDev     = -17, // both paths of a kRename or kLink are not on the same file system (EXDEV)
    kErrLink     = -18, // only from a file server to the kernel, with kReplyLink
    kErrNotEmpty = -19, // the directory to remove or to replace has entries (ENOTEMPTY)
    kErrNotDir   = -20, // ENOTDIR, for kUnlinkDir
    kErrNoMedium = -21, // no disk in the drive (ENOMEDIUM)
    kErrNoBatch  = -22, // retry a linked open through the kernel, before any side effects
    kErrTextBusy = -23, // a program that runs cannot be written, one open for writing cannot run (ETXTBSY)
    kErrTimedOut = -110,
};

// Fixed-width IPC message delivered from microkernel to a user-space Plan 9 server.
enum IpcMsgFlags : uint32_t {
    kIpcFlagLink    = 1u << 16, // next IpcMsg in server queue is linked to this one
    kIpcFlagLastFid = 1u << 17, // substitute fid opened by preceding linked kOpen
    kIpcFlagPathShm = 1u << 18, // path payload is in SHM (msg.shm_id, msg.shm_offset)
    kIpcFlagNonBlock = 1u << 19, // kServePoll servers: reply kErrWouldBlock instead of waiting
    kIpcFlagAppend  = 1u << 20, // kServeFiles servers: write at the end of the file, file_offset does not count
    kIpcFlagPassFd  = 1u << 21, // kWrite carried a kernel cap fd; msg.file_offset holds the server's new local fd
    kIpcFlagWaitReply = 1u << 23, // synchronous write: kReplyQuery distinguishes cancellation from a posted write
    kIpcFlagWriteThrough = 1u << 22, // kWrite: reply once the data went to the device, past the server cache (kernel swap; any
                                     // client may set it, it only costs speed)
};

// data starts at a multiple of 8: servers read 64-bit fields of inline payloads, and strict-alignment CPUs
// (sparc64, mips, older ARM) trap on misaligned loads.
struct IpcMsg {
    uint32_t req_id;
    uint32_t client_id;
    uint32_t op;
    uint32_t len;
    uint32_t shm_id;     // Non-zero when zero-copy SHM payload is used
    uint32_t shm_offset; // Offset into shared 4 KiB page
    uint64_t file_offset;// 64-bit byte offset for kRead/kWrite, or op_flags for kOpen/kMkdir/kStat
    uint32_t reserved;   // Endpoint index on kIpcRecvAny
    uint32_t fid;        // Server-assigned file handle for prefix-mounted VFS
    uint16_t client_uid; // Caller UID credential
    uint16_t client_gid; // Caller GID credential
    // Caps of the sending thread when the kernel queued the message; set by the kernel, 0 for its own messages
    // (client_id 0). A server that makes a request for one of its clients sends with its own caps.
    uint32_t client_caps;
    alignas(8) char data[104]; // Inline fallback payload / subpath for kOpen & kUnlink
};
static_assert(offsetof(IpcMsg, data) % 8 == 0 && sizeof(IpcMsg) == 152, "IpcMsg layout");

// Root administration in a server, as the kernel grants it: uid 0, or kCapSuper of a server that changed its uid
inline bool client_root(const IpcMsg& m) { return m.client_uid == 0 || (m.client_caps & kCapSuper) != 0; }

struct alignas(64) Sqe {
    uint8_t  opcode;
    uint8_t  flags;
    uint16_t reserved;
    uint32_t handle;
    uint64_t offset;
    uint64_t addr;
    uint32_t user_data;
    uint32_t op_flags;
    uint64_t len;
    uint64_t aux[3];
};

static_assert(sizeof(Sqe) == 64, "Sqe must be 64 bytes");

// The operations whose len is a size of memory; the len of every other one fits 32 bits.
constexpr bool long_length(OpCode op) {
    return op == OpCode::kShmCreate || op == OpCode::kShmMap || op == OpCode::kMap || op == OpCode::kUnmap ||
           op == OpCode::kProtect || op == OpCode::kRemap || op == OpCode::kAdvise;
}

inline constexpr uint32_t kCqeFlagMore = 1u << 0; // kIpcRecv CQE: more messages are already queued on owned endpoints

struct alignas(16) Cqe {
    uint64_t user_data;
    int32_t  result;
    uint32_t flags;
};

static_assert(sizeof(Cqe) == 16, "Cqe must be 16 bytes");

struct alignas(64) IoRing {
    uint32_t sq_head;
    uint32_t sq_tail;
    uint32_t cq_head;
    uint32_t cq_tail;
    uint32_t capacity;
    uint32_t mask;
    uint32_t reserved[10];
    Sqe sq[kRingCapacity];
    Cqe cq[kRingCapacity];
};

inline uint32_t atomic_load_acq(const uint32_t* ptr) {
    return __atomic_load_n(ptr, __ATOMIC_ACQUIRE);
}

inline void atomic_store_rel(uint32_t* ptr, uint32_t val) {
    __atomic_store_n(ptr, val, __ATOMIC_RELEASE);
}

} // namespace abi
