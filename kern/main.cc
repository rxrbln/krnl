// Microkernel: Kernel globals, logging, ring dispatch, trap entry, and boot
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"
#ifdef __x86_64__
#include <cpuid.h>
#endif

namespace kern_int {


const hal::HalOps* g_hal = nullptr;
const hal::BootInfo* g_boot = nullptr;
kern::Pmm g_pmm;
// Strict acyclic lock ordering (NEVER acquire in reverse order):
//   g_kern_lock (optional; bypassed on fast syscall/anon-fault paths) -> Task::mm_lock -> g_shm_lock -> g_klog_lock -> Pmm::lock_
//   (or Pmm::mags_[c].lock).
// Note: Pmm::lock_ and Pmm::mags_[c].lock are never nested with each other.
// Heavy non-shared work (DynamicElfStage copy, kern::load_elf, UART kwrite) runs
// with g_kern_lock released.
kern::SpinLock g_kern_lock;
volatile uint32_t g_futex_waiter_count = 0u;
kern::SpinLock g_shm_lock;
kern::SpinLock g_klog_lock;
uintptr_t g_kern_lock_spins = 0;
uintptr_t g_fast_syscalls = 0;
uintptr_t g_fast_anon_faults = 0;
volatile uint32_t g_smp_sched_ready = 0;
uint64_t g_tick_interval = 0;
uint64_t g_brief_idle = 0; // 200 us
uint64_t g_hold_time = 0;  // 250 us
volatile uint64_t g_timer_ticks = 0;
// CPUs without work have no tick. Whoever is awake moves the clock, and g_alarm_cpu has its timer set for the next
// deadline, between ticks if need be.
kern::SpinLock g_clock_lock;  // innermost
uint64_t g_clock_start = 0;   // timer_now() at the start of the kernel: the counter may run since power-on
hal::PhysAddr g_vdso_pa = 0;
hal::VirtAddr g_vdso_va = 0;
bool g_vdso_fixed_counter = false;
uint32_t g_vdso_ns_mult = 0;
uint32_t g_vdso_ns_shift = 0;
uint32_t g_vdso_seq = 0;
uint64_t g_clock_due = 0;     // timer_now() at the next tick
uint64_t g_next_deadline = 0; // timer_now() at the earliest deadline, 0 without any
uint64_t g_next_lazy = 0;     // of the waits that only a CPU with work ends
uint32_t g_alarm_cpu = kern::CpuSet::kNone;
uint64_t g_alarm_at = 0;
uint32_t g_load_due = 500;    // tick of the next load sample
// Runnable tasks, sampled every five seconds in units of 1/2048 task.
uint32_t g_load_avg[3]{};
uint64_t g_boot_epoch = 0;
uint64_t g_rtc_base_secs = 1767225600; // 2026, where the machine has no clock
uint32_t g_clock_sets = 0;
int32_t g_rtc_offset = 0;

// Whether word stands alone on the command line
static bool cmdline_word(const char* cmd, const char* word) {
    size_t len = 0;
    while (word[len]) ++len;
    while (cmd && *cmd) {
        while (*cmd == ' ' || *cmd == '\t') ++cmd;
        const char* p = cmd;
        while (*cmd && *cmd != ' ' && *cmd != '\t') ++cmd;
        if (static_cast<size_t>(cmd - p) == len && __builtin_memcmp(p, word, len) == 0) return true;
    }
    return false;
}

// Signed seconds added to a board's RTC
static int32_t rtc_offset(const char* cmd) {
    constexpr char key[] = "rtc.offset=";
    while (cmd && *cmd) {
        while (*cmd == ' ' || *cmd == '\t') ++cmd;
        const char* p = cmd;
        while (*cmd && *cmd != ' ' && *cmd != '\t') ++cmd;
        if (cmd - p < static_cast<int>(sizeof(key)) || __builtin_memcmp(p, key, sizeof(key) - 1)) continue;
        p += sizeof(key) - 1;
        const bool negative = *p == '-';
        if (negative || *p == '+') ++p;
        if (p == cmd) continue;
        int32_t seconds = 0;
        while (p < cmd && *p >= '0' && *p <= '9' && seconds <= 86400)
            seconds = seconds * 10 + (*p++ - '0');
        if (p == cmd && seconds <= 86400) return negative ? -seconds : seconds;
    }
    return 0;
}
// Guarded by g_shm_lock. All slots below g_shm_free_hint are in use, so ids stay dense.
kern::Vec<ShmObject> g_shm;
size_t g_shm_free_hint = 0;
uint32_t g_zero_copy_writes = 0;
kern::Table<IrqLine, 0> g_irq_lines; // by interrupt number, up to the highest one claimed
kern::Vec<uint32_t> g_held_irqs;     // lines the timer opens after the grace period

CrossCoreIpcRing g_xcore_to_core1;
uint32_t g_xcore_ipc_replies = 0;
uint32_t g_core1_online = 0;
hal::CpuId g_sec_cpu_id = 1; // first secondary CPU that came online
uint32_t g_core1_remote_reads = 0;

CorePmmCache g_c1_pmm{};

char g_klog_boot[8192];              // keeps the start of the log after that
char* g_klog = g_klog_boot;          // moves to its own place once the memory size is known (grow_klog)
size_t g_klog_cap = sizeof(g_klog_boot); // power of two: byte seq is at g_klog[seq % cap]
uint64_t g_klog_seq = 0; // bytes ever logged
size_t g_klog_kept = 0;  // the first bytes, which stay in g_klog_boot
uint64_t g_klog_base = 0; // oldest byte that the moved ring got

// Oldest byte still in the ring.
uint64_t klog_first() { return g_klog_seq > g_klog_cap + g_klog_base ? g_klog_seq - g_klog_cap : g_klog_base; }

// Copies up to cap bytes from seq on (g_klog_lock held).
size_t klog_copy(char* dst, uint64_t seq, size_t cap) {
    size_t n = 0;
    for (; n < cap && seq + n < g_klog_seq; ++n) dst[n] = g_klog[static_cast<size_t>(seq + n) & (g_klog_cap - 1u)];
    return n;
}

static constexpr char kKlogGap[] = "\n[kern] a part of the log is missing here\n";

// The length visible through /dev/klog, including the boot prefix and any gap.
// The caller holds g_klog_lock.
uint64_t klog_size() {
    const uint64_t first = klog_first();
    if (first <= g_klog_kept) return g_klog_seq;
    return g_klog_kept + sizeof(kKlogGap) - 1u + (g_klog_seq - first);
}

// What /dev/klog has at off: the start of the boot also when the ring has lost it, then a line that says so, then the ring.
size_t klog_read(char* dst, uint64_t off, size_t cap) {
    const uint64_t first = klog_first();
    const bool gap = first > g_klog_kept;
    const uint64_t head = gap ? g_klog_kept + sizeof(kKlogGap) - 1u : g_klog_kept < g_klog_seq ? g_klog_kept : g_klog_seq;
    if (off >= head) return klog_copy(dst, gap ? first + off - head : off, cap);
    size_t n = 0;
    for (; n < cap && off + n < head; ++n) dst[n] = off + n < g_klog_kept ? g_klog_boot[off + n] : kKlogGap[off + n - g_klog_kept];
    return n;
}

// Once the console server claims /dev/kcons it prints kernel lines between its own writes,
// so both never share the UART at once; until then, and after it exits, the kernel writes directly.
int32_t  g_kcons_owner_id = -1;
uint64_t g_kcons_cursor = 0;   // next seq the owner prints
uint32_t g_kcons_pending = 0;  // unprinted bytes exist (atomic)
bool     g_kcons_waiting = false; // owner blocks in kIpcRecvAny with kIpcRecvWakeKlog (kern lock)

void kwrite_buf(const char* s, size_t len) {
    kern::SpinLockGuard guard(g_klog_lock);
    for (size_t i = 0; i < len; ++i, ++g_klog_seq) {
        if (g_klog_seq < g_klog_kept) g_klog_boot[g_klog_seq] = s[i];
        g_klog[static_cast<size_t>(g_klog_seq) & (g_klog_cap - 1u)] = s[i];
    }
    if (__atomic_load_n(&g_kcons_owner_id, __ATOMIC_ACQUIRE) >= 0) {
        __atomic_store_n(&g_kcons_pending, 1u, __ATOMIC_RELEASE);
        if (g_hal && g_hal->console_write_screen) g_hal->console_write_screen(s, len);
    } else if (g_hal && g_hal->console_write) {
        g_hal->console_write(s, len);
    }
}

// Copies unprinted log bytes from the owner's cursor; text that rotated out of the ring is skipped.
size_t kcons_take_locked(char* dst, size_t cap) {
    if (g_kcons_cursor < klog_first()) g_kcons_cursor = klog_first();
    const size_t n = klog_copy(dst, g_kcons_cursor, cap);
    g_kcons_cursor += n;
    if (g_kcons_cursor == g_klog_seq) __atomic_store_n(&g_kcons_pending, 0u, __ATOMIC_RELEASE);
    return n;
}

// Bytes taken that could not be handed out: the next read gets them again
void kcons_give_back_locked(size_t n) {
    g_kcons_cursor -= n;
    __atomic_store_n(&g_kcons_pending, 1u, __ATOMIC_RELEASE);
}

// The owner went away: the kernel prints what it left and writes directly again.
void kcons_release(int32_t owner_id) {
    kern::SpinLockGuard guard(g_klog_lock);
    if (g_kcons_owner_id != owner_id) return;
    __atomic_store_n(&g_kcons_owner_id, -1, __ATOMIC_RELEASE);
    char buf[256];
    for (size_t n; (n = kcons_take_locked(buf, sizeof(buf))) != 0;) {
        if (g_hal && g_hal->console_write) g_hal->console_write(buf, n);
    }
    __atomic_store_n(&g_kcons_pending, 0u, __ATOMIC_RELEASE);
}

// Shutdown, reboot: the console server will not run again, so print its backlog here.
void kcons_reclaim() {
    const int32_t owner = __atomic_load_n(&g_kcons_owner_id, __ATOMIC_ACQUIRE);
    if (owner >= 0) kcons_release(owner);
}

void kwrite(const char* fmt, ...) {
    if (!fmt) return;
    char buf[256];
    size_t len = 0;
    auto flush = [&]() {
        if (len > 0) {
            kwrite_buf(buf, len);
            len = 0;
        }
    };
    auto emit = [&](const char* s, size_t n) {
        while (n > 0) {
            if (len == sizeof(buf)) flush();
            const size_t space = sizeof(buf) - len;
            const size_t take = n < space ? n : space;
            for (size_t i = 0; i < take; ++i) buf[len++] = s[i];
            s += take;
            n -= take;
        }
    };
    va_list ap;
    va_start(ap, fmt);
    kern::vformat(emit, fmt, ap);
    va_end(ap);
    flush();
}

bool str_eq(const char* a, size_t a_len, const char* b) {
    size_t i = 0;
    while (i < a_len && b[i] != '\0') {
        if (a[i] != b[i]) {
            return false;
        }
        ++i;
    }
    return i == a_len && b[i] == '\0';
}

bool str_starts_with(const char* s, size_t s_len, const char* prefix) {
    size_t i = 0;
    while (prefix[i] != '\0') {
        if (i >= s_len || s[i] != prefix[i]) return false;
        ++i;
    }
    return true;
}

#ifndef KRNL_VERSION
#define KRNL_VERSION "0.16"
#endif
#ifndef KRNL_GIT_REV
#define KRNL_GIT_REV "unknown"
#endif

// Sized from the discovered functions (PMM-backed, grows on demand).
kern::Vec<PciDevice> g_pci_devs;

kern::CpuSet g_online_cpus; // CPUs the scheduler uses

kern::Vec<DtBusDev> g_dt_bus_devs;
uint32_t g_dt_node_count    = 0;

// ISA & ISAPnP 1.0a discovered devices.
abi::IsaDevice g_isa_devs[kern::isa::kMaxIsaDevices];
size_t         g_isa_dev_count  = 0;
uint16_t       g_isapnp_rd_port = 0;
kern::Table<OpenFile> g_open_files;
size_t g_open_files_free = 1; // none free below, 0 stays unused
kern::Table<CapObj> g_cap_objs;
size_t g_fd_limit = 0; // descriptors per task, set from the memory size

bool FdTable::reserve(size_t n) { return n <= g_fd_limit && table_.reserve(n); }

bool FdTable::put(size_t fd, const FdEntry& e) {
    if (!reserve(fd + 1u)) return false;
    table_[fd] = e;
    if (fd >= end_) end_ = fd + 1u;
    return true;
}

int32_t FdTable::add(const FdEntry& e, size_t lowest) {
    size_t fd = lowest > free_from_ ? lowest : free_from_;
    while (fd < end_ && table_[fd].kind != FdKind::kNone) ++fd;
    if (!put(fd, e)) return abi::kErrNoMem;
    if (lowest <= free_from_) free_from_ = fd + 1u;
    return static_cast<int32_t>(fd);
}
uint32_t g_cow_faults = 0;
uint32_t g_demand_faults = 0;
uint32_t g_thp_faults = 0;
uint32_t g_pt_pages_alloc = 0;
uint32_t g_perf_syscalls = 0;
uint32_t g_perf_opcodes[kPerfOpMax]{};
uint32_t g_perf_vm_ops[kPerfVmOps]{};
uintptr_t g_perf_vm_entries = 0;
uint32_t g_perf_vm_exits[kPerfVmExits]{};
uint32_t g_perf_vm_fills = 0;
PerfVmIoSlot g_perf_vm_io[kPerfVmIoSlots]{};
uint32_t g_perf_vm_io_overflow = 0;
PerfVmMmioSlot g_perf_vm_mmio[kPerfVmMmioSlots]{};
uint32_t g_perf_vm_mmio_overflow = 0;
uint32_t g_perf_irq_waits = 0;
uint32_t g_perf_irq_timeouts = 0;
uint32_t g_perf_irq_hits = 0;
uint32_t g_stack_grows = 0;

uint32_t g_service_queue_max = kServiceQueueMin; // set from the memory size

bool ServiceEndpoint::grow_queue() {
    const uint32_t bigger = cap ? cap * 2u : static_cast<uint32_t>(kServiceQueueMin);
    // Output to a terminal is paced by the terminal.
    if (bigger > (terminal ? kServiceQueueMin : g_service_queue_max)) return false;
    const size_t pages = (bigger * sizeof(abi::IpcMsg) + kern::Pmm::kPageSize - 1u) / kern::Pmm::kPageSize;
    const hal::PhysAddr pa = g_pmm.alloc_contiguous(pages);
    if (pa == 0) return false;
    if (pa + pages * kern::Pmm::kPageSize - 1u > ~uintptr_t{0}) {
        g_pmm.free_contiguous(pa, pages);
        return false;
    }
    auto* q = reinterpret_cast<abi::IpcMsg*>(kern::PageHeap::direct_base + static_cast<uintptr_t>(pa));
    for (uint32_t i = head; i != tail; ++i) q[i & (bigger - 1u)] = at(i);
    if (queue_pa != 0) g_pmm.free_contiguous(queue_pa, queue_pages);
    queue = q;
    queue_pa = pa;
    queue_pages = static_cast<uint32_t>(pages);
    cap = bigger;
    return true;
}

bool ServiceEndpoint::room(uint32_t n) { return used() + n <= cap || (grow_queue() && used() + n <= cap); }

void ServiceEndpoint::free_queue() {
    if (queue_pa != 0) g_pmm.free_contiguous(queue_pa, queue_pages);
    queue = nullptr;
    queue_pa = 0;
    queue_pages = cap = head = tail = 0;
}
TaskTable g_tasks;
kern::TaskSet g_timed;       // slots that may have a timeout, an alarm or a sleep
kern::TaskSet g_woken;       // tasks that have finished waiting and not run since: they go first, once
kern::TaskSet g_to_place;    // tasks that became ready: an idle CPU is woken for those nobody has taken when the lock is released
bool g_place_due = false;    // g_to_place has members (kern lock held)
kern::TaskSet g_unreclaimed; // slots of exited processes that still have their memory
kern::TaskSet g_in_state[5]; // slots by TaskState, written by set_state() under the kern lock
volatile uint32_t g_rq_total = 0;    // total waiting runnable tasks across all PerCpu runqueues
volatile uint32_t g_woken_count = 0; // exact count of bits set in g_woken

const kern::TaskSet& tasks_in(TaskState s) { return g_in_state[static_cast<size_t>(s)]; }
WaitList* g_waits = nullptr;
uint32_t g_wait_mask = 0;
kern::Table<PollWait> g_poll_waits;
uint32_t g_poll_waits_free = 0; // entry + 1
kern::Table<EventSet> g_event_sets;
kern::Table<EventWatch> g_event_watches;
uint32_t g_event_watches_free = 0; // entry + 1
const Task& process_of(const Task* t) { return t->is_thread ? g_tasks[t->vm_slot] : *t; }

// at is a time of timer_now(), 0 for none.
void note_task_deadline(Task& t, uint64_t at) {
    if (at != 0) g_timed.set(t.slot);
    note_timer_deadline(at);
}

void join_process(Task& thread, Task& leader) {
    thread.is_thread = true;
    thread.vm_slot = leader.slot;
    thread.pid = leader.pid;
    thread.thread_prev = 0;
    thread.thread_next = leader.thread_first;
    if (leader.thread_first) g_tasks[leader.thread_first - 1u].thread_prev = thread.slot + 1u;
    leader.thread_first = thread.slot + 1u;
    ++leader.threads;
}

void leave_process(Task& thread) {
    Task& leader = g_tasks[thread.vm_slot];
    (thread.thread_prev ? g_tasks[thread.thread_prev - 1u].thread_next : leader.thread_first) = thread.thread_next;
    if (thread.thread_next) g_tasks[thread.thread_next - 1u].thread_prev = thread.thread_prev;
    thread.thread_next = thread.thread_prev = 0;
    __atomic_fetch_add(&leader.cpu_ticks, thread.cpu_ticks, __ATOMIC_RELAXED);
    __atomic_fetch_add(&leader.user_ticks, thread.user_ticks, __ATOMIC_RELAXED);
    __atomic_fetch_add(&leader.kern_ticks, thread.kern_ticks, __ATOMIC_RELAXED);
    __atomic_fetch_add(&leader.guest_ticks, thread.guest_ticks, __ATOMIC_RELAXED);
    --leader.threads;
    thread.is_thread = false;
}

// Frees the runtime-sized argv/env/cwd storage of a task slot.
kern::Table<Namespace> g_namespaces; // the first one holds the global binds
size_t g_bind_limit = 64;            // per namespace, set from the memory size

// Lowest stack VA; the page below it stays unmapped as the guard page.
hal::VirtAddr user_stack_low() {
    return g_boot->user_vbase + g_boot->user_vsize - static_cast<hal::VirtAddr>(user_stack_reserve());
}

// Highest VA that mmap/shm placement may use (exclusive): below the stack guard page.
hal::VirtAddr user_mmap_limit() {
    return user_stack_low() - g_boot->page_size;
}

// ARG_MAX: bytes of argv strings plus environment that a spawn/exec may pass.
// Like Linux, a quarter of the stack reservation, and at most 1/64 of RAM.
size_t arg_max_bytes() {
    size_t budget = user_stack_reserve() / 4u;
    const uint64_t mem = g_pmm.total_usable_bytes() >> 6;
    if (mem < budget) budget = static_cast<size_t>(mem);
    return budget;
}
PerCpu g_boot_per_cpu{};
PerCpu* g_per_cpu = &g_boot_per_cpu; // g_cpu_limit entries once init_per_cpu() ran
uint32_t g_cpu_limit = 1u;
uint32_t g_online_cpu_count = 1u;
kern::CpuSet g_idle_cpus;            // of these, the ones waiting for work
kern::CpuSet g_scratch_cpus;         // set under construction (kern lock held)
kern::CpuSet g_s3_saved_aff;         // saved caller affinity while migrating onto BSP for ACPI S3
size_t g_s3_saved_aff_slot = kNoTask;
volatile uint32_t g_s3_quiesce = 0u;
volatile uint32_t g_s3_parked_aps = 0u;
uint32_t g_s3_count = 0u;
uint32_t g_s4_count = 0u;
bool g_aslr_enabled = true;
bool g_iommu_strict = false;
uint32_t g_tlb_shootdowns = 0u;
kern::Vec<PcSample> g_pc_ring; // reallocated only while sampling is off and no tick uses it
uint32_t g_pc_pos = 0u, g_pc_users = 0u;
bool g_pc_on = false;

// Maps a page whose content is new. No CPU fetches what the frame held before, or what is still in a data cache.
bool map_filled_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    if ((flags & hal::kMapExec) && g_hal->icache_sync) {
        g_hal->icache_sync(pa, g_boot->page_size);
        icache_sync_other_cpus();
    }
    return g_hal->aspace_map_page(aspace, va, pa, flags);
}

// Maps another page in the place of one. No CPU may read the old one any more when another writes to the new.
bool remap_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr new_pa, uint32_t flags) {
    if (!g_hal->aspace_map_page(aspace, va, 0, 0)) return false;
    tlb_shootdown_broadcast(aspace);
    return map_filled_page(aspace, va, new_pa, flags);
}

// The same for the copy of a shared page, which is given back.
bool replace_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr old_pa, hal::PhysAddr new_pa, uint32_t flags) {
    if (!remap_page(aspace, va, new_pa, flags)) return false;
    g_pmm.free_page(old_pa);
    return true;
}
ServiceTable g_services;

// The server of a descriptor, nullptr for other kinds and once the server ended, also when another took its endpoint.
ServiceEndpoint* service_of(const FdEntry& fd) {
    if (fd.kind != FdKind::kService || fd.service_idx >= g_services.size()) return nullptr;
    ServiceEndpoint& svc = g_services[fd.service_idx];
    return svc.active && svc.epoch == fd.epoch ? &svc : nullptr;
}

// Bit n is set while any endpoint i with i % 64 == n has queued messages; RecvAny visits only those.
uint64_t g_ready_services = 0;


// Pipes by number. Their buffers may take an eighth of the RAM; past half of that new ones get a single page.
kern::Table<Pipe> g_pipes;
size_t g_pipe_free_from = 0; // none free below
size_t g_pipe_pages = 0, g_pipe_page_limit = 0;
size_t g_task_count = 0; // slots used so far
bool g_seen_client_task = false;
uint32_t g_next_task_id = 0;
uint32_t g_id_round = 0; // how often the ids have started over
uint32_t* g_id_heads = nullptr; // slot + 1 of the first task by id, chained by Task::id_next
uint32_t g_id_mask = 0;
uint32_t g_context_switches = 0;
uint32_t g_next_req_id = 1;
ReqSender* g_req_senders = nullptr; // power of two entries
uint32_t g_req_sender_mask = 0;
uint32_t g_ipc_replies = 0;

bool copy_from_user(void* dst, hal::VirtAddr src, size_t len) {
    if (g_hal->copy_from_user(dst, src, len)) return true;
    if (len == 0) return false;
    Task* t = current_task();
    if (!t || !fault_user_range(t, src, len, false)) return false;
    return g_hal->copy_from_user(dst, src, len);
}

bool copy_to_user(hal::VirtAddr dst, const void* src, size_t len) {
    if (g_hal->copy_to_user(dst, src, len)) return true;
    if (len == 0) return false;
    Task* t = current_task();
    if (!t || !fault_user_range(t, dst, len, true)) return false;
    return g_hal->copy_to_user(dst, src, len);
}

size_t g_handoff_target = kNoTask;
kern::Vec<LostOpen> g_lost_opens;

kern::Table<VmObject> g_vms;
IdleChoice* g_idle_choices = nullptr;
IdleUse* g_idle_use = nullptr;  // g_idle_limit per CPU
uint32_t g_idle_count = 0, g_idle_limit = 0;
kern::Table<DebugTarget> g_debug_targets;

uint32_t g_service_epoch = 0;
kern::Table<DmaKeep> g_dma_keeps;
kern::Vec<DevMapping> g_dev_maps;
kern::SpinLock g_dev_map_lock; // Taken without g_kern_lock from the lock-free aspace_create paths

kern::SpinLock g_cpu_reg_lock;

kern::Vec<abi::PciIrqRoute> g_pci_routes; // of all buses, from a service that knows the platform

alignas(16) uint8_t g_debug_buf[kern::Pmm::kPageSize];
alignas(16) uint8_t g_fork_page_buf[kern::Pmm::kPageSize];

abi::IoRing* resolve_pinned_ring(Task* t, hal::VirtAddr ring_user_addr) {
    if (t->pinned_ring_ptr != nullptr && t->pinned_ring_va == ring_user_addr) {
        return t->pinned_ring_ptr;
    }
    if (t->pinned_ring_ptr != nullptr || t->pinned_ring_pa != 0) {
        unpin_ring(*t);
    }
    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr page_off = ring_user_addr & static_cast<hal::VirtAddr>(page_sz - 1);
    if ((ring_user_addr & 0x3Fu) != 0 || page_off + sizeof(abi::IoRing) > page_sz) {
        return nullptr;
    }
    const hal::VirtAddr page_va = ring_user_addr & ~static_cast<hal::VirtAddr>(page_sz - 1);
    auto pin = [&](hal::PhysAddr pa) -> abi::IoRing* {
        if (!g_pmm.retain_page(pa)) return nullptr;
        t->pinned_ring_pa = pa;
        t->pinned_ring_va = ring_user_addr;
        auto* ptr = reinterpret_cast<abi::IoRing*>(static_cast<uint8_t*>(kern::PageHeap::ptr(pa)) + page_off);
        __atomic_store_n(&t->pinned_ring_ptr, ptr, __ATOMIC_RELEASE);
        return ptr;
    };
    Task& p = process_of(t);
    for (size_t i = 0; i < p.owned.size(); ++i) {
        if (p.owned[i].pa != 0 &&
            p.owned[i].va == page_va &&
            (p.owned[i].flags & hal::kMapWrite) != 0 &&
            (p.owned[i].flags & (kPageFlagCow | kPageFlagLazy)) == 0) return pin(p.owned[i].pa);
    }
    // Threads have their rings in anonymous memory. A page that others share is not mapped writable.
    const Vma* v = p.vm.find(page_va);
    hal::PhysAddr pa = 0;
    uint32_t flags = 0;
    if (v && v->kind == VmaKind::kAnon && (v->flags & kPageFlagShared) == 0 && g_hal->aspace_query_page) {
        kern::SpinLockGuard mm_guard(p.mm_lock);
        if (g_hal->aspace_query_page(p.aspace, page_va, &pa, &flags) && pa != 0 && (flags & hal::kMapWrite) != 0) {
            return pin(pa);
        }
    }
    return nullptr;
}

// A call that has no effect when it fails for want of memory: it waits while swapping frees pages, as fork does. Not
// at the count limit of pipe pages, which is no lack of memory.
static bool no_mem_waits(const abi::Sqe& sqe) {
    const auto op = static_cast<abi::OpCode>(sqe.opcode);
    return (op == abi::OpCode::kPipe && pipe_room(1)) || (op == abi::OpCode::kSocketPair && pipe_room(2));
}

int32_t dispatch_linked_sqe(Task* t, const abi::Sqe& sqe, bool* should_resched, bool* retry_in_place) {
    *retry_in_place = false;
    const bool linked = (sqe.flags & abi::kSqeFlagLink) != 0;
    const bool use_last_fd = (sqe.flags & abi::kSqeFlagLastFd) != 0;
    const auto op = static_cast<abi::OpCode>(sqe.opcode);

    // Only LastFd needs a different handle. Dispatch ordinary requests
    // directly from the ring snapshot without another 64-byte copy.
    auto dispatch_last_fd = [&]() {
        abi::Sqe resolved = sqe;
        resolved.handle = static_cast<uint32_t>(t->chain_fd_plus1 - 1);
        return dispatch_sqe(t, resolved, should_resched);
    };

    if (t->chain_failed) {
        int32_t res = t->chain_err;
        if (op == abi::OpCode::kClose && use_last_fd && t->chain_fd_plus1 > 0) {
            res = dispatch_last_fd();
            if (res == abi::kErrAgain && *should_resched) {
                *retry_in_place = true;
                return res;
            }
            t->chain_fd_plus1 = 0;
        }
        if (!linked) {
            t->chain_failed = false;
            t->chain_err = 0;
            t->chain_fd_plus1 = 0;
        }
        return res;
    }

    int32_t res = abi::kErrOk;
    if (use_last_fd) {
        if (t->chain_fd_plus1 <= 0) {
            res = abi::kErrBadFd;
        } else {
            res = dispatch_last_fd();
        }
    } else {
        res = dispatch_sqe(t, sqe, should_resched);
    }
    if (swap_repeat_call(t, res)) {
        *should_resched = *retry_in_place = true;
        return abi::kErrAgain;
    }
    // The call is over; others may come between its repetitions.
    if ((t->links.count | t->links.asked) != 0 && res != abi::kErrAgain && takes_path(sqe.opcode)) t->links.release();

    const bool wait_io = (sqe.flags & abi::kSqeFlagWaitReply) &&
                         (op == abi::OpCode::kRead || op == abi::OpCode::kWrite ||
                          op == abi::OpCode::kTtyControl || op == abi::OpCode::kIsatty);
    // kVmRun comes again by itself: after an interrupt of the host, or once its vCPU has an interrupt to take
    if (res == abi::kErrAgain && (op == abi::OpCode::kVm ||
        (*should_resched && (linked || use_last_fd || wait_io || op == abi::OpCode::kPoll || op == abi::OpCode::kEventSet || op == abi::OpCode::kSwap || t->blocked_space_svc1 || t->cpu_probe_restore)))) {
        *retry_in_place = true;
        return res;
    }

    if (op == abi::OpCode::kOpen && linked) {
        if (res >= 0) {
            t->chain_fd_plus1 = res + 1;
        } else {
            t->chain_fd_plus1 = 0;
            t->chain_failed = true;
            t->chain_err = res;
        }
    } else if (res < 0 && linked) {
        t->chain_failed = true;
        t->chain_err = res;
    }
    if (op == abi::OpCode::kClose && use_last_fd) {
        t->chain_fd_plus1 = 0;
    }
    if (!linked) {
        t->chain_failed = false;
        t->chain_err = 0;
        t->chain_fd_plus1 = 0;
    }
    return res;
}

bool starts_ipc_batch(const abi::Sqe& sqe) {
    return static_cast<abi::OpCode>(sqe.opcode) == abi::OpCode::kOpen &&
           (sqe.flags & (abi::kSqeFlagLink | abi::kSqeFlagLastFd)) == abi::kSqeFlagLink;
}

bool starts_open_fd_io_batch(const abi::Sqe& sqe) {
    const auto op = static_cast<abi::OpCode>(sqe.opcode);
    if (op != abi::OpCode::kRead && op != abi::OpCode::kWrite) return false;
    if ((sqe.flags & abi::kSqeFlagShm) == 0 || sqe.len == 0) return false;
    if ((sqe.flags & (abi::kSqeFlagLink | abi::kSqeFlagLastFd | abi::kSqeFlagPassFd | abi::kSqeFlagNonBlock)) != 0) {
        return false;
    }
    if (op == abi::OpCode::kWrite && (sqe.flags & abi::kSqeFlagWaitReply) == 0) return false;
    return true;
}

bool validate_shm_range(uint32_t shm_id, uint64_t offset, uint32_t len, uint64_t* out_cap, bool for_write);

// Enqueues 2..Task::kMaxIpcBatch independent SHM kRead/kWrite SQEs on open service fds
// owned by the same local server in a single sys_ring_enter round-trip (true async multi-in-flight I/O).
bool try_open_fd_io_batch(Task* t, const abi::Sqe* sqes, uint32_t avail,
                          bool* should_resched, bool* retry_in_place) {
    if (avail < 2u || !starts_open_fd_io_batch(sqes[0])) return false;

    const uint32_t limit = (avail < Task::kMaxIpcBatch) ? avail : static_cast<uint32_t>(Task::kMaxIpcBatch);
    uint32_t svc_idxs[Task::kMaxIpcBatch]{};
    uint32_t fids[Task::kMaxIpcBatch]{};
    uint32_t res_flags[Task::kMaxIpcBatch]{};
    uint32_t shms_to_grant[Task::kMaxIpcBatch]{};
    uint32_t shm_cnt = 0;
    uint32_t owner = 0;
    bool owner_set = false;
    bool any_streaming = false;
    uint32_t n = 0;

    for (uint32_t j = 0; j < limit; ++j) {
        const abi::Sqe& sj = sqes[j];
        if (!starts_open_fd_io_batch(sj)) break;
        const auto op = static_cast<abi::OpCode>(sj.opcode);
        if (!process_of(t).fds.open(sj.handle)) break;
        const FdEntry* fd = &process_of(t).fds[sj.handle];
        if (fd->kind != FdKind::kService || named_pipe(*fd)) break;
        if (op == abi::OpCode::kRead && (fd->flags & abi::kOpenRead) == 0) break;
        if (op == abi::OpCode::kWrite && (fd->flags & abi::kOpenWrite) == 0) break;
        ServiceEndpoint* sp = service_of(*fd);
        if (!sp || sp->remote_cpu != 0) break;
        if (!owner_set) {
            owner = sp->owner_task_idx;
            owner_set = true;
        } else if (sp->owner_task_idx != owner) {
            break;
        }
        const uint32_t sid = static_cast<uint32_t>(sj.aux[0]);
        if (!validate_shm_range(sid, sj.offset, sj.len, nullptr, op == abi::OpCode::kRead)) break;

        // Count how many entries in this batch already target fd->service_idx.
        uint32_t need = 1u;
        for (uint32_t k = 0; k < n; ++k) {
            if (svc_idxs[k] == fd->service_idx) ++need;
        }
        if (!sp->room(need)) break;

        svc_idxs[n] = fd->service_idx;
        fids[n] = fd->server_fid;
        res_flags[n] = (op == abi::OpCode::kWrite) ? append_flag(fd->flags) : 0u;
        if (sp->write_mode && op == abi::OpCode::kWrite) res_flags[n] |= abi::kIpcFlagWaitReply;
        any_streaming |= service_is_streaming(*sp);

        bool seen_shm = false;
        for (uint32_t s = 0; s < shm_cnt; ++s) {
            if (shms_to_grant[s] == sid) {
                seen_shm = true;
                break;
            }
        }
        if (!seen_shm) shms_to_grant[shm_cnt++] = sid;
        ++n;
    }
    if (n < 2u) return false;

    for (uint32_t s = 0; s < shm_cnt; ++s) shm_grant(owner, shms_to_grant[s]);

    for (uint32_t j = 0; j < n; ++j) {
        const abi::Sqe& sj = sqes[j];
        ServiceEndpoint& svc = g_services[svc_idxs[j]];
        svc.last_client_slot = process_idx();
        const uint32_t rid = new_req_id();
        abi::IpcMsg& msg = svc.at(svc.tail);
        msg = {};
        msg.req_id = rid;
        stamp_client(msg, t);
        msg.op = sj.opcode;
        msg.len = sj.len;
        msg.shm_id = static_cast<uint32_t>(sj.aux[0]);
        msg.shm_offset = static_cast<uint32_t>(sj.offset);
        msg.file_offset = sj.aux[1];
        msg.fid = fids[j];
        msg.reserved = res_flags[j];
        t->batch_req_ids[j] = rid;
        t->batch_results[j] = 0;
        ++svc.tail;
        trace(TraceEvent::Batch, t->id, rid, svc_idxs[j], msg.op);
        if (sj.opcode == static_cast<uint8_t>(abi::OpCode::kWrite)) ++g_zero_copy_writes;
    }

    // Wake each touched service endpoint once.
    for (uint32_t j = 0; j < n; ++j) {
        bool dup = false;
        for (uint32_t k = 0; k < j; ++k) {
            if (svc_idxs[k] == svc_idxs[j]) {
                dup = true;
                break;
            }
        }
        if (!dup) wake_service_waiters(svc_idxs[j]);
    }

    t->set_state(TaskState::kBlocked);
    t->blocked_svc_idx = -1;
    t->blocked_req_id = 0;
    t->blocked_req_owner = owner;
    t->blocked_needs_reply = false;
    await_reply(*t, !any_streaming);
    t->blocked_xcore = false;
    t->batch_count = static_cast<uint8_t>(n);
    t->batch_done = 0;
    t->batch_ready = false;
    *should_resched = true;
    *retry_in_place = true;
    return true;
}

// Enqueues an entire linked kOpen -> (kRead|kWrite)* -> kClose SQE chain to a
// batch-capable server in one go (standard Plan 9 ops, single client<->server round-trip).
bool try_linked_ipc_batch(Task* t, const abi::Sqe* sqes, uint32_t avail,
                          uint32_t* out_n, int32_t* out_res,
                          bool* should_resched, bool* retry_in_place) {
    *retry_in_place = false;
    if (t->chain_failed || t->pending_ipc_done) return false;
    if (t->batch_ready) {
        const uint8_t n = t->batch_count;
        if (n == 0 || n > avail) {
            t->batch_count = 0;
            t->batch_done = 0;
            t->batch_ready = false;
            return false;
        }
        const bool link = t->batch_results[0] == abi::kErrLink;
        int32_t status = !link ? static_cast<int32_t>(abi::kErrOk) : starts_ipc_batch(sqes[0]) ? follow_link(t, sqes[0]) : static_cast<int32_t>(abi::kErrIo);
        t->batch_count = 0;
        t->batch_done = 0;
        t->batch_ready = false;
        if (t->batch_results[0] == abi::kErrNoBatch) return false;
        if (!link || status != abi::kErrOk) {
            for (uint8_t k = 0; k < n; ++k) out_res[k] = link ? status : t->batch_results[k];
            *out_n = n;
            t->links.release();
            return true;
        }
    }
    if (avail < 2u) return false;
    const abi::Sqe& s0 = sqes[0];
    if (!starts_ipc_batch(s0)) return false;

    uint32_t n = 1;
    const uint32_t limit = (avail < Task::kMaxIpcBatch) ? avail : static_cast<uint32_t>(Task::kMaxIpcBatch);
    while (n < limit) {
        const abi::Sqe& sk = sqes[n];
        if ((sk.flags & abi::kSqeFlagLastFd) == 0) return false;
        const auto opk = static_cast<abi::OpCode>(sk.opcode);
        const bool is_linked = (sk.flags & abi::kSqeFlagLink) != 0;
        if (opk == abi::OpCode::kClose) {
            if (is_linked) return false;
            ++n;
            break;
        }
        if (opk != abi::OpCode::kRead && opk != abi::OpCode::kWrite) return false;
        if (!is_linked) return false;
        ++n;
    }
    if (n < 2u || static_cast<abi::OpCode>(sqes[n - 1u].opcode) != abi::OpCode::kClose) {
        return false;
    }

    kern::String norm_str;
    if (call_path(t, s0.addr, s0.len, norm_str) != abi::kErrOk || !apply_binds(t, norm_str)) return false;
    const char* norm_path = norm_str.c_str();
    const size_t resolved_len = norm_str.size();

    // Match the true longest-prefix service first (respecting kernel mount
    // precedence for /dev, /proc, /boot, /srv), then check if it supports batching.
    const int32_t best_svc = prefix_service(norm_path, resolved_len);
    if (best_svc < 0) return false;
    ServiceEndpoint& svc = g_services[best_svc];
    if (svc.path.size() == 1u && is_kernel_mount_path(norm_path, resolved_len)) return false;
    if (!svc.supports_batch || svc.remote_cpu != 0) return false;
    if (!may_open_service(*t, svc, s0.op_flags)) return false; // the calls fail one by one then
    if (!svc.room(n)) {
        (void)wait_service_space(t, static_cast<uint32_t>(best_svc), abi::OpCode::kOpen, should_resched);
        *retry_in_place = true;
        return true;
    }

    const char* rel = norm_path + svc.path.size();
    size_t rel_len = resolved_len - svc.path.size();
    if (rel_len > 0 && rel[0] == '/') {
        ++rel;
        --rel_len;
    }
    if (rel_len >= sizeof(abi::IpcMsg::data)) return false;

    // Pre-build and validate all N standard IpcMsgs before touching svc.queue.
    abi::IpcMsg msgs[Task::kMaxIpcBatch]{};
    uint32_t shms_to_grant[Task::kMaxIpcBatch]{};
    uint32_t shm_cnt = 0;

    msgs[0].op = static_cast<uint32_t>(abi::OpCode::kOpen);
    msgs[0].len = static_cast<uint32_t>(rel_len);
    msgs[0].file_offset = masked_mode(t, s0.op_flags, abi::OpCode::kOpen);
    msgs[0].reserved = abi::kIpcFlagLink;
    for (size_t k = 0; k < rel_len; ++k) msgs[0].data[k] = rel[k];
    msgs[0].data[rel_len] = '\0';

    for (uint32_t j = 1; j < n; ++j) {
        const abi::Sqe& sj = sqes[j];
        const auto opj = static_cast<abi::OpCode>(sj.opcode);
        if (opj != abi::OpCode::kClose && (s0.op_flags & (opj == abi::OpCode::kRead ? abi::kOpenRead : abi::kOpenWrite)) == 0) return false;
        msgs[j].op = static_cast<uint32_t>(opj);
        msgs[j].reserved = abi::kIpcFlagLastFid | ((j + 1u < n) ? abi::kIpcFlagLink : 0u);
        if (opj == abi::OpCode::kRead) {
            if ((sj.flags & abi::kSqeFlagShm) == 0) return false;
            const uint32_t sid = static_cast<uint32_t>(sj.aux[0]);
            if (!validate_shm_range(sid, sj.offset, sj.len, nullptr, true)) return false;
            msgs[j].len = sj.len;
            msgs[j].shm_id = sid;
            msgs[j].shm_offset = static_cast<uint32_t>(sj.offset);
            msgs[j].file_offset = sj.aux[1];
            shms_to_grant[shm_cnt++] = sid;
        } else if (opj == abi::OpCode::kWrite) {
            msgs[j].reserved |= append_flag(s0.op_flags);
            if ((sj.flags & abi::kSqeFlagShm) != 0) {
                const uint32_t sid = static_cast<uint32_t>(sj.aux[0]);
                if (!validate_shm_range(sid, sj.offset, sj.len)) return false;
                msgs[j].len = sj.len;
                msgs[j].shm_id = sid;
                msgs[j].shm_offset = static_cast<uint32_t>(sj.offset);
                msgs[j].file_offset = sj.aux[1];
                shms_to_grant[shm_cnt++] = sid;
            } else {
                if (sj.len > sizeof(abi::IpcMsg::data)) return false;
                if (sj.len > 0 && !copy_from_user(msgs[j].data, static_cast<hal::VirtAddr>(sj.addr), sj.len)) {
                    return false;
                }
                msgs[j].len = sj.len;
                msgs[j].file_offset = sj.aux[1];
            }
        }
    }

    svc.last_client_slot = process_idx();
    for (uint32_t s = 0; s < shm_cnt; ++s) shm_grant(svc.owner_task_idx, shms_to_grant[s]);

    for (uint32_t j = 0; j < n; ++j) {
        const uint32_t rid = new_req_id();
        msgs[j].req_id = rid;
        stamp_client(msgs[j], t);
        t->batch_req_ids[j] = rid;
        t->batch_results[j] = 0;
        svc.at(svc.tail) = msgs[j];
        ++svc.tail;
        trace(TraceEvent::Batch, t->id, rid, best_svc, msgs[j].op);
    }
    wake_service_waiters(static_cast<uint32_t>(best_svc));

    t->set_state(TaskState::kBlocked);
    t->blocked_svc_idx = -1;
    t->blocked_req_id = 0;
    t->blocked_req_owner = svc.owner_task_idx;
    t->blocked_needs_reply = false;
    await_reply(*t, !service_is_streaming(svc));
    t->blocked_xcore = false;
    t->batch_count = static_cast<uint8_t>(n);
    t->batch_done = 0;
    t->batch_ready = false;
    *should_resched = true;
    *retry_in_place = true;
    return true;
}

// Snapshot unpinned rings (including Core 1's) before dispatch. The local SQ and
// CQ are packed from slot zero, even when the user queues wrap around.
int32_t read_ring_batch(hal::VirtAddr addr, abi::IoRing& ring, uint32_t& pending) {
    if (!copy_from_user(&ring, addr, offsetof(abi::IoRing, reserved))) {
        return abi::kErrPerm;
    }
    if (ring.capacity != abi::kRingCapacity || ring.mask != abi::kRingMask) {
        return abi::kErrInval;
    }

    pending = ring.sq_tail - ring.sq_head;
    if (pending > abi::kRingCapacity) pending = abi::kRingCapacity;
    if (pending == 0) return abi::kErrOk;

    const hal::VirtAddr base = addr + offsetof(abi::IoRing, sq);
    const uint32_t start = ring.sq_head & ring.mask;
    const uint32_t first = pending <= abi::kRingCapacity - start ? pending : abi::kRingCapacity - start;
    if (!copy_from_user(ring.sq, base + start * sizeof(abi::Sqe), first * sizeof(abi::Sqe))) {
        return abi::kErrPerm;
    }
    if (pending > first && !copy_from_user(&ring.sq[first], base, (pending - first) * sizeof(abi::Sqe))) {
        return abi::kErrPerm;
    }
    return abi::kErrOk;
}

// A forked child returns from its parent's call: its copy of the registers still has the call's argument for the result.
void set_child_result(Task& child, uint32_t processed) {
    if (g_hal->ctx_set_retval) g_hal->ctx_set_retval(&child.ctx, static_cast<intptr_t>(processed));
}

bool write_ring_batch(hal::VirtAddr addr, const abi::IoRing& ring, uint32_t processed) {
    bool cq_ok = true;
    if (processed > 0) {
        const hal::VirtAddr base = addr + offsetof(abi::IoRing, cq);
        const uint32_t start = ring.cq_tail & ring.mask;
        const uint32_t first = processed <= abi::kRingCapacity - start ? processed : abi::kRingCapacity - start;
        cq_ok = copy_to_user(base + start * sizeof(abi::Cqe), ring.cq, first * sizeof(abi::Cqe)) &&
                (processed <= first || copy_to_user(base, &ring.cq[first], (processed - first) * sizeof(abi::Cqe)));
    }
    // Publish only kernel-owned indices, after the completions are visible. The calls ran: sq_head passes them also
    // when their completions are lost, as a call made again could write, rename or unlink twice.
    const uint32_t sq_head = ring.sq_head + processed, cq_tail = ring.cq_tail + processed;
    const bool head_ok = copy_to_user(addr + offsetof(abi::IoRing, sq_head), &sq_head, sizeof(sq_head));
    if (!cq_ok) {
        const Task* t = current_task();
        klog_fmt_unlocked_kern("[kern] ring of task #%u: completions of %u calls lost, they are not made again\n",
                               t ? static_cast<unsigned>(t->id) : 0u, static_cast<unsigned>(processed));
        return false;
    }
    return head_ok && copy_to_user(addr + offsetof(abi::IoRing, cq_tail), &cq_tail, sizeof(cq_tail));
}

intptr_t handle_ring_enter(hal::VirtAddr ring_user_addr, RingResched& resched) {
    Task* t = current_task();

    // The completions are written after the calls ran: a ring that cannot take them would have its calls made again.
    // So it is made present and writable first (a page swapped out, copy-on-write or read-only), nothing run before.
    abi::IoRing* k_ring = resolve_pinned_ring(t, ring_user_addr);
    if (!k_ring) {
        t->copy_miss = CopyMiss::kNone;
        if (!fault_user_range(t, ring_user_addr, sizeof(abi::IoRing), true)) {
            int32_t res = abi::kErrPerm;
            if (!swap_repeat_call(t, res)) return res;
            resched = RingResched::kSwitch; // enters again once the page is there
            return 0;
        }
        k_ring = resolve_pinned_ring(t, ring_user_addr);
    }

    // Zero-copy kernel-pinned IoRing fast path: read/write SQEs & CQEs directly in kernel RAM.
    if (k_ring) {
        if (k_ring->capacity != abi::kRingCapacity || k_ring->mask != abi::kRingMask) {
            return abi::kErrInval;
        }
        uint32_t processed = 0;
        bool should_resched = false;
        Task* forked_child = nullptr;
        uint32_t fork_cq_idx = 0;
        uint32_t sq_h = __atomic_load_n(&k_ring->sq_head, __ATOMIC_ACQUIRE);
        const uint32_t sq_tail_snap = __atomic_load_n(&k_ring->sq_tail, __ATOMIC_ACQUIRE);
        const uint32_t cq_head_snap = __atomic_load_n(&k_ring->cq_head, __ATOMIC_ACQUIRE);
        uint32_t cq_t = __atomic_load_n(&k_ring->cq_tail, __ATOMIC_ACQUIRE);
        if (static_cast<uint32_t>(sq_tail_snap - sq_h) > abi::kRingCapacity ||
            static_cast<uint32_t>(cq_t - cq_head_snap) > abi::kRingCapacity) {
            return abi::kErrInval;
        }
        while (sq_h != sq_tail_snap && processed < abi::kRingCapacity && !should_resched &&
               static_cast<uint32_t>(cq_t - cq_head_snap) < abi::kRingCapacity) {
            const uint32_t avail = static_cast<uint32_t>(sq_tail_snap - sq_h);
            abi::Sqe sqe = k_ring->sq[sq_h & abi::kRingMask];
            if (swap_await_operands(t, ring_user_addr, sqe)) {
                should_resched = true;
                break;
            }
            // Skip speculative copies for Reply+Recv and other unlinked SQEs.
            // The batch parser still validates the private snapshot below.
            if (t->batch_ready ||
                (avail >= 2u && (starts_ipc_batch(sqe) || starts_open_fd_io_batch(sqe)))) {
                const uint32_t batch_sq_head = sq_h;
                const uint32_t batch_cq_tail = cq_t;
                abi::Sqe batch_sqes[Task::kMaxIpcBatch]{};
                const uint32_t copy_n = (avail < Task::kMaxIpcBatch) ? avail : static_cast<uint32_t>(Task::kMaxIpcBatch);
                batch_sqes[0] = sqe;
                for (uint32_t b = 1; b < copy_n; ++b) {
                    batch_sqes[b] = k_ring->sq[(batch_sq_head + b) & abi::kRingMask];
                }
                uint32_t bn = 0;
                int32_t bres[Task::kMaxIpcBatch]{};
                bool retry_batch = false;
                const bool handled = try_linked_ipc_batch(t, batch_sqes, copy_n, &bn, bres, &should_resched, &retry_batch) ||
                                     try_open_fd_io_batch(t, batch_sqes, copy_n, &should_resched, &retry_batch);
                if (handled) {
                    if (retry_batch) break;
                    t->cqe_flags = 0;
                    if (t->pinned_ring_ptr != k_ring) {
                        uint32_t cq_tail = batch_cq_tail;
                        for (uint32_t b = 0; b < bn; ++b) {
                            const abi::Cqe cqe{.user_data = batch_sqes[b].user_data, .result = bres[b], .flags = 0};
                            copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq) +
                                                (cq_tail & abi::kRingMask) * sizeof(abi::Cqe), &cqe, sizeof(cqe));
                            ++cq_tail;
                        }
                        const uint32_t new_sq_head = batch_sq_head + bn;
                        copy_to_user(ring_user_addr + offsetof(abi::IoRing, sq_head), &new_sq_head, sizeof(new_sq_head));
                        copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq_tail), &cq_tail, sizeof(cq_tail));
                        processed += bn;
                        break;
                    }
                    for (uint32_t b = 0; b < bn; ++b) {
                        k_ring->cq[cq_t & abi::kRingMask] =
                            abi::Cqe{.user_data = batch_sqes[b].user_data, .result = bres[b], .flags = 0};
                        ++cq_t;
                    }
                    sq_h += bn;
                    k_ring->cq_tail = cq_t;
                    k_ring->sq_head = sq_h;
                    processed += bn;
                    continue;
                }
                if (t->pinned_ring_ptr != k_ring) break;
            }
            ++sq_h;
            k_ring->sq_head = sq_h;
            const uint32_t sq_head_after = sq_h;
            const uint32_t cq_tail_before = cq_t;

            if (static_cast<abi::OpCode>(sqe.opcode) == abi::OpCode::kSigReturn) {
                if (!t->in_signal) {
                    k_ring->cq[cq_t & abi::kRingMask] =
                        abi::Cqe{.user_data = sqe.user_data, .result = abi::kErrInval, .flags = 0};
                    ++cq_t;
                    k_ring->cq_tail = cq_t;
                    ++processed;
                    continue;
                }
                leave_signal(*t);
                deliver_pending_signal(*t);
                return static_cast<intptr_t>(g_hal->ctx_get_retval(&t->ctx));
            }

            if (static_cast<abi::OpCode>(sqe.opcode) == abi::OpCode::kExec) {
                hal::Word exec_arg = 0;
                int32_t eres = handle_exec(t, sqe, &exec_arg);
                if (eres == abi::kErrOk) {
                    return static_cast<intptr_t>(exec_arg);
                }
                if (swap_repeat_call(t, eres) || (eres == abi::kErrNoMem && swap_wait_for_memory(t))) {
                    const uint32_t prev_sq_head = sq_head_after - 1u;
                    copy_to_user(ring_user_addr + offsetof(abi::IoRing, sq_head), &prev_sq_head, sizeof(prev_sq_head));
                    should_resched = true;
                    break;
                }
                t->cqe_flags = 0;
                if (t->pinned_ring_ptr != k_ring) {
                    const abi::Cqe cqe{.user_data = sqe.user_data, .result = eres, .flags = 0};
                    const uint32_t new_cq_tail = cq_tail_before + 1u;
                    copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq) +
                                        (cq_tail_before & abi::kRingMask) * sizeof(abi::Cqe), &cqe, sizeof(cqe));
                    copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq_tail), &new_cq_tail, sizeof(new_cq_tail));
                    ++processed;
                    break;
                }
                k_ring->cq[cq_t & abi::kRingMask] =
                    abi::Cqe{.user_data = sqe.user_data, .result = eres, .flags = 0};
                ++cq_t;
                k_ring->cq_tail = cq_t;
                ++processed;
                continue;
            }

            int32_t res = 0;
            bool retry_in_place = false;
            if (static_cast<abi::OpCode>(sqe.opcode) == abi::OpCode::kFork) {
                res = handle_fork(t, ring_user_addr, &forked_child, sqe.op_flags);
                fork_cq_idx = cq_tail_before & abi::kRingMask;
                if (res == abi::kErrNoMem && swap_wait_for_memory(t)) retry_in_place = should_resched = true;
            } else {
                res = dispatch_linked_sqe(t, sqe, &should_resched, &retry_in_place);
                if (res == abi::kErrNoMem && no_mem_waits(sqe) && swap_wait_for_memory(t)) retry_in_place = should_resched = true;
            }
            const uint32_t cflags = t->cqe_flags;
            t->cqe_flags = 0;
            if (t->pinned_ring_ptr != k_ring) {
                if (retry_in_place) {
                    const uint32_t prev_sq_head = sq_head_after - 1u;
                    copy_to_user(ring_user_addr + offsetof(abi::IoRing, sq_head), &prev_sq_head, sizeof(prev_sq_head));
                    break;
                }
                const abi::Cqe cqe{.user_data = sqe.user_data, .result = res, .flags = cflags};
                const uint32_t new_cq_tail = cq_tail_before + 1u;
                copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq) +
                                    (cq_tail_before & abi::kRingMask) * sizeof(abi::Cqe), &cqe, sizeof(cqe));
                copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq_tail), &new_cq_tail, sizeof(new_cq_tail));
                ++processed;
                if (forked_child != nullptr) {
                    const abi::Cqe child_cqe{.user_data = sqe.user_data, .result = 0, .flags = 0};
                    g_hal->aspace_switch(forked_child->aspace);
                    copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq) +
                                        fork_cq_idx * sizeof(abi::Cqe), &child_cqe, sizeof(child_cqe));
                    copy_to_user(ring_user_addr + offsetof(abi::IoRing, sq_head), &sq_head_after, sizeof(sq_head_after));
                    copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq_tail), &new_cq_tail, sizeof(new_cq_tail));
                    g_hal->aspace_switch(t->aspace);
                    set_child_result(*forked_child, processed);
                }
                break;
            }
            if (retry_in_place) {
                --sq_h;
                k_ring->sq_head = sq_h;
                break;
            }

            k_ring->cq[cq_t & abi::kRingMask] = abi::Cqe{
                .user_data = sqe.user_data,
                .result = res,
                .flags = cflags,
            };
            ++cq_t;
            k_ring->cq_tail = cq_t;
            ++processed;
            if (forked_child != nullptr) {
                abi::IoRing child_ring = *k_ring;
                child_ring.cq[fork_cq_idx].result = 0;
                g_hal->aspace_switch(forked_child->aspace);
                copy_to_user(ring_user_addr, &child_ring, sizeof(child_ring));
                g_hal->aspace_switch(t->aspace);
                set_child_result(*forked_child, processed);
                break;
            }
        }
        if (should_resched) resched = RingResched::kSignalThenSwitch;
        return static_cast<intptr_t>(processed);
    }

    // A ring across two pages: not swapped out until its completions are written
    struct Entered {
        Task* t;
        ~Entered() { t->entered_ring_va = 0; }
    } entered{t};
    t->entered_ring_va = ring_user_addr;
    abi::IoRing ring;
    uint32_t pending = 0;
    const int32_t err = read_ring_batch(ring_user_addr, ring, pending);
    if (err != abi::kErrOk) return err;

    uint32_t processed = 0;
    bool should_resched = false;
    Task* forked_child = nullptr;
    uint32_t fork_local_idx = 0;

    for (uint32_t i = 0; i < pending && !should_resched &&
         static_cast<uint32_t>(ring.cq_tail - ring.cq_head) + processed < abi::kRingCapacity; ++i) {
        abi::Sqe& sqe = ring.sq[i];
        if (swap_await_operands(t, ring_user_addr, sqe)) {
            should_resched = true;
            break;
        }
        if (pending - i >= 2u || t->batch_ready) {
            uint32_t bn = 0;
            int32_t bres[Task::kMaxIpcBatch];
            bool retry_batch = false;
            const bool handled = try_linked_ipc_batch(t, &ring.sq[i], pending - i, &bn, bres, &should_resched, &retry_batch) ||
                                 try_open_fd_io_batch(t, &ring.sq[i], pending - i, &should_resched, &retry_batch);
            if (handled) {
                if (retry_batch) break;
                for (uint32_t b = 0; b < bn; ++b) {
                    ring.cq[processed++] = abi::Cqe{.user_data = ring.sq[i + b].user_data, .result = bres[b], .flags = 0};
                }
                i += bn - 1u;
                continue;
            }
        }

        if (static_cast<abi::OpCode>(sqe.opcode) == abi::OpCode::kSigReturn) {
            if (!t->in_signal) {
                ring.cq[processed++] = abi::Cqe{.user_data = sqe.user_data, .result = abi::kErrInval, .flags = 0};
                continue;
            }
            // It gets no completion, but leaves the queue: the next handler with this ring must not find it.
            const uint32_t sq_head = ring.sq_head + processed + 1u;
            if (!write_ring_batch(ring_user_addr, ring, processed) ||
                !copy_to_user(ring_user_addr + offsetof(abi::IoRing, sq_head), &sq_head, sizeof(sq_head))) return abi::kErrPerm;
            leave_signal(*t);
            deliver_pending_signal(*t);
            return static_cast<intptr_t>(g_hal->ctx_get_retval(&t->ctx));
        }

        if (static_cast<abi::OpCode>(sqe.opcode) == abi::OpCode::kExec) {
            hal::Word exec_arg = 0;
            int32_t eres = handle_exec(t, sqe, &exec_arg);
            if (eres == abi::kErrOk) {
                return static_cast<intptr_t>(exec_arg);
            }
            if (swap_repeat_call(t, eres) || (eres == abi::kErrNoMem && swap_wait_for_memory(t))) {
                should_resched = true;
                break;
            }
            ring.cq[processed++] = abi::Cqe{.user_data = sqe.user_data, .result = eres, .flags = 0};
            continue;
        }

        int32_t res = 0;
        bool retry_in_place = false;
        if (static_cast<abi::OpCode>(sqe.opcode) == abi::OpCode::kFork) {
            res = handle_fork(t, ring_user_addr, &forked_child, sqe.op_flags);
            fork_local_idx = processed;
            if (res == abi::kErrNoMem && swap_wait_for_memory(t)) retry_in_place = should_resched = true;
        } else {
            res = dispatch_linked_sqe(t, sqe, &should_resched, &retry_in_place);
            if (res == abi::kErrNoMem && no_mem_waits(sqe) && swap_wait_for_memory(t)) retry_in_place = should_resched = true;
        }
        if (retry_in_place) break;

        const uint32_t cflags = t->cqe_flags;
        t->cqe_flags = 0;
        ring.cq[processed++] = abi::Cqe{
            .user_data = sqe.user_data,
            .result = res,
            .flags = cflags,
        };
        if (forked_child != nullptr) break;
    }

    if (!write_ring_batch(ring_user_addr, ring, processed)) {
        return abi::kErrPerm;
    }
    if (forked_child != nullptr) {
        ring.cq[fork_local_idx].result = 0;
        g_hal->aspace_switch(forked_child->aspace);
        write_ring_batch(ring_user_addr, ring, processed);
        g_hal->aspace_switch(t->aspace);
        set_child_result(*forked_child, processed);
    }
    if (should_resched) resched = RingResched::kSignalThenSwitch;
    return static_cast<intptr_t>(processed);
}

// Wakes the tasks whose deadline has passed and finds the next one. Lazy waits end only on a CPU with work.
void expire_deadlines(bool busy) {
    const uint64_t now = g_hal->timer_now();
    const auto over = [now](uint64_t at) { return at != 0 && at <= now; };
    uint64_t next_earliest = 0, next_lazy = 0;
    const auto track = [](uint64_t& next, uint64_t at) { if (next == 0 || at < next) next = at; };
    if constexpr (kRtLocalTimer) {
        kern::SpinLockGuard guard(g_clock_lock);
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) store_deadline(g_per_cpu[c].local_deadline, 0);
    }
    const auto track_local = [](const Task& t, uint64_t at) {
        if (const uint32_t home = kRtLocalTimer ? pinned_rt_cpu(t) : kern::CpuSet::kNone; home != kern::CpuSet::kNone) note_local_deadline(g_per_cpu[home], at);
    };
    if (const uint64_t tick = irq_release_held()) track(next_earliest, time_of_tick(tick));
    for (uint32_t i : g_timed) {
        bool woke = false;
        if (g_tasks[i].state == TaskState::kBlocked && (busy || !g_tasks[i].sleep_lazy) &&
            over(g_tasks[i].sleep_until)) {
            g_tasks[i].blocked_irq = -1;
            g_tasks[i].set_state(TaskState::kRunnable);
            woke = true;
        }
        if (g_tasks[i].state == TaskState::kBlocked &&
            over(g_tasks[i].blocked_deadline)) {
            if (swap_deadline_over(g_tasks[i])) {
                woke = true;
            } else if (waits_for_debugged(g_tasks[i])) {
                await_reply(g_tasks[i]);
            } else if (const uint64_t at = working_deadline(g_tasks[i], now)) {
                g_tasks[i].blocked_deadline = at;
            } else if (g_tasks[i].blocked_needs_reply) {
                give_up_open(g_tasks[i]);
                g_tasks[i].blocked_needs_reply = false;
                g_tasks[i].blocked_deadline = 0;
                if (g_tasks[i].blocked_req_id) trace(TraceEvent::Timeout, g_tasks[i].id, g_tasks[i].blocked_req_id);
                g_tasks[i].blocked_req_id = 0;
                g_tasks[i].blocked_req_owner = 0;
                g_tasks[i].blocked_xcore = false;
                g_tasks[i].blocked_space_svc1 = 0;
                g_tasks[i].pending_ipc_done = true;
                g_tasks[i].pending_ipc_status = abi::kErrTimedOut;
                g_tasks[i].set_state(TaskState::kRunnable);
                woke = true;
            } else if (g_tasks[i].batch_count > 0) {
                for (uint8_t k = 0; k < g_tasks[i].batch_count; ++k) {
                    if (g_tasks[i].batch_req_ids[k] != 0) {
                        g_tasks[i].batch_results[k] = abi::kErrTimedOut;
                        trace(TraceEvent::Timeout, g_tasks[i].id, g_tasks[i].batch_req_ids[k]);
                        g_tasks[i].batch_req_ids[k] = 0;
                    }
                }
                g_tasks[i].batch_done = g_tasks[i].batch_count;
                g_tasks[i].batch_ready = true;
                g_tasks[i].blocked_deadline = 0;
                g_tasks[i].blocked_req_owner = 0;
                g_tasks[i].set_state(TaskState::kRunnable);
                woke = true;
            }
        }
        if (woke) kick_idle_cpu_for(i);
        Task& t = g_tasks[i];
        const bool live = t.state == TaskState::kRunnable || t.state == TaskState::kBlocked;
        if (live && over(t.alarm_at)) {
            t.alarm_at = 0;
            deliver_signal(i, abi::kSigAlrm);
            kick_idle_cpu_for(i);
        }
        bool pending = false;
        if (t.state == TaskState::kBlocked && t.sleep_lazy && t.sleep_until != 0) {
            track(next_lazy, t.sleep_until);
            pending = true;
        }
        const uint64_t times[] = {t.sleep_lazy ? 0 : t.sleep_until, t.blocked_deadline, t.alarm_at};
        for (const uint64_t at : times) {
            if (!live || at == 0 || over(at)) continue;
            track(next_earliest, at);
            track_local(t, at);
            pending = true;
        }
        if (!pending) g_timed.clear(i);
    }
    {
        kern::SpinLockGuard guard(g_clock_lock);
        store_deadline(g_next_deadline, next_earliest);
        store_deadline(g_next_lazy, next_lazy);
    }
    const uint32_t cpu = current_cpu();
    if (g_per_cpu[cpu].ticking) arm_timer(cpu, g_per_cpu[cpu].tick_deadline);
}
// Per CPU: a fault report is too large for the trap stack and outlives the lock release while logging.
FaultDetail* g_fault_detail = nullptr;

// Publish the intersection so user tasks can migrate between cores.
#if defined(__aarch64__) || defined(__x86_64__)
uint32_t g_cpu_features = ~0u;

void check_cpu_features() {
    uint32_t features = 0;
#if defined(__aarch64__)
    uint64_t isar0;
    asm volatile("mrs %0, id_aa64isar0_el1" : "=r"(isar0));
    const unsigned aes = (isar0 >> 4) & 15u;
    const unsigned sha2 = (isar0 >> 12) & 15u;
    if (aes) features |= abi::kCpuAes;
    if (aes >= 2) features |= abi::kCpuClmul;
    if ((isar0 >> 8) & 15u) features |= abi::kCpuSha1;
    if (sha2) features |= abi::kCpuSha256;
    if (sha2 >= 2) features |= abi::kCpuSha512;
#elif defined(__x86_64__)
    unsigned a, b, c, d;
    __cpuid(1, a, b, c, d);
    if (c & bit_AES) features |= abi::kCpuAes;
    if (c & bit_PCLMUL) features |= abi::kCpuClmul;
    if (__get_cpuid_max(0, nullptr) >= 7) {
        __cpuid_count(7, 0, a, b, c, d);
        if (b & bit_SHA) features |= abi::kCpuSha1 | abi::kCpuSha256;
    }
#endif
    __atomic_fetch_and(&g_cpu_features, features, __ATOMIC_RELAXED);
}
#endif

void secondary_kernel_main(hal::CpuId cpu_id) {
    if (cpu_id >= g_cpu_limit) g_hal->cpu_idle();
    g_per_cpu[cpu_id].current_idx = kNoTask;
#if defined(__aarch64__) || defined(__x86_64__)
    check_cpu_features();
#endif
    if (g_hal->cpu_topology) g_hal->cpu_topology(&g_per_cpu[cpu_id].topo);
    __atomic_store_n(&g_per_cpu[cpu_id].idle, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_per_cpu[cpu_id].online, 1u, __ATOMIC_RELEASE);
    while (__atomic_load_n(&g_smp_sched_ready, __ATOMIC_ACQUIRE) == 0u) {
        g_hal->wait_for_interrupt();
    }
    __atomic_store_n(&g_per_cpu[cpu_id].idle, 0u, __ATOMIC_RELEASE);
    kern_lock_acquire();
    if (!g_online_cpus.test(cpu_id)) {
        __atomic_store_n(&g_per_cpu[cpu_id].online, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_per_cpu[cpu_id].idle, 1u, __ATOMIC_RELEASE);
        kern_lock_release();
        for (;;) g_hal->halt();
    }
    start_ticks(cpu_id);
    schedule_next();
    kern_lock_release();
    g_hal->task_run_current();
}

// Sizes everything the kernel keeps per CPU; without memory for all CPUs only the boot CPU is used.
void init_per_cpu(uint32_t cpus) {
    const size_t words = kern::CpuSet::words_for(cpus);
    constexpr size_t kSets = 4u;
    auto* bits = boot_array<kern::CpuSet::Word>(words * kSets);
    auto* per_cpu = boot_array<PerCpu>(cpus);
    if (g_hal->idle_state) {
        constexpr uint32_t kIdleStates = 16;
        g_idle_choices = boot_array<IdleChoice>(kIdleStates);
        g_idle_use = boot_array<IdleUse>(static_cast<size_t>(cpus) * kIdleStates);
        if (g_idle_choices && g_idle_use) g_idle_limit = kIdleStates;
        update_idle_states();
    }
    g_fault_detail = boot_array<FaultDetail>(cpus);
    if (!bits || !per_cpu || !g_fault_detail) {
        if (cpus <= 1u) {
            kwrite("[kern] not enough memory for the per-CPU data\n");
            g_hal->halt();
        }
        kwrite("[smp] not enough memory for all CPUs, using one\n");
        init_per_cpu(1u);
        return;
    }
    g_online_cpus.attach(bits, words);
    g_idle_cpus.attach(bits + words, words);
    g_scratch_cpus.attach(bits + 2u * words, words);
    g_s3_saved_aff.attach(bits + 3u * words, words);
    for (uint32_t c = 0; c < cpus; ++c) {
        per_cpu[c].current_idx = kNoTask;
        per_cpu[c].smt_next = c;
    }
    per_cpu[0].online = 1u;
    g_per_cpu = per_cpu;
    g_cpu_limit = cpus;
    g_online_cpus.set(0);
}

bool TaskTable::init(size_t limit, uint32_t cpus) {
    const size_t words = kern::TaskSet::words_for(static_cast<uint32_t>(limit));
    constexpr size_t kStates = sizeof(g_in_state) / sizeof(g_in_state[0]);
    auto* bits = boot_array<kern::TaskSet::Word>(words * (kStates + 4u));
    chunks_ = boot_array<Task*>((limit + kChunk - 1u) / kChunk);
    if (!bits || !chunks_) return false;
    for (size_t i = 0; i < kStates; ++i) g_in_state[i].attach(bits + i * words, static_cast<uint32_t>(limit));
    g_timed.attach(bits + kStates * words, static_cast<uint32_t>(limit));
    g_unreclaimed.attach(bits + (kStates + 1u) * words, static_cast<uint32_t>(limit));
    g_woken.attach(bits + (kStates + 2u) * words, static_cast<uint32_t>(limit));
    g_to_place.attach(bits + (kStates + 3u) * words, static_cast<uint32_t>(limit));
    limit_ = limit;
    cpu_words_ = kern::CpuSet::words_for(cpus);
    return true;
}

bool TaskTable::grow() {
    if (count_ >= limit_) return false;
    // Zeroed memory is a valid unused Task.
    auto* mem = boot_array<uint8_t>(kChunk * (sizeof(Task) + 2u * cpu_words_ * sizeof(kern::CpuSet::Word)));
    if (!mem) return false;
    auto* chunk = reinterpret_cast<Task*>(mem);
    auto* words = reinterpret_cast<kern::CpuSet::Word*>(mem + kChunk * sizeof(Task));
    chunks_[count_ / kChunk] = chunk;
    for (size_t i = 0; i < kChunk && count_ < limit_; ++i, ++count_) {
        chunk[i].slot = static_cast<uint32_t>(count_);
        chunk[i].rt_prio = 0;
        chunk[i].rt_cpu1 = 0;
        chunk[i].cpus.attach(words + (2u * i) * cpu_words_, cpu_words_);
        chunk[i].cpu_probe_saved_cpus.attach(words + (2u * i + 1u) * cpu_words_, cpu_words_);
        g_in_state[static_cast<size_t>(TaskState::kUnused)].set(chunk[i].slot);
    }
    return true;
}

// One task per 128 KiB of RAM, so tasks run out of memory before the table is full on ordinary loads.
// 1/8192 of the memory and a page per CPU, at most 16 MiB; never the first buffer, as that keeps the start of the log.
void grow_klog(uint64_t ram, uint32_t cpus) {
    uint64_t want = (ram >> 13) + static_cast<uint64_t>(cpus) * 4096u;
    if (want > (16u << 20)) want = 16u << 20;
    size_t cap = g_klog_cap;
    while (cap * 2u <= want) cap *= 2u;
    auto* mem = boot_array<char>(cap);
    if (!mem) return;
    kern::SpinLockGuard guard(g_klog_lock);
    const uint64_t first = klog_first();
    for (uint64_t seq = first; seq < g_klog_seq; ++seq)
        mem[static_cast<size_t>(seq) & (cap - 1u)] = g_klog[static_cast<size_t>(seq) & (g_klog_cap - 1u)];
    g_klog = mem;
    g_klog_cap = cap;
    g_klog_base = first;
    if (g_klog_seq <= sizeof(g_klog_boot)) g_klog_kept = sizeof(g_klog_boot);
}

void init_limits(uint32_t cpus) {
    const uint64_t ram = g_pmm.total_usable_bytes();
    // All descriptors of one task stay within a thousandth of the RAM.
    const uint64_t fds = ram >> 14;
    g_fd_limit = fds < 64u ? 64u : fds > 0x40000000u ? 0x40000000u : static_cast<size_t>(fds);
    g_pipe_page_limit = static_cast<size_t>(ram / (8u * kern::Pmm::kPageSize));
    size_t limit = static_cast<size_t>(ram >> 17);
    if (limit < 64u) limit = 64u;
    if (limit > kTaskIdMax / 4u) limit = kTaskIdMax / 4u; // leaves time before an id is used again
    size_t senders = 256, heads = 64;
    while (senders < limit * 4u && senders < (1u << 20)) senders *= 2u; // more requests in flight fall back to a scan
    while (heads < limit) heads *= 2u;
    while (g_service_queue_max < 4096u && g_service_queue_max < (ram >> 20)) g_service_queue_max *= 2u;
    grow_klog(ram, cpus);
    g_bind_limit = ram >> 20 < 64u ? 64u : ram >> 20 > 65536u ? 65536u : static_cast<size_t>(ram >> 20);
    g_id_heads = boot_array<uint32_t>(heads);
    g_id_mask = static_cast<uint32_t>(heads - 1u);
    g_req_senders = boot_array<ReqSender>(senders);
    g_req_sender_mask = static_cast<uint32_t>(senders - 1u);
    g_waits = boot_array<WaitList>(heads);
    g_wait_mask = g_id_mask;
    if (!g_req_senders || !g_id_heads || !g_waits || !g_tasks.init(limit, cpus)) {
        kwrite("[kern] not enough memory for the task table\n");
        g_hal->halt();
    }
    kwrite("[kern] tasks: limit=%zu\n", limit);
}

// Links the online threads of each core into a ring.
void link_smt_siblings() {
    for (uint32_t c = 0; c < g_boot->cpu_count; ++c) g_per_cpu[c].smt_next = c;
    uint32_t cores = 0;
    g_online_cpus.for_each([&](uint32_t c) {
        const hal::CpuTopology& t = g_per_cpu[c].topo;
        for (uint32_t d = g_online_cpus.next(0); d < c; d = g_online_cpus.next(d + 1u)) {
            const hal::CpuTopology& o = g_per_cpu[d].topo;
            if (!t.valid || !o.valid || t.package != o.package || t.die != o.die || t.node != o.node || t.core != o.core) continue;
            g_per_cpu[c].smt_next = g_per_cpu[d].smt_next;
            g_per_cpu[d].smt_next = c;
            return;
        }
        ++cores;
    });
    if (cores == g_online_cpu_count) return;
    kwrite("[smp] smt: cores=%u threads=%u\n", cores, g_online_cpu_count);
}

// Starts the CPUs one after another; each must answer an IPI before the scheduler may use it.
// A CPU that did not come up may still run the start code: then its memory stays taken.
void release_held_ram(const hal::BootInfo& boot, const kern::Vec<uint8_t>& held) {
    uint64_t bytes = 0;
    for (size_t i = 0; i < held.size(); ++i) if (held[i]) bytes += boot.held_ram[i].size;
    if (bytes == 0) return;
    if (g_online_cpu_count != g_cpu_limit) {
        kwrite("[kern] memory: %llu KiB of the CPU start code stay taken, %u of %u CPUs run\n",
               static_cast<unsigned long long>(bytes >> 10), g_online_cpu_count, g_cpu_limit);
        return;
    }
    for (size_t i = 0; i < held.size(); ++i)
        if (held[i]) g_pmm.free_contiguous(boot.held_ram[i].base, boot.held_ram[i].size / kern::Pmm::kPageSize);
    kwrite("[kern] memory: +%llu KiB after the CPUs started, %zu pages free\n", static_cast<unsigned long long>(bytes >> 10),
           g_pmm.free_pages());
}

void start_secondary_cpus(const hal::HalOps& ops, const hal::BootInfo& boot) {
    bool ipi_all_ok = true;
    uint32_t failed = 0;
    auto wait_for = [](const volatile uint32_t& v, uint32_t old) {
        for (uint32_t sp = 0; sp < 50000000u; ++sp) {
            if (__atomic_load_n(&v, __ATOMIC_ACQUIRE) != old) return true;
            kern::cpu_relax();
        }
        return false;
    };
    auto report_failure = [](uint32_t c, const char* why) {
        kwrite("[smp] cpu%u: %s\n", c, why);
    };
    for (uint32_t c = 0; c < g_cpu_limit; ++c) {
        if (c == boot.boot_cpu_id) continue;
        const char* why = ops.cpu_start(c, secondary_kernel_main);
        if (!why && !wait_for(g_per_cpu[c].online, 0u)) why = "started but never reached the kernel";
        if (why) {
            ++failed;
            report_failure(c, why);
            continue;
        }
        if (ops.ipi_send) {
            const uint32_t pseq = __atomic_load_n(&g_per_cpu[c].reply_seq, __ATOMIC_ACQUIRE);
            const uint32_t ping_val = 0x2000u + c;
            g_per_cpu[c].to_cpu.push(InterCoreMsg{
                .kind = 1,
                .from_cpu = boot.boot_cpu_id,
                .payload = ping_val,
                .reserved = 0,
            });
            ops.ipi_send(c);
            if (!wait_for(g_per_cpu[c].reply_seq, pseq) || g_per_cpu[c].reply_val != ping_val + 1u) {
                ipi_all_ok = false;
                ++failed;
                report_failure(c, "does not answer IPIs");
                continue;
            }
        }
        g_online_cpus.set(c);
        if (g_online_cpu_count++ == 1u) {
            g_sec_cpu_id = c;
            abi::atomic_store_rel(&g_core1_online, 1u);
        }
    }
    char mask_buf[64];
    size_t mask_len = 0;
    cpuset_hex(g_online_cpus, [&](char ch) { if (mask_len + 1 < sizeof(mask_buf)) mask_buf[mask_len++] = ch; });
    mask_buf[mask_len] = '\0';
    if (failed != 0) {
        kwrite("[smp] online_cpus=%u mask=%s failed=%u %s\n", g_online_cpu_count, mask_buf, failed,
               ipi_all_ok ? "ipi_all=OK (symmetric SMP scheduler)" : "ipi_all=FAIL");
    } else {
        kwrite("[smp] online_cpus=%u mask=%s %s\n", g_online_cpu_count, mask_buf,
               ipi_all_ok ? "ipi_all=OK (symmetric SMP scheduler)" : "ipi_all=FAIL");
    }
    link_smt_siblings();
}

// True when no function wants an interrupt whose driver listens to this line. One without a driver is switched off.
bool irq_without_source(uint32_t irq, bool& unknown) {
    unknown = false;
    bool asserted = false;
    for (PciDevice& d : g_pci_devs) {
        if (d.msi_enabled != 0 || (d.irq != irq && d.intx_irq != irq)) continue;
        // A pre-2.3 function cannot report INTx, but a later function on
        // the same line may be asserting it without a driver.
        if (!d.intx_status) {
            unknown = true;
            continue;
        }
        const uint32_t cs = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand);
        if ((cs & abi::kPciCmdIntxOff) != 0 || (cs >> 16 & abi::kPciStsInterrupt) == 0) continue;
        if (!pci_irq_claimed(d)) {
            const uint32_t cmd = (cs & 0xFFFFu) | abi::kPciCmdIntxOff;
            g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, cmd);
            d.cmd = static_cast<uint16_t>(cmd);
            kwrite("[kern] irq %u: switched off in %02x:%02x.%u, which has no driver for it\n", irq, d.bus, d.slot, d.func);
        } else if (d.irq != irq) {
            continue; // the driver has kept the line it got at the start
        }
        asserted = true;
    }
    if (asserted) { unknown = false; return false; }
    // Other sources than PCI functions cannot tell either.
    for (const IrqClaim& c : g_irq_lines[irq].claims) {
        bool pci = false;
        for (const PciDevice& d : g_pci_devs) pci |= d.msi_enabled == 0 && (d.irq == irq || d.intx_irq == irq) && pci_driven_by(d, c.slot);
        if (!pci) { unknown = false; return false; }
    }
    return !unknown;
}

const hal::KernelCallbacks g_callbacks{
    .on_timer_tick = on_timer_tick,
    .on_syscall = on_syscall,
    .on_user_fault = on_user_fault,
    .on_debug_trap = on_debug_trap,
    .on_ipi = on_ipi,
    .on_irq = on_irq,
    .alloc_pt_page = pmm_alloc_pt_page,
    .free_pt_page = pmm_free_pt_page,
    .alloc_pt_block = [](size_t pages) { return g_pmm.alloc_aligned(pages, kern::PageUse::kPageTable); },
    .free_pt_block = [](hal::PhysAddr pa, size_t pages) { g_pmm.free_contiguous(pa, pages); },
    .tlb_shootdown_all = tlb_shootdown_all,
};

// A kernel device mapping made after the first address space exists reaches the device from that one too. With a large
// framebuffer the mappings take more than the 8 MiB the i386 HAL sets up at boot, and the last one is checked.
void check_runtime_mmio(hal::AspaceId as) {
    if (!g_hal->unmap_mmio || as == hal::kInvalidAspace) return;
    constexpr size_t kChunk = 1u << 20, kChunks = 9;
    for (const PciDevice& d : g_pci_devs) {
        if (d.cls != abi::kPciClassDisplay) continue;
        for (const auto& b : d.bars) {
            if (!(b.flags & abi::kPciBarPrefetch) || (b.flags & abi::kPciBarIo) || !b.addr || b.size < 4096u) continue;
            const size_t n = b.size >= kChunk * kChunks ? kChunks : 1, len = n > 1 ? kChunk : 4096u;
            volatile uint32_t* map[kChunks]{};
            bool all = true;
            for (size_t i = 0; i < n; ++i)
                all &= (map[i] = static_cast<volatile uint32_t*>(g_hal->map_mmio(g_boot->pci_mem_phys + b.addr + i * len, len))) != nullptr;
            uint32_t want = 0, seen = ~0u;
            if (all) {
                volatile uint32_t* p = map[n - 1];
                const uint32_t old = p[0];
                p[0] = want = old ^ 0x5a3c96e1u;
                g_hal->aspace_switch(as);
                seen = p[0];
                g_hal->aspace_switch(0);
                p[0] = old;
            }
            for (size_t i = 0; i < n; ++i)
                if (map[i]) g_hal->unmap_mmio(const_cast<uint32_t*>(map[i]), len);
            kwrite("[kern] runtime mmio: %02x:%02x.%u framebuffer seen from the first address space %s (%u KiB mapped)\n", d.bus,
                   d.slot, d.func, seen == want ? "ok" : "FAILED", static_cast<unsigned>(n * len / 1024u));
            return;
        }
    }
}

const hal::BootModule* find_module(const hal::BootInfo& boot, const char* name) {
    for (uint32_t i = 0; i < boot.module_count; ++i) {
        size_t len = 0;
        while (boot.modules[i].name[len] != '\0') ++len;
        if (str_eq(boot.modules[i].name, len, name)) {
            return &boot.modules[i];
        }
    }
    return nullptr;
}

[[gnu::noinline]] bool spawn_elf_task(const hal::BootInfo& boot, uint32_t id, const char* mod_name,
                    uint32_t caps, bool is_server, hal::Word entry_arg,
                    const Task* parent, const StrBlock* args) {
    const hal::BootModule* mod = find_module(boot, mod_name);
    if (!mod) {
        return false;
    }
    const bool release_lock = (__atomic_load_n(&g_smp_sched_ready, __ATOMIC_ACQUIRE) != 0u);
    const hal::VirtAddr pie_bias = aslr_pie_bias(boot, id);

    if (release_lock) kern_lock_release();
    const hal::AspaceId aspace = g_hal->aspace_create();
    if (aspace != hal::kInvalidAspace) dev_maps_forget(aspace);
    if (aspace == hal::kInvalidAspace) {
        if (release_lock) kern_lock_acquire();
        return false;
    }
    kern::ElfLoadResult loaded{};
    abi::DynStartInfo dyn_info{};
    bool has_dyn = false;
    if (!load_elf_with_interp(boot, aspace, mod->data, mod->size, pie_bias, &loaded, &dyn_info, &has_dyn) ||
        !map_vdso_page(aspace)) {
        loaded.pages.free_all_and_clear(g_pmm);
        g_hal->aspace_destroy(aspace);
        if (release_lock) kern_lock_acquire();
        klog_fmt_unlocked_kern("[kern] spawn of %s failed: ELF image not loadable\n", mod_name);
        return false;
    }
    if (release_lock) kern_lock_acquire();

    const StrBlock empty_args{"", 0, false};
    const StrBlock& args_blk = args ? *args : empty_args;
    const StrBlock envp{parent ? process_of(parent).env.data() : "", parent ? process_of(parent).env.size() : 0u, true};
    hal::VirtAddr init_sp = 0, stack_lazy_end = 0, dyn_info_va = 0;
    const hal::Word raw_arg0 = (entry_arg != 0) ? entry_arg : static_cast<hal::Word>(id);
    if (has_dyn) dyn_info.task_id = static_cast<uint64_t>(raw_arg0);
    if (build_user_stack(aspace, loaded.pages, args_blk, mod_name, envp, &init_sp, &stack_lazy_end,
                         has_dyn ? &dyn_info : nullptr, &dyn_info_va) != abi::kErrOk) {
        g_hal->aspace_destroy(aspace);
        loaded.pages.free_all_and_clear(g_pmm);
        return false;
    }

    const size_t slot = free_task_slot();
    if (slot == kNoTask) {
        g_hal->aspace_destroy(aspace);
        loaded.pages.free_all_and_clear(g_pmm);
        return false;
    }

    if (id >= g_next_task_id) g_next_task_id = id + 1;
    Task& t = g_tasks[slot];
    t.set_state(TaskState::kTransition); // Reserved until fully initialized
    t.aspace = aspace;
    set_task_id(t, id);
    t.parent_tid = parent ? parent->pid : 0;
    t.session = parent ? process_of(parent).session : 0;
    t.caps = caps;
    t.uid = parent ? parent->uid : 0;
    t.gid = parent ? parent->gid : 0;
    t.exit_code = 0;
    t.event_sets_owned = 0;
    t.stopped = 0;
    t.blocked_svc_idx = -1;
    t.blocked_req_id = 0;
    t.blocked_wait_tid = -1;
    t.blocked_irq = -1;
    t.blocked_needs_reply = false;
    t.blocked_deadline = 0;
    t.pending_ipc_done = false;
    t.pending_ipc_status = 0;
    t.pending_ipc_svc = 0;
    if (!init_task_vm(t, loaded.bss_start, loaded.bss_end, loaded.max_vaddr, stack_lazy_end)) {
        t.vm.release();
        g_hal->aspace_destroy(aspace);
        loaded.pages.free_all_and_clear(g_pmm);
        t.aspace = hal::kInvalidAspace;
        t.set_state(TaskState::kUnused);
        return false;
    }
    t.is_server = is_server;
    t.no_swap = is_server;
    t.working_at = 0;
    if (!is_server) g_seen_client_task = true;
    t.owned.transfer_from(g_pmm, loaded.pages);
    t.code_lo = loaded.code_lo, t.code_hi = loaded.code_hi;
    t.pinned_ring_va = 0;
    t.pinned_ring_ptr = nullptr;
    t.pinned_ring_pa = 0;
    t.ring_pin_busy = 0;
    size_t ni = 0;
    while (ni + 1 < sizeof(t.name) && mod_name[ni] != '\0') {
        t.name[ni] = mod_name[ni];
        ++ni;
    }
    t.name[ni] = '\0';
    t.reserve_stdio = false;
    release_task_strings(t);
    bool str_ok = pack_args(t.args, args_blk);
    str_ok = str_ok && inherit_settings(t, parent);
    if (!str_ok) {
        release_task_strings(t);
        t.vm.release();
        t.owned.free_all_and_clear(g_pmm);
        g_hal->aspace_destroy(aspace);
        t.aspace = hal::kInvalidAspace;
        t.set_state(TaskState::kUnused);
        return false;
    }
    t.blocked_req_owner = 0;
    t.cpu_ticks = 0;
    t.user_ticks = 0;
    t.kern_ticks = 0;
    t.guest_ticks = 0;
    t.child_cpu_ticks = 0;
    t.syscalls = 0;
    t.switches = 0;
    t.nice = parent ? parent->nice : 0;
    t.rt_prio = 0;
    t.rt_cpu1 = 0;
    t.time_slice = slice_for(t);
    inherit_affinity(t, parent);
    t.running_on_cpu = -1;
    t.iommu_dom = -1;
    t.mm_lock.reset();
    t.last_cpu = current_cpu();
    t.sleep_until = 0;
    t.alarm_at = 0;
    t.poll_until = 0;
    t.poll_interrupted = false;
    for (size_t s = 0; s < 32; ++s) t.sig_handlers[s] = 0;
    t.sig_stack_top = 0;
    t.pending_sig_mask = 0;
    t.in_signal = false;
    t.blocked_futex_va = 0;
    t.is_thread = false;
    t.blocked_pipe_idx = -1;
    t.blocked_space_svc1 = 0;
    t.blocked_pipe_dir = 0;
    t.pending_path_shm = 0;
    t.fds.release();
    share_ns(t, parent);

    // Switch to the new aspace briefly so arch init can push initial stack args if needed (e.g. i386 cdecl).
    g_hal->aspace_switch(aspace);
    const hal::Word arg0 = has_dyn ? static_cast<hal::Word>(dyn_info_va) : raw_arg0;
    g_hal->task_init_context(&t.ctx, loaded.entry, init_sp, arg0);
    klog_fmt_unlocked_kern("[kern] spawned task #%u (%s) aspace=%u entry=0x%llx\n",
                           static_cast<unsigned>(id), mod_name, static_cast<unsigned>(aspace),
                           static_cast<unsigned long long>(loaded.entry));
    t.set_state(TaskState::kRunnable);
    return true;
}


} // namespace kern_int

using namespace kern_int;

extern "C" [[noreturn]] void kern_main(const hal::HalOps& ops,
                                          const hal::BootInfo& boot) {
    g_hal = &ops;
    g_boot = &boot;
    g_aslr_enabled = !cmdline_word(boot.cmdline, "noaslr") && !cmdline_word(boot.cmdline, "aslr=0");
    g_iommu_strict = cmdline_word(boot.cmdline, "iommu=strict");
    g_tick_interval = boot.timer_freq_hz / 100u;
    g_brief_idle = boot.timer_freq_hz / 5000u;
    g_hold_time = boot.timer_freq_hz / 4000u;
    g_clock_start = ops.timer_now();
    g_clock_due = g_clock_start + g_tick_interval;
    g_rtc_offset = rtc_offset(boot.cmdline);
    read_machine_clock();

    kwrite("[kern] krnl booting on %s (%u-bit) / %s " KRNL_VERSION KRNL_CONFIG " (" KRNL_GIT_REV ", " __DATE__ " " __TIME__ ")\n",
           boot.arch_name, boot.word_bits, boot.platform_name);
    if (ops.boot_report) ops.boot_report(kwrite_buf);
    g_boot_epoch = realtime().sec;

    g_pmm.init(boot.mem_regions, boot.mem_region_count, boot.phys_map_base, boot.cpu_count,
               boot.dma_limit > boot.isa_dma_end ? boot.dma_limit : boot.isa_dma_end, boot.high_mem);
    kern::String::set_allocator(&g_pmm, boot.phys_map_base);
    kern::PageHeap::direct_base = boot.phys_map_base;
    kern::PageHeap::high_base = boot.high_mem_base;
    kern::PageHeap::high_mem = boot.high_mem;
    g_pmm.set_cpu_id_fn(ops.cpu_id);
    kern::PageHeap::pmm = &g_pmm;
    kern::Vec<uint8_t> held; // which held_ram regions are claimed until the CPUs run
    for (uint32_t i = 0; i < boot.held_ram_count; ++i)
        if (!held.push_back(g_pmm.claim(boot.held_ram[i].base, boot.held_ram[i].size / kern::Pmm::kPageSize) ? 1u : 0u)) break;
    init_per_cpu(boot.cpu_count);
    init_limits(g_cpu_limit);
    enumerate_pci_bus();
    enumerate_device_tree();
    g_isa_dev_count = kern::isa::enumerate_isa_bus(g_isa_devs, kern::isa::kMaxIsaDevices, &g_isapnp_rd_port);
    if (g_dt_node_count > 0) {
        kwrite("[kern] fdt: nodes=%u devs=%zu\n", g_dt_node_count, g_dt_bus_devs.size());
    }
    if (boot.fb_phys != 0) {
        kwrite("[kern] boot-fb: pa=0x%llx %ux%ux%u\n", static_cast<unsigned long long>(boot.fb_phys),
               boot.fb_width, boot.fb_height, boot.fb_bpp);
    }
    if (g_isa_dev_count > 0) {
        if (g_isapnp_rd_port != 0) {
            kwrite("[kern] isa: devices=%zu isapnp_rd=0x%x\n", g_isa_dev_count, static_cast<unsigned>(g_isapnp_rd_port));
        } else {
            kwrite("[kern] isa: devices=%zu\n", g_isa_dev_count);
        }
    }
    if (boot.blk_irq || boot.net_irq) {
        kwrite("[kern] pmm: regions=%u usable_kib=%llu free_pages=%zu cpus=%u blk_irq=%u net_irq=%u\n",
               boot.mem_region_count, static_cast<unsigned long long>(g_pmm.total_usable_bytes() >> 10),
               g_pmm.free_pages(), boot.cpu_count, boot.blk_irq, boot.net_irq);
    } else {
        kwrite("[kern] pmm: regions=%u usable_kib=%llu free_pages=%zu cpus=%u\n",
               boot.mem_region_count, static_cast<unsigned long long>(g_pmm.total_usable_bytes() >> 10),
               g_pmm.free_pages(), boot.cpu_count);
    }

    init_vdso_clock(boot);
    ops.register_callbacks(&g_callbacks);
    if (ops.cpu_topology) ops.cpu_topology(&g_per_cpu[boot.boot_cpu_id].topo);

    if (boot.cpu_count > 1 && ops.cpu_start) {
        start_secondary_cpus(ops, boot);
        // More devices than the boot CPU has vectors.
        for (PciDevice& d : g_pci_devs) if (!d.msi_enabled) (void)pci_configure_msi(d);
    }
    if (ops.cpus_started) ops.cpus_started();
#ifdef KRNL_SELFTEST
    if (cmdline_word(boot.cmdline, "nxtest")) nx_selftest(boot, held);
#endif
    release_held_ram(boot, held);
#ifdef KRNL_SELFTEST
    if (cmdline_word(boot.cmdline, "tlbtest")) tlb_selftest();
#endif
#if defined(__aarch64__) || defined(__x86_64__)
    check_cpu_features();
    const uint32_t features = __atomic_load_n(&g_cpu_features, __ATOMIC_ACQUIRE);
#else
    const uint32_t features = boot.cpu_features;
#endif
    // Leave the feature word zero if a late secondary could still join.
    if (g_vdso_pa && g_online_cpu_count == g_cpu_limit) {
        ops.phys_write(g_vdso_pa + abi::kVdsoCpuFeaturesOffset, &features, sizeof(features));
    }
    log_clock_source();

    // Minimal microkernel boot: spawn ONLY the user-space init supervisor (#0).
    // init delegates least-privilege capabilities to servers & clients and serves /proc/svc.
    const uint32_t init_caps = kCapConsole | kCapServer | kCapBlk | kCapNet |
                               kCapSpawn | kCapBind | kCapSuper | abi::kCapHwmon | abi::kCapHwCtl;
    spawn_elf_task(boot, 0, "init", init_caps, true);
    check_runtime_mmio(g_tasks[0].aspace);

    g_per_cpu[boot.boot_cpu_id].current_idx = 0;
    g_tasks[0].running_on_cpu = static_cast<int32_t>(boot.boot_cpu_id);
    g_tasks[0].last_cpu = boot.boot_cpu_id;
    g_tasks[0].dequeue_ready();
    ops.task_set_current(&g_tasks[0].ctx, g_tasks[0].aspace);

    // Release secondary CPUs into the unified symmetric SMP scheduler.
    __atomic_store_n(&g_smp_sched_ready, 1u, __ATOMIC_RELEASE);
    if (g_online_cpu_count > 1u && ops.ipi_send) {
        g_online_cpus.for_each([&](uint32_t c) {
            if (c != boot.boot_cpu_id) ops.ipi_send(c);
        });
    }

    (void)random_ready(); // from the CPU's generator, if there is one
    start_ticks(boot.boot_cpu_id);

    kwrite("[kern] starting multi-server user space...\n");
    ops.task_run_current();

    for (;;) {
    }
}

