// Microkernel core: IoRing dispatcher, IPC, capabilities, VMM, and scheduler
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/acpi.h"
#include "abi/dyn.h"
#include "abi/hwreg.h"
#include "abi/isa.h"
#include "abi/pci.h"
#include "abi/platform.h"
#include "abi/ring.h"
#include "abi/tty.h"
#include "abi/vdso.h"
#include "abi/syscall.h"
#ifdef __x86_64__
#include <cpuid.h>
#include "bzimage.h"
#elif defined(__aarch64__)
#include "adler32.h"
#endif
#include "bytebuf.h"
#include "idset.h"
#include "table.h"
#include "elf.h"
#include "hal/fdt.h"
#include "hal/hal.h"
#include "isapnp.h"
#include "pci.h"
#include "pmm.h"
#include "spinlock.h"
#include "string.h"
#include "vec.h"
#include "vm.h"

namespace {

const hal::HalOps* g_hal = nullptr;
const hal::BootInfo* g_boot = nullptr;
kern::Pmm g_pmm;
// Strict acyclic lock ordering (NEVER acquire in reverse order):
//   g_kern_lock -> g_shm_lock -> g_klog_lock -> Pmm::lock_ (or Pmm::mags_[c].lock)
// Note: Pmm::lock_ and Pmm::mags_[c].lock are never nested with each other.
// Heavy non-shared work (DynamicElfStage copy, kern::load_elf, UART kwrite) runs
// with g_kern_lock released.
kern::SpinLock g_kern_lock;
kern::SpinLock g_shm_lock;
kern::SpinLock g_klog_lock;
uintptr_t g_kern_lock_spins = 0;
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

void vdso_update_fixed() {
    if (!g_vdso_fixed_counter || g_vdso_pa == 0 || !g_hal || !g_hal->timer_now || !g_boot) return;
    const uint64_t now = g_hal->timer_now();
    const uint64_t elapsed = now >= g_clock_start ? (now - g_clock_start) : 0ULL;
    const uint32_t freq_hz = static_cast<uint32_t>(g_boot->timer_freq_hz);
    if (freq_hz == 0u) return;
    const uint64_t sec = elapsed / freq_hz;
    const uint64_t rem = elapsed % freq_hz;
    const uint64_t bus = (rem * 1000000ULL) / freq_hz;
    const uint64_t rem_us = (rem * 1000000ULL) % freq_hz;
    const uint32_t nsec = static_cast<uint32_t>(bus * 1000ULL + (rem_us * 1000ULL) / freq_hz);

    const uint32_t s_odd = g_vdso_seq + 1u;
    const uint32_t s_even = g_vdso_seq + 2u;
    g_vdso_seq = s_even;

    abi::VdsoClockData d{};
    d.magic = abi::kVdsoClockMagic;
    d.seq = s_odd;
    d.tsc_mode = static_cast<uint32_t>(abi::VdsoTscMode::kArchCounter);
    d.counter_retry_mask = g_boot->counter_retry_mask;
    d.ns_mult = g_vdso_ns_mult;
    d.ns_shift = g_vdso_ns_shift;
    d.base_nsec = nsec;
    d.base_cycles = now;
    d.base_sec = sec;

    // Seqlock write through phys_write: publish odd seq, body, then even seq.
    g_hal->phys_write(g_vdso_pa + __builtin_offsetof(abi::VdsoClockData, seq), &s_odd, sizeof(s_odd));
    __atomic_thread_fence(__ATOMIC_RELEASE);
    g_hal->phys_write(g_vdso_pa, &d, sizeof(d));
    __atomic_thread_fence(__ATOMIC_RELEASE);
    g_hal->phys_write(g_vdso_pa + __builtin_offsetof(abi::VdsoClockData, seq), &s_even, sizeof(s_even));
}

void init_vdso_clock(const hal::BootInfo& boot) {
#if !defined(__i386__)
    if (abi::kVdsoClockAddr == 0u) return;
    const hal::VirtAddr top_page = boot.user_vbase + boot.user_vsize - boot.page_size;
    if (top_page != static_cast<hal::VirtAddr>(abi::kVdsoClockAddr)) return;
    if (boot.vdso_pa != 0) {
        g_vdso_pa = boot.vdso_pa;
        g_vdso_va = top_page;
        return;
    }
    const uint64_t freq64 = boot.timer_freq_hz;
    if (freq64 == 0u || freq64 > 0xFFFFFFFFULL) return;
    const uint32_t freq_hz = static_cast<uint32_t>(freq64);
    const hal::PhysAddr pa = g_pmm.alloc_page(kern::PageUse::kKernel);
    if (pa == 0) return;
    g_hal->phys_zero(pa, boot.page_size);

    // Compute (ns_mult, ns_shift) such that (cycles * ns_mult) >> ns_shift == cycles * 1e9 / freq_hz.
    uint32_t shift = 20u;
    uint64_t q = (1000000000ULL << shift) / freq_hz;
    while (q >= (1ULL << 32) && shift > 0u) {
        q >>= 1;
        --shift;
    }
    while (q != 0ULL && q < (1ULL << 31) && shift < 63u) {
        q <<= 1;
        ++shift;
    }
    if (q == 0ULL || q >= (1ULL << 32)) {
        g_pmm.free_page(pa);
        return;
    }
    g_vdso_pa = pa;
    g_vdso_va = top_page;
    g_vdso_ns_mult = static_cast<uint32_t>(q);
    g_vdso_ns_shift = shift;
    g_vdso_fixed_counter = true;
    vdso_update_fixed();
#else
    (void)boot;
#endif
}

bool map_vdso_page(hal::AspaceId aspace) {
    if (g_vdso_va == 0 || g_vdso_pa == 0) return true;
    return g_hal->aspace_map_page(aspace, g_vdso_va, g_vdso_pa, hal::kMapRead);
}
uint64_t g_clock_due = 0;     // timer_now() at the next tick
uint64_t g_next_deadline = 0; // timer_now() at the earliest deadline, 0 without any
uint64_t g_next_lazy = 0;     // of the waits that only a CPU with work ends
uint32_t g_alarm_cpu = kern::CpuSet::kNone;
uint64_t g_alarm_at = 0;
uint32_t g_load_due = 500;    // tick of the next load sample
// Runnable tasks, sampled every five seconds in units of 1/2048 task.
uint32_t g_load_avg[3]{};
uint64_t g_rtc_base_secs = 0;

void note_timer_deadline(uint64_t at);

constexpr uint32_t kReqOwnerCore1 = 0xFFFFFFFEu;
constexpr uint32_t kReqOwnerAny   = 0xFFFFFFFFu;
constexpr size_t kNoTask = 0xFFFFFFFFu;        // no task slot
constexpr uint32_t kShmCore1 = 0xFFFFFFFEu;    // grants to the server on the second CPU, in place of a task slot

// Task slots that may use an object; most objects have two or three, the rest is sorted.
class SlotList {
public:
    bool has(uint32_t slot) const {
        for (uint32_t i = 0; i < n_; ++i) if (first_[i] == slot) return true;
        const size_t i = lower(slot);
        return i < more_.size() && more_[i] == slot;
    }
    bool add(uint32_t slot) {
        if (has(slot)) return true;
        if (n_ < kInline) {
            first_[n_++] = slot;
            return true;
        }
        return more_.insert(lower(slot), slot) != nullptr;
    }
    void remove(uint32_t slot) {
        for (uint32_t i = 0; i < n_; ++i) {
            if (first_[i] != slot) continue;
            first_[i] = first_[--n_];
            return;
        }
        const size_t i = lower(slot);
        if (i < more_.size() && more_[i] == slot) more_.erase(i);
    }
    void release() {
        n_ = 0;
        more_.release();
    }

private:
    static constexpr uint32_t kInline = 4;
    size_t lower(uint32_t slot) const {
        size_t lo = 0, hi = more_.size();
        while (lo < hi) {
            const size_t mid = (lo + hi) / 2u;
            if (more_[mid] < slot) lo = mid + 1u; else hi = mid;
        }
        return lo;
    }
    uint32_t n_ = 0;
    uint32_t first_[kInline] = {};
    kern::Vec<uint32_t> more_;
};

// Shared memory object; shm_id is its index + 1 in g_shm, free slots have pa0 == 0.
struct ShmObject {
    hal::PhysAddr pa0;
    kern::Vec<hal::PhysAddr> more; // pages 1 .. npages - 1
    uint32_t npages;
    uint32_t refs;
    uint32_t owner;
    bool given_up;                 // its creator has dropped it
    bool sealed;                   // immutable shared code/rodata segment (world R/RX, never writable)
    uint64_t cache_tag;            // segment offset/size/index tag for kShmCache
    char cache_key[96];            // path key for kShmCache
    SlotList allowed;              // task slots, plus kShmCore1
    hal::PhysAddr page(size_t i) const { return i == 0 ? pa0 : more[i - 1u]; }
};
// Guarded by g_shm_lock. All slots below g_shm_free_hint are in use, so ids stay dense.
kern::Vec<ShmObject> g_shm;
size_t g_shm_free_hint = 0;
uint32_t g_zero_copy_writes = 0;

constexpr int32_t kBlockedAnyIrq = -2; // Task::blocked_irq: every line the task has claimed
struct IrqClaim {
    uint32_t slot;
    bool pending; // fired since this task last looked
    bool woken;   // and the task, which waited for it, is about to
};
// An interrupt some task has claimed (kern lock held).
struct IrqLine {
    kern::Vec<IrqClaim> claims;
    uint64_t fire_tick;
    uint64_t early_tick;
    uint32_t early; // unmasked this often in that tick with an owner outstanding
    bool held;      // in g_held_irqs
    bool routed;    // PCI functions are on it that tell whether they interrupt
    bool limited;   // fires without end, only open once per grace period
    uint32_t fires;
    uint32_t stray; // looks in a row that found no source
    uint64_t stray_tick; // of the first one
    // MSI source of a PCI function: masked here until claimed, and while its claimants do not look
    uint8_t msi;           // MsiMask: 0 none
    bool msi_masked;
    bool msi_logged;       // the storm was reported
    bool msi_storm;        // masked for firing while no claimant looked
    uint8_t msi_bus, msi_slot, msi_func;
    uint16_t msi_reg;      // mask register (kMsiPerVector) or capability (kMsiEnableOnly)
    volatile uint32_t* msix_ctrl; // vector control word (kMsiX)
    uint32_t unserviced;   // fires in msi_tick while every claim was still pending
    uint64_t msi_tick;
};
enum MsiMask : uint8_t { kMsiNone, kMsiPerVector, kMsiEnableOnly, kMsiX };
kern::Table<IrqLine, 0> g_irq_lines; // by interrupt number, up to the highest one claimed
kern::Vec<uint32_t> g_held_irqs;     // lines the timer opens after the grace period
constexpr uint64_t kIrqShareGraceTicks = 2;
constexpr uint32_t kIrqEarlyPerTick = 32;
constexpr uint32_t kIrqLookEvery = 64, kIrqStrayLooks = 16; // 1024 interrupts without a source
constexpr uint64_t kIrqStrayTicks = 100;                    // in this time limit the line
constexpr uint32_t kIrqMsiStorm = 32; // MSI fires without a claimant looking before the source is held

IrqClaim* irq_claim(uint64_t irq, uint32_t slot) {
    if (irq >= g_irq_lines.size()) return nullptr;
    for (IrqClaim& c : g_irq_lines[static_cast<size_t>(irq)].claims) if (c.slot == slot) return &c;
    return nullptr;
}

// Lock-free SPSC inter-core message ring for multi-kernel SMP messaging.
struct InterCoreMsg {
    uint32_t kind;
    uint32_t from_cpu;
    uint32_t payload;
    uint32_t reserved;
};

struct alignas(64) InterCoreRing {
    static constexpr uint32_t kCapacity = 32;
    static constexpr uint32_t kMask = kCapacity - 1;
    uint32_t head;
    uint32_t tail;
    InterCoreMsg slots[kCapacity];

    bool push(const InterCoreMsg& msg) {
        const uint32_t t = tail, h = abi::atomic_load_acq(&head);
        if (t - h >= kCapacity) {
            return false;
        }
        slots[t & kMask] = msg;
        abi::atomic_store_rel(&tail, t + 1);
        return true;
    }

    bool pop(InterCoreMsg& out) {
        const uint32_t h = head, t = abi::atomic_load_acq(&tail);
        if (h == t) {
            return false;
        }
        out = slots[h & kMask];
        abi::atomic_store_rel(&head, h + 1);
        return true;
    }
};

struct alignas(64) CrossCoreIpcRing {
    uint32_t head;
    uint32_t tail;
    abi::IpcMsg slots[8];

    bool push(const abi::IpcMsg& msg) {
        const uint32_t t = tail, h = abi::atomic_load_acq(&head);
        if (t - h >= 8) {
            return false;
        }
        slots[t & 7] = msg;
        abi::atomic_store_rel(&tail, t + 1);
        return true;
    }

    bool pop(abi::IpcMsg& out) {
        const uint32_t h = head, t = abi::atomic_load_acq(&tail);
        if (h == t) {
            return false;
        }
        out = slots[h & 7];
        abi::atomic_store_rel(&head, h + 1);
        return true;
    }
};

CrossCoreIpcRing g_xcore_to_core1;
uint32_t g_xcore_ipc_replies = 0;
uint32_t g_core1_online = 0;
hal::CpuId g_sec_cpu_id = 1; // first secondary CPU that came online
uint32_t g_core1_remote_reads = 0;

struct CorePmmCache {
    static constexpr size_t kCap = 16;
    hal::PhysAddr pages[kCap];
    size_t count;
};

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

// What /dev/klog has at off: the start of the boot also when the ring has lost it, then a line that says so, then the ring.
size_t klog_read(char* dst, uint64_t off, size_t cap) {
    static constexpr char kGap[] = "\n[kern] a part of the log is missing here\n";
    const uint64_t first = klog_first();
    const bool gap = first > g_klog_kept;
    const uint64_t head = gap ? g_klog_kept + sizeof(kGap) - 1u : g_klog_kept < g_klog_seq ? g_klog_kept : g_klog_seq;
    if (off >= head) return klog_copy(dst, gap ? first + off - head : off, cap);
    size_t n = 0;
    for (; n < cap && off + n < head; ++n) dst[n] = off + n < g_klog_kept ? g_klog_boot[off + n] : kGap[off + n - g_klog_kept];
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

void kwrite(const char* s) {
    size_t len = 0;
    while (s[len] != '\0') ++len;
    kwrite_buf(s, len);
}

void kwrite_uint(uint64_t value) {
    char buf[21];
    size_t i = 0;
    if (value == 0) {
        buf[i++] = '0';
    } else {
        char rev[21];
        size_t r = 0;
        while (value > 0) {
            rev[r++] = static_cast<char>('0' + (value % 10u));
            value /= 10u;
        }
        while (r > 0) buf[i++] = rev[--r];
    }
    kwrite_buf(buf, i);
}

void kwrite_hex(uint64_t value) {
    static constexpr char kHex[] = "0123456789abcdef";
    char buf[20];
    size_t len = 0;
    buf[len++] = '0';
    buf[len++] = 'x';
    bool started = false;
    for (int shift = 60; shift >= 0; shift -= 4) {
        uint8_t nibble = static_cast<uint8_t>((value >> shift) & 0xf);
        if (nibble != 0 || started || shift == 0) {
            buf[len++] = kHex[nibble];
            started = true;
        }
    }
    kwrite_buf(buf, len);
}

struct KlogBuf {
    char data[224];
    size_t len = 0;

    void putc(char c) {
        if (len < sizeof(data)) data[len++] = c;
    }
    void puts(const char* s) {
        while (*s != '\0' && len < sizeof(data)) data[len++] = *s++;
    }
    void put_uint(uint64_t value) {
        if (value == 0) { putc('0'); return; }
        char rev[21];
        size_t r = 0;
        while (value > 0) {
            rev[r++] = static_cast<char>('0' + (value % 10u));
            value /= 10u;
        }
        while (r > 0) putc(rev[--r]);
    }
    void put_hex(uint64_t value) {
        static constexpr char kHex[] = "0123456789abcdef";
        puts("0x");
        bool started = false;
        for (int shift = 60; shift >= 0; shift -= 4) {
            uint8_t nibble = static_cast<uint8_t>((value >> shift) & 0xf);
            if (nibble != 0 || started || shift == 0) {
                putc(kHex[nibble]);
                started = true;
            }
        }
    }
};

const hal::BootModule* find_module(const hal::BootInfo& boot, const char* name);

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

constexpr uint64_t kIpcReplyTimeoutTicks = 500u; // 5 seconds at 100 Hz
constexpr uint64_t kIpcWorkTimeoutTicks = 3000u; // in all, while the server says that it works

// Capability bits enforced by the microkernel (exported in abi::CapBits).
constexpr uint32_t kCapConsole = abi::kCapConsole;
constexpr uint32_t kCapServer  = abi::kCapServer;
constexpr uint32_t kCapBlk     = abi::kCapBlk;
constexpr uint32_t kCapNet     = abi::kCapNet;
constexpr uint32_t kCapSpawn   = abi::kCapSpawn;
constexpr uint32_t kCapBind    = abi::kCapBind;
constexpr uint32_t kCapSuper   = abi::kCapSuper;

// Per-task Plan 9-style file descriptor table.
enum class FdKind : uint8_t {
    kNone      = 0,
    kService   = 1, // Bound to a user-space server endpoint
    kTicks     = 2,
    kRemote    = 3, // Cross-core multi-kernel service on Core 1
    kProcPs    = 4, // Virtual /proc/ps task table
    kPipeRead   = 5, // Anonymous IPC pipe read end
    kPipeWrite  = 6, // Anonymous IPC pipe write end
    kProcArgs   = 7, // Virtual /proc/args (Plan 9 argv)
    kProcMounts = 8, // Virtual /proc/mounts (active Plan 9 service namespace)
    kBootElf    = 9, // Virtual /boot/hello (read-only raw ELF image for dynamic exec)
    kDevBus     = 10,// Virtual /dev/bus (normalized PCI / VirtIO-MMIO / UART device registry)
    kDevTime    = 11,// Virtual /dev/time (monotonic uptime in ms + timer ticks)
    kProcStatus = 12,// Virtual /proc/<pid>/status (per-process state, core, pages, caps)
    kVfsDir      = 13,// Virtual directory listing (/proc, /proc/<pid>, /dev, /net, /tmp, /etc, /boot)
    kProcCwd     = 14,// Virtual /proc/cwd (per-process working directory)
    kProcMeminfo = 15,// Virtual /proc/meminfo (PMM, SHM, Core 1 cache, active task counts)
    kProcFds     = 16,// Virtual /proc/<pid>/fds (open file descriptor table)
    kProcTop     = 17,// Virtual /proc/top (per-task CPU ticks, switches, pages, fds)
    kProcEnv     = 18,// Virtual /proc/env (inherited environment, NUL-terminated NAME=value strings)
    kDevKlog     = 19,// Virtual /dev/klog (kernel ring buffer log)
    kDevRtc      = 20,// Virtual /dev/rtc (platform wall-clock RTC)
    kSocket      = 21,// Bidirectional local stream socket (service_idx=in_pipe, server_fid=out_pipe)
    kDevUrandom  = 22,// Virtual /dev/urandom (kernel xoshiro256** CSPRNG)
    kDevPci      = 23,// Virtual /dev/pci (platform-independent PCI bus enumeration)
    kDevAcpi     = 24,// Virtual /dev/acpi (ACPI MADT/IOAPIC/MCFG ECAM hardware summary)
    kDevNull     = 25,// Virtual /dev/null (discards writes, EOF on read)
    kDevZero     = 26,// Virtual /dev/zero (zero-filled reads, discards writes)
    kProcUptime  = 27,// Virtual /proc/uptime (uptime in seconds, ms, and ticks)
    kProcCpuinfo = 28,// Virtual /proc/cpuinfo (arch, platform, CPUs, page_size, acpi)
    kDevPower    = 29,// Virtual /dev/power (write "poweroff" or "reboot")
    kProcRtc     = 30,// Virtual /proc/rtc (read/write Unix epoch wall-clock seconds)
    kProcCmdline = 31,// Virtual /proc/cmdline (bootloader kernel command line)
    kProcPerf    = 32,// Virtual /proc/perf (kernel & per-task syscall/IPC/IRQ/PC profiler)
    kDevDt       = 33,// Virtual /dev/dt (Flattened Device Tree node listing)
    kDevIsa      = 34,// Virtual /dev/isa (ISA & ISAPnP 1.0a bus enumeration)
    kProcCpuTopo = 35,// Virtual /proc/cputopo (per-CPU package/die/core/thread ids)
    kProcLoadAvg = 36,// Virtual /proc/loadavg (one-, five- and fifteen-minute averages)
    kProcArgv    = 37,// Virtual /proc/argv (exact NUL-separated argv block)
    kDevKcons    = 38,// Virtual /dev/kcons (console server's feed of unprinted kernel log text)
    kProcLimits  = 39,// Virtual /proc/limits (sizes derived from the memory: descriptors per task, tasks, pipe memory)
    kProcCpuidle = 40,// Virtual /proc/cpuidle (idle states of the CPUs and their use; a state can be added by writing an IdleStateSpec)
    kProcShm     = 42,// Virtual /proc/shm (shared memory objects: size, references, who created and who holds them)
    kProcVersion = 41,// Virtual /proc/version (kernel version, source revision, build time, architecture)
    kProcTaskStats = 43, // Process and CPU accounting for top
    kCap           = 44, // Kernel-enforced opaque capability descriptor (CapObj)
    kProcIommu     = 45, // Virtual /proc/iommu (IOMMU and hardware virtualization status)
    kVm            = 46, // Hardware VM descriptor (AMD SVM)
};

#ifndef KRNL_VERSION
#define KRNL_VERSION "0.16"
#endif
#ifndef KRNL_GIT_REV
#define KRNL_GIT_REV "unknown"
#endif

struct PciDevice {
    uint8_t  bus;
    uint8_t  slot;
    uint8_t  func;
    uint32_t irq;
    uint32_t intx_irq; // routed INTx line, kept when MSI replaces irq
    uint16_t vendor;
    uint16_t device;
    uint16_t subsys_vendor;
    uint16_t subsys_device;
    uint16_t cmd;
    uint8_t  cls;
    uint8_t  sub;
    uint8_t  prog_if;
    uint8_t  rev;
    uint8_t  caps_ptr;
    uint8_t  msi_cap;
    uint8_t  msix_cap;
    uint8_t  msi_enabled;
    bool     intx_status; // PCI 2.3: tells whether it interrupts and can be told not to
    uint8_t  hdr_type;
    uint8_t  pcie_cap;
    uint16_t rebar_cap;
    int32_t  parent;   // g_pci_devs index of the upstream bridge (-1 = root bus)
    kern::pci::Bar bars[abi::kPciNumBars];
    uint32_t owner_pid;
    uint32_t dma_pid; // process that mapped the function first and may have given it memory, bound or not
    uint32_t dma_keep; // entry of g_dma_keeps + 1, 0 = none
    bool     dma_on;   // its driver asked for DMA
    abi::VirtioPciCaps virtio;
    char     driver[24];
};

// Sized from the discovered functions (PMM-backed, grows on demand).
kern::Vec<PciDevice> g_pci_devs;

// False once the firmware has switched the function off or it was unplugged.
bool pci_responds(const PciDevice& d) {
    return !g_hal->pci_read32 || (g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegVendorId) & 0xFFFFu) != 0xFFFFu;
}

kern::CpuSet g_online_cpus; // CPUs the scheduler uses

// Takes a vector of the boot CPU, or of another running one once those are used up.
bool alloc_msi(hal::MsiRoute* out) {
    if (!g_hal->msi_alloc) return false;
    if (g_hal->msi_alloc(g_boot->boot_cpu_id, out)) return true;
    for (const uint32_t cpu : g_online_cpus) {
        if (cpu != g_boot->boot_cpu_id && g_hal->msi_alloc(cpu, out)) return true;
    }
    return false;
}

// Masks or unmasks an MSI source (kern lock held); config writes are single ECAM accesses on PCIe hosts
void msi_set_masked(IrqLine& line, bool masked) {
    if (line.msi == kMsiNone || line.msi_masked == masked) return;
    line.msi_masked = masked;
    if (line.msi == kMsiX) {
        line.msix_ctrl[0] = (line.msix_ctrl[0] & ~1u) | (masked ? 1u : 0u);
        return;
    }
    const uint32_t v = g_hal->pci_read32(line.msi_bus, line.msi_slot, line.msi_func, line.msi_reg);
    if (line.msi == kMsiPerVector) {
        g_hal->pci_write32(line.msi_bus, line.msi_slot, line.msi_func, line.msi_reg, masked ? v | 1u : v & ~1u);
        return;
    }
    const uint32_t en = 1u << 16; // MSI Enable: without mask bits interrupts are lost while it is off
    g_hal->pci_write32(line.msi_bus, line.msi_slot, line.msi_func, line.msi_reg, masked ? v & ~en : v | en);
}

// The MSI irq of d, masked until a driver claims it; lines that cannot be recorded stay unprotected and open
void msi_record(const PciDevice& d, uint32_t irq, MsiMask kind, uint16_t reg, volatile uint32_t* msix_ctrl) {
    if (!g_irq_lines.reserve(irq + 1u)) return;
    IrqLine& line = g_irq_lines[irq];
    line.msi = kind, line.msi_masked = line.msi_logged = line.msi_storm = false, line.unserviced = 0;
    line.msi_bus = d.bus, line.msi_slot = d.slot, line.msi_func = d.func, line.msi_reg = reg, line.msix_ctrl = msix_ctrl;
    if (line.claims.empty()) msi_set_masked(line, true);
}

bool pci_configure_msi(PciDevice& d) {
    if (!g_hal->pci_read32 || !g_hal->pci_write32) return false;
    if (d.hdr_type != 0 || d.cls == abi::kPciClassBridge || d.vendor == abi::kPciVendVirtio) {
        return false;
    }
    hal::MsiRoute route{};
    if (d.msi_cap >= 0x40u && d.msi_cap <= 0xF0u) {
        const uint32_t mc = g_hal->pci_read32(d.bus, d.slot, d.func, d.msi_cap) >> 16;
        const bool is64 = (mc & (1u << 7)) != 0u;
        if (!alloc_msi(&route)) return false;
        if (!is64 && (route.addr >> 32) != 0) {
            g_hal->msi_free(route.irq);
            return false;
        }
        // PCIe forbids enabling MSI and MSI-X simultaneously: explicitly disable MSI-X first.
        if (d.msix_cap >= 0x40u && d.msix_cap <= 0xF0u) {
            const uint32_t mx = g_hal->pci_read32(d.bus, d.slot, d.func, d.msix_cap);
            if ((mx & (1u << 31)) != 0u) {
                g_hal->pci_write32(d.bus, d.slot, d.func, d.msix_cap, mx & ~(1u << 31));
            }
        }
        const uint32_t w0 = g_hal->pci_read32(d.bus, d.slot, d.func, d.msi_cap);
        const bool has_pvm = (mc & (1u << 8)) != 0u;
        g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 4u), static_cast<uint32_t>(route.addr));
        if (is64) {
            g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 8u), static_cast<uint32_t>(route.addr >> 32));
            g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 12u), route.data);
            if (has_pvm && d.msi_cap <= 0xECu) {
                g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 16u), 0u);
            }
        } else {
            g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 8u), route.data);
            if (has_pvm && d.msi_cap <= 0xF0u) {
                g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 12u), 0u);
            }
        }
        const uint32_t new_mc = (mc & ~(0x7u << 4)) | 1u; // 1 vector (MME=0) + MSI Enable
        g_hal->pci_write32(d.bus, d.slot, d.func, d.msi_cap, (w0 & 0xFFFFu) | (new_mc << 16));
        const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand);
        const uint32_t new_cmd = (cmd & 0xFFFFu) | (1u << 10); // Disable legacy INTx
        g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, new_cmd);
        d.cmd = static_cast<uint16_t>(new_cmd);
        d.irq = route.irq;
        d.msi_enabled = 1u;
        // Mask Bits at cap+0x0C (32-bit address) or cap+0x10 (64-bit)
        const uint16_t mask_reg = static_cast<uint16_t>(d.msi_cap + (is64 ? 16u : 12u));
        if (has_pvm && mask_reg <= 0xFCu) msi_record(d, route.irq, kMsiPerVector, mask_reg, nullptr);
        else msi_record(d, route.irq, kMsiEnableOnly, d.msi_cap, nullptr);
        return true;
    }
    if (d.msix_cap >= 0x40u && d.msix_cap <= 0xF0u && g_hal->map_mmio) {
        const uint32_t tbl = g_hal->pci_read32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msix_cap + 4u));
        const uint8_t bir = static_cast<uint8_t>(tbl & 0x7u);
        const uint32_t toff = tbl & ~0x7u;
        const uint64_t bar_pa = (bir < abi::kPciNumBars && (d.bars[bir].flags & abi::kPciBarIo) == 0u)
                              ? d.bars[bir].addr : 0ULL;
        auto* ent = bar_pa != 0 ? static_cast<volatile uint32_t*>(g_hal->map_mmio(g_boot->pci_mem_phys + bar_pa + toff, 16)) : nullptr;
        if (ent) {
            if (!alloc_msi(&route)) return false;
            const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand);
            const uint32_t new_cmd = (cmd & 0xFFFFu) | abi::kPciCmdMemSpace | (1u << 10);
            g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, new_cmd);
            d.cmd = static_cast<uint16_t>(new_cmd);
            ent[0] = static_cast<uint32_t>(route.addr);
            ent[1] = static_cast<uint32_t>(route.addr >> 32);
            ent[2] = route.data;
            ent[3] = 0u; // Unmask vector 0
            const uint32_t w0 = g_hal->pci_read32(d.bus, d.slot, d.func, d.msix_cap);
            const uint32_t mc = ((w0 >> 16) & 0xFFFFu) & ~(1u << 14); // Clear Function Mask
            g_hal->pci_write32(d.bus, d.slot, d.func, d.msix_cap, (w0 & 0xFFFFu) | ((mc | (1u << 15)) << 16));
            d.irq = route.irq;
            d.msi_enabled = 1u;
            msi_record(d, route.irq, kMsiX, 0u, ent + 3);
            return true;
        }
    }
    return false;
}

// Firmware left a small MMIO BAR0 unassigned (addr == 0): place it in the legacy 0xE0000000 window.
uint64_t g_pci_mmio_next = 0xE0000000ULL;

void pci_assign_unset_bar0(PciDevice& d) {
    kern::pci::Bar& b = d.bars[0];
    if ((b.flags & abi::kPciBarIo) != 0u || b.addr != 0 || b.size == 0 || b.size > 0x01000000u || !g_hal->pci_write32) return;
    const uint64_t assigned = (g_pci_mmio_next + b.size - 1u) & ~(b.size - 1u);
    if (assigned + b.size > 0xF0000000ULL) return;
    g_pci_mmio_next = assigned + b.size;
    const uint32_t lo = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegBar0);
    g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegBar0, static_cast<uint32_t>(assigned) | (lo & 0xFu));
    if (b.flags & abi::kPciBarMem64) g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegBar1, static_cast<uint32_t>(assigned >> 32));
    d.cmd = static_cast<uint16_t>(d.cmd | abi::kPciCmdMemSpace);
    g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, d.cmd);
    b.addr = assigned;
}

void enumerate_pci_bus_num(uint8_t bus, int32_t parent) {
    if (!g_hal || !g_hal->pci_read32) return;
    for (uint8_t slot = 0; slot < 32; ++slot) {
        const uint32_t id0 = g_hal->pci_read32(bus, slot, 0, abi::kPciRegVendorId);
        const uint16_t v0 = static_cast<uint16_t>(id0 & 0xFFFFu);
        if (v0 == 0xFFFFu || v0 == 0x0000u) continue;
        const uint8_t hdr0 = static_cast<uint8_t>((g_hal->pci_read32(bus, slot, 0, abi::kPciRegHeaderType) >> 16) & 0xFFu);
        const uint8_t max_func = ((hdr0 & 0x80u) != 0) ? 8u : 1u;
        for (uint8_t func = 0; func < max_func; ++func) {
            const uint32_t id = (func == 0) ? id0 : g_hal->pci_read32(bus, slot, func, abi::kPciRegVendorId);
            const uint16_t vend = static_cast<uint16_t>(id & 0xFFFFu);
            if (vend == 0xFFFFu || vend == 0x0000u) continue;
            const uint32_t cmd_sts = g_hal->pci_read32(bus, slot, func, abi::kPciRegCommand);
            const uint32_t cls_reg = g_hal->pci_read32(bus, slot, func, abi::kPciRegClassRev);
            const uint8_t hdr_type = static_cast<uint8_t>(
                (g_hal->pci_read32(bus, slot, func, abi::kPciRegHeaderType) >> 16) & 0x7Fu);
            const uint32_t irq_reg = g_hal->pci_read32(bus, slot, func, abi::kPciRegIrq);
            const uint32_t subsys = (hdr_type == 0)
                ? g_hal->pci_read32(bus, slot, func, abi::kPciRegSubsys) : 0u;
            const uint8_t caps_ptr = (((cmd_sts >> 16) & abi::kPciStsCapList) != 0)
                ? static_cast<uint8_t>(g_hal->pci_read32(bus, slot, func, abi::kPciRegCapPtr) & 0xFCu) : 0u;

            PciDevice* dp = g_pci_devs.push_back(PciDevice{});
            if (!dp) {
                kwrite("[kern] pci: out of memory for the device table\n");
                return;
            }
            const int32_t self = static_cast<int32_t>(g_pci_devs.size() - 1u);
            PciDevice& d = *dp;
            d.bus           = bus;
            d.slot          = slot;
            d.func          = func;
            d.parent        = parent;
            const uint8_t legacy_irq = static_cast<uint8_t>(irq_reg & 0xFFu);
            const uint8_t int_pin    = static_cast<uint8_t>((irq_reg >> 8) & 0xFFu);
            uint32_t routed_irq = legacy_irq;
            if (g_hal->pci_route_irq) {
                routed_irq = g_hal->pci_route_irq(bus, slot, func, int_pin, legacy_irq);
            }
            if (legacy_irq == 0xFFu && routed_irq == legacy_irq) routed_irq = 0; // not connected
            d.irq           = routed_irq;
            d.intx_irq      = d.irq;
            d.vendor        = vend;
            d.device        = static_cast<uint16_t>((id >> 16) & 0xFFFFu);
            d.subsys_vendor = static_cast<uint16_t>(subsys & 0xFFFFu);
            d.subsys_device = static_cast<uint16_t>((subsys >> 16) & 0xFFFFu);
            d.cmd           = static_cast<uint16_t>(cmd_sts & 0xFFFFu);
            d.cls           = static_cast<uint8_t>((cls_reg >> 24) & 0xFFu);
            d.sub           = static_cast<uint8_t>((cls_reg >> 16) & 0xFFu);
            d.prog_if       = static_cast<uint8_t>((cls_reg >> 8) & 0xFFu);
            d.rev           = static_cast<uint8_t>(cls_reg & 0xFFu);
            d.caps_ptr      = caps_ptr;
            d.hdr_type      = hdr_type;
            kern::pci::probe_bars(*g_hal, kern::pci::Bdf{bus, slot, func}, hdr_type, d.bars);
            hal::PciHostWindow hw{};
            if (!g_hal->pci_host_window || !g_hal->pci_host_window(0, &hw)) pci_assign_unset_bar0(d);
            d.owner_pid     = 0;
            d.dma_pid       = 0;
            d.dma_keep      = 0;
            d.msi_cap       = 0;
            d.msix_cap      = 0;
            d.msi_enabled   = 0;
            d.virtio        = abi::VirtioPciCaps{};
            d.driver[0]     = '\0';

            // Parse PCI capability list (MSI 0x05, MSI-X 0x11, and VirtIO-PCI Modern 0x09).
            if (caps_ptr != 0) {
                uint8_t cp = caps_ptr;
                for (int hops = 0; hops < 24 && cp >= 0x40u; ++hops) {
                    const uint32_t w0 = g_hal->pci_read32(bus, slot, func, cp);
                    const uint8_t cap_id = static_cast<uint8_t>(w0 & 0xFFu);
                    const uint8_t next   = static_cast<uint8_t>((w0 >> 8) & 0xFCu);
                    const uint8_t cfg_ty = static_cast<uint8_t>((w0 >> 24) & 0xFFu);
                    if (cap_id == abi::kPciCapIdExp) {
                        d.pcie_cap = cp;
                    } else if (cap_id == abi::kPciCapIdMsi) {
                        d.msi_cap = cp;
                    } else if (cap_id == abi::kPciCapIdMsix) {
                        d.msix_cap = cp;
                    } else if (vend == abi::kPciVendVirtio && cap_id == abi::kPciCapIdVendor) {
                        const uint32_t w1 = g_hal->pci_read32(bus, slot, func, static_cast<uint8_t>(cp + 4));
                        const uint8_t bar = static_cast<uint8_t>(w1 & 0xFFu);
                        const uint32_t off = g_hal->pci_read32(bus, slot, func, static_cast<uint8_t>(cp + 8));
                        if (cfg_ty == abi::kVirtioPciCapCommonCfg) {
                            d.virtio.bar_idx = bar;
                            d.virtio.common_off = off;
                            d.virtio.valid = 1;
                        } else if (cfg_ty == abi::kVirtioPciCapNotifyCfg) {
                            d.virtio.notify_off = off;
                            d.virtio.notify_mult = g_hal->pci_read32(bus, slot, func, static_cast<uint8_t>(cp + 16));
                        } else if (cfg_ty == abi::kVirtioPciCapIsrCfg) {
                            d.virtio.isr_off = off;
                        } else if (cfg_ty == abi::kVirtioPciCapDeviceCfg) {
                            d.virtio.dev_off = off;
                        }
                    }
                    if (next == 0 || next == cp) break;
                    cp = next;
                }
            }
            (void)pci_configure_msi(d);

            if (d.pcie_cap != 0) {
                d.rebar_cap = kern::pci::find_ext_cap(*g_hal, kern::pci::Bdf{bus, slot, func}, abi::kPciExtCapIdRebar);
            }

            // Recurse into PCI-to-PCI / PCIe Root Port bridges (Header Type 1, class 06:04).
            if (hdr_type == 1 && d.cls == 0x06u && d.sub == 0x04u) {
                const uint8_t sec_bus = static_cast<uint8_t>((g_hal->pci_read32(bus, slot, func, abi::kPciRegBridgeBus) >> 8) & 0xFFu);
                if (sec_bus > bus) {
                    enumerate_pci_bus_num(sec_bus, self);
                }
            }
        }
    }
}

struct RebarCtx {
    size_t dev;
};

// Busy if the range overlaps another BAR or the window of a bridge that is not an ancestor.
bool pci_range_busy(void* ctx, uint32_t bar, uint64_t base, uint64_t size) {
    const size_t self = static_cast<RebarCtx*>(ctx)->dev;
    const uint64_t last = base + size - 1u;
    const kern::pci::Bar& own = g_pci_devs[self].bars[bar];
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        const PciDevice& o = g_pci_devs[i];
        for (uint32_t b = 0; b < abi::kPciNumBars; ++b) {
            const kern::pci::Bar& ob = o.bars[b];
            if ((i == self && b == bar) || (ob.flags & abi::kPciBarIo) || ob.size == 0 || ob.addr == 0) continue;
            if (ob.addr <= last && base <= ob.addr + ob.size - 1u) return true;
        }
        if (o.hdr_type != 1 || !g_hal->pci_read32) continue;
        const kern::pci::Bdf bf{o.bus, o.slot, o.func};
        const kern::pci::Range wins[2] = {kern::pci::bridge_mem_window(*g_hal, bf), kern::pci::bridge_pref_window(*g_hal, bf)};
        for (const kern::pci::Range& w : wins) {
            if (w.base > w.limit || w.contains(own.addr, own.size)) continue;
            if (w.base <= last && base <= w.limit) return true;
        }
    }
    return false;
}

void fmt_size(kern::String& out, uint64_t bytes) {
    static constexpr char kUnit[] = "\0KMGTP";
    uint32_t u = 0;
    while (u + 2u < sizeof(kUnit) && bytes >= 1024u && (bytes & 1023u) == 0) {
        bytes >>= 10;
        ++u;
    }
    out.fmt("%llu", static_cast<unsigned long long>(bytes));
    if (u) out.push_back(kUnit[u]);
}

// Grow PCIe Resizable BARs within the already-assigned upstream bridge window (no window reallocation).
// Links of occupied ports: one below the maximum of both ends explains slow devices
void pci_log_links() {
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        const PciDevice& d = g_pci_devs[i];
        kern::pci::Link l;
        if (!kern::pci::port_link(*g_hal, kern::pci::Bdf{d.bus, d.slot, d.func}, d.pcie_cap, l)) continue;
        kern::String out;
        out.fmt("[kern] pci %02x:%02x.%u link %s GT/s x%u, port maximum %s GT/s x%u\n", d.bus, d.slot, d.func,
                kern::pci::link_speed_name(l.speed), l.width, kern::pci::link_speed_name(l.max_speed), l.max_width);
        kwrite(out.c_str());
    }
}

void pci_resize_bars() {
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        PciDevice& d = g_pci_devs[i];
        if (d.rebar_cap == 0) continue;
        kern::pci::Range wins[2]{};
        uint32_t nwin = 0;
        if (d.parent >= 0) {
            const PciDevice& up = g_pci_devs[static_cast<size_t>(d.parent)];
            const kern::pci::Bdf ub{up.bus, up.slot, up.func};
            wins[nwin++] = kern::pci::bridge_pref_window(*g_hal, ub);
            wins[nwin++] = kern::pci::bridge_mem_window(*g_hal, ub);
        }
        RebarCtx ctx{i};
        kern::pci::RebarResult res[abi::kPciNumBars];
        const uint32_t n = kern::pci::rebar_grow(*g_hal, kern::pci::Bdf{d.bus, d.slot, d.func}, d.rebar_cap, d.bars,
                                                 wins, nwin, pci_range_busy, &ctx, res, abi::kPciNumBars);
        static const char* const kWhat[] = {"resized", "at maximum", "kept: no free space in bridge window",
                                            "kept: no upstream bridge window", "kept: resize failed"};
        for (uint32_t k = 0; k < n; ++k) {
            const kern::pci::RebarResult& r = res[k];
            kern::String out;
            out.fmt("[kern] pci %02x:%02x.%u rebar bar%u ", d.bus, d.slot, d.func, r.bar);
            fmt_size(out, r.old_size);
            if (r.status == kern::pci::RebarResult::kResized) {
                out += " -> ";
                fmt_size(out, r.new_size);
                out.fmt(" @0x%llx", static_cast<unsigned long long>(r.new_addr));
            }
            out += " max=";
            fmt_size(out, r.max_size);
            out.fmt(" %s\n", kWhat[r.status]);
            kwrite(out.c_str());
        }
    }
}

// Command register decode enables for the BAR types a function implements.
uint32_t pci_decode_bits(const PciDevice& d) {
    uint32_t bits = 0;
    for (const kern::pci::Bar& b : d.bars) {
        if (b.size == 0) continue;
        bits |= (b.flags & abi::kPciBarIo) ? abi::kPciCmdIoSpace : abi::kPciCmdMemSpace;
    }
    return bits;
}

// The bus master bit of a bridge lets the devices below it reach memory.
bool pci_is_bridge(const PciDevice& d) { return d.cls == abi::kPciClassBridge; }

// The memory of a released device goes back to the system, so it must not master the bus any more.
void pci_stop_dma(PciDevice& d) {
    d.dma_on = false;
    if (pci_is_bridge(d) || !g_hal || !g_hal->pci_read32 || !g_hal->pci_write32) return;
    const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu;
    if (!(cmd & abi::kPciCmdBusMaster)) return;
    d.cmd = static_cast<uint16_t>(cmd & ~abi::kPciCmdBusMaster);
    g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, d.cmd);
}

#if defined(__x86_64__) || defined(__aarch64__)
// The new PMM cannot honour a previous driver's retained DMA allocations.
// Check under the kernel lock after init has stopped the device servers.
// The HAL fences bus masters left by firmware before replacing the image.
bool fast_reboot_dma_ready() {
    for (const PciDevice& d : g_pci_devs) {
        if (pci_is_bridge(d)) continue;
        // Mapping registers also records dma_pid for PIO-only users such as SMBus.
        const bool display = d.cls == abi::kPciClassDisplay && (d.owner_pid || d.dma_pid);
        const bool mastering = d.dma_pid && pci_responds(d) &&
            (g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & abi::kPciCmdBusMaster);
        if (!d.dma_keep && !d.dma_on && !display && !mastering) continue;
        kern::String out;
        out.fmt("[kern] fast reboot: PCI %02x:%02x.%u still owns DMA or display resources\n",
                d.bus, d.slot, d.func);
        kwrite(out.c_str());
        return false;
    }
    return true;
}
#endif

// A device may still run as its last driver or the firmware left it: DMA waits until the new driver has reset it and asks.
// Displays keep showing a picture from memory.
// USB controllers keep what they have: the firmware may serve its keyboard until the driver takes over.
uint32_t pci_command_for_driver(const PciDevice& d, uint32_t cmd) {
    const bool usb = d.cls == abi::kPciClassSerial && d.sub == 0x03u;
    if (d.cls == abi::kPciClassDisplay) cmd |= abi::kPciCmdBusMaster;
    else if (!d.dma_on && !usb && !pci_is_bridge(d)) cmd &= ~uint32_t{abi::kPciCmdBusMaster};
    return cmd | pci_decode_bits(d);
}

int32_t pci_start_dma(PciDevice& d) {
    d.dma_on = true;
    if (!g_hal->pci_read32 || !g_hal->pci_write32) return abi::kErrOk;
    const uint32_t cmd = (g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu) | abi::kPciCmdBusMaster;
    g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, cmd);
    d.cmd = static_cast<uint16_t>(cmd);
    return abi::kErrOk;
}

// DMA and register accesses pass every bridge above the device; firmware may leave some of them disabled.
void pci_enable_bridges(const PciDevice& d) {
    constexpr uint32_t kNeed = abi::kPciCmdMemSpace | abi::kPciCmdBusMaster;
    for (int32_t p = d.parent; p >= 0; p = g_pci_devs[static_cast<size_t>(p)].parent) {
        PciDevice& up = g_pci_devs[static_cast<size_t>(p)];
        const uint32_t cmd = g_hal->pci_read32(up.bus, up.slot, up.func, abi::kPciRegCommand) & 0xFFFFu;
        if ((cmd & kNeed) == kNeed) continue;
        up.cmd = static_cast<uint16_t>(cmd | kNeed);
        g_hal->pci_write32(up.bus, up.slot, up.func, abi::kPciRegCommand, up.cmd);
        kern::String out;
        out.fmt("[kern] pci %02x:%02x.%u bridge enabled, command 0x%04x -> 0x%04x\n", up.bus, up.slot, up.func, cmd,
                static_cast<uint32_t>(up.cmd));
        kwrite(out.c_str());
    }
}

// Memory windows a bridge forwards downstream; BARs outside of them are unreachable.
void pci_log_bridge(const PciDevice& d) {
    const kern::pci::Bdf f{d.bus, d.slot, d.func};
    const uint32_t buses = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegBridgeBus);
    const kern::pci::Range wins[2] = {kern::pci::bridge_mem_window(*g_hal, f), kern::pci::bridge_pref_window(*g_hal, f)};
    static const char* const kName[2] = {" mem=", " pref="};
    kern::String out;
    out.fmt("[kern] pci %02x:%02x.%u bridge bus=%02x-%02x", d.bus, d.slot, d.func, (buses >> 8) & 0xFFu, (buses >> 16) & 0xFFu);
    for (uint32_t i = 0; i < 2; ++i) {
        out += kName[i];
        if (wins[i].base > wins[i].limit) out += "none";
        else out.fmt("0x%llx-0x%llx", static_cast<unsigned long long>(wins[i].base),
                     static_cast<unsigned long long>(wins[i].limit));
    }
    out += "\n";
    kwrite(out.c_str());
}

void pci_log_write(void*, const kern::pci::CfgChange& c) {
    kern::String out;
    out.fmt("[kern] pci write %02x:%02x.%u +0x%02x 0x%08x -> 0x%08x", c.f.bus, c.f.slot, c.f.func, c.reg, c.old_val, c.val);
    if (c.ok) out += " ok\n";
    else out.fmt(" FAILED, reads 0x%08x\n", c.readback);
    kwrite(out.c_str());
}

void pci_log_assign(void*, const kern::pci::AssignResult& r) {
    const PciDevice& d = g_pci_devs[r.node];
    kern::String out;
    out.fmt("[kern] pci %02x:%02x.%u bar%u ", d.bus, d.slot, d.func, r.bar);
    fmt_size(out, d.bars[r.bar].size);
    if (r.status == kern::pci::AssignResult::kAssigned) out.fmt(" assigned 0x%llx\n", static_cast<unsigned long long>(r.addr));
    else out += r.status == kern::pci::AssignResult::kNoSpace ? " not assigned: no free space on the bridge path\n"
                                                              : " not assigned: register write failed, rolled back\n";
    kwrite(out.c_str());
}

// Assign memory BARs the firmware left at 0 inside the ranges the host bridge routes to PCI.
void pci_assign_bars() {
    kern::Vec<kern::pci::Range> host, reserved;
    kern::Vec<kern::pci::Node> nodes;
    hal::PciHostWindow w{};
    bool ok = true;
    for (uint32_t i = 0; g_hal->pci_host_window && g_hal->pci_host_window(i, &w); ++i) {
        if (w.enabled && w.base <= w.limit) ok = host.push_back({w.base, w.limit}) && ok;
    }
    uint64_t base = 0, limit = 0;
    for (uint32_t i = 0; !host.empty() && g_hal->pci_host_reserved && g_hal->pci_host_reserved(i, &base, &limit); ++i) {
        for (const kern::pci::Range& h : host) {
            if (base <= limit && base <= h.limit && h.base <= limit) {
                ok = reserved.push_back({base, limit}) && ok;
                kern::String out;
                out.fmt("[kern] pci host reserved 0x%llx-0x%llx\n", static_cast<unsigned long long>(base),
                        static_cast<unsigned long long>(limit));
                kwrite(out.c_str());
                break;
            }
        }
    }
    for (PciDevice& d : g_pci_devs) ok = nodes.push_back({{d.bus, d.slot, d.func}, d.parent, d.hdr_type, d.bars}) && ok;
    if (ok) {
        kern::pci::assign_unset_bars(*g_hal, {nodes.begin(), nodes.size(), host.begin(), host.size(), reserved.begin(),
                                              reserved.size(), pci_log_write, pci_log_assign, nullptr});
    } else {
        kwrite("[kern] pci: out of memory, unassigned BARs left alone\n");
    }
    host.release();
    reserved.release();
    nodes.release();
}

void pci_log_host() {
    hal::PciHostInfo hi{};
    if (g_hal->pci_host_info && g_hal->pci_host_info(&hi)) {
        kern::String out;
        out.fmt("[kern] pci host: cpu family=0x%x model=0x%x phys_bits=%u ram_top=0x%llx,0x%llx\n", hi.cpu_family, hi.cpu_model,
                hi.phys_bits, static_cast<unsigned long long>(hi.ram_top_low), static_cast<unsigned long long>(hi.ram_top_high));
        kwrite(out.c_str());
    }
    hal::PciHostWindow w{};
    for (uint32_t i = 0; g_hal->pci_host_window && g_hal->pci_host_window(i, &w); ++i) {
        kern::String out;
        out.fmt("[kern] pci host window%u 0x%llx-0x%llx %s raw=%08x,%08x,%08x\n", i, static_cast<unsigned long long>(w.base),
                static_cast<unsigned long long>(w.limit), w.enabled ? "enabled" : "free", w.raw[0], w.raw[1], w.raw[2]);
        kwrite(out.c_str());
    }
}

void pci_log_devices() {
    for (const PciDevice& d : g_pci_devs) {
        if (d.hdr_type == 1) pci_log_bridge(d);
        if (pci_decode_bits(d) == 0) continue;
        kern::String out;
        out.fmt("[kern] pci %02x:%02x.%u %04x:%04x", d.bus, d.slot, d.func, d.vendor, d.device);
        for (uint32_t b = 0; b < abi::kPciNumBars; ++b) {
            const kern::pci::Bar& bar = d.bars[b];
            if (bar.size == 0) continue;
            out.fmt(" bar%u=0x%llx/", b, static_cast<unsigned long long>(bar.addr));
            fmt_size(out, bar.size);
            out += (bar.flags & abi::kPciBarIo) ? ",io" : ((bar.flags & abi::kPciBarMem64) ? ",mem64" : ",mem32");
            if (bar.flags & abi::kPciBarPrefetch) out += ",pref";
            if (bar.addr == 0) out += ",unassigned";
        }
        if (d.pcie_cap) out += " pcie";
        if (d.rebar_cap) out.fmt(" rebar@0x%x", d.rebar_cap);
        out += "\n";
        kwrite(out.c_str());
    }
}

void enumerate_pci_bus() {
    g_pci_devs.clear();
    enumerate_pci_bus_num(0, -1);
#if defined(__powerpc__) && !defined(__powerpc64__)
    // Apple UniNorth has separate PCI host bridges for AGP (bus 1) and GMAC/FireWire (bus 2).
    enumerate_pci_bus_num(1, -1);
    enumerate_pci_bus_num(2, -1);
#endif
    pci_log_host();
    pci_assign_bars();
    pci_resize_bars();
    pci_log_links();
    pci_log_devices();
}

// Flattened Device Tree (FDT) discovered platform devices and dynamic /dev/dt text.
struct DtBusDev {
    char     compat[32];
    uint64_t reg_addr;
    uint64_t reg_size;
    uint32_t irq;
};

kern::Vec<DtBusDev> g_dt_bus_devs;
uint32_t g_dt_node_count    = 0;
char*    g_dt_text          = nullptr;
size_t   g_dt_text_len      = 0;

// ISA & ISAPnP 1.0a discovered devices.
abi::IsaDevice g_isa_devs[kern::isa::kMaxIsaDevices];
size_t         g_isa_dev_count  = 0;
uint16_t       g_isapnp_rd_port = 0;

void enumerate_device_tree() {
    g_dt_bus_devs.clear();
    g_dt_node_count = 0;
    g_dt_text = nullptr;
    g_dt_text_len = 0;

    if (!g_boot || g_boot->platform_blob == 0) return;

    hal::fdt::FdtView fdt;
    if (!hal::fdt::FdtView::parse(g_boot->phys_map_base + static_cast<uintptr_t>(g_boot->platform_blob), fdt)) {
        return;
    }

    kern::String out;
    fdt.walk([&](const hal::fdt::Node& n) {
        ++g_dt_node_count;
        const char* compat = n.first_compatible();
        uint64_t reg_addr = 0, reg_size = 0;
        const bool has_reg = n.get_reg(0, reg_addr, reg_size);
        uint32_t irq = 0;
        const bool has_irq = n.first_irq(irq);

        if (compat || has_reg || n.depth <= 1) {
            out.fmt("%s compat=%s", n.path, compat ? compat : "-");
            if (has_reg) {
                out.fmt(" reg=0x%llx(+0x%llx)",
                        static_cast<unsigned long long>(reg_addr),
                        static_cast<unsigned long long>(reg_size));
            }
            if (has_irq) {
                out.fmt(" irq=%u", irq);
            }
            out.fmt(" status=%s\n", n.status_str());
        }

        // Register enabled platform devices with compatible + reg in /dev/bus.
        if (n.is_okay() && compat && has_reg && reg_addr != 0 &&
            !(n.device_type && (hal::fdt::detail::str_eq(n.device_type, "memory") ||
                                hal::fdt::detail::str_eq(n.device_type, "cpu")))) {
            DtBusDev d{};
            size_t k = 0;
            while (k + 1 < sizeof(d.compat) && compat[k] != '\0') {
                d.compat[k] = compat[k];
                ++k;
            }
            d.compat[k] = '\0';
            d.reg_addr = reg_addr;
            d.reg_size = reg_size;
            d.irq      = has_irq ? irq : 0u;
            (void)g_dt_bus_devs.push_back(d);
        }
    });

    if (!out.empty()) {
        const size_t pages = (out.size() + 1u + 4095u) / 4096u;
        const hal::PhysAddr pa = g_pmm.alloc_contiguous(pages);
        if (pa != 0) {
            const uintptr_t direct_base = g_boot->phys_map_base;
            g_dt_text = reinterpret_cast<char*>(static_cast<uintptr_t>(pa) + direct_base);
            for (size_t i = 0; i < out.size(); ++i) g_dt_text[i] = out[i];
            g_dt_text[out.size()] = '\0';
            g_dt_text_len = out.size();
        }
    }
}

struct FdEntry {
    FdKind kind;
    uint32_t service_idx;
    uint32_t flags;
    uint32_t server_fid;
    uint32_t file; // entry of g_open_files once it is needed, 0 before
    uint32_t epoch; // of the server, see service_of()
};

// What a kServePoll server told about a file.
struct Readiness {
    uint64_t answer_by; // when it was asked, the end of the wait for the first answer
    uint16_t events;
    bool known;
    uint32_t pollers;   // first entry of g_poll_waits + 1
};

// An open file of descriptors other than pipes: has an entry once it is copied, polled or has a status or position.
struct OpenFile {
    uint32_t refs; // descriptors, 0 = free
    uint32_t service_idx, server_fid;
    bool nonblock;
    Readiness ready;
    uint64_t position;
    uint32_t holder; // task slot + 1 between kPositionHold and kPositionSet
    uint32_t epoch;
};
kern::Table<OpenFile> g_open_files;
size_t g_open_files_free = 1; // none free below, 0 stays unused

// Kernel-enforced capability objects: unforgeable per-process fds minted by servers.
struct CapObj {
    uint32_t refs = 0;       // 0 = free
    uint32_t issuer_pid = 0; // process_of(minter).pid
    uint32_t rights = 0;
    uint64_t tag = 0;
};
kern::Table<CapObj> g_cap_objs;

uint32_t cap_mint_obj(uint32_t issuer_pid, uint64_t tag, uint32_t rights) {
    size_t idx = 1;
    while (idx < g_cap_objs.size() && g_cap_objs[idx].refs != 0) ++idx;
    if (!g_cap_objs.reserve(idx + 1u)) return 0;
    g_cap_objs[idx] = CapObj{1u, issuer_pid, rights, tag};
    return static_cast<uint32_t>(idx);
}

void cap_retain(uint32_t cap_id) {
    if (cap_id > 0 && cap_id < g_cap_objs.size() && g_cap_objs[cap_id].refs > 0) {
        ++g_cap_objs[cap_id].refs;
    }
}

void cap_release(uint32_t cap_id) {
    if (cap_id > 0 && cap_id < g_cap_objs.size() && g_cap_objs[cap_id].refs > 0) {
        --g_cap_objs[cap_id].refs;
    }
}

bool is_pipe(const FdEntry& fd) {
    return fd.kind == FdKind::kPipeRead || fd.kind == FdKind::kPipeWrite || fd.kind == FdKind::kSocket;
}

// The open file of a descriptor, nullptr without memory. Pipes keep their state themselves.
OpenFile* open_file(FdEntry& fd) {
    if (fd.file == 0) {
        size_t i = g_open_files_free;
        while (i < g_open_files.size() && g_open_files[i].refs != 0) ++i;
        if (!g_open_files.reserve(i + 1u)) return nullptr;
        const bool service = fd.kind == FdKind::kService;
        g_open_files[i] = OpenFile{1, service ? fd.service_idx : ~0u, fd.server_fid, false, {}, 0, 0, fd.epoch};
        g_open_files_free = i + 1u;
        fd.file = static_cast<uint32_t>(i);
    }
    return &g_open_files[fd.file];
}

// Counts one more descriptor for the same open file. The copy is made after this.
bool retain_open(FdEntry& fd) {
    if (is_pipe(fd)) return true;
    OpenFile* f = open_file(fd);
    if (f) ++f->refs;
    return f != nullptr;
}

void free_position(uint32_t file);

// True when no other descriptor names the open file.
bool release_open(const FdEntry& fd) {
    if (fd.file == 0) return true;
    if (--g_open_files[fd.file].refs != 0) return false;
    free_position(fd.file);
    if (fd.file < g_open_files_free) g_open_files_free = fd.file;
    return true;
}

// A task's descriptors; more than the first few take whole pages. Entries never move.
class FdTable {
    kern::Table<FdEntry, 16> table_;
    size_t end_ = 0;        // none open from here on
    size_t free_from_ = 0;  // none free below

public:
    size_t size() const { return end_; }
    FdEntry& operator[](size_t i) { return table_[i]; }
    const FdEntry& operator[](size_t i) const { return table_[i]; }
    bool open(uint64_t fd) const { return fd < end_ && table_[fd].kind != FdKind::kNone; }
    // Makes descriptors below n usable without further allocations.
    bool reserve(size_t n);
    // Opens the lowest free descriptor from `lowest` on; negative status at the limit or without memory.
    int32_t add(const FdEntry& e, size_t lowest);
    bool put(size_t fd, const FdEntry& e);
    void drop(size_t fd) {
        table_[fd] = FdEntry{};
        if (fd < free_from_) free_from_ = fd;
        while (end_ != 0 && table_[end_ - 1u].kind == FdKind::kNone) --end_;
    }
    void release() {
        table_.release();
        end_ = free_from_ = 0;
    }
};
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

enum class TaskState : uint8_t {
    kUnused   = 0,
    kRunnable = 1,
    kExited   = 2,
    kBlocked  = 3,
    kTransition = 4,
};

constexpr uint8_t kPageFlagLazy   = 1u << 5;
constexpr uint8_t kPageFlagShared = 1u << 6;
constexpr uint8_t kPageFlagCow    = 1u << 7;
static uint32_t g_cow_faults = 0;
static uint32_t g_demand_faults = 0;
static uint32_t g_pt_pages_alloc = 0;
static uint32_t g_perf_syscalls = 0;
static uint32_t g_perf_irq_waits = 0;
static uint32_t g_perf_irq_timeouts = 0;
static uint32_t g_perf_irq_hits = 0;

using kern::Vma;
using kern::VmaKind;
static uint32_t g_stack_grows = 0;
constexpr size_t kServiceQueueMin = 16; // messages, a power of two
constexpr size_t kPipePages = 4;
constexpr uint32_t kPipeBuf = 4096; // PIPE_BUF: writes of up to this size are not split

struct Pipe {
    bool active;
    uint32_t read_open;
    uint32_t write_open;
    uint32_t head;
    uint32_t tail;
    uint32_t passed_shm;
    uint8_t* buf;
    hal::PhysAddr pa;
    uint32_t cap;       // power of two
    bool nonblock[2];   // of the open file that reads, the one that writes; a socket pair has its own with the reader
    uint32_t pollers;   // as in Readiness

    uint32_t used() const { return tail - head; }
    uint32_t space() const { return cap - used(); }
};

// A path that stands for another one, or that a private namespace hides.
struct PathBind {
    kern::ByteBuf alias;
    kern::ByteBuf target;
    bool hidden;
};

// Binds and mounts of one or more tasks; a task that changes a shared one gets its own copy first.
struct Namespace {
    uint32_t refs; // 0 = free
    bool isolated; // ignores the global binds (kUnshare)
    kern::Vec<PathBind> binds;

    PathBind* find(const char* path, size_t len) {
        for (PathBind& b : binds)
            if (str_eq(path, len, b.alias.data())) return &b;
        return nullptr;
    }
};

// Note to a server, without a reply: kClose, or kPoll with the entry of g_open_files as token. One that finds
// the queue full takes the next free slot, ahead of later requests.
struct ServiceNote {
    abi::OpCode op;
    uint32_t client_id, fid, token;
    uint16_t uid, gid;
};

struct ServiceEndpoint {
    bool active;
    bool is_prefix;
    bool supports_batch;
    bool terminal;
    bool open_notify; // exact-path server that tracks opens (kServeOpenNotify)
    bool streaming;   // kServeStreaming
    bool polls;       // kServePoll
    bool files;       // kServeFiles
    bool fs_space;    // kServeFsSpace
    bool read_only;   // kServeReadOnly
    abi::FsType fs_type;
    Readiness ready;  // of all files of an exact path, which share fid 0
    uint32_t remote_cpu;
    uint32_t epoch;     // another one for each server whose descriptors are not those of the server before
    kern::ByteBuf path; // stays when the server ends
    uint32_t owner_task_idx;
    uint32_t last_client_slot;
    abi::IpcMsg* queue;
    hal::PhysAddr queue_pa;
    uint32_t queue_pages;
    uint32_t cap;  // a power of two, 0 without a queue
    uint32_t head;
    uint32_t tail;
    uint32_t used() const { return tail - head; }
    abi::IpcMsg& at(uint32_t i) { return queue[i & (cap - 1u)]; }
    bool room(uint32_t n = 1); // grows the queue up to the limit
    bool grow_queue();
    void free_queue();
    kern::Vec<ServiceNote> late_notes;
};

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

bool service_is_streaming(const ServiceEndpoint& svc) {
    return svc.streaming || str_eq(svc.path.data(), svc.path.size(), "/dev/cons") ||
           str_starts_with(svc.path.data(), svc.path.size(), "/dev/tty") ||
           str_starts_with(svc.path.data(), svc.path.size(), "/dev/hid") ||
           str_starts_with(svc.path.data(), svc.path.size(), "/dev/pty") ||
           str_eq(svc.path.data(), svc.path.size(), "/net") ||
           str_starts_with(svc.path.data(), svc.path.size(), "/net/");
}

// What a blocked task waits for, when others have to find it by that. Replies use g_req_senders.
enum class WaitOn : uint8_t { kNothing = 0, kPipe, kSpace, kTask, kChild, kFutex, kService, kDebug, kPosition };

constexpr uint8_t kStopJob = 1u << 0, kStopDebug = 1u << 1;

// A wait with a timeout that returned kErrAgain goes on if the next call is the same one.
struct TimedCall {
    uint64_t addr, aux0, aux1;
    uint32_t handle, len, op_flags;
    uint8_t opcode;
    static TimedCall of(const abi::Sqe& s) { return {s.addr, s.aux[0], s.aux[1], s.handle, s.len, s.op_flags, s.opcode}; }
    bool operator==(const TimedCall&) const = default;
};

struct Task {
    hal::TaskContext ctx;
    uint32_t slot;           // index in g_tasks
    kern::CpuSet cpus;       // CPUs it may use, never empty for a live task
    hal::AspaceId aspace;
    FdTable fds;
    uint32_t ns; // entry of g_namespaces, 0 = only the global binds
    kern::PageArray owned;
    hal::VirtAddr pinned_ring_va;
    abi::IoRing* pinned_ring_ptr;
    char name[16];
    // Runtime-sized per-task strings (released by release_task_strings()):
    // args: packed NUL-terminated argv strings (argv[0] first, may be empty),
    // env: whitespace-separated KEY=VAL text, cwd: normalized absolute path.
    kern::ByteBuf args;
    bool reserve_stdio;
    kern::ByteBuf env;
    kern::ByteBuf cwd;
    uint32_t id;
    uint32_t pid;        // id of the process; its leader has it as id
    uint32_t parent_tid;
    uint32_t caps;
    uint16_t uid;
    uint16_t gid;
    uint32_t exit_code;
    uint32_t exit_signal; // that ended the process, 0 = kExit
    uint32_t id_round;    // g_id_round when it got its id
    uint32_t pollers;     // as in Readiness, for its end
    int32_t blocked_svc_idx;
    uint32_t blocked_req_id;
    uint32_t blocked_req_owner;
    int32_t blocked_wait_tid;
    int32_t blocked_irq;
    kern::Vec<uint32_t> irqs; // it has claimed
    int32_t blocked_pipe_idx;
    uint8_t blocked_pipe_dir; // 1 = read, 2 = write
    uint32_t blocked_space_svc1; // service + 1 whose full queue holds a request back, 0 = none
    bool blocked_needs_reply;
    uint64_t blocked_deadline;
    uint64_t give_up_at; // end of the wait for a reply, also when the server still works
    uint64_t working_at; // when this server last said so (kReplyWorking), 0 = never
    bool blocked_xcore;
    bool pending_ipc_done;
    int32_t pending_ipc_status;
    uint32_t pending_ipc_flags;
    uint32_t cqe_flags;
    uint16_t pending_ipc_svc;
    uint8_t pending_ipc_op;
    uint32_t pending_open_flags, pending_open_epoch;
    uint32_t pending_path_shm;
    int32_t chain_fd_plus1;
    int32_t chain_err;
    bool chain_failed;
    static constexpr size_t kMaxIpcBatch = 8;
    uint32_t batch_req_ids[kMaxIpcBatch];
    int32_t batch_results[kMaxIpcBatch];
    uint8_t batch_count;
    uint8_t batch_done;
    bool batch_ready;
    hal::VirtAddr code_lo, code_hi; // executable image span, for fault backtraces
    // The leader of a process has its state for all threads (process_of()): vm, owned, fds, args, env, cwd, ns,
    // signal handlers, alarm, exit code; also services, shared memory and devices belong to it.
    kern::VmMap vm;
    uint32_t vm_slot;      // the leader
    uint32_t threads;      // of this process, apart from its leader
    uint32_t thread_first; // slot + 1
    uint32_t thread_next, thread_prev;
    uint32_t page_changes;     // of the leader: page faults resolved, pages made read-only
    uint32_t raced_changes;    // page_changes and page of the last fault that found the page in order
    hal::VirtAddr raced_page;
    bool exiting;          // leader of a process that ends once no CPU runs one of its threads
    bool ending;           // never runs user code again
    uint32_t id_next; // slot + 1 of the next task in the id hash
    bool id_linked;
    uint64_t sleep_until;
    TimedCall sleep_call; // that set sleep_until
    bool sleep_lazy;      // sleep_until waits for a CPU that has work
    uint64_t alarm_at;
    hal::VirtAddr sig_handlers[32];
    hal::VirtAddr sig_stack_top;
    uint32_t pending_sig_mask;
    bool in_signal;
    uint32_t held_file; // entry of g_open_files whose position it holds; signals wait
    hal::TaskContext saved_sig_ctx;
    uint64_t saved_sleep_until;     // of the call that the signal interrupted
    TimedCall saved_sleep_call;
    bool saved_sleep_lazy;
    uint32_t cpu_ticks;
    uint32_t child_cpu_ticks; // waited-for descendants, as POSIX counts them for the parent
    uint32_t syscalls;
    uint32_t switches;
    int8_t nice;
    uint8_t rt_prio; // 0 = nice scheduling; 1..8 = RT FIFO priority, 8 highest
    uint8_t time_slice;
    bool computes; // a timer tick has passed since it last waited
    bool woke;     // it has made another task ready since it last waited
    int8_t hands_over; // how often it waited soon after that, below 0 after it went on running instead
    uint8_t ran_on;    // how often it did, up to kMaxRanOn
    uint32_t held_by;  // CPU + 1 that keeps it for itself (PerCpu::held), 0 without one
    int32_t running_on_cpu;
    uint32_t last_cpu;
    hal::VirtAddr blocked_futex_va; // in shared memory offset | 1, 0 = none
    uint32_t blocked_futex_shm;     // object of a futex in shared memory, else 0
    bool is_server;
    bool is_thread;
    TaskState state;
    void set_state(TaskState s); // the only writer of state
    void set_nice(int8_t value);
    void set_rt_prio(uint8_t value);
    void enqueue_ready();
    uint8_t ready_level; // index in g_ready + 1 while runnable
    uint64_t poll_until;   // end of the kPoll in progress, 0 = none
    bool poll_interrupted; // a signal handler ran during it
    uint32_t poll_waits;   // first entry of g_poll_waits + 1
    void wait_on(WaitOn kind, uint64_t id); // blocks until for_waiters(kind, id) wakes it or its state changes
    WaitOn wait_kind;
    uint64_t wait_id;
    uint32_t wait_next, wait_prev; // slot + 1, in the wait list
    // Job control and the debugger are independent of the wait reason. A concurrent
    // syscall or IPC reply can change state while the task remains stopped.
    uint8_t stopped; // kStop bits
    void set_stop(uint8_t why, bool on);
    uint32_t debug;               // of the leader: entry of g_debug_targets + 1, 0 = not debugged
    abi::DebugEvent debug_event;  // the debugger has to hear of, kind 0 = none
    bool runnable() const { return state == TaskState::kRunnable && !stopped; }
    char status_char() const {
        if (state == TaskState::kExited) return 'Z';
        if (stopped) return 'T';
        if (state == TaskState::kRunnable) return 'R';
        return state == TaskState::kBlocked ? 'B' : '?';
    }
};

// Grows in chunks that never move, so references stay valid and CPUs may look at tasks without the kern lock.
class TaskTable {
    static constexpr size_t kChunk = 8;
    Task** chunks_ = nullptr;
    size_t count_ = 0, limit_ = 0, cpu_words_ = 0;

public:
    Task& operator[](size_t i) { return chunks_[i / kChunk][i % kChunk]; }
    size_t limit() const { return limit_; }
    bool init(size_t limit, uint32_t cpus);
    bool grow();
};
TaskTable g_tasks;
kern::TaskSet g_timed;       // slots that may have a timeout, an alarm or a sleep
kern::TaskSet g_woken;       // tasks that have finished waiting and not run since: they go first, once
kern::TaskSet g_to_place;    // tasks that became ready: an idle CPU is woken for those nobody has taken when the lock is released
bool g_place_due = false;    // g_to_place has members (kern lock held)
kern::TaskSet g_unreclaimed; // slots of exited processes that still have their memory
kern::TaskSet g_in_state[5]; // slots by TaskState, written by set_state() under the kern lock

// Runnable tasks by priority. A set bit in g_ready_levels may be stale, a clear one is not.
// Levels 0..7 are real-time priorities 8..1 (RT preempts nice scheduling), followed by nice -20..19.
constexpr int kRtPriLevels = 8;
constexpr int kNiceMin = -20, kNiceLevels = 40;
constexpr int kSchedLevels = kRtPriLevels + kNiceLevels;
static_assert(kSchedLevels <= 64, "g_ready_levels has one bit per level");
kern::TaskSet g_ready[kSchedLevels];
uint64_t g_ready_levels = 0;

const kern::TaskSet& tasks_in(TaskState s) { return g_in_state[static_cast<size_t>(s)]; }

// Lists of waiting tasks by kind and id, first come first served.
struct WaitList {
    uint32_t first, last; // slot + 1
};
WaitList* g_waits = nullptr;
uint32_t g_wait_mask = 0;

WaitList& wait_list(WaitOn kind, uint64_t id) {
    const uint64_t h = (id ^ (id >> 32)) * 0x9E3779B97F4A7C15ULL + static_cast<uint64_t>(kind) * 0xC2B2AE3D27D4EB4FULL;
    return g_waits[static_cast<uint32_t>(h >> 32) & g_wait_mask];
}

constexpr uint16_t kPollAny = 0xFFFF;

// One object a blocked task polls. The entries last until the task leaves its wait for any reason.
struct PollWait {
    uint32_t* head;        // of the object's list, nullptr = free
    uint32_t task, events;
    uint32_t next, prev;   // entry + 1, in the list
    uint32_t next_of_task; // entry + 1; of a free one the next free one
};
kern::Table<PollWait> g_poll_waits;
uint32_t g_poll_waits_free = 0; // entry + 1

// Has to be undone by end_poll_waits() unless the task blocks.
bool add_poll_wait(Task& t, uint32_t& head, uint16_t events) {
    if (g_poll_waits_free == 0) {
        const size_t first = g_poll_waits.size();
        if (!g_poll_waits.reserve(first + 1u)) return false;
        for (size_t i = g_poll_waits.size(); i > first; --i) {
            g_poll_waits[i - 1u].next_of_task = g_poll_waits_free;
            g_poll_waits_free = static_cast<uint32_t>(i);
        }
    }
    const uint32_t at = g_poll_waits_free;
    PollWait& w = g_poll_waits[at - 1u];
    g_poll_waits_free = w.next_of_task;
    w = PollWait{&head, t.slot, events, head, 0, t.poll_waits};
    if (head) g_poll_waits[head - 1u].prev = at;
    head = t.poll_waits = at;
    return true;
}

void end_poll_waits(Task& t) {
    while (const uint32_t at = t.poll_waits) {
        PollWait& w = g_poll_waits[at - 1u];
        (w.prev ? g_poll_waits[w.prev - 1u].next : *w.head) = w.next;
        if (w.next) g_poll_waits[w.next - 1u].prev = w.prev;
        t.poll_waits = w.next_of_task;
        w = PollWait{nullptr, 0, 0, 0, 0, g_poll_waits_free};
        g_poll_waits_free = at;
    }
}

void kick_idle_cpu_for(size_t task_idx);

// Wakes the tasks that poll for one of the events; they look again.
void wake_pollers(uint32_t& head, uint16_t events) {
    for (uint32_t at = head; at != 0;) {
        const PollWait& w = g_poll_waits[at - 1u];
        const uint32_t slot = w.task;
        const bool wanted = (w.events & events) != 0;
        at = w.next;
        if (!wanted) continue;
        while (at != 0 && g_poll_waits[at - 1u].task == slot) at = g_poll_waits[at - 1u].next;
        g_tasks[slot].set_state(TaskState::kRunnable);
        kick_idle_cpu_for(slot);
    }
}

void Task::set_state(TaskState s) {
    if (ending && (s == TaskState::kRunnable || s == TaskState::kBlocked)) return;
    if (poll_waits != 0 && s != TaskState::kBlocked) end_poll_waits(*this);
    if (wait_kind != WaitOn::kNothing) {
        WaitList& l = wait_list(wait_kind, wait_id);
        (wait_prev ? g_tasks[wait_prev - 1u].wait_next : l.first) = wait_next;
        (wait_next ? g_tasks[wait_next - 1u].wait_prev : l.last) = wait_prev;
        wait_kind = WaitOn::kNothing;
    }
    if (s == state) return;
    // A wait that ended before the CPU was given up is no wakeup.
    if (s == TaskState::kRunnable && state == TaskState::kBlocked && running_on_cpu == -1 && !stopped) g_woken.set(slot);
    else g_woken.clear(slot);
    g_in_state[static_cast<size_t>(state)].clear(slot);
    __atomic_store_n(reinterpret_cast<uint8_t*>(&state), static_cast<uint8_t>(s), __ATOMIC_RELEASE);
    g_in_state[static_cast<size_t>(s)].set(slot);
    if (s == TaskState::kExited) g_unreclaimed.set(slot);
    if (ready_level != 0) g_ready[ready_level - 1u].clear(slot);
    ready_level = 0;
    if (s == TaskState::kRunnable) enqueue_ready();
}

void Task::set_stop(uint8_t why, bool on) {
    __atomic_store_n(&stopped, static_cast<uint8_t>(on ? stopped | why : stopped & ~why), __ATOMIC_RELEASE);
    if (stopped) g_woken.clear(slot);
}

void Task::enqueue_ready() {
    const auto level = static_cast<uint32_t>(
        rt_prio != 0 ? (kRtPriLevels - rt_prio) : (kRtPriLevels + nice - kNiceMin));
    ready_level = static_cast<uint8_t>(level + 1u);
    g_ready[level].set(slot);
    g_ready_levels |= 1ULL << level;
}

void Task::set_nice(int8_t value) {
    nice = value;
    if (ready_level == 0) return;
    g_ready[ready_level - 1u].clear(slot);
    enqueue_ready();
}

void Task::set_rt_prio(uint8_t value) {
    rt_prio = value;
    if (ready_level == 0) return;
    g_ready[ready_level - 1u].clear(slot);
    enqueue_ready();
}

void Task::wait_on(WaitOn kind, uint64_t id) {
    set_state(TaskState::kBlocked);
    if (ending) return;
    WaitList& l = wait_list(kind, id);
    wait_kind = kind;
    wait_id = id;
    wait_next = 0;
    wait_prev = l.last;
    (l.last ? g_tasks[l.last - 1u].wait_next : l.first) = slot + 1u;
    l.last = slot + 1u;
}

// Calls fn for each waiting task until it returns false; fn may wake the task it gets, but no other.
template <typename Fn>
void for_waiters(WaitOn kind, uint64_t id, Fn fn) {
    for (uint32_t at = wait_list(kind, id).first; at != 0;) {
        Task& t = g_tasks[at - 1u];
        at = t.wait_next;
        if (t.wait_kind == kind && t.wait_id == id && !fn(t)) return;
    }
}

// The task holding the state of t's process: t itself, or the leader of a thread.
Task& process_of(Task* t) { return t->is_thread ? g_tasks[t->vm_slot] : *t; }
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
    --leader.threads;
    thread.is_thread = false;
}

// Calls fn for the threads of a process apart from its leader; fn may end the one it gets.
template <typename Fn>
void for_threads(Task& leader, Fn fn) {
    for (uint32_t at = leader.thread_first; at != 0;) {
        Task& t = g_tasks[at - 1u];
        at = t.thread_next;
        fn(t);
    }
}

// Frees the runtime-sized argv/env/cwd storage of a task slot.
kern::Table<Namespace> g_namespaces; // the first one holds the global binds
size_t g_bind_limit = 64;            // per namespace, set from the memory size

void free_bind(PathBind& b) {
    b.alias.release();
    b.target.release();
}

void drop_ns(Task& t) {
    if (t.ns == 0) return;
    Namespace& ns = g_namespaces[t.ns];
    t.ns = 0;
    if (--ns.refs != 0) return;
    for (PathBind& b : ns.binds) free_bind(b);
    ns.binds.release();
    ns.isolated = false;
}

void share_ns(Task& dst, const Task* src) {
    drop_ns(dst);
    if (!src || process_of(src).ns == 0) return;
    dst.ns = process_of(src).ns;
    ++g_namespaces[dst.ns].refs;
}

// Sets or replaces a bind; a null target hides the path.
bool add_bind(Namespace& ns, const char* alias, size_t alias_len, const char* target, size_t target_len) {
    PathBind* b = ns.find(alias, alias_len);
    if (b) {
        if (target && !b->target.assign(target, target_len)) return false;
        b->hidden = target == nullptr;
        return true;
    }
    if (ns.binds.size() >= g_bind_limit) return false;
    PathBind n{};
    n.hidden = target == nullptr;
    if (!n.alias.assign(alias, alias_len) || (target && !n.target.assign(target, target_len)) || !ns.binds.push_back(n)) {
        free_bind(n);
        return false;
    }
    return true;
}

bool copy_binds(Namespace& dst, const Namespace& src) {
    for (const PathBind& b : src.binds) {
        if (dst.find(b.alias.data(), b.alias.size())) continue;
        if (!add_bind(dst, b.alias.data(), b.alias.size(), b.hidden ? nullptr : b.target.data(), b.target.size())) return false;
    }
    return true;
}

// The task's namespace for a change, nullptr without memory.
Namespace* own_ns(Task& t) {
    if (t.ns != 0 && g_namespaces[t.ns].refs == 1) return &g_namespaces[t.ns];
    size_t i = 1;
    while (i < g_namespaces.size() && g_namespaces[i].refs != 0) ++i;
    if (!g_namespaces.reserve(i + 1u)) return nullptr;
    Namespace& ns = g_namespaces[i];
    const uint32_t old = t.ns;
    ns.refs = 1;
    ns.isolated = old != 0 && g_namespaces[old].isolated;
    t.ns = static_cast<uint32_t>(i);
    if (old != 0 && !copy_binds(ns, g_namespaces[old])) {
        drop_ns(t);
        t.ns = old;
        return nullptr;
    }
    if (old != 0) --g_namespaces[old].refs;
    return &ns;
}

void release_task_strings(Task& t) {
    drop_ns(t);
    t.args.release();
    t.env.release();
    t.cwd.release();
}

// RLIMIT_STACK-style user stack reservation: Linux's 8 MiB default where the
// per-process VA window is large, at most 1/16 of the window on small ones.
// Only the argv/env frame is mapped eagerly; the rest faults in on demand.
size_t user_stack_reserve() {
    constexpr size_t kDefault = 8u * 1024u * 1024u;
    const size_t page = g_boot->page_size;
    size_t r = static_cast<size_t>(g_boot->user_vsize >> 4);
    if (r > kDefault) r = kDefault;
    r &= ~(page - 1u);
    return r < 16u * page ? 16u * page : r;
}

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

struct alignas(64) PerCpu {
    volatile uint32_t need_resched = 0; // in a cache line of its own, a sleeping CPU may watch it
    volatile uint32_t watching = 0;     // it does: a write wakes it, no IPI needed
    alignas(64) size_t current_idx = kNoTask;
    size_t robin_idx = kNoTask; // the last task pick_ready() chose
    uint32_t switches = 0;
    uint32_t ticks = 0;
    uint32_t syscalls = 0;
    uint32_t ipi_count = 0;
    uint32_t tlb_flushes = 0;
    volatile uint32_t online = 0;
    volatile uint32_t idle = 0; // waiting in schedule_next(); g_idle_cpus also drops CPUs already chosen for a task
    volatile uint32_t tlb_req = 0; // flushes asked for, tlb_ack follows it
    volatile uint32_t tlb_ack = 0;
    uint64_t tick_deadline = 0;
    uint64_t timer_at = 0;         // what the timer is set for
    size_t held = kNoTask;         // ready task kept for this CPU, whose task is about to wait
    uint64_t hold_at = 0;          // next look at it, 0 without one
    bool held_seen = false;        // the last look has found it already
    bool ticking = false;          // the timer is set for the next tick
    uint64_t idle_since = 0;       // timer_now() at the first sleep of this idle period, 0 before it
    uint64_t idle_until = 0;       // and at the end of the last one
    uint64_t idle_time = 0;        // of the finished idle periods
    uint64_t idle_brief = 0;       // of them, the ones shorter than g_brief_idle that ended with a task to run
    uint32_t wakeups = 0;          // from idle, also without work
    uint32_t empty_wakeups = 0;    // the CPU looked for a task and found none
    uint32_t smt_next = 0;         // ring of the online threads of this core
    InterCoreRing to_cpu{};
    uint32_t reply_val = 0;
    volatile uint32_t reply_seq = 0;
    hal::CpuTopology topo{};
    // HAL CPU register read executed on this CPU for a requester on another CPU.
    volatile uint32_t reg_req_seq = 0;
    volatile uint32_t reg_ack_seq = 0;
    uint32_t reg_num = 0;
    bool reg_write = false;
    int32_t reg_rc = 0;
    uint64_t reg_val = 0;
};
PerCpu g_boot_per_cpu{};
PerCpu* g_per_cpu = &g_boot_per_cpu; // g_cpu_limit entries once init_per_cpu() ran
uint32_t g_cpu_limit = 1u;
uint32_t g_online_cpu_count = 1u;
kern::CpuSet g_idle_cpus;            // of these, the ones waiting for work
kern::CpuSet g_scratch_cpus;         // set under construction (kern lock held)

const kern::CpuSet& affinity(const Task& t) { return t.cpus; }
kern::CpuSet& affinity(Task& t) { return t.cpus; }

// Emits a set as one hexadecimal number, CPU 0 in the lowest bit.
template <typename Put>
void cpuset_hex(const kern::CpuSet& set, Put put) {
    put('0'), put('x');
    bool started = false;
    for (size_t i = (g_cpu_limit + 31u) / 32u; i-- > 0;) {
        for (int shift = 28; shift >= 0; shift -= 4) {
            const uint32_t d = (set.bits32(i) >> shift) & 0xFu;
            if (d == 0 && !started && (i != 0 || shift != 0)) continue;
            started = true;
            put("0123456789abcdef"[d]);
        }
    }
}

void inherit_affinity(Task& t, const Task* parent) { affinity(t).assign(parent ? affinity(*parent) : g_online_cpus); }
uint32_t g_tlb_shootdowns = 0u;

// /proc/perf PC sampling: "on [samples]" arms it, each tick then records the interrupted task's user PC (the
// syscall entry while in the kernel) and its caller, and reads report the most frequent PCs and PC/caller pairs.
struct PcSample {
    uint32_t task;
    hal::Word pc, caller;
};
constexpr size_t kPcDefaultSamples = 1u << 16;
kern::Vec<PcSample> g_pc_ring; // reallocated only while sampling is off and no tick uses it
uint32_t g_pc_pos = 0u, g_pc_users = 0u;
bool g_pc_on = false;

// Return address of the frame at fp: one word above the frame pointer, one below it on RISC-V; 0 where the
// frame layout is not a fixed fp chain. The HAL copy walks the page tables and never faults.
hal::Word pc_caller(hal::Word fp) {
#if defined(__i386__) || defined(__x86_64__) || defined(__aarch64__)
    const hal::Word at = fp + sizeof(hal::Word);
#elif defined(__riscv)
    const hal::Word at = fp - sizeof(hal::Word);
#else
    const hal::Word at = 0;
#endif
    hal::Word ra = 0;
    if (!fp || !at || !g_hal->copy_from_user(&ra, static_cast<hal::VirtAddr>(at), sizeof(ra))) return 0;
    return ra;
}

inline hal::CpuId current_cpu() {
    if (!g_hal || !g_hal->cpu_id) return 0u;
    const hal::CpuId id = g_hal->cpu_id();
    return (id < g_cpu_limit) ? id : 0u;
}

// Answers requests of other CPUs; lock-free like the register read below.
inline void service_mailbox(hal::CpuId cpu_id) {
    if (g_hal->reboot_poll) g_hal->reboot_poll();
    PerCpu& pc = g_per_cpu[cpu_id];
    InterCoreMsg msg{};
    while (pc.to_cpu.pop(msg)) {
        if (msg.kind == 1) { // kPing
            pc.reply_val = msg.payload + 1u;
        } else if (msg.kind == 3) { // kRemoteRead
            pc.reply_val = __atomic_add_fetch(&g_core1_remote_reads, 1u, __ATOMIC_RELAXED);
        } else {
            continue;
        }
        __atomic_store_n(&pc.reply_seq, pc.reply_seq + 1u, __ATOMIC_RELEASE);
    }
}

// Answers a pending cross-CPU register read; lock-free, safe from IPI and lock-spin context.
inline void service_cpu_reg_request(hal::CpuId cpu_id) {
    PerCpu& pc = g_per_cpu[cpu_id];
    const uint32_t req = __atomic_load_n(&pc.reg_req_seq, __ATOMIC_ACQUIRE);
    if (req == __atomic_load_n(&pc.reg_ack_seq, __ATOMIC_RELAXED)) return;
    uint64_t v = pc.reg_val;
    pc.reg_rc = pc.reg_write ? g_hal->cpu_reg_write(pc.reg_num, v) : g_hal->cpu_reg_read(pc.reg_num, &v);
    pc.reg_val = v;
    __atomic_store_n(&pc.reg_ack_seq, req, __ATOMIC_RELEASE);
}

inline void service_pending_tlb_shootdown(hal::CpuId cpu_id) {
    PerCpu& pc = g_per_cpu[cpu_id];
    const uint32_t req = __atomic_load_n(&pc.tlb_req, __ATOMIC_ACQUIRE);
    if (req == __atomic_load_n(&pc.tlb_ack, __ATOMIC_RELAXED)) return;
    __atomic_fetch_add(&pc.tlb_flushes, 1u, __ATOMIC_RELAXED);
    const size_t cur_idx = __atomic_load_n(&pc.current_idx, __ATOMIC_ACQUIRE);
    g_hal->aspace_switch(0);
    if (cur_idx < kNoTask) {
        const hal::AspaceId as = __atomic_load_n(&g_tasks[cur_idx].aspace, __ATOMIC_ACQUIRE);
        if (as != hal::kInvalidAspace) g_hal->aspace_switch(as);
    }
    __atomic_store_n(&pc.tlb_ack, req, __ATOMIC_RELEASE);
}

inline void kern_lock_acquire() {
    const hal::CpuId cpu = current_cpu();
    g_kern_lock.lock_polling([cpu]() {
        service_pending_tlb_shootdown(cpu);
        service_cpu_reg_request(cpu);
        service_mailbox(cpu);
    }, &g_kern_lock_spins);
}

void place_ready_tasks();

inline void kern_lock_release() {
    if (g_place_due) place_ready_tasks();
    g_kern_lock.unlock();
}

class KernLockGuard {
public:
    KernLockGuard() { kern_lock_acquire(); }
    ~KernLockGuard() { kern_lock_release(); }
    KernLockGuard(const KernLockGuard&) = delete;
    KernLockGuard& operator=(const KernLockGuard&) = delete;
};

void kcons_kick_locked();

inline void klog_emit_unlocked_kern(const KlogBuf& buf) {
    if (__atomic_load_n(&g_smp_sched_ready, __ATOMIC_ACQUIRE) != 0u) {
        kern_lock_release();
        kwrite_buf(buf.data, buf.len);
        kern_lock_acquire();
    } else {
        kwrite_buf(buf.data, buf.len);
    }
    kcons_kick_locked();
}

// Maps a page whose content is new. No CPU fetches what the frame held before, or what is still in a data cache.
bool map_filled_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    if ((flags & hal::kMapExec) && g_hal->icache_sync) g_hal->icache_sync(pa, g_boot->page_size);
    return g_hal->aspace_map_page(aspace, va, pa, flags);
}

// Makes the CPUs running aspace drop its stale translations and waits for them (kern lock held). The others
// need no interrupt: the HAL flushes a changed address space when they load it.
void tlb_shootdown_broadcast(uint32_t aspace) {
#if defined(__aarch64__)
    (void)aspace;
    return; // ARM64 tlbi *is already broadcasts across all inner-shareable cores in hardware.
#else
    if (g_online_cpu_count <= 1u || !g_hal || !g_hal->ipi_send) return;
    const hal::CpuId me = current_cpu();
    bool sent = false;
    g_online_cpus.for_each([&](uint32_t c) {
        if (c == me) return;
        PerCpu& pc = g_per_cpu[c];
        const size_t idx = __atomic_load_n(&pc.current_idx, __ATOMIC_ACQUIRE);
        if (idx >= kNoTask || __atomic_load_n(&g_tasks[idx].aspace, __ATOMIC_ACQUIRE) != aspace) return;
        __atomic_fetch_add(&pc.tlb_req, 1u, __ATOMIC_ACQ_REL);
        g_hal->ipi_send(c);
        sent = true;
    });
    if (!sent) return;
    __atomic_fetch_add(&g_tlb_shootdowns, 1u, __ATOMIC_RELAXED);
    // Freed pages may be reused right after this: never continue before every CPU answered.
    constexpr uint32_t kResendSpins = 500000u;
    g_online_cpus.for_each([&](uint32_t c) {
        if (c == me) return;
        PerCpu& pc = g_per_cpu[c];
        const uint32_t want = __atomic_load_n(&pc.tlb_req, __ATOMIC_ACQUIRE);
        uint32_t spins = 0, resent = 0;
        while (static_cast<int32_t>(__atomic_load_n(&pc.tlb_ack, __ATOMIC_ACQUIRE) - want) < 0) {
            service_pending_tlb_shootdown(me);
            kern::cpu_relax();
            if (++spins < kResendSpins) continue;
            spins = 0;
            g_hal->ipi_send(c);
            if (++resent == 100u) {
                KlogBuf log;
                log.puts("[smp] cpu");
                log.put_uint(c);
                log.puts(" does not answer a TLB flush\n");
                kwrite_buf(log.data, log.len);
            }
        }
    });
#endif
}
// Growable endpoint table; chunks never move, so references stay valid while other servers register.
class ServiceTable {
    static constexpr size_t kChunk = 16, kLimit = 0x10000; // endpoint numbers have 16 bits in FdEntry and IpcMsg
    kern::Vec<ServiceEndpoint*> chunks_;

public:
    size_t size() const { return chunks_.size() * kChunk; }
    ServiceEndpoint& operator[](size_t i) { return chunks_[i / kChunk][i % kChunk]; }
    bool grow() {
        constexpr size_t kPages = (kChunk * sizeof(ServiceEndpoint) + kern::Pmm::kPageSize - 1u) / kern::Pmm::kPageSize;
        if (size() >= kLimit || !chunks_.reserve(chunks_.size() + 1u)) return false;
        const hal::PhysAddr pa = g_pmm.alloc_contiguous(kPages);
        if (pa == 0) return false;
        if (pa + kPages * kern::Pmm::kPageSize - 1u > ~uintptr_t{0}) {
            g_pmm.free_contiguous(pa, kPages);
            return false;
        }
        auto* chunk = reinterpret_cast<ServiceEndpoint*>(kern::PageHeap::direct_base + static_cast<uintptr_t>(pa));
        __builtin_memset(chunk, 0, kPages * kern::Pmm::kPageSize);
        for (size_t i = 0; i < kChunk; ++i) chunk[i].last_client_slot = kNoTask;
        return chunks_.push_back(chunk) != nullptr;
    }
};
ServiceTable g_services;

// The server of a descriptor, nullptr for other kinds and once the server ended, also when another took its endpoint.
ServiceEndpoint* service_of(const FdEntry& fd) {
    if (fd.kind != FdKind::kService || fd.service_idx >= g_services.size()) return nullptr;
    ServiceEndpoint& svc = g_services[fd.service_idx];
    return svc.active && svc.epoch == fd.epoch ? &svc : nullptr;
}

// An operation on a descriptor without a server: kErrReset when another one took the endpoint
int32_t no_service(const FdEntry& fd) {
    return fd.kind == FdKind::kService && fd.service_idx < g_services.size() && g_services[fd.service_idx].epoch != fd.epoch
               ? abi::kErrReset : abi::kErrInval;
}

// Bit n is set while any endpoint i with i % 64 == n has queued messages; RecvAny visits only those.
uint64_t g_ready_services = 0;

void service_drained(size_t idx) {
    for (size_t i = idx % 64; i < g_services.size(); i += 64) {
        if (g_services[i].active && g_services[i].head != g_services[i].tail) return;
    }
    g_ready_services &= ~(1ULL << (idx % 64));
}


// Pipes by number. Their buffers may take an eighth of the RAM; past half of that new ones get a single page.
kern::Table<Pipe> g_pipes;
size_t g_pipe_free_from = 0; // none free below
size_t g_pipe_pages = 0, g_pipe_page_limit = 0;

Pipe* active_pipe(uint32_t idx) { return idx < g_pipes.size() && g_pipes[idx].active ? &g_pipes[idx] : nullptr; }
size_t g_task_count = 0; // slots used so far

// Slot for a new task, kNoTask at the limit or without memory. It stays free until set_state().
size_t free_task_slot() {
    size_t slot = tasks_in(TaskState::kUnused).next(0);
    if (slot == kern::TaskSet::kNone && g_tasks.grow()) slot = tasks_in(TaskState::kUnused).next(0);
    if (slot == kern::TaskSet::kNone) return kNoTask;
    if (slot >= g_task_count) __atomic_store_n(&g_task_count, slot + 1u, __ATOMIC_RELEASE);
    return slot;
}
bool g_seen_client_task = false;
// Ids fit the 24 bits a program gets at its start; they are used again after the last one.
constexpr uint32_t kTaskIdMax = 0xFFFFFFu, kTaskIdRestart = 256u;
uint32_t g_next_task_id = 0;
uint32_t g_id_round = 0; // how often the ids have started over
uint32_t* g_id_heads = nullptr; // slot + 1 of the first task by id, chained by Task::id_next
uint32_t g_id_mask = 0;
Task* find_task_by_id(uint32_t id);

void set_task_id(Task& t, uint32_t id) {
    if (t.id_linked) {
        uint32_t* at = &g_id_heads[t.id & g_id_mask];
        while (*at != t.slot + 1u) at = &g_tasks[*at - 1u].id_next;
        *at = t.id_next;
    }
    t.id = t.pid = id;
    t.id_round = g_id_round;
    t.exiting = t.ending = false;
    t.id_next = g_id_heads[id & g_id_mask];
    g_id_heads[id & g_id_mask] = t.slot + 1u;
    t.id_linked = true;
}

uint32_t new_task_id() {
    for (;;) {
        if (g_next_task_id > kTaskIdMax) g_next_task_id = kTaskIdRestart, ++g_id_round;
        const uint32_t id = g_next_task_id++;
        if (!find_task_by_id(id)) return id;
    }
}
uint32_t g_context_switches = 0;
uint32_t g_next_req_id = 1;

// Task that sent a recent request, so a reply finds it without a scan. Newer requests replace older entries.
struct ReqSender {
    uint32_t req_id, slot;
};
ReqSender* g_req_senders = nullptr; // power of two entries
uint32_t g_req_sender_mask = 0;
uint32_t g_ipc_replies = 0;

inline size_t& current_idx_ref() {
    return g_per_cpu[current_cpu()].current_idx;
}

// Slot of the running process, which owns services and shared memory.
inline size_t process_idx() {
    const size_t idx = current_idx_ref();
    return idx < kNoTask ? process_of(&g_tasks[idx]).slot : idx;
}

inline Task* current_task() {
    const size_t idx = g_per_cpu[current_cpu()].current_idx;
    return (idx < g_task_count) ? &g_tasks[idx] : nullptr;
}

enum class PageFault : uint8_t { kResolved, kRefused, kNoPage };
PageFault fault_user_page(Task* t, hal::VirtAddr page_va, bool for_write);
bool fault_user_range(Task* t, hal::VirtAddr va, size_t len, bool for_write);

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

inline bool same_package(uint32_t a, uint32_t b) { return g_per_cpu[a].topo.package == g_per_cpu[b].topo.package; }

// True when no thread of c's core runs anything.
bool core_idle(uint32_t c) {
    uint32_t s = c;
    do {
        if (!g_idle_cpus.test(s)) return false;
        s = g_per_cpu[s].smt_next;
    } while (s != c);
    return true;
}

// Idle CPU for a task: an idle core before the idle sibling of a busy thread, and the CPU it last ran on, then
// its package, before others of the same kind. kNone when all allowed CPUs are busy.
uint32_t pick_idle_cpu(const Task& t, bool whole_core_only = false) {
    const kern::CpuSet& allowed = affinity(t);
    const uint32_t last = t.last_cpu;
    const bool last_ok = g_idle_cpus.test(last) && allowed.test(last);
    if (last_ok && core_idle(last)) return last;
    uint32_t core = kern::CpuSet::kNone, near_thread = core, thread = core;
    kern::CpuSet::for_each_common(g_idle_cpus, allowed, [&](uint32_t c) {
        const bool near = same_package(c, last);
        if (core_idle(c)) {
            if (near || core == kern::CpuSet::kNone) core = c;
            return near;
        }
        uint32_t& slot = near ? near_thread : thread;
        if (slot == kern::CpuSet::kNone) slot = c;
        return false;
    });
    if (core != kern::CpuSet::kNone || whole_core_only) return core;
    if (last_ok) return last;
    return near_thread != kern::CpuSet::kNone ? near_thread : thread;
}

// Makes CPU c look for work.
void kick_cpu(uint32_t c) {
    __atomic_store_n(&g_per_cpu[c].need_resched, 1u, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&g_per_cpu[c].watching, __ATOMIC_SEQ_CST) == 0u) g_hal->ipi_send(c);
}

// A caller often blocks next and gives its own CPU to the task, so the choice waits until the lock is released.
void kick_idle_cpu_for(size_t task_idx) {
    if (g_online_cpu_count <= 1u || !g_hal || !g_hal->ipi_send || task_idx >= g_task_count) return;
    g_to_place.set(static_cast<uint32_t>(task_idx));
    g_place_due = true;
}

inline bool outranks(const Task& a, const Task& b); // defined below with the slice helpers

void wake_cpu_for(const Task& t) {
    if (!t.runnable() || t.running_on_cpu >= 0) return;
    const uint32_t c = pick_idle_cpu(t);
    if (c != kern::CpuSet::kNone) {
        g_idle_cpus.clear(c); // claimed: the next wakeup looks elsewhere
        kick_cpu(c);
        return;
    }
    if (t.rt_prio != 0) {
        // An RT task ready on a busy CPU preempts a lower-priority task there.
        for (uint32_t at = affinity(t).next(0); at != kern::CpuSet::kNone; at = affinity(t).next(at + 1u)) {
            if (!g_online_cpus.test(at)) continue;
            const size_t cur = __atomic_load_n(&g_per_cpu[at].current_idx, __ATOMIC_ACQUIRE);
            if (cur < g_task_count && outranks(t, g_tasks[cur])) {
                kick_cpu(at);
                return;
            }
        }
        return;
    }
    // If the task cannot run on our CPU (e.g. pinned to Core 1 via kSpawnCore1),
    // nudge an allowed online CPU even if it is currently busy.
    if (!affinity(t).test(current_cpu())) {
        const uint32_t busy = affinity(t).next(0);
        if (busy != kern::CpuSet::kNone) kick_cpu(busy);
    }
}

void place_ready_tasks() {
    g_place_due = false;
    for (uint32_t i = g_to_place.next(0); i != kern::TaskSet::kNone; i = g_to_place.next(i + 1u)) {
        g_to_place.clear(i);
        if (i < g_task_count) wake_cpu_for(g_tasks[i]);
    }
}

// True when a running task should leave cpu: a sibling thread is busy while a whole core it may use is idle.
bool smt_should_move(const Task& t, uint32_t cpu) {
    bool shared = false;
    for (uint32_t s = g_per_cpu[cpu].smt_next; s != cpu; s = g_per_cpu[s].smt_next) shared |= !g_idle_cpus.test(s);
    return shared && pick_idle_cpu(t, true) != kern::CpuSet::kNone;
}

// Wakes the console server for new log text (kern lock held).
void kcons_kick_locked() {
    if (!g_kcons_waiting || __atomic_load_n(&g_kcons_pending, __ATOMIC_ACQUIRE) == 0u) return;
    g_kcons_waiting = false; // an owner that is awake or waits for something else looks before its next wait
    const int32_t id = __atomic_load_n(&g_kcons_owner_id, __ATOMIC_ACQUIRE);
    for (size_t i = 0; id >= 0 && i < g_task_count; ++i) {
        Task& t = g_tasks[i];
        if (t.id != static_cast<uint32_t>(id) || t.state == TaskState::kUnused) continue;
        if (t.state == TaskState::kBlocked && t.blocked_svc_idx == -2) {
            t.set_state(TaskState::kRunnable);
            t.blocked_irq = -1;
            t.blocked_svc_idx = -1;
            t.sleep_until = 0;
            kick_idle_cpu_for(i);
        }
        break;
    }
}

inline bool task_eligible_for_cpu(size_t idx, hal::CpuId cpu) {
    if (idx >= g_task_count) return false;
    const Task& t = g_tasks[idx];
    if (!t.runnable()) return false;
    if (t.running_on_cpu != -1 && t.running_on_cpu != static_cast<int32_t>(cpu)) return false;
    if (t.held_by != 0 && t.held_by != cpu + 1u) return false;
    return affinity(t).test(cpu);
}

uint64_t load_deadline(const uint64_t& from) {
    if constexpr (sizeof(uintptr_t) == 8) return __atomic_load_n(&from, __ATOMIC_ACQUIRE);
    kern::SpinLockGuard guard(g_clock_lock);
    return from;
}

// With g_clock_lock held.
void store_deadline(uint64_t& to, uint64_t at) {
    if constexpr (sizeof(uintptr_t) == 8) __atomic_store_n(&to, at, __ATOMIC_RELEASE);
    else to = at;
}

bool has_passed(uint64_t at) { return at != 0 && g_hal->timer_now() >= at; }
bool deadline_due(const uint64_t& next = g_next_deadline) { return has_passed(load_deadline(next)); }
uint64_t reply_deadline() { return g_hal->timer_now() + static_cast<uint64_t>(kIpcReplyTimeoutTicks) * g_tick_interval; }

void await_reply(Task& t, bool limited = true) {
    t.blocked_deadline = limited ? reply_deadline() : 0;
    t.give_up_at = g_hal->timer_now() + kIpcWorkTimeoutTicks * g_tick_interval;
    note_task_deadline(t, t.blocked_deadline);
}

// A ready task that no CPU runs or keeps for itself.
bool waits_for_cpu(const Task& t) {
    return !__atomic_load_n(&t.stopped, __ATOMIC_RELAXED) && __atomic_load_n(&t.held_by, __ATOMIC_RELAXED) == 0 && __atomic_load_n(&t.running_on_cpu, __ATOMIC_ACQUIRE) == -1;
}

// Lock-free hint for an idle CPU: something to run here, a deadline, or another CPU asked for a look. May be
// stale, so the caller decides again under the kern lock.
bool idle_cpu_has_work(hal::CpuId cpu) {
    if (__atomic_load_n(&g_per_cpu[cpu].need_resched, __ATOMIC_ACQUIRE) != 0u || deadline_due()) return true;
    if (__atomic_load_n(&g_kcons_pending, __ATOMIC_ACQUIRE) != 0u && __atomic_load_n(&g_kcons_waiting, __ATOMIC_ACQUIRE)) return true;
    for (uint32_t i : tasks_in(TaskState::kRunnable)) {
        if (waits_for_cpu(g_tasks[i]) && affinity(g_tasks[i]).test(cpu)) return true;
    }
    return false;
}

bool any_pending_service_msgs() {
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && g_services[i].head != g_services[i].tail) {
            return true;
        }
    }
    return false;
}

size_t g_handoff_target = kNoTask;

void wake_service_waiters(uint32_t svc_idx) {
    g_ready_services |= 1ULL << (svc_idx % 64);
    const uint32_t owner = g_services[svc_idx].owner_task_idx;
    if (owner < g_task_count) {
        bool woken = false;
        auto wake = [&](Task& t) {
            if (woken || t.state != TaskState::kBlocked ||
                (t.blocked_svc_idx != static_cast<int32_t>(svc_idx) && t.blocked_svc_idx != -2)) return;
            t.set_state(TaskState::kRunnable);
            t.blocked_svc_idx = -1;
            t.blocked_irq = -1;
            t.sleep_until = 0;
            g_handoff_target = t.slot;
            kick_idle_cpu_for(t.slot);
            woken = true;
        };
        wake(g_tasks[owner]);
        if (!woken) for_threads(g_tasks[owner], wake);
        if (woken) return;
    }
    for_waiters(WaitOn::kService, svc_idx, [&](Task& t) {
        t.set_state(TaskState::kRunnable);
        t.blocked_svc_idx = -1;
        t.blocked_irq = -1;
        t.sleep_until = 0;
        g_handoff_target = t.slot;
        kick_idle_cpu_for(t.slot);
        return true;
    });
}

uint32_t new_req_id() {
    uint32_t id = g_next_req_id++;
    if (id == 0) id = g_next_req_id++; // 0 is no request
    g_req_senders[id & g_req_sender_mask] = ReqSender{id, static_cast<uint32_t>(current_idx_ref())};
    return id;
}

// Completes the request if task i waits for it.
int32_t alloc_fd(Task* t, FdKind kind, uint32_t service_idx, uint32_t flags, uint32_t server_fid, uint32_t epoch);

bool finish_request(size_t i, uint32_t req_id, int32_t reply_status, uint32_t caller_owner, uint32_t pass_cap = 0) {
    if (i >= g_task_count) return false;
    Task& t = g_tasks[i];
    if (t.state != TaskState::kBlocked || (caller_owner != kReqOwnerAny && t.blocked_req_owner != caller_owner)) return false;
    for (uint8_t k = 0; k < t.batch_count; ++k) {
        if (t.batch_req_ids[k] != req_id) continue;
        t.batch_results[k] = reply_status;
        t.batch_req_ids[k] = 0;
        if (++t.batch_done != t.batch_count) return true;
        t.set_state(TaskState::kRunnable);
        t.blocked_req_owner = 0;
        t.blocked_deadline = 0;
        t.batch_ready = true;
        g_handoff_target = i;
        kick_idle_cpu_for(i);
        return true;
    }
    if (t.blocked_req_id != req_id) return false;
    t.set_state(TaskState::kRunnable);
    t.blocked_req_id = 0;
    t.blocked_req_owner = 0;
    t.blocked_deadline = 0;
    t.blocked_xcore = false;
    g_handoff_target = i;
    if (t.blocked_needs_reply) {
        t.blocked_needs_reply = false;
        t.pending_ipc_done = true;
        t.pending_ipc_status = reply_status;
        t.pending_ipc_flags = 0;
        if (pass_cap != 0) {
            const int32_t nfd = alloc_fd(&t, FdKind::kCap, pass_cap, abi::kOpenCloseOnExec, 0, 0);
            if (nfd >= 0) {
                cap_retain(pass_cap);
                t.pending_ipc_flags = static_cast<uint32_t>(nfd) + 1u;
            }
        }
    }
    kick_idle_cpu_for(i);
    return true;
}

// Whether a client still waits for the answer of server `owner` to this request.
bool request_waits(uint32_t req_id, uint32_t owner) {
    const auto waits = [&](const Task& t) {
        if (t.state != TaskState::kBlocked || t.blocked_req_owner != owner) return false;
        for (uint8_t k = 0; k < t.batch_count; ++k) if (t.batch_req_ids[k] == req_id) return true;
        return t.blocked_req_id == req_id;
    };
    const ReqSender& sender = g_req_senders[req_id & g_req_sender_mask];
    if (sender.req_id == req_id) return sender.slot < g_task_count && waits(g_tasks[sender.slot]);
    for (uint32_t i : tasks_in(TaskState::kBlocked)) {
        if (waits(g_tasks[i])) return true;
    }
    return false;
}

bool send_note(uint32_t svc_idx, const ServiceNote& n);

// Opens whose task ended or stopped waiting before the answer: the server closes them again.
struct LostOpen {
    uint32_t req_id, svc_idx;
    ServiceNote close;
};
kern::Vec<LostOpen> g_lost_opens;

// The task will not take the file that it asked a server to open.
void give_up_open(Task& t) {
    if (t.pending_ipc_op != static_cast<uint8_t>(abi::OpCode::kOpen)) return;
    ServiceNote close{abi::OpCode::kClose, t.pid, 0, 0, t.uid, t.gid};
    if (t.pending_ipc_done) {
        close.fid = static_cast<uint32_t>(t.pending_ipc_status);
        if (t.pending_ipc_status > 0 && g_services[t.pending_ipc_svc].active) (void)send_note(t.pending_ipc_svc, close);
        t.pending_ipc_done = false;
    } else if (t.blocked_needs_reply && t.blocked_req_id != 0) {
        (void)g_lost_opens.push_back(LostOpen{t.blocked_req_id, t.pending_ipc_svc, close});
    }
}

void close_lost_open(uint32_t req_id, int32_t reply_status, uint32_t caller_owner) {
    for (size_t i = 0; i < g_lost_opens.size(); ++i) {
        LostOpen lost = g_lost_opens[i];
        const ServiceEndpoint& svc = g_services[lost.svc_idx];
        const uint32_t owner = svc.remote_cpu != 0 ? kReqOwnerCore1 : svc.owner_task_idx;
        if (lost.req_id != req_id || (caller_owner != kReqOwnerAny && caller_owner != owner)) continue;
        g_lost_opens.erase(i);
        lost.close.fid = static_cast<uint32_t>(reply_status);
        if (reply_status > 0) (void)send_note(lost.svc_idx, lost.close);
        return;
    }
}

void wake_req_waiters(uint32_t req_id, int32_t reply_status, uint32_t caller_owner, uint32_t pass_cap = 0) {
    if (req_id == 0) return;
    const ReqSender& sender = g_req_senders[req_id & g_req_sender_mask];
    if (sender.req_id == req_id) {
        if (finish_request(sender.slot, req_id, reply_status, caller_owner, pass_cap)) return;
    } else {
        for (uint32_t i : tasks_in(TaskState::kBlocked)) {
            if (finish_request(i, req_id, reply_status, caller_owner, pass_cap)) return;
        }
    }
    close_lost_open(req_id, reply_status, caller_owner);
}

// Wakes as many tasks as the queue has room for, all of them when the service is gone.
void wake_space_waiters(uint32_t svc_idx) {
    const ServiceEndpoint& svc = g_services[svc_idx];
    uint32_t room = svc.active ? svc.cap - svc.used() : 0xFFFFFFFFu;
    for_waiters(WaitOn::kSpace, svc_idx, [&](Task& t) {
        if (room-- == 0) return false;
        t.blocked_space_svc1 = 0;
        t.blocked_needs_reply = false;
        t.blocked_deadline = 0;
        t.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(t.slot);
        return true;
    });
}

// A request to a service whose queue is full waits until the server takes a message and is then dispatched
// again. Console output waits as long as it takes, other requests time out like a missing reply. Servers get
// kErrAgain instead: two of them waiting for each other would never continue.
int32_t wait_service_space(Task* t, uint32_t svc_idx, abi::OpCode op, bool* should_resched) {
    const ServiceEndpoint& svc = g_services[svc_idx];
    *should_resched = true;
    if (svc.owner_task_idx == process_idx() || (t->is_server && !svc.terminal)) return abi::kErrAgain;
    t->blocked_space_svc1 = svc_idx + 1u;
    t->blocked_svc_idx = -1;
    t->blocked_req_id = 0;
    if (!svc.terminal) {
        t->blocked_needs_reply = true;
        t->pending_ipc_done = false;
        t->pending_ipc_op = static_cast<uint8_t>(op);
        await_reply(*t);
    }
    t->wait_on(WaitOn::kSpace, svc_idx);
    return abi::kErrAgain;
}

void wake_pipe_waiters(uint32_t pipe_idx, uint8_t dir) {
    for_waiters(WaitOn::kPipe, pipe_idx, [&](Task& t) {
        if (dir != 0 && t.blocked_pipe_dir != dir) return true;
        t.set_state(TaskState::kRunnable);
        t.blocked_pipe_idx = -1;
        t.blocked_pipe_dir = 0;
        kick_idle_cpu_for(t.slot);
        return true;
    });
}

// Number of a new pipe with one reader and one writer, kNoPipe without memory.
constexpr uint32_t kNoPipe = 0xFFFFFFFFu;
uint32_t pipe_create() {
    size_t pages = g_pipe_pages + kPipePages <= g_pipe_page_limit / 2u ? kPipePages : 1u;
    if (g_pipe_pages + pages > g_pipe_page_limit) return kNoPipe;
    while (g_pipe_free_from < g_pipes.size() && g_pipes[g_pipe_free_from].active) ++g_pipe_free_from;
    const size_t idx = g_pipe_free_from;
    if (!g_pipes.reserve(idx + 1u)) return kNoPipe;
    Pipe p{};
    while (!(p.pa = g_pmm.alloc_contiguous(pages))) {
        if (pages == 1) return kNoPipe;
        pages /= 2;
    }
    p.buf = reinterpret_cast<uint8_t*>(kern::PageHeap::direct_base + static_cast<uintptr_t>(p.pa));
    p.cap = static_cast<uint32_t>(pages * kern::Pmm::kPageSize);
    p.read_open = p.write_open = 1;
    p.active = true;
    g_pipes[idx] = p;
    g_pipe_pages += pages;
    return static_cast<uint32_t>(idx);
}

void pipe_free(uint32_t idx) {
    Pipe& p = g_pipes[idx];
    const size_t pages = p.cap / kern::Pmm::kPageSize;
    g_pmm.free_contiguous(p.pa, pages);
    g_pipe_pages -= pages;
    p = Pipe{};
    if (idx < g_pipe_free_from) g_pipe_free_from = idx;
}

void close_pipe_end(uint32_t idx, bool writer) {
    Pipe* p = active_pipe(idx);
    if (!p) return;
    uint32_t& open = writer ? p->write_open : p->read_open;
    if (open > 0) --open;
    wake_pipe_waiters(idx, 0);
    wake_pollers(p->pollers, kPollAny); // one of them may have had the descriptor that was closed
    if (p->read_open == 0 && p->write_open == 0) pipe_free(idx);
}

uint32_t g_vm_refs[16]{};

// Counts a copied pipe, socket pair, capability, or VM descriptor.
void retain_pipe_fd(const FdEntry& fd) {
    if (fd.kind == FdKind::kCap) { cap_retain(fd.service_idx); return; }
    if (fd.kind == FdKind::kVm) {
        if (fd.service_idx > 0 && fd.service_idx < 16u) ++g_vm_refs[fd.service_idx];
        return;
    }
    Pipe* p = active_pipe(fd.service_idx);
    if (fd.kind == FdKind::kPipeRead || fd.kind == FdKind::kSocket) { if (p) ++p->read_open; }
    if (fd.kind == FdKind::kPipeWrite) { if (p) ++p->write_open; }
    if (fd.kind == FdKind::kSocket) { if (Pipe* out = active_pipe(fd.server_fid)) ++out->write_open; }
}

// Closes the pipe ends, capability, or VM behind a descriptor.
void close_pipe_fd(const FdEntry& fd) {
    if (fd.kind == FdKind::kCap) { cap_release(fd.service_idx); return; }
    if (fd.kind == FdKind::kVm) {
        if (fd.service_idx > 0 && fd.service_idx < 16u && g_vm_refs[fd.service_idx] > 0) {
            if (--g_vm_refs[fd.service_idx] == 0 && g_hal && g_hal->vm_destroy) {
                g_hal->vm_destroy(static_cast<int32_t>(fd.service_idx));
            }
        }
        return;
    }
    if (fd.kind == FdKind::kPipeRead || fd.kind == FdKind::kSocket) close_pipe_end(fd.service_idx, false);
    if (fd.kind == FdKind::kPipeWrite) close_pipe_end(fd.service_idx, true);
    if (fd.kind == FdKind::kSocket) close_pipe_end(fd.server_fid, true);
}

void wake_task_waiters(Task& exited) {
    auto wake = [](Task& t) {
        t.set_state(TaskState::kRunnable);
        t.blocked_wait_tid = -1;
        kick_idle_cpu_for(t.slot);
        return true;
    };
    for_waiters(WaitOn::kTask, exited.id, wake);
    for_waiters(WaitOn::kTask, 0, wake); // any task
    for_waiters(WaitOn::kChild, exited.parent_tid, wake);
    wake_pollers(exited.pollers, abi::kPollHup);
}

// The task whose status file this is, not a later one with the same id.
Task* status_task(const FdEntry& fd) {
    Task* t = find_task_by_id(fd.server_fid);
    return t && t->id_round == fd.service_idx ? t : nullptr;
}

// Has exited and left its CPU, so that kWait can collect it.
bool is_over(const Task& t) { return t.state == TaskState::kExited && t.running_on_cpu == -1; }

// Tells the tasks that poll a pipe what its state allows now.
void wake_pipe_pollers(Pipe& p) {
    if (p.pollers == 0) return;
    uint16_t events = 0;
    if (p.used() > 0) events |= abi::kPollIn;
    if (p.space() >= kPipeBuf) events |= abi::kPollOut;
    if (p.read_open == 0 || p.write_open == 0) events |= abi::kPollHup;
    wake_pollers(p.pollers, events);
}

bool* pipe_nonblock(const FdEntry& fd) {
    Pipe* p = active_pipe(fd.service_idx);
    return p ? &p->nonblock[fd.kind == FdKind::kPipeWrite] : nullptr;
}

bool nonblocking(const FdEntry& fd, const abi::Sqe& sqe) {
    if ((sqe.flags & abi::kSqeFlagNonBlock) != 0) return true;
    if (!is_pipe(fd)) return fd.file != 0 && g_open_files[fd.file].nonblock;
    const bool* set = pipe_nonblock(fd);
    return set && *set;
}

// Reads and writes of a kServePoll server's file tell it when they must not wait.
uint32_t nonblock_flag(const ServiceEndpoint& svc, const FdEntry& fd, const abi::Sqe& sqe) {
    return svc.polls && nonblocking(fd, sqe) ? uint32_t{abi::kIpcFlagNonBlock} : 0u;
}

uint32_t append_flag(uint32_t open_flags) { return (open_flags & abi::kOpenAppend) != 0 ? uint32_t{abi::kIpcFlagAppend} : 0u; }

bool any_client_alive() {
    for (uint32_t i : tasks_in(TaskState::kRunnable)) if (!g_tasks[i].is_server) return true;
    for (uint32_t i : tasks_in(TaskState::kBlocked)) if (!g_tasks[i].is_server) return true;
    return false;
}

bool any_server_runnable() {
    for (uint32_t i : tasks_in(TaskState::kRunnable)) if (g_tasks[i].is_server && !g_tasks[i].stopped) return true;
    return false;
}

inline uint8_t slice_for_nice(int8_t nice) {
    if (nice < 0) return 4u;
    if (nice == 0) return 2u;
    return 1u;
}

inline uint8_t slice_for(const Task& t) { return t.rt_prio != 0 ? 255u : slice_for_nice(t.nice); }

// Effective priority: RT beats nice scheduling, higher RT priority wins, equal RT does not.
inline bool outranks(const Task& a, const Task& b) {
    if (a.rt_prio != 0 || b.rt_prio != 0) {
        if (a.rt_prio == 0) return false;
        if (b.rt_prio == 0) return true;
        return a.rt_prio > b.rt_prio;
    }
    return a.nice < b.nice;
}


// Counts the ticks since the last call, on any CPU.
void advance_clock() {
    const uint64_t now = g_hal->timer_now();
    if constexpr (sizeof(uintptr_t) == 8) {
        if (now < __atomic_load_n(&g_clock_due, __ATOMIC_ACQUIRE)) return;
    }
    kern::SpinLockGuard guard(g_clock_lock);
    if (now < g_clock_due) return;
    const uint64_t passed = (now - g_clock_due) / g_tick_interval + 1u;
    g_timer_ticks = g_timer_ticks + passed;
    const uint64_t due = g_clock_due + passed * g_tick_interval;
    if constexpr (sizeof(uintptr_t) == 8) __atomic_store_n(&g_clock_due, due, __ATOMIC_RELEASE);
    else g_clock_due = due;
}

uint64_t time_after_ms(uint64_t ms) {
    return g_hal->timer_now() + (ms * g_tick_interval + 9u) / 10u + 1u;
}

uint64_t time_of_tick(uint64_t tick) {
    kern::SpinLockGuard guard(g_clock_lock);
    return g_clock_due + (tick - g_timer_ticks - 1u) * g_tick_interval;
}

uint64_t timer_to_us(uint64_t t) {
    const uint64_t khz = g_boot->timer_freq_hz / 1000u;
    if (khz == 0) return g_timer_ticks * 10000u;
    const uint64_t ms = t / khz;
    const uint64_t rest = t % khz;
    return ms * 1000u + (rest * 1000u) / khz;
}

void timer_to_timespec(uint64_t t, uint64_t* out_sec, uint32_t* out_nsec) {
    uint64_t freq = g_boot->timer_freq_hz;
    if (freq == 0u) {
        const uint64_t ms = g_timer_ticks * 10ULL;
        *out_sec = ms / 1000u;
        *out_nsec = static_cast<uint32_t>(ms % 1000u) * 1000000u;
        return;
    }
    while (freq > 0xFFFFFFFFULL) {
        t >>= 1;
        freq >>= 1;
    }
    *out_sec = t / freq;
    const uint64_t rem = t % freq;
    const uint64_t us = (rem * 1000000ULL) / freq;
    const uint64_t rem_us = (rem * 1000000ULL) % freq;
    *out_nsec = static_cast<uint32_t>(us * 1000ULL + (rem_us * 1000ULL) / freq);
}

// Time a CPU had no work until `now`, with the sleep it is in (kern lock held).
uint64_t idle_time(const PerCpu& pc, uint64_t now) {
    const uint64_t since = load_deadline(pc.idle_since);
    return pc.idle_time + (since != 0 && now > since ? now - since : 0);
}

void note_idle_since(PerCpu& pc, uint64_t at) {
    if constexpr (sizeof(uintptr_t) == 8) return store_deadline(pc.idle_since, at);
    kern::SpinLockGuard guard(g_clock_lock);
    store_deadline(pc.idle_since, at);
}

void set_timer(PerCpu& pc, uint64_t at) {
    pc.timer_at = at;
    g_hal->timer_set_next(at);
}

// Takes the alarm for the next deadline unless another CPU wakes early enough for it. g_clock_lock held.
bool take_alarm(uint32_t cpu) {
    const uint64_t at = g_next_deadline;
    if (g_alarm_cpu == cpu) g_alarm_cpu = kern::CpuSet::kNone;
    if (at == 0 || (g_alarm_cpu != kern::CpuSet::kNone && g_alarm_at <= at)) return false;
    g_alarm_cpu = cpu;
    g_alarm_at = at;
    return true;
}

// Sets the timer of this CPU for at, or for the next deadline if that is earlier. One that has passed is for the
// caller to handle.
void arm_timer(uint32_t cpu, uint64_t at) {
    const uint64_t now = g_hal->timer_now();
    {
        kern::SpinLockGuard guard(g_clock_lock);
        if (take_alarm(cpu)) {
            if (g_alarm_at <= now) g_alarm_cpu = kern::CpuSet::kNone;
            else if (g_alarm_at < at) at = g_alarm_at;
        }
    }
    if (const uint64_t look = g_per_cpu[cpu].hold_at; look != 0 && look < at) at = look;
    set_timer(g_per_cpu[cpu], at);
}

void note_timer_deadline(uint64_t at) {
    if (at == 0) return;
    const uint32_t cpu = current_cpu();
    PerCpu& pc = g_per_cpu[cpu];
    {
        kern::SpinLockGuard guard(g_clock_lock);
        if (g_next_deadline != 0 && g_next_deadline <= at) return;
        store_deadline(g_next_deadline, at);
        if (!take_alarm(cpu)) return;
    }
    if (at < pc.timer_at) set_timer(pc, at);
}

void arm_sleep(Task& t, const abi::Sqe& sqe, uint64_t ms, bool lazy = false) {
    t.sleep_until = time_after_ms(ms);
    t.sleep_call = TimedCall::of(sqe);
    t.sleep_lazy = lazy;
}

// Each time the task blocks for the sleep.
void note_sleep(Task& t) {
    if (!t.sleep_lazy || t.sleep_until == 0) return note_task_deadline(t, t.sleep_until);
    g_timed.set(t.slot);
    kern::SpinLockGuard guard(g_clock_lock);
    if (g_next_lazy == 0 || t.sleep_until < g_next_lazy) store_deadline(g_next_lazy, t.sleep_until);
}

// Sets the timer of this CPU for the next tick and returns how many have passed since the last one.
uint32_t arm_next_tick(uint32_t cpu) {
    PerCpu& pc = g_per_cpu[cpu];
    const uint64_t now = g_hal->timer_now();
    uint32_t passed = 1;
    pc.tick_deadline += g_tick_interval;
    if (now >= pc.tick_deadline) {
        const uint64_t missed = (now - pc.tick_deadline) / g_tick_interval + 1u;
        pc.tick_deadline += missed * g_tick_interval;
        passed += static_cast<uint32_t>(missed);
    }
    arm_timer(cpu, pc.tick_deadline);
    return passed;
}

void start_ticks(uint32_t cpu) {
    PerCpu& pc = g_per_cpu[cpu];
    advance_clock();
    {
        kern::SpinLockGuard guard(g_clock_lock);
        // Right after the clock and not on all CPUs at the same time.
        pc.tick_deadline = g_clock_due + (g_tick_interval >> 6) + (cpu % 32u) * (g_tick_interval >> 10);
    }
    pc.ticking = true;
    arm_timer(cpu, pc.tick_deadline);
}

// Stops the tick of this idle CPU. Its timer is set for the next deadline unless another CPU has it.
void arm_idle_timer(uint32_t cpu) {
    constexpr uint32_t kLongestSleep = 20u * 100u; // ticks; 32-bit counters need a look at times
    advance_clock();
    g_per_cpu[cpu].ticking = false;
    arm_timer(cpu, g_hal->timer_now() + kLongestSleep * g_tick_interval);
}

// Whether the timer of some CPU is set for the next deadline.
bool deadline_covered() {
    kern::SpinLockGuard guard(g_clock_lock);
    return g_next_deadline == 0 || (g_alarm_cpu != kern::CpuSet::kNone && g_alarm_at <= g_next_deadline);
}

// Idle states of the CPUs, shallow ones first, and what each CPU did with them.
struct IdleChoice {
    hal::IdleState info{};
    uint64_t residency = 0; // in timer ticks
};
struct IdleUse {
    uint32_t entries = 0;
    uint32_t seen = 0;      // decaying count of sleeps this long that no longer state would have suited
    uint64_t time = 0;
};
IdleChoice* g_idle_choices = nullptr;
IdleUse* g_idle_use = nullptr;  // g_idle_limit per CPU
uint32_t g_idle_count = 0, g_idle_limit = 0;

uint64_t us_to_timer(uint32_t us) { return (g_boot->timer_freq_hz * us) / 1000000u; }

// Takes the states the HAL knows about that are not in the list yet.
void update_idle_states() {
    hal::IdleState info{};
    while (g_hal->idle_state && g_idle_count < g_idle_limit && g_hal->idle_state(g_idle_count, &info)) {
        g_idle_choices[g_idle_count].info = info;
        g_idle_choices[g_idle_count].residency = us_to_timer(info.residency_us);
        __atomic_store_n(&g_idle_count, g_idle_count + 1u, __ATOMIC_RELEASE);
    }
}

// The deepest state that pays off before the timer, unless most recent sleeps of this CPU were shorter.
uint32_t choose_idle_state(const IdleUse* use, uint32_t states, uint64_t until_timer, uint32_t* deepest) {
    uint32_t best = 0, total = 0, shorter = 0;
    for (uint32_t i = 0; i < states; ++i) {
        if (g_idle_choices[i].residency <= until_timer) best = i;
        total += use[i].seen;
    }
    *deepest = best;
    for (uint32_t i = 0; i < best; ++i) {
        shorter += use[i].seen;
        if (shorter * 2u > total) return i;
    }
    return best;
}

void count_idle(IdleUse* use, uint32_t states, uint32_t state, uint64_t slept) {
    ++use[state].entries;
    use[state].time += slept;
    uint32_t suited = 0;
    for (uint32_t i = 0; i < states; ++i) {
        use[i].seen -= use[i].seen >> 3;
        if (g_idle_choices[i].residency <= slept) suited = i;
    }
    use[suited].seen += 1024u;
}

void sleep_once(hal::CpuId cpu) {
    PerCpu& pc = g_per_cpu[cpu];
    const uint32_t states = __atomic_load_n(&g_idle_count, __ATOMIC_ACQUIRE);
    const uint64_t from = g_hal->timer_now();
    if (pc.idle_since == 0) note_idle_since(pc, from);
    if (states == 0) {
        g_hal->wait_for_interrupt();
        pc.idle_until = g_hal->timer_now();
        return;
    }
    IdleUse* use = g_idle_use + static_cast<size_t>(cpu) * g_idle_limit;
    uint32_t deepest = 0;
    const uint32_t state = choose_idle_state(use, states, pc.timer_at > from ? pc.timer_at - from : 0, &deepest);
    // Without a tick, a sleep that turns out long would stay in the shallow state: look again once it is.
    if (const uint64_t look = from + 2u * g_idle_choices[deepest].residency; state < deepest && !pc.ticking && look < pc.timer_at) {
        g_hal->timer_set_next(look);
    }
    if (g_idle_choices[state].info.watches) __atomic_store_n(&pc.watching, 1u, __ATOMIC_SEQ_CST);
    if (!idle_cpu_has_work(cpu)) g_hal->idle_enter(state, &pc.need_resched);
    __atomic_store_n(&pc.watching, 0u, __ATOMIC_SEQ_CST);
    pc.idle_until = g_hal->timer_now();
    count_idle(use, states, state, pc.idle_until - from);
}

// Sleeps until there may be work. Enters and returns without the kern lock and with interrupts masked.
void wait_for_work(hal::CpuId cpu) {
    PerCpu& pc = g_per_cpu[cpu];
    if (!pc.ticking) arm_idle_timer(cpu);
    while (!idle_cpu_has_work(cpu)) {
        sleep_once(cpu);
        ++pc.wakeups;
        advance_clock();
        if (!pc.ticking && !deadline_covered()) arm_idle_timer(cpu);
    }
}

void shutdown_if_finished() {
    if (g_seen_client_task && !any_client_alive() && !any_pending_service_msgs() && !any_server_runnable()) {
        static bool started = false;
        if (started) { // another CPU is already shutting down
            kern_lock_release();
            g_hal->cpu_idle();
        }
        started = true;
        KlogBuf log;
        log.puts("[kern] all client tasks exited (switches=");
        log.put_uint(g_context_switches);
        log.puts(", ipc_replies=");
        log.put_uint(g_ipc_replies);
        log.puts(", zero_copy=");
        log.put_uint(g_zero_copy_writes);
        log.puts(", timer_ticks=");
        log.put_uint(g_timer_ticks);
        if (g_xcore_ipc_replies > 0) {
            log.puts(", xcore_ipc=");
            log.put_uint(g_xcore_ipc_replies);
        }
        log.puts("). Shutting down.\n");
        kern_lock_release();
        kcons_reclaim();
        kwrite_buf(log.data, log.len);
        g_hal->shutdown();
        for (;;) {
        }
    }
}

void release_task_resources(Task& child);

// Exited processes that no CPU runs give back their memory and devices before the parent reaps them, also when
// it never does. Processes with threads left wait for the reap, which stops the threads first.
void reclaim_exited_tasks() {
    for (uint32_t i : g_unreclaimed) {
        Task& t = g_tasks[i];
        const bool exited = t.state == TaskState::kExited && !t.is_thread && t.aspace != hal::kInvalidAspace;
        if (exited && __atomic_load_n(&t.running_on_cpu, __ATOMIC_ACQUIRE) != -1) continue;
        g_unreclaimed.clear(i);
        if (exited) release_task_resources(t);
    }
}

void cleanup_task_services(uint32_t owner_idx, bool remote_only);
void close_task_fds(Task& t);
void reap_task(Task& child);

// A server has told nothing about its files any more.
void forget_readiness(uint32_t svc_idx) {
    const auto forget = [](Readiness& r) {
        wake_pollers(r.pollers, kPollAny);
        r = Readiness{};
    };
    forget(g_services[svc_idx].ready);
    for (size_t i = 1; i < g_open_files.size(); ++i)
        if (g_open_files[i].refs != 0 && g_open_files[i].service_idx == svc_idx) forget(g_open_files[i].ready);
}

// Makes another CPU that runs t look at its state.
void interrupt_task(const Task& t) {
    const int32_t cpu = __atomic_load_n(&t.running_on_cpu, __ATOMIC_ACQUIRE);
    if (cpu < 0 || cpu == static_cast<int32_t>(current_cpu()) || !g_hal->ipi_send) return;
    kick_cpu(static_cast<uint32_t>(cpu));
}

// Drops whatever an ending task waits for.
void forget_waits(Task& t) {
    give_up_open(t);
    t.sleep_until = 0;
    t.poll_until = 0;
    t.poll_interrupted = false;
    t.blocked_pipe_idx = -1;
    t.blocked_space_svc1 = 0;
    t.blocked_wait_tid = -1;
    t.blocked_futex_va = 0;
    t.blocked_svc_idx = -1;
    t.blocked_irq = -1;
    t.blocked_needs_reply = false;
    t.blocked_deadline = 0;
    t.blocked_req_id = 0;
    t.blocked_req_owner = 0;
    t.blocked_xcore = false;
    t.batch_count = 0;
    t.batch_done = 0;
    t.batch_ready = false;
}

void deliver_signal(size_t task_idx, uint32_t sig);

// Lets others use the position of an open file.
void free_position(uint32_t file) {
    uint32_t& holder = g_open_files[file].holder;
    if (holder != 0) g_tasks[holder - 1u].held_file = 0;
    holder = 0;
    for_waiters(WaitOn::kPosition, file, [](Task& t) {
        t.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(t.slot);
        return true;
    });
}

void end_hold(const Task& t) {
    if (t.held_file != 0) free_position(t.held_file);
}

bool takes_signals(const Task& t) { return !t.in_signal && t.held_file == 0 && !t.ending; }

void deliver_pending_signal(Task& t) {
    if (t.pending_sig_mask == 0 || !takes_signals(t)) return;
    const auto sig = static_cast<uint32_t>(__builtin_ctz(t.pending_sig_mask));
    t.pending_sig_mask &= ~(1u << sig);
    deliver_signal(t.slot, sig);
}

// A process with a debugger. The entry stays until the debugger has heard of the exit.
struct DebugTarget {
    uint32_t debugger, pid; // process ids
    uint32_t exit_code;
    bool active, exited;
    bool stopping; // the stop was asked for and has to be reported
};
kern::Table<DebugTarget> g_debug_targets;

hal::VirtAddr task_pc(const Task& t) {
    hal::CtxReg r{};
    for (uint32_t i = 0; g_hal->ctx_reg(&t.ctx, i, r); ++i)
        if (r.role == hal::RegRole::kPc) return r.value;
    return 0;
}

bool off_all_cpus(Task& p) {
    bool off = p.running_on_cpu == -1;
    for_threads(p, [&](const Task& th) { off = off && th.running_on_cpu == -1; });
    return off;
}

// The thread of a debugged process with something to report, the leader for a stop.
Task* debug_pending(Task& p) {
    Task* found = p.debug_event.kind != 0 ? &p : nullptr;
    for_threads(p, [&](Task& th) { if (!found && th.debug_event.kind != 0) found = &th; });
    return !found && g_debug_targets[p.debug - 1u].stopping ? &p : found;
}

void wake_debugger(uint32_t pid) {
    for_waiters(WaitOn::kDebug, pid, [](Task& t) {
        t.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(t.slot);
        return true;
    });
}

// Once the last thread has left its CPU the debugger gets to know, see task_left_cpu().
void debug_stop(Task& p) {
    auto stop = [](Task& th) {
        th.set_stop(kStopDebug, true);
        interrupt_task(th);
    };
    stop(p);
    for_threads(p, stop);
    if (off_all_cpus(p)) wake_debugger(g_debug_targets[p.debug - 1u].debugger);
}

// Stops the process of t and leaves the event for its debugger; false without one.
bool debug_report(Task& t, abi::DebugEventKind kind, uint32_t code, hal::VirtAddr addr) {
    Task& p = process_of(&t);
    if (p.debug == 0 || p.exiting) return false;
    t.debug_event = {p.pid, t.id, kind, code, task_pc(t), addr};
    debug_stop(p);
    return true;
}

void set_step(Task& t, bool on) {
    if (!g_hal->ctx_set_step) return;
    if (t.ctx.step != on) g_hal->ctx_set_step(&t.ctx, on);
    if (t.in_signal && t.saved_sig_ctx.step) g_hal->ctx_set_step(&t.saved_sig_ctx, false);
}

// Signals that came during the stop are delivered now.
void debug_resume(Task& t, bool step) {
    set_step(t, step);
    t.set_stop(kStopDebug, false);
    deliver_pending_signal(t);
    kick_idle_cpu_for(t.slot);
}

bool debug_add(uint32_t debugger, Task& p) {
    size_t i = 0;
    while (i < g_debug_targets.size() && g_debug_targets[i].active) ++i;
    if (!g_debug_targets.reserve(i + 1u)) return false;
    g_debug_targets[i] = {debugger, p.pid, 0, true, false, false};
    p.debug = static_cast<uint32_t>(i + 1u);
    return true;
}

void debug_drop(DebugTarget& d) {
    Task* p = d.exited ? nullptr : find_task_by_id(d.pid);
    d = {};
    if (!p) return;
    p->debug = 0;
    auto resume = [](Task& th) {
        th.debug_event.kind = 0;
        debug_resume(th, false);
    };
    resume(*p);
    for_threads(*p, resume);
}

void debug_drop_all(uint32_t debugger) {
    for (size_t i = 0; i < g_debug_targets.size(); ++i)
        if (g_debug_targets[i].active && g_debug_targets[i].debugger == debugger) debug_drop(g_debug_targets[i]);
}

void debug_exited(Task& p) {
    if (p.debug == 0) return;
    DebugTarget& d = g_debug_targets[p.debug - 1u];
    p.debug = 0;
    d.exited = true;
    d.exit_code = p.exit_code;
    wake_debugger(d.debugger);
}

// Whether is(server) holds for the service that t waits for, or for one that this one waits for, and so on
template <class Is> bool any_awaited(const Task& t, Is&& is) {
    const Task* at = &t;
    for (size_t hops = 0; hops < g_task_count && at->state == TaskState::kBlocked; ++hops) {
        uint32_t owner = kNoTask;
        if (at->blocked_space_svc1 != 0) owner = g_services[at->blocked_space_svc1 - 1u].owner_task_idx;
        else if (at->blocked_req_id != 0 || at->batch_count != 0) owner = at->blocked_req_owner;
        if (owner >= g_task_count) return false;
        at = &g_tasks[owner];
        if (is(*at)) return true;
    }
    return false;
}

bool waits_for_debugged(const Task& t) {
    return any_awaited(t, [](const Task& server) { return (server.stopped & kStopDebug) != 0; });
}

// The new end of the wait when a service behind it has said lately that it works, 0 if none has or it took too long
uint64_t working_deadline(const Task& t, uint64_t now) {
    uint64_t at = 0;
    (void)any_awaited(t, [&](const Task& server) {
        if (server.working_at > at) at = server.working_at;
        return false;
    });
    if (at) at += kIpcReplyTimeoutTicks * g_tick_interval;
    if (at > t.give_up_at) at = t.give_up_at;
    return at > now ? at : 0;
}

// Last step of an exit: frees the names and descriptors of the process and tells its parent.
void finish_exit(Task& p) {
    if (!p.exiting || p.state != TaskState::kTransition || p.threads != 0) return;
    if (p.running_on_cpu != -1 && p.running_on_cpu != static_cast<int32_t>(current_cpu())) return;
    cleanup_task_services(p.slot, false);
    end_hold(p);
    close_task_fds(p);
    p.set_state(TaskState::kExited);
    debug_exited(p);
    wake_task_waiters(p);
}

// Frees an ended thread that no CPU runs.
void end_thread(Task& t) {
    Task& p = process_of(&t);
    reap_task(t);
    finish_exit(p);
}

// Ends one thread; one that runs is freed when it leaves its CPU.
void stop_thread(Task& t) {
    t.ending = true;
    forget_waits(t);
    t.set_state(TaskState::kExited);
    if (t.running_on_cpu == -1) end_thread(t);
    else interrupt_task(t);
}

// Stops all threads of a process; finish_exit() completes the exit, at the latest when the last one left its CPU.
bool begin_exit(Task& p, uint32_t code, uint32_t sig = 0) {
    if (p.exiting) return false;
    p.exiting = p.ending = true;
    p.exit_code = code;
    p.exit_signal = sig;
    debug_drop_all(p.pid);
    p.alarm_at = 0;
    forget_waits(p);
    p.set_state(TaskState::kTransition);
    interrupt_task(p);
    for_threads(p, stop_thread);
    return true;
}

void task_left_cpu(Task& t) {
    Task& p = process_of(&t);
    if (t.is_thread) {
        if (t.state == TaskState::kExited) end_thread(t);
    } else if (t.exiting) {
        finish_exit(t);
        wake_task_waiters(t);
    }
    if (p.debug != 0 && off_all_cpus(p) && debug_pending(p)) wake_debugger(g_debug_targets[p.debug - 1u].debugger);
}

// Programs make way for woken services at once. Other services finish what they are doing, unless it takes long.
bool makes_way(const Task& t) { return !t.is_server || t.computes; }

// The next task of g_woken after old_idx that may run on cpu and that ok() accepts.
template <class Ok>
size_t pick_woken(hal::CpuId cpu, size_t old_idx, Ok ok) {
    const uint32_t start = old_idx < g_task_count ? static_cast<uint32_t>(old_idx) + 1u : 0u;
    for (uint32_t i = g_woken.next(start); i != kern::TaskSet::kNone; i = g_woken.next(i + 1u)) {
        if (ok(g_tasks[i]) && task_eligible_for_cpu(i, cpu)) return i;
    }
    for (uint32_t i = g_woken.next(0); i < start; i = g_woken.next(i + 1u)) {
        if (ok(g_tasks[i]) && task_eligible_for_cpu(i, cpu)) return i;
    }
    return kNoTask;
}

// Next task for the CPU: best priority first, then round robin after the last one chosen. Among the next few
// candidates one that last ran here is preferred; the old task only runs again when its priority has no other.
size_t pick_ready(hal::CpuId cpu, size_t old_idx, bool expired, bool leave) {
    constexpr uint32_t kWarmWindow = 32;
    const size_t last = g_per_cpu[cpu].robin_idx;
    const uint32_t start = last < g_task_count ? static_cast<uint32_t>(last) : 0u;
    // A task that a service has interrupted goes on with the rest of its slice.
    const bool resume = last != old_idx && task_eligible_for_cpu(last, cpu) && g_tasks[last].time_slice != 0;
    // A real-time task only leaves the CPU to its equals when it waits or yields.
    const bool keep = !expired && !leave && task_eligible_for_cpu(old_idx, cpu) && g_tasks[old_idx].rt_prio != 0;
    for (uint64_t levels = g_ready_levels; levels != 0; levels &= levels - 1u) {
        const int level = __builtin_ctzll(levels);
        if (keep && g_tasks[old_idx].ready_level == level + 1) return old_idx;
        if (level < kRtPriLevels && resume && g_tasks[last].ready_level == level + 1) return last;
        const size_t woken = expired ? kNoTask : pick_woken(cpu, old_idx, [level](const Task& t) { return t.ready_level == level + 1; });
        if (woken != kNoTask) return woken;
        if (resume && g_tasks[last].ready_level == level + 1) return last;
        const kern::TaskSet& ready = g_ready[level];
        size_t found = kNoTask;
        uint32_t seen = 0;
        bool wrapped = false, any = false;
        for (uint32_t next = ready.next(start + 1u); seen < kWarmWindow; next = ready.next(next + 1u)) {
            if (next == kern::TaskSet::kNone && !wrapped) {
                wrapped = true;
                next = ready.next(0);
            }
            if (next == kern::TaskSet::kNone || (wrapped && next > start)) break;
            any = true;
            if (!task_eligible_for_cpu(next, cpu)) continue;
            if (next == old_idx) {
                if (found == kNoTask && !leave) found = next;
                continue;
            }
            if (g_tasks[next].last_cpu == cpu) return next;
            if (found == kNoTask) found = next;
            ++seen;
        }
        if (found != kNoTask) return found;
        if (!any) g_ready_levels &= ~(levels & -levels);
    }
    return kNoTask;
}

constexpr int8_t kHandsOver = 2;
constexpr uint8_t kMaxRanOn = 7;

void note_wait(Task& t) {
    if (t.woke && t.hands_over < kHandsOver) ++t.hands_over;
    t.woke = false;
}

// A program that answers or asks another one mostly waits next. Then the other one best goes on right here: an idle
// CPU would be woken for nothing, or both would wake each other in turns. The timer limits the guess.
void hold_ready_task(Task& waker, PerCpu& pc, hal::CpuId cpu) {
    waker.woke = true;
    if (waker.hands_over < kHandsOver || pc.held != kNoTask) return;
    const uint32_t i = g_to_place.next(0);
    if (i == kern::TaskSet::kNone || g_to_place.next(i + 1u) != kern::TaskSet::kNone) return;
    if (!task_eligible_for_cpu(i, cpu) || g_tasks[i].running_on_cpu != -1) return;
    g_to_place.clear(i);
    g_place_due = false;
    pc.held = i;
    g_tasks[i].held_by = cpu + 1u;
    pc.held_seen = false;
    if (pc.hold_at != 0) return;
    pc.hold_at = g_hal->timer_now() + g_hold_time;
    if (pc.hold_at < pc.timer_at) set_timer(pc, pc.hold_at);
}

// The CPU runs another task now: if that is not the held one, an idle CPU may take it.
void release_held(PerCpu& pc) {
    if (pc.held == kNoTask) return;
    g_to_place.set(static_cast<uint32_t>(pc.held));
    g_place_due = true;
    __atomic_store_n(&g_tasks[pc.held].held_by, 0u, __ATOMIC_RELAXED);
    pc.held = kNoTask;
}

// Timer interrupt: true when the held task has waited too long.
bool held_too_long(PerCpu& pc) {
    if (pc.hold_at == 0) return false;
    const uint64_t now = g_hal->timer_now();
    if (now < pc.hold_at) return false;
    pc.hold_at = 0;
    if (pc.held == kNoTask) return false;
    if (!pc.held_seen) {
        pc.held_seen = true;
        pc.hold_at = now + g_hold_time;
        return false;
    }
    __atomic_store_n(&g_tasks[pc.held].held_by, 0u, __ATOMIC_RELAXED);
    pc.held = kNoTask;
    if (pc.current_idx < g_task_count) { // each wrong guess doubles the waits until the next one
        Task& t = g_tasks[pc.current_idx];
        if (t.ran_on < kMaxRanOn) ++t.ran_on;
        t.hands_over = static_cast<int8_t>(-(1 << t.ran_on));
        t.woke = false;
    }
    return true;
}

// True when an RT task that may run on cpu is ready. Scans the sets because bits in g_ready_levels may be stale.
bool any_rt_ready_for(hal::CpuId cpu) {
    if ((g_ready_levels & ((1ULL << kRtPriLevels) - 1u)) == 0) return false;
    for (int level = 0; level < kRtPriLevels; ++level) {
        for (uint32_t i = g_ready[level].next(0); i != kern::TaskSet::kNone; i = g_ready[level].next(i + 1u)) {
            if (task_eligible_for_cpu(i, cpu)) return true;
        }
    }
    return false;
}

// Unified symmetric SMP scheduler: called with g_kern_lock held, returns with g_kern_lock held.
// Drops g_kern_lock while halted in idle so other CPUs run freely.
void clock_work(bool busy = false);

void schedule_next() {
    const hal::CpuId cpu = current_cpu();
    uint64_t brief = 0; // a short idle period that just ended
    bool woke = false;
    reclaim_exited_tasks();
    // IPC handoffs donate the remaining slice, so a client/server pair cannot outrun round robin.
    auto switch_to = [&](size_t next_idx, bool donate = false) {
        const size_t old_idx = g_per_cpu[cpu].current_idx;
        g_woken.clear(static_cast<uint32_t>(next_idx));
        g_per_cpu[cpu].idle_brief += brief;
        if (next_idx != old_idx) {
            bool left = false;
            uint8_t slice_left = g_tasks[next_idx].time_slice;
            if (donate) {
                // RT tasks neither donate nor receive a nice slice; they keep their own FIFO budget.
                slice_left = old_idx < g_task_count && !g_tasks[old_idx].rt_prio && !g_tasks[next_idx].rt_prio
                                 ? g_tasks[old_idx].time_slice
                                 : 0;
            }
            release_held(g_per_cpu[cpu]);
            if (old_idx < g_task_count && !g_tasks[old_idx].runnable()) { // waiting ends a slice
                note_wait(g_tasks[old_idx]);
                g_tasks[old_idx].time_slice = 0;
                g_tasks[old_idx].computes = false;
            }
            if (old_idx < g_task_count && g_tasks[old_idx].running_on_cpu == static_cast<int32_t>(cpu)) {
                g_tasks[old_idx].running_on_cpu = -1;
                left = true;
            }
            g_per_cpu[cpu].current_idx = next_idx;
            if (!g_per_cpu[cpu].ticking) start_ticks(cpu);
            g_tasks[next_idx].running_on_cpu = static_cast<int32_t>(cpu);
            g_tasks[next_idx].last_cpu = cpu;
            g_tasks[next_idx].time_slice =
                slice_left ? slice_left : slice_for(g_tasks[next_idx]);
            ++g_context_switches;
            ++g_per_cpu[cpu].switches;
            ++g_tasks[next_idx].switches;
            g_hal->task_set_current(&g_tasks[next_idx].ctx, g_tasks[next_idx].aspace);
            if (left) task_left_cpu(g_tasks[old_idx]);
            if (old_idx < g_task_count && g_tasks[old_idx].state == TaskState::kRunnable) {
                kick_idle_cpu_for(old_idx);
            }
        } else {
            g_tasks[next_idx].running_on_cpu = static_cast<int32_t>(cpu);
            g_tasks[next_idx].last_cpu = cpu;
            g_tasks[next_idx].time_slice = slice_for(g_tasks[next_idx]);
        }
        __atomic_store_n(&g_per_cpu[cpu].need_resched, 0u, __ATOMIC_RELEASE);
    };

    for (;;) {
        shutdown_if_finished();
        const size_t old_idx = g_per_cpu[cpu].current_idx;
        // An expired slice goes to round robin; IPC preferences would hand the CPU straight back.
        const bool expired = old_idx < g_task_count && g_tasks[old_idx].runnable() && g_tasks[old_idx].time_slice == 0;
        // A ready RT task is never bypassed by the service and IPC preferences below.
        const bool rt_pending = any_rt_ready_for(cpu);
        // 0. Woken services, such as drivers with an interrupt. They use up the slice, so programs get their turn.
        const size_t woken = (expired || rt_pending) ? kNoTask : pick_woken(cpu, old_idx, [](const Task& t) { return t.is_server; });
        if (woken != kNoTask) {
            switch_to(woken, true);
            return;
        }
        // 1. Direct IPC handoff (L4-style fast path) if eligible on this CPU.
        if (!rt_pending && !expired && g_handoff_target < g_task_count) {
            const size_t target = g_handoff_target;
            bool queue_pressure = false;
            for (size_t i = 0; i < 8 && i < g_services.size(); ++i) {
                if (g_services[i].active &&
                    g_services[i].used() >= kServiceQueueMin / 2) {
                    queue_pressure = true;
                    break;
                }
            }
            if (!queue_pressure && target != old_idx && task_eligible_for_cpu(target, cpu)) {
                g_handoff_target = kNoTask;
                switch_to(target, true);
                return;
            }
            if (g_tasks[target].state != TaskState::kRunnable || g_tasks[target].running_on_cpu != -1) {
                g_handoff_target = kNoTask;
            }
        }
        // 2. Low-latency microkernel priority: prefer runnable servers with pending IPC messages.
        for (size_t i = 0; !rt_pending && !expired && i < g_services.size(); ++i) {
            if (g_services[i].active && g_services[i].head != g_services[i].tail) {
                const size_t owner = g_services[i].owner_task_idx;
                if (owner < g_task_count && owner != old_idx && task_eligible_for_cpu(owner, cpu)) {
                    switch_to(owner, true);
                    return;
                }
            }
        }
        // 3. Priority + cache-warm affinity + round-robin load balancing across all online CPUs.
        const bool leave = expired && smt_should_move(g_tasks[old_idx], cpu);
        const size_t best_idx = pick_ready(cpu, old_idx, expired, leave);
        if (best_idx != kNoTask) {
            const bool head_start = !expired && g_woken.test(static_cast<uint32_t>(best_idx));
            if (!head_start) g_per_cpu[cpu].robin_idx = best_idx;
            switch_to(best_idx, head_start);
            return;
        }
        // No runnable task eligible for this CPU: release current task, drop g_kern_lock, and sleep.
        if (woke) ++g_per_cpu[cpu].empty_wakeups;
        const bool left = old_idx < g_task_count && g_tasks[old_idx].running_on_cpu == static_cast<int32_t>(cpu);
        if (left) g_tasks[old_idx].running_on_cpu = -1;
        if (left && !g_tasks[old_idx].runnable()) note_wait(g_tasks[old_idx]);
        release_held(g_per_cpu[cpu]);
        g_per_cpu[cpu].hold_at = 0;
        g_per_cpu[cpu].current_idx = kNoTask;
        g_hal->task_set_current(nullptr, hal::kInvalidAspace);
        if (left && (g_tasks[old_idx].ending || g_tasks[old_idx].stopped)) {
            task_left_cpu(g_tasks[old_idx]);
            if (pick_ready(cpu, kNoTask, false, false) != kNoTask) continue; // its end or stop may have made another task ready
        }
        if (old_idx < g_task_count && g_tasks[old_idx].runnable()) kick_idle_cpu_for(old_idx);
        shutdown_if_finished();
        // Whoever made other tasks ready may have left them to CPUs that sleep now.
        for (uint32_t i : tasks_in(TaskState::kRunnable)) if (waits_for_cpu(g_tasks[i])) kick_idle_cpu_for(i);
        if (g_place_due) place_ready_tasks(); // before this CPU counts as idle: nothing of it can run here
        __atomic_store_n(&g_per_cpu[cpu].need_resched, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_per_cpu[cpu].idle, 1u, __ATOMIC_RELEASE);
        if (g_online_cpus.test(cpu)) g_idle_cpus.set(cpu);
        kern_lock_release();
        wait_for_work(cpu);
        kern_lock_acquire();
        g_idle_cpus.clear(cpu);
        if (PerCpu& pc = g_per_cpu[cpu]; pc.idle_since != 0) {
            const uint64_t slept = pc.idle_until - pc.idle_since;
            pc.idle_time += slept;
            brief = slept < g_brief_idle ? slept : 0;
            note_idle_since(pc, 0);
        }
        woke = true;
        __atomic_store_n(&g_per_cpu[cpu].idle, 0u, __ATOMIC_RELEASE);
        kcons_kick_locked();
        clock_work();
    }
}

int32_t alloc_fd(Task* t, FdKind kind, uint32_t service_idx, uint32_t flags, uint32_t server_fid = 0, uint32_t epoch = 0) {
    // A missing standard stream must not alias the next file opened by an ELF.
    return process_of(t).fds.add(FdEntry{kind, service_idx, flags, server_fid, 0, epoch}, t->reserve_stdio ? 3 : 0);
}

struct ByteBufGuard {
    kern::ByteBuf& buf;
    ~ByteBufGuard() { buf.release(); }
};

int32_t copy_path_arg(kern::ByteBuf& out, uint64_t addr, uint64_t len) {
    if (len == 0 || len >= abi::kPathMax) return abi::kErrInval;
    if (!out.reserve(static_cast<size_t>(len))) return abi::kErrNoMem;
    if (!copy_from_user(out.data(), static_cast<hal::VirtAddr>(addr), static_cast<size_t>(len))) return abi::kErrPerm;
    out.set_size(static_cast<size_t>(len));
    return abi::kErrOk;
}

uint32_t g_service_epoch = 0;

// Whether descriptors wait for the next server of the path: those without a fid do, see handle_serve()
bool awaits_server(const ServiceEndpoint& s, size_t idx) {
    if (s.is_prefix || s.open_notify) return false;
    for (size_t i = 0; i < g_task_count; ++i)
        for (size_t k = 0; k < g_tasks[i].fds.size(); ++k) {
            const FdEntry& fd = g_tasks[i].fds[k];
            if (fd.kind == FdKind::kService && fd.service_idx == idx && fd.epoch == s.epoch) return true;
        }
    return false;
}

int32_t handle_serve(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapServer) == 0) {
        return abi::kErrPerm;
    }
    kern::ByteBuf path{};
    ByteBufGuard path_guard{path};
    const int32_t rc = copy_path_arg(path, sqe.addr, sqe.len);
    if (rc != abi::kErrOk) return rc;
    // H8: prevent service squatting on an already-active path owned by another task.
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && str_eq(path.data(), path.size(), g_services[i].path.data()) &&
            (g_services[i].remote_cpu != 0 || g_services[i].owner_task_idx != process_idx())) {
            return abi::kErrPerm;
        }
    }
    // The endpoint that had the path, else an unused one, else that of another path whose server ended for good
    const bool prefix = (sqe.op_flags & abi::kServePrefix) != 0;
    size_t i = g_services.size(), ended = i;
    bool same = false;
    for (size_t k = 0; k < g_services.size() && !same; ++k) {
        const ServiceEndpoint& s = g_services[k];
        if (s.active) continue;
        same = s.path.size() != 0 && s.is_prefix == prefix && str_eq(path.data(), path.size(), s.path.data());
        if (same || (i == g_services.size() && s.path.size() == 0)) i = k;
        else if (i == g_services.size() && ended == i && !awaits_server(s, k)) ended = k;
    }
    if (i == g_services.size()) i = ended;
    if (i == g_services.size() && !g_services.grow()) return abi::kErrNoMem;
    ServiceEndpoint& svc = g_services[i];
    // Descriptors without a fid go on with the next server of the path, all others end with theirs.
    const bool notify = !prefix && (sqe.op_flags & abi::kServeOpenNotify) != 0;
    if (!same || prefix || notify || svc.open_notify) svc.epoch = ++g_service_epoch;
    if (!same && !svc.path.assign(path)) return abi::kErrNoMem;
    svc.owner_task_idx = static_cast<uint32_t>(process_idx());
    svc.last_client_slot = kNoTask;
    svc.head = 0;
    svc.tail = 0;
    svc.is_prefix = prefix;
    svc.supports_batch = (sqe.op_flags & abi::kServeBatch) != 0;
    svc.terminal = (sqe.op_flags & abi::kServeTerminal) != 0;
    svc.streaming = (sqe.op_flags & abi::kServeStreaming) != 0;
    svc.open_notify = notify;
    svc.polls = (sqe.op_flags & abi::kServePoll) != 0;
    svc.files = (sqe.op_flags & abi::kServeFiles) != 0;
    svc.fs_space = (sqe.op_flags & abi::kServeFsSpace) != 0;
    svc.read_only = (sqe.op_flags & abi::kServeReadOnly) != 0;
    svc.fs_type = svc.fs_space ? static_cast<abi::FsType>(sqe.aux[0]) : abi::FsType::kUnknown;
    svc.active = true;
    return static_cast<int32_t>(i);
}

int32_t handle_bind(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapBind) == 0) return abi::kErrPerm;
    kern::ByteBuf alias{}, target{};
    ByteBufGuard alias_guard{alias}, target_guard{target};
    int32_t rc = copy_path_arg(alias, sqe.addr, sqe.len);
    if (rc == abi::kErrOk) rc = copy_path_arg(target, sqe.aux[0], sqe.aux[1]);
    if (rc != abi::kErrOk) return rc;
    Namespace* ns = (t->caps & kCapSuper) == 0 ? own_ns(process_of(t)) : g_namespaces.reserve(1) ? &g_namespaces[0] : nullptr;
    return ns && add_bind(*ns, alias.data(), alias.size(), target.data(), target.size()) ? abi::kErrOk : abi::kErrNoMem;
}

bool resolve_srv_target(const char* srv_path, size_t srv_len, const char** target_out, size_t* target_len_out) {
    struct SrvDef { const char* name; const char* svc_path; bool is_prefix; };
    static constexpr SrvDef kBuiltins[] = {
        {"/srv/cons",  "/dev/cons", false},
        {"/srv/blk",   "/dev/blk0", false},
        {"/srv/ext2",  "/ext2",     true},
        {"/srv/net",   "/net",      true},
        {"/srv/tmpfs", "/tmp/note", false},
        {"/srv/svc",   "/proc/svc", false},
    };
    for (const auto& d : kBuiltins) {
        if (str_eq(srv_path, srv_len, d.name)) {
            for (size_t i = 0; i < g_services.size(); ++i) {
                if (g_services[i].active && g_services[i].is_prefix == d.is_prefix &&
                    str_eq(g_services[i].path.data(), g_services[i].path.size(), d.svc_path)) {
                    *target_out = g_services[i].path.data();
                    *target_len_out = g_services[i].path.size();
                    return true;
                }
            }
            return false;
        }
    }
    return false;
}

int32_t handle_mount(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapBind) == 0) return abi::kErrPerm;
    kern::ByteBuf mnt{}, srv{};
    ByteBufGuard mnt_guard{mnt}, srv_guard{srv};
    int32_t rc = copy_path_arg(mnt, sqe.addr, sqe.len);
    if (rc == abi::kErrOk) rc = copy_path_arg(srv, sqe.aux[0], sqe.aux[1]);
    if (rc != abi::kErrOk) return rc;
    const char* target = nullptr;
    size_t target_len = 0;
    if (!resolve_srv_target(srv.data(), srv.size(), &target, &target_len)) return abi::kErrNoEnt;
    Namespace* ns = own_ns(process_of(t));
    return ns && add_bind(*ns, mnt.data(), mnt.size(), target, target_len) ? abi::kErrOk : abi::kErrNoMem;
}

int32_t handle_unmount(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapBind) == 0) return abi::kErrPerm;
    kern::ByteBuf mnt{};
    ByteBufGuard mnt_guard{mnt};
    const int32_t rc = copy_path_arg(mnt, sqe.addr, sqe.len);
    if (rc != abi::kErrOk) return rc;
    auto remove = [&](Namespace& ns) {
        PathBind* b = ns.find(mnt.data(), mnt.size());
        if (!b || b->hidden) return false;
        free_bind(*b);
        ns.binds.erase(static_cast<size_t>(b - ns.binds.begin()));
        return true;
    };
    const bool isolated = process_of(t).ns != 0 && g_namespaces[process_of(t).ns].isolated;
    const PathBind* own = process_of(t).ns != 0 ? g_namespaces[process_of(t).ns].find(mnt.data(), mnt.size()) : nullptr;
    if ((own && !own->hidden) || isolated) {
        Namespace* ns = own_ns(process_of(t));
        if (!ns) return abi::kErrNoMem;
        if (remove(*ns)) return abi::kErrOk;
        return add_bind(*ns, mnt.data(), mnt.size(), nullptr, 0) ? abi::kErrOk : abi::kErrNoMem;
    }
    const bool global = (t->caps & kCapSuper) != 0 && g_namespaces.size() != 0;
    return global && remove(g_namespaces[0]) ? abi::kErrOk : abi::kErrNoEnt;
}

int32_t handle_unshare(Task* t) {
    if (process_of(t).ns != 0 && g_namespaces[process_of(t).ns].isolated) return abi::kErrOk;
    Namespace* ns = own_ns(process_of(t));
    if (!ns || (g_namespaces.size() != 0 && !copy_binds(*ns, g_namespaces[0]))) return abi::kErrNoMem;
    ns->isolated = true;
    return abi::kErrOk;
}

bool prefix_matches(const char* path, size_t path_len, const char* prefix, size_t prefix_len) {
    if (path_len <= prefix_len) return false;
    for (size_t i = 0; i < prefix_len; ++i) {
        if (path[i] != prefix[i]) return false;
    }
    return path[prefix_len] == '/';
}

uint32_t alloc_path_shm(const ServiceEndpoint& svc, const char* p1, size_t len1,
                        const char* p2 = nullptr, size_t len2 = 0);
void release_pending_path_shm(Task* t);

int32_t copy_user_path(hal::VirtAddr uaddr, uint32_t ulen, kern::String& out) {
    if (ulen == 0 || ulen >= abi::kPathMax) {
        return abi::kErrInval;
    }
    if (!out.reserve(ulen)) {
        return abi::kErrNoMem;
    }
    if (!g_hal->copy_from_user(out.data(), uaddr, ulen)) {
        return abi::kErrPerm;
    }
    out.set_size(ulen);
    return abi::kErrOk;
}

bool fill_ipc_path(Task* t, const ServiceEndpoint& svc, abi::IpcMsg& msg,
                   const char* sub, size_t sub_len) {
    if (sub_len < sizeof(abi::IpcMsg::data)) {
        msg.len = static_cast<uint32_t>(sub_len);
        msg.shm_id = 0;
        msg.shm_offset = 0;
        for (size_t i = 0; i < sub_len; ++i) msg.data[i] = sub[i];
        msg.data[sub_len] = '\0';
        return true;
    }
    if (sub_len >= abi::kPathMax) return false;
    const uint32_t sid = alloc_path_shm(svc, sub, sub_len);
    if (sid == 0) return false;
    release_pending_path_shm(t);
    t->pending_path_shm = sid;
    msg.len = static_cast<uint32_t>(sub_len);
    msg.shm_id = sid;
    msg.shm_offset = 0;
    msg.reserved |= abi::kIpcFlagPathShm;
    return true;
}

bool fill_ipc_rename_paths(Task* t, const ServiceEndpoint& svc, abi::IpcMsg& msg,
                           const char* ssub, size_t sslen,
                           const char* dsub, size_t dslen) {
    if (sslen == 0 || dslen == 0 || sslen >= abi::kPathMax || dslen >= abi::kPathMax) {
        return false;
    }
    if (sslen + dslen + 2 <= sizeof(abi::IpcMsg::data)) {
        msg.len = static_cast<uint32_t>(sslen);
        msg.file_offset = static_cast<uint32_t>(dslen);
        msg.shm_id = 0;
        msg.shm_offset = 0;
        for (size_t i = 0; i < sslen; ++i) msg.data[i] = ssub[i];
        msg.data[sslen] = '\0';
        for (size_t i = 0; i < dslen; ++i) msg.data[sslen + 1 + i] = dsub[i];
        msg.data[sslen + 1 + dslen] = '\0';
        return true;
    }
    const uint32_t sid = alloc_path_shm(svc, ssub, sslen, dsub, dslen);
    if (sid == 0) return false;
    release_pending_path_shm(t);
    t->pending_path_shm = sid;
    msg.len = static_cast<uint32_t>(sslen);
    msg.file_offset = static_cast<uint32_t>(dslen);
    msg.shm_id = sid;
    msg.shm_offset = 0;
    msg.reserved |= abi::kIpcFlagPathShm;
    return true;
}

bool resolve_cwd_path(const Task* t, const char* raw, size_t raw_len, kern::String& out) {
    kern::String tmp;
    if (raw_len > 0 && raw[0] == '/') {
        if (!tmp.assign(raw, raw_len)) return false;
    } else {
        const size_t clen = process_of(t).cwd.size();
        const bool need_slash = (clen == 0 || process_of(t).cwd.data()[clen - 1] != '/');
        if (!tmp.reserve(clen + (need_slash ? 1u : 0u) + raw_len)) return false;
        if (clen > 0) tmp.append(process_of(t).cwd.data(), clen);
        if (need_slash) tmp.push_back('/');
        tmp.append(raw, raw_len);
    }

    // Normalize "." and ".." components.
    out.clear();
    if (!out.reserve(tmp.size() + 1u)) return false;
    out.push_back('/');
    const char* tdata = tmp.c_str();
    const size_t tlen = tmp.size();
    size_t p = 0;
    while (p < tlen) {
        while (p < tlen && tdata[p] == '/') ++p;
        if (p >= tlen) break;
        const size_t start = p;
        while (p < tlen && tdata[p] != '/') ++p;
        const size_t clen = p - start;
        if (clen == 1 && tdata[start] == '.') {
            continue;
        }
        if (clen == 2 && tdata[start] == '.' && tdata[start + 1] == '.') {
            size_t olen = out.size();
            if (olen > 1) {
                --olen;
                while (olen > 1 && out[olen - 1] != '/') --olen;
                out.set_size(olen);
            }
            continue;
        }
        const size_t extra = (out.size() > 1 ? 1u : 0u) + clen;
        if (out.size() + extra >= abi::kPathMax) return false;
        if (out.size() > 1) out.push_back('/');
        out.append(tdata + start, clen);
    }
    if (out.size() > 1 && out[out.size() - 1] == '/') {
        out.set_size(out.size() - 1);
    }
    return true;
}

bool resolve_task_path(Task* t, const char* raw, size_t raw_len, kern::String& out) {
    // H3: always normalize both relative and absolute paths (collapses '.' and '..').
    if (!resolve_cwd_path(t, raw, raw_len, out)) return false;
    if (g_namespaces.size() == 0) return true; // nothing bound yet
    const Namespace& ns = g_namespaces[process_of(t).ns];
    for (const PathBind& b : ns.binds) {
        if (b.hidden && (str_eq(out.c_str(), out.size(), b.alias.data()) ||
                         prefix_matches(out.c_str(), out.size(), b.alias.data(), b.alias.size()))) {
            return false;
        }
    }
    auto try_apply_bind = [&](const PathBind& b) -> bool {
        if (b.hidden) return false;
        if (str_eq(out.c_str(), out.size(), b.alias.data())) {
            if (b.target.size() >= abi::kPathMax) return false;
            return out.assign(b.target.data(), b.target.size());
        }
        if (prefix_matches(out.c_str(), out.size(), b.alias.data(), b.alias.size())) {
            const size_t tail_len = out.size() - b.alias.size();
            if (b.target.size() + tail_len >= abi::kPathMax) return false;
            kern::String replaced;
            if (!replaced.reserve(b.target.size() + tail_len)) return false;
            replaced.append(b.target.data(), b.target.size());
            replaced.append(out.c_str() + b.alias.size(), tail_len);
            out = static_cast<kern::String&&>(replaced);
            return true;
        }
        return false;
    };
    for (const PathBind& b : ns.binds)
        if (try_apply_bind(b)) return true;
    if (process_of(t).ns != 0 && !ns.isolated)
        for (const PathBind& b : g_namespaces[0].binds)
            if (try_apply_bind(b)) break;
    return true;
}

Task* find_task_by_id(uint32_t id);

// Queues kOpen for sub on a service and blocks the task until its reply (fid or error).
int32_t forward_open(Task* t, uint32_t svc_idx, const char* sub, size_t sub_len, const abi::Sqe& sqe,
                     bool* should_resched) {
    ServiceEndpoint& svc = g_services[svc_idx];
    if (!svc.room()) return wait_service_space(t, svc_idx, abi::OpCode::kOpen, should_resched);
    abi::IpcMsg& msg = svc.at(svc.tail);
    msg = abi::IpcMsg{};
    msg.req_id = new_req_id();
    msg.client_id = t->pid;
    msg.client_uid = t->uid;
    msg.client_gid = t->gid;
    msg.op = static_cast<uint32_t>(abi::OpCode::kOpen);
    msg.file_offset = sqe.op_flags & ~abi::kOpenCloseOnExec;
    msg.fid = 0;
    if (!fill_ipc_path(t, svc, msg, sub, sub_len)) {
        return abi::kErrNoMem;
    }
    ++svc.tail;
    wake_service_waiters(svc_idx);
    t->set_state(TaskState::kBlocked);
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
    t->blocked_needs_reply = true;
    await_reply(*t);
    t->pending_ipc_done = false;
    t->pending_ipc_svc = static_cast<uint16_t>(svc_idx);
    t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kOpen);
    t->pending_open_flags = sqe.op_flags;
    t->pending_open_epoch = g_services[svc_idx].epoch;
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t put_stat(const abi::Sqe& sqe, const abi::StatInfo& info);
int32_t stat_boot_module(const abi::Sqe& sqe, uint32_t i);

int32_t builtin_path(Task* t, const abi::Sqe& sqe, const char* resolved, size_t resolved_len, bool stat) {
    auto found = [&](FdKind kind, uint32_t fid = 0, uint32_t service = 0) {
        if (!stat) return alloc_fd(t, kind, service, sqe.op_flags, fid);
        if (kind == FdKind::kBootElf) return stat_boot_module(sqe, fid);
        return put_stat(sqe, {.inode = 0, .kind = kind == FdKind::kVfsDir ? 2u : 4u, .size = 0, .blocks = 0});
    };
    if (str_eq(resolved, resolved_len, "/dev/ticks")) {
        return found(FdKind::kTicks);
    }
    if (str_eq(resolved, resolved_len, "/proc/ps")) {
        return found(FdKind::kProcPs);
    }
    if (str_eq(resolved, resolved_len, "/proc/args")) {
        return found(FdKind::kProcArgs);
    }
    if (str_eq(resolved, resolved_len, "/proc/argv")) {
        return found(FdKind::kProcArgv);
    }
    if (str_eq(resolved, resolved_len, "/proc/env")) {
        return found(FdKind::kProcEnv);
    }
    if (str_eq(resolved, resolved_len, "/proc/cwd")) {
        return found(FdKind::kProcCwd);
    }
    if (str_eq(resolved, resolved_len, "/proc/meminfo")) {
        return found(FdKind::kProcMeminfo);
    }
    if (str_eq(resolved, resolved_len, "/proc/shm")) {
        return found(FdKind::kProcShm);
    }
    if (str_eq(resolved, resolved_len, "/proc/taskstats")) return found(FdKind::kProcTaskStats);
    if (str_eq(resolved, resolved_len, "/proc/top")) {
        return found(FdKind::kProcTop);
    }
    if (str_eq(resolved, resolved_len, "/proc/mounts")) {
        return found(FdKind::kProcMounts);
    }
    if (resolved_len > 6 && prefix_matches(resolved, resolved_len, "/boot", 5)) {
        const char* mname = resolved + 6;
        const size_t mlen = resolved_len - 6;
        for (uint32_t i = 0; i < g_boot->module_count; ++i) {
            if (str_eq(mname, mlen, g_boot->modules[i].name)) {
                return found(FdKind::kBootElf, i);
            }
        }
        return abi::kErrNoEnt;
    }
    if (str_eq(resolved, resolved_len, "/dev/bus")) {
        return found(FdKind::kDevBus);
    }
    if (str_eq(resolved, resolved_len, "/dev/time")) {
        return found(FdKind::kDevTime);
    }
    if (str_eq(resolved, resolved_len, "/dev/kcons")) {
        if ((t->caps & (kCapSuper | kCapConsole)) == 0 && t->uid != 0) return abi::kErrPerm;
        if (!stat) {
            kern::SpinLockGuard guard(g_klog_lock);
            const int32_t cur = g_kcons_owner_id;
            if (cur >= 0 && cur != static_cast<int32_t>(t->pid)) {
                const Task* o = find_task_by_id(static_cast<uint32_t>(cur));
                if (o && o->state != TaskState::kExited && o->state != TaskState::kUnused) return abi::kErrExists;
            }
            // Everything logged so far went to the hardware directly.
            g_kcons_cursor = g_klog_seq;
            __atomic_store_n(&g_kcons_pending, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&g_kcons_owner_id, static_cast<int32_t>(t->pid), __ATOMIC_RELEASE);
        }
        return found(FdKind::kDevKcons);
    }
    if (str_eq(resolved, resolved_len, "/dev/klog")) {
        if ((t->caps & (kCapSuper | kCapConsole)) == 0 && t->uid != 0) return abi::kErrPerm;
        return found(FdKind::kDevKlog);
    }
    if (str_eq(resolved, resolved_len, "/dev/rtc")) {
        return found(FdKind::kDevRtc);
    }
    if (str_eq(resolved, resolved_len, "/dev/urandom")) {
        return found(FdKind::kDevUrandom);
    }
    if (str_eq(resolved, resolved_len, "/dev/pci")) {
        return found(FdKind::kDevPci);
    }
    if (str_eq(resolved, resolved_len, "/dev/acpi")) {
        return found(FdKind::kDevAcpi);
    }
    if (str_eq(resolved, resolved_len, "/dev/dt")) {
        return found(FdKind::kDevDt);
    }
    if (str_eq(resolved, resolved_len, "/dev/isa")) {
        return found(FdKind::kDevIsa);
    }
    if (str_eq(resolved, resolved_len, "/dev/null")) {
        return found(FdKind::kDevNull);
    }
    if (str_eq(resolved, resolved_len, "/dev/zero")) {
        return found(FdKind::kDevZero);
    }
    if (str_eq(resolved, resolved_len, "/proc/limits")) {
        return found(FdKind::kProcLimits);
    }
    if (str_eq(resolved, resolved_len, "/proc/cpuidle")) {
        return found(FdKind::kProcCpuidle);
    }
    if (str_eq(resolved, resolved_len, "/proc/loadavg")) {
        return found(FdKind::kProcLoadAvg);
    }
    if (str_eq(resolved, resolved_len, "/proc/uptime")) {
        return found(FdKind::kProcUptime);
    }
    if (str_eq(resolved, resolved_len, "/proc/cpuinfo")) {
        return found(FdKind::kProcCpuinfo);
    }
    if (str_eq(resolved, resolved_len, "/proc/iommu")) {
        return found(FdKind::kProcIommu);
    }
    if (str_eq(resolved, resolved_len, abi::kCpuTopoPath)) {
        return found(FdKind::kProcCpuTopo);
    }
    if (str_eq(resolved, resolved_len, "/proc/rtc")) {
        return found(FdKind::kProcRtc);
    }
    if (str_eq(resolved, resolved_len, "/proc/cmdline")) {
        return found(FdKind::kProcCmdline);
    }
    if (str_eq(resolved, resolved_len, "/proc/version")) {
        return found(FdKind::kProcVersion);
    }
    if (str_eq(resolved, resolved_len, "/proc/perf")) {
        return found(FdKind::kProcPerf);
    }
    if (str_eq(resolved, resolved_len, "/dev/power")) {
        return found(FdKind::kDevPower);
    }
    // Strip a single trailing '/' for directory opens (e.g. "/proc/" -> "/proc").
    size_t dir_len = resolved_len;
    if (dir_len > 1 && resolved[dir_len - 1] == '/') --dir_len;
    if (str_eq(resolved, dir_len, "/"))     return found(FdKind::kVfsDir, 7);
    if (str_eq(resolved, dir_len, "/proc")) return found(FdKind::kVfsDir, 0);
    if (str_eq(resolved, dir_len, "/dev"))  return found(FdKind::kVfsDir, 2);
    if (str_eq(resolved, dir_len, "/net"))  return found(FdKind::kVfsDir, 3);
    if (str_eq(resolved, dir_len, "/tmp"))  return found(FdKind::kVfsDir, 4);
    if (str_eq(resolved, dir_len, "/etc"))  return found(FdKind::kVfsDir, 5);
    if (str_eq(resolved, dir_len, "/boot")) return found(FdKind::kVfsDir, 6);
    if (str_eq(resolved, dir_len, "/srv"))  return found(FdKind::kVfsDir, 8);
    if (dir_len > 6 && prefix_matches(resolved, dir_len, "/proc", 5)) {
        // Parse "/proc/<pid>" or "/proc/<pid>/status"
        size_t p = 6;
        uint32_t pid = 0;
        bool any = false;
        while (p < dir_len && resolved[p] >= '0' && resolved[p] <= '9') {
            pid = pid * 10u + static_cast<uint32_t>(resolved[p++] - '0');
            any = true;
        }
        if (any && p == dir_len) {
            if (!find_task_by_id(pid)) return abi::kErrNoEnt;
            return found(FdKind::kVfsDir, 1);
        }
        if (any && str_eq(resolved + p, dir_len - p, "/status")) {
            Task* target = find_task_by_id(pid);
            if (!target) return abi::kErrNoEnt;
            if ((t->caps & kCapSuper) == 0 && target->pid != t->pid && target->uid != t->uid) {
                return abi::kErrPerm;
            }
            return found(FdKind::kProcStatus, pid, target->id_round);
        }
        if (any && str_eq(resolved + p, dir_len - p, "/fds")) {
            Task* target = find_task_by_id(pid);
            if (!target) return abi::kErrNoEnt;
            if ((t->caps & kCapSuper) == 0 && target->pid != t->pid && target->uid != t->uid) {
                return abi::kErrPerm;
            }
            return found(FdKind::kProcFds, pid);
        }
    }
    if (str_eq(resolved, resolved_len, "/dev/remote") && abi::atomic_load_acq(&g_core1_online) != 0) {
        return found(FdKind::kRemote);
    }
    return abi::kErrNoEnt;
}

int32_t prefix_service(const char* resolved, size_t resolved_len) {
    int32_t best_svc = -1;
    size_t best_len = 0;
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && g_services[i].is_prefix &&
            g_services[i].path.size() > best_len &&
            (prefix_matches(resolved, resolved_len, g_services[i].path.data(), g_services[i].path.size()) ||
             str_eq(resolved, resolved_len, g_services[i].path.data()))) {
            best_svc = static_cast<int32_t>(i);
            best_len = g_services[i].path.size();
        }
    }
    return best_svc;
}

int32_t handle_open(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kOpen)) {
        release_pending_path_shm(t);
        const int32_t fd = t->pending_ipc_status < 0 ? t->pending_ipc_status
                         : alloc_fd(t, FdKind::kService, t->pending_ipc_svc, t->pending_open_flags,
                                    static_cast<uint32_t>(t->pending_ipc_status), t->pending_open_epoch);
        if (fd < 0) give_up_open(*t);
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        return fd;
    }
    kern::String raw_path;
    const int32_t cerr = copy_user_path(static_cast<hal::VirtAddr>(sqe.addr), sqe.len, raw_path);
    if (cerr != abi::kErrOk) {
        return cerr;
    }
    kern::String norm_path;
    if (!resolve_task_path(t, raw_path.c_str(), raw_path.size(), norm_path)) {
        return abi::kErrNoEnt;
    }
    const char* resolved = norm_path.c_str();
    const size_t resolved_len = norm_path.size();

    // 1. Exact-match registered user-space Plan 9 servers first (e.g., /dev/cons, /tmp/note).
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && !g_services[i].is_prefix &&
            str_eq(resolved, resolved_len, g_services[i].path.data())) {
            if (abi::must_create(sqe.op_flags)) return abi::kErrExists;
            if (g_services[i].open_notify) return forward_open(t, static_cast<uint32_t>(i), ".", 1, sqe, should_resched);
            return alloc_fd(t, FdKind::kService, static_cast<uint32_t>(i), sqe.op_flags, 0, g_services[i].epoch);
        }
    }

    // 2. Longest-prefix match for mounted Plan 9 filesystem servers (e.g., /ext2 -> /ext2/etc/hostname).
    const int32_t best_svc = prefix_service(resolved, resolved_len);
    if (best_svc >= 0) {
        const size_t best_len = g_services[best_svc].path.size();
        const bool is_root = (resolved_len == best_len);
        const char* sub = is_root ? "." : (resolved + best_len + 1);
        const size_t sub_len = is_root ? 1u : (resolved_len - best_len - 1);
        return forward_open(t, static_cast<uint32_t>(best_svc), sub, sub_len, sqe, should_resched);
    }

    return builtin_path(t, sqe, resolved, resolved_len, false);
}

int32_t put_stat(const abi::Sqe& sqe, const abi::StatInfo& info) {
    const auto to = static_cast<hal::VirtAddr>(sqe.aux[0]);
    return to == 0 || copy_to_user(to, &info, sizeof(info)) ? abi::kErrOk : abi::kErrPerm;
}

int32_t stat_boot_module(const abi::Sqe& sqe, uint32_t i) {
    const auto size = static_cast<uint32_t>(g_boot->modules[i].size);
    return put_stat(sqe, {.inode = i + 1u, .kind = 1, .size = size, .blocks = (size + 511u) / 512u});
}

// Asks a server about a path below it, or about its open file fid; the call waits for the reply.
int32_t send_meta_op(Task* t, uint32_t svc_idx, abi::OpCode op, uint32_t op_flags, const char* sub, size_t sub_len, uint32_t fid,
                     bool* should_resched) {
    ServiceEndpoint& svc = g_services[svc_idx];
    if (!svc.room()) return wait_service_space(t, svc_idx, op, should_resched);
    abi::IpcMsg& msg = svc.at(svc.tail);
    msg = abi::IpcMsg{};
    msg.req_id = new_req_id();
    msg.client_id = t->pid;
    msg.client_uid = t->uid;
    msg.client_gid = t->gid;
    msg.file_offset = op_flags;
    msg.op = static_cast<uint32_t>(op);
    msg.fid = fid;
    if (fid == 0 && !fill_ipc_path(t, svc, msg, sub, sub_len)) {
        return abi::kErrNoMem;
    }
    ++svc.tail;
    wake_service_waiters(svc_idx);
    t->set_state(TaskState::kBlocked);
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
    t->blocked_needs_reply = true;
    await_reply(*t);
    t->pending_ipc_done = false;
    t->pending_ipc_op = static_cast<uint8_t>(op);
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t stat_open_file(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (!process_of(t).fds.open(sqe.handle)) return abi::kErrBadFd;
    const FdEntry& fd = process_of(t).fds[sqe.handle];
    if (fd.kind == FdKind::kVfsDir) return put_stat(sqe, {.inode = 0, .kind = 2, .size = 0, .blocks = 0});
    if (fd.kind == FdKind::kBootElf && fd.server_fid < g_boot->module_count) return stat_boot_module(sqe, fd.server_fid);
    const ServiceEndpoint* svc = service_of(fd);
    if (!svc || fd.server_fid == 0 || !svc->files) return put_stat(sqe, {.inode = 0, .kind = 4, .size = 0, .blocks = 0});
    return send_meta_op(t, fd.service_idx, abi::OpCode::kStat, 0, nullptr, 0, fd.server_fid, should_resched);
}

int32_t handle_prefix_meta_op(Task* t, const abi::Sqe& sqe, abi::OpCode op, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(op)) {
        release_pending_path_shm(t);
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        const int32_t st = t->pending_ipc_status;
        if (op == abi::OpCode::kStat && st >= 0) {
            const uint32_t u = static_cast<uint32_t>(st), size = u & 0x0FFFFFFFu;
            return put_stat(sqe, {.inode = 0, .kind = (u >> 28) & 0xFu, .size = size, .blocks = (size + 511u) / 512u});
        }
        return st;
    }
    if (op == abi::OpCode::kStat && sqe.addr == 0) return stat_open_file(t, sqe, should_resched);
    kern::String raw_path;
    const int32_t cerr = copy_user_path(static_cast<hal::VirtAddr>(sqe.addr), sqe.len, raw_path);
    if (cerr != abi::kErrOk) {
        return cerr;
    }
    kern::String path_str;
    if (!resolve_task_path(t, raw_path.c_str(), raw_path.size(), path_str)) {
        return abi::kErrNoEnt;
    }
    const char* path = path_str.c_str();
    const size_t plen = path_str.size();
    if (op == abi::OpCode::kStat) {
        for (size_t i = 0; i < g_services.size(); ++i) {
            const ServiceEndpoint& svc = g_services[i];
            if (svc.active && !svc.is_prefix && str_eq(path, plen, svc.path.data()))
                return (sqe.op_flags & abi::kStatMount) ? abi::kErrNotImpl : put_stat(sqe, {.inode = 0, .kind = 4, .size = 0, .blocks = 0});
        }
    }
    const int32_t best_svc = prefix_service(path, plen);
    if (op == abi::OpCode::kStat && (sqe.op_flags & abi::kStatMount) != 0) {
        if (best_svc < 0 || !g_services[best_svc].fs_space) return abi::kErrNotImpl;
        const auto& mount = g_services[best_svc].path;
        if (mount.size() >= sqe.aux[1]) return abi::kErrTooBig;
        const auto out = static_cast<hal::VirtAddr>(sqe.aux[0]);
        return copy_to_user(out, mount.data(), mount.size() + 1) ? abi::kErrOk : abi::kErrPerm;
    }
    if (best_svc < 0)
        return op == abi::OpCode::kStat ? builtin_path(t, sqe, path, plen, true) : abi::kErrNoEnt;
    const ServiceEndpoint& svc = g_services[best_svc];
    const size_t best_len = svc.path.size();
    const bool is_root = (plen == best_len);
    if (op == abi::OpCode::kStat && is_root && !svc.files) return put_stat(sqe, {.inode = 0, .kind = 2, .size = 0, .blocks = 0});
    return send_meta_op(t, static_cast<uint32_t>(best_svc), op, sqe.op_flags, is_root ? "." : path + best_len + 1,
                        is_root ? 1u : plen - best_len - 1, 0, should_resched);
}

int32_t handle_unlink(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    return handle_prefix_meta_op(t, sqe, abi::OpCode::kUnlink, should_resched);
}

int32_t handle_rename(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kRename)) {
        release_pending_path_shm(t);
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        return t->pending_ipc_status;
    }
    if (sqe.aux[1] == 0 || sqe.aux[1] >= abi::kPathMax) {
        return abi::kErrInval;
    }
    kern::String raw_src, raw_dst;
    const int32_t err_s = copy_user_path(static_cast<hal::VirtAddr>(sqe.addr), sqe.len, raw_src);
    if (err_s != abi::kErrOk) return err_s;
    const int32_t err_d = copy_user_path(static_cast<hal::VirtAddr>(sqe.aux[0]),
                                         static_cast<uint32_t>(sqe.aux[1]), raw_dst);
    if (err_d != abi::kErrOk) return err_d;
    kern::String src_str, dst_str;
    if (!resolve_task_path(t, raw_src.c_str(), raw_src.size(), src_str) ||
        !resolve_task_path(t, raw_dst.c_str(), raw_dst.size(), dst_str)) {
        return abi::kErrNoEnt;
    }
    const char* src = src_str.c_str();
    const size_t slen = src_str.size();
    const char* dst = dst_str.c_str();
    const size_t dlen = dst_str.size();

    int32_t best_svc = -1;
    size_t best_len = 0;
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && g_services[i].is_prefix && g_services[i].path.size() > best_len &&
            prefix_matches(src, slen, g_services[i].path.data(), g_services[i].path.size()) &&
            prefix_matches(dst, dlen, g_services[i].path.data(), g_services[i].path.size())) {
            best_svc = static_cast<int32_t>(i);
            best_len = g_services[i].path.size();
        }
    }
    if (best_svc < 0) return abi::kErrNoEnt;
    ServiceEndpoint& svc = g_services[best_svc];
    if (!svc.room()) return wait_service_space(t, static_cast<uint32_t>(best_svc), abi::OpCode::kRename, should_resched);
    const char* ssub = src + best_len + 1;
    const size_t sslen = slen - best_len - 1;
    const char* dsub = dst + best_len + 1;
    const size_t dslen = dlen - best_len - 1;

    abi::IpcMsg& msg = svc.at(svc.tail);
    msg = abi::IpcMsg{};
    msg.req_id = new_req_id();
    msg.client_id = t->pid;
    msg.client_uid = t->uid;
    msg.client_gid = t->gid;
    msg.op = static_cast<uint32_t>(abi::OpCode::kRename);
    if (!fill_ipc_rename_paths(t, svc, msg, ssub, sslen, dsub, dslen)) {
        return abi::kErrNoMem;
    }
    ++svc.tail;
    wake_service_waiters(static_cast<uint32_t>(best_svc));
    t->set_state(TaskState::kBlocked);
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
    t->blocked_needs_reply = true;
    await_reply(*t);
    t->pending_ipc_done = false;
    t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kRename);
    *should_resched = true;
    return abi::kErrAgain;
}

ShmObject* shm_obj_locked(uint32_t shm_id) {
    if (shm_id == 0 || shm_id > g_shm.size()) return nullptr;
    ShmObject& o = g_shm[shm_id - 1u];
    return o.pa0 != 0 ? &o : nullptr;
}

void shm_unref(uint32_t shm_id, uint32_t n);

// Memory that devices may still write to when the process they got it from has ended.
struct DmaKeep {
    uint32_t pid;     // 0 = free entry
    uint32_t devices; // PciDevice::dma_keep of so many
    bool ended;       // without stopping them: pages and shms hold its memory
    kern::PageArray pages;
    kern::Vec<kern::ShmRef> shms;
};
kern::Table<DmaKeep> g_dma_keeps;

size_t dma_kept_pages(const DmaKeep& k) {
    size_t n = k.pages.size();
    kern::SpinLockGuard sg(g_shm_lock);
    for (const kern::ShmRef& r : k.shms)
        if (const ShmObject* o = shm_obj_locked(r.id)) n += o->npages;
    return n;
}

void log_dma_kept(const PciDevice& d, const DmaKeep& k, const char* what) {
    kern::String out;
    out.fmt("[kern] pci %02x:%02x.%u %s %llu KiB of driver #%u\n", d.bus, d.slot, d.func, what,
            static_cast<unsigned long long>(dma_kept_pages(k)) * (g_boot->page_size / 1024u), k.pid);
    kwrite(out.c_str());
}

// The device does no DMA any more.
void dma_forget(PciDevice& d) {
    if (d.dma_keep == 0) return;
    DmaKeep& k = g_dma_keeps[d.dma_keep - 1u];
    d.dma_keep = 0;
    if (--k.devices != 0) return;
    if (k.ended) {
        log_dma_kept(d, k, "stopped, frees");
        for (const kern::ShmRef& r : k.shms) shm_unref(r.id, 1);
        k.shms.release();
        k.pages.free_all_and_clear(g_pmm);
    }
    k = DmaKeep{};
}

DmaKeep* dma_keep_of(uint32_t pid) {
    for (size_t i = 0; pid != 0 && i < g_dma_keeps.size(); ++i)
        if (g_dma_keeps[i].pid == pid && !g_dma_keeps[i].ended) return &g_dma_keeps[i];
    return nullptr;
}

int32_t set_dma_keep(const Task& t, const abi::Sqe& sqe) {
    const uint32_t bdf = static_cast<uint32_t>(sqe.aux[0]);
    for (PciDevice& d : g_pci_devs) {
        if (d.bus != ((bdf >> 8) & 0xFFu) || d.slot != ((bdf >> 3) & 0x1Fu) || d.func != (bdf & 0x7u)) continue;
        if (t.pid == 0 || (t.pid != d.owner_pid && t.pid != d.dma_pid)) return abi::kErrPerm;
        if (sqe.aux[1] > 1) return abi::kErrInval;
        dma_forget(d);
        if (sqe.aux[1] == 0) return abi::kErrOk;
        size_t i = 0;
        if (const DmaKeep* k = dma_keep_of(t.pid)) while (&g_dma_keeps[i] != k) ++i;
        else while (i < g_dma_keeps.size() && g_dma_keeps[i].pid != 0) ++i;
        if (!g_dma_keeps.reserve(i + 1u)) return abi::kErrNoMem;
        g_dma_keeps[i].pid = t.pid;
        ++g_dma_keeps[i].devices;
        d.dma_keep = static_cast<uint32_t>(i + 1u);
        return abi::kErrOk;
    }
    return abi::kErrNoEnt;
}

bool shm_can_access_locked(uint32_t task_slot, uint32_t shm_id) {
    const ShmObject* o = shm_obj_locked(shm_id);
    return o && (o->sealed || o->allowed.has(task_slot));
}

hal::PhysAddr shm_page_pa(uint32_t shm_id, size_t page) {
    kern::SpinLockGuard sg(g_shm_lock);
    const ShmObject* o = shm_obj_locked(shm_id);
    return (o && page < o->npages) ? o->page(page) : 0;
}

// User VA of SHM object sid in t's address space, or 0 when it is not mapped there.
hal::VirtAddr shm_user_va(Task* t, uint32_t sid) {
    const kern::ShmRef* r = process_of(t).vm.shm(sid);
    return r ? r->va : 0;
}

bool shm_can_access(uint32_t task_slot, uint32_t shm_id) {
    kern::SpinLockGuard sg(g_shm_lock);
    return shm_can_access_locked(task_slot, shm_id);
}

void shm_grant(uint32_t task_slot, uint32_t shm_id) {
    kern::SpinLockGuard sg(g_shm_lock);
    ShmObject* o = shm_obj_locked(shm_id);
    if (o) (void)o->allowed.add(task_slot); // out of memory leaves the access denied
}

void shm_grant_core1(uint32_t shm_id) {
    kern::SpinLockGuard sg(g_shm_lock);
    if (ShmObject* o = shm_obj_locked(shm_id)) (void)o->allowed.add(kShmCore1);
}

bool validate_shm_range(uint32_t shm_id, uint64_t offset, uint32_t len, uint64_t* out_cap = nullptr) {
    kern::SpinLockGuard sg(g_shm_lock);
    if (!shm_can_access_locked(process_idx(), shm_id)) return false;
    const uint64_t cap = static_cast<uint64_t>(g_shm[shm_id - 1u].npages) * g_boot->page_size;
    if (offset > cap || static_cast<uint64_t>(len) > cap - offset) return false;
    if (out_cap) *out_cap = cap;
    return true;
}

void shm_write_bytes(uint32_t shm_id, uint64_t offset, const void* src, size_t len) {
    const size_t psz = g_boot->page_size;
    const auto* bytes = static_cast<const uint8_t*>(src);
    size_t done = 0;
    while (done < len) {
        const size_t cur = static_cast<size_t>(offset) + done, pg = cur / psz, pg_off = cur % psz;
        const hal::PhysAddr pa = shm_page_pa(shm_id, pg);
        if (pa == 0) break;
        size_t chunk = psz - pg_off;
        if (chunk > len - done) chunk = len - done;
        g_hal->phys_write(pa + pg_off, bytes + done, chunk);
        done += chunk;
    }
}

// Copies bytes that already start at the read's file offset to the reader.
int32_t emit_read_span(const abi::Sqe& sqe, const void* data, size_t rem, bool nul_terminate_shm = true) {
    const uint8_t* ptr = reinterpret_cast<const uint8_t*>(data);
    const size_t copy_len = (rem < sqe.len) ? rem : sqe.len;
    if ((sqe.flags & abi::kSqeFlagShm) != 0) {
        const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
        if (!validate_shm_range(shm_id, sqe.offset, sqe.len)) {
            return abi::kErrInval;
        }
        if (copy_len > 0) {
            shm_write_bytes(shm_id, sqe.offset, ptr, copy_len);
        }
        if (nul_terminate_shm && copy_len < sqe.len) {
            const char nul = '\0';
            shm_write_bytes(shm_id, sqe.offset + copy_len, &nul, 1);
        }
        return static_cast<int32_t>(copy_len);
    }
    if (copy_len > 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), ptr, copy_len)) {
        return abi::kErrPerm;
    }
    return static_cast<int32_t>(copy_len);
}

// Pages that a process has of its own, or shares with others after a fork. Looks at every address it has reserved.
size_t resident_pages(const Task& p) {
    size_t n = 0;
    for (size_t i = 0; i < p.owned.size(); ++i) n += p.owned[i].pa != 0;
    if (!g_hal->aspace_query_page || p.aspace == hal::kInvalidAspace) return n;
    for (const Vma& v : p.vm.vmas)
        for (hal::VirtAddr va = v.start; va < v.end; va += g_boot->page_size) n += g_hal->aspace_query_page(p.aspace, va, nullptr, nullptr);
    return n;
}

int32_t emit_read_result(const abi::Sqe& sqe, const void* data, size_t data_len, bool nul_terminate_shm = true) {
    const size_t file_off = static_cast<size_t>(sqe.aux[1]);
    if (file_off >= data_len) {
        return 0;
    }
    return emit_read_span(sqe, reinterpret_cast<const uint8_t*>(data) + file_off, data_len - file_off, nul_terminate_shm);
}

// First bytes of a write to a virtual file, from the caller's buffer or its shared-memory segment.
bool write_payload(Task* t, const abi::Sqe& sqe, char* buf, size_t cap, size_t& n) {
    n = sqe.len < cap ? sqe.len : cap;
    if ((sqe.flags & abi::kSqeFlagShm) != 0) {
        const uint32_t sid = static_cast<uint32_t>(sqe.aux[0]);
        const hal::VirtAddr sva = shm_user_va(t, sid);
        return validate_shm_range(sid, sqe.offset, n) && sva != 0 &&
               copy_from_user(buf, sva + static_cast<hal::VirtAddr>(sqe.offset), n);
    }
    return n == 0 || copy_from_user(buf, static_cast<hal::VirtAddr>(sqe.addr), n);
}

int32_t handle_write(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == sqe.opcode) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        t->cqe_flags = t->pending_ipc_flags;
        t->pending_ipc_flags = 0;
        if (t->pending_ipc_status < 0) return t->pending_ipc_status;
        if (t->pending_ipc_status > 0 || (sqe.flags & abi::kSqeFlagWaitReply) != 0) return t->pending_ipc_status;
        return static_cast<int32_t>(sqe.len);
    }
    if (!process_of(t).fds.open(sqe.handle)) {
        return abi::kErrBadFd;
    }
    const FdEntry& fd = process_of(t).fds[sqe.handle];
    if ((fd.flags & abi::kOpenWrite) == 0) {
        return abi::kErrPerm;
    }
    const bool resize = sqe.opcode == static_cast<uint8_t>(abi::OpCode::kFtruncate);
    if (resize && (fd.kind != FdKind::kService || sqe.offset > 0x0FFFFFFFu ||
                   sqe.len != 0 || (sqe.flags & abi::kSqeFlagShm))) return abi::kErrInval;
    if (fd.kind == FdKind::kDevNull || fd.kind == FdKind::kDevZero) {
        return static_cast<int32_t>(sqe.len);
    }
    if (fd.kind == FdKind::kDevKcons) {
        if (!(g_boot->console_flags & abi::kConsoleScreenKeyboard) || !g_hal->console_write_screen ||
            g_kcons_owner_id != static_cast<int32_t>(t->pid)) return abi::kErrPerm;
        char text[256];
        size_t n = 0;
        if (!write_payload(t, sqe, text, sizeof(text), n)) return abi::kErrInval;
        kern::SpinLockGuard guard(g_klog_lock);
        g_hal->console_write_screen(text, n);
        return static_cast<int32_t>(n);
    }
    if (fd.kind == FdKind::kDevKlog) {
        // Servers log like the kernel does: into the ring and, through its owner, onto the console.
        const bool shm = (sqe.flags & abi::kSqeFlagShm) != 0;
        const uint32_t sid = static_cast<uint32_t>(sqe.aux[0]);
        char line[256];
        const size_t n = sqe.len < sizeof(line) ? sqe.len : sizeof(line);
        if (n == 0) return 0;
        const hal::VirtAddr sva = shm ? shm_user_va(t, sid) : 0;
        if (shm && (!validate_shm_range(sid, sqe.offset, n) || sva == 0)) return abi::kErrInval;
        const hal::VirtAddr src = static_cast<hal::VirtAddr>(shm ? sva + sqe.offset : sqe.addr);
        if (!copy_from_user(line, src, n)) return abi::kErrInval;
        kwrite_buf(line, n);
        return static_cast<int32_t>(n);
    }
    if (fd.kind == FdKind::kProcCpuidle) {
        hal::IdleStateSpec spec{};
        if ((t->caps & kCapSuper) == 0) return abi::kErrPerm;
        if (sqe.len != sizeof(spec) || !copy_from_user(&spec, static_cast<hal::VirtAddr>(sqe.addr), sizeof(spec))) return abi::kErrInval;
        spec.name[sizeof(spec.name) - 1u] = '\0';
        if (!g_hal->idle_state_add || !g_hal->idle_state_add(spec)) return abi::kErrInval;
        update_idle_states();
        return static_cast<int32_t>(sizeof(spec));
    }
    if (fd.kind == FdKind::kProcPerf) {
        char cmd[32]{};
        size_t clen = 0;
        if (!write_payload(t, sqe, cmd, sizeof(cmd) - 1, clen)) return abi::kErrInval;
        auto stop_sampling = [] {
            __atomic_store_n(&g_pc_on, false, __ATOMIC_RELEASE);
            while (__atomic_load_n(&g_pc_users, __ATOMIC_ACQUIRE)) {} // ticks still using the ring
        };
        if (cmd[0] == 'o' && cmd[1] == 'f' && cmd[2] == 'f') stop_sampling(), g_pc_ring.release();
        if (cmd[0] == 'o' && cmd[1] == 'n') {
            stop_sampling();
            size_t want = 0;
            for (size_t i = 2; i < clen && (cmd[i] == ' ' || (cmd[i] >= '0' && cmd[i] <= '9')); ++i)
                if (cmd[i] != ' ' && want < (size_t{1} << 24)) want = want * 10 + static_cast<size_t>(cmd[i] - '0');
            want = want ? want : kPcDefaultSamples;
            if (want != g_pc_ring.size()) {
                g_pc_ring.release();
                if (g_pc_ring.reserve(want))
                    for (size_t i = 0; i < want; ++i) g_pc_ring.push_back(PcSample{0u, 0u, 0u});
            }
            __atomic_store_n(&g_pc_pos, 0u, __ATOMIC_RELEASE);
            if (!g_pc_ring.empty()) __atomic_store_n(&g_pc_on, true, __ATOMIC_RELEASE);
        }
        g_perf_syscalls = 0;
        g_perf_irq_waits = 0;
        g_perf_irq_timeouts = 0;
        g_perf_irq_hits = 0;
        g_cow_faults = 0;
        g_demand_faults = 0;
        __atomic_store_n(&g_kern_lock_spins, 0u, __ATOMIC_RELAXED);
        for (size_t i = 0; i < g_task_count; ++i) {
            g_tasks[i].cpu_ticks = 0;
            g_tasks[i].child_cpu_ticks = 0;
            g_tasks[i].syscalls = 0;
            g_tasks[i].switches = 0;
        }
        return static_cast<int32_t>(sqe.len);
    }
    if (fd.kind == FdKind::kProcRtc) {
        char cmd[32]{};
        size_t n = 0;
        if (!write_payload(t, sqe, cmd, sizeof(cmd) - 1, n)) return abi::kErrInval;
        uint64_t val = 0;
        bool any = false;
        for (size_t i = 0; i < n && cmd[i] >= '0' && cmd[i] <= '9'; ++i) {
            val = val * 10ULL + static_cast<uint64_t>(cmd[i] - '0');
            any = true;
        }
        if (!any) return abi::kErrInval;
        const uint64_t elapsed = g_timer_ticks / 100u;
        g_rtc_base_secs = (val > elapsed) ? (val - elapsed) : 0ULL;
        return static_cast<int32_t>(sqe.len);
    }
    if (fd.kind == FdKind::kDevPower) {
        if ((t->caps & abi::kCapSuper) == 0 && t->uid != 0) return abi::kErrPerm;
        char cmd[16]{};
        size_t n = 0;
        if (!write_payload(t, sqe, cmd, sizeof(cmd) - 1, n)) return abi::kErrInval;
        while (n > 0 && (cmd[n - 1] == '\n' || cmd[n - 1] == '\r' || cmd[n - 1] == ' ')) --n;
        if (str_eq(cmd, n, "reboot") || str_eq(cmd, n, "reset") || str_eq(cmd, n, "poweroff") || str_eq(cmd, n, "halt")) {
            kcons_reclaim();
        }
        if (str_eq(cmd, n, "reboot") || str_eq(cmd, n, "reset")) {
            if (g_hal->reboot) g_hal->reboot();
            g_hal->shutdown();
        }
        if (str_eq(cmd, n, "poweroff") || str_eq(cmd, n, "halt")) {
            g_hal->shutdown();
        }
        return abi::kErrInval;
    }
    if (fd.kind == FdKind::kDevPci) {
        if ((t->caps & (abi::kCapSuper | abi::kCapServer)) == 0) {
            return abi::kErrPerm;
        }
        char cmd_buf[64];
        size_t n = sqe.len;
        if (n >= sizeof(cmd_buf)) n = sizeof(cmd_buf) - 1;
        if (n == 0) return abi::kErrInval;
        if (!copy_from_user(cmd_buf, static_cast<hal::VirtAddr>(sqe.addr), n)) {
            return abi::kErrPerm;
        }
        cmd_buf[n] = '\0';
        auto hex2 = [](const char* p, uint8_t& out) -> bool {
            uint8_t v = 0;
            for (int i = 0; i < 2; ++i) {
                char c = p[i];
                uint8_t d = 0;
                if (c >= '0' && c <= '9') d = static_cast<uint8_t>(c - '0');
                else if (c >= 'a' && c <= 'f') d = static_cast<uint8_t>(10 + c - 'a');
                else if (c >= 'A' && c <= 'F') d = static_cast<uint8_t>(10 + c - 'A');
                else return false;
                v = static_cast<uint8_t>((v << 4) | d);
            }
            out = v;
            return true;
        };
        bool is_bind = (n >= 13 && cmd_buf[0] == 'b' && cmd_buf[1] == 'i' &&
                        cmd_buf[2] == 'n' && cmd_buf[3] == 'd' && cmd_buf[4] == ' ');
        bool is_unbind = (n >= 14 && cmd_buf[0] == 'u' && cmd_buf[1] == 'n' &&
                          cmd_buf[2] == 'b' && cmd_buf[3] == 'i' &&
                          cmd_buf[4] == 'n' && cmd_buf[5] == 'd' && cmd_buf[6] == ' ');
        if (!is_bind && !is_unbind) return abi::kErrInval;
        const char* p = is_bind ? (cmd_buf + 5) : (cmd_buf + 7);
        uint8_t bus = 0, slot = 0;
        if (!hex2(p, bus) || p[2] != ':' || !hex2(p + 3, slot) || p[5] != '.' ||
            p[6] < '0' || p[6] > '7') {
            return abi::kErrInval;
        }
        const uint8_t func = static_cast<uint8_t>(p[6] - '0');
        for (size_t i = 0; i < g_pci_devs.size(); ++i) {
            PciDevice& d = g_pci_devs[i];
            if (d.bus == bus && d.slot == slot && d.func == func) {
                const bool dev_allowed =
                    ((t->caps & abi::kCapSuper) != 0) ||
                    ((t->caps & (kCapServer | kCapSpawn)) == (kCapServer | kCapSpawn)) ||
                    (d.owner_pid != 0 && d.owner_pid == t->pid) ||
                    (d.cls == abi::kPciClassStorage && (t->caps & kCapBlk) != 0) ||
                    (d.cls == abi::kPciClassNetwork && (t->caps & kCapNet) != 0) ||
                    (d.cls == abi::kPciClassDisplay && (t->caps & kCapConsole) != 0) ||
                    (d.cls == abi::kPciClassMultimedia && (t->caps & kCapConsole) != 0) ||
                    (d.cls == 0x0Cu && d.sub == 0x03u && (t->caps & (kCapConsole | kCapBlk | kCapNet)) != 0) ||
                    (d.vendor == abi::kPciVendVirtio && d.device == abi::kPciDevVirtioInpModern &&
                     (t->caps & kCapConsole) != 0) ||
                    (d.vendor == abi::kPciVendVirtio && (d.device == 0x1009u || d.device == 0x1049u) &&
                     (t->caps & kCapBlk) != 0);
                if (!dev_allowed) return abi::kErrPerm;
                if (is_bind && d.owner_pid != 0 && d.owner_pid != t->pid && (t->caps & abi::kCapSuper) == 0) {
                    return abi::kErrPerm;
                }
                if (is_unbind) {
                    pci_stop_dma(d);
                    d.driver[0] = '\0';
                    d.owner_pid = d.dma_pid = 0;
                    return static_cast<int32_t>(n);
                }
                const char* drv = p + 7;
                while (*drv == ' ') ++drv;
                size_t dn = 0;
                while (drv[dn] != '\0' && drv[dn] != '\n' && drv[dn] != ' ' &&
                       dn + 1 < sizeof(d.driver)) {
                    d.driver[dn] = drv[dn];
                    ++dn;
                }
                d.driver[dn] = '\0';
                // Optional trailing owner PID: "bind BB:SS.F <drv> <pid>"
                const char* pidp = drv + dn;
                while (*pidp != '\0' && *pidp != '\n' && *pidp != ' ') ++pidp;
                while (*pidp == ' ') ++pidp;
                uint32_t opid = 0;
                if (*pidp >= '0' && *pidp <= '9') {
                    while (*pidp >= '0' && *pidp <= '9') {
                        opid = opid * 10u + static_cast<uint32_t>(*pidp - '0');
                        ++pidp;
                    }
                }
                d.owner_pid = opid;
                if (g_hal && g_hal->pci_read32 && g_hal->pci_write32) {
                    pci_enable_bridges(d);
                    const uint32_t cur = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu;
                    const uint32_t en = pci_command_for_driver(d, cur);
                    g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, en);
                    d.cmd = static_cast<uint16_t>(
                        g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu);
                }
                return static_cast<int32_t>(n);
            }
        }
        return abi::kErrNoEnt;
    }
    if (fd.kind == FdKind::kProcEnv) {
        const size_t n = sqe.len;
        if (n > arg_max_bytes()) return abi::kErrTooBig;
        if (!process_of(t).env.reserve(n)) return abi::kErrNoMem;
        const bool copied = n == 0 || copy_from_user(process_of(t).env.data(), static_cast<hal::VirtAddr>(sqe.addr), n);
        const bool whole = copied && (n == 0 || process_of(t).env.data()[n - 1] == '\0');
        process_of(t).env.set_size(whole ? n : 0);
        if (!whole) return copied ? abi::kErrInval : abi::kErrPerm;
        return static_cast<int32_t>(n);
    }
    if (fd.kind == FdKind::kPipeWrite || fd.kind == FdKind::kSocket) {
        const uint32_t pidx = (fd.kind == FdKind::kSocket) ? fd.server_fid : fd.service_idx;
        if (!active_pipe(pidx)) {
            return abi::kErrBadFd;
        }
        Pipe& p = g_pipes[pidx];
        if (fd.kind == FdKind::kPipeWrite && p.read_open == 0) {
            // POSIX: SIGPIPE is raised once the syscall completes; its default action ends the writer.
            t->pending_sig_mask |= 1u << abi::kSigPipe;
            return abi::kErrReset;
        }
        const bool use_shm = (sqe.flags & abi::kSqeFlagShm) != 0;
        hal::VirtAddr src_va = static_cast<hal::VirtAddr>(sqe.addr);
        uint32_t n = sqe.len;
        if (use_shm) {
            const uint32_t sid = static_cast<uint32_t>(sqe.aux[0]);
            const hal::VirtAddr sva = shm_user_va(t, sid);
            if (!validate_shm_range(sid, sqe.offset, n) || sva == 0) {
                return abi::kErrInval;
            }
            src_va = sva + static_cast<hal::VirtAddr>(sqe.offset);
        }
        const uint32_t avail = p.space();
        if (n > avail) n = n <= kPipeBuf ? 0 : avail;
        if (n == 0) {
            if (sqe.len && nonblocking(fd, sqe)) return abi::kErrWouldBlock;
            // A producer may fill the pipe before the shell has spawned the
            // next stage on another CPU. Wake on a read or last reader close.
            if (sqe.len && (sqe.flags & abi::kSqeFlagWaitReply)) {
                t->wait_on(WaitOn::kPipe, pidx);
                t->blocked_pipe_idx = static_cast<int32_t>(pidx);
                t->blocked_pipe_dir = 2;
                *should_resched = true;
            }
            return abi::kErrAgain;
        }
        uint32_t done = 0;
        while (done < n) {
            const uint32_t at = p.tail & (p.cap - 1u);
            const uint32_t chunk = n - done < p.cap - at ? n - done : p.cap - at;
            if (!copy_from_user(p.buf + at, src_va + done, chunk)) {
                if (done == 0) return abi::kErrPerm;
                break;
            }
            p.tail += chunk;
            done += chunk;
        }
        if (fd.kind == FdKind::kSocket && !use_shm && sqe.aux[0] != 0) {
            const uint32_t pshm = static_cast<uint32_t>(sqe.aux[0]);
            if (!shm_can_access(process_idx(), pshm)) return abi::kErrPerm;
            p.passed_shm = pshm;
        }
        wake_pipe_waiters(pidx, 1);
        wake_pipe_pollers(p);
        return static_cast<int32_t>(done);
    }
    ServiceEndpoint* const server = service_of(fd);
    if (!server) return no_service(fd);
    ServiceEndpoint& svc = *server;
    abi::IpcMsg msg{};
    msg.req_id = new_req_id();
    msg.client_id = t->pid;
    msg.client_uid = t->uid;
    msg.client_gid = t->gid;
    if (resize && (!svc.is_prefix || svc.remote_cpu != 0)) return abi::kErrNotImpl;
    msg.op = sqe.opcode;
    msg.file_offset = resize ? sqe.offset : sqe.aux[1];
    msg.fid = fd.server_fid;
    msg.reserved = resize ? 0 : nonblock_flag(svc, fd, sqe) | append_flag(fd.flags);
    uint32_t pass_cap = 0;
    if (!resize && (sqe.flags & abi::kSqeFlagPassFd) != 0) {
        if (svc.remote_cpu != 0) return abi::kErrNotImpl;
        const uint32_t cfd = static_cast<uint32_t>(sqe.aux[2]);
        if (!process_of(t).fds.open(cfd)) return abi::kErrBadFd;
        const FdEntry& cfe = process_of(t).fds[cfd];
        if (cfe.kind != FdKind::kCap || cfe.service_idx == 0) return abi::kErrInval;
        pass_cap = cfe.service_idx;
        msg.reserved |= abi::kIpcFlagPassFd;
        msg.file_offset = pass_cap;
    }
    if ((msg.reserved & abi::kIpcFlagNonBlock) && svc.terminal && !svc.room()) return abi::kErrWouldBlock;

    if ((sqe.flags & abi::kSqeFlagShm) != 0) {
        const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
        if (!validate_shm_range(shm_id, sqe.offset, sqe.len)) {
            return abi::kErrInval;
        }
        svc.last_client_slot = process_idx();
        if (svc.remote_cpu != 0) {
            shm_grant_core1(shm_id);
        } else {
            shm_grant(svc.owner_task_idx, shm_id);
        }
        msg.len = sqe.len;
        msg.shm_id = shm_id;
        msg.shm_offset = static_cast<uint32_t>(sqe.offset);
        if (svc.remote_cpu != 0) {
            if (!g_xcore_to_core1.push(msg)) return abi::kErrAgain;
            ++g_zero_copy_writes;
            g_hal->ipi_send(g_sec_cpu_id);
        } else {
            if (!svc.room()) {
                return wait_service_space(t, fd.service_idx, static_cast<abi::OpCode>(sqe.opcode), should_resched);
            }
            if (pass_cap != 0) cap_retain(pass_cap);
            svc.at(svc.tail) = msg;
            ++g_zero_copy_writes;
            ++svc.tail;
            wake_service_waiters(fd.service_idx);
        }
        if ((sqe.flags & abi::kSqeFlagWaitReply) != 0) {
            t->set_state(TaskState::kBlocked);
            t->blocked_svc_idx = -1;
            t->blocked_req_id = msg.req_id;
            t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
            t->blocked_needs_reply = true;
            await_reply(*t, !service_is_streaming(svc));
            t->blocked_xcore = (svc.remote_cpu != 0);
            t->pending_ipc_done = false;
            t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kWrite);
            *should_resched = true;
            return abi::kErrAgain;
        }
        return static_cast<int32_t>(sqe.len);
    }

    uint32_t len = sqe.len;
    if (len > sizeof(abi::IpcMsg::data)) {
        len = sizeof(abi::IpcMsg::data);
    }
    msg.len = len;
    msg.shm_id = 0;
    msg.shm_offset = 0;
    if (len > 0 && !copy_from_user(msg.data, static_cast<hal::VirtAddr>(sqe.addr), len)) {
        return abi::kErrPerm;
    }
    if (svc.remote_cpu != 0) {
        if (!g_xcore_to_core1.push(msg)) return abi::kErrAgain;
        g_hal->ipi_send(g_sec_cpu_id);
    } else {
        if (!svc.room()) {
            return wait_service_space(t, fd.service_idx, static_cast<abi::OpCode>(sqe.opcode), should_resched);
        }
        if (pass_cap != 0) cap_retain(pass_cap);
        svc.at(svc.tail) = msg;
        ++svc.tail;
        wake_service_waiters(fd.service_idx);
    }
    // On SMP an exiting disk program can race cons-srv on the same UART.
    // Keep its inline write completion, but let the terminal drain before
    // resuming the caller. Pipes and redirected output do not use this path.
    // A resize has no payload to complete early; its status is the server's reply.
    const bool wait_reply = resize || (sqe.flags & abi::kSqeFlagWaitReply) != 0;
    const bool drain_console = t->reserve_stdio && svc.owner_task_idx != process_idx() && svc.terminal;
    if (wait_reply || drain_console) {
        t->set_state(TaskState::kBlocked);
        t->blocked_svc_idx = -1;
        t->blocked_req_id = msg.req_id;
        t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
        t->blocked_needs_reply = wait_reply;
        await_reply(*t, !service_is_streaming(svc));
        t->blocked_xcore = (svc.remote_cpu != 0);
        t->pending_ipc_done = false;
        t->pending_ipc_op = sqe.opcode;
        *should_resched = true;
        if (wait_reply) return abi::kErrAgain;
    }
    return static_cast<int32_t>(len);
}

// Counts the sampled task/PC (with_caller: task/PC/caller) keys in an open-addressed table and lists the most frequent.
void perf_pc_table(kern::String& out, uint32_t n, bool with_caller, uint32_t top) {
    struct Hit {
        uint32_t task;
        hal::Word pc, caller;
        uint32_t n;
    };
    size_t cap = 64;
    while (cap < 2u * n) cap *= 2;
    kern::Vec<Hit> tab;
    if (!tab.reserve(cap)) return;
    for (size_t i = 0; i < cap; ++i) tab.push_back(Hit{0u, 0u, 0u, 0u});
    for (uint32_t i = 0; i < n; ++i) {
        const PcSample sm = g_pc_ring[i];
        const hal::Word caller = with_caller ? sm.caller : 0;
        size_t h = (static_cast<size_t>(sm.pc) * 2654435761u ^ static_cast<size_t>(caller) * 40503u ^ sm.task) & (cap - 1);
        while (tab[h].n && (tab[h].task != sm.task || tab[h].pc != sm.pc || tab[h].caller != caller)) h = (h + 1) & (cap - 1);
        if (!tab[h].n) tab[h].task = sm.task, tab[h].pc = sm.pc, tab[h].caller = caller;
        ++tab[h].n;
    }
    for (uint32_t k = 0; k < top; ++k) {
        size_t best = cap;
        for (size_t h = 0; h < cap; ++h)
            if (tab[h].n && (best == cap || tab[h].n > tab[best].n)) best = h;
        if (best == cap) break;
        if (with_caller)
            out.fmt("call #%u %llx %llx %u\n", tab[best].task, static_cast<unsigned long long>(tab[best].pc),
                    static_cast<unsigned long long>(tab[best].caller), tab[best].n);
        else
            out.fmt("pc #%u %llx %u\n", tab[best].task, static_cast<unsigned long long>(tab[best].pc), tab[best].n);
        tab[best].n = 0;
    }
    tab.release();
}

void perf_pc_report(kern::String& out) {
    const uint32_t taken = __atomic_load_n(&g_pc_pos, __ATOMIC_ACQUIRE);
    const uint32_t n = taken < g_pc_ring.size() ? taken : static_cast<uint32_t>(g_pc_ring.size());
    out.fmt("pc samples=%u window=%u\n", taken, static_cast<uint32_t>(g_pc_ring.size()));
    perf_pc_table(out, n, false, 48);
    perf_pc_table(out, n, true, 48);
}

int32_t handle_read(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kRead)) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        t->cqe_flags = t->pending_ipc_flags;
        t->pending_ipc_flags = 0;
        if (t->pending_ipc_status < 0) return t->pending_ipc_status;
        if (t->pending_ipc_status > 0 || (sqe.flags & abi::kSqeFlagWaitReply) != 0) return t->pending_ipc_status;
        return static_cast<int32_t>(sqe.len);
    }
    if (!process_of(t).fds.open(sqe.handle)) {
        return abi::kErrBadFd;
    }
    const FdEntry& fd = process_of(t).fds[sqe.handle];
    if ((fd.flags & abi::kOpenRead) == 0) {
        return abi::kErrPerm;
    }
    if (fd.kind == FdKind::kPipeRead || fd.kind == FdKind::kSocket) {
        if (!active_pipe(fd.service_idx)) {
            return abi::kErrBadFd;
        }
        Pipe& p = g_pipes[fd.service_idx];
        const uint32_t avail = p.tail - p.head;
        if (avail == 0) {
            if (p.write_open == 0) return 0;
            if (nonblocking(fd, sqe)) return abi::kErrWouldBlock;
            t->wait_on(WaitOn::kPipe, fd.service_idx);
            t->blocked_pipe_idx = static_cast<int32_t>(fd.service_idx);
            t->blocked_pipe_dir = 1;
            *should_resched = true;
            return abi::kErrAgain;
        }
        const bool use_shm = (sqe.flags & abi::kSqeFlagShm) != 0;
        hal::VirtAddr dst_va = static_cast<hal::VirtAddr>(sqe.addr);
        uint32_t n = sqe.len;
        if (use_shm) {
            const uint32_t sid = static_cast<uint32_t>(sqe.aux[0]);
            const hal::VirtAddr sva = shm_user_va(t, sid);
            if (!validate_shm_range(sid, sqe.offset, n) || sva == 0) {
                return abi::kErrInval;
            }
            dst_va = sva + static_cast<hal::VirtAddr>(sqe.offset);
        }
        if (n > avail) n = avail;
        uint32_t done = 0;
        while (done < n) {
            const uint32_t at = p.head & (p.cap - 1u);
            const uint32_t chunk = n - done < p.cap - at ? n - done : p.cap - at;
            if (!copy_to_user(dst_va + done, p.buf + at, chunk)) {
                if (done > 0) wake_pipe_waiters(fd.service_idx, 2);
                if (done > 0) wake_pipe_pollers(p);
                return (done > 0) ? static_cast<int32_t>(done) : abi::kErrPerm;
            }
            p.head += chunk;
            done += chunk;
        }
        if (fd.kind == FdKind::kSocket && !use_shm && sqe.aux[0] != 0) {
            const uint32_t pshm = p.passed_shm;
            p.passed_shm = 0;
            if (pshm != 0) shm_grant(process_idx(), pshm);
            copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &pshm, sizeof(pshm));
        }
        wake_pipe_waiters(fd.service_idx, 2);
        wake_pipe_pollers(p);
        return static_cast<int32_t>(done);
    }
    if (fd.kind == FdKind::kTicks) {
        if (sqe.len < sizeof(uint64_t)) {
            return abi::kErrInval;
        }
        uint64_t ticks = g_timer_ticks;
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ticks, sizeof(ticks))) {
            return abi::kErrPerm;
        }
        return static_cast<int32_t>(sizeof(ticks));
    }
    if (fd.kind == FdKind::kProcFds) {
        Task* target = find_task_by_id(fd.server_fid);
        if (!target) return abi::kErrNoEnt;
        kern::String out;
        for (size_t i = 0; i < process_of(target).fds.size(); ++i) {
            const FdKind k = process_of(target).fds[i].kind;
            if (k == FdKind::kNone) continue;
            if (!out.empty()) out += ' ';
            out.fmt("%u:", static_cast<unsigned int>(i));
            if (k == FdKind::kService) {
                const ServiceEndpoint* svc = service_of(process_of(target).fds[i]);
                out.fmt("svc(%s)", svc ? svc->path.data() : "ended");
            } else if (k == FdKind::kTicks) { out += "ticks"; }
            else if (k == FdKind::kPipeRead) { out += "pipe-r"; }
            else if (k == FdKind::kPipeWrite) { out += "pipe-w"; }
            else if (k == FdKind::kSocket) { out += "sock"; }
            else { out += "vfs"; }
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcPerf) {
        kern::String out;
        out.fmt("ticks=%llu sw=%u sys=%u ipc=%u zc=%u irqw=%u irqh=%u irqto=%u cow=%u dem=%u cpus=%u lspin=%llu\n",
                static_cast<unsigned long long>(g_timer_ticks),
                g_context_switches, g_perf_syscalls, g_ipc_replies, g_zero_copy_writes,
                g_perf_irq_waits, g_perf_irq_hits, g_perf_irq_timeouts,
                g_cow_faults, g_demand_faults, g_online_cpu_count,
                static_cast<unsigned long long>(__atomic_load_n(&g_kern_lock_spins, __ATOMIC_RELAXED)));
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            const bool idle = __atomic_load_n(&g_per_cpu[c].idle, __ATOMIC_RELAXED) != 0u;
            const uint32_t idle_ticks = static_cast<uint32_t>(idle_time(g_per_cpu[c], g_hal->timer_now()) / g_tick_interval);
            out.fmt("cpu%u t=%u sw=%u sys=%u ipi=%u idle=%u it=%u wake=%u\n",
                    c, g_per_cpu[c].ticks, g_per_cpu[c].switches, g_per_cpu[c].syscalls,
                    g_per_cpu[c].ipi_count, idle ? 1u : 0u, idle_ticks, g_per_cpu[c].wakeups);
        }
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].state == TaskState::kUnused || g_tasks[i].state == TaskState::kExited) continue;
            const uint32_t core = (g_tasks[i].running_on_cpu >= 0)
                ? static_cast<uint32_t>(g_tasks[i].running_on_cpu)
                : g_tasks[i].last_cpu;
            out.fmt("#%u %s st=%c c=%u t=%u sw=%u sys=%u pg=%u\n",
                    g_tasks[i].id, g_tasks[i].name,
                    g_tasks[i].status_char(),
                    core, g_tasks[i].cpu_ticks, g_tasks[i].switches, g_tasks[i].syscalls,
                    static_cast<uint32_t>(g_tasks[i].owned.size()));
        }
        if (__atomic_load_n(&g_pc_on, __ATOMIC_ACQUIRE)) perf_pc_report(out);
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcTaskStats) {
        kern::String out;
        // Reserve before formatting so low memory returns an error instead of half a sample.
        if (!out.reserve(192 + g_task_count * 112)) return abi::kErrNoMem;
        const uint64_t now = g_hal->timer_now();
        uint64_t idle = 0;
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u))
            idle += idle_time(g_per_cpu[c], now);
        out.fmt("%llu %llu %u %u %llu %llu %u %u %u\n",
                static_cast<unsigned long long>(timer_to_us(now - g_clock_start)),
                static_cast<unsigned long long>(timer_to_us(idle)), g_online_cpu_count,
                static_cast<uint32_t>(g_boot->page_size / 1024),
                static_cast<unsigned long long>(g_pmm.total_usable_bytes() / 1024),
                static_cast<unsigned long long>(g_pmm.free_pages()) * (kern::Pmm::kPageSize / 1024),
                (g_load_avg[0] * 100 + 1024) / 2048, (g_load_avg[1] * 100 + 1024) / 2048,
                (g_load_avg[2] * 100 + 1024) / 2048);
        for (size_t i = 0; i < g_task_count; ++i) {
            Task& p = g_tasks[i];
            if (p.state == TaskState::kUnused || p.is_thread) continue;
            uint32_t ticks = __atomic_load_n(&p.cpu_ticks, __ATOMIC_RELAXED);
            char state = p.status_char();
            for_threads(p, [&](Task& thread) {
                ticks += __atomic_load_n(&thread.cpu_ticks, __ATOMIC_RELAXED);
                if (thread.runnable()) state = 'R';
            });
            const bool visible = (t->caps & kCapSuper) != 0 || p.pid == t->pid || p.uid == t->uid;
            const auto rss = visible ? static_cast<long long>(resident_pages(p)) : -1LL;
            char name[32];
            const char* command = p.name;
            if (visible && str_eq("elf-exec", sizeof("elf-exec") - 1, p.name) &&
                p.args.size() && p.args.data()[0]) {
                command = p.args.data();
                for (const char* c = command; *c; ++c) if (*c == '/' && c[1]) command = c + 1;
            }
            size_t n = 0;
            while (n + 1 < sizeof(name) && command[n]) {
                const auto c = static_cast<unsigned char>(command[n]);
                name[n++] = c >= 32 && c < 127 ? static_cast<char>(c) : '?';
            }
            name[n] = '\0';
            out.fmt("%u %u %u %c %u %lld %s\n", p.id, p.id_round,
                    static_cast<uint32_t>(p.uid), state, ticks, rss, name);
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcTop) {
        kern::String out;
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].state == TaskState::kUnused || g_tasks[i].state == TaskState::kExited) continue;
            if (!out.empty()) out += ' ';
            uint32_t nfd = 0;
            for (size_t f = 0; f < g_tasks[i].fds.size(); ++f) {
                if (g_tasks[i].fds[f].kind != FdKind::kNone) ++nfd;
            }
            const uint32_t core = (g_tasks[i].running_on_cpu >= 0)
                ? static_cast<uint32_t>(g_tasks[i].running_on_cpu)
                : g_tasks[i].last_cpu;
            out.fmt("#%u:%s(%c,c=%u,t=%u,sw=%u,pg=%u,fds=%u)",
                    g_tasks[i].id, g_tasks[i].name,
                    g_tasks[i].status_char(),
                    core, g_tasks[i].cpu_ticks, g_tasks[i].switches,
                    static_cast<uint32_t>(g_tasks[i].owned.size()), nfd);
        }
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            out.fmt(" c%u(t=%u,sw=%u)", c, g_per_cpu[c].ticks, g_per_cpu[c].switches);
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcMeminfo) {
        uint32_t shm_active = 0;
        {
            kern::SpinLockGuard sg(g_shm_lock);
            for (const ShmObject& o : g_shm) {
                if (o.pa0 != 0) ++shm_active;
            }
        }
        uint32_t active_tasks = 0;
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].state == TaskState::kRunnable || g_tasks[i].state == TaskState::kBlocked) ++active_tasks;
        }
        kern::String out;
        out.fmt("free_pages=%llu total_pages=%llu shm_active=%u c1_cache=%u tasks=%u cow=%u demand=%u pt=%u stack=%u",
                static_cast<unsigned long long>(g_pmm.free_pages()),
                static_cast<unsigned long long>(g_pmm.total_usable_bytes() >> 12),
                shm_active, static_cast<uint32_t>(g_c1_pmm.count), active_tasks,
                g_cow_faults, g_demand_faults, g_pt_pages_alloc, g_stack_grows);
        uint32_t zombies = 0;
        size_t zombie_pages = 0;
        for (uint32_t i : tasks_in(TaskState::kExited)) {
            if (g_tasks[i].is_thread) continue;
            ++zombies;
            zombie_pages += resident_pages(g_tasks[i]);
        }
        out.fmt(" shm_pages=%llu user_pages=%llu kernel_pages=%llu zombies=%u zombie_pages=%llu",
                static_cast<unsigned long long>(g_pmm.used_pages(kern::PageUse::kShm)),
                static_cast<unsigned long long>(g_pmm.used_pages(kern::PageUse::kUser)),
                static_cast<unsigned long long>(g_pmm.used_pages(kern::PageUse::kKernel)),
                zombies, static_cast<unsigned long long>(zombie_pages));
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcShm) {
        kern::String out;
        {
            kern::SpinLockGuard sg(g_shm_lock);
            for (size_t o = 0; o < g_shm.size(); ++o) {
                if (g_shm[o].pa0 == 0) continue;
                const auto id = static_cast<uint32_t>(o + 1u);
                out.fmt("id=%u pages=%u refs=%u owner=%u%s", id, g_shm[o].npages, g_shm[o].refs, g_shm[o].owner,
                        g_shm[o].owner == 0 || find_task_by_id(g_shm[o].owner) ? "" : "(ended)");
                for (size_t i = 0; i < g_task_count; ++i)
                    if (g_tasks[i].state != TaskState::kUnused && g_tasks[i].vm.shm(id)) out.fmt(" #%u:%s", g_tasks[i].id, g_tasks[i].name);
                out += '\n';
            }
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcCwd) {
        return emit_read_result(sqe, process_of(t).cwd.data(), process_of(t).cwd.size());
    }
    if (fd.kind == FdKind::kProcArgv) {
        return emit_read_result(sqe, process_of(t).args.data(), process_of(t).args.size(), false);
    }
    if (fd.kind == FdKind::kProcArgs) {
        // Legacy text form: the packed strings joined by single spaces.
        const size_t n = process_of(t).args.empty() ? 0u : process_of(t).args.size() - 1u;
        kern::ByteBuf text{};
        if (!text.reserve(n)) return abi::kErrNoMem;
        const char* src = process_of(t).args.data();
        for (size_t i = 0; i < n; ++i) text.data()[i] = src[i] == '\0' ? ' ' : src[i];
        text.set_size(n);
        const int32_t rc = emit_read_result(sqe, text.data(), n, false);
        text.release();
        return rc;
    }
    if (fd.kind == FdKind::kProcEnv) {
        return emit_read_result(sqe, process_of(t).env.data(), process_of(t).env.size());
    }
    if (fd.kind == FdKind::kBootElf) {
        if (fd.server_fid >= g_boot->module_count) return abi::kErrNoEnt;
        const hal::BootModule* mod = &g_boot->modules[fd.server_fid];
        const size_t off = static_cast<size_t>(sqe.aux[1]);
        if (off >= mod->size) return 0;
        return emit_read_span(sqe, mod->data + off, mod->size - off, false);
    }
    if (fd.kind == FdKind::kDevBus) {
        kern::String out;
        out.fmt("cons(kind=%u", g_boot->console_kind);
        if (g_boot->console_phys != 0) out.fmt(",mmio=0x%llx", static_cast<unsigned long long>(g_boot->console_phys));
        else if (g_boot->console_io_port != 0) out.fmt(",io=0x%x", g_boot->console_io_port);
        out.fmt(",irq=%u)", g_boot->console_irq);
        if (g_boot->blk_mmio_phys != 0 || g_boot->blk_io_port != 0) {
            if (g_boot->blk_mmio_phys != 0) out.fmt(" virtio-blk(mmio=0x%llx,irq=%u)", static_cast<unsigned long long>(g_boot->blk_mmio_phys), g_boot->blk_irq);
            else out.fmt(" virtio-blk(pci_io=0x%x,irq=%u)", g_boot->blk_io_port, g_boot->blk_irq);
        } else {
            for (size_t i = 0; i < g_pci_devs.size(); ++i) {
                const PciDevice& d = g_pci_devs[i];
                if (d.vendor == abi::kPciVendVirtio &&
                    (d.device == abi::kPciDevVirtioBlkLegacy || d.device == abi::kPciDevVirtioBlkModern)) {
                    out.fmt(" virtio-blk(pci=0x%llx,irq=%u)", static_cast<unsigned long long>(d.bars[0].addr), d.irq);
                    break;
                }
            }
        }
        if (g_boot->net_mmio_phys != 0 || g_boot->net_io_port != 0) {
            if (g_boot->net_mmio_phys != 0) out.fmt(" virtio-net(mmio=0x%llx,irq=%u)", static_cast<unsigned long long>(g_boot->net_mmio_phys), g_boot->net_irq);
            else out.fmt(" virtio-net(pci_io=0x%x,irq=%u)", g_boot->net_io_port, g_boot->net_irq);
        } else {
            for (size_t i = 0; i < g_pci_devs.size(); ++i) {
                const PciDevice& d = g_pci_devs[i];
                if (d.vendor == abi::kPciVendVirtio &&
                    (d.device == abi::kPciDevVirtioNetLegacy || d.device == abi::kPciDevVirtioNetModern)) {
                    out.fmt(" virtio-net(pci=0x%llx,irq=%u)", static_cast<unsigned long long>(d.bars[0].addr), d.irq);
                    break;
                }
                if (d.vendor == abi::kPciVendIntel && d.device == abi::kPciDevIntelE1000) {
                    out.fmt(" e1000-net(pci=0x%llx,irq=%u)", static_cast<unsigned long long>(d.bars[0].addr), d.irq);
                    break;
                }
            }
        }
        for (size_t i = 0; i < g_dt_bus_devs.size(); ++i) {
            const DtBusDev& d = g_dt_bus_devs[i];
            out.fmt(" dt:%s(mmio=0x%llx,size=0x%llx",
                    d.compat,
                    static_cast<unsigned long long>(d.reg_addr),
                    static_cast<unsigned long long>(d.reg_size));
            if (d.irq != 0) out.fmt(",irq=%u", d.irq);
            out += ')';
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevKcons) {
        if (__atomic_load_n(&g_kcons_owner_id, __ATOMIC_ACQUIRE) != static_cast<int32_t>(t->pid)) return abi::kErrBadFd;
        const bool shm = (sqe.flags & abi::kSqeFlagShm) != 0;
        const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
        if (shm && !validate_shm_range(shm_id, sqe.offset, sqe.len)) return abi::kErrInval;
        size_t done = 0;
        while (done < sqe.len) {
            char tmp[512];
            size_t n = 0;
            {
                kern::SpinLockGuard klg(g_klog_lock);
                n = kcons_take_locked(tmp, sqe.len - done < sizeof(tmp) ? sqe.len - done : sizeof(tmp));
            }
            if (n == 0) break;
            if (shm) shm_write_bytes(shm_id, sqe.offset + done, tmp, n);
            else if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr + done), tmp, n)) return abi::kErrPerm;
            done += n;
        }
        return static_cast<int32_t>(done);
    }
    if (fd.kind == FdKind::kDevKlog) {
        // Copied out in pieces: the SHM and user copies must not run under g_klog_lock.
        const bool shm = (sqe.flags & abi::kSqeFlagShm) != 0;
        const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
        if (shm && !validate_shm_range(shm_id, sqe.offset, sqe.len)) return abi::kErrInval;
        const size_t off = static_cast<size_t>(sqe.aux[1]);
        size_t done = 0;
        while (done < sqe.len) {
            char tmp[512];
            size_t n = 0;
            {
                kern::SpinLockGuard klg(g_klog_lock);
                n = klog_read(tmp, off + done, sqe.len - done < sizeof(tmp) ? sqe.len - done : sizeof(tmp));
            }
            if (n == 0) break;
            if (shm) shm_write_bytes(shm_id, sqe.offset + done, tmp, n);
            else if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr + done), tmp, n)) return abi::kErrPerm;
            done += n;
        }
        if (shm && done < sqe.len) {
            const char nul = '\0';
            shm_write_bytes(shm_id, sqe.offset + done, &nul, 1);
        }
        return static_cast<int32_t>(done);
    }
    if (fd.kind == FdKind::kDevNull) {
        if ((sqe.flags & abi::kSqeFlagShm) != 0 && sqe.len > 0) {
            const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
            if (validate_shm_range(shm_id, sqe.offset, 1u)) {
                const char nul = '\0';
                shm_write_bytes(shm_id, sqe.offset, &nul, 1);
            }
        }
        return 0;
    }
    if (fd.kind == FdKind::kDevZero) {
        static const uint8_t kZeros[256]{};
        size_t rem = (sqe.len > g_boot->page_size) ? g_boot->page_size : sqe.len;
        if ((sqe.flags & abi::kSqeFlagShm) != 0) {
            const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
            if (!validate_shm_range(shm_id, sqe.offset, static_cast<uint32_t>(rem))) return abi::kErrInval;
            size_t done = 0;
            while (done < rem) {
                const size_t c = (rem - done > sizeof(kZeros)) ? sizeof(kZeros) : (rem - done);
                shm_write_bytes(shm_id, sqe.offset + done, kZeros, c);
                done += c;
            }
            return static_cast<int32_t>(rem);
        }
        size_t done = 0;
        while (done < rem) {
            const size_t c = (rem - done > sizeof(kZeros)) ? sizeof(kZeros) : (rem - done);
            if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr + done), kZeros, c)) return abi::kErrPerm;
            done += c;
        }
        return static_cast<int32_t>(rem);
    }
    if (fd.kind == FdKind::kProcLoadAvg) {
        kern::String out;
        for (unsigned i = 0; i < 3; ++i) {
            const uint32_t hundredths = (g_load_avg[i] * 100 + 1024) / 2048;
            if (i) out += " ";
            out.fmt("%u.%02u", hundredths / 100, hundredths % 100);
        }
        out += "\n";
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcCpuidle) {
        kern::String out;
        for (uint32_t i = 0; i < g_idle_count; ++i) {
            const hal::IdleState& st = g_idle_choices[i].info;
            out.fmt("state%u %s latency_us=%u residency_us=%u%s\n", i, st.name, st.latency_us, st.residency_us, st.watches ? " watches" : "");
        }
        const uint64_t khz = g_boot->timer_freq_hz / 1000u;
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            const uint64_t now = g_hal->timer_now(), idle = idle_time(g_per_cpu[c], now);
            out.fmt("cpu%u busy_us=%llu idle_us=%llu brief_us=%llu wake=%u empty=%u", c, static_cast<unsigned long long>(timer_to_us(now - g_clock_start - idle)),
                    static_cast<unsigned long long>(timer_to_us(idle)), static_cast<unsigned long long>(timer_to_us(g_per_cpu[c].idle_brief)),
                    g_per_cpu[c].wakeups, g_per_cpu[c].empty_wakeups);
            for (uint32_t i = 0; i < g_idle_count; ++i) {
                const IdleUse& u = g_idle_use[static_cast<size_t>(c) * g_idle_limit + i];
                out.fmt(" %s=%u/%llums", g_idle_choices[i].info.name, u.entries,
                        static_cast<unsigned long long>(u.time / (khz ? khz : 1u)));
            }
            out += '\n';
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcLimits) {
        kern::String out;
        out.fmt("fds_per_task=%llu tasks=%llu tasks_used=%llu pipe_pages=%llu pipe_pages_used=%llu "
                "queue=%u binds=%llu cpus=%u\n",
                static_cast<unsigned long long>(g_fd_limit), static_cast<unsigned long long>(g_tasks.limit()),
                static_cast<unsigned long long>(g_task_count), static_cast<unsigned long long>(g_pipe_page_limit),
                static_cast<unsigned long long>(g_pipe_pages), g_service_queue_max,
                static_cast<unsigned long long>(g_bind_limit), static_cast<unsigned>(g_online_cpus.count()));
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcUptime) {
        const uint64_t ms = g_timer_ticks * 10ULL;
        const uint64_t sec = ms / 1000u;
        kern::String out;
        out.fmt("uptime_s=%llu uptime_ms=%llu ticks=%llu\n",
                static_cast<unsigned long long>(sec),
                static_cast<unsigned long long>(ms),
                static_cast<unsigned long long>(g_timer_ticks));
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcPerf) {
        g_perf_syscalls = 0;
        g_perf_irq_waits = 0;
        g_perf_irq_timeouts = 0;
        g_perf_irq_hits = 0;
        g_cow_faults = 0;
        g_demand_faults = 0;
        __atomic_store_n(&g_kern_lock_spins, 0u, __ATOMIC_RELAXED);
        for (size_t i = 0; i < g_task_count; ++i) {
            g_tasks[i].cpu_ticks = 0;
            g_tasks[i].child_cpu_ticks = 0;
            g_tasks[i].syscalls = 0;
            g_tasks[i].switches = 0;
        }
        return static_cast<int32_t>(sqe.len);
    }
    if (fd.kind == FdKind::kProcRtc) {
        const uint64_t now = g_rtc_base_secs + g_timer_ticks / 100u;
        kern::String out;
        out.fmt("%llu\n", static_cast<unsigned long long>(now));
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcIommu) {
        hal::IommuStatus st{};
        if (g_hal->iommu_status) (void)g_hal->iommu_status(&st);
        abi::VmCaps vc{};
        if (g_hal->vm_query) (void)g_hal->vm_query(&vc);
        kern::String out;
        out.fmt("iommu=%s units=%u active=%u domains=%u events=%u",
                st.kind ? st.kind : "none", st.units, st.active ? 1u : 0u, st.domains, st.events);
        if (st.events > 0) {
            out.fmt(" last_code=0x%x last_bdf=0x%04x last_addr=0x%llx",
                    st.last_event_code, st.last_event_bdf, static_cast<unsigned long long>(st.last_event_addr));
        }
        out.fmt("\nvm=%s caps=0x%x rev=%u max_vcpus=%u max_gpa=0x%llx\n",
                abi::vm_backend_name(vc.backend), vc.caps, vc.revision, vc.max_vcpus,
                static_cast<unsigned long long>(vc.max_gpa));
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcCpuinfo) {
        kern::String out;
        out.fmt("arch=%s platform=%s cpus=%u online=%u page_size=%u acpi=%u tlb_shootdowns=%u\n",
                g_boot->arch_name ? g_boot->arch_name : "unknown",
                g_boot->platform_name ? g_boot->platform_name : "unknown",
                g_boot->cpu_count, g_online_cpu_count, g_boot->page_size,
                (g_boot->acpi_lapic_base != 0 || g_boot->acpi_ecam_base != 0) ? 1u : 0u,
                g_tlb_shootdowns);
#if defined(__i386__) || defined(__x86_64__)
        auto cpuid = [](uint32_t leaf, uint32_t sub, uint32_t& a, uint32_t& b, uint32_t& c, uint32_t& d) {
            asm volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(d) : "a"(leaf), "c"(sub));
        };
        uint32_t max_basic = 0, vb = 0, vc = 0, vd = 0;
        cpuid(0, 0, max_basic, vb, vc, vd);
        char vendor[13]{};
        for (int i = 0; i < 4; ++i) {
            vendor[i]     = static_cast<char>((vb >> (i * 8)) & 0xFFu);
            vendor[4 + i] = static_cast<char>((vd >> (i * 8)) & 0xFFu);
            vendor[8 + i] = static_cast<char>((vc >> (i * 8)) & 0xFFu);
        }
        out.fmt("vendor_id       : %s\n", vendor);

        uint32_t max_ext = 0, e0b = 0, e0c = 0, e0d = 0;
        cpuid(0x80000000u, 0, max_ext, e0b, e0c, e0d);
        if (max_ext >= 0x80000004u) {
            char brand[49]{};
            for (uint32_t l = 0; l < 3; ++l) {
                uint32_t r[4]{};
                cpuid(0x80000002u + l, 0, r[0], r[1], r[2], r[3]);
                for (int w = 0; w < 4; ++w) {
                    for (int k = 0; k < 4; ++k) {
                        brand[l * 16 + w * 4 + k] = static_cast<char>((r[w] >> (k * 8)) & 0xFFu);
                    }
                }
            }
            const char* bp = brand;
            while (*bp == ' ') ++bp;
            out.fmt("model name      : %s\n", bp);
        }
        uint32_t f1a = 0, f1b = 0, f1c = 0, f1d = 0;
        if (max_basic >= 1u) {
            cpuid(1, 0, f1a, f1b, f1c, f1d);
            const uint32_t stepping = f1a & 0xFu;
            const uint32_t base_mod = (f1a >> 4) & 0xFu;
            const uint32_t base_fam = (f1a >> 8) & 0xFu;
            const uint32_t ext_mod  = (f1a >> 16) & 0xFu;
            const uint32_t ext_fam  = (f1a >> 20) & 0xFFu;
            const uint32_t fam = (base_fam == 15u) ? (base_fam + ext_fam) : base_fam;
            const uint32_t mod = (base_fam == 6u || base_fam == 15u) ? ((ext_mod << 4) | base_mod) : base_mod;
            out.fmt("cpu family      : %u  model: %u  stepping: %u", fam, mod, stepping);
            if ((f1d & (1u << 19)) != 0u) out.fmt("  clflush: %uB", ((f1b >> 8) & 0xFFu) * 8u);
            out.fmt("  apic_id: %u\n", (f1b >> 24) & 0xFFu);
        }
        if (max_ext >= 0x80000005u) {
            uint32_t a5 = 0, b5 = 0, c5 = 0, d5 = 0;
            cpuid(0x80000005u, 0, a5, b5, c5, d5);
            const uint32_t l1d_kb = (c5 >> 24) & 0xFFu;
            const uint32_t l1i_kb = (d5 >> 24) & 0xFFu;
            if (l1d_kb != 0 || l1i_kb != 0) {
                out.fmt("cache L1        : %u KB data, %u KB inst\n", l1d_kb, l1i_kb);
            }
        }
        if (max_ext >= 0x80000006u) {
            uint32_t a6 = 0, b6 = 0, c6 = 0, d6 = 0;
            cpuid(0x80000006u, 0, a6, b6, c6, d6);
            const uint32_t l2_kb = (c6 >> 16) & 0xFFFFu;
            const uint32_t l2_line = c6 & 0xFFu;
            if (l2_kb != 0) {
                out.fmt("cache L2        : %u KB", l2_kb);
                if (l2_line != 0) out.fmt(" (line %uB)", l2_line);
                out += '\n';
            }
        }
        uint32_t e1a = 0, e1b = 0, e1c = 0, e1d = 0;
        if (max_ext >= 0x80000001u) cpuid(0x80000001u, 0, e1a, e1b, e1c, e1d);
        if (max_basic >= 1u) {
            out += "flags           :";
            auto flag = [&](bool on, const char* name) { if (on) { out += ' '; out += name; } };
            flag(f1d & (1u << 0),  "fpu");
            flag(f1d & (1u << 1),  "vme");
            flag(f1d & (1u << 2),  "de");
            flag(f1d & (1u << 3),  "pse");
            flag(f1d & (1u << 4),  "tsc");
            flag(f1d & (1u << 5),  "msr");
            flag(f1d & (1u << 6),  "pae");
            flag(f1d & (1u << 7),  "mce");
            flag(f1d & (1u << 8),  "cx8");
            flag(f1d & (1u << 9),  "apic");
            flag(f1d & (1u << 11), "sep");
            flag(f1d & (1u << 12), "mtrr");
            flag(f1d & (1u << 13), "pge");
            flag(f1d & (1u << 14), "mca");
            flag(f1d & (1u << 15), "cmov");
            flag(f1d & (1u << 16), "pat");
            flag(f1d & (1u << 17), "pse36");
            flag(f1d & (1u << 19), "clflush");
            flag(f1d & (1u << 22), "acpi");
            flag(f1d & (1u << 23), "mmx");
            flag(f1d & (1u << 24), "fxsr");
            flag(f1d & (1u << 25), "sse");
            flag(f1d & (1u << 26), "sse2");
            flag(f1d & (1u << 28), "htt");
            flag(f1c & (1u << 0),  "sse3");
            flag(f1c & (1u << 1),  "pclmulqdq");
            flag(f1c & (1u << 9),  "ssse3");
            flag(f1c & (1u << 12), "fma");
            flag(f1c & (1u << 13), "cx16");
            flag(f1c & (1u << 19), "sse4_1");
            flag(f1c & (1u << 20), "sse4_2");
            flag(f1c & (1u << 21), "x2apic");
            flag(f1c & (1u << 22), "movbe");
            flag(f1c & (1u << 23), "popcnt");
            flag(f1c & (1u << 25), "aes");
            flag(f1c & (1u << 26), "xsave");
            flag(f1c & (1u << 28), "avx");
            flag(f1c & (1u << 29), "f16c");
            flag(f1c & (1u << 30), "rdrand");
            flag(f1c & (1u << 31), "hypervisor");
            flag(e1d & (1u << 11), "syscall");
            flag(e1d & (1u << 20), "nx");
            flag(e1d & (1u << 22), "mmxext");
            flag(e1d & (1u << 26), "pdpe1gb");
            flag(e1d & (1u << 27), "rdtscp");
            flag(e1d & (1u << 29), "lm");
            flag(e1d & (1u << 30), "3dnowext");
            flag(e1d & (1u << 31), "3dnow");
            flag(e1c & (1u << 0),  "lahf_lm");
            flag(e1c & (1u << 2),  "svm");
            flag(e1c & (1u << 5),  "lzcnt");
            flag(e1c & (1u << 6),  "sse4a");
            out += '\n';
        }
#endif
        if (g_boot->acpi_lapic_base != 0 || g_boot->acpi_ioapic_base != 0 ||
            g_boot->acpi_ecam_base != 0 || g_boot->acpi_hpet_hz != 0) {
            out += "hardware        :";
            if (g_boot->acpi_lapic_base != 0)  out.fmt(" lapic=0x%llx", static_cast<unsigned long long>(g_boot->acpi_lapic_base));
            if (g_boot->acpi_ioapic_base != 0) out.fmt(" ioapic=0x%llx", static_cast<unsigned long long>(g_boot->acpi_ioapic_base));
            if (g_boot->acpi_ecam_base != 0)   out.fmt(" ecam=0x%llx", static_cast<unsigned long long>(g_boot->acpi_ecam_base));
            if (g_boot->acpi_hpet_hz != 0)     out.fmt(" hpet_hz=%llu", static_cast<unsigned long long>(g_boot->acpi_hpet_hz));
            out += '\n';
        }
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            out.fmt("cpu%u: ticks=%u switches=%u syscalls=%u ipi=%u tlb=%u\n",
                    c, g_per_cpu[c].ticks, g_per_cpu[c].switches, g_per_cpu[c].syscalls,
                    g_per_cpu[c].ipi_count, g_per_cpu[c].tlb_flushes);
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcCpuTopo) {
        kern::String out;
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            const hal::CpuTopology& tp = g_per_cpu[c].topo;
            if (tp.valid) {
                out.fmt("cpu=%u hwid=0x%x package=%u die=%u core=%u thread=%u node=%u\n",
                        c, tp.hw_id, tp.package, tp.die, tp.core, tp.thread, tp.node);
            } else {
                out.fmt("cpu=%u hwid=0x%x package=0 die=0 core=%u thread=0 node=0\n", c, c, c);
            }
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcVersion) {
        kern::String out;
        out += "krnl " KRNL_VERSION " (" KRNL_GIT_REV ", " __DATE__ " " __TIME__ ") ";
        out += g_boot->arch_name;
        out += ' ';
        out += g_boot->platform_name;
        out += '\n';
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcCmdline) {
        kern::String out;
        if (g_boot && g_boot->cmdline && g_boot->cmdline[0]) out += g_boot->cmdline;
        out += '\n';
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevAcpi) {
        kern::String out;
        if (g_boot->acpi_lapic_base != 0 || g_boot->acpi_ecam_base != 0 ||
            g_boot->acpi_pm1a_cnt != 0 || g_boot->acpi_hpet_base != 0) {
            out.fmt("acpi=ok cpus=%u lapic=0x%llx ioapic=0x%llx hpet=0x%llx",
                    g_boot->acpi_cpu_count ? g_boot->acpi_cpu_count : g_boot->cpu_count,
                    static_cast<unsigned long long>(g_boot->acpi_lapic_base),
                    static_cast<unsigned long long>(g_boot->acpi_ioapic_base),
                    static_cast<unsigned long long>(g_boot->acpi_hpet_base));
            if (g_boot->acpi_hpet_hz != 0) {
                out.fmt(" hpet_hz=%llu", static_cast<unsigned long long>(g_boot->acpi_hpet_hz));
            }
            out.fmt(" ecam=0x%llx bus=0..%u pm1a=0x%llx",
                    static_cast<unsigned long long>(g_boot->acpi_ecam_base),
                    g_boot->acpi_ecam_end_bus,
                    static_cast<unsigned long long>(g_boot->acpi_pm1a_cnt));
            if (g_boot->acpi_s5_valid) out.fmt(" s5=%u", g_boot->acpi_s5_typa);
            out.fmt(" aml_objs=%u prt=%u rsdp=0x%llx\n", g_boot->acpi_aml_nodes, g_boot->acpi_prt_count,
                    static_cast<unsigned long long>(g_boot->acpi_rsdp));
        } else {
            out.fmt("acpi=none cpus=%u\n", g_boot->cpu_count);
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevDt) {
        if (g_dt_text && g_dt_text_len > 0) {
            return emit_read_result(sqe, g_dt_text, g_dt_text_len);
        }
        static constexpr char kNone[] = "none\n";
        return emit_read_result(sqe, kNone, sizeof(kNone) - 1);
    }
    if (fd.kind == FdKind::kDevIsa) {
        kern::String out;
        if (g_isa_dev_count == 0) {
            out += "none\n";
        } else {
            for (size_t i = 0; i < g_isa_dev_count; ++i) {
                const abi::IsaDevice& d = g_isa_devs[i];
                out.fmt("isa%u csn=%u id=%s",
                        static_cast<unsigned>(i),
                        static_cast<unsigned>(d.csn),
                        d.pnp_id[0] ? d.pnp_id : "PNP0000");
                if (d.io_base != 0) {
                    out.fmt(" io=0x%x/%u", static_cast<unsigned>(d.io_base), static_cast<unsigned>(d.io_len));
                }
                if (d.mem_len != 0) {
                    out.fmt(" mem=0x%x/0x%x", static_cast<unsigned>(d.mem_base), static_cast<unsigned>(d.mem_len));
                }
                out.fmt(" irq=%u", static_cast<unsigned>(d.irq));
                if (d.dma != abi::kIsaNoDma) {
                    out.fmt(" dma=%u", static_cast<unsigned>(d.dma));
                }
                if (d.is_pnp) out += " pnp=1";
                out.fmt(" name=%s\n", d.name[0] ? d.name : abi::isa_pnp_device_name(d.pnp_id));
            }
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevPci) {
        kern::String out;
        if (g_pci_devs.empty()) {
            out += "none\n";
        } else {
            for (size_t i = 0; i < g_pci_devs.size(); ++i) {
                const PciDevice& d = g_pci_devs[i];
                const kern::pci::Bar& b0 = d.bars[0];
                const bool enabled = pci_responds(d);
                out.fmt("%02x:%02x.%u %04x:%04x cls=%02x:%02x enabled=%u ",
                        d.bus, d.slot, d.func, d.vendor, d.device, d.cls, d.sub, enabled ? 1u : 0u);
                if (!enabled) {
                    out.fmt("name=%s\n", abi::pci_device_name(d.vendor, d.device, d.cls, d.sub));
                    continue;
                }
                out += "bar0=0x";
                if (b0.addr > 0xFFFFFFFFULL) {
                    out.fmt("%08x", static_cast<uint32_t>(b0.addr >> 32));
                }
                out.fmt("%08x(%s", static_cast<uint32_t>(b0.addr & 0xFFFFFFFFu),
                        (b0.flags & abi::kPciBarIo) ? "io" : "mmio");
                if (b0.size != 0) out.fmt(",%llu", static_cast<unsigned long long>(b0.size));
                if (d.msi_cap != 0) out += ",msi";
                if (d.msix_cap != 0) out += ",msix";
                out.fmt(") irq=%u bm=%u drv=%s",
                        d.irq, ((d.cmd & abi::kPciCmdBusMaster) != 0) ? 1u : 0u,
                        d.driver[0] != '\0' ? d.driver : "none");
                if (d.dma_keep != 0 && g_dma_keeps[d.dma_keep - 1u].ended) {
                    out.fmt(" kept_kib=%llu", static_cast<unsigned long long>(dma_kept_pages(g_dma_keeps[d.dma_keep - 1u])) *
                                                  (g_boot->page_size / 1024u));
                }
                out.fmt(" name=%s\n", abi::pci_device_name(d.vendor, d.device, d.cls, d.sub));
            }
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevUrandom) {
        // M6: ChaCha20 CSPRNG seeded from timer, RTC, and scheduler jitter.
        static uint32_t key[8]{};
        static uint32_t ctr = 0;
        static bool seeded = false;
        auto rotl32 = [](uint32_t v, int n) -> uint32_t { return (v << n) | (v >> (32 - n)); };
        auto qr = [&](uint32_t& a, uint32_t& b, uint32_t& c, uint32_t& d) {
            a += b; d ^= a; d = rotl32(d, 16);
            c += d; b ^= c; b = rotl32(b, 12);
            a += b; d ^= a; d = rotl32(d, 8);
            c += d; b ^= c; b = rotl32(b, 7);
        };
        auto chacha_block = [&](uint32_t out[16]) {
            uint32_t st[16] = {
                0x61707865u, 0x3320646eu, 0x79622d32u, 0x6b206574u,
                key[0], key[1], key[2], key[3], key[4], key[5], key[6], key[7],
                ctr++, static_cast<uint32_t>(g_hal->timer_now()),
                static_cast<uint32_t>(g_context_switches), static_cast<uint32_t>(g_timer_ticks),
            };
            for (int i = 0; i < 16; ++i) out[i] = st[i];
            for (int r = 0; r < 10; ++r) {
                qr(out[0], out[4], out[8],  out[12]); qr(out[1], out[5], out[9],  out[13]);
                qr(out[2], out[6], out[10], out[14]); qr(out[3], out[7], out[11], out[15]);
                qr(out[0], out[5], out[10], out[15]); qr(out[1], out[6], out[11], out[12]);
                qr(out[2], out[7], out[8],  out[13]); qr(out[3], out[4], out[9],  out[14]);
            }
            for (int i = 0; i < 16; ++i) out[i] += st[i];
        };
        if (!seeded) {
            uint64_t t0 = g_hal->timer_now();
            uint64_t ep = g_hal->rtc_read_epoch ? g_hal->rtc_read_epoch() : 0x517cc1b727220a95ULL;
            key[0] = static_cast<uint32_t>(t0); key[1] = static_cast<uint32_t>(t0 >> 32);
            key[2] = static_cast<uint32_t>(ep); key[3] = static_cast<uint32_t>(ep >> 32);
            key[4] = g_context_switches ^ 0x9e3779b9u;
            key[5] = static_cast<uint32_t>(g_timer_ticks) ^ 0x7f4a7c15u;
            key[6] = t->id ^ 0xbf58476du;
            key[7] = g_ipc_replies ^ 0x94d049bbu;
            seeded = true;
        }
        key[0] ^= static_cast<uint32_t>(g_hal->timer_now());
        key[1] ^= g_context_switches;
        const size_t n = (sqe.len > 256) ? 256 : sqe.len;
        uint8_t rbuf[256];
        size_t pos = 0;
        while (pos < n) {
            uint32_t blk[16];
            chacha_block(blk);
            for (size_t w = 0; w < 16 && pos < n; ++w) {
                for (size_t b = 0; b < 4 && pos < n; ++b) {
                    rbuf[pos++] = static_cast<uint8_t>((blk[w] >> (b * 8)) & 0xFFu);
                }
            }
        }
        // Fast key erasure (forward secrecy).
        uint32_t rk[16];
        chacha_block(rk);
        for (int i = 0; i < 8; ++i) key[i] = rk[i];
        return emit_read_span(sqe, rbuf, n, false); // a stream: the offset does not apply
    }
    if (fd.kind == FdKind::kDevRtc) {
        const uint64_t epoch = g_hal->rtc_read_epoch ? g_hal->rtc_read_epoch() : 1767225600ULL;
        uint64_t days = epoch / 86400u;
        const uint32_t sec_of_day = static_cast<uint32_t>(epoch % 86400u);
        // Clamp to 1 billion years (2,500,000 Gregorian 400-year cycles) to prevent u32 year overflow.
        constexpr uint64_t kMaxRtcDays = 365242500000ULL;
        if (days > kMaxRtcDays) days = kMaxRtcDays;
        const uint32_t hour = sec_of_day / 3600u, min  = (sec_of_day % 3600u) / 60u;
        const uint32_t sec  = sec_of_day % 60u;
        const uint64_t cycles400 = days / 146097u;
        uint32_t rem_days = static_cast<uint32_t>(days % 146097u);
        uint32_t year = 1970u + static_cast<uint32_t>(cycles400) * 400u;
        auto is_leap = [](uint32_t y) { return ((y % 4u) == 0u && (y % 100u) != 0u) || ((y % 400u) == 0u); };
        for (uint32_t iter = 0; iter < 400u; ++iter) {
            const uint32_t dy = is_leap(year) ? 366u : 365u;
            if (rem_days < dy) break;
            rem_days -= dy;
            ++year;
        }
        static constexpr uint8_t kMd[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
        uint32_t month = 1u;
        for (size_t m = 0; m < 12; ++m) {
            uint32_t dm = kMd[m];
            if (m == 1 && is_leap(year)) ++dm;
            if (rem_days < dm) break;
            rem_days -= dm;
            ++month;
        }
        const uint32_t day = rem_days + 1u;

        kern::String out;
        out.fmt("epoch=%llu %u-%02u-%02u %02u:%02u:%02u UTC",
                static_cast<unsigned long long>(epoch), year, month, day, hour, min, sec);
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevTime) {
        const uint64_t ticks = g_timer_ticks, now = g_hal->timer_now(), us = timer_to_us(now);
        kern::String out;
        out.fmt("uptime_ms=%llu ticks=%llu us=%llu freq_hz=%llu now=%llu",
                static_cast<unsigned long long>(ticks * 10ULL),
                static_cast<unsigned long long>(ticks),
                static_cast<unsigned long long>(us),
                static_cast<unsigned long long>(g_boot->timer_freq_hz),
                static_cast<unsigned long long>(now));
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcStatus) {
        Task* target = status_task(fd);
        if (!target) return abi::kErrNoEnt;
        const char st = target->status_char();
        kern::String out;
        const uint32_t core = (target->running_on_cpu >= 0)
            ? static_cast<uint32_t>(target->running_on_cpu)
            : target->last_cpu;
        out.fmt("pid=%u name=%s state=%c core=%u pages=%u caps=0x%x uid=%u gid=%u nice=%d aff=",
                target->id, target->name, st, core, static_cast<uint32_t>(target->owned.size()),
                target->caps, target->uid, target->gid, static_cast<int>(target->nice));
        cpuset_hex(affinity(*target), [&](char c) { out += c; });
        out.fmt(" sw=%u rss=%llu", target->switches, static_cast<unsigned long long>(resident_pages(process_of(target))));
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kVfsDir) {
        kern::String out;
        auto list_svc_prefix = [&](const char* pfx, size_t pfx_len) {
            for (size_t i = 0; i < g_services.size(); ++i) {
                if (!g_services[i].active) continue;
                if (!prefix_matches(g_services[i].path.data(), g_services[i].path.size(), pfx, pfx_len)) continue;
                const char* sub = g_services[i].path.data() + pfx_len + 1;
                if (!out.empty()) out += ' ';
                out += sub;
                if (g_services[i].is_prefix) out += '/';
            }
        };
        if (fd.server_fid == 0) { // /proc
            out += "ps mounts args argv env cwd meminfo shm top uptime cpuinfo cputopo cmdline version rtc perf loadavg limits taskstats iommu";
            list_svc_prefix("/proc", 5);
            for (size_t i = 0; i < g_task_count; ++i) {
                if (g_tasks[i].state != TaskState::kUnused) {
                    out.fmt(" %u/", g_tasks[i].id);
                }
            }
        } else if (fd.server_fid == 1) { // /proc/<pid>
            out += "status fds";
        } else if (fd.server_fid == 2) { // /dev
            list_svc_prefix("/dev", 4);
            if (!out.empty()) out += ' ';
            out += "ticks time bus klog rtc pci acpi dt isa null zero urandom power";
            if (abi::atomic_load_acq(&g_core1_online) != 0) out += " remote";
        } else if (fd.server_fid == 3) { // /net
            list_svc_prefix("/net", 4);
        } else if (fd.server_fid == 4) { // /tmp
            list_svc_prefix("/tmp", 4);
        } else if (fd.server_fid == 5) { // /etc
            list_svc_prefix("/etc", 4);
        } else if (fd.server_fid == 6) { // /boot
            for (uint32_t i = 0; i < g_boot->module_count; ++i) {
                if (i > 0) out += ' ';
                out += g_boot->modules[i].name;
            }
        } else if (fd.server_fid == 7) { // /
            static constexpr const char* kRootDirs[] = {"boot", "dev", "etc", "net", "proc", "srv", "tmp"};
            struct RootEntry {
                const char* data;
                size_t len;
            };
            RootEntry dirs[32];
            size_t ndirs = 0;
            auto cmp_entry = [](const RootEntry& a, const RootEntry& b) {
                size_t n = a.len < b.len ? a.len : b.len;
                for (size_t i = 0; i < n; ++i) {
                    if (a.data[i] != b.data[i]) {
                        return static_cast<uint8_t>(a.data[i]) < static_cast<uint8_t>(b.data[i]) ? -1 : 1;
                    }
                }
                return a.len < b.len ? -1 : (a.len > b.len ? 1 : 0);
            };
            auto add_dir = [&](const char* name, size_t len) {
                RootEntry e{name, len};
                for (size_t i = 0; i < ndirs; ++i) {
                    if (cmp_entry(dirs[i], e) == 0) return;
                }
                if (ndirs >= 32) return;
                size_t pos = ndirs++;
                dirs[pos] = e;
                while (pos > 0 && cmp_entry(dirs[pos - 1], dirs[pos]) > 0) {
                    RootEntry tmp = dirs[pos - 1];
                    dirs[pos - 1] = dirs[pos];
                    dirs[pos] = tmp;
                    --pos;
                }
            };
            for (const char* name : kRootDirs) {
                size_t len = 0;
                while (name[len] != '\0') ++len;
                add_dir(name, len);
            }
            for (size_t i = 0; i < g_services.size(); ++i) {
                const ServiceEndpoint& svc = g_services[i];
                if (!svc.active || !svc.is_prefix || svc.path.size() <= 1) continue;
                const char* name = svc.path.data() + 1;
                const size_t len = svc.path.size() - 1;
                size_t pos = 0;
                while (pos < len && name[pos] != '/') ++pos;
                if (pos != len) continue;
                add_dir(name, len);
            }
            for (size_t i = 0; i < ndirs; ++i) {
                if (i > 0) out += ' ';
                out.append(dirs[i].data, dirs[i].len);
                out += '/';
            }
        } else if (fd.server_fid == 8) { // /srv
            static constexpr const char* kSrvNames[] = {"cons", "blk", "ext2", "net", "tmpfs", "svc"};
            bool first = true;
            for (const char* sn : kSrvNames) {
                kern::String full("/srv/");
                full += sn;
                const char* tgt = nullptr;
                size_t tlen = 0;
                if (resolve_srv_target(full.c_str(), full.size(), &tgt, &tlen)) {
                    if (!first) out += ' ';
                    out += sn;
                    first = false;
                }
            }
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcMounts) {
        kern::String out;
        for (size_t i = 0; i < g_services.size(); ++i) {
            const ServiceEndpoint& svc = g_services[i];
            if (!svc.active) continue;
            const char* src = "srv";
            if (svc.owner_task_idx < g_task_count && g_tasks[svc.owner_task_idx].name[0] != '\0')
                src = g_tasks[svc.owner_task_idx].name;
            const char* fstype = svc.is_prefix ? "p9fs" : "devfs";
            switch (svc.fs_type) {
                case abi::FsType::kExt2: fstype = "ext2"; break;
                case abi::FsType::kFat32: fstype = "vfat"; break;
                case abi::FsType::kExFat: fstype = "exfat"; break;
                case abi::FsType::kIso9660: fstype = "iso9660"; break;
                case abi::FsType::kHfsPlus: fstype = "hfsplus"; break;
                default:
                    if (str_eq(svc.path.data(), svc.path.size(), "/nfs")) fstype = "nfs4";
                    else if (str_eq(svc.path.data(), svc.path.size(), "/tmp")) fstype = "tmpfs";
                    break;
            }
            out.fmt("%s %s %s %s 0 0\n", src, svc.path.data(), fstype,
                    svc.remote_cpu != 0 ? "rw,c1" : svc.read_only ? "ro" : "rw");
        }
        out += "proc /proc procfs ro 0 0\n";
        out += "dev /dev devfs rw 0 0\n";
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcPs) {
        kern::String out;
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].state == TaskState::kUnused) continue;
            const char st = g_tasks[i].status_char();
            if (!out.empty()) out += ' ';
            out.fmt("#%u %s %c", g_tasks[i].id, g_tasks[i].name, st);
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kRemote) {
        if (sqe.len < sizeof(uint32_t)) {
            return abi::kErrInval;
        }
        uint32_t val = 0;
        if (current_cpu() == g_sec_cpu_id || g_online_cpu_count <= 1u) {
            val = ++g_core1_remote_reads;
        } else {
            const uint32_t prev_seq = __atomic_load_n(&g_per_cpu[g_sec_cpu_id].reply_seq, __ATOMIC_ACQUIRE);
            g_per_cpu[g_sec_cpu_id].to_cpu.push(InterCoreMsg{
                .kind = 3, // kRemoteRead
                .from_cpu = static_cast<uint16_t>(current_cpu()),
                .payload = t->id,
                .reserved = 0,
            });
            g_hal->ipi_send(g_sec_cpu_id);
            for (uint32_t spin = 0; spin < 50000000u &&
                 __atomic_load_n(&g_per_cpu[g_sec_cpu_id].reply_seq, __ATOMIC_ACQUIRE) == prev_seq; ++spin) {
                kern::cpu_relax();
            }
            if (__atomic_load_n(&g_per_cpu[g_sec_cpu_id].reply_seq, __ATOMIC_ACQUIRE) == prev_seq) {
                return abi::kErrTimedOut;
            }
            val = g_per_cpu[g_sec_cpu_id].reply_val;
        }
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &val, sizeof(uint32_t))) {
            return abi::kErrPerm;
        }
        return static_cast<int32_t>(sizeof(uint32_t));
    }
    if (ServiceEndpoint* const server = service_of(fd)) {
        ServiceEndpoint& svc = *server;
        if ((sqe.flags & abi::kSqeFlagShm) == 0) {
            return abi::kErrInval;
        }
        const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
        if (!validate_shm_range(shm_id, sqe.offset, sqe.len)) {
            return abi::kErrInval;
        }
        svc.last_client_slot = process_idx();
        if (svc.remote_cpu != 0) {
            shm_grant_core1(shm_id);
        } else {
            shm_grant(svc.owner_task_idx, shm_id);
        }
        // Build local SHM requests directly in the free slot. Clear the inline
        // payload as well, since a previous request may have used it.
        if (svc.remote_cpu == 0 && !svc.room()) {
            return wait_service_space(t, fd.service_idx, abi::OpCode::kRead, should_resched);
        }
        abi::IpcMsg remote_msg;
        abi::IpcMsg& msg = svc.remote_cpu != 0 ? remote_msg : svc.at(svc.tail);
        msg = {};
        msg.req_id = new_req_id();
        msg.client_id = t->pid;
        msg.client_uid = t->uid;
        msg.client_gid = t->gid;
        msg.op = static_cast<uint32_t>(abi::OpCode::kRead);
        msg.len = sqe.len;
        msg.shm_id = shm_id;
        msg.shm_offset = static_cast<uint32_t>(sqe.offset);
        msg.file_offset = sqe.aux[1];
        msg.fid = fd.server_fid;
        msg.reserved = nonblock_flag(svc, fd, sqe);
        if (svc.remote_cpu != 0) {
            if (!g_xcore_to_core1.push(msg)) return abi::kErrAgain;
            g_hal->ipi_send(g_sec_cpu_id);
        } else {
            ++svc.tail;
            wake_service_waiters(fd.service_idx);
        }
        t->set_state(TaskState::kBlocked);
        t->blocked_svc_idx = -1;
        t->blocked_req_id = msg.req_id;
        t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
        t->blocked_needs_reply = true;
        await_reply(*t, !service_is_streaming(svc));
        t->blocked_xcore = (svc.remote_cpu != 0);
        t->pending_ipc_done = false;
        t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kRead);
        *should_resched = true;
        return abi::kErrAgain;
    }
    return fd.kind == FdKind::kService ? no_service(fd) : abi::kErrNotImpl;
}

// Terminal servers distinguish their data descriptors from control files on the same endpoint.
int32_t handle_terminal(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == sqe.opcode) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        return t->pending_ipc_status;
    }
    const auto op = static_cast<abi::OpCode>(sqe.opcode);
    const bool probe = op == abi::OpCode::kIsatty;
    Task& m = process_of(t);
    // Unbound standard descriptors of disk executables fall back to /dev/cons.
    if (!m.fds.open(sqe.handle)) {
        const bool implicit_console = probe && !(sqe.op_flags & abi::kIsattyPosix) && m.reserve_stdio && sqe.handle < 3;
        return implicit_console ? 1 : abi::kErrBadFd;
    }
    const FdEntry& fd = m.fds[sqe.handle];
    ServiceEndpoint* const server = service_of(fd);
    if (!server || !server->terminal || server->remote_cpu != 0) return probe ? 0 : abi::kErrNotTty;

    uint32_t bytes = 0;
    if (!probe) {
        switch (static_cast<abi::TtyControl>(sqe.op_flags)) {
            case abi::TtyControl::kGetAttributes:
            case abi::TtyControl::kSetAttributes:
            case abi::TtyControl::kSetAttributesFlush: bytes = sizeof(abi::TtyAttributes); break;
            case abi::TtyControl::kGetWindow:
            case abi::TtyControl::kSetWindow: bytes = sizeof(abi::TtyWindow); break;
            default: return abi::kErrNotTty;
        }
        if (sqe.len != bytes || (bytes && (!(sqe.flags & abi::kSqeFlagShm) ||
            !validate_shm_range(static_cast<uint32_t>(sqe.aux[0]), sqe.offset, bytes)))) return abi::kErrInval;
    }

    ServiceEndpoint& svc = *server;
    if (!svc.room()) return wait_service_space(t, fd.service_idx, op, should_resched);
    abi::IpcMsg& msg = svc.at(svc.tail);
    msg = {};
    msg.req_id = new_req_id();
    msg.client_id = t->pid;
    msg.client_uid = t->uid;
    msg.client_gid = t->gid;
    msg.op = sqe.opcode;
    msg.fid = fd.server_fid;
    msg.file_offset = sqe.op_flags;
    if (bytes) {
        msg.len = bytes;
        msg.shm_id = static_cast<uint32_t>(sqe.aux[0]);
        msg.shm_offset = static_cast<uint32_t>(sqe.offset);
        shm_grant(svc.owner_task_idx, msg.shm_id);
    }
    ++svc.tail;
    wake_service_waiters(fd.service_idx);
    t->set_state(TaskState::kBlocked);
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = svc.owner_task_idx;
    t->blocked_needs_reply = true;
    await_reply(*t);
    t->blocked_xcore = false;
    t->pending_ipc_done = false;
    t->pending_ipc_op = sqe.opcode;
    *should_resched = true;
    return abi::kErrAgain;
}

void queue_note(ServiceEndpoint& svc, const ServiceNote& n) {
    abi::IpcMsg& msg = svc.at(svc.tail);
    msg = abi::IpcMsg{};
    msg.req_id = new_req_id();
    msg.client_id = n.client_id;
    msg.client_uid = n.uid;
    msg.client_gid = n.gid;
    msg.op = static_cast<uint32_t>(n.op);
    msg.fid = n.fid;
    msg.file_offset = n.token;
    ++svc.tail;
}

bool send_note(uint32_t svc_idx, const ServiceNote& n) {
    ServiceEndpoint& svc = g_services[svc_idx];
    if (!svc.late_notes.empty() || !svc.room()) return svc.late_notes.push_back(n) != nullptr;
    queue_note(svc, n);
    wake_service_waiters(svc_idx);
    return true;
}

// Tells a server one of its opens went away. Prefix servers hold per-open fids shared
// across tasks; exact-path servers share fid 0 and track each client by task id.
void notify_service_close(Task& t, size_t fd_idx) {
    const FdEntry& fd = t.fds[fd_idx];
    const bool last = release_open(fd);
    const ServiceEndpoint* const server = service_of(fd);
    if (!server) return;
    const ServiceEndpoint& svc = *server;
    if (svc.is_prefix || svc.open_notify) { // the fid belongs to one open, also across tasks
        if (!last || fd.server_fid == 0) return;
    } else {
        for (size_t fi = 0; fi < t.fds.size(); ++fi) {
            const FdEntry& e = t.fds[fi];
            if (fi != fd_idx && service_of(e) == server && e.server_fid == fd.server_fid) return;
        }
    }
    (void)send_note(fd.service_idx, ServiceNote{abi::OpCode::kClose, t.id, fd.server_fid, 0, t.uid, t.gid});
}

// Closes what a descriptor names; tasks that poll it look again.
void close_entry(Task& t, size_t fd_idx) {
    const FdEntry& fd = t.fds[fd_idx];
    if (fd.file != 0) wake_pollers(g_open_files[fd.file].ready.pollers, kPollAny);
    if (is_pipe(fd)) {
        close_pipe_fd(fd);
    } else if (fd.kind == FdKind::kService) {
        if (ServiceEndpoint* svc = service_of(fd)) wake_pollers(svc->ready.pollers, kPollAny);
        notify_service_close(t, fd_idx);
    } else {
        (void)release_open(fd);
        if (fd.kind == FdKind::kDevKcons) kcons_release(static_cast<int32_t>(t.pid));
        if (fd.kind == FdKind::kCap || fd.kind == FdKind::kVm) close_pipe_fd(fd);
    }
}

int32_t handle_close(Task* t, const abi::Sqe& sqe) {
    if (!process_of(t).fds.open(sqe.handle)) {
        return abi::kErrBadFd;
    }
    close_entry(process_of(t), sqe.handle);
    process_of(t).fds.drop(sqe.handle);
    return abi::kErrOk;
}

void set_close_on_exec(FdEntry& fd, uint32_t open_flags) {
    fd.flags = (fd.flags & ~abi::kOpenCloseOnExec) | (open_flags & abi::kOpenCloseOnExec);
}

// What another program must not get, for kExec.
void close_marked(Task& t) {
    for (size_t i = t.fds.size(); i > 0; --i) {
        if (!t.fds.open(i - 1u) || (t.fds[i - 1u].flags & abi::kOpenCloseOnExec) == 0) continue;
        close_entry(t, i - 1u);
        t.fds.drop(i - 1u);
    }
}

int32_t handle_dup2(Task* t, const abi::Sqe& sqe) {
    const uint32_t oldfd = sqe.handle;
    if (!process_of(t).fds.open(oldfd)) return abi::kErrBadFd;
    if (oldfd == sqe.op_flags) return static_cast<int32_t>(oldfd);
    int32_t newfd = static_cast<int32_t>(sqe.op_flags);
    const bool lowest = sqe.op_flags == abi::kDupLowest;
    if (lowest && sqe.aux[0] >= g_fd_limit) return abi::kErrInval;
    if (!lowest && (newfd < 0 || static_cast<size_t>(newfd) >= g_fd_limit)) return abi::kErrBadFd;
    if (!lowest && !process_of(t).fds.reserve(static_cast<size_t>(newfd) + 1u)) return abi::kErrNoMem;
    if (!retain_open(process_of(t).fds[oldfd])) return abi::kErrNoMem;
    FdEntry src = process_of(t).fds[oldfd];
    set_close_on_exec(src, static_cast<uint32_t>(sqe.aux[1]));
    if (lowest) {
        const size_t from = static_cast<size_t>(sqe.aux[0]);
        newfd = process_of(t).fds.add(src, t->reserve_stdio && from < 3 ? 3 : from);
        if (newfd < 0) {
            (void)release_open(src);
            return newfd;
        }
    } else {
        if (process_of(t).fds.open(sqe.op_flags)) {
            abi::Sqe cl{};
            cl.handle = sqe.op_flags;
            handle_close(t, cl);
        }
        (void)process_of(t).fds.put(sqe.op_flags, src);
    }
    retain_pipe_fd(src);
    return newfd;
}

uint16_t pipe_events(const FdEntry& fd) {
    uint16_t rev = 0;
    auto readable = [&](const Pipe& p) {
        if (p.used() > 0) rev |= abi::kPollIn;
        if (p.write_open == 0) rev |= abi::kPollHup;
    };
    auto writable = [&](const Pipe& p, bool room_needs_reader) {
        if (p.space() >= kPipeBuf && (!room_needs_reader || p.read_open > 0)) rev |= abi::kPollOut;
        if (p.read_open == 0) rev |= abi::kPollHup;
    };
    const Pipe* p = active_pipe(fd.service_idx);
    if (p && fd.kind == FdKind::kPipeWrite) writable(*p, false);
    else if (p) readable(*p);
    if (fd.kind == FdKind::kSocket) {
        if (const Pipe* out = active_pipe(fd.server_fid)) writable(*out, true);
    }
    return p || fd.kind == FdKind::kSocket ? rev : uint16_t{abi::kPollIn};
}

// Where the readiness of a descriptor is kept, nullptr when its server does not tell it.
Readiness* file_readiness(const Task* t, FdEntry& fd, bool* no_memory) {
    ServiceEndpoint* const server = service_of(fd);
    if (!server) return nullptr;
    ServiceEndpoint& svc = *server;
    if (!svc.polls || svc.remote_cpu != 0 || svc.owner_task_idx == process_of(t).slot) return nullptr;
    const bool own = svc.is_prefix || svc.open_notify;
    OpenFile* f = own ? open_file(fd) : nullptr;
    *no_memory = own && !f;
    if (*no_memory) return nullptr;
    Readiness& r = f ? f->ready : svc.ready;
    if (r.answer_by == 0) {
        *no_memory = !send_note(fd.service_idx, ServiceNote{abi::OpCode::kPoll, t->pid, fd.server_fid, fd.file, t->uid, t->gid});
        if (*no_memory) return nullptr;
        r.answer_by = reply_deadline();
    }
    return &r;
}

// Looks at every descriptor and prepares the wait for them unless one is ready. *answer_by is when to stop waiting
// for servers that have not told anything yet. Any number up to the limit of a task; negative ones are skipped.
int32_t look_at_fds(Task* t, const abi::Sqe& sqe, uint64_t* answer_by) {
    FdTable& fds = process_of(t).fds;
    abi::PollFd pfds[16];
    int32_t ready = 0;
    for (size_t at = 0; at < sqe.len;) {
        const size_t n = sqe.len - at < 16u ? sqe.len - at : 16u;
        const hal::VirtAddr va = static_cast<hal::VirtAddr>(sqe.addr + at * sizeof(abi::PollFd));
        if (!copy_from_user(pfds, va, n * sizeof(abi::PollFd))) return abi::kErrPerm;
        for (size_t i = 0; i < n; ++i) {
            abi::PollFd& p = pfds[i];
            p.revents = 0;
            if (p.fd < 0) continue;
            const uint16_t wanted = static_cast<uint16_t>(p.events | abi::kPollHup | abi::kPollNval);
            uint16_t rev = abi::kPollIn;
            uint32_t *list = nullptr, *out_list = nullptr;
            if (!fds.open(static_cast<uint32_t>(p.fd))) {
                rev = abi::kPollNval;
            } else if (FdEntry& fd = fds[static_cast<size_t>(p.fd)]; is_pipe(fd)) {
                rev = pipe_events(fd);
                if (Pipe* in = active_pipe(fd.service_idx)) list = &in->pollers;
                Pipe* out = fd.kind == FdKind::kSocket ? active_pipe(fd.server_fid) : nullptr;
                if (out) out_list = &out->pollers;
            } else if (fd.kind == FdKind::kProcStatus) {
                if (Task* of = status_task(fd); of && !is_over(*of)) list = &of->pollers;
                else rev |= abi::kPollHup;
            } else {
                bool no_memory = false;
                if (Readiness* r = file_readiness(t, fd, &no_memory)) {
                    rev = r->events;
                    list = &r->pollers;
                    if (!r->known && !has_passed(r->answer_by) && r->answer_by > *answer_by) *answer_by = r->answer_by;
                } else if (no_memory) {
                    return abi::kErrNoMem;
                } else if (ServiceEndpoint* svc = service_of(fd); svc && svc->room()) {
                    rev |= abi::kPollOut;
                }
            }
            p.revents = static_cast<uint16_t>(rev & wanted);
            if (p.revents != 0) ++ready;
            // A pipe has one list for both ends, and a socket pair reads from one and writes to the other.
            const uint16_t in_events = out_list ? static_cast<uint16_t>(wanted & ~abi::kPollOut) : wanted;
            const uint16_t out_events = static_cast<uint16_t>(wanted & ~abi::kPollIn);
            if ((list && !add_poll_wait(*t, *list, in_events)) || (out_list && !add_poll_wait(*t, *out_list, out_events))) return abi::kErrNoMem;
        }
        if (!copy_to_user(va, pfds, n * sizeof(abi::PollFd))) return abi::kErrPerm;
        at += n;
    }
    return ready;
}

int32_t handle_poll(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const auto ended = [t](int32_t status) {
        end_poll_waits(*t);
        t->poll_until = t->sleep_until = 0;
        return status;
    };
    if (sqe.len > g_fd_limit) return ended(abi::kErrInval);
    if (t->poll_interrupted && !t->in_signal) {
        t->poll_interrupted = false;
        return ended(abi::kErrIntr);
    }
    constexpr uint64_t kPassed = 1, kNever = ~uint64_t{0};
    if (t->poll_until == 0) {
        t->poll_until = sqe.op_flags == 0 ? kPassed : sqe.op_flags == abi::kPollForever ? kNever : time_after_ms(sqe.op_flags);
    }
    uint64_t wake_at = 0;
    const int32_t ready = look_at_fds(t, sqe, &wake_at);
    const bool over = ready != 0 || has_passed(t->poll_until);
    if (ready < 0 || (over && wake_at == 0)) return ended(ready);
    if (!over) wake_at = t->poll_until == kNever ? 0 : t->poll_until;
    t->sleep_until = wake_at;
    t->sleep_call = TimedCall::of(sqe);
    t->sleep_lazy = false;
    note_task_deadline(*t, wake_at);
    t->set_state(TaskState::kBlocked);
    if (t->ending) end_poll_waits(*t);
    *should_resched = true;
    return abi::kErrAgain;
}

// A server tells which events of a file are true now.
int32_t handle_ready(Task* t, const abi::Sqe& sqe) {
    if (sqe.handle >= g_services.size() || !g_services[sqe.handle].active) return abi::kErrBadFd;
    ServiceEndpoint& svc = g_services[sqe.handle];
    if (svc.owner_task_idx != process_of(t).slot || !svc.polls) return abi::kErrPerm;
    Readiness* r = &svc.ready;
    if (svc.is_prefix || svc.open_notify) {
        if (sqe.addr == 0 || sqe.addr >= g_open_files.size()) return abi::kErrNoEnt;
        OpenFile& f = g_open_files[static_cast<size_t>(sqe.addr)];
        if (f.refs == 0 || f.service_idx != sqe.handle || f.epoch != svc.epoch || f.server_fid != sqe.len) return abi::kErrNoEnt;
        r = &f.ready;
    }
    const bool first = !r->known;
    r->known = true;
    r->events = static_cast<uint16_t>(sqe.op_flags & (abi::kPollIn | abi::kPollOut | abi::kPollHup));
    if (first || r->events != 0) wake_pollers(r->pollers, first ? kPollAny : r->events);
    return abi::kErrOk;
}

bool is_terminal(const FdEntry& fd) {
    const ServiceEndpoint* svc = service_of(fd);
    return svc && svc->terminal;
}

int32_t handle_file_status(Task* t, const abi::Sqe& sqe) {
    if (!process_of(t).fds.open(sqe.handle)) return abi::kErrBadFd;
    FdEntry& fd = process_of(t).fds[sqe.handle];
    if ((sqe.op_flags & abi::kStatusSet) != 0) {
        if ((sqe.op_flags & ~(abi::kStatusSet | abi::kStatusNonBlock)) != 0) return abi::kErrInval;
        const bool on = (sqe.op_flags & abi::kStatusNonBlock) != 0;
        OpenFile* f = is_pipe(fd) ? nullptr : open_file(fd);
        bool* set = is_pipe(fd) ? pipe_nonblock(fd) : f ? &f->nonblock : nullptr;
        if (!set) return abi::kErrNoMem;
        *set = on;
    } else if ((sqe.op_flags & abi::kStatusSetFd) != 0) {
        if ((sqe.op_flags & ~(abi::kStatusSetFd | abi::kOpenCloseOnExec)) != 0) return abi::kErrInval;
        set_close_on_exec(fd, sqe.op_flags);
    } else if (sqe.op_flags != abi::kStatusGet) {
        return abi::kErrInval;
    }
    constexpr uint32_t kOpenBits = abi::kOpenRead | abi::kOpenWrite | abi::kOpenAppend | abi::kOpenCloseOnExec;
    const bool server = fd.kind == FdKind::kService;
    return static_cast<int32_t>((fd.flags & kOpenBits) | (nonblocking(fd, abi::Sqe{}) ? abi::kStatusNonBlock : 0u) |
                                (is_pipe(fd) ? abi::kStatusPipe : 0u) | (server ? abi::kStatusServer : 0u) |
                                (is_terminal(fd) ? abi::kStatusTerminal : 0u));
}

// Files whose reads and writes end soon, so that others can wait for the position.
bool can_hold_position(const FdEntry& fd) {
    const ServiceEndpoint* svc = service_of(fd);
    return fd.kind == FdKind::kBootElf || (svc && svc->files);
}

int32_t handle_file_position(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const bool set = sqe.op_flags == abi::kPositionSet;
    if (sqe.op_flags > abi::kPositionSet) return abi::kErrInval;
    FdTable& fds = process_of(t).fds;
    FdEntry* fd = fds.open(sqe.handle) ? &fds[sqe.handle] : nullptr;
    // Another thread may have closed the descriptor of a hold.
    if (t->held_file != 0 && (!set || !fd || fd->file != t->held_file)) {
        end_hold(*t);
        if (set) return abi::kErrBadFd;
    }
    if (!fd) return abi::kErrBadFd;
    if (is_pipe(*fd) || is_terminal(*fd)) return abi::kErrInval;
    OpenFile* f = open_file(*fd);
    if (!f) return abi::kErrNoMem;
    if (f->holder != 0 && f->holder != t->slot + 1u) {
        t->wait_on(WaitOn::kPosition, fd->file);
        *should_resched = true;
        return abi::kErrAgain;
    }
    if (!set) {
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &f->position, sizeof(f->position))) return abi::kErrPerm;
        if (sqe.op_flags == abi::kPositionHold && can_hold_position(*fd)) {
            f->holder = t->slot + 1u;
            t->held_file = fd->file;
        }
        return abi::kErrOk;
    }
    uint64_t position = 0;
    const bool got = copy_from_user(&position, static_cast<hal::VirtAddr>(sqe.addr), sizeof(position));
    if (got) f->position = position;
    end_hold(*t);
    return got ? abi::kErrOk : abi::kErrPerm;
}

// Hands two new descriptors to the caller, or opens none.
int32_t open_fd_pair(Task* t, const abi::Sqe& sqe, FdEntry a, FdEntry b) {
    const hal::VirtAddr dst = static_cast<hal::VirtAddr>(sqe.addr);
    set_close_on_exec(a, sqe.op_flags);
    set_close_on_exec(b, sqe.op_flags);
    const size_t lowest = t->reserve_stdio ? 3 : 0;
    const int32_t first = process_of(t).fds.add(a, lowest);
    if (first < 0) return first;
    const int32_t pair[2] = {first, process_of(t).fds.add(b, lowest)};
    if (pair[1] >= 0 && copy_to_user(dst, pair, sizeof(pair))) return abi::kErrOk;
    if (pair[1] >= 0) process_of(t).fds.drop(static_cast<size_t>(pair[1]));
    process_of(t).fds.drop(static_cast<size_t>(first));
    return pair[1] < 0 ? pair[1] : abi::kErrPerm;
}

int32_t handle_pipe(Task* t, const abi::Sqe& sqe) {
    if (sqe.len < sizeof(int32_t) * 2) return abi::kErrInval;
    const uint32_t p = pipe_create();
    if (p == kNoPipe) return abi::kErrNoMem;
    const int32_t res = open_fd_pair(t, sqe, FdEntry{FdKind::kPipeRead, p, abi::kOpenRead, 0, 0, 0},
                                     FdEntry{FdKind::kPipeWrite, p, abi::kOpenWrite, 0, 0, 0});
    if (res < 0) pipe_free(p);
    return res;
}

int32_t handle_socketpair(Task* t, const abi::Sqe& sqe) {
    if (sqe.len < sizeof(int32_t) * 2) return abi::kErrInval;
    const uint32_t a = pipe_create();
    const uint32_t b = a == kNoPipe ? kNoPipe : pipe_create();
    int32_t res = abi::kErrNoMem;
    if (b != kNoPipe) {
        constexpr uint32_t rw = abi::kOpenRead | abi::kOpenWrite;
        res = open_fd_pair(t, sqe, FdEntry{FdKind::kSocket, b, rw, a, 0, 0},
                           FdEntry{FdKind::kSocket, a, rw, b, 0, 0});
    }
    if (res < 0) {
        if (b != kNoPipe) pipe_free(b);
        if (a != kNoPipe) pipe_free(a);
    }
    return res;
}

int32_t dequeue_ipc_msg(uint32_t endpoint, hal::VirtAddr dst) {
    ServiceEndpoint& svc = g_services[endpoint];
    abi::IpcMsg msg = svc.at(svc.head);
    msg.reserved = (msg.reserved & 0xFFFF0000u) | endpoint;
    int32_t installed_fd = -1;
    uint32_t passed_cap = 0;
    if ((msg.reserved & abi::kIpcFlagPassFd) != 0) {
        passed_cap = static_cast<uint32_t>(msg.file_offset);
        installed_fd = alloc_fd(current_task(), FdKind::kCap, passed_cap, abi::kOpenCloseOnExec);
        msg.file_offset = (installed_fd >= 0) ? static_cast<uint64_t>(installed_fd) : 0xFFFFFFFFull;
    }
    if (!copy_to_user(dst, &msg, sizeof(msg))) {
        if (installed_fd >= 0) {
            process_of(current_task()).fds[static_cast<uint32_t>(installed_fd)] = FdEntry{};
        }
        return abi::kErrPerm;
    }
    if ((msg.reserved & abi::kIpcFlagPassFd) != 0 && installed_fd < 0) {
        cap_release(passed_cap);
    }
    ++svc.head;
    if (!svc.late_notes.empty()) {
        queue_note(svc, svc.late_notes[0]);
        svc.late_notes.erase(0);
    }
    if (svc.head == svc.tail) service_drained(endpoint);
    wake_space_waiters(endpoint);
    return static_cast<int32_t>(sizeof(msg));
}

bool irq_wake_claims(uint32_t irq, hal::CpuId cpu);
void msi_log_storm(uint32_t irq, IrqLine& line);

// Opens a line for its claimants: a masked MSI source too, whose interrupts were lost if it had no mask bits
bool irq_open(uint32_t irq) {
    if (irq < g_irq_lines.size()) {
        IrqLine& line = g_irq_lines[irq];
        if (line.msi_masked && !line.claims.empty()) {
            msi_set_masked(line, false);
            if (line.msi_storm && line.msi == kMsiEnableOnly) (void)irq_wake_claims(irq, current_cpu());
            line.msi_storm = false;
        }
    }
    return g_hal->irq_enable(static_cast<hal::IrqId>(irq));
}

// Shared lines unmask once every owner serviced its device since the last interrupt, at least those it woke. One
// that did not wait may have nothing to service: lines open without it, but seldom enough to bound an interrupt storm.
void irq_unmask_if_serviced(uint32_t irq) {
    bool outstanding = false, woken = false;
    IrqLine& line = g_irq_lines[irq];
    for (const IrqClaim& c : line.claims) {
        outstanding |= c.pending;
        woken |= c.pending && c.woken;
    }
    const uint64_t grace_end = line.fire_tick + kIrqShareGraceTicks;
    if ((outstanding || line.limited) && g_timer_ticks < grace_end) {
        if (line.early_tick != g_timer_ticks) {
            line.early_tick = g_timer_ticks;
            line.early = 0;
        }
        if ((woken || line.limited || line.early >= kIrqEarlyPerTick) && (line.held || g_held_irqs.push_back(irq))) {
            line.held = true;
            note_timer_deadline(time_of_tick(grace_end));
            return;
        }
        ++line.early;
    }
    (void)irq_open(irq);
}

// Opens the held lines whose grace period is over and returns the end of the next one, 0 without any.
uint64_t irq_release_held() {
    uint64_t next = 0;
    for (size_t i = 0; i < g_held_irqs.size();) {
        const uint32_t irq = g_held_irqs[i];
        const uint64_t grace_end = g_irq_lines[irq].fire_tick + kIrqShareGraceTicks;
        if (g_timer_ticks >= grace_end) {
            g_held_irqs.erase(i);
            g_irq_lines[irq].held = false;
            msi_log_storm(irq, g_irq_lines[irq]);
            irq_unmask_if_serviced(irq);
            continue;
        }
        if (next == 0 || grace_end < next) next = grace_end;
        ++i;
    }
    return next;
}

// Consumes the caller's pending interrupt; true when one was pending.
bool irq_consume(uint32_t irq, uint32_t slot) {
    IrqClaim* c = irq_claim(irq, slot);
    if (!c || !c->pending) return false;
    c->pending = c->woken = false;
    irq_unmask_if_serviced(irq);
    return true;
}

// Consumes what is pending on every line the caller claimed, or only opens the lines it has serviced.
bool irq_consume_any(uint32_t slot) {
    bool any = false;
    for (const uint32_t irq : g_tasks[slot].irqs) any |= irq_consume(irq, slot);
    return any;
}

void irq_unmask_owned(uint32_t slot) {
    for (const uint32_t irq : g_tasks[slot].irqs) irq_unmask_if_serviced(irq);
}

// A futex in shared memory is the same one in every process that maps the object.
struct FutexKey {
    hal::VirtAddr va;
    uint32_t shm;
};

bool futex_key(Task* t, uint64_t addr, FutexKey* key) {
    const hal::VirtAddr va = static_cast<hal::VirtAddr>(addr);
    if ((va & 3u) != 0 || va < g_boot->user_vbase || va + 4 > g_boot->user_vbase + g_boot->user_vsize) return false;
    const kern::ShmRef* r = process_of(t).vm.shm_overlap(va, va + 4, g_boot->page_size);
    *key = r ? FutexKey{(va - r->va) | 1u, r->id} : FutexKey{va, 0u};
    return true;
}

// Wait list entry of a futex; different ones may share it.
uint64_t futex_id(const Task& t, const FutexKey& key) {
    return key.shm ? (static_cast<uint64_t>(key.shm) << 32) ^ key.va : (static_cast<uint64_t>(t.aspace) << 48) ^ key.va;
}

int32_t handle_ipc_recv(Task* t, const abi::Sqe& sqe) {
    if (sqe.len < sizeof(abi::IpcMsg)) {
        return abi::kErrInval;
    }
    if (sqe.handle == abi::kIpcRecvAny) {
        t->blocked_futex_va = 0;
        // A wait that ends for another reason than its timeout must not leave the deadline to the next one.
        const auto ended = [t](int32_t status) {
            t->sleep_until = 0;
            return status;
        };
        // The oldest message of all endpoints: a read of one file must not overtake the write to another before it.
        size_t oldest = g_services.size();
        uint32_t oldest_id = 0;
        for (uint64_t mask = g_ready_services; mask; mask &= mask - 1) {
            for (size_t i = static_cast<size_t>(__builtin_ctzll(mask)); i < g_services.size(); i += 64) {
                ServiceEndpoint& svc = g_services[i];
                if (!svc.active || svc.owner_task_idx != process_idx() || svc.head == svc.tail) continue;
                const uint32_t id = svc.at(svc.head).req_id;
                if (oldest == g_services.size() || static_cast<int32_t>(id - oldest_id) < 0) oldest = i, oldest_id = id;
            }
        }
        if (oldest != g_services.size()) {
            return ended(dequeue_ipc_msg(static_cast<uint32_t>(oldest), static_cast<hal::VirtAddr>(sqe.addr)));
        }
        const bool kcons_owner = __atomic_load_n(&g_kcons_owner_id, __ATOMIC_ACQUIRE) == static_cast<int32_t>(t->pid);
        if (kcons_owner) g_kcons_waiting = false;
        const bool wake_klog = kcons_owner && (sqe.op_flags & abi::kIpcRecvWakeKlog) != 0;
        if (wake_klog && __atomic_load_n(&g_kcons_pending, __ATOMIC_ACQUIRE) != 0u) return ended(0);
        if ((sqe.op_flags & abi::kIpcRecvNoWait) != 0) {
            return ended(abi::kErrAgain); // Non-blocking poll for batched server drain
        }
        // The re-run after the timer ended the wait reports the timeout instead of blocking anew
        const bool timed = (sqe.op_flags & abi::kIpcRecvTimeout) != 0 && sqe.aux[1] != 0;
        if (timed && has_passed(t->sleep_until)) {
            t->blocked_svc_idx = -1;
            return ended(abi::kErrAgain);
        }
        FutexKey futex{};
        if ((sqe.op_flags & abi::kIpcRecvWakeFutex) != 0) {
            uint32_t cur = 0;
            if (!futex_key(t, sqe.aux[2], &futex) || !copy_from_user(&cur, static_cast<hal::VirtAddr>(sqe.aux[2]), sizeof(cur))) {
                return abi::kErrInval;
            }
            if (cur != static_cast<uint32_t>(sqe.offset)) return ended(0);
        }
        int32_t wake_irq = -1;
        if ((sqe.op_flags & abi::kIpcRecvWakeIrq) != 0) {
            const uint64_t irq = sqe.aux[0];
            const bool any = irq == abi::kIrqAny;
            if (!any && (irq == 0 || !irq_claim(irq, t->slot))) {
                return abi::kErrPerm;
            }
            wake_irq = any ? kBlockedAnyIrq : static_cast<int32_t>(irq);
            // A pending IRQ ends the wait at once; the line stays masked until the device was serviced.
            if (any ? irq_consume_any(t->slot) : irq_consume(static_cast<uint32_t>(irq), t->slot)) return ended(0);
        }
        if (futex.va) t->wait_on(WaitOn::kFutex, futex_id(*t, futex));
        else t->set_state(TaskState::kBlocked);
        t->blocked_svc_idx = -2;
        t->blocked_req_id = 0;
        t->blocked_deadline = 0;
        t->blocked_irq = wake_irq;
        t->blocked_futex_va = futex.va;
        t->blocked_futex_shm = futex.shm;
        if (kcons_owner) g_kcons_waiting = wake_klog; // other servers' waits must not clear the console's
        if (!timed) {
            t->sleep_until = 0;
        } else if (t->sleep_until == 0) {
            arm_sleep(*t, sqe, sqe.aux[1], (sqe.op_flags & abi::kIpcRecvLazy) != 0);
        }
        note_sleep(*t); // also when it blocks again: the last wakeup may have dropped it
        if (wake_irq != -1) {
            const bool any = wake_irq == kBlockedAnyIrq;
            if (any) irq_unmask_owned(t->slot);
            else irq_unmask_if_serviced(static_cast<uint32_t>(wake_irq));
            if (any ? irq_consume_any(t->slot) : irq_consume(static_cast<uint32_t>(wake_irq), t->slot)) {
                t->set_state(TaskState::kRunnable);
                t->blocked_svc_idx = -1;
                t->blocked_irq = -1;
                t->blocked_futex_va = 0;
                t->sleep_until = 0;
                return 0;
            }
        }
        return abi::kErrAgain;
    }
    if (sqe.handle >= g_services.size() || !g_services[sqe.handle].active) {
        return abi::kErrBadFd;
    }
    ServiceEndpoint& svc = g_services[sqe.handle];
    if (svc.owner_task_idx != process_idx()) {
        return abi::kErrPerm;
    }
    if (svc.head == svc.tail) {
        t->wait_on(WaitOn::kService, sqe.handle);
        t->blocked_svc_idx = static_cast<int32_t>(sqe.handle);
        t->blocked_req_id = 0;
        t->blocked_deadline = 0;
        return abi::kErrAgain;
    }
    return dequeue_ipc_msg(sqe.handle, static_cast<hal::VirtAddr>(sqe.addr));
}

int32_t handle_ipc_reply(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapServer) == 0) {
        return abi::kErrPerm;
    }
    if (sqe.aux[0] == abi::kReplyWorking) {
        g_tasks[process_idx()].working_at = g_hal->timer_now();
        return abi::kErrOk;
    }
    if (sqe.handle == 0) {
        return abi::kErrInval;
    }
    if (sqe.aux[0] == abi::kReplyQuery) return request_waits(sqe.handle, static_cast<uint32_t>(process_idx())) ? 1 : 0;
    uint32_t pass_cap = 0;
    if (sqe.aux[0] == abi::kReplyPassFd) {
        const uint32_t cfd = static_cast<uint32_t>(sqe.aux[1]);
        if (!process_of(t).fds.open(cfd)) return abi::kErrBadFd;
        const FdEntry& cfe = process_of(t).fds[cfd];
        if (cfe.kind != FdKind::kCap || cfe.service_idx == 0) return abi::kErrInval;
        pass_cap = cfe.service_idx;
    }
    ++g_ipc_replies;
    wake_req_waiters(sqe.handle, static_cast<int32_t>(sqe.op_flags), static_cast<uint32_t>(process_idx()), pass_cap);
    return abi::kErrOk;
}

int32_t handle_cap(Task* t, const abi::Sqe& sqe) {
    if (sqe.op_flags == abi::kCapMint) {
        const uint32_t cap_id = cap_mint_obj(process_of(t).pid, sqe.aux[0], static_cast<uint32_t>(sqe.aux[1]));
        if (cap_id == 0) return abi::kErrNoMem;
        const int32_t fd = alloc_fd(t, FdKind::kCap, cap_id, abi::kOpenCloseOnExec);
        if (fd < 0) {
            cap_release(cap_id);
            return fd;
        }
        return fd;
    }
    if (sqe.op_flags == abi::kCapInspect) {
        if (!process_of(t).fds.open(sqe.handle)) return abi::kErrBadFd;
        const FdEntry& fe = process_of(t).fds[sqe.handle];
        if (fe.kind != FdKind::kCap || fe.service_idx == 0 || fe.service_idx >= g_cap_objs.size()) return abi::kErrInval;
        const CapObj& cap = g_cap_objs[fe.service_idx];
        if (cap.refs == 0 || cap.issuer_pid != process_of(t).pid) return abi::kErrPerm;
        if (sqe.addr != 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &cap.tag, sizeof(cap.tag))) {
            return abi::kErrPerm;
        }
        return static_cast<int32_t>(cap.rights);
    }
    return abi::kErrInval;
}

int32_t handle_vm(Task* t, const abi::Sqe& sqe) {
    if (sqe.op_flags == abi::kVmQuery) {
        abi::VmCaps caps{};
        if (g_hal->vm_query) (void)g_hal->vm_query(&caps);
        if (sqe.addr == 0 || !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &caps, sizeof(caps))) {
            return abi::kErrPerm;
        }
        return abi::kErrOk;
    }
    if ((t->caps & kCapSuper) == 0 && t->uid != 0) return abi::kErrPerm;
    if (sqe.op_flags == abi::kVmCreate) {
        if (!g_hal->vm_create) return abi::kErrNotImpl;
        const int32_t vm_id = g_hal->vm_create();
        if (vm_id <= 0 || vm_id >= 16) return abi::kErrNoMem;
        const int32_t fd = alloc_fd(t, FdKind::kVm, static_cast<uint32_t>(vm_id), abi::kOpenCloseOnExec);
        if (fd < 0) {
            if (g_hal->vm_destroy) g_hal->vm_destroy(vm_id);
            return fd;
        }
        g_vm_refs[vm_id] = 1u;
        return fd;
    }
    if (!process_of(t).fds.open(sqe.handle)) return abi::kErrBadFd;
    const FdEntry& fe = process_of(t).fds[sqe.handle];
    if (fe.kind != FdKind::kVm || fe.service_idx == 0 || fe.service_idx >= 16u) return abi::kErrInval;
    const int32_t vm_id = static_cast<int32_t>(fe.service_idx);

    if (sqe.op_flags == abi::kVmMapMem) {
        if (!g_hal->vm_map_page) return abi::kErrNotImpl;
        abi::VmMapReq req{};
        if (sqe.addr == 0 || !copy_from_user(&req, static_cast<hal::VirtAddr>(sqe.addr), sizeof(req))) {
            return abi::kErrPerm;
        }
        if ((req.gpa & 0xFFFu) != 0) return abi::kErrInval;
        const bool writable = (req.flags & 1u) != 0;
        kern::SpinLockGuard sg(g_shm_lock);
        ShmObject* o = shm_obj_locked(req.shm_id);
        if (!o) return abi::kErrNoEnt;
        if (o->owner != process_of(t).pid && !o->allowed.has(t->slot) && (t->caps & kCapSuper) == 0) {
            return abi::kErrPerm;
        }
        const uint32_t npages = (req.size > 0)
            ? static_cast<uint32_t>((req.size + 4095u) / 4096u)
            : o->npages;
        if (npages == 0 || npages > o->npages) return abi::kErrInval;
        for (uint32_t p = 0; p < npages; ++p) {
            if (!g_hal->vm_map_page(vm_id, req.gpa + static_cast<uint64_t>(p) * 4096u, o->page(p), writable)) {
                return abi::kErrNoMem;
            }
        }
        return abi::kErrOk;
    }
    if (sqe.op_flags == abi::kVmGetRegs) {
        if (!g_hal->vm_get_regs) return abi::kErrNotImpl;
        abi::VmRegs regs{};
        if (!g_hal->vm_get_regs(vm_id, &regs)) return abi::kErrInval;
        if (sqe.addr == 0 || !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &regs, sizeof(regs))) {
            return abi::kErrPerm;
        }
        return abi::kErrOk;
    }
    if (sqe.op_flags == abi::kVmSetRegs) {
        if (!g_hal->vm_set_regs) return abi::kErrNotImpl;
        abi::VmRegs regs{};
        if (sqe.addr == 0 || !copy_from_user(&regs, static_cast<hal::VirtAddr>(sqe.addr), sizeof(regs))) {
            return abi::kErrPerm;
        }
        return g_hal->vm_set_regs(vm_id, regs) ? abi::kErrOk : abi::kErrInval;
    }
    if (sqe.op_flags == abi::kVmRun) {
        if (!g_hal->vm_run) return abi::kErrNotImpl;
        abi::VmExit ex{};
        if (!g_hal->vm_run(vm_id, &ex)) return abi::kErrInval;
        if (sqe.addr != 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ex, sizeof(ex))) {
            return abi::kErrPerm;
        }
        return abi::kErrOk;
    }
    if (sqe.op_flags == abi::kVmAttachPci) {
        if (!g_hal->vm_attach_pci) return abi::kErrNotImpl;
        return g_hal->vm_attach_pci(vm_id, static_cast<uint16_t>(sqe.aux[0])) ? abi::kErrOk : abi::kErrNoEnt;
    }
    return abi::kErrInval;
}

bool task_va_range_busy(const Task* t, hal::VirtAddr start_va, size_t num_pages);
hal::VirtAddr default_mmap_base();
bool find_free_va_range(const Task* t, hal::VirtAddr start_va, size_t reserve_bytes,
                        hal::VirtAddr guard_limit, hal::VirtAddr* out_va);

int32_t dev_map_mmio_range(Task* t, hal::VirtAddr va, hal::PhysAddr pa,
                           size_t num_pages, bool* out_newly_mapped = nullptr) {
    if (out_newly_mapped) *out_newly_mapped = false;
    if (num_pages == 0) return abi::kErrOk;
    const size_t page = g_boot->page_size;
    if (task_va_range_busy(t, va, num_pages)) {
        bool same = (g_hal->aspace_query_page != nullptr);
        if (same) {
            for (size_t p = 0; p < num_pages; ++p) {
                hal::PhysAddr cur_pa = 0;
                if (!g_hal->aspace_query_page(t->aspace, va + static_cast<hal::VirtAddr>(p) * page, &cur_pa, nullptr) ||
                    cur_pa != pa + static_cast<hal::PhysAddr>(p) * page) {
                    same = false;
                    break;
                }
            }
        }
        return same ? abi::kErrOk : abi::kErrExists;
    }
    for (size_t p = 0; p < num_pages; ++p) {
        if (!g_hal->aspace_map_page(t->aspace, va + static_cast<hal::VirtAddr>(p) * page,
                                    pa + static_cast<hal::PhysAddr>(p) * page,
                                    hal::kMapRead | hal::kMapWrite | hal::kMapDevice)) {
            for (size_t u = 0; u < p; ++u) {
                g_hal->aspace_map_page(t->aspace, va + static_cast<hal::VirtAddr>(u) * page, 0, 0);
            }
            return abi::kErrNoMem;
        }
    }
    if (out_newly_mapped) *out_newly_mapped = true;
    return abi::kErrOk;
}

// Device mappings (PCI BARs, firmware framebuffer) per address space, allocated from the HAL device
// VA window, or from the user window above the mmap base when the HAL provides none.
struct DevMapping {
    hal::AspaceId aspace;
    uint32_t      attr;
    hal::PhysAddr pa;
    uint64_t      bytes;
    hal::VirtAddr va;
    uint64_t reserved = 0; // unmapped VA following the fixed boot frames
};
kern::Vec<DevMapping> g_dev_maps;
kern::SpinLock g_dev_map_lock; // Taken without g_kern_lock from the lock-free aspace_create paths

void dev_maps_forget(hal::AspaceId aspace) {
    kern::SpinLockGuard guard(g_dev_map_lock);
    for (size_t i = g_dev_maps.size(); i > 0; --i) {
        if (g_dev_maps[i - 1].aspace == aspace) g_dev_maps.erase(i - 1);
    }
}

bool dev_va_overlaps(hal::AspaceId aspace, hal::VirtAddr va, uint64_t bytes, hal::VirtAddr* next) {
    kern::SpinLockGuard guard(g_dev_map_lock);
    for (const DevMapping& m : g_dev_maps) {
        if (m.aspace == aspace && va < m.va + m.bytes + m.reserved && m.va < va + bytes) {
            *next = m.va + static_cast<hal::VirtAddr>(m.bytes + m.reserved);
            return true;
        }
    }
    return false;
}

// Map [pa, pa + bytes) into t's device VA; reuses an identical existing mapping of the same aspace.
int32_t dev_map_alloc(Task* t, hal::PhysAddr pa, uint64_t bytes, uint32_t attr, hal::VirtAddr* out_va,
                      hal::VirtAddr required_va = 0) {
    const uint32_t page_sz = g_boot->page_size;
    if (bytes == 0 || (pa & (page_sz - 1u)) != 0 || (bytes & (page_sz - 1u)) != 0) return abi::kErrInval;
    // Syscalls serialize on g_kern_lock; g_dev_map_lock only guards against dev_maps_forget() of other aspaces.
    {
        kern::SpinLockGuard guard(g_dev_map_lock);
        for (size_t i = g_dev_maps.size(); i > 0; --i) {
            const DevMapping& m = g_dev_maps[i - 1];
            if (m.aspace != t->aspace) continue;
            hal::PhysAddr cur = 0;
            if (g_hal->aspace_query_page && (!g_hal->aspace_query_page(t->aspace, m.va, &cur, nullptr) || cur != m.pa)) {
                g_dev_maps.erase(i - 1); // Unmapped by the task since
                continue;
            }
            if (m.pa == pa && m.attr == attr && m.bytes >= bytes) {
                if (required_va && required_va != m.va) return abi::kErrNoMem;
                *out_va = m.va;
                return abi::kErrOk;
            }
        }
    }
    const bool hal_window = g_boot->dev_vsize != 0;
    const hal::VirtAddr base = hal_window ? g_boot->dev_vbase : default_mmap_base();
    const hal::VirtAddr end = hal_window ? g_boot->dev_vbase + g_boot->dev_vsize
                                         : user_mmap_limit();
    const uint64_t tail = hal_window && pa && pa == g_boot->fb_spares && g_boot->dma_limit ? bytes : 0;
    if (bytes + tail > static_cast<uint64_t>(end - base)) return abi::kErrNoMem;
    // 2 MiB alignment for large apertures keeps page-table usage dense.
    const hal::VirtAddr align = !required_va && bytes >= 0x200000u ? 0x200000u : page_sz;
    const size_t pages = static_cast<size_t>(bytes / page_sz);
    hal::VirtAddr va = required_va ? required_va : base;
    for (;;) {
        va = (va + align - 1u) & ~(align - 1u);
        if (required_va && va != required_va) return abi::kErrNoMem;
        if (va < base || va > end || static_cast<uint64_t>(end - va) < bytes + tail) return abi::kErrNoMem;
        hal::VirtAddr next = 0;
        if (dev_va_overlaps(t->aspace, va, bytes + tail, &next)) {
            va = next;
            continue;
        }
        if (!hal_window) {
            hal::VirtAddr free_va = 0;
            if (!find_free_va_range(t, va, static_cast<size_t>(bytes), end, &free_va)) return abi::kErrNoMem;
            if (free_va != va) {
                va = free_va;
                continue;
            }
        }
        break;
    }
    {
        kern::SpinLockGuard guard(g_dev_map_lock);
        if (!g_dev_maps.push_back(DevMapping{t->aspace, attr, pa, bytes, va, tail})) return abi::kErrNoMem;
    }
    for (size_t p = 0; p < pages; ++p) {
        const hal::VirtAddr pva = va + static_cast<hal::VirtAddr>(p) * page_sz;
        if (!g_hal->aspace_map_page(t->aspace, pva, pa + static_cast<hal::PhysAddr>(p) * page_sz,
                                    hal::kMapRead | hal::kMapWrite | attr)) {
            for (size_t u = 0; u < p; ++u) g_hal->aspace_map_page(t->aspace, va + static_cast<hal::VirtAddr>(u) * page_sz, 0, 0);
            kern::SpinLockGuard guard(g_dev_map_lock);
            for (size_t i = g_dev_maps.size(); i > 0; --i) {
                if (g_dev_maps[i - 1].aspace == t->aspace && g_dev_maps[i - 1].va == va) {
                    g_dev_maps.erase(i - 1);
                    break;
                }
            }
            return abi::kErrNoMem;
        }
    }
    *out_va = va;
    return abi::kErrOk;
}

// Map memory BAR n uncached (or write-combining if requested and prefetchable) and describe it in `out`.
// Prefetchable apertures shrink to the available device VA; register BARs are mapped whole or not at all.
void pci_map_bar(Task* t, const PciDevice& d, uint32_t n, bool wc, abi::PciBar& out) {
    const kern::pci::Bar& b = d.bars[n];
    out = abi::PciBar{b.addr, b.size, 0, 0, b.flags, 0};
    const bool io = (b.flags & abi::kPciBarIo) != 0u;
    if ((io && g_boot->pci_io_phys == 0) || b.size == 0 || b.addr == 0) return;
    const uint64_t page_sz = g_boot->page_size;
    const uint64_t phys = (io ? g_boot->pci_io_phys : g_boot->pci_mem_phys) + b.addr;
    const hal::PhysAddr pa = static_cast<hal::PhysAddr>(phys & ~(page_sz - 1u));
    const uint64_t sub = phys - pa;
    const bool pref = (b.flags & abi::kPciBarPrefetch) != 0u;
    const bool want_wc = wc && !io;
    const uint32_t attr = hal::kMapDevice | (want_wc ? hal::kMapWriteCombine : 0u);
    uint64_t bytes = (sub + b.size + page_sz - 1u) & ~(page_sz - 1u);
    if (bytes > static_cast<uint64_t>(~static_cast<size_t>(0))) bytes = static_cast<uint64_t>(~static_cast<size_t>(0)) & ~(page_sz - 1u);
    if (want_wc && g_hal->mtrr_add) {
        (void)g_hal->mtrr_add(pa, bytes, hal::MemCacheType::kWriteCombine);
    }
    hal::VirtAddr va = 0;
    int32_t rc = dev_map_alloc(t, pa, bytes, attr, &va);
    while (rc != abi::kErrOk && (pref || want_wc) && bytes > page_sz) {
        bytes = (bytes >> 1) & ~(page_sz - 1u);
        rc = dev_map_alloc(t, pa, bytes, attr, &va);
    }
    if (rc != abi::kErrOk) {
        kern::String msg;
        msg.fmt("[kern] pci %02x:%02x.%u bar%u: no device VA for %llu bytes\n", d.bus, d.slot, d.func, n,
                static_cast<unsigned long long>(b.size));
        kwrite(msg.c_str());
        return;
    }
    uint32_t qflags = 0;
    hal::PhysAddr qpa = 0;
    const bool is_wc = g_hal->aspace_query_page && g_hal->aspace_query_page(t->aspace, va, &qpa, &qflags) &&
                       (qflags & hal::kMapWriteCombine) != 0u;
    out.va = static_cast<uint64_t>(va) + sub;
    out.map_size = (bytes - sub < b.size) ? bytes - sub : b.size;
    out.flags |= abi::kPciBarMapped | (is_wc ? abi::kPciBarWc : 0u);
}

kern::SpinLock g_cpu_reg_lock;

int32_t hw_reg_status(int32_t rc) {
    switch (rc) {
    case hal::kHwRegOk:     return abi::kErrOk;
    case hal::kHwRegDenied: return abi::kErrPerm;
    case hal::kHwRegFault:  return abi::kErrIo;
    default:                return abi::kErrNotImpl;
    }
}

// Runs the HAL CPU register read on `cpu`: directly, or by IPI into its PerCpu mailbox.
int32_t cpu_reg_on(hal::CpuId cpu, uint32_t reg, uint64_t* val, bool write = false) {
    if (write ? !g_hal->cpu_reg_write : !g_hal->cpu_reg_read) return abi::kErrNotImpl;
    if (!g_online_cpus.test(cpu)) {
        return abi::kErrNoEnt;
    }
    const hal::CpuId me = current_cpu();
    if (cpu == me) return hw_reg_status(write ? g_hal->cpu_reg_write(reg, *val) : g_hal->cpu_reg_read(reg, val));
    if (!g_hal->ipi_send) return abi::kErrNotImpl;
    auto poll = [me]() {
        service_pending_tlb_shootdown(me);
        service_cpu_reg_request(me);
    };
    g_cpu_reg_lock.lock_polling(poll);
    PerCpu& pc = g_per_cpu[cpu];
    pc.reg_num = reg, pc.reg_write = write, pc.reg_val = *val;
    const uint32_t seq = pc.reg_req_seq + 1u;
    __atomic_store_n(&pc.reg_req_seq, seq, __ATOMIC_RELEASE);
    g_hal->ipi_send(cpu);
    bool done = false;
    for (uint32_t spin = 0; spin < 50000000u && !done; ++spin) {
        done = __atomic_load_n(&pc.reg_ack_seq, __ATOMIC_ACQUIRE) == seq;
        if (!done) {
            poll();
            kern::cpu_relax();
        }
    }
    const int32_t rc = done ? hw_reg_status(pc.reg_rc) : abi::kErrTimedOut;
    if (done) *val = pc.reg_val;
    g_cpu_reg_lock.unlock();
    return rc;
}

int32_t handle_affinity(Task* t, Task& target, const abi::Sqe& sqe, bool* should_resched) {
    kern::CpuSet& set = affinity(target);
    const size_t words = (g_cpu_limit + 31u) / 32u;
    const bool buffer = sqe.addr != 0;
    const bool write = buffer ? sqe.op_flags == abi::kAffinitySet : sqe.op_flags != 0;
    if (!write) {
        if (!buffer) { // the result must stay positive
            if (set.next(31) != kern::CpuSet::kNone) return abi::kErrTooBig;
            return static_cast<int32_t>(set.bits32(0));
        }
        if (sqe.op_flags != abi::kAffinityGet) return abi::kErrInval;
        for (size_t i = 0; i < words && (i + 1u) * 4u <= sqe.len; ++i) {
            const uint32_t w = set.bits32(i);
            if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr + i * 4u), &w, sizeof(w))) return abi::kErrPerm;
        }
        return static_cast<int32_t>(words * 4u);
    }
    if (&target != t && t->uid != 0 && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
    const size_t n = buffer ? sqe.len / 4u : 1u;
    auto word = [&](size_t i, uint32_t& w) {
        w = sqe.op_flags;
        return !buffer || copy_from_user(&w, static_cast<hal::VirtAddr>(sqe.addr + i * 4u), sizeof(w));
    };
    // Build the new set first: a CPU that is not online refuses the whole request.
    kern::CpuSet& next = g_scratch_cpus;
    next.reset();
    bool any = false;
    for (size_t i = 0; i < n; ++i) {
        uint32_t w = 0;
        if (!word(i, w)) return abi::kErrPerm;
        if (w != 0 && i >= words) return abi::kErrInval;
        if ((w & ~(i < words ? g_online_cpus.bits32(i) : 0u)) != 0) return abi::kErrInval;
        for (; w != 0; w &= w - 1u) next.set(static_cast<uint32_t>(i * 32u) + static_cast<uint32_t>(__builtin_ctz(w)));
        any |= next.bits32(i) != 0;
    }
    if (!any) return abi::kErrInval;
    set.assign(next);
    const int32_t on = target.running_on_cpu;
    if (on >= 0 && !set.test(static_cast<uint32_t>(on))) {
        if (static_cast<uint32_t>(on) == current_cpu()) *should_resched = true;
        else if (g_hal->ipi_send) kick_cpu(static_cast<uint32_t>(on));
    }
    return abi::kErrOk;
}

kern::Vec<abi::PciIrqRoute> g_pci_routes; // of all buses, from a service that knows the platform

const abi::PciIrqRoute* pci_irq_route(const PciDevice& dev) {
    uint32_t pin = g_hal->pci_read32(dev.bus, dev.slot, dev.func, abi::kPciRegIrq) >> 8 & 0xFFu;
    if (pin == 0 || pin > 4) return nullptr;
    for (const PciDevice* d = &dev;; d = &g_pci_devs[static_cast<size_t>(d->parent)]) {
        for (const abi::PciIrqRoute& r : g_pci_routes) if (r.bus == d->bus && r.slot == d->slot && r.pin == pin) return &r;
        if (d->parent < 0) return nullptr;
        pin = (pin - 1u + d->slot) % 4u + 1u; // the bridge rotates the pins by the slot
    }
}

// Interrupt disable and interrupt status came together with PCI 2.3.
bool pci_has_intx_status(const PciDevice& d) {
    const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu;
    g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, cmd ^ abi::kPciCmdIntxOff);
    const uint32_t now = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand);
    g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, cmd);
    return ((now ^ cmd) & abi::kPciCmdIntxOff) != 0;
}

bool irq_claimed(uint32_t irq) { return irq < g_irq_lines.size() && !g_irq_lines[irq].claims.empty(); }

bool pci_driven_by(const PciDevice& d, uint32_t slot) {
    const uint32_t pid = g_tasks[slot].pid;
    return pid != 0 && (pid == d.owner_pid || pid == d.dma_pid);
}

// Its driver claimed the interrupt. The first disk and network card may have one without being bound to it.
bool pci_irq_claimed(const PciDevice& d) {
    if (!irq_claimed(d.irq)) return false;
    if (d.owner_pid == 0 && d.dma_pid == 0) return d.cls == abi::kPciClassStorage || d.cls == abi::kPciClassNetwork;
    for (const IrqClaim& c : g_irq_lines[d.irq].claims) if (pci_driven_by(d, c.slot)) return true;
    return false;
}

// A running driver keeps the interrupt it has, its function only gets the new one for kDevMapPciIntx.
int32_t set_pci_routes(const abi::Sqe& sqe) {
    const size_t count = sqe.len / sizeof(abi::PciIrqRoute);
    if (!g_hal->irq_of_line || !g_hal->irq_set_mode || !g_hal->pci_read32 || !g_hal->pci_write32) return abi::kErrNotImpl;
    if (count == 0 || sqe.len % sizeof(abi::PciIrqRoute) != 0) return abi::kErrInval;
    kern::Vec<abi::PciIrqRoute> routes;
    for (size_t i = 0; i < count; ++i) {
        abi::PciIrqRoute r{};
        const bool read = copy_from_user(&r, static_cast<hal::VirtAddr>(sqe.addr + i * sizeof(r)), sizeof(r));
        if (read && routes.push_back(r)) continue;
        routes.release();
        return read ? abi::kErrNoMem : abi::kErrPerm;
    }
    g_pci_routes.release();
    g_pci_routes = routes;
    int32_t routed = 0;
    for (PciDevice& d : g_pci_devs) {
        const abi::PciIrqRoute* const r = pci_irq_route(d);
        const hal::IrqId irq = r ? g_hal->irq_of_line(r->line) : 0;
        if (irq == 0) continue;
        if (!g_irq_lines.reserve(irq + 1u)) return abi::kErrNoMem;
        if (!irq_claimed(irq)) g_hal->irq_set_mode(irq, (r->flags & abi::kPciIrqLevel) != 0, (r->flags & abi::kPciIrqLow) != 0);
        if (d.msi_enabled == 0) {
            if (!pci_irq_claimed(d)) d.irq = irq;
            g_irq_lines[d.irq].routed = true;
        }
        d.intx_irq = irq;
        d.intx_status = pci_has_intx_status(d);
        g_irq_lines[irq].routed = true;
        ++routed;
    }
    return routed;
}

uint32_t platform_cap(uint32_t kind) {
    if (kind == abi::kPlatformSun8iEmac) return kCapNet;
    if (kind == abi::kPlatformSunxiMmc) return kCapBlk;
    return kCapConsole;
}

// These pages can outlive gpu-srv if it dies during scanout. Keep them
// pinned until a replacement restores the firmware plane and releases them.
int32_t scanout_frame(Task* t, const abi::Sqe& sqe) {
    static hal::PhysAddr frames[2]{};
    using Op = abi::ScanoutOp;
    if (!(t->caps & kCapConsole)) return abi::kErrPerm;
    if (!g_boot->fb_spares || !g_boot->dma_limit || sqe.aux[0] >= 2 ||
        sqe.aux[1] > static_cast<uint32_t>(Op::Release) || sqe.len != sizeof(uint64_t)) return abi::kErrInval;
    const auto op = static_cast<Op>(sqe.aux[1]);
    const size_t span = g_boot->fb_spare_bytes, page = g_boot->page_size;
    hal::VirtAddr va = 0;
    {
        kern::SpinLockGuard guard(g_dev_map_lock);
        for (const auto& m : g_dev_maps) {
            if (m.pa != g_boot->fb_spares || m.reserved != 2 * span) continue;
            if (m.aspace != t->aspace) return abi::kErrPerm;
            va = m.va + m.bytes + sqe.aux[0] * span;
        }
    }
    if (!va || !span || span % page) return abi::kErrInval;
    auto& pa = frames[sqe.aux[0]];
    const size_t pages = span / page;
    if (op == Op::Acquire) {
        if (pa) return abi::kErrExists;
        pa = g_pmm.alloc_contiguous_below(pages, g_boot->dma_limit, 0, kern::PageUse::kKernel);
        if (!pa) return abi::kErrNoMem;
        size_t i = 0;
        for (; i < span; i += page) {
            g_hal->phys_zero(pa + i, page);
            if (!g_hal->aspace_map_page(t->aspace, va + i, pa + i,
                    hal::kMapRead | hal::kMapWrite | hal::kMapDevice | hal::kMapWriteCombine)) break;
        }
        if (i != span) {
            while (i) g_hal->aspace_map_page(t->aspace, va + (i -= page), 0, 0);
            g_pmm.free_contiguous(pa, pages);
            pa = 0;
            return abi::kErrNoMem;
        }
    }
    const uint64_t result = pa;
    const bool ok = copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &result, sizeof(result));
    if (pa && (op == Op::Release || (!ok && op == Op::Acquire))) {
        for (size_t i = 0; i < span; i += page)
            if (!g_hal->aspace_map_page(t->aspace, va + i, 0, 0)) return abi::kErrInval;
        g_pmm.free_contiguous(pa, pages);
        pa = 0;
    }
    return ok ? abi::kErrOk : abi::kErrPerm;
}

int32_t handle_dev_map(Task* t, const abi::Sqe& sqe) {
    if (sqe.op_flags == abi::kDevMapScanout) return scanout_frame(t, sqe);
    if (sqe.op_flags == abi::kDevMapPlatform || sqe.op_flags == abi::kDevMapMediaPresent) {
        const uint64_t index = sqe.aux[0];
        if (index >= g_boot->platform_device_count) return abi::kErrNoEnt;
        const hal::PlatformDevice& dev = g_boot->platform_devices[index];
        const uint32_t cap = platform_cap(dev.kind);
        if (!(t->caps & cap)) return abi::kErrPerm;
        if (sqe.op_flags == abi::kDevMapMediaPresent)
            return dev.media_present ? static_cast<int32_t>(dev.media_present()) : static_cast<int32_t>(abi::kErrNotImpl);
        if (sqe.aux[1] && dev.kind != sqe.aux[1]) return abi::kErrPerm;
        if (sqe.len != sizeof(abi::PlatformDevInfo)) return abi::kErrInval;
        const uint64_t page = g_boot->page_size, offset = dev.phys & (page - 1u);
        hal::VirtAddr va = 0;
        const uint64_t bytes = (offset + dev.size + page - 1u) & ~(page - 1u);
        const int32_t rc = dev_map_alloc(t, dev.phys - offset, bytes, hal::kMapDevice, &va);
        if (rc != abi::kErrOk) return rc;
        abi::PlatformDevInfo info{.mmio_va = va + offset, .mmio_size = dev.size, .irq = dev.irq,
                                 .kind = dev.kind, .mac = {}, .reserved = {}, .clock_hz = dev.clock_khz * 1000u};
        for (size_t i = 0; i < sizeof(info.mac); ++i) info.mac[i] = dev.mac[i];
        return copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &info, sizeof(info)) ? abi::kErrOk : abi::kErrPerm;
    }
    if (sqe.op_flags == abi::kDevMapPciDmaKeep) return set_dma_keep(*t, sqe);
    if (sqe.op_flags == abi::kDevMapPciCfgWrite) {
        // Owner-only masked write32 to the device-specific config region (no header/BAR access).
        abi::PciCfgWrite w{};
        const uint16_t reg = static_cast<uint16_t>(sqe.aux[1] & 0xFFCu);
        if (sqe.len < sizeof(w) || reg < abi::kPciCfgDevSpecific || !g_hal->pci_read32 || !g_hal->pci_write32 ||
            !copy_from_user(&w, static_cast<hal::VirtAddr>(sqe.addr), sizeof(w))) {
            return abi::kErrInval;
        }
        const uint32_t bdf = static_cast<uint32_t>(sqe.aux[0]);
        for (size_t i = 0; i < g_pci_devs.size(); ++i) {
            const PciDevice& d = g_pci_devs[i];
            if (d.bus != ((bdf >> 8) & 0xFFu) || d.slot != ((bdf >> 3) & 0x1Fu) || d.func != (bdf & 0x7u)) continue;
            if ((t->caps & abi::kCapSuper) == 0 && d.owner_pid != t->pid && d.dma_pid != t->pid) return abi::kErrPerm;
            const uint32_t cur = g_hal->pci_read32(d.bus, d.slot, d.func, reg);
            g_hal->pci_write32(d.bus, d.slot, d.func, reg, (cur & ~w.mask) | (w.value & w.mask));
            return abi::kErrOk;
        }
        return abi::kErrNoEnt;
    }
    if (sqe.op_flags == abi::kDevMapCpuReg || sqe.op_flags == abi::kDevMapSideband) {
        // Read-only hardware monitoring registers; the arch HAL enforces the register allow-list.
        if ((t->caps & (abi::kCapSuper | abi::kCapHwmon)) == 0) return abi::kErrPerm;
        int32_t rc = abi::kErrNotImpl;
        if (sqe.op_flags == abi::kDevMapCpuReg) {
            if (sqe.len < sizeof(uint64_t)) return abi::kErrInval;
            uint64_t v = 0;
            rc = cpu_reg_on(static_cast<hal::CpuId>(sqe.aux[0]), static_cast<uint32_t>(sqe.aux[1]), &v);
            if (rc == abi::kErrOk && !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &v, sizeof(v))) {
                rc = abi::kErrPerm;
            }
        } else if (g_hal->sideband_read) {
            if (sqe.len < sizeof(uint32_t)) return abi::kErrInval;
            uint32_t v = 0;
            rc = hw_reg_status(g_hal->sideband_read(static_cast<uint32_t>(sqe.aux[2]), static_cast<uint32_t>(sqe.aux[0]),
                                                    static_cast<uint32_t>(sqe.aux[1]), &v));
            if (rc == abi::kErrOk && !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &v, sizeof(v))) {
                rc = abi::kErrPerm;
            }
        }
        return rc;
    }
    if (sqe.op_flags == 3 || sqe.op_flags == 4 || sqe.op_flags == abi::kDevMapEhciHandoff || sqe.op_flags == abi::kDevMapPciDmaOn) {
        // op_flags == 3: scoped per-device PCI handle (BAR mapping + metadata).
        // op_flags == 4: scoped PCI config space read32 (aux[0]=bdf, aux[1]=offset).
        // kDevMapEhciHandoff: scoped EHCI USBLEGSUP BIOS-to-OS handoff (aux[0]=bdf, aux[1]=eecp).
        // kDevMapPciDmaOn: bus mastering on, the driver has reset the device (aux[0]=bdf).
        const uint32_t bdf = static_cast<uint32_t>(sqe.aux[0]);
        const uint8_t bus  = static_cast<uint8_t>((bdf >> 8) & 0xFFu);
        const uint8_t slot = static_cast<uint8_t>((bdf >> 3) & 0x1Fu);
        const uint8_t func = static_cast<uint8_t>(bdf & 0x7u);
        for (size_t i = 0; i < g_pci_devs.size(); ++i) {
            const PciDevice& d = g_pci_devs[i];
            if (d.bus == bus && d.slot == slot && d.func == func) {
                const bool hwmon_bridge = (sqe.op_flags == 4 && d.cls == abi::kPciClassBridge && d.sub == 0x00u &&
                                           (t->caps & abi::kCapHwmon) != 0);
                if (d.owner_pid != 0 && d.owner_pid != t->pid && (t->caps & abi::kCapSuper) == 0 && !hwmon_bridge) {
                    return abi::kErrPerm;
                }
                const bool allowed =
                    ((t->caps & abi::kCapSuper) != 0) ||
                    (d.owner_pid != 0 && d.owner_pid == t->pid) ||
                    (d.cls == abi::kPciClassStorage && (t->caps & kCapBlk) != 0) ||
                    (d.cls == abi::kPciClassNetwork && (t->caps & kCapNet) != 0) ||
                    (d.cls == abi::kPciClassDisplay && (t->caps & kCapConsole) != 0) ||
                    (d.cls == abi::kPciClassMultimedia && (t->caps & kCapConsole) != 0) ||
                    (d.cls == 0x0Cu && d.sub == 0x03u && (t->caps & (kCapConsole | kCapBlk | kCapNet)) != 0) ||
                    (d.vendor == abi::kPciVendVirtio && d.device == abi::kPciDevVirtioInpModern &&
                     (t->caps & kCapConsole) != 0) ||
                    (d.vendor == abi::kPciVendVirtio && (d.device == 0x1009u || d.device == 0x1049u) &&
                     (t->caps & kCapBlk) != 0) ||
                    hwmon_bridge;
                if (!allowed) {
                    return abi::kErrPerm;
                }
                if (sqe.op_flags == abi::kDevMapPciDmaOn) return pci_start_dma(g_pci_devs[i]);
                if (sqe.op_flags == 4) {
                    if (sqe.len < sizeof(uint32_t) || !g_hal->pci_read32) return abi::kErrInval;
                    const uint16_t reg = static_cast<uint16_t>(sqe.aux[1] & 0xFFCu);
                    const uint32_t val = g_hal->pci_read32(d.bus, d.slot, d.func, reg);
                    if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &val, sizeof(val))) {
                        return abi::kErrPerm;
                    }
                    return abi::kErrOk;
                }
                if (sqe.op_flags == abi::kDevMapEhciHandoff) {
                    if (d.cls != abi::kPciClassSerial || d.sub != 0x03u || d.prog_if != 0x20u) {
                        return abi::kErrInval;
                    }
                    if (!g_hal->pci_read32 || !g_hal->pci_write32) return abi::kErrOk;
                    uint8_t eecp = static_cast<uint8_t>(sqe.aux[1] & 0xFCu);
                    for (uint32_t step = 0; step < 16u && eecp >= 0x40u && eecp <= 0xF8u; ++step) {
                        const uint32_t legsup = g_hal->pci_read32(d.bus, d.slot, d.func, eecp);
                        if (legsup == 0xFFFFFFFFu) break;
                        const uint8_t cap_id = static_cast<uint8_t>(legsup & 0xFFu);
                        if (cap_id == 0x01u) {
                            if ((legsup & (1u << 16)) != 0u) {
                                g_hal->pci_write32(d.bus, d.slot, d.func, eecp, legsup | (1u << 24));
                                const uint64_t wait_ticks = (g_boot && g_boot->timer_freq_hz != 0)
                                    ? (g_boot->timer_freq_hz >> 1) : 0u;
                                const uint64_t t0 = (g_hal->timer_now && wait_ticks != 0)
                                    ? g_hal->timer_now() : 0u;
                                for (uint32_t spin = 0; spin < 500000u; ++spin) {
                                    if ((g_hal->pci_read32(d.bus, d.slot, d.func, eecp) & (1u << 16)) == 0u) {
                                        break;
                                    }
                                    if (wait_ticks != 0 && (g_hal->timer_now() - t0) >= wait_ticks) {
                                        break;
                                    }
                                }
                                const uint32_t post = g_hal->pci_read32(d.bus, d.slot, d.func, eecp);
                                if ((post & (1u << 16)) != 0u) {
                                    g_hal->pci_write32(d.bus, d.slot, d.func, eecp,
                                                       (post & ~(1u << 16)) | (1u << 24));
                                }
                            }
                            // Disable all EHCI legacy SMI enables and clear pending W1C SMI status bits.
                            g_hal->pci_write32(d.bus, d.slot, d.func,
                                               static_cast<uint8_t>(eecp + 4u), 0xE0000000u);
                            break;
                        }
                        const uint8_t next = static_cast<uint8_t>((legsup >> 8) & 0xFCu);
                        if (next == 0u || next == eecp) break;
                        eecp = next;
                    }
                    return abi::kErrOk;
                }
                if (sqe.len < sizeof(abi::PciDevInfo)) {
                    return abi::kErrInval;
                }
                if (!pci_responds(d)) return abi::kErrNoEnt;
                abi::PciDevInfo info{};
                info.vendor     = d.vendor;
                info.device     = d.device;
                info.bus        = d.bus;
                info.slot       = d.slot;
                info.func       = d.func;
                info.irq        = d.irq;
                info.cls        = d.cls;
                info.sub        = d.sub;
                info.prog_if    = d.prog_if;
                info.present    = 1;
                info.rev        = d.rev;
                info.owner_pid  = d.owner_pid;
                info.virtio     = d.virtio;
                const bool is_pata = (d.cls == abi::kPciClassStorage && d.sub == 0x01u);
                const bool is_uhci = (d.cls == abi::kPciClassSerial && d.sub == 0x03u && d.prog_if == 0x00u);
                if (g_hal->pci_read32 && g_hal->pci_write32) {
                    // Walk PCI capabilities: wake from D1/D2/D3hot to D0 (0x01) and
                    // clear PCIe Enable No Snoop (0x10, DEVCTL bit 11) so DMA is cache-coherent.
                    const uint32_t sts = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) >> 16;
                    if ((sts & 0x10u) != 0u) {
                        uint8_t cp = static_cast<uint8_t>(g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCapPtr) & 0xFCu);
                        for (uint32_t step = 0; step < 32u && cp >= 0x40u; ++step) {
                            const uint32_t cap = g_hal->pci_read32(d.bus, d.slot, d.func, cp);
                            if (cap == 0xFFFFFFFFu) break;
                            const uint8_t cid = static_cast<uint8_t>(cap & 0xFFu);
                            if (cid == 0x01u) {
                                const uint32_t pmcsr = g_hal->pci_read32(d.bus, d.slot, d.func, static_cast<uint8_t>(cp + 4u));
                                if ((pmcsr & 0x03u) != 0u) {
                                    const bool d3_reset = (pmcsr & 0x03u) == 0x03u && (pmcsr & (1u << 3)) == 0u;
                                    g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(cp + 4u),
                                                       (pmcsr & ~0x03u) | 0x8000u);
                                    if (d3_reset) {
                                        // PCI PM 1.2 §5.4.1: D3hot -> D0 with No_Soft_Reset=0 requires 10 ms recovery.
                                        const uint64_t wait_ticks = (g_boot && g_boot->timer_freq_hz != 0)
                                            ? (g_boot->timer_freq_hz / 100u) : 0u;
                                        const uint64_t t0 = (g_hal->timer_now && wait_ticks != 0) ? g_hal->timer_now() : 0u;
                                        for (uint32_t spin = 0; spin < 500000u; ++spin) {
                                            if (wait_ticks != 0 && (g_hal->timer_now() - t0) >= wait_ticks) break;
                                        }
                                    }
                                }
                            } else if (cid == 0x10u) {
                                const uint32_t devctl = g_hal->pci_read32(d.bus, d.slot, d.func, static_cast<uint8_t>(cp + 8u));
                                if ((devctl & (1u << 11)) != 0u) {
                                    g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(cp + 8u),
                                                       (devctl & 0xFFFFu) & ~(1u << 11));
                                }
                            }
                            const uint8_t next = static_cast<uint8_t>((cap >> 8) & 0xFCu);
                            if (next == 0u || next == cp) break;
                            cp = next;
                        }
                    }
                    // Restore any BAR cleared by a D3hot->D0 soft reset or firmware power transition.
                    for (uint32_t bn = 0; bn < abi::kPciNumBars; ++bn) {
                        if (d.bars[bn].size == 0 || d.bars[bn].addr == 0) continue;
                        const bool is_io = (d.bars[bn].flags & abi::kPciBarIo) != 0u;
                        const bool is_64 = !is_io && (d.bars[bn].flags & abi::kPciBarMem64) != 0u && bn + 1u < abi::kPciNumBars;
                        const uint8_t reg = static_cast<uint8_t>(abi::kPciRegBar0 + bn * 4u);
                        const uint32_t cur_lo = g_hal->pci_read32(d.bus, d.slot, d.func, reg);
                        const uint64_t cur_addr = is_io ? (cur_lo & ~0x3u)
                                                        : (static_cast<uint64_t>(cur_lo & ~0xFu) |
                                                           (is_64 ? (static_cast<uint64_t>(g_hal->pci_read32(d.bus, d.slot, d.func, static_cast<uint8_t>(reg + 4u))) << 32) : 0ULL));
                        if (cur_addr == 0u) {
                            g_hal->pci_write32(d.bus, d.slot, d.func, reg, static_cast<uint32_t>(d.bars[bn].addr));
                            if (is_64) {
                                g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(reg + 4u),
                                                   static_cast<uint32_t>(d.bars[bn].addr >> 32));
                            }
                            kern::String msg;
                            msg.fmt("[kern] pci %02x:%02x.%u restored bar%u=0x%llx\n", d.bus, d.slot, d.func, bn,
                                    static_cast<unsigned long long>(d.bars[bn].addr));
                            kwrite(msg.c_str());
                        }
                        if (is_64) ++bn;
                    }
                    const uint32_t cs = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand);
                    const uint32_t next = pci_command_for_driver(d, cs & 0xFFFFu) | (is_pata ? abi::kPciCmdIoSpace : 0u);
                    const uint32_t next_cs = d.msi_enabled ? next | (1u << 10) : next & ~(1u << 10);
                    if (next_cs != (cs & 0xFFFFu)) {
                        g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, next_cs);
                    }
                    g_pci_devs[i].cmd = static_cast<uint16_t>(next_cs);
                    if (d.dma_pid == 0) g_pci_devs[i].dma_pid = t->pid;
                    if (is_uhci) {
                        // Disable UHCI legacy keyboard/mouse SMI emulation and enable PCI PIRQ (16-bit PCI reg 0xC0 = LEGSUP),
                        // preserving the upper 16 bits at 0xC2. Only write back R/WC status bits (0x8F00) that are currently set
                        // so chipsets like Intel SCH US15W (where bits 9:8 are writable control bits, not R/WC) are not corrupted.
                        const uint32_t leg = g_hal->pci_read32(d.bus, d.slot, d.func, 0xC0u);
                        g_hal->pci_write32(d.bus, d.slot, d.func, 0xC0u, (leg & 0xFFFF0000u) | (leg & 0x8F00u) | 0x2000u);
                    }
                }
                // SMBus hosts (PIIX4 PM function, AMD FCH) and CardBus bridges decode I/O ports outside standard BARs.
                const bool owned_smbus = d.owner_pid != 0 && d.owner_pid == t->pid &&
                    ((d.cls == abi::kPciClassSerial && d.sub == 0x05u) || (d.cls == abi::kPciClassBridge && d.sub == 0x80u));
                const bool owned_cardbus = d.owner_pid != 0 && d.owner_pid == t->pid &&
                    d.cls == abi::kPciClassBridge && d.sub == abi::kPciSubCardBus;
                if ((pci_decode_bits(d) & abi::kPciCmdIoSpace) != 0u || is_pata || d.cls == abi::kPciClassDisplay || owned_smbus || owned_cardbus) {
                    g_hal->task_grant_io(&t->ctx);
                }
                // Register BARs first so large prefetchable apertures cannot starve them of device VA.
                const uint32_t wc_req = static_cast<uint32_t>(sqe.aux[1]);
                for (uint32_t pass = 0; pass < 2; ++pass) {
                    for (uint32_t n = 0; n < abi::kPciNumBars; ++n) {
                        const bool pref = (d.bars[n].flags & abi::kPciBarPrefetch) != 0u;
                        if (pref != (pass == 1)) continue;
                        pci_map_bar(t, d, n, (wc_req & (1u << n)) != 0u, info.bar[n]);
                    }
                }
                info.fb_boot_off = ~0ull;
                for (uint32_t n = 0; n < abi::kPciNumBars && g_boot->fb_phys != 0; ++n) {
                    const kern::pci::Bar& b = d.bars[n];
                    if ((b.flags & abi::kPciBarIo) || b.size == 0 || g_boot->fb_phys < b.addr || g_boot->fb_phys - b.addr >= b.size) continue;
                    info.fb_boot_bar    = static_cast<uint8_t>(n);
                    info.fb_boot_off    = g_boot->fb_phys - b.addr;
                    info.fb_boot_width  = g_boot->fb_width;
                    info.fb_boot_height = g_boot->fb_height;
                    info.fb_boot_pitch  = g_boot->fb_pitch;
                    info.fb_boot_bpp    = g_boot->fb_bpp ? g_boot->fb_bpp : 32u;
                    break;
                }
                if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &info, sizeof(info))) {
                    return abi::kErrPerm;
                }
                return abi::kErrOk;
            }
        }
        return abi::kErrNoEnt;
    }
    if (sqe.op_flags == 1 || sqe.op_flags == 2) {
        const bool is_net = (sqe.op_flags == 2);
        const uint32_t req_cap = is_net ? kCapNet : kCapBlk;
        if ((t->caps & req_cap) == 0) {
            return abi::kErrPerm;
        }
        if (sqe.len < sizeof(abi::BlkDevInfo)) {
            return abi::kErrInval;
        }
        const hal::PhysAddr dev_phys = is_net ? g_boot->net_mmio_phys : g_boot->blk_mmio_phys;
        const uint32_t dev_io = is_net ? g_boot->net_io_port : g_boot->blk_io_port;
        const uint32_t dev_irq = is_net ? g_boot->net_irq : g_boot->blk_irq;
        abi::BlkDevInfo info{0, 0, 0, dev_irq, 0};
        if (dev_phys != 0) {
            const hal::PhysAddr page_pa = dev_phys & ~static_cast<hal::PhysAddr>(g_boot->page_size - 1u);
            const uint64_t sub_off = dev_phys - page_pa;
            const hal::VirtAddr mmio_va = g_boot->user_vbase + (is_net ? 0x108000 : 0x104000);
            const int32_t rc = dev_map_mmio_range(t, mmio_va, page_pa, 1u);
            if (rc != abi::kErrOk) {
                return rc;
            }
            info.present = 1;
            info.mmio_va = static_cast<uint64_t>(mmio_va) + sub_off;
        } else if (dev_io != 0) {
            g_hal->task_grant_io(&t->ctx);
            info.present = 1;
            info.io_port = dev_io;
        }
        const uint64_t io_bar = dev_io ? dev_io : (g_boot->pci_io_phys && dev_phys > g_boot->pci_io_phys) ? dev_phys - g_boot->pci_io_phys : 0;
        for (size_t i = 0; io_bar && i < g_pci_devs.size(); ++i) {
            PciDevice& d = g_pci_devs[i];
            if (!(d.bars[0].flags & abi::kPciBarIo) || d.bars[0].addr != io_bar) continue;
            info.pci_bdf = abi::pci_encode_bdf(d.bus, d.slot, d.func) + 1u;
            if (d.dma_pid == 0) d.dma_pid = t->pid;
        }
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &info, sizeof(info))) {
            return abi::kErrPerm;
        }
        return abi::kErrOk;
    }

    if (sqe.op_flags == abi::kDevMapPciIntx) {
        // Drivers of devices whose MSI is unreliable fall back to the routed INTx line.
        if (!g_hal->pci_read32 || !g_hal->pci_write32) return abi::kErrNotImpl;
        const uint32_t bdf = static_cast<uint32_t>(sqe.aux[0]);
        for (size_t i = 0; i < g_pci_devs.size(); ++i) {
            PciDevice& d = g_pci_devs[i];
            if (d.bus != ((bdf >> 8) & 0xFFu) || d.slot != ((bdf >> 3) & 0x1Fu) || d.func != (bdf & 0x7u)) continue;
            const bool allowed = ((t->caps & abi::kCapSuper) != 0) ||
                                 (d.owner_pid != 0 && d.owner_pid == t->pid) ||
                                 (d.cls == abi::kPciClassStorage && (t->caps & kCapBlk) != 0) ||
                                 (d.cls == abi::kPciClassNetwork && (t->caps & kCapNet) != 0);
            if (!allowed) return abi::kErrPerm;
            if (d.intx_irq == 0) return abi::kErrNoEnt;
            if (d.msi_enabled) {
                if (d.msi_cap >= 0x40u && d.msi_cap <= 0xF0u) {
                    const uint32_t w0 = g_hal->pci_read32(d.bus, d.slot, d.func, d.msi_cap);
                    g_hal->pci_write32(d.bus, d.slot, d.func, d.msi_cap, w0 & ~(1u << 16));
                }
                if (d.msix_cap >= 0x40u && d.msix_cap <= 0xF0u) {
                    const uint32_t w0 = g_hal->pci_read32(d.bus, d.slot, d.func, d.msix_cap);
                    g_hal->pci_write32(d.bus, d.slot, d.func, d.msix_cap, w0 & ~(1u << 31));
                }
                if (d.irq < g_irq_lines.size()) g_irq_lines[d.irq].msi = kMsiNone, g_irq_lines[d.irq].msi_masked = false;
                g_hal->msi_free(d.irq);
                d.msi_enabled = 0;
            }
            const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand);
            const uint32_t new_cmd = (cmd & 0xFFFFu) & ~(1u << 10); // INTx Disable off
            g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, new_cmd);
            d.cmd = static_cast<uint16_t>(new_cmd);
            d.irq = d.intx_irq;
            return static_cast<int32_t>(d.irq);
        }
        return abi::kErrNoEnt;
    }

    if (sqe.op_flags == abi::kDevMapPciRoutes) {
        return (t->caps & abi::kCapSuper) != 0 ? set_pci_routes(sqe) : abi::kErrPerm;
    }

    if (sqe.op_flags == abi::kDevMapCpuRegWrite) {
        uint64_t v = 0;
        if ((t->caps & abi::kCapSuper) == 0) return abi::kErrPerm;
        if (sqe.len != sizeof(v) || !copy_from_user(&v, static_cast<hal::VirtAddr>(sqe.addr), sizeof(v))) return abi::kErrInval;
        return cpu_reg_on(static_cast<hal::CpuId>(sqe.aux[0]), static_cast<uint32_t>(sqe.aux[1]), &v, true);
    }
    if (sqe.op_flags == abi::kDevMapPhys) {
        const uint64_t page = g_boot->page_size, pa = sqe.aux[0] & ~(page - 1u);
        const uint64_t end = (sqe.aux[0] + sqe.aux[1] + page - 1u) & ~(page - 1u);
        if ((t->caps & abi::kCapSuper) == 0) return abi::kErrPerm;
        if (sqe.len != sizeof(uint64_t) || sqe.aux[1] == 0 || end <= pa || end - 1u > ~static_cast<hal::PhysAddr>(0)) return abi::kErrInval;
        for (uint32_t i = 0; i < g_boot->mem_region_count; ++i) {
            const hal::MemRegion& r = g_boot->mem_regions[i];
            if (r.kind == hal::kMemUsable && pa < r.base + r.size && r.base < end) return abi::kErrPerm;
        }
        hal::VirtAddr va = 0;
        const int32_t rc = dev_map_alloc(t, static_cast<hal::PhysAddr>(pa), end - pa, hal::kMapDevice, &va);
        if (rc != abi::kErrOk) return rc;
        const uint64_t out = static_cast<uint64_t>(va) + (sqe.aux[0] - pa);
        return copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &out, sizeof(out)) ? abi::kErrOk : abi::kErrPerm;
    }
    if (sqe.op_flags == 5) {
        if ((t->caps & (kCapConsole | kCapBlk | kCapNet | abi::kCapSuper)) == 0) {
            return abi::kErrPerm;
        }
        g_hal->task_grant_io(&t->ctx);
        return abi::kErrOk;
    }
    if (sqe.op_flags == 6) {
        // Boot/firmware-initialized framebuffer passthrough (e.g., UEFI GOP).
        if ((t->caps & kCapConsole) == 0) {
            return abi::kErrPerm;
        }
        // Return only complete fields understood by the requesting driver.
        constexpr size_t prefix = offsetof(abi::FbBootInfo, fb_dma);
        constexpr size_t with_dma = offsetof(abi::FbBootInfo, scanout_dma);
        if (sqe.len < prefix) return abi::kErrInval;
        abi::FbBootInfo info{};
        if (g_boot->fb_phys != 0 && g_boot->fb_width > 0 && g_boot->fb_height > 0 &&
            g_boot->fb_pitch >= g_boot->fb_width * 4u) {
            const uint64_t page_sz = g_boot->page_size;
            const hal::PhysAddr fb_pa = g_boot->fb_phys & ~(page_sz - 1u);
            const uint64_t sub = g_boot->fb_phys - fb_pa;
            uint64_t bytes = (sub + static_cast<uint64_t>(g_boot->fb_pitch) * g_boot->fb_height + page_sz - 1u) & ~(page_sz - 1u);
            hal::VirtAddr fb_va = 0;
            int32_t fb_rc = dev_map_alloc(t, fb_pa, bytes, hal::kMapDevice | hal::kMapWriteCombine, &fb_va);
            while (fb_rc != abi::kErrOk && bytes > page_sz) {
                bytes = (bytes >> 1) & ~(page_sz - 1u);
                fb_rc = dev_map_alloc(t, fb_pa, bytes, hal::kMapDevice | hal::kMapWriteCombine, &fb_va);
            }
            if (fb_rc != abi::kErrOk || bytes <= sub) {
                return abi::kErrNoMem;
            }
            const uint64_t avail = bytes - sub;
            const uint32_t mapped = avail > 0xFFFFFFFFu ? 0xFFFFFFFFu : static_cast<uint32_t>(avail);
            uint32_t eff_h = g_boot->fb_height;
            if (static_cast<uint64_t>(g_boot->fb_pitch) * eff_h > mapped) {
                eff_h = mapped / g_boot->fb_pitch;
            }
            info.fb_va = static_cast<uint64_t>(fb_va) + sub;
            info.width = g_boot->fb_width;
            info.height = eff_h;
            info.pitch = g_boot->fb_pitch;
            info.bpp = g_boot->fb_bpp ? g_boot->fb_bpp : 32u;
            info.mapped_bytes = mapped;
            info.present = 1;
            if (eff_h == g_boot->fb_height) info.fb_dma = g_boot->fb_dma;
            // The scanout allocator uses offsets from fb_va. The spare
            // frames are physically separate and optional. If the next
            // range is occupied, leave the boot framebuffer alone.
            const uint64_t span = g_boot->fb_spare_bytes;
            if (info.fb_dma && !sub && g_boot->fb_spares && sqe.len >= sizeof(info) && mapped == bytes &&
                span >= bytes && !(span & (page_sz - 1u))) {
                hal::VirtAddr spare_va = 0;
                if (dev_map_alloc(t, g_boot->fb_spares, span * 2, hal::kMapDevice | hal::kMapWriteCombine,
                                  &spare_va, fb_va + bytes) == abi::kErrOk) {
                    info.scanout_dma = g_boot->fb_spares;
                    info.scanout_span = span;
                    info.scanout_count = 2;
                }
            }
        }
        const size_t len = sqe.len >= sizeof(info) ? sizeof(info) : sqe.len >= with_dma ? with_dma : prefix;
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &info, len)) {
            return abi::kErrPerm;
        }
        if (info.present && g_hal->console_release_screen) {
            kern::SpinLockGuard guard(g_klog_lock);
            g_hal->console_release_screen();
        }
        return abi::kErrOk;
    }

    if ((t->caps & kCapConsole) == 0) {
        return abi::kErrPerm;
    }
    if (sqe.len < sizeof(abi::ConsoleDevInfo)) {
        return abi::kErrInval;
    }

    abi::ConsoleDevInfo info{
        .kind = g_boot->console_kind,
        .io_port = g_boot->console_io_port,
        .mmio_va = 0,
        .irq = g_boot->console_irq,
        .flags = g_boot->console_flags,
    };

    if (g_boot->console_phys != 0) {
        const hal::VirtAddr mmio_va = g_boot->user_vbase + 0x100000; // +1 MiB in server aspace
        const hal::PhysAddr console_pa = g_boot->console_phys & ~static_cast<hal::PhysAddr>(g_boot->page_size - 1u);
        const int32_t rc = dev_map_mmio_range(t, mmio_va, console_pa, 1u);
        if (rc != abi::kErrOk) {
            return rc;
        }
        info.mmio_va = static_cast<uint64_t>(mmio_va) +
                       (static_cast<uint64_t>(g_boot->console_phys) & (static_cast<uint64_t>(g_boot->page_size) - 1ULL));
    }
    if (g_boot->console_io_port != 0) {
        g_hal->task_grant_io(&t->ctx);
    }

    if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &info, sizeof(info))) {
        return abi::kErrPerm;
    }
    return abi::kErrOk;
}

bool task_owns_pci_dev(uint32_t tid, uint32_t match_irq = 0) {
    if (tid == 0) return false;
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        if (g_pci_devs[i].owner_pid == tid &&
            (match_irq == 0 || g_pci_devs[i].irq == match_irq)) {
            return true;
        }
    }
    return false;
}

// If [va, va + bytes) intersects a VMA, SHM mapping, device mapping, or any other mapped page of
// m's address space, sets *next to a VA above va where the conflict ends and returns true.
bool va_range_conflict(const Task& m, hal::VirtAddr va, hal::VirtAddr bytes, hal::VirtAddr* next) {
    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr end = va + bytes;
    if (const Vma* v = m.vm.first_overlap(va, end, page_sz)) {
        *next = kern::VmMap::extent_end(*v, page_sz);
        return true;
    }
    if (const kern::ShmRef* r = m.vm.shm_overlap(va, end, page_sz)) {
        *next = kern::VmMap::shm_extent_end(*r, page_sz);
        return true;
    }
    if (dev_va_overlaps(m.aspace, va, bytes, next)) return true;
    // ELF segments, rings, DMA buffers and fixed MMIO are only visible in the page tables (or the owned list).
    if (g_hal && g_hal->aspace_query_page && m.aspace != hal::kInvalidAspace) {
        for (hal::VirtAddr p = va; p < end; p += page_sz) {
            hal::PhysAddr pa = 0;
            uint32_t fl = 0;
            if (g_hal->aspace_query_page(m.aspace, p, &pa, &fl)) {
                *next = p + page_sz;
                return true;
            }
        }
    } else {
        for (size_t i = 0; i < m.owned.size(); ++i) {
            const hal::VirtAddr ova = m.owned[i].va;
            if (ova != 0 && ova >= va && ova < end) {
                *next = ova + page_sz;
                return true;
            }
        }
    }
    return false;
}

// Check whether any page in [start_va, start_va + num_pages * page_sz) is already in use in t's address space.
bool task_va_range_busy(const Task* t, hal::VirtAddr start_va, size_t num_pages) {
    if (!t || num_pages == 0) return false;
    const uint32_t page_sz = g_boot->page_size;
    // Shift rather than multiply: a checked multiply needs __multi3 on sparc64.
    const uint32_t shift = static_cast<uint32_t>(__builtin_ctz(page_sz));
    const hal::VirtAddr pages = static_cast<hal::VirtAddr>(num_pages);
    if ((pages >> (sizeof(hal::VirtAddr) * 8u - shift)) != 0) return true;
    const hal::VirtAddr bytes = pages << shift;
    if (start_va + bytes < start_va) return true;
    hal::VirtAddr next = 0;
    return va_range_conflict(process_of(t), start_va, bytes, &next);
}

// Contiguous pages that end at or below `limit` (0 = anywhere), for devices with short DMA addresses.
hal::PhysAddr dma_alloc_pages(size_t num_pages, uint64_t limit, kern::PageUse use) {
    if (g_boot->dma_limit) {
        if (!limit || limit > g_boot->dma_limit) limit = g_boot->dma_limit;
        return g_pmm.alloc_contiguous_below(num_pages, static_cast<hal::PhysAddr>(limit), 0, use);
    }
    const hal::PhysAddr pa = g_pmm.alloc_contiguous(num_pages, use);
    if (pa == 0 || limit == 0 || static_cast<uint64_t>(pa) + num_pages * g_boot->page_size <= limit) return pa;
    g_pmm.free_contiguous(pa, num_pages);
    return g_pmm.alloc_contiguous_below(num_pages, static_cast<hal::PhysAddr>(limit), 0, use);
}

// A page that ends at or below `limit` (0 = anywhere). `from` is 0 for the first page of an object.
hal::PhysAddr dma_alloc_page(uint64_t limit, size_t& from, kern::PageUse use) {
    if (!limit) return g_pmm.alloc_page(use);
    if (g_boot->dma_limit) {
        if (limit > g_boot->dma_limit) limit = g_boot->dma_limit;
        return g_pmm.alloc_page_below(static_cast<hal::PhysAddr>(limit), from, use);
    }
    if (from == 0) {
        const hal::PhysAddr pa = g_pmm.alloc_page(use);
        if (pa == 0 || limit == 0 || static_cast<uint64_t>(pa) + g_boot->page_size <= limit) return pa;
        g_pmm.free_page(pa);
    }
    return g_pmm.alloc_page_below(static_cast<hal::PhysAddr>(limit), from, use);
}

// Physical addresses of shared memory for direct DMA: of one byte (kDmaShm) or of each page in a range (kDmaShmPages).
int32_t dma_pin_shm(Task* t, const abi::Sqe& sqe) {
    const uint32_t page_sz = g_boot->page_size, page_shift = static_cast<uint32_t>(__builtin_ctz(page_sz));
    const uint32_t shm_id = sqe.handle, page_off = static_cast<uint32_t>(sqe.offset & (page_sz - 1u));
    const bool range = sqe.op_flags == abi::kDmaShmPages;
    {
        kern::SpinLockGuard sg(g_shm_lock);
        const ShmObject* o = shm_obj_locked(shm_id);
        if (!o) return abi::kErrInval;
        if (!shm_can_access_locked(process_idx(), shm_id)) return abi::kErrPerm;
        const uint64_t size = static_cast<uint64_t>(o->npages) << page_shift;
        if (sqe.len == 0 || sqe.offset >= size || sqe.len > size - sqe.offset) return abi::kErrInval;
        if (range ? ((page_off | sqe.len) & (page_sz - 1u)) != 0 : sqe.len > page_sz - page_off) return abi::kErrInval;
        if (g_boot->dma_limit) {
            const size_t first = static_cast<size_t>(sqe.offset >> page_shift);
            const size_t count = range ? sqe.len >> page_shift : 1u;
            for (size_t i = 0; i < count; ++i) {
                if (o->page(first + i) >= g_boot->dma_limit) return abi::kErrInval;
            }
        }
    }
    // The pin reference keeps the pages alive for the device until kShmUnmap or exit, also when not all addresses get out.
    kern::ShmRef* r = process_of(t).vm.shm_add(shm_id);
    if (!r) return abi::kErrNoMem;
    if (!r->owned) {
        kern::SpinLockGuard sg(g_shm_lock);
        ShmObject* o = shm_obj_locked(shm_id);
        if (!o) {
            process_of(t).vm.shm_drop_if_unused(shm_id);
            return abi::kErrInval;
        }
        r->owned = 1;
        ++o->refs;
    }
    r->dma = 1;
    const size_t first = static_cast<size_t>(sqe.offset >> page_shift), count = range ? sqe.len >> page_shift : 1u;
    uint64_t pa[32];
    for (size_t at = 0, n; at < count; at += n) {
        n = count - at < 32u ? count - at : 32u;
        {
            kern::SpinLockGuard sg(g_shm_lock);
            const ShmObject* o = shm_obj_locked(shm_id);
            if (!o || first + at + n > o->npages) return abi::kErrInval;
            for (size_t i = 0; i < n; ++i) pa[i] = static_cast<uint64_t>(o->page(first + at + i)) + page_off;
        }
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]) + at * sizeof(*pa), pa, n * sizeof(*pa))) return abi::kErrPerm;
    }
    return abi::kErrOk;
}

// Whether a request of t may have this many pages. Pmm's margin is for first touches, and for processes below 1 MiB:
// with little memory a shell still has to start the program that ends the one using it.
bool may_take(const Task* t, size_t pages) {
    if (g_pmm.can_spare(pages)) return true;
    constexpr size_t kSmall = (1u << 20) / kern::Pmm::kPageSize;
    const Task& p = process_of(t);
    size_t n = p.owned.size();
    if (pages > kSmall || n > kSmall - pages) return false;
    for (const Vma& v : p.vm.vmas)
        if ((v.flags & kPageFlagLazy) == 0) n += static_cast<size_t>(v.end - v.start) / kern::Pmm::kPageSize;
    kern::SpinLockGuard sg(g_shm_lock);
    for (size_t i = 0; i < g_shm.size(); ++i)
        if (g_shm[i].pa0 != 0 && g_shm[i].owner == t->pid) n += g_shm[i].npages;
    return n <= kSmall - pages;
}

int32_t handle_dma_alloc(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & (kCapConsole | kCapBlk | kCapNet)) == 0 && !task_owns_pci_dev(t->pid)) {
        return abi::kErrPerm;
    }
    const uint32_t page_sz = g_boot->page_size;
    if (sqe.op_flags == abi::kDmaShm || sqe.op_flags == abi::kDmaShmPages) return dma_pin_shm(t, sqe);
    size_t num_pages = (sqe.len == 0) ? 1 : ((sqe.len + page_sz - 1) / page_sz);
    if (num_pages > abi::kDmaAllocMaxPages || (sqe.addr & (page_sz - 1u)) != 0) {
        return abi::kErrInval;
    }
    if (!may_take(t, num_pages)) return abi::kErrNoMem;
    hal::VirtAddr base_va = static_cast<hal::VirtAddr>(sqe.addr);
    if (base_va == 0) {
        const hal::VirtAddr lo = process_of(t).vm.mmap_base ? process_of(t).vm.mmap_base : default_mmap_base();
        if (sqe.aux[1] == 0) return abi::kErrInval;
        if (!find_free_va_range(t, lo, num_pages * page_sz, user_mmap_limit(), &base_va)) return abi::kErrNoMem;
        const uint64_t va_out = base_va;
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[1]), &va_out, sizeof(va_out))) return abi::kErrPerm;
    }
    const hal::VirtAddr uend = g_boot->user_vbase + g_boot->user_vsize;
    if (base_va < g_boot->user_vbase || base_va >= uend ||
        num_pages * static_cast<size_t>(page_sz) > static_cast<size_t>(uend - base_va)) {
        return abi::kErrInval;
    }
    if (task_va_range_busy(t, base_va, num_pages)) {
        return abi::kErrExists;
    }
    kern::PageArray& owned = process_of(t).owned;
    if (!owned.reserve(g_pmm, owned.size() + num_pages)) {
        return abi::kErrNoMem;
    }
    const hal::PhysAddr pa = (sqe.op_flags == abi::kDmaIsa)
        ? g_pmm.alloc_contiguous_below(num_pages, 0x01000000u, 0x10000u, kern::PageUse::kUser)
        : dma_alloc_pages(num_pages, sqe.aux[2], kern::PageUse::kUser);
    if (pa == 0) {
        return abi::kErrNoMem;
    }
    for (size_t i = 0; i < num_pages; ++i) {
        const hal::PhysAddr p = pa + static_cast<hal::PhysAddr>(i) * page_sz;
        const hal::VirtAddr v = base_va + static_cast<hal::VirtAddr>(i) * page_sz;
        g_hal->phys_zero(p, page_sz);
        if (!g_hal->aspace_map_page(t->aspace, v, p, hal::kMapRead | hal::kMapWrite)) {
            for (size_t j = 0; j < i; ++j) {
                g_hal->aspace_map_page(t->aspace, base_va + static_cast<hal::VirtAddr>(j) * page_sz, 0, 0);
            }
            for (size_t j = 0; j < num_pages; ++j) {
                g_pmm.free_page(pa + static_cast<hal::PhysAddr>(j) * page_sz);
            }
            return abi::kErrInval;
        }
    }
    for (size_t i = 0; i < num_pages; ++i) {
        owned.push(g_pmm,
                      pa + static_cast<hal::PhysAddr>(i) * page_sz,
                      base_va + static_cast<hal::VirtAddr>(i) * page_sz,
                      static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite), 1);
    }
    if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &pa, sizeof(pa))) {
        return abi::kErrPerm;
    }
    return abi::kErrOk;
}

void shm_free_if_unreferenced(size_t idx) {
    ShmObject dead{};
    {
        kern::SpinLockGuard sg(g_shm_lock);
        if (idx >= g_shm.size() || g_shm[idx].refs != 0 || g_shm[idx].pa0 == 0) return;
        dead = g_shm[idx];
        g_shm[idx] = ShmObject{};
        if (idx < g_shm_free_hint) g_shm_free_hint = idx;
    }
    for (size_t p = 0; p < dead.npages; ++p) g_pmm.free_page(dead.page(p));
    dead.more.release();
    dead.allowed.release();
}

// Creates a zeroed SHM object of npages with one reference; returns its id, or 0 when out of memory.
// All pages end at or below `limit` (0 = anywhere), with `dma` they are contiguous.
uint32_t shm_alloc(size_t npages, uint32_t owner, const SlotList& allow, bool dma = false, uint64_t limit = 0) {
    if (npages == 0 || npages > g_pmm.free_pages() || npages > 0xFFFFFFFFu) return 0;
    ShmObject obj{};
    obj.npages = static_cast<uint32_t>(npages);
    obj.refs = 1;
    obj.owner = owner;
    obj.allowed = allow;
    auto discard = [&]() {
        if (obj.pa0 != 0) g_pmm.free_page(obj.pa0);
        for (size_t p = 0; p < obj.more.size(); ++p) g_pmm.free_page(obj.more[p]);
        obj.more.release();
    };
    if (npages > 1 && !obj.more.reserve(npages - 1u)) return 0;
    const hal::PhysAddr base = dma ? dma_alloc_pages(npages, limit, kern::PageUse::kShm) : 0;
    if (dma && base == 0) {
        obj.more.release();
        return 0;
    }
    size_t from = 0;
    for (size_t p = 0; p < npages; ++p) {
        const hal::PhysAddr pa = dma ? base + static_cast<hal::PhysAddr>(p) * g_boot->page_size
                                     : dma_alloc_page(limit, from, kern::PageUse::kShm);
        if (pa == 0) {
            discard();
            return 0;
        }
        g_hal->phys_zero(pa, g_boot->page_size);
        if (p == 0) obj.pa0 = pa; else obj.more.push_back(pa);
    }
    size_t slot = 0;
    {
        kern::SpinLockGuard sg(g_shm_lock);
        slot = g_shm_free_hint;
        while (slot < g_shm.size() && g_shm[slot].pa0 != 0) ++slot;
        if (slot == g_shm.size() && !g_shm.push_back(obj)) {
            slot = ~static_cast<size_t>(0);
        } else {
            g_shm[slot] = obj;
            g_shm_free_hint = slot + 1u;
        }
    }
    if (slot == ~static_cast<size_t>(0) || slot >= 0xFFFFFFFFu) {
        discard();
        return 0;
    }
    return static_cast<uint32_t>(slot + 1u);
}

uint32_t alloc_path_shm(const ServiceEndpoint& svc, const char* p1, size_t len1,
                        const char* p2, size_t len2) {
    const uint32_t page_sz = g_boot->page_size;
    const size_t total = len1 + 1u + (p2 ? (len2 + 1u) : 0u);
    const size_t npages = (total + page_sz - 1u) / page_sz;
    SlotList allow;
    (void)allow.add(svc.remote_cpu != 0 ? kShmCore1 : svc.owner_task_idx);
    const uint32_t sid = shm_alloc(npages, 0, allow);
    if (sid == 0) return 0;
    shm_write_bytes(sid, 0, p1, len1);
    const char nul = '\0';
    shm_write_bytes(sid, len1, &nul, 1);
    if (p2) {
        shm_write_bytes(sid, len1 + 1u, p2, len2);
        shm_write_bytes(sid, len1 + 1u + len2, &nul, 1);
    }
    return sid;
}

// Drops n references of SHM object shm_id and frees it once unreferenced.
void shm_unref(uint32_t shm_id, uint32_t n) {
    {
        kern::SpinLockGuard sg(g_shm_lock);
        ShmObject* o = shm_obj_locked(shm_id);
        if (!o) return;
        o->refs = (o->refs >= n) ? o->refs - n : 0u;
    }
    shm_free_if_unreferenced(shm_id - 1u);
}

void shm_give_up(uint32_t shm_id, uint32_t pid) {
    kern::SpinLockGuard sg(g_shm_lock);
    if (ShmObject* o = shm_obj_locked(shm_id)) o->given_up |= o->owner == pid;
}

bool shm_given_up(uint32_t shm_id) {
    kern::SpinLockGuard sg(g_shm_lock);
    const ShmObject* o = shm_obj_locked(shm_id);
    return !o || o->given_up;
}

void release_pending_path_shm(Task* t) {
    if (!t || t->pending_path_shm == 0) return;
    const uint32_t sid = t->pending_path_shm;
    t->pending_path_shm = 0;
    shm_unref(sid, 1);
}

int32_t handle_shm_create(Task* t, const abi::Sqe& sqe) {
    const uint32_t page_sz = g_boot->page_size;
    const uint32_t page_shift = static_cast<uint32_t>(__builtin_ctz(page_sz));
    const uint64_t npages64 = (sqe.len > page_sz)
        ? ((static_cast<uint64_t>(sqe.len) + page_sz - 1ULL) >> page_shift)
        : 1ULL;
    const bool dma = (sqe.op_flags & abi::kShmDma) != 0, pages = (sqe.op_flags & abi::kShmDmaPages) != 0;
    if (dma && (pages || npages64 > abi::kDmaAllocMaxPages || sqe.aux[0] == 0)) return abi::kErrInval;
    if ((dma || pages) && (t->caps & (kCapConsole | kCapBlk | kCapNet)) == 0 && !task_owns_pci_dev(t->pid)) return abi::kErrPerm;
    if (npages64 > ~size_t{0} || !may_take(t, static_cast<size_t>(npages64))) return abi::kErrNoMem;
    SlotList allow;
    (void)allow.add(static_cast<uint32_t>(process_idx()));
    if (dma || pages || sqe.handle != 0u) {
        const Task* client = sqe.handle ? find_task_by_id(sqe.handle) : nullptr;
        if (client) (void)allow.add(client->slot);
    } else if (t->is_server) {
        for (size_t i = 0; i < g_services.size(); ++i) {
            if (g_services[i].active && g_services[i].remote_cpu == 0 &&
                g_services[i].owner_task_idx == process_idx() &&
                g_services[i].last_client_slot < kNoTask) {
                (void)allow.add(g_services[i].last_client_slot);
            }
        }
    }
    const uint32_t sid = shm_alloc(static_cast<size_t>(npages64), t->pid, allow, dma, dma || pages ? sqe.aux[2] : 0); // takes over the list
    if (sid == 0) {
        allow.release();
        return abi::kErrNoMem;
    }
    kern::ShmRef* r = process_of(t).vm.shm_add(sid);
    if (!r) {
        shm_unref(sid, 1);
        return abi::kErrNoMem;
    }
    r->owned = 1, r->dma = dma ? 1 : 0;
    const uint64_t pa = dma ? static_cast<uint64_t>(shm_page_pa(sid, 0)) : 0u;
    if (dma && !copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &pa, sizeof(pa))) {
        r->owned = 0;
        process_of(t).vm.shm_drop_if_unused(sid);
        shm_unref(sid, 1);
        return abi::kErrPerm;
    }
    return static_cast<int32_t>(sid);
}

void invalidate_pinned_rings(Task& leader, hal::VirtAddr start, hal::VirtAddr end) {
    auto drop = [&](Task& t) {
        if (t.pinned_ring_ptr == nullptr || t.pinned_ring_va + sizeof(abi::IoRing) <= start || t.pinned_ring_va >= end) return;
        t.pinned_ring_ptr = nullptr;
        t.pinned_ring_va = 0;
    };
    drop(leader);
    for_threads(leader, drop);
}

int32_t handle_shm_map(Task* t, const abi::Sqe& sqe) {
    const uint32_t sid = sqe.handle;
    size_t total_pages = 0;
    bool is_sealed = false;
    {
        kern::SpinLockGuard sg(g_shm_lock);
        const ShmObject* o = shm_obj_locked(sid);
        if (!o) {
            return abi::kErrInval;
        }
        if (!shm_can_access_locked(process_idx(), sid)) {
            return abi::kErrPerm;
        }
        total_pages = o->npages;
        is_sealed = o->sealed;
    }
    const uint32_t page_sz = g_boot->page_size;
    size_t map_pages = total_pages;
    if (sqe.len > 0) {
        if (sqe.len > total_pages * page_sz) {
            map_pages = total_pages;
        } else {
            const size_t req_pages = (sqe.len + page_sz - 1u) / page_sz;
            if (req_pages < map_pages) map_pages = req_pages;
        }
    }
    const bool guard = (sqe.op_flags & abi::kMapGuard) != 0;
    hal::VirtAddr va = static_cast<hal::VirtAddr>(sqe.addr);
    kern::VmMap& vm = process_of(t).vm;
    // Reports the VA like kMap: uint64_t at aux[0], so 64-bit VAs are never truncated; mapped bytes at aux[1].
    auto report_va = [&](hal::VirtAddr mapped, size_t pages) -> int32_t {
        const uint64_t va64 = static_cast<uint64_t>(mapped);
        const uint64_t bytes = static_cast<uint64_t>(pages) * page_sz;
        if (sqe.aux[0] != 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &va64, sizeof(va64))) {
            return abi::kErrPerm;
        }
        if (sqe.aux[1] != 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[1]), &bytes, sizeof(bytes))) {
            return abi::kErrPerm;
        }
        return abi::kErrOk;
    };
    if (const kern::ShmRef* cur = vm.shm(sid); cur && cur->va != 0) {
        if ((va == 0 || cur->va == va) && map_pages <= cur->pages) {
            return report_va(cur->va, cur->pages); // Idempotent re-map returns the existing VA
        }
        return abi::kErrInval; // One mapping per object and address space
    }
    const uint64_t map_bytes = static_cast<uint64_t>(map_pages) * page_sz;
    const uint64_t reserve_bytes = map_bytes + (guard ? page_sz : 0u);
    if (va == 0) {
        Task& m = process_of(t);
        const hal::VirtAddr lo = m.vm.mmap_base ? m.vm.mmap_base : default_mmap_base();
        if (reserve_bytes > g_boot->user_vsize ||
            !find_free_va_range(t, lo, static_cast<size_t>(reserve_bytes), user_mmap_limit(), &va)) {
            return abi::kErrNoMem;
        }
    } else {
        if ((va & (page_sz - 1u)) != 0 || va < g_boot->user_vbase ||
            reserve_bytes > g_boot->user_vsize || va > g_boot->user_vbase + g_boot->user_vsize - reserve_bytes) {
            return abi::kErrPerm;
        }
        if (task_va_range_busy(t, va, map_pages + (guard ? 1u : 0u))) {
            return abi::kErrExists;
        }
    }
    if (!vm.shm_add(sid)) {
        return abi::kErrNoMem;
    }
    const bool want_wc = !is_sealed && (sqe.op_flags & abi::kMapWc) != 0u &&
                         ((t->caps & (kCapConsole | kCapBlk | kCapNet)) != 0u || task_owns_pci_dev(t->pid));
    const uint32_t map_flags = is_sealed
        ? (hal::kMapRead | ((sqe.op_flags & abi::kProtExec) ? hal::kMapExec : 0u))
        : (hal::kMapRead | hal::kMapWrite | (want_wc ? (hal::kMapDevice | hal::kMapWriteCombine) : 0u));
    invalidate_pinned_rings(process_of(t), va, va + static_cast<hal::VirtAddr>(map_bytes));
    for (size_t p = 0; p < map_pages; ++p) {
        const hal::PhysAddr pa = shm_page_pa(sid, p);
        if (pa == 0 || !g_hal->aspace_map_page(t->aspace, va + p * page_sz, pa, map_flags)) {
            for (size_t j = 0; j < p; ++j) g_hal->aspace_map_page(t->aspace, va + j * page_sz, 0, 0);
            vm.shm_drop_if_unused(sid);
            return abi::kErrInval;
        }
    }
    kern::ShmRef* r = vm.shm(sid);
    r->va = va;
    r->pages = static_cast<uint32_t>(map_pages);
    r->guard = guard ? 1u : 0u;
    r->flags = is_sealed ? static_cast<uint8_t>(map_flags) : 0u;
    {
        kern::SpinLockGuard sg(g_shm_lock);
        if (ShmObject* o = shm_obj_locked(sid)) ++o->refs;
    }
    return report_va(va, map_pages);
}

int32_t handle_shm_unmap(Task* t, const abi::Sqe& sqe) {
    const uint32_t sid = sqe.handle;
    {
        kern::SpinLockGuard sg(g_shm_lock);
        if (sid == 0 || sid > g_shm.size()) return abi::kErrInval;
    }
    if ((sqe.op_flags & abi::kShmGivenUp) != 0 && !shm_given_up(sid)) return abi::kErrBusy;
    const uint32_t page_sz = g_boot->page_size;
    kern::VmMap& vm = process_of(t).vm;
    kern::ShmRef* r = vm.shm(sid);
    uint32_t ref_dec = 0;
    if (r && r->va != 0) {
        const hal::VirtAddr va = r->va;
        const size_t np = r->pages;
        if (t->aspace != hal::kInvalidAspace) {
            invalidate_pinned_rings(process_of(t), va, va + static_cast<hal::VirtAddr>(np * page_sz));
            for (size_t p = 0; p < np; ++p) {
                g_hal->aspace_map_page(t->aspace, va + p * page_sz, 0, 0);
            }
            tlb_shootdown_broadcast(t->aspace);
        }
        r->va = 0;
        r->pages = 0;
        r->guard = 0;
        ++ref_dec;
    }
    if (r && r->owned) {
        r->owned = 0;
        ++ref_dec;
        shm_give_up(sid, t->pid);
    }
    vm.shm_drop_if_unused(sid);
    if (ref_dec > 0) shm_unref(sid, ref_dec);
    else shm_free_if_unreferenced(sid - 1u);
    return abi::kErrOk;
}

int32_t handle_shm_cache(Task* t, const abi::Sqe& sqe) {
    if (sqe.len == 0 || sqe.len >= sizeof(ShmObject::cache_key) || sqe.addr == 0) {
        return abi::kErrInval;
    }
    char key[sizeof(ShmObject::cache_key)]{};
    if (!copy_from_user(key, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) {
        return abi::kErrPerm;
    }
    key[sqe.len] = '\0';
    const uint64_t tag = sqe.offset;
    auto key_eq = [&](const char* a) {
        for (size_t i = 0; i <= sqe.len; ++i) {
            if (a[i] != key[i]) return false;
        }
        return true;
    };
    if (sqe.op_flags == abi::kShmCacheLookup) {
        kern::SpinLockGuard sg(g_shm_lock);
        for (size_t i = 0; i < g_shm.size(); ++i) {
            const ShmObject& o = g_shm[i];
            if (o.npages > 0 && o.sealed && o.cache_tag == tag && key_eq(o.cache_key)) {
                return static_cast<int32_t>(i + 1u);
            }
        }
        return abi::kErrNoEnt;
    }
    if (sqe.op_flags == abi::kShmCachePublish) {
        const uint32_t sid = sqe.handle;
        kern::ShmRef* ref = process_of(t).vm.shm(sid);
        if (!ref || !ref->owned) {
            return abi::kErrInval;
        }
        const uint32_t page_sz = g_boot->page_size;
        uint32_t drop_refs = 1; // creator's owned ref
        if (ref->va != 0) {
            const hal::VirtAddr old_va = ref->va;
            const size_t np = ref->pages;
            invalidate_pinned_rings(process_of(t), old_va, old_va + static_cast<hal::VirtAddr>(np * page_sz));
            for (size_t p = 0; p < np; ++p) {
                g_hal->aspace_map_page(t->aspace, old_va + p * page_sz, 0, 0);
            }
            tlb_shootdown_broadcast(t->aspace);
            ref->va = 0;
            ref->pages = 0;
            ref->guard = 0;
            ref->flags = 0;
            ++drop_refs; // also drop the temporary writable mapping ref
        }
        uint32_t canonical = 0;
        {
            kern::SpinLockGuard sg(g_shm_lock);
            for (size_t i = 0; i < g_shm.size(); ++i) {
                const ShmObject& o = g_shm[i];
                if (o.npages > 0 && o.sealed && o.cache_tag == tag && key_eq(o.cache_key)) {
                    canonical = static_cast<uint32_t>(i + 1u);
                    break;
                }
            }
            if (canonical == 0) {
                ShmObject* o = shm_obj_locked(sid);
                if (!o || o->sealed) return abi::kErrInval;
                if (g_hal->icache_sync) {
                    for (size_t p = 0; p < o->npages; ++p) {
                        g_hal->icache_sync(o->page(p), page_sz);
                    }
                }
                o->sealed = true;
                o->given_up = true;
                o->cache_tag = tag;
                for (size_t i = 0; i <= sqe.len; ++i) o->cache_key[i] = key[i];
                ++o->refs; // permanent cache pin across processes
                canonical = sid;
            }
        }
        // Release creator's ownership (+ temporary writable mapping) references.
        ref->owned = 0;
        process_of(t).vm.shm_drop_if_unused(sid);
        shm_unref(sid, drop_refs);
        return static_cast<int32_t>(canonical);
    }
    return abi::kErrInval;
}

// Unmaps and unreferences every SHM object of a process (leader) address space.
// With `keep` the references to DMA memory move there.
void release_task_shm(Task& t, DmaKeep* keep = nullptr) {
    release_pending_path_shm(&t);
    if (t.is_thread) return;
    const uint32_t page_sz = g_boot->page_size;
    const hal::AspaceId aspace = t.aspace;
    bool unmapped_any = false;
    for (const kern::ShmRef& r : t.vm.shms) {
        if (r.va == 0 || aspace == hal::kInvalidAspace) continue;
        invalidate_pinned_rings(t, r.va, r.va + static_cast<hal::VirtAddr>(r.pages) * page_sz);
        for (size_t p = 0; p < r.pages; ++p) {
            g_hal->aspace_map_page(aspace, r.va + p * page_sz, 0, 0);
        }
        unmapped_any = true;
    }
    if (unmapped_any) tlb_shootdown_broadcast(aspace);
    for (const kern::ShmRef& r : t.vm.shms) {
        const uint32_t n = (r.va != 0 ? 1u : 0u) + (r.owned && !(keep && r.dma) ? 1u : 0u);
        if (r.owned) shm_give_up(r.id, t.pid);
        if (n > 0) shm_unref(r.id, n);
    }
    if (keep) {
        for (size_t i = t.vm.shms.size(); i-- > 0;)
            if (!t.vm.shms[i].dma) t.vm.shms.erase(i);
        keep->shms = t.vm.shms;
        t.vm.shms = {};
        return;
    }
    t.vm.shms.clear();
}

struct StrBlock;

bool spawn_elf_task(const hal::BootInfo& boot, uint32_t id, const char* mod_name,
                    uint32_t caps, bool is_server, hal::Word entry_arg = 0,
                    const Task* parent = nullptr, const StrBlock* args = nullptr);

Task* find_task_by_id(uint32_t tid) {
    for (uint32_t at = g_id_heads[tid & g_id_mask]; at != 0; at = g_tasks[at - 1u].id_next) {
        Task& t = g_tasks[at - 1u];
        if (t.id == tid && t.state != TaskState::kUnused) return &t;
    }
    return nullptr;
}

void close_task_fds(Task& t) {
    for (size_t i = 0; i < t.fds.size(); ++i) {
        close_entry(t, i);
        t.fds[i].kind = FdKind::kNone;
    }
    t.fds.release();
}

// Ends all threads but t, which runs on this CPU, and waits until no CPU runs them. The leader keeps its record.
// False when t itself was ended meanwhile.
bool stop_other_threads(Task& p, Task& t) {
    for_threads(p, [&](Task& th) {
        if (&th != &t) stop_thread(th);
    });
    if (&p != &t) {
        p.ending = true;
        forget_waits(p);
        p.set_state(TaskState::kTransition);
        interrupt_task(p);
    }
    const uint32_t left = t.is_thread ? 1u : 0u;
    for (uint32_t spin = 1; !t.ending && (p.threads != left || (&p != &t && p.running_on_cpu != -1)); ++spin) {
        kern_lock_release();
        service_pending_tlb_shootdown(current_cpu());
        kern::cpu_relax();
        kern_lock_acquire();
        if ((spin & 0x3FFu) != 0) continue;
        for_threads(p, interrupt_task);
        interrupt_task(p);
    }
    return !t.ending;
}

// Unmaps and frees the pages of all VMAs; the (empty) list keeps its storage.
void free_task_vmas(Task& t, hal::AspaceId aspace) {
    if (!g_hal || !g_hal->aspace_query_page || aspace == hal::kInvalidAspace) {
        t.vm.vmas.clear();
        return;
    }
    const uint32_t page_sz = g_boot->page_size;
    hal::PhysAddr defer_free[64];
    size_t defer_n = 0;
    auto flush_deferred = [&]() {
        if (defer_n == 0) return;
        tlb_shootdown_broadcast(aspace);
        for (size_t d = 0; d < defer_n; ++d) g_pmm.free_page(defer_free[d]);
        defer_n = 0;
    };
    for (const Vma& v : t.vm.vmas) {
        for (hal::VirtAddr va = v.start; va < v.end; va += page_sz) {
            hal::PhysAddr pa = 0;
            if (g_hal->aspace_query_page(aspace, va, &pa, nullptr) && pa != 0) {
                g_hal->aspace_map_page(aspace, va, 0, 0);
                if (defer_n == 64) flush_deferred();
                defer_free[defer_n++] = pa;
            }
        }
    }
    t.vm.vmas.clear();
    flush_deferred();
}

hal::VirtAddr default_mmap_base() {
    if (g_boot && g_boot->user_vsize >= 8u * 1024u * 1024u) {
        return g_boot->user_vbase + 0x400000u; // +4 MiB: cleanly above ELF + low SHM/MMIO
    }
    return g_boot ? (g_boot->user_vbase + 0x140000u) : 0;
}

// Keep the driver name exported in /dev/pci in sync with the owner.
// devmgr only considers unbound functions for automatic driver startup.
void release_pci_bindings(uint32_t pid) {
    if (pid == 0) return;
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        PciDevice& d = g_pci_devs[i];
        const bool bound = d.owner_pid == pid;
        if (!bound && d.dma_pid != pid) continue;
        if (bound || d.owner_pid == 0) pci_stop_dma(d);
        if (d.dma_pid == pid) d.dma_pid = 0;
        if (!bound) continue;
        d.owner_pid = 0;
        d.driver[0] = '\0';
    }
}

#if defined(__x86_64__) || defined(__aarch64__)
struct RebootImage {
    hal::PhysAddr pa;
    size_t pages;
    uint32_t entry;

    void release() {
        if (pa) g_pmm.free_contiguous(pa, pages);
        *this = {};
    }

    bool handoff(bool execute) const {
        const auto scratch = pa + (pages - 3u) * kern::Pmm::kPageSize;
        return g_hal->fast_reboot(entry, scratch, execute);
    }
};

RebootImage g_reboot_image{};

int32_t handle_fast_reboot(Task* t, const abi::Sqe& sqe) {
    if (!t || t->id != 0 || !(t->caps & abi::kCapSuper)) return abi::kErrPerm;
    if (!g_hal->fast_reboot) return abi::kErrNotImpl;
    auto& staged = g_reboot_image;
    if (sqe.op_flags == abi::kFastRebootAbort) {
        staged.release();
        return 0;
    }
    if (sqe.op_flags == abi::kFastRebootExecute) {
        if (!staged.pa) return abi::kErrNoEnt;
        if (current_cpu() != g_boot->boot_cpu_id || !fast_reboot_dma_ready()) return abi::kErrBusy;
        staged.handoff(true);
        return abi::kErrIo;
    }
    if (sqe.op_flags != abi::kFastRebootStage) return abi::kErrInval;
    if (staged.pa) return abi::kErrBusy;
    if (sqe.len > (128u << 20)) return abi::kErrTooBig;
#ifdef __aarch64__
    // Stage the fixed-address Image above its destination. The trampoline
    // copies forward, so even a larger replacement can overlap the source.
    constexpr size_t page = kern::Pmm::kPageSize;
    if (sqe.len < 84 || sqe.addr + sqe.len < sqe.addr) return abi::kErrInval;
    const size_t pages = (sqe.len + page - 1) / page + 3;
    const auto pa = g_pmm.alloc_contiguous_below(pages, 1ULL << 32, 0, kern::PageUse::kKernel);
    if (!pa) return abi::kErrNoMem;
    RebootImage candidate{pa, pages, static_cast<uint32_t>(pa)};
    auto* image = reinterpret_cast<uint8_t*>(g_boot->phys_map_base + pa);
    if (!copy_from_user(image, sqe.addr, sqe.len)) {
        candidate.release();
        return abi::kErrPerm;
    }
    auto* manifest = reinterpret_cast<uint32_t*>(image + 72);
    const uint32_t checksum = manifest[1];
    manifest[1] = 0;
    if (manifest[0] != sqe.len || kern::adler32(image, sqe.len) != checksum) {
        candidate.release();
        return abi::kErrInval;
    }
    manifest[1] = checksum;
#else
    if (sqe.len <= kern::bzimage::kSetup + 0x1000 || sqe.addr + sqe.len < sqe.addr) return abi::kErrInval;

    // The manifest is just an allocation hint until the private copy has been checked.
    uint32_t end;
    if (!copy_from_user(&end, sqe.addr + kern::bzimage::kManifest + 8, sizeof(end))) return abi::kErrPerm;
    if (end < kern::bzimage::kBase + sqe.len - kern::bzimage::kSetup || (end & 4095)) return abi::kErrInval;
    constexpr size_t page = kern::Pmm::kPageSize;
    // The setup bytes precede a page-aligned kernel. Leave the last three
    // pages for the transition code, boot_params and the command line.
    if (end - kern::bzimage::kBase > (128u << 20)) return abi::kErrTooBig;
    const size_t pages = 1 + (end - kern::bzimage::kBase) / page + 3;
    const auto pa = g_pmm.alloc_contiguous_below(pages, 1ULL << 32, 0, kern::PageUse::kKernel);
    if (!pa) return abi::kErrNoMem;
    const auto base = static_cast<uint32_t>(pa + page);
    auto* image = reinterpret_cast<uint8_t*>(g_boot->phys_map_base + base - kern::bzimage::kSetup);
    RebootImage candidate{pa, pages, 0};
    if (!copy_from_user(image, sqe.addr, sqe.len) || !kern::bzimage::valid(image, sqe.len, end) ||
        !kern::bzimage::relocate(image, sqe.len, base)) {
        candidate.release();
        return abi::kErrInval;
    }
    candidate.entry = base + (kern::bzimage::word(image + 0x214) - kern::bzimage::kBase);
#endif
    if (!candidate.handoff(false)) {
        candidate.release();
        return abi::kErrNotImpl;
    }
    staged = candidate;
    return 0;
}
#endif

// Device, IRQ and memory resources of an exited task: released at exit (reclaim_exited_tasks) or when
// reaped, whichever comes first; the task record with its exit code waits for the parent.
void release_task_resources(Task& child) {
#if defined(__x86_64__) || defined(__aarch64__)
    if (child.id == 0) g_reboot_image.release();
#endif
    const uint32_t slot = child.slot;
    for (const uint32_t irq : child.irqs) {
        const IrqClaim* c = irq_claim(irq, slot);
        const bool pending = c->pending;
        kern::Vec<IrqClaim>& claims = g_irq_lines[irq].claims;
        claims.erase(static_cast<size_t>(c - claims.begin()));
        if (pending && !claims.empty()) irq_unmask_if_serviced(irq);
        if (claims.empty()) msi_set_masked(g_irq_lines[irq], true); // until the next claim
    }
    child.irqs.release();
    {
        kern::SpinLockGuard sg(g_shm_lock);
        for (ShmObject& o : g_shm) o.allowed.remove(slot);
    }
    if (!child.is_thread) {
        release_pci_bindings(child.id);
        close_task_fds(child);
        DmaKeep* const keep = dma_keep_of(child.id);
        if (child.aspace != hal::kInvalidAspace) {
            release_task_shm(child, keep);
            free_task_vmas(child, child.aspace);
            tlb_shootdown_broadcast(child.aspace);
            g_hal->aspace_destroy(child.aspace);
            child.aspace = hal::kInvalidAspace;
        } else {
            release_task_shm(child, keep);
        }
        if (keep) {
            child.owned.free_all_but_dma(g_pmm);
            keep->pages.transfer_from(g_pmm, child.owned);
            keep->ended = true;
            for (const PciDevice& d : g_pci_devs)
                if (d.dma_keep != 0 && &g_dma_keeps[d.dma_keep - 1u] == keep) log_dma_kept(d, *keep, "was not stopped, keeps");
        }
        child.owned.free_all_and_clear(g_pmm);
        child.vm.release();
    } else {
        release_task_shm(child);
        child.aspace = hal::kInvalidAspace;
        leave_process(child);
        child.owned.clear(g_pmm);
    }
}

void reap_task(Task& child) {
    const uint32_t slot = child.slot;
    end_hold(child);
    release_task_resources(child);
    child.debug = 0;
    child.debug_event.kind = 0;
    child.blocked_futex_va = 0;
    child.chain_fd_plus1 = 0;
    child.chain_err = 0;
    child.chain_failed = false;
    child.batch_count = 0;
    child.batch_done = 0;
    child.batch_ready = false;
    child.pinned_ring_ptr = nullptr;
    child.pinned_ring_va = 0;
    for (size_t s = 0; s < g_services.size(); ++s) {
        if (g_services[s].last_client_slot == slot) g_services[s].last_client_slot = kNoTask;
    }
    release_task_strings(child);
    wake_pollers(child.pollers, kPollAny);
    child.set_state(TaskState::kUnused);
}

// A run of argv or envp strings as kept per task: packed NUL-terminated strings (the block
// ends in NUL), or, for argv alone, whitespace-separated text split like a command line.
struct StrBlock {
    const char* s;
    size_t len;
    bool packed;

    static bool space(char c) { return c == ' ' || c == '\t' || c == '\n'; }
    bool starts_at(size_t i) const {
        if (packed) return i < len && (i == 0 || s[i - 1] == '\0');
        return i < len && !space(s[i]) && (i == 0 || space(s[i - 1]));
    }
    // Byte i as laid out on the user stack (text separators become NULs).
    char at(size_t i) const { return i >= len || (!packed && space(s[i])) ? '\0' : s[i]; }
    // Bytes on the user stack: text gains the final NUL.
    size_t bytes() const { return packed ? len : len + 1u; }
    size_t count() const {
        size_t n = 0;
        for (size_t i = 0; i < len; ++i) n += starts_at(i) ? 1u : 0u;
        return n;
    }
};

// Bytes the startup frame needs for argv and envp, the figure checked against
// arg_max_bytes(): strings plus argc, both pointer arrays and their NULLs.
size_t startup_frame_bytes(const StrBlock& argv, const StrBlock& envp) {
    return argv.bytes() + envp.bytes() + (argv.count() + envp.count() + 3u) * sizeof(hal::Word);
}

// Stores a StrBlock into `dst` as packed NUL-terminated strings (empty if no tokens).
bool pack_args(kern::ByteBuf& dst, const StrBlock& blk) {
    if (blk.len == 0) {
        dst.clear();
        return true;
    }
    if (blk.packed) return dst.assign(blk.s, blk.len);
    size_t out_len = 0;
    size_t i = 0;
    while (i < blk.len) {
        while (i < blk.len && StrBlock::space(blk.s[i])) ++i;
        if (i >= blk.len) break;
        while (i < blk.len && !StrBlock::space(blk.s[i])) { ++out_len; ++i; }
        ++out_len;
    }
    if (out_len == 0) {
        dst.clear();
        return true;
    }
    if (!dst.reserve(out_len)) return false;
    char* d = dst.data();
    size_t pos = 0;
    i = 0;
    while (i < blk.len) {
        while (i < blk.len && StrBlock::space(blk.s[i])) ++i;
        if (i >= blk.len) break;
        while (i < blk.len && !StrBlock::space(blk.s[i])) d[pos++] = blk.s[i++];
        d[pos++] = '\0';
    }
    dst.set_size(pos);
    return true;
}

// Copies the user-supplied argument block of a kSpawn/kExec (aux[0]=addr, aux[1]=len)
// into `out`, bounded only by the ARG_MAX budget together with `env`.
int32_t copy_spawn_args(const abi::Sqe& sqe, bool packed, const kern::ByteBuf* env, kern::ByteBuf& out) {
    out.clear();
    if (sqe.aux[0] == 0 || sqe.aux[1] == 0) return packed ? abi::kErrInval : abi::kErrOk;
    const size_t budget = arg_max_bytes();
    if (sqe.aux[1] > budget) return abi::kErrTooBig;
    const size_t n = static_cast<size_t>(sqe.aux[1]);
    if (!out.reserve(n)) return abi::kErrNoMem;
    if (!copy_from_user(out.data(), static_cast<hal::VirtAddr>(sqe.aux[0]), n)) return abi::kErrPerm;
    // A text command line ends at its first NUL, as it did with the old fixed buffer.
    size_t len = n;
    if (!packed) {
        for (size_t i = 0; i < n; ++i) {
            if (out.data()[i] == '\0') { len = i; break; }
        }
    } else if (out.data()[n - 1] != '\0') {
        return abi::kErrInval;
    }
    out.set_size(len);
    const StrBlock argv{out.data(), len, packed};
    const StrBlock envp{env ? env->data() : "", env ? env->size() : 0u, true};
    return startup_frame_bytes(argv, envp) > budget ? abi::kErrTooBig : abi::kErrOk;
}

// Lays out the SysV startup stack (argc, argv[], NULL, envp[], NULL, strings) at
// the top of the stack reservation of `aspace`. An empty argv gets argv0 alone.
// Only the pages holding the frame (plus a little headroom for the HAL's entry
// frame) are mapped now; they are pushed to `pages`, so the caller's error path
// frees them. *lazy_end receives the low end of that mapping: the caller makes
// [user_stack_low(), *lazy_end) the demand-paged stack VMA.
int32_t build_user_stack(hal::AspaceId aspace, kern::PageArray& pages, const StrBlock& args,
                         const char* argv0, const StrBlock& envp,
                         hal::VirtAddr* sp_out, hal::VirtAddr* lazy_end,
                         const abi::DynStartInfo* dyn_info = nullptr,
                         hal::VirtAddr* dyn_info_va_out = nullptr) {
    size_t a0len = 0;
    while (argv0[a0len] != '\0') ++a0len;
    const StrBlock argv = args.len > 0 ? args : StrBlock{argv0, a0len + 1u, true};
    const size_t page = g_boot->page_size;
    const size_t reserve = user_stack_reserve();
    const size_t dyn_bytes = dyn_info ? ((sizeof(abi::DynStartInfo) + 15u) & ~static_cast<size_t>(15u)) : 0u;
    const size_t frame = startup_frame_bytes(argv, envp) + dyn_bytes;
    if (frame > reserve / 2u) return abi::kErrTooBig;
    const size_t argc = argv.count();
    const size_t words = argc + envp.count() + 3u;
    const hal::VirtAddr top = g_boot->user_vbase + g_boot->user_vsize - (g_vdso_va != 0 ? page : 0u);
    const hal::VirtAddr str_va =
        (top - argv.bytes() - envp.bytes()) & ~static_cast<hal::VirtAddr>(sizeof(hal::Word) - 1u);
    const hal::VirtAddr env_va = str_va + argv.bytes();
    const hal::VirtAddr dyn_va = dyn_info
        ? ((str_va - dyn_bytes) & ~static_cast<hal::VirtAddr>(15u))
        : str_va;
    const hal::VirtAddr sp = (dyn_va - words * sizeof(hal::Word)) & ~static_cast<hal::VirtAddr>(15);
#ifdef __sparc__
    // SPARCv9 register-window spills at TL=1 write to the stack and cannot demand-fault.
    const size_t headroom = 4u * page;
#else
    const size_t headroom = 512; // HAL entry frame below sp (e.g. the i386 cdecl argument)
#endif
    const hal::VirtAddr low = (sp - headroom) & ~static_cast<hal::VirtAddr>(page - 1u);
    const size_t npages = static_cast<size_t>(top - low) / page;
    if (!pages.reserve(g_pmm, pages.size() + npages)) return abi::kErrNoMem;
    const size_t first = pages.size();
    for (size_t i = 0; i < npages; ++i) {
        const hal::PhysAddr pa = g_pmm.alloc_page(kern::PageUse::kUser);
        if (pa == 0) return abi::kErrNoMem;
        g_hal->phys_zero(pa, page);
        const hal::VirtAddr va = low + static_cast<hal::VirtAddr>(i * page);
        if (!g_hal->aspace_map_page(aspace, va, pa, hal::kMapRead | hal::kMapWrite)) {
            g_pmm.free_page(pa);
            return abi::kErrNoMem;
        }
        pages.push(g_pmm, pa, va, static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite));
    }
    // The frame lives in pages this function mapped; write it through their physical addresses.
    auto put = [&](hal::VirtAddr va, const void* src, size_t n) {
        const auto* b = static_cast<const uint8_t*>(src);
        while (n > 0) {
            const size_t off = static_cast<size_t>(va - low);
            const size_t pg_off = off % page;
            size_t chunk = page - pg_off;
            if (chunk > n) chunk = n;
            g_hal->phys_write(pages[first + off / page].pa + pg_off, b, chunk);
            va += chunk;
            b += chunk;
            n -= chunk;
        }
    };
    // Strings and pointer arrays go through small bounce buffers to keep kernel stack use flat.
    char cbuf[128];
    auto put_strings = [&](const StrBlock& blk, hal::VirtAddr va) {
        const size_t total = blk.bytes();
        for (size_t done = 0; done < total;) {
            size_t n = total - done < sizeof(cbuf) ? total - done : sizeof(cbuf);
            for (size_t i = 0; i < n; ++i) cbuf[i] = blk.at(done + i);
            put(va + done, cbuf, n);
            done += n;
        }
    };
    put_strings(argv, str_va);
    put_strings(envp, env_va);
    hal::Word wbuf[32];
    size_t wn = 0;
    hal::VirtAddr wva = sp;
    auto push_word = [&](hal::Word w) {
        wbuf[wn++] = w;
        if (wn == sizeof(wbuf) / sizeof(wbuf[0])) {
            put(wva, wbuf, sizeof(wbuf));
            wva += sizeof(wbuf);
            wn = 0;
        }
    };
    push_word(static_cast<hal::Word>(argc));
    for (size_t i = 0; i < argv.len; ++i) {
        if (argv.starts_at(i)) push_word(static_cast<hal::Word>(str_va + i));
    }
    push_word(0);
    for (size_t i = 0; i < envp.len; ++i) {
        if (envp.starts_at(i)) push_word(static_cast<hal::Word>(env_va + i));
    }
    push_word(0);
    if (wn > 0) put(wva, wbuf, wn * sizeof(hal::Word));
    if (dyn_info != nullptr) {
        abi::DynStartInfo copy = *dyn_info;
        copy.user_sp = static_cast<uint64_t>(sp);
        put(dyn_va, &copy, sizeof(copy));
        if (dyn_info_va_out) *dyn_info_va_out = dyn_va;
    } else if (dyn_info_va_out) {
        *dyn_info_va_out = 0;
    }
    *sp_out = sp;
    *lazy_end = low;
    return abi::kErrOk;
}

bool load_elf_with_interp(const hal::BootInfo& boot, hal::AspaceId aspace,
                          const uint8_t* elf_data, size_t elf_size,
                          hal::VirtAddr pie_bias, kern::ElfLoadResult* out,
                          abi::DynStartInfo* dyn_out, bool* has_dyn_out) {
    *has_dyn_out = false;
    kern::ElfLoadResult elf = kern::load_elf(*g_hal, g_pmm, aspace, elf_data, elf_size, pie_bias,
                                             boot.user_vbase, boot.user_vsize);
    if (!elf.ok) return false;
    if (!elf.has_interp) {
        *out = elf;
        return true;
    }
    // Resolve interpreter from embedded boot modules by basename (e.g. "/boot/ld.so" -> "ld.so").
    const char* base_name = elf.interp;
    for (const char* p = elf.interp; *p != '\0'; ++p) {
        if (*p == '/') base_name = p + 1;
    }
    const hal::BootModule* interp_mod = find_module(boot, base_name);
    if (!interp_mod) {
        elf.pages.free_all_and_clear(g_pmm);
        return false;
    }
    hal::VirtAddr interp_bias = (elf.max_vaddr + 0xFFFFFu) & ~static_cast<hal::VirtAddr>(0xFFFFFu);
    const hal::VirtAddr min_interp = boot.user_vbase + 0x200000u;
    if (interp_bias < min_interp) interp_bias = min_interp;
    kern::ElfLoadResult interp = kern::load_elf(*g_hal, g_pmm, aspace, interp_mod->data, interp_mod->size,
                                                interp_bias, boot.user_vbase, boot.user_vsize);
    if (!interp.ok || interp.has_interp) {
        interp.pages.free_all_and_clear(g_pmm);
        elf.pages.free_all_and_clear(g_pmm);
        return false;
    }
    if (!elf.pages.reserve(g_pmm, elf.pages.size() + interp.pages.size())) {
        interp.pages.free_all_and_clear(g_pmm);
        elf.pages.free_all_and_clear(g_pmm);
        return false;
    }
    for (size_t i = 0; i < interp.pages.size(); ++i) {
        elf.pages.push(g_pmm, interp.pages[i].pa, interp.pages[i].va, interp.pages[i].flags);
    }
    interp.pages.clear(g_pmm);
    if (interp.max_vaddr > elf.max_vaddr) elf.max_vaddr = interp.max_vaddr;
    abi::DynStartInfo di{};
    di.magic = abi::kDynStartMagic;
    di.pagesz = boot.page_size;
    di.phdr = static_cast<uint64_t>(elf.phdr_va);
    di.phent = elf.phent;
    di.phnum = elf.phnum;
    di.entry = static_cast<uint64_t>(elf.entry);
    di.main_bias = static_cast<uint64_t>(elf.load_bias);
    di.interp_base = static_cast<uint64_t>(interp.load_bias);
    di.interp_dyn = static_cast<uint64_t>(interp.dynamic_va);
    elf.entry = interp.entry;
    *dyn_out = di;
    *has_dyn_out = true;
    *out = elf;
    return true;
}

// Demand-zero anonymous VMA over [start, end).
Vma lazy_anon_vma(hal::VirtAddr start, hal::VirtAddr end) {
    return Vma{VmaKind::kAnon, static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite | kPageFlagLazy),
               0, kern::Vma::kNoFd, 0, 0xFFFFFFFFu, start, end};
}

// Resets t's VM map to a freshly loaded image: lazy BSS, lazy stack, and the mmap base above the image.
bool init_task_vm(Task& t, hal::VirtAddr bss_start, hal::VirtAddr bss_end, hal::VirtAddr max_vaddr,
                  hal::VirtAddr stack_lazy_end) {
    const uint32_t page_sz = g_boot->page_size;
    t.vm.clear();
    t.vm.mmap_base = default_mmap_base();
    const hal::VirtAddr min_mmap = (max_vaddr + 0x1FFFFFu) & ~static_cast<hal::VirtAddr>(0xFFFFFu);
    if (min_mmap > t.vm.mmap_base) t.vm.mmap_base = min_mmap;
    if (!t.vm.vmas.reserve(2)) return false;
    if (bss_end > bss_start && !t.vm.insert(lazy_anon_vma(bss_start, bss_end), page_sz)) return false;
    const hal::VirtAddr low = user_stack_low();
    return stack_lazy_end <= low || t.vm.insert(lazy_anon_vma(low, stack_lazy_end), page_sz);
}

struct DynamicElfStage {
    hal::PhysAddr pa = 0;
    size_t pages = 0;
    uint8_t* data = nullptr;

    bool alloc_and_copy(hal::VirtAddr user_va, size_t len) {
        if (len < 52) return false;
        pages = (len + kern::Pmm::kPageSize - 1u) / kern::Pmm::kPageSize;
        if (pages == 0 || pages > g_pmm.free_pages()) { pages = 0; return false; }
        pa = g_pmm.alloc_contiguous(pages);
        if (pa == 0) { pages = 0; return false; }
        data = reinterpret_cast<uint8_t*>(kern::PageHeap::direct_base + static_cast<uintptr_t>(pa));
        if (!g_hal->copy_from_user(data, user_va, len)) {
            bool faulted = false;
            {
                KernLockGuard guard;
                Task* t = current_task();
                faulted = (t != nullptr && fault_user_range(t, user_va, len, false));
            }
            if (!faulted || !g_hal->copy_from_user(data, user_va, len)) {
                release();
                return false;
            }
        }
        return true;
    }

    void release() {
        if (pa != 0 && pages > 0) {
            g_pmm.free_contiguous(pa, pages);
            pa = 0;
            pages = 0;
            data = nullptr;
        }
    }

    ~DynamicElfStage() { release(); }
};

[[gnu::noinline]] bool spawn_elf_bytes(const hal::BootInfo& boot, uint32_t task_id, const char* name,
                     const uint8_t* elf_data, size_t elf_size, uint32_t caps,
                     bool is_server, hal::Word entry_arg, const Task* parent,
                     const StrBlock& args) {
    if (elf_size < 52 || elf_data[0] != 0x7Fu || elf_data[1] != 'E' ||
        elf_data[2] != 'L' || elf_data[3] != 'F') {
        return false;
    }
    const bool release_lock = (__atomic_load_n(&g_smp_sched_ready, __ATOMIC_ACQUIRE) != 0u);
    const hal::VirtAddr pie_bias = boot.user_vbase + 0x40000 + ((task_id & 7u) * 0x10000);

    if (release_lock) kern_lock_release();
    const hal::AspaceId aspace = g_hal->aspace_create();
    if (aspace != hal::kInvalidAspace) dev_maps_forget(aspace);
    if (aspace == hal::kInvalidAspace) {
        if (release_lock) kern_lock_acquire();
        return false;
    }
    kern::ElfLoadResult elf{};
    abi::DynStartInfo dyn_info{};
    bool has_dyn = false;
    if (!load_elf_with_interp(boot, aspace, elf_data, elf_size, pie_bias, &elf, &dyn_info, &has_dyn) ||
        !map_vdso_page(aspace)) {
        elf.pages.free_all_and_clear(g_pmm);
        g_hal->aspace_destroy(aspace);
        if (release_lock) kern_lock_acquire();
        return false;
    }
    if (release_lock) kern_lock_acquire();
    // Build the startup stack under the kernel lock: it reads the parent's environment.
    hal::VirtAddr init_sp = 0, stack_lazy_end = 0, dyn_info_va = 0;
    const hal::Word raw_arg = (entry_arg != 0) ? entry_arg : static_cast<hal::Word>(task_id);
    if (has_dyn) dyn_info.task_id = static_cast<uint64_t>(raw_arg);
    const StrBlock envp{parent ? process_of(parent).env.data() : "", parent ? process_of(parent).env.size() : 0u, true};
    if (build_user_stack(aspace, elf.pages, args, name, envp, &init_sp, &stack_lazy_end,
                         has_dyn ? &dyn_info : nullptr, &dyn_info_va) != abi::kErrOk) {
        g_hal->aspace_destroy(aspace);
        elf.pages.free_all_and_clear(g_pmm);
        return false;
    }

    const size_t slot = free_task_slot();
    if (slot == kNoTask) {
        g_hal->aspace_destroy(aspace);
        elf.pages.free_all_and_clear(g_pmm);
        return false;
    }

    Task& t = g_tasks[slot];
    t.set_state(TaskState::kTransition); // Reserved until fully initialized
    t.aspace = aspace;
    set_task_id(t, task_id);
    t.reserve_stdio = true;
    t.caps = caps;
    t.uid = parent ? parent->uid : 0u;
    t.gid = parent ? parent->gid : 0u;
    t.exit_code = 0;
    t.stopped = 0;
    t.blocked_svc_idx = -1;
    t.blocked_req_id = 0;
    t.blocked_wait_tid = -1;
    t.blocked_irq = -1;
    t.blocked_needs_reply = false;
    t.blocked_deadline = 0;
    t.blocked_xcore = false;
    t.pending_ipc_done = false;
    t.pending_ipc_status = 0;
    t.pending_ipc_svc = 0;
    t.owned.transfer_from(g_pmm, elf.pages);
    t.code_lo = elf.code_lo, t.code_hi = elf.code_hi;
    t.pinned_ring_va = 0;
    t.pinned_ring_ptr = nullptr;
    release_task_strings(t);
    bool str_ok = pack_args(t.args, args);
    if (str_ok && parent && !process_of(parent).env.empty()) str_ok = t.env.assign(process_of(parent).env);
    if (str_ok) {
        str_ok = (parent && !process_of(parent).cwd.empty()) ? t.cwd.assign(process_of(parent).cwd) : t.cwd.assign("/", 1);
    }
    if (!str_ok) {
        release_task_strings(t);
        t.owned.free_all_and_clear(g_pmm);
        g_hal->aspace_destroy(aspace);
        t.aspace = hal::kInvalidAspace;
        t.set_state(TaskState::kUnused);
        return false;
    }
    t.vm.clear();
    t.blocked_req_owner = 0;
    t.cpu_ticks = 0;
    t.child_cpu_ticks = 0;
    t.syscalls = 0;
    t.switches = 0;
    t.parent_tid = parent ? parent->pid : 0;
    t.nice = parent ? parent->nice : 0;
    t.rt_prio = 0;
    t.time_slice = slice_for(t);
    inherit_affinity(t, parent);
    t.running_on_cpu = -1;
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
    t.is_server = is_server;
    t.working_at = 0;
    if (!init_task_vm(t, elf.bss_start, elf.bss_end, elf.max_vaddr, stack_lazy_end)) {
        release_task_strings(t);
        t.vm.release();
        t.owned.free_all_and_clear(g_pmm);
        g_hal->aspace_destroy(aspace);
        t.aspace = hal::kInvalidAspace;
        t.set_state(TaskState::kUnused);
        return false;
    }
    if (!is_server) g_seen_client_task = true;

    size_t nlen = 0;
    while (nlen < sizeof(t.name) - 1 && name[nlen] != '\0') {
        t.name[nlen] = name[nlen];
        ++nlen;
    }
    t.name[nlen] = '\0';
    t.fds.release();
    share_ns(t, parent);

    g_hal->aspace_switch(aspace);
    const hal::Word arg = has_dyn ? static_cast<hal::Word>(dyn_info_va) : raw_arg;
    g_hal->task_init_context(&t.ctx, elf.entry, init_sp, arg);
    if (task_id >= g_next_task_id) g_next_task_id = task_id + 1;

    {
        KlogBuf log;
        log.puts("[kern] spawned task #");
        log.put_uint(task_id);
        log.puts(" (");
        log.puts(name);
        log.puts(") aspace=");
        log.put_uint(aspace);
        log.puts(" entry=");
        log.put_hex(elf.entry);
        log.putc('\n');
        klog_emit_unlocked_kern(log);
    }
    t.set_state(TaskState::kRunnable);
    return true;
}

int32_t handle_spawn(Task* caller, const abi::Sqe& sqe) {
    if ((caller->caps & kCapSpawn) == 0) {
        return abi::kErrPerm;
    }
    const bool from_elf_buf = (sqe.op_flags & abi::kSpawnElfBuf) != 0;
    DynamicElfStage elf_stage;
    char name[32];
    if (from_elf_buf) {
        kern_lock_release();
        const bool staged = elf_stage.alloc_and_copy(static_cast<hal::VirtAddr>(sqe.addr), sqe.len);
        kern_lock_acquire();
        if (!staged) {
            return (sqe.len < 52) ? abi::kErrInval : abi::kErrNoMem;
        }
        static constexpr char kDynName[] = "elf-exec";
        for (size_t i = 0; i < sizeof(kDynName); ++i) name[i] = kDynName[i];
    } else {
        if (sqe.len == 0 || sqe.len >= 32) {
            return abi::kErrInval;
        }
        if (!copy_from_user(name, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) {
            return abi::kErrPerm;
        }
        name[sqe.len] = '\0';
    }
    kern::ByteBuf args_buf{};
    ByteBufGuard args_guard{args_buf};
    const bool packed_args = (sqe.op_flags & abi::kSpawnArgv) != 0;
    const int32_t copy_rc = copy_spawn_args(sqe, packed_args, &process_of(caller).env, args_buf);
    if (copy_rc != abi::kErrOk) return copy_rc;
    const StrBlock args_blk{args_buf.data(), args_buf.size(), packed_args};
    const uint32_t new_id = new_task_id();
    const bool spawn_srv = (sqe.op_flags & abi::kSpawnServer) != 0;
    if (spawn_srv && (caller->caps & (kCapSuper | kCapServer)) == 0) {
        return abi::kErrPerm;
    }
    const uint32_t child_caps = (sqe.handle != 0)
        ? (caller->caps & sqe.handle)
        : (spawn_srv ? kCapServer
                     : (((sqe.op_flags & abi::kSpawnNoCaps) != 0) ? 0u : (caller->caps & ~kCapSuper)));
    const hal::Word entry_arg = static_cast<hal::Word>(new_id | ((sqe.op_flags & 0xFFu) << 24));

    const bool ok = from_elf_buf
        ? spawn_elf_bytes(*g_boot, new_id, name, elf_stage.data, sqe.len, child_caps, spawn_srv, entry_arg, caller, args_blk)
        : spawn_elf_task(*g_boot, new_id, name, child_caps, spawn_srv, entry_arg, caller, &args_blk);
    elf_stage.release();
    // Restore caller's address space after spawn_elf_task switched aspaces!
    g_hal->aspace_switch(caller->aspace);
    if (!ok) return abi::kErrNoMem;

    Task* child = find_task_by_id(new_id);
    if (child) {
        // Optional stdio inheritance: bit 32 enables fd 0 (bits 16-31) and fd 1 (bits 0-15),
        // bit 33 enables fd 2 (bits 48-63). Pipe/socket ends take a reference per inherited fd.
        auto inherit_fd = [&](size_t child_fd, uint32_t parent_fd) {
            if (!process_of(caller).fds.open(parent_fd) || !retain_open(process_of(caller).fds[parent_fd])) return;
            FdEntry copy = process_of(caller).fds[parent_fd];
            set_close_on_exec(copy, 0);
            (void)child->fds.put(child_fd, copy); // one of the first three needs no memory
            retain_pipe_fd(process_of(caller).fds[parent_fd]);
        };
        if ((sqe.aux[2] & abi::kSpawnStdio) != 0) {
            inherit_fd(0, static_cast<uint32_t>((sqe.aux[2] >> 16) & 0xFFFFu));
            inherit_fd(1, static_cast<uint32_t>(sqe.aux[2] & 0xFFFFu));
        }
        if ((sqe.aux[2] & abi::kSpawnStderr) != 0) {
            inherit_fd(2, static_cast<uint32_t>((sqe.aux[2] >> 48) & 0xFFFFu));
        }
        if ((sqe.op_flags & abi::kSpawnCore1) != 0 && g_online_cpu_count > 1u) {
            affinity(*child).reset();
            affinity(*child).set(g_sec_cpu_id);
            child->last_cpu = g_sec_cpu_id;
        }
        if ((sqe.op_flags & abi::kSpawnStopped) != 0) child->set_stop(kStopJob, true);
        kick_idle_cpu_for(child->slot);
    }
    return static_cast<int32_t>(new_id);
}

// Requests that the server has not taken yet fail.
void end_service(size_t i) {
    ServiceEndpoint& svc = g_services[i];
    while (svc.head != svc.tail) {
        const abi::IpcMsg& m = svc.at(svc.head);
        if ((m.reserved & abi::kIpcFlagPassFd) != 0) cap_release(static_cast<uint32_t>(m.file_offset));
        wake_req_waiters(m.req_id, abi::kErrReset, kReqOwnerAny);
        ++svc.head;
    }
    service_drained(i);
    for (size_t k = g_lost_opens.size(); k-- > 0;)
        if (g_lost_opens[k].svc_idx == i) g_lost_opens.erase(k);
    svc.active = false;
    svc.free_queue();
    svc.late_notes.release();
    if (svc.polls) forget_readiness(static_cast<uint32_t>(i));
    wake_space_waiters(static_cast<uint32_t>(i));
    svc.remote_cpu = 0;
}

int32_t handle_unserve(Task* t, const abi::Sqe& sqe) {
    if (sqe.handle >= g_services.size() || !g_services[sqe.handle].active) return abi::kErrBadFd;
    const ServiceEndpoint& svc = g_services[sqe.handle];
    if (svc.remote_cpu != 0 || svc.owner_task_idx != process_of(t).slot) return abi::kErrPerm;
    end_service(sqe.handle);
    return abi::kErrOk;
}

void cleanup_task_services(uint32_t owner_idx, bool remote_only) {
    bool served = remote_only;
    for (size_t i = 0; i < g_services.size(); ++i) {
        const ServiceEndpoint& svc = g_services[i];
        if (!svc.active) continue;
        const bool match = remote_only ? (svc.remote_cpu != 0) : (svc.remote_cpu == 0 && svc.owner_task_idx == owner_idx);
        if (!match) continue;
        served = true;
        end_service(i);
    }
    // Wake any client blocked on an already-popped in-flight single or batch request to this server.
    const uint32_t match_owner = remote_only ? kReqOwnerCore1 : owner_idx;
    for (uint32_t ti = served ? tasks_in(TaskState::kBlocked).next(0) : kern::TaskSet::kNone; ti != kern::TaskSet::kNone;
         ti = tasks_in(TaskState::kBlocked).next(ti + 1u)) {
        Task& ct = g_tasks[ti];
        if (ct.blocked_req_owner != match_owner) continue;
        if (ct.batch_count > 0) {
            for (uint8_t k = 0; k < ct.batch_count; ++k) {
                if (ct.batch_req_ids[k] != 0) {
                    ct.batch_results[k] = abi::kErrReset;
                    ct.batch_req_ids[k] = 0;
                }
            }
            ct.batch_done = ct.batch_count;
            ct.batch_ready = true;
            ct.blocked_req_owner = 0;
            ct.blocked_deadline = 0;
            ct.set_state(TaskState::kRunnable);
            kick_idle_cpu_for(ti);
        } else if (ct.blocked_req_id != 0) {
            ct.set_state(TaskState::kRunnable);
            ct.blocked_req_id = 0;
            ct.blocked_req_owner = 0;
            ct.blocked_deadline = 0;
            ct.blocked_xcore = false;
            if (ct.blocked_needs_reply) {
                ct.blocked_needs_reply = false;
                ct.pending_ipc_done = true;
                ct.pending_ipc_status = abi::kErrReset;
            }
            kick_idle_cpu_for(ti);
        }
    }
    if (!remote_only && owner_idx < g_task_count) {
        release_pci_bindings(g_tasks[owner_idx].id);
    }
}

void log_process(const char* what, uint32_t number, const Task& p) {
    KlogBuf log;
    log.puts("[kern] ");
    log.puts(what);
    if (number) log.put_uint(number), log.puts(" -> task #");
    log.put_uint(p.id);
    log.puts(" (");
    log.puts(p.name);
    log.puts(")\n");
    klog_emit_unlocked_kern(log);
}

int32_t handle_kill(Task* caller, const abi::Sqe& sqe) {
    const uint32_t target_id = sqe.handle;
    const bool super = (caller->caps & kCapSuper) != 0;
    if (!super && (caller->caps & kCapSpawn) == 0) return abi::kErrPerm;
    Task* found = target_id ? find_task_by_id(target_id) : nullptr;
    if (target_id == 0 || (found && found->pid == caller->pid)) return abi::kErrInval;
    if (!found) return abi::kErrNoEnt;
    Task& p = process_of(found);
    if (!super && p.parent_tid != caller->pid) return abi::kErrPerm; // kCapSpawn covers own children
    if (!begin_exit(p, 137, abi::kSigKill)) return abi::kErrOk;
    finish_exit(p);
    log_process("killed task #", 0, p);
    return abi::kErrOk;
}

// Stack pointer for a function that starts on the stack below top.
hal::VirtAddr call_sp(hal::VirtAddr top) { return (top - g_boot->call_frame) & ~static_cast<hal::VirtAddr>(15); }

// Below what a thread without a signal stack uses of its own stack (the largest red zone has 288 bytes).
hal::VirtAddr own_signal_stack(const Task& t) {
    hal::CtxReg r{};
    for (uint32_t i = 0; g_hal->ctx_reg(&t.ctx, i, r); ++i) {
        if (r.role != hal::RegRole::kSp) continue;
        hal::VirtAddr sp = static_cast<hal::VirtAddr>(r.value);
        if (sp & 1u) sp += 2047u; // SPARC V9 stack bias
        return sp > g_boot->user_vbase + 4096u ? (sp - 512u) & ~hal::VirtAddr{15} : 0;
    }
    return 0;
}

void deliver_signal(size_t task_idx, uint32_t sig) {
    Task& t = g_tasks[task_idx];
    if (t.state == TaskState::kUnused || t.state == TaskState::kExited) return;
    if (sig == 0 || sig > 31) return;
    Task& p = process_of(&t);
    if (sig == abi::kSigTstp || sig == abi::kSigCont) {
        const bool stop = sig == abi::kSigTstp;
        auto apply = [&](Task& th) {
            if (!stop) th.pending_sig_mask &= ~(1u << abi::kSigTstp);
            if (((th.stopped & kStopJob) != 0) == stop) return;
            if (stop && th.held_file != 0) {
                th.pending_sig_mask |= 1u << abi::kSigTstp;
                return;
            }
            th.set_stop(kStopJob, stop);
            if (stop) interrupt_task(th);
            else kick_idle_cpu_for(th.slot);
        };
        apply(p);
        for_threads(p, apply);
        return;
    }
    const hal::VirtAddr handler = (sig == abi::kSigKill) ? abi::kSigDfl : p.sig_handlers[sig];
    if (handler == abi::kSigIgn || (handler == abi::kSigDfl && sig == abi::kSigWinch)) return;
    const hal::VirtAddr stack = t.sig_stack_top ? t.sig_stack_top : own_signal_stack(t);
    if (handler != abi::kSigDfl && stack != 0) {
        if (!takes_signals(t) || (t.stopped & kStopDebug) != 0 || (t.running_on_cpu >= 0 && t.running_on_cpu != static_cast<int32_t>(current_cpu()))) {
            t.pending_sig_mask |= (1u << sig);
            interrupt_task(t);
            return;
        }
        if (g_hal->ctx_store) g_hal->ctx_store(&t.ctx);
        t.saved_sig_ctx = t.ctx;
        t.saved_sleep_until = t.sleep_until;
        t.saved_sleep_call = t.sleep_call;
        t.saved_sleep_lazy = t.sleep_lazy;
        t.sleep_until = 0; // the handler may wait, too
        t.in_signal = true;
        if (t.poll_until != 0) t.poll_interrupted = true;
        t.poll_until = 0;
        Task* cur = current_task();
        const hal::AspaceId prev_as = cur ? cur->aspace : hal::kInvalidAspace;
        if (t.aspace != prev_as) g_hal->aspace_switch(t.aspace);
        g_hal->task_init_context(&t.ctx, handler, call_sp(stack), static_cast<hal::Word>(sig));
        g_hal->ctx_set_tls(&t.ctx, g_hal->ctx_get_tls(&t.saved_sig_ctx));
        if (t.aspace != prev_as) g_hal->aspace_switch(prev_as);
        if (t.state == TaskState::kBlocked) {
            t.blocked_pipe_idx = -1;
            t.blocked_space_svc1 = 0;
            t.blocked_wait_tid = -1;
            t.blocked_futex_va = 0;
            t.blocked_svc_idx = -1;
            if (t.blocked_needs_reply) {
                give_up_open(t);
                t.blocked_needs_reply = false;
                t.blocked_deadline = 0;
                t.blocked_req_id = 0;
                t.blocked_req_owner = 0;
                t.blocked_xcore = false;
                t.pending_ipc_done = true;
                t.pending_ipc_status = abi::kErrReset;
            } else if (t.batch_count > 0) {
                for (uint8_t k = 0; k < t.batch_count; ++k) {
                    if (t.batch_req_ids[k] != 0) {
                        t.batch_results[k] = abi::kErrReset;
                        t.batch_req_ids[k] = 0;
                    }
                }
                t.batch_done = t.batch_count;
                t.batch_ready = true;
                t.blocked_deadline = 0;
                t.blocked_req_owner = 0;
            } else {
                t.blocked_deadline = 0;
                t.blocked_req_id = 0;
                t.blocked_req_owner = 0;
                t.blocked_xcore = false;
            }
            t.set_state(TaskState::kRunnable);
            kick_idle_cpu_for(task_idx);
        }
        return;
    }
    if (!begin_exit(p, 128u + sig, sig)) return;
    finish_exit(p);
    log_process("signal ", sig, p);
}

// The interrupted program goes on, with the rest of its timeout if it was in a wait.
void leave_signal(Task& t) {
    t.ctx = t.saved_sig_ctx;
    if (g_hal->ctx_load) g_hal->ctx_load(&t.ctx);
    t.sleep_until = t.saved_sleep_until;
    t.sleep_call = t.saved_sleep_call;
    t.sleep_lazy = t.saved_sleep_lazy;
    t.in_signal = false;
}

int32_t handle_signal(Task* caller, const abi::Sqe& sqe, bool* should_resched) {
    const uint32_t target_id = sqe.handle, sig = sqe.op_flags;
    if (target_id == 0 || sig == 0 || sig > 31) return abi::kErrInval;
    Task* found = find_task_by_id(target_id);
    if (found == caller) { // a handler runs when the system call returns
        const hal::VirtAddr handler = sig == abi::kSigKill ? abi::kSigDfl : process_of(caller).sig_handlers[sig];
        if (handler == abi::kSigDfl) deliver_signal(caller->slot, sig), *should_resched = !caller->runnable();
        else if (handler != abi::kSigIgn) caller->pending_sig_mask |= 1u << sig;
        return abi::kErrOk;
    }
    if (found && found->pid == caller->pid) { // another thread of the same process
        if (!found->ending) deliver_signal(found->slot, sig);
        return abi::kErrOk;
    }
    if ((caller->caps & (kCapConsole | kCapSuper | kCapSpawn)) == 0) {
        return abi::kErrPerm;
    }
    if (!found) return abi::kErrNoEnt;
    Task& t = process_of(found);
    // A parent may continue a server it spawned stopped.
    const bool resume = sig == abi::kSigCont && t.parent_tid == caller->pid;
    if (t.is_server && !resume && (caller->caps & kCapSuper) == 0) {
        return abi::kErrPerm;
    }
    if ((caller->caps & kCapSuper) == 0 &&
        !((caller->caps & kCapConsole) != 0 && (sig == abi::kSigInt || sig == abi::kSigHup || sig == abi::kSigWinch)) &&
        t.parent_tid != caller->pid && t.uid != caller->uid) {
        return abi::kErrPerm;
    }
    if (t.state == TaskState::kExited) return abi::kErrOk;
    deliver_signal(t.slot, sig);
    return abi::kErrOk;
}

alignas(16) static uint8_t g_debug_buf[kern::Pmm::kPageSize];

// Fills g_debug_buf from another address space.
bool read_aspace(hal::AspaceId aspace, hal::VirtAddr va, size_t len) {
    g_hal->aspace_switch(aspace);
    const bool ok = g_hal->copy_from_user(g_debug_buf, va, len);
    g_hal->aspace_switch(current_task()->aspace);
    return ok;
}

// Resident page of a debugged process. A page to be written that others share after a fork is replaced by a copy,
// whatever its protection. Shared memory can only be read; device mappings are not touched.
bool debug_page(Task& p, hal::VirtAddr va, bool write, hal::PhysAddr* pa) {
    const uint32_t page_sz = g_boot->page_size;
    kern::PageEntry* own = nullptr;
    uint8_t flags = 0;
    if (const Vma* v = p.vm.find(va)) {
        flags = v->flags;
    } else {
        for (size_t i = 0; i < p.owned.size() && !own; ++i)
            if (p.owned[i].va == va && (p.owned[i].pa != 0 || (p.owned[i].flags & kPageFlagLazy) != 0)) own = &p.owned[i];
        if (own) flags = own->flags;
        for (const kern::ShmRef& r : p.vm.shms)
            if (!own && r.va != 0 && va >= r.va && (va - r.va) / page_sz < r.pages) flags = kPageFlagShared;
        if (!own && flags == 0) return false;
    }
    if (write && (flags & kPageFlagShared) != 0) return false;
    if (!g_hal->aspace_query_page(p.aspace, va, pa, nullptr) || *pa == 0) {
        if (fault_user_page(&p, va, false) != PageFault::kResolved || !g_hal->aspace_query_page(p.aspace, va, pa, nullptr)) return false;
        ++p.page_changes;
    }
    if (!write || g_pmm.ref_count(*pa) <= 1) return true;
    const hal::PhysAddr copy = g_pmm.alloc_page(kern::PageUse::kUser);
    if (copy == 0) return false;
    const auto prot = static_cast<uint8_t>(flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec));
    if (!read_aspace(p.aspace, va, page_sz) || !g_hal->aspace_map_page(p.aspace, va, copy, prot)) {
        g_pmm.free_page(copy);
        return false;
    }
    g_hal->phys_write(copy, g_debug_buf, page_sz);
    if (own) own->pa = copy, own->flags = prot;
    invalidate_pinned_rings(p, va, va + page_sz);
    ++p.page_changes;
    tlb_shootdown_broadcast(p.aspace);
    g_pmm.free_page(*pa);
    *pa = copy;
    return true;
}

int32_t debug_copy(Task& p, const abi::Sqe& sqe, bool write) {
    constexpr uint32_t kMaxLen = 1u << 18; // the kernel lock is held
    const uint32_t page_sz = g_boot->page_size, len = sqe.len < kMaxLen ? sqe.len : kMaxLen;
    if (sqe.offset + len < sqe.offset || sqe.offset + len > ~hal::VirtAddr{0}) return abi::kErrInval;
    uint32_t done = 0;
    while (done < len) {
        const hal::VirtAddr va = static_cast<hal::VirtAddr>(sqe.offset) + done, buf = static_cast<hal::VirtAddr>(sqe.addr) + done;
        const uint32_t off = static_cast<uint32_t>(va & (page_sz - 1u));
        const uint32_t n = page_sz - off < len - done ? page_sz - off : len - done;
        hal::PhysAddr pa = 0;
        if (!debug_page(p, va - off, write, &pa)) break;
        if (write) {
            if (!copy_from_user(g_debug_buf, buf, n)) return abi::kErrPerm;
            g_hal->phys_write(pa + off, g_debug_buf, n);
            if (g_hal->icache_sync) g_hal->icache_sync(pa, page_sz);
        } else if (!read_aspace(p.aspace, va, n)) {
            break;
        } else if (!copy_to_user(buf, g_debug_buf, n)) {
            return abi::kErrPerm;
        }
        done += n;
    }
    return done != 0 || len == 0 ? static_cast<int32_t>(done) : abi::kErrPerm;
}

int32_t debug_attach(Task* t, Task& p) {
    const Task& me = process_of(t);
    if (p.pid == 0 || &p == &me) return abi::kErrInval;
    const bool child = p.parent_tid == me.pid && (p.caps & ~t->caps) == 0;
    if (!child && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
    if (p.exiting || p.state == TaskState::kExited) return abi::kErrNoEnt;
    if (p.debug != 0) return abi::kErrBusy;
    for (const Task* at = &me; at && at->debug != 0;) {
        const uint32_t debugger = g_debug_targets[at->debug - 1u].debugger;
        if (debugger == p.pid) return abi::kErrInval; // neither would ever continue
        at = find_task_by_id(debugger);
    }
    if (!debug_add(me.pid, p)) return abi::kErrNoMem;
    g_debug_targets[p.debug - 1u].stopping = true;
    debug_stop(p);
    return abi::kErrOk;
}

int32_t debug_wait(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const bool waiting = t->sleep_until != 0;
    const bool expired = waiting && has_passed(t->sleep_until);
    bool any = false;
    for (size_t i = 0; i < g_debug_targets.size(); ++i) {
        DebugTarget& d = g_debug_targets[i];
        if (!d.active || d.debugger != t->pid || (sqe.handle != 0 && sqe.handle != d.pid)) continue;
        any = true;
        Task* p = d.exited ? nullptr : find_task_by_id(d.pid);
        Task* from = p && off_all_cpus(*p) ? debug_pending(*p) : nullptr;
        if (!from && !d.exited) continue;
        abi::DebugEvent ev{d.pid, d.pid, abi::kDebugExit, d.exit_code, 0, 0};
        if (from && from->debug_event.kind != 0) ev = from->debug_event, ev.pc = task_pc(*from);
        else if (from) ev = {d.pid, d.pid, abi::kDebugStopped, 0, task_pc(*p), 0};
        t->sleep_until = 0;
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ev, sizeof(ev))) return abi::kErrPerm;
        if (from) from->debug_event.kind = 0, d.stopping = false;
        else d = {};
        return abi::kErrOk;
    }
    if (!any || expired || (sqe.len & abi::kDebugNoWait) != 0) {
        t->sleep_until = 0;
        return any ? abi::kErrTimedOut : abi::kErrNoEnt;
    }
    if (!waiting) {
        t->sleep_until = 0;
        if (sqe.aux[0] != 0) arm_sleep(*t, sqe, static_cast<uint32_t>(sqe.aux[0]));
    }
    if (t->sleep_until != 0) note_sleep(*t);
    t->wait_on(WaitOn::kDebug, t->pid);
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t debug_info(Task& p, const abi::Sqe& sqe) {
    abi::DebugInfo info{p.pid, p.parent_tid, p.caps, p.threads + 1u, p.code_lo, p.code_hi, {}};
    for (size_t i = 0; i < sizeof(p.name); ++i) info.name[i] = p.name[i];
    if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &info, sizeof(info))) return abi::kErrPerm;
    uint64_t n = 0;
    bool ok = true;
    auto put = [&](const Task& th) {
        const uint64_t i = n++;
        if (!ok || i >= sqe.aux[1]) return;
        const abi::DebugThread entry{th.id, th.state == TaskState::kBlocked ? 'B' : th.status_char(), {}};
        ok = copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0] + i * sizeof(entry)), &entry, sizeof(entry));
    };
    put(p);
    for_threads(p, put);
    return ok ? static_cast<int32_t>(n) : abi::kErrPerm;
}

int32_t debug_regs(const Task& th, const abi::Sqe& sqe) {
    hal::CtxReg r{};
    uint32_t n = 0;
    for (; g_hal->ctx_reg(&th.ctx, n, r); ++n) {
        if (n >= sqe.len) continue;
        abi::DebugReg out{{}, static_cast<uint32_t>(r.role), 0, r.value};
        for (size_t i = 0; i + 1u < sizeof(out.name) && r.name[i] != '\0'; ++i) out.name[i] = r.name[i];
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr) + n * sizeof(out), &out, sizeof(out))) return abi::kErrPerm;
    }
    return static_cast<int32_t>(n);
}

int32_t debug_set_reg(Task& th, uint32_t idx, uint64_t value) {
    const auto word = static_cast<hal::Word>(value);
    hal::CtxReg r{};
    if (word != value || !g_hal->ctx_reg(&th.ctx, idx, r)) return abi::kErrInval;
    if (r.role == hal::RegRole::kPc && word - g_boot->user_vbase >= g_boot->user_vsize) return abi::kErrInval;
    return g_hal->ctx_set_reg(&th.ctx, idx, word) ? abi::kErrOk : abi::kErrPerm;
}

// The thread behind t gets a head start: so all get their turn, also when each one runs into a breakpoint at once.
void debug_resume_others(Task& p, const Task& t) {
    Task* turn = nullptr;
    bool behind = false, found = false;
    auto resume = [&](Task& o) {
        if (&o == &t) {
            behind = true;
            return;
        }
        debug_resume(o, false);
        if (!o.runnable() || found || (turn && !behind)) return;
        turn = &o;
        found = behind;
    };
    resume(p);
    for_threads(p, resume);
    if (turn && turn->running_on_cpu == -1) g_woken.set(turn->slot);
}

int32_t handle_debug(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const auto op = static_cast<abi::DebugOp>(sqe.op_flags);
    if (op == abi::DebugOp::kWait) return debug_wait(t, sqe, should_resched);
    Task* th = find_task_by_id(sqe.handle);
    if (!th) return abi::kErrNoEnt;
    Task& p = process_of(th);
    if (op == abi::DebugOp::kAttach) return debug_attach(t, p);
    if (p.debug == 0 || g_debug_targets[p.debug - 1u].debugger != t->pid) return abi::kErrPerm;
    DebugTarget& d = g_debug_targets[p.debug - 1u];
    switch (op) {
        case abi::DebugOp::kDetach:
            debug_drop(d);
            return abi::kErrOk;
        case abi::DebugOp::kStop:
            d.stopping = true;
            debug_stop(p);
            return abi::kErrOk;
        case abi::DebugOp::kCont:
            if (debug_pending(p)) return abi::kErrBusy;
            if ((sqe.len & abi::kDebugStep) != 0 && !g_hal->ctx_set_step) return abi::kErrNotImpl;
            debug_resume(*th, (sqe.len & abi::kDebugStep) != 0);
            if ((sqe.len & abi::kDebugAll) != 0) debug_resume_others(p, *th);
            return abi::kErrOk;
        case abi::DebugOp::kInfo:
            return debug_info(p, sqe);
        case abi::DebugOp::kRead:
        case abi::DebugOp::kWrite:
            return debug_copy(p, sqe, op == abi::DebugOp::kWrite);
        case abi::DebugOp::kRegs:
        case abi::DebugOp::kSetReg:
            if ((th->stopped & kStopDebug) == 0 || th->running_on_cpu != -1) return abi::kErrBusy;
            return op == abi::DebugOp::kRegs ? debug_regs(*th, sqe) : debug_set_reg(*th, sqe.len, sqe.offset);
        default:
            return abi::kErrNotImpl;
    }
}

int32_t handle_chdir(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    kern::String raw;
    const int32_t cerr = copy_user_path(static_cast<hal::VirtAddr>(sqe.addr), sqe.len, raw);
    if (cerr != abi::kErrOk) {
        if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kChdir)) {
            release_pending_path_shm(t);
            t->pending_ipc_done = false;
            t->pending_ipc_op = 0;
        }
        return cerr;
    }
    kern::String cand_str;
    if (!resolve_cwd_path(t, raw.c_str(), raw.size(), cand_str)) {
        if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kChdir)) {
            release_pending_path_shm(t);
            t->pending_ipc_done = false;
            t->pending_ipc_op = 0;
        }
        return abi::kErrInval;
    }
    if (cand_str.size() > 1 && cand_str[cand_str.size() - 1] == '/') {
        cand_str.set_size(cand_str.size() - 1);
    }
    const char* cand = cand_str.c_str();
    const size_t cand_len = cand_str.size();

    auto commit_cwd = [&]() -> int32_t {
        return process_of(t).cwd.assign(cand, cand_len) ? abi::kErrOk : abi::kErrNoMem;
    };

    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kChdir)) {
        release_pending_path_shm(t);
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        const int32_t st = t->pending_ipc_status;
        if (st < 0) return st;
        const uint32_t kind = (static_cast<uint32_t>(st) >> 28) & 0xFu;
        if (kind != 2u) return abi::kErrInval;
        return commit_cwd();
    }

    // 1. Built-in kernel virtual directories.
    if (str_eq(cand, cand_len, "/")     || str_eq(cand, cand_len, "/proc") ||
        str_eq(cand, cand_len, "/dev")  || str_eq(cand, cand_len, "/net")  ||
        str_eq(cand, cand_len, "/tmp")  || str_eq(cand, cand_len, "/etc")  ||
        str_eq(cand, cand_len, "/boot") || str_eq(cand, cand_len, "/srv")) {
        return commit_cwd();
    }
    // 2. /proc/<pid> for an active task.
    if (cand_len > 6 && prefix_matches(cand, cand_len, "/proc", 5)) {
        bool all_digits = true;
        uint32_t pid = 0;
        for (size_t i = 6; i < cand_len; ++i) {
            if (cand[i] < '0' || cand[i] > '9') { all_digits = false; break; }
            pid = pid * 10u + static_cast<uint32_t>(cand[i] - '0');
        }
        if (all_digits && find_task_by_id(pid) != nullptr) {
            return commit_cwd();
        }
    }
    // 3. Exact prefix service mountpoints (e.g. /ext2, /fat, /dev/pts, /net/tcp) or namespace binds.
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && g_services[i].is_prefix &&
            str_eq(cand, cand_len, g_services[i].path.data())) {
            return commit_cwd();
        }
    }
    if (g_namespaces.size() != 0 && (g_namespaces[process_of(t).ns].find(cand, cand_len) ||
                                     (!g_namespaces[process_of(t).ns].isolated && g_namespaces[0].find(cand, cand_len)))) {
        return commit_cwd();
    }
    // 4. Subdirectory inside a prefix-mounted server (e.g. /ext2/bin): validate via kStat IPC.
    int32_t best_svc = -1;
    size_t best_len = 0;
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && g_services[i].is_prefix &&
            g_services[i].path.size() > best_len &&
            prefix_matches(cand, cand_len, g_services[i].path.data(), g_services[i].path.size())) {
            best_svc = static_cast<int32_t>(i);
            best_len = g_services[i].path.size();
        }
    }
    if (best_svc >= 0) {
        ServiceEndpoint& svc = g_services[best_svc];
        if (!svc.room()) {
            return wait_service_space(t, static_cast<uint32_t>(best_svc), abi::OpCode::kChdir, should_resched);
        }
        const char* sub = cand + best_len + 1;
        const size_t sub_len = cand_len - best_len - 1;
        abi::IpcMsg& msg = svc.at(svc.tail);
        msg = abi::IpcMsg{};
        msg.req_id = new_req_id();
        msg.client_id = t->pid;
        msg.client_uid = t->uid;
        msg.client_gid = t->gid;
        msg.op = static_cast<uint32_t>(abi::OpCode::kStat);
        msg.file_offset = 0;
        msg.fid = 0;
        if (!fill_ipc_path(t, svc, msg, sub, sub_len)) {
            return abi::kErrNoMem;
        }
        ++svc.tail;
        wake_service_waiters(static_cast<uint32_t>(best_svc));
        t->set_state(TaskState::kBlocked);
        t->blocked_svc_idx = -1;
        t->blocked_req_id = msg.req_id;
        t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
        t->blocked_needs_reply = true;
        await_reply(*t);
        t->pending_ipc_done = false;
        t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kChdir);
        *should_resched = true;
        return abi::kErrAgain;
    }
    return abi::kErrNoEnt;
}

int32_t handle_sleep(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->sleep_until == 0) {
        arm_sleep(*t, sqe, sqe.op_flags);
    }
    if (has_passed(t->sleep_until)) {
        t->sleep_until = 0;
        return abi::kErrOk;
    }
    note_sleep(*t);
    t->set_state(TaskState::kBlocked);
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t handle_sleep_abs(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const uint64_t deadline = sqe.aux[0];
    if (deadline == 0) return abi::kErrOk;
    if (t->sleep_until == 0) {
        if (has_passed(deadline)) return abi::kErrOk;
        t->sleep_until = deadline;
        t->sleep_call = TimedCall::of(sqe);
        t->sleep_lazy = false;
    }
    if (has_passed(t->sleep_until)) {
        t->sleep_until = 0;
        return abi::kErrOk;
    }
    note_sleep(*t);
    t->set_state(TaskState::kBlocked);
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t handle_wait(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const uint32_t target_id = sqe.handle;
    const auto tell_signal = [&](const Task& c) {
        return sqe.aux[1] == 0 || copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[1]), &c.exit_signal, sizeof(c.exit_signal));
    };
    auto can_wait = [&](const Task& c) -> bool {
        return ((t->caps & kCapSuper) != 0) || (c.parent_tid == t->pid) || (c.uid == t->uid);
    };
    if (target_id == 0) {
        // Any exited child or authorized task: returns its id, the exit code goes to aux[0].
        const bool children = (sqe.op_flags & abi::kWaitChildren) != 0;
        auto wanted = [&](const Task& c) { return !c.is_thread && c.pid != t->pid && (children ? c.parent_tid == t->pid : can_wait(c)); };
        for (uint32_t i : tasks_in(TaskState::kExited)) {
            Task& c = g_tasks[i];
            if (c.running_on_cpu != -1 || !wanted(c)) continue;
            const uint32_t tid = c.id, code = c.exit_code;
            if (sqe.aux[0] != 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &code, sizeof(code))) return abi::kErrPerm;
            if (!tell_signal(c)) return abi::kErrPerm;
            process_of(t).child_cpu_ticks += c.cpu_ticks + c.child_cpu_ticks;
            reap_task(c);
            return static_cast<int32_t>(tid);
        }
        if (children) {
            bool any = false;
            for (size_t i = 0; i < g_task_count && !any; ++i) any = g_tasks[i].state != TaskState::kUnused && wanted(g_tasks[i]);
            if (!any) return abi::kErrNoEnt;
        }
        if ((sqe.op_flags & abi::kWaitNoHang) != 0u) return abi::kErrAgain;
        t->wait_on(children ? WaitOn::kChild : WaitOn::kTask, children ? t->pid : 0u);
        t->blocked_wait_tid = 0;
        *should_resched = true;
        return abi::kErrAgain;
    }
    Task* child = find_task_by_id(target_id);
    if (!child || child->is_thread || child->pid == t->pid) { // threads are joined with a futex
        return abi::kErrInval;
    }
    if (!can_wait(*child)) {
        return abi::kErrPerm;
    }
    if (is_over(*child)) {
        const int32_t code = static_cast<int32_t>(child->exit_code);
        const uint32_t ticks = child->cpu_ticks + child->child_cpu_ticks;
        if ((sqe.op_flags & abi::kWaitCpuTicks) &&
            !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ticks, sizeof(ticks))) {
            return abi::kErrPerm;
        }
        if (!tell_signal(*child)) return abi::kErrPerm;
        process_of(t).child_cpu_ticks += ticks;
        reap_task(*child);
        return code;
    }
    if ((sqe.op_flags & abi::kWaitNoHang) != 0u) {
        return abi::kErrAgain; // Non-blocking WNOHANG poll
    }
    t->wait_on(WaitOn::kTask, target_id);
    t->blocked_wait_tid = static_cast<int32_t>(target_id);
    *should_resched = true;
    return abi::kErrAgain;
}

bool vma_range_overlaps(const Task* t, hal::VirtAddr start, hal::VirtAddr end) {
    return process_of(t).vm.overlaps(start, end, g_boot->page_size);
}

// First fit: the lowest VA at or above start_va where reserve_bytes are free in t's address space.
// Each step skips past one conflicting mapping, so the search always terminates.
bool find_free_va_range(const Task* t, hal::VirtAddr start_va, size_t reserve_bytes,
                        hal::VirtAddr guard_limit, hal::VirtAddr* out_va) {
    const uint32_t page_sz = g_boot->page_size;
    if (reserve_bytes == 0) return false;
    const Task& m = process_of(t);
    hal::VirtAddr va = (start_va + page_sz - 1u) & ~static_cast<hal::VirtAddr>(page_sz - 1u);
    if (va < start_va) return false;
    for (;;) {
        if (va + reserve_bytes < va || va + reserve_bytes > guard_limit) return false;
        hal::VirtAddr next = 0;
        if (!va_range_conflict(m, va, static_cast<hal::VirtAddr>(reserve_bytes), &next)) {
            *out_va = va;
            return true;
        }
        next = (next + page_sz - 1u) & ~static_cast<hal::VirtAddr>(page_sz - 1u);
        if (next <= va) return false;
        va = next;
    }
}

int32_t handle_map(Task* t, const abi::Sqe& sqe) {
    const uint32_t page_sz = g_boot->page_size;
    const bool use_vma = (g_hal->aspace_query_page != nullptr);
    const uint64_t max_map_len = static_cast<uint64_t>(g_boot->user_vsize);
    if (sqe.len == 0 || sqe.len > max_map_len) {
        return abi::kErrInval;
    }
    // Enforce W^X on requested page protections (default prot bits == 0 -> R|W).
    const bool is_shared = (sqe.op_flags & abi::kMapShared) != 0;
    const bool is_file = (sqe.op_flags & abi::kMapFile) != 0;
    const bool is_guard = (sqe.op_flags & abi::kMapGuard) != 0;
    const bool is_lazy = (sqe.op_flags & abi::kMapLazy) != 0 && (!is_file || use_vma) && !is_shared;
    const uint32_t prot_bits = sqe.op_flags & (abi::kProtRead | abi::kProtWrite | abi::kProtExec);
    uint32_t map_flags = hal::kMapRead | hal::kMapWrite;
    if (prot_bits != 0) {
        if ((prot_bits & abi::kProtWrite) && (prot_bits & abi::kProtExec)) {
            return abi::kErrPerm;
        }
        map_flags = 0;
        if (prot_bits & abi::kProtRead)  map_flags |= hal::kMapRead;
        if (prot_bits & abi::kProtWrite) map_flags |= hal::kMapWrite;
        if (prot_bits & abi::kProtExec)  map_flags |= hal::kMapExec;
        if (map_flags == 0) {
            return abi::kErrInval;
        }
    }
    const hal::BootModule* file_mod = nullptr;
    uint32_t file_mod_idx = 0xFFFFFFFFu;
    uint32_t file_svc_fd = kern::Vma::kNoFd;
    size_t file_off = 0;
    if (is_file) {
        if (!process_of(t).fds.open(sqe.handle)) {
            return abi::kErrBadFd;
        }
        if (process_of(t).fds[sqe.handle].kind == FdKind::kBootElf) {
            const uint32_t mi = process_of(t).fds[sqe.handle].service_idx;
            if (mi >= g_boot->module_count) return abi::kErrBadFd;
            file_mod = &g_boot->modules[mi];
            file_mod_idx = mi;
            file_off = static_cast<size_t>(sqe.aux[1]);
        } else if (use_vma && process_of(t).fds[sqe.handle].kind == FdKind::kService) {
            file_svc_fd = sqe.handle;
            file_off = static_cast<size_t>(sqe.aux[1]);
        } else {
            return abi::kErrBadFd;
        }
    }
    const uint32_t page_shift = static_cast<uint32_t>(__builtin_ctz(page_sz));
    const uint64_t num_pages64 = (static_cast<uint64_t>(sqe.len) + page_sz - 1ULL) >> page_shift;
    const uint64_t map_bytes64 = num_pages64 << page_shift;
    const uint64_t reserve_bytes64 = map_bytes64 + (is_guard ? page_sz : 0ULL);
    if (num_pages64 == 0 || reserve_bytes64 < map_bytes64 || reserve_bytes64 > g_boot->user_vsize) {
        return abi::kErrInval;
    }
    const size_t num_pages = static_cast<size_t>(num_pages64);
    if (!is_lazy && !may_take(t, num_pages)) return abi::kErrNoMem;
    const size_t reserve_pages = num_pages + (is_guard ? 1u : 0u);
    const size_t map_bytes = static_cast<size_t>(map_bytes64);
    const size_t reserve_bytes = static_cast<size_t>(reserve_bytes64);
    // Reserve top 16 pages for stack growth + 1 unmapped guard page below it.
    const hal::VirtAddr guard_limit = user_mmap_limit();
    hal::VirtAddr base_va = static_cast<hal::VirtAddr>(sqe.addr);
    Task& m = process_of(t);
    if (base_va == 0) {
        const hal::VirtAddr lo = m.vm.mmap_base ? m.vm.mmap_base : default_mmap_base();
        if (!find_free_va_range(t, lo, reserve_bytes, guard_limit, &base_va)) {
            return abi::kErrNoMem;
        }
    } else {
        if ((base_va & (page_sz - 1u)) != 0 ||
            base_va < g_boot->user_vbase ||
            base_va + reserve_bytes < base_va ||
            base_va + reserve_bytes > guard_limit) {
            return abi::kErrInval;
        }
        if (use_vma && vma_range_overlaps(t, base_va, base_va + reserve_bytes)) {
            return abi::kErrInval;
        }
        if (task_va_range_busy(t, base_va, reserve_pages)) {
            return abi::kErrExists;
        }
    }

    if (use_vma) {
        // Reserve the list slot first so the insert below cannot fail after the pages are mapped.
        if (!m.vm.vmas.reserve(m.vm.vmas.size() + 1u)) return abi::kErrNoMem;
        uint8_t vflags = static_cast<uint8_t>(map_flags);
        if (is_shared) vflags |= kPageFlagShared;
        if (is_lazy)   vflags |= kPageFlagLazy;
        if (!is_lazy) {
            for (size_t i = 0; i < num_pages; ++i) {
                const hal::PhysAddr pa = g_pmm.alloc_page(kern::PageUse::kUser);
                if (pa == 0) {
                    for (size_t j = 0; j < i; ++j) {
                        hal::PhysAddr rpa = 0;
                        if (g_hal->aspace_query_page(t->aspace, base_va + j * page_sz, &rpa, nullptr) && rpa != 0) {
                            g_hal->aspace_map_page(t->aspace, base_va + j * page_sz, 0, 0);
                            g_pmm.free_page(rpa);
                        }
                    }
                    return abi::kErrNoMem;
                }
                g_hal->phys_zero(pa, page_sz);
                if (file_mod != nullptr) {
                    const size_t off = file_off + i * page_sz;
                    if (off < file_mod->size) {
                        size_t copy_n = file_mod->size - off;
                        if (copy_n > page_sz) copy_n = page_sz;
                        g_hal->phys_write(pa, file_mod->data + off, copy_n);
                    }
                }
                if (!map_filled_page(t->aspace, base_va + i * page_sz, pa, map_flags)) {
                    g_pmm.free_page(pa);
                    for (size_t j = 0; j < i; ++j) {
                        hal::PhysAddr rpa = 0;
                        if (g_hal->aspace_query_page(t->aspace, base_va + j * page_sz, &rpa, nullptr) && rpa != 0) {
                            g_hal->aspace_map_page(t->aspace, base_va + j * page_sz, 0, 0);
                            g_pmm.free_page(rpa);
                        }
                    }
                    return abi::kErrNoMem;
                }
            }
        }
        m.vm.insert(Vma{is_file ? VmaKind::kFile : VmaKind::kAnon, vflags, static_cast<uint8_t>(is_guard ? 1u : 0u),
                        file_svc_fd, static_cast<uint32_t>(file_off), file_mod_idx, base_va,
                        static_cast<hal::VirtAddr>(base_va + map_bytes)}, page_sz);
    } else {
        kern::PageArray& owned = m.owned;
        if (!owned.reserve(g_pmm, owned.size() + num_pages)) {
            return abi::kErrNoMem;
        }
        const size_t base_owned = owned.size();
        auto rollback_owned = [&](size_t count) {
            for (size_t j = 0; j < count; ++j) {
                const size_t idx = base_owned + j;
                if (owned[idx].pa != 0) {
                    g_hal->aspace_map_page(t->aspace, owned[idx].va, 0, 0);
                    g_pmm.free_page(owned[idx].pa);
                }
            }
            owned.truncate(base_owned);
        };
        for (size_t i = 0; i < num_pages; ++i) {
            if (is_lazy) {
                owned.push(g_pmm, 0, base_va + i * page_sz, static_cast<uint8_t>(map_flags | kPageFlagLazy));
                continue;
            }
            const hal::PhysAddr pa = g_pmm.alloc_page(kern::PageUse::kUser);
            if (pa == 0) {
                rollback_owned(i);
                return abi::kErrNoMem;
            }
            g_hal->phys_zero(pa, page_sz);
            if (file_mod != nullptr) {
                const size_t off = file_off + i * page_sz;
                if (off < file_mod->size) {
                    size_t copy_n = file_mod->size - off;
                    if (copy_n > page_sz) copy_n = page_sz;
                    g_hal->phys_write(pa, file_mod->data + off, copy_n);
                }
            }
            if (!map_filled_page(t->aspace, base_va + i * page_sz, pa, map_flags)) {
                g_pmm.free_page(pa);
                rollback_owned(i);
                return abi::kErrInval;
            }
            owned.push(g_pmm, pa, base_va + i * page_sz,
                       static_cast<uint8_t>(map_flags | (is_shared ? kPageFlagShared : 0u)));
        }
    }
    if (sqe.aux[0] != 0) {
        const uint64_t va64 = static_cast<uint64_t>(base_va);
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &va64, sizeof(va64))) {
            return abi::kErrPerm;
        }
    }
    return abi::kErrOk;
}

int32_t handle_unmap(Task* t, const abi::Sqe& sqe) {
    const uint32_t page_sz = g_boot->page_size;
    if (sqe.len == 0 || (sqe.addr & (page_sz - 1u)) != 0) {
        return abi::kErrInval;
    }
    const uint64_t aligned_len64 = (static_cast<uint64_t>(sqe.len) + page_sz - 1ULL) & ~(static_cast<uint64_t>(page_sz) - 1ULL);
    if (aligned_len64 == 0 || aligned_len64 > g_boot->user_vsize) {
        return abi::kErrInval;
    }
    const hal::VirtAddr start_va = static_cast<hal::VirtAddr>(sqe.addr);
    const size_t aligned_len = static_cast<size_t>(aligned_len64);
    if (start_va + aligned_len < start_va) {
        return abi::kErrInval;
    }
    const hal::VirtAddr end_va = start_va + aligned_len;
    invalidate_pinned_rings(process_of(t), start_va, end_va);
    hal::PhysAddr defer_free[64];
    size_t defer_n = 0;
    bool shot_down = false;
    auto flush_deferred = [&]() {
        if (defer_n == 0) return;
        tlb_shootdown_broadcast(t->aspace);
        shot_down = true;
        for (size_t d = 0; d < defer_n; ++d) g_pmm.free_page(defer_free[d]);
        defer_n = 0;
    };
    size_t freed = 0;
    Task& m = process_of(t);
    if (g_hal->aspace_query_page != nullptr) {
        kern::Vec<Vma>& vmas = m.vm.vmas;
        size_t i = m.vm.first_end_above(start_va);
        while (i < vmas.size() && vmas[i].start < end_va) {
            const Vma v = vmas[i];
            const hal::VirtAddr lo = (start_va > v.start) ? start_va : v.start;
            const hal::VirtAddr hi = (end_va < v.end) ? end_va : v.end;
            if (lo > v.start && hi < v.end) {
                // Split around the hole [lo, hi): the right part keeps the guard page.
                Vma right = v;
                right.start = hi;
                if (right.kind == VmaKind::kFile) right.file_off += static_cast<uint32_t>(hi - v.start);
                if (!vmas.insert(i + 1u, right)) {
                    flush_deferred();
                    if (freed > 0 && !shot_down) tlb_shootdown_broadcast(t->aspace);
                    return abi::kErrNoMem;
                }
                vmas[i].end = lo;
                vmas[i].has_guard = 0;
            }
            for (hal::VirtAddr va = lo; va < hi; va += page_sz) {
                hal::PhysAddr pa = 0;
                if (g_hal->aspace_query_page(t->aspace, va, &pa, nullptr) && pa != 0) {
                    g_hal->aspace_map_page(t->aspace, va, 0, 0);
                    if (defer_n == 64) flush_deferred();
                    defer_free[defer_n++] = pa;
                }
                ++freed;
            }
            if (lo == v.start && hi == v.end) {
                vmas.erase(i);
                continue;
            }
            if (lo == v.start) {
                if (v.kind == VmaKind::kFile) vmas[i].file_off += static_cast<uint32_t>(hi - v.start);
                vmas[i].start = hi;
            } else if (hi == v.end) {
                vmas[i].end = lo;
                vmas[i].has_guard = 0;
            }
            ++i;
        }
    }
    kern::PageArray& owned = m.owned;
    size_t kept = 0;
    for (size_t i = 0; i < owned.size(); ++i) {
        const kern::PageEntry e = owned[i];
        const bool is_lazy = (e.pa == 0 && (e.flags & kPageFlagLazy) != 0);
        if ((e.pa != 0 || is_lazy) && e.va >= start_va && e.va < end_va) {
            if (e.pa != 0) {
                g_hal->aspace_map_page(t->aspace, e.va, 0, 0);
                if (defer_n == 64) flush_deferred();
                defer_free[defer_n++] = e.pa;
            }
            ++freed;
            continue;
        }
        if (e.pa != 0 || e.va != 0) owned[kept++] = e;
    }
    owned.truncate(kept);
    flush_deferred();
    if (freed > 0) {
        if (!shot_down) tlb_shootdown_broadcast(t->aspace);
        return abi::kErrOk;
    }
    return abi::kErrInval;
}

int32_t handle_protect(Task* t, const abi::Sqe& sqe) {
    const uint32_t page_sz = g_boot->page_size;
    if (sqe.len == 0 || (sqe.addr & (page_sz - 1u)) != 0) {
        return abi::kErrInval;
    }
    if ((sqe.op_flags & abi::kProtWrite) && (sqe.op_flags & abi::kProtExec)) {
        return abi::kErrPerm;
    }
    uint32_t map_flags = 0;
    if (sqe.op_flags & abi::kProtRead)  map_flags |= hal::kMapRead;
    if (sqe.op_flags & abi::kProtWrite) map_flags |= hal::kMapWrite;
    if (sqe.op_flags & abi::kProtExec)  map_flags |= hal::kMapExec;
    const size_t aligned_len = (static_cast<size_t>(sqe.len) + page_sz - 1u) & ~(static_cast<size_t>(page_sz) - 1u);
    const hal::VirtAddr start_va = static_cast<hal::VirtAddr>(sqe.addr);
    if (aligned_len == 0 || start_va + aligned_len < start_va) {
        return abi::kErrInval;
    }
    const hal::VirtAddr end_va = start_va + aligned_len;
    Task& m = process_of(t);
    if (map_flags == 0) { // only pages that were not touched yet can become inaccessible
        for (hal::VirtAddr va = start_va; va < end_va; va += page_sz) {
            const kern::Vma* v = m.vm.find(va);
            hal::PhysAddr pa = 0;
            if (!g_hal->aspace_query_page || !v || (v->flags & kPageFlagLazy) == 0 ||
                (g_hal->aspace_query_page(t->aspace, va, &pa, nullptr) && pa != 0)) return abi::kErrInval;
        }
    }
    invalidate_pinned_rings(m, start_va, end_va);
    ++m.page_changes;
    size_t updated = 0;
    if (g_hal->aspace_query_page != nullptr) {
        kern::Vec<Vma>& vmas = m.vm.vmas;
        size_t i = m.vm.first_end_above(start_va);
        while (i < vmas.size() && vmas[i].start < end_va) {
            // Split at the range boundaries so the new protection covers whole VMAs.
            const hal::VirtAddr cut = (vmas[i].start < start_va) ? start_va : (vmas[i].end > end_va ? end_va : 0);
            if (cut != 0) {
                Vma right = vmas[i];
                right.start = cut;
                if (right.kind == VmaKind::kFile) right.file_off += static_cast<uint32_t>(cut - vmas[i].start);
                if (!vmas.insert(i + 1u, right)) {
                    if (updated > 0) tlb_shootdown_broadcast(t->aspace);
                    return abi::kErrNoMem;
                }
                vmas[i].end = cut;
                vmas[i].has_guard = 0;
                if (cut == start_va) {
                    ++i;
                    continue;
                }
            }
            Vma& v = vmas[i];
            const hal::VirtAddr lo = v.start, hi = v.end;
            const bool is_shared = (v.flags & kPageFlagShared) != 0;
            const bool is_cow = !is_shared && ((v.flags & kPageFlagCow) != 0);
            const uint32_t hw_flags = is_cow ? (map_flags & ~hal::kMapWrite) : map_flags;
            bool any_pg_cow = is_cow;
            for (hal::VirtAddr va = lo; va < hi; va += page_sz) {
                hal::PhysAddr pa = 0;
                if (g_hal->aspace_query_page(t->aspace, va, &pa, nullptr) && pa != 0) {
                    const bool pg_cow = is_cow || (!is_shared && g_pmm.ref_count(pa) > 1);
                    if (pg_cow) any_pg_cow = true;
                    const uint32_t pflags = pg_cow ? (map_flags & ~hal::kMapWrite) : hw_flags;
                    if (!map_filled_page(t->aspace, va, pa, pflags)) return abi::kErrInval;
                }
                ++updated;
            }
            uint8_t nf = static_cast<uint8_t>(map_flags);
            if (is_shared) nf |= kPageFlagShared;
            if (v.flags & kPageFlagLazy) nf |= kPageFlagLazy;
            if (any_pg_cow && (map_flags & hal::kMapWrite) != 0) nf |= kPageFlagCow;
            v.flags = nf;
            ++i;
        }
    }
    kern::PageArray& owned = m.owned;
    for (size_t i = 0; i < owned.size(); ++i) {
        if (owned[i].pa != 0 && owned[i].va >= start_va && owned[i].va < end_va) {
            const uint8_t cur_flags = owned[i].flags;
            const bool is_shared = (cur_flags & kPageFlagShared) != 0;
            const bool is_cow = !is_shared && (((cur_flags & kPageFlagCow) != 0) ||
                                               (g_pmm.ref_count(owned[i].pa) > 1));
            const uint32_t hw_flags = is_cow ? (map_flags & ~hal::kMapWrite) : map_flags;
            if (!map_filled_page(t->aspace, owned[i].va, owned[i].pa, hw_flags)) {
                return abi::kErrInval;
            }
            uint8_t new_flags = static_cast<uint8_t>(map_flags);
            if (is_shared) new_flags |= kPageFlagShared;
            if (is_cow && (map_flags & hal::kMapWrite) != 0) new_flags |= kPageFlagCow;
            owned[i].flags = new_flags;
            ++updated;
        }
    }
    if (updated > 0) {
        tlb_shootdown_broadcast(t->aspace);
        return abi::kErrOk;
    }
    return abi::kErrInval;
}

int32_t handle_remap(Task* t, const abi::Sqe& sqe) {
    if (!g_hal->aspace_query_page) return abi::kErrInval;
    const uint32_t page_sz = g_boot->page_size;
    if (sqe.len == 0 || sqe.aux[0] == 0 || (sqe.addr & (page_sz - 1u)) != 0) return abi::kErrInval;
    const uint64_t old_bytes64 = (static_cast<uint64_t>(sqe.len) + page_sz - 1ULL) & ~(static_cast<uint64_t>(page_sz) - 1ULL);
    const uint64_t new_bytes64 = (static_cast<uint64_t>(sqe.aux[0]) + page_sz - 1ULL) & ~(static_cast<uint64_t>(page_sz) - 1ULL);
    if (old_bytes64 == 0 || new_bytes64 == 0 || old_bytes64 > g_boot->user_vsize || new_bytes64 > 64ULL * 1024 * 1024) {
        return abi::kErrInval;
    }
    const size_t old_bytes = static_cast<size_t>(old_bytes64);
    const size_t new_bytes = static_cast<size_t>(new_bytes64);

    const hal::VirtAddr old_va = static_cast<hal::VirtAddr>(sqe.addr);
    kern::VmMap& vm = process_of(t).vm;
    Vma* v = vm.find(old_va);
    if (!v || v->start != old_va || static_cast<size_t>(v->end - v->start) != old_bytes) return abi::kErrInval;

    // In-place shrink: free tail pages directly without moving the VMA
    if (new_bytes <= old_bytes) {
        if (new_bytes < old_bytes) {
            invalidate_pinned_rings(process_of(t), old_va + new_bytes, old_va + old_bytes);
        }
        hal::PhysAddr defer_free[64];
        size_t defer_n = 0;
        bool shot_down = false;
        auto flush_deferred = [&]() {
            if (defer_n == 0) return;
            tlb_shootdown_broadcast(t->aspace);
            shot_down = true;
            for (size_t d = 0; d < defer_n; ++d) g_pmm.free_page(defer_free[d]);
            defer_n = 0;
        };
        for (hal::VirtAddr va = old_va + new_bytes; va < old_va + old_bytes; va += page_sz) {
            hal::PhysAddr pa = 0;
            if (g_hal->aspace_query_page(t->aspace, va, &pa, nullptr) && pa != 0) {
                g_hal->aspace_map_page(t->aspace, va, 0, 0);
                if (defer_n == 64) flush_deferred();
                defer_free[defer_n++] = pa;
            }
        }
        v->end = old_va + new_bytes;
        flush_deferred();
        if (new_bytes < old_bytes && !shot_down) {
            tlb_shootdown_broadcast(t->aspace);
        }
        if (sqe.aux[1] != 0) {
            const uint64_t va64 = static_cast<uint64_t>(old_va);
            if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[1]), &va64, sizeof(va64))) return abi::kErrPerm;
        }
        return abi::kErrOk;
    }

    const hal::VirtAddr guard_limit = user_mmap_limit();
    const size_t reserve_bytes = new_bytes + (v->has_guard ? page_sz : 0u);
    if (reserve_bytes < new_bytes) return abi::kErrInval;
    // Grow in place when the range behind the VMA (and its guard page) is free.
    const hal::VirtAddr tail = v->end + (v->has_guard ? page_sz : 0u);
    const hal::VirtAddr new_ext_end = old_va + reserve_bytes;
    hal::VirtAddr conflict_end = 0;
    if (new_ext_end > old_va && new_ext_end <= guard_limit &&
        !va_range_conflict(process_of(t), tail, new_ext_end - tail, &conflict_end)) {
        v->end = old_va + new_bytes;
        v->flags |= kPageFlagLazy;
        if (sqe.aux[1] != 0) {
            const uint64_t va64 = static_cast<uint64_t>(old_va);
            if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[1]), &va64, sizeof(va64))) return abi::kErrPerm;
        }
        return abi::kErrOk;
    }

    // Otherwise relocate zero-copy to a fresh VA range (preserving all resident physical frames).
    hal::VirtAddr new_va = 0;
    if (!find_free_va_range(t, vm.mmap_base ? vm.mmap_base : default_mmap_base(), reserve_bytes, guard_limit, &new_va)) {
        return abi::kErrNoMem;
    }

    for (size_t off = 0; off < old_bytes; off += page_sz) {
        hal::PhysAddr pa = 0;
        uint32_t hw_flags = 0;
        if (g_hal->aspace_query_page(t->aspace, old_va + off, &pa, &hw_flags) && pa != 0) {
            if (!g_hal->aspace_map_page(t->aspace, new_va + off, pa, hw_flags)) {
                // Roll back any pages already moved
                for (size_t r = 0; r < off; r += page_sz) {
                    hal::PhysAddr rpa = 0;
                    if (g_hal->aspace_query_page(t->aspace, new_va + r, &rpa, nullptr) && rpa != 0) {
                        g_hal->aspace_map_page(t->aspace, new_va + r, 0, 0);
                    }
                }
                return abi::kErrNoMem;
            }
        }
    }
    invalidate_pinned_rings(process_of(t), old_va, old_va + old_bytes);
    for (size_t off = 0; off < old_bytes; off += page_sz) {
        g_hal->aspace_map_page(t->aspace, old_va + off, 0, 0);
    }
    // Re-insert at the new position to keep the list sorted; erasing first frees the slot.
    Vma moved = *v;
    vm.vmas.erase(static_cast<size_t>(v - vm.vmas.begin()));
    moved.start = new_va;
    moved.end   = new_va + new_bytes;
    moved.flags |= kPageFlagLazy; // Grown tail pages fault in on demand
    vm.insert(moved, page_sz);
    tlb_shootdown_broadcast(t->aspace);
    if (sqe.aux[1] != 0) {
        const uint64_t va64 = static_cast<uint64_t>(new_va);
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[1]), &va64, sizeof(va64))) return abi::kErrPerm;
    }
    return abi::kErrOk;
}

int32_t handle_advise(Task* t, const abi::Sqe& sqe) {
    if (!g_hal->aspace_query_page) return abi::kErrOk;
    const uint32_t page_sz = g_boot->page_size;
    if (sqe.len == 0 || (sqe.addr & (page_sz - 1u)) != 0) return abi::kErrInval;
    const uint64_t aligned_len64 = (static_cast<uint64_t>(sqe.len) + page_sz - 1ULL) & ~(static_cast<uint64_t>(page_sz) - 1ULL);
    if (aligned_len64 == 0 || aligned_len64 > g_boot->user_vsize) return abi::kErrInval;
    const hal::VirtAddr start_va = static_cast<hal::VirtAddr>(sqe.addr);
    const size_t aligned_len = static_cast<size_t>(aligned_len64);
    if (start_va + aligned_len < start_va) return abi::kErrInval;
    const hal::VirtAddr end_va = start_va + aligned_len;
    kern::VmMap& vm = process_of(t).vm;

    if (sqe.op_flags == abi::kAdvDontNeed) {
        invalidate_pinned_rings(process_of(t), start_va, end_va);
        hal::PhysAddr defer_free[64];
        size_t defer_n = 0;
        bool shot_down = false;
        auto flush_deferred = [&]() {
            if (defer_n == 0) return;
            tlb_shootdown_broadcast(t->aspace);
            shot_down = true;
            for (size_t d = 0; d < defer_n; ++d) g_pmm.free_page(defer_free[d]);
            defer_n = 0;
        };
        for (size_t i = vm.first_end_above(start_va); i < vm.vmas.size() && vm.vmas[i].start < end_va; ++i) {
            Vma& v = vm.vmas[i];
            if (v.kind != VmaKind::kAnon || (v.flags & kPageFlagShared) != 0) continue;
            const hal::VirtAddr lo = (start_va > v.start) ? start_va : v.start;
            const hal::VirtAddr hi = (end_va < v.end) ? end_va : v.end;
            for (hal::VirtAddr va = lo; va < hi; va += page_sz) {
                hal::PhysAddr pa = 0;
                if (g_hal->aspace_query_page(t->aspace, va, &pa, nullptr) && pa != 0) {
                    g_hal->aspace_map_page(t->aspace, va, 0, 0);
                    if (defer_n == 64) flush_deferred();
                    defer_free[defer_n++] = pa;
                }
            }
            v.flags |= kPageFlagLazy;
        }
        flush_deferred();
        if (!shot_down) tlb_shootdown_broadcast(t->aspace);
        return abi::kErrOk;
    }
    if (sqe.op_flags == abi::kAdvWillNeed) {
        for (size_t i = vm.first_end_above(start_va); i < vm.vmas.size() && vm.vmas[i].start < end_va; ++i) {
            Vma& v = vm.vmas[i];
                        const hal::VirtAddr lo = (start_va > v.start) ? start_va : v.start;
            const hal::VirtAddr hi = (end_va < v.end) ? end_va : v.end;
            const uint32_t mflags = static_cast<uint32_t>(v.flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec));
            for (hal::VirtAddr va = lo; va < hi; va += page_sz) {
                if (!g_hal->aspace_query_page(t->aspace, va, nullptr, nullptr)) {
                    const hal::PhysAddr pa = g_pmm.alloc_page(kern::PageUse::kUser);
                    if (pa == 0) return abi::kErrNoMem;
                    g_hal->phys_zero(pa, page_sz);
                    if (v.kind == VmaKind::kFile && v.mod_idx < g_boot->module_count) {
                        const hal::BootModule& m = g_boot->modules[v.mod_idx];
                        const size_t off = v.file_off + static_cast<size_t>(va - v.start);
                        if (off < m.size) {
                            size_t cn = m.size - off;
                            if (cn > page_sz) cn = page_sz;
                            g_hal->phys_write(pa, m.data + off, cn);
                        }
                    }
                    if (!map_filled_page(t->aspace, va, pa, mflags)) {
                        g_pmm.free_page(pa);
                        return abi::kErrNoMem;
                    }
                }
            }
        }
        return abi::kErrOk;
    }
    if (sqe.op_flags == abi::kAdvSync) {
        for (size_t i = vm.first_end_above(start_va); i < vm.vmas.size() && vm.vmas[i].start < end_va; ++i) {
            Vma& v = vm.vmas[i];
            if (v.kind != VmaKind::kFile) continue;
            if (v.svc_fd != kern::Vma::kNoFd && (v.flags & kPageFlagShared) != 0) {
                const hal::VirtAddr eff_start = (start_va > v.start) ? start_va : v.start;
                const uint32_t rel_off = v.file_off + static_cast<uint32_t>(eff_start - v.start);
                if (sqe.aux[0] != 0) {
                    const uint64_t meta = (static_cast<uint64_t>(v.svc_fd) << 32) | static_cast<uint64_t>(rel_off);
                    if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &meta, sizeof(meta))) {
                        return abi::kErrPerm;
                    }
                }
                return static_cast<int32_t>(v.svc_fd);
            }
            return abi::kErrOk;
        }
        return abi::kErrInval;
    }
    return abi::kErrInval;
}

int32_t handle_thread_spawn(Task* parent, const abi::Sqe& sqe) {
    const hal::VirtAddr entry = static_cast<hal::VirtAddr>(sqe.addr);
    const hal::VirtAddr stack_top = static_cast<hal::VirtAddr>(sqe.aux[0]);
    const hal::Word arg0 = static_cast<hal::Word>(sqe.aux[1]);
    if (entry < g_boot->user_vbase || entry >= g_boot->user_vbase + g_boot->user_vsize ||
        stack_top < g_boot->user_vbase + 64 || stack_top > g_boot->user_vbase + g_boot->user_vsize ||
        (stack_top & 0xFu) != 0) {
        return abi::kErrInval;
    }
    if (parent->ending) return abi::kErrAgain;
    const size_t slot = free_task_slot();
    if (slot == kNoTask) return abi::kErrNoMem;
    const uint32_t id = new_task_id();
    if (sqe.offset != 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.offset), &id, sizeof(id))) return abi::kErrPerm;

    Task& t = g_tasks[slot];
    t.aspace = parent->aspace;
    set_task_id(t, id);
    t.caps = parent->caps;
    t.uid = parent->uid;
    t.gid = parent->gid;
    t.exit_code = 0;
    t.stopped = parent->stopped;
    t.blocked_svc_idx = -1;
    t.blocked_req_id = 0;
    t.blocked_wait_tid = -1;
    t.blocked_irq = -1;
    t.blocked_pipe_idx = -1;
    t.blocked_space_svc1 = 0;
    t.blocked_pipe_dir = 0;
    t.blocked_needs_reply = false;
    t.blocked_deadline = 0;
    t.blocked_xcore = false;
    t.pending_ipc_done = false;
    t.pending_ipc_status = 0;
    t.pending_ipc_svc = 0;
    t.owned.clear(g_pmm);
    t.pinned_ring_va = 0;
    t.pinned_ring_ptr = nullptr;
    release_task_strings(t);
    t.reserve_stdio = parent->reserve_stdio;
    t.pending_path_shm = 0;
    for (size_t i = 0; i < sizeof(t.name); ++i) t.name[i] = parent->name[i];
    t.vm.release();
    t.blocked_req_owner = 0;
    t.cpu_ticks = 0;
    t.child_cpu_ticks = 0;
    t.syscalls = 0;
    t.switches = 0;
    t.nice = parent ? parent->nice : 0;
    t.rt_prio = 0;
    t.time_slice = slice_for(t);
    inherit_affinity(t, parent);
    t.running_on_cpu = -1;
    t.last_cpu = current_cpu();
    t.sleep_until = 0;
    t.alarm_at = 0;
    t.blocked_futex_va = 0;
    t.sleep_until = 0;
    t.alarm_at = 0;
    t.poll_until = 0;
    t.poll_interrupted = false;
    for (size_t s = 0; s < 32; ++s) t.sig_handlers[s] = 0;
    t.sig_stack_top = 0;
    t.pending_sig_mask = 0;
    t.in_signal = false;
    t.is_server = parent->is_server;
    t.code_lo = t.code_hi = 0;
    t.fds.release();
    join_process(t, process_of(parent));
    t.set_state(TaskState::kRunnable);

    g_hal->task_init_context(&t.ctx, entry, call_sp(stack_top), arg0);
    g_hal->ctx_set_tls(&t.ctx, static_cast<hal::Word>(sqe.aux[2]));
    if (t.caps & (abi::kCapConsole | abi::kCapBlk | abi::kCapNet)) {
        g_hal->task_grant_io(&t.ctx);
    }
    kick_idle_cpu_for(slot);
    return static_cast<int32_t>(t.id);
}

int32_t handle_futex_wait(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    FutexKey key{};
    if (!futex_key(t, sqe.addr, &key)) {
        return abi::kErrInval;
    }
    uint32_t cur = 0;
    if (!copy_from_user(&cur, static_cast<hal::VirtAddr>(sqe.addr), sizeof(cur))) {
        return abi::kErrPerm;
    }
    const uint32_t ms = static_cast<uint32_t>(sqe.aux[0]);
    t->sleep_until = 0; // callers look at the word again and do not repeat the call for its result
    if (cur != sqe.op_flags) {
        t->blocked_futex_va = 0;
        return abi::kErrOk;
    }
    if (ms != 0) arm_sleep(*t, sqe, ms);
    note_sleep(*t);
    t->wait_on(WaitOn::kFutex, futex_id(*t, key));
    t->blocked_futex_va = key.va;
    t->blocked_futex_shm = key.shm;
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t handle_futex_wake(Task* t, const abi::Sqe& sqe) {
    FutexKey key{};
    if (!futex_key(t, sqe.addr, &key)) {
        return abi::kErrInval;
    }
    const uint32_t max_wake = sqe.op_flags;
    int32_t woken = 0;
    for_waiters(WaitOn::kFutex, futex_id(*t, key), [&](Task& w) {
        if (w.blocked_futex_va != key.va || w.blocked_futex_shm != key.shm || (key.shm == 0 && w.aspace != t->aspace)) return true;
        w.blocked_futex_va = 0;
        w.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(w.slot);
        ++woken;
        return max_wake == 0 || static_cast<uint32_t>(woken) < max_wake;
    });
    return woken;
}

// Ends the calling thread. Clears and wakes the futex at addr: whoever waits there may then free its stack.
int32_t handle_thread_exit(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (!t->is_thread) return abi::kErrInval;
    const uint32_t zero = 0;
    if (sqe.addr != 0) {
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &zero, sizeof(zero))) return abi::kErrPerm;
        abi::Sqe wake{};
        wake.addr = sqe.addr;
        (void)handle_futex_wake(t, wake);
    }
    stop_thread(*t);
    *should_resched = true;
    return abi::kErrOk;
}

alignas(16) static uint8_t g_fork_page_buf[kern::Pmm::kPageSize];

// The child has one thread, a copy of the caller.
int32_t fork_failed(const char* what, const Task& p) {
    KlogBuf log;
    log.puts("[kern] fork of task #"), log.put_uint(p.id), log.puts(" ("), log.puts(p.name);
    log.puts(") failed at: "), log.puts(what);
    log.puts(", pages="), log.put_uint(static_cast<uint32_t>(p.owned.size()));
    log.puts(" free="), log.put_uint(static_cast<uint32_t>(g_pmm.free_pages())), log.puts("\n");
    klog_emit_unlocked_kern(log);
    return abi::kErrNoMem;
}

int32_t handle_fork(Task* caller, hal::VirtAddr ring_user_addr, Task** forked_child_out) {
    *forked_child_out = nullptr;
    Task* const parent = &process_of(caller);

    const size_t slot = free_task_slot();
    if (slot == kNoTask) return fork_failed("task", *parent);

    const hal::AspaceId aspace = g_hal->aspace_create();
    if (aspace != hal::kInvalidAspace) dev_maps_forget(aspace);
    if (aspace == hal::kInvalidAspace) return fork_failed("address space", *parent);

    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr page_mask = static_cast<hal::VirtAddr>(page_sz - 1);
    const hal::VirtAddr ring_pg0 = ring_user_addr & ~page_mask;
    const hal::VirtAddr ring_pg1 = (ring_user_addr + sizeof(abi::IoRing) - 1) & ~page_mask;
    Task& child = g_tasks[slot];
    invalidate_pinned_rings(*parent, 0, ~hal::VirtAddr{0}); // their pages become copy-on-write
    child.pinned_ring_ptr = nullptr;
    child.pinned_ring_va = 0;
    child.aspace = aspace;
    set_task_id(child, new_task_id());
    child.parent_tid = parent->pid;
    child.caps = parent->caps & ~kCapSuper;
    child.uid = parent->uid;
    child.gid = parent->gid;
    child.fds.release();
    child.exit_code = 0;
    child.stopped = 0;
    child.blocked_svc_idx = -1;
    child.blocked_req_id = 0;
    child.blocked_wait_tid = -1;
    child.blocked_irq = -1;
    child.blocked_pipe_idx = -1;
    child.blocked_space_svc1 = 0;
    child.blocked_pipe_dir = 0;
    child.blocked_needs_reply = false;
    child.blocked_deadline = 0;
    child.blocked_xcore = false;
    child.pending_ipc_done = false;
    child.pending_ipc_status = 0;
    child.pending_ipc_svc = 0;
    child.owned.clear(g_pmm);
    child.vm.clear();
    child.blocked_req_owner = 0;
    for (const kern::ShmRef& r : parent->vm.shms) shm_grant(static_cast<uint32_t>(slot), r.id);
    child.cpu_ticks = 0;
    child.child_cpu_ticks = 0;
    child.switches = 0;
    child.nice = caller->nice;
    child.rt_prio = 0;
    child.time_slice = slice_for(child);
    child.code_lo = parent->code_lo, child.code_hi = parent->code_hi;
    inherit_affinity(child, parent);
    child.running_on_cpu = -1;
    child.last_cpu = current_cpu();
    child.sleep_until = 0;
    child.alarm_at = 0;
    child.poll_until = 0;
    child.poll_interrupted = false;
    for (size_t s = 0; s < 32; ++s) child.sig_handlers[s] = parent->sig_handlers[s];
    child.sig_stack_top = caller->sig_stack_top;
    child.pending_sig_mask = 0;
    child.in_signal = false;
    child.blocked_futex_va = 0;
    child.vm.mmap_base = parent->vm.mmap_base;
    child.is_server = false;
    child.working_at = 0;
    child.is_thread = false;
    child.set_state(TaskState::kUnused);

    if (!child.owned.reserve(g_pmm, parent->owned.size())) {
        reap_task(child);
        return fork_failed("page list", *parent);
    }
    for (size_t i = 0; i < parent->owned.size(); ++i) {
        if (parent->owned[i].pa == 0) {
            if ((parent->owned[i].flags & kPageFlagLazy) != 0) {
                child.owned.push(g_pmm, 0, parent->owned[i].va, parent->owned[i].flags);
            }
            continue;
        }
        const hal::VirtAddr va = parent->owned[i].va;
        const hal::PhysAddr pa = parent->owned[i].pa;
        const bool is_shared = (parent->owned[i].flags & kPageFlagShared) != 0;
        const uint8_t base_flags = static_cast<uint8_t>(parent->owned[i].flags & ~(kPageFlagCow | kPageFlagShared));
        const uint32_t mflags = base_flags != 0
                                    ? static_cast<uint32_t>(base_flags)
                                    : static_cast<uint32_t>(hal::kMapRead | hal::kMapWrite);
#ifdef __sparc__
        // SPARCv9 hardware register-window spills write directly to the user stack at TL=1;
        // eagerly copy stack pages on fork() while keeping all data/heap/BSS pages zero-copy CoW.
        const bool is_ring_page = (va == ring_pg0 || va == ring_pg1 ||
                                   va >= g_boot->user_vbase + g_boot->user_vsize - 4u * page_sz);
#else
        const bool is_ring_page = (va == ring_pg0 || va == ring_pg1);
#endif
        if (is_ring_page) {
            // Eagerly copy only the IoRing page(s) so kernel CQE writes for parent & child stay isolated.
            const hal::PhysAddr cpa = g_pmm.alloc_page(kern::PageUse::kUser);
            if (cpa == 0) {
                reap_task(child);
                return fork_failed("ring page", *parent);
            }
            if (!copy_from_user(g_fork_page_buf, va, page_sz)) {
                g_pmm.free_page(cpa);
                reap_task(child);
                return abi::kErrPerm;
            }
            g_hal->phys_write(cpa, g_fork_page_buf, page_sz);
            if (!g_hal->aspace_map_page(aspace, va, cpa, mflags)) {
                g_pmm.free_page(cpa);
                reap_task(child);
                return fork_failed("map ring page", *parent);
            }
            // If parent's ring page was CoW from an earlier fork, break CoW for parent now.
            if ((parent->owned[i].flags & kPageFlagCow) != 0) {
                if (g_pmm.ref_count(pa) <= 1) {
                    g_hal->aspace_map_page(parent->aspace, va, pa, mflags);
                    parent->owned[i].flags = static_cast<uint8_t>(mflags);
                } else {
                    const hal::PhysAddr ppa = g_pmm.alloc_page(kern::PageUse::kUser);
                    if (ppa == 0) {
                        g_pmm.free_page(cpa);
                        reap_task(child);
                        return fork_failed("copy of ring page", *parent);
                    }
                    g_hal->phys_write(ppa, g_fork_page_buf, page_sz);
                    g_hal->aspace_map_page(parent->aspace, va, ppa, mflags);
                    g_pmm.free_page(pa);
                    parent->owned[i].pa = ppa;
                    parent->owned[i].flags = static_cast<uint8_t>(mflags);
                }
            }
            child.owned.push(g_pmm, cpa, va, static_cast<uint8_t>(mflags));
        } else if (is_shared || (mflags & hal::kMapWrite) == 0) {
            // MAP_SHARED or Read-only/executable page: share zero-copy with refcount bump (no CoW).
            if (!g_pmm.retain_page(pa)) {
                reap_task(child);
                return fork_failed("shared page", *parent);
            }
            if (!g_hal->aspace_map_page(aspace, va, pa, mflags)) {
                g_pmm.free_page(pa);
                reap_task(child);
                return fork_failed("map shared page", *parent);
            }
            child.owned.push(g_pmm, pa, va, static_cast<uint8_t>(mflags | (is_shared ? kPageFlagShared : 0u)));
        } else {
            // Writable page: mark RO + CoW in both parent and child; copy lazily on write fault.
            const uint32_t ro_flags = mflags & ~hal::kMapWrite;
            if (!g_pmm.retain_page(pa)) {
                reap_task(child);
                return fork_failed("page", *parent);
            }
            if (!g_hal->aspace_map_page(aspace, va, pa, ro_flags)) {
                g_pmm.free_page(pa);
                reap_task(child);
                return fork_failed("map page", *parent);
            }
            g_hal->aspace_map_page(parent->aspace, va, pa, ro_flags);
            parent->owned[i].flags = static_cast<uint8_t>(mflags | kPageFlagCow);
            child.owned.push(g_pmm, pa, va, static_cast<uint8_t>(mflags | kPageFlagCow));
        }
    }

    if (!map_vdso_page(aspace)) {
        reap_task(child);
        return fork_failed("vdso", *parent);
    }

    // Clone sealed immutable SHM mappings (shared .so text/rodata segments) into child.
    for (const kern::ShmRef& r : parent->vm.shms) {
        if (r.va == 0 || r.flags == 0) continue;
        kern::ShmRef* cr = child.vm.shm_add(r.id);
        if (!cr) {
            reap_task(child);
            return fork_failed("shm ref", *parent);
        }
        for (size_t p = 0; p < r.pages; ++p) {
            const hal::PhysAddr pa = shm_page_pa(r.id, p);
            if (pa == 0 || !g_hal->aspace_map_page(aspace, r.va + p * page_sz, pa, r.flags)) {
                reap_task(child);
                return fork_failed("shm map", *parent);
            }
        }
        cr->va = r.va;
        cr->pages = r.pages;
        cr->guard = r.guard;
        cr->flags = r.flags;
        {
            kern::SpinLockGuard sg(g_shm_lock);
            if (ShmObject* o = shm_obj_locked(r.id)) ++o->refs;
        }
    }

    // Clone VMA table (zero-copy MAP_SHARED / RO, CoW for writable private resident pages).
    if (g_hal->aspace_query_page != nullptr) {
        if (!child.vm.vmas.reserve(parent->vm.vmas.size())) {
            reap_task(child);
            return fork_failed("list of mappings", *parent);
        }
        for (Vma& pv : parent->vm.vmas) {
            Vma* cv = child.vm.vmas.push_back(pv);
            const bool is_shared = (pv.flags & kPageFlagShared) != 0;
            const uint32_t mflags = static_cast<uint32_t>(pv.flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec));
            const bool make_cow = !is_shared && ((mflags & hal::kMapWrite) != 0);
            if (make_cow) {
                pv.flags |= kPageFlagCow;
                cv->flags |= kPageFlagCow;
            }
            const uint32_t hw_flags = make_cow ? (mflags & ~hal::kMapWrite) : mflags;
            for (hal::VirtAddr va = pv.start; va < pv.end; va += page_sz) {
                hal::PhysAddr pa = 0;
                if (g_hal->aspace_query_page(parent->aspace, va, &pa, nullptr) && pa != 0) {
                    if (!g_pmm.retain_page(pa)) {
                        reap_task(child);
                        return fork_failed("mapped page", *parent);
                    }
                    if (!g_hal->aspace_map_page(aspace, va, pa, hw_flags)) {
                        g_pmm.free_page(pa);
                        reap_task(child);
                        return fork_failed("map mapped page", *parent);
                    }
                    if (make_cow) {
                        g_hal->aspace_map_page(parent->aspace, va, pa, hw_flags);
                    }
                }
            }
        }
    }
    // The result is written to the child's ring; that of a thread is in anonymous memory.
    for (hal::VirtAddr va = ring_pg0; va <= ring_pg1; va += page_sz) {
        const Vma* v = child.vm.find(va);
        hal::PhysAddr pa = 0;
        uint32_t hw = 0;
        if (v && (v->flags & kPageFlagCow) != 0 && g_hal->aspace_query_page(aspace, va, &pa, &hw) &&
            (hw & hal::kMapWrite) == 0 && fault_user_page(&child, va, true) != PageFault::kResolved) {
            reap_task(child);
            return fork_failed("page of child ring", *parent);
        }
    }
    ++parent->page_changes;
    tlb_shootdown_broadcast(parent->aspace);

    if (g_hal->ctx_store) g_hal->ctx_store(&caller->ctx);
    child.ctx = caller->ctx;
    for (size_t i = 0; i < sizeof(child.name); ++i) child.name[i] = parent->name[i];
    release_task_strings(child);
    if (!child.args.assign(parent->args) || !child.env.assign(parent->env) ||
        !child.cwd.assign(parent->cwd) || !child.fds.reserve(parent->fds.size())) {
        reap_task(child);
        return fork_failed("strings or files", *parent);
    }
    child.reserve_stdio = parent->reserve_stdio;
    child.pending_path_shm = 0;
    share_ns(child, parent);
    for (size_t i = 0; i < parent->fds.size(); ++i) {
        if (!parent->fds.open(i)) continue;
        if (!retain_open(parent->fds[i])) {
            reap_task(child);
            return fork_failed("open file", *parent);
        }
        (void)child.fds.put(i, parent->fds[i]); // reserved above
        retain_pipe_fd(parent->fds[i]);
    }
    // The debugger gets the child before it runs: its program text has the same changes.
    if (parent->debug != 0 && !debug_add(g_debug_targets[parent->debug - 1u].debugger, child)) {
        reap_task(child);
        return fork_failed("debugger", *parent);
    }
    child.set_state(TaskState::kRunnable);
    (void)debug_report(child, abi::kDebugFork, parent->pid, 0);
    *forked_child_out = &child;
    kick_idle_cpu_for(slot);
    return static_cast<int32_t>(child.id);
}

int32_t handle_exec(Task* t, const abi::Sqe& sqe, hal::Word* entry_arg_out) {
    Task& p = process_of(t);
    t->pinned_ring_ptr = nullptr;
    t->pinned_ring_va = 0;
    const bool from_elf_buf = (sqe.op_flags & abi::kSpawnElfBuf) != 0;
    DynamicElfStage elf_stage;
    const uint8_t* elf_data = nullptr;
    size_t elf_size = 0;
    char name[32]{};
    if (from_elf_buf) {
        kern_lock_release();
        const bool staged = elf_stage.alloc_and_copy(static_cast<hal::VirtAddr>(sqe.addr), sqe.len);
        kern_lock_acquire();
        if (!staged) {
            return (sqe.len < 52) ? abi::kErrInval : abi::kErrNoMem;
        }
        elf_data = elf_stage.data;
        elf_size = sqe.len;
        static constexpr char kDyn[] = "elf-exec";
        for (size_t i = 0; i < sizeof(kDyn); ++i) name[i] = kDyn[i];
    } else {
        if (sqe.len == 0 || sqe.len >= sizeof(name)) return abi::kErrInval;
        if (!copy_from_user(name, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) return abi::kErrPerm;
        name[sqe.len] = '\0';
        const hal::BootModule* mod = find_module(*g_boot, name);
        if (!mod) return abi::kErrNoEnt;
        elf_data = mod->data;
        elf_size = mod->size;
    }
    kern::ByteBuf args_buf{};
    ByteBufGuard args_guard{args_buf};
    const bool packed_args = (sqe.op_flags & abi::kSpawnArgv) != 0;
    const int32_t copy_rc = copy_spawn_args(sqe, packed_args, &process_of(t).env, args_buf);
    if (copy_rc != abi::kErrOk) return copy_rc;
    const StrBlock args_blk{args_buf.data(), args_buf.size(), packed_args};

    const hal::VirtAddr pie_bias = g_boot->user_vbase + 0x40000 + (((t->id + 1u) & 7u) * 0x10000);
    kern_lock_release();
    const hal::AspaceId new_aspace = g_hal->aspace_create();
    if (new_aspace != hal::kInvalidAspace) dev_maps_forget(new_aspace);
    if (new_aspace == hal::kInvalidAspace) {
        kern_lock_acquire();
        return abi::kErrNoMem;
    }
    kern::ElfLoadResult elf{};
    abi::DynStartInfo dyn_info{};
    bool has_dyn = false;
    if (!load_elf_with_interp(*g_boot, new_aspace, elf_data, elf_size, pie_bias, &elf, &dyn_info, &has_dyn) ||
        !map_vdso_page(new_aspace)) {
        elf.pages.free_all_and_clear(g_pmm);
        g_hal->aspace_destroy(new_aspace);
        kern_lock_acquire();
        return abi::kErrInval;
    }
    kern_lock_acquire();
    hal::VirtAddr init_sp = 0, stack_lazy_end = 0, dyn_info_va = 0;
    const hal::Word raw_entry_arg = static_cast<hal::Word>(p.id | ((sqe.op_flags & 0xFFu) << 24));
    if (has_dyn) dyn_info.task_id = static_cast<uint64_t>(raw_entry_arg);
    const StrBlock envp{process_of(t).env.data(), process_of(t).env.size(), true};
    const int32_t stack_rc = build_user_stack(new_aspace, elf.pages, args_blk, name, envp,
                                              &init_sp, &stack_lazy_end,
                                              has_dyn ? &dyn_info : nullptr, &dyn_info_va);
    if (stack_rc != abi::kErrOk) {
        g_hal->aspace_destroy(new_aspace);
        elf.pages.free_all_and_clear(g_pmm);
        return stack_rc;
    }
    kern::ByteBuf new_args{};
    // The VMA list keeps its storage across free_task_vmas(), so init_task_vm() cannot fail later.
    if (!pack_args(new_args, args_blk) || !p.vm.vmas.reserve(2)) {
        new_args.release();
        g_hal->aspace_destroy(new_aspace);
        elf.pages.free_all_and_clear(g_pmm);
        return abi::kErrNoMem;
    }

    if (!stop_other_threads(p, *t)) { // the process ends
        new_args.release();
        g_hal->aspace_destroy(new_aspace);
        elf.pages.free_all_and_clear(g_pmm);
        return abi::kErrReset;
    }

    close_marked(p);
    // Tear down the old address space while preserving PID, FDs, CWD, env, binds, and credentials!
    const hal::AspaceId old_aspace = p.aspace;
    release_task_shm(p);
    free_task_vmas(p, old_aspace);
    if (old_aspace != hal::kInvalidAspace) tlb_shootdown_broadcast(old_aspace);
    g_hal->aspace_switch(new_aspace);
    if (old_aspace != hal::kInvalidAspace) g_hal->aspace_destroy(old_aspace);
    p.owned.free_all_and_clear(g_pmm);

    p.aspace = new_aspace;
    p.owned.transfer_from(g_pmm, elf.pages);
    p.code_lo = elf.code_lo, p.code_hi = elf.code_hi;
    init_task_vm(p, elf.bss_start, elf.bss_end, elf.max_vaddr, stack_lazy_end);
    for (size_t s = 0; s < 32; ++s) p.sig_handlers[s] = 0;
    p.sig_stack_top = 0;
    p.pending_sig_mask = 0;
    p.in_signal = false;
    end_hold(p);
    size_t nlen = 0;
    while (nlen + 1 < sizeof(p.name) && name[nlen] != '\0') { p.name[nlen] = name[nlen]; ++nlen; }
    p.name[nlen] = '\0';
    p.args.release();
    p.args = new_args;

    const hal::Word entry_arg = has_dyn ? static_cast<hal::Word>(dyn_info_va) : raw_entry_arg;
    g_hal->task_init_context(&p.ctx, elf.entry, init_sp, entry_arg);
    *entry_arg_out = entry_arg;
    if (&p == t) {
        g_hal->task_set_current(&p.ctx, p.aspace);
        if (g_hal->ctx_load) g_hal->ctx_load(&p.ctx);
        (void)debug_report(p, abi::kDebugExec, 0, 0);
        return abi::kErrOk;
    }
    // The caller was another thread: the leader runs the program, the caller ends.
    t->aspace = new_aspace;
    p.pinned_ring_ptr = nullptr;
    p.pinned_ring_va = 0;
    p.ending = false;
    stop_thread(*t);
    p.set_state(TaskState::kRunnable);
    (void)debug_report(p, abi::kDebugExec, 0, 0);
    kick_idle_cpu_for(p.slot);
    return abi::kErrOk;
}

// Drivers claim the interrupt when their device is set up: one without DMA by then is a mistake of the driver.
void log_driver_without_dma(uint32_t pid, hal::IrqId irq) {
    for (const PciDevice& d : g_pci_devs) {
        const bool usual = d.cls == abi::kPciClassStorage || d.cls == abi::kPciClassNetwork || d.cls == abi::kPciClassMultimedia ||
                           d.vendor == abi::kPciVendVirtio || (d.cls == abi::kPciClassSerial && (d.sub == 0x00u || d.sub == 0x03u)); // FireWire, USB
        if (d.irq != irq || d.dma_on || !usual || d.cls == abi::kPciClassDisplay || (d.owner_pid != pid && d.dma_pid != pid)) continue;
        kern::String out;
        out.fmt("[kern] pci %02x:%02x.%u: driver #%u waits for interrupts but has not asked for DMA\n", d.bus, d.slot, d.func, pid);
        kwrite(out.c_str());
    }
}

int32_t handle_irq_claim(Task* t, const abi::Sqe& sqe) {
    const hal::IrqId irq = sqe.handle;
    if (irq == 0) return abi::kErrInval;
    bool irq_allowed = ((t->caps & abi::kCapSuper) != 0) || task_owns_pci_dev(t->pid, irq);
    if (!irq_allowed && (t->caps & kCapConsole) != 0 &&
        (irq == g_boot->console_irq || irq == 1u || irq == 12u)) {
        irq_allowed = true;
    }
    if (!irq_allowed && (t->caps & kCapBlk) != 0 && irq == g_boot->blk_irq) {
        irq_allowed = true;
    }
    if (!irq_allowed && (t->caps & kCapNet) != 0 && irq == g_boot->net_irq) {
        irq_allowed = true;
    }
    for (uint32_t i = 0; !irq_allowed && i < g_boot->platform_device_count; ++i) {
        const hal::PlatformDevice& dev = g_boot->platform_devices[i];
        const uint32_t cap = platform_cap(dev.kind);
        irq_allowed = dev.irq && dev.irq == irq && (t->caps & cap);
    }
    if (!irq_allowed) {
        for (size_t i = 0; i < g_pci_devs.size(); ++i) {
            const PciDevice& d = g_pci_devs[i];
            if (d.irq != irq) continue;
            if ((d.cls == abi::kPciClassStorage && (t->caps & kCapBlk) != 0) ||
                (d.cls == abi::kPciClassNetwork && (t->caps & kCapNet) != 0) ||
                (d.cls == abi::kPciClassDisplay && (t->caps & kCapConsole) != 0) ||
                (d.cls == abi::kPciClassMultimedia && (t->caps & kCapConsole) != 0) ||
                (d.cls == 0x0Cu && d.sub == 0x03u && (t->caps & kCapConsole) != 0) ||
                (d.vendor == abi::kPciVendVirtio && d.device == abi::kPciDevVirtioInpModern &&
                 (t->caps & kCapConsole) != 0)) {
                irq_allowed = true;
                break;
            }
        }
    }
    if (!irq_allowed) {
        return abi::kErrPerm;
    }
    if (IrqClaim* c = irq_claim(irq, t->slot)) {
        c->pending = false;
    } else {
        if (!g_irq_lines.reserve(irq + 1u) || !t->irqs.reserve(t->irqs.size() + 1u) ||
            !g_irq_lines[irq].claims.push_back(IrqClaim{t->slot, false, false})) return abi::kErrNoMem;
        t->irqs.push_back(irq);
        g_irq_lines[irq].limited = false;
        log_driver_without_dma(t->pid, irq);
    }
    return irq_open(irq) ? abi::kErrOk : abi::kErrInval;
}

int32_t handle_irq_poll(Task* t, const abi::Sqe& sqe) {
    const hal::IrqId irq = sqe.handle;
    if (!irq_claim(irq, t->slot)) return abi::kErrPerm;
    return irq_consume(irq, t->slot) ? 1 : 0;
}

int32_t handle_irq_wait(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const hal::IrqId irq = sqe.handle;
    const uint32_t slot = t->slot;
    const bool any = irq == abi::kIrqAny;
    if (!any && !irq_claim(irq, slot)) return abi::kErrPerm;
    ++g_perf_irq_waits;
    if (any ? irq_consume_any(slot) : irq_consume(irq, slot)) {
        ++g_perf_irq_hits;
        t->sleep_until = 0;
        return 1;
    }
    if (sqe.op_flags > 0) {
        if (t->sleep_until != 0 && has_passed(t->sleep_until)) {
            ++g_perf_irq_timeouts;
            t->sleep_until = 0;
            t->blocked_irq = -1;
            return 0;
        }
        if (t->sleep_until == 0) {
            arm_sleep(*t, sqe, sqe.op_flags);
        }
        note_sleep(*t);
    }
    t->set_state(TaskState::kBlocked);
    t->blocked_irq = any ? kBlockedAnyIrq : static_cast<int32_t>(irq);
    if (any) irq_unmask_owned(slot);
    else irq_unmask_if_serviced(irq);
    if (any ? irq_consume_any(slot) : irq_consume(irq, slot)) {
        t->set_state(TaskState::kRunnable);
        t->blocked_irq = -1;
        t->sleep_until = 0;
        return 1;
    }
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t dispatch_sqe(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    ++g_perf_syscalls;
    if (t) ++t->syscalls;
    // A deadline left by a sleep or timed wait the caller did not repeat must not end a later one.
    if (t && t->sleep_until != 0 && t->sleep_call != TimedCall::of(sqe)) t->sleep_until = 0;
    if (t && static_cast<abi::OpCode>(sqe.opcode) != abi::OpCode::kPoll) {
        t->poll_until = 0;
        if (!t->in_signal) t->poll_interrupted = false;
    }
    switch (static_cast<abi::OpCode>(sqe.opcode)) {
        case abi::OpCode::kNop:
            return abi::kErrOk;
        case abi::OpCode::kOpen: {
            int32_t res = handle_open(t, sqe, should_resched);
            if (res == abi::kErrNoEnt) {
                *should_resched = true;
            }
            return res;
        }
        case abi::OpCode::kUnlink:
            return handle_unlink(t, sqe, should_resched);
        case abi::OpCode::kRename:
            return handle_rename(t, sqe, should_resched);
        case abi::OpCode::kRead:
            return handle_read(t, sqe, should_resched);
        case abi::OpCode::kIsatty:
        case abi::OpCode::kTtyControl:
            return handle_terminal(t, sqe, should_resched);
        case abi::OpCode::kFtruncate:
        case abi::OpCode::kWrite:
            return handle_write(t, sqe, should_resched);
        case abi::OpCode::kClose:
            return handle_close(t, sqe);
        case abi::OpCode::kServe:
            return handle_serve(t, sqe);
        case abi::OpCode::kUnserve:
            return handle_unserve(t, sqe);
        case abi::OpCode::kIpcRecv: {
            int32_t res = handle_ipc_recv(t, sqe);
            if (res == abi::kErrAgain) {
                *should_resched = true;
            }
            return res;
        }
        case abi::OpCode::kIpcReply:
            return handle_ipc_reply(t, sqe);
        case abi::OpCode::kDevMap:
            return handle_dev_map(t, sqe);
        case abi::OpCode::kShmCreate:
            return handle_shm_create(t, sqe);
        case abi::OpCode::kShmMap:
            return handle_shm_map(t, sqe);
        case abi::OpCode::kShmUnmap:
            return handle_shm_unmap(t, sqe);
        case abi::OpCode::kShmCache:
            return handle_shm_cache(t, sqe);
        case abi::OpCode::kBind:
            return handle_bind(t, sqe);
        case abi::OpCode::kDmaAlloc:
            return handle_dma_alloc(t, sqe);
        case abi::OpCode::kSpawn:
            return handle_spawn(t, sqe);
        case abi::OpCode::kIrqClaim:
            return handle_irq_claim(t, sqe);
        case abi::OpCode::kIrqPoll:
            return handle_irq_poll(t, sqe);
        case abi::OpCode::kIrqWait:
            return handle_irq_wait(t, sqe, should_resched);
        case abi::OpCode::kStat:
            return handle_prefix_meta_op(t, sqe, abi::OpCode::kStat, should_resched);
        case abi::OpCode::kMkdir:
            return handle_prefix_meta_op(t, sqe, abi::OpCode::kMkdir, should_resched);
        case abi::OpCode::kKill:
            return handle_kill(t, sqe);
        case abi::OpCode::kSleep:
            return handle_sleep(t, sqe, should_resched);
        case abi::OpCode::kSleepAbs:
            return handle_sleep_abs(t, sqe, should_resched);
        case abi::OpCode::kChdir:
            return handle_chdir(t, sqe, should_resched);
        case abi::OpCode::kWait:
            return handle_wait(t, sqe, should_resched);
        case abi::OpCode::kMap:
            return handle_map(t, sqe);
        case abi::OpCode::kUnmap:
            return handle_unmap(t, sqe);
        case abi::OpCode::kRemap:
            return handle_remap(t, sqe);
        case abi::OpCode::kAdvise:
            return handle_advise(t, sqe);
        case abi::OpCode::kPipe:
            return handle_pipe(t, sqe);
        case abi::OpCode::kSocketPair:
            return handle_socketpair(t, sqe);
        case abi::OpCode::kSetPrio: {
            Task* target = (sqe.handle == 0 || sqe.handle == 0xFFFFFFFFu) ? t : find_task_by_id(sqe.handle);
            if (!target) return abi::kErrNoEnt;
            if (sqe.op_flags == 0x7FFFFFFFu) {
                return static_cast<int32_t>(target->nice);
            }
            const int32_t new_nice = static_cast<int32_t>(sqe.op_flags);
            if (new_nice < -20 || new_nice > 19) return abi::kErrInval;
            if (target != t && t->uid != 0 && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
            if (new_nice < static_cast<int32_t>(target->nice) && t->uid != 0 && (t->caps & kCapSuper) == 0) {
                return abi::kErrPerm;
            }
            target->set_nice(static_cast<int8_t>(new_nice));
            target->time_slice = slice_for(*target);
            return abi::kErrOk;
        }
        case abi::OpCode::kSetSched: {
            Task* target = (sqe.handle == 0 || sqe.handle == 0xFFFFFFFFu) ? t : find_task_by_id(sqe.handle);
            if (!target) return abi::kErrNoEnt;
            if (sqe.op_flags == 0x7FFFFFFFu) {
                return static_cast<int32_t>(target->rt_prio);
            }
            if (t->uid != 0 && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
            if (sqe.op_flags > static_cast<uint32_t>(kRtPriLevels)) return abi::kErrInval;
            target->set_rt_prio(static_cast<uint8_t>(sqe.op_flags));
            target->time_slice = slice_for(*target);
            if (target->runnable() && target->running_on_cpu < 0) {
                g_to_place.set(target->slot);
                g_place_due = true;
            }
            return abi::kErrOk;
        }
        case abi::OpCode::kUnshare:
            return handle_unshare(t);
        case abi::OpCode::kDup2:
            return handle_dup2(t, sqe);
        case abi::OpCode::kSetAffinity: {
            Task* target = (sqe.handle == 0 || sqe.handle == 0xFFFFFFFFu) ? t : find_task_by_id(sqe.handle);
            if (!target) return abi::kErrNoEnt;
            return handle_affinity(t, *target, sqe, should_resched);
        }
        case abi::OpCode::kPoll:
            return handle_poll(t, sqe, should_resched);
        case abi::OpCode::kReady:
            return handle_ready(t, sqe);
        case abi::OpCode::kFileStatus:
            return handle_file_status(t, sqe);
        case abi::OpCode::kFilePosition:
            return handle_file_position(t, sqe, should_resched);
        case abi::OpCode::kYield:
            if (t->rt_prio != 0) t->time_slice = 0;
            *should_resched = true;
            return abi::kErrOk;
        case abi::OpCode::kSignal:
            return handle_signal(t, sqe, should_resched);
        case abi::OpCode::kProtect:
            return handle_protect(t, sqe);
        case abi::OpCode::kThreadSpawn:
            return handle_thread_spawn(t, sqe);
        case abi::OpCode::kThreadExit:
            return handle_thread_exit(t, sqe, should_resched);
        case abi::OpCode::kGetId:
            return static_cast<int32_t>(sqe.op_flags == 0 ? t->pid : t->id);
        case abi::OpCode::kFastReboot:
#if defined(__x86_64__) || defined(__aarch64__)
            return handle_fast_reboot(t, sqe);
#else
            return abi::kErrNotImpl;
#endif
        case abi::OpCode::kCap:
            return handle_cap(t, sqe);
        case abi::OpCode::kVm:
            return handle_vm(t, sqe);
        case abi::OpCode::kClock: {
            if (sqe.op_flags == abi::kClockScaleBegin) {
                if ((t->caps & abi::kCapSuper) == 0) return abi::kErrPerm;
                if (g_hal->clock_rescale) g_hal->clock_rescale(0u, 0u);
                return abi::kErrOk;
            }
            if (sqe.op_flags == abi::kClockScaleEnd) {
                if ((t->caps & abi::kCapSuper) == 0) return abi::kErrPerm;
                const uint32_t new_mhz = static_cast<uint32_t>(sqe.aux[0]);
                const uint32_t nom_mhz = static_cast<uint32_t>(sqe.aux[1]);
                if (new_mhz == 0u || nom_mhz == 0u) return abi::kErrInval;
                if (g_hal->clock_rescale) g_hal->clock_rescale(new_mhz, nom_mhz);
                return abi::kErrOk;
            }
            if (sqe.op_flags != abi::kClockRead || sqe.addr == 0u) return abi::kErrInval;
            abi::ClockTime ct{};
            timer_to_timespec(g_hal->timer_now(), &ct.sec, &ct.nsec);
            return copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ct, sizeof(ct)) ? abi::kErrOk : abi::kErrInval;
        }
        case abi::OpCode::kSetTls:
            g_hal->ctx_set_tls(&t->ctx, static_cast<hal::Word>(sqe.addr));
            return abi::kErrOk;
        case abi::OpCode::kFutexWait:
            return handle_futex_wait(t, sqe, should_resched);
        case abi::OpCode::kFutexWake:
            return handle_futex_wake(t, sqe);
        case abi::OpCode::kMount:
            return handle_mount(t, sqe);
        case abi::OpCode::kUnmount:
            return handle_unmount(t, sqe);
        case abi::OpCode::kSetUid: {
            if (sqe.handle == 0xFFFFFFFFu) {
                return static_cast<int32_t>((static_cast<uint32_t>(t->gid) << 16) | t->uid);
            }
            if (t->uid != 0 && (t->caps & kCapSuper) == 0) {
                return abi::kErrPerm;
            }
            {
                auto set_ids = [&](Task& th) {
                    th.uid = static_cast<uint16_t>(sqe.handle & 0xFFFFu);
                    th.gid = static_cast<uint16_t>(sqe.op_flags & 0xFFFFu);
                };
                set_ids(process_of(t));
                for_threads(process_of(t), set_ids);
            }
            return abi::kErrOk;
        }
        case abi::OpCode::kAlarm: {
            if (sqe.op_flags == 0) {
                process_of(t).alarm_at = 0;
            } else {
                process_of(t).alarm_at = time_after_ms(sqe.op_flags);
                note_task_deadline(process_of(t), process_of(t).alarm_at);
            }
            return abi::kErrOk;
        }
        case abi::OpCode::kSigAction: {
            const uint32_t sig = sqe.handle;
            if (sig == 0 || sig > 31 || sig == abi::kSigKill) return abi::kErrInval;
            const hal::VirtAddr h = static_cast<hal::VirtAddr>(sqe.addr);
            if (h > 1 && (h < g_boot->user_vbase || h >= g_boot->user_vbase + g_boot->user_vsize)) {
                return abi::kErrPerm;
            }
            if (sqe.aux[0] != 0) {
                const hal::VirtAddr st = static_cast<hal::VirtAddr>(sqe.aux[0]);
                if (st < g_boot->user_vbase || st > g_boot->user_vbase + g_boot->user_vsize) {
                    return abi::kErrPerm;
                }
                t->sig_stack_top = st;
            }
            if (sqe.aux[1] != 0) {
                const auto slot = static_cast<hal::VirtAddr>(sqe.aux[1]);
                const auto previous = static_cast<hal::VirtAddr>(sqe.aux[2]);
                const auto callback = static_cast<hal::VirtAddr>(sqe.offset);
                hal::VirtAddr old = 0;
                if ((slot & (alignof(hal::VirtAddr) - 1u)) ||
                    !copy_from_user(&old, slot, sizeof(old)) ||
                    (previous != 0 && !copy_to_user(previous, &old, sizeof(old))) ||
                    !copy_to_user(slot, &callback, sizeof(callback))) return abi::kErrPerm;
            }
            process_of(t).sig_handlers[sig] = h;
            return abi::kErrOk;
        }
        case abi::OpCode::kDebug:
            return handle_debug(t, sqe, should_resched);
        case abi::OpCode::kFork:
        case abi::OpCode::kExec:
        case abi::OpCode::kSigReturn:
            return abi::kErrNotImpl;
        case abi::OpCode::kExit:
            *should_resched = true;
            if (!begin_exit(process_of(t), sqe.op_flags)) return abi::kErrOk;
            {
                const Task& p = process_of(t);
                // Many exits at once must not push everything else out of the log.
                constexpr uint32_t kExitLinesPerSecond = 50;
                static uint64_t second = 0;
                static uint32_t exits = 0;
                KlogBuf log;
                if (g_timer_ticks / 100u != second) {
                    if (exits > kExitLinesPerSecond) {
                        log.puts("[kern] ");
                        log.put_uint(exits - kExitLinesPerSecond);
                        log.puts(" more tasks exited\n");
                    }
                    second = g_timer_ticks / 100u;
                    exits = 0;
                }
                if (++exits <= kExitLinesPerSecond) {
                    log.puts("[kern] task #");
                    log.put_uint(p.id);
                    log.puts(" exited (code=");
                    log.put_uint(p.exit_code);
                    log.puts(")\n");
                }
                klog_emit_unlocked_kern(log);
            }
            finish_exit(process_of(t));
            return abi::kErrOk;
    }
    return abi::kErrNotImpl;
}

abi::IoRing* resolve_pinned_ring(Task* t, hal::VirtAddr ring_user_addr) {
    if (t->pinned_ring_ptr != nullptr && t->pinned_ring_va == ring_user_addr) {
        return t->pinned_ring_ptr;
    }
    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr page_off = ring_user_addr & static_cast<hal::VirtAddr>(page_sz - 1);
    if ((ring_user_addr & 0x3Fu) != 0 || page_off + sizeof(abi::IoRing) > page_sz) {
        return nullptr;
    }
    const hal::VirtAddr page_va = ring_user_addr & ~static_cast<hal::VirtAddr>(page_sz - 1);
    auto pin = [&](hal::PhysAddr pa) {
        const uintptr_t kva = g_boot->phys_map_base + static_cast<uintptr_t>(pa) + static_cast<uintptr_t>(page_off);
        t->pinned_ring_va = ring_user_addr;
        t->pinned_ring_ptr = reinterpret_cast<abi::IoRing*>(kva);
        return t->pinned_ring_ptr;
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
    if (v && v->kind == VmaKind::kAnon && (v->flags & kPageFlagShared) == 0 && g_hal->aspace_query_page &&
        g_hal->aspace_query_page(p.aspace, page_va, &pa, &flags) && pa != 0 && (flags & hal::kMapWrite) != 0) return pin(pa);
    return nullptr;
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

    const bool wait_io = (sqe.flags & abi::kSqeFlagWaitReply) &&
                         (op == abi::OpCode::kRead || op == abi::OpCode::kWrite ||
                          op == abi::OpCode::kTtyControl || op == abi::OpCode::kIsatty);
    if (res == abi::kErrAgain && *should_resched && (linked || use_last_fd || wait_io || op == abi::OpCode::kPoll || t->blocked_space_svc1)) {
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

// Enqueues an entire linked kOpen -> (kRead|kWrite)* -> kClose SQE chain to a
// batch-capable server in one go (standard Plan 9 ops, single client<->server round-trip).
bool try_linked_ipc_batch(Task* t, const abi::Sqe* sqes, uint32_t avail,
                          uint32_t* out_n, int32_t* out_res,
                          bool* should_resched, bool* retry_in_place) {
    *retry_in_place = false;
    if (t->chain_failed) return false;
    if (t->batch_ready) {
        const uint8_t n = t->batch_count;
        if (n == 0 || n > avail) {
            t->batch_count = 0;
            t->batch_done = 0;
            t->batch_ready = false;
            return false;
        }
        for (uint8_t k = 0; k < n; ++k) out_res[k] = t->batch_results[k];
        *out_n = n;
        t->batch_count = 0;
        t->batch_done = 0;
        t->batch_ready = false;
        return true;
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

    kern::String raw_path;
    if (copy_user_path(static_cast<hal::VirtAddr>(s0.addr), s0.len, raw_path) != abi::kErrOk) return false;
    kern::String norm_str;
    if (!resolve_task_path(t, raw_path.c_str(), raw_path.size(), norm_str)) return false;
    const char* norm_path = norm_str.c_str();
    const size_t resolved_len = norm_str.size();

    int32_t best_svc = -1;
    size_t best_len = 0;
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && g_services[i].is_prefix && g_services[i].supports_batch &&
            g_services[i].remote_cpu == 0 && g_services[i].path.size() > best_len &&
            (prefix_matches(norm_path, resolved_len, g_services[i].path.data(), g_services[i].path.size()) ||
             str_eq(norm_path, resolved_len, g_services[i].path.data()))) {
            best_svc = static_cast<int32_t>(i);
            best_len = g_services[i].path.size();
        }
    }
    if (best_svc < 0) return false;

    ServiceEndpoint& svc = g_services[best_svc];
    if (!svc.room(n)) {
        *should_resched = true;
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
    msgs[0].file_offset = s0.op_flags;
    msgs[0].reserved = abi::kIpcFlagLink;
    for (size_t k = 0; k < rel_len; ++k) msgs[0].data[k] = rel[k];
    msgs[0].data[rel_len] = '\0';

    for (uint32_t j = 1; j < n; ++j) {
        const abi::Sqe& sj = sqes[j];
        const auto opj = static_cast<abi::OpCode>(sj.opcode);
        msgs[j].op = static_cast<uint32_t>(opj);
        msgs[j].reserved = abi::kIpcFlagLastFid | ((j + 1u < n) ? abi::kIpcFlagLink : 0u);
        if (opj == abi::OpCode::kRead) {
            if ((sj.flags & abi::kSqeFlagShm) == 0) return false;
            const uint32_t sid = static_cast<uint32_t>(sj.aux[0]);
            if (!validate_shm_range(sid, sj.offset, sj.len)) return false;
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
                msgs[j].file_offset = sj.offset;
            }
        }
    }

    svc.last_client_slot = process_idx();
    for (uint32_t s = 0; s < shm_cnt; ++s) shm_grant(svc.owner_task_idx, shms_to_grant[s]);

    for (uint32_t j = 0; j < n; ++j) {
        const uint32_t rid = new_req_id();
        msgs[j].req_id = rid;
        msgs[j].client_id = t->pid;
        msgs[j].client_uid = t->uid;
        msgs[j].client_gid = t->gid;
        t->batch_req_ids[j] = rid;
        t->batch_results[j] = 0;
        svc.at(svc.tail) = msgs[j];
        ++svc.tail;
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

bool write_ring_batch(hal::VirtAddr addr, const abi::IoRing& ring, uint32_t processed) {
    if (processed > 0) {
        const hal::VirtAddr base = addr + offsetof(abi::IoRing, cq);
        const uint32_t start = ring.cq_tail & ring.mask;
        const uint32_t first = processed <= abi::kRingCapacity - start ? processed : abi::kRingCapacity - start;
        if (!copy_to_user(base + start * sizeof(abi::Cqe), ring.cq, first * sizeof(abi::Cqe))) {
            return false;
        }
        if (processed > first && !copy_to_user(base, &ring.cq[first], (processed - first) * sizeof(abi::Cqe))) {
            return false;
        }
    }
    // Publish only kernel-owned indices, after the completions are visible.
    const uint32_t sq_head = ring.sq_head + processed, cq_tail = ring.cq_tail + processed;
    return copy_to_user(addr + offsetof(abi::IoRing, sq_head), &sq_head, sizeof(sq_head)) &&
           copy_to_user(addr + offsetof(abi::IoRing, cq_tail), &cq_tail, sizeof(cq_tail));
}

intptr_t handle_ring_enter(hal::VirtAddr ring_user_addr) {
    Task* t = current_task();

    // Zero-copy kernel-pinned IoRing fast path: read/write SQEs & CQEs directly in kernel RAM.
    if (abi::IoRing* k_ring = resolve_pinned_ring(t, ring_user_addr)) {
        if (k_ring->capacity != abi::kRingCapacity || k_ring->mask != abi::kRingMask) {
            return abi::kErrInval;
        }
        uint32_t processed = 0;
        bool should_resched = false;
        Task* forked_child = nullptr;
        uint32_t fork_cq_idx = 0;
        const uint32_t sq_tail_snap = k_ring->sq_tail;
        while (k_ring->sq_head != sq_tail_snap && processed < abi::kRingCapacity && !should_resched &&
               static_cast<uint32_t>(k_ring->cq_tail - k_ring->cq_head) < abi::kRingCapacity) {
            const uint32_t avail = static_cast<uint32_t>(sq_tail_snap - k_ring->sq_head);
            // Skip speculative copies for Reply+Recv and other unlinked SQEs.
            // The batch parser still validates the private snapshot below.
            if (t->batch_ready ||
                (avail >= 2u && starts_ipc_batch(k_ring->sq[k_ring->sq_head & abi::kRingMask]))) {
                const uint32_t batch_sq_head = k_ring->sq_head;
                const uint32_t batch_cq_tail = k_ring->cq_tail;
                abi::Sqe batch_sqes[Task::kMaxIpcBatch]{};
                const uint32_t copy_n = (avail < Task::kMaxIpcBatch) ? avail : static_cast<uint32_t>(Task::kMaxIpcBatch);
                for (uint32_t b = 0; b < copy_n; ++b) {
                    batch_sqes[b] = k_ring->sq[(batch_sq_head + b) & abi::kRingMask];
                }
                uint32_t bn = 0;
                int32_t bres[Task::kMaxIpcBatch]{};
                bool retry_batch = false;
                if (try_linked_ipc_batch(t, batch_sqes, copy_n, &bn, bres, &should_resched, &retry_batch)) {
                    if (retry_batch) break;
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
                        k_ring->cq[k_ring->cq_tail & abi::kRingMask] =
                            abi::Cqe{.user_data = batch_sqes[b].user_data, .result = bres[b], .flags = 0};
                        ++k_ring->cq_tail;
                    }
                    k_ring->sq_head += bn;
                    processed += bn;
                    continue;
                }
                if (t->pinned_ring_ptr != k_ring) break;
            }
            const abi::Sqe sqe = k_ring->sq[k_ring->sq_head & abi::kRingMask];
            ++k_ring->sq_head;
            const uint32_t sq_head_after = k_ring->sq_head;
            const uint32_t cq_tail_before = k_ring->cq_tail;

            if (static_cast<abi::OpCode>(sqe.opcode) == abi::OpCode::kSigReturn) {
                if (!t->in_signal) {
                    k_ring->cq[k_ring->cq_tail & abi::kRingMask] =
                        abi::Cqe{.user_data = sqe.user_data, .result = abi::kErrInval, .flags = 0};
                    ++k_ring->cq_tail;
                    ++processed;
                    continue;
                }
                leave_signal(*t);
                deliver_pending_signal(*t);
                return static_cast<intptr_t>(g_hal->ctx_get_retval(&t->ctx));
            }

            if (static_cast<abi::OpCode>(sqe.opcode) == abi::OpCode::kExec) {
                hal::Word exec_arg = 0;
                const int32_t eres = handle_exec(t, sqe, &exec_arg);
                if (eres == abi::kErrOk) {
                    return static_cast<intptr_t>(exec_arg);
                }
                if (t->pinned_ring_ptr != k_ring) {
                    const abi::Cqe cqe{.user_data = sqe.user_data, .result = eres, .flags = 0};
                    const uint32_t new_cq_tail = cq_tail_before + 1u;
                    copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq) +
                                        (cq_tail_before & abi::kRingMask) * sizeof(abi::Cqe), &cqe, sizeof(cqe));
                    copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq_tail), &new_cq_tail, sizeof(new_cq_tail));
                    ++processed;
                    break;
                }
                k_ring->cq[k_ring->cq_tail & abi::kRingMask] =
                    abi::Cqe{.user_data = sqe.user_data, .result = eres, .flags = 0};
                ++k_ring->cq_tail;
                ++processed;
                continue;
            }

            int32_t res = 0;
            bool retry_in_place = false;
            if (static_cast<abi::OpCode>(sqe.opcode) == abi::OpCode::kFork) {
                res = handle_fork(t, ring_user_addr, &forked_child);
                fork_cq_idx = cq_tail_before & abi::kRingMask;
            } else {
                res = dispatch_linked_sqe(t, sqe, &should_resched, &retry_in_place);
            }
            if (t->pinned_ring_ptr != k_ring) {
                if (retry_in_place) {
                    const uint32_t prev_sq_head = sq_head_after - 1u;
                    copy_to_user(ring_user_addr + offsetof(abi::IoRing, sq_head), &prev_sq_head, sizeof(prev_sq_head));
                    break;
                }
                const abi::Cqe cqe{.user_data = sqe.user_data, .result = res, .flags = 0};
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
                }
                break;
            }
            if (retry_in_place) {
                --k_ring->sq_head;
                break;
            }

            const uint32_t cflags = t->cqe_flags;
            t->cqe_flags = 0;
            k_ring->cq[k_ring->cq_tail & abi::kRingMask] = abi::Cqe{
                .user_data = sqe.user_data,
                .result = res,
                .flags = cflags,
            };
            ++k_ring->cq_tail;
            ++processed;
            if (forked_child != nullptr) {
                abi::IoRing child_ring = *k_ring;
                child_ring.cq[fork_cq_idx].result = 0;
                g_hal->aspace_switch(forked_child->aspace);
                copy_to_user(ring_user_addr, &child_ring, sizeof(child_ring));
                g_hal->aspace_switch(t->aspace);
                break;
            }
        }
        if (should_resched) {
            if (g_hal->ctx_set_retval) {
                g_hal->ctx_set_retval(&t->ctx, static_cast<hal::Word>(processed));
            }
            deliver_pending_signal(*t); // one that came while the call was entered ends its wait
            schedule_next();
        }
        return static_cast<intptr_t>(processed);
    }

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
        if (pending - i >= 2u || t->batch_ready) {
            uint32_t bn = 0;
            int32_t bres[Task::kMaxIpcBatch];
            bool retry_batch = false;
            if (try_linked_ipc_batch(t, &ring.sq[i], pending - i, &bn, bres, &should_resched, &retry_batch)) {
                if (retry_batch) break;
                for (uint32_t b = 0; b < bn; ++b) {
                    ring.cq[processed++] = abi::Cqe{.user_data = ring.sq[i + b].user_data, .result = bres[b], .flags = 0};
                }
                i += bn - 1u;
                continue;
            }
        }
        const abi::Sqe& sqe = ring.sq[i];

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
            const int32_t eres = handle_exec(t, sqe, &exec_arg);
            if (eres == abi::kErrOk) {
                return static_cast<intptr_t>(exec_arg);
            }
            ring.cq[processed++] = abi::Cqe{.user_data = sqe.user_data, .result = eres, .flags = 0};
            continue;
        }

        int32_t res = 0;
        bool retry_in_place = false;
        if (static_cast<abi::OpCode>(sqe.opcode) == abi::OpCode::kFork) {
            res = handle_fork(t, ring_user_addr, &forked_child);
            fork_local_idx = processed;
        } else {
            res = dispatch_linked_sqe(t, sqe, &should_resched, &retry_in_place);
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
    }
    if (should_resched) {
        if (g_hal->ctx_set_retval) {
            g_hal->ctx_set_retval(&t->ctx, static_cast<hal::Word>(processed));
        }
        deliver_pending_signal(*t);
        schedule_next();
    }
    return static_cast<intptr_t>(processed);
}

// Wakes the tasks whose deadline has passed and finds the next one. Lazy waits end only on a CPU with work.
void expire_deadlines(bool busy) {
    const uint64_t now = g_hal->timer_now();
    const auto over = [now](uint64_t at) { return at != 0 && at <= now; };
    uint64_t next_earliest = 0, next_lazy = 0;
    const auto track = [](uint64_t& next, uint64_t at) { if (next == 0 || at < next) next = at; };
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
            if (waits_for_debugged(g_tasks[i])) {
                await_reply(g_tasks[i]);
            } else if (const uint64_t at = working_deadline(g_tasks[i], now)) {
                g_tasks[i].blocked_deadline = at;
            } else if (g_tasks[i].blocked_needs_reply) {
                give_up_open(g_tasks[i]);
                g_tasks[i].blocked_needs_reply = false;
                g_tasks[i].blocked_deadline = 0;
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

// Adds the load samples that are due. Without any CPU awake to take them, nothing was running.
// Says what the clock is, at boot and when the HAL had to change it.
void log_clock_source() {
    static const char* logged = nullptr;
    const char* const source = g_hal->clock_source ? g_hal->clock_source() : nullptr;
    if (!source || source == logged) return;
    logged = source;
    KlogBuf log;
    log.puts("[kern] clock: ");
    log.puts(source);
    log.puts("\n");
    klog_emit_unlocked_kern(log);
}

void sample_load() {
    constexpr uint32_t kPeriod = 500;
    const uint32_t samples = (static_cast<uint32_t>(g_timer_ticks) - g_load_due) / kPeriod + 1u;
    g_load_due += samples * kPeriod;
    uint32_t active = 0;
    for (uint32_t i : tasks_in(TaskState::kRunnable)) {
        if (!g_tasks[i].stopped) ++active;
    }
    // exp(-5 / period_seconds) in Q11 fixed point.
    constexpr uint32_t decay[] = {1884, 2014, 2037};
    for (unsigned i = 0; i < 3; ++i) {
        for (uint32_t n = 1; n < samples && g_load_avg[i] >= 2048u / (2048u - decay[i]); ++n) g_load_avg[i] = g_load_avg[i] * decay[i] / 2048;
        g_load_avg[i] = (g_load_avg[i] * decay[i] + 1024) / 2048 + active * (2048 - decay[i]);
    }
    if (g_vdso_fixed_counter) vdso_update_fixed();
    log_clock_source(); // last: it lets go of the kernel lock
}

bool load_sample_due() { return static_cast<int32_t>(static_cast<uint32_t>(g_timer_ticks) - __atomic_load_n(&g_load_due, __ATOMIC_RELAXED)) >= 0; }

// What the time brings, on any CPU that is awake (kern lock held).
void clock_work(bool busy) {
    if (deadline_due() || (busy && deadline_due(g_next_lazy))) expire_deadlines(busy);
    if (load_sample_due()) sample_load();
}

void on_timer_tick() {
    const hal::CpuId cpu = current_cpu();
    const bool is_boot_cpu = cpu == g_boot->boot_cpu_id;
    const bool idle = __atomic_load_n(&g_per_cpu[cpu].idle, __ATOMIC_ACQUIRE) != 0u;
    if (idle && !(is_boot_cpu && g_boot->idle_ticks)) {
        arm_idle_timer(cpu);
        service_pending_tlb_shootdown(cpu);
        return;
    }
    // A deadline between two ticks costs the running task nothing of its time slice.
    PerCpu& pc = g_per_cpu[cpu];
    const bool looked = pc.hold_at != 0, release = held_too_long(pc);
    const bool tick = g_hal->timer_now() + (g_tick_interval >> 6) >= pc.tick_deadline;
    if (tick) {
        __atomic_fetch_add(&pc.ticks, 1u, __ATOMIC_RELAXED);
        (void)arm_next_tick(cpu);
    } else {
        arm_timer(cpu, pc.tick_deadline);
    }
    advance_clock();
    service_pending_tlb_shootdown(cpu);
    if (looked && !release && !tick && !deadline_due()) return;

    const size_t cur_idx = __atomic_load_n(&g_per_cpu[cpu].current_idx, __ATOMIC_ACQUIRE);
    constexpr bool ready_mask_lock_free = __atomic_always_lock_free(sizeof(g_ready_services), nullptr);
    const bool kcons_due = __atomic_load_n(&g_kcons_pending, __ATOMIC_ACQUIRE) != 0u &&
                           __atomic_load_n(&g_kcons_waiting, __ATOMIC_ACQUIRE);
    bool fast_ok = ready_mask_lock_free && !deadline_due() && (idle || !deadline_due(g_next_lazy)) &&
                   !load_sample_due() && !kcons_due && !release;
    if (g_idle_cpus.next(0) != kern::CpuSet::kNone) {
        for (uint32_t i : tasks_in(TaskState::kRunnable)) if (waits_for_cpu(g_tasks[i])) fast_ok = false;
    }
    if (!tick) {
        fast_ok = fast_ok && !idle;
    } else if (!idle && cur_idx < kNoTask) {
        __atomic_fetch_add(&g_tasks[cur_idx].cpu_ticks, 1u, __ATOMIC_RELAXED);
        __atomic_fetch_add(&g_pc_users, 1u, __ATOMIC_ACQ_REL);
        if (__atomic_load_n(&g_pc_on, __ATOMIC_ACQUIRE)) {
            hal::CtxReg r;
            hal::Word pc = 0, fp = 0;
            for (uint32_t i = 0; g_hal->ctx_reg(&g_tasks[cur_idx].ctx, i, r); ++i) {
                if (r.role == hal::RegRole::kPc) pc = r.value;
                else if (r.role == hal::RegRole::kFp) fp = r.value;
            }
            const uint32_t at = __atomic_fetch_add(&g_pc_pos, 1u, __ATOMIC_RELAXED);
            g_pc_ring[at % g_pc_ring.size()] = PcSample{g_tasks[cur_idx].id, pc, pc_caller(fp)};
        }
        __atomic_fetch_sub(&g_pc_users, 1u, __ATOMIC_ACQ_REL);
        uint8_t slice = __atomic_load_n(&g_tasks[cur_idx].time_slice, __ATOMIC_RELAXED);
        if (slice > 0 && __atomic_load_n(&g_tasks[cur_idx].rt_prio, __ATOMIC_RELAXED) == 0) {
            --slice;
            __atomic_store_n(&g_tasks[cur_idx].time_slice, slice, __ATOMIC_RELAXED);
        }
        if (fast_ok) {
            if (slice == 0 ||
                __atomic_load_n(&g_per_cpu[cpu].need_resched, __ATOMIC_ACQUIRE) != 0u ||
                __atomic_load_n(&g_tasks[cur_idx].pending_sig_mask, __ATOMIC_ACQUIRE) != 0u ||
                static_cast<TaskState>(__atomic_load_n(
                    reinterpret_cast<const uint8_t*>(&g_tasks[cur_idx].state), __ATOMIC_ACQUIRE)) != TaskState::kRunnable ||
                __atomic_load_n(&g_tasks[cur_idx].stopped, __ATOMIC_ACQUIRE)) {
                fast_ok = false;
            }
            if constexpr (ready_mask_lock_free) {
                if (__atomic_load_n(&g_ready_services, __ATOMIC_ACQUIRE) != 0u) fast_ok = false;
            }
            if (g_woken.next(0) != kern::TaskSet::kNone || !g_tasks[cur_idx].computes) fast_ok = false;
        }
    } else if (!idle) {
        fast_ok = false;
    }
    if (fast_ok) {
        return; // Lock-free timer tick fast path: no g_kern_lock contention!
    }

    KernLockGuard guard;
    kcons_kick_locked();
    clock_work(!idle);
    for (uint32_t i : tasks_in(TaskState::kRunnable)) if (waits_for_cpu(g_tasks[i])) kick_idle_cpu_for(i);
    if (idle) return; // the idle loop looks at the run queue
    const size_t locked_cur = g_per_cpu[cpu].current_idx;
    if (locked_cur < g_task_count) deliver_pending_signal(g_tasks[locked_cur]);
    const auto goes_first = [&](const Task& t) {
        const Task& cur = g_tasks[locked_cur];
        if (cur.rt_prio != 0) return t.rt_prio != 0 && outranks(t, cur);
        return t.is_server || t.nice <= cur.nice || t.rt_prio != 0;
    };
    bool need_preempt = (locked_cur >= g_task_count ||
                         !g_tasks[locked_cur].runnable() ||
                         g_tasks[locked_cur].time_slice == 0 ||
                         (makes_way(g_tasks[locked_cur]) && pick_woken(cpu, locked_cur, goes_first) != kNoTask));
    if (tick && locked_cur < g_task_count) g_tasks[locked_cur].computes = true;
    if (!need_preempt) {
        for (uint32_t i : tasks_in(TaskState::kRunnable)) {
            if (i != locked_cur && task_eligible_for_cpu(i, cpu) &&
                outranks(g_tasks[i], g_tasks[locked_cur])) {
                need_preempt = true;
                break;
            }
        }
    }
    if (!need_preempt && g_tasks[locked_cur].rt_prio == 0) {
        for (size_t i = 0; i < g_services.size(); ++i) {
            if (g_services[i].active && g_services[i].head != g_services[i].tail) {
                const size_t owner = g_services[i].owner_task_idx;
                if (owner != locked_cur && task_eligible_for_cpu(owner, cpu)) {
                    need_preempt = true;
                    break;
                }
            }
        }
    }
    if (need_preempt) {
        schedule_next();
    }
}

intptr_t on_syscall(hal::Word num, hal::Word arg0, hal::Word /*arg1*/, hal::Word /*arg2*/) {
    if (num == static_cast<hal::Word>(abi::Syscall::kRingEnter)) {
        KernLockGuard guard;
        const hal::CpuId cpu = current_cpu();
        ++g_per_cpu[cpu].syscalls;
        Task* caller = current_task();
        if (!caller) return abi::kErrInval;
        const size_t caller_idx = g_per_cpu[cpu].current_idx;
        const auto switches = g_per_cpu[cpu].switches;
        // The idle scheduler drops the lock. Another CPU may reap the
        // caller and reuse its slot, or run it through a different syscall.
        // HALs compare frame pointers, so preserve the new frame's return
        // register even if the slot address happens to match.
        auto resume_result = [&](intptr_t result) {
            if (g_per_cpu[cpu].switches != switches && g_per_cpu[cpu].current_idx == caller_idx)
                return static_cast<intptr_t>(g_hal->ctx_get_retval(&caller->ctx));
            return result;
        };
        // A remote signal may have terminated the caller while this CPU
        // was entering the kernel, before the reschedule IPI arrived.
        if (caller->ending) {
            schedule_next();
            return resume_result(0);
        }
        if (caller->ctx.step) { // the call is the stepped instruction: the task stops once it is done or waits
            set_step(*caller, false);
            (void)debug_report(*caller, abi::kDebugStepped, 0, 0);
        }
        const bool in_signal = caller->in_signal;
        const intptr_t result = handle_ring_enter(static_cast<hal::VirtAddr>(arg0));
        if (g_per_cpu[cpu].switches == switches && g_per_cpu[cpu].current_idx == caller_idx) {
            if (g_place_due && caller->runnable()) hold_ready_task(*caller, g_per_cpu[cpu], cpu);
            if (!caller->runnable()) {
                if (g_hal->ctx_set_retval) g_hal->ctx_set_retval(&caller->ctx, result);
                // A signal that came while the call was entered ends the wait like a later one.
                deliver_pending_signal(*caller);
                if (!caller->runnable()) {
                    schedule_next();
                    return resume_result(result);
                }
                if (caller->in_signal && g_hal->ctx_get_retval) return static_cast<intptr_t>(g_hal->ctx_get_retval(&caller->ctx));
                return resume_result(result);
            }
            if (!in_signal && caller->in_signal && g_hal->ctx_set_retval) {
                g_hal->ctx_set_retval(&caller->saved_sig_ctx, result);
                return static_cast<intptr_t>(g_hal->ctx_get_retval(&caller->ctx));
            }
            if (caller->pending_sig_mask != 0 && takes_signals(*caller)) {
                if (g_hal->ctx_set_retval) {
                    g_hal->ctx_set_retval(&caller->ctx, static_cast<hal::Word>(result));
                }
                deliver_pending_signal(*caller);
                // SIGTSTP only sets the stopped flag, so test runnable() rather than the state.
                if (!caller->runnable()) {
                    schedule_next();
                } else if (caller->in_signal && g_hal->ctx_get_retval) {
                    return static_cast<intptr_t>(g_hal->ctx_get_retval(&caller->ctx));
                }
            }
        }
        return resume_result(result);
    }
    return abi::kErrNotImpl;
}

PageFault fault_user_page(Task* t, hal::VirtAddr page_va, bool for_write) {
    const uint32_t page_sz = g_boot->page_size;
    Task& vt = process_of(t);
    // 1. VMA-backed demand paging (lazy anon, lazy stack, demand-paged file) & VMA CoW write faults.
    const size_t vi = vt.vm.first_extent_above(page_va, page_sz);
    if (g_hal->aspace_query_page != nullptr && vi < vt.vm.vmas.size() && vt.vm.vmas[vi].start <= page_va) {
        Vma& v = vt.vm.vmas[vi];
        if (v.has_guard && page_va == v.end) return PageFault::kRefused; // Guard page: always trap!
        const uint32_t orig_flags = static_cast<uint32_t>(v.flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec));
        if (orig_flags == 0 || (for_write && (orig_flags & hal::kMapWrite) == 0)) return PageFault::kRefused;
        hal::PhysAddr old_pa = 0;
        uint32_t hw_flags = 0;
        if (g_hal->aspace_query_page(t->aspace, page_va, &old_pa, &hw_flags) && old_pa != 0) {
            // Resident page: resolve CoW write fault if VMA is writable + CoW
            if ((v.flags & kPageFlagCow) != 0 && (orig_flags & hal::kMapWrite) != 0 &&
                (hw_flags & hal::kMapWrite) == 0) {
                if (g_pmm.ref_count(old_pa) <= 1) {
                    g_hal->aspace_map_page(t->aspace, page_va, old_pa, orig_flags);
                    ++g_cow_faults;
                    return PageFault::kResolved;
                }
                const hal::PhysAddr new_pa = g_pmm.alloc_page(kern::PageUse::kUser);
                if (new_pa == 0) return PageFault::kNoPage;
                if (g_hal->copy_from_user(g_fork_page_buf, page_va, page_sz)) {
                    g_hal->phys_write(new_pa, g_fork_page_buf, page_sz);
                    if (g_hal->aspace_map_page(t->aspace, page_va, new_pa, orig_flags)) {
                        tlb_shootdown_broadcast(t->aspace);
                        g_pmm.free_page(old_pa);
                        ++g_cow_faults;
                        return PageFault::kResolved;
                    }
                }
                g_pmm.free_page(new_pa);
            }
            return PageFault::kRefused;
        }
        // Non-resident page inside VMA: demand-zero or demand-paged file fill
        const hal::PhysAddr new_pa = g_pmm.alloc_page(kern::PageUse::kUser);
        if (new_pa == 0) return PageFault::kNoPage;
        g_hal->phys_zero(new_pa, page_sz);
        if (v.kind == VmaKind::kFile && v.mod_idx < g_boot->module_count) {
            const hal::BootModule& m = g_boot->modules[v.mod_idx];
            const size_t off = v.file_off + static_cast<size_t>(page_va - v.start);
            if (off < m.size) {
                size_t cn = m.size - off;
                if (cn > page_sz) cn = page_sz;
                g_hal->phys_write(new_pa, m.data + off, cn);
            }
        }
        if (map_filled_page(t->aspace, page_va, new_pa, orig_flags)) {
            ++g_demand_faults;
            if (page_va >= user_stack_low()) ++g_stack_grows;
            return PageFault::kResolved;
        }
        g_pmm.free_page(new_pa);
        return PageFault::kNoPage; // for the page table
    }
    for (size_t i = 0; i < vt.owned.size(); ++i) {
        if (vt.owned[i].pa != 0 && vt.owned[i].va == page_va &&
            (vt.owned[i].flags & kPageFlagCow) != 0) {
            const hal::PhysAddr old_pa = vt.owned[i].pa;
            const uint32_t orig_flags = static_cast<uint32_t>(vt.owned[i].flags & ~kPageFlagCow);
            if (for_write && (orig_flags & hal::kMapWrite) == 0) return PageFault::kRefused;
            if (g_pmm.ref_count(old_pa) <= 1) {
                g_hal->aspace_map_page(t->aspace, page_va, old_pa, orig_flags);
                vt.owned[i].flags = static_cast<uint8_t>(orig_flags);
                ++g_cow_faults;
                return PageFault::kResolved;
            }
            const hal::PhysAddr new_pa = g_pmm.alloc_page(kern::PageUse::kUser);
            if (new_pa == 0) return PageFault::kNoPage;
            if (g_hal->copy_from_user(g_fork_page_buf, page_va, page_sz)) {
                g_hal->phys_write(new_pa, g_fork_page_buf, page_sz);
                if (g_hal->aspace_map_page(t->aspace, page_va, new_pa, orig_flags)) {
                    tlb_shootdown_broadcast(t->aspace);
                    g_pmm.free_page(old_pa);
                    vt.owned[i].pa = new_pa;
                    vt.owned[i].flags = static_cast<uint8_t>(orig_flags);
                    ++g_cow_faults;
                    return PageFault::kResolved;
                }
            }
            g_pmm.free_page(new_pa);
            return PageFault::kRefused;
        }
        // Demand-zero lazy kMap reservation: allocate and zero physical page on first touch.
        if (vt.owned[i].pa == 0 && vt.owned[i].va == page_va &&
            (vt.owned[i].flags & kPageFlagLazy) != 0) {
            const uint32_t orig_flags = static_cast<uint32_t>(vt.owned[i].flags & ~kPageFlagLazy);
            if (for_write && (orig_flags & hal::kMapWrite) == 0) return PageFault::kRefused;
            const hal::PhysAddr new_pa = g_pmm.alloc_page(kern::PageUse::kUser);
            if (new_pa == 0) return PageFault::kNoPage;
            g_hal->phys_zero(new_pa, page_sz);
            if (map_filled_page(t->aspace, page_va, new_pa, orig_flags)) {
                vt.owned[i].pa = new_pa;
                vt.owned[i].flags = static_cast<uint8_t>(orig_flags);
                ++g_demand_faults;
                return PageFault::kResolved;
            }
            g_pmm.free_page(new_pa);
            return PageFault::kNoPage; // for the page table
        }
    }
    return PageFault::kRefused;
}

// Another thread resolved the same fault first, or this CPU had an old translation: try the access again. The page
// comes back here without a change in between when the access itself is not allowed.
bool fault_was_raced(Task* t, hal::VirtAddr page_va) {
    hal::PhysAddr pa = 0;
    uint32_t flags = 0;
    if (!g_hal->aspace_query_page || !g_hal->aspace_query_page(t->aspace, page_va, &pa, &flags) || pa == 0) return false;
    const uint32_t changes = process_of(t).page_changes;
    if (t->raced_page == page_va && t->raced_changes == changes) return false;
    t->raced_page = page_va;
    t->raced_changes = changes;
    return g_hal->aspace_map_page(t->aspace, page_va, pa, flags); // drops the old translation
}

bool fault_user_range(Task* t, hal::VirtAddr va, size_t len, bool for_write) {
    if (!t || len == 0) return false;
    const hal::VirtAddr end = va + len;
    if (end < va) return false;
    const hal::VirtAddr ubase = g_boot->user_vbase;
    const hal::VirtAddr uend = ubase + g_boot->user_vsize;
    if (va < ubase || end > uend) return false;
    const uint32_t page_sz = g_boot->page_size;
    hal::VirtAddr page_va = va & ~static_cast<hal::VirtAddr>(page_sz - 1u);
    while (page_va < end) {
        bool resident = false;
        if (g_hal->aspace_query_page != nullptr) {
            hal::PhysAddr pa = 0;
            uint32_t hw_flags = 0;
            if (g_hal->aspace_query_page(t->aspace, page_va, &pa, &hw_flags) && pa != 0 &&
                (!for_write || (hw_flags & hal::kMapWrite) != 0)) {
                resident = true;
            }
        }
        if (!resident) {
            if (fault_user_page(t, page_va, for_write) != PageFault::kResolved) return false;
            ++process_of(t).page_changes;
        }
        const hal::VirtAddr next = page_va + page_sz;
        if (next < page_va) break;
        page_va = next;
    }
    return true;
}

// Fault report detail: saved user registers and the words at the user stack pointer, for
// symbolizing with llvm-addr2line. Lines are filled before teardown while the aspace is current.
struct FaultDetail {
    static constexpr uint32_t kStackWords = 16;
    static constexpr uint32_t kScanWords = 2048; // stack window searched for return addresses
    static constexpr uint32_t kTraceMax = 24;
    static constexpr uint32_t kLines = 14; // registers (<= ~45 per arch), stack words and trace, ~10 per line
    KlogBuf line[kLines];
    uint32_t n = 0;

    KlogBuf& open(const char* tag) {
        KlogBuf& b = line[n < kLines ? n++ : kLines - 1];
        b.puts(tag);
        return b;
    }
    KlogBuf& room(KlogBuf& b, const char* tag, size_t need) {
        if (b.len + need < sizeof(b.data)) return b;
        b.putc('\n');
        return n < kLines ? open(tag) : b;
    }
    void collect(const Task& t) {
        if (!g_hal->ctx_reg) return;
        hal::VirtAddr sp = 0;
        hal::CtxReg r{};
        KlogBuf* b = &open("[kern]   regs:");
        for (uint32_t i = 0; g_hal->ctx_reg(&t.ctx, i, r); ++i) {
            if (r.role == hal::RegRole::kSp) sp = r.value;
            b = &room(*b, "[kern]   regs:", 6 + 2 * sizeof(hal::Word) + 4);
            b->putc(' '), b->puts(r.name), b->putc('='), b->put_hex(r.value);
        }
        b->putc('\n');
        if (!sp) return;
        b = &open("[kern]   stack sp=");
        b->put_hex(sp), b->putc(':');
        for (uint32_t i = 0; i < kStackWords; ++i) {
            hal::Word w = 0;
            if (!g_hal->copy_from_user(&w, sp + i * sizeof(w), sizeof(w))) break; // only resident pages
            b = &room(*b, "[kern]   stack:", 2 * sizeof(hal::Word) + 4);
            b->putc(' '), b->put_hex(w);
        }
        b->putc('\n');
        // Words in the code span above sp are likely return addresses: an unwinder-free backtrace
        const Task& img = process_of(&t); // threads run their leader's image
        if (img.code_hi <= img.code_lo) return;
        b = &open("[kern]   trace (code ");
        b->put_hex(img.code_lo), b->putc('-'), b->put_hex(img.code_hi), b->puts("):");
        uint32_t found = 0;
        for (uint32_t i = 0; i < kScanWords && found < kTraceMax; ++i) {
            hal::Word w = 0;
            if (!g_hal->copy_from_user(&w, sp + i * sizeof(w), sizeof(w))) break;
            if (w < img.code_lo || w >= img.code_hi) continue;
            b = &room(*b, "[kern]   trace:", 2 * sizeof(hal::Word) + 4);
            b->putc(' '), b->put_hex(w);
            ++found;
        }
        b->putc('\n');
    }
    void reset() {
        for (uint32_t i = 0; i < n; ++i) line[i].len = 0;
        n = 0;
    }
};
// Per CPU: a fault report is too large for the trap stack and outlives the lock release while logging.
FaultDetail* g_fault_detail = nullptr;

bool on_debug_trap(hal::DebugTrap kind) {
    KernLockGuard guard;
    Task* t = current_task();
    if (!t) return false;
    if (t->stopped && kind == hal::DebugTrap::kBreakpoint) { // stopped meanwhile: it comes back here later
        schedule_next();
        return true;
    }
    const bool step = kind == hal::DebugTrap::kStep;
    if (step) {
        if (!t->ctx.step) return false;
        set_step(*t, false);
    }
    if (!debug_report(*t, step ? abi::kDebugStepped : abi::kDebugBreak, 0, 0) && !step && !t->ending) return false;
    if (!t->runnable()) schedule_next();
    return true;
}

void on_user_fault(hal::Word cause, hal::VirtAddr pc, hal::VirtAddr fault_addr) {
    KernLockGuard guard;
    Task* t = current_task();
    if (!t || !t->runnable()) {
        schedule_next();
        return;
    }
    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr page_va = fault_addr & ~static_cast<hal::VirtAddr>(page_sz - 1);
    const PageFault res = fault_user_page(t, page_va, false);
    if (res == PageFault::kResolved) {
        ++process_of(t).page_changes;
        return;
    }
    if (fault_was_raced(t, page_va)) return;
    if (debug_report(*t, abi::kDebugFault, static_cast<uint32_t>(cause), fault_addr)) {
        schedule_next();
        return;
    }
    {
        KlogBuf log;
        log.puts(res == PageFault::kNoPage ? "[kern] no free page: killing task #" : "[kern] user fault isolated! killing task #");
        log.put_uint(t->id);
        log.puts(" (");
        log.puts(t->name);
        log.puts(") cause=");
        log.put_hex(cause);
        log.puts(" pc=");
        log.put_hex(pc);
        log.puts(" addr=");
        log.put_hex(fault_addr);
        log.putc('\n');
        FaultDetail& detail = g_fault_detail[current_cpu()];
        detail.reset();
        detail.collect(*t);
        Task& p = process_of(t);
        (void)begin_exit(p, 128u + static_cast<uint32_t>(cause & 0x7Fu), abi::kSigSegv);
        klog_emit_unlocked_kern(log);
        for (uint32_t i = 0; i < detail.n; ++i) klog_emit_unlocked_kern(detail.line[i]);
        finish_exit(p);
    }
    schedule_next();
}

void on_ipi(hal::CpuId cpu_id) {
    if (cpu_id >= g_cpu_limit) return;
    __atomic_fetch_add(&g_per_cpu[cpu_id].ipi_count, 1u, __ATOMIC_RELAXED);
    // 1. Lock-free TLB shootdown + IPI mailbox (ping/pong, remote-read).
    //    MUST NOT acquire g_kern_lock here to avoid deadlock with a sender holding g_kern_lock.
    service_pending_tlb_shootdown(cpu_id);
    service_cpu_reg_request(cpu_id);
    service_mailbox(cpu_id);
    // 2. If this CPU is idle in wait_for_interrupt(), returning wakes the idle loop cleanly.
    if (__atomic_load_n(&g_per_cpu[cpu_id].idle, __ATOMIC_ACQUIRE) != 0u) return;
    // 3. If running a user task and a reschedule/signal/kill was requested, handle under g_kern_lock.
    if (__atomic_exchange_n(&g_per_cpu[cpu_id].need_resched, 0u, __ATOMIC_ACQ_REL) != 0u) {
        KernLockGuard guard;
        const size_t cur_idx = g_per_cpu[cpu_id].current_idx;
        if (cur_idx < g_task_count) {
            Task& cur = g_tasks[cur_idx];
            deliver_pending_signal(cur);
            if (!cur.runnable() || !affinity(cur).test(cpu_id)) {
                schedule_next();
                return;
            }
        }
        for (uint32_t i : tasks_in(TaskState::kRunnable)) {
            if (i != cur_idx && task_eligible_for_cpu(i, cpu_id)) {
                schedule_next();
                return;
            }
        }
    }
}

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
    start_ticks(cpu_id);
    kern_lock_acquire();
    schedule_next();
    kern_lock_release();
    g_hal->task_run_current();
}

// Zeroed kernel array that lives as long as the kernel.
template <typename T>
T* boot_array(size_t n) {
    const size_t pages = (n * sizeof(T) + kern::Pmm::kPageSize - 1u) / kern::Pmm::kPageSize;
    const hal::PhysAddr pa = g_pmm.alloc_contiguous(pages);
    if (pa == 0) return nullptr;
    auto* p = reinterpret_cast<uint8_t*>(kern::PageHeap::direct_base + static_cast<uintptr_t>(pa));
    for (size_t i = 0; i < pages * kern::Pmm::kPageSize; ++i) p[i] = 0;
    return reinterpret_cast<T*>(p);
}

// Sizes everything the kernel keeps per CPU; without memory for all CPUs only the boot CPU is used.
void init_per_cpu(uint32_t cpus) {
    const size_t words = kern::CpuSet::words_for(cpus);
    constexpr size_t kSets = 3u;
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
    auto* bits = boot_array<kern::TaskSet::Word>(words * (kStates + 4u + kSchedLevels));
    chunks_ = boot_array<Task*>((limit + kChunk - 1u) / kChunk);
    if (!bits || !chunks_) return false;
    for (size_t i = 0; i < kStates; ++i) g_in_state[i].attach(bits + i * words, static_cast<uint32_t>(limit));
    g_timed.attach(bits + kStates * words, static_cast<uint32_t>(limit));
    g_unreclaimed.attach(bits + (kStates + 1u) * words, static_cast<uint32_t>(limit));
    g_woken.attach(bits + (kStates + 2u) * words, static_cast<uint32_t>(limit));
    g_to_place.attach(bits + (kStates + 3u) * words, static_cast<uint32_t>(limit));
    for (size_t i = 0; i < kSchedLevels; ++i) g_ready[i].attach(bits + (kStates + 4u + i) * words, static_cast<uint32_t>(limit));
    limit_ = limit;
    cpu_words_ = kern::CpuSet::words_for(cpus);
    return true;
}

bool TaskTable::grow() {
    if (count_ >= limit_) return false;
    // Zeroed memory is a valid unused Task.
    auto* mem = boot_array<uint8_t>(kChunk * (sizeof(Task) + cpu_words_ * sizeof(kern::CpuSet::Word)));
    if (!mem) return false;
    auto* chunk = reinterpret_cast<Task*>(mem);
    auto* words = reinterpret_cast<kern::CpuSet::Word*>(mem + kChunk * sizeof(Task));
    chunks_[count_ / kChunk] = chunk;
    for (size_t i = 0; i < kChunk && count_ < limit_; ++i, ++count_) {
        chunk[i].slot = static_cast<uint32_t>(count_);
        chunk[i].rt_prio = 0;
        chunk[i].cpus.attach(words + i * cpu_words_, cpu_words_);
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
    kwrite("[kern] tasks: limit=");
    kwrite_uint(static_cast<uint32_t>(limit));
    kwrite("\n");
}

// Links the online threads of each core into a ring.
void link_smt_siblings() {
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
    kwrite("[smp] smt: cores=");
    kwrite_uint(cores);
    kwrite(" threads=");
    kwrite_uint(g_online_cpu_count);
    kwrite("\n");
}

// Starts the CPUs one after another; each must answer an IPI before the scheduler may use it.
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
        kwrite("[smp] cpu");
        kwrite_uint(c);
        kwrite(": ");
        kwrite(why);
        kwrite("\n");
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
    kwrite("[smp] online_cpus=");
    kwrite_uint(g_online_cpu_count);
    kwrite(" mask=");
    cpuset_hex(g_online_cpus, [](char ch) { kwrite_buf(&ch, 1); });
    if (failed != 0) {
        kwrite(" failed=");
        kwrite_uint(failed);
    }
    kwrite(ipi_all_ok ? " ipi_all=OK (symmetric SMP scheduler)\n" : " ipi_all=FAIL\n");
    link_smt_siblings();
}

// True when no function wants an interrupt whose driver listens to this line. One without a driver is switched off.
bool irq_without_source(uint32_t irq) {
    for (PciDevice& d : g_pci_devs) {
        if (d.msi_enabled != 0 || (d.irq != irq && d.intx_irq != irq)) continue;
        if (!d.intx_status) return false; // it cannot tell
        const uint32_t cs = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand);
        if ((cs & abi::kPciCmdIntxOff) != 0 || (cs >> 16 & abi::kPciStsInterrupt) == 0) continue;
        if (!pci_irq_claimed(d)) {
            const uint32_t cmd = (cs & 0xFFFFu) | abi::kPciCmdIntxOff;
            g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, cmd);
            d.cmd = static_cast<uint16_t>(cmd);
            kern::String out;
            out.fmt("[kern] irq %u: switched off in %02x:%02x.%u, which has no driver for it\n", irq, d.bus, d.slot, d.func);
            kwrite(out.c_str());
        } else if (d.irq != irq) {
            continue; // the driver has kept the line it got at the start
        }
        return false;
    }
    // Other sources than PCI functions cannot tell either.
    for (const IrqClaim& c : g_irq_lines[irq].claims) {
        bool pci = false;
        for (const PciDevice& d : g_pci_devs) pci |= d.msi_enabled == 0 && (d.irq == irq || d.intx_irq == irq) && pci_driven_by(d, c.slot);
        if (!pci) return false;
    }
    return true;
}

// Finds an interrupt that returns at once although every driver has seen it, as with a wrong route or polarity.
void irq_look_for_stray(uint32_t irq, IrqLine& line) {
    if (!line.routed || line.limited || ++line.fires % kIrqLookEvery != 0) return;
    if (!irq_without_source(irq)) {
        line.stray = 0;
        return;
    }
    if (line.stray++ == 0) line.stray_tick = g_timer_ticks;
    if (line.stray < kIrqStrayLooks) return;
    line.stray = 0;
    if (g_timer_ticks - line.stray_tick > kIrqStrayTicks) return;
    line.limited = true;
    kern::String out;
    out.fmt("[kern] irq %u: never ends, now opened every %u ms only\n", irq, static_cast<uint32_t>(kIrqShareGraceTicks * 10u));
    kwrite(out.c_str());
}

// An MSI source that keeps firing while no claimant looks is masked and held like a shared line (kern lock held)
void msi_check_storm(uint32_t irq, IrqLine& line) {
    if (line.msi == kMsiNone) return;
    for (const IrqClaim& c : line.claims) {
        if (!c.pending) {
            line.unserviced = 0; // a claimant has looked since the last
            return;
        }
    }
    if (line.msi_tick != g_timer_ticks) {
        line.msi_tick = g_timer_ticks;
        line.unserviced = 0;
    }
    if (++line.unserviced < kIrqMsiStorm) return;
    msi_set_masked(line, true);
    if (line.claims.empty()) return;
    if (!line.held && !g_held_irqs.push_back(irq)) return msi_set_masked(line, false);
    line.msi_storm = line.held = true;
    note_timer_deadline(time_of_tick(line.fire_tick + kIrqShareGraceTicks));
}

// Reports once that a stormy MSI source is still unserviced when its grace period ends
void msi_log_storm(uint32_t irq, IrqLine& line) {
    if (!line.msi_storm || line.msi_logged) return;
    for (const IrqClaim& c : line.claims) if (!c.pending) return;
    line.msi_logged = true;
    kern::String out;
    out.fmt("[kern] irq %u (%02x:%02x.%u): MSI fires without its driver looking, now opened every %u ms only\n", irq,
            line.msi_bus, line.msi_slot, line.msi_func, static_cast<uint32_t>(kIrqShareGraceTicks * 10u));
    kwrite(out.c_str());
}

// Marks the interrupt pending for every claimant and wakes those waiting for it; true when one should preempt
bool irq_wake_claims(uint32_t irq, hal::CpuId cpu) {
    const size_t cur = g_per_cpu[cpu].current_idx;
    const bool has_cur = cur < g_task_count;
    bool preempt = false;
    for (IrqClaim& c : g_irq_lines[irq].claims) {
        c.pending = true;
        Task& t = g_tasks[c.slot];
        if (t.state != TaskState::kBlocked || (t.blocked_irq != static_cast<int32_t>(irq) && t.blocked_irq != kBlockedAnyIrq)) continue;
        t.set_state(TaskState::kRunnable);
        c.woken = true;
        t.blocked_irq = -1;
        t.blocked_svc_idx = -1;
        t.sleep_until = 0;
        if (has_cur && task_eligible_for_cpu(c.slot, cpu) && pick_idle_cpu(t) == kern::CpuSet::kNone) {
            if (g_tasks[cur].rt_prio != 0) {
                if (t.rt_prio != 0 && outranks(t, g_tasks[cur])) preempt = true;
            } else if (makes_way(g_tasks[cur]) || t.rt_prio != 0) {
                preempt = true;
            }
        }
        kick_idle_cpu_for(c.slot);
    }
    return preempt;
}

void on_irq(hal::IrqId irq) {
    KernLockGuard guard;
    if (irq >= g_irq_lines.size()) return;
    IrqLine& line = g_irq_lines[irq];
    line.fire_tick = g_timer_ticks;
    irq_look_for_stray(irq, line);
    msi_check_storm(irq, line);
    const hal::CpuId cpu = current_cpu();
    const bool preempt = irq_wake_claims(irq, cpu);
    const bool idle = __atomic_load_n(&g_per_cpu[cpu].idle, __ATOMIC_ACQUIRE) != 0u;
    if (preempt && !idle) schedule_next();
}

hal::PhysAddr pmm_alloc_pt_page() {
    const hal::PhysAddr pa = g_pmm.alloc_page(kern::PageUse::kPageTable);
    if (pa != 0) __atomic_fetch_add(&g_pt_pages_alloc, 1u, __ATOMIC_RELAXED);
    return pa;
}

void pmm_free_pt_page(hal::PhysAddr pa) {
    if (pa != 0) {
        if (g_pt_pages_alloc > 0) --g_pt_pages_alloc;
        g_pmm.free_page(pa);
    }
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
};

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
    const hal::VirtAddr pie_bias = boot.user_vbase + 0x40000 + ((id & 7u) * 0x10000);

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
    t.caps = caps;
    t.uid = parent ? parent->uid : 0;
    t.gid = parent ? parent->gid : 0;
    t.exit_code = 0;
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
    t.working_at = 0;
    if (!is_server) g_seen_client_task = true;
    t.owned.transfer_from(g_pmm, loaded.pages);
    t.code_lo = loaded.code_lo, t.code_hi = loaded.code_hi;
    t.pinned_ring_va = 0;
    t.pinned_ring_ptr = nullptr;
    size_t ni = 0;
    while (ni + 1 < sizeof(t.name) && mod_name[ni] != '\0') {
        t.name[ni] = mod_name[ni];
        ++ni;
    }
    t.name[ni] = '\0';
    t.reserve_stdio = false;
    release_task_strings(t);
    bool str_ok = pack_args(t.args, args_blk);
    if (str_ok && parent && !process_of(parent).env.empty()) str_ok = t.env.assign(process_of(parent).env);
    if (str_ok) {
        str_ok = (parent && !process_of(parent).cwd.empty()) ? t.cwd.assign(process_of(parent).cwd) : t.cwd.assign("/", 1);
    }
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
    t.child_cpu_ticks = 0;
    t.syscalls = 0;
    t.switches = 0;
    t.nice = parent ? parent->nice : 0;
    t.rt_prio = 0;
    t.time_slice = slice_for(t);
    inherit_affinity(t, parent);
    t.running_on_cpu = -1;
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
    {
        KlogBuf log;
        log.puts("[kern] spawned task #");
        log.put_uint(id);
        log.puts(" (");
        log.puts(mod_name);
        log.puts(") aspace=");
        log.put_uint(aspace);
        log.puts(" entry=");
        log.put_hex(loaded.entry);
        log.putc('\n');
        klog_emit_unlocked_kern(log);
    }
    t.set_state(TaskState::kRunnable);
    return true;
}

} // namespace

extern "C" [[noreturn]] void kern_main(const hal::HalOps& ops,
                                          const hal::BootInfo& boot) {
    g_hal = &ops;
    g_boot = &boot;
    g_tick_interval = boot.timer_freq_hz / 100u;
    g_brief_idle = boot.timer_freq_hz / 5000u;
    g_hold_time = boot.timer_freq_hz / 4000u;
    g_clock_start = ops.timer_now();
    g_clock_due = g_clock_start + g_tick_interval;
    if (g_hal->rtc_unix_secs) g_rtc_base_secs = g_hal->rtc_unix_secs();

    kwrite("[kern] krnl booting on ");
    kwrite(boot.arch_name);
    kwrite(" (");
    kwrite_uint(boot.word_bits);
    kwrite("-bit) / ");
    kwrite(boot.platform_name);
    kwrite(" " KRNL_VERSION " (" KRNL_GIT_REV ", " __DATE__ " " __TIME__ ")\n");
    if (ops.boot_report) ops.boot_report(kwrite_buf);

    g_pmm.init(boot.mem_regions, boot.mem_region_count, boot.phys_map_base, boot.cpu_count, boot.dma_limit);
    kern::String::set_allocator(&g_pmm, boot.phys_map_base);
    kern::PageHeap::direct_base = boot.phys_map_base;
    g_pmm.set_cpu_id_fn(ops.cpu_id);
    kern::PageHeap::pmm = &g_pmm;
    init_per_cpu(boot.cpu_count);
    init_limits(g_cpu_limit);
    enumerate_pci_bus();
    enumerate_device_tree();
    g_isa_dev_count = kern::isa::enumerate_isa_bus(g_isa_devs, kern::isa::kMaxIsaDevices, &g_isapnp_rd_port);
    if (g_dt_node_count > 0) {
        kwrite("[kern] fdt: nodes=");
        kwrite_uint(g_dt_node_count);
        kwrite(" devs=");
        kwrite_uint(g_dt_bus_devs.size());
        kwrite("\n");
    }
    if (g_isa_dev_count > 0) {
        kwrite("[kern] isa: devices=");
        kwrite_uint(g_isa_dev_count);
        if (g_isapnp_rd_port != 0) {
            kwrite(" isapnp_rd=");
            kwrite_hex(g_isapnp_rd_port);
        }
        kwrite("\n");
    }
    kwrite("[kern] pmm: regions=");
    kwrite_uint(boot.mem_region_count);
    kwrite(" usable_kib=");
    kwrite_uint(g_pmm.total_usable_bytes() >> 10);
    kwrite(" free_pages=");
    kwrite_uint(g_pmm.free_pages());
    kwrite(" cpus=");
    kwrite_uint(boot.cpu_count);
    if (boot.blk_irq || boot.net_irq) {
        kwrite(" blk_irq=");
        kwrite_uint(boot.blk_irq);
        kwrite(" net_irq=");
        kwrite_uint(boot.net_irq);
    }
    kwrite("\n");

    init_vdso_clock(boot);
    ops.register_callbacks(&g_callbacks);
    if (ops.cpu_topology) ops.cpu_topology(&g_per_cpu[boot.boot_cpu_id].topo);

    if (boot.cpu_count > 1 && ops.cpu_start) {
        start_secondary_cpus(ops, boot);
        // More devices than the boot CPU has vectors.
        for (PciDevice& d : g_pci_devs) if (!d.msi_enabled) (void)pci_configure_msi(d);
    }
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
                               kCapSpawn | kCapBind | kCapSuper | abi::kCapHwmon;
    spawn_elf_task(boot, 0, "init", init_caps, true);

    g_per_cpu[boot.boot_cpu_id].current_idx = 0;
    g_tasks[0].running_on_cpu = static_cast<int32_t>(boot.boot_cpu_id);
    g_tasks[0].last_cpu = boot.boot_cpu_id;
    ops.task_set_current(&g_tasks[0].ctx, g_tasks[0].aspace);

    // Release secondary CPUs into the unified symmetric SMP scheduler.
    __atomic_store_n(&g_smp_sched_ready, 1u, __ATOMIC_RELEASE);
    if (g_online_cpu_count > 1u && ops.ipi_send) {
        g_online_cpus.for_each([&](uint32_t c) {
            if (c != boot.boot_cpu_id) ops.ipi_send(c);
        });
    }

    start_ticks(boot.boot_cpu_id);

    kwrite("[kern] starting multi-server user space...\n");
    ops.task_run_current();

    for (;;) {
    }
}

