// Microkernel core: IoRing dispatcher, IPC, capabilities, VMM, and scheduler
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/hwreg.h"
#include "abi/isa.h"
#include "abi/pci.h"
#include "abi/ring.h"
#include "abi/syscall.h"
#include "elf.h"
#include "hal/fdt.h"
#include "hal/hal.h"
#include "isapnp.h"
#include "pci.h"
#include "pmm.h"
#include "spinlock.h"
#include "string.h"
#include "vec.h"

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
volatile uint64_t g_timer_ticks = 0;
volatile uint32_t g_earliest_wake_tick = 0;
// Runnable tasks, sampled every five seconds in units of 1/2048 task.
uint32_t g_load_avg[3]{};
uint64_t g_rtc_base_secs = 0;

inline void note_timer_deadline(uint64_t tick) {
    if (tick == 0) return;
    const uint32_t t32 = (tick > 0xFFFFFFFFULL) ? 0xFFFFFFFFu : static_cast<uint32_t>(tick);
    const uint32_t cur = __atomic_load_n(&g_earliest_wake_tick, __ATOMIC_RELAXED);
    if (cur == 0u || t32 < cur) {
        __atomic_store_n(&g_earliest_wake_tick, t32, __ATOMIC_RELEASE);
    }
}

constexpr size_t kMaxShmObjects = 64;
constexpr size_t kMaxShmPagesPerObj = 16;
constexpr uint64_t kShmAllowCore1 = 1ULL << 63;
constexpr uint32_t kReqOwnerCore1 = 0xFFFFFFFEu;
constexpr uint32_t kReqOwnerAny   = 0xFFFFFFFFu;
hal::PhysAddr g_shm_pages[kMaxShmObjects];
hal::PhysAddr g_shm_extra_pages[kMaxShmObjects][kMaxShmPagesPerObj];
uint8_t g_shm_page_counts[kMaxShmObjects];
uint32_t g_shm_refs[kMaxShmObjects];
uint32_t g_shm_owner[kMaxShmObjects];
uint64_t g_shm_allowed_mask[kMaxShmObjects];
uint32_t g_shm_count = 0;
uint32_t g_zero_copy_writes = 0;

constexpr size_t kMaxDelegatedIrqs = 128;
volatile uint32_t g_irq_pending_mask[kMaxDelegatedIrqs];
uint32_t g_irq_owner[kMaxDelegatedIrqs];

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
hal::CpuId g_sec_cpu_id = 1;
uint32_t g_core1_remote_reads = 0;

struct CorePmmCache {
    static constexpr size_t kCap = 16;
    hal::PhysAddr pages[kCap];
    size_t count;
};

CorePmmCache g_c1_pmm{};

constexpr size_t kKlogCap = 8192; // Keeps the boot banner across a full PCI BAR listing
char g_klog[kKlogCap];
size_t g_klog_head = 0;
size_t g_klog_len = 0;

void klog_putc_locked(char c) {
    if (g_klog_len < kKlogCap) {
        g_klog[(g_klog_head + g_klog_len) % kKlogCap] = c;
        ++g_klog_len;
    } else {
        g_klog[g_klog_head] = c;
        g_klog_head = (g_klog_head + 1) % kKlogCap;
    }
}

void kwrite_buf(const char* s, size_t len) {
    kern::SpinLockGuard guard(g_klog_lock);
    for (size_t i = 0; i < len; ++i) {
        klog_putc_locked(s[i]);
    }
    if (g_hal && g_hal->console_write) {
        g_hal->console_write(s, len);
    }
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
            uint32_t rem = 0;
            value = abi::divmod_u64_u32(value, 10, &rem);
            rev[r++] = static_cast<char>('0' + rem);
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
            uint32_t rem = 0;
            value = abi::divmod_u64_u32(value, 10, &rem);
            rev[r++] = static_cast<char>('0' + rem);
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
    kProcEnv     = 18,// Virtual /proc/env (per-task inherited environment KEY=VAL)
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
};

struct PciDevice {
    uint8_t  bus;
    uint8_t  slot;
    uint8_t  func;
    uint8_t  irq;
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
    uint8_t  hdr_type;
    uint8_t  pcie_cap;
    uint16_t rebar_cap;
    int32_t  parent;   // g_pci_devs index of the upstream bridge (-1 = root bus)
    kern::pci::Bar bars[abi::kPciNumBars];
    uint32_t owner_pid;
    abi::VirtioPciCaps virtio;
    char     driver[24];
};

// Sized from the discovered functions (PMM-backed, grows on demand).
kern::Vec<PciDevice> g_pci_devs;

#if defined(__x86_64__) || defined(__i386__)
constexpr uint32_t kMsiIrqBase  = 32u;
constexpr uint32_t kMsiIrqCount = 32u; // Dedicated IrqId 32..63 -> IDT vectors 0x40..0x5F
constexpr uint8_t  kMsiVecBase  = 0x40u;
uint32_t g_msi_alloc_bitmap = 0;

uint32_t alloc_msi_irq() {
    for (uint32_t i = 0; i < kMsiIrqCount; ++i) {
        if ((g_msi_alloc_bitmap & (1u << i)) == 0u) {
            g_msi_alloc_bitmap |= (1u << i);
            return kMsiIrqBase + i;
        }
    }
    return 0u;
}

bool pci_configure_msi(PciDevice& d) {
    if (!g_hal || !g_hal->pci_read32 || !g_hal->pci_write32 || !g_boot || g_boot->acpi_lapic_base == 0) {
        return false;
    }
    if (d.hdr_type != 0 || d.cls == abi::kPciClassBridge || d.vendor == abi::kPciVendVirtio) {
        return false;
    }
    const uint32_t msi_addr = 0xFEE00000u | ((g_boot->acpi_bsp_apic_id & 0xFFu) << 12);
    if (d.msi_cap >= 0x40u && d.msi_cap <= 0xF0u) {
        const uint32_t msi_irq = alloc_msi_irq();
        if (msi_irq == 0u) return false;
        // PCIe forbids enabling MSI and MSI-X simultaneously: explicitly disable MSI-X first.
        if (d.msix_cap >= 0x40u && d.msix_cap <= 0xF0u) {
            const uint32_t mx = g_hal->pci_read32(d.bus, d.slot, d.func, d.msix_cap);
            if ((mx & (1u << 31)) != 0u) {
                g_hal->pci_write32(d.bus, d.slot, d.func, d.msix_cap, mx & ~(1u << 31));
            }
        }
        const uint32_t w0 = g_hal->pci_read32(d.bus, d.slot, d.func, d.msi_cap);
        const uint32_t mc = (w0 >> 16) & 0xFFFFu;
        const bool is64 = (mc & (1u << 7)) != 0u;
        const bool has_pvm = (mc & (1u << 8)) != 0u;
        const uint32_t vec = static_cast<uint32_t>(kMsiVecBase) + (msi_irq - kMsiIrqBase);
        g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 4u), msi_addr);
        if (is64) {
            g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 8u), 0u);
            g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 12u), vec);
            if (has_pvm && d.msi_cap <= 0xECu) {
                g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 16u), 0u);
            }
        } else {
            g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 8u), vec);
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
        d.irq = static_cast<uint8_t>(msi_irq);
        d.msi_enabled = 1u;
        return true;
    }
#if defined(__x86_64__)
    if (d.msix_cap >= 0x40u && d.msix_cap <= 0xF0u) {
        const uint32_t tbl = g_hal->pci_read32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msix_cap + 4u));
        const uint8_t bir = static_cast<uint8_t>(tbl & 0x7u);
        const uint32_t toff = tbl & ~0x7u;
        const uint64_t bar_pa = (bir < abi::kPciNumBars && (d.bars[bir].flags & abi::kPciBarIo) == 0u)
                              ? d.bars[bir].addr : 0ULL;
        if (bar_pa != 0 && bar_pa < 0x100000000ULL && toff < 0x100000u) {
            const uint32_t msi_irq = alloc_msi_irq();
            if (msi_irq == 0u) return false;
            const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand);
            const uint32_t new_cmd = (cmd & 0xFFFFu) | abi::kPciCmdMemSpace | (1u << 10);
            g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, new_cmd);
            d.cmd = static_cast<uint16_t>(new_cmd);
            const uint32_t vec = static_cast<uint32_t>(kMsiVecBase) + (msi_irq - kMsiIrqBase);
            auto* ent = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(bar_pa + toff));
            ent[0] = msi_addr; // LAPIC MSI-X addr lo
            ent[1] = 0u;       // LAPIC MSI-X addr hi
            ent[2] = vec;      // Vector 0x40..0x5F
            ent[3] = 0u;       // Unmask vector 0
            const uint32_t w0 = g_hal->pci_read32(d.bus, d.slot, d.func, d.msix_cap);
            const uint32_t mc = ((w0 >> 16) & 0xFFFFu) & ~(1u << 14); // Clear Function Mask
            g_hal->pci_write32(d.bus, d.slot, d.func, d.msix_cap, (w0 & 0xFFFFu) | ((mc | (1u << 15)) << 16));
            d.irq = static_cast<uint8_t>(msi_irq);
            d.msi_enabled = 1u;
            return true;
        }
    }
#endif
    return false;
}
#endif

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
    d.cmd = static_cast<uint16_t>(d.cmd | abi::kPciCmdMemSpace | abi::kPciCmdBusMaster);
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
            d.irq           = static_cast<uint8_t>(routed_irq & 0xFFu);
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
            pci_assign_unset_bar0(d);
            d.owner_pid     = 0;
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
#if defined(__x86_64__) || defined(__i386__)
            (void)pci_configure_msi(d);
#endif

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

void pci_log_devices() {
    for (const PciDevice& d : g_pci_devs) {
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
        }
        if (d.pcie_cap) out += " pcie";
        if (d.rebar_cap) out.fmt(" rebar@0x%x", d.rebar_cap);
        out += "\n";
        kwrite(out.c_str());
    }
}

void enumerate_pci_bus() {
    g_pci_devs.clear();
#if defined(__x86_64__) || defined(__i386__)
    g_msi_alloc_bitmap = 0;
#endif
    enumerate_pci_bus_num(0, -1);
    pci_resize_bars();
    pci_log_devices();
}

// Flattened Device Tree (FDT) discovered platform devices and dynamic /dev/dt text.
struct DtBusDev {
    char     compat[32];
    uint64_t reg_addr;
    uint64_t reg_size;
    uint32_t irq;
};

constexpr size_t kMaxDtBusDevs = 32;
DtBusDev g_dt_bus_devs[kMaxDtBusDevs];
size_t   g_dt_bus_dev_count = 0;
uint32_t g_dt_node_count    = 0;
char*    g_dt_text          = nullptr;
size_t   g_dt_text_len      = 0;

// ISA & ISAPnP 1.0a discovered devices.
abi::IsaDevice g_isa_devs[kern::isa::kMaxIsaDevices];
size_t         g_isa_dev_count  = 0;
uint16_t       g_isapnp_rd_port = 0;

void enumerate_device_tree() {
    g_dt_bus_dev_count = 0;
    g_dt_node_count = 0;
    g_dt_text = nullptr;
    g_dt_text_len = 0;

    if (!g_boot || g_boot->platform_blob == 0) return;

    hal::fdt::FdtView fdt;
    if (!hal::fdt::FdtView::parse(static_cast<uintptr_t>(g_boot->platform_blob), fdt)) {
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
            g_dt_bus_dev_count < kMaxDtBusDevs &&
            !(n.device_type && (hal::fdt::detail::str_eq(n.device_type, "memory") ||
                                hal::fdt::detail::str_eq(n.device_type, "cpu")))) {
            DtBusDev& d = g_dt_bus_devs[g_dt_bus_dev_count++];
            size_t k = 0;
            while (k + 1 < sizeof(d.compat) && compat[k] != '\0') {
                d.compat[k] = compat[k];
                ++k;
            }
            d.compat[k] = '\0';
            d.reg_addr = reg_addr;
            d.reg_size = reg_size;
            d.irq      = has_irq ? irq : 0u;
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
    uint8_t service_idx;
    uint32_t flags;
    uint32_t server_fid;
};

enum class TaskState : uint8_t {
    kUnused   = 0,
    kRunnable = 1,
    kExited   = 2,
    kBlocked  = 3,
    kTransition = 4,
};

constexpr size_t kMaxFds = 16;
constexpr size_t kMaxTasks = 32;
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

constexpr size_t kMaxVmasPerTask = 32;
enum class VmaKind : uint8_t { kFree = 0, kAnon = 1, kFile = 2 };
struct Vma {
    VmaKind       kind;
    uint8_t       flags;     // hal::kMapRead/Write/Exec | kPageFlagLazy | kPageFlagShared | kPageFlagCow
    uint8_t       has_guard; // 1 = unmapped guard page at [end, end + page_sz)
    uint8_t       svc_fd;    // open VFS service fd for kFile (0xFF = boot module / none)
    uint32_t      file_off;  // byte offset into backing file / boot module
    uint32_t      mod_idx;   // g_boot->modules index (for boot module kFile, 0xFFFFFFFF otherwise)
    hal::VirtAddr start;     // inclusive page-aligned VA
    hal::VirtAddr end;       // exclusive page-aligned VA
};
static uint32_t g_stack_grows = 0;
constexpr size_t kMaxServices = 48;
constexpr size_t kMaxBinds = 8;
constexpr size_t kMaxTaskBinds = 8;
constexpr size_t kServiceQueueCap = 16;
constexpr size_t kMaxPipes = 32;
constexpr size_t kPipeBufCap = 256;

struct Pipe {
    bool active;
    uint32_t read_open;
    uint32_t write_open;
    uint32_t head;
    uint32_t tail;
    uint32_t passed_shm;
    uint8_t buf[kPipeBufCap];
};

struct NamespaceBind {
    bool active;
    char alias[32];
    size_t alias_len;
    char target[32];
    size_t target_len;
};

struct ServiceEndpoint {
    bool active;
    bool is_prefix;
    bool supports_batch;
    bool terminal;
    uint32_t remote_cpu;
    char path[32];
    size_t path_len;
    uint32_t owner_task_idx;
    uint32_t last_client_slot;
    abi::IpcMsg queue[kServiceQueueCap];
    uint32_t head;
    uint32_t tail;
};

bool service_is_streaming(const ServiceEndpoint& svc) {
    return str_eq(svc.path, svc.path_len, "/dev/cons") ||
           str_starts_with(svc.path, svc.path_len, "/dev/tty") ||
           str_starts_with(svc.path, svc.path_len, "/dev/hid") ||
           str_starts_with(svc.path, svc.path_len, "/dev/pty") ||
           str_eq(svc.path, svc.path_len, "/net") ||
           str_starts_with(svc.path, svc.path_len, "/net/");
}

struct Task {
    hal::TaskContext ctx;
    hal::AspaceId aspace;
    FdEntry fds[kMaxFds];
    NamespaceBind binds[kMaxTaskBinds];
    bool private_ns;
    uint8_t hidden_ns_count;
    char hidden_ns[4][32];
    uint8_t hidden_ns_len[4];
    kern::PageArray owned;
    hal::VirtAddr pinned_ring_va;
    abi::IoRing* pinned_ring_ptr;
    char name[16];
    char args[abi::kSpawnArgBytes];
    bool reserve_stdio;
    size_t args_len;
    char env[192];
    size_t env_len;
    char cwd[64];
    size_t cwd_len;
    uint32_t id;
    uint32_t parent_tid;
    uint32_t caps;
    uint16_t uid;
    uint16_t gid;
    uint32_t exit_code;
    int32_t blocked_svc_idx;
    uint32_t blocked_req_id;
    uint32_t blocked_req_owner;
    int32_t blocked_wait_tid;
    int32_t blocked_irq;
    int32_t blocked_pipe_idx;
    uint8_t blocked_pipe_dir; // 1 = read, 2 = write
    bool blocked_needs_reply;
    uint64_t blocked_deadline_ticks;
    bool blocked_xcore;
    bool pending_ipc_done;
    int32_t pending_ipc_status;
    uint8_t pending_ipc_svc;
    uint8_t pending_ipc_op;
    uint32_t pending_open_flags;
    int32_t chain_fd_plus1;
    int32_t chain_err;
    bool chain_failed;
    static constexpr size_t kMaxIpcBatch = 8;
    uint32_t batch_req_ids[kMaxIpcBatch];
    int32_t batch_results[kMaxIpcBatch];
    uint8_t batch_count;
    uint8_t batch_done;
    bool batch_ready;
    hal::VirtAddr heap_next;
    hal::VirtAddr mmap_next;
    Vma vmas[kMaxVmasPerTask];
    uint64_t sleep_until_tick;
    uint8_t sleep_op; // opcode that armed sleep_until_tick
    uint64_t alarm_tick;
    hal::VirtAddr sig_handlers[32];
    hal::VirtAddr sig_stack_top;
    uint32_t pending_sig_mask;
    bool in_signal;
    hal::TaskContext saved_sig_ctx;
    uint64_t shm_mask;
    uint64_t shm_owned_mask;
    hal::VirtAddr shm_vas[kMaxShmObjects];
    uint8_t shm_map_pages[kMaxShmObjects];
    uint32_t cpu_ticks;
    uint32_t child_cpu_ticks; // waited-for descendants, as POSIX counts them for the parent
    uint32_t syscalls;
    uint32_t switches;
    int8_t nice;
    uint8_t time_slice;
    uint8_t cpu_affinity;
    int32_t running_on_cpu;
    uint32_t last_cpu;
    hal::VirtAddr blocked_futex_va;
    bool is_server;
    bool is_thread;
    TaskState state;
    // Job control is independent of the wait reason. A concurrent syscall
    // or IPC reply can change state while the task remains stopped.
    bool stopped;
    bool runnable() const { return state == TaskState::kRunnable && !stopped; }
    char status_char() const {
        if (state == TaskState::kExited) return 'Z';
        if (stopped) return 'T';
        if (state == TaskState::kRunnable) return 'R';
        return state == TaskState::kBlocked ? 'B' : '?';
    }
};

Task g_tasks[kMaxTasks];

struct alignas(64) PerCpu {
    size_t current_idx = kMaxTasks;
    uint32_t switches = 0;
    uint32_t ticks = 0;
    uint32_t syscalls = 0;
    uint32_t ipi_count = 0;
    uint32_t tlb_flushes = 0;
    volatile uint32_t online = 0;
    volatile uint32_t idle = 0;
    volatile uint32_t need_resched = 0;
    volatile uint32_t tlb_flush_needed = 0;
    InterCoreRing to_cpu{};
    uint32_t reply_val = 0;
    volatile uint32_t reply_seq = 0;
    hal::CpuTopology topo{};
    // HAL CPU register read executed on this CPU for a requester on another CPU.
    volatile uint32_t reg_req_seq = 0;
    volatile uint32_t reg_ack_seq = 0;
    uint32_t reg_num = 0;
    int32_t reg_rc = 0;
    uint64_t reg_val = 0;
};
PerCpu g_per_cpu[hal::kMaxCpus]{};
uint32_t g_online_cpu_mask = 1u;
uint32_t g_online_cpu_count = 1u;
uint32_t g_tlb_shootdowns = 0u;
volatile uint32_t g_tlb_ack_mask = 0u;

inline hal::CpuId current_cpu() {
    if (!g_hal || !g_hal->cpu_id) return 0u;
    const hal::CpuId id = g_hal->cpu_id();
    return (id < hal::kMaxCpus) ? id : 0u;
}

// Answers a pending cross-CPU register read; lock-free, safe from IPI and lock-spin context.
inline void service_cpu_reg_request(hal::CpuId cpu_id) {
    if (cpu_id >= hal::kMaxCpus) return;
    PerCpu& pc = g_per_cpu[cpu_id];
    const uint32_t req = __atomic_load_n(&pc.reg_req_seq, __ATOMIC_ACQUIRE);
    if (req == __atomic_load_n(&pc.reg_ack_seq, __ATOMIC_RELAXED)) return;
    uint64_t v = 0;
    pc.reg_rc = g_hal->cpu_reg_read(pc.reg_num, &v);
    pc.reg_val = v;
    __atomic_store_n(&pc.reg_ack_seq, req, __ATOMIC_RELEASE);
}

inline void service_pending_tlb_shootdown(hal::CpuId cpu_id) {
    if (cpu_id >= hal::kMaxCpus) return;
    if (__atomic_exchange_n(&g_per_cpu[cpu_id].tlb_flush_needed, 0u, __ATOMIC_ACQ_REL) != 0u) {
        __atomic_fetch_add(&g_per_cpu[cpu_id].tlb_flushes, 1u, __ATOMIC_RELAXED);
        const size_t cur_idx = __atomic_load_n(&g_per_cpu[cpu_id].current_idx, __ATOMIC_ACQUIRE);
        if (cur_idx < kMaxTasks) {
            const hal::AspaceId as = __atomic_load_n(&g_tasks[cur_idx].aspace, __ATOMIC_ACQUIRE);
            if (as != hal::kInvalidAspace) {
                g_hal->aspace_switch(0);
                g_hal->aspace_switch(as);
            } else {
                g_hal->aspace_switch(0);
            }
        } else {
            g_hal->aspace_switch(0);
        }
        if (cpu_id < 32u) {
            __atomic_fetch_and(&g_tlb_ack_mask, ~(1u << cpu_id), __ATOMIC_ACQ_REL);
        }
    }
}

inline void kern_lock_acquire() {
    const hal::CpuId cpu = current_cpu();
    g_kern_lock.lock_polling([cpu]() {
        service_pending_tlb_shootdown(cpu);
        service_cpu_reg_request(cpu);
    }, &g_kern_lock_spins);
}

inline void kern_lock_release() {
    g_kern_lock.unlock();
}

class KernLockGuard {
public:
    KernLockGuard() { kern_lock_acquire(); }
    ~KernLockGuard() { kern_lock_release(); }
    KernLockGuard(const KernLockGuard&) = delete;
    KernLockGuard& operator=(const KernLockGuard&) = delete;
};

inline void klog_emit_unlocked_kern(const KlogBuf& buf) {
    if (__atomic_load_n(&g_smp_sched_ready, __ATOMIC_ACQUIRE) != 0u) {
        kern_lock_release();
        kwrite_buf(buf.data, buf.len);
        kern_lock_acquire();
    } else {
        kwrite_buf(buf.data, buf.len);
    }
}

void tlb_shootdown_broadcast(uint32_t aspace) {
#if defined(__aarch64__)
    (void)aspace;
    return; // ARM64 tlbi *is already broadcasts across all inner-shareable cores in hardware.
#else
    if (g_online_cpu_count <= 1u || !g_hal || !g_hal->ipi_send) return;
    (void)aspace;
    __atomic_fetch_add(&g_tlb_shootdowns, 1u, __ATOMIC_RELAXED);
    const hal::CpuId me = current_cpu();
    uint32_t wait_mask = 0u;
    for (uint32_t c = 0; c < hal::kMaxCpus && c < 32u; ++c) {
        if (c == me) continue;
        if (__atomic_load_n(&g_per_cpu[c].online, __ATOMIC_ACQUIRE) != 0) {
            const uint32_t bit = 1u << c;
            __atomic_fetch_or(&g_tlb_ack_mask, bit, __ATOMIC_ACQ_REL);
            __atomic_store_n(&g_per_cpu[c].tlb_flush_needed, 1u, __ATOMIC_RELEASE);
            wait_mask |= bit;
            g_hal->ipi_send(c);
        }
    }
    if (wait_mask != 0u) {
        for (uint32_t spin = 0; spin < 500000u; ++spin) {
            if ((__atomic_load_n(&g_tlb_ack_mask, __ATOMIC_ACQUIRE) & wait_mask) == 0u) break;
            kern::cpu_relax();
        }
        __atomic_fetch_and(&g_tlb_ack_mask, ~wait_mask, __ATOMIC_ACQ_REL);
    }
#endif
}
ServiceEndpoint g_services[kMaxServices];
// RecvAny visits only nonempty local queues, in ascending endpoint order.
static_assert(kMaxServices <= 64);
uint64_t g_ready_services = 0;
NamespaceBind g_binds[kMaxBinds];
Pipe g_pipes[kMaxPipes];
size_t g_task_count = 0;
bool g_seen_client_task = false;
uint32_t g_next_task_id = 0;
uint32_t g_context_switches = 0;
uint32_t g_next_req_id = 1;
uint32_t g_ipc_replies = 0;

inline size_t& current_idx_ref() {
    return g_per_cpu[current_cpu()].current_idx;
}

inline Task* current_task() {
    const size_t idx = g_per_cpu[current_cpu()].current_idx;
    return (idx < g_task_count) ? &g_tasks[idx] : nullptr;
}

void kick_idle_cpu_for(size_t task_idx) {
    if (g_online_cpu_count <= 1u || !g_hal || !g_hal->ipi_send) return;
    if (task_idx >= g_task_count) return;
    const Task& t = g_tasks[task_idx];
    if (!t.runnable() || t.running_on_cpu >= 0) return;
    const hal::CpuId me = current_cpu();
    const uint32_t aff = (t.cpu_affinity != 0) ? t.cpu_affinity : g_online_cpu_mask;
    if (t.last_cpu != me && t.last_cpu < hal::kMaxCpus &&
        (g_online_cpu_mask & (1u << t.last_cpu)) != 0 &&
        (aff & (1u << t.last_cpu)) != 0 &&
        __atomic_load_n(&g_per_cpu[t.last_cpu].idle, __ATOMIC_ACQUIRE) != 0) {
        __atomic_store_n(&g_per_cpu[t.last_cpu].need_resched, 1u, __ATOMIC_RELEASE);
        g_hal->ipi_send(t.last_cpu);
        return;
    }
    for (uint32_t c = 0; c < hal::kMaxCpus; ++c) {
        if (c == me) continue;
        if ((g_online_cpu_mask & (1u << c)) == 0) continue;
        if ((aff & (1u << c)) == 0) continue;
        if (__atomic_load_n(&g_per_cpu[c].idle, __ATOMIC_ACQUIRE) != 0) {
            __atomic_store_n(&g_per_cpu[c].need_resched, 1u, __ATOMIC_RELEASE);
            g_hal->ipi_send(c);
            return;
        }
    }
    // If the task cannot run on our CPU (e.g. pinned to Core 1 via kSpawnCore1),
    // nudge an allowed online CPU even if it is currently busy.
    if ((aff & (1u << me)) == 0) {
        for (uint32_t c = 0; c < hal::kMaxCpus; ++c) {
            if (c == me) continue;
            if ((g_online_cpu_mask & (1u << c)) == 0) continue;
            if ((aff & (1u << c)) == 0) continue;
            __atomic_store_n(&g_per_cpu[c].need_resched, 1u, __ATOMIC_RELEASE);
            g_hal->ipi_send(c);
            return;
        }
    }
}

inline bool task_eligible_for_cpu(size_t idx, hal::CpuId cpu) {
    if (idx >= g_task_count) return false;
    const Task& t = g_tasks[idx];
    if (!t.runnable()) return false;
    if (t.running_on_cpu != -1 && t.running_on_cpu != static_cast<int32_t>(cpu)) return false;
    const uint32_t aff = (t.cpu_affinity != 0) ? t.cpu_affinity : g_online_cpu_mask;
    return (aff & (1u << cpu)) != 0;
}

bool any_pending_service_msgs() {
    for (size_t i = 0; i < kMaxServices; ++i) {
        if (g_services[i].active && g_services[i].head != g_services[i].tail) {
            return true;
        }
    }
    return false;
}

size_t g_handoff_target = kMaxTasks;

void wake_service_waiters(uint32_t svc_idx) {
    g_ready_services |= 1ULL << svc_idx;
    const uint32_t owner = g_services[svc_idx].owner_task_idx;
    if (owner < g_task_count) {
        Task& ot = g_tasks[owner];
        if (ot.state == TaskState::kBlocked &&
            (ot.blocked_svc_idx == static_cast<int32_t>(svc_idx) || ot.blocked_svc_idx == -2)) {
            ot.state = TaskState::kRunnable;
            ot.blocked_svc_idx = -1;
            ot.blocked_irq = -1;
            ot.sleep_until_tick = 0;
            g_handoff_target = owner;
            kick_idle_cpu_for(owner);
            return;
        }
    }
    for (size_t i = 0; i < g_task_count; ++i) {
        if (g_tasks[i].state == TaskState::kBlocked &&
            (g_tasks[i].blocked_svc_idx == static_cast<int32_t>(svc_idx) ||
             (g_tasks[i].blocked_svc_idx == -2 && i == owner))) {
            g_tasks[i].state = TaskState::kRunnable;
            g_tasks[i].blocked_svc_idx = -1;
            g_tasks[i].blocked_irq = -1;
            g_tasks[i].sleep_until_tick = 0;
            g_handoff_target = i;
            kick_idle_cpu_for(i);
        }
    }
}

void wake_req_waiters(uint32_t req_id, int32_t reply_status, uint32_t caller_owner) {
    if (req_id == 0) return;
    for (size_t i = 0; i < g_task_count; ++i) {
        if (g_tasks[i].state == TaskState::kBlocked &&
            g_tasks[i].batch_count > 0 &&
            (caller_owner == kReqOwnerAny || g_tasks[i].blocked_req_owner == caller_owner)) {
            for (uint8_t k = 0; k < g_tasks[i].batch_count; ++k) {
                if (g_tasks[i].batch_req_ids[k] == req_id) {
                    g_tasks[i].batch_results[k] = reply_status;
                    g_tasks[i].batch_req_ids[k] = 0;
                    ++g_tasks[i].batch_done;
                    if (g_tasks[i].batch_done == g_tasks[i].batch_count) {
                        g_tasks[i].state = TaskState::kRunnable;
                        g_tasks[i].blocked_req_owner = 0;
                        g_tasks[i].blocked_deadline_ticks = 0;
                        g_tasks[i].batch_ready = true;
                        g_handoff_target = i;
                        kick_idle_cpu_for(i);
                    }
                    return;
                }
            }
        }
        if (g_tasks[i].state == TaskState::kBlocked &&
            g_tasks[i].blocked_req_id == req_id &&
            (caller_owner == kReqOwnerAny || g_tasks[i].blocked_req_owner == caller_owner)) {
            g_tasks[i].state = TaskState::kRunnable;
            g_tasks[i].blocked_req_id = 0;
            g_tasks[i].blocked_req_owner = 0;
            g_tasks[i].blocked_deadline_ticks = 0;
            g_tasks[i].blocked_xcore = false;
            g_handoff_target = i;
            if (g_tasks[i].blocked_needs_reply) {
                g_tasks[i].blocked_needs_reply = false;
                g_tasks[i].pending_ipc_done = true;
                g_tasks[i].pending_ipc_status = reply_status;
            }
            kick_idle_cpu_for(i);
        }
    }
}

void wake_pipe_waiters(uint8_t pipe_idx, uint8_t dir) {
    for (size_t i = 0; i < g_task_count; ++i) {
        if (g_tasks[i].state == TaskState::kBlocked &&
            g_tasks[i].blocked_pipe_idx == static_cast<int32_t>(pipe_idx) &&
            (dir == 0 || g_tasks[i].blocked_pipe_dir == dir)) {
            g_tasks[i].state = TaskState::kRunnable;
            g_tasks[i].blocked_pipe_idx = -1;
            g_tasks[i].blocked_pipe_dir = 0;
            kick_idle_cpu_for(i);
        }
    }
}

void wake_task_waiters(uint32_t exited_tid) {
    for (size_t i = 0; i < g_task_count; ++i) {
        if (g_tasks[i].state == TaskState::kBlocked &&
            (g_tasks[i].blocked_wait_tid == static_cast<int32_t>(exited_tid) ||
             g_tasks[i].blocked_wait_tid == 0)) {
            g_tasks[i].state = TaskState::kRunnable;
            g_tasks[i].blocked_wait_tid = -1;
            kick_idle_cpu_for(i);
        }
    }
}

bool any_client_alive() {
    for (size_t i = 0; i < g_task_count; ++i) {
        if (!g_tasks[i].is_server &&
            (g_tasks[i].state == TaskState::kRunnable || g_tasks[i].state == TaskState::kBlocked)) {
            return true;
        }
    }
    return false;
}

bool any_server_runnable() {
    for (size_t i = 0; i < g_task_count; ++i) {
        if (g_tasks[i].is_server && g_tasks[i].runnable()) {
            return true;
        }
    }
    return false;
}

inline uint8_t slice_for_nice(int8_t nice) {
    if (nice < 0) return 4u;
    if (nice == 0) return 2u;
    return 1u;
}

void copy_task_ns(Task& dst, const Task* src) {
    if (src) {
        dst.private_ns = src->private_ns;
        dst.hidden_ns_count = src->hidden_ns_count;
        for (size_t i = 0; i < 4; ++i) {
            dst.hidden_ns_len[i] = src->hidden_ns_len[i];
            for (size_t j = 0; j < 32; ++j) dst.hidden_ns[i][j] = src->hidden_ns[i][j];
        }
    } else {
        dst.private_ns = false;
        dst.hidden_ns_count = 0;
    }
}

void shutdown_if_finished() {
    if (g_seen_client_task && !any_client_alive() && !any_pending_service_msgs() && !any_server_runnable()) {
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
        kwrite_buf(log.data, log.len);
        g_hal->shutdown();
        for (;;) {
        }
    }
}

// Unified symmetric SMP scheduler: called with g_kern_lock held, returns with g_kern_lock held.
// Drops g_kern_lock while halted in idle so other CPUs run freely.
void schedule_next() {
    const hal::CpuId cpu = current_cpu();
    auto switch_to = [&](size_t next_idx) {
        const size_t old_idx = g_per_cpu[cpu].current_idx;
        if (next_idx != old_idx) {
            if (old_idx < g_task_count && g_tasks[old_idx].running_on_cpu == static_cast<int32_t>(cpu)) {
                g_tasks[old_idx].running_on_cpu = -1;
                if (g_tasks[old_idx].state == TaskState::kExited) {
                    wake_task_waiters(g_tasks[old_idx].id);
                }
            }
            g_per_cpu[cpu].current_idx = next_idx;
            g_tasks[next_idx].running_on_cpu = static_cast<int32_t>(cpu);
            g_tasks[next_idx].last_cpu = cpu;
            g_tasks[next_idx].time_slice = slice_for_nice(g_tasks[next_idx].nice);
            ++g_context_switches;
            ++g_per_cpu[cpu].switches;
            ++g_tasks[next_idx].switches;
            g_hal->task_set_current(&g_tasks[next_idx].ctx, g_tasks[next_idx].aspace);
            if (old_idx < g_task_count && g_tasks[old_idx].state == TaskState::kRunnable) {
                kick_idle_cpu_for(old_idx);
            }
        } else {
            g_tasks[next_idx].running_on_cpu = static_cast<int32_t>(cpu);
            g_tasks[next_idx].last_cpu = cpu;
            g_tasks[next_idx].time_slice = slice_for_nice(g_tasks[next_idx].nice);
        }
        __atomic_store_n(&g_per_cpu[cpu].need_resched, 0u, __ATOMIC_RELEASE);
    };

    for (;;) {
        shutdown_if_finished();
        const size_t old_idx = g_per_cpu[cpu].current_idx;
        // 1. Direct IPC handoff (L4-style fast path) if eligible on this CPU.
        if (g_handoff_target < g_task_count) {
            const size_t target = g_handoff_target;
            bool queue_pressure = false;
            for (size_t i = 0; i < 8; ++i) {
                if (g_services[i].active &&
                    (g_services[i].tail - g_services[i].head) >= (kServiceQueueCap / 2)) {
                    queue_pressure = true;
                    break;
                }
            }
            if (!queue_pressure && target != old_idx && task_eligible_for_cpu(target, cpu)) {
                g_handoff_target = kMaxTasks;
                switch_to(target);
                return;
            }
            if (g_tasks[target].state != TaskState::kRunnable || g_tasks[target].running_on_cpu != -1) {
                g_handoff_target = kMaxTasks;
            }
        }
        // 2. Low-latency microkernel priority: prefer runnable servers with pending IPC messages.
        for (size_t i = 0; i < kMaxServices; ++i) {
            if (g_services[i].active && g_services[i].head != g_services[i].tail) {
                const size_t owner = g_services[i].owner_task_idx;
                if (owner < g_task_count && owner != old_idx && task_eligible_for_cpu(owner, cpu)) {
                    switch_to(owner);
                    return;
                }
            }
        }
        // 3. Priority + cache-warm affinity + round-robin load balancing across all online CPUs.
        size_t best_idx = kMaxTasks;
        int8_t best_nice = 127;
        bool best_warm = false;
        const size_t start = (old_idx < g_task_count) ? old_idx : 0u;
        for (size_t step = 1; step <= g_task_count; ++step) {
            const size_t next = (start + step) % g_task_count;
            if (!task_eligible_for_cpu(next, cpu)) continue;
            // Visit old_idx only if no other candidate has been found or old_idx has strictly better nice.
            const bool is_old = (next == old_idx);
            const bool warm = (!is_old && g_tasks[next].last_cpu == cpu);
            if (best_idx == kMaxTasks) {
                best_idx = next;
                best_nice = g_tasks[next].nice;
                best_warm = warm;
            } else if (g_tasks[next].nice < best_nice) {
                best_idx = next;
                best_nice = g_tasks[next].nice;
                best_warm = warm;
            } else if (g_tasks[next].nice == best_nice && warm && !best_warm) {
                best_idx = next;
                best_warm = true;
            }
        }
        if (best_idx != kMaxTasks) {
            switch_to(best_idx);
            return;
        }
        // No runnable task eligible for this CPU: release current task, drop g_kern_lock, and sleep.
        if (old_idx < g_task_count && g_tasks[old_idx].running_on_cpu == static_cast<int32_t>(cpu)) {
            g_tasks[old_idx].running_on_cpu = -1;
            if (g_tasks[old_idx].state == TaskState::kExited) {
                wake_task_waiters(g_tasks[old_idx].id);
            }
        }
        g_per_cpu[cpu].current_idx = kMaxTasks;
        g_hal->task_set_current(nullptr, hal::kInvalidAspace);
        shutdown_if_finished();
        if (g_hal->wait_for_interrupt) {
            __atomic_store_n(&g_per_cpu[cpu].need_resched, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&g_per_cpu[cpu].idle, 1u, __ATOMIC_RELEASE);
            kern_lock_release();
            g_hal->wait_for_interrupt();
            kern_lock_acquire();
            __atomic_store_n(&g_per_cpu[cpu].idle, 0u, __ATOMIC_RELEASE);
        } else {
            kern_lock_release();
            service_pending_tlb_shootdown(cpu);
            kern::cpu_relax();
            kern_lock_acquire();
        }
    }
}

int32_t alloc_fd(Task* t, FdKind kind, uint8_t service_idx, uint32_t flags, uint32_t server_fid = 0) {
    // A missing standard stream must not alias the next file opened by an ELF.
    for (size_t i = t->reserve_stdio ? 3 : 0; i < kMaxFds; ++i) {
        if (t->fds[i].kind == FdKind::kNone) {
            t->fds[i].kind = kind;
            t->fds[i].service_idx = service_idx;
            t->fds[i].flags = flags;
            t->fds[i].server_fid = server_fid;
            return static_cast<int32_t>(i);
        }
    }
    return abi::kErrNoMem;
}

int32_t handle_serve(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapServer) == 0) {
        return abi::kErrPerm;
    }
    if (sqe.len == 0 || sqe.len >= sizeof(g_services[0].path)) {
        return abi::kErrInval;
    }
    char path_buf[sizeof(g_services[0].path)]{};
    if (!g_hal->copy_from_user(path_buf, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) {
        return abi::kErrPerm;
    }
    path_buf[sqe.len] = '\0';
    // H8: prevent service squatting on an already-active path owned by another task.
    for (size_t i = 0; i < kMaxServices; ++i) {
        if (g_services[i].active && str_eq(path_buf, sqe.len, g_services[i].path) &&
            (g_services[i].remote_cpu != 0 || g_services[i].owner_task_idx != current_idx_ref())) {
            return abi::kErrPerm;
        }
    }
    for (size_t i = 0; i < kMaxServices; ++i) {
        if (!g_services[i].active) {
            for (size_t k = 0; k <= sqe.len; ++k) g_services[i].path[k] = path_buf[k];
            g_services[i].path_len = sqe.len;
            g_services[i].owner_task_idx = static_cast<uint32_t>(current_idx_ref());
            g_services[i].last_client_slot = kMaxTasks;
            g_services[i].head = 0;
            g_services[i].tail = 0;
            g_services[i].is_prefix = (sqe.op_flags & abi::kServePrefix) != 0;
            g_services[i].supports_batch = (sqe.op_flags & abi::kServeBatch) != 0;
            g_services[i].terminal = (sqe.op_flags & abi::kServeTerminal) != 0;
            g_services[i].active = true;
            return static_cast<int32_t>(i);
        }
    }
    return abi::kErrNoMem;
}

int32_t handle_bind(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapBind) == 0) {
        return abi::kErrPerm;
    }
    if (sqe.len == 0 || sqe.len >= 32 || sqe.aux[1] == 0 || sqe.aux[1] >= 32) {
        return abi::kErrInval;
    }
    NamespaceBind* table = ((t->caps & kCapSuper) != 0) ? g_binds : t->binds;
    const size_t limit = ((t->caps & kCapSuper) != 0) ? kMaxBinds : kMaxTaskBinds;
    for (size_t i = 0; i < limit; ++i) {
        if (!table[i].active) {
            if (!g_hal->copy_from_user(table[i].alias, static_cast<hal::VirtAddr>(sqe.addr), sqe.len) ||
                !g_hal->copy_from_user(table[i].target, static_cast<hal::VirtAddr>(sqe.aux[0]),
                                       static_cast<size_t>(sqe.aux[1]))) {
                return abi::kErrPerm;
            }
            table[i].alias[sqe.len] = '\0';
            table[i].alias_len = sqe.len;
            table[i].target[sqe.aux[1]] = '\0';
            table[i].target_len = static_cast<size_t>(sqe.aux[1]);
            table[i].active = true;
            return abi::kErrOk;
        }
    }
    return abi::kErrNoMem;
}

bool resolve_srv_target(const char* srv_path, size_t srv_len, const char** target_out, size_t* target_len_out) {
    struct SrvDef { const char* name; const char* svc_path; bool is_prefix; };
    static constexpr SrvDef kBuiltins[] = {
        {"/srv/cons",  "/dev/cons", false},
        {"/srv/blk",   "/dev/blk0", false},
        {"/srv/fs",    "/fs",       true},
        {"/srv/net",   "/net/tcp",  true},
        {"/srv/tmpfs", "/tmp/note", false},
        {"/srv/svc",   "/proc/svc", false},
    };
    for (const auto& d : kBuiltins) {
        if (str_eq(srv_path, srv_len, d.name)) {
            for (size_t i = 0; i < kMaxServices; ++i) {
                if (g_services[i].active && g_services[i].is_prefix == d.is_prefix &&
                    str_eq(g_services[i].path, g_services[i].path_len, d.svc_path)) {
                    *target_out = g_services[i].path;
                    *target_len_out = g_services[i].path_len;
                    return true;
                }
            }
            return false;
        }
    }
    return false;
}

int32_t handle_mount(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapBind) == 0) {
        return abi::kErrPerm;
    }
    if (sqe.len == 0 || sqe.len >= 32 || sqe.aux[1] == 0 || sqe.aux[1] >= 32) {
        return abi::kErrInval;
    }
    char mnt[32];
    char srv[32];
    if (!g_hal->copy_from_user(mnt, static_cast<hal::VirtAddr>(sqe.addr), sqe.len) ||
        !g_hal->copy_from_user(srv, static_cast<hal::VirtAddr>(sqe.aux[0]), static_cast<size_t>(sqe.aux[1]))) {
        return abi::kErrPerm;
    }
    mnt[sqe.len] = '\0';
    srv[sqe.aux[1]] = '\0';
    const char* target = nullptr;
    size_t target_len = 0;
    if (!resolve_srv_target(srv, static_cast<size_t>(sqe.aux[1]), &target, &target_len)) {
        return abi::kErrNoEnt;
    }
    // Replace existing mount at the same mountpoint, or allocate a free slot.
    size_t slot = kMaxTaskBinds;
    for (size_t i = 0; i < kMaxTaskBinds; ++i) {
        if (t->binds[i].active && str_eq(mnt, sqe.len, t->binds[i].alias)) {
            slot = i;
            break;
        }
        if (!t->binds[i].active && slot == kMaxTaskBinds) {
            slot = i;
        }
    }
    if (slot == kMaxTaskBinds) return abi::kErrNoMem;
    for (size_t i = 0; i < sqe.len; ++i) t->binds[slot].alias[i] = mnt[i];
    t->binds[slot].alias[sqe.len] = '\0';
    t->binds[slot].alias_len = sqe.len;
    for (size_t i = 0; i < target_len; ++i) t->binds[slot].target[i] = target[i];
    t->binds[slot].target[target_len] = '\0';
    t->binds[slot].target_len = target_len;
    t->binds[slot].active = true;
    return abi::kErrOk;
}

int32_t handle_unmount(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapBind) == 0) {
        return abi::kErrPerm;
    }
    if (sqe.len == 0 || sqe.len >= 32) {
        return abi::kErrInval;
    }
    char mnt[32];
    if (!g_hal->copy_from_user(mnt, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) {
        return abi::kErrPerm;
    }
    mnt[sqe.len] = '\0';
    for (size_t i = 0; i < kMaxTaskBinds; ++i) {
        if (t->binds[i].active && str_eq(mnt, sqe.len, t->binds[i].alias)) {
            t->binds[i].active = false;
            return abi::kErrOk;
        }
    }
    if (t->private_ns && t->hidden_ns_count < 4) {
        const size_t h = t->hidden_ns_count++;
        for (size_t i = 0; i < sqe.len; ++i) t->hidden_ns[h][i] = mnt[i];
        t->hidden_ns[h][sqe.len] = '\0';
        t->hidden_ns_len[h] = static_cast<uint8_t>(sqe.len);
        return abi::kErrOk;
    }
    return abi::kErrNoEnt;
}

int32_t handle_unshare(Task* t) {
    if (!t->private_ns) {
        t->private_ns = true;
        // Snapshot global binds into task's private namespace table.
        for (size_t g = 0; g < kMaxBinds; ++g) {
            if (!g_binds[g].active) continue;
            bool exists = false;
            for (size_t i = 0; i < kMaxTaskBinds; ++i) {
                if (t->binds[i].active && str_eq(t->binds[i].alias, t->binds[i].alias_len, g_binds[g].alias)) {
                    exists = true;
                    break;
                }
            }
            if (!exists) {
                for (size_t i = 0; i < kMaxTaskBinds; ++i) {
                    if (!t->binds[i].active) {
                        t->binds[i] = g_binds[g];
                        break;
                    }
                }
            }
        }
    }
    return abi::kErrOk;
}

bool prefix_matches(const char* path, size_t path_len, const char* prefix, size_t prefix_len) {
    if (path_len <= prefix_len) return false;
    for (size_t i = 0; i < prefix_len; ++i) {
        if (path[i] != prefix[i]) return false;
    }
    return path[prefix_len] == '/';
}

void resolve_cwd_path(const Task* t, const char* raw, size_t raw_len, char out[64], size_t* out_len) {
    char tmp[128];
    size_t tlen = 0;
    if (raw_len > 0 && raw[0] == '/') {
        for (size_t i = 0; i < raw_len && tlen + 1 < sizeof(tmp); ++i) tmp[tlen++] = raw[i];
    } else {
        for (size_t i = 0; i < t->cwd_len && tlen + 1 < sizeof(tmp); ++i) tmp[tlen++] = t->cwd[i];
        if (tlen == 0 || tmp[tlen - 1] != '/') {
            if (tlen + 1 < sizeof(tmp)) tmp[tlen++] = '/';
        }
        for (size_t i = 0; i < raw_len && tlen + 1 < sizeof(tmp); ++i) tmp[tlen++] = raw[i];
    }
    tmp[tlen] = '\0';

    // Normalize "." and ".." components.
    size_t olen = 0;
    out[olen++] = '/';
    size_t p = 0;
    while (p < tlen) {
        while (p < tlen && tmp[p] == '/') ++p;
        if (p >= tlen) break;
        size_t start = p;
        while (p < tlen && tmp[p] != '/') ++p;
        const size_t clen = p - start;
        if (clen == 1 && tmp[start] == '.') {
            continue;
        }
        if (clen == 2 && tmp[start] == '.' && tmp[start + 1] == '.') {
            if (olen > 1) {
                --olen;
                while (olen > 1 && out[olen - 1] != '/') --olen;
            }
            continue;
        }
        if (olen > 1 && olen + 1 < 64) out[olen++] = '/';
        for (size_t i = 0; i < clen && olen + 1 < 64; ++i) out[olen++] = tmp[start + i];
    }
    if (olen > 1 && out[olen - 1] == '/') --olen;
    out[olen] = '\0';
    *out_len = olen;
}

bool resolve_task_path(Task* t, const char* raw, size_t raw_len, char out[64], size_t* out_len) {
    // H3: always normalize both relative and absolute paths (collapses '.' and '..').
    resolve_cwd_path(t, raw, raw_len, out, out_len);
    size_t len = *out_len;
    if (t->private_ns) {
        for (size_t i = 0; i < t->hidden_ns_count; ++i) {
            if (str_eq(out, len, t->hidden_ns[i]) ||
                prefix_matches(out, len, t->hidden_ns[i], t->hidden_ns_len[i])) {
                return false;
            }
        }
    }
    auto try_apply_bind = [&](const NamespaceBind& b) -> bool {
        if (!b.active) return false;
        if (str_eq(out, len, b.alias)) {
            if (b.target_len >= 64) return false;
            for (size_t k = 0; k < b.target_len; ++k) out[k] = b.target[k];
            out[b.target_len] = '\0';
            len = b.target_len;
            return true;
        }
        if (prefix_matches(out, len, b.alias, b.alias_len)) {
            char tail[64];
            const size_t tail_len = len - b.alias_len;
            if (b.target_len + tail_len < 64) {
                for (size_t k = 0; k < tail_len; ++k) tail[k] = out[b.alias_len + k];
                for (size_t k = 0; k < b.target_len; ++k) out[k] = b.target[k];
                for (size_t k = 0; k < tail_len; ++k) out[b.target_len + k] = tail[k];
                len = b.target_len + tail_len;
                out[len] = '\0';
                return true;
            }
        }
        return false;
    };
    bool matched = false;
    for (size_t i = 0; i < kMaxTaskBinds; ++i) {
        if (try_apply_bind(t->binds[i])) { matched = true; break; }
    }
    if (!matched && !t->private_ns) {
        for (size_t i = 0; i < kMaxBinds; ++i) {
            if (try_apply_bind(g_binds[i])) break;
        }
    }
    *out_len = len;
    return true;
}

Task* find_task_by_id(uint32_t id);

int32_t handle_open(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kOpen)) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        if (t->pending_ipc_status < 0) {
            return t->pending_ipc_status;
        }
        return alloc_fd(t, FdKind::kService, t->pending_ipc_svc, t->pending_open_flags,
                        static_cast<uint32_t>(t->pending_ipc_status));
    }
    if (sqe.len == 0 || sqe.len > 64) {
        return abi::kErrInval;
    }
    char raw_path[65];
    if (!g_hal->copy_from_user(raw_path, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) {
        return abi::kErrPerm;
    }
    raw_path[sqe.len] = '\0';
    char norm_path[64];
    size_t resolved_len = 0;
    if (!resolve_task_path(t, raw_path, sqe.len, norm_path, &resolved_len)) {
        return abi::kErrNoEnt;
    }
    const char* resolved = norm_path;

    // 1. Exact-match registered user-space Plan 9 servers first (e.g., /dev/cons, /etc/motd).
    for (size_t i = 0; i < kMaxServices; ++i) {
        if (g_services[i].active && !g_services[i].is_prefix &&
            str_eq(resolved, resolved_len, g_services[i].path)) {
            if ((sqe.op_flags & (abi::kOpenCreate | abi::kOpenExclusive)) ==
                (abi::kOpenCreate | abi::kOpenExclusive)) return abi::kErrExists;
            return alloc_fd(t, FdKind::kService, static_cast<uint8_t>(i), sqe.op_flags);
        }
    }

    // 2. Longest-prefix match for mounted Plan 9 filesystem servers (e.g., /fs -> /fs/alpha.txt).
    int32_t best_svc = -1;
    size_t best_len = 0;
    for (size_t i = 0; i < kMaxServices; ++i) {
        if (g_services[i].active && g_services[i].is_prefix &&
            g_services[i].path_len > best_len &&
            (prefix_matches(resolved, resolved_len, g_services[i].path, g_services[i].path_len) ||
             str_eq(resolved, resolved_len, g_services[i].path))) {
            best_svc = static_cast<int32_t>(i);
            best_len = g_services[i].path_len;
        }
    }
    if (best_svc >= 0) {
        ServiceEndpoint& svc = g_services[best_svc];
        if (svc.tail - svc.head >= kServiceQueueCap) {
            *should_resched = true;
            return abi::kErrAgain;
        }
        const bool is_root = (resolved_len == best_len);
        const char* sub = is_root ? "." : (resolved + best_len + 1);
        size_t sub_len = is_root ? 1u : (resolved_len - best_len - 1);
        if (sub_len >= sizeof(abi::IpcMsg::data)) sub_len = sizeof(abi::IpcMsg::data) - 1;
        abi::IpcMsg& msg = svc.queue[svc.tail % kServiceQueueCap];
        msg = abi::IpcMsg{};
        msg.req_id = g_next_req_id++;
        msg.client_id = t->id;
        msg.client_uid = t->uid;
        msg.client_gid = t->gid;
        msg.op = static_cast<uint32_t>(abi::OpCode::kOpen);
        msg.len = static_cast<uint32_t>(sub_len);
        msg.shm_id = 0;
        msg.shm_offset = 0;
        msg.file_offset = sqe.op_flags;
        msg.fid = 0;
        for (size_t i = 0; i < sub_len; ++i) msg.data[i] = sub[i];
        msg.data[sub_len] = '\0';
        ++svc.tail;
        wake_service_waiters(static_cast<uint32_t>(best_svc));
        t->state = TaskState::kBlocked;
        t->blocked_svc_idx = -1;
        t->blocked_req_id = msg.req_id;
        t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
        t->blocked_needs_reply = true;
        t->blocked_deadline_ticks = g_timer_ticks + kIpcReplyTimeoutTicks;
        note_timer_deadline(t->blocked_deadline_ticks);
        t->pending_ipc_done = false;
        t->pending_ipc_svc = static_cast<uint8_t>(best_svc);
        t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kOpen);
        t->pending_open_flags = sqe.op_flags;
        *should_resched = true;
        return abi::kErrAgain;
    }

    if (str_eq(resolved, resolved_len, "/dev/ticks")) {
        return alloc_fd(t, FdKind::kTicks, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/ps")) {
        return alloc_fd(t, FdKind::kProcPs, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/args")) {
        return alloc_fd(t, FdKind::kProcArgs, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/env")) {
        return alloc_fd(t, FdKind::kProcEnv, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/cwd")) {
        return alloc_fd(t, FdKind::kProcCwd, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/meminfo")) {
        return alloc_fd(t, FdKind::kProcMeminfo, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/top")) {
        return alloc_fd(t, FdKind::kProcTop, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/mounts")) {
        return alloc_fd(t, FdKind::kProcMounts, 0, sqe.op_flags);
    }
    if (resolved_len > 6 && prefix_matches(resolved, resolved_len, "/boot", 5)) {
        const char* mname = resolved + 6;
        const size_t mlen = resolved_len - 6;
        for (uint32_t i = 0; i < g_boot->module_count; ++i) {
            if (str_eq(mname, mlen, g_boot->modules[i].name)) {
                return alloc_fd(t, FdKind::kBootElf, 0, sqe.op_flags, i);
            }
        }
        return abi::kErrNoEnt;
    }
    if (str_eq(resolved, resolved_len, "/dev/bus")) {
        return alloc_fd(t, FdKind::kDevBus, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/dev/time")) {
        return alloc_fd(t, FdKind::kDevTime, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/dev/klog")) {
        if ((t->caps & (kCapSuper | kCapConsole)) == 0 && t->uid != 0) return abi::kErrPerm;
        return alloc_fd(t, FdKind::kDevKlog, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/dev/rtc")) {
        return alloc_fd(t, FdKind::kDevRtc, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/dev/urandom")) {
        return alloc_fd(t, FdKind::kDevUrandom, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/dev/pci")) {
        return alloc_fd(t, FdKind::kDevPci, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/dev/acpi")) {
        return alloc_fd(t, FdKind::kDevAcpi, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/dev/dt")) {
        return alloc_fd(t, FdKind::kDevDt, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/dev/isa")) {
        return alloc_fd(t, FdKind::kDevIsa, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/dev/null")) {
        return alloc_fd(t, FdKind::kDevNull, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/dev/zero")) {
        return alloc_fd(t, FdKind::kDevZero, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/loadavg")) {
        return alloc_fd(t, FdKind::kProcLoadAvg, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/uptime")) {
        return alloc_fd(t, FdKind::kProcUptime, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/cpuinfo")) {
        return alloc_fd(t, FdKind::kProcCpuinfo, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, abi::kCpuTopoPath)) {
        return alloc_fd(t, FdKind::kProcCpuTopo, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/rtc")) {
        return alloc_fd(t, FdKind::kProcRtc, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/cmdline")) {
        return alloc_fd(t, FdKind::kProcCmdline, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/proc/perf")) {
        return alloc_fd(t, FdKind::kProcPerf, 0, sqe.op_flags);
    }
    if (str_eq(resolved, resolved_len, "/dev/power")) {
        return alloc_fd(t, FdKind::kDevPower, 0, sqe.op_flags);
    }
    // Strip a single trailing '/' for directory opens (e.g. "/proc/" -> "/proc").
    size_t dir_len = resolved_len;
    if (dir_len > 1 && resolved[dir_len - 1] == '/') --dir_len;
    if (str_eq(resolved, dir_len, "/"))     return alloc_fd(t, FdKind::kVfsDir, 0, sqe.op_flags, 7);
    if (str_eq(resolved, dir_len, "/proc")) return alloc_fd(t, FdKind::kVfsDir, 0, sqe.op_flags, 0);
    if (str_eq(resolved, dir_len, "/dev"))  return alloc_fd(t, FdKind::kVfsDir, 0, sqe.op_flags, 2);
    if (str_eq(resolved, dir_len, "/net"))  return alloc_fd(t, FdKind::kVfsDir, 0, sqe.op_flags, 3);
    if (str_eq(resolved, dir_len, "/tmp"))  return alloc_fd(t, FdKind::kVfsDir, 0, sqe.op_flags, 4);
    if (str_eq(resolved, dir_len, "/etc"))  return alloc_fd(t, FdKind::kVfsDir, 0, sqe.op_flags, 5);
    if (str_eq(resolved, dir_len, "/boot")) return alloc_fd(t, FdKind::kVfsDir, 0, sqe.op_flags, 6);
    if (str_eq(resolved, dir_len, "/srv"))  return alloc_fd(t, FdKind::kVfsDir, 0, sqe.op_flags, 8);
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
            return alloc_fd(t, FdKind::kVfsDir, 0, sqe.op_flags, 1);
        }
        if (any && str_eq(resolved + p, dir_len - p, "/status")) {
            Task* target = find_task_by_id(pid);
            if (!target) return abi::kErrNoEnt;
            if ((t->caps & kCapSuper) == 0 && target->id != t->id && target->uid != t->uid) {
                return abi::kErrPerm;
            }
            return alloc_fd(t, FdKind::kProcStatus, 0, sqe.op_flags, pid);
        }
        if (any && str_eq(resolved + p, dir_len - p, "/fds")) {
            Task* target = find_task_by_id(pid);
            if (!target) return abi::kErrNoEnt;
            if ((t->caps & kCapSuper) == 0 && target->id != t->id && target->uid != t->uid) {
                return abi::kErrPerm;
            }
            return alloc_fd(t, FdKind::kProcFds, 0, sqe.op_flags, pid);
        }
    }
    if (str_eq(resolved, resolved_len, "/dev/remote") && abi::atomic_load_acq(&g_core1_online) != 0) {
        return alloc_fd(t, FdKind::kRemote, 0, sqe.op_flags);
    }
    return abi::kErrNoEnt;
}

int32_t handle_prefix_meta_op(Task* t, const abi::Sqe& sqe, abi::OpCode op, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(op)) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        const int32_t st = t->pending_ipc_status;
        if (op == abi::OpCode::kStat && st >= 0) {
            if (sqe.aux[0] != 0) {
                const uint32_t u = static_cast<uint32_t>(st);
                abi::StatInfo info{};
                info.inode = 0;
                info.kind = (u >> 28) & 0xFu;
                info.size = u & 0x0FFFFFFFu;
                info.blocks = (info.size + 511u) / 512u;
                if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &info, sizeof(info))) {
                    return abi::kErrPerm;
                }
            }
            return abi::kErrOk;
        }
        return st;
    }
    if (sqe.len == 0 || sqe.len > 64) {
        return abi::kErrInval;
    }
    char raw_path[65];
    if (!g_hal->copy_from_user(raw_path, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) {
        return abi::kErrPerm;
    }
    raw_path[sqe.len] = '\0';
    char path[64];
    size_t plen = 0;
    if (!resolve_task_path(t, raw_path, sqe.len, path, &plen)) {
        return abi::kErrNoEnt;
    }
    if (op == abi::OpCode::kStat && plen > 6 && prefix_matches(path, plen, "/boot", 5)) {
        const char* mname = path + 6;
        const size_t mlen = plen - 6;
        for (uint32_t i = 0; i < g_boot->module_count; ++i) {
            if (str_eq(mname, mlen, g_boot->modules[i].name)) {
                if (sqe.aux[0] != 0) {
                    abi::StatInfo info{};
                    info.inode = i + 1u;
                    info.kind = 1u;
                    info.size = static_cast<uint32_t>(g_boot->modules[i].size);
                    info.blocks = (info.size + 511u) / 512u;
                    if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &info, sizeof(info))) {
                        return abi::kErrPerm;
                    }
                }
                return abi::kErrOk;
            }
        }
        return abi::kErrNoEnt;
    }
    int32_t best_svc = -1;
    size_t best_len = 0;
    for (size_t i = 0; i < kMaxServices; ++i) {
        if (g_services[i].active && g_services[i].is_prefix &&
            g_services[i].path_len > best_len &&
            (prefix_matches(path, plen, g_services[i].path, g_services[i].path_len) ||
             str_eq(path, plen, g_services[i].path))) {
            best_svc = static_cast<int32_t>(i);
            best_len = g_services[i].path_len;
        }
    }
    if (best_svc < 0) return abi::kErrNoEnt;
    ServiceEndpoint& svc = g_services[best_svc];
    if (svc.tail - svc.head >= kServiceQueueCap) {
        *should_resched = true;
        return abi::kErrAgain;
    }
    const bool is_root = (plen == best_len);
    const char* sub = is_root ? "." : (path + best_len + 1);
    size_t sub_len = is_root ? 1u : (plen - best_len - 1);
    if (sub_len >= sizeof(abi::IpcMsg::data)) sub_len = sizeof(abi::IpcMsg::data) - 1;
    abi::IpcMsg& msg = svc.queue[svc.tail % kServiceQueueCap];
    msg = abi::IpcMsg{};
    msg.req_id = g_next_req_id++;
    msg.client_id = t->id;
    msg.client_uid = t->uid;
    msg.client_gid = t->gid;
    msg.file_offset = sqe.op_flags;
    msg.op = static_cast<uint32_t>(op);
    msg.len = static_cast<uint32_t>(sub_len);
    for (size_t i = 0; i < sub_len; ++i) msg.data[i] = sub[i];
    msg.data[sub_len] = '\0';
    ++svc.tail;
    wake_service_waiters(static_cast<uint32_t>(best_svc));
    t->state = TaskState::kBlocked;
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
    t->blocked_needs_reply = true;
    t->blocked_deadline_ticks = g_timer_ticks + kIpcReplyTimeoutTicks;
    note_timer_deadline(t->blocked_deadline_ticks);
    t->pending_ipc_done = false;
    t->pending_ipc_op = static_cast<uint8_t>(op);
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t handle_unlink(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    return handle_prefix_meta_op(t, sqe, abi::OpCode::kUnlink, should_resched);
}

int32_t handle_rename(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kRename)) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        return t->pending_ipc_status;
    }
    if (sqe.len == 0 || sqe.len > 64 || sqe.aux[1] == 0 || sqe.aux[1] > 64) {
        return abi::kErrInval;
    }
    char raw_src[65], raw_dst[65];
    if (!g_hal->copy_from_user(raw_src, static_cast<hal::VirtAddr>(sqe.addr), sqe.len) ||
        !g_hal->copy_from_user(raw_dst, static_cast<hal::VirtAddr>(sqe.aux[0]), static_cast<size_t>(sqe.aux[1]))) {
        return abi::kErrPerm;
    }
    raw_src[sqe.len] = '\0';
    raw_dst[sqe.aux[1]] = '\0';
    char src[64], dst[64];
    size_t slen = 0, dlen = 0;
    if (!resolve_task_path(t, raw_src, sqe.len, src, &slen) ||
        !resolve_task_path(t, raw_dst, static_cast<size_t>(sqe.aux[1]), dst, &dlen)) {
        return abi::kErrNoEnt;
    }

    int32_t best_svc = -1;
    size_t best_len = 0;
    for (size_t i = 0; i < kMaxServices; ++i) {
        if (g_services[i].active && g_services[i].is_prefix && g_services[i].path_len > best_len &&
            prefix_matches(src, slen, g_services[i].path, g_services[i].path_len) &&
            prefix_matches(dst, dlen, g_services[i].path, g_services[i].path_len)) {
            best_svc = static_cast<int32_t>(i);
            best_len = g_services[i].path_len;
        }
    }
    if (best_svc < 0) return abi::kErrNoEnt;
    ServiceEndpoint& svc = g_services[best_svc];
    if (svc.tail - svc.head >= kServiceQueueCap) {
        *should_resched = true;
        return abi::kErrAgain;
    }
    const char* ssub = src + best_len + 1;
    const size_t sslen = slen - best_len - 1;
    const char* dsub = dst + best_len + 1;
    const size_t dslen = dlen - best_len - 1;
    if (sslen + dslen + 2 > sizeof(abi::IpcMsg::data)) return abi::kErrInval;

    abi::IpcMsg& msg = svc.queue[svc.tail % kServiceQueueCap];
    msg = abi::IpcMsg{};
    msg.req_id = g_next_req_id++;
    msg.client_id = t->id;
    msg.client_uid = t->uid;
    msg.client_gid = t->gid;
    msg.op = static_cast<uint32_t>(abi::OpCode::kRename);
    msg.len = static_cast<uint32_t>(sslen);
    msg.file_offset = static_cast<uint32_t>(dslen);
    for (size_t i = 0; i < sslen; ++i) msg.data[i] = ssub[i];
    msg.data[sslen] = '\0';
    for (size_t i = 0; i < dslen; ++i) msg.data[sslen + 1 + i] = dsub[i];
    msg.data[sslen + 1 + dslen] = '\0';
    ++svc.tail;
    wake_service_waiters(static_cast<uint32_t>(best_svc));
    t->state = TaskState::kBlocked;
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
    t->blocked_needs_reply = true;
    t->blocked_deadline_ticks = g_timer_ticks + kIpcReplyTimeoutTicks;
    note_timer_deadline(t->blocked_deadline_ticks);
    t->pending_ipc_done = false;
    t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kRename);
    *should_resched = true;
    return abi::kErrAgain;
}

bool shm_can_access_locked(uint32_t task_slot, uint32_t shm_id) {
    if (shm_id == 0 || shm_id > g_shm_count || task_slot >= kMaxTasks) return false;
    const uint32_t idx = shm_id - 1u;
    if (g_shm_pages[idx] == 0) return false;
    return (g_shm_allowed_mask[idx] & (1ULL << task_slot)) != 0;
}

bool shm_can_access(uint32_t task_slot, uint32_t shm_id) {
    kern::SpinLockGuard sg(g_shm_lock);
    return shm_can_access_locked(task_slot, shm_id);
}

void shm_grant(uint32_t task_slot, uint32_t shm_id) {
    kern::SpinLockGuard sg(g_shm_lock);
    if (shm_id == 0 || shm_id > g_shm_count || task_slot >= kMaxTasks) return;
    g_shm_allowed_mask[shm_id - 1u] |= (1ULL << task_slot);
}

void shm_grant_core1(uint32_t shm_id) {
    kern::SpinLockGuard sg(g_shm_lock);
    if (shm_id == 0 || shm_id > g_shm_count) return;
    g_shm_allowed_mask[shm_id - 1u] |= kShmAllowCore1;
}

bool validate_shm_range(uint32_t shm_id, uint64_t offset, uint32_t len, uint64_t* out_cap = nullptr) {
    kern::SpinLockGuard sg(g_shm_lock);
    if (!shm_can_access_locked(current_idx_ref(), shm_id)) return false;
    const uint32_t idx = shm_id - 1u;
    const uint64_t pages = (g_shm_page_counts[idx] > 0) ? g_shm_page_counts[idx] : 1u;
    const uint64_t cap = pages * g_boot->page_size;
    if (offset > cap || static_cast<uint64_t>(len) > cap - offset) return false;
    if (out_cap) *out_cap = cap;
    return true;
}

void shm_write_bytes(uint32_t shm_id, uint64_t offset, const void* src, size_t len) {
    const uint32_t idx = shm_id - 1u;
    const size_t psz = g_boot->page_size;
    hal::PhysAddr page_pas[kMaxShmPagesPerObj]{};
    size_t npages = 0;
    {
        kern::SpinLockGuard sg(g_shm_lock);
        if (shm_id == 0 || shm_id > g_shm_count || g_shm_pages[idx] == 0) return;
        npages = (g_shm_page_counts[idx] > 0) ? g_shm_page_counts[idx] : 1u;
        if (npages > kMaxShmPagesPerObj) npages = kMaxShmPagesPerObj;
        page_pas[0] = g_shm_pages[idx];
        for (size_t p = 1; p < npages; ++p) page_pas[p] = g_shm_extra_pages[idx][p];
    }
    const auto* bytes = static_cast<const uint8_t*>(src);
    size_t done = 0;
    while (done < len) {
        const size_t cur = static_cast<size_t>(offset) + done, pg = cur / psz, pg_off = cur % psz;
        if (pg >= npages || page_pas[pg] == 0) break;
        size_t chunk = psz - pg_off;
        if (chunk > len - done) chunk = len - done;
        g_hal->phys_write(page_pas[pg] + pg_off, bytes + done, chunk);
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
    if (copy_len > 0 && !g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), ptr, copy_len)) {
        return abi::kErrPerm;
    }
    return static_cast<int32_t>(copy_len);
}

int32_t emit_read_result(const abi::Sqe& sqe, const void* data, size_t data_len, bool nul_terminate_shm = true) {
    const size_t file_off = ((sqe.flags & abi::kSqeFlagShm) != 0) ? static_cast<size_t>(sqe.aux[1]) : 0u;
    if (file_off >= data_len) {
        return 0;
    }
    return emit_read_span(sqe, reinterpret_cast<const uint8_t*>(data) + file_off, data_len - file_off, nul_terminate_shm);
}

int32_t handle_write(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == sqe.opcode) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        if (t->pending_ipc_status < 0) return t->pending_ipc_status;
        if (t->pending_ipc_status > 0 || (sqe.flags & abi::kSqeFlagWaitReply) != 0) return t->pending_ipc_status;
        return static_cast<int32_t>(sqe.len);
    }
    if (sqe.handle >= kMaxFds || t->fds[sqe.handle].kind == FdKind::kNone) {
        return abi::kErrBadFd;
    }
    const FdEntry& fd = t->fds[sqe.handle];
    if ((fd.flags & abi::kOpenWrite) == 0) {
        return abi::kErrPerm;
    }
    const bool resize = sqe.opcode == static_cast<uint8_t>(abi::OpCode::kFtruncate);
    if (resize && (fd.kind != FdKind::kService || sqe.offset > 0x0FFFFFFFu ||
                   sqe.len != 0 || (sqe.flags & abi::kSqeFlagShm))) return abi::kErrInval;
    if (fd.kind == FdKind::kDevNull || fd.kind == FdKind::kDevZero) {
        return static_cast<int32_t>(sqe.len);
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
        char cmd[32]{};
        size_t n = sqe.len < sizeof(cmd) - 1 ? sqe.len : sizeof(cmd) - 1;
        if ((sqe.flags & abi::kSqeFlagShm) != 0) {
            const uint32_t sid = static_cast<uint32_t>(sqe.aux[0]);
            if (!validate_shm_range(sid, sqe.offset, n) || sid - 1u >= kMaxShmObjects ||
                (t->shm_mask & (1ULL << (sid - 1u))) == 0 ||
                !g_hal->copy_from_user(cmd, t->shm_vas[sid - 1u] + static_cast<hal::VirtAddr>(sqe.offset), n)) {
                return abi::kErrInval;
            }
        } else if (n > 0 && !g_hal->copy_from_user(cmd, static_cast<hal::VirtAddr>(sqe.addr), n)) {
            return abi::kErrInval;
        }
        uint64_t val = 0;
        bool any = false;
        for (size_t i = 0; i < n && cmd[i] >= '0' && cmd[i] <= '9'; ++i) {
            val = val * 10ULL + static_cast<uint64_t>(cmd[i] - '0');
            any = true;
        }
        if (!any) return abi::kErrInval;
        const uint64_t elapsed = abi::divmod_u64_u32(g_timer_ticks, 100u, nullptr);
        g_rtc_base_secs = (val > elapsed) ? (val - elapsed) : 0ULL;
        return static_cast<int32_t>(sqe.len);
    }
    if (fd.kind == FdKind::kDevPower) {
        if ((t->caps & abi::kCapSuper) == 0 && t->uid != 0) return abi::kErrPerm;
        char cmd[16]{};
        size_t n = sqe.len < sizeof(cmd) - 1 ? sqe.len : sizeof(cmd) - 1;
        if ((sqe.flags & abi::kSqeFlagShm) != 0) {
            const uint32_t sid = static_cast<uint32_t>(sqe.aux[0]);
            if (!validate_shm_range(sid, sqe.offset, n) || sid - 1u >= kMaxShmObjects ||
                (t->shm_mask & (1ULL << (sid - 1u))) == 0 ||
                !g_hal->copy_from_user(cmd, t->shm_vas[sid - 1u] + static_cast<hal::VirtAddr>(sqe.offset), n)) {
                return abi::kErrInval;
            }
        } else if (n > 0 && !g_hal->copy_from_user(cmd, static_cast<hal::VirtAddr>(sqe.addr), n)) {
            return abi::kErrInval;
        }
        while (n > 0 && (cmd[n - 1] == '\n' || cmd[n - 1] == '\r' || cmd[n - 1] == ' ')) --n;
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
        if (!g_hal->copy_from_user(cmd_buf, static_cast<hal::VirtAddr>(sqe.addr), n)) {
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
                    (d.owner_pid != 0 && d.owner_pid == t->id) ||
                    (d.cls == abi::kPciClassStorage && (t->caps & kCapBlk) != 0) ||
                    (d.cls == abi::kPciClassNetwork && (t->caps & kCapNet) != 0) ||
                    (d.cls == abi::kPciClassDisplay && (t->caps & kCapConsole) != 0) ||
                    (d.cls == abi::kPciClassMultimedia && (t->caps & kCapConsole) != 0) ||
                    (d.cls == 0x0Cu && d.sub == 0x03u && (t->caps & (kCapConsole | kCapBlk)) != 0) ||
                    (d.vendor == abi::kPciVendVirtio && d.device == abi::kPciDevVirtioInpModern &&
                     (t->caps & kCapConsole) != 0) ||
                    (d.vendor == abi::kPciVendVirtio && (d.device == 0x1009u || d.device == 0x1049u) &&
                     (t->caps & kCapBlk) != 0);
                if (!dev_allowed) return abi::kErrPerm;
                if (is_bind && d.owner_pid != 0 && d.owner_pid != t->id && (t->caps & abi::kCapSuper) == 0) {
                    return abi::kErrPerm;
                }
                if (is_unbind) {
                    d.driver[0] = '\0';
                    d.owner_pid = 0;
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
                    const uint32_t cur = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu;
                    const uint32_t en = cur | abi::kPciCmdBusMaster | pci_decode_bits(d);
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
        size_t n = sqe.len;
        if (n >= sizeof(t->env)) n = sizeof(t->env) - 1;
        if (n > 0 && !g_hal->copy_from_user(t->env, static_cast<hal::VirtAddr>(sqe.addr), n)) {
            return abi::kErrPerm;
        }
        t->env[n] = '\0';
        t->env_len = n;
        return static_cast<int32_t>(n);
    }
    if (fd.kind == FdKind::kPipeWrite || fd.kind == FdKind::kSocket) {
        const uint32_t pidx = (fd.kind == FdKind::kSocket) ? fd.server_fid : fd.service_idx;
        if (pidx >= kMaxPipes || !g_pipes[pidx].active) {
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
            if (!validate_shm_range(sid, sqe.offset, n) || sid == 0 || sid - 1u >= kMaxShmObjects ||
                (t->shm_mask & (1ULL << (sid - 1u))) == 0) {
                return abi::kErrInval;
            }
            src_va = t->shm_vas[sid - 1u] + static_cast<hal::VirtAddr>(sqe.offset);
        }
        const uint32_t avail = kPipeBufCap - (p.tail - p.head);
        if (n > avail) n = avail;
        if (n == 0) {
            // A producer may fill the pipe before the shell has spawned the
            // next stage on another CPU. Wake on a read or last reader close.
            if (sqe.len && (sqe.flags & abi::kSqeFlagWaitReply)) {
                t->state = TaskState::kBlocked;
                t->blocked_pipe_idx = static_cast<int32_t>(pidx);
                t->blocked_pipe_dir = 2;
                *should_resched = true;
            }
            return abi::kErrAgain;
        }
        uint8_t tmp[128];
        uint32_t done = 0;
        while (done < n) {
            uint32_t chunk = n - done;
            if (chunk > sizeof(tmp)) chunk = sizeof(tmp);
            if (!g_hal->copy_from_user(tmp, src_va + done, chunk)) {
                if (done == 0) return abi::kErrPerm;
                break;
            }
            for (uint32_t i = 0; i < chunk; ++i) {
                p.buf[p.tail % kPipeBufCap] = tmp[i];
                ++p.tail;
            }
            done += chunk;
        }
        if (fd.kind == FdKind::kSocket && !use_shm && sqe.aux[0] != 0) {
            const uint32_t pshm = static_cast<uint32_t>(sqe.aux[0]);
            if (!shm_can_access(current_idx_ref(), pshm)) return abi::kErrPerm;
            p.passed_shm = pshm;
        }
        wake_pipe_waiters(static_cast<uint8_t>(pidx), 1);
        return static_cast<int32_t>(done);
    }
    if (fd.kind != FdKind::kService || fd.service_idx >= kMaxServices || !g_services[fd.service_idx].active) {
        return abi::kErrInval;
    }

    ServiceEndpoint& svc = g_services[fd.service_idx];
    abi::IpcMsg msg{};
    msg.req_id = g_next_req_id++;
    msg.client_id = t->id;
    msg.client_uid = t->uid;
    msg.client_gid = t->gid;
    if (resize && (!svc.is_prefix || svc.remote_cpu != 0)) return abi::kErrNotImpl;
    msg.op = sqe.opcode;
    msg.file_offset = resize ? sqe.offset : sqe.aux[1];
    msg.fid = fd.server_fid;

    if ((sqe.flags & abi::kSqeFlagShm) != 0) {
        const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
        if (!validate_shm_range(shm_id, sqe.offset, sqe.len)) {
            return abi::kErrInval;
        }
        svc.last_client_slot = current_idx_ref();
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
            if (svc.tail - svc.head >= kServiceQueueCap) {
                return abi::kErrAgain;
            }
            svc.queue[svc.tail % kServiceQueueCap] = msg;
            ++g_zero_copy_writes;
            ++svc.tail;
            wake_service_waiters(fd.service_idx);
        }
        if ((sqe.flags & abi::kSqeFlagWaitReply) != 0) {
            t->state = TaskState::kBlocked;
            t->blocked_svc_idx = -1;
            t->blocked_req_id = msg.req_id;
            t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
            t->blocked_needs_reply = true;
            t->blocked_deadline_ticks = service_is_streaming(svc) ? 0 : (g_timer_ticks + kIpcReplyTimeoutTicks);
            note_timer_deadline(t->blocked_deadline_ticks);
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
    if (len > 0 && !g_hal->copy_from_user(msg.data, static_cast<hal::VirtAddr>(sqe.addr), len)) {
        return abi::kErrPerm;
    }
    if (svc.remote_cpu != 0) {
        if (!g_xcore_to_core1.push(msg)) return abi::kErrAgain;
        g_hal->ipi_send(g_sec_cpu_id);
    } else {
        if (svc.tail - svc.head >= kServiceQueueCap) {
            return abi::kErrAgain;
        }
        svc.queue[svc.tail % kServiceQueueCap] = msg;
        ++svc.tail;
        wake_service_waiters(fd.service_idx);
    }
    // On SMP an exiting disk program can race cons-srv on the same UART.
    // Keep its inline write completion, but let the terminal drain before
    // resuming the caller. Pipes and redirected output do not use this path.
    // A resize has no payload to complete early; its status is the server's reply.
    const bool wait_reply = resize || (sqe.flags & abi::kSqeFlagWaitReply) != 0;
    const bool drain_console = t->reserve_stdio && svc.owner_task_idx != current_idx_ref() && svc.terminal;
    if (wait_reply || drain_console) {
        t->state = TaskState::kBlocked;
        t->blocked_svc_idx = -1;
        t->blocked_req_id = msg.req_id;
        t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
        t->blocked_needs_reply = wait_reply;
        t->blocked_deadline_ticks = service_is_streaming(svc) ? 0 : (g_timer_ticks + kIpcReplyTimeoutTicks);
        note_timer_deadline(t->blocked_deadline_ticks);
        t->blocked_xcore = (svc.remote_cpu != 0);
        t->pending_ipc_done = false;
        t->pending_ipc_op = sqe.opcode;
        *should_resched = true;
        if (wait_reply) return abi::kErrAgain;
    }
    return static_cast<int32_t>(len);
}

int32_t handle_read(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kRead)) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        if (t->pending_ipc_status < 0) return t->pending_ipc_status;
        if (t->pending_ipc_status > 0 || (sqe.flags & abi::kSqeFlagWaitReply) != 0) return t->pending_ipc_status;
        return static_cast<int32_t>(sqe.len);
    }
    if (sqe.handle >= kMaxFds || t->fds[sqe.handle].kind == FdKind::kNone) {
        return abi::kErrBadFd;
    }
    const FdEntry& fd = t->fds[sqe.handle];
    if ((fd.flags & abi::kOpenRead) == 0) {
        return abi::kErrPerm;
    }
    if (fd.kind == FdKind::kPipeRead || fd.kind == FdKind::kSocket) {
        if (fd.service_idx >= kMaxPipes || !g_pipes[fd.service_idx].active) {
            return abi::kErrBadFd;
        }
        Pipe& p = g_pipes[fd.service_idx];
        const uint32_t avail = p.tail - p.head;
        if (avail == 0) {
            if (p.write_open == 0) return 0;
            t->state = TaskState::kBlocked;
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
            if (!validate_shm_range(sid, sqe.offset, n) || sid == 0 || sid - 1u >= kMaxShmObjects ||
                (t->shm_mask & (1ULL << (sid - 1u))) == 0) {
                return abi::kErrInval;
            }
            dst_va = t->shm_vas[sid - 1u] + static_cast<hal::VirtAddr>(sqe.offset);
        }
        if (n > avail) n = avail;
        uint8_t tmp[128];
        uint32_t done = 0;
        while (done < n) {
            uint32_t chunk = n - done;
            if (chunk > sizeof(tmp)) chunk = sizeof(tmp);
            for (uint32_t i = 0; i < chunk; ++i) {
                tmp[i] = p.buf[(p.head + i) % kPipeBufCap];
            }
            if (!g_hal->copy_to_user(dst_va + done, tmp, chunk)) {
                if (done > 0) wake_pipe_waiters(fd.service_idx, 2);
                return (done > 0) ? static_cast<int32_t>(done) : abi::kErrPerm;
            }
            p.head += chunk;
            done += chunk;
        }
        if (fd.kind == FdKind::kSocket && !use_shm && sqe.aux[0] != 0) {
            const uint32_t pshm = p.passed_shm;
            p.passed_shm = 0;
            if (pshm != 0) shm_grant(current_idx_ref(), pshm);
            g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &pshm, sizeof(pshm));
        }
        wake_pipe_waiters(fd.service_idx, 2);
        return static_cast<int32_t>(done);
    }
    if (fd.kind == FdKind::kTicks) {
        if (sqe.len < sizeof(uint64_t)) {
            return abi::kErrInval;
        }
        uint64_t ticks = g_timer_ticks;
        if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ticks, sizeof(ticks))) {
            return abi::kErrPerm;
        }
        return static_cast<int32_t>(sizeof(ticks));
    }
    if (fd.kind == FdKind::kProcFds) {
        Task* target = find_task_by_id(fd.server_fid);
        if (!target) return abi::kErrNoEnt;
        kern::String out;
        for (size_t i = 0; i < kMaxFds; ++i) {
            const FdKind k = target->fds[i].kind;
            if (k == FdKind::kNone) continue;
            if (!out.empty()) out += ' ';
            out.fmt("%u:", static_cast<unsigned int>(i));
            if (k == FdKind::kService && target->fds[i].service_idx < kMaxServices) {
                out.fmt("svc(%s)", g_services[target->fds[i].service_idx].path);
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
        for (uint32_t c = 0; c < hal::kMaxCpus; ++c) {
            if ((g_online_cpu_mask & (1u << c)) == 0) continue;
            out.fmt("cpu%u t=%u sw=%u sys=%u ipi=%u idle=%u\n",
                    c, g_per_cpu[c].ticks, g_per_cpu[c].switches, g_per_cpu[c].syscalls,
                    g_per_cpu[c].ipi_count,
                    static_cast<uint32_t>(__atomic_load_n(&g_per_cpu[c].idle, __ATOMIC_RELAXED)));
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
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcTop) {
        kern::String out;
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].state == TaskState::kUnused || g_tasks[i].state == TaskState::kExited) continue;
            if (!out.empty()) out += ' ';
            uint32_t nfd = 0;
            for (size_t f = 0; f < kMaxFds; ++f) {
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
        for (uint32_t c = 0; c < hal::kMaxCpus; ++c) {
            if ((g_online_cpu_mask & (1u << c)) == 0) continue;
            out.fmt(" c%u(t=%u,sw=%u)", c, g_per_cpu[c].ticks, g_per_cpu[c].switches);
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcMeminfo) {
        uint32_t shm_active = 0;
        {
            kern::SpinLockGuard sg(g_shm_lock);
            for (size_t i = 0; i < g_shm_count && i < kMaxShmObjects; ++i) {
                if (g_shm_pages[i] != 0) ++shm_active;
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
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcCwd) {
        return emit_read_result(sqe, t->cwd, t->cwd_len);
    }
    if (fd.kind == FdKind::kProcArgs) {
        return emit_read_result(sqe, t->args, t->args_len, false);
    }
    if (fd.kind == FdKind::kProcEnv) {
        return emit_read_result(sqe, t->env, t->env_len);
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
        for (size_t i = 0; i < g_dt_bus_dev_count; ++i) {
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
                const size_t avail = (off + done < g_klog_len) ? (g_klog_len - off - done) : 0;
                n = avail < sqe.len - done ? avail : sqe.len - done;
                if (n > sizeof(tmp)) n = sizeof(tmp);
                for (size_t i = 0; i < n; ++i) tmp[i] = g_klog[(g_klog_head + off + done + i) % kKlogCap];
            }
            if (n == 0) break;
            if (shm) shm_write_bytes(shm_id, sqe.offset + done, tmp, n);
            else if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr + done), tmp, n)) return abi::kErrPerm;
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
            if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr + done), kZeros, c)) return abi::kErrPerm;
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
    if (fd.kind == FdKind::kProcUptime) {
        const uint64_t ms = g_timer_ticks * 10ULL;
        const uint64_t sec = abi::divmod_u64_u32(ms, 1000u, nullptr);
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
        const uint64_t now = g_rtc_base_secs + abi::divmod_u64_u32(g_timer_ticks, 100u, nullptr);
        kern::String out;
        out.fmt("%llu\n", static_cast<unsigned long long>(now));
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
        for (uint32_t c = 0; c < hal::kMaxCpus; ++c) {
            if ((g_online_cpu_mask & (1u << c)) == 0) continue;
            out.fmt("cpu%u: ticks=%u switches=%u syscalls=%u ipi=%u tlb=%u\n",
                    c, g_per_cpu[c].ticks, g_per_cpu[c].switches, g_per_cpu[c].syscalls,
                    g_per_cpu[c].ipi_count, g_per_cpu[c].tlb_flushes);
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcCpuTopo) {
        kern::String out;
        for (uint32_t c = 0; c < hal::kMaxCpus; ++c) {
            if ((g_online_cpu_mask & (1u << c)) == 0) continue;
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
            out.fmt(" aml_objs=%u prt=%u\n", g_boot->acpi_aml_nodes, g_boot->acpi_prt_count);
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
                out.fmt("%02x:%02x.%u %04x:%04x cls=%02x:%02x bar0=0x",
                        d.bus, d.slot, d.func, d.vendor, d.device, d.cls, d.sub);
                if (b0.addr > 0xFFFFFFFFULL) {
                    out.fmt("%08x", static_cast<uint32_t>(b0.addr >> 32));
                }
                out.fmt("%08x(%s", static_cast<uint32_t>(b0.addr & 0xFFFFFFFFu),
                        (b0.flags & abi::kPciBarIo) ? "io" : "mmio");
                if (b0.size != 0) out.fmt(",%llu", static_cast<unsigned long long>(b0.size));
                if (d.msi_cap != 0) out += ",msi";
                if (d.msix_cap != 0) out += ",msix";
                out.fmt(") irq=%u bm=%u drv=%s name=%s\n",
                        d.irq, ((d.cmd & abi::kPciCmdBusMaster) != 0) ? 1u : 0u,
                        d.driver[0] != '\0' ? d.driver : "none",
                        abi::pci_device_name(d.vendor, d.device, d.cls, d.sub));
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
        uint32_t sec_of_day = 0;
        uint64_t days = abi::divmod_u64_u32(epoch, 86400u, &sec_of_day);
        // Clamp to 1 billion years (2,500,000 Gregorian 400-year cycles) to prevent u32 year overflow.
        constexpr uint64_t kMaxRtcDays = 365242500000ULL;
        if (days > kMaxRtcDays) days = kMaxRtcDays;
        const uint32_t hour = sec_of_day / 3600u, min  = (sec_of_day % 3600u) / 60u;
        const uint32_t sec  = sec_of_day % 60u;
        uint32_t rem_days = 0;
        const uint64_t cycles400 = abi::divmod_u64_u32(days, 146097u, &rem_days);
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
        const uint64_t ticks = g_timer_ticks, now = g_hal->timer_now();
        const uint32_t hz_khz = static_cast<uint32_t>(abi::divmod_u64_u32(g_boot->timer_freq_hz, 1000u, nullptr));
        const uint64_t us = (hz_khz > 0) ? abi::divmod_u64_u32(now * 1000ULL, hz_khz, nullptr) : (ticks * 10000ULL);
        kern::String out;
        out.fmt("uptime_ms=%llu ticks=%llu us=%llu",
                static_cast<unsigned long long>(ticks * 10ULL),
                static_cast<unsigned long long>(ticks),
                static_cast<unsigned long long>(us));
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcStatus) {
        Task* target = find_task_by_id(fd.server_fid);
        if (!target) return abi::kErrNoEnt;
        const char st = target->status_char();
        kern::String out;
        const uint32_t core = (target->running_on_cpu >= 0)
            ? static_cast<uint32_t>(target->running_on_cpu)
            : target->last_cpu;
        out.fmt("pid=%u name=%s state=%c core=%u pages=%u caps=0x%x uid=%u gid=%u nice=%d aff=0x%x",
                target->id, target->name, st, core, static_cast<uint32_t>(target->owned.size()),
                target->caps, target->uid, target->gid, static_cast<int>(target->nice),
                target->cpu_affinity);
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kVfsDir) {
        kern::String out;
        auto list_svc_prefix = [&](const char* pfx, size_t pfx_len) {
            for (size_t i = 0; i < kMaxServices; ++i) {
                if (!g_services[i].active) continue;
                if (!prefix_matches(g_services[i].path, g_services[i].path_len, pfx, pfx_len)) continue;
                const char* sub = g_services[i].path + pfx_len + 1;
                if (!out.empty()) out += ' ';
                out += sub;
                if (g_services[i].is_prefix) out += '/';
            }
        };
        if (fd.server_fid == 0) { // /proc
            out += "ps mounts args env cwd meminfo top uptime cpuinfo cputopo cmdline rtc perf loadavg";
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
            out += "boot/ dev/ etc/ ";
            for (const auto& svc : g_services) {
                if (svc.active && svc.is_prefix && str_eq(svc.path, svc.path_len, "/ext2")) {
                    out += "ext2/ ";
                    break;
                }
            }
            out += "fs/ net/ proc/ srv/ tmp/";
        } else if (fd.server_fid == 8) { // /srv
            static constexpr const char* kSrvNames[] = {"cons", "blk", "fs", "net", "tmpfs", "svc"};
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
        for (size_t i = 0; i < kMaxServices; ++i) {
            if (!g_services[i].active) continue;
            const char* src = "srv";
            if (g_services[i].owner_task_idx < g_task_count && g_tasks[g_services[i].owner_task_idx].name[0] != '\0') {
                src = g_tasks[g_services[i].owner_task_idx].name;
            }
            const char* fstype = g_services[i].is_prefix ? "p9fs" : "devfs";
            if (str_eq(g_services[i].path, g_services[i].path_len, "/ext2")) fstype = "ext2";
            else if (str_eq(g_services[i].path, g_services[i].path_len, "/fat")) fstype = "vfat";
            else if (str_eq(g_services[i].path, g_services[i].path_len, "/nfs")) fstype = "nfs4";
            else if (str_eq(g_services[i].path, g_services[i].path_len, "/tmp")) fstype = "tmpfs";
            else if (str_eq(g_services[i].path, g_services[i].path_len, "/fs")) fstype = "ramfs";
            out.fmt("%s %s %s %s 0 0\n", src, g_services[i].path, fstype,
                    g_services[i].remote_cpu != 0 ? "rw,c1" : "rw");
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
        if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &val, sizeof(uint32_t))) {
            return abi::kErrPerm;
        }
        return static_cast<int32_t>(sizeof(uint32_t));
    }
    if (fd.kind == FdKind::kService && fd.service_idx < kMaxServices && g_services[fd.service_idx].active) {
        ServiceEndpoint& svc = g_services[fd.service_idx];
        if ((sqe.flags & abi::kSqeFlagShm) == 0) {
            return abi::kErrInval;
        }
        const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
        if (!validate_shm_range(shm_id, sqe.offset, sqe.len)) {
            return abi::kErrInval;
        }
        svc.last_client_slot = current_idx_ref();
        if (svc.remote_cpu != 0) {
            shm_grant_core1(shm_id);
        } else {
            shm_grant(svc.owner_task_idx, shm_id);
        }
        // Build local SHM requests directly in the free slot. Clear the inline
        // payload as well, since a previous request may have used it.
        if (svc.remote_cpu == 0 && svc.tail - svc.head >= kServiceQueueCap) {
            return abi::kErrAgain;
        }
        abi::IpcMsg remote_msg;
        abi::IpcMsg& msg = svc.remote_cpu != 0 ? remote_msg : svc.queue[svc.tail % kServiceQueueCap];
        msg = {};
        msg.req_id = g_next_req_id++;
        msg.client_id = t->id;
        msg.client_uid = t->uid;
        msg.client_gid = t->gid;
        msg.op = static_cast<uint32_t>(abi::OpCode::kRead);
        msg.len = sqe.len;
        msg.shm_id = shm_id;
        msg.shm_offset = static_cast<uint32_t>(sqe.offset);
        msg.file_offset = sqe.aux[1];
        msg.fid = fd.server_fid;
        if (svc.remote_cpu != 0) {
            if (!g_xcore_to_core1.push(msg)) return abi::kErrAgain;
            g_hal->ipi_send(g_sec_cpu_id);
        } else {
            ++svc.tail;
            wake_service_waiters(fd.service_idx);
        }
        t->state = TaskState::kBlocked;
        t->blocked_svc_idx = -1;
        t->blocked_req_id = msg.req_id;
        t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
        t->blocked_needs_reply = true;
        t->blocked_deadline_ticks = service_is_streaming(svc) ? 0 : (g_timer_ticks + kIpcReplyTimeoutTicks);
        note_timer_deadline(t->blocked_deadline_ticks);
        t->blocked_xcore = (svc.remote_cpu != 0);
        t->pending_ipc_done = false;
        t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kRead);
        *should_resched = true;
        return abi::kErrAgain;
    }
    return abi::kErrNotImpl;
}

// Terminal servers answer for their own descriptors, e.g. a PTY slave but not its master.
int32_t handle_isatty(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kIsatty)) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        return t->pending_ipc_status == 1 ? 1 : 0;
    }
    if (sqe.handle >= kMaxFds) return abi::kErrBadFd;
    const FdEntry& fd = t->fds[sqe.handle];
    // Unbound standard descriptors of disk executables fall back to /dev/cons.
    if (fd.kind == FdKind::kNone) return t->reserve_stdio && sqe.handle < 3 ? 1 : abi::kErrBadFd;
    if (fd.kind != FdKind::kService || fd.service_idx >= kMaxServices) return 0;
    ServiceEndpoint& svc = g_services[fd.service_idx];
    if (!svc.active || !svc.terminal || svc.remote_cpu != 0) return 0;
    if (svc.tail - svc.head >= kServiceQueueCap) {
        *should_resched = true;
        return abi::kErrAgain;
    }
    abi::IpcMsg& msg = svc.queue[svc.tail % kServiceQueueCap];
    msg = {};
    msg.req_id = g_next_req_id++;
    msg.client_id = t->id;
    msg.client_uid = t->uid;
    msg.client_gid = t->gid;
    msg.op = static_cast<uint32_t>(abi::OpCode::kIsatty);
    msg.fid = fd.server_fid;
    ++svc.tail;
    wake_service_waiters(fd.service_idx);
    t->state = TaskState::kBlocked;
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = svc.owner_task_idx;
    t->blocked_needs_reply = true;
    t->blocked_deadline_ticks = g_timer_ticks + kIpcReplyTimeoutTicks;
    note_timer_deadline(t->blocked_deadline_ticks);
    t->blocked_xcore = false;
    t->pending_ipc_done = false;
    t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kIsatty);
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t handle_close(Task* t, const abi::Sqe& sqe) {
    if (sqe.handle >= kMaxFds || t->fds[sqe.handle].kind == FdKind::kNone) {
        return abi::kErrBadFd;
    }
    const FdEntry& fd = t->fds[sqe.handle];
    if (fd.kind == FdKind::kPipeRead && fd.service_idx < kMaxPipes && g_pipes[fd.service_idx].active) {
        if (g_pipes[fd.service_idx].read_open > 0) --g_pipes[fd.service_idx].read_open;
        wake_pipe_waiters(fd.service_idx, 0);
        if (g_pipes[fd.service_idx].read_open == 0 && g_pipes[fd.service_idx].write_open == 0) {
            g_pipes[fd.service_idx].active = false;
        }
    } else if (fd.kind == FdKind::kPipeWrite && fd.service_idx < kMaxPipes && g_pipes[fd.service_idx].active) {
        if (g_pipes[fd.service_idx].write_open > 0) --g_pipes[fd.service_idx].write_open;
        wake_pipe_waiters(fd.service_idx, 0);
        if (g_pipes[fd.service_idx].read_open == 0 && g_pipes[fd.service_idx].write_open == 0) {
            g_pipes[fd.service_idx].active = false;
        }
    } else if (fd.kind == FdKind::kSocket) {
        if (fd.service_idx < kMaxPipes && g_pipes[fd.service_idx].active) {
            if (g_pipes[fd.service_idx].read_open > 0) --g_pipes[fd.service_idx].read_open;
            wake_pipe_waiters(fd.service_idx, 0);
            if (g_pipes[fd.service_idx].read_open == 0 && g_pipes[fd.service_idx].write_open == 0) {
                g_pipes[fd.service_idx].active = false;
            }
        }
        if (fd.server_fid < kMaxPipes && g_pipes[fd.server_fid].active) {
            if (g_pipes[fd.server_fid].write_open > 0) --g_pipes[fd.server_fid].write_open;
            wake_pipe_waiters(static_cast<uint8_t>(fd.server_fid), 0);
            if (g_pipes[fd.server_fid].read_open == 0 && g_pipes[fd.server_fid].write_open == 0) {
                g_pipes[fd.server_fid].active = false;
            }
        }
    } else if (fd.kind == FdKind::kService && fd.service_idx < kMaxServices &&
               g_services[fd.service_idx].active && g_services[fd.service_idx].is_prefix) {
        // M1: only notify the server when the last open fd referencing (service_idx, server_fid) closes.
        bool still_referenced = false;
        for (size_t ti = 0; ti < g_task_count && !still_referenced; ++ti) {
            if (g_tasks[ti].state == TaskState::kUnused) continue;
            for (size_t fi = 0; fi < kMaxFds; ++fi) {
                if (&g_tasks[ti] == t && fi == sqe.handle) continue;
                const FdEntry& o = g_tasks[ti].fds[fi];
                if (o.kind == FdKind::kService && o.service_idx == fd.service_idx && o.server_fid == fd.server_fid) {
                    still_referenced = true;
                    break;
                }
            }
        }
        ServiceEndpoint& svc = g_services[fd.service_idx];
        if (!still_referenced && svc.tail - svc.head < kServiceQueueCap) {
            abi::IpcMsg& msg = svc.queue[svc.tail % kServiceQueueCap];
            msg = abi::IpcMsg{};
            msg.req_id = g_next_req_id++;
            msg.client_id = t->id;
            msg.client_uid = t->uid;
            msg.client_gid = t->gid;
            msg.op = static_cast<uint32_t>(abi::OpCode::kClose);
            msg.fid = fd.server_fid;
            ++svc.tail;
            wake_service_waiters(fd.service_idx);
        }
    }
    t->fds[sqe.handle].kind = FdKind::kNone;
    t->fds[sqe.handle].flags = 0;
    t->fds[sqe.handle].server_fid = 0;
    return abi::kErrOk;
}

int32_t handle_dup2(Task* t, const abi::Sqe& sqe) {
    const uint32_t oldfd = sqe.handle, newfd = sqe.op_flags;
    if (oldfd >= kMaxFds || newfd >= kMaxFds || t->fds[oldfd].kind == FdKind::kNone) {
        return abi::kErrBadFd;
    }
    if (oldfd == newfd) {
        return static_cast<int32_t>(newfd);
    }
    if (t->fds[newfd].kind != FdKind::kNone) {
        abi::Sqe cl{};
        cl.handle = newfd;
        handle_close(t, cl);
    }
    const FdEntry src = t->fds[oldfd];
    t->fds[newfd] = src;
    if (src.kind == FdKind::kPipeRead && src.service_idx < kMaxPipes && g_pipes[src.service_idx].active) {
        ++g_pipes[src.service_idx].read_open;
    } else if (src.kind == FdKind::kPipeWrite && src.service_idx < kMaxPipes && g_pipes[src.service_idx].active) {
        ++g_pipes[src.service_idx].write_open;
    } else if (src.kind == FdKind::kSocket) {
        if (src.service_idx < kMaxPipes && g_pipes[src.service_idx].active) {
            ++g_pipes[src.service_idx].read_open;
        }
        if (src.server_fid < kMaxPipes && g_pipes[src.server_fid].active) {
            ++g_pipes[src.server_fid].write_open;
        }
    }
    return static_cast<int32_t>(newfd);
}

int32_t handle_poll(Task* t, const abi::Sqe& sqe) {
    const size_t count = sqe.len;
    if (count == 0 || count > 8) {
        return abi::kErrInval;
    }
    abi::PollFd pfds[8]{};
    if (!g_hal->copy_from_user(pfds, static_cast<hal::VirtAddr>(sqe.addr), count * sizeof(abi::PollFd))) {
        return abi::kErrPerm;
    }
    int32_t ready = 0;
    for (size_t i = 0; i < count; ++i) {
        pfds[i].revents = 0;
        const int32_t fdi = pfds[i].fd;
        if (fdi < 0 || static_cast<size_t>(fdi) >= kMaxFds || t->fds[fdi].kind == FdKind::kNone) {
            pfds[i].revents = abi::kPollNval;
            ++ready;
            continue;
        }
        const FdEntry& fd = t->fds[fdi];
        uint16_t rev = 0;
        if (fd.kind == FdKind::kPipeRead && fd.service_idx < kMaxPipes && g_pipes[fd.service_idx].active) {
            const Pipe& p = g_pipes[fd.service_idx];
            if (p.tail - p.head > 0) rev |= abi::kPollIn;
            if (p.write_open == 0) rev |= abi::kPollHup;
        } else if (fd.kind == FdKind::kPipeWrite && fd.service_idx < kMaxPipes && g_pipes[fd.service_idx].active) {
            const Pipe& p = g_pipes[fd.service_idx];
            if (kPipeBufCap - (p.tail - p.head) > 0) rev |= abi::kPollOut;
            if (p.read_open == 0) rev |= abi::kPollHup;
        } else if (fd.kind == FdKind::kSocket) {
            if (fd.service_idx < kMaxPipes && g_pipes[fd.service_idx].active) {
                const Pipe& in_p = g_pipes[fd.service_idx];
                if (in_p.tail - in_p.head > 0) rev |= abi::kPollIn;
                if (in_p.write_open == 0) rev |= abi::kPollHup;
            }
            if (fd.server_fid < kMaxPipes && g_pipes[fd.server_fid].active) {
                const Pipe& out_p = g_pipes[fd.server_fid];
                if (kPipeBufCap - (out_p.tail - out_p.head) > 0 && out_p.read_open > 0) rev |= abi::kPollOut;
                if (out_p.read_open == 0) rev |= abi::kPollHup;
            }
        } else if (fd.kind == FdKind::kSocket) {
        if (fd.service_idx < kMaxPipes && g_pipes[fd.service_idx].active) {
            if (g_pipes[fd.service_idx].read_open > 0) --g_pipes[fd.service_idx].read_open;
            wake_pipe_waiters(fd.service_idx, 0);
            if (g_pipes[fd.service_idx].read_open == 0 && g_pipes[fd.service_idx].write_open == 0) {
                g_pipes[fd.service_idx].active = false;
            }
        }
        if (fd.server_fid < kMaxPipes && g_pipes[fd.server_fid].active) {
            if (g_pipes[fd.server_fid].write_open > 0) --g_pipes[fd.server_fid].write_open;
            wake_pipe_waiters(static_cast<uint8_t>(fd.server_fid), 0);
            if (g_pipes[fd.server_fid].read_open == 0 && g_pipes[fd.server_fid].write_open == 0) {
                g_pipes[fd.server_fid].active = false;
            }
        }
    } else if (fd.kind == FdKind::kService && fd.service_idx < kMaxServices && g_services[fd.service_idx].active) {
            rev |= abi::kPollIn;
            if (g_services[fd.service_idx].tail - g_services[fd.service_idx].head < kServiceQueueCap) {
                rev |= abi::kPollOut;
            }
        } else {
            rev |= abi::kPollIn;
        }
        pfds[i].revents = static_cast<uint16_t>(rev & (pfds[i].events | abi::kPollHup | abi::kPollNval));
        if (pfds[i].revents != 0) ++ready;
    }
    if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), pfds, count * sizeof(abi::PollFd))) {
        return abi::kErrPerm;
    }
    return ready;
}

int32_t handle_pipe(Task* t, const abi::Sqe& sqe) {
    if (sqe.len < sizeof(int32_t) * 2) {
        return abi::kErrInval;
    }
    for (size_t i = 0; i < kMaxPipes; ++i) {
        if (!g_pipes[i].active) {
            const int32_t rfd = alloc_fd(t, FdKind::kPipeRead, static_cast<uint8_t>(i), abi::kOpenRead);
            if (rfd < 0) return rfd;
            const int32_t wfd = alloc_fd(t, FdKind::kPipeWrite, static_cast<uint8_t>(i), abi::kOpenWrite);
            if (wfd < 0) {
                t->fds[rfd].kind = FdKind::kNone;
                return wfd;
            }
            g_pipes[i].active = true;
            g_pipes[i].read_open = 1;
            g_pipes[i].write_open = 1;
            g_pipes[i].head = 0;
            g_pipes[i].tail = 0;
            g_pipes[i].passed_shm = 0;
            const int32_t pair[2] = {rfd, wfd};
            if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), pair, sizeof(pair))) {
                t->fds[rfd].kind = FdKind::kNone;
                t->fds[wfd].kind = FdKind::kNone;
                g_pipes[i].active = false;
                return abi::kErrPerm;
            }
            return abi::kErrOk;
        }
    }
    return abi::kErrNoMem;
}

int32_t handle_socketpair(Task* t, const abi::Sqe& sqe) {
    if (sqe.len < sizeof(int32_t) * 2) return abi::kErrInval;
    size_t pa = kMaxPipes, pb = kMaxPipes;
    for (size_t i = 0; i < kMaxPipes; ++i) {
        if (!g_pipes[i].active) {
            if (pa == kMaxPipes) pa = i;
            else { pb = i; break; }
        }
    }
    if (pb == kMaxPipes) return abi::kErrNoMem;
    const int32_t fd0 = alloc_fd(t, FdKind::kSocket, static_cast<uint8_t>(pb),
                                 abi::kOpenRead | abi::kOpenWrite, static_cast<uint32_t>(pa));
    if (fd0 < 0) return fd0;
    const int32_t fd1 = alloc_fd(t, FdKind::kSocket, static_cast<uint8_t>(pa),
                                 abi::kOpenRead | abi::kOpenWrite, static_cast<uint32_t>(pb));
    if (fd1 < 0) {
        t->fds[fd0].kind = FdKind::kNone;
        return fd1;
    }
    const size_t idxs[2] = {pa, pb};
    for (size_t k = 0; k < 2; ++k) {
        const size_t idx = idxs[k];
        g_pipes[idx].active = true;
        g_pipes[idx].read_open = 1;
        g_pipes[idx].write_open = 1;
        g_pipes[idx].head = 0;
        g_pipes[idx].tail = 0;
        g_pipes[idx].passed_shm = 0;
    }
    const int32_t pair[2] = {fd0, fd1};
    if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), pair, sizeof(pair))) {
        t->fds[fd0].kind = FdKind::kNone;
        t->fds[fd1].kind = FdKind::kNone;
        g_pipes[pa].active = false;
        g_pipes[pb].active = false;
        return abi::kErrPerm;
    }
    return abi::kErrOk;
}

int32_t dequeue_ipc_msg(uint32_t endpoint, hal::VirtAddr dst) {
    ServiceEndpoint& svc = g_services[endpoint];
    abi::IpcMsg& msg = svc.queue[svc.head % kServiceQueueCap];
    msg.reserved = (msg.reserved & 0xFFFF0000u) | endpoint;
    if (!g_hal->copy_to_user(dst, &msg, sizeof(msg))) return abi::kErrPerm;
    ++svc.head;
    if (svc.head == svc.tail) g_ready_services &= ~(1ULL << endpoint);
    return static_cast<int32_t>(sizeof(msg));
}

int32_t handle_ipc_recv(Task* t, const abi::Sqe& sqe) {
    if (sqe.len < sizeof(abi::IpcMsg)) {
        return abi::kErrInval;
    }
    if (sqe.handle == abi::kIpcRecvAny) {
        for (uint64_t mask = g_ready_services; mask; mask &= mask - 1) {
            const uint32_t i = __builtin_ctzll(mask);
            ServiceEndpoint& svc = g_services[i];
            if (svc.active && svc.owner_task_idx == current_idx_ref() && svc.head != svc.tail) {
                return dequeue_ipc_msg(i, static_cast<hal::VirtAddr>(sqe.addr));
            }
        }
        if ((sqe.op_flags & abi::kIpcRecvNoWait) != 0) {
            return abi::kErrAgain; // Non-blocking poll for batched server drain
        }
        int32_t wake_irq = -1;
        uint32_t irq_bit = 0;
        if ((sqe.op_flags & abi::kIpcRecvWakeIrq) != 0) {
            const uint64_t irq = sqe.aux[0];
            const uint32_t slot = static_cast<uint32_t>(t - g_tasks);
            if (irq == 0 || irq >= kMaxDelegatedIrqs || slot >= 32 || (g_irq_owner[irq] & (1u << slot)) == 0) {
                return abi::kErrPerm;
            }
            wake_irq = static_cast<int32_t>(irq);
            irq_bit = 1u << slot;
            // A pending IRQ ends the wait at once; the line stays masked until the device was serviced.
            if ((__atomic_fetch_and(&g_irq_pending_mask[irq], ~irq_bit, __ATOMIC_ACQ_REL) & irq_bit) != 0) {
                g_hal->irq_enable(static_cast<hal::IrqId>(irq));
                return 0;
            }
        }
        t->state = TaskState::kBlocked;
        t->blocked_svc_idx = -2;
        t->blocked_req_id = 0;
        t->blocked_deadline_ticks = 0;
        t->blocked_irq = wake_irq;
        t->sleep_until_tick = 0;
        if ((sqe.op_flags & abi::kIpcRecvTimeout) != 0 && sqe.aux[1] != 0) {
            const uint64_t ticks = (sqe.aux[1] + 9u) / 10u; // 100 Hz tick
            t->sleep_until_tick = g_timer_ticks + ticks;
            t->sleep_op = sqe.opcode;
            note_timer_deadline(t->sleep_until_tick);
        }
        if (wake_irq >= 0) {
            g_hal->irq_enable(static_cast<hal::IrqId>(wake_irq));
            if ((__atomic_fetch_and(&g_irq_pending_mask[wake_irq], ~irq_bit, __ATOMIC_ACQ_REL) & irq_bit) != 0) {
                t->state = TaskState::kRunnable;
                t->blocked_svc_idx = -1;
                t->blocked_irq = -1;
                t->sleep_until_tick = 0;
                g_hal->irq_enable(static_cast<hal::IrqId>(wake_irq));
                return 0;
            }
        }
        return abi::kErrAgain;
    }
    if (sqe.handle >= kMaxServices || !g_services[sqe.handle].active) {
        return abi::kErrBadFd;
    }
    ServiceEndpoint& svc = g_services[sqe.handle];
    if (svc.owner_task_idx != current_idx_ref()) {
        return abi::kErrPerm;
    }
    if (svc.head == svc.tail) {
        t->state = TaskState::kBlocked;
        t->blocked_svc_idx = static_cast<int32_t>(sqe.handle);
        t->blocked_req_id = 0;
        t->blocked_deadline_ticks = 0;
        return abi::kErrAgain;
    }
    return dequeue_ipc_msg(sqe.handle, static_cast<hal::VirtAddr>(sqe.addr));
}

int32_t handle_ipc_reply(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapServer) == 0) {
        return abi::kErrPerm;
    }
    if (sqe.handle == 0) {
        return abi::kErrInval;
    }
    ++g_ipc_replies;
    wake_req_waiters(sqe.handle, static_cast<int32_t>(sqe.op_flags), static_cast<uint32_t>(current_idx_ref()));
    return abi::kErrOk;
}

bool task_va_range_busy(const Task* t, hal::VirtAddr start_va, size_t num_pages);
hal::VirtAddr default_mmap_base();
bool find_free_va_range(const Task* t, hal::VirtAddr start_va, size_t reserve_bytes,
                        hal::VirtAddr guard_limit, hal::VirtAddr* out_va);

int32_t dev_map_mmio_range(Task* t, hal::VirtAddr va, hal::PhysAddr pa,
                           size_t num_pages, bool* out_newly_mapped = nullptr) {
    if (out_newly_mapped) *out_newly_mapped = false;
    if (num_pages == 0) return abi::kErrOk;
    if (task_va_range_busy(t, va, num_pages)) {
        bool same = (g_hal->aspace_query_page != nullptr);
        if (same) {
            for (size_t p = 0; p < num_pages; ++p) {
                hal::PhysAddr cur_pa = 0;
                if (!g_hal->aspace_query_page(t->aspace, va + static_cast<hal::VirtAddr>(p) * 4096u, &cur_pa, nullptr) ||
                    cur_pa != pa + static_cast<hal::PhysAddr>(p) * 4096u) {
                    same = false;
                    break;
                }
            }
        }
        return same ? abi::kErrOk : abi::kErrExists;
    }
    for (size_t p = 0; p < num_pages; ++p) {
        if (!g_hal->aspace_map_page(t->aspace, va + static_cast<hal::VirtAddr>(p) * 4096u,
                                    pa + static_cast<hal::PhysAddr>(p) * 4096u,
                                    hal::kMapRead | hal::kMapWrite | hal::kMapDevice)) {
            for (size_t u = 0; u < p; ++u) {
                g_hal->aspace_map_page(t->aspace, va + static_cast<hal::VirtAddr>(u) * 4096u, 0, 0);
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
        if (m.aspace == aspace && va < m.va + m.bytes && m.va < va + bytes) {
            *next = m.va + static_cast<hal::VirtAddr>(m.bytes);
            return true;
        }
    }
    return false;
}

// Map [pa, pa + bytes) into t's device VA; reuses an identical existing mapping of the same aspace.
int32_t dev_map_alloc(Task* t, hal::PhysAddr pa, uint64_t bytes, uint32_t attr, hal::VirtAddr* out_va) {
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
                *out_va = m.va;
                return abi::kErrOk;
            }
        }
    }
    const bool hal_window = g_boot->dev_vsize != 0;
    const hal::VirtAddr base = hal_window ? g_boot->dev_vbase : default_mmap_base();
    const hal::VirtAddr end = hal_window ? g_boot->dev_vbase + g_boot->dev_vsize
                                         : g_boot->user_vbase + g_boot->user_vsize - 17u * page_sz;
    if (bytes > static_cast<uint64_t>(end - base)) return abi::kErrNoMem;
    // 2 MiB alignment for large apertures keeps page-table usage dense.
    const hal::VirtAddr align = (bytes >= 0x200000u) ? 0x200000u : page_sz;
    const size_t pages = static_cast<size_t>(bytes / page_sz);
    hal::VirtAddr va = base;
    for (;;) {
        va = (va + align - 1u) & ~(align - 1u);
        if (va < base || va > end || static_cast<uint64_t>(end - va) < bytes) return abi::kErrNoMem;
        hal::VirtAddr next = 0;
        if (dev_va_overlaps(t->aspace, va, bytes, &next)) {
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
        if (!g_dev_maps.push_back(DevMapping{t->aspace, attr, pa, bytes, va})) return abi::kErrNoMem;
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
    if ((b.flags & abi::kPciBarIo) != 0u || b.size == 0 || b.addr == 0) return;
    const uint64_t page_sz = g_boot->page_size;
    const hal::PhysAddr pa = b.addr & ~(page_sz - 1u);
    const uint64_t sub = b.addr - pa;
    const bool pref = (b.flags & abi::kPciBarPrefetch) != 0u;
    const uint32_t attr = hal::kMapDevice | ((wc && pref) ? hal::kMapWriteCombine : 0u);
    uint64_t bytes = (sub + b.size + page_sz - 1u) & ~(page_sz - 1u);
    if (bytes > static_cast<uint64_t>(~static_cast<size_t>(0))) bytes = static_cast<uint64_t>(~static_cast<size_t>(0)) & ~(page_sz - 1u);
    hal::VirtAddr va = 0;
    int32_t rc = dev_map_alloc(t, pa, bytes, attr, &va);
    while (rc != abi::kErrOk && pref && bytes > page_sz) {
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
int32_t cpu_reg_read_on(hal::CpuId cpu, uint32_t reg, uint64_t* out) {
    if (!g_hal->cpu_reg_read) return abi::kErrNotImpl;
    if (cpu >= hal::kMaxCpus || (g_online_cpu_mask & (1u << cpu)) == 0 ||
        __atomic_load_n(&g_per_cpu[cpu].online, __ATOMIC_ACQUIRE) == 0) {
        return abi::kErrNoEnt;
    }
    const hal::CpuId me = current_cpu();
    if (cpu == me) return hw_reg_status(g_hal->cpu_reg_read(reg, out));
    if (!g_hal->ipi_send) return abi::kErrNotImpl;
    auto poll = [me]() {
        service_pending_tlb_shootdown(me);
        service_cpu_reg_request(me);
    };
    g_cpu_reg_lock.lock_polling(poll);
    PerCpu& pc = g_per_cpu[cpu];
    pc.reg_num = reg;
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
    if (done) *out = pc.reg_val;
    g_cpu_reg_lock.unlock();
    return rc;
}

int32_t handle_dev_map(Task* t, const abi::Sqe& sqe) {
    if (sqe.op_flags == abi::kDevMapPciCfgWrite) {
        // Owner-only masked write32 to the device-specific config region (no header/BAR access).
        abi::PciCfgWrite w{};
        const uint16_t reg = static_cast<uint16_t>(sqe.aux[1] & 0xFFCu);
        if (sqe.len < sizeof(w) || reg < abi::kPciCfgDevSpecific || !g_hal->pci_read32 || !g_hal->pci_write32 ||
            !g_hal->copy_from_user(&w, static_cast<hal::VirtAddr>(sqe.addr), sizeof(w))) {
            return abi::kErrInval;
        }
        const uint32_t bdf = static_cast<uint32_t>(sqe.aux[0]);
        for (size_t i = 0; i < g_pci_devs.size(); ++i) {
            const PciDevice& d = g_pci_devs[i];
            if (d.bus != ((bdf >> 8) & 0xFFu) || d.slot != ((bdf >> 3) & 0x1Fu) || d.func != (bdf & 0x7u)) continue;
            if ((t->caps & abi::kCapSuper) == 0 && (d.owner_pid == 0 || d.owner_pid != t->id)) return abi::kErrPerm;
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
            rc = cpu_reg_read_on(static_cast<hal::CpuId>(sqe.aux[0]), static_cast<uint32_t>(sqe.aux[1]), &v);
            if (rc == abi::kErrOk && !g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &v, sizeof(v))) {
                rc = abi::kErrPerm;
            }
        } else if (g_hal->sideband_read) {
            if (sqe.len < sizeof(uint32_t)) return abi::kErrInval;
            uint32_t v = 0;
            rc = hw_reg_status(g_hal->sideband_read(static_cast<uint32_t>(sqe.aux[2]), static_cast<uint32_t>(sqe.aux[0]),
                                                    static_cast<uint32_t>(sqe.aux[1]), &v));
            if (rc == abi::kErrOk && !g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &v, sizeof(v))) {
                rc = abi::kErrPerm;
            }
        }
        return rc;
    }
    if (sqe.op_flags == 3 || sqe.op_flags == 4 || sqe.op_flags == abi::kDevMapEhciHandoff) {
        // op_flags == 3: scoped per-device PCI handle (BAR mapping + metadata).
        // op_flags == 4: scoped PCI config space read32 (aux[0]=bdf, aux[1]=offset).
        // kDevMapEhciHandoff: scoped EHCI USBLEGSUP BIOS-to-OS handoff (aux[0]=bdf, aux[1]=eecp).
        const uint32_t bdf = static_cast<uint32_t>(sqe.aux[0]);
        const uint8_t bus  = static_cast<uint8_t>((bdf >> 8) & 0xFFu);
        const uint8_t slot = static_cast<uint8_t>((bdf >> 3) & 0x1Fu);
        const uint8_t func = static_cast<uint8_t>(bdf & 0x7u);
        for (size_t i = 0; i < g_pci_devs.size(); ++i) {
            const PciDevice& d = g_pci_devs[i];
            if (d.bus == bus && d.slot == slot && d.func == func) {
                const bool allowed =
                    ((t->caps & abi::kCapSuper) != 0) ||
                    (d.owner_pid != 0 && d.owner_pid == t->id) ||
                    (d.cls == abi::kPciClassStorage && (t->caps & kCapBlk) != 0) ||
                    (d.cls == abi::kPciClassNetwork && (t->caps & kCapNet) != 0) ||
                    (d.cls == abi::kPciClassDisplay && (t->caps & kCapConsole) != 0) ||
                    (d.cls == abi::kPciClassMultimedia && (t->caps & kCapConsole) != 0) ||
                    (d.cls == 0x0Cu && d.sub == 0x03u && (t->caps & (kCapConsole | kCapBlk)) != 0) ||
                    (d.vendor == abi::kPciVendVirtio && d.device == abi::kPciDevVirtioInpModern &&
                     (t->caps & kCapConsole) != 0) ||
                    (d.vendor == abi::kPciVendVirtio && (d.device == 0x1009u || d.device == 0x1049u) &&
                     (t->caps & kCapBlk) != 0) ||
                    (sqe.op_flags == 4 && d.cls == abi::kPciClassBridge && d.sub == 0x00u &&
                     (t->caps & abi::kCapHwmon) != 0);
                if (!allowed) {
                    return abi::kErrPerm;
                }
                if (sqe.op_flags == 4) {
                    if (sqe.len < sizeof(uint32_t) || !g_hal->pci_read32) return abi::kErrInval;
                    const uint16_t reg = static_cast<uint16_t>(sqe.aux[1] & 0xFFCu);
                    const uint32_t val = g_hal->pci_read32(d.bus, d.slot, d.func, reg);
                    if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &val, sizeof(val))) {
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
                const uint32_t decode = pci_decode_bits(d);
                if (g_hal->pci_read32 && g_hal->pci_write32) {
                    const uint32_t cs = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand);
                    const uint32_t need = abi::kPciCmdBusMaster | decode | (is_pata ? abi::kPciCmdIoSpace : 0u);
                    const uint32_t next_cs = d.msi_enabled ? (((cs & 0xFFFFu) | need) | (1u << 10))
                                                           : (((cs & 0xFFFFu) | need) & ~(1u << 10));
                    if (next_cs != (cs & 0xFFFFu)) {
                        g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, next_cs);
                    }
                    if (is_uhci) {
                        // Disable UHCI legacy keyboard/mouse SMI emulation (PCI reg 0xC0 = LEGSUP).
                        g_hal->pci_write32(d.bus, d.slot, d.func, 0xC0u, 0x8F00u);
                    }
                }
                // SMBus hosts (PIIX4 PM function, AMD FCH) decode their ports from config space, not a BAR.
                const bool owned_smbus = d.owner_pid != 0 && d.owner_pid == t->id &&
                    ((d.cls == abi::kPciClassSerial && d.sub == 0x05u) || (d.cls == abi::kPciClassBridge && d.sub == 0x80u));
                if ((decode & abi::kPciCmdIoSpace) != 0u || is_pata || d.cls == abi::kPciClassDisplay || owned_smbus) {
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
                if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &info, sizeof(info))) {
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
            const hal::PhysAddr page_pa = dev_phys & ~0xFFFULL;
            const uint64_t sub_off = dev_phys & 0xFFFULL;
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
        if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &info, sizeof(info))) {
            return abi::kErrPerm;
        }
        return abi::kErrOk;
    }

    if (sqe.op_flags == 7) {
        // op_flags == 7: enable PCIe MSI (cap ID 0x05) for a scoped PCI device (aux[0]=bdf, aux[1]=vector).
        if (!g_hal->pci_read32 || !g_hal->pci_write32) return abi::kErrNotImpl;
        const uint32_t bdf = static_cast<uint32_t>(sqe.aux[0]);
        const uint8_t bus  = static_cast<uint8_t>((bdf >> 8) & 0xFFu);
        const uint8_t slot = static_cast<uint8_t>((bdf >> 3) & 0x1Fu);
        const uint8_t func = static_cast<uint8_t>(bdf & 0x7u);
        for (size_t i = 0; i < g_pci_devs.size(); ++i) {
            PciDevice& d = g_pci_devs[i];
            if (d.bus == bus && d.slot == slot && d.func == func) {
                const bool allowed = ((t->caps & abi::kCapSuper) != 0) ||
                                     (d.owner_pid != 0 && d.owner_pid == t->id) ||
                                     (d.cls == abi::kPciClassStorage && (t->caps & kCapBlk) != 0) ||
                                     (d.cls == abi::kPciClassNetwork && (t->caps & kCapNet) != 0);
                if (!allowed) return abi::kErrPerm;
                const uint32_t status = g_hal->pci_read32(bus, slot, func, 0x04) >> 16;
                if ((status & (1u << 4)) == 0) return abi::kErrNotImpl;
                uint8_t cap = static_cast<uint8_t>(g_hal->pci_read32(bus, slot, func, 0x34) & 0xFCu);
                for (int lim = 0; cap >= 0x40 && lim < 32; ++lim) {
                    const uint32_t hdr = g_hal->pci_read32(bus, slot, func, cap);
                    if ((hdr & 0xFFu) == 0x05u) { // MSI Capability
#if defined(__i386__) || defined(__x86_64__)
                        const uint32_t mc = (hdr >> 16) & 0xFFFFu;
                        const bool is64 = (mc & (1u << 7)) != 0;
                        const bool has_pvm = (mc & (1u << 8)) != 0;
                        const uint32_t vec = static_cast<uint32_t>(sqe.aux[1]) & 0xFFu;
                        if (vec < 0x30u || vec > 0xEFu || vec == 0x80u) return abi::kErrInval;
                        if (d.msix_cap >= 0x40u && d.msix_cap <= 0xF0u) {
                            const uint32_t mx = g_hal->pci_read32(bus, slot, func, d.msix_cap);
                            if ((mx & (1u << 31)) != 0u) {
                                g_hal->pci_write32(bus, slot, func, d.msix_cap, mx & ~(1u << 31));
                            }
                        }
                        const uint32_t msi_addr = 0xFEE00000u | ((g_boot->acpi_bsp_apic_id & 0xFFu) << 12);
                        g_hal->pci_write32(bus, slot, func, static_cast<uint8_t>(cap + 4), msi_addr);
                        if (is64) {
                            g_hal->pci_write32(bus, slot, func, static_cast<uint8_t>(cap + 8), 0u);
                            g_hal->pci_write32(bus, slot, func, static_cast<uint8_t>(cap + 12), vec);
                            if (has_pvm && cap <= 0xECu) {
                                g_hal->pci_write32(bus, slot, func, static_cast<uint8_t>(cap + 16), 0u);
                            }
                        } else {
                            g_hal->pci_write32(bus, slot, func, static_cast<uint8_t>(cap + 8), vec);
                            if (has_pvm && cap <= 0xF0u) {
                                g_hal->pci_write32(bus, slot, func, static_cast<uint8_t>(cap + 12), 0u);
                            }
                        }
                        const uint32_t new_mc = (mc & ~(0x7u << 4)) | 1u;
                        g_hal->pci_write32(bus, slot, func, cap, (hdr & 0xFFFFu) | (new_mc << 16));
                        const uint32_t cmd = g_hal->pci_read32(bus, slot, func, abi::kPciRegCommand);
                        g_hal->pci_write32(bus, slot, func, abi::kPciRegCommand, (cmd & 0xFFFFu) | (1u << 10));
                        d.msi_enabled = 1u;
                        return abi::kErrOk;
#else
                        return abi::kErrNotImpl;
#endif
                    }
                    cap = static_cast<uint8_t>((hdr >> 8) & 0xFCu);
                }
                return abi::kErrNoEnt;
            }
        }
        return abi::kErrNoEnt;
    }

    if (sqe.op_flags == 5) {
        if ((t->caps & kCapConsole) == 0) {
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
        if (sqe.len < sizeof(abi::FbBootInfo)) {
            return abi::kErrInval;
        }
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
        }
        if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &info, sizeof(info))) {
            return abi::kErrPerm;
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
        .reserved = 0,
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

    if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &info, sizeof(info))) {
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

// Check whether any page in [start_va, start_va + num_pages * page_sz) is already mapped
// in t->aspace (via hardware page table query, active VMAs, or active SHM mappings).
bool task_va_range_busy(const Task* t, hal::VirtAddr start_va, size_t num_pages) {
    if (!t || num_pages == 0) return false;
    const uint32_t page_sz = g_boot->page_size;
    // Shift rather than multiply: a checked multiply needs __multi3 on sparc64.
    const uint32_t shift = static_cast<uint32_t>(__builtin_ctz(page_sz));
    const hal::VirtAddr pages = static_cast<hal::VirtAddr>(num_pages);
    if ((pages >> (sizeof(hal::VirtAddr) * 8u - shift)) != 0) return true;
    const hal::VirtAddr bytes = pages << shift;
    if (start_va + bytes < start_va) return true;
    const hal::VirtAddr end_va = start_va + bytes;
    if (g_hal && g_hal->aspace_query_page && t->aspace != hal::kInvalidAspace) {
        for (size_t i = 0; i < num_pages; ++i) {
            hal::PhysAddr pa = 0;
            uint32_t fl = 0;
            if (g_hal->aspace_query_page(t->aspace, start_va + static_cast<hal::VirtAddr>(i) * page_sz, &pa, &fl)) {
                return true;
            }
        }
    }
    for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
        if (t->vmas[i].kind == VmaKind::kFree) continue;
        const hal::VirtAddr vend = t->vmas[i].end + (t->vmas[i].has_guard ? page_sz : 0u);
        if (start_va < vend && end_va > t->vmas[i].start) return true;
    }
    for (size_t i = 0; i < kMaxShmObjects; ++i) {
        if ((t->shm_mask & (1ULL << i)) == 0 || t->shm_vas[i] == 0) continue;
        const hal::VirtAddr sstart = t->shm_vas[i];
        const hal::VirtAddr send = sstart + static_cast<hal::VirtAddr>(t->shm_map_pages[i]) * page_sz;
        if (start_va < send && end_va > sstart) return true;
    }
    // Device mappings in the user window (HALs without a device window or page query).
    hal::VirtAddr dev_next = 0;
    return dev_va_overlaps(t->aspace, start_va, bytes, &dev_next);
}

int32_t handle_dma_alloc(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & (kCapConsole | kCapBlk | kCapNet)) == 0 && !task_owns_pci_dev(t->id)) {
        return abi::kErrPerm;
    }
    const uint32_t page_sz = g_boot->page_size;
    // op_flags == 1: resolve physical address of a pinned SHM slice for zero-copy direct DMA.
    if (sqe.op_flags == 1) {
        const uint32_t shm_id = sqe.handle;
        hal::PhysAddr base_pa = 0;
        uint32_t page_off = 0;
        {
            kern::SpinLockGuard sg(g_shm_lock);
            if (shm_id == 0 || shm_id > g_shm_count || g_shm_pages[shm_id - 1] == 0) {
                return abi::kErrInval;
            }
            if (!shm_can_access_locked(current_idx_ref(), shm_id)) {
                return abi::kErrPerm;
            }
            const uint32_t npages = g_shm_page_counts[shm_id - 1] > 0 ? g_shm_page_counts[shm_id - 1] : 1u;
            if (sqe.offset >= static_cast<uint64_t>(npages) * page_sz) {
                return abi::kErrInval;
            }
            const uint32_t off32 = static_cast<uint32_t>(sqe.offset), page_idx = off32 / page_sz;
            page_off = off32 % page_sz;
            if (page_idx >= npages || sqe.len == 0 || sqe.len > page_sz - page_off) {
                return abi::kErrInval;
            }
            base_pa = (page_idx == 0)
                ? g_shm_pages[shm_id - 1]
                : g_shm_extra_pages[shm_id - 1][page_idx];
        }
        const uint64_t pa = static_cast<uint64_t>(base_pa) + page_off;
        if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &pa, sizeof(pa))) {
            return abi::kErrPerm;
        }
        const size_t slot = static_cast<size_t>(shm_id - 1u);
        if (slot < kMaxShmObjects && (t->shm_owned_mask & (1ULL << slot)) == 0) {
            t->shm_owned_mask |= (1ULL << slot);
            kern::SpinLockGuard sg(g_shm_lock);
            __atomic_fetch_add(&g_shm_refs[slot], 1u, __ATOMIC_ACQ_REL);
        }
        return abi::kErrOk;
    }
    size_t num_pages = (sqe.len == 0) ? 1 : ((sqe.len + page_sz - 1) / page_sz);
    if (num_pages > 64 || (sqe.addr & (page_sz - 1u)) != 0) {
        return abi::kErrInval;
    }
    const hal::VirtAddr base_va = static_cast<hal::VirtAddr>(sqe.addr);
    const hal::VirtAddr uend = g_boot->user_vbase + g_boot->user_vsize;
    if (base_va < g_boot->user_vbase || base_va >= uend ||
        num_pages * static_cast<size_t>(page_sz) > static_cast<size_t>(uend - base_va)) {
        return abi::kErrInval;
    }
    if (task_va_range_busy(t, base_va, num_pages)) {
        return abi::kErrExists;
    }
    if (!t->owned.reserve(g_pmm, t->owned.size() + num_pages)) {
        return abi::kErrNoMem;
    }
    // op_flags == 2: 24-bit ISA DMA allocation (< 16 MiB, not crossing a 64 KiB boundary).
    const hal::PhysAddr pa = (sqe.op_flags == 2)
        ? g_pmm.alloc_contiguous_below(num_pages, 0x01000000u, 0x10000u)
        : g_pmm.alloc_contiguous(num_pages);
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
        t->owned.push(g_pmm,
                      pa + static_cast<hal::PhysAddr>(i) * page_sz,
                      base_va + static_cast<hal::VirtAddr>(i) * page_sz,
                      static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite));
    }
    if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &pa, sizeof(pa))) {
        return abi::kErrPerm;
    }
    return abi::kErrOk;
}

void shm_free_if_unreferenced(size_t idx) {
    hal::PhysAddr to_free[kMaxShmPagesPerObj]{};
    size_t nfree = 0;
    {
        kern::SpinLockGuard sg(g_shm_lock);
        if (g_shm_refs[idx] == 0 && g_shm_pages[idx] != 0) {
            const size_t npages = g_shm_page_counts[idx] > 0 ? g_shm_page_counts[idx] : 1u;
            for (size_t p = 0; p < npages && p < kMaxShmPagesPerObj; ++p) {
                const hal::PhysAddr pa = (p == 0) ? g_shm_pages[idx] : g_shm_extra_pages[idx][p];
                if (pa != 0) to_free[nfree++] = pa;
                g_shm_extra_pages[idx][p] = 0;
            }
            g_shm_pages[idx] = 0;
            g_shm_page_counts[idx] = 0;
            g_shm_owner[idx] = 0;
            g_shm_allowed_mask[idx] = 0;
        }
    }
    for (size_t i = 0; i < nfree; ++i) {
        g_pmm.free_page(to_free[i]);
    }
}

int32_t handle_shm_create(Task* t, const abi::Sqe& sqe) {
    const uint32_t page_sz = g_boot->page_size;
    const uint32_t page_shift = static_cast<uint32_t>(__builtin_ctz(page_sz));
    const uint64_t npages64 = (sqe.len > page_sz)
        ? ((static_cast<uint64_t>(sqe.len) + page_sz - 1ULL) >> page_shift)
        : 1ULL;
    if (npages64 == 0 || npages64 > kMaxShmPagesPerObj) return abi::kErrInval;
    const size_t npages = static_cast<size_t>(npages64);

    hal::PhysAddr alloc_pages[kMaxShmPagesPerObj]{};
    for (size_t p = 0; p < npages; ++p) {
        const hal::PhysAddr pa = g_pmm.alloc_page();
        if (pa == 0) {
            for (size_t j = 0; j < p; ++j) g_pmm.free_page(alloc_pages[j]);
            return abi::kErrNoMem;
        }
        g_hal->phys_zero(pa, page_sz);
        alloc_pages[p] = pa;
    }

    uint64_t allow = (1ULL << current_idx_ref());
    if (t->is_server) {
        for (size_t i = 0; i < kMaxServices; ++i) {
            if (g_services[i].active && g_services[i].remote_cpu == 0 &&
                g_services[i].owner_task_idx == current_idx_ref() &&
                g_services[i].last_client_slot < kMaxTasks) {
                allow |= (1ULL << g_services[i].last_client_slot);
            }
        }
    }

    size_t slot = kMaxShmObjects;
    {
        kern::SpinLockGuard sg(g_shm_lock);
        for (size_t i = 0; i < g_shm_count && i < kMaxShmObjects; ++i) {
            if (g_shm_pages[i] == 0) { slot = i; break; }
        }
        if (slot == kMaxShmObjects) {
            if (g_shm_count >= kMaxShmObjects) {
                slot = kMaxShmObjects;
            } else {
                slot = g_shm_count;
            }
        }
        if (slot < kMaxShmObjects) {
            for (size_t p = 0; p < npages; ++p) {
                g_shm_extra_pages[slot][p] = alloc_pages[p];
            }
            g_shm_pages[slot] = alloc_pages[0];
            g_shm_page_counts[slot] = static_cast<uint8_t>(npages);
            g_shm_refs[slot] = 1;
            g_shm_owner[slot] = t->id;
            g_shm_allowed_mask[slot] = allow;
            if (slot >= g_shm_count) {
                abi::atomic_store_rel(&g_shm_count, static_cast<uint32_t>(slot + 1));
            }
        }
    }
    if (slot == kMaxShmObjects) {
        for (size_t j = 0; j < npages; ++j) g_pmm.free_page(alloc_pages[j]);
        return abi::kErrNoMem;
    }
    t->shm_owned_mask |= (1ULL << slot);
    return static_cast<int32_t>(slot + 1); // 1-based shm_id
}

void invalidate_aspace_pinned_rings(hal::AspaceId aspace, hal::VirtAddr start, hal::VirtAddr end) {
    if (aspace == hal::kInvalidAspace) return;
    for (size_t i = 0; i < g_task_count; ++i) {
        Task& th = g_tasks[i];
        if (th.state != TaskState::kUnused && th.aspace == aspace && th.pinned_ring_ptr != nullptr &&
            th.pinned_ring_va + sizeof(abi::IoRing) > start && th.pinned_ring_va < end) {
            th.pinned_ring_ptr = nullptr;
            th.pinned_ring_va = 0;
        }
    }
}

int32_t handle_shm_map(Task* t, const abi::Sqe& sqe) {
    hal::PhysAddr map_pas[kMaxShmPagesPerObj]{};
    size_t total_pages = 0;
    const size_t idx = (sqe.handle > 0) ? (sqe.handle - 1u) : kMaxShmObjects;
    {
        kern::SpinLockGuard sg(g_shm_lock);
        if (sqe.handle == 0 || sqe.handle > g_shm_count) {
            return abi::kErrInval;
        }
        const hal::PhysAddr pa0 = g_shm_pages[idx];
        if (pa0 == 0) {
            return abi::kErrInval;
        }
        if (!shm_can_access_locked(current_idx_ref(), sqe.handle)) {
            return abi::kErrPerm;
        }
        total_pages = g_shm_page_counts[idx] > 0 ? g_shm_page_counts[idx] : 1u;
        if (total_pages > kMaxShmPagesPerObj) total_pages = kMaxShmPagesPerObj;
        map_pas[0] = pa0;
        for (size_t p = 1; p < total_pages; ++p) map_pas[p] = g_shm_extra_pages[idx][p];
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
    const hal::VirtAddr va = static_cast<hal::VirtAddr>(sqe.addr);
    if (idx < kMaxShmObjects && (t->shm_mask & (1ULL << idx)) != 0) {
        if (t->shm_vas[idx] == va && map_pages <= t->shm_map_pages[idx]) {
            return abi::kErrOk; // Idempotent re-map at same VA
        }
        return abi::kErrInval; // Prevent duplicate mapping overwriting shm_vas[idx] (UAF)
    }
    const uint64_t map_bytes = static_cast<uint64_t>(map_pages) * page_sz;
    if ((va & (page_sz - 1u)) != 0 || va < g_boot->user_vbase ||
        map_bytes > g_boot->user_vsize || va > g_boot->user_vbase + g_boot->user_vsize - map_bytes) {
        return abi::kErrPerm;
    }
    if (task_va_range_busy(t, va, map_pages)) {
        return abi::kErrExists;
    }
    invalidate_aspace_pinned_rings(t->aspace, va, va + static_cast<hal::VirtAddr>(map_bytes));
    for (size_t p = 0; p < map_pages; ++p) {
        if (!g_hal->aspace_map_page(t->aspace, va + p * page_sz, map_pas[p], hal::kMapRead | hal::kMapWrite)) {
            for (size_t j = 0; j < p; ++j) g_hal->aspace_map_page(t->aspace, va + j * page_sz, 0, 0);
            return abi::kErrInval;
        }
    }
    if (idx < kMaxShmObjects) {
        t->shm_vas[idx] = va;
        t->shm_map_pages[idx] = static_cast<uint8_t>(map_pages);
        if ((t->shm_mask & (1ULL << idx)) == 0) {
            t->shm_mask |= (1ULL << idx);
            kern::SpinLockGuard sg(g_shm_lock);
            __atomic_fetch_add(&g_shm_refs[idx], 1u, __ATOMIC_ACQ_REL);
        }
    }
    return abi::kErrOk;
}

int32_t handle_shm_unmap(Task* t, const abi::Sqe& sqe) {
    if (sqe.handle == 0 || sqe.handle > g_shm_count) {
        return abi::kErrInval;
    }
    const size_t idx = sqe.handle - 1;
    const uint32_t page_sz = g_boot->page_size;
    uint32_t ref_dec = 0;
    if (idx < kMaxShmObjects && (t->shm_mask & (1ULL << idx)) != 0) {
        const hal::VirtAddr va = t->shm_vas[idx];
        const size_t np = t->shm_map_pages[idx];
        if (va != 0 && t->aspace != hal::kInvalidAspace) {
            invalidate_aspace_pinned_rings(t->aspace, va, va + static_cast<hal::VirtAddr>(np * page_sz));
            for (size_t p = 0; p < np; ++p) {
                g_hal->aspace_map_page(t->aspace, va + p * page_sz, 0, 0);
            }
            tlb_shootdown_broadcast(t->aspace);
        }
        t->shm_vas[idx] = 0;
        t->shm_map_pages[idx] = 0;
        t->shm_mask &= ~(1ULL << idx);
        ++ref_dec;
    }
    if (idx < kMaxShmObjects && (t->shm_owned_mask & (1ULL << idx)) != 0) {
        t->shm_owned_mask &= ~(1ULL << idx);
        ++ref_dec;
    }
    if (ref_dec > 0 && idx < kMaxShmObjects) {
        kern::SpinLockGuard sg(g_shm_lock);
        if (g_shm_refs[idx] >= ref_dec) {
            __atomic_fetch_sub(&g_shm_refs[idx], ref_dec, __ATOMIC_ACQ_REL);
        } else {
            g_shm_refs[idx] = 0;
        }
    }
    shm_free_if_unreferenced(idx);
    return abi::kErrOk;
}

void release_task_shm(Task& t) {
    const uint32_t page_sz = g_boot->page_size;
    const hal::AspaceId aspace = t.aspace;
    uint64_t touched_mask = 0;
    uint8_t dec_counts[kMaxShmObjects]{};
    bool unmapped_any = false;
    for (size_t idx = 0; idx < kMaxShmObjects; ++idx) {
        if ((t.shm_mask & (1ULL << idx)) != 0) {
            const hal::VirtAddr va = t.shm_vas[idx];
            const size_t np = t.shm_map_pages[idx];
            if (va != 0 && aspace != hal::kInvalidAspace) {
                invalidate_aspace_pinned_rings(aspace, va, va + static_cast<hal::VirtAddr>(np * page_sz));
                for (size_t p = 0; p < np; ++p) {
                    g_hal->aspace_map_page(aspace, va + p * page_sz, 0, 0);
                }
                unmapped_any = true;
            }
            t.shm_vas[idx] = 0;
            t.shm_map_pages[idx] = 0;
            t.shm_mask &= ~(1ULL << idx);
            ++dec_counts[idx];
            touched_mask |= (1ULL << idx);
        }
        if ((t.shm_owned_mask & (1ULL << idx)) != 0) {
            t.shm_owned_mask &= ~(1ULL << idx);
            ++dec_counts[idx];
            touched_mask |= (1ULL << idx);
        }
    }
    if (unmapped_any && aspace != hal::kInvalidAspace) {
        tlb_shootdown_broadcast(aspace);
    }
    if (touched_mask != 0) {
        {
            kern::SpinLockGuard sg(g_shm_lock);
            for (size_t idx = 0; idx < kMaxShmObjects; ++idx) {
                if (dec_counts[idx] > 0) {
                    if (g_shm_refs[idx] >= dec_counts[idx]) {
                        __atomic_fetch_sub(&g_shm_refs[idx], dec_counts[idx], __ATOMIC_ACQ_REL);
                    } else {
                        g_shm_refs[idx] = 0;
                    }
                }
            }
        }
        for (size_t idx = 0; idx < kMaxShmObjects; ++idx) {
            if ((touched_mask & (1ULL << idx)) != 0) {
                shm_free_if_unreferenced(idx);
            }
        }
    }
}

bool spawn_elf_task(const hal::BootInfo& boot, uint32_t id, const char* mod_name,
                    uint32_t caps, bool is_server, hal::Word entry_arg = 0,
                    const Task* parent = nullptr);

Task* find_task_by_id(uint32_t tid) {
    for (size_t i = 0; i < g_task_count; ++i) {
        if (g_tasks[i].state != TaskState::kUnused && g_tasks[i].id == tid) {
            return &g_tasks[i];
        }
    }
    return nullptr;
}

void close_task_fds(Task& t) {
    for (size_t i = 0; i < kMaxFds; ++i) {
        const FdEntry& fd = t.fds[i];
        if (fd.kind == FdKind::kPipeRead && fd.service_idx < kMaxPipes && g_pipes[fd.service_idx].active) {
            if (g_pipes[fd.service_idx].read_open > 0) --g_pipes[fd.service_idx].read_open;
            wake_pipe_waiters(fd.service_idx, 0);
            if (g_pipes[fd.service_idx].read_open == 0 && g_pipes[fd.service_idx].write_open == 0) {
                g_pipes[fd.service_idx].active = false;
            }
        } else if (fd.kind == FdKind::kPipeWrite && fd.service_idx < kMaxPipes && g_pipes[fd.service_idx].active) {
            if (g_pipes[fd.service_idx].write_open > 0) --g_pipes[fd.service_idx].write_open;
            wake_pipe_waiters(fd.service_idx, 0);
            if (g_pipes[fd.service_idx].read_open == 0 && g_pipes[fd.service_idx].write_open == 0) {
                g_pipes[fd.service_idx].active = false;
            }
        } else if (fd.kind == FdKind::kSocket) {
            if (fd.service_idx < kMaxPipes && g_pipes[fd.service_idx].active) {
                if (g_pipes[fd.service_idx].read_open > 0) --g_pipes[fd.service_idx].read_open;
                wake_pipe_waiters(fd.service_idx, 0);
                if (g_pipes[fd.service_idx].read_open == 0 && g_pipes[fd.service_idx].write_open == 0) {
                    g_pipes[fd.service_idx].active = false;
                }
            }
            if (fd.server_fid < kMaxPipes && g_pipes[fd.server_fid].active) {
                if (g_pipes[fd.server_fid].write_open > 0) --g_pipes[fd.server_fid].write_open;
                wake_pipe_waiters(static_cast<uint8_t>(fd.server_fid), 0);
                if (g_pipes[fd.server_fid].read_open == 0 && g_pipes[fd.server_fid].write_open == 0) {
                    g_pipes[fd.server_fid].active = false;
                }
            }
        } else if (fd.kind == FdKind::kService && fd.server_fid != 0 &&
                   fd.service_idx < kMaxServices && g_services[fd.service_idx].active) {
            bool still_referenced = false;
            for (size_t ti = 0; ti < g_task_count && !still_referenced; ++ti) {
                if (g_tasks[ti].state == TaskState::kUnused) continue;
                for (size_t fi = 0; fi < kMaxFds; ++fi) {
                    if (&g_tasks[ti] == &t && fi == i) continue;
                    const FdEntry& o = g_tasks[ti].fds[fi];
                    if (o.kind == FdKind::kService && o.service_idx == fd.service_idx && o.server_fid == fd.server_fid) {
                        still_referenced = true;
                        break;
                    }
                }
            }
            ServiceEndpoint& svc = g_services[fd.service_idx];
            if (!still_referenced && svc.tail - svc.head < kServiceQueueCap) {
                abi::IpcMsg& msg = svc.queue[svc.tail % kServiceQueueCap];
                msg = abi::IpcMsg{};
                msg.req_id = g_next_req_id++;
                msg.client_id = t.id;
                msg.client_uid = t.uid;
                msg.client_gid = t.gid;
                msg.op = static_cast<uint32_t>(abi::OpCode::kClose);
                msg.fid = fd.server_fid;
                ++svc.tail;
                wake_service_waiters(fd.service_idx);
            }
        }
        t.fds[i].kind = FdKind::kNone;
        t.fds[i].flags = 0;
        t.fds[i].server_fid = 0;
    }
}

void kill_aspace_threads(hal::AspaceId aspace, const Task* exclude) {
    if (aspace == hal::kInvalidAspace) return;
    const int32_t me = static_cast<int32_t>(current_cpu());
    for (size_t i = 0; i < g_task_count; ++i) {
        Task& th = g_tasks[i];
        if (&th != exclude && th.state != TaskState::kUnused && th.is_thread && th.aspace == aspace) {
            th.state = TaskState::kExited;
            const int32_t rcpu = __atomic_load_n(&th.running_on_cpu, __ATOMIC_ACQUIRE);
            if (rcpu >= 0 && rcpu != me && static_cast<uint32_t>(rcpu) < hal::kMaxCpus) {
                __atomic_store_n(&g_per_cpu[rcpu].need_resched, 1u, __ATOMIC_RELEASE);
                if (g_hal && g_hal->ipi_send) {
                    g_hal->ipi_send(static_cast<hal::CpuId>(rcpu));
                }
                for (uint32_t spin = 0; spin < 100000u; ++spin) {
                    if (__atomic_load_n(&th.running_on_cpu, __ATOMIC_ACQUIRE) == -1) break;
                    kern_lock_release();
                    service_pending_tlb_shootdown(static_cast<hal::CpuId>(me));
                    kern::cpu_relax();
                    kern_lock_acquire();
                    if ((spin & 0x3FFu) == 0x3FFu) {
                        const int32_t cur_rcpu = __atomic_load_n(&th.running_on_cpu, __ATOMIC_ACQUIRE);
                        if (cur_rcpu >= 0 && cur_rcpu != me && static_cast<uint32_t>(cur_rcpu) < hal::kMaxCpus) {
                            __atomic_store_n(&g_per_cpu[cur_rcpu].need_resched, 1u, __ATOMIC_RELEASE);
                            if (g_hal && g_hal->ipi_send) {
                                g_hal->ipi_send(static_cast<hal::CpuId>(cur_rcpu));
                            }
                        }
                    }
                }
            }
            close_task_fds(th);
            th.aspace = hal::kInvalidAspace;
            th.is_thread = false;
            th.owned.clear(g_pmm);
            th.blocked_futex_va = 0;
            th.pinned_ring_ptr = nullptr;
            th.pinned_ring_va = 0;
            th.state = TaskState::kUnused;
        }
    }
}

void free_task_vmas(Task& t, hal::AspaceId aspace) {
    if (!g_hal || !g_hal->aspace_query_page || aspace == hal::kInvalidAspace) {
        for (size_t i = 0; i < kMaxVmasPerTask; ++i) t.vmas[i].kind = VmaKind::kFree;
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
    for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
        if (t.vmas[i].kind == VmaKind::kFree) continue;
        for (hal::VirtAddr va = t.vmas[i].start; va < t.vmas[i].end; va += page_sz) {
            hal::PhysAddr pa = 0;
            if (g_hal->aspace_query_page(aspace, va, &pa, nullptr) && pa != 0) {
                g_hal->aspace_map_page(aspace, va, 0, 0);
                if (defer_n == 64) flush_deferred();
                defer_free[defer_n++] = pa;
            }
        }
        t.vmas[i].kind = VmaKind::kFree;
        t.vmas[i].start = 0;
        t.vmas[i].end = 0;
    }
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
        if (g_pci_devs[i].owner_pid != pid) continue;
        g_pci_devs[i].owner_pid = 0;
        g_pci_devs[i].driver[0] = '\0';
    }
}

void reap_task(Task& child) {
    const uint32_t slot = static_cast<uint32_t>(&child - g_tasks);
    if (slot < 32) {
        const uint32_t bit = 1u << slot;
        for (size_t q = 0; q < kMaxDelegatedIrqs; ++q) {
            g_irq_owner[q] &= ~bit;
            __atomic_fetch_and(&g_irq_pending_mask[q], ~bit, __ATOMIC_ACQ_REL);
        }
    }
    if (slot < 64) {
        const uint64_t sbit = 1ULL << slot;
        kern::SpinLockGuard sg(g_shm_lock);
        for (size_t i = 0; i < kMaxShmObjects; ++i) {
            g_shm_allowed_mask[i] &= ~sbit;
        }
    }
    release_pci_bindings(child.id);
    close_task_fds(child);
    if (!child.is_thread) {
        if (child.aspace != hal::kInvalidAspace) {
            kill_aspace_threads(child.aspace, &child);
            release_task_shm(child);
            free_task_vmas(child, child.aspace);
            tlb_shootdown_broadcast(child.aspace);
            g_hal->aspace_destroy(child.aspace);
            child.aspace = hal::kInvalidAspace;
        } else {
            release_task_shm(child);
        }
        child.owned.free_all_and_clear(g_pmm);
    } else {
        release_task_shm(child);
        child.aspace = hal::kInvalidAspace;
        child.is_thread = false;
        child.owned.clear(g_pmm);
    }
    child.blocked_futex_va = 0;
    child.chain_fd_plus1 = 0;
    child.chain_err = 0;
    child.chain_failed = false;
    child.batch_count = 0;
    child.batch_done = 0;
    child.batch_ready = false;
    child.pinned_ring_ptr = nullptr;
    child.pinned_ring_va = 0;
    for (size_t s = 0; s < kMaxServices; ++s) {
        if (g_services[s].last_client_slot == slot) g_services[s].last_client_slot = kMaxTasks;
    }
    child.state = TaskState::kUnused;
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
#ifdef __mips__
        constexpr uintptr_t kDirectBase = 0xFFFFFFFF80000000ULL;
#else
        constexpr uintptr_t kDirectBase = 0;
#endif
        data = reinterpret_cast<uint8_t*>(kDirectBase + static_cast<uintptr_t>(pa));
        if (!g_hal->copy_from_user(data, user_va, len)) {
            release();
            return false;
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
                     const char* init_args, size_t init_args_len, bool packed_args) {
    if (elf_size < 52 || elf_data[0] != 0x7Fu || elf_data[1] != 'E' ||
        elf_data[2] != 'L' || elf_data[3] != 'F') {
        return false;
    }
    const bool release_lock = (__atomic_load_n(&g_smp_sched_ready, __ATOMIC_ACQUIRE) != 0u);
    const hal::VirtAddr pie_bias = boot.user_vbase + 0x40000 + ((task_id & 7u) * 0x10000);
    constexpr size_t kUserStackPages = 4; // 16 KiB user stack
    const hal::VirtAddr stack_top = boot.user_vbase + boot.user_vsize;
    const hal::VirtAddr stack_base = stack_top - static_cast<hal::VirtAddr>(kUserStackPages * boot.page_size);
    hal::PhysAddr stack_pas[kUserStackPages]{};
    hal::VirtAddr stack_vas[kUserStackPages]{};

    if (release_lock) kern_lock_release();
    const hal::AspaceId aspace = g_hal->aspace_create();
    if (aspace != hal::kInvalidAspace) dev_maps_forget(aspace);
    if (aspace == hal::kInvalidAspace) {
        if (release_lock) kern_lock_acquire();
        return false;
    }
    kern::ElfLoadResult elf = kern::load_elf(*g_hal, g_pmm, aspace, elf_data, elf_size, pie_bias,
                                             boot.user_vbase, boot.user_vsize);
    if (!elf.ok) {
        g_hal->aspace_destroy(aspace);
        if (release_lock) kern_lock_acquire();
        return false;
    }
    bool stack_ok = true;
    for (size_t spg = 0; spg < kUserStackPages; ++spg) {
        const hal::PhysAddr spa = g_pmm.alloc_page();
        if (spa == 0) {
            for (size_t k = 0; k < spg; ++k) g_pmm.free_page(stack_pas[k]);
            stack_ok = false;
            break;
        }
        g_hal->phys_zero(spa, boot.page_size);
        const hal::VirtAddr sva = stack_base + static_cast<hal::VirtAddr>(spg * boot.page_size);
        if (!g_hal->aspace_map_page(aspace, sva, spa, hal::kMapRead | hal::kMapWrite)) {
            g_pmm.free_page(spa);
            for (size_t k = 0; k < spg; ++k) g_pmm.free_page(stack_pas[k]);
            stack_ok = false;
            break;
        }
        stack_pas[spg] = spa;
        stack_vas[spg] = sva;
    }
    if (stack_ok && !elf.pages.reserve(g_pmm, elf.pages.size() + kUserStackPages)) {
        for (size_t k = 0; k < kUserStackPages; ++k) g_pmm.free_page(stack_pas[k]);
        stack_ok = false;
    }
    if (!stack_ok) {
        g_hal->aspace_destroy(aspace);
        elf.pages.free_all_and_clear(g_pmm);
        if (release_lock) kern_lock_acquire();
        return false;
    }
    for (size_t spg = 0; spg < kUserStackPages; ++spg) {
        elf.pages.push(g_pmm, stack_pas[spg], stack_vas[spg],
                       static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite));
    }
    if (release_lock) kern_lock_acquire();

    size_t slot = kMaxTasks;
    for (size_t i = 0; i < g_task_count; ++i) {
        if (g_tasks[i].state == TaskState::kUnused) { slot = i; break; }
    }
    if (slot == kMaxTasks) {
        if (g_task_count >= kMaxTasks) {
            g_hal->aspace_destroy(aspace);
            elf.pages.free_all_and_clear(g_pmm);
            return false;
        }
        slot = g_task_count++;
    }

    Task& t = g_tasks[slot];
    t.state = TaskState::kTransition; // Reserved until fully initialized
    t.aspace = aspace;
    t.id = task_id;
    t.reserve_stdio = true;
    t.caps = caps;
    t.uid = parent ? parent->uid : 0u;
    t.gid = parent ? parent->gid : 0u;
    t.exit_code = 0;
    __atomic_store_n(&t.stopped, false, __ATOMIC_RELEASE);
    t.blocked_svc_idx = -1;
    t.blocked_req_id = 0;
    t.blocked_wait_tid = -1;
    t.blocked_irq = -1;
    t.blocked_needs_reply = false;
    t.blocked_deadline_ticks = 0;
    t.blocked_xcore = false;
    t.pending_ipc_done = false;
    t.pending_ipc_status = 0;
    t.pending_ipc_svc = 0;
    t.owned.transfer_from(g_pmm, elf.pages);
    t.pinned_ring_va = 0;
    t.pinned_ring_ptr = nullptr;
    t.args[0] = '\0';
    t.args_len = 0;
    if (parent && parent->env_len > 0) {
        for (size_t i = 0; i <= parent->env_len; ++i) t.env[i] = parent->env[i];
        t.env_len = parent->env_len;
    } else {
        t.env[0] = '\0';
        t.env_len = 0;
    }
    t.shm_mask = 0;
    t.shm_owned_mask = 0;
    for (size_t i = 0; i < kMaxShmObjects; ++i) { t.shm_vas[i] = 0; t.shm_map_pages[i] = 0; }
    t.blocked_req_owner = 0;
    t.cpu_ticks = 0;
    t.child_cpu_ticks = 0;
    t.syscalls = 0;
    t.switches = 0;
    t.nice = parent ? parent->nice : 0;
    t.time_slice = slice_for_nice(t.nice);
    t.cpu_affinity = parent ? parent->cpu_affinity : static_cast<uint8_t>(g_online_cpu_mask);
    t.running_on_cpu = -1;
    t.last_cpu = current_cpu();
    t.sleep_until_tick = 0;
    t.alarm_tick = 0;
    for (size_t s = 0; s < 32; ++s) t.sig_handlers[s] = 0;
    t.sig_stack_top = 0;
    t.pending_sig_mask = 0;
    t.in_signal = false;
    t.blocked_futex_va = 0;
    t.is_thread = false;
    t.blocked_pipe_idx = -1;
    t.blocked_pipe_dir = 0;
    if (parent && parent->cwd_len > 0) {
        for (size_t i = 0; i <= parent->cwd_len; ++i) t.cwd[i] = parent->cwd[i];
        t.cwd_len = parent->cwd_len;
    } else {
        t.cwd[0] = '/';
        t.cwd[1] = '\0';
        t.cwd_len = 1;
    }
    t.heap_next = boot.user_vbase + 0x140000;
    t.mmap_next = default_mmap_base();
    for (size_t i = 0; i < kMaxVmasPerTask; ++i) t.vmas[i].kind = VmaKind::kFree;
    t.is_server = is_server;
    if (!is_server) g_seen_client_task = true;

    if (elf.bss_end > elf.bss_start) {
        t.vmas[0].kind      = VmaKind::kAnon;
        t.vmas[0].flags     = static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite | kPageFlagLazy);
        t.vmas[0].has_guard = 0;
        t.vmas[0].svc_fd    = 0xFFu;
        t.vmas[0].file_off  = 0;
        t.vmas[0].mod_idx   = 0xFFFFFFFFu;
        t.vmas[0].start     = elf.bss_start;
        t.vmas[0].end       = elf.bss_end;
    }
    const hal::VirtAddr min_mmap = (elf.max_vaddr + 0x1FFFFFu) & ~static_cast<hal::VirtAddr>(0xFFFFFu);
    if (min_mmap > t.mmap_next) t.mmap_next = min_mmap;
    // 1 MiB demand-paged user stack growth region below the initial 16 KiB stack (guard page below).
    if (boot.user_vsize >= 8ULL * 1024 * 1024) {
        const hal::VirtAddr st_top  = boot.user_vbase + boot.user_vsize;
        const hal::VirtAddr st_init = st_top - 4u * boot.page_size;
        const hal::VirtAddr st_low  = st_top - 256u * boot.page_size;
        t.vmas[1].kind      = VmaKind::kAnon;
        t.vmas[1].flags     = static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite | kPageFlagLazy);
        t.vmas[1].has_guard = 0;
        t.vmas[1].svc_fd    = 0xFFu;
        t.vmas[1].file_off  = 0;
        t.vmas[1].mod_idx   = 0xFFFFFFFFu;
        t.vmas[1].start     = st_low;
        t.vmas[1].end       = st_init;
    }

    size_t nlen = 0;
    while (nlen < sizeof(t.name) - 1 && name[nlen] != '\0') {
        t.name[nlen] = name[nlen];
        ++nlen;
    }
    t.name[nlen] = '\0';
    for (size_t i = 0; i < kMaxFds; ++i) {
        t.fds[i].kind = FdKind::kNone;
        t.fds[i].service_idx = 0;
        t.fds[i].flags = 0;
        t.fds[i].server_fid = 0;
    }
    for (size_t i = 0; i < kMaxTaskBinds; ++i) {
        t.binds[i] = parent ? parent->binds[i] : NamespaceBind{};
    }
    copy_task_ns(t, parent);

    g_hal->aspace_switch(aspace);
    // SysV startup stack: argc, argv[], NULL, envp[], NULL, then the strings.
    const hal::VirtAddr str_va = stack_top - sizeof(t.args) - sizeof(t.env);
    hal::Word frame[1 + abi::kSpawnArgCount + 1 + sizeof(t.env) / 2 + 1]{};
    size_t words = 1;
    auto push_strings = [&](const char* src, size_t len, hal::VirtAddr va, size_t limit, bool packed) {
        char buf[sizeof(t.env)];
        auto space = [](char c) { return c == ' ' || c == '\t' || c == '\n'; };
        for (size_t i = 0; i < len; ++i) buf[i] = src[i];
        buf[len] = '\0';
        size_t pos = 0;
        while (pos < len && limit > 0) {
            if (!packed && space(buf[pos])) { ++pos; continue; }
            frame[words++] = static_cast<hal::Word>(va + pos);
            --limit;
            while (pos < len && (packed ? buf[pos] != '\0' : !space(buf[pos]))) ++pos;
            if (pos < len) buf[pos++] = '\0';
        }
        ++words; // NULL terminator
        g_hal->copy_to_user(va, buf, packed ? len : len + 1);
    };
    push_strings(init_args_len || packed_args ? init_args : t.name,
                 init_args_len || packed_args ? init_args_len : nlen,
                 str_va, abi::kSpawnArgCount, packed_args);
    frame[0] = static_cast<hal::Word>(words - 2);
    push_strings(t.env, t.env_len, str_va + sizeof(t.args), sizeof(t.env) / 2, false);
    const size_t frame_bytes = words * sizeof(hal::Word);
    const hal::VirtAddr init_sp = (str_va - frame_bytes) & ~static_cast<hal::VirtAddr>(15);
    g_hal->copy_to_user(init_sp, frame, frame_bytes);
    const hal::Word arg = (entry_arg != 0) ? entry_arg : static_cast<hal::Word>(task_id);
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
    t.state = TaskState::kRunnable;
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
        if (!g_hal->copy_from_user(name, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) {
            return abi::kErrPerm;
        }
        name[sqe.len] = '\0';
    }
    char args_buf[abi::kSpawnArgBytes];
    size_t args_len = 0;
    const bool packed_args = (sqe.op_flags & abi::kSpawnArgv) != 0;
    if (packed_args && (!from_elf_buf || !sqe.aux[0] || !sqe.aux[1] || sqe.aux[1] > sizeof(args_buf)))
        return abi::kErrInval;
    if (sqe.aux[0] != 0 && sqe.aux[1] > 0) {
        args_len = static_cast<size_t>(sqe.aux[1]);
        if (!packed_args && args_len >= sizeof(args_buf)) args_len = sizeof(args_buf) - 1;
        if (!g_hal->copy_from_user(args_buf, static_cast<hal::VirtAddr>(sqe.aux[0]), args_len)) {
            return abi::kErrPerm;
        }
        if (packed_args) {
            size_t argc = 0;
            for (size_t i = 0; i < args_len; ++i) if (args_buf[i] == '\0') ++argc;
            if (args_buf[args_len - 1] != '\0' || argc > abi::kSpawnArgCount) return abi::kErrInval;
        } else {
            args_buf[args_len] = '\0';
        }
    }
    uint32_t new_id = g_next_task_id;
    for (size_t probe = 0; probe < kMaxTasks + 4u; ++probe) {
        if (find_task_by_id(new_id) == nullptr) {
            break;
        }
        ++new_id;
    }
    if (new_id >= g_next_task_id) g_next_task_id = new_id + 1;
    const bool spawn_srv = (sqe.op_flags & abi::kSpawnServer) != 0;
    if (spawn_srv && (caller->caps & (kCapSuper | kCapServer)) == 0) {
        return abi::kErrPerm;
    }
    const uint32_t child_caps = (sqe.handle != 0)
        ? (caller->caps & sqe.handle)
        : (spawn_srv ? kCapServer
                     : (((sqe.op_flags & abi::kSpawnNoCaps) != 0) ? 0u : (caller->caps & ~kCapSuper)));
    const hal::Word entry_arg = static_cast<hal::Word>(new_id | ((sqe.op_flags & 0xFFu) << 16));

    const bool ok = from_elf_buf
        ? spawn_elf_bytes(*g_boot, new_id, name, elf_stage.data, sqe.len, child_caps, spawn_srv, entry_arg, caller, args_buf, args_len, packed_args)
        : spawn_elf_task(*g_boot, new_id, name, child_caps, spawn_srv, entry_arg, caller);
    elf_stage.release();
    // Restore caller's address space after spawn_elf_task switched aspaces!
    g_hal->aspace_switch(caller->aspace);
    if (!ok) return abi::kErrNoMem;

    Task* child = find_task_by_id(new_id);
    if (child) {
        // Keep the legacy text representation for /proc/args consumers.
        if (packed_args) --args_len;
        for (size_t i = 0; i < args_len; ++i)
            child->args[i] = packed_args && args_buf[i] == '\0' ? ' ' : args_buf[i];
        child->args[args_len] = '\0';
        child->args_len = args_len;

        // Optional stdio inheritance: bit 32 enables fd 0 (bits 16-31) and fd 1 (bits 0-15),
        // bit 33 enables fd 2 (bits 48-63). Pipe/socket ends take a reference per inherited fd.
        auto inherit_fd = [&](size_t child_fd, uint32_t parent_fd) {
            if (parent_fd >= kMaxFds || caller->fds[parent_fd].kind == FdKind::kNone) return;
            const FdEntry& e = child->fds[child_fd] = caller->fds[parent_fd];
            if (e.kind == FdKind::kPipeRead && e.service_idx < kMaxPipes) {
                ++g_pipes[e.service_idx].read_open;
            } else if (e.kind == FdKind::kPipeWrite && e.service_idx < kMaxPipes) {
                ++g_pipes[e.service_idx].write_open;
            } else if (e.kind == FdKind::kSocket) {
                if (e.service_idx < kMaxPipes) ++g_pipes[e.service_idx].read_open;
                if (e.server_fid < kMaxPipes) ++g_pipes[e.server_fid].write_open;
            }
        };
        if ((sqe.aux[2] & abi::kSpawnStdio) != 0) {
            inherit_fd(0, static_cast<uint32_t>((sqe.aux[2] >> 16) & 0xFFFFu));
            inherit_fd(1, static_cast<uint32_t>(sqe.aux[2] & 0xFFFFu));
        }
        if ((sqe.aux[2] & abi::kSpawnStderr) != 0) {
            inherit_fd(2, static_cast<uint32_t>((sqe.aux[2] >> 48) & 0xFFFFu));
        }
        if ((sqe.op_flags & abi::kSpawnCore1) != 0 && g_online_cpu_count > 1u) {
            child->cpu_affinity = static_cast<uint8_t>(1u << g_sec_cpu_id);
            child->last_cpu = g_sec_cpu_id;
        }
        kick_idle_cpu_for(static_cast<size_t>(child - g_tasks));
    }
    return static_cast<int32_t>(new_id);
}

void cleanup_task_services(uint32_t owner_idx, bool remote_only) {
    for (size_t i = 0; i < kMaxServices; ++i) {
        ServiceEndpoint& svc = g_services[i];
        if (!svc.active) continue;
        const bool match = remote_only ? (svc.remote_cpu != 0) : (svc.remote_cpu == 0 && svc.owner_task_idx == owner_idx);
        if (!match) continue;
        while (svc.head != svc.tail) {
            const abi::IpcMsg& m = svc.queue[svc.head % kServiceQueueCap];
            wake_req_waiters(m.req_id, abi::kErrReset, kReqOwnerAny);
            ++svc.head;
        }
        g_ready_services &= ~(1ULL << i);
        svc.active = false;
        svc.remote_cpu = 0;
        svc.path[0] = '\0';
        svc.path_len = 0;
    }
    // Wake any client blocked on an already-popped in-flight single or batch request to this server.
    const uint32_t match_owner = remote_only ? kReqOwnerCore1 : owner_idx;
    for (size_t ti = 0; ti < g_task_count; ++ti) {
        Task& ct = g_tasks[ti];
        if (ct.state != TaskState::kBlocked || ct.blocked_req_owner != match_owner) continue;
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
            ct.blocked_deadline_ticks = 0;
            ct.state = TaskState::kRunnable;
            kick_idle_cpu_for(ti);
        } else if (ct.blocked_req_id != 0) {
            ct.state = TaskState::kRunnable;
            ct.blocked_req_id = 0;
            ct.blocked_req_owner = 0;
            ct.blocked_deadline_ticks = 0;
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

int32_t handle_kill(Task* caller, const abi::Sqe& sqe) {
    if ((caller->caps & kCapSuper) == 0) {
        return abi::kErrPerm;
    }
    const uint32_t target_id = sqe.handle;
    if (target_id == caller->id || target_id == 0) {
        return abi::kErrInval;
    }
    for (size_t i = 0; i < g_task_count; ++i) {
        Task& t = g_tasks[i];
        if (t.state != TaskState::kUnused && t.id == target_id) {
            if (t.state == TaskState::kExited) return abi::kErrOk;
            cleanup_task_services(static_cast<uint32_t>(i), false);
            close_task_fds(t);
            t.blocked_needs_reply = false;
            t.blocked_deadline_ticks = 0;
            t.blocked_req_id = 0;
            t.blocked_req_owner = 0;
            t.blocked_xcore = false;
            t.blocked_svc_idx = -1;
            t.exit_code = 137;
            t.state = TaskState::kExited;
            if (t.running_on_cpu >= 0 && t.running_on_cpu != static_cast<int32_t>(current_cpu()) &&
                g_hal && g_hal->ipi_send) {
                __atomic_store_n(&g_per_cpu[t.running_on_cpu].need_resched, 1u, __ATOMIC_RELEASE);
                g_hal->ipi_send(static_cast<hal::CpuId>(t.running_on_cpu));
            }
            wake_task_waiters(t.id);
            {
                KlogBuf log;
                log.puts("[kern] killed task #");
                log.put_uint(t.id);
                log.puts(" (");
                log.puts(t.name);
                log.puts(")\n");
                klog_emit_unlocked_kern(log);
            }
            return abi::kErrOk;
        }
    }
    return abi::kErrNoEnt;
}

void deliver_signal(size_t task_idx, uint32_t sig) {
    Task& t = g_tasks[task_idx];
    if (t.state == TaskState::kUnused || t.state == TaskState::kExited) return;
    if (sig == 0 || sig > 31) return;
    if (sig == abi::kSigTstp) {
        __atomic_store_n(&t.stopped, true, __ATOMIC_RELEASE);
        if (t.running_on_cpu >= 0 && t.running_on_cpu != static_cast<int32_t>(current_cpu()) &&
            g_hal && g_hal->ipi_send) {
            __atomic_store_n(&g_per_cpu[t.running_on_cpu].need_resched, 1u, __ATOMIC_RELEASE);
            g_hal->ipi_send(static_cast<hal::CpuId>(t.running_on_cpu));
        }
        return;
    }
    if (sig == abi::kSigCont) {
        if (t.stopped) {
            __atomic_store_n(&t.stopped, false, __ATOMIC_RELEASE);
            kick_idle_cpu_for(task_idx);
        }
        return;
    }
    const hal::VirtAddr handler = (sig == abi::kSigKill) ? abi::kSigDfl : t.sig_handlers[sig];
    if (handler == abi::kSigIgn) return;
    if (handler != abi::kSigDfl && t.sig_stack_top != 0) {
        if (t.in_signal || (t.running_on_cpu >= 0 && t.running_on_cpu != static_cast<int32_t>(current_cpu()))) {
            t.pending_sig_mask |= (1u << sig);
            if (t.running_on_cpu >= 0 && t.running_on_cpu != static_cast<int32_t>(current_cpu()) &&
                g_hal && g_hal->ipi_send) {
                __atomic_store_n(&g_per_cpu[t.running_on_cpu].need_resched, 1u, __ATOMIC_RELEASE);
                g_hal->ipi_send(static_cast<hal::CpuId>(t.running_on_cpu));
            }
            return;
        }
        t.saved_sig_ctx = t.ctx;
        t.in_signal = true;
        Task* cur = current_task();
        const hal::AspaceId prev_as = cur ? cur->aspace : hal::kInvalidAspace;
        if (t.aspace != prev_as) g_hal->aspace_switch(t.aspace);
        g_hal->task_init_context(&t.ctx, handler, t.sig_stack_top, static_cast<hal::Word>(sig));
        if (t.aspace != prev_as) g_hal->aspace_switch(prev_as);
        if (t.state == TaskState::kBlocked) {
            t.sleep_until_tick = 0;
            t.blocked_pipe_idx = -1;
            t.blocked_wait_tid = -1;
            t.blocked_futex_va = 0;
            t.blocked_svc_idx = -1;
            if (t.blocked_needs_reply) {
                t.blocked_needs_reply = false;
                t.blocked_deadline_ticks = 0;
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
                t.blocked_deadline_ticks = 0;
                t.blocked_req_owner = 0;
            } else {
                t.blocked_deadline_ticks = 0;
                t.blocked_req_id = 0;
                t.blocked_req_owner = 0;
                t.blocked_xcore = false;
            }
            t.state = TaskState::kRunnable;
            kick_idle_cpu_for(task_idx);
        }
        return;
    }
    cleanup_task_services(static_cast<uint32_t>(task_idx), false);
    close_task_fds(t);
    t.sleep_until_tick = 0;
    t.alarm_tick = 0;
    t.blocked_pipe_idx = -1;
    t.blocked_wait_tid = -1;
    t.blocked_svc_idx = -1;
    t.blocked_needs_reply = false;
    t.blocked_deadline_ticks = 0;
    t.blocked_req_id = 0;
    t.blocked_req_owner = 0;
    t.blocked_xcore = false;
    t.batch_count = 0;
    t.batch_done = 0;
    t.batch_ready = false;
    t.exit_code = 128u + sig;
    t.state = TaskState::kExited;
    if (t.running_on_cpu >= 0 && t.running_on_cpu != static_cast<int32_t>(current_cpu()) &&
        g_hal && g_hal->ipi_send) {
        __atomic_store_n(&g_per_cpu[t.running_on_cpu].need_resched, 1u, __ATOMIC_RELEASE);
        g_hal->ipi_send(static_cast<hal::CpuId>(t.running_on_cpu));
    }
    wake_task_waiters(t.id);
    {
        KlogBuf log;
        log.puts("[kern] signal ");
        log.put_uint(sig);
        log.puts(" -> task #");
        log.put_uint(t.id);
        log.puts(" (");
        log.puts(t.name);
        log.puts(")\n");
        klog_emit_unlocked_kern(log);
    }
}

int32_t handle_signal(Task* caller, const abi::Sqe& sqe) {
    if ((caller->caps & (kCapConsole | kCapSuper | kCapSpawn)) == 0) {
        return abi::kErrPerm;
    }
    const uint32_t target_id = sqe.handle, sig = sqe.op_flags;
    if (target_id == 0 || target_id == caller->id || sig == 0 || sig > 31) {
        return abi::kErrInval;
    }
    for (size_t i = 0; i < g_task_count; ++i) {
        Task& t = g_tasks[i];
        if (t.state != TaskState::kUnused && t.id == target_id) {
            if (t.is_server && (caller->caps & kCapSuper) == 0) {
                return abi::kErrPerm;
            }
            if ((caller->caps & kCapSuper) == 0 &&
                !((caller->caps & kCapConsole) != 0 && (sig == abi::kSigInt || sig == abi::kSigHup)) &&
                t.parent_tid != caller->id && t.uid != caller->uid) {
                return abi::kErrPerm;
            }
            if (t.state == TaskState::kExited) return abi::kErrOk;
            deliver_signal(i, sig);
            return abi::kErrOk;
        }
    }
    return abi::kErrNoEnt;
}

int32_t handle_chdir(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (sqe.len == 0 || sqe.len >= 64) {
        return abi::kErrInval;
    }
    char raw[64];
    if (!g_hal->copy_from_user(raw, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) {
        return abi::kErrPerm;
    }
    raw[sqe.len] = '\0';
    char cand[64];
    size_t cand_len = 0;
    resolve_cwd_path(t, raw, sqe.len, cand, &cand_len);
    if (cand_len > 1 && cand[cand_len - 1] == '/') {
        --cand_len;
        cand[cand_len] = '\0';
    }

    auto commit_cwd = [&]() -> int32_t {
        for (size_t i = 0; i <= cand_len; ++i) t->cwd[i] = cand[i];
        t->cwd_len = cand_len;
        return abi::kErrOk;
    };

    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kChdir)) {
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
    // 3. Exact prefix service mountpoints (e.g. /fs, /ext2, /dev/pts, /net/tcp) or namespace binds.
    for (size_t i = 0; i < kMaxServices; ++i) {
        if (g_services[i].active && g_services[i].is_prefix &&
            str_eq(cand, cand_len, g_services[i].path)) {
            return commit_cwd();
        }
    }
    for (size_t i = 0; i < kMaxTaskBinds; ++i) {
        if (t->binds[i].active && str_eq(cand, cand_len, t->binds[i].alias)) {
            return commit_cwd();
        }
    }
    for (size_t i = 0; i < kMaxBinds; ++i) {
        if (g_binds[i].active && str_eq(cand, cand_len, g_binds[i].alias)) {
            return commit_cwd();
        }
    }
    // 4. Subdirectory inside a prefix-mounted server (e.g. /fs/sub, /ext2/bin): validate via kStat IPC.
    int32_t best_svc = -1;
    size_t best_len = 0;
    for (size_t i = 0; i < kMaxServices; ++i) {
        if (g_services[i].active && g_services[i].is_prefix &&
            g_services[i].path_len > best_len &&
            prefix_matches(cand, cand_len, g_services[i].path, g_services[i].path_len)) {
            best_svc = static_cast<int32_t>(i);
            best_len = g_services[i].path_len;
        }
    }
    if (best_svc >= 0) {
        ServiceEndpoint& svc = g_services[best_svc];
        if (svc.tail - svc.head >= kServiceQueueCap) {
            *should_resched = true;
            return abi::kErrAgain;
        }
        const char* sub = cand + best_len + 1;
        size_t sub_len = cand_len - best_len - 1;
        if (sub_len >= sizeof(abi::IpcMsg::data)) sub_len = sizeof(abi::IpcMsg::data) - 1;
        abi::IpcMsg& msg = svc.queue[svc.tail % kServiceQueueCap];
        msg = abi::IpcMsg{};
        msg.req_id = g_next_req_id++;
        msg.client_id = t->id;
        msg.client_uid = t->uid;
        msg.client_gid = t->gid;
        msg.op = static_cast<uint32_t>(abi::OpCode::kStat);
        msg.len = static_cast<uint32_t>(sub_len);
        msg.shm_id = 0;
        msg.shm_offset = 0;
        msg.file_offset = 0;
        msg.fid = 0;
        for (size_t i = 0; i < sub_len; ++i) msg.data[i] = sub[i];
        msg.data[sub_len] = '\0';
        ++svc.tail;
        wake_service_waiters(static_cast<uint32_t>(best_svc));
        t->state = TaskState::kBlocked;
        t->blocked_svc_idx = -1;
        t->blocked_req_id = msg.req_id;
        t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
        t->blocked_needs_reply = true;
        t->blocked_deadline_ticks = g_timer_ticks + kIpcReplyTimeoutTicks;
        note_timer_deadline(t->blocked_deadline_ticks);
        t->pending_ipc_done = false;
        t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kChdir);
        *should_resched = true;
        return abi::kErrAgain;
    }
    return abi::kErrNoEnt;
}

int32_t handle_sleep(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->sleep_until_tick == 0) {
        uint32_t delta_ticks = (sqe.op_flags + 9u) / 10u;
        if (delta_ticks == 0) delta_ticks = 1;
        t->sleep_until_tick = g_timer_ticks + static_cast<uint64_t>(delta_ticks);
        t->sleep_op = sqe.opcode;
        note_timer_deadline(t->sleep_until_tick);
    }
    if (g_timer_ticks >= t->sleep_until_tick) {
        t->sleep_until_tick = 0;
        return abi::kErrOk;
    }
    t->state = TaskState::kBlocked;
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t handle_wait(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const uint32_t target_id = sqe.handle;
    auto can_wait = [&](const Task& c) -> bool {
        return ((t->caps & kCapSuper) != 0) || (c.parent_tid == t->id) || (c.uid == t->uid);
    };
    if (target_id == 0) {
        // kWaitAny: reap any exited child/authorized task and return ((tid << 16) | (exit_code & 0xFFFF)).
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].state == TaskState::kExited && g_tasks[i].running_on_cpu == -1 &&
                g_tasks[i].id != t->id && can_wait(g_tasks[i])) {
                const uint32_t tid = g_tasks[i].id, code = g_tasks[i].exit_code;
                t->child_cpu_ticks += g_tasks[i].cpu_ticks + g_tasks[i].child_cpu_ticks;
                reap_task(g_tasks[i]);
                return static_cast<int32_t>((tid << 16) | (code & 0xFFFFu));
            }
        }
        t->state = TaskState::kBlocked;
        t->blocked_wait_tid = 0;
        *should_resched = true;
        return abi::kErrAgain;
    }
    if (target_id == t->id) {
        return abi::kErrInval;
    }
    Task* child = find_task_by_id(target_id);
    if (!child) {
        return abi::kErrInval;
    }
    if (!can_wait(*child)) {
        return abi::kErrPerm;
    }
    if (child->state == TaskState::kExited) {
        if (child->running_on_cpu != -1) {
            if (g_hal && g_hal->ipi_send) {
                __atomic_store_n(&g_per_cpu[child->running_on_cpu].need_resched, 1u, __ATOMIC_RELEASE);
                g_hal->ipi_send(static_cast<hal::CpuId>(child->running_on_cpu));
            }
            *should_resched = true;
            return abi::kErrAgain;
        }
        const int32_t code = static_cast<int32_t>(child->exit_code);
        const uint32_t ticks = child->cpu_ticks + child->child_cpu_ticks;
        if ((sqe.op_flags & abi::kWaitCpuTicks) &&
            !g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ticks, sizeof(ticks))) {
            return abi::kErrPerm;
        }
        t->child_cpu_ticks += ticks;
        reap_task(*child);
        return code;
    }
    if ((sqe.op_flags & abi::kWaitNoHang) != 0u) {
        return abi::kErrAgain; // Non-blocking WNOHANG poll
    }
    t->state = TaskState::kBlocked;
    t->blocked_wait_tid = static_cast<int32_t>(target_id);
    *should_resched = true;
    return abi::kErrAgain;
}

Vma* alloc_vma_slot(Task* t) {
    for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
        if (t->vmas[i].kind == VmaKind::kFree) return &t->vmas[i];
    }
    return nullptr;
}

bool vma_range_overlaps(const Task* t, hal::VirtAddr start, hal::VirtAddr end) {
    const uint32_t page_sz = g_boot->page_size;
    for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
        if (t->vmas[i].kind == VmaKind::kFree) continue;
        const hal::VirtAddr vend = t->vmas[i].end + (t->vmas[i].has_guard ? page_sz : 0u);
        if (start < vend && end > t->vmas[i].start) return true;
    }
    return false;
}

bool find_free_va_range(const Task* t, hal::VirtAddr start_va, size_t reserve_bytes,
                        hal::VirtAddr guard_limit, hal::VirtAddr* out_va) {
    const uint32_t page_sz = g_boot->page_size;
    const size_t reserve_pages = reserve_bytes >> static_cast<uint32_t>(__builtin_ctz(page_sz));
    if (reserve_pages == 0) return false;
    hal::VirtAddr va = start_va;
    for (size_t skip = 0; skip < 4096u; ++skip) {
        if (va + reserve_bytes < va || va + reserve_bytes > guard_limit) {
            return false;
        }
        bool jumped = false;
        for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
            if (t->vmas[i].kind == VmaKind::kFree) continue;
            const hal::VirtAddr vend = t->vmas[i].end + (t->vmas[i].has_guard ? page_sz : 0u);
            if (va < vend && va + reserve_bytes > t->vmas[i].start) {
                if (vend <= va) return false;
                va = vend;
                jumped = true;
                break;
            }
        }
        if (jumped) continue;
        for (size_t i = 0; i < kMaxShmObjects; ++i) {
            if ((t->shm_mask & (1ULL << i)) == 0 || t->shm_vas[i] == 0) continue;
            const hal::VirtAddr sstart = t->shm_vas[i];
            const hal::VirtAddr send = sstart + static_cast<hal::VirtAddr>(t->shm_map_pages[i]) * page_sz;
            if (va < send && va + reserve_bytes > sstart) {
                if (send <= va) return false;
                va = send;
                jumped = true;
                break;
            }
        }
        if (jumped) continue;
        if (!task_va_range_busy(t, va, reserve_pages)) {
            *out_va = va;
            return true;
        }
        hal::VirtAddr next_va = va + page_sz;
        if (g_hal->aspace_query_page != nullptr) {
            for (size_t p = reserve_pages; p > 0; --p) {
                const hal::VirtAddr pva = va + static_cast<hal::VirtAddr>(p - 1u) * page_sz;
                hal::PhysAddr dummy_pa = 0;
                if (g_hal->aspace_query_page(t->aspace, pva, &dummy_pa, nullptr)) {
                    next_va = pva + page_sz;
                    break;
                }
            }
        }
        if (next_va <= va) return false;
        va = next_va;
    }
    return false;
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
    uint8_t file_svc_fd = 0xFFu;
    size_t file_off = 0;
    if (is_file) {
        if (sqe.handle >= kMaxFds) {
            return abi::kErrBadFd;
        }
        if (t->fds[sqe.handle].kind == FdKind::kBootElf) {
            const uint32_t mi = t->fds[sqe.handle].service_idx;
            if (mi >= g_boot->module_count) return abi::kErrBadFd;
            file_mod = &g_boot->modules[mi];
            file_mod_idx = mi;
            file_off = static_cast<size_t>(sqe.aux[1]);
        } else if (use_vma && t->fds[sqe.handle].kind == FdKind::kService) {
            file_svc_fd = static_cast<uint8_t>(sqe.handle);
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
    const size_t reserve_pages = num_pages + (is_guard ? 1u : 0u);
    const size_t map_bytes = static_cast<size_t>(map_bytes64);
    const size_t reserve_bytes = static_cast<size_t>(reserve_bytes64);
    // Reserve top 16 pages for stack growth + 1 unmapped guard page below it.
    const hal::VirtAddr guard_limit = g_boot->user_vbase + g_boot->user_vsize - 17u * page_sz;
    hal::VirtAddr base_va = static_cast<hal::VirtAddr>(sqe.addr);
    if (base_va == 0) {
        hal::VirtAddr& cursor = use_vma ? t->mmap_next : t->heap_next;
        if (cursor == 0) cursor = default_mmap_base();
        if (!find_free_va_range(t, cursor, reserve_bytes, guard_limit, &base_va)) {
            return abi::kErrNoMem;
        }
        if (base_va + reserve_bytes < base_va || base_va + reserve_bytes > guard_limit) {
            return abi::kErrNoMem;
        }
        if ((use_vma && vma_range_overlaps(t, base_va, base_va + reserve_bytes)) ||
            task_va_range_busy(t, base_va, reserve_pages)) {
            return abi::kErrNoMem;
        }
        cursor = base_va + reserve_bytes;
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
        Vma* v = alloc_vma_slot(t);
        if (!v) return abi::kErrNoMem;
        uint8_t vflags = static_cast<uint8_t>(map_flags);
        if (is_shared) vflags |= kPageFlagShared;
        if (is_lazy)   vflags |= kPageFlagLazy;
        if (!is_lazy) {
            for (size_t i = 0; i < num_pages; ++i) {
                const hal::PhysAddr pa = g_pmm.alloc_page();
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
                if (!g_hal->aspace_map_page(t->aspace, base_va + i * page_sz, pa, map_flags)) {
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
        v->kind      = is_file ? VmaKind::kFile : VmaKind::kAnon;
        v->flags     = vflags;
        v->has_guard = is_guard ? 1u : 0u;
        v->svc_fd    = file_svc_fd;
        v->file_off  = static_cast<uint32_t>(file_off);
        v->mod_idx   = file_mod_idx;
        v->start     = base_va;
        v->end       = base_va + map_bytes;
    } else {
        if (task_va_range_busy(t, base_va, reserve_pages)) {
            return abi::kErrExists;
        }
        if (!t->owned.reserve(g_pmm, t->owned.size() + num_pages)) {
            return abi::kErrNoMem;
        }
        const size_t base_owned = t->owned.size();
        auto rollback_owned = [&](size_t count) {
            for (size_t j = 0; j < count; ++j) {
                const size_t idx = base_owned + j;
                if (t->owned[idx].pa != 0) {
                    g_hal->aspace_map_page(t->aspace, t->owned[idx].va, 0, 0);
                    g_pmm.free_page(t->owned[idx].pa);
                }
            }
            t->owned.truncate(base_owned);
        };
        for (size_t i = 0; i < num_pages; ++i) {
            if (is_lazy) {
                t->owned.push(g_pmm, 0, base_va + i * page_sz, static_cast<uint8_t>(map_flags | kPageFlagLazy));
                continue;
            }
            const hal::PhysAddr pa = g_pmm.alloc_page();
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
            if (!g_hal->aspace_map_page(t->aspace, base_va + i * page_sz, pa, map_flags)) {
                g_pmm.free_page(pa);
                rollback_owned(i);
                return abi::kErrInval;
            }
            t->owned.push(g_pmm, pa, base_va + i * page_sz,
                          static_cast<uint8_t>(map_flags | (is_shared ? kPageFlagShared : 0u)));
        }
    }
    if (sqe.aux[0] != 0) {
        const uint64_t va64 = static_cast<uint64_t>(base_va);
        if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &va64, sizeof(va64))) {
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
    invalidate_aspace_pinned_rings(t->aspace, start_va, end_va);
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
    if (g_hal->aspace_query_page != nullptr) {
        for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
            Vma& v = t->vmas[i];
            if (v.kind == VmaKind::kFree || v.end <= start_va || v.start >= end_va) continue;
            const hal::VirtAddr lo = (start_va > v.start) ? start_va : v.start;
            const hal::VirtAddr hi = (end_va < v.end) ? end_va : v.end;
            const bool needs_split = (lo > v.start && hi < v.end);
            Vma* right = needs_split ? alloc_vma_slot(t) : nullptr;
            if (needs_split && !right) {
                flush_deferred();
                if (freed > 0 && !shot_down) tlb_shootdown_broadcast(t->aspace);
                return abi::kErrNoMem;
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
                v.kind = VmaKind::kFree;
                v.start = 0;
                v.end = 0;
            } else if (lo == v.start) {
                if (v.kind == VmaKind::kFile) v.file_off += static_cast<uint32_t>(hi - v.start);
                v.start = hi;
            } else if (hi == v.end) {
                v.end = lo;
                v.has_guard = 0;
            } else {
                // Split VMA around hole [lo, hi)
                *right = v;
                right->start = hi;
                if (right->kind == VmaKind::kFile) right->file_off += static_cast<uint32_t>(hi - v.start);
                v.end = lo;
                v.has_guard = 0;
            }
        }
    }
    for (size_t i = 0; i < t->owned.size(); ++i) {
        const bool is_lazy = (t->owned[i].pa == 0 && (t->owned[i].flags & kPageFlagLazy) != 0);
        if ((t->owned[i].pa != 0 || is_lazy) && t->owned[i].va >= start_va && t->owned[i].va < end_va) {
            if (t->owned[i].pa != 0) {
                g_hal->aspace_map_page(t->aspace, t->owned[i].va, 0, 0);
                if (defer_n == 64) flush_deferred();
                defer_free[defer_n++] = t->owned[i].pa;
            }
            t->owned[i].pa = 0;
            t->owned[i].va = 0;
            t->owned[i].flags = 0;
            ++freed;
        }
    }
    if (freed > 0 && g_hal->aspace_query_page == nullptr) {
        // Reuse the slots and address range of a released temporary buffer.
        while (!t->owned.empty() && t->owned[t->owned.size() - 1].va == 0) {
            t->owned.pop();
        }
        if (end_va == t->heap_next && freed == aligned_len / page_sz) {
            t->heap_next = start_va;
        }
    }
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
    if (map_flags == 0) {
        return abi::kErrInval;
    }
    const size_t aligned_len = (static_cast<size_t>(sqe.len) + page_sz - 1u) & ~(static_cast<size_t>(page_sz) - 1u);
    const hal::VirtAddr start_va = static_cast<hal::VirtAddr>(sqe.addr);
    if (aligned_len == 0 || start_va + aligned_len < start_va) {
        return abi::kErrInval;
    }
    const hal::VirtAddr end_va = start_va + aligned_len;
    invalidate_aspace_pinned_rings(t->aspace, start_va, end_va);
    size_t updated = 0;
    if (g_hal->aspace_query_page != nullptr) {
        for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
            Vma& v = t->vmas[i];
            if (v.kind == VmaKind::kFree || v.end <= start_va || v.start >= end_va) continue;
            const hal::VirtAddr lo = (start_va > v.start) ? start_va : v.start;
            const hal::VirtAddr hi = (end_va < v.end) ? end_va : v.end;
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
                    if (!g_hal->aspace_map_page(t->aspace, va, pa, pflags)) return abi::kErrInval;
                }
                ++updated;
            }
            if (lo == v.start && hi == v.end) {
                uint8_t nf = static_cast<uint8_t>(map_flags);
                if (is_shared) nf |= kPageFlagShared;
                if (v.flags & kPageFlagLazy) nf |= kPageFlagLazy;
                if (any_pg_cow && (map_flags & hal::kMapWrite) != 0) nf |= kPageFlagCow;
                v.flags = nf;
            }
        }
    }
    for (size_t i = 0; i < t->owned.size(); ++i) {
        if (t->owned[i].pa != 0 && t->owned[i].va >= start_va && t->owned[i].va < end_va) {
            const uint8_t cur_flags = t->owned[i].flags;
            const bool is_shared = (cur_flags & kPageFlagShared) != 0;
            const bool is_cow = !is_shared && (((cur_flags & kPageFlagCow) != 0) ||
                                               (g_pmm.ref_count(t->owned[i].pa) > 1));
            const uint32_t hw_flags = is_cow ? (map_flags & ~hal::kMapWrite) : map_flags;
            if (!g_hal->aspace_map_page(t->aspace, t->owned[i].va, t->owned[i].pa, hw_flags)) {
                return abi::kErrInval;
            }
            uint8_t new_flags = static_cast<uint8_t>(map_flags);
            if (is_shared) new_flags |= kPageFlagShared;
            if (is_cow && (map_flags & hal::kMapWrite) != 0) new_flags |= kPageFlagCow;
            t->owned[i].flags = new_flags;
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
    Vma* v = nullptr;
    for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
        if (t->vmas[i].kind != VmaKind::kFree && t->vmas[i].start == old_va &&
            static_cast<size_t>(t->vmas[i].end - t->vmas[i].start) == old_bytes) {
            v = &t->vmas[i];
            break;
        }
    }
    if (!v) return abi::kErrInval;

    // In-place shrink: free tail pages directly without moving the VMA
    if (new_bytes <= old_bytes) {
        if (new_bytes < old_bytes) {
            invalidate_aspace_pinned_rings(t->aspace, old_va + new_bytes, old_va + old_bytes);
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
            if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[1]), &va64, sizeof(va64))) return abi::kErrPerm;
        }
        return abi::kErrOk;
    }

    // Grow by relocating zero-copy to a fresh VA range (preserving all resident physical frames!)
    const hal::VirtAddr guard_limit = g_boot->user_vbase + g_boot->user_vsize - 17u * page_sz;
    const size_t reserve_bytes = new_bytes + (v->has_guard ? page_sz : 0u);
    if (reserve_bytes < new_bytes) return abi::kErrInval;
    const size_t reserve_pages = reserve_bytes >> static_cast<uint32_t>(__builtin_ctz(page_sz));
    if (t->mmap_next == 0) t->mmap_next = default_mmap_base();
    hal::VirtAddr new_va = t->mmap_next;
    if (!find_free_va_range(t, new_va, reserve_bytes, guard_limit, &new_va) ||
        new_va + reserve_bytes < new_va || new_va + reserve_bytes > guard_limit ||
        vma_range_overlaps(t, new_va, new_va + reserve_bytes) ||
        task_va_range_busy(t, new_va, reserve_pages)) {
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
    invalidate_aspace_pinned_rings(t->aspace, old_va, old_va + old_bytes);
    for (size_t off = 0; off < old_bytes; off += page_sz) {
        g_hal->aspace_map_page(t->aspace, old_va + off, 0, 0);
    }
    t->mmap_next = new_va + reserve_bytes;
    v->start = new_va;
    v->end   = new_va + new_bytes;
    v->flags |= kPageFlagLazy; // Grown tail pages fault in on demand
    tlb_shootdown_broadcast(t->aspace);
    if (sqe.aux[1] != 0) {
        const uint64_t va64 = static_cast<uint64_t>(new_va);
        if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[1]), &va64, sizeof(va64))) return abi::kErrPerm;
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

    if (sqe.op_flags == abi::kAdvDontNeed) {
        invalidate_aspace_pinned_rings(t->aspace, start_va, end_va);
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
        for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
            Vma& v = t->vmas[i];
            if (v.kind != VmaKind::kAnon || (v.flags & kPageFlagShared) != 0) continue;
            if (v.end <= start_va || v.start >= end_va) continue;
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
        for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
            Vma& v = t->vmas[i];
            if (v.kind == VmaKind::kFree || v.end <= start_va || v.start >= end_va) continue;
            const hal::VirtAddr lo = (start_va > v.start) ? start_va : v.start;
            const hal::VirtAddr hi = (end_va < v.end) ? end_va : v.end;
            const uint32_t mflags = static_cast<uint32_t>(v.flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec));
            for (hal::VirtAddr va = lo; va < hi; va += page_sz) {
                if (!g_hal->aspace_query_page(t->aspace, va, nullptr, nullptr)) {
                    const hal::PhysAddr pa = g_pmm.alloc_page();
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
                    if (!g_hal->aspace_map_page(t->aspace, va, pa, mflags)) {
                        g_pmm.free_page(pa);
                        return abi::kErrNoMem;
                    }
                }
            }
        }
        return abi::kErrOk;
    }
    if (sqe.op_flags == abi::kAdvSync) {
        for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
            Vma& v = t->vmas[i];
            if (v.kind != VmaKind::kFile || v.end <= start_va || v.start >= end_va) continue;
            if (v.svc_fd != 0xFFu && (v.flags & kPageFlagShared) != 0) {
                const hal::VirtAddr eff_start = (start_va > v.start) ? start_va : v.start;
                const uint32_t rel_off = v.file_off + static_cast<uint32_t>(eff_start - v.start);
                if (sqe.aux[0] != 0) {
                    const uint64_t meta = (static_cast<uint64_t>(v.svc_fd) << 32) | static_cast<uint64_t>(rel_off);
                    if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &meta, sizeof(meta))) {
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
    size_t slot = kMaxTasks;
    for (size_t i = 0; i < g_task_count; ++i) {
        if (g_tasks[i].state == TaskState::kUnused) { slot = i; break; }
    }
    if (slot == kMaxTasks) {
        if (g_task_count >= kMaxTasks) return abi::kErrNoMem;
        slot = g_task_count++;
    }

    Task& t = g_tasks[slot];
    t.aspace = parent->aspace;
    t.id = g_next_task_id++;
    t.caps = parent->caps;
    t.uid = parent->uid;
    t.gid = parent->gid;
    t.exit_code = 0;
    __atomic_store_n(&t.stopped, false, __ATOMIC_RELEASE);
    t.blocked_svc_idx = -1;
    t.blocked_req_id = 0;
    t.blocked_wait_tid = -1;
    t.blocked_irq = -1;
    t.blocked_pipe_idx = -1;
    t.blocked_pipe_dir = 0;
    t.blocked_needs_reply = false;
    t.blocked_deadline_ticks = 0;
    t.blocked_xcore = false;
    t.pending_ipc_done = false;
    t.pending_ipc_status = 0;
    t.pending_ipc_svc = 0;
    t.owned.clear(g_pmm);
    t.pinned_ring_va = 0;
    t.pinned_ring_ptr = nullptr;
    t.args[0] = '\0';
    t.args_len = 0;
    t.reserve_stdio = parent->reserve_stdio;
    for (size_t i = 0; i <= parent->env_len; ++i) t.env[i] = parent->env[i];
    t.env_len = parent->env_len;
    for (size_t i = 0; i <= parent->cwd_len; ++i) t.cwd[i] = parent->cwd[i];
    t.cwd_len = parent->cwd_len;
    for (size_t i = 0; i < sizeof(t.name); ++i) t.name[i] = parent->name[i];
    t.shm_mask = 0;
    t.shm_owned_mask = 0;
    for (size_t i = 0; i < kMaxShmObjects; ++i) { t.shm_vas[i] = 0; t.shm_map_pages[i] = 0; }
    t.blocked_req_owner = 0;
    t.cpu_ticks = 0;
    t.child_cpu_ticks = 0;
    t.syscalls = 0;
    t.switches = 0;
    t.nice = parent ? parent->nice : 0;
    t.time_slice = slice_for_nice(t.nice);
    t.cpu_affinity = parent ? parent->cpu_affinity : static_cast<uint8_t>(g_online_cpu_mask);
    t.running_on_cpu = -1;
    t.last_cpu = current_cpu();
    t.sleep_until_tick = 0;
    t.alarm_tick = 0;
    t.blocked_futex_va = 0;
    t.heap_next = parent->heap_next;
    t.sleep_until_tick = 0;
    t.alarm_tick = 0;
    for (size_t s = 0; s < 32; ++s) t.sig_handlers[s] = 0;
    t.sig_stack_top = 0;
    t.pending_sig_mask = 0;
    t.in_signal = false;
    t.is_server = parent->is_server;
    t.is_thread = true;
    t.state = TaskState::kRunnable;

    for (size_t i = 0; i < kMaxFds; ++i) {
        t.fds[i].kind = FdKind::kNone;
        t.fds[i].service_idx = 0;
        t.fds[i].flags = 0;
        t.fds[i].server_fid = 0;
    }
    for (size_t i = 0; i < kMaxTaskBinds; ++i) {
        t.binds[i] = parent->binds[i];
    }
    copy_task_ns(t, parent);

    g_hal->task_init_context(&t.ctx, entry, stack_top, arg0);
    if (t.caps & (abi::kCapConsole | abi::kCapBlk | abi::kCapNet)) {
        g_hal->task_grant_io(&t.ctx);
    }
    kick_idle_cpu_for(slot);
    return static_cast<int32_t>(t.id);
}

int32_t handle_futex_wait(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const hal::VirtAddr va = static_cast<hal::VirtAddr>(sqe.addr);
    if ((va & 3u) != 0 || va < g_boot->user_vbase || va + 4 > g_boot->user_vbase + g_boot->user_vsize) {
        return abi::kErrInval;
    }
    uint32_t cur = 0;
    if (!g_hal->copy_from_user(&cur, va, sizeof(cur))) {
        return abi::kErrPerm;
    }
    if (cur != sqe.op_flags) {
        return abi::kErrOk;
    }
    t->state = TaskState::kBlocked;
    t->blocked_futex_va = va;
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t handle_futex_wake(Task* t, const abi::Sqe& sqe) {
    const hal::VirtAddr va = static_cast<hal::VirtAddr>(sqe.addr);
    if ((va & 3u) != 0 || va < g_boot->user_vbase || va + 4 > g_boot->user_vbase + g_boot->user_vsize) {
        return abi::kErrInval;
    }
    const uint32_t max_wake = sqe.op_flags;
    int32_t woken = 0;
    for (size_t i = 0; i < g_task_count; ++i) {
        if (g_tasks[i].state == TaskState::kBlocked &&
            g_tasks[i].aspace == t->aspace &&
            g_tasks[i].blocked_futex_va == va) {
            g_tasks[i].blocked_futex_va = 0;
            g_tasks[i].state = TaskState::kRunnable;
            kick_idle_cpu_for(i);
            ++woken;
            if (max_wake != 0 && static_cast<uint32_t>(woken) >= max_wake) {
                break;
            }
        }
    }
    return woken;
}

alignas(16) static uint8_t g_fork_page_buf[kern::Pmm::kPageSize];

int32_t handle_fork(Task* parent, hal::VirtAddr ring_user_addr, Task** forked_child_out) {
    *forked_child_out = nullptr;
    if (parent->is_thread) return abi::kErrInval;

    size_t slot = kMaxTasks;
    for (size_t i = 0; i < g_task_count; ++i) {
        if (g_tasks[i].state == TaskState::kUnused) { slot = i; break; }
    }
    if (slot == kMaxTasks) {
        if (g_task_count >= kMaxTasks) return abi::kErrNoMem;
        slot = g_task_count++;
    }

    const hal::AspaceId aspace = g_hal->aspace_create();
    if (aspace != hal::kInvalidAspace) dev_maps_forget(aspace);
    if (aspace == hal::kInvalidAspace) return abi::kErrNoMem;

    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr page_mask = static_cast<hal::VirtAddr>(page_sz - 1);
    const hal::VirtAddr ring_pg0 = ring_user_addr & ~page_mask;
    const hal::VirtAddr ring_pg1 = (ring_user_addr + sizeof(abi::IoRing) - 1) & ~page_mask;
    Task& child = g_tasks[slot];
    parent->pinned_ring_ptr = nullptr;
    parent->pinned_ring_va = 0;
    child.pinned_ring_ptr = nullptr;
    child.pinned_ring_va = 0;
    child.aspace = aspace;
    child.id = g_next_task_id++;
    child.parent_tid = parent->id;
    child.caps = parent->caps & ~kCapSuper;
    child.uid = parent->uid;
    child.gid = parent->gid;
    for (size_t i = 0; i < kMaxFds; ++i) child.fds[i] = FdEntry{FdKind::kNone, 0, 0, 0};
    child.exit_code = 0;
    child.stopped = false;
    child.blocked_svc_idx = -1;
    child.blocked_req_id = 0;
    child.blocked_wait_tid = -1;
    child.blocked_irq = -1;
    child.blocked_pipe_idx = -1;
    child.blocked_pipe_dir = 0;
    child.blocked_needs_reply = false;
    child.blocked_deadline_ticks = 0;
    child.blocked_xcore = false;
    child.pending_ipc_done = false;
    child.pending_ipc_status = 0;
    child.pending_ipc_svc = 0;
    child.owned.clear(g_pmm);
    child.shm_mask = 0;
    child.shm_owned_mask = 0;
    for (size_t i = 0; i < kMaxShmObjects; ++i) { child.shm_vas[i] = 0; child.shm_map_pages[i] = 0; }
    child.blocked_req_owner = 0;
    for (size_t i = 0; i < kMaxShmObjects; ++i) {
        if (((parent->shm_mask | parent->shm_owned_mask) & (1ULL << i)) != 0) {
            shm_grant(static_cast<uint32_t>(slot), static_cast<uint32_t>(i + 1));
        }
    }
    child.cpu_ticks = 0;
    child.child_cpu_ticks = 0;
    child.switches = 0;
    child.nice = parent->nice;
    child.time_slice = slice_for_nice(child.nice);
    child.cpu_affinity = parent->cpu_affinity;
    child.running_on_cpu = -1;
    child.last_cpu = current_cpu();
    child.sleep_until_tick = 0;
    child.alarm_tick = 0;
    for (size_t s = 0; s < 32; ++s) child.sig_handlers[s] = parent->sig_handlers[s];
    child.sig_stack_top = parent->sig_stack_top;
    child.pending_sig_mask = 0;
    child.in_signal = false;
    child.blocked_futex_va = 0;
    child.heap_next = parent->heap_next;
    child.mmap_next = parent->mmap_next;
    for (size_t i = 0; i < kMaxVmasPerTask; ++i) child.vmas[i].kind = VmaKind::kFree;
    child.is_server = false;
    child.is_thread = false;
    child.state = TaskState::kUnused;

    if (!child.owned.reserve(g_pmm, parent->owned.size())) {
        reap_task(child);
        return abi::kErrNoMem;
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
            const hal::PhysAddr cpa = g_pmm.alloc_page();
            if (cpa == 0) {
                reap_task(child);
                return abi::kErrNoMem;
            }
            if (!g_hal->copy_from_user(g_fork_page_buf, va, page_sz)) {
                g_pmm.free_page(cpa);
                reap_task(child);
                return abi::kErrPerm;
            }
            g_hal->phys_write(cpa, g_fork_page_buf, page_sz);
            if (!g_hal->aspace_map_page(aspace, va, cpa, mflags)) {
                g_pmm.free_page(cpa);
                reap_task(child);
                return abi::kErrNoMem;
            }
            // If parent's ring page was CoW from an earlier fork, break CoW for parent now.
            if ((parent->owned[i].flags & kPageFlagCow) != 0) {
                if (g_pmm.ref_count(pa) <= 1) {
                    g_hal->aspace_map_page(parent->aspace, va, pa, mflags);
                    parent->owned[i].flags = static_cast<uint8_t>(mflags);
                } else {
                    const hal::PhysAddr ppa = g_pmm.alloc_page();
                    if (ppa == 0) {
                        g_pmm.free_page(cpa);
                        reap_task(child);
                        return abi::kErrNoMem;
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
                return abi::kErrNoMem;
            }
            if (!g_hal->aspace_map_page(aspace, va, pa, mflags)) {
                g_pmm.free_page(pa);
                reap_task(child);
                return abi::kErrNoMem;
            }
            child.owned.push(g_pmm, pa, va, static_cast<uint8_t>(mflags | (is_shared ? kPageFlagShared : 0u)));
        } else {
            // Writable page: mark RO + CoW in both parent and child; copy lazily on write fault.
            const uint32_t ro_flags = mflags & ~hal::kMapWrite;
            if (!g_pmm.retain_page(pa)) {
                reap_task(child);
                return abi::kErrNoMem;
            }
            if (!g_hal->aspace_map_page(aspace, va, pa, ro_flags)) {
                g_pmm.free_page(pa);
                reap_task(child);
                return abi::kErrNoMem;
            }
            g_hal->aspace_map_page(parent->aspace, va, pa, ro_flags);
            parent->owned[i].flags = static_cast<uint8_t>(mflags | kPageFlagCow);
            child.owned.push(g_pmm, pa, va, static_cast<uint8_t>(mflags | kPageFlagCow));
        }
    }

    // Clone VMA table (zero-copy MAP_SHARED / RO, CoW for writable private resident pages).
    if (g_hal->aspace_query_page != nullptr) {
        for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
            Vma& pv = parent->vmas[i];
            if (pv.kind == VmaKind::kFree) continue;
            child.vmas[i] = pv;
            const bool is_shared = (pv.flags & kPageFlagShared) != 0;
            const uint32_t mflags = static_cast<uint32_t>(pv.flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec));
            const bool make_cow = !is_shared && ((mflags & hal::kMapWrite) != 0);
            if (make_cow) {
                pv.flags |= kPageFlagCow;
                child.vmas[i].flags |= kPageFlagCow;
            }
            const uint32_t hw_flags = make_cow ? (mflags & ~hal::kMapWrite) : mflags;
            for (hal::VirtAddr va = pv.start; va < pv.end; va += page_sz) {
                hal::PhysAddr pa = 0;
                if (g_hal->aspace_query_page(parent->aspace, va, &pa, nullptr) && pa != 0) {
                    if (!g_pmm.retain_page(pa)) {
                        reap_task(child);
                        return abi::kErrNoMem;
                    }
                    if (!g_hal->aspace_map_page(aspace, va, pa, hw_flags)) {
                        g_pmm.free_page(pa);
                        reap_task(child);
                        return abi::kErrNoMem;
                    }
                    if (make_cow) {
                        g_hal->aspace_map_page(parent->aspace, va, pa, hw_flags);
                    }
                }
            }
        }
    }
    tlb_shootdown_broadcast(parent->aspace);

    child.ctx = parent->ctx;
    for (size_t i = 0; i < sizeof(child.name); ++i) child.name[i] = parent->name[i];
    for (size_t i = 0; i <= parent->args_len; ++i) child.args[i] = parent->args[i];
    child.args_len = parent->args_len;
    child.reserve_stdio = parent->reserve_stdio;
    for (size_t i = 0; i <= parent->env_len; ++i) child.env[i] = parent->env[i];
    child.env_len = parent->env_len;
    for (size_t i = 0; i <= parent->cwd_len; ++i) child.cwd[i] = parent->cwd[i];
    child.cwd_len = parent->cwd_len;
    for (size_t i = 0; i < kMaxTaskBinds; ++i) child.binds[i] = parent->binds[i];
    copy_task_ns(child, parent);
    for (size_t i = 0; i < kMaxFds; ++i) {
        child.fds[i] = parent->fds[i];
        if (child.fds[i].kind == FdKind::kPipeRead && child.fds[i].service_idx < kMaxPipes &&
            g_pipes[child.fds[i].service_idx].active) {
            ++g_pipes[child.fds[i].service_idx].read_open;
        } else if (child.fds[i].kind == FdKind::kPipeWrite && child.fds[i].service_idx < kMaxPipes &&
                   g_pipes[child.fds[i].service_idx].active) {
            ++g_pipes[child.fds[i].service_idx].write_open;
        } else if (child.fds[i].kind == FdKind::kSocket) {
            if (child.fds[i].service_idx < kMaxPipes && g_pipes[child.fds[i].service_idx].active) {
                ++g_pipes[child.fds[i].service_idx].read_open;
            }
            if (child.fds[i].server_fid < kMaxPipes && g_pipes[child.fds[i].server_fid].active) {
                ++g_pipes[child.fds[i].server_fid].write_open;
            }
        }
    }
    child.state = TaskState::kRunnable;
    *forked_child_out = &child;
    kick_idle_cpu_for(slot);
    return static_cast<int32_t>(child.id);
}

int32_t handle_exec(Task* t, const abi::Sqe& sqe, hal::Word* entry_arg_out) {
    if (t->is_thread) return abi::kErrInval;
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
        if (!g_hal->copy_from_user(name, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) return abi::kErrPerm;
        name[sqe.len] = '\0';
        const hal::BootModule* mod = find_module(*g_boot, name);
        if (!mod) return abi::kErrNoEnt;
        elf_data = mod->data;
        elf_size = mod->size;
    }
    char args_buf[128]{};
    size_t args_len = 0;
    if (sqe.aux[0] != 0 && sqe.aux[1] > 0) {
        args_len = static_cast<size_t>(sqe.aux[1]);
        if (args_len >= sizeof(args_buf)) args_len = sizeof(args_buf) - 1;
        if (!g_hal->copy_from_user(args_buf, static_cast<hal::VirtAddr>(sqe.aux[0]), args_len)) return abi::kErrPerm;
        args_buf[args_len] = '\0';
    }

    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr pie_bias = g_boot->user_vbase + 0x40000 + (((t->id + 1u) & 7u) * 0x10000);
    const hal::VirtAddr stack_va = g_boot->user_vbase + g_boot->user_vsize - page_sz;
    kern_lock_release();
    const hal::AspaceId new_aspace = g_hal->aspace_create();
    if (new_aspace != hal::kInvalidAspace) dev_maps_forget(new_aspace);
    if (new_aspace == hal::kInvalidAspace) {
        kern_lock_acquire();
        return abi::kErrNoMem;
    }
    kern::ElfLoadResult elf = kern::load_elf(*g_hal, g_pmm, new_aspace, elf_data, elf_size, pie_bias,
                                             g_boot->user_vbase, g_boot->user_vsize);
    if (!elf.ok) {
        g_hal->aspace_destroy(new_aspace);
        kern_lock_acquire();
        return abi::kErrInval;
    }
    const hal::PhysAddr stack_pa = g_pmm.alloc_page();
    if (stack_pa == 0) {
        g_hal->aspace_destroy(new_aspace);
        elf.pages.free_all_and_clear(g_pmm);
        kern_lock_acquire();
        return abi::kErrNoMem;
    }
    g_hal->phys_zero(stack_pa, page_sz);
    if (!g_hal->aspace_map_page(new_aspace, stack_va, stack_pa, hal::kMapRead | hal::kMapWrite) ||
        !elf.pages.push(g_pmm, stack_pa, stack_va, static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite))) {
        g_pmm.free_page(stack_pa);
        g_hal->aspace_destroy(new_aspace);
        elf.pages.free_all_and_clear(g_pmm);
        kern_lock_acquire();
        return abi::kErrNoMem;
    }
    kern_lock_acquire();

    // Tear down the old address space while preserving PID, FDs, CWD, env, binds, and credentials!
    const hal::AspaceId old_aspace = t->aspace;
    kill_aspace_threads(old_aspace, t);
    release_task_shm(*t);
    free_task_vmas(*t, old_aspace);
    if (old_aspace != hal::kInvalidAspace) tlb_shootdown_broadcast(old_aspace);
    g_hal->aspace_switch(new_aspace);
    if (old_aspace != hal::kInvalidAspace) g_hal->aspace_destroy(old_aspace);
    t->owned.free_all_and_clear(g_pmm);

    t->aspace = new_aspace;
    t->owned.transfer_from(g_pmm, elf.pages);
    if (elf.bss_end > elf.bss_start) {
        t->vmas[0].kind      = VmaKind::kAnon;
        t->vmas[0].flags     = static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite | kPageFlagLazy);
        t->vmas[0].has_guard = 0;
        t->vmas[0].svc_fd    = 0xFFu;
        t->vmas[0].file_off  = 0;
        t->vmas[0].mod_idx   = 0xFFFFFFFFu;
        t->vmas[0].start     = elf.bss_start;
        t->vmas[0].end       = elf.bss_end;
    }
    t->heap_next = g_boot->user_vbase + 0x140000;
    t->mmap_next = default_mmap_base();
    const hal::VirtAddr min_mmap = (elf.max_vaddr + 0x1FFFFFu) & ~static_cast<hal::VirtAddr>(0xFFFFFu);
    if (min_mmap > t->mmap_next) t->mmap_next = min_mmap;
    for (size_t s = 0; s < 32; ++s) t->sig_handlers[s] = 0;
    t->sig_stack_top = 0;
    t->pending_sig_mask = 0;
    t->in_signal = false;
    size_t nlen = 0;
    while (nlen + 1 < sizeof(t->name) && name[nlen] != '\0') { t->name[nlen] = name[nlen]; ++nlen; }
    t->name[nlen] = '\0';
    for (size_t i = 0; i <= args_len; ++i) t->args[i] = args_buf[i];
    t->args_len = args_len;

    const hal::Word entry_arg = static_cast<hal::Word>(t->id | ((sqe.op_flags & 0xFFu) << 16));
    g_hal->task_init_context(&t->ctx, elf.entry, stack_va + page_sz - 16, entry_arg);
    g_hal->task_set_current(&t->ctx, t->aspace);
    *entry_arg_out = entry_arg;
    return abi::kErrOk;
}

int32_t handle_irq_claim(Task* t, const abi::Sqe& sqe) {
    const hal::IrqId irq = sqe.handle;
    if (irq == 0 || irq >= kMaxDelegatedIrqs) {
        return abi::kErrInval;
    }
    bool irq_allowed = ((t->caps & abi::kCapSuper) != 0) || task_owns_pci_dev(t->id, irq);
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
    const uint32_t slot = static_cast<uint32_t>(t - g_tasks);
    if (irq >= kMaxDelegatedIrqs || slot >= 32) {
        return abi::kErrInval;
    }
    g_irq_owner[irq] |= (1u << slot);
    __atomic_fetch_and(&g_irq_pending_mask[irq], ~(1u << slot), __ATOMIC_ACQ_REL);
    return g_hal->irq_enable(irq) ? abi::kErrOk : abi::kErrInval;
}

int32_t handle_irq_poll(Task* t, const abi::Sqe& sqe) {
    const hal::IrqId irq = sqe.handle;
    const uint32_t slot = static_cast<uint32_t>(t - g_tasks);
    if (irq >= kMaxDelegatedIrqs || slot >= 32 || (g_irq_owner[irq] & (1u << slot)) == 0) {
        return abi::kErrPerm;
    }
    const uint32_t bit = 1u << slot;
    const uint32_t prev = __atomic_fetch_and(&g_irq_pending_mask[irq], ~bit, __ATOMIC_ACQ_REL);
    const bool had = (prev & bit) != 0;
    if (had) {
        g_hal->irq_enable(irq);
    }
    return had ? 1 : 0;
}

int32_t handle_irq_wait(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const hal::IrqId irq = sqe.handle;
    const uint32_t slot = static_cast<uint32_t>(t - g_tasks);
    if (irq >= kMaxDelegatedIrqs || slot >= 32 || (g_irq_owner[irq] & (1u << slot)) == 0) {
        return abi::kErrPerm;
    }
    const uint32_t bit = 1u << slot;
    ++g_perf_irq_waits;
    if ((__atomic_fetch_and(&g_irq_pending_mask[irq], ~bit, __ATOMIC_ACQ_REL) & bit) != 0) {
        ++g_perf_irq_hits;
        t->sleep_until_tick = 0;
        g_hal->irq_enable(irq);
        return 1;
    }
    if (sqe.op_flags > 0) {
        if (t->sleep_until_tick != 0 && g_timer_ticks >= t->sleep_until_tick) {
            ++g_perf_irq_timeouts;
            t->sleep_until_tick = 0;
            t->blocked_irq = -1;
            return 0;
        }
        if (t->sleep_until_tick == 0) {
            uint32_t delta_ticks = (sqe.op_flags + 9u) / 10u;
            if (delta_ticks == 0) delta_ticks = 1;
            t->sleep_until_tick = g_timer_ticks + static_cast<uint64_t>(delta_ticks);
            t->sleep_op = sqe.opcode;
            note_timer_deadline(t->sleep_until_tick);
        }
    }
    t->state = TaskState::kBlocked;
    t->blocked_irq = static_cast<int32_t>(irq);
    g_hal->irq_enable(irq);
    if ((__atomic_fetch_and(&g_irq_pending_mask[irq], ~bit, __ATOMIC_ACQ_REL) & bit) != 0) {
        t->state = TaskState::kRunnable;
        t->blocked_irq = -1;
        t->sleep_until_tick = 0;
        g_hal->irq_enable(irq);
        return 1;
    }
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t dispatch_sqe(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    ++g_perf_syscalls;
    if (t) ++t->syscalls;
    // A deadline left by a sleep or timed wait the caller did not retry must not wake a later, unrelated block.
    if (t && t->sleep_until_tick != 0 && t->sleep_op != sqe.opcode) t->sleep_until_tick = 0;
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
            return handle_isatty(t, sqe, should_resched);
        case abi::OpCode::kFtruncate:
        case abi::OpCode::kWrite:
            return handle_write(t, sqe, should_resched);
        case abi::OpCode::kClose:
            return handle_close(t, sqe);
        case abi::OpCode::kServe:
            return handle_serve(t, sqe);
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
            target->nice = static_cast<int8_t>(new_nice);
            target->time_slice = slice_for_nice(target->nice);
            return abi::kErrOk;
        }
        case abi::OpCode::kUnshare:
            return handle_unshare(t);
        case abi::OpCode::kDup2:
            return handle_dup2(t, sqe);
        case abi::OpCode::kSetAffinity: {
            Task* target = (sqe.handle == 0 || sqe.handle == 0xFFFFFFFFu) ? t : find_task_by_id(sqe.handle);
            if (!target) return abi::kErrNoEnt;
            if (sqe.op_flags == 0u) {
                return static_cast<int32_t>(target->cpu_affinity);
            }
            const uint32_t avail = g_online_cpu_mask;
            const uint32_t masked = sqe.op_flags & avail;
            if (masked == 0u || (sqe.op_flags & ~avail) != 0u) return abi::kErrInval;
            if (target != t && t->uid != 0 && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
            target->cpu_affinity = static_cast<uint8_t>(masked);
            return abi::kErrOk;
        }
        case abi::OpCode::kPoll:
            return handle_poll(t, sqe);
        case abi::OpCode::kYield:
            *should_resched = true;
            return abi::kErrOk;
        case abi::OpCode::kSignal:
            return handle_signal(t, sqe);
        case abi::OpCode::kProtect:
            return handle_protect(t, sqe);
        case abi::OpCode::kThreadSpawn:
            return handle_thread_spawn(t, sqe);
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
            t->uid = static_cast<uint16_t>(sqe.handle & 0xFFFFu);
            t->gid = static_cast<uint16_t>(sqe.op_flags & 0xFFFFu);
            return abi::kErrOk;
        }
        case abi::OpCode::kAlarm: {
            if (sqe.op_flags == 0) {
                t->alarm_tick = 0;
            } else {
                uint32_t dt = (sqe.op_flags + 9u) / 10u;
                if (dt == 0) dt = 1;
                t->alarm_tick = g_timer_ticks + static_cast<uint64_t>(dt);
                note_timer_deadline(t->alarm_tick);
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
            t->sig_handlers[sig] = h;
            return abi::kErrOk;
        }
        case abi::OpCode::kFork:
        case abi::OpCode::kExec:
        case abi::OpCode::kSigReturn:
            return abi::kErrNotImpl;
        case abi::OpCode::kExit:
            t->exit_code = sqe.op_flags;
            t->state = TaskState::kTransition;
            cleanup_task_services(static_cast<uint32_t>(current_idx_ref()), false);
            close_task_fds(*t);
            {
                KlogBuf log;
                log.puts("[kern] task #");
                log.put_uint(t->id);
                log.puts(" exited (code=");
                log.put_uint(t->exit_code);
                log.puts(")\n");
                klog_emit_unlocked_kern(log);
            }
            t->state = TaskState::kExited;
            wake_task_waiters(t->id);
            *should_resched = true;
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
    for (size_t i = 0; i < t->owned.size(); ++i) {
        if (t->owned[i].pa != 0 &&
            t->owned[i].va == page_va &&
            (t->owned[i].flags & hal::kMapWrite) != 0 &&
            (t->owned[i].flags & (kPageFlagCow | kPageFlagLazy)) == 0) {
            const uintptr_t kva = g_boot->phys_map_base +
                                  static_cast<uintptr_t>(t->owned[i].pa) +
                                  static_cast<uintptr_t>(page_off);
            t->pinned_ring_va = ring_user_addr;
            t->pinned_ring_ptr = reinterpret_cast<abi::IoRing*>(kva);
            return t->pinned_ring_ptr;
        }
    }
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
                         (sqe.opcode == static_cast<uint8_t>(abi::OpCode::kRead) ||
                          sqe.opcode == static_cast<uint8_t>(abi::OpCode::kWrite));
    if (res == abi::kErrAgain && *should_resched && (linked || use_last_fd || wait_io)) {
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

    if (s0.len == 0 || s0.len > 64) return false;
    char raw_path[65];
    if (!g_hal->copy_from_user(raw_path, static_cast<hal::VirtAddr>(s0.addr), s0.len)) return false;
    raw_path[s0.len] = '\0';
    char norm_path[64];
    size_t resolved_len = 0;
    if (!resolve_task_path(t, raw_path, s0.len, norm_path, &resolved_len)) return false;

    int32_t best_svc = -1;
    size_t best_len = 0;
    for (size_t i = 0; i < kMaxServices; ++i) {
        if (g_services[i].active && g_services[i].is_prefix && g_services[i].supports_batch &&
            g_services[i].remote_cpu == 0 && g_services[i].path_len > best_len &&
            (prefix_matches(norm_path, resolved_len, g_services[i].path, g_services[i].path_len) ||
             str_eq(norm_path, resolved_len, g_services[i].path))) {
            best_svc = static_cast<int32_t>(i);
            best_len = g_services[i].path_len;
        }
    }
    if (best_svc < 0) return false;

    ServiceEndpoint& svc = g_services[best_svc];
    if (kServiceQueueCap - (svc.tail - svc.head) < n) {
        *should_resched = true;
        *retry_in_place = true;
        return true;
    }

    const char* rel = norm_path + svc.path_len;
    size_t rel_len = resolved_len - svc.path_len;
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
                if (sj.len > 0 && !g_hal->copy_from_user(msgs[j].data, static_cast<hal::VirtAddr>(sj.addr), sj.len)) {
                    return false;
                }
                msgs[j].len = sj.len;
                msgs[j].file_offset = sj.offset;
            }
        }
    }

    svc.last_client_slot = current_idx_ref();
    for (uint32_t s = 0; s < shm_cnt; ++s) shm_grant(svc.owner_task_idx, shms_to_grant[s]);

    for (uint32_t j = 0; j < n; ++j) {
        const uint32_t rid = g_next_req_id++;
        msgs[j].req_id = rid;
        msgs[j].client_id = t->id;
        msgs[j].client_uid = t->uid;
        msgs[j].client_gid = t->gid;
        t->batch_req_ids[j] = rid;
        t->batch_results[j] = 0;
        svc.queue[svc.tail % kServiceQueueCap] = msgs[j];
        ++svc.tail;
    }
    wake_service_waiters(static_cast<uint32_t>(best_svc));

    t->state = TaskState::kBlocked;
    t->blocked_svc_idx = -1;
    t->blocked_req_id = 0;
    t->blocked_req_owner = svc.owner_task_idx;
    t->blocked_needs_reply = false;
    t->blocked_deadline_ticks = service_is_streaming(svc) ? 0 : (g_timer_ticks + kIpcReplyTimeoutTicks);
    note_timer_deadline(t->blocked_deadline_ticks);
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
    if (!g_hal->copy_from_user(&ring, addr, offsetof(abi::IoRing, reserved))) {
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
    if (!g_hal->copy_from_user(ring.sq, base + start * sizeof(abi::Sqe), first * sizeof(abi::Sqe))) {
        return abi::kErrPerm;
    }
    if (pending > first && !g_hal->copy_from_user(&ring.sq[first], base, (pending - first) * sizeof(abi::Sqe))) {
        return abi::kErrPerm;
    }
    return abi::kErrOk;
}

bool write_ring_batch(hal::VirtAddr addr, const abi::IoRing& ring, uint32_t processed) {
    if (processed > 0) {
        const hal::VirtAddr base = addr + offsetof(abi::IoRing, cq);
        const uint32_t start = ring.cq_tail & ring.mask;
        const uint32_t first = processed <= abi::kRingCapacity - start ? processed : abi::kRingCapacity - start;
        if (!g_hal->copy_to_user(base + start * sizeof(abi::Cqe), ring.cq, first * sizeof(abi::Cqe))) {
            return false;
        }
        if (processed > first && !g_hal->copy_to_user(base, &ring.cq[first], (processed - first) * sizeof(abi::Cqe))) {
            return false;
        }
    }
    // Publish only kernel-owned indices, after the completions are visible.
    const uint32_t sq_head = ring.sq_head + processed, cq_tail = ring.cq_tail + processed;
    return g_hal->copy_to_user(addr + offsetof(abi::IoRing, sq_head), &sq_head, sizeof(sq_head)) &&
           g_hal->copy_to_user(addr + offsetof(abi::IoRing, cq_tail), &cq_tail, sizeof(cq_tail));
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
                            g_hal->copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq) +
                                                (cq_tail & abi::kRingMask) * sizeof(abi::Cqe), &cqe, sizeof(cqe));
                            ++cq_tail;
                        }
                        const uint32_t new_sq_head = batch_sq_head + bn;
                        g_hal->copy_to_user(ring_user_addr + offsetof(abi::IoRing, sq_head), &new_sq_head, sizeof(new_sq_head));
                        g_hal->copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq_tail), &cq_tail, sizeof(cq_tail));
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
                t->ctx = t->saved_sig_ctx;
                t->in_signal = false;
                if (t->pending_sig_mask != 0) {
                    for (uint32_t s = 1; s < 32; ++s) {
                        if ((t->pending_sig_mask & (1u << s)) != 0) {
                            t->pending_sig_mask &= ~(1u << s);
                            deliver_signal(current_idx_ref(), s);
                            break;
                        }
                    }
                }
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
                    g_hal->copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq) +
                                        (cq_tail_before & abi::kRingMask) * sizeof(abi::Cqe), &cqe, sizeof(cqe));
                    g_hal->copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq_tail), &new_cq_tail, sizeof(new_cq_tail));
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
                    g_hal->copy_to_user(ring_user_addr + offsetof(abi::IoRing, sq_head), &prev_sq_head, sizeof(prev_sq_head));
                    break;
                }
                const abi::Cqe cqe{.user_data = sqe.user_data, .result = res, .flags = 0};
                const uint32_t new_cq_tail = cq_tail_before + 1u;
                g_hal->copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq) +
                                    (cq_tail_before & abi::kRingMask) * sizeof(abi::Cqe), &cqe, sizeof(cqe));
                g_hal->copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq_tail), &new_cq_tail, sizeof(new_cq_tail));
                ++processed;
                if (forked_child != nullptr) {
                    const abi::Cqe child_cqe{.user_data = sqe.user_data, .result = 0, .flags = 0};
                    g_hal->aspace_switch(forked_child->aspace);
                    g_hal->copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq) +
                                        fork_cq_idx * sizeof(abi::Cqe), &child_cqe, sizeof(child_cqe));
                    g_hal->copy_to_user(ring_user_addr + offsetof(abi::IoRing, sq_head), &sq_head_after, sizeof(sq_head_after));
                    g_hal->copy_to_user(ring_user_addr + offsetof(abi::IoRing, cq_tail), &new_cq_tail, sizeof(new_cq_tail));
                    g_hal->aspace_switch(t->aspace);
                }
                break;
            }
            if (retry_in_place) {
                --k_ring->sq_head;
                break;
            }

            k_ring->cq[k_ring->cq_tail & abi::kRingMask] = abi::Cqe{
                .user_data = sqe.user_data,
                .result = res,
                .flags = 0,
            };
            ++k_ring->cq_tail;
            ++processed;
            if (forked_child != nullptr) {
                abi::IoRing child_ring = *k_ring;
                child_ring.cq[fork_cq_idx].result = 0;
                g_hal->aspace_switch(forked_child->aspace);
                g_hal->copy_to_user(ring_user_addr, &child_ring, sizeof(child_ring));
                g_hal->aspace_switch(t->aspace);
                break;
            }
        }
        if (should_resched) {
            if (g_hal->ctx_set_retval) {
                g_hal->ctx_set_retval(&t->ctx, static_cast<hal::Word>(processed));
            }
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
            t->ctx = t->saved_sig_ctx;
            t->in_signal = false;
            if (t->pending_sig_mask != 0) {
                for (uint32_t s = 1; s < 32; ++s) {
                    if ((t->pending_sig_mask & (1u << s)) != 0) {
                        t->pending_sig_mask &= ~(1u << s);
                        deliver_signal(current_idx_ref(), s);
                        break;
                    }
                }
            }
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

        ring.cq[processed++] = abi::Cqe{
            .user_data = sqe.user_data,
            .result = res,
            .flags = 0,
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
        schedule_next();
    }
    return static_cast<intptr_t>(processed);
}

void on_timer_tick() {
    const hal::CpuId cpu = current_cpu();
    __atomic_fetch_add(&g_per_cpu[cpu].ticks, 1u, __ATOMIC_RELAXED);
    g_hal->timer_set_next(g_hal->timer_now() + g_tick_interval);
    service_pending_tlb_shootdown(cpu);

    const bool is_boot_cpu = (cpu == g_boot->boot_cpu_id);
    uint64_t now_tick = 0;
    bool timer_due = false;
    bool sample_load = false;
    if (is_boot_cpu) {
        now_tick = g_timer_ticks + 1;
        g_timer_ticks = now_tick;
        static uint32_t sample_ticks = 0;
        if (++sample_ticks == 500) {
            sample_ticks = 0;
            sample_load = true;
        }
        const uint32_t earliest = __atomic_load_n(&g_earliest_wake_tick, __ATOMIC_ACQUIRE);
        timer_due = (earliest != 0u) && (static_cast<uint32_t>(now_tick) >= earliest);
    }

    const bool idle = (__atomic_load_n(&g_per_cpu[cpu].idle, __ATOMIC_ACQUIRE) != 0u);
    const size_t cur_idx = __atomic_load_n(&g_per_cpu[cpu].current_idx, __ATOMIC_ACQUIRE);
    constexpr bool ready_mask_lock_free = __atomic_always_lock_free(sizeof(g_ready_services), nullptr);
    bool fast_ok = ready_mask_lock_free && !timer_due && !sample_load;
    if (!idle && cur_idx < kMaxTasks) {
        __atomic_fetch_add(&g_tasks[cur_idx].cpu_ticks, 1u, __ATOMIC_RELAXED);
        uint8_t slice = __atomic_load_n(&g_tasks[cur_idx].time_slice, __ATOMIC_RELAXED);
        if (slice > 0) {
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
        }
    } else if (!idle) {
        fast_ok = false;
    }
    if (fast_ok) {
        return; // Lock-free timer tick fast path: no g_kern_lock contention!
    }

    KernLockGuard guard;
    if (is_boot_cpu && timer_due) {
        uint32_t next_earliest = 0u;
        auto track_wake = [&](uint64_t tk) {
            if (tk == 0) return;
            const uint32_t t32 = (tk > 0xFFFFFFFFULL) ? 0xFFFFFFFFu : static_cast<uint32_t>(tk);
            if (next_earliest == 0u || t32 < next_earliest) next_earliest = t32;
        };
        for (size_t i = 0; i < g_task_count; ++i) {
            bool woke = false;
            if (g_tasks[i].state == TaskState::kBlocked &&
                g_tasks[i].sleep_until_tick != 0 &&
                g_timer_ticks >= g_tasks[i].sleep_until_tick) {
                g_tasks[i].blocked_irq = -1;
                g_tasks[i].state = TaskState::kRunnable;
                woke = true;
            }
            if (g_tasks[i].state == TaskState::kBlocked &&
                g_tasks[i].blocked_deadline_ticks != 0 &&
                g_timer_ticks >= g_tasks[i].blocked_deadline_ticks) {
                if (g_tasks[i].blocked_needs_reply) {
                    g_tasks[i].blocked_needs_reply = false;
                    g_tasks[i].blocked_deadline_ticks = 0;
                    g_tasks[i].blocked_req_id = 0;
                    g_tasks[i].blocked_req_owner = 0;
                    g_tasks[i].blocked_xcore = false;
                    g_tasks[i].pending_ipc_done = true;
                    g_tasks[i].pending_ipc_status = abi::kErrTimedOut;
                    g_tasks[i].state = TaskState::kRunnable;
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
                    g_tasks[i].blocked_deadline_ticks = 0;
                    g_tasks[i].blocked_req_owner = 0;
                    g_tasks[i].state = TaskState::kRunnable;
                    woke = true;
                }
            }
            if ((g_tasks[i].state == TaskState::kRunnable || g_tasks[i].state == TaskState::kBlocked) &&
                g_tasks[i].alarm_tick != 0 &&
                g_timer_ticks >= g_tasks[i].alarm_tick) {
                g_tasks[i].alarm_tick = 0;
                deliver_signal(i, abi::kSigAlrm);
                woke = true;
            }
            if (woke) kick_idle_cpu_for(i);
            if (g_tasks[i].state == TaskState::kBlocked) {
                track_wake(g_tasks[i].sleep_until_tick);
                track_wake(g_tasks[i].blocked_deadline_ticks);
            }
            if (g_tasks[i].state == TaskState::kRunnable || g_tasks[i].state == TaskState::kBlocked) {
                track_wake(g_tasks[i].alarm_tick);
            }
        }
        __atomic_store_n(&g_earliest_wake_tick, next_earliest, __ATOMIC_RELEASE);
    }
    if (sample_load) {
        uint32_t active = 0;
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].runnable()) ++active;
        }
        // exp(-5 / period_seconds) in Q11 fixed point.
        constexpr uint32_t decay[] = {1884, 2014, 2037};
        for (unsigned i = 0; i < 3; ++i) {
            g_load_avg[i] = (g_load_avg[i] * decay[i] + 1024) / 2048 + active * (2048 - decay[i]);
        }
    }
    // The interrupted scheduler idle loop will rescan the run queue after this IRQ.
    if (idle) return;
    const size_t locked_cur = g_per_cpu[cpu].current_idx;
    if (locked_cur < g_task_count && !g_tasks[locked_cur].in_signal && g_tasks[locked_cur].pending_sig_mask != 0) {
        for (uint32_t s = 1; s < 32; ++s) {
            if ((g_tasks[locked_cur].pending_sig_mask & (1u << s)) != 0) {
                g_tasks[locked_cur].pending_sig_mask &= ~(1u << s);
                deliver_signal(locked_cur, s);
                break;
            }
        }
    }
    bool need_preempt = (locked_cur >= g_task_count ||
                         !g_tasks[locked_cur].runnable() ||
                         g_tasks[locked_cur].time_slice == 0);
    if (!need_preempt) {
        for (size_t i = 0; i < g_task_count; ++i) {
            if (i != locked_cur && task_eligible_for_cpu(i, cpu) &&
                g_tasks[i].nice < g_tasks[locked_cur].nice) {
                need_preempt = true;
                break;
            }
        }
    }
    if (!need_preempt) {
        for (size_t i = 0; i < kMaxServices; ++i) {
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
        if (caller->state == TaskState::kExited) {
            schedule_next();
            return resume_result(0);
        }
        const bool in_signal = caller->in_signal;
        const intptr_t result = handle_ring_enter(static_cast<hal::VirtAddr>(arg0));
        if (g_per_cpu[cpu].switches == switches && g_per_cpu[cpu].current_idx == caller_idx) {
            if (caller->stopped) {
                if (g_hal->ctx_set_retval) g_hal->ctx_set_retval(&caller->ctx, result);
                schedule_next();
                return resume_result(result);
            }
            if (!in_signal && caller->in_signal && g_hal->ctx_set_retval) {
                g_hal->ctx_set_retval(&caller->saved_sig_ctx, result);
                return static_cast<intptr_t>(g_hal->ctx_get_retval(&caller->ctx));
            }
            if (!caller->in_signal && caller->pending_sig_mask != 0) {
                if (g_hal->ctx_set_retval) {
                    g_hal->ctx_set_retval(&caller->ctx, static_cast<hal::Word>(result));
                }
                for (uint32_t s = 1; s < 32; ++s) {
                    if ((caller->pending_sig_mask & (1u << s)) != 0) {
                        caller->pending_sig_mask &= ~(1u << s);
                        deliver_signal(caller_idx, s);
                        break;
                    }
                }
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

void on_user_fault(hal::Word cause, hal::VirtAddr pc, hal::VirtAddr fault_addr) {
    KernLockGuard guard;
    Task* t = current_task();
    if (!t || !t->runnable()) {
        schedule_next();
        return;
    }
    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr page_va = fault_addr & ~static_cast<hal::VirtAddr>(page_sz - 1);
    // 1. VMA-backed demand paging (lazy anon, demand-paged file) & VMA CoW write faults.
    if (g_hal->aspace_query_page != nullptr) {
        for (size_t i = 0; i < kMaxVmasPerTask; ++i) {
            Vma& v = t->vmas[i];
            if (v.kind == VmaKind::kFree) continue;
            if (v.has_guard && page_va == v.end) goto kill_fault; // Guard page: always trap!
            if (page_va < v.start || page_va >= v.end) continue;
            const uint32_t orig_flags = static_cast<uint32_t>(v.flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec));
            hal::PhysAddr old_pa = 0;
            uint32_t hw_flags = 0;
            if (g_hal->aspace_query_page(t->aspace, page_va, &old_pa, &hw_flags) && old_pa != 0) {
                // Resident page: resolve CoW write fault if VMA is writable + CoW
                if ((v.flags & kPageFlagCow) != 0 && (orig_flags & hal::kMapWrite) != 0 &&
                    (hw_flags & hal::kMapWrite) == 0) {
                    if (g_pmm.ref_count(old_pa) <= 1) {
                        g_hal->aspace_map_page(t->aspace, page_va, old_pa, orig_flags);
                        ++g_cow_faults;
                        return;
                    }
                    const hal::PhysAddr new_pa = g_pmm.alloc_page();
                    if (new_pa != 0 && g_hal->copy_from_user(g_fork_page_buf, page_va, page_sz)) {
                        g_hal->phys_write(new_pa, g_fork_page_buf, page_sz);
                        if (g_hal->aspace_map_page(t->aspace, page_va, new_pa, orig_flags)) {
                            tlb_shootdown_broadcast(t->aspace);
                            g_pmm.free_page(old_pa);
                            ++g_cow_faults;
                            return;
                        }
                    }
                    if (new_pa != 0) g_pmm.free_page(new_pa);
                }
                break;
            }
            // Non-resident page inside VMA: demand-zero or demand-paged file fill
            const hal::PhysAddr new_pa = g_pmm.alloc_page();
            if (new_pa != 0) {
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
                if (g_hal->aspace_map_page(t->aspace, page_va, new_pa, orig_flags)) {
                    ++g_demand_faults;
                    return;
                }
                g_pmm.free_page(new_pa);
            }
            break;
        }
    }
    for (size_t i = 0; i < t->owned.size(); ++i) {
        if (t->owned[i].pa != 0 && t->owned[i].va == page_va &&
            (t->owned[i].flags & kPageFlagCow) != 0) {
            const hal::PhysAddr old_pa = t->owned[i].pa;
            const uint32_t orig_flags = static_cast<uint32_t>(t->owned[i].flags & ~kPageFlagCow);
            if (g_pmm.ref_count(old_pa) <= 1) {
                g_hal->aspace_map_page(t->aspace, page_va, old_pa, orig_flags);
                t->owned[i].flags = static_cast<uint8_t>(orig_flags);
                ++g_cow_faults;
                return;
            }
            const hal::PhysAddr new_pa = g_pmm.alloc_page();
            if (new_pa != 0 && g_hal->copy_from_user(g_fork_page_buf, page_va, page_sz)) {
                g_hal->phys_write(new_pa, g_fork_page_buf, page_sz);
                if (g_hal->aspace_map_page(t->aspace, page_va, new_pa, orig_flags)) {
                    tlb_shootdown_broadcast(t->aspace);
                    g_pmm.free_page(old_pa);
                    t->owned[i].pa = new_pa;
                    t->owned[i].flags = static_cast<uint8_t>(orig_flags);
                    ++g_cow_faults;
                    return;
                }
            }
            if (new_pa != 0) g_pmm.free_page(new_pa);
            break;
        }
        // Demand-zero lazy kMap reservation: allocate and zero physical page on first touch.
        if (t->owned[i].pa == 0 && t->owned[i].va == page_va &&
            (t->owned[i].flags & kPageFlagLazy) != 0) {
            const uint32_t orig_flags = static_cast<uint32_t>(t->owned[i].flags & ~kPageFlagLazy);
            const hal::PhysAddr new_pa = g_pmm.alloc_page();
            if (new_pa != 0) {
                g_hal->phys_zero(new_pa, page_sz);
                if (g_hal->aspace_map_page(t->aspace, page_va, new_pa, orig_flags)) {
                    t->owned[i].pa = new_pa;
                    t->owned[i].flags = static_cast<uint8_t>(orig_flags);
                    ++g_demand_faults;
                    return;
                }
                g_pmm.free_page(new_pa);
            }
            break;
        }
    }
    // Automatic user stack growth: grow down to 64 KiB (16 pages); guard page below traps.
    {
        const hal::VirtAddr stack_top = g_boot->user_vbase + g_boot->user_vsize;
        const hal::VirtAddr stack_min = stack_top - 16 * page_sz;
        if (page_va >= stack_min && page_va < stack_top) {
            bool already_mapped = false;
            for (size_t i = 0; i < t->owned.size(); ++i) {
                if (t->owned[i].va == page_va) { already_mapped = true; break; }
            }
            if (!already_mapped) {
                const hal::PhysAddr new_pa = g_pmm.alloc_page();
                if (new_pa != 0) {
                    g_hal->phys_zero(new_pa, page_sz);
                    if (g_hal->aspace_map_page(t->aspace, page_va, new_pa, hal::kMapRead | hal::kMapWrite)) {
                        if (t->owned.push(g_pmm, new_pa, page_va, static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite))) {
                            ++g_stack_grows;
                            return;
                        }
                        g_hal->aspace_map_page(t->aspace, page_va, 0, 0);
                    }
                    g_pmm.free_page(new_pa);
                }
            }
        }
    }
kill_fault:
    {
        KlogBuf log;
        log.puts("[kern] user fault isolated! killing task #");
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
        t->exit_code = 128u + static_cast<uint32_t>(cause & 0x7Fu);
        t->state = TaskState::kTransition;
        cleanup_task_services(static_cast<uint32_t>(current_idx_ref()), false);
        close_task_fds(*t);
        klog_emit_unlocked_kern(log);
        t->state = TaskState::kExited;
        wake_task_waiters(t->id);
    }
    schedule_next();
}

void on_ipi(hal::CpuId cpu_id) {
    if (cpu_id >= hal::kMaxCpus) return;
    __atomic_fetch_add(&g_per_cpu[cpu_id].ipi_count, 1u, __ATOMIC_RELAXED);
    // 1. Lock-free TLB shootdown + IPI mailbox (ping/pong, remote-read).
    //    MUST NOT acquire g_kern_lock here to avoid deadlock with a sender holding g_kern_lock.
    service_pending_tlb_shootdown(cpu_id);
    service_cpu_reg_request(cpu_id);
    InterCoreMsg msg{};
    while (g_per_cpu[cpu_id].to_cpu.pop(msg)) {
        if (msg.kind == 1) { // kPing
            g_per_cpu[cpu_id].reply_val = msg.payload + 1u;
            __atomic_store_n(&g_per_cpu[cpu_id].reply_seq, g_per_cpu[cpu_id].reply_seq + 1u, __ATOMIC_RELEASE);
        } else if (msg.kind == 3) { // kRemoteRead
            g_per_cpu[cpu_id].reply_val = __atomic_add_fetch(&g_core1_remote_reads, 1u, __ATOMIC_RELAXED);
            __atomic_store_n(&g_per_cpu[cpu_id].reply_seq, g_per_cpu[cpu_id].reply_seq + 1u, __ATOMIC_RELEASE);
        }
    }
    // 2. If this CPU is idle in wait_for_interrupt(), returning wakes the idle loop cleanly.
    if (__atomic_load_n(&g_per_cpu[cpu_id].idle, __ATOMIC_ACQUIRE) != 0u) return;
    // 3. If running a user task and a reschedule/signal/kill was requested, handle under g_kern_lock.
    if (__atomic_exchange_n(&g_per_cpu[cpu_id].need_resched, 0u, __ATOMIC_ACQ_REL) != 0u) {
        KernLockGuard guard;
        const size_t cur_idx = g_per_cpu[cpu_id].current_idx;
        if (cur_idx < g_task_count) {
            Task& cur = g_tasks[cur_idx];
            if (!cur.in_signal && cur.pending_sig_mask != 0) {
                for (uint32_t s = 1; s < 32; ++s) {
                    if ((cur.pending_sig_mask & (1u << s)) != 0) {
                        cur.pending_sig_mask &= ~(1u << s);
                        deliver_signal(cur_idx, s);
                        break;
                    }
                }
            }
            if (!cur.runnable()) {
                schedule_next();
                return;
            }
        }
        for (size_t i = 0; i < g_task_count; ++i) {
            if (i != cur_idx && task_eligible_for_cpu(i, cpu_id)) {
                schedule_next();
                return;
            }
        }
    }
}

void secondary_kernel_main(hal::CpuId cpu_id) {
    if (cpu_id >= hal::kMaxCpus) g_hal->cpu_idle();
    g_per_cpu[cpu_id].current_idx = kMaxTasks;
    if (g_hal->cpu_topology) g_hal->cpu_topology(&g_per_cpu[cpu_id].topo);
    __atomic_store_n(&g_per_cpu[cpu_id].idle, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_per_cpu[cpu_id].online, 1u, __ATOMIC_RELEASE);
    while (__atomic_load_n(&g_smp_sched_ready, __ATOMIC_ACQUIRE) == 0u) {
        if (g_hal->wait_for_interrupt) {
            g_hal->wait_for_interrupt();
        } else {
            kern::cpu_relax();
        }
    }
    __atomic_store_n(&g_per_cpu[cpu_id].idle, 0u, __ATOMIC_RELEASE);
    g_hal->timer_set_next(g_hal->timer_now() + g_tick_interval);
    kern_lock_acquire();
    schedule_next();
    kern_lock_release();
    g_hal->task_run_current();
}

void on_irq(hal::IrqId irq) {
    KernLockGuard guard;
    if (irq < kMaxDelegatedIrqs && g_irq_owner[irq] != 0) {
        __atomic_fetch_or(&g_irq_pending_mask[irq], g_irq_owner[irq], __ATOMIC_ACQ_REL);
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].state == TaskState::kBlocked &&
                g_tasks[i].blocked_irq == static_cast<int32_t>(irq)) {
                g_tasks[i].state = TaskState::kRunnable;
                g_tasks[i].blocked_irq = -1;
                g_tasks[i].blocked_svc_idx = -1;
                g_tasks[i].sleep_until_tick = 0;
                kick_idle_cpu_for(i);
            }
        }
    }
}

hal::PhysAddr pmm_alloc_pt_page() {
    const hal::PhysAddr pa = g_pmm.alloc_page();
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
                    const Task* parent) {
    const hal::BootModule* mod = find_module(boot, mod_name);
    if (!mod) {
        return false;
    }
    const bool release_lock = (__atomic_load_n(&g_smp_sched_ready, __ATOMIC_ACQUIRE) != 0u);
    const hal::VirtAddr pie_bias = boot.user_vbase + 0x40000 + ((id & 7u) * 0x10000);
#ifdef __sparc__
    constexpr size_t kInitStackPages = 4;
#else
    constexpr size_t kInitStackPages = 2;
#endif
    hal::PhysAddr stack_pas[kInitStackPages]{};
    hal::VirtAddr stack_vas[kInitStackPages]{};
    const hal::VirtAddr stack_va = boot.user_vbase + boot.user_vsize - boot.page_size;

    if (release_lock) kern_lock_release();
    const hal::AspaceId aspace = g_hal->aspace_create();
    if (aspace != hal::kInvalidAspace) dev_maps_forget(aspace);
    if (aspace == hal::kInvalidAspace) {
        if (release_lock) kern_lock_acquire();
        return false;
    }
    kern::ElfLoadResult loaded = kern::load_elf(*g_hal, g_pmm, aspace, mod->data, mod->size, pie_bias,
                                                boot.user_vbase, boot.user_vsize);
    if (!loaded.ok) {
        g_hal->aspace_destroy(aspace);
        if (release_lock) kern_lock_acquire();
        return false;
    }

    // Allocate and map private user stack at the top of this task's address space.
    // SPARCv9 uses 192-byte register-window stack frames, so pre-map 4 pages (32 KiB) on __sparc__.
    bool stack_ok = true;
    for (size_t sp = 0; sp < kInitStackPages; ++sp) {
        stack_pas[sp] = g_pmm.alloc_page();
        stack_vas[sp] = stack_va - static_cast<hal::VirtAddr>(sp * boot.page_size);
        if (stack_pas[sp] == 0) {
            for (size_t k = 0; k < sp; ++k) g_pmm.free_page(stack_pas[k]);
            stack_ok = false;
            break;
        }
        g_hal->phys_zero(stack_pas[sp], boot.page_size);
        if (!g_hal->aspace_map_page(aspace, stack_vas[sp], stack_pas[sp], hal::kMapRead | hal::kMapWrite)) {
            for (size_t k = 0; k <= sp; ++k) g_pmm.free_page(stack_pas[k]);
            stack_ok = false;
            break;
        }
    }
    if (stack_ok && !loaded.pages.reserve(g_pmm, loaded.pages.size() + kInitStackPages)) {
        for (size_t k = 0; k < kInitStackPages; ++k) g_pmm.free_page(stack_pas[k]);
        stack_ok = false;
    }
    if (!stack_ok) {
        g_hal->aspace_destroy(aspace);
        loaded.pages.free_all_and_clear(g_pmm);
        if (release_lock) kern_lock_acquire();
        return false;
    }
    for (size_t sp = 0; sp < kInitStackPages; ++sp) {
        loaded.pages.push(g_pmm, stack_pas[sp], stack_vas[sp],
                          static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite));
    }
    if (release_lock) kern_lock_acquire();

    size_t slot = kMaxTasks;
    for (size_t i = 0; i < g_task_count; ++i) {
        if (g_tasks[i].state == TaskState::kUnused) {
            slot = i;
            break;
        }
    }
    if (slot == kMaxTasks) {
        if (g_task_count >= kMaxTasks) {
            g_hal->aspace_destroy(aspace);
            loaded.pages.free_all_and_clear(g_pmm);
            return false;
        }
        slot = g_task_count++;
    }

    if (id >= g_next_task_id) g_next_task_id = id + 1;
    Task& t = g_tasks[slot];
    t.state = TaskState::kTransition; // Reserved until fully initialized
    t.aspace = aspace;
    t.id = id;
    t.parent_tid = parent ? parent->id : 0;
    t.caps = caps;
    t.uid = parent ? parent->uid : 0;
    t.gid = parent ? parent->gid : 0;
    t.exit_code = 0;
    __atomic_store_n(&t.stopped, false, __ATOMIC_RELEASE);
    t.blocked_svc_idx = -1;
    t.blocked_req_id = 0;
    t.blocked_wait_tid = -1;
    t.blocked_irq = -1;
    t.blocked_needs_reply = false;
    t.blocked_deadline_ticks = 0;
    t.pending_ipc_done = false;
    t.pending_ipc_status = 0;
    t.pending_ipc_svc = 0;
    t.heap_next = boot.user_vbase + 0x140000;
    t.mmap_next = default_mmap_base();
    const hal::VirtAddr min_mmap = (loaded.max_vaddr + 0x1FFFFFu) & ~static_cast<hal::VirtAddr>(0xFFFFFu);
    if (min_mmap > t.mmap_next) t.mmap_next = min_mmap;
    for (size_t i = 0; i < kMaxVmasPerTask; ++i) t.vmas[i].kind = VmaKind::kFree;
    if (loaded.bss_end > loaded.bss_start) {
        t.vmas[0].kind      = VmaKind::kAnon;
        t.vmas[0].flags     = static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite | kPageFlagLazy);
        t.vmas[0].has_guard = 0;
        t.vmas[0].svc_fd    = 0xFFu;
        t.vmas[0].file_off  = 0;
        t.vmas[0].mod_idx   = 0xFFFFFFFFu;
        t.vmas[0].start     = loaded.bss_start;
        t.vmas[0].end       = loaded.bss_end;
    }
    t.is_server = is_server;
    if (!is_server) g_seen_client_task = true;
    t.owned.transfer_from(g_pmm, loaded.pages);
    t.pinned_ring_va = 0;
    t.pinned_ring_ptr = nullptr;
    size_t ni = 0;
    while (ni + 1 < sizeof(t.name) && mod_name[ni] != '\0') {
        t.name[ni] = mod_name[ni];
        ++ni;
    }
    t.name[ni] = '\0';
    t.reserve_stdio = false;
    t.args[0] = '\0';
    t.args_len = 0;
    if (parent && parent->env_len > 0) {
        for (size_t i = 0; i <= parent->env_len; ++i) t.env[i] = parent->env[i];
        t.env_len = parent->env_len;
    } else {
        t.env[0] = '\0';
        t.env_len = 0;
    }
    t.shm_mask = 0;
    t.shm_owned_mask = 0;
    for (size_t i = 0; i < kMaxShmObjects; ++i) { t.shm_vas[i] = 0; t.shm_map_pages[i] = 0; }
    t.blocked_req_owner = 0;
    t.cpu_ticks = 0;
    t.child_cpu_ticks = 0;
    t.syscalls = 0;
    t.switches = 0;
    t.nice = parent ? parent->nice : 0;
    t.time_slice = slice_for_nice(t.nice);
    t.cpu_affinity = parent ? parent->cpu_affinity : static_cast<uint8_t>(g_online_cpu_mask);
    t.running_on_cpu = -1;
    t.last_cpu = current_cpu();
    t.sleep_until_tick = 0;
    t.alarm_tick = 0;
    for (size_t s = 0; s < 32; ++s) t.sig_handlers[s] = 0;
    t.sig_stack_top = 0;
    t.pending_sig_mask = 0;
    t.in_signal = false;
    t.blocked_futex_va = 0;
    t.is_thread = false;
    t.blocked_pipe_idx = -1;
    t.blocked_pipe_dir = 0;
    if (parent && parent->cwd_len > 0) {
        for (size_t i = 0; i <= parent->cwd_len; ++i) t.cwd[i] = parent->cwd[i];
        t.cwd_len = parent->cwd_len;
    } else {
        t.cwd[0] = '/';
        t.cwd[1] = '\0';
        t.cwd_len = 1;
    }
    for (size_t i = 0; i < kMaxFds; ++i) {
        t.fds[i].kind = FdKind::kNone;
        t.fds[i].service_idx = 0;
        t.fds[i].flags = 0;
    }
    for (size_t i = 0; i < kMaxTaskBinds; ++i) {
        if (parent) {
            t.binds[i] = parent->binds[i];
        } else {
            t.binds[i].active = false;
            t.binds[i].alias_len = 0;
            t.binds[i].target_len = 0;
        }
    }
    copy_task_ns(t, parent);

    // Switch to the new aspace briefly so arch init can push initial stack args if needed (e.g. i386 cdecl).
    g_hal->aspace_switch(aspace);
    const hal::Word arg0 = (entry_arg != 0) ? entry_arg : static_cast<hal::Word>(id);
    g_hal->task_init_context(&t.ctx, loaded.entry, stack_va + boot.page_size - 16, arg0);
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
    t.state = TaskState::kRunnable;
    return true;
}

} // namespace

extern "C" [[noreturn]] void kern_main(const hal::HalOps& ops,
                                          const hal::BootInfo& boot) {
    g_hal = &ops;
    g_boot = &boot;
    g_tick_interval = abi::divmod_u64_u32(boot.timer_freq_hz, 100);
    if (g_hal->rtc_unix_secs) g_rtc_base_secs = g_hal->rtc_unix_secs();

    kwrite("[kern] krnl booting on ");
    kwrite(boot.arch_name);
    kwrite(" (");
    kwrite_uint(boot.word_bits);
    kwrite("-bit) / ");
    kwrite(boot.platform_name);
    kwrite("\n");

#ifdef __mips__
    g_pmm.init(boot.mem_regions, boot.mem_region_count, 0xFFFFFFFF80000000ULL);
    kern::String::set_allocator(&g_pmm, 0xFFFFFFFF80000000ULL);
    kern::PageHeap::direct_base = 0xFFFFFFFF80000000ULL;
#else
    g_pmm.init(boot.mem_regions, boot.mem_region_count, 0);
    kern::String::set_allocator(&g_pmm, 0);
#endif
    g_pmm.set_cpu_id_fn(ops.cpu_id);
    kern::PageHeap::pmm = &g_pmm;
    enumerate_pci_bus();
    enumerate_device_tree();
    g_isa_dev_count = kern::isa::enumerate_isa_bus(g_isa_devs, kern::isa::kMaxIsaDevices, &g_isapnp_rd_port);
    if (g_dt_node_count > 0) {
        kwrite("[kern] fdt: nodes=");
        kwrite_uint(g_dt_node_count);
        kwrite(" devs=");
        kwrite_uint(g_dt_bus_dev_count);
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

    ops.register_callbacks(&g_callbacks);
    if (ops.cpu_topology) ops.cpu_topology(&g_per_cpu[boot.boot_cpu_id].topo);

    // Symmetric SMP bring-up when HAL reports >1 CPU.
    for (uint32_t c = 0; c < hal::kMaxCpus; ++c) {
        g_per_cpu[c].current_idx = kMaxTasks;
    }
    __atomic_store_n(&g_per_cpu[boot.boot_cpu_id].online, 1u, __ATOMIC_RELEASE);
    g_online_cpu_mask = (1u << boot.boot_cpu_id);
    g_online_cpu_count = 1u;
    if (boot.cpu_count > 1 && ops.cpu_start) {
        bool ipi_all_ok = true;
        const uint32_t max_c = (boot.cpu_count < hal::kMaxCpus)
                                   ? boot.cpu_count
                                   : static_cast<uint32_t>(hal::kMaxCpus);
        for (uint32_t c = 0; c < max_c; ++c) {
            if (c == boot.boot_cpu_id) continue;
            if (!ops.cpu_start(c, secondary_kernel_main)) continue;
            bool on = false;
            for (uint32_t sp = 0; sp < 50000000u; ++sp) {
                if (__atomic_load_n(&g_per_cpu[c].online, __ATOMIC_ACQUIRE) != 0u) {
                    on = true;
                    break;
                }
                kern::cpu_relax();
            }
            if (!on) {
                ipi_all_ok = false;
                continue;
            }
            if (ops.ipi_send) {
                const uint32_t pseq = __atomic_load_n(&g_per_cpu[c].reply_seq, __ATOMIC_ACQUIRE);
                const uint32_t ping_val = 0x2000u + c;
                g_per_cpu[c].to_cpu.push(InterCoreMsg{
                    .kind = 1,
                    .from_cpu = static_cast<uint16_t>(boot.boot_cpu_id),
                    .payload = ping_val,
                    .reserved = 0,
                });
                ops.ipi_send(c);
                bool got = false;
                for (uint32_t sp = 0; sp < 50000000u; ++sp) {
                    if (__atomic_load_n(&g_per_cpu[c].reply_seq, __ATOMIC_ACQUIRE) != pseq) {
                        got = true;
                        break;
                    }
                    kern::cpu_relax();
                }
                if (!got || g_per_cpu[c].reply_val != ping_val + 1u) ipi_all_ok = false;
            }
            g_online_cpu_mask |= (1u << c);
            ++g_online_cpu_count;
        }
        // OpenSBI can boot on any hart. The adjacent hart may be absent
        // on odd-sized machines, or it may have failed to come online.
        const uint32_t secondaries = g_online_cpu_mask & ~(1u << boot.boot_cpu_id);
        if (secondaries != 0) {
            const hal::CpuId peer = boot.boot_cpu_id ^ 1u;
            g_sec_cpu_id = (secondaries & (1u << peer)) ? peer : __builtin_ctz(secondaries);
            abi::atomic_store_rel(&g_core1_online, 1u);
        }
        kwrite("[smp] online_cpus=");
        kwrite_uint(g_online_cpu_count);
        kwrite(" mask=");
        kwrite_hex(g_online_cpu_mask);
        kwrite(ipi_all_ok ? " ipi_all=OK (symmetric SMP scheduler)\n" : " ipi_all=FAIL\n");
    }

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
        for (uint32_t c = 0; c < hal::kMaxCpus; ++c) {
            if (c != boot.boot_cpu_id && (g_online_cpu_mask & (1u << c)) != 0u) {
                ops.ipi_send(c);
            }
        }
    }

    ops.timer_set_next(ops.timer_now() + g_tick_interval);

    kwrite("[kern] starting multi-server user space...\n");
    ops.task_run_current();

    for (;;) {
    }
}
