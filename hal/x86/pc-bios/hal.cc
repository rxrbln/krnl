// x86 32-bit PC BIOS HAL (PIC, 16550 UART, CMOS RTC, 2-level paging, PCI)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/vdso.h"
#include "../../common/x86_fault.h"
#include "../../common/acpi.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/cmdline.h"
#include "../../common/report.h"
#include "../../common/x86_clock.h"
#include "../../common/x86_mtrr.h"
#include "../../common/x86_idle.h"
#include "../../common/x86_ioapic.h"
#include "../../common/x86_stopwatch.h"
#include "../../common/x86_timer.h"
#include "../../common/percpu.h"
#include "../../common/rtc.h"
#include "../../common/x86_lapic.h"
#include "../../common/x86_msi.h"

extern "C" {
extern char _kernel_end[];

void hal_gdt_flush(uint32_t gdt_ptr_addr);
[[noreturn]] void hal_enter_user_mode_asm(uint32_t entry, uint32_t user_sp);
[[noreturn]] void hal_resume_user_frame_asm(const void* tf, uint32_t kstack_top);
void hal_syscall_entry();
void hal_sysenter_entry();
void hal_amd_syscall_entry();
extern uint32_t hal_amd_kstack;
extern const uint8_t hal_vector_entries[];
void hal_ipi_entry();
void hal_lapic_timer_entry();
void hal_spurious_entry();
extern const uint8_t hal_exception_entries[];
extern char hal_ap_trampoline_start[];
extern char hal_ap_trampoline_end[];
}

namespace {

constexpr uint16_t kCom1 = 0x3F8;
constexpr uint16_t kPic1Cmd = 0x20;
constexpr uint16_t kPic1Data = 0x21;
constexpr uint16_t kPic2Cmd = 0xA0;
constexpr uint16_t kPic2Data = 0xA1;
constexpr uint16_t kPitCh0 = 0x40;
constexpr uint16_t kPitCmd = 0x43;

constexpr uint64_t kPitBaseHz = 1'193'182ULL;

constexpr uintptr_t kPhysMapBase    = 0xC0000000u; // PD[768]: higher-half kernel + direct map
constexpr uint32_t  kPhysMapSize    = 0x38000000u; // 896 MiB direct-mapped physical RAM (0xC0000000..0xF7FFFFFF)
constexpr uintptr_t kUserVirtBase   = 0x10000000u; // Per-process user window base (matches user32.ld)
constexpr uint32_t kAcpiWindowPde   = 0x83u; // Present | RW | PS (4 MiB), not global
constexpr size_t    kUserVirtSize   = 0x70000000u; // 1.75 GiB per-process user window (0x10000000..0x80000000)
constexpr uintptr_t kDevVirtBase    = kUserVirtBase + kUserVirtSize; // Device-mapping window (0x80000000..0xC0000000)
constexpr uintptr_t kEcamWinVa      = 0xFE800000u;  // PDE 1018: per-access 4 MiB ECAM window (Ring 0 only)
constexpr size_t    kDevVirtSize    = kPhysMapBase - kDevVirtBase;    // 0x80000000..0xC0000000 (1 GiB)

inline uintptr_t phys_ptr(hal::PhysAddr pa) {
    return pa < kPhysMapSize ? (kPhysMapBase + static_cast<uintptr_t>(pa)) : 0u;
}

inline uint32_t virt_to_phys(const void* p) {
    return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(p) - kPhysMapBase);
}

inline void outb(uint16_t port, uint8_t val) {
    asm volatile("outb %0, %1" : : "a"(val), "Nd"(port));
}

inline uint8_t inb(uint16_t port) {
    uint8_t val;
    asm volatile("inb %1, %0" : "=a"(val) : "Nd"(port));
    return val;
}

inline void outw(uint16_t port, uint16_t val) {
    asm volatile("outw %0, %1" : : "a"(val), "Nd"(port));
}

inline void io_wait() { outb(0x80, 0); }

constexpr uintptr_t kVgaTextBase = kPhysMapBase + 0xB8000u;
constexpr uint32_t  kVgaCols = 80;
constexpr uint32_t  kVgaRows = 25;
uint32_t g_vga_row = 0;
uint32_t g_vga_col = 0;
uint8_t  g_vga_esc = 0;  // 0=normal, 1=got ESC, 2=in CSI
uint32_t g_vga_csi_n = 0;
bool     g_vga_csi_has = false;

void vga_putc(char c) {
    auto* vga = reinterpret_cast<volatile uint16_t*>(kVgaTextBase);
    if (g_vga_esc == 1) {
        if (c == '[') { g_vga_esc = 2; g_vga_csi_n = 0; g_vga_csi_has = false; return; }
        g_vga_esc = 0;
    } else if (g_vga_esc == 2) {
        if (c >= '0' && c <= '9') {
            g_vga_csi_n = g_vga_csi_n * 10u + static_cast<uint32_t>(c - '0');
            g_vga_csi_has = true;
            return;
        }
        if (c == ';' || c == '?') return;
        const uint32_t n = g_vga_csi_has && g_vga_csi_n ? g_vga_csi_n : 1u;
        g_vga_esc = 0;
        if (c == 'K') {
            for (uint32_t col = g_vga_col; col < kVgaCols; ++col) vga[g_vga_row * kVgaCols + col] = 0x0720u;
        } else if (c == 'D') {
            g_vga_col = (g_vga_col > n) ? (g_vga_col - n) : 0u;
        } else if (c == 'C') {
            g_vga_col = (g_vga_col + n < kVgaCols) ? (g_vga_col + n) : (kVgaCols - 1u);
        } else if (c == 'H' || c == 'f') {
            g_vga_row = 0; g_vga_col = 0;
        } else if (c == 'J' && g_vga_csi_n == 2u) {
            for (uint32_t i = 0; i < kVgaCols * kVgaRows; ++i) vga[i] = 0x0720u;
            g_vga_row = 0; g_vga_col = 0;
        }
        return;
    }
    if (c == '\x1b') {
        g_vga_esc = 1;
        return;
    }
    if (c == '\r') {
        g_vga_col = 0;
        return;
    }
    if (c == '\n') {
        g_vga_col = 0;
        ++g_vga_row;
    } else if (c == '\b') {
        if (g_vga_col > 0) --g_vga_col;
        return;
    } else if (c >= 0x20 && c < 0x7F) {
        vga[g_vga_row * kVgaCols + g_vga_col] = static_cast<uint16_t>(0x0700u | static_cast<uint8_t>(c));
        ++g_vga_col;
        if (g_vga_col >= kVgaCols) {
            g_vga_col = 0;
            ++g_vga_row;
        }
    }
    if (g_vga_row >= kVgaRows) {
        for (uint32_t r = 1; r < kVgaRows; ++r) {
            for (uint32_t col = 0; col < kVgaCols; ++col) {
                vga[(r - 1) * kVgaCols + col] = vga[r * kVgaCols + col];
            }
        }
        for (uint32_t col = 0; col < kVgaCols; ++col) {
            vga[(kVgaRows - 1) * kVgaCols + col] = 0x0720u;
        }
        g_vga_row = kVgaRows - 1;
    }
}

void vga_update_cursor() {
    const uint16_t pos = static_cast<uint16_t>(g_vga_row * kVgaCols + g_vga_col);
    outb(0x3D4u, 0x0Eu);
    outb(0x3D5u, static_cast<uint8_t>(pos >> 8));
    outb(0x3D4u, 0x0Fu);
    outb(0x3D5u, static_cast<uint8_t>(pos & 0xFFu));
}

void serial_init() {
    outb(kCom1 + 1, 0x00);
    outb(kCom1 + 3, 0x80);
    outb(kCom1 + 0, 0x01);
    outb(kCom1 + 1, 0x00);
    outb(kCom1 + 3, 0x03);
    outb(kCom1 + 2, 0xC7);
    outb(kCom1 + 4, 0x0B);
    auto* vga = reinterpret_cast<volatile uint16_t*>(kVgaTextBase);
    for (uint32_t i = 0; i < kVgaCols * kVgaRows; ++i) vga[i] = 0x0720u;
    g_vga_row = 0;
    g_vga_col = 0;
    vga_update_cursor();
}

void serial_putc_raw(char c) {
    while ((inb(kCom1 + 5) & 0x20) == 0) {}
    outb(kCom1, static_cast<uint8_t>(c));
}

void console_putc(char c) {
    if (c == '\n') serial_putc_raw('\r');
    serial_putc_raw(c);
    vga_putc(c);
    vga_update_cursor();
}

void console_write(const char* str, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (str[i] == '\n') serial_putc_raw('\r');
        serial_putc_raw(str[i]);
        vga_putc(str[i]);
    }
    vga_update_cursor();
}

void console_write_screen(const char* str, size_t len) {
    for (size_t i = 0; i < len; ++i) vga_putc(str[i]);
    vga_update_cursor();
}

struct [[gnu::packed]] GdtEntry {
    uint16_t limit_low;
    uint16_t base_low;
    uint8_t  base_mid;
    uint8_t  access;
    uint8_t  gran;
    uint8_t  base_high;
};

struct [[gnu::packed]] DescriptorPtr {
    uint16_t limit;
    uint32_t base;
};

struct [[gnu::packed]] Tss32 {
    uint32_t prev_tss, esp0, ss0, esp1, ss1, esp2, ss2, cr3;
    uint32_t eip, eflags, eax, ecx, edx, ebx, esp, ebp, esi, edi;
    uint32_t es, cs, ss, ds, fs, gs, ldt;
    uint16_t trap, iomap_base;
};
struct [[gnu::packed]] IoTss32 {
    Tss32   cpu;
    uint8_t iomap[8193];
};

// GDT slots, the same in every CPU's own table.
enum : uint32_t { kGdtTss = 5, kGdtDfTss, kGdtCpuId, kGdtTls, kGdtSlots };

struct TrapFrame;

struct alignas(64) Cpu {
    uint32_t id;
    uint32_t hw_id; // APIC id
    TrapFrame* task;
    hal::TaskContext* ctx;
    hal::AspaceId aspace;        // address space of the current task
    bool sysenter_tf;            // user EFLAGS.TF was set on SYSENTER/SYSCALL entry
    hal::AspaceId loaded_aspace; // address space in CR3
    bool tss_io_open;
    uint64_t clock_checked; // of CycleClock::check()
    hal::x86::MsiVectors msi;
    GdtEntry gdt[kGdtSlots];
    IoTss32 tss;
    // Double faults switch to their own task and stack so a broken kernel stack is reported instead of resetting.
    Tss32 df_tss;
    alignas(16) uint8_t df_stack[8192];
    alignas(16) uint8_t stack[16384]; // secondary boot stack, then trap stack
    uint32_t vm86_host_esp;
    uint32_t vm86_host_cr3;
    alignas(16) uint8_t vm86_stack[4096];
};
hal::PerCpu<Cpu> g_cpu;

// The CPU id is the segment limit of a GDT slot: LSL reads it without memory-mapped I/O.
hal::CpuId current_cpu_id() {
    uint32_t id = 0;
    asm("lsl %1, %0" : "+r"(id) : "r"(kGdtCpuId * 8u) : "cc");
    return id;
}
inline Cpu& this_cpu() { return g_cpu[current_cpu_id()]; }

hal::AcpiInfo g_acpi{};
hal::HpetState g_hpet{};
hal::x86::Lapic g_lapic{};
uint32_t g_lapic_base = 0;
uint32_t g_ioapic_base = 0;
hal::x86::IoApic g_ioapic{};
uint32_t g_bsp_cr4_bits = 0x00000010u;
bool g_has_fxsr = false;
uint64_t g_xsave_mask = 0;
alignas(64) uint8_t g_zero_fpu[sizeof(hal::TaskContext::fpu)]{};
bool g_zero_fpu_ready = false;

inline void write_xcr0(uint64_t val) {
    asm volatile("xsetbv" : : "c"(0u), "a"(static_cast<uint32_t>(val)),
                 "d"(static_cast<uint32_t>(val >> 32)) : "memory");
}

void tss_set_io_bitmap(Cpu& c, bool allow) {
    if (allow == c.tss_io_open) return;
    c.tss_io_open = allow;
    c.tss.cpu.iomap_base = allow
        ? static_cast<uint16_t>(__builtin_offsetof(IoTss32, iomap))
        : static_cast<uint16_t>(sizeof(IoTss32));
}

void set_gdt_entry(GdtEntry& e, uint32_t base, uint32_t limit, uint8_t access, uint8_t gran) {
    e.limit_low = static_cast<uint16_t>(limit & 0xFFFF);
    e.base_low  = static_cast<uint16_t>(base & 0xFFFF);
    e.base_mid  = static_cast<uint8_t>((base >> 16) & 0xFF);
    e.access    = access;
    e.gran      = static_cast<uint8_t>(((limit >> 16) & 0x0F) | (gran & 0xF0));
    e.base_high = static_cast<uint8_t>((base >> 24) & 0xFF);
}

extern uint32_t g_kern_pd[1024];

void df_hex(const char* name, uint32_t v) {
    char b[20];
    size_t n = 0;
    while (*name) b[n++] = *name++;
    b[n++] = '=';
    for (int i = 7; i >= 0; --i) b[n++] = "0123456789abcdef"[(v >> (i * 4)) & 0xFu];
    b[n++] = ' ';
    console_write(b, n);
}

// Entered by the #DF task gate: the faulting context is in the TSS named by the back link.
[[noreturn]] void df_task() {
    const Cpu& me = this_cpu();
    uint32_t cr2;
    asm volatile("mov %%cr2, %0" : "=r"(cr2));
    static constexpr char kHdr[] = "\n[hal] DOUBLE FAULT ";
    console_write(kHdr, sizeof(kHdr) - 1);
    df_hex("cr2", cr2);
    {
        const Tss32& t = me.tss.cpu;
        df_hex("cpu", me.id);
        df_hex("eip", t.eip), df_hex("cs", t.cs), df_hex("eflags", t.eflags), df_hex("cr3", t.cr3);
        console_write("\n", 1);
        df_hex("eax", t.eax), df_hex("ebx", t.ebx), df_hex("ecx", t.ecx), df_hex("edx", t.edx);
        df_hex("esi", t.esi), df_hex("edi", t.edi), df_hex("ebp", t.ebp), df_hex("esp", t.esp);
        df_hex("esp0", t.esp0);
        console_write("\n", 1);
        // Only the identity-mapped kernel image is known to be readable here.
        const uint32_t lo = kPhysMapBase + 0x00100000u, hi = reinterpret_cast<uint32_t>(_kernel_end);
        for (uint32_t i = 0; i < 16u; ++i) {
            const uint32_t a = t.esp + i * 4u;
            if (a < lo || a + 4u > hi) break;
            df_hex("", *reinterpret_cast<const uint32_t*>(a));
        }
        console_write("\n", 1);
    }
    for (;;) asm volatile("cli; hlt");
}

// Per-CPU event log in the 64 KiB after the kernel image; it survives a warm reset of the same image and is
// printed at the next boot, the only trace a triple fault leaves. A deliberate reboot or shutdown clears it.
constexpr uint32_t kCrumbBytes = 0x10000u, kCrumbMagic = 0x6b726e6cu, kCrumbEvents = 48;
enum : uint32_t { kCrumbTrap = 1, kCrumbSwitch, kCrumbDestroy };
struct Crumb {
    uint32_t tsc, kind, a, b;
};
struct CrumbCpu {
    uint32_t magic, pos;
    Crumb ev[kCrumbEvents];
};
constexpr uint32_t kCrumbCpus = kCrumbBytes / sizeof(CrumbCpu);
bool g_crumbs_on = false;

uint32_t crumb_base() { return (virt_to_phys(_kernel_end) + kCrumbBytes - 1u) & ~(kCrumbBytes - 1u); }
// Boot reservation: kernel image, embedded boot modules and the event log
uint32_t reserved_end() { return crumb_base() + kCrumbBytes; }
CrumbCpu* crumbs() { return reinterpret_cast<CrumbCpu*>(phys_ptr(crumb_base())); }

void crumb(uint32_t cpu, uint32_t kind, uint32_t a, uint32_t b) {
    if (!g_crumbs_on || cpu >= kCrumbCpus) return;
    CrumbCpu& c = crumbs()[cpu];
    uint32_t lo, hi;
    asm volatile("rdtsc" : "=a"(lo), "=d"(hi));
    c.ev[c.pos % kCrumbEvents] = Crumb{lo, kind, a, b};
    ++c.pos;
}

void crumbs_clear() {
    for (uint32_t c = 0; c < kCrumbCpus; ++c) crumbs()[c].magic = 0, crumbs()[c].pos = 0;
}

void crumbs_report_and_arm() {
    static constexpr const char* kKind[] = {"?", "trap", "switch", "destroy"};
    for (uint32_t c = 0; c < kCrumbCpus; ++c) {
        const CrumbCpu& cc = crumbs()[c];
        if (cc.magic != kCrumbMagic || !cc.pos) continue;
        static constexpr char kHdr[] = "[hal] events before the last reset: ";
        console_write(kHdr, sizeof(kHdr) - 1);
        df_hex("cpu", c), df_hex("count", cc.pos);
        console_write("\n", 1);
        const uint32_t n = cc.pos < kCrumbEvents ? cc.pos : kCrumbEvents;
        const uint32_t last = cc.ev[(cc.pos - 1u) % kCrumbEvents].tsc;
        for (uint32_t i = cc.pos - n; i < cc.pos; ++i) {
            const Crumb& e = cc.ev[i % kCrumbEvents];
            const char* k = kKind[e.kind < 4u ? e.kind : 0u];
            console_write("  ", 2);
            size_t kl = 0;
            while (k[kl]) ++kl;
            console_write(k, kl);
            console_write(" ", 1);
            df_hex("a", e.a), df_hex("b", e.b), df_hex("dtsc", last - e.tsc);
            console_write("\n", 1);
        }
    }
    for (uint32_t c = 0; c < kCrumbCpus; ++c) crumbs()[c].pos = 0, crumbs()[c].magic = kCrumbMagic;
    g_crumbs_on = true;
}

void init_cpu_record(Cpu& c, uint32_t id, uint32_t hw_id) {
    c.id = id;
    c.hw_id = hw_id;
    c.aspace = hal::kInvalidAspace;
    c.loaded_aspace = 0xFFFFFFFFu;

    c.tss.cpu.ss0 = 0x10;
    c.tss.cpu.esp0 = reinterpret_cast<uint32_t>(&c.stack[sizeof(c.stack)]);
    c.tss.iomap[8192] = 0xFFu;
    auto deny = [&](uint16_t port) { c.tss.iomap[port >> 3] |= static_cast<uint8_t>(1u << (port & 7u)); };
    for (uint16_t p = 0x20; p <= 0x21; ++p) deny(p);   // PIC1
    for (uint16_t p = 0x40; p <= 0x43; ++p) deny(p);   // PIT
    for (uint16_t p = 0x70; p <= 0x71; ++p) deny(p);   // CMOS/RTC
    for (uint16_t p = 0xA0; p <= 0xA1; ++p) deny(p);   // PIC2
    for (uint16_t p = 0xCF8; p <= 0xCFF; ++p) deny(p); // PCI config & reset (0xCF9)
    c.tss.cpu.iomap_base = static_cast<uint16_t>(sizeof(IoTss32));

    c.df_tss.ss0 = c.df_tss.ss = c.df_tss.ds = c.df_tss.es = c.df_tss.fs = c.df_tss.gs = 0x10;
    c.df_tss.cs = 0x08;
    c.df_tss.eip = reinterpret_cast<uint32_t>(&df_task);
    c.df_tss.esp = c.df_tss.esp0 = reinterpret_cast<uint32_t>(&c.df_stack[sizeof(c.df_stack)]);
    c.df_tss.eflags = 0x2u;
    c.df_tss.cr3 = virt_to_phys(&g_kern_pd[0]);
    c.df_tss.iomap_base = static_cast<uint16_t>(sizeof(Tss32));

    set_gdt_entry(c.gdt[1], 0, 0xFFFFF, 0x9A, 0xCF);
    set_gdt_entry(c.gdt[2], 0, 0xFFFFF, 0x92, 0xCF);
    set_gdt_entry(c.gdt[3], 0, 0xFFFFF, 0xFA, 0xCF);
    set_gdt_entry(c.gdt[4], 0, 0xFFFFF, 0xF2, 0xCF);
    set_gdt_entry(c.gdt[kGdtTss], reinterpret_cast<uint32_t>(&c.tss), sizeof(IoTss32) - 1, 0x89, 0x00);
    set_gdt_entry(c.gdt[kGdtDfTss], reinterpret_cast<uint32_t>(&c.df_tss), sizeof(Tss32) - 1, 0x89, 0x00);
    set_gdt_entry(c.gdt[kGdtCpuId], 0, id, 0x90, 0x40);
}

// Loads the calling CPU's own GDT and TSS.
void load_gdt_and_tss(Cpu& c) {
    const DescriptorPtr ptr{sizeof(c.gdt) - 1, reinterpret_cast<uint32_t>(&c.gdt[0])};
    hal_gdt_flush(reinterpret_cast<uint32_t>(&ptr));
    asm volatile("ltr %%ax" : : "a"(static_cast<uint16_t>(kGdtTss * 8u)));
}

alignas(4096) uint32_t g_kern_pd[1024];
struct AspaceRec {
    uint32_t* pd;
    bool io_allowed;
};
hal::AspaceRegistry<AspaceRec> g_aspaces; // no TLB tags: IDs are bounded only by memory

hal::MemMap g_mem{kPhysMapSize, kPhysMapBase};
hal::BootModule g_boot_modules[hal::kMaxBootModules];

bool irq_enable(hal::IrqId irq) {
    if (irq >= hal::x86::g_msi_first_irq) {
        return g_lapic.active(); // Edge-triggered MSI/MSI-X delivered directly to LAPIC
    }
    if (g_ioapic.active()) return g_ioapic.open(irq);
    if (irq >= 16u) return false;
    if (irq < 8) {
        outb(kPic1Data, static_cast<uint8_t>(inb(kPic1Data) & ~(1u << irq)));
    } else {
        outb(kPic1Data, static_cast<uint8_t>(inb(kPic1Data) & ~(1u << 2)));
        outb(kPic2Data, static_cast<uint8_t>(inb(kPic2Data) & ~(1u << (irq - 8))));
    }
    return true;
}

struct [[gnu::packed]] MultibootInfo {
    uint32_t flags, mem_lower, mem_upper, boot_device, cmdline;
    uint32_t mods_count, mods_addr, syms[4], mmap_length, mmap_addr;
    uint32_t drives_length, drives_addr, config_table, boot_loader_name, apm_table;
    uint32_t vbe_control_info, vbe_mode_info;
    uint16_t vbe_mode, vbe_interface_seg, vbe_interface_off, vbe_interface_len;
    uint64_t framebuffer_addr;
    uint32_t framebuffer_pitch, framebuffer_width, framebuffer_height;
    uint8_t  framebuffer_bpp, framebuffer_type;
};

struct [[gnu::packed]] VbeModeInfo {
    uint16_t attributes;
    uint8_t  win_a, win_b;
    uint16_t granularity, win_size, seg_a, seg_b;
    uint32_t win_func_ptr;
    uint16_t pitch;
    uint16_t width, height;
    uint8_t  w_char, y_char, planes, bpp, banks;
    uint8_t  memory_model, bank_size, image_pages, reserved0;
    uint8_t  red_mask, red_pos, green_mask, green_pos, blue_mask, blue_pos;
    uint8_t  rsvd_mask, rsvd_pos, direct_color_attrs;
    uint32_t phys_base_ptr;
    uint32_t offscreen_mem_off;
    uint16_t offscreen_mem_size;
    uint16_t lin_pitch;
};

uint64_t g_vbe_fb_phys = 0;
uint32_t g_vbe_fb_w = 0;
uint32_t g_vbe_fb_h = 0;
uint32_t g_vbe_fb_pitch = 0;
uint32_t g_vbe_fb_bpp = 0;
char g_cmdline[256]{};

struct [[gnu::packed]] MultibootMmapEntry {
    uint32_t size;
    uint64_t addr;
    uint64_t len;
    uint32_t type;
};

uint64_t g_mem_beyond_window = 0;

void discover_multiboot_memory(uint32_t magic, uint32_t mb_addr) {
    g_mem.clear();
    const uint64_t resv_end = reserved_end();

    if (magic == 0x2BADB002U && mb_addr != 0 && phys_ptr(mb_addr) != 0) {
        const auto* mb = reinterpret_cast<const MultibootInfo*>(phys_ptr(mb_addr));
        if ((mb->flags & (1u << 6)) != 0 && mb->mmap_addr != 0 && mb->mmap_length > 0 && phys_ptr(mb->mmap_addr) != 0) {
            uint32_t off = 0;
            while (off < mb->mmap_length) {
                const auto* e = reinterpret_cast<const MultibootMmapEntry*>(phys_ptr(mb->mmap_addr + off));
                if (e->type == 1 && e->len > 0) {
                    uint64_t end = e->addr + e->len;
                    if (end > kPhysMapSize) {
                        g_mem_beyond_window += end - (e->addr > kPhysMapSize ? e->addr : kPhysMapSize);
                        end = kPhysMapSize; // Clamp to 896 MiB Ring-0 direct-map window
                    }
                    if (end > resv_end) {
                        uint64_t base = e->addr < resv_end ? resv_end : e->addr;
                        g_mem.add(base, end - base);
                    }
                }
                off += e->size + sizeof(e->size);
            }
        }
        if ((mb->flags & (1u << 2)) != 0 && mb->cmdline != 0 && phys_ptr(mb->cmdline) != 0) {
            const auto* src = reinterpret_cast<const char*>(phys_ptr(mb->cmdline));
            size_t i = 0;
            while (i + 1 < sizeof(g_cmdline) && src[i] != '\0') {
                g_cmdline[i] = src[i];
                ++i;
            }
            g_cmdline[i] = '\0';
        }
        if ((mb->flags & (1u << 12)) != 0 && mb->framebuffer_type == 1u &&
            mb->framebuffer_addr != 0 && mb->framebuffer_addr < 0x100000000ULL &&
            mb->framebuffer_bpp == 32u && mb->framebuffer_width > 0 && mb->framebuffer_height > 0 &&
            mb->framebuffer_pitch >= mb->framebuffer_width * 4u) {
            g_vbe_fb_phys  = mb->framebuffer_addr;
            g_vbe_fb_w     = mb->framebuffer_width;
            g_vbe_fb_h     = mb->framebuffer_height;
            g_vbe_fb_pitch = mb->framebuffer_pitch;
            g_vbe_fb_bpp   = mb->framebuffer_bpp;
        } else if ((mb->flags & (1u << 11)) != 0 && mb->vbe_mode_info != 0 && phys_ptr(mb->vbe_mode_info) != 0) {
            const auto* vmi = reinterpret_cast<const VbeModeInfo*>(phys_ptr(mb->vbe_mode_info));
            const uint32_t pitch = (vmi->lin_pitch != 0) ? vmi->lin_pitch : vmi->pitch;
            if ((vmi->attributes & 0x80u) != 0 && vmi->bpp == 32u && vmi->phys_base_ptr != 0 &&
                vmi->width > 0 && vmi->height > 0 && pitch >= static_cast<uint32_t>(vmi->width) * 4u) {
                g_vbe_fb_phys  = static_cast<uint64_t>(vmi->phys_base_ptr);
                g_vbe_fb_w     = vmi->width;
                g_vbe_fb_h     = vmi->height;
                g_vbe_fb_pitch = pitch;
                g_vbe_fb_bpp   = vmi->bpp;
            }
        }
    }

    if (g_mem.count() == 0) {
        g_mem.add(resv_end, 64 * 1024 * 1024);
    }
}

const hal::KernelCallbacks* g_callbacks = nullptr;
constexpr size_t kApicPdeIdx = 0xFEC00000u >> 22; // PDE 1019: [0xFEC00000..0xFEFFFFFF] (IOAPIC + LAPIC)
constexpr size_t kEcamPdeIdx = kEcamWinVa >> 22;
constexpr size_t kVdsoPdeIdx = 0xFF000000u >> 22; // PDE 1020: [0xFF000000..0xFF000FFF] (1-page read/exec vDSO)
alignas(4096) uint32_t g_vdso_pt[1024]{};
alignas(4096) uint8_t  g_vdso_page[4096]{};
enum class FastSyscall : uint8_t { kInt80 = 0, kSysenter, kAmdSyscall };
FastSyscall g_fast_syscall = FastSyscall::kInt80;
bool g_pat_wc = false;
hal::x86::MtrrState g_mtrr{};

// IA32_PAT: power-on layout (WB, WT, UC-, UC) x2 with entry 1 changed to WC; same value on every CPU.
void init_pat() {
    uint32_t eax = 1, ebx = 0, ecx = 0, edx = 0;
    asm volatile("cpuid" : "+a"(eax), "=b"(ebx), "=c"(ecx), "=d"(edx));
    if ((edx & (1u << 16)) == 0) return;
    asm volatile("wrmsr" : : "c"(0x277u), "a"(0x00070106u), "d"(0x00070406u));
    asm volatile("wbinvd" ::: "memory");
    g_pat_wc = true;
}

void init_paging_pse() {
    constexpr uint32_t kPdePresent = 1u << 0;
    constexpr uint32_t kPdeRw      = 1u << 1;
    constexpr uint32_t kPdePcd     = 1u << 4;
    constexpr uint32_t kPdePs4M    = 1u << 7;
    constexpr uint32_t kPdeGlobal  = 1u << 8;

    // Probe CPUID.01H:EDX[13] (PGE) so kernel 4 MiB pages stay pinned across CR3 switches.
    uint32_t eax = 1, ebx = 0, ecx = 0, edx = 0;
    asm volatile("cpuid" : "+a"(eax), "=b"(ebx), "=c"(ecx), "=d"(edx));
    const bool has_pge = (edx & (1u << 13)) != 0;
    const uint32_t gbit = has_pge ? kPdeGlobal : 0u;

    // Map [0xC0000000, 0xF8000000) -> [0, 896 MiB) as Ring-0-only 4 MiB PSE+Global pages.
    for (uint32_t i = 0; i < 1024; ++i) g_kern_pd[i] = 0;
    for (uint32_t i = 0; i < (kPhysMapSize >> 22); ++i) {
        g_kern_pd[(kPhysMapBase >> 22) + i] = (i * 0x00400000u) | kPdePresent | kPdeRw | kPdePs4M | gbit;
    }
    // Map [0xFEC00000, 0xFF000000) uncacheable (PCD) for IOAPIC (0xFEC00000) & LAPIC (0xFEE00000).
    // Map 1-page read/exec-only vDSO at 0xFF000000 (PD[1020]) shared across all user address spaces.
    g_vdso_page[0] = 0xCDu; g_vdso_page[1] = 0x80u; g_vdso_page[2] = 0xC3u; // default: int $0x80; ret
    g_vdso_pt[0] = virt_to_phys(&g_vdso_page[0]) | kPdePresent | (1u << 2); // Present | User (RO/X)
    g_kern_pd[kVdsoPdeIdx] = virt_to_phys(&g_vdso_pt[0]) | kPdePresent | (1u << 2);

    g_kern_pd[kApicPdeIdx] = 0xFEC00000u | kPdePresent | kPdeRw | kPdePcd | kPdePs4M | gbit;

    const uint32_t pd_phys = virt_to_phys(&g_kern_pd[0]);
    uint32_t cr4_bits = has_pge ? 0x00000090u : 0x00000010u; // PSE | (PGE)
    uint32_t max_leaf = 0, lb = 0, lc = 0, ld = 0;
    asm volatile("cpuid" : "+a"(max_leaf), "=b"(lb), "=c"(lc), "=d"(ld));
    if (max_leaf >= 7u) {
        uint32_t a7 = 7u, b7 = 0, c7 = 0, d7 = 0;
        asm volatile("cpuid" : "+a"(a7), "=b"(b7), "+c"(c7), "=d"(d7));
        if (b7 & (1u << 7))  cr4_bits |= (1u << 20); // SMEP
        if (b7 & (1u << 20)) cr4_bits |= (1u << 21); // SMAP
    }
    bool has_xsave = false;
    if (max_leaf >= 1u) {
        uint32_t a1 = 1u, b1 = 0, c1 = 0, d1 = 0;
        asm volatile("cpuid" : "+a"(a1), "=b"(b1), "=c"(c1), "=d"(d1));
        if ((d1 & (1u << 24)) && (d1 & (1u << 25))) { // FXSR + SSE
            g_has_fxsr = true;
            cr4_bits |= (1u << 9) | (1u << 10); // CR4.OSFXSR | OSXMMEXCPT
            has_xsave = (c1 & (1u << 26)) != 0;
        }
    }
    if (has_xsave && max_leaf >= 0xDu) {
        cr4_bits |= (1u << 18); // CR4.OSXSAVE
    }
    g_bsp_cr4_bits = cr4_bits;
    asm volatile(
        "mov %0, %%cr3\n"
        "mov %%cr4, %%eax\n"
        "or %1, %%eax\n"
        "mov %%eax, %%cr4\n"
        "mov %%cr0, %%eax\n"
        "and $0xFFFFFFF3, %%eax\n"
        "or $0x80010022, %%eax\n"
        "mov %%eax, %%cr0\n"
        "fninit\n"
        : : "r"(pd_phys), "r"(cr4_bits) : "eax", "memory");
    if (cr4_bits & (1u << 18)) {
        uint32_t ad = 0xDu, bd = 0, cd = 0, dd = 0;
        asm volatile("cpuid" : "+a"(ad), "=b"(bd), "+c"(cd), "+d"(dd));
        uint64_t want = 0x3ULL; // x87 | SSE
        if (ad & (1u << 2)) want |= (1ULL << 2); // AVX (YMM0..7)
        auto try_xcr0 = [](uint64_t mask) -> bool {
            write_xcr0(mask);
            uint32_t a = 0xDu, b = 0, c = 0, d = 0;
            asm volatile("cpuid" : "+a"(a), "=b"(b), "+c"(c), "+d"(d));
            return b <= sizeof(hal::TaskContext::fpu);
        };
        if (!try_xcr0(want)) {
            want = 0x3ULL;
            if (!try_xcr0(want)) want = 0;
        }
        g_xsave_mask = want;
        if (!g_xsave_mask) {
            cr4_bits &= ~(1u << 18);
            g_bsp_cr4_bits = cr4_bits;
            asm volatile("mov %%cr4, %%eax\n and $0xFFFBFFFF, %%eax\n mov %%eax, %%cr4\n" ::: "eax", "memory");
        }
    }
    g_cpu[0].loaded_aspace = 0;
    init_pat();
}

hal::AspaceId aspace_create() {
    if (!g_callbacks || !g_callbacks->alloc_pt_page) return hal::kInvalidAspace;
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace) return id;
    const hal::PhysAddr pd_pa = g_callbacks->alloc_pt_page();
    if (pd_pa == 0 || !phys_ptr(pd_pa)) {
        if (pd_pa && g_callbacks->free_pt_page) g_callbacks->free_pt_page(pd_pa);
        g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    auto* pd = reinterpret_cast<uint32_t*>(phys_ptr(pd_pa));
    for (size_t i = 0; i < 768; ++i) pd[i] = 0;
    for (size_t i = 768; i < 1024; ++i) pd[i] = g_kern_pd[i];
    g_aspaces.get(id)->pd = pd;
    return id;
}

void aspace_destroy(hal::AspaceId aspace) {
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return;
    Cpu& me = this_cpu();
    crumb(me.id, kCrumbDestroy, aspace, reinterpret_cast<uint32_t>(r->pd));
    if (me.loaded_aspace == aspace) {
        me.loaded_aspace = 0;
        const uint32_t cr3 = virt_to_phys(&g_kern_pd[0]);
        asm volatile("mov %0, %%cr3" : : "r"(cr3) : "memory");
    }
    uint32_t* pd = r->pd;
    if (pd && g_callbacks && g_callbacks->free_pt_page) {
        for (size_t i = 0; i < 768; ++i) {
            if ((pd[i] & 1u) != 0u) {
                g_callbacks->free_pt_page(static_cast<hal::PhysAddr>(pd[i] & ~0xFFFu));
                pd[i] = 0;
            }
        }
        g_callbacks->free_pt_page(static_cast<hal::PhysAddr>(virt_to_phys(pd)));
    }
    for (uint32_t c = 0; c < g_cpu.count(); ++c) {
        if (g_cpu[c].loaded_aspace == aspace) g_cpu[c].loaded_aspace = 0xFFFFFFFFu;
    }
    g_aspaces.release(aspace);
}

bool aspace_map_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    if ((va & 0xFFF) != 0 || (pa & 0xFFF) != 0 || pa >= 0x100000000ULL) return false;
    if (va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return false;
    const AspaceRec* r = g_aspaces.get(aspace);
    uint32_t* pd = r ? r->pd : nullptr;
    if (!pd) return false;

    const size_t pd_idx = static_cast<size_t>(va >> 22);
    const size_t pt_idx = static_cast<size_t>((va >> 12) & 0x3FFu);
    uint32_t* pt = nullptr;
    if ((pd[pd_idx] & 1u) != 0u) {
        pt = reinterpret_cast<uint32_t*>(phys_ptr(pd[pd_idx] & ~0xFFFu));
    } else {
        if (flags == 0) return true;
        if (!g_callbacks || !g_callbacks->alloc_pt_page) return false;
        const hal::PhysAddr pt_pa = g_callbacks->alloc_pt_page();
        if (pt_pa == 0 || !phys_ptr(pt_pa)) return false;
        pt = reinterpret_cast<uint32_t*>(phys_ptr(pt_pa));
        for (size_t i = 0; i < 1024; ++i) pt[i] = 0;
        pd[pd_idx] = static_cast<uint32_t>(pt_pa) | (1u << 0) | (1u << 1) | (1u << 2);
    }

    if (flags == 0) {
        pt[pt_idx] = 0;
        if (this_cpu().loaded_aspace == aspace) {
            asm volatile("invlpg (%0)" : : "r"(va) : "memory");
        }
        return true;
    }

    uint32_t pte = static_cast<uint32_t>(pa) | (1u << 0) | (1u << 2); // Present | User
    if (flags & hal::kMapWrite) pte |= (1u << 1);
    if (flags & hal::kMapDevice) {
        // PAT index 1 (PWT) is WC after init_pat(); without PAT use MTRR WC (WB in PTE) if covered, else PCD (UC-).
        if ((flags & hal::kMapWriteCombine) && g_pat_wc) {
            pte |= (1u << 3);
        } else if ((flags & hal::kMapWriteCombine) && g_mtrr.covers_wc(pa)) {
            // Leave PWT=0, PCD=0 (WB) so hardware MTRR WC applies.
        } else {
            pte |= (1u << 4);
        }
    }

    pt[pt_idx] = pte;
    if (this_cpu().loaded_aspace == aspace) {
        asm volatile("invlpg (%0)" : : "r"(va) : "memory");
    }
    return true;
}

bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    if ((va & 0xFFF) != 0) return false;
    if (va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return false;
    const AspaceRec* r = g_aspaces.get(aspace);
    const uint32_t* pd = r ? r->pd : nullptr;
    if (!pd) return false;
    const uint32_t pde = pd[va >> 22];
    if ((pde & 1u) == 0u) return false;
    const auto* pt = reinterpret_cast<const uint32_t*>(phys_ptr(pde & ~0xFFFu));
    const uint32_t pte = pt[(va >> 12) & 0x3FFu];
    if ((pte & 1u) == 0u) return false;
    const hal::PhysAddr pa = static_cast<hal::PhysAddr>(pte & ~0xFFFu);
    if (out_pa) *out_pa = pa;
    if (out_flags) {
        uint32_t f = hal::kMapRead | hal::kMapExec;
        if (pte & (1u << 1)) f |= hal::kMapWrite;
        if (pte & (1u << 4)) f |= hal::kMapDevice;
        else if (pte & (1u << 3)) f |= hal::kMapDevice | hal::kMapWriteCombine;
        else if (g_mtrr.covers_wc(pa)) f |= hal::kMapDevice | hal::kMapWriteCombine;
        *out_flags = f;
    }
    return true;
}

void aspace_switch(hal::AspaceId aspace) {
    Cpu& me = this_cpu();
    if (me.loaded_aspace == aspace) return;
    me.loaded_aspace = aspace;
    uint32_t cr3 = virt_to_phys(&g_kern_pd[0]);
    if (const AspaceRec* r = g_aspaces.get(aspace); r && r->pd) cr3 = virt_to_phys(r->pd);
    crumb(me.id, kCrumbSwitch, aspace, cr3);
    asm volatile("mov %0, %%cr3" : : "r"(cr3) : "memory");
}

inline void fast_copy(void* dst, const void* src, size_t len) {
    using u32_u = uint32_t __attribute__((aligned(1), may_alias));
    auto* d = static_cast<uint8_t*>(dst);
    const auto* s = static_cast<const uint8_t*>(src);
    while (len >= 4) {
        *reinterpret_cast<u32_u*>(d) = *reinterpret_cast<const u32_u*>(s);
        d += 4;
        s += 4;
        len -= 4;
    }
    while (len-- > 0) *d++ = *s++;
}

inline void fast_zero(void* dst, size_t len) {
    using u32_u = uint32_t __attribute__((aligned(1), may_alias));
    auto* d = static_cast<uint8_t*>(dst);
    while (len >= 4) {
        *reinterpret_cast<u32_u*>(d) = 0;
        d += 4;
        len -= 4;
    }
    while (len-- > 0) *d++ = 0;
}

void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    fast_copy(reinterpret_cast<void*>(phys_ptr(pa)), src, len);
}

void phys_zero(hal::PhysAddr pa, size_t len) {
    fast_zero(reinterpret_cast<void*>(phys_ptr(pa)), len);
}

struct [[gnu::packed]] IdtEntry {
    uint16_t offset_low;
    uint16_t selector;
    uint8_t  zero;
    uint8_t  type_attr;
    uint16_t offset_high;
};

IdtEntry g_idt[256];
DescriptorPtr g_idt_ptr{};

void set_idt_gate(uint8_t vec, void (*handler)(), uint8_t type_attr) {
    const uint32_t addr = reinterpret_cast<uint32_t>(handler);
    g_idt[vec].offset_low  = static_cast<uint16_t>(addr & 0xFFFF);
    g_idt[vec].selector    = 0x08;
    g_idt[vec].zero        = 0;
    g_idt[vec].type_attr   = type_attr;
    g_idt[vec].offset_high = static_cast<uint16_t>((addr >> 16) & 0xFFFF);
}

void init_machine_check(uint32_t cpu) {
    if (!hal::x86::mca_init(console_putc, cpu)) return;
    uint32_t cr4 = 0;
    asm volatile("mov %%cr4, %0" : "=r"(cr4));
    asm volatile("mov %0, %%cr4" : : "r"(cr4 | static_cast<uint32_t>(hal::x86::kCr4Mce)) : "memory");
}

void init_idt_and_pic() {
    for (uint32_t v = 0; v < 32; ++v)
        set_idt_gate(static_cast<uint8_t>(v), reinterpret_cast<void (*)()>(reinterpret_cast<uintptr_t>(hal_exception_entries + v * 16u)), v == 3 ? 0xEE : 0x8E);
    g_idt[8] = IdtEntry{0, static_cast<uint16_t>(kGdtDfTss * 8u), 0, 0x85, 0}; // task gate
    for (uint32_t v = 0x20; v <= hal::x86::kMsiLastVector; ++v) {
        set_idt_gate(static_cast<uint8_t>(v), reinterpret_cast<void (*)()>(reinterpret_cast<uintptr_t>(hal_vector_entries + (v - 0x20) * 16u)), 0x8E);
    }
    set_idt_gate(0x80, hal_syscall_entry, 0xEE);
    set_idt_gate(0xF0, hal_ipi_entry, 0x8E);
    set_idt_gate(0xF1, hal_lapic_timer_entry, 0x8E);
    set_idt_gate(0xFF, hal_spurious_entry, 0x8E);

    g_idt_ptr.limit = sizeof(g_idt) - 1;
    g_idt_ptr.base = reinterpret_cast<uint32_t>(&g_idt[0]);
    asm volatile("lidt %0" : : "m"(g_idt_ptr));

    outb(kPic1Cmd, 0x11); io_wait();
    outb(kPic2Cmd, 0x11); io_wait();
    outb(kPic1Data, 0x20); io_wait();
    outb(kPic2Data, 0x28); io_wait();
    outb(kPic1Data, 0x04); io_wait();
    outb(kPic2Data, 0x02); io_wait();
    outb(kPic1Data, 0x01); io_wait();
    outb(kPic2Data, 0x01); io_wait();
    outb(kPic1Data, 0xFE);
    outb(kPic2Data, 0xFF);
}

uint64_t g_pit_ticks = 0;
uint16_t g_pit_last = 0; // channel 0 count when g_pit_ticks was last updated
bool g_pit_armed = false;
hal::PmTimerState g_pm_timer{};
hal::x86::LapicTimer g_lapic_timer;
hal::x86::TscAndRef g_clock_hw{g_hpet, g_pm_timer, hal::x86::TscReadMode::kRdtsc};
hal::x86::TscRefClock g_clock{g_clock_hw};

bool ref_active() { return g_hpet.active || g_pm_timer.active; }
uint64_t ref_freq_hz() { return g_hpet.active ? g_hpet.freq_hz : g_pm_timer.active ? hal::PmTimerState::kFreqHz : kPitBaseHz; }

void vdso_publish_clock(uint32_t mult, uint32_t shift, uint64_t cycles, uint64_t ticks) {
    static_assert(abi::kX86VdsoClockOffset + sizeof(abi::VdsoClockData) <= 4096u);
    auto* v = reinterpret_cast<abi::VdsoClockData*>(&g_vdso_page[abi::kX86VdsoClockOffset]);
    const uint32_t freq_hz = static_cast<uint32_t>(ref_freq_hz());
    uint32_t mode = 0u, ns_mult = 0u, ns_shift = 0u, base_nsec = 0u;
    uint64_t base_sec = 0u;
    if (mult != 0u && freq_hz != 0u) {
        uint64_t q = (static_cast<uint64_t>(mult) * 1000000000ULL) / freq_hz;
        ns_shift = shift;
        while (q >= (1ULL << 32) && ns_shift > 0u) {
            q >>= 1;
            --ns_shift;
        }
        while (q != 0ULL && q < (1ULL << 31) && ns_shift < 63u) {
            q <<= 1;
            ++ns_shift;
        }
        if (q != 0ULL && q < (1ULL << 32)) {
            ns_mult = static_cast<uint32_t>(q);
            base_sec = ticks / freq_hz;
            const uint64_t rem = ticks % freq_hz;
            const uint64_t bus = (rem * 1000000ULL) / freq_hz;
            const uint64_t rem_us = (rem * 1000000ULL) % freq_hz;
            base_nsec = static_cast<uint32_t>(bus * 1000ULL + (rem_us * 1000ULL) / freq_hz);
            switch (g_clock_hw.read_mode) {
            case hal::x86::TscReadMode::kRdtscp:      mode = static_cast<uint32_t>(abi::VdsoTscMode::kRdtscp); break;
            case hal::x86::TscReadMode::kLfenceRdtsc: mode = static_cast<uint32_t>(abi::VdsoTscMode::kLfenceRdtsc); break;
            default:                                  mode = static_cast<uint32_t>(abi::VdsoTscMode::kRdtsc); break;
            }
        }
    }
    const uint32_t s = __atomic_load_n(&v->seq, __ATOMIC_RELAXED);
    __atomic_store_n(&v->seq, s + 1u, __ATOMIC_RELEASE);
    v->tsc_mode = mode;
    v->ns_mult = ns_mult;
    v->ns_shift = ns_shift;
    v->base_nsec = base_nsec;
    v->base_cycles = cycles;
    v->base_sec = base_sec;
    __atomic_store_n(&v->magic, abi::kVdsoClockMagic, __ATOMIC_RELEASE);
    __atomic_store_n(&v->seq, s + 2u, __ATOMIC_RELEASE);
}

uint32_t g_vdso_boot_mult = 0u;
uint32_t g_vdso_boot_shift = 0u;

// On UP non-invariant-TSC systems (e.g. K6-2+/K6-III+), keep pmtimer/hpet as the kernel clocksource
// while publishing a rescalable vDSO TSC window anchored to it.
void init_up_vdso_tsc() {
    if (g_cpu.count() != 1u || !ref_active() || hal::cmdline_has(g_cmdline, "notsc")) return;
    const hal::x86::CpuIdent id = hal::x86::identify(hal::x86::native_source());
    if ((id.leaf1_edx & (1u << 4)) == 0u) return;
    const uint32_t target_ticks = static_cast<uint32_t>(ref_freq_hz() / 100u); // ~10 ms
    const uint64_t t0 = g_clock_hw.reference();
    const uint64_t c0 = g_clock_hw.cycles();
    uint64_t t1 = t0;
    while (t1 - t0 < target_ticks) t1 = g_clock_hw.reference();
    const uint64_t c1 = g_clock_hw.cycles();
    const uint64_t dt = t1 - t0;
    const uint64_t dc = c1 - c0;
    if (dt == 0u || dc == 0u || dc > 0xFFFFFFFFULL) return;
    uint32_t shift = 32u;
    while (shift > 0u && (dt >> (63u - shift)) != 0u) --shift;
    uint64_t q = (dt << shift) / dc;
    while (q >= (1ULL << 32) && shift > 0u) { q >>= 1; --shift; }
    while (q != 0ULL && q < (1ULL << 31) && shift < 63u) { q <<= 1; ++shift; }
    if (q == 0ULL || q >= (1ULL << 32)) return;
    g_vdso_boot_mult = static_cast<uint32_t>(q);
    g_vdso_boot_shift = shift;
    vdso_publish_clock(g_vdso_boot_mult, g_vdso_boot_shift, c1, t1);
}

void clock_rescale(uint32_t new_mhz, uint32_t nominal_mhz) {
    if (g_vdso_boot_mult == 0u || g_cpu.count() != 1u) return;
    if (new_mhz == 0u || nominal_mhz == 0u) {
        vdso_publish_clock(0u, 0u, 0u, 0u);
        return;
    }
    uint64_t q = (static_cast<uint64_t>(g_vdso_boot_mult) * nominal_mhz) / new_mhz;
    uint32_t shift = g_vdso_boot_shift;
    while (q >= (1ULL << 32) && shift > 0u) { q >>= 1; --shift; }
    while (q != 0ULL && q < (1ULL << 31) && shift < 63u) { q <<= 1; ++shift; }
    if (q == 0ULL || q >= (1ULL << 32)) {
        vdso_publish_clock(0u, 0u, 0u, 0u);
        return;
    }
    uint32_t eflags = 0;
    asm volatile("pushfl; popl %0; cli" : "=r"(eflags) :: "memory");
    const uint64_t ticks = g_clock_hw.reference();
    const uint64_t cycles = g_clock_hw.cycles();
    vdso_publish_clock(static_cast<uint32_t>(q), shift, cycles, ticks);
    asm volatile("pushl %0; popfl" :: "r"(eflags) : "memory", "cc");
}

void init_hpet() {
    if (g_acpi.hpet_base >= 0xFEC00000ULL && g_acpi.hpet_base <= 0xFEFFF000ULL) {
        (void)hal::hpet_init(g_acpi.hpet_base, g_hpet);
    }
}

void init_pm_timer() {
    if (!g_hpet.active && g_acpi.pm_tmr_port != 0u) {
        (void)hal::pm_timer_init(g_acpi.pm_tmr_port, g_acpi.pm_tmr_32bit, g_pm_timer);
    }
}

// Channel 0 keeps counting down after its interrupt, so this also covers the time until the interrupt is handled.
void pit_update() {
    if (!g_pit_armed) return;
    outb(kPitCmd, 0x00); // latch channel 0
    const uint8_t lo = inb(kPitCh0);
    const uint16_t count = static_cast<uint16_t>(lo | (inb(kPitCh0) << 8));
    g_pit_ticks += static_cast<uint16_t>(g_pit_last - count);
    g_pit_last = count;
}

uint64_t timer_now() {
    if (ref_active()) return g_clock.now();
    if (current_cpu_id() == 0) pit_update();
    return g_pit_ticks;
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    if (g_lapic_timer.active() && (g_hpet.active || current_cpu_id() != 0)) {
        g_lapic_timer.set(deadline_ticks > now ? deadline_ticks - now : 1ULL);
        return;
    }
    uint32_t pit_delta = 1u;
    if (g_hpet.active) {
        const uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : 1ULL;
        pit_delta = hal::hpet_delta_to_pit(delta, g_hpet);
    } else if (g_pm_timer.active) {
        const uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : 1ULL;
        pit_delta = hal::pm_timer_delta_to_pit(delta);
    } else {
        uint64_t delta = (deadline_ticks > g_pit_ticks) ? (deadline_ticks - g_pit_ticks) : 1ULL;
        if (delta > 65535ULL) delta = 65535ULL;
        pit_delta = static_cast<uint32_t>(delta);
    }
    g_pit_last = static_cast<uint16_t>(pit_delta);
    g_pit_armed = true;
    outb(kPitCmd, 0x30);
    outb(kPitCh0, static_cast<uint8_t>(pit_delta & 0xFFu));
    outb(kPitCh0, static_cast<uint8_t>((pit_delta >> 8) & 0xFFu));
}

// Channel 0 counts down once more and then stays quiet, whatever the firmware left running.
void pit_stop() {
    outb(kPitCmd, 0x30);
    outb(kPitCh0, 0);
    outb(kPitCh0, 0);
}

uint8_t cmos_read(uint8_t reg) {
    outb(0x70, reg);
    return inb(0x71);
}

uint64_t rtc_read_epoch() {
    // MC146818 PC CMOS RTC via I/O ports 0x70/0x71.
    while ((cmos_read(0x0A) & 0x80u) != 0) {}
    uint8_t sec   = cmos_read(0x00), min   = cmos_read(0x02), hour  = cmos_read(0x04);
    uint8_t day   = cmos_read(0x07), month = cmos_read(0x08), year  = cmos_read(0x09);
    const uint8_t reg_b = cmos_read(0x0B);
    if ((reg_b & 0x04u) == 0) {
        sec   = hal::bcd_to_bin(sec);
        min   = hal::bcd_to_bin(min);
        hour  = hal::bcd_to_bin(hour & 0x7Fu);
        day   = hal::bcd_to_bin(day);
        month = hal::bcd_to_bin(month);
        year  = hal::bcd_to_bin(year);
    }
    return hal::ymd_to_epoch(2000u + year, month, day, hour, min, sec);
}

void register_callbacks(const hal::KernelCallbacks* callbacks) {
    g_callbacks = callbacks;
    g_aspaces.init(callbacks, phys_ptr, 0);
}

bool user_range_valid(hal::VirtAddr addr, size_t len) {
    const uintptr_t end = kUserVirtBase + kUserVirtSize;
    return addr >= kUserVirtBase && addr <= end && len <= end - addr;
}

bool translate_user_page(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    const hal::AspaceId loaded = this_cpu().loaded_aspace;
    const AspaceRec* r = g_aspaces.get(loaded);
    if (!r || !r->pd) return false;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint32_t pde = r->pd[va >> 22];
    if ((pde & ((1u << 0) | (1u << 2))) != ((1u << 0) | (1u << 2))) return false;
    const auto* pt = reinterpret_cast<const uint32_t*>(phys_ptr(pde & ~0xFFFu));
    const uint32_t pte = pt[(va >> 12) & 0x3FFu];
    if ((pte & ((1u << 0) | (1u << 2))) != ((1u << 0) | (1u << 2))) return false;
    if ((pte & ((1u << 4) | (1u << 3))) != 0) return false; // Reject PCD/PWT (device MMIO) pages
    if (write && (pte & (1u << 1)) == 0) return false;
    const hal::PhysAddr pa = (pte & ~0xFFFu) | (va & 0xFFFu);
    if (pa >= kPhysMapSize) return false;
    *out_pa = pa;
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src_user, size_t len) {
    if (!user_range_valid(src_user, len)) return false;
    auto* d = static_cast<uint8_t*>(dst);
    size_t done = 0;
    while (done < len) {
        const hal::VirtAddr va = src_user + done;
        hal::PhysAddr pa = 0;
        if (!translate_user_page(va, false, &pa)) return false;
        size_t chunk = 4096u - static_cast<size_t>(va & 0xFFFu);
        if (chunk > len - done) chunk = len - done;
        fast_copy(d + done, reinterpret_cast<const void*>(phys_ptr(pa)), chunk);
        done += chunk;
    }
    return true;
}

bool copy_to_user(hal::VirtAddr dst_user, const void* src, size_t len) {
    if (!user_range_valid(dst_user, len)) return false;
    const auto* s = static_cast<const uint8_t*>(src);
    size_t done = 0;
    while (done < len) {
        const hal::VirtAddr va = dst_user + done;
        hal::PhysAddr pa = 0;
        if (!translate_user_page(va, true, &pa)) return false;
        size_t chunk = 4096u - static_cast<size_t>(va & 0xFFFu);
        if (chunk > len - done) chunk = len - done;
        fast_copy(reinterpret_cast<void*>(phys_ptr(pa)), s + done, chunk);
        done += chunk;
    }
    return true;
}

struct TrapFrame {
    uint32_t gs, fs, es, ds;
    uint32_t edi, esi, ebp, esp_dummy, ebx, edx, ecx, eax;
    uint32_t vector, error_code;
    uint32_t eip, cs, eflags, user_esp, user_ss;
};

static_assert(sizeof(TrapFrame) == 76, "TrapFrame size must match hal_resume_user_frame_asm");
static_assert(sizeof(TrapFrame) <= sizeof(hal::TaskContext), "TaskContext too small");

// Saved user registers in report order for kernel fault logs.
constexpr uint32_t kFlagTf = 1u << 8;

constexpr hal::RegDesc kCtxRegs[] = {
    {"eip", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, eip)), 4, hal::RegRole::kPc},
    {"esp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, user_esp)), 4, hal::RegRole::kSp},
    {"ebp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, ebp)), 4, hal::RegRole::kFp},
    {"eax", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, eax)), 4, hal::RegRole::kGp},
    {"ebx", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, ebx)), 4, hal::RegRole::kGp},
    {"ecx", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, ecx)), 4, hal::RegRole::kGp},
    {"edx", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, edx)), 4, hal::RegRole::kGp},
    {"esi", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, esi)), 4, hal::RegRole::kGp},
    {"edi", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, edi)), 4, hal::RegRole::kGp},
    {"eflags", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, eflags)), 4, hal::RegRole::kStatus, 0xCD5},
    {"err", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, error_code)), 4, hal::RegRole::kStatus, 0},
};
bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, out);
}
bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, value);
}

void ctx_set_step(hal::TaskContext* ctx, bool on) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx);
    f->eflags = on ? f->eflags | kFlagTf : f->eflags & ~kFlagTf;
    ctx->step = on;
}

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx->storage);
    auto* bytes = reinterpret_cast<uint8_t*>(f);
    for (size_t i = 0; i < sizeof(TrapFrame); ++i) bytes[i] = 0;
    ctx->fpu_valid = 0;
    ctx->tls = 0;
    uint32_t stack_frame[2] = {0, static_cast<uint32_t>(arg0)};
    const uint32_t sp = static_cast<uint32_t>(user_sp) - sizeof(stack_frame);
    copy_to_user(sp, stack_frame, sizeof(stack_frame));

    f->gs = 0x23; f->fs = 0x23; f->es = 0x23; f->ds = 0x23;
    f->eip = static_cast<uint32_t>(entry);
    f->cs = 0x1B;
    f->eflags = 0x00000202;
    f->user_esp = sp;
    f->user_ss = 0x23;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame*>(ctx)->eax;
}

void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame*>(ctx)->eax = value;
}

void task_grant_io(hal::TaskContext* /*ctx*/) {
    // H7: keep IOPL=0 (no cli/sti or PCI 0xCF8/0xCF9); grant device ports via TSS I/O bitmap.
    Cpu& me = this_cpu();
    const hal::AspaceId as = me.aspace;
    if (AspaceRec* r = g_aspaces.get(as)) {
        r->io_allowed = true;
        tss_set_io_bitmap(me, true);
    }
}

void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || this_cpu().ctx != ctx) return;
    if (g_xsave_mask) {
        if (!ctx->fpu_valid) {
            for (size_t i = 512; i < 576; ++i) ctx->fpu[i] = 0;
        }
        const uint32_t lo = static_cast<uint32_t>(g_xsave_mask);
        const uint32_t hi = static_cast<uint32_t>(g_xsave_mask >> 32);
        asm volatile("xsave %0" : "=m"(*ctx->fpu) : "a"(lo), "d"(hi) : "memory");
    } else if (g_has_fxsr) {
        asm volatile("fxsave %0" : "=m"(*ctx->fpu) :: "memory");
    } else {
        asm volatile("fnsave %0; frstor %0" : "=m"(*ctx->fpu) :: "memory");
    }
    ctx->fpu_valid = 1;
}

void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || this_cpu().ctx != ctx) return;
    if (g_xsave_mask) {
        const uint8_t* src = ctx->fpu_valid ? ctx->fpu : g_zero_fpu;
        const uint32_t lo = static_cast<uint32_t>(g_xsave_mask);
        const uint32_t hi = static_cast<uint32_t>(g_xsave_mask >> 32);
        asm volatile("xrstor %0" : : "m"(*src), "a"(lo), "d"(hi) : "memory");
    } else if (g_has_fxsr) {
        const uint8_t* src = ctx->fpu_valid ? ctx->fpu : g_zero_fpu;
        asm volatile("fxrstor %0" : : "m"(*src) : "memory");
    } else if (ctx->fpu_valid) {
        asm volatile("frstor %0" : : "m"(*ctx->fpu) : "memory");
    } else {
        asm volatile("fninit" ::: "memory");
    }
    // %gs is loaded with the frame
    set_gdt_entry(this_cpu().gdt[kGdtTls], static_cast<uint32_t>(ctx->tls), 0xFFFFF, 0xF2, 0xCF);
}

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) {
    ctx_store(ctx);
    ctx->tls = tls;
    reinterpret_cast<TrapFrame*>(ctx->storage)->gs = tls ? kGdtTls * 8u + 3u : 0x23u;
    ctx_load(ctx);
}

hal::Word ctx_get_tls(const hal::TaskContext* ctx) { return ctx->tls; }

void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    Cpu& me = this_cpu();
    if (!g_zero_fpu_ready && g_has_fxsr) {
        g_zero_fpu_ready = true;
        asm volatile("fninit; fxsave %0" : "=m"(g_zero_fpu) :: "memory");
        for (size_t i = 160; i < 288; ++i) g_zero_fpu[i] = 0; // zero XMM0..7
    }
    const bool changed = me.ctx != ctx;
    if (changed) ctx_store(me.ctx);
    if (!ctx) {
        me.ctx = nullptr;
        me.task = nullptr;
        me.aspace = hal::kInvalidAspace;
        aspace_switch(hal::kInvalidAspace);
        tss_set_io_bitmap(me, false);
        return;
    }
    me.ctx = ctx;
    if (changed) ctx_load(ctx);
    me.task = reinterpret_cast<TrapFrame*>(ctx->storage);
    me.aspace = aspace;
    aspace_switch(aspace);
    const AspaceRec* r = g_aspaces.get(aspace);
    const bool io_ok = r && r->io_allowed;
    tss_set_io_bitmap(me, io_ok);
}

[[noreturn]] void task_run_current() {
    Cpu& me = this_cpu();
    aspace_switch(me.aspace);
    hal_resume_user_frame_asm(me.task, me.tss.cpu.esp0);
}

extern "C" [[noreturn]] void hal_secondary_main(void (*entry)(hal::CpuId), Cpu* cpu);

uint32_t g_unreachable_cpus = 0; // APIC ids that need x2APIC on a machine without it

// CPUs a machine without MADT reports through CPUID.
uint32_t cpuid_logical_cpus() {
    if (hal::x86::cpuid_native(nullptr, 0, 0).a < 1u) return 1u;
    const hal::x86::CpuidRegs r = hal::x86::cpuid_native(nullptr, 1, 0);
    const uint32_t logical = (r.b >> 16) & 0xFFu;
    return (r.d & (1u << 28)) != 0 && logical >= 2 ? logical : 1u;
}

// Numbers the CPUs, the boot CPU first, and allocates their records. The MADT must still be mapped.
void init_cpu_records() {
    const uint32_t boot_id = g_lapic.id();
    g_cpu[0].hw_id = boot_id;
    const bool madt = g_acpi.cpu_count > 0 && g_acpi.madt;
    const uint32_t cap = madt ? g_acpi.cpu_count + 1u : cpuid_logical_cpus();
    if (cap <= 1u) return;
    auto* ids = static_cast<uint32_t*>(g_mem.alloc(cap * sizeof(uint32_t), kPhysMapSize));
    if (!ids) return;
    uint32_t n = 0;
    if (madt) {
        n = hal::acpi_list_cpus(g_acpi, boot_id, g_lapic.x2apic() ? 0xFFFFFFFEu : hal::x86::Lapic::kMaxXapicId,
                                ids, g_unreachable_cpus);
    } else {
        ids[n++] = boot_id;
        for (uint32_t id = 0; id < cap && n < cap; ++id) {
            if (id != boot_id) ids[n++] = id;
        }
    }
    (void)g_cpu.grow(n, g_mem, kPhysMapSize,
                     [&](uint32_t c, Cpu& rec) { init_cpu_record(rec, c, ids[c]); });
}

void init_ioapic() {
    if (g_ioapic_base == 0 || !g_lapic.active()) return;
    const uint8_t pic1 = inb(kPic1Data), pic2 = inb(kPic2Data);
    outb(kPic1Data, 0xFF);
    outb(kPic2Data, 0xFF);
    // Only the registers in the page of the APICs are mapped.
    if (g_ioapic.init(g_acpi, g_cpu[0].hw_id, g_cpu[0].msi,
                      [](uint32_t pa) { return reinterpret_cast<volatile uint32_t*>(pa >= 0xFEC00000u && pa <= 0xFEFFF000u ? pa : 0u); },
                      [](size_t bytes) { return g_mem.alloc(bytes, kPhysMapSize); })) return;
    outb(kPic1Data, pic1);
    outb(kPic2Data, pic2);
}

void delay_us(uint32_t us) {
    hal::x86::Stopwatch watch(g_hpet);
    while (watch.us() < us) asm volatile("pause");
}

// Resets all secondary CPUs into wait-for-SIPI at once, so the 10 ms INIT delay is spent only once.
void init_secondary_cpus() {
    static bool done = false;
    if (done) return;
    done = true;
    for (uint32_t c = 1; c < g_cpu.count(); ++c) {
        g_lapic.init_assert(g_cpu[c].hw_id);
        g_lapic.init_deassert(g_cpu[c].hw_id);
    }
    delay_us(10000);
}

bool msi_alloc(hal::CpuId cpu, hal::MsiRoute* out) {
    return g_lapic.active() && g_cpu.has(cpu) && g_cpu[cpu].msi.alloc(cpu, g_cpu[cpu].hw_id, out);
}

void msi_free(hal::IrqId irq) { g_cpu[(irq - hal::x86::g_msi_first_irq) / hal::x86::kMsiPerCpu].msi.release(irq); }

const char* cpu_start(hal::CpuId cpu, void (*entry)(hal::CpuId)) {
    if (!g_lapic.active()) return "no local APIC";
    if (cpu == 0 || !g_cpu.has(cpu)) return "unknown CPU";
    Cpu& c = g_cpu[cpu];
    const size_t tlen = static_cast<size_t>(hal_ap_trampoline_end - hal_ap_trampoline_start);
    fast_copy(reinterpret_cast<void*>(phys_ptr(0x8000u)), hal_ap_trampoline_start, tlen);
    *reinterpret_cast<volatile uint32_t*>(phys_ptr(0x8F00u)) = virt_to_phys(&g_kern_pd[0]);
    *reinterpret_cast<volatile uint32_t*>(phys_ptr(0x8F04u)) = g_bsp_cr4_bits;
    *reinterpret_cast<volatile uint32_t*>(phys_ptr(0x8F08u)) = c.tss.cpu.esp0;
    *reinterpret_cast<volatile uint32_t*>(phys_ptr(0x8F0Cu)) = reinterpret_cast<uint32_t>(&hal_secondary_main);
    *reinterpret_cast<volatile uint32_t*>(phys_ptr(0x8F10u)) = reinterpret_cast<uint32_t>(entry);
    *reinterpret_cast<volatile uint32_t*>(phys_ptr(0x8F14u)) = reinterpret_cast<uint32_t>(&c);
    auto* taken = reinterpret_cast<volatile uint32_t*>(phys_ptr(0x8F18u)); // set by the trampoline after its last mailbox read
    *taken = 0;
    // Temporarily identity-map [0..4 MiB) so the AP trampoline stays mapped across CR0.PG=1.
    g_kern_pd[0] = kAcpiWindowPde;
    asm volatile("mov %%cr3, %%eax\n mov %%eax, %%cr3" : : : "eax", "memory");
    g_clock.expect_cpu();

    init_secondary_cpus();
    for (uint32_t attempt = 0; attempt < 2; ++attempt) {
        g_lapic.startup(c.hw_id, 0x08);
        hal::x86::Stopwatch watch(g_hpet);
        while (watch.us() < (attempt ? 1000000u : 1000u)) {
            if (__atomic_load_n(taken, __ATOMIC_ACQUIRE) != 0) {
                g_kern_pd[0] = 0;
                asm volatile("mov %%cr3, %%eax\n mov %%eax, %%cr3" : : : "eax", "memory");
                return g_clock.compare(true), nullptr;
            }
            asm volatile("pause");
        }
    }
    g_kern_pd[0] = 0;
    asm volatile("mov %%cr3, %%eax\n mov %%eax, %%cr3" : : : "eax", "memory");
    // Back to wait-for-SIPI, so a late start cannot read the next CPU's mailbox.
    g_lapic.init_assert(c.hw_id);
    g_lapic.init_deassert(c.hw_id);
    return "no answer to the startup IPI";
}

void ipi_send(hal::CpuId cpu) {
    if (g_cpu.has(cpu)) g_lapic.ipi(g_cpu[cpu].hw_id, 0xF0);
}

bool g_rdmsr_fixup_ok = false;

void boot_report(void (*put)(const char* s, size_t len)) {
    hal::Report r{put};
    if (g_lapic.active()) {
        r.s(g_acpi.madt ? "[acpi] madt cpus=" : "[hal] cpuid cpus=").u(g_cpu.count()).s(" lapic=").x(g_lapic_base).s(" ioapic=").x(g_ioapic_base).s(" ioapics=").u(g_ioapic.count()).s(" lines=").u(g_ioapic.lines());
        r.s(g_lapic.x2apic() ? " x2apic=on\n" : " x2apic=off\n");
    }
    if (g_mem_beyond_window != 0) {
        r.s("[hal] RAM beyond the identity window, unused MiB: ").u(static_cast<uint32_t>(g_mem_beyond_window >> 20)).s("\n");
    }
    r.s("[hal] timer=").s(g_lapic_timer.active() ? "lapic hz=" : "pit hz=").u(g_lapic_timer.active() ? g_lapic_timer.hz() : kPitBaseHz).s("\n");
    if (g_pm_timer.active) {
        r.s("[hal] pmtimer=").x(g_pm_timer.port).s(g_pm_timer.is_32bit ? " 32bit\n" : " 24bit\n");
    }
    if (g_mtrr.kind != hal::x86::MtrrKind::kNone) {
        r.s("[hal] mtrr=").s(g_mtrr.kind_name()).s(" slots=").u(g_mtrr.count).s(g_mtrr.wc_supported ? " wc=1\n" : " wc=0\n");
    }
    r.s("[hal] syscall=").s(g_fast_syscall == FastSyscall::kSysenter ? "sysenter"
                           : g_fast_syscall == FastSyscall::kAmdSyscall ? "syscall" : "int80").s(" vdso=0xff000000\n");
    r.s("[hal] rdmsr #GP fixup self-test ").s(g_rdmsr_fixup_ok ? "OK\n" : "FAILED\n");
}

[[noreturn]] void halt() { for (;;) asm volatile("cli; hlt"); }
[[noreturn]] void cpu_idle() {
    asm volatile("sti");
    for (;;) asm volatile("hlt");
}

void wait_for_interrupt() {
    asm volatile("sti; hlt; cli" ::: "memory");
}

hal::x86::IdleStates g_idle;
hal::x86::IdleStates::Use idle_use() {
    using Use = hal::x86::IdleStates::Use;
    return hal::cmdline_has(g_cmdline, "nomwait") ? Use::kNoMwait : hal::cmdline_has(g_cmdline, "mwait") ? Use::kForceMwait : Use::kAuto;
}
bool idle_state(uint32_t idx, hal::IdleState* out) { return g_idle.get(idx, out); }
void idle_enter(uint32_t idx, const volatile uint32_t* wake) { g_idle.enter(idx, wake); }
bool idle_state_add(const hal::IdleStateSpec& spec) { return g_idle.add_firmware(spec); }

[[noreturn]] void shutdown() {
    crumbs_clear();
    if (g_acpi.pm1a_cnt != 0) {
        const uint16_t typa = g_acpi.s5_valid ? g_acpi.s5_typa : 5u;
        outw(g_acpi.pm1a_cnt, static_cast<uint16_t>((typa << 10) | (1u << 13)));
        if (g_acpi.pm1b_cnt != 0) {
            const uint16_t typb = g_acpi.s5_valid ? g_acpi.s5_typb : 5u;
            outw(g_acpi.pm1b_cnt, static_cast<uint16_t>((typb << 10) | (1u << 13)));
        }
    }
    outw(0x604, 0x2000);
    outw(0xB004, 0x2000);
    halt();
}

[[noreturn]] void reboot() {
    asm volatile("cli");
    crumbs_clear();
    if (g_acpi.reset_supported && g_acpi.reset_addr != 0) {
        if (g_acpi.reset_space == 1u && g_acpi.reset_addr < 0x10000ULL) {
            outb(static_cast<uint16_t>(g_acpi.reset_addr), g_acpi.reset_value);
        } else if (g_acpi.reset_space == 0u && g_acpi.reset_addr < 0x10000000ULL) {
            *reinterpret_cast<volatile uint8_t*>(static_cast<uintptr_t>(g_acpi.reset_addr)) = g_acpi.reset_value;
        }
    }
    outb(0xCF9, 0x02);
    outb(0xCF9, 0x06);
    for (int i = 0; i < 10000; ++i) {
        if ((inb(0x64) & 0x02u) == 0u) break;
    }
    outb(0x64, 0xFE);
    struct { uint16_t lim; uint32_t base; } __attribute__((packed)) null_idtr{0, 0};
    asm volatile("lidt %0; int3" : : "m"(null_idtr));
    halt();
}

inline void outl(uint16_t port, uint32_t value) {
    asm volatile("outl %0, %1" : : "a"(value), "Nd"(port));
}

inline uint32_t inl(uint16_t port) {
    uint32_t value = 0;
    asm volatile("inl %1, %0" : "=a"(value) : "Nd"(port));
    return value;
}

// ECAM is reached through a 4 MiB PSE window (PDE 1018) of the live page directory, re-pointed per access.
uint32_t g_ecam_lock = 0;

volatile uint32_t* ecam_map(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    const uint64_t base = g_acpi.ecam_base;
    if (base == 0 || bus < g_acpi.ecam_start_bus || bus > g_acpi.ecam_end_bus) return nullptr;
    const uint64_t pa = base + ((static_cast<uint64_t>(bus) << 20) | (static_cast<uint64_t>(slot & 0x1Fu) << 15) |
                                (static_cast<uint64_t>(func & 0x7u) << 12) | (offset & 0xFFCu));
    if (pa >= 0x100000000ULL) return nullptr;
    while (__atomic_exchange_n(&g_ecam_lock, 1u, __ATOMIC_ACQUIRE)) asm volatile("pause");
    uint32_t cr3 = 0;
    asm volatile("mov %%cr3, %0" : "=r"(cr3));
    auto* pd = reinterpret_cast<volatile uint32_t*>(cr3 & ~0xFFFu);
    pd[kEcamPdeIdx] = (static_cast<uint32_t>(pa) & ~0x3FFFFFu) | (1u << 0) | (1u << 1) | (1u << 4) | (1u << 7);
    const uintptr_t va = kEcamWinVa + (static_cast<uint32_t>(pa) & 0x3FFFFFu);
    asm volatile("invlpg (%0)" : : "r"(va) : "memory");
    return reinterpret_cast<volatile uint32_t*>(va);
}

void ecam_unmap() { __atomic_store_n(&g_ecam_lock, 0u, __ATOMIC_RELEASE); }

uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (offset >= 0x1000u) return 0xFFFFFFFFu;
    if (offset >= 0x100u) {
        volatile uint32_t* r = ecam_map(bus, slot, func, offset);
        if (!r) return 0xFFFFFFFFu;
        const uint32_t v = *r;
        ecam_unmap();
        return v;
    }
    const uint32_t addr = (1u << 31) |
                          (static_cast<uint32_t>(bus) << 16) |
                          (static_cast<uint32_t>(slot) << 11) |
                          (static_cast<uint32_t>(func) << 8) |
                          (offset & 0xFCu);
    outl(0xCF8, addr);
    return inl(0xCFC);
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    if (offset >= 0x1000u) return;
    if (offset >= 0x100u) {
        if (volatile uint32_t* r = ecam_map(bus, slot, func, offset)) {
            *r = val;
            ecam_unmap();
        }
        return;
    }
    const uint32_t addr = (1u << 31) |
                          (static_cast<uint32_t>(bus) << 16) |
                          (static_cast<uint32_t>(slot) << 11) |
                          (static_cast<uint32_t>(func) << 8) |
                          (offset & 0xFCu);
    outl(0xCF8, addr);
    outl(0xCFC, val);
}

// The 8259A only has the ISA interrupts, and the firmware has set their modes.
hal::IrqId irq_of_line(uint32_t line) {
    return g_ioapic.active() ? g_ioapic.irq_of(line) : line < 16u ? line : 0u;
}

void irq_set_mode(hal::IrqId irq, bool level, bool active_low) {
    if (g_ioapic.active()) g_ioapic.set_mode(irq, level, active_low);
}

uint32_t pci_route_irq(uint8_t bus, uint8_t slot, uint8_t /*func*/, uint8_t pin, uint8_t legacy_irq) {
    uint8_t cur_bus = bus;
    uint8_t cur_slot = slot;
    uint8_t cur_pin = pin;
    // Swizzle INTx across PCI-to-PCI / PCIe bridges up to bus 0 before consulting ACPI _PRT.
    for (int hops = 0; cur_bus > 0u && cur_pin >= 1u && cur_pin <= 4u && hops < 4; ++hops) {
        bool found = false;
        for (uint8_t pb = 0; pb < cur_bus && !found; ++pb) {
            for (uint8_t ps = 0; ps < 32u && !found; ++ps) {
                const uint32_t id0 = pci_read32(pb, ps, 0, 0x00);
                if ((id0 & 0xFFFFu) == 0xFFFFu || (id0 & 0xFFFFu) == 0x0000u) continue;
                const uint8_t hdr0 = static_cast<uint8_t>((pci_read32(pb, ps, 0, 0x0C) >> 16) & 0xFFu);
                const uint8_t mf = ((hdr0 & 0x80u) != 0) ? 8u : 1u;
                for (uint8_t pf = 0; pf < mf; ++pf) {
                    const uint32_t id = (pf == 0) ? id0 : pci_read32(pb, ps, pf, 0x00);
                    if ((id & 0xFFFFu) == 0xFFFFu || (id & 0xFFFFu) == 0x0000u) continue;
                    const uint8_t ht = static_cast<uint8_t>((pci_read32(pb, ps, pf, 0x0C) >> 16) & 0x7Fu);
                    if (ht != 1u) continue;
                    const uint32_t bus_reg = pci_read32(pb, ps, pf, 0x18);
                    const uint8_t sec_bus = static_cast<uint8_t>((bus_reg >> 8) & 0xFFu);
                    if (sec_bus == cur_bus) {
                        cur_pin = static_cast<uint8_t>(((cur_pin - 1u + cur_slot) & 3u) + 1u);
                        cur_bus = pb;
                        cur_slot = ps;
                        found = true;
                        break;
                    }
                }
            }
        }
        if (!found) break;
    }
    if (cur_bus == 0u) {
        uint32_t gsi = 0;
        if (hal::acpi_lookup_pci_gsi(g_acpi, cur_slot, cur_pin, &gsi)) {
            if (const hal::IrqId irq = irq_of_line(gsi)) return irq;
        }
    }
    return legacy_irq;
}

uint32_t probe_virtio_pci_io(uint16_t target_device_id, uint32_t* out_irq) {
    if (out_irq) *out_irq = 0;
    for (uint8_t slot = 0; slot < 32; ++slot) {
        const uint32_t id = pci_read32(0, slot, 0, 0x00);
        const uint16_t vendor = static_cast<uint16_t>(id & 0xFFFFu);
        const uint16_t device = static_cast<uint16_t>((id >> 16) & 0xFFFFu);
        if (vendor == 0x1AF4u && device == target_device_id) {
            const uint32_t bar0 = pci_read32(0, slot, 0, 0x10);
            if ((bar0 & 1u) != 0) {
                const uint32_t cmd = pci_read32(0, slot, 0, 0x04);
                pci_write32(0, slot, 0, 0x04, (cmd | 0x05u) & ~(1u << 10)); // I/O Space + Bus Master + IRQ enable
                const uint32_t irq_line = pci_read32(0, slot, 0, 0x3C) & 0xFFu;
                if (out_irq && irq_line > 0 && irq_line < 16) *out_irq = irq_line;
                return bar0 & ~3u;
            }
        }
    }
    return 0;
}

} // namespace

void apply_fast_syscall_cpu(const Cpu& cpu) {
    if (g_fast_syscall == FastSyscall::kSysenter) {
        const uint32_t esp0 = cpu.tss.cpu.esp0;
        const uint32_t eip = reinterpret_cast<uint32_t>(&hal_sysenter_entry);
        asm volatile("wrmsr" : : "c"(0x174u), "a"(0x08u), "d"(0u) : "memory");
        asm volatile("wrmsr" : : "c"(0x175u), "a"(esp0), "d"(0u) : "memory");
        asm volatile("wrmsr" : : "c"(0x176u), "a"(eip), "d"(0u) : "memory");
    } else if (g_fast_syscall == FastSyscall::kAmdSyscall) {
        uint64_t efer = 0;
        if (hal::x86::native_source().rdmsr(nullptr, 0xC0000080u, &efer)) {
            efer |= 1ULL; // EFER.SCE
            asm volatile("wrmsr" : : "c"(0xC0000080u), "a"(static_cast<uint32_t>(efer)), "d"(static_cast<uint32_t>(efer >> 32)) : "memory");
            const uint32_t star_lo = reinterpret_cast<uint32_t>(&hal_amd_syscall_entry);
            const uint32_t star_hi = (0x1Bu << 16) | 0x08u; // user CS=0x1B/SS=0x23, kernel CS=0x08/SS=0x10
            asm volatile("wrmsr" : : "c"(0xC0000081u), "a"(star_lo), "d"(star_hi) : "memory");
        }
    }
}

void init_fast_syscall() {
    const hal::x86::CpuidSource src = hal::x86::native_source();
    const hal::x86::CpuIdent id = hal::x86::identify(src);
    const bool no_sep = hal::cmdline_has(g_cmdline, "nosysenter");
    const bool no_sc  = hal::cmdline_has(g_cmdline, "nosyscall");
    // Intel/AMD SYSENTER (skip Pentium II erratum: family 6, model < 3, stepping < 3)
    const bool pii_bug = id.vendor == hal::x86::Vendor::kIntel && id.family == 6u && id.model < 3u && id.stepping < 3u;
    const bool has_sep = !no_sep && !pii_bug && (id.leaf1_edx & (1u << 11)) != 0u;
    // AMD K6-2/K6-III 32-bit SYSCALL (UP only; K7+ has SYSENTER too)
    const bool has_amd_sc = !no_sc && g_cpu.count() <= 1u && id.max_ext >= 0x80000001u &&
                            (src.cpuid(src.ctx, 0x80000001u, 0).d & (1u << 11)) != 0u;
    if (has_sep) {
        g_fast_syscall = FastSyscall::kSysenter;
        // push %ebp; mov %esp, %ebp; mov $0xFF00000A, %edx; sysenter; pop %ebp; ret
        static constexpr uint8_t kCode[12] = {0x55, 0x89, 0xE5, 0xBA, 0x0A, 0x00, 0x00, 0xFF, 0x0F, 0x34, 0x5D, 0xC3};
        for (size_t i = 0; i < sizeof(kCode); ++i) g_vdso_page[i] = kCode[i];
    } else if (has_amd_sc) {
        uint64_t efer = 0;
        if (src.rdmsr(src.ctx, 0xC0000080u, &efer)) {
            g_fast_syscall = FastSyscall::kAmdSyscall;
            hal_amd_kstack = g_cpu[0].tss.cpu.esp0;
            // mov %ecx, %edx; syscall; ret
            static constexpr uint8_t kCode[5] = {0x89, 0xCA, 0x0F, 0x05, 0xC3};
            for (size_t i = 0; i < sizeof(kCode); ++i) g_vdso_page[i] = kCode[i];
        }
    }
    apply_fast_syscall_cpu(g_cpu[0]);
}

extern "C" [[noreturn]] void hal_secondary_main(void (*entry)(hal::CpuId), Cpu* cpu) {
    load_gdt_and_tss(*cpu);
    asm volatile("lidt %0" : : "m"(g_idt_ptr));
    if (g_xsave_mask) write_xcr0(g_xsave_mask);
    asm volatile("fninit" ::: "memory");
    g_lapic.init_cpu();
    cpu->loaded_aspace = 0;
    init_pat();
    g_mtrr.apply_cpu();
    apply_fast_syscall_cpu(*cpu);
    init_machine_check(cpu->id);
    g_clock.compare(false);
    entry(cpu->id);
    cpu_idle();
}

void report_kernel_fault(const TrapFrame& f, uint32_t cpu) {
    uint32_t cr2 = 0, cr3 = 0;
    asm volatile("mov %%cr2, %0\n mov %%cr3, %1" : "=r"(cr2), "=r"(cr3));
    const bool user = (f.cs & 3u) == 3u;
    const uint32_t esp = user ? f.user_esp : reinterpret_cast<uint32_t>(&f.user_esp); // not pushed without a stack switch
    const hal::x86::FaultReg regs[] = {
        {"eip", f.eip}, {"error", f.error_code}, {"cr2", cr2}, {"cr3", cr3},
        {"cs", f.cs}, {"eflags", f.eflags}, {"esp", esp}, {"ebp", f.ebp},
        {"eax", f.eax}, {"ebx", f.ebx}, {"ecx", f.ecx}, {"edx", f.edx},
        {"esi", f.esi}, {"edi", f.edi},
    };
    hal::x86::fault_report(console_putc, f.vector, cpu, regs, sizeof(regs) / sizeof(regs[0]), esp, user ? 0u : kPhysMapBase + kPhysMapSize);
}

struct Vm86EntryRegs {
    uint32_t eax, ebx, ecx, edx, esi, edi, ebp;
    uint32_t eip, cs, eflags, esp, ss, es, ds, fs, gs;
};

struct Vm86TrapFrame {
    uint32_t gs, fs, es, ds;
    uint32_t edi, esi, ebp, esp_dummy, ebx, edx, ecx, eax;
    uint32_t vector, error_code;
    uint32_t eip, cs, eflags, user_esp, user_ss;
    uint32_t vm86_es, vm86_ds, vm86_fs, vm86_gs;
};

extern "C" Vm86TrapFrame* hal_vm86_enter(const Vm86EntryRegs* regs, uint32_t vm_cr3, uint32_t* host_esp_slot);
extern "C" [[noreturn]] void hal_vm86_return(uint32_t host_esp, Vm86TrapFrame* frame);

constexpr size_t kMaxVm86Vms = 4u;
struct Vm86Vm {
    bool      used = false;
    uint32_t* pd = nullptr;
    uint32_t* pt0 = nullptr; // 0..4 MiB: [0..255] = user guest RAM (<1 MiB), [256..1023] = supervisor kernel
    bool      vif = false;
    Vm86EntryRegs regs{};
};
Vm86Vm g_vm86_vms[kMaxVm86Vms]{};

bool vm86_read_u8(const Vm86Vm& vm, uint32_t gpa, uint8_t* out) {
    if (!vm.pt0 || gpa >= 0x110000u) return false;
    const uint32_t pte = vm.pt0[gpa >> 12];
    if ((pte & 1u) == 0u) return false;
    const uint32_t pa = (pte & ~0xFFFu) | (gpa & 0xFFFu);
    if (!phys_ptr(pa)) return false;
    *out = *reinterpret_cast<const uint8_t*>(phys_ptr(pa));
    return true;
}

bool vm86_write_u16(const Vm86Vm& vm, uint32_t gpa, uint16_t val) {
    if (!vm.pt0 || gpa + 1u >= 0x110000u) return false;
    const uint32_t pte0 = vm.pt0[gpa >> 12];
    const uint32_t pte1 = vm.pt0[(gpa + 1u) >> 12];
    if ((pte0 & 3u) != 3u || (pte1 & 3u) != 3u) return false;
    const uint32_t pa0 = (pte0 & ~0xFFFu) | (gpa & 0xFFFu);
    const uint32_t pa1 = (pte1 & ~0xFFFu) | ((gpa + 1u) & 0xFFFu);
    if (!phys_ptr(pa0) || !phys_ptr(pa1)) return false;
    *reinterpret_cast<uint8_t*>(phys_ptr(pa0)) = static_cast<uint8_t>(val & 0xFFu);
    *reinterpret_cast<uint8_t*>(phys_ptr(pa1)) = static_cast<uint8_t>(val >> 8);
    return true;
}

bool vm86_read_u16(const Vm86Vm& vm, uint32_t gpa, uint16_t* out) {
    uint8_t lo = 0, hi = 0;
    if (!vm86_read_u8(vm, gpa, &lo) || !vm86_read_u8(vm, gpa + 1u, &hi)) return false;
    *out = static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8);
    return true;
}

bool vm_query_op(abi::VmCaps* out) {
    if (!out) return false;
    *out = abi::VmCaps{};
    out->backend = abi::kVmBackendVm86;
    out->caps = abi::kVmCapRealMode;
    out->revision = 0x86u;
    out->max_vcpus = static_cast<uint32_t>(kMaxVm86Vms);
    out->max_gpa = 0x110000ULL; // 1 MiB + 64 KiB HMA real-mode space (kernel is in higher half!)
    return true;
}

int32_t vm_create_op() {
    if (!g_callbacks || !g_callbacks->alloc_pt_page || !g_callbacks->free_pt_page) return -1;
    for (size_t i = 0; i < kMaxVm86Vms; ++i) {
        if (g_vm86_vms[i].used) continue;
        const hal::PhysAddr pd_pa = g_callbacks->alloc_pt_page();
        const hal::PhysAddr pt_pa = g_callbacks->alloc_pt_page();
        if (!pd_pa || !pt_pa || !phys_ptr(pd_pa) || !phys_ptr(pt_pa)) {
            if (pd_pa) g_callbacks->free_pt_page(pd_pa);
            if (pt_pa) g_callbacks->free_pt_page(pt_pa);
            return -1;
        }
        auto* pd = reinterpret_cast<uint32_t*>(phys_ptr(pd_pa));
        auto* pt = reinterpret_cast<uint32_t*>(phys_ptr(pt_pa));
        for (size_t j = 0; j < 768; ++j) pd[j] = 0;
        for (size_t j = 768; j < 1024; ++j) pd[j] = g_kern_pd[j];
        for (size_t j = 0; j < 1024; ++j) pt[j] = 0;
        pd[0] = static_cast<uint32_t>(pt_pa) | 0x7u; // Present | RW | User (0..1088 KiB guest RAM)

        Vm86Vm& vm = g_vm86_vms[i];
        vm = Vm86Vm{};
        vm.used = true;
        vm.pd = pd;
        vm.pt0 = pt;
        vm.vif = false;
        vm.regs.eflags = 0x00020202u; // VM=1, IF=1, IOPL=0, bit1=1
        vm.regs.eip = 0x0000u;
        vm.regs.esp = 0x7000u;
        return static_cast<int32_t>(i + 1u);
    }
    return -1;
}

void vm_destroy_op(int32_t vm_id) {
    if (vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVm86Vms) return;
    Vm86Vm& vm = g_vm86_vms[static_cast<size_t>(vm_id - 1)];
    if (!vm.used) return;
    if (g_callbacks && g_callbacks->free_pt_page) {
        if (vm.pt0) g_callbacks->free_pt_page(static_cast<hal::PhysAddr>(virt_to_phys(vm.pt0)));
        if (vm.pd)  g_callbacks->free_pt_page(static_cast<hal::PhysAddr>(virt_to_phys(vm.pd)));
    }
    vm = Vm86Vm{};
}

bool vm_map_page_op(int32_t vm_id, uint64_t gpa, hal::PhysAddr hpa, bool writable) {
    if (vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVm86Vms) return false;
    Vm86Vm& vm = g_vm86_vms[static_cast<size_t>(vm_id - 1)];
    if (!vm.used || !vm.pt0) return false;
    if ((gpa & 0xFFFu) != 0 || (hpa & 0xFFFu) != 0 || gpa >= 0x110000ULL || hpa >= 0x100000000ULL) return false;
    vm.pt0[static_cast<size_t>(gpa >> 12)] = static_cast<uint32_t>(hpa) | 0x5u | (writable ? 0x2u : 0u);
    return true;
}

bool vm_get_regs_op(int32_t vm_id, abi::VmRegs* out) {
    if (!out || vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVm86Vms) return false;
    const Vm86Vm& vm = g_vm86_vms[static_cast<size_t>(vm_id - 1)];
    if (!vm.used) return false;
    *out = abi::VmRegs{};
    out->rax = vm.regs.eax; out->rbx = vm.regs.ebx; out->rcx = vm.regs.ecx; out->rdx = vm.regs.edx;
    out->rsi = vm.regs.esi; out->rdi = vm.regs.edi; out->rbp = vm.regs.ebp; out->rsp = vm.regs.esp;
    out->rip = vm.regs.eip;
    out->rflags = (vm.regs.eflags & ~0x200u) | (vm.vif ? 0x200u : 0u);
    out->cs = {static_cast<uint16_t>(vm.regs.cs), 0x009Bu, 0xFFFFu, static_cast<uint64_t>(vm.regs.cs & 0xFFFFu) << 4};
    out->ds = {static_cast<uint16_t>(vm.regs.ds), 0x0093u, 0xFFFFu, static_cast<uint64_t>(vm.regs.ds & 0xFFFFu) << 4};
    out->es = {static_cast<uint16_t>(vm.regs.es), 0x0093u, 0xFFFFu, static_cast<uint64_t>(vm.regs.es & 0xFFFFu) << 4};
    out->ss = {static_cast<uint16_t>(vm.regs.ss), 0x0093u, 0xFFFFu, static_cast<uint64_t>(vm.regs.ss & 0xFFFFu) << 4};
    return true;
}

bool vm_set_regs_op(int32_t vm_id, const abi::VmRegs& in) {
    if (vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVm86Vms) return false;
    Vm86Vm& vm = g_vm86_vms[static_cast<size_t>(vm_id - 1)];
    if (!vm.used) return false;
    vm.regs.eax = static_cast<uint32_t>(in.rax);
    vm.regs.ebx = static_cast<uint32_t>(in.rbx);
    vm.regs.ecx = static_cast<uint32_t>(in.rcx);
    vm.regs.edx = static_cast<uint32_t>(in.rdx);
    vm.regs.esi = static_cast<uint32_t>(in.rsi);
    vm.regs.edi = static_cast<uint32_t>(in.rdi);
    vm.regs.ebp = static_cast<uint32_t>(in.rbp);
    vm.regs.esp = static_cast<uint32_t>(in.rsp) & 0xFFFFu;
    vm.regs.eip = static_cast<uint32_t>(in.rip) & 0xFFFFu;
    vm.regs.cs  = in.cs.selector;
    vm.regs.ds  = in.ds.selector;
    vm.regs.es  = in.es.selector;
    vm.regs.ss  = in.ss.selector;
    vm.vif = (in.rflags & 0x200ULL) != 0ULL;
    // Hardware VM86 always runs with VM=1, IF=1 (so host IRQs work), IOPL=0 (so I/O & flags trap).
    vm.regs.eflags = (static_cast<uint32_t>(in.rflags) & 0x00000CD5u) | 0x00020202u;
    return true;
}

bool vm_run_op(int32_t vm_id, abi::VmExit* out) {
    if (!out || vm_id < 1 || static_cast<size_t>(vm_id) > kMaxVm86Vms) return false;
    Vm86Vm& vm = g_vm86_vms[static_cast<size_t>(vm_id - 1)];
    if (!vm.used || !vm.pd) return false;

    Cpu& me = this_cpu();
    uint32_t host_cr3 = 0;
    asm volatile("mov %%cr3, %0" : "=r"(host_cr3));

    for (uint32_t host_loops = 0; host_loops < 64u; ++host_loops) {
        const uint32_t saved_esp0 = me.tss.cpu.esp0;
        const uint16_t saved_iomap = me.tss.cpu.iomap_base;
        me.tss.cpu.esp0 = reinterpret_cast<uint32_t>(&me.vm86_stack[sizeof(me.vm86_stack)]);
        me.tss.cpu.iomap_base = static_cast<uint16_t>(sizeof(IoTss32)); // block direct I/O in VM86
        me.vm86_host_cr3 = host_cr3;

        vm.regs.eflags = (vm.regs.eflags & 0x00000CD5u) | 0x00020202u;
        Vm86TrapFrame* f = hal_vm86_enter(&vm.regs, virt_to_phys(vm.pd), &me.vm86_host_esp);

        me.tss.cpu.esp0 = saved_esp0;
        me.tss.cpu.iomap_base = saved_iomap;

        // Copy updated VM86 guest state back
        vm.regs.eax = f->eax; vm.regs.ebx = f->ebx; vm.regs.ecx = f->ecx; vm.regs.edx = f->edx;
        vm.regs.esi = f->esi; vm.regs.edi = f->edi; vm.regs.ebp = f->ebp;
        vm.regs.esp = f->user_esp & 0xFFFFu;
        vm.regs.eip = f->eip & 0xFFFFu;
        vm.regs.cs  = f->cs & 0xFFFFu;
        vm.regs.ss  = f->user_ss & 0xFFFFu;
        vm.regs.es  = f->vm86_es & 0xFFFFu;
        vm.regs.ds  = f->vm86_ds & 0xFFFFu;
        vm.regs.fs  = f->vm86_fs & 0xFFFFu;
        vm.regs.gs  = f->vm86_gs & 0xFFFFu;
        vm.regs.eflags = (f->eflags & 0x00000CD5u) | 0x00020202u;

        // Hardware IRQ / timer while inside VM86: service EOI cleanly on host and resume guest
        if (f->vector == 0xF0) {
            g_lapic.eoi();
            if (g_callbacks && g_callbacks->on_ipi) g_callbacks->on_ipi(me.id);
            continue;
        }
        if (f->vector == 0xF1) {
            g_lapic.eoi();
            g_clock.check(me.clock_checked);
            if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
            continue;
        }
        if (f->vector == 0x20) {
            if (g_ioapic.active()) g_lapic.eoi();
            else outb(kPic1Cmd, 0x20);
            if (ref_active()) g_clock.check(me.clock_checked);
            if (!(g_hpet.active && g_lapic_timer.active()) && g_callbacks && g_callbacks->on_timer_tick) {
                g_callbacks->on_timer_tick();
            }
            continue;
        }
        if (f->vector >= 0x20u) {
            if (g_ioapic.active()) g_lapic.eoi();
            else {
                if (f->vector >= 0x28u && f->vector < 0x30u) outb(kPic2Cmd, 0x20);
                outb(kPic1Cmd, 0x20);
            }
            continue;
        }

        *out = abi::VmExit{};
        out->vendor_code = f->vector;
        out->vendor_info1 = f->error_code;
        if (f->vector == 14u) { // #PF
            uint32_t cr2 = 0;
            asm volatile("mov %%cr2, %0" : "=r"(cr2));
            out->reason = abi::kVmExitMmio;
            out->mmio_gpa = cr2;
            out->vendor_info2 = cr2;
            return true;
        }
        if (f->vector != 13u) { // Other exception
            out->reason = abi::kVmExitVendor;
            return true;
        }

        // #GP(0) in VM86: decode sensitive instruction at CS:IP
        uint32_t ip = vm.regs.eip & 0xFFFFu;
        const uint32_t cs_base = (vm.regs.cs & 0xFFFFu) << 4;
        uint8_t op = 0;
        bool op32 = false;
        uint32_t len = 0;
        if (!vm86_read_u8(vm, cs_base + ip, &op)) {
            out->reason = abi::kVmExitMmio;
            out->mmio_gpa = cs_base + ip;
            return true;
        }
        if (op == 0x66u) {
            op32 = true;
            ++len;
            if (!vm86_read_u8(vm, cs_base + ((ip + len) & 0xFFFFu), &op)) {
                out->reason = abi::kVmExitMmio;
                out->mmio_gpa = cs_base + ((ip + len) & 0xFFFFu);
                return true;
            }
        }
        ++len;

        // In-kernel emulation of virtual IF & flag instructions
        if (op == 0xFAu) { vm.vif = false; vm.regs.eip = (ip + len) & 0xFFFFu; continue; } // CLI
        if (op == 0xFBu) { vm.vif = true;  vm.regs.eip = (ip + len) & 0xFFFFu; continue; } // STI
        if (op == 0x9Cu) { // PUSHF
            const uint16_t sp = static_cast<uint16_t>((vm.regs.esp - 2u) & 0xFFFFu);
            const uint16_t fl = static_cast<uint16_t>((vm.regs.eflags & 0x0DD5u) | (vm.vif ? 0x200u : 0u) | 0x2u);
            if (!vm86_write_u16(vm, ((vm.regs.ss & 0xFFFFu) << 4) + sp, fl)) {
                out->reason = abi::kVmExitMmio;
                return true;
            }
            vm.regs.esp = sp;
            vm.regs.eip = (ip + len) & 0xFFFFu;
            continue;
        }
        if (op == 0x9Du) { // POPF
            const uint16_t sp = static_cast<uint16_t>(vm.regs.esp & 0xFFFFu);
            uint16_t fl = 0;
            if (!vm86_read_u16(vm, ((vm.regs.ss & 0xFFFFu) << 4) + sp, &fl)) {
                out->reason = abi::kVmExitMmio;
                return true;
            }
            vm.regs.esp = (sp + 2u) & 0xFFFFu;
            vm.vif = (fl & 0x200u) != 0u;
            vm.regs.eflags = (static_cast<uint32_t>(fl) & 0x00000CD5u) | 0x00020202u;
            vm.regs.eip = (ip + len) & 0xFFFFu;
            continue;
        }
        if (op == 0xCFu) { // IRET
            const uint32_t ss_base = (vm.regs.ss & 0xFFFFu) << 4;
            const uint16_t sp = static_cast<uint16_t>(vm.regs.esp & 0xFFFFu);
            uint16_t new_ip = 0, new_cs = 0, new_fl = 0;
            if (!vm86_read_u16(vm, ss_base + sp, &new_ip) ||
                !vm86_read_u16(vm, ss_base + ((sp + 2u) & 0xFFFFu), &new_cs) ||
                !vm86_read_u16(vm, ss_base + ((sp + 4u) & 0xFFFFu), &new_fl)) {
                out->reason = abi::kVmExitMmio;
                return true;
            }
            vm.regs.esp = (sp + 6u) & 0xFFFFu;
            vm.regs.eip = new_ip;
            vm.regs.cs  = new_cs;
            vm.vif = (new_fl & 0x200u) != 0u;
            vm.regs.eflags = (static_cast<uint32_t>(new_fl) & 0x00000CD5u) | 0x00020202u;
            continue;
        }

        // HLT
        if (op == 0xF4u) {
            vm.regs.eip = (ip + len) & 0xFFFFu;
            out->reason = abi::kVmExitHlt;
            return true;
        }
        // INT imm8
        if (op == 0xCDu) {
            uint8_t vec = 0;
            if (!vm86_read_u8(vm, cs_base + ((ip + len) & 0xFFFFu), &vec)) {
                out->reason = abi::kVmExitMmio;
                return true;
            }
            vm.regs.eip = (ip + len + 1u) & 0xFFFFu;
            out->reason = abi::kVmExitInt;
            out->mmio_gpa = vec;
            return true;
        }
        // I/O instructions: IN/OUT
        if (op == 0xEEu || op == 0xEFu || op == 0xECu || op == 0xEDu ||
            op == 0xE6u || op == 0xE7u || op == 0xE4u || op == 0xE5u) {
            uint16_t port = static_cast<uint16_t>(vm.regs.edx & 0xFFFFu);
            const bool is_imm = (op == 0xE6u || op == 0xE7u || op == 0xE4u || op == 0xE5u);
            if (is_imm) {
                uint8_t imm = 0;
                if (!vm86_read_u8(vm, cs_base + ((ip + len) & 0xFFFFu), &imm)) {
                    out->reason = abi::kVmExitMmio;
                    return true;
                }
                port = imm;
                ++len;
            }
            const bool is_in = (op == 0xECu || op == 0xEDu || op == 0xE4u || op == 0xE5u);
            const bool is_byte = (op == 0xEEu || op == 0xECu || op == 0xE6u || op == 0xE4u);
            vm.regs.eip = (ip + len) & 0xFFFFu;
            out->reason = abi::kVmExitIo;
            out->io_is_in = is_in ? 1u : 0u;
            out->io_size = is_byte ? 1u : (op32 ? 4u : 2u);
            out->io_port = port;
            out->io_data = is_byte ? (vm.regs.eax & 0xFFu) : (op32 ? vm.regs.eax : (vm.regs.eax & 0xFFFFu));
            return true;
        }

        out->reason = abi::kVmExitVendor;
        out->vendor_info1 = op;
        out->vendor_info2 = cs_base + ip;
        return true;
    }

    *out = abi::VmExit{};
    out->reason = abi::kVmExitIntr;
    return true;
}

extern "C" void hal_trap_handler(TrapFrame* frame) {
    Cpu& me = this_cpu();
    if ((frame->eflags & (1u << 17)) != 0u && me.vm86_host_esp != 0u) {
        const uint32_t host_esp = me.vm86_host_esp;
        const uint32_t host_cr3 = me.vm86_host_cr3;
        me.vm86_host_esp = 0u;
        asm volatile("mov %0, %%cr3" : : "r"(host_cr3) : "memory");
        hal_vm86_return(host_esp, reinterpret_cast<Vm86TrapFrame*>(frame));
    }
    const bool from_user = (frame->cs & 3u) == 3u;
    if (frame->vector != 0xF1 && frame->vector != 0x20) crumb(me.id, kCrumbTrap, frame->vector | (from_user ? 0x100u : 0u), frame->eip);
    if (from_user && me.task) *me.task = *frame;
    TrapFrame* caller = from_user ? me.task : nullptr;

    if (frame->vector == 0xF0) {
        g_lapic.eoi();
        if (g_callbacks && g_callbacks->on_ipi) g_callbacks->on_ipi(me.id);
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (frame->vector == 0xF1) {
        g_lapic.eoi();
        g_clock.check(me.clock_checked);
        if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (frame->vector == 0x20) {
        if (g_ioapic.active()) g_lapic.eoi();
        else outb(kPic1Cmd, 0x20);
        if (ref_active()) g_clock.check(me.clock_checked);
        if (!(g_hpet.active && g_lapic_timer.active()) && g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    const bool isa = frame->vector >= hal::x86::kIsaFirstVector && frame->vector < hal::x86::kMsiFirstVector;
    if (const uint32_t irq = isa ? frame->vector - hal::x86::kIsaFirstVector : me.id == 0 ? g_ioapic.irq_at(frame->vector) : 0u) {
        if (g_ioapic.active()) {
            g_ioapic.mask(irq);
            g_lapic.eoi();
        } else if (irq < 16u) {
            if (irq < 8) {
                outb(kPic1Data, static_cast<uint8_t>(inb(kPic1Data) | (1u << irq)));
            } else {
                outb(kPic2Data, static_cast<uint8_t>(inb(kPic2Data) | (1u << (irq - 8))));
                outb(kPic2Cmd, 0x20);
            }
            outb(kPic1Cmd, 0x20);
        }
        if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (hal::x86::is_msi_vector(frame->vector)) {
        const hal::IrqId irq = hal::x86::msi_irq(me.id, static_cast<uint32_t>(frame->vector));
        g_lapic.eoi();
        if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (frame->vector == 0x80) {
        if (me.sysenter_tf) {
            me.sysenter_tf = false;
            frame->eflags |= 0x100u;
            if (caller) caller->eflags |= 0x100u;
        }
        if (g_callbacks && g_callbacks->on_syscall) {
            intptr_t res = g_callbacks->on_syscall(frame->eax, frame->ebx, frame->ecx, frame->edx);
            if (caller && me.task == caller) caller->eax = static_cast<uint32_t>(res);
            else if (!caller) frame->eax = static_cast<uint32_t>(res);
        } else if (caller && me.task == caller) {
            caller->eax = static_cast<uint32_t>(-1);
        }
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (from_user && me.task && (frame->vector == 1 || frame->vector == 3)) {
        const bool step = frame->vector == 1;
        if (!step) --caller->eip; // the address of INT3
        if (g_callbacks && g_callbacks->on_debug_trap(step ? hal::DebugTrap::kStep : hal::DebugTrap::kBreakpoint)) {
            *frame = *me.task;
            return;
        }
        if (!step) ++caller->eip;
    }

    if (!from_user) {
        // Intel SYSENTER / AMD 32-bit SYSCALL do not clear EFLAGS.TF on Ring 0 entry,
        // firing a Ring 0 #DB right after the first instruction of the entry stub.
        if (frame->vector == 1 && (frame->eflags & 0x100u)) {
            frame->eflags &= ~0x100u;
            me.sysenter_tf = true;
            return;
        }
        uintptr_t ip = static_cast<uintptr_t>(frame->eip);
        if (hal::x86::rdmsr_fixup(&ip)) {
            frame->eip = ip;
            return;
        }
        report_kernel_fault(*frame, me.id);
        halt();
    }
    if (frame->vector == hal::x86::kVecNmi || frame->vector == hal::x86::kVecMachineCheck) {
        report_kernel_fault(*frame, me.id);
        halt();
    }

    uint32_t cr2 = 0;
    asm volatile("mov %%cr2, %0" : "=r"(cr2));
    if (g_callbacks && g_callbacks->on_user_fault) {
        g_callbacks->on_user_fault(frame->vector, frame->eip, cr2);
        if (me.task) {
            *frame = *me.task;
            return;
        }
    }
    halt();
}

// Temporarily identity-maps low physical memory (< 0xC0000000) for BIOS RSDP/ACPI table parsing
// before any user address space exists. acpi_window_unmap() removes every temporary PDE.
uint32_t acpi_window_map(uint64_t rsdp_pa) {
    const auto* rsdp = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(rsdp_pa));
    uint64_t sdt = hal::acpi_detail::rd32(rsdp + 16u);
    if (rsdp[15u] >= 2u && hal::acpi_detail::rd64(rsdp + 24u) != 0) sdt = hal::acpi_detail::rd64(rsdp + 24u);
    if (sdt >= kPhysMapBase) return 0x400000u;
    uint64_t end = (sdt & ~0x3FFFFFULL) + 0x800000ULL;
    if (end > kPhysMapBase) end = kPhysMapBase;
    for (uint32_t pa = 0; pa < end; pa += 0x400000u) {
        if (g_kern_pd[pa >> 22] == 0) g_kern_pd[pa >> 22] = pa | kAcpiWindowPde;
    }
    asm volatile("mov %%cr3, %%eax\n mov %%eax, %%cr3" : : : "eax", "memory");
    return static_cast<uint32_t>(end);
}

void acpi_window_unmap(uint32_t end) {
    for (uint32_t pa = 0; pa < end && pa < kPhysMapBase; pa += 0x400000u) {
        if (g_kern_pd[pa >> 22] == (pa | kAcpiWindowPde)) g_kern_pd[pa >> 22] = 0;
    }
    asm volatile("mov %%cr3, %%eax\n mov %%eax, %%cr3" : : : "eax", "memory");
}

extern "C" [[noreturn]] void hal_main(uint32_t multiboot_magic, uint32_t multiboot_info) {
    serial_init();
    discover_multiboot_memory(multiboot_magic, multiboot_info);
    init_cpu_record(g_cpu[0], 0, 0);
    load_gdt_and_tss(g_cpu[0]);
    crumbs_report_and_arm();
    init_paging_pse();
    // Temporarily identity-map [0..4 MiB) so acpi_find_rsdp_bios() can scan EBDA & 0xE0000..0xFFFFF.
    g_kern_pd[0] = kAcpiWindowPde;
    asm volatile("mov %%cr3, %%eax\n mov %%eax, %%cr3" : : : "eax", "memory");
    uint32_t acpi_limit = 0x400000u;
    if (const uint64_t rsdp = hal::acpi_find_rsdp_bios()) {
        acpi_limit = acpi_window_map(rsdp);
        (void)hal::acpi_parse_tables(rsdp, acpi_limit, g_acpi);
    }
    init_hpet();
    init_pm_timer();
    init_idt_and_pic();
    g_clock.set_publish_hook(vdso_publish_clock);
    bool tsc_armed = false;
    uint32_t lapic_base = 0;
    if (g_acpi.lapic_base >= 0xFEC00000ULL && g_acpi.lapic_base <= 0xFEFFF000ULL) {
        lapic_base = static_cast<uint32_t>(g_acpi.lapic_base);
    } else if (hal::x86::cpuid_native(nullptr, 0, 0).a >= 1u &&
               (hal::x86::cpuid_native(nullptr, 1, 0).d & (1u << 9)) != 0) {
        uint64_t msr = 0;
        if (hal::x86::rdmsr_native(nullptr, 0x1Bu, &msr)) {
            const uint64_t base = msr & 0x000FFFFFFFFFF000ULL;
            if (base >= 0xFEC00000ULL && base <= 0xFEFFF000ULL) lapic_base = static_cast<uint32_t>(base);
        }
    }
    if (lapic_base != 0) {
        g_lapic_base = lapic_base;
        g_lapic.init_boot(lapic_base, !g_acpi.x2apic_opt_out && !hal::cmdline_has(g_cmdline, "nox2apic"));
        init_cpu_records();
        tsc_armed = ref_active() && hal::x86::use_cycles_ref(g_clock, g_clock_hw, hal::x86::native_source(), g_cmdline, g_cpu.count());
        if (tsc_armed) g_clock.begin();
        g_lapic_timer.calibrate(g_lapic, g_hpet, ref_freq_hz());
        if (g_hpet.active && g_lapic_timer.active()) pit_stop();
        if (tsc_armed && (g_lapic_timer.active() || g_pm_timer.active)) g_clock.start(ref_freq_hz());
        else if (!tsc_armed) init_up_vdso_tsc();
        if (g_acpi.ioapic_base >= 0xFEC00000ULL && g_acpi.ioapic_base <= 0xFEFFF000ULL) {
            g_ioapic_base = static_cast<uint32_t>(g_acpi.ioapic_base);
            init_ioapic();
        }
    } else if (ref_active()) {
        tsc_armed = hal::x86::use_cycles_ref(g_clock, g_clock_hw, hal::x86::native_source(), g_cmdline, 1u);
        if (tsc_armed) {
            g_clock.begin();
            g_clock.start(ref_freq_hz());
        } else {
            init_up_vdso_tsc();
        }
    }
    acpi_window_unmap(acpi_limit);
    g_idle.init(hal::x86::native_source(), idle_use());

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    hal::x86::sideband_init(pci_read32, pci_write32);
    g_rdmsr_fixup_ok = hal::x86::rdmsr_fault_selftest();
    g_mtrr.init(hal::x86::native_source());
    init_fast_syscall();
    init_machine_check(0);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = console_write_screen,
        .timer_now = timer_now,
        .clock_source = []() -> const char* { return ref_active() ? g_clock.source() : "pit"; },
        .clock_rescale = clock_rescale,
        .timer_set_next = timer_set_next,
        .rtc_read_epoch = rtc_read_epoch,
        .register_callbacks = register_callbacks,
        .irq_enable = irq_enable,
        .aspace_create = aspace_create,
        .aspace_destroy = aspace_destroy,
        .aspace_map_page = aspace_map_page,
        .aspace_switch = aspace_switch,
        .phys_write = phys_write,
        .phys_zero = phys_zero,
        .copy_from_user = copy_from_user,
        .copy_to_user = copy_to_user,
        .task_init_context = task_init_context,
        .ctx_get_retval = ctx_get_retval,
        .ctx_set_retval = ctx_set_retval,
        .ctx_set_tls = ctx_set_tls,
        .ctx_get_tls = ctx_get_tls,
        .ctx_store = ctx_store,
        .ctx_load = ctx_load,
        .ctx_reg = ctx_reg,
        .ctx_set_reg = ctx_set_reg,
        .ctx_set_step = ctx_set_step,
        .task_grant_io = task_grant_io,
        .task_set_current = task_set_current,
        .task_run_current = task_run_current,
        .pci_read32 = pci_read32,
        .pci_write32 = pci_write32,
        .cpu_id = current_cpu_id,
        .cpu_start = cpu_start,
        .ipi_send = ipi_send,
        .cpu_idle = cpu_idle,
        .halt = halt,
        .shutdown = shutdown,
        .reboot = reboot,
        .aspace_query_page = aspace_query_page,
        .rtc_unix_secs = []() -> uint64_t {
            return hal::mc146818_unix_secs([](uint8_t reg) -> uint8_t { outb(0x70, reg); return inb(0x71); });
        },
        .pci_route_irq = pci_route_irq,
        .irq_of_line = irq_of_line,
        .irq_set_mode = irq_set_mode,
        .msi_alloc = msi_alloc,
        .msi_free = msi_free,
        .wait_for_interrupt = wait_for_interrupt,
        .idle_state = idle_state,
        .idle_enter = idle_enter,
        .idle_state_add = idle_state_add,
        .cpu_topology = hal::x86::cpu_topology_op,
        .boot_report = boot_report,
        .cpu_reg_read = hal::x86::cpu_reg_read_op,
        .cpu_reg_write = hal::x86::cpu_reg_write_op,
        .sideband_read = hal::x86::sideband_read_op,
        .mtrr_add = [](hal::PhysAddr base, uint64_t size, hal::MemCacheType type) -> int32_t {
            return g_mtrr.add(base, size, static_cast<hal::x86::MtrrType>(type));
        },
        .mtrr_del = [](int32_t handle) -> bool { return g_mtrr.del(handle); },
        .vm_query = vm_query_op,
        .vm_create = vm_create_op,
        .vm_destroy = vm_destroy_op,
        .vm_map_page = vm_map_page_op,
        .vm_get_regs = vm_get_regs_op,
        .vm_set_regs = vm_set_regs_op,
        .vm_run = vm_run_op,
    };

    (void)&probe_virtio_pci_io;

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = static_cast<uint32_t>(sizeof(hal::Word) * 8),
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = static_cast<hal::PhysAddr>(multiboot_info),
        .timer_freq_hz = ref_freq_hz(),
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem.begin(),
        .mem_region_count = g_mem.count(),
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = g_cpu.count(),
        .idle_ticks = !ref_active(),
        .console_kind = 3, // kConsoleCom1Io
        .console_io_port = kCom1,
        .console_irq = 4,
        .reserved_pad = 0,
        .console_phys = 0,
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "i386",
        .platform_name = "pc-bios",
        .fb_phys = g_vbe_fb_phys,
        .fb_width = g_vbe_fb_w,
        .fb_height = g_vbe_fb_h,
        .fb_pitch = g_vbe_fb_pitch,
        .fb_bpp = g_vbe_fb_bpp,
        .dev_vbase = kDevVirtBase,
        .dev_vsize = kDevVirtSize,
        .phys_map_base = kPhysMapBase,
        .acpi_lapic_base = static_cast<hal::PhysAddr>(g_acpi.lapic_base),
        .acpi_ioapic_base = static_cast<hal::PhysAddr>(g_acpi.ioapic_base),
        .acpi_ecam_base = static_cast<hal::PhysAddr>(g_acpi.ecam_base),
        .acpi_ecam_end_bus = g_acpi.ecam_end_bus,
        .acpi_ecam_start_bus = g_acpi.ecam_start_bus,
        .acpi_cpu_count = g_acpi.cpu_count ? g_cpu.count() + g_unreachable_cpus : 0u,
        .acpi_hpet_base = static_cast<hal::PhysAddr>(g_acpi.hpet_base),
        .acpi_hpet_hz = g_hpet.active ? g_hpet.freq_hz : 0ULL,
        .acpi_pm1a_cnt = g_acpi.pm1a_cnt,
        .acpi_s5_typa = g_acpi.s5_typa,
        .acpi_s5_valid = g_acpi.s5_valid,
        .acpi_aml_nodes = g_acpi.aml_nodes,
        .acpi_prt_count = g_acpi.prt_count,
        .acpi_rsdp = g_acpi.rsdp,
        .cmdline = g_cmdline,
        .acpi_bsp_apic_id = g_cpu[0].hw_id,
    };

    kern_main(ops, boot);
}
