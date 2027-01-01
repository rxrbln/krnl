// AArch64 HAL for QEMU virt and PINE A64+
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "hal/fdt.h"
#include "hw/uart16550.h"
#include "abi/endian.h"
#include "abi/vdso.h"
#include "abi/ring.h"
#include "../../common/arm_el2.h"
#include "../../common/arm_gic.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/cmdline.h"
#include "../../common/acpi.h"
#include "../../common/fdt_cpus.h"
#include "../../common/fdt_platform.h"
#include "../../common/report.h"
#include "../../common/direct_map.h"
#include "../../common/percpu.h"
#include "../../common/pl011.h"
#include "../../common/psci.h"
#include "../../common/sunxi_rtc.h"
#include "../../common/usercopy.h"
#include "../direct_map.h"

#ifdef KRNL_PINE_A64_PLUS
#include "../pine-a64-plus/audio.h"
#include "../pine-a64-plus/boot_screen.h"
#include "../pine-a64-plus/gpu.h"
#include "../pine-a64-plus/power.h"
#include "../pine-a64-plus/platform.h"
#endif
#ifdef KRNL_RASPI
#include "../raspi/platform.h"
#include "../raspi/pcie.h"
#include "../../common/bcm2835_intc.h"
#endif
#ifdef KRNL_RK3326_R36S
#include "../rk3326-r36s/platform.h"
#endif
#ifdef KRNL_APPLE_SILICON
#include "../../common/apple_s5l_uart.h"
#include "../../common/apple_aic.h"
#include "../../common/apple_dart.h"
#include "../apple-silicon/platform.h"
#include "../apple-silicon/pcie.h"
#endif

extern "C" {

extern char _kernel_start[];
extern char _data_start[];
extern char _kernel_end[];
void hal_vectors();
#ifdef KRNL_APPLE_SILICON
void hal_apple_vectors();
#endif
extern const uint64_t hal_secondary_start_pa;
extern const uint64_t hal_kernel_phys_start_pa;
extern const uint64_t hal_boot_data_start_pa;
extern const uint64_t hal_boot_data_end_pa;
#ifdef KRNL_RASPI
extern const uint64_t hal_raspi_spin_entry_pa;
extern const uint64_t hal_raspi_cpu_pa_addr;
#endif
extern const uint64_t hal_boot_l0_pa;
int64_t hal_psci_suspend(uint64_t function, uint64_t state, void* context, bool smc);
int64_t hal_s3_psci_enter(void* ctx, uint64_t ctx_pa, uint64_t psci_func, uint64_t arg1, bool smc);
int32_t hal_s4_snapshot_enter(void* ctx);
void hal_s4_resume_entry();
extern const uint8_t hal_s4_restore_trampoline_start[];
extern const uint8_t hal_s4_restore_trampoline_end[];
[[noreturn]] void hal_enter_user_mode_asm(const void* frame);
}

namespace {
using aarch64::kDirectBase;

#ifdef KRNL_PINE_A64_PLUS
constexpr bool kPine = true;
pine::BootScreen g_screen;
pine::Platform g_platform;
pine::audio::Status g_audio_status = pine::audio::Status::disabled;
bool g_mali_clock_failed = false;
bool g_dw_apb_uart = true;

void boot_report(void (*put)(const char*, size_t)) {
    constexpr char kSupplyFailed[] = "[hal] PINE A64+ audio: AXP803 headphone supply unavailable\n";
    constexpr char kPllFailed[] = "[hal] PINE A64+ audio: PLL did not lock\n";
    constexpr char kAudioReady[] = "[hal] PINE A64+ audio: headphone supply and PLL ready\n";
    constexpr char kMaliPllFailed[] = "[hal] PINE A64+ Mali: GPU PLL did not lock\n";
    if (g_mali_clock_failed) put(kMaliPllFailed, sizeof(kMaliPllFailed) - 1);
    switch (g_audio_status) {
    case pine::audio::Status::supply_failed:
        put(kSupplyFailed, sizeof(kSupplyFailed) - 1);
        break;
    case pine::audio::Status::pll_failed:
        put(kPllFailed, sizeof(kPllFailed) - 1);
        break;
    case pine::audio::Status::ready:
        put(kAudioReady, sizeof(kAudioReady) - 1);
        break;
    case pine::audio::Status::disabled:
        break;
    }
}
#else
constexpr bool kPine = false;
#if defined(KRNL_RASPI) || defined(KRNL_RK3326_R36S) || defined(KRNL_APPLE_SILICON)
void boot_report(void (*put)(const char*, size_t)) {
    if (!hal::fdt::g_platform_dropped) return;
    hal::Report{put}.s("[hal] WARNING: platform device table full, devices dropped: ").u(
        static_cast<uint32_t>(hal::fdt::g_platform_dropped)).s("\n");
}
#endif
#endif
#ifdef KRNL_RASPI
constexpr bool kRaspi = true;
raspi::Mailbox g_raspi_mbox;
raspi::MboxFb g_raspi_fb;
raspi::PcieRc g_raspi_pcie;
raspi::Platform g_raspi;
hal::bcm::Bcm2835Intc g_bcm_intc;
hal::bcm::Bcm2836Local g_bcm_local; // base 0: the chip has a GIC
#else
constexpr bool kRaspi = false;
#endif
#ifdef KRNL_RK3326_R36S
constexpr bool kRk3326 = true;
#else
constexpr bool kRk3326 = false;
#endif
#ifdef KRNL_APPLE_SILICON
constexpr bool kAppleSilicon = true;
apple_silicon::PlatformInfo g_apple_plat{};
hal::apple::AppleAic g_apple_aic{};
apple_silicon::PcieRc g_apple_pcie{};
bool g_use_apple_aic = false;
bool g_apple_s5l_uart = false;

// Dedicated vector table for Apple Silicon: routes EL0/EL1 FIQ (kind 4/5) for timer and fast IPI.
asm(
    ".pushsection .text, \"ax\"\n"
    ".macro APL_SAVE_REGS\n"
    "  sub  sp, sp, #272\n"
    "  stp  x0,  x1,  [sp, #0]\n"
    "  stp  x2,  x3,  [sp, #16]\n"
    "  stp  x4,  x5,  [sp, #32]\n"
    "  stp  x6,  x7,  [sp, #48]\n"
    "  stp  x8,  x9,  [sp, #64]\n"
    "  stp  x10, x11, [sp, #80]\n"
    "  stp  x12, x13, [sp, #96]\n"
    "  stp  x14, x15, [sp, #112]\n"
    "  stp  x16, x17, [sp, #128]\n"
    "  stp  x18, x19, [sp, #144]\n"
    "  stp  x20, x21, [sp, #160]\n"
    "  stp  x22, x23, [sp, #176]\n"
    "  stp  x24, x25, [sp, #192]\n"
    "  stp  x26, x27, [sp, #208]\n"
    "  stp  x28, x29, [sp, #224]\n"
    "  mrs  x0,  sp_el0\n"
    "  stp  x30, x0,  [sp, #240]\n"
    "  mrs  x0,  elr_el1\n"
    "  mrs  x1,  spsr_el1\n"
    "  stp  x0,  x1,  [sp, #256]\n"
    ".endm\n"
    ".macro APL_RESTORE_REGS\n"
    "  ldp  x0,  x1,  [sp, #256]\n"
    "  msr  elr_el1,  x0\n"
    "  msr  spsr_el1, x1\n"
    "  ldp  x30, x0,  [sp, #240]\n"
    "  msr  sp_el0,   x0\n"
    "  ldp  x28, x29, [sp, #224]\n"
    "  ldp  x26, x27, [sp, #208]\n"
    "  ldp  x24, x25, [sp, #192]\n"
    "  ldp  x22, x23, [sp, #176]\n"
    "  ldp  x20, x21, [sp, #160]\n"
    "  ldp  x18, x19, [sp, #144]\n"
    "  ldp  x16, x17, [sp, #128]\n"
    "  ldp  x14, x15, [sp, #112]\n"
    "  ldp  x12, x13, [sp, #96]\n"
    "  ldp  x10, x11, [sp, #80]\n"
    "  ldp  x8,  x9,  [sp, #64]\n"
    "  ldp  x6,  x7,  [sp, #48]\n"
    "  ldp  x4,  x5,  [sp, #32]\n"
    "  ldp  x2,  x3,  [sp, #16]\n"
    "  ldp  x0,  x1,  [sp, #0]\n"
    "  add  sp,  sp,  #272\n"
    "  eret\n"
    ".endm\n"
    ".balign 2048\n"
    ".global hal_apple_vectors\n"
    "hal_apple_vectors:\n"
    "  .balign 128\n  b .Lapl_el1_sync\n"
    "  .balign 128\n  b .Lapl_el1_irq\n"
    "  .balign 128\n  b .Lapl_el1_fiq\n"
    "  .balign 128\n  b .Lapl_el1_sync\n"
    "  .balign 128\n  b .Lapl_el1_sync\n"
    "  .balign 128\n  b .Lapl_el1_irq\n"
    "  .balign 128\n  b .Lapl_el1_fiq\n"
    "  .balign 128\n  b .Lapl_el1_sync\n"
    "  .balign 128\n  b .Lapl_el0_sync\n"
    "  .balign 128\n  b .Lapl_el0_irq\n"
    "  .balign 128\n  b .Lapl_el0_fiq\n"
    "  .balign 128\n  b .Lapl_el0_sync\n"
    "  .balign 128\n  b .Lapl_el0_sync\n"
    "  .balign 128\n  b .Lapl_el0_irq\n"
    "  .balign 128\n  b .Lapl_el0_fiq\n"
    "  .balign 128\n  b .Lapl_el0_sync\n"
    ".Lapl_el0_sync:\n  APL_SAVE_REGS\n  mov x0, sp\n  mov x1, #0\n  bl hal_trap_handler\n  APL_RESTORE_REGS\n"
    ".Lapl_el0_irq:\n   APL_SAVE_REGS\n  mov x0, sp\n  mov x1, #1\n  bl hal_trap_handler\n  APL_RESTORE_REGS\n"
    ".Lapl_el1_sync:\n  APL_SAVE_REGS\n  mov x0, sp\n  mov x1, #2\n  bl hal_trap_handler\n  APL_RESTORE_REGS\n"
    ".Lapl_el1_irq:\n   APL_SAVE_REGS\n  mov x0, sp\n  mov x1, #3\n  bl hal_trap_handler\n  APL_RESTORE_REGS\n"
    ".Lapl_el0_fiq:\n   APL_SAVE_REGS\n  mov x0, sp\n  mov x1, #4\n  bl hal_trap_handler\n  APL_RESTORE_REGS\n"
    ".Lapl_el1_fiq:\n   APL_SAVE_REGS\n  mov x0, sp\n  mov x1, #5\n  bl hal_trap_handler\n  APL_RESTORE_REGS\n"
    ".popsection\n"
);
#else
constexpr bool kAppleSilicon = false;
#endif
constexpr uintptr_t kPl031 = kDirectBase + 0x09010000; // clock of the virtual machine
constexpr uintptr_t kUartBase = kDirectBase + (kPine ? 0x01c28000 : kRk3326 ? 0xff160000 : 0x09000000);

constexpr uint32_t kIpiSgi   = 0;
constexpr uint32_t kTimerIrq = 30;
constexpr uint32_t kLocalIrqs = (1u << kIpiSgi) | (1u << kTimerIrq);
constexpr uint32_t kUartIrq = kPine ? 32 : kRk3326 ? 49 : 33;

hal::arm::Gic g_gic;
uintptr_t g_gicd_base = 0;
// What the firmware tells of the GIC's virtualization: GICH_* and GICV_* of a GICv2, and the maintenance interrupt (0: none)
uint64_t g_gic_control = 0, g_gic_virtual_cpu = 0;
uint32_t g_gic_maintenance = 0;
uint32_t g_local_irqs = kLocalIrqs;
uintptr_t g_uart_base = kUartBase;
uint32_t g_uart_irq = kUartIrq;
uint32_t g_uart_shift = 0, g_uart_width = 1; // of a 16550: the distance of its registers and the bytes of an access
[[maybe_unused]] uint32_t g_console_kind = kRk3326 ? abi::kConsoleDwApbMmio
                                         : kAppleSilicon ? abi::kConsoleAppleS5lMmio
                                         : abi::kConsolePl011Mmio;
uint32_t g_ecam_buses = (kPine || kRaspi || kRk3326 || kAppleSilicon) ? 0 : 256;
uintptr_t g_ecam_base = (kPine || kRaspi || kRk3326 || kAppleSilicon) ? 0 : 0x4010000000ULL;
uintptr_t g_pci_io = 0; // where port 0 of PCI I/O space is in memory, 0: nowhere
uintptr_t g_virtio_mmio_base = (kPine || kRaspi || kRk3326 || kAppleSilicon) ? 0 : 0x0a000000ULL;
hal::PlatformDevice g_fdt_devs[32]{};
size_t g_fdt_dev_count = 0;
hal::fdt::DiscoveredSimpleFb g_fdt_fb{};
hal::AcpiInfo g_acpi{};
bool g_have_acpi = false;

struct TrapFrame;

struct alignas(64) Cpu {
    uint64_t stack_top; // read by hal_secondary_start with the MMU off
    uint64_t hw_id;     // MPIDR affinity
    uint64_t release_addr; // DTB spin-table cpu-release-addr (0 if PSCI)
    uint32_t id;
    hal::AspaceId aspace;        // address space of the current task
    hal::AspaceId loaded_aspace; // address space in TTBR0
    TrapFrame* task;
    hal::TaskContext* ctx;
    bool stepping; // MDSCR_EL1.SS
    bool el2;      // started in EL2, which keeps the stub that runs guests
    bool started;  // brought online via cpu_start
    volatile uint32_t ap_entered;
    volatile uint32_t drop_ttbr0; // set when a remote aspace_destroy asks this CPU to drop TTBR0_EL1
    void* guest;   // the vCPU whose translations the TLB holds
    hal::arm::GicCpu gic;
    hal::CpuTopology topo;
    alignas(64) uint64_t suspend[24]; // registers over a power-down, see hal_psci_suspend
    void (*entry)(hal::CpuId);
    alignas(16) uint8_t stack[16384]; // secondary CPUs only, the boot CPU keeps its boot stack
};
static_assert(__builtin_offsetof(Cpu, stack_top) == 0);
hal::PerCpu<Cpu> g_cpu;
hal::psci::Psci g_psci;

void init_cpu_record(Cpu& c, uint32_t id, uint64_t hw_id) {
    c.stack_top = reinterpret_cast<uint64_t>(&c.stack[sizeof(c.stack)]);
    c.id = id;
    c.hw_id = hw_id;
    c.aspace = hal::kInvalidAspace;
    c.loaded_aspace = 0xFFFFFFFFu;
    c.drop_ttbr0 = 0u;
}

// TPIDR_EL1 holds the calling CPU's record.
inline Cpu& this_cpu() {
    Cpu* c;
    asm volatile("mrs %0, tpidr_el1" : "=r"(c));
    return *c;
}
inline void set_this_cpu(Cpu& c) { asm volatile("msr tpidr_el1, %0" : : "r"(&c)); }

hal::CpuId current_cpu_id() { return this_cpu().id; }

constexpr uintptr_t kUserVirtBase = 0x0000001000000000ULL; // L1[64] (64 GiB)
constexpr size_t    kUserL1First  = kUserVirtBase >> 30;
constexpr size_t    kUserL1Count  = 256;                   // 256 GiB per process, L2/L3 tables allocated on demand
constexpr size_t    kUserVirtSize = kUserL1Count << 30;
constexpr size_t    kDevL1First   = kUserL1First + kUserL1Count; // Device-mapping window (PCI BARs) after the user window
constexpr size_t    kDevL1Count   = 16;                    // 16 GiB, L2/L3 tables allocated on demand
constexpr uintptr_t kDevVirtBase  = kUserVirtBase + kUserVirtSize;
constexpr size_t    kDevVirtSize  = kDevL1Count << 30;
static_assert(kDevL1First + kDevL1Count <= 512, "TTBR0 translates 39 bits (kernel_tcr)");
static_assert(kDevVirtBase - 4096 == abi::kVdsoClockAddr, "programs read the vDSO page at the top of the user window");

inline uint32_t mmio_read32(uintptr_t addr) {
    return *reinterpret_cast<volatile uint32_t*>(addr);
}

inline void mmio_write32(uintptr_t addr, uint32_t val) {
    *reinterpret_cast<volatile uint32_t*>(addr) = val;
}

void uart_putc_raw(char c) {
#ifdef KRNL_APPLE_SILICON
    if (g_apple_s5l_uart) {
        hal::apple_s5l::putc(g_uart_base, c);
        return;
    }
#endif
#if defined(KRNL_PINE_A64_PLUS) || defined(KRNL_RK3326_R36S)
#ifdef KRNL_PINE_A64_PLUS
    if (g_dw_apb_uart) {
#else
    if (true) {
#endif
        // U-Boot configured the baud rate and pins. A missing clock must not stall logging.
        for (unsigned retry = 0; retry < 10000; ++retry) {
            if (mmio_read32(g_uart_base + 0x14) & (1u << 5)) {
                mmio_write32(g_uart_base, static_cast<uint8_t>(c));
                break;
            }
        }
        return;
    }
#endif
    if (g_console_kind == abi::kConsole16550Mmio || g_console_kind == abi::kConsoleDwApbMmio ||
        g_console_kind == abi::kConsoleBcmAuxMmio) {
        const auto reg = [](uint32_t n) { return g_uart_base + (static_cast<uintptr_t>(n) << g_uart_shift); };
        const auto status = [&reg] {
            return g_uart_width == 4 ? mmio_read32(reg(hw::kUartLsr)) : *reinterpret_cast<volatile uint8_t*>(reg(hw::kUartLsr));
        };
        for (uint32_t i = 0; i < 1000000u && !(status() & hw::kUartLsrThre); ++i) {}
        if (g_uart_width == 4) mmio_write32(reg(hw::kUartThr), static_cast<uint8_t>(c));
        else *reinterpret_cast<volatile uint8_t*>(reg(hw::kUartThr)) = static_cast<uint8_t>(c);
        return;
    }
    hal::pl011::putc_raw(g_uart_base, c);
}

void console_putc(char c) {
#ifdef KRNL_PINE_A64_PLUS
    g_screen.write(&c, 1);
#endif
    if (c == '\n') uart_putc_raw('\r');
    uart_putc_raw(c);
}

void console_write(const char* str, size_t len) {
#ifdef KRNL_PINE_A64_PLUS
    g_screen.write(str, len);
#endif
    for (size_t i = 0; i < len; ++i) {
        if (str[i] == '\n') uart_putc_raw('\r');
        uart_putc_raw(str[i]);
    }
}

uint64_t timer_freq() {
    uint64_t f;
    asm volatile("mrs %0, cntfrq_el0" : "=r"(f));
    return f;
}

// A64 UNKNOWN1 affects both the physical and virtual counter during carries.
constexpr uint32_t kCounterRetryMask = kPine ? 0x3ffu : 0u;

uint64_t timer_now() {
    return abi::read_stable_counter(kCounterRetryMask, [] {
        uint64_t t;
        asm volatile("mrs %0, cntpct_el0" : "=r"(t));
        return t;
    });
}

void timer_set_next(uint64_t deadline_ticks) {
#ifdef KRNL_PINE_A64_PLUS
    if (!this_cpu().id) deadline_ticks = pine::power::deadline(deadline_ticks);
#endif
    asm volatile("msr cntp_cval_el0, %0" : : "r"(deadline_ticks));
    uint64_t ctl = 1;
    asm volatile("msr cntp_ctl_el0, %0" : : "r"(ctl));
    asm volatile("isb");
}

hal::MemMap g_mem{(kRaspi || kRk3326) ? 0x08000000ULL : 0x48000000ULL, kDirectBase};
hal::BootModule g_boot_modules[hal::kMaxBootModules];

bool irq_enable(hal::IrqId irq) {
#ifdef KRNL_APPLE_SILICON
    if (g_use_apple_aic) {
        if (irq >= g_apple_aic.total_irqs()) return false;
        g_apple_aic.set_target_cpu(irq, 0u);
        g_apple_aic.enable_irq(irq);
        return true;
    }
#endif
#ifdef KRNL_RASPI
    if (g_bcm_local.base) return g_bcm_intc.enable(irq);
#endif
    if (irq >= g_gic.lines()) return false;
    g_gic.enable(irq, g_cpu[0].gic);
#ifdef KRNL_RASPI
    g_raspi.unmask(irq);
#endif
    return true;
}

// The interrupts every CPU has for itself; false: this CPU cannot take any
bool init_cpu_irqs(Cpu& me) {
#ifdef KRNL_APPLE_SILICON
    if (g_use_apple_aic) {
        g_apple_aic.init_cpu();
        return true;
    }
#endif
#ifdef KRNL_RASPI
    if (g_bcm_local.base) {
        g_bcm_local.init_cpu(static_cast<uint32_t>(me.hw_id & 3u));
        return true;
    }
#endif
    return g_gic.init_cpu(me.gic, g_local_irqs);
}

hal::PhysAddr probe_virtio_mmio(uint32_t want_dev_id) {
    if (!g_virtio_mmio_base) return 0;
    for (uint32_t i = 0; i < 32; ++i) {
        const uintptr_t base = g_virtio_mmio_base + static_cast<uintptr_t>(i) * 0x200ULL;
        const uint32_t magic = mmio_read32(kDirectBase + base + 0x00), dev_id = mmio_read32(kDirectBase + base + 0x08);
        if (magic == 0x74726976u && dev_id == want_dev_id) {
            return static_cast<hal::PhysAddr>(base);
        }
    }
    return 0;
}

[[maybe_unused]] hal::fdt::FdtView g_pci_tree{}; // with the generic PCI host

void discover_dtb_memory(uintptr_t dtb_addr) {
    g_mem.clear();
    // RAM up to the image end, rounded to the 2 MiB kernel mapping granule, stays reserved.
    const uintptr_t reserved_end = ((reinterpret_cast<uintptr_t>(_kernel_end) - kDirectBase) + 0x1FFFFFu) & ~uintptr_t{0x1FFFFF};
    hal::fdt::FdtView fdt;
    if (hal::fdt::FdtView::parse(kDirectBase + dtb_addr, fdt)) {
        (void)hal::fdt::discover_memory(fdt, reserved_end, [](uint64_t base, uint64_t size) {
            g_mem.add(base, size);
        });
        hal::fdt::DiscoveredEcam ecam{};
        if (!kPine && !kRaspi && !kRk3326 && !kAppleSilicon && hal::fdt::discover_ecam(fdt, ecam)) {
            g_ecam_base = static_cast<uintptr_t>(ecam.base);
            g_ecam_buses = ecam.buses;
            g_pci_tree = fdt;
            if (ecam.io_size) g_pci_io = static_cast<uintptr_t>(ecam.io_cpu - ecam.io_bus);
        }
        hal::fdt::DiscoveredUart uart{};
        if (hal::fdt::discover_stdout_uart(fdt, uart)) {
            if (uart.kind == hal::fdt::UartKind::kPl011) {
                g_uart_base = kDirectBase + static_cast<uintptr_t>(uart.base);
                g_console_kind = abi::kConsolePl011Mmio;
#ifdef KRNL_PINE_A64_PLUS
                g_dw_apb_uart = false;
#endif
                if (uart.irq != 0) g_uart_irq = uart.irq;
            }
#ifdef KRNL_APPLE_SILICON
            else if (uart.kind == hal::fdt::UartKind::kAppleS5l) {
                g_uart_base = kDirectBase + static_cast<uintptr_t>(uart.base);
                g_console_kind = abi::kConsoleAppleS5lMmio;
                g_apple_s5l_uart = true;
                if (uart.irq != 0) g_uart_irq = uart.irq;
            }
#endif
        }
        hal::fdt::DiscoveredIntc intc{};
        if (hal::fdt::discover_intc(fdt, intc) && intc.kind == hal::fdt::IntcKind::kGicV2 &&
            intc.base0 != 0 && intc.base1 != 0) {
            g_gicd_base = kDirectBase + static_cast<uintptr_t>(intc.base0);
            g_gic.set_v2(g_gicd_base,
                         kDirectBase + static_cast<uintptr_t>(intc.base1));
        }
        bool found_virtio = false;
        fdt.walk([&](const hal::fdt::Node& n) {
            if (!n.is_okay()) return;
            const bool gic_v3 = n.has_compatible("arm,gic-v3");
            if (gic_v3 || n.has_compatible("arm,gic-400") || n.has_compatible("arm,cortex-a15-gic")) {
                // Its own interrupt is the maintenance interrupt: the kind (1: private, from 16 on), the number, the trigger
                constexpr uint32_t kCell = sizeof(uint32_t);
                uint64_t size = 0;
                if (n.interrupts_len >= 3 * kCell)
                    g_gic_maintenance = (abi::rd_be32(n.interrupts_data) == 1 ? hw::gic::kSgis : hw::gic::kPrivate) + abi::rd_be32(n.interrupts_data + kCell);
                if (!gic_v3 && !(n.get_reg_phys(2, g_gic_control, size) && n.get_reg_phys(3, g_gic_virtual_cpu, size))) g_gic_control = 0;
            }
            if (gic_v3) {
                uint64_t addr = 0, size = 0;
                if (!n.get_reg_phys(0, addr, size) || addr == 0) return;
                g_gicd_base = kDirectBase + static_cast<uintptr_t>(addr);
                g_gic.set_v3(g_gicd_base);
                for (uint32_t i = 1; i <= n.redist_regions && n.get_reg_phys(i, addr, size); ++i) {
                    (void)g_gic.add_redist_region(kDirectBase + static_cast<uintptr_t>(addr), size);
                }
            } else if (!kPine && !kRaspi && !kRk3326 && !kAppleSilicon && n.has_compatible("virtio,mmio")) {
                uint64_t addr = 0, sz = 0;
                if (n.get_reg_phys(0, addr, sz) && addr != 0) {
                    if (!found_virtio || static_cast<uintptr_t>(addr) < g_virtio_mmio_base) {
                        g_virtio_mmio_base = static_cast<uintptr_t>(addr);
                        found_virtio = true;
                    }
                }
            }
        });
    }

    if (g_mem.count() == 0) {
        g_mem.add(reserved_end, 64 * 1024 * 1024);
    }
}

// All RAM and MMIO are mapped through TTBR1 (kDirectBase + pa); TTBR0 is pure user space.
constexpr uint64_t kDirectMax   = 1ULL << 48;
constexpr uint64_t kIdentityMax = 64ULL << 30;

uintptr_t phys_ptr(hal::PhysAddr pa) { return static_cast<uintptr_t>(kDirectBase + pa); }
uint64_t ptr_phys(const void* p) { return reinterpret_cast<uint64_t>(p) - kDirectBase; } // of a phys_ptr()

alignas(4096) uint64_t g_direct_l0[512];
alignas(4096) uint64_t g_direct_l1[512]; // the first 512 GiB
alignas(4096) uint64_t g_kern_l1[512];
alignas(4096) uint64_t g_kern_l2[512];
alignas(4096) uint64_t g_tail_l2[512]; // last, partly used GiB of RAM
#ifdef KRNL_RASPI
alignas(4096) uint64_t g_mmio_l2[512]; // the GiB that the devices of the BCM2711 share with RAM
#endif
#ifdef KRNL_PINE_A64_PLUS
alignas(4096) uint64_t g_screen_l2[512];
#endif
// Per-process root table; the user window's first L2 and L3 hang off l1[kUserL1First]. IDs double as ASIDs.
struct AspaceRec {
    uint64_t* l1;
};
hal::AspaceRegistry<AspaceRec> g_aspaces;
uint32_t g_asid_bits = 8;

constexpr uint64_t kDescValid = 1ULL << 0;
constexpr uint64_t kDescTable = 1ULL << 1;
constexpr uint64_t kDescPage  = 1ULL << 1;
constexpr uint64_t kAttrDev   = 0ULL << 2;
constexpr uint64_t kAttrNorm  = 1ULL << 2;
constexpr uint64_t kAttrNc    = 2ULL << 2; // Normal Non-cacheable (write-combining)
constexpr uint64_t kMair      = 0x000000000044FF00ULL; // Attr0 Device-nGnRnE, Attr1 Normal WB, Attr2 Normal NC
constexpr uint64_t kApEl1Rw   = 0ULL << 6;
constexpr uint64_t kApEl0Rw   = 1ULL << 6;
constexpr uint64_t kApEl0Ro   = 3ULL << 6;
constexpr uint64_t kShInner   = 3ULL << 8;
constexpr uint64_t kAf        = 1ULL << 10;
constexpr uint64_t kNg        = 1ULL << 11; // Non-Global (tagged by TTBR0_EL1.ASID)
constexpr uint64_t kPxn       = 1ULL << 53;
constexpr uint64_t kUxn       = 1ULL << 54;
constexpr uint64_t kRamAttr   = kDescValid | kAttrNorm | kApEl1Rw | kShInner | kAf | kUxn; // EL1-only block
constexpr uint64_t kRamBase   = (kRaspi || kRk3326) ? 0x00000000ULL : 0x40000000ULL;
constexpr uint64_t kBlock2M   = 0x200000ULL;
uint64_t g_ram_end = kRamBase; // end of the identity-mapped RAM
uint64_t g_dma_base = 0, g_dma_end = 0;

bool uncached_ram(uint64_t pa) { return pa >= g_dma_base && pa < g_dma_end; }
uint64_t ram_attrs(uint64_t pa) {
    return uncached_ram(pa) ? (kRamAttr & ~kAttrNorm) | kAttrNc : kRamAttr;
}

#ifdef KRNL_PINE_A64_PLUS
void screen_write(const char* text, size_t size) {
    g_screen.write(text, size);
}

void init_boot_screen() {
    if (!g_screen.phys) return;
    // U-Boot's scanout lives at the top of DRAM, outside the allocator's cached map.
    constexpr size_t kScreenSlot = kUserL1First - 1;
    const uint64_t start = g_screen.phys & ~(kBlock2M - 1);
    for (size_t i = 0; start + i * kBlock2M < g_screen.phys + g_screen.size; ++i)
        g_screen_l2[i] = (start + i * kBlock2M) | kDescValid | kAttrNc | kApEl1Rw | kShInner | kAf | kPxn | kUxn;
    g_kern_l1[kScreenSlot] = ptr_phys(g_screen_l2) | kDescValid | kDescTable;
    asm volatile("dsb ishst; isb" ::: "memory");
    g_screen.attach((kScreenSlot << 30) + g_screen.phys - start);
    constexpr char kBanner[] = "krnl on PINE A64+\n";
    screen_write(kBanner, sizeof(kBanner) - 1);
}
#endif

// MMU, data and instruction cache; programs may read the cache geometry (UCT) and maintain code they wrote (UCI)
constexpr uint64_t kSctlrOn = (1ULL << 0) | (1ULL << 2) | (1ULL << 12) | (1ULL << 15) | (1ULL << 26);
constexpr uint64_t kSctlrSpan = 1ULL << 23; // exceptions leave PSTATE.PAN alone

// With PAN (ID_AA64MMFR1_EL1, Armv8.1) the kernel cannot use a user address by accident: it copies through its own map.
void sctlr_on() {
    uint64_t sctlr, mmfr1;
    asm volatile("mrs %0, sctlr_el1; mrs %1, id_aa64mmfr1_el1" : "=r"(sctlr), "=r"(mmfr1));
    const bool pan = ((mmfr1 >> 20) & 0xFu) != 0;
    if (pan) sctlr &= ~kSctlrSpan;
    asm volatile("msr sctlr_el1, %0; isb" : : "r"(sctlr | kSctlrOn) : "memory");
    if (pan) asm volatile(".inst 0xd500419f" ::: "memory"); // msr pan, #1
}

// 16-bit ASIDs (TCR.AS) when ID_AA64MMFR0_EL1.ASIDBits reports them.
uint64_t kernel_tcr() {
    uint64_t mmfr0;
    asm volatile("mrs %0, id_aa64mmfr0_el1" : "=r"(mmfr0));
    const bool asid16 = ((mmfr0 >> 4) & 0xFu) == 2u;
    uint64_t pa_bits = mmfr0 & 0xFu;
    if (pa_bits > 5u) pa_bits = 5u; // 48 bits
    return (25ULL << 0) | (1ULL << 8) | (1ULL << 10) | (3ULL << 12) |                                         // TTBR0: 39 bits
           (16ULL << 16) | (1ULL << 24) | (1ULL << 26) | (3ULL << 28) | (2ULL << 30) |                        // TTBR1: 48 bits
           (pa_bits << 32) | (asid16 ? 1ULL << 36 : 0ULL);
}

#ifdef KRNL_RASPI
// Whole GiB, or the blocks at the end of the first one, which g_kern_l2 has for RAM too, or of another
void map_mmio(const raspi::Mmio& m) {
    constexpr uint64_t kGiB = raspi::kGiB, kDevice = kDescValid | kAttrDev | kApEl1Rw | kAf | kPxn | kUxn;
    if (m.size % kGiB == 0) {
        for (uint64_t pa = m.base; pa < m.base + m.size; pa += kGiB) g_direct_l1[pa >> 30] = pa | kDevice;
        return;
    }
    uint64_t* const l2 = m.base < kGiB ? g_kern_l2 : g_mmio_l2;
    for (uint64_t pa = m.base; pa < m.base + m.size; pa += kBlock2M) l2[pa % kGiB / kBlock2M] = pa | kDevice;
    g_direct_l1[m.base >> 30] = ptr_phys(l2) | kDescValid | kDescTable;
}
#endif

void init_aarch64_mmu() {
    if (kRaspi || kRk3326) {
        // RAM at L1[0] ([0..128 MiB) initially), SoC Device MMIO at L1[3] ([3..4 GiB)).
        g_direct_l1[0] = ptr_phys(&g_kern_l2[0]) | kDescValid | kDescTable;
#ifdef KRNL_RASPI
        for (const raspi::Mmio& m : raspi::g_board->mmio) map_mmio(m);
#else
        g_direct_l1[3] = 0xC0000000ULL | kDescValid | kAttrDev | kApEl1Rw | kAf | kPxn | kUxn;
#endif
    } else {
        // TTBR1 maps [0..1 GiB) Device MMIO and [1..1.125 GiB) RAM initially; TTBR0 is empty (pure user space).
        g_direct_l1[0] = 0x00000000ULL | kDescValid | kAttrDev | kApEl1Rw | kAf | kPxn | kUxn;
        g_direct_l1[1] = ptr_phys(&g_kern_l2[0]) | kDescValid | kDescTable;
    }
    for (size_t i = 0; i < 64; ++i) {
        const uint64_t pa = kRamBase + i * kBlock2M;
        g_kern_l2[i] = pa | ram_attrs(pa);
    }
    g_direct_l0[0] = ptr_phys(&g_direct_l1[0]) | kDescValid | kDescTable;

    const uint64_t mair = kMair;
    const uint64_t tcr = kernel_tcr();

    asm volatile("msr mair_el1, %0" : : "r"(mair));
    asm volatile("msr tcr_el1, %0" : : "r"(tcr));
    g_asid_bits = (tcr & (1ULL << 36)) ? 16u : 8u;
    asm volatile("msr ttbr0_el1, %0" : : "r"(ptr_phys(&g_kern_l1[0])));
    asm volatile("msr ttbr1_el1, %0" : : "r"(ptr_phys(&g_direct_l0[0])));
    asm volatile("tlbi vmalle1; dsb ish; isb" ::: "memory");
    sctlr_on();
    const uint64_t cpacr = (3ULL << 20); // FPEN = 0b11: enable EL0/EL1 hardware FP/SIMD
    asm volatile("msr cpacr_el1, %0; isb" : : "r"(cpacr) : "memory");
}

struct PageFmt {
    static constexpr bool kGiant = true;
    uint64_t table(uint64_t pa) const { return pa | kDescValid | kDescTable; }
    uint64_t block(uint64_t pa) const { return pa | kRamAttr; }
    bool valid(uint64_t e) const { return (e & kDescValid) != 0; }
    uint64_t* next(uint64_t e) const {
        return (e & 3u) == 3u ? reinterpret_cast<uint64_t*>(phys_ptr(e & 0x0000FFFFFFFFF000ULL)) : nullptr;
    }
};

size_t g_early_l1 = 0; // the GiB that map_early() gave a table

// For what is read before map_ram(): the 2 MiB blocks of [from, to) in the first GiB of RAM or in one other.
void map_early(uint64_t from, uint64_t to) {
    constexpr uint64_t kGiB = 1ULL << 30;
    const uint64_t base = from & ~(kGiB - 1u);
    const bool first = base == kRamBase;
    if (from < kRamBase || from >= kIdentityMax || (!first && g_direct_l1[base >> 30] != 0)) return;
    uint64_t* const l2 = first ? g_kern_l2 : g_tail_l2;
    for (uint64_t pa = from & ~(kBlock2M - 1u); pa < to && pa - base < kGiB; pa += kBlock2M)
        l2[(pa - base) / kBlock2M] = pa | (first ? ram_attrs(pa) : kRamAttr);
    if (!first) {
        g_early_l1 = base >> 30;
        g_direct_l1[g_early_l1] = ptr_phys(&g_tail_l2[0]) | kDescValid | kDescTable;
    }
    asm volatile("dsb ishst; isb" ::: "memory");
}

// Maps all RAM the device tree describes into TTBR1 (kDirectBase + pa).
void map_ram() {
    constexpr uint64_t kGiB = 1ULL << 30, kDevice = kDescValid | kAttrDev | kApEl1Rw | kAf | kPxn | kUxn;
    if (g_early_l1) { // a table may become a block: break before make
        g_direct_l1[g_early_l1] = 0;
        for (uint64_t& e : g_tail_l2) e = 0;
        asm volatile("dsb ishst; tlbi vmalle1; dsb ish; isb" ::: "memory");
    }
    g_mem.clip(kDirectMax);
    uint64_t end = kRamBase;
    for (const hal::MemRegion& r : g_mem)
        if (r.size != 0 && r.base + r.size > end) end = r.base + r.size;
    if (end > kIdentityMax) end = kIdentityMax;
    for (size_t i = 0; i < 512 && kRamBase + i * kBlock2M < end; ++i) {
        const uint64_t pa = kRamBase + i * kBlock2M;
        g_kern_l2[i] = pa | ram_attrs(pa);
    }
    for (uint64_t pa = kRamBase + kGiB; pa < end; pa += kGiB) {
#ifdef KRNL_RASPI
        if (g_direct_l1[pa >> 30] == PageFmt{}.table(ptr_phys(&g_mmio_l2[0]))) {
            for (size_t i = 0; i < 512 && pa + i * kBlock2M < end; ++i)
                if (g_mmio_l2[i] == 0) g_mmio_l2[i] = (pa + i * kBlock2M) | kRamAttr;
            continue;
        }
#endif
        if (end - pa >= kGiB) {
            g_direct_l1[pa >> 30] = pa | kRamAttr;
            continue;
        }
        for (size_t i = 0; i < 512 && pa + i * kBlock2M < end; ++i) g_tail_l2[i] = (pa + i * kBlock2M) | kRamAttr;
        g_direct_l1[pa >> 30] = ptr_phys(&g_tail_l2[0]) | kDescValid | kDescTable;
    }
    // Secondary CPUs read their stack pointers through TTBR1 before switching tables.
    // Their records can lie above the first GiB mapped by the bootstrap code.
    auto* const boot_l0 = reinterpret_cast<uint64_t*>(phys_ptr(hal_boot_l0_pa));
    boot_l0[0] = PageFmt{}.table(ptr_phys(&g_direct_l1[0]));
    asm volatile("dc cvac, %0" : : "r"(boot_l0) : "memory");
    asm volatile("dsb ish; isb" ::: "memory");
    g_ram_end = end;

    g_direct_l0[0] = PageFmt{}.table(ptr_phys(&g_direct_l1[0]));
    hal::map_direct(g_mem, g_direct_l0, kIdentityMax >> 30, end, PageFmt{});
    // Configuration space: the device gigabyte has it, or it is mapped above it.
    const uint64_t ecam_end = g_ecam_base + (static_cast<uint64_t>(g_ecam_buses) << 20);
    if (g_ecam_base && ecam_end <= kDirectMax) {
        for (uint64_t pa = g_ecam_base & ~(kGiB - 1u); pa >= kGiB && pa < ecam_end; pa += kGiB) {
            uint64_t& root = g_direct_l0[pa >> 39];
            if (root == 0) {
                void* t = g_mem.alloc(4096, end);
                if (!t) break;
                root = PageFmt{}.table(ptr_phys(t));
            }
            PageFmt{}.next(root)[(pa >> 30) & 511u] = pa | kDevice;
        }
        g_ecam_base += kDirectBase;
    }
#ifdef KRNL_APPLE_SILICON
    auto map_dev_range = [&](uint64_t phys, uint64_t size) {
        if (!phys || phys >= kDirectMax) return;
        const uint64_t span = size ? size : 0x1000u;
        const uint64_t range_end = (phys + span <= kDirectMax) ? (phys + span) : kDirectMax;
        for (uint64_t pa = phys & ~(kGiB - 1u); pa < range_end; pa += kGiB) {
            if (pa < kGiB) continue; // [0..1 GiB) already mapped as Device in g_direct_l1[0]
            uint64_t& root = g_direct_l0[pa >> 39];
            if (root == 0) {
                void* t = g_mem.alloc(4096, end);
                if (!t) break;
                root = PageFmt{}.table(ptr_phys(t));
            }
            uint64_t& entry = PageFmt{}.next(root)[(pa >> 30) & 511u];
            if (entry == 0) entry = pa | kDevice;
        }
    };
    if (g_apple_plat.intc.found) {
        map_dev_range(g_apple_plat.intc.base0, g_apple_plat.intc.size0);
        map_dev_range(g_apple_plat.intc.base1, g_apple_plat.intc.size1);
    }
    if (g_apple_plat.uart.kind != hal::fdt::UartKind::kNone) {
        map_dev_range(g_apple_plat.uart.base, g_apple_plat.uart.size);
    }
    map_dev_range(g_apple_plat.wdt_phys, g_apple_plat.wdt_size);
    if (g_apple_plat.pcie.found) {
        map_dev_range(g_apple_plat.pcie.base, g_apple_plat.pcie.size);
    }
    map_dev_range(g_apple_plat.pcie_rc.phys, g_apple_plat.pcie_rc.size);
    for (size_t i = 0; i < apple_silicon::kMaxPciePorts; ++i) {
        if (g_apple_plat.pcie_ports[i].phys != 0u) {
            map_dev_range(g_apple_plat.pcie_ports[i].phys, g_apple_plat.pcie_ports[i].size);
        }
        if (g_apple_plat.pcie_phys[i].phys != 0u) {
            map_dev_range(g_apple_plat.pcie_phys[i].phys, g_apple_plat.pcie_phys[i].size);
        }
    }
    for (size_t i = 0; i < g_apple_plat.pmgr_count; ++i) {
        map_dev_range(g_apple_plat.pmgrs[i].phys, g_apple_plat.pmgrs[i].size);
    }
    for (size_t i = 0; i < g_apple_plat.dart_count; ++i) {
        map_dev_range(g_apple_plat.darts[i].phys, g_apple_plat.darts[i].size);
    }
#endif
    asm volatile("dsb ishst; isb" ::: "memory");
}

const hal::KernelCallbacks* g_callbacks = nullptr;

uint64_t* zeroed_table() {
    const hal::PhysAddr pa = g_callbacks && g_callbacks->alloc_pt_page ? g_callbacks->alloc_pt_page() : 0;
    if (!pa) return nullptr;
    auto* t = reinterpret_cast<uint64_t*>(phys_ptr(pa));
    for (size_t i = 0; i < 512; ++i) t[i] = 0;
    return t;
}

void free_table(hal::PhysAddr pa) {
    if (g_callbacks && g_callbacks->free_pt_page) g_callbacks->free_pt_page(pa);
}

hal::AspaceId aspace_create() {
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace) return id;
    uint64_t* l1 = zeroed_table();
    uint64_t* l2 = l1 ? zeroed_table() : nullptr;
    uint64_t* l3 = l2 ? zeroed_table() : nullptr;
    if (!l3) {
        if (l2) free_table(ptr_phys(l2));
        if (l1) free_table(ptr_phys(l1));
        g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    for (size_t i = 0; i < 512; ++i) l1[i] = g_kern_l1[i];
    l1[kUserL1First] = ptr_phys(l2) | kDescValid | kDescTable;
    l2[0] = ptr_phys(l3) | kDescValid | kDescTable;
    g_aspaces.get(id)->l1 = l1;
    return id;
}

// Returns the table behind descriptor `e`, allocating a zeroed one if requested.
uint64_t* next_table(uint64_t& e, bool allocate) {
    if ((e & kDescValid) == 0) {
        if (!allocate || !g_callbacks || !g_callbacks->alloc_pt_page) return nullptr;
        const hal::PhysAddr pt_pa = g_callbacks->alloc_pt_page();
        if (pt_pa == 0) return nullptr;
        auto* p = reinterpret_cast<uint64_t*>(phys_ptr(pt_pa));
        for (size_t i = 0; i < 512; ++i) p[i] = 0;
        __atomic_store_n(&e, static_cast<uint64_t>(pt_pa) | kDescValid | kDescTable, __ATOMIC_RELEASE);
    }
    return reinterpret_cast<uint64_t*>(phys_ptr(e & 0x0000FFFFFFFFF000ULL));
}

uint64_t* walk_or_alloc_l2_entry(hal::AspaceId aspace, hal::VirtAddr va, bool allocate) {
    const AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return nullptr;
    const uint64_t off = static_cast<uint64_t>(va - kUserVirtBase);
    const size_t l1_off = static_cast<size_t>(off >> 30); // user window, then device window
    const size_t l2_idx = static_cast<size_t>((off >> 21) & 0x1FFu);
    uint64_t* l2 = next_table(r->l1[kUserL1First + l1_off], allocate);
    return l2 ? &l2[l2_idx] : nullptr;
}

// Break-before-make split of a 2 MiB L2 block descriptor into 512 4 KiB L3 page descriptors.
bool split_huge_l2(hal::AspaceId aspace, uint64_t& l2e, hal::VirtAddr va) {
    if (!g_callbacks || !g_callbacks->alloc_pt_page) return false;
    const hal::PhysAddr pt_pa = g_callbacks->alloc_pt_page();
    if (pt_pa == 0) return false;
    const uint64_t base_pa = l2e & 0x0000FFFFFFE00000ULL;
    const uint64_t leaf_flags = (l2e & ~0x0000FFFFFFFFF000ULL) | kDescPage;
    auto* l3 = reinterpret_cast<uint64_t*>(phys_ptr(pt_pa));
    for (size_t i = 0; i < 512; ++i) {
        l3[i] = (base_pa + static_cast<uint64_t>(i) * 4096ULL) | leaf_flags;
    }
    const uint64_t tlbi_arg = (static_cast<uint64_t>(aspace) << 48) |
                              ((static_cast<uint64_t>(va & ~0x1FFFFFULL) >> 12) & 0xFFFFFFFFFFFULL);
    l2e = 0;
    asm volatile("dsb ishst; tlbi vae1is, %0; dsb ish; isb" : : "r"(tlbi_arg) : "memory");
    l2e = static_cast<uint64_t>(pt_pa) | kDescValid | kDescTable;
    asm volatile("dsb ishst; isb" ::: "memory");
    return true;
}

uint64_t* walk_or_alloc_l3_pte(hal::AspaceId aspace, hal::VirtAddr va, bool allocate) {
    uint64_t* l2e = walk_or_alloc_l2_entry(aspace, va, allocate);
    if (!l2e) return nullptr;
    if ((*l2e & (kDescValid | kDescTable)) == kDescValid) {
        if (!allocate || !split_huge_l2(aspace, *l2e, va)) return nullptr;
    }
    uint64_t* l3 = next_table(*l2e, allocate);
    return l3 ? &l3[static_cast<size_t>((static_cast<uint64_t>(va - kUserVirtBase) >> 12) & 0x1FFu)] : nullptr;
}

void ipi_send(hal::CpuId target_cpu);

void drop_stale_ttbr0(Cpu& me) {
    if (__atomic_load_n(&me.loaded_aspace, __ATOMIC_ACQUIRE) == 0xFFFFFFFFu) {
        const uint64_t ttbr = ptr_phys(&g_kern_l1[0]);
        asm volatile("msr ttbr0_el1, %0; isb" : : "r"(ttbr) : "memory");
        __atomic_store_n(&me.loaded_aspace, hal::kInvalidAspace, __ATOMIC_RELEASE);
    }
    __atomic_store_n(&me.drop_ttbr0, 0u, __ATOMIC_RELEASE);
}

void aspace_destroy(hal::AspaceId aspace) {
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return;
    uint64_t* const l1 = __atomic_exchange_n(&r->l1, nullptr, __ATOMIC_ACQ_REL);
    if (!l1) return;
    Cpu& me = this_cpu();
    if (__atomic_load_n(&me.loaded_aspace, __ATOMIC_ACQUIRE) == aspace) {
        const uint64_t ttbr = ptr_phys(&g_kern_l1[0]);
        asm volatile("msr ttbr0_el1, %0; isb" : : "r"(ttbr) : "memory");
        __atomic_store_n(&me.loaded_aspace, hal::kInvalidAspace, __ATOMIC_RELEASE);
    }
    bool kicked = false;
    for (uint32_t c = 0; c < g_cpu.count(); ++c) {
        if (c == me.id) continue;
        hal::AspaceId expected = aspace;
        if (__atomic_compare_exchange_n(&g_cpu[c].loaded_aspace, &expected, 0xFFFFFFFFu, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            __atomic_store_n(&g_cpu[c].drop_ttbr0, 1u, __ATOMIC_RELEASE);
            ipi_send(c);
            kicked = true;
        }
    }
    if (kicked) {
        // Bounded wait for remote CPUs with IRQs enabled to drop TTBR0_EL1 via IPI;
        // bounded so a remote CPU spinning on a kernel lock with IRQs masked cannot deadlock us.
        for (uint32_t c = 0; c < g_cpu.count(); ++c) {
            if (c == me.id) continue;
            for (uint32_t spin = 0;
                 spin < 100000u && __atomic_load_n(&g_cpu[c].drop_ttbr0, __ATOMIC_ACQUIRE) != 0u;
                 ++spin) {
                asm volatile("yield" ::: "memory");
            }
        }
    }
    if (g_callbacks && g_callbacks->tlb_shootdown_all) g_callbacks->tlb_shootdown_all();
    const uint64_t arg = static_cast<uint64_t>(aspace) << 48;
    asm volatile("dsb ishst; tlbi aside1is, %0; dsb ish; isb" : : "r"(arg) : "memory");
    // User and device window: free every L3 table and L2 table below the root (skipping 2 MiB L2 blocks).
    for (size_t e = kUserL1First; e < kDevL1First + kDevL1Count; ++e) {
        if ((l1[e] & (kDescValid | kDescTable)) != (kDescValid | kDescTable)) continue;
        uint64_t* l2 = reinterpret_cast<uint64_t*>(phys_ptr(l1[e] & 0x0000FFFFFFFFF000ULL));
        for (size_t d = 0; d < 512; ++d) {
            if ((l2[d] & (kDescValid | kDescTable)) == (kDescValid | kDescTable)) {
                free_table(static_cast<hal::PhysAddr>(l2[d] & 0x0000FFFFFFFFF000ULL));
            }
        }
        free_table(ptr_phys(l2));
    }
    free_table(ptr_phys(l1));
    g_aspaces.release(aspace);
}

#ifdef KRNL_APPLE_SILICON
// Outer-shareable TLBI (ARMv8.4), observed by the AGX UAT; 16 KiB steps match its granule, beyond 64 pages per ASID.
void coproc_tlbi(uint32_t asid, uint64_t va, uint64_t bytes) {
    constexpr uint64_t kPage = 0x4000;
    asm volatile("dsb sy" ::: "memory");
    if (asid == 0xFFFFu) {
        asm volatile(".arch armv8.4-a\n tlbi vmalle1os" ::: "memory");
    } else if (bytes == 0 || bytes > 64 * kPage) {
        asm volatile(".arch armv8.4-a\n tlbi aside1os, %0" : : "r"(static_cast<uint64_t>(asid & 0xFFFFu) << 48) : "memory");
    } else {
        for (uint64_t p = va & ~(kPage - 1); p < va + bytes; p += kPage) {
            const uint64_t arg = (static_cast<uint64_t>(asid & 0xFFFFu) << 48) | ((p >> 12) & 0xFFFFFFFFFFCULL);
            asm volatile(".arch armv8.4-a\n tlbi vae1os, %0" : : "r"(arg) : "memory");
        }
    }
    asm volatile("dsb sy; isb" ::: "memory");
}
#endif

uint64_t encode_user_desc(hal::PhysAddr pa, uint32_t flags, bool huge) {
    uint64_t attr = (flags & hal::kMapDevice)
        ? ((flags & hal::kMapWriteCombine) ? (kAttrNc | kShInner) : kAttrDev)
        : ((uncached_ram(pa) ? kAttrNc : kAttrNorm) | kShInner);
    const uint64_t kind = huge ? kDescValid : (kDescValid | kDescPage);
    if ((flags & hal::kMapProtNone) != 0) {
        return pa | kind | attr | (1ULL << 7) | kAf | kNg | kPxn | kUxn; // AP=EL1 RO (no EL0 access), UXN
    }
    const uint64_t ap = (flags & hal::kMapWrite) ? kApEl0Rw : kApEl0Ro;
    uint64_t pte = pa | kind | attr | ap | kAf | kNg | kPxn;
    if ((flags & hal::kMapExec) == 0) pte |= kUxn;
    return pte;
}

uint32_t decode_user_desc_flags(uint64_t pte, bool huge) {
    uint32_t f = huge ? hal::kMapHuge : 0u;
    if ((pte & (1ULL << 6)) == 0) return f | hal::kMapProtNone;
    f |= hal::kMapRead;
    if ((pte & (1ULL << 7)) == 0) f |= hal::kMapWrite;
    if ((pte & kUxn) == 0) f |= hal::kMapExec;
    if ((pte & (7ULL << 2)) == kAttrDev) f |= hal::kMapDevice;
    if ((pte & (7ULL << 2)) == kAttrNc && !uncached_ram(pte & 0x0000FFFFFFFFF000ULL))
        f |= hal::kMapDevice | hal::kMapWriteCombine;
    return f;
}

bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    if ((va & 0xFFF) != 0 || va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return false;
    const uint64_t* l2e = walk_or_alloc_l2_entry(aspace, va, false);
    if (!l2e || (*l2e & kDescValid) == 0) return false;
    if ((*l2e & kDescTable) == 0) {
        if (out_pa) *out_pa = static_cast<hal::PhysAddr>((*l2e & 0x0000FFFFFFE00000ULL) | (va & 0x1FF000ULL));
        if (out_flags) *out_flags = decode_user_desc_flags(*l2e, true);
        return true;
    }
    const auto* l3 = reinterpret_cast<const uint64_t*>(phys_ptr(*l2e & 0x0000FFFFFFFFF000ULL));
    const uint64_t pte = l3[static_cast<size_t>((static_cast<uint64_t>(va - kUserVirtBase) >> 12) & 0x1FFu)];
    if ((pte & (kDescValid | kDescPage)) != (kDescValid | kDescPage)) return false;
    if (out_pa) *out_pa = static_cast<hal::PhysAddr>(pte & 0x0000FFFFFFFFF000ULL);
    if (out_flags) *out_flags = decode_user_desc_flags(pte, false);
    return true;
}

bool l3_is_empty(const uint64_t* l3) {
    for (size_t i = 0; i < 512; ++i) if ((l3[i] & kDescValid) != 0) return false;
    return true;
}

bool aspace_map_huge(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    if ((va & 0x1FFFFFULL) != 0 || (pa & 0x1FFFFFULL) != 0) return false;
    if (va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return false;
    if (!g_aspaces.get(aspace)) return false;
    if (flags != 0 && pa == 0) {
        const uint64_t* l2e = walk_or_alloc_l2_entry(aspace, va, false);
        if (!l2e || (*l2e & kDescValid) == 0) return true;
        if ((*l2e & kDescTable) == 0) return false;
        return l3_is_empty(reinterpret_cast<const uint64_t*>(phys_ptr(*l2e & 0x0000FFFFFFFFF000ULL)));
    }
    uint64_t* l2e = walk_or_alloc_l2_entry(aspace, va, flags != 0);
    if (!l2e) return (flags == 0);
    const uint64_t tlbi_arg = (static_cast<uint64_t>(aspace) << 48) |
                              ((static_cast<uint64_t>(va) >> 12) & 0xFFFFFFFFFFFULL);
    if (flags == 0) {
        if ((*l2e & kDescValid) == 0) return true;
        if ((*l2e & kDescTable) != 0) return false; // split into L3 table
        *l2e = 0;
        asm volatile("dsb ishst; tlbi vae1is, %0; dsb ish; isb" : : "r"(tlbi_arg) : "memory");
        return true;
    }
    hal::PhysAddr reclaim_l3 = 0;
    if ((*l2e & kDescValid) != 0) {
        if ((*l2e & kDescTable) != 0) {
            const hal::PhysAddr l3_pa = static_cast<hal::PhysAddr>(*l2e & 0x0000FFFFFFFFF000ULL);
            if (!l3_is_empty(reinterpret_cast<const uint64_t*>(phys_ptr(l3_pa)))) return false;
            reclaim_l3 = l3_pa;
            // Break-before-make when replacing an L3 table descriptor with an L2 block descriptor.
            *l2e = 0;
            asm volatile("dsb ishst; tlbi vae1is, %0; dsb ish; isb" : : "r"(tlbi_arg) : "memory");
        } else if ((*l2e & 0x0000FFFFFFE00000ULL) != pa) {
            return false;
        }
    }
    __atomic_store_n(l2e, encode_user_desc(pa, flags, true), __ATOMIC_RELEASE);
    asm volatile("dsb ishst; tlbi vae1is, %0; dsb ish; isb" : : "r"(tlbi_arg) : "memory");
    if (reclaim_l3) free_table(reclaim_l3);
    return true;
}

bool aspace_map_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    if ((va & 0xFFF) != 0 || (pa & 0xFFF) != 0) return false;
    if (va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return false;
    if (!g_aspaces.get(aspace)) return false;

    const uint64_t tlbi_arg = (static_cast<uint64_t>(aspace) << 48) |
                              ((static_cast<uint64_t>(va) >> 12) & 0xFFFFFFFFFFFULL);
    uint64_t* l2e = walk_or_alloc_l2_entry(aspace, va, flags != 0);
    if (!l2e) return (flags == 0);
    if ((*l2e & kDescValid) == 0) {
        if (flags == 0) return true;
    } else if ((*l2e & kDescTable) == 0) {
        if (!split_huge_l2(aspace, *l2e, va)) return false;
    }
    uint64_t* pte_ptr = walk_or_alloc_l3_pte(aspace, va, flags != 0);
    if (!pte_ptr) return (flags == 0);
    const bool was_valid = (*pte_ptr & kDescValid) != 0; // no TLB holds an entry that was not
    __atomic_store_n(pte_ptr, flags == 0 ? 0 : encode_user_desc(pa, flags, false), __ATOMIC_RELEASE);
    if (was_valid) asm volatile("dsb ishst; tlbi vae1is, %0; dsb ish; isb" : : "r"(tlbi_arg) : "memory");
    else asm volatile("dsb ishst; isb" : : : "memory");
    return true;
}

void aspace_switch(hal::AspaceId aspace) {
    Cpu& me = this_cpu();
    if (__atomic_load_n(&me.loaded_aspace, __ATOMIC_ACQUIRE) == aspace) return;
    uint64_t ttbr = ptr_phys(&g_kern_l1[0]);
    const AspaceRec* r = g_aspaces.get(aspace);
    uint64_t* const l1 = r ? __atomic_load_n(&r->l1, __ATOMIC_ACQUIRE) : nullptr;
    const hal::AspaceId next = l1 ? aspace : hal::kInvalidAspace;
    if (l1) ttbr = (static_cast<uint64_t>(aspace) << 48) | ptr_phys(l1);
    asm volatile("msr ttbr0_el1, %0; isb" : : "r"(ttbr) : "memory");
    __atomic_store_n(&me.loaded_aspace, next, __ATOMIC_RELEASE);
    __atomic_store_n(&me.drop_ttbr0, 0u, __ATOMIC_RELEASE);
}

void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    hal::phys_write_bytes(pa, src, len, phys_ptr);
}

void icache_sync(hal::PhysAddr pa, size_t len) {
    uint64_t ctr = 0;
    asm volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = 4u << (ctr >> 16 & 15u), end = phys_ptr(pa) + len;
    for (uintptr_t a = phys_ptr(pa) & ~(line - 1u); a < end; a += line) asm volatile("dc cvau, %0" : : "r"(a) : "memory");
    asm volatile("dsb ish; ic ialluis; dsb ish; isb" ::: "memory");
}

void phys_zero(hal::PhysAddr pa, size_t len) {
    hal::phys_zero_bytes(pa, len, phys_ptr);
}

void init_cpu_records_acpi(const hal::AcpiInfo& acpi) {
    if (acpi.arch_cpu_count == 0) return;
    uint32_t n = acpi.arch_cpu_count;
    if (!g_gic.v3() && n > hal::arm::Gic::kMaxV2Cpus) n = hal::arm::Gic::kMaxV2Cpus;
    const uint64_t boot_mpidr = g_cpu[0].hw_id;
    uint32_t next_idx = 1u;
    uint64_t ordered[hal::AcpiInfo::kMaxArchCpus]{};
    ordered[0] = boot_mpidr;
    for (uint32_t i = 0; i < acpi.arch_cpu_count && next_idx < n; ++i) {
        const uint64_t id = acpi.arch_cpu_ids[i] & 0xFF00FFFFFFULL;
        if (id != boot_mpidr) ordered[next_idx++] = id;
    }
    (void)g_cpu.grow(next_idx, g_mem, g_ram_end, [&](uint32_t c, Cpu& rec) {
        init_cpu_record(rec, c, ordered[c]);
        rec.topo = hal::CpuTopology{.hw_id = static_cast<uint32_t>(ordered[c]), .package = 0, .die = 0, .core = c, .thread = 0, .node = 0, .valid = 1};
    });
}

// Discover ACPI RSDP either directly in blob_pa ("RSD PTR ") or via UEFI /chosen properties.
bool discover_acpi(uintptr_t blob_pa, const hal::fdt::FdtView* fdt) {
    uint64_t rsdp_pa = 0;
    if (blob_pa != 0) {
        const auto* p = reinterpret_cast<const uint8_t*>(kDirectBase + blob_pa);
        if (memcmp(p, "RSD PTR ", 8) == 0) {
            rsdp_pa = blob_pa;
        }
    }
    if (!rsdp_pa && fdt) {
        uint64_t systab_pa = 0;
        fdt->walk([&](const hal::fdt::Node& n) {
            if (n.depth == 1 && hal::fdt::detail::str_eq(n.name, "chosen")) {
                if (!rsdp_pa) rsdp_pa = n.prop_u64("acpi-rsdp", 0u);
                if (!systab_pa) systab_pa = n.prop_u64("linux,uefi-system-table", 0u);
            }
        });
        if (!rsdp_pa && systab_pa) {
            rsdp_pa = hal::acpi_find_rsdp_efi(systab_pa, kDirectBase);
        }
    }
    if (!rsdp_pa || !hal::acpi_parse_tables(rsdp_pa, 0x10000000000ULL, g_acpi, kDirectBase)) {
        return false;
    }
    if (g_acpi.gicd_base != 0) {
        if (g_acpi.gic_version >= 3u && g_acpi.gicr_count > 0) {
            g_gicd_base = kDirectBase + static_cast<uintptr_t>(g_acpi.gicd_base);
            g_gic.set_v3(g_gicd_base);
            for (uint32_t i = 0; i < g_acpi.gicr_count; ++i) {
                (void)g_gic.add_redist_region(kDirectBase + static_cast<uintptr_t>(g_acpi.gicr_base[i]), g_acpi.gicr_size[i]);
            }
        } else if (g_acpi.gicc_base != 0) {
            g_gicd_base = kDirectBase + static_cast<uintptr_t>(g_acpi.gicd_base);
            g_gic.set_v2(g_gicd_base,
                         kDirectBase + static_cast<uintptr_t>(g_acpi.gicc_base));
            g_gic_control = g_acpi.gich_base, g_gic_virtual_cpu = g_acpi.gicv_base;
        }
        g_gic_maintenance = g_acpi.gic_maintenance;
    }
    if (g_acpi.spcr_valid && g_acpi.spcr_space == 0u && g_acpi.spcr_base != 0) {
        g_uart_base = kDirectBase + static_cast<uintptr_t>(g_acpi.spcr_base);
        if (g_acpi.spcr_irq != 0) g_uart_irq = g_acpi.spcr_irq;
        if (g_acpi.spcr_iface == 0x03u || g_acpi.spcr_iface == 0x05u) {
            g_console_kind = abi::kConsolePl011Mmio;
        } else if (g_acpi.spcr_access_size >= 3u) {
            g_console_kind = abi::kConsoleDwApbMmio;
            g_uart_shift = 2, g_uart_width = 4;
        } else {
            g_console_kind = abi::kConsole16550Mmio;
        }
    }
    if (g_acpi.ecam_base != 0) {
        g_ecam_base = static_cast<uintptr_t>(g_acpi.ecam_base);
        g_ecam_buses = g_acpi.ecam_end_bus + 1u;
    }
    g_have_acpi = true;
    return true;
}

// Numbers the CPUs, the boot CPU first, and allocates their records.
void init_cpu_records(const hal::fdt::FdtView& fdt) {
    const uint32_t cap = hal::fdt::count_cpus(fdt) + 1u;
    auto* nodes = static_cast<hal::fdt::CpuNode*>(
        g_mem.alloc(cap * sizeof(hal::fdt::CpuNode), g_ram_end));
    if (!nodes) return;
    uint32_t n = hal::fdt::list_cpus(fdt, g_cpu[0].hw_id, nodes, cap);
    if (!g_gic.v3() && n > hal::arm::Gic::kMaxV2Cpus) {
        n = hal::arm::Gic::kMaxV2Cpus;
        constexpr char kMsg[] = "[hal] GICv2 reaches only 8 CPUs, the others stay off\n";
        console_write(kMsg, sizeof(kMsg) - 1);
    }
    g_cpu[0].topo = nodes[0].topo;
    g_cpu[0].release_addr = nodes[0].release_addr;
    (void)g_cpu.grow(n, g_mem, g_ram_end, [&](uint32_t c, Cpu& rec) {
        init_cpu_record(rec, c, nodes[c].hw_id);
        rec.release_addr = nodes[c].release_addr;
        rec.topo = nodes[c].topo;
    });
}

// The device tree's cpu-map, else the MPIDR: with MT set the lowest affinity level counts threads.
bool cpu_topology(hal::CpuTopology* out) {
    const Cpu& me = this_cpu();
    *out = me.topo;
    if (out->valid) return true;
    uint64_t mpidr;
    asm volatile("mrs %0, mpidr_el1" : "=r"(mpidr));
    const uint32_t a0 = mpidr & 0xFFu, a1 = (mpidr >> 8) & 0xFFu, a2 = (mpidr >> 16) & 0xFFu;
    const bool mt = (mpidr & (1u << 24)) != 0;
    *out = hal::CpuTopology{.hw_id = static_cast<uint32_t>(me.hw_id), .package = mt ? a2 : a1, .die = 0,
                            .core = mt ? a1 : a0, .thread = mt ? a0 : 0u, .node = 0, .valid = 1};
    return true;
}

struct TrapFrame {
    uint64_t x[31];
    uint64_t sp_el0;
    uint64_t elr_el1;
    uint64_t spsr_el1;
};

static_assert(sizeof(TrapFrame) <= sizeof(hal::TaskContext), "TaskContext too small");
// g_callbacks declared above for dynamic L3 PT allocation.
alignas(16) const uint8_t g_zero_fpu[544]{};

void fpu_save(uint8_t* p) {
    uint64_t fpcr = 0, fpsr = 0;
    asm volatile(
        ".arch_extension fp\n"
        "stp q0,  q1,  [%[p], #0]\n"
        "stp q2,  q3,  [%[p], #32]\n"
        "stp q4,  q5,  [%[p], #64]\n"
        "stp q6,  q7,  [%[p], #96]\n"
        "stp q8,  q9,  [%[p], #128]\n"
        "stp q10, q11, [%[p], #160]\n"
        "stp q12, q13, [%[p], #192]\n"
        "stp q14, q15, [%[p], #224]\n"
        "stp q16, q17, [%[p], #256]\n"
        "stp q18, q19, [%[p], #288]\n"
        "stp q20, q21, [%[p], #320]\n"
        "stp q22, q23, [%[p], #352]\n"
        "stp q24, q25, [%[p], #384]\n"
        "stp q26, q27, [%[p], #416]\n"
        "stp q28, q29, [%[p], #448]\n"
        "stp q30, q31, [%[p], #480]\n"
        "mrs %[fpcr], fpcr\n"
        "mrs %[fpsr], fpsr\n"
        "str %[fpcr], [%[p], #512]\n"
        "str %[fpsr], [%[p], #520]\n"
        ".arch_extension nofp\n"
        : [fpcr] "=&r"(fpcr), [fpsr] "=&r"(fpsr)
        : [p] "r"(p)
        : "memory");
}

void fpu_restore(const uint8_t* p) {
    uint64_t fpcr = 0, fpsr = 0;
    asm volatile(
        ".arch_extension fp\n"
        "ldp q0,  q1,  [%[p], #0]\n"
        "ldp q2,  q3,  [%[p], #32]\n"
        "ldp q4,  q5,  [%[p], #64]\n"
        "ldp q6,  q7,  [%[p], #96]\n"
        "ldp q8,  q9,  [%[p], #128]\n"
        "ldp q10, q11, [%[p], #160]\n"
        "ldp q12, q13, [%[p], #192]\n"
        "ldp q14, q15, [%[p], #224]\n"
        "ldp q16, q17, [%[p], #256]\n"
        "ldp q18, q19, [%[p], #288]\n"
        "ldp q20, q21, [%[p], #320]\n"
        "ldp q22, q23, [%[p], #352]\n"
        "ldp q24, q25, [%[p], #384]\n"
        "ldp q26, q27, [%[p], #416]\n"
        "ldp q28, q29, [%[p], #448]\n"
        "ldp q30, q31, [%[p], #480]\n"
        "ldr %[fpcr], [%[p], #512]\n"
        "ldr %[fpsr], [%[p], #520]\n"
        "msr fpcr, %[fpcr]\n"
        "msr fpsr, %[fpsr]\n"
        ".arch_extension nofp\n"
        : [fpcr] "=&r"(fpcr), [fpsr] "=&r"(fpsr)
        : [p] "r"(p)
        : "memory");
}

void register_callbacks(const hal::KernelCallbacks* callbacks) {
    g_callbacks = callbacks;
    // ASID 0 belongs to the kernel.
    g_aspaces.init(callbacks, phys_ptr, (1u << g_asid_bits) - 1u);
}

bool translate_user_page(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    Cpu& me = this_cpu();
    const hal::AspaceId aspace = me.loaded_aspace;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t* l2e = walk_or_alloc_l2_entry(aspace, va & ~0xFFFULL, false);
    if (!l2e || (*l2e & kDescValid) == 0) return false;
    uint64_t leaf = *l2e;
    hal::PhysAddr page_pa = 0;
    if ((leaf & kDescTable) == 0) {
        page_pa = (leaf & 0x0000FFFFFFE00000ULL) | (va & 0x1FF000ULL);
    } else {
        const auto* l3 = reinterpret_cast<const uint64_t*>(phys_ptr(leaf & 0x0000FFFFFFFFF000ULL));
        leaf = l3[static_cast<size_t>((static_cast<uint64_t>((va & ~0xFFFULL) - kUserVirtBase) >> 12) & 0x1FFu)];
        if ((leaf & (kDescValid | kDescPage)) != (kDescValid | kDescPage)) return false;
        page_pa = leaf & 0x0000FFFFFFFFF000ULL;
    }
    if ((leaf & (1ULL << 6)) == 0) return false; // AP[1]=0 means EL1-only (incl. kMapProtNone)
    const uint64_t attr = leaf & (7ULL << 2);
    if (attr != kAttrNorm && !(attr == kAttrNc && uncached_ram(page_pa))) return false; // Reject Device/WC MMIO
    if (write && (leaf & (1ULL << 7)) != 0) return false; // AP[2]=1 means read-only
    *out_pa = page_pa;
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src_user, size_t len) {
    return hal::user_range_valid(src_user, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<4096u>(dst, src_user, len, translate_user_page, phys_ptr);
}

bool copy_to_user(hal::VirtAddr dst_user, const void* src, size_t len) {
    return hal::user_range_valid(dst_user, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<4096u>(dst_user, src, len, translate_user_page, phys_ptr);
}

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx->storage);
    auto* bytes = reinterpret_cast<uint8_t*>(f);
    for (size_t i = 0; i < sizeof(TrapFrame); ++i) bytes[i] = 0;
    ctx->fpu_valid = 0;
    ctx->tls = 0;
    ctx->step = false;
    f->x[0] = arg0;
    f->sp_el0 = user_sp;
    f->elr_el1 = entry;
    f->spsr_el1 = 0;
}

// Saved user registers in report order for kernel fault logs.
constexpr uint64_t kSpsrSs = 1ull << 21;

constexpr hal::RegDesc kCtxRegs[] = {
    {"pc", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, elr_el1)), 8, hal::RegRole::kPc},
    {"sp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, sp_el0)), 8, hal::RegRole::kSp},
    {"fp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[29])), 8, hal::RegRole::kFp},
    {"lr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[30])), 8, hal::RegRole::kRa},
    {"x0", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[0])), 8, hal::RegRole::kGp},
    {"x1", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[1])), 8, hal::RegRole::kGp},
    {"x2", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[2])), 8, hal::RegRole::kGp},
    {"x3", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[3])), 8, hal::RegRole::kGp},
    {"x4", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[4])), 8, hal::RegRole::kGp},
    {"x5", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[5])), 8, hal::RegRole::kGp},
    {"x6", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[6])), 8, hal::RegRole::kGp},
    {"x7", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[7])), 8, hal::RegRole::kGp},
    {"x8", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[8])), 8, hal::RegRole::kGp},
    {"x9", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[9])), 8, hal::RegRole::kGp},
    {"x10", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[10])), 8, hal::RegRole::kGp},
    {"x11", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[11])), 8, hal::RegRole::kGp},
    {"x12", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[12])), 8, hal::RegRole::kGp},
    {"x13", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[13])), 8, hal::RegRole::kGp},
    {"x14", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[14])), 8, hal::RegRole::kGp},
    {"x15", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[15])), 8, hal::RegRole::kGp},
    {"x16", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[16])), 8, hal::RegRole::kGp},
    {"x17", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[17])), 8, hal::RegRole::kGp},
    {"x18", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[18])), 8, hal::RegRole::kGp},
    {"x19", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[19])), 8, hal::RegRole::kGp},
    {"x20", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[20])), 8, hal::RegRole::kGp},
    {"x21", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[21])), 8, hal::RegRole::kGp},
    {"x22", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[22])), 8, hal::RegRole::kGp},
    {"x23", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[23])), 8, hal::RegRole::kGp},
    {"x24", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[24])), 8, hal::RegRole::kGp},
    {"x25", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[25])), 8, hal::RegRole::kGp},
    {"x26", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[26])), 8, hal::RegRole::kGp},
    {"x27", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[27])), 8, hal::RegRole::kGp},
    {"x28", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[28])), 8, hal::RegRole::kGp},
    {"spsr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, spsr_el1)), 8, hal::RegRole::kStatus, 0xF0000000},
};
bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, out);
}
bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, value);
}

void ctx_set_step(hal::TaskContext* ctx, bool on) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx);
    f->spsr_el1 = on ? f->spsr_el1 | kSpsrSs : f->spsr_el1 & ~kSpsrSs;
    ctx->step = on;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame*>(ctx)->x[0];
}

void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame*>(ctx)->x[0] = value;
}

void task_grant_io(hal::TaskContext* /*ctx*/) {}

void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || this_cpu().ctx != ctx) return;
    fpu_save(ctx->fpu);
    asm volatile("mrs %0, tpidr_el0" : "=r"(ctx->tls)); // user code may change it
    ctx->fpu_valid = 1;
}

void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || this_cpu().ctx != ctx) return;
    fpu_restore(ctx->fpu_valid ? ctx->fpu : g_zero_fpu);
    asm volatile("msr tpidr_el0, %0" : : "r"(ctx->tls));
}

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) {
    ctx_store(ctx);
    ctx->tls = tls;
    ctx_load(ctx);
}

hal::Word ctx_get_tls(const hal::TaskContext* ctx) { return ctx->tls; }

void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    Cpu& me = this_cpu();
    const bool changed = me.ctx != ctx;
    if (changed) ctx_store(me.ctx);
    if (!ctx) {
        me.ctx = nullptr;
        me.task = nullptr;
        me.aspace = hal::kInvalidAspace;
        aspace_switch(hal::kInvalidAspace);
        return;
    }
    me.ctx = ctx;
    if (changed) ctx_load(ctx);
    me.task = reinterpret_cast<TrapFrame*>(ctx->storage);
    me.aspace = aspace;
    aspace_switch(aspace);
}

// --- Virtual machines (EL2) ---

hal::arm::Hyp g_hyp;

hal::arm::Hyp::Vm& hyp_vm(hal::Vm& vm) { return static_cast<hal::arm::Hyp::Vm&>(vm); }
hal::arm::Hyp::Vcpu& hyp_vcpu(hal::Vcpu& v) { return static_cast<hal::arm::Hyp::Vcpu&>(v); }

bool vm_query_op(abi::VmCaps* out) {
    *out = abi::VmCaps{};
    if (!g_hyp.available) return true;
    out->backend = abi::kVmBackendArmEl2;
    out->caps = abi::kVmCapNative | abi::kVmCapNestedPaging | abi::kVmCapIrqInject;
    if (g_hyp.gic_host.version) out->caps |= g_hyp.gic_host.version == 3 ? abi::kVmCapGicV3 : abi::kVmCapGicV2;
    out->max_vcpus = ~0u;
    out->max_gpa = g_hyp.max_gpa();
    out->counter_hz = timer_freq();
    return true;
}

hal::Vm* vm_create_op(uint32_t flags) { return flags ? nullptr : g_hyp.create_vm(); }

void vm_destroy_op(hal::Vm& vm) {
    for (uint32_t c = 0; c < g_cpu.count(); ++c) __atomic_store_n(&g_cpu[c].guest, nullptr, __ATOMIC_RELEASE);
    g_hyp.destroy_vm(hyp_vm(vm));
}

bool vm_map_op(hal::Vm& vm, uint64_t gpa, hal::PhysAddr hpa, size_t pages, bool writable) {
    return g_hyp.map(hyp_vm(vm), gpa, hpa, pages, writable, hpa == 0 && writable);
}

hal::Vcpu* vcpu_create_op(hal::Vm& vm) { return g_hyp.create_vcpu(hyp_vm(vm)); }

bool vcpu_get_regs_op(hal::Vcpu& v, abi::VmRegs* out) {
    g_hyp.get_regs(hyp_vcpu(v), out);
    return true;
}

bool vcpu_set_regs_op(hal::Vcpu& v, const abi::VmRegs& in) { return g_hyp.set_regs(hyp_vcpu(v), in); }

void guest_timer_irq(bool enable) {
#ifdef KRNL_RASPI
    if (g_bcm_local.base) {
        g_bcm_local.enable_virtual_timer(static_cast<uint32_t>(this_cpu().hw_id & 3u), enable);
        return;
    }
#endif
    if (enable) g_gic.enable(hw::arm::kVirtualTimerPpi, this_cpu().gic);
    else g_gic.mask(hw::arm::kVirtualTimerPpi, this_cpu().gic);
}

bool vm_irqchip_op(hal::Vm& vm, uint64_t distributor, uint64_t interfaces, uint64_t lines) {
    return g_hyp.create_irqchip(hyp_vm(vm), distributor, interfaces, lines);
}

bool vm_set_irq_op(hal::Vm& vm, uint32_t vcpu, uint32_t irq, bool level) { return g_hyp.set_irq(hyp_vm(vm), vcpu, irq, level); }
bool vcpu_wait_op(hal::Vcpu& v, uint64_t* until) { return g_hyp.wait(hyp_vcpu(v), until); }
uint32_t vm_wake_op(hal::Vm& vm) { return hyp_vm(vm).gic.next_wake(); }

// On a CPU that was started in EL2, once the kind of the controller for guests is known
void guest_gic_cpu() {
    if (!g_hyp.gic_host.version || !this_cpu().el2) return;
    g_hyp.init_gic_cpu(g_hyp.gic_host.version == 3 ? static_cast<uint32_t>(hal_el2_gic_vtr())
                                                   : *reinterpret_cast<volatile uint32_t*>(g_hyp.gic_host.control + hw::gic::kHVtr));
}

// Interrupts that end the run of a guest and are nothing to the host
bool guest_irq(uint32_t irq) { return irq == hw::arm::kVirtualTimerPpi || (g_gic_maintenance && irq == g_gic_maintenance); }

bool vcpu_mmio_write_info_op(hal::Vcpu& v, uint64_t* value, uint8_t* size, bool advance) {
    return g_hyp.mmio_write_info(hyp_vcpu(v), value, size, advance);
}

bool vcpu_run_op(hal::Vcpu& v, abi::VmRun* run) {
    Cpu& me = this_cpu();
    if (!me.el2) return false;
    ctx_store(me.ctx);
    fpu_restore(hyp_vcpu(v).fpu);
    void* last = __atomic_load_n(&me.guest, __ATOMIC_ACQUIRE);
    g_hyp.run(hyp_vcpu(v), me.id, last, run);
    __atomic_store_n(&me.guest, last, __ATOMIC_RELEASE);
    fpu_save(hyp_vcpu(v).fpu);
    ctx_load(me.ctx);
    return true;
}

// Before user mode: the CPU steps only tasks that ask for it.
void update_step(Cpu& me) {
    const bool step = me.ctx && me.ctx->step;
    if (step == me.stepping) return;
    me.stepping = step;
    asm volatile("msr oslar_el1, xzr; msr mdscr_el1, %0; isb" : : "r"(static_cast<uint64_t>(step)) : "memory");
}

[[noreturn]] void task_run_current() {
    Cpu& me = this_cpu();
    update_step(me);
    aspace_switch(me.aspace);
    // This CPU's first task may be resuming after migration. Use the same
    // stack frame as an exception return, keeping SP_EL1 on the kernel stack.
    alignas(16) TrapFrame frame = *me.task;
    hal_enter_user_mode_asm(&frame);
}

uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
#ifdef KRNL_RASPI
    if (g_raspi_pcie.link_up) return g_raspi_pcie.cfg_read32(bus, slot, func, offset);
    if (g_raspi.external.link_up) return g_raspi.external.cfg_read32(bus, slot, func, offset);
#endif
#ifdef KRNL_APPLE_SILICON
    if (g_apple_pcie.ready()) return g_apple_pcie.cfg_read32(bus, slot, func, offset);
#endif
    if (bus >= g_ecam_buses || slot >= 32 || func >= 8 || offset >= 0x1000u) return 0xFFFFFFFFu;
    const uintptr_t addr = g_ecam_base | (static_cast<uintptr_t>(bus) << 20) |
                           (static_cast<uintptr_t>(slot) << 15) |
                           (static_cast<uintptr_t>(func) << 12) |
                           (static_cast<uintptr_t>(offset) & 0xFFCu);
    return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(addr));
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
#ifdef KRNL_RASPI
    if (g_raspi_pcie.link_up) {
        g_raspi_pcie.cfg_write32(bus, slot, func, offset, val);
        return;
    }
    if (g_raspi.external.link_up) {
        g_raspi.external.cfg_write32(bus, slot, func, offset, val);
        return;
    }
#endif
#ifdef KRNL_APPLE_SILICON
    if (g_apple_pcie.ready()) {
        g_apple_pcie.cfg_write32(bus, slot, func, offset, val);
        return;
    }
#endif
    if (bus >= g_ecam_buses || slot >= 32 || func >= 8 || offset >= 0x1000u) return;
    const uintptr_t addr = g_ecam_base | (static_cast<uintptr_t>(bus) << 20) |
                           (static_cast<uintptr_t>(slot) << 15) |
                           (static_cast<uintptr_t>(func) << 12) |
                           (static_cast<uintptr_t>(offset) & 0xFFCu);
    *reinterpret_cast<volatile uint32_t*>(addr) = abi::cpu_to_le32(val);
}

const char* cpu_start(hal::CpuId target_cpu, void (*entry)(hal::CpuId)) {
    if (target_cpu == 0 || !g_cpu.has(target_cpu)) return "unknown CPU";
    Cpu& c = g_cpu[target_cpu];
    c.entry = entry;
    // The new CPU reads the record's first line before its caches are on.
    asm volatile("dc cvac, %0; dsb sy" : : "r"(&c) : "memory");
#ifdef KRNL_RASPI
    if (!g_psci.available()) {
        const uint64_t core = c.hw_id & 3u;
        if (core == 0) return "invalid spin-table core";
        auto* slot = reinterpret_cast<volatile uint64_t*>(kDirectBase + hal_raspi_cpu_pa_addr + core * 8u);
        *slot = ptr_phys(&c);
        auto* spin = reinterpret_cast<volatile uint64_t*>(kDirectBase + (c.release_addr ? c.release_addr : (0xD8u + core * 8u)));
        *spin = hal_raspi_spin_entry_pa;
        asm volatile("dc cvac, %0; dc cvac, %1; dsb sy; sev" : : "r"(slot), "r"(spin) : "memory");
        c.started = true;
        return nullptr;
    }
#endif
    const int64_t rc = g_psci.call(hal::psci::kCpuOn, c.hw_id, hal_secondary_start_pa, ptr_phys(&c));
    if (rc == 0) {
        c.started = true;
        return nullptr;
    }
    return "refused by PSCI CPU_ON";
}

void ipi_send(hal::CpuId target_cpu) {
#ifdef KRNL_APPLE_SILICON
    if (g_use_apple_aic) {
        if (g_cpu.has(target_cpu)) {
            g_apple_aic.send_ipi(target_cpu, g_cpu[target_cpu].hw_id, this_cpu().hw_id);
        }
        return;
    }
#endif
#ifdef KRNL_RASPI
    if (g_bcm_local.base) {
        if (g_cpu.has(target_cpu)) g_bcm_local.send_ipi(static_cast<uint32_t>(g_cpu[target_cpu].hw_id & 3u));
        return;
    }
#endif
    if (g_cpu.has(target_cpu)) g_gic.send_sgi(g_cpu[target_cpu].gic, kIpiSgi);
}

[[noreturn]] void halt() {
    uint64_t tpidr = 0;
    asm volatile("mrs %0, tpidr_el1" : "=r"(tpidr));
    if (tpidr != 0 && reinterpret_cast<Cpu*>(tpidr)->id != 0) {
        asm volatile("msr daifset, #0xf; msr cntp_ctl_el0, xzr; dsb sy; isb" ::: "memory");
        if (g_psci.available()) (void)g_psci.cpu_off();
    }
    for (;;) asm volatile("wfe");
}

[[noreturn]] void cpu_idle() {
#ifdef KRNL_APPLE_SILICON
    if (g_use_apple_aic) asm volatile("msr daifclr, #3; isb"); // Unmask IRQ + FIQ
    else asm volatile("msr daifclr, #2; isb");
#else
    asm volatile("msr daifclr, #2; isb"); // Unmask IRQ
#endif
    for (;;) asm volatile("wfi");
}

void wait_for_interrupt() {
    // A pending IRQ/FIQ wakes WFI even when masked. Unmask only after waking.
#ifdef KRNL_APPLE_SILICON
    if (g_use_apple_aic) {
        asm volatile("dsb sy; wfi; msr daifclr, #3; isb; msr daifset, #3; isb" ::: "memory");
        return;
    }
#endif
    asm volatile("dsb sy; wfi; msr daifclr, #2; isb; msr daifset, #2; isb" ::: "memory");
}

bool idle_state(uint32_t idx, hal::IdleState* out) {
    if (idx >= g_psci.count()) return false;
    *out = g_psci[idx].info;
    return true;
}

// Comes back with the registers hal_psci_suspend does not keep set up again.
int64_t suspend_powered_down(uint32_t param) {
    Cpu& me = this_cpu();
    uint64_t cval, ctl;
    asm volatile("mrs %0, cntp_cval_el0; mrs %1, cntp_ctl_el0" : "=r"(cval), "=r"(ctl));
    ctx_store(me.ctx);
    const int64_t rc = hal_psci_suspend(hal::psci::kCpuSuspend, param, me.suspend, g_psci.smc);
    if (rc == 0) me.el2 = false; // EL2 lost the stub with its registers
    asm volatile("msr cntp_cval_el0, %0; msr cntp_ctl_el0, %1; isb" : : "r"(cval), "r"(ctl & 1u));
    (void)init_cpu_irqs(me);
    ctx_load(me.ctx);
    return rc;
}

void idle_enter(uint32_t idx, const volatile uint32_t*) {
    const hal::psci::State& s = g_psci[idx];
    int64_t rc = -1;
    if (idx) {
        asm volatile("dsb sy" ::: "memory");
        rc = s.power_down ? suspend_powered_down(s.param) : g_psci.call(hal::psci::kCpuSuspend, s.param);
    }
    if (rc != 0) wait_for_interrupt(); // also when the firmware refuses the state
#ifdef KRNL_APPLE_SILICON
    else if (g_use_apple_aic) asm volatile("msr daifclr, #3; isb; msr daifset, #3; isb" ::: "memory");
#endif
    else asm volatile("msr daifclr, #2; isb; msr daifset, #2; isb" ::: "memory");
}

[[noreturn]] void shutdown() {
    (void)g_psci.call(hal::psci::kSystemOff);
    halt();
}

struct alignas(64) SuspendContextA64 {
    uint64_t x19, x20, x21, x22, x23, x24, x25, x26, x27, x28, x29, x30;
    uint64_t sp, daif;
    uint64_t mair_el1, tcr_el1;
    uint64_t ttbr0_el1, ttbr1_el1;
    uint64_t cpacr_el1, vbar_el1;
    uint64_t tpidr_el1, cntkctl_el1;
    uint64_t sctlr_el1, tpidr_el0;
    uint64_t resumed_el2, reserved;
};
static_assert(offsetof(SuspendContextA64, sp) == 0x60 && offsetof(SuspendContextA64, ttbr0_el1) == 0x80 &&
              offsetof(SuspendContextA64, sctlr_el1) == 0xB0 && offsetof(SuspendContextA64, resumed_el2) == 0xC0);

SuspendContextA64 g_s3_ctx{};
SuspendContextA64 g_s4_ctx{};

struct GicSuspendState {
    uint32_t isenabler[32]{};
    uint32_t icfgr[64]{};
    uint32_t words = 0;

    void save() {
#ifdef KRNL_APPLE_SILICON
        if (g_use_apple_aic) return;
#endif
#ifdef KRNL_RASPI
        if (g_bcm_local.base) return;
#endif
        if (!g_gicd_base) return;
        const uint32_t lines = g_gic.lines();
        words = (lines + 31u) / 32u;
        if (words > 32u) words = 32u;
        for (uint32_t i = 1u; i < words; ++i) {
            isenabler[i] = mmio_read32(g_gicd_base + 0x100u + i * 4u);
        }
        for (uint32_t i = 2u; i < words * 2u && i < 64u; ++i) {
            icfgr[i] = mmio_read32(g_gicd_base + 0xC00u + i * 4u);
        }
    }

    void restore() const {
        (void)init_cpu_irqs(g_cpu[0]);
#ifdef KRNL_APPLE_SILICON
        if (g_use_apple_aic) return;
#endif
#ifdef KRNL_RASPI
        if (g_bcm_local.base) return;
#endif
        if (!g_gicd_base) return;
        g_gic.init_distributor(g_cpu[0].gic);
        for (uint32_t i = 2u; i < words * 2u && i < 64u; ++i) {
            mmio_write32(g_gicd_base + 0xC00u + i * 4u, icfgr[i]);
        }
        const uint32_t lines = g_gic.lines();
        for (uint32_t i = 1u; i < words; ++i) {
            const uint32_t mask = isenabler[i];
            if (!mask) continue;
            for (uint32_t bit = 0; bit < 32u; ++bit) {
                if ((mask & (1u << bit)) != 0u) {
                    const uint32_t irq = i * 32u + bit;
                    if (irq < lines) g_gic.enable(irq, g_cpu[0].gic);
                }
            }
        }
    }
};

GicSuspendState g_gic_suspend{};

void wait_secondary_cpus_off() {
    if (!g_psci.available() || g_cpu.count() <= 1u) return;
    const uint64_t timeout = timer_freq() / 2u; // 500 ms
    for (uint32_t c = 1u; c < g_cpu.count(); ++c) {
        if (!g_cpu[c].started) continue;
        const uint64_t start = timer_now();
        while (g_psci.affinity_info(g_cpu[c].hw_id) != static_cast<int64_t>(hal::psci::kAffinityOff)) {
            if (timer_now() - start > timeout) break;
            asm volatile("yield" ::: "memory");
        }
    }
}

void restart_secondary_cpus() {
    if (g_cpu.count() <= 1u) return;
    const uint64_t timeout = timer_freq() / 2u; // 500 ms
    for (uint32_t c = 1u; c < g_cpu.count(); ++c) {
        if (!g_cpu[c].started || !g_cpu[c].entry) continue;
        __atomic_store_n(&g_cpu[c].ap_entered, 0u, __ATOMIC_RELEASE);
        if (cpu_start(c, g_cpu[c].entry) == nullptr) {
            const uint64_t start = timer_now();
            while (__atomic_load_n(&g_cpu[c].ap_entered, __ATOMIC_ACQUIRE) == 0u &&
                   timer_now() - start < timeout) {
                asm volatile("yield" ::: "memory");
            }
        }
    }
}

void pl031_arm_alarm(uint32_t wake_secs) {
    if (kPine || kRaspi || kRk3326 || kAppleSilicon || wake_secs == 0u) return;
    const uint32_t now = mmio_read32(kPl031 + 0x00u);
    mmio_write32(kPl031 + 0x1Cu, 1u);             // RTCICR: clear stale interrupt
    mmio_write32(kPl031 + 0x04u, now + wake_secs); // RTCMR: alarm match value
    mmio_write32(kPl031 + 0x10u, 1u);             // RTCIMSC: unmask alarm IRQ
}

void pl031_disarm_alarm() {
    if (kPine || kRaspi || kRk3326 || kAppleSilicon) return;
    mmio_write32(kPl031 + 0x10u, 0u); // RTCIMSC: mask alarm IRQ
    mmio_write32(kPl031 + 0x1Cu, 1u); // RTCICR: clear interrupt
}

void restore_bsp_after_sleep(uint64_t saved_cntp_cval, uint64_t saved_cntp_ctl,
                             uint64_t saved_cntv_cval, uint64_t saved_cntv_ctl,
                             uint64_t saved_cntkctl) {
#ifdef KRNL_APPLE_SILICON
    const uint64_t vbar = g_use_apple_aic ? reinterpret_cast<uint64_t>(&hal_apple_vectors)
                                          : reinterpret_cast<uint64_t>(&hal_vectors);
    asm volatile("msr mdscr_el1, xzr; msr vbar_el1, %0; isb" : : "r"(vbar) : "memory");
#else
    asm volatile("msr mdscr_el1, xzr; msr vbar_el1, %0; isb" : : "r"(reinterpret_cast<uint64_t>(&hal_vectors)) : "memory");
#endif
    asm volatile("msr cpacr_el1, %0; msr cntkctl_el1, %1; isb" : : "r"(3ULL << 20), "r"(saved_cntkctl) : "memory");
    g_gic_suspend.restore();
    asm volatile("msr cntv_cval_el0, %0; msr cntv_ctl_el0, %1" : : "r"(saved_cntv_cval), "r"(saved_cntv_ctl & 1u) : "memory");
    asm volatile("msr cntp_cval_el0, %0; msr cntp_ctl_el0, %1; isb" : : "r"(saved_cntp_cval), "r"(saved_cntp_ctl & 1u) : "memory");
    for (uint32_t c = 0; c < g_cpu.count(); ++c) {
        g_cpu[c].loaded_aspace = 0xFFFFFFFFu;
    }
    aspace_switch(g_cpu[0].aspace);
    guest_gic_cpu();
    if (g_cpu[0].ctx) ctx_load(g_cpu[0].ctx);
}

int32_t suspend_s3(uint32_t wake_secs) {
    if (this_cpu().id != 0) return -1;
    asm volatile("msr daifset, #0xf; isb" ::: "memory");

    wait_secondary_cpus_off();

    Cpu& bsp = g_cpu[0];
    ctx_store(bsp.ctx);
    g_gic_suspend.save();

    uint64_t saved_cntp_cval = 0, saved_cntp_ctl = 0;
    uint64_t saved_cntv_cval = 0, saved_cntv_ctl = 0;
    uint64_t saved_cntkctl = 2ULL;
    asm volatile("mrs %0, cntp_cval_el0; mrs %1, cntp_ctl_el0" : "=r"(saved_cntp_cval), "=r"(saved_cntp_ctl));
    asm volatile("mrs %0, cntv_cval_el0; mrs %1, cntv_ctl_el0" : "=r"(saved_cntv_cval), "=r"(saved_cntv_ctl));
    asm volatile("mrs %0, cntkctl_el1" : "=r"(saved_cntkctl));

    const uint64_t freq = timer_freq();
    const uint64_t wake_deadline = wake_secs ? (timer_now() + static_cast<uint64_t>(wake_secs) * freq) : 0ULL;
    // Clear any stale physical timer assertion, then arm wake timer if requested.
    asm volatile("msr cntp_ctl_el0, xzr; isb" ::: "memory");
    if (wake_secs != 0u) {
        pl031_arm_alarm(wake_secs);
        asm volatile("msr cntp_cval_el0, %0; msr cntp_ctl_el0, %1; isb" : : "r"(wake_deadline), "r"(1ULL) : "memory");
    }

    int64_t rc = hal::psci::kNotSupported;
    bool powered_down = false;
    if (g_psci.available() && g_psci.supports(hal::psci::kSystemSuspend)) {
        g_s3_ctx.resumed_el2 = 0xFFFFFFFFULL;
        rc = hal_s3_psci_enter(&g_s3_ctx, ptr_phys(&g_s3_ctx), hal::psci::kSystemSuspend, 0u, g_psci.smc);
        if (rc == 0 && g_s3_ctx.resumed_el2 != 0xFFFFFFFFULL) {
            powered_down = true;
            bsp.el2 = g_s3_ctx.resumed_el2 != 0u;
        }
    }

    if (rc != 0 && g_psci.available() &&
        (g_psci.supports(hal::psci::kCpuSuspend) || (g_psci.version() >> 16) == 0u)) {
        // Pick deepest advertised PSCI idle state, or standard standby state 0.
        uint32_t param = 0u;
        if (g_psci.count() > 1u) param = g_psci[g_psci.count() - 1u].param;
        g_s3_ctx.resumed_el2 = 0xFFFFFFFFULL;
        rc = hal_s3_psci_enter(&g_s3_ctx, ptr_phys(&g_s3_ctx), hal::psci::kCpuSuspend, param, g_psci.smc);
        if (rc == 0 && g_s3_ctx.resumed_el2 != 0xFFFFFFFFULL) {
            powered_down = true;
            bsp.el2 = g_s3_ctx.resumed_el2 != 0u;
        }
    }

    // Fallback to clean timed WFI wake when QEMU/firmware lacks SYSTEM_SUSPEND or returned early.
    if (wake_secs != 0u) {
        while (timer_now() < wake_deadline) {
            asm volatile("msr cntp_cval_el0, %0; msr cntp_ctl_el0, %1; isb" : : "r"(wake_deadline), "r"(1ULL) : "memory");
            asm volatile("dsb sy; wfi" ::: "memory");
        }
        asm volatile("msr cntp_ctl_el0, xzr; isb" ::: "memory");
    } else if (rc != 0) {
        asm volatile("dsb sy; wfi" ::: "memory");
    }

    if (wake_secs != 0u) pl031_disarm_alarm();
    (void)powered_down;
    restore_bsp_after_sleep(saved_cntp_cval, saved_cntp_ctl, saved_cntv_cval, saved_cntv_ctl, saved_cntkctl);
    restart_secondary_cpus();
    return 0;
}

uint64_t hibernate_id() {
    uint64_t h = 0x53345F4141363400ULL | 0xAA64ULL; // "S4_AA64" + 0xAA64
    h ^= hal_kernel_phys_start_pa * 0x9E3779B97F4A7C15ULL;
    h ^= reinterpret_cast<uint64_t>(_kernel_start) * 0x94D049BB133111EBULL;
    h ^= reinterpret_cast<uint64_t>(&hal_s4_resume_entry) * 0xBF58476D1CE4E5B9ULL;
    const char* s = __DATE__ __TIME__;
    for (; *s; ++s) h = (h ^ static_cast<uint8_t>(*s)) * 0x100000001B3ULL;
    return h;
}

uint32_t hibernate_boot_mods(hal::MemRegion*, uint32_t) {
    // Embedded boot modules reside at fixed addresses inside .rodata and never shift across boots.
    return 0u;
}

int32_t hibernate_snapshot(bool (*cb)(void* ctx, const hal::S4SnapshotSpec& spec), void* ctx) {
    if (this_cpu().id != 0 || !cb) return -1;
    asm volatile("msr daifset, #0xf; isb" ::: "memory");

    wait_secondary_cpus_off();

    Cpu& bsp = g_cpu[0];
    ctx_store(bsp.ctx);
    g_gic_suspend.save();

    uint64_t saved_cntp_cval = 0, saved_cntp_ctl = 0;
    uint64_t saved_cntv_cval = 0, saved_cntv_ctl = 0;
    uint64_t saved_cntkctl = 2ULL;
    asm volatile("mrs %0, cntp_cval_el0; mrs %1, cntp_ctl_el0" : "=r"(saved_cntp_cval), "=r"(saved_cntp_ctl));
    asm volatile("mrs %0, cntv_cval_el0; mrs %1, cntv_ctl_el0" : "=r"(saved_cntv_cval), "=r"(saved_cntv_ctl));
    asm volatile("mrs %0, cntkctl_el1" : "=r"(saved_cntkctl));

    const int32_t resumed = hal_s4_snapshot_enter(&g_s4_ctx);
    if (resumed == 0) {
        hal::S4SnapshotSpec spec{};
        spec.kernel_id = hibernate_id();
        spec.resume_cr3 = ptr_phys(&g_direct_l0[0]);
        spec.resume_entry = reinterpret_cast<uint64_t>(&hal_s4_resume_entry);
        spec.resume_ctx = reinterpret_cast<uint64_t>(&g_s4_ctx);
        auto add_range = [&](uint64_t base, uint64_t end) {
            base &= ~4095ULL;
            end = (end + 4095ULL) & ~4095ULL;
            if (end <= base || spec.extra_range_count >= 96u) return;
            spec.extra_ranges[spec.extra_range_count++] = hal::MemRegion{base, end - base, hal::kMemReserved, 0};
        };
        add_range(hal_boot_data_start_pa, hal_boot_data_end_pa);
        add_range(ptr_phys(_data_start), ptr_phys(_kernel_end));
        for (uint32_t i = 0; i < g_mem.alloc_count(); ++i) {
            const hal::MemRegion& r = g_mem.alloc_regions()[i];
            add_range(r.base, r.base + r.size);
        }
        const bool ok = cb(ctx, spec);
        restart_secondary_cpus();
        return ok ? 0 : -1;
    }

    // Resumed from disk via hal_s4_resume_entry!
    restore_bsp_after_sleep(saved_cntp_cval, saved_cntp_ctl, saved_cntv_cval, saved_cntv_ctl, saved_cntkctl);
    restart_secondary_cpus();
    return 1;
}

[[noreturn]] void hibernate_restore(uint64_t ops_pa, uint32_t op_count, uint64_t resume_cr3,
                                    uint64_t resume_entry, uint64_t resume_ctx,
                                    const uint64_t* safe_pt_pas, uint32_t safe_pt_count) {
    asm volatile("msr daifset, #0xf; msr cntp_ctl_el0, xzr; msr cntv_ctl_el0, xzr; isb" ::: "memory");
    wait_secondary_cpus_off();

    // Stop VirtIO MMIO DMA on QEMU virt before overwriting RAM.
    if (!kPine && !kRaspi && !kRk3326 && !kAppleSilicon) {
        for (uint32_t id = 1u; id <= 2u; ++id) {
            const auto base = probe_virtio_mmio(id);
            if (base) mmio_write32(phys_ptr(base) + 0x70u, 0u);
        }
    }

    if (!safe_pt_pas || safe_pt_count < 3u) halt();
    const uint64_t tramp_pa = safe_pt_pas[0];
    const uint64_t scratch_pa = safe_pt_pas[1];
    const uint64_t safe_l1_pa = safe_pt_pas[2];

    // Build a safe 39-bit identity L1 table in safe_pt_pas[2] covering RAM without touching MMIO.
    auto* safe_l1 = reinterpret_cast<uint64_t*>(phys_ptr(safe_l1_pa));
    for (uint32_t i = 0; i < 512u; ++i) safe_l1[i] = 0ULL;
    const uint32_t ram_first_g = static_cast<uint32_t>(kRamBase >> 30);
    for (uint32_t g = ram_first_g; g < 512u; ++g) {
        if ((kRaspi || kRk3326) && g == 3u) continue; // skip SoC MMIO GiB
        safe_l1[g] = (static_cast<uint64_t>(g) << 30) | kRamAttr;
    }

    const size_t tlen = static_cast<size_t>(hal_s4_restore_trampoline_end - hal_s4_restore_trampoline_start);
    if (tlen > 0xF00u) halt();
    auto* dst = reinterpret_cast<uint8_t*>(phys_ptr(tramp_pa));
    for (size_t i = 0; i < tlen; ++i) dst[i] = hal_s4_restore_trampoline_start[i];

    auto* mbox = reinterpret_cast<volatile uint64_t*>(phys_ptr(tramp_pa) + 0xF00u);
    mbox[0] = ops_pa;
    mbox[1] = op_count;
    mbox[2] = scratch_pa;
    mbox[3] = resume_cr3;
    mbox[4] = resume_entry;
    mbox[5] = resume_ctx;

    icache_sync(tramp_pa, 4096u);
    asm volatile("dsb ishst; msr ttbr0_el1, %0; isb; tlbi vmalle1; dsb ish; isb" : : "r"(safe_l1_pa) : "memory");
    reinterpret_cast<void (*)()>(static_cast<uintptr_t>(tramp_pa))();
    halt();
}

[[noreturn]] void poweroff_s4() {
    asm volatile("msr daifset, #0xf; isb" ::: "memory");
    wait_secondary_cpus_off();
    shutdown();
}

[[noreturn]] void reboot() {
    asm volatile("dsb sy" ::: "memory");
    if (g_psci.available()) (void)g_psci.call(hal::psci::kSystemReset);
#ifdef KRNL_PINE_A64_PLUS
    constexpr uintptr_t kWatchdog = kDirectBase + 0x01c20ca0;
    mmio_write32(kWatchdog + 0x14, 1u); // Reset the whole SoC.
    mmio_write32(kWatchdog + 0x18, 1u); // Enable the watchdog at the shortest timeout.
    mmio_write32(kWatchdog + 0x10, (0x0a57u << 1) | 1u);
    asm volatile("dsb sy" ::: "memory");
#endif
#ifdef KRNL_RASPI
    raspi::reboot(kDirectBase);
#endif
#ifdef KRNL_APPLE_SILICON
    if (g_apple_plat.wdt_phys != 0) {
        apple_silicon::reboot(kDirectBase + static_cast<uintptr_t>(g_apple_plat.wdt_phys));
    }
#endif
    halt();
}

extern "C" uint8_t hal_reboot_start[], hal_reboot_end[];
uintptr_t g_reboot_dtb;
uint32_t g_reboot_dtb_size;
uint32_t g_reboot_target;

void reboot_poll() {
    const uint32_t target = __atomic_load_n(&g_reboot_target, __ATOMIC_ACQUIRE);
    if (!target || target != this_cpu().id) return;
    asm volatile("msr daifset, #0xf; msr cntp_ctl_el0, xzr; dsb sy; isb" ::: "memory");
    (void)g_psci.call(hal::psci::kCpuOff);
    halt(); // CPU_OFF failed. The boot CPU will reset the machine.
}

bool kexec(uint32_t source, hal::PhysAddr scratch, bool execute) {
    constexpr uintptr_t dest = kRamBase + kBlock2M;
    const auto* image = reinterpret_cast<const uint8_t*>(phys_ptr(source));
    const auto* header = reinterpret_cast<const uint64_t*>(image);
    const uint64_t size = header[2];
    const auto bytes = *reinterpret_cast<const uint32_t*>(image + 72);
    const auto length = static_cast<size_t>(hal_reboot_end - hal_reboot_start);
    auto matches = [image](size_t offset, const char* tag, size_t count) {
        for (size_t i = 0; i < count; ++i)
            if (image[offset + i] != static_cast<uint8_t>(tag[i])) return false;
        return true;
    };
    if (!g_reboot_dtb_size || !g_psci.available() || length > 4096 ||
        header[1] != kBlock2M || header[3] != 2 || size < bytes || size > 0x48000000 - dest || (size & 4095) ||
        dest + size > g_ram_end || source < dest || source + uint64_t{bytes} > scratch ||
        !matches(56, "ARM\x64", 4) || !matches(64, "KRNLFB01", 8) ||
        !matches(80, kPine ? "PINE" : "VIRT", 4)) return false;
    const uintptr_t dtb_end = g_reboot_dtb + g_reboot_dtb_size;
    if (dtb_end > kRamBase + 128 * 1024 * 1024 || (g_reboot_dtb < dest + size && dtb_end > dest)) return false;
    if (!execute) return true;
    if (this_cpu().id) return false;
#ifdef KRNL_PINE_A64_PLUS
    pine::power::set_speed(816);
#endif

    memcpy(reinterpret_cast<void*>(phys_ptr(scratch)), hal_reboot_start, length);
    // The next instruction fetch after disabling the MMU can bypass all caches.
    uint64_t ctr;
    asm volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const size_t line = 4u << ((ctr >> 16) & 15u);
    for (size_t off = 0; off < length; off += line)
        asm volatile("dc cvac, %0" : : "r"(phys_ptr(scratch) + off) : "memory");
    asm volatile("dsb sy; ic iallu; dsb sy; isb" ::: "memory");
    // After this point a failure requires a full reset. Wait for firmware to
    // confirm CPU_OFF before overwriting the old stacks and page tables.
    // The A64 firmware uses one auxiliary processor for all power transitions.
    for (uint32_t i = g_cpu.count() - 1; i > 0; --i) {
        __atomic_store_n(&g_reboot_target, i, __ATOMIC_RELEASE);
        ipi_send(i);
        const uint64_t start = timer_now();
        while (g_psci.call(hal::psci::kAffinityInfo, g_cpu[i].hw_id) != 1) {
            if (timer_now() - start > timer_freq()) reboot();
        }
    }
    if (!kPine) {
        for (uint32_t id = 1; id <= 2; ++id) {
            const auto base = probe_virtio_mmio(id);
            if (!base) continue;
            mmio_write32(phys_ptr(base) + 0x70, 0);
            if (mmio_read32(phys_ptr(base) + 0x70)) reboot();
        }
    }
    // Reuse the direct map at VA 0 so the trampoline can turn off the MMU in place.
    asm volatile("msr daifset, #0xf; dsb ishst; msr ttbr0_el1, %0; isb; tlbi vmalle1; dsb ish; isb"
                 : : "r"(ptr_phys(g_direct_l1)) : "memory");
    using Jump = void (*)(uintptr_t, uintptr_t, size_t, uintptr_t, uintptr_t, uintptr_t, uint64_t);
    reinterpret_cast<Jump>(scratch)(g_reboot_dtb, source, bytes, dest, dest + size, dtb_end, this_cpu().el2);
    __builtin_unreachable();
}

} // namespace

static void handle_trap(TrapFrame* frame, uint64_t kind) {
    Cpu& me = this_cpu();
    const bool from_user = (kind == 0 || kind == 1 || kind == 4) && ((frame->spsr_el1 & 0xFu) == 0);
    if (from_user && me.task) *me.task = *frame;
    TrapFrame* caller = from_user ? me.task : nullptr;

#ifdef KRNL_APPLE_SILICON
    if (g_use_apple_aic && (kind == 4 || kind == 5)) {
        // Apple Silicon delivers ARM Generic Timer and Fast IPIs as FIQs.
        const auto src = g_apple_aic.classify_fiq();
        if (src == hal::apple::AppleAic::FiqSource::kTimer || src == hal::apple::AppleAic::FiqSource::kBoth) {
            asm volatile("msr cntp_ctl_el0, xzr; isb" ::: "memory");
            if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        }
        if (src == hal::apple::AppleAic::FiqSource::kFastIpi || src == hal::apple::AppleAic::FiqSource::kBoth) {
            g_apple_aic.ack_fast_ipi();
            drop_stale_ttbr0(me);
            if (g_callbacks && g_callbacks->on_ipi) g_callbacks->on_ipi(me.id);
        }
        if (caller && me.task) *frame = *me.task;
        return;
    }
    if (g_use_apple_aic && (kind == 1 || kind == 3)) {
        const auto ev = g_apple_aic.ack_event();
        if (ev.type == hal::apple::AppleAic::EventType::kHw) {
            // AIC hardware already masked ev.irq on EVENT read; user driver unmasks via irq_enable().
            if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(ev.irq);
        } else if (ev.type == hal::apple::AppleAic::EventType::kIpi) {
            g_apple_aic.ack_ipi(ev.data);
            drop_stale_ttbr0(me);
            if (g_callbacks && g_callbacks->on_ipi) g_callbacks->on_ipi(me.id);
        }
        if (caller && me.task) *frame = *me.task;
        return;
    }
#endif

#ifdef KRNL_RASPI
    if (g_bcm_local.base && (kind == 1 || kind == 3)) {
        const auto cpu = static_cast<uint32_t>(me.hw_id & 3u);
        const uint32_t pending = g_bcm_local.pending(cpu);
        const bool timer = (pending & hal::bcm::Bcm2836Local::kTimer) != 0, ipi = (pending & hal::bcm::Bcm2836Local::kMailbox0) != 0;
        if (timer) asm volatile("msr cntp_ctl_el0, xzr; isb" ::: "memory");
        if (ipi) g_bcm_local.ack_ipi(cpu);
        if (pending & hal::bcm::Bcm2836Local::kGpu) {
            g_bcm_intc.take([](uint32_t irq) {
                if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
            });
        }
        if (ipi) {
            drop_stale_ttbr0(me);
            if (g_callbacks && g_callbacks->on_ipi) g_callbacks->on_ipi(me.id);
        }
        if (timer && g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        if (caller && me.task) *frame = *me.task;
        return;
    }
#endif

    if (kind == 1 || kind == 3) {
        const uint32_t iar = g_gic.ack(), irq = g_gic.irq_id(iar);
        if (irq == kTimerIrq) {
            // Finish the level-triggered IRQ before the scheduler can go idle.
            asm volatile("msr cntp_ctl_el0, xzr; isb" ::: "memory");
        } else if (irq != kIpiSgi && !guest_irq(irq) && irq < 1020) {
            // Mask level-triggered SPI in GICD until user driver clears device & calls kIrqWait.
            g_gic.mask(irq, me.gic);
        }
        // The callbacks may switch to another task, so the interrupt ends here.
        if (irq < hal::arm::Gic::kSpurious) g_gic.eoi(iar);
        // The virtual timer is a guest's: its interrupt ended the guest's run, and the stub turned the timer off.
        if (irq != kTimerIrq && irq != kIpiSgi && !guest_irq(irq) && irq < 1020 && g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
        if (irq == kIpiSgi) {
            drop_stale_ttbr0(me);
            if (g_callbacks && g_callbacks->on_ipi) g_callbacks->on_ipi(me.id);
        } else if (irq == kTimerIrq && g_callbacks && g_callbacks->on_timer_tick) {
#ifdef KRNL_PINE_A64_PLUS
            if (!me.id) pine::power::poll(timer_now(), g_callbacks->cpu_times);
#endif
            g_callbacks->on_timer_tick();
        }
        if (caller && me.task) *frame = *me.task;
        return;
    }

    uint64_t esr = 0, far = 0;
    asm volatile("mrs %0, esr_el1" : "=r"(esr));
    asm volatile("mrs %0, far_el1" : "=r"(far));
    const uint32_t ec = static_cast<uint32_t>((esr >> 26) & 0x3Fu);

    if (kind == 0 && ec == 0x15u) {
        if (g_callbacks && g_callbacks->on_syscall) {
            intptr_t res = g_callbacks->on_syscall(frame->x[8], frame->x[0], frame->x[1], frame->x[2]);
            if (caller && me.task == caller) caller->x[0] = static_cast<uint64_t>(res);
            else if (!caller) frame->x[0] = static_cast<uint64_t>(res);
        }
        if (caller && me.task) *frame = *me.task;
        return;
    }

    if (!from_user || kind != 0) halt();

    if ((ec == 0x3Cu || ec == 0x32u) && g_callbacks && caller) { // BRK, software step
        if (g_callbacks->on_debug_trap(ec == 0x32u ? hal::DebugTrap::kStep : hal::DebugTrap::kBreakpoint)) {
            *frame = *me.task;
            return;
        }
    }

    if (g_callbacks && g_callbacks->on_user_fault) {
        g_callbacks->on_user_fault(esr, frame->elr_el1, far);
        if (me.task) {
            *frame = *me.task;
            return;
        }
    }
    halt();
}

extern "C" void hal_trap_handler(TrapFrame* frame, uint64_t kind) {
    handle_trap(frame, kind);
    update_step(this_cpu());
}

extern "C" [[noreturn]] void hal_secondary_main(Cpu* cpu, uint64_t el2) {
    __atomic_store_n(&cpu->ap_entered, 1u, __ATOMIC_RELEASE);
    set_this_cpu(*cpu);
    cpu->el2 = el2 != 0;
    // Enable the same 39-bit EL1 MMU configuration on secondary core.
    const uint64_t mair = kMair;
    const uint64_t tcr = kernel_tcr();
    asm volatile("msr mair_el1, %0" : : "r"(mair));
    asm volatile("msr tcr_el1, %0" : : "r"(tcr));
    asm volatile("msr ttbr0_el1, %0" : : "r"(ptr_phys(&g_kern_l1[0])));
    asm volatile("msr ttbr1_el1, %0; isb" : : "r"(ptr_phys(&g_direct_l0[0])));
    sctlr_on();
    const uint64_t cpacr = (3ULL << 20); // FPEN = 0b11: enable EL0/EL1 hardware FP/SIMD
    asm volatile("msr cpacr_el1, %0; isb" : : "r"(cpacr) : "memory");

#ifdef KRNL_APPLE_SILICON
    const uint64_t vbar = g_use_apple_aic ? reinterpret_cast<uint64_t>(&hal_apple_vectors)
                                          : reinterpret_cast<uint64_t>(&hal_vectors);
    asm volatile("msr mdscr_el1, xzr; msr vbar_el1, %0; isb" : : "r"(vbar));
    asm volatile("msr cntkctl_el1, %0; isb" : : "r"(2ULL)); // EL0VCTEN: allow EL0 reads of cntvct_el0
#else
    asm volatile("msr mdscr_el1, xzr; msr vbar_el1, %0; isb" : : "r"(reinterpret_cast<uint64_t>(&hal_vectors)));
    asm volatile("msr cntkctl_el1, %0; isb" : : "r"(2ULL)); // EL0VCTEN: allow EL0 reads of cntvct_el0
#endif
    if (!init_cpu_irqs(*cpu)) halt(); // stays offline
    guest_gic_cpu();
    cpu->entry(cpu->id);
    cpu_idle();
}

extern "C" [[noreturn]] void hal_main(uintptr_t dtb_addr, uint64_t el2) {
#ifdef KRNL_RASPI
    uint64_t midr;
    asm volatile("mrs %0, midr_el1" : "=r"(midr));
    raspi::g_board = &raspi::detect(midr);
#endif
    if (kPine || kRaspi || kRk3326) {
        // Match MemMap's reservation of the kernel through the next 2 MiB boundary.
        g_dma_base = (ptr_phys(_kernel_end) + kBlock2M - 1u) & ~(kBlock2M - 1u);
        // Two 1080p scanout buffers and a pair of Mali render passes
        // share the Pine A64 DMA zone with retained color, depth and textures.
        g_dma_end = g_dma_base + (kPine ? 64 : 32) * 1024 * 1024;
    }
    init_aarch64_mmu(); // first: without it unaligned accesses fault
    uint64_t mpidr;
    asm volatile("mrs %0, mpidr_el1" : "=r"(mpidr));
    init_cpu_record(g_cpu[0], 0, mpidr & 0xFF00FFFFFFULL);
    set_this_cpu(g_cpu[0]);
    g_cpu[0].el2 = el2 != 0;
    g_gicd_base = kDirectBase + (kPine ? 0x01c81000 : kRk3326 ? 0xff131000 : 0x08000000);
    g_gic.set_v2(g_gicd_base,
                 kDirectBase + (kPine ? 0x01c82000 : kRk3326 ? 0xff132000 : 0x08010000));
#ifdef KRNL_RASPI
    {
        const raspi::Board& b = *raspi::g_board;
        g_gicd_base = b.gicd ? (kDirectBase + b.gicd) : 0u;
        g_gic.set_v2(kDirectBase + b.gicd, kDirectBase + b.gicc);
        g_uart_base = kDirectBase + b.uart;
        g_uart_irq = b.uart_irq;
        if (!b.gicd) {
            g_bcm_local.base = kDirectBase + 0x40000000u;
            g_bcm_intc.base = kDirectBase + b.peripherals + 0xB200u;
        }
    }
#endif
    if (!dtb_addr && !kRaspi && !kRk3326) dtb_addr = kRamBase;
    if (kPine && (dtb_addr < kRamBase || dtb_addr >= 0x48000000 ||
                  !hal::fdt::FdtView::is_valid(phys_ptr(dtb_addr), 0x48000000 - dtb_addr))) {
        constexpr char kMissingTree[] = "[hal] PINE A64+ requires a DTB in the first 128 MiB of RAM\n";
        console_write(kMissingTree, sizeof(kMissingTree) - 1);
        halt();
    }
    if (dtb_addr) { // its header, then all of it
        map_early(dtb_addr, dtb_addr + sizeof(hal::fdt::Header));
        const auto* const raw = reinterpret_cast<const uint8_t*>(phys_ptr(dtb_addr));
        if (abi::rd_be32(raw) == hal::fdt::kMagic) map_early(dtb_addr, dtb_addr + abi::rd_be32(raw + offsetof(hal::fdt::Header, totalsize)));
    }
    discover_dtb_memory(dtb_addr);
    hal::fdt::FdtView fdt;
    const bool have_dtb = dtb_addr != 0 && hal::fdt::FdtView::parse(phys_ptr(dtb_addr), fdt);
    if (have_dtb) {
        g_reboot_dtb = dtb_addr;
        g_reboot_dtb_size = fdt.header().totalsize;
        g_mem.reserve(dtb_addr, g_reboot_dtb_size);
        fdt.for_each_reserved([](uint64_t base, uint64_t size) { g_mem.reserve(base, size); });
        hal::fdt::DiscoveredUart uart{};
        if (!kPine && hal::fdt::discover_stdout_uart(fdt, uart)) {
            g_uart_base = kDirectBase + static_cast<uintptr_t>(uart.base);
            if (uart.irq) g_uart_irq = uart.irq;
            g_uart_shift = uart.reg_shift, g_uart_width = uart.reg_io_width;
            if (uart.kind == hal::fdt::UartKind::kDwApb) g_console_kind = abi::kConsoleDwApbMmio;
            else if (uart.kind == hal::fdt::UartKind::kNs16550) g_console_kind = abi::kConsole16550Mmio;
            else if (uart.kind == hal::fdt::UartKind::kAppleS5l) {
                g_console_kind = abi::kConsoleAppleS5lMmio;
#ifdef KRNL_APPLE_SILICON
                g_apple_s5l_uart = true;
#endif
            } else if (uart.kind == hal::fdt::UartKind::kBcmAux) {
                g_console_kind = abi::kConsoleBcmAuxMmio;
                g_uart_shift = 2, g_uart_width = 4;
            } else g_console_kind = abi::kConsolePl011Mmio;
        }
        if (!kPine) {
            if (hal::fdt::discover_simple_fb(fdt, g_fdt_fb) && g_fdt_fb.base && g_fdt_fb.size) {
                g_mem.reserve(g_fdt_fb.base, (g_fdt_fb.size + 4095u) & ~4095ULL);
            }
            if (!kRk3326 && !kAppleSilicon && !kRaspi) (void)hal::fdt::discover_platform_devices(fdt, g_fdt_devs, 32u, g_fdt_dev_count);
        }
#ifdef KRNL_APPLE_SILICON
        apple_silicon::discover_platform(fdt, g_apple_plat);
#endif
    }
#ifdef KRNL_RASPI
    {
        const raspi::Board& b = *raspi::g_board;
        if (!have_dtb) {
            const uint64_t ram = g_raspi_mbox.query_arm_memory(kDirectBase), kernel_end = g_dma_base;
            if (ram > kernel_end) g_mem.clear(), g_mem.add(kernel_end, ram - kernel_end);
        }
        for (const raspi::Mmio& m : b.mmio)
            if (m.size) g_mem.reserve(m.base, m.size);
        const uint32_t uart_hz = raspi::is(raspi::Soc::kBcm2712) ? raspi::kUart2712Hz : g_raspi_mbox.clock_hz(kDirectBase, hal::bcm::kClockUart);
        if (g_console_kind == abi::kConsoleBcmAuxMmio)
            hal::bcm::mini_uart_init(g_uart_base, g_raspi_mbox.clock_hz(kDirectBase, hal::bcm::kClockCore));
        else raspi::pl011_init(g_uart_base, uart_hz ? uart_hz : 48000000u);
        if (have_dtb && raspi::is(raspi::Soc::kBcm2712) && !g_raspi.start_pcie(fdt, kDirectBase)) {
            constexpr char kMsg[] = "raspi5: no answer from the RP1, so no USB and Ethernet\n";
            console_write(kMsg, sizeof(kMsg) - 1);
        }
        if (g_raspi.external.link_up) g_mem.reserve(raspi::bcm2712::kExternalBus, raspi::bcm2712::kExternalSize);
        if (!g_fdt_fb.found) g_raspi_fb = g_raspi_mbox.init_fb(kDirectBase);
        if (g_raspi_fb.phys && g_raspi_fb.size) g_mem.reserve(g_raspi_fb.phys, (g_raspi_fb.size + 4095u) & ~4095ULL);
    }
#endif
#ifdef KRNL_PINE_A64_PLUS
    fdt.for_each_reserved([](uint64_t base, uint64_t size) { g_mem.reserve(base, size); });
    g_screen.discover(fdt);
    if (g_screen.phys) g_mem.clip(g_screen.phys & ~(kBlock2M - 1));
    const char* args = hal::fdt::bootargs(phys_ptr(dtb_addr));
    const bool graphical = g_screen.phys && args && hal::cmdline_has(args, "pine.gui=1");
    uint64_t spares = 0;
    uint32_t span = 0;
    if (graphical && g_screen.hdmi && !(g_screen.phys & 4095u) && hal::cmdline_has(args, "pine.de2=1")) {
        // Use only the very top of usable RAM. Keep these frames out of
        // both the page allocator and the cacheable direct map, including
        // its final 2 MiB block. Never cross a firmware reservation.
        const hal::MemRegion* last = nullptr;
        for (const auto& r : g_mem)
            if (r.size && (!last || r.base + r.size > last->base + last->size)) last = &r;
        // The Mali PP writes complete 16-row tiles, even at the bottom.
        const uint64_t padded = uint64_t{g_screen.stride} * 4 * ((g_screen.height + 15) & ~15u);
        const uint64_t bytes = 2 * ((padded + 4095u) & ~4095ULL);
        if (last && last->size >= bytes) {
            const uint64_t start = (last->base + last->size - bytes) & ~(kBlock2M - 1);
            if (start >= last->base && start >= 0x48000000 && start >= g_dma_end && g_platform.hdmi_mixer(fdt)) {
                g_mem.clip(start);
                spares = start;
                span = bytes / 2;
            }
        }
    }
#endif
#ifdef KRNL_RK3326_R36S
    g_mem.clip(rk3326::kMmioStart);
#endif
    map_ram();
#ifdef KRNL_APPLE_SILICON
    if (g_apple_plat.uart.kind == hal::fdt::UartKind::kAppleS5l && g_apple_plat.uart.base != 0u) {
        g_uart_base = kDirectBase + static_cast<uintptr_t>(g_apple_plat.uart.base);
        g_console_kind = abi::kConsoleAppleS5lMmio;
        g_apple_s5l_uart = true;
        if (g_apple_plat.uart.irq != 0u) g_uart_irq = g_apple_plat.uart.irq;
    }
    if (g_apple_plat.intc.found && apple_silicon::is_apple_aic(g_apple_plat.intc.kind)) {
        const uintptr_t aic_base = kDirectBase + static_cast<uintptr_t>(g_apple_plat.intc.base0);
        const uintptr_t ev_base = g_apple_plat.intc.base1
            ? (kDirectBase + static_cast<uintptr_t>(g_apple_plat.intc.base1))
            : 0u;
        if (g_apple_plat.intc.kind == hal::fdt::IntcKind::kAppleAic3) {
            g_apple_aic.init_v3(aic_base, ev_base, true);
        } else if (g_apple_plat.intc.kind == hal::fdt::IntcKind::kAppleAic2) {
            g_apple_aic.init_v2(aic_base, ev_base, true);
        } else {
            g_apple_aic.init_v1(aic_base, true);
        }
        g_use_apple_aic = true;
        if (have_dtb) apple_silicon::resolve_aic_irqs(fdt, g_apple_plat, g_apple_aic);
    }
    // Configure discovered DARTs in bypass/identity mode for early DMA devices.
    for (size_t i = 0; i < g_apple_plat.dart_count; ++i) {
        hal::apple::AppleDart dart{};
        dart.init(kDirectBase + static_cast<uintptr_t>(g_apple_plat.darts[i].phys), g_apple_plat.darts[i].type);
        dart.enable_bypass_all();
    }
    // Bring up Apple PCIe Root Complex ECAM and ports if present in FDT.
    if (g_apple_plat.pcie.found && g_apple_plat.pcie.base != 0u) {
        const uintptr_t rc_va = g_apple_plat.pcie_rc.phys
            ? (kDirectBase + static_cast<uintptr_t>(g_apple_plat.pcie_rc.phys))
            : 0u;
        const char* pcie_compat = g_apple_plat.pcie_compat[0] ? g_apple_plat.pcie_compat : g_apple_plat.soc_name;
        g_apple_pcie.init(kDirectBase + static_cast<uintptr_t>(g_apple_plat.pcie.base),
                          g_apple_plat.pcie.buses, rc_va, 0u,
                          apple_silicon::soc_gen_from_compat(pcie_compat),
                          static_cast<size_t>(g_apple_plat.pcie_rc.size));
        g_apple_pcie.configure_soc_from_compat(pcie_compat);
        for (size_t i = 0; i < g_apple_plat.pcie_port_count && i < apple_silicon::kMaxPciePorts; ++i) {
            if (g_apple_plat.pcie_ports[i].phys == 0u) continue;
            const uintptr_t port_va = kDirectBase + static_cast<uintptr_t>(g_apple_plat.pcie_ports[i].phys);
            const uintptr_t phy_va = g_apple_plat.pcie_phys[i].phys
                ? (kDirectBase + static_cast<uintptr_t>(g_apple_plat.pcie_phys[i].phys))
                : 0u;
            const size_t idx = g_apple_pcie.port_count;
            if (g_apple_pcie.add_port(port_va, 16u, phy_va)) {
                (void)g_apple_pcie.bring_up_port(idx, 10000u);
            }
        }
    }
#endif
#ifdef KRNL_RASPI
    if (have_dtb && raspi::in_tree(fdt, "brcm,bcm2711-pcie")) (void)g_raspi_pcie.init(kDirectBase, g_raspi_mbox, timer_now, timer_freq());
    g_raspi.console = g_uart_base - kDirectBase;
    g_raspi.discover(have_dtb && raspi::in_tree(fdt, "simple-bus") ? &fdt : nullptr, kDirectBase, g_raspi_mbox, g_mem, g_ram_end);
#endif
#ifdef KRNL_RK3326_R36S
    rk3326::init_clocks_and_devices(kDirectBase, have_dtb ? &fdt : nullptr);
#endif
#ifdef KRNL_PINE_A64_PLUS
    init_boot_screen();
    const bool fel = args && hal::cmdline_has(args, "pine.fel=1");
    if (args && hal::cmdline_has(args, "pine.audio=1"))
        g_audio_status = pine::audio::enable(timer_now, timer_freq() / 1000u);
    pine::power::init(timer_now, timer_freq());
    bool mali = false;
    if (args && hal::cmdline_has(args, "pine.mali=1")) {
        fdt.walk([&](const hal::fdt::Node& node) {
            if (node.is_okay() && node.has_compatible("allwinner,sun50i-a64-mali") &&
                node.has_compatible("arm,mali-400")) mali = true;
        });
        if (mali && !pine::enable_mali_clock(timer_now, timer_freq() / 1000u))
            mali = false, g_mali_clock_failed = true;
    }
    g_platform.discover(fdt, fel, g_audio_status == pine::audio::Status::ready, mali);
    g_platform.enable();
    if (args && (hal::cmdline_has(args, "pine.ve=1") ||
                 (hal::cmdline_has(args, "pine.mali=1") && !hal::cmdline_has(args, "pine.ve=0"))))
        g_platform.enable_video(fdt, timer_now, timer_freq() / 1000u, kDirectBase);
#endif
#ifdef KRNL_APPLE_SILICON
    const uint64_t boot_vbar = g_use_apple_aic ? reinterpret_cast<uint64_t>(&hal_apple_vectors)
                                               : reinterpret_cast<uint64_t>(&hal_vectors);
    asm volatile("msr mdscr_el1, xzr; msr vbar_el1, %0; isb" : : "r"(boot_vbar));
#else
    asm volatile("msr mdscr_el1, xzr; msr vbar_el1, %0; isb" : : "r"(reinterpret_cast<uint64_t>(&hal_vectors)));
#endif
    if (have_dtb) {
        g_psci.init(fdt, g_mem, g_ram_end);
        if (g_psci.available() || kRaspi) init_cpu_records(fdt);
    }
    if (discover_acpi(dtb_addr, have_dtb ? &fdt : nullptr)) {
        if (!g_psci.available()) g_psci.init_acpi(g_acpi.arm_boot_arch);
        if (g_cpu.count() <= 1u && g_acpi.arch_cpu_count > 1u) init_cpu_records_acpi(g_acpi);
    }
#ifdef KRNL_RASPI
    if (!g_psci.available() && g_cpu.count() == 1) {
        // Four cores, started via the standard ARM64 spin-table (0xE0/0xE8/0xF0).
        (void)g_cpu.grow(4, g_mem, g_ram_end, [&](uint32_t c, Cpu& rec) {
            init_cpu_record(rec, c, c);
            rec.topo = hal::CpuTopology{.hw_id = c, .package = 0, .die = 0, .core = c, .thread = 0, .node = 0, .valid = 1};
        });
    }
#endif
    // The maintenance interrupt of the guests' controller is a private one of each CPU
    const bool guest_gic = g_cpu[0].el2 && g_gic_maintenance >= hw::gic::kSgis && g_gic_maintenance < hw::gic::kPrivate &&
                           (g_gic.v3() || (g_gic_control && g_gic_virtual_cpu));
    if (guest_gic) g_local_irqs |= 1u << g_gic_maintenance;
#ifdef KRNL_APPLE_SILICON
    const bool gic = !g_use_apple_aic;
#elif defined(KRNL_RASPI)
    const bool gic = !g_bcm_local.base;
    if (!gic) {
        g_bcm_local.init();
        g_bcm_intc.init();
    }
#else
    constexpr bool gic = true;
#endif
    (void)init_cpu_irqs(g_cpu[0]);
    if (gic) g_gic.init_distributor(g_cpu[0].gic);
#ifdef KRNL_RASPI
    for (uint32_t irq = 0; g_raspi.rp1.base && irq < g_gic.lines(); ++irq)
        if (g_raspi.of_rp1(irq)) g_gic.set_edge(irq);
    for (uint32_t irq = 32; g_raspi.external.link_up && irq < g_gic.lines(); ++irq)
        if (raspi::bcm2712::ExternalMsi::owns(irq - 32u)) g_gic.set_edge(irq);
#endif

    asm volatile("msr cntkctl_el1, %0; isb" : : "r"(2ULL)); // EL0VCTEN: allow EL0 reads of cntvct_el0

    // The Apple interrupt controller delivers the timers as FIQs of their own: no guests there yet.
#ifdef KRNL_APPLE_SILICON
    const bool guests = !g_use_apple_aic;
#else
    const bool guests = true;
#endif
    g_hyp.phys_ptr = phys_ptr;
    g_hyp.callbacks = &g_callbacks;
    g_hyp.now = timer_now;
    g_hyp.sync_code = icache_sync;
    g_hyp.timer_irq = guest_timer_irq;
    g_hyp.init(guests && g_cpu[0].el2);
    if (g_hyp.available && guest_gic) {
        g_hyp.gic_host.version = g_gic.v3() ? 3 : 2;
        g_hyp.gic_host.control = kDirectBase + static_cast<uintptr_t>(g_gic_control);
        g_hyp.gic_host.cpu_interface = g_gic_virtual_cpu;
        g_hyp.gic_host.kick = [](uint32_t cpu) { ipi_send(cpu); };
        guest_gic_cpu();
    }

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
#ifdef KRNL_PINE_A64_PLUS
        .console_write_screen = screen_write,
        .console_release_screen = [] { g_screen.pixels = nullptr; },
#else
        .console_write_screen = nullptr,
#endif
        .timer_now = timer_now,
        .timer_set_next = timer_set_next,
        .register_callbacks = register_callbacks,
        .irq_enable = irq_enable,
        .aspace_create = aspace_create,
        .aspace_destroy = aspace_destroy,
        .aspace_map_page = aspace_map_page,
        .aspace_switch = aspace_switch,
        .phys_write = phys_write,
        .phys_zero = phys_zero,
        .icache_sync = icache_sync,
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
        .reboot = (kPine || kRaspi || g_psci.available()
#ifdef KRNL_APPLE_SILICON
                   || g_apple_plat.wdt_phys != 0
#endif
                  ) ? reboot : nullptr,
        .suspend_s3 = suspend_s3,
        .hibernate_id = hibernate_id,
        .hibernate_boot_mods = hibernate_boot_mods,
        .hibernate_snapshot = hibernate_snapshot,
        .hibernate_restore = hibernate_restore,
        .poweroff_s4 = poweroff_s4,
        .kexec = kexec,
        .reboot_poll = reboot_poll,
        .aspace_query_page = aspace_query_page,
        .aspace_map_huge = aspace_map_huge,
        .prot_none_supported = true,
        .rtc_unix_secs = (kRaspi || kRk3326 || kAppleSilicon) ? nullptr
                       : kPine   ? +[]() -> uint64_t {
                             return hal::sunxi_rtc_unix_secs(kDirectBase + 0x01F00000ULL, false);
                         }
                       : +[]() -> uint64_t {
                             return mmio_read32(kPl031);
                         },
        .rtc_set_unix_secs = (kRaspi || kRk3326 || kAppleSilicon || kPine) ? nullptr : +[](uint64_t secs) {
            if (secs > 0xFFFFFFFFULL) return;
            mmio_write32(kPl031 + 0x08u, static_cast<uint32_t>(secs)); // RTCLR
        },
#ifdef KRNL_RASPI
        .msi_alloc = [](hal::CpuId, hal::MsiRoute* out) {
            uint32_t spi = 0, message = 0;
            if (!g_raspi.external.link_up || !g_raspi.external_msi.alloc(spi, message)) return false;
            *out = {.addr = raspi::bcm2712::kMsiTarget, .data = message, .irq = 32u + spi};
            return true;
        },
        .msi_free = [](hal::IrqId irq) { g_raspi.external_msi.release(irq - 32u); },
        .map_mmio = [](hal::PhysAddr pa, size_t len) -> void* {
            for (const raspi::Mmio& m : raspi::g_board->mmio)
                if (pa - m.base < m.size && len <= m.size - (pa - m.base)) return reinterpret_cast<void*>(kDirectBase + pa);
            return nullptr;
        },
#endif
        .wait_for_interrupt = wait_for_interrupt,
        .idle_state = idle_state,
        .idle_enter = idle_enter,
        .cpu_topology = cpu_topology,
#if defined(KRNL_PINE_A64_PLUS) || defined(KRNL_RASPI) || defined(KRNL_RK3326_R36S) || defined(KRNL_APPLE_SILICON)
        .boot_report = boot_report,
#endif
#ifdef KRNL_APPLE_SILICON
        .coproc_tlbi = coproc_tlbi,
#endif
#ifdef KRNL_RASPI
        .pci_host_window = [](uint32_t index, hal::PciHostWindow* out) {
            using namespace raspi::bcm2712;
            if (index || !g_raspi.external.link_up) return false;
            *out = {.base = kExternalBus, .limit = kExternalBus + kExternalSize - 1u, .raw = {}, .enabled = true};
            return true;
        },
#else
        .pci_host_window = [](uint32_t index, hal::PciHostWindow* out) { return hal::fdt::pci_memory_range(g_pci_tree, index, out); },
#endif
        .vm_query = vm_query_op,
        .vm_create = vm_create_op,
        .vm_destroy = vm_destroy_op,
        .vm_map = vm_map_op,
        .vcpu_create = vcpu_create_op,
        .vcpu_get_regs = vcpu_get_regs_op,
        .vcpu_set_regs = vcpu_set_regs_op,
        .vcpu_run = vcpu_run_op,
        .vm_irqchip = vm_irqchip_op,
        .vm_set_irq = vm_set_irq_op,
        .vcpu_wait = vcpu_wait_op,
        .vm_wake = vm_wake_op,
        .vcpu_mmio_write_info = vcpu_mmio_write_info_op,
#ifdef KRNL_PINE_A64_PLUS
        .cpu_power = pine::power::report,
#endif
#ifdef KRNL_RASPI
        .random = [](uint64_t* out) { return g_raspi.rng.base && g_raspi.rng.get(out); },
#endif
    };

    const hal::PhysAddr blk_phys = probe_virtio_mmio(2), net_phys = probe_virtio_mmio(1);
    const uint32_t blk_irq = blk_phys ? static_cast<uint32_t>(48 + ((blk_phys - 0x0a000000ULL) / 0x200ULL)) : 0;
    const uint32_t net_irq = net_phys ? static_cast<uint32_t>(48 + ((net_phys - 0x0a000000ULL) / 0x200ULL)) : 0;

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = static_cast<uint32_t>(sizeof(hal::Word) * 8),
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = static_cast<hal::PhysAddr>(dtb_addr),
        .timer_freq_hz = timer_freq(),
        .counter_retry_mask = kCounterRetryMask,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem.begin(),
        .mem_region_count = g_mem.count(),
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = g_cpu.count(),
#ifdef KRNL_PINE_A64_PLUS
        .console_kind = g_dw_apb_uart ? abi::kConsoleDwApbMmio : abi::kConsolePl011Mmio,
#else
        .console_kind = g_console_kind,
#endif
        .console_io_port = 0,
        .console_irq = g_uart_irq,
        .reserved_pad = 0,
        .console_phys = g_uart_base - kDirectBase,
        .blk_mmio_phys = blk_phys,
        .net_mmio_phys = net_phys,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = blk_irq,
        .net_irq = net_irq,
        .arch_name = "aarch64",
        .platform_name = kPine ? "pine-a64-plus" : kRk3326 ? "rk3326-r36s"
#ifdef KRNL_APPLE_SILICON
                       : (g_apple_plat.soc_name[0] ? g_apple_plat.soc_name : "apple-silicon"),
#elif defined(KRNL_RASPI)
                       : raspi::g_board->name,
#else
                       : "qemu-virt",
#endif
#ifdef KRNL_PINE_A64_PLUS
        .fb_phys = graphical ? g_screen.phys : 0,
        // This DRAM range was removed from the allocator before map_ram.
        // The A64 GPU reaches it at the CPU physical address.
        .fb_dma = graphical && (mali || spares) ? g_screen.phys : 0,
        .fb_spares = spares,
        .fb_spare_bytes = span,
        .fb_width = g_screen.width,
        .fb_height = g_screen.height,
        .fb_pitch = g_screen.stride * 4u,
        .fb_bpp = 32,
#elif defined(KRNL_RASPI)
        .fb_phys = g_fdt_fb.found ? g_fdt_fb.base : g_raspi_fb.phys,
        .fb_width = g_fdt_fb.found ? g_fdt_fb.width : g_raspi_fb.width,
        .fb_height = g_fdt_fb.found ? g_fdt_fb.height : g_raspi_fb.height,
        .fb_pitch = g_fdt_fb.found ? g_fdt_fb.stride : g_raspi_fb.pitch,
        .fb_bpp = g_fdt_fb.found ? g_fdt_fb.bpp : g_raspi_fb.bpp,
#else
        .fb_phys = g_fdt_fb.found ? g_fdt_fb.base : 0,
        .fb_width = g_fdt_fb.width,
        .fb_height = g_fdt_fb.height,
        .fb_pitch = g_fdt_fb.stride,
        .fb_bpp = g_fdt_fb.bpp,
#endif
        .dev_vbase = kDevVirtBase,
        .dev_vsize = kDevVirtSize,
        .pci_io_phys = g_pci_io,
#ifdef KRNL_RASPI
        .pci_mem_phys = g_raspi_pcie.link_up ? (raspi::kPcieCpuWindow - raspi::kPcieBusWindow)
                        : g_raspi.external.link_up ? raspi::bcm2712::kExternalCpu : 0,
#elif defined(KRNL_APPLE_SILICON)
        .pci_mem_phys = (g_apple_plat.pcie.found && g_apple_plat.pcie.mem_size)
                            ? (g_apple_plat.pcie.mem_cpu - g_apple_plat.pcie.mem_bus)
                            : 0,
#endif
        .phys_map_base = kDirectBase,
        .acpi_ecam_base = g_have_acpi ? static_cast<hal::PhysAddr>(g_acpi.ecam_base) : 0,
        .acpi_ecam_end_bus = g_have_acpi ? g_acpi.ecam_end_bus : 0,
        .acpi_ecam_start_bus = g_have_acpi ? g_acpi.ecam_start_bus : 0,
        .acpi_cpu_count = g_have_acpi ? g_acpi.cpu_count : 0,
        .acpi_aml_nodes = g_have_acpi ? g_acpi.aml_nodes : 0,
        .acpi_prt_count = g_have_acpi ? g_acpi.prt_count : 0,
        .acpi_rsdp = g_have_acpi ? g_acpi.rsdp : 0,
        .cmdline = have_dtb ? hal::fdt::bootargs(phys_ptr(dtb_addr)) : "",
#ifdef KRNL_PINE_A64_PLUS
        .platform_devices = g_platform.devices,
        .platform_device_count = g_platform.count,
        .console_flags = g_screen.phys && !graphical ? abi::kConsoleScreenKeyboard : 0u,
        .dma_limit = g_dma_end,
#elif defined(KRNL_RASPI)
        .platform_devices = g_raspi.devices,
        .platform_device_count = static_cast<uint32_t>(g_raspi.count),
        .dma_limit = g_dma_end,
#elif defined(KRNL_RK3326_R36S)
        .platform_devices = rk3326::g_devices,
        .platform_device_count = static_cast<uint32_t>(rk3326::g_device_count),
        .dma_limit = g_dma_end,
#elif defined(KRNL_APPLE_SILICON)
        .platform_devices = g_apple_plat.device_count ? g_apple_plat.devices : nullptr,
        .platform_device_count = static_cast<uint32_t>(g_apple_plat.device_count),
#else
        .platform_devices = g_fdt_dev_count ? g_fdt_devs : nullptr,
        .platform_device_count = static_cast<uint32_t>(g_fdt_dev_count),
#endif
    };

    kern_main(ops, boot);
}
