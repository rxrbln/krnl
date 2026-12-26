// krnl HAL for the MIPS Creator CI20 (Ingenic JZ4780, XBurst)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "audio.h"
#include "cores.h"
#include "display.h"
#include "ethernet.h"
#include "gpu.h"
#include "nand.h"
#include "sd_slot.h"
#include "usb.h"
#include "wifi.h"
#include "hal/fdt.h"
#include "hw/uart16550.h"
#include "../../common/report.h"

namespace {

using namespace ci20;

// CGU, drivers/clk/ingenic/jz4780-cgu.c:30,754
constexpr uint32_t kClkgr1Uart4 = 1u << 10;

constexpr uint32_t kTcuIrqs = (1u << 27) | (1u << 26) | (1u << 25); // jz4780.dtsi:114, all in bank 0

// RTC, drivers/rtc/rtc-jz4740.c:24,30,148
constexpr uint32_t kRtcSec = 0x04u, kRtcScratchpad = 0x34u, kRtcValid = 0x12345678u;

// GPIO port C pins 10 and 20 in function 2 carry UART4, drivers/pinctrl/pinctrl-ingenic.c:1772,1830,3982
constexpr uint32_t kGpioPortC = 2u * 0x100u, kUart4Pins = (1u << 10) | (1u << 20);

// The UART runs only with this bit of the FIFO control register, drivers/tty/serial/8250/8250_ingenic.c:37
constexpr uint32_t kUartFcrUme = 1u << 4;
constexpr uint32_t kBaud = 115200u;

hal::BootModule g_boot_modules[hal::kMaxBootModules];
char g_cmdline[1024];

inline uint32_t uart_r(uint32_t reg) { return reg_r(kUart4Base + (reg << 2)); }
inline void uart_w(uint32_t reg, uint32_t v) { reg_w(kUart4Base + (reg << 2), v); }

// =========================================================================
// Console: UART4, a 16550 with registers four bytes apart
// =========================================================================
void console_init() {
    reg_w(kCguBase + kCguClkgr1, reg_r(kCguBase + kCguClkgr1) & ~kClkgr1Uart4);
    const uint32_t port = kGpioBase + kGpioPortC;
    reg_w(port + kGpioInt + kGpioClear, kUart4Pins);
    reg_w(port + kGpioMsk + kGpioClear, kUart4Pins);
    reg_w(port + kGpioPat1 + kGpioSet, kUart4Pins);
    reg_w(port + kGpioPat0 + kGpioClear, kUart4Pins);

    const uint32_t divisor = (kExtHz + 8u * kBaud) / (16u * kBaud);
    uart_w(hw::kUartIer, 0);
    uart_w(hw::kUartLcr, hw::kUartLcrDlab);
    uart_w(hw::kUartDll, divisor & 0xFFu);
    uart_w(hw::kUartDlm, divisor >> 8);
    uart_w(hw::kUartLcr, hw::kUartLcr8);
    uart_w(hw::kUartFcr, kUartFcrUme | hw::kUartFcrEnable | hw::kUartFcrClearRx | hw::kUartFcrClearTx);
    uart_w(hw::kUartMcr, hw::kUartMcrDtr | hw::kUartMcrRts);
}

void console_putc(char c) {
    for (uint32_t spin = 0; spin < 1'000'000u && !(uart_r(hw::kUartLsr) & hw::kUartLsrThre); ++spin) {}
    uart_w(hw::kUartThr, static_cast<uint8_t>(c));
}

void console_write(const char* s, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == '\n') console_putc('\r');
        console_putc(s[i]);
    }
}

// =========================================================================
// Timers: the XBurst has no CP0 Count. The 64-bit OST gives the time, a TCU channel for each core the next tick.
// Channels 1 and 2 take register writes late, so core 1 has channel 3. All of them interrupt core 0 only.
// =========================================================================
constexpr uint32_t kTickChannel[kCores] = {0u, 3u};
constexpr uint32_t kTickChannels = 1u << kTickChannel[0] | 1u << kTickChannel[1];
kern::SpinLock g_tick_lock; // a channel is stopped by core 0 and started by its own core

constexpr uint32_t tick_reg(uint32_t reg, hal::CpuId cpu) { return reg + kTickChannel[cpu] * 0x10u; }

void timer_init() {
    tcu_w(kTcuTmsr, ~0u);
    tcu_w(kTcuTscr, kTickChannels | kChanOst);
    tcu_w(kTcuTecr, kTickChannels | kChanOst);
    tcu_w(kOstTcsr, kTcsrExt | kOstPrescale << kTcsrPrescaleLsb | kOstCntMd);
    tcu_w(kOstDr, ~0u);
    tcu_w(kOstCntl, 0);
    tcu_w(kOstCnth, 0);
    tcu_w(kTcuTesr, kChanOst);
    for (hal::CpuId cpu = 0; cpu < kCores; ++cpu) {
        tcu_w(tick_reg(kTcuTcsr0, cpu), kTcsrExt | kOstPrescale << kTcsrPrescaleLsb);
        tcu_w(tick_reg(kTcuTdhr0, cpu), kTickMax);
    }
    tcu_w(kTcuTfcr, ~0u);
    tcu_w(kTcuTmcr, kTickChannels); // only the full matches interrupt
}

// The channels count EXCLK / 4^n up to 16 bits: the smallest divider that holds the delay, a longer one ends early.
void tick_set_next(uint64_t deadline_ticks) {
    const uint64_t now = ost_now();
    uint64_t count = deadline_ticks > now ? deadline_ticks - now : 0;
    uint32_t prescale = kOstPrescale;
    for (; prescale < kTcsrPrescaleMax && count > kTickMax; ++prescale) count >>= 2;
    if (count > kTickMax) count = kTickMax;
    if (count < 2u) count = 2u;
    const hal::CpuId cpu = current_cpu_id();
    const uint32_t chan = 1u << kTickChannel[cpu];
    kern::SpinLockGuard guard(g_tick_lock);
    for (;; count = count * 2u < kTickMax ? count * 2u : kTickMax) {
        tcu_w(kTcuTecr, chan);
        tcu_w(tick_reg(kTcuTcsr0, cpu), kTcsrExt | prescale << kTcsrPrescaleLsb);
        tcu_w(tick_reg(kTcuTdfr0, cpu), static_cast<uint32_t>(count));
        tcu_w(tick_reg(kTcuTcnt0, cpu), 0);
        tcu_w(kTcuTfcr, chan);
        tcu_w(kTcuTesr, chan);
        // past the compare value without a match, the event would come a whole wrap later
        if (tcu_r(tick_reg(kTcuTcnt0, cpu)) <= count || (tcu_r(kTcuTfr) & chan)) break;
    }
}

// Ticks that are due, for this core and through the mailbox for the other one
void tick_irq() {
    uint32_t due;
    {
        kern::SpinLockGuard guard(g_tick_lock);
        due = tcu_r(kTcuTfr) & ~tcu_r(kTcuTmr) & kTickChannels;
        tcu_w(kTcuTecr, due); // one shot
        tcu_w(kTcuTfcr, due);
    }
    const hal::CpuId me = current_cpu_id();
    for (hal::CpuId cpu = 0; cpu < kCores; ++cpu)
        if (cpu != me && (due >> kTickChannel[cpu] & 1u)) mail_send(cpu, kMailTimer);
    if (due >> kTickChannel[me] & 1u) timer_tick();
}

// =========================================================================
// Interrupts: INTC behind IP2, level triggered
// =========================================================================
inline uint32_t intc_reg(uint32_t bank, uint32_t reg) { return kIntcBase + bank * kIntcBankSize + reg; }

void intc_init() {
    for (uint32_t bank = 0; bank < kIntcBanks; ++bank) reg_w(intc_reg(bank, kIntcSetMask), ~0u);
    reg_w(intc_reg(0, kIntcClearMask), kTcuIrqs);
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= kGpioIrqBase) {
        const uint32_t port = (irq - kGpioIrqBase) >> 5, bit = 1u << (irq & 31u);
        if (port >= kGpioPorts || !(reg_r(gpio_reg(port, kGpioInt)) & bit)) return false;
        reg_w(gpio_reg(port, kGpioFlag) + kGpioClear, bit);
        reg_w(gpio_reg(port, kGpioMsk) + kGpioClear, bit);
        reg_w(intc_reg(0, kIntcClearMask), 1u << (kGpioIntcTop - port));
        return true;
    }
    if (irq < 32u && ((kTcuIrqs | kGpioIntcIrqs) >> irq & 1u)) return false;
    reg_w(intc_reg(irq >> 5, kIntcClearMask), 1u << (irq & 31u));
    return true;
}

// A pin stays masked from its interrupt until the kernel enables it again.
void gpio_irq(uint32_t ports) {
    for (uint32_t port = 0; port < kGpioPorts; ++port) {
        if (!(ports >> (kGpioIntcTop - port) & 1u)) continue;
        uint32_t req = reg_r(gpio_reg(port, kGpioFlag)) & reg_r(gpio_reg(port, kGpioInt)) & ~reg_r(gpio_reg(port, kGpioMsk));
        if (req) reg_w(gpio_reg(port, kGpioMsk) + kGpioSet, req);
        for (; req; req &= req - 1u) {
            const uint32_t irq = kGpioIrqBase + port * 32u + static_cast<uint32_t>(__builtin_ctz(req));
            if (g_state.callbacks && g_state.callbacks->on_irq) g_state.callbacks->on_irq(irq);
        }
    }
}

void mail_irq() {
    const uint32_t action = mail_take();
    if (action & kMailTimer) timer_tick();
    if (action & kMailIpi) got_ipi();
}

void on_irq(uint32_t pending) {
    if (pending & kCauseIp3) mail_irq();
    if (!(pending & kCauseIp2)) return;
    for (uint32_t bank = 0; bank < kIntcBanks; ++bank) {
        uint32_t req = reg_r(intc_reg(bank, kIntcPending));
        if (bank == 0 && (req & kTcuIrqs)) {
            req &= ~kTcuIrqs;
            tick_irq();
        }
        if (bank == 0 && (req & kGpioIntcIrqs)) {
            gpio_irq(req & kGpioIntcIrqs);
            req &= ~kGpioIntcIrqs;
        }
        // masked until the kernel enables it again, after its owner serviced the device
        if (req) reg_w(intc_reg(bank, kIntcSetMask), req);
        for (; req; req &= req - 1u) {
            const uint32_t irq = bank * 32u + static_cast<uint32_t>(__builtin_ctz(req));
            if (g_state.callbacks && g_state.callbacks->on_irq) g_state.callbacks->on_irq(irq);
        }
    }
}

// =========================================================================
// Clock, reset
// =========================================================================
// The seconds are valid once somebody set them; two equal reads rule out one during the update.
uint64_t rtc_read_epoch() {
    if (reg_r(kRtcBase + kRtcScratchpad) != kRtcValid) return 0;
    uint32_t secs = reg_r(kRtcBase + kRtcSec);
    for (uint32_t tries = 0; tries < 5u; ++tries) {
        const uint32_t again = reg_r(kRtcBase + kRtcSec);
        if (again == secs) return secs;
        secs = again;
    }
    return 0;
}

// The watchdog with a period of zero, as drivers/watchdog/jz4740_wdt.c:106 restarts
[[noreturn]] void reboot() {
    tcu_w(kTcuTscr, kChanWdt);
    tcu_w(kWdtTcer, 0);
    tcu_w(kWdtTcsr, kTcsrExt | kTcsrPrescaleMax << kTcsrPrescaleLsb);
    tcu_w(kWdtTdr, 0);
    tcu_w(kWdtTcnt, 0);
    tcu_w(kWdtTcer, 1);
    halt();
}

[[noreturn]] void shutdown() {
    static constexpr char kMsg[] = "[hal] ci20: no power off, halted\n";
    console_write(kMsg, sizeof(kMsg) - 1);
    halt();
}

void boot_report(void (*put)(const char* s, size_t len)) {
    hal::Report r{put};
    r.s("[hal] cpu prid=").x(MIPS_MFC0(15, 0)).s(" tlb=").u(g_state.tlb_entries).s(g_state.fpu ? " fpu" : " no fpu");
    r.s(g_state.user_local ? " userlocal" : "").s(" icache line=").u(g_state.cache.iline).s(" size=").u(g_state.cache.isize);
    r.s(" dcache line=").u(g_state.cache.dline).s(" way=").u(g_state.cache.dway);
    r.s(" l2 line=").u(g_state.cache.sline).s(" size=").u(g_state.cache.ssize).s("\n");
    if (g_state.cache.dway > kPageSize) r.s("[hal] data cache ways are larger than a page: aliases are not handled\n");
    r.s("[hal] ost ").u(kTimerHz).s(" Hz, ").u(kRamLow >> 20).s(" MiB of RAM in the direct map, ");
    r.u(g_state.window_size >> 20).s(" MiB mapped through the TLB\n");
}

// A pointer from the boot loader is usable if it points into KSEG0 or KSEG1.
bool boot_ptr(uint32_t p) { return p >= kKseg0Base && p < kKseg1Base + kKsegSize; }

// U-Boot passes a device tree (a0 = -2, a1 = its address) or argc and argv; argv[0] is not an argument.
void boot_args(uint32_t a0, uint32_t a1) {
    size_t n = 0;
    if (a0 == static_cast<uint32_t>(-2) && boot_ptr(a1)) {
        if (const char* s = hal::fdt::bootargs(a1))
            for (; *s && n + 1u < sizeof(g_cmdline); ++s) g_cmdline[n++] = *s;
    } else if (boot_ptr(a1) && a0 < 64u) {
        const auto* args = reinterpret_cast<const uint32_t*>(a1);
        for (uint32_t i = 1; i < a0 && boot_ptr(args[i]); ++i) {
            const char* s = reinterpret_cast<const char*>(args[i]);
            if (n && n + 1u < sizeof(g_cmdline)) g_cmdline[n++] = ' ';
            for (; *s && n + 1u < sizeof(g_cmdline); ++s) g_cmdline[n++] = *s;
        }
    }
    g_cmdline[n] = 0;
    // the vectors and the kernel stay out
    const uint32_t first = (virt_to_phys(reinterpret_cast<uintptr_t>(_kernel_end)) + kPageSize - 1u) & ~(kPageSize - 1u);
    g_mem.add(first, kRamLow - first);
    window_add(g_mem, kRamHigh, kRamHighSize);
}

int32_t platform_call(const hal::PlatformDevice& dev, abi::PlatformCall& call, void* data) {
    if (dev.kind == abi::kPlatformIngenicAic) return sound_call(call);
    return dev.kind == abi::kPlatformIngenicNand ? nand_call(call) : display_call(dev, call, data);
}

// No PCI on this SoC.
uint32_t pci_read32(uint8_t, uint8_t, uint8_t, uint16_t) { return 0xFFFFFFFFu; }
void pci_write32(uint8_t, uint8_t, uint8_t, uint16_t, uint32_t) {}

} // namespace

extern "C" [[noreturn]] void hal_main(uint32_t a0, uint32_t a1, uint32_t, uint32_t) {
    console_init();
    init_common(Platform{
        .status_im = kCauseIp2 | kCauseIp3,
        .cp0_timer = false,
        .cca_write_combine = 1u, // XBurst: cacheable, write accelerated (Linux cpu-probe.c:1820)
        .icache_vtag = true,     // Linux cpu-probe.c:1767
        .irq = on_irq,
        .console_write = console_write,
        .secondary_init = mail_enable,
    });
    boot_args(a0, a1);
    intc_init();
    timer_init();
    add_sd_slot();
    add_ethernet();
    add_display(g_cmdline);
    add_gpu();
    add_nand();
    add_wifi();
    add_sound();
    add_usb();
    const uint32_t cpus = cores_init();

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    static const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = ost_now,
        .clock_source = []() -> const char* { return "ingenic-ost"; },
        .timer_set_next = tick_set_next,
        .rtc_read_epoch = rtc_read_epoch,
        .register_callbacks = register_callbacks,
        .irq_enable = irq_enable,
        .aspace_create = aspace_create,
        .aspace_destroy = aspace_destroy,
        .aspace_map_page = aspace_map_page,
        .aspace_switch = aspace_switch,
        .phys_write = phys_write,
        .phys_zero = phys_zero,
        .icache_sync = icache_sync,
        .icache_sync_cpu = icache_sync_cpu,
        .cache_clean = cache_clean,
        .cache_wb_cpu = cache_wb_cpu,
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
        .task_grant_io = task_grant_io,
        .task_set_current = task_set_current,
        .task_run_current = task_run_current,
        .pci_read32 = pci_read32,
        .pci_write32 = pci_write32,
        .cpu_id = current_cpu_id,
        .cpu_start = core_start,
        .ipi_send = ipi_send,
        .cpu_idle = cpu_idle,
        .halt = halt,
        .shutdown = shutdown,
        .reboot = reboot,
        .aspace_query_page = aspace_query_page,
        .rtc_unix_secs = rtc_read_epoch,
        .map_mmio = map_mmio,
        .wait_for_interrupt = wait_for_interrupt,
        .boot_report = boot_report,
        .platform_call = platform_call,
    };

    static hal::BootInfo boot{};
    boot.abi_version = hal::kAbiVersion;
    boot.word_bits = 32;
    boot.page_size = kPageSize;
    boot.timer_freq_hz = kTimerHz;
    boot.user_vbase = kUserVirtBase;
    boot.user_vsize = kUserVirtSize;
    boot.mem_regions = g_mem.begin();
    boot.mem_region_count = g_mem.count();
    boot.modules = g_boot_modules;
    boot.module_count = mod_count;
    boot.platform_devices = g_devices.data();
    boot.platform_device_count = g_devices.count();
    boot.cpu_count = cpus;
    boot.console_kind = abi::kConsoleIngenicMmio;
    boot.console_irq = kUart4Irq;
    boot.console_phys = kUart4Base;
    boot.arch_name = abi::is_big_endian() ? "mips" : "mipsel";
    boot.platform_name = "ci20";
    boot.call_frame = 16;
    boot.phys_map_base = kKseg0Base;
    boot.high_mem = g_state.window_pa;
    boot.high_mem_base = kWindowBase;
    boot.cmdline = g_cmdline[0] ? g_cmdline : nullptr;

    kern_main(ops, boot);
}
