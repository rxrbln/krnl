// MIPS Malta HAL: GT-64120 system controller, PIIX4 (i8259, i8254, MC146818), 16550 on the ISA bus
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vpe.h"
#include "abi/endian.h"
#include "abi/platform.h"
#include "hw/uart16550.h"
#include "../../common/report.h"

namespace {

using namespace mips_hal;

// GT-64120: little-endian registers at the place YAMON and the QEMU boot stub move them to
constexpr uint32_t kGtBase       = 0x1BE00000u;
constexpr uint32_t kGtPci0IoLd   = 0x048u, kGtPci0IoHd = 0x050u;
constexpr uint32_t kGtPci0M0Ld   = 0x058u, kGtPci0M0Hd = 0x060u;
constexpr uint32_t kGtPci0M1Ld   = 0x080u, kGtPci0M1Hd = 0x088u;
constexpr uint32_t kGtPci0IoRemap = 0x0F0u, kGtPci0M0Remap = 0x0F8u, kGtPci0M1Remap = 0x100u;
constexpr uint32_t kGtPci0Cmd    = 0xC00u;
constexpr uint32_t kGtIntrCause  = 0xC18u;
constexpr uint32_t kGtPci0Iack   = 0xC34u;
constexpr uint32_t kGtPci0CfgAddr = 0xCF8u, kGtPci0CfgData = 0xCFCu;
constexpr uint32_t kGtCmdNoSwap  = (1u << 0) | (1u << 16); // master and slave byte swap off
constexpr uint32_t kGtAborts     = (1u << 18) | (1u << 19);

// CPU addresses of the PCI spaces; memory addresses are the same on both sides
constexpr uint32_t kPciIoPhys  = 0x18000000u, kPciIoSize = 0x00200000u;
constexpr uint32_t kPciMem0    = 0x10000000u, kPciMem0End = 0x17FFFFFFu;
constexpr uint32_t kPciMem1    = 0x18200000u, kPciMem1End = 0x1BDFFFFFu;
constexpr uint32_t kRamReach   = 0x10000000u; // RAM above it is not at its KSEG0 address
constexpr uint32_t kRamHigh    = 0x80000000u; // all of the RAM once more, where there is more than kRamReach
constexpr uint32_t kSoftRes    = 0x1F000500u;
constexpr uint32_t kSoftResGo  = 0x42u;

constexpr uint16_t kPic1 = 0x20, kPic2 = 0xA0, kElcr = 0x4D0;
constexpr uint16_t kPit0 = 0x40, kPitMode = 0x43;
constexpr uint32_t kPitHz = 1193182u;
constexpr uint16_t kRtcIndex = 0x70, kRtcData = 0x71;
constexpr uint32_t kIrqCount = 16u, kIrqCascade = 2u, kUartIrq = 4u;
constexpr uint32_t kCauseIp2 = 1u << 10; // i8259 INT

// PIIX4: function 0 routes PIRQA-D, function 3 holds the power management registers
constexpr uint8_t  kPiixSlot = 10;
constexpr uint32_t kPiixIsaId = 0x71108086u, kPiixPmId = 0x71138086u;
constexpr uint8_t  kPirqIrq[4] = {10, 10, 11, 11};
constexpr uint16_t kPmBase = 0x1000, kPciIoFirst = 0x2000;

hal::MemMap g_mem{kRamReach, kKseg0Base};
hal::BootModule g_boot_modules[hal::kMaxBootModules];
char g_cmdline[1024];
uint64_t g_timer_hz = 100'000'000u;
bool g_timer_measured = false;
uint8_t g_imr[2] = {static_cast<uint8_t>(0xFFu & ~(1u << kIrqCascade)), 0xFF};
kern::SpinLock g_pic_lock;
uint32_t g_io_next = kPciIoFirst;
bool g_power = false;

inline uint32_t gt_r(uint32_t reg) { return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(device_ptr(kGtBase + reg))); }
inline void gt_w(uint32_t reg, uint32_t v) { *reinterpret_cast<volatile uint32_t*>(device_ptr(kGtBase + reg)) = abi::cpu_to_le32(v); }
inline uint8_t inb(uint16_t port) { return *reinterpret_cast<volatile uint8_t*>(device_ptr(kPciIoPhys + port)); }
inline void outb(uint16_t port, uint8_t v) { *reinterpret_cast<volatile uint8_t*>(device_ptr(kPciIoPhys + port)) = v; }
inline void outw(uint16_t port, uint16_t v) { *reinterpret_cast<volatile uint16_t*>(device_ptr(kPciIoPhys + port)) = abi::cpu_to_le16(v); }

// =========================================================================
// Console: the firmware's line settings stay
// =========================================================================
void console_putc(char c) {
    for (uint32_t i = 0; i < 1000000u && !(inb(hw::kCom1 + hw::kUartLsr) & hw::kUartLsrThre); ++i) {}
    outb(hw::kCom1 + hw::kUartThr, static_cast<uint8_t>(c));
}

void console_write(const char* s, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == '\n') console_putc('\r');
        console_putc(s[i]);
    }
}

// =========================================================================
// PCI configuration through the GT-64120. It answers for device 0 itself, in its own byte order.
// =========================================================================
bool pci_select(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (slot >= 32u || func >= 8u || offset >= 0x100u || (bus == 0 && slot == 31u)) return false;
    gt_w(kGtIntrCause, ~kGtAborts);
    gt_w(kGtPci0CfgAddr, 0x80000000u | uint32_t{bus} << 16 | uint32_t{slot} << 11 | uint32_t{func} << 8 | (offset & 0xFCu));
    return true;
}

bool pci_aborted() {
    if (!(gt_r(kGtIntrCause) & kGtAborts)) return false;
    gt_w(kGtIntrCause, ~kGtAborts);
    return true;
}

uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (!pci_select(bus, slot, func, offset)) return 0xFFFFFFFFu;
    const uint32_t raw = *reinterpret_cast<volatile uint32_t*>(device_ptr(kGtBase + kGtPci0CfgData));
    const uint32_t v = bus == 0 && slot == 0 ? abi::le32_to_cpu(raw) : raw;
    return pci_aborted() ? 0xFFFFFFFFu : v;
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    if (!pci_select(bus, slot, func, offset)) return;
    *reinterpret_cast<volatile uint32_t*>(device_ptr(kGtBase + kGtPci0CfgData)) =
        bus == 0 && slot == 0 ? abi::cpu_to_le32(val) : val;
    (void)pci_aborted();
}

void pci_write8(uint8_t slot, uint8_t func, uint16_t offset, uint8_t val) {
    const uint32_t shift = (offset & 3u) * 8u;
    pci_write32(0, slot, func, offset, (pci_read32(0, slot, func, offset) & ~(0xFFu << shift)) | uint32_t{val} << shift);
}

bool pci_host_window(uint32_t idx, hal::PciHostWindow* out) {
    if (idx > 1u) return false;
    *out = {};
    out->base = idx ? kPciMem1 : kPciMem0;
    out->limit = idx ? kPciMem1End : kPciMem0End;
    out->raw[0] = gt_r(idx ? kGtPci0M1Ld : kGtPci0M0Ld);
    out->raw[1] = gt_r(idx ? kGtPci0M1Hd : kGtPci0M0Hd);
    out->enabled = true;
    return true;
}

// Board wiring of INTA-D to PIRQA-D by slot (YAMON, Linux fixup-malta.c irq_tab); other slots get no rotation.
uint32_t pci_route_irq(uint8_t bus, uint8_t slot, uint8_t, uint8_t pin, uint8_t legacy_irq) {
    if (pin == 0 || pin > 4u) return 0;
    if (bus != 0) return legacy_irq < kIrqCount ? legacy_irq : 0u;
    uint32_t pirq = pin - 1u;
    if (slot == 10u) pirq = 3;
    else if (slot == 11u) pirq = 1;
    else if (slot == 12u) pirq = 2;
    else if (slot >= 18u && slot <= 21u) pirq = (slot - 18u + pin - 1u) & 3u;
    return kPirqIrq[pirq];
}

// No firmware assigned the I/O ranges when the kernel was started directly; the kernel places memory ranges only.
void pci_assign_io(uint8_t slot, uint8_t func) {
    const uint32_t header = pci_read32(0, slot, func, 0x0Cu) >> 16 & 0x7Fu;
    if (header != 0) return;
    for (uint16_t reg = 0x10u; reg <= 0x24u; reg += 4u) {
        const uint32_t bar = pci_read32(0, slot, func, reg);
        if (!(bar & 1u)) {
            if ((bar & 6u) == 4u) reg += 4u; // 64-bit memory
            continue;
        }
        if (bar & ~3u) continue;
        pci_write32(0, slot, func, reg, 0xFFFFFFFFu);
        const uint32_t mask = pci_read32(0, slot, func, reg) & ~3u & 0xFFFFu;
        const uint32_t size = mask ? (~mask & 0xFFFFu) + 1u : 0u;
        pci_write32(0, slot, func, reg, bar);
        if (size == 0 || size > kPciIoSize) continue;
        const uint32_t at = (g_io_next + size - 1u) & ~(size - 1u);
        if (at + size > kPciIoSize) continue;
        pci_write32(0, slot, func, reg, at);
        g_io_next = at + size;
    }
}

void pci_init() {
    gt_w(kGtPci0Cmd, abi::is_big_endian() ? 0u : kGtCmdNoSwap);
    gt_w(kGtPci0IoLd, kPciIoPhys >> 21);
    gt_w(kGtPci0IoHd, (kPciIoPhys + kPciIoSize - 1u) >> 21 & 0x7Fu);
    gt_w(kGtPci0IoRemap, 0); // port 0 at the start of the window
    gt_w(kGtPci0M0Ld, kPciMem0 >> 21);
    gt_w(kGtPci0M0Hd, kPciMem0End >> 21 & 0x7Fu);
    gt_w(kGtPci0M0Remap, kPciMem0 >> 21);
    gt_w(kGtPci0M1Ld, kPciMem1 >> 21);
    gt_w(kGtPci0M1Hd, kPciMem1End >> 21 & 0x7Fu);
    gt_w(kGtPci0M1Remap, kPciMem1 >> 21);

    if (pci_read32(0, kPiixSlot, 0, 0) == kPiixIsaId)
        for (uint8_t i = 0; i < 4u; ++i) pci_write8(kPiixSlot, 0, 0x60u + i, kPirqIrq[i]);
    if (pci_read32(0, kPiixSlot, 3, 0) == kPiixPmId) {
        pci_write32(0, kPiixSlot, 3, 0x40u, kPmBase | 1u);
        pci_write8(kPiixSlot, 3, 0x80u, 1); // PMREGMISC: decode the range
        g_power = true;
    }
    for (uint8_t slot = 1; slot < 31u; ++slot) {
        const uint32_t id = pci_read32(0, slot, 0, 0);
        if ((id & 0xFFFFu) == 0xFFFFu) continue;
        const uint8_t funcs = pci_read32(0, slot, 0, 0x0Cu) >> 16 & 0x80u ? 8 : 1;
        for (uint8_t func = 0; func < funcs; ++func)
            if ((pci_read32(0, slot, func, 0) & 0xFFFFu) != 0xFFFFu) pci_assign_io(slot, func);
    }
}

// =========================================================================
// i8259 pair behind IP2; the GT-64120 runs the acknowledge cycle
// =========================================================================
void pic_write_imr(uint32_t bank) { outb(bank ? kPic2 + 1 : kPic1 + 1, g_imr[bank]); }

void pic_init() {
    static constexpr uint16_t kBase[2] = {kPic1, kPic2};
    for (uint32_t bank = 0; bank < 2u; ++bank) {
        outb(kBase[bank] + 1, 0xFF);
        outb(kBase[bank], 0x11);                         // ICW1: edge, cascade, ICW4
        outb(kBase[bank] + 1, static_cast<uint8_t>(bank * 8u)); // ICW2: vector = interrupt number
        outb(kBase[bank] + 1, bank ? kIrqCascade : 1u << kIrqCascade);
        outb(kBase[bank] + 1, 0x01);                     // ICW4: 8086 mode
        outb(kBase[bank], 0x0B);                         // OCW3: reads return the in-service register
        pic_write_imr(bank);
    }
    // the PCI interrupts are level triggered
    uint16_t level = 0;
    for (const uint8_t irq : kPirqIrq) level |= static_cast<uint16_t>(1u << irq);
    outb(kElcr, static_cast<uint8_t>(level));
    outb(kElcr + 1, static_cast<uint8_t>(level >> 8));
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= kIrqCount || irq == kIrqCascade) return false;
    kern::SpinLockGuard guard(g_pic_lock);
    g_imr[irq >> 3] &= static_cast<uint8_t>(~(1u << (irq & 7u)));
    pic_write_imr(irq >> 3);
    return true;
}

// The interrupt that the controller asks for, now masked and acknowledged. kIrqCount without one.
uint32_t pic_take() {
    kern::SpinLockGuard guard(g_pic_lock);
    const uint32_t irq = gt_r(kGtPci0Iack) & 0xFFu;
    if (irq >= kIrqCount) return kIrqCount;
    const uint32_t bank = irq >> 3;
    // without a request the controller answers with its level 7
    if ((irq & 7u) == 7u && !(inb(bank ? kPic2 : kPic1) & 0x80u)) {
        if (bank) outb(kPic1, 0x60 | kIrqCascade);
        return kIrqCount;
    }
    // masked until the kernel enables it again, after its owner serviced the device
    g_imr[bank] |= static_cast<uint8_t>(1u << (irq & 7u));
    pic_write_imr(bank);
    outb(bank ? kPic2 : kPic1, static_cast<uint8_t>(0x60 | (irq & 7u)));
    if (bank) outb(kPic1, 0x60 | kIrqCascade);
    return irq;
}

void on_irq(uint32_t pending) {
    if (pending & kCauseIp0) vpe_ipi_irq();
    if (!(pending & kCauseIp2)) return;
    const uint32_t irq = pic_take();
    if (irq < kIrqCount && g_state.callbacks && g_state.callbacks->on_irq) g_state.callbacks->on_irq(irq);
}

// =========================================================================
// Count rate, measured against channel 0 of the i8254
// =========================================================================
uint16_t pit_read() {
    outb(kPitMode, 0x00); // latch channel 0
    const uint32_t lo = inb(kPit0);
    return static_cast<uint16_t>(lo | uint32_t{inb(kPit0)} << 8);
}

void timer_measure() {
    constexpr uint32_t kTicks = kPitHz / 50u; // 20 ms
    outb(kPitMode, 0x34); // channel 0, both bytes, rate generator
    outb(kPit0, 0);
    outb(kPit0, 0);
    uint16_t last = pit_read();
    const uint32_t start = cp0_count();
    uint32_t ticks = 0, end = start;
    for (uint32_t tries = 0; ticks < kTicks && tries < 50'000'000u; ++tries) {
        const uint16_t now = pit_read();
        ticks += static_cast<uint16_t>(last - now);
        last = now;
        end = cp0_count();
    }
    if (ticks < kTicks) return; // the counter does not run: keep the assumed rate
    g_timer_hz = static_cast<uint64_t>(end - start) * kPitHz / ticks;
    g_timer_measured = true;
}

uint8_t rtc_r(uint8_t reg) {
    outb(kRtcIndex, reg);
    return inb(kRtcData);
}

void rtc_w(uint8_t reg, uint8_t v) {
    outb(kRtcIndex, reg);
    outb(kRtcData, v);
}

uint64_t rtc_read_epoch() { return hal::mc146818_unix_secs(rtc_r); }
void rtc_set_unix_secs(uint64_t secs) { hal::mc146818_set_unix_secs(rtc_r, rtc_w, secs); }

[[noreturn]] void reboot() {
    *reinterpret_cast<volatile uint32_t*>(device_ptr(kSoftRes)) = abi::cpu_to_le32(kSoftResGo);
    halt();
}

[[noreturn]] void shutdown() {
    if (g_power) outw(kPmBase + 4u, 1u << 13); // PM1 control: SLP_EN with sleep type 0, off
    reboot();
}

void boot_report(void (*put)(const char* s, size_t len)) {
    hal::Report r{put};
    r.s("[hal] cpu prid=").x(MIPS_MFC0(15, 0)).s(" tlb=").u(g_state.tlb_entries).s(g_state.fpu ? " fpu" : " no fpu");
    r.s(g_state.user_local ? " userlocal" : "").s(" icache line=").u(g_state.cache.iline);
    r.s(" dcache line=").u(g_state.cache.dline).s(" way=").u(g_state.cache.dway).s(" l2 line=").u(g_state.cache.sline).s("\n");
    if (g_state.window_size)
        r.s("[hal] ").u(g_state.window_size >> 20).s(" MiB of RAM from ").x(static_cast<uint32_t>(g_state.window_pa)).s(" on, mapped through the TLB\n");
    if (g_state.cache.dway > kPageSize) r.s("[hal] data cache ways are larger than a page: aliases are not handled\n");
    r.s("[hal] count ").u(static_cast<uint32_t>(g_timer_hz)).s(g_timer_measured ? " Hz, measured\n" : " Hz, assumed\n");
}

// A pointer from the boot loader is usable if it points into KSEG0 or KSEG1.
bool boot_ptr(uint32_t p) { return p >= kKseg0Base && p < kKseg1Base + kKsegSize; }

uint32_t parse_number(const char* s) {
    const uint32_t base = s[0] == '0' && (s[1] | 0x20) == 'x' ? (s += 2, 16u) : 10u;
    uint32_t v = 0;
    for (;; ++s) {
        const char c = *s;
        const uint32_t d = c >= '0' && c <= '9' ? static_cast<uint32_t>(c - '0')
                         : (c | 0x20) >= 'a' && (c | 0x20) <= 'f' ? static_cast<uint32_t>((c | 0x20) - 'a') + 10u : 99u;
        if (d >= base) return v;
        v = v * base + d;
    }
}

bool str_eq(const char* a, const char* b) {
    while (*a && *a == *b) ++a, ++b;
    return *a == *b;
}

// YAMON conventions: argv[0] is the image, the environment is a list of name and value pointers.
void boot_args(uint32_t argc, uint32_t argv, uint32_t envp, uint32_t memsize) {
    size_t n = 0;
    if (boot_ptr(argv) && argc < 64u) {
        const auto* args = reinterpret_cast<const uint32_t*>(argv);
        for (uint32_t i = 1; i < argc && boot_ptr(args[i]); ++i) {
            const char* s = reinterpret_cast<const char*>(args[i]);
            if (n && n + 1u < sizeof(g_cmdline)) g_cmdline[n++] = ' ';
            for (; *s && n + 1u < sizeof(g_cmdline); ++s) g_cmdline[n++] = *s;
        }
    }
    g_cmdline[n] = 0;

    uint32_t ram = boot_ptr(memsize) ? 0u : memsize;
    if (boot_ptr(envp)) {
        const auto* env = reinterpret_cast<const uint32_t*>(envp);
        for (uint32_t i = 0; i < 256u && boot_ptr(env[i]) && boot_ptr(env[i + 1u]); i += 2u) {
            const char* name = reinterpret_cast<const char*>(env[i]);
            // ememsize counts what is beyond KSEG0 as well
            if (!str_eq(name, "memsize") && !str_eq(name, "ememsize")) continue;
            const uint32_t v = parse_number(reinterpret_cast<const char*>(env[i + 1u]));
            if (v > ram) ram = v;
        }
    }
    if (ram < (16u << 20)) ram = 32u << 20;
    const uint32_t low = ram < kRamReach ? ram : kRamReach;
    // the vectors, YAMON's data and the kernel stay out
    const uint32_t first = (virt_to_phys(reinterpret_cast<uintptr_t>(_kernel_end)) + kPageSize - 1u) & ~(kPageSize - 1u);
    g_mem.add(first, low - first);
    if (ram > low) window_add(g_mem, kRamHigh + low, ram - low < kRamHigh ? ram - low : kRamHigh - low);
}

} // namespace

extern "C" [[noreturn]] void hal_main(uint32_t argc, uint32_t argv, uint32_t envp, uint32_t memsize) {
    init_common(Platform{
        .status_im = kCauseIp7 | kCauseIp2 | kCauseIp0,
        .cp0_timer = true,
        .irq = on_irq,
        .console_write = console_write,
    });
    outb(hw::kCom1 + hw::kUartIer, 0);
    boot_args(argc, argv, envp, memsize);
    pci_init();
    pic_init();
    timer_measure();
    const uint32_t cpus = cpus_add(vpe_count(), g_mem);

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    static const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
        .clock_source = []() -> const char* { return "cp0-count"; },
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
        .cache_clean = cache_clean,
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
        .cpu_start = vpe_start,
        .ipi_send = vpe_ipi_send,
        .cpu_idle = cpu_idle,
        .halt = halt,
        .shutdown = shutdown,
        .reboot = reboot,
        .aspace_query_page = aspace_query_page,
        .rtc_unix_secs = rtc_read_epoch,
        .rtc_set_unix_secs = rtc_set_unix_secs,
        .pci_route_irq = pci_route_irq,
        .map_mmio = map_mmio,
        .wait_for_interrupt = wait_for_interrupt,
        .boot_report = boot_report,
        .pci_host_window = pci_host_window,
    };

    static hal::BootInfo boot{};
    boot.abi_version = hal::kAbiVersion;
    boot.word_bits = 32;
    boot.page_size = kPageSize;
    boot.timer_freq_hz = g_timer_hz;
    boot.user_vbase = kUserVirtBase;
    boot.user_vsize = kUserVirtSize;
    boot.mem_regions = g_mem.begin();
    boot.mem_region_count = g_mem.count();
    boot.modules = g_boot_modules;
    boot.module_count = mod_count;
    boot.cpu_count = cpus;
    boot.console_kind = abi::kConsole16550Mmio;
    boot.console_irq = kUartIrq;
    boot.console_phys = kPciIoPhys + hw::kCom1;
    static const hal::PlatformDevice devices[] = {
        {.phys = kPciIoPhys + hw::kCom2, .size = hw::kUartRegs, .irq = 3u, .kind = abi::kPlatform16550, .clock_khz = 16u * hw::kUartBaseBaud / 1000u},
    };
    boot.platform_devices = devices;
    boot.platform_device_count = 1u;
    boot.arch_name = abi::is_big_endian() ? "mips" : "mipsel";
    boot.platform_name = "malta";
    boot.pci_io_phys = kPciIoPhys;
    boot.pci_mem_phys = 0;
    boot.call_frame = 16;
    boot.phys_map_base = kKseg0Base;
    boot.high_mem = g_state.window_pa;
    boot.high_mem_base = kWindowBase;
    boot.cmdline = g_cmdline[0] ? g_cmdline : nullptr;

    kern_main(ops, boot);
}
