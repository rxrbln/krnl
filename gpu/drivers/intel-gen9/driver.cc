// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/fb_drv.h"
#include "common/read_all.h"

namespace fb {
// Whiskey Lake eDP with Cannon Point PWM. Keep the firmware GGTT
// and link training intact. The aperture outside the scanout is not ours.
namespace {
constexpr uint32_t kEdpDdi = 0x6f400;
constexpr uint32_t kPwmCtl = 0xc8250, kPwmPeriod = 0xc8254, kPwmDuty = 0xc8258;
constexpr uint32_t kEnable = 1u << 31;
struct Panel : FbDev {
    volatile uint32_t* regs = nullptr;
    uint64_t mm_size = 0, aperture_size = 0, offset = 0;
    uint32_t read(uint32_t offset) const { return regs[offset / 4]; }

    int pipe() const {
        const uint32_t ddi = read(kEdpDdi);
        if (ddi == ~0u || !(ddi & kEnable)) return -1;
        const int input = (ddi >> 12) & 7;
        if (!input) return 0;
        return input >= 4 && input <= 6 ? input - 4 : -1;
    }

    // Keep firmware link training, timing, DDB and GGTT. Only change the
    // linear primary plane and the pipe scaler on this known eDP layout.
    static constexpr uint32_t kSrc = 0x6001c, kStride = 0x70188, kSize = 0x70190;
    static constexpr uint32_t kSurf = 0x7019c, kFrames = 0x70040, kLine = 0x70000;
    static constexpr uint32_t kScale = 0x68180, kWin = 0x68174, kPos = 0x68170;
    // 1920x1080, total 2080x1142. Keep the existing timings and PLL.
    static constexpr uint32_t kHorizontal = (2079u << 16) | 1919u;
    static constexpr uint32_t kVertical = (1141u << 16) | 1079u;
    static constexpr uint32_t kLinearXrgb = kEnable | (4u << 24);
    static constexpr uint32_t kNative = (1920u << 16) | 1080u;
    static constexpr uint32_t kFit = 0x90800000; // firmware pipe fitter, bilinear
    static constexpr uint32_t kNativeBytes = 1920 * 1080 * 4;
    bool can_fit = false;
    void write(uint32_t reg, uint32_t value) { regs[reg / 4] = value; }

    // Stop before a repeated scratch page. Check one additional mapping
    // so the last page of the larger framebuffer cannot be the scratch.
    bool backed() const {
        constexpr uint32_t gtt = 8u << 20, pages = (kNativeBytes + 4095) / 4096;
        if (offset || aperture_size < kNativeBytes || mm_size < gtt + (pages + 1) * 8) return false;
        auto entry = [&](uint32_t n) {
            const uint32_t r = gtt + n * 8;
            return (uint64_t{read(r + 4)} << 32) | read(r);
        };
        const uint64_t first = entry(0);
        if (!(first & 1) || !(first & 0xfffff000u)) return false;
        for (uint32_t i = 1; i <= pages; ++i)
            if (entry(i) != first + i * 4096u) return false;
        return true;
    }

    bool layout() const {
        return pipe() == 0 && read(0x6f000) == kHorizontal && read(0x6f00c) == kVertical &&
               read(0x70180) == kLinearXrgb && !read(kSurf) && !(read(0x701ac) & ~4095u) &&
               !read(0x7018c) && !read(0x701a4) && !read(kPos) && !(read(0x68280) & kEnable) &&
               !(read(0x70280) & kEnable) && !(read(0x70380) & kEnable) && !(read(0x70080) & 0x3f) &&
               (read(0x70240) & kEnable) && backed();
    }

    bool matches(uint32_t w, uint32_t h) const {
        return read(kSrc) == ((w - 1) << 16 | (h - 1)) && read(kSize) == ((h - 1) << 16 | (w - 1)) &&
               read(kStride) == w / 16 && read(kScale) == (w == 1920 ? 0 : kFit) &&
               read(kWin) == (w == 1920 ? 0 : kNative);
    }

    void geometry(uint32_t w, uint32_t h) {
        width = w;
        height = h;
        pitch = 4 * w;
        fb_bytes = pitch * h;
    }

    bool next_frame() const {
        const uint32_t before = read(kFrames);
        for (unsigned i = 0; i < 200000; ++i) {
            const uint32_t now = read(kFrames);
            if (now != before && now != ~0u && (read(kLine) & 8191u) < 540) return true;
        }
        return false;
    }

    void program(uint32_t w, uint32_t h) {
        write(kSrc, (w - 1) << 16 | (h - 1));
        write(kStride, w / 16);
        write(kSize, (h - 1) << 16 | (w - 1));
        write(kScale, w == 1920 ? 0 : kFit);
        write(kPos, 0);
        write(kWin, w == 1920 ? 0 : kNative);
        write(kSurf, 0); // arm plane at the next vblank
        (void)read(kSurf);
    }

    // Fixed 1080p60 RGB mirror on DDI B. Use the firmware's partition of
    // display memory and its HDMI voltage table. No new GGTT mappings.
    static constexpr uint32_t kPower = 0x45404, kPowerMask = kEnable | 32u;
    static constexpr uint32_t kPll = 0x46014, kLock = 0x6c060, kPllMode = 0x6c058;
    static constexpr uint32_t kRoute = 0x6c05c, kGate = 1u << 16, kRouteMask = kGate | 56u;
    static constexpr uint32_t kPort = 0x64100, kClock = 0x46144, kFunc = 0x61400;
    static constexpr uint32_t kPipeB = 0x71008, kPlaneB = 0x71180, kSurfaceB = 0x7119c;
    static constexpr uint32_t kActive = 1u << 30;
    static constexpr uint32_t saved_regs[] = {
        0x61000, 0x61004, 0x61008, 0x6100c, 0x61010, 0x61014, 0x61028, 0x6102c, 0x6101c,
        0x71240, 0x71188, 0x7118c, 0x71190, 0x711a4, kPlaneB, kSurfaceB, kPipeB, kFunc, kPort
    };
    uint32_t saved[sizeof(saved_regs) / sizeof(uint32_t)]{};
    uint32_t power, route, pll_mode, cfg1, cfg2, pll;
    enum Stage { Idle, Power, Lock, Clock, Pipe, Port, Plane, Running } stage = Idle;
    uint32_t failure = 0;
    bool inherited = false;

    // A kexec leaves the display running but loses our register snapshot.
    // Recognize only our exact routing, timings, PLL and shared surface.
    bool retained() const {
        return (read(kPower) & (kPowerMask | (kPowerMask >> 1))) == (kPowerMask | (kPowerMask >> 1)) &&
               (read(kRoute) & kRouteMask) == 0x18 && (read(kPllMode) & 0xfc0) == (0x21 << 6) &&
               (read(kPll) & kEnable) && (read(kLock) & 256) && read(0x6c040) == 0x80400173 &&
               read(0x6c044) == 0x3a5 && read(kClock) == (2u << 29) &&
               (read(kPipeB) & (kEnable | kActive)) == (kEnable | kActive) &&
               read(kFunc) == 0x91030000 && (read(kPort) & kEnable) &&
               read(0x61000) == ((2199u << 16) | 1919u) && read(0x6100c) == ((1124u << 16) | 1079u) &&
               read(0x61008) == ((2051u << 16) | 2007u) && read(0x61014) == ((1088u << 16) | 1083u) &&
               read(kPlaneB) == kLinearXrgb && read(0x71188) == 120 && read(0x71190) == read(kSize) &&
               !read(kSurfaceB) && !(read(0x711ac) & ~4095u) && !(read(0x72008) & kEnable);
    }

    void update(uint32_t reg, uint32_t mask, uint32_t value) {
        write(reg, (read(reg) & ~mask) | (value & mask));
        (void)read(reg);
    }

    bool wait_bits(uint32_t reg, uint32_t mask, uint32_t value) const {
        for (unsigned i = 0; i < 200000; ++i)
            if ((read(reg) & mask) == value) return true;
        return false;
    }

    bool frame_b() const {
        const auto frame = read(0x71040);
        for (unsigned i = 0; i < 300000; ++i)
            if (read(0x71040) != frame) return true;
        return false;
    }

    bool stop_mirror() {
        if (stage == Idle) return true;
        if (stage >= Plane) {
            write(kPlaneB, 0);
            write(kSurfaceB, 0);
            if (!frame_b()) return false;
            stage = Port;
        }
        if (stage >= Port) {
            update(kPort, kEnable, 0);
            if (!wait_bits(kPort, 128, 128)) return false;
            stage = Pipe;
        }
        if (stage >= Pipe) {
            write(kPipeB, 0);
            if (!wait_bits(kPipeB, kActive, 0)) return false;
            write(kFunc, 0);
            if (!inherited) {
                for (unsigned i = 0; i < sizeof(saved) / sizeof(*saved); ++i)
                    write(saved_regs[i], saved[i]);
            }
            write(kClock, 0);
            stage = Clock;
        }
        if (stage >= Lock) {
            update(kRoute, kGate, kGate);
            write(kPll, inherited ? read(kPll) & ~kEnable : pll);
            if (!wait_bits(kLock, 256, 0)) return false;
            if (inherited) {
                // Leave the clock gated and preserve unknown power requests.
                inherited = false;
                stage = Idle;
                return true;
            }
            write(0x6c040, cfg1);
            write(0x6c044, cfg2);
            update(kPllMode, 0xfc0, pll_mode);
            update(kRoute, kRouteMask, route);
        }
        update(kPower, kPowerMask, power);
        stage = Idle;
        return true;
    }

    bool abort_mirror() {
        failure = stage;
        (void)stop_mirror();
        return false;
    }

    bool mirror() {
        if (stage != Idle) return stage == Running;
        failure = 0;
        if (width != 1920 || height != 1080 || pitch != 7680 || !layout() || !matches(width, height) ||
            !(read(0xc4000) & (1u << 21)) || !(read(kPower) & kActive) ||
            (read(kPll) & kEnable) || (read(kLock) & 256) || read(kClock) ||
            (read(kPipeB) & (kEnable | kActive)) || (read(0x72008) & (kEnable | kActive)) ||
            ((read(kFunc) | read(kPort) | read(kPlaneB) | read(0x71280) | read(0x71380) |
              read(0x68980) | read(0x68a80)) & kEnable) || (read(0x71080) & 63) ||
            read(0x7027c) != 0x01bd0000 || read(0x7127c) != 0x037b01be ||
            read(0x64ea8) != 0x18 || read(0x64eac) != 0xa1) return false;
        power = read(kPower);
        route = read(kRoute);
        pll_mode = read(kPllMode);
        pll = read(kPll);
        cfg1 = read(0x6c040);
        cfg2 = read(0x6c044);
        stage = Power;
        update(kPower, kPowerMask, kPowerMask);
        if (!wait_bits(kPower, kPowerMask >> 1, kPowerMask >> 1)) return abort_mirror();
        for (unsigned i = 0; i < sizeof(saved) / sizeof(*saved); ++i)
            saved[i] = read(saved_regs[i]);

        // DPLL1, 24 MHz reference, 371.25 x 24 MHz / (2 x 3 x 2 x 5) = 148.5 MHz.
        stage = Lock;
        update(kRoute, kGate, kGate);
        update(kPllMode, 0xfc0, 0x21 << 6);
        write(0x6c040, kEnable | (8192u << 9) | 371u);
        write(0x6c044, 0x3a5);
        (void)read(0x6c044);
        write(kPll, pll | kEnable);
        if (!wait_bits(kLock, 256, 256)) return abort_mirror();
        stage = Clock;
        update(kRoute, kRouteMask, 0x18);
        write(kClock, 2u << 29);
        stage = Pipe;
        write(0x61000, (2199u << 16) | 1919u);
        write(0x61004, (2199u << 16) | 1919u);
        write(0x61008, (2051u << 16) | 2007u);
        write(0x6100c, (1124u << 16) | 1079u);
        write(0x61010, (1124u << 16) | 1079u);
        write(0x61014, (1088u << 16) | 1083u);
        write(0x61028, 0);
        write(0x6102c, 0);
        write(0x6101c, (1919u << 16) | 1079u);
        write(0x71240, kEnable | (1u << 14) | 16u);
        write(kFunc, kEnable | (1u << 28) | (1u << 24) | (3u << 16)); // DVI-compatible TMDS
        write(kPipeB, kEnable);
        if (!wait_bits(kPipeB, kActive, kActive)) return abort_mirror();
        stage = Port;
        write(kPort, kEnable | (read(kPort) & (1u << 16)));
        if (!wait_bits(kPort, 128, 0)) return abort_mirror();
        stage = Plane;
        write(0x71188, 120);
        write(0x7118c, 0);
        write(0x71190, (1079u << 16) | 1919u);
        write(0x711a4, 0);
        write(kPlaneB, kLinearXrgb);
        write(kSurfaceB, 0);
        if (!frame_b() || !frame_b() || (read(0x711ac) & ~4095u) ||
            !(read(0xc4000) & (1u << 21))) return abort_mirror();
        stage = Running;
        return true;
    }

    static bool mode(FbDev* dev, uint32_t w, uint32_t h, uint32_t depth) {
        auto& d = *static_cast<Panel*>(dev);
        if (depth != 32 || !d.can_fit || !((w == 1920 && h == 1080) || (w == 1024 && h == 768)) ||
            !d.layout() || !d.matches(d.width, d.height)) return false;
        if (w == d.width) return true;
        if (d.stage != Idle || !d.next_frame()) return false;
        d.program(w, h);
        if (!d.next_frame() || !d.matches(w, h)) {
            d.program(d.width, d.height);
            (void)d.next_frame();
            return false;
        }
        d.geometry(w, h);
        return true;
    }

    static void modes(FbDev*, gpu::Vec<abi::DrmModeInfo>& out) {
        abi::DrmModeInfo m{};
        m.width = 1920; m.height = 1080; m.refresh_hz = 60;
        m.flags = abi::kDrmModeFlagPreferred;
        (void)out.push(m);
        m.width = 1024; m.height = 768; m.flags = 0;
        (void)out.push(m);
    }

    // Only adjust the duty of an already running PWM. Never switch on
    // a stopped panel or change the frequency, polarity or power sequence.
    uint32_t period() const {
        const uint32_t ctl = read(kPwmCtl);
        if (!(ctl & kEnable) || ctl == ~0u) return 0;
        const uint32_t ticks = read(kPwmPeriod), duty = read(kPwmDuty);
        return ticks != ~0u && duty && duty <= ticks ? ticks : 0;
    }

    static bool set(FbDev* dev, const char* key, size_t len, uint32_t percent) {
        if (len == 4 && !__builtin_memcmp(key, "hdmi", 4) && percent <= 1) {
            auto& panel = *static_cast<Panel*>(dev);
            return percent ? panel.mirror() : panel.stop_mirror();
        }
        if (len != 10 || __builtin_memcmp(key, "brightness", 10) || percent < 5 || percent > 100) return false;
        auto& d = *static_cast<Panel*>(dev);
        if (d.pipe() < 0) return false;
        const uint32_t ticks = d.period();
        if (!ticks) return false;
        const uint32_t duty = static_cast<uint32_t>((uint64_t{ticks} * percent + 99) / 100);
        d.regs[kPwmDuty / 4] = duty;
        return d.read(kPwmDuty) == duty;
    }

    static void status(FbDev* dev, gpu::Vec<char>& out) {
        auto& d = *static_cast<Panel*>(dev);
        const int pipe = d.pipe();
        if (pipe < 0) return;
        auto add = [&](const char* name, uint32_t value) {
            char buf[40];
            const size_t n = usr::append_uint(buf, usr::append_str(buf, 0, name), value);
            (void)out.append(buf, n);
        };
        (void)out.append(" pipe=", 6);
        (void)out.push(static_cast<char>('A' + pipe));
        add(" panel_w=", (d.read(0x6f000) & 0xffff) + 1);
        add(" panel_h=", (d.read(0x6f00c) & 0xffff) + 1);
        add(" hdmi=", d.stage == Running);
        add(" hdmi_stage=", d.stage);
        add(" hdmi_error=", d.failure);
        if (d.stage == Running) add(" hdmi_frames=", d.read(0x71040));
        add(" scaler=", d.read(kScale + pipe * 0x800) >> 31);
        // SDEISR reports the live PCH hotplug pins. A high pin alone
        // does not identify the connector type or an active video stream.
        const uint32_t pins = d.read(0xc4000);
        if (pins != ~0u) {
            (void)out.append(" hpd=", 5);
            for (unsigned n = 0; n < 3; ++n)
                if (pins & (1u << (21 + n))) (void)out.push(static_cast<char>('B' + n));
            if (!(pins & (7u << 21))) (void)out.push('-');
        }
        add(" scanline=", d.read(0x70000 + 0x1000 * pipe) & 0x1fff);
        add(" frames=", d.read(0x70040 + 0x1000 * pipe));
        const uint32_t ticks = d.period();
        if (ticks) add(" brightness=", static_cast<uint32_t>((uint64_t{d.read(kPwmDuty)} * 100 + ticks / 2) / ticks));
    }
};
Panel g_panel;
} // namespace

static FbDev* probe_panel(const abi::PciDevInfo& p, bool mirror) {
    const uintptr_t regs = abi::pci_bar_va(p, 0), aperture = abi::pci_bar_va(p, 2);
    const uint64_t bytes = uint64_t{p.fb_boot_pitch} * p.fb_boot_height;
    if (!regs || !aperture || p.bar[0].map_size < kPwmDuty + 4 || p.fb_boot_bar != 2 ||
        p.fb_boot_bpp != 32 || !p.fb_boot_width || !bytes || p.fb_boot_pitch < uint64_t{p.fb_boot_width} * 4 ||
        (p.fb_boot_off & 3) || p.fb_boot_off > p.bar[2].map_size || bytes > p.bar[2].map_size - p.fb_boot_off) return nullptr;
    Panel& d = g_panel;
    d.mm_size = p.bar[0].map_size;
    d.aperture_size = p.bar[2].map_size;
    d.offset = p.fb_boot_off;
    d.regs = reinterpret_cast<volatile uint32_t*>(regs);
    if (d.pipe() < 0) return nullptr;
    d.name = "intel-gen9-panel";
    d.hw_present = true;
    d.width = p.fb_boot_width;
    d.height = p.fb_boot_height;
    d.pitch = p.fb_boot_pitch;
    d.pixels = reinterpret_cast<volatile uint32_t*>(aperture + p.fb_boot_off);
    d.fb_bytes = static_cast<size_t>(bytes);
    d.vram_bus = p.bar[2].addr + p.fb_boot_off;
    d.can_fit = false;
    d.hw_get_modes = nullptr;
    d.hw_set_mode = nullptr;
    if (d.layout()) {
        if (d.matches(1920, 1080)) d.geometry(1920, 1080); // kexec may retain the previous plane
        if (d.width == 1024 && d.height == 768 && d.pitch == 4096 && d.matches(1024, 768)) {
            d.can_fit = true;
            d.hw_get_modes = Panel::modes;
            d.hw_set_mode = Panel::mode;
            // Do this before the terminal allocates its backing store.
            (void)Panel::mode(&d, 1920, 1080, 32);
        }
    }
    if (d.stage == Panel::Idle && d.width == 1920 && d.layout() && d.matches(1920, 1080) && d.retained()) {
        d.inherited = true;
        d.stage = Panel::Running;
    }
    if (mirror) (void)d.mirror();
    d.hw_status = Panel::status;
    d.hw_set = Panel::set;
    return &d;
}

FbDev* probe_intel_gen9_panel(abi::IoRing& ring, const abi::PciDevInfo& p) {
    usr::Vec<char> args;
    constexpr char option[] = "gen9_hdmi=1";
    if (usr::read_all(ring, "/proc/cmdline", args)) {
        for (size_t i = 0; i + sizeof(option) <= args.size(); ++i) {
            if ((!i || args[i - 1] <= ' ') && args[i + sizeof(option) - 1] <= ' ' &&
                !__builtin_memcmp(args.data() + i, option, sizeof(option) - 1))
                return probe_panel(p, true);
        }
    }
    return probe_panel(p, false);
}
} // namespace fb
