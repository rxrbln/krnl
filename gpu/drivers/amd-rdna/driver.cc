// AMD RDNA. Adopt the firmware's linear scanout and timings.
// SPDX-License-Identifier: GPL-2.0-only
#include "common/cmdline.h"
#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/amd-rdna/rdna_gfx11.h"
#include "drivers/amd-rdna/renoir_panel.h"
#include "drivers/amd-rdna/rdna_smu.h"
#include "drivers/amd-rdna/rdna_dcn.h"
#include "drivers/amd-rdna/rdna_fw.h"
#include "drivers/amd-rdna/renoir_sdma.h"
#include "drivers/amd-rdna/renoir_cp.h"
#include "drivers/amd-gcn/renoir_draw.h"
#include "drivers/amd-gcn/renoir_layout.h"
#include "drivers/common/wc_read.h"
#include "drivers/amd-rdna/rdna_vcn_packets.h"

namespace fb {
namespace rdna {
namespace {

// GFX11 and APU chips take their firmware names and register bases from IP discovery.
struct Chip {
    uint16_t id;
    Isa isa;
    const char* name;
    const char* firmware;
    bool apu = false;
};
constexpr Chip kChips[] = {
    {abi::kPciDevAmdRenoir, Isa::kGfx9Display, "amd-renoir", nullptr, true},
    {abi::kPciDevAmdNavi23, Isa::kGfx103, "amd-navi23", "dimgrey_cavefish", false},
    {abi::kPciDevAmdRaphael, Isa::kGfx103, "amd-raphael", nullptr, true},
    {abi::kPciDevAmdNavi33, Isa::kGfx11, "amd-navi33", nullptr, false},
    {abi::kPciDevAmdNavi48, Isa::kGfx12, "amd-navi48", nullptr, false},
    {abi::kPciDevAmdNavi44, Isa::kGfx12, "amd-navi44", nullptr, false},
};

// Fixed on all SOC15 parts (amdgpu_discovery.c): NBIO RCC_CONFIG_MEMSIZE in
// MiB and MP0 C2PMSG_33, whose bit 31 reports IFWI initialization done.
constexpr uint32_t kMemSize = 0xde3, kIfwiDone = 0x16061;

Device device;

// MMHUB 3.0.2 moved its MC block 0x80 dwords down (mmhub_3_0_x_offset.h).
uint32_t mmhub_mc(const Device& d) {
    const uint32_t base = d.ip.base(kHwMmhub, 0);
    return d.ip.version(kHwMmhub) == ip_version(3, 0, 2) ? base + 0x86c : base + 0x8ec;
}

// Navi 23 DCN 3.0.2 (dimgrey_cavefish_ip_offset.h, dcn_3_0_2_offset.h).
// HUBP and HUBPREQ use the same pipe stride. Only switch the primary
// surface address on a running, uncompressed, linear firmware plane.
constexpr uint32_t kFlip = 0x61b, kPrimary = 0x60a, kInUse = 0x625;
constexpr uint32_t kImmediate = 2, kPending = 1u << 8;

uint64_t plane_address(const Device& d, uint32_t reg) {
    return d.read(reg) | (uint64_t{d.read(reg + 1) & 0xffffu} << 32);
}

void arm_flip(Device& d, uint64_t address, bool immediate) {
    const uint32_t h = d.hubp;
    d.write(h + kFlip, (d.boot_flip & ~kImmediate) | (immediate ? kImmediate : 0));
    // Writing the low half latches both halves. EARLIEST_INUSE confirms
    // the change before the client can draw into the previous buffer.
    d.write(h + kPrimary + 1, static_cast<uint32_t>(address >> 32));
    d.write(h + kPrimary, static_cast<uint32_t>(address));
}

bool finish_plane(Device& d, uint64_t address) {
    const uint32_t h = d.hubp;
    return d.wait(h + kFlip, kPending, 0, 50000) &&
           d.wait(h + kInUse, ~0u, static_cast<uint32_t>(address), 50000) &&
           plane_address(d, h + kInUse) == address;
}

bool plane_flip(Device& d, uint64_t address, bool immediate) {
    arm_flip(d, address, immediate);
    return finish_plane(d, address);
}

bool scanout_valid(FbDev* self, uint32_t off) {
    Device& d = *reinterpret_cast<Device*>(self);
    if (!d.hubp || (off & 255u) || uint64_t{off} + self->fb_bytes > self->vram_bytes) return false;
    if (self->vram_low_end && off < self->vram_heap_start && uint64_t{off} + self->fb_bytes > self->vram_low_end)
        return false;
    if (off && (d.flip_timeouts || (!d.gfx.ready && d.isa != Isa::kGfx9Display))) return false;
    return true;
}

bool switch_plane(FbDev* self, uint32_t off, bool vsync, uint64_t token) {
    Device& d = *reinterpret_cast<Device*>(self);
    if (!scanout_valid(self, off)) return false;
    if (token) {
        // A token is the full published write pointer. Only its low word
        // reaches memory, and at most one ring lies beyond done_wptr.
        if (!d.gfx.ready || token > d.gfx.wptr) return false;
        if (token > d.gfx.done_wptr && !gfx_ring_wait(d, d.gfx, static_cast<uint32_t>(token))) return false;
    } else if (d.gfx.ready && !gfx_ring_wait_idle(d, d.gfx) && off) return false;
    d.flush();
    if (plane_flip(d, d.boot_scanout + off, !vsync)) return true;
    ++d.flip_timeouts;
    // Return to the boot framebuffer before falling back to copies. If
    // restore also fails, keep all potentially displayed allocations held.
    // A later frame might still be writing the boot buffer.
    if (token && !gfx_ring_wait_idle(d, d.gfx)) self->hw_lost = true;
    if (!plane_flip(d, d.boot_scanout, true)) self->hw_lost = true;
    return false;
}

bool set_scanout(FbDev* self, uint32_t off, bool vsync) {
    auto& d = *reinterpret_cast<Device*>(self);
    if (d.queued_plane) {
        const uint64_t plane = d.queued_plane;
        d.queued_plane = 0;
        if (!finish_plane(d, plane)) {
            ++d.flip_timeouts;
            self->hw_lost = true;
            return false;
        }
        if (plane == d.boot_scanout + off) return true;
    }
    return switch_plane(self, off, vsync, 0);
}

bool flip_fenced(FbDev* self, uint32_t off, uint64_t token) {
    return token && switch_plane(self, off, false, token);
}

void attach_scanout(Device& d) {
    auto& b = d.base;
    const uint64_t boot = reinterpret_cast<uintptr_t>(b.pixels) - d.vram;
    const uint32_t match = dcn_boot_plane(d);
    // Keep the stricter literal pitch check for switching primary surfaces.
    if (!match || (d.read(match + 0x607) & 0x3fffu) != b.pitch / 4) return;
    d.hubp = match;
    d.boot_flip = d.read(match + kFlip);
    d.boot_scanout = d.mc + boot;
    b.hw_set_scanout = set_scanout;
    b.hw_flip_fenced = flip_fenced;
}

// Renoir S3 loses GC and SDMA even when the VRAM aperture survives.
// Replay startup allocations inside the original private ranges only.
struct RenoirPm {
    RenoirPanel edp;
    bool released;
    uint32_t visible, sdma_end, sdma_floor, cp_end, cp_floor;
    uint64_t plane;
    bool saved, sdma, gfx, display;
    uint32_t clock, rate, phase, modulo, control, blank, hub, panel;
    static constexpr unsigned timing[] = {0x2a,0x2b,0x2c,0x2d,0x2e,0x2f,0x30,0x31,0x32,0x33,0x36,0x37,0x38};
    static constexpr unsigned surface[] = {0x5e5,0x5e7,0x5e9,0x5ea,0x607};
    uint32_t t[sizeof(timing)/sizeof(unsigned)], s[sizeof(surface)/sizeof(unsigned)];
    uint32_t wake_control, wake_clock, wake_panel;
} pm{};

uint32_t timing_base(const Device& d) { return 0x34c0 + 0x1b00 + 0x80 * d.dcn.pipe; }
constexpr uint32_t kPanel = 0x34c0 + 0x2883;

bool frames(Device& d) {
    const auto reg = timing_base(d) + 0x4c;
    const auto first = d.read(reg);
    for (unsigned i = 0; i < 50; ++i) {
        d.delay(1000);
        const auto next = d.read(reg);
        if (next == UINT32_MAX) return false;
        if (next != first) return true;
    }
    return false;
}

bool suspend_renoir(FbDev* b) {
    auto& d = *reinterpret_cast<Device*>(b);
    if (b->hw_wait_idle) b->hw_wait_idle(b);
    if (d.queued_plane && !finish_plane(d, d.queued_plane)) return false;
    d.queued_plane = 0;
    const auto otg = timing_base(d), pix = 0x140u + 4 * d.dcn.pipe;
    pm.plane = plane_address(d, d.hubp + kPrimary);
    pm.control = d.read(otg + 0x41);
    if (!(pm.control & 1) || pm.control == UINT32_MAX || pm.plane < d.mc ||
        pm.plane + b->fb_bytes > d.mc + pm.visible || !frames(d)) return false;
    pm.clock = d.read(otg + 0x86);
    pm.blank = d.read(otg + 0x42);
    pm.rate = d.read(pix);
    pm.phase = d.read(pix + 1);
    pm.modulo = d.read(pix + 2);
    pm.hub = d.read(d.hubp + 0x5f3);
    pm.panel = d.read(kPanel);
    unsigned i = 0;
    for (auto r : pm.timing) pm.t[i++] = d.read(otg + r);
    i = 0;
    for (auto r : pm.surface) pm.s[i++] = d.read(d.hubp + r);
    pm.edp.save(d);
    pm.sdma = b->hw_2d_accel;
    pm.gfx = b->hw_3d_accel;
    pm.saved = true;
    pm.display = false;
    renoir_cp_stop(d);
    d.gc_on = false;
    sdma_stop(d);
    pm.released = !pm.sdma || (!b->hw_lost && renoir_suspend_firmware(d));
    return !b->hw_lost && pm.released;
}

bool restore_display(Device& d) {
    const auto otg = timing_base(d), pix = 0x140u + 4 * d.dcn.pipe;
    pm.wake_control = d.read(otg + 0x41);
    pm.wake_clock = d.read(otg + 0x86);
    pm.wake_panel = d.read(kPanel);
    if (pm.wake_control == UINT32_MAX || pm.wake_clock == UINT32_MAX) return false;
    auto update = [&](uint32_t reg, uint32_t mask, uint32_t value) {
        const auto old = d.read(reg);
        if ((old ^ value) & mask) d.write(reg, (old & ~mask) | (value & mask));
    };
    // Only reprogram stopped timing on the firmware's original single pipe.
    if (!(pm.wake_control & 1)) {
        for (unsigned i = 0; i < 4; ++i)
            if (d.read(0x34c0 + 0x1b41 + 0x80 * i) & 1) return false;
        pm.edp.prepare(d);
        if (pm.rate & 16) {
            d.write(pix + 2, pm.modulo);
            d.write(pix + 1, pm.phase);
        }
        update(pix, 0x833, pm.rate);
        update(otg + 0x86, 3, pm.clock);
        if (!d.wait(otg + 0x86, 0x100, 0x100, 50000)) return false;
        unsigned i = 0;
        for (auto r : pm.timing) d.write(otg + r, pm.t[i++]);
        i = 0;
        for (auto r : pm.surface) d.write(d.hubp + r, pm.s[i++]);
        update(d.hubp + 0x5f3, 0xf3f5, pm.hub);
        arm_flip(d, pm.plane, false);
        update(otg + 0x41, 0x01007301, pm.control);
    }
    update(otg + 0x42, 0x100, pm.blank);
    if ((pm.panel & 17) == 17 && (pm.wake_panel & 1)) update(kPanel, 16, pm.panel);
    const bool running = frames(d);
    const bool panel = running && (!pm.edp.active || ((d.read(0x34c0+0x210c) & 0x10001) == 0x10001) || pm.edp.start(d));
    if (!running || !plane_flip(d, pm.plane, false) || !panel) return false;
    dcn_restore_cursor(d);
    return true;
}

bool resume_renoir(FbDev* b) {
    auto& d = *reinterpret_cast<Device*>(b);
    d.gc_on = false;
    if (!pm.saved || (uint64_t{d.read(0x1a82c)} << 24) != d.mc ||
        (uint64_t{d.read(0x1a817)} << 24) != d.physical) {
        pm.saved = false;
        pm.display = false;
        b->hw_2d_accel = b->hw_3d_accel = false;
        b->hw_lost = true;
        return false;
    }
    pm.saved = false;
    pm.display = restore_display(d);
    const auto floor = d.floor, end = d.bytes;
    b->hw_2d_accel = b->hw_3d_accel = false;
    if (pm.gfx) d.graphics_info = "sdma-resume";
    if (pm.sdma && pm.released) {
        d.floor = pm.sdma_floor;
        d.bytes = pm.sdma_end;
        sdma_start(d, pm.visible);
    }
    if (pm.gfx && b->hw_2d_accel) {
        d.floor = pm.cp_floor;
        d.bytes = pm.cp_end;
        const char* why = renoir_graphics_firmware(d);
        if (!why && !renoir_cp_start(d)) why = "cp-resume";
        d.graphics_info = why ? why : "cp-ready";
        b->hw_3d_accel = !why;
    }
    d.floor = floor;
    d.bytes = end;
    b->hw_lost = (pm.sdma && !b->hw_2d_accel) || (pm.gfx && !b->hw_3d_accel);
    return !b->hw_lost && pm.display;
}

// Renoir shares DCN with newer GPUs. Preserve the firmware panel
// timings. MMHUB 1.0 and DCN must agree on the VMID 0 map.
const char* start_renoir(Device& d, uint64_t visible, uint64_t end) {
    constexpr uint32_t mm = 0x1a000 + 0x82c;
    const uint32_t base = d.read(mm), top = d.read(mm + 1), mb = d.read(kMemSize);
    if (top < base || top > 0xffffff || !mb || mb > (top - base + 1u) * 16u)
        return "invalid Renoir aperture";
    d.mc = uint64_t{base} << 24;
    d.physical = uint64_t{d.read(mm - 0x15)} << 24;
    d.regs.hdp_flush = 0xd20 + 0xf7; // NBIO 7
    // Start with 32 MiB after scanout for the cursor, SDMA and clients. Keep
    // the top 32 MiB for firmware. Graphics adds a second client range below.
    const uint64_t usable = uint64_t{mb} << 20, reserve = 32u << 20;
    if (usable <= reserve) return "small Renoir aperture";
    if (visible > usable - reserve) visible = usable - reserve;
    if (end >= visible || end + reserve > UINT32_MAX) return "no Renoir scratch space";
    d.floor = static_cast<uint32_t>(end);
    d.bytes = static_cast<uint32_t>(visible > end + reserve ? end + reserve : visible);
    dcn_attach_cursor(d);
    if (!d.base.hw_cursor) return "unmatched DCN 2.1 plane";
    auto& b = d.base;
    d.hubp = d.dcn.cursor.hubp;
    d.boot_flip = d.read(d.hubp + kFlip);
    d.boot_scanout = d.mc + d.dcn.fb_off;
    pm.visible = static_cast<uint32_t>(visible > UINT32_MAX ? UINT32_MAX : visible);
    pm.edp.save(d);
    pm.sdma_end = d.bytes;
    sdma_start(d, pm.visible);
    pm.sdma_floor = d.bytes;
    b.hw_suspend = suspend_renoir;
    b.hw_resume = resume_renoir;
    b.hw_resume_check = [](FbDev* self) {
        return pm.display && !self->hw_lost && frames(*reinterpret_cast<Device*>(self));
    };
    b.vram_bytes = d.bytes - d.dcn.fb_off;
    if (b.hw_2d_accel && visible >= (128u << 20)) {
        const char* why = renoir_graphics_firmware(d);
        if (!why) {
            // Leave the boot surface, SDMA, its 8 MiB scratch and the
            // resident PSP allocations at their original offsets.
            d.floor = static_cast<uint32_t>((end + (40u << 20) + 4095) & ~4095ull);
            d.bytes = static_cast<uint32_t>(visible > (224u << 20) ? 224u << 20 : visible);
            pm.cp_end = d.bytes;
            if (d.floor >= d.bytes || !renoir_cp_start(d)) why = "cp-start";
            else {
                pm.cp_floor = d.bytes;
                why = renoir_draw_start(d);
                if (!why) {
                    b.pipe_native_only = b.hw_3d_accel = true;
                    // Keep firmware scanout linear. Only frames selected from the
                    // mailbox need a GPU resolve, into the inactive display buffer.
                    if (renoir_layout::display(b.width, b.height, b.pitch) && !(d.boot_scanout & 65535) &&
                        b.fb_bytes <= (64u << 20) && b.fb_bytes == uint64_t{b.pitch} * b.height)
                        d.resolve_base = d.alloc(2 * b.fb_bytes, 65536);
                }
                b.vram_low_end = b.vram_bytes;
                b.vram_heap_start = d.floor - d.dcn.fb_off;
                b.vram_bytes = d.bytes - d.dcn.fb_off;
            }
        }
        d.graphics_info = why ? why : "cp-ready";
    }
    b.hw_set_scanout = set_scanout;
    if (b.hw_3d_accel) {
        b.scanout_mailbox = true;
        b.tile_scanout = d.resolve_base != 0;
        b.color_queue = [](FbDev* self, const ColorSurf& s) {
            auto& dev = *reinterpret_cast<Device*>(self);
            if (dev.queued_plane || self->hw_lost || !s.shows || !renoir_resolve(dev, s)) return false;
            dev.queued_plane = dev.mc + dev.resolve_base + dev.resolve_next * self->fb_bytes;
            dev.resolve_next ^= 1;
            dev.plane_started = usr::clock_us(*dev.ring);
            arm_flip(dev, dev.queued_plane, false);
            ++dev.resolve_count;
            return true;
        };
        b.color_show = [](FbDev* self, const ColorSurf& s, bool) {
            auto& dev = *reinterpret_cast<Device*>(self);
            if (!dev.queued_plane && !self->color_queue(self, s)) return false;
            const uint64_t plane = dev.queued_plane;
            dev.queued_plane = 0;
            if (finish_plane(dev, plane)) return true;
            ++dev.flip_timeouts;
            self->hw_lost = true;
            return false;
        };
        b.hw_queue_scanout = [](FbDev* self, uint32_t off) {
            auto& dev = *reinterpret_cast<Device*>(self);
            if (dev.queued_plane || self->hw_lost || !scanout_valid(self, off)) return false;
            // gpu-srv owns the replaceable mailbox slot. Only arm one
            // vertical-blank flip at a time and retire it by live address.
            dev.plane_started = usr::clock_us(*dev.ring);
            dev.flush();
            dev.queued_plane = dev.boot_scanout + off;
            arm_flip(dev, dev.queued_plane, false);
            return true;
        };
        b.hw_scanout_pending = [](FbDev* self) {
            auto& dev = *reinterpret_cast<Device*>(self);
            if (!dev.queued_plane) return false;
            if (!(dev.read(dev.hubp + kFlip) & kPending) &&
                plane_address(dev, dev.hubp + kInUse) == dev.queued_plane) return false;
            // A stalled latch must reach the bounded wait in set_scanout.
            return usr::clock_us(*dev.ring) - dev.plane_started < 50000;
        };
    }
    b.hw_stop = [](FbDev* self) {
        auto& dev = *reinterpret_cast<Device*>(self);
        self->hw_cursor_move(self, 0, 0, false);
        if (self->hw_wait_idle) (void)self->hw_wait_idle(self);
        if (dev.queued_plane) {
            (void)finish_plane(dev, dev.queued_plane);
            dev.queued_plane = 0;
        }
        renoir_cp_stop(dev);
        sdma_stop(dev);
        // Restore the console surface and its original latch policy.
        if (plane_flip(dev, dev.boot_scanout, false))
            dev.write(dev.hubp + kFlip, dev.boot_flip);
    };
    return "DCN 2.1 scanout";
}

void status(FbDev* self, gpu::Vec<char>& out) {
    auto& d = *reinterpret_cast<Device*>(self);
    auto text = [&](const char* s) { while (*s) (void)out.push(*s++); };
    auto hex = [&](const char* key, uint32_t value) {
        text(key);
        for (int n = 28; n >= 0; n -= 4) (void)out.push("0123456789abcdef"[value >> n & 15u]);
    };
    if (d.isa == Isa::kGfx9Display) {
        const auto otg = timing_base(d);
        hex(" otg=", d.read(otg + 0x41));
        hex(" clk=", d.read(otg + 0x86));
        hex(" htotal=", d.read(otg + 0x2a));
        hex(" vtotal=", d.read(otg + 0x2f));
        hex(" pix=", d.read(0x140 + 4 * d.dcn.pipe));
        hex(" hub=", d.read(d.hubp + 0x5f3));
        hex(" mpcc=", d.read(0x34c0 + 0x1271 + 0x1b * d.dcn.pipe));
        hex(" panel=", d.read(kPanel));
        hex(" pstate=", d.read(kPanel + 1));
        hex(" dp0=", d.read(0x34c0 + 0x210c));
        hex(" dp1=", d.read(0x34c0 + 0x220c));
        hex(" dp2=", d.read(0x34c0 + 0x230c));
        hex(" dp3=", d.read(0x34c0 + 0x240c));
        hex(" wake_otg=", pm.wake_control);
        hex(" wake_clk=", pm.wake_clock);
        hex(" wake_panel=", pm.wake_panel);
        hex(" psp_ctl=", d.read(0x16080));
        hex(" released=", pm.released);
        hex(" panel_active=", pm.edp.active);
        hex(" vtg=",d.read(0x39e8));
        hex(" dispclk=",d.read(0x16e8a));
        hex(" dppclk=",d.read(0x16e8b));
        hex(" smu=",d.read(0x1629b));
        hex(" dset=",pm.edp.actual[0]);
        hex(" pset=",pm.edp.actual[1]);
        hex(" pattern=",d.read(0x552b));
        hex(" adjust=",pm.edp.feedback);
        hex(" inuse_hi=",d.read(0x3ae6));
        hex(" stage=", pm.edp.stage);
        hex(" vfct=",pm.edp.read_size);
        hex(" tx_entry=",pm.edp.tx.entry);
        hex(" tx_action=",pm.edp.tx.action);
        hex(" tx_pc=",pm.edp.tx.step);
        hex(" pad=",d.read(0x34c0+0x28d0));
        hex(" auxpad=",d.read(0x34c0+0x28ff));
        hex(" phy_clk=",d.read(0x5df1));
        hex(" phy_err=",d.read(0x5df7));
        hex(" phy0=",d.read(0x5e00));
        hex(" phy3=",d.read(0x5e03));
        hex(" phy6=",d.read(0x5e06));
        hex(" pll_lock=",d.read(0x5e0c));
        hex(" aux=", pm.edp.status);
        hex(" auxctl=",d.read(RenoirPanel::aux));
        hex(" caps=",pm.edp.caps);
        hex(" extra=",pm.edp.extra);
        hex(" reply=", pm.edp.reply);
        hex(" dp_cfg=", d.read(0x34c0+0x210b));
        hex(" dp_m=", d.read(0x34c0+0x2112));
        hex(" dp_n=", d.read(0x34c0+0x2111));
        hex(" rate=", pm.edp.rate);
        hex(" link_cfg=", (uint32_t{pm.edp.config[0]} << 8) | pm.edp.config[1]);
        hex(" known=", pm.edp.known);
        hex(" sink=", pm.edp.sink);
        hex(" sym=", d.read(0x160));
        hex(" dig=", d.read(0x34c0+0x20b0));
        hex(" lanes=", d.read(0x34c0+0x20e1));
        hex(" link=", d.read(0x34c0+0x2108));
        hex(" pwm=", d.read(0x34c0+0x2888));
        text(" gfx9="); text(d.graphics_info);
        hex(" psp_seq=", d.vcn.psp_seq);
        hex(" gfxoff=", d.read(0x168c8));
        if (d.gc_on) {
            // SMU12 firmware queries in MHz. Never program a clock floor.
            auto clock = [&](const char* name, uint32_t message) {
                if (d.read(0x1629a) != 1) return;
                d.write(0x1629a, 0);
                d.write(0x16292, 0);
                d.write(0x16282, message);
                if (!d.wait(0x1629a, ~0u, 1, 10000)) return;
                uint32_t value = d.read(0x16292);
                char digits[10];
                unsigned n = 0;
                do {
                    digits[n++] = '0' + value % 10;
                    value /= 10;
                } while (value);
                text(name);
                while (n) (void)out.push(digits[--n]);
            };
            clock(" gfxclk_mhz=", 0x2a);
            clock(" gfxmin_mhz=", 0x2c);
            clock(" gfxmax_mhz=", 0x2d);
            clock(" fclk_mhz=", 0x2b);
        }
        if (d.gc_on) { hex(" cp_me=", d.read(0x21b6)); hex(" cp_stat=", d.read(0x21a0)); hex(" rlc=", d.read(0xec00)); }
        if (d.gc_on) {
            renoir_cp_status(d, out);
            hex(" draws=", d.hw_draws); hex(" sampled=", d.sampled); hex(" indexed=", d.indexed);
            hex(" batches=", d.renoir_batches);
            hex(" gbaddr=", d.read(kGbAddrConfig)); hex(" gbread=", d.read(kGbAddrConfigRead));
            hex(" htile=", d.htile_draws); hex(" hclear=", d.htile_clears);
            hex(" hexpand=", d.htile_expands); hex(" dcc=", d.dcc_draws);
            hex(" resolves=", d.resolve_count);
            hex(" blits=", d.hw_blits); hex(" clears=", d.hw_clears); hex(" target=", d.direct);
            hex(" grbm=", d.read(0x2004)); hex(" fault=", d.read(0x284b));
        }
        sdma_status(d, out);
        hex(" mem_mb=", d.read(kMemSize));
        hex(" mc=", d.read(0x1a82c));
        hex(" top=", d.read(0x1a82d));
        hex(" offset=", d.read(0x1a817));
        hex(" timeouts=", d.flip_timeouts);
        dcn_status(d, out);
        return;
    }
    auto psp = [&](uint32_t n) { return d.read(d.regs.psp + n); };
    text(" gfx=");
    text(d.graphics_info);
    if (d.isa == Isa::kGfx103) text(d.native_msaa ? " msaa=1" : " msaa=0");
    if (d.gart.supported) {
        text(d.base.hw_sys_map && !self->hw_lost ? " shm=1" : " shm=0");
        hex(" shm_maps=", d.gart.mapped);
    }
    hex(" mem_mib=", d.read(d.regs.memsize));
    hex(" psp_boot=", psp(35));
    hex(" psp_cmd=", psp(64));
    hex(" psp_status=", d.psp_status);
    hex(" psp_wptr=", psp(67));
    hex(" psp_alive=", psp(81));
    if (is_gfx11_plus(d.isa) || d.apu) {
        // IP versions and segment 0 bases as hw_id:version@base.
        text(" ip=");
        for (size_t i = 0; i < d.ip.ips.size(); ++i) {
            const auto& b = d.ip.ips[i];
            if (i) text(",");
            hex("", (uint32_t{b.hw_id} << 16) | (b.instance << 8) | b.harvest);
            hex(":", b.version());
            hex("@", b.bases ? d.ip.base_list[b.first_base] : 0);
        }
        hex(" gc_se=", d.ip.gc.se);
        hex(" gc_sa=", d.ip.gc.sa_per_se);
        hex(" gc_wgp=", d.ip.gc.wgp_per_sa);
        hex(" gc_rb=", d.ip.gc.rb_per_se);
        if (d.apu) dcn_status(d, out);
    }
    if (is_gfx11_plus(d.isa)) {
        hex(" psp_ifwi=", psp(33));
        hex(" psp_sos_ver=", psp(58));
        hex(" smu_flags=", d.smu.flags);
        const uint32_t mp1 = d.ip.base(kHwMp1, 0);
        hex(" mp1_msg=", d.read(mp1 + 0x282));
        hex(" mp1_param=", d.read(mp1 + 0x292));
        hex(" mp1_resp=", d.read(mp1 + 0x29a));
        hex(" smn_memsize=", pcie_read(d, d.regs.memsize));
        hex(" smn_mp1_flags=", pcie_read(d, (0x03b00000u | 0x3010024u) / 4u));
        hex(" smu_ver=", d.smu.version);
        hex(" smu_scpm=", d.smu.scpm);
        hex(" smu_resp=", d.smu.response);
        hex(" smu_feat_hi=", static_cast<uint32_t>(d.smu.features >> 32));
        hex(" smu_feat_lo=", static_cast<uint32_t>(d.smu.features));
        const uint32_t mm = mmhub_mc(d);
        hex(" mm_fb_base=", d.read(mm));
        hex(" mm_fb_top=", d.read(mm + 1));
        hex(" mm_sys_low=", d.read(mm + 5));
        hex(" mm_sys_high=", d.read(mm + 6));
        hex(" mm_fb_offset=", d.read(mm - 0x15));
        // DCN 3.2 segment 2: VM FB location, active pipe OTG/HUBP/DSCL/DIG state.
        dcn_status(d, out);
        // GC registers are only valid once the RLC has booted the IMU and GFX.
        if (!d.gc_on) return;
    }
    if (d.isa == Isa::kGfx103 && !d.apu) {
        SmuMetrics m{};
        if (smu_metrics_navi23(d, m)) {
            hex(" gfx_mhz=", m.gfx_mhz);
            hex(" mem_mhz=", m.mem_mhz);
            hex(" avg_mem_mhz=", m.avg_mem_mhz);
            hex(" avg_fabric_mhz=", m.avg_fabric_mhz);
            hex(" soc_mhz=", m.soc_mhz);
            hex(" fabric_floor=", d.smu.fabric_floor);
            hex(" soc_floor=", d.smu.soc_floor);
            hex(" gfx_busy=", m.busy_pct);
            hex(" socket_w=", m.socket_w);
            hex(" edge_c=", m.edge_c);
            hex(" hotspot_c=", m.hotspot_c);
        } else if (d.smu.metrics && d.smu.response == 1) {
            hex(" raw_gfx=", m.gfx_mhz);
            hex(" raw_mem=", m.mem_mhz);
            hex(" raw_busy=", m.busy_pct);
            hex(" raw_w=", m.socket_w);
        }
        if (d.smu.boot_valid) {
            hex(" boot_gfx_mhz=", d.smu.boot.gfx_mhz);
            hex(" boot_mem_mhz=", d.smu.boot.mem_mhz);
            hex(" board_w=", d.smu.board_w);
            hex(" board_lo=", static_cast<uint32_t>(d.smu.board_features));
            hex(" board_hi=", static_cast<uint32_t>(d.smu.board_features >> 32));
            hex(" dpm_step=", d.smu.dpm_step);
            hex(" mem_target=", d.smu.memory_target);
            hex(" ppt_id=", d.smu.boot.ppt_id);
            hex(" atom_pp=", d.smu.boot.powerplay);
            hex(" atom_dpm=", d.smu.boot.smc_dpm);
        } else {
            hex(" smuio_base=", d.ip.base(kHwSmuio, 0));
            hex(" smuio_ver=", d.ip.version(kHwSmuio));
            hex(" rom_sig=", d.smu.rom_signature);
        }
        hex(" smu_ver=", d.smu.version);
        hex(" mp1_base=", d.ip.base(kHwMp1, 0));
        if (d.vcn.requested) {
            hex(" vcn_stage=", d.vcn.stage);
            hex(" vcn_base=", d.vcn.base);
            hex(" vcn_ver=", d.ip.version(kHwVcn));
            hex(" vcn_lost=", d.vcn.lost);
            hex(" vcn_enc_stage=", d.vcn.enc.stage);
            hex(" vcn_enc_kib=", d.vcn.enc.bytes >> 10);
            hex(" jpeg_stage=", d.vcn.jpeg.stage);
            uint32_t visible = 0, high = 0;
            for (const auto& s : d.vcn.streams) {
                visible += s.bytes;
                if (s.high) high += s.mem.dpb_bytes;
            }
            hex(" vcn_session_kib=", visible >> 10);
            hex(" vcn_high_kib=", high >> 10);
        }
        hex(" mp1_ver=", d.ip.version(kHwMp1));
        hex(" smu_if=", d.smu.driver_if);
        hex(" smu_scpm=", d.smu.scpm);
        hex(" smu_resp=", d.smu.response);
        hex(" smu_feat_lo=", static_cast<uint32_t>(d.smu.features));
        hex(" smu_feat_hi=", static_cast<uint32_t>(d.smu.features >> 32));
        hex(" dcn_plane=", d.hubp);
        hex(" flip_timeouts=", d.flip_timeouts);
        if (d.hubp) {
            hex(" dcn_addr=", d.read(d.hubp + kPrimary));
            hex(" dcn_inuse=", d.read(d.hubp + kInUse));
            hex(" dcn_flip=", d.read(d.hubp + kFlip));
        }
    }
    hex(" pixel=", d.probe_pixel);
    hex(" depth=", d.probe_z);
    hex(" gfx_rptr=", d.gfx.rptr);
    hex(" gfx_wptr=", static_cast<uint32_t>(d.gfx.wptr));
    hex(" gfx_stat=", d.gfx.status);
    hex(" gfx_off=", d.gfx.offset);
    hex(" addr_cfg=", d.read(d.regs.gb_addr_config));
    hex(" rasters=", d.draws);
    hex(" sampled=", d.sampled);
    hex(" direct=", d.direct);
    hex(" native_vs=", d.native_vs);
    hex(" indexed=", d.indexed);
    hex(" direct_vb=", d.direct_vb);
    hex(" direct_ib=", d.direct_ib);
    hex(" clears=", d.clears);
    hex(" z_loads=", d.z_loads);
    hex(" z_queued=", d.z_queued);
    hex(" z_stores=", d.z_stores);
    hex(" z_idle=", d.z_idle);
    hex(" z_host=", d.z_host);
    hex(" negative_base=", d.negative_base_draws);
    hex(" rewritten_indices=", d.rewritten_indices);
    hex(" draws=", d.hw_draws);
    hex(" tess_draws=", d.hw_tess_draws);
    hex(" gs_draws=", d.hw_gs_draws);
    if (d.isa == Isa::kGfx103) {
        hex(" shader_draws=", d.shader_draws);
        hex(" vs_dw=", d.vs_dw);
        hex(" ps_dw=", d.ps_dw);
        hex(" vs_regs=", d.vs_regs);
        hex(" ps_regs=", d.ps_regs);
    }
    hex(" batches=", d.gfx.draw_batches);
    hex(" batched=", d.gfx.batched_draws);
    hex(" uploads=", d.gfx.uploads);
    hex(" upload_waits=", d.gfx.upload_waits);
    hex(" queued_writes=", d.gfx.queued_writes);
    hex(" write_batches=", d.gfx.write_batches);
    if (d.isa == Isa::kGfx103) hex(" joined_writes=", d.gfx.joined_writes);
    hex(" ring_drains=", d.gfx.ring_drains);
    hex(" space_waits=", d.gfx.space_waits);
    hex(" space_wait_us=", static_cast<uint32_t>(d.gfx.space_wait_us));
    hex(" draw_clears=", d.hw_clears);
    hex(" draw_noop=", d.hw_noop);
    hex(" code_gen=", d.code_gen);
    if (!d.gfx.ready) {
        hex(" active0=", d.read(d.regs.cp(0x1f40)));
        hex(" active1=", d.read(d.regs.cp(0x1f41)));
        hex(" csib=", d.read(d.regs.csib + 2));
    }
    hex(" fb_base=", d.read(d.regs.fb_base));
    hex(" fb_top=", d.read(d.regs.fb_top));
    hex(" fb_offset=", d.read(d.regs.fb_offset));
    hex(" sys_low=", d.read(d.regs.sys_low));
    hex(" sys_high=", d.read(d.regs.sys_high));
    hex(" ctx0=", d.read(d.regs.context0));
    hex(" cp_stat=", d.read(d.regs.cp_stat));
    hex(" mec=", d.read(d.regs.mec_cntl));
    hex(" me=", d.read(d.regs.me_cntl));
    hex(" rlc_boot=", d.read(d.regs.rlc_boot));
    if ((is_gfx11_plus(d.isa) || d.apu) && !d.gfx.ready) {
        // CP state of a graphics ring that failed to start (gc_10_3_0 / gc_11_0_0_offset.h)
        static constexpr struct { const char* name; uint32_t reg; } cp[] = {
            {" grbm_status=", 0xda4}, {" grbm_status2=", 0xda2}, {" grbm_se0=", 0xda6},
            {" vm_fault=", 0x15d3}, {" vm_fault_lo=", 0x15d4}, {" vm_fault_hi=", 0x15d5},
            {" cp_stalled1=", 0xf3d},
            {" cp_stalled2=", 0xf3e}, {" cp_stalled3=", 0xf3c}, {" cp_busy=", 0xf3f},
            {" me_hdr=", 0xf41}, {" pfp_hdr=", 0xf42}, {" pfp_ip=", 0xf45}, {" me_ip=", 0xf46},
            {" rb_rptr=", 0xf60}, {" rb_cntl=", 0x1de1}, {" rb_bell=", 0x1e8d}, {" cp_int0=", 0x1e0a},
            {" rb_wptr=", 0x1df4}, {" hqd_active=", 0x1e80}, {" hqd_base=", 0x1e86}, {" hqd_rptr=", 0x1e88},
            {" hqd_cntl=", 0x1e8f}, {" hqd_wptr=", 0x1e91}, {" hqd_mapped=", 0x1e94}, {" hqd_hq0=", 0x1e98},
            {" mqd_cntl=", 0x1e9a}, {" mqd_base=", 0x1e7e}, {" rb_base=", 0x1de0}, {" rb_active=", 0x1f40},
        };
        for (const auto& c : cp) hex(c.name, d.read(d.regs.cp(c.reg)));
    }
    hex(" q_wptr=", static_cast<uint32_t>(d.queue.wptr));
    if (!d.queue.ready && (d.queue.offset || d.queue.active)) {
        hex(" q_base=", d.queue.base);
        hex(" q_rptr=", d.queue.rptr);
        hex(" q_hw_wptr=", d.queue.hw_wptr);
        hex(" q_active=", d.queue.active);
        hex(" q_error=", d.queue.error);
        hex(" q_eop_rd=", d.queue.eop_rptr);
        hex(" q_eop_wr=", d.queue.eop_wptr);
        hex(" q_bell=", d.queue.bell);
    }
}

// The IP discovery table selects the register segments. Only the IP
// sets verified on hardware are accepted.
const char* discover(Device& d) {
    if (!d.apu && !d.wait(kIfwiDone, 0x80000000, 0x80000000, 2000000)) return "IFWI not ready";
    const uint32_t mb = d.read(kMemSize);
    if (!mb || mb == UINT32_MAX || (uint64_t{mb} << 20) < kDiscoveryOffset) return "invalid VRAM size";
    gpu::Vec<uint8_t> bin;
    if (!bin.resize(kDiscoveryBytes)) return "discovery memory";
    d.vram_read((uint64_t{mb} << 20) - kDiscoveryOffset, bin.data(), kDiscoveryBytes);
    if (!d.ip.parse(bin.data(), kDiscoveryBytes)) return "invalid IP discovery table";
    const uint32_t gc0 = d.ip.base(kHwGc, 0), gc1 = d.ip.base(kHwGc, 1), mp0 = d.ip.base(kHwMp0, 0);
    const uint32_t nbio2 = d.ip.base(kHwNbif, 2);
    if (is_gfx11_plus(d.isa)) {
        const uint32_t nbio1 = d.ip.base(kHwNbif, 1), nbio3 = d.ip.base(kHwNbif, 3);
        const uint32_t gc_ver = d.ip.version(kHwGc);
        if (d.isa == Isa::kGfx12) {
            if (gc_ver != ip_version(12, 0, 0) && gc_ver != ip_version(12, 0, 1)) return "unsupported GC version";
            if (!gc0 || !gc1 || !mp0 || !nbio1 || !nbio2 || !nbio3) return "missing register bases";
            d.regs = gc12_regs(gc0, gc1, nbio1, nbio2, nbio3, mp0);
        } else {
            if (gc_ver != ip_version(11, 0, 2)) return "unsupported GC version";
            if (!gc0 || !gc1 || !mp0 || !nbio1 || !nbio2 || !nbio3) return "missing register bases";
            d.regs = gc11_regs(gc0, gc1, nbio1, nbio2, nbio3, mp0);
        }
    } else {
        const uint32_t gc_ver = d.ip.version(kHwGc);
        if ((gc_ver >> 8) != 0x0a03u) return "unsupported GC version";
        if (!gc0 || !gc1 || !mp0 || !nbio2) return "missing register bases";
        const uint32_t hdp0 = d.ip.base(kHwHdp, 0);
        d.regs = gc103_regs(gc0, gc1, nbio2, hdp0, mp0);
        d.pc_lines = (d.ip.gc.se == 1u) ? 256u : 1024u;
    }
    if (d.regs.memsize != kMemSize) return "unexpected NBIO base";
    return nullptr;
}

const char* start(Device& d, const Chip& chip, uint64_t visible, uint64_t front_end) {
    if (sizeof(uintptr_t) < 8 || !d.doorbell || d.doorbell_bytes < 4096) return "no compute doorbell";
    const bool gfx11 = is_gfx11_plus(d.isa);
    if (gfx11 || d.apu) {
        if (const char* why = discover(d)) return why;
    }

    // VMID 0 uses the firmware's existing MC aperture, not the PCI address.
    // Respect both the physical memory limit (excludes firmware reservations)
    // and the CPU-visible part of BAR0, including with resizable BAR enabled.
    // GC 11 is unpowered until the RLC autoload, the MMHUB has the same map.
    const uint32_t mm = gfx11 ? mmhub_mc(d) : 0;
    const uint32_t base = d.read(gfx11 ? mm : d.regs.fb_base), top = d.read(gfx11 ? mm + 1 : d.regs.fb_top);
    const uint32_t mb = d.read(kMemSize);
    if (top < base || top > 0xffffff || !mb || mb > (top - base + 1u) * 16u) return "invalid VRAM range";
    const uint64_t usable = uint64_t{mb} << 20;
    if (visible > usable) visible = usable;
    if (visible > UINT32_MAX) visible = UINT32_MAX;
    if (front_end >= visible || visible - front_end < (64u << 20)) return "limited VRAM aperture";
    d.floor = static_cast<uint32_t>(front_end);
    d.bytes = static_cast<uint32_t>(visible);
    d.mc = uint64_t{base} << 24;
    d.physical = uint64_t{d.read(gfx11 ? mm - 0x15 : d.regs.fb_offset)} << 24;
    const uint32_t low = d.read(gfx11 ? mm + 5 : d.regs.sys_low), high = d.read(gfx11 ? mm + 6 : d.regs.sys_high);
    if (low > d.mc >> 18 || high < (d.mc + visible - 1) >> 18 || (!gfx11 && (d.read(d.regs.context0) & 1u)))
        return "no VMID0 aperture";

    // Navi 23 can address memory outside BAR0 directly through VMID0.
    // Keep the top 32 MiB (including the IP discovery table) out of the
    // heap. Private CPU allocations and PSP pages stay below visible.
    constexpr uint64_t tail = 32u << 20;
    if (chip.id == abi::kPciDevAmdNavi23 && usable > visible + tail &&
        high >= (d.mc + usable - tail - 1) >> 18) {
        const uint64_t origin = reinterpret_cast<uintptr_t>(d.base.pixels) - d.vram;
        d.high_start = visible - origin;
        d.high_end = usable - tail - origin;
    }

    // Keep the PSP, its command pages and trusted memory separate from
    // the queue across gpu-srv restarts, regardless of the TOC's size.
    const uint32_t firmware_floor = d.bytes - (32u << 20);
#if defined(__x86_64__)
    d.vcn.requested = chip.id == abi::kPciDevAmdNavi23 && visible - front_end >= (64u << 20) + vcn::allocation_bytes &&
                      usr::cmdline_has(*d.ring, "rdna.vcn=1");
#endif
    bool fresh = false;
    if (gfx11) {
        // The GC is powered by the SMU GFX IMU feature and accessible after
        // the RLC autoload. A live sOS means an earlier server instance
        // loaded the firmware, possibly without completing the bring-up.
        const char* why = nullptr;
        const uint32_t alive = d.read(d.regs.psp + 81);
        const bool resident = alive && alive != UINT32_MAX;
        d.floor = firmware_floor;
        if (resident && !firmware_resident(d)) return "unknown resident firmware";
        if (!resident && !load_firmware(d, chip.firmware, d.cp_starts, why)) return why;
        if ((why = smu_start(d, usable, d.smu))) return why;
        d.gc_on = true;
        // The autoload may complete during the SMU start. RS64 start addresses
        // are configured once per firmware load, by the instance completing it.
        fresh = !resident || !(d.read(d.regs.rlc_boot) & 0x80000000);
        if (fresh && resident && !read_firmware(d, chip.firmware, d.cp_starts, why)) return why;
        if (!d.wait(d.regs.rlc_boot, 0x80000000, 0x80000000, 2000000) || !d.wait(d.regs.cp_stat, ~0u, 0, 2000000))
            return "RLC autoload timeout";
        if ((d.read(d.regs.mec_cntl) & d.regs.mec_halted) != d.regs.mec_halted || d.read(d.regs.cp_stat))
            return "command processor busy";
    } else {
        // Never take over another driver's firmware or live command queues.
        if ((d.read(d.regs.mec_cntl) & d.regs.mec_halted) != d.regs.mec_halted ||
            (d.read(d.regs.me_cntl) & d.regs.me_halt) != d.regs.me_halt || d.read(d.regs.cp_stat))
            return "command processor busy";
        if (d.read(d.regs.rlc_boot) & 0x80000000) {
            if (!firmware_resident(d)) return "unknown resident firmware";
        } else {
            const char* why = nullptr;
            d.floor = firmware_floor;
            if (!load_firmware(d, chip.firmware, d.cp_starts, why)) return why;
            if (!d.wait(d.regs.rlc_boot, 0x80000000, 0x80000000, 2000000) || !d.wait(d.regs.cp_stat, ~0u, 0, 2000000))
                return "RLC autoload timeout";
        }
    }
    d.floor = static_cast<uint32_t>(front_end);
    d.bytes = firmware_floor;
    // Reserve the same region on server restart, even if VCN cannot be reattached.
    if (d.vcn.requested) {
        d.vcn.allocation = d.alloc(vcn::allocation_bytes, 65536);
        if (!d.vcn.allocation) return "VCN allocation";
        // On server restart a previous instance may still own DMA ranges
        // in either heap. Do not expose them without a fresh firmware boot.
        if (!d.vcn.firmware && *reinterpret_cast<volatile uint32_t*>(
                d.vram + d.vcn.allocation + vcn::live) == vcn::live_magic)
            return "VCN sessions still live";
    }
    if (gfx11) {
        if (const char* why = gfx11_init(d, fresh)) return why;
        dcn_init(d, static_cast<uint32_t>(reinterpret_cast<uintptr_t>(d.base.pixels) - d.vram));
    } else if (d.apu) {
        dcn_init(d, static_cast<uint32_t>(reinterpret_cast<uintptr_t>(d.base.pixels) - d.vram));
    }
    if (const char* why = attach_compute(d)) return why;
    attach_raster(d);
    if (!gfx11 && !d.apu) {
        // The MP1 mailbox offsets are relative to the discovered segment,
        // not to the first message register in the static register map.
        gpu::Vec<uint8_t> bin;
        if (bin.resize(kDiscoveryBytes)) {
            d.vram_read(usable - kDiscoveryOffset, bin.data(), kDiscoveryBytes);
            if (d.ip.parse(bin.data(), kDiscoveryBytes)) {
                if (d.smu.memory && !dcn_boot_plane(d)) {
                    // Allow a pending firmware flip to retire, as for cursor attach.
                    d.delay(20000);
                    if (!dcn_boot_plane(d)) d.smu.memory = false;
                }
                smu_init_navi23(d);
            }
        }
    }
    if (d.vcn.requested) vcn_start(d);
    dcn_attach_cursor(d);
    // Expose only the gap between the front buffer and the lowest private
    // allocation. All BO offsets used by the server are relative to pixels.
    if (d.base.pipe_raster || d.base.pipe_draw || d.dcn.active) expose_vram(d);
    return nullptr;
}

FbDev* probe(Device& d, abi::IoRing& ring, const abi::PciDevInfo& p, const Chip& chip) {
    const uint64_t off = p.fb_boot_off, visible = p.bar[0].map_size;
    const uint64_t size = uint64_t{p.fb_boot_height} * p.fb_boot_pitch;
    if (!abi::pci_bar_va(p, 0) || !abi::pci_bar_va(p, 5) || p.bar[5].map_size < 0x80000 ||
        p.fb_boot_bar != 0 || off >= visible || (off & 3u) || p.fb_boot_bpp != 32 || !p.fb_boot_width ||
        !size || size > visible - off || p.fb_boot_pitch < uint64_t{p.fb_boot_width} * 4u || (p.fb_boot_pitch & 3u))
        return nullptr;
    d.ring = &ring;
    d.isa = chip.isa;
#if defined(__x86_64__)
    if (chip.id == abi::kPciDevAmdNavi23)
        smu_clock_policy(d.smu, p.rev, usr::cmdline_has(ring, "rdna.memory=1"),
                         usr::cmdline_has(ring, "rdna.memory=0"), usr::cmdline_has(ring, "rdna.fabric=1"),
                         usr::cmdline_has(ring, "rdna.fabric=0"));
    d.gart.supported = chip.id == abi::kPciDevAmdNavi23;
    d.gart.bdf = abi::pci_encode_bdf(p.bus, p.slot, p.func);
#endif
    d.apu = chip.apu;
    d.vram = abi::pci_bar_va(p, 0);
    d.mmio = abi::pci_bar_va(p, 5);
    d.doorbell = abi::pci_bar_va(p, 2);
    d.doorbell_bytes = static_cast<uint32_t>(p.bar[2].map_size);
    d.gc_on = !is_gfx11_plus(chip.isa) && chip.isa != Isa::kGfx9Display;
    auto& b = d.base;
    b.name = chip.name;
    b.hw_present = true;
    b.width = p.fb_boot_width;
    b.height = p.fb_boot_height;
    b.pitch = p.fb_boot_pitch;
    b.bpp = p.fb_boot_bpp;
    b.pixels = reinterpret_cast<volatile uint32_t*>(d.vram + off);
    b.fb_bytes = b.vram_bytes = static_cast<size_t>(size);
    b.hw_status = status;
    attach_wc_read(b, p.bar[0]);
    if (chip.isa == Isa::kGfx9Display) {
        b.hw_info = start_renoir(d, visible, off + size);
        return &b;
    }
    const char* why = start(d, chip, visible, off + size);
    b.hw_info = why ? why : "wave32 compute";
    return &b;
}

} // namespace

void expose_vram(Device& d) {
    const uint32_t fb_off = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(d.base.pixels) - d.vram);
    const uint32_t reserve = (is_gfx11_plus(d.isa) && !d.base.pipe_draw) ? (32u << 20) : 0u;
    d.base.vram_bytes = d.bytes > fb_off + reserve ? d.bytes - fb_off - reserve : d.base.fb_bytes;
    d.base.tex_pitch_align = 256;
    if (d.isa == Isa::kGfx103 && !d.apu && d.base.pipe_draw && !d.hubp) {
        attach_scanout(d);
        // A pending firmware update or an old in-use address can make a
        // single snapshot inconclusive. Revalidate the whole plane once.
        if (!d.hubp) {
            d.delay(20000);
            attach_scanout(d);
        }
    }
}
} // namespace rdna

FbDev* probe_amd_rdna_pci(abi::IoRing& ring, const abi::PciDevInfo& p) {
    for (const auto& chip : rdna::kChips)
        if (p.vendor == abi::kPciVendAti && p.device == chip.id && p.cls == abi::kPciClassDisplay)
            return rdna::probe(rdna::device, ring, p, chip);
    return nullptr;
}

} // namespace fb
