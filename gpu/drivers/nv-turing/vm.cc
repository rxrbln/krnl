// NVIDIA Turing / Ampere / Ada memory setup: VRAM sizing, LTC tag RAM, BAR1 identity window and GPU VM
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "tur.h"
#include "drivers/nv-common/vm_gf100.h"

namespace fb::tur {
namespace {

using namespace nv::gf100;

constexpr uint64_t kRsvdTail = 2ull << 20;

// nouveau tu102_ltc_init / ga102_ltc_init
bool init_ltc(Device& d, uint32_t ltc_nr) {
    const Mmio& m = d.mmio;
    // Turing+ with GSP-RM active manages LTC tag RAM inside firmware; only program directly in legacy mode.
    if (d.gsp.mode == GspMode::kGspActive) return true;
    const uint32_t tag_base = ltc_tag_ram(d, ltc_nr);
    if (!tag_base) return d.fail("ltc: no vram for tags");
    m.mask(0x100c80, 1, 0);
    m.wr(0x17e27c, ltc_nr);
    m.wr(0x17e278, tag_base);
    m.mask(0x17e264, 2, 2);
    return true;
}

} // namespace

void vm_flush(Device& d) {
    d.bar_flush();
    (void)invalidate(d.mmio, d.vm_pd, 0x1);
    (void)invalidate(d.mmio, d.bar_pd, 0x5);
}

bool vm_init(Device& d) {
    const Mmio& m = d.mmio;
    const Vram v = probe_vram(m, true);
    d.vram_size = v.lower;
    if (d.vram_size < (64ull << 20)) return d.fail("vm: vram size probe failed");
    d.bar1_size &= ~(kBigPage - 1);
    if (d.bar1_size < 2 * kCpuPoolSize || d.bar1_size + (64ull << 20) > d.vram_size)
        return d.fail("vm: bar1 window size");
    if (!bar1_is_linear(d)) return d.fail("vm: bar1 not linear after post");

    const uint64_t lower_end = v.upper_size ? v.lower : v.lower - kRsvdTail;
    if (!d.cpu_heap.init(d.bar1_size - kCpuPoolSize, kCpuPoolSize) ||
        !d.gpu_heap.init(d.bar1_size, lower_end - d.bar1_size))
        return d.fail("vm: heap");
    if (v.upper_size > kRsvdTail) d.gpu_heap.release(v.upper_base, v.upper_size - kRsvdTail);
    if (!init_ltc(d, v.ltc_nr)) return false;

    d.bar_inst = d.alloc(d.gpu_heap, 0x1000);
    d.bar_pd = d.alloc(d.gpu_heap, kPdSize);
    d.vm_pd = d.alloc(d.gpu_heap, kPdSize);
    if (!d.bar_inst || !d.bar_pd || !d.vm_pd) return d.fail("vm: no vram for page tables");
    d.vfill(d.bar_inst);
    d.vfill(d.bar_pd);
    d.vfill(d.vm_pd);

    if (!map_big(d, d.bar_pd, 0, 0, d.bar1_size, kKindPitch)) return d.fail("vm: bar1 page tables");
    join(d, d.bar_inst, d.bar_pd, d.bar1_size);

    if (!map_big(d, d.vm_pd, kVmBase, 0, lower_end, kKindPitch) ||
        (v.upper_size && !map_big(d, d.vm_pd, kVmBase + v.upper_base, v.upper_base, v.upper_size, kKindPitch)) ||
        !map_big(d, d.vm_pd, kVmBlBase, 0, d.bar1_size, kKindBlColor) ||
        !map_big(d, d.vm_pd, kVmZ16Base, 0, d.bar1_size, kKindZ16) ||
        !map_big(d, d.vm_pd, kVmZ24Base, 0, d.bar1_size, kKindZ24S8) ||
        !map_big(d, d.vm_pd, kVmZ32FBase, 0, d.bar1_size, kKindZ32F) ||
        !map_big(d, d.vm_pd, kVmZ32S8Base, 0, d.bar1_size, kKindZ32S8))
        return d.fail("vm: gpu page tables");

    d.bar_flush();
    m.wr(0x1704, 0x80000000 | static_cast<uint32_t>(d.bar_inst.vram >> 12));
    d.bar_flush();
    vm_flush(d);
    return true;
}

} // namespace fb::tur
