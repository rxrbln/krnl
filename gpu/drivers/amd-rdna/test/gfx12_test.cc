// Host tests for AMD RDNA 4 (GFX12 / Navi 48 & Navi 44):
// - PCI IDs, GC 12.0.0/12.0.1 IP discovery & gc12_regs() map
// - RS64 / hub / doorbell bring-up (gfx11_init on Isa::kGfx12)
// - DCN 4.0.1 boot-FB adoption & hardware cursor
// - GFX12 PM4 3D draw packets & Z32 tiling
// - GFX12 ISA encoder (VOP1/VOP2/VOP3, SOP, SMEM, VBUFFER, split waitcnts & barriers)
// SPDX-License-Identifier: GPL-2.0-only

#include "host_alloc.h"
#include "abi/endian.h"
#include "abi/pci.h"
#include "drivers/amd-rdna/rdna_cg.h"
#include "drivers/amd-rdna/rdna_dcn.h"
#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/amd-rdna/rdna_discovery.h"
#include "drivers/amd-rdna/rdna_draw.h"
#include "drivers/amd-rdna/rdna_gfx11.h"
#include "drivers/amd-rdna/rdna_isa.h"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>

namespace i2c { void udelay(uint32_t) {} }

namespace fb::rdna {
namespace {
uint32_t mmio[0x20000];
alignas(4096) uint32_t vram[0x40000];
uint32_t cur_shape[4096];
} // namespace

void Device::delay(uint32_t) const {}
bool Device::wait(uint32_t reg, uint32_t mask, uint32_t value, uint32_t) const {
    if (dcn.active && reg == dcn.cursor.dpp) return (read(reg) & mask) == value;
    return true;
}
} // namespace fb::rdna

namespace {
using namespace fb::rdna;

void test_pci_and_regs() {
    assert(abi::kPciDevAmdNavi48 == 0x7550u);
    assert(abi::kPciDevAmdNavi44 == 0x7590u);
    assert(abi::kPciVendAti == 0x1002u);
    assert(std::strcmp(abi::pci_device_name(abi::kPciVendAti, abi::kPciDevAmdNavi48, 0x03, 0x00), "amd-navi48") == 0);
    assert(std::strcmp(abi::pci_device_name(abi::kPciVendAti, abi::kPciDevAmdNavi44, 0x03, 0x00), "amd-navi44") == 0);

    assert(is_gfx11_plus(Isa::kGfx11));
    assert(is_gfx11_plus(Isa::kGfx12));
    assert(!is_gfx11_plus(Isa::kGfx103));
    assert(!is_gfx11_plus(Isa::kGfx101));

    // GC 12.0.0 (Navi 44) & GC 12.0.1 (Navi 48) register map check.
    constexpr Regs r = gc12_regs(0x1260, 0xa000, 0x14, 0xd20, 0x10400, 0x16000);
    static_assert(r.gc == 0x1260 && r.gc1 == 0xa000);
    static_assert(r.pcie_index == 0x14 && r.doorbell_aper == 0xd20 + 0xc0 && r.psp == 0x16040);
    static_assert(r.fb_base == 0x1260 + 0x1678 && r.fb_top == 0x1260 + 0x1679);
    static_assert(r.s2a_doorbell == 0x10400 + 0x4f7640);
    assert(raw_buffer_control(Isa::kGfx12) == 0x30014facu);
}

void test_navi48_44_init(uint8_t gc_rev) {
    std::memset(mmio, 0, sizeof(mmio));
    Device d{};
    d.isa = Isa::kGfx12;
    d.mmio = reinterpret_cast<uintptr_t>(mmio);
    d.vram = reinterpret_cast<uintptr_t>(vram);
    d.bytes = 65536;
    d.floor = 4096;
    d.mc = 0x8000000000ull;
    d.physical = 0x40000000ull;
    assert(d.ip.ips.push({kHwGc, 0, 12, 0, gc_rev, 0, 0, 2}));
    assert(d.ip.base_list.push(0x1260u) && d.ip.base_list.push(0xa000u));
    assert(d.ip.version(kHwGc) == ip_version(12, 0, gc_rev));

    d.regs = gc12_regs(d.ip.base(kHwGc, 0), d.ip.base(kHwGc, 1), 0x14, 0xd20, 0x10400, 0x16000);
    const Regs& r = d.regs;
    d.write(r.fb_base, 0x8000);
    d.write(r.fb_top, 0x81ff);
    d.write(r.me_cntl, r.me_halt);
    d.write(r.mec_cntl, r.mec_halted);
    d.write(r.gc + 0x167f, 0x501);
    d.write(r.gc + 0x15bc, 0x80602);
    d.cp_starts = {{0x4000, 0x70000}, {0x4000, 0x70000}, {0x4000, 0x70000}};

    assert(!gfx11_init(d, true));
    assert(d.read(r.gc + 0x1e44) == 0x1000 && d.read(r.gc + 0x1e59) == 0x1c000);
    assert(d.read(r.gc1 + 0x2900) == 0x1000 && d.read(r.gc1 + 0x2938) == 0x1c000);
    assert(d.read(r.sys_low) == 0x200000 && d.read(r.sys_high) == 0x207fff);
    assert(d.read(r.gc1 + 0x4c80) == 3);
}

void test_dcn401_boot_fb_and_cursor() {
    std::memset(mmio, 0, sizeof(mmio));
    constexpr uint32_t kBase = 0x34c0, kMpc = 0x9000, kBoot = 0x1000, kPipe = 1;
    Device d{};
    auto& b = d.base;
    d.isa = Isa::kGfx12;
    d.mmio = reinterpret_cast<uintptr_t>(mmio);
    d.vram = reinterpret_cast<uintptr_t>(vram);
    d.mc = 0x123400000000ull;
    d.physical = 0x80000000u;
    d.bytes = sizeof(vram);
    b.pixels = reinterpret_cast<volatile uint32_t*>(d.vram + kBoot);
    b.width = 512;
    b.height = 384;
    b.pitch = 2048;
    b.fb_bytes = b.pitch * b.height;
    d.floor = kBoot + b.fb_bytes;

    // DCN 4.0.1 discovery entry (Navi 44 / Navi 48).
    assert(d.ip.ips.push({kHwDmu, 0, 4, 0, 1, 0, 0, 4}));
    for (uint32_t base : {0x12u, 0xc0u, kBase, kMpc}) assert(d.ip.base_list.push(base));
    assert(d.ip.version(kHwDmu) == ip_version(4, 0, 1));

    // OTG pipe 1 active + HUBP/MPC matching boot framebuffer.
    mmio[kBase + kPipe * 0x80 + 0x1b41] = 1;
    const uint32_t fb = kBase + 0x475;
    mmio[fb] = mmio[fb + 1] = d.mc >> 24;
    mmio[fb + 2] = d.physical >> 24;
    const uint32_t h = kBase + kPipe * 0xdc;
    mmio[h + 0x60a] = mmio[h + 0x624] = kBoot;
    mmio[h + 0x60b] = mmio[h + 0x625] = d.mc >> 32;
    mmio[h + 0x5e5] = 8;
    mmio[h + 0x5ea] = b.width | (b.height << 16);
    mmio[h + 0x607] = b.pitch / 4 - 1;
    mmio[h + 0x5f6] = 7;
    mmio[h + 0x65c] = 1u << 18;
    const uint32_t mpcc = kMpc + kPipe * 0x15;
    mmio[mpcc] = kPipe;
    mmio[mpcc + 2] = 1;

    dcn_init(d, kBoot);
    assert(d.dcn.active && d.dcn.pipe == kPipe && d.dcn.base == kBase);
    assert(b.hw_set_scanout && b.hw_set_mode && b.scanout_align == 256u);

    dcn_attach_cursor(d);
    assert(b.hw_cursor && b.hw_cursor_set && b.hw_cursor_move);
    cur_shape[0] = 0xff112233u;
    cur_shape[4095] = 0x80445566u;
    assert(b.hw_cursor_set(&b, cur_shape, 4, 5));
    assert(b.hw_cursor_move(&b, 80, 60, true));
    const uint32_t cur = h + 0x678;
    assert((mmio[cur] & 1u) != 0 && mmio[cur + 4] == ((80u << 16) | 60u) && mmio[cur + 5] == ((4u << 16) | 5u));
}

void test_gfx12_pm4_draw_and_tiling() {
    DepthLayout z;
    assert(z.init(Isa::kGfx12, 0x343, 257, 129) && z.tiles == 3 && z.bytes == 6 * 65536);
    assert(z.offset(0, 0) == 0 && z.offset(128, 128) == 0x46000);

    DrawState s{.isa = Isa::kGfx12};
    s.width = s.x1 = 128;
    s.height = s.y1 = 128;
    s.pitch = 512;
    s.vs = 0x111234000000ull;
    s.ps = 0x111234000200ull;
    s.color = 0x111234001000ull;
    s.depth = 0x111235000000ull;
    s.attr_ring = 0x111240000000ull;
    s.vertices = 3;
    s.depth_write = true;
    uint32_t words[kDrawMaxDw]{};
    const uint32_t n = emit_draw(words, kDrawMaxDw, s);
    assert(n > 0 && n <= kDrawMaxDw);
    // Last packet must be DRAW_INDEX_AUTO (opcode 0x2d).
    assert(words[n - 3] == 0xc0012d00u && words[n - 2] == 3 && words[n - 1] == 2);
}

void test_gfx12_isa_encodings() {
    gpu::Vec<uint32_t> code;
    isa::Encoder enc{Isa::kGfx12, code};
    assert(enc.gfx12() && enc.gfx11());

    // 1. Split waitcnts (S_WAIT_*CNT 0)
    enc.wait_vm();
    enc.wait_vs();
    enc.wait_sample();
    enc.wait_exp();
    enc.wait_ds();
    enc.wait_km();
    assert(code.size() == 6);
    assert(code[0] == 0xbfc00000u); // s_wait_loadcnt 0
    assert(code[1] == 0xbfc10000u); // s_wait_storecnt 0
    assert(code[2] == 0xbfc20000u); // s_wait_samplecnt 0
    assert(code[3] == 0xbfc40000u); // s_wait_expcnt 0
    assert(code[4] == 0xbfc60000u); // s_wait_dscnt 0
    assert(code[5] == 0xbfc70000u); // s_wait_kmcnt 0

    // 2. Split barrier (S_CBRANCH_EXECZ +2, S_BARRIER_SIGNAL -1, S_BARRIER_WAIT -1)
    code.clear();
    enc.barrier();
    assert(code.size() == 3);
    assert(code[0] == 0xbfa50002u);
    assert(code[1] == 0xbe804ec1u);
    assert(code[2] == 0xbf94ffffu);

    // 3. SMEM S_LOAD_B128 / S_LOAD_B256 (opcode shifted to bits [20:13])
    code.clear();
    enc.sload(2, 12, 0, 16); // s_load_b128 s[12:15], s[0:1], 0x10
    enc.sload(3, 88, 8, 0);  // s_load_b256 s[88:95], s[8:9], 0x0
    assert(code.size() == 4);
    assert(code[0] == 0xf4004300u && code[1] == 0xf8000010u);
    assert(code[2] == 0xf4007604u && code[3] == 0xf8000000u);

    // 4. VBUFFER 3-dword load/store/atomic (0xc4..., srsrc << 9, soff=null 0x7c)
    code.clear();
    enc.vbuffer(0x14, 1, 2, 12, 0x7c, 0, false, true, 0x0f); // buffer_load_b32 v1, v2, s[12:15], null offen th:TH_LOAD_BYPASS scope:SCOPE_SYS
    assert(code.size() == 3);
    assert(code[0] == 0xc405007cu);
    assert(code[1] == ((1u << 30) | (1u << 23) | (0x0fu << 18) | (12u << 9) | 1u));
    assert(code[2] == 2u);

    code.clear();
    enc.vbuffer(0x1c, 3, 4, 12, 0x7c, 16, false, true, 0); // buffer_store_b32 v3, v4, s[12:15], null offen offset:16
    assert(code.size() == 3);
    assert(code[0] == 0xc407007cu);
    assert(code[1] == ((1u << 30) | (1u << 23) | (12u << 9) | 3u));
    assert(code[2] == ((16u << 8) | 4u));

    code.clear();
    enc.vbuffer(0x35, 5, 6, 12, 0x7c, 0, false, true, 0x04); // buffer_atomic_add_u32 ... th:TH_ATOMIC_RETURN
    assert(code.size() == 3);
    assert(code[0] == 0xc40d407cu);
    assert(code[1] == ((1u << 30) | (1u << 23) | (0x04u << 18) | (12u << 9) | 5u));
    assert(code[2] == 6u);

    // 5. VOP1 / VOP2 (including GFX12 V_MIN_NUM_F32=21 / V_MAX_NUM_F32=22) / VOP3 / SOP / endpgm
    code.clear();
    enc.v1(isa::Mov, 1, isa::v(2));
    enc.v2(isa::Add, 3, isa::v(1), 2);
    enc.v2(isa::Min, 4, isa::v(1), 2);
    enc.v2(isa::Max, 5, isa::v(1), 2);
    enc.fma(4, 1, 2, isa::v(3));
    enc.end();
    assert(enc.ok && code.size() == 7);
    assert((code[2] >> 25) == 21u && (code[3] >> 25) == 22u);
    assert(code.back() == 0xbfb00000u);
}

} // namespace

int main() {
    test_pci_and_regs();
    test_navi48_44_init(0); // Navi 44 (GC 12.0.0)
    test_navi48_44_init(1); // Navi 48 (GC 12.0.1)
    test_dcn401_boot_fb_and_cursor();
    test_gfx12_pm4_draw_and_tiling();
    test_gfx12_isa_encodings();
    std::puts("RDNA 4 (GFX12 / Navi 48 & Navi 44) tests passed");
}
