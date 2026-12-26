// Host test for SMU 11 telemetry and SMU 13 bring-up.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "host_alloc.h"
#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/amd-rdna/rdna_smu.h"
#include <assert.h>
#include <cstdio>
#include <initializer_list>

namespace fb::rdna {
namespace {
uint32_t mmio[0x20000];
constexpr uint32_t kMp1 = 0x16000, kMsg = kMp1 + 0x282, kParam = kMp1 + 0x292, kResp = kMp1 + 0x29a;
uint32_t log[16][2], sent, refuse;
uint64_t running, enable_to;
uint32_t driver_if = 0xf;
alignas(4096) uint32_t ram[8192 / 4];
} // namespace

// PMFW counterpart: answer a posted message at the driver's polling points.
void Device::delay(uint32_t) const {
    if (read(kResp) || !read(kMsg) || sent >= 16) return;
    const uint32_t msg = read(kMsg), param = read(kParam);
    log[sent][0] = msg, log[sent][1] = param;
    ++sent;
    write(kResp, msg == refuse ? 0xfd : 1);
    if (msg == 0x1d) write(kParam, param == (3u << 16) ? 500 : 417);
    if (msg == 0x1e) write(kParam, param == (3u << 16) ? 1801 : 1200);
    if (msg == 3) write(kParam, driver_if);
    if (msg == 6 && msg != refuse) running = enable_to;
    if (msg == 2) write(kParam, isa == Isa::kGfx103 ? 0x3b3200 : 0x00524a00);
    if (msg == 0xc) write(kParam, static_cast<uint32_t>(running));
    if (msg == 0xd) write(kParam, static_cast<uint32_t>(running >> 32));
}
bool Device::wait(uint32_t, uint32_t, uint32_t, uint32_t) const { return true; }
} // namespace fb::rdna

int main() {
    using namespace fb::rdna;
    SmuState policy{};
    smu_clock_policy(policy, 0xc1, false, false, false, false);
    assert(policy.memory);
    for (uint8_t rev : {0xc3, 0xc7, 0xcb, 0xcf, 0xdf}) {
        smu_clock_policy(policy, rev, false, false, false, false);
        assert(!policy.memory && !policy.fabric);
    }
    smu_clock_policy(policy, 0xc1, false, true, true, false);
    assert(!policy.memory && policy.fabric);
    smu_clock_policy(policy, 0xc1, true, false, true, true);
    assert(!policy.memory && !policy.fabric);
    smu_clock_policy(policy, 0xc7, true, false, false, false);
    assert(policy.memory);
    uint8_t rom[4096]{};
    AtomBoot boot{};
    abi::wr_le16(rom, 0xaa55);
    abi::wr_le16(rom + 0x48, 80);
    abi::wr_le16(rom + 80, 36);
    abi::wr_le32(rom + 84, 0x4d4f5441);
    abi::wr_le16(rom + 112, 128);
    abi::wr_le32(rom + 128, 0x01020030);
    abi::wr_le16(rom + 140, 192);
    abi::wr_le16(rom + 136, 256);
    abi::wr_le32(rom + 256, 0x09040010);
    abi::wr_le32(rom + 192, 0x04030040);
    abi::wr_le32(rom + 200, 80000);
    abi::wr_le32(rom + 204, 100000);
    abi::wr_le32(rom + 252, 12);
    assert(atom_boot_info(rom, sizeof(rom), boot) && boot.ppt_id == 12);
    assert(boot.gfx_mhz == 800 && boot.mem_mhz == 1000 && boot.smc_dpm == 0x09040010 && !boot.powerplay);
    assert(!atom_boot_info(rom, 255, boot));
    rom[192] = 63;
    assert(!atom_boot_info(rom, sizeof(rom), boot));
    rom[195] = 2;
    assert(atom_boot_info(rom, sizeof(rom), boot) && !boot.ppt_id);
    // ROM-selected PowerPlay, with board wiring in a separate ATOM table.
    abi::wr_le32(rom + 192, 0x04030040);
    abi::wr_le16(rom + 162, 640);
    abi::wr_le32(rom + 256, 0x09040128);
    abi::wr_le32(rom + 260, 42);
    abi::wr_le32(rom + 548, 43);
    auto* pp = rom + 640;
    abi::wr_le32(pp, 0x001209a6);
    pp[4] = 2;
    abi::wr_le16(pp + 5, 802);
    auto* sku = pp + 802;
    abi::wr_le32(sku, 6);
    abi::wr_le32(sku + 4, 0xa77ffdff);
    abi::wr_le32(sku + 8, 0x3763);
    abi::wr_le16(sku + 12, 120);
    for (unsigned i : {44, 46, 52, 54, 1018}) abi::wr_le16(sku + i, 100);
    abi::wr_le32(sku + 1636, 44);
    SmuState state{};
    uint32_t table[1668 / 4]{};
    assert(!smu_board_table(rom, sizeof(rom), state, table)); // SMC file selected
    abi::wr_le32(rom + 252, 0);
    assert(!smu_board_table(rom, 3109, state, table)); // truncated
    assert(smu_board_table(rom, sizeof(rom), state, table));
    assert(abi::le32_to_cpu(table[336]) == 42 && abi::le32_to_cpu(table[408]) == 43);
    assert(abi::le32_to_cpu(table[409]) == 44 && state.board_w == 120);
    assert(!state.memory_table);
    for (unsigned i = 0; i < 4; ++i) {
        abi::wr_le16(sku + 604 + 2 * i, i == 1 ? 542 : 100 + 300 * i);
        abi::wr_le16(sku + 840 + 2 * i, 3200);
        abi::wr_le16(sku + 848 + 2 * i, 5200);
    }
    assert(smu_board_table(rom, sizeof(rom), state, table) && state.memory_table);
    abi::wr_le16(sku + 606, 600);
    assert(smu_board_table(rom, sizeof(rom), state, table) && !state.memory_table);
    abi::wr_le16(sku + 606, 541);
    assert(smu_board_table(rom, sizeof(rom), state, table) && state.memory_table);
    abi::wr_le16(sku + 850, 0);
    assert(smu_board_table(rom, sizeof(rom), state, table) && !state.memory_table);
    abi::wr_le32(sku + 8, 0x3762); // fan control unavailable
    assert(!smu_board_table(rom, sizeof(rom), state, table));
    Device d{};
    d.isa = Isa::kGfx11;
    d.mmio = reinterpret_cast<uintptr_t>(mmio);
    d.regs = gc11_regs(0x1260, 0xa000, 0x14, 0xd20, 0x10400, 0x16000);
    IpBlock mp1{};
    mp1.hw_id = kHwMp1, mp1.major = 13, mp1.revision = 7, mp1.first_base = 0, mp1.bases = 1;
    assert(d.ip.ips.push(mp1) && d.ip.base_list.push(kMp1));
    SmuState s;
    assert(smu_start(d, 8ull << 30, s)); // PMFW not running: no mailbox response
    mmio[kResp] = 1;
    running = 0x63;
    enable_to = 1ull << 37 | 0x63;
    assert(!smu_start(d, 8ull << 30, s));
    assert(mmio[0x14] == (0x03b00000u | 0x3010024u)); // MP1_Public | smnMP1_FIRMWARE_FLAGS
    static constexpr uint32_t order[][2] = {{2, 0}, {0xc, 0}, {0xd, 0}, {5, 0x8020}, {4, 0x71000063},
                                            {6, 0}, {0xc, 0}, {0xd, 0}};
    assert(sent == 8);
    for (unsigned i = 0; i < 8; ++i) assert(log[i][0] == order[i][0] && log[i][1] == order[i][1]);
    assert(s.version == 0x00524a00 && s.features == enable_to && s.response == 1);
    // A restarted server finds the features enabled and keeps GFXOFF disallowed.
    sent = 0, running |= 1ull << 19;
    assert(!smu_start(d, 8ull << 30, s) && sent == 4 && log[3][0] == 0x29);

    sent = 0, running = 0x63, enable_to = 0x63;
    assert(smu_start(d, 8ull << 30, s) && sent == 8); // GFX IMU did not come up
    sent = 0, refuse = 6;
    assert(smu_start(d, 8ull << 30, s) && s.response == 0xfd && sent == 6);
    // Navi 23: driver interface and both halves of the private table
    // address must succeed before the first metrics DMA.
    d.isa = Isa::kGfx103;
    d.ip.ips[0].major = 11, d.ip.ips[0].revision = 12;
    mmio[kMsg] = 0;
    d.regs = gc103_regs();
    d.vram = reinterpret_cast<uintptr_t>(ram);
    d.bytes = sizeof(ram);
    d.mc = 0x8000000000ull;
    mmio[kResp] = UINT32_MAX;
    smu_init_navi23(d);
    assert(d.smu.response == UINT32_MAX && !mmio[kMsg]);
    mmio[kResp] = 1;
    SmuMetrics m{};
    sent = 0, driver_if = 0xe;
    smu_init_navi23(d);
    assert(!smu_metrics_navi23(d, m) && sent == 2 && d.bytes == sizeof(ram));
    sent = 0, driver_if = 0xf, refuse = 0xd;
    smu_init_navi23(d);
    assert(sent == 4 && d.smu.response == 0xfd && d.bytes == sizeof(ram));
    sent = 0, driver_if = 0x13, refuse = 0, running = 0x30000000aull;
    smu_init_navi23(d);
    assert(d.smu.features == running && d.smu.metrics == 4096 && sent == 6);
    assert(log[4][0] == 0xe && log[4][1] == 0x80 && log[5][0] == 0xf && log[5][1] == 4096);
    auto* t = ram + d.smu.metrics / 4;
    t[0] = abi::cpu_to_le32(1892), t[2] = abi::cpu_to_le32(1000), t[16] = abi::cpu_to_le32(40u << 16 | 97u);
    t[1] = abi::cpu_to_le32(417);
    t[14] = abi::cpu_to_le32(499u << 16 | 500u);
    t[15] = abi::cpu_to_le32(96u << 16 | 97u);
    t[18] = abi::cpu_to_le32(65u << 16 | 125u), t[19] = abi::cpu_to_le32(77);
    assert(smu_metrics_navi23(d, m) && sent == 7 && log[6][0] == 0x12 && log[6][1] == 5);
    assert(m.gfx_mhz == 1892 && m.mem_mhz == 1000 && m.busy_pct == 97 && m.socket_w == 125 && m.edge_c == 65 && m.hotspot_c == 77);
    assert(m.avg_mem_mhz == 96 && m.avg_fabric_mhz == 499 && m.soc_mhz == 417);
    refuse = 0x12;
    assert(!smu_metrics_navi23(d, m) && sent == 8 && d.smu.response == 0xfd);
    assert(!smu_metrics_navi23(d, m) && sent == 8);
    sent = 0;
    smu_draw(d, 1);
    assert(!sent && !d.smu.draws);
    d.smu.dpm_step = 6;
    d.smu.features |= (1u << 5) | (1u << 4);
    smu_draw(d, 1);
    assert(!sent && !d.smu.draws);
    d.smu.memory_target = 541;
    smu_draw(d, 1);
    smu_draw(d, 50000);
    smu_draw(d, 55000);
    assert(!sent && !d.base.power_deadline_us);
    smu_draw(d, 60000);
    assert(sent == 6 && d.smu.fabric_floor == 1678 && d.smu.soc_floor == 1200);
    assert(d.base.power_deadline_us == 160000 && d.base.hw_power_timeout);
    smu_draw(d, 65000);
    assert(sent == 6 && d.base.power_deadline_us == 165000);
    d.base.power_deadline_us = 0;
    d.base.hw_power_timeout(&d.base);
    assert(!d.smu.rendering && d.smu.fabric_floor == 500 && d.smu.soc_floor == 417);
    refuse = 0x19;
    for (unsigned i = 0; i < 3; ++i) smu_draw(d, 200000 + i);
    assert(sent == 10 && d.smu.soc_floor == 417 && d.smu.fabric_floor == 500);
    d.base.hw_power_timeout(&d.base);
    assert(sent == 10 && !d.smu.rendering);
    std::puts("RDNA SMU tests passed");
}
