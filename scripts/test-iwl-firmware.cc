// Host tests for Intel Wi-Fi firmware parsing and DMA key cleanup
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

// clang++ -std=c++20 -O2 -ffunction-sections -Wl,--gc-sections -Iinclude -Iuser -Inet scripts/test-iwl-firmware.cc -o /tmp/test-iwl
#include "drivers/intel-wifi/fw.cc"
#include <cassert>
#include <cstdlib>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
}

int main() {
    // The 6300 scheduler has 256 descriptors backed by a smaller DMA pool.
    // Retiring a wrapped aggregate must clear only the matching CCMP key.
    net::iwl::IwlTrans::TxQueue queue{};
    uint8_t slots[2][64]{};
    queue.bufs_va = &slots[0][0];
    queue.stride = sizeof(slots[0]);
    for (auto& slot : slots) {
        slot[4 + 17] = net::iwl::kTxSecCcmp;
        __builtin_memset(slot + 4 + 20, 0x55, 16);
    }
    queue.clear_tx_key(net::iwl::kTxRingCount + 1);
    for (unsigned i = 24; i < 40; ++i) assert(slots[0][i] == 0x55 && !slots[1][i]);
    assert(slots[1][21] == net::iwl::kTxSecCcmp);

    net::iwl::FwImage fw;
    auto word = [&](uint32_t n) {
        for (unsigned i = 0; i < 4; ++i) assert(fw.raw.push(static_cast<char>(n >> (8 * i))));
    };
    auto section = [&](uint32_t addr, uint32_t payload) {
        word(19); word(8); word(addr); word(payload);
    };
    auto header = [&] {
        fw.raw.clear();
        word(0); word(net::iwl::kIwlTlvMagic);
        while (fw.raw.size() < 88) word(0);
        section(0x433000, 1);
        section(0xffffcccc, 0);
        section(0x80433000, 2);
        section(0xaaaabbbb, 0);
    };

    // AX200 splits paging into many TLVs after an offset-zero CSS.
    header();
    section(0, 3);
    for (unsigned i = 0; i < 18; ++i) section(0x1000000 + i * 32768, i + 4);
    word(48); word(8); word(0x00040108); word(0x02030517);
    word(30); word(8); word(1); word(1u << 12);
    assert(net::iwl::parse_iwl_firmware(fw));
    assert(fw.rt_sec_count == 2 && !fw.rt_secs[0].is_umac && fw.rt_secs[1].is_umac);
    assert(fw.phy_context_ver == 4 && fw.scd_queue_ver == 3 && fw.dynamic_quota);
    assert(fw.rt_paging.sections.size() == 19);
    for (unsigned i = 0; i < 19; ++i) assert(fw.rt_paging.sections[i].data[0] == i + 3);

    // Reusing the parser for an 8265 must preserve the Gen1 CSS and page pointers.
    header();
    section(0x440000, 5);
    section(0x1000000, 6);
    assert(net::iwl::parse_iwl_firmware(fw));
    assert(!fw.phy_context_ver && !fw.scd_queue_ver && !fw.dynamic_quota);
    assert(fw.rt_paging.sections.size() == 2);
    assert(fw.rt_paging.css.data[0] == 5 && fw.rt_paging.pages.data[0] == 6);
}
