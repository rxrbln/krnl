// Host test for Intel firmware CPU topology and Gen 1 receive notifications. Run from the repository root:
// g++ -std=c++20 -O2 -ffunction-sections -Wl,--gc-sections -Iinclude -Iuser -Inet net/drivers/intel-wifi/{fw_test,fw}.cc -o /tmp/test-iwl && /tmp/test-iwl
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-wifi/common.h"
#include <cassert>
#include <cstdlib>
#include <initializer_list>

void* usr::malloc(size_t size) { return std::malloc(size); }
void usr::free(void* ptr) { std::free(ptr); }

int main() {
    using namespace net::iwl;
    uint8_t payload[18]{};
    RxPacket pkt{};
    pkt.payload = payload;
    pkt.payload_len = sizeof(payload);
    payload[0] = 10;
    payload[14] = 3; // CRC and overrun checks passed
    for (unsigned fc : {0xc4u, 0xd4u}) {
        payload[4] = fc;
        assert(pkt.gen1_short_control());
        for (unsigned status = 0; status < 3; ++status) {
            payload[14] = status;
            assert(!pkt.gen1_short_control());
        }
        payload[14] = 3;
    }
    pkt.payload_len = 17;
    assert(!pkt.gen1_short_control());
    pkt.payload_len = sizeof(payload);
    payload[4] = 0x08;
    assert(!pkt.gen1_short_control());

    FwImage fw{};
    assert(fw.raw.resize(88));
    __builtin_memset(fw.raw.data(), 0, 88);
    abi::wr_le32(reinterpret_cast<uint8_t*>(fw.raw.data()) + 4, kIwlTlvMagic);
    auto word = [&](uint32_t value) {
        const size_t pos = fw.raw.size();
        assert(fw.raw.resize(pos + 4));
        abi::wr_le32(reinterpret_cast<uint8_t*>(fw.raw.data()) + pos, value);
    };
    auto section = [&](uint32_t type, uint32_t offset) {
        word(type);
        word(8);
        word(offset);
        word(0);
    };
    // API 17 has a trailing separator in both regular and INIT sections.
    for (unsigned type = 19; type <= 20; ++type) {
        section(type, 0);
        section(type, 0xffffcccc);
    }
    const size_t end = fw.raw.size();
    for (unsigned count = 1; count <= 2; ++count) {
        assert(fw.raw.resize(end));
        word(27); // NUM_OF_CPU
        word(4);
        word(count);
        if (count == 2) section(19, 0x40000);
        assert(parse_iwl_firmware(fw));
        assert(fw.num_cpus == count && fw.rt_sec_count == count && fw.init_sec_count == 1);
    }
    // Older images without NUM_OF_CPU still infer a second CPU.
    assert(fw.raw.resize(end));
    section(19, 0x40000);
    assert(parse_iwl_firmware(fw) && fw.num_cpus == 2 && fw.rt_secs[1].is_umac);
}
