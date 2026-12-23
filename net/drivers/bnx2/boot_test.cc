// Run on the host with the bnx2 firmware directory as the optional argument.
// SPDX-License-Identifier: GPL-2.0-only
#include "boot.h"
#include <cassert>
#include <fstream>
#include <iterator>
#include <map>
#include <string>
#include <vector>

using namespace net::bnx2;

struct Mock {
    uint32_t cfg = 0x20, address = 0x100;
    std::map<uint32_t, uint32_t> memory;
    uint32_t read(uint32_t reg) {
        if (reg == kConfig) return cfg;
        assert(cfg & kWindowEnable);
        if (reg == kWindowAddr) return address;
        assert(reg == kWindowData);
        return memory.at(address);
    }
    void write(uint32_t reg, uint32_t value) {
        if (reg == kConfig) cfg = value;
        else {
            assert(reg == kWindowAddr && (cfg & kWindowEnable));
            address = value;
        }
    }
};

int main(int argc, char** argv) {
    assert(early_revision(0x57090001) && early_revision(0x57090010) && !early_revision(0x57091000));
    for (unsigned mode = 0; mode < 3; ++mode) {
        Mock m;
        const unsigned fn = mode & 1;
        const unsigned base = mode == 2 ? 0x167c00 : 0x160100 + fn * 0x400;
        if (fn) m.cfg |= kWindowEnable;
        const auto cfg = m.cfg;
        m.memory = {{kScratch, mode == 2 ? 0u : 0x53530001u}, {kFunctionId, fn << 31},
                    {kScratch + 4 + 4 * fn, base}, {base + 0x20, 0x44564901}, {base + 0x4c, 0x1234},
                    {base + 0x50, 0x0011}, {base + 0x54, 0x22334455}};
        Port p{};
        assert(read_port(m, p) && p.function == fn && p.bootcode == 0x1234);
        assert(p.mac_hi == 0x11 && p.mac_lo == 0x22334455 && m.cfg == cfg && m.address == 0x100);
        m.memory[base + 0x50] = 0x0100;
        assert(!read_port(m, p));
        m.memory[base + 0x20] = 0;
        assert(!read_port(m, p) && m.cfg == cfg && m.address == 0x100);
        m.memory[kScratch + 4 + 4 * fn] = 0xfffffffc;
        assert(!read_port(m, p) && m.cfg == cfg && m.address == 0x100);
        m.cfg |= kReset;
        assert(!read_port(m, p) && m.cfg == (cfg | kReset));
    }
    if (argc != 2) return 0;
    for (std::string name : {"bnx2-mips-09-6.2.1b.fw", "bnx2-rv2p-09-6.0.17.fw", "bnx2-rv2p-09ax-6.0.17.fw"}) {
        const bool mips = name.find("mips") != std::string::npos;
        std::ifstream file(std::string(argv[1]) + "/" + name, std::ios::binary);
        std::vector<uint8_t> data(std::istreambuf_iterator<char>(file), {});
        assert(valid_image(data.data(), data.size(), mips));
        for (size_t n = 0; n < data.size(); ++n) assert(!valid_image(data.data(), n, mips));
        for (unsigned i : {0u, 4u, 8u, 12u}) {
            auto bad = data;
            if (!mips && !i) continue;
            bad[i] = 0xff;
            assert(!valid_image(bad.data(), bad.size(), mips));
        }
    }
}
