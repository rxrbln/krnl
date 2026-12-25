// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "net-srv/bond_hash.h"
#include <cassert>

using namespace net;

int main() {
    uint8_t f[86]{};
    auto flow = [&](BondHash policy = BondHash::kLayer34) { return bond_flow(policy, f, sizeof(f)); };
    uint8_t* ip = f + 14;
    abi::wr_be16(f + 12, 0x0800);
    ip[0] = 0x46; // IPv4 with options
    ip[3] = 44;
    ip[9] = 6;
    ip[15] = 1;
    ip[19] = 2;
    ip[25] = 80;
    const auto l2 = flow(BondHash::kLayer2), l23 = flow(BondHash::kLayer23), l34 = flow();
    uint8_t tagged[sizeof(f) + 4]{};
    abi::wr_be16(tagged + 12, 0x8100);
    abi::wr_be16(tagged + 14, 100);
    __builtin_memcpy(tagged + 16, f + 12, sizeof(f) - 12);
    const auto vlan = [&](BondHash policy) { return bond_flow(policy, tagged, sizeof(tagged)); };
    const auto tagged34 = vlan(BondHash::kLayer34);
    assert(tagged34 == bond_flow(BondHash::kLayer34, f, sizeof(f), false, 100));
    assert(tagged34 != l34 && vlan(BondHash::kLayer2) != l2 && vlan(BondHash::kLayer23) != l23);
    abi::wr_be16(tagged + 14, 0xf064);
    assert(tagged34 == vlan(BondHash::kLayer34));
    tagged[18 + 25]++;
    assert(tagged34 != vlan(BondHash::kLayer34));
    for (size_t n = 14; n < 18; ++n) assert(!bond_flow(BondHash::kLayer34, tagged, n));
    ip[25] = 81;
    assert(flow() != l34 && flow(BondHash::kLayer23) == l23);
    ip[15] = 3;
    assert(flow(BondHash::kLayer2) == l2 && flow(BondHash::kLayer23) != l23);
    const auto ports = flow();
    f[5] = 1;
    assert(flow() == ports && flow(BondHash::kLayer2) != l2);
    const auto forwarded4 = bond_flow(BondHash::kLayer34, f, sizeof(f), true);
    ip[6] = 0x20;
    const auto first = flow();
    ip[6] = 0;
    ip[7] = 1;
    ip[25] = 0;
    assert(first == flow() && first != ports);
    assert(forwarded4 == first && forwarded4 == bond_flow(BondHash::kLayer34, f, sizeof(f), true));

    abi::wr_be16(f + 12, 0x86dd);
    __builtin_memset(ip, 0, 72);
    ip[0] = 0x60;
    ip[5] = 32;
    ip[6] = 0; // hop-by-hop then UDP
    ip[40] = 17;
    ip[49] = 53;
    const auto udp = flow();
    ip[49] = 54;
    assert(flow() != udp);
    const auto forwarded6 = bond_flow(BondHash::kLayer34, f, sizeof(f), true);
    ip[40] = 44; // fragment header
    ip[48] = 17;
    ip[51] = 1;
    const auto frag = flow();
    ip[51] = 8;
    ip[57] = 90;
    assert(flow() == frag && flow() != udp);
    assert(forwarded6 == frag && forwarded6 == bond_flow(BondHash::kLayer34, f, sizeof(f), true));
    ip[40] = 60;
    ip[41] = 255; // invalid extension length
    assert(flow() == frag);
    for (size_t n = 0; n <= sizeof(f); ++n) {
        auto* copy = new uint8_t[n];
        __builtin_memcpy(copy, f, n);
        assert(bond_flow(BondHash::kLayer34, copy, n) == bond_flow(BondHash::kLayer34, f, n));
        delete[] copy;
    }
}
