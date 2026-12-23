// Read the per-CPU topology files.
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "abi/hwreg.h"
#include "ring_client.h"
#include "vec.h"

namespace usr {

// Each topology node has its own terminating NUL.
template <class Read> bool read_topology(Vec<abi::CpuTopo>& topo, const Read& read) {
    Vec<char> one;
    for (uint32_t idx = 0;; ++idx) {
        char path[48];
        size_t pos = append_str(path, 0, "/dev/cpu/cpu");
        pos = append_uint(path, pos, idx);
        pos = append_str(path, pos, "/topology");
        path[pos] = '\0';
        if (!read(path, one)) return !one.failed();
        abi::CpuTopo t;
        if (abi::parse_cpu_topo(one.data(), one.size(), &t) && !topo.push(t)) return false;
    }
}

} // namespace usr
