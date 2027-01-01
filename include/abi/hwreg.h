// Read-only hardware monitoring register ABI: kDevMap ops, sideband spaces and /dev/cpu/cpuN/topology
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace abi {

// kDevMap op_flags values; both require kCapHwmon (or kCapSuper).
// kDevMapCpuReg: aux[0] = CPU index, aux[1] = register (x86: MSR), addr/len = uint64_t result.
// kDevMapSideband: aux[0] = node, aux[1] = register address, aux[2] = space, addr/len = uint32_t result.
// Errors: kErrPerm (capability or HAL allow-list), kErrNoEnt (CPU offline or absent),
// kErrIo (access faulted), kErrNotImpl (register space or node absent), kErrTimedOut (CPU did not answer).
inline constexpr uint32_t kDevMapCpuReg   = 8;
inline constexpr uint32_t kDevMapSideband = 9;
// Writes a speed control register, requires kCapSuper: as kDevMapCpuReg, with addr/len = uint64_t value.
inline constexpr uint32_t kDevMapCpuRegWrite = 14;

// Sideband spaces, interpreted by the arch HAL.
enum SidebandSpace : uint32_t {
    kSidebandAmdSmn  = 0, // AMD System Management Network via root complex 0x60/0x64
    kSidebandAmdNbF0 = 1, // AMD Fam15h M60h+ D0F0xB8/xBC northbridge index
};

// One line per online CPU: "cpu=N hwid=0xA package=P die=D core=C thread=T node=M"

struct CpuTopo {
    uint32_t cpu = 0;
    uint64_t hw_id = 0;
    uint32_t package = 0;
    uint32_t die = 0;
    uint32_t core = 0;
    uint32_t thread = 0;
    uint32_t node = 0;
};

// Parses one /dev/cpu/cpuN/topology line of n bytes; unknown keys are skipped.
inline bool parse_cpu_topo(const char* s, size_t n, CpuTopo* out) {
    *out = CpuTopo{};
    bool have_cpu = false;
    size_t i = 0;
    while (i < n) {
        while (i < n && s[i] == ' ') ++i;
        size_t k = i;
        while (k < n && s[k] != '=' && s[k] != ' ') ++k;
        if (k >= n || s[k] != '=') {
            while (i < n && s[i] != ' ') ++i;
            continue;
        }
        size_t v = k + 1;
        uint32_t base = 10, val = 0;
        uint64_t wide = 0;
        if (v + 1 < n && s[v] == '0' && (s[v + 1] == 'x' || s[v + 1] == 'X')) {
            base = 16;
            v += 2;
        }
        for (; v < n && s[v] != ' '; ++v) {
            const char c = s[v];
            const uint32_t d = (c >= '0' && c <= '9') ? static_cast<uint32_t>(c - '0')
                             : (c >= 'a' && c <= 'f') ? static_cast<uint32_t>(c - 'a' + 10)
                             : (c >= 'A' && c <= 'F') ? static_cast<uint32_t>(c - 'A' + 10) : 99u;
            if (d >= base) break;
            val = val * base + d;
            wide = wide * base + d;
        }
        auto key = [&](const char* name) {
            size_t j = 0;
            while (name[j] && i + j < k && s[i + j] == name[j]) ++j;
            return name[j] == '\0' && i + j == k;
        };
        if (key("cpu")) { out->cpu = val; have_cpu = true; }
        else if (key("hwid")) out->hw_id = wide;
        else if (key("package")) out->package = val;
        else if (key("die")) out->die = val;
        else if (key("core")) out->core = val;
        else if (key("thread")) out->thread = val;
        else if (key("node")) out->node = val;
        while (v < n && s[v] != ' ') ++v;
        i = v;
    }
    return have_cpu;
}

} // namespace abi
