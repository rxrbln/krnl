// CPU list and topology from the device tree
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/fdt.h"
#include "hal/hal.h"

namespace hal::fdt {

inline bool is_cpu_node(const Node& n) {
    return (n.device_type && detail::str_eq(n.device_type, "cpu")) ||
           (n.depth == 2 && n.path_starts_with("/cpus/cpu@"));
}

inline uint32_t count_cpus(const FdtView& fdt) {
    uint32_t n = 0;
    fdt.walk([&](const Node& node) { n += is_cpu_node(node) && node.is_okay() ? 1u : 0u; });
    return n;
}

enum class CpuEnableMethod : uint8_t {
    kUnknown = 0,
    kPsci,
    kSpinTable,
    kSbi,
};

struct CpuNode {
    uint64_t hw_id; // MPIDR affinity or hart id
    uint64_t release_addr; // spin-table cpu-release-addr (0 if unused)
    uint32_t phandle;
    CpuEnableMethod enable_method;
    CpuTopology topo;
};

// Fills cpus with the usable CPUs, boot_hw_id first. cap is count_cpus() + 1; returns the number written.
inline uint32_t list_cpus(const FdtView& fdt, uint64_t boot_hw_id, CpuNode* cpus, uint32_t cap) {
    uint32_t n = 0;
    cpus[n++] = CpuNode{.hw_id = boot_hw_id, .release_addr = 0, .phandle = 0, .enable_method = CpuEnableMethod::kUnknown, .topo = {}};
    fdt.walk([&](const Node& node) {
        uint64_t id = 0, size = 0;
        if (!is_cpu_node(node) || !node.is_okay() || !node.get_reg(0, id, size)) return;
        uint32_t i = 0;
        while (i < n && cpus[i].hw_id != id) ++i;
        if (i == cap) return;
        if (i == n) cpus[n++] = CpuNode{.hw_id = id, .release_addr = 0, .phandle = 0, .enable_method = CpuEnableMethod::kUnknown, .topo = {}};
        cpus[i].phandle = node.phandle;
        cpus[i].release_addr = node.prop_u64("cpu-release-addr", 0u);
        if (const char* m = node.prop_str("enable-method")) {
            if (detail::str_eq(m, "psci")) cpus[i].enable_method = CpuEnableMethod::kPsci;
            else if (detail::str_eq(m, "spin-table") || detail::str_eq(m, "fsl,e500-spin-table"))
                cpus[i].enable_method = CpuEnableMethod::kSpinTable;
            else if (detail::str_eq(m, "sbi")) cpus[i].enable_method = CpuEnableMethod::kSbi;
        }
    });

    // cpu-map: optional sockets, nested clusters, cores and optional threads; nodes are visited in pre-order.
    uint32_t package = 0, core = 0, thread = 0, cluster = 0;
    bool socket_seen = false, cluster_seen = false;
    fdt.walk([&](const Node& node) {
        if (!node.path_starts_with("/cpus/cpu-map/")) return;
        if (detail::str_starts_with(node.name, "socket")) {
            package = socket_seen ? package + 1u : 0u;
            socket_seen = true;
            core = 0;
        } else if (detail::str_starts_with(node.name, "cluster")) {
            cluster = cluster_seen ? cluster + 1u : 0u;
            cluster_seen = true;
        } else if (detail::str_starts_with(node.name, "core")) {
            ++core;
            thread = 0;
        }
        if (node.cpu == 0) return;
        for (uint32_t i = 0; i < n; ++i) {
            if (cpus[i].phandle != node.cpu) continue;
            cpus[i].topo = CpuTopology{.hw_id = cpus[i].hw_id, .package = package, .die = cluster,
                                       .core = core ? core - 1u : 0u, .thread = thread, .node = 0, .valid = 1};
        }
        ++thread;
    });
    return n;
}

} // namespace hal::fdt
