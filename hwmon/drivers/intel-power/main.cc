// intel-power: energy and idle state counters of Intel CPUs for powerstat (/dev/intel-power)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/modinfo.h"
#include "cpu/intel_power.h"
#include "cpu/provider.h"
#include "cpu/topology.h"
#include "common/cpu_topology.h"
#include "common/read_all.h"
#include "usr/usr.h"

KRNL_MOD_NAME("intel-power-drv");
KRNL_MOD_ROLE("hwmon");
KRNL_MOD_CAPS("server,hwmon");
KRNL_MOD_AUTO(1);
KRNL_MATCH_CPU("GenuineIntel");

namespace {

using namespace hwmon;

cpu::Runtime g_rt;
cpu::Zones g_zones;
const intel_power::PowerModel* g_model;

int32_t read_msr(void*, uint32_t cpu, uint32_t msr, uint64_t* out) { return cpu::rdmsr(g_rt, cpu, msr, out); }

void counters(void*, Sink sink, void* out) {
    for (uint32_t i = 0; i < g_zones.count; ++i) {
        const cpu::Zone& z = g_zones.zone[i];
        intel_power::format_package(*g_model, read_msr, nullptr, z.logical_id, z.cpu, sink, out);
        sink(out, "\n", 1);
        for (uint32_t k = 0; k < z.ncores; ++k) {
            intel_power::format_core(*g_model, read_msr, nullptr, z.cores[k].core_id, z.cores[k].cpu, sink, out);
            sink(out, "\n", 1);
        }
    }
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    cpu::init(g_rt);
    cpu::Line l;
    const cpu::CpuModel m = cpu::identify();
    g_model = intel_power::find_model(m);
    if (!g_model) {
        cpu::log(g_rt, l.s("[intel-power] no counters known for family ").u(m.family).s(" model ").hex(m.model));
        cpu::exit(g_rt, 0);
    }
    usr::Vec<abi::CpuTopo> cpus;
    const bool ok = usr::read_topology(cpus, [](const char* path, usr::Vec<char>& one) {
        return usr::read_all(g_rt.ring, path, one);
    });
    if (!ok || !cpu::build_zones(cpus.data(), cpus.size(), usr::malloc, &g_zones)) {
        cpu::log(g_rt, l.s("[intel-power] cannot read CPU topology"));
        cpu::exit(g_rt, 1);
    }
    cpu::log(g_rt, l.s("[intel-power] ").u(g_zones.count).s(" package(s)"));
    // Precise energy readings tell what other programs compute, so they are not for everybody.
    cpu::serve(g_rt, "/dev/intel-power", {counters, nullptr, true});
}
