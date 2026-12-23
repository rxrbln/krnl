// intel-temp: Intel per-core and package digital thermal sensor provider (/dev/hwmon/intel-temp)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/modinfo.h"
#include "cpu/intel_temp.h"
#include "cpu/provider.h"
#include "cpu/topology.h"
#include "common/cpu_topology.h"
#include "common/read_all.h"
#include "usr/usr.h"

KRNL_MOD_NAME("intel-temp-drv");
KRNL_MOD_ROLE("hwmon");
KRNL_MOD_CAPS("server,hwmon");
KRNL_MOD_AUTO(1);
KRNL_MATCH_CPU("GenuineIntel");

namespace {

using namespace hwmon;
using namespace hwmon::intel_temp;

struct Chan {
    uint32_t cpu;
    bool     pkg;
    uint32_t core_id;
    Tjmax    tj;
};

struct Zone {
    hwmon::Device dev;
    uint32_t      pkg_id;
    Chan*         ch;
    uint32_t      nch;
};

cpu::Runtime g_rt;
cpu::CpuModel g_model;
int32_t g_force_tjmax = 0;
Access g_access;

int32_t msr_op(void* ctx, uint32_t c, uint32_t msr, uint64_t* out) {
    return cpu::rdmsr(*static_cast<cpu::Runtime*>(ctx), c, msr, out);
}

Access access() {
    Access a;
    a.ctx = &g_rt;
    a.rdmsr = msr_op;
    uint32_t id = ~0u;
    if (cpu::pci_cfg(g_rt, 0, 0, 0, 0, &id) == 0) a.host_bridge_id = id;
    return a;
}

uint32_t zone_channels(Device& d) { return static_cast<Zone*>(d.priv)->nch; }

bool zone_info(Device& d, uint32_t i, ChannelInfo* out) {
    const Zone& z = *static_cast<Zone*>(d.priv);
    if (i >= z.nch) return false;
    const Chan& c = z.ch[i];
    out->type = Type::kTemp;
    // Linux numbering: temp1 package, temp<core id + 2> per core.
    const uint32_t idx = c.pkg ? 1u : c.core_id + 2u;
    out->index = static_cast<uint8_t>(idx > 255u ? 255u : idx);
    cpu::Line l;
    if (c.pkg) l.s("Package id ").u(z.pkg_id);
    else l.s("Core ").u(c.core_id);
    l.b[l.n] = '\0';
    set_name(out->label, sizeof(out->label), l.b);
    return true;
}

int32_t zone_read(Device& d, uint32_t i, int64_t* value) {
    Zone& z = *static_cast<Zone*>(d.priv);
    if (i >= z.nch) return abi::kErrInval;
    Chan& c = z.ch[i];
    // A TjMax from MSR_TEMPERATURE_TARGET may change at runtime and is re-read like Linux.
    if (c.tj.from_msr) c.tj = get_tjmax(g_model, g_access, c.cpu, g_force_tjmax);
    uint64_t v = 0;
    const int32_t rc = cpu::rdmsr(g_rt, c.cpu, c.pkg ? kMsrPkgThermStatus : kMsrThermStatus, &v);
    if (rc != 0) return rc;
    // Linux ignores the valid bit: invalid readings are low or zero.
    *value = decode_status(c.tj.mc, v).temp_mc;
    return kOk;
}

constexpr DeviceOps kOps{zone_channels, zone_info, zone_read};

void log_chan(const Zone& z, const Chan& c, const Access& a) {
    cpu::Line l;
    l.s("[intel-temp] ");
    if (c.pkg) l.s("Package id ").u(z.pkg_id);
    else l.s("Core ").u(c.core_id);
    l.s(" cpu").u(c.cpu).s(": TjMax ").temp(c.tj.mc).s(c.tj.from_msr ? " (MSR)" : (g_force_tjmax ? " (tjmax=)" : " (model)"));
    int32_t tt = 0;
    // Like Linux, the target is only meaningful with a TjMax from MSR_TEMPERATURE_TARGET.
    if (c.tj.from_msr && ttarget_supported(g_model) && get_ttarget(a, c.cpu, &tt) == 0) l.s(", target ").temp(tt);
    uint64_t v = 0;
    if (cpu::rdmsr(g_rt, c.cpu, c.pkg ? kMsrPkgThermStatus : kMsrThermStatus, &v) == 0) {
        const Status st = decode_status(c.tj.mc, v);
        l.s(", ").temp(st.temp_mc).s(st.valid ? "" : " (invalid)").s(st.crit_alarm ? " CRIT" : "");
    }
    cpu::log(g_rt, l);
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    cpu::init(g_rt);
    g_model = cpu::identify();
    const bool force = cpu::param(g_rt, "intel-temp.force", 0) != 0;
    g_force_tjmax = cpu::param(g_rt, "intel-temp.tjmax", 0);
    cpu::Line l;
    if (!has_dts(g_model) && !force) {
        l.s("[intel-temp] no digital thermal sensor (").s(g_model.vendor == cpu::Vendor::kIntel ? "CPUID.06H:EAX DTS clear" : "not an Intel CPU");
        cpu::log(g_rt, l.s("), no sensors"));
        cpu::exit(g_rt, 0);
    }

    usr::Vec<abi::CpuTopo> cpus;
    const bool ok = usr::read_topology(cpus, [](const char* path, usr::Vec<char>& one) {
        return usr::read_all(g_rt.ring, path, one);
    });
    cpu::Zones zones;
    if (!ok || !cpu::build_zones(cpus.data(), cpus.size(), usr::malloc, &zones)) {
        cpu::log(g_rt, l.s("[intel-temp] cannot read CPU topology"));
        cpu::exit(g_rt, 1);
    }

    g_access = access();
    const Access& a = g_access;
    const bool pkg = has_pts(g_model);
    Registry reg;
    uint32_t sensors = 0;
    for (uint32_t zi = 0; zi < zones.count; ++zi) {
        const cpu::Zone& tz = zones.zone[zi];
        auto* z = static_cast<Zone*>(usr::malloc(sizeof(Zone) + (tz.ncores + 1) * sizeof(Chan)));
        if (!z) break;
        *z = Zone{};
        z->ch = reinterpret_cast<Chan*>(z + 1);
        z->pkg_id = tz.logical_id;
        for (uint32_t k = 0; k <= tz.ncores; ++k) {
            if (k == 0 && !pkg) continue;
            Chan c{k == 0 ? tz.cpu : tz.cores[k - 1].cpu, k == 0, k == 0 ? 0u : tz.cores[k - 1].core_id, {}};
            uint64_t v = 0;
            const int32_t rc = cpu::rdmsr(g_rt, c.cpu, c.pkg ? kMsrPkgThermStatus : kMsrThermStatus, &v);
            if (rc != 0) {
                // Like Linux: a core whose status MSR is unreadable gets no sensor.
                cpu::log(g_rt, l.s("[intel-temp] cpu").u(c.cpu).s(": thermal status MSR not readable (").i(rc).s("), skipped"));
                continue;
            }
            c.tj = get_tjmax(g_model, a, c.cpu, g_force_tjmax);
            if (c.tj.msr_warn) cpu::log(g_rt, l.s("[intel-temp] cpu").u(c.cpu).s(": unable to read TjMax MSRs, assuming ").temp(c.tj.mc));
            if (c.tj.relative && z->nch == 0) cpu::log(g_rt, l.s("[intel-temp] using relative temperature scale"));
            z->ch[z->nch++] = c;
            log_chan(*z, c, a);
        }
        if (z->nch == 0) {
            usr::free(z);
            continue;
        }
        z->dev.ops = &kOps;
        z->dev.priv = z;
        set_name(z->dev.chip, sizeof(z->dev.chip), "intel-temp");
        set_name(z->dev.bus, sizeof(z->dev.bus), "isa");
        z->dev.addr = tz.logical_id;
        reg.add(z->dev);
        sensors += z->nch;
    }
    usr::free(zones.zone);
    l.s("[intel-temp] ").s(g_model.brand).s(": ").u(reg.size()).s(" package(s), ").u(sensors).s(" sensor(s)");
    cpu::log(g_rt, l);
    if (reg.size() == 0) cpu::exit(g_rt, 0);
    static constexpr char kPath[] = "/dev/hwmon/intel-temp";
    cpu::serve(g_rt, kPath, reg);
}
