// Power State Coordination Interface: calls to the firmware of ARM machines and its CPU idle states
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "fdt_cpus.h"
#include "percpu.h"

namespace hal::psci {

inline constexpr uint64_t kVersion = 0x84000000u, kFeatures = 0x8400000Au;
inline constexpr uint64_t kSystemOff = 0x84000008u, kSystemReset = 0x84000009u;
inline constexpr uint64_t kCpuSuspend = 0xC4000001u, kCpuOn = 0xC4000003u;

inline constexpr uint64_t kCpuOff = 0x84000002u, kAffinityInfo = 0xC4000004u;

struct State {
    IdleState info;
    uint32_t param;
    bool power_down; // the CPU loses its registers
};

class Psci {
public:
    bool smc = false; // the firmware is called with SMC instead of HVC

    int64_t call(uint64_t function, uint64_t a = 0, uint64_t b = 0, uint64_t c = 0) const {
        register uint64_t x0 asm("x0") = function;
        register uint64_t x1 asm("x1") = a;
        register uint64_t x2 asm("x2") = b;
        register uint64_t x3 asm("x3") = c;
#define KRNL_PSCI_CLOBBERS "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory"
        if (smc) asm volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) : : KRNL_PSCI_CLOBBERS);
        else asm volatile("hvc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) : : KRNL_PSCI_CLOBBERS);
#undef KRNL_PSCI_CLOBBERS
        return static_cast<int64_t>(x0);
    }

    uint32_t count() const { return count_; }
    const State& operator[](uint32_t i) const { return states_[i]; }
    bool available() const { return available_; }

    void init(const fdt::FdtView& fdt, MemMap& map, uint64_t limit) {
        fdt.walk([&](const fdt::Node& n) {
            if (!n.has_compatible("arm,psci-1.0") && !n.has_compatible("arm,psci-0.2")) return;
            uint32_t len = 0;
            const auto* method = reinterpret_cast<const char*>(n.prop("method", &len));
            if (!method || len != 4 || method[3] != '\0') return;
            smc = fdt::detail::str_eq(method, "smc");
            available_ = smc || fdt::detail::str_eq(method, "hvc");
        });
        if (available_) find_states(fdt, map, limit);
    }

private:
    // States that every CPU lists, as tasks may idle anywhere. Those that stop the timer need an always-on one.
    void find_states(const fdt::FdtView& fdt, MemMap& map, uint64_t limit) {
        const bool v1 = static_cast<uint32_t>(call(kVersion)) >> 16 != 0;
        const int64_t features = v1 ? call(kFeatures, kCpuSuspend) : 0;
        if (features < 0) return;
        const uint32_t power_down = features & 2 ? 1u << 30 : 1u << 16; // format of the state parameter
        const uint32_t cpus = fdt::count_cpus(fdt);
        uint32_t nodes = 0;
        bool always_on = false;
        fdt.walk([&](const fdt::Node& n) {
            nodes += is_state(n) ? 1u : 0u;
            always_on |= n.has_compatible("arm,armv8-timer") && n.prop("always-on");
        });
        states_ = nodes ? static_cast<State*>(map.alloc((nodes + 1u) * sizeof(State), limit)) : nullptr;
        if (!states_) return;
        states_[count_++].info = IdleState{.name = "WFI", .latency_us = 1, .residency_us = 1, .watches = false};
        fdt.walk([&](const fdt::Node& n) {
            if (!is_state(n) || (n.prop("local-timer-stop") && !always_on) || users(fdt, n.phandle) != cpus) return;
            State s{};
            uint32_t len = 0;
            const uint8_t* name = n.prop("idle-state-name", &len);
            if (!name || !len || name[len - 1u]) name = reinterpret_cast<const uint8_t*>(n.name);
            for (uint32_t i = 0; i + 1u < sizeof(s.info.name) && name[i]; ++i) s.info.name[i] = static_cast<char>(name[i]);
            s.info.latency_us = n.prop_u32("wakeup-latency-us", n.prop_u32("entry-latency-us") + n.prop_u32("exit-latency-us"));
            s.info.residency_us = n.prop_u32("min-residency-us");
            s.param = n.prop_u32("arm,psci-suspend-param");
            s.power_down = (s.param & power_down) != 0;
            uint32_t at = count_++;
            for (; at > 1u && states_[at - 1u].info.residency_us > s.info.residency_us; --at) states_[at] = states_[at - 1u];
            states_[at] = s;
        });
    }

    static bool is_state(const fdt::Node& n) {
        return n.has_compatible("arm,idle-state") && n.is_okay() && n.phandle && n.prop("arm,psci-suspend-param");
    }

    static uint32_t users(const fdt::FdtView& fdt, uint32_t phandle) {
        uint32_t found = 0;
        fdt.walk([&](const fdt::Node& n) {
            uint32_t len = 0;
            const uint8_t* list = fdt::is_cpu_node(n) && n.is_okay() ? n.prop("cpu-idle-states", &len) : nullptr;
            for (uint32_t i = 0; list && i + 4u <= len; i += 4u) {
                if (abi::rd_be32(list + i) != phandle) continue;
                ++found;
                break;
            }
        });
        return found;
    }

    State* states_ = nullptr;
    uint32_t count_ = 0;
    bool available_ = false;
};

} // namespace hal::psci
