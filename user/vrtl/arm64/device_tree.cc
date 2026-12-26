// vrtl: the device tree of the AArch64 machine
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "machine.h"

#include "hw/arm_el2.h"

namespace vrtl::arm64 {

namespace {

constexpr uint32_t kUartClock = 1'843'200; // the 16550's usual crystal

} // namespace

std::vector<uint8_t> Machine::device_tree(const char* cmdline, const Image& initrd) const {
    using namespace hw::gic;
    constexpr uint32_t kGicHandle = 1;
    const auto high = FdtWriter::high, low = FdtWriter::low;
    const std::string serial = FdtWriter::node("serial", kUart);
    FdtWriter t;
    t.begin("");
    t.property("#address-cells", {2});
    t.property("#size-cells", {2});
    t.property("compatible", "vrtl,arm64");
    t.property("model", "vrtl");
    t.property("interrupt-parent", {kGicHandle});

    describe_boot(t, cmdline, "/" + serial, initrd);

    t.begin("cpus");
    t.property("#address-cells", {1});
    t.property("#size-cells", {0});
    for (uint32_t i = 0; i < cpus(); ++i) {
        t.begin(FdtWriter::node("cpu", i));
        t.property("device_type", "cpu");
        t.property("compatible", "arm,armv8");
        t.property("reg", {static_cast<uint32_t>(abi::vm_gic_affinity(i))});
        t.property("enable-method", "psci");
        t.end();
    }
    t.end();

    static constexpr char kPsciNames[] = "arm,psci-1.0\0arm,psci-0.2";
    t.begin("psci");
    t.bytes("compatible", kPsciNames, sizeof(kPsciNames));
    t.property("method", "hvc");
    t.end();

    // A GICv2 names the CPUs of a private interrupt
    const uint32_t each = kFdtLevelHigh | (gic_v3() ? 0 : ((1u << cpus()) - 1u) << kFdtPpiCpusShift);
    std::vector<uint32_t> timers;
    // In the order of the binding: secure physical, physical, virtual, hypervisor
    for (const uint32_t ppi : {hw::arm::kSecureTimerPpi, hw::arm::kPhysicalTimerPpi, hw::arm::kVirtualTimerPpi, hw::arm::kHypervisorTimerPpi})
        timers.insert(timers.end(), {kFdtPpi, ppi - kSgis, each});
    t.begin("timer");
    t.property("compatible", "arm,armv8-timer");
    t.property("interrupts", timers.data(), timers.size());
    t.end();

    static constexpr char kGicNames[] = "arm,gic-400\0arm,cortex-a15-gic";
    t.begin(FdtWriter::node("interrupt-controller", kGicDistributor));
    if (gic_v3()) {
        t.property("compatible", "arm,gic-v3");
        t.property("reg", {high(kGicDistributor), low(kGicDistributor), 0, kDEndV3, high(kGicRedistributors), low(kGicRedistributors), 0, cpus() * kREnd});
    } else {
        t.bytes("compatible", kGicNames, sizeof(kGicNames));
        t.property("reg", {high(kGicDistributor), low(kGicDistributor), 0, kDEnd, high(kGicCpu), low(kGicCpu), 0, kCEnd});
    }
    t.property("#interrupt-cells", {3});
    t.property("#address-cells", {0});
    t.property("interrupt-controller");
    t.property("phandle", {kGicHandle});
    t.end();

    t.begin(serial);
    t.property("compatible", "ns16550a");
    t.property("reg", {high(kUart), low(kUart), 0, static_cast<uint32_t>(kUartBytes)});
    t.property("clock-frequency", {kUartClock});
    t.property("interrupts", {kFdtSpi, kUartIrq - kPrivate, kFdtLevelHigh});
    t.end();

    constexpr uint32_t kApbClk = 2;
    t.begin("apb-pclk");
    t.property("compatible", "fixed-clock");
    t.property("#clock-cells", {0});
    t.property("clock-frequency", {24'000'000u});
    t.property("clock-output-names", "clk24mhz");
    t.property("phandle", {kApbClk});
    t.end();

    static constexpr char kRtcCompat[] = "arm,pl031\0arm,primecell";
    t.begin(FdtWriter::node("pl031", kRtc));
    t.bytes("compatible", kRtcCompat, sizeof(kRtcCompat));
    t.property("reg", {high(kRtc), low(kRtc), 0, static_cast<uint32_t>(kRtcBytes)});
    t.property("clocks", {kApbClk});
    t.property("clock-names", "apb_pclk");
    t.end();

    describe_pci(t, kEcam, kPorts, [](std::vector<uint32_t>& map, uint32_t irq) { map.insert(map.end(), {kGicHandle, kFdtSpi, irq - kPrivate, kFdtLevelHigh}); });

    t.end();
    return t.finish();
}

} // namespace vrtl::arm64
