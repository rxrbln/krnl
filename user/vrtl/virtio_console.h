// vrtl: VirtIO Console PCI device (hvc0) bridged to the host Console
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "console.h"
#include "virtio.h"

namespace vrtl {

class VirtioConsole : public VirtioDevice {
public:
    VirtioConsole(Vm& vm, Console& console);
    ~VirtioConsole() override = default;

    // Called from console/host input loop to deliver typed bytes into RX queue 0.
    bool push_input(const uint8_t* p, size_t n);

private:
    enum Queue : uint32_t { kRx, kTx };

    void notify(uint32_t queue) override;
    void reset() override {}
    const uint8_t* config(size_t& size) const override;
    void drain_tx();

    Console& _console;
    struct [[gnu::packed]] Config {
        uint16_t cols = 80, rows = 25;
        uint32_t max_nr_ports = 1;
    } _cfg{};
};

} // namespace vrtl
