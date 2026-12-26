// vrtl: Linux x86-64 and i386 user-space ABI (software RIR JIT + SVM/VT-x hardware VM)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "../linux_abi.h"
#include "machine.h"

#include <stdint.h>

namespace vrtl {

class LinuxUser final : public Firmware {
public:
    LinuxUser(Vm& vm, const char* sysroot = nullptr);

    static bool is_elf(const char* path, bool* is_64 = nullptr);

    bool start(Machine& machine, const char* path, int argc, char* const* argv, char* const* envp = nullptr);
    int exit_code() const { return _abi.exit_code(); }

    // Runs an x86-64 ELF natively in a krnl AMD SVM / Intel VT-x hardware VM (requires kVmCapLong64).
    static int run_hw(Vm& vm, const char* path, int argc, char* const* argv, char* const* envp = nullptr,
                      const char* sysroot = nullptr);

    // Firmware overrides
    void service(Machine&, abi::x86::VmRegs&) override {}
    void video_service(Machine&, abi::x86::VmRegs&, uint8_t) override {}
    void type(Machine&, uint8_t) override {}
    bool room(Machine&) const override { return false; }
    bool linux_user() const override { return true; }
    uint8_t* user_host_base() const override { return _abi.host_base(); }
    uint64_t user_arena_size() const override { return _abi.arena_size(); }
    bool user_syscall(Machine& machine, abi::x86::VmRegs& regs, bool mode64) override;
    bool user_segment(uint16_t sel, abi::x86::VmSeg& out) const override;

private:
    Vm& _vm;
    LinuxAbi _abi;
};

} // namespace vrtl
