// vrtl: the Supervisor Binary Interface for the guest (SBI specification 1.0)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hart.h"
#include "machine.h"

#include "hw/riscv_sbi.h"

namespace vrtl::riscv {

using namespace hw::sbi;

// The harts of a mask from hart `base` on, or all with a base of -1
template <class F> void Hart::each_hart(uint64_t mask, uint64_t base, F f) {
    for (uint32_t i = 0; i < _machine.harts(); ++i)
        if (base == ~uint64_t{0} || (i >= base && i - base < 64 && (mask >> (i - base) & 1u))) f(_machine.hart(i));
}

void Hart::sbi(abi::VmRun& r) {
    constexpr uint64_t kImplementation = 0x7672746C; // "vrtl": none of the registered ones
    const uint64_t extension = r.a[7], function = r.a[6];
    int64_t error = kOk;
    uint64_t value = 0;
    auto set_timer = [&](uint64_t at) {
        _timer = at;
        r.flags |= abi::kVmRunIrqs;
        r.irq_clear |= abi::kVmIrqTimer;
    };
    r.flags |= abi::kVmRunGprs;
    switch (extension) {
    case kLegacySetTimer:
        set_timer(r.a[0]);
        r.a[0] = 0;
        return;
    case kLegacyPutChar: {
        const uint8_t c = static_cast<uint8_t>(r.a[0]);
        _machine.console_write(&c, 1);
        r.a[0] = 0;
        return;
    }
    case kLegacyGetChar: // the UART has the input
        r.a[0] = ~uint64_t{0};
        return;
    case kLegacyShutdown:
        return _machine.stop(Stop::kPowerOff);
    case kExtBase:
        if (function == kBaseSpecVersion) value = kSpecVersion1;
        else if (function == kBaseImplId) value = kImplementation;
        else if (function == kBaseProbe) value = r.a[0] == kExtBase || r.a[0] == kExtTime || r.a[0] == kExtIpi || r.a[0] == kExtRfence || r.a[0] == kExtHsm || r.a[0] == kExtReset || r.a[0] == kExtConsole;
        else if (function > kBaseImp) error = kErrNotSupported;
        break;
    case kExtTime:
        if (function == 0) set_timer(r.a[0]);
        else error = kErrNotSupported;
        break;
    case kExtIpi:
        if (function == 0) each_hart(r.a[0], r.a[1], [](Hart& h) { h.send_soft(); });
        else error = kErrNotSupported;
        break;
    case kExtRfence: // kick all target harts in parallel, then wait for all to acknowledge
        if (function > kRfenceLast) {
            error = kErrNotSupported;
        } else {
            struct Pending { Hart* h; uint32_t want; };
            Pending targets[64];
            uint32_t nt = 0;
            each_hart(r.a[0], r.a[1], [&](Hart& h) {
                if (nt < 64u) targets[nt++] = {&h, h.begin_fence(*this)};
                else h.fence(*this);
            });
            for (uint32_t i = 0; i < nt; ++i) targets[i].h->wait_fence(targets[i].want, *this);
        }
        break;
    case kExtHsm:
        if (function == kHsmStart) {
            if (r.a[0] >= _machine.harts()) error = kErrInvalidParam;
            else if (!_machine.hart(static_cast<uint32_t>(r.a[0])).power_on(r.a[1], r.a[2])) error = kErrAlreadyAvailable;
        } else if (function == kHsmStop) {
            __atomic_store_n(&_running, false, __ATOMIC_SEQ_CST);
        } else if (function == kHsmStatus) {
            if (r.a[0] >= _machine.harts()) error = kErrInvalidParam;
            else value = _machine.hart(static_cast<uint32_t>(r.a[0])).running() ? kHsmStarted : kHsmStopped;
        } else {
            error = kErrNotSupported;
        }
        break;
    case kExtReset:
        if (function != 0) error = kErrNotSupported;
        else return _machine.stop(r.a[0] == kResetShutdown ? Stop::kPowerOff : Stop::kReset);
        break;
    case kExtConsole:
        if (function == kConsoleWrite) {
            const uint8_t* const p = r.a[2] ? nullptr : _vm.at(r.a[1], r.a[0]);
            if (!p) error = kErrInvalidParam;
            else _machine.console_write(p, static_cast<size_t>(value = r.a[0]));
        } else if (function == kConsoleWriteByte) {
            const uint8_t c = static_cast<uint8_t>(r.a[0]);
            _machine.console_write(&c, 1);
        } else if (function != kConsoleRead) { // which reads nothing: the UART has the input
            error = kErrNotSupported;
        }
        break;
    default:
        error = kErrNotSupported;
    }
    r.a[0] = static_cast<uint64_t>(error), r.a[1] = value;
}

} // namespace vrtl::riscv
