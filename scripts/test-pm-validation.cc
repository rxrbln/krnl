// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Host test: c++ -std=c++20 -Iinclude -Iuser scripts/test-pm-validation.cc
#include "common/pm_validation.h"
#include <cassert>

int main() {
    auto run = [](int first, int repair, int next, int expected, int checks, int repairs) {
        int probes = 0, attempts = 0;
        const auto result = usr::validate_resume(
            [&] { return probes++ == 0 ? first : next; },
            [&] { ++attempts; return repair; });
        assert(result == expected && probes == checks && attempts == repairs);
    };
    using namespace abi;
    run(0, 0, 0, kPmVerified, 1, 0);
    run(kErrNotImpl, 0, 0, kErrNotImpl, 1, 0);
    run(kErrTimedOut, 0, 0, kErrTimedOut, 1, 0);
    run(kErrBusy, 0, 0, kErrBusy, 1, 0);
    run(kErrIo, 0, 0, kPmRecovered, 2, 1);
    run(kErrIo, 0, kErrIo, kErrIo, 2, 1);
    run(kErrIo, 0, kErrNotImpl, kErrIo, 2, 1);
    run(kErrIo, kErrNotImpl, 0, kErrIo, 1, 1);
    run(kErrIo, kErrTimedOut, 0, kErrTimedOut, 1, 1);
    run(1, 0, 0, kErrInval, 1, 0);
}
