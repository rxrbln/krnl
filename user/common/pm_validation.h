// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "abi/pci.h"
#include "abi/ring.h"

namespace usr {

// Only an explicit device I/O failure permits recovery. A successful repair
// is provisional until the same check passes. Never loop or retry a timeout.
template <class Check, class Repair>
int32_t validate_resume(Check check, Repair repair) {
    const int32_t first = check();
    if (first == abi::kErrOk) return abi::kPmVerified;
    if (first != abi::kErrIo) return first < 0 ? first : abi::kErrInval;
    const int32_t rc = repair();
    if (rc != abi::kErrOk) return rc < 0 && rc != abi::kErrNotImpl ? rc : first;
    const int32_t again = check();
    if (again == abi::kErrOk) return abi::kPmRecovered;
    return again < 0 && again != abi::kErrNotImpl ? again : first;
}

} // namespace usr
