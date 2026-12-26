// The USB sources with their system calls in the test
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#define KRNL_HOST_TEST
#include "common/ring_client.h"
namespace usr {
int32_t host_ring_call(abi::IoRing& ring, const abi::Sqe& sqe);
}
#define ring_call host_ring_call
