// HP PA-RISC: how a program tells the kernel of an operation that must not be interrupted
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

// The CPU has no compare and exchange. While r29 holds this value plus a length below 64, the instructions from the address in r31
// on, that many bytes, start again when anything comes between them: the last one is the store.
#define KRNL_HPPA_RESTART 0x4b520000
