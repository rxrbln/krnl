// ACPI access: physical windows for the ACPI service, its files below /acpi and the encoding of AML values
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

// kDevMap op_flags, requires kCapSuper: maps device or firmware memory uncached.
// The video BIOS of a PC, 0xC0000 to 0xDFFFF, needs only kCapConsole.
// aux[0] = physical address, aux[1] = bytes, addr/len = uint64_t address in the caller's space.
// kErrPerm for memory that the kernel manages.
inline constexpr uint32_t kDevMapPhys = 13;

// /acpi/devices    one line per present device: "path\thid=.. cid=..,.. uid=.. adr=0x.. sta=0x.."
// /acpi/namespace  every object: "path type"
// /acpi/tables/    the raw tables, named by signature and, when there are more, a number
// /acpi/event      reads wait for the next "path value" line of a Notify, or "button/power 0x80", "button/sleep 0x80"
// /acpi/eval       a write runs a method or reads an object, the following reads return its value. Superuser only.
// /acpi/ec         registers of the embedded controller at their offset. A write holds pairs of register and value;
//                  nothing else accesses the controller between them. Superuser only, absent without a controller.
//
// A request is its length in 4 bytes (this field included), the object path with a 0, and the argument values.
// Values are little endian: a type byte (the ObjectType numbers of ACPI), then
//   integer: 8 bytes    string, buffer, reference (a path): 4 bytes length, data
//   package: 4 bytes count, the elements    nothing or uninitialized: no data
enum AcpiType : uint8_t { kAcpiNone = 0, kAcpiInt = 1, kAcpiString = 2, kAcpiBuffer = 3, kAcpiPackage = 4, kAcpiRef = 20 };

inline constexpr uint32_t kAcpiRequestMax = 1u << 16;
inline constexpr uint32_t kAcpiEcBytes = 256;

} // namespace abi
