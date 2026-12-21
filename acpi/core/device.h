// Devices of the ACPI namespace: identification, status and resources
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "acpi/core/aml.h"

namespace acpi {

inline constexpr uint32_t kStaPresent = 1u << 0, kStaWorking = 1u << 3;

using Text = usr::Vec<char>;

void add_text(Text& t, const char* s);
void add_path(Text& t, const Node* n); // "\_SB_.PCI0" without the padding of short names

// List brightness and hotkey interfaces without running any of the methods.
void display_methods(Text& t, const Aml& a, const Node* n);

// _STA, or present and working without it.
uint32_t status(Aml& a, Node* n);
// Adds an id ("PNP0C09") given as an EISA number or a string; false for other values.
bool add_id(Aml& a, Text& t, const Ptr& v);
// True when _HID or an entry of _CID is id.
bool has_id(Aml& a, Node* n, const char* id);
bool uuid(const char* text, uint8_t out[16]);

// Calls fn(Node*, status) for the present devices, processors and thermal zones, parents first.
template <class F> void each_device(Aml& a, Node* from, const F& fn) {
    for (Node* n = from->child; n; n = n->next) {
        const Type t = n->obj->type;
        if (t == Type::kMethod) continue;
        if (t != Type::kDevice && t != Type::kProcessor && t != Type::kThermal) {
            each_device(a, n, fn);
            continue;
        }
        const uint32_t s = status(a, n);
        if (s & kStaPresent) fn(n, s);
        if (s & (kStaPresent | kStaWorking)) each_device(a, n, fn);
    }
}

struct Resource {
    enum class Kind : uint8_t { kIrq, kDma, kIo, kMemory, kBus, kRegister, kGpio, kSerial } kind;
    bool producer = false;           // passed on to children, not used by the device
    bool level = false, low = false, shared = false, large = false; // interrupts, large: by the 32-bit descriptor
    uint8_t space = 0, width = 0, offset = 0, access = 0; // register
    uint64_t base = 0, len = 0;      // irq and dma: the line
    uint64_t translate = 0;          // add for the address on the CPU side
};

// Calls fn(const Resource&) for each entry of a resource template such as _CRS; false when it is malformed.
template <class F> bool each_resource(const uint8_t* p, size_t n, const F& fn);

} // namespace acpi

#include "acpi/core/resource_impl.h"
