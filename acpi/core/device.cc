// Devices of the ACPI namespace: identification and status
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "acpi/core/device.h"
#include "acpi/core/aml_util.h"

namespace acpi {

void add_text(Text& t, const char* s) {
    while (*s) t.push(*s++);
}

void display_methods(Text& t, const Aml& a, const Node* n) {
    // Standard video extensions and the Eee PC hotkey device.
    static constexpr const char* names[] = {"_BCL", "_BCM", "_BQC", "_DOS", "PBLG", "PBLS"};
    for (const char* name : names) {
        const Node* const m = a.child(n, name);
        if (!m || m->obj->type != Type::kMethod) continue;
        if (t.size()) t.push(' ');
        add_text(t, name);
    }
}

void add_path(Text& t, const Node* n) {
    if (!n->parent) return (void)t.push('\\');
    if (n->parent->parent) {
        add_path(t, n->parent);
        t.push('.');
    } else {
        t.push('\\');
    }
    uint32_t len = 4;
    while (len > 1 && (n->name >> (8 * (len - 1)) & 0xFF) == '_') --len;
    for (uint32_t i = 0; i < len; ++i) t.push(static_cast<char>(n->name >> (8 * i)));
}

uint32_t status(Aml& a, Node* n) {
    uint64_t v = 0;
    Node* const sta = a.child(n, "_STA");
    return sta && a.eval_int(sta, &v) ? static_cast<uint32_t>(v) : 0xF;
}

bool add_id(Aml&, Text& t, const Ptr& v) {
    if (!v) return false;
    if (v->type == Type::kStr) {
        for (const uint8_t b : v->bytes) t.push(b > ' ' && b < 127 ? static_cast<char>(b) : '?');
        return !v->bytes.empty();
    }
    if (v->type != Type::kInt) return false;
    const uint32_t id = __builtin_bswap32(static_cast<uint32_t>(v->num)); // three letters, four hex digits
    for (int s = 26; s >= 16; s -= 5) t.push(static_cast<char>('@' + (id >> s & 31)));
    for (int s = 12; s >= 0; s -= 4) t.push("0123456789ABCDEF"[id >> s & 15]);
    return true;
}

bool has_id(Aml& a, Node* n, const char* id) {
    const auto is = [&](const Ptr& v) {
        Text t;
        if (!add_id(a, t, v)) return false;
        size_t i = 0;
        while (i < t.size() && id[i] && t[i] == id[i]) ++i;
        return i == t.size() && !id[i];
    };
    Node* const hid = a.child(n, "_HID");
    Node* const cid = a.child(n, "_CID");
    if (hid && is(a.eval(hid))) return true;
    const Ptr v = cid ? a.eval(cid) : Ptr();
    if (!v || v->type != Type::kPkg) return is(v);
    for (Obj* o : v->items) {
        ++o->refs;
        if (is(a.value(Ptr(o)))) return true;
    }
    return false;
}

// The byte order of the ToUUID macro.
bool uuid(const char* s, uint8_t out[16]) {
    static constexpr uint8_t kAt[16] = {3, 2, 1, 0, 5, 4, 7, 6, 8, 9, 10, 11, 12, 13, 14, 15};
    for (uint32_t i = 0; i < 16; ++i) {
        if (*s == '-') ++s;
        const int hi = digit(static_cast<uint8_t>(s[0])), lo = hi < 0 ? -1 : digit(static_cast<uint8_t>(s[1]));
        if (lo < 0) return false;
        out[kAt[i]] = static_cast<uint8_t>(hi << 4 | lo);
        s += 2;
    }
    return !*s;
}

} // namespace acpi
