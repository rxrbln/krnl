// vrtl: DOS: the country and its characters
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dos.h"
#include "dos_data.h"

#include "hw/x86_regs.h"
#include "libc/string.h"

namespace vrtl {

using namespace hw;

// Capital letters of code page 437 from 80h; the others have none
static constexpr uint8_t kCapitals[] = {0x80, 0x9A, 'E', 'A', 0x8E, 'A', 0x8F, 0x80, 'E', 'E', 'E', 'I', 'I', 'I', 0x8E, 0x8F, 0x90, 0x92, 0x92, 'O', 0x99, 'O', 'U', 'U', 'Y', 0x99, 0x9A,
                                 0x9B, 0x9C, 0x9D, 0x9E, 0x9F, 'A', 'I', 'O', 'U', 0xA5};

uint8_t capital(uint8_t c) { return c >= 'a' && c <= 'z' ? static_cast<uint8_t>(c - 32) : c >= 0x80 && c < 0x80 + sizeof(kCapitals) ? kCapitals[c - 0x80] : c; }

void Dos::install_country() {
    // United States: date order, currency, separators of thousands, decimals, date and time
    const uint8_t country[kCountryBytes] = {0, 0, '$', 0, 0, 0, 0, ',', 0, '.', 0, '-', 0, ':', 0, 0, 2, 0, 0, 0, 0, 0, ',', 0};
    _vm.put(linear(kDosData, kCountry), country);
    // The tables of INT 21h, AX=65xxh, each behind its length
    _vm.put(linear(kDosData, kUpper), static_cast<uint16_t>(128));
    _vm.put(linear(kDosData, kCollate), static_cast<uint16_t>(256));
    for (uint32_t c = 0; c < 256; ++c) {
        if (c >= 128) _vm.put(linear(kDosData, kUpper + 2u + c - 128u), capital(static_cast<uint8_t>(c)));
        _vm.put(linear(kDosData, kCollate + 2u + c), capital(static_cast<uint8_t>(c)));
    }
    const uint8_t name_chars[] = {22, 0, 1, 0, 0xFF, 0, 0, ' ', 2, 14, '.', '"', '/', '\\', '[', ']', ':', '|', '<', '>', '+', '=', ';', ','};
    _vm.put(linear(kDosData, kNameChars), name_chars);
    _vm.put(linear(kDosData, kNoLeadBytes), static_cast<uint32_t>(0));
}

// INT 21h, AH=65h
void Dos::national() {
    const uint32_t ds_dx = linear(_g->ds.selector, _g->rdx), to = linear(_g->es.selector, _g->rdi), room = static_cast<uint16_t>(_g->rcx);
    const uint8_t what = al();
    if (what == 0x20) return set_low(_g->rdx, capital(static_cast<uint8_t>(_g->rdx))), set_flag(kEflagsCf, false);
    if (what == 0x21 || what == 0x22) {
        const uint32_t n = what == 0x21 ? room : static_cast<uint32_t>(text(ds_dx).size());
        for (uint32_t i = 0; i < n; ++i) _vm.put(ds_dx + i, capital(_vm.get<uint8_t>(ds_dx + i)));
        return set_flag(kEflagsCf, false);
    }
    if (what == 0x23) {
        const uint8_t c = capital(static_cast<uint8_t>(_g->rdx));
        return result(c == 'Y' ? 1 : c == 'N' ? 0 : 2);
    }
    _vm.put(to, what);
    if (what == 1) { // the country with its number and code page
        constexpr abi::Le<uint16_t> kHead[] = {kCountryBytes + 4u, 1, 437};
        const uint32_t n = sizeof(kHead) + 1u + kCountryBytes;
        if (room < 5) return fail(kBadFunction);
        const uint8_t* const country = _vm.at(linear(kDosData, kCountry), kCountryBytes);
        if (!country) return fail(kDenied);
        uint8_t all[n];
        all[0] = what;
        memcpy(all + 1, kHead, sizeof(kHead));
        memcpy(all + 1 + sizeof(kHead), country, kCountryBytes);
        const uint32_t copy = room < n ? room : n;
        if (!_vm.copy_to(to, all, copy)) return fail(kDenied);
        set16(_g->rcx, copy);
        return set_flag(kEflagsCf, false);
    }
    const uint32_t table = what == 2 || what == 4 ? kUpper : what == 5 ? kNameChars : what == 6 ? kCollate : what == 7 ? kNoLeadBytes : 0;
    if (!table || room < 5) return fail(kBadFunction);
    const uint16_t at[2] = {static_cast<uint16_t>(table), kDosData};
    _vm.put(to + 1u, at);
    set16(_g->rcx, 5);
    set_flag(kEflagsCf, false);
}

} // namespace vrtl
