// vrtl: virtual IA-64 IOSAPIC implementation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "iosapic.h"

namespace vrtl::ia64 {

Iosapic::Iosapic() {
    for (uint32_t i = 0; i < kPins; ++i) _redtbl[i] = 1ULL << 16; // masked
}

uint32_t Iosapic::read(uint64_t offset) const {
    if (offset == 0x00u) return _regsel;
    if (offset == 0x10u) {
        if (_regsel == 0x00u) return 0u;
        if (_regsel == 0x01u) return ((kPins - 1u) << 16) | 0x20u;
        if (_regsel >= 0x10u && _regsel < 0x10u + kPins * 2u) {
            const uint32_t pin = (_regsel - 0x10u) >> 1;
            return (_regsel & 1u) ? static_cast<uint32_t>(_redtbl[pin] >> 32)
                                  : static_cast<uint32_t>(_redtbl[pin]);
        }
    }
    return 0u;
}

Iosapic::Delivery Iosapic::write(uint64_t offset, uint32_t val) {
    Delivery d{};
    if (offset == 0x00u) {
        _regsel = val & 0xFFu;
        return d;
    }
    if (offset == 0x10u && _regsel >= 0x10u && _regsel < 0x10u + kPins * 2u) {
        const uint32_t pin = (_regsel - 0x10u) >> 1;
        if (_regsel & 1u) _redtbl[pin] = (_redtbl[pin] & 0xFFFFFFFFULL) | (static_cast<uint64_t>(val) << 32);
        else _redtbl[pin] = (_redtbl[pin] & ~0xFFFFFFFFULL) | val;
        if ((_level & (1u << pin)) && (_redtbl[pin] & (1ULL << 16)) == 0 && (_irr & (1u << pin)) == 0) {
            if (_redtbl[pin] & (1ULL << 15)) _irr |= (1u << pin);
            d.fire = true;
            d.dest_vcpu = static_cast<uint32_t>((_redtbl[pin] >> 56) & 0xFFu);
            d.vector = static_cast<uint8_t>(_redtbl[pin] & 0xFFu);
        }
        return d;
    }
    if (offset == 0x40u) {
        const uint8_t vec = static_cast<uint8_t>(val & 0xFFu);
        for (uint32_t i = 0; i < kPins; ++i) {
            if ((_redtbl[i] & 0xFFu) == vec) {
                _irr &= ~(1u << i);
                if ((_level & (1u << i)) && (_redtbl[i] & (1ULL << 16)) == 0 && (_redtbl[i] & (1ULL << 15))) {
                    _irr |= (1u << i);
                    d.fire = true;
                    d.dest_vcpu = static_cast<uint32_t>((_redtbl[i] >> 56) & 0xFFu);
                    d.vector = vec;
                }
            }
        }
    }
    return d;
}

Iosapic::Delivery Iosapic::set_level(uint32_t pin, bool level) {
    Delivery d{};
    if (pin >= kPins) return d;
    const uint32_t bit = 1u << pin;
    const bool prev = (_level & bit) != 0;
    if (level) _level |= bit;
    else _level &= ~bit;
    const uint64_t rte = _redtbl[pin];
    if ((rte & (1ULL << 16)) != 0) return d;
    const bool lvl_trig = (rte & (1ULL << 15)) != 0;
    if (lvl_trig) {
        if (level && (_irr & bit) == 0) {
            _irr |= bit;
            d.fire = true;
            d.dest_vcpu = static_cast<uint32_t>((rte >> 56) & 0xFFu);
            d.vector = static_cast<uint8_t>(rte & 0xFFu);
        }
    } else if (level && !prev) {
        d.fire = true;
        d.dest_vcpu = static_cast<uint32_t>((rte >> 56) & 0xFFu);
        d.vector = static_cast<uint8_t>(rte & 0xFFu);
    }
    return d;
}

} // namespace vrtl::ia64
