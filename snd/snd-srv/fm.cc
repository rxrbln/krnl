// /dev/snd/opl3: serves a real hardware ISA OPL2/OPL3 chip when present
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snd-srv/fm.h"

#include "common/ring_client.h"

namespace snd {

namespace {
constexpr uint32_t kOplRate = 49716; // 14.31818 MHz / 288
} // namespace

void Fm::set(uint32_t bank, uint8_t reg, uint8_t value) {
    if (_chip && (!bank || _chip->is_opl3)) _chip->write_reg(_chip, static_cast<uint8_t>(bank), reg, value);
}

void Fm::reset() {
    if (!_chip) return;
    set(1, 0x05, 1);
    for (uint32_t bank = 0; bank < 2u; ++bank)
        for (uint32_t reg = 0x20; reg < 0xF6u; ++reg) set(bank, static_cast<uint8_t>(reg), 0);
    set(1, 0x04, 0), set(1, 0x05, 0); // an OPL2 until software sets the NEW bit
    set(0, 0x01, 0x20);               // whose operators can have other waves than a sine
    set(0, 0x04, 0x60), set(0, 0x04, 0x80);
}

// An electric piano of two operators
void Fm::note(uint32_t channel, uint32_t hz, bool on) {
    constexpr uint32_t kBankChannels = 9;
    channel %= 2u * kBankChannels;
    const uint32_t bank = channel / kBankChannels, local = channel % kBankChannels, slot = local / 3u * 8u + local % 3u;
    const auto put = [&](uint32_t reg, uint32_t v) { set(bank, static_cast<uint8_t>(reg), static_cast<uint8_t>(v)); };
    if (!on || !hz) return put(0xB0u + local, 0);
    if (bank) set(1, 0x05, 1);
    constexpr uint8_t kPatch[5][3] = {{0x20, 0x01, 0x01}, {0x40, 0x10, 0x00}, {0x60, 0xF0, 0xF2}, {0x80, 0x77, 0x77}, {0xE0, 0x00, 0x00}}; // register, modulator, carrier
    for (const auto& r : kPatch) put(r[0] + slot, r[1]), put(r[0] + slot + 3u, r[2]);
    put(0xC0u + local, 0x30);
    uint32_t block = 0, fnum = 0;
    while ((fnum = static_cast<uint32_t>((uint64_t{hz} << (20u - block)) / kOplRate)) > 1023u && block < 7u) ++block;
    if (fnum > 1023u) fnum = 1023u;
    put(0xA0u + local, fnum & 0xFFu), put(0xB0u + local, 0x20u | block << 2 | fnum >> 8);
}

int32_t Fm::open() {
    if (!_chip || _open_id) return abi::kErrBusy;
    _open_id = _last_id = _last_id < INT32_MAX ? _last_id + 1u : 1u;
    reset();
    return static_cast<int32_t>(_open_id);
}

void Fm::close(uint32_t id) {
    if (!_open_id || _open_id != id) return;
    reset();
    _open_id = 0;
}

int32_t Fm::write(uint32_t id, const char* p, size_t n) {
    if (!_chip || !_open_id || _open_id != id || !n) return abi::kErrInval;
    if (static_cast<uint8_t>(p[0]) <= abi::kOplLevel) {
        if (n % sizeof(abi::OplWrite)) return abi::kErrInval;
        const size_t total = n / sizeof(abi::OplWrite);
        for (size_t done = 0; done < total;) {
            abi::OplWrite w[64];
            const size_t chunk = total - done < 64u ? total - done : 64u;
            __builtin_memcpy(w, p + done * sizeof(abi::OplWrite), chunk * sizeof(abi::OplWrite));
            for (size_t i = 0; i < chunk; ++i)
                if (w[i].bank < 2u) set(w[i].bank, w[i].reg, w[i].value); // the real one has its own mixer
            done += chunk;
        }
        return static_cast<int32_t>(n);
    }
    constexpr size_t kNumbers = 3;
    uint32_t number[kNumbers]{};
    size_t at = 0, found = 0;
    while (at < n && p[at] >= 'a' && p[at] <= 'z') ++at;
    const auto is = [&](const char* word) { return at == usr::cstr_len(word) && !__builtin_memcmp(p, word, at); };
    const bool do_reset = is("reset"), do_reg = is("reg"), do_note = is("note");
    for (; found < kNumbers; ++found) {
        while (at < n && p[at] == ' ') ++at;
        const size_t first = at;
        for (; at < n && p[at] >= '0' && p[at] <= '9'; ++at) number[found] = number[found] * 10u + static_cast<uint32_t>(p[at] - '0');
        if (at == first) break;
    }
    if (do_reset) reset();
    else if (do_reg && found == kNumbers && number[0] < 2u && number[1] < 256u && number[2] < 256u) set(number[0], static_cast<uint8_t>(number[1]), static_cast<uint8_t>(number[2]));
    else if (do_note && found == kNumbers) note(number[0], number[1], number[2] != 0);
    else return abi::kErrInval;
    return static_cast<int32_t>(n);
}

size_t Fm::status(uint32_t /*id*/, char* out, size_t room) const {
    if (!_chip) return 0;
    return usr::fmt_buf(out, room, "chip=%s io=0x%x open=%u\n", _chip->name, static_cast<unsigned>(_chip->io_base), _open_id ? 1u : 0u);
}

} // namespace snd
