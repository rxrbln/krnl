// /dev/snd/opl3: each open has an FM chip of its own, the first one the real chip if there is one
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snd-srv/fm.h"

namespace snd {

// --- One chip ---

void FmVoice::set(uint32_t bank, uint8_t reg, uint8_t value) {
    if (!chip) _synth.write(bank, reg, value);
    else if (!bank || chip->is_opl3) chip->write_reg(chip, static_cast<uint8_t>(bank), reg, value);
}

bool FmVoice::write(const abi::OplWrite* w, size_t n) {
    if (!chip) return add(w, n);
    for (size_t i = 0; i < n; ++i)
        if (w[i].bank < 2u) set(w[i].bank, w[i].reg, w[i].value); // the real one has its own mixer
    return true;
}

void FmVoice::take(const abi::OplWrite& w) {
    if (w.bank == abi::kOplLevel) _level[0] = w.reg, _level[1] = w.value;
    else _synth.write(w.bank, w.reg, w.value);
}

void FmVoice::make(int16_t* out, size_t frames) {
    _synth.render(out, frames);
    if (_level[0] == 255u && _level[1] == 255u) return;
    const int32_t g0 = static_cast<int32_t>(_level[0] * 257u), g1 = static_cast<int32_t>(_level[1] * 257u);
    for (size_t i = 0; i < frames * 2u; i += 2u) {
        out[i] = static_cast<int16_t>((static_cast<int32_t>(out[i]) * g0) >> 16);
        out[i + 1u] = static_cast<int16_t>((static_cast<int32_t>(out[i + 1u]) * g1) >> 16);
    }
}

void FmVoice::reset() {
    drop();
    if (!chip) {
        _synth = Opl3Synth{};
        return;
    }
    set(1, 0x05, 1);
    for (uint32_t bank = 0; bank < 2u; ++bank)
        for (uint32_t reg = 0x20; reg < 0xF6u; ++reg) set(bank, static_cast<uint8_t>(reg), 0);
    set(1, 0x04, 0), set(1, 0x05, 0); // an OPL2 until software sets the NEW bit
    set(0, 0x01, 0x20);               // whose operators can have other waves than a sine
    set(0, 0x04, 0x60), set(0, 0x04, 0x80);
}

// An electric piano of two operators
void FmVoice::note(uint32_t channel, uint32_t hz, bool on) {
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
    while ((fnum = static_cast<uint32_t>((uint64_t{hz} << (20u - block)) / Opl3Synth::kRate)) > 1023u && block < 7u) ++block;
    if (fnum > 1023u) fnum = 1023u;
    put(0xA0u + local, fnum & 0xFFu), put(0xB0u + local, 0x20u | block << 2 | fnum >> 8);
}

// --- All ---

FmVoice* Fm::find(uint32_t id) const {
    for (FmVoice* v : _voices)
        if (v->id == id) return v;
    return nullptr;
}

int32_t Fm::open() {
    bool taken = false;
    for (const FmVoice* v : _voices) taken |= v->chip != nullptr;
    const bool real = _chip && !taken && (_chip->is_opl3 || !_card); // rather an emulated OPL3 than a real OPL2
    if (!real && !_card) return abi::kErrBusy;
    FmVoice* const v = usr::make<FmVoice>();
    if (!v || !_voices.push(v)) {
        if (v) usr::destroy(v);
        return abi::kErrNoMem;
    }
    v->id = _last_id = _last_id < INT32_MAX ? _last_id + 1u : 1u;
    v->chip = real ? _chip : nullptr;
    v->reset();
    return static_cast<int32_t>(v->id);
}

void Fm::close(abi::IoRing& /*ring*/, uint32_t id) {
    for (size_t i = 0; i < _voices.size(); ++i) {
        FmVoice* const v = _voices[i];
        if (v->id != id) continue;
        if (v->chip) v->reset();
        else _card->leave(*v);
        usr::destroy(v);
        _voices[i] = _voices.back(), _voices.pop();
        return;
    }
}

int32_t Fm::write(abi::IoRing& ring, uint32_t id, const char* p, size_t n) {
    FmVoice* const v = find(id);
    if (!v || !n) return abi::kErrInval;
    if (static_cast<uint8_t>(p[0]) <= abi::kOplLevel) {
        if (n % sizeof(abi::OplWrite)) return abi::kErrInval;
        const size_t count = n / sizeof(abi::OplWrite);
        if (count <= 64u) {
            abi::OplWrite w[64];
            __builtin_memcpy(w, p, n);
            if (!v->write(w, count)) return abi::kErrNoMem;
        } else {
            usr::Vec<abi::OplWrite> w;
            if (!w.resize(count)) return abi::kErrNoMem;
            __builtin_memcpy(w.data(), p, n);
            if (!v->write(w.data(), w.size())) return abi::kErrNoMem;
        }
    } else {
        constexpr size_t kNumbers = 3;
        uint32_t number[kNumbers]{};
        size_t at = 0, found = 0;
        while (at < n && p[at] >= 'a' && p[at] <= 'z') ++at;
        const auto is = [&](const char* word) { return at == usr::cstr_len(word) && !__builtin_memcmp(p, word, at); };
        const bool reset = is("reset"), reg = is("reg"), note = is("note");
        for (; found < kNumbers; ++found) {
            while (at < n && p[at] == ' ') ++at;
            const size_t first = at;
            for (; at < n && p[at] >= '0' && p[at] <= '9'; ++at) number[found] = number[found] * 10u + static_cast<uint32_t>(p[at] - '0');
            if (at == first) break;
        }
        if (reset) v->reset();
        else if (reg && found == kNumbers && number[0] < 2u && number[1] < 256u && number[2] < 256u) v->set(number[0], static_cast<uint8_t>(number[1]), static_cast<uint8_t>(number[2]));
        else if (note && found == kNumbers) v->note(number[0], number[1], number[2] != 0);
        else return abi::kErrInval;
    }
    if (!v->chip && !v->playing && !_card->mix_in(ring, *v)) return abi::kErrIo;
    return static_cast<int32_t>(n);
}

size_t Fm::status(uint32_t id, char* out, size_t room) const {
    const FmVoice* const v = find(id);
    if (v && v->chip) return usr::fmt_buf(out, room, "chip=%s io=0x%x open=%u\n", v->chip->name, static_cast<unsigned>(v->chip->io_base), static_cast<unsigned>(_voices.size()));
    return usr::fmt_buf(out, room, "chip=emulated-opl3 open=%u\n", static_cast<unsigned>(_voices.size()));
}

} // namespace snd
