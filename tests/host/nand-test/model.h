// Models of a raw NAND chip and of the NEMC and BCH engine of the JZ4780, behind the register accesses of the driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <cstdint>
#include <cstring>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "bch.h"

namespace model {

struct Flip { uint32_t bit; uint32_t good_mode; }; // reads wrong, except in this read mode if it is not 0

// Takes command, address and data cycles, and notes what breaks the protocol in `fault`.
class Chip {
public:
    uint32_t page_bytes = 8192, oob_bytes = 448, pages_per_block = 256, blocks = 4096;
    std::vector<uint8_t> id, onfi_id, jedec_id, parameters, jedec_parameters;
    std::map<uint32_t, std::vector<uint8_t>> array; // pages that are not erased
    std::map<uint32_t, std::vector<Flip>> flips;
    std::map<uint32_t, bool> worn; // blocks that fail to program and erase
    std::string fault;
    uint32_t programs = 0, erases = 0, refused = 0, reads = 0, mode = 0;
    int32_t cut = -1; // programs and erases until the power goes in the middle of one; -1: it stays
    bool wp_high = false, dead = false, stuck = false;
    bool own_ecc = false, own_ecc_stays = false; // of the chip itself
    uint64_t now = 0, wp_at = 0; // ns

    uint32_t raw() const { return page_bytes + oob_bytes; }
    std::vector<uint8_t>& page(uint32_t p) {
        auto& v = array[p];
        if (v.empty()) v.assign(raw(), 0xFF);
        return v;
    }
    void check(bool ok, const char* what) { if (!ok && fault.empty()) fault = what; }
    bool ready() const { return now >= _busy_until && !stuck; }

    void command(uint8_t c) {
        if (dead) return;
        check(ready() || c == 0x70 || c == 0xFF, "command while busy");
        check(now >= wp_at + 100u || !wp_at, "command too soon after WP#");
        if (c != 0x70) _addresses.clear();
        const uint8_t before = _command;
        _last = now;
        switch (c) {
        case 0xFF: _command = c, mode = 0, busy(5000); _out.clear(); break;
        case 0x70: _status_mode = true; return;
        case 0x90: case 0xEC: case 0xEF: case 0x60: _command = c; break;
        case 0x80: _command = c, _in.clear(); break;
        case 0x00:
            _status_mode = false;
            _command = c;
            return; // what was read stays until an address comes
        case 0x30:
            check(before == 0x00 && _row_done, "read without its address");
            _command = c;
            load();
            break;
        case 0x10: check(before == 0x80, "program without data"), _command = c, program(); break;
        case 0xD0: check(before == 0x60 && _row_done, "erase without its address"), _command = c, erase(); break;
        default: check(false, "unknown command");
        }
        _status_mode = false;
    }

    void address(uint8_t a) {
        if (dead) return;
        check(ready(), "address while busy");
        _addresses.push_back(a);
        _last = now;
        const size_t n = _addresses.size();
        const uint32_t rows = uint64_t{blocks} * pages_per_block > 0x10000u ? 3u : 2u;
        _row_done = false;
        if (_command == 0x90) {
            _out = a == 0x20 ? onfi_id : a == 0x40 ? jedec_id : id, _at = 0, _cyclic = true;
            if (!a && own_ecc) _out[4] |= 0x80;
        }
        else if (_command == 0xEC) _out = a == 0x40 ? jedec_parameters : parameters, _at = 0, _cyclic = false, busy(25000);
        else if (_command == 0x00 || _command == 0x80) {
            check(n <= 2u + rows, "too many address cycles");
            if (n == 2u + rows) row(2), _column = _addresses[0] | _addresses[1] << 8;
        } else if (_command == 0x60) {
            check(n <= rows, "too many address cycles");
            if (n == rows) row(0);
        } else check(_command == 0xEF && n == 1u, "address without a command");
    }

    uint8_t read() {
        if (dead) return 0xFF;
        if (_status_mode) {
            check(now >= _last + 60u, "status too soon");
            return static_cast<uint8_t>((ready() ? 0x60 : 0) | (wp_high ? 0x80 : 0) | (_failed ? 1 : 0));
        }
        check(ready(), "data while busy");
        check(now >= _last + 60u, "data too soon");
        if (_out.empty()) return 0xFF;
        if (_at >= _out.size()) {
            if (!_cyclic) return 0xFF;
            _at = 0;
        }
        return _out[_at++];
    }

    void write(uint8_t v) {
        if (dead) return;
        check(ready() && now >= _last + (_in.empty() ? 200u : 0u), "data in too soon");
        _in.push_back(v);
        if (_command == 0xEF && _in.size() == 4u) {
            check(_addresses.size() == 1u && (_addresses[0] == 0x89 || _addresses[0] == 0x90), "unknown feature");
            if (_addresses[0] == 0x90) own_ecc = own_ecc_stays || _in[0] & 8u;
            else mode = _in[0];
            _in.clear();
            busy(1000);
        } else check(_command == 0x80 || _command == 0xEF, "data without a command");
    }
    void begin_features() { _in.clear(); }

private:
    void busy(uint64_t ns) { _busy_until = now + ns; }
    void row(size_t from) {
        _row = 0;
        for (size_t i = from; i < _addresses.size(); ++i) _row |= static_cast<uint32_t>(_addresses[i]) << ((i - from) * 8u);
        check(_row < blocks * pages_per_block, "row out of range");
        _row_done = true;
    }
    void load() {
        ++reads;
        busy(75000);
        const auto it = array.find(_row);
        _out = it != array.end() ? it->second : std::vector<uint8_t>(raw(), 0xFF);
        if (const auto f = flips.find(_row); f != flips.end())
            for (const Flip& x : f->second) if (!x.good_mode || x.good_mode != mode) _out[x.bit / 8u] ^= static_cast<uint8_t>(1u << (x.bit % 8u));
        _at = _column;
        _cyclic = false;
    }
    void program() {
        const uint32_t block = _row / pages_per_block;
        check(_row_done && _column + _in.size() <= raw(), "program out of the page");
        check(!own_ecc, "program over the ECC of the chip");
        busy(1300000);
        _failed = !wp_high || worn.count(block);
        if (!wp_high) { ++refused; return; }
        ++programs;
        if (worn.count(block)) return;
        dead = cut >= 0 && cut-- == 0;
        auto& p = page(_row);
        for (size_t i = 0; i < _in.size(); ++i) p[_column + i] &= static_cast<uint8_t>(_in[i] | (dead ? _noise() : 0u));
        _in.clear();
    }
    void erase() {
        const uint32_t block = _row / pages_per_block;
        busy(3000000);
        _failed = !wp_high || worn.count(block);
        if (!wp_high) { ++refused; return; }
        ++erases;
        if (worn.count(block)) return;
        dead = cut >= 0 && cut-- == 0;
        for (uint32_t at = block * pages_per_block; at < (block + 1u) * pages_per_block; ++at) {
            if (dead && array.count(at)) for (auto& v : array[at]) v |= static_cast<uint8_t>(_noise());
            else array.erase(at), flips.erase(at);
        }
    }

    std::vector<uint8_t> _addresses, _in, _out;
    size_t _at = 0;
    uint64_t _busy_until = 0, _last = 0;
    uint32_t _row = 0, _column = 0;
    uint8_t _command = 0;
    std::mt19937 _noise{20261230};
    bool _row_done = false, _status_mode = false, _failed = false, _cyclic = false;
};

// The registers, as the `Io` of blk::ingenic::Controller
class Board {
public:
    Chip chip;
    std::string fault;
    uint32_t wp_released = 0;
    bool wp_stuck = false, bch_stuck = false;

    void check(bool ok, const char* what) { if (!ok && fault.empty()) fault = what; }
    std::string faults() const { return fault.empty() ? chip.fault : fault; }

    uint8_t nand_r8(uint32_t off) {
        chip.now += 100;
        check(off == 0 && (_nfcsr & 2u), "read cycle without the chip select or at a wrong offset");
        return chip.read();
    }
    void nand_w8(uint32_t off, uint8_t v) {
        chip.now += 100;
        check(_nfcsr & 2u, "write cycle without the chip select");
        if (off == 0x400000u) {
            if (v == 0xEF) chip.begin_features();
            chip.command(v);
        } else if (off == 0x800000u) chip.address(v);
        else {
            check(off == 0, "write cycle at a wrong offset");
            chip.write(v);
        }
    }
    uint32_t nemc_r(uint32_t off) { return check(off == 0x50u, "NEMC register of others"), _nfcsr; }
    void nemc_w(uint32_t off, uint32_t v) {
        check(off == 0x50u && (v & ~2u) == 0x401u, "a NEMC register or bits of others changed");
        _nfcsr = v;
    }
    uint32_t bch_r(uint32_t off) {
        if (off == 0x184u) return _bhint;
        if (off >= 0x14u && off < 0x84u) return word(_parity, off - 0x14u);
        if (off >= 0x84u && off < 0x184u) return (off - 0x84u) / 4u < _errors.size() ? _errors[(off - 0x84u) / 4u] : 0u;
        check(false, "unknown BCH register");
        return 0;
    }
    void bch_w(uint32_t off, uint32_t v) {
        if (off == 0x184u) _bhint &= ~v;
        else if (off == 0xCu) _bhcnt = v;
        else if (off == 0x0u) {
            _bhcr = v;
            if (v & 2u) _fed.clear();
        } else if (off == 0x8u) _bhcr &= ~v;
        else if (off == 0x10u) for (int i = 0; i < 4; ++i) feed(static_cast<uint8_t>(v >> (i * 8)));
        else check(false, "unknown BCH register");
    }
    void bch_w8(uint32_t off, uint8_t v) { check(off == 0x10u, "byte write to a register"), feed(v); }

    void delay_ns(uint32_t ns) { chip.now += ns; }
    bool protect(bool on) {
        if (!on) ++wp_released;
        chip.wp_high = !on && !wp_stuck;
        chip.wp_at = chip.now;
        return true;
    }
    template <class Done> bool poll(uint32_t ms, Done done) {
        for (const uint64_t end = chip.now + uint64_t{ms} * 1000000u; !done(); chip.now += 1000) if (chip.now >= end) return false;
        return true;
    }
    template <class Done> bool wait_ready(uint32_t ms, Done done) { return poll(ms, done); }

    static const bch::Engine& code(uint32_t strength, uint32_t bytes) {
        static std::map<std::pair<uint32_t, uint32_t>, bch::Engine> all;
        return all.try_emplace({strength, bytes}, strength, bytes).first->second;
    }

private:
    static uint32_t word(const std::vector<uint8_t>& p, uint32_t at) {
        uint32_t v = 0;
        for (uint32_t i = 0; i < 4u && at + i < p.size(); ++i) v |= static_cast<uint32_t>(p[at + i]) << (i * 8u);
        return v;
    }
    void feed(uint8_t v) {
        const uint32_t data = _bhcnt & 0x7FFu, parity = _bhcnt >> 16 & 0x7Fu, strength = _bhcr >> 4 & 0x7Fu;
        const bool encode = _bhcr & 4u;
        check((_bhcr & 1u) && parity * 8u == strength * 14u, "BCH set up wrong");
        _fed.push_back(v);
        const uint32_t whole = data + (encode ? 0u : parity);
        check(_fed.size() <= whole, "too much data for the BCH engine");
        if (_fed.size() != whole || bch_stuck) return;
        const bch::Engine& c = code(strength, data);
        if (encode) {
            _parity.assign(parity, 0);
            c.encode(_fed.data(), _parity.data());
            _bhint |= 1u << 2;
            return;
        }
        std::vector<uint32_t> wrong;
        _errors.clear();
        _bhint = 1u << 3;
        if (!c.decode(_fed.data(), _fed.data() + data, wrong)) { _bhint |= 2u; return; }
        if (wrong.empty()) return;
        std::map<uint32_t, uint32_t> words;
        for (const uint32_t b : wrong) words[b / 16u] |= 1u << (b % 16u);
        for (const auto& [at, mask] : words) _errors.push_back(mask << 16 | at);
        _bhint |= 1u | static_cast<uint32_t>(words.size()) << 24 | static_cast<uint32_t>(wrong.size()) << 16;
    }

    uint32_t _nfcsr = 0x401u, _bhcr = 0, _bhcnt = 0, _bhint = 0; // chip select 6 has a bit set to stay
    std::vector<uint8_t> _fed, _parity;
    std::vector<uint32_t> _errors;
};

} // namespace model
