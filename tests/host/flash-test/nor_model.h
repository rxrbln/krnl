// A SPI NOR flash at the level of its commands, with their times, its write protection and SFDP tables to order
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "spi_server.h"

namespace {

std::string words(std::initializer_list<uint32_t> v) {
    std::string s;
    for (const uint32_t w : v) for (int shift = 0; shift < 32; shift += 8) s.push_back(static_cast<char>(w >> shift));
    return s;
}

struct SfdpType { uint8_t size_log2, opcode; };

// JESD216B: signature, header of the basic table at 30h, one of a sector map at 100h if there is one. What krnl does not look at is FFh.
std::string make_sfdp(uint32_t bytes, std::initializer_list<SfdpType> types, uint32_t basic_words = 9, const std::string& map = "", uint32_t first = 0xFFF1'20E5u) {
    std::string s = words({0x5044'4653u, 0xFF00'0100u | (map.empty() ? 0u : 1u << 16), 0x0001'0000u | basic_words << 24, 0xFF00'0030u});
    if (!map.empty()) s += words({0x0001'0081u | static_cast<uint32_t>(map.size() / 4u) << 24, 0xFF00'0100u});
    s.resize(0x30, '\xff');
    s += words({first, bytes * 8u - 1u});
    s.resize(0x30 + 28, '\xff');
    for (const SfdpType& t : types) s.push_back(static_cast<char>(t.size_log2)), s.push_back(static_cast<char>(t.opcode));
    s.resize(0x30 + 28 + 8, '\0');
    s.resize(0x100, '\xff');
    return s + map;
}

struct NorModel final : SpiModel {
    std::string id, sfdp;
    std::vector<uint8_t> data;
    std::map<uint8_t, uint32_t> erases{{0xD8, 65536}}; // opcode, bytes
    bool asleep = false, dead = false;
    uint8_t status = 0;                 // the bits that stay
    bool enabled = false, fixed = false, stuck = false; // fixed: WP# keeps the status. stuck: busy after an error until it is cleared.
    uint32_t worn = ~0u;                // an address that keeps its bits
    int cut = -1;                       // the power goes during that change
    uint64_t ready_at = 0;
    unsigned changes = 0;
    std::string fault; // something that no driver should do
    unsigned transactions = 0, odd = 0; // of them reads of an odd length, which are slow on some buses

    NorModel(std::string id_bytes, uint32_t bytes, std::string parameters = "") : id(std::move(id_bytes)), sfdp(std::move(parameters)), data(bytes) {
        is = {{}, 25'000'000, 0, {}};
        strcpy(is.name, abi::kSpiFlash), strcpy(is.node, "flash@0");
        for (uint8_t& b : data) b = static_cast<uint8_t>(g_random());
    }

    bool busy() const { return ready_at > g_now; }
    bool clears() const { return id[0] == '\x01' || id[0] == '\x89'; }

    // Bits from `at` on, with a power cut only some of them
    void change(uint32_t at, uint32_t n, uint64_t ms, auto value) {
        const bool whole = ++changes && cut-- != 0;
        for (uint32_t i = 0; i < n; ++i) if (at + i != worn && (whole || below(2))) data[at + i] = value(i, data[at + i]);
        ready_at = g_now + ms * 1'000'000u;
        if (worn - at < n && clears()) status |= 0x20;
        if (worn - at < n && stuck) ready_at = ~0ull;
        dead = !whole;
    }
    void write(uint8_t command, uint32_t at, const uint8_t* out, size_t n) {
        const bool erase = erases.count(command);
        if (!enabled) fault = "a change without permission";
        enabled = false;
        if (status & 0x60) return; // after an error, until it is cleared
        if (command == 0x01) {
            if (n != 2) fault = "a status of another length";
            if (!fixed) status = out[1] & 0x9C;
            ready_at = g_now + 10'000'000u;
        } else if (erase ? n != 4 || at % erases[command] : n <= 4 || n > 260 || at % 256 + n - 4 > 256) {
            fault = "a change over the end of a block or page";
        } else if (at >= data.size()) {
            fault = "a change behind the end";
        } else if (!(status & 0x1C)) {
            if (erase) change(at, erases[command], erases[command] / 128, [](uint32_t, uint8_t) { return uint8_t{0xFF}; });
            else change(at, static_cast<uint32_t>(n - 4), 1, [&](uint32_t i, uint8_t old) { return static_cast<uint8_t>(old & out[4 + i]); });
        }
    }

    void transfer(const uint8_t* out, uint8_t* in, size_t n) override {
        g_now += 1000 * n;
        std::memset(in, 0xFF, n);
        const uint8_t command = out[0];
        ++transactions, odd += command == 0x0B && n % 2;
        const uint32_t at = n > 3 ? static_cast<uint32_t>(out[1] << 16 | out[2] << 8 | out[3]) : 0u;
        if (command == 0xAB) asleep = false;
        if (asleep || dead) return;
        if (command == 0x05) return void(std::memset(in + 1, status | (busy() ? 1 : 0) | (enabled ? 2 : 0), n - 1));
        if (command == 0x30 && clears()) {
            status &= 0x9F;
            if (ready_at == ~0ull) ready_at = 0;
            return;
        }
        if (busy()) {
            if (command != 0x04) fault = "a command while it is busy";
            return;
        }
        if (command == 0x06 || command == 0x04) return void(enabled = command == 0x06);
        if (command == 0x01 || command == 0x02 || erases.count(command)) return write(command, at, out, n);
        const auto answer = [&](size_t from, const auto& what, size_t start, bool wraps) {
            for (size_t i = from; i < n; ++i, ++start) if (wraps || start < what.size()) in[i] = static_cast<uint8_t>(what[start % what.size()]);
        };
        if (command == 0x9F) answer(1, id, 0, false);
        else if (command == 0x5A && !sfdp.empty()) answer(5, sfdp, at, false);
        else if (command == 0x0B) answer(5, data, at, true);
        else if (command != 0xAB && command != 0x5A) fault = "a command that it does not have";
        if (at >= data.size() && command == 0x0B) fault = "a read behind the end";
    }
};

} // namespace
