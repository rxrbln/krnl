// vrtl: expanded memory for DOS programs by the Lotus/Intel/Microsoft specification 4.0 + VCPI 1.0
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "bios_data.h"
#include "high_memory.h"
#include "vm.h"

#include "abi/endian.h"
#include <string>
#include <vector>

namespace vrtl {

class Machine;

class Ems {
public:
    static constexpr uint8_t kVector = 0x67;
    static constexpr char kDevice[] = "EMMXXXX0"; // programs open this file, or look for it at the segment of the vector
    static constexpr unsigned long kMostMib = 32;
    static constexpr uint32_t kVcpiEntry = kRomEms + 0x80, kVcpiEntryBytes = 4;
    static constexpr uint32_t kReturn = kVcpiEntry + kVcpiEntryBytes, kReturnBytes = 5; // of a routine that function 56h called

    explicit Ems(Vm& vm, HighMemory* high = nullptr) : _vm(vm), _high(high), _handles(1) { _map.fill(); }
    void set_high_memory(HighMemory* high) { _high = high; }
    void set_machine(Machine* m) { _machine = m; }
    void install(uint32_t mib); // 0: none
    bool installed() const { return _total != 0; }
    void call(abi::x86::VmRegs& regs);
    void returned(abi::x86::VmRegs& regs);
    bool take_dirty(uint64_t& gpa, uint64_t& bytes) {
        if (!_dirty_bytes) return false;
        gpa = _dirty_gpa, bytes = _dirty_bytes;
        _dirty_gpa = 0, _dirty_bytes = 0;
        return true;
    }

private:
    static constexpr uint32_t kPage = 16384, kVcpiPage = 4096, kWindows = 4, kNameBytes = 8;
    static constexpr uint16_t kFrame = 0xD000, kNone = 0xFFFF, kKept = 0xFFFE;
    enum Error : uint8_t {
        kOk = 0, kBadHandle = 0x83, kBadFunction = 0x84, kNoHandles = 0x85, kSaved = 0x86, kTooMany = 0x87, kNotFree = 0x88, kNoPages = 0x89, kBadPage = 0x8A, kBadWindow = 0x8B,
        kAlreadySaved = 0x8D, kNotSaved = 0x8E, kBadSubfunction = 0x8F, kNotThere = 0x91, kBeyond = 0x93, kBadMaps = 0x9C, kNoName = 0xA0, kNameExists = 0xA1, kTooFar = 0xA2, kBadMap = 0xA3, kDenied = 0xA4,
    };
    struct Map { // the page in each window of the frame
        abi::Le<uint16_t> pages[kWindows];
        void fill(uint16_t page = kNone) {
            for (auto& p : pages) p = page;
        }
    };
    struct Handle {
        bool used = false, saved = false;
        std::vector<uint16_t> pages{};
        Map map{};
        char name[kNameBytes] = {};
    };
    struct [[gnu::packed]] Region {
        uint8_t expanded;
        abi::Le<uint16_t> handle, offset, place; // a segment or page
    };

    uint8_t carry_out(abi::x86::VmRegs& g);
    uint8_t vcpi(abi::x86::VmRegs& g);
    uint32_t vcpi_free_pages() const;
    bool vcpi_alloc_page(uint32_t& addr);
    bool vcpi_free_page(uint32_t addr);
    abi::x86::VmSeg decode_descriptor(uint64_t table_base, uint32_t table_limit, uint16_t sel) const;

    uint8_t allocate(abi::x86::VmRegs& g, bool none_too);
    uint8_t resize(Handle& h, uint32_t pages);
    uint8_t release(Handle& h);
    uint8_t map_page(Handle& h, uint32_t window, uint16_t page);
    uint8_t map_pages(abi::x86::VmRegs& g, Handle& h);
    uint8_t transfer(abi::x86::VmRegs& g, Handle& h, bool call);
    uint8_t read_list(Map& map, const Handle& h, uint32_t from, uint32_t count, bool segments);
    uint8_t page_map(abi::x86::VmRegs& g);
    uint8_t partial_map(abi::x86::VmRegs& g);
    uint8_t names(abi::x86::VmRegs& g);
    uint8_t move(abi::x86::VmRegs& g);
    template <class F> uint8_t each(const Region& r, uint32_t bytes, F&& f); // calls f(memory, bytes) for its parts
    bool set(const Map& map);
    Handle* handle(uint64_t dx) {
        const uint16_t n = static_cast<uint16_t>(dx);
        return n < _handles.size() && _handles[n].used ? &_handles[n] : nullptr;
    }
    static uint32_t window_at(uint16_t segment) { return static_cast<uint32_t>(segment - kFrame) * 16u % kPage ? kWindows : static_cast<uint32_t>(segment - kFrame) * 16u / kPage; }

    Vm& _vm;
    HighMemory* _high = nullptr;
    Vm::Memory _memory; // once a program allocates some
    uint32_t _total = 0;
    std::vector<uint16_t> _free;
    std::vector<uint8_t> _page_owned;
    std::vector<Handle> _handles; // the first one belongs to the system
    Map _map{};
    Machine* _machine = nullptr;
    uint64_t _dirty_gpa = 0, _dirty_bytes = 0;
    void note_dirty(uint64_t gpa, uint64_t bytes) {
        if (!bytes) return;
        if (!_dirty_bytes) {
            _dirty_gpa = gpa, _dirty_bytes = bytes;
            return;
        }
        const uint64_t lo = gpa < _dirty_gpa ? gpa : _dirty_gpa;
        const uint64_t hi1 = _dirty_gpa + _dirty_bytes, hi2 = gpa + bytes;
        _dirty_gpa = lo;
        _dirty_bytes = (hi1 > hi2 ? hi1 : hi2) - lo;
    }

    // VCPI 1.0 state
    std::vector<uint32_t> _vcpi_pages;      // 4K pages allocated via DE04h
    std::vector<uint32_t> _vcpi_free_pool;  // fallback pool if _high == nullptr
    uint32_t _vcpi_bump = 0x110000u;        // fallback bump cursor if _high == nullptr
    abi::Le<uint32_t> _vcpi_dr[8] = {0, 0, 0, 0, 0, 0, 0xFFFF0FF0u, 0x00000400u};
    uint16_t _pic_master = 0x0008, _pic_slave = 0x0070;
};

} // namespace vrtl
