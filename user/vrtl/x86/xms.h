// vrtl: extended memory for DOS programs by the eXtended Memory Specification 3.0
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "bios_data.h"
#include "high_memory.h"

namespace vrtl {

class Machine;

// The high memory area is there and address line 20 always open. There are no upper memory blocks.
class Xms {
public:
    static constexpr uint32_t kEntry = kRomEms + 0x40, kEntryBytes = 8; // in the ROM: programs call it far

    Xms(Vm& vm, HighMemory& memory) : _vm(vm), _memory(memory), _handles(1) {}
    void set_machine(Machine* m) { _machine = m; }
    void install();
    bool installed() const { return _installed; }
    bool multiplex(abi::x86::VmRegs& g); // INT 2Fh; false: not for it
    void call(abi::x86::VmRegs& g);
    bool take_dirty(uint64_t& gpa, uint64_t& bytes) {
        if (!_dirty_bytes) return false;
        gpa = _dirty_gpa, bytes = _dirty_bytes, _dirty_bytes = 0;
        return true;
    }

private:
    enum Error : uint8_t {
        kOk = 0, kNotImplemented = 0x80, kHmaInUse = 0x91, kHmaNotAllocated = 0x93, kNoMemory = 0xA0, kNoHandles = 0xA1, kBadHandle = 0xA2, kBadSourceHandle = 0xA3,
        kBadSourceOffset = 0xA4, kBadDestHandle = 0xA5, kBadDestOffset = 0xA6, kBadLength = 0xA7, kNotLocked = 0xAA, kLocked = 0xAB, kLockOverflow = 0xAC, kLockFails = 0xAD,
        kSmallerUmb = 0xB0, kNoUmbs = 0xB1, kBadUmb = 0xB2,
    };
    struct Umb {
        uint16_t seg = 0, size = 0;
        bool used = false;
    };
    struct Handle {
        bool used = false;
        uint8_t locks = 0;
        uint32_t base = 0, kib = 0; // base 0: of no size
    };
    struct [[gnu::packed]] Move {
        abi::Le<uint32_t> bytes;
        abi::Le<uint16_t> source;
        abi::Le<uint32_t> source_offset;
        abi::Le<uint16_t> dest;
        abi::Le<uint32_t> dest_offset;
    };

    uint8_t carry_out(abi::x86::VmRegs& g, bool& status);
    uint8_t allocate(uint64_t kib, uint64_t& dx);
    uint8_t resize(Handle& h, uint64_t kib);
    uint8_t umb_alloc(uint16_t want, uint64_t& bx, uint64_t& dx);
    uint8_t umb_free(uint16_t seg);
    uint8_t umb_resize(uint16_t seg, uint16_t want, uint64_t& dx);
    void umb_merge();
    uint8_t move(const Move& m);
    uint8_t* place(uint16_t handle, uint32_t offset, uint32_t bytes, uint8_t bad_handle, uint8_t& error, uint64_t* gpa_out = nullptr);
    uint32_t free_handles() const;
    Handle* handle(uint64_t dx) {
        const uint16_t n = static_cast<uint16_t>(dx);
        return n && n < _handles.size() && _handles[n].used ? &_handles[n] : nullptr;
    }

    Vm& _vm;
    HighMemory& _memory;
    Machine* _machine = nullptr;
    std::vector<Handle> _handles; // 0 is none
    std::vector<Umb> _umbs;       // 64 KiB UMB pool at 0xE000..0xEFFF (above EMS frame 0xD000, below ROM 0xF000)
    uint64_t _dirty_gpa = 0, _dirty_bytes = 0;
    bool _installed = false, _hma_used = false;
};

} // namespace vrtl
