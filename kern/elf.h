// ELF loader interface and loaded-image descriptor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"
#include "page_array.h"
#include "pmm.h"
#include "vm.h"

namespace kern {

struct ElfLoadResult {
    bool ok;
    bool is_pie;
    bool has_interp;
    bool no_mem;     // failed for want of a page
    bool pages_by_va;
    uint16_t phent;
    uint16_t phnum;
    hal::VirtAddr load_bias;
    hal::VirtAddr entry;
    hal::VirtAddr phdr_va;
    hal::VirtAddr dynamic_va;
    hal::VirtAddr max_vaddr;
    hal::VirtAddr bss_start;
    hal::VirtAddr bss_end;
    hal::VirtAddr code_lo, code_hi; // span of executable segments, for fault backtraces
    char interp[64];
    PageArray pages;
};

// The file of a program: in one piece, or in pages the kernel reaches
class ElfFile {
public:
    ElfFile(const uint8_t* data, size_t size) : _data(data), _size(size) {}
    // program: index + 1 of the file in program.cc if its read-only segments may come later, 0: all is loaded
    ElfFile(const PageArray& pages, size_t size, uint32_t program = 0) : _pages(pages), _size(size), _program(program) {}
    uint32_t program() const { return _program; }
    size_t size() const { return _size; }

    // What follows at off without a gap: *len is cut to it. Good until the next call, see PageHeap::ptr().
    const uint8_t* at(size_t off, size_t* len) const {
        static constexpr uint8_t kNone[64]{};
        if (_data) return _data + off;
        const size_t in_page = off % Pmm::kPageSize;
        if (*len > Pmm::kPageSize - in_page) *len = Pmm::kPageSize - in_page;
        if (const hal::PhysAddr pa = _pages[off / Pmm::kPageSize].pa) return static_cast<const uint8_t*>(PageHeap::ptr(pa)) + in_page;
        _lacks = true;
        if (*len > sizeof(kNone)) *len = sizeof(kNone);
        return kNone;
    }
    // A page was used that elf_start_part() did not ask for: the program cannot be loaded.
    bool lacks_page() const { return _lacks; }

    // The caller has checked that it is inside the file.
    template <class T> T get(size_t off) const {
        T v{};
        for (size_t done = 0, n; done < sizeof(T); done += n) {
            n = sizeof(T) - done;
            const uint8_t* const from = at(off + done, &n);
            memcpy(reinterpret_cast<uint8_t*>(&v) + done, from, n);
        }
        return v;
    }

    bool is_elf() const {
        struct Magic { uint8_t b[4]; };
        return _size >= 4 && memcmp(get<Magic>(0).b, "\x7F" "ELF", 4) == 0;
    }

private:
    const uint8_t* _data = nullptr;
    PageArray _pages{}; // another view of the storage, whose owner keeps it
    size_t _size;
    uint32_t _program = 0;
    mutable bool _lacks = false;
};

// Minimal word-size-agnostic ELF32/ELF64 static & PIE (ET_DYN) loader.
// Allocates physical pages from pmm, maps them into `aspace`, copies PT_LOAD segments,
// and applies PT_DYNAMIC relative relocations when loading ET_DYN at `pie_bias`.
ElfLoadResult load_elf(const hal::HalOps& ops,
                       Pmm& pmm,
                       hal::AspaceId aspace,
                       const ElfFile& file,
                       hal::VirtAddr pie_bias = 0,
                       hal::VirtAddr user_vbase = 0,
                       hal::VirtAddr user_vsize = 0);

// What load_elf() reads of the file, in parts: false after the last one. Part 0 and 1 are the headers, which have to
// be there for the next ones.
bool elf_start_part(const ElfFile& file, uint32_t part, uint64_t* off, uint64_t* len);

// Whether load_elf() leaves segment i to page faults, and its area of the address space then
bool elf_program_area(const ElfFile& file, uint32_t i, hal::VirtAddr bias, Vma* out);

// A program with more segments is loaded at once: each one is compared with all others.
constexpr uint32_t kMaxProgramSegments = 64;

} // namespace kern
