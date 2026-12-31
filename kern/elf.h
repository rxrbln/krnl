// ELF loader interface and loaded-image descriptor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"
#include "page_array.h"
#include "pmm.h"

namespace kern {

struct ElfLoadResult {
    bool ok;
    bool is_pie;
    bool has_interp;
    bool no_mem;     // failed for want of a page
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
    ElfFile(const PageArray& pages, size_t size) : _pages(&pages), _size(size) {}
    size_t size() const { return _size; }

    // What follows at off without a gap: *len is cut to it.
    const uint8_t* at(size_t off, size_t* len) const {
        if (_data) return _data + off;
        const size_t in_page = off % Pmm::kPageSize;
        if (*len > Pmm::kPageSize - in_page) *len = Pmm::kPageSize - in_page;
        return reinterpret_cast<const uint8_t*>(PageHeap::direct_base + static_cast<uintptr_t>((*_pages)[off / Pmm::kPageSize].pa)) + in_page;
    }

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
    const PageArray* _pages = nullptr;
    size_t _size;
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

} // namespace kern
