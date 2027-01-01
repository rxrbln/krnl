// Freestanding ELF32/ELF64 static and PIE executable loader
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "elf.h"

#include "abi/elf.h"
#include "spinlock.h"

namespace kern {

namespace {

using namespace abi::elf;

constexpr uint16_t kEtExec = 2;
constexpr uint16_t kEtDyn  = 3;

constexpr uint16_t kEm386     = 3;
constexpr uint16_t kEm860     = 7;
constexpr uint16_t kEmMips    = 8;
constexpr uint16_t kEmPpc     = 20;
constexpr uint16_t kEmPpc64   = 21;
constexpr uint16_t kEmArm     = 40;
constexpr uint16_t kEmSparcV9 = 43;
constexpr uint16_t kEmX86_64  = 62;
constexpr uint16_t kEmAarch64 = 183;
constexpr uint16_t kEmRiscv   = 243;

constexpr uint32_t kPtDynamic = 2;
constexpr uint32_t kPtInterp  = 3;
constexpr uint32_t kPtPhdr    = 6;
constexpr uint32_t kPfX = 1u << 0;
constexpr uint32_t kPfW = 1u << 1;
constexpr uint32_t kPfR = 1u << 2;

constexpr uint64_t kDtNull           = 0;
constexpr uint64_t kDtPltgot         = 3;
constexpr uint64_t kDtRela           = 7;
constexpr uint64_t kDtRelasz         = 8;
constexpr uint64_t kDtRelaent        = 9;
constexpr uint64_t kDtRel            = 17;
constexpr uint64_t kDtRelsz          = 18;
constexpr uint64_t kDtRelent         = 19;
constexpr uint64_t kDtMipsLocalGotno = 0x7000000aULL;

bool is_relative_reloc(uint16_t machine, uint64_t r_info, bool is64) {
    const uint32_t r_type = is64 ? static_cast<uint32_t>(r_info & 0xFFFFFFFFULL)
                                 : static_cast<uint32_t>(r_info & 0xFFu);
    switch (machine) {
        case kEmRiscv:   return r_type == 3u;
        case kEmAarch64: return r_type == 1027u;
        case kEmArm:     return r_type == 23u; // R_ARM_RELATIVE
        case kEmX86_64:  return r_type == 8u;
        case kEm386:     return r_type == 8u;
        case kEm860:     return r_type == 5u; // R_860_RELATIVE
        case kEmPpc:
        case kEmPpc64:
        case kEmSparcV9: return r_type == 22u;
        case kEmMips:    return (r_info & 0xFFu) == 3u; // R_MIPS_REL32
        default:         return false;
    }
}

hal::PhysAddr find_loaded_pa(const ElfLoadResult& res, hal::VirtAddr va, size_t* out_idx = nullptr) {
    if (res.pages.empty()) return 0;
    const hal::VirtAddr page_va = va & ~static_cast<hal::VirtAddr>(Pmm::kPageSize - 1);
    const size_t last = res.pages.size() - 1;
    if (res.pages[last].va == page_va) {
        if (out_idx) *out_idx = last;
        return res.pages[last].pa + (va - page_va);
    }
    if (res.pages_by_va) {
        const size_t idx = res.pages.find_by_va(page_va);
        if (idx == res.pages.size()) return 0;
        if (out_idx) *out_idx = idx;
        return res.pages[idx].pa + (va - page_va);
    }
    for (size_t i = last; i > 0; --i) {
        const size_t idx = i - 1;
        if (res.pages[idx].va == page_va) {
            if (out_idx) *out_idx = idx;
            return res.pages[idx].pa + (va - page_va);
        }
    }
    return 0;
}

bool checked_range(uint64_t off, uint64_t len, uint64_t total) {
    return off <= total && len <= total - off;
}

bool write_loaded_bytes(const hal::HalOps& ops, const ElfLoadResult& res, hal::VirtAddr va,
                        const void* src, size_t len) {
    if (len == 0) return true;
    if (va + static_cast<hal::VirtAddr>(len - 1) < va) return false;
    const auto* bytes = static_cast<const uint8_t*>(src);
    size_t done = 0;
    while (done < len) {
        const hal::VirtAddr cur = va + done;
        const hal::PhysAddr pa = find_loaded_pa(res, cur);
        if (pa == 0) return false;
        size_t chunk = Pmm::kPageSize - static_cast<size_t>(cur & (Pmm::kPageSize - 1));
        if (chunk > len - done) chunk = len - done;
        ops.phys_write(pa, bytes + done, chunk);
        done += chunk;
    }
    return true;
}

void cleanup_loaded_pages(const hal::HalOps& ops, Pmm& pmm, hal::AspaceId aspace, ElfLoadResult& res) {
    for (size_t i = 0; i < res.pages.size(); ++i) {
        if (res.pages[i].pa != 0) {
            ops.aspace_map_page(aspace, res.pages[i].va, 0, 0);
            pmm.free_page(res.pages[i].pa);
            res.pages[i].pa = 0;
        }
    }
    res.pages.clear(pmm);
}

// Makes the CPUs fetch the code just written, one call for each run of adjacent frames.
void sync_code(const hal::HalOps& ops, const ElfLoadResult& res) {
    if (!ops.icache_sync) return;
    hal::PhysAddr start = 0, end = 0;
    for (size_t i = 0; i < res.pages.size(); ++i) {
        if (!(res.pages[i].flags & hal::kMapExec)) continue;
        if (res.pages[i].pa != end) {
            if (end != start) ops.icache_sync(start, static_cast<size_t>(end - start));
            start = res.pages[i].pa;
        }
        end = res.pages[i].pa + Pmm::kPageSize;
    }
    if (end != start) ops.icache_sync(start, static_cast<size_t>(end - start));
}

bool load_segment(const hal::HalOps& ops,
                  Pmm& pmm,
                  hal::AspaceId aspace,
                  const ElfFile& file,
                  uint64_t p_offset,
                  uint64_t p_vaddr,
                  uint64_t p_filesz,
                  uint64_t p_memsz,
                  uint32_t p_flags,
                  uint64_t load_bias,
                  uint64_t user_vbase,
                  uint64_t user_vsize,
                  bool later,
                  ElfLoadResult& res) {
    if (p_memsz == 0 || p_filesz > p_memsz || !checked_range(p_offset, p_filesz, file.size())) {
        return false;
    }

    // Enforce W^X: reject ELF segments that are simultaneously writable and executable.
    if ((p_flags & kPfW) && (p_flags & kPfX)) {
#if defined(__hppa__)
        p_flags &= ~kPfX; // the .plt, whose code only lazy binding would run
#else
        return false;
#endif
    }

    uint32_t map_flags = 0;
    if (p_flags & kPfR) map_flags |= hal::kMapRead;
    if (p_flags & kPfW) map_flags |= hal::kMapWrite;
    if (p_flags & kPfX) map_flags |= hal::kMapExec;

    if (p_vaddr + load_bias < p_vaddr) return false;
    const uint64_t vaddr = p_vaddr + load_bias;
    constexpr uint64_t kPgSz = Pmm::kPageSize;
    constexpr uint64_t kPgMask = kPgSz - 1ULL;
    const uint64_t vaddr_end = vaddr + p_memsz;
    if (vaddr_end < vaddr || vaddr_end > ~kPgMask) return false;
    const uint64_t seg_start = vaddr & ~kPgMask, seg_end = (vaddr_end + kPgMask) & ~kPgMask;
    if (sizeof(hal::VirtAddr) == 4 && (vaddr > 0xFFFFFFFFULL || seg_end > 0xFFFFF000ULL)) {
        return false;
    }
    if (user_vsize != 0) {
        const uint64_t user_vend = user_vbase + user_vsize;
        if (user_vend < user_vbase || seg_start < user_vbase || seg_end > user_vend) {
            return false;
        }
    }
    uint64_t load_end = seg_end;
    if (map_flags & hal::kMapExec) {
        if (!res.code_hi || vaddr < res.code_lo) res.code_lo = static_cast<hal::VirtAddr>(vaddr);
        if (vaddr_end > res.code_hi) res.code_hi = static_cast<hal::VirtAddr>(vaddr_end);
    }

    if (later) { // page faults bring its pages
        if (seg_end > res.max_vaddr) res.max_vaddr = static_cast<hal::VirtAddr>(seg_end);
        return true;
    }

    // Large zero-initialized .bss (pure or tail of .data+.bss, > 256 KiB): defer to a demand-paged anonymous VMA.
    if (ops.aspace_query_page != nullptr && !ops.flat_memory && (map_flags & hal::kMapExec) == 0 && (map_flags & hal::kMapWrite) != 0 &&
        res.bss_start == 0) {
        uint64_t data_end = (p_filesz == 0) ? seg_start : ((vaddr + p_filesz + kPgMask) & ~kPgMask);
        // A page has one owner: what the segment before has loaded is not part of the VMA.
        for (size_t i = 0; i < res.pages.size(); ++i)
            if (res.pages[i].va >= data_end && res.pages[i].va < seg_end) data_end = static_cast<uint64_t>(res.pages[i].va) + kPgSz;
        if (seg_end > data_end && seg_end - data_end > 256ULL * 1024) {
            res.bss_start = static_cast<hal::VirtAddr>(data_end);
            res.bss_end   = static_cast<hal::VirtAddr>(seg_end);
            if (res.bss_end > res.max_vaddr) res.max_vaddr = res.bss_end;
            load_end = data_end;
            if (load_end <= seg_start) return true;
        }
    }

    if (user_vsize != 0 && load_end - seg_start > user_vsize) {
        return false;
    }

    for (uint64_t page_va = seg_start; page_va < load_end; page_va += kPgSz) {
        size_t existing_idx = 0;
        uint32_t page_flags = map_flags;
        hal::PhysAddr pa = find_loaded_pa(res, static_cast<hal::VirtAddr>(page_va), &existing_idx);
        if (pa != 0) {
            const uint32_t combined = static_cast<uint32_t>(res.pages[existing_idx].flags) | map_flags;
            if ((combined & hal::kMapWrite) && (combined & hal::kMapExec)) {
                return false;
            }
            if (combined != res.pages[existing_idx].flags) {
                if (!ops.aspace_map_page(aspace, static_cast<hal::VirtAddr>(page_va), pa, combined)) {
                    return false;
                }
                res.pages[existing_idx].flags = static_cast<uint8_t>(combined);
            }
        } else {
            if (page_va >= res.bss_start && page_va < res.bss_end) { // the end of .bss and this segment share a page
                if (page_va + kPgSz != res.bss_end || (map_flags & hal::kMapExec) != 0) return false;
                res.bss_end = static_cast<hal::VirtAddr>(page_va);
                page_flags |= hal::kMapRead | hal::kMapWrite;
            }
            pa = pmm.alloc_page(PageUse::kUser);
            if (pa == 0) {
                res.no_mem = true;
                return false;
            }
            ops.phys_zero(pa, Pmm::kPageSize);
            if (!ops.aspace_map_page(aspace, static_cast<hal::VirtAddr>(page_va), pa, page_flags)) {
                pmm.free_page(pa);
                res.no_mem = true;
                return false;
            }
            const bool added = res.pages_by_va
                ? res.pages.insert_by_va(pmm, pa, static_cast<hal::VirtAddr>(page_va), static_cast<uint8_t>(page_flags))
                : res.pages.push(pmm, pa, static_cast<hal::VirtAddr>(page_va), static_cast<uint8_t>(page_flags));
            if (!added) {
                ops.aspace_map_page(aspace, static_cast<hal::VirtAddr>(page_va), 0, 0);
                pmm.free_page(pa);
                res.no_mem = true;
                return false;
            }
        }

        // Copy overlapping file bytes into this physical page.
        const uint64_t file_start = vaddr, file_end = vaddr + p_filesz;
        const uint64_t copy_lo = page_va > file_start ? page_va : file_start;
        const uint64_t copy_hi = (page_va + kPgSz) < file_end ? (page_va + kPgSz) : file_end;
        if (copy_hi > copy_lo) {
            const size_t page_off = static_cast<size_t>(copy_lo - page_va);
            const size_t file_off = static_cast<size_t>(p_offset + (copy_lo - vaddr));
            const size_t copy_len = static_cast<size_t>(copy_hi - copy_lo);
            for (size_t done = 0, n; done < copy_len; done += n) {
                n = copy_len - done;
                const uint8_t* const from = file.at(file_off + done, &n);
                ops.phys_write(pa + page_off + done, from, n);
            }
        }
    }

    if (seg_end > res.max_vaddr) {
        res.max_vaddr = static_cast<hal::VirtAddr>(seg_end);
    }
    return true;
}

template <typename Phdr>
bool vaddr_to_file_off(const ElfFile& file,
                       uint64_t phoff,
                       uint16_t phentsize,
                       uint16_t phnum,
                       uint64_t vaddr,
                       size_t len,
                       size_t& out_off) {
    for (uint16_t i = 0; i < phnum; ++i) {
        const uint64_t off64 = phoff + static_cast<uint64_t>(i) * phentsize;
        if (off64 < phoff || !checked_range(off64, sizeof(Phdr), file.size())) return false;
        const Phdr ph = file.get<Phdr>(static_cast<size_t>(off64));
        if (ph.p_type != kPtLoad) continue;
        if (vaddr >= ph.p_vaddr && checked_range(vaddr - ph.p_vaddr, len, ph.p_filesz)) {
            const uint64_t foff = ph.p_offset + (vaddr - ph.p_vaddr);
            if (foff >= ph.p_offset && checked_range(foff, len, file.size())) {
                out_off = static_cast<size_t>(foff);
                return true;
            }
        }
    }
    return false;
}

// Flat memory: where a program goes, each part in one run of frames. It moves by a multiple of 64 KiB, so only the upper halves of its
// addresses change.
struct Placement {
    struct Part {
        uint64_t lo = ~0ull, hi = 0, bias = 0; // from page lo to page hi as linked
    };
    Part code; // by itself in a block of HalOps::code_block
    Part rest;

    const Part* part_of(uint64_t va) const { return va >= code.lo && va < code.hi ? &code : va >= rest.lo && va < rest.hi ? &rest : nullptr; }
};
constexpr hal::PhysAddr kMoveUnit = 0x10000u;

// A block has a reference to each of its pages, a page without another one is free
struct {
    SpinLock lock;
    PageArray blocks;
    const hal::HalOps* ops;
    Pmm* pmm;

    size_t free_pages(hal::PhysAddr run, size_t pages) const {
        size_t n = 0;
        while (n < pages && pmm->ref_count(run + n * Pmm::kPageSize) == 1u) ++n;
        return n;
    }
} g_code;

void give_back_code_blocks() {
    if (!g_code.lock.try_lock()) return;
    const size_t in_block = g_code.ops->code_block / Pmm::kPageSize;
    for (size_t i = g_code.blocks.size(); i-- != 0;) {
        const hal::PhysAddr block = g_code.blocks[i].pa;
        if (g_code.free_pages(block, in_block) < in_block) continue;
        g_code.ops->code_block_use(block, false);
        g_code.pmm->free_contiguous(block, in_block);
        g_code.blocks[i] = g_code.blocks[g_code.blocks.size() - 1u];
        g_code.blocks.truncate(g_code.blocks.size() - 1u);
    }
    g_code.lock.unlock();
}

// Frames for the code from address lo on. The last page of a block stays empty: a CPU that fetches ahead does not leave it.
hal::PhysAddr take_code(const hal::HalOps& ops, Pmm& pmm, uint64_t lo, size_t pages) {
    SpinLockGuard guard(g_code.lock);
    g_code.ops = &ops, g_code.pmm = &pmm, pmm.shortage = give_back_code_blocks;
    PageArray& blocks = g_code.blocks;
    const size_t in_block = ops.code_block / Pmm::kPageSize, unit = kMoveUnit / Pmm::kPageSize;
    for (size_t i = 0;; ++i) {
        if (i == blocks.size()) {
            const hal::PhysAddr block = pmm.alloc_aligned(in_block, PageUse::kUser);
            if (block == 0) return 0;
            if (!blocks.push(pmm, block, 0, 0)) {
                pmm.free_contiguous(block, in_block);
                return 0;
            }
            ops.phys_zero(block, ops.code_block);
            if (ops.icache_sync) ops.icache_sync(block, ops.code_block);
            ops.code_block_use(block, true);
        }
        for (size_t at = static_cast<size_t>(lo / Pmm::kPageSize) % unit; at + pages < in_block; at += unit) {
            const hal::PhysAddr run = blocks[i].pa + at * Pmm::kPageSize;
            if (g_code.free_pages(run, pages) < pages) continue;
            for (size_t n = 0; n < pages; ++n) pmm.retain_page(run + n * Pmm::kPageSize);
            return run;
        }
    }
}

template <typename Phdr>
bool reserve_image(const hal::HalOps& ops, Pmm& pmm, const ElfFile& file, uint64_t phoff, uint16_t phentsize,
                   uint16_t phnum, hal::VirtAddr user_vbase, Placement& place, ElfLoadResult& res) {
    Placement::Part &code = place.code, &rest = place.rest;
    auto extend = [](Placement::Part& part, uint64_t lo, uint64_t hi) {
        if (lo < part.lo) part.lo = lo & ~static_cast<uint64_t>(Pmm::kPageSize - 1u);
        if (hi > part.hi) part.hi = (hi + Pmm::kPageSize - 1u) & ~static_cast<uint64_t>(Pmm::kPageSize - 1u);
    };
    for (uint16_t i = 0; i < phnum; ++i) {
        const uint64_t off64 = phoff + static_cast<uint64_t>(i) * phentsize;
        if (!checked_range(off64, sizeof(Phdr), file.size())) return false;
        const Phdr ph = file.get<Phdr>(static_cast<size_t>(off64));
        if (ph.p_type != kPtLoad || ph.p_memsz == 0) continue;
        const uint64_t end = static_cast<uint64_t>(ph.p_vaddr) + ph.p_memsz;
        if (end < ph.p_vaddr) return false;
        extend(ops.code_block && (ph.p_flags & kPfX) ? code : rest, ph.p_vaddr, end);
    }
    // Code that is too much for a block, or not apart from the rest
    if (code.hi && ((code.lo & (kMoveUnit - 1u)) + (code.hi - code.lo) >= ops.code_block || (code.lo < rest.hi && rest.lo < code.hi))) {
        extend(rest, code.lo, code.hi);
        code = {};
    }
    if ((code.hi && code.lo > user_vbase) || (rest.hi && rest.lo > user_vbase)) return false;
    const size_t code_pages = code.hi ? static_cast<size_t>((code.hi - code.lo) / Pmm::kPageSize) : 0u;
    const size_t pages = rest.hi ? static_cast<size_t>((rest.hi - rest.lo) / Pmm::kPageSize) : 0u;
    if (code_pages + pages == 0 || pages >= pmm.managed_pages()) return false;
    res.no_mem = true;
    if (!res.pages.reserve(pmm, code_pages + pages)) return false;
    auto add = [&](hal::PhysAddr pa) {
        ops.phys_zero(pa, Pmm::kPageSize);
        res.pages.push(pmm, pa, static_cast<hal::VirtAddr>(pa), 0);
    };
    if (code_pages) {
        const hal::PhysAddr run = take_code(ops, pmm, code.lo, code_pages);
        if (run == 0) return false;
        for (size_t i = 0; i < code_pages; ++i) add(run + i * Pmm::kPageSize);
        code.bias = run - code.lo;
    }
    if (pages) {
        const size_t taken = pages + kMoveUnit / Pmm::kPageSize - 1u;
        const hal::PhysAddr run = pmm.alloc_contiguous(taken, PageUse::kUser);
        if (run == 0) return false;
        const hal::PhysAddr start = run + ((static_cast<hal::PhysAddr>(rest.lo) - run) & (kMoveUnit - 1u));
        rest.bias = start - rest.lo;
        for (hal::PhysAddr pa = run; pa < run + taken * Pmm::kPageSize; pa += Pmm::kPageSize) {
            if (place.part_of(pa - rest.bias) == &rest) add(pa);
            else pmm.free_page(pa); // before it, behind it, or where the code was linked
        }
    }
    res.no_mem = false;
    return true;
}

// Moves a Blackfin program linked with `ld -q`, which keeps its relocations, by a multiple of 64 KiB.
bool apply_kept_relocs(const ElfFile& file, const Elf32Ehdr& eh, const Placement& place) {
    constexpr uint32_t kShtRela = 4, kShfAlloc = 2, kLuimm16 = 6, kHuimm16 = 7, kByte4 = 18;
    constexpr uint16_t kShnUndef = 0, kShnAbs = 0xFFF1;
    if (eh.e_shentsize != sizeof(Elf32Shdr) || eh.e_shnum == 0 ||
        !checked_range(eh.e_shoff, static_cast<uint64_t>(eh.e_shnum) * sizeof(Elf32Shdr), file.size())) return false;
    auto section_at = [&](uint32_t i) { return file.get<Elf32Shdr>(eh.e_shoff + i * sizeof(Elf32Shdr)); };
    bool any = false;
    for (uint32_t i = 0; i < eh.e_shnum; ++i) {
        const Elf32Shdr r = section_at(i);
        if (r.sh_type != kShtRela) continue;
        if (r.sh_info >= eh.e_shnum || r.sh_link >= eh.e_shnum) return false;
        if (!(section_at(r.sh_info).sh_flags & kShfAlloc)) continue;
        const Elf32Shdr st = section_at(r.sh_link);
        if (!checked_range(r.sh_offset, r.sh_size, file.size()) || !checked_range(st.sh_offset, st.sh_size, file.size())) return false;
        any = true;
        for (uint32_t n = r.sh_size / sizeof(Elf32Rela), k = 0; k < n; ++k) {
            const Elf32Rela rel = file.get<Elf32Rela>(r.sh_offset + k * sizeof(Elf32Rela));
            const uint32_t type = rel.r_info & 0xFFu, sym = rel.r_info >> 8;
            if (type == kLuimm16) continue;
            if (sym >= st.sh_size / sizeof(Elf32Sym)) return false;
            const uint32_t section = file.get<Elf32Sym>(st.sh_offset + sym * sizeof(Elf32Sym)).st_shndx;
            if (section == kShnUndef || section == kShnAbs) continue;
            if (section >= eh.e_shnum) return false;
            const uint64_t at = static_cast<uint64_t>(rel.r_offset) + (type == kByte4 ? 2u : 0u);
            const Placement::Part *const in = place.part_of(at), *const to = place.part_of(section_at(section).sh_addr);
            if (!in || at % 2u) return false;
            if (type != kHuimm16 && type != kByte4) { // relative to its place: right as long as both move alike
                if (to && to != in) return false;
                continue;
            }
            auto* half = reinterpret_cast<uint16_t*>(static_cast<uintptr_t>(in->bias + at));
            *half = static_cast<uint16_t>(*half + ((to ? to : &place.rest)->bias >> 16));
        }
    }
    return any;
}

template <typename WordT, typename Phdr, typename Dyn, typename Rel, typename Rela>
bool apply_pie_relocs(const hal::HalOps& ops,
                      const ElfFile& file,
                      uint16_t machine,
                      uint64_t phoff,
                      uint16_t phentsize,
                      uint16_t phnum,
                      uint64_t load_bias,
                      uint64_t user_vsize,
                      const ElfLoadResult& res) {
    Phdr dyn_ph{};
    bool has_dyn_ph = false;
    for (uint16_t i = 0; i < phnum; ++i) {
        const uint64_t off64 = phoff + static_cast<uint64_t>(i) * phentsize;
        if (off64 < phoff || !checked_range(off64, sizeof(Phdr), file.size())) return false;
        const Phdr ph = file.get<Phdr>(static_cast<size_t>(off64));
        if (ph.p_type == kPtDynamic) {
            dyn_ph = ph;
            has_dyn_ph = true;
            break;
        }
    }
    if (!has_dyn_ph) return true;
    if (!checked_range(dyn_ph.p_offset, dyn_ph.p_filesz, file.size())) return false;

    uint64_t rela_va = 0, rela_sz = 0, rela_ent = sizeof(Rela);
    uint64_t rel_va = 0, rel_sz = 0, rel_ent = sizeof(Rel);
    uint64_t pltgot_va = 0, mips_local_gotno = 0;

    const size_t dyn_count = static_cast<size_t>(dyn_ph.p_filesz) / sizeof(Dyn);
    for (size_t i = 0; i < dyn_count; ++i) {
        const Dyn d = file.get<Dyn>(static_cast<size_t>(dyn_ph.p_offset) + i * sizeof(Dyn));
        const uint64_t tag = static_cast<uint64_t>(d.d_tag);
        if (tag == kDtNull) break;
        switch (tag) {
            case kDtRela:           rela_va = d.d_val; break;
            case kDtRelasz:         rela_sz = d.d_val; break;
            case kDtRelaent:        if (d.d_val != 0) rela_ent = d.d_val; break;
            case kDtRel:            rel_va = d.d_val; break;
            case kDtRelsz:          rel_sz = d.d_val; break;
            case kDtRelent:         if (d.d_val != 0) rel_ent = d.d_val; break;
            case kDtPltgot:         pltgot_va = d.d_val; break;
            case kDtMipsLocalGotno: mips_local_gotno = d.d_val; break;
            default: break;
        }
    }

    constexpr bool kIs64 = (sizeof(WordT) == 8);

    // Apply DT_RELA relative relocations (riscv64, aarch64, x86_64, ppc).
    if (rela_va != 0 && rela_sz != 0) {
        if (rela_ent < sizeof(Rela) || rela_ent > rela_sz || rela_sz > file.size()) return false;
        size_t table_off = 0;
        if (!vaddr_to_file_off<Phdr>(file, phoff, phentsize, phnum,
                                     rela_va, static_cast<size_t>(rela_sz), table_off)) {
            return false;
        }
        for (uint64_t pos = 0; pos <= rela_sz - sizeof(Rela); ) {
            const Rela r = file.get<Rela>(table_off + static_cast<size_t>(pos));
            if (!is_relative_reloc(machine, static_cast<uint64_t>(r.r_info), kIs64)) {
                return false;
            }
            const uint64_t target64 = load_bias + r.r_offset;
            if (target64 < load_bias || (!kIs64 && target64 > 0xFFFFFFFFULL)) return false;
            const hal::VirtAddr target_va = static_cast<hal::VirtAddr>(target64);
            const WordT patched = static_cast<WordT>(load_bias + static_cast<uint64_t>(r.r_addend));
            if (!write_loaded_bytes(ops, res, target_va, &patched, sizeof(patched))) return false;
            if (pos > rela_sz - rela_ent) break;
            pos += rela_ent;
        }
    }

    // Apply DT_REL relative relocations (x86, mips64).
    if (rel_va != 0 && rel_sz != 0) {
        if (rel_ent < sizeof(Rel) || rel_ent > rel_sz || rel_sz > file.size()) return false;
        size_t table_off = 0;
        if (!vaddr_to_file_off<Phdr>(file, phoff, phentsize, phnum,
                                     rel_va, static_cast<size_t>(rel_sz), table_off)) {
            return false;
        }
        for (uint64_t pos = 0; pos <= rel_sz - sizeof(Rel); ) {
            const Rel r = file.get<Rel>(table_off + static_cast<size_t>(pos));
            if (!is_relative_reloc(machine, static_cast<uint64_t>(r.r_info), kIs64)) {
                return false;
            }
            const uint64_t target64 = load_bias + r.r_offset;
            if (target64 < load_bias || (!kIs64 && target64 > 0xFFFFFFFFULL)) return false;
            const hal::VirtAddr target_va = static_cast<hal::VirtAddr>(target64);
            WordT addend = 0;
            size_t addend_off = 0;
            if (vaddr_to_file_off<Phdr>(file, phoff, phentsize, phnum,
                                        r.r_offset, sizeof(WordT), addend_off)) {
                addend = file.get<WordT>(addend_off);
            }
            const WordT patched = static_cast<WordT>(addend + static_cast<WordT>(load_bias));
            if (!write_loaded_bytes(ops, res, target_va, &patched, sizeof(patched))) return false;
            if (pos > rel_sz - rel_ent) break;
            pos += rel_ent;
        }
    }

    // MIPS64 SVR4 PIE local GOT entries [2 .. DT_MIPS_LOCAL_GOTNO - 1] need +load_bias.
    if (machine == kEmMips && pltgot_va != 0 && mips_local_gotno > 2) {
        const uint64_t max_got_entries = (user_vsize != 0)
            ? (user_vsize / sizeof(WordT))
            : (static_cast<uint64_t>(res.pages.size()) * (Pmm::kPageSize / sizeof(WordT)));
        if (mips_local_gotno > max_got_entries) return false;
        for (uint64_t i = 2; i < mips_local_gotno; ++i) {
            const uint64_t byte_off = i * sizeof(WordT);
            const uint64_t entry_vaddr = pltgot_va + byte_off;
            if (entry_vaddr < pltgot_va) return false;
            const uint64_t target64 = load_bias + entry_vaddr;
            if (target64 < load_bias || (!kIs64 && target64 > 0xFFFFFFFFULL)) return false;
            const hal::VirtAddr target_va = static_cast<hal::VirtAddr>(target64);
            WordT cur = 0;
            size_t cur_off = 0;
            if (vaddr_to_file_off<Phdr>(file, phoff, phentsize, phnum,
                                        entry_vaddr, sizeof(WordT), cur_off)) {
                cur = file.get<WordT>(cur_off);
            }
            const WordT patched = static_cast<WordT>(cur + static_cast<WordT>(load_bias));
            if (!write_loaded_bytes(ops, res, target_va, &patched, sizeof(patched))) return false;
        }
    }

    return true;
}

} // namespace

constexpr uint16_t host_elf_machine() {
#if defined(__x86_64__)
    return 62u;  // EM_X86_64
#elif defined(__i386__)
    return 3u;   // EM_386
#elif defined(__aarch64__)
    return 183u; // EM_AARCH64
#elif defined(__arm__)
    return 40u;  // EM_ARM
#elif defined(__riscv)
    return 243u; // EM_RISCV
#elif defined(__sparc__) && defined(__arch64__)
    return 43u;  // EM_SPARCV9
#elif defined(__sparc__)
    return 2u;   // EM_SPARC
#elif defined(__powerpc64__)
    return 21u;  // EM_PPC64
#elif defined(__powerpc__)
    return 20u;  // EM_PPC
#elif defined(__mips__)
    return 8u;   // EM_MIPS
#elif defined(__ia64__)
    return 50u;  // EM_IA_64
#elif defined(__alpha__)
    return 0x9026u; // EM_ALPHA (unofficial GNU/Linux Alpha e_machine)
#elif defined(__hppa__)
    return 15u;     // EM_PARISC
#elif defined(__m68k__)
    return 4u;      // EM_68K
#elif defined(__i860__)
    return 7u;      // EM_860
#elif defined(__bfin__)
    return 106u;    // EM_BLACKFIN
#else
    return 0u;
#endif
}

namespace {

template <size_t kWord> struct ElfTypes { using Ehdr = Elf32Ehdr; using Phdr = Elf32Phdr; };
template <> struct ElfTypes<8> { using Ehdr = Elf64Ehdr; using Phdr = Elf64Phdr; };
using HostEhdr = ElfTypes<sizeof(hal::Word)>::Ehdr;
using HostPhdr = ElfTypes<sizeof(hal::Word)>::Phdr;

bool read_ehdr(const ElfFile& file, HostEhdr* eh) {
    if (file.size() < sizeof(HostEhdr) || !file.is_elf() || file.get<uint8_t>(4) != (sizeof(hal::Word) == 8 ? 2 : 1)) return false;
    *eh = file.get<HostEhdr>(0);
    return eh->e_phentsize >= sizeof(HostPhdr) && checked_range(eh->e_phoff, uint64_t{eh->e_phnum} * eh->e_phentsize, file.size());
}

HostPhdr read_phdr(const ElfFile& file, const HostEhdr& eh, uint32_t i) {
    return file.get<HostPhdr>(static_cast<size_t>(eh.e_phoff + uint64_t{i} * eh.e_phentsize));
}

// A read-only segment whose pages are those of the file, and that shares none with another segment. A static PIE
// relocates itself through the loaded pages.
bool left_to_faults(const ElfFile& file, const HostEhdr& eh, uint32_t i) {
    constexpr uint64_t kMask = Pmm::kPageSize - 1u;
    if (file.program() == 0 || eh.e_phnum > kMaxProgramSegments) return false;
    const HostPhdr ph = read_phdr(file, eh, i);
    if (ph.p_type != kPtLoad || ph.p_memsz == 0 || (ph.p_flags & kPfW) != 0 || ph.p_filesz != ph.p_memsz ||
        ((ph.p_offset ^ ph.p_vaddr) & kMask) != 0 || !checked_range(ph.p_offset, ph.p_filesz, file.size())) return false;
    const uint64_t lo = ph.p_vaddr & ~kMask, hi = (uint64_t{ph.p_vaddr} + ph.p_memsz + kMask) & ~kMask;
    bool interp = eh.e_type != kEtDyn;
    for (uint32_t k = 0; k < eh.e_phnum; ++k) {
        const HostPhdr other = read_phdr(file, eh, k);
        interp |= other.p_type == kPtInterp;
        if (k != i && other.p_type == kPtLoad && other.p_memsz != 0 && other.p_vaddr < hi && lo < uint64_t{other.p_vaddr} + other.p_memsz) return false;
    }
    return interp;
}

bool left_to_faults(const ElfFile& file, uint32_t i) {
    HostEhdr eh;
    return file.program() != 0 && read_ehdr(file, &eh) && i < eh.e_phnum && left_to_faults(file, eh, i);
}

} // namespace

bool elf_start_part(const ElfFile& file, uint32_t part, uint64_t* off, uint64_t* len) {
    *off = *len = 0;
    if (part == 0) {
        *len = file.program() == 0 || file.size() < sizeof(HostEhdr) ? file.size() : sizeof(HostEhdr);
        return true;
    }
    HostEhdr eh;
    if (file.program() == 0 || !read_ehdr(file, &eh) || part - 1u > eh.e_phnum) return false;
    if (part == 1) {
        *off = eh.e_phoff, *len = uint64_t{eh.e_phnum} * eh.e_phentsize;
        return true;
    }
    const HostPhdr ph = read_phdr(file, eh, part - 2u);
    if ((ph.p_type == kPtInterp || ph.p_type == kPtLoad) && checked_range(ph.p_offset, ph.p_filesz, file.size()) &&
        !left_to_faults(file, eh, part - 2u)) *off = ph.p_offset, *len = ph.p_filesz;
    return true;
}

bool elf_program_area(const ElfFile& file, uint32_t i, hal::VirtAddr bias, Vma* out) {
    HostEhdr eh;
    if (!left_to_faults(file, i) || !read_ehdr(file, &eh)) return false;
    constexpr uint64_t kMask = Pmm::kPageSize - 1u;
    const HostPhdr ph = read_phdr(file, eh, i);
    const uint8_t flags = static_cast<uint8_t>(((ph.p_flags & kPfR) ? hal::kMapRead : 0u) | ((ph.p_flags & kPfX) ? hal::kMapExec : 0u));
    const uint64_t start = bias + ph.p_vaddr;
    *out = Vma{VmaKind::kFile, flags, 0, Vma::kNoFd, static_cast<uint32_t>(ph.p_offset & ~kMask), Vma::kProgram,
               static_cast<hal::VirtAddr>(start & ~kMask), static_cast<hal::VirtAddr>((start + ph.p_memsz + kMask) & ~kMask)};
    return true;
}

ElfLoadResult load_elf(const hal::HalOps& ops,
                       Pmm& pmm,
                       hal::AspaceId aspace,
                       const ElfFile& file,
                       hal::VirtAddr pie_bias,
                       hal::VirtAddr user_vbase,
                       hal::VirtAddr user_vsize) {
    ElfLoadResult res{};
    res.pages_by_va = !ops.flat_memory;
    if (file.size() < 16 || !file.is_elf()) {
        return res;
    }
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    constexpr uint8_t kHostElfData = 2u; // ELFDATA2MSB
#else
    constexpr uint8_t kHostElfData = 1u; // ELFDATA2LSB
#endif
    if (file.get<uint8_t>(5) != kHostElfData) {
        return res;
    }

    const uint8_t elf_class = file.get<uint8_t>(4);
    if (elf_class == 1 && sizeof(hal::Word) == 4) {
        if (file.size() < sizeof(Elf32Ehdr)) return res;
        const Elf32Ehdr eh = file.get<Elf32Ehdr>(0);
        if (eh.e_machine != host_elf_machine()) return res;
        if (eh.e_type != kEtExec && eh.e_type != kEtDyn) return res;
        if (eh.e_phnum > 0 && eh.e_phentsize < sizeof(Elf32Phdr)) return res;
        const bool is_pie = (eh.e_type == kEtDyn);
        if (ops.flat_memory && is_pie) return res;
        uint64_t bias = is_pie
            ? (pie_bias != 0 ? static_cast<uint64_t>(pie_bias) : 0x10040000ULL)
            : 0ULL;
        Placement place;
        if (ops.flat_memory && !reserve_image<Elf32Phdr>(ops, pmm, file, eh.e_phoff, eh.e_phentsize, eh.e_phnum,
                                                         user_vbase, place, res)) {
            cleanup_loaded_pages(ops, pmm, aspace, res);
            return res;
        }
        auto bias_of = [&](uint64_t va) {
            const Placement::Part* const part = place.part_of(va);
            return part ? part->bias : bias;
        };
        for (uint16_t i = 0; i < eh.e_phnum; ++i) {
            const uint64_t off64 = static_cast<uint64_t>(eh.e_phoff) + static_cast<uint64_t>(i) * eh.e_phentsize;
            if (!checked_range(off64, sizeof(Elf32Phdr), file.size())) {
                cleanup_loaded_pages(ops, pmm, aspace, res);
                return res;
            }
            const Elf32Phdr ph = file.get<Elf32Phdr>(static_cast<size_t>(off64));
            if (ph.p_type == kPtInterp) {
                if (ph.p_filesz == 0 || ph.p_filesz > sizeof(res.interp) ||
                    !checked_range(ph.p_offset, ph.p_filesz, file.size())) {
                    cleanup_loaded_pages(ops, pmm, aspace, res);
                    return res;
                }
                size_t n = 0;
                for (char c; n + 1 < sizeof(res.interp) && n < ph.p_filesz && (c = file.get<char>(static_cast<size_t>(ph.p_offset) + n)) != '\0'; ++n)
                    res.interp[n] = c;
                res.interp[n] = '\0';
                res.has_interp = (n > 0);
                continue;
            }
            if (ph.p_type == kPtPhdr) {
                res.phdr_va = static_cast<hal::VirtAddr>(bias_of(ph.p_vaddr) + ph.p_vaddr);
                continue;
            }
            if (ph.p_type == kPtDynamic) {
                res.dynamic_va = static_cast<hal::VirtAddr>(bias_of(ph.p_vaddr) + ph.p_vaddr);
                continue;
            }
            if (ph.p_type != kPtLoad || ph.p_memsz == 0) continue;
            if (res.phdr_va == 0 && eh.e_phoff >= ph.p_offset &&
                eh.e_phoff < ph.p_offset + ph.p_filesz) {
                res.phdr_va = static_cast<hal::VirtAddr>(bias_of(ph.p_vaddr) + ph.p_vaddr + (eh.e_phoff - ph.p_offset));
            }
            if (!load_segment(ops, pmm, aspace, file,
                              ph.p_offset, ph.p_vaddr, ph.p_filesz, ph.p_memsz,
                              ph.p_flags, bias_of(ph.p_vaddr), static_cast<uint64_t>(user_vbase),
                              static_cast<uint64_t>(user_vsize), left_to_faults(file, i), res)) {
                cleanup_loaded_pages(ops, pmm, aspace, res);
                return res;
            }
        }
        if (is_pie && !res.has_interp && !apply_pie_relocs<uint32_t, Elf32Phdr, Elf32Dyn, Elf32Rel, Elf32Rela>(
                ops, file, eh.e_machine, eh.e_phoff, eh.e_phentsize, eh.e_phnum,
                bias, static_cast<uint64_t>(user_vsize), res)) {
            cleanup_loaded_pages(ops, pmm, aspace, res);
            return res;
        }
        if (ops.flat_memory && !is_pie && !apply_kept_relocs(file, eh, place)) {
            cleanup_loaded_pages(ops, pmm, aspace, res);
            return res;
        }
        const uint64_t entry64 = bias_of(eh.e_entry) + eh.e_entry;
        if (file.lacks_page() || entry64 < bias || entry64 > 0xFFFFFFFFULL) {
            cleanup_loaded_pages(ops, pmm, aspace, res);
            return res;
        }
        if (user_vsize != 0) {
            const uint64_t user_vend = static_cast<uint64_t>(user_vbase) + static_cast<uint64_t>(user_vsize);
            if (user_vend < static_cast<uint64_t>(user_vbase) ||
                entry64 < static_cast<uint64_t>(user_vbase) || entry64 >= user_vend) {
                cleanup_loaded_pages(ops, pmm, aspace, res);
                return res;
            }
        }
        sync_code(ops, res);
        res.is_pie = is_pie;
        res.phent = eh.e_phentsize;
        res.phnum = eh.e_phnum;
        res.load_bias = static_cast<hal::VirtAddr>(bias);
        res.entry = static_cast<hal::VirtAddr>(entry64);
        res.ok = true;
        return res;
    }

    if (elf_class == 2 && sizeof(hal::Word) == 8) {
        if (file.size() < sizeof(Elf64Ehdr)) return res;
        const Elf64Ehdr eh = file.get<Elf64Ehdr>(0);
        if (eh.e_machine != host_elf_machine()) return res;
        if (eh.e_type != kEtExec && eh.e_type != kEtDyn) return res;
        if (eh.e_phnum > 0 && eh.e_phentsize < sizeof(Elf64Phdr)) return res;
        const bool is_pie = (eh.e_type == kEtDyn);
        if (ops.flat_memory && is_pie) return res;
        const uint64_t bias = is_pie
            ? (pie_bias != 0 ? static_cast<uint64_t>(pie_bias) : 0x0000001000040000ULL)
            : 0ULL;
        for (uint16_t i = 0; i < eh.e_phnum; ++i) {
            const uint64_t off64 = eh.e_phoff + static_cast<uint64_t>(i) * eh.e_phentsize;
            if (off64 < eh.e_phoff || !checked_range(off64, sizeof(Elf64Phdr), file.size())) {
                cleanup_loaded_pages(ops, pmm, aspace, res);
                return res;
            }
            const Elf64Phdr ph = file.get<Elf64Phdr>(static_cast<size_t>(off64));
            if (ph.p_type == kPtInterp) {
                if (ph.p_filesz == 0 || ph.p_filesz > sizeof(res.interp) ||
                    !checked_range(ph.p_offset, ph.p_filesz, file.size())) {
                    cleanup_loaded_pages(ops, pmm, aspace, res);
                    return res;
                }
                size_t n = 0;
                for (char c; n + 1 < sizeof(res.interp) && n < ph.p_filesz && (c = file.get<char>(static_cast<size_t>(ph.p_offset) + n)) != '\0'; ++n)
                    res.interp[n] = c;
                res.interp[n] = '\0';
                res.has_interp = (n > 0);
                continue;
            }
            if (ph.p_type == kPtPhdr) {
                res.phdr_va = static_cast<hal::VirtAddr>(bias + ph.p_vaddr);
                continue;
            }
            if (ph.p_type == kPtDynamic) {
                res.dynamic_va = static_cast<hal::VirtAddr>(bias + ph.p_vaddr);
                continue;
            }
            if (ph.p_type != kPtLoad || ph.p_memsz == 0) continue;
            if (res.phdr_va == 0 && eh.e_phoff >= ph.p_offset &&
                eh.e_phoff < ph.p_offset + ph.p_filesz) {
                res.phdr_va = static_cast<hal::VirtAddr>(bias + ph.p_vaddr + (eh.e_phoff - ph.p_offset));
            }
            if (!load_segment(ops, pmm, aspace, file,
                              ph.p_offset, ph.p_vaddr, ph.p_filesz, ph.p_memsz,
                              ph.p_flags, bias, static_cast<uint64_t>(user_vbase),
                              static_cast<uint64_t>(user_vsize), left_to_faults(file, i), res)) {
                cleanup_loaded_pages(ops, pmm, aspace, res);
                return res;
            }
        }
        if (is_pie && !res.has_interp && !apply_pie_relocs<uint64_t, Elf64Phdr, Elf64Dyn, Elf64Rel, Elf64Rela>(
                ops, file, eh.e_machine, eh.e_phoff, eh.e_phentsize, eh.e_phnum,
                bias, static_cast<uint64_t>(user_vsize), res)) {
            cleanup_loaded_pages(ops, pmm, aspace, res);
            return res;
        }
        const uint64_t entry64 = bias + eh.e_entry;
        if (file.lacks_page() || entry64 < bias || (entry64 >> 47) != 0) {
            cleanup_loaded_pages(ops, pmm, aspace, res);
            return res;
        }
        if (user_vsize != 0) {
            const uint64_t user_vend = static_cast<uint64_t>(user_vbase) + static_cast<uint64_t>(user_vsize);
            if (user_vend < static_cast<uint64_t>(user_vbase) ||
                entry64 < static_cast<uint64_t>(user_vbase) || entry64 >= user_vend) {
                cleanup_loaded_pages(ops, pmm, aspace, res);
                return res;
            }
        }
        sync_code(ops, res);
        res.is_pie = is_pie;
        res.phent = eh.e_phentsize;
        res.phnum = eh.e_phnum;
        res.load_bias = static_cast<hal::VirtAddr>(bias);
        res.entry = static_cast<hal::VirtAddr>(entry64);
        res.ok = true;
        return res;
    }

    return res;
}

} // namespace kern
