// Arm Mali GPU page tables (AArch64 stage-1 format, 4 KiB granule) and address space commands
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "drivers/mali-common/regs.h"
#include "usr/usr.h"

namespace fb::mali_common {

// Descriptor bits (Arm ARM D8.3; Linux io-pgtable-arm ARM_64_LPAE_S1 and ARM_MALI_LPAE)
constexpr uint64_t kPteBlock      = 1u; // leaf entry type for ARM_MALI_LPAE (Midgard level 3)
constexpr uint64_t kPteValid      = 3u; // a table at levels 0 to 2, and a page at level 3 for AArch64 S1
constexpr uint64_t pte_attr_index(uint32_t n) { return uint64_t(n & 7u) << 2; }
constexpr uint64_t kPteUnpriv     = 1ull << 6;
constexpr uint64_t kPteReadOnly   = 1ull << 7;
constexpr uint64_t kPteHapRead    = 1ull << 6; // ARM_MALI_LPAE stage-2-style read permission
constexpr uint64_t kPteHapWrite   = 2ull << 6; // ARM_MALI_LPAE stage-2-style write permission
constexpr uint64_t kPteHapRw      = kPteHapRead | kPteHapWrite;
constexpr uint64_t kPteShOuter    = 2ull << 8;
constexpr uint64_t kPteShInner    = 3ull << 8;
constexpr uint64_t kPteAccess     = 1ull << 10;
constexpr uint64_t kPteNoExec     = 3ull << 53; // PXN and UXN
constexpr uint64_t kPteAddrMask   = 0x0000FFFFFFFFF000ull;
constexpr uint64_t kPageBytes     = 4096u;

// A zeroed 4 KiB table page the GPU can read: CPU pointer and bus address
struct TablePage {
    uint64_t* cpu = nullptr;
    uint64_t bus = 0;
};

// Tables are allocated on demand through alloc and given back through release by destroy().
class PageTable {
public:
    using Alloc = bool (*)(void* ctx, TablePage& out);
    using Release = void (*)(void* ctx, const TablePage& page);

    PageTable() = default;
    PageTable(const PageTable&) = delete;
    PageTable& operator=(const PageTable&) = delete;
    ~PageTable() { destroy(); }

    // 48-bit GPU VA, four levels. Pass leaf_type = kPteBlock for Midgard ARM_MALI_LPAE.
    bool init(Alloc alloc, Release release, void* ctx, uint64_t leaf_type = kPteValid) {
        destroy();
        alloc_ = alloc, release_ = release, ctx_ = ctx, leaf_type_ = leaf_type;
        root_ = node(0);
        return root_ != nullptr;
    }

    uint64_t root_bus() const { return root_ ? root_->page.bus : 0; }
    size_t table_pages() const { return pages_; }

    // Contiguous bytes from pa at va; on failure the pages mapped so far stay mapped.
    bool map(uint64_t va, uint64_t pa, uint64_t bytes, uint64_t attrs) {
        if (((va | pa | bytes) & (kPageBytes - 1)) || !in_range(va, bytes)) return false;
        for (uint64_t off = 0; off < bytes; off += kPageBytes)
            if (!set(va + off, ((pa + off) & kPteAddrMask) | attrs | leaf_type_)) return false;
        return true;
    }

    // count pages, each from its own bus address, from va on
    bool map_pages(uint64_t va, const uint64_t* pa, size_t count, uint64_t attrs) {
        if ((va & (kPageBytes - 1)) || !in_range(va, uint64_t(count) * kPageBytes)) return false;
        for (size_t i = 0; i < count; ++i)
            if ((pa[i] & (kPageBytes - 1)) || !set(va + i * kPageBytes, (pa[i] & kPteAddrMask) | attrs | leaf_type_))
                return false;
        return true;
    }

    // Clears the entries; the GPU sees it after a flush of the range (lock, FLUSH_PT or FLUSH_MEM, unlock).
    void unmap(uint64_t va, uint64_t bytes) {
        for (uint64_t off = 0; off < bytes; off += kPageBytes)
            if (uint64_t* e = find(va + off)) *e = 0;
    }

    void destroy() {
        if (root_) drop(root_);
        root_ = nullptr;
        pages_ = 0;
    }

private:
    static constexpr uint32_t kVaBits = 48;

    struct Node {
        TablePage page;
        Node** child; // levels 0 to 2 only
    };

    static uint32_t index(uint64_t va, uint32_t level) { return uint32_t(va >> (39 - 9 * level)) & 0x1FFu; }

    bool in_range(uint64_t va, uint64_t bytes) const {
        const uint64_t end = 1ull << kVaBits;
        return root_ && va < end && bytes <= end - va;
    }

    Node* node(uint32_t level) {
        TablePage p{};
        if (!alloc_ || !alloc_(ctx_, p) || !p.cpu || (p.bus & (kPageBytes - 1))) return nullptr;
        auto* n = static_cast<Node*>(usr::malloc(sizeof(Node)));
        Node** child = level < 3 ? static_cast<Node**>(usr::malloc(512 * sizeof(Node*))) : nullptr;
        if (!n || (level < 3 && !child)) {
            usr::free(n);
            usr::free(child);
            if (release_) release_(ctx_, p);
            return nullptr;
        }
        if (child) __builtin_memset(child, 0, 512 * sizeof(Node*));
        n->page = p, n->child = child;
        ++pages_;
        return n;
    }

    void drop(Node* n) {
        if (n->child) {
            for (uint32_t i = 0; i < 512; ++i)
                if (n->child[i]) drop(n->child[i]);
            usr::free(n->child);
        }
        if (release_) release_(ctx_, n->page);
        usr::free(n);
    }

    uint64_t* find(uint64_t va) const {
        if (!root_ || va >> kVaBits) return nullptr;
        const Node* n = root_;
        for (uint32_t level = 0; level < 3 && n; ++level) n = n->child[index(va, level)];
        return n ? n->page.cpu + index(va, 3) : nullptr;
    }

    uint64_t* leaf(uint64_t va) {
        Node* n = root_;
        for (uint32_t level = 0; level < 3; ++level) {
            const uint32_t i = index(va, level);
            if (!n->child[i]) {
                Node* c = node(level + 1);
                if (!c) return nullptr;
                n->child[i] = c;
                n->page.cpu[i] = abi::cpu_to_le64((c->page.bus & kPteAddrMask) | kPteValid);
            }
            n = n->child[i];
        }
        return n->page.cpu + index(va, 3);
    }

    bool set(uint64_t va, uint64_t pte) {
        uint64_t* e = leaf(va);
        if (!e) return false;
        *e = abi::cpu_to_le64(pte);
        return true;
    }

    Node* root_ = nullptr;
    Alloc alloc_ = nullptr;
    Release release_ = nullptr;
    void* ctx_ = nullptr;
    uint64_t leaf_type_ = kPteValid;
    size_t pages_ = 0;
};

// AS_LOCKADDR: the naturally aligned power-of-two block of at least 32 KiB around [start, start + bytes)
inline uint64_t lock_region(uint64_t start, uint64_t bytes) {
    if (!bytes) return 0;
    const uint64_t diff = start ^ (start + bytes - 1);
    uint32_t log2 = diff ? 64u - uint32_t(__builtin_clzll(diff)) : 0u;
    if (log2 < 15u) log2 = 15u;
    return (start & ~((1ull << log2) - 1)) | (log2 - 1u);
}

// Translation registers of an address space; they take effect with AS_COMMAND_UPDATE.
inline void as_setup(const Mmio& m, uint32_t as, uint64_t transtab, uint64_t memattr, uint64_t transcfg) {
    m.wr(as_reg(as, kAsMemattrLo), uint32_t(memattr));
    m.wr(as_reg(as, kAsMemattrHi), uint32_t(memattr >> 32));
    m.wr(as_reg(as, kAsTranstabLo), uint32_t(transtab));
    m.wr(as_reg(as, kAsTranstabHi), uint32_t(transtab >> 32));
    m.wr(as_reg(as, kAsTranscfgLo), uint32_t(transcfg));
    m.wr(as_reg(as, kAsTranscfgHi), uint32_t(transcfg >> 32));
}

inline bool as_wait(const Mmio& m, uint32_t as, uint32_t spins) {
    for (uint32_t i = 0; i < spins; ++i)
        if ((m.rd(as_reg(as, kAsStatus)) & kAsStatusActive) == 0) return true;
    return false;
}

inline bool as_command(const Mmio& m, uint32_t as, uint32_t cmd, uint32_t spins) {
    m.wr(as_reg(as, kAsCommand), cmd);
    return as_wait(m, as, spins);
}

} // namespace fb::mali_common
