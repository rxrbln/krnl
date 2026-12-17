// Two-level segregated fit heap: O(1) allocate, free and coalesce over pools the caller maps
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace heap {

class Tlsf {
    struct alignas(16) Hdr {
        size_t prev_size; // payload size of the previous block, valid while kPrevFree is set
        size_t size;      // payload size | flags
    };
    struct Link { // at the end of the payload of a listed block
        Hdr* next;
        Hdr* prev;
    };

public:
    static constexpr size_t kAlign = 16;

    // Blocks that are freed together, or kept. The ring starts and ends at a header without a block.
    class List {
        friend class Tlsf;
        Hdr head_{0, kAlign | kListed};
        [[maybe_unused]] alignas(16) uint8_t end_[kAlign]{};

    public:
        List() { link(&head_)->next = link(&head_)->prev = &head_; }
        List(const List&) = delete;
        List& operator=(const List&) = delete;
        bool empty() const { return link(&head_)->next == &head_; }
    };

    // Adds [mem, mem + bytes) as a pool; bytes must cover the pool, block and sentinel headers.
    bool add_pool(void* mem, size_t bytes) {
        const uintptr_t start = (reinterpret_cast<uintptr_t>(mem) + kAlign - 1) & ~uintptr_t{kAlign - 1};
        const uintptr_t end = (reinterpret_cast<uintptr_t>(mem) + bytes) & ~uintptr_t{kAlign - 1};
        if (end <= start || end - start < sizeof(Pool) + 2 * sizeof(Hdr) + kMinBlock) return false;
        auto* pool = reinterpret_cast<Pool*>(start);
        pool->next = pools_;
        pool->end = end;
        pools_ = pool;
        Hdr* blk = first_block(pool);
        const size_t size = end - reinterpret_cast<uintptr_t>(blk) - 2 * sizeof(Hdr);
        blk->prev_size = 0;
        blk->size = size | kFree;
        Hdr* tail = next_phys(blk);
        tail->prev_size = size;
        tail->size = kPrevFree; // zero-sized used sentinel ends the pool
        insert(blk);
        return true;
    }

    void* alloc(size_t n, List* list = nullptr) {
        const size_t req = request(n, list ? sizeof(Link) : 0);
        if (!req) return nullptr;
        Hdr* blk = find(req);
        if (!blk) return nullptr;
        remove(blk);
        void* p = use(blk, req);
        if (list) enlist(blk, link(&list->head_)->prev);
        return p;
    }

    // The blocks of the list become those of `to`, or ordinary ones.
    void keep(List& list, List* to = nullptr) {
        Hdr* const head = &list.head_;
        if (!to) {
            for (Hdr *h = link(head)->next, *next; h != head; h = next) next = link(h)->next, h->size &= ~kListed;
        } else if (!list.empty()) {
            Hdr *const first = link(head)->next, *const last = link(head)->prev, *const at = link(&to->head_)->prev;
            link(at)->next = first, link(first)->prev = at;
            link(last)->next = &to->head_, link(&to->head_)->prev = last;
        }
        link(head)->next = link(head)->prev = head;
    }
    void release_all(List& list) {
        while (!list.empty()) release(link(&list.head_)->next + 1);
    }

    void release(void* p) {
        if (!p || !owns(p)) return;
        Hdr* blk = hdr(p);
        if (blk->size & kFree) return;
        if (blk->size & kListed) delist(blk);
        blk->size |= kFree;
        if (blk->size & kPrevFree) {
            Hdr* prev = prev_phys(blk);
            remove(prev);
            prev->size += sizeof(Hdr) + size_of(blk);
            blk = prev;
        }
        Hdr* next = next_phys(blk);
        if (next->size & kFree) {
            remove(next);
            blk->size += sizeof(Hdr) + size_of(next);
            next = next_phys(blk);
        }
        next->size |= kPrevFree;
        next->prev_size = size_of(blk);
        insert(blk);
    }

    // Grows in place into a free neighbour when possible; returns nullptr when a move is needed. The block stays in its list.
    void* resize(void* p, size_t n) {
        if (!owns(p)) return nullptr;
        Hdr* blk = hdr(p);
        const bool listed = blk->size & kListed;
        const size_t req = request(n, listed ? sizeof(Link) : 0);
        if (!req) return nullptr;
        if (size_of(blk) >= req) return p;
        Hdr* next = next_phys(blk);
        if (!(next->size & kFree) || size_of(blk) + sizeof(Hdr) + size_of(next) < req) return nullptr;
        Hdr* const before = listed ? delist(blk) : nullptr; // the link is at the end, which moves
        remove(next);
        blk->size += sizeof(Hdr) + size_of(next);
        next_phys(blk)->size &= ~kPrevFree;
        (void)use(blk, req);
        if (listed) enlist(blk, before);
        return p;
    }

    size_t usable(const void* p) const {
        return owns(p) ? size_of(hdr(p)) - (hdr(p)->size & kListed ? sizeof(Link) : 0) : 0;
    }

    bool owns(const void* p) const {
        const auto a = reinterpret_cast<uintptr_t>(p);
        for (const Pool* pool = pools_; pool; pool = pool->next)
            if (a > reinterpret_cast<uintptr_t>(pool) && a < pool->end) return true;
        return false;
    }

    // Pool bytes needed so that one block of n bytes fits.
    static size_t pool_bytes_for(size_t n) {
        const size_t req = request(n, sizeof(Link));
        return req ? req + (req >> kSlLog2) + sizeof(Pool) + 2 * sizeof(Hdr) + kAlign : 0;
    }

private:
    struct FreeLinks {
        Hdr* next;
        Hdr* prev;
    };
    struct alignas(16) Pool {
        Pool* next;
        uintptr_t end;
    };

    static constexpr size_t kFree = 1, kPrevFree = 2, kListed = 4, kFlags = kFree | kPrevFree | kListed;
    static constexpr size_t kMinBlock = kAlign;
    static constexpr unsigned kSlLog2 = 4, kSlCount = 1u << kSlLog2;
    static constexpr unsigned kSmallLog2 = 8; // below 256 bytes: 16 linear 16-byte classes
    static constexpr unsigned kMaxLog2 = sizeof(size_t) == 8 ? 40 : 31;
    static constexpr unsigned kFlCount = kMaxLog2 - kSmallLog2 + 2;

    static_assert(sizeof(Hdr) == kAlign, "block header keeps payloads aligned");
    static_assert(kFlCount <= 64, "first-level bitmap width");

    Pool* pools_ = nullptr;
    uint64_t fl_map_ = 0;
    uint32_t sl_map_[kFlCount] = {};
    Hdr* heads_[kFlCount][kSlCount] = {};

    static unsigned msb(size_t x) { return 63u - static_cast<unsigned>(__builtin_clzll(x)); }
    static size_t size_of(const Hdr* h) { return h->size & ~kFlags; }
    static Hdr* hdr(const void* p) { return const_cast<Hdr*>(static_cast<const Hdr*>(p) - 1); }
    static Link* link(const Hdr* h) { return reinterpret_cast<Link*>(reinterpret_cast<uintptr_t>(h + 1) + size_of(h)) - 1; }
    static FreeLinks* links(Hdr* h) { return reinterpret_cast<FreeLinks*>(h + 1); }
    static Hdr* next_phys(Hdr* h) { return reinterpret_cast<Hdr*>(reinterpret_cast<uint8_t*>(h + 1) + size_of(h)); }
    static Hdr* prev_phys(Hdr* h) { return reinterpret_cast<Hdr*>(reinterpret_cast<uint8_t*>(h) - h->prev_size) - 1; }
    static Hdr* first_block(Pool* p) { return reinterpret_cast<Hdr*>(p + 1); }

    static size_t request(size_t n, size_t extra) {
        if (n > (size_t{1} << kMaxLog2) - (size_t{1} << (kMaxLog2 - kSlLog2)) - extra) return 0;
        const size_t r = (n + extra + kAlign - 1) & ~(kAlign - 1);
        return r < kMinBlock ? kMinBlock : r;
    }

    static void mapping(size_t size, unsigned& fl, unsigned& sl) {
        if (size < (size_t{1} << kSmallLog2)) {
            fl = 0;
            sl = static_cast<unsigned>(size / (size_t{1} << (kSmallLog2 - kSlLog2)));
        } else {
            const unsigned m = msb(size);
            fl = m - kSmallLog2 + 1;
            sl = static_cast<unsigned>(size >> (m - kSlLog2)) ^ kSlCount;
        }
    }

    // First block of a class whose every member is at least size bytes.
    Hdr* find(size_t size) {
        if (size >= (size_t{1} << kSmallLog2)) size += (size_t{1} << (msb(size) - kSlLog2)) - 1;
        unsigned fl, sl;
        mapping(size, fl, sl);
        if (fl >= kFlCount) return nullptr;
        uint32_t sm = sl_map_[fl] & (~0u << sl);
        if (!sm) {
            const uint64_t fm = fl + 1 < 64 ? fl_map_ & (~uint64_t{0} << (fl + 1)) : 0;
            if (!fm) return nullptr;
            fl = static_cast<unsigned>(__builtin_ctzll(fm));
            sm = sl_map_[fl];
        }
        return heads_[fl][__builtin_ctz(sm)];
    }

    void insert(Hdr* h) {
        unsigned fl, sl;
        mapping(size_of(h), fl, sl);
        FreeLinks* l = links(h);
        l->prev = nullptr;
        l->next = heads_[fl][sl];
        if (l->next) links(l->next)->prev = h;
        heads_[fl][sl] = h;
        fl_map_ |= uint64_t{1} << fl;
        sl_map_[fl] |= 1u << sl;
    }

    void remove(Hdr* h) {
        unsigned fl, sl;
        mapping(size_of(h), fl, sl);
        FreeLinks* l = links(h);
        if (l->next) links(l->next)->prev = l->prev;
        if (l->prev) links(l->prev)->next = l->next;
        else heads_[fl][sl] = l->next;
        if (!heads_[fl][sl]) {
            sl_map_[fl] &= ~(1u << sl);
            if (!sl_map_[fl]) fl_map_ &= ~(uint64_t{1} << fl);
        }
    }

    static void enlist(Hdr* h, Hdr* after) {
        h->size |= kListed;
        Hdr* const next = link(after)->next;
        *link(h) = {next, after};
        link(after)->next = h, link(next)->prev = h;
    }
    // Returns the block before it.
    static Hdr* delist(Hdr* h) {
        const Link l = *link(h);
        link(l.prev)->next = l.next, link(l.next)->prev = l.prev;
        h->size &= ~kListed;
        return l.prev;
    }

    // Marks a free-list-detached block used at req bytes, returning any tail to the free lists.
    void* use(Hdr* blk, size_t req) {
        const size_t size = size_of(blk);
        blk->size &= ~kFree;
        if (size >= req + sizeof(Hdr) + kMinBlock) {
            blk->size = req | (blk->size & kPrevFree);
            Hdr* rest = next_phys(blk);
            rest->size = (size - req - sizeof(Hdr)) | kFree;
            Hdr* after = next_phys(rest);
            after->prev_size = size_of(rest);
            after->size |= kPrevFree;
            insert(rest);
        } else {
            next_phys(blk)->size &= ~kPrevFree;
        }
        return blk + 1;
    }
};

} // namespace heap
