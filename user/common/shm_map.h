// Kernel-placed SHM mappings: sorted growable id maps and a single client window
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "ring_client.h"

namespace usr {

// Growable id -> T map sorted by id, for trivially copyable T. Storage comes straight
// from kMap, so it works in every process without a heap.
template<class T>
class IdMap {
public:
    struct Slot {
        uint32_t id;
        T val;
    };

    size_t size() const { return n_; }
    Slot& operator[](size_t i) { return s_[i]; }
    const Slot& operator[](size_t i) const { return s_[i]; }

    T* find(uint32_t id) {
        const size_t i = lower(id);
        return (i < n_ && s_[i].id == id) ? &s_[i].val : nullptr;
    }
    const T* find(uint32_t id) const { return const_cast<IdMap*>(this)->find(id); }

    // Inserts v under id unless present; returns the stored value or nullptr when out of memory.
    T* insert(abi::IoRing& ring, uint32_t id, const T& v) {
        const size_t i = lower(id);
        if (i < n_ && s_[i].id == id) return &s_[i].val;
        if (n_ == cap_ && !grow(ring)) return nullptr;
        for (size_t j = n_; j > i; --j) s_[j] = s_[j - 1u];
        s_[i] = Slot{id, v};
        ++n_;
        return &s_[i].val;
    }

    bool erase(uint32_t id) {
        const size_t i = lower(id);
        if (i >= n_ || s_[i].id != id) return false;
        for (size_t j = i + 1u; j < n_; ++j) s_[j - 1u] = s_[j];
        --n_;
        return true;
    }

    // Returns the storage to the kernel.
    void reset(abi::IoRing& ring) {
        if (s_) {
            ring_call(ring, make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(s_),
                                     static_cast<uint32_t>(cap_ * sizeof(Slot)), 0, 205));
        }
        s_ = nullptr;
        n_ = cap_ = 0;
    }

private:
    size_t lower(uint32_t id) const {
        size_t lo = 0, hi = n_;
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2u;
            if (s_[mid].id < id) lo = mid + 1u; else hi = mid;
        }
        return lo;
    }

    bool grow(abi::IoRing& ring) {
        const size_t bytes = cap_ ? cap_ * 2u * sizeof(Slot) : (sizeof(Slot) > 4096u ? sizeof(Slot) : 4096u);
        uint64_t va = 0;
        abi::Sqe sqe = make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(bytes),
                                abi::kProtRead | abi::kProtWrite, 204);
        sqe.aux[0] = reinterpret_cast<uintptr_t>(&va);
        if (ring_call(ring, sqe) != 0 || va == 0) return false;
        auto* ns = reinterpret_cast<Slot*>(static_cast<uintptr_t>(va));
        for (size_t j = 0; j < n_; ++j) ns[j] = s_[j];
        if (s_) {
            ring_call(ring, make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(s_),
                                     static_cast<uint32_t>(cap_ * sizeof(Slot)), 0, 205));
        }
        s_ = ns;
        cap_ = bytes / sizeof(Slot);
        return true;
    }

    Slot* s_ = nullptr;
    size_t n_ = 0;
    size_t cap_ = 0;
};

// Persistent SHM mappings at kernel-chosen VAs, looked up by id. Those whose creator has ended or dropped the object
// go away as others come.
class ShmVaMap {
public:
    struct Mapping {
        uintptr_t va;
        uint32_t bytes; // requested mapping length, 0 = whole object
        uint32_t owner; // caller-defined tag, e.g. the client pid: the caller unmaps it; 0 = none
        uint64_t size;  // mapped length, at most the object's
    };

    size_t size() const { return m_.size(); }
    const IdMap<Mapping>::Slot& operator[](size_t i) const { return m_[i]; }
    Mapping* entry(uint32_t id) { return m_.find(id); }

    uintptr_t find(uint32_t id) const {
        const Mapping* e = m_.find(id);
        return e ? e->va : 0;
    }

    // VA of id, mapped on first use (len 0 = whole object); nullptr on failure.
    char* map(abi::IoRing& ring, uint32_t id, uint32_t len = 4096, uint32_t flags = 0) {
        if (id == 0) return nullptr;
        if (const Mapping* e = m_.find(id)) {
            if (e->bytes == 0 || (len != 0 && len <= e->bytes)) return reinterpret_cast<char*>(e->va);
            if (!unmap(ring, id)) return nullptr;
        }
        drop_given_up(ring);
        uint64_t size = 0;
        const uintptr_t va = shm_map(ring, id, len, flags, &size);
        if (va == 0) return nullptr;
        if (!m_.insert(ring, id, Mapping{va, len, 0, size})) {
            shm_unmap(ring, id);
            return nullptr;
        }
        return reinterpret_cast<char*>(va);
    }

    // Bounds-checked slice inside a client-provided SHM object (maps whole object and validates [off, off + len)).
    char* slice(abi::IoRing& ring, uint32_t id, uint32_t off, uint32_t len, uint32_t flags = 0) {
        char* base = map(ring, id, 0, flags);
        if (!base) return nullptr;
        const Mapping* e = m_.find(id);
        if (!e || static_cast<uint64_t>(off) > e->size || static_cast<uint64_t>(len) > e->size - off) {
            return nullptr;
        }
        return base + off;
    }

    bool unmap(abi::IoRing& ring, uint32_t id) {
        return m_.erase(id) && shm_unmap(ring, id) == 0;
    }

    // Unmaps every object and returns the map storage.
    void unmap_all(abi::IoRing& ring) {
        while (m_.size() > 0) unmap(ring, m_[m_.size() - 1u].id);
        m_.reset(ring);
    }

private:
    // A few in turn for each new one: cheap, and more than can come
    void drop_given_up(abi::IoRing& ring) {
        for (size_t n = m_.size() < 8u ? m_.size() : 8u; n > 0; --n) {
            if (look_ >= m_.size()) look_ = 0;
            const uint32_t id = m_[look_].id;
            if (m_[look_].val.owner == 0 && shm_unmap(ring, id, abi::kShmGivenUp) == 0) m_.erase(id);
            else ++look_;
        }
    }

    IdMap<Mapping> m_;
    size_t look_ = 0;
};

// One live client mapping at a kernel-chosen VA, replaced when another id is requested.
// Holding one mapping per client would pin every short-lived command's SHM object indefinitely.
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__mips__)
constexpr uint32_t kClientShmWindow = 262144u;
#else
constexpr uint32_t kClientShmWindow = 65536u;
#endif
constexpr uint32_t kSocketShm = 69632u; // the buffer of a libc socket: holds the largest IPv6 UDP record (20 + 65527)

struct ClientShmWindow {
    uint32_t window = kClientShmWindow; // bytes mapped at most, 0 = whole object
    uint32_t id = 0;
    uint64_t bytes = 0; // mapped length, capped to the object size by the kernel
    uintptr_t va = 0;

    void reset(abi::IoRing& ring) {
        if (id) (void)shm_unmap(ring, id);
        id = 0;
        bytes = 0;
        va = 0;
    }

    char* map(abi::IoRing& ring, uint32_t want, uint32_t offset = 0, uint32_t len = 0) {
        if (!want) return nullptr;
        if (want != id) {
            if (id && shm_unmap(ring, id) != 0) return nullptr;
            id = 0;
            bytes = 0;
            va = shm_map(ring, want, window, 0, &bytes);
            if (va == 0) return nullptr;
            id = want;
        }
        if (offset > bytes || len > bytes - offset) return nullptr;
        return reinterpret_cast<char*>(va);
    }
};

// A shared page for reading from services, which answer only through shared memory.
class SharedPage {
public:
    explicit SharedPage(abi::IoRing& ring) : ring_(ring) {}
    ~SharedPage() { if (id_ > 0) (void)shm_unmap(ring_, static_cast<uint32_t>(id_)); }
    SharedPage(const SharedPage&) = delete;
    SharedPage& operator=(const SharedPage&) = delete;

    static constexpr uint32_t kBytes = 4096;

    // Up to len bytes of fd from offset at; they stay in data() until the next read. 0 at the end.
    // Without wait it may also be kErrAgain.
    int32_t read(int32_t fd, uint64_t at, bool wait = true, uint32_t len = kBytes) {
        if (!va_) {
            if (id_ <= 0) id_ = ring_call(ring_, make_sqe(abi::OpCode::kShmCreate, 0, 0, kBytes, 0, 206));
            if (id_ <= 0) return id_ < 0 ? id_ : static_cast<int32_t>(abi::kErrNoMem);
            va_ = shm_map(ring_, static_cast<uint32_t>(id_), kBytes);
            if (!va_) return abi::kErrNoMem;
        }
        abi::Sqe q = make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, len < kBytes ? len : kBytes, 0, 207);
        q.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply; // an empty reply is the end
        q.aux[0] = static_cast<uint32_t>(id_);
        q.aux[1] = at;
        return wait ? call_service(ring_, q) : ring_call(ring_, q);
    }
    int32_t write(int32_t fd, const void* buf, uint32_t len, uint64_t at = 0) {
        if (len > kBytes) return abi::kErrInval;
        if (!va_) {
            if (id_ <= 0) id_ = ring_call(ring_, make_sqe(abi::OpCode::kShmCreate, 0, 0, kBytes, 0, 206));
            if (id_ <= 0) return id_ < 0 ? id_ : static_cast<int32_t>(abi::kErrNoMem);
            va_ = shm_map(ring_, static_cast<uint32_t>(id_), kBytes);
            if (!va_) return abi::kErrNoMem;
        }
        if (len) __builtin_memcpy(reinterpret_cast<void*>(va_), buf, len);
        abi::Sqe q = make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), 0, len, 0, 208);
        q.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        q.aux[0] = static_cast<uint32_t>(id_);
        q.aux[1] = at;
        return call_service(ring_, q);
    }
    const char* data() const { return reinterpret_cast<const char*>(va_); }

private:
    abi::IoRing& ring_;
    int32_t id_ = 0;
    uintptr_t va_ = 0;
};

template<uint32_t WindowBytes = kClientShmWindow>
inline char* map_client_shm(abi::IoRing& ring, uint32_t id, uint32_t offset = 0, uint32_t len = 0) {
    if (!id) return nullptr;
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__mips__)
    constexpr size_t kSlots = 16u;
#else
    constexpr size_t kSlots = 2u;
#endif
    struct Slot {
        uint32_t id = 0;
        uint64_t bytes = 0;
        uintptr_t va = 0;
        uint32_t age = 0;
    };
    static Slot slots[kSlots]{};
    static uint32_t tick = 0;
    ++tick;

    size_t hit = kSlots;
    size_t empty = kSlots;
    size_t victim = 0;
    for (size_t i = 0; i < kSlots; ++i) {
        if (slots[i].id == id) { hit = i; break; }
        if (slots[i].id == 0 && empty == kSlots) empty = i;
        if (slots[i].age < slots[victim].age) victim = i;
    }
    if (hit < kSlots) {
        Slot& s = slots[hit];
        if (offset <= s.bytes && len <= s.bytes - offset) {
            s.age = tick;
            return reinterpret_cast<char*>(s.va);
        }
        if (WindowBytes == 0) return nullptr;
        // Remap whole object if requested range exceeds cached window.
        if (shm_unmap(ring, s.id) != 0) return nullptr;
        s = Slot{};
        empty = hit;
    }
    size_t use = empty;
    if (use == kSlots) {
        // Prefer reclaiming a slot whose creator already dropped the SHM object.
        for (size_t i = 0; i < kSlots; ++i) {
            if (slots[i].id && shm_unmap(ring, slots[i].id, abi::kShmGivenUp) == 0) {
                slots[i] = Slot{};
                use = i;
                break;
            }
        }
    }
    if (use == kSlots) {
        use = victim;
        if (slots[use].id && shm_unmap(ring, slots[use].id) != 0) return nullptr;
        slots[use] = Slot{};
    }
    const uint32_t req_win = (WindowBytes != 0 && (offset > WindowBytes || len > WindowBytes - offset)) ? 0u : WindowBytes;
    uint64_t bytes = 0;
    const uintptr_t va = shm_map(ring, id, req_win, 0, &bytes);
    if (va == 0) return nullptr;
    slots[use] = Slot{id, bytes, va, tick};
    if (offset > bytes || len > bytes - offset) return nullptr;
    return reinterpret_cast<char*>(va);
}

} // namespace usr
