// Cache of the software GPU's JIT-compiled functions by key, without a limit on the number of entries
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "codegen/jit.h"
#include "codegen/target.h"
#include "comp/compile.h"
#include "comp/ir.h"
#include "core/mem.h"
#include "core/util/jit_target.h"

#include <atomic>
#include <memory>
#include <stdint.h>

namespace gpu::sw {

// Lookups take no lock; entries are added under one and never move or go away. Failed compilations are cached too.
class JitCache {
    struct Entry {
        uint64_t key = 0;
        JitImage img;
        Obj obj;
        void* fn = nullptr;
        Entry* next = nullptr;
    };
    static constexpr uint32_t kBuckets = 64; // chains grow without limit
    std::atomic<Entry*> bucket_[kBuckets] = {};
    std::atomic_flag lock_ = ATOMIC_FLAG_INIT;
    const bool contract_; // a * b + c into fused multiply-adds where the ISA has them: results differ between ISAs

    static uint32_t hash(uint64_t key) { return static_cast<uint32_t>((key * 0x9e3779b97f4a7c15ull) >> 58); }
    const Entry* find(uint64_t key) const {
        for (const Entry* e = bucket_[hash(key)].load(std::memory_order_acquire); e; e = e->next)
            if (e->key == key) return e;
        return nullptr;
    }

public:
    constexpr explicit JitCache(bool contract = false) : contract_(contract) {}
    // Function sym of the module that emit(IRModule&, const Target&) builds for key, null if it cannot be built
    template <class Emit> void* get(uint64_t key, const char* sym, Emit&& emit) {
        if (const Entry* e = find(key)) return e->fn;
        while (lock_.test_and_set(std::memory_order_acquire))
            ;
        struct Unlock {
            std::atomic_flag& f;
            ~Unlock() { f.clear(std::memory_order_release); }
        } guard{lock_};
        if (const Entry* e = find(key)) return e->fn;
        Entry* e = gpu::make<Entry>();
        if (!e) return nullptr;
        e->key = key;
        const std::unique_ptr<Target> owned = jit_host_target(); // one per compilation: a reused one crashed (x86 vecPoolEntry)
        if (Target* const T = owned.get()) {
            IRModule M;
            M.wordBits = T->wordBits();
            M.cc = T->cc;
            CompileOptions opt;
            opt.optLevel = 2;
            opt.contract = contract_;
            StrBuf err;
            if (emit(M, static_cast<const Target&>(*T)) && jitCompileIR(M, *T, opt, e->img, e->obj, &err)) e->fn = e->img.lookup(e->obj, sym);
        }
        std::atomic<Entry*>& b = bucket_[hash(key)];
        e->next = b.load(std::memory_order_relaxed);
        b.store(e, std::memory_order_release);
        return e->fn;
    }
};

} // namespace gpu::sw
