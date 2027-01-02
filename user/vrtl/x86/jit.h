// vrtl: translates hot code of the guest to RIR for rivr's native JIT
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "jit_state.h"
#include "sync.h"
#include "x86_decode.h"

#include <array>
#include <deque>
#include <memory>
#include <stdint.h>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#ifdef GPU_HAVE_RIVR_JIT
struct JitImage; // rivr's
constexpr bool kHaveJit = true;
#else
struct JitImage {}; // rivr has no backend here: all code is interpreted
constexpr bool kHaveJit = false;
constexpr bool jitPatchBranch(void*, const void*, const void*) { return false; }
#endif

namespace vrtl {

class Interpreter;

struct JitInsn {
    uint64_t rip = 0;
    bool patched = false; // the program changes its immediate and displacement, which are read from here
    Insn in{};
};

struct JitBlock {
    uint32_t first = 0, count = 0;  // of the region's instructions
    int32_t taken = -1, next = -1;  // blocks, or outside of the region
    uint64_t taken_rip = 0, next_rip = 0;
    uint32_t edges = 0; // that lead here
    uint32_t loop = 0;  // instructions of the largest loop that starts here
};

// What the code is translated for besides its address
struct JitShape {
    uint8_t mode = 0, stack = 0; // bytes of addresses in the code and stack segments
    static constexpr uint8_t kPagesBehind = 0x40, kNumericError = 0x80;
    uint8_t flat = 0;            // the segments with all of the address space, kPagesBehind: pages are looked up behind the direct ranges,
                                 // and kNumericError: an error of the x87 is an exception of its next instruction
    uint8_t direct = 0;          // bit 0: low RAM (<0xA0000) direct, bit 1: high RAM (>=1 MiB) direct, ..., bit 7: user CPL (3)
    bool operator==(const JitShape&) const = default;
};

// How the code of a region computes on the x87: by calls that work in any state, or with doubles as long as the precision is that of
// doubles or floats and doubles hold all registers, or as long as all exceptions are masked: with integers for the precision of 64
// bits, or on the x87 of the host
enum class Fpu : uint8_t { kAny, kDouble, kSingle, kExtended, kHost };
#if defined(__x86_64__) || defined(__i386__)
constexpr bool kHostX87 = true;
#else
constexpr bool kHostX87 = false;
#endif

// Code reached from one address by direct branches
struct Region {
    Region();
    ~Region();
    void drop(); // the translation

    struct Chunk { // code that must not have changed, within a page
        uint64_t va;
        uint32_t at, bytes;
        uint64_t gpa;
        const uint8_t* host;
    };
    struct Field { // of patched instructions
        uint64_t va;
        uint8_t bytes;
        int64_t* value;
        const uint8_t* host;
        uint64_t gpa;
        void refresh() const; // reads the value
    };

    uint64_t rip = 0, base = 0, last = 0, gpa_page = 0; // the entry, of the code segment, highest address, and physical page
    uint32_t direct_end = 0, high_end = 0;             // direct-RAM bounds captured for direct_field()
    JitShape shape{};
    std::vector<JitInsn> insns{};
    std::vector<JitBlock> blocks{};
    std::vector<Chunk> chunks{};
    std::vector<uint8_t> bytes{};
    std::vector<Field> fields{};
    std::unique_ptr<JitImage> image;
    void (*code)(JitState*) = nullptr;
#if defined(__ia64__)
    void* desc[2]{}; // official function descriptor { entry_ip, gp }
#endif
    uint32_t changed = 0, wait = 0, entries = 0, retries = 0, rejit_gen = 0, patch_checked_gen = 0; // how often its code has, requests until retranslate, tier-1 entries, direct-RAM bailouts, async re-JIT generation, and last pending PatchLink scan generation
    uint64_t executed = 0, rejit_retry_at = 0;
    uint8_t tier = 0, fpu_misses = 0; // how often the doubles did not do
    Fpu fpu = Fpu::kAny;
    static constexpr uint8_t kMaxFpuMisses = 32;
    bool wants_any_fpu() const { return fpu != Fpu::kAny && fpu_misses >= kMaxFpuMisses; }
    bool no_bail = false, has_loop = false, in_non_global = false, rejit_pending = false, in_live_regions = false;
    uint64_t verified_gen = 0, marked_gen = 0;
};

enum class Flow { kPlain, kBranch, kJump, kLeave, kStop };
Flow flow(const Insn& in); // kStop: not for translated code
uint64_t branch_target(const Insn& in, uint64_t rip);

struct CodeArena {
    static constexpr size_t kChunk = 65536, kMaxBytes = 64u << 20;
    struct Chunk {
        uint8_t* rw = nullptr;
        uint8_t* rx = nullptr; // == rw when single-mapped (per-page mprotect W^X fallback)
        size_t size = 0, used = 0;
        size_t sealed_end = 0; // page-aligned end of RX pages when rx == rw
        size_t dirty_lo = 0, dirty_hi = 0; // pending RW page range to seal when rx == rw
    };
    std::vector<Chunk> chunks{};
    size_t total_bytes = 0;
    bool unavailable = false;
    bool exhausted = false;
    bool seal_once = false; // never unseal already-RX pages (required for concurrent execution during async re-JIT)

    ~CodeArena();
    uint8_t* peek_rx(size_t est, size_t align);
    bool dual_mapped() {
        if (chunks.empty() && !unavailable) (void)peek_rx(16, 16);
        return !chunks.empty() && chunks.back().rx != chunks.back().rw;
    }
    uint8_t* alloc(size_t bytes, size_t align, Chunk*& out_chunk, uint8_t*& out_rx);
    bool seal(Chunk& chunk);
    bool full() const { return exhausted || total_bytes >= kMaxBytes; }
    void reset();
};

// Direct native branch patch site (dual-mapped RW/RX CodeArena on x86_64).
struct PatchLink {
    uint8_t* rw_site = nullptr;
    const uint8_t* rx_site = nullptr;
    const uint8_t* rx_fallback = nullptr;
    uint64_t target_va = 0;
    uint64_t base = 0;
    JitShape shape{};
    bool patched = false;
    bool in_patched_links = false;
    void (*owner_code)(JitState*) = nullptr;
    bool retired = false;
};

#if defined(__x86_64__)
// Lock-free async-signal-safe JIT trap-table registry for Op::LoadTrap / Op::StoreTrap.
void jit_traps_register(uintptr_t rx_start, uintptr_t rx_end, const void* sites, uint32_t count);
void jit_traps_unregister_range(uintptr_t rx_start, uintptr_t rx_end);
#endif

class Jit;
struct CompileCache;
struct CompileSink;
// Sets the region's code; false if it cannot be compiled.
// opt_level: -1 = Tier-1 baseline, 1 = Tier-2 jitFast, 2 = Tier-3 full -O2.
bool compile(Region& r, int opt_level = 2, CodeArena* arena = nullptr, Jit* jit = nullptr,
             CompileCache* cache_override = nullptr, const CompileSink* sink = nullptr,
             std::vector<PatchLink>* out_patch_links = nullptr);

class Jit {
public:
    static constexpr int32_t kBudget = 1024, kSoftBudget = 65536, kSoftHotBudget = 262144;
    static constexpr uint32_t kCodeGranuleShift = 4; // 16-byte granularity in code_map

    explicit Jit(Interpreter& interpreter);
    ~Jit();
    CompileCache* compile_cache() { return _compile_cache.get(); }
    void set_compile_cache(std::unique_ptr<CompileCache> c);
    CompileCache* ensure_rejit_cache();
    CompileCache* ensure_worker_cache(uint32_t worker_id);

    int32_t budget(uint8_t tier = 1) const;
    const uint8_t* code_map(uint64_t ram_size);
    const uint8_t* page_map(uint64_t ram_size);
    JitState::Dispatch* dispatch_table() { return _dispatch; }
    static uint32_t dispatch_index(uint64_t rip) { return static_cast<uint32_t>((rip ^ (rip >> JitState::kDispatchShift)) & (JitState::kDispatchSize - 1u)); }
    void clear_dispatch();
    void set_dispatch(uint64_t rip, uint64_t va, uintptr_t tag, void (*code)(JitState*)) {
        if (tag == ~uintptr_t{0} || !code) return;
        JitState::Dispatch& d = _dispatch[dispatch_index(rip)];
        if (d.tag == tag && d.code == code) return;
        d = {tag, code};
        if (_dispatched.size() < kMaxDispatched) _dispatched.push_back({rip, va});
    }
    struct alignas(64) IcSlot {
        static constexpr uint32_t kWays = 4;
        uintptr_t tag[kWays] = {~uintptr_t{0}, ~uintptr_t{0}, ~uintptr_t{0}, ~uintptr_t{0}};
        void (*code[kWays])(JitState*) = {};
    };
    static_assert(sizeof(IcSlot) == 64);
    template <typename T, size_t kChunk = 512>
    struct StablePool {
        std::vector<std::unique_ptr<std::array<T, kChunk>>> chunks{};
        size_t used_in_last = kChunk;
        T* alloc(const T& init = T{}) {
            if (used_in_last == kChunk) {
                chunks.push_back(std::make_unique<std::array<T, kChunk>>());
                used_in_last = 0;
            }
            T& slot = (*chunks.back())[used_in_last++];
            slot = init;
            return &slot;
        }
        bool empty() const { return chunks.empty(); }
        void reset_all(const T& val = T{}) {
            for (size_t c = 0; c < chunks.size(); ++c) {
                const size_t n = (c + 1u == chunks.size()) ? used_in_last : kChunk;
                for (size_t i = 0; i < n; ++i) (*chunks[c])[i] = val;
            }
        }
        void clear() { chunks.clear(); used_in_last = kChunk; }
    };
    void (**alloc_link(uint64_t target_rip))(JitState*);
    IcSlot* alloc_ic() { return _ic_pool.alloc(IcSlot{}); }
    bool has_ics() const { return !_ic_pool.empty() || !_installed_rejit_ics.empty(); }
    void clear_ics() {
        _ic_pool.reset_all(IcSlot{});
        for (IcSlot* const ic : _installed_rejit_ics) *ic = IcSlot{};
    }
    void clear_ics_code(void (*code)(JitState*)) {
        if (!code) return;
        auto clear_slot = [&](IcSlot& slot) {
            for (uint32_t w = 0; w < IcSlot::kWays; ++w)
                if (slot.code[w] == code) slot.tag[w] = ~uintptr_t{0}, slot.code[w] = nullptr;
        };
        if (!_ic_pool.empty()) {
            for (size_t c = 0; c < _ic_pool.chunks.size(); ++c) {
                const size_t n = (c + 1u == _ic_pool.chunks.size()) ? _ic_pool.used_in_last : 512u;
                auto& arr = *_ic_pool.chunks[c];
                for (size_t i = 0; i < n; ++i) clear_slot(arr[i]);
            }
        }
        for (IcSlot* const ic : _installed_rejit_ics) clear_slot(*ic);
    }
    void clear_invalid_ics();
    void unlink_rip(uint64_t rip);
    void patch_links_for(const Region& r);
    void install_patch_links(const std::vector<PatchLink>& links);
    void retire_patch_links(void (*owner_code)(JitState*));
    void unpatch_all_links();
    void exec(const Region& r, JitState& state);
    static inline bool host_x87 = kHostX87; // off in tests of the other ways
    void evict_dispatch(const Region& r) {
        JitState::Dispatch& d = _dispatch[dispatch_index(r.rip)];
        if (d.code == r.code) d = JitState::Dispatch{};
        unlink_rip(r.base + r.rip);
        if (r.code && has_ics()) clear_ics_code(r.code);
    }
    static uint64_t tier2_threshold(const Region& r) { return r.has_loop ? kTier2LoopInsns : kTier2Insns; }
    static uint64_t tier3_threshold(const Region& r) { return r.has_loop ? kTier3LoopInsns : kTier3Insns; }
    void account(Region& entry, const Region* last, uint32_t insns) {
        if (__builtin_expect(__atomic_load_n(&_rejit_ready, __ATOMIC_ACQUIRE) != 0, 0)) install_completed();
        auto credit = [&](Region& r, uint32_t add) {
            r.executed += add;
            if (r.executed < r.rejit_retry_at || r.rejit_pending) return;
            uint8_t want = 0;
            if (r.tier == 1 && r.executed >= tier2_threshold(r)) want = 2;
            else if (r.tier == 2 && r.executed >= tier3_threshold(r)) want = 3;
            if (!want) return;
            if (r.verified_gen == _verified_gen && enqueue_rejit(r, false, want)) return;
            evict_dispatch(r);
        };
        if (last && last != &entry) {
            credit(*const_cast<Region*>(last), insns);
            credit(entry, insns >> 1);
        } else {
            credit(entry, insns);
        }
    }
    uintptr_t dispatch_tag_for(uint64_t base, uint32_t limit, const JitShape& shape);
    void register_dispatch(const Region& r, uint32_t cs_limit);

    // The region at RIP, if there is one that is translated for the present shape
    bool maybe_has_va(uint64_t va) const {
        const uint32_t b1 = bloom_bit1(va), b2 = bloom_bit2(va);
        return ((_va_bloom[b1 >> 6] >> (b1 & 63u)) & (_va_bloom[b2 >> 6] >> (b2 & 63u)) & 1u) != 0;
    }
    Region* find(uint64_t va);
    inline Region* enter_fast(uint64_t va, uint64_t base, const JitShape& shape, uint64_t cr3, uint32_t cs_limit, int32_t budget_val, int32_t hot_budget_val, JitState& state) {
        if (__builtin_expect(__atomic_load_n(&_rejit_ready, __ATOMIC_ACQUIRE) != 0 || __atomic_load_n(&_hot_arena_full, __ATOMIC_ACQUIRE) != 0, 0)) return nullptr;
        const CacheEntry& e = _cache[cache_index(va, base)];
        Region* const r = e.region;
        if (e.gen != _verified_gen || e.cr3 != cr3 || !r || e.key.va != va || e.key.base != base || !(e.key.shape == shape) || r->verified_gen != _verified_gen || (shape.mode != 8 && r->last > cs_limit)) return nullptr;
        if (r->tier == 1 && !r->rejit_pending && r->executed >= tier2_threshold(*r) && r->executed >= r->rejit_retry_at) return nullptr; // promote to Tier 2 via enter()
        if (r->tier == 2 && !r->rejit_pending && r->executed >= tier3_threshold(*r) && r->executed >= r->rejit_retry_at) return nullptr; // promote to Tier 3 via enter()
        if (!r->no_bail && !r->rejit_pending && (r->shape.direct & 3u) == 3u && r->retries >= 16u && r->executed >= r->rejit_retry_at) return nullptr; // recompile with inline slow calls via enter()
        if (r->wants_any_fpu() && !r->rejit_pending && r->executed >= r->rejit_retry_at) return nullptr;
        set_dispatch(r->rip, r->base + r->rip, shape.mode == 8 ? (static_cast<uintptr_t>(r->rip) ^ state.dispatch_tag) : (state.dispatch_tag | static_cast<uintptr_t>(r->rip)), r->code);
        if (__builtin_expect(_pending_patch_links != 0 && r->patch_checked_gen != _patch_pending_gen, 0)) {
            patch_links_for(*r);
            r->patch_checked_gen = _patch_pending_gen;
        }
        state.region = r;
        state.budget = r->tier >= 2 ? hot_budget_val : budget_val;
        state.failed = 0;
        state.retry = 0;
        ++_counts.entered;
        return r;
    }
    Region* translate(uint64_t va);
    // Checks its code and prepares the state.
    bool enter(Region& r);

    void patched(uint64_t va) {
        if (_patched.size() < kMaxPatched) _patched.insert(va);
    }
    void invalidate_verified() {
        if (_regions.empty()) return;
        ++_verified_gen, clear_dispatch(), reset_live_regions();
    }
    bool reverify_hw_live();
    void invalidate_code(bool keep_direct_jobs = false) {
        if (_regions.empty()) return;
        ++_code_gen, ++_verified_gen, ++_counts.invalidations, clear_dispatch(), reset_live_regions();
        for (auto& r : _regions) {
            // Switching PE with paging off leaves direct RAM mapped. Completed jobs
            // still need the normal code-byte check before entering the region.
            if (keep_direct_jobs && r->rejit_pending && (r->shape.direct & 1u)) continue;
            ++r->rejit_gen;
            r->rejit_pending = false;
        }
        _code_vas.clear();
        _gpa_vas.clear();
        for (Region* const r : _non_global_regions) r->in_non_global = false;
        _non_global_regions.clear();
        memset(_code_va_bloom, 0, sizeof(_code_va_bloom));
    }
    void switch_cr3();
    uint32_t translate_gen() const { return _translate_gen; }
    uint64_t verified_gen() const { return _verified_gen; }
    bool refresh_fields(uint64_t gpa, uint32_t bytes, const uint8_t* page);
    void invalidate_page(uint64_t gpa);
    void invalidate_page_range(uint64_t gpa, uint32_t bytes);
    void invalidate_range(uint64_t gpa, uint64_t bytes) {
        if (_regions.empty() || !bytes) return;
        for (uint64_t done = 0; done < bytes;) {
            const uint64_t cur = gpa + done;
            const uint32_t off = static_cast<uint32_t>(cur & (kPage - 1u));
            const uint64_t rem = bytes - done;
            const uint32_t chunk = rem < kPage - off ? static_cast<uint32_t>(rem) : kPage - off;
            if (has_code_bytes(cur, chunk)) {
                if (chunk == kPage) invalidate_page(cur);
                else invalidate_page_range(cur, chunk);
            }
            done += chunk;
        }
    }
    void clear();
    // A writable mixed page uses a tagged physical base. This cannot match
    // a normal page-aligned store tag or the all-ones invalid sentinel.
    uint32_t store_tag(uint32_t tag, uint64_t gpa, bool writable) const {
        if (!writable) return JitState::kNoPage;
        if (!code_page(gpa)) return tag;
        if ((gpa & (kPage - 1u)) != 0 || gpa > 0xfffff000u || ((gpa + kPage - 1u) >> kCodeGranuleShift) >= _code_map.size()) return JitState::kNoPage;
        return static_cast<uint32_t>(gpa) | 1u;
    }
    bool code_page(uint64_t gpa) const {
        const uint64_t page = gpa / kPage;
        return (page < _code_pages.size() && _code_pages[static_cast<size_t>(page)]) ||
               (!_high_code_pages.empty() && _high_code_pages.count(page) != 0);
    }
    bool has_code_va(uint64_t va) const {
        const uint64_t pg = va >> JitState::kPageShift;
        if (!((_code_va_bloom[(pg & 4095u) >> 6] >> (pg & 63u)) & 1u)) return false;
        return _code_vas.count(pg) != 0;
    }
    void invalidate_code_va(uint64_t va) {
        const uint64_t pg = va >> JitState::kPageShift;
        if (!((_code_va_bloom[(pg & 4095u) >> 6] >> (pg & 63u)) & 1u)) return;
        const auto it = _code_vas.find(pg);
        if (it == _code_vas.end()) return;
        const std::vector<uint64_t> gpas = it->second;
        for (const uint64_t gpa_pg : gpas) invalidate_page(gpa_pg << JitState::kPageShift);
    }
    const std::unordered_map<uint64_t, std::vector<uint64_t>>& code_vas() const { return _code_vas; }
    bool has_code_bytes(uint64_t gpa, uint32_t bytes) const;
    struct Counts {
        uint32_t translated = 0, failed = 0;
        uint64_t entered = 0, invalidations = 0;
    };
    const Counts& counts() const { return _counts; }
    // Whether the running region has code there
    static bool overlaps(const Region& r, const uint8_t* host, uint32_t bytes);
    static bool direct_field(const JitShape& shape, uint64_t va, uint32_t direct_end, uint32_t high_end) {
        return ((shape.direct & 1u) && va < direct_end) || ((shape.direct & 2u) && va >= 0x100000u && va < high_end);
    }

private:
    static constexpr uint32_t kPage = 1u << JitState::kPageShift, kTier1Insns = 64, kTier2MaxInsns = 256, kTier3MaxInsns = 512, kRegionInsns = kTier2MaxInsns, kCacheSize = 8192;
    static constexpr uint32_t kTier2InlineMax = 32, kTier3InlineMax = 64, kCloneLeafMax = 16, kMaxInlineDepth = 2;
    static constexpr uint64_t kTier2LoopInsns = 65536, kTier2Insns = 131072, kTier3LoopInsns = 524288, kTier3Insns = 1572864;
    static constexpr size_t kMaxRegions = 16384, kMaxPatched = 2048, kMaxLiveRegions = 64;
    static constexpr uint32_t kMaxRejitWorkers = 4;

    struct Key {
        uint64_t va, gpa_page, base;
        JitShape shape;
        bool operator==(const Key&) const = default;
    };
    struct Hash {
        size_t operator()(const Key& k) const;
    };
    struct CacheEntry {
        Key key{};
        uint64_t cr3 = 0;
        Region* region = nullptr;
        uint64_t gen = 0;
    };

    static uint32_t cache_index(uint64_t va, uint64_t base) { return static_cast<uint32_t>((va ^ (va >> 14) ^ (va >> 32) ^ (base >> 4)) & (kCacheSize - 1u)); }
    static uint32_t cache_index(const Key& k) { return cache_index(k.va, k.base); }
    uint64_t active_cr3() const;
    Key key(uint64_t va) const;
    struct DirectCodeSnap {
        const uint8_t* direct_ram = nullptr;
        uintptr_t arena_size = 0;
        uint32_t direct_end = 0, high_end = 0, cs_limit = 0;
        bool linux_user = false, fast_sys = false, valid = false;
        size_t code(uint64_t va, const uint8_t*& out, uint8_t (&joined)[kMaxInsn]) const;
        const uint8_t* host_range(uint64_t va, uint32_t bytes) const;
    };
    bool explore(Region& r, uint32_t max_insns = kRegionInsns, uint32_t inline_max = kTier2InlineMax);
    static bool explore_with(Region& r, uint32_t max_insns, uint32_t inline_max, uint32_t cs_limit, bool fast_sys,
                             const std::unordered_set<uint64_t>* patched,
                             size_t (*read_code)(void*, uint64_t, const uint8_t*&, uint8_t (&)[kMaxInsn]), void* read_ctx,
                             std::unordered_map<uint64_t, std::array<uint8_t, kMaxInsn>>* captured = nullptr);
    static void connect(Region& r, const std::unordered_map<uint64_t, uint32_t>& at,
                        const std::unordered_map<uint32_t, uint32_t>& inlined_calls,
                        const std::unordered_map<uint32_t, uint64_t>& inlined_rets,
                        const std::unordered_map<uint32_t, uint32_t>& clone_taken,
                        const std::unordered_map<uint32_t, uint32_t>& clone_next);
    void keep_code(Region& r);
    static bool keep_code_direct(Region& r, const DirectCodeSnap& snap,
                                 const std::unordered_map<uint64_t, std::array<uint8_t, kMaxInsn>>* captured = nullptr);
    void reset_live_regions() {
        for (uint32_t i = 0; i < _live_region_count; ++i) _live_regions[i]->in_live_regions = false;
        _live_region_count = 0;
        _live_regions_overflow = false;
    }
    void mark_code_page(uint64_t gpa);
    void mark_code_range(Region& r, uint64_t gpa, uint32_t bytes);
    void rebuild_page_bits(uint32_t pg);
    void changed(Region& r);

    static uint32_t bloom_bit1(uint64_t va) { return static_cast<uint32_t>((va ^ (va >> 13) ^ (va >> 32)) & 32767u); }
    static uint32_t bloom_bit2(uint64_t va) { return static_cast<uint32_t>(((static_cast<uint32_t>(va ^ (va >> 32)) * 0x9E3779B1u) >> 17) & 32767u); }
    void mark_va(uint64_t va) {
        const uint32_t b1 = bloom_bit1(va), b2 = bloom_bit2(va);
        _va_bloom[b1 >> 6] |= uint64_t{1} << (b1 & 63u);
        _va_bloom[b2 >> 6] |= uint64_t{1} << (b2 & 63u);
    }
    Region* ht_find(const Key& k) const;
    void ht_insert(Region* r);

    struct RejitJob {
        Region* target = nullptr;
        uint32_t clear_gen = 0;
        uint32_t rejit_gen = 0;
        uint32_t max_insns = kRegionInsns;
        uint32_t inline_max = kTier2InlineMax;
        uint8_t target_tier = 2;
        bool set_no_bail = false;
        bool offload_explore = false;
        bool ok = false;
        DirectCodeSnap snap{};
        Region built{};
        std::vector<std::pair<uint64_t, void (**)(JitState*)>> links{};
        std::vector<IcSlot*> ics{};
        std::vector<PatchLink> patch_links{};
    };
    struct RejitWorker {
        RejitWorker();
        ~RejitWorker();
        Jit* jit = nullptr;
        uint32_t id = 0;
        Thread thread{};
        std::unique_ptr<CompileCache> cache;
        StablePool<void (*)(JitState*)> link_pool{};
        StablePool<IcSlot> ic_pool{};
        void run() { jit->rejit_worker(id); }
    };
    static constexpr size_t kMaxRejitQueue = 64;
    bool ensure_rejit_worker();
    bool enqueue_rejit(Region& r, bool set_no_bail, uint8_t target_tier = 2);
    Fpu fpu_for(const Region& r);
    void install_completed();
    void drain_rejit(bool stop_worker);
    void rejit_worker(uint32_t worker_id);
    size_t rejit_queue_size_locked() const {
        return _rejit_buckets[0].size() + _rejit_buckets[1].size() + _rejit_buckets[2].size() + _rejit_buckets[3].size();
    }

    Interpreter& _i;
    Counts _counts{};
    uint64_t _code_gen = 1, _verified_gen = 1;
    uint32_t _translate_gen = 1;
    uint64_t _va_bloom[512]{};
    uint64_t _code_va_bloom[64]{};
    CacheEntry _cache[kCacheSize]{};
    struct DispatchCtx {
        uint64_t base;
        uint32_t limit, id;
        JitShape shape;
    };
    static constexpr uint32_t kDispatchCtxCap = 512u;
    static constexpr uint32_t kMaxDispatchCtxs = sizeof(uintptr_t) < 8 ? 62u : 256u;
    static constexpr uint32_t kDispatchUnpacked = 0xFFFFFFFFu, kDispatchEmpty = 0xFFFFFFFEu;
    JitState::Dispatch _dispatch[JitState::kDispatchSize]{};
    std::vector<DispatchCtx> _dispatch_ctxs{};
    DispatchCtx _last_dispatch_ctx{};
    DispatchCtx _dispatch_unpacked_ctx{};
    JitShape _dispatch_mode64_shape{};
    uintptr_t _last_dispatch_tag = 0;
    uint32_t _dispatch_ctx_count = 0;
    bool _has_last_dispatch = false;
    bool _dispatch_unpacked = false;
    uint32_t _next_dispatch_id = 1;
    bool _dispatch_64 = false;
    static constexpr size_t kMaxDispatched = JitState::kDispatchSize / 8u;
    std::vector<std::pair<uint64_t, uint64_t>> _dispatched{}; // (rip, linear va) entries to clear, all of them if it is full
    std::vector<std::unique_ptr<Region>> _regions{};
    std::vector<Region*> _region_ht{};
    std::unordered_set<uint64_t> _patched{};
    std::unordered_map<uint64_t, std::vector<uint64_t>> _code_vas{}; // va_pg -> all active gpa_pg mappings across CR3s
    std::unordered_map<uint32_t, std::vector<uint64_t>> _gpa_vas{}; // reverse map for O(1) invalidate_page
    std::vector<uint8_t> _code_pages{};                 // by guest physical page
    std::unordered_set<uint64_t> _high_code_pages{};    // code pages above direct-RAM page_map cap
    size_t _code_page_cap = 0;
    std::vector<uint8_t> _code_map{};                   // 64-byte code map for direct RAM
    std::unordered_map<uint32_t, std::array<uint64_t, kPage / 64u>> _page_bits{}; // exact 1-bit-per-byte immutable code map
    std::unordered_map<uint32_t, std::vector<Region*>> _page_regions{};
    std::vector<Region*> _non_global_regions{};           // regions touching each physical page
    StablePool<void (*)(JitState*)> _link_pool{};
    StablePool<IcSlot> _ic_pool{};
    StablePool<PatchLink> _patch_link_pool{};
    std::vector<PatchLink*> _patched_links{};
    std::unordered_map<void (*)(JitState*), const Region*> _code_region{};
    std::unordered_map<uint64_t, std::vector<void (**)(JitState*)>> _links_by_rip{};
    std::unordered_map<uint64_t, std::vector<PatchLink*>> _patch_links_by_rip{};
    std::unordered_map<void (*)(JitState*), std::vector<PatchLink*>> _patch_links_by_owner{};
    CodeArena _cold_arena{}, _hot_arena{};
    std::unique_ptr<CompileCache> _compile_cache;
    std::unique_ptr<CompileCache> _rejit_cache;
    Mutex _rejit_mutex{};
    Mutex _arena_mutex{};
    Event _rejit_wake{}, _rejit_idle{};
    RejitWorker _rejit_workers[kMaxRejitWorkers]{};
    uint32_t _rejit_worker_count = 0;
    uint32_t _rejit_active = 0;
    // 4 FIFO priority buckets: 0 = T2-loop, 1 = T2-other, 2 = T3-loop, 3 = T3-other
    std::deque<std::unique_ptr<RejitJob>> _rejit_buckets[4]{};
    std::deque<std::unique_ptr<RejitJob>> _rejit_done{};
    std::vector<void (**)(JitState*)> _installed_rejit_links{};
    std::vector<IcSlot*> _installed_rejit_ics{};
    std::array<Region*, kMaxLiveRegions> _live_regions{};
    uint32_t _live_region_count = 0;
    bool _live_regions_overflow = false;
    uint32_t _clear_gen = 1;
    uint32_t _pending_patch_links = 0;
    uint32_t _patch_pending_gen = 1;
    uint32_t _rejit_ready = 0;
    uint32_t _hot_arena_full = 0;
    bool _rejit_worker_started = false, _rejit_worker_failed = false, _rejit_stop = false;
};

struct CompileSink {
    const Region* region_owner = nullptr;
    void (**(*alloc_link)(void*, uint64_t))(JitState*) = nullptr;
    Jit::IcSlot* (*alloc_ic)(void*) = nullptr;
    void* ctx = nullptr;
    Mutex* arena_mutex = nullptr;
};

} // namespace vrtl
