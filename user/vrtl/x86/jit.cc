// vrtl: finds the code to translate, and keeps it
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "jit.h"

#ifdef GPU_HAVE_RIVR_JIT
#include "codegen/jit.h"
#endif
#include "hw/x86_regs.h"
#include "interp.h"
#include "libc/string.h"
#include "libc/unistd.h"
#include "machine.h"

#include <algorithm>
#include <stddef.h>

namespace vrtl {

#if defined(__x86_64__) || defined(__aarch64__)
static_assert(offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rax) == 0);
static_assert(offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rcx) == 16);
static_assert(offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rdx) == 24);
static_assert(offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rsp) == 56);

extern "C" void vrtl_cc_jit_trampoline(JitState* s, void* arg1, void* arg2, int32_t budget, void* code, uint32_t mode64);
#if defined(__x86_64__)
__asm__(
    ".pushsection .text, \"ax\", @progbits\n"
    ".p2align 4\n"
    ".type vrtl_cc_jit_trampoline, @function\n"
    "vrtl_cc_jit_trampoline:\n"
    "pushq %rbx\n"
    "pushq %rbp\n"
    "pushq %r12\n"
    "pushq %r13\n"
    "pushq %r14\n"
    "pushq %r15\n"
    "subq $8, %rsp\n"
    "movq %r8, %rax\n"
    "testl %r9d, %r9d\n"
    "jnz 1f\n"
    "movl 56(%rdi), %r8d\n"
    "movl 0(%rdi), %r9d\n"
    "movl 16(%rdi), %r10d\n"
    "movl 24(%rdi), %r11d\n"
    "jmp 2f\n"
    "1:\n"
    "movq 56(%rdi), %r8\n"
    "movq 0(%rdi), %r9\n"
    "movq 16(%rdi), %r10\n"
    "movq 24(%rdi), %r11\n"
    "2:\n"
    "callq *%rax\n"
    "addq $8, %rsp\n"
    "popq %r15\n"
    "popq %r14\n"
    "popq %r13\n"
    "popq %r12\n"
    "popq %rbp\n"
    "popq %rbx\n"
    "retq\n"
    ".size vrtl_cc_jit_trampoline, .-vrtl_cc_jit_trampoline\n"
    ".popsection\n"
);
#elif defined(__aarch64__)
__asm__(
    ".pushsection .text, \"ax\", @progbits\n"
    ".p2align 4\n"
    ".type vrtl_cc_jit_trampoline, %function\n"
    "vrtl_cc_jit_trampoline:\n"
    "stp x29, x30, [sp, #-160]!\n"
    "stp x19, x20, [sp, #16]\n"
    "stp x21, x22, [sp, #32]\n"
    "stp x23, x24, [sp, #48]\n"
    "stp x25, x26, [sp, #64]\n"
    "stp x27, x28, [sp, #80]\n"
    "stp d8,  d9,  [sp, #96]\n"
    "stp d10, d11, [sp, #112]\n"
    "stp d12, d13, [sp, #128]\n"
    "stp d14, d15, [sp, #144]\n"
    "mov x9, x4\n"
    "cbnz w5, 1f\n"
    "ldr w4, [x0, #56]\n"
    "ldr w5, [x0, #0]\n"
    "ldr w6, [x0, #16]\n"
    "ldr w7, [x0, #24]\n"
    "b 2f\n"
    "1:\n"
    "ldr x4, [x0, #56]\n"
    "ldr x5, [x0, #0]\n"
    "ldr x6, [x0, #16]\n"
    "ldr x7, [x0, #24]\n"
    "2:\n"
    "blr x9\n"
    "ldp d14, d15, [sp, #144]\n"
    "ldp d12, d13, [sp, #128]\n"
    "ldp d10, d11, [sp, #112]\n"
    "ldp d8,  d9,  [sp, #96]\n"
    "ldp x27, x28, [sp, #80]\n"
    "ldp x25, x26, [sp, #64]\n"
    "ldp x23, x24, [sp, #48]\n"
    "ldp x21, x22, [sp, #32]\n"
    "ldp x19, x20, [sp, #16]\n"
    "ldp x29, x30, [sp], #160\n"
    "ret\n"
    ".size vrtl_cc_jit_trampoline, .-vrtl_cc_jit_trampoline\n"
    ".popsection\n"
);
#endif
#endif

void Jit::exec(const Region& r, JitState& state) {
#if defined(__x86_64__) || defined(__aarch64__)
    const bool mode64 = r.shape.mode == 8;
    const bool paged = mode64 ? !(r.shape.direct & 16u) : !(r.shape.direct & 17u);
    void* const arg1 = paged ? (mode64 ? static_cast<void*>(state.lines64) : static_cast<void*>(state.lines))
                             : static_cast<void*>(state.direct_ram);
    void* const arg2 = paged ? static_cast<void*>(state.dispatch)
                             : const_cast<void*>(static_cast<const void*>(state.page_map));
    vrtl_cc_jit_trampoline(&state, arg1, arg2, state.budget, reinterpret_cast<void*>(r.code), mode64 ? 1u : 0u);
    if (state.x87_on_host) state.x87_from_host();
#else
    r.code(&state);
#endif
}

Flow flow(const Insn& in) {
    const uint32_t op = in.op, which = in.reg & 7u;
    if ((op & 0xF0u) == 0x70 && !(op & kOp0F)) return Flow::kBranch;
    if ((op & 0x1F0u) == (kOp0F | 0x80u)) return Flow::kBranch;
    if (op == (kOp0F | 0x31) || (op >= 0xE4 && op <= 0xE7)) return Flow::kStop; // RDTSC & fixed-port I/O (PIT/PIC): avoid compile pauses during calibration
    switch (op) {
    case 0xE0: case 0xE1: case 0xE2: case 0xE3: return Flow::kBranch;
    case 0xE9: case 0xEB: return Flow::kJump;
    case 0xC2: case 0xC3: case 0xE8: return Flow::kLeave;
    case 0xFF: return which == 2 || which == 4 ? Flow::kLeave : which == 3 || which == 5 ? Flow::kStop : Flow::kPlain;
    case 0x07: case 0x17: case 0x1F: case 0x8E: case 0x9A: case 0xC4: case 0xC5: case 0xCA: case 0xCB:
    case 0xCC: case 0xCD: case 0xCF: case 0xEA: case kOp0F | 0xA1: case kOp0F | 0xA9:
    case kOp0F | 0x00: case kOp0F | 0x01: case kOp0F | 0x05: case kOp0F | 0x06: case kOp0F | 0x07: case kOp0F | 0x08: case kOp0F | 0x09: case kOp0F | 0x0B:
    case kOp0F | 0x20: case kOp0F | 0x21: case kOp0F | 0x22: case kOp0F | 0x23: case kOp0F | 0x30: case kOp0F | 0x32: case kOp0F | 0x34: case kOp0F | 0x35:
    case kOp0F | 0xA2: case kOp0F | 0xB9:
    case kOp0F | 0xB2: case kOp0F | 0xB4: case kOp0F | 0xB5:
    case 0x9D: case 0xF4: case 0xFA: case 0xFB: return Flow::kStop; // may change segments or end the interpreter's run
    case kOp0F | 0xAE: return in.mod == 3 ? Flow::kPlain : Flow::kStop; // LFENCE/MFENCE/SFENCE are NOPs
    default: return Flow::kPlain;
    }
}

uint64_t branch_target(const Insn& in, uint64_t rip) {
    const uint64_t to = rip + in.len + static_cast<uint64_t>(in.imm);
    return in.size == 2 ? to & 0xFFFFu : in.size == 4 ? static_cast<uint32_t>(to) : to;
}

size_t Jit::Hash::operator()(const Key& k) const {
    const uint64_t v = (k.va ^ (k.base * 0x9E3779B97F4A7C15ull)) ^ (k.gpa_page * 0x517CC1B727220A95ull) ^
                       (uint64_t{k.shape.direct} << 24 | uint64_t{k.shape.mode} << 16 | uint64_t{k.shape.stack} << 8 | k.shape.flat);
    return static_cast<size_t>((v * 0x9E3779B97F4A7C15ull) >> 32);
}

uint64_t Jit::active_cr3() const { return (_i._g.cr0 & hw::kCr0Pg) ? _i._g.cr3 : 0ull; }

Jit::Key Jit::key(uint64_t va) const {
    uint64_t gpa_page = 0;
    if ((_i._g.cr0 & hw::kCr0Pg) && !(_i._machine.firmware() && _i._machine.firmware()->linux_user())) {
        const bool prev_pf = _i._pf_fault;
        if (const Interpreter::Page* const p = _i.page(va, false, true); p && p->host) gpa_page = p->gpa >> JitState::kPageShift;
        _i._ok = true, _i._pf_fault = prev_pf;
    }
    return {va, gpa_page, _i._mode == 8 ? 0ull : static_cast<uint32_t>(_i._g.cs.base), _i._shape};
}

int32_t Jit::budget(uint8_t tier) const {
    if (!_i._machine.vm().software()) return kBudget;
    return tier >= 2 && _i._machine.cycles_per_ms() == 0 ? kSoftHotBudget : kSoftBudget;
}

const uint8_t* Jit::code_map(uint64_t ram_size) {
    const size_t slots = static_cast<size_t>((ram_size + (1u << kCodeGranuleShift) - 1u) >> kCodeGranuleShift);
    if (_code_map.size() < slots) {
        const bool was_empty = _code_map.empty();
        _code_map.resize(slots, 0);
        if (was_empty && !_page_bits.empty()) {
            for (const auto& [pg, bits] : _page_bits) {
                const uint64_t pg_gpa = static_cast<uint64_t>(pg) << JitState::kPageShift;
                for (uint32_t w = 0; w < kPage / 64u; ++w) {
                    uint64_t m = bits[w];
                    while (m) {
                        const uint32_t b = static_cast<uint32_t>(__builtin_ctzll(m));
                        m &= m - 1u;
                        const uint64_t gpa = pg_gpa + (w << 6) + b;
                        const uint64_t first = (gpa >= 3u ? gpa - 3u : 0u) >> kCodeGranuleShift;
                        const uint64_t last = gpa >> kCodeGranuleShift;
                        for (uint64_t s = first; s <= last && s < _code_map.size(); ++s) _code_map[static_cast<size_t>(s)] = 1;
                    }
                }
            }
        }
    }
    _i._state.paged_code_map = _code_map.data();
    return _code_map.data();
}

const uint8_t* Jit::page_map(uint64_t ram_size) {
    const size_t pages = static_cast<size_t>((ram_size + kPage - 1u) / kPage);
    if (pages > _code_page_cap) _code_page_cap = pages;
    if (_code_pages.size() < pages) {
        _code_pages.resize(pages, 0);
        if (!_high_code_pages.empty()) {
            for (auto it = _high_code_pages.begin(); it != _high_code_pages.end();) {
                if (*it < pages) {
                    _code_pages[static_cast<size_t>(*it)] = 1;
                    it = _high_code_pages.erase(it);
                } else {
                    ++it;
                }
            }
        }
        _i._state.page_map = _code_pages.data();
    }
    return _code_pages.data();
}

void Jit::clear_dispatch() {
    if (_dispatched.size() < kMaxDispatched) {
        // Links lead to code that was in the table only; also unpatch any PatchLink
        // installed directly via ht_find() whose target was not in _dispatched.
        for (const auto& [rip, va] : _dispatched) _dispatch[dispatch_index(rip)] = JitState::Dispatch{}, unlink_rip(va);
        if (!_patched_links.empty()) {
            bool unpatched = false;
            for (PatchLink* const pl : _patched_links) {
                if (pl->patched) {
                    (void)jitPatchBranch(pl->rw_site, pl->rx_site, pl->rx_fallback);
                    pl->patched = false;
                    if (!pl->retired) ++_pending_patch_links;
                    unpatched = true;
                }
                pl->in_patched_links = false;
            }
            _patched_links.clear();
            if (unpatched && ++_patch_pending_gen == 0) _patch_pending_gen = 1;
        }
    } else {
        for (JitState::Dispatch& d : _dispatch) d = JitState::Dispatch{};
        _link_pool.reset_all(nullptr);
        for (auto* const slot : _installed_rejit_links) *slot = nullptr;
        unpatch_all_links();
    }
    clear_ics();
    _dispatched.clear();
    if (_dispatch_ctx_count && !_dispatch_ctxs.empty()) {
        for (DispatchCtx& c : _dispatch_ctxs) c.id = kDispatchEmpty;
    }
    _dispatch_ctx_count = 0;
    _dispatch_unpacked = false;
    _has_last_dispatch = false;
    _next_dispatch_id = 1;
    for (JitState::RasEntry& e : _i._state.ras) e = JitState::RasEntry{};
    _i._state.ras_top = 0;
}

void (**Jit::alloc_link(uint64_t target_rip))(JitState*) {
    auto* const slot = _link_pool.alloc(nullptr);
    _links_by_rip[target_rip].push_back(slot);
    return slot;
}

void Jit::unlink_rip(uint64_t rip) {
    if (const auto it = _links_by_rip.find(rip); it != _links_by_rip.end())
        for (auto* const slot : it->second) *slot = nullptr;
    if (const auto pit = _patch_links_by_rip.find(rip); pit != _patch_links_by_rip.end()) {
        bool unpatched = false;
        for (PatchLink* const pl : pit->second) {
            if (pl->patched) {
                (void)jitPatchBranch(pl->rw_site, pl->rx_site, pl->rx_fallback);
                pl->patched = false;
                if (!pl->retired) ++_pending_patch_links;
                unpatched = true;
            }
        }
        if (unpatched && ++_patch_pending_gen == 0) _patch_pending_gen = 1;
    }
}

void Jit::patch_links_for(const Region& r) {
    if (_patch_links_by_rip.empty() || !r.code) return;
    const uint64_t va = r.base + r.rip;
    const auto it = _patch_links_by_rip.find(va);
    if (it == _patch_links_by_rip.end()) return;
    const void* const rx_target = reinterpret_cast<const void*>(r.code);
    for (PatchLink* const pl : it->second) {
        if (!pl->retired && !pl->patched && pl->base == r.base && pl->shape == r.shape) {
            if (jitPatchBranch(pl->rw_site, pl->rx_site, rx_target)) {
                pl->patched = true;
                if (!pl->in_patched_links) {
                    pl->in_patched_links = true;
                    _patched_links.push_back(pl);
                }
                if (_pending_patch_links) --_pending_patch_links;
            }
        }
    }
}

void Jit::install_patch_links(const std::vector<PatchLink>& links) {
    bool any_pending = false;
    const bool linux_user = _i._machine.firmware() && _i._machine.firmware()->linux_user();
    for (const PatchLink& src : links) {
        PatchLink* const pl = _patch_link_pool.alloc(src);
        _patch_links_by_rip[pl->target_va].push_back(pl);
        if (pl->owner_code) _patch_links_by_owner[pl->owner_code].push_back(pl);
        const uint64_t target_rip = pl->target_va - pl->base;
        const Region* tr = nullptr;
        const JitState::Dispatch& d = _dispatch[dispatch_index(target_rip)];
        if (d.code) {
            if (const auto it = _code_region.find(d.code); it != _code_region.end()) {
                const Region* const cand = it->second;
                if (cand->base == pl->base && cand->shape == pl->shape && cand->base + cand->rip == pl->target_va && cand->verified_gen == _verified_gen)
                    tr = cand;
            }
        }
        if (!tr) {
            uint64_t gpa_page = 0;
            bool lookup_ok = true;
            if (!(pl->shape.direct & 19u) && (_i._g.cr0 & hw::kCr0Pg) && !linux_user) {
                if (pl->shape == _i._shape) {
                    const bool prev_pf = _i._pf_fault;
                    if (const Interpreter::Page* const p = _i.page(pl->target_va, false, true); p && p->host)
                        gpa_page = p->gpa >> JitState::kPageShift;
                    _i._ok = true, _i._pf_fault = prev_pf;
                } else {
                    lookup_ok = false;
                }
            }
            if (lookup_ok) {
                if (Region* const found = ht_find(Key{pl->target_va, gpa_page, pl->base, pl->shape});
                    found && found->code && found->verified_gen == _verified_gen)
                    tr = found;
            }
        }
        if (tr && jitPatchBranch(pl->rw_site, pl->rx_site, reinterpret_cast<const void*>(tr->code))) {
            pl->patched = true;
            if (!pl->in_patched_links) {
                pl->in_patched_links = true;
                _patched_links.push_back(pl);
            }
        } else {
            ++_pending_patch_links;
            any_pending = true;
        }
    }
    if (any_pending && ++_patch_pending_gen == 0) _patch_pending_gen = 1;
}

void Jit::retire_patch_links(void (*owner_code)(JitState*)) {
    if (!owner_code) return;
    const auto oit = _patch_links_by_owner.find(owner_code);
    if (oit == _patch_links_by_owner.end()) return;
    for (PatchLink* const pl : oit->second) {
        if (pl->patched) {
            (void)jitPatchBranch(pl->rw_site, pl->rx_site, pl->rx_fallback);
            pl->patched = false;
        } else if (!pl->retired && _pending_patch_links) {
            --_pending_patch_links;
        }
        pl->retired = true;
        if (const auto rit = _patch_links_by_rip.find(pl->target_va); rit != _patch_links_by_rip.end()) {
            auto& vec = rit->second;
            vec.erase(std::remove(vec.begin(), vec.end(), pl), vec.end());
            if (vec.empty()) _patch_links_by_rip.erase(rit);
        }
    }
    _patch_links_by_owner.erase(oit);
}

void Jit::unpatch_all_links() {
    if (_patch_link_pool.empty()) return;
    bool unpatched = false;
    for (size_t c = 0; c < _patch_link_pool.chunks.size(); ++c) {
        const size_t n = (c + 1u == _patch_link_pool.chunks.size()) ? _patch_link_pool.used_in_last : 512u;
        auto& arr = *_patch_link_pool.chunks[c];
        for (size_t i = 0; i < n; ++i) {
            PatchLink& pl = arr[i];
            if (pl.patched) {
                (void)jitPatchBranch(pl.rw_site, pl.rx_site, pl.rx_fallback);
                pl.patched = false;
                if (!pl.retired) ++_pending_patch_links;
                unpatched = true;
            }
            pl.in_patched_links = false;
        }
    }
    _patched_links.clear();
    if (unpatched && ++_patch_pending_gen == 0) _patch_pending_gen = 1;
}

void Jit::clear_invalid_ics() {
    auto clean_slot = [&](IcSlot& slot) {
        for (uint32_t w = 0; w < IcSlot::kWays; ++w) {
            if (!slot.code[w]) continue;
            const auto it = _code_region.find(slot.code[w]);
            if (it == _code_region.end() || it->second->verified_gen != _verified_gen)
                slot.tag[w] = ~uintptr_t{0}, slot.code[w] = nullptr;
        }
    };
    if (!_ic_pool.empty()) {
        for (size_t c = 0; c < _ic_pool.chunks.size(); ++c) {
            const size_t n = (c + 1u == _ic_pool.chunks.size()) ? _ic_pool.used_in_last : 512u;
            auto& arr = *_ic_pool.chunks[c];
            for (size_t i = 0; i < n; ++i) clean_slot(arr[i]);
        }
    }
    for (IcSlot* const ic : _installed_rejit_ics) clean_slot(*ic);
}

static uint32_t dispatch_ctx_hash(uint64_t base, uint32_t limit, const JitShape& shape) {
    const uint32_t s = uint32_t{shape.mode} | (uint32_t{shape.stack} << 8) | (uint32_t{shape.flat} << 16) | (uint32_t{shape.direct} << 24);
    uint64_t h = (base * 0x9E3779B97F4A7C15ull) ^ (uint64_t{limit} * 0x517CC1B727220A95ull) ^ (uint64_t{s} * 0x94D049BB133111EBull);
    h ^= h >> 32;
    return static_cast<uint32_t>(h);
}

uintptr_t Jit::dispatch_tag_for(uint64_t base, uint32_t limit, const JitShape& shape) {
    if (_has_last_dispatch && _last_dispatch_ctx.base == base && _last_dispatch_ctx.limit == limit && _last_dispatch_ctx.shape == shape) return _last_dispatch_tag;
    auto remember = [&](uintptr_t tag) {
        _last_dispatch_ctx = {base, limit, 0, shape};
        _last_dispatch_tag = tag;
        _has_last_dispatch = true;
        return tag;
    };
    const bool mode64 = shape.mode == 8;
    if (mode64 != _dispatch_64) {
        clear_dispatch();
        _dispatch_64 = mode64;
    }
    if (mode64) {
        // Distinguish CPL 3 vs CPL 0 via bit 62 of the 64-bit dispatch tag (canonical user
        // RIPs have bits 63..62 == 00 and kernel RIPs have 11, so XORing bit 62 for CPL 3
        // yields 01 / 10 which never collides with CPL 0) — avoids wiping dispatch/IC/RAS
        // on every SYSCALL / SYSRET / IRQ transition.
        JitShape norm = shape;
        norm.direct = static_cast<uint8_t>(norm.direct & ~128u);
        if (_dispatch_ctx_count == 0) {
            _dispatch_mode64_shape = norm;
            _dispatch_ctx_count = 1;
        } else if (!(_dispatch_mode64_shape == norm)) {
            clear_dispatch();
            _dispatch_mode64_shape = norm;
            _dispatch_ctx_count = 1;
        }
        uintptr_t tag = 0;
        if constexpr (sizeof(uintptr_t) == 8) {
            if (shape.direct & 128u) tag = uintptr_t{1} << 62;
        }
        return remember(tag);
    }
    constexpr uint32_t kMask = kDispatchCtxCap - 1u;
    if constexpr (sizeof(uintptr_t) < 8) {
        // Pack up to 62 active contexts into top 6 bits of the 32-bit tag when all RIPs are bounded below 64 MiB
        // (covers 16-bit real mode segments and bounded 32-bit segments without tag collisions on indirect jumps).
        const bool packable = !(_i._g.cr0 & hw::kCr0Pg) && (shape.mode == 2 || (shape.mode == 4 && limit < (1u << 26) && base == 0));
        if (packable) {
            if (_dispatch_unpacked) clear_dispatch();
            if (_dispatch_ctxs.empty()) _dispatch_ctxs.assign(kDispatchCtxCap, DispatchCtx{0, 0, kDispatchEmpty, {}});
            uint32_t idx = dispatch_ctx_hash(base, limit, shape) & kMask;
            for (;;) {
                const DispatchCtx& c = _dispatch_ctxs[idx];
                if (c.id == kDispatchEmpty) break;
                if (c.base == base && c.limit == limit && c.shape == shape) return remember(static_cast<uintptr_t>(c.id) << 26);
                idx = (idx + 1u) & kMask;
            }
            if (_dispatch_ctx_count >= kMaxDispatchCtxs) {
                clear_dispatch();
                idx = dispatch_ctx_hash(base, limit, shape) & kMask;
            }
            const uint32_t id = _dispatch_ctx_count++;
            _dispatch_ctxs[idx] = {base, limit, id, shape};
            return remember(static_cast<uintptr_t>(id) << 26);
        }
        if (!_dispatch_unpacked || _dispatch_ctx_count == 0 || _dispatch_unpacked_ctx.base != base || _dispatch_unpacked_ctx.limit != limit || !(_dispatch_unpacked_ctx.shape == shape)) {
            clear_dispatch();
            _dispatch_unpacked = true;
            _dispatch_unpacked_ctx = {base, limit, kDispatchUnpacked, shape};
            _dispatch_ctx_count = 1;
        }
        return remember(0);
    } else {
        if (_dispatch_ctxs.empty()) _dispatch_ctxs.assign(kDispatchCtxCap, DispatchCtx{0, 0, kDispatchEmpty, {}});
        uint32_t idx = dispatch_ctx_hash(base, limit, shape) & kMask;
        for (;;) {
            const DispatchCtx& c = _dispatch_ctxs[idx];
            if (c.id == kDispatchEmpty) break;
            if (c.base == base && c.limit == limit && c.shape == shape) return remember(static_cast<uintptr_t>(c.id) << 32);
            idx = (idx + 1u) & kMask;
        }
        if (_dispatch_ctx_count >= kMaxDispatchCtxs || _next_dispatch_id >= kDispatchEmpty) {
            clear_dispatch();
            idx = dispatch_ctx_hash(base, limit, shape) & kMask;
        }
        const uint32_t id = _next_dispatch_id++;
        ++_dispatch_ctx_count;
        _dispatch_ctxs[idx] = {base, limit, id, shape};
        return remember(static_cast<uintptr_t>(id) << 32);
    }
}

void Jit::register_dispatch(const Region& r, uint32_t cs_limit) {
    const uintptr_t tag = dispatch_tag_for(r.base, cs_limit, r.shape);
    _i._state.dispatch_tag = tag;
    set_dispatch(r.rip, r.base + r.rip, r.shape.mode == 8 ? (static_cast<uintptr_t>(r.rip) ^ tag) : (tag | static_cast<uintptr_t>(r.rip)), r.code);
    patch_links_for(r);
}

void Jit::clear() {
    drain_rejit(false);
    ++_code_gen, ++_verified_gen;
    reset_live_regions();
    memset(_va_bloom, 0, sizeof(_va_bloom));
    memset(_code_va_bloom, 0, sizeof(_code_va_bloom));
    for (CacheEntry& e : _cache) e = CacheEntry{};
    _patched_links.clear();
    _patch_links_by_owner.clear();
    _patch_links_by_rip.clear();
    _patch_link_pool.clear();
    _high_code_pages.clear();
    _pending_patch_links = 0;
    _patch_pending_gen = 1;
    clear_dispatch();
    _ic_pool.clear();
    for (uint32_t w = 0; w < kMaxRejitWorkers; ++w) {
        _rejit_workers[w].ic_pool.clear();
        _rejit_workers[w].link_pool.clear();
    }
    _installed_rejit_ics.clear();
    _code_region.clear();
    for (Interpreter::Cached& c : _i._insns) c.region = nullptr;
    _regions.clear();
    _region_ht.clear();
    _patched.clear();
    _code_vas.clear();
    _gpa_vas.clear();
    _page_bits.clear();
    _page_regions.clear();
    _non_global_regions.clear();
    _links_by_rip.clear();
    _link_pool.clear();
    _installed_rejit_links.clear();
    _cold_arena.reset();
    _hot_arena.reset();
    __atomic_store_n(&_hot_arena_full, 0u, __ATOMIC_RELEASE);
    if (!_code_pages.empty()) memset(_code_pages.data(), 0, _code_pages.size());
    if (!_code_map.empty()) memset(_code_map.data(), 0, _code_map.size());
    _i._state.flush();
}

Region* Jit::ht_find(const Key& k) const {
    if (_region_ht.empty()) return nullptr;
    const size_t mask = _region_ht.size() - 1u;
    for (size_t i = Hash{}(k) & mask;; i = (i + 1u) & mask) {
        Region* const r = _region_ht[i];
        if (!r) return nullptr;
        if (r->base + r->rip == k.va && r->gpa_page == k.gpa_page && r->base == k.base && r->shape == k.shape) return r;
    }
}

void Jit::ht_insert(Region* r) {
    if (2u * (_regions.size() + 1u) >= _region_ht.size()) {
        const size_t next = _region_ht.empty() ? 4096u : _region_ht.size() * 2u;
        std::vector<Region*> grown(next, nullptr);
        const size_t mask = next - 1u;
        for (Region* const old : _region_ht) {
            if (!old) continue;
            size_t i = Hash{}(Key{old->base + old->rip, old->gpa_page, old->base, old->shape}) & mask;
            while (grown[i]) i = (i + 1u) & mask;
            grown[i] = old;
        }
        _region_ht.swap(grown);
    }
    const size_t mask = _region_ht.size() - 1u;
    size_t i = Hash{}(Key{r->base + r->rip, r->gpa_page, r->base, r->shape}) & mask;
    while (_region_ht[i]) i = (i + 1u) & mask;
    _region_ht[i] = r;
}

Region* Jit::find(uint64_t va) {
    if (!maybe_has_va(va)) return nullptr;
    const Key k = key(va);
    const uint64_t cr3 = active_cr3();
    CacheEntry& e = _cache[cache_index(k)];
    if (e.gen == _verified_gen && e.cr3 == cr3 && e.region && e.key == k) return e.region;
    Region* const found = ht_find(k);
    Region* const r = found && found->code ? found : nullptr;
    if (r) e = {k, cr3, r, _verified_gen};
    return r;
}

Region* Jit::translate(uint64_t va) {
    const Key k = key(va);
    if (k.shape.mode == 8 && sizeof(uintptr_t) < 8) return nullptr;
    const uint64_t cr3 = active_cr3();
    if (_cold_arena.full()) clear();
    if (Region* const existing = ht_find(k)) {
        Region& r = *existing;
        if (r.code) {
            _cache[cache_index(k)] = {k, cr3, &r, _verified_gen};
            return &r;
        }
        if (r.wait) return --r.wait, nullptr;
        if (!explore(r, kTier1Insns)) {
            if (_i._insns[k.va % Interpreter::kInsns].region == &r) _i._insns[k.va % Interpreter::kInsns].region = nullptr;
            r.wait = 16;
            return nullptr;
        }
        keep_code(r);
        r.fpu = fpu_for(r);
        std::vector<PatchLink> plinks{};
        const bool ok = compile(r, -1, &_cold_arena, this, nullptr, nullptr, &plinks);
        ++(ok ? _counts.translated : _counts.failed);
        if (!ok) {
            if (_i._insns[k.va % Interpreter::kInsns].region == &r) _i._insns[k.va % Interpreter::kInsns].region = nullptr;
            r.wait = 16;
            return nullptr;
        }
        _code_region[r.code] = &r;
        if (!plinks.empty()) install_patch_links(plinks);
        r.tier = 1, r.entries = 0, r.executed = 0, r.rejit_pending = false;
        ++r.rejit_gen;
        ++_translate_gen;
        _cache[cache_index(k)] = {k, cr3, &r, _verified_gen};
        return &r;
    }
    if (_regions.size() >= kMaxRegions) clear();
    auto r = std::make_unique<Region>();
    r->rip = _i._g.rip, r->base = k.base, r->gpa_page = k.gpa_page, r->shape = k.shape;
    if (!explore(*r, kTier1Insns)) return nullptr;
    keep_code(*r);
    r->fpu = fpu_for(*r);
    std::vector<PatchLink> plinks{};
    const bool ok = compile(*r, -1, &_cold_arena, this, nullptr, nullptr, &plinks);
    ++(ok ? _counts.translated : _counts.failed);
    if (!ok) return nullptr;
    r->tier = 1, r->entries = 0, r->executed = 0;
    ++_translate_gen;
    Region* const ptr = r.get();
    _code_region[ptr->code] = ptr;
    if (!plinks.empty()) install_patch_links(plinks);
    _regions.push_back(std::move(r));
    ht_insert(ptr);
    mark_va(va);
    _cache[cache_index(k)] = {k, cr3, ptr, _verified_gen};
    return ptr;
}

size_t Jit::DirectCodeSnap::code(uint64_t va, const uint8_t*& out, uint8_t (&)[kMaxInsn]) const {
    if (!valid || !direct_ram) return 0;
    if (linux_user) {
        if (va >= arena_size) return 0;
        out = direct_ram + va;
        const uint64_t rem = arena_size - va;
        return rem < kMaxInsn ? static_cast<size_t>(rem) : kMaxInsn;
    }
    if (direct_end && va < static_cast<uint64_t>(direct_end) + 3u) {
        out = direct_ram + va;
        const uint64_t rem = static_cast<uint64_t>(direct_end) + 3u - va;
        return rem < kMaxInsn ? static_cast<size_t>(rem) : kMaxInsn;
    }
    if (high_end > 0x100000u && va >= 0x100000u && va < static_cast<uint64_t>(high_end) + 3u) {
        out = direct_ram + va;
        const uint64_t rem = static_cast<uint64_t>(high_end) + 3u - va;
        return rem < kMaxInsn ? static_cast<size_t>(rem) : kMaxInsn;
    }
    return 0;
}

const uint8_t* Jit::DirectCodeSnap::host_range(uint64_t va, uint32_t bytes) const {
    if (!valid || !direct_ram || !bytes) return nullptr;
    const uint64_t end = va + bytes;
    if (end < va) return nullptr;
    if (linux_user) return end <= arena_size ? (direct_ram + va) : nullptr;
    if (direct_end && end <= static_cast<uint64_t>(direct_end) + 3u) return direct_ram + va;
    if (high_end > 0x100000u && va >= 0x100000u && end <= static_cast<uint64_t>(high_end) + 3u) return direct_ram + va;
    return nullptr;
}

bool Jit::explore(Region& r, uint32_t max_insns, uint32_t inline_max) {
    const bool mode64 = r.shape.mode == 8;
    const bool linux_user = _i._machine.firmware() && _i._machine.firmware()->linux_user();
    const bool fast_sys = (linux_user || (!(r.shape.direct & 3u) && !_i._machine.firmware())) && (r.shape.mode == 4 || mode64) && _i._machine.vm().software();
    auto read_fn = [](void* raw, uint64_t va, const uint8_t*& out, uint8_t (&joined)[kMaxInsn]) -> size_t {
        return static_cast<Interpreter*>(raw)->code(va, out, joined);
    };
    return explore_with(r, max_insns, inline_max, _i._g.cs.limit, fast_sys, _patched.empty() ? nullptr : &_patched, read_fn, &_i);
}

// Follows hot traces first (fallthrough, jumps, backward loop edges), then forward branches.
bool Jit::explore_with(Region& r, uint32_t max_insns, uint32_t inline_max, uint32_t cs_limit, bool fast_sys,
                       const std::unordered_set<uint64_t>* patched,
                       size_t (*read_code)(void*, uint64_t, const uint8_t*&, uint8_t (&)[kMaxInsn]), void* read_ctx,
                       std::unordered_map<uint64_t, std::array<uint8_t, kMaxInsn>>* captured) {
    const uint32_t kInlineMax = inline_max;
    const bool mode64 = r.shape.mode == 8;
    const bool real_mode = (r.shape.direct & 64u) != 0;
    r.insns.clear();
    std::unordered_map<uint64_t, uint32_t> at{};
    std::unordered_map<uint32_t, uint32_t> inlined_calls{}, clone_taken{}, clone_next{};
    std::unordered_map<uint32_t, uint64_t> inlined_rets{};
    std::vector<uint64_t> hot{r.rip}, cold{}, all_leads{r.rip};
    std::vector<uint32_t> lead_indices{};
    auto add_hot = [&](uint64_t target) { hot.push_back(target), all_leads.push_back(target); };
    auto add_cold = [&](uint64_t target) { cold.push_back(target), all_leads.push_back(target); };
    auto insn_flow = [&](const Insn& in) {
        if (real_mode) {
            if (in.op == 0x07 || in.op == 0x1F || in.op == (kOp0F | 0xA1) || in.op == (kOp0F | 0xA9) || in.op == 0x9D) return Flow::kPlain;
            if (in.op == 0x8E && (in.reg & 7u) < 6 && (in.reg & 7u) != 1 && (in.reg & 7u) != 2) return Flow::kPlain;
            if ((in.op == 0xC4 || in.op == 0xC5) && in.mod != 3 && in.size == 2) return Flow::kPlain;
        }
        if (r.shape.mode == 4 && (r.shape.direct & 3u) == 3u && in.op == 0x9D) return Flow::kPlain;
        if (fast_sys) {
            if ((!mode64 && in.op == 0xCD && (in.imm & 0xFF) == 0x80) || in.op == 0xCF || (mode64 && (in.op == (kOp0F | 0x05) || in.op == (kOp0F | 0x07)))) return Flow::kLeave;
            // Leave STI to the interpreter so its interrupt shadow spans region boundaries.
            if (in.op == 0xFA || in.op == 0x9D) return Flow::kPlain;
            if (!mode64 && (in.op == 0x07 || in.op == 0x1F)) return Flow::kPlain;
            if (!mode64 && in.op == 0x8E && ((in.reg & 7u) == 0u || (in.reg & 7u) == 3u)) return Flow::kPlain;
            if (in.op == (kOp0F | 0x20) && in.mod == 3 && in.reg == 2) return Flow::kPlain;
            if (in.op == (kOp0F | 0x01) && in.mod != 3 && (in.reg & 7u) == 7) return Flow::kPlain;
            if (mode64 && in.op == (kOp0F | 0x01) && in.mod == 3 && (in.reg & 7u) == 7 && (in.rm & 7u) == 0) return Flow::kPlain;
            if (sizeof(uintptr_t) == 8 && (mode64 || (r.shape.direct & 16u)) && in.op == (kOp0F | 0x31)) return Flow::kPlain;
        }
        return flow(in);
    };
    auto decode_at = [&](uint64_t rip, JitInsn& n) -> bool {
        n = {rip, patched && patched->count(r.base + rip) != 0};
        uint8_t joined[kMaxInsn];
        const uint8_t* code = nullptr;
        const size_t bytes = read_code(read_ctx, r.base + rip, code, joined);
        if (!bytes) return false;
        std::array<uint8_t, kMaxInsn> raw{};
        const uint8_t* src = code;
        const size_t nbytes = bytes < kMaxInsn ? bytes : kMaxInsn;
        if (captured) {
            memcpy(raw.data(), code, nbytes);
            src = raw.data();
        }
        if (!decode(src, nbytes, r.shape.mode, n.in) || (!mode64 && (rip + n.in.len - 1u > cs_limit || r.base + rip + n.in.len > 0x100000000ull))) return false;
        const Flow f = insn_flow(n.in);
        const bool direct = f == Flow::kBranch || f == Flow::kJump || n.in.op == 0xE8;
        const uint64_t end = r.base + rip + n.in.len; // a patched field is read at once
        if (n.patched && (end - n.in.imm_bytes - n.in.disp_bytes) / kPage != (end - 1u) / kPage) return false;
        if (f == Flow::kStop || (direct && (n.patched || (!mode64 && branch_target(n.in, rip) > cs_limit))) || (n.patched && (n.in.op == 0xC2 || n.in.op == 0xCD))) return false;
        if (captured) (*captured)[rip] = raw;
        return true;
    };
    auto inline_callee = [&](auto&& self, uint64_t callee, uint64_t ret_rip, uint32_t depth, uint32_t cap,
                             const std::unordered_set<uint64_t>& outer_seen,
                             std::vector<JitInsn>& out_insns,
                             std::vector<std::pair<uint32_t, uint64_t>>& out_calls,
                             std::vector<std::pair<uint32_t, uint64_t>>& out_rets,
                             std::vector<uint64_t>& out_leads) -> bool {
        if (cap < 2u || at.count(callee) || outer_seen.count(callee) || callee == ret_rip) return false;
        std::vector<JitInsn> cinsns{};
        std::unordered_set<uint64_t> cseen{};
        std::vector<std::pair<uint32_t, uint64_t>> lcalls{}, lrets{};
        std::vector<uint64_t> cstarts{callee}, lleads{callee};
        bool has_ret = false;
        for (size_t j = 0; j < cstarts.size(); ++j) {
            for (uint64_t crip = cstarts[j]; !cseen.count(crip);) {
                if (at.count(crip) || outer_seen.count(crip) || crip == ret_rip || cinsns.size() >= cap) return false;
                JitInsn cn{};
                if (!decode_at(crip, cn)) return false;
                const Flow cf = insn_flow(cn.in);
                const uint64_t cnext = crip + cn.in.len;
                if (cf == Flow::kLeave) {
                    if (cn.in.op == 0xC3 || cn.in.op == 0xC2) {
                        has_ret = true;
                        const uint32_t ridx = static_cast<uint32_t>(cinsns.size());
                        cseen.insert(crip);
                        cinsns.push_back(cn);
                        lrets.emplace_back(ridx, ret_rip);
                        break;
                    }
                    if (cn.in.op == 0xE8 && depth + 1u < kMaxInlineDepth) {
                        const uint32_t cidx = static_cast<uint32_t>(cinsns.size());
                        cseen.insert(crip);
                        cinsns.push_back(cn);
                        const uint32_t rem_cap = cap - static_cast<uint32_t>(cinsns.size());
                        const uint32_t sub_cap = std::min<uint32_t>(32u, rem_cap);
                        std::unordered_set<uint64_t> nested_seen = outer_seen;
                        for (const uint64_t seen_rip : cseen) nested_seen.insert(seen_rip);
                        nested_seen.insert(ret_rip);
                        std::vector<JitInsn> sub_insns{};
                        std::vector<std::pair<uint32_t, uint64_t>> sub_calls{}, sub_rets{};
                        std::vector<uint64_t> sub_leads{};
                        const uint64_t sub_tgt = branch_target(cn.in, crip);
                        if (!self(self, sub_tgt, cnext, depth + 1u, sub_cap, nested_seen,
                                  sub_insns, sub_calls, sub_rets, sub_leads))
                            return false;
                        const uint32_t sub_off = static_cast<uint32_t>(cinsns.size());
                        lcalls.emplace_back(cidx, sub_tgt);
                        for (const JitInsn& sn : sub_insns) {
                            cseen.insert(sn.rip);
                            cinsns.push_back(sn);
                        }
                        for (const auto& kv : sub_calls) lcalls.emplace_back(kv.first + sub_off, kv.second);
                        for (const auto& kv : sub_rets) lrets.emplace_back(kv.first + sub_off, kv.second);
                        for (const uint64_t sl : sub_leads) lleads.push_back(sl);
                        cstarts.push_back(cnext);
                        lleads.push_back(cnext);
                        break;
                    }
                    return false;
                }
                cseen.insert(crip);
                cinsns.push_back(cn);
                if (cf == Flow::kBranch || cf == Flow::kJump) {
                    const uint64_t ct = branch_target(cn.in, crip);
                    cstarts.push_back(ct), lleads.push_back(ct);
                }
                if (cf == Flow::kBranch) cstarts.push_back(cnext), lleads.push_back(cnext);
                if (cf != Flow::kPlain) break;
                crip = cnext;
            }
        }
        if (!has_ret) return false;
        const uint32_t off = static_cast<uint32_t>(out_insns.size());
        for (const auto& kv : lcalls) out_calls.emplace_back(kv.first + off, kv.second);
        for (const auto& kv : lrets) out_rets.emplace_back(kv.first + off, kv.second);
        for (const JitInsn& cn : cinsns) out_insns.push_back(cn);
        for (const uint64_t l : lleads) out_leads.push_back(l);
        return true;
    };
    auto try_clone_leaf = [&](uint32_t call_idx, uint64_t callee, uint64_t ret_rip) {
        if (callee == ret_rip || r.insns.size() + 2u >= max_insns) return;
        const uint32_t cap = std::min<uint32_t>(kCloneLeafMax, max_insns - static_cast<uint32_t>(r.insns.size()));
        if (cap < 2u) return;
        std::vector<JitInsn> cinsns{};
        std::unordered_map<uint64_t, uint32_t> local_at{};
        std::vector<uint64_t> cstarts{callee}, lleads{callee};
        bool has_ret = false;
        for (size_t j = 0; j < cstarts.size(); ++j) {
            for (uint64_t crip = cstarts[j]; !local_at.count(crip);) {
                if (crip == ret_rip || cinsns.size() >= cap) return;
                JitInsn cn{};
                if (!decode_at(crip, cn) || cn.patched) return;
                const Flow cf = insn_flow(cn.in);
                const uint64_t cnext = crip + cn.in.len;
                if (cf == Flow::kLeave) {
                    if (cn.in.op == 0xC3 || cn.in.op == 0xC2) {
                        has_ret = true;
                        local_at[crip] = static_cast<uint32_t>(cinsns.size());
                        cinsns.push_back(cn);
                        break;
                    }
                    return; // non-leaf call/indirect leave: do not clone
                }
                local_at[crip] = static_cast<uint32_t>(cinsns.size());
                cinsns.push_back(cn);
                if (cf == Flow::kBranch || cf == Flow::kJump) {
                    const uint64_t ct = branch_target(cn.in, crip);
                    cstarts.push_back(ct), lleads.push_back(ct);
                }
                if (cf == Flow::kBranch) cstarts.push_back(cnext), lleads.push_back(cnext);
                if (cf != Flow::kPlain) break;
                crip = cnext;
            }
        }
        if (!has_ret) return;
        const uint32_t base_idx = static_cast<uint32_t>(r.insns.size());
        for (const JitInsn& cn : cinsns) r.insns.push_back(cn);
        inlined_calls[call_idx] = base_idx;
        lead_indices.push_back(base_idx);
        lead_indices.push_back(static_cast<uint32_t>(r.insns.size()));
        for (const uint64_t l : lleads)
            if (const auto lit = local_at.find(l); lit != local_at.end()) lead_indices.push_back(base_idx + lit->second);
        for (uint32_t j = 0; j < cinsns.size(); ++j) {
            const JitInsn& cn = cinsns[j];
            const uint32_t gidx = base_idx + j;
            const Flow cf = insn_flow(cn.in);
            if (cf == Flow::kLeave) {
                inlined_rets[gidx] = ret_rip;
            } else {
                if (cf == Flow::kBranch || cf == Flow::kJump) {
                    const uint64_t ct = branch_target(cn.in, cn.rip);
                    if (const auto lit = local_at.find(ct); lit != local_at.end()) clone_taken[gidx] = base_idx + lit->second;
                }
                if (cf == Flow::kBranch || cf == Flow::kPlain) {
                    const uint64_t cnext = cn.rip + cn.in.len;
                    if (const auto lit = local_at.find(cnext); lit != local_at.end()) clone_next[gidx] = base_idx + lit->second;
                }
            }
        }
        add_hot(ret_rip);
    };
    auto try_inline = [&](uint32_t call_idx, uint64_t callee, uint64_t ret_rip) {
        if (max_insns < kRegionInsns || r.insns.size() + 2u >= max_insns) return;
        if (at.count(callee)) {
            try_clone_leaf(call_idx, callee, ret_rip);
            return;
        }
        const uint32_t cap = std::min<uint32_t>(kInlineMax, max_insns - static_cast<uint32_t>(r.insns.size()));
        std::unordered_set<uint64_t> outer_seen{};
        std::vector<JitInsn> cinsns{};
        std::vector<std::pair<uint32_t, uint64_t>> lcalls{}, lrets{};
        std::vector<uint64_t> lleads{};
        if (!inline_callee(inline_callee, callee, ret_rip, 0u, cap, outer_seen, cinsns, lcalls, lrets, lleads)) return;
        const uint32_t base_idx = static_cast<uint32_t>(r.insns.size());
        for (const JitInsn& cn : cinsns) {
            at[cn.rip] = static_cast<uint32_t>(r.insns.size());
            r.insns.push_back(cn);
        }
        inlined_calls[call_idx] = base_idx;
        for (const auto& kv : lcalls)
            if (const auto tit = at.find(kv.second); tit != at.end()) inlined_calls[base_idx + kv.first] = tit->second;
        for (const auto& kv : lrets) inlined_rets[base_idx + kv.first] = kv.second;
        for (const uint64_t cs : lleads) all_leads.push_back(cs);
        add_hot(ret_rip);
    };
    for (size_t hi = 0, ci = 0; (hi < hot.size() || ci < cold.size()) && r.insns.size() < max_insns;) {
        const uint64_t start = hi < hot.size() ? hot[hi++] : cold[ci++];
        for (uint64_t rip = start; r.insns.size() < max_insns && !at.count(rip);) {
            JitInsn n{};
            if (!decode_at(rip, n)) break;
            const Flow f = insn_flow(n.in);
            const uint32_t insn_idx = static_cast<uint32_t>(r.insns.size());
            at[rip] = insn_idx;
            r.insns.push_back(n);
            const uint64_t next = rip + n.in.len;
            if (f == Flow::kJump) {
                add_hot(branch_target(n.in, rip));
            } else if (f == Flow::kBranch) {
                const uint64_t tgt = branch_target(n.in, rip);
                if (tgt <= rip) add_hot(tgt), add_cold(next);
                else add_hot(next), add_cold(tgt);
            } else if (n.in.op == 0xE8) {
                try_inline(insn_idx, branch_target(n.in, rip), next);
            }
            if (f != Flow::kPlain) break;
            rip = next;
        }
    }
    if (r.insns.empty()) return false;

    std::vector<uint8_t> leads(r.insns.size());
    for (const uint64_t rip : all_leads)
        if (const auto it = at.find(rip); it != at.end()) leads[it->second] = 1;
    for (const uint32_t idx : lead_indices)
        if (idx < leads.size()) leads[idx] = 1;
    r.blocks.clear();
    for (uint32_t i = 0; i < r.insns.size(); ++i) {
        const JitInsn* const before = i ? &r.insns[i - 1u] : nullptr;
        if (leads[i] || insn_flow(before->in) != Flow::kPlain || before->rip + before->in.len != r.insns[i].rip) r.blocks.push_back({.first = i});
        ++r.blocks.back().count;
    }
    connect(r, at, inlined_calls, inlined_rets, clone_taken, clone_next);
    return true;
}

void Jit::connect(Region& r, const std::unordered_map<uint64_t, uint32_t>& at,
                  const std::unordered_map<uint32_t, uint32_t>& inlined_calls,
                  const std::unordered_map<uint32_t, uint64_t>& inlined_rets,
                  const std::unordered_map<uint32_t, uint32_t>& clone_taken,
                  const std::unordered_map<uint32_t, uint32_t>& clone_next) {
    r.has_loop = false;
    auto edge_idx = [&](const JitBlock& from, uint32_t target_idx, uint64_t rip, bool check_loop) {
        const auto to = std::upper_bound(r.blocks.begin(), r.blocks.end(), target_idx, [](uint32_t i, const JitBlock& b) { return i < b.first; }) - 1;
        ++to->edges;
        const uint64_t source = r.insns[from.first + from.count - 1u].rip;
        if (check_loop && rip <= source) { // each loop has such an edge
            to->loop = std::max(to->loop, static_cast<uint32_t>(std::count_if(r.insns.begin(), r.insns.end(), [&](const JitInsn& n) { return n.rip >= rip && n.rip <= source; })));
            r.has_loop = true;
        }
        return static_cast<int32_t>(to - r.blocks.begin());
    };
    auto edge = [&](const JitBlock& from, uint64_t rip, bool check_loop) {
        const auto it = at.find(rip);
        if (it == at.end()) return -1;
        return edge_idx(from, it->second, rip, check_loop);
    };
    r.blocks[0].edges = 1;
    for (JitBlock& b : r.blocks) {
        const uint32_t last_idx = b.first + b.count - 1u;
        const JitInsn& n = r.insns[last_idx];
        Flow f = flow(n.in);
        if (f == Flow::kStop) {
            const uint32_t op = n.in.op;
            if (op == 0xFA || op == 0x9D || op == 0x07 || op == 0x1F || op == (kOp0F | 0xA1) || op == (kOp0F | 0xA9) || op == 0x8E || op == 0xC4 || op == 0xC5 ||
                (op == (kOp0F | 0x20) && n.in.mod == 3 && n.in.reg == 2) || op == (kOp0F | 0x31) ||
                (op == (kOp0F | 0x01) && ((n.in.mod != 3 && (n.in.reg & 7u) == 7) || (n.in.mod == 3 && (n.in.reg & 7u) == 7 && (n.in.rm & 7u) == 0))))
                f = Flow::kPlain;
        }
        b.next_rip = n.rip + n.in.len;
        if (f == Flow::kBranch || f == Flow::kJump) {
            b.taken_rip = branch_target(n.in, n.rip);
            if (const auto cit = clone_taken.find(last_idx); cit != clone_taken.end()) b.taken = edge_idx(b, cit->second, b.taken_rip, true);
            else b.taken = edge(b, b.taken_rip, true);
        }
        if (f == Flow::kBranch || f == Flow::kPlain) {
            if (const auto cit = clone_next.find(last_idx); cit != clone_next.end()) b.next = edge_idx(b, cit->second, b.next_rip, true);
            else b.next = edge(b, b.next_rip, true);
        }
        if (const auto it = inlined_calls.find(last_idx); it != inlined_calls.end()) {
            b.taken_rip = r.insns[it->second].rip;
            b.taken = edge_idx(b, it->second, b.taken_rip, false);
        }
        if (const auto it = inlined_rets.find(last_idx); it != inlined_rets.end()) {
            b.next_rip = it->second;
            b.next = edge(b, b.next_rip, false);
        }
    }
}

// What enter() compares, and the fields it reads again
void Jit::keep_code(Region& r) {
    std::vector<JitInsn*> order{};
    for (JitInsn& n : r.insns) order.push_back(&n);
    std::sort(order.begin(), order.end(), [](const JitInsn* a, const JitInsn* b) { return a->rip < b->rip; });
    r.chunks.clear(), r.bytes.clear(), r.fields.clear();
    r.direct_end = _i._state.direct_end, r.high_end = _i._state.high_end;
    r.last = 0;
    auto add = [&](uint64_t va, uint32_t bytes) {
        while (bytes) {
            const uint32_t n = std::min<uint32_t>(bytes, kPage - static_cast<uint32_t>(va % kPage));
            Region::Chunk* const c = r.chunks.empty() ? nullptr : &r.chunks.back();
            if (c && c->va + c->bytes == va && va % kPage) c->bytes += n;
            else r.chunks.push_back({va, static_cast<uint32_t>(r.bytes.size()), n, 0, nullptr});
            for (uint32_t i = 0; i < n; ++i) r.bytes.push_back(0);
            va += n, bytes -= n;
        }
    };
    uint64_t prev_va = ~uint64_t{0};
    for (JitInsn* const n : order) {
        const uint64_t va = r.base + n->rip;
        const uint32_t kept = n->patched ? n->in.len - n->in.disp_bytes - n->in.imm_bytes : n->in.len;
        r.last = std::max(r.last, n->rip + n->in.len - 1u);
        if (va != prev_va) {
            add(va, kept);
            prev_va = va;
        }
        if (!n->patched) continue;
        if (n->in.disp_bytes) r.fields.push_back({va + kept, n->in.disp_bytes, &n->in.disp, nullptr, 0});
        if (n->in.imm_bytes) r.fields.push_back({va + kept + n->in.disp_bytes, n->in.imm_bytes, &n->in.imm, nullptr, 0});
    }
    const bool prev_pf = _i._pf_fault;
    for (const Region::Chunk& c : r.chunks)
        if (const auto* p = _i.page(c.va, false, true); p && p->host) memcpy(&r.bytes[c.at], p->host + c.va % kPage, c.bytes);
    _i._ok = true, _i._pf_fault = prev_pf;
}

bool Jit::keep_code_direct(Region& r, const DirectCodeSnap& snap,
                           const std::unordered_map<uint64_t, std::array<uint8_t, kMaxInsn>>* captured) {
    std::vector<JitInsn*> order{};
    for (JitInsn& n : r.insns) order.push_back(&n);
    std::sort(order.begin(), order.end(), [](const JitInsn* a, const JitInsn* b) { return a->rip < b->rip; });
    r.chunks.clear(), r.bytes.clear(), r.fields.clear();
    r.direct_end = snap.direct_end, r.high_end = snap.high_end;
    r.last = 0;
    auto add = [&](uint64_t va, uint32_t bytes, const uint8_t* src_bytes) {
        uint32_t off = 0;
        while (bytes) {
            const uint32_t n = std::min<uint32_t>(bytes, kPage - static_cast<uint32_t>(va % kPage));
            Region::Chunk* const c = r.chunks.empty() ? nullptr : &r.chunks.back();
            if (c && c->va + c->bytes == va && va % kPage) c->bytes += n;
            else r.chunks.push_back({va, static_cast<uint32_t>(r.bytes.size()), n, 0, nullptr});
            for (uint32_t i = 0; i < n; ++i) r.bytes.push_back(src_bytes ? src_bytes[off + i] : 0);
            va += n, bytes -= n, off += n;
        }
    };
    uint64_t prev_va = ~uint64_t{0};
    for (JitInsn* const n : order) {
        const uint64_t va = r.base + n->rip;
        const uint32_t kept = n->patched ? n->in.len - n->in.disp_bytes - n->in.imm_bytes : n->in.len;
        r.last = std::max(r.last, n->rip + n->in.len - 1u);
        if (va != prev_va) {
            const uint8_t* raw_ptr = nullptr;
            if (captured) {
                const auto it = captured->find(n->rip);
                if (it == captured->end()) return false;
                raw_ptr = it->second.data();
            }
            add(va, kept, raw_ptr);
            prev_va = va;
        }
        if (!n->patched) continue;
        if (n->in.disp_bytes) r.fields.push_back({va + kept, n->in.disp_bytes, &n->in.disp, nullptr, 0});
        if (n->in.imm_bytes) r.fields.push_back({va + kept + n->in.disp_bytes, n->in.imm_bytes, &n->in.imm, nullptr, 0});
    }
    if (!captured) {
        for (const Region::Chunk& c : r.chunks) {
            const uint8_t* const src = snap.host_range(c.va, c.bytes);
            if (!src) return false;
            memcpy(&r.bytes[c.at], src, c.bytes);
        }
    }
    return true;
}

void Jit::mark_code_page(uint64_t gpa) {
    const uint64_t page = gpa / kPage;
    if (code_page(gpa)) return;
    if (page < _code_pages.size()) {
        _code_pages[static_cast<size_t>(page)] = 1;
    } else if (_code_page_cap == 0 && page < (1ull << 20)) {
        _code_pages.resize(static_cast<size_t>(page + 1u), 0);
        _code_pages[static_cast<size_t>(page)] = 1;
        _i._state.page_map = _code_pages.data();
    } else {
        _high_code_pages.insert(page);
    }
    _i._state.clear_stores(_i._state.tlb_is64);
}

bool Jit::has_code_bytes(uint64_t gpa, uint32_t bytes) const {
    if (!bytes) return false;
    if (bytes <= kPage && !code_page(gpa) && !code_page(gpa + bytes - 1u)) return false;
    for (uint32_t done = 0; done < bytes;) {
        const uint64_t cur = gpa + done;
        const uint32_t pg = static_cast<uint32_t>(cur >> JitState::kPageShift);
        const uint32_t off = static_cast<uint32_t>(cur & (kPage - 1u));
        const uint32_t chunk = std::min<uint32_t>(bytes - done, kPage - off);
        if (code_page(cur)) {
            if (const auto it = _page_bits.find(pg); it != _page_bits.end()) {
                const auto& bits = it->second;
                const uint32_t end = off + chunk - 1u, w0 = off >> 6, w1 = end >> 6;
                const uint64_t m0 = ~uint64_t{0} << (off & 63u), m1 = ~uint64_t{0} >> (63u - (end & 63u));
                if (w0 == w1) {
                    if (bits[w0] & (m0 & m1)) return true;
                } else {
                    if ((bits[w0] & m0) || (bits[w1] & m1)) return true;
                    for (uint32_t w = w0 + 1u; w < w1; ++w)
                        if (bits[w]) return true;
                }
            }
        }
        done += chunk;
    }
    return false;
}

// A single-page write may only have changed operands already read at run time.
bool Jit::refresh_fields(uint64_t gpa, uint32_t bytes, const uint8_t* page) {
    const uint32_t pg = static_cast<uint32_t>(gpa >> JitState::kPageShift);
    const auto it = _page_regions.find(pg);
    if (it == _page_regions.end()) return false;
    bool found = false;
    for (Region* const r : it->second) {
        for (const Region::Chunk& c : r->chunks)
            if (c.host && c.gpa < gpa + bytes && gpa < c.gpa + c.bytes) return false;
        for (const Region::Field& f : r->fields) {
            if (!f.host || f.gpa >= gpa + bytes || gpa >= f.gpa + f.bytes) continue;
            const uint32_t foff = static_cast<uint32_t>(f.gpa & (kPage - 1u));
            if ((f.gpa >> JitState::kPageShift) != pg || foff + f.bytes > kPage || f.host != page + foff) return false;
            found = true;
        }
    }
    if (!found) return false;
    for (Region* const r : it->second) {
        for (const Region::Field& f : r->fields) {
            if (!f.host || f.gpa >= gpa + bytes || gpa >= f.gpa + f.bytes) continue;
            uint64_t v = 0;
            memcpy(&v, f.host, f.bytes);
            *f.value = extend(v, f.bytes);
        }
    }
    return true;
}

void Jit::invalidate_page(uint64_t gpa) {
    ++_counts.invalidations;
    const uint32_t pg = static_cast<uint32_t>(gpa >> JitState::kPageShift);
    _page_bits.erase(pg);
    if (pg < _code_pages.size()) {
        _code_pages[pg] = has_code_bytes(static_cast<uint64_t>(pg + 1u) << JitState::kPageShift, 15u) ? 1u : 0u;
        if (pg > 0 && _page_bits.find(pg - 1u) == _page_bits.end()) _code_pages[pg - 1u] = 0;
    }
    if (!_high_code_pages.empty()) _high_code_pages.erase(pg);
    if (!_code_map.empty()) {
        const size_t first = static_cast<size_t>(pg) << (JitState::kPageShift - kCodeGranuleShift);
        const size_t count = 1u << (JitState::kPageShift - kCodeGranuleShift);
        if (first < _code_map.size()) {
            const size_t n = std::min(count, _code_map.size() - first);
            memset(&_code_map[first], 0, n);
            if (n == count && has_code_bytes(static_cast<uint64_t>(pg + 1u) << JitState::kPageShift, 3u))
                _code_map[first + count - 1u] = 1;
        }
    }
    if (const auto git = _gpa_vas.find(pg); git != _gpa_vas.end()) {
        for (const uint64_t va_pg : git->second) {
            if (const auto vit = _code_vas.find(va_pg); vit != _code_vas.end()) {
                auto& vec = vit->second;
                vec.erase(std::remove(vec.begin(), vec.end(), uint64_t{pg}), vec.end());
                if (vec.empty()) _code_vas.erase(vit);
            }
        }
        _gpa_vas.erase(git);
    }
    const auto it = _page_regions.find(pg);
    if (it == _page_regions.end()) return;
    for (Region* const r : it->second) {
        r->verified_gen = 0, r->marked_gen = 0;
        ++r->rejit_gen;
        r->rejit_pending = false;
        const Key k{r->base + r->rip, r->gpa_page, r->base, r->shape};
        CacheEntry& e = _cache[cache_index(k)];
        if (e.region == r) e.gen = 0, e.region = nullptr;
        JitState::Dispatch& d = _dispatch[dispatch_index(r->rip)];
        if (d.code == r->code) d = JitState::Dispatch{};
        unlink_rip(r->base + r->rip);
    }
    if (has_ics()) clear_invalid_ics();
    _page_regions.erase(it);
}

void Jit::mark_code_range(Region& r, uint64_t gpa, uint32_t bytes) {
    if (!bytes) return;
    if ((gpa & (kPage - 1u)) < 15u && gpa >= kPage) mark_code_page(gpa - 15u);
    mark_code_page(gpa);
    mark_code_page(gpa + bytes - 1u);
    if (!_code_map.empty()) {
        const uint64_t first = (gpa >= 3u ? gpa - 3u : 0u) >> kCodeGranuleShift;
        const uint64_t last = (gpa + bytes - 1u) >> kCodeGranuleShift;
        if (first < _code_map.size()) {
            const uint64_t end = std::min<uint64_t>(last, _code_map.size() - 1u);
            for (uint64_t s = first; s <= end; ++s) _code_map[static_cast<size_t>(s)] = 1;
        }
    }
    for (uint32_t done = 0; done < bytes;) {
        const uint64_t cur = gpa + done;
        const uint32_t pg = static_cast<uint32_t>(cur >> JitState::kPageShift);
        const uint32_t off = static_cast<uint32_t>(cur & (kPage - 1u));
        const uint32_t chunk = std::min<uint32_t>(bytes - done, kPage - off);
        mark_code_page(cur);
        auto& bits = _page_bits[pg];
        for (uint32_t i = 0; i < chunk; ++i) {
            const uint32_t b = off + i;
            bits[b >> 6] |= uint64_t{1} << (b & 63u);
        }
        auto& list = _page_regions[pg];
        if (std::find(list.begin(), list.end(), &r) == list.end()) list.push_back(&r);
        done += chunk;
    }
}

void Jit::invalidate_page_range(uint64_t gpa, uint32_t bytes) {
    if (!bytes) return;
    const uint32_t pg = static_cast<uint32_t>(gpa >> JitState::kPageShift);
    const auto it = _page_regions.find(pg);
    if (it == _page_regions.end()) {
        invalidate_page(gpa);
        return;
    }
    const uint64_t lo = gpa, hi = gpa + bytes;
    auto overlaps_gpa = [&](const Region& r) {
        for (const Region::Chunk& c : r.chunks)
            if (c.host && c.gpa < hi && lo < c.gpa + c.bytes) return true;
        for (const Region::Field& f : r.fields)
            if (f.host && f.gpa < hi && lo < f.gpa + f.bytes) return true;
        return false;
    };
    auto& list = it->second;
    size_t keep = 0;
    bool any_invalidated = false;
    for (size_t i = 0; i < list.size(); ++i) {
        Region* const r = list[i];
        if (!overlaps_gpa(*r)) {
            list[keep++] = r;
            continue;
        }
        any_invalidated = true;
        r->verified_gen = 0, r->marked_gen = 0;
        ++r->rejit_gen;
        r->rejit_pending = false;
        const Key k{r->base + r->rip, r->gpa_page, r->base, r->shape};
        CacheEntry& e = _cache[cache_index(k)];
        if (e.region == r) e.gen = 0, e.region = nullptr;
        JitState::Dispatch& d = _dispatch[dispatch_index(r->rip)];
        if (d.code == r->code) d = JitState::Dispatch{};
        unlink_rip(r->base + r->rip);
    }
    list.resize(keep);
    if (!any_invalidated) {
        rebuild_page_bits(pg);
        return;
    }
    ++_counts.invalidations;
    if (has_ics()) clear_invalid_ics();
    if (list.empty()) {
        _page_regions.erase(it);
        _page_bits.erase(pg);
        if (pg < _code_pages.size()) {
            _code_pages[pg] = has_code_bytes(static_cast<uint64_t>(pg + 1u) << JitState::kPageShift, 15u) ? 1u : 0u;
            if (pg > 0 && _page_bits.find(pg - 1u) == _page_bits.end()) _code_pages[pg - 1u] = 0;
        }
        if (!_high_code_pages.empty()) _high_code_pages.erase(pg);
        if (!_code_map.empty()) {
            const size_t first = static_cast<size_t>(pg) << (JitState::kPageShift - kCodeGranuleShift);
            const size_t count = 1u << (JitState::kPageShift - kCodeGranuleShift);
            if (first < _code_map.size()) {
                const size_t n = std::min(count, _code_map.size() - first);
                memset(&_code_map[first], 0, n);
                if (n == count && has_code_bytes(static_cast<uint64_t>(pg + 1u) << JitState::kPageShift, 3u))
                    _code_map[first + count - 1u] = 1;
            }
        }
        if (const auto git = _gpa_vas.find(pg); git != _gpa_vas.end()) {
            for (const uint64_t va_pg : git->second) {
                if (const auto vit = _code_vas.find(va_pg); vit != _code_vas.end()) {
                    auto& vec = vit->second;
                    vec.erase(std::remove(vec.begin(), vec.end(), uint64_t{pg}), vec.end());
                    if (vec.empty()) _code_vas.erase(vit);
                }
            }
            _gpa_vas.erase(git);
        }
        return;
    }
    rebuild_page_bits(pg);
}

void Jit::rebuild_page_bits(uint32_t pg) {
    const auto it = _page_regions.find(pg);
    if (it == _page_regions.end()) return;
    auto& bits = _page_bits[pg];
    bits.fill(0);
    auto set_bits = [&](uint64_t gpa, uint32_t bytes) {
        if ((gpa >> JitState::kPageShift) != pg) return;
        const uint32_t off = static_cast<uint32_t>(gpa & (kPage - 1u));
        const uint32_t end = std::min<uint32_t>(kPage, off + bytes);
        for (uint32_t b = off; b < end; ++b) bits[b >> 6] |= uint64_t{1} << (b & 63u);
    };
    for (const Region* const r : it->second) {
        if (!r->code || !r->verified_gen) continue;
        for (const Region::Chunk& c : r->chunks)
            if (c.host) set_bits(c.gpa, c.bytes);
        for (const Region::Field& f : r->fields)
            if (f.host) set_bits(f.gpa, f.bytes);
    }
    bool any_bits = false;
    for (const uint64_t w : bits)
        if (w) { any_bits = true; break; }
    if (!_code_map.empty()) {
        const size_t first = static_cast<size_t>(pg) << (JitState::kPageShift - kCodeGranuleShift);
        const size_t count = 1u << (JitState::kPageShift - kCodeGranuleShift);
        if (first < _code_map.size()) {
            const size_t n = std::min(count, _code_map.size() - first);
            memset(&_code_map[first], 0, n);
            if (any_bits) {
                for (uint32_t w = 0; w < kPage / 64u; ++w) {
                    const uint64_t m = bits[w];
                    if (!m) continue;
                    for (uint32_t q = 0; q < 4u; ++q) {
                        const uint32_t sub = static_cast<uint32_t>(m >> (q * 16u)) & 0xFFFFu;
                        if (!sub) continue;
                        const size_t g = first + static_cast<size_t>(w) * 4u + q;
                        if (g < _code_map.size()) _code_map[g] = 1;
                        if ((sub & 0x7u) && g > 0 && g - 1u < _code_map.size()) _code_map[g - 1u] = 1;
                    }
                }
            }
            if (n == count && has_code_bytes(static_cast<uint64_t>(pg + 1u) << JitState::kPageShift, 3u))
                _code_map[first + count - 1u] = 1;
        }
    }
    if (!any_bits) {
        _page_bits.erase(pg);
        if (!_high_code_pages.empty()) _high_code_pages.erase(pg);
    }
    if (pg < _code_pages.size()) {
        _code_pages[pg] = (any_bits || has_code_bytes(static_cast<uint64_t>(pg + 1u) << JitState::kPageShift, 15u)) ? 1u : 0u;
        if (pg > 0 && _page_bits.find(pg - 1u) == _page_bits.end())
            _code_pages[pg - 1u] = has_code_bytes(static_cast<uint64_t>(pg) << JitState::kPageShift, 15u) ? 1u : 0u;
    }
}

// Finds what the program patches, and gives up the translation.
void Jit::changed(Region& r) {
    for (const JitInsn& n : r.insns) {
        uint8_t joined[kMaxInsn];
        const uint8_t* code = nullptr;
        Insn now{};
        const size_t bytes = _i.code(r.base + n.rip, code, joined);
        if (bytes && decode(code, bytes, r.shape.mode, now) && now.same_form(n.in) && (now.imm != n.in.imm || now.disp != n.in.disp)) patched(r.base + n.rip);
    }
    const Key k{r.base + r.rip, r.gpa_page, r.base, r.shape};
    CacheEntry& e = _cache[cache_index(k)];
    if (e.region == &r) e.gen = 0, e.region = nullptr;
    evict_dispatch(r);
    if (r.code) {
        retire_patch_links(r.code);
        _code_region.erase(r.code);
    }
    std::vector<uint32_t> pages;
    auto add_page = [&](uint64_t gpa) {
        const uint32_t pg = static_cast<uint32_t>(gpa >> JitState::kPageShift);
        if (std::find(pages.begin(), pages.end(), pg) == pages.end()) pages.push_back(pg);
    };
    for (const Region::Chunk& c : r.chunks)
        if (c.host) add_page(c.gpa);
    for (const Region::Field& f : r.fields)
        if (f.host) add_page(f.gpa);
    r.drop();
    ++r.rejit_gen;
    r.rejit_pending = false;
    for (const uint32_t pg : pages) rebuild_page_bits(pg);
    constexpr uint32_t kMost = 16;
    r.changed = std::min(r.changed + 1u, kMost);
    r.wait = (1u << r.changed) - 1u;
}

void Jit::switch_cr3() {
    if (_non_global_regions.empty()) return;
    for (Region* const r : _non_global_regions) {
        r->in_non_global = false;
        r->verified_gen = 0;
        const Key k{r->base + r->rip, r->gpa_page, r->base, r->shape};
        CacheEntry& e = _cache[cache_index(k)];
        if (e.region == r) e.gen = 0, e.region = nullptr;
        JitState::Dispatch& d = _dispatch[dispatch_index(r->rip)];
        if (d.code == r->code) d = JitState::Dispatch{};
        unlink_rip(r->base + r->rip);
    }
    if (has_ics()) clear_invalid_ics();
    _non_global_regions.clear();
}

bool Jit::ensure_rejit_worker() {
    if (_rejit_worker_started) return true;
    if (_rejit_worker_failed) return false;
    _rejit_stop = false;
    const long online = sysconf(_SC_NPROCESSORS_ONLN);
    const uint32_t avail = online > 2 ? static_cast<uint32_t>(online - 1) : 1u;
    const uint32_t want = avail < kMaxRejitWorkers ? avail : kMaxRejitWorkers;
    uint32_t started = 0;
    for (uint32_t w = 0; w < want; ++w) {
        _rejit_workers[w].jit = this;
        _rejit_workers[w].id = w;
        if (_rejit_workers[w].thread.start<RejitWorker, &RejitWorker::run>(_rejit_workers[w])) ++started;
        else break;
    }
    if (started > 0) {
        _rejit_worker_count = started;
        _rejit_worker_started = true;
        return true;
    }
    _rejit_worker_failed = true;
    return false;
}

Fpu Jit::fpu_for(const Region& r) {
    X87& x = _i._state.x87;
    const uint32_t precision = (x.cw >> 8) & 3u;
    if (r.fpu_misses >= Region::kMaxFpuMisses) return Fpu::kAny;
    if (host_x87 && x.masked()) return Fpu::kHost;
    if (sizeof(uintptr_t) == 8 && x.extended(true)) return Fpu::kExtended;
    x.narrow();
    if (x.wide) return Fpu::kAny;
    return precision == 2 ? Fpu::kDouble : precision == 0 ? Fpu::kSingle : Fpu::kAny;
}

bool Jit::enqueue_rejit(Region& r, bool set_no_bail, uint8_t target_tier) {
    if (r.shape != _i._shape || (r.shape.mode != 8 && r.base != static_cast<uint32_t>(_i._g.cs.base))) return false;
    if (!ensure_rejit_worker()) return false;
    {
        Guard g(_rejit_mutex);
        if (rejit_queue_size_locked() >= kMaxRejitQueue) {
            // Back off before re-probing enter() / evict_dispatch() while async workers drain.
            r.rejit_retry_at = r.executed + 20000u;
            return true;
        }
    }
    auto job = std::make_unique<RejitJob>();
    job->target = &r;
    job->clear_gen = _clear_gen;
    job->rejit_gen = r.rejit_gen;
    job->target_tier = target_tier;
    job->set_no_bail = set_no_bail;
    job->built.rip = r.rip;
    job->built.base = r.base;
    job->built.gpa_page = r.gpa_page;
    job->built.shape = r.shape;
    job->built.no_bail = set_no_bail || r.no_bail;
    job->built.fpu = fpu_for(r);
    const uint32_t max_insns = target_tier >= 3 ? kTier3MaxInsns : kRegionInsns;
    const uint32_t inline_max = target_tier >= 3 ? kTier3InlineMax : kTier2InlineMax;
    job->max_insns = max_insns;
    job->inline_max = inline_max;
    const bool mode64 = r.shape.mode == 8;
    const bool linux_user = _i._machine.firmware() && _i._machine.firmware()->linux_user();
    const bool fast_sys = (linux_user || (!(r.shape.direct & 3u) && !_i._machine.firmware())) && (r.shape.mode == 4 || mode64) && _i._machine.vm().software();
    const bool can_offload = _patched.empty() && _i._state.direct_ram != nullptr &&
                             ((r.shape.direct & 16u) != 0 || ((r.shape.direct & 1u) != 0 && !(_i._g.cr0 & hw::kCr0Pg)));
    DirectCodeSnap snap{};
    if (can_offload) {
        snap.direct_ram = _i._state.direct_ram;
        snap.arena_size = _i._state.arena_size;
        snap.direct_end = _i._state.direct_end;
        snap.high_end = _i._state.high_end;
        snap.cs_limit = _i._g.cs.limit;
        snap.linux_user = (r.shape.direct & 16u) != 0;
        snap.fast_sys = fast_sys;
        snap.valid = true;
    }
    if (can_offload && snap.host_range(r.base + r.rip, 1) != nullptr) {
        job->offload_explore = true;
        job->snap = snap;
    } else {
        if (!explore(job->built, max_insns, inline_max)) {
            r.rejit_retry_at = r.executed + 500000u;
            return true; // keep running current tier
        }
        keep_code(job->built);
    }
    r.rejit_pending = true;
    const bool is_loop = job->offload_explore ? r.has_loop : (r.has_loop || job->built.has_loop);
    const uint32_t bucket = (target_tier <= 2 ? 0u : 2u) | (is_loop ? 0u : 1u);
    {
        Guard g(_rejit_mutex);
        _rejit_buckets[bucket].push_back(std::move(job));
    }
    _rejit_wake.signal(1);
    return true;
}

void Jit::install_completed() {
    std::deque<std::unique_ptr<RejitJob>> done;
    {
        Guard g(_rejit_mutex);
        done.swap(_rejit_done);
        __atomic_store_n(&_rejit_ready, 0u, __ATOMIC_RELEASE);
    }
    for (auto& job : done) {
        if (!job || job->clear_gen != _clear_gen || !job->target) continue;
        Region& r = *job->target;
        if (job->rejit_gen != r.rejit_gen) continue;
        r.rejit_pending = false;
        if (!job->ok || !job->built.code) {
            r.rejit_retry_at = r.executed + 500000u;
            continue;
        }
        if (r.code) {
            evict_dispatch(r);
            retire_patch_links(r.code);
            _code_region.erase(r.code);
        }
        r.insns = std::move(job->built.insns);
        r.blocks = std::move(job->built.blocks);
        r.chunks = std::move(job->built.chunks);
        r.bytes = std::move(job->built.bytes);
        r.fields = std::move(job->built.fields);
        r.last = job->built.last;
        r.direct_end = job->built.direct_end;
        r.high_end = job->built.high_end;
        r.has_loop = job->built.has_loop;
        r.image.swap(job->built.image);
        r.code = job->built.code;
#if defined(__ia64__)
        r.desc[0] = job->built.desc[0];
        r.desc[1] = job->built.desc[1];
#endif
        r.tier = job->target_tier;
        if (job->set_no_bail) r.no_bail = true;
        r.fpu = job->built.fpu;
        r.verified_gen = 0;
        r.marked_gen = 0;
        _code_region[r.code] = &r;
        for (const auto& [rip, slot] : job->links) {
            _links_by_rip[rip].push_back(slot);
            _installed_rejit_links.push_back(slot);
        }
        for (IcSlot* const ic : job->ics) _installed_rejit_ics.push_back(ic);
        if (!job->patch_links.empty()) install_patch_links(job->patch_links);
        ++_counts.translated;
    }
}

void Jit::drain_rejit(bool stop_worker) {
    __atomic_add_fetch(&_clear_gen, 1u, __ATOMIC_SEQ_CST);
    if (!_rejit_worker_started) {
        for (auto& b : _rejit_buckets) b.clear();
        _rejit_done.clear();
        __atomic_store_n(&_rejit_ready, 0u, __ATOMIC_RELEASE);
        return;
    }
    {
        Guard g(_rejit_mutex);
        for (auto& b : _rejit_buckets) b.clear();
        _rejit_done.clear();
        __atomic_store_n(&_rejit_ready, 0u, __ATOMIC_RELEASE);
        if (stop_worker) _rejit_stop = true;
    }
    if (stop_worker) {
        _rejit_wake.signal();
        for (uint32_t w = 0; w < _rejit_worker_count; ++w) _rejit_workers[w].thread.join();
        _rejit_worker_count = 0;
        _rejit_worker_started = false;
        _rejit_stop = false;
        _rejit_active = 0;
        _rejit_done.clear();
        __atomic_store_n(&_rejit_ready, 0u, __ATOMIC_RELEASE);
        return;
    }
    for (;;) {
        const uint32_t seen = _rejit_idle.count();
        {
            Guard g(_rejit_mutex);
            if (_rejit_active == 0 && rejit_queue_size_locked() == 0) {
                _rejit_done.clear();
                __atomic_store_n(&_rejit_ready, 0u, __ATOMIC_RELEASE);
                break;
            }
        }
        _rejit_idle.wait(seen);
    }
}

void Jit::rejit_worker(uint32_t worker_id) {
    RejitWorker& self = _rejit_workers[worker_id];
    struct WorkerSinkCtx {
        RejitWorker* worker;
        RejitJob* job;
    };
    auto alloc_link_fn = [](void* raw, uint64_t rip) -> void (**)(JitState*) {
        auto& c = *static_cast<WorkerSinkCtx*>(raw);
        auto* const slot = c.worker->link_pool.alloc(nullptr);
        c.job->links.emplace_back(rip, slot);
        return slot;
    };
    auto alloc_ic_fn = [](void* raw) -> IcSlot* {
        auto& c = *static_cast<WorkerSinkCtx*>(raw);
        auto* const slot = c.worker->ic_pool.alloc(IcSlot{});
        c.job->ics.push_back(slot);
        return slot;
    };
    auto read_snap_fn = [](void* raw, uint64_t va, const uint8_t*& out, uint8_t (&joined)[kMaxInsn]) -> size_t {
        return static_cast<const DirectCodeSnap*>(raw)->code(va, out, joined);
    };
    for (;;) {
        const uint32_t seen = _rejit_wake.count();
        std::unique_ptr<RejitJob> job;
        {
            Guard g(_rejit_mutex);
            if (_rejit_stop) return;
            for (uint32_t b = 0; b < 4u; ++b) {
                if (!_rejit_buckets[b].empty()) {
                    job = std::move(_rejit_buckets[b].front());
                    _rejit_buckets[b].pop_front();
                    ++_rejit_active;
                    break;
                }
            }
        }
        if (!job) {
            _rejit_wake.wait(seen);
            continue;
        }
        if (__atomic_load_n(&_clear_gen, __ATOMIC_ACQUIRE) == job->clear_gen) {
            bool arena_full = false;
            {
                Guard ag(_arena_mutex);
                arena_full = _hot_arena.full();
            }
            if (arena_full) {
                __atomic_store_n(&_hot_arena_full, 1u, __ATOMIC_RELEASE);
            } else {
                bool ready = true;
                if (job->offload_explore) {
                    std::unordered_map<uint64_t, std::array<uint8_t, kMaxInsn>> captured{};
                    ready = explore_with(job->built, job->max_insns, job->inline_max, job->snap.cs_limit, job->snap.fast_sys,
                                         nullptr, read_snap_fn, &job->snap, &captured) &&
                            keep_code_direct(job->built, job->snap, &captured);
                }
                if (ready && __atomic_load_n(&_clear_gen, __ATOMIC_ACQUIRE) == job->clear_gen) {
                    CompileCache* const rcc = ensure_worker_cache(worker_id);
                    WorkerSinkCtx wctx{&self, job.get()};
                    const CompileSink sink{job->target, alloc_link_fn, alloc_ic_fn, &wctx, &_arena_mutex};
                    // Tier 2 uses opt_level=1 (jitFast) for fast async drain; Tier 3 uses opt_level=2 (full -O2).
                    const int opt_level = job->target_tier <= 2 ? 1 : 2;
                    job->ok = compile(job->built, opt_level, &_hot_arena, nullptr, rcc, &sink, &job->patch_links);
                    Guard ag(_arena_mutex);
                    if (_hot_arena.full()) __atomic_store_n(&_hot_arena_full, 1u, __ATOMIC_RELEASE);
                }
            }
        }
        {
            Guard g(_rejit_mutex);
            if (__atomic_load_n(&_clear_gen, __ATOMIC_ACQUIRE) == job->clear_gen) {
                _rejit_done.push_back(std::move(job));
                __atomic_store_n(&_rejit_ready, 1u, __ATOMIC_RELEASE);
            }
            --_rejit_active;
        }
        _rejit_idle.signal();
    }
}

bool Jit::reverify_hw_live() {
    if (_regions.empty()) return true;
    if (_live_regions_overflow) return false;
    for (uint32_t i = 0; i < _live_region_count; ++i) {
        Region* const r = _live_regions[i];
        if (!r || !r->code || r->verified_gen != _verified_gen) continue;
        for (const Region::Chunk& c : r->chunks) {
            if (!c.host || memcmp(c.host, &r->bytes[c.at], c.bytes) != 0) return false;
        }
        for (const Region::Field& f : r->fields) {
            if (direct_field(r->shape, f.va, r->direct_end, r->high_end)) continue;
            if (!f.host) return false;
            uint64_t v = 0;
            memcpy(&v, f.host, f.bytes);
            *f.value = extend(v, f.bytes);
        }
    }
    return true;
}

bool Jit::enter(Region& r) {
    if (__builtin_expect(__atomic_load_n(&_rejit_ready, __ATOMIC_ACQUIRE) != 0, 0)) install_completed();
    if (__builtin_expect(__atomic_load_n(&_hot_arena_full, __ATOMIC_ACQUIRE) != 0, 0)) return clear(), false;
    const bool mode64 = r.shape.mode == 8;
    if (!r.code || (!mode64 && r.last > _i._g.cs.limit)) return false;
    const bool set_no_bail = !r.no_bail && (r.shape.direct & 3u) == 3u && r.retries >= 16u;
    if ((set_no_bail || r.wants_any_fpu()) && !r.rejit_pending && r.executed >= r.rejit_retry_at) {
        if (r.tier >= 2 && enqueue_rejit(r, set_no_bail, r.tier)) {
            // Async Tier 2/3 re-JIT queued; keep running current code until ready.
        } else {
            r.no_bail |= set_no_bail;
            r.fpu = fpu_for(r);
            ++r.rejit_gen;
            evict_dispatch(r);
            retire_patch_links(r.code);
            _code_region.erase(r.code);
            const int level = r.tier >= 3 ? 2 : r.tier == 2 ? 1 : -1;
            CodeArena& arena = level >= 1 ? _hot_arena : _cold_arena;
            if (arena.full()) return clear(), false;
            std::vector<PatchLink> plinks{};
            if (compile(r, level, &arena, this, nullptr, nullptr, &plinks)) {
                r.verified_gen = 0;
                r.marked_gen = 0;
                _code_region[r.code] = &r;
                if (!plinks.empty()) install_patch_links(plinks);
                ++_counts.translated;
            } else {
                r.drop();
                return false;
            }
        }
    }
    if (r.tier == 2 && !r.rejit_pending && r.executed >= tier3_threshold(r) && r.executed >= r.rejit_retry_at) {
        (void)enqueue_rejit(r, false, 3);
    }
    if (r.tier == 1 && !r.rejit_pending && r.executed >= tier2_threshold(r) && r.executed >= r.rejit_retry_at) {
        if (!enqueue_rejit(r, false, 2)) {
            // Synchronous fallback when background worker cannot be started.
            r.tier = 2;
            ++r.rejit_gen;
            evict_dispatch(r);
            retire_patch_links(r.code);
            _code_region.erase(r.code);
            if (!explore(r, kRegionInsns)) {
                r.drop();
                return false;
            }
            keep_code(r);
            r.fpu = fpu_for(r);
            if (_hot_arena.full()) return clear(), false;
            std::vector<PatchLink> plinks{};
            if (compile(r, 1, &_hot_arena, this, nullptr, nullptr, &plinks)) {
                r.verified_gen = 0;
                r.marked_gen = 0;
                _code_region[r.code] = &r;
                ++_counts.translated;
                if (!mode64 && r.last > _i._g.cs.limit) return false;
                if (!plinks.empty()) install_patch_links(plinks);
            } else {
                r.drop();
                return false;
            }
        }
    }
    if (r.verified_gen != _verified_gen) {
        bool non_global = false;
        const bool already_marked = r.marked_gen == _code_gen;
        const bool prev_pf = _i._pf_fault;
        for (Region::Chunk& c : r.chunks) {
            const Interpreter::Page* const p = _i.page(c.va, false, true);
            if (!p || !p->host) return _i._ok = true, _i._pf_fault = prev_pf, false;
            if (!p->global) non_global = true;
            const uint64_t new_gpa = p->gpa + c.va % kPage;
            const bool same_gpa = already_marked && c.host && c.gpa == new_gpa;
            c.host = p->host + c.va % kPage;
            c.gpa = new_gpa;
            const bool trust_same = same_gpa && _i._machine.vm().software();
            if (!trust_same && memcmp(c.host, &r.bytes[c.at], c.bytes)) return changed(r), false;
            const uint64_t va_pg = c.va >> JitState::kPageShift, gpa_pg = c.gpa >> JitState::kPageShift;
            if (!same_gpa) {
                auto& gvec = _code_vas[va_pg];
                if (std::find(gvec.begin(), gvec.end(), gpa_pg) == gvec.end()) {
                    gvec.push_back(gpa_pg);
                    _gpa_vas[static_cast<uint32_t>(gpa_pg)].push_back(va_pg);
                }
                _code_va_bloom[(va_pg & 4095u) >> 6] |= uint64_t{1} << (va_pg & 63u);
                mark_code_range(r, c.gpa, c.bytes);
            }
        }
        for (Region::Field& f : r.fields) {
            if (direct_field(r.shape, f.va, r.direct_end, r.high_end)) continue; // loaded directly from guest RAM in JIT
            const Interpreter::Page* const p = _i.page(f.va, false, true);
            if (!p || !p->host) return _i._ok = true, _i._pf_fault = prev_pf, false;
            if (!p->global) non_global = true;
            const uint8_t* const new_host = p->host + f.va % kPage;
            const uint64_t new_gpa = p->gpa + f.va % kPage;
            const bool same_host = already_marked && f.host == new_host && f.gpa == new_gpa;
            f.host = new_host;
            f.gpa = new_gpa;
            if (!same_host) mark_code_range(r, new_gpa, f.bytes);
            uint64_t v = 0;
            memcpy(&v, f.host, f.bytes);
            *f.value = extend(v, f.bytes);
        }
        if (non_global && !r.in_non_global) {
            r.in_non_global = true;
            _non_global_regions.push_back(&r);
        }
        if (!r.in_live_regions) {
            if (_live_region_count < kMaxLiveRegions) {
                _live_regions[_live_region_count++] = &r;
                r.in_live_regions = true;
            } else {
                _live_regions_overflow = true;
            }
        }
        r.verified_gen = _verified_gen, r.marked_gen = _code_gen;
    }
    _i._state.region = &r;
    _i._state.budget = budget(r.tier);
    _i._state.failed = 0;
    _i._state.retry = 0;
    const Key k{r.base + r.rip, r.gpa_page, r.base, r.shape};
    _cache[cache_index(k)] = {k, active_cr3(), &r, _verified_gen};
    register_dispatch(r, _i._g.cs.limit);
    r.patch_checked_gen = _patch_pending_gen;
    ++_counts.entered;
    return true;
}

bool Jit::overlaps(const Region& r, const uint8_t* host, uint32_t bytes) {
    auto in = [&](const auto& c) { return c.host && host < c.host + c.bytes && c.host < host + bytes; };
    return std::any_of(r.chunks.begin(), r.chunks.end(), in) || std::any_of(r.fields.begin(), r.fields.end(), in);
}

} // namespace vrtl
