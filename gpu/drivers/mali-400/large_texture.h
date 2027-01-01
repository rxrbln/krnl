// Resident linear textures larger than a single Utgard upload bank.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

// Individually mapped DMA banks form one contiguous texture in the
// Mali address space. Neither a stale binding nor a later upload may
// overwrite a previous version while a draw or a posted frame reads it.
struct LargeTextures {
    static constexpr unsigned kBank = PpAux::kTexMaxBytes;
    // Pair 2 MiB slots in each table, reserving the last 4 MiB range
    // for a full 1024 x 1024 atlas. Allocate physical pages on demand.
    static constexpr unsigned kWide = (PpAux::kLargeTables - 1) * 2;
    static constexpr unsigned kSlots = kWide + 1;
    static_assert(PpAux::kLargeVa + PpAux::kLargeTables * (4u << 20) <= (64u << 20));
    static_assert(4 * kBank == (1u << 22));

    struct Slot {
        uint8_t* dma[4]{};
        P::Texture tex{};
        uint64_t age = 0;
    } slots[kSlots];
    unsigned pending = 0;

    // Both staging sets reference the primary page tables. Update the
    // tables only after finishing the preceding GPU submission.
    static uint32_t* entries(unsigned slot, unsigned bank) {
        auto& primary = pp_aux.secondary ? spare : pp_aux;
        return primary.mem->large[slot / 2] + (2 * (slot % 2) + bank) * (kBank / kPageBytes);
    }

    bool release(unsigned i) {
        Slot& s = slots[i];
        bool freed = false;
        for (unsigned b = 0; b < 4; ++b) {
            if (!s.dma[b] || usr::ring_call(*device.io, usr::make_sqe(abi::OpCode::kUnmap, 0,
                    reinterpret_cast<uintptr_t>(s.dma[b]), kBank, 0, 113))) continue;
            __builtin_memset(entries(i, b), 0, sizeof(uint32_t) * (kBank / kPageBytes));
            s.dma[b] = nullptr;
            s.age = 0;
            freed = true;
        }
        return freed;
    }

    // Transfer ownership of an idle staging bank, including its page
    // entries. The previous submission has finished. All spare banks
    // and only the unused suffix of the current batch are available.
    static uint8_t* take_bank(PpAux& set, unsigned first, uint32_t* dest) {
        if (!set.mem) return nullptr;
        constexpr unsigned pages = kBank / kPageBytes;
        for (unsigned i = 8; i > first;) {
            --i;
            auto* cpu = set.extra[i];
            if (!cpu) continue;
            auto* src = set.mem->extra[i / 4] + (i % 4) * pages;
            __builtin_memcpy(dest, src, pages * sizeof(*dest));
            __builtin_memset(src, 0, pages * sizeof(*src));
            set.extra[i] = nullptr;
            return cpu;
        }
        return nullptr;
    }

    // A later client may need the staging banks back. Leave recently
    // sampled images resident across batches, and only reclaim on demand.
    bool extend(FbDev* d, unsigned bank) {
        if (pp_aux.extend(device, bank)) return true;
        if (bank >= 8) return false;
        for (unsigned i = 0; i < kSlots; ++i) {
            const auto age = slots[i].age;
            if (!age || texture_age - age < 256 || (pending & (1u << i))) continue;
            if (!finish_present(d)) return false;
            if (release(i) && pp_aux.extend(device, bank)) return true;
        }
        return false;
    }

    bool upload(unsigned i, const P::Texture& t, const P::Sampler& sampler) {
        Slot& s = slots[i];
        s.age = 0;
        const unsigned n = i == kWide ? 4 : 2;
        for (unsigned b = 0; b < n; ++b) {
            if (s.dma[b]) continue;
            auto* table = entries(i, b);
            s.dma[b] = take_bank(spare, 0, table);
            if (!s.dma[b]) s.dma[b] = take_bank(pp_aux, pass.bank, table);
            if (s.dma[b]) continue;
            uint64_t pa = 0, cpu = 0;
            if (!Mali400::allocate_window(*device.io, pa, cpu, kBank)) {
                release(i);
                return false;
            }
            s.dma[b] = reinterpret_cast<uint8_t*>(uintptr_t(cpu));
            for (unsigned off = 0; off < kBank; off += kPageBytes)
                table[off / kPageBytes] = cpu_to_le32(uint32_t(pa + off) | 7u);
        }
        uint32_t desc[16], bytes = 0;
        if (!texture(t, sampler, bytes, desc, s.dma[0], 0, false, true, s.dma)) return false;
        s.tex = t;
        ++texture_fills;
        return true;
    }

    // Pin all slots as a unit before committing any draw data. Under
    // pressure an incompatible draw can still take the software path.
    bool reserve(FbDev* d, unsigned mask, const P::Texture* tex, const P::Sampler* samp, unsigned* addresses) {
        unsigned used = pending;
        for (unsigned j = 0; mask; ++j, mask >>= 1) {
            if (!(mask & 1)) continue;
            const auto& t = tex[j];
            const bool wide = ((4u * t.width + 63u) & ~63u) * t.height > 2 * kBank;
            const unsigned end = wide ? kSlots : kWide;
            unsigned i = wide ? kWide : 0, victim = kSlots;
            for (; i < end; ++i) {
                auto& slot = slots[i];
                if (slot.age && slot.tex.content_version == t.content_version &&
                    !__builtin_memcmp(&slot.tex, &t, sizeof(t))) break;
                if (!(used & (1u << i)) && (victim == kSlots || slot.age < slots[victim].age)) victim = i;
            }
            if (i == end) {
                if (victim == kSlots || !finish_present(d)) return false;
                i = victim;
                if (!upload(i, t, samp[j])) return false;
            } else {
                ++texture_hits;
                ++texture_version_hits;
            }
            slots[i].age = ++texture_age;
            used |= 1u << i;
            addresses[j] = PpAux::kLargeVa + 2 * kBank * i;
        }
        pending = used;
        return true;
    }
};
LargeTextures large_textures;
