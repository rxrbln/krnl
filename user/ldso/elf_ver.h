// ELF Symbol Versioning & $ORIGIN Path Expansion helpers for krnl ld.so
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace ldso {

// ---- ELF Symbol Versioning structures (identical in ELF32 and ELF64) ----

constexpr uint16_t kVerNdxLocal     = 0u;
constexpr uint16_t kVerNdxGlobal    = 1u;
constexpr uint16_t kVerSymHidden    = 0x8000u;
constexpr uint16_t kVerSymIndexMask = 0x7FFFu;

constexpr uint16_t kVerFlgBase = 1u;
constexpr uint16_t kVerFlgWeak = 2u;

struct ElfVerdef {
    uint16_t vd_version;
    uint16_t vd_flags;
    uint16_t vd_ndx;
    uint16_t vd_cnt;
    uint32_t vd_hash;
    uint32_t vd_aux;
    uint32_t vd_next;
};

struct ElfVerdaux {
    uint32_t vda_name;
    uint32_t vda_next;
};

struct ElfVerneed {
    uint16_t vn_version;
    uint16_t vn_cnt;
    uint32_t vn_file;
    uint32_t vn_aux;
    uint32_t vn_next;
};

struct ElfVernaux {
    uint32_t vna_hash;
    uint16_t vna_flags;
    uint16_t vna_other;
    uint32_t vna_name;
    uint32_t vna_next;
};

struct VerQuery {
    const char* name = nullptr;
    uint32_t    hash = 0;
    bool        weak = false;
};

enum class VerMatch : uint8_t {
    kNone     = 0,
    kFallback = 1,
    kExact    = 2,
};

inline int ver_scmp(const char* a, const char* b) {
    if (!a || !b) return (a == b) ? 0 : (a ? 1 : -1);
    while (*a && *a == *b) { ++a; ++b; }
    return static_cast<int>(static_cast<unsigned char>(*a)) -
           static_cast<int>(static_cast<unsigned char>(*b));
}

inline uint32_t ver_sysv_hash(const char* name) {
    uint32_t h = 0;
    for (const auto* s = reinterpret_cast<const unsigned char*>(name); s && *s; ++s) {
        h = (h << 4) + *s;
        const uint32_t g = h & 0xF0000000u;
        if (g) h ^= g >> 24;
        h &= ~g;
    }
    return h;
}

inline bool ver_cstr_in_bounds(const char* strtab, uint32_t name_off,
                               uintptr_t map_lo, uintptr_t map_hi) {
    if (!strtab) return false;
    if (map_hi <= map_lo) return true;
    const uintptr_t base = reinterpret_cast<uintptr_t>(strtab);
    if (base < map_lo || base >= map_hi || static_cast<uintptr_t>(name_off) >= map_hi - base) {
        return false;
    }
    const char* s = strtab + name_off;
    const size_t max_len = static_cast<size_t>(map_hi - (base + static_cast<uintptr_t>(name_off)));
    for (size_t i = 0; i < max_len; ++i) {
        if (s[i] == '\0') return true;
    }
    return false;
}

// Look up the required version (name + SysV hash) for a DT_VERSYM index in a referencing module's DT_VERNEED.
inline VerQuery find_verneed_for_index(const ElfVerneed* verneed, size_t verneednum,
                                       const char* strtab, uint16_t ndx,
                                       uintptr_t map_lo = 0, uintptr_t map_hi = 0) {
    VerQuery q{};
    if (!verneed || !strtab || ndx < 2u) return q;
    auto in_bounds = [&](const void* p, size_t sz) -> bool {
        if (map_hi <= map_lo) return true;
        const uintptr_t a = reinterpret_cast<uintptr_t>(p);
        return a >= map_lo && a <= map_hi && sz <= map_hi - a;
    };
    const auto* vn = verneed;
    const size_t max_vn = verneednum < 4096u ? verneednum : 4096u;
    for (size_t i = 0; i < max_vn; ++i) {
        if (!in_bounds(vn, sizeof(ElfVerneed)) || !in_bounds(vn, vn->vn_aux)) break;
        const auto* vna = reinterpret_cast<const ElfVernaux*>(
            reinterpret_cast<const uint8_t*>(vn) + vn->vn_aux);
        const uint16_t cnt = vn->vn_cnt < 4096u ? vn->vn_cnt : 4096u;
        for (uint16_t j = 0; j < cnt; ++j) {
            if (!in_bounds(vna, sizeof(ElfVernaux))) break;
            if ((vna->vna_other & kVerSymIndexMask) == ndx) {
                if (!ver_cstr_in_bounds(strtab, vna->vna_name, map_lo, map_hi)) return VerQuery{};
                q.name = strtab + vna->vna_name;
                q.hash = vna->vna_hash ? vna->vna_hash : ver_sysv_hash(q.name);
                q.weak = (vna->vna_flags & kVerFlgWeak) != 0;
                return q;
            }
            if (vna->vna_next == 0 || !in_bounds(vna, vna->vna_next)) break;
            vna = reinterpret_cast<const ElfVernaux*>(
                reinterpret_cast<const uint8_t*>(vna) + vna->vna_next);
        }
        if (vn->vn_next == 0 || !in_bounds(vn, vn->vn_next)) break;
        vn = reinterpret_cast<const ElfVerneed*>(
            reinterpret_cast<const uint8_t*>(vn) + vn->vn_next);
    }
    return q;
}

// Look up the defined version (name + SysV hash) for a DT_VERSYM index in a defining module's DT_VERDEF.
inline VerQuery find_verdef_for_index(const ElfVerdef* verdef, size_t verdefnum,
                                      const char* strtab, uint16_t ndx,
                                      uintptr_t map_lo = 0, uintptr_t map_hi = 0) {
    VerQuery q{};
    if (!verdef || !strtab || ndx < 2u) return q;
    auto in_bounds = [&](const void* p, size_t sz) -> bool {
        if (map_hi <= map_lo) return true;
        const uintptr_t a = reinterpret_cast<uintptr_t>(p);
        return a >= map_lo && a <= map_hi && sz <= map_hi - a;
    };
    const auto* vd = verdef;
    const size_t max_vd = verdefnum < 4096u ? verdefnum : 4096u;
    for (size_t i = 0; i < max_vd; ++i) {
        if (!in_bounds(vd, sizeof(ElfVerdef))) break;
        if ((vd->vd_ndx & kVerSymIndexMask) == ndx && vd->vd_cnt > 0) {
            if (!in_bounds(vd, vd->vd_aux)) return VerQuery{};
            const auto* vda = reinterpret_cast<const ElfVerdaux*>(
                reinterpret_cast<const uint8_t*>(vd) + vd->vd_aux);
            if (!in_bounds(vda, sizeof(ElfVerdaux)) ||
                !ver_cstr_in_bounds(strtab, vda->vda_name, map_lo, map_hi)) return VerQuery{};
            q.name = strtab + vda->vda_name;
            q.hash = vd->vd_hash ? vd->vd_hash : ver_sysv_hash(q.name);
            return q;
        }
        if (vd->vd_next == 0 || !in_bounds(vd, vd->vd_next)) break;
        vd = reinterpret_cast<const ElfVerdef*>(
            reinterpret_cast<const uint8_t*>(vd) + vd->vd_next);
    }
    return q;
}

// Evaluate whether a candidate defined symbol at index `sym_idx` in a defining module
// matches the requested version `req_ver` (or unversioned default when req_ver.name == nullptr).
inline VerMatch match_symbol_version(const uint16_t* def_versym,
                                     const ElfVerdef* def_verdef, size_t def_verdefnum,
                                     const char* def_strtab, size_t sym_idx,
                                     const VerQuery& req_ver,
                                     uintptr_t map_lo = 0, uintptr_t map_hi = 0) {
    if (!def_versym) {
        // Defining module has no DT_VERSYM at all: unversioned global symbol.
        return req_ver.name ? VerMatch::kFallback : VerMatch::kExact;
    }
    if (map_hi > map_lo) {
        const uintptr_t base = reinterpret_cast<uintptr_t>(def_versym);
        if (base < map_lo || base >= map_hi || sym_idx >= (map_hi - base) / sizeof(uint16_t)) {
            return VerMatch::kNone;
        }
    }
    const uint16_t vs = def_versym[sym_idx];
    const uint16_t vndx = vs & kVerSymIndexMask;
    const bool hidden = (vs & kVerSymHidden) != 0;

    if (vndx == kVerNdxLocal) return VerMatch::kNone;

    if (req_ver.name != nullptr) {
        // Caller requires a specific symbol version.
        if (!def_verdef || def_verdefnum == 0) {
            // Defining module has no DT_VERDEF (unversioned library compatibility fallback).
            return (vndx == kVerNdxGlobal) ? VerMatch::kFallback : VerMatch::kNone;
        }
        if (vndx >= 2u) {
            const VerQuery def_vq = find_verdef_for_index(def_verdef, def_verdefnum, def_strtab, vndx, map_lo, map_hi);
            if (def_vq.name && def_vq.hash == req_ver.hash && ver_scmp(def_vq.name, req_ver.name) == 0) {
                // Explicitly requested version matches even if marked hidden (sym@VER).
                return VerMatch::kExact;
            }
            return VerMatch::kNone;
        }
        // vndx == kVerNdxGlobal inside a versioned library does not match an explicit versioned ref.
        return VerMatch::kNone;
    }

    // Unversioned lookup (dlsym or unversioned reference):
    // Match unversioned global or non-hidden default version (sym@@VER).
    if (vndx == kVerNdxGlobal) return VerMatch::kExact;
    if (!hidden) return VerMatch::kExact;
    // Legacy ELF rule: if a library only exports hidden version index 2, allow as fallback.
    if (vndx == 2u) return VerMatch::kFallback;
    return VerMatch::kNone;
}

// ---- $ORIGIN / ${ORIGIN} path expansion helpers ----

// Extract directory portion of `path` into `out` (e.g., "/ext2/bin/app" -> "/ext2/bin", "app" -> ".").
inline size_t dirname_of(const char* path, char* out, size_t out_cap) {
    if (!out || out_cap == 0) return 0;
    if (!path || !path[0]) {
        if (out_cap >= 2) { out[0] = '.'; out[1] = '\0'; return 1; }
        out[0] = '\0';
        return 0;
    }
    size_t len = 0;
    while (path[len]) ++len;
    while (len > 1 && path[len - 1] == '/') --len;
    size_t slash = len;
    while (slash > 0 && path[slash - 1] != '/') --slash;
    if (slash == 0) {
        if (out_cap >= 2) { out[0] = '.'; out[1] = '\0'; return 1; }
        out[0] = '\0';
        return 0;
    }
    const size_t dir_len = (slash == 1) ? 1u : (slash - 1u);
    const size_t copy = dir_len + 1u < out_cap ? dir_len : (out_cap - 1u);
    for (size_t i = 0; i < copy; ++i) out[i] = path[i];
    out[copy] = '\0';
    return copy;
}

// Expand `$ORIGIN` and `${ORIGIN}` tokens inside `entry[0..entry_len)` using `origin_dir`.
// Returns expanded length (excluding NUL), or 0 if output overflows `out_cap` (when non-empty).
inline size_t expand_origin_path(const char* entry, size_t entry_len,
                                 const char* origin_dir,
                                 char* out, size_t out_cap) {
    if (!out || out_cap == 0) return 0;
    if (!entry || entry_len == 0) {
        out[0] = '\0';
        return 0;
    }
    const char* orig = (origin_dir && origin_dir[0]) ? origin_dir : ".";
    size_t orig_len = 0;
    while (orig[orig_len]) ++orig_len;

    size_t pos = 0;
    size_t i = 0;
    while (i < entry_len) {
        bool is_tok = false;
        size_t tok_len = 0;
        if (entry[i] == '$') {
            if (i + 7 <= entry_len &&
                entry[i + 1] == 'O' && entry[i + 2] == 'R' && entry[i + 3] == 'I' &&
                entry[i + 4] == 'G' && entry[i + 5] == 'I' && entry[i + 6] == 'N' &&
                (i + 7 == entry_len || entry[i + 7] == '/' || entry[i + 7] == ':')) {
                is_tok = true;
                tok_len = 7;
            } else if (i + 9 <= entry_len &&
                       entry[i + 1] == '{' && entry[i + 2] == 'O' && entry[i + 3] == 'R' &&
                       entry[i + 4] == 'I' && entry[i + 5] == 'G' && entry[i + 6] == 'I' &&
                       entry[i + 7] == 'N' && entry[i + 8] == '}') {
                is_tok = true;
                tok_len = 9;
            }
        }
        if (is_tok) {
            if (pos + orig_len + 1u > out_cap) { out[0] = '\0'; return 0; }
            for (size_t k = 0; k < orig_len; ++k) out[pos++] = orig[k];
            i += tok_len;
        } else {
            if (pos + 2u > out_cap) { out[0] = '\0'; return 0; }
            out[pos++] = entry[i++];
        }
    }
    out[pos] = '\0';
    return pos;
}

} // namespace ldso
