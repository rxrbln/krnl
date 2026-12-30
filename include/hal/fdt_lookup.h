// Property and phandle lookup on one node of a Devicetree blob, bounds-checked for the kDevMapDt* kernel ops
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/platform.h"
#include "abi/ring.h"
#include "hal/fdt.h"

namespace hal::fdt {

enum class Lookup : uint8_t { kOk, kNoNode, kNoProp, kNoEntry, kNoTarget, kMalformed };

// Raw value of property `name` of the node whose FDT_BEGIN_NODE token is at structure offset node_off
inline Lookup node_prop(const FdtView& fdt, uint32_t node_off, const char* name, const uint8_t*& data, uint32_t& len) {
    const uint8_t* const sb = fdt.struct_data();
    const char* const strs = fdt.strings_data();
    const uint32_t ss = fdt.struct_size(), strsz = fdt.strings_size();
    if (!sb || !strs || !name || ss < 4u || (node_off & 3u) || node_off > ss - 4u ||
        abi::rd_be32(sb + node_off) != kTokBeginNode)
        return Lookup::kNoNode;
    size_t name_len = 0;
    while (name[name_len]) ++name_len;
    uint32_t off = node_off + 4u, nlen = 0;
    while (off + nlen < ss && sb[off + nlen]) ++nlen;
    if (off + nlen >= ss) return Lookup::kMalformed;
    off += (nlen + 4u) & ~3u;
    // Each step moves at least 4 bytes forward, so this ends within the structure block.
    while (off <= ss - 4u) {
        const uint32_t tok = abi::rd_be32(sb + off);
        if (tok == kTokNop) {
            off += 4u;
            continue;
        }
        if (tok != kTokProp) return Lookup::kNoProp;
        if (ss - off < 12u) return Lookup::kMalformed;
        const uint32_t plen = abi::rd_be32(sb + off + 4u), nameoff = abi::rd_be32(sb + off + 8u);
        off += 12u;
        if (plen > ss - off || nameoff >= strsz) return Lookup::kMalformed;
        const uint32_t avail = strsz - nameoff;
        bool eq = name_len < avail;
        for (size_t i = 0; eq && i < name_len; ++i) eq = strs[nameoff + i] == name[i];
        if (eq && strs[nameoff + name_len] == '\0') {
            data = sb + off;
            len = plen;
            return Lookup::kOk;
        }
        off += (plen + 3u) & ~3u;
    }
    return Lookup::kMalformed;
}

struct PhandleTarget {
    uint32_t node = 0;              // structure offset of the referenced node
    uint32_t phandle = 0;
    uint64_t reg_phys = 0;          // its first reg entry through the ranges of its parents, 0 without one
    uint64_t reg_size = 0;
    const uint8_t* cells = nullptr; // big-endian specifier cells in the list property
    uint32_t cell_count = 0;
};

namespace detail {

// First node with phandle ph, its first reg and the value of cells_name in it (-1: absent or not one cell)
inline bool find_phandle(const FdtView& fdt, uint32_t ph, const char* cells_name, PhandleTarget& out, int64_t& cells) {
    bool found = false;
    if (ph == 0 || ph == 0xFFFFFFFFu) return false;
    fdt.walk([&](const Node& n) {
        if (found || n.phandle != ph) return;
        found = true;
        out.node = n.offset;
        out.phandle = ph;
        if (!n.get_reg_phys(0, out.reg_phys, out.reg_size)) out.reg_phys = out.reg_size = 0;
        cells = -1;
        uint32_t len = 0;
        const uint8_t* p = cells_name ? n.prop(cells_name, &len) : nullptr;
        if (p && len == 4u) cells = abi::rd_be32(p);
    });
    return found;
}

} // namespace detail

// Entry `index` of the phandle list `prop` of the node at node_off. With cells_name ("#gpio-cells") each entry
// has that many specifier cells, as the target declares; without, entries are single phandles. A zero phandle is
// an empty entry of one cell (Linux of_phandle_iterator_next). Targets are only looked up, never followed.
inline Lookup node_phandle(const FdtView& fdt, uint32_t node_off, const char* prop, const char* cells_name,
                           uint32_t index, PhandleTarget& out) {
    const uint8_t* data = nullptr;
    uint32_t len = 0;
    const Lookup rc = node_prop(fdt, node_off, prop, data, len);
    if (rc != Lookup::kOk) return rc;
    if (len % 4u) return Lookup::kMalformed;
    const uint32_t words = len / 4u;
    if (index >= words) return Lookup::kNoEntry;
    uint32_t last_ph = 0, last_cells = 0;
    PhandleTarget t{};
    for (uint32_t i = 0, pos = 0; pos < words; ++i) {
        const uint32_t ph = abi::rd_be32(data + pos * 4u);
        if (ph == 0) {
            if (i == index) return Lookup::kNoEntry;
            ++pos;
            continue;
        }
        if (i == index || (cells_name && ph != last_ph)) {
            int64_t cells = -1;
            if (!detail::find_phandle(fdt, ph, cells_name, t, cells)) return Lookup::kNoTarget;
            if (cells_name && cells < 0) return Lookup::kMalformed;
            last_ph = ph;
            last_cells = cells_name ? static_cast<uint32_t>(cells) : 0u;
        }
        const uint32_t count = cells_name ? last_cells : 0u;
        if (count > words - pos - 1u) return Lookup::kMalformed;
        if (i == index) {
            out = t;
            out.cells = data + (pos + 1u) * 4u;
            out.cell_count = count;
            return Lookup::kOk;
        }
        pos += 1u + count;
    }
    return Lookup::kNoEntry;
}

// Reg entry idx of the node at node_off through the ranges of its parents
inline Lookup node_reg(const FdtView& fdt, uint32_t node_off, size_t idx, uint64_t& phys, uint64_t& size) {
    Lookup rc = Lookup::kNoNode;
    fdt.walk([&](const Node& n) {
        if (n.offset != node_off) return;
        rc = n.get_reg_phys(idx, phys, size) && size ? Lookup::kOk : Lookup::kNoEntry;
    });
    return rc;
}

// Entry index of the "memory-region" list of the node at node_off; only enabled /reserved-memory children qualify
inline Lookup memory_region(const FdtView& fdt, uint32_t node_off, uint32_t index, uint64_t& base, uint64_t& size) {
    PhandleTarget t{};
    const Lookup rc = node_phandle(fdt, node_off, "memory-region", nullptr, index, t);
    if (rc != Lookup::kOk) return rc;
    bool ok = false;
    fdt.walk([&](const Node& n) {
        if (n.offset != t.node || n.depth != 2 || !n.path_starts_with("/reserved-memory/") || !n.is_okay())
            return;
        ok = n.get_reg_phys(0, base, size) && size;
    });
    return ok ? Lookup::kOk : Lookup::kNoTarget;
}

// kDevMapDtProp (phandle false) or kDevMapDtPhandle on the node at structure offset node. names: names_len bytes as
// the caller gave them plus a NUL; out_len: the caller's buffer, filled by put(offset, data, bytes) -> bool.
// platform(node, info) sets the platform index and kind of a target. Returns the length or a negative abi::ErrCode.
template <class Put, class Platform>
int32_t dt_request(const FdtView& fdt, uint32_t node, bool phandle, const char* names, size_t names_len, uint64_t entry,
                   uint32_t out_len, Put&& put, Platform&& platform) {
    size_t prop_len = 0;
    while (prop_len < names_len && names[prop_len] != '\0') ++prop_len;
    const char* cells = nullptr;
    if (prop_len == 0 || names[names_len] != '\0') return abi::kErrInval;
    if (prop_len < names_len) {
        if (!phandle || prop_len + 1u == names_len) return abi::kErrInval;
        cells = names + prop_len + 1u;
        for (size_t i = prop_len + 1u; i < names_len; ++i)
            if (names[i] == '\0') return abi::kErrInval;
    }
    const auto err = [](Lookup rc) -> int32_t {
        return rc == Lookup::kNoNode ? abi::kErrNotImpl : rc == Lookup::kMalformed ? abi::kErrInval : abi::kErrNoEnt;
    };
    if (!phandle && names_len == 1u && names[0] == '/') {
        int32_t rc = abi::kErrNotImpl;
        fdt.walk([&](const Node& n) {
            if (n.offset != node) return;
            const size_t len = n.path(nullptr, 0);
            rc = out_len && out_len < len ? static_cast<int32_t>(abi::kErrTooBig) : static_cast<int32_t>(len);
            if (out_len >= len) n.path_chars([&](size_t at, char c) { if (!put(at, &c, 1u)) rc = abi::kErrPerm; }, len);
        });
        return rc;
    }
    if (!phandle) {
        const uint8_t* data = nullptr;
        uint32_t len = 0;
        const Lookup rc = node_prop(fdt, node, names, data, len);
        if (rc != Lookup::kOk) return err(rc);
        if (len > 0x7FFFFFFFu) return abi::kErrInval;
        if (out_len == 0) return static_cast<int32_t>(len);
        if (out_len < len) return abi::kErrTooBig;
        return put(size_t{0}, data, size_t{len}) ? static_cast<int32_t>(len) : abi::kErrPerm;
    }
    if (entry > 0xFFFFFFFFu) return abi::kErrNoEnt;
    PhandleTarget tg{};
    const Lookup rc = node_phandle(fdt, node, names, cells, static_cast<uint32_t>(entry), tg);
    if (rc != Lookup::kOk) return err(rc);
    const uint64_t need = sizeof(abi::DtPhandleTarget) + uint64_t{4} * tg.cell_count;
    if (need > 0x7FFFFFFFu) return abi::kErrInval;
    if (out_len == 0) return static_cast<int32_t>(need);
    if (out_len < need) return abi::kErrTooBig;
    abi::DtPhandleTarget info{.mmio_phys = tg.reg_phys, .dev_index = abi::kDtNotPlatform, .kind = 0,
                              .phandle = tg.phandle, .cell_count = tg.cell_count, .mmio_size = tg.reg_size};
    platform(tg.node, info);
    if (!put(size_t{0}, &info, sizeof(info))) return abi::kErrPerm;
    uint32_t chunk[16];
    for (uint32_t done = 0; done < tg.cell_count;) {
        const uint32_t n = tg.cell_count - done < 16u ? tg.cell_count - done : 16u;
        for (uint32_t i = 0; i < n; ++i) chunk[i] = abi::rd_be32(tg.cells + (done + i) * 4u);
        if (!put(sizeof(info) + done * size_t{4}, chunk, n * size_t{4})) return abi::kErrPerm;
        done += n;
    }
    return static_cast<int32_t>(need);
}

} // namespace hal::fdt
