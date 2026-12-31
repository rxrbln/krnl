// Shared Open Firmware / Sun PROM v2 -> Flattened Device Tree (FDT v17) flattener
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"
#include "hal/fdt.h"

namespace hal::ofw {

// Core iterative DFS + FDT v17 serializer shared by IEEE 1275 OFW and Sun4m PROM v2/v3.
// Everything lives in buf: the struct block grows up from the header, the string table and the node stack share the
// top. Nothing is cut: when the tree does not fit, the result is 0 and the caller retries with a larger buffer.
// `ops` must provide:
//   int32_t root();
//   int32_t peer(int32_t ph);
//   int32_t child(int32_t ph);
//   const char* node_name(int32_t ph, char* buf, size_t cap, bool& more); // more: buf too small
//   const char* nextprop(int32_t ph, const char* prev, char* scratch);    // kPropNameBuf bytes, nullptr at the end
//   int32_t getproplen(int32_t ph, const char* name);
//   int32_t getprop(int32_t ph, const char* name, void* out, uint32_t max_len);
constexpr size_t kPropNameBuf = 64u; // nextprop buffer: at most 31 characters by IEEE 1275 6.3.2.4, but PAPR has longer names

template <typename TreeOps>
inline uint32_t flatten_tree_to_fdt(uint8_t* buf, size_t cap, TreeOps&& ops) {
    constexpr size_t kHdrSize = 40u;
    constexpr size_t kRsvSize = 16u; // 1 empty terminator entry (addr=0, size=0)
    constexpr size_t kStructOff = kHdrSize + kRsvSize;
    if (!buf || cap < kStructOff + 16u || cap > 0xffffffffu) return 0;

    // [kStructOff, kStructOff + st_len) struct | free | [str_lo, str_lo + str_len) strings | slack | [stk_lo, top) stack
    const size_t top = cap & ~size_t{3u};
    size_t st_len = 0, str_lo = top, str_len = 0, stk_lo = top;
    bool overflow = false;

    auto move_strings = [&](size_t to) {
        if (to < str_lo) {
            for (size_t i = 0; i < str_len; ++i) buf[to + i] = buf[str_lo + i];
        } else {
            for (size_t i = str_len; i-- > 0;) buf[to + i] = buf[str_lo + i];
        }
        str_lo = to;
    };
    // n free bytes after the struct block: takes back the slack between strings and stack
    auto struct_room = [&](size_t n) {
        if (overflow) return false;
        if (kStructOff + st_len + n <= str_lo) return true;
        if (kStructOff + st_len + n > stk_lo - str_len) { overflow = true; return false; }
        move_strings(stk_lo - str_len);
        return true;
    };
    // n free bytes between strings and stack: moves the strings down, by their size at least, so moves stay rare
    auto top_room = [&](size_t n) {
        if (overflow) return false;
        const size_t slack = stk_lo - str_lo - str_len;
        if (slack >= n) return true;
        const size_t below = str_lo - kStructOff - st_len;
        if (slack + below < n) { overflow = true; return false; }
        size_t shift = str_len + n;
        if (shift > below) shift = below;
        if (slack + shift < n) shift = n - slack;
        move_strings(str_lo - shift);
        return true;
    };
    auto put_u32 = [&](uint32_t v) {
        if (!struct_room(4u)) return;
        abi::wr_be32(buf + kStructOff + st_len, v);
        st_len += 4u;
    };
    // n bytes already at the end of the struct block, padded to 4
    auto commit_bytes = [&](size_t n) {
        const size_t aligned = (n + 3u) & ~size_t{3u};
        for (size_t i = n; i < aligned; ++i) buf[kStructOff + st_len + i] = 0;
        st_len += aligned;
    };
    auto intern_str = [&](const char* s) -> uint32_t {
        size_t slen = 0;
        while (s[slen] != '\0') ++slen;
        for (size_t off = 0; off < str_len; ) {
            const char* cur = reinterpret_cast<const char*>(buf + str_lo + off);
            size_t clen = 0;
            while (off + clen < str_len && cur[clen] != '\0') ++clen;
            if (clen == slen) {
                bool eq = true;
                for (size_t i = 0; i < slen; ++i) {
                    if (cur[i] != s[i]) { eq = false; break; }
                }
                if (eq) return static_cast<uint32_t>(off);
            }
            off += clen + 1u;
        }
        if (!top_room(slen + 1u)) return 0;
        const uint32_t off = static_cast<uint32_t>(str_len);
        for (size_t i = 0; i <= slen; ++i) buf[str_lo + str_len + i] = static_cast<uint8_t>(s[i]);
        str_len += slen + 1u;
        return off;
    };
    auto push = [&](int32_t ph) {
        if (!top_room(4u)) return false;
        stk_lo -= 4u;
        const auto v = static_cast<uint32_t>(ph);
        for (size_t i = 0; i < 4u; ++i) buf[stk_lo + i] = static_cast<uint8_t>(v >> (8u * i));
        return true;
    };
    auto stack_top = [&]() {
        uint32_t v = 0;
        for (size_t i = 0; i < 4u; ++i) v |= static_cast<uint32_t>(buf[stk_lo + i]) << (8u * i);
        return static_cast<int32_t>(v);
    };
    auto valid = [](int32_t ph) { return ph != 0 && ph != -1; };

    // FDT_BEGIN_NODE with the unit-qualified basename ("" for the root) and all properties
    char names[2][kPropNameBuf];
    auto begin_node = [&](int32_t ph, bool is_root) {
        put_u32(hal::fdt::kTokBeginNode);
        const char* name = "";
        for (int pass = 0; !is_root && pass < 2 && !overflow; ++pass) {
            if (pass && !struct_room(stk_lo - str_len - kStructOff - st_len)) break;
            bool more = false;
            char* area = reinterpret_cast<char*>(buf + kStructOff + st_len);
            const size_t avail = str_lo - kStructOff - st_len;
            name = "";
            if (avail) name = ops.node_name(ph, area, avail, more);
            else more = true;
            if (!more) break;
            if (pass) overflow = true;
        }
        if (overflow) return;
        if (!name) name = "";
        size_t nlen = 0;
        while (name[nlen] != '\0') ++nlen;
        if (!struct_room((nlen + 1u + 3u) & ~size_t{3})) return;
        uint8_t* dst = buf + kStructOff + st_len;
        for (size_t i = 0; i < nlen; ++i) dst[i] = static_cast<uint8_t>(name[i]);
        dst[nlen] = 0;
        commit_bytes(nlen + 1u);

        const char* prev = "";
        for (unsigned which = 0; !overflow; which ^= 1u) {
            const char* prop = ops.nextprop(ph, prev, names[which]);
            if (!prop || prop[0] == '\0') break;
            prev = prop;

            const int32_t vlen = ops.getproplen(ph, prop);
            if (vlen < 0) continue;
            uint32_t actual = static_cast<uint32_t>(vlen);
            const size_t hdr = st_len;
            if (!struct_room(12u + ((size_t{actual} + 3u) & ~size_t{3u}))) break;
            if (actual > 0) {
                const int32_t got = ops.getprop(ph, prop, buf + kStructOff + hdr + 12u, actual);
                if (got < 0) continue;
                if (static_cast<uint32_t>(got) < actual) actual = static_cast<uint32_t>(got);
            }
            st_len += 12u;
            commit_bytes(actual);
            const uint32_t nameoff = intern_str(prop);
            if (overflow) break;
            abi::wr_be32(buf + kStructOff + hdr, hal::fdt::kTokProp);
            abi::wr_be32(buf + kStructOff + hdr + 4u, actual);
            abi::wr_be32(buf + kStructOff + hdr + 8u, nameoff);
        }
    };

    const int32_t root = ops.root();
    if (!valid(root)) return 0;

    // Pre-order DFS with a stack of phandles: descend into the first child, else close the node and go to its peer.
    push(root);
    begin_node(root, true);
    bool descend = true;
    while (stk_lo < top && !overflow) {
        const int32_t ph = stack_top();
        const int32_t ch = descend ? ops.child(ph) : 0;
        if (valid(ch)) {
            if (!push(ch)) break;
            begin_node(ch, false);
            continue;
        }
        put_u32(hal::fdt::kTokEndNode);
        stk_lo += 4u;
        if (stk_lo == top) break;
        const int32_t pe = ops.peer(ph);
        descend = valid(pe);
        if (descend && push(pe)) begin_node(pe, false);
    }

    put_u32(hal::fdt::kTokEnd);
    if (overflow) return 0;

    // Strings right after the struct block, then the FDT v17 header.
    const uint32_t off_rsv    = static_cast<uint32_t>(kHdrSize);
    const uint32_t off_struct = static_cast<uint32_t>(kStructOff);
    const uint32_t off_str    = off_struct + static_cast<uint32_t>(st_len);
    const size_t   total      = (off_str + str_len + 7u) & ~size_t{7u};
    if (total > cap) return 0;

    move_strings(off_str);
    for (size_t i = off_str + str_len; i < total; ++i) buf[i] = 0;

    for (size_t i = 0; i < kRsvSize; ++i) buf[off_rsv + i] = 0;
    abi::wr_be32(buf + 0,  hal::fdt::kMagic);
    abi::wr_be32(buf + 4,  static_cast<uint32_t>(total));
    abi::wr_be32(buf + 8,  off_struct);
    abi::wr_be32(buf + 12, off_str);
    abi::wr_be32(buf + 16, off_rsv);
    abi::wr_be32(buf + 20, 17u); // version
    abi::wr_be32(buf + 24, 16u); // last_comp_version
    abi::wr_be32(buf + 28, 0u);  // boot_cpuid_phys
    abi::wr_be32(buf + 32, static_cast<uint32_t>(str_len));
    abi::wr_be32(buf + 36, static_cast<uint32_t>(st_len));
    return static_cast<uint32_t>(total);
}

// A pointer as a client interface cell, computed when called. ppc32's prom_init runs before start.S's relocation
// and has no data relocation, so constant pointer arrays would carry link-time addresses.
template <typename Cell>
inline Cell cell_of(const void* p) {
    asm("" : "+r"(p));
    return static_cast<Cell>(reinterpret_cast<uintptr_t>(p));
}

// Walks an IEEE 1275 Open Firmware device tree using `call(Cell* args)` and
// writes a self-contained FDT v17 blob into `buf[0..cap)`.
// `Cell` is uint32_t on PowerPC (32/64-bit OpenBIOS) and uint64_t on SPARC64.
// Returns the FDT total size in bytes on success, or 0 on failure.
template <typename Cell, typename CallFn>
inline uint32_t flatten_to_fdt(uint8_t* buf, size_t cap, CallFn&& call) {
    struct Ieee1275Ops {
        CallFn& call;
        static Cell to_cell(const void* p) { return cell_of<Cell>(p); }
        int32_t root() {
            Cell a[5] = { to_cell("finddevice"), 1, 1, to_cell("/"), static_cast<Cell>(-1) };
            call(a);
            return static_cast<int32_t>(a[4]);
        }
        int32_t peer(int32_t ph) {
            Cell a[5] = { to_cell("peer"), 1, 1, static_cast<Cell>(static_cast<uint32_t>(ph)), 0 };
            call(a);
            return static_cast<int32_t>(a[4]);
        }
        int32_t child(int32_t ph) {
            Cell a[5] = { to_cell("child"), 1, 1, static_cast<Cell>(static_cast<uint32_t>(ph)), 0 };
            call(a);
            return static_cast<int32_t>(a[4]);
        }
        const char* node_name(int32_t ph, char* out, size_t max_len, bool& more) {
            out[0] = '\0';
            Cell a[7] = {
                to_cell("package-to-path"), 3, 1,
                static_cast<Cell>(static_cast<uint32_t>(ph)),
                to_cell(out), static_cast<Cell>(max_len - 1u), static_cast<Cell>(-1),
            };
            call(a);
            const int32_t plen = static_cast<int32_t>(a[6]);
            if (plen <= 0) return "";
            if (static_cast<size_t>(plen) >= max_len) {
                more = true;
                return "";
            }
            size_t end = static_cast<size_t>(plen);
            out[end] = '\0';
            while (end > 0 && out[end - 1u] == '\0') --end;
            while (end > 1u && out[end - 1u] == '/') --end;
            out[end] = '\0';
            size_t slash = end;
            while (slash > 0 && out[slash - 1u] != '/') --slash;
            return out + slash;
        }
        const char* nextprop(int32_t ph, const char* prev, char* out) {
            out[0] = '\0';
            Cell a[7] = {
                to_cell("nextprop"), 3, 1,
                static_cast<Cell>(static_cast<uint32_t>(ph)),
                to_cell(prev), to_cell(out), static_cast<Cell>(-1),
            };
            call(a);
            return static_cast<int32_t>(a[6]) > 0 ? out : nullptr;
        }
        int32_t getproplen(int32_t ph, const char* name) {
            Cell a[6] = {
                to_cell("getproplen"), 2, 1,
                static_cast<Cell>(static_cast<uint32_t>(ph)),
                to_cell(name), static_cast<Cell>(-1),
            };
            call(a);
            return static_cast<int32_t>(a[5]);
        }
        int32_t getprop(int32_t ph, const char* name, void* out, uint32_t max_len) {
            Cell a[8] = {
                to_cell("getprop"), 4, 1,
                static_cast<Cell>(static_cast<uint32_t>(ph)),
                to_cell(name), to_cell(out), static_cast<Cell>(max_len), static_cast<Cell>(-1),
            };
            call(a);
            return static_cast<int32_t>(a[7]);
        }
    };
    return flatten_tree_to_fdt(buf, cap, Ieee1275Ops{call});
}

// Sun4m OpenBOOT PROM v2/v3 linux_nodeops table (romvec->pv_nodeops at offset 0x1C).
struct SunPromNodeOps {
    int32_t (*no_nextnode)(int32_t node);
    int32_t (*no_child)(int32_t node);
    int32_t (*no_proplen)(int32_t node, const char* name);
    int32_t (*no_getprop)(int32_t node, const char* name, char* val);
    int32_t (*no_setprop)(int32_t node, const char* name, char* val, int32_t len);
    const char* (*no_nextprop)(int32_t node, const char* name);
};

// Walks a Sun4m OpenBOOT PROM v2/v3 device tree via `pv_nodeops` into an FDT v17 blob.
inline uint32_t flatten_prom_v2_to_fdt(uint8_t* buf, size_t cap, const SunPromNodeOps* nops) {
    if (!nops || !nops->no_nextnode || !nops->no_child || !nops->no_proplen ||
        !nops->no_getprop || !nops->no_nextprop) {
        return 0;
    }
    struct PromV2Ops {
        const SunPromNodeOps* nops;
        int32_t root() { return nops->no_nextnode(0); }
        int32_t peer(int32_t ph) { return nops->no_nextnode(ph); }
        int32_t child(int32_t ph) { return nops->no_child(ph); }
        const char* node_name(int32_t ph, char* out, size_t max_len, bool& more) {
            const int32_t len = nops->no_proplen(ph, "name");
            if (len <= 0) return "";
            if (static_cast<size_t>(len) >= max_len) {
                more = true;
                return "";
            }
            if (nops->no_getprop(ph, "name", out) < 0) return "";
            out[len] = '\0';
            return out;
        }
        const char* nextprop(int32_t ph, const char* prev, char*) {
            return nops->no_nextprop(ph, prev);
        }
        int32_t getproplen(int32_t ph, const char* name) {
            return nops->no_proplen(ph, name);
        }
        int32_t getprop(int32_t ph, const char* name, void* out, uint32_t max_len) {
            // no_getprop has no length parameter: the flattener asks with the full getproplen size
            const int32_t len = nops->no_proplen(ph, name);
            if (len < 0 || static_cast<uint32_t>(len) > max_len) return -1;
            return nops->no_getprop(ph, name, static_cast<char*>(out));
        }
    };
    return flatten_tree_to_fdt(buf, cap, PromV2Ops{nops});
}

} // namespace hal::ofw
