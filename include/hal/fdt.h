// Shared Flattened Device Tree (FDT v17 / IEEE 1275) parser
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"

namespace hal::fdt {

inline constexpr uint32_t kMagic         = 0xd00dfeedU;
inline constexpr uint32_t kTokBeginNode  = 0x00000001U;
inline constexpr uint32_t kTokEndNode    = 0x00000002U;
inline constexpr uint32_t kTokProp       = 0x00000003U;
inline constexpr uint32_t kTokNop        = 0x00000004U;
inline constexpr uint32_t kTokEnd        = 0x00000009U;

inline constexpr size_t kDefaultMaxSize  = 16u * 1024u * 1024u;

struct Header {
    uint32_t magic;
    uint32_t totalsize;
    uint32_t off_dt_struct;
    uint32_t off_dt_strings;
    uint32_t off_mem_rsvmap;
    uint32_t version;
    uint32_t last_comp_version;
    uint32_t boot_cpuid_phys;
    uint32_t size_dt_strings;
    uint32_t size_dt_struct;
};

namespace detail {

inline bool str_eq(const char* a, const char* b) {
    if (!a || !b) return false;
    while (*a && *b) {
        if (*a++ != *b++) return false;
    }
    return *a == '\0' && *b == '\0';
}

inline size_t str_len(const char* s) {
    size_t n = 0;
    while (s && s[n]) ++n;
    return n;
}

inline bool str_starts_with(const char* s, const char* prefix) {
    if (!s || !prefix) return false;
    while (*prefix) {
        if (*s++ != *prefix++) return false;
    }
    return true;
}

inline uint64_t read_cells(const uint8_t* p, uint32_t cells) {
    uint64_t v = 0;
    for (uint32_t i = 0; i < cells; ++i) {
        v = (v << 32) | static_cast<uint64_t>(abi::rd_be32(p + i * 4u));
    }
    return v;
}

// The structure block and the strings, for scans that need no state per level
struct Block {
    const uint8_t* st       = nullptr;
    uint32_t       st_size  = 0;
    const char*    strs     = nullptr;
    uint32_t       str_size = 0;

    // The token at off: its kind in tok and the offset after it; ~0u when it is malformed or leaves the block
    uint32_t next(uint32_t off, uint32_t& tok) const {
        if (st_size < 4u || off > st_size - 4u) return ~0u;
        tok = abi::rd_be32(st + off);
        off += 4u;
        if (tok == 0x4u || tok == 0x2u || tok == 0x9u) return off; // NOP, END_NODE, END
        if (tok == 0x1u) { // BEGIN_NODE with a NUL-terminated name
            uint32_t n = 0;
            while (off + n < st_size && st[off + n] != 0) ++n;
            if (off + n >= st_size) return ~0u;
            const uint32_t aligned = (n + 1u + 3u) & ~3u;
            return aligned <= st_size - off ? off + aligned : ~0u;
        }
        if (tok != 0x3u || off + 8u > st_size) return ~0u;
        const uint32_t plen = abi::rd_be32(st + off), nameoff = abi::rd_be32(st + off + 4u);
        off += 8u;
        if (plen > st_size - off) return ~0u;
        const uint32_t aligned = (plen + 3u) & ~3u;
        if (aligned > st_size - off || nameoff >= str_size) return ~0u;
        uint32_t n = 0;
        while (nameoff + n < str_size && strs[nameoff + n] != '\0') ++n;
        return nameoff + n < str_size ? off + aligned : ~0u;
    }

    // The whole block is well formed: every token in bounds, properties only right after their FDT_BEGIN_NODE,
    // FDT_END_NODE never below the top, FDT_END with every node closed. Every token advances, so this ends.
    bool valid() const {
        uint32_t open = 0, last = 0, tok = 0;
        for (uint32_t off = 0; off != ~0u;) {
            off = next(off, tok);
            if (off == ~0u) return false;
            if (tok == 0x4u) continue;
            if (tok == 0x9u) return open == 0;
            if (tok == 0x1u) ++open;
            else if (tok == 0x2u) {
                if (open == 0) return false;
                --open;
            } else if (last != 0x1u && last != 0x3u) {
                return false;
            }
            last = tok;
        }
        return false;
    }

    // FDT_BEGIN_NODE offset of the node at depth want that is open at pos, in a valid block; ~0u without
    uint32_t open_at(uint32_t pos, uint32_t want) const {
        uint32_t depth = 0, found = ~0u, tok = 0;
        for (uint32_t off = 0; off < pos;) {
            const uint32_t at = off;
            off = next(off, tok);
            if (off == ~0u || tok == 0x9u) break;
            if (tok == 0x1u) {
                if (depth == want) found = at;
                ++depth;
            } else if (tok == 0x2u) {
                --depth;
            }
        }
        return found;
    }
};

} // namespace detail

// Parsed summary of a single FDT node, delivered to walk() callbacks once all of
// the node's properties have been seen (in pre-order, before visiting children).
struct Node {
    const char*    name              = "";
    uint32_t       depth             = 0;
    uint32_t       offset            = 0; // FDT_BEGIN_NODE token in the structure block

    // #address-cells and #size-cells inherited from parent (used to decode this node's reg).
    uint32_t       parent_addr_cells = 2;
    uint32_t       parent_size_cells = 1;

    // #address-cells and #size-cells declared on this node (for decoding children's reg/ranges).
    uint32_t       addr_cells        = 2;
    uint32_t       size_cells        = 1;

    // Common IEEE 1275 / Devicetree properties (raw pointers into the FDT blob).
    const char*    compatible_data   = nullptr;
    uint32_t       compatible_len    = 0;

    const uint8_t* reg_data          = nullptr;
    uint32_t       reg_len           = 0;

    const uint8_t* ranges_data       = nullptr;
    uint32_t       ranges_len        = 0;
    bool           has_ranges        = false;

    const uint8_t* dma_ranges_data   = nullptr;
    uint32_t       dma_ranges_len    = 0;
    bool           has_dma_ranges    = false;

    const uint8_t* interrupts_data   = nullptr;
    uint32_t       interrupts_len    = 0;

    uint32_t       interrupt_parent  = 0; // own or inherited
    bool           own_interrupt_parent = false;
    uint32_t       phandle           = 0;
    uint32_t       cpu               = 0; // phandle a /cpus/cpu-map leaf refers to
    uint32_t       redist_regions    = 1; // GICv3 #redistributor-regions
    uint32_t       irq_count         = 0; // riscv,ndev of a PLIC

    const char*    device_type       = nullptr;
    const char*    status            = nullptr;
    const char*    method            = nullptr;

    // Start of the properties in the blob, for prop().
    const uint8_t* props             = nullptr;
    const uint8_t* props_end         = nullptr;
    const char*    strings           = nullptr;
    // The whole structure block and the size of the strings, to look up ancestors: walk() keeps none
    const uint8_t* struct_base       = nullptr;
    uint32_t       struct_size       = 0;
    uint32_t       strings_size      = 0;

    detail::Block block() const { return {struct_base, struct_size, strings, strings_size}; }

    // The node at FDT_BEGIN_NODE offset off and depth of a valid block with its own properties; the parent's cells
    // and interrupt-parent stay at their defaults
    static Node at(const detail::Block& b, uint32_t off, uint32_t depth) {
        Node n{};
        n.depth = depth, n.offset = off;
        n.struct_base = b.st, n.struct_size = b.st_size, n.strings = b.strs, n.strings_size = b.str_size;
        n.props_end = b.st + b.st_size;
        uint32_t tok = 0, next = b.next(off, tok);
        if (next == ~0u || tok != kTokBeginNode) return n;
        n.name = reinterpret_cast<const char*>(b.st + off + 4u);
        n.props = b.st + next;
        for (uint32_t p = next; (next = b.next(p, tok)) != ~0u; p = next) {
            if (tok == kTokProp) {
                const uint32_t plen = abi::rd_be32(b.st + p + 4u);
                n.take_prop(b.strs + abi::rd_be32(b.st + p + 8u), b.st + p + 12u, plen);
            } else if (tok != kTokNop) {
                break;
            }
        }
        return n;
    }

    // The ancestor at depth k (< depth), found by scanning the block, with its parent's cells
    bool ancestor(uint32_t k, Node& out) const {
        if (k >= depth || !struct_base) return false;
        const detail::Block b = block();
        const uint32_t off = b.open_at(offset, k);
        if (off == ~0u) return false;
        out = at(b, off, k);
        if (k) {
            const uint32_t poff = b.open_at(off, k - 1u);
            if (poff == ~0u) return false;
            const Node p = at(b, poff, k - 1u);
            out.parent_addr_cells = p.addr_cells, out.parent_size_cells = p.size_cells;
        }
        return true;
    }

    // A property of the node itself; the ones walk() decodes
    void take_prop(const char* pname, const uint8_t* pdata, uint32_t plen) {
        if (detail::str_eq(pname, "#address-cells") && plen >= 4u) {
            addr_cells = abi::rd_be32(pdata);
        } else if (detail::str_eq(pname, "#size-cells") && plen >= 4u) {
            size_cells = abi::rd_be32(pdata);
        } else if (detail::str_eq(pname, "compatible")) {
            compatible_data = reinterpret_cast<const char*>(pdata);
            compatible_len  = plen;
        } else if (detail::str_eq(pname, "reg")) {
            reg_data = pdata;
            reg_len  = plen;
        } else if (detail::str_eq(pname, "ranges")) {
            ranges_data = pdata;
            ranges_len  = plen;
            has_ranges  = true;
        } else if (detail::str_eq(pname, "dma-ranges")) {
            dma_ranges_data = pdata;
            dma_ranges_len  = plen;
            has_dma_ranges  = true;
        } else if (detail::str_eq(pname, "interrupts")) {
            interrupts_data = pdata;
            interrupts_len  = plen;
        } else if (detail::str_eq(pname, "interrupt-parent") && plen >= 4u) {
            interrupt_parent = abi::rd_be32(pdata);
            own_interrupt_parent = true;
        } else if ((detail::str_eq(pname, "phandle") || detail::str_eq(pname, "linux,phandle")) && plen >= 4u) {
            phandle = abi::rd_be32(pdata);
        } else if (detail::str_eq(pname, "#redistributor-regions") && plen == 4u) {
            redist_regions = abi::rd_be32(pdata);
        } else if (detail::str_eq(pname, "riscv,ndev") && plen == 4u) {
            irq_count = abi::rd_be32(pdata);
        } else if (detail::str_eq(pname, "cpu") && plen == 4u) {
            cpu = abi::rd_be32(pdata);
        } else if (detail::str_eq(pname, "device_type") && plen > 0u) {
            if (pdata[plen - 1u] == '\0') device_type = reinterpret_cast<const char*>(pdata);
        } else if (detail::str_eq(pname, "method") && plen > 0u && pdata[plen - 1u] == '\0') {
            method = reinterpret_cast<const char*>(pdata);
        } else if (detail::str_eq(pname, "status") && plen > 0u) {
            if (pdata[plen - 1u] == '\0') status = reinterpret_cast<const char*>(pdata);
        }
    }

    // Any other property; null without it. walk() has checked their bounds before it delivers the node.
    const uint8_t* prop(const char* want, uint32_t* len = nullptr) const { return prop(want, detail::str_len(want), len); }
    // want_len characters of want, which need no NUL
    const uint8_t* prop(const char* want, size_t want_len, uint32_t* len) const {
        for (const uint8_t* p = props; p + 12 <= props_end;) {
            const uint32_t tok = abi::rd_be32(p);
            if (tok == kTokNop) {
                p += 4;
                continue;
            }
            if (tok != kTokProp) break;
            const uint32_t n = abi::rd_be32(p + 4);
            const char* name = strings + abi::rd_be32(p + 8);
            size_t i = 0;
            while (i < want_len && name[i] == want[i]) ++i;
            if (i == want_len && name[i] == '\0') {
                if (len) *len = n;
                return p + 12;
            }
            p += 12u + ((n + 3u) & ~3u);
        }
        return nullptr;
    }
    uint32_t prop_u32(const char* want, uint32_t fallback = 0) const {
        uint32_t len = 0;
        const uint8_t* p = prop(want, &len);
        return p && len >= 4u ? abi::rd_be32(p) : fallback;
    }

    uint64_t prop_u64(const char* want, uint64_t fallback = 0) const {
        uint32_t len = 0;
        const uint8_t* p = prop(want, &len);
        if (!p) return fallback;
        if (len >= 8u) return abi::rd_be64(p);
        if (len >= 4u) return abi::rd_be32(p);
        return fallback;
    }

    const char* prop_str(const char* want) const { return prop_str(want, detail::str_len(want)); }
    const char* prop_str(const char* want, size_t want_len) const {
        uint32_t len = 0;
        const uint8_t* p = prop(want, want_len, &len);
        return (p && len > 0u && p[len - 1u] == 0) ? reinterpret_cast<const char*>(p) : nullptr;
    }

    // Copies 6-byte Ethernet MAC from "local-mac-address" or fallback "mac-address".
    bool copy_mac_address(uint8_t out[6]) const {
        if (!out) return false;
        uint32_t len = 0;
        const uint8_t* mac = prop("local-mac-address", &len);
        if (!mac || len != 6u) mac = prop("mac-address", &len);
        if (!mac || len != 6u) return false;
        for (size_t i = 0; i < 6u; ++i) out[i] = mac[i];
        return true;
    }

    // Full path ("/" for the root), built from the names of the node and its ancestors: writes at most cap bytes
    // with the NUL and returns the length without it, so out may be null to size the buffer.
    size_t path(char* out, size_t cap) const {
        size_t len = 0;
        for_each_lineage([&](const char* name) { len += 1u + detail::str_len(name); });
        if (!len) len = 1;
        if (out && cap) {
            path_chars([&](size_t at, char c) {
                if (at + 1u < cap) out[at] = c;
            }, len);
            out[len < cap ? len : cap - 1u] = '\0';
        }
        return len;
    }
    bool path_is(const char* s, size_t slen) const {
        if (!s || path(nullptr, 0) != slen) return false;
        bool same = true;
        path_chars([&](size_t at, char c) { same = same && s[at] == c; }, slen);
        return same;
    }
    bool path_is(const char* s) const { return s && path_is(s, detail::str_len(s)); }
    bool path_starts_with(const char* prefix) const {
        if (!prefix) return false;
        const size_t plen = detail::str_len(prefix), len = path(nullptr, 0);
        if (plen > len) return false;
        bool same = true;
        path_chars([&](size_t at, char c) { same = same && (at >= plen || prefix[at] == c); }, len);
        return same;
    }

    // Status helper: per spec, absent status means "okay".
    bool is_okay() const {
        if (!status || status[0] == '\0') return true;
        return detail::str_eq(status, "okay") || detail::str_eq(status, "ok");
    }

    const char* status_str() const {
        return (status && status[0] != '\0') ? status : "okay";
    }

    // Compatible string-list iteration.
    template <typename Fn>
    void for_each_compatible(Fn&& fn) const {
        if (!compatible_data || compatible_len == 0) return;
        uint32_t pos = 0;
        while (pos < compatible_len) {
            const char* s = compatible_data + pos;
            uint32_t slen = 0;
            while (pos + slen < compatible_len && s[slen] != '\0') ++slen;
            if (slen > 0 && pos + slen < compatible_len) {
                fn(s);
            }
            pos += slen + 1u;
        }
    }

    bool has_compatible(const char* target) const {
        if (!compatible_data || compatible_len == 0 || !target) return false;
        bool matched = false;
        for_each_compatible([&](const char* c) {
            if (!matched && detail::str_eq(c, target)) matched = true;
        });
        return matched;
    }

    const char* first_compatible() const {
        if (!compatible_data || compatible_len == 0) return nullptr;
        // Verify NUL termination within compatible_len.
        for (uint32_t i = 0; i < compatible_len; ++i) {
            if (compatible_data[i] == '\0') {
                return (i > 0) ? compatible_data : nullptr;
            }
        }
        return nullptr;
    }

    // reg tuple helpers using parent's #address-cells / #size-cells.
    size_t reg_count() const {
        if (!reg_data || reg_len == 0) return 0;
        const uint32_t ac = parent_addr_cells;
        const uint32_t sc = parent_size_cells;
        if (ac == 0 || ac > 4 || sc > 2) return 0;
        const uint32_t stride = (ac + sc) * 4u;
        if (stride == 0) return 0;
        return static_cast<size_t>(reg_len / stride);
    }

    bool get_reg(size_t idx, uint64_t& out_addr, uint64_t& out_size) const {
        if (idx >= reg_count()) return false;
        const uint32_t ac = parent_addr_cells;
        const uint32_t sc = parent_size_cells;
        const uint32_t stride = (ac + sc) * 4u;
        const uint8_t* p = reg_data + idx * stride;
        // For 3-cell PCI addresses (phys.hi, phys.mid, phys.lo), take the lower 2 cells for 64-bit addr.
        if (ac == 3) {
            out_addr = detail::read_cells(p + 4u, 2u);
        } else {
            out_addr = detail::read_cells(p, ac > 2 ? 2u : ac);
        }
        out_size = (sc > 0) ? detail::read_cells(p + ac * 4u, sc) : 0u;
        return true;
    }

    // Translate a child bus address upward through ancestor `ranges` properties to a CPU physical address.
    uint64_t translate_addr(uint64_t addr) const {
        Node a;
        for (uint32_t k = depth; k-- > 0 && ancestor(k, a);) {
            const Node* p = &a;
            if (!p->has_ranges || p->ranges_len == 0u) continue;
            const size_t n = p->ranges_count();
            for (size_t i = 0; i < n; ++i) {
                uint64_t child = 0, par = 0, sz = 0;
                if (p->get_range(i, child, par, sz) && sz > 0u &&
                    addr >= child && (addr - child) < sz) {
                    addr = par + (addr - child);
                    break;
                }
            }
        }
        return addr;
    }

    bool get_reg_phys(size_t idx, uint64_t& out_addr, uint64_t& out_size) const {
        uint64_t raw = 0;
        if (!get_reg(idx, raw, out_size)) return false;
        out_addr = translate_addr(raw);
        return true;
    }

    // dma-ranges tuple helpers: (dma-bus-address, cpu-parent-address, length).
    size_t dma_ranges_count() const {
        if (!has_dma_ranges || !dma_ranges_data || dma_ranges_len == 0) return 0;
        if (addr_cells == 0 || addr_cells > 4 || parent_addr_cells == 0 ||
            parent_addr_cells > 4 || size_cells == 0 || size_cells > 2) {
            return 0;
        }
        const uint32_t stride = (addr_cells + parent_addr_cells + size_cells) * 4u;
        return stride ? static_cast<size_t>(dma_ranges_len / stride) : 0u;
    }

    bool get_dma_range(size_t idx, uint64_t& out_dma, uint64_t& out_cpu, uint64_t& out_size) const {
        if (idx >= dma_ranges_count()) return false;
        const uint32_t stride = (addr_cells + parent_addr_cells + size_cells) * 4u;
        const uint8_t* p = dma_ranges_data + idx * stride;
        out_dma = (addr_cells == 3) ? detail::read_cells(p + 4u, 2u) : detail::read_cells(p, addr_cells > 2 ? 2u : addr_cells);
        p += addr_cells * 4u;
        out_cpu = (parent_addr_cells == 3) ? detail::read_cells(p + 4u, 2u) : detail::read_cells(p, parent_addr_cells > 2 ? 2u : parent_addr_cells);
        p += parent_addr_cells * 4u;
        out_size = detail::read_cells(p, size_cells);
        return true;
    }

    // Translate a CPU physical address into this device's DMA bus address via ancestor `dma-ranges`.
    uint64_t translate_dma_addr(uint64_t cpu_addr) const {
        Node a;
        for (uint32_t k = depth; k-- > 0 && ancestor(k, a);) {
            const Node* p = &a;
            if (!p->has_dma_ranges || p->dma_ranges_len == 0u) continue;
            const size_t n = p->dma_ranges_count();
            for (size_t i = 0; i < n; ++i) {
                uint64_t dma = 0, cpu = 0, sz = 0;
                if (p->get_dma_range(i, dma, cpu, sz) && sz > 0u &&
                    cpu_addr >= cpu && (cpu_addr - cpu) < sz) {
                    cpu_addr = dma + (cpu_addr - cpu);
                    break;
                }
            }
        }
        return cpu_addr;
    }

    // ranges tuple helper: (child-bus-address, parent-bus-address, length).
    size_t ranges_count() const {
        if (!has_ranges || !ranges_data || ranges_len == 0) return 0;
        if (addr_cells == 0 || addr_cells > 4 || parent_addr_cells == 0 ||
            parent_addr_cells > 4 || size_cells == 0 || size_cells > 2) {
            return 0;
        }
        const uint32_t stride = (addr_cells + parent_addr_cells + size_cells) * 4u;
        return stride ? static_cast<size_t>(ranges_len / stride) : 0u;
    }

    bool get_range(size_t idx, uint64_t& out_child, uint64_t& out_parent, uint64_t& out_size) const {
        if (idx >= ranges_count()) return false;
        const uint32_t stride = (addr_cells + parent_addr_cells + size_cells) * 4u;
        const uint8_t* p = ranges_data + idx * stride;
        if (addr_cells == 3) {
            out_child = detail::read_cells(p + 4u, 2u);
        } else {
            out_child = detail::read_cells(p, addr_cells > 2 ? 2u : addr_cells);
        }
        p += addr_cells * 4u;
        if (parent_addr_cells == 3) {
            out_parent = detail::read_cells(p + 4u, 2u);
        } else {
            out_parent = detail::read_cells(p, parent_addr_cells > 2 ? 2u : parent_addr_cells);
        }
        p += parent_addr_cells * 4u;
        out_size = detail::read_cells(p, size_cells);
        return true;
    }

    // The node with that phandle, with its parent's cells
    bool by_phandle(uint32_t want, Node& out) const {
        if (!want || !struct_base) return false;
        const detail::Block b = block();
        uint32_t depth_at = 0, tok = 0;
        for (uint32_t off = 0, next = 0; (next = b.next(off, tok)) != ~0u && tok != 0x9u; off = next) {
            if (tok == kTokBeginNode) {
                out = at(b, off, depth_at++);
                if (out.phandle != want) continue;
                if (Node up; out.ancestor(depth_at - 2u, up)) out.parent_addr_cells = up.addr_cells, out.parent_size_cells = up.size_cells;
                return true;
            } else if (tok == 0x2u) {
                --depth_at;
            }
        }
        return false;
    }

    // Decode first interrupt number from the 1-cell (PLIC), 3-cell (ARM GIC) or BCM2835 bank and line property.
    bool first_irq(uint32_t& out_irq) const {
        if (!interrupts_data || interrupts_len < 4u) return false;
        Node ctl;
        if (interrupts_len >= 8u && interrupts_len % 8u == 0u && by_phandle(interrupt_parent, ctl) &&
            (ctl.has_compatible("brcm,bcm2835-armctrl-ic") || ctl.has_compatible("brcm,bcm2836-armctrl-ic"))) {
            const uint32_t bank = abi::rd_be32(interrupts_data), line = abi::rd_be32(interrupts_data + 4u);
            if (bank > 2u || line > 31u) return false;
            out_irq = bank ? (bank - 1u) * 32u + line : 64u + line; // hal::bcm::Bcm2835Intc
            return true;
        }
        if (interrupts_len >= 12u && (interrupts_len % 12u) == 0u) {
            const uint32_t type = abi::rd_be32(interrupts_data);
            const uint32_t num  = abi::rd_be32(interrupts_data + 4u);
            if (type == 0u) { out_irq = num + 32u; return true; } // GIC SPI
            if (type == 1u) { out_irq = num + 16u; return true; } // GIC PPI
        }
        out_irq = abi::rd_be32(interrupts_data);
        return true;
    }

    // put(index, char) for every character of the path of length len (path(nullptr, 0)), from the end up through
    // the ancestors
    template <typename Put>
    void path_chars(Put&& put, size_t len) const {
        if (!depth) {
            put(0, '/');
            return;
        }
        size_t end = len;
        for_each_lineage([&](const char* name) {
            const size_t n = detail::str_len(name);
            for (size_t i = 0; i < n; ++i) put(end - n + i, name[i]);
            end -= n + 1u;
            put(end, '/');
        });
    }

    // fn(name) for the node and its ancestors below the root, from the node up
    template <typename Fn>
    void for_each_lineage(Fn&& fn) const {
        if (!depth) return;
        fn(name);
        const detail::Block b = block();
        for (uint32_t k = depth - 1u; k > 0; --k) {
            const uint32_t off = b.open_at(offset, k);
            if (off == ~0u) break;
            fn(reinterpret_cast<const char*>(b.st + off + 4u));
        }
    }
};

class FdtView {
public:
    FdtView() = default;

    static bool is_valid(uintptr_t addr, size_t max_size = kDefaultMaxSize) {
        FdtView v;
        return parse(addr, v, max_size);
    }

    static bool parse(uintptr_t addr, FdtView& out, size_t max_size = kDefaultMaxSize) {
        if (addr == 0) return false;
        const auto* raw = reinterpret_cast<const uint8_t*>(addr);
        Header h{};
        h.magic             = abi::rd_be32(raw + 0);
        if (h.magic != kMagic) return false;

        h.totalsize         = abi::rd_be32(raw + 4);
        h.off_dt_struct     = abi::rd_be32(raw + 8);
        h.off_dt_strings    = abi::rd_be32(raw + 12);
        h.off_mem_rsvmap    = abi::rd_be32(raw + 16);
        h.version           = abi::rd_be32(raw + 20);
        h.last_comp_version = abi::rd_be32(raw + 24);
        h.boot_cpuid_phys   = abi::rd_be32(raw + 28);
        h.size_dt_strings   = abi::rd_be32(raw + 32);
        h.size_dt_struct    = abi::rd_be32(raw + 36);

        if (h.totalsize < 40u || h.totalsize > max_size) return false;
        if (h.version < 16u || h.last_comp_version > 17u) return false;

        if (h.off_dt_struct < 40u || (h.off_dt_struct & 3u) != 0u) return false;
        if (h.off_dt_struct > h.totalsize) return false;
        if (h.size_dt_struct == 0u || h.size_dt_struct > h.totalsize - h.off_dt_struct) return false;

        if (h.off_dt_strings < 40u || h.off_dt_strings > h.totalsize) return false;
        if (h.size_dt_strings > h.totalsize - h.off_dt_strings) return false;

        out.base_ = raw;
        out.hdr_  = h;
        return true;
    }

    bool valid() const { return base_ != nullptr; }
    const Header& header() const { return hdr_; }
    const uint8_t* struct_data() const { return base_ ? base_ + hdr_.off_dt_struct : nullptr; }
    uint32_t struct_size() const { return hdr_.size_dt_struct; }
    const char* strings_data() const { return base_ ? reinterpret_cast<const char*>(base_ + hdr_.off_dt_strings) : nullptr; }
    uint32_t strings_size() const { return hdr_.size_dt_strings; }

    // Walk every node in the FDT in pre-order. Callback signature: `void(const Node&)`.
    // Returns false without calling on_node for a malformed block. Constant stack: one loop with a depth count;
    // a parent's cells and interrupt-parent come back by a scan of the block where a subtree ends.
    // Cost: each scan reads the block up to the node, the interrupt-parent search once per ancestor, so the worst case
    // is O(nodes x depth x block size) (Node::ancestor: O(block size) per call); runtime hot paths keep their results.
    template <typename Fn>
    bool walk(Fn&& on_node) const {
        if (!base_) return false;
        const detail::Block b{base_ + hdr_.off_dt_struct, hdr_.size_dt_struct,
                              reinterpret_cast<const char*>(base_ + hdr_.off_dt_strings), hdr_.size_dt_strings};
        if (!b.valid()) return false;
        Node cur{};
        bool pending = false;                  // cur begun, not delivered yet
        uint32_t depth = 0;                    // open nodes
        uint32_t ac = 2u, sc = 1u, ip = 0u;    // of the innermost open node, for its children
        bool ctx = true;                       // ac, sc, ip valid
        uint32_t tok = 0;
        for (uint32_t off = 0, next = 0; (next = b.next(off, tok)) != ~0u; off = next) {
            if (tok == kTokEnd) return true;
            if (tok == kTokBeginNode) {
                if (pending) {
                    on_node(static_cast<const Node&>(cur));
                    pending = false;
                    ac = cur.addr_cells, sc = cur.size_cells, ip = cur.interrupt_parent, ctx = true;
                } else if (!ctx) {
                    parent_context(b, off, depth, ac, sc, ip);
                    ctx = true;
                }
                cur = Node::at(b, off, depth);
                cur.parent_addr_cells = ac, cur.parent_size_cells = sc;
                if (!cur.own_interrupt_parent) cur.interrupt_parent = ip;
                pending = true;
                ++depth;
            } else if (tok == kTokEndNode) {
                if (pending) {
                    on_node(static_cast<const Node&>(cur));
                    pending = false;
                } else {
                    ctx = false; // a node with children ends: its parent's context is gone
                }
                if (--depth == 0) ac = 2u, sc = 1u, ip = 0u, ctx = true;
            }
        }
        return false;
    }

    // Calls fn(base, size) for the memory reservation block and the fixed ranges of /reserved-memory.
    template <typename Fn>
    void for_each_reserved(Fn&& fn) const {
        if (!base_) return;
        for (uint32_t at = hdr_.off_mem_rsvmap; at >= 40u && at <= hdr_.totalsize - 16u; at += 16u) {
            const uint64_t base = abi::rd_be64(base_ + at), size = abi::rd_be64(base_ + at + 8u);
            if (base == 0 && size == 0) break;
            if (size != 0) fn(base, size);
        }
        walk([&](const Node& n) {
            if (n.depth != 2 || !n.path_starts_with("/reserved-memory/") || !n.is_okay()) return;
            for (size_t i = 0; i < n.reg_count(); ++i) {
                uint64_t base = 0, size = 0;
                if (n.get_reg(i, base, size) && size != 0) fn(base, size);
            }
        });
    }

    // /chosen/stdout-path without ":options", with an /aliases name expanded: a pointer into the blob and its length.
    bool stdout_path(const char*& out, size_t& out_len) const {
        if (!base_) return false;
        const char* raw = nullptr;
        walk([&](const Node& n) {
            if (n.depth == 1 && detail::str_eq(n.name, "chosen")) {
                raw = n.prop_str("stdout-path");
                if (!raw) raw = n.prop_str("linux,stdout-path");
            }
        });
        if (!raw || raw[0] == '\0') return false;
        size_t len = 0;
        while (raw[len] != '\0' && raw[len] != ':') ++len;
        if (raw[0] == '/') {
            out = raw, out_len = len;
            return true;
        }
        const char* resolved = nullptr;
        walk([&](const Node& n) {
            if (n.depth == 1 && detail::str_eq(n.name, "aliases")) resolved = n.prop_str(raw, len);
        });
        if (!resolved || resolved[0] != '/') return false;
        out = resolved, out_len = detail::str_len(resolved);
        return true;
    }

private:
    // Cells and effective interrupt-parent of the node open at depth - 1 around pos, found by scanning
    static void parent_context(const detail::Block& b, uint32_t pos, uint32_t depth, uint32_t& ac, uint32_t& sc, uint32_t& ip) {
        ac = 2u, sc = 1u, ip = 0u;
        if (!depth) return;
        const uint32_t off = b.open_at(pos, depth - 1u);
        if (off == ~0u) return;
        const Node p = Node::at(b, off, depth - 1u);
        ac = p.addr_cells, sc = p.size_cells;
        if (p.own_interrupt_parent) {
            ip = p.interrupt_parent;
            return;
        }
        for (uint32_t k = depth - 1u; k-- > 0;) {
            const uint32_t aoff = b.open_at(off, k);
            if (aoff == ~0u) return;
            const Node a = Node::at(b, aoff, k);
            if (a.own_interrupt_parent) {
                ip = a.interrupt_parent;
                return;
            }
        }
    }

    const uint8_t* base_ = nullptr;
    Header         hdr_{};
};

// Kernel command line in /chosen, inside the tree at dtb_addr; null without one.
inline const char* bootargs(uintptr_t dtb_addr) {
    const char* args = nullptr;
    FdtView fdt;
    if (!FdtView::parse(dtb_addr, fdt)) return nullptr;
    fdt.walk([&](const Node& n) {
        uint32_t len = 0;
        const uint8_t* p = n.depth == 1 && detail::str_eq(n.name, "chosen") ? n.prop("bootargs", &len) : nullptr;
        if (p && len && p[len - 1u] == 0) args = reinterpret_cast<const char*>(p);
    });
    return args;
}

inline void copy_bootargs(const FdtView& fdt, char* dst, size_t cap) {
    if (!dst || !cap) return;
    fdt.walk([&](const Node& n) {
        if (n.depth == 1 && detail::str_eq(n.name, "chosen")) {
            uint32_t len = 0;
            if (const auto* s = n.prop("bootargs", &len); s && len) {
                const size_t copy = len < cap ? len : cap - 1u;
                for (size_t i = 0; i < copy; ++i) dst[i] = static_cast<char>(s[i]);
                dst[copy] = '\0';
            }
        }
    });
}

inline bool find_memory(const FdtView& fdt, uint64_t expected_base, uint64_t min_size, uint64_t& out_size) {
    bool found = false;
    fdt.walk([&](const Node& n) {
        if (n.device_type && detail::str_eq(n.device_type, "memory")) {
            uint64_t base = 0, size = 0;
            if (n.get_reg(0, base, size) && base == expected_base && size >= min_size) {
                out_size = size;
                found = true;
            }
        }
    });
    return found;
}

// The lowest address of the RAM
inline bool find_memory_base(const FdtView& fdt, uint64_t& out_base) {
    bool found = false;
    fdt.walk([&](const Node& n) {
        uint64_t base = 0, size = 0;
        if (!n.device_type || !detail::str_eq(n.device_type, "memory") || !n.get_reg(0, base, size) || !size) return;
        if (!found || base < out_base) out_base = base;
        found = true;
    });
    return found;
}

} // namespace hal::fdt
