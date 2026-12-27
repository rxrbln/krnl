// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// PCI bus bindings shared by boot services and the device manager.
#pragma once

#include "abi/pci.h"
#include "abi/platform.h"
#include "klog.h"
#include "ring_client.h"

namespace usr {

// Match one complete field within a /dev/pci row, key with the space before and the '=' after it.
inline bool pci_field_is(const char* line, size_t len, const char* key, const char* value) {
    const size_t k = cstr_len(key), n = cstr_len(value);
    for (size_t i = 0; i + k + n < len; ++i) {
        if (__builtin_memcmp(line + i, key, k) != 0) continue;
        return __builtin_memcmp(line + i + k, value, n) == 0 && line[i + k + n] == ' ';
    }
    return false;
}

inline bool pci_driver_is(const char* line, size_t len, const char* driver) { return pci_field_is(line, len, " drv=", driver); }

inline int32_t pci_command(abi::IoRing& ring, const char* cmd, size_t len) {
    const int32_t fd = p9_open(ring, "/dev/pci", abi::kOpenWrite);
    if (fd < 0) return fd;
    const int32_t rc = ring_call(ring, make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                                reinterpret_cast<uintptr_t>(cmd), static_cast<uint32_t>(len), 0, 117));
    ring_call(ring, make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 118));
    return rc;
}

// Lets the device do DMA; its driver has reset it before. Nothing to do for devices that are not on a PCI bus.
inline void pci_dma_on(abi::IoRing& ring, uint32_t bdf) {
    abi::Sqe q = make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapPciDmaOn, 119);
    q.aux[0] = bdf;
    if (const int32_t r = ring_call(ring, q); r != 0) KlogLine(ring).s("pci: no DMA for device ").x(bdf).s(", error ").u(static_cast<uint32_t>(-r));
}

inline void pci_dma_on(abi::IoRing& ring, const abi::PciDevInfo& p) {
    if (p.vendor) pci_dma_on(ring, abi::pci_encode_bdf(p.bus, p.slot, p.func));
}

// The VirtIO boot device of kDevMap op 1 and 2; without a vendor if it is not on a PCI bus.
inline abi::PciDevInfo pci_info_of(const abi::BlkDevInfo& boot) {
    abi::PciDevInfo p{};
    p.present = boot.present;
    p.irq = boot.irq;
    if (boot.io_port) {
        p.bar[0].addr = boot.io_port;
        p.bar[0].flags = abi::kPciBarIo;
    }
    if (boot.pci_bdf) {
        const uint32_t bdf = boot.pci_bdf - 1u;
        p.vendor = abi::kPciVendVirtio;
        p.bus = static_cast<uint8_t>(bdf >> 8);
        p.slot = static_cast<uint8_t>(bdf >> 3 & 0x1Fu);
        p.func = static_cast<uint8_t>(bdf & 7u);
    }
    return p;
}

// "BB:SS.F" and NUL of an address made by pci_encode_bdf.
inline void pci_format_bdf(char row[8], uint32_t bdf) {
    constexpr char hex[] = "0123456789abcdef";
    const uint32_t slot = (bdf >> 3) & 0x1Fu;
    row[0] = hex[(bdf >> 12) & 15u], row[1] = hex[(bdf >> 8) & 15u], row[2] = ':';
    row[3] = hex[slot >> 4], row[4] = hex[slot & 15u], row[5] = '.', row[6] = hex[bdf & 7u], row[7] = '\0';
}

// The first seven bytes of the row are the PCI address BB:SS.F.
inline int32_t pci_unbind(abi::IoRing& ring, const char* row) {
    char cmd[16] = "unbind ";
    for (size_t i = 0; i < 7; ++i) cmd[7 + i] = row[i];
    return pci_command(ring, cmd, 14);
}

inline int32_t pci_bind(abi::IoRing& ring, const char* row, const char* driver, uint32_t pid) {
    char cmd[64] = "bind ";
    // "bind BB:SS.F " + name + space + 10 decimal digits + NUL
    if (13 + cstr_len(driver) + 1 + 10 >= sizeof(cmd)) return abi::kErrInval;
    for (size_t i = 0; i < 7; ++i) cmd[5 + i] = row[i];
    cmd[12] = ' ';
    size_t len = append_str(cmd, 13, driver);
    if (pid) {
        cmd[len++] = ' ';
        len = append_uint(cmd, len, pid);
    }
    return pci_command(ring, cmd, len);
}

// Parses `digits` hex characters; returns ~0u on invalid hex.
inline uint32_t pci_parse_hex(const char* s, int digits) {
    uint32_t v = 0;
    for (int i = 0; i < digits; ++i) {
        const char c = s[i];
        uint32_t d = 0xFFu;
        if (c >= '0' && c <= '9') d = static_cast<uint32_t>(c - '0');
        else if (c >= 'a' && c <= 'f') d = static_cast<uint32_t>(10 + c - 'a');
        else if (c >= 'A' && c <= 'F') d = static_cast<uint32_t>(10 + c - 'A');
        if (d > 15u) return ~0u;
        v = (v << 4) | d;
    }
    return v;
}

struct PciRow {
    const char* line;
    size_t len;
    uint32_t bdf;
    uint16_t vendor;
    uint16_t device;
};

// Calls fn(const PciRow&) for each valid line in a /dev/pci listing; stops early if fn returns false.
template <class Fn>
inline void for_each_pci_row(const char* text, Fn&& fn) {
    if (!text) return;
    const char* p = text;
    while (*p != '\0') {
        const char* ln = p;
        while (*p != '\0' && *p != '\n') ++p;
        const size_t len = static_cast<size_t>(p - ln);
        if (*p == '\n') ++p;
        if (len < 17 || ln[2] != ':' || ln[5] != '.' || ln[12] != ':') continue;
        const uint32_t bus  = pci_parse_hex(ln, 2);
        const uint32_t slot = pci_parse_hex(ln + 3, 2);
        const uint32_t func = pci_parse_hex(ln + 6, 1);
        const uint32_t vend = pci_parse_hex(ln + 8, 4);
        const uint32_t dev  = pci_parse_hex(ln + 13, 4);
        if ((bus | slot | func | vend | dev) == ~0u) continue;
        const PciRow row{ln, len, abi::pci_encode_bdf(static_cast<uint8_t>(bus), static_cast<uint8_t>(slot), static_cast<uint8_t>(func)),
                         static_cast<uint16_t>(vend), static_cast<uint16_t>(dev)};
        if (!fn(row)) break;
    }
}

// Parses /proc/args for a PCI address (BB:SS.F or pci=BB:SS.F) into `bdf`.
inline bool pci_parse_arg(abi::IoRing& ring, uint32_t& bdf) {
    const int32_t afd = p9_open(ring, "/proc/args", abi::kOpenRead);
    if (afd < 0) return false;
    char buf[128]{};
    const int32_t n = p9_read(ring, afd, buf, sizeof(buf) - 1);
    ring_call(ring, make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(afd), 0, 0, 0, 10));
    if (n < 7) return false;
    buf[n] = '\0';
    for (int32_t i = 0; i + 7 <= n; ++i) {
        if (buf[i + 2] != ':' || buf[i + 5] != '.') continue;
        const uint32_t bus  = pci_parse_hex(buf + i, 2);
        const uint32_t slot = pci_parse_hex(buf + i + 3, 2);
        const uint32_t func = pci_parse_hex(buf + i + 6, 1);
        if ((bus | slot | func) == ~0u || slot > 31u || func > 7u) continue;
        bdf = abi::pci_encode_bdf(static_cast<uint8_t>(bus), static_cast<uint8_t>(slot), static_cast<uint8_t>(func));
        return true;
    }
    return false;
}

// Maps a PCI device's BARs into this process (kDevMap op 3). Returns 0 on success.
inline int32_t pci_map(abi::IoRing& ring, uint32_t bdf, abi::PciDevInfo* out, uint64_t tag = 109) {
    abi::Sqe q = make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(out), sizeof(*out), 3, tag);
    q.aux[0] = bdf;
    const int32_t rc = ring_call(ring, q);
    return (rc == 0 && !out->present) ? static_cast<int32_t>(abi::kErrNoEnt) : rc;
}

// Retries pci_map (with optional write-combining BAR mask) while devmgr finishes binding owner_pid.
inline bool pci_map_retry(abi::IoRing& ring, uint32_t bdf, abi::PciDevInfo& out, uint32_t wc_mask = 0, int max_tries = 80) {
    for (int tries = 0; tries < max_tries; ++tries) {
        abi::Sqe q = make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&out), sizeof(out), 3, 11);
        q.aux[0] = bdf;
        q.aux[1] = wc_mask;
        if (ring_call(ring, q) == 0 && out.present) return true;
        ring_call(ring, make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 12));
    }
    return false;
}

inline bool pci_cfg_read32(abi::IoRing& ring, uint32_t bdf, uint16_t off, uint32_t* out) {
    uint32_t v = 0;
    abi::Sqe q = make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&v), sizeof(v), 4, 0);
    q.aux[0] = bdf;
    q.aux[1] = off & 0xFFCu;
    if (ring_call(ring, q) != 0) return false;
    *out = v;
    return true;
}

inline bool pci_cfg_read16(abi::IoRing& ring, uint32_t bdf, uint16_t off, uint16_t* out) {
    uint32_t v = 0;
    if (!pci_cfg_read32(ring, bdf, off, &v)) return false;
    *out = static_cast<uint16_t>(v >> (8u * (off & 2u)));
    return true;
}

inline bool pci_cfg_read8(abi::IoRing& ring, uint32_t bdf, uint16_t off, uint8_t* out) {
    uint32_t v = 0;
    if (!pci_cfg_read32(ring, bdf, off, &v)) return false;
    *out = static_cast<uint8_t>(v >> (8u * (off & 3u)));
    return true;
}

inline bool pci_cfg_write_masked(abi::IoRing& ring, uint32_t bdf, uint16_t off, uint32_t val, uint32_t mask) {
    abi::PciCfgWrite w{val, mask};
    abi::Sqe q = make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&w), sizeof(w), abi::kDevMapPciCfgWrite, 0);
    q.aux[0] = bdf;
    q.aux[1] = off & 0xFFCu;
    return ring_call(ring, q) == 0;
}

// Runtime PCI power management (PMCSR): d_state = 0 (D0) or 3 (D3hot).
inline int32_t pci_set_power_state(abi::IoRing& ring, uint32_t bdf, uint8_t d_state) {
    abi::Sqe q = make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapPciPm, 120);
    q.aux[0] = bdf;
    q.aux[1] = d_state;
    return ring_call(ring, q);
}

// Returns current PCI power state (0..3) or negative error if device lacks PM capability.
inline int32_t pci_get_power_state(abi::IoRing& ring, uint32_t bdf) {
    abi::Sqe q = make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapPciPm, 121);
    q.aux[0] = bdf;
    q.aux[1] = abi::kPciPmQuery;
    return ring_call(ring, q);
}

// Walks the PCI capability list and returns the config offset of `cap_id`, or 0 if not found.
inline uint8_t pci_find_cap(abi::IoRing& ring, uint32_t bdf, uint8_t cap_id) {
    uint32_t v = 0;
    if (!pci_cfg_read32(ring, bdf, abi::kPciRegCapPtr, &v)) return 0;
    uint8_t cp = static_cast<uint8_t>(v & 0xFCu);
    for (uint32_t step = 0; step < 48u && cp >= abi::kPciCfgDevSpecific; ++step) {
        if (!pci_cfg_read32(ring, bdf, cp, &v) || v == 0xFFFFFFFFu) break;
        if ((v & 0xFFu) == cap_id) return cp;
        const uint8_t next = static_cast<uint8_t>((v >> 8) & 0xFCu);
        if (next == 0u || next == cp) break;
        cp = next;
    }
    return 0;
}

// Clears PCIe Enable No Snoop (DEVCTL bit 11) so DMA is cache-coherent; returns read-back DEVCTL or 0xFFFFu.
inline uint16_t pci_clear_no_snoop(abi::IoRing& ring, uint32_t bdf) {
    const uint8_t cp = pci_find_cap(ring, bdf, abi::kPciCapIdExp);
    if (!cp) return 0xFFFFu;
    pci_cfg_write_masked(ring, bdf, static_cast<uint16_t>(cp + 8u), 0u, 1u << 11);
    uint32_t v = 0xFFFFu;
    (void)pci_cfg_read32(ring, bdf, static_cast<uint16_t>(cp + 8u), &v);
    return static_cast<uint16_t>(v & 0xFFFFu);
}

// Enumerates kernel platform devices (kDevMapPlatform) and calls fn(uint32_t idx, const abi::PlatformDevInfo&).
template <class Fn>
inline void for_each_platform_dev(abi::IoRing& ring, Fn&& fn, uint32_t kind = 0, uint32_t max_devs = 32u) {
    for (uint32_t i = 0; i < max_devs; ++i) {
        abi::PlatformDevInfo dev{};
        abi::Sqe q = make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&dev), sizeof(dev), abi::kDevMapPlatform, 100);
        q.aux[0] = i;
        q.aux[1] = kind;
        const int32_t rc = ring_call(ring, q);
        if (rc == abi::kErrNoEnt) break;
        if (rc == 0 && (kind == 0 || dev.kind == kind) && !fn(i, dev)) break;
    }
}

// Finds the first kernel platform device of `kind`; returns true and populates `out` if found.
inline bool find_platform_dev(abi::IoRing& ring, uint32_t kind, abi::PlatformDevInfo& out) {
    bool ok = false;
    for_each_platform_dev(ring, [&](uint32_t, const abi::PlatformDevInfo& info) {
        out = info;
        ok = true;
        return false;
    }, kind);
    return ok;
}

// Declarative Devicetree `compatible` string matching for userspace platform drivers (Linux `of_device_id` style).
inline bool dt_compat_is(const abi::PlatformDevInfo& dev, const char* compat) {
    if (!compat || dev.compat[0] == '\0') return false;
    size_t i = 0;
    while (i < sizeof(dev.compat) && dev.compat[i] != '\0' && compat[i] != '\0') {
        if (dev.compat[i] != compat[i]) return false;
        ++i;
    }
    return (i < sizeof(dev.compat) && dev.compat[i] == '\0' && compat[i] == '\0');
}

template <size_t N>
inline bool dt_compat_matches(const abi::PlatformDevInfo& dev, const char* const (&compats)[N]) {
    for (size_t i = 0; i < N; ++i) {
        if (dt_compat_is(dev, compats[i])) return true;
    }
    return false;
}

template <size_t N, class Fn>
inline void for_each_dt_match(abi::IoRing& ring, const char* const (&compats)[N], Fn&& fn,
                              uint32_t fallback_kind = 0) {
    for_each_platform_dev(ring, [&](uint32_t idx, const abi::PlatformDevInfo& info) {
        const bool matched = info.compat[0] != '\0' ? dt_compat_matches(info, compats)
                                                    : (fallback_kind != 0 && info.kind == fallback_kind);
        if (matched && !fn(idx, info)) return false;
        return true;
    }, fallback_kind);
}

template <size_t N>
inline bool find_dt_match(abi::IoRing& ring, const char* const (&compats)[N], abi::PlatformDevInfo& out,
                          uint32_t fallback_kind = 0) {
    bool ok = false;
    for_each_dt_match(ring, compats, [&](uint32_t, const abi::PlatformDevInfo& info) {
        out = info;
        ok = true;
        return false;
    }, fallback_kind);
    return ok;
}

} // namespace usr
