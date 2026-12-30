// SMBus host-controller discovery from /dev/pci with devmgr ownership handshake
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "busses/busses.h"

#include "common/pci_client.h"
#include "common/read_all.h"
#include "common/ring_client.h"

namespace i2c {

Line& Line::s(const char* t) {
    while (t && *t && n + 1 < sizeof(b)) b[n++] = *t++;
    b[n] = '\0';
    return *this;
}

Line& Line::u(uint64_t v) {
    char tmp[24];
    int k = 0;
    do {
        tmp[k++] = static_cast<char>('0' + v % 10u);
        v /= 10u;
    } while (v && k < 23);
    while (k > 0 && n + 1 < sizeof(b)) b[n++] = tmp[--k];
    b[n] = '\0';
    return *this;
}

Line& Line::hex(uint64_t v, int digits) {
    static constexpr char kHex[] = "0123456789abcdef";
    for (int d = digits - 1; d >= 0 && n + 1 < sizeof(b); --d) b[n++] = kHex[(v >> (4 * d)) & 0xFu];
    b[n] = '\0';
    return *this;
}

Line& Line::bdf(const abi::PciDevInfo& p) {
    return hex(p.bus, 2).s(":").hex(p.slot, 2).s(".").hex(p.func, 1);
}

bool pci_cfg_read32(abi::IoRing& ring, uint32_t bdf, uint16_t off, uint32_t* out) {
    return usr::pci_cfg_read32(ring, bdf, off, out);
}

bool pci_cfg_write8(abi::IoRing& ring, uint32_t bdf, uint16_t off, uint8_t v) {
    const uint32_t shift = 8u * (off & 3u);
    return usr::pci_cfg_write_masked(ring, bdf, off, static_cast<uint32_t>(v) << shift, 0xFFu << shift);
}

bool pci_cfg_read8(abi::IoRing& ring, uint32_t bdf, uint16_t off, uint8_t* out) {
    return usr::pci_cfg_read8(ring, bdf, off, out);
}

bool pci_cfg_read16(abi::IoRing& ring, uint32_t bdf, uint16_t off, uint16_t* out) {
    return usr::pci_cfg_read16(ring, bdf, off, out);
}

namespace {

bool known(const Vec<SmbusHost*>& hosts, uint32_t bdf) {
    for (const SmbusHost* h : hosts) if (h->ad.pci_bdf == bdf) return true;
    return false;
}

bool is_pci_dw_i2c_row(const usr::PciRow& row) {
    if (intel_lpss_i2c(row.vendor, row.device)) return true;
    if (row.vendor != kPciVendorIntel && row.vendor != 0x1022u) return false;
    constexpr char kClsTag[] = "cls=0c:80";
    for (size_t k = 17; k + sizeof(kClsTag) - 1u <= row.len; ++k) {
        if (__builtin_memcmp(row.line + k, kClsTag, sizeof(kClsTag) - 1u) == 0) return true;
    }
    return false;
}

} // namespace

size_t probe_pci_hosts(abi::IoRing& ring, Vec<SmbusHost*>& out) {
    Vec<char> list;
    if (!usr::read_all(ring, "/dev/pci", list)) return 0;
    size_t added = 0;
    usr::for_each_pci_row(list.data(), [&](const usr::PciRow& row) {
        const bool is_dw = is_pci_dw_i2c_row(row);
        if (!smbus_supported(row.vendor, row.device) && !is_dw) return true;
        PciFn fn;
        fn.ring = &ring;
        fn.bdf = row.bdf;
        if (known(out, fn.bdf)) return true;
        if (const int32_t r = usr::pci_map(ring, fn.bdf, &fn.info, 0); r < 0) {
            if (r != abi::kErrPerm) Line().s("[i2c] ").hex(row.bdf >> 8, 2).s(":").hex((row.bdf >> 3) & 0x1Fu, 2).s(".").hex(row.bdf & 7u, 1).s(" cannot be used").log();
            return true;
        }
        added += is_dw ? probe_dw_i2c_pci(fn, out)
               : i801_lookup(fn.info.vendor, fn.info.device) ? i801_probe(fn, out)
               : ali15x3_lookup(fn.info.vendor, fn.info.device) ? ali15x3_probe(fn, out)
               : piix4_probe(fn, out);
        return true;
    });
    return added;
}

size_t probe_platform_hosts(abi::IoRing& ring, Vec<SmbusHost*>& out) {
    size_t added = 0;
    usr::for_each_platform_dev(ring, [&](uint32_t index, const abi::PlatformDevInfo& dev) {
        if (dev.kind == abi::kPlatformBcmI2c) added += probe_bcm_bsc(ring, dev, out);
        else if (dev.kind == abi::kPlatformSunxiTwi) added += probe_sunxi_twi(ring, dev, out);
        else if (dev.kind == abi::kPlatformAppleI2c) added += probe_apple_i2c(ring, dev, out);
        else if (dev.kind == abi::kPlatformBfinTwi) added += probe_bfin_twi(ring, index, dev, out);
#if KRNL_VF2_I2C
        else if (dev.kind == abi::kPlatformJh7110I2c) added += probe_dw_i2c(ring, dev, out);
#endif
        return true;
    });
    return added;
}

} // namespace i2c
