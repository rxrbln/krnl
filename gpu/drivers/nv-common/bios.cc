// NVIDIA NV30 to Fermi VBIOS: shadowing, BIT/DCB/CCB/connector/GPIO, init, RAM config and output device tables
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Table layouts follow nouveau nvkm/subdev/bios/{base,image,pcir,npde,bit,dcb,i2c,conn,disp,gpio,init,
// ramcfg,M0203,shadow*}.c.

#include "drivers/nv-common/bios.h"

namespace fb::nv {
namespace {

constexpr uint32_t kRomWindow = 0x100000; // PRAMIN / PROM readable span

uint8_t raw8(const Bios& b, uint32_t a) { return a < b.data.size() ? b.data[a] : 0; }
uint16_t raw16(const Bios& b, uint32_t a) { return static_cast<uint16_t>(raw8(b, a) | raw8(b, a + 1) << 8); }
uint32_t raw32(const Bios& b, uint32_t a) { return raw16(b, a) | static_cast<uint32_t>(raw16(b, a + 2)) << 16; }

struct Image {
    uint32_t base = 0, size = 0;
    uint8_t type = 0;
    bool last = false;
};

// nvbios_imagen(): ROM signature, PCI data structure and the NVIDIA PCI data extension.
bool image_at(const Bios& b, uint32_t base, Image& img) {
    const uint16_t sig = raw16(b, base);
    if (sig != 0xaa55 && sig != 0xbb77 && sig != 0x4e56) return false;
    const uint16_t ptr = raw16(b, base + 0x18);
    if (!ptr) return false;
    const uint32_t pcir = base + ptr;
    const uint32_t psig = raw32(b, pcir);
    if (psig != 0x52494350 && psig != 0x53494752 && psig != 0x5344504e) return false;
    img.base = base;
    img.size = raw16(b, pcir + 0x10) * 512u;
    img.type = raw8(b, pcir + 0x14);
    img.last = raw8(b, pcir + 0x15) & 0x80;
    if (img.type != 0x70) {
        const uint32_t npde = (pcir + raw16(b, pcir + 0x0a) + 0x0f) & ~0x0fu;
        if (raw32(b, npde) == 0x4544504e) {
            img.size = raw16(b, npde + 0x08) * 512u;
            img.last = raw8(b, npde + 0x0a) & 0x80;
        }
    } else {
        img.last = true;
    }
    return img.size != 0;
}

uint32_t find_str(const Bios& b, const uint8_t* s, uint32_t n) {
    for (uint32_t i = 0; i + n <= b.data.size(); ++i) {
        uint32_t j = 0;
        while (j < n && b.data[i + j] == s[j]) ++j;
        if (j == n) return i;
    }
    return 0;
}

// Copies the image chain word by word; `rd(off)` returns the 32-bit little-endian ROM word at `off`.
template <class Rd> bool shadow_from(Bios& b, Rd&& rd, uint64_t available = kRomWindow) {
    b.data.clear();
    auto fetch = [&](uint32_t upto) {
        upto = (upto + 3) & ~3u;
        if (upto > kRomWindow || upto > available) return false;
        while (b.data.size() < upto) {
            const uint32_t v = rd(static_cast<uint32_t>(b.data.size()));
            const uint8_t w[4] = {static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v >> 16),
                                  static_cast<uint8_t>(v >> 24)};
            if (!b.data.append(w, 4)) return false;
        }
        return true;
    };
    uint32_t off = 0;
    for (uint32_t n = 0; n < 16; ++n) {
        if (!fetch(off + 0x1000)) return false;
        const uint16_t pcir = raw16(b, off + 0x18);
        if (pcir && off + pcir + 0x40 > b.data.size() && !fetch(off + pcir + 0x40)) (void)fetch(off + pcir + 0x16);
        Image img;
        if (!image_at(b, off, img) || !fetch(img.base + img.size)) return n != 0;
        if (img.last) {
            b.data.resize(img.base + img.size);
            return true;
        }
        off = img.base + img.size;
    }
    return true;
}

} // namespace

uint8_t Bios::rd8(uint32_t a) const {
    if (a >= image0_size && imaged_addr) a = a - image0_size + imaged_addr;
    return a < data.size() ? data[a] : 0;
}

bool bios_parse(Bios& b) {
    b.image0_size = b.imaged_addr = b.bit = 0;
    Image img;
    if (!image_at(b, 0, img)) return false;
    b.image0_size = img.size;
    while (!img.last && image_at(b, img.base + img.size, img)) {
        if (img.type == 0xe0) {
            b.imaged_addr = img.base;
            break;
        }
    }
    static constexpr uint8_t kBit[5] = {0xff, 0xb8, 'B', 'I', 'T'};
    b.bit = find_str(b, kBit, 5);
    BitEntry i;
    if (!b.bit || !bit_entry(b, 'i', i) || i.length < 4) return false;
    b.major = b.rd8(i.offset + 3);
    b.chip = b.rd8(i.offset + 2);
    return true;
}

bool bit_entry(const Bios& b, uint8_t id, BitEntry& e) {
    if (!b.bit) return false;
    const uint8_t n = b.rd8(b.bit + 10), sz = b.rd8(b.bit + 9);
    for (uint32_t i = 0, ent = b.bit + 12; i < n; ++i, ent += sz) {
        if (b.rd8(ent) != id) continue;
        e.id = id;
        e.version = b.rd8(ent + 1);
        e.length = b.rd16(ent + 2);
        e.offset = b.rd16(ent + 4);
        return true;
    }
    return false;
}

bool bios_shadow(Gpu& g, Bios& b) {
    const Mmio& m = g.mmio;
    bool ok = false;
    const bool pre = g.ops->pre_nv50;
    // PRAMIN: the VBIOS copy the display engine points at (nouveau shadowramin.c); GF100 checks 0x022500.
    const uint32_t ptr = pre ? 0 : m.rd(0x619f04);
    if (!(g.ops->rom_disp_check && (m.rd(0x022500) & 1)) && (ptr & 8) && (ptr & 3) == 1) {
        uint64_t addr = static_cast<uint64_t>(ptr & 0xffffff00u) << 8;
        if (!addr) addr = (static_cast<uint64_t>(m.rd(0x001700)) << 16) + 0xf0000;
        // A 64 KiB ROM can occupy the last 64 KiB of VRAM. Bound each fetch,
        // not the whole 1 MiB aperture, by the bytes remaining at the pointer.
        if (addr < g.vram_size) {
            ok = shadow_from(b, [&](uint32_t off) { return g.pramin.rd32(addr + off); }, g.vram_size - addr)
                 && bios_parse(b);
        }
    }
    // PROM through BAR0 with the PCI ROM shadow disabled (nouveau shadowrom.c, pci/nv04.c, nv40.c); IFR images are
    // not handled; NV4x IGPs have none.
    const bool igp = pre && g.chipset >= 0x4c;
    if (!ok && !igp) {
        const uint32_t pci = pre && g.chipset < 0x40 ? 0x001850 : 0x088050;
        const uint32_t cfg = m.mask(pci, 1, 0);
        if (m.rd(0x300000) != 0x4947564e)
            ok = shadow_from(b, [&](uint32_t off) { return m.rd(0x300000 + off); }) && bios_parse(b);
        m.wr(pci, cfg);
    }
    if (!ok) b.data.reset();
    return ok;
}

// ---- DCB 2.x to 4.x ----

namespace {

uint32_t dcb_table(const Bios& b, uint8_t& ver, uint8_t& hdr, uint8_t& cnt, uint8_t& len) {
    const uint16_t dcb = b.rd16(0x36);
    if (!dcb) return 0;
    ver = b.rd8(dcb);
    if (ver >= 0x30 && ver < 0x42 && b.rd32(dcb + 6) == 0x4edcbdcb) {
        hdr = b.rd8(dcb + 1), cnt = b.rd8(dcb + 2), len = b.rd8(dcb + 3);
        return dcb;
    }
    if (ver >= 0x20 && ver < 0x30 && b.rd32(dcb + 4) == 0x4edcbdcb) {
        const uint16_t i2c = b.rd16(dcb + 2);
        if (i2c <= dcb) return 0;
        hdr = 8, cnt = static_cast<uint8_t>((i2c - dcb) / 8 < 0xff ? (i2c - dcb) / 8 : 0xff), len = 8;
        return dcb;
    }
    return 0;
}

// dcb_i2c_table(): DCB 2.x tables have no header, 16 entries of 4 bytes and the DCB version
uint32_t ccb_table(const Bios& b, uint8_t& ver, uint8_t& hdr, uint8_t& cnt, uint8_t& len) {
    const uint32_t dcb = dcb_table(b, ver, hdr, cnt, len);
    if (!dcb) return 0;
    if (ver < 0x30) {
        const uint16_t i2c = b.rd16(dcb + 2);
        hdr = 0, cnt = 16, len = 4;
        return i2c;
    }
    const uint16_t i2c = b.rd16(dcb + 4);
    if (!i2c) return 0;
    ver = b.rd8(i2c), hdr = b.rd8(i2c + 1), cnt = b.rd8(i2c + 2), len = b.rd8(i2c + 3);
    return ver >= 0x30 && ver < 0x42 ? i2c : 0;
}

} // namespace

bool dcb_parse(const Bios& b, gpu::Vec<DcbOutput>& out) {
    out.clear();
    uint8_t ver = 0, hdr = 0, cnt = 0, len = 0;
    const uint32_t dcb = dcb_table(b, ver, hdr, cnt, len);
    if (!dcb || len < 8) return false;
    const bool v4 = ver >= 0x40;
    for (uint32_t i = 0; i < cnt; ++i) {
        const uint32_t ent = dcb + hdr + i * len;
        const uint32_t conn = b.rd32(ent), conf = b.rd32(ent + 4);
        if (!v4 && (conn == 0 || conn == ~0u)) break; // olddcb_outp_foreach
        DcbOutput o;
        o.index = static_cast<uint8_t>(i);
        o.or_mask = (conn >> 24) & 0xf;
        o.location = (conn >> 20) & 0x3;
        o.bus = (conn >> 16) & 0xf;
        o.connector = (conn >> 12) & 0xf;
        o.heads = (conn >> 8) & 0xf;
        o.i2c_index = (conn >> 4) & 0xf;
        o.type = conn & 0xf;
        if (o.type == kDcbEol) break;
        switch (v4 ? o.type : kDcbUnused) {
        case kDcbAnalog: o.crt_maxfreq = (conf & 0xff) * 10000u; break;
        case kDcbTmds:
        case kDcbLvds:
        case kDcbDp:
            o.link = (conf >> 4) & 0x3;
            o.extdev = o.location ? (conf >> 8) & 0xff : 0;
            if (o.type == kDcbDp) {
                // DCB 4.x spec: MxLR 23:21, MxLM 27:24 (1: one lane, 2/3: two, 4/0xf: four)
                static constexpr uint8_t kBw[4] = {0x06, 0x0a, 0x14, 0x1e};
                const uint8_t lm = (conf >> 24) & 0xf;
                o.dp_bw = kBw[(conf >> 21) & 0x3];
                o.dp_lanes = lm == 1 ? 1 : lm == 2 || lm == 3 ? 2 : lm == 4 || lm == 0xf ? 4 : 0;
            }
            break;
        default: break;
        }
        if (!v4) {
            // parse_dcb20_entry(): dual link outputs have the next OR bit set as well
            if (o.type == kDcbAnalog) o.crt_maxfreq = ver < 0x30 ? (conf & 0xffff) * 10u : (conf & 0xff) * 10000u;
            if (o.type == kDcbLvds && ver >= 0x22) o.link = (conf >> 4) & 0x3;
            o.duallink = o.or_mask && (o.or_mask & -o.or_mask) * 3u == o.or_mask;
        } else {
            o.duallink = o.link == 3;
        }
        o.hasht = static_cast<uint16_t>(o.extdev << 8 | o.location << 4 | o.type);
        o.hashm = static_cast<uint16_t>(o.heads << 8 | o.link << 6 | o.or_mask);
        if (!out.push(o)) return false;
    }
    return true;
}

bool ccb_entry(const Bios& b, uint8_t idx, CcbEntry& e) {
    uint8_t ver = 0, hdr = 0, cnt = 0, len = 0;
    const uint32_t i2c = ccb_table(b, ver, hdr, cnt, len);
    e = CcbEntry{};
    if (!i2c || idx >= cnt) return false;
    const uint32_t ent = i2c + hdr + idx * len;
    if (ver >= 0x41) {
        const uint32_t v = b.rd32(ent);
        const uint8_t port = v & 0x1f, aux = (v >> 5) & 0x1f;
        if (port == 0x1f && aux == 0x1f) return true;
        e.type = kCcbPmgr;
        e.drive = port == 0x1f ? kCcbUnused : port;
        e.auxch = aux == 0x1f ? kCcbUnused : aux;
        e.share = e.auxch;
        return true;
    }
    e.type = b.rd8(ent + 3);
    if (ver < 0x30 && (e.type &= 7) == 7) e.type = kCcbUnused;
    switch (e.type) {
    case kCcbNv04Bit:
        e.drive = b.rd8(ent), e.sense = b.rd8(ent + 1);
        break;
    case kCcbNv4eBit:
        e.drive = b.rd8(ent + 1);
        break;
    case kCcbNvioBit:
        e.drive = b.rd8(ent) & 0x0f;
        if (b.rd8(ent + 1) & 1) e.share = b.rd8(ent + 1) >> 1;
        break;
    case kCcbNvioAux:
        e.auxch = b.rd8(ent) & 0x0f;
        if (b.rd8(ent + 1) & 1) e.share = e.auxch;
        break;
    default:
        e.type = kCcbUnused;
        break;
    }
    return true;
}

uint8_t ccb_default(const Bios& b, bool secondary) {
    uint8_t ver = 0, hdr = 0, cnt = 0, len = 0;
    const uint32_t i2c = ccb_table(b, ver, hdr, cnt, len);
    if (!i2c || ver < 0x30) return 2;
    const uint8_t v = b.rd8(i2c + 4);
    return secondary ? v >> 4 : v & 0x0f;
}

uint8_t conn_type(const Bios& b, uint8_t idx) {
    uint8_t ver = 0, hdr = 0, cnt = 0, len = 0;
    const uint32_t dcb = dcb_table(b, ver, hdr, cnt, len);
    if (!dcb || hdr < 0x16) return 0xff;
    const uint16_t t = b.rd16(dcb + 0x14);
    if (!t) return 0xff;
    const uint8_t cver = b.rd8(t), chdr = b.rd8(t + 1), ccnt = b.rd8(t + 2), clen = b.rd8(t + 3);
    if ((cver != 0x30 && cver != 0x40) || idx >= ccnt) return 0xff;
    return b.rd8(t + chdr + idx * clen);
}

// ---- Output device tables (BIT 'U' version 1, display table 0x20-0x22) ----

bool ied_outp_match(const Bios& b, uint16_t type, uint16_t mask, OutpEntry& e) {
    BitEntry u;
    if (!bit_entry(b, 'U', u) || u.version != 1) return false;
    const uint16_t t = b.rd16(u.offset);
    if (!t) return false;
    const uint8_t ver = b.rd8(t);
    if (ver < 0x20 || ver > 0x22) return false;
    const uint8_t hdr = b.rd8(t + 1), len = b.rd8(t + 2), cnt = b.rd8(t + 3), sub = b.rd8(t + 4);
    if (len < 2 || sub < 0x0a) return false;
    for (uint32_t i = 0; i < cnt; ++i) {
        const uint16_t data = b.rd16(t + hdr + i * len);
        if (!data) continue;
        e = OutpEntry{};
        e.data = data;
        e.ver = ver, e.hdr = sub, e.cnt = b.rd8(data + 5), e.len = 6;
        e.type = b.rd16(data);
        e.mask = b.rd32(data + 2);
        if (ver <= 0x20) e.mask |= 0x00c0; // any link
        e.script[0] = b.rd16(data + 6);
        e.script[1] = b.rd16(data + 8);
        e.script[2] = sub >= 0x0c ? b.rd16(data + 0x0a) : 0;
        if (e.type == type && (e.mask & mask) == mask) return true;
    }
    return false;
}

namespace {

uint32_t dp_table(const Bios& b, uint8_t& ver, uint8_t& hdr, uint8_t& cnt, uint8_t& len) {
    BitEntry d;
    if (!bit_entry(b, 'd', d) || d.version != 1 || d.length < 2) return 0;
    const uint16_t t = b.rd16(d.offset);
    if (!t) return 0;
    ver = b.rd8(t);
    if (ver != 0x30 && (ver < 0x40 || ver > 0x42)) return 0;
    hdr = b.rd8(t + 1), len = b.rd8(t + 2), cnt = b.rd8(t + 3);
    return t;
}

} // namespace

bool dp_outp_match(const Bios& b, uint16_t type, uint16_t mask, DpOutp& out) {
    uint8_t ver = 0, hdr = 0, cnt = 0, len = 0;
    const uint32_t t = dp_table(b, ver, hdr, cnt, len);
    if (!t) return false;
    for (uint32_t i = 0; i < cnt; ++i) {
        const uint16_t data = b.rd16(t + hdr + i * len);
        if (!data) continue;
        DpOutp o;
        o.table = t, o.data = data, o.ver = ver;
        o.type = b.rd16(data), o.mask = b.rd16(data + 2);
        if (ver == 0x30) {
            // nouveau gates the optional fields by the configuration entry length of the table header
            const uint8_t clen = b.rd8(t + 5);
            o.flags = b.rd8(data + 5);
            o.script[0] = b.rd16(data + 6), o.script[1] = b.rd16(data + 8);
            if (clen >= 0x0c) o.lnkcmp = b.rd16(data + 0x0a);
            if (clen >= 0x0f) o.script[2] = b.rd16(data + 0x0c), o.script[3] = b.rd16(data + 0x0e);
            if (clen >= 0x11) o.script[4] = b.rd16(data + 0x10);
        } else {
            o.flags = b.rd8(data + 4);
            o.script[0] = b.rd16(data + 5), o.script[1] = b.rd16(data + 7);
            o.lnkcmp = b.rd16(data + 9);
            o.script[2] = b.rd16(data + 0x0b), o.script[3] = b.rd16(data + 0x0d), o.script[4] = b.rd16(data + 0x0f);
        }
        if (o.type == type && (o.mask & mask) == mask) {
            out = o;
            return true;
        }
    }
    return false;
}

bool dp_cfg_match(const Bios& b, const DpOutp& o, uint8_t pc, uint8_t vs, uint8_t pe, DpCfg& out) {
    static constexpr uint8_t kVsOff[4] = {0, 4, 7, 9};
    if (pc > 3 || vs > 3 || pe > 3 || vs + pe > 3) return false;
    uint32_t idx = pc * 10u + kVsOff[vs] + pe;
    uint32_t at = 0, cnt = 0, len = 0;
    const uint8_t ohdr = b.rd8(o.table + 4);
    if (o.ver == 0x30) {
        cnt = b.rd8(o.data + 4), len = b.rd8(o.table + 5);
        at = o.data + ohdr;
    } else {
        if (o.ver <= 0x41 && ohdr >= 0x12) idx += b.rd8(o.data + 0x11) * 40u;
        else if (o.ver == 0x42) idx += b.rd8(o.data + 0x11) * 10u;
        const uint8_t thdr = b.rd8(o.table + 1), tlen = b.rd8(o.table + 2), tcnt = b.rd8(o.table + 3);
        cnt = uint32_t{b.rd8(o.table + 7)} * b.rd8(o.table + 5), len = b.rd8(o.table + 6);
        at = o.table + thdr + uint32_t{tlen} * tcnt;
    }
    if (idx >= cnt || !len) return false;
    const uint32_t e = at + idx * len;
    out = DpCfg{};
    if (o.ver == 0x42) {
        out.dc = b.rd8(e), out.pe = b.rd8(e + 1), out.tx_pu = b.rd8(e + 2);
    } else {
        out.pc = b.rd8(e), out.dc = b.rd8(e + 1), out.pe = b.rd8(e + 2), out.tx_pu = b.rd8(e + 3);
    }
    return true;
}

uint16_t dp_lnkcmp(const Bios& b, const DpOutp& o, uint8_t bw) {
    uint32_t at = o.lnkcmp;
    if (!at) return 0;
    // entries of rate (u8, descending) and script (u16): the first one at or below `bw`
    for (uint32_t i = 0; i < 16; ++i, at += 3)
        if (bw >= b.rd8(at)) return b.rd16(at + 1);
    return 0;
}

bool ied_ocfg_match(const Bios& b, const OutpEntry& o, uint8_t proto, uint8_t flags, OcfgEntry& e) {
    for (uint32_t i = 0; i < o.cnt; ++i) {
        const uint32_t data = o.data + o.hdr + i * o.len;
        e.proto = b.rd8(data);
        e.flags = b.rd8(data + 1); // nouveau reads 16 bits into a u8; byte 2 belongs to clkcmp[0]
        e.clkcmp[0] = b.rd16(data + 2);
        e.clkcmp[1] = b.rd16(data + 4);
        if ((e.proto == proto || e.proto == 0xff) && e.flags == flags) return true;
    }
    return false;
}

uint16_t ied_oclk_match(const Bios& b, uint16_t cmp, uint32_t khz) {
    // nvbios_oclk_match() walks until a matching threshold; bounded by the 16-bit table address space.
    for (uint32_t n = 0; cmp && n < 0x4000; ++n, cmp = static_cast<uint16_t>(cmp + 4))
        if (khz / 10 >= b.rd16(cmp)) return b.rd16(cmp + 2);
    return 0;
}

// ---- GPIO (DCB 4.x GPIO table, versions 0x30-0x41) ----

uint32_t gpio_entry(const Bios& b, uint32_t n, uint8_t& ver) {
    uint8_t dver = 0, hdr = 0, cnt = 0, len = 0;
    const uint32_t dcb = dcb_table(b, dver, hdr, cnt, len);
    if (!dcb || hdr < 0x0c) return 0;
    const uint16_t t = b.rd16(dcb + 0x0a);
    if (!t) return 0;
    ver = b.rd8(t);
    if (ver < 0x30 || ver > 0x41) return 0;
    hdr = b.rd8(t + 1), cnt = b.rd8(t + 2), len = b.rd8(t + 3);
    return n < cnt ? t + hdr + n * len : 0;
}

bool gpio_parse(const Bios& b, uint32_t n, GpioFunc& f) {
    uint8_t ver = 0;
    const uint32_t e = gpio_entry(b, n, ver);
    if (!e) return false;
    if (ver < 0x40) {
        const uint16_t v = b.rd16(e);
        f = GpioFunc{static_cast<uint8_t>(v & 0x1f), static_cast<uint8_t>((v & 0x07e0) >> 5),
                     {static_cast<uint8_t>((v & 0x1800) >> 11), static_cast<uint8_t>((v & 0x6000) >> 13)}};
    } else if (ver < 0x41) {
        const uint32_t v = b.rd32(e);
        f = GpioFunc{static_cast<uint8_t>(v & 0x1f), static_cast<uint8_t>((v & 0xff00) >> 8),
                     {static_cast<uint8_t>((v >> 27) & 3), static_cast<uint8_t>((v >> 29) & 3)}};
    } else {
        const uint32_t v = b.rd32(e);
        const uint8_t v1 = b.rd8(e + 4);
        f = GpioFunc{static_cast<uint8_t>(v & 0x3f), static_cast<uint8_t>((v & 0xff00) >> 8),
                     {static_cast<uint8_t>((v1 >> 4) & 3), static_cast<uint8_t>((v1 >> 6) & 3)}};
    }
    return true;
}

// ---- BIT 'I' init tables ----

uint16_t init_table(const Bios& b, uint32_t off) {
    BitEntry e;
    if (!bit_entry(b, 'I', e) || e.length < off + 2) return 0;
    return b.rd16(e.offset + off);
}

uint16_t init_script(const Bios& b, uint32_t n) {
    const uint16_t t = init_table(b, 0x00);
    return t ? b.rd16(t + n * 2) : 0;
}

// ---- RAM configuration ----

uint8_t ramcfg_count(const Bios& b) {
    BitEntry m;
    if (!bit_entry(b, 'M', m)) return 0;
    if (m.version == 1 && m.length >= 5) return b.rd8(m.offset + 2);
    if (m.version == 2 && m.length >= 3) return b.rd8(m.offset + 0);
    return 0;
}

uint8_t ramcfg_index(const Bios& b, const Mmio& mm) {
    uint8_t strap = static_cast<uint8_t>((mm.rd(0x101000) & 0x3c) >> 2);
    BitEntry m;
    if (!bit_entry(b, 'M', m)) return strap;
    uint16_t xlat = 0;
    if (m.version == 1 && m.length >= 5) xlat = b.rd16(m.offset + 3);
    if (m.version == 2 && m.length >= 3) {
        // M0203 RAMCFG-type table maps the strap to a group (nvbios_M0203Em).
        const uint16_t t = m.length >= 7 ? b.rd16(m.offset + 3) : 0;
        if (t && b.rd8(t) == 0x10 && b.rd8(t + 4) == 0x00) {
            const uint8_t hdr = b.rd8(t + 1), len = b.rd8(t + 2), cnt = b.rd8(t + 3);
            for (uint32_t i = 0; i < cnt; ++i) {
                const uint32_t e = t + hdr + i * len;
                if (((b.rd8(e) & 0xf0) >> 4) == strap) return b.rd8(e + 1) & 0x0f;
            }
        }
        xlat = b.rd16(m.offset + 1);
    }
    return xlat ? b.rd8(xlat + strap) : strap;
}

} // namespace fb::nv
