// PIIX4-compatible SMBus hosts: Intel PIIX4/440MX, ServerWorks, ATI SB, AMD/Hygon FCH (after Linux i2c-piix4)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "acpi/client/client.h"
#include "busses/busses.h"
#include "common/ring_client.h"
#include "hw/amd_fch_pm.h"

namespace i2c {
namespace {

constexpr uint16_t kCfgSmbBa = 0x90, kCfgHstCfg = 0xD2, kCfgRev = 0xD6, kCfgSb700Aux = 0x58;
constexpr uint16_t kImcIdx = hw::fch::kImcIndex, kImcData = hw::fch::kImcData;   // KERNCZ IMC mailbox
constexpr uint8_t kSlvCntSemReq = 0x10, kSlvCntSemRel = 0x20;
constexpr uint8_t kI2cCfgOff = 0x10;

using hw::fch::ImcUse;

// Per-controller multiplexing state shared by the main-bus port adapters.
struct Sb800 {
    abi::IoRing*     ring = nullptr;
    uint32_t         bdf = 0;
    hw::fch::SmbusPm pm;
    ImcUse           imc = ImcUse::kNone;
};

struct Sb800Port {
    Sb800*  ctl = nullptr;
    uint8_t port = 0;  // already shifted into sel_mask
    uint8_t prev = 0;
    uint8_t slvcnt = 0;
    bool    imc_slept = false;
};

// PM registers through the kernel, which keeps 0xCD6/0xCD7 (kDevMapSmbusPm); mask 0 reads. Returns the previous value.
int32_t pm_update(abi::IoRing& ring, uint32_t bdf, uint32_t reg, uint8_t value, uint8_t mask) {
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapSmbusPm, 0);
    q.aux[0] = bdf;
    q.aux[1] = reg;
    q.aux[2] = value | static_cast<uint32_t>(mask) << 8;
    return usr::ring_call(ring, q);
}

void imc_write(uint8_t idx, uint8_t v) {
    port_out8(kImcIdx, idx);
    port_out8(kImcData, v);
}

// IMC mailbox command 0x96: request (0xB4) or release (0xB5) SMBus ownership, Linux piix4_imc_sleep.
bool imc_mailbox(uint8_t flag) {
    imc_write(0x82, 0x00);
    imc_write(0x83, flag);
    imc_write(0x80, 0x96);
    for (uint32_t ms = 0; ms < 500; ++ms) {
        port_out8(kImcIdx, 0x82);
        if (port_in8(kImcData) == 0xFA) return true;
        udelay(1000);
    }
    return false;
}

int32_t sb800_acquire(SmbusHost& h, SmbusOp op, bool) {
    auto& p = *static_cast<Sb800Port*>(h.chip);
    // Host semaphore in SMBSLVCNT arbitrates with the IMC/ASF firmware (port 0 users).
    uint8_t s = h.rd(kSmbSlvCnt);
    bool owned = false;
    for (uint32_t ms = 0; ms < 100 && !owned; ++ms) {
        h.wr(kSmbSlvCnt, static_cast<uint8_t>(s | kSlvCntSemReq));
        s = h.rd(kSmbSlvCnt);
        owned = (s & kSlvCntSemReq) != 0;
        if (!owned) udelay(1000);
    }
    if (!owned) return abi::kI2cErrBusy;
    p.slvcnt = s;
    p.imc_slept = false;
    if (op == SmbusOp::kBlockData && p.ctl->imc == ImcUse::kNotify) {
        p.imc_slept = imc_mailbox(0xB4);
        if (!p.imc_slept) {
            Line().s("[i2c] ").s(h.ad.name).s(": IMC mailbox timeout, continuing without IMC notification").log();
            p.ctl->imc = ImcUse::kNone;
        }
    }
    const Sb800& c = *p.ctl;
    const int32_t cur = pm_update(*c.ring, c.bdf, c.pm.sel_reg, p.port, c.pm.sel_mask);
    if (cur < 0) {
        h.wr(kSmbSlvCnt, static_cast<uint8_t>(p.slvcnt | kSlvCntSemRel));
        if (p.imc_slept) (void)imc_mailbox(0xB5);
        return abi::kI2cErrBusy;
    }
    p.prev = static_cast<uint8_t>(cur) & c.pm.sel_mask;
    return 0;
}

void sb800_release(SmbusHost& h, SmbusOp, bool) {
    auto& p = *static_cast<Sb800Port*>(h.chip);
    // Restore the previous port selection; some systems rely on it (Linux piix4_access_sb800).
    (void)pm_update(*p.ctl->ring, p.ctl->bdf, p.ctl->pm.sel_reg, p.prev, p.ctl->pm.sel_mask);
    h.wr(kSmbSlvCnt, static_cast<uint8_t>(p.slvcnt | kSlvCntSemRel));
    if (p.imc_slept) (void)imc_mailbox(0xB5);
}

const SmbusHostHooks kSb800Hooks = {sb800_acquire, sb800_release, nullptr};

SmbusHost* new_host(PciFn& fn, uint16_t base, const char* suffix) {
    auto* h = static_cast<SmbusHost*>(usr::malloc(sizeof(SmbusHost)));
    if (!h) return nullptr;
    *h = SmbusHost{};
    h->io = base;
    h->feat = kHostBlockFifo;
    h->ad.timeout_us = 190000;  // MAX_TIMEOUT polls of 250-500 us
    h->ad.retries = 3;
    h->ad.pci_bdf = fn.bdf;
    smbus_host_init(*h, "piix4");
    set_name(h->ad, "SMBus PIIX4 adapter", suffix, base);
    return h;
}

bool add(Vec<SmbusHost*>& out, SmbusHost* h) {
    if (h && out.push(h)) return true;
    usr::free(h);
    return false;
}

size_t setup_piix4(PciFn& fn, Vec<SmbusHost*>& out) {
    const abi::PciDevInfo& p = fn.info;
    uint16_t base = 0;
    uint8_t hstcfg = 0, rev = 0;
    if (!pci_cfg_read16(*fn.ring, fn.bdf, kCfgSmbBa, &base) || !pci_cfg_read8(*fn.ring, fn.bdf, kCfgHstCfg, &hstcfg)) {
        Line().s("[i2c] piix4 ").bdf(p).s(": config space not readable").log();
        return 0;
    }
    base &= 0xFFF0u;
    if (!base) {
        Line().s("[i2c] piix4 ").bdf(p).s(": SMBus base address uninitialized").log();
        return 0;
    }
    if (!(hstcfg & 1u)) {
        Line().s("[i2c] piix4 ").bdf(p).s(": SMBus host controller not enabled").log();
        return 0;
    }
    (void)pci_cfg_read8(*fn.ring, fn.bdf, kCfgRev, &rev);
    SmbusHost* h = new_host(fn, base, "");
    if (!h) return 0;
    if (p.vendor == piix4::kVendorIdServerworks && p.device == piix4::kDeviceIdServerworksCsb5) h->settle_us = 2000;
    if (!add(out, h)) return 0;
    Line l;
    l.s("[i2c] ").bdf(p).s(" ").s(h->ad.name).s(" revision ").u(rev);
    const uint8_t irq = hstcfg & 0x0Eu;
    l.s(irq == 8 || irq == 2 ? ", IRQ" : irq == 0 ? ", SMI#" : ", unknown interrupt routing");
    l.log();
    return 1;
}

// SB800 and later: base and enable live in PM registers (Linux piix4_setup_sb800_smba).
bool sb800_base(PciFn& fn, const hw::fch::SmbusPm& pm, bool aux, uint16_t* base) {
    const abi::PciDevInfo& p = fn.info;
    const uint8_t smb_en = hw::fch::smbus_pm_base_reg(pm, aux);
    const int32_t rlo = pm_update(*fn.ring, fn.bdf, smb_en, 0, 0), rhi = pm_update(*fn.ring, fn.bdf, static_cast<uint8_t>(smb_en + 1), 0, 0);
    if (rlo < 0 || rhi < 0) {
        Line().s("[i2c] piix4 ").bdf(p).s(": PM registers refused, error ").u(static_cast<uint32_t>(-(rlo < 0 ? rlo : rhi))).log();
        return false;
    }
    const uint8_t lo = static_cast<uint8_t>(rlo), hi = static_cast<uint8_t>(rhi);
    if (lo == 0xFF && hi == 0xFF) {
        // KERNCZ rev >= 0x51 may disable CD6h/CD7h decode; its ACPIMMIO PM block (0xFED80300)
        // has no user-space mapping path yet.
        Line().s("[i2c] piix4 ").bdf(p).s(": PM index/data ports not decoded (ACPIMMIO-only FCH unsupported)").log();
        return false;
    }
    bool enabled;
    if (pm.new_layout) {
        enabled = (lo & 0x10u) != 0;
        *base = static_cast<uint16_t>((hi << 8) | (aux ? 0x20u : 0u));
    } else {
        enabled = (lo & 0x01u) != 0;
        *base = static_cast<uint16_t>(((hi << 8) | lo) & 0xFFE0u);
    }
    if (!enabled || !*base) {
        Line().s("[i2c] piix4 ").bdf(p).s(aux ? ": auxiliary" : ":").s(" SMBus host controller not enabled").log();
        return false;
    }
    return true;
}

size_t setup_sb800(PciFn& fn, Vec<SmbusHost*>& out) {
    const abi::PciDevInfo& p = fn.info;
    if (!port_io_available()) return 0;
    const bool amd = p.vendor == piix4::kVendorIdAmd || p.vendor == piix4::kVendorIdHygon;
    hw::fch::SmbusPm pm = hw::fch::smbus_pm(p.vendor, p.device, p.rev, 0);
    if (pm.ati) {
        const int32_t r = pm_update(*fn.ring, fn.bdf, hw::fch::kPmSelSel, 0, 0);
        pm = hw::fch::smbus_pm(p.vendor, p.device, p.rev, r < 0 ? 0 : static_cast<uint8_t>(r));
    }
    uint16_t base = 0;
    if (!sb800_base(fn, pm, false, &base)) return 0;

    auto* ctl = static_cast<Sb800*>(usr::malloc(sizeof(Sb800)));
    if (!ctl) return 0;
    *ctl = Sb800{};
    ctl->ring = fn.ring;
    ctl->bdf = fn.bdf;
    ctl->pm = pm;
    // The kernel tells whether a KERNCZ IMC runs and whether its mailbox is ours
    const int32_t q = pm_update(*fn.ring, fn.bdf, abi::kSmbusPmQuery, 0, 0);
    if (q >= 0) {
        ctl->imc = hw::fch::imc_use((q & abi::kSmbusPmImcActive) != 0, (q & abi::kSmbusPmImcMailbox) != 0);
    } else if (amd && p.device == piix4::kDeviceIdAmdKernczSmbus) {
        ctl->imc = ImcUse::kNoBlock;
    }
    const uint8_t i2ccfg = port_in8(static_cast<uint16_t>(base + kI2cCfgOff));
    const uint32_t ports = pm.ports;
    static constexpr const char* kPortNames[] = {" port 0", " port 2", " port 3", " port 4"};
    size_t added = 0;
    for (uint32_t i = 0; i < ports; ++i) {
        auto* sp = static_cast<Sb800Port*>(usr::malloc(sizeof(Sb800Port)));
        SmbusHost* h = sp ? new_host(fn, base, kPortNames[i]) : nullptr;
        if (!h) {
            usr::free(sp);
            break;
        }
        *sp = Sb800Port{};
        sp->ctl = ctl;
        sp->port = static_cast<uint8_t>(i << pm.sel_shift);
        h->chip = sp;
        h->hooks = &kSb800Hooks;
        h->ad.port = static_cast<uint8_t>(i == 0 ? 0 : i + 1);
        // An IMC without its mailbox: no handshake, so refuse the long block transfers it collides with.
        if (ctl->imc == ImcUse::kNoBlock) {
            h->feat &= ~kHostBlockFifo;
            smbus_host_init(*h, "piix4");
        }
        if (!add(out, h)) {
            usr::free(sp);
            break;
        }
        ++added;
    }
    Line l;
    l.s("[i2c] ").bdf(p).s(" SB800/FCH SMBus at ").hex(base, 4).s(" revision ").u(i2ccfg >> 4).s(", ").u(added);
    l.s(" ports via PM ").hex(pm.sel_reg, 2).s((i2ccfg & 1u) ? ", IRQ" : ", SMI#");
    l.s(ctl->imc == ImcUse::kNotify ? ", IMC active" : ctl->imc == ImcUse::kNoBlock ? ", IMC without mailbox (block data disabled)" : "");
    l.log();
    if (!added) usr::free(ctl);
    return added;
}

// Linux excludes the auxiliary controller when \\_SB.ASFC owns it. Check
// the namespace (including disabled objects) without executing AML.
bool amd_aux_available(abi::IoRing& ring) {
    bool present = false;
    acpi::Client(ring).each("SMB0001", [&](const char*) { present = true; });
    if (!present) return false;
    const int32_t fd = usr::p9_open(ring, "/dev/acpi/namespace", abi::kOpenRead);
    if (fd < 0) return false;
    usr::SharedPage page(ring);
    constexpr char asf[] = "\\_SB.ASFC\t";
    size_t at = 0, matched = 0;
    int32_t n;
    while ((n = page.read(fd, at)) > 0) {
        for (int32_t i = 0; i < n; ++i) {
            const char c = page.data()[i];
            if (c == '\n') matched = 0;
            else if (matched < sizeof(asf) - 1 && c == asf[matched]) {
                if (++matched == sizeof(asf) - 1) {
                    usr::close(ring, fd);
                    return false;
                }
            } else matched = sizeof(asf);
        }
        at += n;
    }
    usr::close(ring, fd);
    return n == 0 && at && matched == 0;
}

size_t setup_aux(PciFn& fn, Vec<SmbusHost*>& out, bool sb800) {
    const abi::PciDevInfo& p = fn.info;
    uint16_t base = 0;
    if (p.vendor == piix4::kVendorIdAti && p.device == piix4::kDeviceIdAtiSbx00Smbus) {
        if (p.rev < 0x40) {
            if (!pci_cfg_read16(*fn.ring, fn.bdf, kCfgSb700Aux, &base) || !(base & 1u)) return 0;
            base &= 0xFFF0u;
        } else if (!sb800_base(fn, hw::fch::smbus_pm(p.vendor, p.device, p.rev, 0), true, &base)) {
            return 0;
        }
    } else if (p.vendor == piix4::kVendorIdAmd &&
               (p.device == piix4::kDeviceIdAmdHudson2Smbus || p.device == piix4::kDeviceIdAmdKernczSmbus)) {
        const auto pm = hw::fch::smbus_pm(p.vendor, p.device, p.rev, 0);
        const int32_t q = pm_update(*fn.ring, fn.bdf, abi::kSmbusPmQuery, 0, 0);
        if (!hw::fch::amd_aux(pm, p.vendor) || q < 0 || !(q & abi::kSmbusPmAuxGranted) ||
            !amd_aux_available(*fn.ring) || !sb800_base(fn, pm, true, &base)) return 0;
    } else {
        return 0;
    }
    if (!base) return 0;
    SmbusHost* h = new_host(fn, base, sb800 ? " port 1" : "");
    if (!h) return 0;
    h->ad.port = 1;
    if (p.vendor == piix4::kVendorIdAmd) h->ad.detect = false; // platform devices, no blind SPD scans
    if (!add(out, h)) return 0;
    Line().s("[i2c] ").bdf(p).s(" auxiliary ").s(h->ad.name).log();
    return 1;
}

} // namespace

size_t piix4_probe(PciFn& fn, Vec<SmbusHost*>& out) {
    const abi::PciDevInfo& p = fn.info;
    if (!piix4_lookup(p.vendor, p.device)) return 0;
    if (!port_io_available()) {
        Line().s("[i2c] piix4 ").bdf(p).s(": needs x86 port I/O").log();
        return 0;
    }
    const bool sb800 = (p.vendor == piix4::kVendorIdAti && p.device == piix4::kDeviceIdAtiSbx00Smbus && p.rev >= 0x40) ||
                       p.vendor == piix4::kVendorIdAmd || p.vendor == piix4::kVendorIdHygon;
    size_t n = sb800 ? setup_sb800(fn, out) : setup_piix4(fn, out);
    if (n) n += setup_aux(fn, out, sb800);
    return n;
}

} // namespace i2c
