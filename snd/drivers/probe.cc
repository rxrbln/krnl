// Audio hardware discovery and multi-card probe dispatcher
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/snd_drv.h"
#include "common/pci_client.h"
#include "common/read_all.h"
#include "hw/virtio.h"

namespace snd {
namespace {

uint16_t parse_hex_n(const char* s, int digs) {
    uint16_t v = 0;
    for (int i = 0; i < digs; ++i) {
        const char c = s[i];
        uint16_t d = 0;
        if (c >= '0' && c <= '9') d = static_cast<uint16_t>(c - '0');
        else if (c >= 'a' && c <= 'f') d = static_cast<uint16_t>(10 + c - 'a');
        else if (c >= 'A' && c <= 'F') d = static_cast<uint16_t>(10 + c - 'A');
        v = static_cast<uint16_t>((v << 4) | d);
    }
    return v;
}

bool match_cls(const char* ln, size_t ll, const char* tag) {
    for (size_t k = 17; k + 9 <= ll; ++k) {
        bool ok = true;
        for (size_t j = 0; j < 9; ++j) {
            if (ln[k + j] != tag[j]) { ok = false; break; }
        }
        if (ok) return true;
    }
    return false;
}

} // namespace

size_t probe_all_snd(abi::IoRing& ring, SndDev** out, size_t max_cards) {
    if (!out || max_cards == 0) return 0;
    usr::Vec<char> pbuf;
    const bool has_pci = usr::read_all(ring, "/dev/pci", pbuf);

    const auto pid = static_cast<uint32_t>(usr::ring_call(ring, usr::make_sqe(abi::OpCode::kGetId, 0, 0, 0, 0, 230)));
    size_t found = 0;
    if (SndDev* audio = probe_a64_audio(ring)) out[found++] = audio;
    if (found < max_cards) {
        if (SndDev* pwm = probe_bcm_pwm_audio(ring)) out[found++] = pwm;
    }
    if (found < max_cards) {
        if (SndDev* hdmi = probe_bcm_hdmi_audio(ring)) out[found++] = hdmi;
    }
    if (found < max_cards) {
        if (SndDev* rk = probe_rk817_audio(ring)) out[found++] = rk;
    }
    if (found < max_cards) {
        if (SndDev* apple = probe_apple_mca(ring)) out[found++] = apple;
    }
    if (found < max_cards) {
        if (SndDev* aic = probe_ingenic_aic(ring)) out[found++] = aic;
    }
    for (int pass = 0; has_pci && pass < 2 && found < max_cards; ++pass) {
        const char* want_cls = pass == 0 ? "cls=04:03" : "cls=04:01";
        const char* p = pbuf.data();
        while (*p != '\0' && found < max_cards) {
            const char* ln = p;
            while (*p != '\0' && *p != '\n') ++p;
            const size_t ll = static_cast<size_t>(p - ln);
            if (*p == '\n') ++p;
            if (ll < 26 || ln[2] != ':' || ln[5] != '.' || ln[12] != ':') continue;
            if (!match_cls(ln, ll, want_cls)) continue;

            const uint8_t bus  = static_cast<uint8_t>(parse_hex_n(ln, 2));
            const uint8_t slot = static_cast<uint8_t>(parse_hex_n(ln + 3, 2));
            const uint8_t func = static_cast<uint8_t>(ln[6] - '0');
            abi::PciDevInfo pinfo{};
            abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0,
                                       reinterpret_cast<uintptr_t>(&pinfo),
                                       sizeof(pinfo), 3, 231);
            q.aux[0] = abi::pci_encode_bdf(bus, slot, func);
            if (usr::pci_bind(ring, ln, "snd-srv", pid) < 0) continue; // another process drives it
            SndDev* d = nullptr;
            size_t added = 0;
            if (usr::ring_call(ring, q) == 0 && pinfo.present) {
                if (is_hda_pci(pinfo)) d = probe_hda_pci(ring, pinfo);
                else if (pinfo.vendor == abi::kPciVendSgi && pinfo.device == abi::kPciDevSgiRad1) {
                    added = probe_rad1_pci(ring, pinfo, out + found, max_cards - found);
                } else if (pinfo.vendor == hw::kVirtioPciVendor) d = probe_virtio_snd_pci(ring, pinfo);
                else d = probe_ac97_pci(ring, pinfo);
            }
            for (size_t i = 0; i < found; ++i) {
                if (out[i] == d) d = nullptr; // the AC'97 driver has one state
            }
            const uint32_t bdf = abi::pci_encode_bdf(bus, slot, func);
            if (added > 0) {
                for (size_t k = 0; k < added; ++k) out[found + k]->pci_bdf = bdf;
                found += added;
            } else if (d) {
                d->pci_bdf = bdf;
                out[found++] = d;
            } else (void)usr::pci_unbind(ring, ln);
        }
    }
    found += probe_usb_audio(ring, out + found, max_cards - found);
    if (found < max_cards) {
        if (SndDev* sb = probe_sb16_isa(ring)) {
            out[found++] = sb;
        }
    }
    if (found < max_cards) {
        if (SndDev* gus = probe_gus_isa(ring)) {
            out[found++] = gus;
        }
    }
    return found;
}

} // namespace snd
