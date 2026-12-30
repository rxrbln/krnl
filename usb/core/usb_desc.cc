// USB configuration descriptors: functions and their endpoints
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/usb.h"

namespace usb {
namespace {

uint8_t* bulk_endpoint(UsbNetFunction& f, const uint8_t* d) {
    const bool is_in = (d[2] & 0x80u) != 0u;
    (is_in ? f.ep_in : f.ep_out) = d[2] & 0x0Fu;
    (is_in ? f.max_pkt_in : f.max_pkt_out) = abi::rd_le16(d + 4) & 0x7FFu;
    return is_in ? &f.burst_in : &f.burst_out;
}

void notify_endpoint(UsbNetFunction& f, const uint8_t* d) {
    f.ep_notify = d[2] & 0x0Fu;
    f.max_pkt_notify = abi::rd_le16(d + 4) & 0x7FFu;
    f.notify_interval = d[6];
}

bool has_bulk_pair(const UsbNetFunction& f) {
    return f.ep_in && f.ep_out && f.max_pkt_in && f.max_pkt_out;
}

// Adapters with a protocol of their own
struct VendorNet {
    uint16_t vendor, product;
    UsbNetKind kind;
};
constexpr VendorNet kVendorNets[] = {
    {0x0B95, 0x1790, UsbNetKind::kAx88179},
    // Linux drivers/net/usb/smsc95xx.c:2072
    {0x0424, 0x9500, UsbNetKind::kSmsc95xx}, {0x0424, 0x9505, UsbNetKind::kSmsc95xx}, {0x0424, 0x9530, UsbNetKind::kSmsc95xx},
    {0x0424, 0x9730, UsbNetKind::kSmsc95xx}, {0x0424, 0x9900, UsbNetKind::kSmsc95xx}, {0x0424, 0x9901, UsbNetKind::kSmsc95xx},
    {0x0424, 0x9902, UsbNetKind::kSmsc95xx}, {0x0424, 0x9903, UsbNetKind::kSmsc95xx}, {0x0424, 0x9904, UsbNetKind::kSmsc95xx},
    {0x0424, 0x9905, UsbNetKind::kSmsc95xx}, {0x0424, 0x9906, UsbNetKind::kSmsc95xx}, {0x0424, 0x9907, UsbNetKind::kSmsc95xx},
    {0x0424, 0x9908, UsbNetKind::kSmsc95xx}, {0x0424, 0x9909, UsbNetKind::kSmsc95xx}, {0x0424, 0x9E00, UsbNetKind::kSmsc95xx},
    {0x0424, 0x9E01, UsbNetKind::kSmsc95xx}, {0x0424, 0x9E08, UsbNetKind::kSmsc95xx}, {0x0424, 0xEC00, UsbNetKind::kSmsc95xx},
    {0x0878, 0x1400, UsbNetKind::kSmsc95xx}, {0x184F, 0x0051, UsbNetKind::kSmsc95xx},
    {0x0424, 0x7800, UsbNetKind::kLan78xx},  {0x0424, 0x7850, UsbNetKind::kLan78xx},
};

// Option N.V. (0x0AF0) Globetrotter HSO 3G/HSPA WWAN modems (Linux drivers/net/usb/hso.c), including GTM 382 (0x7601).
constexpr uint16_t kHsoVendor = 0x0AF0u;
constexpr uint16_t kHsoProducts[] = {
    0x6711, 0x6731, 0x6751, 0x6771, 0x6791, 0x6811, 0x6911, 0x6951, 0x6971,
    0x7011, 0x7031, 0x7051, 0x7071, 0x7111, 0x7211, 0x7251, 0x7271, 0x7301,
    0x7311, 0x7361, 0x7381, 0x7401, 0x7501, 0x7601, 0x7701, 0x7706, 0x7801,
    0x7901, 0x7A01, 0x7A05, 0x8006, 0x8200, 0x8201, 0x8300, 0x8302, 0x8304,
    0x8400, 0x8600, 0x8700, 0x8800, 0x8900, 0x9000, 0x9200, 0xC031, 0xC100,
    0xD013, 0xD031, 0xD033, 0xD035, 0xD055, 0xD057, 0xD058, 0xD155, 0xD157,
    0xD255, 0xD257, 0xD357,
};

bool is_hso_device(const UsbDevice& dev) {
    if (dev.vendor != kHsoVendor) return false;
    for (const uint16_t pid : kHsoProducts) if (dev.product == pid) return true;
    return false;
}

// Option HSO exposes vendor-specific (0xFF:0xFF:0xFF) interfaces: prefer a muxed interface
// (Bulk IN + Bulk OUT + Interrupt IN), otherwise the first vendor Bulk IN + Bulk OUT pair.
bool parse_hso(const uint8_t* cfg, uint16_t len, UsbNetFunction* out) {
    UsbNetFunction cur{}, best{};
    bool in_iface = false;
    auto consider = [&] {
        if (!in_iface || !has_bulk_pair(cur)) return;
        const bool cur_mux = cur.ep_notify != 0u && cur.max_pkt_notify != 0u;
        const bool best_mux = best.present && best.ep_notify != 0u && best.max_pkt_notify != 0u;
        if (!best.present || (cur_mux && !best_mux)) {
            best = cur;
            best.present = true;
            best.kind = UsbNetKind::kHso;
        }
    };
    for (uint32_t off = 0; off + 2u <= len && cfg[off] >= 2u && off + cfg[off] <= len; off += cfg[off]) {
        const uint8_t* d = cfg + off;
        if (d[1] == kDescInterface && d[0] >= 9u) {
            consider();
            cur = UsbNetFunction{};
            in_iface = d[5] == 0xFFu && d[6] == 0xFFu && d[7] == 0xFFu;
            cur.ctrl_iface = cur.data_iface = d[2];
            cur.ctrl_alt = cur.data_alt = d[3];
            cur.max_segment = 1500u;
        } else if (in_iface && d[1] == kDescEndpoint && d[0] >= 7u) {
            if ((d[3] & 3u) == 2u) (void)bulk_endpoint(cur, d);
            else if ((d[3] & 3u) == 3u && (d[2] & 0x80u)) notify_endpoint(cur, d);
        }
    }
    consider();
    if (!best.present) return false;
    *out = best;
    return true;
}

// A vendor specific interface with both bulk pipes and the link interrupt
bool parse_vendor_net(UsbNetKind kind, const uint8_t* cfg, uint16_t len, UsbNetFunction* out) {
    UsbNetFunction f{};
    bool in_iface = false;
    uint8_t* burst = nullptr;
    const bool ax = kind == UsbNetKind::kAx88179;
    const uint16_t message = ax ? 8u : 4u; // about the link
    auto complete = [&] { return has_bulk_pair(f) && f.ep_notify && f.max_pkt_notify >= message; };
    for (uint32_t off = 0; off + 2u <= len && cfg[off] >= 2u && off + cfg[off] <= len; off += cfg[off]) {
        const uint8_t* d = cfg + off;
        if (d[1] == kDescInterface && d[0] >= 9u) {
            if (complete()) break;
            f = UsbNetFunction{};
            in_iface = d[5] == 0xFFu && (!ax || (d[6] == 0xFFu && d[7] == 0u));
            f.ctrl_iface = f.data_iface = d[2];
            f.data_alt = d[3];
        } else if (in_iface && d[1] == kDescEndpoint && d[0] >= 7u) {
            burst = nullptr;
            if ((d[3] & 3u) == 2u) burst = bulk_endpoint(f, d);
            else if ((d[3] & 3u) == 3u && (d[2] & 0x80u)) notify_endpoint(f, d);
            continue;
        } else if (burst && d[1] == kDescSsCompanion && d[0] >= 6u) {
            *burst = d[2];
        }
        burst = nullptr;
    }
    if (!complete()) return false;
    f.present = true;
    f.kind = kind;
    *out = f;
    return true;
}

bool is_net_interface(UsbNetKind kind, const uint8_t* d) {
    const uint8_t cls = d[5], sub = d[6], proto = d[7];
    if (kind == UsbNetKind::kNcm) return cls == kClassComm && sub == kSubClassNcm;
    if (kind == UsbNetKind::kEcm) return cls == kClassComm && sub == kSubClassEcm;
    if (kind == UsbNetKind::kMbim) return cls == kClassComm && sub == kSubClassMbim;
    // RNDIS has no class code of its own: vendor specific ACM, "RF" wireless controller, ActiveSync and Ethernet.
    return (cls == kClassComm && sub == kSubClassAcm && proto == 0xFFu) || (cls == kClassWireless && sub == 1u && proto == 3u) ||
           (cls == kClassMisc && ((sub == 1u && proto == 1u) || (sub == 4u && proto == 1u)));
}

// Finds the communications interface of a network function and the data setting with both bulk pipes.
bool parse_net_kind(UsbNetKind kind, const uint8_t* cfg, uint16_t len, UsbNetFunction* out) {
    UsbNetFunction f{};
    bool in_comm = false, have_comm = false, have_union = false, have_eth = false, have_mbim = false;
    auto complete = [&] {
        if (!have_comm) return false;
        if (kind == UsbNetKind::kRndis) return true;
        if (kind == UsbNetKind::kMbim) return have_union && have_mbim;
        return have_union && have_eth;
    };
    auto walk = [&](auto&& visit) {
        for (uint32_t off = 0; off + 2u <= len && cfg[off] >= 2u && off + cfg[off] <= len; off += cfg[off]) {
            if (!visit(cfg + off, cfg[off])) return;
        }
    };
    walk([&](const uint8_t* d, uint8_t n) {
        if (d[1] == kDescInterface && n >= 9u) {
            if (complete()) return false;
            in_comm = is_net_interface(kind, d);
            if (in_comm) {
                f = UsbNetFunction{};
                f.ctrl_iface = d[2];
                f.ctrl_alt = d[3];
                f.data_iface = static_cast<uint8_t>(d[2] + 1u); // RNDIS devices may leave the union descriptor out
                have_comm = true;
                have_union = have_eth = have_mbim = false;
            }
        } else if (in_comm && d[1] == kDescCsInterface && n >= 5u && d[2] == kCdcUnion) {
            f.data_iface = d[4];
            have_union = true;
        } else if (in_comm && d[1] == kDescCsInterface && n >= 13u && d[2] == kCdcEthernet) {
            f.mac_string = d[3];
            f.max_segment = abi::rd_le16(d + 8);
            have_eth = true;
        } else if (in_comm && d[1] == kDescCsInterface && n >= 6u && d[2] == kCdcNcm) {
            f.ncm_caps = d[5];
        } else if (in_comm && d[1] == kDescCsInterface && n >= 12u && d[2] == kCdcMbim) {
            f.max_ctrl_msg = abi::rd_le16(d + 5);
            f.max_segment = abi::rd_le16(d + 9);
            f.ncm_caps = d[11];
            have_mbim = true;
        } else if (in_comm && d[1] == kDescCsInterface && n >= 9u && d[2] == kCdcMbimExtended) {
            const uint16_t ext_mtu = abi::rd_le16(d + 7);
            if (ext_mtu >= 576u && (!f.max_segment || ext_mtu < f.max_segment)) f.max_segment = ext_mtu;
        } else if (in_comm && d[1] == kDescEndpoint && n >= 7u && (d[2] & 0x80u) && (d[3] & 3u) == 3u) {
            notify_endpoint(f, d);
        }
        return true;
    });
    if (!complete()) return false;

    // On dual-mode NCM/MBIM functions the data interface exposes both NCM (proto 0x01) and MBIM (proto 0x02) alt settings.
    UsbNetFunction cand = f, best{};
    bool in_data = false, cand_mbim_proto = false, best_mbim_proto = false;
    uint8_t* burst = nullptr;
    auto finish_data = [&] {
        if (!in_data || !has_bulk_pair(cand)) return;
        if (!best.present || (kind == UsbNetKind::kMbim && cand_mbim_proto && !best_mbim_proto)) {
            best = cand;
            best.present = true;
            best_mbim_proto = cand_mbim_proto;
        }
    };
    walk([&](const uint8_t* d, uint8_t n) {
        if (d[1] == kDescInterface && n >= 9u) {
            finish_data();
            in_data = d[2] == f.data_iface && d[5] == kClassCdcData;
            if (in_data) {
                cand = f;
                cand.data_alt = d[3];
                cand.ep_in = cand.ep_out = 0;
                cand.max_pkt_in = cand.max_pkt_out = 0;
                cand.burst_in = cand.burst_out = 0;
                cand_mbim_proto = d[7] == 0x02u;
            }
            burst = nullptr;
        } else if (in_data && d[1] == kDescEndpoint && n >= 7u) {
            burst = nullptr;
            if ((d[3] & 3u) != 2u) return true;
            burst = bulk_endpoint(cand, d);
        } else if (burst && d[1] == kDescSsCompanion && n >= 6u) {
            *burst = d[2];
        }
        return true;
    });
    finish_data();
    if (!best.present) return false;
    best.kind = kind;
    *out = best;
    return true;
}

// Vendor USB-to-serial bridges (FTDI, Silicon Labs CP210x, WCH CH340/CH341, Prolific PL2303).
struct VendorSerial {
    uint16_t vendor, product;
    UsbSerialKind kind;
};
constexpr VendorSerial kVendorSerials[] = {
    // FTDI (FT232AM/BM/R/H, FT2232, FT4232, FT-X)
    {0x0403, 0x6001, UsbSerialKind::kFtdi}, {0x0403, 0x6006, UsbSerialKind::kFtdi},
    {0x0403, 0x6010, UsbSerialKind::kFtdi}, {0x0403, 0x6011, UsbSerialKind::kFtdi},
    {0x0403, 0x6014, UsbSerialKind::kFtdi}, {0x0403, 0x6015, UsbSerialKind::kFtdi},
    {0x0403, 0x601C, UsbSerialKind::kFtdi}, {0x0403, 0x6040, UsbSerialKind::kFtdi},
    {0x0403, 0x6041, UsbSerialKind::kFtdi}, {0x0403, 0x6042, UsbSerialKind::kFtdi},
    {0x0403, 0x6043, UsbSerialKind::kFtdi}, {0x0403, 0x6044, UsbSerialKind::kFtdi},
    {0x0403, 0x6045, UsbSerialKind::kFtdi}, {0x0403, 0x8372, UsbSerialKind::kFtdi},
    // Silicon Labs CP2101/2102/2102N/2103/2104/2105/2108
    {0x10C4, 0xEA60, UsbSerialKind::kCp210x}, {0x10C4, 0xEA61, UsbSerialKind::kCp210x},
    {0x10C4, 0xEA63, UsbSerialKind::kCp210x}, {0x10C4, 0xEA70, UsbSerialKind::kCp210x},
    {0x10C4, 0xEA71, UsbSerialKind::kCp210x}, {0x10C4, 0xEA80, UsbSerialKind::kCp210x},
    {0x10C5, 0xEA61, UsbSerialKind::kCp210x}, {0x166A, 0x0303, UsbSerialKind::kCp210x},
    {0x17F4, 0xAAAA, UsbSerialKind::kCp210x},
    // WCH CH340 / CH341 (CH343/CH9102 expose standard CDC-ACM)
    {0x1A86, 0x7523, UsbSerialKind::kCh34x}, {0x1A86, 0x7522, UsbSerialKind::kCh34x},
    {0x1A86, 0x5523, UsbSerialKind::kCh34x}, {0x1A86, 0x7584, UsbSerialKind::kCh34x},
    {0x1A86, 0x5512, UsbSerialKind::kCh34x}, {0x4348, 0x5523, UsbSerialKind::kCh34x},
    {0x9986, 0x7523, UsbSerialKind::kCh34x},
    // Prolific PL2303 (classic, HX, TA, and HX-N / G-series) + common OEMs
    {0x067B, 0x2303, UsbSerialKind::kPl2303}, {0x067B, 0x2304, UsbSerialKind::kPl2303},
    {0x067B, 0x23A3, UsbSerialKind::kPl2303}, {0x067B, 0x23B3, UsbSerialKind::kPl2303},
    {0x067B, 0x23C3, UsbSerialKind::kPl2303}, {0x067B, 0x23D3, UsbSerialKind::kPl2303},
    {0x067B, 0x23E3, UsbSerialKind::kPl2303}, {0x067B, 0x23F3, UsbSerialKind::kPl2303},
    {0x067B, 0xAAA0, UsbSerialKind::kPl2303}, {0x067B, 0xAAA2, UsbSerialKind::kPl2303},
    {0x0557, 0x2008, UsbSerialKind::kPl2303}, {0x0557, 0x2011, UsbSerialKind::kPl2303},
    {0x056E, 0x5003, UsbSerialKind::kPl2303}, {0x2478, 0x2008, UsbSerialKind::kPl2303},
};

bool lookup_vendor_serial(const UsbDevice& dev, UsbSerialKind* out_kind) {
    for (const VendorSerial& v : kVendorSerials) {
        if (v.vendor == dev.vendor && v.product == dev.product) {
            *out_kind = v.kind;
            return true;
        }
    }
    return false;
}

void serial_add_ep(UsbSerialFunction& f, const uint8_t* d) {
    const uint8_t ep = d[2] & 0x0Fu;
    const bool is_in = (d[2] & 0x80u) != 0u;
    const uint8_t xtype = d[3] & 3u;
    const uint16_t mps = abi::rd_le16(d + 4) & 0x7FFu;
    if (!ep || !mps) return;
    if (xtype == 2u) {
        if (is_in && !f.ep_in) { f.ep_in = ep; f.max_pkt_in = mps; }
        else if (!is_in && !f.ep_out) { f.ep_out = ep; f.max_pkt_out = mps; }
    } else if (xtype == 3u && is_in && !f.ep_notify) {
        f.ep_notify = ep;
        f.max_pkt_notify = mps;
        f.notify_interval = d[6];
    }
}

bool parse_vendor_serial(UsbSerialKind kind, const uint8_t* cfg, uint16_t len, usr::Vec<UsbSerialFunction>* out) {
    UsbSerialFunction cur{};
    bool active = false;
    auto flush = [&] {
        if (active && cur.ep_in && cur.ep_out && cur.max_pkt_in && cur.max_pkt_out) (void)out->push(cur);
        active = false;
    };
    for (uint32_t off = 0; off + 2u <= len && cfg[off] >= 2u && off + cfg[off] <= len; off += cfg[off]) {
        const uint8_t* d = cfg + off;
        if (d[1] == kDescInterface && d[0] >= 9u) {
            flush();
            // Accept alt 0 interfaces on vendor bridges (FT2232/4232, CP2105/2108 expose 1 interface per port).
            if (d[3] == 0u) {
                cur = UsbSerialFunction{};
                cur.kind = kind;
                cur.ctrl_iface = cur.data_iface = d[2];
                cur.ctrl_alt = cur.data_alt = d[3];
                active = true;
            }
        } else if (active && d[1] == kDescEndpoint && d[0] >= 7u) {
            serial_add_ep(cur, d);
        }
    }
    flush();
    return !out->empty();
}

bool parse_cdc_acm(const uint8_t* cfg, uint16_t len, usr::Vec<UsbSerialFunction>* out) {
    // Pass 1: collect every CDC-ACM communications interface (excluding RNDIS proto 0xFF).
    usr::Vec<UsbSerialFunction> comms;
    bool in_comm = false;
    for (uint32_t off = 0; off + 2u <= len && cfg[off] >= 2u && off + cfg[off] <= len; off += cfg[off]) {
        const uint8_t* d = cfg + off;
        if (d[1] == kDescInterface && d[0] >= 9u) {
            in_comm = (d[3] == 0u && d[5] == kClassComm && d[6] == kSubClassAcm && d[7] != 0xFFu);
            if (in_comm) {
                UsbSerialFunction f{};
                f.kind = UsbSerialKind::kCdcAcm;
                f.ctrl_iface = d[2];
                f.ctrl_alt = d[3];
                f.data_iface = static_cast<uint8_t>(d[2] + 1u); // default when union descriptor is omitted
                if (!comms.push(f)) in_comm = false;
            }
        } else if (in_comm && d[1] == kDescCsInterface && d[0] >= 5u && d[2] == kCdcUnion) {
            comms[comms.size() - 1u].data_iface = d[4];
        } else if (in_comm && d[1] == kDescEndpoint && d[0] >= 7u) {
            serial_add_ep(comms[comms.size() - 1u], d);
        }
    }
    if (comms.empty()) return false;

    // Pass 2: bind each ACM comm interface to its CDC Data interface's Bulk IN/OUT pair.
    for (size_t i = 0; i < comms.size(); ++i) {
        UsbSerialFunction f = comms[i];
        if (f.ep_in && f.ep_out) {
            // Quirky single-interface CDC-ACM putting bulk endpoints directly on the comm interface.
            f.data_iface = f.ctrl_iface;
            f.data_alt = f.ctrl_alt;
            (void)out->push(f);
            continue;
        }
        bool in_data = false;
        UsbSerialFunction cand = f, best{};
        auto finish_data = [&] {
            if (in_data && cand.ep_in && cand.ep_out && cand.max_pkt_in && cand.max_pkt_out && !best.ep_in) {
                best = cand;
            }
        };
        for (uint32_t off = 0; off + 2u <= len && cfg[off] >= 2u && off + cfg[off] <= len; off += cfg[off]) {
            const uint8_t* d = cfg + off;
            if (d[1] == kDescInterface && d[0] >= 9u) {
                finish_data();
                in_data = (d[2] == f.data_iface && (d[5] == kClassCdcData || d[5] == 0xFFu));
                if (in_data) {
                    cand = f;
                    cand.data_alt = d[3];
                    cand.ep_in = cand.ep_out = 0;
                    cand.max_pkt_in = cand.max_pkt_out = 0;
                }
            } else if (in_data && d[1] == kDescEndpoint && d[0] >= 7u) {
                if ((d[3] & 3u) == 2u) serial_add_ep(cand, d);
            }
        }
        finish_data();
        if (best.ep_in && best.ep_out) (void)out->push(best);
    }
    return !out->empty();
}

} // namespace

void parse_functions(const uint8_t* cfg, uint16_t total_len, UsbFunctions* out) {
    uint16_t off = 0;
    uint8_t cur_iface = 0, cur_alt = 0, cur_cls = 0, cur_sub = 0, cur_proto = 0;
    uint8_t aud_ch = 2u, aud_bits = 16u;
    uint32_t aud_rate = 48000u;
    uint16_t hid_desc = 0;
    bool hid_done = false; // one Interrupt-IN endpoint per interface
    while (off + 2u <= total_len) {
        const uint8_t bLen  = cfg[off];
        const uint8_t bType = cfg[off + 1u];
        if (bLen < 2u || off + bLen > total_len) break;

        if (bType == kDescInterface && bLen >= 9u) {
            cur_iface = cfg[off + 2u];
            cur_alt   = cfg[off + 3u];
            cur_cls   = cfg[off + 5u];
            cur_sub   = cfg[off + 6u];
            cur_proto = cfg[off + 7u];
            aud_ch = 2u; aud_bits = 16u; aud_rate = 48000u;
            hid_desc = 0;
            hid_done = false;
        } else if (bType == kDescHid && cur_cls == kClassHid) {
            for (uint32_t i = 6u; i + 3u <= bLen; i += 3u) {
                if (cfg[off + i] == kDescHidReport) hid_desc = abi::rd_le16(cfg + off + i + 1u);
            }
        } else if (bType == kDescCsInterface && cur_cls == kClassAudio && cur_sub == kSubClassAudioStream && bLen >= 11u) {
            // UAC1 Format Type I descriptor (subtype 2, format type 1)
            if (cfg[off + 2u] == 0x02u && cfg[off + 3u] == 0x01u) {
                aud_ch   = cfg[off + 4u] ? cfg[off + 4u] : 2u;
                aud_bits = cfg[off + 6u] ? cfg[off + 6u] : 16u;
                const uint32_t r = static_cast<uint32_t>(cfg[off + 8u]) |
                                   (static_cast<uint32_t>(cfg[off + 9u]) << 8) |
                                   (static_cast<uint32_t>(cfg[off + 10u]) << 16);
                if (r >= 8000u && r <= 96000u) aud_rate = r;
            }
        } else if (bType == kDescEndpoint && bLen >= 7u) {
            const uint8_t ep_addr = cfg[off + 2u];
            const uint8_t ep_attr = cfg[off + 3u];
            const uint16_t max_p  = abi::rd_le16(cfg + off + 4u) & 0x07FFu;
            const uint8_t interval = cfg[off + 6u];
            const bool is_in   = (ep_addr & 0x80u) != 0u;
            const uint8_t xtype = ep_attr & 0x03u;
            if (is_in && xtype == 0x03u && cur_cls == kClassHid && cur_alt == 0u && max_p && !hid_done) {
                UsbHidEndpoint ep{};
                ep.iface_num   = cur_iface;
                ep.ep_num      = ep_addr & 0x0Fu;
                ep.max_pkt     = max_p;
                ep.interval    = interval ? interval : 10u;
                ep.boot        = cur_sub == kSubClassBoot ? cur_proto : 0u;
                ep.report_desc = hid_desc;
                hid_done = out->hid.push(ep);
            } else if (!is_in && xtype == 0x01u && cur_cls == kClassAudio &&
                       cur_sub == kSubClassAudioStream && cur_alt != 0u && !out->audio.present) {
                UsbAudioEndpoint aep{};
                aep.present     = true;
                aep.iface_num   = cur_iface;
                aep.alt_setting = cur_alt;
                aep.ep_num      = ep_addr & 0x0Fu;
                aep.max_pkt     = max_p ? max_p : 192u;
                aep.interval    = interval ? interval : 1u;
                aep.sample_rate = aud_rate;
                aep.channels    = aud_ch;
                aep.bits        = aud_bits;
                out->audio      = aep;
            } else if (xtype == 0x02u && cur_cls == 0x08u && cur_sub == 0x06u && cur_proto == 0x50u) {
                // USB Mass Storage Class (0x08), SCSI Transparent (0x06), Bulk-Only Transport (0x50)
                if ((out->msc.empty() || out->msc[out->msc.size() - 1u].iface_num != cur_iface) && out->msc.push(UsbMscEndpoint{})) {
                    out->msc[out->msc.size() - 1u].iface_num = cur_iface;
                    out->msc[out->msc.size() - 1u].alt = cur_alt;
                }
                UsbMscEndpoint* m = out->msc.empty() || !max_p ? nullptr : &out->msc[out->msc.size() - 1u];
                if (m && is_in && !m->ep_in) {
                    m->ep_in = ep_addr & 0x0Fu;
                    m->max_pkt_in = max_p;
                } else if (m && !is_in && !m->ep_out) {
                    m->ep_out = ep_addr & 0x0Fu;
                    m->max_pkt_out = max_p;
                }
            }
        }
        off = static_cast<uint16_t>(off + bLen);
    }
}

bool parse_net(uint8_t kinds, const UsbDevice& dev, const uint8_t* cfg, uint16_t len, UsbNetFunction* out) {
    for (uint8_t k = 0; k < static_cast<uint8_t>(UsbNetKind::kCount); ++k) {
        const auto kind = static_cast<UsbNetKind>(k);
        if (!(kinds & net_kind_bit(kind))) continue;
        if (kind < UsbNetKind::kAx88179 && parse_net_kind(kind, cfg, len, out)) return true;
    }
    for (const VendorNet& v : kVendorNets)
        if (v.vendor == dev.vendor && v.product == dev.product) return (kinds & net_kind_bit(v.kind)) && parse_vendor_net(v.kind, cfg, len, out);
    if (is_hso_device(dev) && (kinds & net_kind_bit(UsbNetKind::kHso))) return parse_hso(cfg, len, out);
    return false;
}

bool parse_uas(const uint8_t* cfg, uint16_t len, usr::Vec<UsbUasFunction>* out) {
    UsbUasFunction f{};
    UsbBulkEndpoint ep{};
    bool in_uas = false, is_in = false;
    auto finish = [&] {
        if (in_uas && f.cmd.ep && f.status.ep && f.in.ep && f.out.ep) (void)out->push(f);
        in_uas = false;
    };
    for (uint32_t off = 0; off + 2u <= len && cfg[off] >= 2u && off + cfg[off] <= len; off += cfg[off]) {
        const uint8_t* d = cfg + off;
        const uint8_t n = d[0];
        if (d[1] == kDescInterface && n >= 9u) {
            finish();
            in_uas = d[5] == 0x08u && d[6] == 0x06u && d[7] == 0x62u; // Mass Storage, SCSI, USB Attached SCSI
            f = UsbUasFunction{};
            f.iface_num = d[2];
            f.alt = d[3];
            ep = UsbBulkEndpoint{};
        } else if (d[1] == kDescEndpoint && n >= 7u) {
            ep = UsbBulkEndpoint{};
            if ((d[3] & 3u) != 2u) continue;
            is_in = (d[2] & 0x80u) != 0u;
            ep.ep = d[2] & 0x0Fu;
            ep.max_pkt = abi::rd_le16(d + 4) & 0x7FFu;
        } else if (d[1] == kDescSsCompanion && n >= 6u) {
            const uint32_t exponent = d[3] & 0x1Fu;
            ep.burst = d[2];
            ep.streams = exponent && exponent <= 16u ? 1u << exponent : 0u;
        } else if (in_uas && d[1] == kDescPipeUsage && n >= 3u && ep.max_pkt) {
            UsbBulkEndpoint* const pipes[] = {&f.cmd, &f.status, &f.in, &f.out};
            const uint32_t id = d[2] - 1u;
            if (id < 4u && is_in == (id == 1u || id == 2u)) *pipes[id] = ep;
        }
    }
    finish();
    return !out->empty();
}

bool parse_serial(const UsbDevice& dev, const uint8_t* cfg, uint16_t len, usr::Vec<UsbSerialFunction>* out) {
    if (!cfg || !len || !out) return false;
    UsbSerialKind vendor_kind = UsbSerialKind::kCdcAcm;
    if (lookup_vendor_serial(dev, &vendor_kind)) return parse_vendor_serial(vendor_kind, cfg, len, out);
    return parse_cdc_acm(cfg, len, out);
}

} // namespace usb
