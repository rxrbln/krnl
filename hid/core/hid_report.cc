// HID report descriptor parser (HID 1.11), independent of the transport
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/hid_report.h"

namespace hid {
namespace {

constexpr uint32_t kNone = ~0u;
constexpr uint32_t kMaxReportBits = 8u * 65535u; // wLength and the I2C length field have 16 bits

enum ItemType : uint8_t { kMain, kGlobal, kLocal, kReserved };

// Item data, kept with its size: whether it is signed may depend on other items.
struct Data {
    uint32_t v = 0;
    uint8_t  bytes = 0;

    int32_t sext() const {
        return bytes == 1 ? static_cast<int8_t>(v) : bytes == 2 ? static_cast<int16_t>(v) : static_cast<int32_t>(v);
    }
};

struct LocalUsage {
    uint32_t min, max;
    bool     full; // written with its page
};

struct Globals {
    uint32_t page = 0;
    Data     log_min{}, log_max{};
    Data     phys_min{}, phys_max{};
    uint32_t unit = 0;
    int8_t   unit_exp = 0;
    uint32_t size = 0, count = 0;
    uint8_t  id = 0;
};

int8_t decode_unit_exp(uint32_t v) {
    const uint32_t nib = v & 0xFu;
    return nib >= 8u ? static_cast<int8_t>(static_cast<int32_t>(nib) - 16) : static_cast<int8_t>(nib);
}

struct Parser {
    ReportMap&             map;
    Globals                g{};
    usr::Vec<Globals>      stack{};
    uint32_t               collection = kNone;
    usr::Vec<LocalUsage>   locals{};            // of the current main item
    Data                   min{};
    bool                   have_min = false;
    bool                   in_set = false, set_used = false; // delimited alternatives: the first one counts

    bool add_usage(uint32_t lo, uint32_t hi, bool full) {
        if ((in_set && set_used) || hi < lo) return true;
        set_used = true;
        return locals.push({lo, hi, full});
    }
    // The page in force at the main item applies to all short usages before it.
    UsageRange resolve(const LocalUsage& u) const {
        return u.full ? UsageRange{u.min, u.max} : UsageRange{usage(g.page, u.min), usage(g.page, u.max)};
    }

    bool data_item(uint32_t flags, bool is_feature) {
        usr::Vec<ReportLen>& rlist = is_feature ? map.feature_reports : map.reports;
        usr::Vec<ReportField>& flist = is_feature ? map.features : map.fields;
        ReportLen* r = nullptr;
        for (ReportLen& x : rlist) if (x.id == g.id) r = &x;
        if (!r) {
            if (!rlist.push({g.id, 0})) return false;
            r = &rlist.back();
        }
        const uint64_t bits = static_cast<uint64_t>(g.size) * g.count;
        if (bits > kMaxReportBits - r->bits) return false;
        const bool constant = flags & 1u;
        if (bits && !constant && !locals.empty() && g.size <= 32 && collection != kNone) {
            const uint32_t at = static_cast<uint32_t>(map.usages.size());
            for (const LocalUsage& u : locals) if (!map.usages.push(resolve(u))) return false;
            const int32_t lo = g.log_min.sext();
            // Many devices write an unsigned maximum such as 255 in one byte.
            const int32_t hi = lo < 0 ? g.log_max.sext() : static_cast<int32_t>(g.log_max.v);
            const int32_t plo = g.phys_min.sext();
            const int32_t phi = plo < 0 ? g.phys_max.sext() : static_cast<int32_t>(g.phys_max.v);
            constexpr uint32_t kMaxReportValues = 4096u;
            if (!is_feature && (g.count > kMaxReportValues || map.values > kMaxReportValues - g.count)) return false;
            const uint32_t val_idx = is_feature ? 0u : map.values;
            if (!flist.push({g.id, static_cast<uint8_t>(g.size), !(flags & 2u), (flags & 4u) != 0, r->bits, g.count,
                             lo, hi, plo, phi, g.unit, g.unit_exp, at, static_cast<uint32_t>(locals.size()),
                             collection, val_idx})) return false;
            if (!is_feature) map.values += g.count;
        }
        r->bits += static_cast<uint32_t>(bits);
        return true;
    }

    bool main(uint8_t tag, const Data& d) {
        bool ok = true;
        if (tag == 8) {
            ok = data_item(d.v, false);
        } else if (tag == 11) {
            ok = data_item(d.v, true);
        } else if (tag == 10) {
            const uint32_t u = locals.empty() ? 0 : resolve(locals[0]).min;
            const uint32_t self = static_cast<uint32_t>(map.collections.size());
            ok = map.collections.push({u, collection == kNone ? self : collection, static_cast<uint8_t>(d.v)});
            collection = self;
        } else if (tag == 12) {
            if (collection == kNone) return false;
            const uint32_t up = map.collections[collection].parent;
            collection = up == collection ? kNone : up;
        }
        // Local items end with every main item, also with Output and Feature.
        locals.clear();
        have_min = false;
        in_set = set_used = false;
        return ok;
    }

    bool global(uint8_t tag, const Data& d) {
        switch (tag) {
            case 0: g.page = d.v & 0xFFFFu; break;
            case 1: g.log_min = d; break;
            case 2: g.log_max = d; break;
            case 3: g.phys_min = d; break;
            case 4: g.phys_max = d; break;
            case 5: g.unit_exp = decode_unit_exp(d.v); break;
            case 6: g.unit = d.v; break;
            case 7: g.size = d.v; break;
            case 8:
                if (!d.v || d.v > 255u) return false;
                g.id = static_cast<uint8_t>(d.v);
                map.numbered = true;
                break;
            case 9: g.count = d.v; break;
            case 10: return stack.push(g);
            case 11:
                if (stack.empty()) return false;
                g = stack.back();
                stack.pop();
                break;
            default: break;
        }
        return true;
    }

    bool local(uint8_t tag, const Data& d) {
        if (tag == 0) return add_usage(d.v, d.v, d.bytes == 4);
        if (tag == 1) {
            min = d;
            have_min = true;
        } else if (tag == 2 && have_min) {
            have_min = false;
            if (min.bytes == 4 && d.bytes != 4) return add_usage(min.v, (min.v & 0xFFFF0000u) | d.v, true);
            return add_usage(min.v, d.v, d.bytes == 4);
        } else if (tag == 10) {
            in_set = d.v == 1u;
            set_used = false;
        }
        return true;
    }
};

} // namespace

uint32_t ReportField::phys_tenth_mm() const {
    int64_t pspan = static_cast<int64_t>(phys_max) - static_cast<int64_t>(phys_min);
    if (pspan <= 0) return 0;
    // HID Unit (1.11 section 6.2.2.7): low nibble 1 = SI Linear (cm), 3 = English Linear (inch);
    // nibble 1 = length exponent (usually 1).
    const uint32_t sys = unit & 0xFu;
    const uint32_t len_nib = (unit >> 4) & 0xFu;
    if (len_nib != 1u || (sys != 1u && sys != 3u)) return 0;
    // Base conversion to 0.1 mm: 1 cm = 100 * 0.1 mm, 1 inch = 254 * 0.1 mm.
    uint64_t num = static_cast<uint64_t>(pspan) * (sys == 1u ? 100ULL : 254ULL);
    int8_t e = unit_exp;
    while (e > 0) {
        if (num > UINT64_MAX / 10ULL) return 0;
        num *= 10ULL;
        --e;
    }
    while (e < 0) {
        num = (num + 5ULL) / 10ULL;
        ++e;
    }
    if (num < 50ULL || num > 10000ULL) return 0; // sanity: 5 mm .. 1000 mm
    return static_cast<uint32_t>(num);
}

bool ReportMap::parse(const uint8_t* desc, size_t len) {
    *this = ReportMap{};
    Parser p{*this};
    for (size_t at = 0; at < len;) {
        const uint8_t head = desc[at++];
        if (head == 0xFEu) { // long item: size, tag, data
            if (len - at < 2) return false;
            const size_t skip = 2u + desc[at];
            if (len - at < skip) return false;
            at += skip;
            continue;
        }
        Data d{};
        d.bytes = static_cast<uint8_t>((head & 3u) == 3u ? 4u : head & 3u);
        if (len - at < d.bytes) return false;
        for (uint32_t i = 0; i < d.bytes; ++i) d.v |= static_cast<uint32_t>(desc[at + i]) << (8u * i);
        at += d.bytes;
        const uint8_t type = (head >> 2) & 3u, tag = head >> 4;
        if (type == kMain ? !p.main(tag, d) : type == kGlobal ? !p.global(tag, d) : type == kLocal && !p.local(tag, d)) return false;
    }
    return !fields.failed() && !features.failed() && !usages.failed() &&
           !collections.failed() && !reports.failed() && !feature_reports.failed();
}

uint32_t ReportMap::usage_at(const ReportField& f, uint32_t n) const {
    for (uint32_t i = 0; i < f.ranges; ++i) {
        const UsageRange& r = usages[f.range_at + i];
        if (n <= r.max - r.min) return r.min + n;
        n -= r.max - r.min + 1u;
    }
    return f.array ? 0 : usages[f.range_at + f.ranges - 1u].max;
}

uint32_t ReportMap::application(const ReportField& f) const {
    uint32_t c = f.collection;
    while (collections[c].parent != c && collections[c].type != 1u) c = collections[c].parent;
    return collections[c].usage;
}

uint32_t ReportMap::report_bytes(uint8_t first) const {
    for (const ReportLen& r : reports) {
        if (!numbered || r.id == first) return (r.bits + 7u) / 8u + (numbered ? 1u : 0u);
    }
    return 0;
}

uint32_t ReportMap::feature_payload_bytes(uint8_t id) const {
    for (const ReportLen& r : feature_reports) {
        if (!numbered || r.id == id) return (r.bits + 7u) / 8u;
    }
    return 0;
}

bool field_value(const ReportField& f, uint32_t n, const uint8_t* data, size_t len, int32_t* out) {
    const uint64_t bit = f.bit + static_cast<uint64_t>(n) * f.size;
    if (n >= f.count || bit + f.size > static_cast<uint64_t>(len) * 8u) return false;
    uint64_t raw = 0;
    const size_t at = static_cast<size_t>(bit / 8u), end = static_cast<size_t>((bit + f.size + 7u) / 8u);
    for (size_t i = at; i < end; ++i) raw |= static_cast<uint64_t>(data[i]) << (8u * (i - at));
    const uint32_t drop = 32u - f.size;
    const uint32_t v = static_cast<uint32_t>(raw >> (bit & 7u)) << drop;
    *out = f.log_min < 0 ? static_cast<int32_t>(v) >> drop : static_cast<int32_t>(v >> drop);
    return true;
}

bool set_field_value(const ReportField& f, uint32_t n, uint8_t* data, size_t len, uint32_t val) {
    const uint64_t bit = f.bit + static_cast<uint64_t>(n) * f.size;
    if (n >= f.count || f.size == 0u || f.size > 32u || bit + f.size > static_cast<uint64_t>(len) * 8u) return false;
    for (uint32_t b = 0; b < f.size; ++b) {
        const uint64_t pos = bit + b;
        const size_t byte_i = static_cast<size_t>(pos / 8u);
        const uint8_t mask = static_cast<uint8_t>(1u << (pos & 7u));
        if ((val >> b) & 1u) data[byte_i] |= mask;
        else data[byte_i] &= static_cast<uint8_t>(~mask);
    }
    return true;
}

} // namespace hid
