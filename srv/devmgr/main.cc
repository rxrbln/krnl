// Dynamic bus-driven device manager and driver autospawn server (/dev/drivers)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Discovers driver/server ELFs from /boot and /ext2/drv, parses their embedded
// ".krnl.modinfo" ELF metadata sections, and dynamically matches them against
// live hardware enumerated under /dev/bus/{pci,isa,platform,cpu,acpi,usb}.

#include "abi/modinfo.h"
#include "abi/pci.h"
#include "common/klog.h"
#include "common/pci_client.h"
#include "common/read_all.h"
#include "common/ring_client.h"

namespace {

enum class BusKind : uint8_t {
    kPci,
    kPciClass,
    kUsb,
    kUsbClass,
    kAcpi,
    kIsa,
    kDt,
    kCpu,
};

constexpr uint16_t kWild = 0xFFFFu;

struct MatchRule {
    BusKind  kind = BusKind::kPci;
    uint16_t v0   = kWild;
    uint16_t v1   = kWild;
    uint16_t v2   = kWild;
    char     str[40]{};
};

struct ModInfo {
    char name[32]{};
    char role[16]{};
    uint32_t caps = abi::kCapServer;
    bool auto_bind = false;
    bool from_ext2 = false;
    bool is_drv = false; // standalone *-drv executable
    int32_t spawned_pid = -1;
    uint32_t rule_begin = 0;
    uint32_t rule_count = 0;
};

bool plain_name(const char* mod);

struct Report : usr::Vec<char> {
    Report& operator<<(const char* t) { append(t, usr::cstr_len(t)); return *this; }
    Report& operator<<(char c) { push(c); return *this; }
    Report& operator<<(uint32_t v) {
        char d[12];
        append(d, usr::append_uint(d, 0, v));
        return *this;
    }
};

void copy_str(char* dst, size_t cap, const char* src, size_t len) {
    if (cap == 0) return;
    if (len >= cap) len = cap - 1;
    for (size_t i = 0; i < len; ++i) dst[i] = src[i];
    dst[len] = '\0';
}

bool parse_hex_u16(const char* s, int digits, uint16_t& out) {
    uint16_t v = 0;
    for (int i = 0; i < digits; ++i) {
        const char c = s[i];
        uint16_t d = 0;
        if (c >= '0' && c <= '9') d = static_cast<uint16_t>(c - '0');
        else if (c >= 'a' && c <= 'f') d = static_cast<uint16_t>(10 + c - 'a');
        else if (c >= 'A' && c <= 'F') d = static_cast<uint16_t>(10 + c - 'A');
        else return false;
        v = static_cast<uint16_t>((v << 4) | d);
    }
    out = v;
    return true;
}

bool parse_hex_tok(const char* s, size_t len, uint16_t& out) {
    if (len == 1 && s[0] == '*') { out = kWild; return true; }
    if (len == 0 || len > 4) return false;
    return parse_hex_u16(s, static_cast<int>(len), out);
}

bool nothing(const usr::Vec<char>& t) {
    return t.empty() || usr::starts_with(t.data(), t.size(), "none");
}

bool contains_tok(const char* hay, size_t hlen, const char* needle) {
    const size_t n = usr::cstr_len(needle);
    if (n == 0 || n > hlen) return false;
    for (size_t i = 0; i + n <= hlen; ++i) {
        size_t j = 0;
        while (j < n && hay[i + j] == needle[j]) ++j;
        if (j == n) return true;
    }
    return false;
}

bool span_eq(const char* a, size_t alen, const char* b) {
    const size_t blen = usr::cstr_len(b);
    if (alen != blen) return false;
    for (size_t i = 0; i < alen; ++i) if (a[i] != b[i]) return false;
    return true;
}

int32_t g_io_shm_id = -1;
uintptr_t g_io_shm_va = 0;

bool ensure_io_shm(abi::IoRing& ring) {
    if (g_io_shm_id > 0 && g_io_shm_va != 0) return true;
    g_io_shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096, 0, 111));
    if (g_io_shm_id <= 0) return false;
    g_io_shm_va = usr::shm_map(ring, static_cast<uint32_t>(g_io_shm_id), 4096);
    if (g_io_shm_va == 0) {
        usr::shm_unmap(ring, static_cast<uint32_t>(g_io_shm_id));
        g_io_shm_id = -1;
        return false;
    }
    return true;
}

bool read_at(abi::IoRing& ring, int32_t fd, uint64_t off, uint8_t* dst, size_t len) {
    if (!ensure_io_shm(ring)) return false;
    const auto* sbuf = reinterpret_cast<const uint8_t*>(g_io_shm_va);
    size_t done = 0;
    while (done < len) {
        const size_t want = (len - done > 2048) ? 2048 : (len - done);
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd),
                                    0, static_cast<uint32_t>(want), 0, 114);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = static_cast<uint32_t>(g_io_shm_id);
        rd.offset = 0;
        rd.aux[1] = off + done;
        int32_t n = abi::kErrAgain;
        while (n == abi::kErrAgain) n = usr::ring_call(ring, rd);
        if (n <= 0) return false;
        const size_t got = (static_cast<size_t>(n) <= want) ? static_cast<size_t>(n) : want;
        for (size_t i = 0; i < got; ++i) dst[done + i] = sbuf[i];
        done += got;
    }
    return true;
}

// Read only the ELF header, section headers, .shstrtab, and .krnl.modinfo from an ELF file.
bool read_modinfo_from_file(abi::IoRing& ring, const char* path, usr::Vec<char>& out) {
    out.clear();
    int32_t fd = abi::kErrAgain;
    while (fd == abi::kErrAgain) fd = usr::p9_open(ring, path, abi::kOpenRead);
    if (fd < 0) return false;

    uint8_t ehdr[64]{};
    bool ok = read_at(ring, fd, 0, ehdr, sizeof(ehdr));
    if (ok && usr::starts_with(ehdr, "\x7F" "ELF")) {
        const uint8_t cls = ehdr[4];
        const bool be = (ehdr[5] == 2);
        auto rd16 = [be](const uint8_t* p) -> uint16_t {
            return be ? static_cast<uint16_t>((uint16_t(p[0]) << 8) | p[1])
                      : static_cast<uint16_t>(p[0] | (uint16_t(p[1]) << 8));
        };
        auto rd32 = [be](const uint8_t* p) -> uint32_t {
            return be ? ((uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3])
                      : (uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24));
        };
        auto rd64 = [&](const uint8_t* p) -> uint64_t {
            const uint64_t a = rd32(p), b = rd32(p + 4);
            return be ? ((a << 32) | b) : (a | (b << 32));
        };
        const uint64_t shoff     = (cls == 2) ? rd64(ehdr + 40) : rd32(ehdr + 32);
        const uint16_t shentsize = (cls == 2) ? rd16(ehdr + 58) : rd16(ehdr + 46);
        const uint16_t shnum     = (cls == 2) ? rd16(ehdr + 60) : rd16(ehdr + 48);
        const uint16_t shstrndx  = (cls == 2) ? rd16(ehdr + 62) : rd16(ehdr + 50);

        if ((cls == 1 || cls == 2) && (ehdr[5] == 1 || ehdr[5] == 2) &&
            shoff != 0 && shnum > 0 && shnum <= 256 && shstrndx < shnum &&
            shentsize >= (cls == 2 ? 64u : 40u) && shentsize <= 128u) {
            const size_t sht_bytes = size_t(shnum) * shentsize;
            usr::Vec<uint8_t> sht;
            if (sht.resize(sht_bytes) && read_at(ring, fd, shoff, sht.data(), sht_bytes)) {
                const uint8_t* str_sh = sht.data() + size_t(shstrndx) * shentsize;
                const uint64_t str_off = (cls == 2) ? rd64(str_sh + 24) : rd32(str_sh + 16);
                const uint64_t str_sz  = (cls == 2) ? rd64(str_sh + 32) : rd32(str_sh + 20);
                usr::Vec<uint8_t> shstr;
                if (str_sz > 0 && str_sz <= 65536u && shstr.resize(static_cast<size_t>(str_sz)) &&
                    read_at(ring, fd, str_off, shstr.data(), static_cast<size_t>(str_sz))) {
                    for (uint16_t i = 0; i < shnum; ++i) {
                        const uint8_t* sh = sht.data() + size_t(i) * shentsize;
                        const uint32_t noff = rd32(sh);
                        if (noff >= str_sz || str_sz - noff < 14u) continue;
                        const char* nm = reinterpret_cast<const char*>(shstr.data() + noff);
                        if (!usr::str_eq(nm, ".krnl.modinfo")) continue;
                        const uint64_t moff = (cls == 2) ? rd64(sh + 24) : rd32(sh + 16);
                        const uint64_t msz  = (cls == 2) ? rd64(sh + 32) : rd32(sh + 20);
                        if (msz > 0 && msz <= 16384u && out.resize(static_cast<size_t>(msz))) {
                            if (!read_at(ring, fd, moff, reinterpret_cast<uint8_t*>(out.data()),
                                         static_cast<size_t>(msz))) {
                                out.clear();
                            }
                        }
                        break;
                    }
                }
            }
        }
    }
    usr::close(ring, fd);
    return !out.empty();
}

void parse_modinfo(const char* data, size_t len, const char* fallback_name, bool from_ext2,
                   ModInfo& m, usr::Vec<MatchRule>& rules) {
    copy_str(m.name, sizeof(m.name), fallback_name, usr::cstr_len(fallback_name));
    m.from_ext2 = from_ext2;
    m.caps = abi::kCapServer;
    m.auto_bind = false;
    m.rule_begin = static_cast<uint32_t>(rules.size());
    m.rule_count = 0;

    size_t pos = 0;
    while (pos < len) {
        while (pos < len && data[pos] == '\0') ++pos;
        if (pos >= len) break;
        const char* entry = data + pos;
        size_t elen = 0;
        while (pos + elen < len && entry[elen] != '\0') ++elen;
        pos += elen;

        size_t eq = 0;
        while (eq < elen && entry[eq] != '=') ++eq;
        if (eq == 0 || eq + 1 >= elen) continue;
        const char* key = entry;
        const char* val = entry + eq + 1;
        const size_t vlen = elen - eq - 1;

        if (usr::str_eq(key, eq, "name")) {
            if (vlen >= sizeof(m.name)) m.name[0] = '\0';
            else {
                copy_str(m.name, sizeof(m.name), val, vlen);
                if (!plain_name(m.name)) m.name[0] = '\0';
            }
        } else if (usr::str_eq(key, eq, "role")) {
            copy_str(m.role, sizeof(m.role), val, vlen);
        } else if (usr::str_eq(key, eq, "auto")) {
            m.auto_bind = (vlen >= 1 && val[0] == '1');
        } else if (usr::str_eq(key, eq, "caps")) {
            m.caps = 0;
            size_t p = 0;
            while (p < vlen) {
                size_t q = p;
                while (q < vlen && val[q] != ',') ++q;
                if (usr::str_eq(val + p, q - p, "server")) m.caps |= abi::kCapServer;
                else if (usr::str_eq(val + p, q - p, "hwmon")) m.caps |= abi::kCapHwmon;
                else if (usr::str_eq(val + p, q - p, "super")) m.caps |= abi::kCapSuper;
                else if (usr::str_eq(val + p, q - p, "hwctl")) m.caps |= abi::kCapHwCtl;
                p = (q < vlen) ? (q + 1) : vlen;
            }
            if (m.caps == 0) m.caps = abi::kCapServer;
        } else if (usr::str_eq(key, eq, "pci") || usr::str_eq(key, eq, "pci_class") ||
                   usr::str_eq(key, eq, "usb")) {
            size_t col = 0;
            while (col < vlen && val[col] != ':') ++col;
            uint16_t a = kWild, b = kWild;
            if (col < vlen && parse_hex_tok(val, col, a) &&
                parse_hex_tok(val + col + 1, vlen - col - 1, b)) {
                MatchRule r{};
                r.kind = usr::str_eq(key, eq, "pci") ? BusKind::kPci
                       : usr::str_eq(key, eq, "pci_class") ? BusKind::kPciClass
                       : BusKind::kUsb;
                r.v0 = a;
                r.v1 = b;
                rules.push(r);
            }
        } else if (usr::str_eq(key, eq, "usb_class")) {
            size_t c1 = 0;
            while (c1 < vlen && val[c1] != ':') ++c1;
            size_t c2 = (c1 < vlen) ? (c1 + 1) : vlen;
            while (c2 < vlen && val[c2] != ':') ++c2;
            uint16_t a = kWild, b = kWild, c = kWild;
            if (c1 < vlen && c2 < vlen &&
                parse_hex_tok(val, c1, a) &&
                parse_hex_tok(val + c1 + 1, c2 - c1 - 1, b) &&
                parse_hex_tok(val + c2 + 1, vlen - c2 - 1, c)) {
                MatchRule r{};
                r.kind = BusKind::kUsbClass;
                r.v0 = a; r.v1 = b; r.v2 = c;
                rules.push(r);
            }
        } else if (usr::str_eq(key, eq, "acpi") || usr::str_eq(key, eq, "isa") ||
                   usr::str_eq(key, eq, "dt") || usr::str_eq(key, eq, "cpu")) {
            MatchRule r{};
            r.kind = usr::str_eq(key, eq, "acpi") ? BusKind::kAcpi
                   : usr::str_eq(key, eq, "isa")  ? BusKind::kIsa
                   : usr::str_eq(key, eq, "dt")   ? BusKind::kDt
                                                  : BusKind::kCpu;
            copy_str(r.str, sizeof(r.str), val, vlen);
            rules.push(r);
        }
    }

    if (!plain_name(m.name)) {
        (void)rules.resize(m.rule_begin);
        m.rule_count = 0;
        return;
    }
    m.rule_count = static_cast<uint32_t>(rules.size()) - m.rule_begin;
    const size_t nlen = usr::cstr_len(m.name);
    m.is_drv = (nlen >= 4 && usr::str_eq(m.name + nlen - 4, 4, "-drv"));
}

struct Registry {
    usr::Vec<ModInfo> mods;
    usr::Vec<MatchRule> rules;
    bool scanned_boot = false;
    bool scanned_ext2 = false;

    ModInfo* find_by_name(const char* name) {
        for (size_t i = 0; i < mods.size(); ++i) {
            if (usr::str_eq(mods[i].name, name)) return &mods[i];
        }
        return nullptr;
    }

    void scan_dir(abi::IoRing& ring, const char* dir, bool from_ext2) {
        usr::Vec<char> listing;
        if (!usr::read_all(ring, dir, listing) || listing.empty()) return;
        const char* p = listing.data();
        const char* const end = p + listing.size();
        while (p < end) {
            while (p < end && (*p == '\0' || *p == ' ' || *p == '\n' || *p == '\r' || *p == '\t')) ++p;
            if (p >= end) break;
            const char* tok = p;
            while (p < end && *p != '\0' && *p != ' ' && *p != '\n' && *p != '\r' && *p != '\t') ++p;
            const size_t tlen = static_cast<size_t>(p - tok);
            if (tlen == 0 || tlen >= 32 || tok[tlen - 1] == '/') continue;

            char fname[32]{};
            copy_str(fname, sizeof(fname), tok, tlen);
            if (find_by_name(fname)) continue;

            char path[64]{};
            size_t pl = usr::append_str(path, 0, dir);
            path[pl++] = '/';
            pl = usr::append_str(path, pl, fname);
            path[pl] = '\0';

            usr::Vec<char> raw;
            if (!read_modinfo_from_file(ring, path, raw)) continue;

            ModInfo m{};
            parse_modinfo(raw.data(), raw.size(), fname, from_ext2, m, rules);
            if (m.rule_count == 0 || find_by_name(m.name)) continue;
            mods.push(m);
        }
        if (from_ext2) scanned_ext2 = true;
        else scanned_boot = true;
    }

    void ensure_loaded(abi::IoRing& ring) {
        if (!scanned_boot) scan_dir(ring, "/boot", false);
        if (!scanned_ext2) {
            scan_dir(ring, "/ext2/drv", true);
            if (!scanned_ext2) scan_dir(ring, "/drv", true);
        }
    }

    // Score a module against a PCI device: 4 = exact vend:dev, 3 = vend:*, 2 = cls:sub, 1 = cls:*, 0 = none.
    int pci_score(const ModInfo& m, uint16_t vend, uint16_t dev, uint8_t cls, uint8_t sub) const {
        int best = 0;
        for (uint32_t i = 0; i < m.rule_count; ++i) {
            const MatchRule& r = rules[m.rule_begin + i];
            if (r.kind == BusKind::kPci && r.v0 == vend) {
                if (r.v1 == dev && best < 4) best = 4;
                else if (r.v1 == kWild && best < 3) best = 3;
            } else if (r.kind == BusKind::kPciClass && r.v0 == cls) {
                if (r.v1 == sub && best < 2) best = 2;
                else if (r.v1 == kWild && best < 1) best = 1;
            }
        }
        return best;
    }

    ModInfo* match_pci(uint16_t vend, uint16_t dev, uint8_t cls, uint8_t sub,
                       bool only_standalone = false, const char* want_role = nullptr) {
        ModInfo* best_mod = nullptr;
        int best_sc = 0;
        for (size_t i = 0; i < mods.size(); ++i) {
            ModInfo& m = mods[i];
            if (only_standalone && !m.is_drv) continue;
            if (want_role && !usr::str_eq(m.role, want_role)) continue;
            const int sc = pci_score(m, vend, dev, cls, sub);
            if (sc > best_sc || (sc == best_sc && sc > 0 && best_mod && !only_standalone && !m.is_drv && best_mod->is_drv)) {
                best_sc = sc;
                best_mod = &m;
            }
        }
        return best_mod;
    }

    ModInfo* match_str(BusKind kind, const char* id, size_t id_len) {
        ModInfo* wild = nullptr;
        for (size_t i = 0; i < mods.size(); ++i) {
            for (uint32_t j = 0; j < mods[i].rule_count; ++j) {
                const MatchRule& r = rules[mods[i].rule_begin + j];
                if (r.kind != kind) continue;
                if (r.str[0] == '*' && r.str[1] == '\0') {
                    if (!wild) wild = &mods[i];
                } else if (span_eq(id, id_len, r.str)) {
                    return &mods[i];
                }
            }
        }
        return wild;
    }
};

int32_t find_driver_pid(abi::IoRing& ring, const char* name) {
    usr::Vec<char> buf;
    if (!usr::read_all(ring, "/proc/ps", buf)) return -1;
    const auto n = static_cast<int32_t>(buf.size()) - 1;
    int32_t found = -1;
    for (int32_t i = 0; i < n; ++i) {
        if (buf[i] != '#') continue;
        ++i;
        int32_t id = 0;
        while (i < n && buf[i] >= '0' && buf[i] <= '9') id = id * 10 + (buf[i++] - '0');
        while (i < n && buf[i] == ' ') ++i;
        size_t j = 0;
        while (name[j] != '\0' && i + static_cast<int32_t>(j) < n &&
               buf[i + static_cast<int32_t>(j)] == name[j]) {
            ++j;
        }
        if (name[j] == '\0' && i + static_cast<int32_t>(j) < n &&
            buf[i + static_cast<int32_t>(j)] == ' ') {
            const char st = (i + static_cast<int32_t>(j) + 1 < n) ? buf[i + static_cast<int32_t>(j) + 1] : 'Z';
            if (st != 'Z') found = id;
        }
    }
    return found;
}

bool driver_pid_alive(abi::IoRing& ring, int32_t pid, const char* name) {
    if (pid <= 0 || !name || !name[0]) return false;
    usr::Vec<char> buf;
    if (!usr::read_all(ring, "/proc/ps", buf)) return false;
    const auto n = static_cast<int32_t>(buf.size()) - 1;
    for (int32_t i = 0; i < n; ++i) {
        if (buf[i] != '#') continue;
        ++i;
        int32_t id = 0;
        while (i < n && buf[i] >= '0' && buf[i] <= '9') id = id * 10 + (buf[i++] - '0');
        if (id != pid) continue;
        while (i < n && buf[i] == ' ') ++i;
        size_t j = 0;
        while (name[j] != '\0' && i + static_cast<int32_t>(j) < n &&
               buf[i + static_cast<int32_t>(j)] == name[j]) {
            ++j;
        }
        if (name[j] == '\0' && i + static_cast<int32_t>(j) < n &&
            buf[i + static_cast<int32_t>(j)] == ' ') {
            const char st = (i + static_cast<int32_t>(j) + 1 < n) ? buf[i + static_cast<int32_t>(j) + 1] : 'Z';
            if (st != 'Z') return true;
        }
    }
    return false;
}

void kill_and_reap(abi::IoRing& ring, int32_t pid) {
    if (pid <= 0) return;
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKill, static_cast<uint32_t>(pid), 0, 0, 0, 112));
    const auto wait = usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, 0, 113);
    while (usr::ring_call(ring, wait) == abi::kErrAgain) {}
}

int32_t resume_driver(abi::IoRing& ring, int32_t pid) {
    return usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, static_cast<uint32_t>(pid), 0, 0, abi::kSigCont, 114));
}

void scan_smbus(abi::IoRing& ring) {
    const int32_t fd = usr::p9_open(ring, "/dev/i2c/ctl", abi::kOpenWrite);
    if (fd < 0) return;
    (void)usr::write(ring, fd, "scan", 4);
    usr::close(ring, fd);
}

int32_t bind_or_reap(abi::IoRing& ring, const char* bdf, const char* drv, int32_t pid) {
    const int32_t rc = usr::pci_bind(ring, bdf, drv, static_cast<uint32_t>(pid));
    if (rc >= 0 && resume_driver(ring, pid) == abi::kErrOk) return pid;
    kill_and_reap(ring, pid);
    return rc < 0 ? rc : abi::kErrPerm;
}

// The binary of mod in /ext2/drv or /drv, if there is one
bool find_drv_file(abi::IoRing& ring, const char* mod, char (&path)[64], abi::StatInfo& st) {
    if (!plain_name(mod)) return false;
    static constexpr const char* kDirs[2] = {"/ext2/drv/", "/drv/"};
    for (const char* dir : kDirs) {
        size_t p = usr::append_str(path, 0, dir);
        p = usr::append_str(path, p, mod);
        path[p] = '\0';
        abi::Sqe ssq = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path),
                                     static_cast<uint32_t>(p), 0, 110);
        ssq.aux[0] = reinterpret_cast<uintptr_t>(&st);
        int32_t sr = abi::kErrAgain;
        while (sr == abi::kErrAgain) sr = usr::ring_call(ring, ssq);
        if (sr == 0 && st.kind == 1 && st.size >= 52 && st.size <= 0xFFFFF000ULL) return true;
    }
    return false;
}

size_t load_drv_elf_from_ext2(abi::IoRing& ring, const char* mod, uint64_t* out_va, size_t* out_map_len) {
    *out_va = 0;
    *out_map_len = 0;
    char path[64]{};
    abi::StatInfo st{};
    if (!find_drv_file(ring, mod, path, st)) return 0;

    const size_t file_size = static_cast<size_t>(st.size);
    const size_t map_len = (file_size + 4095u) & ~size_t(4095u);
    uint64_t mapped_va = 0;
    abi::Sqe msq = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(map_len),
                                 abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 110);
    msq.aux[0] = reinterpret_cast<uintptr_t>(&mapped_va);
    if (usr::ring_call(ring, msq) != 0 || mapped_va == 0) return 0;

    int32_t fd = abi::kErrAgain;
    while (fd == abi::kErrAgain) fd = usr::p9_open(ring, path, abi::kOpenRead);
    if (fd < 0) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, mapped_va, static_cast<uint32_t>(map_len), 0, 116));
        return 0;
    }

    auto* elf_buf = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(mapped_va));
    const bool ok = read_at(ring, fd, 0, elf_buf, file_size) && usr::starts_with(elf_buf, "\x7F" "ELF");
    usr::close(ring, fd);
    if (!ok) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, mapped_va, static_cast<uint32_t>(map_len), 0, 116));
        return 0;
    }
    *out_va = mapped_va;
    *out_map_len = map_len;
    return file_size;
}

// override_for: the client with kCapSuper that asked for this start, 0 for devmgr's own
int32_t spawn_driver_proc(abi::IoRing& ring, const char* bdf_str, const char* mod, bool as_srv, uint32_t smode,
                          uint32_t caps = abi::kCapServer, uint32_t override_for = 0) {
    if (!plain_name(mod)) return abi::kErrPerm;
    char args[16]{};
    if (bdf_str) {
        args[0] = 'p'; args[1] = 'c'; args[2] = 'i'; args[3] = '=';
        for (size_t k = 0; k < 7; ++k) args[4 + k] = bdf_str[k];
    }

    uint64_t elf_va = 0;
    size_t elf_map_len = 0;
    abi::Sqe sp{};
    if (as_srv) {
        // Privilege caps or a bound device (its BARs and DMA): the boot module, unless a kCapSuper writer asked
        const bool privileged = (caps & abi::kPrivilegeCaps) != 0 || bdf_str != nullptr;
        char path[64]{};
        abi::StatInfo st{};
        const bool have_file = privileged && find_drv_file(ring, mod, path, st);
        const size_t elf_len = !privileged || override_for ? load_drv_elf_from_ext2(ring, mod, &elf_va, &elf_map_len) : 0;
        if (elf_len > 0 && privileged)
            usr::KlogLine(ring).s("[devmgr] override: ").s(mod).s(" from ").s(path).s(" for #").u(override_for);
        else if (have_file && !override_for)
            usr::KlogLine(ring).s("[devmgr] ").s(mod).s(" is privileged: the boot module, not ").s(path);
        if (elf_len > 0) {
            sp = usr::make_sqe(abi::OpCode::kSpawn, caps,
                               static_cast<uintptr_t>(elf_va),
                               static_cast<uint32_t>(elf_len),
                               abi::kSpawnServer | abi::kSpawnElfBuf, 108);
        } else {
            sp = usr::make_sqe(abi::OpCode::kSpawn, caps,
                               reinterpret_cast<uintptr_t>(mod),
                               static_cast<uint32_t>(usr::cstr_len(mod)),
                               abi::kSpawnServer, 108);
        }
    } else {
        sp = usr::make_sqe(abi::OpCode::kSpawn, 0,
                           reinterpret_cast<uintptr_t>(mod),
                           static_cast<uint32_t>(usr::cstr_len(mod)),
                           (smode & 0xFFu) | abi::kSpawnNoCaps, 108);
    }
    sp.op_flags |= abi::kSpawnStopped;
    if (bdf_str) {
        sp.aux[0] = reinterpret_cast<uintptr_t>(args);
        sp.aux[1] = 11;
    }
    const int32_t rc = usr::ring_call(ring, sp);
    if (elf_va != 0 && elf_map_len != 0) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, elf_va, static_cast<uint32_t>(elf_map_len), 0, 116));
    }
    return rc;
}

bool read_attr(abi::IoRing& ring, const char* dir, const char* dev, const char* attr, char* out, size_t cap) {
    char path[96]{};
    size_t p = usr::append_str(path, 0, dir);
    path[p++] = '/';
    p = usr::append_str(path, p, dev);
    path[p++] = '/';
    p = usr::append_str(path, p, attr);
    path[p] = '\0';
    usr::Vec<char> v;
    if (!usr::read_all(ring, path, v) || v.empty()) return false;
    size_t n = v.size();
    while (n > 0 && (v[n - 1] == '\0' || v[n - 1] == '\n' || v[n - 1] == '\r' || v[n - 1] == ' ')) --n;
    copy_str(out, cap, v.data(), n);
    return n > 0;
}

template <class F>
void each_dir_entry(abi::IoRing& ring, const char* dir, F&& fn) {
    usr::Vec<char> listing;
    if (!usr::read_all(ring, dir, listing) || listing.empty()) return;
    // Dynamic /dev/bus directory listings are NUL-separated; bootfs listings
    // may use whitespace. Accept both.
    const char* p = listing.data();
    const char* const end = p + listing.size();
    while (p < end) {
        while (p < end && (*p == '\0' || *p == ' ' || *p == '\n' || *p == '\r' || *p == '\t')) ++p;
        if (p >= end) break;
        const char* tok = p;
        while (p < end && *p != '\0' && *p != ' ' && *p != '\n' && *p != '\r' && *p != '\t') ++p;
        size_t len = static_cast<size_t>(p - tok);
        if (len > 0 && tok[len - 1] == '/') --len;
        if (len == 0 || len >= 48) continue;
        char name[48]{};
        copy_str(name, sizeof(name), tok, len);
        fn(name, len);
    }
}

void append_cpu_report(abi::IoRing& ring, Registry& reg, Report& report) {
    char vend[32]{};
    if (!read_attr(ring, "/dev/cpu", "cpu0", "vendor", vend, sizeof(vend))) return;
    const size_t vlen = usr::cstr_len(vend);

    for (size_t i = 0; i < reg.mods.size(); ++i) {
        ModInfo& m = reg.mods[i];
        bool matched = false;
        for (uint32_t j = 0; j < m.rule_count; ++j) {
            const MatchRule& r = reg.rules[m.rule_begin + j];
            if (r.kind == BusKind::kCpu && span_eq(vend, vlen, r.str)) {
                matched = true;
                break;
            }
        }
        if (!matched) continue;
        if (m.auto_bind && m.spawned_pid <= 0) {
            m.spawned_pid = find_driver_pid(ring, m.name);
            if (m.spawned_pid <= 0) {
                m.spawned_pid = spawn_driver_proc(ring, "00:00.0", m.name, true, 0, m.caps);
                if (m.spawned_pid > 0) (void)resume_driver(ring, m.spawned_pid);
            }
        }
        report << "cpu " << vend << " drv=" << m.name;
        if (m.spawned_pid > 0) report << " pid=" << static_cast<uint32_t>(m.spawned_pid);
        report << " role=" << (m.role[0] ? m.role : "cpu")
               << (m.spawned_pid > 0 ? " state=bound\n" : " state=avail\n");
    }
}

void append_isa_report(abi::IoRing& ring, Registry& reg, Report& report) {
    each_dir_entry(ring, "/dev/bus/isa", [&](const char* dev, size_t) {
        char id[24]{}, name[40]{};
        const bool has_id = read_attr(ring, "/dev/bus/isa", dev, "id", id, sizeof(id)) && !usr::str_eq(id, "none");
        if (!read_attr(ring, "/dev/bus/isa", dev, "name", name, sizeof(name))) copy_str(name, sizeof(name), "isa-dev", 7);
        ModInfo* m = has_id ? reg.match_str(BusKind::kIsa, id, usr::cstr_len(id)) : nullptr;
        int32_t pid = m ? find_driver_pid(ring, m->name) : -1;
        if (m && pid <= 0 && m->auto_bind) {
            pid = spawn_driver_proc(ring, nullptr, m->name, true, 0, m->caps);
            if (pid > 0 && resume_driver(ring, pid) != abi::kErrOk) {
                kill_and_reap(ring, pid);
                pid = -1;
            }
        }

        report << dev << ' ' << name;
        if (has_id) report << " id=" << id;
        report << " drv=" << (m ? m->name : "none");
        if (pid > 0) report << " pid=" << static_cast<uint32_t>(pid);
        report << " role=" << (m && m->role[0] ? m->role : "isa")
               << " state=" << (pid > 0 ? "bound" : m ? "avail" : "unmatched") << '\n';
    });
}

void append_platform_report(abi::IoRing& ring, Registry& reg, Report& report) {
    each_dir_entry(ring, "/dev/bus/platform", [&](const char* dev, size_t) {
        char compat[48]{};
        if (!read_attr(ring, "/dev/bus/platform", dev, "compatible", compat, sizeof(compat)) ||
            usr::str_eq(compat, "-")) return;
        ModInfo* m = reg.match_str(BusKind::kDt, compat, usr::cstr_len(compat));
        int32_t pid = m ? find_driver_pid(ring, m->name) : -1;
        const bool sensors = m && usr::str_eq(m->role, "hwmon") && m->spawned_pid <= 0; // once
        if (m && pid <= 0 && m->auto_bind && (sensors || usr::str_eq(m->role, "i2c") || usr::str_eq(m->role, "spi"))) {
            pid = spawn_driver_proc(ring, nullptr, m->name, true, 0, m->caps);
            m->spawned_pid = pid;
            if (pid > 0 && resume_driver(ring, pid) != abi::kErrOk) {
                kill_and_reap(ring, pid);
                pid = -1;
            }
        }

        report << dev << ' ' << compat << " drv=" << (m ? m->name : "none");
        if (pid > 0) report << " pid=" << static_cast<uint32_t>(pid);
        report << " role=" << (m && m->role[0] ? m->role : "platform")
               << " state=" << (pid > 0 ? "bound" : m ? "avail" : "unmatched") << '\n';
    });
}

void spawn_acpi_drivers(abi::IoRing& ring, Registry& reg, Report& acpi) {
    if (!acpi.empty()) return;
    usr::Vec<char> devices;
    if (!usr::read_all(ring, "/dev/acpi/devices", devices) || nothing(devices)) return;
    reg.ensure_loaded(ring);

    for (size_t i = 0; i < reg.mods.size(); ++i) {
        ModInfo& m = reg.mods[i];
        const char* matched_id = nullptr;
        for (uint32_t j = 0; j < m.rule_count; ++j) {
            const MatchRule& r = reg.rules[m.rule_begin + j];
            if (r.kind != BusKind::kAcpi) continue;
            if (r.str[0] == '*' && r.str[1] == '\0') {
                matched_id = "platform";
                break;
            }
            if (contains_tok(devices.data(), devices.size(), r.str)) {
                matched_id = r.str;
                break;
            }
        }
        if (!matched_id) continue;

        int32_t pid = find_driver_pid(ring, m.name);
        if (pid > 0) {
            if (usr::str_eq(m.role, "i2c")) scan_smbus(ring);
        } else if (m.auto_bind) {
            pid = spawn_driver_proc(ring, nullptr, m.name, true, 0, m.caps);
            if (pid > 0) (void)resume_driver(ring, pid);
        }
        if (pid > 0) m.spawned_pid = pid;

        acpi << "acpi " << matched_id << " drv=" << m.name;
        if (pid > 0) acpi << " pid=" << static_cast<uint32_t>(pid);
        acpi << " role=" << (m.role[0] ? m.role : "acpi")
             << (pid > 0 ? " state=bound\n" : " state=avail\n");
    }
}

void scan_and_bind(abi::IoRing& ring, Registry& reg, Report& report, const Report& acpi) {
    reg.ensure_loaded(ring);
    report.clear();

    each_dir_entry(ring, "/dev/bus/pci", [&](const char* bdf, size_t bdf_len) {
        if (bdf_len != 7) return;
        char sv[12]{}, sd[12]{}, sc[12]{}, ss[12]{}, sen[8]{}, sdrv[32]{};
        if (!read_attr(ring, "/dev/bus/pci", bdf, "vendor", sv, sizeof(sv)) ||
            !read_attr(ring, "/dev/bus/pci", bdf, "device", sd, sizeof(sd))) return;
        read_attr(ring, "/dev/bus/pci", bdf, "class", sc, sizeof(sc));
        read_attr(ring, "/dev/bus/pci", bdf, "subclass", ss, sizeof(ss));
        read_attr(ring, "/dev/bus/pci", bdf, "enabled", sen, sizeof(sen));
        read_attr(ring, "/dev/bus/pci", bdf, "driver", sdrv, sizeof(sdrv));

        uint16_t vend = 0, dev = 0, cls16 = 0, sub16 = 0;
        const char* vp = usr::starts_with(sv, "0x") ? (sv + 2) : sv;
        const char* dp = usr::starts_with(sd, "0x") ? (sd + 2) : sd;
        const char* cp = usr::starts_with(sc, "0x") ? (sc + 2) : sc;
        const char* sp = usr::starts_with(ss, "0x") ? (ss + 2) : ss;
        if (!parse_hex_u16(vp, 4, vend) || !parse_hex_u16(dp, 4, dev)) return;
        parse_hex_u16(cp, 2, cls16);
        parse_hex_u16(sp, 2, sub16);

        const uint8_t cls = static_cast<uint8_t>(cls16);
        const uint8_t sub = static_cast<uint8_t>(sub16);
        const bool off = (sen[0] == '0' && sen[1] == '\0');
        ModInfo* m = reg.match_pci(vend, dev, cls, sub, false);
        // Only wake explicitly matched I2C controllers. Host bridge temperature
        // providers use PCI configuration space and need no decoded BAR.
        if (off && m) {
            const bool monitor = cls == abi::kPciClassBridge && sub == 0 && usr::str_eq(m->role, "hwmon");
            if (!m->auto_bind || (!monitor && !usr::str_eq(m->role, "i2c")) || reg.pci_score(*m, vend, dev, cls, sub) != 4) m = nullptr;
        }

        // A server may drive the device itself, though there is also a driver of its own for it.
        const bool taken = sdrv[0] && !usr::str_eq(sdrv, "none") && !(m && usr::str_eq(sdrv, m->name));
        const char* drv_name = taken ? sdrv : m ? m->name : "none";
        bool bound = taken || (m && usr::str_eq(sdrv, m->name));
        int32_t drv_pid = taken ? find_driver_pid(ring, sdrv) : -1;
        if (m && !taken && (bound || m->auto_bind)) {
            // Only reuse a PID we spawned ourselves; never bind PCI ownership to an arbitrary
            // process in /proc/ps whose name happens to match m->name.
            drv_pid = driver_pid_alive(ring, m->spawned_pid, m->name) ? m->spawned_pid : -1;
            bool spawned = false;
            if (!bound && drv_pid <= 0 && m->auto_bind && (m->is_drv || usr::str_eq(m->role, "i2c"))) {
                spawned = true;
                drv_pid = spawn_driver_proc(ring, bdf, m->name, true, 0, m->caps);
                if (drv_pid > 0) m->spawned_pid = drv_pid;
            }
            if (!bound && usr::str_eq(sdrv, "none")) {
                if (usr::str_eq(m->role, "hwmon")) {
                    bound = (drv_pid > 0);
                } else {
                    bound = usr::pci_bind(ring, bdf, m->name, drv_pid > 0 ? static_cast<uint32_t>(drv_pid) : 0u) > 0;
                    if (bound && !spawned && usr::str_eq(m->role, "i2c")) scan_smbus(ring);
                    if (!bound && spawned) {
                        kill_and_reap(ring, drv_pid);
                        if (m->spawned_pid == drv_pid) m->spawned_pid = 0;
                        drv_pid = -1;
                    }
                }
            }
            if (spawned && drv_pid > 0) (void)resume_driver(ring, drv_pid);
        }

        report << bdf << ' ' << abi::pci_device_name(vend, dev, cls, sub);
        if (off && !bound) {
            report << " enabled=0\n";
            return;
        }
        report << " drv=" << drv_name;
        if (drv_pid > 0) report << " pid=" << static_cast<uint32_t>(drv_pid);
        report << " role=" << (m && m->role[0] ? m->role : "other")
               << " state=" << (bound ? "bound" : m ? "avail" : "unmatched") << '\n';
    });

    append_cpu_report(ring, reg, report);
    report.append(acpi.data(), acpi.size());
    append_isa_report(ring, reg, report);
    append_platform_report(ring, reg, report);
    if (report.empty()) report << "none\n";
}

// Whether a writer may start a driver of manifest m: kCapSuper starts anything, root administration a driver whose
// privilege caps it holds itself; role caps come from the manifest
bool may_start(const ModInfo* m, uint32_t writer_caps, bool root) {
    if (writer_caps & abi::kCapSuper) return true;
    return root && m && (m->caps & abi::kPrivilegeCaps & ~writer_caps) == 0;
}

// A module name of a request names a file in the driver directories, never a path
bool plain_name(const char* mod) {
    if (mod[0] == '\0' || mod[0] == '.') return false;
    for (const char* c = mod; *c; ++c)
        if (*c == '/') return false;
    return true;
}

int32_t autospawn_by_role(abi::IoRing& ring, Registry& reg, const char* want_role, uint32_t writer_caps, uint32_t override_for) {
    reg.ensure_loaded(ring);
    char role[16]{};
    size_t rlen = 0;
    while (want_role[rlen] && want_role[rlen] != ' ' && want_role[rlen] != '\n' && rlen + 1 < sizeof(role)) {
        role[rlen] = want_role[rlen];
        ++rlen;
    }
    role[rlen] = '\0';

    int32_t result = -1;
    each_dir_entry(ring, "/dev/bus/pci", [&](const char* bdf, size_t bdf_len) {
        if (result > 0 || result == abi::kErrPerm || bdf_len != 7) return;
        char sv[12]{}, sd[12]{}, sc[12]{}, ss[12]{}, sdrv[32]{};
        if (!read_attr(ring, "/dev/bus/pci", bdf, "vendor", sv, sizeof(sv)) ||
            !read_attr(ring, "/dev/bus/pci", bdf, "device", sd, sizeof(sd))) return;
        read_attr(ring, "/dev/bus/pci", bdf, "class", sc, sizeof(sc));
        read_attr(ring, "/dev/bus/pci", bdf, "subclass", ss, sizeof(ss));
        read_attr(ring, "/dev/bus/pci", bdf, "driver", sdrv, sizeof(sdrv));
        if (!usr::str_eq(sdrv, "none")) return;

        uint16_t vend = 0, dev = 0, cls16 = 0, sub16 = 0;
        const char* vp = usr::starts_with(sv, "0x") ? (sv + 2) : sv;
        const char* dp = usr::starts_with(sd, "0x") ? (sd + 2) : sd;
        const char* cp = usr::starts_with(sc, "0x") ? (sc + 2) : sc;
        const char* sp = usr::starts_with(ss, "0x") ? (ss + 2) : ss;
        if (!parse_hex_u16(vp, 4, vend) || !parse_hex_u16(dp, 4, dev)) return;
        parse_hex_u16(cp, 2, cls16);
        parse_hex_u16(sp, 2, sub16);

        ModInfo* m = reg.match_pci(vend, dev, static_cast<uint8_t>(cls16), static_cast<uint8_t>(sub16), true, role);
        if (!m) return;
        if (!may_start(m, writer_caps, true)) {
            result = abi::kErrPerm;
            return;
        }
        const int32_t pid = spawn_driver_proc(ring, bdf, m->name, true, 0, m->caps, override_for);
        if (pid > 0) {
            result = bind_or_reap(ring, bdf, m->name, pid);
            if (result > 0) m->spawned_pid = result;
        }
    });
    return result;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    Registry reg{};
    Report report, acpi;
    bool scanned = false;

    static constexpr char kPath[] = "/dev/drivers";
    const int32_t ep = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(kPath),
                                                          sizeof(kPath) - 1, 0, 101), 0644));
    if (ep < 0) {
        usr::queue_exit(ring, 1);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    usr::ShmVaMap shm_cache{};
    abi::IpcMsg msg{};
    bool has_reply = false;
    uint32_t reply_req_id = 0;
    uint32_t reply_status = 0;
    uintptr_t reply_addr = 0;
    uint32_t reply_len = 0;
    for (;;) {
        const int32_t r = usr::ipc_reply_and_recv(ring, static_cast<uint32_t>(ep), &msg,
                                                  has_reply, reply_req_id, reply_status,
                                                  reply_addr, reply_len);
        has_reply = false;
        reply_addr = 0;
        reply_len = 0;
        if (r <= 0) continue;

        if (!scanned && msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            scan_and_bind(ring, reg, report, acpi);
            scanned = true;
        }
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            if (msg.shm_id != 0) {
                char* dst = shm_cache.slice(ring, msg.shm_id, msg.shm_offset, msg.len);
                int32_t rc = abi::kErrInval;
                if (dst) {
                    rc = static_cast<int32_t>(usr::read_slice(report.data(), report.size(), msg.file_offset, dst, msg.len));
                }
                has_reply = true;
                reply_req_id = msg.req_id;
                reply_status = static_cast<uint32_t>(rc);
            } else {
                size_t start = 0;
                const size_t n = usr::read_window(report.size(), msg.file_offset, msg.len, &start);
                has_reply = true;
                reply_req_id = msg.req_id;
                reply_addr = reinterpret_cast<uintptr_t>(report.data() + start);
                reply_len = static_cast<uint32_t>(n);
                reply_status = static_cast<uint32_t>(n);
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            char cmd[96]{};
            size_t clen = 0;
            bool bad_shm = false;
            if (msg.shm_id != 0 && msg.len > 0) {
                const uint32_t take = msg.len < sizeof(cmd) - 1 ? msg.len : static_cast<uint32_t>(sizeof(cmd) - 1);
                char* src = shm_cache.slice(ring, msg.shm_id, msg.shm_offset, take);
                if (!src) {
                    bad_shm = true;
                } else {
                    clen = take;
                    for (size_t i = 0; i < clen; ++i) cmd[i] = src[i];
                }
            } else if (msg.len > 0) {
                clen = (msg.len < sizeof(cmd) - 1) ? msg.len : (sizeof(cmd) - 1);
                for (size_t i = 0; i < clen; ++i) cmd[i] = msg.data[i];
            }
            cmd[clen] = '\0';

            int32_t reply_rc = static_cast<int32_t>(msg.len);
            bool spawn_request = true;
            const bool root = abi::client_root(msg);
            const uint32_t super_for = (msg.client_caps & abi::kCapSuper) ? (msg.client_id ? msg.client_id : ~0u) : 0;
            if (bad_shm) {
                spawn_request = false;
                reply_rc = abi::kErrInval;
            } else if (!root) {
                spawn_request = false;
                reply_rc = abi::kErrPerm;
            } else if (usr::str_eq(cmd, clen, "acpi")) {
                spawn_request = false;
                spawn_acpi_drivers(ring, reg, acpi);
            } else if (usr::starts_with(cmd, clen, "spawn usb ")) {
                char mod[24]{};
                for (size_t k = 0; k + 1 < sizeof(mod) && cmd[10 + k] > ' '; ++k) mod[k] = cmd[10 + k];
                reg.ensure_loaded(ring);
                ModInfo* m = reg.find_by_name(mod);
                reply_rc = !plain_name(mod) || !may_start(m, msg.client_caps, root) ? abi::kErrPerm
                           : spawn_driver_proc(ring, nullptr, mod, true, 0, m ? m->caps : abi::kCapServer, super_for);
                if (reply_rc > 0) {
                    if (resume_driver(ring, reply_rc) != abi::kErrOk) {
                        kill_and_reap(ring, reply_rc);
                        reply_rc = abi::kErrPerm;
                    } else if (m) {
                        m->spawned_pid = reply_rc;
                    }
                }
            } else if (usr::starts_with(cmd, clen, "spawn ") && clen >= 15 &&
                       cmd[8] == ':' && cmd[11] == '.' && cmd[13] == ' ') {
                char bdf_str[8];
                copy_str(bdf_str, sizeof(bdf_str), cmd + 6, 7);
                const char* mp = cmd + 14;
                char mod[24]{};
                size_t ml = 0;
                while (mp[ml] != '\0' && mp[ml] != ' ' && mp[ml] != '\n' && ml + 1 < sizeof(mod)) {
                    mod[ml] = mp[ml];
                    ++ml;
                }
                mod[ml] = '\0';
                uint32_t smode = 0;
                const char* modep = mp + ml;
                while (*modep == ' ') ++modep;
                const bool as_srv = (usr::starts_with(modep, "srv") &&
                                     (modep[3] == '\0' || modep[3] == ' ' || modep[3] == '\n'));
                if (!as_srv) {
                    while (*modep >= '0' && *modep <= '9') {
                        smode = smode * 10u + static_cast<uint32_t>(*modep - '0');
                        ++modep;
                    }
                }
                reg.ensure_loaded(ring);
                ModInfo* m = reg.find_by_name(mod);
                if (!plain_name(mod) || !may_start(m, msg.client_caps, root)) {
                    reply_rc = abi::kErrPerm;
                } else {
                    reply_rc = spawn_driver_proc(ring, bdf_str, mod, as_srv, smode, m ? m->caps : abi::kCapServer, super_for);
                    if (reply_rc > 0) {
                        reply_rc = bind_or_reap(ring, bdf_str, mod, reply_rc);
                        if (reply_rc > 0 && m) m->spawned_pid = reply_rc;
                    }
                }
            } else if (usr::starts_with(cmd, clen, "autospawn ")) {
                reply_rc = autospawn_by_role(ring, reg, cmd + 10, msg.client_caps, super_for);
            } else if (usr::starts_with(cmd, clen, "rescan")) {
                spawn_request = false;
                const int32_t pfd = usr::open(ring, "/dev/pci", abi::kOpenWrite);
                if (pfd >= 0) {
                    (void)usr::write(ring, static_cast<uint32_t>(pfd), "rescan\n", 7u);
                    (void)usr::close(ring, static_cast<uint32_t>(pfd));
                }
                scanned = true;
                reg.scanned_ext2 = false;
                scan_and_bind(ring, reg, report, acpi);
            } else {
                spawn_request = false;
                scanned = true;
                reg.scanned_ext2 = false; // pick up any newly mounted /ext2/drv modules
                scan_and_bind(ring, reg, report, acpi);
            }
            if (spawn_request) {
                report.clear();
                report << "spawn_pid=" << static_cast<uint32_t>(reply_rc > 0 ? reply_rc : 0) << '\n';
            }
            if (reply_rc > 0) reply_rc = static_cast<int32_t>(msg.len);
            has_reply = true;
            reply_req_id = msg.req_id;
            reply_status = static_cast<uint32_t>(reply_rc);
        } else {
            has_reply = true;
            reply_req_id = msg.req_id;
            reply_status = abi::kErrOk;
        }
    }
}
