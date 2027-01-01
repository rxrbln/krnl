// I2C/SMBus server: adapters at /dev/i2c/<n>, adapter list, SPD info, hwmon node /dev/hwmon/i2c
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/i2c.h"
#include "abi/modinfo.h"
#include "busses/busses.h"
#include "common/cmdline.h"
#include "common/vec.h"
#include "common/ring_client.h"
#include "clocks/clocks.h"
#include "sensors/sensors.h"
#include "../../gpu/core/mem.h"

#ifndef KRNL_VF2_I2C
#define KRNL_VF2_I2C 0
#endif

KRNL_MOD_NAME("i2c-srv");
KRNL_MOD_ROLE("i2c");
KRNL_MOD_CAPS("server");
KRNL_MOD_AUTO(1);
KRNL_MATCH_PCI_CLASS("0c:05");
KRNL_MATCH_PCI_CLASS("0c:80");
// devmgr requires an exact match to enable a firmware-disabled PCI function.
KRNL_MATCH_PCI("1022:790b"); // AMD FCH SMBus (piix4)
KRNL_MATCH_PCI("8086:9d60");
KRNL_MATCH_PCI("8086:9d61");
KRNL_MATCH_ACPI("ACPI0001");
KRNL_MATCH_ACPI("ACPI0005");
KRNL_MATCH_DT("brcm,bcm2835-i2c");
#if KRNL_VF2_I2C
KRNL_MATCH_DT("snps,designware-i2c");
#endif
KRNL_MATCH_DT("allwinner,sun6i-a31-i2c");
KRNL_MATCH_DT("bcm-i2c");
KRNL_MATCH_DT("sunxi-twi");
KRNL_MATCH_DT("adi,bfin-twi");
KRNL_MATCH_DT("apple,i2c");
KRNL_MATCH_DT("apple,t8103-i2c");
KRNL_MATCH_DT("apple,t8122-i2c");
KRNL_MATCH_DT("apple,t8132-i2c");
KRNL_MATCH_DT("apple,t8142-i2c");

namespace {

using gpu::Vec;

abi::IoRing* g_ring = nullptr;
int32_t g_cons = -1;

// Growable text for listings.
struct Text {
    Vec<char> v;
    void s(const char* t) { while (t && *t) v.push(*t++); }
    void u(uint64_t x) {
        char tmp[24];
        int k = 0;
        do { tmp[k++] = static_cast<char>('0' + x % 10u); x /= 10u; } while (x);
        while (k) v.push(tmp[--k]);
    }
    void hex(uint64_t x, int digits) {
        static constexpr char kHex[] = "0123456789abcdef";
        for (int d = digits - 1; d >= 0; --d) v.push(kHex[(x >> (4 * d)) & 0xFu]);
    }
};

struct Pending {
    uint32_t req_id;
    uint32_t fid;
};

enum class FidKind : uint8_t { kFree, kDir, kList, kSpd, kAdapter };

struct Fid {
    FidKind      kind = FidKind::kFree;
    uint32_t     adapter = 0;
    uint32_t     client = 0;
    uint16_t     uid = 0;
    uint32_t     caps = 0; // of the client at its last write
    Vec<uint8_t> req;    // request bytes collected over (possibly chunked) writes
    Vec<uint8_t> resp;   // I2cResp + data of the last transaction
};

struct Bus {
    i2c::SmbusHost* host = nullptr;
    uint32_t lease_fid = 0;      // exclusive owner, 0 = none
    uint64_t lease_until_ms = 0;
};

// The chip behind the kernel's clock, named on the command line as i2c.clock=MODEL@BUS:ADDRESS (address in hex).
struct Clock {
    i2c::ClockChip chip;
    uint32_t bus = 0;
    bool     compare = false;   // the kernel's clock was set
    uint64_t confirm_at_ms = 0; // clock_confirm() is due then, 0 = no need
};

// Server state lives on the heap: no static constructors or destructors in the runtime.
struct State {
    Vec<i2c::SmbusHost*> hosts;
    Vec<Bus> buses;              // of the same hosts
    Vec<Fid*> fids;
    Vec<Pending> waiting;        // FIFO of requests blocked behind a lease
    Vec<i2c::Sensor*> sensors;
    Vec<i2c::Dimm> dimms;
    hwmon::Registry hwmon;
    Clock clock;
    Text list_snapshot;
    Text spd_snapshot;
    Text hwmon_snapshot;
};

State* g = nullptr;

void cons_write(const char* s, size_t n) {
    if (g_cons < 0) return;
    for (size_t off = 0; off < n;) {
        const size_t chunk = (n - off > 96u) ? 96u : n - off;
        int32_t r = abi::kErrAgain;
        for (uint32_t t = 0; t < 100u && r == abi::kErrAgain; ++t) {
            r = usr::ring_call(*g_ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g_cons),
                                                      reinterpret_cast<uintptr_t>(s + off), static_cast<uint32_t>(chunk), 0, 30));
        }
        off += chunk;
    }
}

uint64_t now_ms() {
    const int32_t fd = usr::p9_open(*g_ring, "/dev/time", abi::kOpenRead);
    if (fd < 0) return 0;
    char buf[96]{};
    const int32_t n = usr::p9_read(*g_ring, fd, buf, sizeof(buf) - 1);
    usr::close(*g_ring, fd);
    for (int32_t i = 0; i + 10 < n; ++i) {
        if (buf[i] != 'u' || buf[i + 1] != 'p' || buf[i + 9] != '=') continue;
        uint64_t v = 0;
        for (int32_t j = i + 10; j < n && buf[j] >= '0' && buf[j] <= '9'; ++j) v = v * 10u + static_cast<uint64_t>(buf[j] - '0');
        return v;
    }
    return 0;
}

void build_list() {
    Text& t = g->list_snapshot;
    t.v.clear();
    for (size_t i = 0; i < g->buses.size(); ++i) {
        const i2c::Adapter& ad = g->buses[i].host->ad;
        t.s("i2c-");
        t.u(i);
        t.s("\t");
        t.s(ad.driver);
        t.s("\tfunc=0x");
        t.hex(i2c::functionality(ad), 8);
        t.s("\t");
        t.s(ad.name);
        if (g->buses[i].host->notify_count) {
            t.s("\tnotify=");
            t.u(g->buses[i].host->notify_count);
            t.s(" last=0x");
            t.hex(g->buses[i].host->notify_addr, 2);
            t.s(":0x");
            t.hex(g->buses[i].host->notify_data, 4);
        }
        t.s("\n");
    }
    if (g->buses.empty()) t.s("none\n");
}

void text_sink(void* ctx, const char* p, size_t n) {
    static_cast<Text*>(ctx)->v.append(p, n);
}

void build_hwmon() {
    g->hwmon_snapshot.v.clear();
    hwmon::format(g->hwmon, text_sink, &g->hwmon_snapshot);
}

void build_spd() {
    Text& t = g->spd_snapshot;
    t.v.clear();
    for (const i2c::Dimm& d : g->dimms) {
        t.s("i2c-");
        t.u(d.adapter);
        t.s(" 0x");
        t.hex(d.addr, 2);
        t.s(" ");
        t.s(i2c::spd_type_name(d.type));
        t.s(" ");
        t.u(d.size_mib);
        t.s(" MiB ");
        t.s(d.module);
        if (d.mts) {
            t.s(" ");
            t.u(d.mts);
            t.s(" MT/s");
        }
        t.s(d.ecc ? " ECC" : " non-ECC");
        t.s(d.crc_ok ? " crc=ok" : " crc=bad");
        if (d.jedec_mfr) {
            t.s(" mfr=");
            t.u(d.jedec_mfr >> 8);
            t.s(":0x");
            t.hex(d.jedec_mfr & 0xFFu, 2);
        }
        if (d.part[0]) {
            t.s(" part=");
            t.s(d.part);
        }
        t.s("\n");
    }
    if (g->dimms.empty()) t.s("none\n");
}

void detect_all() {
    g->hwmon.clear();
    for (i2c::Sensor* sp : g->sensors) usr::free(sp);
    g->sensors.clear();
    g->dimms.clear();
    for (size_t i = 0; i < g->buses.size(); ++i) {
        if (!g->buses[i].host->ad.detect) continue;
        i2c::sensors_detect(g->buses[i].host->ad, static_cast<uint32_t>(i), g->sensors, g->dimms);
    }
    for (i2c::Sensor* sp : g->sensors) g->hwmon.add(sp->dev);
}

void set_kernel_clock(abi::IoRing& ring, uint64_t secs) {
    const int32_t fd = usr::p9_open(ring, "/dev/rtc", abi::kOpenWrite);
    if (fd < 0) return;
    char t[24];
    const size_t n = usr::append_uint(t, 0, secs);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(t), static_cast<uint32_t>(n), 0, 31));
    usr::close(ring, fd);
}

i2c::Line clock_line() {
    const Clock& c = g->clock;
    return i2c::Line().s("[i2c] clock ").s(i2c::clock_name(c.chip.model)).s("@").u(c.bus).s(":").hex(c.chip.addr, 2);
}

// Finds the chip of i2c.clock= once its bus is there, and takes the time from it.
void open_clock(abi::IoRing& ring) {
    Vec<char> text;
    const char* p = nullptr;
    size_t len = 0;
    if (g->clock.chip.ad || !usr::read_cmdline(ring, text) || !usr::cmdline_value(text.data(), "i2c.clock=", p, len)) return;
    const char *const name = p, *const end = p + len;
    const auto number = [&p, end](uint32_t base, uint32_t& out) { // of at most four digits
        uint32_t v = 0;
        int n = 0;
        for (; n < 4 && p < end; ++n, ++p) {
            const auto ch = static_cast<unsigned char>(*p);
            const uint32_t d = (ch >= '0' && ch <= '9') ? static_cast<uint32_t>(ch - '0')
                             : ((ch | 0x20u) >= 'a' && (ch | 0x20u) <= 'f') ? static_cast<uint32_t>((ch | 0x20u) - 'a') + 10u
                             : base;
            if (d >= base) break;
            v = v * base + d;
        }
        out = v;
        return n > 0;
    };
    while (p < end && *p != '@') ++p;
    i2c::ClockChip chip{nullptr, 0, i2c::clock_model(name, static_cast<size_t>(p - name)), &ring};
    uint32_t bus = 0, addr = 0;
    bool ok = p < end && *p == '@';
    if (ok) ++p, ok = number(10, bus);
    if (ok) ok = p < end && *p == ':';
    if (ok) ++p, ok = number(16, addr);
    if (!ok || chip.model == i2c::ClockModel::kNone || addr < 0x08u || addr > 0x77u || p != end) {
        i2c::host_log("[i2c] i2c.clock= needs MODEL@BUS:ADDRESS");
        return;
    }
    if (bus >= g->buses.size()) return;
    chip.ad = &g->buses[bus].host->ad;
    chip.addr = static_cast<uint16_t>(addr);
    g->clock.chip = chip;
    g->clock.bus = bus;
    const uint64_t secs = i2c::clock_read(chip);
    if (secs) set_kernel_clock(ring, secs);
    else clock_line().s(" has no valid time").log();
}

// Adds controllers that came since the last scan.
void scan(abi::IoRing& ring) {
    i2c::probe_pci_hosts(ring, g->hosts);
    i2c::probe_acpi_hosts(ring, g->hosts);
    i2c::probe_platform_hosts(ring, g->hosts);
    if (g->hosts.size() == g->buses.size()) return;
    while (g->buses.size() < g->hosts.size()) {
        Bus b;
        b.host = g->hosts[g->buses.size()];
        if (!g->buses.push(b)) break;
    }
    detect_all();
    i2c::Line l;
    l.s("[i2c] ").u(g->buses.size()).s(" adapter(s), ").u(g->sensors.size()).s(" sensor(s), ").u(g->dimms.size()).s(" SPD module(s)");
    l.log();
    open_clock(ring);
}

Fid* fid_get(uint32_t id) {
    return (id && id <= g->fids.size() && g->fids[id - 1]->kind != FidKind::kFree) ? g->fids[id - 1] : nullptr;
}

int32_t fid_alloc(FidKind kind, uint32_t adapter, const abi::IpcMsg& msg) {
    size_t slot = g->fids.size();
    for (size_t i = 0; i < g->fids.size(); ++i) {
        if (g->fids[i]->kind == FidKind::kFree) { slot = i; break; }
    }
    if (slot == g->fids.size()) {
        Fid* f = gpu::make<Fid>();
        if (!f) return abi::kErrNoMem;
        if (!g->fids.push(f)) {
            gpu::destroy(f);
            return abi::kErrNoMem;
        }
    }
    Fid* f = g->fids[slot];
    f->kind = kind;
    f->adapter = adapter;
    f->client = msg.client_id;
    f->uid = msg.client_uid;
    f->req.reset();
    f->resp.reset();
    return static_cast<int32_t>(slot + 1);
}

bool lease_active(Bus& b) {
    if (!b.lease_fid) return false;
    if (now_ms() < b.lease_until_ms) return true;
    b.lease_fid = 0;
    return false;
}

bool protected_addr(uint16_t a) {
    return (a >= 0x50 && a <= 0x57) || (a >= 0x30 && a <= 0x37) || (a >= 0x09 && a <= 0x0B);
}

// Writes need kCapHwCtl. SPD EEPROMs and their write-protect/page commands, and the charger, manager and battery of a
// Smart Battery System are off limits unless kCapHwCtl forces it.
int32_t check_policy(const abi::I2cReq& r, const abi::I2cMsg* msgs, const Fid& f) {
    const bool force = (r.flags & abi::kI2cReqForce) != 0;
    const bool ctl = (f.caps & abi::kCapHwCtl) != 0;
    if (force) return ctl ? 0 : abi::kErrPerm;
    if (r.op == static_cast<uint16_t>(abi::I2cReqOp::kSmbus)) {
        const auto op = static_cast<abi::I2cSmbusOp>(r.smbus);
        const bool writes = !r.read || op == abi::I2cSmbusOp::kProcCall || op == abi::I2cSmbusOp::kBlockProcCall;
        if (writes && !ctl) return abi::kErrPerm;
        return (writes && protected_addr(r.addr)) ? abi::kI2cErrDenied : 0;
    }
    for (uint32_t i = 0; i < r.nmsgs; ++i) {
        const abi::I2cMsg& m = msgs[i];
        if (m.flags & abi::kI2cMsgRead) continue;
        // A one-byte offset write followed by a read of the same device only sets the pointer.
        const bool pointer = m.len == 1 && i + 1 < r.nmsgs && (msgs[i + 1].flags & abi::kI2cMsgRead) &&
                             msgs[i + 1].addr == m.addr;
        if (!pointer && !ctl) return abi::kErrPerm;
        if (!pointer && protected_addr(m.addr)) return abi::kI2cErrDenied;
    }
    return 0;
}

// Request bytes incl. payload; an SMBus read carries none (len is the I2C block read count).
size_t req_total(const abi::I2cReq& r) {
    size_t n = sizeof(abi::I2cReq);
    if (r.op == static_cast<uint16_t>(abi::I2cReqOp::kXfer)) n += r.nmsgs * sizeof(abi::I2cMsg) + r.len;
    if (r.op == static_cast<uint16_t>(abi::I2cReqOp::kSmbus)) {
        const auto op = static_cast<abi::I2cSmbusOp>(r.smbus);
        if (!r.read || op == abi::I2cSmbusOp::kProcCall || op == abi::I2cSmbusOp::kBlockProcCall) n += r.len;
    }
    return n;
}

void set_resp(Fid& f, int32_t status, const uint8_t* data, size_t len) {
    f.resp.resize(sizeof(abi::I2cResp));
    abi::I2cResp rh{status, static_cast<uint16_t>(status < 0 ? 0 : len), 0};
    const auto* p = reinterpret_cast<const uint8_t*>(&rh);
    for (size_t i = 0; i < sizeof(rh); ++i) f.resp[i] = p[i];
    if (status >= 0 && len) f.resp.append(data, len);
}

int32_t run_smbus(Bus& b, const abi::I2cReq& r, const uint8_t* payload, Fid& f) {
    i2c::SmbusData d{};
    const auto op = static_cast<i2c::SmbusOp>(r.smbus);
    const bool rd = r.read != 0;
    switch (op) {
    case i2c::SmbusOp::kQuick:
        break;
    case i2c::SmbusOp::kByte:
    case i2c::SmbusOp::kByteData:
        if (!rd && op == i2c::SmbusOp::kByteData) {
            if (r.len != 1) return abi::kErrInval;
            d.byte = payload[0];
        }
        break;
    case i2c::SmbusOp::kWordData:
    case i2c::SmbusOp::kProcCall:
        if (!rd || op == i2c::SmbusOp::kProcCall) {
            if (r.len != 2) return abi::kErrInval;
            d.word = static_cast<uint16_t>(payload[0] | (payload[1] << 8));
        }
        break;
    case i2c::SmbusOp::kBlockData:
    case i2c::SmbusOp::kBlockProcCall:
    case i2c::SmbusOp::kI2cBlockData: {
        const bool sends = !rd || op == i2c::SmbusOp::kBlockProcCall;
        if (r.len < 1 || r.len > i2c::kBlockMax) {
            if (sends || op == i2c::SmbusOp::kI2cBlockData) return abi::kErrInval;
        }
        d.block[0] = static_cast<uint8_t>(r.len);
        if (sends) for (uint32_t i = 0; i < r.len; ++i) d.block[1 + i] = payload[i];
        break;
    }
    default:
        return abi::kErrInval;
    }
    const uint16_t flags = (r.flags & abi::kI2cReqPec) ? i2c::kXferPec : 0;
    const int32_t st = i2c::smbus_xfer(b.host->ad, r.addr, flags, rd, r.cmd, op, &d);
    if (st < 0) return st;
    uint8_t out[i2c::kBlockMax + 2];
    size_t n = 0;
    if (op == i2c::SmbusOp::kByte || op == i2c::SmbusOp::kByteData) {
        if (rd) out[n++] = d.byte;
    } else if (op == i2c::SmbusOp::kWordData || op == i2c::SmbusOp::kProcCall) {
        if (rd || op == i2c::SmbusOp::kProcCall) {
            out[n++] = static_cast<uint8_t>(d.word);
            out[n++] = static_cast<uint8_t>(d.word >> 8);
        }
    } else if (op != i2c::SmbusOp::kQuick && (rd || op == i2c::SmbusOp::kBlockProcCall)) {
        if (d.block[0] < 1 || d.block[0] > i2c::kBlockMax) return abi::kI2cErrProto;
        for (uint32_t i = 0; i < d.block[0]; ++i) out[n++] = d.block[1 + i];
    }
    set_resp(f, 0, out, n);
    return 0;
}

int32_t run_xfer(Bus& b, const abi::I2cReq& r, const abi::I2cMsg* wm, const uint8_t* wdata, Fid& f) {
    if (r.nmsgs == 0 || r.nmsgs > abi::kI2cXferMaxMsgs) return abi::kErrInval;
    size_t rbytes = 0, wbytes = 0;
    for (uint32_t i = 0; i < r.nmsgs; ++i) {
        const bool rd = (wm[i].flags & abi::kI2cMsgRead) != 0;
        const size_t len = (wm[i].flags & abi::kI2cMsgRecvLen) ? 1u + i2c::kBlockMax + 1u : wm[i].len;
        (rd ? rbytes : wbytes) += len;
    }
    if (wbytes != r.len || rbytes + sizeof(abi::I2cResp) > abi::kI2cIoMax) return abi::kErrInval;
    Vec<uint8_t> buf;
    Vec<i2c::Msg> msgs;
    if (!buf.resize(wbytes + rbytes) || !msgs.resize(r.nmsgs)) return abi::kErrNoMem;
    size_t off = 0;
    for (uint32_t i = 0; i < r.nmsgs; ++i) {
        const bool rd = (wm[i].flags & abi::kI2cMsgRead) != 0;
        const bool recv_len = (wm[i].flags & abi::kI2cMsgRecvLen) != 0;
        msgs[i].addr = wm[i].addr;
        msgs[i].flags = wm[i].flags;
        msgs[i].len = recv_len ? 1 : wm[i].len;
        msgs[i].buf = buf.data() + off;
        if (!rd) for (size_t k = 0; k < wm[i].len; ++k) buf[off + k] = wdata[k];
        if (!rd) wdata += wm[i].len;
        off += recv_len ? 1u + i2c::kBlockMax + 1u : wm[i].len;
    }
    const int32_t st = i2c::transfer(b.host->ad, msgs.data(), msgs.size());
    if (st < 0) return st;
    Vec<uint8_t> out;
    for (uint32_t i = 0; i < r.nmsgs; ++i) {
        if (msgs[i].flags & abi::kI2cMsgRead) out.append(msgs[i].buf, msgs[i].len);
    }
    set_resp(f, 0, out.data(), out.size());
    return 0;
}

// Executes the complete request held in f.req; returns the write reply status.
int32_t execute(Fid& f, Bus& b) {
    abi::I2cReq r;
    const auto* p = f.req.data();
    auto* rp = reinterpret_cast<uint8_t*>(&r);
    for (size_t i = 0; i < sizeof(r); ++i) rp[i] = p[i];
    const auto op = static_cast<abi::I2cReqOp>(r.op);
    int32_t st = 0;
    if (op == abi::I2cReqOp::kInfo) {
        abi::I2cAdapterInfo info{};
        const i2c::Adapter& ad = b.host->ad;
        info.func = i2c::functionality(ad);
        info.index = f.adapter;
        info.pci_bdf = ad.pci_bdf;
        info.base = ad.io_base;
        info.port = ad.port;
        for (size_t i = 0; ad.name[i] && i + 1 < sizeof(info.name); ++i) info.name[i] = ad.name[i];
        for (size_t i = 0; ad.driver[i] && i + 1 < sizeof(info.driver); ++i) info.driver[i] = ad.driver[i];
        set_resp(f, 0, reinterpret_cast<const uint8_t*>(&info), sizeof(info));
        return 0;
    }
    if (op == abi::I2cReqOp::kSmbus || op == abi::I2cReqOp::kXfer) {
        const auto* msgs = reinterpret_cast<const abi::I2cMsg*>(p + sizeof(r));
        st = check_policy(r, op == abi::I2cReqOp::kXfer ? msgs : nullptr, f);
        if (st == 0) {
            st = (op == abi::I2cReqOp::kSmbus) ? run_smbus(b, r, p + sizeof(r), f)
                                               : run_xfer(b, r, msgs, p + sizeof(r) + r.nmsgs * sizeof(abi::I2cMsg), f);
        }
    } else {
        st = abi::kErrInval;
    }
    if (st < 0) set_resp(f, st, nullptr, 0);
    i2c::smbus_host_poll_notify(*b.host);
    return st;
}

uint32_t fid_index(const Fid* f) {
    for (size_t i = 0; i < g->fids.size(); ++i) if (g->fids[i] == f) return static_cast<uint32_t>(i + 1);
    return 0;
}

// Lock/unlock and transactions; returns 1 if the reply must be deferred behind a lease.
int32_t handle_request(Fid& f, int32_t* reply) {
    Bus& b = g->buses[f.adapter];
    const uint32_t me = fid_index(&f);
    abi::I2cReq r;
    auto* rp = reinterpret_cast<uint8_t*>(&r);
    for (size_t i = 0; i < sizeof(r); ++i) rp[i] = f.req[i];
    const auto op = static_cast<abi::I2cReqOp>(r.op);
    if (lease_active(b) && b.lease_fid != me) return 1;
    if (op == abi::I2cReqOp::kLock) {
        const uint32_t ms = (r.lease_ms == 0 || r.lease_ms > abi::kI2cLeaseMaxMs) ? abi::kI2cLeaseMaxMs : r.lease_ms;
        b.lease_fid = me;
        b.lease_until_ms = now_ms() + ms;
        set_resp(f, 0, nullptr, 0);
        *reply = 0;
    } else if (op == abi::I2cReqOp::kUnlock) {
        if (b.lease_fid == me) b.lease_fid = 0;
        set_resp(f, 0, nullptr, 0);
        *reply = 0;
    } else {
        *reply = execute(f, b);
    }
    f.req.clear();
    return 0;
}

void reply(uint32_t req_id, int32_t status) {
    usr::ring_call(*g_ring, usr::make_sqe(abi::OpCode::kIpcReply, req_id, 0, 0, static_cast<uint32_t>(status), 40));
}

// Runs queued requests in arrival order once their adapter is free again.
void drain_waiting() {
    for (size_t i = 0; i < g->waiting.size();) {
        Fid* f = fid_get(g->waiting[i].fid);
        int32_t st = 0;
        if (f && f->kind == FidKind::kAdapter && handle_request(*f, &st) == 1) {
            ++i;
            continue;
        }
        if (f) reply(g->waiting[i].req_id, st);
        for (size_t k = i + 1; k < g->waiting.size(); ++k) g->waiting[k - 1] = g->waiting[k];
        g->waiting.pop();
    }
}

bool parse_index(const char* s, size_t n, uint32_t* out) {
    if (!n) return false;
    uint32_t v = 0;
    for (size_t i = 0; i < n; ++i) {
        if (s[i] < '0' || s[i] > '9') return false;
        v = v * 10u + static_cast<uint32_t>(s[i] - '0');
    }
    *out = v;
    return true;
}

int32_t copy_text(const Text& t, const abi::IpcMsg& msg, char* dst) {
    return static_cast<int32_t>(hwmon::read_slice(t.v.data(), t.v.size(), msg.file_offset, dst, msg.len));
}

// The chip follows the kernel's clock, unless a client has its bus for itself; returns after how many ms to look again, 0 = never.
uint32_t serve_clock(abi::IoRing& ring) {
    Clock& c = g->clock;
    if (!c.compare && !c.confirm_at_ms) return 0;
    if (lease_active(g->buses[c.bus])) return 10;
    if (c.compare) {
        c.compare = false;
        abi::ClockTime now{};
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClock, 0, reinterpret_cast<uintptr_t>(&now), sizeof(now), abi::kClockRealtime, 32));
        const uint64_t secs = now.sec + (now.nsec >= 500000000u), chip = i2c::clock_read(c.chip);
        if (chip && chip + 1 >= secs && secs + 1 >= chip) return 0; // it is where the time came from
        const int32_t r = i2c::clock_set(c.chip, secs);
        if (r < 0) clock_line().s(" cannot be set").log();
        c.confirm_at_ms = r > 0 ? now_ms() + static_cast<uint32_t>(r) : 0;
    }
    if (!c.confirm_at_ms) return 0;
    const uint64_t at = now_ms();
    if (at < c.confirm_at_ms) return static_cast<uint32_t>(c.confirm_at_ms - at);
    c.confirm_at_ms = 0;
    if (!i2c::clock_confirm(c.chip)) clock_line().s(": its oscillator does not run").log();
    return 0;
}

} // namespace

void i2c::host_log(const char* line) {
    cons_write(line, usr::cstr_len(line));
    cons_write("\n", 1);
}

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);
    g_ring = &ring;
    g = gpu::make<State>();
    if (!g) usr::exit(ring, 1);
    for (uint32_t t = 0; t < 100u && g_cons < 0; ++t) g_cons = usr::p9_open(ring, "/dev/cons", abi::kOpenWrite);
    i2c::clock_init(ring);

    static constexpr char kI2cPath[] = "/dev/i2c";
    static constexpr char kHwmonPath[] = "/dev/hwmon/i2c";
    const int32_t ep_i2c = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kI2cPath),
                                                              sizeof(kI2cPath) - 1, 1, 20));
    const int32_t ep_hwmon = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
                                                                  reinterpret_cast<uintptr_t>(kHwmonPath),
                                                                  sizeof(kHwmonPath) - 1, 0, 21), 0644));
    if (ep_i2c < 0 || ep_hwmon < 0) {
        i2c::host_log("[i2c] cannot register /dev/i2c or /dev/hwmon/i2c");
        usr::exit(ring, 1);
    }

    scan(ring); // after kServe: who cannot open the files yet has no need to ask for a scan
    usr::ShmVaMap shm{};
    abi::IpcMsg msg{};
    for (;;) {
        // While requests wait behind a lease, poll so the lease can expire.
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg),
                                      g->waiting.empty() ? 0u : abi::kIpcRecvNoWait, 22);
        if (g->clock.chip.ad) {
            recv.op_flags |= abi::kIpcRecvWakeClock;
            if (const uint32_t ms = serve_clock(ring)) recv.op_flags |= abi::kIpcRecvTimeout, recv.aux[1] = ms;
        }
        const int32_t r = usr::ipc_recv(ring, recv);
        if (r <= 0) {
            if (r == 0) g->clock.compare = true;
            if (!g->waiting.empty()) {
                drain_waiting();
                if (!g->waiting.empty()) i2c::msleep(&ring, 10);
            }
            continue;
        }
        const int32_t ep = static_cast<int32_t>(msg.reserved & 0xFFFFu);
        const auto op = static_cast<abi::OpCode>(msg.op);
        int32_t status = abi::kErrNotImpl;
        char* shm_buf = (msg.shm_id && msg.shm_offset <= 4096u && msg.len <= 4096u - msg.shm_offset)
                             ? shm.slice(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;

        if (ep == ep_hwmon) {
            if (op == abi::OpCode::kRead) {
                if (msg.file_offset == 0) build_hwmon();
                status = shm_buf ? copy_text(g->hwmon_snapshot, msg, shm_buf) : abi::kErrInval;
            } else if (op == abi::OpCode::kWrite) {
                const char* cmd = shm_buf ? shm_buf : (msg.shm_id || msg.len > sizeof(msg.data)) ? nullptr : msg.data;
                const bool rescan = cmd && msg.len >= 6 && cmd[0] == 'r' && cmd[1] == 'e' && cmd[2] == 's' && cmd[3] == 'c';
                if (!rescan) status = abi::kErrInval;
                else if ((msg.client_caps & abi::kCapHwCtl) == 0) status = abi::kErrPerm;
                else {
                    detect_all();
                    status = static_cast<int32_t>(msg.len);
                }
            } else if (op == abi::OpCode::kClose || op == abi::OpCode::kOpen) {
                status = 0;
            }
            reply(msg.req_id, status);
            continue;
        }

        if (op == abi::OpCode::kOpen || (op == abi::OpCode::kStat && msg.fid == 0)) {
            const size_t n = msg.len < sizeof(msg.data) ? msg.len : sizeof(msg.data) - 1;
            uint32_t idx = 0;
            FidKind kind = FidKind::kFree;
            if (n == 0 || (n == 1 && msg.data[0] == '.')) kind = FidKind::kDir;
            else if (n == 3 && msg.data[0] == 'c' && msg.data[1] == 't' && msg.data[2] == 'l') kind = FidKind::kList;
            else if (n == 3 && msg.data[0] == 's' && msg.data[1] == 'p' && msg.data[2] == 'd') kind = FidKind::kSpd;
            else if (parse_index(msg.data, n, &idx) && idx < g->buses.size()) kind = FidKind::kAdapter;
            if (kind == FidKind::kFree) status = abi::kErrNoEnt;
            else if (op == abi::OpCode::kStat) status = (kind == FidKind::kDir ? 2 : 4) << 28;
            else status = fid_alloc(kind, idx, msg);
        } else if (op == abi::OpCode::kStat) {
            const Fid* const f = fid_get(msg.fid);
            status = !f ? static_cast<int32_t>(abi::kErrBadFd) : (f->kind == FidKind::kDir ? 2 : 4) << 28;
        } else {
            Fid* f = fid_get(msg.fid);
            if (!f) {
                status = abi::kErrBadFd;
            } else if (op == abi::OpCode::kClose) {
                const uint32_t me = msg.fid;
                for (Bus& b : g->buses) if (b.lease_fid == me) b.lease_fid = 0;
                f->kind = FidKind::kFree;
                f->req.reset();
                f->resp.reset();
                status = 0;
                if (!g->waiting.empty()) drain_waiting();
            } else if (op == abi::OpCode::kRead) {
                if (!shm_buf) {
                    status = abi::kErrInval;
                } else if (f->kind == FidKind::kDir) {
                    usr::Vec<char> names;
                    bool ok = names.append("ctl\0spd", 7);
                    for (size_t i = 0; i < g->buses.size(); ++i) ok = names.push('\0') && names.fmt("%u", static_cast<unsigned>(i)) && ok;
                    status = ok ? static_cast<int32_t>(usr::read_slice(names.data(), names.size(), msg.file_offset, shm_buf, msg.len))
                                : static_cast<int32_t>(abi::kErrNoMem);
                } else if (f->kind == FidKind::kList) {
                    if (msg.file_offset == 0) build_list();
                    status = copy_text(g->list_snapshot, msg, shm_buf);
                } else if (f->kind == FidKind::kSpd) {
                    if (msg.file_offset == 0) build_spd();
                    status = copy_text(g->spd_snapshot, msg, shm_buf);
                } else if (f->resp.empty()) {
                    status = abi::kErrInval;
                } else {
                    const size_t n = f->resp.size() < msg.len ? f->resp.size() : msg.len;
                    for (size_t i = 0; i < n; ++i) shm_buf[i] = static_cast<char>(f->resp[i]);
                    status = static_cast<int32_t>(n);
                }
            } else if (op == abi::OpCode::kWrite && f->kind == FidKind::kList) {
                const char* cmd = shm_buf ? shm_buf : (msg.shm_id || msg.len > sizeof(msg.data)) ? nullptr : msg.data;
                const bool ok = cmd && msg.len >= 4 && cmd[0] == 's' && cmd[1] == 'c' && cmd[2] == 'a' && cmd[3] == 'n' && (msg.len == 4 || cmd[4] == '\n');
                status = (msg.client_caps & abi::kCapHwCtl) == 0 ? static_cast<int32_t>(abi::kErrPerm) : ok ? static_cast<int32_t>(msg.len) : static_cast<int32_t>(abi::kErrInval);
                if (status > 0) scan(ring);
            } else if (op == abi::OpCode::kWrite && f->kind == FidKind::kAdapter) {
                const char* src = shm_buf ? shm_buf : (msg.shm_id ? nullptr : msg.data);
                const size_t n = msg.len;
                if (!src || (!shm_buf && n > sizeof(msg.data)) || f->req.size() + n > abi::kI2cIoMax) {
                    f->req.clear();
                    set_resp(*f, abi::kErrInval, nullptr, 0);
                    status = abi::kErrInval;
                } else {
                    f->caps = msg.client_caps;
                    f->req.append(reinterpret_cast<const uint8_t*>(src), n);
                    status = static_cast<int32_t>(n);
                    if (f->req.size() >= sizeof(abi::I2cReq)) {
                        abi::I2cReq rq;
                        auto* rp = reinterpret_cast<uint8_t*>(&rq);
                        for (size_t i = 0; i < sizeof(rq); ++i) rp[i] = f->req[i];
                        const size_t total = req_total(rq);
                        if (total > abi::kI2cIoMax || f->req.size() > total) {
                            f->req.clear();
                            set_resp(*f, abi::kErrInval, nullptr, 0);
                            status = abi::kErrInval;
                        } else if (f->req.size() == total) {
                            int32_t st = 0;
                            if (handle_request(*f, &st) == 1) {
                                g->waiting.push(Pending{msg.req_id, msg.fid});
                                continue;
                            }
                            status = st < 0 ? st : static_cast<int32_t>(n);
                            if (!g->waiting.empty()) drain_waiting();
                        }
                    }
                }
            } else {
                status = abi::kErrPerm;
            }
        }
        reply(msg.req_id, status);
    }
}
