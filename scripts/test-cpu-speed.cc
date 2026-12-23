// Host test of the speed control through _CPC and _PSS: registers, platform channels, K8 steps, limits and governor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// A part of test-acpi. The ACPI client and the cycle counters are replaced, everything else is the code of the driver.

#include <cstring>
#include "hal/common/x86_pstate.h"
#include "power/cpu/firmware.h"
#include <cstdio>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

using namespace power;
namespace x86 = hal::x86;
namespace k8 = abi::k8;

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s line %d: %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

// --- The machine: memory, ports and MSRs that a test may hook ---

struct Model {
    uint64_t now = 1'000'000;
    uint8_t mem[512]{};
    std::map<std::pair<uint32_t, uint64_t>, uint64_t> ports, msrs; // by CPU and address
    std::function<bool(uint32_t cpu, uint8_t space, uint64_t addr, uint32_t bytes, bool write, uint64_t v)> before, after;
    unsigned writes = 0;

    static bool unit(void* ctx, uint32_t cpu, uint8_t space, uint64_t addr, uint32_t bytes, bool write, uint64_t* v) {
        Model& m = *static_cast<Model*>(ctx);
        m.now += 1;
        if (write) ++m.writes;
        if (m.before && !m.before(cpu, space, addr, bytes, write, *v)) return false;
        if (space == kSystemMemory) {
            CHECK(addr % bytes == 0 && addr + bytes <= sizeof(m.mem));
            if (write) memcpy(m.mem + addr, v, bytes);
            else *v = 0, memcpy(v, m.mem + addr, bytes);
        } else {
            auto& r = (space == kSystemIo ? m.ports : m.msrs)[{cpu, addr}];
            if (write) r = bytes < 8 ? *v & ((1ull << 8 * bytes) - 1) : *v;
            else *v = r;
        }
        return !m.after || m.after(cpu, space, addr, bytes, write, *v);
    }
    Access access() {
        return {this, unit, [](void* c, uint64_t us) { static_cast<Model*>(c)->now += us; }, [](void* c) { return static_cast<Model*>(c)->now; }};
    }
    static constexpr uint8_t kSystemMemory = 0, kSystemIo = 1, kPcc = 10, kFixed = 0x7F;
};

template <class T> static T get(const uint8_t* p) {
    T v;
    memcpy(&v, p, sizeof(v));
    return v;
}
template <class T> static void put(uint8_t* p, T v) { memcpy(p, &v, sizeof(v)); }

// The resource template of a register, with its end tag.
static void reg(acpi::Writer& w, const Register& r) {
    uint8_t b[17] = {0x82, 12, 0, r.space, r.width, r.offset, r.access};
    memcpy(b + 7, &r.addr, 8);
    b[15] = 0x79;
    w.data(abi::kAcpiBuffer, b, sizeof(b));
}
static acpi::Reader reader(const acpi::Writer& w) { return {w.out.data(), w.out.size()}; }

static void test_registers() {
    Model m;
    Registers r(m.access());
    uint64_t v = 0;
    put<uint64_t>(m.mem + 16, 0x1122334455667788ull);
    CHECK(r.read(0, {0, 8, 8, 3, 16}, v) && v == 0x77);
    CHECK(r.read(0, {0, 12, 4, 2, 16}, v) && v == 0x778);
    CHECK(r.read(0, {0, 16, 8, 1, 16}, v) && v == 0x6677);  // two units of a byte
    CHECK(r.read(0, {0, 64, 0, 4, 16}, v) && v == 0x1122334455667788ull);
    CHECK(r.write(0, {0, 8, 8, 3, 16}, 0xAB) && get<uint64_t>(m.mem + 16) == 0x112233445566AB88ull);
    CHECK(r.write(0, {0, 20, 4, 1, 16}, 0xFEDCB) && get<uint64_t>(m.mem + 16) == 0x1122334455FEDCB8ull);
    CHECK(!r.read(0, {0, 32, 0, 5, 16}, v) && !r.read(0, {1, 32, 0, 4, 16}, v) && !r.read(0, {2, 8, 0, 1, 0}, v) && !r.read(0, {}, v));
    // Whole registers are not read before they are written: the read may have an effect.
    m.before = [](uint32_t, uint8_t, uint64_t, uint32_t, bool write, uint64_t) { return write; };
    CHECK(r.write(0, {0, 16, 0, 2, 32}, 0x1234) && r.write(1, {1, 8, 0, 0, 0xB2}, 0x99) && m.ports[std::make_pair(1u, 0xB2ull)] == 0x99);
    CHECK(!r.write(0, {0, 15, 0, 2, 32}, 0));
    m.before = nullptr;
    m.msrs[{2, 0x774}] = 0xFFFF0000FFFFull;
    CHECK(r.write(2, {0x7F, 8, 16, 4, 0x774}, 0x5A) && m.msrs[std::make_pair(2u, 0x774ull)] == 0xFFFF005AFFFFull);
    CHECK(r.read(2, {0x7F, 8, 16, 4, 0x774}, v) && v == 0x5A && !r.read(2, {0x7F, 8, 60, 4, 0x774}, v));
}

// --- A platform behind a PCC channel of type 1 with two CPUs ---

struct Platform {
    static constexpr uint32_t kShm = 64, kRegs = 32, kBell = 0x40;
    Model m;
    uint8_t regs[kRegs]{};      // what the platform has
    uint64_t done_at = 0, last_done = 0;
    uint16_t cmd = 0;
    unsigned reads = 0, writes = 0;
    bool busy = false, mute = false, fail = false;
    uint32_t turnaround = 0;

    Platform() {
        put<uint16_t>(m.mem + kShm + 6, 1);
        m.ports[{0, kBell}] = 0xF0;
        m.before = [this](uint32_t, uint8_t space, uint64_t addr, uint32_t, bool write, uint64_t) {
            if (busy && !mute && m.now >= done_at) {
                if (cmd == 0) memcpy(m.mem + kShm + 8, regs, kRegs);
                else if (!fail) memcpy(regs, m.mem + kShm + 8, kRegs);
                put<uint16_t>(m.mem + kShm + 6, fail ? 5 : 1);
                busy = false, last_done = m.now;
            }
            // The OS may only look at the status while the platform has the channel.
            if (space == Model::kSystemMemory) CHECK(!busy || (!write && addr == kShm + 6));
            return true;
        };
        m.after = [this](uint32_t, uint8_t space, uint64_t addr, uint32_t, bool write, uint64_t v) {
            if (space != Model::kSystemIo || addr != kBell || !write) return true;
            CHECK(v == 0xF1 && !busy && get<uint16_t>(m.mem + kShm + 6) == 0 && m.now - last_done >= turnaround);
            cmd = get<uint16_t>(m.mem + kShm + 4);
            CHECK(cmd <= 1);
            cmd ? ++writes : ++reads;
            busy = true, done_at = m.now + 40;
            return true;
        };
    }
    std::vector<uint8_t> table(uint32_t per_minute = 0, uint16_t turn = 0, uint8_t type = 1) {
        std::vector<uint8_t> t(48 + 62);
        uint8_t* const p = t.data() + 48;
        turnaround = turn;
        p[0] = type, p[1] = 62;
        put<uint64_t>(p + 8, kShm), put<uint64_t>(p + 16, 8 + kRegs);
        p[24] = 1, p[25] = 8, p[27] = 1, put<uint64_t>(p + 28, kBell);
        put<uint64_t>(p + 36, 0xF0), put<uint64_t>(p + 44, 1);
        put<uint32_t>(p + 52, 50), put<uint32_t>(p + 56, per_minute), put<uint16_t>(p + 60, turn);
        return t;
    }
};

static void test_channels() {
    const Register a{10, 32, 0, 0, 0}, b{10, 8, 8, 0, 4}, outside{10, 32, 0, 0, 30}, none{10, 32, 0, 3, 0};
    uint64_t v = 0;
    {
        Platform p;
        Registers r(p.m.access());
        const auto t = p.table(0, 500);
        put<uint32_t>(p.regs, 1234), p.regs[5] = 77, p.regs[6] = 88;
        CHECK(r.add_channels(t.data(), t.size()) && r.channels() == 1);
        CHECK(r.read(0, a, v) && v == 1234 && r.read(0, b, v) && v == 77 && p.reads == 1);
        put<uint32_t>(p.regs, 4321);
        CHECK(r.read(0, a, v) && v == 1234);
        r.refresh();
        CHECK(r.read(0, a, v) && v == 4321 && p.reads == 2);
        // Two writes are one command, and the neighbours keep their values.
        CHECK(r.write(0, a, 5) && r.write(1, b, 6) && p.writes == 0 && r.commit() && p.writes == 1);
        CHECK(get<uint32_t>(p.regs) == 5 && p.regs[5] == 6 && p.regs[6] == 88 && r.commit() && p.writes == 1);
        CHECK(!r.read(0, outside, v) && !r.read(0, none, v));
        p.fail = true;
        CHECK(r.write(0, a, 9) && !r.commit() && get<uint32_t>(p.regs) == 5);
        p.fail = false;
        CHECK(r.commit() && get<uint32_t>(p.regs) == 9);
        p.mute = true;
        const uint64_t from = p.m.now;
        CHECK(r.write(0, a, 10) && !r.commit() && p.m.now - from >= 25'000 && p.m.now - from < 40'000);
        CHECK(!r.write(0, a, 11));      // still busy
        p.mute = false;
        CHECK(r.write(0, a, 12) && r.commit() && get<uint32_t>(p.regs) == 12);
    }
    {   // The first access is a write: the other registers need their values all the same.
        Platform p;
        Registers r(p.m.access());
        const auto t = p.table(3);
        p.regs[6] = 88;
        CHECK(r.add_channels(t.data(), t.size()) && r.write(0, a, 5) && r.commit() && p.regs[6] == 88 && p.reads == 1);
        CHECK(r.interval_us(a) == 20'000'000 && r.interval_us({0, 8, 0, 1, 0}) == 0);
        CHECK(r.write(0, a, 6) && r.commit() && r.write(0, a, 7) && !r.commit()); // three commands in a minute
        p.m.now += 60'000'000;
        CHECK(r.commit() && get<uint32_t>(p.regs) == 7);
    }
    Platform p;
    auto t = p.table(0, 0, 3);
    Registers later(p.m.access()), broken(p.m.access()), empty(p.m.access());
    CHECK(later.add_channels(t.data(), t.size()) && later.channels() == 1 && !later.read(0, a, v));
    t[49] = 80;
    CHECK(!broken.add_channels(t.data(), t.size()));
    t[49] = 0;
    CHECK(!broken.add_channels(t.data(), t.size()) && empty.add_channels(t.data(), 48) && !empty.read(0, a, v));
}

// --- _CPC ---

// Memory at 0: desired, 4: minimum, 8: maximum, 12: enable, 16: autonomous, 20: preference.
static acpi::Writer cpc_object(bool autonomous, uint32_t entries = 23, uint32_t lowest = 10, uint64_t revision = 3) {
    const auto at = [](uint64_t a) { return Register{0, 32, 0, 3, a}; };
    acpi::Writer w;
    w.package(entries).num(entries).num(revision);
    for (uint32_t i = 0; i + 2 < entries; ++i) {
        switch (i) {
        case 0: w.num(200); break;
        case 1: w.num(150); break;
        case 2: w.num(60); break;
        case 3: w.num(lowest); break;
        case 5: reg(w, at(0)); break;
        case 6: reg(w, at(4)); break;
        case 7: reg(w, at(8)); break;
        case 14: reg(w, at(12)); break;
        case 15: reg(w, autonomous ? at(16) : Register{}); break;
        case 17: reg(w, autonomous ? at(20) : Register{}); break;
        case 22: w.package(2).num(1).package(1).num(2); break; // of a later revision
        default: reg(w, {}); break;
        }
    }
    return w;
}

static void test_cpc() {
    const auto word = [](Model& m, uint32_t at) { return get<uint32_t>(m.mem + at); };
    for (const uint32_t entries : {21u, 23u, 25u}) {
        Model m;
        Registers r(m.access());
        Cpc c;
        CHECK(c.parse(reader(cpc_object(false, entries))) && start_cpc(r, &c, 1, kBalanced) && !c.autonomous);
        CHECK(c.highest == 200 && c.nominal == 150 && c.efficient == 60 && c.lowest == 10);
        CHECK(word(m, 0) == 200 && word(m, 4) == 60 && word(m, 8) == 200 && word(m, 12) == 1 && word(m, 16) == 0);
        CHECK(c.put(r, CpcField::kDesired, 90) && r.commit() && word(m, 0) == 90);
    }
    {
        Model m;
        Registers r(m.access());
        Cpc c;
        put<uint32_t>(m.mem, 99);
        CHECK(c.parse(reader(cpc_object(true))) && start_cpc(r, &c, 1, kPowerSave) && c.autonomous);
        CHECK(word(m, 0) == 0 && word(m, 16) == 1 && word(m, 20) == kPowerSave && word(m, 4) == 60 && word(m, 8) == 200);
    }
    {   // a platform that ignores the selection
        Model m;
        Registers r(m.access());
        Cpc c;
        m.after = [&m](uint32_t, uint8_t, uint64_t, uint32_t, bool, uint64_t) { return memset(m.mem + 16, 0, 4), true; };
        CHECK(c.parse(reader(cpc_object(true))) && start_cpc(r, &c, 1, kPowerSave) && !c.autonomous && word(m, 0) == 200);
    }
    {   // Three CPUs on one channel, as in AMD Zen 2: the number of commands does not depend on the number of CPUs.
        Platform p;
        Registers r(p.m.access());
        const auto t = p.table();
        Cpc c[3];
        CHECK(r.add_channels(t.data(), t.size()));
        for (uint32_t i = 0; i < 3; ++i) {
            const auto at = [&](uint32_t offset) { return Register{10, 8, 0, 0, i * 8 + offset}; };
            for (CpcValue& x : c[i].v) x = {};
            c[i].cpu = i;
            const std::pair<CpcField, uint32_t> fields[] = {{CpcField::kHighest, 0}, {CpcField::kNominal, 1}, {CpcField::kLowestNonlinear, 2}, {CpcField::kLowest, 3},
                                                            {CpcField::kDesired, 4}, {CpcField::kEnable, 5}, {CpcField::kAutonomous, 6}, {CpcField::kEnergyPreference, 7}};
            for (const auto& [f, offset] : fields) c[i][f] = {at(offset), 0, true};
            const uint8_t values[8] = {static_cast<uint8_t>(i == 1 ? 0 : 200), 150, 60, 10, 33, 0, 0, 0};
            memcpy(p.regs + i * 8, values, 8);
        }
        CHECK(start_cpc(r, c, 3, kBalanced) == 2 && !c[1].running && c[0].autonomous && c[2].autonomous);
        CHECK(p.regs[4] == 0 && p.regs[5] == 1 && p.regs[6] == 1 && p.regs[7] == kBalanced && p.regs[23] == kBalanced && p.regs[12] == 33 && p.regs[13] == 0);
        CHECK(p.reads == 2 && p.writes == 3);
    }
    Model m;
    Registers r(m.access());
    Cpc c;
    CHECK(c.parse(reader(cpc_object(false, 23, 0))) && !start_cpc(r, &c, 1, 0) && !word(m, 12)); // no lowest performance
    CHECK(c.parse(reader(cpc_object(false, 23, 160))) && !start_cpc(r, &c, 1, 0));               // above the nominal one
    CHECK(c.parse(reader(cpc_object(false, 6))) && !start_cpc(r, &c, 1, 0));                     // nothing to ask for a speed
    CHECK(!c.parse(reader(cpc_object(false, 23, 10, 1))));
    acpi::Writer cut = cpc_object(false);
    CHECK(!c.parse({cut.out.data(), cut.out.size() - 30}));
}

// --- _PSS and K8 ---

struct StateRow { uint32_t mhz, latency, control, status; };
static acpi::Writer pss_object(const std::vector<StateRow>& rows) {
    acpi::Writer w;
    w.package(static_cast<uint32_t>(rows.size()));
    for (const StateRow& s : rows) w.package(6).num(s.mhz).num(1000).num(s.latency).num(10).num(s.control).num(s.status);
    return w;
}
static acpi::Writer pct_object(const Register& control, const Register& status) {
    acpi::Writer w;
    w.package(2);
    reg(w, control), reg(w, status);
    return w;
}
static acpi::Writer psd_object(uint32_t domain, uint32_t type, uint32_t cpus) {
    acpi::Writer w;
    w.package(1).package(5).num(5).num(0).num(domain).num(type).num(cpus);
    return w;
}

static void test_pss() {
    usr::Vec<PState> s;
    CHECK(parse_pss(reader(pss_object({{3000, 10, 1, 1}, {0, 0, 0, 0}, {2000, 10, 2, 2}, {2000, 10, 3, 3}, {1000, 10, 4, 4}, {0xFFFF, 0, 0, 0}})), s));
    CHECK(s.size() == 3 && s[0].index == 0 && s[1].index == 2 && s[2].index == 4 && s[2].control == 4);
    const auto pick = [&](uint32_t first, uint32_t mhz) { return choose_pstate(s.data(), s.size(), first, mhz); };
    CHECK(pick(0, 0) == 2 && pick(0, 1000) == 2 && pick(0, 1001) == 1 && pick(0, 2001) == 0 && pick(0, ~0u) == 0);
    CHECK(pick(1, 3000) == 1 && pick(2, 3000) == 1 && pick(3, 3000) == 2 && pick(9, 3000) == 2);
    usr::Vec<PState> none;
    acpi::Writer cut = pss_object({{3000, 10, 1, 1}});
    CHECK(!parse_pss(reader(pss_object({})), none) && !parse_pss({cut.out.data(), cut.out.size() - 4}, none) && none.empty());
    Register c, t;
    CHECK(parse_pct(reader(pct_object({1, 8, 0, 0, 0xB2}, {1, 8, 0, 0, 0xB3})), c, t) && c.addr == 0xB2 && t.addr == 0xB3);
    Dependency d;
    CHECK(parse_psd(reader(psd_object(3, Dependency::kAll, 4)), d) && d.domain == 3 && d.shared());
    CHECK(parse_psd(reader(psd_object(3, Dependency::kHardware, 4)), d) && !d.shared() && !parse_psd(reader(psd_object(3, 1, 4)), d));

    using V = CpuFacts::Vendor;
    const auto how = [&](const CpuFacts& f, uint8_t space) { return pstate_method(f, {space, 8, 0, 0, 0xB2}, {space, 8, 0, 0, 0xB3}, s.data(), s.size()); };
    CpuFacts intel{V::kIntel, 6, 23, 10, true}, p4{V::kIntel, 15, 6, 8, true}, k10{V::kAmd, 0x10, 4, 2, false, true}, k8{V::kAmd, 15, 0x43, 2, false, false, true};
    CHECK(how(intel, 0x7F) == PStateMethod::kIntel && how(intel, 1) == PStateMethod::kPort && how(intel, 0) == PStateMethod::kNone);
    CHECK(how(p4, 0x7F) == PStateMethod::kNone && how(p4, 1) == PStateMethod::kNone && how(k10, 0x7F) == PStateMethod::kAmd);
    CHECK(how(k8, 1) == PStateMethod::kNone && how(k8, 0x7F) == PStateMethod::kNone); // the states above are not K8 ones
    CHECK(pstate_method(intel, {1, 8, 0, 0, 0xB2}, {0x7F, 8, 0, 0, 0}, s.data(), s.size()) == PStateMethod::kNone);
}

static x86::CpuidRegs cpuid_of(const char* vendor, uint32_t signature, uint32_t power, uint32_t features, uint32_t leaf) {
    x86::CpuidRegs r{};
    if (leaf == 0) r.a = 7, memcpy(&r.b, vendor, 4), memcpy(&r.d, vendor + 4, 4), memcpy(&r.c, vendor + 8, 4);
    if (leaf == 1) r.a = signature, r.c = features;
    if (leaf == 0x80000000u) r.a = 0x80000008u;
    if (leaf == 0x80000007u) r.d = power;
    return r;
}

// A K8 that checks each change against the rules of the manual, and asks the kernel's filter about it.
struct K8 {
    static constexpr uint32_t kBusy = 20;
    Model m;
    const usr::Vec<PState>& states;
    bool npt;
    uint32_t fid, vid, max_fid, max_vid;
    uint64_t pending_until = 0, stable_at = 0;
    unsigned changes = 0, highest_vco = 0, stuck_after = ~0u;

    static uint32_t fid_of(const PState& s) { return s.control & 0x3F; }
    static uint32_t vid_of(const PState& s) { return (s.control >> 6 & 0x1F) | (s.control >> 27 & 1 ? s.status >> 6 & 0x20 : 0); }

    K8(const usr::Vec<PState>& s, size_t at, bool rev_f) : states(s), npt(rev_f) {
        fid = fid_of(s[at]), vid = vid_of(s[at]);
        max_fid = fid_of(s[0]), max_vid = vid_of(s[0]) - 1; // less than the offset asks for
        m.before = [this](uint32_t, uint8_t space, uint64_t addr, uint32_t bytes, bool write, uint64_t v) {
            CHECK(space == 0x7F && bytes == 8 && addr == (write ? k8::kMsrFidVidCtl : k8::kMsrFidVidStatus));
            const bool pending = m.now < pending_until;
            m.msrs[{0, k8::kMsrFidVidStatus}] = fid | static_cast<uint64_t>(pending) << 31 | max_fid << 16 | static_cast<uint64_t>(vid) << 32 | static_cast<uint64_t>(max_vid) << 48;
            return !write || (!pending && change(v));
        };
    }
    // The highest VID, so the lowest voltage, that this speed works with.
    uint32_t needs(uint32_t f) const {
        size_t i = 0;
        while (i + 1 < states.size() && fid_of(states[i + 1]) >= f) ++i;
        return vid_of(states[i]);
    }
    static x86::CpuidRegs cpuid(void* ctx, uint32_t leaf, uint32_t) {
        return cpuid_of("AuthenticAMD", static_cast<K8*>(ctx)->npt ? 0x00040F32 : 0x00020F71, 6, 0, leaf);
    }
    static bool rdmsr(void* ctx, uint32_t msr, uint64_t* v) {
        Model& m = static_cast<K8*>(ctx)->m;
        return *v = m.msrs[{0, msr}], true;
    }
    bool change(uint64_t v) {
        const uint32_t f = v & 0x3F, i = v >> 8 & 0x3F;
        CHECK(x86::msr_value_ok({this, cpuid, rdmsr}, k8::kMsrFidVidCtl, v));
        CHECK(v >> 16 & 1 && m.now >= stable_at);
        CHECK((f != fid) != (i != vid));
        CHECK(i >= max_vid && (i >= vid || vid - i == 1));
        if (f != fid) {
            CHECK(k8::fid_step_ok(fid, f) && (v >> 32) == 2 * 200 && vid <= needs(f) && vid <= needs(fid));
            CHECK(!(fid & 1) || fid < 8 || f == fid - 1); // odd ones are left downwards
        }
        if (k8::vco(f) > highest_vco) highest_vco = k8::vco(f);
        pending_until = m.now + kBusy, stable_at = pending_until + (f != fid ? 80 : i < vid ? 40 : 0);
        if (++changes > stuck_after) pending_until = ~0ull;
        fid = f, vid = i;
        return true;
    }
};

static uint32_t k8_control(uint32_t fid, uint32_t vid, bool npt) { return 3u << 30 | 2u << 28 | (npt ? 1u << 27 : 0) | 2u << 20 | 2u << 11 | (vid & 0x1F) << 6 | fid; }

static void test_k8() {
    const auto rows = [](std::initializer_list<std::pair<uint32_t, uint32_t>> fid_vid, bool npt) {
        std::vector<StateRow> r;
        for (const auto& [f, v] : fid_vid) r.push_back({800 + 100 * f, 100, k8_control(f, v, npt), npt ? v << 6 | f : 0});
        return r;
    };
    const struct { std::vector<StateRow> rows; bool npt, ok; } tables[] = {
        {rows({{16, 6}, {14, 8}, {12, 10}, {2, 18}}, false), false, true},           // 2400, 2200, 2000, 1000 MHz
        {rows({{24, 8}, {22, 10}, {20, 12}, {10, 18}, {2, 0x21}}, true), true, true}, // VIDs of 6 bits
        {rows({{21, 8}, {19, 0x1F}, {16, 0x20}, {5, 0x21}}, true), true, true},       // odd FIDs
        {rows({{16, 6}, {4, 12}, {2, 18}}, false), false, false},                     // two FIDs of the low table
        {rows({{16, 6}, {8, 12}, {4, 18}}, false), false, false},                     // 1600 MHz is no portal of 1200 MHz
        {rows({{16, 6}, {12, 0x1F}}, false), false, false},                           // no voltage
    };
    const CpuFacts facts{CpuFacts::Vendor::kAmd, 15, 0x43, 2, false, false, true};
    const Register ffh{0x7F, 64, 0, 0, 0};
    for (const auto& t : tables) {
        usr::Vec<PState> s;
        CHECK(parse_pss(reader(pss_object(t.rows)), s) && s.size() == t.rows.size());
        CHECK((pstate_method(facts, ffh, ffh, s.data(), s.size()) == PStateMethod::kK8) == t.ok);
        if (!t.ok) continue;
        for (size_t from = 0; from < s.size(); ++from) {
            for (size_t to = 0; to < s.size(); ++to) {
                K8 cpu(s, from, t.npt);
                Registers r(cpu.m.access());
                CHECK(set_pstate(r, PStateMethod::kK8, ffh, 0, s[to]) && cpu.fid == K8::fid_of(s[to]) && cpu.vid == K8::vid_of(s[to]));
                CHECK((cpu.changes == 0) == (from == to));
                const uint32_t a = k8::vco(K8::fid_of(s[from])), b = k8::vco(K8::fid_of(s[to]));
                CHECK(cpu.highest_vco <= (a > b ? a : b)); // never faster on the way
            }
        }
        // A change that hangs ends the sequence, with the voltage still up.
        K8 cpu(s, s.size() - 1, t.npt);
        Registers r(cpu.m.access());
        cpu.stuck_after = cpu.vid - K8::vid_of(s[0]) + 2; // the first FID change
        const uint64_t from = cpu.m.now;
        CHECK(!set_pstate(r, PStateMethod::kK8, ffh, 0, s[0]) && cpu.m.now - from < 200'000 && cpu.vid <= K8::vid_of(s[0]));
        CHECK(!set_pstate(r, PStateMethod::kK8, ffh, 0, {800 + 100 * 30, 0, k8_control(30, 0, t.npt), 0, 0})); // beyond the limits of the CPU
    }
}

// --- The filter of the kernel ---

struct Msrs {
    const char* vendor;
    uint32_t signature, power, features;
    std::map<uint32_t, uint64_t> msr;
    x86::CpuidSource source() {
        return {this, [](void* c, uint32_t leaf, uint32_t) { const Msrs& m = *static_cast<Msrs*>(c); return cpuid_of(m.vendor, m.signature, m.power, m.features, leaf); },
                [](void* c, uint32_t r, uint64_t* v) { Msrs& m = *static_cast<Msrs*>(c); return m.msr.count(r) ? *v = m.msr[r], true : false; }};
    }
};

static void test_filter() {
    Msrs zen{"AuthenticAMD", 0x00800F11, 0x80, 0, {{0xC0010061, 0x20}}}, old = zen, intel{"GenuineIntel", 0x000106A5, 0, 0x80, {{0x199, 0x100000015ull}}};
    Msrs k8e{"AuthenticAMD", 0x00020F71, 6, 0, {{k8::kMsrFidVidStatus, 0}}};
    CHECK(x86::msr_value_ok(zen.source(), 0xC0010062, 0) && x86::msr_value_ok(zen.source(), 0xC0010062, 2));
    CHECK(!x86::msr_value_ok(zen.source(), 0xC0010062, 3) && !x86::msr_value_ok(zen.source(), 0xC0010062, 1ull << 32));
    old.power = 0;
    CHECK(!x86::msr_value_ok(old.source(), 0xC0010062, 0) && !x86::msr_value_ok(intel.source(), 0xC0010062, 0) && !x86::msr_value_ok(zen.source(), 0x199, 0));
    CHECK(x86::msr_value_ok(intel.source(), 0x199, 0x100000016ull) && !x86::msr_value_ok(intel.source(), 0x199, 0x16) && !x86::msr_value_ok(intel.source(), 0x199, 0x100010016ull));
    intel.features = 0;
    CHECK(!x86::msr_value_ok(intel.source(), 0x199, 0x100000016ull) && x86::msr_value_ok(intel.source(), 0x774, 0x80));

    // At 2000 MHz with VID 10; the limits are 2400 MHz and VID 4.
    const auto ok = [&](uint64_t v, uint32_t pending = 0) {
        k8e.msr[k8::kMsrFidVidStatus] = 12 | pending << 31 | 16 << 16 | 10ull << 32 | 4ull << 48;
        return x86::msr_value_ok(k8e.source(), k8::kMsrFidVidCtl, v);
    };
    CHECK(ok(k8::control(14, 10, 400)) && ok(k8::control(10, 10, 400)) && ok(k8::control(12, 4, 0)) && ok(k8::control(12, 30, 0)));
    CHECK(!ok(k8::control(14, 10, 400), 1) && !ok(k8::control(16, 10, 400)) && !ok(k8::control(14, 9, 400)) && !ok(k8::control(12, 3, 0)));
    CHECK(!ok(k8::control(12, 31, 0)) && !ok(k8::control(14, 10, 400) & ~(1ull << 16)) && !ok(k8::control(14, 10, 400) | 1ull << 20) && !ok(k8::control(12, 42, 0)));
    CHECK(ok(k8::control(2, 10, 400)) && !ok(k8::control(4, 10, 400)));
    k8e.msr[k8::kMsrFidVidStatus] = 16 | 16 << 16 | 18ull << 32 | 4ull << 48;
    CHECK(!x86::msr_value_ok(k8e.source(), k8::kMsrFidVidCtl, k8::control(18, 18, 400)) && !x86::msr_value_ok(k8e.source(), k8::kMsrFidVidCtl, k8::control(16, 9, 0)));
    k8e.msr[k8::kMsrFidVidStatus] = 2 | 16 << 16 | 18ull << 32 | 4ull << 48;
    CHECK(!x86::msr_value_ok(k8e.source(), k8::kMsrFidVidCtl, k8::control(3, 18, 400)) && x86::msr_value_ok(k8e.source(), k8::kMsrFidVidCtl, k8::control(14, 18, 400)));
    k8e.signature = 0x00100F42;
    CHECK(!ok(k8::control(14, 10, 400)));
}

// --- The governor ---

static void test_load() {
    LoadMeter m;
    uint64_t busy = 5000, idle = 7000;
    const auto run = [&](uint32_t percent, uint32_t speed, uint8_t preference = kBalanced) {
        busy += percent * 300, idle += (100 - percent) * 300;
        m.sample(busy, idle), m.judge(speed, 3000, preference);
        return m.needed();
    };
    m.sample(busy, idle);
    CHECK(target_load(kPerformance) == 60 && target_load(kBalanced) == 75 && target_load(255) == 90);
    CHECK(run(0, 1000) == 0 && run(30, 1000) == 400 && run(60, 1000) == 800 && run(90, 1000) == 1200 && run(100, 1000) == 3000);
    // Down by 450 in 30 ms, saving by 1500.
    CHECK(run(50, 3000) == 2550 && run(50, 3000) == 2100 && run(50, 3000) == 2000 && run(0, 3000) == 1550 && run(100, 1800) == 3000);
    CHECK(run(0, 3000, kPowerSave) == 1500 && run(0, 3000, kPowerSave) == 0 && run(50, 3000, kPowerSave) < 2000);
    for (int i = 0; i < 20; ++i) { // bursts of 10 ms every 60 ms keep it above a third of the speed
        run(0, 3000);
        CHECK(run(33, 3000) > 1000);
    }
    run(100, 3000), idle += 10'000'000; // a long sleep
    CHECK(run(0, 3000) == 0);
    // Constant work settles at one of the states and stays there.
    const uint32_t states[] = {3000, 2400, 1800, 1200, 800};
    for (uint32_t work = 50; work < 2700; work += 50) {
        uint32_t speed = 3000, changes = 0;
        for (int i = 0; i < 40; ++i) {
            const uint32_t need = run(work >= speed ? 100 : work * 100 / speed, speed);
            uint32_t next = 3000;
            for (const uint32_t s : states) if (s >= need) next = s;
            if (i >= 20) changes += next != speed;
            speed = next;
        }
        CHECK(changes == 0 && speed > work);
    }
    std::string seen;
    const std::string text = "state0 C1 latency_us=1\ncpu0 busy_us=12 idle_us=34 brief_us=7 wake=5 C1=1/2ms\ncpu11 busy_us=5000000000 idle_us=0 wake=1\ncpu2 wake=3\n";
    each_cpu_time(text.data(), text.data() + text.size(), [&](uint32_t c, uint64_t b, uint64_t i, uint64_t w) {
        seen += std::to_string(c) + ":" + std::to_string(b) + "/" + std::to_string(i) + "/" + std::to_string(w) + " ";
    });
    CHECK(seen == "0:12/34/7 11:5000000000/0/0 ");
    CHECK(waiting(7, kPerformance) == 7 && waiting(7, kBalanced) == 7 && waiting(7, kPowerSave) == 0);
}

// --- All of it, with four CPUs ---

static std::map<std::string, std::vector<uint8_t>> objects;
static std::vector<std::string> calls;
static uint32_t turbo_percent; // of the nominal speed
static uint64_t cycles;

int32_t acpi::Client::eval(const char* parent, const char* name, const Writer* args) {
    calls.push_back(std::string(parent) + "." + name);
    (void)args;
    reply_.clear();
    const auto i = objects.find(calls.back());
    if (i == objects.end()) return abi::kErrNoEnt;
    reply_.append(i->second.data(), i->second.size());
    return 0;
}
bool acpi::Client::eval_int(const char* parent, const char* name, uint64_t* out) { return eval(parent, name) == 0 && reply().next_int(*out); }
power::CpuPerf::CpuPerf(abi::IoRing& ring) : ring_(ring) {}
bool power::CpuPerf::counters(uint32_t, uint64_t& actual, uint64_t& base) const {
    if (!turbo_percent) return false;
    cycles += 1000;
    return base = cycles, actual = cycles * turbo_percent / 100, true;
}

static void object(const std::string& name, const acpi::Writer& w) { objects[name].assign(w.out.begin(), w.out.end()); }

struct Machine4 {
    Model m;
    abi::IoRing ring{};
    acpi::Client client{ring};
    CpuPerf counters{ring};
    Processors processors;
    FirmwarePerf control{client, m.access(), counters};
    acpi::Fadt fadt;
    CpuFacts facts{.vendor = CpuFacts::Vendor::kIntel, .family = 6, .model = 23, .stepping = 10,
                   .perf_ctl = true, .steady_tsc = true, .steady_clock = true};
    usr::Vec<char> pcct;
    uint64_t busy[4]{}, idle[4]{}, brief[4]{};

    Machine4() {
        objects.clear(), calls.clear(), turbo_percent = 0;
        for (uint32_t i = 0; i < 4; ++i) {
            const std::string n = path(i);
            Processor p;
            p.cpu = 3 - i, p.package = p.cpu / 2, p.path = static_cast<uint32_t>(processors.names.size()); // another order than the kernel's
            processors.names.append(n.c_str(), n.size() + 1);
            processors.list.push(p);
        }
        Processor absent;
        processors.list.push(absent);
    }
    static std::string path(uint32_t i) { return "\\_SB.C00" + std::to_string(i); }
    void pss(const Register& control_reg, const std::vector<StateRow>& rows, bool shared = true) {
        for (uint32_t i = 0; i < 4; ++i) {
            object(path(i) + "._PCT", pct_object(control_reg, control_reg));
            object(path(i) + "._PSS", pss_object(rows));
            if (shared) object(path(i) + "._PSD", psd_object(i / 2, i / 2 ? Dependency::kAny : Dependency::kAll, 2));
        }
    }
    Method load(uint8_t preference = kBalanced) { return control.load(processors, pcct, fadt, facts, preference); }
    usr::Vec<char> times() {
        std::string t;
        for (uint32_t i = 0; i < 4; ++i) t += "cpu" + std::to_string(i) + " busy_us=" + std::to_string(busy[i]) + " idle_us=" + std::to_string(idle[i]) + " brief_us=" + std::to_string(brief[i]) + " wake=1\n";
        usr::Vec<char> v;
        v.append(t.data(), t.size());
        return v;
    }
    void step(uint32_t a, uint32_t b, uint32_t c, uint32_t d) {
        const uint32_t load[] = {a, b, c, d};
        for (uint32_t i = 0; i < 4; ++i) busy[i] += load[i] * 300, idle[i] += (100 - load[i]) * 300;
        control.step(times());
    }
    std::string speeds() {
        std::string s;
        for (uint32_t i = 0; i < 4; ++i) s += std::to_string(control.speed(i)) + " ";
        return s;
    }
    std::string ports() {
        std::string s;
        for (uint32_t i = 0; i < 4; ++i) s += std::to_string(m.ports[{i, 0x80}]) + " ";
        return s;
    }
};

// CPU a is busy for `load` percent of the interval and sleeps briefly for the rest.
static void exchange(Machine4& t, uint32_t a, uint32_t load) {
    t.brief[a] += (100 - load) * 300;
    uint32_t l[4]{};
    l[a] = load;
    t.step(l[0], l[1], l[2], l[3]);
}

static const std::vector<StateRow> kRows = {{3000, 10, 0x11, 0}, {2000, 10, 0x22, 0}, {1000, 10, 0x33, 0}};
static const Register kPort{1, 8, 0, 0, 0x80}, kMsr{0x7F, 64, 0, 0, 0};

static void test_control() {
    using Need = FirmwarePerf::Need;
    for (const uint8_t preference : {kBalanced, kPowerSave}) { // an exchange with another CPU
        Machine4 t;
        t.pss(kPort, kRows);
        CHECK(t.load(preference) == Method::kPss);
        t.control.begin(t.times());
        t.step(0, 0, 0, 0);
        exchange(t, 0, 40), exchange(t, 0, 40);
        CHECK(t.speeds() == (preference == kBalanced ? "3000 3000 1000 1000 " : "1000 1000 1000 1000 "));
        t.step(40, 0, 0, 0), t.step(40, 0, 0, 0), t.step(40, 0, 0, 0);
        CHECK(t.speeds() == (preference == kBalanced ? "2000 2000 1000 1000 " : "1000 1000 1000 1000 "));
    }
    { // a second object for each CPU
        Machine4 t;
        t.pss(kPort, kRows, false);
        const size_t n = t.processors.list.size();
        for (size_t i = 0; i < n; ++i) t.processors.list.push(power::Processor(t.processors.list[i]));
        CHECK(t.load() == Method::kPss && t.control.cpus() == 4);
        t.control.begin(t.times());
        t.step(0, 0, 0, 0), t.step(100, 0, 0, 100);
        CHECK(t.speeds() == "3000 1000 1000 3000 " && t.ports() == "17 51 51 17 ");
    }
    {
        Machine4 t;
        t.pss(kPort, kRows);
        t.fadt.smi_command = 0xB2, t.fadt.pstates = 0x77;
        CHECK(t.load() == Method::kPss && t.control.cpus() == 4 && t.ports() == "17 17 17 17 " && t.speeds() == "3000 3000 3000 3000 ");
        unsigned told = 0;
        for (const auto& [at, v] : t.m.ports) told += at.second == 0xB2 && v == 0x77;
        CHECK(told == 1 && t.control.need() == Need::kTime);
        t.control.begin(t.times());
        t.step(0, 0, 0, 0);
        CHECK(t.speeds() == "1000 1000 1000 1000 " && t.ports() == "51 51 51 51 " && t.control.need() == Need::kLoad);
        // CPUs 2 and 3 are one domain, which follows the busier of them.
        t.step(0, 10, 100, 0);
        CHECK(t.speeds() == "1000 1000 3000 3000 " && t.ports() == "51 51 17 17 " && t.control.need() == Need::kTime);
        const unsigned writes = t.m.writes;
        t.step(0, 10, 100, 0);
        CHECK(t.m.writes == writes); // nothing to change, nothing written
        t.step(0, 0, 45, 0), t.step(0, 0, 45, 0);
        CHECK(t.speeds() == "1000 1000 3000 3000 "); // gradually
        t.step(0, 0, 45, 0);
        CHECK(t.speeds() == "1000 1000 2000 2000 ");
        // The firmware allows less.
        acpi::Writer ppc;
        for (uint32_t i = 0; i < 4; ++i) object(Machine4::path(i) + "._PPC", ppc.out.empty() ? ppc.num(1) : ppc);
        t.step(0, 0, 100, 0);
        CHECK(t.speeds() == "1000 1000 3000 3000 ");
        calls.clear();
        t.control.limits_changed();
        unsigned answers = 0;
        for (const std::string& c : calls) answers += c.size() > 5 && c.substr(c.size() - 5) == "._OST";
        CHECK(t.speeds() == "1000 1000 2000 2000 " && answers == 4);
        t.step(100, 0, 100, 0);
        CHECK(t.speeds() == "2000 2000 2000 2000 ");
        CHECK(t.control.set(kPerformance));
        PerfRange r;
        CHECK(t.control.need() == Need::kNothing && t.control.range(0, r) && r.highest == 2000 && r.nominal == 3000 && r.lowest == 1000);
        CHECK(t.control.preference() == 0 && t.ports() == "34 34 34 34 " && !t.control.range(4, r));
        CHECK(t.control.set(kPowerSave));
        t.control.begin(t.times());
        t.step(0, 0, 0, 0), t.step(0, 0, 0, 0);
        CHECK(t.control.need() == Need::kLoad && t.speeds() == "1000 1000 1000 1000 ");
        CHECK(t.control.set(kPerformance) && t.speeds() == "2000 2000 2000 2000 "); // at once
    }
    {   // Writes fail on one CPU: its domain is given up in the end, and the other one goes on.
        Machine4 t;
        t.pss(kPort, kRows);
        CHECK(t.load() == Method::kPss);
        t.control.begin(t.times());
        t.m.before = [](uint32_t cpu, uint8_t, uint64_t, uint32_t, bool, uint64_t) { return cpu != 0; };
        t.step(0, 0, 0, 0);
        CHECK(t.control.need() == Need::kTime && t.control.given_up() == 0);
        for (int i = 0; i < 12; ++i) t.step(0, 0, 100, 0);
        CHECK(t.control.given_up() == 2 && t.control.need() == Need::kTime && t.control.speed(3) == 3000);
        for (int i = 0; i < 5; ++i) t.step(0, 0, 0, 0);
        CHECK(t.control.need() == Need::kLoad);
    }
    {   // MSRs; a clock that depends on the speed; nothing that works at all
        Machine4 t;
        t.pss(kMsr, kRows);
        for (uint32_t i = 0; i < 4; ++i) t.m.msrs[{i, 0x199}] = 0x100000000ull;
        t.facts.steady_clock = false;
        CHECK(t.load() == Method::kNone && t.m.writes == 0 && t.control.problem());
        t.facts.steady_clock = true;
        CHECK(t.load() == Method::kPss);
        for (uint32_t i = 0; i < 4; ++i) CHECK((t.m.msrs[{i, 0x199}] == 0x100000011ull));
        t.m.before = [](uint32_t, uint8_t, uint64_t, uint32_t, bool, uint64_t) { return false; };
        CHECK(t.load() == Method::kNone);
    }
    {   // Zen 1: each CPU for itself, whatever _PSD says. Zen 3 and later follow it.
        Machine4 t;
        t.pss(kMsr, {{3000, 10, 0, 0}, {2000, 10, 1, 1}, {1000, 10, 2, 2}});
        t.facts = {.vendor = CpuFacts::Vendor::kAmd, .family = 0x17, .model = 1, .stepping = 1,
                   .hw_pstates = true, .steady_tsc = true, .steady_clock = true};
        const auto all = [&] {
            std::string s;
            for (uint32_t i = 0; i < 4; ++i) s += std::to_string(t.m.msrs[{i, 0xC0010062}]) + " ";
            return s;
        };
        CHECK(t.load() == Method::kPss && all() == "0 0 0 0 ");
        t.control.begin(t.times());
        t.step(0, 0, 0, 0), t.step(0, 0, 100, 60);
        CHECK(all() == "2 2 0 2 ");
        t.facts.family = 0x19;
        CHECK(t.load() == Method::kPss);
        t.control.begin(t.times());
        t.step(0, 0, 0, 0), t.step(0, 0, 100, 60);
        CHECK(all() == "2 2 0 0 ");
        // At 130 % of the nominal speed, a load of 60 % is more than the nominal speed less the margin can do.
        t.step(0, 0, 60, 0), t.step(0, 0, 60, 0), t.step(0, 0, 60, 0);
        CHECK(t.control.speed(2) == 3000);
        for (int i = 0; i < 3; ++i) t.step(0, 0, 45, 0);
        CHECK(t.control.speed(2) == 2000);
        turbo_percent = 130;
        t.step(0, 0, 100, 0);
        for (int i = 0; i < 4; ++i) t.step(0, 0, 45, 0);
        CHECK(t.control.speed(2) == 3000);
    }
    {   // _CPC comes first, with fields of one CPU next to each other in memory
        Machine4 t;
        t.pss(kPort, kRows);
        for (uint32_t i = 0; i < 4; ++i) {
            acpi::Writer w;
            w.package(23).num(23).num(3);
            for (uint32_t k = 0; k < 21; ++k) {
                if (k < 4) w.num(k == 0 ? 220 : k == 1 ? 160 : k == 2 ? 80 : 20);
                else reg(w, k == 5 ? Register{0, 16, static_cast<uint8_t>(i & 1 ? 16 : 0), 3, i / 2 * 4} : Register{});
            }
            object(Machine4::path(i) + "._CPC", w);
        }
        for (uint32_t i = 0; i < 4; ++i) objects.erase(Machine4::path(i) + "._PSD");
        const auto desired = [&] { // by kernel CPU
            std::string s;
            for (uint32_t c = 0; c < 4; ++c) s += std::to_string(get<uint16_t>(t.m.mem + (3 - c) * 2)) + " ";
            return s;
        };
        CHECK(t.load() == Method::kCpc && desired() == "220 220 220 220 ");
        t.control.begin(t.times());
        t.step(0, 0, 0, 0), t.step(0, 0, 100, 94);
        CHECK(desired() == "80 80 220 100 " && t.control.need() == Need::kTime);
        objects.erase(Machine4::path(2) + "._CPC"); // not on all CPUs
        CHECK(t.load() == Method::kPss);
    }
}

static void test_topology() {
    usr::Vec<abi::CpuTopo> topo;
    unsigned i = 0;
    CHECK(read_topology(topo, [&](const char* path, usr::Vec<char>& one) {
        CHECK(path == "/dev/cpu/cpu" + std::to_string(i) + "/topology");
        one.clear();
        if (i == 4) return false;
        const std::string line = "cpu=" + std::to_string(i) + " hwid=0x" + std::to_string(2 * i) + " package=" + std::to_string(i / 2) + "\n";
        ++i;
        return one.append(line.c_str(), line.size() + 1);
    }));
    CHECK(topo.size() == 4);
    for (size_t j = 0; j < topo.size(); ++j)
        CHECK(topo[j].cpu == j && topo[j].hw_id == 2 * j && topo[j].package == j / 2);
}

int test_cpu_speed() {
    test_topology();
    test_registers();
    test_channels();
    test_cpc();
    test_pss();
    test_k8();
    test_filter();
    test_load();
    test_control();
    return fails;
}
