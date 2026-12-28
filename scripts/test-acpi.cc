// Host test of the ACPI interpreter, resources, embedded controller and events, and of the x86 idle state rules.
// test-cpu-speed.cc adds the speed control of the CPUs.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// test-acpi TABLE: TABLE is test-acpi.asl compiled with iasl.

#include <cstring>
#include "acpi/client/brightness.h"
#include "acpi/core/eee_panel.h"
#include "acpi/core/events.h"
#include "acpi/core/pci_routes.h"
#include "hal/common/x86_idle.h"
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

void* usr::malloc(size_t n) { return ::malloc(n); }
void  usr::free(void* p) { ::free(p); }

using namespace acpi;

int test_cpu_speed();

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); ++fails; } } while (0)

// --- Machine with an embedded controller and a block of general purpose events ---

extern Ec ec;
extern Machine m;

struct Hw {
    uint8_t ram[256]{}, cmd = 0, addr = 0, out = 0;
    int stage = 0, ibf = 0;
    bool obf = false;
    std::deque<uint8_t> q;
    uint32_t sts = 0, en = 0, level = 0;
    uint16_t pm1s = 0, pm1e = 0, pm1c = 0;
    int locks = 0, maxlock = 0, buttons = 0, smi = 0;
    std::vector<uint64_t> notes;
    uint32_t status() { return sts | level | (q.empty() ? 0 : 1u << 0x17); }
} h;

static void ec_command(uint8_t v) {
    CHECK(!h.ibf);
    h.cmd = v, h.stage = 1, h.ibf = 2;
    if (v != 0x84) return;
    h.out = h.q.empty() ? 0 : h.q.front(), h.obf = true;
    if (!h.q.empty()) h.q.pop_front();
}

static void ec_data(uint8_t v) {
    CHECK(!h.ibf);
    h.ibf = 1;
    if (h.stage == 1) {
        h.addr = v, h.stage = 2;
        if (h.cmd == 0x80) h.out = h.ram[v], h.obf = true;
    } else if (h.stage == 2 && h.cmd == 0x81) {
        h.ram[h.addr] = v, h.stage = 0;
    }
}

static bool access(void*, Space s, uint64_t a, uint32_t n, bool w, uint64_t* v) {
    if (s == kEmbeddedControl) {
        uint8_t b = static_cast<uint8_t>(*v);
        const bool ok = n == 1 && ec.access(m, a, w, &b);
        return *v = b, ok;
    }
    if (s == kPciConfig) { // 00:1c.0 is a bridge to bus 2, 00:1c.1 is absent
        const uint64_t fn = a >> 16, reg = a & 0xFFFF;
        *v = fn == 0xE1 ? 0xFF : reg == 0x0E ? (fn == 0xE0 ? 0x81 : 0) : reg == 0x19 && fn == 0xE0 ? 2 : 0;
        return n == 1 && !w;
    }
    if (s != kSystemIo) return false;
    if (a >= 0x500 && a < 0x508) {
        const uint32_t i = static_cast<uint32_t>(a - 0x500), at = 8 * (i & 3), byte = static_cast<uint32_t>(*v & 0xFF) << at;
        if (!w) *v = ((i < 4 ? h.status() : h.en) >> at) & 0xFF;
        else if (i < 4) h.sts &= ~byte;
        else h.en = (h.en & ~(0xFFu << at)) | byte;
        return true;
    }
    switch (a) {
    case 0x66:
        if (w) return ec_command(static_cast<uint8_t>(*v)), true;
        *v = (h.obf ? 1 : 0) | (h.ibf ? 2 : 0) | (h.q.empty() ? 0 : 0x20);
        if (h.ibf) --h.ibf;
        return true;
    case 0x62:
        if (w) return ec_data(static_cast<uint8_t>(*v)), true;
        CHECK(h.obf);
        return *v = h.out, h.obf = false, true;
    case 0xA1: return false; // belongs to the kernel
    case 0xB2: return h.smi = static_cast<int>(*v), h.pm1c |= 1, w;
    case 0x404: return *v = h.pm1c, !w;
    case 0x400: return w ? h.pm1s &= static_cast<uint16_t>(~*v) : *v = h.pm1s, true;
    case 0x402: return w ? h.pm1e = static_cast<uint16_t>(*v) : *v = h.pm1e, true;
    }
    printf("unexpected port 0x%llx\n", static_cast<unsigned long long>(a));
    return ++fails, false;
}

static uint64_t g_clock;
Ec ec;
Machine m{nullptr, access, [](void*, uint64_t) {}, [](void*) -> uint64_t { return g_clock += 1000; },
          [](void*, const Node*, uint64_t v) { h.notes.push_back(v); },
          [](void*, bool take) { h.locks += take ? 1 : -1; if (h.locks > h.maxlock) h.maxlock = h.locks; }};

static void test_events(Aml& a) {
    Fadt fa;
    fa.pm1_event[0] = {1, 0x400, 4}, fa.pm1_control[0] = {1, 0x404, 2}, fa.gpe[0] = {1, 0x500, 8};
    fa.smi_command = 0xB2, fa.enable = 0xA0;
    ec.node = a.find("\\_SB.EC0"), ec.data = {1, 0x62, 1}, ec.command = {1, 0x66, 1}, ec.gpe = 0x17, ec.locked = true;
    Events e(a, m, fa, ec, [](void*, Events::Button b) { h.buttons += b == Events::Button::kPower ? 1 : 100; });
    constexpr uint32_t kOn = 1u << 3 | 1u << 5 | 1u << 0x17; // not 8, which only wakes the machine
    CHECK(e.take_hardware() && h.smi == 0xA0);
    CHECK(e.enable() && h.en == kOn && h.pm1e == 0x300 && e.count() == 3);
    CHECK(e.can_check() && e.check_enables(false));
    h.en |= 1u << 22;
    h.q = {0xFF};
    e.suspend();
    e.handle();
    CHECK(e.check_enables(true) && h.en == ((kOn & ~(1u << 0x17)) | (1u << 22)));
    CHECK(h.pm1e == 0x300 && !h.q.empty());
    e.resume();
    CHECK(h.en == kOn && h.q.empty() && e.check_enables(false));

    Ec shared = ec;
    shared.gpe = 8; // BED0 declares this line as a wake source through S4
    Events wake(a, m, fa, shared, nullptr);
    CHECK(wake.enable());
    wake.suspend();
    CHECK(h.en & (1u << 8));
    e.resume();
    h.en = 1u << 9; h.pm1e = 0x400; h.sts = 1u << 3;
    CHECK(!e.check_enables(false) && h.en == (1u << 9) && h.pm1e == 0x400);
    CHECK(e.check_enables(true) && e.check_enables(false));
    CHECK(h.en == (kOn | (1u << 9)) && h.pm1e == 0x700 && h.sts == (1u << 3));
    h.en = kOn; h.pm1e = 0x300; h.sts = 0;
    h.ram[0x11] = 0x34, h.ram[0x12] = 0x12;
    uint64_t v = 0;
    CHECK(a.eval_int(a.find("\\_SB.EC0.RD"), &v) && v == 0x1234 && h.maxlock >= 1 && h.locks == 0);
    static std::vector<uint8_t> queries;
    e.after_query = [](uint8_t q, const char* error) {
        CHECK(!error);
        queries.push_back(q);
    };
    h.q = {0x05, 0x1A};
    e.handle();
    CHECK(queries.size() == 2 && queries[0] == 0x05 && queries[1] == 0x1A);
    CHECK(h.q.empty() && h.notes.size() == 1 && h.notes[0] == 0x1234 && h.ram[0x13] == 0x08);
    h.sts |= 1u << 5 | 1u << 8;
    e.handle();
    CHECK(h.sts == 1u << 8);
    h.sts |= 1u << 3, h.pm1s = 0x100;
    e.handle();
    CHECK(h.sts == 1u << 8 && h.buttons == 1 && !h.pm1s);
    CHECK(a.eval_int(a.find("\\LOG"), &v) && v == 0xEA53);
    h.level = 1u << 3; // a line that stays active must not hold the service
    e.handle();
    CHECK(h.en == kOn && h.locks == 0);
}

static void test_brightness() {
    uint8_t header[] = "DSDT\x96\x8c\0\0\2\x93" "A1414\0A1414000\0\0\0\0";
    CHECK(eee_indexed_panel(header, sizeof(header)));
    CHECK(!eee_indexed_panel(header, 27));
    header[9] ^= 1;
    CHECK(!eee_indexed_panel(header, sizeof(header)));
    CHECK(eee_panel_step(0x0d, 5) == 6 && eee_panel_step(0x0b, 6) == 5);
    CHECK(eee_panel_step(0x0b, 0) < 0 && eee_panel_step(0x0d, 15) < 0);
    CHECK(eee_panel_step(0x0d, 100) < 0 && eee_panel_step(0x11, 5) < 0);
    Writer bcl;
    bcl.package(16);
    for (int v : {51, 47, 42, 38, 34, 30, 27, 25, 22, 20, 16, 13, 10, 8, 5, 1}) bcl.num(v);
    Brightness levels;
    CHECK(levels.load({bcl.out.data(), bcl.out.size()}));
    CHECK(!levels.supported[51] && !levels.supported[47]);
    CHECK(levels.step(5, 1) == 8 && levels.step(5, -1) == 1);
    CHECK(levels.step(42, 1) == 42 && levels.step(1, -1) == 1);
    Brightness bad;
    CHECK(!bad.load({bcl.out.data(), bcl.out.size() - 1}));
    Writer invalid;
    invalid.package(3).num(1).num(2).num(101);
    CHECK(!bad.load({invalid.out.data(), invalid.out.size()}));

    uint8_t descriptor[20] = {0x72, 0x0f, 0xbc, 0xab, 0xa1, 0x8e, 0xd1, 0x11, 0, 0xa0,
                              0xc9, 6, 0x29, 0x10, 0, 0, 0xd2, 0, 1, 8};
    const auto event = [&] {
        Writer w;
        w.data(abi::kAcpiBuffer, descriptor, sizeof(descriptor));
        return eeepc_event({w.out.data(), w.out.size()});
    };
    CHECK(event() == 0xd2);
    descriptor[19] = 0;
    CHECK(event() == -1);
    descriptor[19] = 8;
    descriptor[0] ^= 1;
    CHECK(event() == -1);

    uint64_t code = 0;
    const auto parse = [&](const char* line) { return notification(line, line + strlen(line), "\\AMW0", code); };
    CHECK(parse("\\AMW0 0xd2") && code == 0xd2);
    CHECK(!parse("\\AMW01 0xd2") && !parse("\\AMW0 0x1d2") && !parse("\\AMW0 0x") && !parse("\\AMW0 0xdg"));
    BrightnessKeys keys{5, true};
    CHECK(keys.target(levels, true, 0x88, 5) == 5 && keys.source == -1);
    CHECK(keys.target(levels, true, 0x12, 5) == 8);
    keys.last = 8;
    CHECK(keys.target(levels, false, 0x86, 8) == 8); // second source
    CHECK(keys.target(levels, true, 0x21, 8) == 5);
    CHECK(keys.target(levels, true, 0x21, 5) == 5 && !keys.apply); // BIOS stepped
    keys.last = 5;
    CHECK(keys.target(levels, true, 0x12, 5) == 5);
    BrightnessKeys video{5, true}, watch{5, false};
    CHECK(video.target(levels, false, 0x87, 5) == 1 && watch.target(levels, false, 0x86, 5) == 5);
}

static void test_devices(Aml& a) {
    Node* const d = a.find("\\_SB.DEV0");
    CHECK(d && has_id(a, d, "KRNL0001") && has_id(a, d, "PNP0C02") && has_id(a, d, "KRNL0002") && !has_id(a, d, "PNP0C03"));
    Text methods;
    display_methods(methods, a, d);
    CHECK(!methods.size());
    display_methods(methods, a, a.find("\\_SB.HKEY"));
    CHECK(std::string(methods.data(), methods.size()) == "_BQC PBLG PBLS");
    uint64_t level = 0;
    CHECK(a.eval_int(a.find("\\_SB.HKEY.LEVL"), &level) && level == 5);
    const Ptr crs = a.eval(a.child(d, "_CRS"));
    std::string got;
    CHECK(crs && each_resource(crs->bytes.data(), crs->bytes.size(), [&](const Resource& r) {
        char b[96];
        snprintf(b, sizeof(b), "%d:%llx+%llx/%d%d%d;", static_cast<int>(r.kind), static_cast<unsigned long long>(r.base),
                 static_cast<unsigned long long>(r.len), r.level, r.low, r.shared);
        got += b;
    }));
    CHECK(got.find("0:5+") == 0 && got.find("/111;") != std::string::npos && got.find(":300+8/") != std::string::npos &&
          got.find(":fed00000+400/") != std::string::npos && got.find(":20+") != std::string::npos);
    const Ptr n = a.make_int(15), s = a.make_int(7);
    Ptr r = a.eval(a.child(d, "FIB"), &n, 1);
    CHECK(r && a.to_int(r) == 610);
    const Ptr two[] = {n, s};
    r = a.eval(a.child(d, "SWAP"), two, 2);
    CHECK(r && a.to_int(r) == 7);
    CHECK(!a.eval(a.child(d, "SPIN")) || a.error());
    CHECK(a.eval(a.child(d, "FIB"), &n, 1) && !a.error()); // and works again after the error
}

static void test_references(Aml& a) {
    const Ptr r = a.eval(a.find("\\REFS"));
    CHECK(r && r->type == Type::kPkg && r->items.size() == 3);
    if (!r || r->items.size() != 3) return;
    const auto is = [&](size_t i, std::vector<uint8_t> want) {
        const Obj& o = *r->items[i];
        return o.type == Type::kBuf && std::vector<uint8_t>(o.bytes.begin(), o.bytes.end()) == want;
    };
    CHECK(is(0, {'L', 'I', 'O', 'N', 5}) && is(1, {'L', 'I', 'O', 'N', 5}) && is(2, {0, 0x34, 0x12, 0}));
}

static std::string routes(Aml& a, std::string* problems) {
    usr::Vec<abi::PciIrqRoute> r;
    Text log;
    CHECK(pci_routes(a, m, r, log));
    problems->assign(log.data() ? log.data() : "", log.size());
    std::string s;
    for (const abi::PciIrqRoute& x : r) {
        char b[64];
        snprintf(b, sizeof(b), "%02x:%02x%c %u%s%s;", x.bus, x.slot, 'A' + x.pin - 1, x.line, x.flags & abi::kPciIrqLevel ? "L" : "E",
                 x.flags & abi::kPciIrqLow ? "-" : "+");
        s += b;
    }
    return s;
}

static void test_pci_routes(Aml& a) {
    std::string problems;
    // A is off and gets the line nobody uses, B keeps its own, C has one it does not offer. Pin 4 does not exist.
    const std::string links = routes(a, &problems);
    CHECK(links == "00:1dA 10L-;00:1aB 11L+;00:1aC 17E-;00:1aD 10L-;02:00A 16L-;");
    CHECK(problems == "\\_SB.LNKD: cannot be set, region access io w a1\n\\_SB.PCI0._PRT: wrong entry\n");
    uint64_t v = 0;
    CHECK(a.eval_int(a.find("\\PRTA"), &v) && v == 10 && a.eval_int(a.find("\\PRTB"), &v) && v == 11 && a.eval_int(a.find("\\PRTC"), &v) && v == 17);
    const Ptr apic = a.make_int(1);
    (void)a.eval(a.find("\\_PIC"), &apic, 1);
    CHECK(routes(a, &problems) == "00:1dA 23L-;00:1aB 21L-;02:00A 16L-;" && problems.empty());
}

// --- Idle states ---

namespace x86 = hal::x86;

struct Cpu {
    const char* vendor;
    uint32_t sig, ecx1, l5c, l5d, l6a, e7d;
};

static x86::CpuidRegs cpuid(void* p, uint32_t leaf, uint32_t) {
    const Cpu& c = *static_cast<Cpu*>(p);
    x86::CpuidRegs r{};
    switch (leaf) {
    case 0: r.a = 0x16, memcpy(&r.b, c.vendor, 4), memcpy(&r.d, c.vendor + 4, 4), memcpy(&r.c, c.vendor + 8, 4); break;
    case 1: r.a = c.sig, r.c = c.ecx1; break;
    case 5: r.c = c.l5c, r.d = c.l5d; break;
    case 6: r.a = c.l6a; break;
    case 0x80000000u: r.a = 0x80000008u; break;
    case 0x80000007u: r.d = c.e7d; break;
    }
    return r;
}

static std::string states(const x86::IdleStates& s) {
    std::string t;
    hal::IdleState i;
    for (uint32_t n = 0; s.get(n, &i); ++n) t += std::string(i.name) + " ";
    return t;
}

static void test_idle() {
    using S = hal::IdleStateSpec;
    using Use = x86::IdleStates::Use;
    const S c1{"C1", 1, 1, 0, S::kMwait, false}, io{"C2", 100, 300, 0x414, S::kIoPort, true}, late{"C3", 50, 60, 0x415, S::kIoPort, true};
    const auto with = [](Cpu& c, Use use, auto&& check) {
        const x86::CpuidSource src{&c, cpuid, nullptr};
        x86::IdleStates s;
        s.init(src, use);
        check(s);
    };
    Cpu zen{"AuthenticAMD", 0x00A20F10, 8, 3, 0x11, 4, 0x100}, k10{"AuthenticAMD", 0x00100F42, 8, 3, 0, 0, 0x100};
    Cpu haswell{"GenuineIntel", 0x00040651, 8, 3, 0x11142120, 4, 0x100}, vm{"GenuineIntel", 0x00040651, 0, 0, 0, 4, 0x100};
    with(zen, Use::kAuto, [&](x86::IdleStates& s) {
        CHECK(states(s) == "C1 " && !s.add_firmware(c1) && s.add_firmware(io) && !s.add_firmware(late) && states(s) == "C1 C2 ");
    });
    with(zen, Use::kNoMwait, [&](x86::IdleStates& s) { CHECK(states(s) == "HLT "); });
    with(k10, Use::kAuto, [&](x86::IdleStates& s) { CHECK(states(s) == "HLT " && !s.add_firmware(io)); });
    with(haswell, Use::kAuto, [&](x86::IdleStates& s) { CHECK(states(s) == "C1 C1E C3 C6 C7s C8 C9 C10 " && !s.add_firmware(io)); });
    with(vm, Use::kAuto, [&](x86::IdleStates& s) { CHECK(states(s) == "HLT "); });
}

static bool answers_osi(Aml& a, const char* system) {
    Ptr name = a.make(Type::kStr);
    name->bytes.append(reinterpret_cast<const uint8_t*>(system), strlen(system));
    const Ptr r = a.eval(a.find("\\_OSI"), &name, 1);
    return a.to_int(r) != 0;
}

static void test_osi() {
    for (const bool mac : {false, true}) {
        Aml a(m);
        CHECK(a.init(mac));
        CHECK(answers_osi(a, "Darwin") == mac && answers_osi(a, "Windows 2009") != mac && !answers_osi(a, "Darwi") && !answers_osi(a, "Linux"));
    }
}

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    std::ifstream f(argv[1], std::ios::binary);
    const std::vector<char> t((std::istreambuf_iterator<char>(f)), {});
    {
        Aml a(m);
        CHECK(a.init() && a.load(reinterpret_cast<const uint8_t*>(t.data()), t.size()));
        test_events(a);
        test_devices(a);
        test_references(a);
        test_pci_routes(a);
    }
    test_osi();
    test_idle();
    test_brightness();
    fails += test_cpu_speed();
    printf("%s test-acpi: %d failed\n", fails ? "FAIL" : "ok", fails);
    return fails != 0;
}
