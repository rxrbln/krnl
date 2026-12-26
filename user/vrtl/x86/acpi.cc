// vrtl: what the machine tells the guest about itself by ACPI
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "acpi.h"

#include "common/vec.h"
#include "hw/acpi_tables.h"
#include "hw/apic.h"
#include "hw/pci_config.h"
#include "libc/string.h"
#include "pci.h"

#include <initializer_list>

namespace vrtl {

using namespace hw;

namespace {

class Bytes {
public:
    void byte(uint32_t v) { _bytes.push(static_cast<uint8_t>(v)); }
    void word(uint32_t v) { byte(v), byte(v >> 8); }
    void dword(uint32_t v) { word(v), word(v >> 16); }
    void qword(uint64_t v) { dword(static_cast<uint32_t>(v)), dword(static_cast<uint32_t>(v >> 32)); }
    void text(const char* s) {
        for (; *s; ++s) byte(static_cast<uint8_t>(*s));
    }
    void add(const Bytes& b) {
        for (const uint8_t v : b._bytes) byte(v);
    }
    template <class T> void add(const T& v) {
        uint8_t bytes[sizeof(T)];
        memcpy(bytes, &v, sizeof(T));
        for (const uint8_t b : bytes) byte(b);
    }
    const uint8_t* data() const { return _bytes.data(); }
    uint32_t size() const { return static_cast<uint32_t>(_bytes.size()); }

private:
    usr::Vec<uint8_t> _bytes;
};

// AML (ACPI specification, chapter 20)
constexpr uint8_t kAmlName = 0x08, kAmlByte = 0x0A, kAmlDword = 0x0C, kAmlScope = 0x10, kAmlBuffer = 0x11, kAmlPackage = 0x12, kAmlExt = 0x5B, kAmlDevice = 0x82;

void aml_integer(Bytes& to, uint32_t v) { v < 0x100 ? (to.byte(kAmlByte), to.byte(v)) : (to.byte(kAmlDword), to.dword(v)); }

// What follows an opcode: its length, which counts itself, and the contents
void aml_block(Bytes& to, const Bytes& contents) {
    constexpr uint32_t kShort = 0x3F;
    uint32_t more = 0, n = contents.size() + 1u;
    if (n > kShort)
        for (more = 1; (n = contents.size() + 1u + more) >> (4u + more * 8u); ++more) {}
    to.byte(more ? more << 6 | (n & 15u) : n);
    for (uint32_t i = 0; i < more; ++i) to.byte(n >> (4u + i * 8u));
    to.add(contents);
}

void aml_package(Bytes& to, uint32_t count, const Bytes& elements) {
    Bytes b;
    b.byte(count), b.add(elements);
    to.byte(kAmlPackage), aml_block(to, b);
}

void aml_name(Bytes& to, const char* name) { to.byte(kAmlName), to.text(name); }

enum Range : uint8_t { kRangeMemory, kRangeIo, kRangeBus };
void aml_range(Bytes& to, Range type, uint32_t first, uint32_t last) {
    constexpr uint8_t kFlags[] = {0x01, 0x03, 0x00}; // writable; all addresses
    const bool wide = type == kRangeMemory;
    auto put = [&](uint32_t v) { wide ? to.dword(v) : to.word(v); };
    to.byte(wide ? 0x87 : 0x88), to.word(wide ? 23 : 13);
    to.byte(type), to.byte(0x0C), to.byte(kFlags[type]); // both ends are fixed
    put(0), put(first), put(last), put(0), put(last - first + 1u);
}

void aml_qword_memory(Bytes& to, uint64_t first, uint64_t last) {
    to.byte(0x8A), to.word(43);
    to.byte(kRangeMemory), to.byte(0x0C), to.byte(0x01); // fixed, writable memory
    to.qword(0), to.qword(first), to.qword(last), to.qword(0), to.qword(last - first + 1u);
}

// Power off, and the PCI bus with its address ranges and interrupts
Bytes dsdt() {
    Bytes code, none, bridge, ranges, routes, b;
    aml_name(code, "\\_S5_");
    for (int i = 0; i < 4; ++i) aml_integer(none, 0);
    aml_package(code, 4, none);

    bridge.text("PCI0");
    aml_name(bridge, "_HID"), aml_integer(bridge, 0x030AD041); // PNP0A03
    aml_range(ranges, kRangeBus, 0, 0);
    aml_range(ranges, kRangeIo, 0, kPciConfigAddr - 1u);
    aml_range(ranges, kRangeIo, kPciConfigEnd + 1u, 0xFFFF);
    aml_range(ranges, kRangeMemory, PciBus::kMemory, PciBus::kMemoryEnd - 1u);
    aml_qword_memory(ranges, 0x1000000000ull, 0x10FFFFFFFFull); // 64-bit PCI MMIO window above RAM
    ranges.word(0x0079); // the end
    aml_integer(b, ranges.size()), b.add(ranges);
    aml_name(bridge, "_CRS"), bridge.byte(kAmlBuffer), aml_block(bridge, b);
    for (uint32_t slot = 1; slot <= PciBus::kLastSlot; ++slot) {
        Bytes route;
        aml_integer(route, slot << 16 | 0xFFFFu);
        for (const uint32_t v : {0u, 0u, uint32_t{PciBus::irq_of(slot)}}) aml_integer(route, v); // INTA, no link device, GSI
        aml_package(routes, 4, route);
    }
    aml_name(bridge, "_PRT"), aml_package(bridge, PciBus::kLastSlot, routes);

    Bytes scope;
    scope.text("\\_SB_"), scope.byte(kAmlExt), scope.byte(kAmlDevice), aml_block(scope, bridge);
    code.byte(kAmlScope), aml_block(code, scope);
    return code;
}

uint8_t checksum(const uint8_t* p, size_t n) {
    uint8_t sum = 0;
    while (n--) sum = static_cast<uint8_t>(sum + *p++);
    return static_cast<uint8_t>(-sum);
}

// Puts tables one after the other into guest memory.
class Writer {
public:
    explicit Writer(Vm& vm) : _vm(vm) {}
    uint32_t put(const void* data, uint32_t n) {
        const uint32_t at = _at;
        if (uint8_t* to = _vm.at(at, n)) memcpy(to, data, n);
        _at = (at + n + 63u) & ~63u;
        return at;
    }
    uint32_t table(const char* signature, uint8_t revision, const Bytes& body) {
        AcpiHeader h{.signature = {}, .length = static_cast<uint32_t>(sizeof(h)) + body.size(), .revision = revision, .checksum = 0, .oem = {'k', 'r', 'n', 'l', ' ', ' '},
                     .oem_table = {'v', 'r', 't', 'l', ' ', ' ', ' ', ' '}, .oem_revision = 1, .creator = {'v', 'r', 't', 'l'}, .creator_revision = 1};
        memcpy(h.signature, signature, sizeof(h.signature));
        Bytes all;
        all.add(h), all.add(body);
        const uint32_t at = put(all.data(), all.size());
        if (uint8_t* p = _vm.at(at, all.size())) p[offsetof(AcpiHeader, checksum)] = checksum(p, all.size());
        return at;
    }

private:
    Vm& _vm;
    uint32_t _at = kAcpiTables + 64u; // behind the RSDP
};

Bytes madt(uint32_t cpus, uint16_t level_irqs) {
    Bytes b;
    b.dword(kLapicBase), b.dword(1);
    for (uint32_t i = 0; i < cpus; ++i) b.add(MadtLapic{MadtLapic::kType, sizeof(MadtLapic), static_cast<uint8_t>(i), static_cast<uint8_t>(i), 1});
    b.add(MadtIoApic{MadtIoApic::kType, sizeof(MadtIoApic), 0, 0, kIoApicBase, 0});
    b.add(MadtOverride{MadtOverride::kType, sizeof(MadtOverride), 0, 0, 2, 0}); // the timer
    for (uint32_t irqs = level_irqs; irqs; irqs &= irqs - 1u) {
        const uint8_t irq = static_cast<uint8_t>(__builtin_ctz(irqs));
        b.add(MadtOverride{MadtOverride::kType, sizeof(MadtOverride), 0, irq, irq, kMadtActiveLow | kMadtLevel});
    }
    b.add(MadtLapicNmi{MadtLapicNmi::kType, sizeof(MadtLapicNmi), 0xFF, 0, 1});
    return b;
}

Bytes mcfg() {
    Bytes b;
    b.qword(0);          // reserved
    b.qword(0xB0000000); // PCIe ECAM base (16 MiB window for buses 0..15)
    b.word(0);           // PCI segment group 0
    b.byte(0);           // start bus
    b.byte(15);          // end bus
    b.dword(0);          // reserved
    return b;
}

} // namespace

void write_acpi(Vm& vm, uint32_t cpus, uint16_t level_irqs) {
    Writer w(vm);
    AcpiFacs facs{};
    memcpy(facs.signature, "FACS", sizeof(facs.signature));
    facs.length = sizeof(facs), facs.version = 1;

    auto ports = [](uint16_t port, uint8_t bytes) { return AcpiAddress{1, static_cast<uint8_t>(bytes * 8u), 0, 0, port}; };
    AcpiFadt f{};
    f.firmware_ctrl = w.put(&facs, sizeof(facs));
    f.dsdt = w.table("DSDT", 2, dsdt());
    f.x_firmware_ctrl = f.firmware_ctrl, f.x_dsdt = f.dsdt;
    f.sci_int = 9;
    f.pm1a_evt = kAcpiEvent, f.pm1_evt_len = 4, f.x_pm1a_evt = ports(kAcpiEvent, 4);
    f.pm1a_cnt = kAcpiControl, f.pm1_cnt_len = 2, f.x_pm1a_cnt = ports(kAcpiControl, 2);
    f.pm_tmr = kAcpiTimer, f.pm_tmr_len = 4, f.x_pm_tmr = ports(kAcpiTimer, 4);
    f.p_lvl2_lat = f.p_lvl3_lat = 0xFFFF; // no such states
    f.boot_flags = kFadtBootLegacy | kFadtBoot8042;
    f.flags = kFadtWbinvd | kFadtPowerButtonNone | kFadtSleepButtonNone | kFadtTimer32 | kFadtResetReg;
    f.reset_reg = ports(kAcpiResetPort, 1), f.reset_value = 6;
    uint8_t body[sizeof(f) - sizeof(f.h)];
    memcpy(body, reinterpret_cast<const uint8_t*>(&f) + sizeof(f.h), sizeof(body));
    Bytes fadt, rsdt, xsdt;
    fadt.add(body);

    for (const uint32_t at : {w.table("FACP", 3, fadt), w.table("APIC", 3, madt(cpus, level_irqs)), w.table("MCFG", 1, mcfg())})
        rsdt.dword(at), xsdt.dword(at), xsdt.dword(0);
    AcpiRsdp r{.signature = {'R', 'S', 'D', ' ', 'P', 'T', 'R', ' '}, .checksum = 0, .oem = {'k', 'r', 'n', 'l', ' ', ' '}, .revision = 2, .rsdt = w.table("RSDT", 1, rsdt),
               .length = sizeof(r), .xsdt = w.table("XSDT", 1, xsdt), .checksum_all = 0, .reserved = {}};
    r.checksum = checksum(reinterpret_cast<const uint8_t*>(&r), offsetof(AcpiRsdp, length));
    r.checksum_all = checksum(reinterpret_cast<const uint8_t*>(&r), sizeof(r));
    vm.put(kAcpiTables, r);
}

} // namespace vrtl
