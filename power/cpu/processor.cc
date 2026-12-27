// The processors of the ACPI namespace and what the firmware is told about the OS
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "power/cpu/processor.h"
#include "abi/endian.h"
#include "acpi/core/device.h"
#include "user/common/read_all.h"

namespace power {

namespace {

// Processor capabilities of _PDC and _OSC.
enum : uint32_t {
    kPerfMsrs = 1u << 0, kHaltInC1 = 1u << 1, kSmpC1 = 1u << 3, kSmpC2C3 = 1u << 4, kSmpPerf = 1u << 5, kSmpCoordinated = 1u << 6,
    kNativeC1 = 1u << 8, kNativeC2C3 = 1u << 9, kHardwarePerf = 1u << 11, kCollaborative = 1u << 12,
};
// Platform capabilities of \_SB._OSC.
enum : uint32_t { kCpc = 1u << 5, kCpc2 = 1u << 6, kManyPStates = 1u << 10, kCpcAnySpace = 1u << 14 };

constexpr char kProcessorUuid[] = "4077A616-290C-47BE-9EBD-D87058713953";
constexpr char kPlatformUuid[] = "0811B06E-4A27-44F9-8D60-3CBBC22E7B48";

int32_t osc(acpi::Client& a, const char* path, const char* uuid, uint32_t flags, uint32_t caps) {
    uint8_t id[16], words[8];
    acpi::Writer w;
    abi::wr_le32(words, flags), abi::wr_le32(words + 4, caps);
    (void)acpi::uuid(uuid, id);
    w.data(abi::kAcpiBuffer, id, sizeof(id)).num(1).num(2).data(abi::kAcpiBuffer, words, sizeof(words));
    return a.eval(path, "_OSC", &w);
}

void announce_platform(acpi::Client& a) {
    constexpr uint32_t kQuery = 1, kMine = kCpc | kCpc2 | kManyPStates | kCpcAnySpace;
    if (osc(a, "\\_SB", kPlatformUuid, kQuery, kMine) != 0) return;
    acpi::Reader r = a.reply();
    acpi::Reader::Item i;
    if (!r.next(i) || i.type != abi::kAcpiBuffer || i.len < 8) return;
    (void)osc(a, "\\_SB", kPlatformUuid, 0, abi::rd_le32(i.data + 4) & kMine); // what the firmware grants
}

// The local APIC that the MADT lists for a processor uid.
bool apic_of(const usr::Vec<char>& madt, uint32_t uid, uint32_t& id) {
    const auto* const t = reinterpret_cast<const uint8_t*>(madt.data());
    for (size_t at = 44; at + 2 <= madt.size() && t[at + 1] >= 2; at += t[at + 1]) {
        const uint8_t* const e = t + at;
        if (at + e[1] > madt.size()) return false;
        if (e[0] == 0 && e[1] >= 8 && e[2] == uid && (abi::rd_le32(e + 4) & 1)) return id = e[3], true;
        if (e[0] == 9 && e[1] >= 16 && abi::rd_le32(e + 12) == uid && (abi::rd_le32(e + 8) & 1)) return id = abi::rd_le32(e + 4), true;
    }
    return false;
}

bool uid_of(const char* line, const char* end, uint32_t& uid) {
    for (; line + 5 < end; ++line) {
        if (__builtin_memcmp(line, " uid=", 5) || line[5] < '0' || line[5] > '9') continue;
        uid = 0;
        for (line += 5; line < end && *line >= '0' && *line <= '9'; ++line) uid = uid * 10 + static_cast<uint32_t>(*line - '0');
        return line == end || *line == ' ';
    }
    return false;
}

} // namespace

bool Processors::load(abi::IoRing& ring, acpi::Client& acpi) {
    usr::Vec<char> devices, madt;
    if (!acpi.list(devices)) return false;
    (void)usr::read_all(ring, "/dev/acpi/tables/APIC", madt);
    usr::Vec<abi::CpuTopo> topo;
    if (!read_topology(topo, [&](const char* path, usr::Vec<char>& one) { return usr::read_all(ring, path, one); })) return false;
    const auto each_line = [](const usr::Vec<char>& text, const auto& fn) {
        for (const char* line = text.data(); line && *line;) {
            const char* end = line;
            while (*end && *end != '\n') ++end;
            fn(line, end);
            line = *end ? end + 1 : end;
        }
    };
    each_line(devices, [&](const char* line, const char* end) {
        const char* tab = line;
        while (tab < end && *tab != '\t') ++tab;
        if (!(tab < end && tab[1] == 'p') && !acpi::Client::matches(line, end, "ACPI0007")) return;
        Processor p;
        uint32_t uid = 0, apic = 0;
        p.path = static_cast<uint32_t>(names.size());
        if (!names.append(line, static_cast<size_t>(tab - line)) || !names.push('\0')) return;
        if (uid_of(line, end, uid) && apic_of(madt, uid, apic)) {
            for (const auto& t : topo) if (t.hw_id == apic) {
                p.cpu = t.cpu, p.package = t.package;
                break;
            }
        }
        list.push(p);
    });
    // PIC-only machines may have no MADT. A single processor in both
    // namespaces is unambiguous even when its ACPI UID is not zero.
    if (madt.empty() && list.size() == 1 && topo.size() == 1 && topo[0].cpu == 0) {
        list[0].cpu = topo[0].cpu;
        list[0].package = topo[0].package;
    }
    return !list.empty() && !list.failed() && !names.failed();
}

void Processors::announce(acpi::Client& a, bool perf_msrs, bool hwp) const {
    const uint32_t caps = kHaltInC1 | kSmpC1 | kSmpC2C3 | kSmpPerf | kSmpCoordinated | kNativeC1 | kNativeC2C3 | kHardwarePerf |
                          (perf_msrs ? kPerfMsrs : 0) | (hwp ? kCollaborative : 0);
    announce_platform(a);
    for (const Processor& p : list) {
        uint8_t pdc[12]; // revision, count, capabilities
        acpi::Writer w;
        abi::wr_le32(pdc, 1), abi::wr_le32(pdc + 4, 1), abi::wr_le32(pdc + 8, caps);
        w.data(abi::kAcpiBuffer, pdc, sizeof(pdc));
        if (a.eval(path(p), "_PDC", &w) == abi::kErrNoEnt) (void)osc(a, path(p), kProcessorUuid, 0, caps);
    }
}

} // namespace power
