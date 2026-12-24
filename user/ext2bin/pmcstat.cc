// Read-only Intel PCH latency tolerance reports for Kaby Lake and Whiskey Lake.
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/acpi.h"
#include "abi/hwreg.h"
#include "common/pci_client.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"
#include "../libc/internal.h"

namespace {

// Register definitions: Intel PCH PWRM, Linux intel/pmc/{spt,cnp,core.h}.
// Only map the page holding the counters, after checking the chipset and base.
constexpr uint32_t kBase = 0xfe000000;
constexpr uint32_t kSpt = 0x9d4e8086, kCnp = 0x9d848086;

constexpr uint64_t latency(uint16_t report) {
    const unsigned scale = (report >> 10) & 7;
    return (report & 0x8000) == 0 ? UINT64_MAX : scale > 5 ? UINT64_MAX - 1 :
           static_cast<uint64_t>(report & 1023) << (5 * scale);
}

static_assert(latency(0) == UINT64_MAX && latency(0x8000) == 0);
static_assert(latency(0x8803) == 3072 && latency(0x97ff) == 34326183936ull);
static_assert(latency(0x9800) == UINT64_MAX - 1);

void show(uint16_t report, const char* absent = "none") {
    const uint64_t ns = latency(report);
    if (ns == UINT64_MAX) printf("%s", absent);
    else if (ns == UINT64_MAX - 1) printf("invalid");
    else printf("%llu", static_cast<unsigned long long>(ns));
}

uint32_t word(const uint8_t* p) {
    uint32_t v;
    memcpy(&v, p, sizeof(v));
    return v;
}

// Native C-state descriptors in the ACPI Low Power Idle Table. A system
// memory residency counter identifies the hidden Cannon Point PMC.
bool lpit() {
    uint8_t b[4096];
    const int fd = open("/dev/acpi/tables/LPIT", O_RDONLY);
    if (fd < 0) return false;
    const ssize_t n = read(fd, b, sizeof(b));
    close(fd);
    if (n < 36 || memcmp(b, "LPIT", 4)) return false;
    const uint32_t len = word(b + 4);
    if (len < 36 || len > static_cast<size_t>(n)) return false;
    uint8_t sum = 0;
    for (uint32_t i = 0; i < len; ++i) sum += b[i];
    if (sum) return false;
    for (uint32_t at = 36; len - at >= 8;) {
        const auto* d = b + at;
        const uint32_t size = word(d + 4);
        if (size < 8 || size > len - at) return false;
        if (word(d) == 0 && size >= 56 && !(word(d + 12) & 3) && d[36] == 0 &&
            d[37] == 32 && d[38] == 0 && word(d + 40) == kBase + 0x193c && !word(d + 44)) return true;
        at += size;
    }
    return false;
}

bool supported(abi::IoRing& ring, uint32_t& id) {
    const auto lpc = abi::pci_encode_bdf(0, 31, 0);
    if (!usr::pci_cfg_read32(ring, lpc, 0, &id)) return false;
    if (id == kCnp) return lpit();
    const auto pmc = abi::pci_encode_bdf(0, 31, 2);
    uint32_t device, base;
    return id == kSpt && usr::pci_cfg_read32(ring, pmc, 0, &device) && device == 0x9d218086 &&
           usr::pci_cfg_read32(ring, pmc, 0x48, &base) && (base & ~0xfffu) == kBase;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    if (argc > 2 || (argc == 2 && strcmp(argv[1], "-q")))
        return fprintf(stderr, "usage: pmcstat [-q]\n"), 2;
    auto& ring = krnl_libc::ring();
    uint32_t id = 0;
    if (!supported(ring, id))
        return fprintf(stderr, "pmcstat: cannot verify PMC base (LPC %08x, run with exec from a privileged shell)\n", id), 1;
    const bool cnp = id == kCnp;
    uint64_t va = 0;
    auto q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&va), sizeof(va), abi::kDevMapPhys, 1);
    q.aux[0] = kBase + (cnp ? 0x1000 : 0);
    q.aux[1] = 4096;
    if (usr::ring_call(ring, q) < 0 || !va) return fprintf(stderr, "pmcstat: cannot map PMC\n"), 1;
    const auto* page = reinterpret_cast<const volatile uint32_t*>(static_cast<uintptr_t>(va));
    const auto reg = [=](unsigned offset) { return page[((cnp ? 0x800 : 0) + offset) / 4]; };
    // Give traffic from the command line a chance to subside.
    if (argc == 2) sleep(2);
    const uint32_t ignore = reg(0x30c), ticks = reg(0x13c);
    if (ignore == 0xffffffff && ticks == 0xffffffff)
        return fprintf(stderr, "pmcstat: PMC registers unavailable\n"), 1;

    const uint32_t platform = reg(0x350), aggregate = reg(0x354);
    const auto* pf = reinterpret_cast<const volatile uint8_t*>(page) + (cnp ? 0xd90 : 0x590);
    const unsigned gates = pf[0] | (static_cast<unsigned>(pf[1]) << 8);
    uint32_t debug[3]{};
    if (cnp) {
        for (unsigned i = 0; i < 3; ++i) debug[i] = page[0xb4 / 4 + i];
    }

    struct Source { const char* name; unsigned offset; };
    constexpr Source sources[] = {
        {"southport_a", 0x360}, {"southport_b", 0x364},
        {"sata", 0x368}, {"gbe", 0x36c}, {"xhci", 0x370}, {"me", 0x378}, {"southport_c", 0x380},
        {"audio", 0x384}, {"lpss", 0x38c}, {"camera", 0x390}, {"southport_d", 0x394},
        {"southport_e", 0x398}, {"espi", 0x39c}, {"scc", 0x3a0}, {"ish", 0x3a4},
        {"cnv", 0x3f0}, {"emmc", 0x3f4}, {"ufs", 0x3f8}
    };
    // Snapshot before writing to the terminal, which may itself use USB.
    uint32_t data[sizeof(sources) / sizeof(sources[0])];
    unsigned count = 0;
    for (const auto& s : sources) {
        if (!cnp && s.offset >= 0x3f0) break;
        data[count++] = reg(s.offset);
    }
    // These package-scoped MSRs share the LTR time encoding. Bit 15
    // marks a valid limit. A failed read is distinct from a clear valid bit.
    struct Limit { unsigned state, msr; };
    constexpr Limit limits[] = {{3, 0x60a}, {6, 0x60b}, {7, 0x60c}, {8, 0x633}, {9, 0x634}, {10, 0x635}};
    for (const auto& limit : limits) {
        uint64_t raw = 0;
        auto read = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&raw), sizeof(raw), abi::kDevMapCpuReg, 2);
        read.aux[0] = 0;
        read.aux[1] = limit.msr;
        const int rc = usr::ring_call(ring, read);
        printf("pc%u msr=0x%x ", limit.state, limit.msr);
        if (rc) {
            printf("irtl_unavailable=%d\n", rc);
            continue;
        }
        printf("raw=%04llx irtl_ns=", static_cast<unsigned long long>(raw));
        show(static_cast<uint16_t>(raw), "disabled");
        printf("\n");
    }
    printf("pch=%s pwrm=%08x slp_s0_ticks=%u ltr_ignore=%08x\n", cnp ? "CNP" : "SPT", kBase, ticks, ignore);
    // Keep the summary registers raw. Their fields can contain reserved LTR scales.
    printf("platform_raw=%08x aggregate_raw=%08x\n", platform, aggregate);
    const auto power = [=](unsigned bit) { return gates & (1u << bit) ? "off" : "on"; };
    printf("ppfear=%04x xhci=%s spa=%s spb=%s spc=%s sata=%s lpss=%s hda0=%s hda1=%s hda2=%s hda3=%s\n",
           gates, power(3), power(4), power(5), power(6), power(8), power(14), power(9), power(10), power(11), power(12));
    if (cnp) {
        printf("slp_s0_debug=%08x,%08x,%08x xhci_d3=%u audio_d3=%u pcie_clkreqs_idle=%u pcie_low_power=%u csme_gated=%u\n",
               debug[0], debug[1], debug[2], (debug[0] >> 2) & 1, debug[0] & 1, (debug[1] >> 7) & 1,
               (debug[2] >> 6) & 1, (debug[2] >> 1) & 1);
    }
    for (unsigned i = 0; i < count; ++i) {
        printf("%s raw=%08x snoop_ns=", sources[i].name, data[i]);
        show(static_cast<uint16_t>(data[i]));
        printf(" nonsnoop_ns=");
        show(static_cast<uint16_t>(data[i] >> 16));
        printf("\n");
    }
    return 0;
}
