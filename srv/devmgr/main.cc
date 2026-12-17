// PCI device manager and isolated driver autospawn server (/dev/drivers)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/pci_client.h"
#include "common/read_all.h"
#include "abi/pci.h"
#include "busses/match.h"
#include "common/ring_client.h"

#if defined(__x86_64__) || defined(__i386__)
#include <cpuid.h>
#include "../../hwmon/cpu/amd_temp_tables.h"
#define KRNL_X86_HWMON 1
#endif

namespace {

struct DriverRule {
    uint16_t    vendor;   // 0 = wildcard (class match)
    uint16_t    device;   // 0 = wildcard
    uint8_t     cls;      // used when vendor == 0
    uint8_t     sub;      // 0xFF = wildcard subclass
    uint8_t     bind_now; // 1 = bind & enable bus master, 0 = available/unloaded
    const char* driver;
    const char* role;
    const char* drv_elf;  // Standalone isolated driver ELF in /ext2/drv/ (or nullptr)
};

constexpr DriverRule kDriverTable[] = {
    // Exact QEMU / VirtIO / PC / PowerMac PCI IDs
    {abi::kPciVendVirtio,  abi::kPciDevVirtioBlkLegacy, 0, 0xFFu, 1, "blk-srv",  "blk",    "virtio-blk-drv"},
    {abi::kPciVendVirtio,  abi::kPciDevVirtioBlkModern, 0, 0xFFu, 1, "blk-srv",  "blk",    "virtio-blk-drv"},
    {abi::kPciVendVirtio,  abi::kPciDevVirtioNetLegacy, 0, 0xFFu, 1, "net-srv",  "net",    "virtio-net-drv"},
    {abi::kPciVendVirtio,  abi::kPciDevVirtioNetModern, 0, 0xFFu, 1, "net-srv",  "net",    "virtio-net-drv"},
    {abi::kPciVendIntel,   abi::kPciDevIntelE1000,      0, 0xFFu, 0, "net-srv",  "net",    "e1000-drv"},
    {abi::kPciVendIntel,   abi::kPciDevIntelE1000e,     0, 0xFFu, 0, "net-srv",  "net",    "e1000-drv"},
    {abi::kPciVendRealtek, abi::kPciDevRealtek8139,     0, 0xFFu, 1, "net-srv",  "net",    nullptr},
    {abi::kPciVendRealtek, abi::kPciDevRealtek8168,     0, 0xFFu, 1, "net-srv",  "net",    nullptr},
    {abi::kPciVendApple,   abi::kPciDevAppleSungem,     0, 0xFFu, 1, "net-srv",  "net",    nullptr},
    {abi::kPciVendIntel,   abi::kPciDevIntelPiix3Ide,   0, 0xFFu, 1, "blk-srv",  "blk",    nullptr},
    {abi::kPciVendIntel,   abi::kPciDevIntelIch9Ahci,   0, 0xFFu, 0, "blk-srv",  "blk",    "ahci-drv"},
    {abi::kPciVendQemu,    abi::kPciDevQemuNvme,        0, 0xFFu, 1, "blk-srv",  "blk",    "nvme-drv"},
    {abi::kPciVendApple,   abi::kPciDevAppleKeyLargo,   0, 0xFFu, 1, "macio",    "bus",    nullptr},
    {abi::kPciVendBochs,   abi::kPciDevBochsVga,        0, 0xFFu, 0, "gpu-srv",  "gpu",    "bochs-vbe-drv"},
    {abi::kPciVendVirtio,  abi::kPciDevVirtioGpuModern, 0, 0xFFu, 0, "gpu-srv",  "gpu",    "virtio-gpu-drv"},
    {abi::kPciVendVirtio,  abi::kPciDevVirtioInpModern, 0, 0xFFu, 0, "hid-srv",  "hid",    "virtio-input-drv"},
    // Class-based fallbacks: what a running service left unbound has no driver, so it gets no bus mastering
    {0, 0, abi::kPciClassStorage, 0xFFu, 0, "blk-srv",  "blk",    nullptr},
    {0, 0, abi::kPciClassNetwork, 0xFFu, 0, "net-srv",  "net",    nullptr},
    {0, 0, abi::kPciClassDisplay, 0xFFu, 0, "gpu-srv",  "gpu",    nullptr},
    {0, 0, abi::kPciClassMultimedia, 0x01u, 0, "snd-srv", "snd",  nullptr},
    {0, 0, abi::kPciClassMultimedia, 0x03u, 0, "snd-srv", "snd",  nullptr},
    {0, 0, abi::kPciClassSerial,  0x00u, 0, "blk-srv",  "firewire", nullptr},
    {0, 0, abi::kPciClassSerial,  0x03u, 0, "usb-srv",  "usb",    nullptr},
    {0, 0, abi::kPciClassBridge,  0xFFu, 1, "pci-host", "bridge", nullptr},
};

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

// All supported SMBus host controllers (Linux i2c-i801/i2c-piix4 ID lists) share one i2c-srv.
constexpr DriverRule kSmbusRule = {0, 0, 0, 0xFFu, 1, "i2c-srv", "i2c", nullptr};

const DriverRule* match_driver(uint16_t vendor, uint16_t device, uint8_t cls, uint8_t sub) {
    if (i2c::smbus_supported(vendor, device)) return &kSmbusRule;
    for (size_t i = 0; i < sizeof(kDriverTable) / sizeof(kDriverTable[0]); ++i) {
        const DriverRule& r = kDriverTable[i];
        if (r.vendor != 0 && r.vendor == vendor && r.device == device) return &r;
    }
    for (size_t i = 0; i < sizeof(kDriverTable) / sizeof(kDriverTable[0]); ++i) {
        const DriverRule& r = kDriverTable[i];
        if (r.vendor == 0 && r.cls == cls && (r.sub == 0xFFu || r.sub == sub)) return &r;
    }
    return nullptr;
}

// Text of /dev/drivers.
struct Report : usr::Vec<char> {
    Report& operator<<(const char* t) { append(t, usr::cstr_len(t)); return *this; }
    Report& operator<<(char c) { push(c); return *this; }
    Report& operator<<(uint32_t v) {
        char d[12];
        append(d, usr::append_uint(d, 0, v));
        return *this;
    }
};

bool nothing(const usr::Vec<char>& t) { return t.size() > 4 && t[0] == 'n' && t[1] == 'o' && t[2] == 'n' && t[3] == 'e'; }

bool contains(const usr::Vec<char>& t, const char* s) {
    const size_t n = usr::cstr_len(s);
    for (size_t i = 0; i + n <= t.size(); ++i) if (!__builtin_memcmp(t.data() + i, s, n)) return true;
    return false;
}

int32_t find_driver_pid(abi::IoRing& ring, const char* name) {
    usr::Vec<char> buf;
    if (!usr::read_all(ring, "/proc/ps", buf)) return -1;
    const auto n = static_cast<int32_t>(buf.size()) - 1;
    int32_t found = -1;
    for (int32_t i = 0; i < n; ++i) {
        if (buf[i] != '#') continue;
        ++i;
        int32_t id = 0;
        while (i < n && buf[i] >= '0' && buf[i] <= '9') {
            id = id * 10 + (buf[i++] - '0');
        }
        while (i < n && buf[i] == ' ') ++i;
        size_t j = 0;
        while (name[j] != '\0' && i + static_cast<int32_t>(j) < n &&
               buf[i + static_cast<int32_t>(j)] == name[j]) {
            ++j;
        }
        if (name[j] == '\0' && i + static_cast<int32_t>(j) < n &&
            buf[i + static_cast<int32_t>(j)] == ' ') {
            const char st = (i + static_cast<int32_t>(j) + 1 < n)
                ? buf[i + static_cast<int32_t>(j) + 1] : 'Z';
            if (st != 'Z') found = id;
        }
    }
    return found;
}

void append_isa_report(abi::IoRing& ring, Report& report) {
    usr::Vec<char> text;
    if (!usr::read_all(ring, "/dev/isa", text) || nothing(text)) return;

    const char* p = text.data();
    while (*p != '\0') {
        const char* line = p;
        while (*p != '\0' && *p != '\n') ++p;
        const size_t llen = static_cast<size_t>(p - line);
        if (*p == '\n') ++p;
        if (llen < 10) continue;

        // Extract leading token (e.g. "isa0"), "id=XXXXXXX", and "name=...".
        size_t tlen = 0;
        while (tlen < llen && line[tlen] != ' ') ++tlen;
        const char* id_ptr = nullptr;
        size_t id_len = 0;
        const char* name_ptr = nullptr;
        size_t name_len = 0;
        for (size_t i = tlen; i + 3 < llen; ++i) {
            if (line[i] == 'i' && line[i + 1] == 'd' && line[i + 2] == '=' && !id_ptr) {
                id_ptr = line + i + 3;
                while (i + 3 + id_len < llen && id_ptr[id_len] != ' ') ++id_len;
            } else if (i + 5 < llen && line[i] == 'n' && line[i + 1] == 'a' &&
                       line[i + 2] == 'm' && line[i + 3] == 'e' && line[i + 4] == '=' && !name_ptr) {
                name_ptr = line + i + 5;
                while (i + 5 + name_len < llen && name_ptr[name_len] != ' ') ++name_len;
            }
        }
        report.append(line, tlen);
        report << ' ';
        if (name_len > 0) report.append(name_ptr, name_len);
        else report << "isa-dev";
        if (id_len > 0) {
            report << " id=";
            report.append(id_ptr, id_len);
        }
        report << " role=isa state=avail\n";
    }
}

void append_dt_report(abi::IoRing& ring, Report& report) {
    usr::Vec<char> text;
    if (!usr::read_all(ring, "/dev/dt", text) || nothing(text)) return;

    const char* p = text.data();
    while (*p != '\0') {
        const char* line = p;
        while (*p != '\0' && *p != '\n') ++p;
        const size_t llen = static_cast<size_t>(p - line);
        if (*p == '\n') ++p;
        if (llen < 12) continue;

        size_t path_len = 0;
        while (path_len < llen && line[path_len] != ' ') ++path_len;
        const char* compat_ptr = nullptr;
        size_t compat_len = 0;
        bool has_reg = false;
        for (size_t i = path_len; i + 4 < llen; ++i) {
            if (i + 7 < llen && line[i] == 'c' && line[i + 1] == 'o' && line[i + 2] == 'm' &&
                line[i + 3] == 'p' && line[i + 4] == 'a' && line[i + 5] == 't' && line[i + 6] == '=' && !compat_ptr) {
                compat_ptr = line + i + 7;
                while (i + 7 + compat_len < llen && compat_ptr[compat_len] != ' ') ++compat_len;
            } else if (line[i] == 'r' && line[i + 1] == 'e' && line[i + 2] == 'g' && line[i + 3] == '=') {
                has_reg = true;
            }
        }
        if (!compat_ptr || compat_len == 0 || (compat_len == 1 && compat_ptr[0] == '-') || !has_reg) continue;
        report << "dt:";
        report.append(line, path_len);
        report << ' ';
        report.append(compat_ptr, compat_len);
        report << " role=platform state=avail\n";
    }
}

int32_t spawn_driver_proc(abi::IoRing& ring, const char* bdf_str, const char* mod, bool as_srv, uint32_t smode,
                          uint32_t caps = abi::kCapServer);
void spawn_hwmon(abi::IoRing& ring, const char* k10_bdf, Report& report);

#ifdef KRNL_X86_HWMON
bool amd_temp_node(uint16_t vendor, uint16_t device) {
    for (const hwmon::amd_temp::PciId& id : hwmon::amd_temp::kPciIds) {
        if (id.vendor == vendor && id.device == device) return true;
    }
    return false;
}
#endif

void kill_and_reap(abi::IoRing& ring, int32_t pid) {
    if (pid <= 0) return;
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKill, static_cast<uint32_t>(pid), 0, 0, 0, 112));
    const auto wait = usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, 0, 113);
    while (usr::ring_call(ring, wait) == abi::kErrAgain) {}
}

// Drivers are spawned stopped: they look up their device at once, so it must be theirs by then.
int32_t resume_driver(abi::IoRing& ring, int32_t pid) {
    return usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, static_cast<uint32_t>(pid), 0, 0, abi::kSigCont, 114));
}

// A driver that lost the bind must not run against the device.
int32_t bind_or_reap(abi::IoRing& ring, const char* bdf, const char* drv, int32_t pid) {
    const int32_t rc = usr::pci_bind(ring, bdf, drv, static_cast<uint32_t>(pid));
    if (rc >= 0 && resume_driver(ring, pid) == abi::kErrOk) return pid;
    kill_and_reap(ring, pid);
    return rc < 0 ? rc : abi::kErrPerm;
}

void scan_and_bind(abi::IoRing& ring, Report& report, const Report& acpi) {
    report.clear();
    char k10_bdf[8]{};

    usr::Vec<char> pci;
    if (usr::read_all(ring, "/dev/pci", pci) && !nothing(pci)) {
        const char* p = pci.data();
        while (*p != '\0') {
            const char* line = p;
            while (*p != '\0' && *p != '\n') ++p;
            const size_t llen = static_cast<size_t>(p - line);
            if (*p == '\n') ++p;

            // Expected prefix: "BB:SS.F VVVV:DDDD cls=CC:SS ..."
            if (llen < 27) continue;
            uint16_t vend = 0, dev = 0, cls16 = 0, sub16 = 0;
            if (!parse_hex_u16(line + 8, 4, vend) || line[12] != ':' ||
                !parse_hex_u16(line + 13, 4, dev)) {
                continue;
            }
            if (line[18] == 'c' && line[19] == 'l' && line[20] == 's' && line[21] == '=') {
                parse_hex_u16(line + 22, 2, cls16);
                parse_hex_u16(line + 25, 2, sub16);
            }
            const uint8_t cls = static_cast<uint8_t>(cls16);
            const uint8_t sub = static_cast<uint8_t>(sub16);
            const bool off = usr::pci_field_is(line, llen, " enabled=", "0");
            const DriverRule* rule = off ? nullptr : match_driver(vend, dev, cls, sub);
#ifdef KRNL_X86_HWMON
            if (!k10_bdf[0] && amd_temp_node(vend, dev)) {
                for (size_t k = 0; k < 7; ++k) k10_bdf[k] = line[k];
            }
#endif

            // Boot services claim just the controller they initialized.
            bool bound = rule && usr::pci_driver_is(line, llen, rule->driver);
            int32_t drv_pid = -1;
            if (rule && (bound || rule->bind_now)) {
                drv_pid = find_driver_pid(ring, rule->driver);
                bool spawned = false;
                if (drv_pid <= 0 && rule == &kSmbusRule) {
                    spawned = true;
                    char bdf_str[8];
                    for (size_t k = 0; k < 7; ++k) bdf_str[k] = line[k];
                    bdf_str[7] = '\0';
                    drv_pid = spawn_driver_proc(ring, bdf_str, rule->driver, true, 0);
                }
                if (!bound && usr::pci_driver_is(line, llen, "none")) {
                    bound = usr::pci_bind(ring, line, rule->driver, drv_pid > 0 ? drv_pid : 0) > 0;
                    if (!bound && spawned) {
                        kill_and_reap(ring, drv_pid);
                        drv_pid = -1;
                    }
                }
                if (spawned && drv_pid > 0) (void)resume_driver(ring, drv_pid);
            }

            report.append(line, 7);
            report << ' ' << abi::pci_device_name(vend, dev, cls, sub);
            if (off) {
                report << " enabled=0\n";
                continue;
            }
            report << " drv=" << (rule ? rule->driver : "none");
            if (drv_pid > 0) report << " pid=" << static_cast<uint32_t>(drv_pid);
            report << " role=" << (rule ? rule->role : "other")
                   << " state=" << (bound ? "bound" : rule ? "avail" : "unmatched") << '\n';
        }
    }

    spawn_hwmon(ring, k10_bdf, report);
    report.append(acpi.data(), acpi.size());
    append_isa_report(ring, report);
    append_dt_report(ring, report);
    if (report.empty()) report << "none\n";
}

int32_t g_io_shm_id = -1;
uintptr_t g_io_shm_va = 0;

// Try loading a standalone driver ELF dynamically from /ext2/drv/<mod> into a kMap'd buffer.
// Caller must kUnmap(*out_va, *out_map_len) when done.
size_t load_drv_elf_from_ext2(abi::IoRing& ring, const char* mod, uint64_t* out_va, size_t* out_map_len) {
    *out_va = 0;
    *out_map_len = 0;
    char path[64];
    size_t p = 0;
    p = usr::append_str(path, p, "/ext2/drv/");
    p = usr::append_str(path, p, mod);
    path[p] = '\0';

    abi::StatInfo st{};
    abi::Sqe ssq = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path),
                                 static_cast<uint32_t>(p), 0, 110);
    ssq.aux[0] = reinterpret_cast<uintptr_t>(&st);
    int32_t sr = abi::kErrAgain;
    while (sr == abi::kErrAgain) sr = usr::ring_call(ring, ssq);
    if (sr != 0 || st.kind != 1 || st.size < 52 || st.size > 0xFFFFF000ULL) return 0;

    const size_t file_size = static_cast<size_t>(st.size);
    const size_t map_len = (file_size + 4095u) & ~size_t(4095u);
    uint64_t mapped_va = 0;
    abi::Sqe msq = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(map_len),
                                 abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 110);
    msq.aux[0] = reinterpret_cast<uintptr_t>(&mapped_va);
    if (usr::ring_call(ring, msq) != 0 || mapped_va == 0) return 0;

    int32_t fd = abi::kErrAgain;
    while (fd == abi::kErrAgain) {
        fd = usr::p9_open(ring, path, abi::kOpenRead);
    }
    if (fd < 0) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, mapped_va, static_cast<uint32_t>(map_len), 0, 116));
        return 0;
    }

    if (g_io_shm_id <= 0) {
        g_io_shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096, 0, 111));
        if (g_io_shm_id > 0) {
            g_io_shm_va = usr::shm_map(ring, static_cast<uint32_t>(g_io_shm_id), 4096);
            if (g_io_shm_va == 0) {
                usr::shm_unmap(ring, static_cast<uint32_t>(g_io_shm_id));
                g_io_shm_id = -1;
            }
        }
    }
    if (g_io_shm_id <= 0) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 113));
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, mapped_va, static_cast<uint32_t>(map_len), 0, 116));
        return 0;
    }

    auto* elf_buf = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(mapped_va));
    size_t total = 0;
    const auto* sbuf = reinterpret_cast<const uint8_t*>(g_io_shm_va);
    while (total < file_size) {
        const size_t want = (file_size - total > 2048) ? 2048 : (file_size - total);
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd),
                                    0, static_cast<uint32_t>(want), 0, 114);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = static_cast<uint32_t>(g_io_shm_id);
        rd.offset = 0;
        rd.aux[1] = total;
        int32_t n = abi::kErrAgain;
        while (n == abi::kErrAgain) n = usr::ring_call(ring, rd);
        if (n <= 0) break;
        const size_t got = (static_cast<size_t>(n) <= want) ? static_cast<size_t>(n) : want;
        for (size_t i = 0; i < got; ++i) elf_buf[total + i] = sbuf[i];
        total += got;
    }
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 115));
    if (total != file_size || elf_buf[0] != 0x7Fu || elf_buf[1] != 'E' ||
        elf_buf[2] != 'L' || elf_buf[3] != 'F') {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, mapped_va, static_cast<uint32_t>(map_len), 0, 116));
        return 0;
    }
    *out_va = mapped_va;
    *out_map_len = map_len;
    return total;
}

int32_t spawn_driver_proc(abi::IoRing& ring, const char* bdf_str, const char* mod, bool as_srv, uint32_t smode,
                          uint32_t caps) {
    char args[16]{};
    if (bdf_str) {
        args[0] = 'p'; args[1] = 'c'; args[2] = 'i'; args[3] = '=';
        for (size_t k = 0; k < 7; ++k) args[4 + k] = bdf_str[k];
    }

    uint64_t elf_va = 0;
    size_t elf_map_len = 0;
    abi::Sqe sp{};
    if (as_srv) {
        const size_t elf_len = load_drv_elf_from_ext2(ring, mod, &elf_va, &elf_map_len);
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

// CPU temperature and power counter providers, spawned once with read-only register access (kCapHwmon).
void spawn_hwmon(abi::IoRing& ring, const char* k10_bdf, Report& report) {
    struct Provider {
        const char* mod;
        const char* bdf;
        const char* kind;
        bool        want;
    };
    static int32_t pids[3] = {-1, -1, -1};
    bool intel = false;
#ifdef KRNL_X86_HWMON
    uint32_t a = 0, b = 0, c = 0, d = 0;
    __cpuid(0, a, b, c, d);
    intel = b == 0x756E6547u && d == 0x49656E69u && c == 0x6C65746Eu; // GenuineIntel
#endif
    const Provider provs[] = {
        {"intel-temp-drv", "00:00.0", "cpu cpu-temperature", intel},
        {"amd-temp-drv", k10_bdf, nullptr, k10_bdf && k10_bdf[0]},
        {"intel-power-drv", "00:00.0", "cpu cpu-power-counters", intel},
    };
    static_assert(sizeof(pids) / sizeof(pids[0]) == sizeof(provs) / sizeof(provs[0]));
    for (size_t i = 0; i < sizeof(provs) / sizeof(provs[0]); ++i) {
        if (!provs[i].want) continue;
        if (pids[i] <= 0) {
            pids[i] = spawn_driver_proc(ring, provs[i].bdf, provs[i].mod, true, 0, abi::kCapServer | abi::kCapHwmon);
            if (pids[i] > 0) (void)resume_driver(ring, pids[i]);
        }
        if (provs[i].kind) report << provs[i].kind;
        else report << provs[i].bdf << " cpu-temperature";
        report << " drv=" << provs[i].mod;
        if (pids[i] > 0) report << " pid=" << static_cast<uint32_t>(pids[i]);
        report << (pids[i] > 0 ? " role=hwmon state=bound\n" : " role=hwmon state=avail\n");
    }
}

// Drivers of ACPI devices, by _HID or _CID. An empty id stands for any machine with ACPI.
struct AcpiRule {
    const char* id;
    const char* drv;
    const char* role;
    uint32_t caps;
};
constexpr uint32_t kAcpiCaps = abi::kCapServer | abi::kCapSuper;
constexpr AcpiRule kAcpiTable[] = {
    {"", "cpu-power-drv", "cpu-power", kAcpiCaps},
    {"", "acpi-button-drv", "button", kAcpiCaps}, // the fixed power button has no device
};

int32_t spawn_acpi(abi::IoRing& ring, const char* drv) {
    const int32_t pid = spawn_driver_proc(ring, nullptr, drv, true, 0, kAcpiCaps);
    if (pid > 0) (void)resume_driver(ring, pid);
    return pid;
}

// acpi-srv asks for them with "acpi" once it answers.
void spawn_acpi_drivers(abi::IoRing& ring, Report& acpi) {
    usr::Vec<char> devices;
    if (!acpi.empty() || !usr::read_all(ring, "/acpi/devices", devices)) return;
    for (const AcpiRule& r : kAcpiTable) {
        if (r.id[0] && !contains(devices, r.id)) continue;
        const int32_t pid = spawn_acpi(ring, r.drv);
        acpi << "acpi " << (r.id[0] ? r.id : "platform") << " drv=" << r.drv;
        if (pid > 0) acpi << " pid=" << static_cast<uint32_t>(pid);
        acpi << " role=" << r.role << (pid > 0 ? " state=bound\n" : " state=avail\n");
    }
}

int32_t autospawn_by_role(abi::IoRing& ring, const char* want_role) {
    usr::Vec<char> pci;
    if (!usr::read_all(ring, "/dev/pci", pci)) return -1;

    auto role_eq = [](const char* a, const char* b) -> bool {
        while (*a && *b) { if (*a++ != *b++) return false; }
        return *a == '\0' && (*b == '\0' || *b == '\n' || *b == ' ');
    };

    const char* p = pci.data();
    while (*p != '\0') {
        const char* line = p;
        while (*p != '\0' && *p != '\n') ++p;
        const size_t llen = static_cast<size_t>(p - line);
        if (*p == '\n') ++p;
        if (llen < 27) continue;
        uint16_t vend = 0, dev = 0, cls16 = 0, sub16 = 0;
        if (!parse_hex_u16(line + 8, 4, vend) || line[12] != ':' || !parse_hex_u16(line + 13, 4, dev)) continue;
        if (line[18] == 'c' && line[19] == 'l' && line[20] == 's' && line[21] == '=') {
            parse_hex_u16(line + 22, 2, cls16);
            parse_hex_u16(line + 25, 2, sub16);
        }
        const DriverRule* rule = match_driver(vend, dev, static_cast<uint8_t>(cls16), static_cast<uint8_t>(sub16));
        if (!rule || !rule->drv_elf || !role_eq(rule->role, want_role)) continue;

        if (!usr::pci_driver_is(line, llen, "none")) continue;
        const int32_t pid = spawn_driver_proc(ring, line, rule->drv_elf, true, 0);
        if (pid > 0) return bind_or_reap(ring, line, rule->drv_elf, pid);
    }
    return -1;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);

    Report report, acpi;
    bool scanned = false; // devices are bound when somebody first asks

    static constexpr char kPath[] = "/dev/drivers";
    const int32_t ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(kPath),
                                                          sizeof(kPath) - 1, 0, 101));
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

        if (!scanned && msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) scan_and_bind(ring, report, acpi), scanned = true;
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            if (msg.shm_id != 0) {
                char* base = shm_cache.map(ring, msg.shm_id);
                size_t n = 0;
                if (base) {
                    n = usr::read_slice(report.data(), report.size(), msg.file_offset, base + msg.shm_offset, msg.len);
                }
                has_reply = true;
                reply_req_id = msg.req_id;
                reply_status = static_cast<uint32_t>(n);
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
            if (msg.shm_id != 0 && msg.len > 0) {
                char* base = shm_cache.map(ring, msg.shm_id);
                if (base) {
                    const char* src = base + msg.shm_offset;
                    clen = (msg.len < sizeof(cmd) - 1) ? msg.len : (sizeof(cmd) - 1);
                    for (size_t i = 0; i < clen; ++i) cmd[i] = src[i];
                }
            } else if (msg.len > 0) {
                clen = (msg.len < sizeof(cmd) - 1) ? msg.len : (sizeof(cmd) - 1);
                for (size_t i = 0; i < clen; ++i) cmd[i] = msg.data[i];
            }
            cmd[clen] = '\0';

            int32_t reply_rc = static_cast<int32_t>(msg.len);
            bool spawn_request = true;
            if (clen == 4 && __builtin_memcmp(cmd, "acpi", 4) == 0) {
                spawn_request = false;
                spawn_acpi_drivers(ring, acpi);
            } else if (clen >= 11 && __builtin_memcmp(cmd, "spawn usb ", 10) == 0) {
                // Driver that finds its device in the USB service: "spawn usb <mod>"
                char mod[24]{};
                for (size_t k = 0; k + 1 < sizeof(mod) && cmd[10 + k] > ' '; ++k) mod[k] = cmd[10 + k];
                reply_rc = spawn_driver_proc(ring, nullptr, mod, true, 0);
                if (reply_rc > 0 && resume_driver(ring, reply_rc) != abi::kErrOk) {
                    kill_and_reap(ring, reply_rc);
                    reply_rc = abi::kErrPerm;
                }
            } else if (clen >= 15 && cmd[0] == 's' && cmd[1] == 'p' && cmd[2] == 'a' &&
                cmd[3] == 'w' && cmd[4] == 'n' && cmd[5] == ' ' &&
                cmd[8] == ':' && cmd[11] == '.' && cmd[13] == ' ') {
                // Dynamic driver spawn: "spawn BB:SS.F <mod> [mode]"
                char bdf_str[8];
                for (size_t k = 0; k < 7; ++k) bdf_str[k] = cmd[6 + k];
                bdf_str[7] = '\0';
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
                const bool as_srv = (modep[0] == 's' && modep[1] == 'r' && modep[2] == 'v' &&
                                     (modep[3] == '\0' || modep[3] == ' ' || modep[3] == '\n'));
                if (!as_srv) {
                    while (*modep >= '0' && *modep <= '9') {
                        smode = smode * 10u + static_cast<uint32_t>(*modep - '0');
                        ++modep;
                    }
                }
                reply_rc = spawn_driver_proc(ring, bdf_str, mod, as_srv, smode);
                if (reply_rc > 0) reply_rc = bind_or_reap(ring, bdf_str, mod, reply_rc);
            } else if (clen >= 11 && cmd[0] == 'a' && cmd[1] == 'u' && cmd[2] == 't' &&
                       cmd[3] == 'o' && cmd[4] == 's' && cmd[5] == 'p' && cmd[6] == 'a' &&
                       cmd[7] == 'w' && cmd[8] == 'n' && cmd[9] == ' ') {
                reply_rc = autospawn_by_role(ring, cmd + 10);
            } else {
                spawn_request = false;
                scanned = true;
                scan_and_bind(ring, report, acpi);
            }
            // Never return a previous driver's PID after a failed spawn or bind.
            if (spawn_request) {
                report.clear();
                report << "spawn_pid=" << static_cast<uint32_t>(reply_rc > 0 ? reply_rc : 0) << '\n';
            }
            // The PID is in the report; a write returns the bytes taken.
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
