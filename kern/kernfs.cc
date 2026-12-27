// The kernel's own directories and files: /dev, /proc, /boot and /srv, with the paths that servers register among them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"
#include "hal/fdt.h"

namespace kern_int {

namespace {

constexpr uint32_t kTypeMask = 0170000, kDir = 0040000, kChr = 0020000, kBlk = 0060000, kReg = 0100000;
// st_dev of all files here, away from those of the servers
constexpr int32_t kKernelDevice = 0x7FFFFFF0;
constexpr uint32_t kAll = 0xFFFFFFu; // of BuiltinEntry::service: the bus itself, not one of its devices

struct Name {
    const char* p;
    size_t n;
    bool is(const char* s) const { return str_eq(p, n, s); }
    bool empty() const { return n == 0; }
    bool number(uint32_t& out) const {
        uint64_t v = 0;
        for (size_t i = 0; i < n; ++i) {
            if (p[i] < '0' || p[i] > '9' || (v = v * 10u + static_cast<uint32_t>(p[i] - '0')) > UINT32_MAX) return false;
        }
        out = static_cast<uint32_t>(v);
        return n != 0;
    }
};

Name name_of(const char* text) {
    size_t n = 0;
    while (text[n] != '\0') ++n;
    return {text, n};
}

// Takes the names off a path, one after the other.
struct Path {
    const char* p;
    size_t n;
    Name next() {
        while (n != 0 && *p == '/') ++p, --n;
        const Name name{p, 0};
        size_t i = 0;
        while (i < n && p[i] != '/') ++i;
        p += i, n -= i;
        while (n != 0 && *p == '/') ++p, --n;
        return {name.p, i};
    }
    bool empty() const { return n == 0; }
};

struct Listing {
    kern::String& out;
    void add(Name name, bool is_dir) {
        if (!out.empty()) out += '\0';
        out.append(name.p, name.n);
        if (is_dir) out += '/';
    }
    void add(const char* name, bool is_dir) { add(name_of(name), is_dir); }
    bool has(Name name) const {
        for (size_t pos = 0; pos < out.size();) {
            size_t end = pos;
            while (end < out.size() && out.data()[end] != '\0') ++end;
            const size_t len = end - pos - (end > pos && out.data()[end - 1] == '/');
            if (len == name.n && memcmp(out.data() + pos, name.p, len) == 0) return true;
            pos = end + 1;
        }
        return false;
    }
};

bool has_pci() { return !g_pci_devs.empty(); }
bool has_isa() { return g_isa_dev_count != 0; }
bool has_core1() { return abi::atomic_load_acq(&g_core1_online) != 0; }
bool has_acpi() {
    return g_boot->acpi_lapic_base != 0 || g_boot->acpi_ecam_base != 0 || g_boot->acpi_pm1a_cnt != 0 || g_boot->acpi_hpet_base != 0 ||
           g_boot->acpi_rsdp != 0;
}
bool has_iommu() {
    hal::IommuStatus st{};
    return g_hal->iommu_status && g_hal->iommu_status(&st) && st.units > 0;
}

// Files with a fixed name. These tables are all that lookup, listing and stat know of them.
struct Fixed {
    const char* name;
    FdKind kind;
    uint32_t mode;
    bool (*present)() = nullptr;
};

constexpr Fixed kDevFiles[] = {
    {"loop-control", FdKind::kLoopControl, kChr | 0600},
    {"null", FdKind::kDevNull, kChr | 0666},
    {"zero", FdKind::kDevZero, kChr | 0666},
    {"random", FdKind::kDevRandom, kChr | 0666},
    {"urandom", FdKind::kDevUrandom, kChr | 0666},
    {"klog", FdKind::kDevKlog, kChr | 0600},
    {"kcons", FdKind::kDevKcons, kChr | 0600},
    {"power", FdKind::kDevPower, kChr | 0600},
    {"rtc", FdKind::kDevRtc, kChr | 0644},
    {"ticks", FdKind::kTicks, kReg | 0444},
    {"time", FdKind::kDevTime, kReg | 0444},
    {"pci", FdKind::kDevPci, kReg | 0644, has_pci},
    {"isa", FdKind::kDevIsa, kReg | 0444, has_isa},
    {"acpi", FdKind::kDevAcpi, kReg | 0444, has_acpi},
    {"iommu", FdKind::kDevIommu, kReg | 0444, has_iommu},
    {"remote", FdKind::kRemote, kReg | 0444, has_core1},
};

constexpr Fixed kProcFiles[] = {
    {"ps", FdKind::kProcPs, kReg | 0444},
    {"mounts", FdKind::kProcMounts, kReg | 0444},
    {"args", FdKind::kProcArgs, kReg | 0444},
    {"argv", FdKind::kProcArgv, kReg | 0444},
    {"env", FdKind::kProcEnv, kReg | 0666}, // that of the caller
    {"cwd", FdKind::kProcCwd, kReg | 0444},
    {"meminfo", FdKind::kProcMeminfo, kReg | 0444},
    {"swaps", FdKind::kProcSwaps, kReg | 0444},
    {"shm", FdKind::kProcShm, kReg | 0444},
    {"top", FdKind::kProcTop, kReg | 0444},
    {"uptime", FdKind::kProcUptime, kReg | 0444},
    {"cmdline", FdKind::kProcCmdline, kReg | 0400}, // may hold passwords
    {"version", FdKind::kProcVersion, kReg | 0444},
    {"perf", FdKind::kProcPerf, kReg | 0644},
    {"trace", FdKind::kProcTrace, kReg | 0600},
    {"loadavg", FdKind::kProcLoadAvg, kReg | 0444},
    {"limits", FdKind::kProcLimits, kReg | 0444},
    {"taskstats", FdKind::kProcTaskStats, kReg | 0444},
    {"cpuidle", FdKind::kProcCpuidle, kReg | 0644},
};

constexpr Fixed kTaskFiles[] = {
    {"status", FdKind::kProcStatus, kReg | 0400},
    {"fds", FdKind::kProcFds, kReg | 0400},
    {"fdinfo", FdKind::kProcFdInfo, kReg | 0400},
};

template <size_t N>
const Fixed* find_fixed(const Fixed (&files)[N], Name name) {
    for (const Fixed& f : files) if (name.is(f.name)) return !f.present || f.present() ? &f : nullptr;
    return nullptr;
}

template <size_t N>
void list_fixed(const Fixed (&files)[N], Listing& to) {
    for (const Fixed& f : files) if ((!f.present || f.present()) && !to.has(name_of(f.name))) to.add(f.name, false);
}

void format_isa_dev_name(size_t idx, kern::String& out) {
    const abi::IsaDevice& d = g_isa_devs[idx];
    if (d.pnp_id[0] != '\0') {
        size_t plen = 0;
        while (d.pnp_id[plen] != '\0') ++plen;
        uint32_t inst = 0;
        for (size_t j = 0; j < idx; ++j) {
            if (str_eq(d.pnp_id, plen, g_isa_devs[j].pnp_id)) ++inst;
        }
        out.fmt("%s:%02u", d.pnp_id, inst);
    } else {
        out.fmt("isa%zu", idx);
    }
}

bool dt_resolve_path(const hal::fdt::FdtView& fdt, const char* rel, size_t rel_len,
                     bool& is_dir, uint32_t& struct_off, uint32_t& prop_len) {
    const uint8_t* const sbase = fdt.struct_data();
    const uint32_t ssize = fdt.struct_size();
    const char* const strs = fdt.strings_data();
    const uint32_t strsz = fdt.strings_size();
    if (!sbase || !strs) return false;

    // The path segment to match next, taken from rel as matching goes deeper
    size_t pos = 0, seg = 0, seg_end = 0;
    auto next_seg = [&]() {
        while (pos < rel_len && rel[pos] == '/') ++pos;
        seg = pos;
        while (pos < rel_len && rel[pos] != '/') ++pos;
        seg_end = pos;
        return seg_end > seg;
    };
    auto last_seg = [&]() {
        size_t p = pos;
        while (p < rel_len && rel[p] == '/') ++p;
        return p == rel_len;
    };
    const bool any = next_seg();

    int32_t depth = -1;
    int32_t matched = 0;
    uint32_t off = 0;
    while (off + 4u <= ssize) {
        const uint32_t tok = abi::rd_be32(sbase + off);
        if (tok == hal::fdt::kTokNop) {
            off += 4u;
            continue;
        }
        if (tok == hal::fdt::kTokBeginNode) {
            const uint32_t node_off = off;
            off += 4u;
            const char* name = reinterpret_cast<const char*>(sbase + off);
            uint32_t nlen = 0;
            while (off + nlen < ssize && sbase[off + nlen] != 0) ++nlen;
            if (off + nlen >= ssize) return false;
            off = (off + nlen + 1u + 3u) & ~3u;
            ++depth;
            if (depth == 0) {
                if (!any) {
                    is_dir = true;
                    struct_off = node_off;
                    prop_len = 0;
                    return true;
                }
            } else if (depth == matched + 1) {
                if (nlen == seg_end - seg && str_eq(rel + seg, seg_end - seg, name)) {
                    ++matched;
                    if (last_seg()) {
                        is_dir = true;
                        struct_off = node_off;
                        prop_len = 0;
                        return true;
                    }
                    next_seg();
                }
            }
            continue;
        }
        if (tok == hal::fdt::kTokEndNode) {
            if (depth == matched) return false;
            --depth;
            off += 4u;
            continue;
        }
        if (tok == hal::fdt::kTokProp) {
            const uint32_t prop_off = off;
            if (off + 12u > ssize) return false;
            const uint32_t plen = abi::rd_be32(sbase + off + 4u);
            const uint32_t noff = abi::rd_be32(sbase + off + 8u);
            const uint32_t aligned = (plen + 3u) & ~3u;
            if (aligned > ssize - (off + 12u)) return false;
            if (depth == matched && any && last_seg() && noff < strsz) {
                const char* pname = strs + noff;
                if (str_eq(rel + seg, seg_end - seg, pname)) {
                    is_dir = false;
                    struct_off = prop_off;
                    prop_len = plen;
                    return true;
                }
            }
            off += 12u + aligned;
            continue;
        }
        break;
    }
    return false;
}

void dt_list_dir(const hal::fdt::FdtView& fdt, uint32_t node_off, Listing& to) {
    const uint8_t* const sbase = fdt.struct_data();
    const uint32_t ssize = fdt.struct_size();
    const char* const strs = fdt.strings_data();
    const uint32_t strsz = fdt.strings_size();
    if (!sbase || !strs || node_off + 4u > ssize) return;
    if (abi::rd_be32(sbase + node_off) != hal::fdt::kTokBeginNode) return;

    uint32_t off = node_off + 4u;
    while (off < ssize && sbase[off] != 0) ++off;
    if (off >= ssize) return;
    off = (off + 1u + 3u) & ~3u;

    int32_t depth = 0;
    while (off + 4u <= ssize) {
        const uint32_t tok = abi::rd_be32(sbase + off);
        if (tok == hal::fdt::kTokNop) {
            off += 4u;
            continue;
        }
        if (tok == hal::fdt::kTokBeginNode) {
            off += 4u;
            const char* name = reinterpret_cast<const char*>(sbase + off);
            uint32_t nlen = 0;
            while (off + nlen < ssize && sbase[off + nlen] != 0) ++nlen;
            if (off + nlen >= ssize) break;
            if (depth == 0 && nlen > 0) {
                to.add(Name{name, nlen}, true);
            }
            off = (off + nlen + 1u + 3u) & ~3u;
            ++depth;
            continue;
        }
        if (tok == hal::fdt::kTokEndNode) {
            off += 4u;
            if (depth == 0) break;
            --depth;
            continue;
        }
        if (tok == hal::fdt::kTokProp) {
            if (off + 12u > ssize) break;
            const uint32_t plen = abi::rd_be32(sbase + off + 4u);
            const uint32_t noff = abi::rd_be32(sbase + off + 8u);
            const uint32_t aligned = (plen + 3u) & ~3u;
            if (aligned > ssize - (off + 12u)) break;
            if (depth == 0 && noff < strsz) {
                const char* pname = strs + noff;
                size_t pnlen = 0;
                while (noff + pnlen < strsz && pname[pnlen] != '\0') ++pnlen;
                if (pnlen > 0) to.add(Name{pname, pnlen}, false);
            }
            off += 12u + aligned;
            continue;
        }
        break;
    }
}

// A bus with a directory for each device and a file for each attribute of a device: numbers from 1, see format_dev_bus_attr().
struct Bus {
    const char* name;
    uint32_t id;
    size_t (*count)();
    void (*device)(size_t i, kern::String& out);
    const char* const* attrs;
    uint32_t attr_count;
};

constexpr const char* kPciAttrs[] = {"vendor", "device", "class", "subclass", "irq", "enabled", "bus_master", "driver", "name", "bars"};
constexpr const char* kIsaAttrs[] = {"id", "name", "csn", "io", "mem", "irq", "dma"};
constexpr const char* kPlatformAttrs[] = {"compatible", "mmio", "size", "irq", "dt_path"};
constexpr const char* kCpuAttrs[] = {"arch", "platform", "vendor", "online", "info", "topology"};
template <size_t N> constexpr uint32_t count_of(const char* const (&)[N]) { return N; }

constexpr Bus kBuses[] = {
    {"pci", 1, [] { return g_pci_devs.size(); },
     [](size_t i, kern::String& out) { out.fmt("%02x:%02x.%u", g_pci_devs[i].bus, g_pci_devs[i].slot, g_pci_devs[i].func); }, kPciAttrs, count_of(kPciAttrs)},
    {"isa", 2, [] { return static_cast<size_t>(g_isa_dev_count); }, format_isa_dev_name, kIsaAttrs, count_of(kIsaAttrs)},
    {"platform", 3, [] { return g_dt_bus_devs.size(); }, [](size_t i, kern::String& out) { out += g_dt_bus_devs[i].name; }, kPlatformAttrs,
     count_of(kPlatformAttrs)},
};
constexpr Bus kCpus = {"cpu", 4, [] { return static_cast<size_t>(g_boot->cpu_count); },
                       [](size_t i, kern::String& out) { out.fmt("cpu%u", static_cast<unsigned>(i)); }, kCpuAttrs, count_of(kCpuAttrs)};

bool has_attr(const Bus& bus, size_t device, uint32_t attr) { return bus.id != 3 || attr != 5 || g_dt_bus_devs[device].dt_node != 0; }

// Reading these moves the task to the CPU, so their size is not known without that.
bool is_cpu_probe(uint32_t bus, uint32_t attr) { return bus == 4 && (attr == 3 || attr == 5 || attr == 6); }

bool find_device(const Bus& bus, Name name, size_t& at) {
    for (at = 0; at < bus.count(); ++at) {
        kern::String have;
        bus.device(at, have);
        if (name.is(have.c_str())) return true;
    }
    return false;
}

int32_t found_dir(BuiltinEntry& out) {
    out = {.kind = FdKind::kVfsDir, .mode = kDir | 0555};
    return abi::kErrOk;
}

int32_t find_in_bus(const Bus& bus, Path rest, BuiltinEntry& out) {
    if (bus.count() == 0) return abi::kErrNoEnt;
    const Name device = rest.next(), attr = rest.next();
    if (device.empty()) return found_dir(out);
    size_t at = 0;
    if (!rest.empty() || !find_device(bus, device, at)) return abi::kErrNoEnt;
    if (attr.empty()) return found_dir(out);
    for (uint32_t i = 1; i <= bus.attr_count; ++i) {
        if (!attr.is(bus.attrs[i - 1]) || !has_attr(bus, at, i)) continue;
        out = {.kind = FdKind::kDevBusAttr, .fid = i, .service = bus.id << 24 | static_cast<uint32_t>(at), .mode = kReg | 0444};
        return abi::kErrOk;
    }
    return abi::kErrNoEnt;
}

void list_bus(const Bus& bus, Path rest, Listing& to) {
    const Name device = rest.next();
    size_t at = 0;
    if (device.empty()) {
        for (; at < bus.count(); ++at) {
            kern::String name;
            bus.device(at, name);
            to.add(name.c_str(), true);
        }
    } else if (find_device(bus, device, at)) {
        for (uint32_t i = 1; i <= bus.attr_count; ++i) if (has_attr(bus, at, i)) to.add(bus.attrs[i - 1], false);
    }
}

// The next name below directory `dir` on the way to a registered path.
bool child_of(const ServiceEndpoint& svc, const char* dir, size_t len, Name& name, bool& is_dir) {
    if (!svc.active || svc.path.size() <= len || (len > 1 && !prefix_matches(svc.path.data(), svc.path.size(), dir, len))) return false;
    Path rest{svc.path.data() + len, svc.path.size() - len};
    name = rest.next();
    is_dir = svc.is_prefix || !rest.empty();
    return !name.empty();
}

bool leads_to_service(const char* dir, size_t len) {
    Name name{};
    bool is_dir = false;
    for (size_t i = 0; i < g_services.size(); ++i) if (child_of(g_services[i], dir, len, name, is_dir)) return true;
    return false;
}

void list_services(const char* dir, size_t len, Listing& to) {
    Name name{};
    bool is_dir = false;
    for (size_t i = 0; i < g_services.size(); ++i)
        if (child_of(g_services[i], dir, len, name, is_dir) && !to.has(name)) to.add(name, is_dir);
}

int32_t find_in_dev(Path rest, BuiltinEntry& out) {
    const Name name = rest.next();
    if (name.empty()) return found_dir(out);
    if (name.is("bus")) {
        const Name bus = rest.next();
        if (bus.empty()) return found_dir(out);
        for (const Bus& b : kBuses) if (bus.is(b.name)) return find_in_bus(b, rest, out);
    } else if (name.is("cpu")) {
        return find_in_bus(kCpus, rest, out);
    } else if (name.is("dt")) {
        hal::fdt::FdtView fdt;
        bool is_dir = false;
        uint32_t at = 0, len = 0;
        if (!open_boot_fdt(fdt) || !dt_resolve_path(fdt, rest.p, rest.n, is_dir, at, len)) return abi::kErrNoEnt;
        if (is_dir) return found_dir(out);
        out = {.kind = FdKind::kDevDtProp, .fid = len, .service = at, .mode = kReg | 0444};
        return abi::kErrOk;
    } else if (rest.empty() && name.n > 4 && str_eq(name.p, 4, "loop") && name.p[4] != '-') {
        uint32_t number;
        if (!Name{name.p + 4, name.n - 4}.number(number)) return abi::kErrNoEnt;
        if (!loop_device(number)) return abi::kErrNoEnt;
        out = {.kind = FdKind::kLoopDevice, .service = number, .mode = kBlk | 0600};
        return abi::kErrOk;
    } else if (const Fixed* const f = rest.empty() ? find_fixed(kDevFiles, name) : nullptr) {
        out = {.kind = f->kind, .mode = f->mode};
        return abi::kErrOk;
    }
    return abi::kErrNoEnt;
}

void list_dev(Path rest, Listing& to) {
    const Name name = rest.next();
    if (name.empty()) {
        static constexpr const char* kDirs[] = {"bus", "cpu"};
        for (const char* const dir : kDirs) if (!to.has(name_of(dir))) to.add(dir, true);
        if (g_dt_node_count > 0) to.add("dt", true);
        list_fixed(kDevFiles, to);
        for (const LoopDevice& d : g_loops) {
            kern::String node;
            node.fmt("loop%u", d.number);
            to.add(node.c_str(), false);
        }
    } else if (name.is("bus")) {
        const Name bus = rest.next();
        for (const Bus& b : kBuses) {
            if (bus.empty() && b.count() != 0) to.add(b.name, true);
            else if (bus.is(b.name)) list_bus(b, rest, to);
        }
    } else if (name.is("cpu")) {
        list_bus(kCpus, rest, to);
    } else if (name.is("dt")) {
        hal::fdt::FdtView fdt;
        bool is_dir = false;
        uint32_t at = 0, len = 0;
        if (open_boot_fdt(fdt) && dt_resolve_path(fdt, rest.p, rest.n, is_dir, at, len) && is_dir) dt_list_dir(fdt, at, to);
    }
}

int32_t find_in_proc(Path rest, BuiltinEntry& out) {
    const Name name = rest.next(), file = rest.next();
    uint32_t pid = 0;
    if (name.empty()) return found_dir(out);
    if (!rest.empty()) return abi::kErrNoEnt;
    if (name.number(pid)) {
        const Task* const task = find_task_by_id(pid);
        if (!task) return abi::kErrNoEnt;
        if (file.empty()) {
            out = {.kind = FdKind::kVfsDir, .fid = pid, .service = 1, .mode = kDir | 0555, .uid = task->uid, .gid = task->gid};
            return abi::kErrOk;
        }
        const Fixed* const f = find_fixed(kTaskFiles, file);
        if (!f) return abi::kErrNoEnt;
        out = {.kind = f->kind, .fid = pid, .service = task->id_round, .mode = f->mode, .uid = task->uid, .gid = task->gid};
        return abi::kErrOk;
    }
    const Fixed* const f = file.empty() ? find_fixed(kProcFiles, name) : nullptr;
    if (!f) return abi::kErrNoEnt;
    out = {.kind = f->kind, .mode = f->mode};
    return abi::kErrOk;
}

int32_t find_in_boot(Path rest, BuiltinEntry& out) {
    if (rest.empty()) return found_dir(out);
    for (uint32_t i = 0; i < g_boot->module_count; ++i) {
        if (!str_eq(rest.p, rest.n, g_boot->modules[i].name)) continue;
        out = {.kind = FdKind::kBootElf, .fid = i, .mode = kReg | 0555};
        return abi::kErrOk;
    }
    return abi::kErrNoEnt;
}

void list_root(Listing& to) {
    kern::Vec<Name> dirs;
    auto add_dir = [&](Name name) {
        size_t at = 0;
        int order = -1;
        for (; at < dirs.size(); ++at) {
            const Name& e = dirs[at];
            order = memcmp(name.p, e.p, name.n < e.n ? name.n : e.n);
            if (order == 0) order = name.n < e.n ? -1 : name.n > e.n;
            if (order <= 0) break;
        }
        if (at == dirs.size() || order != 0) dirs.insert(at, name);
    };
    static constexpr const char* kDirs[] = {"boot", "dev", "etc", "proc", "srv", "tmp"};
    for (const char* const name : kDirs) add_dir(name_of(name));
    for (size_t i = 0; i < g_services.size(); ++i) {
        const ServiceEndpoint& svc = g_services[i];
        if (!svc.active || !svc.is_prefix) continue;
        Path rest{svc.path.data(), svc.path.size()};
        const Name name = rest.next();
        if (!name.empty() && rest.empty()) add_dir(name);
    }
    for (size_t i = 0; i < dirs.size(); ++i) to.add(dirs[i], true);
    dirs.release();
}

void list_srv(Listing& to) {
    static constexpr const char* kNames[] = {"cons", "blk", "ext2", "net", "tmpfs", "svc"};
    for (const char* const name : kNames) {
        kern::String full("/srv/");
        full += name;
        const char* target = nullptr;
        size_t len = 0;
        if (resolve_srv_target(full.c_str(), full.size(), &target, &len)) to.add(name, false);
    }
}

// The directories that were opened so far, for their descriptors. Only what exists gets here, apart from /proc/<pid>.
kern::Vec<kern::ByteBuf> g_dirs;

uint32_t dir_number(const char* path, size_t len) {
    for (size_t i = 0; i < g_dirs.size(); ++i) if (str_eq(path, len, g_dirs[i].data())) return static_cast<uint32_t>(i + 1);
    kern::ByteBuf copy{};
    if (!copy.assign(path, len)) return 0;
    if (g_dirs.push_back(copy)) return static_cast<uint32_t>(g_dirs.size());
    copy.release();
    return 0;
}

uint32_t hash_of(const void* data, size_t len) {
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < len; ++i) h = (h ^ static_cast<const uint8_t*>(data)[i]) * 16777619u;
    return h != 0 ? h : 1;
}

// The same for a path and for its descriptor.
uint32_t inode_of(const BuiltinEntry& e, const char* path, size_t len) {
    if (e.kind == FdKind::kVfsDir && e.service == 0) return hash_of(path, len);
    const uint32_t id[] = {static_cast<uint32_t>(e.kind), e.kind == FdKind::kService ? 0 : e.fid, e.service};
    return hash_of(id, sizeof(id));
}

bool has_size(const BuiltinEntry& e) {
    return e.kind == FdKind::kLoopDevice || e.kind == FdKind::kBootElf || e.kind == FdKind::kDevDtProp || (e.kind == FdKind::kDevBusAttr && !is_cpu_probe(e.service >> 24, e.fid));
}

uint32_t size_of(const BuiltinEntry& e) {
    if (e.kind == FdKind::kLoopDevice) return loop_device(e.service)->size;
    if (e.kind == FdKind::kService) return e.fid; // device_server_reply()
    if (e.kind == FdKind::kDevKlog) {
        kern::SpinLockGuard guard(g_klog_lock);
        return static_cast<uint32_t>(klog_size());
    }
    if (!has_size(e)) return 0;
    if (e.kind == FdKind::kBootElf) return static_cast<uint32_t>(g_boot->modules[e.fid].size);
    if (e.kind == FdKind::kDevDtProp) return e.fid;
    kern::String out;
    format_dev_bus_attr(e.service >> 24, e.service & kAll, e.fid, out);
    return static_cast<uint32_t>(out.size());
}

uint64_t time_of(const BuiltinEntry& e) {
    return e.kind == FdKind::kBootElf ? KRNL_BUILD_EPOCH : e.kind == FdKind::kService ? g_services[e.service].since : g_boot_epoch;
}

bool may_open(Task& t, const BuiltinEntry& e, uint32_t flags) {
    const bool log = e.kind == FdKind::kDevKlog || e.kind == FdKind::kDevKcons;
    if (t.uid == 0 || (t.caps & kCapSuper) != 0 || (log && (t.caps & kCapConsole) != 0)) return true;
    const uint32_t bits = t.uid == e.uid ? e.mode >> 6 : in_group(t, e.gid) ? e.mode >> 3 : e.mode;
    if ((flags & (abi::kOpenRead | abi::kOpenWrite)) == 0) flags |= abi::kOpenRead;
    return ((flags & abi::kOpenRead) == 0 || (bits & 4u) != 0) && ((flags & abi::kOpenWrite) == 0 || (bits & 2u) != 0);
}

// Takes over the console output of the kernel.
int32_t claim_kcons(const Task& t) {
    kern::SpinLockGuard guard(g_klog_lock);
    const int32_t cur = g_kcons_owner_id;
    if (cur >= 0 && cur != static_cast<int32_t>(t.pid)) {
        const Task* o = find_task_by_id(static_cast<uint32_t>(cur));
        if (o && o->state != TaskState::kExited && o->state != TaskState::kUnused) return abi::kErrExists;
    }
    // Everything logged so far went to the hardware directly.
    g_kcons_cursor = g_klog_seq;
    __atomic_store_n(&g_kcons_pending, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_kcons_owner_id, static_cast<int32_t>(t.pid), __ATOMIC_RELEASE);
    return abi::kErrOk;
}

// Nobody can make files here: why the path is missing.
int32_t not_creatable(const char* path, size_t len) {
    while (len > 1 && path[len - 1] != '/') --len;
    if (len > 1) --len;
    BuiltinEntry parent;
    const int32_t r = find_kernel_path(path, len, parent);
    return r < 0 ? r : parent.is_dir() ? abi::kErrPerm : abi::kErrNoEnt;
}

int32_t stat_entry(const abi::Sqe& sqe, const BuiltinEntry& e, uint32_t inode) {
    const abi::ClockTime time{time_of(e), 0, 0};
    const uint32_t size = size_of(e);
    const uint32_t blocks = e.kind == FdKind::kDevKlog ? 0 : size / 512u + (size % 512u != 0);
    const abi::StatInfo info{.inode = inode, .kind = e.is_dir() ? 2u : has_size(e) ? 1u : 4u, .size = size, .blocks = blocks};
    if ((sqe.op_flags & abi::kStatMtime) != 0 &&
        (!sqe.aux[1] || !copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[1]), &time, sizeof(time)))) return abi::kErrPerm;
    if (sqe.aux[0] != 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &info, sizeof(info))) return abi::kErrPerm;
    return (sqe.op_flags & abi::kStatMode) != 0 ? static_cast<int32_t>(abi::kStatModeValid | (e.mode & 07777u)) : abi::kErrOk;
}

// kChmod, kChown and kSetTimes. They last as long as the server.
int32_t change_entry(Task& t, const BuiltinEntry& e, abi::FileControl op, const abi::FileAttributes& to) {
    if (e.kind != FdKind::kService) return abi::kErrPerm;
    ServiceEndpoint& svc = g_services[e.service];
    const bool root = t.uid == 0 || (t.caps & kCapSuper) != 0;
    if (!root && t.uid != svc.uid) return abi::kErrPerm;
    if (op == abi::FileControl::kSetTimes) svc.since = to.mtime;
    else if (op == abi::FileControl::kChmod) svc.mode = static_cast<uint16_t>(to.mode & 0777u);
    else {
        const uint32_t uid = to.uid == UINT32_MAX ? svc.uid : to.uid, gid = to.gid == UINT32_MAX ? svc.gid : to.gid;
        if (uid > UINT16_MAX || gid > UINT16_MAX) return abi::kErrInval;
        if (!root && (uid != svc.uid || (gid != svc.gid && !in_group(t, gid)))) return abi::kErrPerm;
        svc.uid = static_cast<uint16_t>(uid), svc.gid = static_cast<uint16_t>(gid);
    }
    return abi::kErrOk;
}

int32_t control_entry(Task* t, const abi::Sqe& sqe, const BuiltinEntry& e, uint32_t inode) {
    using Op = abi::FileControl;
    const Op op = static_cast<Op>(sqe.op_flags);
    const uint32_t shm = static_cast<uint32_t>(sqe.aux[0]);
    const hal::VirtAddr at = shm_user_va(t, shm);
    abi::FileAttributes a{};
    if (at == 0 || !validate_shm_range(shm, 0, sizeof(a))) return abi::kErrInval;
    switch (op) {
    case Op::kStat:
    case Op::kLstat: {
        const uint32_t size = size_of(e), time = static_cast<uint32_t>(time_of(e));
        a = {.inode = inode, .mode = e.mode, .size = size, .blocks = size / 512u + (size % 512u != 0), .block_size = 4096, .links = 1,
             .uid = e.uid, .gid = e.gid, .atime = time, .mtime = time, .ctime = time};
        return copy_to_user(at, &a, sizeof(a)) ? kKernelDevice : static_cast<int32_t>(abi::kErrPerm);
    }
    case Op::kSetTimes:
    case Op::kChmod:
    case Op::kChown:
        return copy_from_user(&a, at, sizeof(a)) ? change_entry(*t, e, op, a) : static_cast<int32_t>(abi::kErrPerm);
    case Op::kReadlink:
        return abi::kErrInval;
    default:
        return abi::kErrNotImpl;
    }
}

template <size_t N>
bool fixed_of(const Fixed (&files)[N], FdKind kind, BuiltinEntry& out) {
    for (const Fixed& f : files) {
        if (f.kind != kind) continue;
        out.mode = f.mode;
        return true;
    }
    return false;
}

// What a descriptor refers to; false if that is no file of the kernel nor one that a server registered.
bool entry_of(const FdEntry& fd, BuiltinEntry& out, uint32_t& inode) {
    const char* path = "";
    size_t len = 0;
    out = {.kind = fd.kind, .fid = fd.server_fid, .service = fd.service_idx};
    if (fd.kind == FdKind::kService) {
        const ServiceEndpoint* const svc = service_of(fd);
        if (!svc || svc->is_prefix) return false;
        out = service_entry(fd.service_idx);
    } else if (fd.kind == FdKind::kLoopDevice) {
        out.mode = kBlk | 0600;
    } else if (fd.kind == FdKind::kVfsDir) {
        out.mode = kDir | 0555;
        if (fd.service_idx == 0) path = g_dirs[fd.server_fid - 1].data(), len = g_dirs[fd.server_fid - 1].size();
    } else if (fd.kind == FdKind::kDevBusAttr || fd.kind == FdKind::kDevDtProp) {
        out.mode = kReg | 0444;
    } else if (fd.kind == FdKind::kBootElf) {
        out.mode = kReg | 0555;
    } else if (!fixed_of(kDevFiles, fd.kind, out) && !fixed_of(kProcFiles, fd.kind, out) && !fixed_of(kTaskFiles, fd.kind, out)) {
        return false;
    }
    const bool task_entry = (fd.kind == FdKind::kVfsDir && fd.service_idx != 0) || fd.kind == FdKind::kProcStatus ||
                            fd.kind == FdKind::kProcFds || fd.kind == FdKind::kProcFdInfo;
    if (const Task* const task = task_entry ? find_task_by_id(fd.server_fid) : nullptr) out.uid = task->uid, out.gid = task->gid;
    inode = inode_of(out, path, len);
    return true;
}

} // namespace

int32_t find_kernel_path(const char* path, size_t len, BuiltinEntry& out) {
    Path rest{path, len};
    const Name top = rest.next();
    out = {};
    int32_t r = abi::kErrNoEnt;
    if (top.empty()) return found_dir(out);
    if (top.is("dev")) r = find_in_dev(rest, out);
    else if (top.is("proc")) r = find_in_proc(rest, out);
    else if (top.is("boot")) r = find_in_boot(rest, out);
    else if ((top.is("tmp") || top.is("etc") || top.is("srv")) && rest.empty()) return found_dir(out);
    // The way to a device of a server
    return r == abi::kErrNoEnt && top.is("dev") && leads_to_service(path, len) ? found_dir(out) : r;
}

int32_t exact_service(const char* path, size_t len) {
    for (size_t i = 0; i < g_services.size(); ++i)
        if (g_services[i].active && !g_services[i].is_prefix && str_eq(path, len, g_services[i].path.data())) return static_cast<int32_t>(i);
    return -1;
}

BuiltinEntry service_entry(uint32_t i) {
    const ServiceEndpoint& svc = g_services[i];
    const uint32_t type = svc.is_prefix ? kDir : svc.block ? kBlk : str_starts_with(svc.path.data(), svc.path.size(), "/dev/") ? kChr : kReg;
    // Directories of servers: who may read may also enter
    const uint32_t mode = svc.is_prefix ? svc.mode | (svc.mode & 0444u) >> 2 : svc.mode;
    return {.kind = FdKind::kService, .service = i, .mode = type | mode, .uid = svc.uid, .gid = svc.gid};
}

int32_t open_kernel_path(Task* t, const abi::Sqe& sqe, const char* path, size_t len) {
    BuiltinEntry e;
    const int32_t r = find_kernel_path(path, len, e);
    if (r < 0) return r == abi::kErrNoEnt && (sqe.op_flags & abi::kOpenCreate) != 0 ? not_creatable(path, len) : r;
    if (abi::must_create(sqe.op_flags)) return abi::kErrExists;
    if (!may_open(*t, e, sqe.op_flags) || (e.is_dir() && (sqe.op_flags & abi::kOpenWrite) != 0)) return abi::kErrPerm;
    if (e.is_dir() && e.service == 0 && (e.fid = dir_number(path, len)) == 0) return abi::kErrNoMem;
    if (const int32_t claimed = e.kind == FdKind::kDevKcons ? claim_kcons(*t) : abi::kErrOk; claimed < 0) return claimed;
    LoopDevice* loop = e.kind == FdKind::kLoopDevice ? loop_device(e.service) : nullptr;
    if (loop) {
        if ((sqe.op_flags & abi::kOpenWrite) && !(loop->backing.flags & abi::kOpenWrite)) return abi::kErrPerm;
        // As in blk-srv, mount and mkfs claims exclude one another while ordinary opens remain possible.
        if ((sqe.op_flags & abi::kOpenExclusive) && loop->exclusive) return abi::kErrBusy;
    }
    const int32_t fd = alloc_fd(t, e.kind, e.service, sqe.op_flags, e.fid);
    if (fd >= 0 && loop) {
        ++loop->opens;
        if (sqe.op_flags & abi::kOpenExclusive) loop->exclusive = true;
    }
    if (fd >= 0) {
        if (OpenFile* f = open_file(process_of(t).fds[fd])) (void)f->path.assign(path, len);
    }
    return fd;
}

int32_t kernel_path_op(Task* t, const abi::Sqe& sqe, abi::OpCode op, const char* path, size_t len, int32_t svc) {
    BuiltinEntry e;
    const int32_t r = svc >= 0 ? (e = service_entry(static_cast<uint32_t>(svc)), 0) : find_kernel_path(path, len, e);
    const bool makes = op == abi::OpCode::kMkdir ||
                       (op == abi::OpCode::kFileControl && sqe.op_flags == static_cast<uint32_t>(abi::FileControl::kSymlink));
    if (makes) return r == abi::kErrOk ? static_cast<int32_t>(abi::kErrExists) : r == abi::kErrNoEnt ? not_creatable(path, len) : r;
    if (r < 0) return r;
    if (op == abi::OpCode::kStat) return (sqe.op_flags & abi::kStatMount) != 0 ? static_cast<int32_t>(abi::kErrNotImpl) : stat_entry(sqe, e, inode_of(e, path, len));
    return op == abi::OpCode::kFileControl ? control_entry(t, sqe, e, inode_of(e, path, len)) : static_cast<int32_t>(abi::kErrPerm);
}

int32_t kernel_fd_op(Task* t, const abi::Sqe& sqe, abi::OpCode op, const FdEntry& fd) {
    BuiltinEntry e;
    uint32_t inode = 0;
    if (!entry_of(fd, e, inode)) return abi::kErrNotImpl;
    return op == abi::OpCode::kStat ? stat_entry(sqe, e, inode) : control_entry(t, sqe, e, inode);
}

int32_t device_server_reply(Task* t, const abi::Sqe& sqe, uint32_t svc, int32_t st, const char* path, size_t len) {
    if (st < 0) return st;
    BuiltinEntry e = service_entry(svc);
    const uint32_t kind = static_cast<uint32_t>(st) >> 28, size = static_cast<uint32_t>(st) & 0x0FFFFFFFu;
    if (kind == 1 && size != 0) e.fid = size;
    if (kind != 2) e.mode = (e.fid != 0 ? kReg : kChr) | g_services[svc].mode;
    if ((t->pending_stat_mode & abi::kStatModeValid) != 0) e.mode = (e.mode & kTypeMask) | (t->pending_stat_mode & 07777u);
    return control_entry(t, sqe, e, hash_of(path, len));
}

void list_kernel_dir(const FdEntry& fd, kern::String& out) {
    Listing to{out};
    if (fd.service_idx != 0) {
        if (find_task_by_id(fd.server_fid)) list_fixed(kTaskFiles, to);
        return;
    }
    const kern::ByteBuf& path = g_dirs[fd.server_fid - 1];
    Path rest{path.data(), path.size()};
    const Name top = rest.next();
    if (top.empty()) {
        list_root(to);
    } else if (top.is("dev")) {
        list_services(path.data(), path.size(), to);
        list_dev(rest, to);
    } else if (top.is("proc")) {
        list_fixed(kProcFiles, to);
        list_services(path.data(), path.size(), to);
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].state == TaskState::kUnused) continue;
            kern::String pid;
            pid.fmt("%u", g_tasks[i].id);
            to.add(pid.c_str(), true);
        }
    } else if (top.is("boot")) {
        for (uint32_t i = 0; i < g_boot->module_count; ++i) to.add(g_boot->modules[i].name, false);
    } else if (top.is("srv")) {
        list_srv(to);
    } else {
        list_services(path.data(), path.size(), to);
    }
}

} // namespace kern_int
