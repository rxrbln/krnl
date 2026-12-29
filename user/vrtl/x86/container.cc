// vrtl: "vrtl run", a program of a container image in a Linux guest of its own
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "container.h"

#include "abi/pci.h"
#include "common/json.h"
#include "devices.h"
#include "hw/pci_config.h"
#include "hw/virtio.h"
#include "machine.h"
#include "options.h"
#include "session.h"
#include "share.h"
#include "snapshot.h"
#include "virtio_fs.h"
#include "virtio_vsock.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/poll.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

constexpr int kFailed = 125; // the exit code when not even the program failed, as other tools have it

int usage(FILE* to) {
    fputs("usage: vrtl run [OPTIONS] IMAGE [COMMAND [ARGS]]\n"
          "Runs a program of a container image in a Linux guest of its own. IMAGE is a directory with\n"
          "the files, an OCI bundle (config.json) or a disk with a file system.\n"
          "  -m, --memory MIB\n"
          "      --smp CPUS\n"
          "      --net user|none|bridge=INTERFACE  network, user by default\n"
          "      --mac ADDRESS                     of the network card\n"
          "      --dns IP                          upstream IPv4 DNS server\n"
          "  -p, --publish [ADDRESS:]PORT:GUEST-PORT[/udp]\n"
          "  -v, --volume DIRECTORY:PATH[,ro]      a directory of the host in the container\n"
          "  -e, --env NAME=VALUE\n"
          "  -u, --user USER[:GROUP]\n"
          "  -w, --dir PATH                        where the program starts\n"
          "      --hostname NAME\n"
          "  -t, --tty, --no-tty                   a terminal, by default if there is one\n"
          "      --keep                            changes go to the image, not to memory\n"
          "      --allow-bundle-mounts             allow absolute root.path and read-only bind mounts in config.json\n"
          "      --allow-bundle-mounts-rw          also allow writable bind mounts in config.json\n"
          "      --kernel FILE, --initrd FILE\n"
          "      --verbose                         messages of the guest's kernel\n"
          "  -h, --help\n",
          to);
    return to == stdout ? 0 : kFailed;
}

constexpr option kOptions[] = {
    {"memory", required_argument, nullptr, 'm'}, {"smp", required_argument, nullptr, 0},      {"net", required_argument, nullptr, 0},     {"mac", required_argument, nullptr, 0},
    {"dns", required_argument, nullptr, 0},
    {"publish", required_argument, nullptr, 'p'}, {"volume", required_argument, nullptr, 'v'}, {"env", required_argument, nullptr, 'e'},   {"user", required_argument, nullptr, 'u'},
    {"dir", required_argument, nullptr, 'w'},    {"hostname", required_argument, nullptr, 0}, {"tty", no_argument, nullptr, 't'},         {"no-tty", no_argument, nullptr, 0},
    {"keep", no_argument, nullptr, 0},           {"no-keep", no_argument, nullptr, 0},        {"allow-bundle-mounts", no_argument, nullptr, 0}, {"no-allow-bundle-mounts", no_argument, nullptr, 0},
    {"allow-bundle-mounts-rw", no_argument, nullptr, 0}, {"no-allow-bundle-mounts-rw", no_argument, nullptr, 0},
    {"kernel", required_argument, nullptr, 0},   {"initrd", required_argument, nullptr, 0},
    {"verbose", no_argument, nullptr, 0},        {"no-verbose", no_argument, nullptr, 0},     {"help", no_argument, nullptr, 'h'},              {nullptr, 0, nullptr, 0},
};

struct Container {
    unsigned long mib = 512, cpus = 0;
    NetSpec net;
    std::string image, root;
    const char *kernel = "/lib/vrtl/linux", *initrd = "/lib/vrtl/initrd";
    bool help = false, verbose = false, tty = isatty(0) && isatty(1), keep = false, disk = false, allow_bundle_mounts = false, allow_bundle_mounts_rw = false, custom_mem = false;
    std::vector<ShareSpec> shares;
    Program program;

    Container() { net.kind = "user"; }
    bool parse(int argc, char** argv); // false after a message
    bool read_image();                 // prints why it cannot
    void set_defaults();

private:
    bool parse_option(const char* option, const char* value);
    void add_volume(const std::string& directory, const std::string& path, bool read_only);
    bool read_bundle(const usr::Json& json);
};

bool has_dotdot(std::string_view p) {
    if (p.find('\0') != p.npos) return true;
    for (size_t i = 0; i < p.size();) {
        const size_t slash = p.find('/', i);
        const size_t end = slash == p.npos ? p.size() : slash;
        if (p.substr(i, end - i) == "..") return true;
        i = slash == p.npos ? p.size() : slash + 1u;
    }
    return false;
}

bool is_root_path(std::string_view p) {
    if (p.empty()) return false;
    for (const char c : p)
        if (c != '/') return false;
    return true;
}

bool has_symlink_under(const std::string& base, std::string_view rel) {
    std::string cur = base;
    while (cur.size() > 1u && cur.back() == '/') cur.pop_back();
    for (size_t i = 0; i < rel.size();) {
        while (i < rel.size() && rel[i] == '/') ++i;
        if (i >= rel.size()) break;
        const size_t slash = rel.find('/', i);
        const size_t end = slash == rel.npos ? rel.size() : slash;
        if (cur != "/") cur += '/';
        cur.append(rel.data() + i, end - i);
        struct stat st{};
        if (lstat(cur.c_str(), &st) != 0 || S_ISLNK(st.st_mode)) return true;
        i = end;
    }
    return false;
}

std::string text(const usr::Json::Node* v) {
    std::string s;
    if (v && v->type == usr::Json::Type::kString) usr::Json::each_byte(*v, [&s](char c) { s += c; });
    return s;
}

bool has_nul(const std::string& s) { return s.find('\0') != std::string::npos; }

void Container::add_volume(const std::string& directory, const std::string& path, bool read_only) {
    char name[24];
    snprintf(name, sizeof(name), "volume%zu", shares.size());
    shares.push_back({name, directory, read_only});
    program.mounts.push_back({name, path, read_only});
}

bool Container::parse_option(const char* option, const char* value) {
    if (!strcmp(option, "memory")) {
        constexpr unsigned long kMinMib = 64;
        if (parse_number(option, value, kMinMib, kMaxMib, mib)) return custom_mem = true, true;
        return false;
    }
    if (!strcmp(option, "smp")) return parse_number(option, value, 1, kMaxCpus, cpus);
    if (!strcmp(option, "volume")) {
        std::string_view v = value;
        constexpr std::string_view kReadOnly = ",ro";
        const bool read_only = v.size() > kReadOnly.size() && v.substr(v.size() - kReadOnly.size()) == kReadOnly;
        if (read_only) v = v.substr(0, v.size() - kReadOnly.size());
        const size_t colon = v.rfind(':');
        if (colon == v.npos || colon == 0 || colon + 1 >= v.size()) return false;
        const std::string_view dest = v.substr(colon + 1);
        if (dest[0] != '/' || has_dotdot(dest)) return false;
        add_volume(std::string(v.substr(0, colon)), std::string(dest), read_only);
        return true;
    }
    if (!strcmp(option, "env")) return program.variables.push_back(value), strchr(value, '=') != nullptr;
    if (!strcmp(option, "user")) return program.user = value, true;
    if (!strcmp(option, "dir")) return program.directory = value, true;
    if (!strcmp(option, "hostname")) return program.host_name = value, true;
    if (!strcmp(option, "kernel")) return kernel = value, true;
    if (!strcmp(option, "initrd")) return initrd = value, true;
    if (!strcmp(option, "help")) return help = true;
    return parse_switch(option, "tty", tty) || parse_switch(option, "keep", keep) || parse_switch(option, "verbose", verbose) ||
           parse_switch(option, "allow-bundle-mounts", allow_bundle_mounts) || parse_switch(option, "allow-bundle-mounts-rw", allow_bundle_mounts_rw) || net.parse(option, value);
}

bool Container::parse(int argc, char** argv) {
    const char *name = nullptr, *value = nullptr;
    int got;
    while (!help && (got = next_option(argc, argv, kOptions, name, value)) != 0)
        if (got < 0 || (!parse_option(name, value) && bad_option(name, value))) return false;
    if (help) return true;
    if (optind == argc) return usage(stderr), false;
    if (!net.valid()) return fputs("vrtl: the options of the network do not fit together\n", stderr), false;
    image = argv[optind];
    for (int i = optind + 1; i < argc; ++i) program.arguments.push_back(argv[i]);
    return true;
}

// The options and the command line have precedence over the bundle.
bool Container::read_bundle(const usr::Json& json) {
    const usr::Json::Node *config = json.root(), *process = json.get(config, "process"), *user = json.get(process, "user"), *files = json.get(config, "root");
    auto is_true = [](const usr::Json::Node* v) { return v && v->type == usr::Json::Type::kBool && v->text[0] == 't'; };
    if (program.arguments.empty())
        for (const auto* v = json.first(json.get(process, "args")); v; v = json.next(v)) {
            const std::string s = text(v);
            if (has_nul(s)) return fputs("vrtl: invalid NUL byte in config.json\n", stderr), false;
            program.arguments.push_back(s);
        }
    std::vector<std::string> variables;
    for (const auto* v = json.first(json.get(process, "env")); v; v = json.next(v)) {
        const std::string s = text(v);
        if (has_nul(s)) return fputs("vrtl: invalid NUL byte in config.json\n", stderr), false;
        variables.push_back(s);
    }
    variables.insert(variables.end(), program.variables.begin(), program.variables.end());
    program.variables = std::move(variables);
    if (program.directory.empty()) {
        program.directory = text(json.get(process, "cwd"));
        if (has_nul(program.directory)) return fputs("vrtl: invalid NUL byte in config.json\n", stderr), false;
    }
    uint64_t uid = 0, gid = 0;
    if (program.user.empty() && usr::Json::number(json.get(user, "uid"), uid)) {
        char numbers[48];
        (void)usr::Json::number(json.get(user, "gid"), gid);
        snprintf(numbers, sizeof(numbers), "%llu:%llu", static_cast<unsigned long long>(uid), static_cast<unsigned long long>(gid));
        program.user = numbers;
    }
    if (const std::string name = text(json.get(config, "hostname")); !name.empty() && program.host_name == Program().host_name) {
        if (has_nul(name)) return fputs("vrtl: invalid NUL byte in config.json\n", stderr), false;
        program.host_name = name;
    }
    if (is_true(json.get(process, "noNewPrivileges"))) program.flags |= AGENT_NO_NEW_PRIVS;
    if (is_true(json.get(files, "readonly"))) program.flags |= AGENT_READ_ONLY;
    if (const usr::Json::Node* res = json.get(json.get(config, "linux"), "resources")) {
        uint64_t mem_lim = 0;
        if (!custom_mem && usr::Json::number(json.get(json.get(res, "memory"), "limit"), mem_lim) && mem_lim >= (64ull << 20)) {
            const unsigned long lim_mib = static_cast<unsigned long>(mem_lim >> 20);
            mib = lim_mib < kMaxMib ? lim_mib : kMaxMib;
        }
        uint64_t quota = 0, period = 100000;
        if (!cpus && usr::Json::number(json.get(json.get(res, "cpu"), "quota"), quota) && quota > 0) {
            (void)usr::Json::number(json.get(json.get(res, "cpu"), "period"), period);
            if (!period) period = 100000;
            unsigned long want = static_cast<unsigned long>((quota + period - 1u) / period);
            if (want < 1) want = 1;
            if (want > kMaxCpus) want = kMaxCpus;
            cpus = want;
        }
    }
    const std::string path = text(json.get(files, "path"));
    if (has_dotdot(path) || is_root_path(path) || (!allow_bundle_mounts && !path.empty() && path[0] == '/')) {
        fprintf(stderr, "vrtl: invalid root path in %s/config.json\n", image.c_str());
        return false;
    }
    const std::string rel = path.empty() ? "rootfs" : path;
    root = (!path.empty() && path[0] == '/') ? path : image + "/" + rel;
    if (!allow_bundle_mounts && has_symlink_under(image, rel)) {
        fprintf(stderr, "vrtl: symlinked rootfs rejected in %s/config.json\n", image.c_str());
        return false;
    }
    struct stat rst{};
    std::string trimmed = root;
    while (trimmed.size() > 1u && trimmed.back() == '/') trimmed.pop_back();
    if (lstat(trimmed.c_str(), &rst) != 0 || !S_ISDIR(rst.st_mode)) {
        fprintf(stderr, "vrtl: invalid root directory %s\n", root.c_str());
        return false;
    }
    if (!allow_bundle_mounts && !allow_bundle_mounts_rw) return true;
    // Allow bind mounts from config.json (no '..' traversal); writable only when --allow-bundle-mounts-rw is passed.
    for (const auto* m = json.first(json.get(config, "mounts")); m; m = json.next(m)) {
        const std::string type = text(json.get(m, "type")), src = text(json.get(m, "source")), dst = text(json.get(m, "destination"));
        bool bind = type == "bind", ro = false;
        for (const auto* o = json.first(json.get(m, "options")); o; o = json.next(o)) {
            const std::string opt = text(o);
            bind |= opt == "bind" || opt == "rbind";
            ro |= opt == "ro";
        }
        if (!bind || (!ro && !allow_bundle_mounts_rw) || src.empty() || has_dotdot(src) || dst.empty() || dst[0] != '/' || has_dotdot(dst)) continue;
        add_volume(src, dst, ro);
    }
    return true;
}

bool Container::read_image() {
    struct stat st{};
    if (stat(image.c_str(), &st) != 0) return perror(image.c_str()), false;
    disk = !S_ISDIR(st.st_mode);
    root = image;
    if (disk) return true;
    const std::string cfg = image + "/config.json";
    if (lstat(cfg.c_str(), &st) != 0) return errno == ENOENT ? true : (perror(cfg.c_str()), false);
    if (!S_ISREG(st.st_mode)) return fprintf(stderr, "vrtl: %s is not a regular file\n", cfg.c_str()), false;
    const int fd = open(cfg.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) return perror(cfg.c_str()), false;
    struct stat fst{};
    if (fstat(fd, &fst) != 0 || !S_ISREG(fst.st_mode)) {
        close(fd);
        fprintf(stderr, "vrtl: %s is not a regular file\n", cfg.c_str());
        return false;
    }
    constexpr size_t kMaxConfig = 1u << 20;
    std::string all;
    char part[4096];
    for (;;) {
        const ssize_t n = read(fd, part, sizeof(part));
        if (n < 0) {
            if (errno == EINTR) continue;
            close(fd);
            return perror(cfg.c_str()), false;
        }
        if (n == 0) break;
        if (all.size() + static_cast<size_t>(n) > kMaxConfig) {
            close(fd);
            fprintf(stderr, "vrtl: %s is too large\n", cfg.c_str());
            return false;
        }
        all.append(part, static_cast<size_t>(n));
    }
    close(fd);
    usr::Json json;
    if (json.parse(all.data(), all.size()) && json.root()->type == usr::Json::Type::kObject) return read_bundle(json);
    fprintf(stderr, "vrtl: %s is not understood\n", cfg.c_str());
    return false;
}

void Container::set_defaults() {
    auto has = [this](std::string_view name) {
        for (const std::string& v : program.variables)
            if (v.size() > name.size() && v[name.size()] == '=' && std::string_view(v).substr(0, name.size()) == name) return true;
        return false;
    };
    const char* term = getenv("TERM");
    if (!has("PATH")) program.variables.push_back("PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin");
    if (tty && !has("TERM")) program.variables.push_back(std::string("TERM=") + (term ? term : "xterm"));
    if (program.arguments.empty()) program.arguments.push_back("/bin/sh");
    if (tty) program.flags |= AGENT_TTY;
    if (disk) program.flags |= AGENT_DISK;
    if (keep) program.flags |= AGENT_KEEP;
    constexpr long kEnough = 8;
    const long online = sysconf(_SC_NPROCESSORS_ONLN);
    if (!cpus) cpus = static_cast<unsigned long>(online < 1 ? 1 : online < kEnough ? online : kEnough);
}

std::string command_line(const Container& c) {
    std::string s = "console=ttyS0 reboot=k panic=-1";
    if (!c.verbose) s += " quiet";
    if (c.net.is_user()) s += " ip=10.0.3.15::10.0.3.2:255.255.255.0::eth0:off:10.0.3.3";
    else if (c.net.kind) s += " ip=dhcp";
    return s;
}

// --- Container template snapshot/restore (VRTL_CONTAINER_TEMPLATE) ---

constexpr uint64_t kTemplateSnapMagic = 0x50414E534C545256ull; // "VRTLSNAP"
constexpr uint64_t kTemplateMetaMagic = 0x54454D434C545256ull; // "VRTLCMET"
constexpr uint32_t kTemplateMetaVersion = 1u;
constexpr uint32_t kTemplateFlagDisk = 1u << 0;
constexpr uint32_t kTemplateFlagNet = 1u << 1;
constexpr uint32_t kMaxTemplateSlots = 32u;
constexpr uint32_t kMaxTemplateQueues = 32u;
constexpr uint32_t kMaxTemplateMsix = 64u;
constexpr uint32_t kPciRegBar4Off = abi::kPciRegBar0 + 16u;
constexpr uint32_t kPciRegBar5Off = abi::kPciRegBar0 + 20u;
constexpr uint32_t kVirtioMsixTableOff = 0x4000u; // VirtioDevice::kMemory / 2

struct [[gnu::packed]] SnapPrefixCheck {
    uint64_t magic;
    uint32_t version;
    uint32_t flags;
};

struct [[gnu::packed]] SnapV2MetaCheck {
    uint64_t ram_size;
    uint32_t cpu_count;
    uint32_t tsc_khz;
};

struct [[gnu::packed]] VirtioQueueState {
    uint16_t size;
    uint16_t vector;
    uint16_t enabled;
    uint16_t pad;
    uint64_t desc;
    uint64_t avail;
    uint64_t used;
};

struct [[gnu::packed]] PciSlotState {
    uint16_t vendor;
    uint16_t device;
    uint32_t cmd;
    uint32_t bar0;
    uint32_t bar1_lo;
    uint32_t bar1_hi;
    uint32_t bar4;
    uint32_t bar5;
    uint32_t msix_off;
    uint32_t msix_reg;
    uint32_t msix_count;
    hw::MsixEntry msix[kMaxTemplateMsix];
    uint64_t accepted;
    uint16_t config_vector;
    uint8_t status;
    uint8_t pad;
    uint32_t queue_count;
    VirtioQueueState queues[kMaxTemplateQueues];
};

struct [[gnu::packed]] TemplateMeta {
    uint64_t magic;
    uint32_t version;
    uint32_t flags;
    uint64_t ram_size;
    uint32_t cpu_count;
    uint32_t share_count;
    uint32_t slot_count;
    uint32_t vsock_slot;
    uint16_t vsock_next[3];
    uint16_t vsock_used[3];
    hw::VirtioVsockHdr agent_req;
    PciSlotState slots[kMaxTemplateSlots];
};

bool write_all_fd(int fd, const void* p, size_t n) {
    const auto* b = static_cast<const uint8_t*>(p);
    while (n) {
        const ssize_t w = write(fd, b, n);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) return false;
        b += w;
        n -= static_cast<size_t>(w);
    }
    return true;
}

bool read_all_fd(int fd, void* p, size_t n) {
    auto* b = static_cast<uint8_t*>(p);
    while (n) {
        const ssize_t r = read(fd, b, n);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0) return false;
        b += r;
        n -= static_cast<size_t>(r);
    }
    return true;
}

uint32_t pci_cfg_read(PciBus& pci, uint32_t slot, uint32_t reg) {
    uint32_t v = 0;
    pci.ecam((slot << 15) | (reg & 0xFCu), true, 4u, v);
    return v;
}

void pci_cfg_write(PciBus& pci, uint32_t slot, uint32_t reg, uint32_t v) {
    pci.ecam((slot << 15) | (reg & 0xFCu), false, 4u, v);
}

uint32_t pci_mem_read(PciBus& pci, uint64_t gpa, uint32_t size) {
    uint32_t v = 0;
    (void)pci.memory(gpa, true, size, v);
    return v;
}

void pci_mem_write(PciBus& pci, uint64_t gpa, uint32_t size, uint32_t v) {
    (void)pci.memory(gpa, false, size, v);
}

uint32_t find_msix_cap(PciBus& pci, uint32_t slot) {
    uint32_t cap = pci_cfg_read(pci, slot, abi::kPciRegCapPtr) & 0xFCu;
    for (uint32_t steps = 0; cap >= 0x40u && cap < 0xFCu && steps < 48u; ++steps) {
        const uint32_t word = pci_cfg_read(pci, slot, cap);
        if ((word & 0xFFu) == hw::kPciCapMsix) return cap;
        cap = (word >> 8) & 0xFCu;
    }
    return 0u;
}

bool capture_pci_devices(PciBus& pci, TemplateMeta& meta) {
    const size_t n = pci.size();
    if (n > kMaxTemplateSlots) return false;
    meta.slot_count = static_cast<uint32_t>(n);
    for (size_t i = 0; i < n; ++i) {
        const uint32_t slot = static_cast<uint32_t>(i + 1u);
        PciSlotState& st = meta.slots[i];
        st = {};
        st.vendor = pci[i].vendor_id();
        st.device = pci[i].device_id();
        st.cmd = pci_cfg_read(pci, slot, abi::kPciRegCommand);
        st.bar0 = pci_cfg_read(pci, slot, abi::kPciRegBar0);
        st.bar1_lo = pci_cfg_read(pci, slot, abi::kPciRegBar1);
        st.bar1_hi = pci_cfg_read(pci, slot, abi::kPciRegBar1 + 4u);
        st.bar4 = pci_cfg_read(pci, slot, kPciRegBar4Off);
        st.bar5 = pci_cfg_read(pci, slot, kPciRegBar5Off);
        st.msix_off = find_msix_cap(pci, slot);
        if (st.msix_off) {
            st.msix_reg = pci_cfg_read(pci, slot, st.msix_off);
            const uint32_t vecs = ((st.msix_reg >> 16) & 0x7FFu) + 1u;
            st.msix_count = vecs < kMaxTemplateMsix ? vecs : kMaxTemplateMsix;
        }
        const uint64_t mem_base = (static_cast<uint64_t>(st.bar1_hi) << 32) | (st.bar1_lo & ~0xFu);
        if (!mem_base) continue;
        for (uint32_t m = 0; m < st.msix_count; ++m) {
            const uint64_t ebase = mem_base + kVirtioMsixTableOff + uint64_t{m} * sizeof(hw::MsixEntry);
            st.msix[m].address_low = pci_mem_read(pci, ebase + 0u, 4u);
            st.msix[m].address_high = pci_mem_read(pci, ebase + 4u, 4u);
            st.msix[m].data = pci_mem_read(pci, ebase + 8u, 4u);
            st.msix[m].control = pci_mem_read(pci, ebase + 12u, 4u);
        }
        if (st.vendor != hw::kVirtioPciVendor) continue;
        const uint32_t saved_sel = pci_mem_read(pci, mem_base + hw::kVirtioCommonQueueSel, 2u);
        const uint32_t saved_fhalf = pci_mem_read(pci, mem_base + hw::kVirtioCommonDrvFeatureSel, 4u);
        pci_mem_write(pci, mem_base + hw::kVirtioCommonDrvFeatureSel, 4u, 0u);
        const uint32_t fl = pci_mem_read(pci, mem_base + hw::kVirtioCommonDrvFeature, 4u);
        pci_mem_write(pci, mem_base + hw::kVirtioCommonDrvFeatureSel, 4u, 1u);
        const uint32_t fh = pci_mem_read(pci, mem_base + hw::kVirtioCommonDrvFeature, 4u);
        pci_mem_write(pci, mem_base + hw::kVirtioCommonDrvFeatureSel, 4u, saved_fhalf);
        st.accepted = uint64_t{fl} | (uint64_t{fh} << 32);
        st.config_vector = static_cast<uint16_t>(pci_mem_read(pci, mem_base + hw::kVirtioCommonMsix, 2u));
        st.status = static_cast<uint8_t>(pci_mem_read(pci, mem_base + hw::kVirtioCommonStatus, 1u));
        const uint32_t qn = pci_mem_read(pci, mem_base + hw::kVirtioCommonQueues, 2u);
        st.queue_count = qn < kMaxTemplateQueues ? qn : kMaxTemplateQueues;
        for (uint32_t q = 0; q < st.queue_count; ++q) {
            pci_mem_write(pci, mem_base + hw::kVirtioCommonQueueSel, 2u, q);
            VirtioQueueState& qs = st.queues[q];
            qs.size = static_cast<uint16_t>(pci_mem_read(pci, mem_base + hw::kVirtioCommonQueueSize, 2u));
            qs.vector = static_cast<uint16_t>(pci_mem_read(pci, mem_base + hw::kVirtioCommonQueueMsix, 2u));
            qs.enabled = static_cast<uint16_t>(pci_mem_read(pci, mem_base + hw::kVirtioCommonQueueEnable, 2u));
            const uint32_t dlo = pci_mem_read(pci, mem_base + hw::kVirtioCommonQueueDesc, 4u);
            const uint32_t dhi = pci_mem_read(pci, mem_base + hw::kVirtioCommonQueueDesc + 4u, 4u);
            const uint32_t alo = pci_mem_read(pci, mem_base + hw::kVirtioCommonQueueAvail, 4u);
            const uint32_t ahi = pci_mem_read(pci, mem_base + hw::kVirtioCommonQueueAvail + 4u, 4u);
            const uint32_t ulo = pci_mem_read(pci, mem_base + hw::kVirtioCommonQueueUsed, 4u);
            const uint32_t uhi = pci_mem_read(pci, mem_base + hw::kVirtioCommonQueueUsed + 4u, 4u);
            qs.desc = uint64_t{dlo} | (uint64_t{dhi} << 32);
            qs.avail = uint64_t{alo} | (uint64_t{ahi} << 32);
            qs.used = uint64_t{ulo} | (uint64_t{uhi} << 32);
        }
        pci_mem_write(pci, mem_base + hw::kVirtioCommonQueueSel, 2u, saved_sel);
    }
    return true;
}

bool restore_pci_devices(PciBus& pci, const TemplateMeta& meta) {
    if (meta.slot_count != pci.size() || meta.slot_count > kMaxTemplateSlots) return false;
    for (uint32_t i = 0; i < meta.slot_count; ++i) {
        const PciSlotState& st = meta.slots[i];
        if (pci[i].vendor_id() != st.vendor || pci[i].device_id() != st.device) return false;
    }
    for (uint32_t i = 0; i < meta.slot_count; ++i) {
        const uint32_t slot = i + 1u;
        const PciSlotState& st = meta.slots[i];
        pci_cfg_write(pci, slot, abi::kPciRegBar0, st.bar0);
        pci_cfg_write(pci, slot, abi::kPciRegBar1, st.bar1_lo);
        pci_cfg_write(pci, slot, abi::kPciRegBar1 + 4u, st.bar1_hi);
        if (st.bar4 || st.bar5) {
            pci_cfg_write(pci, slot, kPciRegBar4Off, st.bar4);
            pci_cfg_write(pci, slot, kPciRegBar5Off, st.bar5);
        }
        pci_cfg_write(pci, slot, abi::kPciRegCommand, st.cmd);
        const uint64_t mem_base = (static_cast<uint64_t>(st.bar1_hi) << 32) | (st.bar1_lo & ~0xFu);
        if (!mem_base) continue;
        for (uint32_t m = 0; m < st.msix_count && m < kMaxTemplateMsix; ++m) {
            const uint64_t ebase = mem_base + kVirtioMsixTableOff + uint64_t{m} * sizeof(hw::MsixEntry);
            pci_mem_write(pci, ebase + 0u, 4u, st.msix[m].address_low);
            pci_mem_write(pci, ebase + 4u, 4u, st.msix[m].address_high);
            pci_mem_write(pci, ebase + 8u, 4u, st.msix[m].data);
            pci_mem_write(pci, ebase + 12u, 4u, st.msix[m].control);
        }
        if (st.msix_off) pci_cfg_write(pci, slot, st.msix_off, st.msix_reg);
        if (st.vendor != hw::kVirtioPciVendor) continue;
        pci_mem_write(pci, mem_base + hw::kVirtioCommonStatus, 1u, 0u);
        pci_mem_write(pci, mem_base + hw::kVirtioCommonDrvFeatureSel, 4u, 0u);
        pci_mem_write(pci, mem_base + hw::kVirtioCommonDrvFeature, 4u, static_cast<uint32_t>(st.accepted));
        pci_mem_write(pci, mem_base + hw::kVirtioCommonDrvFeatureSel, 4u, 1u);
        pci_mem_write(pci, mem_base + hw::kVirtioCommonDrvFeature, 4u, static_cast<uint32_t>(st.accepted >> 32));
        pci_mem_write(pci, mem_base + hw::kVirtioCommonMsix, 2u, st.config_vector);
        for (uint32_t q = 0; q < st.queue_count && q < kMaxTemplateQueues; ++q) {
            const VirtioQueueState& qs = st.queues[q];
            pci_mem_write(pci, mem_base + hw::kVirtioCommonQueueSel, 2u, q);
            if (qs.size) pci_mem_write(pci, mem_base + hw::kVirtioCommonQueueSize, 2u, qs.size);
            pci_mem_write(pci, mem_base + hw::kVirtioCommonQueueMsix, 2u, qs.vector);
            pci_mem_write(pci, mem_base + hw::kVirtioCommonQueueDesc, 4u, static_cast<uint32_t>(qs.desc));
            pci_mem_write(pci, mem_base + hw::kVirtioCommonQueueDesc + 4u, 4u, static_cast<uint32_t>(qs.desc >> 32));
            pci_mem_write(pci, mem_base + hw::kVirtioCommonQueueAvail, 4u, static_cast<uint32_t>(qs.avail));
            pci_mem_write(pci, mem_base + hw::kVirtioCommonQueueAvail + 4u, 4u, static_cast<uint32_t>(qs.avail >> 32));
            pci_mem_write(pci, mem_base + hw::kVirtioCommonQueueUsed, 4u, static_cast<uint32_t>(qs.used));
            pci_mem_write(pci, mem_base + hw::kVirtioCommonQueueUsed + 4u, 4u, static_cast<uint32_t>(qs.used >> 32));
            if (qs.enabled) pci_mem_write(pci, mem_base + hw::kVirtioCommonQueueEnable, 2u, 1u);
        }
        if (st.status) pci_mem_write(pci, mem_base + hw::kVirtioCommonStatus, 1u, st.status);
    }
    return true;
}

// VirtioVsock variant used only when VRTL_CONTAINER_TEMPLATE is active.
// Intercepts the guest init AGENT_PORT connect handshake to capture/restore a clean template snapshot.
class TemplateVsock final : public VirtioDevice {
public:
    using ReadyFn = void (*)(void* ctx, const uint16_t q_next[3], const uint16_t q_used[3], const hw::VirtioVsockHdr& req);

    explicit TemplateVsock(Vm& vm)
        : VirtioDevice(vm, {hw::kVirtioPciVendor, hw::kVirtioPciModern + hw::kVirtioIdVsock, hw::kVirtioIdVsock, 0x07, 0x80, 1}, 0, kQueues) {}
    ~TemplateVsock() override {
        __atomic_store_n(&_stopping, true, __ATOMIC_SEQ_CST);
        _waker.wake();
        _thread.join();
    }

    Vsock& sockets() { return _sockets; }

    void arm_capture(ReadyFn fn, void* ctx) {
        _capture_fn = fn;
        _capture_ctx = ctx;
        _capture_pending = (fn != nullptr);
    }

    bool restore_state(const uint16_t saved_next[3], const uint16_t saved_used[3], const hw::VirtioVsockHdr& agent_req) {
        Guard sg(_sockets_mutex);
        for (uint32_t i = 0; i < kQueues; ++i) {
            Virtqueue& q = queue(i);
            Guard qg(q.mutex);
            if (!q.enabled || !q.size || !q.used) continue;
            const size_t used_bytes = hw::kVringEntries + size_t{q.size} * sizeof(hw::VirtqUsedElem) + (q.event_idx ? 2u : 0u);
            uint8_t* const up = _vm.at(q.used, used_bytes);
            if (!up) return false;
            std::vector<uint8_t> saved_ring(up, up + used_bytes);
            if (saved_next[i]) q.unpop(static_cast<uint16_t>(0u - saved_next[i]));
            for (uint16_t u = 0; u < saved_used[i]; ++u) q.put(_vm, 0u, 0u);
            (void)q.wants_irq(_vm);
            memcpy(up, saved_ring.data(), used_bytes);
        }
        Chain empty;
        _sockets.input(agent_req, empty);
        _drop_first_response = true;
        return true;
    }

private:
    enum : uint32_t { kReceive, kTransmit, kEvents, kQueues };

    const uint8_t* config(size_t& size) const override {
        size = sizeof(_cid);
        return reinterpret_cast<const uint8_t*>(&_cid);
    }
    void start() override {
        if (_waker.open()) (void)_thread.start<TemplateVsock, &TemplateVsock::work>(*this);
    }
    void activate() override { _waker.wake(); }
    void notify(uint32_t /*queue*/) override { _waker.wake(); }
    void reset() override {
        Guard guard(_sockets_mutex);
        ++_resets;
        _sockets.reset();
        _waker.wake();
    }

    bool transmit(Chain& chain) {
        Virtqueue& q = queue(kTransmit);
        Guard guard(q.mutex);
        const uint32_t limit = q.size;
        bool any = false;
        for (uint32_t count = 0; count < limit && running() && q.pop(_vm, chain); ++count, any = true) {
            hw::VirtioVsockHdr h{};
            if (chain.get(0, h)) {
                if (_capture_pending && !_agent_seen && h.op == hw::kVirtioVsockRequest && h.dst_port == AGENT_PORT) {
                    _agent_req = h;
                    _agent_seen = true;
                }
                _sockets.input(h, chain);
            }
            q.put(_vm, chain.head(), 0);
        }
        if (any) {
            q.publish(_vm);
            if (running()) interrupt(kTransmit);
        }
        return running() && q.ask(_vm, true);
    }

    bool receive(Chain& chain) {
        Virtqueue& q = queue(kReceive);
        Guard guard(q.mutex);
        const uint32_t limit = q.size;
        bool any = false;
        bool stalled = false;
        for (uint32_t count = 0; count < limit && running() && _sockets.has_output() && q.pop(_vm, chain); ++count) {
            if (chain.writable() < sizeof(hw::VirtioVsockHdr)) {
                q.put(_vm, chain.head(), 0);
                any = true;
                continue;
            }
            size_t n = _sockets.output(chain);
            if (_drop_first_response && n >= sizeof(hw::VirtioVsockHdr)) {
                // Consume the synthetic kVirtioVsockResponse generated when restoring the open AGENT_PORT connection.
                _drop_first_response = false;
                n = _sockets.output(chain);
            }
            if (n) q.put(_vm, chain.head(), n), any = true;
            else {
                q.unpop(1);
                stalled = true;
                break;
            }
        }
        if (any) {
            q.publish(_vm);
            if (running()) interrupt(kReceive);
        }
        return !stalled && running() && q.ask(_vm, true) && _sockets.has_output();
    }

    void read_queue_indices(uint16_t out_next[3], uint16_t out_used[3]) {
        for (uint32_t i = 0; i < kQueues; ++i) {
            Virtqueue& q = queue(i);
            Guard qg(q.mutex);
            out_next[i] = q.popped();
            out_used[i] = 0;
            if (q.enabled && q.used) {
                if (const uint8_t* const up = _vm.at(q.used + hw::kVringIdx, sizeof(uint16_t))) {
                    memcpy(&out_used[i], up, sizeof(uint16_t));
                }
            }
        }
    }

    void work() {
        Chain chain;
        usr::Vec<pollfd> fds;
        bool wake_in = false;
        while (!__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) {
            _waker.clear(wake_in);
            wake_in = false;
            fds.clear();
            fds.push({_waker.fd(), POLLIN, 0});
            bool more = false;
            uint32_t seen = 0;
            bool trigger_capture = false;
            {
                Guard guard(_sockets_mutex);
                seen = _resets;
                if (running()) {
                    more = transmit(chain);
                    more |= receive(chain);
                    _sockets.add_fds(fds);
                    if (_capture_pending && _agent_seen && !_sockets.has_output()) {
                        trigger_capture = true;
                        _capture_pending = false;
                    }
                }
            }
            if (trigger_capture && _capture_fn) {
                // Let guest init return from connect() and block in read(AGENT_START) before capturing the template.
                poll(nullptr, 0, 30);
                uint16_t q_next[3]{}, q_used[3]{};
                read_queue_indices(q_next, q_used);
                _capture_fn(_capture_ctx, q_next, q_used, _agent_req);
                continue;
            }
            if (__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) break;
            const bool polled = fds.size() > 1;
            const int r = poll(fds.data(), static_cast<nfds_t>(fds.size()), more ? 0 : -1);
            if (__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) break;
            if (r > 0) wake_in = (fds[0].revents & POLLIN) != 0;
            Guard guard(_sockets_mutex);
            if (r > 0 && polled && running() && seen == _resets) _sockets.service(fds.data() + 1);
        }
    }

    uint64_t _cid = Vsock::kGuest;
    Thread _thread;
    Waker _waker;
    Mutex _sockets_mutex;
    uint32_t _resets = 0;
    bool _stopping = false;
    bool _capture_pending = false;
    bool _agent_seen = false;
    bool _drop_first_response = false;
    hw::VirtioVsockHdr _agent_req{};
    ReadyFn _capture_fn = nullptr;
    void* _capture_ctx = nullptr;
    Vsock _sockets;
};

enum class TemplateMode : uint8_t { kNone, kCreate, kRestore };

bool read_template_meta(const char* snap_path, const std::string& meta_path, uint64_t want_ram, uint32_t want_cpus,
                        uint32_t want_flags, uint32_t want_shares, TemplateMeta& out_meta, TemplateMode& out_mode) {
    const int sfd = open(snap_path, O_RDONLY | O_CLOEXEC);
    if (sfd < 0) {
        if (errno == ENOENT) {
            out_mode = TemplateMode::kCreate;
            return true;
        }
        fprintf(stderr, "vrtl: cannot open container template %s: %s\n", snap_path, strerror(errno));
        out_mode = TemplateMode::kNone;
        return false;
    }
    SnapPrefixCheck pfx{};
    SnapV2MetaCheck hdr{};
    const bool snap_ok = read_all_fd(sfd, &pfx, sizeof(pfx)) && pfx.magic == kTemplateSnapMagic &&
                         pfx.version == kSnapshotVersionV2 && read_all_fd(sfd, &hdr, sizeof(hdr));
    close(sfd);
    if (!snap_ok) {
        fprintf(stderr, "vrtl: container template %s is not a valid v2 snapshot; cold booting\n", snap_path);
        out_mode = TemplateMode::kNone;
        return false;
    }
    if (hdr.ram_size != want_ram || hdr.cpu_count != want_cpus) {
        fprintf(stderr, "vrtl: container template %s mismatch (%u CPUs / %llu MiB vs %u CPUs / %llu MiB); cold booting\n",
                snap_path, hdr.cpu_count, static_cast<unsigned long long>(hdr.ram_size >> 20),
                want_cpus, static_cast<unsigned long long>(want_ram >> 20));
        out_mode = TemplateMode::kNone;
        return false;
    }
    const int mfd = open(meta_path.c_str(), O_RDONLY | O_CLOEXEC);
    if (mfd < 0) {
        fprintf(stderr, "vrtl: container template metadata %s missing; cold booting\n", meta_path.c_str());
        out_mode = TemplateMode::kNone;
        return false;
    }
    const bool meta_ok = read_all_fd(mfd, &out_meta, sizeof(out_meta)) && out_meta.magic == kTemplateMetaMagic &&
                         out_meta.version == kTemplateMetaVersion && out_meta.ram_size == want_ram &&
                         out_meta.cpu_count == want_cpus && out_meta.flags == want_flags &&
                         out_meta.share_count == want_shares;
    close(mfd);
    if (!meta_ok) {
        fprintf(stderr, "vrtl: container template %s device topology differs; cold booting\n", snap_path);
        out_mode = TemplateMode::kNone;
        return false;
    }
    out_mode = TemplateMode::kRestore;
    return true;
}

bool write_template_meta(const std::string& path, const TemplateMeta& meta) {
    const int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return false;
    const bool ok = write_all_fd(fd, &meta, sizeof(meta));
    close(fd);
    return ok;
}

struct TemplateCaptureCtx {
    Machine* machine = nullptr;
    PciBus* pci = nullptr;
    Session* session = nullptr;
    std::string snap_path;
    std::string meta_path;
    uint64_t ram_size = 0;
    uint32_t cpus = 0;
    uint32_t flags = 0;
    uint32_t share_count = 0;
    uint32_t vsock_slot = 0;
};

void on_template_ready(void* opaque, const uint16_t q_next[3], const uint16_t q_used[3], const hw::VirtioVsockHdr& req) {
    auto* const ctx = static_cast<TemplateCaptureCtx*>(opaque);
    const std::string tmp_snap = ctx->snap_path + ".tmp";
    const std::string tmp_meta = ctx->meta_path + ".tmp";
    TemplateMeta meta{};
    meta.magic = kTemplateMetaMagic;
    meta.version = kTemplateMetaVersion;
    meta.flags = ctx->flags;
    meta.ram_size = ctx->ram_size;
    meta.cpu_count = ctx->cpus;
    meta.share_count = ctx->share_count;
    meta.vsock_slot = ctx->vsock_slot;
    for (uint32_t i = 0; i < 3u; ++i) meta.vsock_next[i] = q_next[i], meta.vsock_used[i] = q_used[i];
    meta.agent_req = req;
    if (capture_pci_devices(*ctx->pci, meta) && save_snapshot(*ctx->machine, tmp_snap.c_str()) && write_template_meta(tmp_meta, meta)) {
        if (rename(tmp_snap.c_str(), ctx->snap_path.c_str()) == 0 && rename(tmp_meta.c_str(), ctx->meta_path.c_str()) == 0) {
            fprintf(stderr, "vrtl: saved container template %s (%u CPUs, %llu MiB)\n",
                    ctx->snap_path.c_str(), ctx->cpus, static_cast<unsigned long long>(ctx->ram_size >> 20));
        } else {
            unlink(tmp_snap.c_str());
            unlink(tmp_meta.c_str());
        }
    } else {
        unlink(tmp_snap.c_str());
        unlink(tmp_meta.c_str());
    }
    if (!ctx->session->start(*ctx->machine)) ctx->machine->stop(Machine::kError);
}

} // namespace

int run_container(int argc, char** argv) {
    Container c;
    if (!c.parse(argc, argv)) return kFailed;
    if (c.help) return usage(stdout);
    if (!c.read_image()) return kFailed;
    c.set_defaults();
    const uint32_t cpus = static_cast<uint32_t>(c.cpus);
    const uint64_t ram_bytes = static_cast<uint64_t>(c.mib) << 20;
    const char* const tpl_env = getenv("VRTL_CONTAINER_TEMPLATE");
    const bool use_template = tpl_env && tpl_env[0] != '\0';

    if (!use_template) {
        Vm vm;
        Console console;
        Image kernel, initrd;
        if (!kernel.read(c.kernel) || !initrd.read(c.initrd) || !vm.create(ram_bytes)) return kFailed;
        if (!can_run_kernel(vm, cpus) || !load_kernel(vm, kernel, initrd, command_line(c).c_str())) return kFailed;
        Devices devices;
        const uint32_t fs_queues = cpus < VirtioFs::kMaxQueues ? cpus : VirtioFs::kMaxQueues;
        if (c.disk ? !devices.add_disk(vm, (c.root + (c.keep ? "" : ",ro")).c_str(), cpus)
                   : !devices.add(VirtioFs::open(vm, {"root", c.root, !c.keep, !c.keep}, fs_queues))) return kFailed;
        for (const ShareSpec& s : c.shares)
            if (!devices.add(VirtioFs::open(vm, s, fs_queues))) return kFailed;
        VirtioVsock* const vsock = new VirtioVsock(vm);
        if (!devices.add(vsock) || !devices.add_common(vm) || !devices.add_net(vm, c.net, cpus)) return kFailed;
        Session session;
        Machine machine(vm, console, devices.pci);
        if (!machine.set_cpus(cpus) || !session.open(vsock->sockets(), c.program)) return kFailed;

        console.record(c.verbose);
        if (c.tty) console.open();
        if (!session.start(machine)) return kFailed;
        const Machine::Stop stop = machine.run();
        if (stop != Machine::kPowerOff) machine.stop(stop);
        console.close();
        const int code = session.exit_code();
        if (code < 0) {
            console.print_log();
            fprintf(stderr, "\nvrtl: guest %s\n", Machine::stop_name(stop));
        }
        exit(code < 0 ? kFailed : code); // the threads of the devices still run
    }

    const std::string tpl_path(tpl_env);
    const std::string meta_path = tpl_path + ".meta";
    const uint32_t tpl_flags = (c.disk ? kTemplateFlagDisk : 0u) | (c.net.kind ? kTemplateFlagNet : 0u);
    const uint32_t share_count = static_cast<uint32_t>(c.shares.size());
    TemplateMeta meta{};
    TemplateMode tpl_mode = TemplateMode::kNone;
    (void)read_template_meta(tpl_path.c_str(), meta_path, ram_bytes, cpus, tpl_flags, share_count, meta, tpl_mode);

    Vm vm;
    Console console;
    Image kernel, initrd;
    if (tpl_mode != TemplateMode::kRestore) {
        if (!kernel.read(c.kernel) || !initrd.read(c.initrd)) return kFailed;
    }
    if (!vm.create(ram_bytes) || !can_run_kernel(vm, cpus)) return kFailed;
    if (tpl_mode != TemplateMode::kRestore) {
        if (!load_kernel(vm, kernel, initrd, command_line(c).c_str())) return kFailed;
    }

    Devices devices;
    const uint32_t fs_queues = cpus < VirtioFs::kMaxQueues ? cpus : VirtioFs::kMaxQueues;
    if (c.disk ? !devices.add_disk(vm, (c.root + (c.keep ? "" : ",ro")).c_str(), cpus)
               : !devices.add(VirtioFs::open(vm, {"root", c.root, !c.keep, !c.keep}, fs_queues))) return kFailed;
    for (const ShareSpec& s : c.shares)
        if (!devices.add(VirtioFs::open(vm, s, fs_queues))) return kFailed;
    const uint32_t vsock_slot = static_cast<uint32_t>(devices.pci.size() + 1u);
    TemplateVsock* const vsock = new TemplateVsock(vm);
    if (!devices.add(vsock) || !devices.add_common(vm) || !devices.add_net(vm, c.net, cpus)) return kFailed;

    Session session;
    Machine machine(vm, console, devices.pci);
    if (!machine.set_cpus(cpus) || !session.open(vsock->sockets(), c.program)) return kFailed;

    TemplateCaptureCtx cap_ctx{};
    if (tpl_mode == TemplateMode::kRestore) {
        if (!load_snapshot(machine, tpl_path.c_str())) return kFailed;
        if (!restore_pci_devices(devices.pci, meta) || !vsock->restore_state(meta.vsock_next, meta.vsock_used, meta.agent_req)) {
            fprintf(stderr, "vrtl: failed restoring container template devices from %s\n", tpl_path.c_str());
            return kFailed;
        }
    } else if (tpl_mode == TemplateMode::kCreate) {
        cap_ctx.machine = &machine;
        cap_ctx.pci = &devices.pci;
        cap_ctx.session = &session;
        cap_ctx.snap_path = tpl_path;
        cap_ctx.meta_path = meta_path;
        cap_ctx.ram_size = ram_bytes;
        cap_ctx.cpus = cpus;
        cap_ctx.flags = tpl_flags;
        cap_ctx.share_count = share_count;
        cap_ctx.vsock_slot = vsock_slot;
        vsock->arm_capture(&on_template_ready, &cap_ctx);
    }

    console.record(c.verbose);
    if (c.tty) console.open();
    if (tpl_mode != TemplateMode::kCreate && !session.start(machine)) return kFailed;
    const Machine::Stop stop = machine.run();
    if (stop != Machine::kPowerOff) machine.stop(stop);
    console.close();
    const int code = session.exit_code();
    if (code < 0) {
        console.print_log();
        fprintf(stderr, "\nvrtl: guest %s\n", Machine::stop_name(stop));
    }
    exit(code < 0 ? kFailed : code); // the threads of the devices still run
}

} // namespace vrtl
