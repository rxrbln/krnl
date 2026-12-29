// vrtl: "vrtl run", a program of a container image in a Linux guest of its own
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "container.h"

#include "common/json.h"
#include "devices.h"
#include "machine.h"
#include "options.h"
#include "session.h"
#include "share.h"
#include "virtio_fs.h"
#include "virtio_vsock.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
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

} // namespace

int run_container(int argc, char** argv) {
    Container c;
    if (!c.parse(argc, argv)) return kFailed;
    if (c.help) return usage(stdout);
    if (!c.read_image()) return kFailed;
    c.set_defaults();
    const uint32_t cpus = static_cast<uint32_t>(c.cpus);

    Vm vm;
    Console console;
    Image kernel, initrd;
    if (!kernel.read(c.kernel) || !initrd.read(c.initrd) || !vm.create(static_cast<uint64_t>(c.mib) << 20)) return kFailed;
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

} // namespace vrtl
