// vrtl: "vrtl android", modern Android app virtualization in a Linux MicroVM
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "android.h"
#include "android_pkg.h"
#include "devices.h"
#include "guest/android_agent.h"
#include "image.h"
#include "machine.h"
#include "options.h"
#include "share.h"
#include "snapshot.h"
#include "sound_out.h"
#include "virtio_console.h"
#include "virtio_fs.h"
#include "virtio_gpu.h"
#include "virtio_input.h"
#include "virtio_snd.h"
#include "virtio_vsock.h"

#include "common/byte_queue.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/poll.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

#include <string>
#include <string_view>
#include <vector>

namespace vrtl {

namespace {

constexpr int kFailed = 125;

int usage(FILE* to) {
    fputs("usage: vrtl android [OPTIONS] IMAGE [APK_OR_PACKAGE]\n"
          "       vrtl android inspect FILE.apk\n"
          "Runs modern Android apps in a hardware-virtualized Linux guest with VirtIO-GPU (2D/3D),\n"
          "multi-touch VirtIO-input, VirtIO-sound, VirtIO-fs, ADB forwarding, and vsock app bridge.\n"
          "IMAGE is a directory containing system.img (and optional vendor.img, userdata.img, boot.img),\n"
          "an unpacked Android rootfs directory, or a raw Android disk image.\n"
          "  -m, --memory MIB                  guest RAM (default 2048 MiB)\n"
          "      --smp CPUS                    guest vCPUs (default up to 4)\n"
          "      --display WxH                 display resolution (default 540x960)\n"
          "      --dpi N                       LCD density (default 240)\n"
          "      --gpu auto|virgl|venus|2d|none  VirtIO-GPU 3D mode (default auto)\n"
          "      --screen auto|none            show Android display window (default auto)\n"
          "      --sound auto|none             VirtIO audio output/capture (default auto)\n"
          "      --adb PORT|off                publish host 127.0.0.1:PORT -> guest ADB 5555 (default 5555)\n"
          "      --apk FILE.apk                inspect and stage an APK for install/launch (repeatable)\n"
          "      --app PACKAGE[/ACTIVITY]      launch Android package/activity once booted\n"
          "      --system FILE                 override system.img path\n"
          "      --vendor FILE                 attach vendor.img\n"
          "      --userdata FILE               attach persistent userdata.img\n"
          "      --data DIR                    create/reuse persistent userdata.img inside DIR\n"
          "      --share NAME=DIR[,ro]         share a host directory via virtio-fs\n"
          "  -v, --volume DIR:PATH[,ro]        alias for --share (mounted under /mnt/host)\n"
          "      --net user|none|bridge=IF     network mode (default user)\n"
          "      --mac ADDRESS                 NIC MAC address\n"
          "      --dns IP                      upstream IPv4 DNS server\n"
          "  -p, --publish [ADDR:]PORT:GPORT[/udp]\n"
          "      --kernel FILE                 Linux kernel bzImage (default /lib/vrtl/android-linux)\n"
          "      --initrd FILE                 Android initrd (default /lib/vrtl/android-initrd)\n"
          "      --boot-img FILE               Android boot.img (v0-v4) supplying kernel + ramdisk + cmdline\n"
          "      --append ARGS                 extra kernel command line parameters\n"
          "      --load-state FILE             restore Android VM snapshot before running\n"
          "      --save-state FILE             save Android VM snapshot on exit\n"
          "      --keep                        keep writes directly on system image (no tmpfs overlay)\n"
          "      --verbose                     show guest kernel console logs\n"
          "  -h, --help\n",
          to);
    return to == stdout ? 0 : kFailed;
}

constexpr option kOptions[] = {
    {"memory", required_argument, nullptr, 'm'},
    {"smp", required_argument, nullptr, 0},
    {"display", required_argument, nullptr, 0},
    {"dpi", required_argument, nullptr, 0},
    {"gpu", required_argument, nullptr, 0},
    {"screen", required_argument, nullptr, 0},
    {"sound", required_argument, nullptr, 0},
    {"adb", required_argument, nullptr, 0},
    {"apk", required_argument, nullptr, 0},
    {"app", required_argument, nullptr, 0},
    {"system", required_argument, nullptr, 0},
    {"vendor", required_argument, nullptr, 0},
    {"userdata", required_argument, nullptr, 0},
    {"data", required_argument, nullptr, 0},
    {"share", required_argument, nullptr, 0},
    {"volume", required_argument, nullptr, 'v'},
    {"net", required_argument, nullptr, 0},
    {"mac", required_argument, nullptr, 0},
    {"dns", required_argument, nullptr, 0},
    {"publish", required_argument, nullptr, 'p'},
    {"kernel", required_argument, nullptr, 'k'},
    {"initrd", required_argument, nullptr, 'i'},
    {"boot-img", required_argument, nullptr, 0},
    {"append", required_argument, nullptr, 'a'},
    {"load-state", required_argument, nullptr, 0},
    {"save-state", required_argument, nullptr, 0},
    {"keep", no_argument, nullptr, 0},
    {"no-keep", no_argument, nullptr, 0},
    {"verbose", no_argument, nullptr, 0},
    {"no-verbose", no_argument, nullptr, 0},
    {"help", no_argument, nullptr, 'h'},
    {nullptr, 0, nullptr, 0},
};

bool file_exists(const std::string& path, bool* is_dir = nullptr) {
    struct stat st{};
    if (stat(path.c_str(), &st) != 0) return false;
    if (is_dir) *is_dir = S_ISDIR(st.st_mode);
    return true;
}

bool ends_with_ci(std::string_view s, std::string_view suf) {
    if (s.size() < suf.size()) return false;
    const size_t off = s.size() - suf.size();
    for (size_t i = 0; i < suf.size(); ++i) {
        char a = s[off + i], b = suf[i];
        if (a >= 'A' && a <= 'Z') a = static_cast<char>(a - 'A' + 'a');
        if (b >= 'A' && b <= 'Z') b = static_cast<char>(b - 'A' + 'a');
        if (a != b) return false;
    }
    return true;
}

std::string basename_of(const std::string& p) {
    const size_t slash = p.rfind('/');
    return slash == std::string::npos ? p : p.substr(slash + 1u);
}

bool parse_display(const char* s, uint32_t& w, uint32_t& h) {
    const char* x = strchr(s, 'x');
    if (!x) x = strchr(s, 'X');
    if (!x || x == s || !x[1]) return false;
    char* end1 = nullptr;
    char* end2 = nullptr;
    const unsigned long vw = strtoul(s, &end1, 10);
    const unsigned long vh = strtoul(x + 1, &end2, 10);
    if (end1 != x || !end2 || *end2 != '\0' || vw < 240 || vw > 4096 || vh < 240 || vh > 4096) return false;
    w = static_cast<uint32_t>(vw);
    h = static_cast<uint32_t>(vh);
    return true;
}

bool ensure_sparse_file(const std::string& path, uint64_t bytes) {
    if (file_exists(path)) return true;
    const int fd = open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) {
        fprintf(stderr, "vrtl android: cannot create %s: %s\n", path.c_str(), strerror(errno));
        return false;
    }
    const bool ok = ftruncate(fd, static_cast<off_t>(bytes)) == 0;
    if (!ok) fprintf(stderr, "vrtl android: cannot size %s: %s\n", path.c_str(), strerror(errno));
    close(fd);
    return ok;
}

int cmd_inspect_apk(const char* path) {
    ApkInfo info;
    std::string err;
    if (!inspect_apk_file(path, info, &err)) {
        fprintf(stderr, "vrtl android: cannot inspect %s: %s\n", path, err.c_str());
        return kFailed;
    }
    printf("apk: %s\n", path);
    printf("package: %s\n", info.package.c_str());
    if (!info.version_name.empty() || info.version_code)
        printf("version: %s (%u)\n", info.version_name.empty() ? "-" : info.version_name.c_str(), info.version_code);
    if (info.min_sdk || info.target_sdk)
        printf("sdk: min=%u target=%u\n", info.min_sdk, info.target_sdk);
    if (!info.launch_activity.empty())
        printf("launch: %s\n", info.launch_activity.c_str());
    printf("dex: %s\n", info.has_dex ? "yes" : "no");
    printf("abis:");
    if (info.abis.empty()) {
        printf(" none (pure DEX/Java - runs natively on x86_64 ART)\n");
    } else {
        for (const std::string& abi : info.abis) printf(" %s", abi.c_str());
        printf("\n");
        if (!info.has_x86_64 && !info.has_x86)
            printf("note: ARM-only native libraries detected (requires Houdini/libndk_translation in Android image)\n");
    }
    return 0;
}

// Host-side Android vsock bridge session (port ANDROID_BRIDGE_PORT = 5560).
class AndroidBridge {
public:
    ~AndroidBridge() { stop(); }

    bool open(Vsock& sockets, const std::vector<std::string>& apks, const std::string& launch_app, bool verbose) {
        int in[2], out[2];
        if (pipe(in) != 0) return perror("vrtl android"), false;
        if (pipe(out) != 0) return perror("vrtl android"), close(in[0]), close(in[1]), false;
        _from = in[0];
        _to = out[1];
        fcntl(_from, F_SETFL, O_NONBLOCK);
        fcntl(_to, F_SETFL, O_NONBLOCK);
        sockets.serve(ANDROID_BRIDGE_PORT, out[0], in[1]);
        _apks = apks;
        _launch_app = launch_app;
        _verbose = verbose;
        return true;
    }

    bool start() { return _thread.start<AndroidBridge, &AndroidBridge::work>(*this); }

    void stop() {
        __atomic_store_n(&_stopping, true, __ATOMIC_RELEASE);
        _thread.join();
        if (_from >= 0) close(_from), _from = -1;
        if (_to >= 0) close(_to), _to = -1;
    }

private:
    static constexpr uint32_t kMaxMsg = 1u << 20;

    void send(uint32_t type, const void* data, size_t n) {
        if (_to < 0) return;
        const AndroidMsgHeader h{type, static_cast<uint32_t>(n)};
        _out.append(reinterpret_cast<const uint8_t*>(&h), sizeof(h));
        if (n) _out.append(static_cast<const uint8_t*>(data), n);
    }

    void send_str(uint32_t type, const std::string& s) {
        send(type, s.data(), s.size());
    }

    void dispatch_post_boot() {
        if (_dispatched) return;
        _dispatched = true;
        for (const std::string& name : _apks) {
            const std::string guest_path = "/mnt/vrtl-apks/" + name;
            send_str(ANDROID_MSG_INSTALL_APK, guest_path);
        }
        if (!_launch_app.empty()) {
            send_str(ANDROID_MSG_LAUNCH_APP, _launch_app);
        }
    }

    void handle_message(uint32_t type, const uint8_t* payload, uint32_t len) {
        switch (type) {
        case ANDROID_MSG_HELLO:
            if (len >= sizeof(AndroidHello)) {
                AndroidHello h{};
                memcpy(&h, payload, sizeof(h));
                if (_verbose)
                    fprintf(stderr, "vrtl android: guest bridge connected (proto=%u api=%u %ux%u)\n",
                            h.protocol_version, h.api_level, h.width, h.height);
            }
            break;
        case ANDROID_MSG_BOOT_COMPLETE:
            if (_verbose) fprintf(stderr, "vrtl android: guest boot completed\n");
            dispatch_post_boot();
            break;
        case ANDROID_MSG_RESULT:
            if (len >= sizeof(AndroidResult)) {
                AndroidResult r{};
                memcpy(&r, payload, sizeof(r));
                if (r.status != 0 || _verbose) {
                    const size_t text_len = len - sizeof(AndroidResult);
                    fprintf(stderr, "vrtl android: req=%u status=%d %.*s\n",
                            r.request_type, r.status, static_cast<int>(text_len),
                            reinterpret_cast<const char*>(payload + sizeof(AndroidResult)));
                }
            }
            break;
        case ANDROID_MSG_LOG:
            if (_verbose && len)
                fprintf(stderr, "vrtl android[guest]: %.*s\n", static_cast<int>(len), reinterpret_cast<const char*>(payload));
            break;
        default:
            break;
        }
    }

    void drain_in() {
        static constexpr size_t kMaxInBuf = 256u * 1024u;
        uint8_t buf[4096];
        for (size_t got = 0; got < kMaxInBuf && _in.size() < kMaxInBuf;) {
            const size_t want = std::min(sizeof(buf), kMaxInBuf - _in.size());
            const ssize_t n = read(_from, buf, want);
            if (n <= 0) break;
            _in.append(buf, static_cast<size_t>(n));
            got += static_cast<size_t>(n);
        }
        while (_in.size() >= sizeof(AndroidMsgHeader)) {
            AndroidMsgHeader h{};
            memcpy(&h, _in.data(), sizeof(h));
            if (h.size > kMaxMsg) {
                _in.clear();
                break;
            }
            if (_in.size() < sizeof(h) + h.size) break;
            const uint8_t* body = _in.data() + sizeof(h);
            handle_message(h.type, body, h.size);
            _in.consume(sizeof(h) + h.size);
        }
    }

    void flush_out() {
        while (_out.size() > 0 && _to >= 0) {
            const ssize_t n = write(_to, _out.data(), _out.size());
            if (n <= 0) break;
            _out.consume(static_cast<size_t>(n));
        }
    }

    void work() {
        while (!__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) {
            pollfd fds[2]{};
            fds[0].fd = _from;
            fds[0].events = POLLIN;
            fds[1].fd = _out.size() == 0 ? -1 : _to;
            fds[1].events = POLLOUT;
            (void)poll(fds, 2, 50);
            if (fds[0].revents & POLLIN) drain_in();
            if (fds[1].revents & POLLOUT) flush_out();
            if (fds[0].revents & POLLHUP) {
                // Guest disconnected (e.g. stage-1 init handed off to Android init); keep alive until VM ends.
                poll(nullptr, 0, 100);
            }
        }
    }

    Thread _thread;
    int _from = -1, _to = -1;
    usr::ByteQueue _in, _out;
    std::vector<std::string> _apks;
    std::string _launch_app;
    bool _verbose = false, _dispatched = false, _stopping = false;
};

struct AndroidConfig {
    unsigned long mib = 2048;
    unsigned long cpus = 0;
    uint32_t width = 540, height = 960;
    unsigned long dpi = 240;
    std::string gpu_mode = "auto";
    bool screen = true, sound = true, keep = false, verbose = false, help = false;
    uint16_t adb_port = 5555;
    std::string image, system_img, vendor_img, userdata_img, data_dir;
    std::string kernel_path, initrd_path, boot_img_path, extra_append;
    std::string load_state, save_state;
    std::string launch_app;
    std::vector<std::string> apks;
    std::vector<ShareSpec> shares;
    NetSpec net;

    AndroidConfig() { net.kind = "user"; }

    bool parse(int argc, char** argv) {
        const char *name = nullptr, *value = nullptr;
        int got;
        while (!help && (got = next_option(argc, argv, kOptions, name, value)) != 0) {
            if (got < 0) return false;
            auto is = [&name](const char* o) { return !strcmp(name, o); };
            if (is("help")) help = true;
            else if (is("memory")) { if (!parse_number(name, value, 256, kMaxMib, mib)) return false; }
            else if (is("smp")) { if (!parse_number(name, value, 1, kMaxCpus, cpus)) return false; }
            else if (is("display")) { if (!parse_display(value, width, height)) return bad_option(name, value), false; }
            else if (is("dpi")) { if (!parse_number(name, value, 120, 640, dpi)) return false; }
            else if (is("gpu")) {
                if (strcmp(value, "auto") && strcmp(value, "virgl") && strcmp(value, "venus") && strcmp(value, "2d") && strcmp(value, "none"))
                    return bad_option(name, value), false;
                gpu_mode = value;
            } else if (is("screen")) {
                if (!strcmp(value, "auto")) screen = true;
                else if (!strcmp(value, "none")) screen = false;
                else return bad_option(name, value), false;
            } else if (is("sound")) {
                if (!strcmp(value, "auto")) sound = true;
                else if (!strcmp(value, "none")) sound = false;
                else return bad_option(name, value), false;
            } else if (is("adb")) {
                if (!strcmp(value, "off") || !strcmp(value, "none") || !strcmp(value, "0")) {
                    adb_port = 0;
                } else {
                    unsigned long p = 0;
                    if (!parse_number(name, value, 1, 65535, p)) return false;
                    adb_port = static_cast<uint16_t>(p);
                }
            } else if (is("apk")) apks.push_back(value);
            else if (is("app")) launch_app = value;
            else if (is("system")) system_img = value;
            else if (is("vendor")) vendor_img = value;
            else if (is("userdata")) userdata_img = value;
            else if (is("data")) data_dir = value;
            else if (is("kernel")) kernel_path = value;
            else if (is("initrd")) initrd_path = value;
            else if (is("boot-img")) boot_img_path = value;
            else if (is("append")) extra_append = value;
            else if (is("load-state")) load_state = value;
            else if (is("save-state")) save_state = value;
            else if (ShareSpec s; is("share") && s.parse(value)) shares.push_back(std::move(s));
            else if (is("volume")) {
                std::string_view v = value;
                const bool ro = v.size() > 3 && v.substr(v.size() - 3) == ",ro";
                if (ro) v = v.substr(0, v.size() - 3);
                const size_t colon = v.rfind(':');
                const std::string host_dir = colon == v.npos ? std::string(v) : std::string(v.substr(0, colon));
                if (host_dir.empty()) return bad_option(name, value), false;
                const std::string tag = "host" + std::to_string(shares.size());
                shares.push_back({tag, host_dir, ro});
            } else if (parse_switch(name, "keep", keep) || parse_switch(name, "verbose", verbose) || net.parse(name, value)) {
                continue;
            } else {
                return bad_option(name, value), false;
            }
        }
        if (help) return true;
        if (optind < argc) image = argv[optind++];
        for (; optind < argc; ++optind) {
            const std::string arg = argv[optind];
            if (ends_with_ci(arg, ".apk")) apks.push_back(arg);
            else if (launch_app.empty()) launch_app = arg;
        }
        if (image.empty() && system_img.empty()) return usage(stderr), false;
        if (!net.valid()) return fputs("vrtl android: invalid network option combination\n", stderr), false;
        return true;
    }

    std::string build_cmdline(bool root_is_disk, const std::string& boot_cmdline) const {
        std::string cmd = boot_cmdline;
        auto add = [&cmd](const std::string& tok) {
            if (tok.empty()) return;
            if (!cmd.empty()) cmd.push_back(' ');
            cmd += tok;
        };
        if (cmd.find("console=") == std::string::npos) add("console=ttyS0");
        if (!verbose && cmd.find("quiet") == std::string::npos) add("quiet");
        add("androidboot.hardware=vrtl");
        add("androidboot.selinux=permissive");
        add("androidboot.serialno=VRTLANDROID01");
        char buf[96];
        snprintf(buf, sizeof(buf), "androidboot.lcd_density=%lu", dpi);
        add(buf);
        snprintf(buf, sizeof(buf), "video=%ux%u", width, height);
        add(buf);
        if (gpu_mode == "2d" || gpu_mode == "none") add("androidboot.redroid_gpu_mode=guest");
        else add("androidboot.redroid_gpu_mode=host");
        if (root_is_disk) add("vrtl.disk");
        if (keep) add("vrtl.keep");
        if (net.is_user()) add("ip=10.0.2.15::10.0.2.2:255.255.255.0:android:eth0:off");
        if (!extra_append.empty()) add(extra_append);
        return cmd;
    }
};

} // namespace

int run_android(int argc, char** argv) {
    if (argc > 1 && !strcmp(argv[1], "inspect")) {
        if (argc < 3 || !strcmp(argv[2], "-h") || !strcmp(argv[2], "--help")) {
            fputs("usage: vrtl android inspect FILE.apk\n", argc < 3 ? stderr : stdout);
            return argc < 3 ? kFailed : 0;
        }
        return cmd_inspect_apk(argv[2]);
    }

    AndroidConfig c;
    if (!c.parse(argc, argv)) return kFailed;
    if (c.help) return usage(stdout);

    if (!c.cpus) {
        const long online = sysconf(_SC_NPROCESSORS_ONLN);
        c.cpus = online > 4 ? 4ul : online > 1 ? static_cast<unsigned long>(online) : 1ul;
    }

    // Inspect any requested APKs up front and infer default launch_app if omitted.
    std::vector<std::string> apk_basenames;
    std::string apk_stage_dir;
    for (const std::string& apk : c.apks) {
        ApkInfo info;
        std::string err;
        if (!inspect_apk_file(apk.c_str(), info, &err)) {
            fprintf(stderr, "vrtl android: invalid APK %s: %s\n", apk.c_str(), err.c_str());
            return kFailed;
        }
        fprintf(stderr, "vrtl android: APK %s -> package=%s", basename_of(apk).c_str(), info.package.c_str());
        if (!info.launch_activity.empty()) fprintf(stderr, " launch=%s", info.launch_activity.c_str());
        if (!info.abis.empty() && !info.has_x86_64 && !info.has_x86)
            fprintf(stderr, " (warning: ARM-only native libs)");
        fputc('\n', stderr);
        if (c.launch_app.empty()) c.launch_app = !info.launch_activity.empty() ? info.launch_activity : info.package;
        apk_basenames.push_back(basename_of(apk));
        if (apk_stage_dir.empty()) {
            const size_t slash = apk.rfind('/');
            apk_stage_dir = slash == std::string::npos ? "." : apk.substr(0, slash);
        }
    }

    // Discover Android partition layout inside IMAGE (directory or raw disk image).
    bool image_is_dir = false;
    bool root_is_disk = false;
    std::string root_dir;
    if (!c.image.empty()) {
        if (!file_exists(c.image, &image_is_dir)) {
            fprintf(stderr, "vrtl android: cannot access %s: %s\n", c.image.c_str(), strerror(errno));
            return kFailed;
        }
        if (image_is_dir) {
            if (c.system_img.empty() && file_exists(c.image + "/system.img")) c.system_img = c.image + "/system.img";
            if (c.vendor_img.empty() && file_exists(c.image + "/vendor.img")) c.vendor_img = c.image + "/vendor.img";
            if (c.userdata_img.empty() && file_exists(c.image + "/userdata.img")) c.userdata_img = c.image + "/userdata.img";
            if (c.boot_img_path.empty() && file_exists(c.image + "/boot.img")) c.boot_img_path = c.image + "/boot.img";
            if (c.kernel_path.empty() && file_exists(c.image + "/linux")) c.kernel_path = c.image + "/linux";
            if (c.initrd_path.empty() && file_exists(c.image + "/initrd")) c.initrd_path = c.image + "/initrd";
            if (!c.system_img.empty()) {
                root_is_disk = true;
            } else {
                root_dir = c.image;
                root_is_disk = false;
            }
        } else {
            if (c.system_img.empty()) c.system_img = c.image;
            root_is_disk = true;
        }
    } else {
        root_is_disk = true;
    }

    // Auto-create persistent sparse userdata.img when --data DIR is specified.
    if (c.userdata_img.empty() && !c.data_dir.empty()) {
        (void)mkdir(c.data_dir.c_str(), 0755);
        c.userdata_img = c.data_dir + "/userdata.img";
        if (!ensure_sparse_file(c.userdata_img, 1024ull << 20)) return kFailed;
    }

    // Auto-publish ADB port 5555 on loopback in user networking mode.
    if (c.adb_port && c.net.is_user()) {
        PublishedPort adb{};
        adb.address = 0x7F000001u; // 127.0.0.1
        adb.host = c.adb_port;
        adb.guest = 5555u;
        adb.udp = false;
        (void)c.net.ports.push(adb);
    }

    // Load kernel + initrd from --boot-img (ANDROID! v0-v4) or explicit/default files.
    Image boot_file, kernel_file, initrd_file;
    Image kernel_view, initrd_view;
    struct ViewGuard {
        Image& k;
        Image& i;
        ~ViewGuard() { k.data = nullptr; k.size = 0; i.data = nullptr; i.size = 0; }
    } view_guard{kernel_view, initrd_view};
    std::string boot_cmdline;
    bool using_boot_img = false;

    if (!c.boot_img_path.empty() && c.kernel_path.empty()) {
        if (!boot_file.read(c.boot_img_path.c_str())) return kFailed;
        AndroidBootImg parsed;
        if (!parse_android_boot_img(boot_file.data, boot_file.size, parsed)) {
            fprintf(stderr, "vrtl android: %s is not a valid Android boot.img (v0-v4)\n", c.boot_img_path.c_str());
            return kFailed;
        }
        using_boot_img = true;
        boot_cmdline = parsed.cmdline;
        kernel_view.data = const_cast<uint8_t*>(parsed.kernel);
        kernel_view.size = parsed.kernel_size;
        if (c.initrd_path.empty() && parsed.ramdisk && parsed.ramdisk_size) {
            initrd_view.data = const_cast<uint8_t*>(parsed.ramdisk);
            initrd_view.size = parsed.ramdisk_size;
        }
    }

    if (!using_boot_img) {
        if (c.kernel_path.empty()) {
            c.kernel_path = file_exists("/lib/vrtl/android-linux") ? "/lib/vrtl/android-linux" : "/lib/vrtl/linux";
        }
        if (!kernel_file.read(c.kernel_path.c_str())) return kFailed;
    }
    if (initrd_view.size == 0) {
        if (c.initrd_path.empty()) {
            if (file_exists("/lib/vrtl/android-initrd")) c.initrd_path = "/lib/vrtl/android-initrd";
            else if (file_exists("/lib/vrtl/initrd")) c.initrd_path = "/lib/vrtl/initrd";
        }
        if (!c.initrd_path.empty() && !initrd_file.read(c.initrd_path.c_str())) return kFailed;
    }

    const uint32_t cpus = static_cast<uint32_t>(c.cpus);
    const uint64_t ram_bytes = static_cast<uint64_t>(c.mib) << 20;
    const std::string cmdline = c.build_cmdline(root_is_disk, boot_cmdline);

    Vm vm;
    Console console;
    if (!vm.create(ram_bytes) || !can_run_kernel(vm, cpus)) {
        kernel_view.data = nullptr;
        initrd_view.data = nullptr;
        return kFailed;
    }

    const Image& use_kernel = using_boot_img ? kernel_view : kernel_file;
    const Image& use_initrd = initrd_view.size ? initrd_view : initrd_file;
    const bool loaded = load_kernel(vm, use_kernel, use_initrd, cmdline.c_str());
    // Release non-owning aliases before returning/exiting
    kernel_view.data = nullptr;
    initrd_view.data = nullptr;
    if (!loaded) return kFailed;

    Devices devices;
    const uint32_t fs_queues = cpus < VirtioFs::kMaxQueues ? cpus : VirtioFs::kMaxQueues;
    if (root_is_disk) {
        if (!devices.add_disk(vm, (c.system_img + (c.keep ? "" : ",ro")).c_str(), cpus)) return kFailed;
        if (!c.vendor_img.empty() && !devices.add_disk(vm, (c.vendor_img + ",ro").c_str(), cpus)) return kFailed;
        if (!c.userdata_img.empty() && !devices.add_disk(vm, c.userdata_img.c_str(), cpus)) return kFailed;
    } else {
        if (!devices.add(VirtioFs::open(vm, {"system", root_dir, !c.keep, !c.keep}, fs_queues))) return kFailed;
    }

    if (!apk_stage_dir.empty()) {
        if (!devices.add(VirtioFs::open(vm, {"apks", apk_stage_dir, true, true}, fs_queues))) return kFailed;
    }
    for (const ShareSpec& s : c.shares) {
        if (!devices.add(VirtioFs::open(vm, s, fs_queues))) return kFailed;
    }

    VirtioVsock* const vsock = new VirtioVsock(vm);
    if (!devices.add(vsock) || !devices.add_common(vm) || !devices.add_net(vm, c.net, cpus)) return kFailed;
    if (c.sound && SoundOut::available() && !devices.add(new VirtioSound(vm))) return kFailed;

    VirtioGpu* gpu = nullptr;
    VirtioInput* kbd = nullptr;
    VirtioInput* touch = nullptr;
    if (c.screen && c.gpu_mode != "none" && VirtioGpu::possible(vm)) {
        const std::string title = c.launch_app.empty() ? "vrtl Android" : ("vrtl Android - " + c.launch_app);
        gpu = new VirtioGpu(vm, title.c_str(), c.width, c.height, c.gpu_mode.c_str());
        kbd = new VirtioInput(vm, VirtioInput::Mode::kAndroidKeyboard);
        touch = new VirtioInput(vm, VirtioInput::Mode::kTouchscreen);
        if (!devices.add(gpu) || !devices.add(kbd) || !devices.add(touch)) return kFailed;
    }

    AndroidBridge bridge;
    if (!bridge.open(vsock->sockets(), apk_basenames, c.launch_app, c.verbose)) return kFailed;

    Machine machine(vm, console, devices.pci);
    if (gpu) {
        gpu->connect(machine, *kbd);
        gpu->connect_touch(*touch);
        gpu->set_android_keys(true);
    }
    if (!machine.set_cpus(cpus)) return kFailed;
    if (!c.load_state.empty() && !load_snapshot(machine, c.load_state.c_str())) return kFailed;

    if (c.adb_port && c.net.is_user())
        fprintf(stderr, "vrtl android: ADB forwarding active on 127.0.0.1:%u -> guest:5555\n", c.adb_port);

    console.record(c.verbose);
    if (c.verbose) console.open();
    if (!bridge.start()) return kFailed;

    const Machine::Stop stop = machine.run();
    if (!c.save_state.empty()) (void)save_snapshot(machine, c.save_state.c_str());
    bridge.stop();
    if (c.verbose) console.close();
    if (stop == Machine::Stop::kError) {
        console.print_log();
        fprintf(stderr, "\nvrtl android: guest %s\n", Machine::stop_name(stop));
        exit(kFailed);
    }
    exit(0);
}

} // namespace vrtl
