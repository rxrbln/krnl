// PID 1 system bootstrapper launching servers, filesystems, and shell
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../common/read_all.h"
#include "../common/volume.h"
#include "../common/ring_client.h"

namespace {

constexpr int kMaxRingRetries = 2000;
constexpr uint32_t kMaxCrashRestarts = 5;
constexpr size_t kCoreSvcs = 4;

int32_t ring_call_retry(abi::IoRing& ring, const abi::Sqe& sq, int max_tries = kMaxRingRetries) {
    int32_t r = abi::kErrAgain;
    for (int i = 0; i < max_tries; ++i) {
        r = usr::ring_call(ring, sq);
        if (r != abi::kErrAgain) return r;
        if (i >= 1) {
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 0));
        }
    }
    return abi::kErrAgain;
}

int32_t open_retry(abi::IoRing& ring, const char* path, uint32_t flags, int max_tries = kMaxRingRetries) {
    return ring_call_retry(ring, usr::make_sqe(abi::OpCode::kOpen, 0,
                                               reinterpret_cast<uintptr_t>(path),
                                               static_cast<uint32_t>(usr::cstr_len(path)),
                                               flags, 1),
                           max_tries);
}

void sleep_ms(abi::IoRing& ring, uint32_t ms) {
    (void)ring_call_retry(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, ms, 32), kMaxRingRetries);
}

// Service registration can race the next spawn on SMP. Keep the wait bounded, and
// stop early once the serving task has exited, so a missing device cannot stall boot.
// With the task known it may take as long as slow disks do.
void wait_for_service(abi::IoRing& ring, const char* path, int32_t pid = -1) {
    for (unsigned attempt = 0; attempt < (pid > 0 ? 750u : 50u); ++attempt) {
        const int32_t fd = open_retry(ring, path, abi::kOpenRead, 8);
        if (fd >= 0) {
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose,
                                                   static_cast<uint32_t>(fd), 0, 0, 0, 11));
            return;
        }
        if (pid > 0 && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid),
                                                          0, 0, abi::kWaitNoHang, 36)) != abi::kErrAgain) {
            return;
        }
        sleep_ms(ring, 20);
    }
}

struct ManagedSvc {
    const char* name;
    uint32_t    caps;
    int32_t     pid;
    uint32_t    crash_count = 0;
    bool        exited_clean = false;
    bool        gave_up = false;
    const char* args = nullptr;
};

bool str_eq(const char* a, const char* b) {
    while (*a && *b) {
        if (*a++ != *b++) return false;
    }
    return *a == '\0' && *b == '\0';
}

bool starts_with(const char* s, const char* pfx) {
    while (*pfx) {
        if (*s++ != *pfx++) return false;
    }
    return true;
}

int32_t spawn_with_caps(abi::IoRing& ring, const char* name, uint32_t caps, uint32_t op_flags, const char* args = nullptr) {
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kSpawn, caps,
                                reinterpret_cast<uintptr_t>(name),
                                static_cast<uint32_t>(usr::cstr_len(name)),
                                op_flags, 10);
    if (args) sq.aux[0] = reinterpret_cast<uintptr_t>(args), sq.aux[1] = usr::cstr_len(args);
    return usr::ring_call(ring, sq);
}

// The known task in /proc/ps ("#<id> <name> <state> ..."), or one of that name, which has not exited; otherwise -1.
// A program from a file has another name there.
int32_t find_live_pid(abi::IoRing& ring, const char* name, int32_t known) {
    usr::Vec<char> ps;
    if (!usr::read_all(ring, "/proc/ps", ps)) return known;
    int32_t found = -1;
    for (const char* p = ps.data(); *p;) {
        if (*p++ != '#') continue;
        int32_t id = 0;
        while (*p >= '0' && *p <= '9') id = id * 10 + (*p++ - '0');
        while (*p == ' ') ++p;
        const char* const word = p;
        while (*p && *p != ' ') ++p;
        if (p[0] != ' ' || p[1] == '\0' || p[1] == 'Z') continue;
        if (id == known) return id;
        if (starts_with(word, name) && word + usr::cstr_len(name) == p) found = id;
    }
    return found;
}

// A server may have to leave its device at rest first; without a handler for the signal it ends at once.
// False when it still runs: another one must not be started beside it.
bool stop_service(abi::IoRing& ring, const char* name, int32_t pid) {
    constexpr uint32_t kLimitMs = 5000, kStepMs = 10; // longer than a GPU driver waits for a lock-up
    const auto id = static_cast<uint32_t>(pid);
    const auto ended = [&] {
        for (uint32_t ms = 0; ms < kLimitMs; ms += kStepMs) {
            const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, id, 0, 0, abi::kWaitNoHang, 25));
            if (r >= 0 || (r != abi::kErrAgain && find_live_pid(ring, name, pid) != pid)) return true; // not all are children
            usr::sleep_ms(ring, kStepMs);
        }
        return false;
    };
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, id, 0, 0, abi::kSigTerm, 24));
    if (ended()) return true;
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKill, id, 0, 0, 0, 24));
    return ended();
}

void supervise_core_svcs(abi::IoRing& ring, ManagedSvc svcs[kCoreSvcs], uint32_t& restarts) {
    for (size_t i = 0; i < kCoreSvcs; ++i) {
        if (svcs[i].pid <= 0 || svcs[i].exited_clean || svcs[i].gave_up) continue;
        // Non-blocking WNOHANG poll (op_flags = 1) to check if the server has exited.
        const int32_t w = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait,
                                                             static_cast<uint32_t>(svcs[i].pid),
                                                             0, 0, 1u, 33));
        if (w == abi::kErrAgain || w < 0) continue;
        if (w == 0) {
            // Clean exit: do not respawn.
            svcs[i].pid = -1;
            svcs[i].exited_clean = true;
            continue;
        }
        // Non-zero exit code (crash): apply exponential backoff and cap rapid restarts.
        ++svcs[i].crash_count;
        if (svcs[i].crash_count > kMaxCrashRestarts) {
            svcs[i].pid = -1;
            svcs[i].gave_up = true;
            continue;
        }
        uint32_t backoff_ms = 50u << (svcs[i].crash_count - 1u);
        if (backoff_ms > 1000u) backoff_ms = 1000u;
        sleep_ms(ring, backoff_ms);
        svcs[i].pid = spawn_with_caps(ring, svcs[i].name, svcs[i].caps, abi::kSpawnServer);
        ++restarts;
    }
}

// Respawn a crashed resident daemon (non-zero exit) with the same backoff cap as the core servers.
void supervise_daemon(abi::IoRing& ring, ManagedSvc& d, uint32_t& restarts) {
    if (d.pid <= 0) return;
    const int32_t w = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(d.pid), 0, 0, 1u, 34));
    if (w == abi::kErrAgain || w < 0) return;
    d.pid = -1;
    if (w == 0 || d.gave_up || ++d.crash_count > kMaxCrashRestarts) return;
    d.pid = spawn_with_caps(ring, d.name, d.caps, abi::kSpawnServer, d.args);
    ++restarts;
}

bool file_contains(abi::IoRing& ring, const char* path, const char* tag) {
    usr::Vec<char> text;
    if (!usr::read_all(ring, path, text)) return false;
    const size_t len = usr::cstr_len(tag);
    for (size_t i = 0; i + len < text.size(); ++i)
        if (__builtin_memcmp(text.data() + i, tag, len) == 0) return true;
    return false;
}

// Remote login is enabled by default (default password "test") unless rshd.disable is set.
bool remote_login_configured(abi::IoRing& ring) {
    const int32_t fd = usr::p9_open(ring, "/proc/cmdline", abi::kOpenRead);
    if (fd < 0) return true;
    char buf[256]{};
    const int32_t n = usr::p9_read(ring, fd, buf, sizeof(buf) - 1);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 35));
    bool disabled = false;
    for (int32_t i = 0; i < n && !disabled; ++i) {
        disabled = (i == 0 || buf[i - 1] == ' ') && starts_with(buf + i, "rshd.disable") &&
                   (buf[i + 12] == '\0' || buf[i + 12] == ' ' || buf[i + 12] == '\n');
    }
    for (size_t i = 0; i < sizeof(buf); ++i) buf[i] = '\0';
    return !disabled;
}

// "dev=<volume> at=<directory> [rw] [root]" for a file system service
struct VolumeArgs {
    void set(const char* dev, size_t dev_len, const char* at, const char* options) {
        (void)text.append("dev=", 4);
        (void)text.append(dev, dev_len);
        (void)text.append(" at=", 4);
        (void)text.append(at, usr::cstr_len(at));
        (void)text.append(options, usr::cstr_len(options) + 1u);
    }
    usr::Vec<char> text;
};

struct MountedVolume {
    const char* service;
    int32_t pid;
    char at[64];
};

// "mount <volume> <directory> [rw]": the first service that knows the format keeps running. Cuts cmd into words.
int32_t mount_volume(abi::IoRing& ring, usr::Vec<MountedVolume>& volumes, char* cmd) {
    char* words[3]{};
    for (size_t n = 0; *cmd && n < 3;) {
        while (*cmd == ' ') *cmd++ = 0;
        if (*cmd) words[n++] = cmd;
        while (*cmd && *cmd != ' ') ++cmd;
    }
    if (!words[1] || words[1][0] != '/' || usr::cstr_len(words[1]) >= sizeof(MountedVolume::at) || (words[2] && !str_eq(words[2], "rw"))) return abi::kErrInval;
    char dev[usr::kDevicePath];
    if (!usr::find_volume(ring, words[0], dev)) return abi::kErrNoEnt;
    usr::Vec<char> mounts;
    if (!usr::read_all(ring, "/proc/mounts", mounts)) return abi::kErrIo;
    if (usr::volume::served(mounts.data(), words[1])) return abi::kErrBusy;
    for (size_t i = volumes.size(); i-- > 0;) { // its service has crashed
        if (!str_eq(volumes[i].at, words[1])) continue;
        volumes[i] = volumes[volumes.size() - 1u];
        volumes.pop();
    }
    VolumeArgs args;
    args.set(dev, usr::cstr_len(dev), words[1], words[2] ? " rw" : "");
    static constexpr const char* kServices[] = {"ext2-srv", "fat-srv", "iso9660-srv", "hfs-srv"};
    uint32_t ms = 0; // of all services together: init does nothing else meanwhile
    for (const char* name : kServices) {
        const int32_t pid = spawn_with_caps(ring, name, abi::kCapServer, abi::kSpawnServer, args.text.data());
        if (pid < 0) continue;
        for (;; ms += 10) {
            if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, abi::kWaitNoHang, 36)) != abi::kErrAgain) break;
            if (ms >= 30000u) { // a disk that does not answer must not hold up init
                (void)stop_service(ring, name, pid);
                return abi::kErrIo;
            }
            if (usr::read_all(ring, "/proc/mounts", mounts) && usr::volume::served(mounts.data(), words[1])) {
                MountedVolume v{name, pid, {}};
                __builtin_memcpy(v.at, words[1], usr::cstr_len(words[1]));
                return volumes.push(v) ? static_cast<int32_t>(abi::kErrOk) : static_cast<int32_t>(abi::kErrNoMem);
            }
            sleep_ms(ring, 10);
        }
    }
    return abi::kErrInval;
}

// Services that write have to store what they hold first, and stay while files are open.
int32_t unmount_volume(abi::IoRing& ring, usr::Vec<MountedVolume>& volumes, const char* at) {
    size_t i = 0;
    while (i < volumes.size() && !str_eq(volumes[i].at, at)) ++i;
    if (i == volumes.size()) return abi::kErrNoEnt;
    const MountedVolume& v = volumes[i];
    if (str_eq(v.service, "ext2-srv") || str_eq(v.service, "fat-srv")) {
        char ctl[sizeof(v.at) + 8]{};
        (void)usr::append_str(ctl, usr::append_str(ctl, 0, at), "/.ctl");
        const int32_t fd = usr::p9_open(ring, ctl, abi::kOpenWrite);
        if (fd < 0) return fd;
        abi::Sqe q = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>("unmount"), 7, 0, 37);
        q.flags = abi::kSqeFlagWaitReply;
        const int32_t r = usr::call_service(ring, q);
        usr::close(ring, fd);
        if (r < 0) return r;
    } else if (!stop_service(ring, v.service, v.pid)) {
        return abi::kErrBusy;
    }
    volumes[i] = volumes[volumes.size() - 1u];
    volumes.pop();
    return abi::kErrOk;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);

    ManagedSvc svcs[kCoreSvcs] = {
        {"cons-srv",  abi::kCapConsole | abi::kCapServer, -1},
        {"blk-srv",   abi::kCapBlk | abi::kCapServer,     -1},
        {"net-srv",   abi::kCapNet | abi::kCapServer,     -1},
        {"tmpfs-srv", abi::kCapServer,                    -1},
    };
    ManagedSvc daemons[] = {
        {"syslogd",  abi::kCapBind, -1},
        {"httpd",    abi::kCapBind, -1},
        // Login shells inherit rshd's caps, which match the console sh (#7).
        {"rshd",     abi::kCapSuper | abi::kCapSpawn | abi::kCapBind, -1},
        {"ext2-srv", abi::kCapServer, -1},
        // It passes kCapSuper on to the ACPI and CPU power drivers.
        {"devmgr",   abi::kCapServer | abi::kCapSpawn | abi::kCapHwmon | abi::kCapSuper, -1},
        {"hid-srv",  abi::kCapConsole | abi::kCapServer, -1},
        {"gpu-srv",  abi::kCapConsole | abi::kCapServer, -1},
        {"snd-srv",  abi::kCapConsole | abi::kCapServer, -1},
        {"p9-srv",   abi::kCapBlk | abi::kCapServer, -1},
        {"nfs-srv",  abi::kCapServer, -1},
        {"wm-srv",   abi::kCapConsole | abi::kCapServer, -1},
        {"usb-srv",  abi::kCapConsole | abi::kCapServer, -1},
        {"acpi-srv", abi::kCapServer | abi::kCapSuper, -1},
    };

    // 1. Bring up core user-space servers with least-privilege capability delegation.
    svcs[0].pid = spawn_with_caps(ring, svcs[0].name, svcs[0].caps, abi::kSpawnServer);
    // Further spawn messages share the UART with the console startup banner.
    if (svcs[0].pid >= 0) wait_for_service(ring, "/dev/cons");
    for (size_t i = 1; i < kCoreSvcs; ++i) {
        svcs[i].pid = spawn_with_caps(ring, svcs[i].name, svcs[i].caps, abi::kSpawnServer);
    }

#if defined(KRNL_GUI) || defined(KRNL_INTERACTIVE)
    // The ACPI start methods come before the drivers: they may switch devices off.
    if (file_contains(ring, "/dev/acpi", "acpi=ok")) {
        ManagedSvc& acpi = daemons[12];
        daemons[4].pid = spawn_with_caps(ring, daemons[4].name, daemons[4].caps, abi::kSpawnServer);
        acpi.pid = spawn_with_caps(ring, acpi.name, acpi.caps, abi::kSpawnServer);
        if (acpi.pid >= 0) wait_for_service(ring, "/acpi/devices", acpi.pid);
    }
#endif

    // blk-srv and the other class drivers are waiting for it.
    ManagedSvc& usb = daemons[11];
    const bool board_usb = file_contains(ring, "/dev/dt", "compat=allwinner,sun50i-a64-ohci");
    if (board_usb || file_contains(ring, "/dev/pci", "cls=0c:03"))
        usb.pid = spawn_with_caps(ring, usb.name, usb.caps, abi::kSpawnServer);
    if (board_usb && usb.pid >= 0) {
        ManagedSvc& hid = daemons[5];
        hid.pid = spawn_with_caps(ring, hid.name, hid.caps, abi::kSpawnServer);
    }

    // Only root= names a disk to mount; otherwise /ext2 is in memory.
    VolumeArgs root_args, nfs_args;
    bool pine_graphical = false;
    bool pine_audio = false;
    {
        usr::Vec<char> line;
        const char* root = nullptr;
        const char* nfs = nullptr;
        size_t len = 0;
        if (usr::read_all(ring, "/proc/cmdline", line))
            for (const char* p = line.data(); *p; ++p) {
                if (p != line.data() && p[-1] != ' ') continue;
                if (starts_with(p, "root=")) root = p + 5;
                if (starts_with(p, "nfs=")) nfs = p + 4;
                if (board_usb && starts_with(p, "pine.gui=1") && (!p[10] || p[10] == ' ' || p[10] == '\n'))
                    pine_graphical = true;
                if (board_usb && starts_with(p, "pine.audio=1") && (!p[12] || p[12] == ' ' || p[12] == '\n'))
                    pine_audio = true;
            }
        while (root && root[len] && root[len] != ' ' && root[len] != '\n') ++len;
        if (len) root_args.set(root, len, "/ext2", " rw root"), daemons[3].args = root_args.text.data();
        daemons[3].pid = spawn_with_caps(ring, daemons[3].name, daemons[3].caps, abi::kSpawnServer, daemons[3].args);
        size_t nfs_len = 0;
        while (nfs && nfs[nfs_len] && nfs[nfs_len] != ' ' && nfs[nfs_len] != '\n') ++nfs_len;
        if (nfs_len) {
            ManagedSvc& service = daemons[9];
            nfs_args.set(nfs, nfs_len, "/nfs", "");
            service.args = nfs_args.text.data();
            service.pid = spawn_with_caps(ring, service.name, service.caps, abi::kSpawnServer, service.args);
        }
    }
    if (daemons[3].pid >= 0) wait_for_service(ring, "/ext2", daemons[3].pid);

    // 3. Serve /proc/svc for live service inspection and supervised restarts. Early requests wait for the loop below.
    static constexpr char kSvcPath[] = "/proc/svc";
    const int32_t ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(kSvcPath),
                                                          sizeof(kSvcPath) - 1, 0, 12));
    if (ep < 0) {
        usr::queue_exit(ring, 1);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Graphical desktop/terminal boot: start the devices, then term (-> sh over PTY).
#ifdef KRNL_GUI
    const bool graphical = true;
#else
    const bool graphical = pine_graphical;
#endif
    bool terminal_started = false;
    if (graphical) {
        ManagedSvc& hid = daemons[5];
        ManagedSvc& gpu = daemons[6];
        if (hid.pid < 0) hid.pid = spawn_with_caps(ring, hid.name, hid.caps, abi::kSpawnServer);
        gpu.pid = spawn_with_caps(ring, gpu.name, gpu.caps, abi::kSpawnServer);
        if (gpu.pid >= 0) wait_for_service(ring, "/dev/dri/card0", gpu.pid);
        if (!pine_graphical || (gpu.pid >= 0 && file_contains(ring, "/dev/fb0/ctl", "drv=boot-fb"))) {
            terminal_started = spawn_with_caps(ring, "term", abi::kCapSpawn | abi::kCapBind, 0) >= 0;
        } else if (gpu.pid >= 0 && stop_service(ring, gpu.name, gpu.pid)) {
            gpu.pid = -1;
        }
    }
    // Spawn hello and the text shell in one batch so they are both ready before either runs.
    if (!terminal_started) {
        static constexpr char kHello[] = "hello";
        static constexpr char kSh[] = "sh";
        abi::Sqe s1 = usr::make_sqe(abi::OpCode::kSpawn, abi::kCapSpawn | abi::kCapBind,
                                    reinterpret_cast<uintptr_t>(kHello), sizeof(kHello) - 1, 0, 10);
        abi::Sqe s2 = usr::make_sqe(abi::OpCode::kSpawn, abi::kCapSuper | abi::kCapSpawn | abi::kCapBind,
                                    reinterpret_cast<uintptr_t>(kSh), sizeof(kSh) - 1, 0, 11);
        usr::ring_push(ring, s1);
        usr::ring_push(ring, s2);
        abi::sys_ring_enter(&ring, 0);
        ring.cq_head = ring.cq_tail;
    }
    // Started as a server like the other resident daemons, so it does not keep a client session alive.
    if (remote_login_configured(ring)) daemons[2].pid = spawn_with_caps(ring, daemons[2].name, daemons[2].caps, abi::kSpawnServer);
#if defined(KRNL_GUI) || defined(KRNL_INTERACTIVE)
    // The first read of /dev/drivers binds the rest of the hardware (SMBus, CPU temperature sensors).
    if (daemons[4].pid < 0) daemons[4].pid = spawn_with_caps(ring, daemons[4].name, daemons[4].caps, abi::kSpawnServer);
    if (daemons[4].pid >= 0) wait_for_service(ring, "/dev/drivers", daemons[4].pid);
    (void)file_contains(ring, "/dev/drivers", "\n");
#endif
    if (pine_audio
#if defined(KRNL_GUI) || defined(KRNL_INTERACTIVE)
        || file_contains(ring, "/dev/pci", "cls=04:03") || file_contains(ring, "/dev/pci", "cls=04:01")
#endif
    ) daemons[7].pid = spawn_with_caps(ring, daemons[7].name, daemons[7].caps, abi::kSpawnServer);

    uint32_t restarts = 0;
    uint32_t read_count = 0;
    usr::Vec<MountedVolume> volumes;
    abi::IpcMsg msg{};
    char reply_buf[192];
    usr::ShmVaMap shm_cache{};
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
        if (r <= 0) {
            supervise_core_svcs(ring, svcs, restarts);
            supervise_daemon(ring, daemons[2], restarts);
            supervise_daemon(ring, usb, restarts);
            continue;
        }

        if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            if ((read_count++ & 255u) == 0u) {
                supervise_core_svcs(ring, svcs, restarts);
            }
            supervise_daemon(ring, daemons[2], restarts);
            size_t pos = 0;
            for (size_t i = 0; i < kCoreSvcs; ++i) {
                if (i > 0 && pos + 1 < sizeof(reply_buf)) reply_buf[pos++] = ' ';
                pos = usr::append_str(reply_buf, pos, svcs[i].name);
                pos = usr::append_str(reply_buf, pos, ":#");
                pos = usr::append_uint(reply_buf, pos, static_cast<uint64_t>(svcs[i].pid >= 0 ? svcs[i].pid : 0));
            }
            pos = usr::append_str(reply_buf, pos, " restarts=");
            pos = usr::append_uint(reply_buf, pos, restarts);
            for (size_t i = 0; i < 3; ++i) {
                if (daemons[i].pid >= 0 && pos + 20 < sizeof(reply_buf)) {
                    reply_buf[pos++] = ' ';
                    pos = usr::append_str(reply_buf, pos, daemons[i].name);
                    pos = usr::append_str(reply_buf, pos, ":#");
                    pos = usr::append_uint(reply_buf, pos, static_cast<uint64_t>(daemons[i].pid));
                }
            }
            reply_buf[pos] = '\0';
            if (msg.shm_id != 0) {
                has_reply = true;
                reply_req_id = msg.req_id;
                if (msg.shm_offset > 4096u || msg.len > 4096u - msg.shm_offset) {
                    reply_status = static_cast<uint32_t>(abi::kErrInval);
                } else {
                    char* base = shm_cache.map(ring, msg.shm_id);
                    if (!base) {
                        reply_status = static_cast<uint32_t>(abi::kErrInval);
                    } else {
                        reply_status = static_cast<uint32_t>(
                            usr::read_slice(reply_buf, pos, msg.file_offset, base + msg.shm_offset, msg.len));
                    }
                }
            } else {
                has_reply = true;
                reply_req_id = msg.req_id;
                size_t start = 0;
                const size_t n = usr::read_window(pos, msg.file_offset, pos, &start);
                reply_addr = reinterpret_cast<uintptr_t>(reply_buf + start);
                reply_len = static_cast<uint32_t>(n);
                reply_status = static_cast<uint32_t>(n);
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            if (msg.client_uid != 0) {
                if (msg.req_id != 0) {
                    has_reply = true;
                    reply_req_id = msg.req_id;
                    reply_status = static_cast<uint32_t>(abi::kErrPerm);
                }
                continue;
            }
            supervise_core_svcs(ring, svcs, restarts);
            char cmd[256];
            size_t clen = 0;
            int32_t error = abi::kErrInval;
            if (msg.shm_id != 0) {
                if (msg.shm_offset > 4096u || msg.len > 4096u - msg.shm_offset) {
                    if (msg.req_id != 0) {
                        has_reply = true;
                        reply_req_id = msg.req_id;
                        reply_status = static_cast<uint32_t>(abi::kErrInval);
                    }
                    continue;
                }
                char* base = shm_cache.map(ring, msg.shm_id);
                if (!base) {
                    if (msg.req_id != 0) {
                        has_reply = true;
                        reply_req_id = msg.req_id;
                        reply_status = static_cast<uint32_t>(abi::kErrInval);
                    }
                    continue;
                }
                const char* src = base + msg.shm_offset;
                clen = msg.len < sizeof(cmd) - 1 ? msg.len : sizeof(cmd) - 1;
                for (size_t i = 0; i < clen; ++i) cmd[i] = src[i];
            } else {
                const size_t max_inline = sizeof(cmd) - 1 < sizeof(msg.data) ? sizeof(cmd) - 1 : sizeof(msg.data);
                clen = msg.len < max_inline ? msg.len : max_inline;
                for (size_t i = 0; i < clen; ++i) cmd[i] = msg.data[i];
            }
            while (clen > 0 && (cmd[clen - 1] == '\n' || cmd[clen - 1] == '\r' || cmd[clen - 1] == ' ')) {
                --clen;
            }
            cmd[clen] = '\0';

            bool failed = false;
            if (starts_with(cmd, "restart ")) {
                const char* target = cmd + 8;
                for (size_t i = 0; i < kCoreSvcs; ++i) {
                    if (str_eq(svcs[i].name, target)) {
                        if (svcs[i].crash_count >= kMaxCrashRestarts) {
                            sleep_ms(ring, 500u);
                        }
                        const int32_t live_pid = find_live_pid(ring, svcs[i].name, svcs[i].pid);
                        if (live_pid >= 0 && !stop_service(ring, svcs[i].name, live_pid)) {
                            failed = true;
                            break;
                        }
                        svcs[i].exited_clean = false;
                        svcs[i].gave_up = false;
                        svcs[i].pid = spawn_with_caps(ring, svcs[i].name, svcs[i].caps, abi::kSpawnServer);
                        ++restarts;
                        break;
                    }
                }
            } else if (starts_with(cmd, "start ")) {
                const char* target = cmd + 6;
                for (size_t i = 0; i < sizeof(daemons) / sizeof(daemons[0]); ++i) {
                    if (str_eq(daemons[i].name, target)) {
                        const int32_t live_pid = (daemons[i].pid >= 0)
                                                     ? find_live_pid(ring, daemons[i].name, daemons[i].pid)
                                                     : -1;
                        if (live_pid < 0) {
                            if (daemons[i].pid >= 0) {
                                (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(daemons[i].pid),
                                                                         0, 0, abi::kWaitNoHang, 25));
                            }
                            const uint32_t fl = ((daemons[i].caps & abi::kCapServer) != 0) ? abi::kSpawnServer : 0u;
                            daemons[i].pid = spawn_with_caps(ring, daemons[i].name, daemons[i].caps, fl, daemons[i].args);
                            daemons[i].gave_up = false;
                        }
                        break;
                    }
                }
            } else if (starts_with(cmd, "stop ")) {
                const char* target = cmd + 5;
                for (size_t i = 0; i < sizeof(daemons) / sizeof(daemons[0]); ++i) {
                    if (str_eq(daemons[i].name, target)) {
                        if (daemons[i].pid >= 0) {
                            const int32_t live_pid = find_live_pid(ring, daemons[i].name, daemons[i].pid);
                            failed = live_pid >= 0 && !stop_service(ring, daemons[i].name, live_pid);
                            if (failed) daemons[i].gave_up = true; // its late end is no crash
                            else daemons[i].pid = -1;
                        }
                        break;
                    }
                }
            } else if (starts_with(cmd, "mount ")) {
                error = mount_volume(ring, volumes, cmd + 6);
                failed = error != abi::kErrOk;
            } else if (starts_with(cmd, "umount ")) {
                error = unmount_volume(ring, volumes, cmd + 7);
                failed = error != abi::kErrOk;
            } else if (starts_with(cmd, "load ")) {
                // Hot-reload a daemon binary from VFS/NFS: "load gpu-srv /nfs/x86/bin/gpu-srv"
                const char* p = cmd + 5;
                char target[32]{};
                size_t ti = 0;
                while (*p && *p != ' ' && ti + 1 < sizeof(target)) target[ti++] = *p++;
                target[ti] = '\0';
                while (*p == ' ') ++p;
                const char* path = p;
                const size_t plen = usr::cstr_len(path);
                failed = true;
                for (size_t i = 0; plen > 0 && i < sizeof(daemons) / sizeof(daemons[0]); ++i) {
                    if (!str_eq(daemons[i].name, target)) continue;
                    abi::StatInfo st{};
                    abi::Sqe sq = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path),
                                                static_cast<uint32_t>(plen), 0, 26);
                    sq.aux[0] = reinterpret_cast<uintptr_t>(&st);
                    const int32_t sr = ring_call_retry(ring, sq);
                    const size_t total = (sr == 0 && st.kind == 1) ? st.size : 0;
                    if (total >= 52) {
                        const size_t map_len = (total + 4095u) & ~size_t(4095u);
                        uint64_t mapped_va = 0;
                        abi::Sqe msq = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(map_len),
                                                     abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 27);
                        msq.aux[0] = reinterpret_cast<uintptr_t>(&mapped_va);
                        if (usr::ring_call(ring, msq) == 0 && mapped_va != 0) {
                            auto* elf_buf = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(mapped_va));
                            const int32_t efd = open_retry(ring, path, abi::kOpenRead);
                            static int32_t s_rshm = -1;
                            static char* s_rbuf = nullptr;
                            if (s_rshm < 0) {
                                s_rshm = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096u, 0, 27));
                                if (s_rshm > 0) s_rbuf = shm_cache.map(ring, static_cast<uint32_t>(s_rshm));
                            }
                            const int32_t rshm = s_rshm;
                            char* rbuf = s_rbuf;
                            if (efd >= 0 && rbuf != nullptr) {
                                size_t off = 0;
                                bool ok = true;
                                while (off < total) {
                                    size_t chunk = total - off;
                                    if (chunk > 4096) chunk = 4096;
                                    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(efd),
                                                                0, static_cast<uint32_t>(chunk), 0, 28);
                                    rd.flags = abi::kSqeFlagShm;
                                    rd.aux[0] = static_cast<uint32_t>(rshm);
                                    rd.offset = 0;
                                    rd.aux[1] = off;
                                    const int32_t rr = ring_call_retry(ring, rd);
                                    if (rr <= 0) { ok = false; break; }
                                    const size_t got = (static_cast<size_t>(rr) < chunk) ? static_cast<size_t>(rr) : chunk;
                                    for (size_t bi = 0; bi < got; ++bi) elf_buf[off + bi] = static_cast<uint8_t>(rbuf[bi]);
                                    off += got;
                                }
                                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose,
                                                                   static_cast<uint32_t>(efd), 0, 0, 0, 29));
                                // The running one stops only when the new one is complete in memory.
                                ok = ok && !__builtin_memcmp(elf_buf, "\177ELF", 4);
                                if (ok && daemons[i].pid >= 0) {
                                    const int32_t live_pid = find_live_pid(ring, daemons[i].name, daemons[i].pid);
                                    ok = live_pid < 0 || stop_service(ring, daemons[i].name, live_pid);
                                }
                                if (ok) {
                                    const uint32_t sfl = abi::kSpawnElfBuf |
                                        (((daemons[i].caps & abi::kCapServer) != 0) ? abi::kSpawnServer : 0u);
                                    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, daemons[i].caps,
                                                                reinterpret_cast<uintptr_t>(elf_buf),
                                                                static_cast<uint32_t>(total), sfl, 30);
                                    if (daemons[i].args) sp.aux[0] = reinterpret_cast<uintptr_t>(daemons[i].args), sp.aux[1] = usr::cstr_len(daemons[i].args) + 1u;
                                    daemons[i].pid = usr::ring_call(ring, sp);
                                    daemons[i].gave_up = false;
                                    failed = daemons[i].pid < 0;
                                }
                            } else if (efd >= 0) {
                                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose,
                                                                   static_cast<uint32_t>(efd), 0, 0, 0, 29));
                            }
                            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, mapped_va,
                                                               static_cast<uint32_t>(map_len), 0, 31));
                        }
                    }
                    break;
                }
            }
            if (msg.req_id != 0) {
                has_reply = true;
                reply_req_id = msg.req_id;
                reply_status = static_cast<uint32_t>(failed ? error : static_cast<int32_t>(msg.len));
            }
        } else if (msg.req_id != 0) {
            has_reply = true;
            reply_req_id = msg.req_id;
            reply_status = abi::kErrOk;
        }
    }
}
