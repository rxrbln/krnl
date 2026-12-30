// Task 0 system bootstrapper launching servers, filesystems, and shell
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../common/accounts.h"
#include "../common/cmdline.h"
#include "../common/klog.h"
#include "../common/mem.h"
#include "../common/pci_client.h"
#include "../common/read_all.h"
#include "../common/usb_boards.h"
#include "../common/volume.h"
#include "../common/ring_client.h"
#include "gpu_plan.h"
#include "net_conf.h"

namespace {

// The allocator is locked, but each thread must enter the kernel on its own
// ring. Init has exactly two stacks, both fixed for the life of the process.
alignas(16) char control_stack[32768];
abi::IoRing control_ring;
abi::IoRing* main_ring;
}

abi::IoRing* usr::heap_ring() {
    char here;
    const uintptr_t offset = reinterpret_cast<uintptr_t>(&here) - reinterpret_cast<uintptr_t>(control_stack);
    return offset < sizeof(control_stack) ? &control_ring : main_ring;
}

namespace {

constexpr int kMaxRingRetries = 2000;
constexpr uint32_t kMaxCrashRestarts = 5;
constexpr uint64_t kStableUs = 60000000;    // a service that ran this long starts its crash count anew
constexpr uint32_t kSuperviseMs = 1000; // looks at the servers at least this often while a CPU has work
constexpr size_t kCoreSvcs = 4;

enum DaemonIdx : size_t {
    kDaemonSyslogd = 0,
    kDaemonHttpd,
    kDaemonRshd,
    kDaemonExt2,
    kDaemonDevmgr,
    kDaemonHid,
    kDaemonGpu,
    kDaemonSnd,
    kDaemonP9,
    kDaemonNfs,
    kDaemonWm,
    kDaemonUsb,
    kDaemonAcpi,
    kDaemonBt,
    kDaemonUvc,
    kDaemonUsbSerial,
    kDaemonSmb,
    kDaemonLoop,
    kDaemonZram,
    kDaemonCount,
};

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
                                                          0, 0, abi::kWaitNoHang | abi::kWaitPeek, 36)) != abi::kErrAgain) {
            return;
        }
        sleep_ms(ring, 20);
    }
}

// One retained image per successful reload, shared by the cards of a group.
// References change only on the control thread, never while a target is supervised.
struct Image {
    uint64_t va = 0;
    uint32_t size = 0;
    uint32_t refs = 1;
    void drop(abi::IoRing& ring) {
        if (--refs) return;
        if (va) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, va, (size + 4095u) & ~4095u, 0, 31));
        usr::free(this);
    }
};

struct ManagedSvc {
    const char* name;
    uint32_t    caps;
    int32_t     pid;
    const char* endpoint = nullptr;
    uint32_t    crash_count = 0;
    bool        restart = true;
    bool        server = true;
    const char* args = nullptr;
    const char* pci = nullptr; // BB:SS.F bound to it before it runs
    uint64_t    started_us = 0;
    uint64_t    retry_us = 0;
    Image*      image = nullptr;
    bool        ssh = false;
    int32_t last_pid = 0, last_exit = 0;
    ManagedSvc* dependency = nullptr;
    bool reconnect = false; // replace a stale client after its provider changes
    bool ready = false, wanted = false, completed = false;
    int32_t provider = 0, last_error = 0;
    uint32_t restarts = 0;
    uint64_t stopping_us = 0;
    unsigned card = 0;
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

// The program gets the terminal `tty` as its standard input and output.
void set_terminal(abi::Sqe& spawn, int32_t tty) {
    if (tty < 0) return;
    spawn.aux[2] = abi::spawn_stdio(tty, tty, tty);
    spawn.op_flags |= abi::kSpawnTty;
    spawn.offset = static_cast<uint64_t>(tty);
}

int32_t spawn_with_caps(abi::IoRing& ring, const char* name, uint32_t caps, uint32_t op_flags, const char* args = nullptr, int32_t tty = -1) {
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kSpawn, caps,
                                reinterpret_cast<uintptr_t>(name),
                                static_cast<uint32_t>(usr::cstr_len(name)),
                                op_flags, 10);
    if (args) sq.aux[0] = reinterpret_cast<uintptr_t>(args), sq.aux[1] = usr::cstr_len(args);
    set_terminal(sq, tty);
    return usr::ring_call(ring, sq);
}

int32_t spawn_daemon(abi::IoRing& ring, const ManagedSvc& d, uint32_t op_flags, int32_t tty = -1);

// A daemon with a PCI function starts stopped, gets the function bound and then runs (devmgr's order)
uint32_t spawn_flags(const ManagedSvc& d, uint32_t op_flags) { return d.pci ? op_flags | abi::kSpawnStopped : op_flags; }

int32_t bind_and_run(abi::IoRing& ring, const ManagedSvc& d, int32_t pid) {
    if (!d.pci || pid <= 0) return pid;
    const int32_t rc = usr::pci_bind(ring, d.pci, d.name, static_cast<uint32_t>(pid));
    if (rc >= 0 && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, static_cast<uint32_t>(pid), 0, 0, abi::kSigCont, 36)) == 0) {
        usr::KlogLine(ring).s("[init] ").s(d.name).s(" #").u(static_cast<uint32_t>(pid)).s(" runs with pci=").s(d.pci).s(" bound");
        return pid;
    }
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKill, static_cast<uint32_t>(pid), 0, 0, 0, 37));
    // The child never ran. The supervisor collects its exit.
    return rc < 0 ? rc : abi::kErrPerm;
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

// After a server was started again, for up to a minute: a swap area that the old server left detached goes on with the
// new one; the kernel checks that it is the same area. Init is never swapped out, so it cannot wait for that itself.
void reattach_swap(abi::IoRing& ring, uint32_t restarts, uint32_t& seen, uint64_t& until_us) {
    constexpr uint64_t kTryUs = 60000000u;
    const uint64_t now = usr::clock_us(ring);
    if (restarts != seen) seen = restarts, until_us = now + kTryUs;
    if (now >= until_us) return;
    usr::Vec<char> text;
    if (!usr::read_all(ring, "/proc/swaps", text) || !text.push('\0')) return;
    const char* line = text.data();
    while (*line && *line != '\n') ++line; // the header
    if (*line) ++line;
    const char* end = line;
    while (*end && *end != '\n') ++end;
    const char* tab = line;
    while (tab < end && *tab != '\t') ++tab;
    static constexpr char kDetached[] = "\tdetached";
    const size_t n = sizeof(kDetached) - 1u;
    if (end - line < static_cast<ptrdiff_t>(n) || __builtin_memcmp(end - n, kDetached, n) != 0) {
        if (end == line || (end - line >= 7 && __builtin_memcmp(end - 7, "\tactive", 7) == 0)) until_us = 0; // nothing left to do
        return;
    }
    usr::Vec<char> dev;
    for (const char* p = line; p < tab; ++p) if (!dev.push(*p)) return;
    if (!dev.push('\0')) return;
    const int32_t fd = usr::p9_open(ring, dev.data(), abi::kOpenRead | abi::kOpenWrite | abi::kOpenExclusive);
    if (fd < 0) return; // the new server does not serve it yet
    const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSwap, static_cast<uint32_t>(fd), 0, 0, abi::kSwapReattach, 36));
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 36));
    usr::KlogLine log(ring);
    log.s("[init] swap: ").s(dev.data());
    if (r == abi::kErrOk) log.s(" goes on with its new server");
    else log.s(" not reattached (").s(r < 0 ? "-" : "").u(static_cast<uint32_t>(r < 0 ? -r : r)).s(")");
    if (r == abi::kErrOk || r == abi::kErrExists) until_us = 0; // another area does not become the same by trying again
}

// Whether the writer holds kCapSuper, as the kernel stamped it when it queued the message
bool writer_has_super(const abi::IpcMsg& msg) { return (msg.client_caps & abi::kCapSuper) != 0; }

// External mount/umount binaries forked from a root shell lose kCapSuper in handle_fork(),
// retaining UID 0 plus kCapSpawn|kCapBind (as documented in docs/rivr-utilities.md).
bool writer_can_mount(const abi::IpcMsg& msg) {
    if (writer_has_super(msg)) return true;
    constexpr uint32_t kMountCaps = abi::kCapSpawn | abi::kCapBind;
    return msg.client_uid == 0 && (msg.client_caps & kMountCaps) == kMountCaps;
}

bool file_contains(abi::IoRing& ring, const char* path, const char* tag) {
    usr::Vec<char> text;
    if (!usr::read_all(ring, path, text)) return false;
    const size_t len = usr::cstr_len(tag);
    for (size_t i = 0; i + len < text.size(); ++i)
        if (__builtin_memcmp(text.data() + i, tag, len) == 0) return true;
    return false;
}

#if defined(KRNL_GUI) || defined(KRNL_INTERACTIVE)
bool has_usb_interface(abi::IoRing& ring, const char (&code)[6]) {
    usr::Vec<char> devices;
    if (!usr::read_all(ring, "/dev/usb/devices", devices)) return false;
    const char* entry = devices.data();
    while (*entry) {
        if (starts_with(entry, " classes=")) {
            entry += sizeof(" classes=") - 1;
            for (; *entry && *entry != '\n'; ++entry) {
                if (starts_with(entry, code) &&
                    (!entry[5] || entry[5] == ',' || entry[5] == '\n')) return true;
            }
        } else {
            ++entry;
        }
    }
    return false;
}
#endif

#ifdef KRNL_POSIX_SHELL
constexpr bool kPosixShell = true; // the shell that a login starts
#else
constexpr bool kPosixShell = false;
#endif

// Whether a user can log in: an account has a password that `login` can check
bool has_password(abi::IoRing& ring) {
    usr::Accounts accounts;
    if (!accounts.load(ring)) return false;
    return accounts.any([&](const usr::Account& a) {
        const char* const hash = accounts.hash(a.name);
        return hash && starts_with(hash, "$6$");
    });
}

// Remote login is enabled by default (default password "test") unless rshd.disable is set.
bool remote_login_configured(abi::IoRing& ring) {
    usr::Vec<char> cmdline;
    if (!usr::read_cmdline(ring, cmdline)) return true;
    const bool disabled = usr::cmdline_has_token(cmdline.data(), "rshd.disable");
    volatile char* vp = cmdline.data();
    for (size_t k = 0; k < cmdline.size(); ++k) vp[k] = '\0';
    return !disabled;
}

// One gpu-srv per display device: card 0 has the console, the others follow in /dev/pci order
struct GpuInstance {
    ManagedSvc svc;
    char args[48];
    char pci[8];
    char endpoint[32]{};
};

// The other cards get the I/O BARs of their device from the binding, and no legacy VGA ports
constexpr uint32_t kGpuCaps = abi::kCapServer;
constexpr char kGpuName[] = "gpu-srv";

// A 3D add-on of another class beside a VGA card, without VGA decode (3dfx Voodoo Graphics, Voodoo2)
bool addon_3d(const usr::PciRow& r) {
    return r.vendor == abi::kPciVend3dfx && (r.device == abi::kPciDev3dfxVoodoo1 || r.device == abi::kPciDev3dfxVoodoo2);
}

// Display class or a 3D add-on
bool gpu_device(const usr::PciRow& r, bool& vga_class) {
    if (r.len < 27 || r.line[18] != 'c' || r.line[21] != '=') return false;
    const uint32_t cls = usr::pci_parse_hex(r.line + 22, 2), sub = usr::pci_parse_hex(r.line + 25, 2);
    vga_class = cls == abi::kPciClassDisplay && sub == 0u;
    return cls == abi::kPciClassDisplay || addon_3d(r);
}

// Legacy VGA reaches the device: it decodes I/O and memory, and every bridge above it forwards VGA
bool vga_routed(abi::IoRing& ring, const char* pci, uint32_t bdf) {
    uint32_t cmd = 0;
    if (!usr::pci_cfg_read32(ring, bdf, abi::kPciRegCommand, &cmd) ||
        (cmd & (abi::kPciCmdIoSpace | abi::kPciCmdMemSpace)) != (abi::kPciCmdIoSpace | abi::kPciCmdMemSpace))
        return false;
    for (uint32_t bus = bdf >> 8, hops = 0; bus && hops < 256u; ++hops) {
        bool found = false, forwards = false;
        usr::for_each_pci_row(pci, [&](const usr::PciRow& r) {
            uint32_t buses = 0, ctl = 0;
            if (r.len < 27 || usr::pci_parse_hex(r.line + 22, 2) != abi::kPciClassBridge) return true;
            const uint32_t sub = usr::pci_parse_hex(r.line + 25, 2);
            if ((sub != 0x04u && sub != abi::kPciSubCardBus) || !usr::pci_cfg_read32(ring, r.bdf, abi::kPciRegBridgeBus, &buses) ||
                ((buses >> 8) & 0xffu) != bus)
                return true;
            found = true;
            forwards = usr::pci_cfg_read32(ring, r.bdf, abi::kPciRegIrq, &ctl) && (ctl >> 16 & 8u); // bridge control VGA enable
            bus = buses & 0xffu;
            return false;
        });
        if (!found) return true; // the root bus of another host bridge
        if (!forwards) return false;
    }
    return true;
}

// card0 gets its arguments, the other devices instances of their own (gpu_plan.h)
void plan_gpus(abi::IoRing& ring, ManagedSvc& card0, char (&card0_args)[48], usr::Vec<GpuInstance>& more) {
    usr::Vec<char> pci;
    usr::Vec<uint32_t> found;
    usr::Vec<init::GpuCand> cand;
    if (usr::cmdline_has(ring, "gpu=boot")) return; // no driver for any card
    if (!usr::read_all(ring, "/dev/pci", pci)) return;
    usr::for_each_pci_row(pci.data(), [&](const usr::PciRow& r) {
        init::GpuCand c;
        if (!gpu_device(r, c.vga_class)) return true;
        c.addon = addon_3d(r), c.routed = c.vga_class && vga_routed(ring, pci.data(), r.bdf);
        return found.push(r.bdf) && cand.push(c);
    });
    const init::GpuPlan plan = init::plan_gpu_cards(cand.data(), cand.size());
    if (!plan.split) return;
    char bdf[8];
    if (plan.card0 != init::GpuPlan::kNone) {
        usr::pci_format_bdf(bdf, found[plan.card0]);
        // The program name first: a reload from a file names the task after the first word
        usr::fmt_append(card0_args, 0, "%s pci=%s card=0 console", kGpuName, bdf);
        card0.args = card0_args;
        usr::KlogLine(ring).s("[init] gpu-srv card0 pci=").s(bdf).s(" console");
    }
    for (size_t i = 0; i < cand.size(); ++i) {
        if (!plan.own_instance(i)) continue;
        GpuInstance g{{kGpuName, kGpuCaps, -1}, {}, {}};
        usr::pci_format_bdf(bdf, found[i]);
        usr::pci_format_bdf(g.pci, found[i]);
        usr::fmt_append(g.args, 0, "%s pci=%s card=%u", kGpuName, bdf, static_cast<unsigned>(more.size() + 1u));
        g.svc.card = static_cast<unsigned>(more.size() + 1);
        usr::fmt_buf(g.endpoint, "/dev/dri/card%u", g.svc.card);
        if (!more.push(g)) break;
        usr::KlogLine(ring).s("[init] gpu-srv card").u(more.size()).s(" pci=").s(bdf);
    }
    for (GpuInstance& g : more) { // stable now
        g.svc.args = g.args;
        g.svc.pci = g.pci;
        g.svc.endpoint = g.endpoint;
    }
}

// "gpu-srv" names every instance, "gpu-srv@N" the one of card N, other names one daemon
void named_services(const char* target, ManagedSvc* daemons, size_t n, ManagedSvc& card0, usr::Vec<GpuInstance>& more,
                    usr::Vec<ManagedSvc*>& out) {
    const size_t len = usr::cstr_len(kGpuName);
    if (starts_with(target, kGpuName) && target[len] == '@' && target[len + 1]) {
        uint32_t card = 0;
        for (const char* p = target + len + 1; *p; ++p) {
            if (*p < '0' || *p > '9' || card > 9999u) return;
            card = card * 10u + static_cast<uint32_t>(*p - '0');
        }
        if (!card) (void)out.push(&card0);
        else if (card <= more.size()) (void)out.push(&more[card - 1u].svc);
        return;
    }
    if (str_eq(target, kGpuName)) {
        (void)out.push(&card0);
        for (GpuInstance& g : more) (void)out.push(&g.svc);
        return;
    }
    for (size_t i = 0; i < n; ++i)
        if (str_eq(daemons[i].name, target)) {
            (void)out.push(&daemons[i]);
            return;
        }
}

bool file_exists(abi::IoRing& ring, const char* path) {
    const int32_t fd = usr::p9_open(ring, path, abi::kOpenRead);
    if (fd < 0) return false;
    usr::close(ring, fd);
    return true;
}

int32_t spawn_elf_daemon(abi::IoRing& ring, const char* path, uint32_t caps,
                         const char* const* argv, size_t argc, uint32_t op_flags = abi::kSpawnServer, int32_t tty = -1) {
    usr::Vec<char> elf;
    if (!usr::read_all(ring, path, elf) || elf.size() < 52u) return -1;
    // read_all appends a synthetic NUL byte; strip it for the exact ELF size.
    const size_t elf_len = elf.size() - 1u;
    usr::Vec<char> args;
    for (size_t i = 0; i < argc; ++i) {
        const size_t n = usr::cstr_len(argv[i]);
        if (!args.append(argv[i], n + 1u)) return -1;
    }
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kSpawn, caps,
                                reinterpret_cast<uintptr_t>(elf.data()),
                                static_cast<uint32_t>(elf_len),
                                abi::kSpawnElfBuf | abi::kSpawnArgv | op_flags, 10);
    sq.aux[0] = reinterpret_cast<uintptr_t>(args.data());
    sq.aux[1] = static_cast<uint64_t>(args.size());
    set_terminal(sq, tty);
    return usr::ring_call(ring, sq);
}

// A daemon that the boot image does not hold starts from the bin directory of the root file system.
int32_t spawn_daemon(abi::IoRing& ring, const ManagedSvc& d, uint32_t op_flags, int32_t tty) {
    op_flags = spawn_flags(d, op_flags);
    const int32_t pid = spawn_with_caps(ring, d.name, d.caps, op_flags, d.args, tty);
    if (pid >= 0) return bind_and_run(ring, d, pid);
    usr::Vec<char> words;
    usr::Vec<const char*> argv;
    const size_t name_len = usr::cstr_len(d.name), args_len = d.args ? usr::cstr_len(d.args) : 0u;
    const bool args_has_argv0 = args_len >= name_len && starts_with(d.args, d.name) &&
                                (d.args[name_len] == '\0' || d.args[name_len] == ' ');
    if (args_has_argv0) {
        if (!words.append(d.args, args_len + 1u)) return pid;
    } else if (!words.append(d.name, name_len + 1u) || (args_len && !words.append(d.args, args_len + 1u))) {
        return pid;
    }
    for (size_t i = 0; i < words.size(); ++i) {
        if (words[i] == ' ') words[i] = '\0';
        else if (words[i] && (!i || !words[i - 1u]) && !argv.push(&words[i])) return pid;
    }
    static constexpr const char* kDirs[] = {"/bin/", "/ext2/bin/"};
    for (const char* dir : kDirs) {
        usr::Vec<char> path;
        if (!path.append(dir, usr::cstr_len(dir)) || !path.append(d.name, name_len + 1u)) return pid;
        if (file_exists(ring, path.data()))
            return bind_and_run(ring, d, spawn_elf_daemon(ring, path.data(), d.caps, argv.data(), argv.size(), op_flags, tty));
    }
    return pid;
}

int32_t start_sshd(abi::IoRing& ring, bool ext2_is_root) {
    usr::Vec<char> cmdline;
    (void)usr::read_cmdline(ring, cmdline);

    char port[16] = "22";
    char pass[64] = "test";
    bool force_login = false;
    bool disabled = false;
    if (!cmdline.empty()) {
        if (usr::cmdline_has_token(cmdline.data(), "sshd.disable")) disabled = true;
        if (usr::cmdline_has_token(cmdline.data(), "sshd.login")) force_login = true;
        auto copy_opt = [&](const char* key, char* dst, size_t cap) {
            const char* v = nullptr;
            size_t vlen = 0;
            if (!usr::cmdline_value(cmdline.data(), key, v, vlen) || vlen == 0) return false;
            const size_t take = vlen + 1u < cap ? vlen : cap - 1u;
            for (size_t k = 0; k < take; ++k) dst[k] = v[k];
            dst[take] = '\0';
            return true;
        };
        (void)copy_opt("sshd.port=", port, sizeof(port));
        if (!copy_opt("sshd.password=", pass, sizeof(pass))) {
            (void)copy_opt("rshd.password=", pass, sizeof(pass));
        }
        volatile char* vp = cmdline.data();
        for (size_t k = 0; k < cmdline.size(); ++k) vp[k] = '\0';
    }
    if (disabled) return -1;

    const char* bin = file_exists(ring, "/bin/sshd") ? "/bin/sshd"
                    : file_exists(ring, "/ext2/bin/sshd") ? "/ext2/bin/sshd" : nullptr;
    if (!bin) return -1;

    const char* host_key = ext2_is_root ? "/etc/ssh/ssh_host_ecdsa_key" : "/ext2/etc/ssh/ssh_host_ecdsa_key";
    const char* auth_keys = file_exists(ring, "/etc/ssh/authorized_keys") ? "/etc/ssh/authorized_keys"
                          : file_exists(ring, "/ext2/etc/ssh/authorized_keys") ? "/ext2/etc/ssh/authorized_keys"
                          : nullptr;
    const bool use_sys_auth = force_login || file_exists(ring, "/etc/shadow") || file_exists(ring, "/ext2/etc/shadow");

    const char* argv[12]{};
    size_t argc = 0;
    argv[argc++] = "sshd";
    argv[argc++] = "-p";
    argv[argc++] = port;
    argv[argc++] = "-h";
    argv[argc++] = host_key;
    if (auth_keys) {
        argv[argc++] = "-k";
        argv[argc++] = auth_keys;
    }
    if (use_sys_auth) {
        argv[argc++] = "-A";
    } else {
        argv[argc++] = "-u";
        argv[argc++] = "root";
        argv[argc++] = "-w";
        argv[argc++] = pass;
    }
    const int32_t pid = spawn_elf_daemon(ring, bin, abi::kCapSuper | abi::kCapHwCtl | abi::kCapSpawn | abi::kCapBind, argv, argc);
    for (size_t k = 0; k < sizeof(pass); ++k) pass[k] = '\0';
    return pid;
}

// Length of a word of the kernel command line
size_t word_len(const char* s) {
    size_t n = 0;
    while (s && s[n] && s[n] != ' ' && s[n] != '\n') ++n;
    return n;
}

// "dev=<volume> at=<directory> [rw] [root]" for a file system service
struct VolumeArgs {
    void set(const char* dev, size_t dev_len, const char* at, const char* options) {
        (void)text.fmt("dev=%.*s at=%s%s", static_cast<int>(dev_len), dev, at, options);
        (void)text.push('\0');
    }
    usr::Vec<char> text;
};

struct MountedVolume {
    const char* service;
    int32_t pid;
    char at[64];
    int32_t loop_num = -1;
    uint64_t loop_id = 0;
};

int32_t write_loop_ctl(abi::IoRing& ring, const char* cmd, size_t len) {
    const int32_t fd = open_retry(ring, "/dev/loop.ctl", abi::kOpenWrite, 4);
    if (fd < 0) return fd;
    int32_t r = abi::kErrNoMem;
    const int32_t sid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096u, 0, 51));
    if (sid > 0 && len <= 4096u) {
        const uintptr_t va = usr::shm_map(ring, static_cast<uint32_t>(sid), 4096u);
        if (va) {
            __builtin_memcpy(reinterpret_cast<void*>(va), cmd, len);
            abi::Sqe q = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), 0, static_cast<uint32_t>(len), 0, 52);
            q.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
            q.aux[0] = static_cast<uint32_t>(sid);
            r = usr::call_service(ring, q);
            (void)usr::shm_unmap(ring, static_cast<uint32_t>(sid));
        }
    }
    usr::close(ring, fd);
    if (r < 0) return r;
    return static_cast<size_t>(r) == len ? abi::kErrOk : abi::kErrIo;
}

// Keep the record after the filesystem exits until its loop claim is released.
// A retry must not detach a new mapping that has since reused the slot.
int32_t release_volume(abi::IoRing& ring, usr::Vec<MountedVolume>& volumes, size_t i) {
    auto& v = volumes[i];
    v.pid = 0;
    if (v.loop_num >= 0) {
        char cmd[64];
        const size_t len = usr::fmt_buf(cmd, "detach_owned %u %llu", static_cast<unsigned>(v.loop_num),
                                        static_cast<unsigned long long>(v.loop_id));
        const int32_t r = write_loop_ctl(ring, cmd, len);
        if (r < 0 && r != abi::kErrNoEnt) return r;
    }
    volumes[i] = volumes.back();
    volumes.pop();
    return abi::kErrOk;
}

int32_t attach_loop_file(abi::IoRing& ring, const char* path, bool rw, uint64_t offset,
                         char (&dev_out)[usr::kDevicePath], MountedVolume& v) {
    // Ensure loop-srv is ready (spawn lazily if not running yet).
    if (!file_exists(ring, "/dev/loop.ctl")) {
        const int32_t lpid = spawn_with_caps(ring, "loop-srv", abi::kCapServer, abi::kSpawnServer);
        if (lpid >= 0) wait_for_service(ring, "/dev/loop.ctl", lpid);
    }
    static uint64_t next_id = 0; // Only the control worker allocates volumes.
    v.loop_id = ++next_id;
    usr::Vec<char> cmd;
    for (unsigned num = 0; num < 32u; ++num) {
        cmd.clear();
        if (!cmd.fmt("attach_owned %u %llu %s %llu %s", num, static_cast<unsigned long long>(v.loop_id), rw ? "rw" : "ro",
                     static_cast<unsigned long long>(offset), path))
            return abi::kErrNoMem;
        const int32_t r = write_loop_ctl(ring, cmd.data(), cmd.size());
        if (r == abi::kErrBusy) continue;
        if (r == abi::kErrWouldBlock) return abi::kErrBusy;
        if (r < 0) return r;
        (void)usr::fmt_buf(dev_out, "/dev/loop%u", num);
        v.loop_num = static_cast<int32_t>(num);
        return abi::kErrOk;
    }
    return abi::kErrBusy;
}

// A posted command has no waiting client, but it has the same work budget.
struct Request {
    uint32_t id;
    uint64_t deadline;
    bool active(abi::IoRing& ring) const {
        if (usr::clock_us(ring) >= deadline) return false;
        if (!id) return true;
        auto q = usr::make_sqe(abi::OpCode::kIpcReply, id, 0, 0, 0, 0);
        q.aux[0] = abi::kReplyQuery;
        return usr::ring_call(ring, q) == 1;
    }
};

// "mount [-t <type>] [-o <opts>] <volume|file> <directory> [-t <type>] [-o <opts>] [rw|ro]":
// the first service that knows the format keeps running; regular files auto-attach via loop-srv.
int32_t mount_volume(const Request& req, abi::IoRing& ring, usr::Vec<MountedVolume>& volumes, char* cmd) {
    char* tokens[8]{};
    size_t ntok = 0;
    while (*cmd && ntok < 8u) {
        while (*cmd == ' ' || *cmd == '\n' || *cmd == '\r') *cmd++ = 0;
        if (*cmd) tokens[ntok++] = cmd;
        while (*cmd && *cmd != ' ' && *cmd != '\n' && *cmd != '\r') ++cmd;
    }
    const char* fs_type = nullptr;
    const char* dev_arg = nullptr;
    const char* mnt_arg = nullptr;
    const char* subvol_arg = nullptr;
    size_t subvol_len = 0;
    const char* subvolid_arg = nullptr;
    size_t subvolid_len = 0;
    bool rw = false;
    bool want_loop = false;
    uint64_t loop_offset = 0;
    for (size_t i = 0; i < ntok; ++i) {
        if (str_eq(tokens[i], "-t") && i + 1u < ntok) {
            fs_type = tokens[++i];
            if (str_eq(fs_type, "auto")) fs_type = nullptr;
        } else if (str_eq(tokens[i], "-o") && i + 1u < ntok) {
            const char* opts = tokens[++i];
            for (const char* p = opts; *p;) {
                const char* q = p;
                while (*q && *q != ',') ++q;
                const size_t olen = static_cast<size_t>(q - p);
                if (olen == 4u && __builtin_memcmp(p, "loop", 4u) == 0) want_loop = true;
                else if (olen > 7u && __builtin_memcmp(p, "offset=", 7u) == 0) {
                    uint64_t v = 0;
                    for (size_t k = 7u; k < olen; ++k) {
                        if (p[k] < '0' || p[k] > '9') return abi::kErrInval;
                        v = v * 10u + static_cast<uint64_t>(p[k] - '0');
                    }
                    want_loop = true;
                    loop_offset = v;
                }
                else if (olen == 2u && __builtin_memcmp(p, "rw", 2u) == 0) rw = true;
                else if (olen == 2u && __builtin_memcmp(p, "ro", 2u) == 0) rw = false;
                else if (olen > 7u && __builtin_memcmp(p, "subvol=", 7u) == 0) {
                    subvol_arg = p + 7;
                    subvol_len = olen - 7u;
                }
                else if (olen > 9u && __builtin_memcmp(p, "subvolid=", 9u) == 0) {
                    for (size_t k = 9u; k < olen; ++k) {
                        if (p[k] < '0' || p[k] > '9') return abi::kErrInval;
                    }
                    subvolid_arg = p + 9;
                    subvolid_len = olen - 9u;
                }
                p = *q ? q + 1 : q;
            }
        } else if (str_eq(tokens[i], "rw")) {
            rw = true;
        } else if (str_eq(tokens[i], "ro")) {
            rw = false;
        } else if (!dev_arg) {
            dev_arg = tokens[i];
        } else if (!mnt_arg) {
            mnt_arg = tokens[i];
        } else {
            return abi::kErrInval;
        }
    }
    if (!dev_arg || !mnt_arg || mnt_arg[0] != '/' || usr::cstr_len(mnt_arg) >= sizeof(MountedVolume::at)) return abi::kErrInval;
    if ((subvol_arg || subvolid_arg) && fs_type && !str_eq(fs_type, "btrfs")) return abi::kErrInval;
    if ((subvol_arg || subvolid_arg) && !fs_type) fs_type = "btrfs";
    char dev[usr::kDevicePath]{};
    usr::Vec<char> mounts;
    if (!usr::read_all(ring, "/proc/mounts", mounts)) return abi::kErrIo;
    if (usr::volume::served(mounts.data(), mnt_arg)) return abi::kErrBusy;
    for (size_t i = volumes.size(); i-- > 0;) {
        if (!str_eq(volumes[i].at, mnt_arg)) continue;
        if (volumes[i].pid > 0 &&
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(volumes[i].pid), 0, 0, abi::kWaitNoHang, 36)) == abi::kErrAgain) {
            return abi::kErrBusy;
        }
        const int32_t r = release_volume(ring, volumes, i);
        if (r < 0) return r;
    }
    if (!volumes.reserve(volumes.size() + 1)) return abi::kErrNoMem;
    MountedVolume v{"loop-srv", 0, {}};
    __builtin_memcpy(v.at, mnt_arg, usr::cstr_len(mnt_arg));
    const bool is_dev_spec = starts_with(dev_arg, "/dev/") || starts_with(dev_arg, "UUID=") ||
                             starts_with(dev_arg, "LABEL=") || starts_with(dev_arg, "PARTUUID=");
    if (want_loop || (!is_dev_spec && dev_arg[0] == '/')) {
        abi::StatInfo st{};
        abi::Sqe ssq = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(dev_arg),
                                     static_cast<uint32_t>(usr::cstr_len(dev_arg)), 0, 53);
        ssq.aux[0] = reinterpret_cast<uintptr_t>(&st);
        const int32_t sr = ring_call_retry(ring, ssq);
        if (sr < 0) return sr;
        if (st.kind != 1) return abi::kErrInval;
        const int32_t lr = attach_loop_file(ring, dev_arg, rw, loop_offset, dev, v);
        if (lr < 0) return lr;
    } else if (!usr::find_volume(ring, dev_arg, dev)) {
        return abi::kErrNoEnt;
    }
    auto failed = [&](int32_t error) {
        if (v.loop_num < 0) return error;
        (void)volumes.push(v); // reserved before attaching
        const int32_t r = release_volume(ring, volumes, volumes.size() - 1);
        return r < 0 ? r : error;
    };
    VolumeArgs args;
    const bool explicit_cdda = fs_type && str_eq(fs_type, "cdda");
    usr::Vec<char> opts_buf;
    if ((rw || explicit_cdda) && !opts_buf.append(" rw", 3)) return failed(abi::kErrNoMem);
    if (subvol_arg && (!opts_buf.append(" subvol=", 8) || !opts_buf.append(subvol_arg, subvol_len))) return failed(abi::kErrNoMem);
    if (subvolid_arg && (!opts_buf.append(" subvolid=", 10) || !opts_buf.append(subvolid_arg, subvolid_len))) return failed(abi::kErrNoMem);
    if (!opts_buf.push('\0')) return failed(abi::kErrNoMem);
    args.set(dev, usr::cstr_len(dev), mnt_arg, opts_buf.data());
    static constexpr const char* kServices[] = {
        "ext2-srv", "fat-srv", "btrfs-srv", "reiserfs-srv", "udf-srv", "squashfs-srv", "iso9660-srv", "hfs-srv", "cdda-srv",
    };
    if (args.text.failed()) return failed(abi::kErrNoMem);
    for (const char* name : kServices) {
        if (fs_type) {
            // Match "-t <type>" against "<type>-srv".
            const size_t tlen = usr::cstr_len(fs_type);
            if (usr::cstr_len(name) != tlen + 4u || __builtin_memcmp(name, fs_type, tlen) != 0) continue;
        }
        if (!req.active(ring)) return failed(abi::kErrTimedOut);
        const int32_t pid = spawn_with_caps(ring, name, abi::kCapServer, abi::kSpawnServer, args.text.data());
        if (pid < 0) continue;
        for (;;) {
            if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, abi::kWaitNoHang, 36)) != abi::kErrAgain) break;
            if (usr::read_all(ring, "/proc/mounts", mounts) && usr::volume::served(mounts.data(), mnt_arg)) {
                v.service = name;
                v.pid = pid;
                (void)volumes.push(v);
                return abi::kErrOk;
            }
            if (!req.active(ring)) {
                if (!stop_service(ring, name, pid)) {
                    v.service = name;
                    v.pid = pid;
                    (void)volumes.push(v);
                    return abi::kErrBusy;
                }
                return failed(abi::kErrTimedOut);
            }
            sleep_ms(ring, 10);
        }
    }
    return failed(abi::kErrInval);
}

// Services that write have to store what they hold first, and stay while files are open.
int32_t unmount_volume(const Request& req, abi::IoRing& ring, usr::Vec<MountedVolume>& volumes, const char* at) {
    size_t i = 0;
    while (i < volumes.size() && !str_eq(volumes[i].at, at)) ++i;
    if (i == volumes.size()) return abi::kErrNoEnt;
    const MountedVolume v = volumes[i];
    if (!v.pid) return release_volume(ring, volumes, i);
    if (str_eq(v.service, "ext2-srv") || str_eq(v.service, "fat-srv") || str_eq(v.service, "btrfs-srv") || str_eq(v.service, "reiserfs-srv")) {
        char ctl[sizeof(v.at) + 8]{};
        (void)usr::append_str(ctl, usr::append_str(ctl, 0, at), "/.ctl");
        const int32_t fd = usr::p9_open(ring, ctl, abi::kOpenWrite);
        if (fd < 0) return fd;
        abi::Sqe q = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>("unmount"), 7, 0, 37);
        q.flags = abi::kSqeFlagWaitReply;
        const int32_t r = req.active(ring) ? usr::call_service(ring, q) : static_cast<int32_t>(abi::kErrTimedOut);
        usr::close(ring, fd);
        if (r < 0) return r;
        // The service replies just before exit. Wait for it to release the device claim before detaching any loop.
        if (r != static_cast<int32_t>(q.len)) return abi::kErrIo;
        if (v.pid > 0) {
            const int32_t wr = ring_call_retry(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(v.pid), 0, 0, 0, 38));
            if (wr != 0 && wr != abi::kErrInval) return abi::kErrIo;
        }
    } else if (!stop_service(ring, v.service, v.pid)) {
        return abi::kErrBusy;
    }
    return release_volume(ring, volumes, i);
}

// The main loop remains the only receiver. The worker does the potentially
// blocking disk reads, including for kexec. Only task zero can stage the jump.
int32_t read_image(abi::IoRing& ring, const Request& req, const char* path, Image& image, bool kernel) {
    if (*path != '/' || str_eq(path, "/proc/svc")) return abi::kErrInval;
    abi::StatInfo st{};
    auto stat = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path), usr::cstr_len(path), 0, 38);
    stat.aux[0] = reinterpret_cast<uintptr_t>(&st);
    int32_t rc = ring_call_retry(ring, stat);
    if (rc < 0) return rc;
    if (st.kind != 1 || st.size < 52u) return abi::kErrInval;
    if (st.size > 128u * 1024u * 1024u) return abi::kErrTooBig;
    image.size = static_cast<uint32_t>(st.size);
    auto map = usr::make_sqe(abi::OpCode::kMap, 0, 0, (image.size + 4095u) & ~4095u,
                             abi::kProtRead | abi::kProtWrite | (kernel ? 0u : abi::kMapLazy), 39);
    map.aux[0] = reinterpret_cast<uintptr_t>(&image.va);
    rc = usr::ring_call(ring, map);
    if (rc < 0) return rc;
    const int32_t fd = open_retry(ring, path, abi::kOpenRead);
    if (fd < 0) return fd;
    usr::SharedPage page(ring);
    for (uint32_t off = 0; off < image.size;) {
        if (!req.active(ring)) {
            rc = abi::kErrTimedOut;
            break;
        }
        const int32_t n = page.read(fd, off, true, image.size - off);
        if (n <= 0 || static_cast<uint32_t>(n) > image.size - off || n > static_cast<int32_t>(page.kBytes)) {
            rc = n < 0 ? n : static_cast<int32_t>(abi::kErrIo);
            break;
        }
        __builtin_memcpy(reinterpret_cast<void*>(image.va + off), page.data(), static_cast<size_t>(n));
        off += static_cast<uint32_t>(n);
    }
    usr::close(ring, fd);
    if (!rc && !kernel && __builtin_memcmp(reinterpret_cast<const void*>(image.va), "\177ELF", 4)) return abi::kErrInval;
    return rc;
}

int32_t from_image(abi::IoRing& ring, const ManagedSvc& s, const Image& image, uint32_t flags) {
    auto sp = usr::make_sqe(abi::OpCode::kSpawn, s.caps, image.va, image.size, abi::kSpawnElfBuf | flags, 30);
    const char* args = s.args ? s.args : s.name;
    sp.aux[0] = reinterpret_cast<uintptr_t>(args);
    sp.aux[1] = usr::cstr_len(args);
    return usr::ring_call(ring, sp);
}

int32_t launch(abi::IoRing& ring, const ManagedSvc& s) {
    const uint32_t flags = s.server ? abi::kSpawnServer : 0u;
    if (s.image) return bind_and_run(ring, s, from_image(ring, s, *s.image, spawn_flags(s, flags)));
    return spawn_daemon(ring, s, flags);
}

#if defined(__i386__) || defined(__x86_64__) || defined(__aarch64__)
int32_t sync_control(abi::IoRing& ring, const char* path, bool unmount = false) {
    const int32_t fd = open_retry(ring, path, abi::kOpenWrite);
    if (fd < 0) return !unmount && fd == abi::kErrNoEnt ? abi::kErrOk : fd;
    const char* cmd = unmount ? "unmount" : "sync";
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(cmd),
                                static_cast<uint32_t>(usr::cstr_len(cmd)), 0, 42);
    wr.flags = abi::kSqeFlagWaitReply;
    const int32_t rc = ring_call_retry(ring, wr);
    usr::close(ring, fd);
    if (rc < 0) return rc;
    return rc == static_cast<int32_t>(wr.len) ? abi::kErrOk : abi::kErrIo;
}

int32_t kexec(abi::IoRing& ring, Image*& image, ManagedSvc* svcs, ManagedSvc* daemons, usr::Vec<GpuInstance>& gpus,
              usr::Vec<MountedVolume>& volumes) {
    if (!volumes.empty()) {
        usr::KlogLine(ring).s("[init] kexec: unmount ").s(volumes[volumes.size() - 1].at).s(" first");
        return abi::kErrBusy;
    }
    int32_t rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKexec, 0, image->va, image->size, abi::kKexecStage, 40));
    image->drop(ring);
    image = nullptr;
    if (rc != 0) return rc;
    usr::KlogLine(ring).s("[init] kexec: image staged");
    uint32_t first = 0;
    abi::Sqe affinity = usr::make_sqe(abi::OpCode::kSetAffinity, 0, reinterpret_cast<uintptr_t>(&first),
                                      sizeof(first), abi::kAffinityGet, 43);
    const int32_t bytes = usr::ring_call(ring, affinity);
    usr::Vec<uint32_t> saved;
    if (bytes <= 0 || !saved.resize(static_cast<size_t>(bytes) / 4)) rc = abi::kErrNoMem;
    if (!rc) {
        affinity.addr = reinterpret_cast<uintptr_t>(saved.data());
        affinity.len = static_cast<uint32_t>(bytes);
        if (usr::ring_call(ring, affinity) != bytes) rc = abi::kErrInval;
    }
    if (!rc) rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, 0, 0, 1, 44));
    const bool pinned = !rc;
    if (!rc) rc = sync_control(ring, "/fat/.ctl");
    ManagedSvc& root = daemons[kDaemonExt2];
    // A disk-backed root must have no clients left. Its server flushes and exits atomically.
    if (!rc) rc = sync_control(ring, root.args ? "/.ctl" : "/ext2/.ctl", root.args != nullptr);
    const bool restore_root = !rc && root.args;
    if (restore_root) {
        rc = ring_call_retry(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(root.pid), 0, 0, 0, 49));
        root.pid = -1;
    }
    if (!rc) rc = sync_control(ring, "/dev/blk0.ctl");

    // The control thread is idle. No restart or service command runs between these stops and the jump.
    // Stop USB after its clients and start it first if the kernel refuses the handoff.
    usr::Vec<ManagedSvc*> devices, stopped;
    for (GpuInstance& g : gpus) (void)devices.push(&g.svc);
    ManagedSvc* const fixed[] = {&daemons[kDaemonGpu], &daemons[kDaemonSnd], &daemons[kDaemonHid], &daemons[kDaemonBt], &svcs[1], &svcs[2], &daemons[kDaemonUsb]};
    (void)devices.append(fixed, sizeof(fixed) / sizeof(*fixed));
    if (devices.failed() || !stopped.reserve(devices.size())) rc = abi::kErrNoMem;
    for (ManagedSvc* s : devices) {
        if (rc) break;
        if (s->pid <= 0 || find_live_pid(ring, s->name, s->pid) != s->pid) continue;
        usr::still_working(ring);
        const auto id = static_cast<uint32_t>(s->pid);
        rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, id, 0, 0, abi::kSigTerm, 45));
        if (rc < 0) break;
        rc = abi::kErrTimedOut;
        for (uint32_t ms = 0; ms < 5000u; ms += 10u) {
            const int32_t status = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, id, 0, 0, abi::kWaitNoHang, 46));
            if (status == abi::kErrAgain) {
                sleep_ms(ring, 10);
                continue;
            }
            if (status >= 0) {
                (void)stopped.push(s);
                s->pid = -1;
            }
            rc = status == 0 || (status == 128 + abi::kSigTerm && s != &svcs[1] && s != &svcs[2] && s != &daemons[kDaemonUsb])
                     ? abi::kErrOk : abi::kErrIo;
            break;
        }
        if (rc) usr::KlogLine(ring).s("[init] kexec: failed to stop ").s(s->name);
    }
    if (!rc) {
        usr::KlogLine(ring).s("[init] kexec: devices stopped");
        rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKexec, 0, 0, 0, abi::kKexecExecute, 47));
    }
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKexec, 0, 0, 0, abi::kKexecAbort, 48));
    if (pinned) {
        affinity.op_flags = abi::kAffinitySet;
        usr::ring_call(ring, affinity);
    }
    for (size_t count = stopped.size(); count;) {
        ManagedSvc* s = stopped[--count];
        s->pid = launch(ring, *s);
        if (s == &svcs[1] && s->pid >= 0) wait_for_service(ring, "/dev/blk0.ctl", s->pid);
    }
    if (restore_root) {
        root.pid = spawn_with_caps(ring, root.name, root.caps, abi::kSpawnServer, root.args);
        if (root.pid >= 0) wait_for_service(ring, "/.ctl", root.pid);
    }
    return rc;
}
#endif

// Attempt early ACPI S4 resume from `resume=<dev>` before mounting any disk filesystems.
void try_s4_resume(abi::IoRing& ring, const char* spec, size_t len, int32_t blk_pid) {
    if (!spec || len == 0 || len >= 64u) return;
    char dev[64];
    __builtin_memcpy(dev, spec, len);
    dev[len] = '\0';
    // Wait up to ~3 s for blk-srv (and usb-srv if present) to register the target block device.
    for (unsigned attempt = 0; attempt < 150u; ++attempt) {
        const int32_t fd = open_retry(ring, dev, abi::kOpenRead, 4);
        if (fd >= 0) {
            usr::close(ring, fd);
            break;
        }
        if (blk_pid > 0 && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(blk_pid),
                                                              0, 0, abi::kWaitNoHang | abi::kWaitPeek, 36)) != abi::kErrAgain) {
            return;
        }
        sleep_ms(ring, 20);
    }
    const int32_t pfd = usr::p9_open(ring, "/dev/power", abi::kOpenWrite);
    if (pfd < 0) return;
    char cmd[80];
    const size_t n = usr::fmt_append(cmd, 0, "resume %s", dev);
    usr::KlogLine(ring).s("[init] checking S4 resume image on ").s(dev);
    const abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(pfd),
                                      reinterpret_cast<uintptr_t>(cmd), static_cast<uint32_t>(n), 0, 50);
    int32_t r = abi::kErrAgain;
    while (r == abi::kErrAgain) r = usr::ring_call(ring, wr);
    usr::close(ring, pfd);
    if (r < 0 && r != abi::kErrNoEnt) {
        usr::KlogLine(ring).s("[init] S4 resume from ").s(dev).s(" failed (").s("-").u(static_cast<uint32_t>(-r)).s(")");
    }
}

void started(abi::IoRing& ring, ManagedSvc& s) {
    s.started_us = usr::clock_us(ring);
    s.crash_count = 0;
    s.retry_us = s.stopping_us = 0;
    s.completed = false;
    s.last_error = 0;
    s.wanted = s.ready = s.pid > 0;
}

void retry(abi::IoRing& ring, ManagedSvc& s, int32_t error) {
    s.pid = -1;
    s.ready = false;
    s.last_error = error;
    s.retry_us = 0;
    if (!s.restart) return;
    if (error == abi::kErrNoEnt && !s.last_pid) { // one that ran may be on a disk that comes back
        usr::KlogLine(ring).s("[init] ").s(s.name).s(" is not in this kernel image");
        return;
    }
    if (++s.crash_count > kMaxCrashRestarts) {
        usr::KlogLine(ring).s("[init] ").s(s.name).s(" ended ").u(s.crash_count).s(" times, not started again");
        return;
    }
    const uint32_t ms = 50u << (s.crash_count - 1);
    s.retry_us = usr::clock_us(ring) + 1000u * ms;
    usr::KlogLine(ring).s("[init] ").s(s.name).s(" failed (").s(error < 0 ? "-" : "")
        .u(error < 0 ? -error : error).s("), retry in ").u(ms).s(" ms");
}

// A registered name only counts if this PID owns it. Never open the
// endpoint to probe it: opening can block or acquire a device exclusively.
int32_t readiness(abi::IoRing& ring, const ManagedSvc& s, int32_t pid, uint64_t age) {
    uint32_t flags = 0;
    const auto probe = usr::make_sqe(abi::OpCode::kWait, pid, reinterpret_cast<uintptr_t>(s.endpoint),
        s.endpoint ? usr::cstr_len(s.endpoint) : 0, abi::kWaitNoHang | abi::kWaitPeek, 37);
    const int32_t rc = usr::ring_call_cqe(ring, probe, &flags);
    if (rc != abi::kErrAgain) return abi::kErrIo;
    if (s.endpoint ? (flags & abi::kCqeFlagServing) != 0 : age >= 100000) return 0;
    return age >= 10000000 ? abi::kErrTimedOut : abi::kErrAgain;
}

int32_t await_ready(abi::IoRing& ring, const Request& req, const ManagedSvc& s, int32_t pid) {
    const uint64_t start = usr::clock_us(ring);
    while (req.active(ring)) {
        const int32_t rc = readiness(ring, s, pid, usr::clock_us(ring) - start);
        if (rc != abi::kErrAgain) return rc;
        sleep_ms(ring, 10);
    }
    return abi::kErrTimedOut;
}

int32_t activate(abi::IoRing& ring, const Request& req, ManagedSvc& s, int32_t pid) {
    if (!req.active(ring)) return abi::kErrTimedOut;
    if (s.pci) {
        const int32_t rc = usr::pci_bind(ring, s.pci, s.name, static_cast<uint32_t>(pid));
        if (rc < 0) return rc;
    }
    if (!req.active(ring)) return abi::kErrTimedOut;
    const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, pid, 0, 0, abi::kSigCont, 36));
    if (r < 0) return r;
    return await_ready(ring, req, s, pid);
}

enum class Action { Start, Stop, Restart, Read, Replace, Mount, Unmount, Kernel };

// Only one mutating command at a time. During Read the supervisor still
// owns every service. During Replace it lends the worker just the targets.
// The worker never receives IPC or holds the supervisor's ring or a heap lock
// while waiting for a device.
struct Control {
    uint32_t state = 0;
    static constexpr uint32_t Idle = 0, Running = 1, Done = 2;
    Action action{};
    Request request{};
    uint32_t bytes = 0;
    char argument[256]{};
    usr::Vec<ManagedSvc*> targets;
    usr::Vec<MountedVolume> volumes;
    Image* image = nullptr;
    int32_t result = 0;
    bool core_restart = false;
    bool has_root = false;
    uint32_t restarted = 0;
    int32_t provider = 0; // supervisor snapshot at dispatch, before the worker owns the target

    uint32_t status() const { return __atomic_load_n(&state, __ATOMIC_ACQUIRE); }
    bool owns(const ManagedSvc* s) const {
        if (status() == Idle || action == Action::Read) return false;
        for (auto* target : targets) if (target == s) return true;
        return false;
    }

    void submit(abi::IoRing& ring) {
        __atomic_store_n(&state, Running, __ATOMIC_RELEASE);
        usr::futex_wake(ring, &state);
    }

    static void run(uintptr_t arg) {
        Control& job = *reinterpret_cast<Control*>(arg);
        auto& ring = control_ring;
        usr::ring_init(ring);
        for (;;) {
            const auto state = job.status();
            if (state != Running) {
                usr::futex_wait(ring, &job.state, state);
                continue;
            }
            job.result = job.execute(ring);
            __atomic_store_n(&job.state, Done, __ATOMIC_RELEASE);
            usr::futex_wake(ring, &job.state);
        }
    }

    int32_t execute(abi::IoRing& ring) {
        if (!request.active(ring)) return abi::kErrTimedOut;
        if (action == Action::Mount) return mount_volume(request, ring, volumes, argument);
        if (action == Action::Unmount) return unmount_volume(request, ring, volumes, argument);
        if (action == Action::Read || action == Action::Kernel) {
            image = usr::make<Image>();
            return image ? read_image(ring, request, argument, *image, action == Action::Kernel) : static_cast<int32_t>(abi::kErrNoMem);
        }
        for (ManagedSvc* s : targets) {
            if (!request.active(ring)) return abi::kErrTimedOut;
            if (action == Action::Replace) {
                const int32_t rc = replace(ring, *s);
                if (rc < 0) return rc;
                continue;
            }
            // A core server replaced outside init (e.g. watchdogtest) may
            // have a different PID. Never match a mounted volume by name.
            if (core_restart)
                s->pid = find_live_pid(ring, s->name, s->pid);
            if (action == Action::Start && s->pid > 0) {
                auto wait = usr::make_sqe(abi::OpCode::kWait, s->pid, 0, 0, abi::kWaitNoHang, 36);
                if (usr::ring_call(ring, wait) == abi::kErrAgain) {
                    if (!s->ready && (s->restart || s->endpoint)) {
                        const int32_t rc = await_ready(ring, request, *s, s->pid);
                        if (rc < 0) return rc;
                        s->ready = true;
                    }
                    continue;
                }
                s->pid = -1;
            }
            if (s->pid > 0 && !stop_service(ring, s->name, s->pid)) return abi::kErrBusy;
            s->pid = -1;
            started(ring, *s);
            if (action == Action::Stop) continue;
            s->wanted = true;
            s->provider = provider;
            s->pid = s->ssh ? start_sshd(ring, has_root) : launch(ring, *s);
            if (s->pid < 0) {
                const int32_t rc = s->pid;
                retry(ring, *s, rc);
                return rc;
            }
            if (s->restart || s->endpoint) { // syslogd may already have completed
                const int32_t rc = await_ready(ring, request, *s, s->pid);
                if (rc < 0) {
                    s->last_error = rc;
                    if (stop_service(ring, s->name, s->pid)) s->pid = -1;
                    return rc;
                }
                s->ready = true;
            }
            if (action == Action::Restart) ++restarted, ++s->restarts;
        }
        return 0;
    }

    int32_t replace(abi::IoRing& ring, ManagedSvc& s) {
        // Let the kernel validate and allocate the whole ELF before disturbing
        // the incumbent. The stopped child cannot touch a device or publish.
        const int32_t candidate = from_image(ring, s, *image, abi::kSpawnStopped | (s.server ? abi::kSpawnServer : 0u));
        if (candidate < 0) return candidate;
        const bool restore = s.pid > 0;
        int32_t rc = abi::kErrTimedOut;
        if (request.active(ring)) {
            if (restore && !stop_service(ring, s.name, s.pid)) rc = abi::kErrBusy;
            else {
                s.pid = -1;
                rc = activate(ring, request, s, candidate);
                if (rc == 0) {
                    if (s.image) s.image->drop(ring);
                    s.image = image;
                    ++image->refs;
                    s.pid = candidate;
                    started(ring, s);
                    s.provider = provider;
                    if (restore) ++restarted, ++s.restarts;
                    return 0;
                }
            }
        }
        if (!stop_service(ring, s.name, candidate)) {
            // Never start a second driver beside a late termination.
            if (s.pid < 0) s.pid = candidate;
            return abi::kErrBusy;
        }
        if (restore && s.pid < 0) {
            s.pid = launch(ring, s);
            if (s.pid < 0) retry(ring, s, s.pid);
            else {
                ++restarted;
                ++s.restarts;
                started(ring, s);
                s.ready = false; // checked asynchronously after rollback
                s.provider = provider;
                usr::KlogLine(ring).s("[init] restored ").s(s.name).s(" after failed load");
            }
        }
        return rc;
    }
};

// The worker can change its targets while status is being formatted.
// Only the name and card are immutable for those rows.
void service_row(usr::Vec<char>& out, const ManagedSvc& s, bool changing, bool available, uint64_t now) {
    char card[32]{};
    const char* name = s.name;
    if (str_eq(name, kGpuName)) {
        usr::fmt_buf(card, "%s@%u", name, s.card);
        name = card;
    }
    if (changing) {
        out.fmt("%-15s %5s %-10s\n", name, "-", "changing");
        return;
    }
    const char* state = s.stopping_us ? "stopping" :
        s.wanted && !available ? "waiting" :
        s.pid > 0 ? (s.ready ? "running" : s.last_error == abi::kErrTimedOut ? "unready" : "starting") :
        s.retry_us ? "backoff" : s.completed ? "completed" :
        s.wanted || s.last_error ? "failed" : "stopped";
    char pid[16] = "-", error[32] = "-";
    if (s.pid > 0) usr::fmt_buf(pid, "%d", s.pid);
    if (s.crash_count > kMaxCrashRestarts) usr::fmt_buf(error, "limit(%d)", s.last_error);
    else if (s.last_error) usr::fmt_buf(error, s.last_error > 0 ? "exit=%d" : "err=%d", s.last_error);
    out.fmt("%-15s %5s %-10s %-4s %8u %3u/%u   %-11s %-10s %s %s", name, pid, state, s.wanted ? "up" : "down",
            s.restarts, s.crash_count > kMaxCrashRestarts ? kMaxCrashRestarts : s.crash_count, kMaxCrashRestarts,
            error, s.dependency ? (str_eq(s.dependency->name, kGpuName) ? "gpu-srv@0" : s.dependency->name) : "-", s.image ? "loaded" : "default",
            s.endpoint ? s.endpoint : "-");
    if (s.retry_us > now && available) out.fmt(" retry=%ums", static_cast<unsigned>((s.retry_us - now + 999) / 1000));
    out.push('\n');
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    main_ring = &ring;
    usr::ring_init(ring);

    ManagedSvc svcs[kCoreSvcs] = {
        {"cons-srv",  abi::kCapConsole | abi::kCapServer, -1, "/dev/cons"},
        {"blk-srv",   abi::kCapBlk | abi::kCapServer,     -1, "/dev/blk0.ctl"},
        {"net-srv",   abi::kCapNet | abi::kCapServer,     -1, "/dev/net"},
        {"tmpfs-srv", abi::kCapServer,                    -1},
    };
    ManagedSvc daemons[] = {
        {"syslogd",  abi::kCapBind, -1, nullptr, 0, false, false},
        {"httpd",    0, -1, nullptr, 0, true, false},
        // Login shells inherit rshd's caps, which match the console sh (#7).
        {"rshd",     abi::kCapSuper | abi::kCapHwCtl | abi::kCapSpawn | abi::kCapBind, -1},
        {"ext2-srv", abi::kCapServer, -1, nullptr, 0, false},
        // It passes kCapSuper on to the ACPI and CPU power drivers; kCapHwCtl for its SMBus scan.
        {"devmgr",   abi::kCapServer | abi::kCapSpawn | abi::kCapHwmon | abi::kCapSuper | abi::kCapHwCtl, -1, "/dev/drivers"},
        {"hid-srv",  abi::kCapConsole | abi::kCapServer, -1, "/dev/hidctl"},
        {"gpu-srv",  abi::kCapConsole | abi::kCapServer, -1, "/dev/dri/card0"},
        {"snd-srv",  abi::kCapConsole | abi::kCapServer, -1, "/dev/snd/seq"},
        {"p9-srv",   abi::kCapBlk | abi::kCapServer, -1, "/host"},
        {"nfs-srv",  abi::kCapServer, -1, "/nfs/ctl"},
        {"wm-srv",   abi::kCapConsole | abi::kCapServer, -1, "/wm"},
        {"usb-srv",  abi::kCapConsole | abi::kCapServer, -1, "/dev/usb"},
        {"acpi-srv", abi::kCapServer | abi::kCapSuper, -1, "/dev/acpi"},
        {"bt-srv",         abi::kCapConsole | abi::kCapServer, -1, "/dev/bt"},
        {"uvc-srv",        abi::kCapConsole | abi::kCapServer, -1, "/dev/video"},
        {"usb-serial-srv", abi::kCapConsole | abi::kCapServer, -1, "/dev/ttyUSBctl"},
        {"smb-srv",  abi::kCapServer, -1, "/dev/smb"},
        {"loop-srv", abi::kCapServer, -1, "/dev/loop.ctl"},
        {"zram-srv", abi::kCapServer, -1, "/dev/zram.ctl"},
    };
    static_assert(sizeof(daemons) / sizeof(daemons[0]) == kDaemonCount);

    // Parse kernel command line early so tmpfs-srv knows whether to mount at "/" or "/tmp".
    VolumeArgs root_args, nfs_args, smb_args;
    usr::Vec<char> cmdline;
    const char* root_spec = nullptr;
    size_t root_len = 0;
    const char* nfs_spec = nullptr;
    size_t nfs_len = 0;
    const char *smb_spec = nullptr, *smb_user = nullptr, *smb_pass = nullptr;
    usr::Vec<char> smb_login;
    size_t smb_len = 0;
    const char* resume_spec = nullptr;
    size_t resume_len = 0;
    bool vga_console = false;
    bool pine_graphical_opt = false;
    bool pine_audio_opt = false;
    bool login_opt = true;
    if (usr::read_all(ring, "/proc/cmdline", cmdline)) {
        for (const char* p = cmdline.data(); *p; ++p) {
            if (p != cmdline.data() && p[-1] != ' ') continue;
            if (starts_with(p, "root=")) root_spec = p + 5;
            if (starts_with(p, "nfs=")) nfs_spec = p + 4;
            if (starts_with(p, "smb=")) smb_spec = p + 4;
            if (starts_with(p, "user=")) smb_user = p + 5;
            if (starts_with(p, "pass=")) smb_pass = p + 5;
            if (starts_with(p, "resume=")) resume_spec = p + 7;
            if (starts_with(p, "console=vga") && (!p[11] || p[11] == ' ' || p[11] == '\n'))
                vga_console = true;
            if (starts_with(p, "pine.gui=1") && (!p[10] || p[10] == ' ' || p[10] == '\n'))
                pine_graphical_opt = true;
            if (starts_with(p, "pine.audio=1") && (!p[12] || p[12] == ' ' || p[12] == '\n'))
                pine_audio_opt = true;
            if (starts_with(p, "login.disable") && (!p[13] || p[13] == ' ' || p[13] == '\n'))
                login_opt = false;
        }
        root_len = word_len(root_spec), nfs_len = word_len(nfs_spec), smb_len = word_len(smb_spec), resume_len = word_len(resume_spec);
        if (smb_user) (void)smb_login.fmt(" user=%.*s", static_cast<int>(word_len(smb_user)), smb_user);
        if (smb_pass) (void)smb_login.fmt(" pass=%.*s", static_cast<int>(word_len(smb_pass)), smb_pass);
        (void)smb_login.push('\0');
    }
    // When root= is given, ext2-srv mounts at "/" and tmpfs-srv mounts at "/tmp".
    // Without root=, tmpfs-srv mounts at "/" (with /boot zero-copy bootfs, /dev, /proc, /tmp).
    svcs[3].args = root_len ? "/tmp" : (nfs_len ? "/ nfs" : "/");

#ifdef KRNL_POSIX_SHELL
    // Login and console shells inherit the system path from init.
    static constexpr char kShellEnv[] = "PATH=/bin:/ext2/bin:/boot:/nfs/" KRNL_USER_ARCH "/bin:/nfs/bin";
    const int32_t env_fd = usr::p9_open(ring, "/proc/env", abi::kOpenWrite);
    if (env_fd >= 0) {
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(env_fd),
                                                 reinterpret_cast<uintptr_t>(kShellEnv), sizeof(kShellEnv), 0, 10));
        usr::close(ring, env_fd);
    }
#endif

    // 1. Bring up core user-space servers with least-privilege capability delegation.
    svcs[0].pid = spawn_with_caps(ring, svcs[0].name, svcs[0].caps, abi::kSpawnServer);
    // Further spawn messages share the UART with the console startup banner.
    if (svcs[0].pid >= 0) wait_for_service(ring, "/dev/cons");
    // blk-srv may find flash there; devmgr starts it only later.
    static constexpr const char* kSpiBuses[] = {"adi,bfin-spi"};
    if (usr::board_has(ring, kSpiBuses)) {
        const int32_t pid = spawn_with_caps(ring, "spi-srv", abi::kCapServer, abi::kSpawnServer);
        if (pid >= 0) wait_for_service(ring, "/dev/spi/ctl", pid);
    }
    for (size_t i = 1; i < kCoreSvcs; ++i) {
        svcs[i].pid = spawn_with_caps(ring, svcs[i].name, svcs[i].caps, abi::kSpawnServer, svcs[i].args);
    }

#if defined(KRNL_GUI) || defined(KRNL_INTERACTIVE)
    // The ACPI start methods come before the drivers: they may switch devices off.
    if (file_contains(ring, "/dev/acpi", "acpi=ok")) {
        ManagedSvc& acpi = daemons[kDaemonAcpi];
        daemons[kDaemonDevmgr].pid = spawn_with_caps(ring, daemons[kDaemonDevmgr].name, daemons[kDaemonDevmgr].caps, abi::kSpawnServer);
        acpi.pid = spawn_with_caps(ring, acpi.name, acpi.caps, abi::kSpawnServer);
        if (acpi.pid >= 0) wait_for_service(ring, "/dev/acpi/devices", acpi.pid);
    }
#endif

    // blk-srv and the other class drivers are waiting for it.
    ManagedSvc& usb = daemons[kDaemonUsb];
    const bool board_usb = usr::board_has_usb(ring);
    if (board_usb || file_contains(ring, "/dev/pci", "cls=0c:03"))
        usb.pid = spawn_with_caps(ring, usb.name, usb.caps, abi::kSpawnServer);
    if (board_usb && usb.pid >= 0) {
        ManagedSvc& hid = daemons[kDaemonHid];
        hid.pid = spawn_with_caps(ring, hid.name, hid.caps, abi::kSpawnServer);
    }

    if (resume_len) try_s4_resume(ring, resume_spec, resume_len, svcs[1].pid);

    const bool pine_graphical = board_usb && pine_graphical_opt;
    const bool pine_audio = board_usb && pine_audio_opt;
    if (root_len) {
        root_args.set(root_spec, root_len, "/", " rw root");
        daemons[kDaemonExt2].args = root_args.text.data();
    }
    daemons[kDaemonExt2].pid = spawn_with_caps(ring, daemons[kDaemonExt2].name, daemons[kDaemonExt2].caps, abi::kSpawnServer, daemons[kDaemonExt2].args);
    if (nfs_len) {
        ManagedSvc& service = daemons[kDaemonNfs];
        nfs_args.set(nfs_spec, nfs_len, "/nfs", "");
        service.args = nfs_args.text.data();
        service.pid = spawn_with_caps(ring, service.name, service.caps, abi::kSpawnServer, service.args);
    }
    if (smb_len) {
        ManagedSvc& service = daemons[kDaemonSmb];
        smb_args.set(smb_spec, smb_len, "/smb", smb_login.data());
        service.args = smb_args.text.data();
        service.pid = spawn_with_caps(ring, service.name, service.caps, abi::kSpawnServer, service.args);
    }
    if (daemons[kDaemonExt2].pid >= 0) wait_for_service(ring, root_len ? "/.ctl" : "/ext2", daemons[kDaemonExt2].pid);

    // 3. Serve /proc/svc for live service inspection and supervised restarts. Early requests wait for the loop below.
    static constexpr char kSvcPath[] = "/proc/svc";
    const int32_t ep = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(kSvcPath),
                                                          sizeof(kSvcPath) - 1, abi::kServeWriteMode, 12), 0644));
    static constexpr char kStatusPath[] = "/proc/services";
    const int32_t status_ep = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
        reinterpret_cast<uintptr_t>(kStatusPath), sizeof(kStatusPath) - 1, 0, 13), 0444));
    if (ep < 0 || status_ep < 0) {
        usr::queue_exit(ring, 1);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    init::NetConf network;
    network.load(ring);
    network.apply(ring);

    // With accounts on the root volume the console asks who it is, and su gets its service.
    ManagedSvc auth{"login", abi::kCapServer | abi::kCapSuper | abi::kCapHwCtl | abi::kCapSpawn | abi::kCapBind, -1, "/dev/auth"};
    auth.args = "login -s";
    bool login = false;
    if (kPosixShell && has_password(ring)) {
        auth.pid = spawn_daemon(ring, auth, abi::kSpawnServer);
        login = login_opt;
    } else if (kPosixShell && login_opt && root_len) {
        usr::KlogLine(ring).s("[init] no account in /etc/shadow has a SHA-512 password: the console gives a shell of root");
    }

    // term passes the local console capabilities to its PTY child.
    constexpr uint32_t kConsoleCaps = abi::kCapSuper | abi::kCapHwCtl | abi::kCapSpawn | abi::kCapBind;

    // Graphical desktop/terminal boot: start the devices, then term (-> sh over PTY).
    // If no display device is available (e.g. legacy VGA text mode), fall back to sh on /dev/cons.
#ifdef KRNL_GUI
    const bool graphical = !vga_console;
#else
    const bool graphical = pine_graphical && !vga_console;
#endif
    bool terminal_started = false;
    char gpu0_args[48]{};
    usr::Vec<GpuInstance> gpus; // cards 1..
    plan_gpus(ring, daemons[kDaemonGpu], gpu0_args, gpus);
    if (graphical) {
        ManagedSvc& hid = daemons[kDaemonHid];
        ManagedSvc& gpu = daemons[kDaemonGpu];
        if (hid.pid < 0) hid.pid = spawn_with_caps(ring, hid.name, hid.caps, abi::kSpawnServer);
        gpu.pid = spawn_daemon(ring, gpu, abi::kSpawnServer);
        if (gpu.pid >= 0) wait_for_service(ring, "/dev/dri/card0", gpu.pid);
        if (!pine_graphical) {
            const int32_t dri_fd = usr::p9_open(ring, "/dev/dri/card0", abi::kOpenRead);
            if (dri_fd >= 0) {
                (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(dri_fd), 0, 0, 0, 13));
                terminal_started = spawn_with_caps(ring, "term", kConsoleCaps, 0, login ? "term --login" : nullptr) >= 0;
            }
        } else if (gpu.pid >= 0 && file_contains(ring, "/dev/fb0/ctl", "drv=boot-fb")) {
            terminal_started = spawn_with_caps(ring, "term", kConsoleCaps, 0, login ? "term --login" : nullptr) >= 0;
        } else if (gpu.pid >= 0 && stop_service(ring, gpu.name, gpu.pid)) {
            gpu.pid = -1;
        }
        for (GpuInstance& g : gpus) g.svc.pid = spawn_daemon(ring, g.svc, abi::kSpawnServer);
    }
#if defined(KRNL_INTERACTIVE) || defined(KRNL_GUI)
    if (!terminal_started && daemons[kDaemonHid].pid < 0)
        daemons[kDaemonHid].pid = spawn_with_caps(ring, daemons[kDaemonHid].name, daemons[kDaemonHid].caps, abi::kSpawnServer);
#endif
#if defined(__x86_64__) && (defined(KRNL_INTERACTIVE) || defined(KRNL_GUI))
    if (!graphical && !vga_console && !terminal_started)
        (void)spawn_with_caps(ring, "intelwm", abi::kCapSuper | abi::kCapServer, abi::kSpawnServer, "intelwm console-pm");
#endif
    // Spawn hello and the text shell; attach /dev/cons to stdio (0, 1, 2) for sh.
    if (daemons[kDaemonLoop].pid < 0) daemons[kDaemonLoop].pid = spawn_with_caps(ring, daemons[kDaemonLoop].name, daemons[kDaemonLoop].caps, abi::kSpawnServer);
    if (!terminal_started) {
        static constexpr char kHello[] = "hello";
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, abi::kCapSpawn | abi::kCapBind,
                                                 reinterpret_cast<uintptr_t>(kHello), sizeof(kHello) - 1, 0, 10));
        const int32_t cfd = usr::p9_open(ring, "/dev/cons", abi::kOpenRead | abi::kOpenWrite);
        const ManagedSvc shell{login ? "login" : "sh", kConsoleCaps, -1, nullptr, 0, false, false,
                               login ? "login -l" : nullptr};
        const int32_t pid = spawn_daemon(ring, shell, 0, cfd);
        if (pid < 0) usr::KlogLine(ring).s("[init] cannot start ").s(shell.name).s(" on the console");
        if (cfd >= 0) usr::close(ring, cfd);
    }
    // Started as a server like the other resident daemons, so it does not keep a client session alive.
    if (remote_login_configured(ring)) daemons[kDaemonRshd].pid = spawn_with_caps(ring, daemons[kDaemonRshd].name, daemons[kDaemonRshd].caps, abi::kSpawnServer);
    ManagedSvc ssh{"sshd", 0, start_sshd(ring, root_len != 0)};
    ssh.ssh = true;
#if defined(KRNL_GUI) || defined(KRNL_INTERACTIVE)
    // The first read of /dev/drivers binds the rest of the hardware (SMBus, CPU temperature sensors).
    if (daemons[kDaemonDevmgr].pid < 0) daemons[kDaemonDevmgr].pid = spawn_with_caps(ring, daemons[kDaemonDevmgr].name, daemons[kDaemonDevmgr].caps, abi::kSpawnServer);
    if (daemons[kDaemonDevmgr].pid >= 0) wait_for_service(ring, "/dev/drivers", daemons[kDaemonDevmgr].pid);
    (void)file_contains(ring, "/dev/drivers", "\n");
    if (usb.pid >= 0) {
        wait_for_service(ring, "/dev/usb/devices", usb.pid);
        if (has_usb_interface(ring, ":e001")) {
            ManagedSvc& bt = daemons[kDaemonBt];
            bt.pid = spawn_with_caps(ring, bt.name, bt.caps, abi::kSpawnServer);
        }
        if (has_usb_interface(ring, ":0e01")) {
            ManagedSvc& uvc = daemons[kDaemonUvc];
            uvc.pid = spawn_with_caps(ring, uvc.name, uvc.caps, abi::kSpawnServer);
        }
    }
#endif
    if (pine_audio
#if defined(KRNL_GUI) || defined(KRNL_INTERACTIVE)
        || file_contains(ring, "/dev/pci", "cls=04:03") || file_contains(ring, "/dev/pci", "cls=04:01") ||
        file_contains(ring, "/dev/drivers", " role=snd")
#endif
    ) daemons[kDaemonSnd].pid = spawn_with_caps(ring, daemons[kDaemonSnd].name, daemons[kDaemonSnd].caps, abi::kSpawnServer);

    uint32_t restarts = 0;
    abi::IpcMsg msg{};
    char compact[192];
    usr::Vec<char> report;
    usr::ShmVaMap shm_cache{};
    bool has_reply = false;
    uint32_t reply_req_id = 0;
    uint32_t reply_status = 0;
    uintptr_t reply_addr = 0;
    uint32_t reply_len = 0;

    Control job;
    job.has_root = root_len != 0;
    bool worker = false;
    auto for_each = [&](auto fn) {
        for (auto& s : svcs) fn(s);
        for (auto& s : daemons) fn(s);
        for (auto& g : gpus) fn(g.svc);
        fn(auth);
        fn(ssh);
    };
    svcs[3].endpoint = root_len ? "/tmp" : "/";
    daemons[kDaemonExt2].endpoint = root_len ? "/" : "/ext2";
    // Only replace clients that cannot reuse descriptors from an old server.
    // Keep mounted filesystems alive. Bluetooth can use UART without USB.
    const auto needs = [](ManagedSvc& client, ManagedSvc& server, bool reconnect) {
        client.dependency = &server;
        client.provider = server.pid;
        client.reconnect = reconnect;
    };
    needs(daemons[kDaemonHttpd], svcs[2], true);  // httpd
    needs(daemons[kDaemonRshd], svcs[2], true);   // rshd
    needs(ssh, svcs[2], true);
    needs(daemons[kDaemonNfs], svcs[2], false);   // nfs
    needs(daemons[kDaemonSmb], svcs[2], false);   // smb
    needs(daemons[kDaemonWm], daemons[kDaemonGpu], true); // wm
    needs(daemons[kDaemonUvc], usb, true); // uvc
    const auto available = [&](const ManagedSvc& s) {
        return !s.dependency || (!job.owns(s.dependency) && s.dependency->ready);
    };
    const uint64_t boot = usr::clock_us(ring);
    for_each([&](ManagedSvc& s) {
        s.started_us = boot;
        s.wanted = s.pid > 0;
    });
    for (auto& s : svcs) if (s.pid < 0) {
        s.wanted = true;
        retry(ring, s, s.pid);
    }
    const auto ended = [&](ManagedSvc& s, int32_t code, uint64_t now) {
        const int32_t old = s.pid;
        s.pid = -1;
        s.ready = false;
        s.last_pid = old;
        s.last_exit = code;
        if (s.stopping_us || (s.reconnect && s.wanted && !available(s))) {
            s.stopping_us = 0;
            s.retry_us = now;
            return;
        }
        if (code < 0) {
            usr::KlogLine(ring).s("[init] ").s(s.name).s(" #").u(old).s(" ended, another task took its exit status");
            return;
        }
        if (!s.restart) {
            s.completed = !code;
            if (!code) s.wanted = false;
            s.last_error = code;
            return;
        }
        if (now - s.started_us >= kStableUs) s.crash_count = 0;
        retry(ring, s, code);
    };
    const auto collect = [&](ManagedSvc& s, uint64_t now) {
        if (job.owns(&s) || s.pid <= 0) return;
        const int32_t w = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, s.pid, 0, 0, abi::kWaitNoHang, 33));
        if (w != abi::kErrAgain) ended(s, w, now);
        else if (!s.ready && !s.stopping_us) {
            const int32_t rc = readiness(ring, s, s.pid, now - s.started_us);
            if (!rc) s.ready = true;
            else if (rc != abi::kErrAgain) s.last_error = rc;
        }
    };
    auto recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 241);
    uint32_t swap_seen = restarts;
    uint64_t swap_until = 0;
    int32_t net_pid = svcs[2].pid;
    uint64_t next_check = 0;
    bool retry_pending = false;
    for (;;) {
        if (job.status() == Control::Done) {
            if (job.action == Action::Read && !job.result && !available(*job.targets[0]))
                job.result = abi::kErrBusy;
            if (job.action == Action::Read && !job.result) {
                if (auto* dep = job.targets[0]->dependency) job.provider = dep->pid;
                job.action = Action::Replace;
                job.submit(ring);
            } else {
                int32_t rc = job.result;
#if defined(__i386__) || defined(__x86_64__) || defined(__aarch64__)
                if (job.action == Action::Kernel && !rc)
                    rc = job.request.active(ring) ? kexec(ring, job.image, svcs, daemons, gpus, job.volumes)
                                                  : static_cast<int32_t>(abi::kErrTimedOut);
#endif
                if (job.image) job.image->drop(ring);
                job.image = nullptr;
                restarts += job.restarted;
                job.restarted = 0;
                if (rc < 0) {
                    if (job.targets.size() == 1) job.targets[0]->last_error = rc;
                    usr::KlogLine log(ring);
                    log.s("[init] ");
                    if (job.action == Action::Kernel) log.s("kexec ").s(job.argument);
                    else log.s("service command");
                    log.s(" failed (-").u(-rc).s(")");
                }
                if (job.request.id)
                    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, job.request.id, 0, 0, rc ? static_cast<uint32_t>(rc) : job.bytes, 240));
                __atomic_store_n(&job.state, Control::Idle, __ATOMIC_RELEASE);
                next_check = 0;
            }
        }
        const bool busy = job.status() != Control::Idle;
        const uint64_t now = usr::clock_us(ring);
        if (now >= next_check) {
            next_check = now + 1000u * kSuperviseMs;
            retry_pending = false;
            // During a command, wait only for known children. The worker
            // collects its own candidates and filesystem probes.
            if (!busy) {
                uint32_t code = 0;
                auto wait = usr::make_sqe(abi::OpCode::kWait, 0, 0, 0, abi::kWaitChildren | abi::kWaitNoHang, 34);
                wait.aux[0] = reinterpret_cast<uintptr_t>(&code);
                for (unsigned n = 0; n < 64; ++n) {
                    const int32_t pid = usr::ring_call(ring, wait);
                    if (pid <= 0) break;
                    for_each([&](ManagedSvc& s) { if (s.pid == pid) ended(s, static_cast<int32_t>(code), now); });
                    for (size_t i = 0; i < job.volumes.size(); ++i) {
                        if (job.volumes[i].pid != pid) continue;
                        if (release_volume(ring, job.volumes, i) < 0)
                            usr::KlogLine(ring).s("[init] retry umount ").s(job.volumes[i].at);
                        break;
                    }
                }
            }
            for_each([&](ManagedSvc& s) {
                if (job.owns(&s)) return;
                collect(s, now);
                auto check_after = [&](uint64_t when) {
                    retry_pending = true;
                    if (when < next_check) next_check = when;
                };
                if (s.pid > 0 && !s.ready && now - s.started_us < 10000000)
                    check_after(now + 50000);
                if (!available(s)) return;
                if (s.reconnect && s.wanted && s.pid > 0 && s.provider != s.dependency->pid) {
                    // The old listener cannot accept clients on the new provider.
                    // Signal it once, then wait for reaping before opening a new one.
                    if (!s.stopping_us || now - s.stopping_us >= 5000000) {
                        auto op = s.stopping_us ? abi::OpCode::kKill : abi::OpCode::kSignal;
                        usr::ring_call(ring, usr::make_sqe(op, s.pid, 0, 0, s.stopping_us ? 0u : abi::kSigTerm, 35));
                        s.stopping_us = now;
                        s.ready = false;
                    }
                    check_after(now + 50000);
                    return;
                }
                if (s.retry_us && now >= s.retry_us) {
                    s.retry_us = 0;
                    s.provider = s.dependency ? s.dependency->pid : 0;
                    s.pid = s.ssh ? start_sshd(ring, root_len != 0) : launch(ring, s);
                    if (s.pid < 0) retry(ring, s, s.pid);
                    else {
                        ++restarts;
                        ++s.restarts;
                        s.started_us = usr::clock_us(ring);
                        check_after(now + 50000);
                        usr::KlogLine log(ring);
                        log.s("[init] ").s(s.name).s(" #").u(s.last_pid).s(" ended with ").u(s.last_exit)
                            .s(", started again as #").u(s.pid);
                        if (s.crash_count) log.s(" after ").u(50u << (s.crash_count - 1))
                            .s(" ms (").u(s.crash_count).s(" of ").u(kMaxCrashRestarts).s(")");
                    }
                }
                if (s.retry_us) check_after(s.retry_us);
            });
            if (busy) usr::still_working(ring);
        }
        reattach_swap(ring, restarts, swap_seen, swap_until);
        if (!job.owns(&svcs[2])) {
            if (svcs[2].pid != net_pid) net_pid = svcs[2].pid, network.again(ring);
            network.apply(ring);
        }
        const uint64_t at = usr::clock_us(ring);
        recv.aux[1] = next_check > at ? (next_check - at + 999u) / 1000u : 1u;
        recv.op_flags = abi::kIpcRecvTimeout;
        if (busy) {
            recv.op_flags |= abi::kIpcRecvWakeFutex;
            recv.aux[2] = reinterpret_cast<uintptr_t>(&job.state);
            recv.offset = Control::Running;
        } else if (!network.waiting(ring) && !retry_pending && at >= swap_until) {
            // Detached swap can leave every client asleep waiting for a page.
            // Keep a real timer until reattachment succeeds or its budget ends.
            recv.op_flags |= abi::kIpcRecvLazy;
        }
        const int32_t r = usr::ipc_reply_and_recv(ring, recv, has_reply, reply_req_id, reply_status, reply_addr, reply_len);
        has_reply = false;
        reply_addr = 0;
        reply_len = 0;
        if (r <= 0) continue;
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            const bool detailed = (msg.reserved & 0xffffu) == static_cast<uint32_t>(status_ep);
            const uint64_t when = usr::clock_us(ring);
            // A client may have reaped a server since the last timer tick.
            if (!msg.file_offset) {
                const auto refresh = [&](ManagedSvc& s) {
                    if (job.owns(&s)) return;
                    collect(s, when);
                    if (s.retry_us || s.stopping_us) next_check = 0;
                };
                if (detailed) for_each(refresh);
                else {
                    for (auto& s : svcs) refresh(s);
                    for (size_t i = 0; i < 3; ++i) refresh(daemons[i]);
                }
            }
            const char* reply_buf = compact;
            size_t pos = 0;
            if (detailed) {
                report.clear();
                report.fmt("SERVICE           PID STATE      WANT RESTARTS RETRIES LAST        DEPENDS    IMAGE   ENDPOINT\n");
                for_each([&](ManagedSvc& s) {
                    service_row(report, s, job.owns(&s), available(s), when);
                });
                if (job.status() == Control::Idle || (job.action != Action::Mount && job.action != Action::Unmount)) {
                    for (const auto& v : job.volumes) {
                        if (!v.pid) report.fmt("loop-srv            - detaching  down        0   -     -           -          default %s\n", v.at);
                        else report.fmt("%-15s %5d running    up          0   -     -           blk-srv    default %s\n", v.service, v.pid, v.at);
                    }
                } else report.fmt("volumes               changing\n");
                if (report.failed()) {
                    report.reset();
                    has_reply = true;
                    reply_req_id = msg.req_id;
                    reply_status = abi::kErrNoMem;
                    continue;
                }
                reply_buf = report.data();
                pos = report.size();
            } else {
                for (auto& s : svcs) {
                    if (!job.owns(&s) && s.pid > 0) pos = usr::fmt_append(compact, pos, "%s:#%u ", s.name, static_cast<unsigned>(s.pid));
                }
                pos = usr::fmt_append(compact, pos, "restarts=%u", static_cast<unsigned>(restarts));
                for (size_t i = 0; i < 3; ++i) {
                    if (!job.owns(&daemons[i]) && daemons[i].pid > 0)
                        pos = usr::fmt_append(compact, pos, " %s:#%u", daemons[i].name, static_cast<unsigned>(daemons[i].pid));
                }
            }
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
                const size_t n = usr::read_window(pos, msg.file_offset, msg.len, &start);
                reply_addr = reinterpret_cast<uintptr_t>(reply_buf + start);
                reply_len = static_cast<uint32_t>(n);
                reply_status = static_cast<uint32_t>(n);
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            if (msg.client_uid != 0 || (msg.reserved & 0xffffu) != static_cast<uint32_t>(ep)) {
                if (msg.req_id != 0) {
                    has_reply = true;
                    reply_req_id = msg.req_id;
                    reply_status = static_cast<uint32_t>(abi::kErrPerm);
                }
                continue;
            }
            char cmd[256];
            size_t clen = 0;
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

            const auto dispatch = [&]() -> int32_t {
                const bool is_mount_cmd = starts_with(cmd, "mount ") || starts_with(cmd, "umount ");
                // mount/umount accept UID 0 with kCapSuper or kCapSpawn|kCapBind (for forked mount(8));
                // all other /proc/svc commands strictly require kCapSuper.
                if (is_mount_cmd ? !writer_can_mount(msg) : !writer_has_super(msg)) {
                    usr::KlogLine(ring).s("[init] /proc/svc: \"").s(cmd).s("\" of #").u(msg.client_id)
                                       .s(is_mount_cmd ? " refused, lacks mount privilege" : " refused, it has no kCapSuper");
                    return abi::kErrPerm;
                }
                if (msg.len >= sizeof(cmd) || usr::cstr_len(cmd) != clen) return abi::kErrInval;
                if (job.status() != Control::Idle) return abi::kErrBusy;
                job.targets.clear();
                job.provider = 0;
                job.core_restart = false;
                const char* arg = "";
                const char* name = nullptr;
                bool core = false;
                if (starts_with(cmd, "kill ")) {
                    for (auto& s : svcs) if (str_eq(s.name, cmd + 5) && s.pid > 0) {
                        if (&s == &svcs[3] && !root_len) return abi::kErrBusy;
                        next_check = 0;
                        return usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKill, s.pid, 0, 0, 0, 24));
                    }
                    return abi::kErrNoEnt;
                } else if (starts_with(cmd, "mount ")) {
                    job.action = Action::Mount;
                    arg = cmd + 6;
                } else if (starts_with(cmd, "umount ")) {
                    job.action = Action::Unmount;
                    arg = cmd + 7;
                } else if (starts_with(cmd, "kexec ")) {
#if defined(__i386__) || defined(__x86_64__) || defined(__aarch64__)
                    if (!job.volumes.empty()) return abi::kErrBusy;
                    job.action = Action::Kernel;
                    arg = cmd + 6;
#else
                    return abi::kErrNotImpl;
#endif
                } else if (starts_with(cmd, "load ")) {
                    char* p = cmd + 5;
                    name = p;
                    while (*p && *p != ' ') ++p;
                    if (!*p) return abi::kErrInval;
                    *p++ = 0;
                    while (*p == ' ') ++p;
                    arg = p;
                    job.action = Action::Read;
                    core = true;
                } else if (starts_with(cmd, "restart ")) {
                    name = cmd + 8;
                    job.action = Action::Restart;
                    core = true;
                } else if (starts_with(cmd, "start ")) {
                    name = cmd + 6;
                    job.action = Action::Start;
                } else if (starts_with(cmd, "stop ")) {
                    name = cmd + 5;
                    job.action = Action::Stop;
                } else return abi::kErrInval;
                if (name) {
                    named_services(name, daemons, kDaemonCount, daemons[kDaemonGpu], gpus, job.targets);
                    if (str_eq(name, "sshd") && job.action != Action::Read) (void)job.targets.push(&ssh);
                    if (core) for (auto& s : svcs) if (str_eq(s.name, name)) {
                        job.core_restart = job.action == Action::Restart;
                        (void)job.targets.push(&s);
                    }
                    if (job.targets.failed()) { job.targets.reset(); return abi::kErrNoMem; }
                    if (job.targets.empty()) return abi::kErrNoEnt;
                    // The disk root can only be released by the coordinated
                    // kexec unmount. Never signal it or a namesake on /data.
                    for (auto* s : job.targets) {
                        if (job.action != Action::Stop && s->dependency) {
                            collect(*s->dependency, usr::clock_us(ring));
                            if (!available(*s)) return abi::kErrBusy;
                            job.provider = s->dependency->pid;
                        }
                        if (s == &daemons[kDaemonExt2] && root_len && job.action != Action::Start) return abi::kErrBusy;
                        if (s == &svcs[3] && !root_len) return abi::kErrBusy;
                    }
                }
                if (!worker) {
                    const int32_t tid = usr::thread_spawn(ring, reinterpret_cast<uintptr_t>(&Control::run),
                        usr::stack_start(control_stack, sizeof(control_stack)), reinterpret_cast<uintptr_t>(&job));
                    if (tid < 0) return tid;
                    worker = true;
                }
                __builtin_memcpy(job.argument, arg, usr::cstr_len(arg) + 1);
                job.request = {(msg.reserved & abi::kIpcFlagWaitReply) ? msg.req_id : 0u, usr::clock_us(ring) + 25000000u};
                job.bytes = msg.len;
                job.submit(ring);
                next_check = 0;
                return 1; // deferred reply
            };
            const int32_t rc = dispatch();
            if (rc <= 0 && msg.req_id) {
                has_reply = true;
                reply_req_id = msg.req_id;
                reply_status = rc < 0 ? static_cast<uint32_t>(rc) : msg.len;
            }
        } else if (msg.req_id != 0) {
            has_reply = true;
            reply_req_id = msg.req_id;
            reply_status = abi::kErrOk;
        }
    }
}
