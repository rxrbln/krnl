// PID 1 system bootstrapper launching servers, filesystems, and shell
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../common/accounts.h"
#include "../common/cmdline.h"
#include "../common/klog.h"
#include "../common/pci_client.h"
#include "../common/read_all.h"
#include "../common/usb_boards.h"
#include "../common/volume.h"
#include "../common/ring_client.h"
#include "gpu_plan.h"
#include "net_conf.h"

namespace {

constexpr int kMaxRingRetries = 2000;
constexpr uint32_t kMaxCrashRestarts = 5;
constexpr uint64_t kStableUs = 60000000;    // a core service that ran this long starts its crash count anew
constexpr uint32_t kSuperviseMs = 1000; // looks at the servers at least this often while a CPU has work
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
    const char* pci = nullptr; // BB:SS.F bound to it before it runs
    uint64_t    started_us = 0; // of the last start; 0: at boot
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
    const auto wait = usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, 0, 38);
    while (usr::ring_call(ring, wait) == abi::kErrAgain) {}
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

// kWait failed: another task reaped it. Unless it still runs, the entry is dropped, so /proc/svc names no gone pid.
bool gone_elsewhere(abi::IoRing& ring, ManagedSvc& d) {
    if (find_live_pid(ring, d.name, d.pid) == d.pid) return false;
    usr::KlogLine(ring).s("[init] ").s(d.name).s(" #").u(static_cast<uint32_t>(d.pid)).s(" ended, another task took its exit status");
    d.pid = -1;
    return true;
}

void supervise_core_svcs(abi::IoRing& ring, ManagedSvc svcs[kCoreSvcs], uint32_t& restarts) {
    for (size_t i = 0; i < kCoreSvcs; ++i) {
        if (svcs[i].pid <= 0 || svcs[i].exited_clean || svcs[i].gave_up) continue;
        // Non-blocking WNOHANG poll (op_flags = 1) to check if the server has exited.
        const int32_t w = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait,
                                                             static_cast<uint32_t>(svcs[i].pid),
                                                             0, 0, 1u, 33));
        if (w == abi::kErrAgain) continue;
        if (w < 0) {
            gone_elsewhere(ring, svcs[i]);
            continue;
        }
        if (w == 0) {
            // Clean exit: do not respawn.
            svcs[i].pid = -1;
            svcs[i].exited_clean = true;
            continue;
        }
        // Non-zero exit code (crash): apply exponential backoff and cap rapid restarts; a long run forgives earlier crashes.
        const uint64_t now = usr::clock_us(ring);
        if (now - svcs[i].started_us >= kStableUs) svcs[i].crash_count = 0;
        ++svcs[i].crash_count;
        if (svcs[i].crash_count > kMaxCrashRestarts) {
            usr::KlogLine(ring).s("[init] ").s(svcs[i].name).s(" ended ").u(svcs[i].crash_count).s(" times, not started again");
            svcs[i].pid = -1;
            svcs[i].gave_up = true;
            continue;
        }
        uint32_t backoff_ms = 50u << (svcs[i].crash_count - 1u);
        if (backoff_ms > 1000u) backoff_ms = 1000u;
        sleep_ms(ring, backoff_ms);
        const int32_t old = svcs[i].pid;
        svcs[i].pid = spawn_with_caps(ring, svcs[i].name, svcs[i].caps, abi::kSpawnServer, svcs[i].args);
        svcs[i].started_us = usr::clock_us(ring);
        usr::KlogLine(ring).s("[init] ").s(svcs[i].name).s(" #").u(static_cast<uint32_t>(old)).s(" ended with ").u(static_cast<uint32_t>(w))
            .s(", started again as #").u(static_cast<uint32_t>(svcs[i].pid > 0 ? svcs[i].pid : 0)).s(" after ").u(backoff_ms)
            .s(" ms (").u(svcs[i].crash_count).s(" of ").u(kMaxCrashRestarts).s(")");
        ++restarts;
    }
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

// Respawn a crashed resident daemon (non-zero exit) with the same backoff cap as the core servers.
void supervise_daemon(abi::IoRing& ring, ManagedSvc& d, uint32_t& restarts) {
    if (d.pid <= 0) return;
    const int32_t w = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(d.pid), 0, 0, 1u, 34));
    if (w == abi::kErrAgain) return;
    if (w < 0) {
        gone_elsewhere(ring, d);
        return;
    }
    d.pid = -1;
    if (w == 0 || d.gave_up || ++d.crash_count > kMaxCrashRestarts) return;
    d.pid = spawn_daemon(ring, d, abi::kSpawnServer);
    ++restarts;
}

// Whether the writer holds kCapSuper, as the kernel stamped it when it queued the message
bool writer_has_super(const abi::IpcMsg& msg) { return (msg.client_caps & abi::kCapSuper) != 0; }

bool file_contains(abi::IoRing& ring, const char* path, const char* tag) {
    usr::Vec<char> text;
    if (!usr::read_all(ring, path, text)) return false;
    const size_t len = usr::cstr_len(tag);
    for (size_t i = 0; i + len < text.size(); ++i)
        if (__builtin_memcmp(text.data() + i, tag, len) == 0) return true;
    return false;
}

#if defined(KRNL_GUI) || defined(KRNL_INTERACTIVE)
bool has_usb_bluetooth(abi::IoRing& ring) {
    usr::Vec<char> devices;
    if (!usr::read_all(ring, "/dev/usb/devices", devices)) return false;
    const char* entry = devices.data();
    while (*entry) {
        if (starts_with(entry, " classes=")) {
            entry += sizeof(" classes=") - 1;
            for (; *entry && *entry != '\n'; ++entry) {
                if (starts_with(entry, ":e001") &&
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

// One gpu-srv per display device: card 0 has the console, the others follow in /dev/pci order
struct GpuInstance {
    ManagedSvc svc;
    char args[48];
    char pci[8];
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
        if (!more.push(g)) break;
        usr::KlogLine(ring).s("[init] gpu-srv card").u(more.size()).s(" pci=").s(bdf);
    }
    for (GpuInstance& g : more) g.svc.args = g.args, g.svc.pci = g.pci; // stable now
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

// Instances share a name: only their own task counts
int32_t live_pid(abi::IoRing& ring, const ManagedSvc& s, bool instances) {
    if (s.pid < 0) return -1;
    const int32_t pid = find_live_pid(ring, s.name, s.pid);
    return instances && str_eq(s.name, kGpuName) && pid != s.pid ? -1 : pid;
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
    if (!words.append(d.name, name_len + 1u) || (args_len && !words.append(d.args, args_len + 1u))) return pid;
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
    char cmdline[256]{};
    const int32_t cfd = usr::p9_open(ring, "/proc/cmdline", abi::kOpenRead);
    int32_t cn = 0;
    if (cfd >= 0) {
        cn = usr::p9_read(ring, cfd, cmdline, sizeof(cmdline) - 1);
        usr::close(ring, cfd);
    }

    char port[16] = "22";
    char pass[64] = "test";
    bool force_login = false;
    for (int32_t i = 0; i < cn; ++i) {
        if (i != 0 && cmdline[i - 1] != ' ') continue;
        if (starts_with(cmdline + i, "sshd.disable") &&
            (cmdline[i + 12] == '\0' || cmdline[i + 12] == ' ' || cmdline[i + 12] == '\n')) {
            for (size_t k = 0; k < sizeof(cmdline); ++k) cmdline[k] = '\0';
            return -1;
        }
        if (starts_with(cmdline + i, "sshd.login") &&
            (cmdline[i + 10] == '\0' || cmdline[i + 10] == ' ' || cmdline[i + 10] == '\n')) {
            force_login = true;
        }
        auto copy_opt = [&](const char* key, char* dst, size_t cap) {
            const size_t klen = usr::cstr_len(key);
            if (!starts_with(cmdline + i, key)) return false;
            size_t p = 0;
            for (int32_t j = i + static_cast<int32_t>(klen);
                 j < cn && cmdline[j] != ' ' && cmdline[j] != '\n' && p + 1 < cap; ++j) {
                dst[p++] = cmdline[j];
            }
            if (p > 0) dst[p] = '\0';
            return p > 0;
        };
        (void)copy_opt("sshd.port=", port, sizeof(port));
        if (!copy_opt("sshd.password=", pass, sizeof(pass))) {
            (void)copy_opt("rshd.password=", pass, sizeof(pass));
        }
    }
    for (size_t k = 0; k < sizeof(cmdline); ++k) cmdline[k] = '\0';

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
};

uint32_t loop_used_mask(abi::IoRing& ring) {
    usr::Vec<char> text;
    if (!usr::read_all(ring, "/dev/loop.ctl", text)) return 0u;
    uint32_t mask = 0u;
    for (const char* p = text.data(); *p;) {
        if (starts_with(p, "/dev/loop")) {
            uint32_t n = 0;
            const char* q = p + 9;
            if (*q >= '0' && *q <= '9') {
                while (*q >= '0' && *q <= '9' && n < 32u) n = n * 10u + static_cast<uint32_t>(*q++ - '0');
                if (n < 32u && *q == ' ') mask |= (1u << n);
            }
        }
        while (*p && *p++ != '\n') {}
    }
    return mask;
}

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
    return r;
}

void detach_loop_num(abi::IoRing& ring, int32_t loop_num) {
    if (loop_num < 0) return;
    char cmd[32]{};
    (void)usr::fmt_buf(cmd, "detach %u", static_cast<unsigned>(loop_num));
    (void)write_loop_ctl(ring, cmd, usr::cstr_len(cmd));
}

int32_t attach_loop_file(abi::IoRing& ring, const char* path, bool rw,
                         char (&dev_out)[usr::kDevicePath], int32_t& loop_num_out) {
    // Ensure loop-srv is ready (spawn lazily if not running yet).
    if (!file_exists(ring, "/dev/loop.ctl")) {
        const int32_t lpid = spawn_with_caps(ring, "loop-srv", abi::kCapServer, abi::kSpawnServer);
        if (lpid >= 0) wait_for_service(ring, "/dev/loop.ctl", lpid);
    }
    const uint32_t before = loop_used_mask(ring);
    usr::Vec<char> cmd;
    const char* pfx = rw ? "attach_rw " : "attach_ro ";
    if (!cmd.append(pfx, usr::cstr_len(pfx)) || !cmd.append(path, usr::cstr_len(path))) return abi::kErrNoMem;
    const int32_t r = write_loop_ctl(ring, cmd.data(), cmd.size());
    if (r < 0) return r;
    const uint32_t after = loop_used_mask(ring);
    const uint32_t added = after & ~before;
    if (!added) return abi::kErrIo;
    uint32_t num = 0;
    while (num < 32u && ((added >> num) & 1u) == 0u) ++num;
    (void)usr::fmt_buf(dev_out, "/dev/loop%u", num);
    loop_num_out = static_cast<int32_t>(num);
    return abi::kErrOk;
}

// "mount [-t <type>] [-o <opts>] <volume|file> <directory> [-t <type>] [-o <opts>] [rw|ro]":
// the first service that knows the format keeps running; regular files auto-attach via loop-srv.
int32_t mount_volume(abi::IoRing& ring, usr::Vec<MountedVolume>& volumes, char* cmd) {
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
    bool rw = false;
    bool want_loop = false;
    for (size_t i = 0; i < ntok; ++i) {
        if (str_eq(tokens[i], "-t") && i + 1u < ntok) {
            fs_type = tokens[++i];
        } else if (str_eq(tokens[i], "-o") && i + 1u < ntok) {
            const char* opts = tokens[++i];
            for (const char* p = opts; *p;) {
                const char* q = p;
                while (*q && *q != ',') ++q;
                const size_t olen = static_cast<size_t>(q - p);
                if (olen == 4u && __builtin_memcmp(p, "loop", 4u) == 0) want_loop = true;
                else if (olen == 2u && __builtin_memcmp(p, "rw", 2u) == 0) rw = true;
                else if (olen == 2u && __builtin_memcmp(p, "ro", 2u) == 0) rw = false;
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
    char dev[usr::kDevicePath]{};
    int32_t loop_num = -1;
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
        const int32_t lr = attach_loop_file(ring, dev_arg, rw, dev, loop_num);
        if (lr < 0) return lr;
    } else if (!usr::find_volume(ring, dev_arg, dev)) {
        return abi::kErrNoEnt;
    }
    usr::Vec<char> mounts;
    if (!usr::read_all(ring, "/proc/mounts", mounts)) {
        detach_loop_num(ring, loop_num);
        return abi::kErrIo;
    }
    if (usr::volume::served(mounts.data(), mnt_arg)) {
        detach_loop_num(ring, loop_num);
        return abi::kErrBusy;
    }
    for (size_t i = volumes.size(); i-- > 0;) { // its service has crashed
        if (!str_eq(volumes[i].at, mnt_arg)) continue;
        detach_loop_num(ring, volumes[i].loop_num);
        volumes[i] = volumes[volumes.size() - 1u];
        volumes.pop();
    }
    VolumeArgs args;
    const bool explicit_cdda = fs_type && str_eq(fs_type, "cdda");
    args.set(dev, usr::cstr_len(dev), mnt_arg, (rw || explicit_cdda) ? " rw" : "");
    static constexpr const char* kServices[] = {
        "ext2-srv", "fat-srv", "btrfs-srv", "udf-srv", "squashfs-srv", "iso9660-srv", "hfs-srv", "cdda-srv",
    };
    uint32_t ms = 0; // of all services together: init does nothing else meanwhile
    for (const char* name : kServices) {
        if (fs_type) {
            // Match "-t <type>" against "<type>-srv".
            const size_t tlen = usr::cstr_len(fs_type);
            if (usr::cstr_len(name) != tlen + 4u || __builtin_memcmp(name, fs_type, tlen) != 0) continue;
        }
        const int32_t pid = spawn_with_caps(ring, name, abi::kCapServer, abi::kSpawnServer, args.text.data());
        if (pid < 0) continue;
        for (;; ms += 10) {
            if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, abi::kWaitNoHang, 36)) != abi::kErrAgain) break;
            if (ms >= 30000u) { // a disk that does not answer must not hold up init
                (void)stop_service(ring, name, pid);
                detach_loop_num(ring, loop_num);
                return abi::kErrIo;
            }
            if (usr::read_all(ring, "/proc/mounts", mounts) && usr::volume::served(mounts.data(), mnt_arg)) {
                MountedVolume v{name, pid, {}, loop_num};
                __builtin_memcpy(v.at, mnt_arg, usr::cstr_len(mnt_arg));
                if (!volumes.push(v)) {
                    (void)stop_service(ring, name, pid);
                    detach_loop_num(ring, loop_num);
                    return abi::kErrNoMem;
                }
                return abi::kErrOk;
            }
            sleep_ms(ring, 10);
        }
    }
    detach_loop_num(ring, loop_num);
    return abi::kErrInval;
}

// Services that write have to store what they hold first, and stay while files are open.
int32_t unmount_volume(abi::IoRing& ring, usr::Vec<MountedVolume>& volumes, const char* at) {
    size_t i = 0;
    while (i < volumes.size() && !str_eq(volumes[i].at, at)) ++i;
    if (i == volumes.size()) return abi::kErrNoEnt;
    const MountedVolume v = volumes[i];
    if (str_eq(v.service, "ext2-srv") || str_eq(v.service, "fat-srv") || str_eq(v.service, "btrfs-srv")) {
        char ctl[sizeof(v.at) + 8]{};
        (void)usr::append_str(ctl, usr::append_str(ctl, 0, at), "/.ctl");
        const int32_t fd = usr::p9_open(ring, ctl, abi::kOpenWrite);
        if (fd < 0) return fd;
        abi::Sqe q = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>("unmount"), 7, 0, 37);
        q.flags = abi::kSqeFlagWaitReply;
        const int32_t r = usr::call_service(ring, q);
        usr::close(ring, fd);
        if (r < 0) return r;
        // Wait briefly for the exiting FS server to close its /dev/loopN handle before detaching.
        if (v.loop_num >= 0 && v.pid > 0) {
            for (uint32_t ms = 0; ms < 2000u; ms += 10u) {
                if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(v.pid), 0, 0, abi::kWaitNoHang, 36)) != abi::kErrAgain) break;
                sleep_ms(ring, 10);
            }
        }
    } else if (!stop_service(ring, v.service, v.pid)) {
        return abi::kErrBusy;
    }
    detach_loop_num(ring, v.loop_num);
    volumes[i] = volumes[volumes.size() - 1u];
    volumes.pop();
    return abi::kErrOk;
}

#if defined(__i386__) || defined(__x86_64__) || defined(__aarch64__)
// init owns the image so that losing the requesting terminal or NIC cannot interrupt the handoff.
int32_t stage_kernel(abi::IoRing& ring, const char* path) {
    if (*path != '/' || str_eq(path, "/proc/svc")) return abi::kErrInval;
    abi::StatInfo st{};
    abi::Sqe stat = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path),
                                  static_cast<uint32_t>(usr::cstr_len(path)), 0, 38);
    stat.aux[0] = reinterpret_cast<uintptr_t>(&st);
    int32_t rc = ring_call_retry(ring, stat);
    if (rc < 0) return rc;
    if (st.kind != 1 || !st.size) return abi::kErrInval;
    if (st.size > 128u * 1024u * 1024u) return abi::kErrTooBig;
    const uint32_t bytes = static_cast<uint32_t>(st.size);
    const uint32_t mapped = (bytes + 4095u) & ~4095u;
    uint64_t va = 0;
    abi::Sqe map = usr::make_sqe(abi::OpCode::kMap, 0, 0, mapped, abi::kProtRead | abi::kProtWrite, 39);
    map.aux[0] = reinterpret_cast<uintptr_t>(&va);
    rc = usr::ring_call(ring, map);
    if (rc < 0) return rc;
    const int32_t fd = open_retry(ring, path, abi::kOpenRead);
    if (fd < 0) rc = fd;
    else {
        usr::SharedPage page(ring);
        uint32_t off = 0;
        while (off < bytes) {
            const int32_t n = page.read(fd, off, true, bytes - off);
            if (n <= 0 || static_cast<uint32_t>(n) > bytes - off || n > static_cast<int32_t>(page.kBytes)) {
                rc = n < 0 ? n : abi::kErrIo;
                break;
            }
            __builtin_memcpy(reinterpret_cast<void*>(va + off), page.data(), static_cast<size_t>(n));
            off += static_cast<uint32_t>(n);
            if (!(off & 0xffffu)) usr::still_working(ring);
        }
        usr::close(ring, fd);
        if (off == bytes)
            rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKexec, 0, va, bytes, abi::kKexecStage, 40));
    }
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, va, mapped, 0, 41));
    return rc;
}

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

int32_t kexec(abi::IoRing& ring, const char* path, ManagedSvc* svcs, ManagedSvc* daemons, usr::Vec<GpuInstance>& gpus,
              usr::Vec<MountedVolume>& volumes) {
    if (!volumes.empty()) {
        usr::KlogLine(ring).s("[init] kexec: unmount ").s(volumes[volumes.size() - 1].at).s(" first");
        return abi::kErrBusy;
    }
    int32_t rc = stage_kernel(ring, path);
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
    ManagedSvc& root = daemons[3];
    // A disk-backed root must have no clients left. Its server flushes and exits atomically.
    if (!rc) rc = sync_control(ring, root.args ? "/.ctl" : "/ext2/.ctl", root.args != nullptr);
    const bool restore_root = !rc && root.args;
    if (restore_root) {
        rc = ring_call_retry(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(root.pid), 0, 0, 0, 49));
        root.pid = -1;
    }
    if (!rc) rc = sync_control(ring, "/dev/blk0.ctl");

    // init is single-threaded. No restart or service command runs between these stops and the jump.
    // Stop USB after its clients and start it first if the kernel refuses the handoff.
    usr::Vec<ManagedSvc*> devices, stopped;
    for (GpuInstance& g : gpus) (void)devices.push(&g.svc);
    ManagedSvc* const fixed[] = {&daemons[6], &daemons[7], &daemons[5], &daemons[13], &svcs[1], &svcs[2], &daemons[11]};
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
            rc = status == 0 || (status == 128 + abi::kSigTerm && s != &svcs[1] && s != &svcs[2] && s != &daemons[11])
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
        s->pid = spawn_with_caps(ring, s->name, s->caps, abi::kSpawnServer, s->args);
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
                                                              0, 0, abi::kWaitNoHang, 36)) != abi::kErrAgain) {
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
        {"rshd",     abi::kCapSuper | abi::kCapHwCtl | abi::kCapSpawn | abi::kCapBind, -1},
        {"ext2-srv", abi::kCapServer, -1},
        // It passes kCapSuper on to the ACPI and CPU power drivers; kCapHwCtl for its SMBus scan.
        {"devmgr",   abi::kCapServer | abi::kCapSpawn | abi::kCapHwmon | abi::kCapSuper | abi::kCapHwCtl, -1},
        {"hid-srv",  abi::kCapConsole | abi::kCapServer, -1},
        {"gpu-srv",  abi::kCapConsole | abi::kCapServer, -1},
        {"snd-srv",  abi::kCapConsole | abi::kCapServer, -1},
        {"p9-srv",   abi::kCapBlk | abi::kCapServer, -1},
        {"nfs-srv",  abi::kCapServer, -1},
        {"wm-srv",   abi::kCapConsole | abi::kCapServer, -1},
        {"usb-srv",  abi::kCapConsole | abi::kCapServer, -1},
        {"acpi-srv", abi::kCapServer | abi::kCapSuper, -1},
        {"bt-srv",   abi::kCapConsole | abi::kCapServer, -1},
        {"uvc-srv",  abi::kCapConsole | abi::kCapServer, -1},
        {"smb-srv",  abi::kCapServer, -1},
        {"loop-srv", abi::kCapServer, -1},
    };

    // Parse kernel command line early so tmpfs-srv knows whether to mount at "/" or "/tmp".
    VolumeArgs root_args, nfs_args, smb_args;
    usr::Vec<char> cmdline;
    const char* root_spec = nullptr;
    size_t root_len = 0;
    const char* nfs_spec = nullptr;
    size_t nfs_len = 0;
    const char* smb_spec = nullptr;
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
        while (root_spec && root_spec[root_len] && root_spec[root_len] != ' ' && root_spec[root_len] != '\n') ++root_len;
        while (nfs_spec && nfs_spec[nfs_len] && nfs_spec[nfs_len] != ' ' && nfs_spec[nfs_len] != '\n') ++nfs_len;
        while (smb_spec && smb_spec[smb_len] && smb_spec[smb_len] != ' ' && smb_spec[smb_len] != '\n') ++smb_len;
        while (resume_spec && resume_spec[resume_len] && resume_spec[resume_len] != ' ' && resume_spec[resume_len] != '\n') ++resume_len;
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
    for (size_t i = 1; i < kCoreSvcs; ++i) {
        svcs[i].pid = spawn_with_caps(ring, svcs[i].name, svcs[i].caps, abi::kSpawnServer, svcs[i].args);
    }

#if defined(KRNL_GUI) || defined(KRNL_INTERACTIVE)
    // The ACPI start methods come before the drivers: they may switch devices off.
    if (file_contains(ring, "/dev/acpi", "acpi=ok")) {
        ManagedSvc& acpi = daemons[12];
        daemons[4].pid = spawn_with_caps(ring, daemons[4].name, daemons[4].caps, abi::kSpawnServer);
        acpi.pid = spawn_with_caps(ring, acpi.name, acpi.caps, abi::kSpawnServer);
        if (acpi.pid >= 0) wait_for_service(ring, "/dev/acpi/devices", acpi.pid);
    }
#endif

    // blk-srv and the other class drivers are waiting for it.
    ManagedSvc& usb = daemons[11];
    const bool board_usb = usr::board_has_usb(ring);
    if (board_usb || file_contains(ring, "/dev/pci", "cls=0c:03"))
        usb.pid = spawn_with_caps(ring, usb.name, usb.caps, abi::kSpawnServer);
    if (board_usb && usb.pid >= 0) {
        ManagedSvc& hid = daemons[5];
        hid.pid = spawn_with_caps(ring, hid.name, hid.caps, abi::kSpawnServer);
    }

    if (resume_len) try_s4_resume(ring, resume_spec, resume_len, svcs[1].pid);

    const bool pine_graphical = board_usb && pine_graphical_opt;
    const bool pine_audio = board_usb && pine_audio_opt;
    if (root_len) {
        root_args.set(root_spec, root_len, "/", " rw root");
        daemons[3].args = root_args.text.data();
    }
    daemons[3].pid = spawn_with_caps(ring, daemons[3].name, daemons[3].caps, abi::kSpawnServer, daemons[3].args);
    if (nfs_len) {
        ManagedSvc& service = daemons[9];
        nfs_args.set(nfs_spec, nfs_len, "/nfs", "");
        service.args = nfs_args.text.data();
        service.pid = spawn_with_caps(ring, service.name, service.caps, abi::kSpawnServer, service.args);
    }
    if (smb_len) {
        ManagedSvc& service = daemons[15];
        smb_args.set(smb_spec, smb_len, "/smb", "");
        service.args = smb_args.text.data();
        service.pid = spawn_with_caps(ring, service.name, service.caps, abi::kSpawnServer, service.args);
    }
    if (daemons[3].pid >= 0) wait_for_service(ring, root_len ? "/.ctl" : "/ext2", daemons[3].pid);

    // 3. Serve /proc/svc for live service inspection and supervised restarts. Early requests wait for the loop below.
    static constexpr char kSvcPath[] = "/proc/svc";
    const int32_t ep = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(kSvcPath),
                                                          sizeof(kSvcPath) - 1, 0, 12), 0644));
    if (ep < 0) {
        usr::queue_exit(ring, 1);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    init::NetConf network;
    network.load(ring);
    network.apply(ring);

    // With accounts on the root volume the console asks who it is, and su gets its service.
    ManagedSvc auth{"login", abi::kCapServer | abi::kCapSuper | abi::kCapHwCtl | abi::kCapSpawn | abi::kCapBind, -1};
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
    plan_gpus(ring, daemons[6], gpu0_args, gpus);
    if (graphical) {
        ManagedSvc& hid = daemons[5];
        ManagedSvc& gpu = daemons[6];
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
    if (!terminal_started && daemons[5].pid < 0)
        daemons[5].pid = spawn_with_caps(ring, daemons[5].name, daemons[5].caps, abi::kSpawnServer);
#endif
    // Spawn hello and the text shell; attach /dev/cons to stdio (0, 1, 2) for sh.
    if (daemons[16].pid < 0) daemons[16].pid = spawn_with_caps(ring, daemons[16].name, daemons[16].caps, abi::kSpawnServer);
    if (!terminal_started) {
        static constexpr char kHello[] = "hello";
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, abi::kCapSpawn | abi::kCapBind,
                                                 reinterpret_cast<uintptr_t>(kHello), sizeof(kHello) - 1, 0, 10));
        const int32_t cfd = usr::p9_open(ring, "/dev/cons", abi::kOpenRead | abi::kOpenWrite);
        const ManagedSvc shell{login ? "login" : "sh", kConsoleCaps, -1, 0, false, false,
                               login ? "login -l" : nullptr};
        const int32_t pid = spawn_daemon(ring, shell, 0, cfd);
        if (pid < 0) usr::KlogLine(ring).s("[init] cannot start ").s(shell.name).s(" on the console");
        if (cfd >= 0) usr::close(ring, cfd);
    }
    // Started as a server like the other resident daemons, so it does not keep a client session alive.
    if (remote_login_configured(ring)) daemons[2].pid = spawn_with_caps(ring, daemons[2].name, daemons[2].caps, abi::kSpawnServer);
    (void)start_sshd(ring, root_len != 0);
#if defined(KRNL_GUI) || defined(KRNL_INTERACTIVE)
    // The first read of /dev/drivers binds the rest of the hardware (SMBus, CPU temperature sensors).
    if (daemons[4].pid < 0) daemons[4].pid = spawn_with_caps(ring, daemons[4].name, daemons[4].caps, abi::kSpawnServer);
    if (daemons[4].pid >= 0) wait_for_service(ring, "/dev/drivers", daemons[4].pid);
    (void)file_contains(ring, "/dev/drivers", "\n");
    if (usb.pid >= 0) {
        wait_for_service(ring, "/dev/usb/devices", usb.pid);
        if (has_usb_bluetooth(ring)) {
            ManagedSvc& bt = daemons[13];
            bt.pid = spawn_with_caps(ring, bt.name, bt.caps, abi::kSpawnServer);
        }
    }
#endif
    if (pine_audio
#if defined(KRNL_GUI) || defined(KRNL_INTERACTIVE)
        || file_contains(ring, "/dev/pci", "cls=04:03") || file_contains(ring, "/dev/pci", "cls=04:01") ||
        file_contains(ring, "/dev/drivers", " role=snd")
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

    // Its only endpoint; the timeout lets it see servers that ended, and wakes no idle CPU for that.
    abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg),
                                  abi::kIpcRecvTimeout | abi::kIpcRecvLazy, 241);
    recv.aux[1] = kSuperviseMs;
    uint32_t swap_seen = restarts;
    uint64_t swap_until = 0;
    int32_t net_pid = svcs[2].pid;
    for (;;) {
        reattach_swap(ring, restarts, swap_seen, swap_until);
        if (svcs[2].pid != net_pid) net_pid = svcs[2].pid, network.again(ring);
        network.apply(ring);
        recv.op_flags = abi::kIpcRecvTimeout | (network.waiting(ring) ? 0u : abi::kIpcRecvLazy);
        const int32_t r = usr::ipc_reply_and_recv(ring, recv, has_reply, reply_req_id, reply_status, reply_addr, reply_len);
        has_reply = false;
        reply_addr = 0;
        reply_len = 0;
        if (r <= 0) {
            supervise_core_svcs(ring, svcs, restarts);
            supervise_daemon(ring, daemons[2], restarts);
            supervise_daemon(ring, auth, restarts);
            supervise_daemon(ring, usb, restarts);
            supervise_daemon(ring, daemons[13], restarts);
            for (GpuInstance& g : gpus) supervise_daemon(ring, g.svc, restarts); // also reaps one without a driver
            continue;
        }

        if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            if ((read_count++ & 255u) == 0u) {
                supervise_core_svcs(ring, svcs, restarts);
            }
            supervise_daemon(ring, daemons[2], restarts);
            supervise_daemon(ring, auth, restarts);
            for (GpuInstance& g : gpus) supervise_daemon(ring, g.svc, restarts);
            size_t pos = 0;
            for (size_t i = 0; i < kCoreSvcs; ++i) {
                if (svcs[i].pid > 0) pos = usr::fmt_append(reply_buf, pos, "%s:#%u ", svcs[i].name, static_cast<unsigned>(svcs[i].pid));
            }
            pos = usr::fmt_append(reply_buf, pos, "restarts=%u", static_cast<unsigned>(restarts));
            for (size_t i = 0; i < 3; ++i) {
                if (daemons[i].pid >= 0) {
                    pos = usr::fmt_append(reply_buf, pos, " %s:#%u",
                                          daemons[i].name, static_cast<unsigned>(daemons[i].pid));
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
            const bool is_mount_cmd = starts_with(cmd, "mount ") || starts_with(cmd, "umount ");
            // mount/umount are allowed for root (uid 0 or kCapSuper); all other /proc/svc commands require kCapSuper.
            if (is_mount_cmd ? !abi::client_root(msg) : !writer_has_super(msg)) {
                usr::KlogLine(ring).s("[init] /proc/svc: \"").s(cmd).s("\" of #").u(msg.client_id)
                                   .s(is_mount_cmd ? " refused, not root" : " refused, it has no kCapSuper");
                error = abi::kErrPerm;
                failed = true;
            } else if (starts_with(cmd, "kexec ")) {
#if defined(__i386__) || defined(__x86_64__) || defined(__aarch64__)
                // Also a posted write, as of echo: its failure goes to the log only
                if (msg.len < sizeof(cmd) && usr::cstr_len(cmd) == clen) error = kexec(ring, cmd + 6, svcs, daemons, gpus, volumes);
                usr::KlogLine(ring).s("[init] ").s(cmd).s(" failed (").s(error < 0 ? "-" : "").u(static_cast<uint32_t>(error < 0 ? -error : error)).s(")");
#else
                error = abi::kErrNotImpl;
#endif
                failed = true;
            } else if (starts_with(cmd, "restart ")) {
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
                        svcs[i].pid = spawn_with_caps(ring, svcs[i].name, svcs[i].caps, abi::kSpawnServer, svcs[i].args);
                        svcs[i].started_us = usr::clock_us(ring);
                        ++restarts;
                        break;
                    }
                }
            } else if (starts_with(cmd, "start ")) {
                usr::Vec<ManagedSvc*> targets;
                named_services(cmd + 6, daemons, sizeof(daemons) / sizeof(daemons[0]), daemons[6], gpus, targets);
                for (ManagedSvc* d : targets) {
                    if (live_pid(ring, *d, !gpus.empty()) >= 0) continue;
                    if (d->pid >= 0) {
                        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(d->pid),
                                                                 0, 0, abi::kWaitNoHang, 25));
                    }
                    const uint32_t fl = ((d->caps & abi::kCapServer) != 0) ? abi::kSpawnServer : 0u;
                    d->pid = spawn_daemon(ring, *d, fl);
                    d->gave_up = false;
                }
            } else if (starts_with(cmd, "kill ")) {
                // Ends a core service as a crash would, for tests of its supervision and of its clients
                failed = true;
                for (size_t i = 0; i < kCoreSvcs; ++i) {
                    const int32_t live = str_eq(svcs[i].name, cmd + 5) ? find_live_pid(ring, svcs[i].name, svcs[i].pid) : -1;
                    if (live > 0) failed = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKill, static_cast<uint32_t>(live), 0, 0, 0, 24)) != abi::kErrOk;
                }
            } else if (starts_with(cmd, "stop ")) {
                usr::Vec<ManagedSvc*> targets;
                named_services(cmd + 5, daemons, sizeof(daemons) / sizeof(daemons[0]), daemons[6], gpus, targets);
                for (ManagedSvc* d : targets) {
                    const int32_t live = live_pid(ring, *d, !gpus.empty());
                    if (d->pid < 0) continue;
                    if (live >= 0 && !stop_service(ring, d->name, live)) failed = true, d->gave_up = true; // its late end is no crash
                    else d->pid = -1;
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
                usr::Vec<ManagedSvc*> targets;
                if (plen > 0) named_services(target, daemons, sizeof(daemons) / sizeof(daemons[0]), daemons[6], gpus, targets);
                for (size_t i = 0; plen > 0 && targets.empty() && i < kCoreSvcs; ++i) {
                    if (str_eq(svcs[i].name, target)) (void)targets.push(&svcs[i]);
                }
                if (!targets.empty()) {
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
                                failed = !ok;
                                if (!ok) targets.clear();
                                for (ManagedSvc* svc : targets) {
                                    const int32_t live = live_pid(ring, *svc, !gpus.empty());
                                    if (live >= 0 && !stop_service(ring, svc->name, live)) {
                                        failed = true;
                                        continue;
                                    }
                                    const uint32_t sfl = spawn_flags(*svc, abi::kSpawnElfBuf |
                                        (((svc->caps & abi::kCapServer) != 0) ? abi::kSpawnServer : 0u));
                                    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, svc->caps,
                                                                reinterpret_cast<uintptr_t>(elf_buf),
                                                                static_cast<uint32_t>(total), sfl, 30);
                                    if (svc->args) sp.aux[0] = reinterpret_cast<uintptr_t>(svc->args), sp.aux[1] = usr::cstr_len(svc->args) + 1u;
                                    svc->pid = bind_and_run(ring, *svc, usr::ring_call(ring, sp));
                                    svc->exited_clean = false;
                                    svc->gave_up = false;
                                    failed |= svc->pid < 0;
                                }
                            } else if (efd >= 0) {
                                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose,
                                                                   static_cast<uint32_t>(efd), 0, 0, 0, 29));
                            }
                            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, mapped_va,
                                                               static_cast<uint32_t>(map_len), 0, 31));
                        }
                    }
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
