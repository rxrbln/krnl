// Sets up idle states and speed control of the CPUs. Stays only when the firmware is part of the speed control.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/hwreg.h"
#include "abi/modinfo.h"
#include "acpi/acpi-srv/hardware.h"
#include "power/cpu/firmware.h"
#include "power/cpu/idle.h"
#include "user/common/klog.h"
#include "user/common/cmdline.h"
#include "user/common/read_all.h"

KRNL_MOD_NAME("cpu-power-drv");
KRNL_MOD_ROLE("cpu-power");
KRNL_MOD_CAPS("server,super");
KRNL_MOD_AUTO(1);
KRNL_MATCH_ACPI("*");

namespace {

constexpr char kFile[] = "/dev/cpupower";

struct Text : usr::Vec<char> {
    Text& operator<<(const char* s) { return append(s, usr::cstr_len(s)), *this; }
    Text& operator<<(uint64_t v) {
        char b[24];
        return append(b, usr::append_uint(b, 0, v)), *this;
    }
};

// Registers as the driver reaches them.
class Platform {
public:
    explicit Platform(abi::IoRing& ring) : ring_(ring), hw_(ring) {}

    bool init() {
        usr::Vec<char> table;
        (void)hw_.init(nullptr);
        if (usr::read_all(ring_, "/dev/acpi/tables/FACP", table) && acpi::parse_fadt(reinterpret_cast<const uint8_t*>(table.data()), table.size() - 1, fadt)) hw_.set_fadt(fadt);
        time_fd_ = usr::p9_open(ring_, "/dev/time", abi::kOpenRead);
        times_fd_ = usr::p9_open(ring_, "/proc/cpuidle", abi::kOpenRead);
        uint32_t words = 32;
        int32_t n = 0;
        while (cpus_.resize(words) && (n = affinity(abi::kAffinityGet, cpus_)) >= static_cast<int32_t>(words * 4)) words *= 2;
        return n > 0 && cpus_.resize(static_cast<size_t>(n) / 4) && time_fd_ >= 0 && times_fd_ >= 0;
    }

    power::Access access() {
        return {this, unit, [](void* c, uint64_t us) { if (us) static_cast<Platform*>(c)->hw().sleep_us(static_cast<Platform*>(c)->hw().ctx, us); },
                [](void* c) { return static_cast<Platform*>(c)->now_us(); },
                [](void* c, uint32_t new_mhz, uint32_t nom_mhz) {
                    auto& r = static_cast<Platform*>(c)->ring_;
                    abi::Sqe q = usr::make_sqe(abi::OpCode::kClock, 0, 0, 0, new_mhz ? abi::kClockScaleEnd : abi::kClockScaleBegin, 7);
                    q.aux[0] = new_mhz, q.aux[1] = nom_mhz;
                    (void)usr::ring_call(r, q);
                }};
    }
    const acpi::Machine& hw() const { return hw_.machine(); }

    uint64_t now_us() {
        char b[96]{};
        const int32_t n = usr::p9_read(ring_, time_fd_, b, sizeof(b) - 1);
        uint64_t v = 0;
        for (int32_t i = 0; i + 4 < n; ++i) {
            if (__builtin_memcmp(b + i, " us=", 4)) continue;
            for (i += 4; i < n && b[i] >= '0' && b[i] <= '9'; ++i) v = v * 10 + static_cast<uint64_t>(b[i] - '0');
        }
        return v;
    }

    // Busy and idle times of all CPUs, from one moment.
    const usr::Vec<char>& cpu_times() {
        for (size_t size = times_.size() ? times_.size() : 1024;; size *= 2) {
            if (!times_.resize(size)) break;
            const int32_t n = usr::p9_read(ring_, times_fd_, times_.data(), static_cast<uint32_t>(size));
            if (n >= 0 && static_cast<size_t>(n) == size) continue;
            times_end_ = n > 0 ? static_cast<size_t>(n) : 0;
            for (size_t i = times_end_; i < size; ++i) times_[i] = 0;
            break;
        }
        return times_;
    }

    acpi::Fadt fadt;

private:
    int32_t affinity(uint32_t op, usr::Vec<uint32_t>& mask) {
        return usr::ring_call(ring_, usr::make_sqe(abi::OpCode::kSetAffinity, 0, reinterpret_cast<uintptr_t>(mask.data()), static_cast<uint32_t>(mask.size() * 4), op, 1));
    }

    static bool unit(void* ctx, uint32_t cpu, uint8_t space, uint64_t addr, uint32_t bytes, bool write, uint64_t* v) {
        Platform& p = *static_cast<Platform*>(ctx);
        const acpi::Machine& m = p.hw();
        if (space == acpi::kFixedHardware) {
            abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(v), 8, write ? abi::kDevMapCpuRegWrite : abi::kDevMapCpuReg, 2);
            q.aux[0] = cpu, q.aux[1] = addr;
            return addr <= ~0u && bytes == 8 && usr::ring_call(p.ring_, q) == 0;
        }
        if (space != acpi::kSystemIo) return m.access(m.ctx, static_cast<acpi::Space>(space), addr, bytes, write, v);
        // Firmware that traps the port changes the CPU that wrote to it.
        usr::Vec<uint32_t> one;
        if (!one.resize(p.cpus_.size()) || cpu / 32 >= one.size()) return false;
        one[cpu / 32] = 1u << cpu % 32;
        if (p.affinity(abi::kAffinitySet, one) != 0) return false;
        const bool ok = m.access(m.ctx, acpi::kSystemIo, addr, bytes, write, v);
        (void)p.affinity(abi::kAffinitySet, p.cpus_);
        return ok;
    }

    abi::IoRing& ring_;
    acpi::Hardware hw_;
    int32_t time_fd_ = -1, times_fd_ = -1;
    usr::Vec<uint32_t> cpus_; // where the driver may run
    usr::Vec<char> times_;
    size_t times_end_ = 0;
};

// Counts the notifications of the processors. Reads of /acpi/event block, so it has its own thread.
struct Events {
    abi::IoRing ring;
    volatile uint32_t count;
    const power::Processors* processors;
    alignas(16) char stack[8192];

    static void run(uintptr_t arg) {
        Events& e = *reinterpret_cast<Events*>(arg);
        usr::ring_init(e.ring);
        const int32_t fd = usr::p9_open(e.ring, "/dev/acpi/event", abi::kOpenRead);
        usr::SharedPage page(e.ring);
        for (int32_t n; fd >= 0 && (n = page.read(fd, 0)) > 0;) {
            bool ours = false;
            for (const char *p = page.data(), *const stop = p + n; p < stop;) {
                for (const power::Processor& c : e.processors->list) {
                    const char* q = e.processors->path(c);
                    const size_t len = usr::cstr_len(q);
                    ours |= static_cast<size_t>(stop - p) > len && !__builtin_memcmp(p, q, len) && p[len] == ' ';
                }
                while (p < stop && *p++ != '\n') {}
            }
            if (!ours) continue;
            __atomic_fetch_add(&e.count, 1u, __ATOMIC_ACQ_REL);
            (void)usr::futex_wake(e.ring, &e.count);
        }
        usr::thread_exit(e.ring);
    }
};

class Service {
public:
    Service(abi::IoRing& ring, Platform& p, power::FirmwarePerf& control) : ring_(ring), platform_(p), control_(control) {}

    void run(Events& events) {
        using Need = power::FirmwarePerf::Need;
        const int32_t ep = usr::ring_call(ring_, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kFile), sizeof(kFile) - 1, 0, 3), 0644));
        uint32_t seen = 0;
        uint64_t due = 0;
        bool lazy = false;
        if (ep < 0) usr::KlogLine(ring_).s("[cpu-power] cannot serve ").s(kFile);
        for (;;) {
            const Need need = control_.need();
            if (restart_ && need != Need::kNothing) lazy = restart_ = false, begin(due);
            uint64_t now = need == Need::kNothing ? 0 : platform_.now_us();
            // Idle CPUs are not woken to find out that there is nothing to do: at the lowest speed, only a CPU with
            // work ends the wait. What it did before that is not known well, so a short interval follows.
            if (need == Need::kTime && lazy) lazy = false, due = now + control_.interval_us();
            if (need == Need::kLoad && !lazy && fresh_) lazy = true, due = now + control_.interval_us();
            abi::IpcMsg msg{};
            abi::Sqe q = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 4);
            q.op_flags = abi::kIpcRecvWakeFutex, q.aux[2] = reinterpret_cast<uintptr_t>(&events.count), q.offset = seen;
            if (need != Need::kNothing) {
                q.op_flags |= abi::kIpcRecvTimeout | (lazy ? abi::kIpcRecvLazy : 0);
                q.aux[1] = due > now ? (due - now + 999) / 1000 : 1;
            }
            const int32_t got = usr::ring_call(ring_, q);
            if (got > 0) answer(msg);
            if (const uint32_t n = __atomic_load_n(&events.count, __ATOMIC_ACQUIRE); n != seen) seen = n, control_.limits_changed();
            if (need == Need::kNothing || got != abi::kErrAgain) continue;
            if (lazy) {
                lazy = false;
                begin(due);
                continue;
            }
            now = platform_.now_us();
            if (now < due) continue;
            control_.step(platform_.cpu_times());
            fresh_ = true;
            due = now + control_.interval_us();
            report_failures();
        }
    }

private:
    void begin(uint64_t& due) {
        constexpr uint64_t kFirst = 5'000;
        control_.begin(platform_.cpu_times());
        fresh_ = false;
        due = platform_.now_us() + kFirst;
    }

    void report_failures() {
        const uint32_t n = control_.given_up();
        if (n == given_up_) return;
        given_up_ = n;
        usr::KlogLine(ring_).s("[cpu-power] speed control failed, given up on ").u(n).s(" CPUs");
    }

    void show() {
        text_.clear();
        for (size_t i = 0; i < control_.cpus(); ++i) {
            const uint32_t cpu = control_.cpu_at(i);
            power::PerfRange r;
            text_ << "cpu" << cpu << " " << power::name(control_.method());
            if (!control_.range(cpu, r)) {
                text_ << " off\n";
                continue;
            }
            text_ << " lowest=" << r.lowest << " efficient=" << r.efficient << " nominal=" << r.nominal << " highest=" << r.highest << " preference=" << control_.preference();
            if (const uint32_t speed = control_.speed(cpu)) text_ << " speed=" << speed;
            else text_ << " autonomous";
            text_ << "\n";
        }
    }

    // A number from 0 to 255 is the preference for all CPUs.
    int32_t write(const abi::IpcMsg& msg, const char* p) {
        uint32_t v = 0, n = 0;
        if ((msg.client_caps & abi::kCapHwCtl) == 0) return abi::kErrPerm;
        while (n < msg.len && n < 4 && p[n] >= '0' && p[n] <= '9') v = v * 10 + static_cast<uint32_t>(p[n++] - '0');
        if (!n || v > 255 || (n < msg.len && p[n] != '\n' && p[n])) return abi::kErrInval;
        restart_ = true;
        return control_.set(static_cast<uint8_t>(v)) ? static_cast<int32_t>(msg.len) : static_cast<int32_t>(abi::kErrIo);
    }

    void answer(const abi::IpcMsg& msg) {
        const auto op = static_cast<abi::OpCode>(msg.op);
        int32_t rc = 0;
        uintptr_t data = 0;
        uint32_t len = 0;
        char* page = nullptr;
        const bool transfer = op == abi::OpCode::kRead || op == abi::OpCode::kWrite;
        if (transfer && msg.shm_id) page = shm_.map(ring_, msg.shm_id, msg.shm_offset, msg.len);
        if (transfer && msg.shm_id && !page) {
            rc = abi::kErrInval;
        } else if (op == abi::OpCode::kWrite) {
            rc = !msg.shm_id && msg.len > sizeof(msg.data) ? static_cast<int32_t>(abi::kErrInval) : write(msg, page ? page + msg.shm_offset : msg.data);
        } else if (op == abi::OpCode::kRead) {
            size_t at = 0;
            if (msg.file_offset == 0) show();
            const size_t n = usr::read_window(text_.size(), msg.file_offset, msg.len, &at);
            if (page) __builtin_memcpy(page + msg.shm_offset, text_.data() + at, n);
            else data = reinterpret_cast<uintptr_t>(text_.data() + at), len = static_cast<uint32_t>(n);
            rc = static_cast<int32_t>(n);
        }
        (void)usr::ring_call(ring_, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, data, len, static_cast<uint32_t>(rc), 6));
    }

    abi::IoRing& ring_;
    Platform& platform_;
    power::FirmwarePerf& control_;
    usr::ClientShmWindow shm_;
    Text text_;
    uint32_t given_up_ = 0;
    bool fresh_ = false;   // the last decision is from a whole interval
    bool restart_ = true;  // the load so far does not count
};

// The TSC is the clock of a 64-bit kernel without HPET. Where its rate follows the speed, time would run wrong.
bool clock_is_steady(abi::IoRing& ring, const power::CpuFacts& facts) {
#if defined(__x86_64__)
    usr::Vec<char> acpi;
    if (facts.steady_tsc) return true;
    if (!usr::read_all(ring, "/dev/acpi", acpi)) return false;
    for (size_t i = 0; i + 8 < acpi.size(); ++i) if (!__builtin_memcmp(acpi.data() + i, "hpet_hz=", 8)) return true;
    return false;
#else
#if defined(__i386__)
    // Do not change a variable-rate clock when the user forced TSC.
    if (!facts.steady_tsc && usr::cmdline_has(ring, "tsc")) return false;
#endif
    (void)ring, (void)facts;
    return true;
#endif
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);
    acpi::Client acpi(ring);
    power::Processors processors;
    const power::CpuPerf perf(ring);
    power::Method method = perf.method();
    power::CpuFacts facts = power::cpu_facts();
    uint32_t set = 0;
    for (uint32_t c = 0; method != power::Method::kNone && c < perf.cpus(); ++c) set += perf.set(c, power::kBalanced);
    power::IdleCount states;
    Platform platform(ring);
    power::FirmwarePerf control(acpi, platform.access(), perf);
    const bool has_procs = processors.load(ring, acpi);
    if (has_procs) {
        processors.announce(acpi, facts.perf_ctl || facts.hw_pstates || facts.fidvid, method == power::Method::kHwp);
        states = power::add_firmware_idle_states(ring, acpi, processors);
    }
    if (has_procs || facts.k6_powernow) {
        facts.steady_clock = clock_is_steady(ring, facts);
        usr::Vec<char> pcct;
        if (method == power::Method::kNone && platform.init()) {
            if (has_procs) (void)usr::read_all(ring, "/dev/acpi/tables/PCCT", pcct);
            method = control.load(processors, pcct, platform.fadt, facts, power::kBalanced);
            set = static_cast<uint32_t>(control.cpus()) - control.given_up();
        }
    }
    Service service(ring, platform, control);
    {
        usr::KlogLine line(ring);
        line.s("[cpu-power] speed control ").s(power::name(method));
        if (method != power::Method::kNone) line.s(" on ").u(set).s(" CPUs");
        if (control.problem()) line.s(" (").s(control.problem()).s(")");
        line.s(", ").u(states.found).s(" idle states from the firmware, ").u(states.used).s(" used");
    }
#if defined(__i386__) || defined(__x86_64__)
    if (states.found != states.used) {
        const auto& s = states.first_skipped;
        usr::KlogLine line(ring);
        line.s("[cpu-power] skipped ").s(s.name).s(s.method == abi::IdleStateSpec::kMwait ? " MWAIT 0x" : " port 0x").x(s.arg);
        line.s(", latency ").u(s.latency_us).s(" us");
        if (s.deep && (!facts.arat || !facts.invariant_tsc))
            line.s(", deep idle blocked (ARAT=").u(facts.arat).s(", invariant TSC=").u(facts.invariant_tsc).s(")");
    }
#endif
    if (control.method() == power::Method::kNone) usr::exit(ring, 0);
    static Events events;
    events.processors = &processors;
    if (has_procs) {
        (void)usr::thread_spawn(ring, reinterpret_cast<uintptr_t>(&Events::run), reinterpret_cast<uintptr_t>(events.stack + sizeof(events.stack)), reinterpret_cast<uintptr_t>(&events));
    }
    service.run(events);
}
