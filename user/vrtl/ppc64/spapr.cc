// vrtl: PowerPC sPAPR hypercalls, RTAS, XICS and vCPU thread loop
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "spapr.h"
#include "machine.h"

#include "abi/endian.h"
#include "hw/ppc_radix.h"
#include "libc/fcntl.h"
#include "libc/sched.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/time.h"
#include "libc/unistd.h"

namespace vrtl::ppc64 {

namespace {

uint64_t host_random64() {
    static int s_fd = -2;
    int fd = __atomic_load_n(&s_fd, __ATOMIC_ACQUIRE);
    if (fd == -2) {
        const int opened = open("/dev/urandom", O_RDONLY | O_CLOEXEC);
        int expected = -2;
        if (!__atomic_compare_exchange_n(&s_fd, &expected, opened, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            if (opened >= 0) close(opened);
            fd = expected;
        } else {
            fd = opened;
        }
    }
    uint64_t v = 0;
    if (fd >= 0 && read(fd, &v, sizeof(v)) == sizeof(v)) return v;
    v = Vcpu::timebase() ^ now_ns() ^ 0x9E3779B97F4A7C15ULL;
    v ^= v >> 30;
    v *= 0xBF58476D1CE4E5B9ULL;
    v ^= v >> 27;
    v *= 0x94D049BB133111EBULL;
    return v ^ (v >> 31);
}

} // namespace

// --- XICS ---

Xics::Xics(uint32_t cpus) : _icps(cpus) {
    for (uint32_t i = 0; i < PciBus::kLines; ++i)
        _sources[kPciIrqBase - kIrqBase + i].level_sensitive = true;
}

void Xics::best_pending(uint32_t cpu, uint32_t& out_xisr, uint8_t& out_prio) const {
    out_xisr = 0;
    out_prio = 0xFF;
    if (cpu >= _icps.size()) return;
    if (_icps[cpu].mfrr < out_prio) {
        out_prio = _icps[cpu].mfrr;
        out_xisr = kIpiIrq;
    }
    for (uint32_t i = 0; i < kIrqCount; ++i) {
        const Source& s = _sources[i];
        if (s.pending && !s.in_service && s.server == cpu && s.priority < out_prio) {
            out_prio = s.priority;
            out_xisr = kIrqBase + i;
        }
    }
}

void Xics::set_level(uint32_t irq, bool on) {
    if (!valid_irq(irq)) return;
    Source& s = _sources[irq - kIrqBase];
    if (on) {
        if ((!s.line || s.level_sensitive) && !s.in_service) s.pending = true;
    } else if (s.level_sensitive) {
        s.pending = false;
    }
    s.line = on;
}

bool Xics::pending(uint32_t cpu) const {
    if (cpu >= _icps.size()) return false;
    uint32_t xisr = 0;
    uint8_t prio = 0xFF;
    best_pending(cpu, xisr, prio);
    return prio < _icps[cpu].cppr;
}

uint32_t Xics::xirr(uint32_t cpu) {
    if (cpu >= _icps.size()) return 0;
    uint32_t xisr = 0;
    uint8_t prio = 0xFF;
    best_pending(cpu, xisr, prio);
    const uint8_t old_cppr = _icps[cpu].cppr;
    if (prio >= old_cppr) return static_cast<uint32_t>(old_cppr) << 24;
    _icps[cpu].cppr = prio;
    if (valid_irq(xisr)) {
        Source& s = _sources[xisr - kIrqBase];
        s.pending = false;
        s.in_service = true;
    }
    return (static_cast<uint32_t>(old_cppr) << 24) | xisr;
}

void Xics::eoi(uint32_t cpu, uint32_t xirr_val) {
    if (cpu >= _icps.size()) return;
    _icps[cpu].cppr = static_cast<uint8_t>(xirr_val >> 24);
    const uint32_t xisr = xirr_val & 0xFFFFFFu;
    if (valid_irq(xisr)) {
        Source& s = _sources[xisr - kIrqBase];
        s.in_service = false;
        if (s.line) s.pending = true;
    }
}

void Xics::cppr(uint32_t cpu, uint8_t prio) {
    if (cpu < _icps.size()) _icps[cpu].cppr = prio;
}

bool Xics::ipi(uint32_t server, uint8_t mfrr) {
    if (server >= _icps.size()) return false;
    _icps[server].mfrr = mfrr;
    return true;
}

bool Xics::ipoll(uint32_t server, uint32_t& out_xirr, uint8_t& out_mfrr) const {
    if (server >= _icps.size()) return false;
    uint32_t xisr = 0;
    uint8_t prio = 0xFF;
    best_pending(server, xisr, prio);
    const uint8_t cur = _icps[server].cppr;
    out_xirr = (static_cast<uint32_t>(cur) << 24) | (prio < cur ? xisr : 0u);
    out_mfrr = _icps[server].mfrr;
    return true;
}

bool Xics::set_xive(uint32_t irq, uint32_t server, uint8_t prio) {
    if (!valid_irq(irq) || server >= _icps.size()) return false;
    Source& s = _sources[irq - kIrqBase];
    s.server = server;
    s.priority = s.saved_priority = prio;
    if (s.line && !s.in_service && prio != 0xFF) s.pending = true;
    return true;
}

bool Xics::get_xive(uint32_t irq, uint32_t& server, uint8_t& prio) const {
    if (!valid_irq(irq)) return false;
    const Source& s = _sources[irq - kIrqBase];
    server = s.server;
    prio = s.priority;
    return true;
}

bool Xics::int_off(uint32_t irq) {
    if (!valid_irq(irq)) return false;
    Source& s = _sources[irq - kIrqBase];
    s.saved_priority = s.priority;
    s.priority = 0xFF;
    return true;
}

bool Xics::int_on(uint32_t irq) {
    if (!valid_irq(irq)) return false;
    Source& s = _sources[irq - kIrqBase];
    s.priority = s.saved_priority;
    if (s.line && !s.in_service && s.priority != 0xFF) s.pending = true;
    return true;
}

// --- Vcpu ---

void Vcpu::signal() {
    __atomic_add_fetch(&_signals, 1u, __ATOMIC_SEQ_CST);
    switch (__atomic_exchange_n(&_state, uint32_t{kBusy}, __ATOMIC_SEQ_CST)) {
    case kGuest: _vm.kick(_index); break;
    case kIdle: futex_wake(_state); break;
    default: break;
    }
}

void Vcpu::set_external(bool on) {
    if (__atomic_exchange_n(&_external, on, __ATOMIC_SEQ_CST) != on) signal();
}

void Vcpu::prod() {
    __atomic_store_n(&_prodded, true, __ATOMIC_SEQ_CST);
    signal();
}

void Vcpu::notify_lpcr() {
    __atomic_store_n(&_lpcr_dirty, true, __ATOMIC_SEQ_CST);
    signal();
}

bool Vcpu::power_on(uint64_t nia, uint64_t r3) {
    {
        Guard guard(_start_mutex);
        if (running()) return false;
        _start_nia = nia, _start_r3 = r3;
        __atomic_store_n(&_start, true, __ATOMIC_SEQ_CST);
        __atomic_store_n(&_running, true, __ATOMIC_SEQ_CST);
    }
    signal();
    return true;
}

void Vcpu::wait(uint32_t seen, uint64_t ns) {
    __atomic_store_n(&_state, uint32_t{kIdle}, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&_signals, __ATOMIC_SEQ_CST) == seen) futex_wait(_state, kIdle, ns);
    __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_SEQ_CST);
}

void Vcpu::take_signals(abi::VmRun& r) {
    using namespace hw::ppc;
    if (__atomic_load_n(&_start, __ATOMIC_SEQ_CST)) {
        abi::VmRegs regs{};
        if (_vm.call(_ring, abi::kVmGetRegs, &regs, _index) != 0) return _machine.stop(Stop::kError);
        memset(regs.gpr, 0, sizeof(regs.gpr));
        {
            Guard guard(_start_mutex);
            regs.nia = _start_nia;
            regs.gpr[3] = _start_r3;
            __atomic_store_n(&_start, false, __ATOMIC_SEQ_CST);
        }
        const uint64_t lpcr = _machine.lpcr();
        regs.lpcr = lpcr;
        regs.msr = kMsrSf | kMsrMe | kMsrRi | ((lpcr & kLpcrIle) ? kMsrLe : 0ull);
        regs.fscr = (1ull << 2) | (1ull << 8); // DSCR | TAR
        regs.dec_expiry = timebase() + kDecMax;
        regs.process_table = _machine.process_table();
        regs.irq = 0;
        if (_vm.call(_ring, abi::kVmSetRegs, &regs, _index) != 0) return _machine.stop(Stop::kError);
        __atomic_store_n(&_lpcr_dirty, false, __ATOMIC_SEQ_CST);
        r = abi::VmRun{};
    } else if (!(r.flags & abi::kVmRunMmio) && __atomic_exchange_n(&_lpcr_dirty, false, __ATOMIC_SEQ_CST)) {
        abi::VmRegs regs{};
        if (_vm.call(_ring, abi::kVmGetRegs, &regs, _index) == 0) {
            regs.lpcr = _machine.lpcr();
            _vm.call(_ring, abi::kVmSetRegs, &regs, _index);
        }
    }
    const bool ext = __atomic_load_n(&_external, __ATOMIC_SEQ_CST);
    r.flags |= abi::kVmRunIrqs;
    r.irq_set = (r.irq_set & ~abi::kVmIrqExt) | (ext ? abi::kVmIrqExt : 0ull);
    r.irq_clear = (r.irq_clear & ~abi::kVmIrqExt) | (ext ? 0ull : abi::kVmIrqExt);
}

void Vcpu::work() {
    abi::VmRun r{};
    uint32_t prev_signals = ~0u;
    while (!_machine.stopped()) {
        const uint32_t seen = __atomic_load_n(&_signals, __ATOMIC_SEQ_CST);
        if (__builtin_expect(seen != prev_signals, 0)) {
            take_signals(r);
            prev_signals = seen;
        }
        if (!__atomic_load_n(&_running, __ATOMIC_ACQUIRE)) {
            wait(seen, kNever);
            continue;
        }
        __atomic_store_n(&_state, uint32_t{kGuest}, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&_signals, __ATOMIC_SEQ_CST) != seen) {
            __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_RELEASE);
            continue;
        }
        const int32_t e = _vm.call(_ring, abi::kVmRun, &r, _index);
        __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_RELEASE);
        r.flags = 0, r.irq_set = r.irq_clear = 0;
        if (e != 0) {
            fprintf(stderr, "\r\nvrtl: the kernel cannot run CPU %u: error %d%s\r\n", _index, e,
                    e == abi::kErrNoMem ? " (no memory left)" : "");
            return _machine.stop(Stop::kError);
        }
        if (!handle(r)) {
            const abi::VmExit& ex = r.exit;
            fprintf(stderr, "\r\nvrtl: CPU %u cannot go on at %llx: exit %u, trap %llx, msr %llx, hdar %llx, hdsisr %llx, gpa %llx\r\n",
                    _index, static_cast<unsigned long long>(ex.nia), ex.reason,
                    static_cast<unsigned long long>(ex.trap), static_cast<unsigned long long>(ex.msr),
                    static_cast<unsigned long long>(ex.hdar), static_cast<unsigned long long>(ex.hdsisr),
                    static_cast<unsigned long long>(ex.mmio_gpa));
            return _machine.stop(Stop::kError);
        }
    }
}

bool Vcpu::handle(abi::VmRun& r) {
    const abi::VmExit& ex = r.exit;
    switch (ex.reason) {
    case abi::kVmExitIntr:
        return true;
    case abi::kVmExitVmmcall:
        hcall(r);
        return true;
    case abi::kVmExitMmio:
        if (!ex.mmio_size) return false;
        r.load = _machine.mmio(ex.mmio_gpa, ex.mmio_write != 0, ex.mmio_size, ex.mmio_data, (ex.msr & hw::ppc::kMsrLe) != 0);
        r.flags |= abi::kVmRunMmio;
        return true;
    default:
        return false;
    }
}

void Vcpu::cede(abi::VmRun& r) {
    using namespace hw::ppc;
    r.r[0] = static_cast<uint64_t>(kHSuccess);
    r.flags |= abi::kVmRunGprs;
    abi::VmRegs regs{};
    const bool have_regs = _vm.call(_ring, abi::kVmGetRegs, &regs, _index) == 0;
    if (have_regs && !(regs.msr & kMsrEe)) {
        regs.msr |= kMsrEe;
        regs.gpr[3] = static_cast<uint64_t>(kHSuccess);
        _vm.call(_ring, abi::kVmSetRegs, &regs, _index);
    }
    const uint32_t seen = __atomic_load_n(&_signals, __ATOMIC_SEQ_CST);
    if (__atomic_exchange_n(&_prodded, false, __ATOMIC_SEQ_CST) || __atomic_load_n(&_external, __ATOMIC_SEQ_CST)) return;
    uint64_t ns = 100'000'000ull; // 100 ms fallback if regs unavailable
    if (have_regs) {
        const uint64_t now = timebase();
        const int64_t diff = static_cast<int64_t>(regs.dec_expiry - now);
        if (diff <= 0) return;
        const uint64_t hz = _vm.caps().counter_hz ? _vm.caps().counter_hz : 512'000'000ull;
        const uint64_t left = static_cast<uint64_t>(diff);
        constexpr uint64_t kSec = 1'000'000'000ull;
        ns = left / hz >= kNever / kSec ? kNever : left / hz * kSec + left % hz * kSec / hz;
    }
    wait(seen, ns);
    __atomic_store_n(&_prodded, false, __ATOMIC_SEQ_CST);
}

void Vcpu::hcall(abi::VmRun& r) {
    using namespace hw::ppc;
    const uint64_t nr = r.r[0];
    r.flags |= abi::kVmRunGprs;
    switch (nr) {
    case kHPutTermChar: {
        const uint64_t len = r.r[2];
        if (len > 16u) { r.r[0] = static_cast<uint64_t>(kHParameter); return; }
        uint8_t buf[16];
        for (size_t i = 0; i < len; ++i)
            buf[i] = static_cast<uint8_t>((i < 8u ? r.r[3] : r.r[4]) >> (56u - (i & 7u) * 8u));
        if (len) _machine.console_write(buf, static_cast<size_t>(len));
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        return;
    }
    case kHGetTermChar: {
        uint8_t buf[16]{};
        const size_t n = _machine.vty_read(buf);
        uint64_t hi = 0, lo = 0;
        for (size_t i = 0; i < n; ++i) {
            if (i < 8u) hi |= static_cast<uint64_t>(buf[i]) << (56u - i * 8u);
            else lo |= static_cast<uint64_t>(buf[i]) << (56u - (i - 8u) * 8u);
        }
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        r.r[1] = n, r.r[2] = hi, r.r[3] = lo;
        return;
    }
    case kHRegisterProcTbl: {
        const uint64_t flags = r.r[1], pt_base = r.r[2], pt_size = r.r[4];
        if ((flags & 0x18u) == 0x10u) { r.r[0] = static_cast<uint64_t>(kHSuccess); return; } // deregister
        const uint64_t pt = (pt_base & kProcessTableBase) | (pt_size & kProcessTableSize);
        abi::VmRegs regs{};
        if (_vm.call(_ring, abi::kVmGetRegs, &regs, _index) != 0) { r.r[0] = static_cast<uint64_t>(kHHardware); return; }
        regs.process_table = pt;
        if (_vm.call(_ring, abi::kVmSetRegs, &regs, _index) != 0) { r.r[0] = static_cast<uint64_t>(kHParameter); return; }
        _machine.set_process_table(pt);
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        return;
    }
    case kHSetMode: {
        const uint64_t mflags = r.r[1], resource = r.r[2];
        if (resource == 4u) { // H_SET_MODE_RESOURCE_LE
            if (mflags > 1u) { r.r[0] = static_cast<uint64_t>(kHUnsupportedFlag); return; }
            _machine.set_lpcr_bits(kLpcrIle, mflags ? kLpcrIle : 0ull, _index);
        } else if (resource == 2u) { // H_SET_MODE_RESOURCE_ADDR_TRANS_MODE (AIL)
            if (mflags == 1u || mflags > 3u) { r.r[0] = static_cast<uint64_t>(kHUnsupportedFlag); return; }
            _machine.set_lpcr_bits(kLpcrAil, (mflags << kLpcrAilShift) & kLpcrAil, _index);
        } else {
            r.r[0] = static_cast<uint64_t>(kHSuccess);
            return;
        }
        abi::VmRegs regs{};
        if (_vm.call(_ring, abi::kVmGetRegs, &regs, _index) == 0) {
            regs.lpcr = _machine.lpcr();
            _vm.call(_ring, abi::kVmSetRegs, &regs, _index);
        }
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        return;
    }
    case kHXirr:
    case kHXirrAlt:
    case kHXirrX: {
        uint32_t val = 0;
        {
            Guard guard(_machine.lock());
            val = _machine.xics().xirr(_index);
            _machine.sync_irqs_locked();
        }
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        r.r[1] = val;
        if (nr == kHXirrX) r.r[2] = timebase();
        return;
    }
    case kHEoi: {
        Guard guard(_machine.lock());
        _machine.xics().eoi(_index, static_cast<uint32_t>(r.r[1]));
        _machine.sync_irqs_locked();
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        return;
    }
    case kHCppr: {
        Guard guard(_machine.lock());
        _machine.xics().cppr(_index, static_cast<uint8_t>(r.r[1]));
        _machine.sync_irqs_locked();
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        return;
    }
    case kHIpi: {
        bool ok = false;
        {
            Guard guard(_machine.lock());
            ok = _machine.xics().ipi(static_cast<uint32_t>(r.r[1]), static_cast<uint8_t>(r.r[2]));
            if (ok) _machine.sync_irqs_locked();
        }
        r.r[0] = static_cast<uint64_t>(ok ? kHSuccess : kHParameter);
        return;
    }
    case kHIpoll: {
        uint32_t xirr_val = 0;
        uint8_t mfrr = 0xFF;
        bool ok = false;
        {
            Guard guard(_machine.lock());
            ok = _machine.xics().ipoll(static_cast<uint32_t>(r.r[1]), xirr_val, mfrr);
        }
        r.r[0] = static_cast<uint64_t>(ok ? kHSuccess : kHParameter);
        if (ok) r.r[1] = xirr_val, r.r[2] = mfrr;
        return;
    }
    case kHSetXive: {
        bool ok = false;
        {
            Guard guard(_machine.lock());
            ok = _machine.xics().set_xive(static_cast<uint32_t>(r.r[1]), static_cast<uint32_t>(r.r[2]), static_cast<uint8_t>(r.r[3]));
            if (ok) _machine.sync_irqs_locked();
        }
        r.r[0] = static_cast<uint64_t>(ok ? kHSuccess : kHParameter);
        return;
    }
    case kHGetXive: {
        uint32_t srv = 0;
        uint8_t prio = 0xFF;
        bool ok = false;
        {
            Guard guard(_machine.lock());
            ok = _machine.xics().get_xive(static_cast<uint32_t>(r.r[1]), srv, prio);
        }
        r.r[0] = static_cast<uint64_t>(ok ? kHSuccess : kHParameter);
        if (ok) r.r[1] = srv, r.r[2] = prio;
        return;
    }
    case kHIntOff: {
        bool ok = false;
        {
            Guard guard(_machine.lock());
            if (_machine.xics().valid_irq(static_cast<uint32_t>(r.r[1]))) {
                ok = _machine.xics().int_off(static_cast<uint32_t>(r.r[1]));
                _machine.sync_irqs_locked();
            } else {
                ok = true; // also H_SET_DABR (0x28) when arg is not an IRQ
            }
        }
        r.r[0] = static_cast<uint64_t>(ok ? kHSuccess : kHParameter);
        return;
    }
    case kHIntOn: {
        bool ok = false;
        {
            Guard guard(_machine.lock());
            ok = _machine.xics().int_on(static_cast<uint32_t>(r.r[1]));
            if (ok) _machine.sync_irqs_locked();
        }
        r.r[0] = static_cast<uint64_t>(ok ? kHSuccess : kHParameter);
        return;
    }
    case kHCede:
        cede(r);
        return;
    case kHConfer:
    case kHProd: {
        const uint64_t target = r.r[1];
        if (nr == kHProd) {
            if (target >= _machine.cpus()) { r.r[0] = static_cast<uint64_t>(kHParameter); return; }
            _machine.cpu(static_cast<uint32_t>(target)).prod();
        } else {
            if (target < _machine.cpus()) _machine.cpu(static_cast<uint32_t>(target)).prod();
            sched_yield();
        }
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        return;
    }
    case kHLogicalCiLoad: {
        const uint32_t sz = static_cast<uint32_t>(r.r[1]);
        if (sz != 1u && sz != 2u && sz != 4u && sz != 8u) { r.r[0] = static_cast<uint64_t>(kHParameter); return; }
        r.r[1] = _machine.mmio(r.r[2], false, sz, 0, false);
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        return;
    }
    case kHLogicalCiStore: {
        const uint32_t sz = static_cast<uint32_t>(r.r[1]);
        if (sz != 1u && sz != 2u && sz != 4u && sz != 8u) { r.r[0] = static_cast<uint64_t>(kHParameter); return; }
        _machine.mmio(r.r[2], true, sz, r.r[3], false);
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        return;
    }
    case kHRandom:
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        r.r[1] = host_random64();
        return;
    case kHSignalSysReset:
        if (r.r[1] == ~uint64_t{0} || r.r[1] == static_cast<uint64_t>(-1)) _machine.stop(Stop::kReset);
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        return;
    case kHGetCpuChar:
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        r.r[1] = 0, r.r[2] = 0;
        return;
    case kHRptInvalidate:
    case kHCas:
        r.r[0] = static_cast<uint64_t>(kHSuccess);
        return;
    case kHRtas:
        rtas(r, r.r[1]);
        return;
    default:
        r.r[0] = static_cast<uint64_t>(kHFunction);
        return;
    }
}

void Vcpu::rtas(abi::VmRun& r, uint64_t args_gpa) {
    r.r[0] = static_cast<uint64_t>(kHSuccess);
    uint8_t* const hdr = _vm.at(args_gpa, 12u);
    if (!hdr) { r.r[0] = static_cast<uint64_t>(kHParameter); return; }
    const uint32_t token = abi::rd_be32(hdr);
    const uint32_t nargs = abi::rd_be32(hdr + 4);
    const uint32_t nret = abi::rd_be32(hdr + 8);
    if (nargs > 16u || nret > 16u) { r.r[0] = static_cast<uint64_t>(kHParameter); return; }
    uint8_t* const block = _vm.at(args_gpa, (3u + nargs + nret) * 4u);
    if (!block) { r.r[0] = static_cast<uint64_t>(kHParameter); return; }

    auto arg = [block](uint32_t i) { return abi::rd_be32(block + (3u + i) * 4u); };
    auto ret = [block, nargs, nret](uint32_t i, uint32_t v) {
        if (i < nret) abi::wr_be32(block + (3u + nargs + i) * 4u, v);
    };
    constexpr uint32_t kRtasOk = 0, kRtasHwErr = static_cast<uint32_t>(-1), kRtasParamErr = static_cast<uint32_t>(-3);

    switch (token) {
    case kRtasPowerOff:
        ret(0, kRtasOk);
        _machine.stop(Stop::kPowerOff);
        return;
    case kRtasSystemReboot:
        ret(0, kRtasOk);
        _machine.stop(Stop::kReset);
        return;
    case kRtasGetTimeOfDay: {
        timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        tm t{};
        gmtime_r(&ts.tv_sec, &t);
        ret(0, kRtasOk);
        ret(1, static_cast<uint32_t>(t.tm_year + 1900));
        ret(2, static_cast<uint32_t>(t.tm_mon + 1));
        ret(3, static_cast<uint32_t>(t.tm_mday));
        ret(4, static_cast<uint32_t>(t.tm_hour));
        ret(5, static_cast<uint32_t>(t.tm_min));
        ret(6, static_cast<uint32_t>(t.tm_sec));
        ret(7, static_cast<uint32_t>(ts.tv_nsec));
        return;
    }
    case kRtasReadPciConfig:
    case kRtasWritePciConfig: {
        const bool write = token == kRtasWritePciConfig;
        if (nargs < (write ? 5u : 4u)) { ret(0, kRtasParamErr); return; }
        const uint32_t addr = arg(0), sz = arg(3);
        const uint64_t buid = (static_cast<uint64_t>(arg(1)) << 32) | arg(2);
        if (buid != Machine::kPhbBuid || (sz != 1u && sz != 2u && sz != 4u)) { ret(0, kRtasParamErr); return; }
        const uint32_t ecam_at = (((addr >> 8) & 0xFFFFu) << 12) | (((addr >> 24) & 0x0Fu) << 8) | (addr & 0xFFu);
        uint32_t val = write ? arg(4) : ~0u;
        _machine.pci_config(ecam_at, !write, sz, val);
        ret(0, kRtasOk);
        if (!write) ret(1, sz == 1u ? (val & 0xFFu) : sz == 2u ? (val & 0xFFFFu) : val);
        return;
    }
    case kRtasStartCpu: {
        if (nargs < 3u) { ret(0, kRtasParamErr); return; }
        const uint32_t srv = arg(0);
        if (srv >= _machine.cpus()) { ret(0, kRtasParamErr); return; }
        ret(0, _machine.cpu(srv).power_on(arg(1), arg(2)) ? kRtasOk : kRtasHwErr);
        return;
    }
    case kRtasStopSelf:
        __atomic_store_n(&_running, false, __ATOMIC_SEQ_CST);
        ret(0, kRtasOk);
        return;
    case kRtasSetXive: {
        if (nargs < 3u) { ret(0, kRtasParamErr); return; }
        Guard guard(_machine.lock());
        const bool ok = _machine.xics().set_xive(arg(0), arg(1), static_cast<uint8_t>(arg(2)));
        if (ok) _machine.sync_irqs_locked();
        ret(0, ok ? kRtasOk : kRtasParamErr);
        return;
    }
    case kRtasGetXive: {
        if (nargs < 1u) { ret(0, kRtasParamErr); return; }
        uint32_t srv = 0;
        uint8_t prio = 0xFF;
        Guard guard(_machine.lock());
        const bool ok = _machine.xics().get_xive(arg(0), srv, prio);
        ret(0, ok ? kRtasOk : kRtasParamErr);
        if (ok) { ret(1, srv); ret(2, prio); }
        return;
    }
    case kRtasIntOff:
    case kRtasIntOn: {
        if (nargs < 1u) { ret(0, kRtasParamErr); return; }
        Guard guard(_machine.lock());
        const bool ok = token == kRtasIntOff ? _machine.xics().int_off(arg(0)) : _machine.xics().int_on(arg(0));
        if (ok) _machine.sync_irqs_locked();
        ret(0, ok ? kRtasOk : kRtasParamErr);
        return;
    }
    default:
        ret(0, kRtasParamErr);
        return;
    }
}

} // namespace vrtl::ppc64
