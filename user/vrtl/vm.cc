// vrtl: a virtual machine of the kernel with its memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vm.h"

#include "common/shm_map.h"
#include "hw/x86_regs.h"
#include "libc/stdio.h"

namespace vrtl {

namespace {

// Of the calling thread, for the calls that come from any
abi::IoRing& thread_ring() {
    thread_local abi::IoRing ring{};
    thread_local bool ready = false;
    if (!ready) {
        usr::ring_init(ring);
        ready = true;
    }
    return ring;
}

} // namespace

int32_t Vm::call(abi::IoRing& ring, abi::VmOp op, void* arg, uint64_t aux0, uint64_t aux1, uint64_t aux2) {
    abi::Sqe s = usr::make_sqe(abi::OpCode::kVm, _fd >= 0 ? static_cast<uint32_t>(_fd) : 0u, reinterpret_cast<uintptr_t>(arg), 0, op, 1);
    s.aux[0] = aux0, s.aux[1] = aux1, s.aux[2] = aux2;
    return usr::ring_call(ring, s);
}

int32_t Vm::run_with_regs(abi::IoRing& ring, uint32_t vcpu, const abi::x86::VmRegs& regs, abi::x86::VmRun& r) {
    const uint32_t fd = _fd >= 0 ? static_cast<uint32_t>(_fd) : 0u;
    abi::Sqe s0 = usr::make_sqe(abi::OpCode::kVm, fd, reinterpret_cast<uintptr_t>(&regs), 0, abi::kVmSetRegs, 1);
    s0.flags = abi::kSqeFlagLink;
    s0.aux[0] = vcpu;
    abi::Sqe s1 = usr::make_sqe(abi::OpCode::kVm, fd, reinterpret_cast<uintptr_t>(&r), 0, abi::kVmRun, 2);
    s1.aux[0] = vcpu;
    usr::ring_push(ring, s0);
    usr::ring_push(ring, s1);
    int32_t err0 = 0, err1 = 0;
    uint32_t got = 0;
    while (got < 2u) {
        if (const intptr_t rc = usr::ring_enter(ring); rc < 0) return static_cast<int32_t>(rc);
        abi::Cqe cqe;
        while (usr::ring_pop_cqe(ring, cqe)) {
            if (cqe.user_data == 1u) err0 = cqe.result, ++got;
            else if (cqe.user_data == 2u) err1 = cqe.result, ++got;
        }
        if (got < 2u && ring.sq_head == ring.sq_tail) return abi::kErrInval;
    }
    return err0 != 0 ? err0 : err1;
}

int32_t Vm::run_with_regs(uint32_t vcpu, const abi::x86::VmRegs& regs, abi::x86::VmRun& r) {
    return run_with_regs(thread_ring(), vcpu, regs, r);
}

bool Vm::add_vcpu() { return op(abi::kVmCreateVcpu, nullptr) > 0; }

void Vm::kick(uint32_t vcpu) { call(thread_ring(), abi::kVmKick, nullptr, vcpu); }
void Vm::set_irq(uint32_t irq, bool level, uint32_t vcpu) {
    if (_software || _fd < 0 || !_irqchip) return;
    call(thread_ring(), abi::kVmSetIrq, nullptr, irq, level, vcpu);
}

bool Vm::msi(uint64_t addr, uint32_t data) {
    if (_software || _fd < 0 || !_irqchip) return false;
    return call(thread_ring(), abi::kVmMsi, nullptr, addr, data) == 0;
}

bool Vm::register_ioevent(const abi::VmIoEvent& ev) {
    if (_software || _fd < 0 || (_caps.caps & abi::kVmCapIoEvent) == 0) return false;
    return call(thread_ring(), abi::kVmRegisterIoEvent, const_cast<abi::VmIoEvent*>(&ev), 0) == 0;
}

Vm::~Vm() {
    if (_fd >= 0) usr::ring_call(_ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(_fd), 0, 0, 0, 1));
}

bool Vm::query(abi::VmCaps& caps) {
    Vm vm;
    usr::ring_init(vm._ring);
    return vm.op(abi::kVmQuery, &caps) == 0;
}

bool Vm::create_memory(uint64_t bytes, Memory& m) {
    if (bytes == 0 || bytes > ~size_t{0}) return false;
    abi::IoRing& ring = thread_ring();
    const bool lazy = _caps.backend != abi::kVmBackendVm86; // which has no exits for missing pages
    const int32_t shm = usr::shm_create(ring, static_cast<size_t>(bytes), lazy ? abi::kShmLazy : 0u);
    if (shm <= 0) return false;
    m.host = reinterpret_cast<uint8_t*>(usr::shm_map(ring, static_cast<uint32_t>(shm), static_cast<size_t>(bytes)));
    m.shm = static_cast<uint32_t>(shm), m.bytes = m.host ? bytes : 0;
    return m.host != nullptr;
}

void Vm::hide(uint64_t gpa, uint64_t bytes) {
    if (bytes == 0) return;
    const uint64_t end = gpa > ~uint64_t{0} - bytes ? ~uint64_t{0} : gpa + bytes;
    bool changed = false;
    auto begin_mut = [&]() {
        if (!changed) {
            __atomic_fetch_add(&_shown_seq, 1u, __ATOMIC_RELAXED);
            __atomic_thread_fence(__ATOMIC_RELEASE);
            changed = true;
        }
    };
    for (uint32_t i = 0; i < _shown_count;) {
        const uint64_t sgpa = _shown[i].gpa;
        const uint64_t sbytes = _shown[i].bytes;
        const uint64_t send = sgpa + sbytes;
        if (gpa >= send || sgpa >= end) {
            ++i;
            continue;
        }
        begin_mut();
        uint8_t* const shost = _shown[i].host;
        const uint8_t swrit = _shown[i].writable;
        const bool keep_left = sgpa < gpa;
        const bool keep_right = send > end;
        if (keep_left && keep_right && _shown_count < kMaxShown) {
            // Split into left [sgpa, gpa) in-place and right [end, send) appended
            __atomic_store_n(&_shown[i].bytes, gpa - sgpa, __ATOMIC_RELAXED);
            const uint32_t r = _shown_count;
            __atomic_store_n(&_shown[r].gpa, end, __ATOMIC_RELAXED);
            __atomic_store_n(&_shown[r].bytes, send - end, __ATOMIC_RELAXED);
            __atomic_store_n(&_shown[r].host, shost + (end - sgpa), __ATOMIC_RELAXED);
            __atomic_store_n(&_shown[r].writable, swrit, __ATOMIC_RELAXED);
            __atomic_store_n(&_shown_count, r + 1u, __ATOMIC_RELAXED);
            ++i;
        } else if (keep_left) {
            __atomic_store_n(&_shown[i].bytes, gpa - sgpa, __ATOMIC_RELAXED);
            ++i;
        } else if (keep_right) {
            __atomic_store_n(&_shown[i].gpa, end, __ATOMIC_RELAXED);
            __atomic_store_n(&_shown[i].bytes, send - end, __ATOMIC_RELAXED);
            __atomic_store_n(&_shown[i].host, shost + (end - sgpa), __ATOMIC_RELAXED);
            ++i;
        } else {
            for (uint32_t j = i + 1u; j < _shown_count; ++j) {
                __atomic_store_n(&_shown[j - 1u].gpa, _shown[j].gpa, __ATOMIC_RELAXED);
                __atomic_store_n(&_shown[j - 1u].bytes, _shown[j].bytes, __ATOMIC_RELAXED);
                __atomic_store_n(&_shown[j - 1u].host, _shown[j].host, __ATOMIC_RELAXED);
                __atomic_store_n(&_shown[j - 1u].writable, _shown[j].writable, __ATOMIC_RELAXED);
            }
            __atomic_store_n(&_shown_count, _shown_count - 1u, __ATOMIC_RELAXED);
        }
    }
    if (changed) {
        __atomic_fetch_add(&_shown_seq, 1u, __ATOMIC_RELEASE);
        __atomic_fetch_add(&_map_gen, 1u, __ATOMIC_RELEASE);
    }
}

bool Vm::show(uint64_t gpa, uint64_t bytes, const Memory& m, uint64_t offset, bool writable) {
    if (!m.host || bytes == 0 || bytes > m.bytes || offset > m.bytes - bytes || gpa > ~uint64_t{0} - bytes) return false;
    Guard guard(_shown_mutex);
    const uint64_t end = gpa + bytes;
    int32_t delta = 1; // new entry
    for (uint32_t i = 0; i < _shown_count; ++i) {
        const uint64_t sgpa = _shown[i].gpa, send = sgpa + _shown[i].bytes;
        if (gpa < send && sgpa < end) {
            if (sgpa < gpa && send > end) ++delta; // splitting an existing entry adds one more
            else if (sgpa >= gpa && send <= end) --delta; // fully covered entry is removed
        }
    }
    if (static_cast<int32_t>(_shown_count) + delta > static_cast<int32_t>(kMaxShown)) return false;
    if (!_software) {
        abi::VmMapReq req{.gpa = gpa, .size = bytes, .shm_id = m.shm, .flags = writable ? abi::kVmMapWritable : 0u, .offset = offset};
        if (call(thread_ring(), abi::kVmMapMem, &req, 0) != 0) return false;
    }
    hide(gpa, bytes);
    __atomic_fetch_add(&_shown_seq, 1u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&_shown[_shown_count].gpa, gpa, __ATOMIC_RELAXED);
    __atomic_store_n(&_shown[_shown_count].bytes, bytes, __ATOMIC_RELAXED);
    __atomic_store_n(&_shown[_shown_count].host, m.host + offset, __ATOMIC_RELAXED);
    __atomic_store_n(&_shown[_shown_count].writable, static_cast<uint8_t>(writable ? 1u : 0u), __ATOMIC_RELAXED);
    __atomic_store_n(&_shown_count, _shown_count + 1u, __ATOMIC_RELAXED);
    __atomic_fetch_add(&_shown_seq, 1u, __ATOMIC_RELEASE);
    __atomic_fetch_add(&_map_gen, 1u, __ATOMIC_RELEASE);
    return true;
}

bool Vm::unmap(uint64_t gpa, uint64_t bytes) {
    if (bytes == 0 || gpa > ~uint64_t{0} - bytes) return false;
    Guard guard(_shown_mutex);
    const uint64_t end = gpa + bytes;
    int32_t delta = 0;
    for (uint32_t i = 0; i < _shown_count; ++i) {
        const uint64_t sgpa = _shown[i].gpa, send = sgpa + _shown[i].bytes;
        if (gpa >= send || sgpa >= end) continue;
        const bool keep_left = gpa > sgpa, keep_right = end < send;
        if (keep_left && keep_right) ++delta;
        else if (!keep_left && !keep_right) --delta;
    }
    if (static_cast<int32_t>(_shown_count) + delta > static_cast<int32_t>(kMaxShown)) return false;
    if (!_software) {
        abi::VmMapReq req{.gpa = gpa, .size = bytes, .shm_id = 0, .flags = abi::kVmMapNone, .offset = 0};
        if (call(thread_ring(), abi::kVmMapMem, &req, 0) != 0) return false;
    }
    hide(gpa, bytes);
    __atomic_fetch_add(&_map_gen, 1u, __ATOMIC_RELEASE);
    return true;
}

bool Vm::map(uint64_t gpa, uint64_t bytes, bool present) {
    if (bytes == 0 || gpa > ~uint64_t{0} - bytes || gpa < _ram_base) return false;
    const uint64_t low = ram_low_size(), high = ram_high_size();
    const bool in_low = (bytes <= low && gpa - _ram_base <= low - bytes);
    const bool in_high = (high != 0 && gpa >= kHighRam && bytes <= high && gpa - kHighRam <= high - bytes);
    if (!in_low && !in_high) return false;
    Guard guard(_shown_mutex);
    const uint64_t end = gpa + bytes;
    int32_t delta = 0;
    for (uint32_t i = 0; i < _shown_count; ++i) {
        const uint64_t sgpa = _shown[i].gpa, send = sgpa + _shown[i].bytes;
        if (gpa >= send || sgpa >= end) continue;
        const bool keep_left = gpa > sgpa, keep_right = end < send;
        if (keep_left && keep_right) ++delta;
        else if (!keep_left && !keep_right) --delta;
    }
    if (static_cast<int32_t>(_shown_count) + delta > static_cast<int32_t>(kMaxShown)) return false;
    if (!_software) {
        const uint64_t offset = in_high ? (kPciHole + (gpa - kHighRam)) : (gpa - _ram_base);
        abi::VmMapReq req{.gpa = gpa, .size = bytes, .shm_id = _shm, .flags = present ? abi::kVmMapWritable : abi::kVmMapNone, .offset = offset};
        if (call(thread_ring(), abi::kVmMapMem, &req, 0) != 0) return false;
    }
    hide(gpa, bytes);
    __atomic_fetch_add(&_map_gen, 1u, __ATOMIC_RELEASE);
    return true;
}

void Vm::give_back(abi::IoRing& ring, uint8_t* p, uint64_t bytes) {
    if (!p || bytes == 0) return;
    constexpr uint64_t kMaxChunk = 0x40000000ULL; // 1 GiB per kAdvise call to avoid 32-bit truncation
    while (bytes > 0) {
        const uint64_t chunk = bytes > kMaxChunk ? kMaxChunk : bytes;
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kAdvise, 0, reinterpret_cast<uintptr_t>(p),
                                           static_cast<uint32_t>(chunk), abi::kAdvDontNeed, 1));
        p += chunk;
        bytes -= chunk;
    }
}

bool Vm::set_ldt(uint32_t first, uint32_t count, const uint64_t* descriptors) {
    constexpr uint32_t kMaxLdt = 8192u;
    constexpr uint32_t kUserSegment = 0x7000u; // S=1 (bit 44) and DPL=3 (bits 45..46)
    if (first > kMaxLdt || count > kMaxLdt - first) return false;
    if (descriptors) {
        for (uint32_t i = 0; i < count; ++i) {
            const uint64_t d = descriptors[i];
            if (d != 0 && (static_cast<uint32_t>(d >> 32) & kUserSegment) != kUserSegment) return false;
        }
    }
    if (_software) {
        if (first + count > _ldt.size()) _ldt.resize(first + count, 0);
        for (uint32_t i = 0; i < count; ++i) _ldt[first + i] = descriptors ? descriptors[i] : 0;
        return true;
    }
    abi::VmLdtReq req{.first = first, .count = count, .descriptors = reinterpret_cast<uintptr_t>(descriptors)};
    return op(abi::kVmSetLdt, &req) == 0;
}

bool Vm::decode_ldt(uint16_t sel, abi::x86::VmSeg& out, bool* not_present) const {
    if (not_present) *not_present = false;
    if ((sel & 0xFFFCu) == 0) {
        out = {sel, 0, 0, 0};
        return true;
    }
    const uint32_t i = sel >> 3;
    if ((sel & 7u) != 7u || i >= _ldt.size()) return false;
    const uint64_t d = _ldt[i];
    constexpr uint64_t kUserSeg = 7ull << 44; // S=1, DPL=3
    if ((d & kUserSeg) != kUserSeg) return false;
    const uint32_t base = static_cast<uint32_t>((d >> 16 & 0xFFFFFFu) | (d >> 32 & 0xFF000000u));
    uint32_t limit = static_cast<uint32_t>((d & 0xFFFFu) | ((d >> 32) & 0xF0000u));
    if (d & (1ull << 55)) limit = (limit << 12) | 0xFFFu;
    const uint16_t attrib = static_cast<uint16_t>((d >> 40 & 0xFFu) | (d >> 44 & 0xF00u));
    out = {sel, attrib, limit, base};
    if (!(d & (1ull << 47))) {
        if (not_present) *not_present = true;
        return false;
    }
    return true;
}

bool Vm::set_regs(const abi::x86::VmRegs& r) {
    if (!_software) return op(abi::kVmSetRegs, const_cast<abi::x86::VmRegs*>(&r)) == 0;
    _soft_regs = r;
    abi::x86::VmSeg* const segs[] = {&_soft_regs.cs, &_soft_regs.ds, &_soft_regs.es, &_soft_regs.ss, &_soft_regs.fs, &_soft_regs.gs};
    if (_soft_regs.cr0 & hw::kCr0Pe) {
        if (!_ldt.empty()) {
            for (abi::x86::VmSeg* s : segs) {
                if ((s->selector & 0xFFFCu) == 0x0040u) {
                    *s = {s->selector, static_cast<uint16_t>(hw::kSegData16 | 0x60u), 0xFFFFu, 0x400u};
                } else if ((s->selector & 0xFFFCu) == 0u || (s->selector & 7u) != 7u || !decode_ldt(s->selector, *s)) {
                    *s = {s->selector, 0, 0, 0};
                }
            }
        }
    } else {
        for (abi::x86::VmSeg* s : segs) {
            const bool unreal = s != &_soft_regs.cs && s->limit > 0xFFFFu;
            *s = {s->selector, unreal ? s->attrib : static_cast<uint16_t>(s == &_soft_regs.cs ? hw::kSegCode16 : hw::kSegData16),
                  unreal ? s->limit : 0xFFFFu, static_cast<uint64_t>(s->selector) << 4};
        }
    }
    return true;
}

bool Vm::create_software(uint64_t bytes, bool user) {
    if (bytes == 0) return false;
    usr::ring_init(_ring);
    _software = true;
    _caps = {};
    _caps.backend = abi::kVmBackendNone;
    _caps.caps = abi::kVmCapRealMode | (user ? abi::kVmCapUser32 : (abi::kVmCapProtected32 | abi::kVmCapLong64 | abi::kVmCapNestedPaging)) | abi::kVmCapIrqInject;
    _caps.max_vcpus = 1;
    _caps.max_gpa = 1ull << 32;
    if (bytes > _caps.max_gpa || bytes > ~size_t{0}) {
        fprintf(stderr, "vrtl: software VM is limited to %llu KiB of memory\n", static_cast<unsigned long long>(_caps.max_gpa >> 10));
        return false;
    }
    const int32_t shm = usr::shm_create(_ring, static_cast<size_t>(bytes), abi::kShmLazy);
    _ram = shm > 0 ? reinterpret_cast<uint8_t*>(usr::shm_map(_ring, static_cast<uint32_t>(shm), static_cast<size_t>(bytes))) : nullptr;
    _shm = static_cast<uint32_t>(shm);
    _ram_base = 0;
    if (!_ram) {
        fprintf(stderr, "vrtl: no memory for a guest of %llu KiB\n", static_cast<unsigned long long>(bytes >> 10));
        return false;
    }
    _ram_size = bytes;
    return true;
}

bool Vm::create(uint64_t bytes, bool user, uint64_t base) {
    if (bytes == 0) return false;
    usr::ring_init(_ring);
    if (op(abi::kVmQuery, &_caps) != 0 || _caps.backend == abi::kVmBackendNone) {
        if (base == 0) return create_software(bytes, user);
        fprintf(stderr, "vrtl: this CPU or kernel has no virtualization\n");
        return false;
    }
    // The CPU's own real mode needs Unrestricted Guest: where the kernel has VM86, DOS programs run on that.
    user = user && (_caps.caps & abi::kVmCapUser32);
    if (!user && !(_caps.caps & (abi::kVmCapProtected32 | abi::kVmCapNative))) {
        if (base == 0) return create_software(bytes, false);
        fprintf(stderr, "vrtl: this CPU or kernel has no full-system virtualization\n");
        return false;
    }
    if (user) {
        _caps.backend = abi::kVmBackendVm86;
        _caps.caps &= (abi::kVmCapRealMode | abi::kVmCapUser32 | abi::kVmCapIrqInject | abi::kVmCapIoEvent);
    }
    const bool split = base == 0 && bytes > kPciHole;
    if (!split && bytes > ~uint64_t{0} - base) return false;
    const uint64_t top_gpa = split ? kHighRam + (bytes - kPciHole) : base + bytes;
    if (bytes > ~size_t{0} || top_gpa > _caps.max_gpa || (split && !(_caps.caps & abi::kVmCapLong64))) {
        fprintf(stderr, "vrtl: %s is limited to %llu KiB of memory\n", abi::vm_backend_name(_caps.backend), static_cast<unsigned long long>(_caps.max_gpa >> 10));
        return false;
    }
    const int32_t fd = op(abi::kVmCreate, reinterpret_cast<void*>(user ? uintptr_t{abi::kVmCreateUser32} : 0));
    if (fd < 0) {
        fprintf(stderr, "vrtl: cannot create a VM: error %d%s\n", fd, fd == abi::kErrPerm ? " (only root may)" : "");
        return false;
    }
    _fd = fd;
    const int32_t shm = usr::shm_create(_ring, static_cast<size_t>(bytes), user ? 0u : abi::kShmLazy);
    _ram = shm > 0 ? reinterpret_cast<uint8_t*>(usr::shm_map(_ring, static_cast<uint32_t>(shm), static_cast<size_t>(bytes))) : nullptr;
    _shm = static_cast<uint32_t>(shm);
    _ram_base = base;
    _ram_size = _ram ? bytes : 0;
    bool mapped = _ram != nullptr;
    if (mapped && split) {
        abi::VmMapReq low_req{.gpa = 0, .size = kPciHole, .shm_id = _shm, .flags = abi::kVmMapWritable, .offset = 0};
        abi::VmMapReq hi_req{.gpa = kHighRam, .size = bytes - kPciHole, .shm_id = _shm, .flags = abi::kVmMapWritable, .offset = kPciHole};
        mapped = op(abi::kVmMapMem, &low_req) == 0 && op(abi::kVmMapMem, &hi_req) == 0;
        if (mapped) __atomic_fetch_add(&_map_gen, 1u, __ATOMIC_RELEASE);
    } else if (mapped) {
        mapped = map(base, bytes, true);
    }
    if (!mapped) {
        _ram_size = 0;
        fprintf(stderr, "vrtl: no memory for a guest of %llu KiB\n", static_cast<unsigned long long>(bytes >> 10));
        return false;
    }
    return true;
}

} // namespace vrtl
