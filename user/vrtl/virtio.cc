// vrtl: VirtIO 1.x PCI devices, with the registers of legacy ones
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio.h"

#include "libc/string.h"

namespace vrtl {

using namespace hw;

size_t Chain::read(size_t at, void* to, size_t n) const {
    uint8_t* p = static_cast<uint8_t*>(to);
    each(false, at, n, [&](const uint8_t* data, size_t part) { return memcpy(p, data, part), p += part, true; });
    return static_cast<size_t>(p - static_cast<uint8_t*>(to));
}

size_t Chain::write(size_t at, const void* from, size_t n) {
    const uint8_t* p = static_cast<const uint8_t*>(from);
    each(true, at, n, [&](uint8_t* data, size_t part) { return memcpy(data, p, part), p += part, true; });
    return static_cast<size_t>(p - static_cast<const uint8_t*>(from));
}

namespace {

template <class T> T load_at(const uint8_t* base, size_t off) {
    if constexpr (sizeof(T) == 2u) {
        uint16_t v = 0;
        if (((reinterpret_cast<uintptr_t>(base) + off) & 1u) == 0u) {
            v = __atomic_load_n(reinterpret_cast<const uint16_t*>(base + off), __ATOMIC_RELAXED);
        } else {
            __builtin_memcpy(&v, base + off, sizeof(v));
        }
        T out{};
        __builtin_memcpy(&out, &v, sizeof(out));
        return out;
    } else {
        T v{};
        __builtin_memcpy(&v, base + off, sizeof(v));
        return v;
    }
}

template <class T> void store_at(uint8_t* base, size_t off, const T& v) {
    if constexpr (sizeof(T) == 2u) {
        uint16_t raw = 0;
        __builtin_memcpy(&raw, &v, sizeof(raw));
        if (((reinterpret_cast<uintptr_t>(base) + off) & 1u) == 0u) {
            __atomic_store_n(reinterpret_cast<uint16_t*>(base + off), raw, __ATOMIC_RELAXED);
        } else {
            __builtin_memcpy(base + off, &raw, sizeof(raw));
        }
    } else {
        __builtin_memcpy(base + off, &v, sizeof(v));
    }
}

// Snapshots a 16-byte virtqueue descriptor once from guest RAM to prevent TOCTOU compiler re-reads.
VirtqDesc snapshot_desc(const uint8_t* base, size_t off) {
    VirtqDesc d{};
    const uint8_t* const p = base + off;
    if constexpr (sizeof(uintptr_t) == 8) {
        if ((reinterpret_cast<uintptr_t>(p) & 7u) == 0u) {
            uint64_t w[2];
            const uint64_t* const wp = reinterpret_cast<const uint64_t*>(p);
            w[0] = __atomic_load_n(wp, __ATOMIC_RELAXED);
            w[1] = __atomic_load_n(wp + 1, __ATOMIC_RELAXED);
            __builtin_memcpy(&d, w, sizeof(d));
            return d;
        }
    }
    if ((reinterpret_cast<uintptr_t>(p) & 3u) == 0u) {
        uint32_t w[4];
        const uint32_t* const wp = reinterpret_cast<const uint32_t*>(p);
        for (size_t i = 0; i < 4u; ++i) w[i] = __atomic_load_n(wp + i, __ATOMIC_RELAXED);
        __builtin_memcpy(&d, w, sizeof(d));
    } else {
        uint8_t raw[sizeof(VirtqDesc)];
        const volatile uint8_t* const vp = p;
        for (size_t i = 0; i < sizeof(VirtqDesc); ++i) raw[i] = vp[i];
        __builtin_memcpy(&d, raw, sizeof(d));
    }
    return d;
}

} // namespace

void Virtqueue::reset() {
    desc = avail = used = 0;
    size = kMax, vector = kVirtioNoVector;
    enabled = event_idx = false;
    _next = _used = _told = 0;
    invalidate();
}

bool Virtqueue::ensure_rings(Vm& vm) {
    if (!enabled || !size || size > kMax || (size & (size - 1u)) != 0u) return false;
    const uint32_t gen = vm.map_generation();
    if (_desc_ptr && _cached_gen == gen && _cached_size == size) return true;
    const size_t desc_bytes = size * sizeof(VirtqDesc);
    const size_t avail_bytes = kVringEntries + size * 2u + (event_idx ? 2u : 0u);
    const size_t used_bytes = kVringEntries + size * sizeof(VirtqUsedElem) + (event_idx ? 2u : 0u);
    uint8_t* const dp = vm.at(desc, desc_bytes);
    uint8_t* const ap = vm.at(avail, avail_bytes);
    uint8_t* const up = vm.at_write(used, used_bytes);
    if (!dp || !ap || !up) {
        invalidate();
        return false;
    }
    _desc_ptr = dp, _avail_ptr = ap, _used_ptr = up;
    _cached_gen = gen, _cached_size = size;
    _notify_cached = false;
    return true;
}

size_t Virtqueue::waiting(Vm& vm) {
    if (!ensure_rings(vm)) return 0;
    const uint16_t delta = static_cast<uint16_t>(load_at<uint16_t>(_avail_ptr, kVringIdx) - _next);
    return delta <= size ? delta : 0u;
}

bool Virtqueue::pop(Vm& vm, Chain& chain) {
    if (!ensure_rings(vm)) return false;
    if (!_avail_cached || _next == _avail_idx) {
        const uint16_t avail_idx = load_at<uint16_t>(_avail_ptr, kVringIdx);
        const uint16_t delta = static_cast<uint16_t>(avail_idx - _next);
        if (delta == 0u) return false;
        if (delta > size) {
            enabled = false;
            invalidate();
            return false;
        }
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        _avail_idx = avail_idx;
        _avail_cached = true;
    }
    uint16_t at = load_at<uint16_t>(_avail_ptr, kVringEntries + (_next & (size - 1u)) * 2u);
    chain._head = at;
    chain.clear_spans();
    chain._readable = chain._writable = chain._first_writable = 0;
    ++_next;
    const uint8_t* table_ptr = _desc_ptr;
    uint32_t entries = size;
    bool indirect = false;
    constexpr uint32_t kMaxIndirect = 1024u;
    for (uint32_t n = 0; n < entries && at < entries; ++n) { // a longer one is a loop
        const VirtqDesc d = snapshot_desc(table_ptr, at * sizeof(VirtqDesc));
        const uint64_t d_addr = d.addr;
        const uint32_t d_len = d.len;
        const uint16_t d_flags = d.flags;
        const uint16_t d_next = d.next;
        if (d_len > 0u && d_addr > ~uint64_t{0} - d_len) break;
        if (d_flags & kVringDescFIndirect) {
            if (indirect || n != 0u || (d_flags & (kVringDescFNext | kVringDescFWrite)) || d_len == 0u || d_len % sizeof(VirtqDesc) || d_len / sizeof(VirtqDesc) > kMaxIndirect) break;
            const uint8_t* const ip = vm.at(d_addr, d_len);
            if (!ip) break;
            indirect = true;
            table_ptr = ip, entries = d_len / sizeof(VirtqDesc);
            at = 0, n = ~0u;
            continue;
        }
        if (d_len > most_bytes || chain._readable + chain._writable > most_bytes - d_len) break;
        const bool writable = (d_flags & kVringDescFWrite) != 0u;
        uint8_t* data = (writable && d_len > 0u) ? vm.at_write(d_addr, d_len) : vm.at(d_addr, d_len);
        if (!data || (!writable && chain._writable) || !chain.push_span({data, d_len})) break;
        (writable ? chain._writable : chain._readable) += d_len;
        if (!writable) chain._first_writable = chain._count;
        if (!(d_flags & kVringDescFNext)) return true;
        at = d_next;
    }
    enabled = false;
    invalidate();
    return false;
}

void Virtqueue::put(Vm& vm, uint16_t head, size_t written) {
    if (!ensure_rings(vm)) return;
    store_at(_used_ptr, kVringEntries + (_used++ & (size - 1u)) * sizeof(VirtqUsedElem), VirtqUsedElem{head, static_cast<uint32_t>(written)});
}

void Virtqueue::publish(Vm& vm) {
    if (!ensure_rings(vm)) return;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    store_at(_used_ptr, kVringIdx, _used);
}

bool Virtqueue::ask(Vm& vm, bool wanted) {
    if (!ensure_rings(vm)) return false;
    bool wrote = false;
    if (event_idx) {
        const uint16_t target = wanted ? _next : static_cast<uint16_t>(_next - 1u);
        if (!_notify_cached || _notify_val != target) {
            store_at(_used_ptr, kVringEntries + size * sizeof(VirtqUsedElem), target);
            _notify_val = target;
            _notify_cached = true;
            wrote = true;
        }
    } else {
        const uint16_t flags = wanted ? uint16_t{0} : kVringUsedNoNotify;
        if (!_notify_cached || _notify_val != flags) {
            store_at(_used_ptr, 0, flags);
            _notify_val = flags;
            _notify_cached = true;
            wrote = true;
        }
    }
    if (!wanted) return false;
    if (wrote) __atomic_thread_fence(__ATOMIC_SEQ_CST);
    else __atomic_thread_fence(__ATOMIC_ACQUIRE);
    return static_cast<uint16_t>(load_at<uint16_t>(_avail_ptr, kVringIdx) - _next) != 0;
}

bool Virtqueue::ask_beyond(Vm& vm, uint16_t seen) {
    if (!ensure_rings(vm)) return false;
    if (event_idx) {
        if (!_notify_cached || _notify_val != seen) {
            store_at(_used_ptr, kVringEntries + size * sizeof(VirtqUsedElem), seen);
            _notify_val = seen;
            _notify_cached = true;
        }
    } else if (!_notify_cached || _notify_val != 0u) {
        store_at(_used_ptr, 0, uint16_t{0});
        _notify_val = 0u;
        _notify_cached = true;
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    return load_at<uint16_t>(_avail_ptr, kVringIdx) != seen;
}

bool Virtqueue::wants_irq(Vm& vm) {
    const uint16_t old = _told;
    if (!ensure_rings(vm) || old == _used) return false;
    _told = _used;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (!event_idx) return !(load_at<uint16_t>(_avail_ptr, 0) & kVringAvailNoInterrupt);
    return vring_need_event(load_at<uint16_t>(_avail_ptr, kVringEntries + size * 2u), _used, old);
}

VirtioDevice::VirtioDevice(Vm& vm, const PciId& id, uint64_t features, uint32_t queues)
    : PciDevice(id, kPorts, kMemory, queues + 1u), _vm(vm), _offered(features | kVirtioFVersion1 | kVirtioFIndirect | kVirtioFEventIdx), _queues(new Virtqueue[queues]), _queue_count(queues) {
    auto capability = [this](VirtioPciCapType type, uint8_t bar, uint32_t offset, uint32_t length, uint32_t mult = 0u) {
        struct [[gnu::packed]] {
            VirtioPciCap cap;
            uint32_t notify_multiplier;
        } c{{kPciCapVendor, 0, static_cast<uint8_t>(type == kVirtioCapNotify ? sizeof(c) : sizeof(c.cap)), type, bar, 0, 0, offset, length}, mult};
        add_capability(&c, c.cap.bytes);
    };
    capability(kVirtioCapCommon, 1, 0, kVirtioCommonBytes);
    capability(kVirtioCapIsr, 1, kIsr, 1);
    capability(kVirtioCapDevice, 1, kDevice, 0x1000);
    // MMIO BAR 1 notify first with multiplier = 4 so each queue q has doorbell notify_base + q * 4 (ioeventfd-friendly).
    capability(kVirtioCapNotify, 1, kNotify, kNotifyBytes, kNotifyMultiplier);
    capability(kVirtioCapNotify, 0, kVirtioLegacyNotify, 2, 0u);
}

VirtioDevice::~VirtioDevice() {
    unregister_ioevents();
    delete[] _queues;
}

bool VirtioDevice::add_shm_region(uint8_t shm_id, uint64_t length) {
    if (!add_shm_bar(length)) return false;
    struct [[gnu::packed]] VirtioPciCap64 {
        VirtioPciCap cap;
        uint32_t offset_hi;
        uint32_t length_hi;
    } c{
        {kPciCapVendor, 0, static_cast<uint8_t>(sizeof(VirtioPciCap64)), kVirtioCapShm, 4u, shm_id, 0u, 0u, static_cast<uint32_t>(length)},
        0u,
        static_cast<uint32_t>(length >> 32),
    };
    static_assert(sizeof(VirtioPciCap64) == 24u);
    return add_capability(&c, sizeof(c)) != 0u;
}

void VirtioDevice::unregister_ioevents() {
    Guard guard(_ioevent_mutex);
    for (abi::VmIoEvent ev : _ioevents) {
        ev.flags |= abi::kIoEventUnregister;
        (void)_vm.register_ioevent(ev);
    }
    _ioevents.clear();
    _ioevent_bar = 0u;
}

void VirtioDevice::register_ioevents() {
    if ((_vm.caps().caps & abi::kVmCapIoEvent) == 0u) return;
    uint32_t* const db = doorbell_word();
    if (!db) return;
    const uint64_t base = mem_bar();
    Guard guard(_ioevent_mutex);
    if (base == 0u) {
        for (abi::VmIoEvent ev : _ioevents) {
            ev.flags |= abi::kIoEventUnregister;
            (void)_vm.register_ioevent(ev);
        }
        _ioevents.clear();
        _ioevent_bar = 0u;
        return;
    }
    if (base == _ioevent_bar && _ioevents.size() != 0u) return;
    for (abi::VmIoEvent ev : _ioevents) {
        ev.flags |= abi::kIoEventUnregister;
        (void)_vm.register_ioevent(ev);
    }
    _ioevents.clear();
    _ioevent_bar = base;
    for (uint32_t q = 0; q < _queue_count; ++q) {
        const uint32_t off = q * kNotifyMultiplier;
        if (off >= kNotifyBytes) break;
        abi::VmIoEvent ev{};
        ev.addr = base + kNotify + off;
        ev.size = 0u; // match 2-byte or 4-byte MMIO writes
        ev.flags = abi::kIoEventMmio;
        ev.datamatch = 0u;
        ev.futex_va = reinterpret_cast<uintptr_t>(db);
        if (_vm.register_ioevent(ev)) (void)_ioevents.push(ev);
    }
}

void VirtioDevice::bar_mapped(uint64_t mem_base, uint32_t, uint64_t) {
    if (mem_base == 0u) unregister_ioevents();
    else if (running()) register_ioevents();
}

uint8_t VirtioDevice::take_isr() {
    Guard guard(_isr_mutex);
    const uint8_t v = __atomic_exchange_n(&_isr, uint8_t{0}, __ATOMIC_ACQ_REL);
    set_line(false);
    return v;
}

void VirtioDevice::raise_isr(uint8_t bit) {
    if (__builtin_expect((__atomic_load_n(&_isr, __ATOMIC_ACQUIRE) & bit) != 0u, 1)) return;
    Guard guard(_isr_mutex);
    const uint8_t prev = __atomic_fetch_or(&_isr, bit, __ATOMIC_ACQ_REL);
    if (prev == 0u) set_line(true);
}

bool VirtioDevice::prepare_interrupt(uint32_t i, uint16_t& vec) {
    Virtqueue& q = _queues[i];
    if (!q.wants_irq(_vm)) return false;
    vec = q.vector;
    return true;
}

void VirtioDevice::fire_interrupt(uint16_t vec) {
    if (msix_enabled()) message(vec);
    else raise_isr(kVirtioIsrQueue);
}

void VirtioDevice::interrupt(uint32_t i) {
    uint16_t vec = 0;
    if (prepare_interrupt(i, vec)) fire_interrupt(vec);
}

void VirtioDevice::config_changed() {
    __atomic_add_fetch(&_config_gen, uint8_t{1}, __ATOMIC_RELEASE);
    if (!running()) return;
    if (msix_enabled()) message(__atomic_load_n(&_config_vector, __ATOMIC_RELAXED));
    else raise_isr(kVirtioIsrConfig);
}

void VirtioDevice::set_status(uint8_t v) {
    if (v == 0) {
        __atomic_store_n(&_status, uint8_t{0}, __ATOMIC_SEQ_CST);
        unregister_ioevents();
        reset();
        for (uint32_t i = 0; i < _queue_count; ++i) {
            Guard guard(_queues[i].mutex);
            _queues[i].reset();
        }
        __atomic_store_n(&_accepted, uint64_t{0}, __ATOMIC_RELEASE);
        _selected = 0;
        __atomic_store_n(&_config_vector, kVirtioNoVector, __ATOMIC_RELAXED);
        __atomic_store_n(&_config_gen, uint8_t{0}, __ATOMIC_RELAXED);
        take_isr();
        return;
    }
    const uint64_t acc = __atomic_load_n(&_accepted, __ATOMIC_RELAXED);
    if ((v & kVirtioStatusFeaturesOk) && !(_status & kVirtioStatusFeaturesOk) && ((acc & ~_offered) || !(acc & kVirtioFVersion1))) v &= static_cast<uint8_t>(~kVirtioStatusFeaturesOk);
    if ((acc & ~_offered) != 0u) v &= static_cast<uint8_t>(~(kVirtioStatusFeaturesOk | kVirtioStatusDriverOk));
    const bool starts = (v & kVirtioStatusDriverOk) && !(_status & kVirtioStatusDriverOk);
    for (uint32_t i = 0; starts && i < _queue_count; ++i) {
        Guard guard(_queues[i].mutex);
        _queues[i].event_idx = accepted(kVirtioFEventIdx);
        _queues[i].invalidate();
    }
    __atomic_store_n(&_status, v, __ATOMIC_SEQ_CST);
    if (starts) {
        register_ioevents();
        activate();
    }
}

// The rings follow each other, the used one on the next page.
void VirtioDevice::set_legacy_queue(Virtqueue& q, uint32_t page) {
    Guard guard(q.mutex);
    if (q.enabled && page != 0) return;
    if (page == 0) {
        q.reset();
        return;
    }
    q.desc = static_cast<uint64_t>(page) * kVringPage;
    q.avail = q.desc + q.size * sizeof(VirtqDesc);
    q.used = (q.avail + kVringEntries + (q.size + 1u) * 2u + kVringPage - 1u) & ~uint64_t{kVringPage - 1u};
    q.event_idx = accepted(kVirtioFEventIdx);
    q.enabled = true;
    q.invalidate();
}

void VirtioDevice::config_io(uint32_t at, bool in, uint32_t size, uint32_t& v) {
    if (!size || size > 4u) return;
    if (!in) return config_write(at, size, v);
    size_t n = 0;
    const uint8_t* c = config(n);
    v = 0;
    for (uint32_t i = 0; i < size && at + i < n; ++i) v |= static_cast<uint32_t>(c[at + i]) << i * 8u;
}

void VirtioDevice::kick(uint32_t v) {
    if ((v & 0xFFFFu) < _queue_count && running()) notify(v & 0xFFFFu);
}

void VirtioDevice::port_io(uint32_t at, bool in, uint32_t size, uint32_t& v) {
    if (at == kVirtioLegacyNotify && !in) return kick(v);
    Guard guard(_mutex);
    const uint32_t first = msix_enabled() ? kVirtioLegacyMsixConfig : kVirtioLegacyConfig;
    if (at >= first) return config_io(at - first, in, size, v);
    Virtqueue* q = _selected < _queue_count ? &_queues[_selected] : nullptr;
    if (in) {
        switch (at) {
        case kVirtioLegacyDevFeatures: v = static_cast<uint32_t>(_offered); break;
        case kVirtioLegacyDrvFeatures: v = static_cast<uint32_t>(__atomic_load_n(&_accepted, __ATOMIC_RELAXED)); break;
        case kVirtioLegacyQueuePfn:
            if (q) {
                Guard qguard(q->mutex);
                v = static_cast<uint32_t>(q->desc / kVringPage);
            } else {
                v = 0;
            }
            break;
        case kVirtioLegacyQueueSize:
            if (q) {
                Guard qguard(q->mutex);
                v = q->size;
            } else {
                v = 0;
            }
            break;
        case kVirtioLegacyQueueSel: v = _selected; break;
        case kVirtioLegacyStatus: v = _status; break;
        case kVirtioLegacyIsr: v = take_isr(); break;
        case kVirtioLegacyConfigVector: v = __atomic_load_n(&_config_vector, __ATOMIC_RELAXED); break;
        case kVirtioLegacyQueueVector:
            if (q) {
                Guard qguard(q->mutex);
                v = q->vector;
            } else {
                v = kVirtioNoVector;
            }
            break;
        default: v = 0; break;
        }
        return;
    }
    switch (at) {
    case kVirtioLegacyDrvFeatures:
        if (!(_status & (kVirtioStatusFeaturesOk | kVirtioStatusDriverOk)))
            __atomic_store_n(&_accepted, uint64_t{v} & _offered, __ATOMIC_RELEASE);
        break;
    case kVirtioLegacyQueuePfn:
        if (q) set_legacy_queue(*q, v);
        break;
    case kVirtioLegacyQueueSel: _selected = static_cast<uint16_t>(v); break;
    case kVirtioLegacyStatus: set_status(static_cast<uint8_t>(v)); break;
    case kVirtioLegacyConfigVector: __atomic_store_n(&_config_vector, set_vector(v & 0xFFFFu), __ATOMIC_RELAXED); break;
    case kVirtioLegacyQueueVector:
        if (q) {
            Guard qguard(q->mutex);
            q->vector = set_vector(v & 0xFFFFu);
        }
        break;
    default: break;
    }
}

uint32_t VirtioDevice::common_read(uint32_t at) const {
    const Virtqueue* q = _selected < _queue_count ? &_queues[_selected] : nullptr;
    switch (at) {
    case kVirtioCommonDevFeatureSel: return _offered_half;
    case kVirtioCommonDevFeature: return _offered_half < 2 ? static_cast<uint32_t>(_offered >> _offered_half * 32u) : 0;
    case kVirtioCommonDrvFeatureSel: return _accepted_half;
    case kVirtioCommonDrvFeature: return _accepted_half < 2 ? static_cast<uint32_t>(__atomic_load_n(&_accepted, __ATOMIC_RELAXED) >> _accepted_half * 32u) : 0;
    case kVirtioCommonMsix: return __atomic_load_n(&_config_vector, __ATOMIC_RELAXED);
    case kVirtioCommonQueues: return _queue_count;
    case kVirtioCommonStatus: return _status;
    case kVirtioCommonGeneration: return __atomic_load_n(&_config_gen, __ATOMIC_ACQUIRE);
    case kVirtioCommonQueueSel: return _selected;
    default: break;
    }
    if (!q) return 0;
    Guard qguard(q->mutex);
    switch (at) {
    case kVirtioCommonQueueSize: return q->size;
    case kVirtioCommonQueueMsix: return q->vector;
    case kVirtioCommonQueueEnable: return q->enabled;
    case kVirtioCommonQueueNotify: return _selected;
    case kVirtioCommonQueueDesc: return static_cast<uint32_t>(q->desc);
    case kVirtioCommonQueueDesc + 4u: return static_cast<uint32_t>(q->desc >> 32);
    case kVirtioCommonQueueAvail: return static_cast<uint32_t>(q->avail);
    case kVirtioCommonQueueAvail + 4u: return static_cast<uint32_t>(q->avail >> 32);
    case kVirtioCommonQueueUsed: return static_cast<uint32_t>(q->used);
    case kVirtioCommonQueueUsed + 4u: return static_cast<uint32_t>(q->used >> 32);
    default: return 0;
    }
}

void VirtioDevice::common(uint32_t at, bool in, uint32_t size, uint32_t& v) {
    if (!size || size > 4u) return;
    if (in) {
        const uint32_t word = common_read(at);
        v = size == 4 ? word : word & ((1u << size * 8u) - 1u);
        return;
    }
    Virtqueue* q = _selected < _queue_count ? &_queues[_selected] : nullptr;
    auto half = [&](uint64_t& address) { address = at & 4u ? (address & 0xFFFFFFFFu) | static_cast<uint64_t>(v) << 32 : (address & ~0xFFFFFFFFull) | v; };
    switch (at) {
    case kVirtioCommonDevFeatureSel: _offered_half = v; return;
    case kVirtioCommonDrvFeatureSel: _accepted_half = v; return;
    case kVirtioCommonDrvFeature:
        if (_accepted_half < 2 && !(_status & (kVirtioStatusFeaturesOk | kVirtioStatusDriverOk))) {
            const uint64_t cur = __atomic_load_n(&_accepted, __ATOMIC_RELAXED);
            const uint64_t next = _accepted_half ? (cur & 0xFFFFFFFFu) | static_cast<uint64_t>(v) << 32 : (cur & ~0xFFFFFFFFull) | v;
            __atomic_store_n(&_accepted, next & _offered, __ATOMIC_RELEASE);
        }
        return;
    case kVirtioCommonMsix: __atomic_store_n(&_config_vector, set_vector(v & 0xFFFFu), __ATOMIC_RELAXED); return;
    case kVirtioCommonStatus: set_status(static_cast<uint8_t>(v)); return;
    case kVirtioCommonQueueSel: _selected = static_cast<uint16_t>(v); return;
    default: break;
    }
    if (!q) return;
    Guard qguard(q->mutex);
    if (at == kVirtioCommonQueueMsix) q->vector = set_vector(v & 0xFFFFu);
    if (q->enabled) return;
    switch (at) {
    case kVirtioCommonQueueSize:
        if (v != 0 && v <= Virtqueue::kMax && !(v & (v - 1u))) q->size = static_cast<uint16_t>(v), q->invalidate();
        break;
    case kVirtioCommonQueueEnable:
        q->event_idx = accepted(kVirtioFEventIdx);
        q->enabled = (v == 1u) && (q->desc & 15u) == 0u && (q->avail & 1u) == 0u && (q->used & 3u) == 0u && q->desc != 0u;
        q->invalidate();
        break;
    case kVirtioCommonQueueDesc:
    case kVirtioCommonQueueDesc + 4u: half(q->desc); q->invalidate(); break;
    case kVirtioCommonQueueAvail:
    case kVirtioCommonQueueAvail + 4u: half(q->avail); q->invalidate(); break;
    case kVirtioCommonQueueUsed:
    case kVirtioCommonQueueUsed + 4u: half(q->used); q->invalidate(); break;
    default: break;
    }
}

void VirtioDevice::memory_io(uint32_t at, bool in, uint32_t size, uint32_t& v) {
    if (in) v = 0;
    if (at == kIsr && in) {
        v = take_isr();
        return;
    }
    if (at >= kNotify && at < kNotify + kNotifyBytes && !in) {
        const uint32_t off = at - kNotify;
        return kick(off == 0u ? (v & 0xFFFFu) : (off / kNotifyMultiplier));
    }
    Guard guard(_mutex);
    if (at >= kDevice) config_io(at - kDevice, in, size, v);
    else if (at < kVirtioCommonBytes) common(at, in, size, v);
}

} // namespace vrtl
