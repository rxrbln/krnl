// vrtl: VirtIO 1.x PCI devices, with the registers of legacy ones
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hw/virtio.h"
#include "pci.h"
#include "vm.h"

namespace vrtl {

// One request of the guest: buffers the device reads, then those it writes
class Chain {
public:
    struct Span {
        uint8_t* data;
        uint32_t size;
    };

    // Bytes the device reads or writes
    uint16_t head() const { return _head; }
    size_t readable() const { return _readable; }
    size_t writable() const { return _writable; }
    // Copies from the readable or to the writable bytes at an offset; returns how many there were.
    size_t read(size_t at, void* to, size_t n) const;
    size_t write(size_t at, const void* from, size_t n);
    template <class T> bool get(size_t at, T& v) const { return read(at, &v, sizeof(v)) == sizeof(v); }
    template <class T> bool put(size_t at, const T& v) { return write(at, &v, sizeof(v)) == sizeof(v); }
    // Calls f(data, size) for each piece of n bytes at an offset, until f returns false.
    // Contiguous host-memory spans are coalesced into a single callback.
    template <class F> bool each(bool writable, size_t at, size_t n, F&& f) const {
        uint8_t* run = nullptr;
        size_t run_len = 0;
        for (size_t i = writable ? _first_writable : 0, end = writable ? _count : _first_writable; i < end && n; ++i) {
            const Span& s = span_at(i);
            if (at >= s.size) {
                at -= s.size;
                continue;
            }
            uint8_t* const ptr = s.data + at;
            const size_t part = s.size - at < n ? s.size - at : n;
            n -= part, at = 0;
            if (!part) continue;
            if (run && run + run_len == ptr) {
                run_len += part;
            } else {
                if (run && !f(run, run_len)) return false;
                run = ptr, run_len = part;
            }
        }
        if (run && !f(run, run_len)) return false;
        return n == 0;
    }

private:
    friend class Virtqueue;
    static constexpr size_t kInlineSpans = 16;
    const Span& span_at(size_t i) const { return i < kInlineSpans ? _inline[i] : _extra[i - kInlineSpans]; }
    void clear_spans() {
        _count = 0;
        if (_extra.size()) _extra.clear();
    }
    bool push_span(const Span& s) {
        if (_count < kInlineSpans) {
            _inline[_count++] = s;
            return true;
        }
        if (!_extra.push(s)) return false;
        ++_count;
        return true;
    }

    Span _inline[kInlineSpans]{};
    usr::Vec<Span> _extra;
    size_t _count = 0, _first_writable = 0, _readable = 0, _writable = 0;
    uint16_t _head = 0;
};

// A split virtqueue. Its user locks the mutex.
class alignas(64) Virtqueue {
public:
    static constexpr uint16_t kMax = 256;

    // The next request, or false: none, or the queue is broken
    bool pop(Vm& vm, Chain& chain);
    void unpop(uint16_t n) { _next = static_cast<uint16_t>(_next - n), _avail_cached = false; } // the last ones
    uint16_t popped() const { return _next; }
    // After an unpop() of chains that were too few, popped() of before it: the driver tells of the next one it adds,
    // which the index ask() left may be behind of. True if one came meanwhile.
    bool ask_beyond(Vm& vm, uint16_t seen);
    void push(Vm& vm, const Chain& chain, size_t written) { put(vm, chain.head(), written), publish(vm); }
    // Several at once: the guest sees them at publish().
    void put(Vm& vm, uint16_t head, size_t written);
    void publish(Vm& vm);
    size_t waiting(Vm& vm);
    // Whether the guest shall notify of the next request; true if one waits already
    bool ask(Vm& vm, bool wanted);
    bool wants_irq(Vm& vm); // after push()
    void reset();
    void invalidate() { _desc_ptr = _avail_ptr = _used_ptr = nullptr, _cached_size = 0, _notify_cached = false, _avail_cached = false; }

    mutable Mutex mutex;
    uint64_t desc = 0, avail = 0, used = 0;
    uint16_t size = kMax, vector = hw::kVirtioNoVector;
    bool enabled = false, event_idx = false;
    size_t most_bytes = 16u << 20; // of a request: more is an error of the driver

private:
    bool ensure_rings(Vm& vm);

    uint16_t _next = 0, _used = 0, _told = 0; // _told: the last index an interrupt told of
    uint16_t _notify_val = 0, _avail_idx = 0;
    bool _notify_cached = false, _avail_cached = false;
    uint8_t* _desc_ptr = nullptr;
    uint8_t* _avail_ptr = nullptr;
    uint8_t* _used_ptr = nullptr;
    uint32_t _cached_gen = 0;
    uint16_t _cached_size = 0;
};

class VirtioDevice : public PciDevice {
public:
    VirtioDevice(Vm& vm, const PciId& id, uint64_t features, uint32_t queues);
    ~VirtioDevice() override;

    void port_io(uint32_t at, bool in, uint32_t size, uint32_t& v) final;
    void memory_io(uint32_t at, bool in, uint32_t size, uint32_t& v) final;

protected:
    // Called by a vCPU without locks: hands the queue over to a thread of the device
    virtual void notify(uint32_t queue) = 0;
    virtual void activate() {} // the driver is ready
    virtual void reset() = 0;  // returns once no request is being worked on; running() is false already
    // The device's own registers
    virtual const uint8_t* config(size_t& size) const { return size = 0, nullptr; }
    virtual void config_write(uint32_t /*at*/, uint32_t /*size*/, uint32_t /*v*/) {}
    void config_changed();

    Virtqueue& queue(uint32_t i) { return _queues[i]; }
    const Virtqueue& queue(uint32_t i) const { return _queues[i]; }
    uint32_t queues() const { return _queue_count; }
    bool running() const { return __atomic_load_n(&_status, __ATOMIC_ACQUIRE) & hw::kVirtioStatusDriverOk; }
    bool accepted(uint64_t feature) const { return (__atomic_load_n(&_accepted, __ATOMIC_ACQUIRE) & feature) == feature; }
    void interrupt(uint32_t queue); // if the guest wants one after push(); with the queue locked
    // Split interrupt: prepare under q.mutex, fire outside q.mutex to avoid syscalls/locks while holding q.mutex.
    bool prepare_interrupt(uint32_t queue, uint16_t& vec);
    void fire_interrupt(uint16_t vec);
    void offer(uint64_t features) { _offered |= features; }
    // Optional VirtIO 1.2 shared-memory BAR (VIRTIO_PCI_CAP_SHARED_MEMORY_CFG, cap_type = 8) on BAR 4.
    bool add_shm_region(uint8_t shm_id, uint64_t length);
    // Optional userspace futex doorbell word for in-kernel ioeventfd wakeups (kVmRegisterIoEvent).
    virtual uint32_t* doorbell_word() { return nullptr; }
    void register_ioevents();
    void unregister_ioevents();
    void bar_mapped(uint64_t mem_base, uint32_t port_base, uint64_t shm_base) override;

    Vm& _vm;

private:
    static constexpr uint32_t kPorts = 256, kMemory = 0x8000, kIsr = 0x1000, kDevice = 0x2000, kNotify = 0x3000;
    static constexpr uint32_t kNotifyBytes = 0x1000, kNotifyMultiplier = 4;

    void set_status(uint8_t v);
    void set_legacy_queue(Virtqueue& q, uint32_t page);
    void common(uint32_t at, bool in, uint32_t size, uint32_t& v);
    uint32_t common_read(uint32_t at) const;
    void kick(uint32_t v);
    void config_io(uint32_t at, bool in, uint32_t size, uint32_t& v);
    uint8_t take_isr();
    void raise_isr(uint8_t bit);
    uint16_t set_vector(uint32_t v) const { return static_cast<uint16_t>(v < vectors() ? v : hw::kVirtioNoVector); }

    uint64_t _offered;
    alignas(8) uint64_t _accepted = 0;
    Virtqueue* _queues;
    uint32_t _queue_count;
    mutable Mutex _mutex; // for the registers
    Mutex _isr_mutex;
    Mutex _ioevent_mutex;
    usr::Vec<abi::VmIoEvent> _ioevents;
    uint64_t _ioevent_bar = 0;
    uint32_t _offered_half = 0, _accepted_half = 0;
    uint16_t _selected = 0, _config_vector = hw::kVirtioNoVector;
    uint8_t _status = 0, _isr = 0, _config_gen = 0;
};

} // namespace vrtl
