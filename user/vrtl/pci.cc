// vrtl: the PCI bus and its devices
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pci.h"

#include "abi/pci.h"
#include "libc/string.h"

namespace vrtl {

using namespace hw;

constexpr uint32_t kCommandBits = abi::kPciCmdIoSpace | abi::kPciCmdMemSpace | abi::kPciCmdBusMaster | abi::kPciCmdIntxOff;
constexpr uint32_t kStatusIntx = 1u << 3, kStatusCaps = 1u << 4, kBarIo = 1u, kBarMem64 = 4u, kBarMem64Pref = 4u | 8u, kPinA = 1u;
constexpr uint32_t kPciRegBar4 = abi::kPciRegBar0 + 16u, kPciRegBar5 = abi::kPciRegBar0 + 20u;
constexpr uint8_t kIrqs[] = {10, 9, 15, 3}; // keep ISA IRQ 5 (SB16), 7 (LPT1/SB16), 11 (GUS) free and edge-triggered
constexpr uint32_t kHostBridge = 0x12378086, kHostBridgeClass = 0x06000002; // as the 440FX
constexpr uint32_t kPendingBits = 2048; // from the MSI-X table on

PciDevice::PciDevice(const PciId& id, uint32_t ports, uint32_t memory, uint32_t vectors) : _ports(ports), _memory(memory), _table_at(memory / 2u) {
    set32(abi::kPciRegVendorId, id.vendor | static_cast<uint32_t>(id.device) << 16);
    set32(abi::kPciRegCommand, kStatusCaps << 16);
    set32(abi::kPciRegClassRev, static_cast<uint32_t>(id.cls) << 24 | static_cast<uint32_t>(id.sub) << 16 | id.revision);
    set32(abi::kPciRegSubsys, id.vendor | static_cast<uint32_t>(id.subsystem) << 16);
    set32(abi::kPciRegIrq, kPinA << 8);
    _table.resize(vectors), _pending.resize(vectors);
    for (MsixEntry& e : _table) e.control = kMsixEntryMasked;
    constexpr uint32_t kMaxVectors = kPendingBits / sizeof(MsixEntry);
    if (vectors > 0u) {
        const uint32_t cap_vecs = vectors <= kMaxVectors ? vectors : kMaxVectors;
        if (cap_vecs < vectors) _table.resize(cap_vecs), _pending.resize(cap_vecs);
        const uint32_t msix[] = {kPciCapMsix | (cap_vecs - 1u) << 16, _table_at | 1u, (_table_at + kPendingBits) | 1u};
        _msix_at = add_capability(msix, kMsixCapBytes);
    }
}

uint32_t PciDevice::add_capability(const void* bytes, uint32_t n) {
    const uint32_t at = _next_capability;
    if (n < 2u || n > kConfigBytes - at) return 0;
    memcpy(_config + at, bytes, n);
    _config[at + 1u] = 0;
    _config[_last_capability ? _last_capability + 1u : abi::kPciRegCapPtr] = static_cast<uint8_t>(at);
    _last_capability = at;
    _next_capability = (at + n + 3u) & ~3u;
    return at;
}

bool PciDevice::add_shm_bar(uint64_t size) {
    if (size < 4096u || (size & (size - 1u)) != 0u || _shm_size != 0u) return false;
    _shm_size = size;
    set32(kPciRegBar4, kBarMem64Pref);
    set32(kPciRegBar5, 0u);
    return true;
}

uint16_t PciDevice::vendor_id() const { return static_cast<uint16_t>(get32(abi::kPciRegVendorId)); }

uint16_t PciDevice::device_id() const { return static_cast<uint16_t>(get32(abi::kPciRegVendorId) >> 16); }

void PciDevice::disable_msix() {
    if (!_msix_at) return;
    uint32_t prev = abi::kPciRegCapPtr;
    for (uint8_t cur = _config[prev]; cur && cur + 1u < kConfigBytes; prev = cur + 1u, cur = _config[prev]) {
        if (cur == _msix_at) {
            _config[prev] = _config[cur + 1u];
            if (_last_capability == _msix_at) _last_capability = prev == abi::kPciRegCapPtr ? 0u : prev - 1u;
            break;
        }
    }
    if (_config[abi::kPciRegCapPtr] == 0) set32(abi::kPciRegCommand, get32(abi::kPciRegCommand) & ~(kStatusCaps << 16));
    memset(_config + _msix_at, 0, kMsixCapBytes);
    _msix_at = 0;
    __atomic_store_n(&_msix_control, uint16_t{0}, __ATOMIC_SEQ_CST);
    _table.clear();
    _pending.clear();
}

void PciDevice::assign(IrqSink& sink, uint16_t port, uint32_t memory, uint8_t irq, bool msix, uint64_t shm) {
    _sink = &sink;
    _irq_line = irq;
    if (!msix) disable_msix();
    config_write(abi::kPciRegBar0, port, ~0u);
    config_write(abi::kPciRegBar1, memory, ~0u);
    if (_shm_size && shm) {
        config_write(kPciRegBar4, static_cast<uint32_t>(shm), ~0u);
        config_write(kPciRegBar5, static_cast<uint32_t>(shm >> 32), ~0u);
    }
    config_write(abi::kPciRegIrq, irq, 0xFFu);
    config_write(abi::kPciRegCommand, abi::kPciCmdIoSpace | abi::kPciCmdMemSpace | abi::kPciCmdBusMaster, 0xFFFFu);
}

uint32_t PciDevice::config_read(uint32_t reg) const {
    if (reg > kConfigBytes - 4u || (reg & 3u)) return ~0u;
    return get32(reg) | (reg == abi::kPciRegCommand && irq() ? kStatusIntx << 16 : 0u);
}

void PciDevice::config_write(uint32_t reg, uint32_t v, uint32_t mask) {
    if (reg > kConfigBytes - 4u || (reg & 3u)) return;
    const uint64_t prev_mem = mem_bar(), prev_shm = shm_bar();
    const uint32_t prev_port = io_bar();
    const uint32_t old = get32(reg);
    v = (old & ~mask) | (v & mask);
    if (reg == abi::kPciRegCommand) set32(reg, (old & 0xFFFF0000u) | (v & kCommandBits));
    else if (reg == abi::kPciRegBar0) set32(reg, (v & 0xFFFFu & ~(_ports - 1u)) | kBarIo);
    else if (reg == abi::kPciRegBar1) set32(reg, (v & ~(_memory - 1u)) | kBarMem64);
    else if (reg == abi::kPciRegBar1 + 4u) set32(reg, v); // upper 32 bits of 64-bit BAR1
    else if (_shm_size && reg == kPciRegBar4) set32(reg, (v & static_cast<uint32_t>(~(_shm_size - 1u))) | kBarMem64Pref);
    else if (_shm_size && reg == kPciRegBar5) set32(reg, v & static_cast<uint32_t>(~((_shm_size - 1u) >> 32)));
    else if (reg == abi::kPciRegIrq) set32(reg, (old & ~0xFFu) | (v & 0xFFu));
    else if (_msix_at && reg == _msix_at) {
        constexpr uint32_t kWritable = kMsixEnable | kMsixMaskAll;
        const uint32_t next = (old & ~(kWritable << 16)) | (v & kWritable << 16);
        set32(reg, next);
        {
            Guard guard(_table_mutex);
            __atomic_add_fetch(&_table_seq, 1u, __ATOMIC_ACQ_REL);
            __atomic_thread_fence(__ATOMIC_RELEASE);
            __atomic_store_n(&_msix_control, static_cast<uint16_t>((next >> 16) & kWritable), __ATOMIC_SEQ_CST);
            __atomic_add_fetch(&_table_seq, 1u, __ATOMIC_RELEASE);
        }
        send_pending();
        if (_sink) _sink->lines_changed();
    }
    const uint32_t command = get32(abi::kPciRegCommand);
    const uint32_t next_port = command & abi::kPciCmdIoSpace ? get32(abi::kPciRegBar0) & ~kBarIo : 0u;
    __atomic_store_n(&_port_base, next_port, __ATOMIC_RELEASE);
    const bool mem_on = (command & abi::kPciCmdMemSpace) != 0;
    const uint32_t next_mem_hi = mem_on ? get32(abi::kPciRegBar1 + 4u) : 0u;
    const uint32_t next_mem_lo = mem_on ? get32(abi::kPciRegBar1) & ~0xFu : 0u;
    __atomic_store_n(&_mem_hi, next_mem_hi, __ATOMIC_RELEASE);
    __atomic_store_n(&_mem_lo, next_mem_lo, __ATOMIC_RELEASE);
    uint32_t next_shm_hi = 0u, next_shm_lo = 0u;
    if (mem_on && _shm_size) {
        const uint32_t lo = get32(kPciRegBar4) & ~0xFu;
        const uint32_t hi = get32(kPciRegBar5);
        // Ignore PCI size-probing writes (~0) where the aligned base would wrap past 64-bit space.
        const uint64_t addr = (static_cast<uint64_t>(hi) << 32) | lo;
        if (addr != 0u && addr <= ~uint64_t{0} - _shm_size) {
            next_shm_hi = hi;
            next_shm_lo = lo;
        }
    }
    __atomic_store_n(&_shm_hi, next_shm_hi, __ATOMIC_RELEASE);
    __atomic_store_n(&_shm_lo, next_shm_lo, __ATOMIC_RELEASE);
    const uint64_t next_mem = (static_cast<uint64_t>(next_mem_hi) << 32) | next_mem_lo;
    const uint64_t next_shm = (static_cast<uint64_t>(next_shm_hi) << 32) | next_shm_lo;
    if (next_mem != prev_mem || next_port != prev_port || next_shm != prev_shm) bar_mapped(next_mem, next_port, next_shm);
}

void PciDevice::set_line(bool on) {
    if (__atomic_exchange_n(&_line, on, __ATOMIC_SEQ_CST) != on && _sink) _sink->lines_changed();
}

void PciDevice::message(uint32_t vector) {
    if (!_sink || vector >= _table.size()) return;
    // Lock-free seqlock fast path for unmasked MSI-X delivery (avoids _table_mutex on every VirtIO/NVMe IRQ).
    for (uint32_t tries = 0; tries < 4u; ++tries) {
        const uint32_t seq0 = __atomic_load_n(&_table_seq, __ATOMIC_ACQUIRE);
        if (seq0 & 1u) continue;
        const uint16_t ctrl = __atomic_load_n(&_msix_control, __ATOMIC_ACQUIRE);
        const uint32_t e_ctrl = __atomic_load_n(&_table[vector].control, __ATOMIC_RELAXED);
        const uint32_t lo = __atomic_load_n(&_table[vector].address_low, __ATOMIC_RELAXED);
        const uint32_t hi = __atomic_load_n(&_table[vector].address_high, __ATOMIC_RELAXED);
        const uint32_t data = __atomic_load_n(&_table[vector].data, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&_table_seq, __ATOMIC_RELAXED) != seq0) continue;
        if ((e_ctrl & kMsixEntryMasked) || (ctrl & (kMsixEnable | kMsixMaskAll)) != kMsixEnable) break;
        _sink->message(static_cast<uint64_t>(hi) << 32 | lo, data);
        return;
    }
    MsixEntry e{};
    {
        Guard guard(_table_mutex);
        e = _table[vector];
        if (!(_msix_control & kMsixEnable)) return;
        if ((e.control & kMsixEntryMasked) || (_msix_control & kMsixMaskAll)) {
            _pending[vector] = 1;
            return;
        }
    }
    _sink->message(static_cast<uint64_t>(e.address_high) << 32 | e.address_low, e.data);
}

void PciDevice::send_pending() {
    for (uint32_t i = 0; i < _table.size(); ++i) {
        bool send = false;
        {
            Guard guard(_table_mutex);
            send = _pending[i] && !(_table[i].control & kMsixEntryMasked) && (_msix_control & (kMsixEnable | kMsixMaskAll)) == kMsixEnable;
            if (send) _pending[i] = 0;
        }
        if (send) message(i);
    }
}

void PciDevice::table_io(uint32_t at, bool in, uint32_t size, uint32_t& v) {
    if (in) v = 0;
    if (size != 4 || at % 4u) return;
    if (at >= kPendingBits) {
        if (!in) return;
        const uint32_t pba_off = at - kPendingBits;
        if (pba_off >= (_pending.size() + 7u) / 8u) return;
        Guard guard(_table_mutex);
        for (uint32_t i = 0, first = pba_off * 8u; i < 32u && first + i < _pending.size(); ++i) v |= static_cast<uint32_t>(_pending[first + i]) << i;
        return;
    }
    const uint32_t entry_idx = at / sizeof(MsixEntry);
    const uint32_t field_idx = (at % sizeof(MsixEntry)) / 4u;
    if (entry_idx >= _table.size()) return;
    bool unmasked = false;
    {
        Guard guard(_table_mutex);
        uint32_t& word = reinterpret_cast<uint32_t*>(&_table[entry_idx])[field_idx];
        if (in) v = word;
        else {
            __atomic_add_fetch(&_table_seq, 1u, __ATOMIC_ACQ_REL);
            __atomic_thread_fence(__ATOMIC_RELEASE);
            __atomic_store_n(&word, v, __ATOMIC_RELAXED);
            __atomic_add_fetch(&_table_seq, 1u, __ATOMIC_RELEASE);
            unmasked = (field_idx == 3u) && !(v & kMsixEntryMasked) && _pending[entry_idx];
        }
    }
    if (unmasked) send_pending();
}

uint8_t PciBus::irq_of(uint32_t slot) { return kIrqs[(slot - 1u) % sizeof(kIrqs)]; }

bool PciBus::add(PciDevice& device) {
    if (device._ports > kPortsPerDevice || device._memory > kMemoryPerDevice) return false;
    return _devices.size() < kLastSlot && _devices.push(&device);
}

void PciBus::set_msix(bool on) {
    _msix = on;
    if (!on)
        for (PciDevice* d : _devices) d->disable_msix();
}

uint64_t PciBus::allocate_shm_bar(uint64_t size) {
    if (size < 4096u || (size & (size - 1u)) != 0u) return 0u;
    if (_shm_cursor == 0u) {
        _shm_cursor = static_cast<uint64_t>(_memory) + memory_bytes();
        _shm_end = (_first_irq == 0 && _memory == kMemory) ? kMemoryEnd : _shm_cursor;
    }
    if (_shm_cursor > ~uint64_t{0} - (size - 1u)) return 0u;
    const uint64_t aligned = (_shm_cursor + size - 1u) & ~(size - 1u);
    if (aligned > _shm_end || size > _shm_end - aligned) return 0u;
    _shm_cursor = aligned + size;
    return aligned;
}

void PciBus::connect(IrqSink& sink) {
    _shm_cursor = static_cast<uint64_t>(_memory) + memory_bytes();
    _shm_end = (_first_irq == 0 && _memory == kMemory) ? kMemoryEnd : _shm_cursor;
    for (uint32_t n = 0; n < _devices.size(); ++n) {
        const uint8_t irq = irq_for(n + 1u);
        const uint64_t shm = _devices[n]->_shm_size ? allocate_shm_bar(_devices[n]->_shm_size) : 0u;
        _devices[n]->assign(sink, static_cast<uint16_t>(kFirstPort + n * kPortsPerDevice), _memory + n * kMemoryPerDevice, irq, _msix, shm);
        if (!_first_irq) _level_irqs |= static_cast<uint16_t>(1u << irq);
    }
}

void PciBus::config(uint32_t at, bool in, uint32_t size, uint32_t& v) {
    if (!size || size > 4u || at >= 4u) return;
    const uint32_t eff_size = size <= 4u - at ? size : 4u - at;
    const uint32_t reg = _address & 0xFCu, slot = _address >> 11 & 31u, shift = at * 8u;
    if (!(_address & kPciConfigEnable) || (_address & 0x00FF0700u) != 0 || slot > _devices.size()) return; // bus 0, function 0
    if (slot == 0) {
        if (in) v = (reg == abi::kPciRegVendorId ? kHostBridge : reg == abi::kPciRegClassRev ? kHostBridgeClass : 0u) >> shift;
        return;
    }
    PciDevice& d = *_devices[slot - 1u];
    if (in) v = d.config_read(reg) >> shift;
    else d.config_write(reg, v << shift, (eff_size == 4u ? ~0u : (1u << eff_size * 8u) - 1u) << shift);
}

bool PciBus::io(uint16_t port, bool in, uint32_t size, uint32_t& v) {
    if (!size || size > 4u) return false;
    if (port >= kPciConfigAddr && port <= kPciConfigEnd) {
        Guard guard(_mutex);
        if (port >= kPciConfigData) config(port - kPciConfigData, in, size, v);
        else if (port == kPciConfigAddr && size == 4) in ? void(v = _address) : void(_address = v);
        else return false;
        return true;
    }
    // O(1) fast path for default-assigned PCI I/O BARs before falling back to linear scan (relocated BARs).
    if (port >= kFirstPort) {
        const size_t idx = (port - kFirstPort) / kPortsPerDevice;
        if (idx < _devices.size()) {
            PciDevice* const d = _devices[idx];
            const uint32_t base = __atomic_load_n(&d->_port_base, __ATOMIC_ACQUIRE);
            if (base != 0 && port >= base && size <= d->_ports && port - base <= d->_ports - size) {
                d->port_io(port - base, in, size, v);
                return true;
            }
        }
    }
    for (PciDevice* d : _devices) {
        const uint32_t base = __atomic_load_n(&d->_port_base, __ATOMIC_ACQUIRE);
        if (base == 0 || port < base || size > d->_ports || port - base > d->_ports - size) continue;
        d->port_io(port - base, in, size, v);
        return true;
    }
    return false;
}

void PciBus::ecam(uint32_t at, bool in, uint32_t size, uint32_t& v) {
    Guard guard(_mutex);
    const uint32_t saved = _address;
    _address = kPciConfigEnable | (at >> 12 << 8 & 0xFFFF00u) | (at & 0xFCu); // bus, device and function are bits 27..12
    if (in) v = ~0u; // nothing there, and no extended registers
    if (!(at & 0xF00u)) config(at & 3u, in, size, v);
    _address = saved;
}

bool PciBus::memory(uint64_t gpa, bool in, uint32_t size, uint32_t& v) {
    if (!size || size > 4u) return false;
    auto dispatch = [&](PciDevice* d, uint64_t base) -> bool {
        if (base == 0 || gpa < base || size > d->_memory || gpa - base > d->_memory - size) return false;
        const uint32_t at = static_cast<uint32_t>(gpa - base);
        if (at < d->_table_at && at + size > d->_table_at) {
            if (in) v = 0;
            return true;
        }
        at >= d->_table_at ? d->table_io(at - d->_table_at, in, size, v) : d->memory_io(at, in, size, v);
        return true;
    };
    // O(1) fast path for default-assigned MMIO BARs (avoids O(N) atomic scan on every VirtIO ISR/doorbell exit).
    if (gpa >= _memory) {
        const uint64_t off = gpa - _memory;
        const size_t idx = static_cast<size_t>(off / kMemoryPerDevice);
        if (idx < _devices.size()) {
            PciDevice* const d = _devices[idx];
            const uint64_t lo = __atomic_load_n(&d->_mem_lo, __ATOMIC_ACQUIRE);
            const uint64_t hi = __atomic_load_n(&d->_mem_hi, __ATOMIC_ACQUIRE);
            if (dispatch(d, (hi << 32) | lo)) return true;
        }
    }
    for (PciDevice* d : _devices) {
        const uint64_t lo = __atomic_load_n(&d->_mem_lo, __ATOMIC_ACQUIRE);
        const uint64_t hi = __atomic_load_n(&d->_mem_hi, __ATOMIC_ACQUIRE);
        if (dispatch(d, (hi << 32) | lo)) return true;
    }
    return false;
}

} // namespace vrtl
