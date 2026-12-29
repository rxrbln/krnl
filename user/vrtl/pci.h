// vrtl: the PCI bus and its devices
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/vec.h"
#include "hw/pci_config.h"
#include "sync.h"

#include <stddef.h>
#include <stdint.h>

namespace vrtl {

struct PciId {
    uint16_t vendor, device, subsystem;
    uint8_t cls, sub;
    uint8_t revision = 0;
};

// Where the interrupts of the devices go
class IrqSink {
public:
    virtual void message(uint64_t address, uint32_t data) = 0;
    virtual void lines_changed() = 0;

protected:
    ~IrqSink() = default;
};

// A device with BAR 0 of I/O ports and BAR 1 in memory, whose end has the MSI-X table
class PciDevice {
public:
    PciDevice(const PciId& id, uint32_t ports, uint32_t memory, uint32_t vectors);
    virtual ~PciDevice() = default;

    // An access of size bytes at an offset into the BAR. Several vCPUs may do so at once.
    virtual void port_io(uint32_t at, bool in, uint32_t size, uint32_t& v) = 0;
    virtual void memory_io(uint32_t at, bool in, uint32_t size, uint32_t& v) = 0;
    virtual void start() {} // the machine runs

    // Its interrupt line, which is off with MSI-X
    bool irq() const { return __atomic_load_n(&_line, __ATOMIC_SEQ_CST) && !msix_enabled(); }
    uint8_t irq_line() const { return _irq_line; }
    uint16_t vendor_id() const;
    uint16_t device_id() const;

protected:
    // For the constructor: adds a capability of n bytes and returns its address.
    uint32_t add_capability(const void* bytes, uint32_t n);
    // Optional 64-bit prefetchable shared-memory BAR (BAR 4 + BAR 5), power-of-2 bytes >= 4096.
    bool add_shm_bar(uint64_t size);
    uint64_t mem_bar() const {
        return (static_cast<uint64_t>(__atomic_load_n(&_mem_hi, __ATOMIC_ACQUIRE)) << 32) |
               __atomic_load_n(&_mem_lo, __ATOMIC_ACQUIRE);
    }
    uint32_t io_bar() const { return __atomic_load_n(&_port_base, __ATOMIC_ACQUIRE); }
    uint64_t shm_bar() const {
        return (static_cast<uint64_t>(__atomic_load_n(&_shm_hi, __ATOMIC_ACQUIRE)) << 32) |
               __atomic_load_n(&_shm_lo, __ATOMIC_ACQUIRE);
    }
    uint64_t shm_size() const { return _shm_size; }
    virtual void bar_mapped(uint64_t /*mem_base*/, uint32_t /*port_base*/, uint64_t /*shm_base*/) {}
    bool msix_enabled() const { return __atomic_load_n(&_msix_control, __ATOMIC_SEQ_CST) & hw::kMsixEnable; }
    uint32_t vectors() const { return static_cast<uint32_t>(_table.size()); }
    void set_line(bool on);
    void message(uint32_t vector); // one of MSI-X, from any thread

private:
    friend class PciBus;
    static constexpr uint32_t kConfigBytes = 256;
    static constexpr uint8_t kShmBarIndex = 4;

    // What the firmware of a PC would do
    void assign(IrqSink& sink, uint16_t port, uint32_t memory, uint8_t irq, bool msix, uint64_t shm = 0);
    void disable_msix();
    uint32_t config_read(uint32_t reg) const;
    void config_write(uint32_t reg, uint32_t v, uint32_t mask);
    void table_io(uint32_t at, bool in, uint32_t size, uint32_t& v);
    void send_pending();
    void set32(uint32_t at, uint32_t v) { __builtin_memcpy(_config + at, &v, sizeof(v)); }
    uint32_t get32(uint32_t at) const {
        uint32_t v = 0;
        __builtin_memcpy(&v, _config + at, sizeof(v));
        return v;
    }

    IrqSink* _sink = nullptr;
    uint8_t _config[kConfigBytes]{};
    uint32_t _next_capability = 0x40, _last_capability = 0;
    uint32_t _ports, _memory, _table_at;
    uint64_t _shm_size = 0;
    uint32_t _port_base = 0, _mem_lo = 0, _mem_hi = 0; // where the device decodes, 0: nowhere
    uint32_t _shm_lo = 0, _shm_hi = 0;
    uint32_t _msix_at = 0;
    uint16_t _msix_control = 0;
    uint8_t _irq_line = 0;
    bool _line = false;
    Mutex _table_mutex;
    uint32_t _table_seq = 0;
    usr::Vec<hw::MsixEntry> _table;
    usr::Vec<uint8_t> _pending; // vectors that came while masked
};

class PciBus {
public:
    static constexpr uint32_t kFirstPort = 0xC000, kLastSlot = 31;
    static constexpr uint32_t kMemory = 0xE0000000, kMemoryEnd = 0xF0000000; // of a PC
    static constexpr uint32_t kPortsEnd = 0x10000, kEcamBytes = 1u << 20;       // of one bus

    // first_irq: the interrupts of the slots are four lines from it, not those of a PC
    explicit PciBus(uint32_t memory = kMemory, uint8_t first_irq = 0) : _memory(memory), _first_irq(first_irq) {}
    uint32_t memory_base() const { return _memory; }
    uint32_t memory_bytes() const { return (kLastSlot + 1u) * kMemoryPerDevice; }

    // The bus does not own its devices. Each gets a slot, addresses and an interrupt; false if none are left.
    bool add(PciDevice& device);
    void connect(IrqSink& sink);
    bool supports_msix() const { return _msix; }
    void set_msix(bool on);
    size_t size() const { return _devices.size(); }
    PciDevice& operator[](size_t i) const { return *_devices[i]; }

    // Allocates an aligned 64-bit PCI MMIO range for a shared-memory BAR (0 if no room).
    uint64_t allocate_shm_bar(uint64_t size);

    // The configuration ports and those of the devices; false if the port is neither
    bool io(uint16_t port, bool in, uint32_t size, uint32_t& v);
    bool memory(uint64_t gpa, bool in, uint32_t size, uint32_t& v);
    void ecam(uint32_t at, bool in, uint32_t size, uint32_t& v); // the configuration of bus 0 as memory
    uint16_t level_irqs() const { return _level_irqs; }
    static uint8_t irq_of(uint32_t slot); // of a PC
    uint8_t irq_for(uint32_t slot) const { return _first_irq ? static_cast<uint8_t>(_first_irq + (slot - 1u) % kLines) : irq_of(slot); }
    static constexpr uint32_t kLines = 4;

private:
    static constexpr uint32_t kPortsPerDevice = 0x100, kMemoryPerDevice = 0x10000;

    void config(uint32_t at, bool in, uint32_t size, uint32_t& v);

    usr::Vec<PciDevice*> _devices; // slot 1 and up
    Mutex _mutex;                  // for the configuration
    uint32_t _address = 0, _memory;
    uint64_t _shm_cursor = 0, _shm_end = 0;
    uint16_t _level_irqs = 0;
    uint8_t _first_irq;
    bool _msix = true;
};

} // namespace vrtl
