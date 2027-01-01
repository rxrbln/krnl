// vrtl: what the machines that are no PC share: a 16550 with the thread of the console, the PCI bus, where a kernel's data
// goes, and why they stop
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "console.h"
#include "fdt_writer.h"
#include "image.h"
#include "pci.h"
#include "stop.h"
#include "uart.h"

#include <vector>

namespace vrtl {

class VirtioConsole;

class Board : public IrqSink {
public:
    Stop run();          // until it stops: starts the devices and the CPUs, and is the thread of the console
    void stop(Stop why); // from any thread; the first reason counts
    bool stopped() const { return __atomic_load_n(&_stop, __ATOMIC_RELAXED) != Stop::kNone; }
    void console_write(const uint8_t* p, size_t n);
    void set_virtio_console(VirtioConsole* vc) { _virtio_console = vc; }

    void message(uint64_t, uint32_t) override {} // there is no controller for message-signaled interrupts
    void lines_changed() override;

protected:
    Board(Vm& vm, Console& console, PciBus& pci, bool msix = false) : _vm(vm), _console(console), _pci(pci) {
        _pci.set_msix(msix);
        _pci.connect(*this);
    }
    ~Board() = default;

    virtual bool start_cpus() = 0;
    virtual void signal_cpus() = 0;
    virtual void join_cpus() = 0;
    // With the mutex: the inputs of the interrupt controller from the devices, and its outputs to the CPUs
    virtual void update_lines() = 0;
    void pci_lines(bool lines[PciBus::kLines]) const;

    uint8_t uart_io(uint32_t reg, bool write, uint8_t v);
    // A load or store in the configuration space at ecam, the I/O ports at ports or the memory of the devices
    uint32_t pci_io(uint64_t gpa, uint64_t ecam, uint64_t ports, bool write, uint32_t bytes, uint32_t v);

    // From the end of memory down: the initial RAM disk, below it the device tree. False if they do not fit above end.
    uint64_t initrd_at(const Image& initrd) const;
    bool place(uint64_t end, const Image& initrd, const std::vector<uint8_t>& tree, uint64_t& tree_at);
    // For the device tree: /chosen, /memory, and the node of the bus with an interrupt map of the slots, whose entries
    // end with parent: the interrupt of a slot at its controller
    void describe_boot(FdtWriter& t, const char* cmdline, const std::string& console, const Image& initrd) const;
    template <class Parent> void describe_pci(FdtWriter& t, uint64_t ecam, uint64_t ports, Parent parent) const {
        std::vector<uint32_t> map;
        for (uint32_t slot = 1; slot <= PciBus::kLastSlot; ++slot) {
            map.insert(map.end(), {slot << kFdtSlotShift, 0, 0, kFdtPinA});
            parent(map, _pci.irq_for(slot));
        }
        pci_node(t, ecam, ports, map);
    }

    Vm& _vm;
    Console& _console;
    PciBus& _pci;
    Mutex _mutex; // for the UART and the interrupt controller
    Uart _uart{_console, false};
    void wake_console(bool force = false) {
        if (force || (_full && _uart.room())) _waker.wake();
    }

private:
    static constexpr uint32_t kFdtSlotShift = 11, kFdtPinA = 1;
    void pci_node(FdtWriter& t, uint64_t ecam, uint64_t ports, const std::vector<uint32_t>& map) const;

    VirtioConsole* _virtio_console = nullptr;
    Waker _waker; // of the thread of the console
    bool _full = false; // input waits for room in the UART
    Stop _stop = Stop::kNone;
};

} // namespace vrtl
