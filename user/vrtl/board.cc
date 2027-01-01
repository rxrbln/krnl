// vrtl: what the machines that are no PC share: the thread of the console, the PCI bus and the common nodes of a device tree
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "board.h"
#include "virtio_console.h"

#include "abi/pci.h"
#include "libc/poll.h"
#include "libc/stdio.h"

namespace vrtl {

namespace {

constexpr uint64_t kPage = 4096, kMega = 0x200000;

} // namespace

void Board::stop(Stop why) {
    Stop none = Stop::kNone;
    if (!__atomic_compare_exchange_n(&_stop, &none, why, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) return;
    signal_cpus();
    _waker.wake();
}

void Board::pci_lines(bool lines[PciBus::kLines]) const {
    for (uint32_t i = 0; i < PciBus::kLines; ++i) lines[i] = false;
    for (size_t i = 0; i < _pci.size(); ++i)
        if (_pci[i].irq()) lines[(_pci[i].irq_line() - _pci.irq_for(1)) % PciBus::kLines] = true;
}

void Board::lines_changed() {
    Guard guard(_mutex);
    update_lines();
}

void Board::console_write(const uint8_t* p, size_t n) {
    {
        Guard guard(_mutex);
        _console.write(p, n);
    }
    _waker.wake();
}

uint8_t Board::uart_io(uint32_t reg, bool write, uint8_t v) {
    Guard guard(_mutex);
    const bool prev_irq = _uart.irq();
    const bool waited = _uart.waiting();
    _uart.io(reg, !write, v);
    if (_uart.irq() != prev_irq) update_lines();
    if ((!waited && _uart.waiting()) || (_full && _uart.room())) _waker.wake();
    return v;
}

uint32_t Board::pci_io(uint64_t gpa, uint64_t ecam, uint64_t ports, bool write, uint32_t bytes, uint32_t v) {
    if (!bytes || bytes > sizeof(v)) return 0;
    if (gpa >= ecam && gpa - ecam <= PciBus::kEcamBytes - bytes) {
        _pci.ecam(static_cast<uint32_t>(gpa - ecam), !write, bytes, v);
    } else if (gpa >= ports && gpa - ports <= PciBus::kPortsEnd - bytes) {
        if (!write) v = ~0u;
        _pci.io(static_cast<uint16_t>(gpa - ports), !write, bytes, v);
    } else if (!_pci.memory(gpa, !write, bytes, v)) {
        v = 0;
    }
    return v;
}

uint64_t Board::initrd_at(const Image& initrd) const {
    const uint64_t top = _vm.ram_base() + _vm.ram_size();
    return initrd.size > _vm.ram_size() ? _vm.ram_base() : (top - initrd.size) & ~(kPage - 1u);
}

bool Board::place(uint64_t end, const Image& initrd, const std::vector<uint8_t>& tree, uint64_t& tree_at) {
    const uint64_t disk = initrd_at(initrd);
    if (initrd.size > _vm.ram_size() || tree.size() > disk - _vm.ram_base())
        return fputs("vrtl: the memory is too small for the kernel and its data\n", stderr), false;
    tree_at = (disk - tree.size()) & ~(kMega - 1u);
    if (tree_at < _vm.ram_base() || tree_at < end || !_vm.copy_to(disk, initrd.data, initrd.size) || !_vm.copy_to(tree_at, tree.data(), tree.size()))
        return fputs("vrtl: the memory is too small for the kernel and its data\n", stderr), false;
    return true;
}

void Board::describe_boot(FdtWriter& t, const char* cmdline, const std::string& console, const Image& initrd) const {
    t.begin("chosen");
    t.property("bootargs", cmdline);
    t.property("stdout-path", console);
    if (initrd.size) {
        const uint64_t at = initrd_at(initrd);
        t.property("linux,initrd-start", {FdtWriter::high(at), FdtWriter::low(at)});
        t.property("linux,initrd-end", {FdtWriter::high(at + initrd.size), FdtWriter::low(at + initrd.size)});
    }
    t.end();

    t.begin(FdtWriter::node("memory", _vm.ram_base()));
    t.property("device_type", "memory");
    t.property("reg", {FdtWriter::high(_vm.ram_base()), FdtWriter::low(_vm.ram_base()), FdtWriter::high(_vm.ram_size()), FdtWriter::low(_vm.ram_size())});
    t.end();
}

// Ports and memory of the devices; interrupt A of each slot goes to one of four lines.
void Board::pci_node(FdtWriter& t, uint64_t ecam, uint64_t ports, const std::vector<uint32_t>& map) const {
    constexpr uint32_t kSpacePorts = 0x01000000, kSpaceMemory = 0x02000000, kAnyPin = 7;
    t.begin(FdtWriter::node("pci", ecam));
    t.property("compatible", "pci-host-ecam-generic");
    t.property("device_type", "pci");
    t.property("#address-cells", {3});
    t.property("#size-cells", {2});
    t.property("#interrupt-cells", {1});
    t.property("reg", {FdtWriter::high(ecam), FdtWriter::low(ecam), 0, PciBus::kEcamBytes});
    t.property("bus-range", {0, 0});
    t.property("ranges", {kSpacePorts, 0, 0, FdtWriter::high(ports), FdtWriter::low(ports), 0, PciBus::kPortsEnd,
                          kSpaceMemory, 0, _pci.memory_base(), 0, _pci.memory_base(), 0, _pci.memory_bytes()});
    t.property("interrupt-map-mask", {PciBus::kLastSlot << kFdtSlotShift, 0, 0, kAnyPin});
    t.property("interrupt-map", map.data(), map.size());
    t.end();
}

Stop Board::run() {
    if (!_waker.open()) return Stop::kError;
    if (!_virtio_console) {
        for (size_t i = 0; i < _pci.size(); ++i) {
            if (_pci[i].vendor_id() == hw::kVirtioPciVendor && _pci[i].device_id() == abi::kPciDevVirtioConsModern) {
                _virtio_console = static_cast<VirtioConsole*>(&_pci[i]);
                break;
            }
        }
    }
    for (size_t i = 0; i < _pci.size(); ++i) _pci[i].start();
    if (!start_cpus()) {
        fprintf(stderr, "vrtl: no thread for a CPU\r\n");
        stop(Stop::kError);
    }
    uint8_t pending[256];
    size_t pending_pos = 0, pending_len = 0;
    while (!stopped()) {
        bool typing = false;
        size_t max_read = 0;
        {
            Guard guard(_mutex);
            if (pending_pos < pending_len) {
                const size_t rem = pending_len - pending_pos;
                if (_virtio_console && _virtio_console->push_input(pending + pending_pos, rem)) {
                    pending_pos = pending_len = 0;
                } else if (_uart.room() != 0) {
                    const bool prev_irq = _uart.irq();
                    while (pending_pos < pending_len && _uart.room() != 0) _uart.receive(pending[pending_pos++]);
                    if (_uart.irq() != prev_irq) update_lines();
                    if (pending_pos == pending_len) pending_pos = pending_len = 0;
                }
            }
            const size_t room = _uart.room();
            max_read = _virtio_console != nullptr ? sizeof(pending) : room;
            typing = (pending_pos == pending_len) && !_console.at_end() && max_read != 0;
            _full = !typing;
        }
        pollfd fds[] = {{_waker.fd(), POLLIN, 0}, {0, POLLIN, 0}};
        poll(fds, typing ? 2 : 1, -1);
        _waker.clear((fds[0].revents & POLLIN) != 0);
        if (typing && fds[1].revents) {
            pending_pos = pending_len = 0;
            for (; pending_len < max_read; ++pending_len) {
                const int c = _console.read(0);
                if (c < 0) break;
                pending[pending_len] = static_cast<uint8_t>(c);
                if (_console.quit()) break;
            }
        }
        if (_console.quit()) stop(Stop::kQuit);
        if (pending_pos < pending_len && _virtio_console && _virtio_console->push_input(pending + pending_pos, pending_len - pending_pos))
            pending_pos = pending_len = 0;
        Guard guard(_mutex);
        if (pending_pos < pending_len && _uart.room() != 0) {
            const bool prev_irq = _uart.irq();
            while (pending_pos < pending_len && _uart.room() != 0) _uart.receive(pending[pending_pos++]);
            if (_uart.irq() != prev_irq) update_lines();
            if (pending_pos == pending_len) pending_pos = pending_len = 0;
        }
        _uart.flush();
        _console.flush();
    }
    join_cpus();
    Guard guard(_mutex);
    _uart.flush();
    _console.flush();
    return _stop;
}

} // namespace vrtl
