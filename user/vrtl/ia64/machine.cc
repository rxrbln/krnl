// vrtl: IA-64 virtual machine loader, MMIO router, SMP & IOSAPIC/SAPIC interrupt delivery
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "machine.h"
#include "firmware.h"

#include "abi/elf.h"
#include "abi/endian.h"
#include "hw/ia64_vti.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/time.h"

namespace vrtl::ia64 {

Machine::Machine(Vm& vm, Console& console, PciBus& pci, uint32_t cpus) : Board(vm, console, pci, true) {
    for (uint32_t i = 0; i < cpus; ++i) _cpus.push_back(std::make_unique<Vcpu>(*this, vm, i));
}

bool Machine::load_kernel(const Image& kernel, uint64_t& entry, uint64_t& end) {
    constexpr uint8_t kElfClass64 = 2, kElfDataLsb = 1;
    constexpr uint16_t kEmIa64 = 50;
    // Mask off IA-64 Region 5 / Region 7 identity-mapped high bits (bits[63:61]) when loading to physical RAM.
    constexpr uint64_t kPhysMask = 0x1FFFFFFFFFFFFFFFULL;

    if (kernel.size >= 64u && memcmp(kernel.data, "\x7F" "ELF", 4) == 0 &&
        kernel.data[4] == kElfClass64 && kernel.data[5] == kElfDataLsb) {
        const uint16_t mach = abi::rd_le16(kernel.data + 18);
        const uint16_t phentsize = abi::rd_le16(kernel.data + 54);
        const uint16_t phnum = abi::rd_le16(kernel.data + 56);
        const uint64_t e_entry = abi::rd_le64(kernel.data + 24);
        const uint64_t phoff = abi::rd_le64(kernel.data + 32);
        if (mach != kEmIa64 || phentsize < 56u || phoff > kernel.size || phnum > (kernel.size - phoff) / phentsize) {
            fputs("vrtl: unsupported IA-64 ELF kernel\n", stderr);
            return false;
        }
        entry = e_entry & kPhysMask;
        end = 0;
        for (uint16_t i = 0; i < phnum; ++i) {
            const size_t ph = static_cast<size_t>(phoff + static_cast<uint64_t>(i) * phentsize);
            const uint32_t p_type = abi::rd_le32(kernel.data + ph + 0);
            const uint64_t p_offset = abi::rd_le64(kernel.data + ph + 8);
            const uint64_t p_vaddr  = abi::rd_le64(kernel.data + ph + 16);
            const uint64_t p_paddr  = abi::rd_le64(kernel.data + ph + 24);
            const uint64_t p_filesz = abi::rd_le64(kernel.data + ph + 32);
            const uint64_t p_memsz  = abi::rd_le64(kernel.data + ph + 40);
            if (p_type != abi::elf::kPtLoad || !p_memsz) continue;
            const uint64_t pa = (p_paddr ? p_paddr : p_vaddr) & kPhysMask;
            if (p_filesz > p_memsz || p_offset > kernel.size || p_filesz > kernel.size - p_offset ||
                !_vm.zero(pa, p_memsz) || !_vm.copy_to(pa, kernel.data + p_offset, p_filesz)) {
                fprintf(stderr, "vrtl: IA-64 kernel segment does not fit at 0x%llx\n", static_cast<unsigned long long>(pa));
                return false;
            }
            if (pa + p_memsz > end) end = pa + p_memsz;
            if (e_entry >= p_vaddr && e_entry - p_vaddr < p_memsz) entry = (e_entry - p_vaddr) + pa;
        }
        if (end) return true;
        fputs("vrtl: IA-64 ELF has no loadable segments\n", stderr);
        return false;
    }

    // Raw flat binary (e.g. krnl.bin loaded at 0x100000)
    entry = kKernelLoadBase;
    end = kKernelLoadBase + kernel.size;
    if (!kernel.size || !_vm.copy_to(kKernelLoadBase, kernel.data, kernel.size)) {
        fputs("vrtl: IA-64 flat kernel does not fit in guest RAM\n", stderr);
        return false;
    }
    return true;
}

bool Machine::load(const Image& kernel, const Image& initrd, const char* cmdline) {
    // Enable in-kernel IOSAPIC + Local SAPIC when supported by the kernel VT-i backend
    (void)_vm.create_irq_chip(kIosapicBase, kLocalSapicBase, Iosapic::kPins);

    uint64_t entry = kKernelLoadBase, end = 0;
    if (!load_kernel(kernel, entry, end)) return false;
    _entry_iip = entry;

    uint64_t initrd_start = 0;
    if (initrd.size) {
        const uint64_t at = initrd_at(initrd);
        if (at < end || !_vm.copy_to(at, initrd.data, initrd.size)) {
            fputs("vrtl: initrd does not fit in guest RAM\n", stderr);
            return false;
        }
        initrd_start = at;
    }

    const uint64_t hz = _vm.caps().counter_hz ? _vm.caps().counter_hz : 1000000000ULL;
    if (!Firmware::install(_vm, cpus(), kUartBase, kUartIrq, kIosapicBase, kLocalSapicBase, kPciEcamBase,
                           kPciMmioBase, kPciIoBase, hz, cmdline, initrd_start, initrd.size)) {
        fputs("vrtl: failed to install IA-64 PAL/SAL/ACPI/EFI firmware tables\n", stderr);
        return false;
    }

    // Add secondary vCPUs to the kernel VM
    for (uint32_t i = 1; i < cpus(); ++i) {
        if (!_vm.add_vcpu()) {
            fprintf(stderr, "vrtl: cannot create IA-64 vCPU %u\n", i);
            return false;
        }
    }

    // Initialize BSP (vCPU 0) at kernel entry in physical mode (vpsr.bn=1, CPL=0, IC=0, I=0)
    // Pass Linux/ia64 ia64_boot_param physical address in r28 (ignored by krnl start.S).
    abi::VmRegs regs{};
    if (_vm.call(_vm.ring(), abi::kVmGetRegs, &regs, 0) != 0) {
        fputs("vrtl: cannot read IA-64 BSP registers\n", stderr);
        return false;
    }
    regs.iip = _entry_iip & ~0xFULL;
    regs.vpsr = hw::ia64_vti::kPsrBn;
    regs.r[28] = Firmware::kBootParamAddr;
    regs.lid = 0ULL;
    regs.pr = 1ULL;
    regs.fpsr = hw::ia64_vti::kFpsrDefault;
    regs.rsc = 3ULL;
    if (_vm.call(_vm.ring(), abi::kVmSetRegs, &regs, 0) != 0) {
        fputs("vrtl: kernel VT-i rejected IA-64 BSP registers\n", stderr);
        return false;
    }

    // Initialize secondary APs with their SAPIC IDs in cr.lid[31:24]
    for (uint32_t i = 1; i < cpus(); ++i) {
        abi::VmRegs ap{};
        if (_vm.call(_vm.ring(), abi::kVmGetRegs, &ap, i) == 0) {
            ap.iip = _entry_iip & ~0xFULL;
            ap.vpsr = hw::ia64_vti::kPsrBn;
            ap.lid = static_cast<uint64_t>(i) << 24;
            ap.pr = 1ULL;
            ap.fpsr = hw::ia64_vti::kFpsrDefault;
            ap.rsc = 3ULL;
            _vm.call(_vm.ring(), abi::kVmSetRegs, &ap, i);
        }
    }
    return true;
}

void Machine::deliver_irq(const Iosapic::Delivery& d) {
    if (!d.fire) return;
    if (d.dest_vcpu < _cpus.size()) _cpus[d.dest_vcpu]->inject_vector(d.vector);
}

void Machine::message(uint64_t addr, uint32_t data) {
    if (_vm.irqchip()) {
        (void)_vm.msi(addr, data);
        return;
    }
    const uint32_t dest = static_cast<uint32_t>((addr >> 12) & 0xFFu);
    const uint8_t vec = static_cast<uint8_t>(data & 0xFFu);
    if (dest < _cpus.size()) _cpus[dest]->inject_vector(vec);
}

uint64_t Machine::device(uint64_t gpa, bool write, uint32_t bytes, uint64_t val) {
    // 1. 16550 MMIO UART (1-byte stride at 0x47f0000000)
    if (gpa >= kUartBase && gpa < kUartBase + 0x100u) {
        return uart_io(static_cast<uint32_t>(gpa - kUartBase), write, static_cast<uint8_t>(val));
    }

    // 2. IOSAPIC (0x80110000) when handled in userspace
    if (gpa >= kIosapicBase && gpa < kIosapicBase + 0x1000u) {
        Guard guard(_mutex);
        if (write) {
            deliver_irq(_iosapic.write(gpa - kIosapicBase, static_cast<uint32_t>(val)));
            return 0;
        }
        return _iosapic.read(gpa - kIosapicBase);
    }

    // 3. Local SAPIC MMIO IPI block (0xFEE00000 + (dest << 12))
    if (gpa >= kLocalSapicBase && gpa < kLocalSapicBase + 0x100000u) {
        if (write) {
            const uint32_t dest = static_cast<uint32_t>((gpa - kLocalSapicBase) >> 12) & 0xFFu;
            const uint8_t vec = static_cast<uint8_t>(val & 0xFFu);
            if (dest < _cpus.size()) {
                if (dest > 0u) _cpus[dest]->wake_ap(_entry_iip);
                _cpus[dest]->inject_vector(vec);
            }
        }
        return 0;
    }

    // 4. RTC (0xFFEF0000: 64-bit Unix epoch seconds)
    if (gpa >= kRtcBase && gpa < kRtcBase + 0x1000u) {
        if (!write) {
            timespec ts{};
            clock_gettime(CLOCK_REALTIME, &ts);
            return static_cast<uint64_t>(ts.tv_sec);
        }
        return 0;
    }

    // 5. Dense PCI I/O + ACPI PM shutdown/reboot (0x800010000000)
    if (gpa >= kPciIoBase && gpa < kPciIoBase + 0x10000u) {
        const uint64_t port = gpa - kPciIoBase;
        if (write && port == kAcpiPmIoOff + 0x04u && (val & 0x2000u)) {
            stop(Stop::kPowerOff);
            return 0;
        }
        if (write && port == kAcpiPmIoOff + 0x0Cu && (val & 0x01u)) {
            stop(Stop::kReset);
            return 0;
        }
        return pci_io(gpa, kPciEcamBase, kPciIoBase, write, bytes, static_cast<uint32_t>(val));
    }

    // 6. PCIe ECAM & PCI MMIO BARs (VirtIO devices)
    return pci_io(gpa, kPciEcamBase, kPciIoBase, write, bytes, static_cast<uint32_t>(val));
}

bool Machine::start_cpus() {
    for (auto& c : _cpus) {
        if (!c->start()) return false;
    }
    return true;
}

void Machine::signal_cpus() {
    for (auto& c : _cpus) c->signal();
}

void Machine::join_cpus() {
    for (auto& c : _cpus) c->join();
}

void Machine::update_lines() {
    const bool uart_irq = _uart.irq();
    bool pci[PciBus::kLines]{};
    pci_lines(pci);
    if (_vm.irqchip()) {
        if (uart_irq != _uart_level) _vm.set_irq(kUartIrq, _uart_level = uart_irq);
        for (uint32_t i = 0; i < PciBus::kLines; ++i)
            if (pci[i] != _pci_levels[i]) _vm.set_irq(kPciIrqBase + i, _pci_levels[i] = pci[i]);
        return;
    }
    if (uart_irq != _uart_level) deliver_irq(_iosapic.set_level(kUartIrq, _uart_level = uart_irq));
    for (uint32_t i = 0; i < PciBus::kLines; ++i)
        if (pci[i] != _pci_levels[i]) deliver_irq(_iosapic.set_level(kPciIrqBase + i, _pci_levels[i] = pci[i]));
}

} // namespace vrtl::ia64
