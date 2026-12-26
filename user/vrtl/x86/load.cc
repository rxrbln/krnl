// vrtl: loads Linux (32-bit boot protocol) and Multiboot kernels
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "acpi.h"
#include "machine.h"

#include "abi/elf.h"
#include "hw/linux_boot.h"
#include "hw/multiboot.h"
#include "hw/x86_regs.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

namespace vrtl {

using namespace hw;

// Below 640 KiB, where the firmware tables of a PC and the loader's data are
constexpr uint32_t kGdt = 0x9000, kBootInfo = 0x10000, kCmdline = 0x20000, kCmdlineMax = 0x10000, kLowEnd = 0x9FC00, kBiosStart = 0xF0000, kHigh = 0x100000;
constexpr uint16_t kBootCs = 0x10, kBootDs = 0x18;

template <class T> static T load(const Image& image, size_t at) {
    T v{};
    if (at + sizeof(v) <= image.size) memcpy(&v, image.data + at, sizeof(v));
    return v;
}

static bool fail(const char* why) {
    fprintf(stderr, "vrtl: %s\n", why);
    return false;
}

static bool enter_flat32(Vm& vm, uint32_t entry, uint32_t eax, uint32_t ebx, uint32_t esi) {
    const uint64_t gdt[] = {0, 0, 0x00CF9B000000FFFF, 0x00CF93000000FFFF}; // flat 4 GiB code and data
    vm.put(kGdt, gdt);
    abi::x86::VmRegs r{};
    if (!vm.get_regs(r)) return fail("cannot read the CPU state");
    r.rax = eax, r.rbx = ebx, r.rsi = esi;
    r.rcx = r.rdx = r.rdi = r.rbp = 0;
    r.rsp = kGdt;
    r.rip = entry;
    r.rflags = kEflagsFixed;
    r.cr0 = kCr0Pe | kCr0Et;
    r.cr3 = r.cr4 = r.efer = 0;
    r.cs = {kBootCs, kSegCode32, 0xFFFFFFFF, 0};
    r.ds = r.es = r.ss = r.fs = r.gs = {kBootDs, kSegData32, 0xFFFFFFFF, 0};
    r.ldtr = {0, kSegLdt, 0xFFFF, 0};
    r.tr = {0, kSegTss32, 0xFFFF, 0};
    r.gdtr = {0, 0, sizeof(gdt) - 1, kGdt};
    r.idtr = {0, 0, 0, 0};
    return vm.set_regs(r) || fail("the CPU does not take the 32-bit state");
}

static bool load_linux(Vm& vm, const Image& kernel, const Image& initrd, const char* cmdline) {
    const uint16_t version = load<uint16_t>(kernel, kHdrVersion);
    const uint8_t sects = load<uint8_t>(kernel, kHdrSetupSects);
    const size_t setup = (static_cast<size_t>(sects ? sects : 4u) + 1u) * 512u;
    if (version < 0x0202 || !(load<uint8_t>(kernel, kHdrLoadflags) & kHdrLoadedHigh) || setup >= kernel.size) return fail("the kernel is not a bzImage of boot protocol 2.02 or later");
    const size_t size = kernel.size - setup;
    const bool preferred = version >= 0x020A;
    const uint64_t at = preferred ? load<uint64_t>(kernel, kHdrPrefAddress) : kHigh;
    const uint32_t init_size = preferred ? load<uint32_t>(kernel, kHdrInitSize) : 0;
    const uint64_t need = init_size > size ? init_size : size;
    if (at < kHigh || !vm.at(at, need)) {
        fprintf(stderr, "vrtl: the kernel needs memory up to %llu MiB\n", static_cast<unsigned long long>((at + need + 0xFFFFF) >> 20));
        return false;
    }
    uint8_t* const dst = vm.at(at, size);
    if (!dst) return fail("the kernel does not fit into the guest's memory");
    memcpy(dst, kernel.data + setup, size);

    uint8_t* bp = vm.at(kBootInfo, kBootParamsSize);
    if (!bp) return fail("the guest has too little memory for boot parameters");
    memset(bp, 0, kBootParamsSize);
    const size_t header = kHdrJump + 2u + load<uint8_t>(kernel, kHdrJump + 1u); // the jump behind it tells its end
    if (header < kHdrStart || header > kernel.size || header > kBootParamsSize) return fail("the kernel setup header is invalid");
    memcpy(bp + kHdrStart, kernel.data + kHdrStart, header - kHdrStart);
    auto put32 = [bp](uint32_t to, uint64_t v) {
        const uint32_t w = static_cast<uint32_t>(v);
        memcpy(bp + to, &w, sizeof(w));
    };
    bp[kHdrLoader] = kHdrLoaderOther;
    put32(kHdrCode32, at);
    put32(kHdrCmdline, kCmdline);
    put32(kBpRsdp, kAcpiTables);
    if (initrd.size) {
        uint64_t top = vm.ram_low_size();
        const uint64_t max = version >= 0x0203 ? load<uint32_t>(kernel, kHdrRamdiskMax) + 1ull : 0x38000000ull;
        if (top > max) top = max;
        const uint64_t start = initrd.size < top ? (top - initrd.size) & ~0xFFFull : 0;
        uint8_t* const rd = start >= at + need ? vm.at(start, initrd.size) : nullptr;
        if (!rd) return fail("the guest has too little memory for the initrd");
        memcpy(rd, initrd.data, initrd.size);
        put32(kHdrRamdisk, start);
        put32(kHdrRamdiskSize, initrd.size);
    }
    const uint64_t low_ram = vm.ram_low_size(), high_ram = vm.ram_high_size();
    E820Entry e820[4] = {
        {0, kLowEnd, kE820Ram},
        {kBiosStart, kHigh - kBiosStart, kE820Reserved},
        {kHigh, low_ram - kHigh, kE820Ram},
        {Vm::kHighRam, high_ram, kE820Ram},
    };
    const uint8_t e820_count = high_ram ? 4u : 3u;
    memcpy(bp + kBpE820, e820, e820_count * sizeof(E820Entry));
    bp[kBpE820Count] = e820_count;
    uint8_t* const cmd_dst = vm.at(kCmdline, kCmdlineMax);
    if (!cmd_dst) return fail("the guest has too little memory for the command line");
    strcpy(reinterpret_cast<char*>(cmd_dst), cmdline);
    return enter_flat32(vm, static_cast<uint32_t>(at), 0, 0, kBootInfo);
}

static bool load_multiboot(Vm& vm, const Image& kernel, const char* cmdline) {
    const abi::elf::Elf32Ehdr eh = load<abi::elf::Elf32Ehdr>(kernel, 0);
    if (load<uint32_t>(kernel, 0) != abi::elf::kMagic || eh.e_ident[abi::elf::kClassAt] != abi::elf::kClass32) return fail("a Multiboot kernel has to be a 32-bit ELF file");
    if (eh.e_phnum > 1024u || eh.e_phentsize < sizeof(abi::elf::Elf32Phdr) || eh.e_phoff > kernel.size ||
        static_cast<uint64_t>(eh.e_phnum) * eh.e_phentsize > kernel.size - eh.e_phoff) return fail("the Multiboot ELF header is invalid");
    for (uint32_t i = 0; i < eh.e_phnum; ++i) {
        const abi::elf::Elf32Phdr ph = load<abi::elf::Elf32Phdr>(kernel, eh.e_phoff + static_cast<size_t>(i) * eh.e_phentsize);
        if (ph.p_type != abi::elf::kPtLoad || ph.p_memsz == 0) continue;
        uint8_t* to = vm.at(ph.p_paddr, ph.p_memsz);
        if (!to || ph.p_paddr < kHigh || ph.p_filesz > ph.p_memsz || ph.p_offset > kernel.size || ph.p_filesz > kernel.size - ph.p_offset) return fail("the kernel does not fit into the guest's memory");
        memcpy(to, kernel.data + ph.p_offset, ph.p_filesz);
        memset(to + ph.p_filesz, 0, ph.p_memsz - ph.p_filesz);
    }
    constexpr uint32_t kEntry = sizeof(MultibootMmapEntry) - sizeof(MultibootMmapEntry::size);
    const uint64_t low_ram = vm.ram_low_size();
    const MultibootMmapEntry mmap[] = {{kEntry, 0, kLowEnd, kE820Ram}, {kEntry, kHigh, low_ram - kHigh, kE820Ram}};
    MultibootInfo info{};
    info.flags = kMultibootMem | kMultibootCmdline | kMultibootMmap;
    info.mem_lower = kLowEnd >> 10;
    info.mem_upper = static_cast<uint32_t>((low_ram - kHigh) >> 10);
    info.cmdline = kCmdline;
    info.mmap_length = sizeof(mmap);
    info.mmap_addr = kBootInfo + sizeof(info);
    vm.put(kBootInfo, info);
    vm.put(info.mmap_addr, mmap);
    uint8_t* const cmd_dst = vm.at(kCmdline, kCmdlineMax);
    if (!cmd_dst) return fail("the guest has too little memory for the command line");
    strcpy(reinterpret_cast<char*>(cmd_dst), cmdline);
    return enter_flat32(vm, eh.e_entry, kMultibootEax, kBootInfo, 0);
}

bool can_run_kernel(Vm& vm, uint32_t cpus) {
    const abi::VmCaps& caps = vm.caps();
    const bool can = caps.caps & abi::kVmCapProtected32;
    if (!can) fprintf(stderr, "vrtl: %s cannot run protected mode, only DOS programs\n", abi::vm_backend_name(caps.backend));
    else if (cpus > caps.max_vcpus) fprintf(stderr, "vrtl: the kernel has only %u CPUs for a VM\n", caps.max_vcpus);
    return can && cpus <= caps.max_vcpus;
}

bool load_kernel(Vm& vm, const Image& kernel, const Image& initrd, const char* cmdline) {
    if (strlen(cmdline) >= kCmdlineMax) return fail("the command line is too long");
    if (load<uint16_t>(kernel, kHdrBootFlag) == kHdrBootFlagValue && load<uint32_t>(kernel, kHdrMagic) == kHdrMagicValue) return load_linux(vm, kernel, initrd, cmdline);
    for (size_t at = 0; at < kMultibootSearch && at + 12u <= kernel.size; at += 4) {
        if (load<uint32_t>(kernel, at) != kMultibootMagic || load<uint32_t>(kernel, at) + load<uint32_t>(kernel, at + 4) + load<uint32_t>(kernel, at + 8) != 0) continue;
        if (initrd.size) return fail("an initrd is only for Linux kernels");
        return load_multiboot(vm, kernel, cmdline);
    }
    return fail("the kernel is neither a bzImage nor a Multiboot kernel");
}

} // namespace vrtl
