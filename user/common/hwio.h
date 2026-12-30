// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Shared user-space MMIO and x86 I/O port accessors.
#pragma once

#include <stdint.h>

#ifdef __bfin__
#include "abi/bfin.h"
#endif
#include "abi/endian.h"

namespace usr {

inline void io_mb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

// CPU writes to write-combined memory reach a device before a later register write starts it; what the device wrote
// is read after the register read that reported it (Linux dma_wmb/dma_rmb)
inline void dma_wmb() {
#if defined(__aarch64__) || (defined(__arm__) && __ARM_ARCH >= 7)
    asm volatile("dmb oshst" ::: "memory");
#elif defined(__arm__)
    asm volatile("mcr p15, 0, %0, c7, c10, 5" ::"r"(0) : "memory"); // ARMv6 DMB
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}
inline void dma_rmb() {
#if defined(__aarch64__)
    asm volatile("dmb oshld" ::: "memory");
#elif defined(__arm__) && __ARM_ARCH >= 7
    asm volatile("dmb osh" ::: "memory");
#elif defined(__arm__)
    asm volatile("mcr p15, 0, %0, c7, c10, 5" ::"r"(0) : "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

#ifdef KRNL_HOST_MMIO
uint32_t host_mmio_read(uintptr_t addr, uint32_t bytes); // a device model of a host test
void host_mmio_write(uintptr_t addr, uint32_t bytes, uint32_t val);
template <class T> inline T mmio_read(uintptr_t addr) { return static_cast<T>(host_mmio_read(addr, sizeof(T))); }
template <class T> inline void mmio_write(uintptr_t addr, T val) { host_mmio_write(addr, sizeof(T), val); }
#elif defined(__bfin__)
// Registers of the chip are out of reach for user mode: the HAL does the access if the program has mapped the device.
inline uint32_t chip_register(uintptr_t addr, uint32_t val, uint32_t how) {
    register uintptr_t p0 asm("P0") = addr;
    register uint32_t r0 asm("R0") = val;
    register uint32_t r1 asm("R1") = how;
    asm volatile("EXCPT 1;" : "+d"(r0) : "a"(p0), "d"(r1) : "memory");
    return r0;
}
constexpr uint32_t kChipWrite = 0x100u;
template <class T> inline T mmio_read(uintptr_t addr) {
    return addr < KRNL_BFIN_DEVICES ? *reinterpret_cast<volatile T*>(addr) : static_cast<T>(chip_register(addr, 0, sizeof(T)));
}
template <class T> inline void mmio_write(uintptr_t addr, T val) {
    if (addr < KRNL_BFIN_DEVICES) *reinterpret_cast<volatile T*>(addr) = val;
    else (void)chip_register(addr, val, sizeof(T) | kChipWrite);
}
#else
template <class T> inline T mmio_read(uintptr_t addr) { return *reinterpret_cast<volatile T*>(addr); }
template <class T> inline void mmio_write(uintptr_t addr, T val) { *reinterpret_cast<volatile T*>(addr) = val; }
#endif

inline uint8_t  mmio_r8(uintptr_t addr)  { return mmio_read<uint8_t>(addr); }
inline void     mmio_w8(uintptr_t addr, uint8_t val) { mmio_write<uint8_t>(addr, val); }
inline uint16_t mmio_r16(uintptr_t addr) { return mmio_read<uint16_t>(addr); }
inline void     mmio_w16(uintptr_t addr, uint16_t val) { mmio_write<uint16_t>(addr, val); }
inline uint32_t mmio_r32(uintptr_t addr) { return mmio_read<uint32_t>(addr); }
inline void     mmio_w32(uintptr_t addr, uint32_t val) { mmio_write<uint32_t>(addr, val); }

// Little-endian PCI/device MMIO helpers (byte-swap on big-endian hosts).
inline uint16_t mmio_le_r16(uintptr_t addr) { return abi::le16_to_cpu(mmio_r16(addr)); }
inline void     mmio_le_w16(uintptr_t addr, uint16_t val) { mmio_w16(addr, abi::cpu_to_le16(val)); }
inline uint32_t mmio_le_r32(uintptr_t addr) { return abi::le32_to_cpu(mmio_r32(addr)); }
inline void     mmio_le_w32(uintptr_t addr, uint32_t val) { mmio_w32(addr, abi::cpu_to_le32(val)); }

#if defined(__i386__) || defined(__x86_64__)
inline uint8_t  inb(uint16_t port) { uint8_t v = 0; asm volatile("inb %1, %0" : "=a"(v) : "Nd"(port)); return v; }
inline void     outb(uint16_t port, uint8_t val) { asm volatile("outb %0, %1" : : "a"(val), "Nd"(port)); }
inline uint16_t inw(uint16_t port) { uint16_t v = 0; asm volatile("inw %1, %0" : "=a"(v) : "Nd"(port)); return v; }
inline void     outw(uint16_t port, uint16_t val) { asm volatile("outw %0, %1" : : "a"(val), "Nd"(port)); }
inline uint32_t inl(uint16_t port) { uint32_t v = 0; asm volatile("inl %1, %0" : "=a"(v) : "Nd"(port)); return v; }
inline void     outl(uint16_t port, uint32_t val) { asm volatile("outl %0, %1" : : "a"(val), "Nd"(port)); }
#endif

} // namespace usr
