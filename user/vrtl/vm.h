// vrtl: a virtual machine of the kernel with its memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "abi/vm.h"
#include "abi/vm_x86.h"
#include "common/ring_client.h"
#include "sync.h"

#include <stddef.h>
#include <stdint.h>
#include <type_traits>
#include <vector>

namespace vrtl {

class Vm {
public:
    ~Vm();

    static bool query(abi::VmCaps& caps);
    // Creates the VM with bytes of RAM from address base; prints why it cannot.
    bool create(uint64_t bytes, bool user = false, uint64_t base = 0); // user: for a DOS program, by VM86 if the kernel has it
    bool create_software(uint64_t bytes, bool user = true); // userspace RAM and x86 registers, run by the interpreter and JIT
    bool software() const { return _software; }

    static constexpr uint64_t kPciHole = 0xC0000000ull, kHighRam = 0x100000000ull;

    abi::IoRing& ring() { return _ring; } // of the process
    const abi::VmCaps& caps() const { return _caps; }
    uint64_t ram_size() const { return _ram_size; }
    uint64_t ram_low_size() const { return _ram_base == 0 && _ram_size > kPciHole ? kPciHole : _ram_size; }
    uint64_t ram_high_size() const { return _ram_base == 0 && _ram_size > kPciHole ? _ram_size - kPciHole : 0; }
    uint64_t ram_base() const { return _ram_base; }

    // Memory of a device that the guest can use like RAM
    struct Memory {
        uint8_t* host = nullptr;
        uint64_t bytes = 0;
        uint32_t shm = 0;
    };
    bool create_memory(uint64_t bytes, Memory& m);
    // Shows a part of it at gpa, instead of what was there, until map()/unmap() there.
    bool show(uint64_t gpa, uint64_t bytes, const Memory& m, uint64_t offset, bool writable = true);
    // Is memory shown at some of these addresses?
    bool shows(uint64_t gpa, uint64_t bytes) {
        Guard guard(_shown_mutex);
        for (uint32_t i = 0; i < _shown_count; ++i)
            if (gpa < _shown[i].gpa + _shown[i].bytes && _shown[i].gpa < gpa + bytes) return true;
        return false;
    }
    // Unmaps a GPA range (such as a device BAR/DAX window) so accesses exit or fault cleanly.
    bool unmap(uint64_t gpa, uint64_t bytes);

    // Guest memory at gpa, or nullptr if not all of it is RAM or shown memory.
    // Seq-lock over fixed-size _shown avoids reallocation races with VirtIO worker threads.
    uint8_t* at(uint64_t gpa, uint64_t bytes) {
        if (bytes > 0 && gpa > ~uint64_t{0} - bytes) return nullptr;
        const uint32_t fast_seq = __atomic_load_n(&_shown_seq, __ATOMIC_ACQUIRE);
        if (__builtin_expect((fast_seq & 1u) == 0u && __atomic_load_n(&_shown_count, __ATOMIC_RELAXED) == 0u, 1)) {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (__builtin_expect(__atomic_load_n(&_shown_seq, __ATOMIC_RELAXED) == fast_seq, 1)) return ram_at(gpa, bytes);
        }
        for (;;) {
            const uint32_t seq0 = __atomic_load_n(&_shown_seq, __ATOMIC_ACQUIRE);
            if (seq0 & 1u) continue;
            const uint32_t count = __atomic_load_n(&_shown_count, __ATOMIC_RELAXED);
            uint8_t* hit = nullptr;
            bool straddle = false;
            for (uint32_t i = 0; i < count; ++i) {
                const uint64_t sgpa = __atomic_load_n(&_shown[i].gpa, __ATOMIC_RELAXED);
                const uint64_t sbytes = __atomic_load_n(&_shown[i].bytes, __ATOMIC_RELAXED);
                uint8_t* const shost = __atomic_load_n(&_shown[i].host, __ATOMIC_RELAXED);
                if (gpa >= sgpa && gpa - sgpa < sbytes) {
                    if (bytes <= sbytes - (gpa - sgpa)) hit = shost + (gpa - sgpa);
                    else straddle = true;
                    break;
                }
                if (bytes > 0 && gpa < sgpa && sgpa - gpa < bytes) {
                    straddle = true;
                    break;
                }
            }
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            const uint32_t seq1 = __atomic_load_n(&_shown_seq, __ATOMIC_RELAXED);
            if (seq0 != seq1) continue;
            if (straddle) return nullptr;
            if (hit) return hit;
            return ram_at(gpa, bytes);
        }
    }
    // Guest memory at gpa, or nullptr if not all of it is RAM or writable shown memory (single _shown scan).
    uint8_t* at_write(uint64_t gpa, uint64_t bytes) {
        if (bytes > 0 && gpa > ~uint64_t{0} - bytes) return nullptr;
        const uint32_t fast_seq = __atomic_load_n(&_shown_seq, __ATOMIC_ACQUIRE);
        if (__builtin_expect((fast_seq & 1u) == 0u && __atomic_load_n(&_shown_count, __ATOMIC_RELAXED) == 0u, 1)) {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (__builtin_expect(__atomic_load_n(&_shown_seq, __ATOMIC_RELAXED) == fast_seq, 1)) return ram_at(gpa, bytes);
        }
        for (;;) {
            const uint32_t seq0 = __atomic_load_n(&_shown_seq, __ATOMIC_ACQUIRE);
            if (seq0 & 1u) continue;
            const uint32_t count = __atomic_load_n(&_shown_count, __ATOMIC_RELAXED);
            uint8_t* hit = nullptr;
            bool reject = false;
            for (uint32_t i = 0; i < count; ++i) {
                const uint64_t sgpa = __atomic_load_n(&_shown[i].gpa, __ATOMIC_RELAXED);
                const uint64_t sbytes = __atomic_load_n(&_shown[i].bytes, __ATOMIC_RELAXED);
                uint8_t* const shost = __atomic_load_n(&_shown[i].host, __ATOMIC_RELAXED);
                const uint8_t sw = __atomic_load_n(&_shown[i].writable, __ATOMIC_RELAXED);
                if (gpa >= sgpa && gpa - sgpa < sbytes) {
                    if (sw && bytes <= sbytes - (gpa - sgpa)) hit = shost + (gpa - sgpa);
                    else reject = true;
                    break;
                }
                if (bytes > 0 && gpa < sgpa && sgpa - gpa < bytes) {
                    reject = true;
                    break;
                }
            }
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            const uint32_t seq1 = __atomic_load_n(&_shown_seq, __ATOMIC_RELAXED);
            if (seq0 != seq1) continue;
            if (reject) return nullptr;
            if (hit) return hit;
            return ram_at(gpa, bytes);
        }
    }
    // Guest main RAM only (excludes device-shown regions such as VBE/EMS windows).
    // Supports split x86 RAM (> 3 GiB): [0, 3 GiB) and [4 GiB, 4 GiB + (ram_size - 3 GiB)).
    uint8_t* ram_at(uint64_t gpa, uint64_t bytes) const {
        if (!_ram) return nullptr;
        const uint64_t low = ram_low_size();
        if (gpa >= _ram_base && bytes <= low && gpa - _ram_base <= low - bytes) return _ram + (gpa - _ram_base);
        const uint64_t high = ram_high_size();
        if (high && gpa >= kHighRam && bytes <= high && gpa - kHighRam <= high - bytes) return _ram + kPciHole + (gpa - kHighRam);
        return nullptr;
    }
    bool copy_to(uint64_t gpa, const void* src, uint64_t bytes) {
        if (bytes == 0) return true;
        uint8_t* p = at_write(gpa, bytes);
        if (!p) return false;
        __builtin_memcpy(p, src, static_cast<size_t>(bytes));
        return true;
    }
    bool copy_from(void* dst, uint64_t gpa, uint64_t bytes) {
        if (bytes == 0) return true;
        const uint8_t* p = at(gpa, bytes);
        if (!p) return false;
        __builtin_memcpy(dst, p, static_cast<size_t>(bytes));
        return true;
    }
    // Numbers have the guest's byte order: put() and get(), or abi::Le
    template <class T> requires(std::is_arithmetic_v<T> && sizeof(T) > 1) bool copy_to(uint64_t, const T*, uint64_t) = delete;
    template <class T> requires(std::is_arithmetic_v<T> && sizeof(T) > 1) bool copy_from(T*, uint64_t, uint64_t) = delete;
    bool zero(uint64_t gpa, uint64_t bytes) {
        if (bytes == 0) return true;
        uint8_t* p = at_write(gpa, bytes);
        if (!p) return false;
        __builtin_memset(p, 0, static_cast<size_t>(bytes));
        return true;
    }
    uint32_t map_generation() const { return __atomic_load_n(&_map_gen, __ATOMIC_ACQUIRE); }
    bool has_shown() const { return __atomic_load_n(&_shown_count, __ATOMIC_ACQUIRE) != 0; }
    bool is_readonly_shown(uint64_t gpa, uint64_t bytes) const {
        if (bytes == 0 || gpa > ~uint64_t{0} - bytes) return false;
        const uint32_t fast_seq = __atomic_load_n(&_shown_seq, __ATOMIC_ACQUIRE);
        if (__builtin_expect((fast_seq & 1u) == 0u && __atomic_load_n(&_shown_count, __ATOMIC_RELAXED) == 0u, 1)) {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (__builtin_expect(__atomic_load_n(&_shown_seq, __ATOMIC_RELAXED) == fast_seq, 1)) return false;
        }
        const uint64_t end = gpa + bytes;
        for (;;) {
            const uint32_t seq0 = __atomic_load_n(&_shown_seq, __ATOMIC_ACQUIRE);
            if (seq0 & 1u) continue;
            const uint32_t count = __atomic_load_n(&_shown_count, __ATOMIC_RELAXED);
            bool ro = false;
            for (uint32_t i = 0; i < count; ++i) {
                const uint64_t sgpa = __atomic_load_n(&_shown[i].gpa, __ATOMIC_RELAXED);
                const uint64_t sbytes = __atomic_load_n(&_shown[i].bytes, __ATOMIC_RELAXED);
                const uint8_t sw = __atomic_load_n(&_shown[i].writable, __ATOMIC_RELAXED);
                if (!sw && gpa < sgpa + sbytes && sgpa < end) {
                    ro = true;
                    break;
                }
            }
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (__atomic_load_n(&_shown_seq, __ATOMIC_RELAXED) == seq0) return ro;
        }
    }
    // From the byte order of the guest or to it
    template <class T> static T little(T v) {
        if constexpr (std::is_arithmetic_v<T> && sizeof(T) > 1) {
            using Word = std::conditional_t<sizeof(T) == 8, uint64_t, std::conditional_t<sizeof(T) == 4, uint32_t, uint16_t>>;
            return __builtin_bit_cast(T, abi::cpu_to_le(__builtin_bit_cast(Word, v)));
        } else {
            static_assert(!std::is_class_v<T> || alignof(T) == 1, "its fields are abi::Le");
            return v;
        }
    }
    // Numbers, arrays of them, and structures whose fields are abi::Le
    template <class T> bool put(uint64_t gpa, const T& v) {
        uint8_t* p = at(gpa, sizeof(v));
        if (p) store(p, v);
        return p != nullptr;
    }
    template <class T> T get(uint64_t gpa) {
        const uint8_t* p = at(gpa, sizeof(T));
        return p ? load<T>(p) : T{};
    }
    template <class T> static T load(const uint8_t* p) {
        T v;
        __builtin_memcpy(&v, p, sizeof(v));
        return little(v);
    }
    template <class T> static void load(T* to, const uint8_t* p, size_t count) {
        if constexpr (abi::is_big_endian()) {
            for (size_t i = 0; i < count; ++i) to[i] = load<T>(p + i * sizeof(T));
        } else __builtin_memcpy(to, p, count * sizeof(T));
    }
    template <class T> static void store(uint8_t* p, const T& v) {
        if constexpr (std::is_array_v<T>) {
            for (const auto& e : v) store(p, e), p += sizeof(e);
        } else {
            const T image = little(v);
            __builtin_memcpy(p, &image, sizeof(image));
        }
    }
    template <class T> static void store(uint8_t* p, const T* from, size_t count) {
        if constexpr (abi::is_big_endian()) {
            for (size_t i = 0; i < count; ++i) store(p + i * sizeof(T), from[i]);
        } else __builtin_memcpy(p, from, count * sizeof(T));
    }

    // Maps RAM where it was, or takes it away: accesses exit then.
    bool map(uint64_t gpa, uint64_t bytes, bool present);

    // Zeroes memory that at() gave, and frees its pages until their next use.
    void give_back(abi::IoRing& ring, uint8_t* p, uint64_t bytes);

    bool set_ldt(uint32_t first, uint32_t count, const uint64_t* descriptors);
    bool decode_ldt(uint16_t sel, abi::x86::VmSeg& out, bool* not_present = nullptr) const;
    bool get_regs(abi::x86::VmRegs& r) {
        if (_software) return r = _soft_regs, true;
        return op(abi::kVmGetRegs, &r) == 0;
    } // of the first vCPU
    bool set_regs(const abi::x86::VmRegs& r);
    // A software CPU can return a complete register image, including hidden segment state.
    void save_software_regs(const abi::x86::VmRegs& r) { _soft_regs = r; }

    // From any thread, each with its own ring
    int32_t call(abi::IoRing& ring, abi::VmOp op, void* arg, uint64_t aux0, uint64_t aux1 = 0, uint64_t aux2 = 0);
    int32_t run_with_regs(abi::IoRing& ring, uint32_t vcpu, const abi::x86::VmRegs& regs, abi::x86::VmRun& r);
    int32_t run_with_regs(uint32_t vcpu, const abi::x86::VmRegs& regs, abi::x86::VmRun& r);
    bool add_vcpu();
    void kick(uint32_t vcpu);
    // The interrupt controller of the kernel, as the architecture has it, and the level of one of its interrupts
    bool create_irq_chip(uint64_t a0 = 0, uint64_t a1 = 0, uint64_t a2 = 0) {
        if (_software || _fd < 0) return false;
        if (call(_ring, abi::kVmCreateIrqChip, nullptr, a0, a1, a2) != 0) return false;
        _irqchip = true;
        return true;
    }
    bool create_irqchip(uint64_t a0 = 0, uint64_t a1 = 0, uint64_t a2 = 0) { return create_irq_chip(a0, a1, a2); }
    bool irqchip() const { return _irqchip; }
    void set_irq(uint32_t irq, bool level, uint32_t vcpu = 0);
    bool msi(uint64_t addr, uint32_t data);
    bool register_ioevent(const abi::VmIoEvent& ev);

private:
    static constexpr uint32_t kMaxShown = 64;
    struct alignas(8) Shown {
        alignas(8) uint64_t gpa;
        alignas(8) uint64_t bytes;
        uint8_t* host;
        uint8_t writable;
    };
    int32_t op(abi::VmOp op, void* arg) { return call(_ring, op, arg, 0); }
    void hide(uint64_t gpa, uint64_t bytes = 1);

    abi::IoRing _ring{};
    abi::VmCaps _caps{};
    int32_t _fd = -1;
    uint32_t _shm = 0;
    uint8_t* _ram = nullptr;
    uint64_t _ram_size = 0, _ram_base = 0;
    Mutex _shown_mutex;
    Shown _shown[kMaxShown]{};
    uint32_t _shown_count = 0;
    uint32_t _shown_seq = 0;
    uint32_t _map_gen = 0;
    bool _software = false;
    bool _irqchip = false;
    abi::x86::VmRegs _soft_regs{};
    std::vector<uint64_t> _ldt{};
};

} // namespace vrtl
