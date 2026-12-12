#pragma once

#include <stddef.h>
#include <stdint.h>

namespace hal {

// Word-size-agnostic types for 32-bit and 64-bit portability.
using PhysAddr = uint64_t;
using VirtAddr = uintptr_t;
using Word = uintptr_t;
using CpuId = uint32_t;
using IrqId = uint32_t;
using AspaceId = uint32_t;

inline constexpr uint32_t kAbiVersion = 10;
inline constexpr size_t kMaxMemRegions = 16;
inline constexpr size_t kMaxBootModules = 32;
inline constexpr size_t kMaxCpus = 8;
inline constexpr AspaceId kInvalidAspace = 0;

enum MemRegionKind : uint32_t {
    kMemUsable   = 1,
    kMemReserved = 2,
    kMemMmio     = 3,
};

enum MapFlags : uint32_t {
    kMapRead   = 1u << 0,
    kMapWrite  = 1u << 1,
    kMapExec   = 1u << 2,
    kMapDevice = 1u << 3,
};

struct MemRegion {
    PhysAddr base;
    uint64_t size;
    uint32_t kind;
    uint32_t reserved;
};

struct BootModule {
    const char* name;
    const uint8_t* data;
    size_t size;
};

// Opaque, arch-independent storage for a user task's saved integer + FPU/SIMD register state.
struct alignas(16) TaskContext {
    uint8_t storage[320];
    alignas(16) uint8_t fpu[544];
    uint8_t fpu_valid;
};

// Platform-normalized boot information passed from the pre-loaded HAL to the microkernel.
struct BootInfo {
    uint32_t abi_version;
    uint32_t word_bits;
    CpuId boot_cpu_id;
    uint32_t page_size;
    PhysAddr platform_blob;
    uint64_t timer_freq_hz;
    VirtAddr user_vbase;       // Base virtual address of per-process user window
    size_t   user_vsize;       // Size of per-process user virtual window
    const MemRegion* mem_regions;
    uint32_t mem_region_count;
    const BootModule* modules;
    uint32_t module_count;
    uint32_t cpu_count;
    uint32_t console_kind;     // abi::ConsoleDevKind
    uint32_t console_io_port;
    uint32_t console_irq;
    uint32_t reserved_pad;
    PhysAddr console_phys;
    PhysAddr blk_mmio_phys;    // Physical address of VirtIO-MMIO block device (or 0)
    PhysAddr net_mmio_phys;    // Physical address of VirtIO-MMIO net device (or 0)
    uint32_t blk_io_port;      // I/O BAR0 of VirtIO-PCI legacy block device (or 0)
    uint32_t net_io_port;      // I/O BAR0 of VirtIO-PCI legacy net device (or 0)
    uint32_t blk_irq;          // Hardware IRQ of VirtIO block device (or 0)
    uint32_t net_irq;          // Hardware IRQ of VirtIO net device (or 0)
    const char* arch_name;
    const char* platform_name;
    PhysAddr fb_phys = 0;      // Boot/firmware-initialized linear framebuffer PA (or 0)
    uint32_t fb_width = 0;
    uint32_t fb_height = 0;
    uint32_t fb_pitch = 0;     // Bytes per scanline
    uint32_t fb_bpp = 0;       // Bits per pixel
    size_t   fb_vsize = 0;     // Dedicated high-res FB aperture size above user_vbase+user_vsize (0 = use user window)
    uintptr_t phys_map_base = 0; // Kernel direct-map base for physical RAM (0 = identity, KSEG0 on mips64)
    PhysAddr acpi_lapic_base = 0;  // ACPI MADT Local APIC physical base (or 0)
    PhysAddr acpi_ioapic_base = 0; // ACPI MADT IOAPIC physical base (or 0)
    PhysAddr acpi_ecam_base = 0;   // ACPI MCFG PCIe ECAM physical base (or 0)
    uint32_t acpi_ecam_end_bus = 0;// ACPI MCFG PCIe ECAM end bus
    uint32_t acpi_cpu_count = 0;   // ACPI MADT enabled CPU count
};

// Microkernel callbacks invoked by the HAL on interrupts/syscalls/faults.
struct KernelCallbacks {
    void (*on_timer_tick)();
    intptr_t (*on_syscall)(Word num, Word arg0, Word arg1, Word arg2);
    void (*on_user_fault)(Word cause, VirtAddr pc, VirtAddr fault_addr);
    void (*on_ipi)(CpuId cpu_id);
    void (*on_irq)(IrqId irq);
};

// Direct-call operations table exported by the same-privilege HAL.
struct HalOps {
    void (*console_putc)(char c);
    void (*console_write)(const char* str, size_t len);
    uint64_t (*timer_now)();
    void (*timer_set_next)(uint64_t deadline_ticks);
    uint64_t (*rtc_read_epoch)();
    void (*register_callbacks)(const KernelCallbacks* callbacks);
    bool (*irq_enable)(IrqId irq);

    // Per-process address space management.
    AspaceId (*aspace_create)();
    void (*aspace_destroy)(AspaceId aspace);
    bool (*aspace_map_page)(AspaceId aspace, VirtAddr va, PhysAddr pa, uint32_t flags);
    void (*aspace_switch)(AspaceId aspace);

    // Physical-memory byte copy (for ELF loading into non-active aspaces) & user-VA copy.
    void (*phys_write)(PhysAddr pa, const void* src, size_t len);
    void (*phys_zero)(PhysAddr pa, size_t len);
    bool (*copy_from_user)(void* dst, VirtAddr src_user, size_t len);
    bool (*copy_to_user)(VirtAddr dst_user, const void* src, size_t len);

    // Task context & preemptive switching.
    void (*task_init_context)(TaskContext* ctx, VirtAddr entry, VirtAddr user_sp, Word arg0);
    Word (*ctx_get_retval)(const TaskContext* ctx);
    void (*ctx_set_retval)(TaskContext* ctx, Word value);
    void (*task_grant_io)(TaskContext* ctx);
    void (*task_set_current)(TaskContext* ctx, AspaceId aspace);
    void (*task_run_current)();

    // PCI configuration space access (optional; returns 0xFFFFFFFF if absent).
    uint32_t (*pci_read32)(uint8_t bus, uint8_t slot, uint8_t func, uint8_t offset);
    void (*pci_write32)(uint8_t bus, uint8_t slot, uint8_t func, uint8_t offset, uint32_t val);

    // Multi-kernel SMP & power.
    CpuId (*cpu_id)();
    bool (*cpu_start)(CpuId target_cpu, void (*entry)(CpuId cpu_id));
    void (*ipi_send)(CpuId target_cpu);
    void (*cpu_idle)();
    void (*halt)();
    void (*shutdown)();
    // Wait once, servicing pending interrupts. Enter and return with IRQs masked.
    void (*wait_for_interrupt)();
};

} // namespace hal

extern "C" [[noreturn]] void kern_main(const hal::HalOps& ops,
                                          const hal::BootInfo& boot);
