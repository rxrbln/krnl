// Microkernel: kexec image staging
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"

namespace kern_int {


#if defined(__i386__) || defined(__x86_64__) || defined(__aarch64__)
struct KexecImage {
    hal::PhysAddr pa;
    size_t pages;
    uint32_t image;

    void release() {
        if (pa) g_pmm.free_contiguous(pa, pages);
        *this = {};
    }

    bool handoff(bool execute) const {
        const auto scratch = pa + (pages - 3u) * kern::Pmm::kPageSize;
        return g_hal->kexec(image, scratch, execute);
    }
};

KexecImage g_kexec_image{};

int32_t handle_kexec(Task* t, const abi::Sqe& sqe) {
    if (!t || t->id != 0 || !(t->caps & abi::kCapSuper)) return abi::kErrPerm;
    if (!g_hal->kexec) return abi::kErrNotImpl;
    auto& staged = g_kexec_image;
    if (sqe.op_flags == abi::kKexecAbort) {
        staged.release();
        return 0;
    }
    if (sqe.op_flags == abi::kKexecExecute) {
        if (!staged.pa) return abi::kErrNoEnt;
        if (current_cpu() != g_boot->boot_cpu_id || !kexec_dma_ready()) return abi::kErrBusy;
        staged.handoff(true);
        return abi::kErrIo;
    }
    if (sqe.op_flags != abi::kKexecStage) return abi::kErrInval;
    if (staged.pa) return abi::kErrBusy;
    if (sqe.len > (128u << 20)) return abi::kErrTooBig;
#ifdef __aarch64__
    // Stage the fixed-address Image above its destination. The trampoline
    // copies forward, so even a larger replacement can overlap the source.
    constexpr size_t page = kern::Pmm::kPageSize;
    if (sqe.len < 84 || sqe.addr + sqe.len < sqe.addr) return abi::kErrInval;
    const size_t pages = (sqe.len + page - 1) / page + 3;
    const auto pa = g_pmm.alloc_contiguous_below(pages, 1ULL << 32, 0, kern::PageUse::kKernel);
    if (!pa) return abi::kErrNoMem;
    KexecImage candidate{pa, pages, static_cast<uint32_t>(pa)};
    auto* image = reinterpret_cast<uint8_t*>(g_boot->phys_map_base + pa);
    if (!copy_from_user(image, sqe.addr, sqe.len)) {
        candidate.release();
        return abi::kErrPerm;
    }
    auto* manifest = reinterpret_cast<uint32_t*>(image + 72);
    const uint32_t checksum = manifest[1];
    manifest[1] = 0;
    if (manifest[0] != sqe.len || kern::adler32(image, sqe.len) != checksum) {
        candidate.release();
        return abi::kErrInval;
    }
    manifest[1] = checksum;
#else
    if (sqe.len <= kern::bzimage::kSetup + 0x1000 || sqe.addr + sqe.len < sqe.addr) return abi::kErrInval;

    // The manifest is just an allocation hint until the private copy has been checked.
    uint32_t end;
    if (!copy_from_user(&end, sqe.addr + kern::bzimage::kManifest + 8, sizeof(end))) return abi::kErrPerm;
    if (end < kern::bzimage::kBase + sqe.len - kern::bzimage::kSetup || (end & 4095)) return abi::kErrInval;
    constexpr size_t page = kern::Pmm::kPageSize;
    // The setup bytes precede a page-aligned kernel. Leave the last three
    // pages for the transition code, boot_params and the command line.
    if (end - kern::bzimage::kBase > (128u << 20)) return abi::kErrTooBig;
    const size_t pages = 1 + (end - kern::bzimage::kBase) / page + 3;
    const auto pa = g_pmm.alloc_contiguous_below(pages, 1ULL << 32, 0, kern::PageUse::kKernel);
    if (!pa) return abi::kErrNoMem;
    const auto base = static_cast<uint32_t>(pa + page);
    auto* image = reinterpret_cast<uint8_t*>(g_boot->phys_map_base + base - kern::bzimage::kSetup);
    KexecImage candidate{pa, pages, 0};
#ifdef __i386__
    // The copy covers the size in memory, so the scratch pages are above the destination too.
    const bool ok = copy_from_user(image, sqe.addr, sqe.len) && kern::bzimage::valid32(image, sqe.len, end);
    candidate.image = base;
#else
    const bool ok = copy_from_user(image, sqe.addr, sqe.len) && kern::bzimage::valid(image, sqe.len, end) &&
                    kern::bzimage::relocate(image, sqe.len, base);
    if (ok) candidate.image = base + (kern::bzimage::word(image + 0x214) - kern::bzimage::kBase);
#endif
    if (!ok) {
        candidate.release();
        return abi::kErrInval;
    }
#endif
    if (!candidate.handoff(false)) {
        candidate.release();
        return abi::kErrNotImpl;
    }
    staged = candidate;
    return 0;
}
#endif

// Device, IRQ and memory resources of an exited task: released at exit (reclaim_exited_tasks) or when
// reaped, whichever comes first; the task record with its exit code waits for the parent.
void release_task_resources(Task& child) {
    drop_call_pin_cache(child);
#if defined(__i386__) || defined(__x86_64__) || defined(__aarch64__)
    if (child.id == 0) g_kexec_image.release();
#endif
    const uint32_t slot = child.slot;
    for (const uint32_t irq : child.irqs) {
        const IrqClaim* c = irq_claim(irq, slot);
        const bool pending = c->pending;
        kern::Vec<IrqClaim>& claims = g_irq_lines[irq].claims;
        claims.erase(static_cast<size_t>(c - claims.begin()));
        if (pending && !claims.empty()) irq_unmask_if_serviced(irq);
        if (claims.empty()) msi_set_masked(g_irq_lines[irq], true); // until the next claim
    }
    child.irqs.release();
    {
        kern::SpinLockGuard sg(g_shm_lock);
        for (ShmObject& o : g_shm) o.allowed.remove(slot);
    }
    if (!child.is_thread) {
        release_pci_bindings(child.id);
        close_task_fds(child);
        DmaKeep* const keep = dma_keep_of(child.id);
        if (child.aspace != hal::kInvalidAspace) {
            release_task_shm(child, keep);
            free_task_vmas(child, child.aspace);
            tlb_shootdown_broadcast(child.aspace);
            g_hal->aspace_destroy(child.aspace);
            child.aspace = hal::kInvalidAspace;
        } else {
            release_task_shm(child, keep);
        }
        if (keep) {
            child.owned.free_all_but_dma(g_pmm);
            keep->pages.transfer_from(g_pmm, child.owned);
            keep->ended = true;
            for (const PciDevice& d : g_pci_devs)
                if (d.dma_keep != 0 && &g_dma_keeps[d.dma_keep - 1u] == keep) log_dma_kept(d, *keep, "was not stopped, keeps");
        }
        child.owned.free_all_and_clear(g_pmm);
        child.vm.release();
    } else {
        release_task_shm(child);
        child.aspace = hal::kInvalidAspace;
        leave_process(child);
        child.owned.clear(g_pmm);
    }
}

} // namespace kern_int
