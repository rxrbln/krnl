// Second-stage translation tables of guests: a root of whole pages, two or three levels below it, pages of 4 KiB and 2 MiB
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"

namespace hal {

// E is the format of an entry: valid(), is_leaf() of an entry of the middle level, phys(), table(), leaf() and
// part(), the n-th page of a leaf of 2 MiB; where devices are mapped, device() as well. With E::kLevels 4 the entries
// of the root are tables of 512 GiB.
template <class E> struct Stage2 {
    static constexpr uint64_t kPage = 4096, kMega = 512 * kPage, kGiga = 512 * kMega, kTop = 512 * kGiga;

    struct Vm : hal::Vm {
        PhysAddr root = 0;
        void* vcpus = nullptr;
        uint32_t changes = 0; // of the tables: a vCPU that has seen fewer flushes its TLB
    };

    const KernelCallbacks* const* callbacks = nullptr; // the HAL's pointer to them, set once the kernel registered
    uintptr_t (*phys_ptr)(PhysAddr) = nullptr;

    uint64_t* table(PhysAddr pa) const { return reinterpret_cast<uint64_t*>(phys_ptr(pa)); }

    // Zeroed, at a multiple of their size
    PhysAddr alloc_pages(size_t pages) const {
        const PhysAddr pa = !*callbacks ? 0 : pages == 1 ? (*callbacks)->alloc_pt_page() : (*callbacks)->alloc_pt_block(pages);
        if (pa) __builtin_memset(table(pa), 0, pages * kPage);
        return pa;
    }

    void free_pages(PhysAddr pa, size_t pages) const {
        if (pages == 1) (*callbacks)->free_pt_page(pa);
        else (*callbacks)->free_pt_block(pa, pages);
    }

    template <class T> T* create() const {
        static_assert(sizeof(T) <= kPage);
        const PhysAddr pa = alloc_pages(1);
        if (!pa) return nullptr;
        T* const p = reinterpret_cast<T*>(phys_ptr(pa));
        *p = T{};
        return p;
    }
    template <class T> void destroy(T* p) const { free_pages(reinterpret_cast<uintptr_t>(p) - phys_ptr(0), 1); }

    // M is Vm, or what a backend adds to it
    template <class M = Vm> M* create_vm(size_t root_pages) const {
        M* vm = create<M>();
        if (vm && !(vm->root = alloc_pages(root_pages))) destroy(vm), vm = nullptr;
        return vm;
    }

    // V is the vCPU, with vm and next
    template <class V> V* create_vcpu(Vm& vm) const {
        V* v = create<V>();
        if (v) v->vm = static_cast<decltype(v->vm)>(&vm), v->next = static_cast<V*>(vm.vcpus), vm.vcpus = v;
        return v;
    }

    template <class V> void destroy_vm(Vm& vm, size_t root_pages) const {
        for (V* v = static_cast<V*>(vm.vcpus); v;) {
            V* const next = v->next;
            destroy(v);
            v = next;
        }
        uint64_t* const root = table(vm.root);
        if (E::kLevels == 4) {
            for (size_t i = 0; i < root_pages * 512; ++i) {
                if (!E::valid(root[i])) continue;
                free_tables(table(E::phys(root[i])), 512);
                free_pages(E::phys(root[i]), 1);
            }
        } else {
            free_tables(root, root_pages * 512);
        }
        free_pages(vm.root, root_pages);
        destroy(&vm);
    }

    // What the entries of 1 GiB of a table point to
    void free_tables(const uint64_t* giga, size_t entries) const {
        for (size_t i = 0; i < entries; ++i) {
            if (!E::valid(giga[i])) continue;
            uint64_t* const mid = table(E::phys(giga[i]));
            for (size_t k = 0; k < 512; ++k)
                if (E::valid(mid[k]) && !E::is_leaf(mid[k])) free_pages(E::phys(mid[k]), 1);
            free_pages(E::phys(giga[i]), 1);
        }
    }

    // The table an entry points to, made if there is none. Tables stay until the VM goes: other CPUs may walk them.
    uint64_t* next(uint64_t& e, bool make) const {
        if (!E::valid(e)) {
            const PhysAddr pa = make ? alloc_pages(1) : 0;
            if (!pa) return nullptr;
            __atomic_store_n(&e, E::table(pa), __ATOMIC_RELEASE);
        }
        return table(E::phys(e));
    }

    // The entry of 1 GiB for gpa: in the root, or with four levels in the table below it
    uint64_t* giga_entry(Vm& vm, uint64_t gpa, bool make) const {
        if (E::kLevels != 4) return &table(vm.root)[gpa / kGiga];
        uint64_t* const giga = next(table(vm.root)[gpa / kTop], make);
        return giga ? &giga[(gpa / kGiga) & 511] : nullptr;
    }

    // The host's address of a guest physical one below the limit of the tables, 0 where nothing is mapped
    PhysAddr find(Vm& vm, uint64_t gpa) const {
        uint64_t* const giga = giga_entry(vm, gpa, false);
        uint64_t* const mid = giga ? next(*giga, false) : nullptr;
        if (!mid) return 0;
        const uint64_t e = mid[(gpa / kMega) & 511];
        if (!E::valid(e)) return 0;
        if (E::is_leaf(e)) return E::phys(e) + (gpa & (kMega - 1));
        const uint64_t low = table(E::phys(e))[(gpa / kPage) & 511];
        return E::valid(low) ? E::phys(low) + (gpa & (kPage - 1)) : 0;
    }

    // hpa 0 takes the pages away. A page of 2 MiB that loses a part becomes a table, or with zap_on_oom nothing.
    bool map(Vm& vm, uint64_t max_gpa, uint64_t gpa, PhysAddr hpa, size_t pages, bool writable, bool zap_on_oom) const {
        return put(vm, max_gpa, gpa, hpa, pages, zap_on_oom, [writable](PhysAddr pa, bool page) { return E::leaf(pa, writable, page); });
    }

    // Registers of a device of the host, which the guest reads and writes
    bool map_device(Vm& vm, uint64_t max_gpa, uint64_t gpa, PhysAddr hpa, size_t pages) const {
        return put(vm, max_gpa, gpa, hpa, pages, false, [](PhysAddr pa, bool page) { return E::device(pa, page); });
    }

    // leaf(pa, page) is the entry of a page of 4 KiB, or of 2 MiB
    template <class F> bool put(Vm& vm, uint64_t max_gpa, uint64_t gpa, PhysAddr hpa, size_t pages, bool zap_on_oom, F leaf) const {
        if (gpa >= max_gpa || pages > (max_gpa - gpa) / kPage) return false;
        // Invalid PTEs are never cached in ARM64 Stage-2, RISC-V G-stage, or PPC Radix TLBs.
        // Only bump vm.changes (triggering peer vCPU TLB flushes) when unmapping or overwriting valid entries.
        bool invalidated = (hpa == 0);
        if (invalidated) __atomic_add_fetch(&vm.changes, 1u, __ATOMIC_SEQ_CST);
        while (pages) {
            const size_t in_giga = static_cast<size_t>((kGiga - (gpa & (kGiga - 1))) / kPage);
            const size_t in_mega = static_cast<size_t>((kMega - (gpa & (kMega - 1))) / kPage);
            size_t done = 1;
            uint64_t* const giga = giga_entry(vm, gpa, hpa != 0);
            uint64_t* const mid = giga ? next(*giga, hpa != 0) : nullptr;
            if (!mid) {
                if (hpa) return false;
                done = giga ? in_giga : static_cast<size_t>((kTop - (gpa & (kTop - 1))) / kPage);
            } else {
                uint64_t& e = mid[(gpa / kMega) & 511];
                if (in_mega == 512 && pages >= 512 && !(hpa & (kMega - 1)) && (!E::valid(e) || E::is_leaf(e))) {
                    if (E::valid(e)) invalidated = true;
                    __atomic_store_n(&e, hpa ? leaf(hpa, false) : 0, __ATOMIC_RELEASE);
                    done = 512;
                } else if (!E::valid(e) && !hpa) {
                    done = in_mega;
                } else {
                    if (E::is_leaf(e)) {
                        invalidated = true;
                        const PhysAddr pa = alloc_pages(1);
                        if (!pa && !(zap_on_oom && !hpa)) return false;
                        if (pa) {
                            for (size_t i = 0; i < 512; ++i) table(pa)[i] = E::part(e, i);
                            __atomic_store_n(&e, E::table(pa), __ATOMIC_RELEASE);
                        } else {
                            __atomic_store_n(&e, uint64_t{0}, __ATOMIC_RELEASE);
                            done = in_mega;
                        }
                    }
                    if (done == 1) {
                        uint64_t* const low = next(e, hpa != 0);
                        if (!low) return false;
                        uint64_t& pte = low[(gpa / kPage) & 511];
                        if (E::valid(pte)) invalidated = true;
                        __atomic_store_n(&pte, hpa ? leaf(hpa, true) : 0, __ATOMIC_RELEASE);
                    }
                }
            }
            if (done > pages) done = pages;
            gpa += done * kPage;
            if (hpa) hpa += done * kPage;
            pages -= done;
        }
        if (invalidated) __atomic_add_fetch(&vm.changes, 1u, __ATOMIC_SEQ_CST);
        return true;
    }

    // Guests share one VMID: what another vCPU left on this CPU, this one elsewhere, or older tables, is to flush.
    // V has vm, cpu and seen.
    template <class V> static bool stale(V& v, uint32_t cpu, void*& last) {
        const uint32_t changes = __atomic_load_n(&v.vm->changes, __ATOMIC_SEQ_CST);
        if (last == &v && v.cpu == cpu && v.seen == changes) return false;
        last = &v, v.cpu = cpu, v.seen = changes;
        return true;
    }
};

} // namespace hal
