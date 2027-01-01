// Page allocator with and without memory outside of the kernel's direct map
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "kern/pmm.h"
#include "kern/page_array.h"
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>
#include <vector>

using kern::PageUse;
using kern::Pmm;
using hal::PhysAddr;

namespace {

constexpr PhysAddr kMiB = 1u << 20;
hal::CpuId g_cpu = 0;
int g_failed = 0;

#define CHECK(c) do { if (!(c)) { std::printf("%s:%d: %s\n", __FILE__, __LINE__, #c); if (++g_failed > 20) std::exit(1); } } while (0)

struct Run {
    size_t pages;
    PageUse use;
};

void random_use(const char* name, const std::vector<hal::MemRegion>& regions, PhysAddr high, uint32_t cpus) {
    void* low = std::aligned_alloc(Pmm::kPageSize, 256 * kMiB); // the metadata lies here
    static Pmm pmm;
    pmm.init(regions.data(), static_cast<uint32_t>(regions.size()), reinterpret_cast<uintptr_t>(low), cpus, 0, high);
    pmm.set_cpu_id_fn([] { return g_cpu; });
    const size_t at_start = pmm.free_pages();
    std::map<PhysAddr, Run> runs;
    auto in_ram = [&](PhysAddr pa, PhysAddr end) {
        for (const auto& r : regions) if (pa >= r.base && end <= r.base + r.size) return true;
        return false;
    };
    auto take = [&](PhysAddr pa, size_t n, PageUse use) {
        const PhysAddr end = pa + n * Pmm::kPageSize;
        CHECK(in_ram(pa, end));
        if (high && (use == PageUse::kKernel || use == PageUse::kPageTable)) CHECK(end <= high);
        const auto next = runs.lower_bound(pa);
        CHECK(next == runs.end() || next->first >= end);
        CHECK(next == runs.begin() || std::prev(next)->first + std::prev(next)->second.pages * Pmm::kPageSize <= pa);
        runs[pa] = {n, use};
    };
    std::mt19937 rng(7);
    constexpr PageUse kUses[] = {PageUse::kKernel, PageUse::kUser, PageUse::kShm, PageUse::kPageTable};
    size_t from = 0;
    for (int step = 0; step < 400000; ++step) {
        g_cpu = rng() % cpus;
        const bool shrink = step / 100000 % 2;
        if (!runs.empty() && rng() % 100 < (shrink ? 65u : 35u)) {
            auto it = runs.lower_bound(rng() % (high ? high + 1024 * kMiB : 1024 * kMiB));
            if (it == runs.end()) it = runs.begin();
            pmm.free_contiguous(it->first, it->second.pages);
            runs.erase(it);
            continue;
        }
        const PageUse use = kUses[rng() % 4];
        const PhysAddr limit = high && rng() % 2 ? high + 256 * kMiB : 128 * kMiB;
        size_t n = 1;
        PhysAddr pa = 0;
        switch (rng() % 8) {
        case 0: n = 1 + rng() % 40, pa = pmm.alloc_contiguous(n, use); break;
        case 1: n = size_t{1} << rng() % 6, pa = pmm.alloc_aligned(n, use); if (pa) CHECK((pa & (n * Pmm::kPageSize - 1)) == 0); break;
        case 2: n = 1 + rng() % 9, pa = pmm.alloc_contiguous_below(n, limit, 0, use); if (pa) CHECK(pa + n * Pmm::kPageSize <= limit); break;
        case 3: pa = pmm.alloc_page_below(limit, from, use); if (pa) CHECK(pa < limit); break;
        default: pa = pmm.alloc_page(use); break;
        }
        if (pa) take(pa, n, use);
    }
    for (const auto& [pa, run] : runs) pmm.free_contiguous(pa, run.pages);
    CHECK(pmm.free_pages() == at_start);
    for (const PageUse use : kUses) CHECK(pmm.used_pages(use) == 0);

    // programs take all they get: the kernel still has its reserve, and every page comes back
    g_cpu = 0;
    std::vector<PhysAddr> all;
    size_t in_high = 0, late = 0; // late: high pages after the first low one, at most the rest of one batch
    bool below = false;
    pmm.drain_per_cpu_caches();
    while (const PhysAddr pa = pmm.alloc_page(PageUse::kUser)) {
        if (high && pa >= high) {
            late += below;
            ++in_high;
        } else {
            below = true;
        }
        all.push_back(pa);
    }
    if (high) {
        CHECK(in_high != 0);
        CHECK(late <= Pmm::kPerCpuBatch);
        CHECK(!pmm.can_spare(1));
        size_t kernel = 0;
        while (const PhysAddr pa = pmm.alloc_page(PageUse::kPageTable)) {
            all.push_back(pa);
            CHECK(pa < high);
            ++kernel;
        }
        CHECK(kernel >= 1000);
    }
    CHECK(pmm.free_pages() == 0);
    CHECK(all.size() == at_start);
    for (const PhysAddr pa : all) pmm.free_page(pa);
    CHECK(pmm.free_pages() == at_start);
    std::free(low);
    std::printf("%s: %zu pages, %zu high\n", name, at_start, in_high);
}

void sorted_pages() {
    void* low = std::aligned_alloc(Pmm::kPageSize, 16 * kMiB);
    const uintptr_t old_direct_base = kern::PageHeap::direct_base;
    kern::PageHeap::direct_base = reinterpret_cast<uintptr_t>(low);
    static Pmm pmm;
    auto region = hal::MemRegion{kMiB, 15 * kMiB, hal::kMemUsable, 0};
    pmm.init(&region, 1, reinterpret_cast<uintptr_t>(low), 1, 0, 0);
    kern::PageArray pages{};
    constexpr hal::VirtAddr inserted[] = {0x4000, 0x1000, 0x3000, 0x2000};
    for (size_t i = 0; i < 4; ++i) CHECK(pages.insert_by_va(pmm, 0x100000 + i * Pmm::kPageSize, inserted[i], 0));
    CHECK(pages.size() == 4);
    for (size_t i = 0; i < 4; ++i) {
        const hal::VirtAddr va = (i + 1) * Pmm::kPageSize;
        CHECK(pages[i].va == va);
        CHECK(pages.find_by_va(va) == i);
    }
    CHECK(pages.find_by_va(0) == pages.size());
    CHECK(pages.find_by_va(0x5000) == pages.size());
    pages.clear(pmm);
    kern::PageHeap::direct_base = old_direct_base;
    std::free(low);
    std::printf("sorted_pages: %s\n", g_failed ? "FAILED" : "PASS");
}

} // namespace

int main() {
    auto ram = [](PhysAddr base, uint64_t size) { return hal::MemRegion{base, size, hal::kMemUsable, 0}; };
    sorted_pages();
    random_use("direct map only", {ram(kMiB, 127 * kMiB)}, 0, 2);
    random_use("jz4780 1 GiB", {ram(8 * kMiB, 248 * kMiB), ram(0x30000000u, 768 * kMiB)}, 0x30000000u, 2);
    random_use("one region across the end", {ram(kMiB, 511 * kMiB)}, 256 * kMiB, 3);
    std::printf("pmm_test: %s\n", g_failed ? "FAILED" : "PASS");
    return g_failed != 0;
}
