// Host test with synthetic registers, DMA and a volatile controller cache.
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/blk_drv.h"
#include "protocol.h"
#include <cassert>
#include <cstdlib>
#include <cstring>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
}

namespace blk {
namespace {
constexpr uint64_t first = 0xfffffffeULL;
constexpr uint32_t sector = 512, pa = 0x1234000;
uint32_t mmio[64];
constexpr unsigned stride = ciss::kData + ciss::kPayload;
uint8_t buffers[ciss::kDepth][stride], cache[ciss::kBatch], disk[ciss::kBatch];
unsigned pending;
bool duplicate;
unsigned fail_slot = ciss::kDepth;
bool fail, timeout, wrong_tag;
unsigned submissions;

void complete() {
    // The last request register write identifies the highest posted
    // slot. Return completion tags in reverse order.
    if (!pending) pending = (mmio[0x40 / 4] - pa) / stride + 1;
    assert(pending <= ciss::kDepth);
    const unsigned index = --pending;
    const bool error = fail || index == fail_slot;
    auto* dma = buffers[index];
    ++submissions;
    auto* data = dma + 4096;
    const auto* cdb = dma + 24;
    const uint32_t bytes = abi::rd_le32(dma + 60);
    const uint64_t lun = abi::rd_le64(dma + 12);
    assert(abi::rd_le64(dma + 52) == pa + index * stride + 4096);
    if (cdb[0] == 0x27) {
        assert(!lun && cdb[6] == 0xc2 && bytes == 4 && !abi::rd_le32(data));
        assert(dma[21] == 0x60);
        if (!error) std::memcpy(disk, cache, sizeof(cache));
    } else {
        assert(lun == 0x40000001);
        const bool wide = cdb[0] == 0x8a || cdb[0] == 0x88;
        const uint64_t lba = wide ? abi::rd_be64(cdb + 2) : abi::rd_be32(cdb + 2);
        const uint32_t n = wide ? abi::rd_be32(cdb + 10) : abi::rd_be16(cdb + 7);
        assert(lba >= first && lba < first + 128 && n && n <= first + 128 - lba && bytes == n * sector);
        auto* at = cache + (lba - first) * sector;
        if (cdb[0] == 0x2a || cdb[0] == 0x8a) {
            assert(dma[21] == 0x60);
            if (!error) std::memcpy(at, data, bytes);
        } else {
            assert((cdb[0] == 0x28 || cdb[0] == 0x88) && dma[21] == 0xa0);
            std::memcpy(data, at, bytes);
        }
    }
    if (duplicate && !index) return;
    mmio[0x44 / 4] = abi::rd_le32(dma + 4) + (wrong_tag ? 32 : 0) + (error ? 2 : 0);
}
} // namespace

// The simple transport passes nullptr for its IRQ. Complete the request
// synchronously at that polling boundary, without starting any kernel services.
template<class Done>
bool wait_done(abi::IoRing&, decltype(nullptr), uint32_t, Done done) {
    if (timeout) return false;
    complete();
    return done();
}
} // namespace blk

#include "driver.cc"

int main() {
    using namespace blk;
    static abi::IoRing ring{};
    Controller ctl;
    ctl.depth = ciss::kDepth;
    for (unsigned i = 0; i < ctl.depth; ++i)
        ctl.queue[i].dma = {reinterpret_cast<uintptr_t>(buffers[i]), pa + i * stride, stride};
    ctl.base = reinterpret_cast<uintptr_t>(mmio);
    Volume v{};
    v.ctl = &ctl;
    v.lun = 0x40000001;
    auto& d = v.dev;
    d.sectors = first + 16;
    d.sector_size = sector;
    constexpr char options[] = "ciss.rw=05:00.0/40000001";
    configure_access(v, ring, nullptr, "05:00.0");
    configure_access(v, ring, options, "06:00.0");
    assert(!submissions && !d.write_sector && !d.sync);
    fail = true;
    configure_access(v, ring, options, "05:00.0");
    assert(submissions == 1 && !d.write_sector && !d.sync);
    fail = false;
    configure_access(v, ring, options, "05:00.0");
    assert(submissions == 2 && d.write_sector && d.sync && !d.discard);

    char input[4096], output[4096];
    for (unsigned i = 0; i < sizeof(input); ++i) input[i] = static_cast<char>(i * 17 + 3);
    assert(!d.write_sector(&d, ring, first, input, 511));
    assert(!d.write_sector(&d, ring, d.sectors - 1, input, 1024));
    assert(!d.write_sector(&d, ring, first, nullptr, 512));
    assert(submissions == 2);
    assert(d.write_sector(&d, ring, first, input, sector));
    assert(d.write_sector(&d, ring, first + 1, input, sizeof(input)));
    assert(d.write_sector(&d, ring, d.sectors - 1, input, sector));
    assert(!disk[0] && !cache[10 * sector]);
    fail = true;
    assert(!d.sync(&d, ring) && !disk[0]);
    assert(!d.write_sector(&d, ring, first + 10, input, sector));
    fail = false;
    assert(d.sync(&d, ring));
    std::memcpy(cache, disk, sizeof(cache));
    assert(!std::memcmp(disk, input, sector));
    assert(!std::memcmp(disk + 15 * sector, input, sector));
    assert(!disk[10 * sector]);
    assert(read_volume(&d, ring, first + 1, output, sizeof(output)));
    assert(!std::memcmp(input, output, sizeof(input)));
    d.sectors = first + 128;
    char batch[ciss::kBatch], result[ciss::kBatch];
    for (unsigned i = 0; i < sizeof(batch); ++i) batch[i] = static_cast<char>(i + i / 4096);
    const auto start = submissions;
    ctl.tag = 0xffffffc0u;
    assert(d.write_sector(&d, ring, first, batch, sizeof(batch)));
    assert(submissions == start + 4 && !pending && ctl.peak_write == 4);
    assert(d.sync(&d, ring) && !std::memcmp(batch, disk, sizeof(batch)));
    assert(read_volume(&d, ring, first, result, sizeof(result)));
    assert(ctl.peak_read == 4 && !std::memcmp(batch, result, sizeof(batch)));
    std::memset(result, 0, sizeof(result));
    assert(read_volume(&d, ring, first, result, ciss::kPayload + 1));
    assert(!std::memcmp(batch, result, ciss::kPayload + 1) && !result[ciss::kPayload + 1]);
    fail_slot = 2; // Other completions must still be consumed.
    result[0] = 42;
    assert(!read_volume(&d, ring, first, result, sizeof(result)));
    assert(!pending && !ctl.stopped && result[0] == 42);
    assert(!d.write_sector(&d, ring, first, batch, sizeof(batch)));
    assert(!pending && !ctl.stopped);
    fail_slot = ciss::kDepth;
    assert(d.sync(&d, ring));
    ctl.depth = 1;
    ctl.payload = 4096;
    assert(!d.write_sector(&d, ring, first, batch, 8192));
    assert(read_volume(&d, ring, first, result, 4096));
    ctl.depth = ciss::kDepth;
    ctl.payload = ciss::kPayload;
    duplicate = true;
    assert(!read_volume(&d, ring, first, result, sizeof(result)) && ctl.stopped);
    duplicate = false;
    ctl.stopped = false;
    wrong_tag = true;
    assert(!d.sync(&d, ring) && ctl.stopped);
    const auto before = submissions;
    assert(!d.write_sector(&d, ring, first, input, sector) && submissions == before);
    ctl.stopped = false;
    timeout = true;
    assert(!d.sync(&d, ring) && ctl.stopped);
}
