// HP Smart Array G6 (103c:323a), polled CISS simple transport, read-only by default.
// Register reference: Linux drivers/scsi/hpsa.h and hpsa.c (SA5).
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/blk_drv.h"
#include "protocol.h"
#include "common/klog.h"
#include "common/read_all.h"

namespace blk {
namespace {
using namespace ciss;

constexpr unsigned kDoorbell = 0x20, kMask = 0x34, kRequest = 0x40, kReply = 0x44;
constexpr unsigned kReady = 0xb0, kTableBar = 0xb4, kTableOffset = 0xb8;
constexpr uint32_t kSimple = 2, kEmpty = 0xffffffff;

volatile uint32_t& reg(uintptr_t base, unsigned offset) {
    return *reinterpret_cast<volatile uint32_t*>(base + offset);
}

// blk-srv dispatches synchronously. All logical volumes share one command slot.
struct Controller {
    uintptr_t base = 0;
    DmaMem dma;
    uint32_t tag = 0;
    unsigned refs = 1;
    bool stopped = false;

    void put(abi::IoRing& ring) {
        if (--refs) return;
        // A timed-out command may still DMA. Never recycle its pages.
        if (!stopped) dma.free(ring);
        usr::destroy(this);
    }

    uint8_t* data() { return reinterpret_cast<uint8_t*>(dma.va + kData); }

    bool start(abi::IoRing& ring, const abi::PciDevInfo& p) {
        base = abi::pci_bar_va(p, 0);
        usr::KlogLine log(ring);
        log.s("ciss: bar0 mapped=").x(static_cast<uint32_t>(p.bar[0].map_size));
        if (!base || !abi::pci_bar_is_mem(p, 0) || p.bar[0].map_size < kTableOffset + 4) return false;
        if (!wait_done(ring, nullptr, 5000, [&] { return reg(base, kReady) == 0xffff0000; })) {
            log.s(" firmware not ready, scratchpad=").x(reg(base, kReady));
            return false;
        }
        const unsigned selector = reg(base, kTableBar) & 0xffff;
        const uint32_t off = reg(base, kTableOffset);
        log.s(" selector=").x(selector, 4).s(" offset=").x(off);
        if (selector < 0x10 || selector > 0x24 || ((selector | off) & 3)) return false;
        const unsigned bar = (selector - 0x10) / 4;
        const uintptr_t va = abi::pci_bar_va(p, bar);
        log.s(" mapped=").x(static_cast<uint32_t>(p.bar[bar].map_size));
        if (!va || !abi::pci_bar_is_mem(p, bar) || uint64_t(off) + 36 > p.bar[bar].map_size) return false;
        const uintptr_t cfg = va + off;
        log.s(" signature=").x(reg(cfg, 0)).s(" support=").x(reg(cfg, 8)).s(" doorbell=").x(reg(base, kDoorbell));
        if (reg(cfg, 0) != 0x53534943 || !(reg(cfg, 8) & kSimple)) return false;
        if (!dma.alloc(ring, 2 * kData, kDma32) || dma.pa > kDma32 - 2 * kData || (dma.pa & 31)) {
            log.s(" DMA32 allocation failed");
            return false;
        }
        // Negotiate transport only. No controller reset or array configuration.
        reg(base, kMask) = 8;
        usr::pci_dma_on(ring, p);
        uint16_t command = 0;
        if (!usr::pci_cfg_read16(ring, abi::pci_encode_bdf(p.bus, p.slot, p.func), abi::kPciRegCommand, &command) ||
            !(command & abi::kPciCmdBusMaster)) {
            log.s(" bus mastering disabled");
            return false;
        }
        // The P410i can present ChangeReq already set after firmware handoff.
        // Check acknowledgement of our own request before submitting any I/O.
        reg(cfg, 16) = kSimple;
        reg(cfg, 20) = 0;
        blk_mb();
        reg(base, kDoorbell) = 1;
        const bool ack = wait_done(ring, nullptr, 5000, [&] { return !(reg(base, kDoorbell) & 1); });
        const uint32_t active = reg(cfg, 12), slots = reg(cfg, 32);
        log.s(" ack=").u(ack).s(" active=").x(active).s(" slots=").u(slots);
        if (!ack || !(active & kSimple) || !slots) return false;
        const uint32_t reply = reg(base, kReply);
        if (reply != kEmpty) {
            log.s(" pending reply=").x(reply);
            return false;
        }
        return true;
    }

    uint32_t run(abi::IoRing& ring, Op op, uint64_t lun, uint64_t lba = 0, uint32_t count = 0, uint32_t block = 0,
                 const char* input = nullptr) {
        if (stopped) return 0;
        auto* cmd = reinterpret_cast<uint8_t*>(dma.va);
        tag += 32;
        const uint32_t bytes = prepare(cmd, static_cast<uint32_t>(dma.pa), tag, op, lun, lba, count, block);
        if (!stage_data(data(), op, bytes, input)) return 0;
        blk_mb();
        reg(base, kRequest) = static_cast<uint32_t>(dma.pa);
        uint32_t reply = kEmpty;
        if (!wait_done(ring, nullptr, kIoTimeoutMs, [&] { reply = reg(base, kReply); return reply != kEmpty; }) ||
            (reply & ~3u) != tag) {
            stopped = true;
            usr::KlogLine(ring).s("ciss: stopped, unexpected completion or timeout, reply=").x(reply);
            return 0;
        }
        blk_mb();
        const uint32_t got = transferred(cmd + kError, reply, op, bytes);
        if (!got) usr::KlogLine(ring).s("ciss: failed opcode=").x(cmd[24]).s(" status=").x(abi::rd_le16(cmd + kError + 2));
        return got;
    }
};

struct Volume {
    BlkDev dev;
    Controller* ctl;
    uint64_t lun;
};

void release(BlkDev* dev, abi::IoRing& ring) {
    auto* v = reinterpret_cast<Volume*>(dev);
    v->ctl->put(ring);
    usr::destroy(v);
}

bool read_volume(BlkDev* dev, abi::IoRing& ring, uint64_t lba, char* out, size_t len) {
    auto& v = *reinterpret_cast<Volume*>(dev);
    if (!out || !len || len > kData || lba >= dev->sectors) return false;
    const uint32_t block = dev->sector_size;
    const uint32_t count = static_cast<uint32_t>((len + block - 1) / block);
    if (count > dev->sectors - lba || v.ctl->run(ring, Op::Read, v.lun, lba, count, block) != count * block) return false;
    __builtin_memcpy(out, v.ctl->data(), len);
    return true;
}

bool write_volume(BlkDev* dev, abi::IoRing& ring, uint64_t lba, const char* in, size_t len) {
    auto& v = *reinterpret_cast<Volume*>(dev);
    const uint32_t count = write_count(dev->sectors, dev->sector_size, lba, len);
    return in && count && v.ctl->run(ring, Op::Write, v.lun, lba, count, dev->sector_size, in) == len;
}

bool sync_volume(BlkDev* dev, abi::IoRing& ring) {
    return reinterpret_cast<Volume*>(dev)->ctl->run(ring, Op::Flush, 0) == 4;
}

void configure_access(Volume& v, abi::IoRing& ring, const char* options, const char* address) {
    usr::KlogLine mode(ring);
    mode.s("ciss: ").s(address).s(" lun=").x(static_cast<uint32_t>(v.lun));
    if (ciss::write_selected(options, address, v.lun)) {
        // Fail closed if the controller cannot complete a cache flush.
        if (sync_volume(&v.dev, ring)) {
            v.dev.sync = sync_volume;
            v.dev.write_sector = write_volume;
        } else mode.s(" flush probe failed");
    }
    mode.s(v.dev.write_sector ? " read-write" : " read-only");
}

Volume* volume(abi::IoRing& ring, Controller& ctl, uint64_t lun) {
    if (ctl.run(ring, Op::Capacity10, lun) != 8) return nullptr;
    uint64_t last = abi::rd_be32(ctl.data());
    uint32_t block = abi::rd_be32(ctl.data() + 4);
    if (last == UINT32_MAX) {
        if (ctl.run(ring, Op::Capacity16, lun) != 32) return nullptr;
        last = abi::rd_be64(ctl.data());
        block = abi::rd_be32(ctl.data() + 8);
    }
    if (!geometry(last, block)) return nullptr;
    auto* v = usr::make<Volume>();
    if (!v) return nullptr;
    ++ctl.refs;
    v->ctl = &ctl;
    v->lun = lun;
    v->dev.name = "ciss";
    v->dev.sector_size = block;
    v->dev.sectors = last + 1;
    v->dev.max_copy_bytes = kData;
    v->dev.read_sector = read_volume;
    v->dev.release = release;
    return v;
}
} // namespace

void probe_ciss(abi::IoRing& ring, const abi::PciDevInfo& p, usr::Vec<BlkDev*>& out) {
    if (abi::is_big_endian() || p.vendor != abi::kPciVendHp || p.device != abi::kPciDevHpSmartArrayG6 ||
        p.cls != abi::kPciClassStorage || p.sub != 4) return;
    const uint32_t bdf = abi::pci_encode_bdf(p.bus, p.slot, p.func);
    uint16_t model = 0;
    usr::pci_cfg_read16(ring, bdf, abi::kPciRegSubsys + 2, &model);
    usr::KlogLine log(ring);
    log.s("ciss: bdf=").x(bdf).s(" subsystem=").x(model);
    Controller* ctl = usr::make<Controller>();
    if (!ctl) return;
    const size_t first = out.size();
    if (ctl->start(ring, p)) {
        uint64_t luns[ciss::kMaxLuns];
        const uint32_t bytes = ctl->run(ring, ciss::Op::Report, 0);
        const uint32_t n = ciss::parse_luns(ctl->data(), bytes, luns);
        log.s(" logical=").u(n);
        char address[8];
        usr::pci_format_bdf(address, bdf);
        usr::Vec<char> line;
        const char* options = usr::read_all(ring, "/proc/cmdline", line) ? line.data() : nullptr;
        for (uint32_t i = 0; i < n && !ctl->stopped; ++i) {
            Volume* v = volume(ring, *ctl, luns[i]);
            if (!v) continue;
            v->dev.pci_bdf = bdf;
            if (!out.push(&v->dev)) {
                release(&v->dev, ring);
                continue;
            }
            configure_access(*v, ring, options, address);
        }
        if (ctl->stopped) {
            while (out.size() > first) {
                release(out[out.size() - 1], ring);
                out.pop();
            }
        }
        log.s(" registered=").u(static_cast<uint32_t>(out.size() - first));
    } else log.s(" simple transport unavailable");
    ctl->put(ring);
}
} // namespace blk
