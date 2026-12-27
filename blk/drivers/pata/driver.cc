// Legacy PCI/ISA PATA (IDE) PIO/Bus-Master block driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/cmdline.h"
#include "common/klog.h"
#include "drivers/blk_drv.h"
#include "scsi/scsi.h"
#include "usr/usr.h"

// Native PATA / IDE Block Driver (PCI cls=01:01: PIIX3/PIIX4, NVIDIA nForce3 PATA/SATA-IDE).
// Supports legacy (0x1F0/0x170) & PCI native-mode channels, LBA28 + LBA48 addressing,
// and Bus Master IDE (BMIDE BAR4) DMA with automatic PIO fallback.

namespace blk {

#if defined(__x86_64__) || defined(__i386__)
namespace {

// ATA Task File Register offsets (relative to io_base)
constexpr uint16_t kAtaData     = 0x00;
constexpr uint16_t kAtaFeatures = 0x01;
constexpr uint16_t kAtaSecCnt   = 0x02;
constexpr uint16_t kAtaLbaLo    = 0x03;
constexpr uint16_t kAtaLbaMid   = 0x04;
constexpr uint16_t kAtaLbaHi    = 0x05;
constexpr uint16_t kAtaDrive    = 0x06;
constexpr uint16_t kAtaStatus   = 0x07;
constexpr uint16_t kAtaCmd      = 0x07;

// Status bits
constexpr uint8_t kStErr  = 0x01u;
constexpr uint8_t kStDrq  = 0x08u;
constexpr uint8_t kStDf   = 0x20u;
constexpr uint8_t kStBsy  = 0x80u;

// BMIDE register offsets (relative to channel bm_base)
constexpr uint16_t kBmCmd  = 0x00;
constexpr uint16_t kBmSts  = 0x02;
constexpr uint16_t kBmPrdt = 0x04;

struct [[gnu::packed]] BmPrdEntry {
    uint32_t addr;
    uint16_t count;
    uint16_t flags; // bit 15 = EOT (0x8000)
};
static_assert(sizeof(BmPrdEntry) == 8);

constexpr size_t kPataMaxPrd = 32;

struct PataDmaPage {
    BmPrdEntry prd[kPataMaxPrd]; // 0x000..0x0FF (256 bytes, naturally aligned within 4 KiB page)
    uint8_t    pad[256];         // 0x100..0x1FF
    uint8_t    sector[512];      // 0x200..0x3FF
};
static_assert(__builtin_offsetof(PataDmaPage, sector) == 0x200u);

struct PataDev {
    BlkDev       base;
    uint16_t     io_base = 0;
    uint16_t     ctrl_base = 0;
    uint16_t     bm_base = 0;
    uint8_t      drive = 0; // 0 = master, 1 = slave
    bool         lba48 = false;
    bool         ich4m = false;
    bool         dma_ok = false;
    bool         timed_out = false; // the last request ended with a reset
    uint32_t     pci_bdf = 0;
    uint8_t      ich4m_unit = 0;
    uint16_t     udma_modes = 0;
    uint64_t     sectors = 0;
    DmaMem       mem;
    PataDmaPage* dma = nullptr;
    uint32_t     dma_pa = 0;
};

inline uint8_t inb(uint16_t port) {
    uint8_t v = 0;
    asm volatile("inb %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}
inline void outb(uint16_t port, uint8_t v) {
    asm volatile("outb %0, %1" : : "a"(v), "Nd"(port));
}
inline void outl(uint16_t port, uint32_t v) {
    asm volatile("outl %0, %1" : : "a"(v), "Nd"(port));
}
inline uint16_t inw(uint16_t port) {
    uint16_t v = 0;
    asm volatile("inw %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}
inline void outw(uint16_t port, uint16_t v) {
    asm volatile("outw %0, %1" : : "a"(v), "Nd"(port));
}
inline void insw(uint16_t port, void* dst, size_t count) {
    asm volatile("cld; rep insw"
                 : "+D"(dst), "+c"(count)
                 : "d"(port)
                 : "memory");
}
inline void outsw(uint16_t port, const void* src, size_t count) {
    asm volatile("cld; rep outsw"
                 : "+S"(src), "+c"(count)
                 : "d"(port)
                 : "memory");
}

inline void ata_delay400(uint16_t ctrl) {
    (void)inb(ctrl); (void)inb(ctrl); (void)inb(ctrl); (void)inb(ctrl);
}

bool ata_wait_not_busy(abi::IoRing& ring, uint16_t io, uint32_t ms, uint8_t* out_st = nullptr) {
    uint8_t st = 0;
    const bool ok = wait_done(ring, nullptr, ms, [&] {
        st = inb(static_cast<uint16_t>(io + kAtaStatus));
        return (st & kStBsy) == 0u;
    });
    if (out_st) *out_st = st;
    return ok;
}

// False without data to transfer; *timed_out tells whether the drive is still busy.
bool ata_wait_drq(abi::IoRing& ring, uint16_t io, uint32_t ms, bool* timed_out = nullptr) {
    uint8_t st = 0;
    const bool ok = wait_done(ring, nullptr, ms, [&] {
        st = inb(static_cast<uint16_t>(io + kAtaStatus));
        return (st & kStBsy) == 0u && (st & (kStErr | kStDf | kStDrq)) != 0u;
    });
    if (timed_out) *timed_out = !ok;
    return ok && (st & (kStErr | kStDf)) == 0u;
}

void pata_disable_dma(PataDev* d) {
    d->dma_ok = false;
    d->base.io_direct_batch = nullptr;
    d->base.io_direct_sg = nullptr;
    d->base.name = "pata-pio";
    d->base.max_dma_bytes = 4096u;
}

// Software reset of both drives of the channel, which ends the command of a drive that does not answer.
void pata_reset(PataDev* d, abi::IoRing& ring) {
    const uint8_t status = inb(d->ctrl_base);
    const uint8_t bm = d->bm_base ? inb(static_cast<uint16_t>(d->bm_base + kBmSts)) : 0u;
    d->timed_out = true;
    // SRST may lose SET FEATURES. Fall back to PIO for subsequent requests.
    if (d->ich4m) pata_disable_dma(d);
    if (d->bm_base) {
        outb(static_cast<uint16_t>(d->bm_base + kBmCmd), 0u);
        outb(static_cast<uint16_t>(d->bm_base + kBmSts), 0x06u);
    }
    outb(d->ctrl_base, 0x06u); // SRST | nIEN, at least 5 us
    for (int i = 0; i < 16; ++i) ata_delay400(d->ctrl_base);
    outb(d->ctrl_base, 0x02u);
    usr::KlogLine(ring).s("pata: resetting channel 0x").x(d->io_base, 3)
        .s(" drive ").u(d->drive).s(" status=").x(status, 2).s(" bm=").x(bm, 2);
    usr::sleep_ms(ring, 3u);
    if (!ata_wait_not_busy(ring, d->io_base, 10000u)) usr::KlogLine(ring).s("pata: the channel does not come back");
}

void ata_setup_lba(uint16_t io, uint16_t ctrl, uint8_t drive, uint64_t lba, uint32_t sec_cnt, bool use_lba48) {
    if (use_lba48) {
        outb(static_cast<uint16_t>(io + kAtaDrive), static_cast<uint8_t>(0x40u | ((drive & 1u) << 4)));
        ata_delay400(ctrl);
        outb(static_cast<uint16_t>(io + kAtaSecCnt), static_cast<uint8_t>((sec_cnt >> 8) & 0xFFu));
        outb(static_cast<uint16_t>(io + kAtaLbaLo),  static_cast<uint8_t>((lba >> 24) & 0xFFu));
        outb(static_cast<uint16_t>(io + kAtaLbaMid), static_cast<uint8_t>((lba >> 32) & 0xFFu));
        outb(static_cast<uint16_t>(io + kAtaLbaHi),  static_cast<uint8_t>((lba >> 40) & 0xFFu));
        outb(static_cast<uint16_t>(io + kAtaSecCnt), static_cast<uint8_t>(sec_cnt & 0xFFu));
        outb(static_cast<uint16_t>(io + kAtaLbaLo),  static_cast<uint8_t>(lba & 0xFFu));
        outb(static_cast<uint16_t>(io + kAtaLbaMid), static_cast<uint8_t>((lba >> 8) & 0xFFu));
        outb(static_cast<uint16_t>(io + kAtaLbaHi),  static_cast<uint8_t>((lba >> 16) & 0xFFu));
    } else {
        outb(static_cast<uint16_t>(io + kAtaDrive),
             static_cast<uint8_t>(0xE0u | ((drive & 1u) << 4) | ((lba >> 24) & 0x0Fu)));
        ata_delay400(ctrl);
        outb(static_cast<uint16_t>(io + kAtaSecCnt), static_cast<uint8_t>(sec_cnt & 0xFFu));
        outb(static_cast<uint16_t>(io + kAtaLbaLo),  static_cast<uint8_t>(lba & 0xFFu));
        outb(static_cast<uint16_t>(io + kAtaLbaMid), static_cast<uint8_t>((lba >> 8) & 0xFFu));
        outb(static_cast<uint16_t>(io + kAtaLbaHi),  static_cast<uint8_t>((lba >> 16) & 0xFFu));
    }
}

bool pata_io_dma_sg(PataDev* d, abi::IoRing& ring, uint64_t sector, bool is_write,
                    const SgSeg* segs, size_t seg_count, uint32_t timeout_ms = kIoTimeoutMs) {
    if (!d || !d->dma_ok || !d->dma || !segs || seg_count == 0u) return false;

    uint32_t total = 0u;
    size_t prd_cnt = 0u;
    for (size_t i = 0; i < seg_count; ++i) {
        const uint64_t pa = segs[i].phys_addr;
        const uint32_t len = segs[i].byte_len;
        if (pa == 0u || len == 0u || (pa & 1u) != 0u || (len & 1u) != 0u) return false;
        if (len > 65536u || total > 65536u - len) return false;
        // BMIDE is 32-bit DMA only.
        if (pa > 0xFFFFFFFFULL || pa + len > 0xFFFFFFFFULL) return false;
        total += len;

        uint32_t addr = static_cast<uint32_t>(pa);
        uint32_t rem = len;
        while (rem > 0u) {
            if (prd_cnt >= kPataMaxPrd) return false;
            // BMIDE PRD entries must not cross a 64 KiB physical boundary.
            const uint32_t to_boundary = 0x10000u - (addr & 0xFFFFu);
            const uint32_t chunk = (rem < to_boundary) ? rem : to_boundary;
            d->dma->prd[prd_cnt].addr  = addr;
            d->dma->prd[prd_cnt].count = static_cast<uint16_t>(chunk & 0xFFFFu); // 65536 encodes as 0
            d->dma->prd[prd_cnt].flags = 0u;
            ++prd_cnt;
            addr += chunk;
            rem  -= chunk;
        }
    }

    if (total == 0u || (total & 511u) != 0u || total > 65536u || prd_cnt == 0u) return false;
    const uint32_t sec_cnt = total >> 9;
    if (d->sectors > 0u && (sector >= d->sectors || sec_cnt > d->sectors - sector)) return false;

    d->dma->prd[prd_cnt - 1u].flags = 0x8000u; // EOT on last PRD entry
    blk_mb();

    const bool use_48 = d->lba48 && (sector + sec_cnt >= 0x10000000ULL);

    outb(static_cast<uint16_t>(d->bm_base + kBmCmd), 0u);     // Stop DMA
    outb(static_cast<uint16_t>(d->bm_base + kBmSts), 0x06u);  // Clear IRQ | ERR
    outl(static_cast<uint16_t>(d->bm_base + kBmPrdt), d->dma_pa);
    const uint8_t dir_bit = is_write ? 0x00u : 0x08u;         // Bit 3 = 1 for disk->RAM read
    outb(static_cast<uint16_t>(d->bm_base + kBmCmd), dir_bit);

    if (!ata_wait_not_busy(ring, d->io_base, kIoTimeoutMs)) {
        pata_reset(d, ring);
        return false;
    }
    ata_setup_lba(d->io_base, d->ctrl_base, d->drive, sector, sec_cnt, use_48);

    // BMIS latches INTRQ even when the PIC line is masked. Let the
    // drive signal completion for DMA, then return to polled PIO mode.
    if (d->ich4m) {
        outb(d->ctrl_base, 0);
        ata_delay400(d->ctrl_base);
    }
    const uint8_t cmd = is_write ? (use_48 ? 0x35u : 0xCAu) : (use_48 ? 0x25u : 0xC8u);
    outb(static_cast<uint16_t>(d->io_base + kAtaCmd), cmd);
    outb(static_cast<uint16_t>(d->bm_base + kBmCmd), static_cast<uint8_t>(dir_bit | 0x01u)); // Start DMA

    uint8_t bm_st = 0, ata_st = 0;
    const bool ended = wait_done(ring, nullptr, timeout_ms, [&] {
        bm_st = inb(static_cast<uint16_t>(d->bm_base + kBmSts));
        if (d->ich4m) {
            if (bm_st & 0x02u) return true;
            if (!(bm_st & 0x04u)) return false;
            ata_st = inb(static_cast<uint16_t>(d->io_base + kAtaStatus));
            if (ata_st & kStBsy) return false;
            if (ata_st & (kStErr | kStDf)) return true;
            bm_st = inb(static_cast<uint16_t>(d->bm_base + kBmSts));
            return (bm_st & 0x01u) == 0u;
        }
        if ((bm_st & 0x04u) == 0u && (bm_st & 0x01u) != 0u) return false;
        ata_st = inb(static_cast<uint16_t>(d->io_base + kAtaStatus));
        return (ata_st & kStBsy) == 0u;
    });
    if (!ended) {
        pata_reset(d, ring);
        return false;
    }
    if (d->ich4m) {
        outb(d->ctrl_base, 2);
        if ((bm_st & 3u) || (ata_st & (kStDrq | kStErr | kStDf))) {
            usr::KlogLine(ring).s("pata: ICH4-M DMA error, status=").x(ata_st, 2).s(" bm=").x(bm_st, 2);
            pata_reset(d, ring);
            return false;
        }
    }
    const bool ok = ((bm_st & 0x02u) == 0u) && ((ata_st & (kStErr | kStDf)) == 0u);
    outb(static_cast<uint16_t>(d->bm_base + kBmCmd), 0u);
    outb(static_cast<uint16_t>(d->bm_base + kBmSts), 0x06u);
    blk_mb();
    return ok;
}

bool pata_io_dma_phys(PataDev* d, abi::IoRing& ring, uint64_t sector, bool is_write,
                      uint32_t phys_buf, uint32_t byte_len) {
    const SgSeg seg{static_cast<uint64_t>(phys_buf), byte_len};
    return pata_io_dma_sg(d, ring, sector, is_write, &seg, 1u);
}

bool pata_io_dma(PataDev* d, abi::IoRing& ring, uint64_t sector, bool is_write, void* buf) {
    if (is_write) {
        const auto* src = static_cast<const uint8_t*>(buf);
        auto* dst = reinterpret_cast<uint64_t*>(d->dma->sector);
        for (size_t i = 0; i < 64u; ++i) {
            uint64_t w = 0u;
            __builtin_memcpy(&w, src + i * 8u, sizeof(w));
            dst[i] = w;
        }
    }
    if (!pata_io_dma_phys(d, ring, sector, is_write, d->dma_pa + 0x200u, 512u)) return false;
    if (!is_write) {
        auto* dst = static_cast<uint8_t*>(buf);
        const auto* src = reinterpret_cast<const volatile uint64_t*>(d->dma->sector);
        for (size_t i = 0; i < 64u; ++i) {
            const uint64_t w = src[i];
            __builtin_memcpy(dst + i * 8u, &w, sizeof(w));
        }
    }
    return true;
}

bool pata_io_direct_sg(BlkDev* self, abi::IoRing& ring, bool is_write, uint64_t sector,
                       const SgSeg* segs, size_t seg_count) {
    auto* d = reinterpret_cast<PataDev*>(self);
    return pata_io_dma_sg(d, ring, sector, is_write, segs, seg_count);
}

bool pata_io_direct_batch(BlkDev* self, abi::IoRing& ring, const DirectReq* reqs, size_t count) {
    auto* d = reinterpret_cast<PataDev*>(self);
    if (!d->dma_ok || !reqs) return false;
    for (size_t i = 0; i < count; ++i) {
        const DirectReq& r = reqs[i];
        if (r.phys_buf == 0u || r.phys_buf + r.byte_len > 0xFFFFFFFFULL) return false;
        if (d->sectors > 0u && r.sector + (r.byte_len >> 9) > d->sectors) return false;
        if (!pata_io_dma_phys(d, ring, r.sector, r.is_write, static_cast<uint32_t>(r.phys_buf), r.byte_len)) {
            return false;
        }
    }
    return true;
}

bool pata_io_pio(PataDev* d, abi::IoRing& ring, uint64_t sector, bool is_write, void* buf) {
    const bool use_48 = d->lba48 && (sector >= 0x10000000ULL);
    auto idle = [&](uint8_t* st) {
        if (ata_wait_not_busy(ring, d->io_base, kIoTimeoutMs, st)) return true;
        pata_reset(d, ring);
        return false;
    };
    if (!idle(nullptr)) return false;
    ata_setup_lba(d->io_base, d->ctrl_base, d->drive, sector, 1u, use_48);

    const uint8_t cmd = is_write ? (use_48 ? 0x34u : 0x30u) : (use_48 ? 0x24u : 0x20u);
    outb(static_cast<uint16_t>(d->io_base + kAtaCmd), cmd);
    ata_delay400(d->ctrl_base); // the status is valid only then
    bool late = false;
    if (!ata_wait_drq(ring, d->io_base, kIoTimeoutMs, &late)) {
        if (late) pata_reset(d, ring);
        return false;
    }

    const uint16_t data_port = static_cast<uint16_t>(d->io_base + kAtaData);
    uint8_t st = 0;
    if (is_write) {
        outsw(data_port, buf, 256u);
        ata_delay400(d->ctrl_base);
        if (!idle(&st) || (st & (kStErr | kStDf)) != 0u) return false;
        outb(static_cast<uint16_t>(d->io_base + kAtaCmd), use_48 ? 0xEAu : 0xE7u); // FLUSH CACHE
        ata_delay400(d->ctrl_base);
    } else {
        insw(data_port, buf, 256u);
    }
    return idle(&st) && ((st & (kStErr | kStDf)) == 0u);
}

bool pata_read_sector(BlkDev* self, abi::IoRing& ring, uint64_t sector, char* out_buf, size_t len) {
    auto* d = reinterpret_cast<PataDev*>(self);
    if (!out_buf || len < 512u || (d->sectors > 0 && sector >= d->sectors)) return false;
    d->timed_out = false;
    if (d->dma_ok && pata_io_dma(d, ring, sector, false, out_buf)) return true;
    return !d->timed_out && pata_io_pio(d, ring, sector, false, out_buf);
}

bool pata_write_sector(BlkDev* self, abi::IoRing& ring, uint64_t sector, const char* in_buf, size_t len) {
    auto* d = reinterpret_cast<PataDev*>(self);
    if (!in_buf || len < 512u || (d->sectors > 0 && sector >= d->sectors)) return false;
    d->timed_out = false;
    // An errored DMA write may have partially reached media. Never replay it.
    if (d->dma_ok) return pata_io_dma(d, ring, sector, true, const_cast<char*>(in_buf));
    return !d->timed_out && pata_io_pio(d, ring, sector, true, const_cast<char*>(in_buf));
}

bool pata_sync(BlkDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<PataDev*>(self);
    outb(static_cast<uint16_t>(d->io_base + kAtaDrive), static_cast<uint8_t>(0xE0u | ((d->drive & 1u) << 4)));
    ata_delay400(d->ctrl_base);
    outb(static_cast<uint16_t>(d->io_base + kAtaCmd), d->lba48 ? 0xEAu : 0xE7u); // FLUSH CACHE
    ata_delay400(d->ctrl_base);
    uint8_t st = 0;
    if (ata_wait_not_busy(ring, d->io_base, kIoTimeoutMs, &st)) return (st & (kStErr | kStDf)) == 0u;
    pata_reset(d, ring);
    return false;
}

void pata_release(BlkDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<PataDev*>(self);
    if (d->bm_base) outb(static_cast<uint16_t>(d->bm_base + kBmCmd), 0u);
    d->mem.free(ring);
    usr::destroy(d);
}

// ATAPI packet transport exposed as a scsi::ScsiHba so CD-ROMs share 100% of scsi_core.
struct AtapiHba {
    scsi::ScsiHba base{};
    uint16_t      io_base = 0;
    uint16_t      ctrl_base = 0;
    uint8_t       drive = 0;
    uint8_t       pkt_words = 6u; // 6 = 12-byte packet, 8 = 16-byte packet
};

bool atapi_exec_cdb(scsi::ScsiHba* self, abi::IoRing& ring, uint8_t target, uint8_t lun,
                    const uint8_t* cdb, uint8_t cdb_len, scsi::ScsiDir dir,
                    void* buf, uint32_t buf_len, uint8_t* out_status) {
    auto* a = reinterpret_cast<AtapiHba*>(self);
    if (out_status) *out_status = 0xFFu;
    if (target != 0u || lun != 0u || !cdb || cdb_len == 0u || cdb_len > 16u) return false;

    const uint16_t io = a->io_base, ctrl = a->ctrl_base;
    outb(static_cast<uint16_t>(io + kAtaDrive), static_cast<uint8_t>(0xA0u | ((a->drive & 1u) << 4)));
    ata_delay400(ctrl);
    if (!ata_wait_not_busy(ring, io, 2000u)) return false;

    uint32_t lim = (buf_len > 0u && buf_len < 0xFFFEu) ? ((buf_len + 1u) & ~1u) : 0xFFFEu;
    outb(static_cast<uint16_t>(io + kAtaFeatures), 0u); // PIO mode
    outb(static_cast<uint16_t>(io + kAtaSecCnt),   0u);
    outb(static_cast<uint16_t>(io + kAtaLbaLo),    0u);
    outb(static_cast<uint16_t>(io + kAtaLbaMid),   static_cast<uint8_t>(lim & 0xFFu));
    outb(static_cast<uint16_t>(io + kAtaLbaHi),    static_cast<uint8_t>(lim >> 8));
    outb(static_cast<uint16_t>(io + kAtaCmd),      0xA0u); // ATA PACKET
    ata_delay400(ctrl);

    if (!ata_wait_drq(ring, io, 2000u)) {
        const uint8_t st = inb(static_cast<uint16_t>(io + kAtaStatus));
        if (out_status && (st & (kStErr | kStDf)) != 0u) *out_status = scsi::kScsiStatusCheckCondition;
        return false;
    }

    uint8_t pkt[16]{};
    __builtin_memcpy(pkt, cdb, cdb_len);
    outsw(static_cast<uint16_t>(io + kAtaData), pkt, a->pkt_words);

    auto* bytes = static_cast<uint8_t*>(buf);
    uint32_t off = 0u;
    for (;;) {
        uint8_t st = 0u;
        if (!ata_wait_not_busy(ring, io, 5000u, &st)) return false;
        if ((st & (kStErr | kStDf)) != 0u) {
            if (out_status) *out_status = scsi::kScsiStatusCheckCondition;
            return false;
        }
        if ((st & kStDrq) == 0u) break;

        uint32_t xfer = static_cast<uint32_t>(inb(static_cast<uint16_t>(io + kAtaLbaMid))) |
                        (static_cast<uint32_t>(inb(static_cast<uint16_t>(io + kAtaLbaHi))) << 8);
        if (xfer == 0u) break;
        const uint32_t words = (xfer + 1u) >> 1;
        for (uint32_t w = 0; w < words; ++w) {
            if (dir == scsi::ScsiDir::kOut) {
                uint16_t v = 0u;
                if (bytes && off < buf_len) v = bytes[off];
                if (bytes && off + 1u < buf_len) v |= static_cast<uint16_t>(bytes[off + 1u]) << 8;
                outw(static_cast<uint16_t>(io + kAtaData), v);
                off += 2u;
            } else {
                const uint16_t v = inw(static_cast<uint16_t>(io + kAtaData));
                if (bytes && off < buf_len) bytes[off] = static_cast<uint8_t>(v & 0xFFu);
                if (bytes && off + 1u < buf_len) bytes[off + 1u] = static_cast<uint8_t>(v >> 8);
                off += 2u;
            }
        }
    }

    if (out_status) *out_status = scsi::kScsiStatusGood;
    return true;
}

void atapi_release(scsi::ScsiHba* self, abi::IoRing& /*ring*/) {
    usr::destroy(reinterpret_cast<AtapiHba*>(self));
}

bool identify_drive(abi::IoRing& ring, uint16_t io, uint16_t ctrl, uint8_t drive,
                    uint64_t* out_sectors, bool* out_lba48, bool* out_atapi, uint8_t* out_pkt_words, uint16_t* out_udma) {
    *out_atapi = false;
    *out_pkt_words = 6u;
    // Disable IRQ on control port (nIEN = bit 1)
    outb(ctrl, 0x02u);
    outb(static_cast<uint16_t>(io + kAtaDrive), static_cast<uint8_t>(0xA0u | ((drive & 1u) << 4)));
    ata_delay400(ctrl);

    const uint8_t st0 = inb(static_cast<uint16_t>(io + kAtaStatus));
    if (st0 == 0xFFu || st0 == 0x00u) return false; // Floating / empty bus

    outb(static_cast<uint16_t>(io + kAtaSecCnt), 0u);
    outb(static_cast<uint16_t>(io + kAtaLbaLo),  0u);
    outb(static_cast<uint16_t>(io + kAtaLbaMid), 0u);
    outb(static_cast<uint16_t>(io + kAtaLbaHi),  0u);
    outb(static_cast<uint16_t>(io + kAtaCmd),    0xECu); // IDENTIFY DEVICE
    ata_delay400(ctrl);

    uint8_t st = inb(static_cast<uint16_t>(io + kAtaStatus));
    if (st == 0x00u || st == 0xFFu) return false;
    if (!ata_wait_not_busy(ring, io, 2000u, &st)) return false;

    const uint8_t lm = inb(static_cast<uint16_t>(io + kAtaLbaMid));
    const uint8_t lh = inb(static_cast<uint16_t>(io + kAtaLbaHi));
    if ((lm == 0x14u && lh == 0xEBu) || (lm == 0x69u && lh == 0x96u)) {
        // ATAPI optical / packet device: issue IDENTIFY PACKET DEVICE (0xA1)
        outb(static_cast<uint16_t>(io + kAtaCmd), 0xA1u);
        ata_delay400(ctrl);
        if (!ata_wait_drq(ring, io, 2000u)) return false;
        uint16_t id[256]{};
        insw(static_cast<uint16_t>(io + kAtaData), id, 256u);
        if ((id[0] & 0xC000u) != 0x8000u) return false;
        *out_atapi = true;
        *out_pkt_words = ((id[0] & 0x03u) == 0x01u) ? 8u : 6u;
        *out_sectors = 0u;
        *out_lba48 = false;
        return true;
    }
    if (lm != 0u || lh != 0u) return false;

    if (!ata_wait_drq(ring, io, 2000u)) return false;
    uint16_t id[256]{};
    insw(static_cast<uint16_t>(io + kAtaData), id, 256u);

    const bool has_lba48 = (id[83] & (1u << 10)) != 0u;
    uint64_t secs = static_cast<uint64_t>(id[60]) | (static_cast<uint64_t>(id[61]) << 16);
    if (has_lba48) {
        const uint64_t s48 = static_cast<uint64_t>(id[100]) |
                             (static_cast<uint64_t>(id[101]) << 16) |
                             (static_cast<uint64_t>(id[102]) << 32) |
                             (static_cast<uint64_t>(id[103]) << 48);
        if (s48 > secs) secs = s48;
    }
    if (secs == 0u) return false;
    char model[41]{};
    for (unsigned i = 0; i < 40u; ++i) {
        const uint8_t ch = static_cast<uint8_t>(id[27u + i / 2u] >> (i & 1u ? 0u : 8u));
        model[i] = ch >= 32u && ch < 127u ? static_cast<char>(ch) : ' ';
    }
    for (unsigned i = 40u; i && model[i - 1u] == ' '; --i) model[i - 1u] = 0;
    usr::KlogLine(ring).s("pata: 0x").x(io, 3).s(" drive ").u(drive).s(" ").s(model)
        .s(" MiB=").u(static_cast<uint32_t>(secs >> 11)).s(" mwdma=").x(id[63], 4).s(" udma=").x(id[88], 4);
    *out_udma = (id[53] & 4u) ? id[88] : 0u;
    *out_sectors = secs;
    *out_lba48   = has_lba48;
    return true;
}

// ICH4-M, Intel 82801DBM datasheet 10.1.22-24. Match the host to a
// conservative UDMA2 (33 MHz) transfer mode even with no cable report.
// The timing and clock selectors are per drive, including on a shared cable.
bool ich4m_udma2(PataDev& d, abi::IoRing& ring, uint32_t bdf, unsigned unit, uint16_t udma) {
    uint32_t sync, conf, command;
    if (!usr::pci_cfg_read32(ring, bdf, 0x48, &sync) || !usr::pci_cfg_read32(ring, bdf, 0x54, &conf) ||
        !usr::pci_cfg_read32(ring, bdf, abi::kPciRegCommand, &command) || command == ~0u) return false;
    usr::KlogLine(ring).s("pata: ICH4-M unit=").u(unit).s(" cmd=").x(command & 0xFFFFu, 4)
        .s(" sdma=").x(sync).s(" ide_config=").x(conf).s(" bm=").x(inb(static_cast<uint16_t>(d.bm_base + kBmSts)), 2);
    if (!(command & 4u) || !(udma & 4u)) return false;
    const uint32_t enable = 1u << unit, clocks = 0x1001u << unit;
    const unsigned shift = 16u + unit * 4u;
    const uint32_t timing = 3u << shift;
    auto update = [&](uint16_t off, uint32_t value, uint32_t mask) {
        uint32_t actual;
        return usr::pci_cfg_write_masked(ring, bdf, off, value, mask) &&
               usr::pci_cfg_read32(ring, bdf, off, &actual) && !((actual ^ value) & mask);
    };
    auto rollback = [&] {
        (void)update(0x54, conf, clocks);
        (void)update(0x48, sync, enable | timing);
    };
    if (!update(0x48, 0, enable) || !update(0x54, 0, clocks) ||
        !update(0x48, enable | (2u << shift), enable | timing)) {
        rollback();
        return false;
    }
    // SET FEATURES / Set transfer mode. Keep nIEN asserted for this
    // non-data command. No DMA request is issued until it has succeeded.
    const uint16_t io = d.io_base;
    outb(d.ctrl_base, 2);
    outb(static_cast<uint16_t>(io + kAtaDrive), static_cast<uint8_t>(0xA0u | (d.drive << 4)));
    ata_delay400(d.ctrl_base);
    if (!ata_wait_not_busy(ring, io, 2000u)) {
        rollback();
        pata_reset(&d, ring);
        return false;
    }
    outb(static_cast<uint16_t>(io + kAtaFeatures), 3);
    outb(static_cast<uint16_t>(io + kAtaSecCnt), 0x42);
    outb(static_cast<uint16_t>(io + kAtaCmd), 0xEF);
    ata_delay400(d.ctrl_base);
    uint8_t st = 0;
    if (!ata_wait_not_busy(ring, io, 2000u, &st) || !st || (st & (kStErr | kStDf | kStDrq))) {
        usr::KlogLine(ring).s("pata: SET FEATURES UDMA2 failed, status=").x(st, 2);
        rollback();
        pata_reset(&d, ring);
        return false;
    }
    return true;
}

bool is_fat_esp(const uint8_t* sec0) {
    if (sec0[510] != 0x55u || sec0[511] != 0xAAu) return false;
    // Check FAT16 ("FAT" at 54) or FAT32 ("FAT" at 82) or QEMU VVFAT MBR partition
    if (usr::starts_with(sec0 + 54, "FAT") || usr::starts_with(sec0 + 82, "FAT")) {
        return true;
    }
    // Check MBR partition 0 type == FAT16/FAT32 (0x04, 0x06, 0x0B, 0x0C, 0x0E)
    const uint8_t ptype = sec0[446 + 4];
    return (ptype == 0x04u || ptype == 0x06u || ptype == 0x0Bu || ptype == 0x0Cu || ptype == 0x0Eu);
}

void pata_suspend(BlkDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<PataDev*>(self);
    (void)pata_sync(self, ring);
    if (d->bm_base != 0u) outb(static_cast<uint16_t>(d->bm_base + kBmCmd), 0u);
    outb(d->ctrl_base, 0x02u);
}

bool pata_resume(BlkDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<PataDev*>(self);
    outb(d->ctrl_base, 0x02u);
    if (d->bm_base != 0u) {
        outb(static_cast<uint16_t>(d->bm_base + kBmCmd), 0u);
        outb(static_cast<uint16_t>(d->bm_base + kBmSts), 0x06u);
    }
    outb(static_cast<uint16_t>(d->io_base + kAtaDrive), static_cast<uint8_t>(0xA0u | ((d->drive & 1u) << 4)));
    ata_delay400(d->ctrl_base);
    uint8_t st = 0;
    if (!ata_wait_not_busy(ring, d->io_base, 2000u, &st)) return false;
    if (d->ich4m && d->dma_ok && !ich4m_udma2(*d, ring, d->pci_bdf, d->ich4m_unit, d->udma_modes)) {
        usr::KlogLine(ring).s("pata: ICH4-M UDMA2 resume failed, using PIO");
        pata_disable_dma(d);
    }
    return true;
}

} // namespace

BlkDev* probe_pata_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (pinfo.cls != abi::kPciClassStorage || pinfo.sub != 0x01u) return nullptr;

    usr::init_heap(&ring); // for the log
    const uint16_t pri_port = abi::pci_bar_port(pinfo, 0), sec_port = abi::pci_bar_port(pinfo, 2);
    const bool pri_native = (pinfo.prog_if & 0x01u) != 0u && pri_port != 0u;
    const bool sec_native = (pinfo.prog_if & 0x04u) != 0u && sec_port != 0u;
    const uint16_t pri_io   = pri_native ? static_cast<uint16_t>(pri_port & 0xFFFCu) : 0x01F0u;
    const uint16_t pri_ctrl = pri_native ? static_cast<uint16_t>((pri_port & 0xFFFCu) + 0x206u) : 0x03F6u;
    const uint16_t sec_io   = sec_native ? static_cast<uint16_t>(sec_port & 0xFFFCu) : 0x0170u;
    const uint16_t sec_ctrl = sec_native ? static_cast<uint16_t>((sec_port & 0xFFFCu) + 0x206u) : 0x0376u;
    const uint16_t bm_root  = static_cast<uint16_t>(abi::pci_bar_port(pinfo, 4) & 0xFFFCu);

    struct Cand { uint16_t io, ctrl, bm; uint8_t drv; uint64_t secs; bool lba48; bool atapi; uint8_t pkt_words; uint16_t udma; };
    uint8_t sec0[512]{};
    bool have_sector = false;
    Cand first{};
    bool has_first = false;
    Cand chosen{};
    bool has_chosen = false;
    Cand first_atapi{};
    bool has_atapi = false;

    const uint16_t ch_io[2]   = {pri_io, sec_io};
    const uint16_t ch_ctrl[2] = {pri_ctrl, sec_ctrl};
    for (int ch = 0; ch < 2 && !has_chosen; ++ch) {
        const uint16_t bm = bm_root ? static_cast<uint16_t>(bm_root + ch * 8u) : 0u;
        for (uint8_t drv = 0; drv < 2u; ++drv) {
            uint64_t secs = 0;
            bool lba48 = false, atapi = false;
            uint8_t pkt_words = 6u;
            uint16_t udma = 0;
            if (!identify_drive(ring, ch_io[ch], ch_ctrl[ch], drv, &secs, &lba48, &atapi, &pkt_words, &udma)) continue;
            Cand c{ch_io[ch], ch_ctrl[ch], bm, drv, secs, lba48, atapi, pkt_words, udma};
            if (atapi) {
                if (!has_atapi) { first_atapi = c; has_atapi = true; }
                continue;
            }
            if (!has_first) { first = c; has_first = true; }
            PataDev tmp{};
            tmp.io_base = c.io; tmp.ctrl_base = c.ctrl; tmp.drive = c.drv; tmp.lba48 = c.lba48; tmp.sectors = c.secs;
            // Prefer a non-FAT-ESP data disk (e.g., ext2 drive) over the read-only UEFI FAT ESP if present.
            have_sector = pata_io_pio(&tmp, ring, 0u, false, sec0);
            if (!have_sector || !is_fat_esp(sec0)) {
                chosen = c;
                has_chosen = true;
                break;
            }
        }
    }
    if (!has_chosen) {
        if (has_first) {
            chosen = first;
            have_sector = false; // sec0 can belong to a different disk
        } else if (has_atapi) {
            auto* hba = usr::make<AtapiHba>();
            if (!hba) return nullptr;
            hba->io_base            = first_atapi.io;
            hba->ctrl_base          = first_atapi.ctrl;
            hba->drive              = first_atapi.drv;
            hba->pkt_words          = first_atapi.pkt_words;
            hba->base.name          = "pata-atapi";
            hba->base.max_targets   = 1u;
            hba->base.host_id       = 7u;
            hba->base.max_cmd_bytes = 32768u;
            hba->base.max_dma_bytes = 32768u;
            hba->base.exec_cdb      = atapi_exec_cdb;
            hba->base.release       = atapi_release;
            return scsi::attach_scsi_adapter(&hba->base, ring);
        } else {
            return nullptr;
        }
    }

    auto* dev = usr::make<PataDev>();
    if (!dev) return nullptr;
    PataDev& d = *dev;
    d.io_base    = chosen.io;
    d.ctrl_base  = chosen.ctrl;
    d.bm_base    = chosen.bm;
    d.drive      = chosen.drv;
    d.lba48      = chosen.lba48;
    d.sectors    = chosen.secs;
    d.ich4m      = pinfo.vendor == abi::kPciVendIntel && pinfo.device == 0x24CAu;
    d.pci_bdf    = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    d.ich4m_unit = static_cast<uint8_t>((d.bm_base == bm_root ? 0u : 2u) + d.drive);
    d.udma_modes = chosen.udma;

    // Allocate 4 KiB contiguous <4 GiB DMA page for BMIDE PRDT + sector bounce buffer if BAR4 BMIDE is present.
    if (d.bm_base != 0u && !usr::cmdline_has(ring, "pata.pio=1")) {
        for (uint32_t ch = 0; ch < 2u; ++ch) outb(static_cast<uint16_t>(bm_root + ch * 8u + kBmCmd), 0u); // no transfer goes on
        // A BIOS may leave BMIDE present but DMA unconfigured. Check the already spun-up disk
        // against a PIO read before advertising direct DMA to blk-srv, which bypasses read_sector.
        if (!have_sector && !has_chosen) have_sector = pata_io_pio(&d, ring, 0u, false, sec0);
        if (have_sector && d.mem.alloc(ring, 4096u, kDma32)) {
            usr::pci_dma_on(ring, pinfo);
            d.dma = reinterpret_cast<PataDmaPage*>(d.mem.va);
            d.dma_pa = static_cast<uint32_t>(d.mem.pa);
            for (size_t i = 0; i < sizeof(sec0); ++i) d.dma->sector[i] = ~sec0[i];
            const SgSeg seg{d.mem.pa + __builtin_offsetof(PataDmaPage, sector), sizeof(sec0)};
            d.dma_ok = !d.ich4m || ich4m_udma2(d, ring, d.pci_bdf, d.ich4m_unit, d.udma_modes);
            if (!d.dma_ok) {
                usr::KlogLine(ring).s("pata: ICH4-M UDMA2 unavailable, using PIO");
            } else if (!pata_io_dma_sg(&d, ring, 0u, false, &seg, 1u, 2000u) ||
                __builtin_memcmp(d.dma->sector, sec0, sizeof(sec0)) != 0) {
                usr::KlogLine(ring).s("pata: DMA check failed on sector 0, using PIO");
                d.dma_ok = false;
            } else if (d.ich4m) {
                usr::KlogLine(ring).s("pata: ICH4-M UDMA2 sector 0 verified against PIO");
            }
        } else if (!have_sector) {
            usr::KlogLine(ring).s("pata: PIO read of sector 0 failed, cannot verify DMA");
        }
    }

    d.base.sectors         = d.sectors;
    d.base.name            = d.dma_ok ? "pata-dma" : "pata-pio";
    d.base.pci_bdf         = d.pci_bdf;
    d.base.max_dma_bytes   = d.dma_ok ? 65536u : 4096u;
    d.base.read_sector     = pata_read_sector;
    d.base.write_sector    = pata_write_sector;
    d.base.io_direct_batch = d.dma_ok ? pata_io_direct_batch : nullptr;
    d.base.io_direct_sg    = d.dma_ok ? pata_io_direct_sg : nullptr;
    d.base.dma32           = true;
    d.base.sync            = pata_sync;
    d.base.suspend         = pata_suspend;
    d.base.resume          = pata_resume;
    d.base.release         = pata_release;
    return &d.base;
}
#else
BlkDev* probe_pata_pci(abi::IoRing& /*ring*/, const abi::PciDevInfo& /*pinfo*/) {
    return nullptr;
}
#endif

} // namespace blk
