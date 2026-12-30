// Generic SD Host Controller (SDHCI v2/v3) SDMA/PIO block driver (platform MMIO & PCI)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "abi/platform.h"
#include "common/klog.h"
#include "common/mem.h"
#include "common/pci_client.h"
#include "common/sdhci.h"
#include "drivers/blk_drv.h"
#include "drivers/sd_common.h"

namespace blk {
namespace {

using namespace usr::sdhci;

constexpr uint32_t kSdmaBoundary512K = 7u << 12;
constexpr uint32_t kCapsSdma       = 1u << 22;
constexpr uint32_t kDmaBufBytes    = 65536u;
constexpr uint32_t kRegVersion     = 0xFCu;   // [23:16]: 0 = 1.0, 1 = 2.0, 2 = 3.0
constexpr uint32_t kHighSpeed      = 1u << 2; // HOST_CTRL1
constexpr uint32_t kTransferUs     = 1000000u; // a card may be busy this long after a write
constexpr uint32_t kSwitchCheckHs  = 0x00FFFFF1u, kSwitchSetHs = 0x80FFFFF1u;

inline void dma_barrier() {
#if defined(__aarch64__)
    asm volatile("dsb osh" ::: "memory");
#elif defined(__riscv)
    asm volatile("fence iorw, iorw" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

struct SdhciDev : BlkDev, usr::SdhciRegs {
    DmaMem dma{};
    uint32_t rca = 0;
    bool sdhc = false;
    bool use_dma = false;
    bool ricoh = false;
    uint64_t retry_us = 0;
    uint32_t base_hz = 0; // 0: unknown, the card gets the base clock as it is
    uint32_t bus_hz = 0;
    bool version3 = true;

    bool inserted() const {
        constexpr uint32_t present = kPresInserted | kPresStable;
        return (r32(kRegPresent) & present) == present;
    }

    // Keep the removal latch across commands to catch a swap between polls.
    bool changed() const {
        return ricoh && (!inserted() || (r32(kRegIntStatus) & kIntRemoved));
    }

    // The end of a transfer, or the readiness of the buffer
    bool wait_data(abi::IoRing& ring, uint32_t mask) {
        uint64_t end = 0;
        for (uint32_t i = 1;; ++i) {
            const uint32_t st = r32(kRegIntStatus);
            if (st & (kIntErrMask | preserve_status)) break;
            if (st & mask) return true;
            if (st & kIntDma) {
                w32(kRegIntStatus, kIntDma);
                w32(kRegSdmaAddr, r32(kRegSdmaAddr));
            }
            if (i % 1024u) continue;
            const uint64_t now = usr::clock_us(ring);
            if (!end) end = now + kTransferUs;
            else if (now >= end) break;
        }
        reset_lines();
        return false;
    }

    void reset_lines() {
        w32(kRegIntStatus, ~preserve_status);
        w32(kRegClkToutRst, r32(kRegClkToutRst) | kResetCmdLine | kResetDatLine);
        (void)wait_clear(kRegClkToutRst, kResetCmdLine | kResetDatLine);
    }

    void set_clock(uint32_t hz) {
        uint32_t n = (base_hz + 2u * hz - 1u) / (2u * hz); // base clock / 2n, or as it is
        if (base_hz <= hz) n = 0;
        if (!version3) { // powers of two up to 256
            uint32_t p = n ? 1u : 0u;
            while (p < n && p < 128u) p *= 2u;
            n = p;
        }
        if (n > kClkDivMax) n = kClkDivMax;
        bus_hz = n ? base_hz / (2u * n) : base_hz;
        const uint32_t keep = r32(kRegClkToutRst) & 0xFFFF0000u;
        w32(kRegClkToutRst, keep);
        const uint32_t clock = keep | (n & 0xFFu) << 8 | (n >> 8) << 6 | kClkInternal;
        w32(kRegClkToutRst, clock);
        for (uint32_t i = 0; i < 200000u && !(r32(kRegClkToutRst) & kClkStable); ++i) {}
        w32(kRegClkToutRst, clock | kClkCard);
    }

    // SD_SWITCH function group 1 to high speed: asks first, the status of the switch tells if the card did it.
    bool high_speed(abi::IoRing& ring) {
        uint8_t st[64];
        const auto ask = [&](uint32_t arg) {
            w32(kRegBlkSizeCnt, 1u << 16 | sizeof(st));
            if (!cmd(6u, arg, kCmdResp48 | kCmdCrcCheck | kCmdIdxCheck | kCmdDataPresent | kXferRead)) return reset_lines(), false; // SD 1.0
            if (!wait_data(ring, kIntBufRdReady)) return false;
            w32(kRegIntStatus, kIntBufRdReady);
            for (uint32_t i = 0; i < sizeof(st); i += 4u) abi::wr_le32(st + i, r32(kRegDataPort));
            return wait_data(ring, kIntXferDone);
        };
        return ask(kSwitchCheckHs) && (st[13] & 2u) && ask(kSwitchSetHs) && (st[16] & 15u) == 1u;
    }

    bool init(abi::IoRing& ring) {
        // Software reset all
        w32(kRegClkToutRst, 0x01000000u);
        if (!wait_clear(kRegClkToutRst, 0x01000000u)) return false;

        // Power on 3.3V (PWR_CTRL = 0x0F at byte offset +1 of 0x28)
        w32(kRegHostPwr, 0x00000F00u);

        // Enable internal clock (bit 0) + max timeout (0x0E at byte offset +2)
        w32(kRegClkToutRst, 0x000E0001u | (0x40u << 8));
        for (uint32_t i = 0; i < 100000u; ++i) {
            if (r32(kRegClkToutRst) & 0x2u) break; // Internal Clock Stable
        }
        // Enable SD clock (bit 2)
        w32(kRegClkToutRst, r32(kRegClkToutRst) | 0x4u);
        version3 = (r32(kRegVersion) >> 16 & 0xFFu) >= 2u;
        if (!base_hz) base_hz = (r32(kRegCaps0) >> 8 & (version3 ? 0xFFu : 0x3Fu)) * 1'000'000u;
        if (base_hz) set_clock(400'000);

        // Enable all normal & error status bits (polling mode, IRQs masked in signal enable)
        w32(kRegIntStatEn, 0x01FF01FFu);
        w32(kRegIntSigEn, 0u);
        w32(kRegIntStatus, 0xFFFFFFFFu);
        if (ricoh) {
            // Reset restarts the controller's card detect debounce.
            for (unsigned i = 0; i < 50 && !inserted(); ++i) usr::sleep_ms(ring, 5);
            if (!inserted()) return false;
        }

        // CMD0: GO_IDLE_STATE
        if (!cmd(0u, 0u, kCmdRespNone)) return false;

        // CMD8: SEND_IF_COND (SD v2.0 voltage check)
        uint32_t r0 = 0;
        const bool v2 = cmd(8u, 0x000001AAu, kCmdResp48 | kCmdCrcCheck | kCmdIdxCheck, &r0) && ((r0 & 0xFFu) == 0xAAu);

        // ACMD41: SD_SEND_OP_COND
        uint32_t ocr = 0;
        const uint32_t acmd41_arg = (v2 ? (1u << 30) : 0u) | 0x00300000u; // HCS + 3.2-3.4V
        for (uint32_t tries = 0; tries < 200u; ++tries) {
            if (!cmd(55u, 0u, kCmdResp48 | kCmdCrcCheck | kCmdIdxCheck)) return false;
            if (!cmd(41u, acmd41_arg, kCmdResp48, &ocr)) return false;
            if (ocr & (1u << 31)) break;
            usr::sleep_ms(ring, 5u);
        }
        if (!(ocr & (1u << 31))) return false;
        sdhc = (ocr & (1u << 30)) != 0u;

        // CMD2: ALL_SEND_CID
        if (!cmd(2u, 0u, kCmdResp136 | kCmdCrcCheck)) return false;

        // CMD3: SEND_RELATIVE_ADDR
        if (!cmd(3u, 0u, kCmdResp48 | kCmdCrcCheck | kCmdIdxCheck, &r0)) return false;
        rca = r0 & 0xFFFF0000u;

        // CMD9: SEND_CSD (128-bit response shifted right by 8 bits in SDHCI RESP0..3)
        uint32_t csd[4]{};
        if (!cmd(9u, rca, kCmdResp136 | kCmdCrcCheck, &csd[0], &csd[1], &csd[2], &csd[3])) return false;
        const uint32_t high = (csd[3] << 8) | (csd[2] >> 24);
        const uint32_t mid  = (csd[2] << 8) | (csd[1] >> 24);
        const uint32_t low  = (csd[1] << 8) | (csd[0] >> 24);
        sectors = sd_csd_sectors(high, mid, low, sdhc);
        if (sectors == 0) return false;

        // CMD7: SELECT_CARD
        if (!cmd(7u, rca, kCmdResp48Busy | kCmdCrcCheck | kCmdIdxCheck)) return false;
        if (!wait_clear(kRegPresent, kPresDatInhibit)) return false;

        // CMD16: SET_BLOCKLEN = 512 (required for SDSC, harmless for SDHC)
        if (!sdhc) (void)cmd(16u, 512u, kCmdResp48 | kCmdCrcCheck | kCmdIdxCheck);

        if (base_hz) {
            if (cmd(55u, rca, kCmdResp48 | kCmdCrcCheck | kCmdIdxCheck) && cmd(6u, 2u, kCmdResp48 | kCmdCrcCheck | kCmdIdxCheck))
                w32(kRegHostPwr, r32(kRegHostPwr) | kHostWide4);
            const bool fast = high_speed(ring);
            if (fast) w32(kRegHostPwr, r32(kRegHostPwr) | kHighSpeed);
            set_clock(fast ? 50'000'000u : 25'000'000u);
            gap_us = 0;
        } else {
            w32(kRegClkToutRst, (r32(kRegClkToutRst) & ~0xFFC0u) | 0x5u); // the base clock
        }

        // R5C822 implements SDMA despite reporting the capability bit clear.
        // Keep one low-memory buffer per slot across card changes.
        if ((ricoh || (r32(kRegCaps0) & kCapsSdma)) && (dma.bytes || dma.alloc(ring, kDmaBufBytes, kDma32))) {
            // HOST_CTRL1[4:3] = 00 (SDMA)
            w32(kRegHostPwr, r32(kRegHostPwr) & ~(3u << 3));
            use_dma = true;
        }
        return true;
    }

    bool rw_blocks_dma(abi::IoRing& ring, uint64_t lba, uint8_t* buf, uint32_t blocks, bool write) {
        if (changed() || !blocks || lba > sectors || blocks > sectors - lba || blocks > dma.bytes / 512u) return false;
        const uint32_t bytes = blocks * 512u;
        if (write) {
            __builtin_memcpy(reinterpret_cast<void*>(dma.va), buf, bytes);
            dma_barrier();
        }
        const uint32_t arg = sdhc ? static_cast<uint32_t>(lba) : static_cast<uint32_t>(lba * 512ULL);
        w32(kRegSdmaAddr, static_cast<uint32_t>(dma.pa));
        w32(kRegBlkSizeCnt, (blocks << 16) | kSdmaBoundary512K | 512u);
        uint32_t flags = kCmdResp48 | kCmdCrcCheck | kCmdIdxCheck | kCmdDataPresent | kXferDmaEn |
                         (write ? 0u : kXferRead);
        uint32_t opcode = write ? 24u : 17u;
        if (blocks > 1u) {
            flags |= kXferBlkCntEn | kXferMultiBlk | kXferAutoCmd12;
            opcode = write ? 25u : 18u;
        }
        if (!cmd(opcode, arg, flags)) return false;

        if (!wait_data(ring, kIntXferDone)) return false;
        w32(kRegIntStatus, kIntXferDone | kIntDma);
        if (!write) {
            dma_barrier();
            __builtin_memcpy(buf, reinterpret_cast<const void*>(dma.va), bytes);
        }
        return true;
    }

    bool rw_sector(abi::IoRing& ring, uint64_t lba, uint8_t* buf, bool write) {
        if (changed() || lba >= sectors) return false;
        const uint32_t arg = sdhc ? static_cast<uint32_t>(lba) : static_cast<uint32_t>(lba * 512ULL);
        w32(kRegBlkSizeCnt, (1u << 16) | 512u); // 1 block x 512 bytes
        const uint32_t flags = kCmdResp48 | kCmdCrcCheck | kCmdIdxCheck | kCmdDataPresent | (write ? 0u : kXferRead);
        if (!cmd(write ? 24u : 17u, arg, flags)) return false;

        if (!wait_data(ring, write ? kIntBufWrReady : kIntBufRdReady)) return false;
        w32(kRegIntStatus, write ? kIntBufWrReady : kIntBufRdReady);

        for (uint32_t i = 0; i < 128u; ++i) {
            if (write) {
                const uint32_t w = abi::rd_le32(buf + i * 4u);
                w32(kRegDataPort, w);
            } else {
                const uint32_t w = r32(kRegDataPort);
                abi::wr_le32(buf + i * 4u, w);
            }
        }

        const bool ok = wait_data(ring, kIntXferDone);
        w32(kRegIntStatus, ~preserve_status);
        return ok;
    }
};

bool sdhci_read(BlkDev* dev, abi::IoRing& ring, uint64_t sector, char* buf, size_t len) {
    auto* sd = static_cast<SdhciDev*>(dev);
    if (!buf || !len) return false;
    if (sd->use_dma && (len & 511u) == 0u) {
        size_t done = 0;
        while (done < len) {
            const size_t chunk = (len - done < sd->dma.bytes) ? (len - done) : sd->dma.bytes;
            const uint32_t blocks = static_cast<uint32_t>(chunk / 512u);
            if (!sd->rw_blocks_dma(ring, sector + done / 512u, reinterpret_cast<uint8_t*>(buf + done), blocks, false)) {
                return false;
            }
            done += chunk;
        }
        return true;
    }
    uint8_t tmp[512];
    size_t done = 0;
    while (done < len) {
        const size_t chunk = (len - done < 512u) ? (len - done) : 512u;
        uint8_t* dst = (chunk == 512u) ? reinterpret_cast<uint8_t*>(buf + done) : tmp;
        if (sd->use_dma) {
            if (!sd->rw_blocks_dma(ring, sector + done / 512u, dst, 1u, false)) return false;
        } else if (!sd->rw_sector(ring, sector + done / 512u, dst, false)) {
            return false;
        }
        if (chunk < 512u) {
            for (size_t i = 0; i < chunk; ++i) buf[done + i] = static_cast<char>(tmp[i]);
        }
        done += chunk;
    }
    return true;
}

bool sdhci_write(BlkDev* dev, abi::IoRing& ring, uint64_t sector, const char* buf, size_t len) {
    auto* sd = static_cast<SdhciDev*>(dev);
    if (!buf || !len || (len & 511u) != 0u) return false;
    if (sd->use_dma) {
        size_t done = 0;
        while (done < len) {
            const size_t chunk = (len - done < sd->dma.bytes) ? (len - done) : sd->dma.bytes;
            const uint32_t blocks = static_cast<uint32_t>(chunk / 512u);
            if (!sd->rw_blocks_dma(ring, sector + done / 512u,
                                   const_cast<uint8_t*>(reinterpret_cast<const uint8_t*>(buf + done)), blocks, true)) {
                return false;
            }
            done += chunk;
        }
        return true;
    }
    for (size_t done = 0; done < len; done += 512u) {
        if (!sd->rw_sector(ring, sector + done / 512u, const_cast<uint8_t*>(reinterpret_cast<const uint8_t*>(buf + done)), true)) {
            return false;
        }
    }
    return true;
}

void log_card(SdhciDev* sd, abi::IoRing& ring) {
    usr::KlogLine line(ring);
    line.s("sdhci: ").s(sd->sdhc ? "SDHC " : "SDSC ").u(static_cast<uint32_t>(sd->sectors >> 11)).s(sd->use_dma ? " MiB (SDMA)" : " MiB (PIO)");
    if (sd->bus_hz) line.s(", ").u(sd->bus_hz / 1000u).s(sd->r32(kRegHostPwr) & kHostWide4 ? " kHz, 4 bit" : " kHz, 1 bit");
}

bool ricoh_ready(BlkDev* dev, abi::IoRing& ring, bool online) {
    auto* sd = static_cast<SdhciDev*>(dev);
    if (online) {
        if (!sd->changed()) return true;
        sd->sectors = 0;
        sd->reset_lines();
        sd->w32(kRegHostPwr, 0);
        return false;
    }
    if (!sd->inserted()) {
        sd->retry_us = 0;
        return false;
    }
    if (usr::clock_us(ring) < sd->retry_us) return false;
    if (!sd->init(ring) || sd->changed()) {
        sd->sectors = 0;
        sd->w32(kRegHostPwr, 0);
        sd->retry_us = usr::clock_us(ring) + 1'000'000u;
        return false;
    }
    sd->retry_us = 0;
    if (sd->use_dma && sd->pci_bdf != kNoPci) usr::pci_dma_on(ring, sd->pci_bdf);
    log_card(sd, ring);
    return true;
}

SdhciDev* attach_sdhci(abi::IoRing& ring, uintptr_t mmio_va, uint32_t base_hz = 0, uint32_t gap_us = 0, bool ricoh = false) {
    auto* sd = usr::make<SdhciDev>();
    if (!sd) return nullptr;
    sd->regs = reinterpret_cast<volatile uint32_t*>(mmio_va);
    sd->base_hz = base_hz;
    sd->gap_ring = &ring;
    sd->gap_us = gap_us;
    sd->name = "sdhci";
    sd->sector_size = 512u;
    sd->max_copy_bytes = 65536u;
    sd->read_sector = sdhci_read;
    sd->write_sector = sdhci_write;
    sd->suspend = [](BlkDev* d, abi::IoRing&) {
        auto* card = static_cast<SdhciDev*>(d);
        card->reset_lines();
        card->w32(kRegHostPwr, 0);
    };
    sd->resume = [](BlkDev* d, abi::IoRing& r) -> bool {
        auto* card = static_cast<SdhciDev*>(d);
        if (!card->inserted()) return true;
        if (!card->init(r)) return false;
        if (card->use_dma && card->pci_bdf != kNoPci) usr::pci_dma_on(r, card->pci_bdf);
        return true;
    };
    sd->release = [](BlkDev* d, abi::IoRing& r) {
        auto* card = static_cast<SdhciDev*>(d);
        if (card->use_dma) card->dma.free(r);
        usr::destroy(card);
    };
    if (ricoh) {
        sd->ricoh = true;
        sd->preserve_status = kIntRemoved;
        sd->media_changed = [](BlkDev* d) { return static_cast<SdhciDev*>(d)->changed(); };
        sd->media_ready = ricoh_ready;
        for (unsigned i = 0; i < 50 && !(sd->r32(kRegPresent) & kPresStable); ++i) usr::sleep_ms(ring, 5);
        return sd;
    }
    if (!sd->init(ring)) {
        usr::destroy(sd);
        return nullptr;
    }
    log_card(sd, ring);
    return sd;
}

} // namespace

BlkDev* probe_sdhci_platform(abi::IoRing& ring, const abi::PlatformDevInfo& dev) {
    if (!dev.mmio_va || dev.mmio_size < 0x100u) return nullptr;
    const bool arasan = usr::dt_compat_is(dev, "brcm,bcm2835-sdhci");
    return attach_sdhci(ring, static_cast<uintptr_t>(dev.mmio_va), dev.clock_hz, arasan ? 10u : 0u);
}

BlkDev* probe_sdhci_pci(abi::IoRing& ring, const abi::PciDevInfo& pci) {
    if (!abi::pci_bar_is_mem(pci, 0) || !abi::pci_bar_va(pci, 0)) return nullptr;
    const bool ricoh = pci.vendor == abi::kPciVendRicoh && pci.device == 0x0822u;
    SdhciDev* sd = attach_sdhci(ring, static_cast<uintptr_t>(abi::pci_bar_va(pci, 0)), 0, 0, ricoh);
    if (sd) {
        sd->pci_bdf = abi::pci_encode_bdf(pci.bus, pci.slot, pci.func);
        if (!ricoh) usr::pci_dma_on(ring, pci);
    }
    return sd;
}

} // namespace blk
