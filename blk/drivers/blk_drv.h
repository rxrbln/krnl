// Block device driver interface and probe declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "abi/nand.h"
#include "abi/pci.h"
#include "abi/platform.h"
#include "common/mem.h"
#include "common/pci_client.h"
#include "common/ring_client.h"
#include "common/vec.h"

namespace blk {

struct DirectReq {
    bool     is_write;
    uint64_t sector;
    uint64_t phys_buf;
    uint32_t byte_len;
    uint32_t req_id;
};

struct SgSeg {
    uint64_t phys_addr;
    uint32_t byte_len;
};

struct SgBatchReq {
    bool         is_write;
    uint64_t     sector;
    const SgSeg* segs;
    size_t       seg_count;
    uint32_t     req_id;
};

// Interrupt of a controller; one that is not delivered is found out, and the waits go on without it.
// Tracks an adaptive hybrid-poll budget so fast NVMe/virtio-blk devices avoid kIrqWait context switches
// while slow devices (HDD/optical/TCG) immediately sleep on the interrupt.
struct IrqLine {
    uint32_t id = 0;
    uint32_t wakeups = 0;
    uint32_t missed = 0; // requests in a row that ended without their interrupt
    uint32_t poll_budget = 2048u; // adaptive cpu_relax() spin iterations before sleeping on IRQ

    void claim(abi::IoRing& ring, uint32_t irq) {
        if (irq && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, irq, 0, 0, 0, 0)) == 0) id = irq;
    }
    bool usable() const { return id != 0 && missed < 4u; }
};

constexpr uint32_t kNoPci = ~0u;

struct BlkDev;

// A tape drive: records in sequence, no sectors. Results are byte counts or abi::kErr* values.
struct TapeOps {
    // kErrNoMedium without a tape, kErrBusy while it rewinds or loads
    int32_t (*open)(BlkDev* self, abi::IoRing& ring);
    // One record, 0 at a filemark and at the end of the data, kErrNoMem if the record is longer than len
    int32_t (*read)(BlkDev* self, abi::IoRing& ring, char* buf, uint32_t len);
    // One record of len bytes, kErrNoMem at the end of the tape
    int32_t (*write)(BlkDev* self, abi::IoRing& ring, const char* buf, uint32_t len);
    // Writes a filemark after what was written, and starts to rewind if asked
    int32_t (*close)(BlkDev* self, abi::IoRing& ring, bool rewind);
    // "rewind", "fsf <n>", "bsf <n>", "fsr <n>", "bsr <n>", "eod", "weof <n>", "erase", "offline", "load",
    // "retension", "status"; the latter fills `out` with text
    int32_t (*command)(BlkDev* self, abi::IoRing& ring, const char* cmd, size_t len, char* out, size_t out_cap);
    // After open: the length that records are multiples of, 0 if the drive takes any length
    uint32_t (*block)(BlkDev* self);
    uint32_t max_record; // bytes that one read or write moves
};

// Raw flash behind a read-only disk: what /dev/blk<n>.nand passes on (abi/nand.h). Results are byte counts or abi::kErr*.
struct FlashOps {
    int32_t (*read)(BlkDev* self, abi::IoRing& ring, uint64_t at, char* buf, uint32_t len);
    // Whether the request, with so many bytes behind it, is allowed, and the sectors that it changes
    int32_t (*check)(BlkDev* self, const abi::NandRequest& req, uint32_t len, uint64_t* first, uint64_t* count);
    int32_t (*change)(BlkDev* self, abi::IoRing& ring, const abi::NandRequest& req, const char* data);
};

// Of a flash whose layout is known by the board and not by a table on it
struct FixedPart {
    const char* label;
    uint64_t    start, count; // sectors; a count of 0 goes to the end
};

struct BlkDev {
    const char* name = nullptr;
    IrqLine irq;
    uint32_t pci_bdf = kNoPci; // pci_encode_bdf() of the controller
    uint32_t ahci_port = 0; // bit for this socket, zero for non-AHCI devices
    uint32_t usb_id = 0;  // device of the USB service, which can be unplugged
    uint32_t unit = 0;    // index among the units that its adapter was found with
    BlkDev*  next_unit = nullptr; // the further ones, for the hand-over from the scan
    bool     own_release = false; // release frees this unit, the adapter goes with its last one
    const TapeOps* tape = nullptr; // set for a tape drive, which has none of the sector operations
    const FlashOps* flash = nullptr;
    const FixedPart* fixed_parts = nullptr; // in place of a partition table
    uint32_t fixed_part_count = 0;
    uint32_t sector_size = 512u;    // native logical sector size (512, 2048, or 4096 bytes)
    uint32_t max_dma_bytes = 4096u; // of a command, in up to one segment per 4 KiB of it
    uint32_t max_copy_bytes = 512u; // largest read_sector/write_sector, a multiple of sector_size
    uint64_t sectors = 0;           // logical sectors, zero if unknown
    bool     dma32 = false;         // io_direct_* takes addresses below 4 GiB only

    bool (*read_sector)(BlkDev* self, abi::IoRing& ring, uint64_t sector, char* out_buf, size_t len) = nullptr;
    // A null write operation means read only, including for cached access.
    bool (*write_sector)(BlkDev* self, abi::IoRing& ring, uint64_t sector, const char* in_buf, size_t len) = nullptr;
    bool (*io_direct_batch)(BlkDev* self, abi::IoRing& ring, const DirectReq* reqs, size_t count) = nullptr;
    bool (*io_direct_sg)(BlkDev* self, abi::IoRing& ring, bool is_write, uint64_t sector, const SgSeg* segs, size_t seg_count) = nullptr;
    // Optional: submit multiple multi-segment SG requests in one hardware doorbell.
    bool (*io_direct_sg_batch)(BlkDev* self, abi::IoRing& ring, const SgBatchReq* reqs, size_t count) = nullptr;
    // Optional: zero-copy passthrough directly on a client SHM buffer (used by IPC proxy and LVM2).
    bool (*io_direct_shm)(BlkDev* self, abi::IoRing& ring, bool is_write, uint64_t sector,
                          uint32_t shm_id, uint32_t shm_offset, uint32_t byte_len) = nullptr;
    // Optional: the drive writes its own cache to the medium.
    bool (*sync)(BlkDev* self, abi::IoRing& ring) = nullptr;
    // Optional: discard (TRIM/UNMAP/Deallocate) `count` logical sectors starting at `sector`.
    bool (*discard)(BlkDev* self, abi::IoRing& ring, uint64_t sector, uint64_t count) = nullptr;
    // Optional: MMC-3 optical disc control ("info", "toc", "prepare [tao|sao]", "finalize", "blank [fast|full]", "eject", "load").
    bool (*optical_cmd)(BlkDev* self, abi::IoRing& ring, const char* cmd, size_t len,
                        char* out, size_t out_cap, size_t* out_len) = nullptr;
    // Optional: read `sectors` raw 2352-byte CD-DA audio frames starting at `lba` via SCSI READ CD (0xBE).
    bool (*read_cdda)(BlkDev* self, abi::IoRing& ring, uint32_t lba, void* out_buf, uint32_t sectors) = nullptr;
    // Check for removal before serving even a cached read.
    bool (*media_changed)(BlkDev* self) = nullptr;
    // A removable slot outlives its disk. When offline, initialize fresh
    // media before returning true. When online, false retires this disk.
    bool (*media_ready)(BlkDev* self, abi::IoRing& ring, bool online) = nullptr;
    // Optional, for a drive that is not asked by the clock: asks it at an open, media_ready then tells what it said.
    void (*media_look)(BlkDev* self, abi::IoRing& ring) = nullptr;
    // Stops the controller and frees the instance with its memory. Without it the disk stays attached.
    void (*release)(BlkDev* self, abi::IoRing& ring) = nullptr;
    // Optional system S3 suspend/resume hooks (quiesce DMA on suspend, re-init rings on resume).
    void (*suspend)(BlkDev* self, abi::IoRing& ring) = nullptr;
    bool (*resume)(BlkDev* self, abi::IoRing& ring) = nullptr;
};

constexpr uint64_t kDma32 = uint64_t{1} << 32; // limit for devices with 32-bit addresses

// Contiguous and cleared memory for a device, at an address that the kernel chooses.
struct DmaMem {
    uintptr_t va = 0;
    uint64_t  pa = 0;
    uint32_t  bytes = 0;

    bool alloc(abi::IoRing& ring, uint32_t n, uint64_t limit = 0) {
        uint64_t at = 0;
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, n, 0, 101);
        q.aux[0] = reinterpret_cast<uintptr_t>(&pa);
        q.aux[1] = reinterpret_cast<uintptr_t>(&at);
        q.aux[2] = limit;
        if (usr::ring_call(ring, q) != 0 || !pa) return false;
        va = static_cast<uintptr_t>(at);
        bytes = n;
        return true;
    }
    // Only once the device has stopped
    void free(abi::IoRing& ring) {
        if (bytes) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, va, bytes, 0, 101));
        *this = DmaMem{};
    }
};

inline void blk_mb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

inline void cpu_relax() {
#if defined(__x86_64__) || defined(__i386__)
    asm volatile("pause" ::: "memory");
#elif defined(__aarch64__) || defined(__arm__)
    asm volatile("yield" ::: "memory");
#else
    asm volatile("" ::: "memory");
#endif
}

// Limit of one request: a drive may take 10 to 15 s to spin up, and the clients of a server wait 30 s in all.
constexpr uint32_t kIoTimeoutMs = 20000;

// Time limit that starts with the first look; counts a millisecond per look should the clock not answer.
class Deadline {
public:
    Deadline(abi::IoRing& ring, uint32_t ms) : ring_(ring), limit_(ms * 1000ULL) {}
    bool passed() {
        const uint64_t at = usr::clock_us(ring_);
        now_ = at ? at : now_ + 1000u;
        if (!start_) start_ = now_;
        return used_us() >= limit_;
    }
    uint64_t used_us() const { return now_ - start_; }

private:
    abi::IoRing& ring_;
    uint64_t limit_, start_ = 0, now_ = 0;
};

// Waits until done() is true, at most ms by the clock. ack() clears the interrupt at the device: before a look, so that
// what completes later raises a new one, and once at the end.
// Uses adaptive hybrid polling (like Linux blk-mq/NVMe poll): spins briefly with cpu_relax() for fast SSD/virtio
// completions to avoid kIrqWait context-switch latency, and backs off automatically on slow devices.
template <class Done, class Ack>
bool wait_done(abi::IoRing& ring, IrqLine* irq, uint32_t ms, Done done, Ack ack) {
    const uint32_t spins = irq ? irq->poll_budget : 64u;
    for (uint32_t i = 0; i < spins; ++i) {
        if (done()) {
            ack();
            if (irq && irq->poll_budget < 8192u) irq->poll_budget += 256u;
            return true;
        }
        cpu_relax();
    }
    if (irq && irq->poll_budget > 64u) irq->poll_budget >>= 1;
    const abi::Sqe yield = usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 0);
    Deadline limit(ring, ms);
    for (;;) {
        usr::still_working(ring);
        int32_t r = 1;
        if (irq && irq->usable()) {
            const abi::Sqe wait = usr::make_sqe(abi::OpCode::kIrqWait, irq->id, 0, 0, 20u, 0);
            while ((r = usr::ring_call(ring, wait)) == abi::kErrAgain) {} // the repeated call tells what ended the wait
            if (r > 0) ++irq->wakeups, irq->missed = 0;
            if (r < 0) irq->missed = ~0u;
        } else if (limit.used_us() < 2000u) {
            usr::ring_call(ring, yield);
        } else {
            usr::sleep_ms(ring, 1u);
        }
        ack();
        if (done()) {
            if (r == 0) ++irq->missed;
            return true;
        }
        if (limit.passed()) return done();
    }
}
template <class Done>
bool wait_done(abi::IoRing& ring, IrqLine* irq, uint32_t ms, Done done) {
    return wait_done(ring, irq, ms, done, [] {});
}

// Per-driver probe entry points (implemented in blk/drivers/<name>/driver.cc).
BlkDev* probe_sunxi_mmc(abi::IoRing& ring, const abi::PlatformDevInfo& info, uint32_t index);
BlkDev* probe_sdhci_platform(abi::IoRing& ring, const abi::PlatformDevInfo& info);
BlkDev* probe_dw_mmc(abi::IoRing& ring, const abi::PlatformDevInfo& info);
BlkDev* probe_bcm_sdhost(abi::IoRing& ring, const abi::PlatformDevInfo& info);
BlkDev* probe_ingenic_mmc(abi::IoRing& ring, const abi::PlatformDevInfo& info, uint32_t index);
BlkDev* probe_ingenic_nand(abi::IoRing& ring, const abi::PlatformDevInfo& info, uint32_t index);
BlkDev* probe_sdhci_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
BlkDev* probe_blk_ipc(abi::IoRing& ring);
BlkDev* probe_virtio_blk_mmio(abi::IoRing& ring, uintptr_t mmio_va, const abi::PciDevInfo& pinfo);
BlkDev* probe_virtio_blk_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
enum class AhciProbe { First, Active, Empty };
bool probe_ahci_ports(abi::IoRing& ring, const abi::PciDevInfo& info, usr::Vec<BlkDev*>& out, AhciProbe mode, uint32_t claimed);
BlkDev* probe_ahci_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
BlkDev* probe_nvme_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
BlkDev* probe_apple_ans(abi::IoRing& ring, const abi::PlatformDevInfo& info, uint32_t index);
void probe_ciss(abi::IoRing& ring, const abi::PciDevInfo& p, usr::Vec<BlkDev*>& out);
BlkDev* probe_pata_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
BlkDev* probe_f108_ata(abi::IoRing& ring, const abi::PlatformDevInfo& dev);
BlkDev* probe_floppy_isa(abi::IoRing& ring);
BlkDev* probe_floppy_magicst2(abi::IoRing& ring, const abi::PlatformDevInfo& dev);

// Disks of the USB service (USB Attached SCSI or Bulk-Only). Waits up to `wait_ms` for the service, false without it.
bool usb_disks_attach(abi::IoRing& ring, uint32_t wait_ms);
bool usb_disks_changed(); // devices came or went since the last usb_disks_find()
// Appends the disks that are new since the last call; with `all` every one that is not in `out` yet.
void usb_disks_find(usr::Vec<BlkDev*>* out, bool all = false);
bool usb_disk_present(const BlkDev* dev);
// Sleeping until then: the word differs from the value of usb_disks_arm() after a change; null without the service.
const uint32_t* usb_disks_event();
uint32_t usb_disks_arm();

namespace sbp2 {
BlkDev* probe_sbp2_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
} // namespace sbp2

// Appends the disks found on all buses, USB disks and others until there are `max`. Controllers are bound to `pid` in
// /dev/pci. A scan is done later: `out` holds the disks in use, which are skipped.
// Returns whether a device was found before reserving empty AHCI controllers.
bool probe_blk_all(abi::IoRing& ring, usr::Vec<BlkDev*>* out, size_t max, uint32_t pid, bool scan = false);

} // namespace blk
