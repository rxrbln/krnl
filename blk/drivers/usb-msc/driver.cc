// USB Mass Storage (Bulk-Only Transport / SCSI) block driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "drivers/blk_drv.h"
#include "common/klog.h"
#include "common/mem.h"
#include "core/usb_client.h"
#include "drivers/usb-uas/uas.h"

namespace blk {
namespace {

constexpr uint32_t kMaxBytes = 65536; // one command per full block service request
constexpr uint32_t kCbwSig = 0x43425355u; // "USBC"
constexpr uint32_t kCswSig = 0x53425355u; // "USBS"

struct [[gnu::packed]] MscCbw {
    uint32_t sig;
    uint32_t tag;
    uint32_t data_len;
    uint8_t  flags; // 0x80 = IN, 0x00 = OUT
    uint8_t  lun;
    uint8_t  cb_len;
    uint8_t  cb[16];
};
static_assert(sizeof(MscCbw) == 31);

struct [[gnu::packed]] MscCsw {
    uint32_t sig;
    uint32_t tag;
    uint32_t residue;
    uint8_t  status; // 0 = Passed, 1 = Failed, 2 = Phase Error
};
static_assert(sizeof(MscCsw) == 13);

struct UsbMscDev {
    BlkDev      base{};
    usb::UsbHcd* hcd = nullptr;
    usb::UsbMscEndpoint ep{};
    uint32_t    tag = 1;
    uint64_t    total_sectors = 0;
    bool        dead = false; // did not come back from a reset
};

bool msc_control(UsbMscDev* d, const usb::SetupPacket& setup) {
    const usb::UsbDevice& dev = usb::client_device(d->hcd);
    return d->hcd->control_xfer(d->hcd, dev.addr, dev.speed, dev.ep0_max_pkt, setup, nullptr, 0u) >= 0;
}

bool msc_select(UsbMscDev* d) {
    return !d->ep.alt || msc_control(d, usb::make_setup(0x01u, usb::kReqSetInterface, d->ep.alt, d->ep.iface_num, 0u));
}

// Bulk-only transport 5.3.4: makes the device drop its command, so that no data or status of it arrives later. One that
// refuses is reset through its port.
void msc_reset(UsbMscDev* d) {
    const usb::UsbMscEndpoint& ep = d->ep;
    const usb::UsbDevice& dev = usb::client_device(d->hcd);
    if (msc_control(d, usb::make_setup(0x21u, 0xFFu, 0u, ep.iface_num, 0u)) && usb::usb_clear_halt(d->hcd, dev, ep.ep_in, true, ep.max_pkt_in) &&
        usb::usb_clear_halt(d->hcd, dev, ep.ep_out, false, ep.max_pkt_out)) return;
    d->dead = !usb::client_reset(d->hcd) || !msc_select(d);
    if (d->dead) usr::KlogLine(*d->hcd->ring).s("usb-msc: disk does not answer after a reset");
}

bool msc_bot_cmd(UsbMscDev* d, const uint8_t* cdb, uint8_t cdb_len,
                 void* data, uint32_t data_len, bool is_in) {
    if (d->dead) return false;
    const usb::UsbMscEndpoint& ep = d->ep;
    auto bulk = [&](bool in, void* buf, uint32_t len) {
        return usb::usb_bulk_xfer(d->hcd, usb::client_device(d->hcd), in ? ep.ep_in : ep.ep_out, in, in ? ep.max_pkt_in : ep.max_pkt_out, buf, len);
    };
    const uint32_t cur_tag = ++d->tag;
    MscCbw cbw{};
    cbw.sig = abi::cpu_to_le32(kCbwSig);
    cbw.tag = abi::cpu_to_le32(cur_tag);
    cbw.data_len = abi::cpu_to_le32(data_len);
    cbw.flags = is_in ? 0x80u : 0x00u;
    cbw.lun = 0;
    cbw.cb_len = (cdb_len <= 16u) ? cdb_len : 16u;
    for (uint8_t i = 0; i < cbw.cb_len; ++i) cbw.cb[i] = cdb[i];

    auto fail = [&] {
        msc_reset(d);
        return false;
    };
    if (bulk(false, &cbw, sizeof(cbw)) < static_cast<int32_t>(sizeof(cbw))) return fail();

    // A device that refuses the data stage stalls it; the status follows all the same.
    const int32_t moved = data_len ? bulk(is_in, data, data_len) : 0;

    MscCsw csw{};
    const auto want = static_cast<int32_t>(sizeof(csw));
    if (bulk(true, &csw, sizeof(csw)) < want && bulk(true, &csw, sizeof(csw)) < want) return fail();
    if (abi::le32_to_cpu(csw.sig) != kCswSig || abi::le32_to_cpu(csw.tag) != cur_tag || csw.status > 1u) return fail();
    if (csw.status || moved < 0) return false;
    // A short INQUIRY or REQUEST SENSE is legal. Never report a short
    // block transfer or incomplete capacity response as a successful read.
    if (cdb[0] == 0x12u || cdb[0] == 0x03u) return moved >= 3;
    return static_cast<uint32_t>(moved) == data_len && !abi::le32_to_cpu(csw.residue);
}

bool msc_blocks(UsbMscDev* d, bool write, uint64_t sector, void* buf, size_t len) {
    if (!buf || !len || len > kMaxBytes || (len & 511u) || sector > 0xffffffffu) return false;
    const uint32_t count = static_cast<uint32_t>(len / 512u);
    if (sector >= d->total_sectors || count > d->total_sectors - sector) return false;
    uint8_t cdb[10]{};
    cdb[0] = write ? 0x2au : 0x28u; // WRITE(10) or READ(10)
    abi::wr_be32(cdb + 2, static_cast<uint32_t>(sector));
    abi::wr_be16(cdb + 7, static_cast<uint16_t>(count));
    return msc_bot_cmd(d, cdb, sizeof(cdb), buf, static_cast<uint32_t>(len), !write);
}

// The block service sends a partial final sector separately. Both the
// command and its data stage must still cover one complete logical block.
bool msc_read_sector(BlkDev* self, abi::IoRing& /*ring*/, uint64_t sector, char* buf, size_t len) {
    auto* d = reinterpret_cast<UsbMscDev*>(self);
    if (len >= 512) return msc_blocks(d, false, sector, buf, len);
    uint8_t block[512];
    if (!buf || !len || !msc_blocks(d, false, sector, block, sizeof(block))) return false;
    __builtin_memcpy(buf, block, len);
    return true;
}

bool msc_write_sector(BlkDev* self, abi::IoRing& /*ring*/, uint64_t sector, const char* buf, size_t len) {
    auto* d = reinterpret_cast<UsbMscDev*>(self);
    if (len >= 512) return msc_blocks(d, true, sector, const_cast<char*>(buf), len);
    uint8_t block[512];
    if (!buf || !len || !msc_blocks(d, false, sector, block, sizeof(block))) return false;
    __builtin_memcpy(block, buf, len);
    return msc_blocks(d, true, sector, block, sizeof(block));
}

bool msc_sync(BlkDev* self, abi::IoRing& /*ring*/) {
    auto* d = reinterpret_cast<UsbMscDev*>(self);
    const uint8_t cdb[10] = {0x35u}; // SCSI SYNCHRONIZE CACHE(10)
    if (msc_bot_cmd(d, cdb, 10u, nullptr, 0, true)) return true;
    const uint8_t why[6] = {0x03u, 0, 0, 0, 18u, 0}; // REQUEST SENSE
    uint8_t sense[18]{};
    return msc_bot_cmd(d, why, 6u, sense, sizeof(sense), true) && (sense[2] & 0xFu) == 5u; // does not know it: has no cache
}

bool msc_start(UsbMscDev* d) {
    uint8_t inquiry[6] = {0x12u, 0, 0, 0, 36u, 0};
    uint8_t answer[36]{};
    (void)msc_bot_cmd(d, inquiry, 6u, answer, sizeof(answer), true);

    uint8_t ready[6]{}; // TEST UNIT READY; the first ones report that the unit was reset
    for (int i = 0; i < 3 && !msc_bot_cmd(d, ready, 6u, nullptr, 0, true); ++i) usb::usb_sleep_ms(*d->hcd->ring, 10u);

    uint8_t capacity[10] = {0x25u, 0, 0, 0, 0, 0, 0, 0, 0, 0}; // READ CAPACITY(10)
    uint8_t cap[8]{};
    if (!msc_bot_cmd(d, capacity, 10u, cap, sizeof(cap), true)) return false; // no medium
    const uint32_t sector = abi::rd_be32(cap + 4);
    d->total_sectors = static_cast<uint64_t>(abi::rd_be32(cap)) + 1u;
    return sector == 512u; // the block layer addresses 512-byte sectors
}

void msc_release(BlkDev* self, abi::IoRing& /*ring*/) {
    auto* d = reinterpret_cast<UsbMscDev*>(self);
    usb::client_close(d->hcd);
    usr::destroy(d);
}

BlkDev* open_disk(const abi::UsbDevInfo& info, const usb::UsbMscEndpoint& ep) {
    auto* d = usr::make<UsbMscDev>();
    if (!d) return nullptr;
    d->hcd = usb::client_open(info);
    d->ep = ep;
    if (!d->hcd || !usb::client_claim(d->hcd, ep.iface_num, "blk-srv") || !msc_select(d) || !msc_start(d)) {
        usb::client_close(d->hcd);
        usr::destroy(d);
        return nullptr;
    }
    d->base.name = "usb-msc";
    d->base.max_copy_bytes = kMaxBytes;
    d->base.read_sector = msc_read_sector;
    d->base.write_sector = msc_write_sector;
    d->base.sync = msc_sync;
    d->base.release = msc_release;
    return &d->base;
}

uint32_t g_last_id = 0;    // of the devices looked at
uint32_t g_generation = 0; // of the device list then

void open_device(const abi::UsbDevInfo& info, usr::Vec<BlkDev*>* out) {
    usr::Vec<uint8_t> cfg;
    if (!usb::client_selected_config(info, &cfg)) return;
    auto add = [&](BlkDev* dev) {
        if (!dev) return false;
        dev->usb_id = info.id;
        if (out->push(dev)) return true;
        dev->release(dev, usb::client_ring());
        return false;
    };
    const auto len = static_cast<uint16_t>(cfg.size());
    usr::Vec<usb::UsbUasFunction> uas;
    usr::Vec<uint8_t> taken; // interfaces in use by USB Attached SCSI; most offer Bulk-Only as well
    (void)usb::parse_uas(cfg.data(), len, &uas);
    for (const usb::UsbUasFunction& fn : uas) {
        if (uas_suitable(info, cfg.data(), fn) && add(open_uas_disk(info, fn))) (void)taken.push(fn.iface_num);
    }
    auto is_taken = [&](uint8_t iface) {
        for (const uint8_t t : taken) if (t == iface) return true;
        return false;
    };
    usb::UsbFunctions f;
    usb::parse_functions(cfg.data(), len, &f);
    for (const usb::UsbMscEndpoint& ep : f.msc) if (ep.present() && !is_taken(ep.iface_num)) (void)add(open_disk(info, ep));
}

} // namespace

bool usb_disks_attach(abi::IoRing& ring, uint32_t wait_ms) { return usb::client_attach(ring, wait_ms); }
bool usb_disks_changed() { return usb::client_generation() != g_generation; }
const uint32_t* usb_disks_event() { return usb::client_event(); }
uint32_t usb_disks_arm() { return usb::client_arm(); }
bool usb_disk_present(const BlkDev* dev) { return usb::client_present(dev->usb_id); }

void usb_disks_find(usr::Vec<BlkDev*>* out, bool all) {
    g_generation = usb::client_generation();
    if (all) g_last_id = 0;
    const size_t known = all ? out->size() : 0u;
    for (abi::UsbDevInfo info{}; usb::client_next(g_last_id, &info);) {
        g_last_id = info.id;
        size_t i = 0;
        while (i < known && (*out)[i]->usb_id != info.id) ++i;
        if (i == known) open_device(info, out);
    }
}

} // namespace blk
