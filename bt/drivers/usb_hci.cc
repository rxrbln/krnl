// USB Bluetooth HCI transport driver (Class 0xE0/0x01/0x01 + vendor-specific) for krnl bt-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bt/drivers/usb_hci.h"
#include "bt/drivers/btmtk.h"

#include "abi/endian.h"
#include "common/klog.h"
#include "common/ring_client.h"
#include "common/vec.h"

namespace bt {

namespace {

constexpr uint8_t kClassWireless   = 0xE0u;
constexpr uint8_t kSubClassRf      = 0x01u;
constexpr uint8_t kProtoBluetooth  = 0x01u;
constexpr uint8_t kClassVendorSpec = 0xFFu;

constexpr uint8_t kEpTypeBulk = 0x02u;
constexpr uint8_t kEpTypeIntr = 0x03u;

uint32_t round_up_pow2(uint32_t v, uint32_t min_v, uint32_t max_v) {
    uint32_t r = min_v;
    while (r < v && r < max_v) r <<= 1u;
    if (r > max_v) r = max_v;
    return r;
}

bool read_firmware_file(abi::IoRing& ring, const char* path, const uint8_t** out_data, size_t* out_len) {
    *out_data = nullptr;
    *out_len = 0;

    abi::StatInfo st{};
    int32_t sr = abi::kErrAgain;
    for (uint32_t retry = 0; retry < 500u && sr == abi::kErrAgain; ++retry) {
        abi::Sqe ssq = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path),
                                     static_cast<uint32_t>(usr::cstr_len(path)), 0, 155);
        ssq.aux[0] = reinterpret_cast<uintptr_t>(&st);
        sr = usr::ring_call(ring, ssq);
        if (sr == abi::kErrAgain) usr::sleep_ms(ring, 1u);
    }
    if (sr != 0 || st.kind != 1u || st.size < 64u || st.size > 4u * 1024u * 1024u) return false;

    const size_t target = static_cast<size_t>(st.size);
    auto* out = static_cast<uint8_t*>(usr::malloc(target));
    if (!out) return false;

    int32_t fd = abi::kErrAgain;
    for (uint32_t retry = 0; retry < 500u && fd == abi::kErrAgain; ++retry) {
        fd = usr::p9_open(ring, path, abi::kOpenRead);
        if (fd == abi::kErrAgain) usr::sleep_ms(ring, 1u);
    }
    if (fd < 0) {
        usr::free(out);
        return false;
    }

    uint32_t shm_id = 0;
    const uint8_t* shm_buf = nullptr;
    const int32_t sid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 32768u, 0, 156));
    if (sid > 0) {
        shm_buf = reinterpret_cast<const uint8_t*>(usr::shm_map(ring, static_cast<uint32_t>(sid), 32768u));
        if (shm_buf) shm_id = static_cast<uint32_t>(sid);
        else usr::shm_unmap(ring, static_cast<uint32_t>(sid));
    }

    size_t pos = 0;
    bool ok = true;
    while (pos < target) {
        const size_t rem = target - pos;
        const size_t chunk = (shm_id != 0u && shm_buf != nullptr)
                                 ? ((rem > 32768u) ? 32768u : rem)
                                 : ((rem > 64u) ? 64u : rem);
        abi::Sqe sq{};
        if (shm_id != 0u && shm_buf != nullptr) {
            sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0,
                               static_cast<uint32_t>(chunk), 0, 157);
            sq.flags  = abi::kSqeFlagShm;
            sq.aux[0] = shm_id;
            sq.offset = 0;
            sq.aux[1] = static_cast<uint64_t>(pos);
        } else {
            sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd),
                               reinterpret_cast<uintptr_t>(out + pos),
                               static_cast<uint32_t>(chunk), 0, 157);
            sq.aux[1] = static_cast<uint64_t>(pos);
        }
        int32_t r = abi::kErrAgain;
        for (uint32_t retry = 0; retry < 2000u && r == abi::kErrAgain; ++retry) {
            r = usr::ring_call(ring, sq);
            if (r == abi::kErrAgain) usr::sleep_ms(ring, 1u);
        }
        if (r <= 0) { ok = false; break; }
        const size_t got = (static_cast<size_t>(r) < chunk) ? static_cast<size_t>(r) : chunk;
        if (shm_id != 0u && shm_buf != nullptr) {
            for (size_t i = 0; i < got; ++i) out[pos + i] = shm_buf[i];
        }
        pos += got;
    }

    if (shm_id) usr::shm_unmap(ring, shm_id);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 158));

    if (!ok || pos != target) {
        usr::free(out);
        return false;
    }
    *out_data = out;
    *out_len = pos;
    return true;
}

struct MtkUsbCtx {
    usb::UsbHcd* hcd;
    abi::IoRing* ring;
    uint8_t      iface_num;
};

bool mtk_usb_setup_device(usb::UsbHcd* hcd, uint8_t iface_num, uint16_t vid, uint16_t pid) {
    abi::IoRing& ring = usb::client_ring();
    MtkUsbCtx ctx{hcd, &ring, iface_num};

    MtkUsbOps ops{};
    ops.ctx = &ctx;
    ops.reg_read = [](void* c, uint32_t reg, uint32_t* val) -> bool {
        auto* m = static_cast<MtkUsbCtx*>(c);
        const usb::UsbDevice& dev = usb::client_device(m->hcd);
        uint8_t buf[4]{};
        const usb::SetupPacket s = usb::make_setup(0xC0u, kMtkUsbReqRegRead,
                                                   static_cast<uint16_t>(reg >> 16),
                                                   static_cast<uint16_t>(reg & 0xFFFFu), 4u);
        const int32_t rc = m->hcd->control_xfer(m->hcd, dev.addr, dev.speed, dev.ep0_max_pkt, s, buf, 4u);
        if (rc < 4) return false;
        *val = abi::rd_le32(buf);
        return true;
    };
    ops.uhw_reg_read = [](void* c, uint32_t reg, uint32_t* val) -> bool {
        auto* m = static_cast<MtkUsbCtx*>(c);
        const usb::UsbDevice& dev = usb::client_device(m->hcd);
        uint8_t buf[4]{};
        const usb::SetupPacket s = usb::make_setup(0xDEu, kMtkUsbReqUhwRead,
                                                   static_cast<uint16_t>(reg >> 16),
                                                   static_cast<uint16_t>(reg & 0xFFFFu), 4u);
        const int32_t rc = m->hcd->control_xfer(m->hcd, dev.addr, dev.speed, dev.ep0_max_pkt, s, buf, 4u);
        if (rc < 4) return false;
        *val = abi::rd_le32(buf);
        return true;
    };
    ops.uhw_reg_write = [](void* c, uint32_t reg, uint32_t val) -> bool {
        auto* m = static_cast<MtkUsbCtx*>(c);
        const usb::UsbDevice& dev = usb::client_device(m->hcd);
        uint8_t buf[4]{};
        abi::wr_le32(buf, val);
        const usb::SetupPacket s = usb::make_setup(0x5Eu, kMtkUsbReqUhwWrite,
                                                   static_cast<uint16_t>(reg >> 16),
                                                   static_cast<uint16_t>(reg & 0xFFFFu), 4u);
        const int32_t rc = m->hcd->control_xfer(m->hcd, dev.addr, dev.speed, dev.ep0_max_pkt, s, buf, 4u);
        return rc >= 0;
    };
    ops.send_hci_cmd = [](void* c, const uint8_t* data, size_t len) -> bool {
        auto* m = static_cast<MtkUsbCtx*>(c);
        const usb::UsbDevice& dev = usb::client_device(m->hcd);
        const usb::SetupPacket s = usb::make_setup(0x20u, 0x00u, 0x0000u, m->iface_num,
                                                   static_cast<uint16_t>(len));
        const int32_t rc = m->hcd->control_xfer(m->hcd, dev.addr, dev.speed, dev.ep0_max_pkt,
                                                s, const_cast<uint8_t*>(data),
                                                static_cast<uint16_t>(len));
        return rc >= 0;
    };
    ops.recv_wmt_evt = [](void* c, uint8_t* buf, size_t cap) -> int32_t {
        auto* m = static_cast<MtkUsbCtx*>(c);
        const usb::UsbDevice& dev = usb::client_device(m->hcd);
        const uint16_t len = (cap > kMtkWmtMaxEventSize) ? static_cast<uint16_t>(kMtkWmtMaxEventSize)
                                                         : static_cast<uint16_t>(cap);
        const usb::SetupPacket s = usb::make_setup(0xC0u, kMtkUsbReqWmtRecv,
                                                   kMtkUsbWmtRecvValue, 0x0000u, len);
        return m->hcd->control_xfer(m->hcd, dev.addr, dev.speed, dev.ep0_max_pkt, s, buf, len);
    };
    ops.sleep_ms = [](void* c, uint32_t ms) {
        auto* m = static_cast<MtkUsbCtx*>(c);
        usr::sleep_ms(*m->ring, ms);
    };
    ops.load_fw = [](void* c, const char* rel_path, const uint8_t** out_data, size_t* out_len) -> bool {
        auto* m = static_cast<MtkUsbCtx*>(c);
        static constexpr const char* kPrefixes[] = {
            "/nfs/firmware/",
            "/lib/firmware/",
        };
        char path[160]{};
        for (const char* pre : kPrefixes) {
            if (usr::cstr_len(pre) + usr::cstr_len(rel_path) + 1u > sizeof(path)) continue;
            size_t p = usr::append_str(path, 0, pre);
            p = usr::append_str(path, p, rel_path);
            path[p] = '\0';
            if (read_firmware_file(*m->ring, path, out_data, out_len)) {
                usr::KlogLine(*m->ring).s("btmtk: loaded ").s(path).s(" (").u(static_cast<uint32_t>(*out_len)).s(" B)");
                return true;
            }
        }
        usr::KlogLine(*m->ring).s("btmtk: firmware not found: ").s(rel_path);
        return false;
    };
    ops.free_fw = [](void*, const uint8_t* data) {
        if (data) usr::free(const_cast<uint8_t*>(data));
    };
    ops.log = [](void* c, const char* msg) {
        auto* m = static_cast<MtkUsbCtx*>(c);
        usr::KlogLine(*m->ring).s(msg);
    };

    MtkSetupResult res{};
    const bool ok = mtk_usb_setup(ops, vid, pid, &res);
    usr::KlogLine(ring).s("btmtk: setup ").s(ok ? "ok" : "FAILED")
        .s(" chip=0x").x(res.dev_id, 4)
        .s(" fw_ver=0x").x(res.fw_version, 4)
        .s(" sec=").u(res.sections_sent).s("/").u(res.sections_total)
        .s(" cached=").u(res.sections_cached)
        .s(" skipped=").u(res.sections_skipped)
        .s(" bytes=").u(res.bytes_sent);
    return ok;
}

} // namespace

bool UsbHciTransport::is_known_bt_vendor(uint16_t vid) {
    switch (vid) {
        case 0x0A5Cu: // Broadcom
        case 0x8087u: // Intel
        case 0x0A12u: // Cambridge Silicon Radio (CSR)
        case 0x0CF3u: // Qualcomm Atheros
        case 0x0BDAu: // Realtek
        case 0x0E8Du: // MediaTek
        case 0x05ACu: // Apple (Broadcom-based BT)
        case 0x04B4u: // Cypress / Infineon
        case 0x413Cu: // Dell Wireless BT
        case 0x0489u: // Foxconn / Hon Hai
        case 0x17EFu: // Lenovo
        case 0x03F0u: // HP
        case 0x13D3u: // IMC Networks / AzureWave
        case 0x0B05u: // ASUS
            return true;
        default:
            return false;
    }
}

bool UsbHciTransport::parse_bt_endpoints(const abi::UsbDevInfo& info, const uint8_t* cfg,
                                         uint16_t len, BtEndpoints* out) {
    if (!cfg || len < 9u || !out) return false;

    bool in_candidate = false;
    BtEndpoints cur{};

    auto finish_candidate = [&]() -> bool {
        if (in_candidate && cur.ep_intr_in != 0 && cur.ep_bulk_in != 0 && cur.ep_bulk_out != 0) {
            cur.valid = true;
            *out = cur;
            return true;
        }
        return false;
    };

    for (uint32_t off = 0; off + 2u <= len && cfg[off] >= 2u && off + cfg[off] <= len; off += cfg[off]) {
        const uint8_t* d = cfg + off;
        const uint8_t n = d[0];
        const uint8_t type = d[1];

        if (type == usb::kDescInterface && n >= 9u) {
            if (finish_candidate()) return true;

            const uint8_t iface = d[2];
            const uint8_t alt   = d[3];
            const uint8_t cls   = d[5];
            const uint8_t sub   = d[6];
            const uint8_t proto = d[7];

            const bool std_bt = (cls == kClassWireless && sub == kSubClassRf && proto == kProtoBluetooth);
            const bool dev_bt = (info.dev_class == kClassWireless && iface == 0u);
            const bool vendor_bt = (iface == 0u &&
                                    (cls == kClassVendorSpec || info.dev_class == kClassVendorSpec) &&
                                    is_known_bt_vendor(info.vendor));

            in_candidate = (alt == 0u) && (std_bt || dev_bt || vendor_bt);
            cur = BtEndpoints{};
            cur.iface_num = iface;
        } else if (in_candidate && type == usb::kDescEndpoint && n >= 7u) {
            const uint8_t ep_addr = d[2];
            const uint8_t ep_num  = ep_addr & 0x0Fu;
            const bool    is_in   = (ep_addr & 0x80u) != 0u;
            const uint8_t ep_type = d[3] & 0x03u;
            const uint16_t max_pkt = static_cast<uint16_t>(abi::rd_le16(d + 4) & 0x07FFu);
            const uint8_t interval = d[6];

            if (ep_num == 0u || max_pkt == 0u) continue;

            if (ep_type == kEpTypeIntr && is_in && cur.ep_intr_in == 0u) {
                cur.ep_intr_in = ep_num;
                cur.max_pkt_intr = max_pkt;
                cur.intr_interval = interval ? interval : 1u;
            } else if (ep_type == kEpTypeBulk && is_in && cur.ep_bulk_in == 0u) {
                cur.ep_bulk_in = ep_num;
                cur.max_pkt_bulk_in = max_pkt;
            } else if (ep_type == kEpTypeBulk && !is_in && cur.ep_bulk_out == 0u) {
                cur.ep_bulk_out = ep_num;
                cur.max_pkt_bulk_out = max_pkt;
            }
        }
    }

    return finish_candidate();
}

bool UsbHciTransport::attach_usb_service(abi::IoRing& ring, uint32_t wait_ms) {
    if (usb_attached_) return true;
    usb_attached_ = usb::client_attach(ring, wait_ms);
    return usb_attached_;
}

bool UsbHciTransport::open_device(const abi::UsbDevInfo& info, const BtEndpoints& eps) {
    usb::UsbHcd* hcd = usb::client_open(info);
    if (!hcd) return false;

    if (!usb::client_claim(hcd, eps.iface_num, "bt-hci")) {
        usb::client_close(hcd);
        return false;
    }

    bool is_mtk = false;
    if (is_mediatek_usb_bt(info.vendor, info.product)) {
        if (!mtk_usb_setup_device(hcd, eps.iface_num, info.vendor, info.product)) {
            usb::client_close(hcd);
            return false;
        }
        is_mtk = true;
    }

    const usb::UsbDevice& dev = usb::client_device(hcd);
    const uint32_t max_buf = hcd->max_buf ? hcd->max_buf : 4096u;

    // Interrupt IN pipe (HCI Events)
    intr_pipe_ = usb::UsbPipe{};
    usb::usb_pipe_endpoint(&intr_pipe_, dev, eps.ep_intr_in, true, eps.max_pkt_intr);
    intr_pipe_.is_intr  = true;
    intr_pipe_.interval = eps.intr_interval;
    intr_pipe_.slots    = kIntrSlots;
    intr_pipe_.bufs     = kIntrSlots;
    intr_pipe_.buf_size = round_up_pow2(eps.max_pkt_intr, 64u, max_buf);
    if (!usb::usb_pipe_open(hcd, &intr_pipe_)) {
        usb::client_close(hcd);
        return false;
    }

    // Bulk IN pipe (HCI ACL RX)
    bulk_in_pipe_ = usb::UsbPipe{};
    usb::usb_pipe_endpoint(&bulk_in_pipe_, dev, eps.ep_bulk_in, true, eps.max_pkt_bulk_in);
    bulk_in_pipe_.slots    = kBulkInSlots;
    bulk_in_pipe_.bufs     = kBulkInSlots;
    bulk_in_pipe_.buf_size = round_up_pow2(eps.max_pkt_bulk_in, 512u, max_buf);
    if (!usb::usb_pipe_open(hcd, &bulk_in_pipe_)) {
        usb::client_close(hcd);
        return false;
    }

    // Bulk OUT pipe (HCI ACL TX)
    bulk_out_pipe_ = usb::UsbPipe{};
    usb::usb_pipe_endpoint(&bulk_out_pipe_, dev, eps.ep_bulk_out, false, eps.max_pkt_bulk_out);
    bulk_out_pipe_.slots    = kBulkOutSlots;
    bulk_out_pipe_.bufs     = kBulkOutSlots;
    bulk_out_pipe_.buf_size = round_up_pow2(1024u, 512u, max_buf);
    if (!usb::usb_pipe_open(hcd, &bulk_out_pipe_)) {
        usb::client_close(hcd);
        return false;
    }

    // Pre-queue IN transfers at endpoint max_pkt so exact-multiple packets complete immediately
    for (uint32_t i = 0; i < kIntrSlots; ++i) {
        (void)usb::usb_pipe_submit(hcd, &intr_pipe_, i, intr_pipe_.max_pkt);
    }

    hcd_        = hcd;
    dev_id_     = info.id;
    vendor_     = info.vendor;
    product_    = info.product;
    iface_num_  = eps.iface_num;
    tx_buf_idx_ = 0;
    evt_len_    = 0;
    acl_len_    = 0;
    is_mtk_     = is_mtk;
    up_         = true;
    // The Intel 7260 can stall HCI Reset with bulk IN already pending.
    // Its command replies arrive on the interrupt pipe until HCI is ready.
    if (vendor_ == 0x8087u && product_ == 0x07dcu) {
        if (!prepare_intel_7260()) {
            detach();
            return false;
        }
    } else {
        start_acl_rx();
    }
    return true;
}

size_t UsbHciTransport::intel_wait_event(uint16_t opcode, uint8_t event, uint8_t* reply, size_t cap) {
    const uint64_t deadline = usr::clock_us(usb::client_ring()) + 2000000u;
    do {
        const size_t size = poll_event(reply, cap);
        if (size >= 6 && reply[0] == 0x0f && abi::rd_le16(reply + 4) == opcode && reply[2]) return 0;
        if (size && reply[0] == event &&
            (event != 0x0e || (size >= 6 && abi::rd_le16(reply + 3) == opcode))) return size;
        if (size >= 6 && reply[0] == 0x0e && abi::rd_le16(reply + 3) == opcode && reply[5]) return 0;
        if (!size && is_up()) (void)usb::usb_pipe_wait(hcd_, &intr_pipe_, 5u);
    } while (is_up() && usr::clock_us(usb::client_ring()) < deadline);
    return 0;
}

size_t UsbHciTransport::intel_command(const uint8_t* cmd, size_t len, uint8_t event, uint8_t* reply, size_t cap) {
    if (len < 3 || !send_cmd(cmd, len)) return 0;
    return intel_wait_event(abi::rd_le16(cmd), event, reply, cap);
}

bool UsbHciTransport::prepare_intel_7260() {
    abi::IoRing& ring = usb::client_ring();
    const uint8_t reset[] = {0x03, 0x0c, 0x00};
    const uint8_t version[] = {0x05, 0xfc, 0x01, 0xff};
    uint8_t reply[257];
    if (intel_command(reset, sizeof(reset), 0x0e, reply, sizeof(reply)) < 6 || reply[5] ||
        intel_command(version, sizeof(version), 0x0e, reply, sizeof(reply)) != 15 || reply[5]) {
        usr::KlogLine(ring).s("usb-hci: Intel 7260 did not report its firmware version");
        return false;
    }
    if (reply[14]) {
        usr::KlogLine(ring).s("usb-hci: Intel 7260 firmware patch already active: 0x").x(reply[14], 2);
        return true;
    }

    char path[96];
    usr::fmt_buf(path, "/boot/ibt-hw-%x.%x.%x-fw-%x.%x.%x.%x.%x.bseq",
                 unsigned(reply[6]), unsigned(reply[7]), unsigned(reply[8]), unsigned(reply[9]),
                 unsigned(reply[10]), unsigned(reply[11]), unsigned(reply[12]), unsigned(reply[13]));
    const uint8_t* firmware = nullptr;
    size_t size = 0;
    if (!read_firmware_file(ring, path, &firmware, &size)) {
        usr::KlogLine(ring).s("usb-hci: missing Intel 7260 firmware patch ").s(path);
        return true;
    }

    const uint8_t enter[] = {0x11, 0xfc, 0x02, 0x01, 0x00};
    bool ok = intel_command(enter, sizeof(enter), 0x0e, reply, sizeof(reply)) >= 6 && !reply[5];
    const bool entered = ok;
    bool patched = false;
    for (size_t pos = 0; ok && pos < size;) {
        if (size - pos < 4 || firmware[pos] != 1u) {
            ok = false;
            break;
        }
        const uint8_t* cmd = firmware + ++pos;
        const size_t len = 3u + cmd[2];
        if (len > size - pos) {
            ok = false;
            break;
        }
        pos += len;
        const size_t ev_start = pos;
        size_t ev_count = 0;
        while (pos < size && firmware[pos] == 2u) {
            ++pos;
            if (size - pos < 2 || 2u + firmware[pos + 1] > size - pos) {
                ok = false;
                break;
            }
            pos += 2u + firmware[pos + 1];
            ++ev_count;
        }
        if (!ok || !ev_count || !send_cmd(cmd, len)) {
            ok = false;
            break;
        }
        const uint16_t opcode = abi::rd_le16(cmd);
        for (size_t epos = ev_start; ok && epos < pos;) {
            const uint8_t* expected = firmware + ++epos;
            const size_t expected_len = 2u + expected[1];
            epos += expected_len;
            const size_t got = intel_wait_event(opcode, expected[0], reply, sizeof(reply));
            ok = got == expected_len && __builtin_memcmp(reply, expected, got) == 0;
        }
        if (ok) patched |= opcode == 0xfc8eu;
    }
    usr::free(const_cast<uint8_t*>(firmware));
    if (!entered) {
        usr::KlogLine(ring).s("usb-hci: failed to enter Intel firmware download mode");
        return false;
    }
    const uint8_t exit[] = {0x11, 0xfc, 0x02, 0x00, static_cast<uint8_t>(ok && patched ? 2 : ok ? 0 : 1)};
    if (intel_command(exit, sizeof(exit), 0x0e, reply, sizeof(reply)) < 6 || reply[5]) {
        usr::KlogLine(ring).s("usb-hci: failed to exit Intel firmware download mode");
        return false;
    }
    if (!ok) {
        usr::KlogLine(ring).s("usb-hci: Intel 7260 firmware rejected, using ROM firmware");
        return true;
    }
    if (intel_command(version, sizeof(version), 0x0e, reply, sizeof(reply)) != 15 || reply[5] || !reply[14]) {
        usr::KlogLine(ring).s("usb-hci: Intel 7260 firmware patch did not activate");
        return false;
    }
    usr::KlogLine(ring).s("usb-hci: Intel 7260 firmware patch active: 0x").x(reply[14], 2);
    return true;
}

void UsbHciTransport::start_acl_rx() {
    if (!is_up() || bulk_in_pipe_.head != bulk_in_pipe_.tail) return;
    for (uint32_t i = 0; i < kBulkInSlots; ++i) {
        (void)usb::usb_pipe_submit(hcd_, &bulk_in_pipe_, i, bulk_in_pipe_.max_pkt);
    }
}

bool UsbHciTransport::probe() {
    if (up_) return check_present();
    if (!usb_attached_) return false;

    const uint32_t gen = usb::client_generation();
    if (gen == 0u || gen == last_gen_) return false;
    last_gen_ = gen;

    abi::UsbDevInfo info{};
    for (uint32_t id = 0; usb::client_next(id, &info); id = info.id) {
        usr::Vec<uint8_t> cfg;
        if (!usb::client_selected_config(info, &cfg)) continue;
        BtEndpoints eps{};
        if (!parse_bt_endpoints(info, cfg.data(), static_cast<uint16_t>(cfg.size()), &eps)) continue;
        if (open_device(info, eps)) return true;
    }
    return false;
}

bool UsbHciTransport::check_present() {
    if (!up_ || !hcd_) return false;
    if (!usb::client_present(dev_id_)) {
        detach();
        return false;
    }
    return true;
}

void UsbHciTransport::detach() {
    if (hcd_) {
        usb::client_close(hcd_);
        hcd_ = nullptr;
    }
    up_        = false;
    is_mtk_    = false;
    dev_id_    = 0;
    vendor_    = 0;
    product_   = 0;
    iface_num_ = 0;
    evt_len_   = 0;
    acl_len_   = 0;
}

void UsbHciTransport::reap_tx() {
    if (!hcd_) return;
    usb::UsbXfer x{};
    while (usb::usb_pipe_next(hcd_, &bulk_out_pipe_, &x)) {
        if (x.state == usb::XferState::kError) {
            if (!usb::client_present(dev_id_) || !usb::usb_pipe_recover(hcd_, &bulk_out_pipe_)) {
                detach();
                return;
            }
            break;
        }
    }
}

bool UsbHciTransport::send_cmd(const uint8_t* data, size_t len) {
    if (!up_ || !hcd_ || !data || len == 0u || len > 258u) return false;
    const usb::UsbDevice& dev = usb::client_device(hcd_);
    // USB Bluetooth HCI Class-Specific Request: bmRequestType=0x20, bRequest=0, wValue=0, wIndex=0
    const usb::SetupPacket setup = usb::make_setup(0x20u, 0x00u, 0x0000u, iface_num_,
                                                   static_cast<uint16_t>(len));
    const int32_t rc = hcd_->control_xfer(hcd_, dev.addr, dev.speed, dev.ep0_max_pkt,
                                          setup, const_cast<uint8_t*>(data),
                                          static_cast<uint16_t>(len));
    if (rc < 0) {
        (void)check_present();
        return false;
    }
    return true;
}

bool UsbHciTransport::send_acl(const uint8_t* data, size_t len) {
    if (!up_ || !hcd_ || !data || len == 0u || len > bulk_out_pipe_.buf_size) return false;
    reap_tx();
    if (!up_ || !hcd_) return false;

    if (bulk_out_pipe_.tail - bulk_out_pipe_.head >= bulk_out_pipe_.slots) {
        (void)usb::usb_pipe_wait(hcd_, &bulk_out_pipe_, 5u);
        reap_tx();
        if (!up_ || !hcd_ || bulk_out_pipe_.tail - bulk_out_pipe_.head >= bulk_out_pipe_.slots) {
            return false;
        }
    }

    const uint32_t buf_idx = tx_buf_idx_;
    uint8_t* dst = bulk_out_pipe_.data(buf_idx);
    for (size_t i = 0; i < len; ++i) dst[i] = data[i];

    if (!usb::usb_pipe_submit(hcd_, &bulk_out_pipe_, buf_idx, static_cast<uint32_t>(len))) {
        (void)check_present();
        return false;
    }
    tx_buf_idx_ = (tx_buf_idx_ + 1u) % bulk_out_pipe_.bufs;
    return true;
}

size_t UsbHciTransport::poll_event(uint8_t* buf, size_t cap) {
    if (!up_ || !hcd_ || !buf || cap == 0u) return 0u;

    usb::UsbXfer x{};
    while (usb::usb_pipe_next(hcd_, &intr_pipe_, &x)) {
        if (x.state != usb::XferState::kDone) {
            evt_len_ = 0;
            if (!usb::client_present(dev_id_) || !usb::usb_pipe_recover(hcd_, &intr_pipe_)) {
                detach();
                return 0u;
            }
            for (uint32_t i = 0; i < kIntrSlots; ++i) {
                (void)usb::usb_pipe_submit(hcd_, &intr_pipe_, i, intr_pipe_.max_pkt);
            }
            return 0u;
        }

        const uint8_t* src = intr_pipe_.data(x.buf);
        const uint32_t n = x.len;
        if (n > 0u) {
            if (evt_len_ + n <= sizeof(evt_buf_)) {
                for (uint32_t i = 0; i < n; ++i) evt_buf_[evt_len_ + i] = src[i];
                evt_len_ += n;
            } else {
                evt_len_ = 0; // Drop malformed overflow
            }
        }
        (void)usb::usb_pipe_submit(hcd_, &intr_pipe_, x.buf, intr_pipe_.max_pkt);

        if (evt_len_ >= 2u) {
            const size_t expected = 2u + static_cast<size_t>(evt_buf_[1]);
            if (evt_len_ >= expected) {
                const size_t out_len = expected <= cap ? expected : cap;
                for (size_t i = 0; i < out_len; ++i) buf[i] = evt_buf_[i];
                const size_t rem = evt_len_ - expected;
                for (size_t i = 0; i < rem; ++i) evt_buf_[i] = evt_buf_[expected + i];
                evt_len_ = rem;
                if (out_len >= 6u && buf[0] == 0x0Eu && buf[5] != 0u) {
                    usr::KlogLine(usb::client_ring()).s("usb-hci: cmd_complete op=0x")
                        .x(abi::rd_le16(buf + 3), 4).s(" status=0x").x(buf[5], 2);
                } else if (out_len >= 6u && buf[0] == 0x0Fu && buf[2] != 0u) {
                    usr::KlogLine(usb::client_ring()).s("usb-hci: cmd_status op=0x")
                        .x(abi::rd_le16(buf + 4), 4).s(" status=0x").x(buf[2], 2);
                }
                return out_len;
            }
        }
    }

    // Check if an already-buffered second event is complete
    if (evt_len_ >= 2u) {
        const size_t expected = 2u + static_cast<size_t>(evt_buf_[1]);
        if (evt_len_ >= expected) {
            const size_t out_len = expected <= cap ? expected : cap;
            for (size_t i = 0; i < out_len; ++i) buf[i] = evt_buf_[i];
            const size_t rem = evt_len_ - expected;
            for (size_t i = 0; i < rem; ++i) evt_buf_[i] = evt_buf_[expected + i];
            evt_len_ = rem;
            return out_len;
        }
    }
    return 0u;
}

size_t UsbHciTransport::poll_acl(uint8_t* buf, size_t cap) {
    if (!up_ || !hcd_ || !buf || cap == 0u) return 0u;

    usb::UsbXfer x{};
    while (usb::usb_pipe_next(hcd_, &bulk_in_pipe_, &x)) {
        if (x.state != usb::XferState::kDone) {
            acl_len_ = 0;
            if (!usb::client_present(dev_id_) || !usb::usb_pipe_recover(hcd_, &bulk_in_pipe_)) {
                detach();
                return 0u;
            }
            for (uint32_t i = 0; i < kBulkInSlots; ++i) {
                (void)usb::usb_pipe_submit(hcd_, &bulk_in_pipe_, i, bulk_in_pipe_.max_pkt);
            }
            return 0u;
        }

        const uint8_t* src = bulk_in_pipe_.data(x.buf);
        const uint32_t n = x.len;
        if (n > 0u) {
            if (acl_len_ + n <= sizeof(acl_buf_)) {
                for (uint32_t i = 0; i < n; ++i) acl_buf_[acl_len_ + i] = src[i];
                acl_len_ += n;
            } else {
                acl_len_ = 0;
            }
        }
        (void)usb::usb_pipe_submit(hcd_, &bulk_in_pipe_, x.buf, bulk_in_pipe_.max_pkt);

        if (acl_len_ >= 4u) {
            const size_t expected = 4u + static_cast<size_t>(abi::rd_le16(acl_buf_ + 2));
            if (expected > sizeof(acl_buf_)) {
                acl_len_ = 0;
                continue;
            }
            if (acl_len_ >= expected) {
                const size_t out_len = expected <= cap ? expected : cap;
                for (size_t i = 0; i < out_len; ++i) buf[i] = acl_buf_[i];
                const size_t rem = acl_len_ - expected;
                for (size_t i = 0; i < rem; ++i) acl_buf_[i] = acl_buf_[expected + i];
                acl_len_ = rem;
                return out_len;
            }
        }
    }

    if (acl_len_ >= 4u) {
        const size_t expected = 4u + static_cast<size_t>(abi::rd_le16(acl_buf_ + 2));
        if (expected <= sizeof(acl_buf_) && acl_len_ >= expected) {
            const size_t out_len = expected <= cap ? expected : cap;
            for (size_t i = 0; i < out_len; ++i) buf[i] = acl_buf_[i];
            const size_t rem = acl_len_ - expected;
            for (size_t i = 0; i < rem; ++i) acl_buf_[i] = acl_buf_[expected + i];
            acl_len_ = rem;
            return out_len;
        }
    }
    return 0u;
}

} // namespace bt
