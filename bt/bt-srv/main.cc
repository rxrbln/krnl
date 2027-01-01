// Freestanding Bluetooth userspace service (/dev/bt/hci0/{ctl,scan,status,devices,audio,hfp,sco,gamepad})
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/audio.h"
#include "abi/modinfo.h"
#include "bt/core/bt_types.h"
#include "bt/core/gatt.h"
#include "bt/core/hci.h"
#include "bt/core/l2cap.h"
#include "bt/core/sdp.h"
#include "bt/core/smp.h"
#include "bt/core/bond_store.h"
#include "common/file_position.h"
#include "bt/drivers/usb_hci.h"
#include "bt/drivers/uart_hci.h"

KRNL_MOD_NAME("bt-srv");
KRNL_MOD_ROLE("bt");
KRNL_MATCH_USB_CLASS("e0:01:01");
KRNL_MATCH_DT("brcm,bcm43438-bt");
KRNL_MATCH_DT("bcm-bt-uart");
#include "bt/profiles/a2dp.h"
#include "bt/profiles/hfp.h"
#include "bt/profiles/hid.h"
#include "common/klog.h"
#include "common/random.h"
#include "common/ring_client.h"

// Satisfy freestanding vtable deleting-destructor reference and placement-new
void operator delete(void*, size_t) noexcept {}
inline void* operator new(size_t, void* p) noexcept { return p; }

namespace {

usr::ShmVaMap g_shm;

char* map_client_shm(abi::IoRing& ring, uint32_t shm_id, uint32_t off, uint32_t len) {
    if (off > 4096u || len > 4096u - off) return nullptr;
    return g_shm.map(ring, shm_id);
}

bool starts_with(const char* s, size_t len, const char* pre) {
    size_t i = 0;
    while (pre[i] != '\0') {
        if (i >= len || s[i] != pre[i]) return false;
        ++i;
    }
    return true;
}

bool eq_str(const char* s, size_t len, const char* lit) {
    size_t i = 0;
    while (lit[i] != '\0') {
        if (i >= len || s[i] != lit[i]) return false;
        ++i;
    }
    return i == len;
}

const bt::Hci::Connection* connection_by_addr(const bt::Hci& hci, const bt::BdAddr& addr) {
    const bt::DeviceInfo* d = hci.find_device(addr);
    if (d && d->link_type == bt::LinkType::kLe) return hci.find_connection_by_addr(addr, d->addr_type);
    return hci.find_connection_by_addr(addr);
}

// Minimal USB HID Usage Page 0x07 -> PS/2 Set-1 scancode mapping for /dev/hidctl injection
uint8_t hid_to_ps2_set1(uint8_t usage, bool* extended) {
    *extended = false;
    switch (usage) {
        case 0x04: return 0x1E; // A
        case 0x05: return 0x30; // B
        case 0x06: return 0x2E; // C
        case 0x07: return 0x20; // D
        case 0x08: return 0x12; // E
        case 0x09: return 0x21; // F
        case 0x0A: return 0x22; // G
        case 0x0B: return 0x23; // H
        case 0x0C: return 0x17; // I
        case 0x0D: return 0x24; // J
        case 0x0E: return 0x25; // K
        case 0x0F: return 0x26; // L
        case 0x10: return 0x32; // M
        case 0x11: return 0x31; // N
        case 0x12: return 0x18; // O
        case 0x13: return 0x19; // P
        case 0x14: return 0x10; // Q
        case 0x15: return 0x13; // R
        case 0x16: return 0x1F; // S
        case 0x17: return 0x14; // T
        case 0x18: return 0x16; // U
        case 0x19: return 0x2F; // V
        case 0x1A: return 0x11; // W
        case 0x1B: return 0x2D; // X
        case 0x1C: return 0x15; // Y
        case 0x1D: return 0x2C; // Z
        case 0x1E: return 0x02; // 1
        case 0x1F: return 0x03; // 2
        case 0x20: return 0x04; // 3
        case 0x21: return 0x05; // 4
        case 0x22: return 0x06; // 5
        case 0x23: return 0x07; // 6
        case 0x24: return 0x08; // 7
        case 0x25: return 0x09; // 8
        case 0x26: return 0x0A; // 9
        case 0x27: return 0x0B; // 0
        case 0x28: return 0x1C; // Enter
        case 0x29: return 0x01; // Esc
        case 0x2A: return 0x0E; // Backspace
        case 0x2B: return 0x0F; // Tab
        case 0x2C: return 0x39; // Space
        case 0x2D: return 0x0C; // -
        case 0x2E: return 0x0D; // =
        case 0x2F: return 0x1A; // [
        case 0x30: return 0x1B; // ]
        case 0x31: return 0x2B; // Backslash
        case 0x33: return 0x27; // ;
        case 0x34: return 0x28; // '
        case 0x35: return 0x29; // `
        case 0x36: return 0x33; // ,
        case 0x37: return 0x34; // .
        case 0x38: return 0x35; // /
        case 0x4A: *extended = true; return 0x47; // Home
        case 0x4C: *extended = true; return 0x53; // Delete
        case 0x4D: *extended = true; return 0x4F; // End
        case 0x4F: *extended = true; return 0x4D; // Right
        case 0x50: *extended = true; return 0x4B; // Left
        case 0x51: *extended = true; return 0x50; // Down
        case 0x52: *extended = true; return 0x48; // Up
        case 0xE0: return 0x1D; // LCtrl
        case 0xE1: return 0x2A; // LShift
        case 0xE2: return 0x38; // LAlt
        case 0xE4: *extended = true; return 0x1D; // RCtrl
        case 0xE5: return 0x36; // RShift
        case 0xE6: *extended = true; return 0x38; // RAlt
        default: return 0;
    }
}

const char* a2dp_state_name(bt::A2dpState st) {
    switch (st) {
        case bt::A2dpState::kIdle:                return "idle";
        case bt::A2dpState::kDiscovering:         return "discovering";
        case bt::A2dpState::kGettingCapabilities: return "capabilities";
        case bt::A2dpState::kConfiguring:         return "configuring";
        case bt::A2dpState::kConfigured:          return "configured";
        case bt::A2dpState::kOpening:             return "opening";
        case bt::A2dpState::kOpen:                return "open";
        case bt::A2dpState::kStarting:            return "starting";
        case bt::A2dpState::kStreaming:           return "streaming";
        case bt::A2dpState::kSuspending:          return "suspending";
        case bt::A2dpState::kClosing:             return "closing";
        case bt::A2dpState::kAborting:            return "aborting";
    }
    return "unknown";
}

enum class PendingProfile : uint8_t {
    kNone = 0,
    kHid,
    kA2dp,
    kHfp,
};

// Simple lock-free single-threaded byte ring buffer for A2DP Sink & SCO PCM queues
template <size_t Cap>
struct ByteRing {
    uint8_t buf[Cap]{};
    size_t  head = 0;
    size_t  tail = 0;
    uint32_t overruns = 0;

    void reset() { head = tail = 0; }
    size_t used() const { return (head >= tail) ? (head - tail) : (Cap - tail + head); }
    size_t space() const { return (Cap - 1u) - used(); }

    size_t push(const uint8_t* data, size_t len) {
        size_t written = 0;
        for (size_t i = 0; i < len; ++i) {
            const size_t next = (head + 1u) % Cap;
            if (next == tail) {
                // Drop oldest byte on overrun so live audio stays low-latency
                tail = (tail + 1u) % Cap;
                ++overruns;
            }
            buf[head] = data[i];
            head = next;
            ++written;
        }
        return written;
    }

    size_t pop(uint8_t* out, size_t max_len) {
        size_t n = 0;
        while (n < max_len && tail != head) {
            out[n++] = buf[tail];
            tail = (tail + 1u) % Cap;
        }
        return n;
    }
};

struct BtService {
    abi::IoRing*         ring = nullptr;
    bt::UsbHciTransport  transport{};
    bt::UartHciTransport uart_transport{};
    bool                 using_uart = false;
    bt::Hci              hci{};
    bt::L2cap           l2cap{};
    bt::SmpManager      smp{};
    bt::SdpClient       sdp{};
    bt::GattClient      gatt{};
    bt::HidHost         hid{};
    bt::A2dpSource      a2dp{};
    bt::A2dpSink        a2dp_sink{};
    bt::Rfcomm          rfcomm{};
    bt::HfpUnit         hfp{};
    bt::CvsdCodec       cvsd{};
    bt::MsbcFramer      msbc{};

    // Active profile L2CAP / HCI handles
    uint16_t hid_conn_handle = 0;
    uint16_t hid_ctrl_cid = 0;
    uint16_t hid_intr_cid = 0;
    bool     hid_is_le = false;
    bool     hid_active = false;
    bool     xbox = false;
    bt::XboxPad pad{};
    uint32_t hid_events = 0;

    // BLE HOGP discovery state
    uint16_t hogp_svc_start = 0;
    uint16_t hogp_svc_end = 0;
    uint16_t hogp_cccd_handles[8]{};
    size_t   hogp_cccd_count = 0;
    size_t   hogp_cccd_idx = 0;

    // A2DP Source & Sink L2CAP handles
    uint16_t a2dp_conn_handle = 0;
    uint16_t a2dp_sig_cid = 0;
    uint16_t a2dp_media_cid = 0;

    uint16_t a2dp_sink_conn_handle = 0;
    uint16_t a2dp_sink_sig_cid = 0;
    uint16_t a2dp_sink_media_cid = 0;
    bool     a2dp_sink_listening = false;

    // HFP RFCOMM & SCO handles
    uint16_t hfp_conn_handle = 0;
    uint16_t hfp_l2cap_cid = 0;
    uint8_t  hfp_rfcomm_ch = 1;
    uint16_t sco_handle = 0;
    bool     sco_active = false;
    uint32_t sco_tx_pkts = 0;
    uint32_t sco_rx_pkts = 0;
    int16_t  sco_tx_pcm[120]{};
    size_t   sco_tx_pcm_len = 0;

    // snd-srv bridge state (/dev/snd/pcmC0D0p playback & /dev/snd/pcmC0D0c capture)
    bool     snd_bridge_enabled = true;
    bool     snd_capture_bridge = false;
    int32_t  snd_play_fd = -1;
    uint32_t snd_play_rate = 0;
    uint16_t snd_play_ch = 0;
    int32_t  snd_cap_fd = -1;
    uint32_t snd_bridged_frames = 0;
    uint32_t snd_bridge_underruns = 0;
    ByteRing<8192> sink_pcm_ring{};
    ByteRing<4096> sco_rx_ring{};

    // Pending profile connect after HCI link comes up
    PendingProfile pending_profile = PendingProfile::kNone;
    bt::BdAddr     pending_addr{};
    uint8_t        pending_hfp_ch = 1;

    // Optional /dev/hidctl injection fd
    int32_t  hidctl_fd = -1;

    // Residual PCM bytes across unaligned /bt/hci0/audio writes (4 bytes per 16-bit stereo frame)
    uint8_t  pcm_rem[4]{};
    size_t   pcm_rem_len = 0;

    // Scratch buffer for VFS read responses
    char     text_buf[4096]{};

    void init_stack(abi::IoRing* r) {
        ring = r;
        hci.set_transport(&transport);
        l2cap.attach(&hci);
        smp.attach(&hci, &l2cap);
        smp.set_random([](void* ctx, uint8_t* out, size_t len) {
            abi::IoRing& io = *static_cast<BtService*>(ctx)->ring;
            const bool ok = usr::wait_random(io, out, len);
            if (!ok) usr::KlogLine(io).s("[bt] no random numbers for pairing yet");
            return ok;
        }, this);
        sdp.attach(&l2cap);
        gatt.attach(&l2cap);

        bt::Hci::Callbacks hci_cb{};
        hci_cb.ctx = this;
        hci_cb.allow_incoming = [](void* ctx, const bt::BdAddr& addr) {
            auto* s = static_cast<BtService*>(ctx);
            if (!s->reconnect.allow(s->smp, addr)) return false;
            s->incoming = true;
            return true;
        };
        hci_cb.on_encrypted = [](void* ctx) {
            // Install HID listeners before HCI drains the first ACL packets.
            static_cast<BtService*>(ctx)->restore_profile();
        };
        hci_cb.on_ready = [](void* ctx) {
            auto* s = static_cast<BtService*>(ctx);
            char addr_str[18]{};
            bt::format_bdaddr(s->hci.local_addr(), addr_str);
            s->transport.start_acl_rx();
            s->restore_bonds(addr_str);
            usr::KlogLine(*s->ring).s("bt-srv: hci0 ready addr=").s(addr_str)
                .s(" acl_mtu=").u(s->hci.acl_mtu())
                .s(" le=").u(s->hci.le_supported() ? 1u : 0u);
        };
        hci_cb.on_connected = [](void* ctx, const bt::Hci::Connection& conn) {
            static_cast<BtService*>(ctx)->on_hci_connected(conn);
        };
        hci_cb.on_disconnected = [](void* ctx, uint16_t handle, uint8_t /*reason*/) {
            static_cast<BtService*>(ctx)->on_hci_disconnected(handle);
        };
        hci_cb.on_sco_request = [](void* ctx, const bt::BdAddr& peer, uint8_t /*link_type*/) {
            auto* s = static_cast<BtService*>(ctx);
            const bool is_msbc = (s->hfp.active_codec() == bt::HfpScoCodec::kMsbc);
            s->hci.accept_sco_connection(peer, is_msbc);
        };
        hci_cb.on_sco_connected = [](void* ctx, uint16_t handle, const bt::BdAddr& /*peer*/,
                                     uint8_t /*link_type*/, uint8_t air_mode) {
            auto* s = static_cast<BtService*>(ctx);
            s->sco_handle = handle;
            s->sco_active = true;
            s->sco_tx_pcm_len = 0;
            s->cvsd.reset();
            s->msbc.init();
            s->sco_rx_ring.reset();
            if (air_mode == 0x03u) {
                (void)s->hfp.select_codec(bt::HfpScoCodec::kMsbc);
            }
        };
        hci_cb.on_sco_rx = [](void* ctx, uint16_t handle, const uint8_t* data, size_t len) {
            static_cast<BtService*>(ctx)->on_sco_rx(handle, data, len);
        };
        hci.set_callbacks(hci_cb);

        bt::HidCallbacks hid_cb{};
        hid_cb.ctx = this;
        hid_cb.send_ctrl = [](void* ctx, const uint8_t* data, size_t len) -> bool {
            auto* s = static_cast<BtService*>(ctx);
            return s->hid_ctrl_cid != 0 && s->l2cap.send(s->hid_ctrl_cid, data, len);
        };
        hid_cb.send_intr = [](void* ctx, const uint8_t* data, size_t len) -> bool {
            auto* s = static_cast<BtService*>(ctx);
            return s->hid_intr_cid != 0 && s->l2cap.send(s->hid_intr_cid, data, len);
        };
        hid_cb.on_event = [](void* ctx, const bt::HidInputEvent& ev) {
            static_cast<BtService*>(ctx)->on_hid_event(ev);
        };
        hid.set_callbacks(hid_cb);

        gatt.set_notification_callback([](void* ctx, uint16_t conn_handle, uint16_t attr_handle,
                                          const uint8_t* data, size_t len) {
            auto* s = static_cast<BtService*>(ctx);
            if (s->hid_active && s->hid_is_le && conn_handle == s->hid_conn_handle) {
                s->hid.on_gatt_notification(attr_handle, data, len);
            }
        }, this);

        bt::A2dpCallbacks a2dp_cb{};
        a2dp_cb.ctx = this;
        a2dp_cb.send_sig = [](void* ctx, const uint8_t* data, size_t len) -> bool {
            auto* s = static_cast<BtService*>(ctx);
            return s->a2dp_sig_cid != 0 && s->l2cap.send(s->a2dp_sig_cid, data, len);
        };
        a2dp_cb.send_media = [](void* ctx, const uint8_t* data, size_t len) -> bool {
            auto* s = static_cast<BtService*>(ctx);
            return s->a2dp_media_cid != 0 && s->l2cap.send(s->a2dp_media_cid, data, len);
        };
        a2dp_cb.open_media_channel = [](void* ctx) -> bool {
            return static_cast<BtService*>(ctx)->open_a2dp_media();
        };
        a2dp_cb.close_media_channel = [](void* ctx) {
            auto* s = static_cast<BtService*>(ctx);
            if (s->a2dp_media_cid != 0) {
                s->l2cap.disconnect(s->a2dp_media_cid);
                s->a2dp_media_cid = 0;
            }
            s->close_snd_capture();
        };
        a2dp_cb.on_state_change = [](void* ctx, bt::A2dpState /*old_st*/, bt::A2dpState new_st) {
            auto* s = static_cast<BtService*>(ctx);
            if (new_st != bt::A2dpState::kStreaming) {
                s->close_snd_capture();
            }
        };
        a2dp.set_callbacks(a2dp_cb);

        bt::A2dpSinkCallbacks sink_cb{};
        sink_cb.ctx = this;
        sink_cb.send_sig = [](void* ctx, const uint8_t* data, size_t len) -> bool {
            auto* s = static_cast<BtService*>(ctx);
            return s->a2dp_sink_sig_cid != 0 && s->l2cap.send(s->a2dp_sink_sig_cid, data, len);
        };
        sink_cb.on_pcm = [](void* ctx, const int16_t* pcm, size_t num_frames,
                            uint32_t sample_rate, uint8_t channels) {
            static_cast<BtService*>(ctx)->on_a2dp_sink_pcm(pcm, num_frames, sample_rate, channels);
        };
        sink_cb.close_media_channel = [](void* ctx) {
            auto* s = static_cast<BtService*>(ctx);
            if (s->a2dp_sink_media_cid != 0) {
                s->l2cap.disconnect(s->a2dp_sink_media_cid);
                s->a2dp_sink_media_cid = 0;
            }
            s->close_snd_playback();
        };
        sink_cb.on_state_change = [](void* ctx, bt::A2dpState /*old_st*/, bt::A2dpState new_st) {
            auto* s = static_cast<BtService*>(ctx);
            if (new_st != bt::A2dpState::kStreaming) {
                s->close_snd_playback();
            }
        };
        a2dp_sink.set_callbacks(sink_cb);

        bt::RfcommCallbacks rf_cb{};
        rf_cb.ctx = this;
        rf_cb.send_l2cap = [](void* ctx, const uint8_t* data, size_t len) -> bool {
            auto* s = static_cast<BtService*>(ctx);
            return s->hfp_l2cap_cid != 0 && s->l2cap.send(s->hfp_l2cap_cid, data, len);
        };
        rf_cb.on_dlc_open = [](void* ctx, uint8_t /*dlci*/, uint8_t ch) {
            auto* s = static_cast<BtService*>(ctx);
            s->hfp_rfcomm_ch = ch;
            s->hfp.start_slc();
        };
        rf_cb.on_dlc_data = [](void* ctx, uint8_t /*dlci*/, const uint8_t* data, size_t len) {
            static_cast<BtService*>(ctx)->hfp.on_rfcomm_data(data, len);
        };
        rf_cb.on_dlc_close = [](void* ctx, uint8_t /*dlci*/) {
            auto* s = static_cast<BtService*>(ctx);
            s->hfp.reset();
            s->sco_active = false;
            s->sco_handle = 0;
            s->close_snd_playback();
        };
        rfcomm.set_callbacks(rf_cb);

        bt::HfpCallbacks hfp_cb{};
        hfp_cb.ctx = this;
        hfp_cb.send_at = [](void* ctx, const char* data, size_t len) -> bool {
            auto* s = static_cast<BtService*>(ctx);
            return s->rfcomm.send_data(reinterpret_cast<const uint8_t*>(data), len);
        };
        hfp_cb.on_codec_selected = [](void* ctx, bt::HfpScoCodec codec) {
            auto* s = static_cast<BtService*>(ctx);
            if (codec == bt::HfpScoCodec::kMsbc) s->msbc.init();
            else s->cvsd.reset();
        };
        hfp.set_callbacks(hfp_cb);
    }

    using Store = bt::BondStore;
    bt::ClassicReconnect reconnect{};
    bool incoming = false, accept_hid = false;
    char path[48]{}, tmp[48]{};
    unsigned saved = 0;
    bool writable = false;
    usr::FileReader reader{};

    int32_t attributes_id = 0;
    const abi::FileAttributes* attributes = nullptr;

    // kFileControl provides ownership and full modes on both tmpfs and ext2.
    int32_t private_file(const char* name) {
        if (!attributes) {
            if (attributes_id <= 0)
                attributes_id = usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096, 0, 316));
            if (attributes_id <= 0) return abi::kErrNoMem;
            attributes = reinterpret_cast<const abi::FileAttributes*>(usr::shm_map(*ring, attributes_id, 4096));
            if (!attributes) return abi::kErrNoMem;
        }
        auto q = usr::make_sqe(abi::OpCode::kFileControl, 0, reinterpret_cast<uintptr_t>(name),
                               usr::cstr_len(name), static_cast<uint32_t>(abi::FileControl::kLstat), 317);
        q.aux[0] = attributes_id;
        int32_t rc = usr::call_service(*ring, q);
        if (rc < 0) return rc;
        if (!rc || attributes->uid || attributes->mode != 0100600 || attributes->links != 1)
            return abi::kErrPerm;
        return 0;
    }

    int32_t file_op(abi::OpCode op, const char* name) {
        auto q = usr::make_sqe(op, 0, reinterpret_cast<uintptr_t>(name), usr::cstr_len(name), 0, 314);
        if (op == abi::OpCode::kRename) {
            q.aux[0] = reinterpret_cast<uintptr_t>(path);
            q.aux[1] = usr::cstr_len(path);
        }
        return usr::call_service(*ring, q);
    }

    bool close_file(int32_t fd) {
        return usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kClose, fd, 0, 0, 0, 315)) == 0;
    }

    bool load() {
        Store store{};
        int32_t rc = private_file(path);
        if (rc == abi::kErrNoEnt) return true;
        if (rc || attributes->size > sizeof(store.bytes)) return false;
        const size_t size = attributes->size;
        int32_t fd = usr::p9_open(*ring, path, abi::kOpenRead);
        if (fd < 0) return false;
        size_t pos = 0;
        while (pos < size) {
            int32_t n = reader.read(*ring, fd, reinterpret_cast<char*>(store.bytes + pos), size - pos);
            if (n <= 0) break;
            pos += n;
        }
        return close_file(fd) && pos == size &&
               store.decode(pos, smp, hci.local_addr(), reconnect.peer, reconnect.profile);
    }

    bool sync_file(int32_t fd) {
        auto q = usr::make_sqe(abi::OpCode::kFileControl, fd, 0, 0,
                               static_cast<uint32_t>(abi::FileControl::kSync), 318);
        q.aux[0] = attributes_id;
        return usr::call_service(*ring, q) == 0;
    }

    bool save() {
        if (!writable) return false;
        Store store{};
        size_t len = store.encode(smp, hci.local_addr(), reconnect.peer, reconnect.profile);
        file_op(abi::OpCode::kUnlink, tmp);
        int32_t fd = usr::p9_open(*ring, tmp, abi::kOpenWrite | abi::kOpenCreate |
            abi::kOpenExclusive | abi::kCreateMode | (0600u << abi::kCreateModeShift));
        if (fd < 0) return false;
        // Flush data before replacing the previous file. Flush the rename
        // too, since ext2 can defer metadata writes past a service restart.
        bool renamed = private_file(tmp) == 0 &&
                       usr::write_all(*ring, fd, reinterpret_cast<char*>(store.bytes), len) &&
                       sync_file(fd) && file_op(abi::OpCode::kRename, tmp) == 0;
        bool ok = renamed && sync_file(fd);
        if (!close_file(fd)) ok = false;
        if (!renamed) file_op(abi::OpCode::kUnlink, tmp);
        return ok;
    }

    void restore_bonds(const char* addr) {
        smp.clear_bonds();
        reconnect = {};
        incoming = accept_hid = false;
        usr::fmt_buf(path, "/etc/bt-%s.bonds", addr);
        usr::fmt_buf(tmp, "/etc/bt-%s.new", addr);
        writable = !hci.local_addr().is_zero() && load();
        if (!writable) usr::KlogLine(*ring).s("bt-srv: cannot load private bond file");
        saved = smp.revision();
        reconnect.listen(hci, smp);
    }

    bool flush_bonds() {
        saved = smp.revision();
        reconnect.listen(hci, smp);
        if (save()) return true;
        usr::KlogLine(*ring).s("bt-srv: bond update not persisted");
        return false;
    }

    void maintain_bonds() {
        if (saved != smp.revision()) flush_bonds();
        restore_profile();
    }

    void restore_profile() {
        if (!reconnect.ready(hci, smp)) return;
        accept_hid = incoming && reconnect.profile != Store::Audio;
        if (accept_hid) usr::KlogLine(*ring).s("bt-srv: encrypted reconnect, waiting for HID channels");
        incoming = false;
        char addr[18]{}, cmd[32]{};
        bt::format_bdaddr(reconnect.peer, addr);
        size_t len = usr::fmt_buf(cmd, "%s %s", reconnect.profile == Store::Hid ? "hid" :
                                  reconnect.profile == Store::Xbox ? "xbox" : "a2dp", addr);
        if (!handle_ctl_cmd(cmd, len)) usr::KlogLine(*ring).s("bt-srv: profile restore failed");
    }

    bool control(const char* raw, size_t len) {
        if (!handle_ctl_cmd(raw, len, true)) return false;
        Store::Profile p = starts_with(raw, len, "hid ") ? Store::Hid :
                           starts_with(raw, len, "xbox ") ? Store::Xbox :
                           starts_with(raw, len, "a2dp ") ? Store::Audio : Store::None;
        size_t off = p == Store::Hid ? 4 : 5;
        bt::BdAddr addr{};
        if (p != Store::None && len >= off + 17 && bt::parse_bdaddr(raw + off, addr)) {
            reconnect.peer = addr;
            reconnect.profile = p;
            reconnect.pending = bt::ClassicReconnect::idle;
            if (smp.find_bond(addr, false)) flush_bonds();
        }
        return true;
    }

    void reset_profiles() {
        smp.clear_bonds();
        saved = smp.revision();
        writable = false;
        reconnect = {};
        incoming = accept_hid = false;
        hid_conn_handle = 0;
        hid_ctrl_cid = 0;
        hid_intr_cid = 0;
        hid_is_le = false;
        xbox = false;
        pad = {};
        hid_active = false;
        hogp_svc_start = 0;
        hogp_svc_end = 0;
        hogp_cccd_count = 0;
        hogp_cccd_idx = 0;
        hid.reset();
        hid.clear_gatt_handles();

        a2dp_conn_handle = 0;
        a2dp_sig_cid = 0;
        a2dp_media_cid = 0;
        pcm_rem_len = 0;
        a2dp.reset();

        a2dp_sink_conn_handle = 0;
        a2dp_sink_sig_cid = 0;
        a2dp_sink_media_cid = 0;
        a2dp_sink_listening = false;
        a2dp_sink.reset();
        sink_pcm_ring.reset();

        hfp_conn_handle = 0;
        hfp_l2cap_cid = 0;
        sco_handle = 0;
        sco_active = false;
        sco_tx_pcm_len = 0;
        rfcomm.reset();
        hfp.reset();
        cvsd.reset();
        msbc.init();
        sco_rx_ring.reset();

        close_snd_playback();
        close_snd_capture();

        pending_profile = PendingProfile::kNone;
    }

    void on_hci_connected(const bt::Hci::Connection& conn) {
        if (reconnect.connected(hci, smp, conn)) {
            pending_profile = PendingProfile::kNone;
            return;
        }
        if (pending_profile != PendingProfile::kNone && conn.peer == pending_addr) {
            const PendingProfile prof = pending_profile;
            pending_profile = PendingProfile::kNone;
            if (prof == PendingProfile::kHid) {
                start_hid_on_conn(conn);
            } else if (prof == PendingProfile::kA2dp) {
                start_a2dp_on_conn(conn);
            } else if (prof == PendingProfile::kHfp) {
                start_hfp_on_conn(conn, pending_hfp_ch);
            }
        }
    }

    void on_hci_disconnected(uint16_t handle) {
        if (reconnect.pending == handle) reconnect.pending = bt::ClassicReconnect::idle;
        gatt.on_disconnect(handle);
        if (hid_conn_handle == handle) {
            accept_hid = false;
            hid_conn_handle = 0;
            hid_ctrl_cid = 0;
            hid_intr_cid = 0;
            hid_active = false;
            hid_is_le = false;
            xbox = false;
            pad = {};
            hid.reset();
            hid.clear_gatt_handles();
        }
        if (a2dp_conn_handle == handle) {
            a2dp_conn_handle = 0;
            a2dp_sig_cid = 0;
            a2dp_media_cid = 0;
            pcm_rem_len = 0;
            a2dp.reset();
            close_snd_capture();
        }
        if (a2dp_sink_conn_handle == handle) {
            a2dp_sink_conn_handle = 0;
            a2dp_sink_sig_cid = 0;
            a2dp_sink_media_cid = 0;
            a2dp_sink.reset();
            close_snd_playback();
        }
        if (hfp_conn_handle == handle) {
            hfp_conn_handle = 0;
            hfp_l2cap_cid = 0;
            rfcomm.reset();
            hfp.reset();
        }
        if (sco_active && sco_handle == handle) {
            sco_handle = 0;
            sco_active = false;
            sco_tx_pcm_len = 0;
            close_snd_playback();
        }
    }

    // --- snd-srv Audio Bridge Helpers ---

    bool ensure_snd_playback(uint32_t rate, uint16_t channels) {
        if (!ring || !snd_bridge_enabled || rate == 0u || channels == 0u) return false;
        if (snd_play_fd >= 0 && snd_play_rate == rate && snd_play_ch == channels) return true;
        close_snd_playback();
        snd_play_fd = usr::p9_open(*ring, "/dev/snd/pcmC0D0p", abi::kOpenWrite);
        if (snd_play_fd < 0) return false;
        abi::PcmParams params{rate, channels, 16u};
        abi::Sqe sqe = usr::make_sqe(
            abi::OpCode::kWrite, static_cast<uint32_t>(snd_play_fd),
            reinterpret_cast<uintptr_t>(&params), sizeof(params), 0, 320);
        sqe.offset = abi::kPcmParams;
        const int32_t rc = usr::ring_call(*ring, sqe);
        if (rc < 0) {
            close_snd_playback();
            return false;
        }
        snd_play_rate = rate;
        snd_play_ch = channels;
        return true;
    }

    void close_snd_playback() {
        if (snd_play_fd >= 0 && ring) {
            usr::ring_call(*ring, usr::make_sqe(
                abi::OpCode::kClose, static_cast<uint32_t>(snd_play_fd), 0, 0, 0, 321));
        }
        snd_play_fd = -1;
        snd_play_rate = 0;
        snd_play_ch = 0;
    }

    void bridge_pcm_to_snd(const int16_t* pcm, size_t num_frames, uint32_t rate, uint16_t channels) {
        if (!snd_bridge_enabled || !pcm || num_frames == 0u) return;
        if (!ensure_snd_playback(rate, channels)) {
            ++snd_bridge_underruns;
            return;
        }
        const size_t bytes = num_frames * static_cast<size_t>(channels) * 2u;
        const int32_t rc = usr::ring_call(*ring, usr::make_sqe(
            abi::OpCode::kWrite, static_cast<uint32_t>(snd_play_fd),
            reinterpret_cast<uintptr_t>(pcm), static_cast<uint32_t>(bytes), 0, 322));
        if (rc < 0) {
            ++snd_bridge_underruns;
            close_snd_playback();
        } else {
            snd_bridged_frames += static_cast<uint32_t>(num_frames);
        }
    }

    void close_snd_capture() {
        if (snd_cap_fd >= 0 && ring) {
            usr::ring_call(*ring, usr::make_sqe(
                abi::OpCode::kClose, static_cast<uint32_t>(snd_cap_fd), 0, 0, 0, 323));
        }
        snd_cap_fd = -1;
    }

    void poll_snd_capture_bridge() {
        if (!snd_capture_bridge || !a2dp.is_streaming() || !ring) return;
        if (snd_cap_fd < 0) {
            snd_cap_fd = usr::p9_open(*ring, "/dev/snd/pcmC0D0c", abi::kOpenRead);
            if (snd_cap_fd < 0) return;
        }
        int16_t cap_buf[256]{}; // 128 stereo frames
        const int32_t got = usr::ring_call(*ring, usr::make_sqe(
            abi::OpCode::kRead, static_cast<uint32_t>(snd_cap_fd),
            reinterpret_cast<uintptr_t>(cap_buf), sizeof(cap_buf), 0, 324));
        if (got > 0) {
            const size_t frames = static_cast<size_t>(got) / 4u;
            if (frames > 0u) (void)a2dp.write_pcm(cap_buf, frames);
        } else if (got < 0) {
            close_snd_capture();
        }
    }

    void on_a2dp_sink_pcm(const int16_t* pcm, size_t num_frames, uint32_t sample_rate, uint8_t channels) {
        if (!pcm || num_frames == 0u || channels == 0u) return;
        const size_t bytes = num_frames * static_cast<size_t>(channels) * 2u;
        sink_pcm_ring.push(reinterpret_cast<const uint8_t*>(pcm), bytes);
        bridge_pcm_to_snd(pcm, num_frames, sample_rate, channels);
    }

    bool start_a2dp_sink_listen() {
        a2dp_sink_listening = true;
        bt::L2capCallbacks cb{};
        cb.ctx = this;
        cb.on_open = [](void* ctx, uint16_t cid, uint16_t handle, uint16_t /*psm*/, uint16_t remote_mtu) {
            auto* s = static_cast<BtService*>(ctx);
            if (s->a2dp_sink_sig_cid == 0u) {
                s->a2dp_sink_conn_handle = handle;
                s->a2dp_sink_sig_cid = cid;
                s->a2dp_sink.reset();
            } else if (s->a2dp_sink_media_cid == 0u && s->a2dp_sink_conn_handle == handle) {
                s->a2dp_sink_media_cid = cid;
                s->a2dp_sink.on_media_connected(remote_mtu);
            }
        };
        cb.on_data = [](void* ctx, uint16_t cid, const uint8_t* data, size_t len) {
            auto* s = static_cast<BtService*>(ctx);
            if (cid == s->a2dp_sink_sig_cid) {
                s->a2dp_sink.on_sig_pdu(data, len);
            } else if (cid == s->a2dp_sink_media_cid) {
                (void)s->a2dp_sink.on_media_pdu(data, len);
            }
        };
        cb.on_close = [](void* ctx, uint16_t cid) {
            auto* s = static_cast<BtService*>(ctx);
            if (cid == s->a2dp_sink_media_cid) {
                s->a2dp_sink_media_cid = 0;
                s->a2dp_sink.on_media_disconnected();
                s->close_snd_playback();
            } else if (cid == s->a2dp_sink_sig_cid) {
                s->a2dp_sink_sig_cid = 0;
                s->a2dp_sink.reset();
                s->close_snd_playback();
            }
        };
        return l2cap.register_psm(bt::kPsmAvdtp, cb);
    }

    // --- HFP Profile & SCO Audio ---

    bool start_hfp_on_conn(const bt::Hci::Connection& conn, uint8_t rfcomm_ch) {
        rfcomm.reset();
        hfp.reset();
        hfp_conn_handle = conn.handle;
        hfp_rfcomm_ch = (rfcomm_ch >= 1u && rfcomm_ch <= 30u) ? rfcomm_ch : 1u;

        bt::L2capCallbacks cb{};
        cb.ctx = this;
        cb.on_open = [](void* ctx, uint16_t cid, uint16_t /*h*/, uint16_t /*psm*/, uint16_t /*mtu*/) {
            auto* s = static_cast<BtService*>(ctx);
            s->hfp_l2cap_cid = cid;
            s->rfcomm.connect_channel(s->hfp_rfcomm_ch);
        };
        cb.on_data = [](void* ctx, uint16_t /*cid*/, const uint8_t* data, size_t len) {
            static_cast<BtService*>(ctx)->rfcomm.on_l2cap_data(data, len);
        };
        cb.on_close = [](void* ctx, uint16_t /*cid*/) {
            auto* s = static_cast<BtService*>(ctx);
            s->hfp_l2cap_cid = 0;
            s->rfcomm.reset();
            s->hfp.reset();
        };
        hfp_l2cap_cid = l2cap.connect(conn.handle, bt::kPsmRfcomm, bt::L2cap::kDefaultMtu, cb);
        return hfp_l2cap_cid != 0;
    }

    void on_sco_rx(uint16_t handle, const uint8_t* data, size_t len) {
        if (!sco_active || handle != sco_handle || !data || len == 0u) return;
        ++sco_rx_pkts;
        if (hfp.active_codec() == bt::HfpScoCodec::kMsbc) {
            msbc.feed_rx(data, len, [](void* ctx, const int16_t* pcm, size_t n) {
                auto* s = static_cast<BtService*>(ctx);
                s->sco_rx_ring.push(reinterpret_cast<const uint8_t*>(pcm), n * 2u);
                s->bridge_pcm_to_snd(pcm, n, 16000u, 1u);
            }, this);
        } else {
            int16_t pcm[256]{};
            const size_t n = (len < 256u) ? len : 256u;
            const size_t decoded = cvsd.decode(data, n, pcm);
            if (decoded > 0u) {
                sco_rx_ring.push(reinterpret_cast<const uint8_t*>(pcm), decoded * 2u);
                bridge_pcm_to_snd(pcm, decoded, 8000u, 1u);
            }
        }
    }

    int32_t handle_sco_write(const uint8_t* data, size_t len) {
        if (!sco_active || sco_handle == 0u) return abi::kErrInval;
        const size_t samples = len / 2u;
        if (samples == 0u) return 0;

        if (hfp.active_codec() == bt::HfpScoCodec::kMsbc) {
            for (size_t i = 0; i < samples; ++i) {
                const int16_t s = static_cast<int16_t>(static_cast<uint16_t>(data[i * 2u]) |
                                                       (static_cast<uint16_t>(data[i * 2u + 1u]) << 8));
                sco_tx_pcm[sco_tx_pcm_len++] = s;
                if (sco_tx_pcm_len == bt::MsbcFramer::kSamplesPerPkt) {
                    uint8_t pkt[bt::MsbcFramer::kH2PacketLen]{};
                    if (msbc.encode_packet(sco_tx_pcm, pkt)) {
                        if (hci.send_sco(sco_handle, pkt, sizeof(pkt))) ++sco_tx_pkts;
                    }
                    sco_tx_pcm_len = 0;
                }
            }
        } else {
            size_t done = 0;
            while (done < samples) {
                const size_t batch = (samples - done < 60u) ? (samples - done) : 60u;
                int16_t in_pcm[60]{};
                uint8_t out_cvsd[60]{};
                for (size_t i = 0; i < batch; ++i) {
                    const size_t boff = (done + i) * 2u;
                    in_pcm[i] = static_cast<int16_t>(static_cast<uint16_t>(data[boff]) |
                                                     (static_cast<uint16_t>(data[boff + 1u]) << 8));
                }
                const size_t enc = cvsd.encode(in_pcm, batch, out_cvsd);
                if (enc > 0u && hci.send_sco(sco_handle, out_cvsd, enc)) ++sco_tx_pkts;
                done += batch;
            }
        }
        return static_cast<int32_t>(samples * 2u);
    }

    void inject_hidctl(const char* cmd, size_t len) {
        if (!ring) return;
        if (hidctl_fd < 0) {
            hidctl_fd = usr::p9_open(*ring, "/dev/hidctl", abi::kOpenWrite);
        }
        if (hidctl_fd < 0) return;
        const int32_t rc = usr::ring_call(*ring, usr::make_sqe(
            abi::OpCode::kWrite, static_cast<uint32_t>(hidctl_fd),
            reinterpret_cast<uintptr_t>(cmd), static_cast<uint32_t>(len), 0, 310));
        if (rc < 0) {
            usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(hidctl_fd), 0, 0, 0, 311));
            hidctl_fd = -1;
        }
    }

    void on_hid_event(const bt::HidInputEvent& ev) {
        ++hid_events;
        if (ev.kind == bt::HidEventKind::kKey) {
            bool ext = false;
            const uint8_t sc = hid_to_ps2_set1(ev.keycode, &ext);
            if (sc == 0) return;
            char cmd[32];
            const uint8_t code = ev.pressed ? sc : static_cast<uint8_t>(sc | 0x80u);
            const size_t p = ext ? usr::fmt_buf(cmd, "sc e0 %02x\n", static_cast<unsigned>(code))
                                 : usr::fmt_buf(cmd, "sc %02x\n", static_cast<unsigned>(code));
            inject_hidctl(cmd, p);
        } else if (ev.kind == bt::HidEventKind::kMouse) {
            // Convert relative dx, dy (HID: +Y is down; PS/2: +Y is up) into 3-byte PS/2 mouse packet
            const int16_t dx = ev.dx;
            const int16_t dy = static_cast<int16_t>(-ev.dy);
            uint8_t b0 = 0x08u | (ev.buttons & 0x07u);
            if (dx < 0) b0 |= 0x10u;
            if (dy < 0) b0 |= 0x20u;
            const uint8_t b1 = static_cast<uint8_t>(dx & 0xFF);
            const uint8_t b2 = static_cast<uint8_t>(dy & 0xFF);
            char cmd[32];
            const size_t p = usr::fmt_buf(cmd, "ms %02x %02x %02x\n",
                                          static_cast<unsigned>(b0), static_cast<unsigned>(b1), static_cast<unsigned>(b2));
            inject_hidctl(cmd, p);
        }
    }

    // --- HID Profile Attachment (Classic L2CAP & BLE HOGP) ---

    bt::L2capCallbacks hid_interrupt_callbacks() {
        bt::L2capCallbacks cb{};
        cb.ctx = this;
        cb.on_open = [](void* ctx, uint16_t cid, uint16_t, uint16_t, uint16_t) {
            auto* s = static_cast<BtService*>(ctx);
            s->hid_intr_cid = cid;
            const auto* ctrl = s->l2cap.find_channel(s->hid_ctrl_cid);
            s->hid_active = ctrl && ctrl->state == bt::L2cap::ChannelState::kOpen;
        };
        cb.on_data = [](void* ctx, uint16_t cid, const uint8_t* data, size_t len) {
            auto* s = static_cast<BtService*>(ctx);
            if (cid != s->hid_intr_cid || !s->hid_active) return;
            if (s->xbox) {
                if (s->pad.receive(data, len)) ++s->hid_events;
                return;
            }
            s->hid.on_l2cap_intr(data, len);
        };
        cb.on_close = [](void* ctx, uint16_t cid) {
            auto* s = static_cast<BtService*>(ctx);
            if (cid != s->hid_intr_cid) return; // a newer channel has taken its place, here and below
            s->hid_intr_cid = 0;
            s->hid_active = false;
            if (!s->accept_hid && s->hid_ctrl_cid) s->l2cap.disconnect(s->hid_ctrl_cid);
        };
        return cb;
    }

    bool start_hid_on_conn(const bt::Hci::Connection& conn, bool as_xbox = false) {
        if (as_xbox && conn.link_type != bt::LinkType::kBrEdr) return false;
        // The service owns a single HID profile. Do not redirect live channels
        // to another device or switch a gamepad into the boot input decoder.
        if ((xbox || as_xbox) && (hid_active || hid_ctrl_cid || hid_intr_cid))
            return xbox == as_xbox && hid_conn_handle == conn.handle && hid_active;
        xbox = as_xbox;
        pad = {};
        hid.reset();
        hid.clear_gatt_handles();
        hid_conn_handle = conn.handle;
        hid_is_le = (conn.link_type == bt::LinkType::kLe);
        hid_active = false;

        if (!hid_is_le) {
            bt::L2capCallbacks ctrl_cb{};
            ctrl_cb.ctx = this;
            ctrl_cb.on_open = [](void* ctx, uint16_t cid, uint16_t handle, uint16_t, uint16_t) {
                auto* s = static_cast<BtService*>(ctx);
                s->hid_ctrl_cid = cid;
                if (!s->xbox) s->hid.set_protocol(bt::HidProtocol::kBoot);
                if (!s->accept_hid) {
                    // Finish configuring control before opening interrupt (HID 1.1.2 §5.2.2).
                    s->hid_intr_cid = s->l2cap.connect(handle, bt::kPsmHidIntr, bt::L2cap::kDefaultMtu,
                                                       s->hid_interrupt_callbacks());
                    if (!s->hid_intr_cid) s->l2cap.disconnect(cid);
                } else {
                    const auto* intr = s->l2cap.find_channel(s->hid_intr_cid);
                    s->hid_active = intr && intr->state == bt::L2cap::ChannelState::kOpen;
                }
            };
            ctrl_cb.on_data = [](void* ctx, uint16_t /*cid*/, const uint8_t* data, size_t len) {
                auto* s = static_cast<BtService*>(ctx);
                if (!s->xbox) s->hid.on_l2cap_ctrl(data, len);
            };
            ctrl_cb.on_close = [](void* ctx, uint16_t cid) {
                auto* s = static_cast<BtService*>(ctx);
                if (cid != s->hid_ctrl_cid) return;
                s->hid_ctrl_cid = 0;
                s->hid_active = false;
            };

            if (accept_hid) {
                // A reconnecting HID device opens its own control and interrupt
                // channels. Simultaneous outgoing requests can collide with them.
                auto intr_cb = hid_interrupt_callbacks();
                ctrl_cb.accept = intr_cb.accept = [](void* ctx, uint16_t h, uint16_t) {
                    auto* s = static_cast<BtService*>(ctx);
                    auto* c = s->hci.find_connection(h);
                    return s->accept_hid && h == s->hid_conn_handle && c && c->encrypted &&
                           c->link_type == bt::LinkType::kBrEdr && s->reconnect.allow(s->smp, c->peer);
                };
                return l2cap.register_psm(bt::kPsmHidCtrl, ctrl_cb) &&
                       l2cap.register_psm(bt::kPsmHidIntr, intr_cb);
            }
            hid_ctrl_cid = l2cap.connect(conn.handle, bt::kPsmHidCtrl, bt::L2cap::kDefaultMtu, ctrl_cb);
            return hid_ctrl_cid != 0;
        }

        // BLE HOGP: discover primary services -> HID Service 0x1812 -> characteristics -> CCCDs
        hogp_svc_start = 0;
        hogp_svc_end = 0;
        hogp_cccd_count = 0;
        hogp_cccd_idx = 0;
        return gatt.discover_primary_services(conn.handle,
            [](void* ctx, uint16_t h, const bt::GattService* svcs, size_t count, bool ok) {
                auto* s = static_cast<BtService*>(ctx);
                if (!ok) return;
                for (size_t i = 0; i < count; ++i) {
                    if (!svcs[i].is_uuid128 && svcs[i].uuid16 == bt::kUuidGattHidSvc) {
                        s->hogp_svc_start = svcs[i].start_handle;
                        s->hogp_svc_end = svcs[i].end_handle;
                        s->gatt.discover_characteristics(h, s->hogp_svc_start, s->hogp_svc_end,
                            [](void* c2, uint16_t h2, const bt::GattCharacteristic* chars, size_t n, bool ok2) {
                                static_cast<BtService*>(c2)->on_hogp_chars(h2, chars, n, ok2);
                            }, s);
                        return;
                    }
                }
            }, this);
    }

    void on_hogp_chars(uint16_t conn_handle, const bt::GattCharacteristic* chars, size_t count, bool ok) {
        if (!ok || count == 0) return;
        for (size_t i = 0; i < count; ++i) {
            if (chars[i].is_uuid128) continue;
            if (chars[i].uuid16 == bt::kUuidGattBootKbd) {
                hid.set_gatt_boot_kbd_handle(chars[i].value_handle);
            } else if (chars[i].uuid16 == bt::kUuidGattBootMouse) {
                hid.set_gatt_boot_mouse_handle(chars[i].value_handle);
            } else if (chars[i].uuid16 == bt::kUuidGattReport) {
                hid.add_gatt_report_handle(chars[i].value_handle, bt::HidDeviceKind::kAuto);
            }
        }
        hid_active = true;
        gatt.discover_descriptors(conn_handle, hogp_svc_start, hogp_svc_end,
            [](void* ctx, uint16_t h, const bt::GattDescriptor* descs, size_t n, bool ok2) {
                auto* s = static_cast<BtService*>(ctx);
                if (!ok2) return;
                s->hogp_cccd_count = 0;
                s->hogp_cccd_idx = 0;
                for (size_t i = 0; i < n && s->hogp_cccd_count < 8u; ++i) {
                    if (!descs[i].is_uuid128 && descs[i].uuid16 == bt::kUuidGattCccd) {
                        s->hogp_cccd_handles[s->hogp_cccd_count++] = descs[i].handle;
                    }
                }
                s->enable_next_hogp_cccd(h);
            }, this);
    }

    void enable_next_hogp_cccd(uint16_t conn_handle) {
        if (hogp_cccd_idx >= hogp_cccd_count) return;
        const uint16_t cccd = hogp_cccd_handles[hogp_cccd_idx++];
        const uint8_t val[2] = {0x01u, 0x00u}; // Enable notifications
        gatt.write_handle(conn_handle, cccd, val, sizeof(val),
            [](void* ctx, uint16_t h, uint16_t /*attr*/, bool /*ok*/) {
                static_cast<BtService*>(ctx)->enable_next_hogp_cccd(h);
            }, this);
    }

    // --- A2DP Source Attachment (AVDTP PSM 0x0019) ---

    bool start_a2dp_on_conn(const bt::Hci::Connection& conn) {
        a2dp.reset();
        a2dp_conn_handle = conn.handle;
        a2dp_sig_cid = 0;
        a2dp_media_cid = 0;
        pcm_rem_len = 0;

        bt::L2capCallbacks sig_cb{};
        sig_cb.ctx = this;
        sig_cb.on_open = [](void* ctx, uint16_t cid, uint16_t /*h*/, uint16_t /*psm*/, uint16_t /*mtu*/) {
            auto* s = static_cast<BtService*>(ctx);
            s->a2dp_sig_cid = cid;
            s->a2dp.start_discovery();
        };
        sig_cb.on_data = [](void* ctx, uint16_t /*cid*/, const uint8_t* data, size_t len) {
            static_cast<BtService*>(ctx)->a2dp.on_sig_pdu(data, len);
        };
        sig_cb.on_close = [](void* ctx, uint16_t cid) {
            auto* s = static_cast<BtService*>(ctx);
            if (cid != s->a2dp_sig_cid) return;
            s->a2dp_sig_cid = 0;
            s->a2dp.reset();
        };

        a2dp_sig_cid = l2cap.connect(conn.handle, bt::kPsmAvdtp, bt::L2cap::kDefaultMtu, sig_cb);
        return a2dp_sig_cid != 0;
    }

    bool open_a2dp_media() {
        if (a2dp_conn_handle == 0) return false;
        bt::L2capCallbacks media_cb{};
        media_cb.ctx = this;
        media_cb.on_open = [](void* ctx, uint16_t cid, uint16_t /*h*/, uint16_t /*psm*/, uint16_t remote_mtu) {
            auto* s = static_cast<BtService*>(ctx);
            s->a2dp_media_cid = cid;
            s->a2dp.on_media_connected(remote_mtu);
        };
        media_cb.on_close = [](void* ctx, uint16_t cid) {
            auto* s = static_cast<BtService*>(ctx);
            if (cid != s->a2dp_media_cid) return;
            s->a2dp_media_cid = 0;
            s->a2dp.on_media_disconnected();
        };
        a2dp_media_cid = l2cap.connect(a2dp_conn_handle, bt::kPsmAvdtp, bt::L2cap::kDefaultMtu, media_cb);
        return a2dp_media_cid != 0;
    }

    // --- VFS Handlers ---

    size_t format_gamepad(char* out, size_t cap) const {
        if (!xbox || !hid_active) return usr::fmt_buf(out, cap, "state=idle\n");
        if (!pad.reports) return usr::fmt_buf(out, cap, "state=waiting\n");
        return usr::fmt_buf(out, cap,
            "state=active drv=xbox reports=%u btn=0x%x x1=%u y1=%u x2=%u y2=%u lt=%u rt=%u hat=%u\n",
            pad.reports, pad.buttons, unsigned(pad.x1), unsigned(pad.y1),
            unsigned(pad.x2), unsigned(pad.y2), unsigned(pad.lt), unsigned(pad.rt), unsigned(pad.hat));
    }

    size_t format_status(char* out, size_t cap) const {
        const char* state = !transport.is_up() ? "no_device" : hci.is_ready() ? "ready" : "init";
        char addr_str[18]{};
        bt::format_bdaddr(hci.local_addr(), addr_str);
        uint32_t active_conns = 0;
        for (size_t i = 0; i < bt::Hci::kMaxConns; ++i) {
            if (hci.connections()[i].active) ++active_conns;
        }
        return usr::fmt_buf(
            out, cap,
            "adapter=hci0 driver=%s state=%s addr=%s acl_mtu=%u le=%u bonds=%u conns=%u "
            "a2dp=%s a2dp_codec=%s a2dp_sink=%s snd_bridge=%u bridged_frames=%u "
            "hfp=%s hfp_codec=%s sco=%u hid=%s hid_events=%u\n",
            transport.driver_name(), state, addr_str, static_cast<unsigned>(hci.acl_mtu()),
            hci.le_supported() ? 1u : 0u, static_cast<unsigned>(smp.bond_count()),
            active_conns, a2dp_state_name(a2dp.state()), bt::codec_name(a2dp.active_codec()),
            a2dp_state_name(a2dp_sink.state()), snd_bridge_enabled ? 1u : 0u, snd_bridged_frames,
            bt::hfp_slc_state_name(hfp.slc_state()), bt::sco_codec_name(hfp.active_codec()),
            sco_active ? 1u : 0u, hid_active ? "active" : "idle", hid_events);
    }

    size_t format_hfp(char* out, size_t cap) const {
        const auto& ind = hfp.indicators();
        return usr::fmt_buf(
            out, cap,
            "slc=%s rfcomm_ch=%u codec=%s sco=%u sco_handle=%u "
            "call=%u callsetup=%u callheld=%u service=%u signal=%u roam=%u batt=%u "
            "ring=%u rings=%u caller=%s vgs=%u vgm=%u sco_rx=%u sco_tx=%u\n",
            bt::hfp_slc_state_name(hfp.slc_state()), static_cast<unsigned>(hfp_rfcomm_ch),
            bt::sco_codec_name(hfp.active_codec()), sco_active ? 1u : 0u,
            static_cast<unsigned>(sco_handle),
            static_cast<unsigned>(ind.call), static_cast<unsigned>(ind.callsetup),
            static_cast<unsigned>(ind.callheld), static_cast<unsigned>(ind.service),
            static_cast<unsigned>(ind.signal), static_cast<unsigned>(ind.roam),
            static_cast<unsigned>(ind.battchg), hfp.ringing() ? 1u : 0u, hfp.ring_count(),
            hfp.caller_id()[0] ? hfp.caller_id() : "-",
            static_cast<unsigned>(hfp.speaker_gain()), static_cast<unsigned>(hfp.mic_gain()),
            sco_rx_pkts, sco_tx_pkts);
    }

    size_t format_scan(char* out, size_t cap) const {
        size_t p = 0;
        const bt::DeviceInfo* devs = hci.devices();
        const size_t n = hci.device_count();
        for (size_t i = 0; i < n; ++i) {
            if (p + 160u > cap) break;
            char addr_str[18]{};
            bt::format_bdaddr(devs[i].addr, addr_str);
            p = usr::fmt_append(out, cap, p, "addr=%s type=%s rssi=%d hid=%u a2dp=%u name=%s\n",
                                addr_str, devs[i].link_type == bt::LinkType::kLe ? "le" : "classic",
                                static_cast<int>(devs[i].rssi), devs[i].has_hid ? 1u : 0u,
                                devs[i].has_a2dp_sink ? 1u : 0u, devs[i].name[0] ? devs[i].name : "-");
        }
        return p;
    }

    size_t format_devices(char* out, size_t cap) const {
        size_t p = 0;
        const bt::Hci::Connection* conns = hci.connections();
        for (size_t i = 0; i < bt::Hci::kMaxConns; ++i) {
            if (!conns[i].active) continue;
            if (p + 128u > cap) break;
            char addr_str[18]{};
            bt::format_bdaddr(conns[i].peer, addr_str);
            p = usr::fmt_append(out, cap, p, "conn handle=%u addr=%s type=%s enc=%u\n",
                                static_cast<unsigned>(conns[i].handle), addr_str,
                                conns[i].link_type == bt::LinkType::kLe ? "le" : "classic",
                                conns[i].encrypted ? 1u : 0u);
        }
        const bt::SmpManager::Bond* bonds = smp.bonds();
        for (size_t i = 0; i < bt::SmpManager::kMaxBonds; ++i) {
            if (!bonds[i].valid) continue;
            if (p + 96u > cap) break;
            char addr_str[18]{};
            bt::format_bdaddr(bonds[i].addr, addr_str);
            p = usr::fmt_append(out, cap, p, "bond addr=%s type=%s\n",
                                addr_str, bonds[i].is_le ? "le" : "classic");
        }
        return p;
    }

    bool handle_ctl_cmd(const char* raw, size_t raw_len, bool manual = false) {
        // Trim trailing whitespace/newlines
        size_t len = raw_len;
        while (len > 0 && (raw[len - 1] == '\n' || raw[len - 1] == '\r' || raw[len - 1] == ' ' || raw[len - 1] == '\t')) {
            --len;
        }
        size_t start = 0;
        while (start < len && (raw[start] == ' ' || raw[start] == '\t')) ++start;
        const char* s = raw + start;
        len -= start;
        if (len == 0) return true;

        // Commands that work even before an adapter is ready
        if (starts_with(s, len, "pin ")) {
            char pin[17]{};
            const size_t plen = (len - 4u < 16u) ? (len - 4u) : 16u;
            for (size_t i = 0; i < plen; ++i) pin[i] = s[4u + i];
            pin[plen] = '\0';
            smp.set_default_pin(pin);
            return true;
        }
        if (starts_with(s, len, "unpair ")) {
            bt::BdAddr addr{};
            if (len < 7u + 17u || !bt::parse_bdaddr(s + 7, addr)) return false;
            if (!smp.remove_bond(addr)) return false;
            if (addr == reconnect.peer) {
                incoming = accept_hid = false;
                reconnect.profile = Store::None;
                reconnect.pending = bt::ClassicReconnect::idle;
            }
            return flush_bonds();
        }

        if (!transport.is_up() || !hci.is_ready()) return false;

        if (eq_str(s, len, "scan")) {
            bool ok = hci.start_inquiry();
            if (hci.le_supported()) ok = hci.start_le_scan() || ok;
            return ok;
        }
        if (eq_str(s, len, "scan classic")) {
            return hci.start_inquiry();
        }
        if (eq_str(s, len, "scan ble")) {
            return hci.le_supported() && hci.start_le_scan();
        }
        if (eq_str(s, len, "scan stop")) {
            (void)hci.cancel_inquiry();
            if (hci.le_supported()) (void)hci.stop_le_scan();
            return true;
        }
        if (starts_with(s, len, "connect le ")) {
            bt::BdAddr addr{};
            if (len < 11u + 17u || !bt::parse_bdaddr(s + 11, addr)) return false;
            const bt::DeviceInfo* d = hci.find_device(addr);
            const bt::AddrType atype = d ? d->addr_type : bt::AddrType::kPublic;
            return hci.le_create_connection(addr, atype);
        }
        if (starts_with(s, len, "connect ")) {
            bt::BdAddr addr{};
            if (len < 8u + 17u || !bt::parse_bdaddr(s + 8, addr)) return false;
            const bt::DeviceInfo* d = hci.find_device(addr);
            if (d && d->link_type == bt::LinkType::kLe) {
                return hci.le_create_connection(addr, d->addr_type);
            }
            return hci.create_connection(addr);
        }
        if (starts_with(s, len, "disconnect ")) {
            bt::BdAddr addr{};
            if (len < 11u + 17u || !bt::parse_bdaddr(s + 11, addr)) return false;
            const bt::Hci::Connection* c = connection_by_addr(hci, addr);
            if (!c) return false;
            return hci.disconnect(c->handle);
        }
        if (starts_with(s, len, "pair ")) {
            bt::BdAddr addr{};
            if (len < 5u + 17u || !bt::parse_bdaddr(s + 5, addr)) return false;
            const bt::Hci::Connection* c = connection_by_addr(hci, addr);
            if (!c) return false;
            if (c->link_type == bt::LinkType::kLe) {
                if (smp.find_bond(addr, true)) {
                    return smp.encrypt_le_bonded(c->handle, addr);
                }
                return smp.pair_le(c->handle, hci.local_addr(), addr, c->peer_addr_type);
            }
            return hci.pair_classic(c->handle);
        }
        if (starts_with(s, len, "xbox ")) {
            bt::BdAddr addr{};
            if (len != 22 || !bt::parse_bdaddr(s + 5, addr)) return false;
            const auto* c = connection_by_addr(hci, addr);
            if (!c || !c->encrypted) return false;
            const bool listening = accept_hid;
            if (manual && !hid_ctrl_cid && !hid_intr_cid) accept_hid = false;
            if (start_hid_on_conn(*c, true)) return true;
            accept_hid = listening;
            return false;
        }
        if (starts_with(s, len, "hid ")) {
            bt::BdAddr addr{};
            if (len < 4u + 17u || !bt::parse_bdaddr(s + 4, addr)) return false;
            const bt::Hci::Connection* c = connection_by_addr(hci, addr);
            if (c) {
                const bool listening = accept_hid;
                if (manual && !hid_ctrl_cid && !hid_intr_cid) accept_hid = false;
                if (start_hid_on_conn(*c)) return true;
                accept_hid = listening;
                return false;
            }
            pending_profile = PendingProfile::kHid;
            pending_addr = addr;
            const bt::DeviceInfo* d = hci.find_device(addr);
            if (d && d->link_type == bt::LinkType::kLe) {
                return hci.le_create_connection(addr, d->addr_type);
            }
            return hci.create_connection(addr);
        }
        if (eq_str(s, len, "a2dp start")) {
            return a2dp.send_start();
        }
        if (eq_str(s, len, "a2dp suspend")) {
            return a2dp.send_suspend();
        }
        if (eq_str(s, len, "a2dp stop")) {
            return a2dp.send_close();
        }
        if (eq_str(s, len, "a2dp sink listen")) {
            return start_a2dp_sink_listen();
        }
        if (eq_str(s, len, "a2dp bridge on")) {
            snd_bridge_enabled = true;
            return true;
        }
        if (eq_str(s, len, "a2dp bridge off")) {
            snd_bridge_enabled = false;
            close_snd_playback();
            return true;
        }
        if (eq_str(s, len, "a2dp capture on")) {
            snd_capture_bridge = true;
            return true;
        }
        if (eq_str(s, len, "a2dp capture off")) {
            snd_capture_bridge = false;
            close_snd_capture();
            return true;
        }
        if (starts_with(s, len, "a2dp ")) {
            bt::BdAddr addr{};
            if (len < 5u + 17u || !bt::parse_bdaddr(s + 5, addr)) return false;
            bt::A2dpCodec pref = bt::A2dpCodec::kAuto;
            size_t pos = 5u + 17u;
            while (pos < len && (s[pos] == ' ' || s[pos] == '\t')) ++pos;
            if (pos < len) {
                const char* arg = s + pos;
                const size_t alen = len - pos;
                if (eq_str(arg, alen, "auto")) {
                    pref = bt::A2dpCodec::kAuto;
                } else if (eq_str(arg, alen, "aptxhd")) {
                    pref = bt::A2dpCodec::kAptxHd;
                } else if (eq_str(arg, alen, "aptx")) {
                    pref = bt::A2dpCodec::kAptx;
                } else if (eq_str(arg, alen, "sbc")) {
                    pref = bt::A2dpCodec::kSbc;
                } else {
                    return false;
                }
            }
            a2dp.set_preferred_codec(pref);
            const bt::Hci::Connection* c = connection_by_addr(hci, addr);
            if (c) return start_a2dp_on_conn(*c);
            pending_profile = PendingProfile::kA2dp;
            pending_addr = addr;
            return hci.create_connection(addr);
        }
        if (starts_with(s, len, "hfp ")) {
            const char* sub = s + 4;
            const size_t slen = len - 4u;
            bt::BdAddr addr{};
            if (slen >= 17u && bt::parse_bdaddr(sub, addr)) {
                uint8_t ch = 1;
                size_t pos = 17u;
                while (pos < slen && (sub[pos] == ' ' || sub[pos] == '\t')) ++pos;
                if (pos < slen && sub[pos] >= '0' && sub[pos] <= '9') {
                    uint32_t v = 0;
                    while (pos < slen && sub[pos] >= '0' && sub[pos] <= '9') {
                        v = v * 10u + static_cast<uint32_t>(sub[pos++] - '0');
                    }
                    if (v >= 1u && v <= 30u) ch = static_cast<uint8_t>(v);
                }
                const bt::Hci::Connection* c = connection_by_addr(hci, addr);
                if (c) return start_hfp_on_conn(*c, ch);
                pending_profile = PendingProfile::kHfp;
                pending_addr = addr;
                pending_hfp_ch = ch;
                return hci.create_connection(addr);
            }
            return handle_hfp_cmd(sub, slen);
        }
        return false;
    }

    bool handle_hfp_cmd(const char* raw, size_t raw_len) {
        size_t len = raw_len;
        while (len > 0 && (raw[len - 1] == '\n' || raw[len - 1] == '\r' || raw[len - 1] == ' ' || raw[len - 1] == '\t')) --len;
        size_t start = 0;
        while (start < len && (raw[start] == ' ' || raw[start] == '\t')) ++start;
        const char* s = raw + start;
        len -= start;
        if (len == 0) return true;

        if (eq_str(s, len, "answer")) return hfp.answer();
        if (eq_str(s, len, "hangup")) return hfp.hangup();
        if (eq_str(s, len, "redial")) return hfp.redial();
        if (eq_str(s, len, "disconnect")) return rfcomm.disconnect();
        if (starts_with(s, len, "dial ") && len > 5u) {
            char num[48]{};
            const size_t n = (len - 5u < sizeof(num) - 1u) ? (len - 5u) : (sizeof(num) - 1u);
            for (size_t i = 0; i < n; ++i) num[i] = s[5u + i];
            num[n] = '\0';
            return hfp.dial(num);
        }
        if (starts_with(s, len, "vgs ") && len > 4u) {
            uint32_t v = 0;
            for (size_t i = 4; i < len && s[i] >= '0' && s[i] <= '9'; ++i) v = v * 10u + static_cast<uint32_t>(s[i] - '0');
            return hfp.set_speaker_gain(static_cast<uint8_t>(v > 15u ? 15u : v));
        }
        if (starts_with(s, len, "vgm ") && len > 4u) {
            uint32_t v = 0;
            for (size_t i = 4; i < len && s[i] >= '0' && s[i] <= '9'; ++i) v = v * 10u + static_cast<uint32_t>(s[i] - '0');
            return hfp.set_mic_gain(static_cast<uint8_t>(v > 15u ? 15u : v));
        }
        if (starts_with(s, len, "chld ") && len == 6u && s[5] >= '0' && s[5] <= '4') {
            return hfp.send_chld(static_cast<uint8_t>(s[5] - '0'));
        }
        if (starts_with(s, len, "dtmf ") && len == 6u) {
            return hfp.send_dtmf(s[5]);
        }
        if (eq_str(s, len, "sco") || eq_str(s, len, "sco cvsd") || eq_str(s, len, "sco msbc")) {
            if (hfp_conn_handle == 0u) return false;
            const bool want_msbc = eq_str(s, len, "sco msbc") ||
                                   (eq_str(s, len, "sco") && hfp.active_codec() == bt::HfpScoCodec::kMsbc);
            return hci.setup_sco_connection(hfp_conn_handle, want_msbc);
        }
        if (starts_with(s, len, "at ") && len > 3u) {
            char cmd[128]{};
            const size_t n = (len - 3u < sizeof(cmd) - 2u) ? (len - 3u) : (sizeof(cmd) - 2u);
            for (size_t i = 0; i < n; ++i) cmd[i] = s[3u + i];
            cmd[n] = '\r';
            return hfp.send_raw_at(cmd, n + 1u);
        }
        return false;
    }

    int32_t handle_audio_write(const uint8_t* data, size_t len) {
        if (!a2dp.is_streaming()) return abi::kErrInval;
        if (len == 0) return 0;

        size_t off = 0;
        if (pcm_rem_len > 0) {
            while (pcm_rem_len < 4u && off < len) {
                pcm_rem[pcm_rem_len++] = data[off++];
            }
            if (pcm_rem_len == 4u) {
                int16_t frame[2]{};
                frame[0] = static_cast<int16_t>(static_cast<uint16_t>(pcm_rem[0]) |
                                                (static_cast<uint16_t>(pcm_rem[1]) << 8));
                frame[1] = static_cast<int16_t>(static_cast<uint16_t>(pcm_rem[2]) |
                                                (static_cast<uint16_t>(pcm_rem[3]) << 8));
                (void)a2dp.write_pcm(frame, 1u);
                pcm_rem_len = 0;
            }
        }

        const size_t avail = len - off;
        const size_t full_frames = avail / 4u;
        if (full_frames > 0) {
            // Convert little-endian bytes safely into aligned int16_t staging buffer
            int16_t chunk[256]{}; // 128 stereo frames
            size_t done = 0;
            while (done < full_frames) {
                const size_t batch = (full_frames - done < 128u) ? (full_frames - done) : 128u;
                for (size_t i = 0; i < batch * 2u; ++i) {
                    const size_t boff = off + (done * 2u + i) * 2u;
                    chunk[i] = static_cast<int16_t>(static_cast<uint16_t>(data[boff]) |
                                                    (static_cast<uint16_t>(data[boff + 1u]) << 8));
                }
                (void)a2dp.write_pcm(chunk, batch);
                done += batch;
            }
            off += full_frames * 4u;
        }

        while (off < len && pcm_rem_len < 4u) {
            pcm_rem[pcm_rem_len++] = data[off++];
        }
        return static_cast<int32_t>(len);
    }
};

alignas(BtService) uint8_t g_bt_storage[sizeof(BtService)]{};

uint32_t now_ms(abi::IoRing& ring) {
    uint64_t sec = 0;
    uint32_t nsec = 0;
    if (usr::clock_monotonic(ring, &sec, &nsec)) {
        return static_cast<uint32_t>(sec * 1000ULL + (nsec / 1000000u));
    }
    return 0u;
}

enum BtVfsNode : uint32_t {
    kNodeNone    = 0,
    kNodeRootDir = 1, // /bt
    kNodeHciDir  = 2, // /bt/hci0
    kNodeCtl     = 3, // /bt/hci0/ctl
    kNodeScan    = 4, // /bt/hci0/scan
    kNodeStatus  = 5, // /bt/hci0/status
    kNodeDevices = 6, // /bt/hci0/devices
    kNodeAudio   = 7, // /bt/hci0/audio
    kNodeGamepad = 8, // /bt/hci0/gamepad
    kNodeHfp     = 9, // /bt/hci0/hfp
    kNodeSco     = 10, // /bt/hci0/sco
};

BtVfsNode lookup_bt_node(const char* p, size_t n) {
    while (n > 0u && *p == '/') { ++p; --n; }
    while (n > 0u && p[n - 1u] == '/') { --n; }
    if (n == 0u || eq_str(p, n, ".")) return kNodeRootDir;
    if (eq_str(p, n, "hci0")) return kNodeHciDir;
    if (eq_str(p, n, "hci0/ctl")) return kNodeCtl;
    if (eq_str(p, n, "hci0/scan")) return kNodeScan;
    if (eq_str(p, n, "hci0/status")) return kNodeStatus;
    if (eq_str(p, n, "hci0/devices")) return kNodeDevices;
    if (eq_str(p, n, "hci0/gamepad")) return kNodeGamepad;
    if (eq_str(p, n, "hci0/audio")) return kNodeAudio;
    if (eq_str(p, n, "hci0/hfp")) return kNodeHfp;
    if (eq_str(p, n, "hci0/sco")) return kNodeSco;
    return kNodeNone;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);

    // Freestanding userspace does not run .init_array; construct BtService explicitly so
    // UsbHciTransport's vtable pointer and Hci/L2cap/profile defaults are initialized.
    BtService& g_bt = *new (g_bt_storage) BtService();

    g_bt.init_stack(&ring);
    if (g_bt.uart_transport.probe(ring)) {
        g_bt.using_uart = true;
        g_bt.hci.set_transport(&g_bt.uart_transport);
        usr::KlogLine(ring).s("bt-srv: Bluetooth at the UART attached");
        (void)g_bt.hci.init(now_ms(ring));
    } else {
        (void)g_bt.transport.attach_usb_service(ring, 0);
    }

    // Prefix VFS tree: /bt -> hci0/{ctl,scan,status,devices,audio}
    static constexpr char kRootPath[] = "/dev/bt";
    (void)usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kRootPath), sizeof(kRootPath) - 1,
        abi::kServePrefix, 200));

    bool was_up = false;
    uint32_t last_probe_gen = 0;

    abi::IpcMsg msg{};
    for (;;) {
        const uint32_t ms = now_ms(ring);

        if (g_bt.using_uart) {
            if (g_bt.uart_transport.retry_firmware(ms)) (void)g_bt.hci.init(ms);
            if (g_bt.uart_transport.is_up()) {
                do g_bt.hci.poll(ms);
                while (g_bt.uart_transport.pending());
            }
        } else {
            if (!g_bt.transport.usb_service_attached()) {
                (void)g_bt.transport.attach_usb_service(ring, 0);
            }

            if (g_bt.transport.usb_service_attached()) {
                const uint32_t gen = usb::client_generation();
                if (!g_bt.transport.is_up()) {
                    if (g_bt.transport.probe()) {
                        was_up = true;
                        last_probe_gen = gen;
                        usr::KlogLine(ring).s("bt-srv: usb-hci attached vid=0x")
                            .x(g_bt.transport.vendor_id(), 4).s(" pid=0x")
                            .x(g_bt.transport.product_id(), 4);
                        (void)g_bt.hci.init(ms);
                    }
                } else {
                    if (gen != last_probe_gen) {
                        last_probe_gen = gen;
                        (void)g_bt.transport.check_present();
                    }
                }
            }

            if (g_bt.transport.is_up()) {
                g_bt.hci.poll(ms);
            } else if (was_up) {
                was_up = false;
                g_bt.reset_profiles();
                usr::KlogLine(ring).s("bt-srv: usb-hci detached");
            }
        }

        g_bt.l2cap.poll(ms);
        g_bt.maintain_bonds();
        g_bt.poll_snd_capture_bridge();
        abi::Sqe recv = usr::make_sqe(
            abi::OpCode::kIpcRecv, abi::kIpcRecvAny,
            reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 210);
        recv.op_flags |= abi::kIpcRecvTimeout;
        recv.aux[1] = (g_bt.using_uart ? g_bt.uart_transport.is_up() : g_bt.transport.is_up()) ? 20u : 500u;

        if (g_bt.using_uart && g_bt.uart_transport.is_up() && g_bt.uart_transport.irq()) {
            recv.op_flags |= abi::kIpcRecvWakeIrq;
            recv.aux[0] = g_bt.uart_transport.irq();
        }
        if (g_bt.transport.usb_service_attached()) {
            if (const uint32_t* ev = usb::client_event()) {
                recv.op_flags |= abi::kIpcRecvWakeFutex;
                recv.aux[2] = reinterpret_cast<uintptr_t>(ev);
                recv.offset = usb::client_arm();
                // Poll once after arming so no event is missed before sleeping
                if (g_bt.transport.is_up()) g_bt.hci.poll(now_ms(ring));
            }
        }

        const int32_t r = usr::ipc_recv(ring, recv);
        if (r <= 0) continue;

        const auto op = static_cast<abi::OpCode>(msg.op);
        int32_t reply_code = abi::kErrNotImpl;

        if (op == abi::OpCode::kOpen || op == abi::OpCode::kStat) {
            const usr::IpcPathView path(ring, msg);
            const BtVfsNode node = path.ok() ? lookup_bt_node(path.data(), path.len()) : kNodeNone;
            if (node == kNodeNone) {
                reply_code = abi::kErrNoEnt;
            } else if (op == abi::OpCode::kStat) {
                const bool is_dir = (node == kNodeRootDir || node == kNodeHciDir);
                reply_code = static_cast<int32_t>((is_dir ? 2u : 4u) << 28);
            } else {
                reply_code = static_cast<int32_t>(node);
            }
            usr::ring_call(ring, usr::make_sqe(
                abi::OpCode::kIpcReply, msg.req_id, 0, 0,
                static_cast<uint32_t>(reply_code), 211));
            continue;
        }
        if (op == abi::OpCode::kClose) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, 0, 211));
            continue;
        }

        char* shm = nullptr;
        char* buf = nullptr;
        if (msg.shm_id != 0) {
            shm = map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
            if (!shm) {
                usr::ring_call(ring, usr::make_sqe(
                    abi::OpCode::kIpcReply, msg.req_id, 0, 0,
                    static_cast<uint32_t>(abi::kErrInval), 211));
                continue;
            }
            buf = shm + msg.shm_offset;
        } else {
            if (msg.len > sizeof(msg.data)) msg.len = sizeof(msg.data);
            buf = msg.data;
        }

        const auto node = static_cast<BtVfsNode>(msg.fid);
        if (op == abi::OpCode::kRead) {
            if (msg.shm_id == 0 || !shm || !buf) {
                reply_code = abi::kErrInval;
            } else if (node == kNodeRootDir) {
                static constexpr char kRootList[] = "hci0/";
                reply_code = static_cast<int32_t>(
                    usr::read_slice(kRootList, sizeof(kRootList) - 1, msg.file_offset, buf, msg.len));
            } else if (node == kNodeHciDir) {
                static constexpr char kHciList[] = "audio\0ctl\0devices\0gamepad\0hfp\0scan\0sco\0status";
                reply_code = static_cast<int32_t>(
                    usr::read_slice(kHciList, sizeof(kHciList) - 1, msg.file_offset, buf, msg.len));
            } else if (node == kNodeGamepad) {
                const size_t n = g_bt.format_gamepad(g_bt.text_buf, sizeof(g_bt.text_buf));
                reply_code = static_cast<int32_t>(usr::read_slice(g_bt.text_buf, n, msg.file_offset, buf, msg.len));
            } else if (node == kNodeStatus) {
                const size_t n = g_bt.format_status(g_bt.text_buf, sizeof(g_bt.text_buf));
                reply_code = static_cast<int32_t>(usr::read_slice(g_bt.text_buf, n, msg.file_offset, buf, msg.len));
            } else if (node == kNodeHfp) {
                const size_t n = g_bt.format_hfp(g_bt.text_buf, sizeof(g_bt.text_buf));
                reply_code = static_cast<int32_t>(usr::read_slice(g_bt.text_buf, n, msg.file_offset, buf, msg.len));
            } else if (node == kNodeAudio) {
                reply_code = static_cast<int32_t>(
                    g_bt.sink_pcm_ring.pop(reinterpret_cast<uint8_t*>(buf), msg.len));
            } else if (node == kNodeSco) {
                reply_code = static_cast<int32_t>(
                    g_bt.sco_rx_ring.pop(reinterpret_cast<uint8_t*>(buf), msg.len));
            } else if (node == kNodeScan) {
                const size_t n = g_bt.format_scan(g_bt.text_buf, sizeof(g_bt.text_buf));
                reply_code = static_cast<int32_t>(usr::read_slice(g_bt.text_buf, n, msg.file_offset, buf, msg.len));
            } else if (node == kNodeDevices) {
                const size_t n = g_bt.format_devices(g_bt.text_buf, sizeof(g_bt.text_buf));
                reply_code = static_cast<int32_t>(usr::read_slice(g_bt.text_buf, n, msg.file_offset, buf, msg.len));
            } else if (node == kNodeCtl) {
                static constexpr char kUsage[] =
                    "cmds: scan [classic|ble|stop], connect [le] <addr>, disconnect <addr>, "
                    "pair <addr>, pin <pin>, unpair <addr>, hid <addr>, xbox <addr>, "
                    "a2dp <addr> [auto|aptxhd|aptx|sbc]|start|suspend|stop|sink listen|bridge on|off|capture on|off, "
                    "hfp <addr> [ch]|answer|hangup|dial <num>|redial|vgs <0..15>|vgm <0..15>|sco [cvsd|msbc]|disconnect\n";
                reply_code = static_cast<int32_t>(
                    usr::read_slice(kUsage, sizeof(kUsage) - 1, msg.file_offset, buf, msg.len));
            } else {
                reply_code = abi::kErrInval;
            }
        } else if (op == abi::OpCode::kWrite) {
            if (!buf) {
                reply_code = abi::kErrInval;
            } else if (node == kNodeCtl) {
                reply_code = !abi::client_root(msg) ? abi::kErrPerm : g_bt.control(buf, msg.len)
                                 ? static_cast<int32_t>(msg.len)
                                 : abi::kErrInval;
            } else if (node == kNodeAudio) {
                reply_code = g_bt.handle_audio_write(reinterpret_cast<const uint8_t*>(buf), msg.len);
            } else if (node == kNodeHfp) {
                reply_code = !abi::client_root(msg) ? abi::kErrPerm : g_bt.handle_hfp_cmd(buf, msg.len)
                                 ? static_cast<int32_t>(msg.len)
                                 : abi::kErrInval;
            } else if (node == kNodeSco) {
                reply_code = g_bt.handle_sco_write(reinterpret_cast<const uint8_t*>(buf), msg.len);
            } else {
                reply_code = abi::kErrPerm;
            }
        }

        usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kIpcReply, msg.req_id, 0, 0,
            static_cast<uint32_t>(reply_code), 211));
    }
}
