// SPDX-License-Identifier: GPL-2.0-only
// RTL8822C cut D, RFE 1. Register sequences based on Linux rtw88
// Copyright(c) 2018-2019 Realtek Corporation

#include "tables.h"
#include "ccmp.h"
#include "tx.h"

struct Radio : Device {
    static constexpr unsigned count = 64, stride = 8192, rx_count = 128;
    struct Descriptor { uint32_t size, addr; };
    static_assert((rx_count + 4*count) * sizeof(Descriptor) <= 4096);
    volatile Descriptor* rx = nullptr;
    volatile Descriptor* tx = nullptr;
    uint8_t* buffers = nullptr;
    uint64_t pa = 0, buffer_pa = 0, tx_pa = 0;
    uint32_t bdf = 0;
    uint8_t crystal = 0;
    bool irq_claimed = false, ready = false;
    uint8_t* tx_buffers = nullptr;
    unsigned rp = 0, wp = 0, received = 0, sent = 0, channel = 0;
    uint32_t grant = 0, owner = 0;
    bool granted = false;
    Ccmp ccmp{};
    wifi::BlockAck ba{};
    wifi::BlockAck::Extension reorder{};
    unsigned bandwidth = 0; // TX descriptor encoding: 20/40/80 MHz
    unsigned primary = 0;
    // RTL8822C descriptor rate code, fallback table and nominal Mbps.
    struct Rate { uint8_t code, id; uint16_t mbps; };
    Rate rate{0, 8, 1};
    Rate basic_rate() const { return channel > 14 ? Rate{4, 7, 6} : Rate{0, 8, 1}; }

    unsigned be = 0, queued = 0, box = 0, reports = 0, changes = 0;
    unsigned spacing = 0, exponent = 0, limit = 0;
    bool adaptive = false, ldpc = false;
    uint8_t mac[6]{};
    unsigned multi_ack = 0;

    bool command(uint32_t cmd, uint32_t data = 0) {
        if (!wait(0x1cc, 1u << box, 0)) return false;
        dword(0x1f0 + 4*box) = data;
        dword(0x1d0 + 4*box) = cmd;
        box = (box + 1) % 4;
        return true;
    }

    void report(const uint8_t* msg, unsigned len) {
        if (!adaptive) return;
        const unsigned speed = TxPolicy::mbps(msg, len);
        if (!speed) return;
        ++reports;
        if (rate.code != (msg[2] & 127) || rate.mbps != speed) ++changes;
        rate.code = msg[2] & 127;
        rate.mbps = speed;
    }

    unsigned outstanding() const {
        if (!ready) return 0;
        const uint16_t hw = half(0x3aa);
        if ((hw & 0xfffu) >= count) return 0;
        return (be - hw) & (count - 1);
    }

    void kick() {
        if (!queued) return;
        if (queued > 1 && ba.tx) ++ba.tx_batches;
        half(0x3a8) = be;
        queued = 0;
    }

    // Drain in-flight BEQ/MGQ frames (e.g. EAPOL Msg 4) before reprogramming CAM keys.
    void drain_tx() {
        if (!ready) return;
        kick();
        for (unsigned i = 0; i < 50; ++i) {
            const uint16_t hw_be = half(0x3aa);
            const uint16_t hw_mg = half(0x3b2);
            if ((hw_be & 0xfffu) >= count || (hw_mg & 0xfffu) >= count) {
                ready = false;
                return;
            }
            if (((be - hw_be) & (count - 1)) == 0 && ((wp - hw_mg) & (count - 1)) == 0) return;
            delay(1);
        }
    }

    // Save the shared antenna arbitration state for shutdown and kexec.
    bool grant_wifi() {
        owner = dword(0x70);
        field(0x70, 1<<26, 1);
        dword(0x1700) = 0x800f0038;
        delay(1);
        if (!wait(0x1703, 0x20, 0x20)) {
            dword(0x70) = owner;
            return false;
        }
        grant = dword(0x1708);
        granted = true;
        dword(0x1704) = (grant & ~0xff00) | 0x7700;
        dword(0x1700) = 0xc00f0038;
        delay(1);
        return wait(0x1703, 0x20, 0x20);
    }

    void stop() {
        ready = false;
        queued = 0;
        dword(0xb0) = 0;
        dword(0xb8) = 0;
        modify(0x303, 0xf7, 0);
        if (ccmp.active || ccmp.group_slot != Ccmp::kSlot) ccmp.clear(*this);
        byte(0x100) = 0;
        if (granted) {
            dword(0x1704) = grant;
            dword(0x1700) = 0xc00f0038;
            delay(1);
            dword(0x70) = owner;
            granted = false;
        }
    }

    void field(unsigned reg, unsigned mask, unsigned value) {
        dword(reg) = (dword(reg) & ~mask) | ((value << __builtin_ctz(mask)) & mask);
    }
    void delay(unsigned ms) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, ms, 114));
    }

    template<size_t N> void program(const Setting (&table)[N], unsigned rf = 0) {
        for (const auto& item : table) {
            if (item.reg == 0xffe || item.reg == 0xfe) {
                delay(item.reg == 0xffe ? 50 : 1);
            } else if (rf) {
                if (!item.reg) dword(rf == 0x3c00 ? 0x1808 : 0x4108) = item.value;
                else field(rf + 4 * item.reg, 0xfffff, item.value);
                for (unsigned n = 0; n < 5; ++n) (void)dword(0xf0);
            } else {
                dword(item.reg) = item.value;
            }
        }
    }

    void phy(uint8_t crystal) {
        modify(2, 0, 3);
        modify(0x1f, 0, 7);
        modify(0xef, 0, 7);
        field(0xa70, 0x3ff, 0x3ff);
        field(0x180c, 0x10000003, 0x10000003);
        field(0x410c, 0x10000003, 0x10000003);
        field(0x1c3c, 3, 0);
        program(bb);
        program(agc);
        program(array_mp_cal_init);
        program(rf_a, 0x3c00);
        program(rf_b, 0x4c00);
        field(0x1040, 0xfffc00, crystal | (crystal << 7));
        field(0x180c, 0x10000003, 0x10000003);
        field(0x410c, 0x10000003, 0x10000003);
        field(0x1c3c, 3, 3);
        field(0x1800, 0xfffff, 0x33312);
        field(0x4100, 0xfffff, 0x33312);
        field(0x1a2c, 0x660000, 0x11);
        field(0x1a04, 0xff000000, 0x81);
        field(0x1d30, 0x300, 1);
        field(0x1d30, 0x600000, 1);
        field(0xc44, 1<<17, 1);
        field(0xc54, 1<<20, 1);
        field(0xc38, 1<<24, 1);
        field(0x824, 0x0f0f0000, 0x303);
        field(0x820, 0xff, 0x31);
        field(0x1e2c, 0xffff, 0x400);
    }

    // Active scans use only non-DFS 20 MHz channels. Check requested
    // frequencies against the same list before changing the radio.
    static constexpr uint16_t freqs[] = {
        5180, 5200, 5220, 5240, 5745, 5765, 5785, 5805, 5825,
        2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462
    };

    bool tune(unsigned freq, unsigned width = 20, int secondary = 0, unsigned center80 = 0) {
        bool supported = false;
        for (uint16_t f : freqs) if (freq == f) supported = true;
        if (!supported) return false;
        const bool five = freq >= 5000;
        const unsigned ch = (freq - (five ? 5000 : 2407)) / 5;
        const bool high = ch >= 149;
        const unsigned center = width == 80 ? center80 : width == 40 ? ch + 2 * secondary : ch;
        const int delta = int(ch) - int(center);
        if (width == 80 && (!five || (center != 42 && center != 155) ||
            (delta != -6 && delta != -2 && delta != 2 && delta != 6))) return false;
        if (width == 40 && (secondary != 1 && secondary != -1)) return false;
        channel = ch;
        // The MAC and baseband count the 20 MHz subchannels outwards from the center.
        primary = delta == -6 ? 4 : delta == 6 ? 3 : delta == -2 ? 2 : delta == 2 ? 1 : 0;
        bandwidth = width == 80 ? 2 : width == 40 ? 1 : 0;

        // Select the receive gain table and sampling-clock offset for each band.
        field(0x1a14, 0x300, five ? 3 : 0);
        field(0x1a9c, 1<<20, !five);
        field(0x1a80, 1<<18, five);
        field(0x1c80, 0x3f000000, five ? 0x22 : 15);
        field(0x808, 0x70, five ? 3 : 1);
        if (five) {
            field(0x18ac, 0x1f0, high ? 3 : 1);
            field(0x41ac, 0x1f0, high ? 3 : 1);
            field(0xc30, 0xfff, high ? 0x412 : 0x494);
        } else {
            field(0x18ac, 0xf1f0, width == 40 ? 0x400 : 0x506);
            field(0x41ac, 0xf1f0, width == 40 ? 0x400 : 0x506);
            field(0xc30, 0xfff, channel == 11 ? 0x96a : 0x9aa);
            half(0x1a22) = 0x5284;
            dword(0x1a24) = 0x3e18fec8;
            half(0x1a28) = 0xa88;
            half(0x1a9a) = 0xacc4;
            half(0x1a9c) = 0xc8b2;
            dword(0x1aa0) = 0xfaf0de;
            dword(0x1aac) = 0x122344;
            dword(0x1ab0) = 0xfffffff;
        }
        field(0x810, 0x3ff0, 0x19b);
        field(0x9b0, 0xffcf, primary * 0x1100 | bandwidth * 5);
        field(0x1a00, 0x10, width == 40 && primary == 1);
        field(0x9b4, 0x700700, 0x6007);
        field(0x1abc, 1u<<30, width == 40);
        field(0x88c, 0xf000, width == 80 ? 6 : 1);
        field(0xcbc, 1<<21, width != 20);
        // MAC primary channel and bandwidth. CCK is disabled on 5 GHz.
        byte(0x483) = primary | (width == 80 ? (delta > 0 ? 0x90 : 0xa0) : 0);
        field(0x668, 0x180, bandwidth);
        field(0x24, 0x300000, 0);
        modify(0x454, 0x80, five ? 0x80 : 0);

        // RF register 18 holds the band, synthesizer range, width and channel.
        const unsigned rf18 = (five ? 0x10100u : 0u) | (high ? 0x40000u : 0u) | ((3u - bandwidth) << 12) | center;
        field(0x1c90, 0x100, 0);
        for (unsigned path = 0x3c00; path <= 0x4c00; path += 0x1000) {
            field(path + 4*0xee, 4, 1);
            field(path + 4*0x33, 31, 0x12);
            field(path + 4*0x3f, 0xfffff, 0x18 - 8 * bandwidth);
            field(path + 4*0xee, 4, 0);
            field(path + 4*0x18, 0x733ff, rf18);
        }
        field(0x1c90, 0x100, 1);
        field(0x1830, 1<<29, 1);
        field(0x4130, 1<<29, 1);
        unsigned gain = dword(0x1d70) & 127;
        const unsigned low_gain = gain >= 2 ? gain - 2 : 0;
        field(0x1d70, 0x7f7f, low_gain * 257);
        field(0x1d70, 0x7f7f, gain * 257);
        return true;
    }

    void address(unsigned reg, const uint8_t* addr) {
        for (unsigned i = 0; i < 6; ++i) byte(reg+i) = addr ? addr[i] : 0;
    }

    bool start(NicDev* nic, const abi::PciDevInfo& p, const Efuse& efuse) {
        bdf = abi::pci_encode_bdf(p.bus, p.slot, p.func);
        crystal = efuse.map[0xb9] & 127;
        __builtin_memcpy(mac, efuse.mac(), 6);
        rx = reinterpret_cast<volatile Descriptor*>(nic_dma_alloc(nic, ring, 4096, &pa, kDma32));
        buffers = reinterpret_cast<uint8_t*>(nic_dma_alloc(nic, ring, rx_count*stride, &buffer_pa, kDma32));
        tx_buffers = reinterpret_cast<uint8_t*>(nic_dma_alloc(nic, ring, 2*count*stride, &tx_pa, kDma32));
        if (!rx || !buffers || !tx_buffers) return false;
        tx = rx + rx_count;
        if (!configure()) return false;
        irq_claimed = nic_claim_irq(nic, ring, p.irq);
        if (!irq_claimed) nic->needs_rx_poll_sleep = true;
        else {
            dword(0xb4) = 1;
            dword(0xb0) = 1; // RX complete
        }
        return true;
    }

    bool restart() {
        if (((dword(0xf0) >> 12) & 15) != 3) return false;
        if (byte(0x100) != 0xea) power_off();
        if (power_on() && start_firmware() && configure()) return true;
        stop();
        power_off();
        usr::KlogLine(ring).s("rtl8822ce: radio restart failed");
        return false;
    }

    bool configure() {
        // S3 loses the MCU and DMA engine state. Reuse the pinned rings
        // but never post pre-sleep TX descriptors or stale CAM entries.
        rp = wp = be = queued = box = 0;
        adaptive = ldpc = false;
        limit = 0;
        ccmp = {};
        for (unsigned i = 0; i < 4*count; ++i) {
            tx[i].size = 0;
            tx[i].addr = 0;
        }
        for (unsigned i = 0; i < rx_count; ++i) {
            rx[i].size = abi::cpu_to_le32(stride);
            rx[i].addr = abi::cpu_to_le32(static_cast<uint32_t>(buffer_pa + i*stride));
        }
        __atomic_thread_fence(__ATOMIC_RELEASE);
        usr::pci_dma_on(ring, bdf);
        (void)usr::pci_clear_no_snoop(ring, bdf);
        // PCIe RX, management and best-effort TX rings, two 8-byte segments per TX packet.
        modify(0x303, 0, 0xf7);
        half(0x382) = rx_count;
        dword(0x338) = pa;
        half(0x380) = count;
        dword(0x310) = pa + rx_count*sizeof(Descriptor);
        half(0x388) = count;
        dword(0x328) = pa + (rx_count + 2*count)*sizeof(Descriptor);
        dword(0x39c) = 0xffffffff;
        dword(0x300) = dword(0x300) | 0x108000;
        // Partition the 2048 TX pages before initializing the linked list.
        half(0x10c) = 0xc5a0;
        byte(0x100) = 0;
        byte(0x100) = 0xff;
        dword(0x1330) = 1u << 31;
        for (unsigned i = 0; i < 4; ++i) half(0x230 + 4*i) = 64;
        half(0x240) = 1535;
        modify(0x22f, 0, 0x80);
        half(0x204) = 1792;
        modify(0x422, 0, 0x10);
        half(0x424) = 1792;
        half(0x206) = 1792;
        half(0x456) = 1792;
        dword(0x11c) = 0x5eff;
        modify(0x208, 0, 1);
        if (!wait(0x208, 1, 0)) return false;
        byte(0x103) = 0;
        modify(0x420, 0, 0x80);
        // Data and RTS retry schedules and automatic rate fallback tables.
        dword(0x430) = 0x01000000;
        dword(0x434) = 0x08070504;
        dword(0x43c) = 0x08070504;
        dword(0x444) = 0xfe01f010;
        dword(0x448) = 0x40000000;
        dword(0x44c) = 0x003ff010;
        dword(0x450) = 0x40000000;
        dword(0x49c) = 0x0600f010;
        dword(0x4a0) = 0x400003e0;
        dword(0x4a4) = 0x0600f015;
        dword(0x4a8) = 0xe0;
        modify(0x426, 0x20, 0);
        byte(0x144c) = 6;
        byte(0x455) = 0x70;
        modify(0x45e, 0, 4);
        byte(0x4e5) = 0xe0;
        byte(0x4e6) = 9;
        dword(0x4c8) = 0x3f3f08ff;
        half(0x4ce) = 0x0801;
        byte(0x421) = 31;
        half(0x428) = 0x100a;
        dword(0x514) = 0x100e0a0a;
        dword(0x63c) = 0x0e0e0a0a;
        dword(0x508) = 0x005ea42b;
        byte(0x55c) = 80;
        byte(0x638) = 80;
        half(0x522) = 0;
        byte(0x51b) = 9;
        modify(0x550, 0, 8);
        dword(0x620) = 0xffffffff;
        dword(0x624) = 0xffffffff;
        byte(0x640) = 0x21;
        byte(0x639) = 0x6a;
        dword(0x6a0) = 0xffffffff;
        half(0x6a4) = 0xffff;
        // Include PHY status and the FCS. Accept control frames for Block Ack statistics.
        dword(0x608) = 0xf410500e;
        byte(0x60c) = 7;
        byte(0x60f) = 4;
        byte(0x606) = 0x30;
        byte(0x605) = 0x30;
        dword(0x7d8) = 0xb0810041;
        byte(0x7d4) = 0x98;
        address(0x610, mac);
        modify(0x102, 3, 2);
        phy(crystal);
        if (!grant_wifi()) return false;
        modify(0x1860, 0, 8);
        modify(0x4160, 0, 8);
        modify(2, 1, 0);
        modify(2, 0, 1);
        tune(freqs[0]);
        if ((dword(0x3c60) & 0xff) != channel) return false;
        if (!ccmp.init(*this)) return false;
        rate = basic_rate();
        ready = true;
        if (irq_claimed) {
            dword(0xb4) = 1;
            dword(0xb0) = 1; // RX complete
        }
        return true;
    }
};

static Radio& radio(void* ctx) { return *static_cast<Radio*>(ctx); }

static bool pending(void* ctx) {
    auto& r = radio(ctx);
    if (!r.ready) return false;
    const uint16_t hw = r.half(0x3b6);
    if ((hw & 0xfffu) >= Radio::rx_count) {
        r.ready = false;
        return false;
    }
    return (hw & 0xfffu) != r.rp;
}

static bool receive(void* ctx, const uint8_t** frame, uint32_t* len, int16_t* rssi, uint32_t* token) {
    auto& r = radio(ctx);
    if (!pending(ctx)) return false;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    const auto* buf = r.buffers + r.rp * Radio::stride;
    const auto* desc = reinterpret_cast<const uint32_t*>(buf);
    const uint32_t d0 = abi::le32_to_cpu(desc[0]);
    const uint32_t d2 = abi::le32_to_cpu(desc[2]);
    unsigned size = d0 & 0x3fff;
    unsigned offset = 24 + ((d0 >> 16) & 15)*8 + ((d0 >> 24) & 3);
    *token = r.rp;
    *frame = nullptr;
    *len = 0;
    if (size + offset <= Radio::stride && (d2 & (1u << 28)))
        r.report(buf + offset, size);
    // Drop CRC32 errors here, but pass ICVERR (bit 15) to rx_crypto so CCMP MIC failures are counted.
    if (size >= 10 && size + offset <= Radio::stride && !(d0 & 0x4000u) && !(d2 & (1u << 28))) {
        *frame = buf + offset;
        *len = size - 4;
        *rssi = offset >= 32 && (d0 & (1u << 26)) ? int(buf[25]) - 110 : -90;
        const auto* f = *frame;
        if (r.ba.tx && f[0] == 0x94 && size >= 32 && (f[16] & 6) == 4 && !(f[17] & 0xf0) &&
            !__builtin_memcmp(f + 4, r.mac, 6) && !__builtin_memcmp(f + 10, r.ccmp.bssid, 6)) {
            ++r.ba.notifications;
            uint64_t bitmap;
            __builtin_memcpy(&bitmap, f + 20, 8);
            bitmap = abi::le64_to_cpu(bitmap);
            if (bitmap & (bitmap - 1)) ++r.multi_ack;
        }
        ++r.received;
    }
    return true;
}

static void repost(void* ctx, uint32_t token) {
    auto& r = radio(ctx);
    r.rx[token].size = abi::cpu_to_le32(Radio::stride);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    r.rp = (token + 1) % Radio::rx_count;
    r.half(0x3b4) = r.rp;
}

static bool transmit(void* ctx, const uint8_t* frame, size_t len, bool mgmt, bool encrypted) {
    auto& r = radio(ctx);
    if (!r.ready || len < 10 || len > Radio::stride - 48) return false;
    const bool data = !mgmt && len >= 26 && frame[0] == 0x88 && !(frame[4] & 1) && !(frame[24] & 15);
    unsigned& wp = data ? r.be : r.wp;
    const unsigned next = (wp + 1) % Radio::count;
    const uint16_t hw = r.half(data ? 0x3aa : 0x3b2);
    if ((hw & 0xfffu) >= Radio::count) {
        r.ready = false;
        return false;
    }
    if (next == (hw & 0xfffu)) {
        if (data && r.queued > 0) r.kick();
        return false;
    }
    const unsigned slot = wp + (data ? Radio::count : 0);
    const unsigned offset = slot * Radio::stride;
    uint32_t tx_desc[12]{};
    tx_desc[0] = static_cast<uint32_t>(len) | (48u << 16) | (uint32_t(frame[4] & 1) << 24) | (1u << 26);
    tx_desc[1] = data ? 0u : (18u << 8);
    // The station sends non-QoS EAPOL before it starts using the negotiated PHY.
    const bool basic = mgmt || (frame[4] & 1) || (r.rate.code >= 0x0c && !(frame[0] & 0x80));
    const auto rate = basic ? r.basic_rate() : r.rate;
    tx_desc[1] |= uint32_t(rate.id) << 16;
    tx_desc[3] = (1u << 8) | (basic ? 1u << 10 : 0u); // explicit initial rate, allow data retries to fall back
    if (data && r.adaptive) tx_desc[3] = 0;
    if (data && r.ba.tx) TxPolicy::aggregate(tx_desc, r.limit, r.spacing);
    tx_desc[4] = rate.code;
    tx_desc[5] = basic ? r.primary : (r.bandwidth << 5);
    if (data && r.ldpc) tx_desc[5] |= 1u << 7;
    if (len >= 24) tx_desc[9] = uint32_t((frame[22] >> 4) | (frame[23] << 4)) << 12;
    if (encrypted && !r.ccmp.prepare_tx(tx_desc, frame, len)) return false;
    auto* desc = reinterpret_cast<uint32_t*>(r.tx_buffers + offset);
    for (unsigned i = 0; i < 12; ++i) desc[i] = abi::cpu_to_le32(tx_desc[i]);
    __builtin_memcpy(desc + 12, frame, len);
    auto* bd = r.tx + 2*slot;
    bd[0].size = abi::cpu_to_le32(48u | (static_cast<uint32_t>((len + 48 + 127) / 128) << 16));
    bd[0].addr = abi::cpu_to_le32(static_cast<uint32_t>(r.tx_pa + offset));
    bd[1].size = abi::cpu_to_le32(static_cast<uint32_t>(len));
    bd[1].addr = abi::cpu_to_le32(static_cast<uint32_t>(r.tx_pa + offset + 48));
    __atomic_thread_fence(__ATOMIC_RELEASE);
    wp = next;
    if (data) {
        if (++r.queued >= 16 || !r.ba.tx) r.kick();
    } else r.half(0x3b0) = next;
    ++r.sent;
    return true;
}

static NicDev* attach(Device& dev, const abi::PciDevInfo& p, const Efuse& efuse) {
    usr::init_heap(&dev.ring);
    auto* mem = usr::malloc(sizeof(Radio));
    if (!mem) return nullptr;
    auto* r = new (mem) Radio{dev};
    wifi::WifiRadio hw{};
    hw.name = "rtl8822ce";
    __builtin_memcpy(hw.mac, efuse.mac(), 6);
    hw.caps = wifi::kWifiCap2Ghz | wifi::kWifiCap5Ghz | wifi::kWifiCapHwCrypto;
    hw.freqs = Radio::freqs;
    hw.freq_count = sizeof(Radio::freqs) / sizeof(*Radio::freqs);
    hw.prefer_5ghz = true;
    hw.prefer_strong_5ghz = true;
    hw.ctx = r;
    hw.set_freq = [](void* ctx, uint16_t freq) { return radio(ctx).ready && radio(ctx).tune(freq); };
    hw.set_bssid = [](void* ctx, const uint8_t* addr) {
        auto& dev = radio(ctx);
        if (!dev.ready) return;
        if (dev.adaptive) dev.command(1);
        dev.adaptive = dev.ldpc = false;
        dev.ccmp.set_bssid(dev, addr);
        dev.address(0x618, addr);
    };
    hw.set_filter = [](void* ctx, bool scan) { if (radio(ctx).ready) radio(ctx).modify(0x608, 0xc0, scan ? 0 : 0xc0); };
    hw.set_rx_ccmp = [](void* ctx, const uint8_t* key) {
        auto& dev = radio(ctx);
        if (!dev.ready) return false;
        dev.drain_tx();
        return dev.ready && dev.ccmp.install(dev, key);
    };
    hw.set_group_ccmp = [](void* ctx, uint8_t id, const uint8_t* key) {
        auto& dev = radio(ctx);
        return dev.ready && dev.ccmp.install_group(dev, id, key);
    };
    hw.tx_80211 = [](void* ctx, const uint8_t* frame, size_t len, bool mgmt) {
        return transmit(ctx, frame, len, mgmt, false);
    };
    hw.tx_ccmp = [](void* ctx, const uint8_t* frame, size_t len, const uint8_t*) {
        return transmit(ctx, frame, len, false, true);
    };
    hw.rx_crypto = [](void* ctx, const uint8_t* frame, size_t len) {
        auto& dev = radio(ctx);
        const auto* desc = reinterpret_cast<const uint32_t*>(dev.buffers + dev.rp * Radio::stride);
        return dev.ccmp.receive(abi::le32_to_cpu(desc[0]), frame, len);
    };
    hw.rx_has_pending = pending;
    hw.rx_80211 = receive;
    hw.rx_repost = repost;
    hw.hears_beacons = true;
    hw.set_ofdm_rates = [](void* ctx, uint8_t mask) {
        auto& r = radio(ctx);
        r.rate = r.basic_rate();
        constexpr uint8_t mbps[] = {6, 9, 12, 18, 24, 36, 48, 54};
        for (unsigned i = 0; i < sizeof(mbps); ++i)
            if (mask & (1u << i)) r.rate = {uint8_t(4 + i), uint8_t(r.channel > 14 ? 7 : 6), mbps[i]};
    };
    hw.ht_caps = 3u << 5; // receive short GI at 20 and 40 MHz
    hw.large_amsdu_tx = true;
    hw.ampdu_64k = true;
    r->ba.extra = &r->reorder;
    r->ba.tx_window = 64;
    hw.ba = &r->ba;
    // The MAC responds to incoming aggregates. WifiSta reorders TID 0.
    hw.configure_ba = [](void* ctx, bool tx, uint16_t, unsigned window) {
        auto& r = radio(ctx);
        if (!r.ready) return false;
        if (!tx) return true;
        r.kick();
        r.limit = TxPolicy::limit(window, r.exponent);
        return r.limit != 0;
    };
    hw.kick_ba = [](void* ctx) { radio(ctx).kick(); };
    hw.tx_poll = hw.kick_ba;
    hw.tx_pending = [](void* ctx) { return radio(ctx).outstanding() != 0; };
    hw.tx_busy = [](void* ctx) { return radio(ctx).outstanding() >= 4; };
    hw.tx_congested = [](void* ctx) { return radio(ctx).outstanding() >= Radio::count - 8; };
    hw.limit_channel = [](void*, uint16_t freq, wifi::Channel& ch) {
        if (ch.width < 40) return;
        if (freq < 5000) {
            ch.width = 20;
            ch.secondary = 0;
            return;
        }
        const int second = freq + 20 * ch.secondary;
        for (uint16_t allowed : Radio::freqs) if (second == allowed) return;
        ch.width = 20;
        ch.secondary = 0;
        ch.center80 = 0;
    };
    hw.set_phy = [](void* ctx, wifi::Phy mode, const wifi::Channel& ch) {
        auto& r = radio(ctx);
        if (!r.ready) return false;
        if (mode == wifi::Phy::Legacy) return true;
        const bool five = r.channel > 14;
        const bool vht = mode == wifi::Phy::Vht && five;
        if (ch.width > 20 && !r.tune((five ? 5000 : 2407) + 5*r.channel, ch.width, ch.secondary, ch.center80))
            return false;
        // Explicit fallback if the firmware mailbox is unavailable.
        const bool two = ch.streams == 2;
        const uint16_t mbps = (ch.width == 80 ? 585 : ch.width == 40 ? 270 : 130) / (two ? 1 : 2);
        if (vht && ch.width == 80) {
            r.rate = {0x30, 10, 175}; // VHT MCS 4, one spatial stream
        } else if (vht) {
            r.rate = two ? Radio::Rate{0x3d, 9, mbps} : Radio::Rate{0x33, 10, mbps};
        } else {
            const uint8_t id = five ? 4 : 2;
            r.rate = two ? Radio::Rate{0x1b, id, mbps} : Radio::Rate{0x13, uint8_t(id + 1), mbps};
        }
        r.spacing = ch.mpdu_spacing;
        r.exponent = ch.ampdu_exponent & 3;
        r.rate.id = vht ? (two ? 9 : 10) : r.rate.id;
        r.ldpc = vht && ch.ldpc;
        const bool sgi = vht && ch.width == 80 && ch.sgi80;
        // MEDIA_STATUS connected, then RA_INFO with power training disabled.
        const unsigned config = 0x40000040u | (r.rate.id << 16) | (unsigned(sgi) << 23) |
                                (r.bandwidth << 24) | (unsigned(r.ldpc) << 26) | (unsigned(vht) << 28);
        r.adaptive = r.command(0x101) && r.command(config, TxPolicy::mask(vht, two));
        return true;
    };
    hw.tx_rate = [](void* ctx) { return radio(ctx).rate.mbps; };
    hw.ack_irq = [](void* ctx) { if (radio(ctx).ready) radio(ctx).dword(0xb4) = 1; };
    hw.diag = [](void* ctx, char* buf, size_t max) {
        if (max < 240) return;
        const auto& dev = radio(ctx);
        size_t n = 0;
        auto field = [&](const char* name, unsigned value) {
            while (*name) buf[n++] = *name++;
            n = usr::append_uint(buf, n, value);
        };
        field("rx=", dev.received);
        field(" tx=", dev.sent);
        field(" cam=", dev.ccmp.active);
        field(" aes_tx=", dev.ccmp.tx);
        field(" aes_rx=", dev.ccmp.rx);
        field(" aes_group=", dev.ccmp.groups);
        field(" rejected=", dev.ccmp.rejected);
        field(" ra=", dev.adaptive);
        field(" reports=", dev.reports);
        field(" changes=", dev.changes);
        field(" code=", dev.rate.code);
        field(" multi_ack=", dev.multi_ack);
        field(" ldpc=", dev.ldpc);
        buf[n] = 0;
    };
    hw.stop = [](void* ctx) {
        auto& r = radio(ctx);
        if (!r.ready) return;
        r.stop();
        r.power_off();
    };
    hw.suspend = hw.stop;
    hw.failed = [](void* ctx) { return !radio(ctx).ready; };
    hw.restart = [](wifi::WifiRadio& hw) { return radio(hw.ctx).restart(); };
    hw.destroy = [](void* ctx) { usr::free(ctx); };
    NicDev* nic = wifi::wifi_create_nic(r->ring, hw);
    if (!nic || !r->start(nic, p, efuse)) {
        r->stop();
        nic_free(nic);
        usr::free(r);
        return nullptr;
    }
    return nic;
}
