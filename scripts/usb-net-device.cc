// Emulated USB network adapter for QEMU's usb-redir: NCM, ECM and RNDIS functions that check what the host sends
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// usb-net-device <usb socket> <network socket> <function>[,<function>...] [option=value...]
// Each function (vendor, ncm, ecm, rndis) is a configuration of the device. The sockets belong to QEMU:
//   -chardev socket,id=c,path=<usb socket>,server=on,wait=off -device usb-redir,chardev=c
//   -netdev stream,id=n,server=on,addr.type=unix,addr.path=<network socket>

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include <usbredirparser.h>

namespace {

using Bytes = std::vector<uint8_t>;

enum class Kind { kVendor, kNcm, kEcm, kRndis };

uint32_t rd16(const uint8_t* p) { return p[0] | p[1] << 8; }
uint32_t rd32(const uint8_t* p) { return rd16(p) | rd16(p + 2) << 16; }
void wr16(uint8_t* p, uint32_t v) { p[0] = v, p[1] = v >> 8; }
void wr32(uint8_t* p, uint32_t v) { wr16(p, v), wr16(p + 2, v >> 16); }
void add16(Bytes& b, uint32_t v) { b.push_back(v), b.push_back(v >> 8); }
void add32(Bytes& b, uint32_t v) { add16(b, v), add16(b, v >> 16); }
uint64_t now_us() {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000ull + t.tv_nsec / 1000;
}

struct Options {
    std::map<std::string, uint32_t> v{
        {"speed", 2},        // 2 = high, 3 = super
        {"in", 16384},       // dwNtbInMaxSize
        {"out", 16384},      // dwNtbOutMaxSize, RNDIS MaxTransferSize
        {"frames", 0},       // wNtbOutMaxDatagrams (0 = no limit), RNDIS MaxPacketsPerTransfer
        {"div", 4},          // payload divisor and remainder
        {"rem", 0},
        {"ndpalign", 4},
        {"rndisalign", 0},   // PacketAlignmentFactor
        {"ndps", 1},         // datagram pointer tables per block sent to the host
        {"blocklen", 1},     // 0 = leave wBlockLength out
        {"hold", 0},         // microseconds to collect frames for a transfer
        {"outdelay", 0},     // microseconds until a write of the host completes
        {"caps", 0x19},      // NCM bmNetworkCapabilities
        {"linkdelay", 300},  // milliseconds until the link comes up
        {"fail", 0},         // 1 = NCM answers no GET_NTB_PARAMETERS
    };
    uint32_t operator[](const char* k) const { return v.at(k); }
};

constexpr uint8_t kEpNotify = 0x81, kEpIn = 0x82, kEpOut = 0x03;
constexpr uint8_t kMac[6] = {0x52, 0x54, 0x00, 0x12, 0x34, 0x56};

class Device {
public:
    Device(int usb, int net, std::vector<Kind> configs, const Options& o) : usb_(usb), net_(net), configs_(std::move(configs)), opt_(o) {}
    int run();

private:
    const int usb_, net_;
    const std::vector<Kind> configs_;
    const Options opt_;
    usbredirparser* p_ = nullptr;

    uint8_t config_ = 0, alt_ = 0;
    bool promisc_ = false;
    bool intr_on_ = false, filter_ = false, link_ = false, crc_off_ = false;
    uint64_t link_at_ = 0, keepalive_at_ = 0, hold_until_ = 0;
    uint32_t ntb_in_ = 0, rndis_in_ = 0, seq_out_ = 0, seq_in_ = 0, intr_id_ = 0;
    bool rndis_ready_ = false, keepalive_open_ = false;

    std::deque<std::pair<uint64_t, uint32_t>> in_; // waiting bulk reads: packet id, length
    std::deque<std::pair<uint64_t, std::pair<uint64_t, usb_redir_bulk_packet_header>>> out_; // writes to complete: time, id
    std::deque<Bytes> frames_;                     // for the host
    std::deque<Bytes> notes_, replies_;            // notifications and RNDIS messages
    Bytes ecm_, net_in_;
    uint32_t last_len_ = 0;

    uint64_t rx_frames_ = 0, rx_xfers_ = 0, tx_frames_ = 0, tx_xfers_ = 0, dropped_ = 0;
    uint32_t rx_most_ = 0, tx_most_ = 0, violations_ = 0, keepalives_ = 0;

    Kind kind() const { return config_ ? configs_[config_ - 1] : Kind::kVendor; }
    uint32_t mps() const { return opt_["speed"] >= 3 ? 1024 : 512; }
    bool data_on() const { return config_ && (kind() == Kind::kRndis ? filter_ : kind() != Kind::kVendor && alt_ == 1); }

    [[gnu::format(printf, 2, 3)]] void bad(const char* fmt, ...) {
        va_list a;
        va_start(a, fmt);
        fputs("VIOLATION: ", stdout);
        vprintf(fmt, a);
        putchar('\n');
        va_end(a);
        ++violations_;
    }

    Bytes config_desc(size_t i) const;
    bool get_descriptor(uint16_t value, Bytes& out) const;
    void send_ep_info();
    void reset_function();
    bool control(const usb_redir_control_packet_header& h, const uint8_t* data, uint32_t len, Bytes& out);
    bool ncm_control(uint8_t req, uint16_t value, const uint8_t* data, uint32_t len, Bytes& out);
    void rndis_message(const uint8_t* m, uint32_t len);
    void rndis_reply(Bytes m) {
        wr32(m.data() + 4, m.size());
        replies_.push_back(std::move(m));
        notes_.push_back({1, 0, 0, 0, 0, 0, 0, 0});
    }
    void host_data(const uint8_t* d, uint32_t len);
    void host_ntb(const uint8_t* d, uint32_t len);
    void host_rndis(const uint8_t* d, uint32_t len);
    void to_net(const uint8_t* f, uint32_t len);
    Bytes build(uint32_t room, uint32_t* count);
    Bytes build_ntb(uint32_t room, uint32_t* count);
    Bytes build_rndis(uint32_t room, uint32_t* count);
    void pump();
    bool read_net();
    void timers();
    int timeout() const;

    static Device* self(void* v) { return static_cast<Device*>(v); }
    void callbacks();
};

// Standard and class descriptors

Bytes Device::config_desc(size_t i) const {
    const Kind k = configs_[i];
    const bool ss = opt_["speed"] >= 3, vendor = k == Kind::kVendor, rndis = k == Kind::kRndis;
    Bytes b{9, 2, 0, 0, static_cast<uint8_t>(vendor ? 1 : 2), static_cast<uint8_t>(i + 1), 0, 0xA0, 50};
    auto put = [&](std::initializer_list<int> l) { for (int v : l) b.push_back(v); };
    auto ep = [&](int addr, int attr, uint32_t size, int interval) {
        put({7, 5, addr, attr, static_cast<int>(size & 255), static_cast<int>(size >> 8), interval});
        if (ss) put({6, 0x30, attr == 2 ? 3 : 0, 0, attr == 3 ? 16 : 0, 0});
    };
    if (vendor) {
        put({9, 4, 0, 0, 2, 0xFF, 0xFF, 0, 0});
        ep(kEpIn, 2, mps(), 0);
        ep(kEpOut, 2, mps(), 0);
    } else if (rndis) { // without a union descriptor, which some devices leave out
        put({9, 4, 0, 0, 1, 0xE0, 1, 3, 0, 5, 0x24, 0, 0x10, 1, 5, 0x24, 1, 0, 1, 4, 0x24, 2, 0});
        ep(kEpNotify, 3, 16, 9);
        put({9, 4, 1, 0, 2, 0x0A, 0, 0, 0});
        ep(kEpIn, 2, mps(), 0);
        ep(kEpOut, 2, mps(), 0);
    } else {
        const bool ncm = k == Kind::kNcm;
        put({9, 4, 0, 0, 1, 2, ncm ? 0x0D : 6, 0, 0, 5, 0x24, 0, 0x10, 1, 5, 0x24, 6, 0, 1});
        put({13, 0x24, 0x0F, 3, 0, 0, 0, 0, 1514 & 255, 1514 >> 8, 0, 0, 0});
        if (ncm) put({6, 0x24, 0x1A, 0, 1, static_cast<int>(opt_["caps"])});
        ep(kEpNotify, 3, 16, 9);
        put({9, 4, 1, 0, 0, 0x0A, 0, ncm ? 1 : 0, 0});
        put({9, 4, 1, 1, 2, 0x0A, 0, ncm ? 1 : 0, 0});
        ep(kEpIn, 2, mps(), 0);
        ep(kEpOut, 2, mps(), 0);
    }
    wr16(b.data() + 2, b.size());
    return b;
}

bool Device::get_descriptor(uint16_t value, Bytes& out) const {
    const uint8_t index = value & 255;
    const bool ss = opt_["speed"] >= 3;
    auto text = [&](const char* s) {
        out = {static_cast<uint8_t>(2 + 2 * strlen(s)), 3};
        for (; *s; ++s) add16(out, static_cast<uint8_t>(*s));
    };
    switch (value >> 8) {
    case 1:
        out = {18, 1, 0, static_cast<uint8_t>(ss ? 3 : 2), 0, 0, 0, static_cast<uint8_t>(ss ? 9 : 64),
               0x6B, 0x1D, 0x04, 0x01, 0, 1, 1, 2, 0, static_cast<uint8_t>(configs_.size())};
        return true;
    case 2:
        if (index >= configs_.size()) return false;
        out = config_desc(index);
        return true;
    case 3:
        if (index == 0) out = {4, 3, 9, 4};
        else if (index == 1) text("krnl");
        else if (index == 2) text("emulated network adapter");
        else if (index == 3) text("525400123456");
        else return false;
        return true;
    }
    return false;
}

void Device::send_ep_info() {
    usb_redir_interface_info_header ifc{};
    usb_redir_ep_info_header e{};
    for (int i = 0; i < 32; ++i) e.type[i] = usb_redir_type_invalid;
    e.type[0] = e.type[16] = usb_redir_type_control;
    auto set = [&](uint8_t addr, uint8_t type, uint8_t iface, uint32_t size, uint8_t interval) {
        const int i = (addr & 0x80) >> 3 | (addr & 15);
        e.type[i] = type, e.interface[i] = iface, e.max_packet_size[i] = size, e.interval[i] = interval;
    };
    const Kind k = kind();
    if (config_) {
        const bool vendor = k == Kind::kVendor;
        ifc.interface_count = vendor ? 1 : 2;
        ifc.interface_class[0] = vendor ? 0xFF : k == Kind::kRndis ? 0xE0 : 2;
        ifc.interface[1] = 1;
        ifc.interface_class[1] = 0x0A;
        if (!vendor) set(kEpNotify, usb_redir_type_interrupt, 0, 16, 9);
        if (vendor || k == Kind::kRndis || alt_ == 1) {
            set(kEpIn, usb_redir_type_bulk, !vendor, mps(), 0);
            set(kEpOut, usb_redir_type_bulk, !vendor, mps(), 0);
        }
    }
    usbredirparser_send_interface_info(p_, &ifc);
    usbredirparser_send_ep_info(p_, &e);
}

void Device::reset_function() {
    in_.clear(), frames_.clear(), notes_.clear(), replies_.clear(), ecm_.clear();
    promisc_ = filter_ = link_ = crc_off_ = rndis_ready_ = keepalive_open_ = false;
    link_at_ = keepalive_at_ = hold_until_ = 0;
    ntb_in_ = opt_["in"];
    seq_out_ = seq_in_ = 0;
}

// Requests

bool Device::ncm_control(uint8_t req, uint16_t value, const uint8_t* data, uint32_t len, Bytes& out) {
    const uint8_t caps = opt_["caps"];
    if (req != 0x80 && alt_ != 0) bad("NCM request %02x outside alternate setting 0", req);
    switch (req) {
    case 0x80: // GET_NTB_PARAMETERS
        if (opt_["fail"]) return false;
        add16(out, 28), add16(out, 1);
        add32(out, opt_["in"]);
        add16(out, opt_["div"]), add16(out, opt_["rem"]), add16(out, opt_["ndpalign"]), add16(out, 0);
        add32(out, opt_["out"]);
        add16(out, opt_["div"]), add16(out, opt_["rem"]), add16(out, opt_["ndpalign"]), add16(out, opt_["frames"]);
        return true;
    case 0x86: // SET_NTB_INPUT_SIZE
        if (len != 4 || rd32(data) < 2048 || rd32(data) > opt_["in"]) {
            bad("NTB input size %u of %u bytes", len >= 4 ? rd32(data) : 0, len);
            return false;
        }
        ntb_in_ = rd32(data);
        return true;
    case 0x88: // SET_MAX_DATAGRAM_SIZE
        if (!(caps & 8) || len != 2) bad("datagram size request without the capability");
        return caps & 8;
    case 0x8A: // SET_CRC_MODE
        if (!(caps & 16)) bad("CRC mode request without the capability");
        crc_off_ = value == 0;
        return caps & 16;
    }
    bad("unexpected NCM request %02x", req);
    return false;
}

bool Device::control(const usb_redir_control_packet_header& h, const uint8_t* data, uint32_t len, Bytes& out) {
    if (h.requesttype == 0x80 && h.request == 6) return get_descriptor(h.value, out);
    if (h.requesttype == 0x80 && h.request == 0) {
        out = {0, 0};
        return true;
    }
    if (h.requesttype == 0x02 && h.request == 1) return true; // clear halt
    if ((h.requesttype & 0x60) != 0x20 || h.index != 0) return false;
    const Kind k = kind();
    if (k == Kind::kRndis && h.requesttype == 0x21 && h.request == 0) {
        rndis_message(data, len);
        return true;
    }
    if (k == Kind::kRndis && h.requesttype == 0xA1 && h.request == 1) {
        if (h.length < 1025) bad("response buffer of %u bytes", h.length);
        if (replies_.empty()) {
            out = {0};
        } else {
            out = replies_.front();
            replies_.pop_front();
        }
        return true;
    }
    if ((k == Kind::kEcm || k == Kind::kNcm) && h.requesttype == 0x21 && h.request == 0x43) {
        if (k == Kind::kNcm && !(opt_["caps"] & 1)) bad("packet filter request without the capability");
        promisc_ = h.value & 1u;
        return true;
    }
    if (k == Kind::kNcm) return ncm_control(h.request, h.value, data, len, out);
    return false;
}

void Device::rndis_message(const uint8_t* m, uint32_t len) {
    if (len < 12 || rd32(m + 4) != len) return bad("RNDIS message of %u bytes says %u", len, len >= 8 ? rd32(m + 4) : 0);
    const uint32_t type = rd32(m), id = rd32(m + 8);
    Bytes r;
    auto begin = [&](uint32_t status) { add32(r, type | 0x80000000u), add32(r, 0), add32(r, id), add32(r, status); };
    if (type != 2 && type != 3 && !rndis_ready_) bad("RNDIS message %u before the initialization", type);
    switch (type) {
    case 2:
        if (len != 24 || rd32(m + 12) != 1) return bad("RNDIS initialization");
        rndis_in_ = rd32(m + 20);
        rndis_ready_ = true;
        begin(0);
        for (uint32_t v : {1u, 0u, 1u, 0u, std::max(1u, opt_["frames"]), opt_["out"], opt_["rndisalign"], 0u, 0u}) add32(r, v);
        // A message of the device comes first and must not be taken for the answer.
        rndis_reply({7, 0, 0, 0, 0, 0, 0, 0, 0x0C, 0, 1, 0x40, 0, 0, 0, 0, 0, 0, 0, 0});
        return rndis_reply(r);
    case 3:
        puts("halted by the host");
        rndis_ready_ = filter_ = false;
        return;
    case 4: {
        if (len < 28 || rd32(m + 20) + 8 + rd32(m + 16) > len) return bad("RNDIS query");
        const uint32_t oid = rd32(m + 12);
        const bool known = oid == 0x01010101 || oid == 0x00010114;
        begin(known ? 0 : 0xC00000BBu);
        Bytes v;
        if (oid == 0x01010101) v.assign(kMac, kMac + 6);
        if (oid == 0x00010114) add32(v, link_ ? 0 : 1);
        add32(r, v.size()), add32(r, known ? 16 : 0);
        r.insert(r.end(), v.begin(), v.end());
        return rndis_reply(r);
    }
    case 5:
        if (len < 32 || rd32(m + 16) != 4 || rd32(m + 20) + 12 > len) return bad("RNDIS set");
        if (rd32(m + 12) == 0x0001010E) {
            const uint32_t filter = rd32(m + 8 + rd32(m + 20));
            promisc_ = filter & 0x20u;
            filter_ = filter != 0;
            link_at_ = now_us() + opt_["linkdelay"] * 1000ull;
        }
        begin(0);
        return rndis_reply(r);
    case 0x80000008u:
        if (!keepalive_open_ || len != 16 || id != 0x1234 || rd32(m + 12)) bad("RNDIS keepalive completion");
        keepalive_open_ = false;
        ++keepalives_;
        return;
    }
    bad("RNDIS message type %08x", type);
}

// Frames from the host

void Device::to_net(const uint8_t* f, uint32_t len) {
    if (len < 60 || len > 1514) return bad("frame of %u bytes", len);
    ++rx_frames_;
    Bytes b{static_cast<uint8_t>(len >> 24), static_cast<uint8_t>(len >> 16), static_cast<uint8_t>(len >> 8), static_cast<uint8_t>(len)};
    b.insert(b.end(), f, f + len);
    for (size_t at = 0; at < b.size();) {
        const ssize_t n = send(net_, b.data() + at, b.size() - at, MSG_NOSIGNAL);
        if (n > 0) {
            at += n;
        } else if (n < 0 && errno == EAGAIN) {
            pollfd w{net_, POLLOUT, 0};
            poll(&w, 1, 1000);
        } else {
            return;
        }
    }
}

void Device::host_ntb(const uint8_t* d, uint32_t len) {
    if (len < 28 || rd32(d) != 0x484D434E || rd16(d + 4) != 12) return bad("NTB header, %u bytes", len);
    if (len > opt_["out"]) bad("NTB of %u bytes, maximum %u", len, opt_["out"]);
    if (rd16(d + 8) != len) bad("block length %u of a transfer of %u", rd16(d + 8), len);
    if (len % mps() == 0 && len < opt_["out"]) bad("NTB of %u bytes does not end in a short packet", len);
    if (rd16(d + 6) != (seq_out_ & 0xFFFF)) bad("sequence %u, expected %u", rd16(d + 6), seq_out_);
    ++seq_out_;
    uint32_t frames = 0, tables = 0;
    for (uint32_t at = rd16(d + 10); at; at = rd16(d + at + 6)) {
        if (++tables > 16 || at < 12 || at + 16 > len || at % opt_["ndpalign"]) return bad("pointer table at %u", at);
        const uint32_t n = rd16(d + at + 4);
        if (rd32(d + at) != 0x304D434E || n < 16 || n % 4 || at + n > len) return bad("pointer table of %u bytes", n);
        uint32_t e = 8;
        for (; e + 4 <= n && rd16(d + at + e); e += 4) {
            const uint32_t pos = rd16(d + at + e), size = rd16(d + at + e + 2);
            if (pos + size > len) return bad("datagram %u+%u outside the block", pos, size);
            if ((pos + 14) % opt_["div"] != opt_["rem"]) bad("datagram at %u, payload divisor %u remainder %u", pos, opt_["div"], opt_["rem"]);
            to_net(d + pos, size);
            ++frames;
        }
        if (e + 4 > n || rd32(d + at + e)) bad("pointer table without an empty last entry");
    }
    if (opt_["frames"] && frames > opt_["frames"]) bad("%u datagrams, maximum %u", frames, opt_["frames"]);
    rx_most_ = std::max(rx_most_, frames);
}

void Device::host_rndis(const uint8_t* d, uint32_t len) {
    if (len > opt_["out"]) bad("transfer of %u bytes, maximum %u", len, opt_["out"]);
    if (len % mps() == 0 && len < opt_["out"]) bad("transfer of %u bytes does not end in a short packet", len);
    uint32_t frames = 0;
    for (uint32_t at = 0; at < len;) {
        const uint8_t* m = d + at;
        if (at % (1u << opt_["rndisalign"])) bad("message at %u", at);
        if (len - at < 44 || rd32(m) != 1 || rd32(m + 4) < 44 || rd32(m + 4) > len - at) return bad("packet message at %u of %u", at, len);
        const uint32_t pos = rd32(m + 8) + 8, size = rd32(m + 12);
        if (pos < 44 || pos + size > rd32(m + 4)) return bad("packet data %u+%u", pos, size);
        to_net(m + pos, size);
        ++frames;
        at += rd32(m + 4);
    }
    if (frames > std::max(1u, opt_["frames"])) bad("%u packets, maximum %u", frames, opt_["frames"]);
    rx_most_ = std::max(rx_most_, frames);
}

void Device::host_data(const uint8_t* d, uint32_t len) {
    if (!data_on()) return bad("data while the function is off");
    if (len) ++rx_xfers_;
    if (kind() == Kind::kNcm) {
        if (len) host_ntb(d, len);
    } else if (kind() == Kind::kRndis) {
        if (len) host_rndis(d, len);
        else bad("empty RNDIS transfer");
    } else {
        ecm_.insert(ecm_.end(), d, d + len);
        if (len && len % mps() == 0) return; // the frame goes on
        to_net(ecm_.data(), ecm_.size());
        rx_most_ = std::max(rx_most_, 1u);
        ecm_.clear();
    }
}

// Frames for the host

Bytes Device::build_ntb(uint32_t room, uint32_t* count) {
    const uint32_t max = std::min(room, ntb_in_), tables = std::max(1u, opt_["ndps"]), nalign = std::max(4u, opt_["ndpalign"]);
    Bytes b(12);
    std::vector<std::pair<uint32_t, uint32_t>> at;
    while (!frames_.empty()) {
        const Bytes& f = frames_.front();
        uint32_t pos = b.size();
        while ((pos + 14) % opt_["div"] != opt_["rem"]) ++pos;
        // Pointer tables follow at the end of the block.
        if (pos + f.size() + tables * (nalign + 12) + 4 * (at.size() + 1) > max) break;
        b.resize(pos);
        b.insert(b.end(), f.begin(), f.end());
        at.emplace_back(pos, f.size());
        frames_.pop_front();
    }
    *count = at.size();
    uint32_t link = 10;
    for (uint32_t t = 0, i = 0; t < tables && i < at.size(); ++t) {
        uint32_t n = t + 1 == tables ? at.size() - i : (at.size() + tables - 1) / tables;
        n = std::min<uint32_t>(n, at.size() - i);
        while (b.size() % nalign) b.push_back(0);
        const uint32_t pos = b.size();
        wr16(b.data() + link, pos);
        add32(b, 0x304D434E), add16(b, 12 + 4 * n), add16(b, 0);
        for (; n; --n, ++i) add16(b, at[i].first), add16(b, at[i].second);
        add32(b, 0);
        link = pos + 6;
    }
    wr32(b.data(), 0x484D434E), wr16(b.data() + 4, 12), wr16(b.data() + 6, seq_in_++);
    wr16(b.data() + 8, opt_["blocklen"] ? b.size() : 0);
    return b;
}

// Every other message keeps a gap in front of its data, as the offset field allows.
Bytes Device::build_rndis(uint32_t room, uint32_t* count) {
    const uint32_t max = std::min(room, rndis_in_), align = 1u << opt_["rndisalign"];
    Bytes b;
    while (!frames_.empty()) {
        const Bytes& f = frames_.front();
        const uint32_t at = (b.size() + align - 1) / align * align, gap = *count & 1 ? 8 : 0;
        if (at + 44 + gap + f.size() > max) break;
        if (*count) wr32(b.data() + b.size() - last_len_ + 4, last_len_ + at - b.size());
        b.resize(at + 44 + gap);
        uint8_t* m = b.data() + at;
        wr32(m, 1), wr32(m + 4, 44 + gap + f.size()), wr32(m + 8, 36 + gap), wr32(m + 12, f.size());
        b.insert(b.end(), f.begin(), f.end());
        last_len_ = 44 + gap + f.size();
        frames_.pop_front();
        ++*count;
    }
    return b;
}

Bytes Device::build(uint32_t room, uint32_t* count) {
    if (kind() == Kind::kNcm) return build_ntb(room, count);
    if (kind() == Kind::kRndis) return build_rndis(room, count);
    Bytes b = std::move(frames_.front());
    frames_.pop_front();
    *count = 1;
    return b;
}

void Device::pump() {
    while (intr_on_ && !notes_.empty()) {
        usb_redir_interrupt_packet_header h{kEpNotify, usb_redir_success, static_cast<uint16_t>(notes_.front().size())};
        usbredirparser_send_interrupt_packet(p_, intr_id_++, &h, notes_.front().data(), notes_.front().size());
        notes_.pop_front();
    }
    for (; !out_.empty() && now_us() >= out_.front().first; out_.pop_front()) {
        usbredirparser_send_bulk_packet(p_, out_.front().second.first, &out_.front().second.second, nullptr, 0);
    }
    while (data_on() && !in_.empty() && !frames_.empty() && now_us() >= hold_until_) {
        const auto [id, room] = in_.front();
        in_.pop_front();
        uint32_t count = 0;
        Bytes b = build(room, &count);
        if (!count) {
            bad("no frame fits a read of %u bytes", room);
            frames_.pop_front();
        }
        tx_frames_ += count, ++tx_xfers_;
        tx_most_ = std::max(tx_most_, count);
        usb_redir_bulk_packet_header h{kEpIn, usb_redir_success, static_cast<uint16_t>(b.size()), 0, static_cast<uint16_t>(b.size() >> 16)};
        usbredirparser_send_bulk_packet(p_, id, &h, b.data(), b.size());
    }
}

bool Device::read_net() {
    uint8_t buf[65536];
    const ssize_t n = recv(net_, buf, sizeof(buf), 0);
    if (n <= 0) return n < 0 && errno == EAGAIN;
    net_in_.insert(net_in_.end(), buf, buf + n);
    size_t at = 0;
    while (net_in_.size() - at >= 4) {
        const uint8_t* h = net_in_.data() + at;
        const size_t len = static_cast<size_t>(h[0]) << 24 | h[1] << 16 | h[2] << 8 | h[3];
        if (net_in_.size() - at - 4 < len) break;
        // Model the adapter's destination filter independently of net-srv.
        const bool other = len >= 6 && !(h[4] & 1u) && memcmp(h + 4, kMac, 6);
        if (other && !promisc_) {
            at += 4 + len;
            continue;
        }
        if (!data_on() || !link_ || frames_.size() >= 1024 || len > 1514) {
            ++dropped_;
        } else {
            if (frames_.empty()) hold_until_ = now_us() + opt_["hold"];
            frames_.emplace_back(h + 4, h + 4 + len);
        }
        at += 4 + len;
    }
    net_in_.erase(net_in_.begin(), net_in_.begin() + at);
    return true;
}

void Device::timers() {
    const uint64_t t = now_us();
    if (link_at_ && t >= link_at_) {
        link_at_ = 0;
        link_ = true;
        if (kind() == Kind::kRndis) {
            rndis_reply({7, 0, 0, 0, 0, 0, 0, 0, 0x0B, 0, 1, 0x40, 0, 0, 0, 0, 0, 0, 0, 0});
            keepalive_at_ = t + 100000;
        } else {
            notes_.push_back({0xA1, 0, 1, 0, 0, 0, 0, 0});
        }
    }
    if (keepalive_at_ && t >= keepalive_at_) {
        keepalive_at_ = 0;
        keepalive_open_ = true;
        rndis_reply({8, 0, 0, 0, 0, 0, 0, 0, 0x34, 0x12, 0, 0});
    }
}

int Device::timeout() const {
    uint64_t at = now_us() + 1000000;
    for (uint64_t t : {link_at_, keepalive_at_, frames_.empty() ? 0 : hold_until_, out_.empty() ? 0 : out_.front().first}) if (t) at = std::min(at, t);
    const uint64_t t = now_us();
    return at > t ? static_cast<int>((at - t + 999) / 1000) : 0;
}

void Device::callbacks() {
    p_->priv = this;
    p_->log_func = [](void*, int level, const char* msg) { if (level <= usbredirparser_warning) printf("usbredir: %s\n", msg); };
    p_->read_func = [](void* v, uint8_t* d, int n) -> int {
        const ssize_t r = recv(self(v)->usb_, d, n, 0);
        return r > 0 ? static_cast<int>(r) : r < 0 && errno == EAGAIN ? 0 : -1;
    };
    p_->write_func = [](void* v, uint8_t* d, int n) -> int {
        const ssize_t r = send(self(v)->usb_, d, n, MSG_NOSIGNAL);
        return r >= 0 ? static_cast<int>(r) : errno == EAGAIN ? 0 : -1;
    };
    p_->hello_func = [](void* v, usb_redir_hello_header*) {
        Device* d = self(v);
        d->send_ep_info();
        usb_redir_device_connect_header c{static_cast<uint8_t>(d->opt_["speed"]), 0, 0, 0, 0x1D6B, 0x0104, 0x0100};
        usbredirparser_send_device_connect(d->p_, &c);
    };
    p_->reset_func = [](void* v) {
        Device* d = self(v);
        d->config_ = d->alt_ = 0;
        d->intr_on_ = false;
        d->reset_function();
    };
    p_->set_configuration_func = [](void* v, uint64_t id, usb_redir_set_configuration_header* h) {
        Device* d = self(v);
        const bool ok = h->configuration <= d->configs_.size();
        if (ok) {
            d->config_ = h->configuration;
            d->alt_ = 0;
            d->reset_function();
            printf("configuration %u\n", d->config_);
        }
        d->send_ep_info();
        usb_redir_configuration_status_header s{static_cast<uint8_t>(ok ? usb_redir_success : usb_redir_stall), d->config_};
        usbredirparser_send_configuration_status(d->p_, id, &s);
    };
    p_->get_configuration_func = [](void* v, uint64_t id) {
        usb_redir_configuration_status_header s{usb_redir_success, self(v)->config_};
        usbredirparser_send_configuration_status(self(v)->p_, id, &s);
    };
    p_->set_alt_setting_func = [](void* v, uint64_t id, usb_redir_set_alt_setting_header* h) {
        Device* d = self(v);
        const bool cdc = d->kind() == Kind::kNcm || d->kind() == Kind::kEcm;
        const bool ok = d->config_ && h->interface <= 1 && h->alt <= (cdc && h->interface == 1 ? 1 : 0);
        if (ok && h->interface == 1 && cdc) {
            if (!h->alt) d->reset_function();
            d->alt_ = h->alt;
            if (h->alt) {
                d->notes_.push_back({0xA1, 0, 0, 0, 0, 0, 0, 0});
                d->link_at_ = now_us() + d->opt_["linkdelay"] * 1000ull;
            }
        }
        d->send_ep_info();
        usb_redir_alt_setting_status_header s{static_cast<uint8_t>(ok ? usb_redir_success : usb_redir_stall), h->interface, d->alt_};
        usbredirparser_send_alt_setting_status(d->p_, id, &s);
    };
    p_->get_alt_setting_func = [](void* v, uint64_t id, usb_redir_get_alt_setting_header* h) {
        usb_redir_alt_setting_status_header s{usb_redir_success, h->interface, h->interface == 1 ? self(v)->alt_ : uint8_t{0}};
        usbredirparser_send_alt_setting_status(self(v)->p_, id, &s);
    };
    static const auto kIntr = [](void* v, uint64_t id, uint8_t ep, bool on) {
        self(v)->intr_on_ = on;
        usb_redir_interrupt_receiving_status_header s{usb_redir_success, ep};
        usbredirparser_send_interrupt_receiving_status(self(v)->p_, id, &s);
    };
    p_->start_interrupt_receiving_func = [](void* v, uint64_t id, usb_redir_start_interrupt_receiving_header* h) { kIntr(v, id, h->endpoint, true); };
    p_->stop_interrupt_receiving_func = [](void* v, uint64_t id, usb_redir_stop_interrupt_receiving_header* h) { kIntr(v, id, h->endpoint, false); };
    p_->cancel_data_packet_func = [](void* v, uint64_t id) {
        Device* d = self(v);
        for (auto i = d->out_.begin(); i != d->out_.end(); ++i) {
            if (i->second.first != id) continue;
            usb_redir_bulk_packet_header h = i->second.second;
            h.status = usb_redir_cancelled;
            d->out_.erase(i);
            return usbredirparser_send_bulk_packet(d->p_, id, &h, nullptr, 0);
        }
        for (auto i = d->in_.begin(); i != d->in_.end(); ++i) {
            if (i->first != id) continue;
            d->in_.erase(i);
            usb_redir_bulk_packet_header h{kEpIn, usb_redir_cancelled, 0, 0, 0};
            return usbredirparser_send_bulk_packet(d->p_, id, &h, nullptr, 0);
        }
    };
    p_->control_packet_func = [](void* v, uint64_t id, usb_redir_control_packet_header* h, uint8_t* data, int len) {
        Device* d = self(v);
        Bytes out;
        usb_redir_control_packet_header r = *h;
        const bool ok = d->control(*h, data, len, out);
        if (out.size() > h->length) out.resize(h->length);
        r.status = ok ? usb_redir_success : usb_redir_stall;
        r.length = !ok ? 0 : h->requesttype & 0x80 ? out.size() : h->length;
        usbredirparser_send_control_packet(d->p_, id, &r, out.empty() || !ok ? nullptr : out.data(), ok ? out.size() : 0);
        usbredirparser_free_packet_data(d->p_, data);
    };
    p_->bulk_packet_func = [](void* v, uint64_t id, usb_redir_bulk_packet_header* h, uint8_t* data, int len) {
        Device* d = self(v);
        if (h->endpoint & 0x80) {
            d->in_.emplace_back(id, h->length | h->length_high << 16);
        } else {
            d->host_data(data, len);
            usb_redir_bulk_packet_header r = *h;
            r.status = usb_redir_success;
            // Writes complete one after the other, like on a wire.
            const uint64_t from = d->out_.empty() ? now_us() : d->out_.back().first;
            if (d->opt_["outdelay"]) d->out_.push_back({from + d->opt_["outdelay"], {id, r}});
            else usbredirparser_send_bulk_packet(d->p_, id, &r, nullptr, 0);
        }
        usbredirparser_free_packet_data(d->p_, data);
    };
}

int Device::run() {
    p_ = usbredirparser_create();
    callbacks();
    uint32_t caps[USB_REDIR_CAPS_SIZE]{};
    for (int c : {usb_redir_cap_connect_device_version, usb_redir_cap_ep_info_max_packet_size, usb_redir_cap_64bits_ids,
                  usb_redir_cap_32bits_bulk_length}) usbredirparser_caps_set_cap(caps, c);
    usbredirparser_init(p_, "krnl usb-net-device", caps, USB_REDIR_CAPS_SIZE, usbredirparser_fl_usb_host);
    for (bool open = true; open;) {
        pollfd w[2] = {{usb_, POLLIN, 0}, {net_, POLLIN, 0}};
        if (usbredirparser_has_data_to_write(p_)) w[0].events |= POLLOUT;
        if (poll(w, 2, timeout()) < 0 && errno != EINTR) break;
        if (w[1].revents) open &= read_net();
        if (w[0].revents & (POLLIN | POLLHUP | POLLERR)) open &= usbredirparser_do_read(p_) != usbredirparser_read_io_error;
        timers();
        pump();
        if (open && usbredirparser_has_data_to_write(p_)) open &= usbredirparser_do_write(p_) == 0;
    }
    usbredirparser_destroy(p_);
    printf("device: from host %llu frames in %llu transfers, at most %u; to host %llu frames in %llu transfers, at most %u; "
           "%llu dropped, %u keepalives, %u violations\n",
           static_cast<unsigned long long>(rx_frames_), static_cast<unsigned long long>(rx_xfers_), rx_most_,
           static_cast<unsigned long long>(tx_frames_), static_cast<unsigned long long>(tx_xfers_), tx_most_,
           static_cast<unsigned long long>(dropped_), keepalives_, violations_);
    return violations_ ? 1 : 0;
}

// QEMU creates the sockets while it starts.
int connect_to(const char* path) {
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    if (strlen(path) >= sizeof(a.sun_path)) return -1;
    strcpy(a.sun_path, path);
    for (int t = 0; t < 500; ++t) {
        const int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
        if (connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) == 0) {
            fcntl(fd, F_SETFL, O_NONBLOCK);
            return fd;
        }
        close(fd);
        usleep(20000);
    }
    return -1;
}

} // namespace

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    std::vector<Kind> configs;
    Options opt;
    for (char* s = argc > 3 ? strtok(argv[3], ",") : nullptr; s; s = strtok(nullptr, ",")) {
        const std::string k = s;
        configs.push_back(k == "ncm" ? Kind::kNcm : k == "ecm" ? Kind::kEcm : k == "rndis" ? Kind::kRndis : Kind::kVendor);
    }
    for (int i = 4; i < argc; ++i) {
        const char* eq = strchr(argv[i], '=');
        const auto it = eq ? opt.v.find(std::string(argv[i], eq - argv[i])) : opt.v.end();
        if (it == opt.v.end()) return fprintf(stderr, "unknown option %s\n", argv[i]), 2;
        it->second = strtoul(eq + 1, nullptr, 0);
    }
    if (configs.empty()) return fprintf(stderr, "usage: %s <usb socket> <network socket> <function>[,...] [option=value...]\n", argv[0]), 2;
    const int usb = connect_to(argv[1]), net = usb < 0 ? -1 : connect_to(argv[2]);
    if (net < 0) return fprintf(stderr, "cannot connect to %s\n", usb < 0 ? argv[1] : argv[2]), 2;
    return Device(usb, net, configs, opt).run();
}
