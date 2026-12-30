// SPI server: the chips at /dev/spi/<n>, their list /dev/spi/ctl, sensors among them at /dev/hwmon/spi
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/modinfo.h"
#include "common/fdt_prop.h"
#include "common/klog.h"
#include "common/mem.h"
#include "common/pci_client.h"
#include "common/shm_map.h"
#include "common/vec.h"
#include "spi.h"

KRNL_MOD_NAME("spi-srv");
KRNL_MOD_ROLE("spi");
KRNL_MOD_CAPS("server");
KRNL_MOD_AUTO(1);
KRNL_MATCH_DT("adi,bfin-spi");

namespace {

using usr::Vec;

enum class Kind : uint8_t { kFree, kDir, kList, kChip };

struct File {
    Kind kind = Kind::kFree;
    uint32_t chip = 0;
    Vec<uint8_t> out; // SpiReq and what has come of its bytes
    Vec<uint8_t> in;  // of the last transaction, from `at` on not read yet
    size_t at = 0;
};

struct State {
    abi::IoRing* ring;
    Vec<spi::Chip*> chips;
    Vec<File*> files;
    Vec<char> list, sensors; // from the read at their start
    hwmon::Registry hwmon;
};

void find_chips(State& s) {
    usr::for_each_platform_dev(*s.ring, [&](uint32_t index, const abi::PlatformDevInfo& dev) {
        if (dev.kind != abi::kPlatformBfinSpi || !dev.mmio_va) return true;
        auto* const bus = usr::make<spi::Bus>();
        if (!bus) return false;
        bus->ops = &spi::kBfinSpi, bus->ring = s.ring, bus->device = index;
        bus->base = static_cast<uintptr_t>(dev.mmio_va), bus->clock_hz = dev.clock_hz;
        if (!usr::dt_node_path(*s.ring, index, bus->node)) bus->node.clear();
        abi::SpiChip is{};
        for (uint32_t i = 0; bus->call(abi::kSpiDescribe, i, 0, &is, sizeof(is)) == 0; ++i) {
            auto* const c = usr::make<spi::Chip>();
            if (!c || !s.chips.push(c)) return false;
            c->bus = bus, c->index = i, c->is = is;
            c->hz = bus->ops->rate(*bus, is.max_hz);
            if (!c->hz || !usr::str_eq(is.name, "max31723")) continue;
            c->sensor.ops = &spi::kMax31723, c->sensor.priv = c;
            hwmon::set_name(c->sensor.chip, sizeof(c->sensor.chip), is.name);
            hwmon::set_name(c->sensor.bus, sizeof(c->sensor.bus), "spi");
            s.hwmon.add(c->sensor);
        }
        return true;
    }, abi::kPlatformBfinSpi);
}

File* file_of(State& s, uint32_t id) { return id && id <= s.files.size() && s.files[id - 1u]->kind != Kind::kFree ? s.files[id - 1u] : nullptr; }

int32_t open_file(State& s, Kind kind, uint32_t chip) {
    size_t slot = 0;
    while (slot < s.files.size() && s.files[slot]->kind != Kind::kFree) ++slot;
    if (slot == s.files.size()) {
        auto* const f = usr::make<File>();
        if (!f || !s.files.push(f)) return abi::kErrNoMem;
    }
    s.files[slot]->kind = kind, s.files[slot]->chip = chip;
    return static_cast<int32_t>(slot + 1u);
}

Kind lookup(const State& s, const char* name, size_t n, uint32_t* chip) {
    if (n == 0 || (n == 1 && name[0] == '.')) return Kind::kDir;
    if (n == 3 && usr::starts_with(name, n, "ctl")) return Kind::kList;
    uint64_t v = 0;
    for (size_t i = 0; i < n; ++i) {
        if (name[i] < '0' || name[i] > '9' || v >= s.chips.size()) return Kind::kFree;
        v = v * 10u + static_cast<uint32_t>(name[i] - '0');
    }
    *chip = static_cast<uint32_t>(v);
    return v < s.chips.size() ? Kind::kChip : Kind::kFree;
}

// The bytes of a transaction can come in several writes; the last one runs it.
int32_t write_chip(State& s, File& f, const uint8_t* p, size_t n) {
    abi::SpiReq r{};
    if (n > sizeof(r) + abi::kSpiMax || f.out.size() > sizeof(r) + abi::kSpiMax - n) return f.out.clear(), abi::kErrInval;
    if (!f.out.append(p, n)) return f.out.clear(), abi::kErrNoMem;
    if (f.out.size() < sizeof(r)) return static_cast<int32_t>(n);
    __builtin_memcpy(&r, f.out.data(), sizeof(r));
    const size_t have = f.out.size() - sizeof(r);
    int32_t rc = r.out == 0 || r.out > abi::kSpiMax || r.in > abi::kSpiMax || have > r.out ? abi::kErrInval : 0;
    if (rc == 0 && have < r.out) return static_cast<int32_t>(n);
    f.in.clear(), f.at = r.in ? r.out : 0u;
    if (rc == 0) {
        const spi::Chip& chip = *s.chips[f.chip];
        const size_t all = r.out + r.in; // zeros go out while the chip answers
        rc = !chip.hz ? abi::kErrInval : !f.out.resize(sizeof(r) + all) || !f.in.resize(all) ? abi::kErrNoMem : spi::transfer(chip, f.out.data() + sizeof(r), f.in.data(), all);
    }
    f.out.clear();
    if (rc < 0) f.in.clear(), f.at = 0;
    return rc < 0 ? rc : static_cast<int32_t>(n);
}

int32_t read_file(State& s, File& f, const abi::IpcMsg& msg, char* to) {
    if (f.kind == Kind::kChip) {
        const size_t left = f.in.size() - f.at, n = left < msg.len ? left : msg.len;
        if (n == 0) return abi::kErrInval;
        __builtin_memcpy(to, f.in.data() + f.at, n);
        f.at += n;
        return static_cast<int32_t>(n);
    }
    if (msg.file_offset == 0) {
        s.list.clear();
        if (f.kind == Kind::kDir) (void)s.list.append("ctl", 3);
        for (size_t i = 0; i < s.chips.size(); ++i) {
            const spi::Chip& c = *s.chips[i];
            if (f.kind == Kind::kDir) (void)(s.list.push('\0') && s.list.fmt("%u", static_cast<unsigned>(i)));
            else (void)s.list.fmt("%u\t%s\tmode=%u\thz=%u\tmax_hz=%u\tnode=%s/%s\n", static_cast<unsigned>(i), c.is.name, c.is.mode, c.hz, c.is.max_hz, c.bus->node.empty() ? "" : c.bus->node.data(), c.is.node);
        }
    }
    return static_cast<int32_t>(usr::read_slice(s.list.data(), s.list.size(), msg.file_offset, to, msg.len));
}

int32_t serve(State& s, const abi::IpcMsg& msg, char* page) {
    const auto op = static_cast<abi::OpCode>(msg.op);
    if (op == abi::OpCode::kOpen || (op == abi::OpCode::kStat && msg.fid == 0)) {
        uint32_t chip = 0;
        const Kind kind = msg.len <= sizeof(msg.data) ? lookup(s, msg.data, msg.len, &chip) : Kind::kFree;
        if (kind == Kind::kFree) return abi::kErrNoEnt;
        if (op == abi::OpCode::kStat) return (kind == Kind::kDir ? 2 : 4) << 28;
        // SPI does not tell a read from a write
        if (kind == Kind::kChip && !(msg.client_caps & (usr::str_eq(s.chips[chip]->is.name, abi::kSpiFlash) ? abi::kCapBlk : abi::kCapHwCtl))) return abi::kErrPerm;
        return open_file(s, kind, chip);
    }
    File* const f = file_of(s, msg.fid);
    if (!f) return abi::kErrBadFd;
    if (op == abi::OpCode::kStat) return (f->kind == Kind::kDir ? 2 : 4) << 28;
    if (op == abi::OpCode::kClose) {
        f->kind = Kind::kFree, f->at = 0;
        f->out.reset(), f->in.reset();
        return 0;
    }
    if (op == abi::OpCode::kRead) return page ? read_file(s, *f, msg, page) : static_cast<int32_t>(abi::kErrInval);
    if (op != abi::OpCode::kWrite || f->kind != Kind::kChip) return abi::kErrPerm;
    const char* const from = page ? page : msg.shm_id || msg.len > sizeof(msg.data) ? nullptr : msg.data;
    return from ? write_chip(s, *f, reinterpret_cast<const uint8_t*>(from), msg.len) : static_cast<int32_t>(abi::kErrInval);
}

int32_t serve_sensors(State& s, const abi::IpcMsg& msg, char* page) {
    const auto op = static_cast<abi::OpCode>(msg.op);
    if (op == abi::OpCode::kOpen || op == abi::OpCode::kClose || op == abi::OpCode::kStat) return 0;
    if (op != abi::OpCode::kRead || !page) return abi::kErrInval;
    if (msg.file_offset == 0) {
        s.sensors.clear();
        hwmon::format(s.hwmon, [](void* to, const char* p, size_t n) { (void)static_cast<Vec<char>*>(to)->append(p, n); }, &s.sensors);
    }
    return static_cast<int32_t>(hwmon::read_slice(s.sensors.data(), s.sensors.size(), msg.file_offset, page, msg.len));
}

int32_t serve_at(abi::IoRing& ring, const char* path, uint32_t prefix) {
    return usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(path),
                                                             static_cast<uint32_t>(usr::cstr_len(path)), prefix, 20), 0644));
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);
    State s{};
    s.ring = &ring;
    find_chips(s);
    if (s.chips.empty()) usr::exit(ring, 0);
    const int32_t chips = serve_at(ring, "/dev/spi", 1), sensors = s.hwmon.size() ? serve_at(ring, "/dev/hwmon/spi", 0) : 0;
    if (chips < 0 || sensors < 0) usr::exit(ring, 1);
    usr::KlogLine(ring).s("spi: ").u(s.chips.size()).s(" chips, ").u(s.hwmon.size()).s(" sensors");

    usr::ClientShmWindow shm;
    abi::IpcMsg msg{};
    for (;;) {
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 21)) <= 0) continue;
        char* const window = msg.shm_id ? shm.map(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
        char* const page = window ? window + msg.shm_offset : nullptr;
        const bool sensor = sensors > 0 && static_cast<int32_t>(msg.reserved & 0xFFFFu) == sensors;
        const int32_t rc = sensor ? serve_sensors(s, msg, page) : serve(s, msg, page);
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(rc), 22));
    }
}
