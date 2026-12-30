// SPI NOR flash behind spi-srv, as a read-only disk with the raw operations of abi/flash.h
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "common/read_all.h"
#include "drivers/flash_parts.h"
#include "nor/nor.h"
#include "usr/usr.h"

namespace blk {
namespace {

// The chip at /dev/spi/<n>
class SpiFile final : public nor::Bus {
public:
    explicit SpiFile(abi::IoRing& ring) : _ring(ring), _page(ring) {}
    ~SpiFile() {
        if (_fd >= 0) (void)usr::ring_call(_ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(_fd), 0, 0, 0, 1));
    }

    bool open(const char* number) {
        usr::Vec<char> path;
        if (path.fmt("/dev/spi/%s", number) && path.push('\0')) _fd = usr::p9_open(_ring, path.data(), abi::kOpenRead | abi::kOpenWrite);
        return _fd >= 0;
    }

    bool transfer(const uint8_t* out, uint32_t n_out, uint8_t* in, uint32_t n_in) override {
        const abi::SpiReq request{n_out, n_in ? n_in + (n_out + n_in) % 2u : 0u}; // an even number of bytes goes in words of two
        _out.clear();
        if (!_out.append(reinterpret_cast<const uint8_t*>(&request), sizeof(request)) || !_out.append(out, n_out)) return false;
        const auto bytes = static_cast<uint32_t>(_out.size());
        if (_page.write(_fd, _out.data(), bytes) != static_cast<int32_t>(bytes)) return false;
        for (uint32_t done = 0; done < n_in;) {
            const int32_t n = _page.read(_fd, 0, true, n_in - done);
            if (n <= 0) return false;
            __builtin_memcpy(in + done, _page.data(), static_cast<size_t>(n));
            done += static_cast<uint32_t>(n);
        }
        return true;
    }
    void sleep_ms(uint32_t ms) override { usr::sleep_ms(_ring, ms); }
    uint64_t now_us() override { return usr::clock_us(_ring); }

private:
    abi::IoRing& _ring;
    usr::SharedPage _page;
    usr::Vec<uint8_t> _out;
    int32_t _fd = -1;
};

struct Nor : BlkDev {
    explicit Nor(abi::IoRing& ring) : bus(ring), chip(bus) {}
    SpiFile bus;
    nor::Chip chip;
    usr::Vec<FixedPart> parts;
};

bool read_sectors(BlkDev* dev, abi::IoRing&, uint64_t sector, char* buf, size_t len) {
    return sector < dev->sectors && static_cast<Nor*>(dev)->chip.read(static_cast<uint32_t>(sector * 512u), reinterpret_cast<uint8_t*>(buf), static_cast<uint32_t>(len));
}

void info(BlkDev* dev, abi::FlashInfo& out) {
    const nor::Chip& chip = static_cast<Nor*>(dev)->chip;
    const nor::Geometry& g = chip.geometry();
    for (const nor::EraseType& e : g.erase) out.erase_sizes += e.bytes;
    out.page_bytes = 512u; // two of the chip, as a partition can start at any sector
    out.pages_per_block = g.erase_types ? g.erase[0].bytes / out.page_bytes : 1u;
    out.blocks = g.bytes / out.page_bytes / out.pages_per_block;
    out.program_pages = 8u; // a request holds up the server, so some 10 ms
    out.flags = chip.writable() ? abi::kFlashWritable : 0u;
    __builtin_memcpy(out.id, chip.id(), sizeof(chip.id()));
}

int32_t change(BlkDev* dev, abi::IoRing& ring, const abi::FlashRequest& req, const char* data) {
    nor::Chip& chip = static_cast<Nor*>(dev)->chip;
    const bool erase = req.op == abi::kFlashErase;
    const uint32_t unit = erase ? chip.geometry().erase[0].bytes : 512u, at = req.first * unit, bytes = req.count * unit;
    const int32_t r = erase ? chip.erase(at, bytes) : chip.program(at, reinterpret_cast<const uint8_t*>(data), bytes);
    if (r != abi::kErrOk && r != abi::kErrWouldBlock)
        usr::KlogLine(ring).s("spi-nor: ").s(erase ? "erase" : "program").s(" at ").u(at).s(r == abi::kErrIo ? " failed" : " refused");
    return r;
}

constexpr FlashOps kFlash{info, nullptr, change};

void describe(abi::IoRing& ring, const nor::Chip& chip) {
    const nor::Geometry& g = chip.geometry();
    usr::KlogLine log(ring);
    log.s("spi-nor: ");
    if (!chip.answers()) {
        log.s("no chip answers");
        return;
    }
    log.s(g.bytes ? "ID" : "no chip that is known, ID");
    for (const uint8_t b : chip.id()) log.s(" ").x(b, 2);
    if (!g.bytes) return;
    log.s(", ").u(g.bytes >> 10).s(g.sfdp ? " KiB by its own parameters, " : " KiB, ").s(chip.writable() ? "blocks of" : "read only");
    for (uint32_t i = 0; i < g.erase_types && chip.writable(); ++i) log.s(" ").u(g.erase[i].bytes >> 10);
    if (chip.writable()) log.s(" KiB");
}

BlkDev* probe(abi::IoRing& ring, const char* number, const char* node) {
    void* const mem = usr::malloc(sizeof(Nor));
    if (!mem) return nullptr;
    auto* const n = new (mem) Nor(ring);
    const bool served = n->bus.open(number) && n->chip.identify();
    describe(ring, n->chip);
    if (!served) {
        usr::destroy(n);
        return nullptr;
    }
    n->name = "spi-nor";
    n->sectors = n->chip.geometry().bytes / 512u;
    n->max_copy_bytes = 4096u;
    n->read_sector = read_sectors;
    n->flash = &kFlash;
    read_flash_parts(ring, node, n->chip.geometry().bytes, n->parts);
    n->fixed_parts = n->parts.data();
    n->fixed_part_count = static_cast<uint32_t>(n->parts.size());
    n->release = [](BlkDev* dev, abi::IoRing&) { usr::destroy(static_cast<Nor*>(dev)); };
    return n;
}

} // namespace

void probe_spi_nor(abi::IoRing& ring, usr::Vec<BlkDev*>& out) {
    usr::Vec<char> list;
    if (!usr::read_all(ring, "/dev/spi/ctl", list)) return;
    // Fields between tabs: number, name, and the node at the end
    for (char *line = list.data(), *next; *line; line = next) {
        char* name = nullptr;
        char* last = line;
        for (next = line; *next && *next != '\n'; ++next) {
            if (*next != '\t') continue;
            if (!name) name = next + 1;
            *next = '\0', last = next + 1;
        }
        if (*next) *next++ = '\0';
        if (!name || !usr::str_eq(name, abi::kSpiFlash) || !usr::starts_with(last, "node=")) continue;
        if (BlkDev* const d = probe(ring, line, last + 5)) (void)out.push(d);
    }
}

} // namespace blk
