// Raw NAND flash as a read-only disk, with the raw operations of abi/nand.h
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "nand/nand_disk.h"

#include "common/klog.h"

namespace blk::nand {

void log_failed(abi::IoRing& ring, const char* driver, const char* why, const Geometry& g) {
    usr::KlogLine log(ring);
    log.s(driver).s(": ").s(why).s(", ID");
    for (const uint8_t b : g.id) log.s(" ").x(b, 2);
}

void Disk::init(Chip& chip, const char* driver) {
    _chip = &chip;
    name = driver;
    sectors = chip.geometry().bytes() / kSectorBytes;
    max_copy_bytes = chip.geometry().page_bytes;
    read_sector = read_sectors;
    flash = &kFlash;
}

void Disk::describe(abi::IoRing& ring) const {
    const Geometry& g = _chip->geometry();
    abi::NandInfo i;
    _chip->info(i);
    {
        usr::KlogLine log(ring);
        log.s(name).s(": ").s(maker_name(g.id[0])).s(" ").s(g.model[0] ? g.model : "chip").s(", ID");
        for (uint32_t k = 0; k < g.id_len; ++k) log.s(" ").x(g.id[k], 2);
        log.s(", ").u(static_cast<uint32_t>(g.bytes() >> 20)).s(" MiB, page ").u(g.page_bytes).s("+").u(g.oob_bytes).s(", block ")
            .u(g.block_bytes() >> 10).s(" KiB, ").u(g.bits_per_cell).s(" bit per cell");
    }
    {
        usr::KlogLine log(ring);
        log.s(name).s(": ECC ").u(i.ecc_strength).s(" bit per ").u(i.ecc_step).s(" bytes, the chip asks for ").u(g.need_strength)
            .s(" per ").u(g.need_step).s(", ").u(g.read_modes).s(" read modes, ");
        log.s(g.scrambling ? "needs scrambled data" : _chip->writable() ? "programs on request only" : "read only");
    }
    usr::KlogLine log(ring);
    const bool in_data = _chip->table_used(false), in_oob = _chip->table_used(true);
    log.s(name).s(": ").u(_chip->bad_blocks()).s(" bad of ").u(g.blocks).s(" blocks, from ");
    log.s(in_data && in_oob ? "the tables of Linux and U-Boot" : in_data ? "the table of Linux" : in_oob ? "the table of U-Boot" : "their markers, no table");
    if (_chip->tables_differ()) log.s(", which differ");
}

bool Disk::read_sectors(BlkDev* dev, abi::IoRing& ring, uint64_t sector, char* buf, size_t len) {
    auto* d = static_cast<Disk*>(dev);
    Chip& chip = *d->_chip;
    const uint32_t per_page = chip.geometry().page_bytes / kSectorBytes;
    for (size_t done = 0; done < len;) {
        if (sector >= d->sectors) return false;
        const auto page = static_cast<uint32_t>(sector / per_page), in_page = static_cast<uint32_t>(sector % per_page);
        if (chip.bad(chip.block_of(page))) return false;
        PageResult r;
        const uint8_t* data = chip.read(page, r);
        if (!data) {
            usr::KlogLine(ring).s(d->name).s(": page ").u(page).s(" does not answer");
            return false;
        }
        for (uint32_t s = in_page; s < per_page && done < len; ++s, ++sector) {
            if (r.failed >> s & 1u) return false;
            const size_t n = len - done < kSectorBytes ? len - done : kSectorBytes;
            __builtin_memcpy(buf + done, data + s * kSectorBytes, n);
            done += n;
        }
    }
    return true;
}

int32_t Disk::read_flash(BlkDev* dev, abi::IoRing&, uint64_t at, char* buf, uint32_t len) {
    Chip& chip = *static_cast<Disk*>(dev)->_chip;
    if (at == abi::kNandInfoAt) {
        abi::NandInfo info;
        chip.info(info);
        const uint32_t n = len < sizeof(info) ? len : static_cast<uint32_t>(sizeof(info));
        __builtin_memcpy(buf, &info, n);
        return static_cast<int32_t>(n);
    }
    if (at >= abi::kNandInfoAt) return abi::kErrInval;
    if (at >= abi::kNandStateAt) {
        uint32_t n = 0;
        for (uint64_t b = at - abi::kNandStateAt; b < chip.geometry().blocks && n < len; ++b) buf[n++] = static_cast<char>(chip.state(static_cast<uint32_t>(b)));
        return static_cast<int32_t>(n);
    }
    const uint32_t raw = chip.raw_bytes();
    if (at < abi::kNandRawAt || (at - abi::kNandRawAt) % raw || len % raw) return abi::kErrInval;
    uint32_t done = 0;
    for (uint64_t page = (at - abi::kNandRawAt) / raw; page < chip.pages() && done < len; ++page, done += raw)
        if (!chip.read_raw(static_cast<uint32_t>(page), reinterpret_cast<uint8_t*>(buf) + done)) return abi::kErrIo;
    return static_cast<int32_t>(done);
}

int32_t Disk::check(BlkDev* dev, const abi::NandRequest& req, uint32_t len, uint64_t* first, uint64_t* count) {
    const Chip& chip = *static_cast<Disk*>(dev)->_chip;
    const Geometry& g = chip.geometry();
    if (req.magic != abi::kNandRequestMagic || !req.count) return abi::kErrInval;
    if (!chip.writable()) return abi::kErrPerm;
    const bool program = req.op == abi::kNandProgram || req.op == abi::kNandProgramRaw;
    if (!program && req.op != abi::kNandErase && req.op != abi::kNandMarkBad) return abi::kErrInval;
    const uint32_t bytes = !program ? 0u : req.op == abi::kNandProgram ? g.page_bytes : chip.raw_bytes();
    if (uint64_t{bytes} * req.count != len || (!program && req.count != 1u)) return abi::kErrInval;
    const uint32_t units = program ? chip.pages() : g.blocks, sectors_each = (program ? g.page_bytes : g.block_bytes()) / kSectorBytes;
    if (req.first >= units || req.count > units - req.first) return abi::kErrInval;
    *first = uint64_t{req.first} * sectors_each;
    *count = uint64_t{req.count} * sectors_each;
    return abi::kErrOk;
}

int32_t Disk::change(BlkDev* dev, abi::IoRing& ring, const abi::NandRequest& req, const char* data) {
    auto* d = static_cast<Disk*>(dev);
    Chip& chip = *d->_chip;
    int32_t r = abi::kErrInval;
    uint32_t at = req.first;
    const char* what = "program page ";
    if (req.op == abi::kNandErase) {
        what = "erase block ";
        r = chip.erase(at);
    } else if (req.op == abi::kNandMarkBad) {
        what = "mark bad block ";
        r = chip.mark_bad(at);
    } else {
        const bool raw = req.op == abi::kNandProgramRaw;
        const uint32_t bytes = raw ? chip.raw_bytes() : chip.geometry().page_bytes;
        for (uint32_t i = 0; i < req.count; ++i) {
            at = req.first + i;
            r = chip.program(at, reinterpret_cast<const uint8_t*>(data) + i * bytes, raw);
            if (r != abi::kErrOk) break;
        }
    }
    if (r != abi::kErrOk) usr::KlogLine(ring).s(d->name).s(": ").s(what).u(at).s(r == abi::kErrIo ? " failed" : " refused");
    else if (req.op == abi::kNandMarkBad) usr::KlogLine(ring).s(d->name).s(": block ").u(at).s(" marked bad on request");
    return r;
}

} // namespace blk::nand
