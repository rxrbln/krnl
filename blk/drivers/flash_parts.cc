// Flash chips: their partitions from the device tree, and what of them a request may change
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/flash_parts.h"
#include "common/read_all.h"

namespace blk {
namespace {

constexpr uint32_t kSectorBytes = 512u;

struct Tree {
    abi::IoRing& ring;
    usr::Vec<char> path;

    // The value of a property or the names of a directory, and a NUL
    bool read(const char* node, const char* name, usr::Vec<char>& out) {
        path.clear();
        return path.fmt("%s/%s", node, name) && path.push('\0') && usr::read_all(ring, path.data(), out) && !out.failed();
    }
    uint32_t number(const char* node, const char* name) {
        usr::Vec<char> v;
        return read(node, name, v) && v.size() == 5u ? abi::rd_be32(reinterpret_cast<const uint8_t*>(v.data())) : 0u;
    }
};

// fn(name) for each of a list, until it is false
template <class Fn> bool each_name(const usr::Vec<char>& list, Fn fn) {
    for (size_t at = 0; at < list.size(); at += usr::cstr_len(list.data() + at) + 1u)
        if (list[at] && !fn(list.data() + at)) return false;
    return true;
}

// `node` ends with the '/' of a directory's name
bool read_part(Tree& tree, const char* node, const char* name, uint32_t at_cells, uint32_t size_cells, uint64_t bytes, FixedPart& p) {
    usr::Vec<char> names, reg, label;
    if (!tree.read(node, "", names) || !tree.read(node, "reg", reg) || reg.size() != (at_cells + size_cells) * 4u + 1u) return false;
    const auto* const cells = reinterpret_cast<const uint8_t*>(reg.data());
    const auto cell = [&](uint32_t from, uint32_t count) { return count == 2u ? abi::rd_be64(cells + from * 4u) : abi::rd_be32(cells + from * 4u); };
    const uint64_t start = cell(0, at_cells), size = cell(at_cells, size_cells);
    if (!size || start >= bytes || size > bytes - start || (start | size) % kSectorBytes) return false;
    p = {{}, start / kSectorBytes, size / kSectorBytes, !each_name(names, [](const char* n) { return !usr::str_eq(n, "read-only"); })};
    const char* const text = tree.read(node, "label", label) ? label.data() : name;
    for (size_t i = 0; i + 1u < sizeof(p.label) && text[i] && text[i] != '/'; ++i) p.label[i] = text[i];
    return true;
}

} // namespace

void read_flash_parts(abi::IoRing& ring, const char* node, uint64_t bytes, usr::Vec<FixedPart>& parts) {
    Tree tree{ring, {}};
    usr::Vec<char> table, names, kind;
    parts.clear();
    if (!table.fmt("%s/partitions", node) || !table.push('\0') || !tree.read(table.data(), "compatible", kind) ||
        !usr::str_eq(kind.data(), "fixed-partitions") || !tree.read(table.data(), "", names))
        return;
    const uint32_t at_cells = tree.number(table.data(), "#address-cells"), size_cells = tree.number(table.data(), "#size-cells");
    const bool good = at_cells - 1u < 2u && size_cells - 1u < 2u && each_name(names, [&](const char* name) {
        usr::Vec<char> path;
        FixedPart p{};
        if (name[usr::cstr_len(name) - 1u] != '/') return true; // a property
        return path.fmt("%s/%s", table.data(), name) && path.push('\0') &&
               read_part(tree, path.data(), name, at_cells, size_cells, bytes, p) && parts.push(p);
    });
    if (!good) parts.clear();
}

int32_t read_flash(BlkDev* dev, abi::IoRing& ring, uint64_t at, char* buf, uint32_t len) {
    if (at != abi::kFlashInfoAt) return dev->flash->read ? dev->flash->read(dev, ring, at, buf, len) : static_cast<int32_t>(abi::kErrInval);
    abi::FlashInfo info{};
    dev->flash->info(dev, info);
    const uint32_t n = len < sizeof(info) ? len : static_cast<uint32_t>(sizeof(info));
    __builtin_memcpy(buf, &info, n);
    return static_cast<int32_t>(n);
}

int32_t check_flash_change(BlkDev* dev, const abi::FlashRequest& req, uint32_t len, uint64_t* first, uint64_t* count) {
    abi::FlashInfo f{};
    dev->flash->info(dev, f);
    const bool program = req.op == abi::kFlashProgram || (req.op == abi::kFlashProgramRaw && f.oob_bytes);
    if (req.magic != abi::kFlashRequestMagic || !req.count || !(program || req.op == abi::kFlashErase || (req.op == abi::kFlashMarkBad && f.oob_bytes)))
        return abi::kErrInval;
    if (!(f.flags & abi::kFlashWritable)) return abi::kErrPerm;
    const uint32_t bytes = !program ? 0u : req.op == abi::kFlashProgram ? f.page_bytes : f.page_bytes + f.oob_bytes;
    const uint32_t units = program ? f.blocks * f.pages_per_block : f.blocks, unit = program ? f.page_bytes : f.page_bytes * f.pages_per_block;
    const uint64_t size = uint64_t{unit} * req.count;
    if (uint64_t{bytes} * req.count != len || req.first >= units || req.count > units - req.first) return abi::kErrInval;
    if (program ? req.count > f.program_pages : req.op == abi::kFlashMarkBad ? req.count != 1u : (size & (size - 1u)) || !(f.erase_sizes & size) || req.first % req.count)
        return abi::kErrInval;
    *first = uint64_t{req.first} * (unit / kSectorBytes);
    *count = size / kSectorBytes;
    bool inside = false;
    for (uint32_t i = 0; i < dev->fixed_part_count; ++i) {
        const FixedPart& p = dev->fixed_parts[i];
        const uint64_t end = p.count ? p.start + p.count : dev->sectors, last = *first + *count;
        if (p.read_only && *first < end && last > p.start) return abi::kErrPerm;
        inside = inside || (!p.read_only && *first >= p.start && last <= end);
    }
    return inside ? abi::kErrOk : abi::kErrPerm;
}

} // namespace blk
