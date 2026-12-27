// Scrub: reads all that is in use in each of its copies, and repairs what is damaged from a good copy
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "btrfs.h"

namespace btrfs {

// Goes through the extent tree by address, in steps between which the volume may change: a step takes nothing from the one before but the place.
struct Scrub {
    enum class State : uint8_t { kNone, kRunning, kFinished, kCanceled, kFailed };

    struct Counts {
        uint64_t data_extents = 0, tree_extents = 0;
        uint64_t data_bytes = 0, tree_bytes = 0; // one copy of them
        uint64_t read_errors = 0, csum_errors = 0, verify_errors = 0, super_errors = 0; // copies of nodes, sectors and superblocks
        uint64_t no_csum = 0;    // sectors
        uint64_t unverified = 0; // sectors for which the checksum tree cannot be read
        uint64_t corrected = 0, correctable = 0, uncorrectable = 0; // which the errors are
    };

    BtrfsFs& fs;
    State    state = State::kNone;
    bool     only_check = false;
    uint64_t started = 0, ended = 0;
    Counts   counts{};

    explicit Scrub(BtrfsFs& volume) : fs(volume) {}

    static const char* name_of(State s) {
        static constexpr const char* kNames[] = {"none", "running", "finished", "canceled", "failed"};
        return kNames[static_cast<uint8_t>(s)];
    }

    bool running() const { return state == State::kRunning; }
    bool can_check() const { return csum_supported(fs.csum_type); }

    void start(bool check) {
        state = State::kRunning;
        only_check = check;
        started = ended = fs.now_sec();
        counts = {};
        at = extent = 0;
        shown = 0;
        has_supers = false;
    }

    void end(State s) {
        if (!running()) return;
        if (counts.corrected != 0 && fs.io.sync && !fs.io.sync(fs.io.ctx)) s = State::kFailed;
        state = s;
        ended = fs.now_sec();
        units = {};
        bytes = {};
    }

    void step() {
        if (!running()) return;
        if (!has_supers) {
            if (!check_supers()) return fail("no memory");
            has_supers = true;
            return;
        }
        if (!collect()) return fail(units.failed() ? "no memory" : "the extent tree is damaged");
        if (units.empty()) return end(State::kFinished);
        find_sums();
        if (!check_units()) return fail("no memory");
        at = run_end;
    }

private:
    static constexpr uint64_t kRun = 256u << 10; // of neighbours in one step
    static constexpr uint16_t kMostCopies = 32u;
    static constexpr uint32_t kMostShown = 20u;

    enum class Sum : uint8_t { kNone, kUnknown, kKnown };

    // A node, or a sector of data
    struct Unit {
        uint64_t logical;
        uint32_t len;
        bool     is_node;
        Sum      sum;
        uint64_t generation; // of the node
        uint32_t bad;        // copies, a bit for each
        uint8_t  want[kCsumSize];
    };

    uint64_t at = 0;     // what is before is done
    uint64_t extent = 0; // the last one that was looked at
    uint64_t run_start = 0, run_end = 0;
    uint32_t shown = 0;
    bool     has_supers = false;
    usr::Vec<Unit>    units{};
    usr::Vec<uint8_t> bytes{}; // of the run, one copy after the other

    void fail(const char* why) {
        char line[96];
        (void)abi::fmt_buf(line, "btrfs: scrub ends: %s", why);
        fs.log_msg(line);
        end(State::kFailed);
    }

    void show(const char* what, uint64_t where, unsigned copy, const char* result) {
        char line[160];
        if (shown > kMostShown) return;
        if (++shown > kMostShown) return fs.log_msg("btrfs: scrub: more is damaged, see btrfs scrub status");
        (void)abi::fmt_buf(line, "btrfs: scrub: %s at %llu, copy %u, is damaged: %s", what, static_cast<unsigned long long>(where), copy + 1u, result);
        fs.log_msg(line);
    }

    // Counts what became of a damaged copy. "repair" writes it, and tells whether the device has it then.
    template <class Fn> void settle(const char* what, uint64_t where, unsigned copy, bool has_good, Fn&& repair) {
        const char* result = "there is no good copy";
        uint64_t* count = &counts.uncorrectable;
        if (has_good && (only_check || fs.read_only)) result = "another copy is good", count = &counts.correctable;
        else if (has_good && repair()) result = "repaired", count = &counts.corrected;
        else if (has_good) result = "it cannot be written";
        ++*count;
        show(what, where, copy, result);
    }

    // They all are of the last commit.
    bool check_supers() {
        constexpr size_t kCount = sizeof(kSuperblocks) / sizeof(kSuperblocks[0]);
        usr::Vec<uint8_t> good, raw;
        bool is_bad[kCount]{};
        if (!raw.resize(kSuperblockSize)) return false;
        for (size_t i = 0; i < kCount && kSuperblocks[i] + kSuperblockSize <= fs.total_bytes; ++i) {
            const bool is_read = fs.read_phys(kSuperblocks[i], raw.data(), kSuperblockSize);
            is_bad[i] = !is_read || !verify_csum(fs.csum_type, raw.data(), kSuperblockSize) || rd_le64(raw.data() + kSuperMagicAt) != kSuperMagic ||
                        rd_le64(raw.data() + kSuperBytenr) != kSuperblocks[i] ||
                        rd_le64(raw.data() + kSuperGeneration) != rd_le64(fs.sb_raw + kSuperGeneration);
            if (is_bad[i]) ++counts.super_errors;
            else if (good.empty() && !good.append(raw.data(), kSuperblockSize)) return false;
        }
        for (size_t i = 0; i < kCount; ++i) {
            if (!is_bad[i]) continue;
            settle("the superblock", kSuperblocks[i], static_cast<unsigned>(i), !good.empty(), [&] {
                wr_le64(good.data() + kSuperBytenr, kSuperblocks[i]);
                stamp_csum(fs.csum_type, good.data(), kSuperblockSize);
                return fs.write_phys(kSuperblocks[i], good.data(), kSuperblockSize) && fs.read_phys(kSuperblocks[i], raw.data(), kSuperblockSize) &&
                       __builtin_memcmp(raw.data(), good.data(), kSuperblockSize) == 0;
            });
        }
        return true;
    }

    // The next extents without a gap between them, or a part of one
    bool collect() {
        bool valid = true;
        const ChunkEntry* chunk = nullptr;
        units.clear();
        run_start = run_end = at;
        return fs.btree_scan(fs.extent_root.bytenr, BtrfsKey{extent, 0, 0}, BtrfsKey{~0ULL, 0xFFu, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
            if (k.type != kKeyExtentItem && k.type != kKeyMetadataItem) return true;
            const uint64_t len = k.type == kKeyMetadataItem ? fs.nodesize : k.offset;
            if (size < kExtentItemHeaderSize || len == 0 || len % fs.sectorsize != 0 || k.objectid + len < k.objectid) return valid = false;
            if (k.objectid + len <= at) return true;
            const bool is_node = k.type == kKeyMetadataItem || (rd_le64(data + kExtentItemFlags) & kExtentFlagTreeBlock) != 0;
            uint64_t from = is_node || k.objectid > at ? k.objectid : at;
            if (units.empty()) {
                run_start = run_end = from;
                chunk = fs.find_chunk(from);
            }
            if (from != run_end || (chunk && from >= chunk->logical + chunk->length) || (is_node && from != run_start && from + len - run_start > kRun)) return false;
            if (!chunk || k.objectid + len > chunk->logical + chunk->length || (is_node && len != fs.nodesize)) return valid = false;
            if (from == k.objectid) ++(is_node ? counts.tree_extents : counts.data_extents);
            extent = k.objectid;
            const uint32_t part = is_node ? fs.nodesize : fs.sectorsize;
            for (; from < k.objectid + len && (is_node || from - run_start < kRun); from += part) {
                if (!units.push(Unit{from, part, is_node, Sum::kNone, rd_le64(data + kExtentItemGeneration), 0, {}})) return valid = false;
                (is_node ? counts.tree_bytes : counts.data_bytes) += part;
            }
            run_end = from;
            return from - run_start < kRun;
        }) && valid;
    }

    void find_sums() {
        const uint32_t cs = csum_bytes_for(fs.csum_type);
        const uint64_t reach = uint64_t{fs.nodesize} / cs * fs.sectorsize;
        if (fs.csum_root.bytenr != 0 &&
            !fs.btree_scan(fs.csum_root.bytenr, BtrfsKey{kExtentCsumObjectId, kKeyExtentCsum, run_start > reach ? run_start - reach : 0u},
                           BtrfsKey{kExtentCsumObjectId, kKeyExtentCsum, run_end - 1u}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                               const uint64_t end = k.offset + size / cs * fs.sectorsize;
                               for (size_t i = 0; end > run_start && i < units.size(); ++i) {
                                   Unit& u = units[i];
                                   if (u.is_node || u.logical < k.offset || u.logical >= end) continue;
                                   __builtin_memcpy(u.want, data + (u.logical - k.offset) / fs.sectorsize * cs, cs);
                                   u.sum = Sum::kKnown;
                               }
                               return true;
                           })) {
            for (Unit& u : units) if (u.sum == Sum::kNone) u.sum = Sum::kUnknown;
        }
        for (const Unit& u : units) {
            if (!u.is_node && u.sum == Sum::kNone) ++counts.no_csum;
            if (!u.is_node && u.sum == Sum::kUnknown) ++counts.unverified;
        }
    }

    // The count for what is wrong with it. A node of another generation is what a lost write leaves.
    uint64_t* judge(const Unit& u, const uint8_t* p) {
        if (u.is_node) {
            if (!verify_csum(fs.csum_type, p, u.len)) return &counts.csum_errors;
            return rd_le64(p + kNodeBytenr) == u.logical && rd_le64(p + kNodeGeneration) == u.generation ? nullptr : &counts.verify_errors;
        }
        uint8_t sum[kCsumSize];
        if (u.sum != Sum::kKnown) return nullptr;
        compute_csum(fs.csum_type, p, u.len, sum);
        return __builtin_memcmp(sum, u.want, csum_bytes_for(fs.csum_type)) == 0 ? nullptr : &counts.csum_errors;
    }

    bool check_units() {
        const uint16_t there = fs.copies_of(run_start), copies = there < kMostCopies ? there : kMostCopies;
        const auto len = static_cast<size_t>(run_end - run_start);
        if (!bytes.resize(len * copies)) return false;
        for (uint16_t i = 0; i < copies; ++i) {
            uint8_t* const copy = bytes.data() + i * len;
            const bool is_read = fs.read_copy(run_start, i, copy, len);
            for (Unit& u : units) {
                uint8_t* const p = copy + (u.logical - run_start);
                uint64_t* const error = is_read || fs.read_copy(u.logical, i, p, u.len) ? judge(u, p) : &counts.read_errors;
                if (error) ++*error, u.bad |= 1u << i;
            }
        }
        const ChunkEntry* const chunk = fs.find_chunk(run_start);
        for (const Unit& u : units) {
            uint16_t good = 0;
            if (u.bad == 0) continue;
            while (good < copies && (u.bad >> good & 1u) != 0) ++good;
            const size_t offset = static_cast<size_t>(u.logical - run_start);
            for (uint16_t i = 0; i < copies; ++i) {
                if ((u.bad >> i & 1u) == 0) continue;
                settle(u.is_node ? "the node" : "the data", u.logical, i, good < copies, [&] {
                    const uint8_t* const from = bytes.data() + good * len + offset;
                    uint8_t* const to = bytes.data() + i * len + offset;
                    return fs.write_phys(fs.stripes[chunk->first_stripe + i].offset + (u.logical - chunk->logical), from, u.len) &&
                           fs.read_copy(u.logical, i, to, u.len) && __builtin_memcmp(to, from, u.len) == 0;
                });
            }
        }
        return true;
    }
};

} // namespace btrfs
