// RAID1 and RAID5 with a missing disk: which legs have the data, what is recorded about it on disk, and their resynchronization
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "blk-srv/raid.h"

#include "abi/endian.h"
#include "common/crc32c.h"
#include "common/klog.h"

namespace blk {
namespace {

constexpr uint64_t kAll = ~uint64_t{0};

// Superblock of dm-raid, little endian: linux/drivers/md/dm-raid.c:1954 (struct dm_raid_superblock)
constexpr uint32_t kDmRaidMagic = 0x64526d44u, kSbCompat = 4, kSbDevices = 8, kSbPosition = 12, kSbEvents = 16, kSbFailed = 24, kSbRecovery = 32,
                   kSbResync = 40, kSbLevel = 48, kSbLayout = 52, kSbStripe = 56, kSbFlags = 60, kSbNewLevel = 72, kSbNewLayout = 76, kSbNewStripe = 80,
                   kSbDelta = 84, kSbDataOffset = 96, kSbNewDataOffset = 104, kSbSectors = 112, kSbFailedMore = 120, kSbIncompat = 144;
// Behind it, where Linux writes zeros with each change: the log of rows that is in use
constexpr uint32_t kOwn = 256, kOwnMagic = 0x6e72726bu; // "krrn", then the number of the log at 8
// On a leg that is being copied to: all it lacks is in the bitmap
constexpr uint32_t kPartialMagic = 0x7072726bu; // "krrp"
constexpr uint32_t kJoined = 272; // number of events when the leg became complete again; legs with fewer events may have seen it missing
// The bitmap follows in the next page: linux/drivers/md/md-bitmap.h:37 (bitmap_super_t)
constexpr uint32_t kBitmapAt = 4096, kBitmapMagic = 0x6d746962u, kBmVersion = 4, kBmEvents = 24, kBmCleared = 32, kBmState = 48, kBmChunk = 52, kBmNodes = 68;
// Log of dm-mirror: linux/drivers/md/dm-log.c:180 (struct log_header_disk)
constexpr uint32_t kMirrorMagic = 0x4d695272u;
// A slot in the log of rows
constexpr uint32_t kSlotMagic = 0x6c727226u, kSlotCrc = 4, kSlotId = 8, kSlotEvents = 16, kSlotSeq = 24, kSlotAt = 32, kSlotLen = 40, kSlotData = 44, kSlotParity = 48,
                   kNoLeg = ~0u;

void xor_bytes(uint8_t* dst, const uint8_t* src, size_t len) {
    size_t i = 0;
    if (((reinterpret_cast<uintptr_t>(dst) | reinterpret_cast<uintptr_t>(src)) & 7u) == 0) {
        auto* d = reinterpret_cast<uint64_t*>(dst);
        const auto* s = reinterpret_cast<const uint64_t*>(src);
        for (; i + 8u <= len; i += 8u) d[i / 8u] ^= s[i / 8u];
    }
    for (; i < len; ++i) dst[i] ^= src[i];
}

} // namespace

// --- State ---

uint32_t RaidSet::in_sync() const {
    uint32_t n = 0;
    for (const Leg l : legs_) n += l == Leg::InSync;
    return n;
}

bool RaidSet::alive_without(uint64_t legs) const {
    uint32_t n = 0;
    for (uint32_t i = 0; i < shape_.legs; ++i) n += legs_[i] == Leg::InSync && !(legs & bit(i));
    return n >= (shape_.level == 5 ? shape_.legs - 1u : 1u);
}

uint64_t RaidSet::not_in_sync() const {
    uint64_t lost = 0;
    for (uint32_t i = 0; i < shape_.legs; ++i) if (legs_[i] != Leg::InSync) lost |= bit(i);
    return lost;
}

bool RaidSet::can_sync() const {
    uint32_t there = 0, stale = 0;
    for (const Leg l : legs_) there += l != Leg::Missing, stale += l == Leg::Stale;
    return !read_only() && alive() && (shape_.level == 1 ? there > 1 : there == shape_.legs) && (stale || needs_);
}

bool RaidSet::suspect(uint64_t at, size_t len) const {
    if (!regions_) return false;
    for (uint64_t r = at / shape_.region; r < regions_ && r * shape_.region < at + len; ++r) if (flags_[r] & kSuspect) return true;
    return false;
}

bool RaidSet::readable(uint32_t leg, uint64_t at, size_t len) const {
    return legs_[leg] == Leg::InSync && (leg == primary_ || !suspect(at, len));
}

void RaidSet::set_flags(uint64_t region, uint8_t flags) {
    const auto count = [&](uint8_t flag, uint64_t& n) { n += (flags & flag) != 0, n -= (flags_[region] & flag) != 0; };
    count(kNeed, needs_), count(kSuspect, suspects_), count(kBlocked, blocked_);
    const auto stuck = [](uint8_t f) { return (f & kSuspect) && (f & kBlocked); };
    stuck_ += stuck(flags), stuck_ -= stuck(flags_[region]);
    flags_[region] = flags;
}

void RaidSet::need(uint64_t at, size_t len, uint8_t flags) {
    if (!regions_) return;
    for (uint64_t r = at / shape_.region; r < regions_ && r * shape_.region < at + len; ++r) {
        const uint8_t old = flags_[r];
        set_flags(r, static_cast<uint8_t>((old & kBroken ? old : old & ~kBlocked) | kNeed | flags));
        if (r == cursor_) cursor_at_ = 0;
    }
}

void RaidSet::need_all() {
    for (uint64_t r = 0; r < regions_; ++r) need(r * shape_.region, 1);
}

// Without a leg to copy to, what was to be copied stays in the bitmap.
void RaidSet::forget_needs() {
    for (const Leg l : legs_) if (l == Leg::Stale) return;
    if (shape_.level == 1 && in_sync() > 1) return;
    for (uint64_t r = 0; r < regions_; ++r) {
        if (!(flags_[r] & kNeed) || (flags_[r] & kSuspect)) continue;
        set_flags(r, static_cast<uint8_t>(flags_[r] & ~(kNeed | kBlocked)));
    }
    cursor_at_ = 0;
}

void RaidSet::set_dirty(uint64_t region, bool on) {
    if (is_dirty(region) == on) return;
    file_[bits_at() + region / 8u] ^= static_cast<uint8_t>(1u << (region % 8u));
    if (on) ++dirty_;
    else --dirty_;
}

void RaidSet::gone(abi::IoRing& ring, uint32_t leg) {
    if (legs_[leg] == Leg::Missing) return;
    legs_[leg] = Leg::Missing;
    marked_ &= ~bit(leg);
    for (uint32_t i = 0; leg == primary_ && !suspects_ && i < shape_.legs; ++i) if (legs_[i] == Leg::InSync) { primary_ = i; break; }
    forget_needs();
    usr::KlogLine(ring).s("lvm2: ").s(shape_.name).s(alive() ? ": goes on without leg " : ": ends without leg ").u(leg);
}

// False if the volume cannot do without this leg, which then stays.
bool RaidSet::drop(abi::IoRing& ring, uint32_t leg, const char* why) {
    if (legs_[leg] == Leg::Missing) return true;
    if (legs_[leg] == Leg::InSync && in_sync() <= (shape_.level == 5 ? shape_.legs - 1u : 1u)) return false;
    usr::KlogLine(ring).s("lvm2: ").s(shape_.name).s(": leg ").u(leg).s(" has failed (").s(why).s(")");
    gone(ring, leg);
    return true;
}

// --- Records ---

bool RaidSet::put_super(abi::IoRing& ring, uint32_t leg) {
    uint8_t super[kSuper];
    __builtin_memcpy(super, super_, kSuper);
    abi::wr_le32(super + kSbPosition, leg);
    abi::wr_le64(super + kSbEvents, events_);
    abi::wr_le64(super + kSbFailed, recorded_ & ~joining_);
    if (abi::rd_le32(super + kSbCompat)) __builtin_memset(super + kSbFailedMore, 0, kSbIncompat - kSbFailedMore);
    abi::wr_le64(super + kSbRecovery, kAll);
    abi::wr_le64(super + kSbResync, unclean_ ? 0 : kAll);
    __builtin_memset(super + kOwn, 0, kSuper - kOwn);
    if (logging_) {
        abi::wr_le32(super + kOwn, kOwnMagic);
        abi::wr_le64(super + kOwn + 8u, log_id_);
    }
    abi::wr_le64(super + kJoined, joined_[leg]);
    return io_->meta(ring, leg, true, 0, super, kSuper);
}

// Before a leg gets anything while it lacks other data: it cannot be used without the others until it is complete.
bool RaidSet::mark_stale(abi::IoRing& ring) {
    if (!settle(ring)) return false; // the others come first: they have all
    for (uint32_t i = 0; i < shape_.legs; ++i) {
        if (legs_[i] != Leg::Stale || (marked_ & bit(i))) continue;
        uint8_t super[kSuper];
        bool ok = io_->meta(ring, i, false, 0, super, kSuper);
        if (ok && abi::rd_le32(super) != kDmRaidMagic) {
            __builtin_memcpy(super, super_, kSuper);
            abi::wr_le32(super + kSbPosition, i);
            abi::wr_le64(super + kSbEvents, 0);
        }
        abi::wr_le64(super + kSbRecovery, 0);
        __builtin_memset(super + kOwn, 0, kSuper - kOwn);
        if (!(whole_copy_ & bit(i))) abi::wr_le32(super + kOwn, kPartialMagic);
        ok = ok && io_->meta(ring, i, true, 0, super, kSuper) && io_->sync(ring, i);
        if (ok) marked_ |= bit(i);
        else (void)drop(ring, i, "write error");
    }
    return settle(ring);
}

bool RaidSet::put_bits(abi::IoRing& ring, uint32_t leg, size_t first, size_t last) {
    size_t from = first / kPage * kPage, end = (last / kPage + 1u) * kPage;
    if (end > file_.size()) end = file_.size();
    return io_->meta(ring, leg, true, (leg == kMirrorLog ? 0u : kBitmapAt) + from, file_.data() + from, end - from);
}

// The state of the legs, on all that have the data. A leg that cannot take it is dropped, which asks for another turn.
bool RaidSet::put_supers(abi::IoRing& ring) {
    // None may say that all is in its place before it is so on every leg.
    for (uint32_t i = 0; i < shape_.legs; ++i) if (legs_[i] == Leg::InSync && !io_->sync(ring, i)) return drop(ring, i, "write error") && settle(ring);
    abi::wr_le64(file_.data() + kBmEvents, events_); // a bitmap with fewer events than the superblock is out of date
    for (uint32_t i = 0; i < shape_.legs; ++i) {
        if (legs_[i] != Leg::InSync || (put_bits(ring, i, 0, 0) && io_->sync(ring, i) && put_super(ring, i) && io_->sync(ring, i))) continue;
        return drop(ring, i, "write error") && settle(ring);
    }
    return true;
}

// Before anything is written that a leg will not have, all others know that.
bool RaidSet::settle(abi::IoRing& ring) {
    if (read_only() || !alive()) return false;
    const uint64_t lost = not_in_sync();
    const bool no_log = shape_.record == RaidRecord::MirrorLog && !log_there_ && !log_recorded_;
    if (!(lost & ~recorded_) && !no_log) return true;
    if (shape_.level == 5 && suspects_) return false; // what the lost leg had cannot be computed from a parity that may be wrong
    if (shape_.record != RaidRecord::DmRaid) {
        for (uint32_t i = 0; i < shape_.legs; ++i) if (legs_[i] == Leg::InSync && !io_->sync(ring, i)) return drop(ring, i, "write error") && settle(ring);
        if (!io_->give_up(ring, lost & ~recorded_, no_log)) return false;
        recorded_ |= lost;
        log_recorded_ |= no_log;
        return true;
    }
    ++events_;
    logging_ = false;
    unclean_ = shape_.level == 1 && in_sync() > 1 && dirty_;
    const uint64_t before = recorded_;
    recorded_ = not_in_sync();
    tried_ |= recorded_; // some superblocks may say so even if this fails
    if (put_supers(ring)) return true;
    recorded_ = before;
    return false;
}

bool RaidSet::begin_write(abi::IoRing& ring, uint64_t at, size_t len) {
    if (read_only()) return false;
    active_ = written_ = true;
    if (redo_ && !redo(ring)) return false;
    if (shape_.level == 5 && suspects_ && !trust_parity(ring, at, len)) return false;
    for (;;) {
        if (!settle(ring) || !mark_stale(ring)) return false;
        if (shape_.record == RaidRecord::CoreLog || (shape_.record == RaidRecord::MirrorLog && !log_there_)) return true;
        const uint64_t first = at / shape_.region;
        uint64_t end = (at + len - 1u) / shape_.region + 1u;
        if (end > regions_) return false;
        bool all = !bits_pending_;
        for (uint64_t r = first; r < end; ++r) all &= is_dirty(r);
        const bool rows = shape_.level == 5 && degraded();
        if (rows && !slots_) return false; // no room for the log
        const bool mark = shape_.record == RaidRecord::DmRaid && (rows ? !logging_ : !unclean_ && (shape_.level == 5 || in_sync() > 1));
        if (!all || mark) {
            // A write that goes on where the last one was gets some regions ahead, which saves a flush for each.
            if (!all && first && is_dirty(first - 1u)) end = regions_ - end < 8u ? regions_ : end + 8u;
            if (mark) {
                unclean_ = true;
                logging_ = rows;
                if (rows) { // with other events nothing older in the log counts
                    ++log_id_, log_seq_ = log_placed_ = 0;
                    abi::wr_le64(file_.data() + kBmEvents, ++events_);
                }
            }
            for (uint64_t r = first; r < end; ++r) set_dirty(r, true);
            const bool head = mark && rows;
            const size_t lo = bits_pending_ || head ? 0 : bits_at() + first / 8u, hi = bits_pending_ ? file_.size() - 1u : bits_at() + (end - 1u) / 8u;
            if (shape_.record == RaidRecord::MirrorLog) {
                log_there_ = put_bits(ring, kMirrorLog, lo, hi) && io_->sync(ring, kMirrorLog);
                if (!log_there_) continue;
            }
            uint32_t bad = kNoLeg;
            for (uint32_t i = 0; shape_.record == RaidRecord::DmRaid && i < shape_.legs && bad == kNoLeg; ++i)
                if (legs_[i] == Leg::InSync && !(((all && !head) || put_bits(ring, i, lo, hi)) && (!mark || put_super(ring, i)) && io_->sync(ring, i))) bad = i;
            bits_pending_ = bad != kNoLeg; // not every leg has them
            if (bits_pending_) {
                if (mark) unclean_ = logging_ = false;
                if (!drop(ring, bad, "write error")) return false;
                continue;
            }
        }
        for (uint64_t r = first; r < end; ++r) flags_[r] = static_cast<uint8_t>((flags_[r] & (kAge - 1u)) | 2u * kAge);
        return true;
    }
}

// Takes regions that have not been written for a while out of the bitmap, or all.
bool RaidSet::clean(abi::IoRing& ring, bool all) {
    if (read_only() || !active_ || shape_.record == RaidRecord::CoreLog || (shape_.record == RaidRecord::MirrorLog && !log_there_)) return true;
    if (!alive()) return false;
    if (degraded()) { // the bitmap is needed to bring the missing leg up to date
        if (!settle(ring)) return false;
        if (!unclean_ || (written_ && !all)) return true;
        if (redo_ ? !redo(ring) : needs_ && shape_.level == 1) return !redo_;
        for (uint32_t i = 0; i < shape_.legs; ++i) if (legs_[i] == Leg::InSync && !io_->sync(ring, i)) return drop(ring, i, "write error") && settle(ring);
        unclean_ = logging_ = false;
        return put_supers(ring);
    }
    bool any = false;
    for (uint64_t r = 0; r < regions_ && dirty_ && !any; ++r) any = is_dirty(r) && !(flags_[r] & kNeed) && (all || flags_[r] < kAge);
    if (any) {
        for (uint32_t i = 0; i < shape_.legs; ++i) if (!io_->sync(ring, i)) return drop(ring, i, "write error") && settle(ring);
    }
    size_t lo = file_.size(), hi = 0;
    for (uint64_t r = 0; r < regions_ && dirty_; ++r) {
        if (!is_dirty(r) || (flags_[r] & kNeed)) continue;
        if (!all && flags_[r] >= kAge) {
            flags_[r] = static_cast<uint8_t>(flags_[r] - kAge);
            continue;
        }
        flags_[r] &= kAge - 1u;
        set_dirty(r, false);
        const size_t byte = bits_at() + r / 8u;
        if (byte < lo) lo = byte;
        if (byte > hi) hi = byte;
    }
    if (hi && shape_.record == RaidRecord::MirrorLog) {
        if (!put_bits(ring, kMirrorLog, lo, hi)) log_there_ = false;
    } else if (hi) {
        if (abi::rd_le64(file_.data() + kBmCleared) < events_) {
            abi::wr_le64(file_.data() + kBmCleared, events_);
            lo = 0;
        }
        for (uint32_t i = 0; i < shape_.legs; ++i) if (!put_bits(ring, i, lo, hi)) return drop(ring, i, "write error") && settle(ring);
    }
    if (!dirty_ && unclean_) {
        unclean_ = false;
        return put_supers(ring);
    }
    return true;
}

bool RaidSet::record(abi::IoRing& ring) {
    return shape_.record != RaidRecord::DmRaid || !dirty_ || !degraded() || settle(ring);
}

bool RaidSet::sync(abi::IoRing& ring) {
    bool ok = true;
    for (uint32_t i = 0; i < shape_.legs; ++i)
        if (legs_[i] == Leg::InSync && !io_->sync(ring, i) && !drop(ring, i, "write error")) ok = false;
    return ok && (!active_ || settle(ring));
}

// --- Start ---

const char* RaidSet::start(abi::IoRing& ring, RaidLegs* io, const RaidShape& shape, uint64_t present, uint64_t rebuild, uint64_t given_up, bool log_there, bool log_given_up) {
    io_ = io;
    shape_ = shape;
    if (!shape.legs || shape.legs > 64u || (shape.level != 1 && shape.level != 5)) return "it has a number of legs or a level that is not supported";
    if (shape.level == 5 && (shape.legs < 3u || !shape.stripe || shape.stripe % 512u)) return "its layout is not supported";
    if (!legs_.resize(shape.legs) || !joined_.resize(shape.legs) || !a_.resize(kChunk) || !b_.resize(kChunk)) return "no memory";
    if (shape.level == 5) {
        chunk5_ = shape.stripe < kChunk ? shape.stripe : kChunk;
        if (!slot_.resize(log_slot())) return "no memory";
    }
    log_there_ = log_there;
    const char* why = nullptr;
    if (shape.record == RaidRecord::DmRaid) {
        why = load_dm_raid(ring, present, rebuild);
    } else {
        for (uint32_t i = 0; i < shape.legs; ++i) if (present & bit(i)) legs_[i] = Leg::InSync;
        if (shape.record != RaidRecord::None) why = load_mirror_log(ring, given_up, log_given_up);
    }
    if (why) return why;
    if (!alive()) return "too many of its disks are missing";
    while (legs_[primary_] != Leg::InSync) ++primary_;
    return nullptr;
}

bool RaidSet::load_super(abi::IoRing& ring, uint32_t leg, uint8_t* super, const char** why) {
    if (!io_->meta(ring, leg, false, 0, super, kSuper)) return false;
    if (abi::rd_le32(super) != kDmRaidMagic) {
        __builtin_memset(super, 0, kSuper);
        return true;
    }
    const bool more = abi::rd_le32(super + kSbCompat) == 1u;
    if ((!more && abi::rd_le32(super + kSbCompat)) || (more && abi::rd_le32(super + kSbIncompat))) *why = "its superblocks have features that are not supported";
    else if (abi::rd_le32(super + kSbDevices) != shape_.legs || abi::rd_le32(super + kSbLevel) != shape_.level ||
             (shape_.level == 5 && (abi::rd_le32(super + kSbLayout) != shape_.layout || abi::rd_le32(super + kSbStripe) != shape_.stripe / 512u)) ||
             (shape_.level == 5 && abi::rd_le32(super + kSbPosition) != leg)) *why = "its superblocks differ from the volume group";
    else if (more && ((abi::rd_le32(super + kSbFlags) & 1u) || abi::rd_le32(super + kSbDelta) || abi::rd_le64(super + kSbDataOffset) || abi::rd_le64(super + kSbNewDataOffset) ||
                      abi::rd_le32(super + kSbNewLevel) != shape_.level || (shape_.level == 5 && (abi::rd_le32(super + kSbNewLayout) != shape_.layout ||
                      abi::rd_le32(super + kSbNewStripe) != shape_.stripe / 512u)))) *why = "it is being reshaped, or its data was moved by that";
    else if (more && abi::rd_le64(super + kSbSectors) < shape_.leg_bytes / 512u) *why = "it has not taken up its new size yet";
    else return true;
    return false;
}

const char* RaidSet::load_dm_raid(abi::IoRing& ring, uint64_t present, uint64_t rebuild) {
    usr::Vec<uint8_t> supers;
    if (!supers.resize(static_cast<size_t>(shape_.legs) * kSuper)) return "no memory";
    auto super = [&](uint32_t i) { return supers.data() + static_cast<size_t>(i) * kSuper; };
    uint64_t have = 0, whole = 0;
    for (uint32_t i = 0; i < shape_.legs; ++i) {
        if (!(present & bit(i))) continue;
        const char* why = nullptr;
        if (!load_super(ring, i, super(i), &why)) {
            if (why) return why;
            present &= ~bit(i); // unreadable
            continue;
        }
        if (abi::rd_le32(super(i))) have |= bit(i);
        if (abi::rd_le64(super(i) + kSbRecovery) == kAll && !(rebuild & bit(i))) whole |= have & bit(i);
    }
    uint32_t best = kNoLeg;
    for (uint32_t i = 0; i < shape_.legs; ++i)
        if ((whole & bit(i)) && (best == kNoLeg || abi::rd_le64(super(i) + kSbEvents) > abi::rd_le64(super(best) + kSbEvents))) best = i;
    if (best == kNoLeg) {
        if (have || shape_.level == 5) return have ? "no leg has all the data" : "it was never started";
        for (uint32_t i = 0; i < shape_.legs; ++i) if (present & bit(i)) legs_[i] = Leg::InSync;
        shape_.record = RaidRecord::None;
        return nullptr;
    }
    __builtin_memcpy(super_, super(best), kSuper);
    events_ = abi::rd_le64(super_ + kSbEvents);
    const uint64_t failed = abi::rd_le64(super_ + kSbFailed);
    recorded_ = failed;
    bool recovering = failed != 0;
    for (uint32_t i = 0; i < shape_.legs; ++i) {
        if (!(present & bit(i))) continue;
        const bool current = (whole & bit(i)) && !(failed & bit(i)); // no write is done before the others know that it is missing
        legs_[i] = current ? Leg::InSync : Leg::Stale;
        if ((have & bit(i)) && abi::rd_le64(super(i) + kSbRecovery) != kAll) recorded_ |= bit(i), recovering = true;
        joined_[i] = abi::rd_le64(super(i) + kJoined);
    }
    for (uint32_t i = 0; i < shape_.legs; ++i)
        if ((have & bit(i)) && legs_[i] == Leg::Stale && apart(super(i))) return "each of its disks was used without the other, and Linux has to say which one counts";

    uint8_t head[256];
    if (!io_->meta(ring, best, false, kBitmapAt, head, sizeof(head))) return "its bitmap cannot be read";
    const uint32_t chunk = abi::rd_le32(head + kBmChunk);
    const bool usable = abi::rd_le32(head) == kBitmapMagic && abi::rd_le32(head + kBmVersion) == 4u && !abi::rd_le32(head + kBmNodes) && chunk >= 4096u && !(chunk & (chunk - 1u));
    uint64_t bytes = 0;
    if (usable) {
        shape_.region = chunk;
        regions_ = shape_.leg_bytes / chunk + ((shape_.leg_bytes % chunk) != 0u ? 1u : 0u);
        bytes = (sizeof(head) + (regions_ + 7u) / 8u + kPage - 1u) / kPage * kPage;
    }
    constexpr uint64_t kMaxRaidRegions = 16ULL << 20;
    if (!usable || regions_ > kMaxRaidRegions || bytes > shape_.meta_bytes || kBitmapAt > shape_.meta_bytes - bytes) {
        if (failed || shape_.level == 5) return "its bitmap is not usable";
        shape_.record = RaidRecord::None;
        regions_ = 0;
        return nullptr;
    }
    if (!file_.resize(static_cast<size_t>(bytes)) || !flags_.resize(static_cast<size_t>(regions_))) return "no memory";
    if (!io_->meta(ring, best, false, kBitmapAt, file_.data(), file_.size())) return "its bitmap cannot be read";
    if ((abi::rd_le32(file_.data() + kBmState) & 2u) || abi::rd_le64(file_.data() + kBmEvents) < events_) __builtin_memset(file_.data() + sizeof(head), 0xff, file_.size() - sizeof(head)); // out of date
    for (uint64_t r = 0; r < regions_; ++r) dirty_ += is_dirty(r);
    if (shape_.level == 5) {
        const uint64_t room = shape_.meta_bytes > log_start() ? shape_.meta_bytes - log_start() : 0;
        while (chunk5_ > kPage && room / log_slot() < 4u) chunk5_ /= 2u;
        slots_ = static_cast<uint32_t>(room / log_slot() < 32u ? room / log_slot() : 32u);
        if (slots_ < 2u) slots_ = 0;
    }

    unclean_ = abi::rd_le64(super_ + kSbResync) != kAll;
    if (!alive()) return "too many of its disks are missing";
    if (shape_.level == 5 && recovering) {
        if (unclean_) if (const char* why = replay(ring)) return why;
    } else if (shape_.level == 5 && dirty_) {
        if (degraded()) return "a disk is missing, and the parity of the others may be wrong since they were not shut down";
        for (uint64_t r = 0; r < regions_; ++r) if (is_dirty(r)) need(r * shape_.region, 1, kNeed | kSuspect);
    } else if (in_sync() > 1) {
        for (uint64_t r = 0; r < regions_; ++r) if (is_dirty(r)) need(r * shape_.region, 1);
    }
    const uint64_t cleared = abi::rd_le64(file_.data() + kBmCleared);
    for (uint32_t i = 0; i < shape_.legs; ++i)
        if (legs_[i] == Leg::Stale) join(i, ((whole & bit(i)) || (abi::rd_le32(super(i) + kOwn) == kPartialMagic && !(rebuild & bit(i)))) && abi::rd_le64(super(i) + kSbEvents) >= cleared);
    return nullptr;
}

const char* RaidSet::load_mirror_log(abi::IoRing& ring, uint64_t given_up, bool log_given_up) {
    recorded_ = given_up;
    log_recorded_ = log_given_up;
    if (!shape_.region || shape_.region % 512u) return "its regions are not supported";
    regions_ = (shape_.leg_bytes + shape_.region - 1u) / shape_.region;
    size_t bytes = bits_at() + static_cast<size_t>((regions_ + 7u) / 8u);
    bytes = (bytes + 511u) / 512u * 512u;
    if (!file_.resize(bytes) || !flags_.resize(static_cast<size_t>(regions_))) return "no memory";
    if (log_there_) {
        if (bytes > shape_.meta_bytes || !io_->meta(ring, kMirrorLog, false, 0, file_.data(), bytes)) return "its log cannot be read";
        if (abi::rd_le32(file_.data()) != kMirrorMagic || abi::rd_le32(file_.data() + 4) != 2u) {
            shape_.record = RaidRecord::None;
            regions_ = 0;
            return nullptr;
        }
        for (uint64_t r = abi::rd_le64(file_.data() + 8); r < regions_; ++r) file_[bits_at() + r / 8u] &= static_cast<uint8_t>(~(1u << (r % 8u)));
    }
    for (uint64_t r = 0; r < regions_; ++r) {
        if (shape_.record == RaidRecord::CoreLog) file_[bits_at() + r / 8u] |= static_cast<uint8_t>(1u << (r % 8u));
        dirty_ += is_dirty(r);
        if (is_dirty(r) && in_sync() > 1) need(r * shape_.region, 1);
    }
    return nullptr;
}

// --- Legs that come back ---

// Whether a leg that is not complete has seen writes that the others have not
bool RaidSet::apart(const uint8_t* super) const {
    const uint64_t events = abi::rd_le64(super + kSbEvents), failed = abi::rd_le64(super + kSbFailed);
    if (events > events_) return true;
    for (uint32_t i = 0; i < shape_.legs; ++i) if (legs_[i] == Leg::InSync && (failed & bit(i)) && events >= joined_[i]) return true;
    return false;
}

void RaidSet::join(uint32_t leg, bool by_bitmap) {
    legs_[leg] = Leg::Stale;
    whole_copy_ = by_bitmap ? whole_copy_ & ~bit(leg) : whole_copy_ | bit(leg);
    for (uint64_t r = 0; r < regions_; ++r) if (!by_bitmap || is_dirty(r)) need(r * shape_.region, 1);
    cursor_ = cursor_at_ = 0;
}

void RaidSet::back(abi::IoRing& ring, uint32_t leg) {
    if (legs_[leg] != Leg::Missing || !alive() || read_only()) return; // without records nothing tells how old it is
    const char* why = nullptr;
    if (shape_.record == RaidRecord::DmRaid) {
        uint8_t super[kSuper];
        if (!load_super(ring, leg, super, &why) || !abi::rd_le32(super)) why = why ? why : "it has no superblock";
        else if (apart(super)) why = "it was used without the others";
        if (!why) {
            joined_[leg] = abi::rd_le64(super + kJoined);
            const uint64_t events = abi::rd_le64(super + kSbEvents);
            const bool same = !((recorded_ | tried_) & bit(leg)) && abi::rd_le64(super + kSbRecovery) == kAll;
            if (same && !dirty_ && !suspects_) legs_[leg] = Leg::InSync;
            else join(leg, (abi::rd_le64(super + kSbRecovery) == kAll || abi::rd_le32(super + kOwn) == kPartialMagic) && events >= abi::rd_le64(file_.data() + kBmCleared));
        }
    } else if (recorded_ & bit(leg)) {
        why = "the volume group calls it missing";
    } else if (leg < primary_ && (dirty_ || !log_there_)) { // a start after a power cut would copy from it
        why = "it may lack what was written last";
    } else {
        legs_[leg] = Leg::InSync;
        for (uint64_t r = 0; r < regions_; ++r) if (!log_there_ || is_dirty(r)) need(r * shape_.region, 1, kNeed | kSuspect);
    }
    if (active_ && !suspects_) (void)mark_stale(ring); // now, as the others may go next
    usr::KlogLine log(ring);
    log.s("lvm2: ").s(shape_.name).s(": leg ").u(leg);
    if (why) log.s(" is left out: ").s(why);
    else log.s(needs_ ? " is back and gets what it missed" : " is back");
}

void RaidSet::log_back(abi::IoRing& ring) {
    if (log_there_ || log_recorded_ || shape_.record != RaidRecord::MirrorLog) return;
    log_there_ = put_bits(ring, kMirrorLog, 0, file_.size() - 1u) && io_->sync(ring, kMirrorLog);
}

void RaidSet::check(abi::IoRing&) {
    if (read_only()) return;
    active_ = true;
    for (uint64_t r = 0; r < regions_; ++r) if (!(flags_[r] & kBroken)) set_flags(r, static_cast<uint8_t>(flags_[r] & ~kBlocked));
    if (!degraded()) need_all();
}

// --- Copies ---

// A leg could not be read: it gets the data from the others, and is dropped if it does not keep it.
void RaidSet::mend(abi::IoRing& ring, uint32_t leg, uint64_t at, size_t len) {
    if (!active_ || legs_[leg] != Leg::InSync) return;
    for (size_t done = 0, n; done < len; done += n) {
        n = len - done < kChunk ? len - done : kChunk;
        bool have = false;
        if (shape_.level == 5) {
            have = !degraded() && !suspect(at + done, n) && rebuild(ring, leg, at + done, a_.data(), n);
        } else {
            for (uint32_t i = 0; i < shape_.legs && !have; ++i) have = i != leg && readable(i, at + done, n) && io_->data(ring, i, false, at + done, a_.data(), n);
        }
        if (!have) return;
        if (io_->data(ring, leg, true, at + done, a_.data(), n) && io_->data(ring, leg, false, at + done, b_.data(), n) &&
            __builtin_memcmp(a_.data(), b_.data(), n) == 0) continue;
        (void)drop(ring, leg, "read error");
        return;
    }
}

// Copies a piece of a region that needs it. Those with a parity that may be wrong come first, as nothing can be recorded before.
bool RaidSet::step(abi::IoRing& ring) {
    if (redo_ && !redo(ring)) return false;
    if (needs_ <= blocked_) return finish(ring);
    const bool parity = shape_.level == 5 && suspects_ > stuck_;
    if (!parity && !mark_stale(ring)) return false;
    if (needs_ <= blocked_ || !can_sync()) return true;
    if (cursor_ >= regions_) cursor_ = cursor_at_ = 0;
    const uint8_t want = parity ? kNeed | kSuspect : kNeed;
    while ((flags_[cursor_] & (want | kBlocked)) != want) {
        cursor_ = cursor_ + 1u < regions_ ? cursor_ + 1u : 0;
        cursor_at_ = 0;
    }
    const uint64_t left = region_end(cursor_) - cursor_ * shape_.region - cursor_at_;
    size_t len = left < kChunk ? static_cast<size_t>(left) : kChunk;
    const uint64_t at = cursor_ * shape_.region + cursor_at_;
    if (shape_.level == 5 && len > shape_.stripe - at % shape_.stripe) len = static_cast<size_t>(shape_.stripe - at % shape_.stripe);
    switch (copy(ring, at, len)) {
    case Copied::Yes: break;
    case Copied::Unreadable:
        set_flags(cursor_, flags_[cursor_] | kBlocked);
        if (blocked_ == 1) usr::KlogLine(ring).s("lvm2: ").s(shape_.name).s(": some of it cannot be read, and is left out of the resynchronization");
        cursor_at_ = 0;
        return true;
    case Copied::Dropped: return settle(ring);
    }
    cursor_at_ += len;
    if (at + len < region_end(cursor_)) return true;
    set_flags(cursor_, static_cast<uint8_t>(flags_[cursor_] & ~(kNeed | kSuspect)));
    ++cursor_;
    cursor_at_ = 0;
    return true;
}

uint64_t RaidSet::region_end(uint64_t region) const {
    const uint64_t end = (region + 1u) * shape_.region;
    return end < shape_.leg_bytes ? end : shape_.leg_bytes;
}

RaidSet::Copied RaidSet::copy(abi::IoRing& ring, uint64_t at, size_t len) {
    uint32_t from = kNoLeg;
    if (shape_.level == 1) {
        for (uint32_t i = 0; i < shape_.legs && from == kNoLeg; ++i) {
            const uint32_t leg = i == 0 ? primary_ : i <= primary_ ? i - 1u : i;
            if (readable(leg, at, len) && io_->data(ring, leg, false, at, a_.data(), len)) from = leg;
        }
    } else {
        // Where the parity may be wrong nothing was written since the start, so a leg that is back has the data.
        const bool parity = suspect(at, len);
        for (uint32_t i = 0; i < shape_.legs; ++i) if (legs_[i] == Leg::Stale) from = i;
        const bool lost = parity && from != kNoLeg && (whole_copy_ & bit(from));
        if (parity || from == kNoLeg) from = parity_leg(at / shape_.stripe);
        if (lost || !rebuild(ring, from, at, a_.data(), len, parity)) from = kNoLeg;
    }
    if (from == kNoLeg) return Copied::Unreadable;
    for (uint32_t i = 0; i < shape_.legs; ++i) {
        if (legs_[i] == Leg::Missing || (i == from) != (shape_.level == 5)) continue;
        if (legs_[i] == Leg::InSync && io_->data(ring, i, false, at, b_.data(), len) && __builtin_memcmp(a_.data(), b_.data(), len) == 0) continue;
        if (!io_->data(ring, i, true, at, a_.data(), len)) return drop(ring, i, "write error") ? Copied::Dropped : Copied::Unreadable;
    }
    return Copied::Yes;
}

// Before a write to a region whose parity may be wrong: later on it is not known any more what a lost leg had there.
bool RaidSet::trust_parity(abi::IoRing& ring, uint64_t at, size_t len) {
    if (degraded()) { // what is lost can only be recorded without any such region
        while (suspects_ && has_step() && step(ring)) {}
        return !suspects_;
    }
    for (uint64_t r = at / shape_.region; r < regions_ && r * shape_.region < at + len; ++r) {
        if (!(flags_[r] & kSuspect)) continue;
        for (uint64_t from = r * shape_.region, n; from < region_end(r); from += n) {
            n = shape_.stripe - from % shape_.stripe;
            if (n > kChunk) n = kChunk;
            if (n > region_end(r) - from) n = region_end(r) - from;
            if (copy(ring, from, static_cast<size_t>(n)) != Copied::Yes) return false;
        }
        set_flags(r, static_cast<uint8_t>(flags_[r] & ~(kNeed | kSuspect | kBlocked)));
        if (r == cursor_) cursor_at_ = 0;
    }
    if (suspects_) (void)step(ring); // the others follow at least as fast as writes come
    return true;
}

// All is copied. The others say so first: until the leg itself does, it counts as incomplete.
bool RaidSet::finish(abi::IoRing& ring) {
    if (blocked_) return true;
    if (!settle(ring) || !mark_stale(ring)) return false;
    for (uint32_t leg = 0; leg < shape_.legs; ++leg) {
        if (legs_[leg] != Leg::Stale) continue;
        for (uint32_t i = 0; i < shape_.legs; ++i) if (legs_[i] != Leg::Missing && !io_->sync(ring, i)) return drop(ring, i, "write error") && settle(ring);
        ++events_;
        logging_ = unclean_ = false;
        abi::wr_le64(file_.data() + kBmEvents, events_);
        joining_ = bit(leg);
        uint32_t bad = kNoLeg;
        for (uint32_t i = 0; i < shape_.legs && bad == kNoLeg; ++i)
            if (legs_[i] == Leg::InSync && !(put_bits(ring, i, 0, 0) && io_->sync(ring, i) && put_super(ring, i) && io_->sync(ring, i))) bad = i;
        joined_[leg] = events_;
        if (bad == kNoLeg && !(put_bits(ring, leg, 0, file_.size() - 1u) && io_->sync(ring, leg) && put_super(ring, leg) && io_->sync(ring, leg))) bad = leg;
        joining_ = 0;
        recorded_ &= ~bit(leg); // it has to be recorded anew if it is dropped now
        if (bad != kNoLeg) return drop(ring, bad, "write error") && settle(ring);
        legs_[leg] = Leg::InSync;
        marked_ &= ~bit(leg);
        tried_ &= ~bit(leg);
        usr::KlogLine(ring).s("lvm2: ").s(shape_.name).s(": leg ").u(leg).s(" is in sync again");
    }
    return true;
}

bool RaidSet::has_step() const {
    if (redo_ || !can_sync()) return false;
    if (shape_.level == 5 && suspects_ && degraded()) return suspects_ > stuck_;
    bool stale = false;
    for (const Leg l : legs_) stale |= l == Leg::Stale;
    return (needs_ > blocked_ || (stale && !blocked_));
}

uint64_t RaidSet::next_work(uint64_t now_us) const {
    if (!active_ || read_only() || !alive()) return kNever;
    const uint64_t clean = to_clean() ? next_clean_ : kNever, step = has_step() ? next_step_ : kNever, next = clean < step ? clean : step;
    return next == kNever ? kNever : next > now_us ? next - now_us : 0;
}

void RaidSet::work(abi::IoRing& ring, uint64_t now_us) {
    if (!active_ || read_only() || !alive()) return;
    if (to_clean() && now_us >= next_clean_) {
        (void)clean(ring, false);
        written_ = false;
        next_clean_ = now_us + 1000000u;
    }
    if (now_us >= next_step_ && has_step() && !step(ring)) next_step_ = now_us + 1000000u; // a disk does not take what has to be recorded
}

// --- Level 5 ---

uint32_t RaidSet::parity_leg(uint64_t row) const { // layouts 0 and 2 are the left ones
    const auto r = static_cast<uint32_t>(row % shape_.legs);
    return shape_.layout & 1u ? r : shape_.legs - 1u - r;
}

uint32_t RaidSet::data_leg(uint64_t row, uint32_t column) const { // 2 and 3 are symmetric
    const uint32_t p = parity_leg(row);
    return shape_.layout & 2u ? (p + 1u + column) % shape_.legs : column + (column >= p);
}

// What a leg should have, from all others
bool RaidSet::rebuild(abi::IoRing& ring, uint32_t leg, uint64_t at, uint8_t* out, size_t len, bool with_stale) {
    __builtin_memset(out, 0, len);
    for (uint32_t i = 0; i < shape_.legs; ++i) {
        if (i == leg) continue;
        if (legs_[i] == Leg::Missing || (legs_[i] == Leg::Stale && !with_stale) || !io_->data(ring, i, false, at, b_.data(), len)) return false;
        xor_bytes(out, b_.data(), len);
    }
    return true;
}

bool RaidSet::read5(abi::IoRing& ring, uint32_t leg, uint64_t at, uint8_t* out, size_t len) {
    if (legs_[leg] == Leg::InSync && io_->data(ring, leg, false, at, out, len)) return true;
    if ((redo_ && !redo(ring)) || suspect(at, len) || !rebuild(ring, leg, at, out, len)) return false;
    mend(ring, leg, at, len);
    return true;
}

bool RaidSet::write5(abi::IoRing& ring, uint32_t data, uint32_t parity, uint64_t at, const uint8_t* buf, size_t len) {
    // Each further turn has one leg less or one that was mended.
    for (uint32_t turn = 0; turn < 2u * shape_.legs; ++turn) {
        if (!begin_write(ring, at, len)) return false;
        uint32_t lost = kNoLeg, bad = kNoLeg;
        for (uint32_t i = 0; i < shape_.legs; ++i) if (legs_[i] != Leg::InSync) lost = i;
        uint8_t* const sum = a_.data();
        const bool others = lost == kNoLeg || lost == data || lost == parity; // all other data is there
        __builtin_memcpy(sum, buf, len);
        for (uint32_t i = 0; i < shape_.legs && bad == kNoLeg; ++i) {
            if (others ? i == data || i == parity || legs_[parity] == Leg::Missing : i != data && i != parity) continue;
            if (!io_->data(ring, i, false, at, b_.data(), len)) bad = i;
            else xor_bytes(sum, b_.data(), len);
        }
        if (bad != kNoLeg) {
            if (lost != kNoLeg) return false;
            mend(ring, bad, at, len);
            continue;
        }
        if (lost != kNoLeg && lost != parity && !log_row(ring, lost == data ? kNoLeg : data, parity, at, buf, sum, len)) return false;
        const bool data_ok = legs_[data] == Leg::Missing || io_->data(ring, data, true, at, const_cast<uint8_t*>(buf), len);
        const bool parity_ok = legs_[parity] == Leg::Missing || io_->data(ring, parity, true, at, sum, len);
        if (data_ok && parity_ok) return true;
        const bool kept = (data_ok || drop(ring, data, "write error")) && (parity_ok || drop(ring, parity, "write error"));
        if (kept) return settle(ring);
        if (lost == parity) need(at, len); // it may have been copied already
        else if (lost != kNoLeg) redo_ = true;
        else need(at, len, kSuspect | kBlocked | kBroken); // both failed at once: the row does not fit together any more
        return false;
    }
    return false;
}

bool RaidSet::read(abi::IoRing& ring, uint64_t at, uint8_t* buf, size_t len) {
    if (shape_.level == 1) return mirrored(ring, false, at, len, [&](uint32_t leg) { return io_->data(ring, leg, false, at, buf, len); });
    for (size_t done = 0, n; done < len; done += n) {
        const uint64_t stripe = (at + done) / shape_.stripe, row = stripe / (shape_.legs - 1u);
        const auto in = static_cast<uint32_t>((at + done) % shape_.stripe);
        n = shape_.stripe - in < len - done ? shape_.stripe - in : len - done;
        if (n > kChunk) n = kChunk;
        if (!read5(ring, data_leg(row, static_cast<uint32_t>(stripe % (shape_.legs - 1u))), row * shape_.stripe + in, buf + done, n)) return false;
    }
    return true;
}

bool RaidSet::write(abi::IoRing& ring, uint64_t at, const uint8_t* buf, size_t len) {
    if (shape_.level == 1) return mirrored(ring, true, at, len, [&](uint32_t leg) { return io_->data(ring, leg, true, at, const_cast<uint8_t*>(buf), len); });
    for (size_t done = 0, n; done < len; done += n) {
        const uint64_t stripe = (at + done) / shape_.stripe, row = stripe / (shape_.legs - 1u);
        const auto in = static_cast<uint32_t>((at + done) % shape_.stripe);
        n = shape_.stripe - in < len - done ? shape_.stripe - in : len - done;
        if (n > chunk5_) n = chunk5_;
        if (!write5(ring, data_leg(row, static_cast<uint32_t>(stripe % (shape_.legs - 1u))), parity_leg(row), row * shape_.stripe + in, buf + done, n)) return false;
    }
    return true;
}

// --- The log of rows ---
// Data and parity do not reach their legs at once. If the power fails in between, the block of the missing leg in that row could not be
// computed any more, though nobody wrote to it. So both are in a log before they go to their places. It is in the metadata of a leg,
// behind the bitmap, and counts only as long as nobody else has changed the superblocks.

uint64_t RaidSet::log_start() const { return kBitmapAt + file_.size(); }

bool RaidSet::log_row(abi::IoRing& ring, uint32_t data, uint32_t parity, uint64_t at, const uint8_t* buf, const uint8_t* sum, size_t len) {
    if (log_seq_ - log_placed_ >= slots_) { // the oldest one is about to go
        for (uint32_t i = 0; i < shape_.legs; ++i) if (legs_[i] == Leg::InSync && !io_->sync(ring, i)) return false;
        log_placed_ = log_seq_;
    }
    uint8_t* const s = slot_.data();
    __builtin_memset(s, 0, kSlotHead);
    abi::wr_le32(s, kSlotMagic);
    abi::wr_le64(s + kSlotId, log_id_);
    abi::wr_le64(s + kSlotEvents, events_);
    abi::wr_le64(s + kSlotSeq, log_seq_);
    abi::wr_le64(s + kSlotAt, at);
    abi::wr_le32(s + kSlotLen, static_cast<uint32_t>(len));
    abi::wr_le32(s + kSlotData, data);
    abi::wr_le32(s + kSlotParity, parity);
    __builtin_memcpy(s + kSlotHead, buf, len);
    __builtin_memcpy(s + kSlotHead + len, sum, len);
    abi::wr_le32(s + kSlotCrc, usr::crc32c(~0u, s, kSlotHead + 2u * len));
    const uint64_t to = log_start() + log_seq_ % slots_ * log_slot();
    for (uint32_t i = 0; i < shape_.legs; ++i) {
        if (legs_[i] != Leg::InSync || !io_->meta(ring, i, true, to, s, kSlotHead + 2u * len) || !io_->sync(ring, i)) continue;
        ++log_seq_;
        return true;
    }
    return false;
}

// The last row in the log did not reach its legs. Nothing else is written before it has.
bool RaidSet::redo(abi::IoRing& ring) {
    const uint32_t len = abi::rd_le32(slot_.data() + kSlotLen), data = abi::rd_le32(slot_.data() + kSlotData), parity = abi::rd_le32(slot_.data() + kSlotParity);
    const uint64_t at = abi::rd_le64(slot_.data() + kSlotAt);
    redo_ = !alive() || (data != kNoLeg && !io_->data(ring, data, true, at, slot_.data() + kSlotHead, len)) || !io_->data(ring, parity, true, at, slot_.data() + kSlotHead + len, len);
    return !redo_;
}

const char* RaidSet::replay(abi::IoRing& ring) {
    static constexpr char kLost[] = "it was written with a disk missing when the power failed, and what the missing disk had is not certain";
    if (abi::rd_le32(super_ + kOwn) != kOwnMagic || !slots_) return kLost;
    log_id_ = abi::rd_le64(super_ + kOwn + 8u);
    struct Row {
        uint64_t seq;
        uint32_t leg, slot;
    };
    usr::Vec<Row> rows;
    uint8_t* const s = slot_.data();
    auto load = [&](uint32_t leg, uint32_t slot) {
        const uint64_t from = log_start() + uint64_t{slot} * log_slot();
        if (!io_->meta(ring, leg, false, from, s, kSlotHead)) return false;
        const uint32_t len = abi::rd_le32(s + kSlotLen), crc = abi::rd_le32(s + kSlotCrc);
        if (abi::rd_le32(s) != kSlotMagic || abi::rd_le64(s + kSlotId) != log_id_ || abi::rd_le64(s + kSlotEvents) != events_ || !len || len > chunk5_ ||
            abi::rd_le64(s + kSlotSeq) % slots_ != slot) return false;
        if (!io_->meta(ring, leg, false, from + kSlotHead, s + kSlotHead, 2u * len)) return false;
        abi::wr_le32(s + kSlotCrc, 0);
        return usr::crc32c(~0u, s, kSlotHead + 2u * len) == crc;
    };
    for (uint32_t leg = 0; leg < shape_.legs; ++leg)
        for (uint32_t slot = 0; legs_[leg] == Leg::InSync && slot < slots_; ++slot)
            if (load(leg, slot) && !rows.push(Row{abi::rd_le64(s + kSlotSeq), leg, slot})) return "no memory";
    for (size_t i = 1; i < rows.size(); ++i)
        for (size_t j = i; j && rows[j].seq < rows[j - 1u].seq; --j) {
            const Row r = rows[j];
            rows[j] = rows[j - 1u], rows[j - 1u] = r;
        }
    // Older rows are left on a leg that could not take a later one. Of the first slot the content may be gone, as it was about to be used again.
    const uint64_t end = rows.empty() ? 0 : rows[rows.size() - 1u].seq + 1u, first = end > slots_ ? end - slots_ : 0;
    uint64_t next = first;
    for (const Row& row : rows) {
        if (row.seq < next) continue;
        if (row.seq != next && !(next == first && first && row.seq == first + 1u)) return kLost;
        next = row.seq + 1u;
    }
    uint64_t done = first;
    for (const Row& row : rows) {
        if (row.seq < done) continue;
        done = row.seq + 1u;
        if (!load(row.leg, row.slot)) return kLost;
        const uint32_t len = abi::rd_le32(s + kSlotLen), data = abi::rd_le32(s + kSlotData), parity = abi::rd_le32(s + kSlotParity);
        const uint64_t at = abi::rd_le64(s + kSlotAt);
        if (parity >= shape_.legs || legs_[parity] != Leg::InSync || (data != kNoLeg && (data >= shape_.legs || legs_[data] != Leg::InSync))) return kLost;
        if ((data != kNoLeg && !io_->data(ring, data, true, at, s + kSlotHead, len)) || !io_->data(ring, parity, true, at, s + kSlotHead + len, len)) return "its log cannot be replayed";
    }
    for (uint32_t i = 0; i < shape_.legs; ++i) if (legs_[i] == Leg::InSync && !io_->sync(ring, i)) return "its log cannot be replayed";
    usr::KlogLine(ring).s("lvm2: ").s(shape_.name).s(": ").u(static_cast<uint32_t>(rows.size())).s(" rows replayed from its log");
    unclean_ = logging_ = false;
    for (uint32_t i = 0; i < shape_.legs; ++i)
        if (legs_[i] == Leg::InSync && (!put_super(ring, i) || !io_->sync(ring, i))) return "its log cannot be replayed";
    return nullptr;
}

} // namespace blk
