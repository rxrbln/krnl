// Journal of ext3 and ext4 (jbd2): replay after a crash, and transactions for the changes of ext2-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "common/crc32c.h"
#include "common/klog.h"
#include "common/sort.h"
#include "common/wake_timer.h"
#include "fs/ext2.h"
#include "fs/jbd2.h"

namespace ext2 {

using abi::rd_be16;
using abi::rd_be32;
using abi::rd_be64;
using abi::rd_le16;
using abi::rd_le32;
using abi::wr_be16;
using abi::wr_be32;
using abi::wr_be64;

// What the journal knows of a file system block
struct JournalBlock {
    static constexpr uint8_t kRunning = 1; // changed since the last commit
    static constexpr uint8_t kEscaped = 2; // the copy in the log lacks the magic number
    static constexpr uint8_t kHome    = 4; // the copy in the log is also in its own place

    uint64_t key;  // number of the block + 1, 0: unused entry
    uint64_t log;  // disk block of the last committed copy, 0: none in the log
    uint8_t* copy; // of a changed block that had to leave the cache
    uint8_t  flags;

    bool in_log_only() const { return log != 0 && (flags & kHome) == 0; }
};

// Hash table from block number to JournalBlock; pointers are valid until the next get().
class JournalMap {
public:
    bool empty() const { return used_ == 0; }
    JournalBlock* begin() { return v_.begin(); }
    JournalBlock* end() { return v_.end(); }

    JournalBlock* find(uint64_t blk) {
        if (used_ == 0) return nullptr;
        JournalBlock* b = slot(blk + 1u);
        return b->key ? b : nullptr;
    }
    // The entry of blk, added if need be; nullptr without memory
    JournalBlock* get(uint64_t blk) {
        if (used_ + 1u > v_.size() / 4u * 3u && !grow()) return nullptr;
        JournalBlock* b = slot(blk + 1u);
        if (!b->key) b->key = blk + 1u, ++used_;
        return b;
    }
    void clear() {
        for (JournalBlock& b : v_) usr::free(b.copy);
        v_.reset();
        used_ = 0;
    }

private:
    JournalBlock* slot(uint64_t key) {
        uint64_t h = key ^ (key >> 33);
        h *= 0xFF51AFD7ED558CCDULL;
        h ^= h >> 33;
        size_t i = static_cast<size_t>(h);
        while (v_[i &= v_.size() - 1u].key != 0 && v_[i].key != key) ++i;
        return &v_[i];
    }
    bool grow() {
        usr::Vec<JournalBlock> old;
        old.swap(v_);
        if (!v_.resize(old.size() ? old.size() * 2u : 64u)) {
            old.swap(v_);
            return false;
        }
        for (const JournalBlock& b : old) if (b.key) *slot(b.key) = b;
        return true;
    }

    usr::Vec<JournalBlock> v_; // a power of two in size
    size_t used_ = 0;
};

// Metadata changes collect in the cache of the file system and in one running transaction. A commit writes them to the
// log; later, a checkpoint writes them to their own places and empties the log. Until then moved() blocks are read from it.
template <class Fs> class Journal {
public:
    // Reads the journal, and with kIncompatRecover what its transactions left. Nothing is written.
    // Returns why the volume may only be read, or nullptr.
    const char* load(Fs& fs, bool rw) {
        fs_ = &fs;
        bs_ = fs.block_size;
        const bool rev1 = rd_le32(fs.sb_raw + kSbRevLevel) >= kDynamicRev, recover = (fs.feature_incompat & kIncompatRecover) != 0;
        if (!rev1 || !(rd_le32(fs.sb_raw + kSbFeatureCompat) & kCompatHasJournal)) return recover ? "its journal is missing" : nullptr;
        if (!rw && !recover) return nullptr;
        const uint32_t ino = rd_le32(fs.sb_raw + kSbJournalInum);
        if (ino == 0) return "its journal is on another device";
        const char* why = open(ino);
        if (!why && recover) why = scan();
        if (why) return why;
        if (rd_be32(super_.data() + jbd2::kSbErrno)) return "its journal has recorded an error";
        if (version1_) return "its journal has the format of version 1";
        // A transaction ends between two requests. The largest request changes a bitmap in every group.
        if (static_cast<uint64_t>(fs.num_groups) + fs.gd_blocks + kRequestBlocks > capacity() / 2u) return "its journal is too small for it";
        limit_ = capacity() / 4u < fs.blk_cache.slot_count() / 2u ? capacity() / 4u : fs.blk_cache.slot_count() / 2u;
        usable_ = true;
        return nullptr;
    }

    bool active() const { return active_; }
    bool replayed() const { return !map_.empty() || fc_replayed_; }
    bool has_pending_fc() const { return !fc_ops_.empty(); }

    // Before the first change of a volume: stores what load() found and marks the volume as in need of its journal.
    bool start() {
        if (!usable_ || active_) return true;
        if (!timer_ && !(timer_ = usr::WakeTimer::make(*fs_->ring, kCommitMs))) return abort("no memory for its journal");
        if (!map_.empty() && !(copy_home() && fs_->flush_device())) return abort("its journal could not be replayed");
        map_.clear();
        if (!fc_ops_.empty()) {
            if (!replay_fast_commits()) return abort("its journal fast commits could not be replayed");
            fc_ops_.reset();
            fc_replayed_ = true;
            // Clear the fast-commit head block so a later mount won't re-replay it.
            if (last_ + 1u < len_) {
                uint8_t* zero = scratch();
                if (!zero) return abort("no memory for its journal");
                __builtin_memset(zero, 0, bs_);
                const uint64_t fc_blk = disk_block(last_ + 1u);
                if (!fc_blk || !fs_->blk_io_home(true, fc_blk, zero) || !fs_->flush_device())
                    return abort("its journal fast commits could not be cleared");
            }
        }
        ++sequence_; // no block of an earlier use has it
        const uint32_t fast = incompat_ & jbd2::kIncompatFastCommit;
        incompat_ = fast | jbd2::kIncompatRevoke | (fs_->feature_incompat & kIncompat64Bit ? jbd2::kIncompat64Bit : 0u) |
                    (fs_->has_metadata_csum ? jbd2::kIncompatCsumV3 : 0u);
        wr_be32(super_.data() + jbd2::kSbFeatureCompat, 0);
        wr_be32(super_.data() + jbd2::kSbFeatureIncompat, incompat_);
        super_[jbd2::kSbChecksumType] = csum() ? jbd2::kCsumCrc32c : 0u;
        head_ = first_;
        used_ = 0;
        if (!fs_->set_recover(true) || !fs_->flush_device() || !write_super(head_) || !fs_->flush_device())
            return abort("its journal could not be started");
        return active_ = true;
    }

    // Stores everything and marks the volume as clean.
    bool close() {
        if (!active_) return true;
        if (!commit()) return false;
        if (!checkpoint() || !write_super(0) || !fs_->flush_device() || !fs_->set_recover(false) || !fs_->flush_device())
            return abort("its journal could not be closed");
        active_ = false;
        return true;
    }

    // Whether the current version of a block is not in its own place
    bool moved(uint64_t blk) {
        const JournalBlock* b = map_.find(blk);
        return b && (b->copy || b->in_log_only());
    }

    // Reads and writes of the cache: 1 done, -1 failed, 0 the block is not in the journal
    int io(bool write, uint64_t blk, uint8_t* buf) {
        JournalBlock* b = map_.find(blk);
        if (!b) return 0;
        if (write) {
            if (b->flags & JournalBlock::kRunning) {
                if (!b->copy) b->copy = static_cast<uint8_t*>(usr::malloc(bs_));
                if (!b->copy) return -1;
                __builtin_memcpy(b->copy, buf, bs_);
                return 1;
            }
            if (!fs_->blk_io_home(true, blk, buf)) return -1;
            b->flags |= JournalBlock::kHome;
            return 1;
        }
        if (b->copy) __builtin_memcpy(buf, b->copy, bs_);
        else if (!b->in_log_only()) return 0;
        else if (!fs_->blk_io_home(false, b->log, buf)) return -1;
        else if (b->flags & JournalBlock::kEscaped) wr_be32(buf, jbd2::kMagic);
        return 1;
    }

    // Whether a changed block of the cache may be written to its place now. Before a commit that is only file data.
    bool may_write(uint64_t blk, bool data_only) {
        const JournalBlock* b = map_.find(blk);
        return !b || (!(b->flags & JournalBlock::kRunning) && !(data_only && b->log));
    }
    void wrote_home(uint64_t blk) {
        if (JournalBlock* b = map_.find(blk)) b->flags |= JournalBlock::kHome;
    }

    // A metadata block changes with the running transaction.
    void join(uint64_t blk) {
        if (!active_) return;
        JournalBlock* b = map_.get(blk);
        if (!b || !running_.reserve(running_.size() + 1u)) return (void)abort("no memory for its journal");
        if (b->flags & JournalBlock::kRunning) return;
        b->flags |= JournalBlock::kRunning;
        if (running_.empty()) timer_->start(*fs_->ring);
        running_.push(blk);
    }

    // The running transaction frees blocks. They keep their content, and are not used again, until its commit.
    void release(uint64_t blk, uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) {
            fs_->blk_cache.invalidate(blk + i);
            JournalBlock* b = map_.find(blk + i);
            if (!b) continue;
            b->flags &= static_cast<uint8_t>(~JournalBlock::kRunning);
            usr::free(b->copy);
            b->copy = nullptr;
            if (b->log && !revoked_.push(blk + i)) return (void)abort("no memory for its journal");
        }
        fs_->free_blocks_count += n;
        pending_ += n;
        if (!freed_.empty() && freed_.back().blk + freed_.back().n == blk) freed_.back().n += n;
        else if (!freed_.push(Range{blk, n})) (void)abort("no memory for its journal");
    }

    // Between two requests, where the file system is consistent
    void end_op() {
        const bool due = timer_ && timer_->take_ended();
        if (!active_ || (running_.empty() && freed_.empty())) return;
        const bool space = pending_ && fs_->free_blocks_count < pending_ + kRequestBlocks + fs_->run_blocks();
        if (running_.size() >= limit_ || space || due) (void)commit();
    }

    // Ends the wait for a request when end_op() has something to do.
    void ends_wait(abi::Sqe& recv) const {
        if (timer_) timer_->ends_wait(recv);
    }

    // Everything done so far survives a power cut once this returns true.
    bool commit() {
        if (!active_) return false;
        fs_->free_blocks_count -= pending_;
        for (Range& r : freed_) if (!fs_->clear_used(r.blk, r.n)) r.n = 0; // nothing to trim, as some were free
        if (!fs_->flush_super_and_gd(true) || !active_) return abort(kWriteError);
        if (!fs_->flush_dirty_blocks_batched(true)) return abort(kWriteError); // ordered mode: data before the metadata that refers to it

        usr::Vec<Logged> blocks;
        for (const uint64_t blk : running_)
            if (map_.find(blk)->flags & JournalBlock::kRunning) (void)blocks.push(Logged{blk, 0, false});
        if (blocks.failed()) return abort("no memory for its journal");
        if (blocks.empty() && revoked_.empty()) {
            running_.clear();
            freed_.clear();
            pending_ = 0;
            return fs_->flush_device() || abort(kWriteError);
        }
        usr::sort(blocks, [](const Logged& a, const Logged& b) { return a.blk < b.blk; });
        if (log_blocks(blocks.size()) > capacity()) return abort("a change is larger than its journal");
        if (log_blocks(blocks.size()) > capacity() - used_ && !checkpoint()) return abort(kWriteError);

        uint32_t pos = head_;
        if (!put_revokes(pos) || !put_blocks(pos, blocks) || !send() || !fs_->flush_device()) return abort(kWriteError);
        if (!put_commit(pos) || !send() || !fs_->flush_device()) return abort(kWriteError);

        used_ += distance(head_, pos);
        head_ = pos;
        ++sequence_;
        for (const uint64_t blk : revoked_) if (JournalBlock* b = map_.find(blk)) b->log = 0;
        for (const Logged& l : blocks) {
            JournalBlock* b = map_.find(l.blk);
            b->log = l.log;
            b->flags = l.escaped ? JournalBlock::kEscaped : 0u;
            usr::free(b->copy);
            b->copy = nullptr;
        }
        for (const Range& r : freed_) fs_->note_trim(r.blk, r.n);
        fs_->flush_trim();
        running_.clear();
        revoked_.clear();
        freed_.clear();
        pending_ = 0;
        return used_ <= capacity() / 2u || checkpoint() || abort(kWriteError);
    }

    const auto& runs() const { return runs_; }

private:
    static constexpr uint32_t kCommitMs = 5000;
    static constexpr uint32_t kRequestBlocks = 128; // what a request changes at most, without bitmaps and group descriptors
    static constexpr const char* kWriteError = "its journal could not be written";

    struct Range { uint64_t blk; uint32_t n; };    // blocks from blk on
    struct Run { uint32_t pos; uint64_t blk; uint32_t n; }; // the journal from pos on is on the disk from blk on
    struct Logged { uint64_t blk, log; bool escaped; };
    struct FcTlv { uint16_t tag; uint32_t off, len; };

    bool csum() const { return (incompat_ & (jbd2::kIncompatCsumV2 | jbd2::kIncompatCsumV3)) != 0; }
    uint32_t tail() const { return csum() ? jbd2::kBlockTail : 0u; }
    uint32_t capacity() const { return last_ - first_ - 1u; }
    uint32_t next(uint32_t pos) const { return pos + 1u == last_ ? first_ : pos + 1u; }
    uint32_t distance(uint32_t from, uint32_t to) const { return to >= from ? to - from : to - from + last_ - first_; }

    // From here on nothing is written any more: the disk has the state of the last commit.
    bool abort(const char* why) {
        if (!fs_->read_only) usr::KlogLine(*fs_->ring).s("[ext2] read only from now on: ").s(why);
        fs_->read_only = why;
        return active_ = false;
    }

    // --- Where the journal is ---

    // The disk block of a journal block, 0: none. n receives how many follow each other from there.
    uint64_t disk_block(uint32_t pos, uint32_t* n = nullptr) const {
        size_t lo = 0, hi = runs_.size();
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2u;
            if (runs_[mid].pos + runs_[mid].n <= pos) lo = mid + 1u;
            else hi = mid;
        }
        if (lo == runs_.size()) return 0;
        const uint32_t in = pos - runs_[lo].pos;
        if (n) *n = runs_[lo].n - in;
        return runs_[lo].blk + in;
    }
    bool is_own(uint64_t blk) const {
        for (const Run& r : runs_) if (blk >= r.blk && blk - r.blk < r.n) return true;
        return false;
    }

    const char* open(uint32_t ino) {
        static constexpr const char* kDamaged = "its journal is damaged";
        uint8_t raw[128];
        uint64_t blk = 0;
        if (!fs_->read_inode(ino, raw) || !fs_->get_inode_block(raw, 0, blk)) return "its journal cannot be read";
        if (blk == 0 || blk >= fs_->blocks_count || !super_.resize(bs_)) return kDamaged;
        if (!fs_->blk_io_home(false, blk, super_.data())) return "its journal cannot be read";
        const uint8_t* s = super_.data();
        const uint32_t type = rd_be32(s + jbd2::kHdrType), len = rd_be32(s + jbd2::kSbMaxLen);
        if (rd_be32(s) != jbd2::kMagic || (type != jbd2::kSuperV1 && type != jbd2::kSuperV2) || rd_be32(s + jbd2::kSbBlockSize) != bs_) return kDamaged;
        version1_ = type == jbd2::kSuperV1;
        incompat_ = version1_ ? 0u : rd_be32(s + jbd2::kSbFeatureIncompat);
        csum_v1_ = !version1_ && (rd_be32(s + jbd2::kSbFeatureCompat) & jbd2::kCompatChecksum);
        constexpr uint32_t kKnown = jbd2::kIncompatRevoke | jbd2::kIncompat64Bit | jbd2::kIncompatAsyncCommit |
                                    jbd2::kIncompatCsumV2 | jbd2::kIncompatCsumV3 | jbd2::kIncompatFastCommit;
        if ((incompat_ & ~kKnown) || (!version1_ && rd_be32(s + jbd2::kSbFeatureRoCompat))) return "its journal has unknown features";
        if (csum() && (s[jbd2::kSbChecksumType] != jbd2::kCsumCrc32c || super_csum() != rd_be32(s + jbd2::kSbChecksum))) return kDamaged;
        seed_ = usr::crc32c(~0u, s + jbd2::kSbUuid, jbd2::kUuidLen);
        first_ = rd_be32(s + jbd2::kSbFirst);
        sequence_ = rd_be32(s + jbd2::kSbSequence);
        start_ = rd_be32(s + jbd2::kSbStart);
        uint32_t fast = 0;
        if (incompat_ & jbd2::kIncompatFastCommit) {
            fast = rd_be32(s + jbd2::kSbNumFcBlocks);
            if (fast == 0) fast = jbd2::kFcDefaultBlocks;
        }
        if (len > fs_->blocks_count || fast >= len) return kDamaged;
        len_ = len;
        last_ = len - fast;
        if (first_ == 0 || first_ >= last_ || last_ - first_ < 8u || (start_ && (start_ < first_ || start_ >= last_))) return kDamaged;
        for (uint32_t pos = 0; pos < len; ++pos) {
            if (!fs_->get_inode_block(raw, pos, blk) || blk == 0 || blk >= fs_->blocks_count) return kDamaged;
            if (!runs_.empty() && runs_.back().blk + runs_.back().n == blk) ++runs_.back().n;
            else if (!runs_.push(Run{pos, blk, 1})) return "no memory for its journal";
        }
        return nullptr;
    }

    uint32_t super_csum() const {
        constexpr uint32_t kZero = 0;
        const uint32_t c = usr::crc32c(usr::crc32c(~0u, super_.data(), jbd2::kSbChecksum), &kZero, 4);
        return usr::crc32c(c, super_.data() + jbd2::kSbChecksum + 4u, jbd2::kSbSize - jbd2::kSbChecksum - 4u);
    }

    // The log starts at `start` with sequence_; 0: it is empty and the volume clean.
    bool write_super(uint32_t start) {
        uint8_t* s = super_.data();
        wr_be32(s + jbd2::kSbSequence, sequence_);
        wr_be32(s + jbd2::kSbStart, start);
        if (!start) wr_be32(s + jbd2::kSbHead, head_);
        wr_be32(s + jbd2::kSbChecksum, csum() ? super_csum() : 0u);
        return fs_->blk_io_home(true, disk_block(0), s);
    }

    // --- Replay ---

    // A journal block, read with those that follow it; valid until another transfer uses the buffer
    const uint8_t* log_read(uint32_t pos) {
        if (pos < window_ || pos - window_ >= window_n_) {
            uint32_t n = 0;
            const uint64_t blk = disk_block(pos, &n);
            if (n > fs_->run_blocks()) n = fs_->run_blocks();
            window_n_ = 0;
            if (!blk || !fs_->blk_read_run(blk, n)) return nullptr;
            window_ = pos, window_n_ = n;
        }
        return fs_->run_buf + static_cast<size_t>(pos - window_) * bs_;
    }

    // Checksum of a block that has it in the 4 bytes at `at`
    uint32_t block_csum(const uint8_t* b, uint32_t at) const {
        constexpr uint32_t kZero = 0;
        const uint32_t c = usr::crc32c(usr::crc32c(seed_, b, at), &kZero, 4);
        return usr::crc32c(c, b + at + 4u, bs_ - at - 4u);
    }
    uint32_t data_csum(const uint8_t* b, uint32_t sequence) const {
        uint8_t seq[4];
        wr_be32(seq, sequence);
        return usr::crc32c(usr::crc32c(seed_, seq, sizeof(seq)), b, bs_);
    }
    static uint32_t crc32_be(uint32_t crc, const uint8_t* p, size_t n) {
        for (; n; --n) {
            crc ^= static_cast<uint32_t>(*p++) << 24;
            for (int b = 0; b < 8; ++b) crc = (crc << 1) ^ (0x04C11DB7u & (0u - (crc >> 31)));
        }
        return crc;
    }

    bool commit_valid(const uint8_t* b, uint32_t crc_v1) const {
        const uint32_t found = rd_be32(b + jbd2::kCommitCsum);
        if (csum_v1_) {
            const uint8_t type = b[jbd2::kCommitCsumType], size = b[jbd2::kCommitCsumSize];
            return (type == jbd2::kCsumCrc32 && size == 4u && found == crc_v1) || (type == 0 && size == 0 && found == 0);
        }
        if (!csum() || found == block_csum(b, jbd2::kCommitCsum)) return true;
        // Only the header may have reached the disk; the rest of the block is unused.
        constexpr uint32_t kZero = 0;
        uint32_t c = usr::crc32c(usr::crc32c(seed_, b, jbd2::kCommitCsum), &kZero, 4);
        c = usr::crc32c(c, b + jbd2::kCommitCsum + 4u, jbd2::kCommitHdrSize - jbd2::kCommitCsum - 4u);
        for (uint32_t i = jbd2::kCommitHdrSize; i < bs_; i += 4u) c = usr::crc32c(c, &kZero, 4);
        return found == c;
    }

    // Collects the last copy of each block in the committed transactions. sequence_ and head_ are those after them.
    const char* scan() {
        static constexpr const char* kUnreadable = "its journal cannot be read";
        head_ = start_ ? start_ : first_;
        if (!start_) return nullptr;
        usr::Vec<Logged> blocks;
        usr::Vec<uint64_t> revoked;
        usr::Vec<uint8_t> desc;
        if (!desc.resize(bs_)) return "no memory for its journal";
        const uint32_t tag_size = jbd2::tag_bytes(incompat_), entry = incompat_ & jbd2::kIncompat64Bit ? 8u : 4u;
        uint32_t pos = start_, crc_v1 = ~0u;
        uint64_t last_time = 0;
        bool bad = false, damaged = false;
        for (uint32_t left = last_ - first_; left;) {
            const uint8_t* b = log_read(pos);
            if (!b) return kUnreadable;
            if (rd_be32(b) != jbd2::kMagic || rd_be32(b + jbd2::kHdrSequence) != sequence_) break;
            const uint32_t type = rd_be32(b + jbd2::kHdrType);
            pos = next(pos), --left;
            if (type == jbd2::kDescriptor) {
                __builtin_memcpy(desc.data(), b, bs_);
                b = desc.data();
                bad = bad || (csum() && block_csum(b, bs_ - jbd2::kBlockTail) != rd_be32(b + bs_ - jbd2::kBlockTail));
                if (csum_v1_) crc_v1 = crc32_be(crc_v1, b, bs_);
                for (uint32_t at = jbd2::kHdrSize; left && at + tag_size <= bs_ - tail();) {
                    const uint8_t* tag = b + at;
                    const uint32_t flags = rd_be16(tag + jbd2::kTagFlags);
                    uint64_t blk = rd_be32(tag + jbd2::kTagBlock);
                    if (incompat_ & jbd2::kIncompat64Bit) blk |= static_cast<uint64_t>(rd_be32(tag + jbd2::kTagBlockHigh)) << 32;
                    bad = bad || blk >= fs_->blocks_count || is_own(blk);
                    if (!bad && (csum() || csum_v1_)) {
                        const uint8_t* data = log_read(pos);
                        if (!data) return kUnreadable;
                        if (csum_v1_) crc_v1 = crc32_be(crc_v1, data, bs_);
                        else if (incompat_ & jbd2::kIncompatCsumV3) bad = data_csum(data, sequence_) != rd_be32(tag + jbd2::kTagCsum32);
                        else bad = (data_csum(data, sequence_) & 0xFFFFu) != rd_be16(tag + jbd2::kTagCsum16);
                    }
                    if (!bad) (void)blocks.push(Logged{blk, disk_block(pos), (flags & jbd2::kFlagEscape) != 0});
                    pos = next(pos), --left;
                    at += tag_size + (flags & jbd2::kFlagSameUuid ? 0u : jbd2::kUuidLen);
                    if (flags & jbd2::kFlagLastTag) break;
                }
            } else if (type == jbd2::kRevoke) {
                const uint32_t bytes = rd_be32(b + jbd2::kRevokeCount);
                bad = bad || bytes > bs_ - tail() || (csum() && block_csum(b, bs_ - jbd2::kBlockTail) != rd_be32(b + bs_ - jbd2::kBlockTail));
                for (uint32_t at = jbd2::kRevokeHdrSize; !bad && at + entry <= bytes; at += entry) {
                    const uint64_t rblk = entry == 8u ? rd_be64(b + at) : static_cast<uint64_t>(rd_be32(b + at));
                    (void)revoked.push(rblk);
                }
            } else if (type == jbd2::kCommit) {
                const uint64_t time = rd_be64(b + jbd2::kCommitSec);
                if (bad || !commit_valid(b, crc_v1)) {
                    // The commit block is written last, so it proves damage, unless it is from an earlier use of the journal.
                    damaged = time >= last_time && !(incompat_ & jbd2::kIncompatAsyncCommit);
                    break;
                }
                if (blocks.failed() || revoked.failed()) return "no memory for its journal";
                for (const uint64_t blk : revoked) if (JournalBlock* e = map_.find(blk)) e->log = 0;
                for (const Logged& l : blocks) {
                    JournalBlock* e = map_.get(l.blk);
                    if (!e) return "no memory for its journal";
                    e->log = l.log;
                    e->flags = l.escaped ? JournalBlock::kEscaped : 0u;
                }
                blocks.clear();
                revoked.clear();
                last_time = time;
                crc_v1 = ~0u;
                ++sequence_;
                head_ = pos;
            } else {
                break;
            }
        }
        const char* fc_err = nullptr;
        if (!damaged && (incompat_ & jbd2::kIncompatFastCommit)) fc_err = scan_fast_commits();
        window_n_ = 0;
        return damaged ? "a transaction in its journal is damaged" : fc_err;
    }

    // Validates any complete fast-commit transactions following the standard journal and stages their TLVs in fc_ops_.
    // Returns an error string only when a valid fast commit uses unsupported features/tags (forcing read-only).
    const char* scan_fast_commits() {
        fc_ops_.reset();
        fc_buf_.reset();
        uint32_t expected_seq = sequence_;
        uint32_t pos = last_ + 1u;
        while (pos < len_) {
            uint32_t crc = 0;
            usr::Vec<FcTlv> tx_ops;
            usr::Vec<uint8_t> tx_buf;
            bool started = false, finished = false, unsupported = false;
            uint32_t cur = pos;
            for (; cur < len_ && !finished; ++cur) {
                const uint8_t* b = log_read(cur);
                if (!b) return nullptr;
                for (uint32_t at = 0; at + jbd2::kFcTagSize <= bs_;) {
                    const uint32_t tag = rd_le16(b + at), n = rd_le16(b + at + 2u);
                    if (n > bs_ - at - jbd2::kFcTagSize || tag == 0 || tag > jbd2::kFcHead) return nullptr;
                    const uint8_t* value = b + at + jbd2::kFcTagSize;
                    if (!started) {
                        if (tag != jbd2::kFcHead || n < 8u || rd_le32(value + 4) != expected_seq) return nullptr;
                        if (rd_le32(value) != 0u) unsupported = true; // unknown fast-commit feature flags
                        started = true;
                        crc = usr::crc32c(crc, b + at, jbd2::kFcTagSize + n);
                        at += jbd2::kFcTagSize + n;
                        continue;
                    }
                    if (tag == jbd2::kFcTail) {
                        if (n < 8u || rd_le32(value) != expected_seq ||
                            usr::crc32c(crc, b + at, jbd2::kFcTagSize + 4u) != rd_le32(value + 4)) {
                            return nullptr;
                        }
                        finished = true;
                        break;
                    }
                    if (tag != jbd2::kFcPad) {
                        if (tag < jbd2::kFcAddRange || tag > jbd2::kFcInode) {
                            unsupported = true;
                        } else {
                            const uint32_t base = static_cast<uint32_t>(tx_buf.size());
                            if (!tx_buf.resize(base + n) || !tx_ops.push(FcTlv{static_cast<uint16_t>(tag), base, n})) {
                                return "no memory for its journal";
                            }
                            if (n) __builtin_memcpy(tx_buf.data() + base, value, n);
                        }
                    }
                    crc = usr::crc32c(crc, b + at, jbd2::kFcTagSize + n);
                    at += jbd2::kFcTagSize + n;
                }
            }
            if (!finished) break;
            if (unsupported) {
                fc_ops_.reset();
                fc_buf_.reset();
                return "its journal has fast commits, which only Linux and e2fsck replay";
            }
            const uint32_t base = static_cast<uint32_t>(fc_buf_.size());
            if (!fc_buf_.resize(base + tx_buf.size())) return "no memory for its journal";
            if (!tx_buf.empty()) __builtin_memcpy(fc_buf_.data() + base, tx_buf.data(), tx_buf.size());
            for (FcTlv t : tx_ops) {
                t.off += base;
                if (!fc_ops_.push(t)) return "no memory for its journal";
            }
            // Record even an empty HEAD+TAIL fast commit via a PAD sentinel so start() clears it.
            if (tx_ops.empty() && !fc_ops_.push(FcTlv{jbd2::kFcPad, 0, 0})) return "no memory for its journal";
            ++expected_seq;
            pos = cur;
        }
        sequence_ = expected_seq;
        return nullptr;
    }

    bool replay_fast_commits() {
        for (const FcTlv& t : fc_ops_) {
            if (t.tag == jbd2::kFcPad) continue;
            if (!fs_->replay_fc_tlv(t.tag, fc_buf_.data() + t.off, t.len)) return false;
        }
        return fs_->flush_super_and_gd(false) && fs_->flush_dirty_blocks_batched(false) && fs_->flush_device();
    }

    // --- Transfers of blocks that lie one after another in the buffer of the file system ---

    // Adds a disk block to the next transfer, with its data if it is a write.
    bool stage(uint64_t blk, const uint8_t* data = nullptr) {
        if (staged_ == fs_->run_blocks() && !send()) return false;
        if (data) __builtin_memcpy(fs_->run_buf + static_cast<size_t>(staged_) * bs_, data, bs_);
        ++staged_;
        if (pieces_.empty() || pieces_.back().blk + pieces_.back().n != blk) return pieces_.push(Range{blk, 1});
        ++pieces_.back().n;
        return true;
    }
    bool send(bool write = true) {
        usr::Vec<usr::BlkBatchReq> reqs;
        uint32_t at = 0;
        for (const Range& p : pieces_) {
            (void)reqs.push(usr::BlkBatchReq{write, at * bs_, fs_->disk_offset(p.blk), p.n * bs_});
            at += p.n;
        }
        const bool ok = !reqs.failed() && !pieces_.failed() && fs_->transfer(write, reqs.data(), reqs.size());
        pieces_.reset();
        staged_ = 0;
        return ok;
    }

    // Writes the blocks whose last version is only in the log to their places.
    bool copy_home() {
        usr::Vec<Logged> todo;
        for (const JournalBlock& b : map_)
            if (b.key && b.in_log_only()) (void)todo.push(Logged{b.key - 1u, b.log, (b.flags & JournalBlock::kEscaped) != 0});
        if (todo.failed()) return false;
        usr::sort(todo, [](const Logged& a, const Logged& b) { return a.blk < b.blk; });
        for (size_t at = 0, n; at < todo.size(); at += n) {
            n = todo.size() - at < fs_->run_blocks() ? todo.size() - at : fs_->run_blocks();
            for (size_t i = 0; i < n; ++i) if (!stage(todo[at + i].log)) return false;
            if (!send(false)) return false;
            for (size_t i = 0; i < n; ++i) {
                uint8_t* data = fs_->run_buf + i * bs_;
                if (todo[at + i].escaped) wr_be32(data, jbd2::kMagic);
                if (todo[at + i].blk == fs_->super_block()) fs_->keep_recover(data);
                if (!stage(todo[at + i].blk)) return false;
            }
            if (!send(true)) return false;
            for (size_t i = 0; i < n; ++i) wrote_home(todo[at + i].blk);
        }
        return true;
    }

    // --- Transactions ---

    // Everything committed goes to its place, and the log starts anew behind the last transaction.
    bool checkpoint() {
        if (!fs_->flush_dirty_blocks_batched(false) || !copy_home() || !fs_->flush_device()) return false;
        // The new start has to be on the disk before the old transactions are overwritten.
        if (!write_super(head_) || !fs_->flush_device()) return false;
        used_ = 0;
        if (running_.empty()) map_.clear();
        else for (JournalBlock& b : map_) b.log = 0, b.flags &= JournalBlock::kRunning;
        return true;
    }

    uint32_t tags_per_block() const { return (bs_ - jbd2::kHdrSize - jbd2::kUuidLen - tail()) / jbd2::tag_bytes(incompat_); }
    uint32_t revokes_per_block() const { return (bs_ - jbd2::kRevokeHdrSize - tail()) / (incompat_ & jbd2::kIncompat64Bit ? 8u : 4u); }
    uint64_t log_blocks(size_t n) const {
        return static_cast<uint64_t>(n) + (n + tags_per_block() - 1u) / tags_per_block() + (revoked_.size() + revokes_per_block() - 1u) / revokes_per_block() + 1u;
    }

    void begin_block(uint8_t* b, uint32_t type) const {
        __builtin_memset(b, 0, bs_);
        wr_be32(b + jbd2::kHdrMagic, jbd2::kMagic);
        wr_be32(b + jbd2::kHdrType, type);
        wr_be32(b + jbd2::kHdrSequence, sequence_);
    }
    bool put(uint32_t& pos, const uint8_t* data) {
        const uint64_t blk = disk_block(pos);
        pos = next(pos);
        return stage(blk, data);
    }

    bool put_revokes(uint32_t& pos) {
        const uint32_t entry = incompat_ & jbd2::kIncompat64Bit ? 8u : 4u;
        uint8_t* b = scratch();
        if (!b) return false;
        for (size_t i = 0; i < revoked_.size();) {
            begin_block(b, jbd2::kRevoke);
            uint32_t at = jbd2::kRevokeHdrSize;
            for (; i < revoked_.size() && at + entry <= bs_ - tail(); ++i, at += entry) {
                if (entry == 8u) wr_be64(b + at, revoked_[i]);
                else wr_be32(b + at, static_cast<uint32_t>(revoked_[i]));
            }
            wr_be32(b + jbd2::kRevokeCount, at);
            if (csum()) wr_be32(b + bs_ - jbd2::kBlockTail, block_csum(b, bs_ - jbd2::kBlockTail));
            if (!put(pos, b)) return false;
        }
        return true;
    }

    bool put_blocks(uint32_t& pos, usr::Vec<Logged>& blocks) {
        uint8_t* desc = scratch();
        if (!desc || !escape_buf_.resize(bs_)) return false;
        const uint32_t tag_size = jbd2::tag_bytes(incompat_);
        for (size_t i = 0; i < blocks.size();) {
            const uint32_t desc_pos = pos;
            pos = next(pos);
            begin_block(desc, jbd2::kDescriptor);
            const size_t end = blocks.size() - i > tags_per_block() ? i + tags_per_block() : blocks.size();
            for (uint32_t at = jbd2::kHdrSize; i < end; ++i) {
                Logged& l = blocks[i];
                const uint32_t slot = fs_->blk_cache.peek(l.blk);
                const uint8_t* data = slot != usr::kCacheNil ? fs_->blk_cache.slot_data(slot) : map_.find(l.blk)->copy;
                if (!data) return false;
                l.escaped = rd_be32(data) == jbd2::kMagic;
                if (l.escaped) {
                    __builtin_memcpy(escape_buf_.data(), data, bs_);
                    wr_be32(escape_buf_.data(), 0);
                    data = escape_buf_.data();
                }
                const bool first = at == jbd2::kHdrSize;
                uint8_t* tag = desc + at;
                wr_be32(tag + jbd2::kTagBlock, static_cast<uint32_t>(l.blk));
                if (incompat_ & jbd2::kIncompat64Bit) wr_be32(tag + jbd2::kTagBlockHigh, static_cast<uint32_t>(l.blk >> 32));
                wr_be16(tag + jbd2::kTagFlags, static_cast<uint16_t>((l.escaped ? jbd2::kFlagEscape : 0u) | (first ? 0u : jbd2::kFlagSameUuid) |
                                                                    (i + 1u == end ? jbd2::kFlagLastTag : 0u)));
                if (csum()) wr_be32(tag + jbd2::kTagCsum32, data_csum(data, sequence_));
                at += tag_size;
                if (first) {
                    __builtin_memcpy(desc + at, super_.data() + jbd2::kSbUuid, jbd2::kUuidLen);
                    at += jbd2::kUuidLen;
                }
                l.log = disk_block(pos);
                if (!put(pos, data)) return false;
            }
            if (csum()) wr_be32(desc + bs_ - jbd2::kBlockTail, block_csum(desc, bs_ - jbd2::kBlockTail));
            if (!stage(disk_block(desc_pos), desc)) return false;
        }
        return true;
    }

    bool put_commit(uint32_t& pos) {
        uint8_t* b = scratch();
        if (!b) return false;
        begin_block(b, jbd2::kCommit);
        wr_be64(b + jbd2::kCommitSec, fs_->now());
        if (csum()) wr_be32(b + jbd2::kCommitCsum, block_csum(b, jbd2::kCommitCsum));
        return put(pos, b);
    }

    uint8_t* scratch() { return scratch_.resize(bs_) ? scratch_.data() : nullptr; }

    Fs* fs_ = nullptr;
    uint32_t bs_ = 0;
    bool usable_ = false, active_ = false, version1_ = false, csum_v1_ = false, fc_replayed_ = false;
    uint32_t incompat_ = 0, seed_ = 0;
    uint32_t first_ = 0, last_ = 0, len_ = 0; // the log is from first_ up to last_, fast commits follow
    uint32_t start_ = 0;                      // where load() found the log
    uint32_t head_ = 0, used_ = 0;            // the next transaction goes to head_, used_ blocks before it are in use
    uint32_t sequence_ = 0;                   // of the running transaction
    usr::Vec<uint8_t> super_, scratch_, escape_buf_, fc_buf_;
    usr::Vec<FcTlv> fc_ops_;
    usr::Vec<Run> runs_;
    uint32_t window_ = 0, window_n_ = 0;      // what log_read() has in the buffer
    usr::Vec<Range> pieces_;
    uint32_t staged_ = 0;

    JournalMap map_;
    usr::Vec<uint64_t> running_, revoked_;    // may name blocks that have left the transaction, or the log
    usr::Vec<Range> freed_;
    uint32_t pending_ = 0;                    // blocks in freed_
    uint32_t limit_ = 0;
    usr::WakeTimer* timer_ = nullptr; // runs from the first change of a transaction
};

} // namespace ext2
