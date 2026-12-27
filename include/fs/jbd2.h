// jbd2 on-disk format: the journal of ext3 and ext4, big-endian throughout
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace jbd2 {

constexpr uint32_t kMagic = 0xC03B3998u;

// Header of each block that is not a copy of a file system block
constexpr uint32_t kHdrMagic    = 0;
constexpr uint32_t kHdrType     = 4;
constexpr uint32_t kHdrSequence = 8;
constexpr uint32_t kHdrSize     = 12;

constexpr uint32_t kDescriptor = 1;
constexpr uint32_t kCommit     = 2;
constexpr uint32_t kSuperV1    = 3;
constexpr uint32_t kSuperV2    = 4;
constexpr uint32_t kRevoke     = 5;

// Superblock, in block 0 of an internal journal
constexpr uint32_t kSbBlockSize       = 0x0C;
constexpr uint32_t kSbMaxLen          = 0x10;
constexpr uint32_t kSbFirst           = 0x14;
constexpr uint32_t kSbSequence        = 0x18; // of the first transaction in the log
constexpr uint32_t kSbStart           = 0x1C; // its block, 0: the log is empty
constexpr uint32_t kSbErrno           = 0x20;
constexpr uint32_t kSbFeatureCompat   = 0x24; // from here on version 2 only
constexpr uint32_t kSbFeatureIncompat = 0x28;
constexpr uint32_t kSbFeatureRoCompat = 0x2C;
constexpr uint32_t kSbUuid            = 0x30; // 16 bytes
constexpr uint32_t kSbChecksumType    = 0x50; // 8 bit
constexpr uint32_t kSbNumFcBlocks     = 0x54;
constexpr uint32_t kSbHead            = 0x58; // where the log goes on, if it is empty
constexpr uint32_t kSbChecksum        = 0xFC;
constexpr uint32_t kSbSize            = 1024;
constexpr uint32_t kUuidLen           = 16;

constexpr uint32_t kCompatChecksum      = 0x01u; // version 1: CRC32 of a transaction in its commit block
constexpr uint32_t kIncompatRevoke      = 0x01u;
constexpr uint32_t kIncompat64Bit       = 0x02u;
constexpr uint32_t kIncompatAsyncCommit = 0x04u;
constexpr uint32_t kIncompatCsumV2      = 0x08u;
constexpr uint32_t kIncompatCsumV3      = 0x10u;
constexpr uint32_t kIncompatFastCommit  = 0x20u;

constexpr uint8_t kCsumCrc32  = 1;
constexpr uint8_t kCsumCrc32c = 4;

// Descriptor block: tags up to the end of the block, less a checksum with version 2 and 3
constexpr uint32_t kTagBlock      = 0;
constexpr uint32_t kTagCsum16     = 4;  // 16 bit, version 2
constexpr uint32_t kTagFlags      = 6;  // 16 bit; version 3 has 32 bits from 4 on
constexpr uint32_t kTagBlockHigh  = 8;  // with kIncompat64Bit
constexpr uint32_t kTagCsum32     = 12; // version 3
constexpr uint32_t kBlockTail     = 4;  // checksum at the end of descriptor and revoke blocks

constexpr uint32_t kFlagEscape   = 1; // the copy began with the magic number, which is zero in the log
constexpr uint32_t kFlagSameUuid = 2; // no UUID follows
constexpr uint32_t kFlagLastTag  = 8;

// Version 2 grew by the 16 bits of a checksum that has its place in the tag anyway.
constexpr uint32_t tag_bytes(uint32_t incompat) {
    if (incompat & kIncompatCsumV3) return 16u;
    return 8u + (incompat & kIncompatCsumV2 ? 2u : 0u) + (incompat & kIncompat64Bit ? 4u : 0u);
}

// Revoke block: a header, then block numbers of 4 bytes, or 8 with kIncompat64Bit
constexpr uint32_t kRevokeCount   = 12; // bytes in use, with the header
constexpr uint32_t kRevokeHdrSize = 16;

// Commit block
constexpr uint32_t kCommitCsumType = 12; // 8 bit
constexpr uint32_t kCommitCsumSize = 13; // 8 bit
constexpr uint32_t kCommitCsum     = 16;
constexpr uint32_t kCommitSec      = 48; // 64 bit
constexpr uint32_t kCommitHdrSize  = 64;

// Fast commits of ext4, behind the log: little-endian tags of 16 bit type and length
constexpr uint32_t kFcDefaultBlocks = 256;
constexpr uint32_t kFcTagSize       = 4;
constexpr uint16_t kFcAddRange      = 1; // ino (4) + ext4_extent (12)
constexpr uint16_t kFcDelRange      = 2; // ino (4) + lblk (4) + len (4)
constexpr uint16_t kFcCreat         = 3; // parent_ino (4) + ino (4) + name
constexpr uint16_t kFcLink          = 4; // parent_ino (4) + ino (4) + name
constexpr uint16_t kFcUnlink        = 5; // parent_ino (4) + ino (4) + name
constexpr uint16_t kFcInode         = 6; // ino (4) + raw inode bytes
constexpr uint16_t kFcPad           = 7; // padding bytes
constexpr uint16_t kFcTail          = 8; // sequence (4) + CRC32C (4)
constexpr uint16_t kFcHead          = 9; // features (4) + sequence (4)

} // namespace jbd2
