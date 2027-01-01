// ext2/ext4 on-disk format: superblock, group descriptor, inode, dirent and extent layout
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "abi/endian.h"

// Byte offsets into little-endian on-disk structures, accessed with abi::rd_le*/wr_le* so the
// layout is independent of host endianness and alignment.
namespace ext2 {

constexpr uint16_t kMagic          = 0xEF53u;
constexpr uint32_t kSuperOffset    = 1024u; // byte offset of the primary superblock
constexpr uint32_t kSuperSize      = 1024u;
constexpr uint32_t kMinBlockLog    = 10u;   // block size = 1024 << s_log_block_size
constexpr uint32_t kMinBlockSize   = 1024u;
constexpr uint32_t kMaxBlockSize   = 65536u;

constexpr uint32_t kGoodOldRev     = 0u;
constexpr uint32_t kDynamicRev     = 1u;
constexpr uint32_t kGoodOldFirstIno = 11u;
constexpr uint16_t kGoodOldInodeSize = 128u;

// Reserved inode numbers
constexpr uint32_t kBadBlocksIno   = 1u;
constexpr uint32_t kRootIno        = 2u;
constexpr uint32_t kResizeIno      = 7u;
constexpr uint32_t kJournalIno     = 8u;

constexpr uint16_t kStateValid     = 1u;
constexpr uint16_t kStateError     = 2u;
constexpr uint16_t kErrorsContinue = 1u;
constexpr uint32_t kOsLinux        = 0u;

// Superblock
constexpr uint32_t kSbInodesCount      = 0;
constexpr uint32_t kSbBlocksCount      = 4;
constexpr uint32_t kSbRBlocksCount     = 8;
constexpr uint32_t kSbFreeBlocksCount  = 12;
constexpr uint32_t kSbFreeInodesCount  = 16;
constexpr uint32_t kSbFirstDataBlock   = 20;
constexpr uint32_t kSbLogBlockSize     = 24;
constexpr uint32_t kSbLogFragSize      = 28;
constexpr uint32_t kSbBlocksPerGroup   = 32;
constexpr uint32_t kSbFragsPerGroup    = 36;
constexpr uint32_t kSbInodesPerGroup   = 40;
constexpr uint32_t kSbMtime            = 44;
constexpr uint32_t kSbWtime            = 48;
constexpr uint32_t kSbMntCount         = 52;  // 16 bit
constexpr uint32_t kSbMaxMntCount      = 54;  // 16 bit
constexpr uint32_t kSbMagic            = 56;  // 16 bit
constexpr uint32_t kSbState            = 58;  // 16 bit
constexpr uint32_t kSbErrors           = 60;  // 16 bit
constexpr uint32_t kSbMinorRevLevel    = 62;  // 16 bit
constexpr uint32_t kSbLastCheck        = 64;
constexpr uint32_t kSbCheckInterval    = 68;
constexpr uint32_t kSbCreatorOs        = 72;
constexpr uint32_t kSbRevLevel         = 76;
constexpr uint32_t kSbDefResUid        = 80;  // 16 bit
constexpr uint32_t kSbDefResGid        = 82;  // 16 bit
constexpr uint32_t kSbFirstIno         = 84;
constexpr uint32_t kSbInodeSize        = 88;  // 16 bit
constexpr uint32_t kSbBlockGroupNr     = 90;  // 16 bit
constexpr uint32_t kSbFeatureCompat    = 92;
constexpr uint32_t kSbFeatureIncompat  = 96;
constexpr uint32_t kSbFeatureRoCompat  = 100;
constexpr uint32_t kSbUuid             = 104; // 16 bytes
constexpr uint32_t kSbVolumeName       = 120; // 16 bytes
constexpr uint32_t kSbLastMounted      = 136; // 64 bytes
constexpr uint32_t kSbAlgoBitmap       = 200;
constexpr uint32_t kSbPreallocBlocks   = 204; // 8 bit
constexpr uint32_t kSbPreallocDirBlocks = 205; // 8 bit
constexpr uint32_t kSbReservedGdtBlocks = 206; // 16 bit
constexpr uint32_t kSbJournalUuid      = 208; // 16 bytes
constexpr uint32_t kSbJournalInum      = 224;
constexpr uint32_t kSbJournalDev       = 228;
constexpr uint32_t kSbLastOrphan       = 232;
constexpr uint32_t kSbHashSeed         = 236; // 16 bytes
constexpr uint32_t kSbDefHashVersion   = 252; // 8 bit
constexpr uint32_t kSbDescSize         = 254; // 16 bit, with kIncompat64Bit
constexpr uint32_t kSbDefaultMountOpts = 256;
constexpr uint32_t kSbFirstMetaBg      = 260;
constexpr uint32_t kSbMkfsTime         = 264;
constexpr uint32_t kSbBlocksCountHi    = 336; // with kIncompat64Bit
constexpr uint32_t kSbRBlocksCountHi   = 340; // with kIncompat64Bit
constexpr uint32_t kSbFreeBlocksCountHi = 344; // with kIncompat64Bit
constexpr uint32_t kSbMinExtraIsize    = 348; // 16 bit
constexpr uint32_t kSbWantExtraIsize   = 350; // 16 bit
constexpr uint32_t kSbFlags            = 352;
constexpr uint32_t kSbBackupBgs        = 588; // 2 groups, with kCompatSparseSuper2
constexpr uint32_t kSbChecksumSeed     = 624; // 32 bit, with kIncompatCsumSeed
constexpr uint32_t kSbOrphanFileInum   = 640; // with kCompatOrphanFile
constexpr uint32_t kSbChecksum         = 1020; // 32 bit, with kRoCompatMetadataCsum

constexpr uint32_t kUuidLen        = 16;
constexpr uint32_t kVolumeNameLen  = 16;

// Feature flags
constexpr uint32_t kCompatDirPrealloc  = 0x0001u;
constexpr uint32_t kCompatImagicInodes = 0x0002u;
constexpr uint32_t kCompatHasJournal   = 0x0004u;
constexpr uint32_t kCompatExtAttr      = 0x0008u;
constexpr uint32_t kCompatResizeInode  = 0x0010u;
constexpr uint32_t kCompatDirIndex     = 0x0020u;
constexpr uint32_t kCompatSparseSuper2 = 0x0200u;
constexpr uint32_t kCompatOrphanFile   = 0x1000u;

constexpr uint32_t kIncompatCompression = 0x0001u;
constexpr uint32_t kIncompatFiletype    = 0x0002u;
constexpr uint32_t kIncompatRecover     = 0x0004u;
constexpr uint32_t kIncompatJournalDev  = 0x0008u;
constexpr uint32_t kIncompatMetaBg      = 0x0010u;
constexpr uint32_t kIncompatExtents     = 0x0040u;
constexpr uint32_t kIncompat64Bit       = 0x0080u;
constexpr uint32_t kIncompatFlexBg      = 0x0200u;
constexpr uint32_t kIncompatCsumSeed    = 0x2000u;
constexpr uint32_t kIncompatInlineData  = 0x8000u;

constexpr uint32_t kRoCompatSparseSuper = 0x0001u;
constexpr uint32_t kRoCompatLargeFile   = 0x0002u;
constexpr uint32_t kRoCompatBtreeDir    = 0x0004u;
constexpr uint32_t kRoCompatHugeFile    = 0x0008u;
constexpr uint32_t kRoCompatGdtCsum     = 0x0010u;
constexpr uint32_t kRoCompatDirNlink    = 0x0020u;
constexpr uint32_t kRoCompatExtraIsize  = 0x0040u;
constexpr uint32_t kRoCompatMetadataCsum = 0x0400u;
constexpr uint32_t kRoCompatOrphanPresent = 0x10000u; // the orphan file has entries

// Group descriptor
constexpr uint32_t kDescSize          = 32u;
constexpr uint32_t kDescSize64        = 64u;
constexpr uint32_t kGdBlockBitmap       = 0;
constexpr uint32_t kGdInodeBitmap       = 4;
constexpr uint32_t kGdInodeTable        = 8;
constexpr uint32_t kGdFreeBlocksCount   = 12; // 16 bit
constexpr uint32_t kGdFreeInodesCount   = 14; // 16 bit
constexpr uint32_t kGdUsedDirsCount     = 16; // 16 bit
constexpr uint32_t kGdFlags             = 18; // 16 bit
constexpr uint32_t kGdBlockBitmapCsumLo = 24; // 16 bit
constexpr uint32_t kGdInodeBitmapCsumLo = 26; // 16 bit
constexpr uint32_t kGdItableUnusedLo    = 28; // 16 bit
constexpr uint32_t kGdChecksum          = 30; // 16 bit
constexpr uint32_t kGdBlockBitmapHi     = 32; // 32 bit (64-bit desc)
constexpr uint32_t kGdInodeBitmapHi     = 36; // 32 bit (64-bit desc)
constexpr uint32_t kGdInodeTableHi      = 40; // 32 bit (64-bit desc)
constexpr uint32_t kGdFreeBlocksCountHi = 44; // 16 bit (64-bit desc)
constexpr uint32_t kGdFreeInodesCountHi = 46; // 16 bit (64-bit desc)
constexpr uint32_t kGdUsedDirsCountHi   = 48; // 16 bit (64-bit desc)
constexpr uint32_t kGdBlockBitmapCsumHi = 56; // 16 bit (64-bit desc)
constexpr uint32_t kGdInodeBitmapCsumHi = 58; // 16 bit (64-bit desc)
constexpr uint32_t kGdItableUnusedHi    = 60; // 16 bit (64-bit desc)

constexpr uint16_t kBgInodeUninit       = 0x0001u;
constexpr uint16_t kBgBlockUninit       = 0x0002u;
constexpr uint16_t kBgInodeZeroed       = 0x0004u;

// Inode
constexpr uint32_t kInoMode        = 0;   // 16 bit
constexpr uint32_t kInoUid         = 2;   // 16 bit
constexpr uint32_t kInoSize        = 4;
constexpr uint32_t kInoAtime       = 8;
constexpr uint32_t kInoCtime       = 12;
constexpr uint32_t kInoMtime       = 16;
constexpr uint32_t kInoDtime       = 20;
constexpr uint32_t kInoGid         = 24;  // 16 bit
constexpr uint32_t kInoUidHigh     = 120; // upper 16 bits
constexpr uint32_t kInoGidHigh     = 122;
constexpr uint32_t kInoLinksCount  = 26;  // 16 bit
constexpr uint32_t kInoBlocks      = 28;  // 512-byte sectors
constexpr uint32_t kInoFlags       = 32;
constexpr uint32_t kInoBlock       = 40;  // kNBlocks x 32 bit block pointers, or extent root
constexpr uint32_t kInoGeneration  = 100;
constexpr uint32_t kInoFileAcl     = 104;
constexpr uint32_t kInoSizeHigh    = 108;
constexpr uint32_t kInoBlocksHi    = 116; // 16 bit (osd2.linux2.l_i_blocks_high)
constexpr uint32_t kInoFileAclHi   = 118; // 16 bit (osd2.linux2.l_i_file_acl_high)
constexpr uint32_t kInoChecksumLo  = 124; // 16 bit
constexpr uint32_t kInoExtraIsize  = 128; // 16 bit, inodes larger than 128 bytes
constexpr uint32_t kInoChecksumHi  = 130; // 16 bit, with kRoCompatMetadataCsum
constexpr uint32_t kInoCtimeExtra  = 132; // 32 bit: bits [1:0] epoch, [31:2] nsec
constexpr uint32_t kInoMtimeExtra  = 136; // 32 bit
constexpr uint32_t kInoAtimeExtra  = 140; // 32 bit
constexpr uint32_t kInoCrtime      = 144; // 32 bit
constexpr uint32_t kInoCrtimeExtra = 148; // 32 bit

constexpr uint32_t kNDirBlocks   = 12u;
constexpr uint32_t kIndBlock     = 12u;
constexpr uint32_t kDIndBlock    = 13u;
constexpr uint32_t kTIndBlock    = 14u;
constexpr uint32_t kNBlocks      = 15u;
constexpr uint32_t kFastSymlinkMax = kNBlocks * 4u; // inline target bytes in i_block

constexpr uint32_t kIndexFl      = 0x00001000u;
constexpr uint32_t kHugeFileFl   = 0x00040000u;
constexpr uint32_t kExtentsFl    = 0x00080000u;
constexpr uint32_t kInlineDataFl = 0x10000000u;

// i_mode file types
constexpr uint16_t kSIfmt  = 0xF000u;
constexpr uint16_t kSIfsock = 0xC000u;
constexpr uint16_t kSIflnk = 0xA000u;
constexpr uint16_t kSIfreg = 0x8000u;
constexpr uint16_t kLinkMax = 32000u; // names of one file, as Linux
constexpr uint16_t kSIfblk = 0x6000u;
constexpr uint16_t kSIfdir = 0x4000u;
constexpr uint16_t kSIfchr = 0x2000u;
constexpr uint16_t kSIfifo = 0x1000u;

// Directory entry
constexpr uint32_t kDeInode     = 0;
constexpr uint32_t kDeRecLen    = 4; // 16 bit
constexpr uint32_t kDeNameLen   = 6; // 8 bit with kIncompatFiletype
constexpr uint32_t kDeFileType  = 7; // 8 bit
constexpr uint32_t kDeName      = 8;
constexpr uint32_t kNameLen   = 255u;

constexpr uint8_t kFtUnknown  = 0;
constexpr uint8_t kFtRegFile  = 1;
constexpr uint8_t kFtDir      = 2;
constexpr uint8_t kFtChrDev   = 3;
constexpr uint8_t kFtBlkDev   = 4;
constexpr uint8_t kFtFifo     = 5;
constexpr uint8_t kFtSock     = 6;
constexpr uint8_t kFtSymlink  = 7;
constexpr uint8_t kFtDirCsum  = 0xDEu;

constexpr uint32_t dirent_rec_len(uint32_t name_len) { return (kDeName + name_len + 3u) & ~3u; }

// Extent tree (ext4): a 12-byte header followed by 12-byte extent or index entries
constexpr uint16_t kExtMagic       = 0xF30Au;
constexpr uint32_t kExtHdrMagic      = 0;  // 16 bit
constexpr uint32_t kExtHdrEntries    = 2;  // 16 bit
constexpr uint32_t kExtHdrMax        = 4;  // 16 bit
constexpr uint32_t kExtHdrDepth      = 6;  // 16 bit
constexpr uint32_t kExtHdrGeneration = 8;
constexpr uint32_t kExtHdrSize       = 12;
constexpr uint32_t kExtEntrySize     = 12;
constexpr uint32_t kExtBlock         = 0;  // ee_block / ei_block
constexpr uint32_t kExtLen           = 4;  // 16 bit ee_len
constexpr uint32_t kExtStartHi       = 6;  // 16 bit ee_start_hi
constexpr uint32_t kExtStartLo       = 8;  // ee_start_lo
constexpr uint32_t kExtIdxLeafLo     = 4;  // ei_leaf_lo
constexpr uint32_t kExtIdxLeafHi     = 8;  // 16 bit ei_leaf_hi
constexpr uint32_t kExtIdxUnused     = 10; // 16 bit
constexpr uint16_t kExtInitMaxLen  = 32768u; // larger ee_len marks an uninitialized extent

// Block of the orphan file: inode numbers up to a tail of magic and checksum
constexpr uint32_t kOrphanMagic      = 0x0B10CA04u;
constexpr uint32_t kOrphanTail       = 8;

// HTree directory index (EXT4_INDEX_FL)
constexpr uint8_t  kDxHashLegacy         = 0u;
constexpr uint8_t  kDxHashHalfMd4        = 1u;
constexpr uint8_t  kDxHashTea            = 2u;
constexpr uint8_t  kDxHashLegacyUnsigned = 3u;
constexpr uint8_t  kDxHashHalfMd4Unsigned = 4u;
constexpr uint8_t  kDxHashTeaUnsigned    = 5u;
constexpr uint32_t kDxRootInfoOff        = 24u;
constexpr uint32_t kDxRootInfoLen        = 8u;
constexpr uint32_t kDxRootEntriesOff     = 32u;
constexpr uint32_t kDxNodeEntriesOff     = 8u;
constexpr uint32_t kDxEntrySize          = 8u;
constexpr uint32_t kDxTailSize           = 8u; // dt_reserved (4) + dt_checksum (4)

// Extended attributes (inline in inode tail and external i_file_acl block)
constexpr uint32_t kXattrMagic           = 0xEA020000u;
constexpr uint32_t kXattrHdrMagic        = 0u;
constexpr uint32_t kXattrHdrRefcount     = 4u;
constexpr uint32_t kXattrHdrBlocks       = 8u;
constexpr uint32_t kXattrHdrHash         = 12u;
constexpr uint32_t kXattrHdrChecksum     = 16u;
constexpr uint32_t kXattrHdrSize         = 32u;
constexpr uint32_t kXattrEntNameLen      = 0u;
constexpr uint32_t kXattrEntNameIdx      = 1u;
constexpr uint32_t kXattrEntValOffs      = 2u;
constexpr uint32_t kXattrEntValInum      = 4u;
constexpr uint32_t kXattrEntValSize      = 8u;
constexpr uint32_t kXattrEntHash         = 12u;
constexpr uint32_t kXattrEntName         = 16u;
constexpr uint8_t  kXattrIdxUser         = 1u;
constexpr uint8_t  kXattrIdxPosixAclAcc  = 2u;
constexpr uint8_t  kXattrIdxPosixAclDef  = 3u;
constexpr uint8_t  kXattrIdxTrusted      = 4u;
constexpr uint8_t  kXattrIdxSecurity     = 6u;
constexpr uint8_t  kXattrIdxSystem       = 7u;

// Encode/decode ext4 extra 32-bit timestamp field (bits [1:0] = high epoch bits, bits [31:2] = nsec)
constexpr uint32_t encode_extra_time(int64_t sec, uint32_t nsec) {
    const uint32_t epoch = static_cast<uint32_t>((static_cast<uint64_t>(sec - static_cast<int32_t>(sec)) >> 32) & 3u);
    return ((nsec < 1000000000u ? nsec : 999999999u) << 2) | epoch;
}
constexpr int64_t decode_extra_sec(uint32_t lo, uint32_t extra) {
    return static_cast<int64_t>(static_cast<int32_t>(lo)) + (static_cast<int64_t>(extra & 3u) << 32);
}
constexpr uint32_t decode_extra_nsec(uint32_t extra) {
    const uint32_t ns = extra >> 2;
    return ns < 1000000000u ? ns : 0u;
}

// With sparse_super only groups 0, 1 and powers of 3, 5 and 7 hold superblock and descriptor backups.
constexpr bool group_has_super(uint32_t group, bool sparse_super) {
    if (!sparse_super || group <= 1u) return true;
    if ((group & 1u) == 0) return false;
    for (uint32_t base = 3u; base <= 7u; base += 2u) {
        uint32_t g = group;
        while (g % base == 0) g /= base;
        if (g == 1u) return true;
    }
    return false;
}

// Encode one directory entry at `dst + off` and return `off + rec_len`.
inline uint32_t write_dirent(uint8_t* dst, uint32_t off, uint32_t ino, uint32_t rec_len,
                             uint8_t file_type, const char* name, uint8_t name_len) {
    abi::wr_le32(dst + off + kDeInode, ino);
    abi::wr_le16(dst + off + kDeRecLen, static_cast<uint16_t>(rec_len));
    dst[off + kDeNameLen] = name_len;
    dst[off + kDeFileType] = file_type;
    for (uint8_t i = 0; i < name_len; ++i) dst[off + kDeName + i] = static_cast<uint8_t>(name[i]);
    return off + rec_len;
}

inline uint32_t write_dirent(uint8_t* dst, uint32_t off, uint32_t ino, uint32_t rec_len,
                             uint8_t file_type, const char* name) {
    uint8_t n = 0;
    while (name[n] && n < 255u) ++n;
    return write_dirent(dst, off, ino, rec_len, file_type, name, n);
}

} // namespace ext2
