// On-disk format of btrfs, for btrfs-srv, mkfs.btrfs and fsck.btrfs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"

namespace btrfs {

using abi::rd_le16;
using abi::rd_le32;
using abi::rd_le64;
using abi::wr_le16;
using abi::wr_le32;
using abi::wr_le64;

constexpr uint64_t kSuperblockOffset     = 0x10000ULL;
constexpr uint64_t kSuperblocks[]        = {kSuperblockOffset, 0x4000000ULL, 0x4000000000ULL};
constexpr uint64_t kSuperblockReserve    = 0x10000ULL; // from each of them, never allocated
constexpr size_t   kSuperblockSize       = 4096u;
constexpr uint64_t kSuperMagic           = 0x4D5F53665248425FULL; // "_BHRfS_M"
constexpr size_t   kSysChunkArrayOff     = 0x32Bu;
constexpr size_t   kSysChunkArrayMax     = 2048u;

constexpr size_t   kCsumSize             = 32u;
constexpr size_t   kHeaderSize           = 101u;
constexpr size_t   kKeySize              = 17u;
constexpr size_t   kKeyPtrSize           = 33u;
constexpr size_t   kItemSize             = 25u;
constexpr size_t   kChunkHeaderSize      = 48u;
constexpr size_t   kStripeSize           = 32u;
constexpr size_t   kDirItemHeaderSize    = 30u;
constexpr size_t   kInodeItemSize        = 160u;
constexpr size_t   kInodeRefHeaderSize   = 10u;
constexpr size_t   kRootItemMinSize      = 0xEFu;
constexpr size_t   kRootItemV2Size       = 0xF7u; // with generation_v2
constexpr size_t   kRootItemSize         = 439u;
constexpr size_t   kRootRefHeaderSize    = 18u;
constexpr size_t   kInodeExtrefHeaderSize = 18u;
constexpr size_t   kExtentInlineOffset   = 21u;
constexpr size_t   kExtentRegSize        = 53u;
constexpr size_t   kExtentItemHeaderSize = 24u;
constexpr size_t   kBlockGroupItemSize   = 24u;
constexpr uint32_t kMaxTreeLevel         = 8u;

constexpr uint8_t  kKeyInodeItem         = 1u;
constexpr uint8_t  kKeyInodeRef          = 12u;
constexpr uint8_t  kKeyInodeExtref       = 13u;
constexpr uint8_t  kKeyXattrItem         = 24u;
constexpr uint8_t  kKeyOrphanItem        = 48u;
constexpr uint8_t  kKeyDirLogIndex       = 72u;
constexpr uint8_t  kKeyDirItem           = 84u;
constexpr uint8_t  kKeyDirIndex          = 96u;
constexpr uint8_t  kKeyExtentData        = 108u;
constexpr uint8_t  kKeyExtentCsum        = 128u;
constexpr uint8_t  kKeyRootItem          = 132u;
constexpr uint8_t  kKeyRootBackref       = 144u;
constexpr uint8_t  kKeyRootRef           = 156u;
constexpr uint8_t  kKeyExtentItem        = 168u;
constexpr uint8_t  kKeyMetadataItem      = 169u;
constexpr uint8_t  kKeyTreeBlockRef      = 176u;
constexpr uint8_t  kKeyExtentDataRef     = 178u;
constexpr uint8_t  kKeySharedBlockRef    = 182u;
constexpr uint8_t  kKeySharedDataRef     = 184u;
constexpr uint8_t  kKeyBlockGroupItem    = 192u;
constexpr uint8_t  kKeyFreeSpaceInfo     = 198u;
constexpr uint8_t  kKeyFreeSpaceExtent   = 199u;
constexpr uint8_t  kKeyFreeSpaceBitmap   = 200u;
constexpr uint8_t  kKeyDevExtent         = 204u;
constexpr uint8_t  kKeyDevItem           = 216u;
constexpr uint8_t  kKeyChunkItem         = 228u;
constexpr uint8_t  kKeyUuidSubvol        = 251u;

constexpr uint64_t kRootTreeObjectId     = 1ULL;
constexpr uint64_t kExtentTreeObjectId   = 2ULL;
constexpr uint64_t kChunkTreeObjectId    = 3ULL;
constexpr uint64_t kDevTreeObjectId      = 4ULL;
constexpr uint64_t kFsTreeObjectId       = 5ULL;
constexpr uint64_t kCsumTreeObjectId     = 7ULL;
constexpr uint64_t kRootDirObjectId      = 6ULL; // in the root tree, with the name of the default subvolume
constexpr uint64_t kUuidTreeObjectId     = 9ULL;
constexpr uint64_t kFreeSpaceTreeObjectId = 10ULL;
constexpr uint64_t kBlockGroupTreeObjectId = 11ULL;
constexpr uint64_t kDevItemsObjectId     = 1ULL;
constexpr uint64_t kChunkObjectId        = 256ULL;
constexpr uint64_t kOrphanObjectId       = 0xFFFFFFFFFFFFFFFBULL; // -5ULL
constexpr uint64_t kExtentCsumObjectId   = 0xFFFFFFFFFFFFFFF6ULL; // -10ULL
constexpr uint64_t kTreeLogObjectId      = 0xFFFFFFFFFFFFFFFAULL; // -6ULL
constexpr uint64_t kFirstFreeObjectId    = 256ULL;
constexpr uint64_t kDataRelocObjectId    = 0xFFFFFFFFFFFFFFF7ULL; // -9ULL
constexpr uint64_t kTreeRelocObjectId    = 0xFFFFFFFFFFFFFFF8ULL; // -8ULL
constexpr uint64_t kLastFreeObjectId     = 0xFFFFFFFFFFFFFF00ULL; // -256ULL

constexpr uint64_t kBgData               = 1ULL << 0;
constexpr uint64_t kBgSystem             = 1ULL << 1;
constexpr uint64_t kBgMetadata           = 1ULL << 2;
constexpr uint64_t kBgRaid0              = 1ULL << 3;
constexpr uint64_t kBgRaid1              = 1ULL << 4;
constexpr uint64_t kBgDup                = 1ULL << 5;
constexpr uint64_t kBgRaid10             = 1ULL << 6;
constexpr uint64_t kBgRaid5              = 1ULL << 7;
constexpr uint64_t kBgRaid6              = 1ULL << 8;

constexpr uint64_t kHeaderFlagWritten    = 1ULL << 0;
constexpr uint64_t kHeaderFlagReloc      = 1ULL << 1;
constexpr uint64_t kHeaderBackrefRev1    = 1ULL << 56;
constexpr uint64_t kExtentFlagData       = 1ULL << 0;
constexpr uint64_t kExtentFlagTreeBlock  = 1ULL << 1;
constexpr uint64_t kExtentFlagFullBackref = 1ULL << 8;

constexpr uint64_t kCompatRoFreeSpaceTree  = 1ULL << 0;
constexpr uint64_t kCompatRoFreeSpaceValid = 1ULL << 1;
constexpr uint64_t kCompatRoBlockGroupTree = 1ULL << 3;
constexpr uint64_t kIncompatMixedBackref = 1ULL << 0;
constexpr uint64_t kIncompatMixedGroups  = 1ULL << 2;
constexpr uint64_t kIncompatCompressLzo  = 1ULL << 3;
constexpr uint64_t kIncompatCompressZstd = 1ULL << 4;
constexpr uint64_t kIncompatBigMetadata  = 1ULL << 5; // nodes larger than a page of x86
constexpr uint64_t kIncompatExtendedIref = 1ULL << 6;
constexpr uint64_t kIncompatSkinnyMetadata = 1ULL << 8;
constexpr uint64_t kIncompatNoHoles        = 1ULL << 9;
constexpr uint64_t kInodeNoDataSum         = 1ULL << 0;
constexpr uint64_t kInodeNoDataCow         = 1ULL << 1;
constexpr uint64_t kInodeNoCompress        = 1ULL << 3;
constexpr uint64_t kInodeCompress          = 1ULL << 11;
constexpr uint64_t kSubvolReadOnly         = 1ULL << 0;

constexpr uint16_t kCsumTypeCrc32c       = 0u;
constexpr uint16_t kCsumTypeXxh64        = 1u;
constexpr uint16_t kCsumTypeSha256       = 2u;
constexpr uint16_t kCsumTypeBlake2       = 3u;

constexpr uint8_t  kExtentInline         = 0u;
constexpr uint8_t  kExtentReg            = 1u;
constexpr uint8_t  kExtentPrealloc       = 2u;

constexpr uint8_t  kCompressionNone      = 0u;
constexpr uint8_t  kCompressionZlib      = 1u;
constexpr uint8_t  kCompressionLzo       = 2u;
constexpr uint8_t  kCompressionZstd      = 3u;
constexpr uint32_t kMostCompressed       = 128u << 10; // bytes of a file in one compressed extent

constexpr uint8_t  kFtRegFile            = 1u;
constexpr uint8_t  kFtDir                = 2u;
constexpr uint8_t  kFtChrdev             = 3u;
constexpr uint8_t  kFtBlkdev             = 4u;
constexpr uint8_t  kFtFifo               = 5u;
constexpr uint8_t  kFtSock               = 6u;
constexpr uint8_t  kFtSymlink            = 7u;
constexpr uint8_t  kFtXattr              = 8u;

inline uint8_t mode_to_ft(uint32_t mode) {
    constexpr uint8_t kTypes[16] = {
        0u, kFtFifo, kFtChrdev, 0u, kFtDir, 0u, kFtBlkdev, 0u,
        kFtRegFile, 0u, kFtSymlink, 0u, kFtSock, 0u, 0u, 0u,
    };
    return kTypes[(mode >> 12) & 15u];
}

constexpr size_t   kSuperDevItem         = 0xC9u;
constexpr size_t   kDevItemSize          = 98u;
constexpr size_t   kDevExtentSize        = 48u;
constexpr size_t   kFreeBitmapSize       = 256u;
constexpr uint32_t kFreeSpaceBitmaps     = 1u << 0; // flag of a FREE_SPACE_INFO item
constexpr uint32_t kStripeLen            = 65536u;
constexpr uint64_t kChunkUnit            = 1ULL << 20; // block groups are multiples of this, behind the first one of the device
constexpr size_t   kUuidSize          = 16u;
constexpr size_t   kRootItemUuid      = 0xF7u;
constexpr size_t   kRootItemParent    = 0x107u;
constexpr size_t   kRootItemReceived  = 0x117u;
constexpr uint8_t  kKeyUuidReceived   = 252u;
constexpr uint64_t kInodeRootItemInit = 1ULL << 31;

// Superblock
constexpr size_t   kSuperFsid            = 0x20u;
constexpr size_t   kSuperBytenr          = 0x30u;
constexpr size_t   kSuperMagicAt         = 0x40u;
constexpr size_t   kSuperGeneration      = 0x48u;
constexpr size_t   kSuperRoot            = 0x50u;
constexpr size_t   kSuperChunkRoot       = 0x58u;
constexpr size_t   kSuperLogRoot         = 0x60u;
constexpr size_t   kSuperTotalBytes      = 0x70u;
constexpr size_t   kSuperBytesUsed       = 0x78u;
constexpr size_t   kSuperRootDir         = 0x80u;
constexpr size_t   kSuperDevices         = 0x88u;
constexpr size_t   kSuperSectorSize      = 0x90u;
constexpr size_t   kSuperNodeSize        = 0x94u;
constexpr size_t   kSuperLeafSize        = 0x98u; // as the size of nodes
constexpr size_t   kSuperStripeSize      = 0x9Cu;
constexpr size_t   kSuperSysArraySize    = 0xA0u;
constexpr size_t   kSuperChunkGeneration = 0xA4u;
constexpr size_t   kSuperCompatRo        = 0xB4u;
constexpr size_t   kSuperIncompat        = 0xBCu;
constexpr size_t   kSuperCsumType        = 0xC4u;
constexpr size_t   kSuperRootLevel       = 0xC6u;
constexpr size_t   kSuperChunkLevel      = 0xC7u;
constexpr size_t   kSuperLogLevel        = 0xC8u;
constexpr size_t   kSuperLabel           = 0x12Bu;
constexpr size_t   kSuperLabelSize       = 0x100u;
constexpr size_t   kSuperCacheGeneration = 0x22Bu;
constexpr size_t   kSuperUuidGeneration  = 0x233u;

// Header of a node, also after its checksum
constexpr size_t   kNodeFsid             = 0x20u;
constexpr size_t   kNodeBytenr           = 0x30u;
constexpr size_t   kNodeFlags            = 0x38u;
constexpr size_t   kNodeChunkUuid        = 0x40u;
constexpr size_t   kNodeGeneration       = 0x50u;
constexpr size_t   kNodeOwner            = 0x58u;
constexpr size_t   kNodeCount            = 0x60u;
constexpr size_t   kNodeLevel            = 0x64u;

// Root item, behind its inode item
constexpr size_t   kRootGeneration       = 0xA0u;
constexpr size_t   kRootDirid            = 0xA8u;
constexpr size_t   kRootBytenr           = 0xB0u;
constexpr size_t   kRootBytesUsed        = 0xC0u;
constexpr size_t   kRootLastSnapshot     = 0xC8u;
constexpr size_t   kRootFlags            = 0xD0u;
constexpr size_t   kRootRefs             = 0xD8u;
constexpr size_t   kRootDropProgress     = 0xDCu;
constexpr size_t   kRootDropLevel        = 0xEDu;
constexpr size_t   kRootLevel            = 0xEEu;
constexpr size_t   kRootGenerationV2     = 0xEFu;
constexpr size_t   kRootChangeTransid    = 0x127u;
constexpr size_t   kRootMadeTransid      = 0x12Fu;
constexpr size_t   kRootSentTransid      = 0x137u;
constexpr size_t   kRootChangeTime       = 0x147u;
constexpr size_t   kRootMadeTime         = 0x153u;
constexpr size_t   kRootSentTime         = 0x15Fu;

// Extent of a file; an inline one has its data from kExtentDiskBytenr on.
constexpr size_t   kExtentRamBytes       = 0x08u;
constexpr size_t   kExtentCompression    = 0x10u;
constexpr size_t   kExtentType           = 0x14u;
constexpr size_t   kExtentDiskBytenr     = 0x15u;
constexpr size_t   kExtentDiskBytes      = 0x1Du;
constexpr size_t   kExtentOffset         = 0x25u;
constexpr size_t   kExtentBytes          = 0x2Du;

// Inode item
constexpr size_t   kInodeGeneration      = 0x00u;
constexpr size_t   kInodeTransid         = 0x08u;
constexpr size_t   kInodeSize            = 0x10u;
constexpr size_t   kInodeBytes           = 0x18u;
constexpr size_t   kInodeLinks           = 0x28u;
constexpr size_t   kInodeUid             = 0x2Cu;
constexpr size_t   kInodeGid             = 0x30u;
constexpr size_t   kInodeMode            = 0x34u;
constexpr size_t   kInodeFlags           = 0x40u;
constexpr size_t   kInodeSequence        = 0x48u;
constexpr size_t   kInodeCtime           = 0x7Cu; // each with nanoseconds behind
constexpr size_t   kInodeMtime           = 0x88u;
constexpr size_t   kInodeOtime           = 0x94u;

// Item of the extent tree
constexpr size_t   kExtentItemRefs       = 0x00u;
constexpr size_t   kExtentItemGeneration = 0x08u;
constexpr size_t   kExtentItemFlags      = 0x10u;

// Entry of a directory, behind the key of what it leads to
constexpr size_t   kDirTransid           = 0x11u;
constexpr size_t   kDirDataLen           = 0x19u;
constexpr size_t   kDirNameLen           = 0x1Bu;
constexpr size_t   kDirType              = 0x1Du;

constexpr size_t   kBlockGroupUsed       = 0x00u;
constexpr size_t   kBlockGroupChunkObject = 0x08u;
constexpr size_t   kBlockGroupFlags      = 0x10u;

// Chunk, with stripes behind it; device and its extents
constexpr size_t   kChunkLength          = 0x00u;
constexpr size_t   kChunkOwner           = 0x08u;
constexpr size_t   kChunkStripeLen       = 0x10u;
constexpr size_t   kChunkType            = 0x18u;
constexpr size_t   kChunkIoAlign         = 0x20u;
constexpr size_t   kChunkIoWidth         = 0x24u;
constexpr size_t   kChunkSectorSize      = 0x28u;
constexpr size_t   kChunkStripes         = 0x2Cu;
constexpr size_t   kChunkSubStripes      = 0x2Eu;
constexpr size_t   kStripeDevid          = 0x00u;
constexpr size_t   kStripeOffset         = 0x08u;
constexpr size_t   kStripeDevUuid        = 0x10u;
constexpr size_t   kDevItemTotalBytes    = 0x08u;
constexpr size_t   kDevItemBytesUsed     = 0x10u;
constexpr size_t   kDevItemIoAlign       = 0x18u;
constexpr size_t   kDevItemIoWidth       = 0x1Cu;
constexpr size_t   kDevItemSectorSize    = 0x20u;
constexpr size_t   kDevItemUuid          = 0x42u;
constexpr size_t   kDevItemFsid          = 0x52u;
constexpr size_t   kDevExtentChunkTree   = 0x00u;
constexpr size_t   kDevExtentChunkObject = 0x08u;
constexpr size_t   kDevExtentChunk       = 0x10u;
constexpr size_t   kDevExtentLength      = 0x18u;
constexpr size_t   kDevExtentChunkUuid   = 0x20u;

struct BtrfsKey {
    uint64_t objectid;
    uint8_t  type;
    uint64_t offset;
};

inline int cmp_key(const BtrfsKey& a, const BtrfsKey& b) {
    if (a.objectid != b.objectid) return (a.objectid < b.objectid) ? -1 : 1;
    if (a.type != b.type) return (a.type < b.type) ? -1 : 1;
    if (a.offset != b.offset) return (a.offset < b.offset) ? -1 : 1;
    return 0;
}

inline BtrfsKey read_key(const uint8_t* p) {
    return BtrfsKey{rd_le64(p), p[8], rd_le64(p + 9)};
}

inline void write_key(uint8_t* p, const BtrfsKey& k) {
    wr_le64(p, k.objectid);
    p[8] = k.type;
    wr_le64(p + 9, k.offset);
}

inline void encode_default_subvol_dir_item(uint8_t raw[kDirItemHeaderSize + 7u], uint64_t subvol_id) {
    __builtin_memset(raw, 0, kDirItemHeaderSize + 7u);
    write_key(raw, BtrfsKey{subvol_id, kKeyRootItem, ~0ULL});
    wr_le16(raw + kDirNameLen, 7u);
    raw[kDirType] = kFtDir;
    __builtin_memcpy(raw + kDirItemHeaderSize, "default", 7u);
}

} // namespace btrfs
