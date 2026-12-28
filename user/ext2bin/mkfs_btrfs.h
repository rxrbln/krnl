// mkfs.btrfs core: an empty file system, made with the trees and transactions of btrfs-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/volume_io.h"
#include "fs/btrfs-srv/btrfs.h"
#include "fs/volume.h"

namespace btrfs {

struct MakeParams {
    uint64_t bytes = 0;
    uint32_t nodesize = 16384;
    uint32_t sectorsize = 4096;
    uint16_t csum_type = kCsumTypeCrc32c;
    uint16_t metadata_copies = 2;
    uint16_t data_copies = 1;
    bool     free_space_tree = true;
    bool     block_group_tree = true;
    const char* label = "";
    uint64_t now = 0;
    bool (*random)(void* ctx, uint8_t* out, size_t len) = nullptr;
};

struct Maker {
    const usr::VolumeIo& io;
    const MakeParams&    p;
    BtrfsFs              fs{};
    uint64_t             lengths[3]{}; // of the block groups for the chunk tree, the other trees and data

    static bool write_phys(void* ctx, uint64_t off, const uint8_t* in, size_t len) { return static_cast<Maker*>(ctx)->io.put(off, in, len); }
    static bool read_phys(void* ctx, uint64_t off, uint8_t* out, size_t len) { return static_cast<Maker*>(ctx)->io.get(off, out, len); }
    static uint64_t now_sec(void* ctx) { return static_cast<Maker*>(ctx)->p.now; }

    const char* plan() {
        constexpr uint64_t kMiB = 1ULL << 20;
        const auto between = [](uint64_t v, uint64_t lo, uint64_t hi) { return v < lo ? lo : v > hi ? hi : v; };
        const auto is_power = [](uint32_t v) { return (v & (v - 1u)) == 0; };
        if (!is_power(p.sectorsize) || p.sectorsize < 4096u || p.sectorsize > 65536u) return "invalid sector size";
        if (!is_power(p.nodesize) || p.nodesize < p.sectorsize || p.nodesize > 65536u) return "invalid node size";
        if (p.block_group_tree && !p.free_space_tree) return "a block group tree needs a free space tree";
        fs.total_bytes = p.bytes & ~uint64_t{p.sectorsize - 1u};
        lengths[0] = fs.total_bytes < 256u * kMiB ? 4u * kMiB : 8u * kMiB;
        lengths[1] = between(fs.total_bytes / 16u, 8u * kMiB, 256u * kMiB) & ~(kMiB - 1u);
        lengths[2] = 8u * kMiB; // there are more when they are needed
        const uint64_t need = kChunkUnit + (lengths[0] + lengths[1]) * p.metadata_copies + lengths[2] * p.data_copies;
        return fs.total_bytes < need ? "too small" : nullptr;
    }

    bool add_tree(TreeRoot& tree, uint64_t id, uint64_t dirid, const uint8_t* uuid = nullptr) {
        uint8_t raw[kRootItemSize]{};
        tree.objectid = id;
        fs.init_root_item(raw, dirid);
        if (uuid) __builtin_memcpy(raw + kRootItemUuid, uuid, kUuidSize);
        return fs.start_tree(tree) && fs.change_item(fs.root_tree, BtrfsKey{id, kKeyRootItem, 0}, raw, sizeof(raw));
    }

    bool add_root_dir(TreeRoot& tree, uint64_t ino) {
        uint8_t raw[kInodeItemSize]{};
        wr_le64(raw + kInodeGeneration, fs.generation);
        wr_le64(raw + kInodeTransid, fs.generation);
        wr_le32(raw + kInodeLinks, 1u);
        wr_le32(raw + kInodeMode, 0040755u);
        wr_le64(raw + kInodeCtime, p.now);
        wr_le64(raw + kInodeMtime, p.now);
        wr_le64(raw + kInodeOtime, p.now);
        return fs.change_item(tree, BtrfsKey{ino, kKeyInodeItem, 0}, raw, sizeof(raw)) && fs.add_inode_ref(tree, ino, ino, "..", 2, 0);
    }

    // The top level as the subvolume to mount
    bool add_default() {
        uint8_t raw[kDirItemHeaderSize + 7u];
        encode_default_subvol_dir_item(raw, kFsTreeObjectId);
        return add_root_dir(fs.root_tree, kRootDirObjectId) &&
               fs.change_item(fs.root_tree, BtrfsKey{kRootDirObjectId, kKeyDirItem, btrfs_name_hash("default", 7)}, raw, sizeof(raw));
    }

    bool init_super() {
        uint8_t* const sb = fs.sb_raw;
        uint8_t* const dev = sb + kSuperDevItem;
        if (!p.random(io.ctx, fs.fsid, 16) || !p.random(io.ctx, fs.chunk_tree_uuid, 16) || !p.random(io.ctx, dev + kDevItemUuid, 16)) return false;
        volume::set_uuid_v4(fs.fsid), volume::set_uuid_v4(fs.chunk_tree_uuid), volume::set_uuid_v4(dev + kDevItemUuid);
        fs.incompat_flags = kIncompatMixedBackref | kIncompatExtendedIref | kIncompatSkinnyMetadata | kIncompatNoHoles | (p.nodesize > 4096u ? kIncompatBigMetadata : 0u);
        fs.compat_ro_flags = (p.free_space_tree ? kCompatRoFreeSpaceTree | kCompatRoFreeSpaceValid : 0u) | (p.block_group_tree ? kCompatRoBlockGroupTree : 0u);
        __builtin_memcpy(sb + kSuperFsid, fs.fsid, 16);
        wr_le64(sb + kSuperMagicAt, kSuperMagic);
        wr_le64(sb + kSuperTotalBytes, fs.total_bytes);
        wr_le64(sb + kSuperRootDir, kRootDirObjectId);
        wr_le64(sb + kSuperDevices, 1u);
        wr_le32(sb + kSuperSectorSize, p.sectorsize);
        wr_le32(sb + kSuperNodeSize, p.nodesize);
        wr_le32(sb + kSuperLeafSize, p.nodesize);
        wr_le32(sb + kSuperStripeSize, p.sectorsize);
        wr_le64(sb + kSuperCompatRo, fs.compat_ro_flags);
        wr_le64(sb + kSuperIncompat, fs.incompat_flags);
        wr_le16(sb + kSuperCsumType, p.csum_type);
        for (size_t i = 0; i + 1u < kSuperLabelSize && p.label[i]; ++i) sb[kSuperLabel + i] = static_cast<uint8_t>(p.label[i]);
        wr_le64(sb + kSuperCacheGeneration, p.free_space_tree ? 0u : ~0ULL);
        wr_le64(sb + kSuperUuidGeneration, fs.generation);
        wr_le64(dev, 1u); // its id
        wr_le64(dev + kDevItemTotalBytes, fs.total_bytes);
        wr_le32(dev + kDevItemIoAlign, p.sectorsize);
        wr_le32(dev + kDevItemIoWidth, p.sectorsize);
        wr_le32(dev + kDevItemSectorSize, p.sectorsize);
        __builtin_memcpy(dev + kDevItemFsid, fs.fsid, 16);
        return true;
    }

    const char* write() {
        constexpr const char* kNoMemory = "not enough memory";
        constexpr const char* kError = "write error";
        fs.io.ctx = this;
        fs.io.read_phys = read_phys;
        fs.io.write_phys = write_phys;
        fs.io.now_sec = now_sec;
        fs.nodesize = p.nodesize;
        fs.sectorsize = p.sectorsize;
        fs.csum_type = p.csum_type;
        fs.skinny_metadata = true;
        fs.generation = 1;
        fs.read_only = false;
        uint8_t uuid[kUuidSize];
        if (!init_super() || !p.random(io.ctx, uuid, sizeof(uuid))) return "no random numbers";
        volume::set_uuid_v4(uuid);
        if (!fs.init_cache() || !fs.level_buf.resize(kMaxTreeLevel * p.nodesize) || !fs.path_buf.resize(kMaxTreeLevel * p.nodesize) || !fs.node_buf.resize(p.nodesize)) return kNoMemory;
        if (!io.zero(0, kChunkUnit)) return kError; // with the marks of other file systems

        // The trees need chunks before there are items for them.
        const uint64_t types[3] = {kBgSystem, kBgMetadata, kBgData};
        usr::Vec<uint64_t> places[3];
        usr::Vec<uint8_t> chunk;
        uint64_t logical[3], next = kChunkUnit, at = kChunkUnit;
        for (int i = 0; i < 3; ++i) {
            const uint16_t copies = i < 2 ? p.metadata_copies : p.data_copies;
            for (uint16_t n = 0; n < copies; ++n, at += lengths[i]) (void)places[i].push(at);
            logical[i] = next;
            next += lengths[i];
            const uint64_t flags = types[i] | (copies > 1u ? kBgDup : 0u);
            if (!fs.encode_chunk(chunk, lengths[i], flags, places[i]) || !fs.add_chunk(logical[i], chunk.data(), chunk.size())) return kNoMemory;
        }
        const BtrfsKey system_key{kChunkObjectId, kKeyChunkItem, logical[0]};
        (void)fs.encode_chunk(chunk, lengths[0], fs.chunks[0].type, places[0]);
        write_key(fs.sb_raw + kSysChunkArrayOff, system_key);
        __builtin_memcpy(fs.sb_raw + kSysChunkArrayOff + kKeySize, chunk.data(), chunk.size());
        wr_le32(fs.sb_raw + kSuperSysArraySize, static_cast<uint32_t>(kKeySize + chunk.size()));
        if (!fs.reserve_superblocks()) return kNoMemory;

        fs.root_tree.objectid = kRootTreeObjectId;
        fs.chunk_tree.objectid = kChunkTreeObjectId;
        TreeRoot top{}, reloc{};
        if (!fs.start_tree(fs.root_tree) || !fs.start_tree(fs.chunk_tree) || !add_tree(fs.extent_root, kExtentTreeObjectId, 0) ||
            !add_tree(fs.dev_root, kDevTreeObjectId, 0) || !add_tree(top, kFsTreeObjectId, kFirstFreeObjectId, uuid) || !fs.subvols.push(top) ||
            !add_tree(fs.csum_root, kCsumTreeObjectId, 0) || !add_tree(fs.uuid_root, kUuidTreeObjectId, 0) || !add_tree(reloc, kDataRelocObjectId, kFirstFreeObjectId) ||
            (p.free_space_tree && !add_tree(fs.free_space_root, kFreeSpaceTreeObjectId, 0)) ||
            (p.block_group_tree && !add_tree(fs.block_group_root, kBlockGroupTreeObjectId, 0))) return kError;
        if (!fs.change_item(fs.chunk_tree, BtrfsKey{kDevItemsObjectId, kKeyDevItem, 1u}, fs.sb_raw + kSuperDevItem, kDevItemSize)) return kError;
        for (int i = 0; i < 3; ++i) {
            if (!fs.put_block_group(logical[i], lengths[i], fs.chunks[static_cast<size_t>(i)].type, places[i])) return kError;
        }
        if (!add_default() || !add_root_dir(fs.top(), kFirstFreeObjectId) || !fs.change_uuid(uuid, kKeyUuidSubvol, kFsTreeObjectId, true) ||
            !add_root_dir(reloc, kFirstFreeObjectId) || !fs.write_root_item(reloc)) return kError;
        return fs.commit_transaction() ? nullptr : kError;
    }
};

} // namespace btrfs
