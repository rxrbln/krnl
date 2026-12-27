// The cores of mkfs.btrfs and fsck.btrfs on images of the host; scripts/test-btrfs-tools.sh runs it
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// usage: btrfs_tools make <image> [option...] | check <image> | data <image> | repair <image> | cut <image> <writes> | damage <image> <seed> space|files|copies|one-copy|all-copies | scrub <image> [check|super]

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

#include "ext2bin/fsck_btrfs.h"
#include "ext2bin/mkfs_btrfs.h"
#include "scrub.h"

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

namespace {

struct Image {
    int  fd;
    long left = -1; // writes until the power fails, if not negative
};

bool read_image(void* c, uint64_t off, void* buf, size_t len) { return pread(static_cast<Image*>(c)->fd, buf, len, static_cast<off_t>(off)) == static_cast<ssize_t>(len); }
bool write_image(void* c, uint64_t off, const void* buf, size_t len) {
    auto& i = *static_cast<Image*>(c);
    if (i.left == 0) return false;
    if (i.left > 0) --i.left;
    return pwrite(i.fd, buf, len, static_cast<off_t>(off)) == static_cast<ssize_t>(len);
}
void print(void*, const char* line, size_t len) { std::printf("%.*s\n", static_cast<int>(len), line); }
bool random_bytes(void*, uint8_t* out, size_t len) {
    static std::mt19937 random(7);
    while (len--) *out++ = static_cast<uint8_t>(random());
    return true;
}

using btrfs::BtrfsKey;
using Bytes = std::vector<uint8_t>;

struct Damage {
    btrfs::Checker& c;
    std::mt19937    random;
    btrfs::BtrfsFs& fs = c.fs;
    uint64_t        super = btrfs::kSuperblocks[random() % 2]; // the other one is left

    void write(uint64_t logical, const uint8_t* node, uint32_t copies = ~0u) {
        const btrfs::ChunkEntry* const chunk = fs.find_chunk(logical);
        for (uint16_t i = 0; i < fs.copies_of(logical); ++i) {
            if ((copies >> i & 1u) != 0 && !c.io.put(fs.stripes[chunk->first_stripe + i].offset + (logical - chunk->logical), node, fs.nodesize)) std::exit(8);
        }
    }

    // A leaf with the change of one item, and valid checksums
    template <class Fn> void edit(uint64_t logical, Fn&& fn) {
        Bytes node(fs.nodesize), out(fs.nodesize);
        std::vector<std::pair<BtrfsKey, Bytes>> items;
        if (!fs.read_node(logical, node.data())) return; // destroyed before
        for (uint32_t i = 0, n = btrfs::rd_le32(&node[btrfs::kNodeCount]); i < n; ++i) {
            const uint8_t* const p = &node[btrfs::kHeaderSize + i * btrfs::kItemSize];
            const uint8_t* const data = node.data() + btrfs::kHeaderSize + btrfs::rd_le32(p + 17);
            items.emplace_back(btrfs::read_key(p), Bytes(data, data + btrfs::rd_le32(p + 21)));
        }
        if (items.size() < 2 || !fn(items)) return;
        std::vector<btrfs::BtrfsFs::LeafItemRef> refs;
        for (auto& [key, data] : items) refs.push_back({key, data.data(), static_cast<uint32_t>(data.size())});
        if (!fs.pack_leaf(out.data(), logical, 0, refs.data(), static_cast<uint32_t>(refs.size()))) return;
        std::memcpy(&out[btrfs::kNodeFlags], &node[btrfs::kNodeFlags], btrfs::kNodeCount - btrfs::kNodeFlags);
        btrfs::stamp_csum(fs.csum_type, out.data(), fs.nodesize);
        write(logical, out.data());
        fs.nodes.invalidate_all();
    }

    void space(const std::vector<btrfs::Checker::Use>& leaves) {
        const auto& leaf = leaves[random() % leaves.size()];
        if (random() % 5 == 0) {
            Bytes junk(fs.nodesize);
            for (uint8_t& b : junk) b = static_cast<uint8_t>(random());
            return write(leaf.start, junk.data());
        }
        edit(leaf.start, [&](auto& items) {
            const size_t i = random() % items.size(); // the first key is in the parent, too
            switch (random() % 4) {
            case 0: return i != 0 && (items.erase(items.begin() + static_cast<long>(i)), true);
            case 1: return !items[i].second.empty() && (items[i].second[random() % items[i].second.size()] ^= static_cast<uint8_t>(1u << random() % 8), true);
            case 2: return i != 0 && i + 1 < items.size() && (++items[i].first.offset, btrfs::cmp_key(items[i].first, items[i + 1].first) < 0);
            default: return !items[i].second.empty() && (items[i].second[0] += static_cast<uint8_t>(1 + random() % 3), true);
            }
        });
    }

    void files(const std::vector<btrfs::Checker::Use>& leaves) {
        for (int tries = 0; tries < 50; ++tries) {
            bool done = false;
            edit(leaves[random() % leaves.size()].start, [&](auto& items) {
                const size_t i = random() % items.size();
                const BtrfsKey k = items[i].first;
                if (k.objectid <= btrfs::kFirstFreeObjectId || k.objectid > btrfs::kLastFreeObjectId) return false;
                if (k.type == btrfs::kKeyInodeItem) {
                    const size_t fields[] = {btrfs::kInodeSize, btrfs::kInodeBytes, btrfs::kInodeLinks};
                    const bool is_dir = (btrfs::rd_le32(&items[i].second[btrfs::kInodeMode]) & 0170000u) == 0040000u;
                    if (random() % 6 == 0 && i != 0) items.erase(items.begin() + static_cast<long>(i));
                    else items[i].second[fields[is_dir ? random() % 3 : 1 + random() % 2]] += static_cast<uint8_t>(1 + random() % 9);
                    return done = true;
                }
                if (i == 0 || (k.type != btrfs::kKeyInodeRef && k.type != btrfs::kKeyInodeExtref && k.type != btrfs::kKeyDirItem && k.type != btrfs::kKeyDirIndex)) return false;
                bool has_subvol = false;
                if (k.type == btrfs::kKeyDirItem || k.type == btrfs::kKeyDirIndex) (void)btrfs::BtrfsFs::each_entry(items[i].second.data(), items[i].second.size(), [&](const uint8_t* e, size_t, const uint8_t*, size_t) { return !(has_subvol = e[8] == btrfs::kKeyRootItem); });
                if (has_subvol) return false;
                if (random() % 3) items.erase(items.begin() + static_cast<long>(i));
                else items[i].second[random() % items[i].second.size()] ^= static_cast<uint8_t>(1u << random() % 7);
                return done = true;
            });
            if (done) return;
        }
    }

    void copies() {
        uint8_t junk[btrfs::kSuperblockSize];
        for (uint8_t& b : junk) b = static_cast<uint8_t>(random());
        if (random() % 3 == 0) {
            if (!c.io.put(super, junk, random() % 2 ? sizeof(junk) : 512)) std::exit(8);
            return;
        }
        const auto& u = c.uses[random() % c.uses.size()];
        Bytes node(fs.nodesize);
        if (!u.is_node || fs.copies_of(u.start) < 2 || !fs.read_node(u.start, node.data())) return;
        node[random() % node.size()] ^= static_cast<uint8_t>(1u << random() % 8);
        write(u.start, node.data(), 1u << random() % 2);
    }

    // Nodes, sectors and a superblock for scrub to find, with a good copy of each or without. Prints how many copies are damaged.
    void for_scrub(bool all) {
        std::set<uint64_t> done;
        size_t damaged = 0;
        for (unsigned n = 1 + random() % 40, tries = 0; done.size() < n && tries < 4000; ++tries) {
            const auto& u = c.uses[random() % c.uses.size()];
            const size_t len = u.is_node ? fs.nodesize : fs.sectorsize;
            const uint64_t at = u.is_node ? u.start : u.start + random() % (u.len / len) * len;
            const uint16_t copies = fs.copies_of(at);
            Bytes good(len);
            if ((all ? u.is_node : copies < 2) || done.count(at) || !fs.read_copy(at, 0, good.data(), len)) continue; // the trees are needed
            const btrfs::ChunkEntry* const chunk = fs.find_chunk(at);
            const unsigned one = random() % copies;
            for (unsigned i = 0; i < copies; ++i) {
                if (!all && i != one) continue;
                Bytes bad = good;
                if (u.is_node && random() % 3 == 0) { // the node that was there before
                    btrfs::wr_le64(&bad[btrfs::kNodeGeneration], btrfs::rd_le64(&bad[btrfs::kNodeGeneration]) - 1);
                    btrfs::stamp_csum(fs.csum_type, bad.data(), len);
                } else {
                    bad[random() % len] ^= static_cast<uint8_t>(1u << random() % 8);
                }
                if (!c.io.put(fs.stripes[chunk->first_stripe + i].offset + (at - chunk->logical), bad.data(), len)) std::exit(8);
                ++damaged;
            }
            done.insert(at);
        }
        if (!all && random() % 3 == 0) {
            const Bytes junk(btrfs::kSuperblockSize, 0x5a);
            if (!c.io.put(btrfs::kSuperblocks[1], junk.data(), junk.size())) std::exit(8); // a mount needs the first one
            ++damaged;
        }
        std::printf("%zu\n", damaged);
    }

    int run(const std::string& kind) {
        if (c.choose_super() || c.found) return 8;
        fs.io.ctx = &c;
        fs.io.read_phys = btrfs::Checker::read_phys;
        if (!fs.probe_and_mount(false) || !c.walk(false)) return 8;
        std::vector<btrfs::Checker::Use> space_leaves, file_leaves;
        uint64_t last = 0;
        c.merge_uses();
        for (const auto& u : c.uses) {
            if (!u.is_node || u.level != 0 || u.start == last) continue;
            last = u.start;
            if (btrfs::Checker::is_space_tree(u.ref.id)) space_leaves.push_back(u);
            else if (btrfs::TreeRoot::is_subvol(u.ref.id) || u.ref.type == btrfs::kKeySharedBlockRef) file_leaves.push_back(u);
        }
        if (kind == "one-copy" || kind == "all-copies") return for_scrub(kind == "all-copies"), 0;
        for (unsigned n = 1 + random() % 4; n > 0; --n) {
            if (kind == "space") space(space_leaves);
            else if (kind == "files") files(file_leaves);
            else copies();
        }
        return 0;
    }
};

// With "super" the first superblock is lost after the mount.
int scrub(Image& image, const std::string& how) {
    static btrfs::BtrfsFs fs;
    fs.io.ctx = &image;
    fs.io.read_phys = [](void* c, uint64_t off, uint8_t* out, size_t len) { return read_image(c, off, out, len); };
    fs.io.write_phys = [](void* c, uint64_t off, const uint8_t* in, size_t len) { return write_image(c, off, in, len); };
    fs.io.log = [](void*, const char* text) { std::fprintf(stderr, "%s\n", text); };
    if (!fs.probe_and_mount(true) || fs.read_only) return 8;
    btrfs::Scrub s{fs};
    const Bytes junk(btrfs::kSuperblockSize, 0x5a);
    if (how == "super" && !write_image(&image, btrfs::kSuperblocks[0], junk.data(), junk.size())) return 8;
    for (s.start(how == "check"); s.running();) s.step();
    const auto& n = s.counts;
    std::printf("%s errors=%llu corrected=%llu correctable=%llu uncorrectable=%llu no_csum=%llu\n", btrfs::Scrub::name_of(s.state),
                static_cast<unsigned long long>(n.read_errors + n.csum_errors + n.verify_errors + n.super_errors), static_cast<unsigned long long>(n.corrected),
                static_cast<unsigned long long>(n.correctable), static_cast<unsigned long long>(n.uncorrectable), static_cast<unsigned long long>(n.no_csum));
    return n.tree_bytes + n.data_bytes == fs.bytes_used ? 0 : 9; // all that is in use
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) return 16;
    const std::string what = argv[1];
    Image image{open(argv[2], O_RDWR)};
    struct stat st;
    if (image.fd < 0 || fstat(image.fd, &st) != 0) return 8;
    const usr::VolumeIo io{&image, read_image, write_image, print};
    if (what == "make") {
        btrfs::MakeParams p;
        p.bytes = static_cast<uint64_t>(st.st_size);
        p.label = "krnl test";
        p.now = 1766534400;
        p.random = random_bytes;
        for (int i = 3; i < argc; ++i) {
            const std::string o = argv[i];
            if (o == "xxhash") p.csum_type = btrfs::kCsumTypeXxh64;
            else if (o == "sha256") p.csum_type = btrfs::kCsumTypeSha256;
            else if (o == "blake2") p.csum_type = btrfs::kCsumTypeBlake2;
            else if (o == "single") p.metadata_copies = 1;
            else if (o == "data-dup") p.data_copies = 2;
            else if (o == "no-groups") p.block_group_tree = false;
            else if (o == "no-free-space") p.block_group_tree = p.free_space_tree = false;
            else p.nodesize = static_cast<uint32_t>(std::atoi(argv[i]));
        }
        const auto m = std::make_unique<btrfs::Maker>(btrfs::Maker{io, p});
        const char* error = m->plan();
        if (!error) error = m->write();
        if (error) return std::printf("%s\n", error), 1;
        return 0;
    }
    if (what == "damage" && argc > 4) {
        const auto c = std::make_unique<btrfs::Checker>(btrfs::Checker{io, false, false, 0});
        return Damage{*c, std::mt19937(static_cast<unsigned>(std::atoi(argv[3])))}.run(argv[4]);
    }
    if (what == "scrub") return scrub(image, argc > 3 ? argv[3] : "");
    if (what == "cut" && argc > 3) image.left = std::atoi(argv[3]);
    const bool repair = what == "repair" || what == "cut";
    return btrfs::check_volume(io, repair, what == "data", 1766534400);
}
