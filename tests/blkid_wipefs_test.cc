// Host unit test for shared uuid, part, blkid, volume, and signature wiping helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "fs/blkid.h"
#include "fs/part.h"
#include "fs/uuid.h"
#include "fs/volume.h"
#include "user/ext2bin/mkfs_ext2.h"
#include "user/ext2bin/mkfs_fat.h"
#include "user/ext2bin/mkfs_exfat.h"
#include "user/ext2bin/mkfs_btrfs.h"
#include "user/ext2bin/mkfs_reiserfs.h"

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void  free(void* p) { std::free(p); }
} // namespace usr

namespace {

#define CHECK(cond)                                                                       \
    do {                                                                                  \
        if (!(cond)) {                                                                    \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
            std::exit(1);                                                                 \
        }                                                                                 \
    } while (0)

struct MemImg {
    std::vector<uint8_t> data;
    explicit MemImg(size_t bytes) : data(bytes, 0u) {}

    bool read(uint64_t off, void* dst, size_t len) const {
        if (off > data.size() || len > data.size() - off) return false;
        std::memcpy(dst, data.data() + off, len);
        return true;
    }
    bool write(uint64_t off, const void* src, size_t len) {
        if (off > data.size() || len > data.size() - off) return false;
        std::memcpy(data.data() + off, src, len);
        return true;
    }
    usr::VolumeIo io() {
        return usr::VolumeIo{
            this,
            [](void* c, uint64_t o, void* b, size_t n) { return static_cast<MemImg*>(c)->read(o, b, n); },
            [](void* c, uint64_t o, const void* b, size_t n) { return static_cast<MemImg*>(c)->write(o, b, n); },
            nullptr,
        };
    }
    std::vector<blkid::Signature> probe_all() const {
        std::vector<blkid::Signature> out;
        const size_t head = data.size() < blkid::kProbeBytes ? data.size() : blkid::kProbeBytes;
        blkid::probe_head(data.data(), head, [&](const blkid::Signature& s) { out.push_back(s); });
        blkid::probe_backups(data.size(), 512u,
                             [&](uint64_t o, uint8_t* b, size_t n) { return read(o, b, n); },
                             [&](const blkid::Signature& s) { out.push_back(s); });
        return out;
    }
    void wipe(const blkid::Signature& s) {
        CHECK(s.magic_off + s.magic_len <= data.size());
        std::memset(data.data() + s.magic_off, 0, s.magic_len);
    }
};

void test_uuid_helpers() {
    uint8_t u[16]{};
    CHECK(uuid::is_zero(u));
    for (size_t i = 0; i < 16u; ++i) u[i] = static_cast<uint8_t>(0x10u + i);
    uuid::set_v4(u);
    CHECK((u[6] & 0xF0u) == 0x40u);
    CHECK((u[8] & 0xC0u) == 0x80u);
    char txt[uuid::kTextSize]{};
    uuid::format(u, txt);
    uint8_t roundtrip[16]{};
    CHECK(uuid::parse(txt, roundtrip));
    CHECK(std::memcmp(u, roundtrip, 16u) == 0);

    // Mixed-endian GPT GUID round-trip
    uint8_t g[16]{};
    CHECK(uuid::parse_guid("01234567-89ab-cdef-0123-456789abcdef", g));
    CHECK(abi::rd_le32(g + 0) == 0x01234567u);
    CHECK(abi::rd_le16(g + 4) == 0x89ABu);
    CHECK(abi::rd_le16(g + 6) == 0xCDEFu);
    char gtxt[uuid::kTextSize]{};
    uuid::format_guid(g, gtxt);
    CHECK(std::strcmp(gtxt, "01234567-89ab-cdef-0123-456789abcdef") == 0);

    char mbr_id[12]{};
    uuid::format_mbr_partuuid(0x12345678u, 5u, mbr_id);
    CHECK(std::strcmp(mbr_id, "12345678-05") == 0);

    char ser[10]{};
    uuid::format_serial(0xDEADBEEFu, ser);
    CHECK(std::strcmp(ser, "DEAD-BEEF") == 0);
    std::printf("[PASS] uuid/guid/serial helpers\n");
}

void test_fs_and_part_probe_and_wipe() {
    // 1. ext2
    {
        MemImg img(4u << 20);
        mkext2::Params p{};
        p.dev_bytes = img.data.size();
        p.block_size = 1024u;
        p.label = "my-ext2";
        p.now = 1767225600u;
        for (size_t i = 0; i < 16u; ++i) p.uuid[i] = static_cast<uint8_t>(i + 1u);
        mkext2::Layout l{};
        CHECK(mkext2::plan(p, l) == mkext2::Err::kOk);
        CHECK(mkext2::format(p, l, img.io()) == mkext2::Err::kOk);
        auto sigs = img.probe_all();
        CHECK(sigs.size() == 1u);
        CHECK(std::strcmp(sigs[0].type, "ext2") == 0);
        CHECK(std::strcmp(sigs[0].label, "my-ext2") == 0);
        CHECK(sigs[0].uuid[0] != '\0');
        CHECK(volume::content(img.data.data()) != nullptr);
        img.wipe(sigs[0]);
        CHECK(img.probe_all().empty());
        CHECK(volume::content(img.data.data()) == nullptr);
    }

    // 2. FAT32 + stale Btrfs coexistence (multi-signature detection + complete wipe)
    {
        MemImg img(70u << 20);
        btrfs::MakeParams bp{};
        bp.bytes = img.data.size();
        bp.label = "old-btrfs";
        bp.now = 1767225600u;
        bp.random = [](void*, uint8_t* o, size_t n) {
            for (size_t i = 0; i < n; ++i) o[i] = static_cast<uint8_t>(0x31u + i * 7u);
            return true;
        };
        const usr::VolumeIo vio = img.io();
        auto* bm = new btrfs::Maker{vio, bp};
        CHECK(bm->plan() == nullptr);
        CHECK(bm->write() == nullptr);
        delete bm;

        // 2a. Btrfs primary + 64 MiB backup superblock, then FAT32 on top (FAT table overwrites 64 KiB,
        //     but the 64 MiB Btrfs backup superblock survives until wiped!).
        fat::MakeParams fp{};
        fp.bytes = img.data.size();
        fp.bits = 32u;
        fp.serial = 0xCAFEBABEu;
        CHECK(fat::make_label("NEWFAT", fp.label));
        fp.has_label = true;
        fat::Maker fm{vio, fp};
        CHECK(fm.plan() == nullptr);
        CHECK(fm.write() == nullptr);

        auto sigs = img.probe_all();
        bool saw_vfat = false, saw_btrfs_bak = false;
        for (const auto& s : sigs) {
            if (std::strcmp(s.type, "vfat") == 0) {
                saw_vfat = true;
                CHECK(std::strcmp(s.uuid, "CAFE-BABE") == 0);
                CHECK(std::strcmp(s.label, "NEWFAT") == 0);
            }
            if (std::strcmp(s.type, "btrfs") == 0 && s.is_backup) {
                saw_btrfs_bak = true;
            }
        }
        CHECK(saw_vfat && saw_btrfs_bak);
        for (const auto& s : sigs) img.wipe(s);
        CHECK(img.probe_all().empty());

        // 2b. Btrfs (primary 64 KiB + backup 64 MiB) + LUKS header at 0 + swap header at 4086
        //     -> all four signatures coexist and are detected & wiped cleanly!
        auto* bm2 = new btrfs::Maker{vio, bp};
        CHECK(bm2->plan() == nullptr);
        CHECK(bm2->write() == nullptr);
        delete bm2;
        std::memcpy(img.data.data(), "LUKS\xBA\xBE", 6u);
        std::memcpy(img.data.data() + blkid::kSwapMagicOff, "SWAPSPACE2", 10u);
        auto sigs2 = img.probe_all();
        bool saw_luks = false, saw_swap = false, saw_btrfs_pri = false, saw_btrfs_bak2 = false;
        for (const auto& s : sigs2) {
            if (std::strcmp(s.type, "crypto_LUKS") == 0) saw_luks = true;
            if (std::strcmp(s.type, "swap") == 0) saw_swap = true;
            if (std::strcmp(s.type, "btrfs") == 0 && !s.is_backup) saw_btrfs_pri = true;
            if (std::strcmp(s.type, "btrfs") == 0 && s.is_backup) saw_btrfs_bak2 = true;
        }
        CHECK(saw_luks && saw_swap && saw_btrfs_pri && saw_btrfs_bak2);
        for (const auto& s : sigs2) img.wipe(s);
        CHECK(img.probe_all().empty());
    }

    // 3. exFAT (primary + backup boot sector)
    {
        MemImg img(4u << 20);
        exfat::MakeParams ep{};
        ep.bytes = img.data.size();
        ep.serial = 0x11223344u;
        const usr::VolumeIo vio = img.io();
        exfat::Maker em{vio, ep};
        CHECK(em.plan() == nullptr);
        CHECK(em.write() == nullptr);
        auto sigs = img.probe_all();
        CHECK(sigs.size() == 2u);
        CHECK(std::strcmp(sigs[0].type, "exfat") == 0 && !sigs[0].is_backup);
        CHECK(std::strcmp(sigs[0].uuid, "1122-3344") == 0);
        CHECK(std::strcmp(sigs[1].type, "exfat") == 0 && sigs[1].is_backup);
        for (const auto& s : sigs) img.wipe(s);
        CHECK(img.probe_all().empty());
    }

    // 4. ReiserFS v3.6
    {
        MemImg img(4u << 20);
        reiserfs::MakeParams rp{};
        rp.bytes = img.data.size();
        rp.label = "rfs-vol";
        rp.now = 1767225600u;
        CHECK(reiserfs::make_volume(img.io(), rp) == nullptr);
        auto sigs = img.probe_all();
        CHECK(sigs.size() == 1u);
        CHECK(std::strcmp(sigs[0].type, "reiserfs") == 0);
        CHECK(std::strcmp(sigs[0].label, "rfs-vol") == 0);
        CHECK(sigs[0].uuid[0] != '\0');
        img.wipe(sigs[0]);
        CHECK(img.probe_all().empty());
    }

    // 5. Swap header + GPT primary & backup + protective MBR
    {
        MemImg img(1u << 20);
        // Synthetic GPT primary + backup + PMBR
        img.data[part::kMbrTableOff + part::kMbrEntTypeOff] = part::kMbrTypeGpt;
        abi::wr_le32(img.data.data() + part::kMbrTableOff + part::kMbrEntLbaOff, 1u);
        abi::wr_le32(img.data.data() + part::kMbrTableOff + part::kMbrEntCountOff, 2047u);
        abi::wr_le16(img.data.data() + part::kMbrSigOff, part::kMbrSig);
        std::memcpy(img.data.data() + 512u, part::kGptMagic, 8u);
        uint8_t dguid[16]{};
        CHECK(uuid::parse_guid("aaaaaaaa-bbbb-4ccc-8ddd-eeeeeeeeeeee", dguid));
        std::memcpy(img.data.data() + 512u + part::kGptDiskGuidOff, dguid, 16u);
        std::memcpy(img.data.data() + img.data.size() - 512u, part::kGptMagic, 8u);
        std::memcpy(img.data.data() + img.data.size() - 512u + part::kGptDiskGuidOff, dguid, 16u);
        // Plus Linux swap header at 4086
        std::memcpy(img.data.data() + blkid::kSwapMagicOff, "SWAPSPACE2", 10u);
        std::memcpy(img.data.data() + blkid::kSwapLabelOff, "myswap", 6u);

        CHECK(part::is_protective_mbr(img.data.data()));
        CHECK(volume::has_swap_header(img.data.data()));
        CHECK(volume::swap_refusal(img.data.data()) == nullptr);
        CHECK(volume::partition_table(img.data.data()) != nullptr);

        auto sigs = img.probe_all();
        bool saw_gpt = false, saw_gpt_bak = false, saw_dos = false, saw_swap = false;
        for (const auto& s : sigs) {
            if (std::strcmp(s.type, "gpt") == 0 && !s.is_backup) {
                saw_gpt = true;
                CHECK(std::strcmp(s.uuid, "aaaaaaaa-bbbb-4ccc-8ddd-eeeeeeeeeeee") == 0);
            }
            if (std::strcmp(s.type, "gpt") == 0 && s.is_backup) saw_gpt_bak = true;
            if (std::strcmp(s.type, "dos") == 0) saw_dos = true;
            if (std::strcmp(s.type, "swap") == 0) {
                saw_swap = true;
                CHECK(std::strcmp(s.label, "myswap") == 0);
            }
        }
        CHECK(saw_gpt && saw_gpt_bak && saw_dos && saw_swap);
        for (const auto& s : sigs) img.wipe(s);
        CHECK(img.probe_all().empty());
        CHECK(!volume::has_swap_header(img.data.data()));
        CHECK(volume::partition_table(img.data.data()) == nullptr);
    }
    std::printf("[PASS] blkid multi-signature probing and wiping (ext2, vfat, btrfs+backup, exfat+backup, reiserfs, gpt+backup, dos, swap)\n");
}

} // namespace

int main() {
    test_uuid_helpers();
    test_fs_and_part_probe_and_wipe();
    std::printf("ALL BLKID/PART/UUID/WIPEFS TESTS PASSED\n");
    return 0;
}
