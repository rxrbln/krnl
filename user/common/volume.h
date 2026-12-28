// Finds the volume that root= or mount names: a device path, UUID=, PARTUUID= or LABEL=
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/read_all.h"
#include "abi/endian.h"
#include "fs/btrfs.h"
#include "fs/ext2.h"
#include "fs/reiserfs.h"

namespace usr {

constexpr size_t kDevicePath = 32;

namespace volume {

inline bool same(const char* a, const char* b, size_t n, bool any_case) {
    for (size_t i = 0; i < n; ++i) {
        const auto low = [&](char c) { return any_case && c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : c; };
        if (low(a[i]) != low(b[i])) return false;
    }
    return true;
}

// The value of " key=" in a line that ends at end.
inline bool field_is(const char* line, const char* end, const char* key, const char* want) {
    const size_t k = cstr_len(key), w = cstr_len(want);
    for (const char* p = line; p + k + w <= end; ++p)
        if (same(p, key, k, false) && same(p + k, want, w, true) && (p + k + w == end || p[k + w] == ' ')) return true;
    return false;
}

// Whether /proc/mounts has a service at that path.
inline bool served(const char* mounts, const char* at) {
    const size_t n = cstr_len(at);
    for (const char* p = mounts; *p;) {
        while (*p && *p != ' ' && *p != '\n') ++p;
        if (*p == ' ' && same(p + 1, at, n, false) && p[n + 1] == ' ') return true;
        while (*p && *p++ != '\n') {}
    }
    return false;
}

inline bool uuid_matches(const uint8_t* raw_uuid, const char* want) {
    const size_t n = cstr_len(want);
    char text[36];
    size_t at = 0;
    for (uint32_t i = 0; i < 16u; ++i) {
        if (i == 4u || i == 6u || i == 8u || i == 10u) text[at++] = '-';
        const uint8_t b = raw_uuid[i];
        text[at++] = "0123456789abcdef"[b >> 4], text[at++] = "0123456789abcdef"[b & 15u];
    }
    return n == sizeof(text) && same(text, want, n, true);
}

inline bool label_matches(const uint8_t* raw_label, size_t max_len, const char* want) {
    const size_t n = cstr_len(want);
    const char* name = reinterpret_cast<const char*>(raw_label);
    return n > 0 && n <= max_len && same(name, want, n, false) && (n == max_len || name[n] == 0);
}

// UUID= and LABEL= of ext2, ext3 and ext4 (1024-byte superblock at offset 1024)
inline bool super_matches(const uint8_t* sb, const char* want, bool label) {
    if (abi::rd_le16(sb + ext2::kSbMagic) != ext2::kMagic) return false;
    return label ? label_matches(sb + ext2::kSbVolumeName, 16u, want)
                 : uuid_matches(sb + ext2::kSbUuid, want);
}

// UUID= and LABEL= of btrfs and ReiserFS v3.6 (4096-byte superblock at offset 65536)
inline bool super_matches_64k(const uint8_t* sb, const char* want, bool label) {
    if (abi::rd_le64(sb + btrfs::kSuperMagicAt) == btrfs::kSuperMagic) {
        return label ? label_matches(sb + btrfs::kSuperLabel, btrfs::kSuperLabelSize, want)
                     : uuid_matches(sb + btrfs::kSuperFsid, want);
    }
    if (reiserfs::magic_is_v2(sb)) {
        return label ? label_matches(sb + reiserfs::kSbLabel, 16u, want)
                     : uuid_matches(sb + reiserfs::kSbUuid, want);
    }
    return false;
}

} // namespace volume

// Writes the path of the device; false when there is none now. Two volumes of the same name are refused.
inline bool find_volume(abi::IoRing& ring, const char* spec, char (&path)[kDevicePath]) {
    const auto value = [&](const char* key) {
        const size_t n = cstr_len(key);
        return cstr_len(spec) > n && volume::same(spec, key, n, false) ? spec + n : nullptr;
    };
    const char* const part = value("PARTUUID=");
    const char* const uuid = value("UUID=");
    const char* const label = value("LABEL=");
    if (!part && !uuid && !label) {
        const size_t n = cstr_len(spec);
        if (n >= kDevicePath || !value("/dev/")) return false;
        __builtin_memcpy(path, spec, n + 1u);
        const int32_t fd = p9_open(ring, path, abi::kOpenRead);
        if (fd >= 0) close(ring, fd);
        return fd >= 0;
    }
    Vec<char> names;
    if (!read_all(ring, "/dev", names)) return false;
    SharedPage page(ring);
    uint32_t found = 0;
    const auto look = [&](const char* dev, size_t n) {
        char name[kDevicePath];
        if (n >= sizeof(name)) return;
        __builtin_memcpy(name, dev, n);
        name[n] = 0;
        const int32_t fd = p9_open(ring, name, abi::kOpenRead);
        if (fd < 0) return;
        const char* const want = uuid ? uuid : label;
        const bool is_label = label != nullptr;
        bool ok = page.read(fd, ext2::kSuperOffset, true, 1024) == 1024 &&
                  volume::super_matches(reinterpret_cast<const uint8_t*>(page.data()), want, is_label);
        if (!ok && page.read(fd, btrfs::kSuperblockOffset, true, 4096) == 4096) {
            ok = volume::super_matches_64k(reinterpret_cast<const uint8_t*>(page.data()), want, is_label);
        }
        close(ring, fd);
        if (ok && ++found == 1u) __builtin_memcpy(path, name, n + 1u);
    };
    const auto look_in_list = [&](const char* dev, size_t n) {
        char name[kDevicePath];
        Vec<char> parts;
        if (n >= sizeof(name)) return;
        __builtin_memcpy(name, dev, n);
        name[n] = 0;
        if (!read_all(ring, name, parts)) return;
        for (const char* line = parts.data(); *line;) { // "/dev/blk0p1 lba=.. partuuid=.."
            const char* end = line;
            while (*end && *end != '\n') ++end;
            size_t len = 0;
            while (line + len < end && line[len] != ' ') ++len;
            if (volume::field_is(line, end, " partuuid=", part) && len < kDevicePath && ++found == 1u) {
                __builtin_memcpy(path, line, len);
                path[len] = 0;
            }
            line = *end ? end + 1 : end;
        }
    };
    // A name for each disk/loop, each partition and each "<disk>.parts"
    for (size_t i = 0; i < names.size();) {
        static constexpr char kDisk[] = "blk", kLoop[] = "loop", kParts[] = ".parts";
        const char* const name = names.data() + i;
        const size_t n = cstr_len(name), tail = sizeof(kParts) - 1u;
        i += n + 1u;
        const bool is_blk = n >= sizeof(kDisk) && volume::same(name, kDisk, sizeof(kDisk) - 1u, false);
        const bool is_loop = n >= sizeof(kLoop) && volume::same(name, kLoop, sizeof(kLoop) - 1u, false) &&
                             name[sizeof(kLoop) - 1u] >= '0' && name[sizeof(kLoop) - 1u] <= '9';
        if (!is_blk && !is_loop) continue;
        Vec<char> dev;
        if (!dev.append("/dev/", 5) || !dev.append(name, n)) return false;
        const bool list = n > tail && volume::same(name + n - tail, kParts, tail, false);
        if (part && list) look_in_list(dev.data(), dev.size());
        else if (!part && !list) look(dev.data(), dev.size());
    }
    return found == 1u;
}

} // namespace usr
