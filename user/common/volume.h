// Finds the volume that root= or mount names: a device path, UUID=, PARTUUID= or LABEL=
// Backed by the shared blkid prober (include/fs/blkid.h) so all filesystem servers share one recognizer.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/read_all.h"
#include "fs/blkid.h"
#include "fs/volume.h"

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

inline bool tag_matches(const char* got, const char* want, bool any_case) {
    const size_t n = cstr_len(want);
    return n > 0u && cstr_len(got) == n && same(got, want, n, any_case);
}

// Match UUID= or LABEL= against any filesystem/swap/LUKS signature found in a blkid::kProbeBytes head buffer.
inline bool probe_matches(const uint8_t* head, size_t len, const char* want, bool label) {
    bool matched = false;
    blkid::probe_head(head, len, [&](const blkid::Signature& s) {
        if (matched || s.usage == blkid::Usage::kPartitionTable) return;
        if (label ? tag_matches(s.label, want, false) : tag_matches(s.uuid, want, true)) {
            matched = true;
        }
    });
    return matched;
}

// Compatibility wrappers for direct 1 KiB (ext2) and 64 KiB (btrfs/ReiserFS) superblock buffers.
inline bool super_matches(const uint8_t* sb, const char* want, bool label) {
    uint8_t buf[ext2::kSuperOffset + ext2::kSuperSize]{};
    __builtin_memcpy(buf + ext2::kSuperOffset, sb, ext2::kSuperSize);
    return probe_matches(buf, sizeof(buf), want, label);
}

inline bool super_matches_64k(const uint8_t* sb, const char* want, bool label) {
    Vec<uint8_t> buf;
    if (!buf.resize(blkid::kProbeBytes)) return false;
    __builtin_memset(buf.data(), 0, buf.size());
    __builtin_memcpy(buf.data() + btrfs::kSuperblockOffset, sb, 4096u);
    return probe_matches(buf.data(), buf.size(), want, label);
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
    Vec<uint8_t> probe;
    if (!part && !probe.resize(blkid::kProbeBytes)) return false;
    uint32_t found = 0;
    const auto look = [&](const char* dev, size_t n) {
        char name[kDevicePath];
        if (n >= sizeof(name)) return;
        __builtin_memcpy(name, dev, n);
        name[n] = 0;
        const int32_t fd = p9_open(ring, name, abi::kOpenRead);
        if (fd < 0) return;
        __builtin_memset(probe.data(), 0, probe.size());
        // Read the 4 KiB windows holding primary superblocks (0, 8 KiB, 32 KiB, 64 KiB).
        static constexpr size_t kWindows[] = {0u, 8192u, 32768u, btrfs::kSuperblockOffset};
        for (size_t off : kWindows) {
            const int32_t r = page.read(fd, off, true, 4096u);
            if (r > 0) __builtin_memcpy(probe.data() + off, page.data(), static_cast<size_t>(r));
        }
        close(ring, fd);
        const char* const want = uuid ? uuid : label;
        const bool is_label = label != nullptr;
        if (volume::probe_matches(probe.data(), probe.size(), want, is_label) && ++found == 1u) {
            __builtin_memcpy(path, name, n + 1u);
        }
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
