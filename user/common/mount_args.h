// What a file system service is told to mount: "dev=<volume> at=<directory> [rw] [root] [subvol=<path>] [subvolid=<id>]" in its arguments
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/klog.h"
#include "common/volume.h"

namespace usr {

class MountArgs {
public:
    explicit MountArgs(abi::IoRing& ring) {
        if (!read_all(ring, "/proc/args", text_)) return;
        for (char* p = text_.data(); *p;) {
            while (*p == ' ' || *p == '\n') ++p;
            char* const word = p;
            while (*p && *p != ' ' && *p != '\n') ++p;
            if (*p) *p++ = 0;
            if (volume::same(word, "dev=", 4, false)) dev = word + 4;
            else if (volume::same(word, "at=", 3, false)) at = word + 3;
            else if (volume::same(word, "rw", 3, false)) rw = true;
            else if (volume::same(word, "root", 5, false)) root = true;
            else if (volume::same(word, "subvol=", 7, false)) subvol = word + 7;
            else if (volume::same(word, "subvolid=", 9, false)) {
                has_subvolid = true;
                uint64_t v = 0;
                const char* s = word + 9;
                bool ok = *s != '\0';
                for (; *s && ok; ++s) {
                    if (*s < '0' || *s > '9' || v > (UINT64_MAX - static_cast<uint64_t>(*s - '0')) / 10u) ok = false;
                    else v = v * 10u + static_cast<uint64_t>(*s - '0');
                }
                subvolid = ok ? v : 0u;
            }
        }
    }

    // The root may be on a disk that takes a while to appear, such as one on USB. Opened exclusively; < 0 without it.
    int32_t open(abi::IoRing& ring, char (*path_out)[kDevicePath] = nullptr) const {
        constexpr uint32_t kRootWaitMs = 15000, kStepMs = 100;
        if (!dev) return abi::kErrNoEnt;
        char path[kDevicePath];
        for (uint32_t ms = 0; !find_volume(ring, dev, path); ms += kStepMs) {
            if (!root || ms >= kRootWaitMs) {
                KlogLine(ring).s("[mount] ").s(dev).s(": not found, or not unique");
                return abi::kErrNoEnt;
            }
            sleep_ms(ring, kStepMs);
        }
        int32_t fd = p9_open(ring, path, open_flags());
        if (fd == abi::kErrPerm && rw) {
            rw = false;
            fd = p9_open(ring, path, open_flags());
        }
        if (fd < 0) KlogLine(ring).s("[mount] ").s(path).s(": in use");
        if (path_out) __builtin_memcpy(*path_out, path, sizeof(path));
        return fd;
    }
    uint32_t open_flags() const { return abi::kOpenRead | (rw ? abi::kOpenWrite : 0u) | abi::kOpenExclusive; }

    const char* dev = nullptr;
    const char* at = nullptr;
    const char* subvol = nullptr;
    uint64_t subvolid = 0;
    mutable bool rw = false;
    bool root = false, has_subvolid = false;

private:
    Vec<char> text_{};
};

} // namespace usr
