// vrtl: Android boot.img (v0-v4) and APK (ZIP + Deflate + AXML AndroidManifest) parser
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string>
#include <vector>

namespace vrtl {

struct AndroidBootImg {
    uint32_t header_version = 0;
    uint32_t page_size = 0;
    uint32_t os_version = 0;
    const uint8_t* kernel = nullptr;
    size_t kernel_size = 0;
    const uint8_t* ramdisk = nullptr;
    size_t ramdisk_size = 0;
    std::string cmdline;
};

// Parses an Android boot image ("ANDROID!", header versions 0..4).
// Returned pointers alias `data`. Returns false if invalid or truncated.
bool parse_android_boot_img(const uint8_t* data, size_t size, AndroidBootImg& out);

struct ApkInfo {
    std::string package;
    std::string version_name;
    uint32_t version_code = 0;
    uint32_t min_sdk = 0;
    uint32_t target_sdk = 0;
    std::string launch_activity; // e.g. "com.example.app/.MainActivity"
    std::vector<std::string> abis;
    bool has_dex = false;
    bool has_x86_64 = false;
    bool has_x86 = false;
    bool has_arm64 = false;
    bool has_armeabi = false;
    uint32_t entry_count = 0;
};

// Parses an APK buffer (ZIP + AndroidManifest.xml AXML).
bool inspect_apk(const uint8_t* data, size_t size, ApkInfo& out, std::string* err = nullptr);
// Reads an APK file from disk and inspects it.
bool inspect_apk_file(const char* path, ApkInfo& out, std::string* err = nullptr);
// RFC 1951 raw DEFLATE decompressor (stored, fixed Huffman, dynamic Huffman).
bool inflate_raw(const uint8_t* src, size_t src_len, std::vector<uint8_t>& dst, size_t max_out = 16u << 20);

} // namespace vrtl
