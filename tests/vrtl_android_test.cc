// Host unit tests for vrtl Android boot.img (v0-v4) and APK (ZIP + Deflate + AXML) parsers
// Compile & run on host:
//   clang++ -std=c++20 -Wall -Wextra -Werror -O2 -Iinclude -Iuser -Iuser/vrtl -Iuser/vrtl/x86 \
//     tests/vrtl_android_test.cc user/vrtl/x86/android_pkg.cc -lz -o /tmp/vrtl_android_test && /tmp/vrtl_android_test
// SPDX-License-Identifier: GPL-2.0-only

#include "android_pkg.h"

#include <cstdio>
#include <cstring>
#include <zlib.h>

using namespace vrtl;

static int g_failures = 0;

#define CHECK(cond)                                                                              \
    do {                                                                                         \
        if (!(cond)) {                                                                           \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                 \
            ++g_failures;                                                                        \
        }                                                                                        \
    } while (0)

static void wr32(std::vector<uint8_t>& b, size_t off, uint32_t v) {
    b[off] = static_cast<uint8_t>(v & 0xFFu);
    b[off + 1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    b[off + 2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    b[off + 3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

static void push16(std::vector<uint8_t>& b, uint16_t v) {
    b.push_back(static_cast<uint8_t>(v & 0xFFu));
    b.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
}

static void push32(std::vector<uint8_t>& b, uint32_t v) {
    b.push_back(static_cast<uint8_t>(v & 0xFFu));
    b.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
    b.push_back(static_cast<uint8_t>((v >> 16) & 0xFFu));
    b.push_back(static_cast<uint8_t>((v >> 24) & 0xFFu));
}

static std::vector<uint8_t> build_axml(bool utf8_pool) {
    // String pool entries:
    // 0: "manifest", 1: "package", 2: "com.krnl.demo", 3: "versionName", 4: "2.5.1",
    // 5: "versionCode", 6: "uses-sdk", 7: "minSdkVersion", 8: "targetSdkVersion",
    // 9: "activity", 10: "name", 11: ".MainActivity", 12: "intent-filter",
    // 13: "action", 14: "android.intent.action.MAIN", 15: "category", 16: "android.intent.category.LAUNCHER"
    static const char* const kStrs[] = {
        "manifest", "package", "com.krnl.demo", "versionName", "2.5.1",
        "versionCode", "uses-sdk", "minSdkVersion", "targetSdkVersion",
        "activity", "name", ".MainActivity", "intent-filter",
        "action", "android.intent.action.MAIN", "category", "android.intent.category.LAUNCHER",
    };
    constexpr uint32_t kCount = sizeof(kStrs) / sizeof(kStrs[0]);

    std::vector<uint8_t> sp_data;
    std::vector<uint32_t> sp_offs;
    for (uint32_t i = 0; i < kCount; ++i) {
        sp_offs.push_back(static_cast<uint32_t>(sp_data.size()));
        const size_t n = std::strlen(kStrs[i]);
        if (utf8_pool) {
            sp_data.push_back(static_cast<uint8_t>(n));
            sp_data.push_back(static_cast<uint8_t>(n));
            for (size_t k = 0; k < n; ++k) sp_data.push_back(static_cast<uint8_t>(kStrs[i][k]));
            sp_data.push_back(0);
        } else {
            push16(sp_data, static_cast<uint16_t>(n));
            for (size_t k = 0; k < n; ++k) push16(sp_data, static_cast<uint16_t>(kStrs[i][k]));
            push16(sp_data, 0);
        }
    }
    while (sp_data.size() & 3u) sp_data.push_back(0);

    std::vector<uint8_t> sp;
    const uint32_t strings_start = 28u + kCount * 4u;
    const uint32_t sp_size = strings_start + static_cast<uint32_t>(sp_data.size());
    push16(sp, 0x0001u); // RES_STRING_POOL_TYPE
    push16(sp, 28u);
    push32(sp, sp_size);
    push32(sp, kCount);
    push32(sp, 0u); // styleCount
    push32(sp, utf8_pool ? (1u << 8) : 0u);
    push32(sp, strings_start);
    push32(sp, 0u);
    for (uint32_t off : sp_offs) push32(sp, off);
    sp.insert(sp.end(), sp_data.begin(), sp_data.end());

    struct Attr { uint32_t name, raw; uint8_t type; uint32_t data; };
    std::vector<uint8_t> body;
    auto start_el = [&](uint32_t tag, std::initializer_list<Attr> attrs) {
        const uint32_t csize = 36u + static_cast<uint32_t>(attrs.size()) * 20u;
        push16(body, 0x0102u); // RES_XML_START_ELEMENT
        push16(body, 16u);
        push32(body, csize);
        push32(body, 1u); // line
        push32(body, 0xFFFFFFFFu); // comment
        push32(body, 0xFFFFFFFFu); // ns
        push32(body, tag);
        push16(body, 20u); // attrStart
        push16(body, 20u); // attrSize
        push16(body, static_cast<uint16_t>(attrs.size()));
        push16(body, 0u); push16(body, 0u); push16(body, 0u);
        for (const Attr& a : attrs) {
            push32(body, 0xFFFFFFFFu); // ns
            push32(body, a.name);
            push32(body, a.raw);
            push16(body, 8u);
            body.push_back(0u);
            body.push_back(a.type);
            push32(body, a.data);
        }
    };
    auto end_el = [&](uint32_t tag) {
        push16(body, 0x0103u); // RES_XML_END_ELEMENT
        push16(body, 16u);
        push32(body, 24u);
        push32(body, 1u);
        push32(body, 0xFFFFFFFFu);
        push32(body, 0xFFFFFFFFu);
        push32(body, tag);
    };

    start_el(0, {{1, 2, 3, 2}, {3, 4, 3, 4}, {5, 0xFFFFFFFFu, 0x10u, 42u}});
    start_el(6, {{7, 0xFFFFFFFFu, 0x10u, 26u}, {8, 0xFFFFFFFFu, 0x10u, 34u}});
    end_el(6);
    start_el(9, {{10, 11, 3, 11}});
    start_el(12, {});
    start_el(13, {{10, 14, 3, 14}}); end_el(13);
    start_el(15, {{10, 16, 3, 16}}); end_el(15);
    end_el(12);
    end_el(9);
    end_el(0);

    std::vector<uint8_t> out;
    const uint32_t total = 8u + static_cast<uint32_t>(sp.size() + body.size());
    push16(out, 0x0003u); // RES_XML_TYPE
    push16(out, 8u);
    push32(out, total);
    out.insert(out.end(), sp.begin(), sp.end());
    out.insert(out.end(), body.begin(), body.end());
    return out;
}

static std::vector<uint8_t> deflate_raw(const std::vector<uint8_t>& in) {
    z_stream zs{};
    CHECK(deflateInit2(&zs, Z_DEFAULT_COMPRESSION, Z_DEFLATED, -15, 8, Z_DEFAULT_STRATEGY) == Z_OK);
    std::vector<uint8_t> out(in.size() + 64u);
    zs.next_in = const_cast<Bytef*>(in.data());
    zs.avail_in = static_cast<uInt>(in.size());
    zs.next_out = out.data();
    zs.avail_out = static_cast<uInt>(out.size());
    CHECK(deflate(&zs, Z_FINISH) == Z_STREAM_END);
    out.resize(zs.total_out);
    deflateEnd(&zs);
    return out;
}

struct ZipEntry {
    std::string name;
    std::vector<uint8_t> data;
    bool compress = false;
};

static std::vector<uint8_t> build_zip(const std::vector<ZipEntry>& entries) {
    std::vector<uint8_t> z, cd;
    for (const ZipEntry& e : entries) {
        const uint32_t lho = static_cast<uint32_t>(z.size());
        const std::vector<uint8_t> payload = e.compress ? deflate_raw(e.data) : e.data;
        const uint16_t method = e.compress ? 8u : 0u;

        push32(z, 0x04034B50u);
        push16(z, 20u); push16(z, 0u); push16(z, method);
        push16(z, 0u); push16(z, 0u);
        push32(z, 0u); // crc
        push32(z, static_cast<uint32_t>(payload.size()));
        push32(z, static_cast<uint32_t>(e.data.size()));
        push16(z, static_cast<uint16_t>(e.name.size()));
        push16(z, 0u);
        z.insert(z.end(), e.name.begin(), e.name.end());
        z.insert(z.end(), payload.begin(), payload.end());

        push32(cd, 0x02014B50u);
        push16(cd, 20u); push16(cd, 20u); push16(cd, 0u); push16(cd, method);
        push16(cd, 0u); push16(cd, 0u);
        push32(cd, 0u);
        push32(cd, static_cast<uint32_t>(payload.size()));
        push32(cd, static_cast<uint32_t>(e.data.size()));
        push16(cd, static_cast<uint16_t>(e.name.size()));
        push16(cd, 0u); push16(cd, 0u); push16(cd, 0u); push16(cd, 0u);
        push32(cd, 0u);
        push32(cd, lho);
        cd.insert(cd.end(), e.name.begin(), e.name.end());
    }
    const uint32_t cd_off = static_cast<uint32_t>(z.size());
    z.insert(z.end(), cd.begin(), cd.end());
    push32(z, 0x06054B50u);
    push16(z, 0u); push16(z, 0u);
    push16(z, static_cast<uint16_t>(entries.size()));
    push16(z, static_cast<uint16_t>(entries.size()));
    push32(z, static_cast<uint32_t>(cd.size()));
    push32(z, cd_off);
    push16(z, 0u);
    return z;
}

static void test_boot_img() {
    // 1. Boot image v2 (page_size = 2048, cmdline + extra_cmdline)
    {
        std::vector<uint8_t> img(2048u * 4u, 0);
        std::memcpy(img.data(), "ANDROID!", 8);
        wr32(img, 8, 512);    // kernel_size
        wr32(img, 16, 300);   // ramdisk_size
        wr32(img, 36, 2048);  // page_size
        wr32(img, 40, 2);     // header_version = 2
        wr32(img, 44, 0x1E000100u);
        std::memcpy(img.data() + 64, "console=ttyS0", 13);
        std::memcpy(img.data() + 608, "androidboot.hardware=vrtl", 25);
        for (size_t i = 0; i < 512; ++i) img[2048 + i] = static_cast<uint8_t>(i ^ 0x5Au);
        for (size_t i = 0; i < 300; ++i) img[4096 + i] = static_cast<uint8_t>(i ^ 0xA5u);

        AndroidBootImg parsed;
        CHECK(parse_android_boot_img(img.data(), img.size(), parsed));
        CHECK(parsed.header_version == 2);
        CHECK(parsed.page_size == 2048);
        CHECK(parsed.kernel_size == 512 && parsed.kernel == img.data() + 2048);
        CHECK(parsed.ramdisk_size == 300 && parsed.ramdisk == img.data() + 4096);
        CHECK(parsed.cmdline == "console=ttyS0 androidboot.hardware=vrtl");
    }

    // 2. Boot image v4 (fixed 4096 page size)
    {
        std::vector<uint8_t> img(4096u * 3u, 0);
        std::memcpy(img.data(), "ANDROID!", 8);
        wr32(img, 8, 1000);   // kernel_size
        wr32(img, 12, 700);   // ramdisk_size
        wr32(img, 40, 4);     // header_version = 4
        std::memcpy(img.data() + 44, "androidboot.selinux=permissive", 30);

        AndroidBootImg parsed;
        CHECK(parse_android_boot_img(img.data(), img.size(), parsed));
        CHECK(parsed.header_version == 4);
        CHECK(parsed.page_size == 4096);
        CHECK(parsed.kernel_size == 1000 && parsed.kernel == img.data() + 4096);
        CHECK(parsed.ramdisk_size == 700 && parsed.ramdisk == img.data() + 8192);
        CHECK(parsed.cmdline == "androidboot.selinux=permissive");
    }

    // 3. Reject invalid/truncated boot images
    {
        std::vector<uint8_t> bad(128, 0);
        AndroidBootImg parsed;
        CHECK(!parse_android_boot_img(bad.data(), bad.size(), parsed));
        std::memcpy(bad.data(), "ANDROID!", 8);
        CHECK(!parse_android_boot_img(bad.data(), bad.size(), parsed)); // truncated
    }
}

static void test_apk_inspect() {
    for (bool utf8 : {false, true}) {
        for (bool compress : {false, true}) {
            const std::vector<uint8_t> axml = build_axml(utf8);
            const std::vector<uint8_t> apk = build_zip({
                {"AndroidManifest.xml", axml, compress},
                {"classes.dex", {0x64, 0x65, 0x78, 0x0A}, false},
                {"lib/x86_64/libdemo.so", {0x7F, 'E', 'L', 'F'}, false},
                {"lib/arm64-v8a/libdemo.so", {0x7F, 'E', 'L', 'F'}, false},
            });
            ApkInfo info;
            std::string err;
            CHECK(inspect_apk(apk.data(), apk.size(), info, &err));
            CHECK(info.package == "com.krnl.demo");
            CHECK(info.version_name == "2.5.1");
            CHECK(info.version_code == 42u);
            CHECK(info.min_sdk == 26u);
            CHECK(info.target_sdk == 34u);
            CHECK(info.launch_activity == "com.krnl.demo/.MainActivity");
            CHECK(info.has_dex);
            CHECK(info.has_x86_64 && info.has_arm64 && !info.has_x86 && !info.has_armeabi);
            CHECK(info.abis.size() == 2u);
        }
    }

    // Reject corrupt APK
    {
        const uint8_t junk[32]{};
        ApkInfo info;
        std::string err;
        CHECK(!inspect_apk(junk, sizeof(junk), info, &err));
        CHECK(!err.empty());
    }

    // Stored DEFLATE block preceded by an empty fixed-Huffman block (tests BitReader::align_byte rewind)
    {
        const std::vector<uint8_t> axml = build_axml(true);
        // Block 1: bfinal=0, btype=01 (fixed), EOB symbol 256 = 7 zero bits -> 10 bits total (2 bytes buffered)
        // Wait: 1+2+7 = 10 bits: bit0=0 (bfinal=0), bit1..2=01 (fixed), bit3..9=0000000 (sym 256) => byte0=0x02, byte1=0x00 (top 6 bits unused)
        // Actually Block 2 starts at bit 10 (inside byte1): bfinal=1 (bit10), btype=00 (bits11..12), pad bits13..15=0 -> byte1 = 0x04!
        // Then LEN, NLEN, and raw axml bytes start at byte 2!
        std::vector<uint8_t> mixed;
        mixed.push_back(0x02u);
        mixed.push_back(0x04u);
        push16(mixed, static_cast<uint16_t>(axml.size()));
        push16(mixed, static_cast<uint16_t>(~axml.size()));
        mixed.insert(mixed.end(), axml.begin(), axml.end());
        std::vector<uint8_t> out;
        CHECK(inflate_raw(mixed.data(), mixed.size(), out, 1u << 20));
        CHECK(out == axml);
    }

    // Reject DEFLATE bomb exceeding max_out cap
    {
        // Fixed-Huffman stream: literal 0 ('\0') followed by repeat length 258, dist 1 many times -> > 16 MiB
        std::vector<uint8_t> raw(17u << 20, 0x41u);
        std::vector<uint8_t> bomb = deflate_raw(raw);
        std::vector<uint8_t> out;
        CHECK(!inflate_raw(bomb.data(), bomb.size(), out, 16u << 20));
    }
}

int main() {
    test_boot_img();
    test_apk_inspect();
    if (g_failures) {
        std::fprintf(stderr, "vrtl_android_test: %d FAILED\n", g_failures);
        return 1;
    }
    std::printf("vrtl_android_test: ALL PASSED\n");
    return 0;
}
