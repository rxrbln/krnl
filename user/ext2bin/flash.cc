// flash: shows raw flash, NAND and NOR, and, when told so with --yes, erases and programs it
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/flash.h"
#include "common/parse_num.h"
#include "common/ring_client.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace {

constexpr char kUsage[] =
    "usage: flash info <disk>                               a disk is as /dev/blk1\n"
    "       flash bad <disk>                                lists bad and reserved blocks\n"
    "       flash dump <disk> <page> [<count>]              pages with OOB as stored, to the standard output\n"
    "       flash erase --yes <disk> <block> [<count>]\n"
    "       flash program --yes [--raw] <disk> <page> <file>\n"
    "       flash markbad --yes <disk> <block>\n"
    "  program needs erased pages and adds the ECC; --raw takes the OOB from the file and adds none\n"
    "  bad, dump, markbad and --raw are for NAND, an erase or program has to lie in one partition that is not read-only\n";

constexpr uint32_t kShmBytes = 256u * 1024u; // the largest request of blk-srv

const char* reason(int32_t r) {
    switch (r) {
    case abi::kErrPerm: return "refused: not root, not in a writable partition, a bad or reserved block, or flash that is protected or read only";
    case abi::kErrBusy: return "in use";
    case abi::kErrExists: return "not erased, or not the page behind it";
    case abi::kErrInval: return "not possible on this flash";
    case abi::kErrIo: return "the flash reports a failure";
    default: return "failed";
    }
}

struct Flash {
    abi::IoRing ring;
    int32_t fd = -1;
    uint32_t shm_id = 0;
    uint8_t* shm = nullptr;
    abi::FlashInfo info{};

    bool open(const char* disk) {
        usr::ring_init(ring);
        const int32_t id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kShmBytes, 0, 3));
        if (id <= 0) return tell("shared memory", abi::kErrNoMem);
        shm_id = static_cast<uint32_t>(id);
        shm = reinterpret_cast<uint8_t*>(usr::shm_map(ring, shm_id, kShmBytes));
        char path[64];
        const int n = snprintf(path, sizeof(path), "%s.flash", disk);
        if (!shm || n < 0 || static_cast<size_t>(n) >= sizeof(path)) return tell(disk, abi::kErrInval);
        fd = usr::p9_open(ring, path, abi::kOpenRead | abi::kOpenWrite);
        if (fd < 0) {
            fprintf(stderr, "flash: %s is no flash\n", disk);
            return false;
        }
        const int32_t r = transfer(abi::OpCode::kRead, abi::kFlashInfoAt, sizeof(info));
        if (r != static_cast<int32_t>(sizeof(info))) return tell(disk, r);
        memcpy(&info, shm, sizeof(info));
        return true;
    }
    static bool tell(const char* what, int32_t r) {
        fprintf(stderr, "flash: %s: %s\n", what, reason(r));
        return false;
    }
    static bool tell(const char* what, uint32_t at, int32_t r) {
        fprintf(stderr, "flash: %s %u: %s\n", what, at, reason(r));
        return false;
    }

    int32_t transfer(abi::OpCode op, uint64_t at, uint32_t len) {
        abi::Sqe q = usr::make_sqe(op, static_cast<uint32_t>(fd), 0, len, 0, 1);
        q.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        q.aux[0] = shm_id;
        q.aux[1] = at;
        return usr::call_service(ring, q);
    }

    // The data of a program request is in the shared memory already.
    int32_t request(abi::FlashOp op, uint32_t first, uint32_t count, uint32_t data) {
        const abi::FlashRequest req{abi::kFlashRequestMagic, op, first, count};
        memcpy(shm, &req, sizeof(req));
        const int32_t r = transfer(abi::OpCode::kWrite, abi::kFlashRequest, static_cast<uint32_t>(sizeof(req)) + data);
        return r < 0 ? r : 0;
    }

    uint32_t raw_bytes() const { return info.page_bytes + info.oob_bytes; }
};

int show(const Flash& f) {
    const abi::FlashInfo& i = f.info;
    printf("chip: %s, ID", i.model[0] ? i.model : i.oob_bytes ? "without a name" : "NOR");
    for (const uint8_t b : i.id) printf(" %02x", b);
    printf("\nblocks: %u of %u pages of %u+%u bytes, %u KiB", i.blocks, i.pages_per_block, i.page_bytes, i.oob_bytes,
           static_cast<unsigned>(uint64_t{i.blocks} * i.pages_per_block * i.page_bytes >> 10));
    if (i.erase_sizes) {
        fputs("; erases of", stdout);
        for (uint32_t size = 1; size; size <<= 1) if (i.erase_sizes & size) printf(" %u", size >> 10);
        fputs(" KiB", stdout);
    }
    printf("\nprogramming: %s\n", i.flags & abi::kFlashWritable ? "on request" : "not supported");
    if (!i.oob_bytes) return 0;
    printf("ECC: %u bit per %u bytes, %u bytes each, from %u of the OOB; %u bit per cell, %u read modes\n", i.ecc_strength, i.ecc_step, i.ecc_bytes,
           i.ecc_offset, i.bits_per_cell, i.read_modes);
    printf("boot ROM: %u blocks, never written\n", i.boot_blocks);
    printf("bad blocks: from %s\n", i.flags & abi::kFlashTableInFlash ? "the table in the flash" : "the markers");
    printf("since the start: %llu bits corrected, at most %u of %u in one step (page %u), %llu sectors not correctable\n",
           static_cast<unsigned long long>(i.corrected_bits), i.worst_step, i.ecc_strength, i.worst_page, static_cast<unsigned long long>(i.failed_sectors));
    return 0;
}

int list_bad(Flash& f) {
    for (uint32_t b = 0; b < f.info.blocks;) {
        const uint32_t want = f.info.blocks - b < kShmBytes ? f.info.blocks - b : kShmBytes;
        const int32_t n = f.transfer(abi::OpCode::kRead, abi::kFlashStateAt + b, want);
        if (n <= 0) return !Flash::tell("block", b, n);
        for (int32_t k = 0; k < n; ++k, ++b) {
            const uint8_t s = f.shm[k];
            if (s == abi::kFlashGood) continue;
            printf("%u %s\n", b, s == abi::kFlashWorn ? "bad" : s == abi::kFlashReserved ? "reserved" : "bad (from the factory or reserved)");
        }
    }
    return 0;
}

int dump(Flash& f, uint32_t page, uint32_t count) {
    const uint32_t raw = f.raw_bytes(), at_once = kShmBytes / raw;
    while (count) {
        const uint32_t n = count < at_once ? count : at_once;
        const int32_t r = f.transfer(abi::OpCode::kRead, abi::kFlashRawAt + uint64_t{page} * raw, n * raw);
        if (r != static_cast<int32_t>(n * raw)) return !Flash::tell("page", page, r);
        if (fwrite(f.shm, 1, n * raw, stdout) != n * raw) return !Flash::tell("output", abi::kErrIo);
        page += n;
        count -= n;
    }
    return fflush(stdout) != 0;
}

int erase(Flash& f, uint32_t block, uint32_t count) {
    const uint64_t bytes = f.info.page_bytes * f.info.pages_per_block;
    for (uint32_t n; count; count -= n, block += n) {
        n = 1; // or as many as one request can erase from here on
        for (uint32_t k = 2; k && k <= count && block % k == 0; k <<= 1) if (f.info.erase_sizes & (k * bytes)) n = k;
        int32_t r;
        while ((r = f.request(abi::kFlashErase, block, n, 0)) == abi::kErrWouldBlock) usr::sleep_ms(f.ring, 10); // until the driver gives it up
        if (r < 0) return !Flash::tell("block", block, r);
    }
    return 0;
}

// The last page is filled up with FF.
int program(Flash& f, bool raw, uint32_t page, const char* path) {
    const int in = open(path, O_RDONLY);
    if (in < 0) return !Flash::tell(path, abi::kErrInval);
    const uint32_t bytes = raw ? f.raw_bytes() : f.info.page_bytes;
    const uint32_t fit = (kShmBytes - static_cast<uint32_t>(sizeof(abi::FlashRequest))) / bytes, at_once = fit < f.info.program_pages ? fit : f.info.program_pages;
    int result = 0;
    for (bool ended = false; !ended && !result;) {
        uint8_t* data = f.shm + sizeof(abi::FlashRequest);
        uint32_t have = 0;
        while (have < at_once * bytes && !ended && !result) {
            const ssize_t r = read(in, data + have, at_once * bytes - have);
            if (r < 0) result = !Flash::tell(path, abi::kErrIo);
            else if (r == 0) ended = true;
            else have += static_cast<uint32_t>(r);
        }
        const uint32_t pages = (have + bytes - 1u) / bytes;
        if (result || !pages) break;
        memset(data + have, 0xFF, pages * bytes - have);
        const int32_t r = f.request(raw ? abi::kFlashProgramRaw : abi::kFlashProgram, page, pages, pages * bytes);
        if (r < 0) result = !Flash::tell("pages from", page, r);
        page += pages;
    }
    close(in);
    return result;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    bool yes = false, raw = false;
    const char* args[5]{};
    int n = 0;
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--yes")) yes = true;
        else if (!strcmp(argv[i], "--raw")) raw = true;
        else if (n < 4) args[n++] = argv[i];
        else n = 5, i = argc;
    }
    const auto is = [&](const char* name, int least, int most) { return n && !strcmp(args[0], name) && n >= least && n <= most; };
    const bool changes = is("erase", 3, 4) || is("program", 4, 4) || is("markbad", 3, 3);
    uint32_t first = 0, count = 1;
    const bool numbers = (n < 3 || usr::parse_num(args[2], 0, 0xFFFFFFFFu, &first)) &&
                         (n < 4 || is("program", 4, 4) || usr::parse_num(args[3], 1, 0xFFFFFFFFu, &count));
    if (!numbers || (raw && !is("program", 4, 4)) || !(changes || is("info", 2, 2) || is("bad", 2, 2) || is("dump", 3, 4))) {
        fputs(kUsage, stderr);
        return 2;
    }
    if (changes && !yes) {
        fputs("flash: this changes the flash, which may hold the boot loader and the system: repeat it with --yes\n", stderr);
        return 2;
    }
    static Flash f;
    if (!f.open(args[1])) return 1;
    if (is("info", 2, 2)) return show(f);
    if (is("bad", 2, 2)) return list_bad(f);
    if (is("dump", 3, 4)) return dump(f, first, count);
    if (is("erase", 3, 4)) return erase(f, first, count);
    if (is("program", 4, 4)) return program(f, raw, first, args[3]);
    const int32_t r = f.request(abi::kFlashMarkBad, first, 1, 0);
    return r < 0 ? !Flash::tell("block", first, r) : 0;
}
