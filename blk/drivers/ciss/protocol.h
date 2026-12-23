// HP CISS simple transport. Wire layout reference: Linux drivers/scsi/hpsa_cmd.h.
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <stddef.h>
#include "abi/endian.h"

namespace blk::ciss {

constexpr uint32_t kData = 4096, kError = 128, kErrorBytes = 48, kMaxLuns = 64;
constexpr uint32_t kPayload = 16384, kDepth = 4, kBatch = kPayload * kDepth;
constexpr uint32_t kReportBytes = 8 + 8 * kMaxLuns;
enum class Op { Report, Capacity10, Capacity16, Read, Write, Flush };

inline bool logical(uint64_t lun) {
    return (lun >> 30) == 1; // logical addressing, no physical target or nested LUN
}

// One 32-bit DMA allocation: command and error record, then a private data buffer.
// There is intentionally no caller-supplied opcode, CDB, direction or DMA target.
inline uint32_t prepare(uint8_t* cmd, uint32_t pa, uint32_t tag, Op op, uint64_t lun,
                        uint64_t lba = 0, uint32_t count = 0, uint32_t block = 0) {
    if ((op == Op::Report || op == Op::Flush) ? lun != 0 : !logical(lun)) return 0;
    __builtin_memset(cmd, 0, kError + kErrorBytes);
    uint8_t* cdb = cmd + 24;
    uint32_t bytes;
    switch (op) {
    case Op::Report:
        cmd[20] = 12;
        cdb[0] = 0xc2; // REPORT LOGICAL LUNS
        bytes = kReportBytes;
        abi::wr_be32(cdb + 6, bytes);
        break;
    case Op::Capacity10:
        cmd[20] = 10;
        cdb[0] = 0x25;
        bytes = 8;
        break;
    case Op::Capacity16:
        cmd[20] = 16;
        cdb[0] = 0x9e;
        cdb[1] = 0x10;
        bytes = 32;
        abi::wr_be32(cdb + 10, bytes);
        break;
    case Op::Flush:
        // BMIC Flush Cache targets the controller. Four zero bytes flush
        // without disabling the cache (see Linux hpsa_flush_cache).
        cmd[20] = 12;
        cdb[0] = 0x27;
        cdb[6] = 0xc2;
        bytes = 4;
        abi::wr_be16(cdb + 7, bytes);
        break;
    case Op::Read:
    case Op::Write:
        if ((block != 512 && block != 4096) || !count || count > kPayload / block ||
            lba > UINT64_MAX - (count - 1)) return 0;
        bytes = count * block;
        if (lba + count - 1 <= UINT32_MAX) {
            cmd[20] = 10;
            cdb[0] = op == Op::Write ? 0x2a : 0x28;
            abi::wr_be32(cdb + 2, static_cast<uint32_t>(lba));
            abi::wr_be16(cdb + 7, static_cast<uint16_t>(count));
        } else {
            cmd[20] = 16;
            cdb[0] = op == Op::Write ? 0x8a : 0x88;
            abi::wr_be64(cdb + 2, lba);
            abi::wr_be32(cdb + 10, count);
        }
        break;
    default: return 0;
    }
    cmd[1] = 1;
    abi::wr_le16(cmd + 2, 1);
    abi::wr_le64(cmd + 4, tag);
    abi::wr_le64(cmd + 12, lun);
    cmd[21] = (op == Op::Write || op == Op::Flush) ? 0x60 : 0xa0; // simple, out/in
    abi::wr_le64(cmd + 40, pa + kError);
    abi::wr_le32(cmd + 48, kErrorBytes);
    abi::wr_le64(cmd + 52, pa + kData);
    abi::wr_le32(cmd + 60, bytes);
    return bytes;
}

// Only one exact, unambiguous boot selector is accepted. Disk numbers can
// change across boots, so match both the PCI function and the CISS address.
inline bool write_selected(const char* line, const char* bdf, uint64_t lun) {
    if (!line || !logical(lun)) return false;
    constexpr char key[] = "ciss.rw=";
    constexpr char hex[] = "0123456789abcdef";
    bool found = false;
    while (*line) {
        while (*line && *line <= ' ') ++line;
        const char* start = line;
        while (*line > ' ') ++line;
        const auto len = line - start;
        if (len < 8 || __builtin_memcmp(start, key, 8)) continue;
        if (found || len != 24 || __builtin_memcmp(start + 8, bdf, 7) || start[15] != '/') return false;
        for (unsigned i = 0; i < 8; ++i)
            if (start[16 + i] != hex[(lun >> (28 - 4 * i)) & 15]) return false;
        found = true;
    }
    return found;
}

// The block server handles byte-granular writes with read/modify/write.
// Never round a partial write up or accept a request crossing the volume.
inline uint32_t write_count(uint64_t sectors, uint32_t block, uint64_t lba, size_t len) {
    if ((block != 512 && block != 4096) || !len || len > kBatch || len % block || lba >= sectors) return 0;
    const uint32_t count = static_cast<uint32_t>(len / block);
    return count <= sectors - lba ? count : 0;
}

inline bool stage_data(uint8_t* data, Op op, uint32_t bytes, const char* input) {
    if (!bytes || bytes > kPayload || (op == Op::Write) != (input != nullptr)) return false;
    if (input) __builtin_memcpy(data, input, bytes);
    else __builtin_memset(data, 0, bytes);
    return true;
}

inline uint32_t transferred(const uint8_t* err, uint32_t reply, Op op, uint32_t bytes) {
    const uint16_t status = abi::rd_le16(err + 2);
    const uint32_t residual = abi::rd_le32(err + 4);
    if (err[0] || residual > bytes) return 0;
    if (op == Op::Report && status == 2) return bytes - residual; // short list
    return (reply & 2) || status || residual ? 0 : bytes;
}

inline uint32_t parse_luns(const uint8_t* data, uint32_t bytes, uint64_t* luns) {
    if (bytes < 8) return 0;
    const uint32_t size = abi::rd_be32(data);
    if ((size & 7) || size > bytes - 8 || size > 8 * kMaxLuns) return 0;
    uint32_t n = 0;
    for (uint32_t off = 8; off < size + 8; off += 8) {
        const uint64_t lun = abi::rd_le64(data + off);
        if (!logical(lun)) continue;
        uint32_t i = 0;
        while (i < n && luns[i] != lun) ++i;
        if (i == n) luns[n++] = lun;
    }
    return n;
}

inline bool geometry(uint64_t last, uint32_t block) {
    return (block == 512 || block == 4096) && last < UINT64_MAX / block;
}
} // namespace blk::ciss
