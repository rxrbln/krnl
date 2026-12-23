// Host tests for the read-only command format and controller replies.
// SPDX-License-Identifier: GPL-2.0-only
#include "protocol.h"
#include <cassert>

using namespace blk::ciss;

int main() {
    constexpr uint32_t pa = 0x3456000, tag = 32;
    constexpr uint64_t lun = 0x40000001;
    uint8_t cmd[256]{};
    auto check = [&](uint8_t opcode, unsigned length, uint32_t bytes, uint64_t target) {
        assert(cmd[1] == 1 && abi::rd_le16(cmd + 2) == 1 && abi::rd_le64(cmd + 4) == tag);
        assert(abi::rd_le64(cmd + 12) == target);
        assert(cmd[20] == length && cmd[21] == 0xa0 && cmd[24] == opcode);
        assert(abi::rd_le64(cmd + 40) == pa + kError && abi::rd_le32(cmd + 48) == kErrorBytes);
        assert(abi::rd_le64(cmd + 52) == pa + kData && abi::rd_le32(cmd + 60) == bytes);
    };
    assert(prepare(cmd, pa, tag, Op::Report, 0) == kReportBytes);
    check(0xc2, 12, kReportBytes, 0);
    assert(abi::rd_be32(cmd + 30) == kReportBytes);
    assert(prepare(cmd, pa, tag, Op::Capacity10, lun) == 8);
    check(0x25, 10, 8, lun);
    assert(prepare(cmd, pa, tag, Op::Capacity16, lun) == 32);
    check(0x9e, 16, 32, lun);
    assert(cmd[25] == 0x10 && abi::rd_be32(cmd + 34) == 32);
    assert(prepare(cmd, pa, tag, Op::Read, lun, 123, 8, 512) == 4096);
    check(0x28, 10, 4096, lun);
    assert(abi::rd_be32(cmd + 26) == 123 && abi::rd_be16(cmd + 31) == 8);
    assert(prepare(cmd, pa, tag, Op::Read, lun, UINT32_MAX, 2, 512) == 1024);
    check(0x88, 16, 1024, lun);
    assert(abi::rd_be64(cmd + 26) == UINT32_MAX && abi::rd_be32(cmd + 34) == 2);
    assert(prepare(cmd, pa, tag, Op::Read, lun, 0, 1, 4096) == 4096);
    assert(!prepare(cmd, pa, tag, Op::Read, 0, 0, 1, 512));
    assert(!prepare(cmd, pa, tag, Op::Read, lun, UINT64_MAX, 2, 512));
    assert(!prepare(cmd, pa, tag, Op::Read, lun, 0, 9, 512));
    assert(!prepare(cmd, pa, tag, Op::Read, lun, 0, 0, 512));
    assert(!prepare(cmd, pa, tag, static_cast<Op>(0x2a), lun, 1, 1, 512));
    assert(!prepare(cmd, pa, tag, static_cast<Op>(0x8a), lun, 1, 1, 512));
    assert(geometry(1000, 512) && geometry(UINT32_MAX, 4096));
    assert(!geometry(UINT64_MAX, 512) && !geometry(1024, 520));

    uint8_t report[kReportBytes]{};
    uint64_t luns[kMaxLuns]{};
    abi::wr_be32(report, 32);
    abi::wr_le64(report + 8, lun);
    abi::wr_le64(report + 16, lun);
    abi::wr_le64(report + 24, 0x80000000);
    abi::wr_le64(report + 32, lun + 1);
    assert(parse_luns(report, 40, luns) == 2 && luns[0] == lun && luns[1] == lun + 1);
    for (unsigned n = 0; n < 40; ++n) assert(!parse_luns(report, n, luns));
    abi::wr_be32(report, 31);
    assert(!parse_luns(report, 40, luns));
    abi::wr_be32(report, 0xfffffff8);
    assert(!parse_luns(report, kReportBytes, luns));

    auto* err = cmd + kError;
    assert(transferred(err, tag, Op::Read, 512) == 512);
    assert(!transferred(err, tag | 2, Op::Read, 512));
    abi::wr_le16(err + 2, 2);
    abi::wr_le32(err + 4, kReportBytes - 40);
    assert(transferred(err, tag | 2, Op::Report, kReportBytes) == 40);
    assert(!transferred(err, tag | 2, Op::Read, 512));
    err[0] = 2;
    assert(!transferred(err, tag | 2, Op::Report, kReportBytes));
}
