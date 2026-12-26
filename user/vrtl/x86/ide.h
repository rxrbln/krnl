// vrtl: Primary IDE ATA/ATAPI PIO controller and NEC 765 Floppy Disk Controller
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "dma.h"

#include <stddef.h>
#include <stdint.h>
#include <vector>

namespace vrtl {

// Primary IDE ATA/ATAPI controller (0x1F0..0x1F7 + 0x3F6)
class Ide {
public:
    static constexpr uint16_t kCmdBase = 0x1F0, kCtrlPort = 0x3F6;
    static constexpr uint32_t kIrqLine = 14;

    static bool has(uint16_t port) { return (port >= kCmdBase && port < kCmdBase + 8u) || port == kCtrlPort; }

    void attach_disk(int drive, int fd, uint64_t bytes, bool atapi, bool read_only);
    bool io(uint16_t port, bool in, uint32_t size, uint32_t& v);
    bool irq() const { return _irq && !(_devctl & 0x02u); }

private:
    enum class Phase : uint8_t { kIdle, kPioIn, kPioOut, kAtapiCmd, kAtapiIn };
    struct Drive {
        bool present = false, atapi = false, read_only = false;
        int fd = -1;
        uint64_t bytes = 0, sectors = 0;
        uint32_t cyls = 0, heads = 16, spt = 63;

        uint8_t error = 0, features = 0, hob_features = 0;
        uint8_t sector_count = 1, hob_sector_count = 0;
        uint8_t lba_lo = 1, hob_lba_lo = 0;
        uint8_t lba_mid = 0, hob_lba_mid = 0;
        uint8_t lba_hi = 0, hob_lba_hi = 0;
        uint8_t drive_head = 0xA0;
        uint8_t status = 0x50;
        uint8_t multi_sectors = 1;

        Phase phase = Phase::kIdle;
        std::vector<uint8_t> buf;
        size_t buf_pos = 0, buf_len = 0;
        uint64_t cur_lba = 0, sectors_left = 0;
        uint32_t chunk_sectors = 1;
        uint16_t atapi_limit = 2048;
        uint8_t sense_key = 0, sense_asc = 0, sense_ascq = 0;
    };

    void reset_drive(Drive& d);
    void abort(Drive& d);
    void exec_command(Drive& d, uint8_t cmd);
    void identify(Drive& d, bool packet);
    void start_ata_rw(Drive& d, bool write, bool lba48, bool multiple);
    void load_ata_chunk(Drive& d);
    void start_atapi_in(Drive& d, const uint8_t* data, size_t len);
    void load_atapi_chunk(Drive& d);
    void exec_atapi(Drive& d);
    void finish_pio(Drive& d);
    static void put_ata_str(uint16_t* words, size_t start, size_t count, const char* s);

    Drive _drives[2]{};
    uint8_t _drive = 0;
    uint8_t _devctl = 0;
    bool _irq = false;
};

// NEC 765 / 82077AA Floppy Disk Controller (0x3F2, 0x3F4, 0x3F5, 0x3F7)
class Fdc {
public:
    static constexpr uint32_t kIrqLine = 6, kDmaChannel = 2;

    static bool has(uint16_t port) { return port == 0x3F2u || port == 0x3F4u || port == 0x3F5u || port == 0x3F7u; }

    void attach_floppy(int drive, int fd, uint64_t bytes, bool read_only);
    bool io(uint16_t port, bool in, uint8_t& v, Dma& dma);
    bool irq() const { return _irq && (_dor & 0x08u) != 0; }

private:
    struct Drive {
        bool present = false, read_only = false;
        int fd = -1;
        uint64_t bytes = 0, sectors = 0;
        uint8_t cyls = 80, heads = 2, spt = 18;
        uint8_t cyl = 0;
    };
    struct Sense {
        uint8_t st0, pcn;
    };

    void reset();
    uint8_t expected_params(uint8_t cmd) const;
    void exec_command(Dma& dma);
    void rw_sectors(Dma& dma, bool write);
    void push_res(uint8_t b) {
        if (_res_len < sizeof(_res)) _res[_res_len++] = b;
    }

    Drive _drives[2]{};
    uint8_t _dor = 0x0C; // bit 2 = not reset, bit 3 = DMA/IRQ enable
    uint8_t _ccr = 0;
    uint8_t _cmd[10]{};
    uint8_t _cmd_len = 0, _cmd_need = 0;
    uint8_t _res[16]{};
    uint8_t _res_pos = 0, _res_len = 0;
    Sense _sense[8]{};
    uint8_t _sense_head = 0, _sense_count = 0;
    bool _irq = false;
};

} // namespace vrtl
