// vrtl: Primary IDE ATA/ATAPI PIO controller and NEC 765 Floppy Disk Controller
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "ide.h"

#include "abi/endian.h"
#include "libc/errno.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

constexpr uint8_t kIdeErr = 0x01, kIdeDrq = 0x08, kIdeDsc = 0x10, kIdeDrdy = 0x40, kIdeBsy = 0x80;
constexpr uint8_t kIdeAbrt = 0x04;
constexpr uint32_t kAtaSector = 512, kAtapiSector = 2048;

uint32_t be32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) | (static_cast<uint32_t>(p[2]) << 8) | p[3];
}
uint16_t be16(const uint8_t* p) { return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]); }
void put_be32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v >> 24), p[1] = static_cast<uint8_t>(v >> 16), p[2] = static_cast<uint8_t>(v >> 8), p[3] = static_cast<uint8_t>(v);
}
void put_be16(uint8_t* p, uint16_t v) { p[0] = static_cast<uint8_t>(v >> 8), p[1] = static_cast<uint8_t>(v); }

} // namespace

// --- IDE ATA/ATAPI Controller ---

void Ide::attach_disk(int drive, int fd, uint64_t bytes, bool atapi, bool read_only) {
    if (drive < 0 || drive > 1) return;
    Drive& d = _drives[drive];
    d = {};
    if (fd < 0) return;
    d.present = true;
    d.atapi = atapi;
    d.read_only = read_only || atapi;
    d.fd = fd;
    d.bytes = bytes;
    const uint32_t sec_sz = atapi ? kAtapiSector : kAtaSector;
    d.sectors = bytes / sec_sz;
    d.heads = 16, d.spt = 63;
    const uint64_t c = d.sectors / (uint64_t{d.heads} * d.spt);
    d.cyls = c > 16383u ? 16383u : (c ? static_cast<uint32_t>(c) : 1u);
    reset_drive(d);
}

void Ide::reset_drive(Drive& d) {
    d.phase = Phase::kIdle;
    d.buf.clear();
    d.buf_pos = d.buf_len = 0;
    d.sectors_left = 0;
    d.error = 0x01;
    d.sector_count = 0x01;
    d.lba_lo = 0x01;
    if (d.atapi) {
        d.lba_mid = 0x14;
        d.lba_hi = 0xEB;
        d.status = 0x00;
    } else {
        d.lba_mid = 0x00;
        d.lba_hi = 0x00;
        d.status = d.present ? static_cast<uint8_t>(kIdeDrdy | kIdeDsc) : 0x00u;
    }
}

void Ide::abort(Drive& d) {
    d.phase = Phase::kIdle;
    d.error = kIdeAbrt;
    d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc | kIdeErr);
    _irq = true;
}

void Ide::put_ata_str(uint16_t* words, size_t start, size_t count, const char* s) {
    const size_t len = strlen(s);
    for (size_t i = 0; i < count; ++i) {
        const uint8_t hi = i * 2u < len ? static_cast<uint8_t>(s[i * 2u]) : static_cast<uint8_t>(' ');
        const uint8_t lo = i * 2u + 1u < len ? static_cast<uint8_t>(s[i * 2u + 1u]) : static_cast<uint8_t>(' ');
        words[start + i] = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
    }
}

void Ide::identify(Drive& d, bool packet) {
    uint16_t w[256]{};
    if (packet) {
        w[0] = 0x8580u; // ATAPI, CD-ROM (5), removable, 12-byte packet
        put_ata_str(w, 10, 10, "VRTL-CD000001");
        put_ata_str(w, 23, 4, "1.0");
        put_ata_str(w, 27, 20, "VRTL VIRTUAL ATAPI CD-ROM");
        w[49] = 0x0200u; // LBA supported
        w[80] = 0x003Eu; // ATA/ATAPI-1..5
    } else {
        w[0] = 0x0040u; // fixed disk
        w[1] = static_cast<uint16_t>(d.cyls);
        w[3] = static_cast<uint16_t>(d.heads);
        w[6] = static_cast<uint16_t>(d.spt);
        put_ata_str(w, 10, 10, "VRTL-HD000001");
        put_ata_str(w, 23, 4, "1.0");
        put_ata_str(w, 27, 20, "VRTL VIRTUAL ATA DISK");
        w[47] = 0x8010u; // max 16 sectors per multiple
        w[49] = 0x0200u; // LBA supported
        w[53] = 0x0003u; // words 54..58 valid
        w[54] = static_cast<uint16_t>(d.cyls);
        w[55] = static_cast<uint16_t>(d.heads);
        w[56] = static_cast<uint16_t>(d.spt);
        const uint32_t chs_total = d.cyls * d.heads * d.spt;
        w[57] = static_cast<uint16_t>(chs_total & 0xFFFFu);
        w[58] = static_cast<uint16_t>(chs_total >> 16);
        w[59] = static_cast<uint16_t>(0x0100u | d.multi_sectors);
        const uint32_t lba28 = d.sectors > 0x0FFFFFFFull ? 0x0FFFFFFFu : static_cast<uint32_t>(d.sectors);
        w[60] = static_cast<uint16_t>(lba28 & 0xFFFFu);
        w[61] = static_cast<uint16_t>(lba28 >> 16);
        w[80] = 0x007Eu; // ATA-1..6
        w[83] = 0x4400u; // LBA48 supported
        w[86] = 0x0400u; // LBA48 enabled
        w[100] = static_cast<uint16_t>(d.sectors & 0xFFFFu);
        w[101] = static_cast<uint16_t>((d.sectors >> 16) & 0xFFFFu);
        w[102] = static_cast<uint16_t>((d.sectors >> 32) & 0xFFFFu);
        w[103] = static_cast<uint16_t>((d.sectors >> 48) & 0xFFFFu);
    }
    d.buf.resize(kAtaSector);
    for (uint32_t i = 0; i < 256; ++i) abi::wr_le16(d.buf.data() + i * 2u, w[i]);
    d.buf_pos = 0, d.buf_len = kAtaSector;
    d.sectors_left = 0;
    d.phase = Phase::kPioIn;
    d.error = 0;
    d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc | kIdeDrq);
    _irq = true;
}

void Ide::load_ata_chunk(Drive& d) {
    const uint32_t n = d.sectors_left < d.chunk_sectors ? static_cast<uint32_t>(d.sectors_left) : d.chunk_sectors;
    const size_t bytes = size_t{n} * kAtaSector;
    d.buf.assign(bytes, 0);
    if (d.cur_lba < d.sectors) {
        const uint64_t avail = d.sectors - d.cur_lba;
        const uint32_t rd_secs = n < avail ? n : static_cast<uint32_t>(avail);
        const size_t rd_bytes = size_t{rd_secs} * kAtaSector;
        const off_t base_off = static_cast<off_t>(d.cur_lba * kAtaSector);
        size_t got = 0;
        while (got < rd_bytes) {
            const ssize_t r = pread(d.fd, d.buf.data() + got, rd_bytes - got, base_off + static_cast<off_t>(got));
            if (r < 0) {
                if (errno == EINTR) continue;
                return abort(d);
            }
            if (r == 0) break;
            got += static_cast<size_t>(r);
        }
    }
    d.buf_pos = 0;
    d.buf_len = bytes;
    d.cur_lba += n;
    d.sectors_left -= n;
    d.phase = Phase::kPioIn;
    d.error = 0;
    d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc | kIdeDrq);
    _irq = true;
}

void Ide::start_ata_rw(Drive& d, bool write, bool lba48, bool multiple) {
    if (d.atapi || (write && d.read_only)) return abort(d);
    uint64_t lba = 0, count = 0;
    if (lba48) {
        count = (static_cast<uint64_t>(d.hob_sector_count) << 8) | d.sector_count;
        if (!count) count = 65536u;
        lba = uint64_t{d.lba_lo} | (uint64_t{d.lba_mid} << 8) | (uint64_t{d.lba_hi} << 16) |
              (uint64_t{d.hob_lba_lo} << 24) | (uint64_t{d.hob_lba_mid} << 32) | (uint64_t{d.hob_lba_hi} << 40);
    } else {
        count = d.sector_count ? d.sector_count : 256u;
        if (d.drive_head & 0x40u) { // LBA28
            lba = uint64_t{d.lba_lo} | (uint64_t{d.lba_mid} << 8) | (uint64_t{d.lba_hi} << 16) | (uint64_t{d.drive_head & 0x0Fu} << 24);
        } else { // CHS
            const uint32_t cyl = static_cast<uint32_t>(d.lba_mid) | (static_cast<uint32_t>(d.lba_hi) << 8);
            const uint32_t head = d.drive_head & 0x0Fu;
            const uint32_t sec = d.lba_lo;
            if (!sec || sec > d.spt || head >= d.heads) return abort(d);
            lba = (uint64_t{cyl} * d.heads + head) * d.spt + (sec - 1u);
        }
    }
    if (lba >= d.sectors || count > d.sectors - lba) return abort(d);
    d.cur_lba = lba;
    d.sectors_left = count;
    d.chunk_sectors = multiple ? (d.multi_sectors ? d.multi_sectors : 1u) : 1u;
    if (!write) {
        load_ata_chunk(d);
    } else {
        const uint32_t n = d.sectors_left < d.chunk_sectors ? static_cast<uint32_t>(d.sectors_left) : d.chunk_sectors;
        d.buf.assign(size_t{n} * kAtaSector, 0);
        d.buf_pos = 0;
        d.buf_len = size_t{n} * kAtaSector;
        d.phase = Phase::kPioOut;
        d.error = 0;
        d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc | kIdeDrq);
    }
}

void Ide::start_atapi_in(Drive& d, const uint8_t* data, size_t len) {
    if (!len) {
        d.phase = Phase::kIdle;
        d.sector_count = 0x03; // CoD=1, IO=1
        d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc);
        _irq = true;
        return;
    }
    const size_t padded = (len + 1u) & ~size_t{1u};
    d.buf.assign(padded, 0);
    memcpy(d.buf.data(), data, len);
    d.buf_pos = 0;
    d.buf_len = padded;
    d.sectors_left = 0;
    d.phase = Phase::kAtapiIn;
    d.sector_count = 0x02; // CoD=0, IO=1
    d.lba_mid = static_cast<uint8_t>(len & 0xFFu);
    d.lba_hi = static_cast<uint8_t>((len >> 8) & 0xFFu);
    d.error = 0;
    d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc | kIdeDrq);
    _irq = true;
}

void Ide::load_atapi_chunk(Drive& d) {
    uint32_t max_sec = d.atapi_limit / kAtapiSector;
    if (!max_sec) max_sec = 1u;
    const uint32_t n = d.sectors_left < max_sec ? static_cast<uint32_t>(d.sectors_left) : max_sec;
    const size_t bytes = size_t{n} * kAtapiSector;
    d.buf.assign(bytes, 0);
    if (d.cur_lba < d.sectors) {
        const uint64_t avail = d.sectors - d.cur_lba;
        const uint32_t rd_secs = n < avail ? n : static_cast<uint32_t>(avail);
        const size_t rd_bytes = size_t{rd_secs} * kAtapiSector;
        const off_t base_off = static_cast<off_t>(d.cur_lba * kAtapiSector);
        size_t got = 0;
        while (got < rd_bytes) {
            const ssize_t r = pread(d.fd, d.buf.data() + got, rd_bytes - got, base_off + static_cast<off_t>(got));
            if (r < 0) {
                if (errno == EINTR) continue;
                d.sense_key = 0x03, d.sense_asc = 0x11; // medium error: unrecovered read error
                d.phase = Phase::kIdle;
                d.sector_count = 0x03;
                d.error = static_cast<uint8_t>((d.sense_key << 4) | kIdeAbrt);
                d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc | kIdeErr);
                _irq = true;
                return;
            }
            if (r == 0) break;
            got += static_cast<size_t>(r);
        }
    }
    d.buf_pos = 0;
    d.buf_len = bytes;
    d.cur_lba += n;
    d.sectors_left -= n;
    d.phase = Phase::kAtapiIn;
    d.sector_count = 0x02;
    d.lba_mid = static_cast<uint8_t>(bytes & 0xFFu);
    d.lba_hi = static_cast<uint8_t>((bytes >> 8) & 0xFFu);
    d.error = 0;
    d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc | kIdeDrq);
    _irq = true;
}

void Ide::exec_atapi(Drive& d) {
    const uint8_t* cdb = d.buf.data();
    const uint8_t op = cdb[0];
    switch (op) {
    case 0x00: // TEST UNIT READY
    case 0x1B: // START STOP UNIT
    case 0x1E: // PREVENT/ALLOW MEDIUM REMOVAL
        d.sense_key = d.sense_asc = d.sense_ascq = 0;
        start_atapi_in(d, nullptr, 0);
        return;
    case 0x03: { // REQUEST SENSE
        uint8_t sense[18]{};
        sense[0] = 0x70;
        sense[2] = d.sense_key;
        sense[7] = 10;
        sense[12] = d.sense_asc;
        sense[13] = d.sense_ascq;
        const size_t alloc = cdb[4] < sizeof(sense) ? cdb[4] : sizeof(sense);
        d.sense_key = d.sense_asc = d.sense_ascq = 0;
        start_atapi_in(d, sense, alloc);
        return;
    }
    case 0x12: { // INQUIRY
        uint8_t inq[36]{};
        inq[0] = 0x05; // CD-ROM
        inq[1] = 0x80; // removable
        inq[2] = 0x00;
        inq[3] = 0x21; // ATAPI response format
        inq[4] = 31;
        memcpy(inq + 8, "VRTL    ", 8);
        memcpy(inq + 16, "ATAPI CD-ROM    ", 16);
        memcpy(inq + 32, "1.0 ", 4);
        const size_t alloc = cdb[4] < sizeof(inq) ? cdb[4] : sizeof(inq);
        start_atapi_in(d, inq, alloc);
        return;
    }
    case 0x25: { // READ CAPACITY(10)
        uint8_t cap[8]{};
        const uint32_t last = d.sectors ? static_cast<uint32_t>(d.sectors - 1u) : 0u;
        put_be32(cap, last);
        put_be32(cap + 4, kAtapiSector);
        start_atapi_in(d, cap, sizeof(cap));
        return;
    }
    case 0x28: // READ(10)
    case 0xA8: { // READ(12)
        const uint32_t lba = be32(cdb + 2);
        const uint32_t count = op == 0x28 ? be16(cdb + 7) : be32(cdb + 6);
        if (!count) return start_atapi_in(d, nullptr, 0);
        if (uint64_t{lba} + count > d.sectors) {
            d.sense_key = 0x05, d.sense_asc = 0x21, d.sense_ascq = 0x00; // LBA out of range
            d.phase = Phase::kIdle;
            d.error = static_cast<uint8_t>((d.sense_key << 4) | kIdeAbrt);
            d.sector_count = 0x03;
            d.status = static_cast<uint8_t>(kIdeDrdy | kIdeErr);
            _irq = true;
            return;
        }
        d.cur_lba = lba;
        d.sectors_left = count;
        load_atapi_chunk(d);
        return;
    }
    case 0x43: { // READ TOC
        const bool msf = (cdb[1] & 0x02u) != 0;
        const size_t alloc = be16(cdb + 7);
        uint8_t toc[20]{};
        put_be16(toc, 18); // data length
        toc[2] = 1;        // first track
        toc[3] = 1;        // last track
        // Track 1 descriptor
        toc[5] = 0x14; // data track
        toc[6] = 1;
        if (msf) toc[9] = 0, toc[10] = 2, toc[11] = 0; // 00:02:00
        // Lead-out (0xAA) descriptor
        toc[13] = 0x14;
        toc[14] = 0xAA;
        const uint32_t end_lba = static_cast<uint32_t>(d.sectors);
        if (msf) {
            const uint32_t frames = end_lba + 150u;
            toc[17] = static_cast<uint8_t>(frames / (60u * 75u));
            toc[18] = static_cast<uint8_t>((frames / 75u) % 60u);
            toc[19] = static_cast<uint8_t>(frames % 75u);
        } else {
            put_be32(toc + 16, end_lba);
        }
        start_atapi_in(d, toc, alloc < sizeof(toc) ? alloc : sizeof(toc));
        return;
    }
    case 0x5A: { // MODE SENSE(10)
        const uint8_t page = cdb[2] & 0x3Fu;
        const size_t alloc = be16(cdb + 7);
        uint8_t mode[34]{};
        size_t len = 8;
        mode[2] = 0x70; // door closed, medium present
        if (page == 0x2Au || page == 0x3Fu) {
            mode[8] = 0x2A;
            mode[9] = 24;
            mode[10] = 0x01; // CD-R read
            mode[12] = 0x01; // audio play
            put_be16(mode + 16, 706); // 4x max speed
            put_be16(mode + 22, 706); // current speed
            len = 34;
        }
        put_be16(mode, static_cast<uint16_t>(len - 2u));
        start_atapi_in(d, mode, alloc < len ? alloc : len);
        return;
    }
    default:
        d.sense_key = 0x05, d.sense_asc = 0x20, d.sense_ascq = 0x00; // Illegal Request / Invalid Command
        d.phase = Phase::kIdle;
        d.error = static_cast<uint8_t>((d.sense_key << 4) | kIdeAbrt);
        d.sector_count = 0x03;
        d.status = static_cast<uint8_t>(kIdeDrdy | kIdeErr);
        _irq = true;
        return;
    }
}

void Ide::exec_command(Drive& d, uint8_t cmd) {
    if (!d.present) return;
    _irq = false;
    switch (cmd) {
    case 0x08: // ATAPI DEVICE RESET
        if (!d.atapi) return abort(d);
        reset_drive(d);
        return;
    case 0x20: case 0x21: return start_ata_rw(d, false, false, false);
    case 0x24: return start_ata_rw(d, false, true, false);
    case 0x30: case 0x31: return start_ata_rw(d, true, false, false);
    case 0x34: return start_ata_rw(d, true, true, false);
    case 0x90: // EXECUTE DEVICE DIAGNOSTIC
        reset_drive(_drives[0]);
        if (_drives[1].present) reset_drive(_drives[1]);
        _irq = true;
        return;
    case 0x91: // INITIALIZE DEVICE PARAMETERS
        if (d.atapi) return abort(d);
        if (d.sector_count) d.spt = d.sector_count;
        d.heads = (d.drive_head & 0x0Fu) + 1u;
        d.error = 0;
        d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc);
        _irq = true;
        return;
    case 0xA0: // ATAPI PACKET
        if (!d.atapi) return abort(d);
        d.atapi_limit = static_cast<uint16_t>(d.lba_mid | (static_cast<uint16_t>(d.lba_hi) << 8));
        if (!d.atapi_limit) d.atapi_limit = 0xFFFEu;
        d.atapi_limit &= static_cast<uint16_t>(~1u);
        d.buf.assign(12, 0);
        d.buf_pos = 0, d.buf_len = 12;
        d.phase = Phase::kAtapiCmd;
        d.sector_count = 0x01; // CoD=1, IO=0
        d.error = 0;
        d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDrq);
        return;
    case 0xA1: // IDENTIFY PACKET DEVICE
        if (!d.atapi) return abort(d);
        return identify(d, true);
    case 0xC4: return start_ata_rw(d, false, false, true);
    case 0xC5: return start_ata_rw(d, true, false, true);
    case 0xC6: // SET MULTIPLE MODE
        if (d.atapi) return abort(d);
        if (d.sector_count > 16u || (d.sector_count && (d.sector_count & (d.sector_count - 1u)) != 0)) return abort(d);
        d.multi_sectors = d.sector_count ? d.sector_count : 1u;
        d.error = 0;
        d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc);
        _irq = true;
        return;
    case 0xE7: case 0xEA: // FLUSH CACHE / EXT
    case 0xEF: // SET FEATURES
        d.error = 0;
        d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc);
        _irq = true;
        return;
    case 0xEC: // IDENTIFY DEVICE
        if (d.atapi) {
            reset_drive(d);
            return abort(d);
        }
        return identify(d, false);
    default: return abort(d);
    }
}

void Ide::finish_pio(Drive& d) {
    switch (d.phase) {
    case Phase::kPioIn:
        if (d.sectors_left > 0) load_ata_chunk(d);
        else d.phase = Phase::kIdle, d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc);
        break;
    case Phase::kPioOut: {
        const uint32_t n = static_cast<uint32_t>(d.buf_len / kAtaSector);
        if (!d.read_only && d.cur_lba < d.sectors) {
            const uint64_t avail = d.sectors - d.cur_lba;
            const uint32_t wr_secs = n < avail ? n : static_cast<uint32_t>(avail);
            const size_t wr_bytes = size_t{wr_secs} * kAtaSector;
            const off_t base_off = static_cast<off_t>(d.cur_lba * kAtaSector);
            size_t put = 0;
            while (put < wr_bytes) {
                const ssize_t w = pwrite(d.fd, d.buf.data() + put, wr_bytes - put, base_off + static_cast<off_t>(put));
                if (w < 0) {
                    if (errno == EINTR) continue;
                    return abort(d);
                }
                if (w == 0) return abort(d);
                put += static_cast<size_t>(w);
            }
        }
        d.cur_lba += n;
        d.sectors_left = d.sectors_left > n ? d.sectors_left - n : 0;
        _irq = true;
        if (d.sectors_left > 0) {
            const uint32_t next = d.sectors_left < d.chunk_sectors ? static_cast<uint32_t>(d.sectors_left) : d.chunk_sectors;
            d.buf.assign(size_t{next} * kAtaSector, 0);
            d.buf_pos = 0, d.buf_len = size_t{next} * kAtaSector;
            d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc | kIdeDrq);
        } else {
            d.phase = Phase::kIdle;
            d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc);
        }
        break;
    }
    case Phase::kAtapiCmd:
        exec_atapi(d);
        break;
    case Phase::kAtapiIn:
        if (d.sectors_left > 0) {
            load_atapi_chunk(d);
        } else {
            d.phase = Phase::kIdle;
            d.sector_count = 0x03; // CoD=1, IO=1
            d.status = static_cast<uint8_t>(kIdeDrdy | kIdeDsc);
            _irq = true;
        }
        break;
    default: break;
    }
}

bool Ide::io(uint16_t port, bool in, uint32_t size, uint32_t& v) {
    if (!has(port)) return false;
    Drive& d = _drives[_drive];
    if (port == kCtrlPort) {
        if (in) {
            v = !d.present ? 0x00u : (_devctl & 0x04u) ? kIdeBsy : d.status;
        } else {
            const uint8_t prev = _devctl;
            _devctl = static_cast<uint8_t>(v);
            if ((prev & 0x04u) && !(_devctl & 0x04u)) { // falling edge of SRST
                _irq = false;
                reset_drive(_drives[0]);
                reset_drive(_drives[1]);
                _drive = 0;
            }
        }
        return true;
    }

    const uint16_t reg = static_cast<uint16_t>(port - kCmdBase);
    if (reg == 0) { // Data port (8/16/32-bit PIO)
        const uint32_t n = size > 4u ? 4u : size;
        const size_t lim = d.buf_len < d.buf.size() ? d.buf_len : d.buf.size();
        if (in) {
            v = 0;
            if ((d.phase == Phase::kPioIn || d.phase == Phase::kAtapiIn) && d.buf_pos < lim) {
                for (uint32_t i = 0; i < n && d.buf_pos < lim; ++i)
                    v |= static_cast<uint32_t>(d.buf[d.buf_pos++]) << (i * 8u);
                if (d.buf_pos >= lim) finish_pio(d);
            }
        } else if ((d.phase == Phase::kPioOut || d.phase == Phase::kAtapiCmd) && d.buf_pos < lim) {
            for (uint32_t i = 0; i < n && d.buf_pos < lim; ++i)
                d.buf[d.buf_pos++] = static_cast<uint8_t>(v >> (i * 8u));
            if (d.buf_pos >= lim) finish_pio(d);
        }
        return true;
    }

    const uint8_t b = static_cast<uint8_t>(v);
    if (in) {
        if (!d.present) {
            v = 0x00u;
            return true;
        }
        const bool hob = (_devctl & 0x80u) != 0;
        switch (reg) {
        case 1: v = d.error; break;
        case 2: v = hob ? d.hob_sector_count : d.sector_count; break;
        case 3: v = hob ? d.hob_lba_lo : d.lba_lo; break;
        case 4: v = hob ? d.hob_lba_mid : d.lba_mid; break;
        case 5: v = hob ? d.hob_lba_hi : d.lba_hi; break;
        case 6: v = d.drive_head; break;
        case 7:
            _irq = false;
            v = (_devctl & 0x04u) ? kIdeBsy : d.status;
            break;
        default: v = 0xFFu; break;
        }
    } else {
        switch (reg) {
        case 1:
            for (Drive& dr : _drives) dr.hob_features = dr.features, dr.features = b;
            break;
        case 2:
            for (Drive& dr : _drives) dr.hob_sector_count = dr.sector_count, dr.sector_count = b;
            break;
        case 3:
            for (Drive& dr : _drives) dr.hob_lba_lo = dr.lba_lo, dr.lba_lo = b;
            break;
        case 4:
            for (Drive& dr : _drives) dr.hob_lba_mid = dr.lba_mid, dr.lba_mid = b;
            break;
        case 5:
            for (Drive& dr : _drives) dr.hob_lba_hi = dr.lba_hi, dr.lba_hi = b;
            break;
        case 6:
            _drive = static_cast<uint8_t>((b >> 4) & 1u);
            for (Drive& dr : _drives) dr.drive_head = static_cast<uint8_t>(b | 0xA0u);
            break;
        case 7:
            exec_command(_drives[_drive], b);
            break;
        default: break;
        }
    }
    return true;
}

// --- NEC 765 Floppy Disk Controller ---

void Fdc::attach_floppy(int drive, int fd, uint64_t bytes, bool read_only) {
    if (drive < 0 || drive > 1) return;
    Drive& d = _drives[drive];
    d = {};
    if (fd < 0) return;
    d.present = true;
    d.read_only = read_only;
    d.fd = fd;
    d.bytes = bytes;
    d.sectors = bytes / kAtaSector;
    if (bytes <= 368'640u) d.cyls = 40, d.heads = 2, d.spt = 9;       // 360 KiB
    else if (bytes <= 737'280u) d.cyls = 80, d.heads = 2, d.spt = 9;  // 720 KiB
    else if (bytes <= 1'228'800u) d.cyls = 80, d.heads = 2, d.spt = 15; // 1.2 MiB
    else if (bytes <= 1'474'560u) d.cyls = 80, d.heads = 2, d.spt = 18; // 1.44 MiB
    else d.cyls = 80, d.heads = 2, d.spt = 36;                        // 2.88 MiB
}

void Fdc::reset() {
    _cmd_len = _cmd_need = 0;
    _res_pos = _res_len = 0;
    _sense_head = 0;
    _sense_count = 4;
    for (uint8_t i = 0; i < 4u; ++i) _sense[i] = {static_cast<uint8_t>(0xC0u | i), 0};
    for (Drive& d : _drives) d.cyl = 0;
    _irq = true;
}

uint8_t Fdc::expected_params(uint8_t cmd) const {
    switch (cmd & 0x1Fu) {
    case 0x03: return 2; // SPECIFY
    case 0x04: return 1; // SENSE DRIVE STATUS
    case 0x05: return 8; // WRITE DATA
    case 0x06: return 8; // READ DATA
    case 0x07: return 1; // RECALIBRATE
    case 0x08: return 0; // SENSE INTERRUPT STATUS
    case 0x0A: return 1; // READ ID
    case 0x0F: return 2; // SEEK
    case 0x10: return 0; // VERSION
    default: return 0;
    }
}

void Fdc::rw_sectors(Dma& dma, bool write) {
    const bool mt = (_cmd[0] & 0x80u) != 0;
    const uint8_t drv = _cmd[1] & 0x03u;
    uint8_t c = _cmd[2], h = _cmd[3], r = _cmd[4];
    const uint8_t n = _cmd[5], eot = _cmd[6];
    const uint32_t sec_bytes = n <= 6u ? (128u << n) : 512u;

    uint8_t st0 = static_cast<uint8_t>((h << 2) | drv), st1 = 0, st2 = 0;
    if (drv >= 2u || !_drives[drv].present) {
        st0 |= 0x48u; // abnormal termination + not ready
    } else if (write && _drives[drv].read_only) {
        st0 |= 0x40u;
        st1 |= 0x02u; // not writable
    } else {
        Drive& d = _drives[drv];
        d.cyl = c;
        std::vector<uint8_t> buf(sec_bytes);
        for (uint32_t done = 0; done < 64u; ++done) {
            if (r == 0 || h >= d.heads || r > d.spt) {
                st0 |= 0x40u, st1 |= 0x04u; // no data
                break;
            }
            const uint64_t lba = (uint64_t{c} * d.heads + h) * d.spt + (r - 1u);
            if (lba * sec_bytes + sec_bytes > d.bytes) {
                st0 |= 0x40u, st1 |= 0x04u;
                break;
            }
            const off_t off = static_cast<off_t>(lba * sec_bytes);
            if (!write) {
                memset(buf.data(), 0, sec_bytes);
                size_t got = 0;
                bool io_err = false;
                while (got < sec_bytes) {
                    const ssize_t rr = pread(d.fd, buf.data() + got, sec_bytes - got, off + static_cast<off_t>(got));
                    if (rr < 0) {
                        if (errno == EINTR) continue;
                        io_err = true;
                        break;
                    }
                    if (rr == 0) break;
                    got += static_cast<size_t>(rr);
                }
                if (io_err) {
                    st0 |= 0x40u, st1 |= 0x20u; // data error
                    break;
                }
                const uint32_t moved = dma.write(kDmaChannel, buf.data(), sec_bytes);
                if (moved == 0) break; // DMA already at TC from previous sector
                if (moved < sec_bytes) {
                    if (r < eot) ++r;
                    break;
                }
            } else {
                const uint32_t moved = dma.read(kDmaChannel, buf.data(), sec_bytes);
                if (moved == 0) break;
                size_t put = 0;
                bool io_err = false;
                while (put < moved) {
                    const ssize_t ww = pwrite(d.fd, buf.data() + put, moved - put, off + static_cast<off_t>(put));
                    if (ww < 0) {
                        if (errno == EINTR) continue;
                        io_err = true;
                        break;
                    }
                    if (ww == 0) { io_err = true; break; }
                    put += static_cast<size_t>(ww);
                }
                if (io_err) {
                    st0 |= 0x40u, st1 |= 0x20u;
                    break;
                }
                if (moved < sec_bytes) {
                    if (r < eot) ++r;
                    break;
                }
            }
            if (r < eot) {
                ++r;
            } else if (mt && h == 0 && d.heads > 1u) {
                h = 1, r = 1;
            } else {
                r = 1;
                if (mt && h == 1) h = 0, ++c;
                else if (!mt) ++c;
                break;
            }
        }
    }

    _res_pos = _res_len = 0;
    push_res(st0), push_res(st1), push_res(st2);
    push_res(c), push_res(h), push_res(r), push_res(n);
    _irq = true;
}

void Fdc::exec_command(Dma& dma) {
    _res_pos = _res_len = 0;
    const uint8_t op = _cmd[0] & 0x1Fu;
    switch (op) {
    case 0x03: // SPECIFY
        break;
    case 0x04: { // SENSE DRIVE STATUS
        const uint8_t drv = _cmd[1] & 0x03u, hd = (_cmd[1] >> 2) & 1u;
        uint8_t st3 = static_cast<uint8_t>(0x20u | (hd << 2) | drv);
        if (drv < 2u && _drives[drv].present) {
            if (_drives[drv].read_only) st3 |= 0x40u;
            if (_drives[drv].cyl == 0) st3 |= 0x10u;
            if (_drives[drv].heads > 1u) st3 |= 0x08u;
        }
        push_res(st3);
        break;
    }
    case 0x05: rw_sectors(dma, true); break;
    case 0x06: rw_sectors(dma, false); break;
    case 0x07: { // RECALIBRATE
        const uint8_t drv = _cmd[1] & 0x03u;
        uint8_t st0 = static_cast<uint8_t>(0x20u | drv);
        if (drv < 2u && _drives[drv].present) _drives[drv].cyl = 0;
        else st0 |= 0x50u;
        if (_sense_count < 8u) _sense[(_sense_head + _sense_count++) & 7u] = {st0, 0};
        _irq = true;
        break;
    }
    case 0x08: // SENSE INTERRUPT STATUS
        if (_sense_count > 0) {
            const Sense s = _sense[_sense_head];
            _sense_head = static_cast<uint8_t>((_sense_head + 1u) & 7u);
            --_sense_count;
            push_res(s.st0), push_res(s.pcn);
            if (_sense_count == 0) _irq = false;
        } else {
            _irq = false;
            push_res(0x80u);
        }
        break;
    case 0x0A: { // READ ID
        const uint8_t drv = _cmd[1] & 0x03u, hd = (_cmd[1] >> 2) & 1u;
        const uint8_t cyl = drv < 2u ? _drives[drv].cyl : 0u;
        push_res(static_cast<uint8_t>((hd << 2) | drv)), push_res(0), push_res(0);
        push_res(cyl), push_res(hd), push_res(1), push_res(2);
        _irq = true;
        break;
    }
    case 0x0F: { // SEEK
        const uint8_t drv = _cmd[1] & 0x03u, hd = (_cmd[1] >> 2) & 1u, ncn = _cmd[2];
        uint8_t st0 = static_cast<uint8_t>(0x20u | (hd << 2) | drv);
        if (drv < 2u && _drives[drv].present) _drives[drv].cyl = ncn;
        else st0 |= 0x48u;
        if (_sense_count < 8u) _sense[(_sense_head + _sense_count++) & 7u] = {st0, ncn};
        _irq = true;
        break;
    }
    case 0x10: // VERSION (82077AA / enhanced NEC 765)
        push_res(0x90u);
        break;
    default:
        push_res(0x80u); // invalid command
        break;
    }
}

bool Fdc::io(uint16_t port, bool in, uint8_t& v, Dma& dma) {
    if (!has(port)) return false;
    switch (port) {
    case 0x3F2: // DOR
        if (in) {
            v = _dor;
        } else {
            const uint8_t prev = _dor;
            _dor = v;
            if (!(prev & 0x04u) && (_dor & 0x04u)) reset();
            else if (!(_dor & 0x04u)) _irq = false, _cmd_len = _cmd_need = _res_pos = _res_len = 0;
        }
        return true;
    case 0x3F4: // MSR (read) / DSR (write)
        if (in) {
            uint8_t msr = 0x80u; // RQM = ready
            if (_res_pos < _res_len) msr |= 0x50u; // DIO | CB
            else if (_cmd_len > 0) msr |= 0x10u;   // CB
            v = msr;
        } else if (v & 0x80u) {
            reset();
        }
        return true;
    case 0x3F5: // FIFO
        if (in) {
            if (_res_pos < _res_len) {
                v = _res[_res_pos++];
                if (_res_pos >= _res_len) _res_pos = _res_len = 0, _irq = false;
            } else {
                v = 0;
            }
        } else {
            if (_res_pos < _res_len) _res_pos = _res_len = 0; // abort unread result
            if (_cmd_len == 0) {
                _cmd[0] = v;
                _cmd_len = 1;
                _cmd_need = static_cast<uint8_t>(1u + expected_params(v));
            } else if (_cmd_len < sizeof(_cmd)) {
                _cmd[_cmd_len++] = v;
            }
            if (_cmd_len >= _cmd_need) {
                exec_command(dma);
                _cmd_len = _cmd_need = 0;
            }
        }
        return true;
    case 0x3F7: // DIR (read) / CCR (write)
        if (in) v = 0x00u; // disk not changed
        else _ccr = v;
        return true;
    default: return false;
    }
}

} // namespace vrtl
