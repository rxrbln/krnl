// Raw NAND flash: identification, pages with ECC, bad blocks, program and erase, for any controller
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/flash.h"
#include "abi/ring.h"
#include "common/vec.h"

namespace blk::nand {

constexpr uint32_t kSectorBytes = 512u; // of the block view, and of what one bit of PageResult::failed stands for

struct EccCode {
    uint32_t step, strength, bytes; // data bytes, bits corrected in them, ECC bytes
};

struct Geometry {
    uint8_t  id[8]{};
    uint32_t id_len = 0;
    char     model[21]{};
    uint32_t page_bytes = 0, oob_bytes = 0, pages_per_block = 0, blocks = 0;
    uint32_t bits_per_cell = 1;
    uint32_t need_strength = 0, need_step = 0; // bits per bytes the maker asks for, 0: unknown
    uint32_t read_modes = 1;                   // with the normal one
    bool     scrambling = false;               // wants randomized data
    bool     mark_second = false, mark_last = false, mark_first = true; // pages of a block with its marker

    uint32_t block_bytes() const { return page_bytes * pages_per_block; }
    uint64_t bytes() const { return uint64_t{block_bytes()} * blocks; }
    bool     plausible() const;
    bool     served_by(const EccCode& c) const; // corrects as much as the maker asks for
    bool     own_ecc_on() const;                // the chip has an ECC, which takes parts of the OOB, and uses it
};

// Parameter pages and ID bytes; false if they do not describe a chip
constexpr uint32_t kOnfiBytes = 256u, kJedecBytes = 512u, kParamCopies = 3u;
bool decode_onfi(const uint8_t* copies, Geometry& g, uint32_t* extended_at, uint32_t* extended_bytes);
bool decode_onfi_extended(const uint8_t* page, uint32_t bytes, Geometry& g);
bool decode_jedec(const uint8_t* copies, Geometry& g);
bool decode_id(Geometry& g, bool jedec_id);
void decode_maker(Geometry& g); // what depends on the maker and not on how the chip was identified
const char* maker_name(uint8_t id);

constexpr uint8_t kStatusFail = 1u << 0, kStatusReady = 1u << 6, kStatusUnprotected = 1u << 7;
constexpr int32_t kUncorrectable = -1, kEccTimeout = -2;

struct PageResult {
    bool     ok = false;    // the chip and the controller answered
    uint64_t failed = 0;    // sectors of the page whose data is not known
    uint32_t corrected = 0; // bits
    uint32_t worst = 0;     // most of them in one step
};

// What a controller driver provides: bus cycles of the one chip and WP#
class Controller {
public:
    virtual void select(bool) {}
    virtual void command(uint8_t) {}
    virtual void address(uint8_t) {}
    virtual void read(uint8_t*, uint32_t) {}
    virtual void write(const uint8_t*, uint32_t) {}
    virtual void delay_ns(uint32_t) {}
    // Reads the status, which the chip gives now, until it says ready, for at most so many ms; R/B# may tell when to look.
    virtual bool wait_ready(uint32_t) { return false; }
    virtual bool protect(bool) { return false; }        // WP#
    virtual bool has_protect() const { return true; }   // false: WP# is high for good, protect() does nothing

protected:
    ~Controller() = default;
};

// Protects the steps of a page: the engine of a controller, or software
class Ecc {
public:
    const EccCode code;

    // Bits corrected in the data, kUncorrectable or kEccTimeout, which leave it as it is
    virtual int32_t correct(uint8_t* data, const uint8_t* ecc) = 0;
    virtual bool calculate(const uint8_t* data, uint8_t* ecc) = 0;

protected:
    explicit constexpr Ecc(const EccCode& c) : code(c) {}
    ~Ecc() = default;
};

// The software code for the chip, null if there is none that corrects enough
Ecc* soft_ecc(const Geometry& g);

// Zero bits, counted up to just over `limit`
uint32_t zero_bits(const uint8_t* p, uint32_t bytes, uint32_t limit);

class Chip {
public:
    explicit Chip(Controller& c) : _c(c) {}

    bool identify();
    // `certain`: the other software of the board is known to place this code the same way on a chip like this one
    bool start(Ecc& ecc, uint32_t boot_blocks, bool certain);

    const Geometry& geometry() const { return _g; }
    uint32_t pages() const { return _g.blocks * _g.pages_per_block; }
    uint32_t block_of(uint32_t page) const { return page / _g.pages_per_block; }
    uint64_t all_sectors() const { return ~uint64_t{0} >> (64u - _g.page_bytes / kSectorBytes); }
    uint32_t raw_bytes() const { return _g.page_bytes + _g.oob_bytes; }
    uint8_t  state(uint32_t block) const { return _state[block]; }
    bool     bad(uint32_t block) const { return (_state[block] & abi::kFlashWorn) != 0; } // factory bad has this bit, too
    uint32_t bad_blocks() const;
    size_t   tables() const { return _tables.size(); }
    bool     table_used(bool in_oob) const;
    bool     tables_differ() const { return _differ; } // those of the two kinds; a block that is bad in one is bad
    bool     writable() const { return _writable; }
    void     info(abi::FlashInfo& out) const;

    // A page with its errors corrected, or the last one again. The data lasts until the next call. The boot blocks have
    // a layout of their own: what is not erased there fails, and only read_raw() gives it.
    const uint8_t* read(uint32_t page, PageResult& result);
    bool read_raw(uint32_t page, uint8_t* page_and_oob);

    // The operations that change the flash, each on an explicit request only. They return abi::kErr* values: kErrPerm for
    // blocks that are bad, reserved or of the boot ROM, kErrExists if a page is not erased.
    int32_t erase(uint32_t block);
    int32_t program(uint32_t page, const uint8_t* data, bool raw);
    int32_t mark_bad(uint32_t block);

private:
    // Bad block tables at the end of the flash, a main one and its mirror: Linux on this board keeps the signature in the
    // data, U-Boot in the OOB.
    struct Table {
        uint32_t block;
        uint8_t  version;
        bool     mirror, in_oob, used;
    };
    // WP# high while it lives; everything that programs or erases asks for one.
    class Unlocked {
    public:
        explicit Unlocked(Chip& chip);
        ~Unlocked();
        Unlocked(const Unlocked&) = delete;
        Unlocked& operator=(const Unlocked&) = delete;
        bool ok() const { return _ok; }

    private:
        Chip& _chip;
        bool  _ok = false;
    };

    void    send_address(uint32_t page, uint32_t column);
    void    send_row(uint32_t page);
    bool    wait(uint32_t ms); // the chip is selected here and in status()
    uint8_t status();
    void    read_id(uint8_t at, uint8_t* out, uint32_t bytes);
    bool    read_parameters(uint8_t at, uint8_t* out, uint32_t bytes);
    bool    begin_read(uint32_t page, uint32_t column); // then data cycles until end_read()
    void    end_read() { _c.select(false); }
    bool    read_oob(uint32_t page, uint32_t at, uint8_t* out, uint32_t bytes);
    bool    set_feature(uint8_t at, uint32_t value);
    bool    read_ecc_page(uint32_t page, PageResult& result);
    template <typename Fn> bool marker_pages(uint32_t block, Fn fn); // until fn is false
    bool    marked_bad(uint32_t block, bool* bad);
    bool    scan_markers();
    bool    find_tables();
    bool    load_tables(bool* found);
    bool    read_table(const Table& t, usr::Vec<uint8_t>& out);
    uint32_t table_bytes(bool in_oob) const { return (in_oob ? 0u : kTableAt) + (_g.blocks + 3u) / 4u; }
    int32_t target(uint32_t block) const;
    int32_t erase_block(const Unlocked&, uint32_t block);
    int32_t program_page(const Unlocked&, uint32_t page, uint32_t column, const uint8_t* bytes, uint32_t len);
    bool    add_ecc(uint8_t* page_and_oob);
    int32_t write_table(const Unlocked&, Table& t, const usr::Vec<uint8_t>& content);
    void    pair_tables(bool in_oob);

    static constexpr uint32_t kTableAt = 5u; // of a table with its signature and version in the data

    Controller& _c;
    Geometry    _g;
    Ecc*        _ecc = nullptr;
    EccCode     _code{};
    uint32_t    _ecc_offset = 0, _boot_blocks = 0;
    uint32_t    _worst = 0, _worst_page = 0;
    bool        _writable = false, _differ = false;
    usr::Vec<uint8_t> _raw, _data, _state; // the last raw page, the last corrected one, the state of each block
    usr::Vec<Table>   _tables;
    uint32_t    _cached = ~0u; // page in _data
    PageResult  _cached_result;
    uint64_t    _corrected = 0, _failed = 0;
};

} // namespace blk::nand
