// Raw NAND flash: pages with ECC, bad blocks and their tables, program and erase
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/bch.h"
#include "nand/nand.h"

namespace blk::nand {
namespace {

// Linux include/linux/mtd/rawnand.h:62-125
constexpr uint8_t kCmdRead = 0x00, kCmdReadStart = 0x30, kCmdReadId = 0x90, kCmdParameters = 0xEC, kCmdReset = 0xFF, kCmdStatus = 0x70;
constexpr uint8_t kCmdProgram = 0x80, kCmdProgramStart = 0x10, kCmdErase = 0x60, kCmdEraseStart = 0xD0, kCmdSetFeatures = 0xEF;
constexpr uint8_t kFeatureReadRetry = 0x89; // nand_micron.c:53-55, include/linux/mtd/onfi.h:47
constexpr uint8_t kFeatureArray = 0x90;     // Micron: bit 3 turns on the chip's own ECC

// ONFI timing mode 0, the slowest (nand_timings.c:20-60): busy after a command, status or ID after its command or address,
// data after an address, WP# before a command
constexpr uint32_t kWbNs = 200u, kWhrNs = 120u, kAdlNs = 400u, kWwNs = 100u;
constexpr uint32_t kReadMs = 20u, kProgramMs = 400u, kEraseMs = 400u, kResetMs = 250u; // nand_base.c, PSEC_TO_MSEC and above

// Tables, nand_bbt.c:1261-1310: in the last blocks, 2 bits for each block with 11 for a good one
constexpr uint32_t kTableBlocks = 4u, kSignatureBytes = 4u, kOobSignatureAt = 8u, kOobVersionAt = 12u;
constexpr bool kNoYes[] = {false, true};
constexpr uint8_t kMainSignature[] = {'B', 'b', 't', '0'}, kMirrorSignature[] = {'1', 't', 'b', 'B'};

bool newer(uint8_t a, uint8_t b) { return static_cast<int8_t>(a - b) > 0; }
uint8_t table_entry(const uint8_t* t, uint32_t block) { return static_cast<uint8_t>(~t[block / 4u] >> (block % 4u * 2u) & 3u); }

// It fills the last bytes of the OOB, as that of U-Boot.
template <uint32_t T> class SoftEcc final : public Ecc {
public:
    constexpr SoftEcc() : Ecc({usr::bch::kStep, T, usr::bch::Code<T>::kBytes}) {}
    int32_t correct(uint8_t* data, const uint8_t* ecc) override { return usr::bch::kCode<T>.correct(data, ecc); }
    bool calculate(const uint8_t* data, uint8_t* ecc) override { return usr::bch::kCode<T>.encode(data, ecc), true; }
};
constinit SoftEcc<4> g_bch4;
constinit SoftEcc<8> g_bch8;

} // namespace

Ecc* soft_ecc(const Geometry& g) { return g.served_by(g_bch4.code) ? static_cast<Ecc*>(&g_bch4) : g.served_by(g_bch8.code) ? &g_bch8 : nullptr; }

uint32_t zero_bits(const uint8_t* p, uint32_t bytes, uint32_t limit) {
    uint32_t n = 0;
    for (uint32_t i = 0; i < bytes && n <= limit; ++i)
        if (p[i] != 0xFFu) n += static_cast<uint32_t>(__builtin_popcount(p[i] ^ 0xFFu));
    return n;
}

// --- bus cycles ---

void Chip::send_row(uint32_t page) {
    _c.address(static_cast<uint8_t>(page));
    _c.address(static_cast<uint8_t>(page >> 8));
    if (pages() > 0x10000u) _c.address(static_cast<uint8_t>(page >> 16));
}

void Chip::send_address(uint32_t page, uint32_t column) {
    _c.address(static_cast<uint8_t>(column));
    _c.address(static_cast<uint8_t>(column >> 8));
    send_row(page);
}

uint8_t Chip::status() {
    uint8_t s = 0;
    _c.command(kCmdStatus);
    _c.delay_ns(kWhrNs);
    _c.read(&s, 1u);
    return s;
}

bool Chip::wait(uint32_t ms) {
    _c.delay_ns(kWbNs);
    _c.command(kCmdStatus);
    _c.delay_ns(kWhrNs);
    return _c.wait_ready(ms);
}

void Chip::read_id(uint8_t at, uint8_t* out, uint32_t bytes) {
    _c.select(true);
    _c.command(kCmdReadId);
    _c.address(at);
    _c.delay_ns(kWhrNs);
    _c.read(out, bytes);
    _c.select(false);
}

bool Chip::read_parameters(uint8_t at, uint8_t* out, uint32_t bytes) {
    _c.select(true);
    _c.command(kCmdParameters);
    _c.address(at);
    const bool ok = wait(kReadMs);
    if (ok) {
        _c.command(kCmdRead); // from the status back to the data
        _c.delay_ns(kWhrNs);
        _c.read(out, bytes);
    }
    _c.select(false);
    return ok;
}

bool Chip::begin_read(uint32_t page, uint32_t column) {
    _c.select(true);
    _c.command(kCmdRead);
    send_address(page, column);
    _c.command(kCmdReadStart);
    if (!wait(kReadMs)) {
        _c.select(false);
        return false;
    }
    _c.command(kCmdRead);
    _c.delay_ns(kWhrNs);
    return true;
}

bool Chip::read_raw(uint32_t page, uint8_t* page_and_oob) {
    if (page >= pages() || !begin_read(page, 0)) return false;
    _c.read(page_and_oob, raw_bytes());
    end_read();
    return true;
}

bool Chip::read_oob(uint32_t page, uint32_t at, uint8_t* out, uint32_t bytes) {
    if (!begin_read(page, _g.page_bytes + at)) return false;
    _c.read(out, bytes);
    end_read();
    return true;
}

bool Chip::set_feature(uint8_t at, uint32_t value) {
    const uint8_t bytes[4] = {static_cast<uint8_t>(value), 0, 0, 0};
    _c.select(true);
    _c.command(kCmdSetFeatures);
    _c.address(at);
    _c.delay_ns(kAdlNs);
    _c.write(bytes, sizeof(bytes));
    const bool ok = wait(kReadMs);
    _c.select(false);
    return ok;
}

// --- identification ---

bool Chip::identify() {
    _g = Geometry{};
    if (!_c.protect(true)) return false;
    _c.select(true);
    _c.command(kCmdReset);
    const bool up = wait(kResetMs);
    _c.select(false);
    if (!up) return false;

    uint8_t again[sizeof(_g.id)], sign[5];
    read_id(0, _g.id, sizeof(_g.id));
    read_id(0, again, sizeof(again));
    if (__builtin_memcmp(_g.id, again, sizeof(again)) != 0) return false;
    if ((_g.id[0] == 0xFFu && _g.id[1] == 0xFFu) || (!_g.id[0] && !_g.id[1])) return false;
    // the bytes start again after the last one, or zeros follow (nand_base.c:4806-4870)
    uint32_t period = 1u, last = sizeof(_g.id);
    const auto repeats = [&](uint32_t n) {
        for (uint32_t i = n; i < sizeof(_g.id); ++i) if (_g.id[i] != _g.id[i - n]) return false;
        return true;
    };
    while (!repeats(period)) ++period;
    while (last && !_g.id[last - 1u]) --last;
    _g.id_len = period < sizeof(_g.id) ? period : last;

    bool known = false;
    usr::Vec<uint8_t> page;
    read_id(0x20, sign, 4u);
    if (__builtin_memcmp(sign, "ONFI", 4) == 0) {
        uint32_t at = 0, bytes = 0;
        if (!page.resize(kOnfiBytes * kParamCopies) || !read_parameters(0, page.data(), static_cast<uint32_t>(page.size()))) return false;
        known = decode_onfi(page.data(), _g, &at, &bytes);
        if (known && bytes && at + bytes <= _g.page_bytes && page.resize(at + bytes) && read_parameters(0, page.data(), at + bytes))
            (void)decode_onfi_extended(page.data() + at, bytes, _g);
    }
    read_id(0x40, sign, 5u);
    const bool jedec = __builtin_memcmp(sign, "JEDEC", 5) == 0;
    if (!known && jedec) {
        if (!page.resize(kJedecBytes * kParamCopies) || !read_parameters(0x40, page.data(), static_cast<uint32_t>(page.size()))) return false;
        known = decode_jedec(page.data(), _g);
    }
    if (!known) known = decode_id(_g, jedec);
    if (!known || !_g.plausible()) return false;
    decode_maker(_g);
    if (_g.own_ecc_on()) { // by a boot loader, for this time with power
        if (!set_feature(kFeatureArray, 0)) return false;
        read_id(0, _g.id, sizeof(_g.id));
    }
    return true;
}

bool Chip::start(Ecc& with, uint32_t boot_blocks, bool certain) {
    const EccCode& code = with.code;
    if (!_g.plausible() || !code.step || _g.page_bytes % code.step || code.step % kSectorBytes) return false;
    const uint32_t ecc = _g.page_bytes / code.step * code.bytes;
    if (ecc + 2u > _g.oob_bytes) return false; // the marker is in front
    _ecc = &with;
    _code = code;
    _ecc_offset = _g.oob_bytes - ecc;
    _boot_blocks = boot_blocks;
    if (!_raw.resize(raw_bytes()) || !_data.resize(_g.page_bytes) || !_state.resize(_g.blocks)) return false;

    _c.select(true);
    const uint8_t st = status();
    _c.select(false);
    _writable = certain && !_g.scrambling && !_g.own_ecc_on() && _g.served_by(code) && (!_c.has_protect() || !(st & kStatusUnprotected));

    bool found = false;
    if (!find_tables() || !load_tables(&found)) return false;
    if (!found && !scan_markers()) return false;
    for (uint32_t b = _g.blocks - kTableBlocks; b < _g.blocks; ++b) _state[b] |= abi::kFlashReserved;
    return true;
}

void Chip::info(abi::FlashInfo& out) const {
    out = abi::FlashInfo{};
    out.page_bytes = _g.page_bytes;
    out.oob_bytes = _g.oob_bytes;
    out.pages_per_block = _g.pages_per_block;
    out.blocks = _g.blocks;
    out.erase_sizes = _g.block_bytes();
    out.program_pages = _g.pages_per_block;
    out.ecc_step = _code.step;
    out.ecc_strength = _code.strength;
    out.ecc_bytes = _code.bytes;
    out.ecc_offset = _ecc_offset;
    out.boot_blocks = _boot_blocks;
    out.bits_per_cell = _g.bits_per_cell;
    out.read_modes = _g.read_modes;
    out.flags = (_writable ? abi::kFlashWritable : 0u) | (table_used(false) || table_used(true) ? abi::kFlashTableInFlash : 0u);
    out.corrected_bits = _corrected;
    out.failed_sectors = _failed;
    out.worst_step = _worst;
    out.worst_page = _worst_page;
    __builtin_memcpy(out.model, _g.model, sizeof(_g.model));
    __builtin_memcpy(out.id, _g.id, sizeof(out.id));
}

// --- pages ---

// Corrects the steps that `failed` still names.
bool Chip::read_ecc_page(uint32_t page, PageResult& result) {
    if (!read_raw(page, _raw.data())) return false;
    const uint32_t step_sectors = _code.step / kSectorBytes;
    const uint64_t step_mask = (uint64_t{1} << step_sectors) - 1u;
    for (uint32_t i = 0; i < _g.page_bytes / _code.step; ++i) {
        const uint64_t sectors = step_mask << (i * step_sectors);
        if (!(result.failed & sectors)) continue;
        uint8_t* data = _raw.data() + i * _code.step;
        const uint8_t* ecc = _raw.data() + _g.page_bytes + _ecc_offset + i * _code.bytes;
        // An erased step is no code word; as many of its bits as the ECC corrects may read as zero.
        const uint32_t zeros = zero_bits(data, _code.step, _code.strength) + zero_bits(ecc, _code.bytes, _code.strength);
        int32_t bits = static_cast<int32_t>(zeros);
        if (zeros <= _code.strength) __builtin_memset(data, 0xFF, _code.step);
        else if (block_of(page) < _boot_blocks) continue;
        else bits = _ecc->correct(data, ecc);
        if (bits == kEccTimeout) return false;
        if (bits < 0) continue;
        __builtin_memcpy(_data.data() + i * _code.step, data, _code.step);
        result.failed &= ~sectors;
        result.corrected += static_cast<uint32_t>(bits);
        if (static_cast<uint32_t>(bits) > result.worst) result.worst = static_cast<uint32_t>(bits);
    }
    return true;
}

const uint8_t* Chip::read(uint32_t page, PageResult& result) {
    if (page != _cached) {
        _cached = ~0u;
        result = PageResult{};
        if (page >= pages()) return nullptr;
        result.failed = all_sectors();
        const bool boot = block_of(page) < _boot_blocks;
        bool ok = true, changed = false;
        for (uint32_t mode = 0; mode < (boot ? 1u : _g.read_modes) && ok && result.failed; ++mode) {
            if (mode) {
                changed = true;
                if (!set_feature(kFeatureReadRetry, mode)) break;
            }
            ok = read_ecc_page(page, result);
        }
        if (changed && !set_feature(kFeatureReadRetry, 0)) ok = false;
        if (!ok) return nullptr;
        result.ok = true;
        _cached = page;
        _cached_result = result;
        _corrected += result.corrected;
        if (result.worst > _worst) _worst = result.worst, _worst_page = page;
        _failed += static_cast<uint32_t>(__builtin_popcountll(result.failed));
    }
    result = _cached_result;
    return _data.data();
}

// --- bad blocks ---

uint32_t Chip::bad_blocks() const {
    uint32_t n = 0;
    for (uint32_t b = 0; b < _g.blocks; ++b) n += bad(b);
    return n;
}

bool Chip::table_used(bool in_oob) const {
    for (const Table& t : _tables) if (t.used && t.in_oob == in_oob) return true;
    return false;
}

template <typename Fn>
bool Chip::marker_pages(uint32_t block, Fn fn) {
    const uint32_t first = block * _g.pages_per_block;
    return (!_g.mark_first || fn(first)) && (!_g.mark_second || fn(first + 1u)) && (!_g.mark_last || fn(first + _g.pages_per_block - 1u));
}

bool Chip::marked_bad(uint32_t block, bool* bad) {
    *bad = false;
    return marker_pages(block, [&](uint32_t page) {
        uint8_t mark = 0xFF;
        if (!read_oob(page, 0, &mark, 1u)) return false;
        if (mark != 0xFFu) *bad = true;
        return true;
    });
}

// Without a table; what the markers say stays in memory.
bool Chip::scan_markers() {
    for (uint32_t b = 0; b < _g.blocks; ++b) {
        bool bad = false;
        if (!marked_bad(b, &bad)) return false;
        _state[b] = bad ? abi::kFlashFactoryBad : abi::kFlashGood;
    }
    return true;
}

// The last block with each signature
bool Chip::find_tables() {
    _tables.clear();
    for (uint32_t i = 1; i <= kTableBlocks; ++i) {
        const uint32_t block = _g.blocks - i, page = block * _g.pages_per_block;
        uint8_t oob[kOobVersionAt + 1u];
        bool marked = false;
        if (!marked_bad(block, &marked) || !read_oob(page, 0, oob, sizeof(oob))) return false;
        if (marked) continue;
        PageResult r;
        const uint8_t* data = read(page, r);
        if (!data) return false;
        for (uint32_t k = 0; k < 4u; ++k) {
            const bool mirror = k & 1u, in_oob = k & 2u;
            if (in_oob ? _ecc_offset <= kOobVersionAt : (r.failed & 1u) != 0) continue; // the ECC is where the version would be
            const uint8_t* sign = in_oob ? oob + kOobSignatureAt : data;
            if (__builtin_memcmp(sign, mirror ? kMirrorSignature : kMainSignature, kSignatureBytes) != 0) continue;
            bool have = false;
            for (const Table& t : _tables) if (t.mirror == mirror && t.in_oob == in_oob) have = true;
            if (!have && !_tables.push(Table{block, in_oob ? oob[kOobVersionAt] : data[kSignatureBytes], mirror, in_oob, false})) return false;
        }
    }
    return true;
}

// The bytes from the start of the block to the end of the table
bool Chip::read_table(const Table& t, usr::Vec<uint8_t>& out) {
    const uint32_t bytes = table_bytes(t.in_oob);
    if (!out.resize(bytes)) return false;
    for (uint32_t done = 0; done < bytes; done += _g.page_bytes) {
        const uint32_t n = bytes - done < _g.page_bytes ? bytes - done : _g.page_bytes;
        PageResult r;
        const uint8_t* data = read(t.block * _g.pages_per_block + done / _g.page_bytes, r);
        if (!data || (r.failed & (all_sectors() >> ((_g.page_bytes - n) / kSectorBytes)))) return false;
        __builtin_memcpy(out.data() + done, data, n);
    }
    return true;
}

// Of each kind the newer of the two that can be read
bool Chip::load_tables(bool* found) {
    usr::Vec<uint8_t> content, seen;
    if (!seen.resize(_g.blocks)) return false;
    *found = _differ = false;
    for (const bool in_oob : kNoYes) {
        Table* best = nullptr;
        usr::Vec<uint8_t> best_content;
        for (Table& t : _tables) {
            if (t.in_oob != in_oob || (best && !newer(t.version, best->version)) || !read_table(t, content)) continue;
            best = &t;
            best_content = static_cast<usr::Vec<uint8_t>&&>(content);
            content = usr::Vec<uint8_t>{};
        }
        if (!best) continue;
        best->used = true;
        for (uint32_t b = 0; b < _g.blocks; ++b) {
            const uint8_t e = table_entry(best_content.data() + (in_oob ? 0u : kTableAt), b);
            const uint8_t state = !e ? abi::kFlashGood : e == 3u ? abi::kFlashFactoryBad : abi::kFlashWorn;
            if (*found && !state != !seen[b]) _differ = true;
            seen[b] |= state;
        }
        *found = true;
    }
    if (*found) __builtin_memcpy(_state.data(), seen.data(), _g.blocks);
    return true;
}

// --- program and erase ---

Chip::Unlocked::Unlocked(Chip& chip) : _chip(chip) {
    const bool high = _chip._c.protect(false);
    _chip._c.delay_ns(kWwNs);
    _chip._c.select(true);
    _ok = high && (_chip.status() & kStatusUnprotected);
    _chip._c.select(false);
}

Chip::Unlocked::~Unlocked() {
    (void)_chip._c.protect(true);
    _chip._c.delay_ns(kWwNs);
}

int32_t Chip::target(uint32_t block) const {
    if (block >= _g.blocks) return abi::kErrInval;
    return _writable && block >= _boot_blocks && _state[block] == abi::kFlashGood ? abi::kErrOk : abi::kErrPerm;
}

int32_t Chip::erase_block(const Unlocked& open, uint32_t block) {
    if (!open.ok()) return abi::kErrPerm;
    _cached = ~0u;
    _c.select(true);
    _c.command(kCmdErase);
    send_row(block * _g.pages_per_block);
    _c.command(kCmdEraseStart);
    const bool ok = wait(kEraseMs) && !(status() & kStatusFail);
    _c.select(false);
    return ok ? abi::kErrOk : abi::kErrIo;
}

int32_t Chip::program_page(const Unlocked& open, uint32_t page, uint32_t column, const uint8_t* bytes, uint32_t len) {
    if (!open.ok()) return abi::kErrPerm;
    _cached = ~0u;
    _c.select(true);
    _c.command(kCmdProgram);
    send_address(page, column);
    _c.delay_ns(kAdlNs);
    _c.write(bytes, len);
    _c.command(kCmdProgramStart);
    const bool ok = wait(kProgramMs) && !(status() & kStatusFail);
    _c.select(false);
    return ok ? abi::kErrOk : abi::kErrIo;
}

// The OOB that the caller has set in front of the ECC stays.
bool Chip::add_ecc(uint8_t* page_and_oob) {
    for (uint32_t i = 0; i < _g.page_bytes / _code.step; ++i)
        if (!_ecc->calculate(page_and_oob + i * _code.step, page_and_oob + _g.page_bytes + _ecc_offset + i * _code.bytes)) return false;
    return true;
}

int32_t Chip::erase(uint32_t block) {
    const int32_t r = target(block);
    if (r != abi::kErrOk) return r;
    const Unlocked open(*this);
    return erase_block(open, block);
}

int32_t Chip::program(uint32_t page, const uint8_t* data, bool raw) {
    if (page >= pages()) return abi::kErrInval;
    const int32_t r = target(block_of(page));
    if (r != abi::kErrOk) return r;
    usr::Vec<uint8_t> out, back;
    if (!out.resize(raw_bytes()) || !back.resize(raw_bytes())) return abi::kErrNoMem;
    __builtin_memset(out.data(), 0xFF, out.size());
    __builtin_memcpy(out.data(), data, raw ? raw_bytes() : _g.page_bytes); // the client may still change `data`
    if (raw && out[_g.page_bytes] != 0xFFu) return abi::kErrInval; // would mark the block bad
    if (!zero_bits(out.data(), raw_bytes(), 0)) return abi::kErrOk; // reads the same while it stays erased

    // The pages of a block have to be programmed in their order: the one behind is erased, too.
    const uint32_t last = (page + 1u) % _g.pages_per_block ? page + 1u : page;
    for (uint32_t p = page; p <= last; ++p) {
        if (!read_raw(p, back.data())) return abi::kErrIo;
        if (zero_bits(back.data(), raw_bytes(), _code.strength) > _code.strength) return abi::kErrExists;
    }
    if (!raw && !add_ecc(out.data())) return abi::kErrIo;
    {
        const Unlocked open(*this);
        const int32_t w = program_page(open, page, 0, out.data(), raw_bytes());
        if (w != abi::kErrOk) return w;
    }
    if (!raw) {
        PageResult result;
        const uint8_t* now = read(page, result);
        return now && !result.failed && __builtin_memcmp(now, out.data(), _g.page_bytes) == 0 ? abi::kErrOk : abi::kErrIo;
    }
    if (!read_raw(page, back.data())) return abi::kErrIo;
    for (uint32_t i = 0; i < raw_bytes(); ++i) back[i] = static_cast<uint8_t>(~(back[i] ^ out[i]));
    return zero_bits(back.data(), raw_bytes(), _code.strength) <= _code.strength ? abi::kErrOk : abi::kErrIo;
}

// `content` as of read_table()
int32_t Chip::write_table(const Unlocked& open, Table& t, const usr::Vec<uint8_t>& content) {
    int32_t r = erase_block(open, t.block);
    usr::Vec<uint8_t> page;
    if (!page.resize(raw_bytes())) return abi::kErrNoMem;
    const uint32_t bytes = static_cast<uint32_t>(content.size());
    for (uint32_t done = 0; done < bytes && r == abi::kErrOk; done += _g.page_bytes) {
        __builtin_memset(page.data(), 0xFF, page.size());
        __builtin_memcpy(page.data(), content.data() + done, bytes - done < _g.page_bytes ? bytes - done : _g.page_bytes);
        if (!done) {
            uint8_t* sign = page.data() + (t.in_oob ? _g.page_bytes + kOobSignatureAt : 0u);
            __builtin_memcpy(sign, t.mirror ? kMirrorSignature : kMainSignature, kSignatureBytes);
            sign[kSignatureBytes] = t.version;
        }
        if (!add_ecc(page.data())) return abi::kErrIo;
        r = program_page(open, t.block * _g.pages_per_block + done / _g.page_bytes, 0, page.data(), raw_bytes());
    }
    if (r != abi::kErrOk) return r;
    usr::Vec<uint8_t> back;
    const uint32_t head = t.in_oob ? 0u : kTableAt;
    return read_table(t, back) && __builtin_memcmp(back.data() + head, content.data() + head, bytes - head) == 0 ? abi::kErrOk : abi::kErrIo;
}

// A single table would be lost if the power went while it is written: its counterpart gets a free block.
void Chip::pair_tables(bool in_oob) {
    Table one{};
    uint32_t n = 0;
    for (const Table& t : _tables) if (t.in_oob == in_oob) one = t, ++n;
    for (uint32_t i = 1; i <= kTableBlocks && n == 1u; ++i) {
        const uint32_t block = _g.blocks - i;
        bool taken = bad(block);
        for (const Table& t : _tables) if (t.block == block) taken = true;
        if (taken || !marked_bad(block, &taken) || taken || !read_raw(block * _g.pages_per_block, _raw.data())) continue;
        if (zero_bits(_raw.data(), raw_bytes(), _code.strength) <= _code.strength && _tables.push(Table{block, one.version, !one.mirror, in_oob, false})) ++n;
    }
}

// In the order of nand_block_markbad_lowlevel(), nand_base.c:530-560. A table keeps what it says of the other blocks.
int32_t Chip::mark_bad(uint32_t block) {
    if (block < _g.blocks && bad(block)) return abi::kErrOk;
    if (const int32_t r = target(block); r != abi::kErrOk) return r;
    const Unlocked open(*this);
    if (!open.ok()) return abi::kErrPerm;
    (void)erase_block(open, block); // a block that is worn out may refuse, and any of its pages, too: one marker or a table is enough
    bool known = false, failed = false;
    (void)marker_pages(block, [&](uint32_t page) {
        const uint8_t mark[2] = {0, 0};
        if (program_page(open, page, _g.page_bytes, mark, sizeof(mark)) == abi::kErrOk) known = true;
        return true;
    });
    _state[block] = abi::kFlashWorn;

    for (const bool in_oob : kNoYes) {
        usr::Vec<uint8_t> content;
        const Table* from = nullptr;
        uint8_t version = 0;
        const size_t before = _tables.size();
        pair_tables(in_oob);
        const bool paired = _tables.size() > before;
        bool any = false;
        for (const Table& t : _tables) {
            if (t.in_oob != in_oob) continue;
            if (t.used) from = &t;
            if (!any || newer(t.version, version)) version = t.version;
            any = true;
        }
        if (!any) continue;
        if (!from || !read_table(*from, content)) {
            if (paired) _tables.pop();
            failed = true;
            continue;
        }
        uint8_t& entry = content[(in_oob ? 0u : kTableAt) + block / 4u];
        entry &= static_cast<uint8_t>(~(1u << (block % 4u * 2u)));
        // one after the other, so that a valid one is there at any time; the one in use last
        const uint8_t next_version = static_cast<uint8_t>(version + 1u);
        int32_t w = abi::kErrOk;
        bool drop_paired = false;
        for (const bool in_use : kNoYes) {
            for (size_t i = 0; i < _tables.size(); ++i) {
                Table& t = _tables[i];
                if (w != abi::kErrOk || t.in_oob != in_oob || t.used != in_use) continue;
                Table next = t;
                next.version = next_version;
                w = write_table(open, next, content);
                if (w == abi::kErrOk) t.version = next_version;
                else if (paired && i == before) drop_paired = true;
            }
        }
        if (drop_paired) _tables.pop();
        (w == abi::kErrOk ? known : failed) = true;
    }
    return known && !failed ? abi::kErrOk : abi::kErrIo;
}

} // namespace blk::nand
