// SPI NOR flash: identification, reads, and what changes it
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "nor/nor.h"
#include "common/vec.h"

namespace blk::nor {
namespace {

constexpr uint8_t kFastRead = 0x0Bu, kReadId = 0x9Fu, kWakeUp = 0xABu;
constexpr uint8_t kWriteEnable = 0x06u, kWriteDisable = 0x04u, kReadStatus = 0x05u, kWriteStatus = 0x01u, kClearErrors = 0x30u, kProgram = 0x02u;
constexpr uint8_t kBusy = 1u, kEnabled = 2u, kProtected = 0x1Cu, kStatusLock = 0x80u; // status
constexpr uint8_t kSpansion = 0x01u, kNumonyx = 0x89u;
constexpr uint64_t kShortUs = 100'000u, kEraseUs = 15'000'000u; // more than twice what the datasheets have
constexpr uint64_t kResultUs = 1'000'000u; // who asked for an erase asks for its result by then

} // namespace

// The same twice, and not the level of a line that nobody drives. A chip that sleeps answers after kWakeUp.
bool Chip::read_id() {
    for (uint32_t round = 0; round < 2u; ++round) {
        uint8_t again[kIdBytes];
        if (!_bus.transfer(&kReadId, 1, _id, kIdBytes) || !_bus.transfer(&kReadId, 1, again, kIdBytes)) return false;
        if (__builtin_memcmp(_id, again, kIdBytes) == 0 && _id[0] != 0u && _id[0] != 0xFFu) return true;
        if (!_bus.transfer(&kWakeUp, 1, nullptr, 0)) return false;
        _bus.sleep_ms(1);
    }
    return false;
}

bool Chip::identify() {
    _answers = read_id();
    return _answers && (read_sfdp(_bus, _g) || find_known(_id, _g));
}

// The one read command that all chips have up to their highest clock
bool Chip::read(uint32_t at, uint8_t* out, uint32_t bytes) {
    if (at > _g.bytes || bytes > _g.bytes - at) return false;
    (void)finish(_erase.end);
    if (status() & kBusy) return false;
    while (bytes) {
        const uint32_t n = bytes < kMaxRead ? bytes : kMaxRead;
        const uint8_t command[] = {kFastRead, static_cast<uint8_t>(at >> 16), static_cast<uint8_t>(at >> 8), static_cast<uint8_t>(at), 0};
        if (!_bus.transfer(command, sizeof(command), out, n)) return false;
        at += n, out += n, bytes -= n;
    }
    return true;
}

// --- program and erase ---

uint8_t Chip::status() {
    uint8_t s = 0;
    return _bus.transfer(&kReadStatus, 1, &s, 1) ? s : 0xFFu;
}

// Until the chip is ready. A page takes about a millisecond, so the first looks follow each other at once.
bool Chip::wait(uint64_t end) {
    for (uint32_t looks = 0; status() & kBusy; ++looks) {
        if (_bus.now_us() >= end) return false;
        if (looks >= 32u) _bus.sleep_ms(1);
    }
    return true;
}

// Sends a command that needs the permission before it
bool Chip::change(const uint8_t* command, uint32_t bytes) {
    return _bus.transfer(&kWriteEnable, 1, nullptr, 0) && (status() & (kBusy | kEnabled)) == kEnabled && _bus.transfer(command, bytes, nullptr, 0);
}

bool Chip::write_status(uint8_t value) {
    const uint8_t command[] = {kWriteStatus, value};
    return change(command, sizeof(command)) && wait(_bus.now_us() + kShortUs);
}

// The chips of Numonyx protect all blocks at power-up. With others somebody wanted what is protected, and it stays.
bool Chip::unlock() {
    _locks = _id[0] == kNumonyx ? status() & (kStatusLock | kProtected) : 0u;
    return !_locks || (write_status(0) && (status() & kProtected) == 0u);
}

// Null: erased
bool Chip::holds(uint32_t at, uint32_t bytes, const uint8_t* expected) {
    usr::Vec<uint8_t> have;
    if (!have.resize(bytes < kMaxRead ? bytes : kMaxRead)) return false;
    for (uint32_t done = 0; done < bytes;) {
        const uint32_t n = bytes - done < have.size() ? bytes - done : static_cast<uint32_t>(have.size());
        if (!read(at + done, have.data(), n)) return false;
        for (uint32_t i = 0; i < n; ++i, ++done) if (have[i] != (expected ? expected[done] : 0xFFu)) return false;
    }
    return true;
}

// After a change: what became of it, and the protection back. After an error some chips stay busy until it is cleared.
int32_t Chip::close(bool good, uint32_t at, uint32_t bytes, const uint8_t* expected) {
    good = good && holds(at, bytes, expected);
    const uint8_t now = status();
    const bool locked = !(now & kBusy) && (now & kProtected);
    if (!good) {
        if (_id[0] == kSpansion || _id[0] == kNumonyx) (void)_bus.transfer(&kClearErrors, 1, nullptr, 0);
        (void)_bus.transfer(&kWriteDisable, 1, nullptr, 0);
    }
    if (_locks) good = write_status(_locks) && good;
    return good ? abi::kErrOk : locked ? abi::kErrPerm : abi::kErrIo;
}

// Whether no erase runs, or none any more at `end`
bool Chip::finish(uint64_t end) {
    if (!_erase.running) return true;
    const bool ready = wait(end);
    if (!ready && _bus.now_us() < _erase.end) return false;
    _erase.running = false;
    _erase.result = close(ready, _erase.at, _erase.bytes, nullptr);
    _erase.end = _bus.now_us() + kResultUs;
    return true;
}

int32_t Chip::erase(uint32_t at, uint32_t bytes) {
    const EraseType* type = nullptr;
    for (uint32_t i = 0; i < _g.erase_types; ++i) if (_g.erase[i].bytes == bytes) type = &_g.erase[i];
    if (!type || !writable() || at >= _g.bytes || at % bytes) return abi::kErrInval;
    if (!finish(0)) return abi::kErrWouldBlock;
    const bool told = _erase.at == at && _erase.bytes == bytes;
    if (!told && _erase.bytes && _bus.now_us() < _erase.end) return abi::kErrWouldBlock;
    _erase.bytes = 0;
    if (told) return _erase.result;
    const uint8_t command[] = {type->opcode, static_cast<uint8_t>(at >> 16), static_cast<uint8_t>(at >> 8), static_cast<uint8_t>(at)};
    if (!unlock() || !change(command, sizeof(command))) return close(false, at, bytes, nullptr);
    _erase = {at, bytes, _bus.now_us() + kEraseUs, true, abi::kErrOk};
    return abi::kErrWouldBlock;
}

int32_t Chip::program(uint32_t at, const uint8_t* data, uint32_t bytes) {
    if (!writable() || (at | bytes) % kPageBytes || at > _g.bytes || bytes > _g.bytes - at) return abi::kErrInval;
    usr::Vec<uint8_t> want; // the client may still change `data`
    if (!want.append(data, bytes)) return abi::kErrNoMem;
    if (!holds(at, bytes, nullptr)) return abi::kErrExists;
    if (at < _erase.at + _erase.bytes && _erase.at < at + bytes) _erase.bytes = 0;
    bool good = unlock();
    for (uint32_t done = 0; good && done < bytes; done += kPageBytes) {
        const uint32_t to = at + done;
        uint8_t command[4u + kPageBytes] = {kProgram, static_cast<uint8_t>(to >> 16), static_cast<uint8_t>(to >> 8), static_cast<uint8_t>(to)};
        __builtin_memcpy(command + 4, want.data() + done, kPageBytes);
        good = change(command, sizeof(command)) && wait(_bus.now_us() + kShortUs);
    }
    return close(good, at, bytes, want.data());
}

} // namespace blk::nor
