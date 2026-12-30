// SPI NOR flash with addresses of three bytes, over any bus
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "abi/spi.h"

namespace blk::nor {

// Carries a command: `out` goes to the chip, then `in` comes from it, with the chip selected all the time
class Bus {
public:
    virtual bool transfer(const uint8_t* out, uint32_t n_out, uint8_t* in, uint32_t n_in) = 0;
    virtual void sleep_ms(uint32_t ms) = 0;
    virtual uint64_t now_us() = 0;

protected:
    ~Bus() = default;
};

constexpr uint32_t kIdBytes = 5u;        // tells all chips of kKnown apart
constexpr uint32_t kMaxBytes = 1u << 24;
constexpr uint32_t kPageBytes = 256u;    // that one command programs
constexpr uint32_t kMaxRead = abi::kSpiMax - 1u; // of a command: with its five bytes an even number, which goes in words of two

// Works at any multiple of its size
struct EraseType {
    uint32_t bytes;
    uint8_t  opcode;
};

struct Geometry {
    uint32_t  bytes = 0;
    EraseType erase[4]{}; // from the smallest on. None: what the chip says about them makes no sense.
    uint32_t  erase_types = 0;
    bool      pages = false; // takes up to a page of 256 bytes at once
    bool      sfdp = false;  // said so itself

    bool add_erase(EraseType e); // up to four, each with a size and an opcode of its own
};

// By the parameters in the chip (SFDP, JEDEC JESD216), or by its ID; false if they do not describe a chip that is served
bool read_sfdp(Bus& bus, Geometry& g);
bool find_known(const uint8_t (&id)[kIdBytes], Geometry& g);

class Chip {
public:
    explicit Chip(Bus& bus) : _bus(bus) {}

    // Sends nothing but these questions. After false: whether a chip has answered at all.
    bool identify();
    bool answers() const { return _answers; }

    const uint8_t (&id() const)[kIdBytes] { return _id; }
    const Geometry& geometry() const { return _g; }
    bool writable() const { return _g.pages && _g.erase_types; }
    bool read(uint32_t at, uint8_t* out, uint32_t bytes); // waits for an erase

    // The operations that change the flash, each on an explicit request only. They return abi::kErr* values: kErrPerm if it
    // did not take the change and has write protection on. What they did is read back.
    // One of the erase types. It is only started: kErrWouldBlock until the same is asked again after its end.
    int32_t erase(uint32_t at, uint32_t bytes);
    // Pages, kErrExists if they are not erased
    int32_t program(uint32_t at, const uint8_t* data, uint32_t bytes);

private:
    // The last erase, until its result is told or something else changes
    struct Erase {
        uint32_t at, bytes; // none: 0 bytes
        uint64_t end;       // by when it is over
        bool     running;
        int32_t  result;
    };

    bool read_id();
    uint8_t status();
    bool wait(uint64_t end);
    bool change(const uint8_t* command, uint32_t bytes);
    bool write_status(uint8_t value);
    bool unlock();
    bool holds(uint32_t at, uint32_t bytes, const uint8_t* expected);
    int32_t close(bool good, uint32_t at, uint32_t bytes, const uint8_t* expected);
    bool finish(uint64_t end);

    Bus&     _bus;
    uint8_t  _id[kIdBytes]{};
    Geometry _g;
    bool     _answers = false;
    uint8_t  _locks = 0; // to set again after a change
    Erase    _erase{};
};

} // namespace blk::nor
