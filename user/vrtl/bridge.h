// vrtl: the network of the host's interface, on which the guest is a station of its own
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include "hw/virtio.h"
#include "net.h"

namespace vrtl {

class Bridge : public Net {
public:
    // Opens the port of an interface, or prints why it cannot.
    static Bridge* open(Link& link, const char* interface);
    ~Bridge() override;

    void input(const uint8_t* frame, size_t n) override;
    void input_offload(const uint8_t* frame, size_t n, const hw::VirtioNetHdr& hdr);
    void flush() override;
    void reset() override { _out = _in = _at = 0; }
    void add_fds(usr::Vec<pollfd>& fds) override;
    void service(const pollfd*& fds, uint64_t now) override;
    uint64_t deadline() const override { return ~0ull; }

private:
    static constexpr uint32_t kBatch = 64 * 1024; // of one read or write

    Bridge(Link& link, int fd);
    int32_t transfer(abi::OpCode op, uint32_t bytes); // between the port and its half of the shared memory
    uint8_t* sent() { return _memory; }
    uint8_t* received() { return _memory + kBatch; }
    bool deliver(); // what has been read; false if the guest has no room for the rest

    Link& _link;
    int _fd;
    abi::IoRing _ring{};
    uint32_t _shm = 0, _out = 0, _in = 0, _at = 0; // _out, _in: bytes for the port and from it, _at: up to there the guest has them
    uint8_t* _memory = nullptr;
};

} // namespace vrtl
