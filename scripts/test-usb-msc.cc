// Host test of Bulk-Only storage commands and controller-sized USB transfers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// c++ -std=c++20 -O2 -ffunction-sections -Wl,--gc-sections -Iinclude -Iuser -Iblk -Iusb scripts/test-usb-msc.cc -o build/test-usb-msc

#include "fake-kernel.h"

#include "core/usb_pipe.cc"
#include "drivers/usb-msc/driver.cc"

namespace usb {
const UsbDevice& client_device(const UsbHcd*) {
    static const UsbDevice dev{};
    return dev;
}
bool client_reset(UsbHcd*) { return false; }
} // namespace usb

namespace {

constexpr uint32_t kBytes = 65536;
uint8_t disk[kBytes], buffers[2][16384];
uint32_t capacity, offset, left, tag, commands, chunks, residue;
bool reading, short_read;

bool open_pipe(usb::UsbHcd*, usb::UsbPipe* p) {
    if (p->buf_size > capacity) return false;
    p->buf_va = reinterpret_cast<uintptr_t>(buffers[p->is_in]);
    return true;
}

void queue(usb::UsbHcd*, usb::UsbPipe* p, uint32_t n) {
    auto& x = p->slot(n);
    auto* data = p->data(x.buf);
    if (!p->is_in && x.len == 31) {
        CHECK(!left && abi::rd_le32(data) == 0x43425355);
        tag = abi::rd_le32(data + 4);
        left = abi::rd_le32(data + 8);
        reading = data[12] == 0x80;
        CHECK(data[14] == 10 && data[15] == (reading ? 0x28 : 0x2a));
        CHECK(left == abi::rd_be16(data + 22) * 512u);
        offset = abi::rd_be32(data + 17) * 512u;
        ++commands;
    } else if (p->is_in && x.len == 13) {
        CHECK(!left);
        abi::wr_le32(data, 0x53425355);
        abi::wr_le32(data + 4, tag);
        abi::wr_le32(data + 8, residue);
        data[12] = 0;
    } else {
        CHECK(reading == p->is_in && x.len <= left && x.len <= capacity && offset + x.len <= kBytes);
        if (short_read) --x.len;
        if (reading) std::memcpy(data, disk + offset, x.len);
        else std::memcpy(disk + offset, data, x.len);
        offset += x.len;
        left = short_read ? 0 : left - x.len;
        ++chunks;
    }
    x.state = usb::XferState::kDone;
    ++p->done;
}

void exercise(uint32_t limit, uint32_t available) {
    abi::IoRing ring{};
    usb::UsbHcd hcd{};
    hcd.remote = true;
    hcd.max_buf = limit;
    hcd.pipe_open = open_pipe;
    hcd.pipe_queue = queue;
    hcd.pipe_close = [](usb::UsbHcd*, usb::UsbPipe*) {};
    capacity = available;
    commands = chunks = 0;
    blk::UsbMscDev dev{};
    dev.hcd = &hcd;
    dev.total_sectors = kBytes / 512;
    dev.ep.ep_in = dev.ep.ep_out = 1;
    char buf[kBytes];
    for (unsigned i = 0; i < kBytes; ++i) buf[i] = static_cast<char>(i ^ (i >> 9));
    CHECK(blk::msc_write_sector(&dev.base, ring, 0, buf, kBytes));
    CHECK(!std::memcmp(disk, buf, kBytes));
    std::memset(buf, 0, kBytes);
    CHECK(blk::msc_read_sector(&dev.base, ring, 0, buf, kBytes));
    CHECK(!std::memcmp(disk, buf, kBytes));
    CHECK(commands == 2 && chunks == 2 * kBytes / available);
    CHECK(!blk::msc_read_sector(&dev.base, ring, 1, buf, kBytes));
    CHECK(!blk::msc_write_sector(&dev.base, ring, 0, buf, kBytes + 512));
    CHECK(commands == 2);
    CHECK(blk::msc_write_sector(&dev.base, ring, 127, "end", 3));
    CHECK(!std::memcmp(disk + kBytes - 512, "end", 3));
    CHECK(!std::memcmp(disk + kBytes - 509, buf + kBytes - 509, 509));
    short_read = true;
    CHECK(!blk::msc_read_sector(&dev.base, ring, 0, buf, kBytes));
    short_read = false;
    residue = 512;
    CHECK(!blk::msc_write_sector(&dev.base, ring, 0, buf, kBytes));
    residue = 0;
    while (hcd.pipes) usb::usb_pipe_close(&hcd, hcd.pipes);
}

} // namespace

int main() {
    exercise(4096, 4096);
    exercise(8192, 8192);
    exercise(16384, 16384);
    exercise(16384, 4096);
    return fake::result("usb-msc");
}
