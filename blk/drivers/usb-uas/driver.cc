// USB Attached SCSI (UAS) block driver: queued commands, with bulk streams at SuperSpeed
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/usb-uas/uas.h"
#include "common/klog.h"
#include "common/mem.h"
#include "scsi/scsi.h"

namespace blk {
namespace {

using scsi::ScsiCmd;
using scsi::ScsiDir;

// Information units
constexpr uint8_t kIuCommand = 0x01u, kIuSense = 0x03u, kIuResponse = 0x04u, kIuTask = 0x05u, kIuReadReady = 0x06u, kIuWriteReady = 0x07u;
constexpr uint8_t kTaskLunReset = 0x08u;
constexpr uint8_t kTaskComplete = 0x00u, kTaskSucceeded = 0x08u;

struct [[gnu::packed]] CommandIu {
    uint8_t id, reserved1;
    uint8_t tag[2]; // big-endian, as all fields
    uint8_t attribute, reserved5, extra_cdb, reserved7;
    uint8_t lun[8];
    uint8_t cdb[16];
};
static_assert(sizeof(CommandIu) == 32);

struct [[gnu::packed]] TaskIu {
    uint8_t id, reserved1;
    uint8_t tag[2];
    uint8_t function, reserved5;
    uint8_t task_tag[2];
    uint8_t lun[8];
};
static_assert(sizeof(TaskIu) == 16);

constexpr uint32_t kCmdBuf = 64, kStatusBuf = 1024; // a status transfer holds whole packets
constexpr uint32_t kDataBuf = 16384;
constexpr uint32_t kQueueBytes = 65536;  // data of a full queue, the largest request of the block service
constexpr uint32_t kCommandMs = 20000, kTaskMs = 2000, kSettleMs = 200; // clients wait 30 s, also for all resets

struct Slot {
    ScsiCmd* cmd;     // null while the tag is free
    bool     queued;  // data transfer handed to the pipe
    bool     moved;   // and finished
    bool     done;    // status received
};

// Tag n, also the stream ID, uses slot and buffer n - 1; the tag after the last slot is for task management.
struct UasDev {
    scsi::ScsiHba        base{};
    usb::UsbHcd*         hcd = nullptr;
    usb::UsbUasFunction  fn{};
    usb::UsbPipe         cmd{}, status{}, in{}, out{};
    bool                 streams = false; // without them the device announces each data stage
    bool                 fault = false;   // a transfer failed or the device broke the protocol
    bool                 resetting = false;
    bool                 dead = false;    // did not come back from a reset
    int32_t              response = -1;   // of the last task management function
    usr::Vec<Slot>       slots{};

    uint32_t task_tag() const { return static_cast<uint32_t>(slots.size()) + 1u; }
    uint32_t stream(uint32_t tag) const { return streams ? tag : 0u; }
};

bool open_pipes(UasDev* d) {
    const auto depth = static_cast<uint32_t>(d->slots.size());
    auto open = [&](usb::UsbPipe* p, const usb::UsbBulkEndpoint& ep, bool in, uint32_t bufs, uint32_t size, bool streams) {
        *p = usb::UsbPipe{};
        usb::usb_pipe_endpoint(p, usb::client_device(d->hcd), ep.ep, in, ep.max_pkt);
        p->max_burst = ep.burst;
        p->slots     = depth * 2u;
        p->bufs      = bufs;
        p->buf_size  = size;
        p->streams   = streams ? depth + 1u : 0u;
        return usb::usb_pipe_open(d->hcd, p);
    };
    const uint32_t data = d->base.max_cmd_bytes;
    return open(&d->cmd, d->fn.cmd, false, depth + 1u, kCmdBuf, false) && open(&d->status, d->fn.status, true, depth + 1u, kStatusBuf, d->streams) &&
           open(&d->in, d->fn.in, true, depth, data, d->streams) && open(&d->out, d->fn.out, false, depth, data, d->streams);
}

void close_pipes(UasDev* d) {
    usb::UsbPipe* const pipes[] = {&d->cmd, &d->status, &d->in, &d->out};
    for (usb::UsbPipe* p : pipes) usb::usb_pipe_close(d->hcd, p);
}

bool select_setting(UasDev* d, uint8_t alt) {
    const usb::UsbDevice& v = usb::client_device(d->hcd);
    return d->hcd->control_xfer(d->hcd, v.addr, v.speed, v.ep0_max_pkt,
                                usb::make_setup(0x01u, usb::kReqSetInterface, alt, d->fn.iface_num, 0u), nullptr, 0u) >= 0;
}

void queue_status(UasDev* d, uint32_t tag) {
    if (!usb::usb_pipe_submit(d->hcd, &d->status, tag - 1u, kStatusBuf, d->stream(tag))) d->fault = true;
}

// Without streams any status transfer takes any information unit, so all of them wait all the time.
bool listen(UasDev* d) {
    for (uint32_t tag = 1; !d->streams && tag <= d->task_tag(); ++tag) queue_status(d, tag);
    return !d->fault;
}

void queue_data(UasDev* d, uint32_t tag) {
    Slot& s = d->slots[tag - 1u];
    usb::UsbPipe* p = s.cmd->dir == ScsiDir::kIn ? &d->in : &d->out;
    s.queued = usb::usb_pipe_submit(d->hcd, p, tag - 1u, s.cmd->len, d->stream(tag));
    d->fault |= !s.queued;
}

void handle_iu(UasDev* d, const uint8_t* iu, uint32_t len) {
    const uint32_t tag = len >= 4u ? abi::rd_be16(iu + 2) : 0u;
    if (len >= 8u && iu[0] == kIuResponse && tag == d->task_tag()) {
        d->response = iu[7];
        return;
    }
    Slot* s = tag && tag <= d->slots.size() ? &d->slots[tag - 1u] : nullptr;
    if (!s || !s->cmd || s->done) {
        d->fault |= !d->resetting; // aborted commands may still report
        return;
    }
    const ScsiDir dir = s->cmd->dir;
    if (iu[0] == kIuSense && len >= 16u) {
        s->cmd->status = iu[6];
        const uint32_t have = abi::rd_be16(iu + 14), got = len - 16u, want = have < got ? have : got;
        __builtin_memcpy(s->cmd->sense, iu + 16, want < sizeof(s->cmd->sense) ? want : sizeof(s->cmd->sense));
        s->done = true;
    } else if (iu[0] == kIuResponse) { // the command was refused, its status stays 0xFF
        s->done = true;
    } else if (!d->streams && !s->queued && s->cmd->len && ((iu[0] == kIuReadReady && dir == ScsiDir::kIn) || (iu[0] == kIuWriteReady && dir == ScsiDir::kOut))) {
        queue_data(d, tag);
    } else {
        d->fault = true;
    }
}

// Takes up finished transfers; false if there were none.
bool pump(UasDev* d) {
    usb::UsbXfer x{};
    bool any = false;
    while (usb::usb_pipe_next(d->hcd, &d->cmd, &x)) {
        any = true;
        d->fault |= x.state != usb::XferState::kDone;
    }
    usb::UsbPipe* const data[] = {&d->in, &d->out};
    for (usb::UsbPipe* p : data) {
        while (usb::usb_pipe_next(d->hcd, p, &x)) {
            any = true;
            Slot& s = d->slots[x.buf];
            s.moved = true;
            if (x.state != usb::XferState::kDone) d->fault = true;
            else if (s.cmd) s.cmd->moved = x.len;
        }
    }
    while (!d->fault && usb::usb_pipe_next(d->hcd, &d->status, &x)) {
        any = true;
        if (x.state != usb::XferState::kDone) {
            d->fault = true;
            break;
        }
        handle_iu(d, d->status.data(x.buf), x.len);
        if (!d->streams) queue_status(d, x.buf + 1u);
    }
    return any;
}

enum class Wait : uint8_t { kDone, kMore, kSettle }; // kSettle: only transfers that should have finished are left

// Runs until `check` says kDone; false after a fault or `limit` ms without progress.
template <class F> bool wait_for(UasDev* d, uint32_t limit, F&& check) {
    constexpr uint32_t kStepMs = 50;
    for (uint32_t ms = 0;;) {
        const uint32_t seen = usb::client_arm();
        const bool any = pump(d);
        if (d->fault) return false;
        const Wait w = check();
        if (w == Wait::kDone) return true;
        if (any) {
            ms = 0;
            continue;
        }
        if (ms >= (w == Wait::kSettle ? kSettleMs : limit)) return w == Wait::kSettle;
        if (!usb::client_wait(seen, kStepMs)) continue;
        ms += kStepMs;
        if (ms % 1000u == 0u) usr::still_working(*d->hcd->ring);
    }
}

template <class T> bool send(UasDev* d, uint32_t tag, const T& iu) {
    __builtin_memcpy(d->cmd.data(tag - 1u), &iu, sizeof(iu));
    if (!usb::usb_pipe_submit(d->hcd, &d->cmd, tag - 1u, sizeof(iu))) d->fault = true;
    return !d->fault;
}

bool reset_unit(UasDev* d) {
    const uint32_t tag = d->task_tag();
    TaskIu iu{};
    iu.id = kIuTask;
    abi::wr_be16(iu.tag, static_cast<uint16_t>(tag));
    iu.function = kTaskLunReset;
    d->response = -1;
    if (d->streams) queue_status(d, tag);
    return send(d, tag, iu) && wait_for(d, kTaskMs, [&] { return d->response >= 0 ? Wait::kDone : Wait::kMore; }) &&
           (d->response == kTaskComplete || d->response == kTaskSucceeded);
}

// Ends all commands: the host stops its transfers first, then the unit is reset. If that fails the interface is started
// over, and at last the device.
bool recover(UasDev* d) {
    for (Slot& s : d->slots) s = Slot{};
    auto restart = [&] {
        usb::UsbPipe* const pipes[] = {&d->out, &d->in, &d->status, &d->cmd};
        for (usb::UsbPipe* p : pipes) if (!usb::usb_pipe_recover(d->hcd, p)) return false;
        return true;
    };
    auto reopen = [&] {
        close_pipes(d);
        return select_setting(d, d->fn.alt) && open_pipes(d);
    };
    d->fault = false;
    d->resetting = true;
    bool ok = restart() && listen(d) && reset_unit(d);
    if (!ok) {
        d->fault = false;
        ok = reopen() && listen(d) && reset_unit(d);
    }
    if (!ok) {
        d->fault = false;
        ok = usb::client_reset(d->hcd) && select_setting(d, d->fn.alt) && open_pipes(d) && listen(d) && reset_unit(d);
    }
    d->resetting = false;
    if (ok) return true;
    d->dead = true;
    usr::KlogLine(*d->hcd->ring).s("usb-uas: disk does not answer after a reset");
    return false;
}

void uas_release(scsi::ScsiHba* hba, abi::IoRing& /*ring*/) {
    auto* d = reinterpret_cast<UasDev*>(hba);
    close_pipes(d);
    usb::client_close(d->hcd);
    usr::destroy(d);
}

void uas_exec(scsi::ScsiHba* hba, abi::IoRing& /*ring*/, uint8_t /*target*/, uint8_t lun, ScsiCmd* cmds, size_t count) {
    auto* d = reinterpret_cast<UasDev*>(hba);
    for (size_t i = 0; i < count; ++i) {
        cmds[i].status = 0xFFu;
        cmds[i].moved = 0u;
    }
    if (d->dead || count > d->slots.size()) return;

    d->fault = false;
    for (uint32_t i = 0; i < count && !d->fault; ++i) {
        ScsiCmd& c = cmds[i];
        const uint32_t tag = i + 1u;
        d->slots[i] = Slot{&c, false, false, false};
        if (c.len > hba->max_cmd_bytes) {
            d->fault = true;
            break;
        }
        if (c.dir == ScsiDir::kOut && c.len) __builtin_memcpy(d->out.data(i), c.buf, c.len);
        if (d->streams) {
            queue_status(d, tag);
            if (c.len) queue_data(d, tag);
        }
        CommandIu iu{};
        iu.id = kIuCommand;
        abi::wr_be16(iu.tag, static_cast<uint16_t>(tag));
        iu.lun[1] = lun;
        __builtin_memcpy(iu.cdb, c.cdb, sizeof(iu.cdb));
        (void)send(d, tag, iu);
    }

    bool ok = !d->fault && wait_for(d, kCommandMs, [&] {
        Wait w = Wait::kDone;
        for (const Slot& s : d->slots) {
            if (!s.cmd) continue;
            if (!s.done) return Wait::kMore;
            if (s.queued && !s.moved && s.cmd->status == scsi::kScsiStatusGood) w = Wait::kSettle;
        }
        return w;
    });
    for (uint32_t i = 0; i < count; ++i) {
        const Slot& s = d->slots[i];
        ScsiCmd& c = cmds[i];
        if (s.cmd && s.done && s.moved && c.dir == ScsiDir::kIn) __builtin_memcpy(c.buf, d->in.data(i), c.moved);
    }
    // A transfer the device had no use for would take the data of the next command with this tag.
    usb::UsbPipe* const data[] = {&d->in, &d->out};
    for (usb::UsbPipe* p : data) if (ok && p->tail != p->head) ok = usb::usb_pipe_recover(d->hcd, p);
    if (!ok) {
        for (uint32_t i = 0; i < count; ++i) if (!d->slots[i].done) cmds[i].status = scsi::kScsiStatusTaskAborted;
        const bool back = recover(d);
        for (uint32_t i = 0; i < count; ++i) if (!back && cmds[i].status == scsi::kScsiStatusTaskAborted) cmds[i].status = 0xFFu;
    }
    for (Slot& s : d->slots) s = Slot{};
}

// Bridges that Linux reports to fail in UAS mode; Bulk-Only is used instead.
constexpr struct {
    uint16_t vendor, product;
} kBulkOnly[] = {
    {0x0781u, 0x55E8u}, // SanDisk
    {0x090Cu, 0x2000u}, // Hiksemi external disk
    {0x0984u, 0x0301u}, // Apricorn
    {0x0B05u, 0x1932u}, // ASUS external disk
    {0x17EFu, 0x3899u}, // Thinkplus external disk
    {0x2537u, 0x1068u}, // Norelsys NS1068X
    {0x357Du, 0x7788u}, // JMicron JMS566
    {0x4971u, 0x1012u}, // Hitachi external disk
};

} // namespace

bool uas_suitable(const abi::UsbDevInfo& info, const uint8_t* cfg, const usb::UsbUasFunction& fn) {
    for (const auto& b : kBulkOnly) if (b.vendor == info.vendor && b.product == info.product) return false;
    const bool super = info.speed >= static_cast<uint8_t>(usb::UsbSpeed::kSuper);
    // ASMedia ASM1051 shares its IDs with the working ASM1053 (16 streams) and ASM1153 (bMaxPower 0).
    if (info.vendor == 0x174Cu && (info.product == 0x5106u || info.product == 0x55AAu) && cfg[8] &&
        (!super || fn.status.streams == 32u)) return false;
    // SuperSpeed requires streams, at least one for commands and one for task management.
    return !super || (info.max_streams >= 2u && fn.status.streams >= 2u && fn.in.streams >= 2u && fn.out.streams >= 2u);
}

BlkDev* open_uas_disk(const abi::UsbDevInfo& info, const usb::UsbUasFunction& fn) {
    auto* d = usr::make<UasDev>();
    if (!d) return nullptr;
    d->hcd = usb::client_open(info);
    d->fn = fn;
    d->streams = info.speed >= static_cast<uint8_t>(usb::UsbSpeed::kSuper);
    scsi::ScsiHba& b = d->base;
    b.name          = "usb-uas";
    b.max_targets   = 1u;
    b.host_id       = 0xFFu;
    b.max_cmd_bytes = info.max_buf < kDataBuf ? info.max_buf : kDataBuf;
    if (b.max_cmd_bytes == 0u) {
        if (d->hcd) usb::client_close(d->hcd);
        usr::destroy(d);
        return nullptr;
    }
    b.cdb16         = true;
    b.exec_queue    = uas_exec;
    b.release       = uas_release;

    uint32_t depth = kQueueBytes / b.max_cmd_bytes;
    if (d->streams) {
        uint32_t most = info.max_streams;
        const uint32_t pipes[] = {fn.status.streams, fn.in.streams, fn.out.streams};
        for (const uint32_t s : pipes) most = s < most ? s : most;
        while (depth > 1u && depth + 1u > most) depth /= 2u;
    }
    BlkDev* disk = nullptr;
    if (d->hcd && usb::client_claim(d->hcd, fn.iface_num, "blk-srv") && select_setting(d, fn.alt)) {
        bool open = d->slots.resize(depth) && open_pipes(d);
        while (!open && depth > 1u) { // a shorter queue takes less contiguous memory
            close_pipes(d);
            depth /= 2u;
            open = d->slots.resize(depth) && open_pipes(d);
        }
        b.queue_depth = depth;
        if (open && listen(d)) disk = scsi::attach_scsi_disk(&b, *d->hcd->ring);
        if (disk) {
            usr::KlogLine(*d->hcd->ring).s("usb-uas: disk with a queue of ").u(depth).s(d->streams ? ", streams" : ", no streams");
            return disk;
        }
        close_pipes(d);
        (void)select_setting(d, 0u);
    }
    usb::client_close(d->hcd);
    usr::destroy(d);
    return nullptr;
}

} // namespace blk
