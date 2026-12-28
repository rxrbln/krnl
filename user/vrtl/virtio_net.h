// vrtl: the VirtIO network card
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "net.h"
#include "publish.h"
#include "virtio.h"

#include <deque>
#include <vector>

namespace vrtl {

class Nat;

// A pair of queues for each lane, up to one per CPU. A lane is a thread that carries the frames of its sending queue to the
// networks, and those of its own network to a receiving queue. The guest's TCP flows are spread over the networks.
class VirtioNet : public VirtioDevice {
public:
    static constexpr uint32_t kMaxLanes = 8;

    // On NATs with some ports of the host, or on an interface of it; nullptr if that does not work
    static VirtioNet* user(Vm& vm, uint32_t lanes, const uint8_t* mac, usr::Vec<PublishedPort>& ports, uint32_t dns_ip = 0);
    static VirtioNet* bridged(Vm& vm, const uint8_t* mac, const char* interface);
    ~VirtioNet() override;

private:
    struct TxBatch {
        std::vector<uint8_t> data;
        std::vector<uint32_t> ends;
        void clear() { data.clear(), ends.clear(); }
    };
    struct PendingAccept {
        int fd;
        uint16_t guest_port;
        uint32_t remote;
        uint16_t remote_port;
    };
    struct Slice {
        uint32_t start, len;
    };
    struct Lane final : Link {
        static constexpr size_t kMaxPendingTx = 256, kMaxPendingAccepts = 64;

        VirtioNet* card = nullptr;
        Net* net = nullptr;
        Nat* nat = nullptr;
        uint32_t index = 0;
        Thread thread;
        Waker waker;
        Mutex mutex; // for net and what follows; comes before rx queue mutex and tx_mutex
        Mutex tx_mutex; // for cross-lane pending_tx and pending_accepts
        TxBatch pending_tx;
        std::vector<PendingAccept> pending_accepts;
        std::vector<Slice> remote_scratch[kMaxLanes];
        uint32_t resets = 0, sent_queues = 0;
        Chain first, more;
        usr::Vec<hw::VirtqUsedElem> used;

        bool room() const override;
        bool send(const Frame& f) override;
        bool completes_checksums() const override { return card->accepted(hw::kVirtioNetFGuestCsum); }
        bool takes_segments() const override { return card->accepted(hw::kVirtioNetFGuestTso4); }
        void flush_rx(bool include_current);
        void work();
    };

    VirtioNet(Vm& vm, uint32_t lanes, uint64_t features, const uint8_t* mac);

    void start() override;
    void notify(uint32_t queue) override;
    void activate() override;
    void reset() override;
    const uint8_t* config(size_t& size) const override {
        size = _lane_count > 1 ? sizeof(_config) : offsetof(hw::VirtioNetConfig, max_pairs);
        return reinterpret_cast<const uint8_t*>(&_config);
    }

    uint32_t control_queue() const { return accepted(hw::kVirtioNetFMultiQueue) ? _lane_count * 2u : 2u; }
    Virtqueue& receiving(uint32_t lane) { return queue(receiving_index(lane)); }
    uint32_t receiving_index(uint32_t lane) const { return lane % __atomic_load_n(&_pairs, __ATOMIC_SEQ_CST) * 2u; }
    size_t header() const { return sizeof(hw::VirtioNetHdr) + (accepted(hw::kVirtioFVersion1) || accepted(hw::kVirtioNetFMergeable) ? sizeof(uint16_t) : 0u); }
    bool transmit(Lane& lane, Chain& chain, TxBatch& local_tx, TxBatch& scratch);
    void control();
    void accept_connections(const pollfd* fds);

    hw::VirtioNetConfig _config{};
    Lane* _lanes;
    uint32_t _lane_count, _pairs = 1; // _pairs: what the guest uses
    bool _stopping = false;
    usr::Vec<PublishedPort> _ports;
};

} // namespace vrtl
