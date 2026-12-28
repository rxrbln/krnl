// vrtl: the VirtIO network card
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_net.h"
#include "bridge.h"
#include "nat.h"

#include "libc/string.h"
#include "libc/unistd.h"

namespace vrtl {

using namespace hw;

VirtioNet::VirtioNet(Vm& vm, uint32_t lanes, uint64_t features, const uint8_t* mac)
    : VirtioDevice(vm, {kVirtioPciVendor, kVirtioPciNet, kVirtioIdNet, 0x02, 0x00},
                   features | kVirtioNetFMac | kVirtioNetFStatus | kVirtioNetFMergeable | (lanes > 1 ? kVirtioNetFMultiQueue | kVirtioNetFCtrlVq : 0u), lanes > 1 ? lanes * 2u + 1u : 2u),
      _lanes(new Lane[lanes]), _lane_count(lanes) {
    memcpy(_config.mac, mac, sizeof(_config.mac));
    _config.status = kVirtioNetLinkUp;
    _config.max_pairs = static_cast<uint16_t>(lanes);
    for (uint32_t i = 0; i < lanes; ++i) _lanes[i].card = this, _lanes[i].index = i;
}

VirtioNet::~VirtioNet() {
    __atomic_store_n(&_stopping, true, __ATOMIC_SEQ_CST);
    for (uint32_t i = 0; i < _lane_count; ++i) _lanes[i].waker.wake();
    for (uint32_t i = 0; i < _lane_count; ++i) _lanes[i].thread.join();
    for (const PublishedPort& p : _ports)
        if (p.fd >= 0) close(p.fd);
    for (uint32_t i = 0; i < _lane_count; ++i) {
        for (const PendingAccept& a : _lanes[i].pending_accepts) close(a.fd);
        delete _lanes[i].net;
    }
    delete[] _lanes;
}

// Nobody looks at the checksums of the guest, and the Nat takes and makes segments of any size.
VirtioNet* VirtioNet::user(Vm& vm, uint32_t lanes, const uint8_t* mac, usr::Vec<PublishedPort>& ports, uint32_t dns_ip) {
    if (!lanes) lanes = 1;
    if (lanes > kMaxLanes) lanes = kMaxLanes;
    VirtioNet* card = new VirtioNet(vm, lanes, kVirtioNetFCsum | kVirtioNetFGuestCsum | kVirtioNetFHostTso4 | kVirtioNetFGuestTso4, mac);
    for (uint32_t i = 0; i < lanes; ++i) {
        Nat* nat = new Nat(card->_lanes[i], mac);
        if (dns_ip) nat->set_dns(dns_ip);
        card->_lanes[i].net = nat;
        card->_lanes[i].nat = nat;
    }
    for (PublishedPort& p : ports) {
        if (!p.open()) {
            delete card;
            return nullptr;
        }
        if (!(p.udp ? card->_lanes[0].nat->publish(p.fd, p.guest) : card->_ports.push(p))) {
            close(p.fd);
            delete card;
            return nullptr;
        }
    }
    return card;
}

VirtioNet* VirtioNet::bridged(Vm& vm, const uint8_t* mac, const char* interface) {
    VirtioNet* card = new VirtioNet(vm, 1, 0, mac);
    if ((card->_lanes[0].net = Bridge::open(card->_lanes[0], interface)) != nullptr) return card;
    delete card;
    return nullptr;
}

void VirtioNet::start() {
    for (uint32_t i = 0; i < _lane_count; ++i)
        if (_lanes[i].waker.open()) _lanes[i].thread.start<Lane, &Lane::work>(_lanes[i]);
}

void VirtioNet::activate() {
    for (uint32_t i = 0; i < _lane_count; ++i) _lanes[i].waker.wake();
}

void VirtioNet::notify(uint32_t q) {
    if (_lane_count > 1 && q == control_queue()) return _lanes[0].waker.wake();
    if (q & 1u) return _lanes[q / 2u % _lane_count].waker.wake();
    for (uint32_t i = 0; i < _lane_count; ++i)
        if (receiving_index(i) == q) _lanes[i].waker.wake();
}

// running() is false: once each queue was locked, no thread has a frame of the guest.
void VirtioNet::reset() {
    for (uint32_t i = 0; i < queues(); ++i) Guard(queue(i).mutex);
    for (uint32_t i = 0; i < _lane_count; ++i) {
        Guard guard(_lanes[i].mutex);
        ++_lanes[i].resets; // the descriptors of its poll() are gone
        _lanes[i].sent_queues = 0;
        _lanes[i].net->reset();
        Guard tx_guard(_lanes[i].tx_mutex);
        _lanes[i].pending_tx.clear();
        for (const PendingAccept& a : _lanes[i].pending_accepts) close(a.fd);
        _lanes[i].pending_accepts.clear();
        _lanes[i].waker.wake();
    }
    __atomic_store_n(&_pairs, 1u, __ATOMIC_SEQ_CST);
}

// The guest tells how many pairs it uses.
void VirtioNet::control() {
    Virtqueue& q = queue(control_queue());
    Guard guard(q.mutex);
    Chain chain;
    const uint32_t limit = q.size;
    uint32_t handled = 0;
    do {
        bool any = false;
        while (handled < limit && running() && q.pop(_vm, chain)) {
            ++handled;
            any = true;
            struct [[gnu::packed]] {
                uint8_t type, command;
                uint16_t pairs;
            } request{};
            const bool ok = accepted(kVirtioNetFMultiQueue) && chain.get(0, request) && request.type == kVirtioNetCtrlMq && request.command == kVirtioNetCtrlMqPairs && request.pairs && request.pairs <= _lane_count;
            if (ok) __atomic_store_n(&_pairs, uint32_t{request.pairs}, __ATOMIC_SEQ_CST);
            q.put(_vm, chain.head(), chain.put(0, ok ? kVirtioNetCtrlOk : kVirtioNetCtrlError));
        }
        if (any) {
            q.publish(_vm);
            if (running()) interrupt(control_queue());
        }
    } while (handled < limit && running() && q.ask(_vm, true));
}

// The first lane accepts, and a connection goes to the network that has its flow.
void VirtioNet::accept_connections(const pollfd* fds) {
    for (const PublishedPort& p : _ports) {
        if (!fds++->revents) continue;
        uint32_t peer = 0;
        uint16_t peer_port = 0;
        for (int fd; (fd = p.accept(peer, peer_port)) >= 0;) {
            if (!running()) {
                close(fd);
                continue;
            }
            peer = Nat::seen_from_guest(peer);
            Lane& lane = _lanes[Nat::hash(p.guest, peer, peer_port) % _lane_count];
            bool queued = false;
            {
                Guard guard(lane.tx_mutex);
                if (running() && lane.pending_accepts.size() < Lane::kMaxPendingAccepts) {
                    lane.pending_accepts.push_back({fd, p.guest, peer, peer_port});
                    queued = true;
                }
            }
            if (queued) lane.waker.wake();
            else close(fd);
        }
    }
}

// Returns whether more frames wait. Releases tx_queue.mutex before delivering frames.
bool VirtioNet::transmit(Lane& lane, Chain& chain, TxBatch& local_tx, TxBatch& scratch) {
    constexpr size_t kEthBytes = 14, kMaxTxFrame = 65535u + kEthBytes, kMaxBatchBytes = 2u << 20;
    const uint32_t i = lane.index * 2u + 1u;
    const size_t hdr = header();
    const bool single_lane = _lane_count == 1;
    TxBatch& dst = single_lane ? local_tx : scratch;
    dst.clear();
    bool more = false;
    {
        Virtqueue& q = queue(i);
        Guard guard(q.mutex);
        const uint32_t limit = q.size;
        bool any = false;
        for (uint32_t count = 0; count < limit && dst.data.size() < kMaxBatchBytes && running() && q.pop(_vm, chain); ++count, any = true) {
            if (chain.readable() > hdr) {
                const size_t bytes = chain.readable() - hdr;
                if (bytes <= kMaxTxFrame) {
                    const size_t base = dst.data.size(), need = base + bytes;
                    if (need > dst.data.capacity()) {
                        const size_t doubled = dst.data.capacity() ? dst.data.capacity() * 2u : 65536u;
                        const size_t cap = doubled > kMaxBatchBytes ? kMaxBatchBytes : doubled;
                        dst.data.reserve(need > cap ? need : cap);
                    }
                    dst.data.resize(need);
                    chain.read(hdr, dst.data.data() + base, bytes);
                    dst.ends.push_back(static_cast<uint32_t>(need));
                }
            }
            q.put(_vm, chain.head(), 0);
        }
        if (any) {
            q.publish(_vm);
            if (running()) interrupt(i);
        }
        more = running() && q.ask(_vm, true);
    }
    if (single_lane) return more;
    for (uint32_t target = 0; target < _lane_count; ++target) lane.remote_scratch[target].clear();
    uint32_t start = 0;
    for (const uint32_t end : scratch.ends) {
        const uint8_t* const ptr = scratch.data.data() + start;
        const uint32_t len = end - start;
        const uint32_t target = Nat::hash(ptr, len) % _lane_count;
        if (target == lane.index) {
            const size_t base = local_tx.data.size();
            local_tx.data.resize(base + len);
            memcpy(local_tx.data.data() + base, ptr, len);
            local_tx.ends.push_back(static_cast<uint32_t>(base + len));
        } else {
            lane.remote_scratch[target].push_back({start, len});
        }
        start = end;
    }
    for (uint32_t target = 0; target < _lane_count; ++target) {
        if (target == lane.index || lane.remote_scratch[target].empty()) continue;
        Lane& to = _lanes[target];
        bool wake = false;
        {
            Guard guard(to.tx_mutex);
            if (running()) {
                for (const Slice& s : lane.remote_scratch[target]) {
                    if (to.pending_tx.ends.size() >= Lane::kMaxPendingTx || to.pending_tx.data.size() + s.len > kMaxBatchBytes) break;
                    const uint8_t* const ptr = scratch.data.data() + s.start;
                    const size_t base = to.pending_tx.data.size();
                    to.pending_tx.data.resize(base + s.len);
                    memcpy(to.pending_tx.data.data() + base, ptr, s.len);
                    to.pending_tx.ends.push_back(static_cast<uint32_t>(base + s.len));
                    wake = true;
                }
            }
        }
        if (wake) to.waker.wake();
    }
    return more;
}

void VirtioNet::Lane::flush_rx(bool include_current) {
    uint32_t sent = sent_queues;
    sent_queues = 0;
    const uint32_t cur_bit = 1u << (card->receiving_index(index) / 2u);
    uint32_t mask = include_current ? (sent | cur_bit) : sent;
    while (mask) {
        const uint32_t bit = static_cast<uint32_t>(__builtin_ctz(mask));
        mask &= mask - 1u;
        const uint32_t qi = bit * 2u;
        Virtqueue& q = card->queue(qi);
        Guard qg(q.mutex);
        if (sent & (1u << bit)) {
            q.publish(card->_vm);
            if (card->running()) card->interrupt(qi);
        }
        // Only arm ask() when the queue is empty so we never clobber ask_beyond() set by mergeable-buffer send().
        if (card->running() && q.waiting(card->_vm) == 0 && q.ask(card->_vm, true)) waker.wake();
    }
}

void VirtioNet::Lane::work() {
    Chain chain;
    TxBatch local_tx, scratch, remote_tx;
    std::vector<PendingAccept> accepts;
    usr::Vec<pollfd> fds;
    bool wake_in = false, first_iter = true;
    while (!__atomic_load_n(&card->_stopping, __ATOMIC_ACQUIRE)) {
        const bool was_woken = wake_in || first_iter;
        first_iter = false;
        waker.clear(wake_in);
        wake_in = false;
        fds.clear();
        fds.push({waker.fd(), POLLIN, 0});
        const size_t listeners = index == 0 ? card->_ports.size() : 0;
        for (size_t i = 0; i < listeners; ++i) fds.push({card->_ports[i].fd, POLLIN, 0});
        if (index == 0 && card->_lane_count > 1 && card->running()) card->control();
        local_tx.clear();
        const bool more = card->running() && card->transmit(*this, chain, local_tx, scratch);
        remote_tx.clear();
        accepts.clear();
        {
            Guard tx_guard(tx_mutex);
            remote_tx.data.swap(pending_tx.data);
            remote_tx.ends.swap(pending_tx.ends);
            accepts.swap(pending_accepts);
        }
        uint64_t due = kNever;
        uint32_t seen = 0;
        {
            Guard guard(mutex);
            if (card->running()) {
                for (const PendingAccept& a : accepts) {
                    if (nat) nat->accept(a.fd, a.guest_port, a.remote, a.remote_port);
                    else close(a.fd);
                }
                const bool has_tx = !local_tx.ends.empty() || !remote_tx.ends.empty();
                if (nat && has_tx) nat->set_now(now_ns());
                uint32_t pos = 0;
                for (const uint32_t end : local_tx.ends) {
                    if (nat) nat->input_at(local_tx.data.data() + pos, end - pos);
                    else net->input(local_tx.data.data() + pos, end - pos);
                    pos = end;
                }
                pos = 0;
                for (const uint32_t end : remote_tx.ends) {
                    if (nat) nat->input_at(remote_tx.data.data() + pos, end - pos);
                    else net->input(remote_tx.data.data() + pos, end - pos);
                    pos = end;
                }
                if (has_tx || !accepts.empty() || was_woken) {
                    net->flush();
                    flush_rx(true);
                }
            } else {
                for (const PendingAccept& a : accepts) close(a.fd);
            }
            net->add_fds(fds);
            seen = resets;
            due = net->deadline();
        }
        const uint64_t now = now_ns();
        int ms = -1;
        if (more || due <= now) {
            ms = 0;
        } else if (due != kNever) {
            const uint64_t wait_ms = (due - now + 999'999u) / 1'000'000u;
            ms = wait_ms > 60'000u ? 60'000 : static_cast<int>(wait_ms);
        }
        if (__atomic_load_n(&card->_stopping, __ATOMIC_ACQUIRE)) break;
        const int r = poll(fds.data(), static_cast<nfds_t>(fds.size()), ms);
        if (__atomic_load_n(&card->_stopping, __ATOMIC_ACQUIRE)) break;
        if (r > 0) wake_in = (fds[0].revents & POLLIN) != 0;
        if (r > 0 && listeners) card->accept_connections(fds.data() + 1);
        Guard guard(mutex);
        const pollfd* ready = fds.data() + 1 + listeners;
        const pollfd* const end = fds.data() + fds.size();
        if (card->running() && seen == resets) {
            bool sock_ready = false;
            if (r > 0) {
                for (const pollfd* p = ready; p < end; ++p) {
                    if (p->revents) {
                        sock_ready = true;
                        break;
                    }
                }
            }
            if (nat) {
                const uint64_t svc_now = (sock_ready || due != kNever) ? now_ns() : 0;
                if (sock_ready || (due != kNever && svc_now >= due)) {
                    nat->service(ready, end, svc_now);
                    flush_rx(false);
                }
            } else if (sock_ready) {
                net->service(ready, now_ns());
                flush_rx(false);
            }
        }
    }
}

bool VirtioNet::Lane::room() const {
    if (!card->running()) return false;
    Virtqueue& q = card->receiving(index);
    Guard guard(q.mutex);
    if (!card->running()) return false;
    return q.waiting(card->_vm) != 0 || q.ask(card->_vm, true);
}

// Without mergeable buffers the frame has to fit into the first one.
bool VirtioNet::Lane::send(const Frame& f) {
    if (!card->running()) return false;
    Vm& vm = card->_vm;
    const uint32_t qi = card->receiving_index(index);
    Virtqueue& q = card->queue(qi);
    Guard guard(q.mutex);
    if (!card->running()) return false;
    const size_t head = card->header(), all = head + f.head_bytes + f.bytes;
    size_t at;
    auto fill = [&](Chain& chain, size_t from) { // with the rest of the frame
        const size_t start = at;
        while (from < chain.writable() && at < all) {
            const size_t done = at - head;
            const bool data = done >= f.head_bytes;
            const size_t left = data ? all - at : f.head_bytes - done, room = chain.writable() - from, n = left < room ? left : room;
            chain.write(from, data ? f.data + (done - f.head_bytes) : f.head + done, n);
            from += n, at += n;
        }
        return at - start;
    };
    for (uint32_t tries = 0; tries < 2u; ++tries) {
        at = head;
        if (!q.pop(vm, first) && (!q.ask(vm, true) || !q.pop(vm, first))) return false;
        if (first.writable() <= head) {
            q.put(vm, first.head(), 0);
            sent_queues |= 1u << (qi / 2u);
            return false;
        }
        used.clear();
        const uint32_t first_len = static_cast<uint32_t>(head + fill(first, head));
        if (!used.push({first.head(), first_len})) {
            q.unpop(1);
            return false;
        }
        bool dry = false; // the queue ran out of buffers
        while (at < all && card->accepted(kVirtioNetFMergeable) && first_len && used.size() < q.size && used.size() < 0xFFFFu) {
            if (!q.pop(vm, more)) {
                dry = true;
                break;
            }
            const size_t got = fill(more, 0);
            if (!used.push({more.head(), static_cast<uint32_t>(got)})) {
                q.unpop(static_cast<uint16_t>(used.size() + 1u));
                return false;
            }
            if (got == 0) break;
        }
        if (at >= all) break;
        const uint16_t seen = q.popped();
        q.unpop(static_cast<uint16_t>(used.size()));
        if (!dry || !q.ask_beyond(vm, seen)) return false;
        if (tries + 1u == 2u) {
            waker.wake();
            return false;
        }
    }
    VirtioNetHdr h{};
    if (f.checksum_at) {
        constexpr uint16_t kTcpChecksum = 16;
        h.flags = kVirtioNetHdrNeedsCsum, h.csum_start = f.checksum_at, h.csum_offset = kTcpChecksum;
    } else if (completes_checksums()) {
        h.flags = kVirtioNetHdrDataValid;
    }
    if (f.segment) h.gso_type = kVirtioNetGsoTcp4, h.gso_size = f.segment, h.hdr_len = static_cast<uint16_t>(f.head_bytes);
    first.put(0, h);
    if (head > sizeof(h)) first.put(sizeof(h), card->accepted(kVirtioNetFMergeable) ? static_cast<uint16_t>(used.size()) : uint16_t{0});
    for (const VirtqUsedElem& u : used) q.put(vm, static_cast<uint16_t>(u.id), u.len);
    sent_queues |= 1u << (qi / 2u);
    return true;
}

} // namespace vrtl
