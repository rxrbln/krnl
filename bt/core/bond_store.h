// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "smp.h"

namespace bt {

// Wire format independent of compiler padding and host byte order.
struct BondStore {
    enum Profile : uint8_t { None, Hid, Xbox, Audio };
    static constexpr size_t header = 18, record = 33;
    uint8_t bytes[header + SmpManager::kMaxBonds * record]{};

    size_t encode(const SmpManager& smp, BdAddr local, BdAddr peer, Profile profile) {
        bytes[0] = 'K'; bytes[1] = 'B'; bytes[2] = 1;
        bytes[3] = static_cast<uint8_t>(smp.bond_count());
        if (!smp.find_bond(peer, false)) profile = None;
        bytes[4] = profile;
        for (unsigned j = 0; j < 6; ++j) {
            bytes[5+j] = local.b[j];
            bytes[11+j] = profile == None ? 0 : peer.b[j];
        }
        size_t n = header;
        for (size_t i = 0; i < SmpManager::kMaxBonds; ++i) {
            const auto& b = smp.bonds()[i];
            if (!b.valid) continue;
            bytes[n++] = b.is_le;
            for (auto v : b.addr.b) bytes[n++] = v;
            for (auto v : b.key) bytes[n++] = v;
            bytes[n++] = static_cast<uint8_t>(b.ediv);
            bytes[n++] = static_cast<uint8_t>(b.ediv >> 8);
            for (auto v : b.rand) bytes[n++] = v;
        }
        return n;
    }

    bool decode(size_t len, SmpManager& smp, BdAddr local, BdAddr& peer, Profile& profile) const {
        if (len < header || len > sizeof(bytes) || bytes[0] != 'K' || bytes[1] != 'B' ||
            bytes[2] != 1 || len != header + bytes[3] * record || bytes[4] > Audio ||
            bytes[17] || local.is_zero() || smp.bond_count()) return false;
        BdAddr target{};
        for (unsigned j = 0; j < 6; ++j) {
            if (local.b[j] != bytes[5+j]) return false;
            target.b[j] = bytes[11+j];
        }
        SmpManager::Bond entries[SmpManager::kMaxBonds]{};
        bool found = false;
        size_t n = header;
        for (unsigned i = 0; i < bytes[3]; ++i) {
            auto& b = entries[i];
            if (bytes[n] > 1) return false;
            b.is_le = bytes[n++] != 0;
            for (auto& v : b.addr.b) v = bytes[n++];
            if (b.addr.is_zero()) return false;
            for (unsigned k = 0; k < i; ++k)
                if (entries[k].addr == b.addr && entries[k].is_le == b.is_le) return false;
            for (auto& v : b.key) v = bytes[n++];
            b.ediv = bytes[n] | (bytes[n+1] << 8);
            n += 2;
            for (auto& v : b.rand) v = bytes[n++];
            if (!b.is_le && target == b.addr) found = true;
        }
        if (bytes[4] != None && !found) return false;
        for (unsigned i = 0; i < bytes[3]; ++i) smp.store_bond(entries[i]);
        peer = target;
        profile = static_cast<Profile>(bytes[4]);
        return true;
    }
};

// Only the selected Classic peer may initiate a reconnect. The profile
// must wait for encryption on that exact ACL handle, including handle 0.
struct ClassicReconnect {
    BdAddr peer{};
    BondStore::Profile profile = BondStore::None;
    bool listening = false;
    static constexpr uint16_t idle = 0xffff;
    uint16_t pending = idle;

    void listen(Hci& hci, const SmpManager& smp) {
        bool want = profile != BondStore::None && smp.find_bond(peer, false);
        if (want != listening) {
            const uint8_t scan = want ? 2 : 0; // Page scan only, never inquiry scan
            if (hci.send_cmd(kHciOpWriteScanEnable, &scan, 1)) listening = want;
        }
    }

    bool allow(const SmpManager& smp, BdAddr addr) const {
        return listening && profile != BondStore::None && addr == peer && smp.find_bond(addr, false);
    }

    bool connected(Hci& hci, const SmpManager& smp, const Hci::Connection& c) {
        if (c.link_type != LinkType::kBrEdr || !allow(smp, c.peer)) return false;
        if (c.encrypted || hci.send_set_conn_encryption(c.handle, true)) pending = c.handle;
        else hci.disconnect(c.handle);
        return true;
    }

    bool ready(const Hci& hci, const SmpManager& smp) {
        if (pending == idle) return false;
        auto* c = hci.find_connection(pending);
        if (!c || c->link_type != LinkType::kBrEdr || !allow(smp, c->peer)) {
            pending = idle;
            return false;
        }
        if (!c->encrypted) return false;
        pending = idle;
        return true;
    }
};

} // namespace bt
