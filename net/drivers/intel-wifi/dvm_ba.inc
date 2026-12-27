// Intel DVM Block Ack negotiation and aggregate transmit queue management
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

// The shared station reorders TID 0 before its replay checks. Reserve enough
// space to release a whole 64-frame window into the Ethernet receive FIFO.
struct DvmBlockAck : wifi::BlockAck {
    Extension storage{};
    DvmBlockAck() { extra = &storage; }
};

bool send_link_quality(LegacyDvmDev* d, uint8_t sta_id, bool async = false);
void dvm_drain_txq(LegacyDvmDev* d, uint32_t timeout_ms);

void dvm_kick(void* ctx) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (!d->agg_dirty) return;
    auto& q = d->trans.txq[2];
    nic_dma_wmb();
    w32(d->trans.mmio, kHbusTargWptr, (q.hw_qid << 8) | q.write_ptr);
    d->agg_dirty = false;
}

// The scheduler reports the next outstanding SSN, not the last sent index.
// The 256-entry hardware ring has at most 48 live software buffers.
unsigned dvm_complete(LegacyDvmDev* d, uint8_t next) {
    auto& q = d->trans.txq[2];
    const unsigned n = uint8_t(next - q.read_ptr);
    if (n > uint8_t(q.write_ptr - q.read_ptr)) return 0;
    for (unsigned i = 0; i < n; ++i) q.clear_tx_key(q.read_ptr + i);
    q.read_ptr = next;
    // DELBA may arrive while the scheduler still owns buffers.
    if (n && !d->agg_limit && q.read_ptr == q.write_ptr)
        (void)d->trans.configure_dvm_txq(0, 0);
    return n;
}

bool dvm_reset_ba_txq(LegacyDvmDev* d, bool refresh_lq) {
    if (!d->chip->is_6300()) return true;
    dvm_kick(d);
    const bool was_agg = d->agg_limit != 0;
    d->agg_limit = 0;
    d->agg_dirty = false;
    auto& q = d->trans.txq[2];
    if (d->trans.fw_alive && q.read_ptr != q.write_ptr) {
        dvm_drain_txq(d, 250u);
    }
    bool ok = true;
    if (d->trans.fw_alive && (was_agg || q.read_ptr != q.write_ptr)) {
        ok = d->trans.configure_dvm_txq(0, 0, true);
    }
    q.clear_all_tx_keys();
    q.read_ptr = q.write_ptr = 0;
    if (refresh_lq && was_agg && d->trans.fw_alive && d->ap_sta_added) {
        (void)send_link_quality(d, kApStaId);
    }
    return ok;
}

bool dvm_configure_ba(void* ctx, bool tx, uint16_t ssn, unsigned win) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (!d->ba || !d->trans.fw_alive || win > (tx ? d->ba->tx_window : d->ba->capacity())) return false;
    if (tx && !win) {
        return dvm_reset_ba_txq(d, true);
    }
    if (!d->ap_sta_added) return false;

    // DVM uses the immediate BA fields of REPLY_ADD_STA, without an
    // explicit window size. The ADDBA response carries the negotiated size.
    constexpr uint8_t kModify = 1, kAddBa = 0x08, kRemoveBa = 0x10, kSuccess = 1;
    IwlDvmAddStaCmd cmd{};
    cmd.mode = kModify;
    __builtin_memcpy(cmd.sta.addr, d->cur_bssid, sizeof(cmd.sta.addr));
    cmd.sta.sta_id = kApStaId;
    constexpr uint8_t kModifyTidDisable = 0x02;
    cmd.sta.modify_mask = tx ? kModifyTidDisable : (win ? kAddBa : kRemoveBa);
    // Both the add and remove TID fields are zero for best effort.
    if (!tx && win) cmd.add_immediate_ba_ssn = abi::cpu_to_le16(ssn);

    uint8_t status = 0;
    uint32_t len = sizeof(status);
    if (!d->trans.send_cmd(kCmdAddSta, &cmd, sizeof(cmd), &status, &len) || !len || status != kSuccess)
        return false;
    if (!tx) return true;
    if (!d->trans.configure_dvm_txq(ssn, win)) return false;
    d->agg_limit = win;
    if (send_link_quality(d, kApStaId)) return true;
    d->agg_limit = 0;
    (void)d->trans.configure_dvm_txq(0, 0);
    return false;
}

void dvm_setup_ba(LegacyDvmDev* d, wifi::WifiRadio& radio) {
    // Leave descriptor headroom for retransmissions and management traffic.
    radio.tx_congested = [](void* ctx) {
        auto* dev = static_cast<LegacyDvmDev*>(ctx);
        const bool agg = dev->ba && dev->ba->tx;
        const auto& q = dev->trans.txq[agg ? 2 : 1];
        // Leave four entries of a full 48-frame agreement for control
        // traffic. Keep the shorter limit on the non-aggregated queue.
        const unsigned limit = agg ? (dev->agg_limit < 44 ? dev->agg_limit : 44) : 16;
        return uint8_t(q.write_ptr - q.read_ptr) >= limit;
    };
    radio.tx_pending = [](void* ctx) {
        auto* dev = static_cast<LegacyDvmDev*>(ctx);
        const auto& q = dev->trans.txq[dev->ba && dev->ba->tx ? 2 : 1];
        return q.read_ptr != q.write_ptr;
    };
    void* mem = usr::malloc(sizeof(DvmBlockAck));
    if (!mem) return; // Decline BA rather than acknowledge frames we cannot reorder.
    radio.ba = d->ba = new (mem) DvmBlockAck{};
    radio.ba->tx_window = 48;
    radio.kick_ba = dvm_kick;
    radio.configure_ba = dvm_configure_ba;
    radio.ampdu_64k = true;
}
