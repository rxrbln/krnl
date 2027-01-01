// Freestanding Bluetooth Security Manager (Classic SSP/PIN + BLE SMP) for krnl bt-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bt/core/smp.h"

#include "crypto/aes.h"

namespace bt {

namespace {

inline uint16_t get_le16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline void copy_bytes(uint8_t* dst, const uint8_t* src, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = src[i];
}

inline void zero_bytes(uint8_t* dst, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = 0u;
}

inline void reverse16(uint8_t dst[16], const uint8_t src[16]) {
    for (size_t i = 0; i < 16; ++i) dst[i] = src[15 - i];
}

// Bluetooth Core Spec e(key, plaintext) operating on little-endian wire buffers.
void smp_e_le(const uint8_t key_le[16], const uint8_t plain_le[16], uint8_t out_le[16]) {
    uint8_t key_be[16];
    uint8_t plain_be[16];
    uint8_t out_be[16];
    reverse16(key_be, key_le);
    reverse16(plain_be, plain_le);

    crypto::Aes128(key_be).encrypt(plain_be, out_be);

    reverse16(out_le, out_be);
}

} // namespace

void smp_c1(const uint8_t k[16], const uint8_t r[16],
            const uint8_t preq[7], const uint8_t pres[7],
            uint8_t iat, const uint8_t ia[6],
            uint8_t rat, const uint8_t ra[6],
            uint8_t out[16]) {
    // p1 = pres || preq || rat' || iat' (MSB..LSB)
    // In little-endian wire order (LSB..MSB): iat', rat', preq[0..6], pres[0..6]
    uint8_t p1[16];
    p1[0] = static_cast<uint8_t>(iat & 0x01u);
    p1[1] = static_cast<uint8_t>(rat & 0x01u);
    copy_bytes(p1 + 2, preq, 7);
    copy_bytes(p1 + 9, pres, 7);

    uint8_t tmp[16];
    for (size_t i = 0; i < 16; ++i) {
        tmp[i] = static_cast<uint8_t>(r[i] ^ p1[i]);
    }

    uint8_t e1[16];
    smp_e_le(k, tmp, e1);

    // p2 = padding(4B zero) || ia || ra (MSB..LSB)
    // In little-endian wire order (LSB..MSB): ra[0..5], ia[0..5], 0, 0, 0, 0
    uint8_t p2[16];
    copy_bytes(p2 + 0, ra, 6);
    copy_bytes(p2 + 6, ia, 6);
    p2[12] = 0u;
    p2[13] = 0u;
    p2[14] = 0u;
    p2[15] = 0u;

    for (size_t i = 0; i < 16; ++i) {
        tmp[i] = static_cast<uint8_t>(e1[i] ^ p2[i]);
    }
    smp_e_le(k, tmp, out);
}

void smp_s1(const uint8_t k[16], const uint8_t r1[16], const uint8_t r2[16],
            uint8_t out[16]) {
    // r' = r1' || r2' (MSB..LSB), where r1' and r2' are the lower 64 bits of r1 and r2.
    // In little-endian wire order (LSB..MSB): r2[0..7], r1[0..7]
    uint8_t r_prime[16];
    copy_bytes(r_prime + 0, r2, 8);
    copy_bytes(r_prime + 8, r1, 8);
    smp_e_le(k, r_prime, out);
}

void SmpManager::attach(Hci* hci, L2cap* l2cap) {
    hci_ = hci;
    l2cap_ = l2cap;

    if (hci_) {
        Hci::SecurityHandler sec{};
        sec.ctx = this;
        sec.on_pin_code_request = [](void* ctx, const BdAddr& addr) {
            static_cast<SmpManager*>(ctx)->on_pin_code_request(addr);
        };
        sec.on_link_key_request = [](void* ctx, const BdAddr& addr) {
            static_cast<SmpManager*>(ctx)->on_link_key_request(addr);
        };
        sec.on_link_key_notification = [](void* ctx, const BdAddr& addr,
                                          const uint8_t key[16], uint8_t key_type) {
            static_cast<SmpManager*>(ctx)->on_link_key_notification(addr, key, key_type);
        };
        sec.on_io_capability_request = [](void* ctx, const BdAddr& addr) {
            static_cast<SmpManager*>(ctx)->on_io_capability_request(addr);
        };
        sec.on_user_confirmation_request = [](void* ctx, const BdAddr& addr,
                                              uint32_t numeric_value) {
            static_cast<SmpManager*>(ctx)->on_user_confirmation_request(addr, numeric_value);
        };
        sec.on_simple_pairing_complete = [](void* ctx, uint8_t status, const BdAddr& addr) {
            static_cast<SmpManager*>(ctx)->on_simple_pairing_complete(status, addr);
        };
        sec.on_encryption_change = [](void* ctx, uint8_t status, uint16_t conn_handle,
                                      uint8_t enabled) {
            static_cast<SmpManager*>(ctx)->on_encryption_change(status, conn_handle, enabled);
        };
        hci_->set_security_handler(sec);
    }

    if (l2cap_) {
        l2cap_->register_fixed_cid(
            kCidSmp,
            [](void* ctx, uint16_t conn_handle, const uint8_t* data, size_t len) {
                static_cast<SmpManager*>(ctx)->on_smp_rx(conn_handle, data, len);
            },
            this);
        l2cap_->set_disconnect_listener([](void* ctx, uint16_t conn_handle) {
            static_cast<SmpManager*>(ctx)->on_disconnect(conn_handle);
        }, this);
    }
}

void SmpManager::set_default_pin(const char* pin) {
    if (!pin) {
        default_pin_[0] = '\0';
        default_pin_len_ = 0;
        return;
    }
    uint8_t n = 0;
    while (n < 16u && pin[n] != '\0') {
        default_pin_[n] = pin[n];
        ++n;
    }
    default_pin_[n] = '\0';
    default_pin_len_ = n;
}

void SmpManager::set_pair_callback(PairCompleteCb cb, void* ctx) {
    pair_cb_ = cb;
    pair_ctx_ = ctx;
}

const SmpManager::Bond* SmpManager::find_bond(const BdAddr& addr) const {
    for (size_t i = 0; i < kMaxBonds; ++i) {
        if (bonds_[i].valid && bonds_[i].addr == addr) return &bonds_[i];
    }
    return nullptr;
}

const SmpManager::Bond* SmpManager::find_bond(const BdAddr& addr, bool is_le) const {
    for (size_t i = 0; i < kMaxBonds; ++i) {
        if (bonds_[i].valid && bonds_[i].is_le == is_le && bonds_[i].addr == addr) {
            return &bonds_[i];
        }
    }
    return nullptr;
}

bool SmpManager::store_bond(const Bond& b) {
    // Update existing entry if matching address and link type
    for (size_t i = 0; i < kMaxBonds; ++i) {
        if (bonds_[i].valid && bonds_[i].addr == b.addr && bonds_[i].is_le == b.is_le) {
            bonds_[i] = b;
            bonds_[i].valid = true;
            ++revision_;
            return true;
        }
    }
    for (size_t i = 0; i < kMaxBonds; ++i) {
        if (!bonds_[i].valid) {
            bonds_[i] = b;
            bonds_[i].valid = true;
            ++revision_;
            return true;
        }
    }
    return false;
}

bool SmpManager::remove_bond(const BdAddr& addr) {
    bool removed = false;
    for (size_t i = 0; i < kMaxBonds; ++i) {
        if (bonds_[i].valid && bonds_[i].addr == addr) {
            bonds_[i] = Bond{};
            removed = true;
        }
    }
    if (removed) ++revision_;
    return removed;
}

size_t SmpManager::bond_count() const {
    size_t n = 0;
    for (size_t i = 0; i < kMaxBonds; ++i) {
        if (bonds_[i].valid) ++n;
    }
    return n;
}

// --- Classic SSP & Legacy PIN ---

void SmpManager::on_pin_code_request(const BdAddr& addr) {
    if (!hci_) return;
    if (!find_bond(addr, false) && default_pin_len_ > 0) {
        hci_->send_pin_reply(addr, default_pin_, default_pin_len_);
    } else {
        hci_->send_pin_neg_reply(addr);
    }
}

void SmpManager::on_link_key_request(const BdAddr& addr) {
    if (!hci_) return;
    const Bond* b = find_bond(addr, false);
    if (b) {
        hci_->send_link_key_reply(addr, b->key);
    } else {
        hci_->send_link_key_neg_reply(addr);
    }
}

void SmpManager::on_link_key_notification(const BdAddr& addr, const uint8_t key[16],
                                          uint8_t /*key_type*/) {
    Bond b{};
    b.addr = addr;
    copy_bytes(b.key, key, 16);
    b.is_le = false;
    b.valid = true;
    store_bond(b);
}

void SmpManager::on_io_capability_request(const BdAddr& addr) {
    if (!hci_) return;
    if (find_bond(addr, false)) {
        // A reconnect must use the stored key. Require unpair before replacing it.
        uint8_t deny[7]{};
        copy_bytes(deny, addr.b, 6);
        deny[6] = 0x18; // Pairing not allowed
        hci_->send_cmd(kHciOpIoCapReqNegReply, deny, sizeof(deny));
        return;
    }
    // IO_Capability = 0x03 (NoInputNoOutput -> Just Works)
    // OOB_Data_Present = 0x00 (Not present)
    // Authentication_Requirements = 0x04 (MITM Not Required - General Bonding)
    hci_->send_io_cap_reply(addr, 0x03u, 0x00u, 0x04u);
}

void SmpManager::on_user_confirmation_request(const BdAddr& addr, uint32_t /*numeric_value*/) {
    if (!hci_) return;
    hci_->send_user_confirm_reply(addr, !find_bond(addr, false));
}

void SmpManager::on_simple_pairing_complete(uint8_t status, const BdAddr& addr) {
    if (pair_cb_) {
        uint16_t handle = 0;
        if (hci_) {
            if (const Hci::Connection* c = hci_->find_connection_by_addr(addr)) {
                handle = c->handle;
            }
        }
        pair_cb_(pair_ctx_, handle, addr, status == 0);
    }
}

// --- BLE SMP Initiator ---

bool SmpManager::pair_le(uint16_t conn_handle, const BdAddr& local_addr,
                         const BdAddr& peer_addr, AddrType peer_addr_type,
                         AddrType local_addr_type) {
    if (!l2cap_ || !hci_) return false;

    le_ = LeSession{};
    if (!random_ || !random_(random_ctx_, le_.mrand, sizeof(le_.mrand))) return false;
    le_.conn_handle = conn_handle & 0x0FFFu;
    le_.local_addr = local_addr;
    le_.local_addr_type = local_addr_type;
    le_.peer_addr = peer_addr;
    le_.peer_addr_type = peer_addr_type;

    // Pairing Request (7 bytes):
    // [0] Code = 0x01
    // [1] IO Cap = 0x03 (NoInputNoOutput)
    // [2] OOB Data = 0x00 (Not Present)
    // [3] AuthReq = 0x01 (Bonding, no MITM, legacy)
    // [4] Max Enc Key Size = 16
    // [5] Initiator Key Dist = 0x01 (EncKey)
    // [6] Responder Key Dist = 0x01 (EncKey)
    le_.preq[0] = kSmpPairingReq;
    le_.preq[1] = 0x03u;
    le_.preq[2] = 0x00u;
    le_.preq[3] = 0x01u;
    le_.preq[4] = 16u;
    le_.preq[5] = 0x01u;
    le_.preq[6] = 0x01u;

    le_.state = LePairState::kWaitPairingRsp;
    return l2cap_->send_fixed(le_.conn_handle, kCidSmp, le_.preq, sizeof(le_.preq));
}

bool SmpManager::encrypt_le_bonded(uint16_t conn_handle, const BdAddr& peer_addr) {
    if (!hci_) return false;
    const Hci::Connection* conn = hci_->find_connection(conn_handle);
    if (!conn || conn->link_type != LinkType::kLe || conn->peer != peer_addr) return false;
    const Bond* b = find_bond(peer_addr, true);
    if (!b) return false;
    return hci_->send_le_start_encryption(conn_handle, b->rand, b->ediv, b->key);
}

void SmpManager::fail_le(uint8_t reason, bool send_pdu) {
    if (send_pdu && l2cap_ && le_.conn_handle != 0) {
        const uint8_t pdu[2] = {kSmpPairingFailed, reason};
        l2cap_->send_fixed(le_.conn_handle, kCidSmp, pdu, sizeof(pdu));
    }
    const uint16_t h = le_.conn_handle;
    const BdAddr peer = le_.peer_addr;
    le_.state = LePairState::kFailed;
    if (pair_cb_) pair_cb_(pair_ctx_, h, peer, false);
}

void SmpManager::on_encryption_change(uint8_t status, uint16_t conn_handle, uint8_t enabled) {
    if (le_.state != LePairState::kWaitEncrypt) return;
    if ((conn_handle & 0x0FFFu) != le_.conn_handle) return;

    if (status != 0 || enabled == 0) {
        fail_le(0x08u /* Unspecified */, false);
        return;
    }
    // Wait for responder's Encryption_Information (0x06) + Master_Identification (0x07)
    le_.state = LePairState::kWaitKeyDist;
}

void SmpManager::on_disconnect(uint16_t conn_handle) {
    if (le_.conn_handle == (conn_handle & 0x0FFFu)) le_ = LeSession{};
}

void SmpManager::on_smp_rx(uint16_t conn_handle, const uint8_t* data, size_t len) {
    if (!data || len < 1) return;
    if ((conn_handle & 0x0FFFu) != le_.conn_handle) return;

    const uint8_t code = data[0];
    if (code == kSmpPairingFailed) {
        fail_le(len >= 2 ? data[1] : 0x08u, false);
        return;
    }

    const uint8_t tk_zero[16] = {}; // Just Works TK = 0

    switch (code) {
    case kSmpPairingRsp: {
        if (le_.state != LePairState::kWaitPairingRsp || len < 7) return;
        copy_bytes(le_.pres, data, 7);

        uint8_t pdu[17];
        pdu[0] = kSmpPairingConfirm;
        smp_c1(tk_zero, le_.mrand, le_.preq, le_.pres,
               static_cast<uint8_t>(le_.local_addr_type), le_.local_addr.b,
               static_cast<uint8_t>(le_.peer_addr_type), le_.peer_addr.b,
               pdu + 1);
        le_.state = LePairState::kWaitConfirm;
        if (l2cap_) l2cap_->send_fixed(le_.conn_handle, kCidSmp, pdu, sizeof(pdu));
        break;
    }
    case kSmpPairingConfirm: {
        if (le_.state != LePairState::kWaitConfirm || len < 17) return;
        copy_bytes(le_.sconfirm, data + 1, 16);

        uint8_t pdu[17];
        pdu[0] = kSmpPairingRandom;
        copy_bytes(pdu + 1, le_.mrand, 16);
        le_.state = LePairState::kWaitRandom;
        if (l2cap_) l2cap_->send_fixed(le_.conn_handle, kCidSmp, pdu, sizeof(pdu));
        break;
    }
    case kSmpPairingRandom: {
        if (le_.state != LePairState::kWaitRandom || len < 17) return;
        copy_bytes(le_.srand, data + 1, 16);

        uint8_t expected[16];
        smp_c1(tk_zero, le_.srand, le_.preq, le_.pres,
               static_cast<uint8_t>(le_.local_addr_type), le_.local_addr.b,
               static_cast<uint8_t>(le_.peer_addr_type), le_.peer_addr.b,
               expected);
        if (!crypto::equal(expected, le_.sconfirm, 16)) {
            fail_le(0x04u /* Confirm Value Failed */, true);
            return;
        }

        uint8_t stk[16];
        smp_s1(tk_zero, le_.srand, le_.mrand, stk);
        const uint8_t zero_rand[8] = {};
        le_.state = LePairState::kWaitEncrypt;
        if (hci_) {
            hci_->send_le_start_encryption(le_.conn_handle, zero_rand, 0, stk);
        }
        break;
    }
    case kSmpEncryptionInfo: {
        if ((le_.state != LePairState::kWaitKeyDist && le_.state != LePairState::kWaitEncrypt) ||
            len < 17) {
            return;
        }
        copy_bytes(le_.ltk, data + 1, 16);
        le_.got_ltk = true;
        if (le_.got_ltk && le_.got_master_id) {
            Bond b{};
            b.addr = le_.peer_addr;
            copy_bytes(b.key, le_.ltk, 16);
            b.ediv = le_.ediv;
            copy_bytes(b.rand, le_.ediv_rand, 8);
            b.is_le = true;
            b.valid = true;
            store_bond(b);
            le_.state = LePairState::kDone;
            if (pair_cb_) pair_cb_(pair_ctx_, le_.conn_handle, le_.peer_addr, true);
        }
        break;
    }
    case kSmpMasterIdent: {
        if ((le_.state != LePairState::kWaitKeyDist && le_.state != LePairState::kWaitEncrypt) ||
            len < 11) {
            return;
        }
        le_.ediv = get_le16(data + 1);
        copy_bytes(le_.ediv_rand, data + 3, 8);
        le_.got_master_id = true;
        if (le_.got_ltk && le_.got_master_id) {
            Bond b{};
            b.addr = le_.peer_addr;
            copy_bytes(b.key, le_.ltk, 16);
            b.ediv = le_.ediv;
            copy_bytes(b.rand, le_.ediv_rand, 8);
            b.is_le = true;
            b.valid = true;
            store_bond(b);
            le_.state = LePairState::kDone;
            if (pair_cb_) pair_cb_(pair_ctx_, le_.conn_handle, le_.peer_addr, true);
        }
        break;
    }
    default:
        break;
    }
}

} // namespace bt
