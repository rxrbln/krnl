// Freestanding Bluetooth Security Manager (Classic SSP/PIN + BLE SMP) for krnl bt-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "bt/core/bt_types.h"
#include "bt/core/hci.h"
#include "bt/core/l2cap.h"

namespace bt {

// BLE SMP Command Codes (fixed CID 0x0006)
constexpr uint8_t kSmpPairingReq      = 0x01u;
constexpr uint8_t kSmpPairingRsp      = 0x02u;
constexpr uint8_t kSmpPairingConfirm  = 0x03u;
constexpr uint8_t kSmpPairingRandom   = 0x04u;
constexpr uint8_t kSmpPairingFailed   = 0x05u;
constexpr uint8_t kSmpEncryptionInfo  = 0x06u;
constexpr uint8_t kSmpMasterIdent     = 0x07u;
constexpr uint8_t kSmpIdentityInfo    = 0x08u;
constexpr uint8_t kSmpIdentityAddr    = 0x09u;
constexpr uint8_t kSmpSigningInfo     = 0x0Au;
constexpr uint8_t kSmpSecurityReq     = 0x0Bu;

// BLE SMP cryptographic functions (Bluetooth Core Spec Vol 3 Part H 2.2.3 & 2.2.4).
// All multi-byte arguments and outputs are in little-endian wire byte order (LSB at index 0).
void smp_c1(const uint8_t k[16], const uint8_t r[16],
            const uint8_t preq[7], const uint8_t pres[7],
            uint8_t iat, const uint8_t ia[6],
            uint8_t rat, const uint8_t ra[6],
            uint8_t out[16]);

void smp_s1(const uint8_t k[16], const uint8_t r1[16], const uint8_t r2[16],
            uint8_t out[16]);

class SmpManager {
public:
    static constexpr size_t kMaxBonds = 16;

    struct Bond {
        BdAddr   addr{};
        uint8_t  key[16]{}; // Classic link_key or BLE LTK (wire LE)
        uint16_t ediv = 0;
        uint8_t  rand[8]{};
        bool     is_le = false;
        bool     valid = false;
    };

    enum class LePairState : uint8_t {
        kIdle = 0,
        kWaitPairingRsp,
        kWaitConfirm,
        kWaitRandom,
        kWaitEncrypt,
        kWaitKeyDist,
        kDone,
        kFailed,
    };

    using PairCompleteCb = void (*)(void* ctx, uint16_t conn_handle,
                                    const BdAddr& peer, bool success);

    SmpManager() = default;

    // Wire Classic HCI security callbacks and BLE L2CAP SMP fixed CID (0x0006)
    void attach(Hci* hci, L2cap* l2cap);

    void set_default_pin(const char* pin);
    void set_pair_callback(PairCompleteCb cb, void* ctx);

    // Fills out with random bytes for a key exchange, false if there are none: then no pairing begins.
    using RandomFn = bool (*)(void* ctx, uint8_t* out, size_t len);
    void set_random(RandomFn fn, void* ctx) { random_ = fn, random_ctx_ = ctx; }

    // Persistent in-memory bond store
    const Bond* find_bond(const BdAddr& addr) const;
    const Bond* find_bond(const BdAddr& addr, bool is_le) const;
    bool        store_bond(const Bond& b);
    bool        remove_bond(const BdAddr& addr);
    const Bond* bonds() const { return bonds_; }
    size_t      bond_count() const;
    unsigned revision() const { return revision_; }
    void clear_bonds() { for (auto& b : bonds_) b = Bond{}; ++revision_; }

    // Initiate BLE Legacy Just-Works SMP pairing (initiator role)
    bool pair_le(uint16_t conn_handle, const BdAddr& local_addr,
                 const BdAddr& peer_addr, AddrType peer_addr_type,
                 AddrType local_addr_type = AddrType::kPublic);

    // Re-encrypt a BLE link using an existing stored bond
    bool encrypt_le_bonded(uint16_t conn_handle, const BdAddr& peer_addr);

    LePairState le_state() const { return le_.state; }

    // Exposed for direct dispatch/testing
    void on_smp_rx(uint16_t conn_handle, const uint8_t* data, size_t len);
    void on_encryption_change(uint8_t status, uint16_t conn_handle, uint8_t enabled);
    void on_disconnect(uint16_t conn_handle);

private:
    struct LeSession {
        LePairState state = LePairState::kIdle;
        uint16_t    conn_handle = 0;
        BdAddr      local_addr{};
        AddrType    local_addr_type = AddrType::kPublic;
        BdAddr      peer_addr{};
        AddrType    peer_addr_type = AddrType::kPublic;
        uint8_t     preq[7]{};
        uint8_t     pres[7]{};
        uint8_t     mrand[16]{};
        uint8_t     srand[16]{};
        uint8_t     sconfirm[16]{};
        uint8_t     ltk[16]{};
        uint16_t    ediv = 0;
        uint8_t     ediv_rand[8]{};
        bool        got_ltk = false;
        bool        got_master_id = false;
    };

    void fail_le(uint8_t reason, bool send_pdu);

    // Classic HCI security event handlers
    void on_pin_code_request(const BdAddr& addr);
    void on_link_key_request(const BdAddr& addr);
    void on_link_key_notification(const BdAddr& addr, const uint8_t key[16], uint8_t key_type);
    void on_io_capability_request(const BdAddr& addr);
    void on_user_confirmation_request(const BdAddr& addr, uint32_t numeric_value);
    void on_simple_pairing_complete(uint8_t status, const BdAddr& addr);

    Hci*           hci_ = nullptr;
    L2cap*         l2cap_ = nullptr;
    PairCompleteCb pair_cb_ = nullptr;
    void*          pair_ctx_ = nullptr;

    char     default_pin_[17] = "0000";
    uint8_t  default_pin_len_ = 4;
    Bond     bonds_[kMaxBonds]{};
    unsigned revision_ = 0;
    LeSession le_{};
    RandomFn  random_ = nullptr;
    void*     random_ctx_ = nullptr;
};

} // namespace bt
