// WireGuard protocol: Noise_IKpsk2 handshake, cookies and transport packets, without any I/O
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "crypto/aead.h"
#include "crypto/blake2s.h"
#include "crypto/x25519.h"

namespace net::wg {

constexpr size_t kKey = 32, kTag = crypto::kAeadTag, kMac = 16, kStamp = 12;
constexpr uint8_t kInitiation = 1, kResponse = 2, kCookieReply = 3, kTransport = 4;

// Messages: a type in the first byte, three zeros, and numbers in little-endian order.
constexpr size_t kInitiationSize = 148, kResponseSize = 92, kCookieSize = 64, kDataHeader = 16;
constexpr size_t kMacs = 2 * kMac; // at the end of a handshake message

constexpr uint32_t kRekeyAfterMs = 120000, kRejectAfterMs = 180000, kRekeyAttemptMs = 90000, kRekeyTimeoutMs = 5000,
                   kKeepaliveMs = 10000, kCookieMs = 120000, kCookieLatencyMs = 5000;
constexpr uint64_t kReplayBits = 8192;
constexpr uint64_t kRekeyAfterMessages = 1ull << 60, kRejectAfterMessages = ~0ull - kReplayBits;

struct Identity { // our static key and what follows from it
    uint8_t secret[kKey]{}, pub[kKey]{}, mac1_key[kKey]{}, cookie_key[kKey]{};
    bool set(const uint8_t key[kKey]); // false for a key without a usable public key
    ~Identity() { crypto::wipe(this, sizeof(*this)); }
};

struct Chain { // chaining key and hash of a handshake
    uint8_t ck[kKey], h[kKey];
    void begin(const uint8_t responder[kKey]);
    void hash(const void* p, size_t n);
    void mix(const void* p, size_t n, uint8_t* key = nullptr);
    [[nodiscard]] bool mix_dh(const uint8_t secret[kKey], const uint8_t pub[kKey], uint8_t* key = nullptr);
    void seal(uint8_t* out, const uint8_t key[kKey], const void* p, size_t n);
    [[nodiscard]] bool open(uint8_t* out, const uint8_t key[kKey], const uint8_t* p, size_t n); // `n` with the tag
};

class Replay { // window of received counters (RFC 6479)
public:
    bool check(uint64_t counter) const; // non-mutating replay pre-check before AEAD
    bool take(uint64_t counter); // false if it was seen or is too old
private:
    static constexpr uint64_t kWord = 32, kWords = kReplayBits / kWord;
    uint64_t next_ = 0; // one above the highest
    uint32_t seen_[kWords]{};
};

struct Session { // a pair of transport keys
    uint8_t send[kKey], recv[kKey];
    uint64_t sent = 0; // the next counter
    Replay replay;
    uint32_t local = 0, remote = 0; // indices
    uint32_t born = 0;              // ms
    bool initiator = false;
    ~Session() { crypto::wipe(this, sizeof(*this)); }

    static constexpr size_t kOverhead = kDataHeader + 15 + kTag;
    // Writes at most n + kOverhead bytes and returns how many. The padding does not go beyond `mtu`.
    size_t seal(uint8_t* out, const uint8_t* packet, size_t n, size_t mtu);
    // Writes n - kDataHeader - kTag bytes, the packet and its padding.
    [[nodiscard]] bool open(uint8_t* out, const uint8_t* msg, size_t n);
};

enum class Phase : uint8_t { kNone, kSentInitiation, kGotInitiation, kSentResponse, kGotResponse };

struct Opened { // an initiation whose sender is known
    Chain c;
    uint8_t sender[kKey];
    ~Opened() { crypto::wipe(this, sizeof(*this)); }
};
[[nodiscard]] bool open_initiation(const Identity& me, const uint8_t* msg, Opened* out);

struct Handshake { // with one peer; a failed step leaves it as it was
    Phase phase = Phase::kNone;
    uint8_t peer[kKey]{}, psk[kKey]{}, shared[kKey]{}; // `shared`: of the two static keys
    bool usable = false;                               // `shared` is valid
    uint8_t stamp[kStamp]{};                           // of the latest initiation from the peer
    Chain c;
    uint8_t secret[kKey], remote_eph[kKey];
    uint32_t local = 0, remote = 0;
    ~Handshake() { crypto::wipe(this, sizeof(*this)); }

    void meet(const Identity& me, const uint8_t peer_key[kKey]); // also after our key has changed
    void forget(); // the ephemeral state
    // `eph` is a new random secret, `index` a new number of ours. The macs are added by Macs::seal.
    [[nodiscard]] bool initiate(const Identity& me, const uint8_t eph[kKey], const uint8_t now[kStamp], uint32_t index, uint8_t* msg);
    [[nodiscard]] bool accept(const uint8_t* msg, const Opened& o); // an initiation; false for a replayed one
    [[nodiscard]] bool respond(const uint8_t eph[kKey], uint32_t index, uint8_t* msg);
    [[nodiscard]] bool finish(const Identity& me, const uint8_t* msg); // a response
    [[nodiscard]] bool derive(Session* s, uint32_t now);
};

// TAI64N label of a UTC time.
void tai64n(uint8_t out[kStamp], uint64_t sec, uint32_t nsec);

struct Macs { // of messages to a peer
    uint8_t mac1_key[kKey]{}, cookie_key[kKey]{}, last[kMac]{}, cookie[kMac]{};
    bool sent = false, have_cookie = false;
    uint32_t cookie_at = 0;
    ~Macs() { crypto::wipe(this, sizeof(*this)); }
    void meet(const uint8_t peer[kKey]);
    void seal(uint8_t* msg, size_t n, uint32_t now);
    [[nodiscard]] bool take_cookie(const uint8_t* msg, uint32_t now);
};

struct CookieJar { // for the proof that a sender receives at its address
    uint8_t secret[kKey]{};
    uint32_t made = 0;
    bool valid = false;
    ~CookieJar() { crypto::wipe(this, sizeof(*this)); }
    bool stale(uint32_t now) const { return !valid || now - made >= kCookieMs; }
    void renew(const uint8_t random[kKey], uint32_t now);
    static bool mac1_ok(const Identity& me, const uint8_t* msg, size_t n);
    // `from` is the address and port of the sender.
    bool mac2_ok(const uint8_t* msg, size_t n, const uint8_t* from, size_t from_len, uint32_t now) const;
    void reply(const Identity& me, uint8_t out[kCookieSize], const uint8_t* msg, size_t n, const uint8_t nonce[24], const uint8_t* from, size_t from_len) const;
};

} // namespace net::wg
