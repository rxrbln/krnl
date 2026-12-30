// WireGuard protocol: Noise_IKpsk2 handshake, cookies and transport packets, without any I/O
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "noise.h"

namespace net::wg {
namespace {

using abi::rd_le32;
using abi::rd_le64;
using abi::wr_be32;
using abi::wr_be64;
using abi::wr_le32;
using abi::wr_le64;
using crypto::Blake2s;
using crypto::wipe;

constexpr char kConstruction[] = "Noise_IKpsk2_25519_ChaChaPoly_BLAKE2s";
constexpr char kIdentifier[] = "WireGuard v1 zx2c4 Jason@zx2c4.com";
constexpr char kLabelMac1[] = "mac1----", kLabelCookie[] = "cookie--";
constexpr uint8_t kZeroNonce[12]{};

// Offsets in the messages
constexpr size_t kSender = 4, kInitEph = 8, kInitStatic = 40, kInitStamp = 88;
constexpr size_t kReceiver = 8, kRespEph = 12, kRespEmpty = 44;
constexpr size_t kCookieNonce = 8, kCookieBox = 32;

void begin_message(uint8_t* msg, uint8_t type, uint32_t sender) {
    wr_le32(msg, type);
    wr_le32(msg + kSender, sender);
}

void mac(uint8_t out[kMac], const uint8_t* key, size_t key_len, const void* p, size_t n) { Blake2s(kMac, key, key_len).update(p, n).final(out); }

void labelled(uint8_t out[kKey], const char (&label)[9], const uint8_t key[kKey]) { Blake2s().update(label, 8).update(key, kKey).final(out); }

void data_nonce(uint8_t nonce[12], uint64_t counter) {
    wr_le32(nonce, 0);
    wr_le64(nonce + 4, counter);
}

}

bool Identity::set(const uint8_t key[kKey]) {
    __builtin_memcpy(secret, key, kKey);
    crypto::x25519_clamp(secret);
    if (!crypto::x25519_public(pub, secret)) return false;
    labelled(mac1_key, kLabelMac1, pub);
    labelled(cookie_key, kLabelCookie, pub);
    return true;
}

void Chain::begin(const uint8_t responder[kKey]) {
    Blake2s().update(kConstruction, sizeof(kConstruction) - 1).final(ck);
    Blake2s().update(ck, kKey).update(kIdentifier, sizeof(kIdentifier) - 1).final(h);
    hash(responder, kKey);
}

void Chain::hash(const void* p, size_t n) { Blake2s().update(h, kKey).update(p, n).final(h); }

void Chain::mix(const void* p, size_t n, uint8_t* key) { crypto::hkdf_blake2s(ck, p, n, ck, key); }

bool Chain::mix_dh(const uint8_t secret[kKey], const uint8_t pub[kKey], uint8_t* key) {
    uint8_t dh[kKey];
    const bool ok = crypto::x25519(dh, secret, pub);
    if (ok) mix(dh, kKey, key);
    wipe(dh, sizeof(dh));
    return ok;
}

void Chain::seal(uint8_t* out, const uint8_t key[kKey], const void* p, size_t n) {
    crypto::aead_seal(out, key, kZeroNonce, h, kKey, static_cast<const uint8_t*>(p), n);
    hash(out, n + kTag);
}

bool Chain::open(uint8_t* out, const uint8_t key[kKey], const uint8_t* p, size_t n) {
    if (!crypto::aead_open(out, key, kZeroNonce, h, kKey, p, n)) return false;
    hash(p, n);
    return true;
}

bool Replay::check(uint64_t counter) const {
    if (counter >= next_) return true;
    if (next_ - 1 - counter > kReplayBits - kWord) return false;
    const uint64_t word = counter / kWord;
    return (seen_[word % kWords] & (1u << (counter % kWord))) == 0u;
}

bool Replay::take(uint64_t counter) {
    const uint64_t word = counter / kWord;
    if (counter >= next_) {
        const uint64_t top = next_ ? (next_ - 1) / kWord : 0;
        const uint64_t fresh = word - top < kWords ? word - top : kWords;
        for (uint64_t i = 1; i <= fresh; ++i) seen_[(top + i) % kWords] = 0;
        next_ = counter + 1;
    } else if (next_ - 1 - counter > kReplayBits - kWord) {
        return false;
    }
    uint32_t& bits = seen_[word % kWords];
    const uint32_t bit = 1u << (counter % kWord);
    if (bits & bit) return false;
    bits |= bit;
    return true;
}

size_t Session::seal(uint8_t* out, const uint8_t* packet, size_t n, size_t mtu) {
    uint8_t nonce[12];
    size_t padded = (n + 15) & ~size_t{15};
    if (padded > mtu) padded = n < mtu ? mtu : n;
    wr_le32(out, kTransport);
    wr_le32(out + 4, remote);
    wr_le64(out + 8, sent);
    data_nonce(nonce, sent++);
    uint8_t* body = out + kDataHeader;
    if (n) __builtin_memcpy(body, packet, n);
    __builtin_memset(body + n, 0, padded - n);
    crypto::aead_seal(body, send, nonce, nullptr, 0, body, padded);
    return kDataHeader + padded + kTag;
}

bool Session::open(uint8_t* out, const uint8_t* msg, size_t n) {
    if (n < kDataHeader + kTag) return false;
    uint8_t nonce[12];
    const uint64_t counter = rd_le64(msg + 8);
    if (counter >= kRejectAfterMessages || !replay.check(counter)) return false;
    data_nonce(nonce, counter);
    return crypto::aead_open(out, recv, nonce, nullptr, 0, msg + kDataHeader, n - kDataHeader) && replay.take(counter);
}

bool open_initiation(const Identity& me, const uint8_t* msg, Opened* out) {
    uint8_t key[kKey];
    out->c.begin(me.pub);
    out->c.mix(msg + kInitEph, kKey);
    out->c.hash(msg + kInitEph, kKey);
    const bool ok = out->c.mix_dh(me.secret, msg + kInitEph, key) && out->c.open(out->sender, key, msg + kInitStatic, kKey + kTag);
    wipe(key, sizeof(key));
    return ok;
}

void Handshake::meet(const Identity& me, const uint8_t peer_key[kKey]) {
    __builtin_memmove(peer, peer_key, kKey);
    usable = crypto::x25519(shared, me.secret, peer);
    forget();
}

void Handshake::forget() {
    phase = Phase::kNone;
    wipe(&c, sizeof(c));
    wipe(secret, sizeof(secret));
    wipe(remote_eph, sizeof(remote_eph));
    remote = 0;
}

bool Handshake::initiate(const Identity& me, const uint8_t eph[kKey], const uint8_t now[kStamp], uint32_t index, uint8_t* msg) {
    if (!usable) return false;
    uint8_t key[kKey];
    begin_message(msg, kInitiation, index);
    __builtin_memcpy(secret, eph, kKey);
    crypto::x25519_clamp(secret);
    c.begin(peer);
    bool ok = crypto::x25519_public(msg + kInitEph, secret);
    c.mix(msg + kInitEph, kKey);
    c.hash(msg + kInitEph, kKey);
    ok = ok && c.mix_dh(secret, peer, key);
    if (ok) {
        c.seal(msg + kInitStatic, key, me.pub, kKey);
        c.mix(shared, kKey, key);
        c.seal(msg + kInitStamp, key, now, kStamp);
        local = index;
        phase = Phase::kSentInitiation;
    } else {
        forget();
    }
    wipe(key, sizeof(key));
    return ok;
}

bool Handshake::accept(const uint8_t* msg, const Opened& o) {
    if (!usable) return false;
    Chain n = o.c;
    uint8_t key[kKey], at[kStamp];
    n.mix(shared, kKey, key);
    const bool ok = n.open(at, key, msg + kInitStamp, kStamp + kTag) && __builtin_memcmp(at, stamp, kStamp) > 0;
    if (ok) {
        c = n;
        __builtin_memcpy(stamp, at, kStamp);
        __builtin_memcpy(remote_eph, msg + kInitEph, kKey);
        remote = rd_le32(msg + kSender);
        phase = Phase::kGotInitiation;
    }
    wipe(key, sizeof(key));
    wipe(&n, sizeof(n));
    return ok;
}

bool Handshake::respond(const uint8_t eph[kKey], uint32_t index, uint8_t* msg) {
    if (phase != Phase::kGotInitiation) return false;
    uint8_t key[kKey], tau[kKey];
    begin_message(msg, kResponse, index);
    wr_le32(msg + kReceiver, remote);
    __builtin_memcpy(secret, eph, kKey);
    crypto::x25519_clamp(secret);
    bool ok = crypto::x25519_public(msg + kRespEph, secret);
    c.mix(msg + kRespEph, kKey);
    c.hash(msg + kRespEph, kKey);
    ok = ok && c.mix_dh(secret, remote_eph) && c.mix_dh(secret, peer);
    if (ok) {
        crypto::hkdf_blake2s(c.ck, psk, kKey, c.ck, tau, key);
        c.hash(tau, kKey);
        c.seal(msg + kRespEmpty, key, nullptr, 0);
        local = index;
        phase = Phase::kSentResponse;
    } else {
        forget();
    }
    wipe(key, sizeof(key));
    wipe(tau, sizeof(tau));
    return ok;
}

bool Handshake::finish(const Identity& me, const uint8_t* msg) {
    if (phase != Phase::kSentInitiation || rd_le32(msg + kReceiver) != local) return false;
    Chain n = c;
    uint8_t key[kKey], tau[kKey];
    n.mix(msg + kRespEph, kKey);
    n.hash(msg + kRespEph, kKey);
    bool ok = n.mix_dh(secret, msg + kRespEph) && n.mix_dh(me.secret, msg + kRespEph);
    if (ok) {
        crypto::hkdf_blake2s(n.ck, psk, kKey, n.ck, tau, key);
        n.hash(tau, kKey);
        ok = n.open(nullptr, key, msg + kRespEmpty, kTag);
    }
    if (ok) {
        c = n;
        __builtin_memcpy(remote_eph, msg + kRespEph, kKey);
        remote = rd_le32(msg + kSender);
        phase = Phase::kGotResponse;
    }
    wipe(key, sizeof(key));
    wipe(tau, sizeof(tau));
    wipe(&n, sizeof(n));
    return ok;
}

bool Handshake::derive(Session* s, uint32_t now) {
    const bool first = phase == Phase::kGotResponse;
    if (!first && phase != Phase::kSentResponse) return false;
    crypto::hkdf_blake2s(c.ck, nullptr, 0, first ? s->send : s->recv, first ? s->recv : s->send);
    s->local = local, s->remote = remote;
    s->born = now;
    s->initiator = first;
    forget();
    return true;
}

void tai64n(uint8_t out[kStamp], uint64_t sec, uint32_t nsec) {
    wr_be64(out, (1ull << 62) + 10 + sec);
    wr_be32(out + 8, nsec);
}

void Macs::meet(const uint8_t peer[kKey]) {
    labelled(mac1_key, kLabelMac1, peer);
    labelled(cookie_key, kLabelCookie, peer);
}

void Macs::seal(uint8_t* msg, size_t n, uint32_t now) {
    mac(last, mac1_key, kKey, msg, n - kMacs);
    __builtin_memcpy(msg + n - kMacs, last, kMac);
    sent = true;
    if (have_cookie && now - cookie_at >= kCookieMs - kCookieLatencyMs) have_cookie = false;
    if (have_cookie) mac(msg + n - kMac, cookie, kMac, msg, n - kMac);
    else __builtin_memset(msg + n - kMac, 0, kMac);
}

bool Macs::take_cookie(const uint8_t* msg, uint32_t now) {
    uint8_t got[kMac];
    if (!sent || !crypto::xaead_open(got, cookie_key, msg + kCookieNonce, last, kMac, msg + kCookieBox, kMac + kTag)) return false;
    __builtin_memcpy(cookie, got, kMac);
    cookie_at = now;
    have_cookie = true;
    sent = false; // one answer to each message
    return true;
}

void CookieJar::renew(const uint8_t random[kKey], uint32_t now) {
    __builtin_memcpy(secret, random, kKey);
    made = now;
    valid = true;
}

bool CookieJar::mac1_ok(const Identity& me, const uint8_t* msg, size_t n) {
    uint8_t want[kMac];
    mac(want, me.mac1_key, kKey, msg, n - kMacs);
    return crypto::equal(want, msg + n - kMacs, kMac);
}

bool CookieJar::mac2_ok(const uint8_t* msg, size_t n, const uint8_t* from, size_t from_len, uint32_t now) const {
    if (stale(now)) return false;
    uint8_t cookie[kMac], want[kMac];
    mac(cookie, secret, kKey, from, from_len);
    mac(want, cookie, kMac, msg, n - kMac);
    return crypto::equal(want, msg + n - kMac, kMac);
}

void CookieJar::reply(const Identity& me, uint8_t out[kCookieSize], const uint8_t* msg, size_t n, const uint8_t nonce[24], const uint8_t* from, size_t from_len) const {
    uint8_t cookie[kMac];
    begin_message(out, kCookieReply, rd_le32(msg + kSender)); // here the receiver
    __builtin_memcpy(out + kCookieNonce, nonce, 24);
    mac(cookie, secret, kKey, from, from_len);
    crypto::xaead_seal(out + kCookieBox, me.cookie_key, nonce, msg + n - kMacs, kMac, cookie, kMac);
    wipe(cookie, sizeof(cookie));
}

} // namespace net::wg
