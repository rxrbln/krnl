// SPDX-License-Identifier: GPL-2.0-only
// RTL8822CE CCMP. CAM and descriptor formats from Linux rtw88
// (sec.c, sec.h, rx.h and tx.c), Copyright(c) 2018-2019 Realtek Corporation.
#pragma once

struct Ccmp {
    // Slots 0..3 are indexed by GTK ID. Pairwise CAM lookup uses the AP address.
    static constexpr unsigned kSlot = 4;
    static constexpr unsigned kCommand = 0x670, kData = 0x674, kConfig = 0x680;
    static constexpr uint32_t kBusy = 1u << 31, kWrite = 1u << 16, kClear = 1u << 30;
    static constexpr uint32_t kAes = 4, kValid = 1u << 15;
    uint8_t bssid[6]{};
    bool active = false;
    unsigned group_slot = kSlot; // no group key
    unsigned tx = 0, rx = 0, groups = 0, rejected = 0;

    static uint32_t word(const uint8_t* p) {
        return p[0] | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
    }

    static bool write(Device& d, unsigned slot, unsigned index, uint32_t data) {
        d.dword(kData) = data;
        d.dword(kCommand) = kBusy | kWrite | (8 * slot + index);
        return d.wait(kCommand + 3, 0x80, 0);
    }

    bool init(Device& d) {
        active = false;
        group_slot = kSlot;
        d.modify(0x101, 0, 2); // CR[9] enables the MAC security engine.
        d.modify(kConfig, 0xcf, 0);
        d.dword(kCommand) = kBusy | kClear;
        if (!d.wait(kCommand + 3, 0x80, 0)) return false;
        d.modify(kConfig, 0, 0x8c); // default key lookup only for group RX
        return true;
    }

    static bool erase(Device& d, unsigned slot) {
        if (!d.wait(kCommand + 3, 0x80, 0)) return false;
        for (unsigned i = 0; i < 8; ++i)
            if (!write(d, slot, i, 0)) return false;
        return true;
    }

    bool clear(Device& d) {
        active = false;
        bool ok = true;
        if (group_slot != kSlot) ok = erase(d, group_slot);
        group_slot = kSlot;
        return erase(d, kSlot) && ok;
    }

    void set_bssid(Device& d, const uint8_t* addr) {
        if (active || group_slot != kSlot) clear(d);
        if (addr) __builtin_memcpy(bssid, addr, sizeof(bssid));
        else __builtin_memset(bssid, 0, sizeof(bssid));
    }

    static bool program(Device& d, unsigned slot, uint32_t control, uint32_t address, const uint8_t* key) {
        if (!erase(d, slot)) return false;
        for (unsigned i = 0; i < 4; ++i) {
            if (!write(d, slot, i + 2, word(key + 4*i))) {
                erase(d, slot);
                return false;
            }
        }
        // Publish the valid flag last. Leave no key word in the staging register.
        if (!write(d, slot, 1, address) || !write(d, slot, 0, control | kValid | (kAes << 2))) {
            erase(d, slot);
            return false;
        }
        return true;
    }

    bool install(Device& d, const uint8_t* tk) {
        active = false;
        if (!tk || !nic_mac_valid(bssid)) return false;
        const uint32_t address = (uint32_t(bssid[0]) << 16) | (uint32_t(bssid[1]) << 24);
        active = program(d, kSlot, address, word(bssid + 2), tk);
        return active;
    }

    bool install_group(Device& d, uint8_t id, const uint8_t* gtk) {
        if (!active || !gtk || id >= kSlot) return false;
        if (group_slot != kSlot && group_slot != id && !erase(d, group_slot)) return false;
        group_slot = kSlot;
        if (!program(d, id, 0xffff0040u | id, 0xffffffffu, gtk)) return false;
        group_slot = id;
        return true;
    }

    // WifiSta supplies an eight-byte CCMP header, including the packet
    // number. The MAC encrypts the payload and appends the MIC and FCS.
    bool prepare_tx(uint32_t* desc, const uint8_t* frame, size_t len) {
        if (!active || len < 32 || __builtin_memcmp(frame + 4, bssid, 6)) return false;
        const unsigned fc = frame[0] | (frame[1] << 8);
        if ((fc & 0x430c) != 0x4108) return false; // Protected data to the DS
        const auto hdr = wifi::ieee80211_hdr_len(fc);
        if (len <= hdr + 8 || frame[hdr + 2] || frame[hdr + 3] != 0x20) return false;
        desc[1] |= 3u << 22; // SEC_TYPE = AES
        ++tx;
        return true;
    }

    wifi::RxCrypto receive(uint32_t status, const uint8_t* frame, size_t len) {
        using wifi::RxCrypto;
        const unsigned cipher = (status >> 20) & 7;
        const bool decrypted = cipher && !(status & (1u << 27)); // SWDEC clear
        const bool data = active && len >= 24 && (frame[0] & 12) == 8 && (frame[1] & 0x40);
        const bool group = data && (frame[4] & 1);
        const bool offloaded = data && (!group || group_slot != kSlot);
        if (!offloaded && !decrypted) return RxCrypto::Software;
        if (!offloaded || !decrypted || cipher != kAes || (status & 0xc000) ||
            (frame[1] & 3) != 2 || __builtin_memcmp(frame + 10, bssid, 6)) {
            ++rejected;
            return RxCrypto::Reject;
        }
        if (group) ++groups;
        else ++rx;
        return RxCrypto::CcmpVerified;
    }
};
