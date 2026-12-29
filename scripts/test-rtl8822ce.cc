// SPDX-License-Identifier: GPL-2.0-only
// g++ -std=c++17 -Inet scripts/test-rtl8822ce.cc -o /tmp/test-rtl8822ce
#include <cassert>
#include <cstring>
#include "drivers/rtl8822ce/efuse.h"

#include "wifi/ieee80211.h"

namespace net::wifi {
enum class RxCrypto { Software, CcmpVerified, Reject };
}

namespace net::rtl8822ce {
#include "drivers/rtl8822ce/tx.h"

static void test_tx() {
    assert(TxPolicy::mask(false, false) == 0xff150);
    assert(TxPolicy::mask(false, true) == 0xffff150);
    assert(TxPolicy::mask(true, true) == 0x3fcff150);
    assert(!TxPolicy::limit(0, 3) && !TxPolicy::limit(1, 3));
    assert(TxPolicy::limit(64, 3) == 31 && TxPolicy::limit(64, 0) == 3);
    assert(TxPolicy::limit(15, 3) == 7);
    uint32_t desc[6] = {0, 3u << 22, 0, 1u << 8};
    TxPolicy::aggregate(desc, 0, 5);
    assert(!desc[2] && desc[3] == 256);
    TxPolicy::aggregate(desc, 31, 5);
    assert(desc[1] == (3u << 22) && desc[2] == 0x501000 && desc[3] == 0x3e0100);

    uint8_t report[] = {0x0c, 0, 0x3d, 0, 0, 0, 0, 0, 2};
    assert(!TxPolicy::mbps(report, 8));
    assert(TxPolicy::mbps(report, 9) == 585);
    report[2] |= 128;
    assert(TxPolicy::mbps(report, 9) == 650);
    report[3] = 1;
    assert(!TxPolicy::mbps(report, 9));
    report[3] = 0;
    report[2] = 0x1b;
    assert(!TxPolicy::mbps(report, 9));
    report[8] = 1;
    assert(TxPolicy::mbps(report, 9) == 270);
    report[2] = 0x40;
    assert(!TxPolicy::mbps(report, 9));
    report[2] = 4;
    assert(TxPolicy::mbps(report, 9) == 6);
    report[0] = 0x0d;
    assert(!TxPolicy::mbps(report, 9));
}

// Record the CAM commands without touching PCI hardware.
struct Device {
    uint32_t regs[0x700 / 4]{}, cam[40]{};
    bool timeout = false;
    uint32_t& dword(unsigned reg) { return regs[reg / 4]; }
    void modify(unsigned reg, unsigned clear, unsigned set) {
        auto& byte = reinterpret_cast<uint8_t*>(regs)[reg];
        byte = (byte & ~clear) | set;
    }
    bool wait(unsigned reg, unsigned mask, unsigned want) {
        assert(reg == 0x673 && mask == 0x80 && !want);
        if (timeout) return false;
        auto& cmd = dword(0x670);
        if (cmd & (1u << 30)) std::memset(cam, 0, sizeof(cam));
        if (cmd & (1u << 16)) {
            assert((cmd & 0xffff) < 40);
            cam[cmd & 0xffff] = dword(0x674);
        }
        cmd = 0;
        return true;
    }
};

static bool nic_mac_valid(const uint8_t* addr) {
    return !(addr[0] & 1) && std::memcmp(addr, "\0\0\0\0\0", 6);
}

#include "drivers/rtl8822ce/ccmp.h"

static void test_ccmp() {
    using wifi::RxCrypto;
    Device d{};
    Ccmp keys{};
    const uint8_t ap[] = {2, 4, 6, 8, 10, 12};
    const uint8_t key[16] = {1, 2, 3, 4};
    uint32_t tx[12]{};
    uint8_t frame[64] = {0x08, 0x41};
    std::memcpy(frame + 4, ap, 6);
    frame[27] = 0x20;
    assert(keys.init(d) && !keys.install(d, key));
    keys.set_bssid(d, ap);
    assert(!keys.prepare_tx(tx, frame, sizeof(frame)));
    assert(keys.install(d, key) && d.cam[32] == 0x04028010 && d.cam[34] == 0x04030201);
    assert(keys.prepare_tx(tx, frame, sizeof(frame)) && tx[1] == (3u << 22));
    assert(!keys.prepare_tx(tx, frame, 32));
    std::memcpy(frame + 10, ap, 6);
    frame[1] = 0x42;
    constexpr unsigned aes = 4u << 20;
    assert(keys.receive(aes, frame, sizeof(frame)) == RxCrypto::CcmpVerified);
    assert(keys.receive(aes | (1u << 27), frame, sizeof(frame)) == RxCrypto::Reject);
    assert(keys.receive(aes | 0x8000, frame, sizeof(frame)) == RxCrypto::Reject);
    assert(keys.receive(0, frame, sizeof(frame)) == RxCrypto::Reject);
    assert(!keys.install_group(d, 4, key));
    assert(keys.install_group(d, 1, key) && d.cam[8] == 0xffff8051);
    frame[4] = 0xff;
    frame[27] = 0x60;
    assert(keys.receive(aes, frame, sizeof(frame)) == RxCrypto::CcmpVerified);
    assert(keys.install_group(d, 2, key) && d.cam[16] == 0xffff8052 && !d.cam[8] && !d.cam[10]);
    keys.set_bssid(d, nullptr);
    for (auto word : d.cam) assert(!word);
    assert(!keys.active && keys.receive(aes, frame, sizeof(frame)) == RxCrypto::Reject);
    keys.set_bssid(d, ap);
    d.timeout = true;
    assert(!keys.install(d, key) && !keys.active);
}
} // namespace net::rtl8822ce

int main() {
    net::rtl8822ce::test_tx();
    net::rtl8822ce::test_ccmp();
    net::rtl8822ce::Efuse efuse{};
    // Identity, sparse short record, overwritten word, extended PCIe MAC.
    const uint8_t raw[] = {0x0e, 0x29, 0x81, 0x15, 1, 2, 3, 4, 0x1d, 5, 6,
                           0x8f, 0x48, 0x02, 1, 2, 3, 4, 5, 0xff};
    assert(efuse.decode(raw, sizeof(raw)) && efuse.valid());
    assert(efuse.map[8] == 0xff && efuse.map[10] == 5 && efuse.map[11] == 6);
    assert(efuse.map[14] == 3 && efuse.map[15] == 4);
    assert(!std::memcmp(efuse.mac(), raw + 13, 6));
    efuse.map[0x120] |= 1;
    assert(!efuse.valid());
    std::memset(efuse.map + 0x120, 0, 6);
    assert(!efuse.valid());
    assert(!efuse.decode(raw, 12)); // missing second header
    assert(!efuse.decode(raw, sizeof(raw) - 2)); // truncated word
    assert(!efuse.decode(raw, sizeof(raw) - 3));
    assert(!efuse.decode(raw, efuse.kUsable + 1));
    const uint8_t outside[] = {0x0f, 0xce, 0, 0};
    assert(!efuse.decode(outside, sizeof(outside)));
    const uint8_t last[] = {0xef, 0xb7, 0x12, 0x34};
    assert(efuse.decode(last, sizeof(last)));
    assert(efuse.map[766] == 0x12 && efuse.map[767] == 0x34);
    const uint8_t blank[] = {0xff};
    assert(efuse.decode(blank, sizeof(blank)) && !efuse.valid());
}
