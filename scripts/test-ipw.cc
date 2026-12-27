// Host checks for IPW2200 firmware events.
// g++ -std=c++20 -O2 -ffunction-sections -fdata-sections -Wl,--gc-sections -Iinclude -Iuser -Inet scripts/test-ipw.cc -o /tmp/test-ipw && /tmp/test-ipw
#include "drivers/intel-wifi/ipw2x00.cc"
#include <cassert>

int main() {
    using namespace net::iwl;
    static Ipw2x00Dev d{};
    uint8_t pkt[24]{};
    pkt[12] = kIpw2200NotifBeaconState;
    abi::wr_le16(pkt + 14, 8);
    abi::wr_le32(pkt + 16, kIpw2200BeaconMissing);
    auto check = [&](uint32_t count, bool lost) {
        d.ev_beacon_loss = false;
        abi::wr_le32(pkt + 20, count);
        ipw2200_handle_notification(&d, pkt);
        assert(d.ev_beacon_loss == lost);
    };
    check(25, false);
    d.fw_associated = true;
    d.ipw2200_fw_ver = 0x00030001u;
    check(0x01220606, false);
    check(0x00220606, false);
    check(0x01221818, false);
    check(0x01221919, true);
    check(24, false);
    check(25, true);
    abi::wr_le16(pkt + 14, 7);
    check(25, false);
    pkt[12] = kIpw2200NotifAssoc;
    pkt[16] = kIpw2200CmasInit;
    ipw2200_handle_notification(&d, pkt);
    assert(d.ev_fw_lost && !d.fw_associated);
}
