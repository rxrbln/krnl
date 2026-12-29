// Network interface controller (NIC) driver interface and probe declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "abi/pci.h"
#include "common/mem.h"
#include "common/memops.h"
#include "common/pci_client.h"
#include "common/ring_client.h"
#include "common/vec.h"
#include "usr/usr.h"

namespace net {

struct NicDev;
struct NicDma;

// 802.11 station control, for NICs whose driver exchanges Ethernet frames with the stack.
enum class WifiSec : uint8_t { kOpen = 0, kWep, kWpa, kWpa2, kWpaWpa2 };
enum class WifiCipher : uint8_t { kNone = 0, kWep40, kWep104, kTkip, kCcmp };
enum class WifiState : uint8_t { kIdle = 0, kScanning, kAuth, kAssoc, kHandshake, kConnected, kError };

struct WifiBss {
    uint8_t    bssid[6]{};
    uint8_t    ssid_len = 0;
    uint8_t    ssid[32]{};
    uint16_t   freq_mhz = 0;
    uint8_t    channel = 0;
    int16_t    signal_dbm = 0;
    WifiSec    sec = WifiSec::kOpen;
    WifiCipher cipher = WifiCipher::kNone;
    bool       secure = false; // joining takes a key/passphrase
};

struct WifiStatus {
    WifiState  state = WifiState::kIdle;
    const char* error = nullptr; // null or "none" when no error
    uint8_t    ssid_len = 0;
    uint8_t    ssid[32]{};
    uint8_t    bssid[6]{};
    uint16_t   freq_mhz = 0;
    uint8_t    channel = 0;
    int16_t    rssi_dbm = 0;
    WifiSec    sec = WifiSec::kOpen;
    WifiCipher cipher = WifiCipher::kNone;
    uint16_t   tx_rate_mbps = 0;
    bool       radio_on = true;
    bool       auto_reconnect = true;
    uint64_t   tx_frames = 0;
    uint64_t   rx_frames = 0;
    uint32_t   tx_mgmt = 0;
    uint32_t   rx_mgmt = 0;
    uint32_t   tx_crypto_err = 0;
    uint32_t   rx_crypto_err = 0;
    uint32_t   rx_group_pn = 0, rx_unicast_pn = 0;
    uint32_t   rx_group_invalid = 0, rx_unicast_invalid = 0;
    uint32_t   rx_group_ok = 0;
    char       hw_diag[320]{};
};

// Requests start the work and return; scan results and the link state tell how it went.
struct WifiOps {
    int32_t (*scan)(NicDev* self, abi::IoRing& ring) = nullptr;
    bool (*bss)(NicDev* self, uint32_t index, WifiBss* out) = nullptr; // networks found so far (sorted by RSSI desc)
    int32_t (*join)(NicDev* self, abi::IoRing& ring, const uint8_t* ssid, size_t ssid_len,
                    const char* passphrase, size_t passphrase_len) = nullptr; // length 0 = open network
    int32_t (*join_wep)(NicDev* self, abi::IoRing& ring, const uint8_t* ssid, size_t ssid_len,
                        const uint8_t* key, size_t key_len) = nullptr; // 5 or 13 raw key bytes
    int32_t (*leave)(NicDev* self, abi::IoRing& ring) = nullptr;
    int32_t (*set_radio)(NicDev* self, abi::IoRing& ring, bool on) = nullptr;
    int32_t (*set_freq)(NicDev* self, abi::IoRing& ring, uint16_t freq_mhz) = nullptr;
    int32_t (*set_auto_reconnect)(NicDev* self, bool on) = nullptr;
    bool (*status)(NicDev* self, WifiStatus* out) = nullptr;
    // Returns next timer deadline in ms relative to now_ms (0 = no urgent timer needed).
    uint32_t (*tick)(NicDev* self, abi::IoRing& ring, uint32_t now_ms) = nullptr;
};

// Cellular WWAN modem control, for L3 raw-IP modems (USB CDC-MBIM, Option HSO).
enum class WwanState : uint8_t { kIdle = 0, kLocked, kSearching, kRegistered, kConnecting, kConnected, kError };
enum class WwanAuth : uint8_t { kNone = 0, kPap, kChap };

struct WwanIpConfig {
    uint32_t generation = 0; // increments whenever the modem updates IP configuration
    bool     has_v4 = false;
    uint8_t  v4_addr[4]{};
    uint8_t  v4_prefix = 32;
    bool     has_v4_gw = false;
    uint8_t  v4_gw[4]{};
    uint8_t  v4_dns_count = 0;
    uint8_t  v4_dns[2][4]{};
    uint16_t v4_mtu = 0;

    bool     has_v6 = false;
    uint8_t  v6_addr[16]{};
    uint8_t  v6_prefix = 64;
    bool     has_v6_gw = false;
    uint8_t  v6_gw[16]{};
    uint8_t  v6_dns_count = 0;
    uint8_t  v6_dns[2][16]{};
    uint16_t v6_mtu = 0;
};

struct WwanStatus {
    WwanState    state = WwanState::kIdle;
    bool         radio_on = true;
    bool         sim_ready = false;
    bool         pin_required = false;
    bool         gps_supported = false;
    bool         gps_on = false;
    int16_t      rssi_dbm = 0; // 0 = unknown
    const char*  tech = nullptr;
    const char*  error = nullptr;
    char         operator_name[48]{};
    char         apn[64]{};
    char         imei[32]{};
    char         model[48]{};
    char         gps_nmea[128]{};
    char         last_at[160]{};
    WwanIpConfig ip{};
};

struct WwanOps {
    int32_t (*connect)(NicDev* self, abi::IoRing& ring, const char* apn, size_t apn_len,
                       const char* user, size_t user_len, const char* pass, size_t pass_len, WwanAuth auth) = nullptr;
    int32_t (*disconnect)(NicDev* self, abi::IoRing& ring) = nullptr;
    int32_t (*unlock_pin)(NicDev* self, abi::IoRing& ring, const char* pin, size_t pin_len) = nullptr;
    int32_t (*set_radio)(NicDev* self, abi::IoRing& ring, bool on) = nullptr;
    int32_t (*set_gps)(NicDev* self, abi::IoRing& ring, bool on) = nullptr;
    int32_t (*at_cmd)(NicDev* self, abi::IoRing& ring, const char* cmd, size_t cmd_len) = nullptr;
    bool    (*status)(NicDev* self, WwanStatus* out) = nullptr;
    uint32_t (*tick)(NicDev* self, abi::IoRing& ring, uint32_t now_ms) = nullptr;
};

enum class NicBus : uint8_t { kPlatform, kPci, kIsolated, kUsb };

// Hardware offload capability flags on NicDev::offloads.
constexpr uint32_t kNicOffloadTxCsum4 = 1u << 0; // IPv4 TCP/UDP TX checksum offload
constexpr uint32_t kNicOffloadTxCsum6 = 1u << 1; // IPv6 TCP/UDP TX checksum offload
constexpr uint32_t kNicOffloadRxCsum  = 1u << 2; // Hardware-verified L4 RX checksum
constexpr uint32_t kNicOffloadTso4    = 1u << 3; // IPv4 TCP Segmentation Offload (GSO/TSO)
constexpr uint32_t kNicOffloadTso6    = 1u << 4; // IPv6 TCP Segmentation Offload (GSO/TSO)

// Per-packet TX offload metadata passed to NicDev::tx_frame_iov.
struct TxOffload {
    static constexpr uint8_t kCsumL4 = 1u << 0; // L4 checksum field pre-filled with non-inverted pseudo-header sum
    static constexpr uint8_t kTso    = 1u << 1; // TCP Segmentation Offload (gso_size = MSS)
    static constexpr uint8_t kIpv6   = 1u << 2; // IPv6 packet (otherwise IPv4)
    static constexpr uint8_t kUdp    = 1u << 3; // UDP packet (otherwise TCP)

    uint8_t  flags = 0;
    uint8_t  l2_len = 14;
    uint16_t l3_len = 20;
    uint16_t l4_len = 20;
    uint16_t gso_size = 0;
    uint16_t csum_start = 0;  // byte offset of L4 header (l2_len + l3_len)
    uint16_t csum_offset = 0; // offset of checksum field from csum_start (16 TCP, 6 UDP)
};

struct LinkMode {
    uint32_t mbps;
    bool full_duplex;
};

struct NicDev {
    const char* name = nullptr;
    NicBus bus = NicBus::kPlatform;
    uint32_t unit = 0; // PCI address (pci_encode_bdf), number of the isolated /dev/etherN or id of the USB device
    uint8_t mac[6]{};
    bool vlan_mtu = false; // accepts four extra bytes on the wire
    uint16_t mtu = 1500;
    uint32_t offloads = 0;         // kNicOffload* capability bitmask
    uint32_t max_tso = 0;          // max TCP payload per TSO superframe (0 = TSO unsupported)
    NicDma* dma = nullptr;         // memory released with the device
    const WifiOps* wifi = nullptr; // null for wired NICs
    const WwanOps* wwan = nullptr; // null for non-cellular NICs
    bool raw_ip = false;           // L3 raw IPv4/IPv6 packets (no Ethernet header)
    uint32_t irq_id = 0;
    uint32_t irq_wakeups = 0;
    uint32_t irq_timeouts = 0;
    uint32_t irq_silent = 0;       // of them since the last interrupt
    uint32_t rx_reposted = 0;
    uint32_t rx_overflows = 0;
    uint32_t rx_ring_size = 16;
    bool needs_rx_poll_sleep = false;
    bool irq_wait_broken = false;
    bool rx_csum_ok = false;       // set by rx_pop() when hardware verified L4 checksum of current frame

    // Opt in to a larger receive window and short cumulative ACK batches.
    // A slower radio can allow more time to collect a few full-size segments.
    uint8_t bulk_ack_ms = 2;
    bool (*defer_bulk_ack)(const NicDev* self) = nullptr;
    void (*tx_frame)(NicDev* self, abi::IoRing& ring, const uint8_t* frame, size_t len) = nullptr;
    // Optional zero-copy scatter-gather TX with hardware CSUM/TSO offload: hdr + p1 + p2 copied directly to DMA.
    bool (*tx_frame_iov)(NicDev* self, abi::IoRing& ring,
                         const uint8_t* hdr, size_t hdr_len,
                         const uint8_t* p1, size_t len1,
                         const uint8_t* p2, size_t len2,
                         const TxOffload* offload) = nullptr;
    bool (*tx_frame_direct)(NicDev* self, abi::IoRing& ring, uint32_t shm_id, uint32_t shm_off, size_t len) = nullptr;
    // Optional hint to pause new bulk TCP data while the NIC drains.
    bool (*tx_congested)(const NicDev* self) = nullptr;
    // Optional batched doorbells: called once after a burst of tx_frame* / rx_repost calls.
    void (*tx_kick)(NicDev* self) = nullptr;
    void (*rx_kick)(NicDev* self) = nullptr;
    bool (*rx_has_pending)(const NicDev* self) = nullptr;
    bool (*rx_pop)(NicDev* self, const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) = nullptr;
    void (*rx_repost)(NicDev* self, uint32_t token) = nullptr;
    void (*ack_irq)(NicDev* self) = nullptr;
    // Optional, instead of an interrupt: *event differs from the value of arm() once there is work (kIpcRecvWakeFutex).
    const uint32_t* event = nullptr;
    uint32_t (*arm)(NicDev* self) = nullptr;
    bool (*removed)(NicDev* self) = nullptr; // optional: unplugged
    // Optional: services TX completions while the stack waits (e.g. re-rings a lost doorbell).
    void (*tx_poll)(NicDev* self) = nullptr;
    // Optional: carrier, or association of a wireless NIC; a NIC that cannot tell counts as connected.
    bool (*link_up)(NicDev* self) = nullptr;
    // Optional negotiated mode while carrier is up. Zero speed means unknown.
    LinkMode (*link_mode)(NicDev* self) = nullptr;
    // Override the receive address. Keep mac[] as the permanent address for restoration.
    int32_t (*set_mac)(NicDev* self, const uint8_t mac[6]) = nullptr;
    // Optional: change unicast reception while retaining broadcast and multicast.
    int32_t (*set_promisc)(NicDev* self, abi::IoRing& ring, bool on) = nullptr;
    // Optional: stops the hardware and gives up what the driver holds besides its DMA memory.
    void (*stop)(NicDev* self, abi::IoRing& ring) = nullptr;
    // Optional system/runtime PM hooks: quiesce DMA on suspend, re-init rings on resume.
    void (*suspend)(NicDev* self, abi::IoRing& ring) = nullptr;
    bool (*resume)(NicDev* self, abi::IoRing& ring) = nullptr;
    bool pm_suspended = false;
};

constexpr uint64_t kDma32 = 1ULL << 32;

// Zeroed contiguous memory of `nic` ending at or below `limit` (0 = anywhere); returns its VA or 0.
uintptr_t nic_dma_alloc(NicDev* nic, abi::IoRing& ring, uint32_t len, uint64_t* pa, uint64_t limit = 0, bool wc = false);
void nic_recycle_dma(NicDev* nic); // only after the device has stopped DMA
void nic_free(NicDev* nic);
bool nic_claim_irq(NicDev* nic, abi::IoRing& ring, uint32_t irq);

// State of a device being probed, freed unless the probe succeeds. `T` starts with its NicDev `base`.
template <class T> struct NicProbe {
    T* dev;
    explicit NicProbe(abi::IoRing& ring) {
        usr::init_heap(&ring);
        dev = static_cast<T*>(usr::malloc(sizeof(T)));
        if (dev) new (dev) T{};
    }
    ~NicProbe() { if (dev) nic_free(&dev->base); }
    NicProbe(const NicProbe&) = delete;
    NicProbe& operator=(const NicProbe&) = delete;
    NicDev* done() {
        NicDev* n = &dev->base;
        dev = nullptr;
        return n;
    }
};

inline void nic_mb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }
// Lightweight DMA descriptor ordering: free on x86_64 TSO, proper barriers on weakly-ordered CPUs.
inline void nic_dma_wmb() { __atomic_thread_fence(__ATOMIC_RELEASE); }
inline void nic_dma_rmb() { __atomic_thread_fence(__ATOMIC_ACQUIRE); }

inline void nic_fast_copy(void* dst, const void* src, size_t n) {
#if defined(__i386__) || defined(__x86_64__)
    usr::memops::copy_up(dst, src, n);
#else
    auto* d = reinterpret_cast<uint8_t*>(dst);
    const auto* s = reinterpret_cast<const uint8_t*>(src);
    if (((reinterpret_cast<uintptr_t>(d) | reinterpret_cast<uintptr_t>(s)) & 7u) == 0u) {
        auto* d64 = reinterpret_cast<uint64_t*>(d);
        const auto* s64 = reinterpret_cast<const uint64_t*>(s);
        size_t w = n >> 3;
        while (w >= 4u) {
            d64[0] = s64[0];
            d64[1] = s64[1];
            d64[2] = s64[2];
            d64[3] = s64[3];
            d64 += 4;
            s64 += 4;
            w -= 4u;
        }
        while (w > 0u) {
            *d64++ = *s64++;
            --w;
        }
        d = reinterpret_cast<uint8_t*>(d64);
        s = reinterpret_cast<const uint8_t*>(s64);
        n &= 7u;
    }
    while (n > 0u) {
        *d++ = *s++;
        --n;
    }
#endif
}

// Copies an Ethernet frame into a TX buffer and zero-pads short frames to 60 bytes (before hardware FCS).
inline uint32_t nic_copy_pad_tx(void* dst, const uint8_t* frame, size_t len) {
    auto* d = static_cast<uint8_t*>(dst);
    nic_fast_copy(d, frame, len);
    if (len < 60u) {
        __builtin_memset(d + len, 0, 60u - len);
        return 60u;
    }
    return static_cast<uint32_t>(len);
}

inline bool nic_mac_valid(const uint8_t mac[6]) {
    const uint8_t all_or = static_cast<uint8_t>(mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]);
    const uint8_t all_and = static_cast<uint8_t>(mac[0] & mac[1] & mac[2] & mac[3] & mac[4] & mac[5]);
    return all_or != 0u && all_and != 0xFFu && (mac[0] & 1u) == 0u;
}

inline void nic_set_fallback_mac(uint8_t mac[6], uint8_t last_byte = 0x01u) {
    mac[0] = 0x52u; mac[1] = 0x54u; mac[2] = 0x00u;
    mac[3] = 0x12u; mac[4] = 0x34u; mac[5] = last_byte;
}

inline void nic_wait_rx_irq(NicDev* nic, abi::IoRing& ring) {
    if (!nic || nic->irq_id == 0) return;
    if (nic->rx_has_pending && nic->rx_has_pending(nic)) return;
    if (nic->irq_wait_broken) {
        // IRQ delivery unavailable on this board: bounded yield poll instead of 20 ms timeout stall.
        for (uint32_t i = 0; i < 4096u; ++i) {
            if (nic->rx_has_pending && nic->rx_has_pending(nic)) return;
        }
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 109));
        nic_mb();
        return;
    }
    // Acknowledge before re-checking so a frame landing after the check raises a fresh interrupt; wakeups
    // without a frame (other causes, shared lines) wait again instead of spending the caller's spin budget.
    for (uint32_t wakes = 0; wakes < 16u; ++wakes) {
        if (nic->tx_poll) nic->tx_poll(nic);
        if (nic->ack_irq) nic->ack_irq(nic);
        nic_mb();
        if (nic->rx_has_pending && nic->rx_has_pending(nic)) return;
        // Bounded 20 ms IRQ wait so missed/shared/masked IRQs can never deadlock net-srv.
        const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqWait, nic->irq_id, 0, 0, 20u, 108));
        if (r > 0) {
            ++nic->irq_wakeups;
            continue;
        }
        if (r == 0) {
            ++nic->irq_timeouts;
            // IRQ line is not delivering wakeups on this board: switch to low-latency poll.
            if (nic->irq_wakeups == 0u && nic->irq_timeouts >= 2u) nic->irq_wait_broken = true;
        }
        break;
    }
    if (nic->ack_irq) nic->ack_irq(nic);
    nic_mb();
}

// Per-driver probe entry points (implemented in net/drivers/<name>/driver.cc).
NicDev* probe_ether_ipc(abi::IoRing& ring, uint32_t unit); // /dev/ether<unit>
NicDev* probe_virtio_net_mmio(abi::IoRing& ring, uintptr_t mmio_va, const abi::PciDevInfo& pinfo);
NicDev* probe_starfive_gmac(abi::IoRing& ring, const abi::PlatformDevInfo& dev, uint32_t unit);
NicDev* probe_virtio_net_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_e1000_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_e100_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_pcnet32_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_rtl8822ce_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_rtl8111_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_rtl8139_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_ne2k_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_ne2k_isa(abi::IoRing& ring);
NicDev* probe_3c90x_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_via_rhine_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_sungem_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_sunhme_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_tulip_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_amic_mace(abi::IoRing& ring, const abi::PlatformDevInfo& dev);
NicDev* probe_next_mb8795(abi::IoRing& ring, const abi::PlatformDevInfo& dev);
NicDev* probe_x68k_neptune(abi::IoRing& ring, const abi::PlatformDevInfo& dev);
NicDev* probe_intel_82596(abi::IoRing& ring, const abi::PlatformDevInfo& dev);
NicDev* probe_davicom_dm9000(abi::IoRing& ring, const abi::PlatformDevInfo& dev);
NicDev* probe_ioc3_eth_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
bool bnx2_firmware_ready(abi::IoRing& ring);
NicDev* probe_bnx2_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_tg3_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_sky2_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_atl1c_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_ath9k_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
bool    intel_wifi_claims(uint16_t vendor_id, uint16_t device_id);
NicDev* probe_intel_wifi_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
bool    brcmfmac_pci_claims(uint16_t vendor_id, uint16_t device_id);
NicDev* probe_brcmfmac_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_orinoco_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_airport_macio(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
NicDev* probe_orinoco_pcmcia(abi::IoRing& ring, const abi::PciDevInfo& bridge);

// Appends every NIC that no process serves yet, bound to process `pid`. USB adapters come last, or first if the kernel
// command line has "net=usb" or "net=<USB driver>"; the USB service is waited for if there is no other NIC.
// Returns true if BCM5709 ports are waiting for the root filesystem.
bool probe_nics(abi::IoRing& ring, uint32_t pid, usr::Vec<NicDev*>& nics, const char* pci_slot);
bool retry_bnx2(abi::IoRing& ring, uint32_t pid, usr::Vec<NicDev*>& nics);
// Appends USB adapters that were plugged in since the last call; cheap if there was no change.
void probe_usb_nics(abi::IoRing& ring, usr::Vec<NicDev*>& nics);

// Stops the NIC, returns its PCI function to /dev/pci and frees it.
void release_nic(abi::IoRing& ring, NicDev* nic);

} // namespace net
