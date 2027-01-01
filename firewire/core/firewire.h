// IEEE 1394 FireWire core, Self-ID topology, async transaction, and Config ROM layer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"
#include "abi/firewire.h"

namespace firewire {

inline void fw_mb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

// Outgoing asynchronous request descriptor (passed to FwHost::send_at_req).
// Payload bytes in `data` are already in IEEE 1394 wire (big-endian) byte order.
struct FwAsyncReq {
    uint8_t     generation = 0;
    uint16_t    dest_id = 0;
    uint8_t     speed = abi::kFwSpeedS100;
    uint8_t     tlabel = 0;
    uint8_t     tcode = 0;
    uint16_t    ext_tcode = 0;
    uint64_t    dest_offset = 0;
    uint32_t    quadlet_data = 0; // Host-order quadlet for write_quadlet
    const void* data = nullptr;   // Wire-order payload for write_block / lock
    uint32_t    data_len = 0;
};

// Asynchronous response packet (returned by FwHost::poll_ar_resp or sent via send_at_resp).
struct FwAsyncResp {
    uint16_t    dest_id = 0;
    uint16_t    src_id = 0;
    uint8_t     tlabel = 0;
    uint8_t     tcode = 0;
    uint8_t     rcode = 0;
    uint8_t     speed = abi::kFwSpeedS100;
    uint32_t    quadlet_data = 0; // Host-order quadlet for read_quadlet_resp
    uint8_t*    data = nullptr;   // Caller buffer for read_block_resp / lock_resp
    uint32_t    data_cap = 0;
    uint32_t    data_len = 0;
};

// Callback invoked by the host controller when an incoming ARReq write targets
// the registered Status FIFO address window (used by SBP-2 status blocks).
using StatusFifoCb = void (*)(void* ctx, uint16_t src_node_id, uint64_t dest_offset,
                              const uint8_t* data, uint32_t len);

// Abstract IEEE 1394 Host Controller interface (implemented by OHCI 1.1 or unit-test mocks).
struct FwHost {
    const char* name = "fw-host";
    uint8_t     next_tlabel = 0;

    uint16_t (*get_node_id)(FwHost* host) = nullptr;
    uint8_t  (*get_generation)(FwHost* host) = nullptr;
    // Lets a node read and write the low 4 GiB of memory by itself, until the next bus reset
    void     (*allow_dma)(FwHost* host, uint16_t node_id) = nullptr;

    bool (*bus_reset)(FwHost* host, bool short_reset) = nullptr;
    bool (*get_self_ids)(FwHost* host, uint32_t* out_quads, size_t max_quads,
                         size_t* out_count, uint8_t* out_gen) = nullptr;

    // Sends an AT request packet and returns the OHCI event/ack code
    // (e.g. kFwEvtAckComplete, kFwEvtAckPending, kFwEvtAckBusyX/A/B, kFwEvtBusReset).
    uint8_t (*send_at_req)(FwHost* host, const FwAsyncReq& req) = nullptr;
    bool    (*send_at_resp)(FwHost* host, const FwAsyncResp& resp) = nullptr;

    // Polls one ARResp packet into `out_resp` (returns true if a packet was dequeued).
    bool (*poll_ar_resp)(FwHost* host, FwAsyncResp* out_resp) = nullptr;
    // Polls ARReq ring, dispatching any Status FIFO writes and sending write responses.
    bool (*poll_ar_req)(FwHost* host) = nullptr;

    void (*set_status_fifo)(FwHost* host, uint64_t base_offset, uint32_t size,
                            StatusFifoCb cb, void* ctx) = nullptr;
    void (*wait_event)(FwHost* host, uint32_t timeout_ms) = nullptr;
};

// Decoded IEEE 1394 Self-ID node information
struct FwNodeInfo {
    bool     present = false;
    uint8_t  phy_id = 0;
    uint16_t node_id = 0;
    uint8_t  max_speed = abi::kFwSpeedS100;
    bool     link_active = false;
    bool     contender = false;
    uint8_t  power_class = 0;
    uint8_t  gap_count = 0;
    uint8_t  port_count = 0;
    bool     initiated_reset = false;
};

struct FwTopology {
    uint8_t    generation = 0;
    uint16_t   bus_id = abi::kFwLocalBusId;
    uint16_t   local_node_id = 0;
    uint8_t    local_phy_id = 0;
    uint8_t    node_count = 0;
    uint8_t    root_id = 0xFFu;
    uint8_t    irm_id = 0xFFu;
    FwNodeInfo nodes[abi::kFwMaxNodes]{};
};

// IEEE 1212 Unit Directory information (with SBP-2 fields)
constexpr size_t kFwMaxUnitsPerNode = 4;
constexpr size_t kFwMaxLunsPerUnit  = 4;
constexpr size_t kFwMaxTextLen      = 48;

struct FwUnitInfo {
    bool     present = false;
    uint16_t node_id = 0;
    uint8_t  phy_id = 0;
    uint8_t  speed = abi::kFwSpeedS100;
    uint8_t  max_rec = 0;
    uint32_t vendor_id = 0;
    uint32_t model_id = 0;
    uint32_t specifier_id = 0;
    uint32_t version = 0;
    uint32_t firmware_rev = 0;
    uint32_t reconnect_timeout = 0;
    uint32_t unit_characteristics = 0;
    uint64_t mgmt_agent_addr = 0; // Full 48-bit CSR address (0xFFFFF0000000 + 4*offset)
    uint8_t  lun_count = 0;
    uint16_t luns[kFwMaxLunsPerUnit]{};
    uint8_t  lun_dev_types[kFwMaxLunsPerUnit]{};
    char     vendor_name[kFwMaxTextLen]{};
    char     model_name[kFwMaxTextLen]{};
};

struct FwConfigRom {
    bool       valid = false;
    uint64_t   guid = 0;
    uint32_t   bus_options = 0;
    uint8_t    max_rec = 0;
    uint8_t    max_rom = 0;
    uint8_t    link_spd = abi::kFwSpeedS100;
    uint32_t   vendor_id = 0;
    uint32_t   model_id = 0;
    char       vendor_name[kFwMaxTextLen]{};
    char       model_name[kFwMaxTextLen]{};
    uint8_t    unit_count = 0;
    FwUnitInfo units[kFwMaxUnitsPerNode]{};
};

constexpr size_t kFwMaxDevices = 16;

struct FwDevice {
    bool        active = false;
    uint16_t    node_id = 0;
    uint8_t     phy_id = 0;
    uint8_t     speed = abi::kFwSpeedS100;
    FwConfigRom rom{};
};

struct FwBus {
    FwHost*    host = nullptr;
    FwTopology topo{};
    uint8_t    dev_count = 0;
    FwDevice   devs[kFwMaxDevices]{};
};

// Decode and validate raw Self-ID quadlet pairs (q, ~q) into `out_topo`.
// Returns true if valid and at least one node was decoded.
bool decode_self_id(const uint32_t* quads, size_t quad_count,
                    uint8_t generation, uint16_t local_node_id,
                    FwTopology* out_topo);

// Asynchronous IEEE 1394 transactions (handles tlabel, generation check, retry on ACK_BUSY).
// Quadlet values are in host byte order; block payloads are raw wire bytes.
bool read_quadlet(FwHost* host, uint8_t generation, uint16_t dest_id, uint8_t speed,
                  uint64_t csr_addr, uint32_t* out_val, uint8_t* out_rcode = nullptr);

bool write_quadlet(FwHost* host, uint8_t generation, uint16_t dest_id, uint8_t speed,
                   uint64_t csr_addr, uint32_t val, uint8_t* out_rcode = nullptr);

bool read_block(FwHost* host, uint8_t generation, uint16_t dest_id, uint8_t speed,
                uint64_t csr_addr, void* out_buf, uint32_t len, uint8_t* out_rcode = nullptr);

bool write_block(FwHost* host, uint8_t generation, uint16_t dest_id, uint8_t speed,
                 uint64_t csr_addr, const void* buf, uint32_t len, uint8_t* out_rcode = nullptr);

bool lock_compare_swap(FwHost* host, uint8_t generation, uint16_t dest_id, uint8_t speed,
                       uint64_t csr_addr, uint32_t expected, uint32_t desired,
                       uint32_t* out_old, uint8_t* out_rcode = nullptr);

// IEEE 1212 Config ROM reader and parser
bool read_config_rom(FwHost* host, uint8_t generation, uint16_t node_id, uint8_t speed,
                     FwConfigRom* out_rom);

// Parse an in-memory array of host-order Config ROM quadlets (also used by unit tests)
bool parse_config_rom_quads(const uint32_t* quads, size_t quad_count,
                            uint16_t node_id, uint8_t speed, FwConfigRom* out_rom);

// Scan bus attached to `host`: read Self-IDs, enumerate remote nodes, parse Config ROMs.
bool scan_bus(FwHost* host, FwBus* out_bus);

// Compute effective transfer speed between local host and target node.
inline uint8_t effective_speed(const FwTopology& topo, uint8_t target_phy_id) {
    uint8_t s = abi::kFwSpeedS100;
    if (target_phy_id < abi::kFwMaxNodes && topo.nodes[target_phy_id].present) {
        s = topo.nodes[target_phy_id].max_speed;
    }
    if (topo.local_phy_id < abi::kFwMaxNodes && topo.nodes[topo.local_phy_id].present) {
        const uint8_t ls = topo.nodes[topo.local_phy_id].max_speed;
        if (ls < s) s = ls;
    }
    return s;
}

} // namespace firewire
