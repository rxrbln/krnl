// NVIDIA Turing / Ampere / Ada GSP-RM RPC message framing, boot helper & direct/legacy fallback
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Wire layout follows NVIDIA open-gpu-kernel-modules / Linux nouveau r535 GSP-RM (msgq/cmdq & rpc_message_header_v).

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace fb::nv {
class Mmio;
}

namespace fb::tur {

// NV_PGSP Falcon / RISC-V BAR0 registers (TU10x / GA10x / AD10x)
inline constexpr uint32_t kPgspBase           = 0x110000;
inline constexpr uint32_t kPgspMailbox0       = 0x110040;
inline constexpr uint32_t kPgspMailbox1       = 0x110044;
inline constexpr uint32_t kPgspFalconOs       = 0x110080;
inline constexpr uint32_t kPgspFalconCpuctl   = 0x110100;
inline constexpr uint32_t kPgspQueueHead0     = 0x110c00;
inline constexpr uint32_t kPgspQueueTail0     = 0x110c04;
inline constexpr uint32_t kPgspMsgqHead0      = 0x110c80;
inline constexpr uint32_t kPgspMsgqTail0      = 0x110c84;
inline constexpr uint32_t kPgspRiscvCpuctl    = 0x111388;
inline constexpr uint32_t kPgspRiscvActiveBit = 1u << 7; // NV_PRISCV_RISCV_CPUCTL_ACTIVE_STAT

// r535 GSP-RM RPC protocol constants
inline constexpr uint32_t kGspRpcHeaderVersion = 0x03000000u; // NV_VGPU_MSG_HEADER_VERSION (major 3, minor 0)
inline constexpr uint32_t kGspRpcSignature     = 0x43505256u; // "VRPC"
inline constexpr uint32_t kGspPageBytes        = 4096u;
inline constexpr uint32_t kGspQueueElemAlign   = 64u;

// Representative GSP-RM RPC function IDs (open-gpu-kernel-modules vgpu/rpc_headers.h)
enum class GspRpcFn : uint32_t {
    kRmAlloc         = 0x000a,
    kRmControl       = 0x000c,
    kRmFree          = 0x000d,
    kSetSystemInfo   = 0x0015,
    kSetRegistry     = 0x0016,
    kPostNoCat       = 0x4003,
    kGspInitDone     = 0x4004,
    kGspRunCpuSeq    = 0x4005,
    kUcodeLibosPrint = 0x4006,
};

// 16-byte GSP message queue element prefix (nvkm/subdev/gsp/r535.c nvfw_gsp_msg_hdr)
struct GspMsgHdr {
    uint32_t auth_tag[4] = {}; // unused (0) for unencrypted RPC
    uint32_t aad[4] = {};      // unused (0)
    uint32_t check_sum = 0;    // 32-bit XOR checksum over all dwords from elem_count onward
    uint32_t seq_num = 0;
    uint32_t elem_count = 0;   // number of 64-byte queue elements occupied
    uint32_t reserved = 0;
};
static_assert(sizeof(GspMsgHdr) == 48);

// 32-byte r535 rpc_message_header_v
struct GspRpcHdr {
    uint32_t header_version = kGspRpcHeaderVersion;
    uint32_t signature = kGspRpcSignature;
    uint32_t length = sizeof(GspRpcHdr); // sizeof(GspRpcHdr) + payload_bytes
    uint32_t function = 0;
    uint32_t rpc_result = 0;
    uint32_t rpc_result_private = 0;
    uint32_t sequence = 0;
    uint32_t cpu_rm_gid = 0;
};
static_assert(sizeof(GspRpcHdr) == 32);

enum class GspMode : uint8_t {
    kDirectLegacy = 0, // direct MMIO / FECS+GPCCS ctxsw bring-up (TU10x/TU11x/GA10x)
    kGspActive    = 1, // GSP-RM RISC-V already booted and responsive
    kGspRequired  = 2, // Ada Lovelace without GSP firmware loaded -> boot-FB safe fallback
};

struct GspState {
    GspMode mode = GspMode::kDirectLegacy;
    bool riscv_active = false;
    uint32_t falcon_os = 0;
    uint32_t cmd_seq = 0;
    uint32_t msg_seq = 0;
};

// Computes the r535 GSP queue XOR checksum across 64-bit chunks folded to 32-bit (nouveau r535_gsp_msg_checksum).
[[nodiscard]] uint32_t gsp_rpc_checksum(const uint8_t* data, size_t len);

// Packs a GSP-RM RPC message (GspMsgHdr + GspRpcHdr + payload) padded to 64-byte element alignment.
// Returns total packed byte length, or 0 if out_cap is too small.
[[nodiscard]] size_t gsp_rpc_pack(uint8_t* out, size_t out_cap, uint32_t seq, GspRpcFn fn, const void* payload,
                                  size_t payload_bytes);

// Validates and parses a received GSP-RM RPC packet (checksum, signature, version, length).
// On success writes hdr_out, sets payload_out/payload_len_out, and returns true.
[[nodiscard]] bool gsp_rpc_parse(const uint8_t* pkt, size_t pkt_bytes, GspMsgHdr& msg_out, GspRpcHdr& rpc_out,
                                 const uint8_t*& payload_out, size_t& payload_len_out);

// Probes NV_PGSP MMIO state to determine whether GSP-RM is already booted or direct/legacy path applies.
GspMode gsp_probe(const nv::Mmio& mmio, bool gsp_required, GspState& st);

} // namespace fb::tur
