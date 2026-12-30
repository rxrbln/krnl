// NVIDIA Turing / Ampere / Ada GSP-RM RPC framing and hardware probe/fallback helper
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-turing/gsp.h"
#include "drivers/nv-common/nv_mmio.h"

namespace fb::tur {
namespace {

uint32_t rd_le32(const uint8_t* p) {
    return uint32_t{p[0]} | (uint32_t{p[1]} << 8) | (uint32_t{p[2]} << 16) | (uint32_t{p[3]} << 24);
}

void wr_le32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}

size_t align_up64(size_t n) { return (n + kGspQueueElemAlign - 1) & ~(kGspQueueElemAlign - 1); }

} // namespace

uint32_t gsp_rpc_checksum(const uint8_t* data, size_t len) {
    uint64_t acc = 0;
    size_t i = 0;
    for (; i + 8 <= len; i += 8) {
        const uint64_t lo = rd_le32(data + i);
        const uint64_t hi = rd_le32(data + i + 4);
        acc ^= lo | (hi << 32);
    }
    if (i < len) {
        uint64_t tail = 0;
        for (size_t b = 0; i + b < len; ++b) tail |= uint64_t{data[i + b]} << (b * 8);
        acc ^= tail;
    }
    return static_cast<uint32_t>(acc ^ (acc >> 32));
}

size_t gsp_rpc_pack(uint8_t* out, size_t out_cap, uint32_t seq, GspRpcFn fn, const void* payload,
                    size_t payload_bytes) {
    if (!out || (payload_bytes && !payload)) return 0;
    const size_t raw = sizeof(GspMsgHdr) + sizeof(GspRpcHdr) + payload_bytes;
    const size_t total = align_up64(raw);
    if (total > out_cap || total > kGspPageBytes * 16) return 0;
    for (size_t i = 0; i < total; ++i) out[i] = 0;

    const uint32_t elems = static_cast<uint32_t>(total / kGspQueueElemAlign);
    // GspMsgHdr: auth_tag[4] (0..15), aad[4] (16..31), check_sum (32), seq_num (36), elem_count (40), reserved (44)
    wr_le32(out + 36, seq);
    wr_le32(out + 40, elems);
    wr_le32(out + 44, 0);

    // GspRpcHdr at offset 48
    uint8_t* rh = out + sizeof(GspMsgHdr);
    wr_le32(rh + 0, kGspRpcHeaderVersion);
    wr_le32(rh + 4, kGspRpcSignature);
    wr_le32(rh + 8, static_cast<uint32_t>(sizeof(GspRpcHdr) + payload_bytes));
    wr_le32(rh + 12, static_cast<uint32_t>(fn));
    wr_le32(rh + 16, 0);
    wr_le32(rh + 20, 0);
    wr_le32(rh + 24, seq);
    wr_le32(rh + 28, 0);

    if (payload_bytes) __builtin_memcpy(rh + sizeof(GspRpcHdr), payload, payload_bytes);

    // Checksum covers everything starting at offset 32 (with check_sum field initially 0).
    const uint32_t csum = gsp_rpc_checksum(out + 32, total - 32);
    wr_le32(out + 32, csum);
    return total;
}

bool gsp_rpc_parse(const uint8_t* pkt, size_t pkt_bytes, GspMsgHdr& msg_out, GspRpcHdr& rpc_out,
                   const uint8_t*& payload_out, size_t& payload_len_out) {
    if (!pkt || pkt_bytes < align_up64(sizeof(GspMsgHdr) + sizeof(GspRpcHdr)) || (pkt_bytes % kGspQueueElemAlign) != 0)
        return false;

    msg_out = GspMsgHdr{};
    for (unsigned i = 0; i < 4; ++i) msg_out.auth_tag[i] = rd_le32(pkt + i * 4);
    for (unsigned i = 0; i < 4; ++i) msg_out.aad[i] = rd_le32(pkt + 16 + i * 4);
    msg_out.check_sum = rd_le32(pkt + 32);
    msg_out.seq_num = rd_le32(pkt + 36);
    msg_out.elem_count = rd_le32(pkt + 40);
    msg_out.reserved = rd_le32(pkt + 44);

    if (!msg_out.elem_count || size_t{msg_out.elem_count} * kGspQueueElemAlign > pkt_bytes) return false;
    const size_t total = size_t{msg_out.elem_count} * kGspQueueElemAlign;
    // Because check_sum was XORed into the packet at offset 32, XOR-checksum over [32..total) must be 0.
    if (gsp_rpc_checksum(pkt + 32, total - 32) != 0) return false;

    const uint8_t* rh = pkt + sizeof(GspMsgHdr);
    rpc_out.header_version = rd_le32(rh + 0);
    rpc_out.signature = rd_le32(rh + 4);
    rpc_out.length = rd_le32(rh + 8);
    rpc_out.function = rd_le32(rh + 12);
    rpc_out.rpc_result = rd_le32(rh + 16);
    rpc_out.rpc_result_private = rd_le32(rh + 20);
    rpc_out.sequence = rd_le32(rh + 24);
    rpc_out.cpu_rm_gid = rd_le32(rh + 28);

    if (rpc_out.signature != kGspRpcSignature || rpc_out.header_version != kGspRpcHeaderVersion) return false;
    if (rpc_out.length < sizeof(GspRpcHdr) || sizeof(GspMsgHdr) + rpc_out.length > total) return false;

    payload_len_out = rpc_out.length - sizeof(GspRpcHdr);
    payload_out = payload_len_out ? (rh + sizeof(GspRpcHdr)) : nullptr;
    return true;
}

GspMode gsp_probe(const nv::Mmio& mmio, bool gsp_required, GspState& st) {
    st = GspState{};
    const uint32_t riscv = mmio.rd(kPgspRiscvCpuctl);
    const uint32_t os = mmio.rd(kPgspFalconOs);
    st.riscv_active = (riscv != 0xffffffffu) && ((riscv & kPgspRiscvActiveBit) != 0);
    st.falcon_os = (os != 0xffffffffu) ? os : 0;
    if (st.riscv_active && st.falcon_os != 0) {
        st.mode = GspMode::kGspActive;
    } else if (gsp_required) {
        st.mode = GspMode::kGspRequired;
    } else {
        st.mode = GspMode::kDirectLegacy;
    }
    return st.mode;
}

} // namespace fb::tur
