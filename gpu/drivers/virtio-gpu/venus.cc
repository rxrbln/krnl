// VirtIO-GPU Venus (Vulkan command passthrough) transport and ring driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virgl_drv_internal.h"

namespace fb::virgl_drv {

namespace {

// 64 KiB guest-RAM DMA blob shared with host virglrenderer Venus context.
constexpr uint32_t kVenusDmaBytes   = 65536u;
constexpr uint32_t kVenusOffHead    = 0x0000u;
constexpr uint32_t kVenusOffTail    = 0x0040u;
constexpr uint32_t kVenusOffStatus  = 0x0080u;
constexpr uint32_t kVenusOffExtra   = 0x00C0u;
constexpr uint32_t kVenusExtraBytes = 0x0040u;
constexpr uint32_t kVenusOffRing    = 0x1000u;
constexpr uint32_t kVenusRingBytes  = 0x8000u; // 32 KiB (power of 2)
constexpr uint32_t kVenusRingRegion = kVenusOffRing + kVenusRingBytes; // 0x9000
constexpr uint32_t kVenusOffReply   = 0x9000u;
constexpr uint32_t kVenusReplyBytes = kVenusDmaBytes - kVenusOffReply; // 28 KiB

constexpr uint32_t kVenusRingStatusIdle  = 1u << 0;
constexpr uint32_t kVenusRingStatusFatal = 1u << 1;

// Venus wire protocol command types (VkCommandTypeEXT from mesa venus-protocol).
constexpr uint32_t kVnCmdCreateInstance              = 0u;
constexpr uint32_t kVnCmdDestroyInstance             = 1u;
constexpr uint32_t kVnCmdEnumeratePhysicalDevices    = 2u;
constexpr uint32_t kVnCmdGetPhysicalDeviceProperties = 5u;
constexpr uint32_t kVnCmdSetReplyCommandStreamMESA   = 175u;
constexpr uint32_t kVnCmdSeekReplyCommandStreamMESA  = 176u;
constexpr uint32_t kVnCmdCreateRingMESA              = 178u;
constexpr uint32_t kVnCmdNotifyRingMESA              = 180u;

constexpr uint32_t kVnFlagGenerateReply = 1u << 0;
constexpr uint32_t kVnStypeInstanceCreateInfo = 1u;
constexpr uint32_t kVnStypeRingCreateInfoMESA = 1000384003u;
constexpr uint64_t kVenusRingId = 1u;

struct VnEnc {
    uint32_t* buf = nullptr;
    uint32_t  len = 0u;
    uint32_t  cap = 0u;
    void u32(uint32_t v) { if (len < cap) buf[len++] = v; }
    void u64(uint64_t v) { u32(static_cast<uint32_t>(v)); u32(static_cast<uint32_t>(v >> 32)); }
};

struct VnDec {
    const uint8_t* ptr = nullptr;
    uint32_t       pos = 0u;
    uint32_t       len = 0u;
    bool           err = false;

    uint32_t u32() {
        if (pos + 4u > len) { err = true; return 0u; }
        const uint32_t v = abi::rd_le32(ptr + pos);
        pos += 4u;
        return v;
    }
    uint64_t u64() {
        const uint64_t lo = u32();
        const uint64_t hi = u32();
        return lo | (hi << 32);
    }
    void bytes(void* dst, uint32_t n) {
        const uint32_t aligned = (n + 3u) & ~3u;
        if (pos + aligned > len) { err = true; return; }
        if (dst && n) __builtin_memcpy(dst, ptr + pos, n);
        pos += aligned;
    }
};

void fmt_append(char* dst, size_t cap, size_t& pos, const char* s) {
    while (*s && pos + 1u < cap) dst[pos++] = *s++;
    if (cap) dst[pos] = '\0';
}

void fmt_append_u32(char* dst, size_t cap, size_t& pos, uint32_t v) {
    char tmp[12];
    size_t n = 0u;
    do { tmp[n++] = static_cast<char>('0' + (v % 10u)); v /= 10u; } while (v);
    while (n && pos + 1u < cap) dst[pos++] = tmp[--n];
    if (cap) dst[pos] = '\0';
}

bool venus_ring_submit(VirtioGpuDev* d, const uint8_t* cmd, uint32_t cmd_bytes, bool seek_reply) {
    if (!d->has_venus || !d->venus_dma_va || (cmd_bytes & 3u) != 0u) return false;
    const uint32_t prefix_bytes = seek_reply ? 16u : 0u;
    if (cmd_bytes > kVenusRingBytes - prefix_bytes) return false;
    const uint32_t total = prefix_bytes + cmd_bytes;
    if (total == 0u) return false;

    auto* head_p   = reinterpret_cast<volatile uint32_t*>(d->venus_dma_va + kVenusOffHead);
    auto* tail_p   = reinterpret_cast<volatile uint32_t*>(d->venus_dma_va + kVenusOffTail);
    auto* status_p = reinterpret_cast<volatile uint32_t*>(d->venus_dma_va + kVenusOffStatus);
    auto* ring_buf = reinterpret_cast<uint8_t*>(d->venus_dma_va + kVenusOffRing);

    const uint32_t tail = abi::le32_to_cpu(*tail_p);
    // Wait until ring has room for `total` bytes.
    const auto has_room = [&] {
        mb();
        const uint32_t head = abi::le32_to_cpu(*head_p);
        const uint32_t st = abi::le32_to_cpu(*status_p);
        if (st & kVenusRingStatusFatal) return true;
        const uint32_t used = tail - head;
        return used <= kVenusRingBytes && total <= kVenusRingBytes - used;
    };
    if (!gpu::wait_for(d->sys, has_room, kVgpuTimeoutUs)) return false;
    if (abi::le32_to_cpu(*status_p) & kVenusRingStatusFatal) return false;

    uint32_t cur = tail;
    auto write_ring = [&](const uint8_t* src, uint32_t n) {
        const uint32_t mask = kVenusRingBytes - 1u;
        const uint32_t off = cur & mask;
        const uint32_t first = (off + n <= kVenusRingBytes) ? n : (kVenusRingBytes - off);
        __builtin_memcpy(ring_buf + off, src, first);
        if (first < n) __builtin_memcpy(ring_buf, src + first, n - first);
        cur += n;
    };

    if (seek_reply) {
        uint32_t seek_w[4];
        seek_w[0] = abi::cpu_to_le32(kVnCmdSeekReplyCommandStreamMESA);
        seek_w[1] = 0u;
        seek_w[2] = 0u; // position lo
        seek_w[3] = 0u; // position hi
        write_ring(reinterpret_cast<const uint8_t*>(seek_w), sizeof(seek_w));
    }
    if (cmd_bytes) write_ring(cmd, cmd_bytes);

    mb();
    *tail_p = abi::cpu_to_le32(cur);
    mb();

    const uint32_t st = abi::le32_to_cpu(*status_p);
    if ((st & kVenusRingStatusIdle) != 0u || d->venus_ring_seq == 0u) {
        uint32_t nw[6];
        VnEnc e{nw, 0u, 6u};
        e.u32(kVnCmdNotifyRingMESA);
        e.u32(0u);
        e.u64(kVenusRingId);
        e.u32(++d->venus_ring_seq);
        e.u32(0u);
        if (!vgpu_submit_3d_ctx(d, kVenusCtxId, nw, e.len)) return false;
    }

    const auto drained = [&] {
        mb();
        const uint32_t st2 = abi::le32_to_cpu(*status_p);
        if (st2 & kVenusRingStatusFatal) return true;
        return abi::le32_to_cpu(*head_p) == cur;
    };
    if (!gpu::wait_for(d->sys, drained, kVgpuTimeoutUs)) return false;
    return (abi::le32_to_cpu(*status_p) & kVenusRingStatusFatal) == 0u;
}

bool venus_probe_host_vk(VirtioGpuDev* d) {
    uint32_t w[32];
    const auto* reply = reinterpret_cast<const uint8_t*>(d->venus_dma_va + kVenusOffReply);

    // 1. vkCreateInstance(id = 1)
    {
        VnEnc e{w, 0u, 32u};
        e.u32(kVnCmdCreateInstance);
        e.u32(kVnFlagGenerateReply);
        e.u32(1u); // has pCreateInfo
        e.u32(kVnStypeInstanceCreateInfo);
        e.u32(0u); // has pNext
        e.u32(0u); // flags
        e.u32(0u); // has pApplicationInfo
        e.u32(0u); // enabledLayerCount
        e.u32(0u); // has ppEnabledLayerNames
        e.u32(0u); // enabledExtensionCount
        e.u32(0u); // has ppEnabledExtensionNames
        e.u32(0u); // has pAllocator
        e.u32(1u); // has pInstance
        e.u64(1u); // instance object id = 1
        if (!venus_ring_submit(d, reinterpret_cast<const uint8_t*>(w), e.len * 4u, true)) return false;
        VnDec dec{reply, 0u, kVenusReplyBytes, false};
        const uint32_t rcmd = dec.u32();
        (void)dec.u32(); // flags
        const int32_t res = static_cast<int32_t>(dec.u32());
        if (dec.err || rcmd != kVnCmdCreateInstance || res != 0) return false;
    }

    // 2. vkEnumeratePhysicalDevices(inst = 1, count = 1, phys[0] = 2)
    bool have_phys = false;
    {
        VnEnc e{w, 0u, 32u};
        e.u32(kVnCmdEnumeratePhysicalDevices);
        e.u32(kVnFlagGenerateReply);
        e.u64(1u); // instance id
        e.u32(1u); // has pPhysicalDeviceCount
        e.u32(1u); // count = 1
        e.u32(1u); // has pPhysicalDevices
        e.u64(1u); // array size = 1
        e.u64(2u); // physical device object id = 2
        if (venus_ring_submit(d, reinterpret_cast<const uint8_t*>(w), e.len * 4u, true)) {
            VnDec dec{reply, 0u, kVenusReplyBytes, false};
            const uint32_t rcmd = dec.u32();
            (void)dec.u32();
            const int32_t res = static_cast<int32_t>(dec.u32());
            const uint32_t has_cnt = dec.u32();
            const uint32_t cnt = has_cnt ? dec.u32() : 0u;
            // VK_SUCCESS (0) or VK_INCOMPLETE (5) with cnt >= 1
            if (!dec.err && rcmd == kVnCmdEnumeratePhysicalDevices && (res == 0 || res == 5) && cnt >= 1u) {
                have_phys = true;
            }
        }
    }

    // 3. vkGetPhysicalDeviceProperties(phys = 2)
    if (have_phys) {
        VnEnc e{w, 0u, 32u};
        e.u32(kVnCmdGetPhysicalDeviceProperties);
        e.u32(kVnFlagGenerateReply);
        e.u64(2u); // physical device id
        e.u32(1u); // has pProperties
        if (venus_ring_submit(d, reinterpret_cast<const uint8_t*>(w), e.len * 4u, true)) {
            VnDec dec{reply, 0u, kVenusReplyBytes, false};
            const uint32_t rcmd = dec.u32();
            (void)dec.u32();
            const uint32_t has_props = dec.u32();
            if (!dec.err && rcmd == kVnCmdGetPhysicalDeviceProperties && has_props) {
                d->venus_host_api    = dec.u32();
                (void)dec.u32(); // driverVersion
                d->venus_host_vendor = dec.u32();
                d->venus_host_device = dec.u32();
                d->venus_host_type   = dec.u32();
                const uint64_t name_len = dec.u64();
                char tmp_name[256]{};
                if (name_len > 0u && name_len <= sizeof(tmp_name)) {
                    dec.bytes(tmp_name, static_cast<uint32_t>(name_len));
                    if (!dec.err) {
                        size_t i = 0u;
                        for (; i + 1u < sizeof(d->venus_host_name) && tmp_name[i]; ++i) {
                            d->venus_host_name[i] = tmp_name[i];
                        }
                        d->venus_host_name[i] = '\0';
                    }
                }
            }
        }
    }

    // 4. vkDestroyInstance(inst = 1)
    {
        VnEnc e{w, 0u, 32u};
        e.u32(kVnCmdDestroyInstance);
        e.u32(0u);
        e.u64(1u);
        e.u32(0u); // has pAllocator
        (void)venus_ring_submit(d, reinterpret_cast<const uint8_t*>(w), e.len * 4u, false);
    }

    return true;
}

} // namespace

bool vgpu_init_venus(VirtioGpuDev* d, abi::IoRing& ring, uint32_t num_capsets) {
    // 1. Query capsets to find VIRTIO_GPU_CAPSET_VENUS (id = 4).
    bool found_venus = false;
    uint32_t capset_size = 0u;
    for (uint32_t i = 0u; i < num_capsets && i < 16u; ++i) {
        VgpuGetCapsetInfo ci{};
        ci.hdr.type     = abi::cpu_to_le32(kVgpuCmdGetCapsetInfo);
        ci.capset_index = abi::cpu_to_le32(i);
        VgpuRespCapsetInfo rci{};
        if (!vgpu_send_cmd(d, &ci, sizeof(ci), &rci, sizeof(rci)) ||
            abi::le32_to_cpu(rci.hdr.type) != kVgpuRespOkCapsetInfo) {
            continue;
        }
        if (abi::le32_to_cpu(rci.capset_id) == kVgpuCapsetVenus) {
            found_venus = true;
            capset_size = abi::le32_to_cpu(rci.capset_max_size);
            break;
        }
    }
    if (!found_venus) return false;

    VgpuGetCapset gc{};
    gc.hdr.type       = abi::cpu_to_le32(kVgpuCmdGetCapset);
    gc.capset_id      = abi::cpu_to_le32(kVgpuCapsetVenus);
    gc.capset_version = 0u;
    VgpuRespCapset rgc{};
    const uint32_t resp_len = static_cast<uint32_t>(sizeof(VgpuCtrlHdr)) +
                              (capset_size < sizeof(rgc.data) ? capset_size : static_cast<uint32_t>(sizeof(rgc.data)));
    if (!vgpu_send_cmd(d, &gc, sizeof(gc), &rgc, resp_len) ||
        abi::le32_to_cpu(rgc.hdr.type) != kVgpuRespOkCapset) {
        return false;
    }
    if (capset_size >= 20u) {
        d->venus_caps.wire_format_version                       = abi::rd_le32(rgc.data + 0u);
        d->venus_caps.vk_xml_version                            = abi::rd_le32(rgc.data + 4u);
        d->venus_caps.vk_ext_command_serialization_spec_version = abi::rd_le32(rgc.data + 8u);
        d->venus_caps.vk_mesa_venus_protocol_spec_version       = abi::rd_le32(rgc.data + 12u);
        d->venus_caps.supports_blob_id_0                        = abi::rd_le32(rgc.data + 16u);
    }
    if (d->venus_caps.wire_format_version != 1u) return false;

    // 2. Create Venus context (context_init = VIRTIO_GPU_CAPSET_VENUS).
    VgpuCtxCreate ctx{};
    ctx.hdr.type     = abi::cpu_to_le32(kVgpuCmdCtxCreate);
    ctx.hdr.ctx_id   = abi::cpu_to_le32(kVenusCtxId);
    ctx.nlen         = abi::cpu_to_le32(10u);
    ctx.context_init = abi::cpu_to_le32(kVgpuCapsetVenus);
    const char name[] = "krnl-venus";
    for (uint32_t i = 0u; i < 10u; ++i) ctx.debug_name[i] = name[i];
    VgpuCtrlHdr resp{};
    if (!vgpu_send_cmd(d, &ctx, sizeof(ctx), &resp, sizeof(resp)) ||
        abi::le32_to_cpu(resp.type) != kVgpuRespOkNoData) {
        return false;
    }

    // 3. Allocate 64 KiB DMA buffer and bind as a Guest-RAM blob resource for ring + reply shmem.
    uint64_t pa = 0u, dma_va = 0u;
    abi::Sqe dma_sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, kVenusDmaBytes, 0, 133);
    dma_sqe.aux[0] = reinterpret_cast<uintptr_t>(&pa);
    dma_sqe.aux[1] = reinterpret_cast<uintptr_t>(&dma_va);
    if (usr::ring_call(ring, dma_sqe) != 0 || pa == 0u || dma_va == 0u) return false;
    const uintptr_t va = static_cast<uintptr_t>(dma_va);
    __builtin_memset(reinterpret_cast<void*>(va), 0, kVenusDmaBytes);
    d->venus_dma_va = va;
    d->venus_dma_pa = pa;

    VgpuResourceCreateBlob blob{};
    blob.hdr.type    = abi::cpu_to_le32(kVgpuCmdResourceCreateBlob);
    blob.hdr.ctx_id  = abi::cpu_to_le32(kVenusCtxId);
    blob.resource_id = abi::cpu_to_le32(kResVenusShm);
    blob.blob_mem    = abi::cpu_to_le32(kVgpuBlobMemGuest);
    blob.blob_flags  = abi::cpu_to_le32(kVgpuBlobFlagMappable);
    blob.nr_entries  = abi::cpu_to_le32(1u);
    blob.blob_id     = 0u;
    blob.size        = abi::cpu_to_le64(kVenusDmaBytes);
    blob.entry.addr  = abi::cpu_to_le64(pa);
    blob.entry.length = abi::cpu_to_le32(kVenusDmaBytes);
    if (!vgpu_send_cmd(d, &blob, sizeof(blob), &resp, sizeof(resp)) ||
        abi::le32_to_cpu(resp.type) != kVgpuRespOkNoData) {
        return false;
    }

    VgpuCtxResource att{};
    att.hdr.type    = abi::cpu_to_le32(kVgpuCmdCtxAttachResource);
    att.hdr.ctx_id  = abi::cpu_to_le32(kVenusCtxId);
    att.resource_id = abi::cpu_to_le32(kResVenusShm);
    if (!vgpu_send_cmd(d, &att, sizeof(att), &resp, sizeof(resp)) ||
        abi::le32_to_cpu(resp.type) != kVgpuRespOkNoData) {
        return false;
    }

    // 4. Initialize Venus reply command stream and ring via SUBMIT_3D on kVenusCtxId.
    uint32_t init_w[48];
    VnEnc e{init_w, 0u, 48u};
    // vkSetReplyCommandStreamMESA
    e.u32(kVnCmdSetReplyCommandStreamMESA);
    e.u32(0u);
    e.u32(1u); // has pStream
    e.u32(kResVenusShm);
    e.u64(kVenusOffReply);
    e.u64(kVenusReplyBytes);
    // vkCreateRingMESA
    e.u32(kVnCmdCreateRingMESA);
    e.u32(0u);
    e.u64(kVenusRingId);
    e.u32(1u); // has pCreateInfo
    e.u32(kVnStypeRingCreateInfoMESA);
    e.u32(0u); // has pNext
    e.u32(0u); // flags
    e.u32(kResVenusShm);
    e.u64(0u);                // offset
    e.u64(kVenusRingRegion);  // size
    e.u64(50'000'000ull);     // idleTimeout (50 ms)
    e.u64(kVenusOffHead);
    e.u64(kVenusOffTail);
    e.u64(kVenusOffStatus);
    e.u64(kVenusOffRing);
    e.u64(kVenusRingBytes);
    e.u64(kVenusOffExtra);
    e.u64(kVenusExtraBytes);

    if (!vgpu_submit_3d_ctx(d, kVenusCtxId, init_w, e.len)) return false;
    d->has_venus = true;

    // 5. Run live Vulkan handshake over the Venus ring to verify host ICD connectivity.
    if (!venus_probe_host_vk(d)) {
        d->has_venus = false;
        return false;
    }

    // Format concise bring-up info string for /dev/fb0/ctl and console.
    size_t pos = 0u;
    fmt_append(d->venus_info_str, sizeof(d->venus_info_str), pos, "venus wire=");
    fmt_append_u32(d->venus_info_str, sizeof(d->venus_info_str), pos, d->venus_caps.wire_format_version);
    if (d->venus_host_api) {
        fmt_append(d->venus_info_str, sizeof(d->venus_info_str), pos, " vk=");
        fmt_append_u32(d->venus_info_str, sizeof(d->venus_info_str), pos, (d->venus_host_api >> 22) & 0x7Fu);
        fmt_append(d->venus_info_str, sizeof(d->venus_info_str), pos, ".");
        fmt_append_u32(d->venus_info_str, sizeof(d->venus_info_str), pos, (d->venus_host_api >> 12) & 0x3FFu);
    }
    if (d->venus_host_name[0]) {
        fmt_append(d->venus_info_str, sizeof(d->venus_info_str), pos, " host=");
        fmt_append(d->venus_info_str, sizeof(d->venus_info_str), pos, d->venus_host_name);
    }
    return true;
}

bool vgpu_venus_info(FbDev* self, abi::VenusInfo& out) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (!d->has_venus) return false;
    out = abi::VenusInfo{};
    out.wire_format_version = d->venus_caps.wire_format_version;
    out.vk_xml_version      = d->venus_caps.vk_xml_version;
    out.cmd_ser_version     = d->venus_caps.vk_ext_command_serialization_spec_version;
    out.venus_proto_version = d->venus_caps.vk_mesa_venus_protocol_spec_version;
    out.supports_blob_id_0  = d->venus_caps.supports_blob_id_0;
    out.host_api_version    = d->venus_host_api;
    out.host_vendor_id      = d->venus_host_vendor;
    out.host_device_id      = d->venus_host_device;
    out.host_device_type    = d->venus_host_type;
    for (size_t i = 0u; i < sizeof(out.host_device_name) && i < sizeof(d->venus_host_name); ++i) {
        out.host_device_name[i] = d->venus_host_name[i];
    }
    return true;
}

bool vgpu_venus_exec(FbDev* self, const uint8_t* cmd, uint32_t cmd_bytes,
                     uint8_t* reply, uint32_t reply_cap, uint32_t* out_reply_bytes) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (!d->has_venus || !cmd || cmd_bytes == 0u) return false;
    const bool want_reply = (reply != nullptr && reply_cap > 0u);
    if (want_reply) {
        __builtin_memset(reinterpret_cast<void*>(d->venus_dma_va + kVenusOffReply), 0, kVenusReplyBytes);
    }
    if (!venus_ring_submit(d, cmd, cmd_bytes, want_reply)) return false;
    if (want_reply) {
        const uint32_t copy_n = reply_cap < kVenusReplyBytes ? reply_cap : kVenusReplyBytes;
        __builtin_memcpy(reply, reinterpret_cast<const void*>(d->venus_dma_va + kVenusOffReply), copy_n);
        if (out_reply_bytes) *out_reply_bytes = copy_n;
    } else if (out_reply_bytes) {
        *out_reply_bytes = 0u;
    }
    return true;
}

} // namespace fb::virgl_drv
