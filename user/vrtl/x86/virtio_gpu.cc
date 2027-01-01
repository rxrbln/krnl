// vrtl: VirtIO GPU (2D, RESOURCE_BLOB, and opt-in 3D context / SUBMIT_3D plumbing)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_gpu.h"

#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "machine.h"

namespace vrtl {

using namespace hw;

namespace {

// VirtIO-GPU 1.2 blob & 3D commands (supplementing include/hw/virtio_gpu.h)
constexpr uint32_t kVgpuCmdSetScanoutBlob    = 0x010Du;
constexpr uint32_t kVgpuCmdResourceMapBlob   = 0x010Eu;
constexpr uint32_t kVgpuCmdResourceUnmapBlob = 0x010Fu;
constexpr uint32_t kVgpuCmdCtxDestroy        = 0x0201u;
constexpr uint32_t kVgpuCmdTransferToHost3d  = 0x0205u;
constexpr uint32_t kVgpuRespOkMapInfo        = 0x1106u;
constexpr uint32_t kVgpuMapCacheCached       = 0x01u;
constexpr uint32_t kVgpuCtxInitCapsetMask    = 0x000000FFu;
constexpr uint32_t kPipeTargetBuffer         = 0u;

// Bytes per element for VirGL/Gallium 3D formats (subset of pipe_format; default 4 for RGBA8/Z24S8).
uint32_t format_bpp_3d(uint32_t format) {
    switch (format) {
    case 64u:  // PIPE_FORMAT_R8_UNORM
    case 65u:  // PIPE_FORMAT_R8_SNORM
    case 66u:  // PIPE_FORMAT_R8_UINT
    case 87u:  // PIPE_FORMAT_A8_UNORM
    case 88u:  // PIPE_FORMAT_L8_UNORM
    case 90u:  // PIPE_FORMAT_I8_UNORM
        return 1u;
    case 16u:  // PIPE_FORMAT_Z16_UNORM
    case 76u:  // PIPE_FORMAT_R16_UNORM
    case 89u:  // PIPE_FORMAT_L8A8_UNORM
    case 115u: // PIPE_FORMAT_B5G6R5_UNORM
    case 116u: // PIPE_FORMAT_B5G5R5A1_UNORM
    case 117u: // PIPE_FORMAT_B4G4R4A4_UNORM
        return 2u;
    case 31u:  // PIPE_FORMAT_R16G16B16A16_FLOAT
    case 79u:  // PIPE_FORMAT_R16G16B16A16_UNORM
    case 92u:  // PIPE_FORMAT_R32G32_FLOAT
        return 8u;
    case 32u:  // PIPE_FORMAT_R32G32B32A32_FLOAT
    case 97u:  // PIPE_FORMAT_R32G32B32A32_UINT
        return 16u;
    default:
        return 4u;
    }
}

bool validate_virgl_stream(const uint8_t* data, uint32_t bytes, uint32_t& out_packets) {
    out_packets = 0u;
    if ((bytes & 3u) != 0u) return false;
    const uint32_t nwords = bytes / 4u;
    uint32_t pos = 0u;
    while (pos < nwords) {
        uint32_t hdr = 0u;
        memcpy(&hdr, data + pos * 4u, 4u);
        const uint32_t len = hdr >> 16;
        if (len > nwords - pos - 1u) return false;
        pos += 1u + len;
        ++out_packets;
    }
    return true;
}

std::vector<uint8_t> build_virgl_capset(uint32_t version, uint32_t gpu_caps) {
    // Compact VirGL capset blob (first dword = max_version, followed by baseline GL/pipe capability words).
    std::vector<uint8_t> blob(256u, 0u);
    auto put32 = [&](size_t off, uint32_t v) {
        if (off + 4u <= blob.size()) memcpy(blob.data() + off, &v, 4u);
    };
    const bool hw_pipe = (gpu_caps & (abi::kDrmCap3dAccel | abi::kDrmCapPipe)) != 0u;
    put32(0u, version);                       // max_version
    put32(4u, 0x000003FFu);                   // prim_mask (points..polygon)
    put32(8u, hw_pipe ? 300u : 210u);         // glsl_level
    put32(12u, 4096u);                        // max_texture_2d_size
    put32(16u, 256u);                         // max_texture_3d_size
    put32(20u, 2048u);                        // max_texture_cube_size
    put32(24u, 16u);                          // max_vertex_attribs
    put32(28u, 8u);                           // max_render_targets
    put32(32u, 16u);                          // max_samplers
    put32(36u, gpu_caps);                     // host gpu-srv capability mask
    return blob;
}

struct VgpuSetScanoutBlob {
    hw::VgpuCtrlHdr hdr;
    hw::VgpuRect    r;
    uint32_t        scanout_id;
    uint32_t        resource_id;
    uint32_t        width;
    uint32_t        height;
    uint32_t        format;
    uint32_t        padding;
    uint32_t        strides[4];
    uint32_t        offsets[4];
};

struct VgpuResourceMapBlob {
    hw::VgpuCtrlHdr hdr;
    uint32_t        resource_id;
    uint32_t        padding;
    uint64_t        offset;
};

struct VgpuResourceUnmapBlob {
    hw::VgpuCtrlHdr hdr;
    uint32_t        resource_id;
    uint32_t        padding;
};

struct VgpuRespMapInfo {
    hw::VgpuCtrlHdr hdr;
    uint32_t        map_info;
    uint32_t        padding;
};

bool valid_format(uint32_t format) {
    switch (format) {
    case hw::kVgpuFmtB8G8R8A8Unorm2d: case hw::kVgpuFmtB8G8R8X8Unorm2d: case hw::kVgpuFmtA8R8G8B8Unorm2d: case hw::kVgpuFmtX8R8G8B8Unorm2d:
    case hw::kVgpuFmtR8G8B8A8Unorm2d: case hw::kVgpuFmtX8B8G8R8Unorm2d: case hw::kVgpuFmtA8B8G8R8Unorm2d: case hw::kVgpuFmtR8G8B8X8Unorm2d:
        return true;
    default: return false;
    }
}

} // namespace

static void convert_row(uint32_t* row, size_t count, uint32_t format);

VirtioGpu::VirtioGpu(Vm& vm, const char* title, uint32_t width, uint32_t height, const char* gpu3d_mode)
    : VirtioDevice(vm, {kVirtioPciVendor, kVirtioPciModern + kVirtioIdGpu, kVirtioIdGpu, 0x03, 0x80, 1},
                   kVgpuFeatEdid | kVgpuFeatResourceBlob, kVgpuQueues),
      _disp_w(width >= 64u && width <= kMaxSide ? width : kWidth),
      _disp_h(height >= 64u && height <= kMaxSide ? height : kHeight),
      _window(_ring, title), _gpu3d_drm(_ring) {
    usr::ring_init(_ring);
    init_3d_caps(gpu3d_mode);
}

VirtioGpu::~VirtioGpu() {
    __atomic_store_n(&_stopping, true, __ATOMIC_SEQ_CST);
    _work.signal();
    _thread.join();
    release_gpu3d_shm();
    _gpu3d_drm.close();
}

bool VirtioGpu::ensure_gpu3d_shm(uint32_t min_bytes) {
    if (min_bytes > abi::kDrmShmBulkBytes) return false;
    if (_gpu3d_shm && _gpu3d_shm_ptr && _gpu3d_shm_bytes >= min_bytes) return true;
    release_gpu3d_shm();
    uint32_t alloc_bytes = (min_bytes + 4095u) & ~4095u;
    if (alloc_bytes < abi::kDrmShmMaxBytes) alloc_bytes = abi::kDrmShmMaxBytes;
    if (alloc_bytes > abi::kDrmShmBulkBytes) alloc_bytes = abi::kDrmShmBulkBytes;
    const int32_t sid = usr::shm_create(_ring, alloc_bytes, 0u);
    if (sid <= 0) return false;
    auto* const ptr = reinterpret_cast<uint8_t*>(usr::shm_map(_ring, static_cast<uint32_t>(sid), alloc_bytes));
    if (!ptr) {
        (void)usr::shm_unmap(_ring, static_cast<uint32_t>(sid));
        return false;
    }
    _gpu3d_shm = static_cast<uint32_t>(sid);
    _gpu3d_shm_ptr = ptr;
    _gpu3d_shm_bytes = alloc_bytes;
    return true;
}

void VirtioGpu::release_gpu3d_shm() {
    if (_gpu3d_shm) {
        (void)usr::shm_unmap(_ring, _gpu3d_shm);
        _gpu3d_shm = 0u;
    }
    _gpu3d_shm_ptr = nullptr;
    _gpu3d_shm_bytes = 0u;
}

void VirtioGpu::init_3d_caps(const char* mode_override) {
    if (const char* t = getenv("VRTL_GPU_3D_TRACE"); t && t[0] && t[0] != '0') _gpu3d_trace = true;
    const char* const env_opt = getenv("VRTL_GPU_3D");
    const char* const opt = (mode_override && mode_override[0]) ? mode_override : env_opt;
    if (!opt || !opt[0] || !strcmp(opt, "0") || !strcmp(opt, "off") || !strcmp(opt, "none") || !strcmp(opt, "2d")) return;
    const bool mode_auto = !strcmp(opt, "auto");
    const bool mode_venus_only = !strcmp(opt, "venus");
    const bool mode_virgl = !strcmp(opt, "1") || !strcmp(opt, "virgl") || !strcmp(opt, "on");

    if (_gpu3d_drm.open()) _gpu3d_caps = _gpu3d_drm.caps;

    // Probe host gpu-srv Venus capability if available.
    if ((_gpu3d_caps & abi::kDrmCapVenus) != 0u && ensure_gpu3d_shm(static_cast<uint32_t>(sizeof(abi::DrmReq) + sizeof(abi::VenusInfo)))) {
        abi::DrmReq q{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kVenusInfo);
        q.cs_shm_id = _gpu3d_shm;
        q.cs_shm_off = static_cast<uint32_t>(sizeof(abi::DrmReq));
        q.cs_bytes = static_cast<uint32_t>(sizeof(abi::VenusInfo));
        abi::DrmResp r{};
        if (_gpu3d_drm.call_shm(q, r, _gpu3d_shm_ptr, _gpu3d_shm) == 0 && r.size >= sizeof(abi::VenusInfo)) {
            abi::VenusInfo vi{};
            memcpy(&vi, _gpu3d_shm_ptr + sizeof(abi::DrmReq), sizeof(vi));
            if (vi.wire_format_version != 0u) {
                VgpuVenusCaps vc{};
                vc.wire_format_version = vi.wire_format_version;
                vc.vk_xml_version = vi.vk_xml_version;
                vc.vk_ext_command_serialization_spec_version = vi.cmd_ser_version;
                vc.vk_mesa_venus_protocol_spec_version = vi.venus_proto_version;
                vc.supports_blob_id_0 = vi.supports_blob_id_0;
                CapsetDesc cs{};
                cs.id = kVgpuCapsetVenus;
                cs.max_version = 0u;
                cs.max_size = static_cast<uint32_t>(sizeof(vc));
                cs.data.resize(sizeof(vc));
                memcpy(cs.data.data(), &vc, sizeof(vc));
                _capsets.push_back(std::move(cs));
                _gpu3d_venus = true;
            }
        }
    }

    const bool has_gpu_3d = (_gpu3d_caps & (abi::kDrmCap3dAccel | abi::kDrmCapPipe)) != 0u;
    if (!mode_venus_only && (mode_virgl || (mode_auto && has_gpu_3d))) {
        CapsetDesc v1{};
        v1.id = kVgpuCapsetVirgl;
        v1.max_version = 1u;
        v1.data = build_virgl_capset(1u, _gpu3d_caps);
        v1.max_size = static_cast<uint32_t>(v1.data.size());
        _capsets.push_back(std::move(v1));

        CapsetDesc v2{};
        v2.id = kVgpuCapsetVirgl2;
        v2.max_version = 2u;
        v2.data = build_virgl_capset(2u, _gpu3d_caps);
        v2.max_size = static_cast<uint32_t>(v2.data.size());
        _capsets.push_back(std::move(v2));
    }

    if (_capsets.empty()) {
        release_gpu3d_shm();
        _gpu3d_drm.close();
        return;
    }

    _gpu3d_enabled = true;
    _config.capsets = static_cast<uint32_t>(_capsets.size());
    offer(kVgpuFeatVirgl);
    if (_gpu3d_venus || _capsets.size() > 1u) offer(kVgpuFeatContextInit);
    fprintf(stderr, "vrtl[vgpu:3d]: enabled %u capset(s) (host_caps=0x%x venus=%u)\n",
            _config.capsets, _gpu3d_caps, static_cast<unsigned>(_gpu3d_venus));
}

bool VirtioGpu::forward_venus_3d(const uint8_t* payload, uint32_t size) {
    if (!_gpu3d_venus || !payload || !size) return false;
    if (size > abi::kDrmShmBulkBytes - sizeof(abi::DrmReq)) return false;
    if (!ensure_gpu3d_shm(static_cast<uint32_t>(sizeof(abi::DrmReq)) + size)) return false;
    memcpy(_gpu3d_shm_ptr + sizeof(abi::DrmReq), payload, size);
    abi::DrmReq q{};
    q.op = static_cast<uint32_t>(abi::DrmOp::kVenusExec);
    q.flags = 0u;
    q.cs_shm_id = _gpu3d_shm;
    q.cs_shm_off = static_cast<uint32_t>(sizeof(abi::DrmReq));
    q.cs_bytes = size;
    abi::DrmResp r{};
    return _gpu3d_drm.call_shm(q, r, _gpu3d_shm_ptr, _gpu3d_shm) == 0;
}

void VirtioGpu::config_write(uint32_t at, uint32_t size, uint32_t v) {
    if (at == offsetof(VgpuConfig, events_clear) && size == 4u) {
        __atomic_and_fetch(&_config.events_read, ~v, __ATOMIC_RELAXED);
    }
}

// running() is false: the thread takes nothing more.
void VirtioGpu::reset() {
    Guard guard(_mutex);
    _resources.clear();
    _contexts.clear();
    _pixel_bytes = 0;
    _backing_entries = 0;
    _scanout = 0, _view = {}, _cursor = {};
    _last_cur_shown = false, _last_cur_y0 = _last_cur_y1 = 0;
    _dirty_y0 = ~0u, _dirty_y1 = 0;
    mark_dirty_all();
}

void VirtioGpu::mark_dirty(uint32_t y0, uint32_t y1) {
    if (y0 >= y1) return;
    _dirty = true;
    if (y0 < _dirty_y0) _dirty_y0 = y0;
    if (y1 > _dirty_y1) _dirty_y1 = y1;
    if (_view.height) _dirty_bands |= dirty_band_bits(y0, y1, _view.height);
    else _dirty_bands = ~0ull;
}

void VirtioGpu::mark_dirty_bands(uint32_t y0, uint32_t y1, uint64_t bands) {
    if (!bands || y0 >= y1) return;
    _dirty = true;
    if (y0 < _dirty_y0) _dirty_y0 = y0;
    if (y1 > _dirty_y1) _dirty_y1 = y1;
    _dirty_bands |= bands;
}

bool VirtioGpu::take(uint32_t i, Chain& chain) {
    Guard guard(queue(i).mutex);
    return running() && queue(i).pop(_vm, chain);
}

void VirtioGpu::give(uint32_t i, const Chain& chain, size_t written) {
    Guard guard(queue(i).mutex);
    queue(i).push(_vm, chain, written);
    interrupt(i);
}

void VirtioGpu::work() {
    constexpr uint32_t kBatch = 16;
    Chain batch[kBatch];
    size_t batch_written[kBatch]{};
    while (!__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) {
        const uint32_t seen = _work.count();
        bool poll_events = false;
        uint64_t wait_ns = kNever;
        {
            Guard guard(_mutex);
            uint32_t ctrl_limit = 0, cursor_limit = 0;
            {
                Guard qg(queue(kVgpuControlQueue).mutex);
                ctrl_limit = queue(kVgpuControlQueue).size;
            }
            {
                Guard qg(queue(kVgpuCursorQueue).mutex);
                cursor_limit = queue(kVgpuCursorQueue).size;
            }
            bool ctrl_any = false;
            for (uint32_t total = 0; total < ctrl_limit;) {
                uint32_t n = 0;
                const uint32_t want = ctrl_limit - total < kBatch ? ctrl_limit - total : kBatch;
                {
                    Guard qg(queue(kVgpuControlQueue).mutex);
                    while (n < want && running() && queue(kVgpuControlQueue).pop(_vm, batch[n])) ++n;
                }
                if (!n) break;
                for (uint32_t k = 0; k < n; ++k) {
                    VgpuCtrlHdr request{}, header{};
                    size_t written = sizeof(header);
                    header.type = batch[k].get(0, request) ? control(batch[k], batch[k], written) : uint32_t{kVgpuRespErrUnspec};
                    if (request.flags & kVgpuFlagFence) header.flags = kVgpuFlagFence, header.fence_id = request.fence_id, header.ctx_id = request.ctx_id;
                    batch_written[k] = batch[k].put(0, header) ? written : 0;
                }
                {
                    Guard qg(queue(kVgpuControlQueue).mutex);
                    for (uint32_t k = 0; k < n; ++k) queue(kVgpuControlQueue).put(_vm, batch[k].head(), batch_written[k]);
                }
                ctrl_any = true;
                total += n;
                if (n < want) break;
            }
            if (ctrl_any) {
                Guard qg(queue(kVgpuControlQueue).mutex);
                queue(kVgpuControlQueue).publish(_vm);
                if (running()) interrupt(kVgpuControlQueue);
            }
            bool cursor_any = false;
            for (uint32_t total = 0; total < cursor_limit;) {
                uint32_t n = 0;
                const uint32_t want = cursor_limit - total < kBatch ? cursor_limit - total : kBatch;
                {
                    Guard qg(queue(kVgpuCursorQueue).mutex);
                    while (n < want && running() && queue(kVgpuCursorQueue).pop(_vm, batch[n])) ++n;
                }
                if (!n) break;
                for (uint32_t k = 0; k < n; ++k) cursor(batch[k]);
                {
                    Guard qg(queue(kVgpuCursorQueue).mutex);
                    for (uint32_t k = 0; k < n; ++k) queue(kVgpuCursorQueue).put(_vm, batch[k].head(), 0);
                }
                cursor_any = true;
                total += n;
                if (n < want) break;
            }
            if (cursor_any) {
                Guard qg(queue(kVgpuCursorQueue).mutex);
                queue(kVgpuCursorQueue).publish(_vm);
                if (running()) interrupt(kVgpuCursorQueue);
            }
            const uint64_t now = now_ns();
            if (now >= _next_frame) {
                if (_dirty) show();
                poll_events = true;
                _next_frame = now + kFrameNs;
            }
            if (_window.shown() || _dirty) wait_ns = now < _next_frame ? _next_frame - now : 0u;
            for (const uint32_t i : {uint32_t{kVgpuControlQueue}, uint32_t{kVgpuCursorQueue}}) {
                Guard queue_guard(queue(i).mutex);
                if (running() && queue(i).ask(_vm, true)) _work.signal();
            }
        }
        if (poll_events) events();
        if (__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) break;
        if (wait_ns > 0u) _work.wait(seen, wait_ns);
    }
}

// --- Requests ---

VirtioGpu::Resource* VirtioGpu::resource(uint32_t id) {
    const auto found = _resources.find(id);
    return found == _resources.end() ? nullptr : &found->second;
}

VirtioGpu::Ctx3d* VirtioGpu::context(uint32_t id) {
    const auto found = _contexts.find(id);
    return found == _contexts.end() ? nullptr : &found->second;
}

uint32_t VirtioGpu::control(const Chain& chain, Chain& answer, size_t& written) {
    VgpuCtrlHdr h{};
    (void)chain.get(0, h);
    switch (h.type) {
    case kVgpuCmdGetDisplayInfo: {
        VgpuRespDisplayInfo info{};
        info.pmodes[0] = {{0, 0, _disp_w, _disp_h}, 1, 0};
        written = sizeof(info);
        return answer.put(0, info) ? uint32_t{kVgpuRespOkDisplayInfo} : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdGetEdid: {
        VgpuGetEdid req{};
        if (!chain.get(0, req) || req.scanout != 0) return kVgpuRespErrParameter;
        VgpuRespEdid resp{};
        resp.size = 128;
        uint8_t* const ed = resp.edid;
        static constexpr uint8_t kHeader[8] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
        memcpy(ed, kHeader, 8);
        ed[8] = 0x5A, ed[9] = 0x52; // "VR" manufacturer ID
        ed[10] = 0x01, ed[11] = 0x00, ed[16] = 1, ed[17] = 36; // 2026
        ed[18] = 1, ed[19] = 4; // EDID 1.4
        ed[20] = 0xA5, ed[21] = 34, ed[22] = 27, ed[23] = 120, ed[24] = 0x06; // digital, preferred timing
        // Detailed Timing Descriptor #1 at byte 54 for _disp_w x _disp_h @ 60 Hz
        const uint32_t ha = _disp_w, va = _disp_h, hb = 160, vb = 32;
        const uint32_t pclk10k = ((ha + hb) * (va + vb) * 60u) / 10000u;
        ed[54] = static_cast<uint8_t>(pclk10k), ed[55] = static_cast<uint8_t>(pclk10k >> 8);
        ed[56] = static_cast<uint8_t>(ha), ed[57] = static_cast<uint8_t>(hb);
        ed[58] = static_cast<uint8_t>(((ha >> 8) & 0x0Fu) << 4 | ((hb >> 8) & 0x0Fu));
        ed[59] = static_cast<uint8_t>(va), ed[60] = static_cast<uint8_t>(vb);
        ed[61] = static_cast<uint8_t>(((va >> 8) & 0x0Fu) << 4 | ((vb >> 8) & 0x0Fu));
        ed[62] = 16, ed[63] = 32, ed[64] = 0x13, ed[66] = 80, ed[67] = 60, ed[71] = 0x1E;
        uint8_t sum = 0;
        for (uint32_t i = 0; i < 127; ++i) sum = static_cast<uint8_t>(sum + ed[i]);
        ed[127] = static_cast<uint8_t>(-sum);
        written = sizeof(resp);
        return answer.put(0, resp) ? uint32_t{kVgpuRespOkEdid} : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdGetCapsetInfo: return get_capset_info(chain, answer, written);
    case kVgpuCmdGetCapset: return get_capset(chain, answer, written);
    case kVgpuCmdCtxCreate: return ctx_create(chain);
    case kVgpuCmdCtxDestroy: return ctx_destroy(chain);
    case kVgpuCmdCtxAttachResource: return ctx_attach_resource(chain);
    case kVgpuCmdCtxDetachResource: return ctx_detach_resource(chain);
    case kVgpuCmdResourceCreate2d: {
        VgpuResourceCreate2d c{};
        return chain.get(0, c) ? create(c) : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdResourceCreate3d: {
        VgpuResourceCreate3d c{};
        return chain.get(0, c) ? create_3d(c) : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdResourceCreateBlob: return create_blob(chain);
    case kVgpuCmdResourceUnref: {
        VgpuResourceUnref u{};
        if (!chain.get(0, u)) return kVgpuRespErrResource;
        const auto it = _resources.find(u.resource_id);
        if (it == _resources.end()) return kVgpuRespErrResource;
        const size_t bytes = it->second.pixels.size() * sizeof(uint32_t) + it->second.data3d.size();
        const size_t backing_n = it->second.backing.size();
        _pixel_bytes = _pixel_bytes >= bytes ? _pixel_bytes - bytes : 0;
        _backing_entries = _backing_entries >= backing_n ? _backing_entries - backing_n : 0;
        for (auto& kv : _contexts) kv.second.resources.erase(u.resource_id);
        _resources.erase(it);
        if (_scanout == u.resource_id) _scanout = 0, mark_dirty_all();
        return kVgpuRespOkNoData;
    }
    case kVgpuCmdSetScanout: {
        VgpuSetScanout s{};
        return chain.get(0, s) ? set_scanout(s) : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdSetScanoutBlob: return set_scanout_blob(chain);
    case kVgpuCmdResourceMapBlob: return map_blob(chain, answer, written);
    case kVgpuCmdResourceUnmapBlob: return unmap_blob(chain);
    case kVgpuCmdResourceFlush: {
        VgpuResourceFlush f{};
        Resource* const r = chain.get(0, f) ? resource(f.resource_id) : nullptr;
        if (!r) return kVgpuRespErrResource;
        if (f.resource_id == _scanout && f.r.width && f.r.height) {
            const uint64_t fx0 = f.r.x, fx1 = fx0 + f.r.width;
            const uint64_t vx0 = _view.x, vx1 = vx0 + _view.width;
            if (fx0 < vx1 && fx1 > vx0) {
                const uint64_t fy0 = f.r.y;
                const uint64_t fy1 = fy0 + f.r.height;
                const uint64_t view_y = _view.y;
                const uint64_t vy0 = fy0 > view_y ? fy0 - view_y : 0u;
                const uint64_t vy1 = fy1 > view_y ? fy1 - view_y : 0u;
                const uint32_t cy0 = vy0 < _view.height ? static_cast<uint32_t>(vy0) : _view.height;
                const uint32_t cy1 = vy1 < _view.height ? static_cast<uint32_t>(vy1) : _view.height;
                if (cy0 < cy1) {
                    uint64_t bands = dirty_band_bits(cy0, cy1, _view.height);
                    if (!r->blob && r->xfer_has && _view.y == 0u && _view.height == r->height) {
                        const uint64_t tight = bands & r->xfer_bands;
                        if (tight) {
                            bands = tight;
                            r->xfer_bands &= ~tight;
                            if (!r->xfer_bands) r->xfer_has = false;
                        }
                    }
                    mark_dirty_bands(cy0, cy1, bands);
                }
            }
        }
        return kVgpuRespOkNoData;
    }
    case kVgpuCmdTransferToHost2d: {
        VgpuTransferToHost2d t{};
        return chain.get(0, t) ? transfer(t) : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdTransferToHost3d: {
        VgpuTransferHost3d t{};
        return chain.get(0, t) ? transfer_3d(t, true) : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdTransferFromHost3d: {
        VgpuTransferHost3d t{};
        return chain.get(0, t) ? transfer_3d(t, false) : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdSubmit3d: return submit_3d(chain);
    case kVgpuCmdResourceAttachBack: return attach(chain);
    case kVgpuCmdResourceDetachBack: {
        VgpuResourceUnref d{};
        Resource* const r = chain.get(0, d) ? resource(d.resource_id) : nullptr;
        if (!r) return kVgpuRespErrResource;
        _backing_entries = _backing_entries >= r->backing.size() ? _backing_entries - r->backing.size() : 0;
        r->backing.clear();
        return kVgpuRespOkNoData;
    }
    default: return kVgpuRespErrUnspec;
    }
}

uint32_t VirtioGpu::create(const VgpuResourceCreate2d& c) {
    if (!valid_format(c.format)) return kVgpuRespErrParameter;
    if (!c.resource_id || resource(c.resource_id)) return kVgpuRespErrResource;
    if (!c.width || !c.height || c.width > kMaxSide || c.height > kMaxSide) return kVgpuRespErrParameter;
    const size_t pixels = size_t{c.width} * c.height;
    const size_t bytes = pixels * sizeof(uint32_t);
    if (_resources.size() >= kMaxResources || bytes > kMaxPixelBytes - _pixel_bytes) return kVgpuRespErrOutOfMemory;
    Resource& r = _resources[c.resource_id];
    r.format = c.format, r.width = c.width, r.height = c.height;
    r.pixels.assign(pixels, 0);
    _pixel_bytes += bytes;
    return kVgpuRespOkNoData;
}

uint32_t VirtioGpu::get_capset_info(const Chain& chain, Chain& answer, size_t& written) {
    VgpuGetCapsetInfo req{};
    if (!chain.get(0, req)) return kVgpuRespErrUnspec;
    if (req.capset_index >= _capsets.size()) return kVgpuRespErrParameter;
    const CapsetDesc& cs = _capsets[req.capset_index];
    VgpuRespCapsetInfo resp{};
    resp.capset_id = cs.id;
    resp.capset_max_version = cs.max_version;
    resp.capset_max_size = cs.max_size;
    written = sizeof(resp);
    return answer.put(0, resp) ? uint32_t{kVgpuRespOkCapsetInfo} : uint32_t{kVgpuRespErrUnspec};
}

uint32_t VirtioGpu::get_capset(const Chain& chain, Chain& answer, size_t& written) {
    VgpuGetCapset req{};
    if (!chain.get(0, req)) return kVgpuRespErrUnspec;
    const CapsetDesc* found = nullptr;
    for (const CapsetDesc& cs : _capsets) {
        if (cs.id == req.capset_id && req.capset_version <= cs.max_version) {
            found = &cs;
            break;
        }
    }
    if (!found) return kVgpuRespErrParameter;
    if (answer.writable() < sizeof(VgpuCtrlHdr)) return kVgpuRespErrUnspec;
    const size_t avail = answer.writable() - sizeof(VgpuCtrlHdr);
    const size_t copy_n = found->data.size() < avail ? found->data.size() : avail;
    if (copy_n && answer.write(sizeof(VgpuCtrlHdr), found->data.data(), copy_n) != copy_n) return kVgpuRespErrUnspec;
    written = sizeof(VgpuCtrlHdr) + copy_n;
    return kVgpuRespOkCapset;
}

uint32_t VirtioGpu::ctx_create(const Chain& chain) {
    VgpuCtxCreate req{};
    if (!chain.get(0, req)) return kVgpuRespErrUnspec;
    const uint32_t id = req.hdr.ctx_id;
    if (!id || context(id)) return kVgpuRespErrContext;
    if (_contexts.size() >= kMaxContexts) return kVgpuRespErrOutOfMemory;
    const uint32_t capset_id = req.context_init & kVgpuCtxInitCapsetMask;
    if (capset_id && !_capsets.empty()) {
        bool ok = false;
        for (const CapsetDesc& cs : _capsets)
            if (cs.id == capset_id) ok = true;
        if (!ok) return kVgpuRespErrParameter;
    }
    size_t nlen = req.nlen < sizeof(req.debug_name) ? req.nlen : sizeof(req.debug_name);
    for (size_t i = 0; i < nlen; ++i)
        if (req.debug_name[i] == '\0') { nlen = i; break; }
    Ctx3d& ctx = _contexts[id];
    ctx.id = id;
    ctx.context_init = req.context_init;
    ctx.name.assign(req.debug_name, nlen);
    if (_gpu3d_trace) {
        fprintf(stderr, "vrtl[vgpu:3d]: ctx_create id=%u init=0x%x name=\"%s\"\n", id, req.context_init, ctx.name.c_str());
    }
    return kVgpuRespOkNoData;
}

uint32_t VirtioGpu::ctx_destroy(const Chain& chain) {
    VgpuCtrlHdr req{};
    if (!chain.get(0, req)) return kVgpuRespErrUnspec;
    const auto it = _contexts.find(req.ctx_id);
    if (it == _contexts.end()) return kVgpuRespErrContext;
    if (_gpu3d_trace) {
        fprintf(stderr, "vrtl[vgpu:3d]: ctx_destroy id=%u cmds=%llu bytes=%llu\n",
                req.ctx_id, static_cast<unsigned long long>(it->second.submitted_cmds),
                static_cast<unsigned long long>(it->second.submitted_bytes));
    }
    _contexts.erase(it);
    return kVgpuRespOkNoData;
}

uint32_t VirtioGpu::ctx_attach_resource(const Chain& chain) {
    VgpuCtxResource req{};
    if (!chain.get(0, req)) return kVgpuRespErrUnspec;
    Ctx3d* const ctx = context(req.hdr.ctx_id);
    if (!ctx) return kVgpuRespErrContext;
    if (!resource(req.resource_id)) return kVgpuRespErrResource;
    ctx->resources.insert(req.resource_id);
    return kVgpuRespOkNoData;
}

uint32_t VirtioGpu::ctx_detach_resource(const Chain& chain) {
    VgpuCtxResource req{};
    if (!chain.get(0, req)) return kVgpuRespErrUnspec;
    Ctx3d* const ctx = context(req.hdr.ctx_id);
    if (!ctx) return kVgpuRespErrContext;
    if (!resource(req.resource_id)) return kVgpuRespErrResource;
    ctx->resources.erase(req.resource_id);
    return kVgpuRespOkNoData;
}

uint32_t VirtioGpu::create_3d(const VgpuResourceCreate3d& c) {
    if (!c.resource_id || resource(c.resource_id)) return kVgpuRespErrResource;
    if (!c.width || !c.height || !c.depth || !c.array_size) return kVgpuRespErrParameter;
    if (c.last_level > 15u || c.nr_samples > 16u) return kVgpuRespErrParameter;
    const bool is_buf = (c.target == kPipeTargetBuffer);
    uint32_t bpp = is_buf ? 1u : format_bpp_3d(c.format);
    uint64_t total_bytes = 0u;
    if (is_buf) {
        if (c.height != 1u || c.depth != 1u || c.array_size != 1u || c.width > kMaxPixelBytes) return kVgpuRespErrParameter;
        total_bytes = c.width;
    } else {
        if (c.width > kMaxSide || c.height > kMaxSide || c.depth > 2048u || c.array_size > 2048u) return kVgpuRespErrParameter;
        const uint64_t wh = uint64_t{c.width} * c.height;
        const uint64_t layers = uint64_t{c.depth} * c.array_size;
        if (layers > kMaxPixelBytes / bpp || wh > (kMaxPixelBytes / bpp) / layers) return kVgpuRespErrOutOfMemory;
        total_bytes = wh * layers * bpp;
    }
    if (_resources.size() >= kMaxResources || total_bytes > kMaxPixelBytes - _pixel_bytes) return kVgpuRespErrOutOfMemory;

    Resource& r = _resources[c.resource_id];
    r.is_3d = true;
    r.target = c.target;
    r.format = c.format;
    r.bind = c.bind;
    r.width = c.width;
    r.height = c.height;
    r.depth = c.depth;
    r.array_size = c.array_size;
    r.last_level = c.last_level;
    r.nr_samples = c.nr_samples;
    r.flags3d = c.flags;
    r.bpp = bpp;
    if (!is_buf && c.depth == 1u && c.array_size == 1u && valid_format(c.format)) {
        r.pixels.assign(size_t{c.width} * c.height, 0u);
        _pixel_bytes += r.pixels.size() * sizeof(uint32_t);
    } else {
        r.data3d.assign(static_cast<size_t>(total_bytes), 0u);
        _pixel_bytes += r.data3d.size();
    }
    return kVgpuRespOkNoData;
}

bool VirtioGpu::rw_backing_bytes(const Resource& r, uint64_t offset, uint8_t* buf, size_t bytes, bool from_guest, size_t* cursor_bi, uint64_t* cursor_pos) const {
    if (!bytes) return true;
    size_t bi = 0u;
    uint64_t boff = offset;
    if (cursor_bi && cursor_pos && *cursor_bi < r.backing.size() && offset >= *cursor_pos) {
        bi = *cursor_bi;
        boff = offset - *cursor_pos;
    }
    uint64_t entry_start = offset - boff;
    while (bi < r.backing.size() && boff >= r.backing[bi].length) {
        boff -= r.backing[bi].length;
        entry_start += r.backing[bi].length;
        ++bi;
    }
    if (cursor_bi && cursor_pos) {
        *cursor_bi = bi;
        *cursor_pos = entry_start;
    }
    size_t left = bytes;
    while (left) {
        if (bi >= r.backing.size()) return false;
        const VgpuMemEntry& e = r.backing[bi];
        if (e.length == 0u) {
            ++bi;
            continue;
        }
        const uint64_t avail = e.length - boff;
        const size_t part = avail < left ? static_cast<size_t>(avail) : left;
        if (boff > ~uint64_t{0} - e.addr) return false;
        uint8_t* const guest = from_guest ? _vm.at(e.addr + boff, part) : _vm.at_write(e.addr + boff, part);
        if (!guest) return false;
        if (from_guest) memcpy(buf, guest, part);
        else memcpy(guest, buf, part);
        buf += part;
        left -= part;
        boff += part;
        if (boff == e.length) boff = 0u, entry_start += e.length, ++bi;
    }
    if (cursor_bi && cursor_pos) {
        *cursor_bi = bi;
        *cursor_pos = entry_start;
    }
    return true;
}

static void unconvert_row(uint32_t* dst, const uint32_t* src, size_t count, uint32_t format) {
    switch (format) {
    case kVgpuFmtB8G8R8A8Unorm2d:
    case kVgpuFmtB8G8R8X8Unorm2d:
        memcpy(dst, src, count * sizeof(uint32_t));
        return;
    case kVgpuFmtA8R8G8B8Unorm2d:
    case kVgpuFmtX8R8G8B8Unorm2d:
        for (size_t x = 0; x < count; ++x) dst[x] = __builtin_bswap32(src[x]);
        return;
    case kVgpuFmtR8G8B8A8Unorm2d:
    case kVgpuFmtR8G8B8X8Unorm2d:
        for (size_t x = 0; x < count; ++x) {
            const uint32_t v = src[x];
            dst[x] = (v & 0xFF00FF00u) | ((v >> 16) & 0xFFu) | ((v & 0xFFu) << 16);
        }
        return;
    default: // A8B8G8R8 / X8B8G8R8
        for (size_t x = 0; x < count; ++x) {
            const uint32_t v = src[x];
            dst[x] = (v << 8) | (v >> 24);
        }
        return;
    }
}

uint32_t VirtioGpu::transfer_3d(const VgpuTransferHost3d& t, bool to_host) {
    Resource* const r = resource(t.resource_id);
    if (!r) return kVgpuRespErrResource;
    if (r->blob) return kVgpuRespOkNoData;
    if (t.level > r->last_level) return kVgpuRespErrParameter;
    const uint32_t lw = (r->width >> t.level) ? (r->width >> t.level) : 1u;
    const uint32_t lh = (r->height >> t.level) ? (r->height >> t.level) : 1u;
    const uint32_t base_d = r->depth * r->array_size;
    const uint32_t ld = (r->depth > 1u) ? ((r->depth >> t.level) ? (r->depth >> t.level) : 1u) : (base_d ? base_d : 1u);
    if (t.x > lw || t.width > lw - t.x || t.y > lh || t.height > lh - t.y || t.z > ld || t.depth > ld - t.z) {
        return kVgpuRespErrParameter;
    }
    if (!t.width || !t.height || !t.depth) return kVgpuRespOkNoData;
    const uint32_t bpp = r->is_3d ? r->bpp : 4u;
    const uint64_t host_row_stride = uint64_t{lw} * bpp;
    const uint64_t host_layer_stride = host_row_stride * lh;
    const uint64_t row_bytes = uint64_t{t.width} * bpp;
    const uint64_t guest_stride = t.stride ? uint64_t{t.stride} : host_row_stride;
    const uint64_t guest_layer_stride = t.layer_stride ? uint64_t{t.layer_stride} : (guest_stride * lh);
    if (guest_stride < row_bytes || (t.depth > 1u && guest_layer_stride < guest_stride * t.height)) {
        return kVgpuRespErrParameter;
    }
    // Check 64-bit guest offset arithmetic before looping so t.offset cannot wrap around.
    if (t.height > 1u && guest_stride > (~uint64_t{0} - row_bytes) / (t.height - 1u)) return kVgpuRespErrParameter;
    const uint64_t slice_span = uint64_t{t.height - 1u} * guest_stride + row_bytes;
    if (t.depth > 1u && guest_layer_stride > (~uint64_t{0} - slice_span) / (t.depth - 1u)) return kVgpuRespErrParameter;
    const uint64_t total_span = uint64_t{t.depth - 1u} * guest_layer_stride + slice_span;
    if (t.offset > ~uint64_t{0} - total_span) return kVgpuRespErrParameter;

    if (!r->pixels.empty()) {
        if (t.level != 0u || t.z != 0u || t.depth != 1u) return kVgpuRespOkNoData;
        std::vector<uint32_t> conv_row;
        const bool need_conv = r->format != kVgpuFmtB8G8R8A8Unorm2d;
        if (!to_host && need_conv) conv_row.resize(t.width);
        size_t cur_bi = 0u;
        uint64_t cur_pos = 0u;
        for (uint32_t y = 0u; y < t.height; ++y) {
            uint32_t* const row = &r->pixels[size_t{t.y + y} * r->width + t.x];
            const uint64_t goff = t.offset + uint64_t{y} * guest_stride;
            if (!to_host && need_conv) {
                unconvert_row(conv_row.data(), row, t.width, r->format);
                if (!rw_backing_bytes(*r, goff, reinterpret_cast<uint8_t*>(conv_row.data()), static_cast<size_t>(row_bytes), false, &cur_bi, &cur_pos)) {
                    return kVgpuRespErrUnspec;
                }
            } else {
                if (!rw_backing_bytes(*r, goff, reinterpret_cast<uint8_t*>(row), static_cast<size_t>(row_bytes), to_host, &cur_bi, &cur_pos)) {
                    return kVgpuRespErrUnspec;
                }
                if (to_host && need_conv) convert_row(row, t.width, r->format);
            }
        }
        if (to_host) {
            r->xfer_has = true;
            r->xfer_bands |= dirty_band_bits(t.y, t.y + t.height, r->height);
        }
        return kVgpuRespOkNoData;
    }

    if (r->data3d.empty()) return kVgpuRespOkNoData;
    if (t.level != 0u) return kVgpuRespOkNoData; // mip levels > 0 accepted without overwriting level 0 backing
    size_t cur_bi = 0u;
    uint64_t cur_pos = 0u;
    for (uint32_t z = 0u; z < t.depth; ++z) {
        for (uint32_t y = 0u; y < t.height; ++y) {
            const uint64_t hoff = uint64_t{t.z + z} * host_layer_stride + uint64_t{t.y + y} * host_row_stride + uint64_t{t.x} * bpp;
            if (hoff > r->data3d.size() || row_bytes > r->data3d.size() - hoff) return kVgpuRespErrParameter;
            const uint64_t goff = t.offset + uint64_t{z} * guest_layer_stride + uint64_t{y} * guest_stride;
            if (!rw_backing_bytes(*r, goff, r->data3d.data() + static_cast<size_t>(hoff), static_cast<size_t>(row_bytes), to_host, &cur_bi, &cur_pos)) {
                return kVgpuRespErrUnspec;
            }
        }
    }
    return kVgpuRespOkNoData;
}

uint32_t VirtioGpu::submit_3d(const Chain& chain) {
    VgpuCmdSubmit3d req{};
    if (!chain.get(0, req)) return kVgpuRespErrUnspec;
    Ctx3d* const ctx = context(req.hdr.ctx_id);
    if (!ctx) return kVgpuRespErrContext;
    if ((req.size & 3u) != 0u || req.size > kMaxSubmit3dBytes) return kVgpuRespErrParameter;
    if (chain.readable() < sizeof(VgpuCmdSubmit3d) || req.size > chain.readable() - sizeof(VgpuCmdSubmit3d)) {
        return kVgpuRespErrUnspec;
    }
    if (!req.size) return kVgpuRespOkNoData;
    if (_cmd3d_buf.size() < req.size) _cmd3d_buf.resize(req.size);
    if (chain.read(sizeof(VgpuCmdSubmit3d), _cmd3d_buf.data(), req.size) != req.size) return kVgpuRespErrUnspec;

    ++ctx->submitted_cmds;
    ctx->submitted_bytes += req.size;

    const uint32_t capset = ctx->context_init & kVgpuCtxInitCapsetMask;
    if (capset == kVgpuCapsetVenus && _gpu3d_venus) {
        const bool ok = forward_venus_3d(_cmd3d_buf.data(), req.size);
        if (_gpu3d_trace || (!ok && _gpu3d_log_budget)) {
            if (!ok && _gpu3d_log_budget) --_gpu3d_log_budget;
            fprintf(stderr, "vrtl[vgpu:3d]: submit_3d venus ctx=%u bytes=%u ok=%u\n",
                    ctx->id, req.size, static_cast<unsigned>(ok));
        }
        return ok ? uint32_t{kVgpuRespOkNoData} : uint32_t{kVgpuRespErrUnspec};
    }

    uint32_t packets = 0u;
    if (!validate_virgl_stream(_cmd3d_buf.data(), req.size, packets)) return kVgpuRespErrParameter;
    if (_gpu3d_trace || _gpu3d_log_budget) {
        if (!_gpu3d_trace && _gpu3d_log_budget) --_gpu3d_log_budget;
        fprintf(stderr, "vrtl[vgpu:3d]: submit_3d ctx=%u capset=%u bytes=%u packets=%u attached=%zu (gpu_caps=0x%x)\n",
                ctx->id, capset, req.size, packets, ctx->resources.size(), _gpu3d_caps);
    }
    return kVgpuRespOkNoData;
}

uint32_t VirtioGpu::create_blob(const Chain& chain) {
    constexpr uint32_t kMostEntries = 16384;
    VgpuResourceCreateBlob c{};
    const size_t head = offsetof(VgpuResourceCreateBlob, entry);
    if (chain.read(0, &c, head) != head) return kVgpuRespErrUnspec;
    if (!c.resource_id || resource(c.resource_id)) return kVgpuRespErrResource;
    if (c.blob_mem != kVgpuBlobMemGuest || !c.size || c.size > kMaxPixelBytes) return kVgpuRespErrParameter;
    if (c.nr_entries > kMostEntries) return kVgpuRespErrParameter;
    if (_resources.size() >= kMaxResources || c.nr_entries > kMaxBackingEntries - _backing_entries) return kVgpuRespErrOutOfMemory;
    std::vector<VgpuMemEntry> backing;
    if (c.nr_entries) {
        const size_t bytes = size_t{c.nr_entries} * sizeof(VgpuMemEntry);
        if (chain.readable() < head || bytes > chain.readable() - head) return kVgpuRespErrUnspec;
        backing.resize(c.nr_entries);
        if (chain.read(head, backing.data(), bytes) != bytes) return kVgpuRespErrUnspec;
    }
    Resource& r = _resources[c.resource_id];
    r.blob = true;
    r.blob_mem = c.blob_mem;
    r.blob_flags = c.blob_flags;
    r.blob_size = c.size;
    _backing_entries += backing.size();
    r.backing.swap(backing);
    return kVgpuRespOkNoData;
}

uint32_t VirtioGpu::set_scanout_blob(const Chain& chain) {
    VgpuSetScanoutBlob s{};
    if (!chain.get(0, s)) return kVgpuRespErrUnspec;
    if (s.scanout_id) return kVgpuRespErrScanout;
    if (!s.resource_id) return _scanout = 0, mark_dirty_all(), kVgpuRespOkNoData;
    Resource* const r = resource(s.resource_id);
    if (!r || !r->blob) return kVgpuRespErrResource;
    if (!valid_format(s.format)) return kVgpuRespErrParameter;
    if (!s.width || !s.height || s.width > kMaxSide || s.height > kMaxSide) return kVgpuRespErrParameter;
    if (!s.r.width || !s.r.height || s.r.x > s.width || s.r.width > s.width - s.r.x || s.r.y > s.height || s.r.height > s.height - s.r.y)
        return kVgpuRespErrParameter;
    const uint64_t row_bytes = uint64_t{s.width} * 4u;
    const uint64_t stride = s.strides[0] ? uint64_t{s.strides[0]} : row_bytes;
    if (stride < row_bytes || stride > uint64_t{kMaxSide} * 16u) return kVgpuRespErrParameter;
    const uint64_t span = uint64_t{s.height - 1u} * stride + row_bytes;
    if (s.offsets[0] > r->blob_size || span > r->blob_size - s.offsets[0]) return kVgpuRespErrParameter;
    r->width = s.width;
    r->height = s.height;
    r->format = s.format;
    r->blob_stride = static_cast<uint32_t>(stride);
    r->blob_offset = s.offsets[0];
    _scanout = s.resource_id;
    _view = s.r;
    mark_dirty_all();
    return kVgpuRespOkNoData;
}

uint32_t VirtioGpu::map_blob(const Chain& chain, Chain& answer, size_t& written) {
    VgpuResourceMapBlob m{};
    if (!chain.get(0, m)) return kVgpuRespErrUnspec;
    Resource* const r = resource(m.resource_id);
    if (!r || !r->blob) return kVgpuRespErrResource;
    if (!(r->blob_flags & kVgpuBlobFlagMappable)) return kVgpuRespErrParameter;
    r->mapped = true;
    r->map_offset = m.offset;
    VgpuRespMapInfo resp{};
    resp.map_info = kVgpuMapCacheCached;
    written = sizeof(resp);
    return answer.put(0, resp) ? kVgpuRespOkMapInfo : uint32_t{kVgpuRespErrUnspec};
}

uint32_t VirtioGpu::unmap_blob(const Chain& chain) {
    VgpuResourceUnmapBlob u{};
    if (!chain.get(0, u)) return kVgpuRespErrUnspec;
    Resource* const r = resource(u.resource_id);
    if (!r || !r->blob || !r->mapped) return kVgpuRespErrResource;
    r->mapped = false;
    r->map_offset = 0;
    return kVgpuRespOkNoData;
}

uint32_t VirtioGpu::attach(const Chain& chain) {
    constexpr uint32_t kMostEntries = 16384;
    VgpuResourceAttachBacking a{};
    const size_t head = offsetof(VgpuResourceAttachBacking, entry);
    if (chain.read(0, &a, head) != head) return kVgpuRespErrUnspec;
    Resource* const r = resource(a.resource_id);
    if (!r) return kVgpuRespErrResource;
    if (a.nr_entries > kMostEntries) return kVgpuRespErrParameter;
    const size_t other_entries = _backing_entries >= r->backing.size() ? _backing_entries - r->backing.size() : 0;
    if (a.nr_entries > kMaxBackingEntries - other_entries) return kVgpuRespErrOutOfMemory;
    const size_t bytes = size_t{a.nr_entries} * sizeof(VgpuMemEntry);
    if (chain.readable() < head || bytes > chain.readable() - head) return kVgpuRespErrUnspec;
    std::vector<VgpuMemEntry> next(a.nr_entries);
    if (chain.read(head, next.data(), bytes) != bytes) return kVgpuRespErrUnspec;
    _backing_entries = other_entries + next.size();
    r->backing.swap(next);
    return kVgpuRespOkNoData;
}

// Convert a row (or contiguous pixel block) of guest pixels in `format` in-place to 0xAARRGGBB.
static void convert_row(uint32_t* row, size_t count, uint32_t format) {
    switch (format) {
    case kVgpuFmtB8G8R8A8Unorm2d: return;
    case kVgpuFmtB8G8R8X8Unorm2d: {
        size_t x = 0;
        if ((reinterpret_cast<uintptr_t>(row) & 7u) != 0u && x < count) row[x++] |= 0xFF000000u;
        uint64_t* const row64 = reinterpret_cast<uint64_t*>(row + x);
        const size_t pairs = (count - x) / 2u;
        for (size_t i = 0; i < pairs; ++i) row64[i] |= 0xFF000000FF000000ull;
        x += pairs * 2u;
        if (x < count) row[x] |= 0xFF000000u;
        return;
    }
    case kVgpuFmtA8R8G8B8Unorm2d:
        for (size_t x = 0; x < count; ++x) row[x] = __builtin_bswap32(row[x]);
        return;
    case kVgpuFmtX8R8G8B8Unorm2d:
        for (size_t x = 0; x < count; ++x) row[x] = __builtin_bswap32(row[x]) | 0xFF000000u;
        return;
    case kVgpuFmtR8G8B8A8Unorm2d:
        for (size_t x = 0; x < count; ++x) {
            const uint32_t v = row[x];
            row[x] = (v & 0xFF00FF00u) | (v >> 16 & 0xFFu) | (v & 0xFFu) << 16;
        }
        return;
    case kVgpuFmtR8G8B8X8Unorm2d:
        for (size_t x = 0; x < count; ++x) {
            const uint32_t v = row[x];
            row[x] = (v & 0x0000FF00u) | (v >> 16 & 0xFFu) | (v & 0xFFu) << 16 | 0xFF000000u;
        }
        return;
    case kVgpuFmtA8B8G8R8Unorm2d:
        for (size_t x = 0; x < count; ++x) {
            const uint32_t v = row[x];
            row[x] = v >> 8 | v << 24;
        }
        return;
    default: // X8B8G8R8
        for (size_t x = 0; x < count; ++x) row[x] = row[x] >> 8 | 0xFF000000u;
        return;
    }
}

uint32_t VirtioGpu::transfer(const VgpuTransferToHost2d& t) {
    Resource* const r = resource(t.resource_id);
    if (!r) return kVgpuRespErrResource;
    if (r->blob) return kVgpuRespOkNoData; // guest-backed blobs are read directly on flush/show
    if (r->pixels.empty()) return kVgpuRespErrParameter;
    if (t.r.x > r->width || t.r.width > r->width - t.r.x || t.r.y > r->height || t.r.height > r->height - t.r.y) return kVgpuRespErrParameter;
    if (!t.r.height || !t.r.width) return kVgpuRespOkNoData;
    const uint64_t stride = uint64_t{r->width} * 4u, row_bytes = uint64_t{t.r.width} * 4u, gap = stride - row_bytes;
    size_t bi = 0;
    uint64_t boff = 0;
    auto advance = [&](uint64_t skip) -> bool {
        while (bi < r->backing.size()) {
            const uint64_t rem = r->backing[bi].length - boff;
            if (skip < rem) {
                boff += skip;
                return true;
            }
            skip -= rem;
            boff = 0;
            ++bi;
        }
        return skip == 0u;
    };
    if (!advance(t.offset)) return kVgpuRespErrUnspec;
    const uint32_t fmt = r->format;
    auto copy_bytes = [&](uint8_t* out, size_t left) -> bool {
        while (left) {
            if (bi >= r->backing.size()) return false;
            const VgpuMemEntry& e = r->backing[bi];
            if (e.length == 0u) {
                ++bi;
                continue;
            }
            const size_t avail = static_cast<size_t>(e.length - boff);
            const size_t part = avail < left ? avail : left;
            if (boff > ~uint64_t{0} - e.addr) return false;
            const uint8_t* const from = _vm.at(e.addr + boff, part);
            if (!from) return false;
            memcpy(out, from, part);
            out += part, left -= part, boff += part;
            if (boff == e.length) boff = 0, ++bi;
        }
        return true;
    };
    auto note_xfer = [&]() {
        r->xfer_has = true;
        r->xfer_bands |= dirty_band_bits(t.r.y, t.r.y + t.r.height, r->height);
    };
    // Full-width contiguous fast path: copy all rows in one scatter walk and convert once.
    if (gap == 0u) {
        uint32_t* const dst = &r->pixels[size_t{t.r.y} * r->width];
        const size_t total_pixels = size_t{t.r.width} * t.r.height;
        if (!copy_bytes(reinterpret_cast<uint8_t*>(dst), total_pixels * sizeof(uint32_t))) return kVgpuRespErrUnspec;
        if (fmt != kVgpuFmtB8G8R8A8Unorm2d) convert_row(dst, total_pixels, fmt);
        note_xfer();
        return kVgpuRespOkNoData;
    }
    // Single-backing-extent fast path for sub-rectangle transfers: one _vm.at() for all rows.
    while (bi < r->backing.size() && r->backing[bi].length == 0u) ++bi;
    const uint64_t span = uint64_t{t.r.height - 1u} * stride + row_bytes;
    if (bi < r->backing.size() && span <= r->backing[bi].length - boff && boff <= ~uint64_t{0} - r->backing[bi].addr) {
        const uint8_t* const src_base = _vm.at(r->backing[bi].addr + boff, span);
        if (src_base) {
            for (uint32_t y = 0; y < t.r.height; ++y) {
                uint32_t* const row = &r->pixels[size_t{t.r.y + y} * r->width + t.r.x];
                memcpy(row, src_base + size_t{y} * static_cast<size_t>(stride), static_cast<size_t>(row_bytes));
                if (fmt != kVgpuFmtB8G8R8A8Unorm2d) convert_row(row, t.r.width, fmt);
            }
            note_xfer();
            return kVgpuRespOkNoData;
        }
    }
    for (uint32_t y = 0; y < t.r.height; ++y) {
        uint32_t* const row = &r->pixels[size_t{t.r.y + y} * r->width + t.r.x];
        if (!copy_bytes(reinterpret_cast<uint8_t*>(row), static_cast<size_t>(row_bytes))) return kVgpuRespErrUnspec;
        if (fmt != kVgpuFmtB8G8R8A8Unorm2d) convert_row(row, t.r.width, fmt);
        if (y + 1u < t.r.height && !advance(gap)) return kVgpuRespErrUnspec;
    }
    note_xfer();
    return kVgpuRespOkNoData;
}

const uint8_t* VirtioGpu::contiguous_backing(const Resource& r, uint64_t offset, uint64_t bytes) const {
    if (!bytes) return nullptr;
    size_t bi = 0;
    uint64_t boff = offset;
    while (bi < r.backing.size() && boff >= r.backing[bi].length) {
        boff -= r.backing[bi].length;
        ++bi;
    }
    if (bi >= r.backing.size()) return nullptr;
    const uint8_t* first = nullptr;
    const uint8_t* expected = nullptr;
    uint64_t rem = bytes;
    while (rem && bi < r.backing.size()) {
        const VgpuMemEntry& e = r.backing[bi];
        if (e.length == 0u) {
            ++bi;
            continue;
        }
        const uint64_t avail = e.length - boff;
        const uint64_t part = avail < rem ? avail : rem;
        if (boff > ~uint64_t{0} - e.addr) return nullptr;
        const uint8_t* const ptr = _vm.at(e.addr + boff, part);
        if (!ptr) return nullptr;
        if (!first) first = ptr;
        else if (ptr != expected) return nullptr;
        expected = ptr + part;
        rem -= part;
        boff = 0;
        ++bi;
    }
    return rem == 0u ? first : nullptr;
}

bool VirtioGpu::copy_backing_rows(const Resource& r, uint32_t y0, uint32_t y1, uint32_t* dst, uint32_t dst_stride_px) const {
    if (y0 >= y1) return true;
    const uint64_t stride = r.blob_stride ? uint64_t{r.blob_stride} : uint64_t{r.width} * 4u;
    const uint64_t row_bytes = uint64_t{_view.width} * 4u;
    const uint64_t gap = stride - row_bytes;
    const uint64_t start_off = uint64_t{r.blob_offset} + uint64_t{_view.y + y0} * stride + uint64_t{_view.x} * 4u;
    const uint64_t span = uint64_t{y1 - y0 - 1u} * stride + row_bytes;
    if (const uint8_t* const contig = contiguous_backing(r, start_off, span)) {
        if (gap == 0u && dst_stride_px == _view.width) {
            uint32_t* const out = dst + size_t{y0} * dst_stride_px;
            const size_t total_px = size_t{_view.width} * (y1 - y0);
            memcpy(out, contig, total_px * sizeof(uint32_t));
            if (r.format != kVgpuFmtB8G8R8A8Unorm2d) convert_row(out, total_px, r.format);
            return true;
        }
        for (uint32_t y = y0; y < y1; ++y) {
            uint32_t* const row = dst + size_t{y} * dst_stride_px;
            memcpy(row, contig + size_t{y - y0} * static_cast<size_t>(stride), static_cast<size_t>(row_bytes));
            if (r.format != kVgpuFmtB8G8R8A8Unorm2d) convert_row(row, _view.width, r.format);
        }
        return true;
    }
    size_t bi = 0;
    uint64_t boff = 0;
    auto advance = [&](uint64_t skip) -> bool {
        while (bi < r.backing.size()) {
            const uint64_t rem = r.backing[bi].length - boff;
            if (skip < rem) {
                boff += skip;
                return true;
            }
            skip -= rem;
            boff = 0;
            ++bi;
        }
        return skip == 0u;
    };
    if (!advance(start_off)) return false;
    auto copy_bytes = [&](uint8_t* out, size_t left) -> bool {
        while (left) {
            if (bi >= r.backing.size()) return false;
            const VgpuMemEntry& e = r.backing[bi];
            if (e.length == 0u) {
                ++bi;
                continue;
            }
            const size_t avail = static_cast<size_t>(e.length - boff);
            const size_t part = avail < left ? avail : left;
            if (boff > ~uint64_t{0} - e.addr) return false;
            const uint8_t* const from = _vm.at(e.addr + boff, part);
            if (!from) return false;
            memcpy(out, from, part);
            out += part, left -= part, boff += part;
            if (boff == e.length) boff = 0, ++bi;
        }
        return true;
    };
    for (uint32_t y = y0; y < y1; ++y) {
        uint32_t* const row = dst + size_t{y} * dst_stride_px;
        if (!copy_bytes(reinterpret_cast<uint8_t*>(row), static_cast<size_t>(row_bytes))) return false;
        if (r.format != kVgpuFmtB8G8R8A8Unorm2d) convert_row(row, _view.width, r.format);
        if (y + 1u < y1 && !advance(gap)) return false;
    }
    return true;
}

uint32_t VirtioGpu::set_scanout(const VgpuSetScanout& s) {
    if (s.scanout_id) return kVgpuRespErrScanout;
    if (!s.resource_id) return _scanout = 0, mark_dirty_all(), kVgpuRespOkNoData;
    const Resource* const r = resource(s.resource_id);
    if (!r) return kVgpuRespErrResource;
    if (!r->blob && r->pixels.empty()) return kVgpuRespErrParameter;
    if (!s.r.width || !s.r.height || s.r.x > r->width || s.r.width > r->width - s.r.x || s.r.y > r->height || s.r.height > r->height - s.r.y) return kVgpuRespErrParameter;
    _scanout = s.resource_id, _view = s.r;
    mark_dirty_all();
    return kVgpuRespOkNoData;
}

void VirtioGpu::cursor(const Chain& chain) {
    VgpuUpdateCursor c{};
    if (!chain.get(0, c) || c.pos.scanout_id) return;
    if (c.hdr.type != kVgpuCmdUpdateCursor && c.hdr.type != kVgpuCmdMoveCursor) return;
    if (_last_cur_shown && _last_cur_y0 < _last_cur_y1) mark_dirty(_last_cur_y0, _last_cur_y1);
    _cursor.x = c.pos.x, _cursor.y = c.pos.y;
    if (c.hdr.type == kVgpuCmdUpdateCursor) {
        const Resource* const r = resource(c.resource_id);
        _cursor.shown = r && !r->blob && r->width == kVgpuCursorSize && r->height == kVgpuCursorSize &&
                        r->pixels.size() >= size_t{kVgpuCursorSize} * kVgpuCursorSize;
        if (_cursor.shown) _cursor.pixels = r->pixels, _cursor.hot_x = c.hot_x, _cursor.hot_y = c.hot_y;
    }
    if (_cursor.shown) {
        const int64_t top = static_cast<int64_t>(_cursor.y) - static_cast<int64_t>(_cursor.hot_y);
        const int64_t bot = top + static_cast<int64_t>(kVgpuCursorSize);
        const uint32_t cy0 = top <= 0 ? 0u : (top < _view.height ? static_cast<uint32_t>(top) : _view.height);
        const uint32_t cy1 = bot <= 0 ? 0u : (bot < _view.height ? static_cast<uint32_t>(bot) : _view.height);
        if (cy0 < cy1) mark_dirty(cy0, cy1);
    }
}

// --- The window ---

void VirtioGpu::show() {
    _dirty = false;
    bool full = _dirty_all;
    uint32_t y0 = full ? 0u : _dirty_y0, y1 = full ? _view.height : _dirty_y1;
    uint64_t bands = full ? ~0ull : _dirty_bands;
    _dirty_all = false, _dirty_y0 = ~0u, _dirty_y1 = 0, _dirty_bands = 0ull;
    Resource* const r = resource(_scanout);
    if (!r || (!r->blob && r->pixels.empty())) {
        if (_window.shown()) _window.hide();
        _last_cur_shown = false, _last_cur_y0 = _last_cur_y1 = 0;
        return;
    }
    if (y1 > _view.height) y1 = _view.height;
    if (y0 >= y1 || (!full && !bands)) return;
    _last_cur_shown = _cursor.shown;
    if (_cursor.shown) {
        const int64_t top = static_cast<int64_t>(_cursor.y) - static_cast<int64_t>(_cursor.hot_y);
        const int64_t bot = top + static_cast<int64_t>(kVgpuCursorSize);
        _last_cur_y0 = top <= 0 ? 0u : (top < _view.height ? static_cast<uint32_t>(top) : _view.height);
        _last_cur_y1 = bot <= 0 ? 0u : (bot < _view.height ? static_cast<uint32_t>(bot) : _view.height);
    } else {
        _last_cur_y0 = _last_cur_y1 = 0;
    }

    // Standard 2D fast path: when full-resource scanout has no cursor overlay, hand Resource::pixels
    // directly to Window::show() with dirty_bands (eliminates intermediate _picture copy!).
    const size_t view_pixels = size_t{_view.width} * _view.height;
    if (!r->blob && !_cursor.shown && _view.x == 0 && _view.y == 0 && _view.width == r->width && _view.height == r->height &&
        r->pixels.size() == view_pixels) {
        _picture.width = _view.width, _picture.height = _view.height, _picture.sx = _picture.sy = 1;
        _picture_stale = true;
        Picture direct{};
        direct.width = _view.width, direct.height = _view.height, direct.sx = direct.sy = 1;
        direct.pixels.swap(r->pixels);
        (void)_window.show(direct, false, y0, y1, full ? ~0ull : bands);
        direct.pixels.swap(r->pixels);
        return;
    }

    Picture& p = _picture;
    const bool resized = p.width != _view.width || p.height != _view.height || p.pixels.size() != view_pixels || _picture_stale;
    _picture_stale = false;
    p.width = _view.width, p.height = _view.height, p.sx = p.sy = 1;
    if (resized) p.pixels.resize(view_pixels), full = true, y0 = 0, y1 = p.height, bands = ~0ull;

    auto copy_rows = [&](uint32_t ry0, uint32_t ry1) {
        if (ry0 >= ry1) return;
        if (r->blob) {
            (void)copy_backing_rows(*r, ry0, ry1, p.pixels.data(), p.width);
            return;
        }
        if (_view.x == 0 && p.width == r->width) {
            memcpy(&p.pixels[size_t{ry0} * p.width], &r->pixels[size_t{_view.y + ry0} * r->width], size_t{p.width} * (ry1 - ry0) * sizeof(uint32_t));
        } else {
            for (uint32_t y = ry0; y < ry1; ++y)
                memcpy(&p.pixels[size_t{y} * p.width], &r->pixels[size_t{_view.y + y} * r->width + _view.x], size_t{p.width} * sizeof(uint32_t));
        }
    };

    if (full || bands == ~0ull) {
        copy_rows(0u, p.height);
    } else {
        const uint32_t band_h = (p.height + 63u) >> 6;
        for (uint64_t rem = bands; rem;) {
            const uint32_t b0 = static_cast<uint32_t>(__builtin_ctzll(rem));
            const uint64_t shifted = rem >> b0;
            const uint32_t run = (shifted == ~0ull) ? (64u - b0) : static_cast<uint32_t>(__builtin_ctzll(~shifted));
            rem &= (b0 + run >= 64u) ? 0ull : ~(((uint64_t{1} << run) - 1u) << b0);
            const uint32_t by0 = b0 * band_h;
            if (by0 >= p.height) break;
            const uint32_t by1 = (b0 + run) * band_h < p.height ? (b0 + run) * band_h : p.height;
            copy_rows(by0, by1);
        }
    }

    // Composite only cursor rows intersecting dirty bands; rows outside keep their already-composited pixels.
    for (uint32_t y = 0; _cursor.shown && y < kVgpuCursorSize; ++y) {
        const int64_t at_y = static_cast<int64_t>(_cursor.y) - static_cast<int64_t>(_cursor.hot_y) + static_cast<int64_t>(y);
        if (at_y < static_cast<int64_t>(y0) || at_y >= static_cast<int64_t>(y1)) continue;
        if (!full && bands != ~0ull) {
            const uint32_t band_h = (p.height + 63u) >> 6;
            const uint32_t b = static_cast<uint32_t>(at_y) / (band_h ? band_h : 1u);
            if (b < 64u && !((bands >> b) & 1ull)) continue;
        }
        for (uint32_t x = 0; x < kVgpuCursorSize; ++x) {
            const int64_t at_x = static_cast<int64_t>(_cursor.x) - static_cast<int64_t>(_cursor.hot_x) + static_cast<int64_t>(x);
            if (at_x < 0 || at_x >= static_cast<int64_t>(p.width)) continue;
            const uint32_t c = _cursor.pixels[size_t{y} * kVgpuCursorSize + x], alpha = c >> 24;
            if (!alpha) continue;
            uint32_t& to = p.pixels[size_t{static_cast<uint32_t>(at_y)} * p.width + static_cast<uint32_t>(at_x)];
            if (alpha == 255u) {
                to = c & 0xFFFFFFu;
                continue;
            }
            const uint32_t inv = 255u - alpha;
            const uint32_t rb = ((((c & 0x00FF00FFu) * alpha + (to & 0x00FF00FFu) * inv + 0x00800080u) >> 8) & 0x00FF00FFu);
            const uint32_t g = ((((c & 0x0000FF00u) * alpha + (to & 0x0000FF00u) * inv + 0x00008000u) >> 8) & 0x0000FF00u);
            to = rb | g;
        }
    }
    (void)_window.show(p, true, y0, y1, full ? ~0ull : bands);
}

void VirtioGpu::events() {
    constexpr uint16_t kInputRelWheel = 8;
    constexpr uint16_t kKeyVolDown = 114, kKeyVolUp = 115, kKeyBack = 158, kKeyHome = 172, kKeyAppSelect = 580;
    auto scale_xy = [this](int32_t x, int32_t y, uint32_t& ox, uint32_t& oy) {
        const uint32_t w = _picture.width ? _picture.width : _disp_w, h = _picture.height ? _picture.height : _disp_h;
        const uint32_t cx = x < 0 ? 0u : static_cast<uint32_t>(x) >= w ? w - 1u : static_cast<uint32_t>(x);
        const uint32_t cy = y < 0 ? 0u : static_cast<uint32_t>(y) >= h ? h - 1u : static_cast<uint32_t>(y);
        ox = w > 1u ? cx * 32767u / (w - 1u) : 0u;
        oy = h > 1u ? cy * 32767u / (h - 1u) : 0u;
    };
    _window.events([this, &scale_xy](const abi::WmEvent& e) {
        if (e.type == Window::kEvWheel) {
            if (_input && e.a) _input->send(kInputRel, kInputRelWheel, static_cast<uint32_t>(e.a));
            return;
        }
        switch (static_cast<abi::WmEvType>(e.type)) {
        case abi::WmEvType::kClose:
            if (_machine) _machine->stop(Machine::Stop::kQuit);
            else if (_board) _board->stop(Stop::kQuit);
            break;
        case abi::WmEvType::kKey:
            if (_input && e.a > 0) {
                uint16_t code = static_cast<uint16_t>(e.a);
                if (_android_keys) {
                    if (code == 1u) code = kKeyBack;          // Esc -> Android Back
                    else if (code == 60u) code = kKeyAppSelect; // F2 -> Recents
                    else if (code == 61u) code = kKeyVolDown;   // F3 -> Volume-
                    else if (code == 62u) code = kKeyVolUp;     // F4 -> Volume+
                    else if (code == 125u || code == 126u) code = kKeyHome; // Super -> Home
                }
                _input->send(kInputKey, code, e.b ? 1 : 0);
            }
            break;
        case abi::WmEvType::kPointerMove: {
            const int32_t now[2] = {e.a, e.b};
            uint32_t tx = 0, ty = 0;
            scale_xy(now[0], now[1], tx, ty);
            if (_touch) {
                if (_touch_active) _touch->send_touch_move(0u, tx, ty);
            } else if (_input) {
                _input->send_abs(tx, ty);
            }
            _pointer[0] = now[0], _pointer[1] = now[1];
            break;
        }
        case abi::WmEvType::kResize: {
            if (e.a >= 64 && e.b >= 64 && static_cast<uint32_t>(e.a) <= kMaxSide && static_cast<uint32_t>(e.b) <= kMaxSide) {
                bool changed = false;
                {
                    Guard guard(_mutex);
                    if (static_cast<uint32_t>(e.a) != _disp_w || static_cast<uint32_t>(e.b) != _disp_h) {
                        _disp_w = static_cast<uint32_t>(e.a), _disp_h = static_cast<uint32_t>(e.b);
                        __atomic_or_fetch(&_config.events_read, 1u, __ATOMIC_RELEASE); // VIRTIO_GPU_EVENT_DISPLAY
                        changed = true;
                    }
                }
                if (changed) config_changed();
            }
            break;
        }
        case abi::WmEvType::kPointerBtn:
            if (_touch && e.a == 0) {
                const int32_t px = _pointer[0] >= 0 ? _pointer[0] : e.c;
                const int32_t py = _pointer[1] >= 0 ? _pointer[1] : e.d;
                uint32_t tx = 0, ty = 0;
                scale_xy(px, py, tx, ty);
                if (e.b) {
                    _touch_active = true;
                    _touch_id = (_touch_id + 1) & 0xFFFF;
                    _touch->send_touch_down(0u, _touch_id, tx, ty);
                } else if (_touch_active) {
                    _touch_active = false;
                    _touch->send_touch_up(0u);
                }
            } else if (_android_keys && _input && e.a == 1) {
                // Right-click -> Android Back button
                _input->send(kInputKey, kKeyBack, e.b ? 1 : 0);
            } else if (_input && e.a >= 0 && e.a < 3) {
                _input->send(kInputKey, static_cast<uint16_t>(kInputButtonLeft + e.a), e.b ? 1 : 0);
            }
            break;
        default: break;
        }
    });
}

} // namespace vrtl
