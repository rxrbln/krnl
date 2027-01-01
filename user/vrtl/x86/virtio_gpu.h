// vrtl: VirtIO GPU (2D, RESOURCE_BLOB, and opt-in 3D context / SUBMIT_3D plumbing)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "board.h"
#include "hw/virtio_gpu.h"
#include "virtio_input.h"
#include "window.h"

#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vrtl {

class Machine;

// One screen. A thread carries out the requests and shows what the guest has flushed, up to 60 times a second.
class VirtioGpu : public VirtioDevice {
public:
    VirtioGpu(Vm& vm, const char* title, uint32_t width = kWidth, uint32_t height = kHeight, const char* gpu3d_mode = nullptr);
    ~VirtioGpu() override;
    static bool possible(Vm& vm) { return Window::possible(vm.ring()); }
    // Where the events of the window go: the machine ends when the window is closed.
    void connect(Machine& machine, VirtioInput& input) { _machine = &machine, _input = &input; }
    void connect(Board& board, VirtioInput& input) { _board = &board, _input = &input; }
    void connect_touch(VirtioInput& touch) { _touch = &touch; }
    void set_android_keys(bool on) { _android_keys = on; }

private:
    static constexpr uint32_t kWidth = 1024, kHeight = 768, kMaxSide = 8192;
    static constexpr size_t kMaxResources = 256, kMaxPixelBytes = 128u << 20, kMaxBackingEntries = 65536u;
    static constexpr size_t kMaxContexts = 64, kMaxSubmit3dBytes = 4u << 20;
    static constexpr uint64_t kFrameNs = 1'000'000'000 / 60;

    struct Resource {
        uint32_t format = 0, width = 0, height = 0;
        std::vector<uint32_t> pixels{}; // 0xAARRGGBB (unused for BLOB_MEM_GUEST zero-copy resources)
        std::vector<uint8_t> data3d{};  // raw 3D buffer/texture backing store when not 2D-displayable
        std::vector<hw::VgpuMemEntry> backing{};
        bool blob = false, mapped = false, xfer_has = false, is_3d = false;
        uint32_t blob_mem = 0, blob_flags = 0, blob_stride = 0, blob_offset = 0;
        uint64_t blob_size = 0, map_offset = 0, xfer_bands = 0;
        // VirtIO-GPU 3D resource metadata (VIRTIO_GPU_CMD_RESOURCE_CREATE_3D)
        uint32_t target = 0, bind = 0, depth = 1, array_size = 1;
        uint32_t last_level = 0, nr_samples = 0, flags3d = 0, bpp = 4;
    };
    struct Ctx3d {
        uint32_t id = 0;
        uint32_t context_init = 0;
        std::string name{};
        std::unordered_set<uint32_t> resources{};
        uint64_t submitted_cmds = 0;
        uint64_t submitted_bytes = 0;
    };
    struct CapsetDesc {
        uint32_t id = 0, max_version = 0, max_size = 0;
        std::vector<uint8_t> data{};
    };
    struct Cursor {
        bool shown = false;
        uint32_t x = 0, y = 0, hot_x = 0, hot_y = 0;
        std::vector<uint32_t> pixels{}; // kVgpuCursorSize squared
    };

    void start() override { (void)_thread.start<VirtioGpu, &VirtioGpu::work>(*this); }
    void notify(uint32_t /*queue*/) override { _work.signal(); }
    uint32_t* doorbell_word() override { return _work.word(); }
    void reset() override;
    const uint8_t* config(size_t& size) const override { return size = sizeof(_config), reinterpret_cast<const uint8_t*>(&_config); }
    void config_write(uint32_t at, uint32_t size, uint32_t v) override;

    void init_3d_caps(const char* mode_override);
    bool ensure_gpu3d_shm(uint32_t min_bytes);
    void release_gpu3d_shm();
    bool forward_venus_3d(const uint8_t* payload, uint32_t size);

    void work();
    bool take(uint32_t queue, Chain& chain);
    void give(uint32_t queue, const Chain& chain, size_t written);
    uint32_t control(const Chain& chain, Chain& answer, size_t& written);
    uint32_t create(const hw::VgpuResourceCreate2d& c);
    uint32_t create_3d(const hw::VgpuResourceCreate3d& c);
    uint32_t create_blob(const Chain& chain);
    uint32_t attach(const Chain& chain);
    uint32_t transfer(const hw::VgpuTransferToHost2d& t);
    uint32_t transfer_3d(const hw::VgpuTransferHost3d& t, bool to_host);
    uint32_t set_scanout(const hw::VgpuSetScanout& s);
    uint32_t set_scanout_blob(const Chain& chain);
    uint32_t map_blob(const Chain& chain, Chain& answer, size_t& written);
    uint32_t unmap_blob(const Chain& chain);
    uint32_t get_capset_info(const Chain& chain, Chain& answer, size_t& written);
    uint32_t get_capset(const Chain& chain, Chain& answer, size_t& written);
    uint32_t ctx_create(const Chain& chain);
    uint32_t ctx_destroy(const Chain& chain);
    uint32_t ctx_attach_resource(const Chain& chain);
    uint32_t ctx_detach_resource(const Chain& chain);
    uint32_t submit_3d(const Chain& chain);
    void cursor(const Chain& chain);
    Resource* resource(uint32_t id);
    Ctx3d* context(uint32_t id);
    const uint8_t* contiguous_backing(const Resource& r, uint64_t offset, uint64_t bytes) const;
    bool copy_backing_rows(const Resource& r, uint32_t y0, uint32_t y1, uint32_t* dst, uint32_t dst_stride_px) const;
    bool rw_backing_bytes(const Resource& r, uint64_t offset, uint8_t* buf, size_t bytes, bool from_guest, size_t* cursor_bi = nullptr, uint64_t* cursor_pos = nullptr) const;
    void mark_dirty(uint32_t y0, uint32_t y1);
    void mark_dirty_bands(uint32_t y0, uint32_t y1, uint64_t bands);
    void mark_dirty_all() { _dirty = true, _dirty_all = true, _dirty_bands = ~0ull; }
    void show();
    void events();

    hw::VgpuConfig _config{0, 0, 1, 0};
    uint32_t _disp_w = kWidth, _disp_h = kHeight;
    abi::IoRing _ring; // of the thread
    Thread _thread;
    Event _work;
    Mutex _mutex; // while the thread works
    Window _window;
    usr::Drm2d _gpu3d_drm;
    Machine* _machine = nullptr;
    Board* _board = nullptr;
    VirtioInput* _input = nullptr;
    VirtioInput* _touch = nullptr;
    bool _android_keys = false, _touch_active = false;
    int32_t _touch_id = 0;
    std::unordered_map<uint32_t, Resource> _resources;
    std::unordered_map<uint32_t, Ctx3d> _contexts;
    std::vector<CapsetDesc> _capsets;
    std::vector<uint8_t> _cmd3d_buf;
    size_t _pixel_bytes = 0, _backing_entries = 0;
    uint32_t _scanout = 0; // the resource it shows, 0: none
    hw::VgpuRect _view{};
    Cursor _cursor;
    Picture _picture;
    bool _picture_stale = false;
    bool _dirty = false, _dirty_all = true;
    uint32_t _dirty_y0 = ~0u, _dirty_y1 = 0;
    uint64_t _dirty_bands = ~0ull;
    uint32_t _last_cur_y0 = 0, _last_cur_y1 = 0;
    bool _last_cur_shown = false;
    uint64_t _next_frame = 0;
    int32_t _pointer[2] = {-1, -1}; // where it was in the window
    bool _stopping = false;
    uint32_t _gpu3d_caps = 0;
    uint32_t _gpu3d_shm = 0, _gpu3d_shm_bytes = 0, _gpu3d_log_budget = 8;
    uint8_t* _gpu3d_shm_ptr = nullptr;
    bool _gpu3d_enabled = false, _gpu3d_venus = false, _gpu3d_trace = false;
};

} // namespace vrtl
