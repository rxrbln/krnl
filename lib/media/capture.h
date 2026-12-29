// System-wide audio, video, and screen capture interfaces, backends, and RGBA->YUV420p conversion
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "media/image.h"
#include "media/types.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#if defined(__linux__) && __STDC_HOSTED__
#include <cerrno>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace media {

// ============================================================================
// 1. Device Discovery & Capture Configuration
// ============================================================================

enum class CaptureKind : uint8_t {
    VideoCamera,
    AudioMic,
    Screen,
};

struct CaptureDeviceInfo {
    std::string id;
    std::string label;
    std::string group_id;
    CaptureKind kind = CaptureKind::VideoCamera;
    uint32_t    default_width = 0;
    uint32_t    default_height = 0;
    uint32_t    default_fps = 0;
    uint32_t    sample_rate = 0;
    uint32_t    channels = 0;
};

struct VideoCaptureConfig {
    uint32_t    width = 640;
    uint32_t    height = 480;
    uint32_t    fps = 30;
    std::string device_id;
};

struct AudioCaptureConfig {
    uint32_t    sample_rate = 48000;
    uint32_t    channels = 1;
    uint32_t    frame_samples = 960;
    std::string device_id;
};

namespace detail {

constexpr uint32_t kMaxCaptureDim = 16384u;

inline uint8_t clamp_range_u8(int32_t v, int32_t lo, int32_t hi) {
    return static_cast<uint8_t>(v < lo ? lo : (v > hi ? hi : v));
}

inline size_t next_pow2(size_t v) {
    if (v <= 1u) return 1u;
    --v;
    v |= v >> 1;
    v |= v >> 2;
    v |= v >> 4;
    v |= v >> 8;
    v |= v >> 16;
    if constexpr (sizeof(size_t) >= 8) {
        v |= v >> 32;
    }
    return v + 1u;
}

#if defined(__linux__) && __STDC_HOSTED__

inline int v4l2_xioctl(int fd, unsigned long req, void* arg) {
    int r = -1;
    do {
        r = ::ioctl(fd, req, arg);
    } while (r == -1 && errno == EINTR);
    return r;
}

inline std::string v4l2_cstr(const uint8_t* s, size_t max_len) {
    size_t n = 0;
    while (n < max_len && s[n] != 0) ++n;
    return std::string(reinterpret_cast<const char*>(s), n);
}

inline uint32_t v4l2_effective_caps(const struct v4l2_capability& cap) {
    return (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
}

inline bool is_supported_v4l2_pixfmt(uint32_t pf) {
    return pf == V4L2_PIX_FMT_YUYV ||
           pf == V4L2_PIX_FMT_RGB24 ||
           pf == V4L2_PIX_FMT_NV12 ||
           pf == V4L2_PIX_FMT_MJPEG;
}

#endif // defined(__linux__) && __STDC_HOSTED__

} // namespace detail

inline std::vector<CaptureDeviceInfo> enumerate_capture_devices() {
    std::vector<CaptureDeviceInfo> devices;

#if defined(__linux__) && __STDC_HOSTED__
    // Scan Linux V4L2 video capture devices /dev/video0..15.
    for (uint32_t i = 0; i < 16u; ++i) {
        std::string path = "/dev/video" + std::to_string(i);
        int fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0 && (errno == EACCES || errno == EROFS)) {
            fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        }
        if (fd < 0) continue;

        struct v4l2_capability cap{};
        if (detail::v4l2_xioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
            const uint32_t caps = detail::v4l2_effective_caps(cap);
            if ((caps & V4L2_CAP_VIDEO_CAPTURE) != 0u) {
                CaptureDeviceInfo info{};
                info.id = path;
                info.label = detail::v4l2_cstr(cap.card, sizeof(cap.card));
                if (info.label.empty()) info.label = path;
                info.group_id = detail::v4l2_cstr(cap.bus_info, sizeof(cap.bus_info));
                if (info.group_id.empty()) info.group_id = path;
                info.kind = CaptureKind::VideoCamera;
                info.default_width = 640;
                info.default_height = 480;
                info.default_fps = 30;

                struct v4l2_format fmt{};
                fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                if (detail::v4l2_xioctl(fd, VIDIOC_G_FMT, &fmt) == 0) {
                    if (fmt.fmt.pix.width > 0 && fmt.fmt.pix.width <= detail::kMaxCaptureDim &&
                        fmt.fmt.pix.height > 0 && fmt.fmt.pix.height <= detail::kMaxCaptureDim) {
                        info.default_width = fmt.fmt.pix.width;
                        info.default_height = fmt.fmt.pix.height;
                    }
                }
                devices.push_back(std::move(info));
            }
        }
        ::close(fd);
    }

    // Check OSS (/dev/dsp) and ALSA (/dev/snd) audio capture nodes.
    struct stat st{};
    if (::stat("/dev/dsp", &st) == 0) {
        CaptureDeviceInfo dsp{};
        dsp.id = "/dev/dsp";
        dsp.label = "OSS Audio Input (/dev/dsp)";
        dsp.group_id = "oss-audio";
        dsp.kind = CaptureKind::AudioMic;
        dsp.sample_rate = 48000;
        dsp.channels = 1;
        devices.push_back(std::move(dsp));
    }

    if (::stat("/dev/snd", &st) == 0 && S_ISDIR(st.st_mode)) {
        bool found_alsa_capture = false;
        for (uint32_t card = 0; card < 4u; ++card) {
            for (uint32_t dev = 0; dev < 2u; ++dev) {
                std::string node = "/dev/snd/pcmC" + std::to_string(card) + "D" + std::to_string(dev) + "c";
                if (::stat(node.c_str(), &st) == 0) {
                    CaptureDeviceInfo alsa{};
                    alsa.id = node;
                    alsa.label = "ALSA Audio Input (Card " + std::to_string(card) + ", Dev " + std::to_string(dev) + ")";
                    alsa.group_id = "alsa-card-" + std::to_string(card);
                    alsa.kind = CaptureKind::AudioMic;
                    alsa.sample_rate = 48000;
                    alsa.channels = 1;
                    devices.push_back(std::move(alsa));
                    found_alsa_capture = true;
                }
            }
        }
        if (!found_alsa_capture) {
            CaptureDeviceInfo alsa{};
            alsa.id = "/dev/snd";
            alsa.label = "ALSA Audio Input (/dev/snd)";
            alsa.group_id = "alsa-audio";
            alsa.kind = CaptureKind::AudioMic;
            alsa.sample_rate = 48000;
            alsa.channels = 1;
            devices.push_back(std::move(alsa));
        }
    }
#endif // defined(__linux__) && __STDC_HOSTED__

    // Always register deterministic virtual/synthetic camera, microphone, and screen devices.
    {
        CaptureDeviceInfo cam{};
        cam.id = "synthetic:video0";
        cam.label = "Virtual Camera (SMPTE)";
        cam.group_id = "synthetic-video";
        cam.kind = CaptureKind::VideoCamera;
        cam.default_width = 640;
        cam.default_height = 480;
        cam.default_fps = 30;
        devices.push_back(std::move(cam));
    }
    {
        CaptureDeviceInfo mic{};
        mic.id = "synthetic:audio0";
        mic.label = "Virtual Microphone";
        mic.group_id = "synthetic-audio";
        mic.kind = CaptureKind::AudioMic;
        mic.sample_rate = 48000;
        mic.channels = 1;
        devices.push_back(std::move(mic));
    }
    {
        CaptureDeviceInfo scr{};
        scr.id = "screen:0";
        scr.label = "Primary Display";
        scr.group_id = "screen-capture";
        scr.kind = CaptureKind::Screen;
        scr.default_width = 1280;
        scr.default_height = 720;
        scr.default_fps = 30;
        devices.push_back(std::move(scr));
    }

    return devices;
}

// ============================================================================
// 2. Pixel Scaling & RGBA8 -> YUV420p Conversion Helpers
// ============================================================================

// Bilinear rescaler for byte-order RGBA8 buffers (endian-independent, integer fixed-point).
inline void scale_rgba_bilinear(const uint8_t* src, uint32_t src_w, uint32_t src_h, uint32_t src_stride,
                                uint8_t* dst, uint32_t dst_w, uint32_t dst_h, uint32_t dst_stride = 0) {
    if (!src || !dst || src_w == 0 || src_h == 0 || dst_w == 0 || dst_h == 0) return;
    if (src_w > detail::kMaxCaptureDim || src_h > detail::kMaxCaptureDim ||
        dst_w > detail::kMaxCaptureDim || dst_h > detail::kMaxCaptureDim) {
        return;
    }

    const uint32_t s_stride = src_stride ? src_stride : (src_w * 4u);
    const uint32_t d_stride = dst_stride ? dst_stride : (dst_w * 4u);
    if (s_stride < src_w * 4u || d_stride < dst_w * 4u) return;

    if (src_w == dst_w && src_h == dst_h) {
        const size_t row_bytes = static_cast<size_t>(dst_w) * 4u;
        for (uint32_t y = 0; y < dst_h; ++y) {
            std::memcpy(dst + static_cast<size_t>(y) * d_stride,
                        src + static_cast<size_t>(y) * s_stride,
                        row_bytes);
        }
        return;
    }

    std::vector<uint32_t> x0_lut(dst_w);
    std::vector<uint32_t> x1_lut(dst_w);
    std::vector<uint32_t> fx_lut(dst_w);
    const int64_t max_sx = static_cast<int64_t>(src_w - 1u) * 256LL;
    const int64_t max_sy = static_cast<int64_t>(src_h - 1u) * 256LL;

    for (uint32_t dx = 0; dx < dst_w; ++dx) {
        if (src_w == 1u || dst_w == 1u) {
            x0_lut[dx] = 0u;
            x1_lut[dx] = 0u;
            fx_lut[dx] = 0u;
        } else {
            const int64_t num = static_cast<int64_t>(2u * dx + 1u) * static_cast<int64_t>(src_w) -
                                static_cast<int64_t>(dst_w);
            int64_t fp = (num * 256LL) / (2LL * static_cast<int64_t>(dst_w));
            if (fp < 0) fp = 0;
            if (fp > max_sx) fp = max_sx;
            const uint32_t x0 = static_cast<uint32_t>(static_cast<uint64_t>(fp) >> 8);
            x0_lut[dx] = x0;
            x1_lut[dx] = std::min(x0 + 1u, src_w - 1u);
            fx_lut[dx] = static_cast<uint32_t>(fp & 255LL);
        }
    }

    for (uint32_t dy = 0; dy < dst_h; ++dy) {
        uint32_t y0 = 0u;
        uint32_t y1 = 0u;
        uint32_t fy = 0u;
        if (src_h > 1u && dst_h > 1u) {
            const int64_t num = static_cast<int64_t>(2u * dy + 1u) * static_cast<int64_t>(src_h) -
                                static_cast<int64_t>(dst_h);
            int64_t fp = (num * 256LL) / (2LL * static_cast<int64_t>(dst_h));
            if (fp < 0) fp = 0;
            if (fp > max_sy) fp = max_sy;
            y0 = static_cast<uint32_t>(static_cast<uint64_t>(fp) >> 8);
            y1 = std::min(y0 + 1u, src_h - 1u);
            fy = static_cast<uint32_t>(fp & 255LL);
        }

        const uint32_t inv_fy = 256u - fy;
        const uint8_t* row0 = src + static_cast<size_t>(y0) * s_stride;
        const uint8_t* row1 = src + static_cast<size_t>(y1) * s_stride;
        uint8_t* dst_row = dst + static_cast<size_t>(dy) * d_stride;

        for (uint32_t dx = 0; dx < dst_w; ++dx) {
            const uint32_t fx = fx_lut[dx];
            const uint32_t inv_fx = 256u - fx;
            const uint32_t w00 = inv_fx * inv_fy;
            const uint32_t w10 = fx * inv_fy;
            const uint32_t w01 = inv_fx * fy;
            const uint32_t w11 = fx * fy;

            const uint8_t* p00 = row0 + static_cast<size_t>(x0_lut[dx]) * 4u;
            const uint8_t* p10 = row0 + static_cast<size_t>(x1_lut[dx]) * 4u;
            const uint8_t* p01 = row1 + static_cast<size_t>(x0_lut[dx]) * 4u;
            const uint8_t* p11 = row1 + static_cast<size_t>(x1_lut[dx]) * 4u;
            uint8_t* d = dst_row + static_cast<size_t>(dx) * 4u;

            for (int c = 0; c < 4; ++c) {
                const uint32_t acc = static_cast<uint32_t>(p00[c]) * w00 +
                                     static_cast<uint32_t>(p10[c]) * w10 +
                                     static_cast<uint32_t>(p01[c]) * w01 +
                                     static_cast<uint32_t>(p11[c]) * w11;
                d[c] = static_cast<uint8_t>((acc + 32768u) >> 16);
            }
        }
    }
}

// Convert byte-order RGBA8 to planar YUV420p (BT.709 studio, BT.601 studio, or FullRangeBt601).
// Studio range: Y in [16..235], U/V in [16..240]. Full range: Y/U/V in [0..255].
inline void rgba_to_yuv420p(const uint8_t* rgba, uint32_t w, uint32_t h,
                            uint8_t* y, uint32_t y_stride,
                            uint8_t* u, uint8_t* v, uint32_t c_stride,
                            ColorSpace cs = ColorSpace::Bt709) {
    if (!rgba || !y || !u || !v || w == 0 || h == 0) return;

    const uint32_t cw = (w + 1u) >> 1;
    const uint32_t ch = (h + 1u) >> 1;
    if (y_stride == 0) y_stride = w;
    if (c_stride == 0) c_stride = cw;

    int32_t yr = 47, yg = 157, yb = 16;
    int32_t ur = -26, ug = -86, ub = 112;
    int32_t vr = 112, vg = -102, vb = -10;
    int32_t y_off = 16, y_lo = 16, y_hi = 235;
    int32_t c_lo = 16, c_hi = 240;

    if (cs == ColorSpace::Bt601) {
        yr = 66;  yg = 129; yb = 25;
        ur = -38; ug = -74; ub = 112;
        vr = 112; vg = -94; vb = -18;
    } else if (cs == ColorSpace::FullRangeBt601) {
        yr = 77;  yg = 150;  yb = 29;
        ur = -43; ug = -85;  ub = 128;
        vr = 128; vg = -107; vb = -21;
        y_off = 0; y_lo = 0; y_hi = 255;
        c_lo = 0; c_hi = 255;
    }

    const size_t rgba_stride = static_cast<size_t>(w) * 4u;

    // Luma plane (full resolution)
    for (uint32_t py = 0; py < h; ++py) {
        const uint8_t* src_row = rgba + static_cast<size_t>(py) * rgba_stride;
        uint8_t* dst_y = y + static_cast<size_t>(py) * y_stride;
        for (uint32_t px = 0; px < w; ++px) {
            const uint8_t* p = src_row + static_cast<size_t>(px) * 4u;
            const int32_t r = static_cast<int32_t>(p[0]);
            const int32_t g = static_cast<int32_t>(p[1]);
            const int32_t b = static_cast<int32_t>(p[2]);
            const int32_t luma = ((yr * r + yg * g + yb * b + 128) >> 8) + y_off;
            dst_y[px] = detail::clamp_range_u8(luma, y_lo, y_hi);
        }
    }

    // Chroma planes (2x2 box-averaged subsampling)
    for (uint32_t cy = 0; cy < ch; ++cy) {
        const uint32_t y0 = cy * 2u;
        const uint32_t y1 = std::min(y0 + 1u, h - 1u);
        const uint8_t* row0 = rgba + static_cast<size_t>(y0) * rgba_stride;
        const uint8_t* row1 = rgba + static_cast<size_t>(y1) * rgba_stride;
        uint8_t* dst_u = u + static_cast<size_t>(cy) * c_stride;
        uint8_t* dst_v = v + static_cast<size_t>(cy) * c_stride;

        for (uint32_t cx = 0; cx < cw; ++cx) {
            const uint32_t x0 = cx * 2u;
            const uint32_t x1 = std::min(x0 + 1u, w - 1u);
            const uint8_t* p00 = row0 + static_cast<size_t>(x0) * 4u;
            const uint8_t* p10 = row0 + static_cast<size_t>(x1) * 4u;
            const uint8_t* p01 = row1 + static_cast<size_t>(x0) * 4u;
            const uint8_t* p11 = row1 + static_cast<size_t>(x1) * 4u;

            const int32_t r = (static_cast<int32_t>(p00[0]) + p10[0] + p01[0] + p11[0] + 2) >> 2;
            const int32_t g = (static_cast<int32_t>(p00[1]) + p10[1] + p01[1] + p11[1] + 2) >> 2;
            const int32_t b = (static_cast<int32_t>(p00[2]) + p10[2] + p01[2] + p11[2] + 2) >> 2;

            const int32_t cb = ((ur * r + ug * g + ub * b + 128) >> 8) + 128;
            const int32_t cr = ((vr * r + vg * g + vb * b + 128) >> 8) + 128;
            dst_u[cx] = detail::clamp_range_u8(cb, c_lo, c_hi);
            dst_v[cx] = detail::clamp_range_u8(cr, c_lo, c_hi);
        }
    }
}

// ============================================================================
// 3. Video Capture Interface & Backends
// ============================================================================

class VideoCapture {
public:
    virtual ~VideoCapture() = default;
    virtual bool open(const VideoCaptureConfig& cfg) = 0;
    virtual void close() = 0;
    virtual bool is_open() const = 0;
    virtual bool capture_frame(VideoFrame& out) = 0;
    virtual VideoCaptureConfig config() const = 0;
};

#if defined(__linux__) && __STDC_HOSTED__

// Linux V4L2 MMAP camera capture backend (YUYV, RGB24, NV12, MJPEG -> RGBA8).
class V4l2VideoCapture final : public VideoCapture {
public:
    V4l2VideoCapture() = default;
    V4l2VideoCapture(const V4l2VideoCapture&) = delete;
    V4l2VideoCapture& operator=(const V4l2VideoCapture&) = delete;

    ~V4l2VideoCapture() override { close(); }

    void set_poll_timeout_ms(int timeout_ms) { poll_timeout_ms_ = timeout_ms < 0 ? 0 : timeout_ms; }

    bool open(const VideoCaptureConfig& cfg) override {
        close();

        std::string dev_path;
        if (cfg.device_id.rfind("/dev/video", 0) == 0) {
            dev_path = cfg.device_id;
        } else if (cfg.device_id.empty()) {
            dev_path = find_first_v4l2_device();
            if (dev_path.empty()) return false;
        } else {
            return false;
        }

        const uint32_t req_w = cfg.width ? cfg.width : 640u;
        const uint32_t req_h = cfg.height ? cfg.height : 480u;
        const uint32_t req_fps = cfg.fps ? cfg.fps : 30u;
        if (req_w > detail::kMaxCaptureDim || req_h > detail::kMaxCaptureDim) return false;

        fd_ = ::open(dev_path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0) return false;

        struct v4l2_capability cap{};
        if (detail::v4l2_xioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) {
            close();
            return false;
        }
        const uint32_t caps = detail::v4l2_effective_caps(cap);
        if ((caps & V4L2_CAP_VIDEO_CAPTURE) == 0u || (caps & V4L2_CAP_STREAMING) == 0u) {
            close();
            return false;
        }

        static constexpr uint32_t kFormats[4] = {
            V4L2_PIX_FMT_YUYV,
            V4L2_PIX_FMT_RGB24,
            V4L2_PIX_FMT_NV12,
            V4L2_PIX_FMT_MJPEG,
        };

        bool fmt_ok = false;
        struct v4l2_format fmt{};
        for (uint32_t pf : kFormats) {
            fmt = {};
            fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            fmt.fmt.pix.width = req_w;
            fmt.fmt.pix.height = req_h;
            fmt.fmt.pix.pixelformat = pf;
            fmt.fmt.pix.field = V4L2_FIELD_ANY;
            if (detail::v4l2_xioctl(fd_, VIDIOC_S_FMT, &fmt) == 0 &&
                detail::is_supported_v4l2_pixfmt(fmt.fmt.pix.pixelformat) &&
                fmt.fmt.pix.width > 0 && fmt.fmt.pix.width <= detail::kMaxCaptureDim &&
                fmt.fmt.pix.height > 0 && fmt.fmt.pix.height <= detail::kMaxCaptureDim) {
                fmt_ok = true;
                break;
            }
        }
        if (!fmt_ok) {
            close();
            return false;
        }

        pix_fmt_ = fmt.fmt.pix.pixelformat;
        bytes_per_line_ = fmt.fmt.pix.bytesperline;
        if (fmt.fmt.pix.colorspace == V4L2_COLORSPACE_REC709) {
            color_space_ = ColorSpace::Bt709;
        } else if (fmt.fmt.pix.colorspace == V4L2_COLORSPACE_JPEG) {
            color_space_ = ColorSpace::FullRangeBt601;
        } else {
            color_space_ = ColorSpace::Bt601;
        }

        // Best-effort frame rate configuration.
        struct v4l2_streamparm parm{};
        parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        parm.parm.capture.timeperframe.numerator = 1u;
        parm.parm.capture.timeperframe.denominator = req_fps;
        uint32_t negotiated_fps = req_fps;
        if (detail::v4l2_xioctl(fd_, VIDIOC_S_PARM, &parm) == 0) {
            const uint32_t num = parm.parm.capture.timeperframe.numerator;
            const uint32_t den = parm.parm.capture.timeperframe.denominator;
            if (num > 0 && den > 0) {
                negotiated_fps = std::max<uint32_t>(1u, den / num);
            }
        }

        struct v4l2_requestbuffers req{};
        req.count = 4u;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        if (detail::v4l2_xioctl(fd_, VIDIOC_REQBUFS, &req) < 0 || req.count == 0u) {
            close();
            return false;
        }

        buffers_.reserve(req.count);
        for (uint32_t i = 0; i < req.count; ++i) {
            struct v4l2_buffer buf{};
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = i;
            if (detail::v4l2_xioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0) {
                close();
                return false;
            }
            void* mapped = ::mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED,
                                  fd_, static_cast<off_t>(buf.m.offset));
            if (mapped == MAP_FAILED) {
                close();
                return false;
            }
            buffers_.push_back(MmapBuffer{mapped, buf.length});
        }

        for (uint32_t i = 0; i < static_cast<uint32_t>(buffers_.size()); ++i) {
            struct v4l2_buffer buf{};
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = i;
            if (detail::v4l2_xioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
                close();
                return false;
            }
        }

        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (detail::v4l2_xioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
            close();
            return false;
        }

        streaming_ = true;
        frame_index_ = 0;
        cfg_.width = fmt.fmt.pix.width;
        cfg_.height = fmt.fmt.pix.height;
        cfg_.fps = negotiated_fps;
        cfg_.device_id = std::move(dev_path);
        return true;
    }

    void close() override {
        if (fd_ >= 0) {
            if (streaming_) {
                enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                detail::v4l2_xioctl(fd_, VIDIOC_STREAMOFF, &type);
                streaming_ = false;
            }
            for (const auto& b : buffers_) {
                if (b.data && b.length > 0) {
                    ::munmap(b.data, b.length);
                }
            }
            buffers_.clear();

            struct v4l2_requestbuffers req{};
            req.count = 0u;
            req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            req.memory = V4L2_MEMORY_MMAP;
            detail::v4l2_xioctl(fd_, VIDIOC_REQBUFS, &req);

            ::close(fd_);
            fd_ = -1;
        }
        pix_fmt_ = 0;
        bytes_per_line_ = 0;
        frame_index_ = 0;
    }

    bool is_open() const override { return fd_ >= 0 && streaming_; }

    bool capture_frame(VideoFrame& out) override {
        if (!is_open()) return false;

        struct pollfd pfd{};
        pfd.fd = fd_;
        pfd.events = POLLIN;
        int pr = -1;
        do {
            pr = ::poll(&pfd, 1, poll_timeout_ms_);
        } while (pr == -1 && errno == EINTR);
        if (pr <= 0 || (pfd.revents & POLLIN) == 0) return false;

        struct v4l2_buffer buf{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        if (detail::v4l2_xioctl(fd_, VIDIOC_DQBUF, &buf) < 0) return false;

        bool ok = false;
        if (buf.index < buffers_.size()) {
            const auto& slot = buffers_[buf.index];
            const uint8_t* src = static_cast<const uint8_t*>(slot.data);
            const size_t nbytes = std::min<size_t>(buf.bytesused, slot.length);
            ok = convert_buffer(src, nbytes, out);
            if (ok) {
                const int64_t dur = static_cast<int64_t>(1000000ULL / (cfg_.fps ? cfg_.fps : 30u));
                if (buf.timestamp.tv_sec != 0 || buf.timestamp.tv_usec != 0) {
                    out.pts_us = static_cast<int64_t>(buf.timestamp.tv_sec) * 1000000LL +
                                 static_cast<int64_t>(buf.timestamp.tv_usec);
                } else {
                    out.pts_us = static_cast<int64_t>(frame_index_) * dur;
                }
                out.duration_us = dur;
                ++frame_index_;
            }
        }

        // Always re-queue the buffer back to V4L2.
        struct v4l2_buffer qbuf{};
        qbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        qbuf.memory = V4L2_MEMORY_MMAP;
        qbuf.index = buf.index;
        detail::v4l2_xioctl(fd_, VIDIOC_QBUF, &qbuf);

        return ok;
    }

    VideoCaptureConfig config() const override { return cfg_; }

private:
    struct MmapBuffer {
        void*  data = nullptr;
        size_t length = 0;
    };

    static std::string find_first_v4l2_device() {
        for (uint32_t i = 0; i < 16u; ++i) {
            std::string path = "/dev/video" + std::to_string(i);
            int fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
            if (fd < 0) continue;
            struct v4l2_capability cap{};
            bool ok = false;
            if (detail::v4l2_xioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
                const uint32_t caps = detail::v4l2_effective_caps(cap);
                ok = (caps & V4L2_CAP_VIDEO_CAPTURE) != 0u &&
                     (caps & V4L2_CAP_STREAMING) != 0u;
            }
            ::close(fd);
            if (ok) return path;
        }
        return {};
    }

    bool convert_buffer(const uint8_t* src, size_t nbytes, VideoFrame& out) const {
        if (!src || nbytes == 0) return false;
        const uint32_t w = cfg_.width;
        const uint32_t h = cfg_.height;

        if (pix_fmt_ == V4L2_PIX_FMT_MJPEG) {
            ImageFrame img;
            if (!decode_image(src, nbytes, img) || !img.valid() || img.format != PixelFormat::Rgba8) {
                return false;
            }
            out.width = img.width;
            out.height = img.height;
            out.format = PixelFormat::Rgba8;
            out.rgba = std::move(img.pixels);
            return true;
        }

        out.width = w;
        out.height = h;
        out.format = PixelFormat::Rgba8;
        out.rgba.resize(static_cast<size_t>(w) * h * 4u);

        if (pix_fmt_ == V4L2_PIX_FMT_YUYV) {
            const uint32_t stride = bytes_per_line_ >= w * 2u ? bytes_per_line_ : (w * 2u);
            if (nbytes < static_cast<size_t>(stride) * h) return false;
            yuy2_to_rgba(src, stride, w, h, color_space_, out.rgba.data());
            return true;
        }

        if (pix_fmt_ == V4L2_PIX_FMT_NV12) {
            const uint32_t y_stride = bytes_per_line_ >= w ? bytes_per_line_ : w;
            const size_t y_bytes = static_cast<size_t>(y_stride) * h;
            const size_t uv_rows = (h + 1u) >> 1;
            if (nbytes < y_bytes + static_cast<size_t>(y_stride) * uv_rows) return false;
            nv12_to_rgba(src, y_stride, src + y_bytes, y_stride, w, h, color_space_, out.rgba.data());
            return true;
        }

        if (pix_fmt_ == V4L2_PIX_FMT_RGB24) {
            const uint32_t stride = bytes_per_line_ >= w * 3u ? bytes_per_line_ : (w * 3u);
            if (nbytes < static_cast<size_t>(stride) * h) return false;
            for (uint32_t y = 0; y < h; ++y) {
                const uint8_t* s = src + static_cast<size_t>(y) * stride;
                uint8_t* d = out.rgba.data() + static_cast<size_t>(y) * w * 4u;
                for (uint32_t x = 0; x < w; ++x) {
                    d[x * 4u + 0u] = s[x * 3u + 0u];
                    d[x * 4u + 1u] = s[x * 3u + 1u];
                    d[x * 4u + 2u] = s[x * 3u + 2u];
                    d[x * 4u + 3u] = 255u;
                }
            }
            return true;
        }

        return false;
    }

    int                     fd_ = -1;
    bool                    streaming_ = false;
    int                     poll_timeout_ms_ = 50;
    uint32_t                pix_fmt_ = 0;
    uint32_t                bytes_per_line_ = 0;
    ColorSpace              color_space_ = ColorSpace::Bt601;
    uint64_t                frame_index_ = 0;
    VideoCaptureConfig      cfg_{};
    std::vector<MmapBuffer> buffers_;
};

#endif // defined(__linux__) && __STDC_HOSTED__

// Deterministic animated SMPTE color bars + moving scan marker generator (zero external deps).
class SyntheticVideoCapture final : public VideoCapture {
public:
    bool open(const VideoCaptureConfig& cfg) override {
        const uint32_t w = cfg.width ? cfg.width : 640u;
        const uint32_t h = cfg.height ? cfg.height : 480u;
        const uint32_t fps = cfg.fps ? cfg.fps : 30u;
        if (w > detail::kMaxCaptureDim || h > detail::kMaxCaptureDim) return false;

        cfg_ = cfg;
        cfg_.width = w;
        cfg_.height = h;
        cfg_.fps = fps;
        if (cfg_.device_id.empty()) cfg_.device_id = "synthetic:video0";
        frame_index_ = 0;
        open_ = true;
        return true;
    }

    void close() override { open_ = false; }
    bool is_open() const override { return open_; }
    VideoCaptureConfig config() const override { return cfg_; }

    bool capture_frame(VideoFrame& out) override {
        if (!open_) return false;

        const uint32_t w = cfg_.width;
        const uint32_t h = cfg_.height;
        out.width = w;
        out.height = h;
        out.format = PixelFormat::Rgba8;
        out.pts_us = static_cast<int64_t>((frame_index_ * 1000000ULL) / cfg_.fps);
        out.duration_us = static_cast<int64_t>(1000000ULL / cfg_.fps);
        out.rgba.resize(static_cast<size_t>(w) * h * 4u);

        // 75% SMPTE EG 1-1990 primary bars: White, Yellow, Cyan, Green, Magenta, Red, Blue
        static constexpr uint8_t kMainBars[7][3] = {
            {191, 191, 191},
            {191, 191,   0},
            {  0, 191, 191},
            {  0, 191,   0},
            {191,   0, 191},
            {191,   0,   0},
            {  0,   0, 191},
        };
        // Reverse castellations: Blue, Black, Magenta, Black, Cyan, Black, White
        static constexpr uint8_t kCastBars[7][3] = {
            {  0,   0, 191},
            { 16,  16,  16},
            {191,   0, 191},
            { 16,  16,  16},
            {  0, 191, 191},
            { 16,  16,  16},
            {191, 191, 191},
        };
        // Lower PLUGE / reference strip
        static constexpr uint8_t kBottomBars[6][3] = {
            {  0,  33,  76}, // -I
            {255, 255, 255}, // 100% White
            { 50,   0, 106}, // +Q
            { 16,  16,  16}, // Superblack/Black
            { 29,  29,  29}, // +4 IRE PLUGE
            { 16,  16,  16}, // Black
        };

        const uint32_t y_main_end = (h * 2u) / 3u;
        const uint32_t y_cast_end = (h * 3u) / 4u;

        // Animated horizontal sweep marker and vertical ticker line.
        const uint32_t marker_w = std::max<uint32_t>(4u, w / 64u);
        const uint32_t step_px = std::max<uint32_t>(2u, w / 120u);
        const uint32_t marker_x = static_cast<uint32_t>((frame_index_ * step_px) % w);
        const uint32_t scan_y = static_cast<uint32_t>((frame_index_ * 3u) % h);

        for (uint32_t y = 0; y < h; ++y) {
            uint8_t* row = out.rgba.data() + static_cast<size_t>(y) * w * 4u;
            const bool is_scan_row = (y == scan_y || y + 1u == scan_y);

            for (uint32_t x = 0; x < w; ++x) {
                uint8_t r = 0, g = 0, b = 0;
                if (y < y_main_end) {
                    const uint32_t idx = std::min<uint32_t>((x * 7u) / w, 6u);
                    r = kMainBars[idx][0];
                    g = kMainBars[idx][1];
                    b = kMainBars[idx][2];
                } else if (y < y_cast_end) {
                    const uint32_t idx = std::min<uint32_t>((x * 7u) / w, 6u);
                    r = kCastBars[idx][0];
                    g = kCastBars[idx][1];
                    b = kCastBars[idx][2];
                } else {
                    const uint32_t idx = std::min<uint32_t>((x * 6u) / w, 5u);
                    r = kBottomBars[idx][0];
                    g = kBottomBars[idx][1];
                    b = kBottomBars[idx][2];
                }

                // Vertical moving scan marker (wrapping cleanly across right edge).
                const uint32_t dist = (x >= marker_x) ? (x - marker_x) : (w - marker_x + x);
                if (dist < marker_w) {
                    r = 255u;
                    g = 255u;
                    b = 255u;
                } else if (is_scan_row && ((x >> 3) & 1u) == 0u) {
                    r = static_cast<uint8_t>(255u - r);
                    g = static_cast<uint8_t>(255u - g);
                    b = static_cast<uint8_t>(255u - b);
                }

                uint8_t* p = row + static_cast<size_t>(x) * 4u;
                p[0] = r;
                p[1] = g;
                p[2] = b;
                p[3] = 255u;
            }
        }

        ++frame_index_;
        return true;
    }

private:
    VideoCaptureConfig cfg_{};
    uint64_t           frame_index_ = 0;
    bool               open_ = false;
};

// View into a caller-owned byte-order RGBA8 framebuffer for ScreenCaptureSource.
struct FramebufferView {
    const uint8_t* rgba = nullptr;
    uint32_t       width = 0;
    uint32_t       height = 0;
    uint32_t       stride = 0;       // Row stride in bytes (0 = width * 4)
    int64_t        pts_us = kNoPts;  // Optional timestamp (kNoPts => auto monotonic)

    bool valid() const {
        if (!rgba || width == 0 || height == 0 ||
            width > detail::kMaxCaptureDim || height > detail::kMaxCaptureDim) {
            return false;
        }
        return stride == 0 || stride >= width * 4u;
    }
    uint32_t row_bytes() const { return stride ? stride : width * 4u; }
};

// Screen/viewport capture from a caller-provided RGBA8 framebuffer callback with bilinear scaling.
class ScreenCaptureSource final : public VideoCapture {
public:
    using FrameCallback = std::function<bool(FramebufferView& out)>;
    using RawFrameCallback = bool (*)(FramebufferView& out, void* user);

    ScreenCaptureSource() = default;
    explicit ScreenCaptureSource(FrameCallback cb) : callback_(std::move(cb)) {}
    ScreenCaptureSource(RawFrameCallback fn, void* user) : raw_cb_(fn), raw_user_(user) {}

    void set_callback(FrameCallback cb) {
        callback_ = std::move(cb);
        raw_cb_ = nullptr;
        raw_user_ = nullptr;
    }

    void set_callback(RawFrameCallback fn, void* user) {
        callback_ = nullptr;
        raw_cb_ = fn;
        raw_user_ = user;
    }

    bool open(const VideoCaptureConfig& cfg) override {
        if (cfg.width > detail::kMaxCaptureDim || cfg.height > detail::kMaxCaptureDim) return false;
        cfg_ = cfg;
        if (cfg_.fps == 0) cfg_.fps = 30u;
        if (cfg_.device_id.empty()) cfg_.device_id = "screen:0";
        frame_index_ = 0;
        open_ = true;
        return true;
    }

    void close() override { open_ = false; }
    bool is_open() const override { return open_; }
    VideoCaptureConfig config() const override { return cfg_; }

    bool capture_frame(VideoFrame& out) override {
        if (!open_) return false;

        FramebufferView fb{};
        bool got = false;
        if (raw_cb_) {
            got = raw_cb_(fb, raw_user_);
        } else if (callback_) {
            got = callback_(fb);
        }
        if (!got || !fb.valid()) return false;

        const uint32_t dst_w = cfg_.width ? cfg_.width : fb.width;
        const uint32_t dst_h = cfg_.height ? cfg_.height : fb.height;
        if (dst_w == 0 || dst_h == 0 ||
            dst_w > detail::kMaxCaptureDim || dst_h > detail::kMaxCaptureDim) {
            return false;
        }

        out.width = dst_w;
        out.height = dst_h;
        out.format = PixelFormat::Rgba8;
        out.duration_us = static_cast<int64_t>(1000000ULL / cfg_.fps);
        out.pts_us = (fb.pts_us != kNoPts)
                         ? fb.pts_us
                         : static_cast<int64_t>((frame_index_ * 1000000ULL) / cfg_.fps);
        out.rgba.resize(static_cast<size_t>(dst_w) * dst_h * 4u);

        scale_rgba_bilinear(fb.rgba, fb.width, fb.height, fb.row_bytes(),
                            out.rgba.data(), dst_w, dst_h, dst_w * 4u);

        ++frame_index_;
        return true;
    }

private:
    FrameCallback      callback_;
    RawFrameCallback   raw_cb_ = nullptr;
    void*              raw_user_ = nullptr;
    VideoCaptureConfig cfg_{};
    uint64_t           frame_index_ = 0;
    bool               open_ = false;
};

// Factory: prefers V4L2 when /dev/video* is requested or an available camera opens cleanly;
// otherwise falls back cleanly to SyntheticVideoCapture.
inline std::unique_ptr<VideoCapture> create_video_capture(const VideoCaptureConfig& cfg) {
#if defined(__linux__) && __STDC_HOSTED__
    const bool try_v4l2 = cfg.device_id.empty() || (cfg.device_id.rfind("/dev/video", 0) == 0);
    if (try_v4l2) {
        auto v4l2 = std::make_unique<V4l2VideoCapture>();
        if (v4l2->open(cfg)) {
            return v4l2;
        }
    }
#endif
    auto syn = std::make_unique<SyntheticVideoCapture>();
    if (!syn->open(cfg)) return nullptr;
    return syn;
}

// ============================================================================
// 4. Audio Capture Interface & Backends
// ============================================================================

class AudioCapture {
public:
    virtual ~AudioCapture() = default;
    virtual bool open(const AudioCaptureConfig& cfg) = 0;
    virtual void close() = 0;
    virtual bool is_open() const = 0;
    virtual bool capture_frame(AudioFrame& out) = 0;
    virtual AudioCaptureConfig config() const = 0;
};

// Phase-continuous synthetic sine/silence float32 PCM generator.
class SyntheticAudioCapture final : public AudioCapture {
public:
    void set_frequency(double hz) { freq_hz_ = hz > 0.0 ? hz : 0.0; }
    double frequency() const { return freq_hz_; }

    void set_gain(float gain) { gain_ = std::clamp(gain, 0.0f, 1.0f); }
    float gain() const { return gain_; }

    void set_muted(bool muted) { muted_ = muted; }
    bool is_muted() const { return muted_; }

    bool open(const AudioCaptureConfig& cfg) override {
        const uint32_t rate = cfg.sample_rate ? cfg.sample_rate : 48000u;
        const uint32_t ch = cfg.channels ? cfg.channels : 1u;
        const uint32_t frames = cfg.frame_samples ? cfg.frame_samples : 960u;
        if (rate > 384000u || ch > 32u || frames > 65536u) return false;

        cfg_ = cfg;
        cfg_.sample_rate = rate;
        cfg_.channels = ch;
        cfg_.frame_samples = frames;
        if (cfg_.device_id.empty()) cfg_.device_id = "synthetic:audio0";

        phase_ = 0.0;
        total_frames_ = 0;
        open_ = true;
        return true;
    }

    void close() override { open_ = false; }
    bool is_open() const override { return open_; }
    AudioCaptureConfig config() const override { return cfg_; }

    bool capture_frame(AudioFrame& out) override {
        if (!open_) return false;

        const uint32_t frames = cfg_.frame_samples;
        const uint32_t ch = cfg_.channels;
        out.sample_rate = cfg_.sample_rate;
        out.channels = ch;
        out.frames = frames;
        out.pts_us = static_cast<int64_t>((total_frames_ * 1000000ULL) / cfg_.sample_rate);
        out.samples.resize(static_cast<size_t>(frames) * ch);

        constexpr double kTwoPi = 6.283185307179586476925286766559;
        const double step = kTwoPi * freq_hz_ / static_cast<double>(cfg_.sample_rate);

        if (muted_ || gain_ <= 0.0f || freq_hz_ <= 0.0) {
            std::fill(out.samples.begin(), out.samples.end(), 0.0f);
            phase_ = std::fmod(phase_ + step * static_cast<double>(frames), kTwoPi);
        } else {
            for (uint32_t i = 0; i < frames; ++i) {
                const float sample = static_cast<float>(std::sin(phase_)) * gain_;
                float* dst = out.samples.data() + static_cast<size_t>(i) * ch;
                for (uint32_t c = 0; c < ch; ++c) {
                    dst[c] = sample;
                }
                phase_ += step;
                if (phase_ >= kTwoPi) {
                    phase_ = std::fmod(phase_, kTwoPi);
                }
            }
        }

        total_frames_ += frames;
        return true;
    }

private:
    AudioCaptureConfig cfg_{};
    double             freq_hz_ = 440.0;
    double             phase_ = 0.0;
    float              gain_ = 0.25f;
    bool               muted_ = false;
    uint64_t           total_frames_ = 0;
    bool               open_ = false;
};

// Lock-free single-producer single-consumer (SPSC) float32 PCM ring buffer audio capture.
class RingBufferAudioCapture final : public AudioCapture {
public:
    explicit RingBufferAudioCapture(size_t min_capacity_frames = 16384u)
        : min_capacity_frames_(min_capacity_frames) {}

    void set_pad_underrun(bool pad) { pad_underrun_ = pad; }
    bool pad_underrun() const { return pad_underrun_; }

    bool open(const AudioCaptureConfig& cfg) override {
        const uint32_t rate = cfg.sample_rate ? cfg.sample_rate : 48000u;
        const uint32_t ch = cfg.channels ? cfg.channels : 1u;
        const uint32_t frames = cfg.frame_samples ? cfg.frame_samples : 960u;
        if (rate > 384000u || ch > 32u || frames > 65536u) return false;

        cfg_ = cfg;
        cfg_.sample_rate = rate;
        cfg_.channels = ch;
        cfg_.frame_samples = frames;
        if (cfg_.device_id.empty()) cfg_.device_id = "ring:audio0";

        const size_t min_samples = std::max<size_t>(
            std::max<size_t>(min_capacity_frames_, static_cast<size_t>(frames) * 16u) * ch,
            4096u);
        const size_t cap = detail::next_pow2(min_samples);
        buf_.assign(cap, 0.0f);
        mask_ = cap - 1u;

        write_pos_.store(0u, std::memory_order_relaxed);
        read_pos_.store(0u, std::memory_order_relaxed);
        dropped_samples_.store(0u, std::memory_order_relaxed);
        total_frames_ = 0;
        open_ = true;
        return true;
    }

    void close() override {
        open_ = false;
        buf_.clear();
        mask_ = 0;
        write_pos_.store(0u, std::memory_order_relaxed);
        read_pos_.store(0u, std::memory_order_relaxed);
    }

    bool is_open() const override { return open_; }
    AudioCaptureConfig config() const override { return cfg_; }

    size_t capacity_samples() const { return buf_.size(); }

    size_t available_samples() const {
        if (!open_) return 0;
        const size_t w = write_pos_.load(std::memory_order_acquire);
        const size_t r = read_pos_.load(std::memory_order_relaxed);
        return w - r;
    }

    size_t available_frames() const {
        return (open_ && cfg_.channels > 0) ? (available_samples() / cfg_.channels) : 0u;
    }

    uint64_t dropped_samples() const {
        return dropped_samples_.load(std::memory_order_relaxed);
    }

    // Consumer-side flush of buffered samples.
    void clear() {
        if (!open_) return;
        const size_t w = write_pos_.load(std::memory_order_acquire);
        read_pos_.store(w, std::memory_order_release);
    }

    // Producer-side push of interleaved float32 samples; returns number of samples written.
    size_t push_samples(const float* interleaved, size_t sample_count) {
        if (!open_ || !interleaved || sample_count == 0) return 0;

        const size_t cap = buf_.size();
        const size_t w = write_pos_.load(std::memory_order_relaxed);
        const size_t r = read_pos_.load(std::memory_order_acquire);
        const size_t used = w - r;
        const size_t free_space = (used < cap) ? (cap - used) : 0u;
        const size_t to_write = std::min(sample_count, free_space);

        if (to_write < sample_count) {
            dropped_samples_.fetch_add(sample_count - to_write, std::memory_order_relaxed);
        }
        if (to_write == 0) return 0;

        const size_t idx = w & mask_;
        const size_t first = std::min(to_write, cap - idx);
        std::memcpy(buf_.data() + idx, interleaved, first * sizeof(float));
        const size_t second = to_write - first;
        if (second > 0) {
            std::memcpy(buf_.data(), interleaved + first, second * sizeof(float));
        }

        write_pos_.store(w + to_write, std::memory_order_release);
        return to_write;
    }

    // Producer-side push of interleaved frames (frame_count * channels floats); returns frames written.
    uint32_t push_frames(const float* interleaved, uint32_t frame_count) {
        if (!open_ || cfg_.channels == 0) return 0;
        const size_t written = push_samples(interleaved, static_cast<size_t>(frame_count) * cfg_.channels);
        return static_cast<uint32_t>(written / cfg_.channels);
    }

    // Producer-side endian-safe push of little-endian signed 16-bit PCM bytes.
    size_t push_s16le_bytes(const uint8_t* pcm_bytes, size_t sample_count) {
        if (!open_ || !pcm_bytes || sample_count == 0) return 0;

        const size_t cap = buf_.size();
        const size_t w = write_pos_.load(std::memory_order_relaxed);
        const size_t r = read_pos_.load(std::memory_order_acquire);
        const size_t used = w - r;
        const size_t free_space = (used < cap) ? (cap - used) : 0u;
        const size_t to_write = std::min(sample_count, free_space);

        if (to_write < sample_count) {
            dropped_samples_.fetch_add(sample_count - to_write, std::memory_order_relaxed);
        }
        if (to_write == 0) return 0;

        for (size_t i = 0; i < to_write; ++i) {
            const int16_t s = static_cast<int16_t>(abi::rd_le16(pcm_bytes + i * 2u));
            buf_[(w + i) & mask_] = static_cast<float>(s) / 32768.0f;
        }

        write_pos_.store(w + to_write, std::memory_order_release);
        return to_write;
    }

    // Consumer-side capture of one AudioFrame.
    bool capture_frame(AudioFrame& out) override {
        if (!open_) return false;

        const size_t need = static_cast<size_t>(cfg_.frame_samples) * cfg_.channels;
        const size_t r = read_pos_.load(std::memory_order_relaxed);
        const size_t w = write_pos_.load(std::memory_order_acquire);
        const size_t avail = w - r;
        if (avail < need && !pad_underrun_) return false;

        const size_t to_read = std::min(avail, need);
        const size_t cap = buf_.size();

        out.sample_rate = cfg_.sample_rate;
        out.channels = cfg_.channels;
        out.frames = cfg_.frame_samples;
        out.pts_us = static_cast<int64_t>((total_frames_ * 1000000ULL) / cfg_.sample_rate);
        out.samples.resize(need);

        if (to_read > 0) {
            const size_t idx = r & mask_;
            const size_t first = std::min(to_read, cap - idx);
            std::memcpy(out.samples.data(), buf_.data() + idx, first * sizeof(float));
            const size_t second = to_read - first;
            if (second > 0) {
                std::memcpy(out.samples.data() + first, buf_.data(), second * sizeof(float));
            }
            read_pos_.store(r + to_read, std::memory_order_release);
        }
        if (to_read < need) {
            std::fill(out.samples.begin() + static_cast<std::ptrdiff_t>(to_read), out.samples.end(), 0.0f);
        }

        total_frames_ += cfg_.frame_samples;
        return true;
    }

private:
    AudioCaptureConfig cfg_{};
    size_t             min_capacity_frames_ = 16384u;
    std::vector<float> buf_;
    size_t             mask_ = 0;
    alignas(64) std::atomic<size_t>   write_pos_{0};
    alignas(64) std::atomic<size_t>   read_pos_{0};
    std::atomic<uint64_t>             dropped_samples_{0};
    uint64_t           total_frames_ = 0;
    bool               pad_underrun_ = false;
    bool               open_ = false;
};

// Factory: creates a RingBufferAudioCapture when "ring" / "ring:*" is requested,
// otherwise falls back cleanly to SyntheticAudioCapture.
inline std::unique_ptr<AudioCapture> create_audio_capture(const AudioCaptureConfig& cfg) {
    if (cfg.device_id == "ring" || cfg.device_id.rfind("ring:", 0) == 0) {
        auto ring = std::make_unique<RingBufferAudioCapture>();
        if (!ring->open(cfg)) return nullptr;
        return ring;
    }
    auto syn = std::make_unique<SyntheticAudioCapture>();
    if (!syn->open(cfg)) return nullptr;
    return syn;
}

} // namespace media
