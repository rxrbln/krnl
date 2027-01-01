// Freestanding USB Video Class (UVC 1.0/1.1/1.5) userspace camera service (/dev/video/0/{ctl,info,frame,ppm})
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"
#include "abi/ring.h"
#include "abi/usb.h"
#include "common/klog.h"
#include "common/mem.h"
#include "common/ring_client.h"
#include "common/shm_map.h"
#include "common/vec.h"
#include "core/usb.h"
#include "core/usb_client.h"
#include "usr/usr.h"

namespace {

// USB Video Class constants (UVC 1.1 / 1.5)
constexpr uint8_t kClassVideo             = 0x0Eu;
constexpr uint8_t kSubClassVideoControl   = 0x01u;
constexpr uint8_t kSubClassVideoStreaming = 0x02u;

constexpr uint8_t kVcHeader               = 0x01u;
constexpr uint8_t kVsInputHeader          = 0x01u;
constexpr uint8_t kVsFormatUncompressed   = 0x04u;
constexpr uint8_t kVsFrameUncompressed    = 0x05u;
constexpr uint8_t kVsFormatMjpeg          = 0x06u;
constexpr uint8_t kVsFrameMjpeg           = 0x07u;

constexpr uint8_t  kUvcSetCur             = 0x01u;
constexpr uint8_t  kUvcGetCur             = 0x81u;
constexpr uint16_t kVsProbeControl        = 0x0100u;
constexpr uint16_t kVsCommitControl       = 0x0200u;

constexpr uint8_t kUvcHdrFid              = 0x01u;
constexpr uint8_t kUvcHdrEof              = 0x02u;
constexpr uint8_t kUvcHdrErr              = 0x40u;

constexpr uint32_t kMaxFormats            = 8u;
constexpr uint32_t kMaxFrames             = 32u;
constexpr uint32_t kMaxAlts               = 16u;
constexpr uint32_t kMaxFrameBuf           = 2u * 1024u * 1024u; // 2 MiB cap per frame

enum class PixelFormat : uint8_t {
    kUnknown = 0,
    kYuy2    = 1,
    kUyvy    = 2,
    kNv12    = 3,
    kMjpeg   = 4,
};

const char* pixfmt_name(PixelFormat f) {
    switch (f) {
    case PixelFormat::kYuy2:  return "yuy2";
    case PixelFormat::kUyvy:  return "uyvy";
    case PixelFormat::kNv12:  return "nv12";
    case PixelFormat::kMjpeg: return "mjpeg";
    default:                  return "unknown";
    }
}

struct UvcFormat {
    uint8_t     index = 0;
    PixelFormat pixfmt = PixelFormat::kUnknown;
    uint8_t     bpp = 16;
};

struct UvcFrame {
    uint8_t  fmt_index = 0;
    uint8_t  frame_index = 0;
    uint16_t width = 0;
    uint16_t height = 0;
    uint32_t max_bytes = 0;
    uint32_t default_interval = 333333u; // 100 ns units (30 fps)
};

struct UvcAlt {
    uint8_t  alt = 0;
    uint8_t  ep_addr = 0;
    bool     is_isoc = false;
    uint16_t raw_mps = 0;
    uint32_t bytes_per_uframe = 0;
    uint8_t  interval = 1;
};

struct [[gnu::packed]] UvcProbeCommit {
    uint16_t bmHint;
    uint8_t  bFormatIndex;
    uint8_t  bFrameIndex;
    uint32_t dwFrameInterval;
    uint16_t wKeyFrameRate;
    uint16_t wPFrameRate;
    uint16_t wCompQuality;
    uint16_t wCompWindowSize;
    uint16_t wDelay;
    uint32_t dwMaxVideoFrameSize;
    uint32_t dwMaxPayloadTransferSize;
    // UVC 1.1+ fields (bytes 26..33)
    uint32_t dwClockFrequency;
    uint8_t  bmFramingInfo;
    uint8_t  bPreferedVersion;
    uint8_t  bMinVersion;
    uint8_t  bMaxVersion;
};
static_assert(sizeof(UvcProbeCommit) == 34);

uint16_t rd_le16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t rd_le32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

PixelFormat guid_to_pixfmt(const uint8_t* g) {
    // Standard Microsoft/UVC Media Subtype GUID tail: 0000-0010-8000-00AA00389B71
    static constexpr uint8_t kTail[12] = {
        0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71
    };
    if (__builtin_memcmp(g + 4, kTail, 12) != 0) return PixelFormat::kUnknown;
    if (g[0] == 'Y' && g[1] == 'U' && g[2] == 'Y' && g[3] == '2') return PixelFormat::kYuy2;
    if (g[0] == 'U' && g[1] == 'Y' && g[2] == 'V' && g[3] == 'Y') return PixelFormat::kUyvy;
    if (g[0] == 'N' && g[1] == 'V' && g[2] == '1' && g[3] == '2') return PixelFormat::kNv12;
    return PixelFormat::kUnknown;
}

uint32_t now_ms(abi::IoRing& ring) {
    uint64_t sec = 0;
    uint32_t nsec = 0;
    if (usr::clock_monotonic(ring, &sec, &nsec)) {
        return static_cast<uint32_t>(sec * 1000ULL + (nsec / 1000000u));
    }
    return 0u;
}

usr::ShmVaMap g_shm;

char* map_client_shm(abi::IoRing& ring, uint32_t shm_id, uint32_t offset, uint32_t len) {
    if (offset > 65536u || len > 65536u - offset) return nullptr;
    return g_shm.slice(ring, shm_id, offset, len);
}

bool eq_str(const char* a, size_t n, const char* b) {
    size_t i = 0;
    while (i < n && b[i] && a[i] == b[i]) ++i;
    return i == n && b[i] == '\0';
}

bool starts_with(const char* a, size_t n, const char* pfx) {
    size_t i = 0;
    while (pfx[i]) {
        if (i >= n || a[i] != pfx[i]) return false;
        ++i;
    }
    return true;
}

uint32_t parse_u32(const char* s, size_t len, size_t* pos) {
    while (*pos < len && (s[*pos] == ' ' || s[*pos] == '\t')) ++(*pos);
    uint32_t v = 0;
    while (*pos < len && s[*pos] >= '0' && s[*pos] <= '9') {
        v = v * 10u + static_cast<uint32_t>(s[*pos] - '0');
        ++(*pos);
    }
    return v;
}

struct TextOut {
    char*  buf;
    size_t cap;
    size_t pos = 0;

    void s(const char* str) {
        while (*str && pos + 1u < cap) buf[pos++] = *str++;
        if (cap) buf[pos] = '\0';
    }
    void c(char ch) {
        if (pos + 1u < cap) buf[pos++] = ch;
        if (cap) buf[pos] = '\0';
    }
    void u(uint64_t v) {
        char tmp[24];
        const size_t n = usr::append_uint(tmp, 0, v);
        for (size_t i = 0; i < n && pos + 1u < cap; ++i) buf[pos++] = tmp[i];
        if (cap) buf[pos] = '\0';
    }
    void x(uint32_t v, uint32_t digits) {
        for (int i = static_cast<int>(digits) - 1; i >= 0; --i) {
            c("0123456789abcdef"[(v >> (i * 4)) & 0xFu]);
        }
    }
};

inline uint8_t clamp_u8(int32_t v) {
    return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

struct UvcDevice {
    abi::IoRing* ring = nullptr;
    bool         usb_attached = false;
    bool         present = false;
    bool         streaming = false;

    usb::UsbHcd* hcd = nullptr;
    uint32_t     dev_id = 0;
    uint16_t     vendor = 0;
    uint16_t     product = 0;
    uint16_t     bcd_uvc = 0x0100u;

    uint8_t      vc_iface = 0xFFu;
    uint8_t      vs_iface = 0xFFu;
    uint8_t      vs_ep = 0;

    UvcFormat    formats[kMaxFormats]{};
    uint32_t     format_count = 0;
    UvcFrame     frames[kMaxFrames]{};
    uint32_t     frame_count = 0;
    UvcAlt       alts[kMaxAlts]{};
    uint32_t     alt_count = 0;

    // Active / selected mode
    uint32_t     sel_frame = 0; // index into frames[]
    uint32_t     sel_interval = 333333u;
    uint32_t     neg_frame_size = 0;
    uint32_t     neg_payload_size = 0;
    uint8_t      active_alt = 0;

    // USB streaming pipe
    usb::UsbPipe pipe{};
    bool         pipe_open = false;

    // Frame reassembly buffers (heap allocated on start/mode select)
    uint8_t*     work_buf = nullptr;
    uint32_t     work_cap = 0;
    uint32_t     work_len = 0;
    bool         have_fid = false;
    uint8_t      cur_fid = 0;
    bool         cur_err = false;

    uint8_t*     ready_buf = nullptr;
    uint32_t     ready_cap = 0;
    uint32_t     ready_len = 0;
    uint16_t     ready_w = 0;
    uint16_t     ready_h = 0;
    PixelFormat  ready_fmt = PixelFormat::kUnknown;

    // On-demand RGB24 PPM buffer
    uint8_t*     ppm_buf = nullptr;
    uint32_t     ppm_cap = 0;
    uint32_t     ppm_len = 0;
    uint32_t     ppm_seq = 0;

    // Statistics
    uint32_t     frames_ok = 0;
    uint32_t     frames_drop = 0;
    uint32_t     pkts_rx = 0;
    uint32_t     pkts_err = 0;
    uint64_t     bytes_rx = 0;
    uint32_t     payload_packets = 0, eof_packets = 0, fid_changes = 0, max_packet = 0;

    char         text_buf[4096]{};

    const UvcFormat* find_format(uint8_t fmt_idx) const {
        for (uint32_t i = 0; i < format_count; ++i) {
            if (formats[i].index == fmt_idx) return &formats[i];
        }
        return nullptr;
    }

    bool parse_config(const uint8_t* cfg, size_t len) {
        vc_iface = 0xFFu;
        vs_iface = 0xFFu;
        vs_ep = 0;
        bcd_uvc = 0x0100u;
        format_count = 0;
        frame_count = 0;
        alt_count = 0;

        uint8_t cur_iface = 0xFFu;
        uint8_t cur_alt = 0;
        uint8_t cur_cls = 0;
        uint8_t cur_sub = 0;
        uint8_t cur_fmt_idx = 0;

        for (size_t off = 0; off + 2u <= len;) {
            const uint8_t dlen = cfg[off];
            const uint8_t dtype = cfg[off + 1u];
            if (dlen < 2u || off + dlen > len) break;
            const uint8_t* d = cfg + off;

            if (dtype == usb::kDescInterface && dlen >= 9u) {
                cur_iface = d[2];
                cur_alt = d[3];
                cur_cls = d[5];
                cur_sub = d[6];
                if (cur_cls == kClassVideo && cur_sub == kSubClassVideoControl && vc_iface == 0xFFu) {
                    vc_iface = cur_iface;
                } else if (cur_cls == kClassVideo && cur_sub == kSubClassVideoStreaming && vs_iface == 0xFFu) {
                    vs_iface = cur_iface;
                }
            } else if (dtype == usb::kDescCsInterface && cur_cls == kClassVideo && dlen >= 3u) {
                const uint8_t sub = d[2];
                if (cur_sub == kSubClassVideoControl && cur_iface == vc_iface) {
                    if (sub == kVcHeader && dlen >= 5u) {
                        bcd_uvc = rd_le16(d + 3);
                    }
                } else if (cur_sub == kSubClassVideoStreaming && cur_iface == vs_iface) {
                    if (sub == kVsInputHeader && dlen >= 7u) {
                        vs_ep = d[6];
                    } else if (sub == kVsFormatUncompressed && dlen >= 22u && format_count < kMaxFormats) {
                        UvcFormat f{};
                        f.index = d[3];
                        f.pixfmt = guid_to_pixfmt(d + 5);
                        f.bpp = d[21];
                        formats[format_count++] = f;
                        cur_fmt_idx = f.index;
                    } else if (sub == kVsFrameUncompressed && dlen >= 26u && frame_count < kMaxFrames) {
                        UvcFrame fr{};
                        fr.fmt_index = cur_fmt_idx;
                        fr.frame_index = d[3];
                        fr.width = rd_le16(d + 5);
                        fr.height = rd_le16(d + 7);
                        fr.max_bytes = rd_le32(d + 17);
                        fr.default_interval = rd_le32(d + 21);
                        if (fr.default_interval == 0u) fr.default_interval = 333333u;
                        frames[frame_count++] = fr;
                    } else if (sub == kVsFormatMjpeg && dlen >= 6u && format_count < kMaxFormats) {
                        UvcFormat f{};
                        f.index = d[3];
                        f.pixfmt = PixelFormat::kMjpeg;
                        f.bpp = 0;
                        formats[format_count++] = f;
                        cur_fmt_idx = f.index;
                    } else if (sub == kVsFrameMjpeg && dlen >= 26u && frame_count < kMaxFrames) {
                        UvcFrame fr{};
                        fr.fmt_index = cur_fmt_idx;
                        fr.frame_index = d[3];
                        fr.width = rd_le16(d + 5);
                        fr.height = rd_le16(d + 7);
                        fr.max_bytes = rd_le32(d + 17);
                        fr.default_interval = rd_le32(d + 21);
                        if (fr.default_interval == 0u) fr.default_interval = 333333u;
                        frames[frame_count++] = fr;
                    }
                }
            } else if (dtype == usb::kDescEndpoint && cur_cls == kClassVideo &&
                       cur_sub == kSubClassVideoStreaming && cur_iface == vs_iface && dlen >= 7u) {
                const uint8_t ep = d[2];
                const uint8_t xtype = d[3] & 0x03u;
                if ((ep & 0x80u) != 0u && (xtype == 1u || xtype == 2u) && alt_count < kMaxAlts) {
                    const uint16_t raw_mps = rd_le16(d + 4);
                    const uint32_t mps = raw_mps & 0x7FFu;
                    const uint32_t mult = (xtype == 1u) ? (1u + ((raw_mps >> 11) & 3u)) : 1u;
                    UvcAlt a{};
                    a.alt = cur_alt;
                    a.ep_addr = ep;
                    a.is_isoc = (xtype == 1u);
                    a.raw_mps = raw_mps;
                    a.bytes_per_uframe = mps * mult;
                    a.interval = d[6] ? d[6] : 1u;
                    alts[alt_count++] = a;
                }
            }
            off += dlen;
        }
        return vc_iface != 0xFFu && vs_iface != 0xFFu && frame_count > 0u && alt_count > 0u;
    }

    void pick_default_mode() {
        sel_frame = 0;
        // Prefer YUY2 320x240, then YUY2 640x480, then any YUY2, then MJPEG.
        auto score = [&](uint32_t idx) -> uint32_t {
            const UvcFrame& fr = frames[idx];
            const UvcFormat* fm = find_format(fr.fmt_index);
            const PixelFormat pf = fm ? fm->pixfmt : PixelFormat::kUnknown;
            uint32_t sc = 0;
            if (pf == PixelFormat::kYuy2) sc += 1000u;
            else if (pf == PixelFormat::kUyvy) sc += 800u;
            else if (pf == PixelFormat::kMjpeg) sc += 600u;
            if (fr.width == 320u && fr.height == 240u) sc += 200u;
            else if (fr.width == 640u && fr.height == 480u) sc += 150u;
            else if (fr.width <= 640u && fr.height <= 480u) sc += 100u;
            return sc;
        };
        uint32_t best = 0;
        for (uint32_t i = 0; i < frame_count; ++i) {
            const uint32_t sc = score(i);
            if (sc > best) {
                best = sc;
                sel_frame = i;
            }
        }
        sel_interval = frames[sel_frame].default_interval;
    }

    bool probe_usb() {
        if (!usb_attached) return false;
        uint32_t after = 0;
        abi::UsbDevInfo info{};
        while (usb::client_next(after, &info)) {
            after = info.id;
            usr::Vec<uint8_t> cfg;
            if (!usb::client_selected_config(info, &cfg) || cfg.empty()) continue;
            if (!parse_config(cfg.data(), cfg.size())) continue;

            usb::UsbHcd* h = usb::client_open(info);
            if (!h) continue;
            if (!usb::client_claim(h, vc_iface, "uvc") || !usb::client_claim(h, vs_iface, "uvc")) {
                usb::client_close(h);
                continue;
            }
            hcd = h;
            dev_id = info.id;
            vendor = info.vendor;
            product = info.product;
            present = true;
            pick_default_mode();
            usr::KlogLine(*ring).s("uvc-srv: attached ").x(vendor, 4).s(":").x(product, 4)
                .s(" uvc=").x(bcd_uvc >> 8, 1).s(".").x(bcd_uvc & 0xFFu, 2)
                .s(" vc=").u(vc_iface).s(" vs=").u(vs_iface)
                .s(" fmts=").u(format_count).s(" frames=").u(frame_count).s(" alts=").u(alt_count);
            return true;
        }
        return false;
    }

    void detach() {
        stop_stream();
        if (hcd) {
            usb::client_close(hcd);
            hcd = nullptr;
        }
        present = false;
        dev_id = 0;
        usr::KlogLine(*ring).s("uvc-srv: detached");
    }

    bool uvc_ctrl(bool is_in, uint8_t req, uint16_t val, uint16_t idx, void* data, uint16_t len) {
        if (!hcd) return false;
        const usb::UsbDevice& dev = usb::client_device(hcd);
        const uint8_t bm = is_in ? 0xA1u : 0x21u;
        const usb::SetupPacket sp = usb::make_setup(bm, req, val, idx, len);
        return hcd->control_xfer(hcd, dev.addr, dev.speed, dev.ep0_max_pkt, sp, data, len) >= 0;
    }

    bool set_interface(uint8_t iface, uint8_t alt) {
        if (!hcd) return false;
        const usb::UsbDevice& dev = usb::client_device(hcd);
        const usb::SetupPacket sp = usb::make_setup(0x01u, usb::kReqSetInterface, alt, iface, 0u);
        return hcd->control_xfer(hcd, dev.addr, dev.speed, dev.ep0_max_pkt, sp, nullptr, 0u) >= 0;
    }

    bool ensure_frame_bufs(uint32_t need) {
        if (need < 65536u) need = 65536u;
        if (need > kMaxFrameBuf) need = kMaxFrameBuf;
        if (work_cap < need) {
            if (work_buf) usr::free(work_buf);
            work_buf = static_cast<uint8_t*>(usr::malloc(need));
            work_cap = work_buf ? need : 0u;
        }
        if (ready_cap < need) {
            if (ready_buf) usr::free(ready_buf);
            ready_buf = static_cast<uint8_t*>(usr::malloc(need));
            ready_cap = ready_buf ? need : 0u;
            ready_len = 0u;
        }
        return work_buf != nullptr && ready_buf != nullptr;
    }

    bool start_stream() {
        if (!present || !hcd || sel_frame >= frame_count) return false;
        if (streaming) stop_stream();

        const UvcFrame& fr = frames[sel_frame];
        const UvcFormat* fm = find_format(fr.fmt_index);
        const uint16_t ctrl_len = (bcd_uvc >= 0x0110u) ? 34u : 26u;

        UvcProbeCommit pc{};
        pc.bmHint = abi::cpu_to_le16(1u); // dwFrameInterval hint
        pc.bFormatIndex = fr.fmt_index;
        pc.bFrameIndex = fr.frame_index;
        pc.dwFrameInterval = abi::cpu_to_le32(sel_interval);

        uint16_t use_len = ctrl_len;
        if (!uvc_ctrl(false, kUvcSetCur, kVsProbeControl, vs_iface, &pc, use_len)) {
            if (use_len == 34u) {
                use_len = 26u;
                if (!uvc_ctrl(false, kUvcSetCur, kVsProbeControl, vs_iface, &pc, use_len)) return false;
            } else {
                return false;
            }
        }
        if (!uvc_ctrl(true, kUvcGetCur, kVsProbeControl, vs_iface, &pc, use_len)) return false;
        if (!uvc_ctrl(false, kUvcSetCur, kVsCommitControl, vs_iface, &pc, use_len)) return false;

        neg_frame_size = abi::le32_to_cpu(pc.dwMaxVideoFrameSize);
        neg_payload_size = abi::le32_to_cpu(pc.dwMaxPayloadTransferSize);
        if (neg_frame_size == 0u) {
            neg_frame_size = fr.max_bytes ? fr.max_bytes : static_cast<uint32_t>(fr.width) * fr.height * 2u;
        }
        if (!ensure_frame_bufs(neg_frame_size)) return false;

        // Pick best alternate setting for the negotiated payload size.
        const UvcAlt* chosen = nullptr;
        for (uint32_t i = 0; i < alt_count; ++i) {
            const UvcAlt& a = alts[i];
            if (!a.is_isoc) {
                if (!chosen) chosen = &a;
                continue;
            }
            if (neg_payload_size > 0u && a.bytes_per_uframe >= neg_payload_size) {
                if (!chosen || !chosen->is_isoc || a.bytes_per_uframe < chosen->bytes_per_uframe) {
                    chosen = &a;
                }
            }
        }
        if (!chosen) {
            // Fall back to the largest-bandwidth alternate setting available.
            for (uint32_t i = 0; i < alt_count; ++i) {
                if (!chosen || alts[i].bytes_per_uframe > chosen->bytes_per_uframe) chosen = &alts[i];
            }
        }
        if (!chosen) return false;

        if (chosen->is_isoc) {
            if (!set_interface(vs_iface, chosen->alt)) return false;
        }
        active_alt = chosen->alt;

        pipe = usb::UsbPipe{};
        const usb::UsbDevice& dev = usb::client_device(hcd);
        usb::usb_pipe_endpoint(&pipe, dev, chosen->ep_addr & 0x0Fu, true, chosen->raw_mps);
        pipe.is_isoc = chosen->is_isoc;
        pipe.interval = chosen->interval;
        if (chosen->is_isoc) {
            uint32_t bsz = 1024u;
            while (bsz < chosen->bytes_per_uframe && bsz < 4096u) bsz <<= 1u;
            pipe.buf_size = bsz;
            // Keep SHM ring + DMA buffers well within kDmaAllocMaxPages (64 pages = 256 KiB).
            const uint32_t nbufs = (bsz >= 4096u) ? 32u : 64u;
            pipe.slots = nbufs;
            pipe.bufs = nbufs;
        } else {
            pipe.slots = 8u;
            pipe.bufs = 8u;
            pipe.buf_size = 16384u;
        }

        if (!usb::usb_pipe_open(hcd, &pipe)) {
            if (chosen->is_isoc) (void)set_interface(vs_iface, 0u);
            active_alt = 0u;
            return false;
        }
        pipe_open = true;

        work_len = 0;
        have_fid = false;
        cur_fid = 0;
        cur_err = false;
        ready_len = 0;
        ready_w = fr.width;
        ready_h = fr.height;
        ready_fmt = fm ? fm->pixfmt : PixelFormat::kUnknown;

        const uint32_t xfer_len = chosen->is_isoc ? chosen->bytes_per_uframe : pipe.buf_size;
        for (uint32_t b = 0; b < pipe.bufs; ++b) {
            (void)usb::usb_pipe_submit(hcd, &pipe, b, xfer_len);
        }
        streaming = true;

        usr::KlogLine(*ring).s("uvc-srv: stream ").s(pixfmt_name(ready_fmt)).s(" ")
            .u(fr.width).s("x").u(fr.height)
            .s(" alt=").u(chosen->alt).s(chosen->is_isoc ? " isoc" : " bulk")
            .s(" mps=").u(chosen->bytes_per_uframe)
            .s(" pay=").u(neg_payload_size).s(" fsz=").u(neg_frame_size);
        return true;
    }

    void stop_stream() {
        if (pipe_open && hcd) {
            usb::usb_pipe_close(hcd, &pipe);
            pipe_open = false;
        }
        if (streaming && hcd && active_alt != 0u) {
            (void)set_interface(vs_iface, 0u);
        }
        streaming = false;
        active_alt = 0;
    }

    void commit_frame() {
        if (cur_err || work_len == 0u) {
            if (work_len > 0u) ++frames_drop;
            return;
        }
        const UvcFrame& fr = frames[sel_frame];
        bool valid = true;
        if (ready_fmt == PixelFormat::kYuy2 || ready_fmt == PixelFormat::kUyvy) {
            const uint32_t expect = static_cast<uint32_t>(fr.width) * fr.height * 2u;
            if (work_len < expect) valid = false;
        } else if (ready_fmt == PixelFormat::kMjpeg) {
            if (work_len < 4u || work_buf[0] != 0xFFu || work_buf[1] != 0xD8u) valid = false;
        }
        if (!valid) {
            ++frames_drop;
            return;
        }
        const uint32_t copy_n = work_len <= ready_cap ? work_len : ready_cap;
        __builtin_memcpy(ready_buf, work_buf, copy_n);
        ready_len = copy_n;
        ++frames_ok;
    }

    void process_packet(const uint8_t* pkt, uint32_t len) {
        ++pkts_rx;
        bytes_rx += len;
        if (len > max_packet) max_packet = len;
        if (len < 2u) return;
        const uint8_t hlen = pkt[0];
        const uint8_t hinfo = pkt[1];
        if (hlen < 2u || hlen > len) {
            ++pkts_err;
            return;
        }
        const uint8_t fid = hinfo & kUvcHdrFid;
        const bool eof = (hinfo & kUvcHdrEof) != 0u;
        const bool err = (hinfo & kUvcHdrErr) != 0u;

        if (len > hlen) ++payload_packets;
        if (eof) ++eof_packets;
        if (have_fid && fid != cur_fid) {
            ++fid_changes;
            commit_frame();
            work_len = 0;
            cur_err = false;
        }
        have_fid = true;
        cur_fid = fid;
        if (err) {
            cur_err = true;
            ++pkts_err;
        }
        const uint32_t pay = len - hlen;
        if (!cur_err && pay > 0u && work_len < work_cap) {
            const uint32_t space = work_cap - work_len;
            const uint32_t n = pay <= space ? pay : space;
            __builtin_memcpy(work_buf + work_len, pkt + hlen, n);
            work_len += n;
        }
        if (eof) {
            commit_frame();
            work_len = 0;
            cur_err = false;
            have_fid = false;
        }
    }

    void poll_stream() {
        if (!streaming || !pipe_open || !hcd) return;
        usb::UsbXfer x{};
        const uint32_t xfer_len = pipe.is_isoc
            ? ((pipe.max_pkt & 0x7FFu) * (1u + ((pipe.max_pkt >> 11) & 3u)))
            : pipe.buf_size;
        while (usb::usb_pipe_next(hcd, &pipe, &x)) {
            if (x.state == usb::XferState::kDone && x.len > 0u && x.buf < pipe.bufs) {
                process_packet(pipe.data(x.buf), x.len);
            }
            if (x.buf < pipe.bufs) {
                (void)usb::usb_pipe_submit(hcd, &pipe, x.buf, xfer_len);
            }
        }
    }

    uint32_t capture_timeout_ms() const {
        // The 1001P's IMC webcam can send only 12-byte UVC headers
        // for longer than 2.5 seconds before a full VGA frame arrives.
        return vendor == 0x13d3 && product == 0x5119 ? 6000u : 2500u;
    }

    bool capture_one() {
        const bool was_streaming = streaming;
        if (!was_streaming && !start_stream()) return false;
        const uint32_t start_seq = frames_ok;
        const uint32_t t0 = now_ms(*ring);
        while (frames_ok == start_seq && (now_ms(*ring) - t0) < capture_timeout_ms()) {
            poll_stream();
            if (frames_ok != start_seq) break;
            const uint32_t seen = usb::client_arm();
            poll_stream();
            if (frames_ok != start_seq) break;
            (void)usb::client_wait(seen, 20u);
        }
        const bool got = (frames_ok != start_seq);
        if (!was_streaming) stop_stream();
        return got;
    }

    bool build_ppm() {
        if (ready_len == 0u || ready_w == 0u || ready_h == 0u) return false;
        if (ready_fmt != PixelFormat::kYuy2 && ready_fmt != PixelFormat::kUyvy) return false;
        if (ppm_seq == frames_ok && ppm_len > 0u) return true;

        char hdr[48];
        TextOut ho{hdr, sizeof(hdr)};
        ho.s("P6\n"); ho.u(ready_w); ho.c(' '); ho.u(ready_h); ho.s("\n255\n");
        const uint64_t pixels64 = static_cast<uint64_t>(ready_w) * ready_h;
        if ((pixels64 & 1u) != 0u || pixels64 * 2u > ready_len) return false;
        const uint64_t need64 = static_cast<uint64_t>(ho.pos) + pixels64 * 3ULL;
        if (pixels64 == 0u || need64 > 64ULL * 1024u * 1024u) return false;
        const uint32_t pixels = static_cast<uint32_t>(pixels64);
        const uint32_t need = static_cast<uint32_t>(need64);
        if (ppm_cap < need) {
            if (ppm_buf) usr::free(ppm_buf);
            ppm_buf = static_cast<uint8_t*>(usr::malloc(need));
            ppm_cap = ppm_buf ? need : 0u;
            if (!ppm_buf) return false;
        }
        __builtin_memcpy(ppm_buf, hdr, ho.pos);
        uint8_t* dst = ppm_buf + ho.pos;
        const uint32_t pairs = pixels / 2u;
        const bool uyvy = (ready_fmt == PixelFormat::kUyvy);
        for (uint32_t i = 0; i < pairs; ++i) {
            const uint32_t off = i * 4u;
            uint8_t y0 = 16, y1 = 16, u = 128, v = 128;
            if (off + 4u <= ready_len) {
                if (uyvy) {
                    u = ready_buf[off + 0u]; y0 = ready_buf[off + 1u];
                    v = ready_buf[off + 2u]; y1 = ready_buf[off + 3u];
                } else {
                    y0 = ready_buf[off + 0u]; u = ready_buf[off + 1u];
                    y1 = ready_buf[off + 2u]; v = ready_buf[off + 3u];
                }
            }
            const int32_t c0 = static_cast<int32_t>(y0) - 16;
            const int32_t c1 = static_cast<int32_t>(y1) - 16;
            const int32_t d = static_cast<int32_t>(u) - 128;
            const int32_t e = static_cast<int32_t>(v) - 128;
            dst[0] = clamp_u8((298 * c0 + 409 * e + 128) >> 8);
            dst[1] = clamp_u8((298 * c0 - 100 * d - 208 * e + 128) >> 8);
            dst[2] = clamp_u8((298 * c0 + 516 * d + 128) >> 8);
            dst[3] = clamp_u8((298 * c1 + 409 * e + 128) >> 8);
            dst[4] = clamp_u8((298 * c1 - 100 * d - 208 * e + 128) >> 8);
            dst[5] = clamp_u8((298 * c1 + 516 * d + 128) >> 8);
            dst += 6;
        }
        ppm_len = need;
        ppm_seq = frames_ok;
        return true;
    }

    size_t format_info(char* out, size_t cap) const {
        TextOut t{out, cap};
        if (!present) {
            t.s("state=detached\n");
            return t.pos;
        }
        t.s("device="); t.x(vendor, 4); t.c(':'); t.x(product, 4);
        t.s(" uvc="); t.x(bcd_uvc >> 8, 1); t.c('.'); t.x(bcd_uvc & 0xFFu, 2);
        t.s(" state="); t.s(streaming ? "streaming" : "idle");
        if (sel_frame < frame_count) {
            const UvcFrame& fr = frames[sel_frame];
            const UvcFormat* fm = find_format(fr.fmt_index);
            t.s(" mode="); t.s(pixfmt_name(fm ? fm->pixfmt : PixelFormat::kUnknown));
            t.c(' '); t.u(fr.width); t.c('x'); t.u(fr.height);
            t.c('@'); t.u(sel_interval ? (10000000u / sel_interval) : 0u);
        }
        if (sel_frame < frame_count) { t.s(" index="); t.u(frames[sel_frame].frame_index); }
        t.s(" alt="); t.u(active_alt);
        t.s("\nstats frames="); t.u(frames_ok);
        t.s(" drop="); t.u(frames_drop);
        t.s(" pkts="); t.u(pkts_rx);
        t.s(" err="); t.u(pkts_err);
        t.s(" bytes="); t.u(bytes_rx);
        t.s(" max_packet="); t.u(max_packet);
        t.s(" payload_packets="); t.u(payload_packets);
        t.s(" eof="); t.u(eof_packets);
        t.s(" fid_changes="); t.u(fid_changes);
        t.s(" pending="); t.u(work_len);
        t.s(" last_bytes="); t.u(ready_len);
        if (ready_len > 0u && (ready_fmt == PixelFormat::kYuy2 || ready_fmt == PixelFormat::kUyvy)) {
            uint64_t ysum = 0;
            uint32_t ycnt = 0;
            const uint32_t yoff = (ready_fmt == PixelFormat::kUyvy) ? 1u : 0u;
            for (uint32_t i = yoff; i < ready_len; i += 2u) {
                ysum += ready_buf[i];
                ++ycnt;
            }
            t.s(" avg_luma="); t.u(ycnt ? static_cast<uint32_t>(ysum / ycnt) : 0u);
        }
        t.c('\n');
        for (uint32_t i = 0; i < frame_count; ++i) {
            const UvcFrame& fr = frames[i];
            const UvcFormat* fm = find_format(fr.fmt_index);
            t.s("mode "); t.s(pixfmt_name(fm ? fm->pixfmt : PixelFormat::kUnknown));
            t.c(' '); t.u(fr.width); t.c('x'); t.u(fr.height);
            t.c('@'); t.u(fr.default_interval ? (10000000u / fr.default_interval) : 0u);
            t.s(" max="); t.u(fr.max_bytes);
            t.c('\n');
        }
        for (uint32_t i = 0; i < alt_count; ++i) {
            const UvcAlt& a = alts[i];
            t.s("alt "); t.u(a.alt);
            t.s(" ep=0x"); t.x(a.ep_addr, 2);
            t.s(a.is_isoc ? " isoc" : " bulk");
            t.s(" mps="); t.u(a.bytes_per_uframe);
            t.s(" int="); t.u(a.interval);
            t.c('\n');
        }
        return t.pos;
    }

    bool handle_ctl(const char* raw, size_t len) {
        while (len > 0u && (raw[len - 1u] == '\n' || raw[len - 1u] == '\r' || raw[len - 1u] == ' ')) --len;
        while (len > 0u && (*raw == ' ' || *raw == '\t')) { ++raw; --len; }
        if (!present || len == 0u) return false;

        if (eq_str(raw, len, "start")) return start_stream();
        if (eq_str(raw, len, "stop")) { stop_stream(); return true; }
        if (eq_str(raw, len, "capture")) return capture_one();
        if (starts_with(raw, len, "format ")) {
            size_t pos = 7u;
            PixelFormat want = PixelFormat::kUnknown;
            if (starts_with(raw + pos, len - pos, "yuy2 ")) { want = PixelFormat::kYuy2; pos += 5u; }
            else if (starts_with(raw + pos, len - pos, "uyvy ")) { want = PixelFormat::kUyvy; pos += 5u; }
            else if (starts_with(raw + pos, len - pos, "nv12 ")) { want = PixelFormat::kNv12; pos += 5u; }
            else if (starts_with(raw + pos, len - pos, "mjpeg ")) { want = PixelFormat::kMjpeg; pos += 6u; }
            else return false;
            const uint32_t w = parse_u32(raw, len, &pos);
            const uint32_t h = parse_u32(raw, len, &pos);
            const uint32_t fps = parse_u32(raw, len, &pos);
            for (uint32_t i = 0; i < frame_count; ++i) {
                const UvcFormat* fm = find_format(frames[i].fmt_index);
                if (fm && fm->pixfmt == want && frames[i].width == w && frames[i].height == h) {
                    const bool was = streaming;
                    if (was) stop_stream();
                    sel_frame = i;
                    sel_interval = fps ? (10000000u / fps) : frames[i].default_interval;
                    return was ? start_stream() : true;
                }
            }
            return false;
        }
        return false;
    }
};

alignas(UvcDevice) uint8_t g_uvc_storage[sizeof(UvcDevice)];

enum UvcVfsNode : uint32_t {
    kNodeNone    = 0,
    kNodeRootDir = 1, // /dev/video
    kNodeCamDir  = 2, // /dev/video/0
    kNodeInfo    = 3, // /dev/video/0/info
    kNodeCtl     = 4, // /dev/video/0/ctl
    kNodeFrame   = 5, // /dev/video/0/frame
    kNodePpm     = 6, // /dev/video/0/ppm
};

UvcVfsNode lookup_node(const char* p, size_t n, bool present) {
    while (n > 0u && *p == '/') { ++p; --n; }
    while (n > 0u && p[n - 1u] == '/') --n;
    if (n == 0u) return kNodeRootDir;
    if (!present) return kNodeNone;
    if (eq_str(p, n, "0")) return kNodeCamDir;
    if (eq_str(p, n, "0/info")) return kNodeInfo;
    if (eq_str(p, n, "0/ctl")) return kNodeCtl;
    if (eq_str(p, n, "0/frame")) return kNodeFrame;
    if (eq_str(p, n, "0/ppm")) return kNodePpm;
    return kNodeNone;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    UvcDevice& g_uvc = *new (g_uvc_storage) UvcDevice();
    g_uvc.ring = &ring;
    g_uvc.usb_attached = usb::client_attach(ring, 0);

    static constexpr char kRootPath[] = "/dev/video";
    (void)usr::ring_call(ring, usr::with_mode(usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kRootPath), sizeof(kRootPath) - 1,
        abi::kServePrefix, 200), 0660, abi::kGidVideo));

    uint32_t last_gen = 0;
    abi::IpcMsg msg{};
    for (;;) {
        if (!g_uvc.usb_attached) {
            g_uvc.usb_attached = usb::client_attach(ring, 0);
        }
        if (g_uvc.usb_attached) {
            const uint32_t gen = usb::client_generation();
            if (!g_uvc.present) {
                if (gen != last_gen || last_gen == 0u) {
                    last_gen = gen;
                    (void)g_uvc.probe_usb();
                }
            } else if (gen != last_gen) {
                last_gen = gen;
                if (!usb::client_present(g_uvc.dev_id)) g_uvc.detach();
            }
        }

        if (g_uvc.streaming) g_uvc.poll_stream();

        abi::Sqe recv = usr::make_sqe(
            abi::OpCode::kIpcRecv, abi::kIpcRecvAny,
            reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 210);
        recv.op_flags |= abi::kIpcRecvTimeout;
        recv.aux[1] = g_uvc.streaming ? 5u : 500u;

        if (g_uvc.usb_attached) {
            if (const uint32_t* ev = usb::client_event()) {
                recv.op_flags |= abi::kIpcRecvWakeFutex;
                recv.aux[2] = reinterpret_cast<uintptr_t>(ev);
                recv.offset = usb::client_arm();
                if (g_uvc.streaming) g_uvc.poll_stream();
            }
        }

        const int32_t r = usr::ipc_recv(ring, recv);
        if (r <= 0) continue;

        const auto op = static_cast<abi::OpCode>(msg.op);
        int32_t reply_code = abi::kErrNotImpl;

        if (op == abi::OpCode::kOpen || op == abi::OpCode::kStat) {
            const usr::IpcPathView path(ring, msg);
            const UvcVfsNode node = path.ok() ? lookup_node(path.data(), path.len(), g_uvc.present) : kNodeNone;
            if (node == kNodeNone) {
                reply_code = abi::kErrNoEnt;
            } else if (op == abi::OpCode::kStat) {
                const bool is_dir = (node == kNodeRootDir || node == kNodeCamDir);
                reply_code = static_cast<int32_t>((is_dir ? 2u : 4u) << 28);
            } else {
                reply_code = static_cast<int32_t>(node);
            }
            usr::ring_call(ring, usr::make_sqe(
                abi::OpCode::kIpcReply, msg.req_id, 0, 0,
                static_cast<uint32_t>(reply_code), 211));
            continue;
        }
        if (op == abi::OpCode::kClose) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, 0, 211));
            continue;
        }

        char* buf = nullptr;
        if (msg.shm_id != 0) {
            buf = map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
            if (!buf) {
                usr::ring_call(ring, usr::make_sqe(
                    abi::OpCode::kIpcReply, msg.req_id, 0, 0,
                    static_cast<uint32_t>(abi::kErrInval), 211));
                continue;
            }
        } else {
            if (msg.len > sizeof(msg.data)) msg.len = sizeof(msg.data);
            buf = msg.data;
        }

        const auto node = static_cast<UvcVfsNode>(msg.fid);
        if (op == abi::OpCode::kRead) {
            if (msg.shm_id == 0 || !buf) {
                reply_code = abi::kErrInval;
            } else if (node == kNodeRootDir) {
                const char* lst = g_uvc.present ? "0/" : "";
                reply_code = static_cast<int32_t>(usr::read_slice(lst, usr::cstr_len(lst), msg.file_offset, buf, msg.len));
            } else if (node == kNodeCamDir) {
                static constexpr char kList[] = "ctl\0frame\0info\0ppm";
                reply_code = static_cast<int32_t>(usr::read_slice(kList, sizeof(kList) - 1, msg.file_offset, buf, msg.len));
            } else if (node == kNodeInfo) {
                const size_t n = g_uvc.format_info(g_uvc.text_buf, sizeof(g_uvc.text_buf));
                reply_code = static_cast<int32_t>(usr::read_slice(g_uvc.text_buf, n, msg.file_offset, buf, msg.len));
            } else if (node == kNodeCtl) {
                static constexpr char kUsage[] =
                    "cmds: start, stop, capture, format <yuy2|uyvy|nv12|mjpeg> <w> <h> [fps]\n";
                reply_code = static_cast<int32_t>(usr::read_slice(kUsage, sizeof(kUsage) - 1, msg.file_offset, buf, msg.len));
            } else if (node == kNodeFrame) {
                reply_code = static_cast<int32_t>(usr::read_slice(
                    reinterpret_cast<const char*>(g_uvc.ready_buf), g_uvc.ready_len, msg.file_offset, buf, msg.len));
            } else if (node == kNodePpm) {
                if (g_uvc.build_ppm()) {
                    reply_code = static_cast<int32_t>(usr::read_slice(
                        reinterpret_cast<const char*>(g_uvc.ppm_buf), g_uvc.ppm_len, msg.file_offset, buf, msg.len));
                } else {
                    reply_code = 0;
                }
            } else {
                reply_code = abi::kErrInval;
            }
        } else if (op == abi::OpCode::kWrite) {
            if (!buf) {
                reply_code = abi::kErrInval;
            } else if (node == kNodeCtl) {
                reply_code = g_uvc.handle_ctl(buf, msg.len)
                    ? static_cast<int32_t>(msg.len)
                    : abi::kErrInval;
            } else {
                reply_code = abi::kErrPerm;
            }
        }

        usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kIpcReply, msg.req_id, 0, 0,
            static_cast<uint32_t>(reply_code), 211));
    }
}
