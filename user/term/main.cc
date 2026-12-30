// Framebuffer terminal emulator for UTF-8 text with PSF font rendering and VT100 escapes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/drm.h"
#include "abi/endian.h"
#include "abi/input.h"
#include "abi/tty.h"
#include "common/gpu_card.h"
#include "common/psf_font.h"
#include "common/ring_client.h"
#include "common/terminal_input.h"
#include "usr/usr.h"

namespace {

constexpr uint32_t kDefaultFg = 0x00E0F0FFu;
constexpr uint32_t kDefaultBg = 0x00101820u;

constexpr uint32_t kAnsiColors[8] = {
    0x00101820u, // 0: black
    0x00FF5555u, // 1: red
    0x0055FF55u, // 2: green
    0x00FFFF55u, // 3: yellow
    0x005588FFu, // 4: blue
    0x00FF55FFu, // 5: magenta
    0x0055FFFFu, // 6: cyan
    0x00FFFFFFu, // 7: white
};

constexpr uint32_t kTickMs = 10;
constexpr uint64_t kRepeatDelayTicks = 500 / kTickMs;
constexpr uint64_t kRepeatIntervalTicks = 50 / kTickMs;

struct TermState {
    uint32_t cx = 0;
    uint32_t cy = 0;
    uint32_t fg = kDefaultFg;
    uint32_t bg = kDefaultBg;
    enum class EscState : uint8_t { kNormal, kEsc, kCsi } esc = EscState::kNormal;
    uint32_t params[4]{};
    size_t nparams = 0;
    uint32_t cur_param = 0;
    bool has_param = false;
    bool private_csi = false;
    utf8::Decoder text;
    utf8::Columns columns;
    uint32_t last = 0, last_row = 0, last_col = 0; // the character that a combining mark belongs to, 0: none
};

// DRM/GEM/KMS state + RAM character-cell grid + font loaded from the file system.
int32_t  g_drm_fd = -1;
uint32_t g_scanout_handle = abi::kDrmHandleScanout;
uint32_t g_font_atlas = 0; // 1 bpp surface, kAtlasCols glyphs per row
uint32_t g_grid_cols = 0;
uint32_t g_grid_rows = 0;

constexpr uint32_t kFontW = 8u;
uint32_t g_font_h = 16u;
constinit usr::PsfFont g_font;
constexpr uint32_t kAtlasCols = 16u;
constexpr uint16_t kBlankCell = 0xffffu; // past the atlas: background only

uint16_t glyph_cell(uint32_t c) { return c == ' ' ? kBlankCell : static_cast<uint16_t>(g_font.glyph(c)); }

struct TermCell {
    uint16_t glyph;
    uint8_t  fg_idx; // 0..7 = kAnsiColors, 8 = kDefaultFg
    uint8_t  bg_idx; // 0..7 = kAnsiColors, 8 = kDefaultBg
};

// Cell grid sized from the framebuffer mode (grid_alloc), row-major g_grid_cols x g_grid_rows.
TermCell* g_cells = nullptr;
uint32_t g_first_row = 0;
// Redraw state stays at fixed screen positions as the cell rows rotate.
uint16_t* g_row_drawn = nullptr;
constexpr uint16_t kDirtyNone = 0xFFFFu;
uint16_t* g_row_dirty_min = nullptr;
uint16_t* g_row_dirty_max = nullptr;

inline void mark_dirty_span(uint32_t r, uint32_t lo, uint32_t hi) {
    if (r >= g_grid_rows || lo >= hi) return;
    if (hi > g_grid_cols) hi = g_grid_cols;
    if (lo < g_row_dirty_min[r]) g_row_dirty_min[r] = static_cast<uint16_t>(lo);
    if (hi > g_row_dirty_max[r]) g_row_dirty_max[r] = static_cast<uint16_t>(hi);
}

inline void mark_dirty_col(uint32_t r, uint32_t c) {
    if (c < g_grid_cols) mark_dirty_span(r, c, c + 1u);
}

inline void mark_dirty_row(uint32_t r) {
    mark_dirty_span(r, 0u, g_grid_cols);
}

uint32_t storage_row(uint32_t row, uint32_t first, uint32_t rows) {
    row += first;
    return row < rows ? row : row - rows;
}

TermCell& cell(uint32_t r, uint32_t c) {
    return g_cells[static_cast<size_t>(storage_row(r, g_first_row, g_grid_rows)) * g_grid_cols + c];
}
bool     g_cur_enabled = false;
bool     g_cur_visible = false;
uint32_t g_cur_col = 0;
uint32_t g_cur_row = 0;
bool     g_cur_drawn_on = false;
uint32_t g_cur_drawn_col = 0;
uint32_t g_cur_drawn_row = 0;
constexpr uint64_t kBlinkTicks = 50; // 500 ms
constexpr uint32_t kBlinks = 20;     // then the cursor stays on until the next output
uint64_t g_cur_blink_at = 0;         // next change in ticks, 0 = not set yet
uint32_t g_cur_blinks = 0;

uint8_t rgb_to_idx(uint32_t rgb, bool is_fg) {
    if (is_fg && rgb == kDefaultFg) return 8u;
    if (!is_fg && rgb == kDefaultBg) return 8u;
    for (uint8_t i = 0; i < 8u; ++i) {
        if (kAnsiColors[i] == rgb) return i;
    }
    return 8u;
}

uint32_t idx_to_rgb(uint8_t idx, bool is_fg) {
    if (idx < 8u) return kAnsiColors[idx];
    return is_fg ? kDefaultFg : kDefaultBg;
}

void grid_clear_all() {
    g_first_row = 0;
    for (uint32_t r = 0; r < g_grid_rows; ++r) {
        for (uint32_t c = 0; c < g_grid_cols; ++c) {
            cell(r, c) = TermCell{kBlankCell, 8u, 8u};
        }
        g_row_drawn[r] = 0;
        g_row_dirty_min[r] = kDirtyNone;
        g_row_dirty_max[r] = 0;
    }
}

bool grid_alloc(uint32_t cols, uint32_t rows) {
    usr::free(g_cells);
    usr::free(g_row_drawn);
    usr::free(g_row_dirty_min);
    usr::free(g_row_dirty_max);
    g_cells = static_cast<TermCell*>(usr::malloc(sizeof(TermCell) * cols * rows));
    g_row_drawn = static_cast<uint16_t*>(usr::malloc(sizeof(uint16_t) * rows));
    g_row_dirty_min = static_cast<uint16_t*>(usr::malloc(sizeof(uint16_t) * rows));
    g_row_dirty_max = static_cast<uint16_t*>(usr::malloc(sizeof(uint16_t) * rows));
    if (!g_cells || !g_row_drawn || !g_row_dirty_min || !g_row_dirty_max) {
        g_grid_cols = g_grid_rows = 0;
        return false;
    }
    g_grid_cols = cols;
    g_grid_rows = rows;
    grid_clear_all();
    return true;
}

// Keeps the cells that fit, with the cursor in view.
bool grid_resize(uint32_t cols, uint32_t rows) {
    if (cols == g_grid_cols && rows == g_grid_rows) return true;
    TermCell* const old = g_cells;
    const uint32_t had_cols = g_grid_cols, had_rows = g_grid_rows, had_first = g_first_row;
    const uint32_t first = g_cur_row < rows ? 0u : g_cur_row + 1u - rows;
    g_cells = nullptr;
    const bool ok = grid_alloc(cols, rows);
    for (uint32_t r = 0; ok && r < rows && first + r < had_rows; ++r) {
        const size_t src = storage_row(first + r, had_first, had_rows);
        for (uint32_t c = 0; c < cols && c < had_cols; ++c) cell(r, c) = old[src * had_cols + c];
    }
    usr::free(old);
    g_cur_row -= first;
    return ok;
}

bool drm_call(abi::IoRing& ring, uint32_t shm_id, char* shm_buf,
              const abi::DrmReq& req, abi::DrmResp* resp_out) {
    if (g_drm_fd < 0) return false;
    const auto* rb = reinterpret_cast<const uint8_t*>(&req);
    for (size_t i = 0; i < sizeof(req); ++i) shm_buf[i] = static_cast<char>(rb[i]);
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g_drm_fd),
                                0, sizeof(req), 0, 32);
    wr.flags = abi::kSqeFlagShm;
    wr.aux[0] = shm_id;
    int32_t wres = abi::kErrAgain;
    while (wres == abi::kErrAgain) wres = usr::ring_call(ring, wr);
    if (wres < 0) return false;
    if (!resp_out) return true;
    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(g_drm_fd),
                                0, sizeof(abi::DrmResp), 0, 33);
    rd.flags = abi::kSqeFlagShm;
    rd.aux[0] = shm_id;
    int32_t rres = abi::kErrAgain;
    while (rres == abi::kErrAgain) rres = usr::ring_call(ring, rd);
    if (rres < static_cast<int32_t>(sizeof(abi::DrmResp))) return false;
    auto* db = reinterpret_cast<uint8_t*>(resp_out);
    for (size_t i = 0; i < sizeof(abi::DrmResp); ++i) db[i] = static_cast<uint8_t>(shm_buf[i]);
    return resp_out->status == 0;
}

// Submits the command stream that follows the request in shared memory and waits for it.
bool drm_submit(abi::IoRing& ring, uint32_t shm_id, char* shm_buf, size_t cs_bytes) {
    if (g_drm_fd < 0 || cs_bytes == 0) return false;
    abi::DrmReq req{};
    req.op = static_cast<uint32_t>(abi::DrmOp::kCsSubmit);
    req.cs_bytes = static_cast<uint32_t>(cs_bytes);
    __builtin_memcpy(shm_buf, &req, sizeof(req));
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g_drm_fd),
                                0, static_cast<uint32_t>(sizeof(req) + cs_bytes), 0, 34);
    wr.flags = abi::kSqeFlagShm;
    wr.aux[0] = shm_id;
    int32_t r = abi::kErrAgain;
    while (r == abi::kErrAgain) r = usr::ring_call(ring, wr);
    if (r < 0) return false;
    // Synchronize on GPU fence by reading the DrmResp completion packet.
    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(g_drm_fd),
                                0, sizeof(abi::DrmResp), 0, 35);
    rd.flags = abi::kSqeFlagShm;
    rd.aux[0] = shm_id;
    int32_t rr = abi::kErrAgain;
    while (rr == abi::kErrAgain) rr = usr::ring_call(ring, rd);
    if (rr < static_cast<int32_t>(sizeof(abi::DrmResp))) return false;
    abi::DrmResp resp;
    __builtin_memcpy(&resp, shm_buf, sizeof(resp));
    return resp.status == 0;
}

bool drm_submit_cs(abi::IoRing& ring, uint32_t shm_id, char* shm_buf, const uint8_t* cs, size_t cs_bytes) {
    if (sizeof(abi::DrmReq) + cs_bytes > abi::kDrmShmMaxBytes) return false;
    __builtin_memcpy(shm_buf + sizeof(abi::DrmReq), cs, cs_bytes);
    return drm_submit(ring, shm_id, shm_buf, cs_bytes);
}

// Opens the status of the display server, which tells when it ends.
int32_t watch_display_server(abi::IoRing& ring, uint32_t shm_id, const char* text, const char* ctl) {
    const int32_t fd = usr::p9_open(ring, ctl, abi::kOpenRead);
    if (fd < 0) return -1;
    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, 1024u, 0, 38);
    rd.flags = abi::kSqeFlagShm;
    rd.aux[0] = shm_id;
    int32_t n = abi::kErrAgain;
    while (n == abi::kErrAgain) n = usr::ring_call(ring, rd);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 29));
    constexpr char kKey[] = " pid=";
    constexpr int32_t kLen = sizeof(kKey) - 1;
    for (int32_t i = 0; i + kLen < n; ++i) {
        if (__builtin_memcmp(text + i, kKey, kLen) != 0) continue;
        char path[32];
        size_t len = usr::append_str(path, 0, "/proc/");
        for (i += kLen; i < n && text[i] >= '0' && text[i] <= '9' && len < 20u; ++i) path[len++] = text[i];
        path[usr::append_str(path, len, "/status")] = '\0';
        return usr::p9_open(ring, path, abi::kOpenRead);
    }
    return -1;
}

// Creates the glyph atlas of the loaded font.
bool font_upload(abi::IoRing& ring, uint32_t shm_id, char* shm_buf) {
    const uint32_t rows = (g_font.count() + kAtlasCols - 1u) / kAtlasCols, row_bytes = kAtlasCols * g_font_h;
    abi::DrmReq gc{};
    gc.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    gc.flags = abi::kGemFlag2d;
    gc.width = kAtlasCols * kFontW;
    gc.height = rows * g_font_h;
    gc.fmt = static_cast<uint32_t>(abi::Fmt2d::kA1);
    abi::DrmResp gr{};
    if (rows == 0 || !drm_call(ring, shm_id, shm_buf, gc, &gr) || gr.handle == 0) return false;
    auto* cs = reinterpret_cast<uint8_t*>(shm_buf) + sizeof(abi::DrmReq);
    constexpr uint32_t kHeader = 8u * 4u;
    const uint32_t most = static_cast<uint32_t>(abi::kDrmShmMaxBytes - sizeof(abi::DrmReq) - kHeader) / row_bytes; // rows in a command
    for (uint32_t row = 0; row < rows; row += most) {
        const uint32_t n = rows - row < most ? rows - row : most, words = (kHeader + n * row_bytes) / 4u;
        const uint32_t hdr[8] = {abi::gpu_cmd_hdr(abi::GpuCmdOp::kTexWrite, static_cast<uint16_t>(words)), gr.handle,
                                 0, 0, 0, row * g_font_h, gc.width, n * g_font_h};
        for (uint32_t i = 0; i < 8u; ++i) abi::wr_le32(cs + i * 4u, hdr[i]);
        for (uint32_t i = 0; i < n * kAtlasCols; ++i) {
            const uint32_t glyph = row * kAtlasCols + i;
            for (uint32_t y = 0; y < g_font_h; ++y)
                cs[kHeader + (i / kAtlasCols * g_font_h + y) * kAtlasCols + i % kAtlasCols] = glyph < g_font.count() ? g_font.rows(glyph)[y] : 0;
        }
        if (!drm_submit(ring, shm_id, shm_buf, words * 4u)) return false;
    }
    g_font_atlas = gr.handle;
    return true;
}

// kText commands built in shared memory behind the request; a new one starts when the buffer is full.
class TextBatch {
    abi::IoRing& ring_;
    const uint32_t shm_id_;
    char* const shm_;
    uint8_t* const cs_;
    static constexpr size_t kCap = (abi::kDrmShmMaxBytes - sizeof(abi::DrmReq)) / 4u; // words
    size_t pos_ = 0, run_ = 0;
    uint32_t n_ = 0, fg_ = 0, bg_ = 0, x_ = 0, y_ = 0;

    void put(size_t at, uint32_t v) { abi::wr_le32(cs_ + at * 4u, v); }
    void end_run() {
        if (run_) put(run_ + 1u, n_);
        run_ = 0;
    }

public:
    TextBatch(abi::IoRing& ring, uint32_t shm_id, char* shm)
        : ring_(ring), shm_id_(shm_id), shm_(shm), cs_(reinterpret_cast<uint8_t*>(shm) + sizeof(abi::DrmReq)) {}

    void add(uint32_t col, uint32_t row, uint32_t glyph, uint32_t fg, uint32_t bg) {
        const bool joins = run_ && y_ == row && x_ == col && fg_ == fg && bg_ == bg;
        if (pos_ + (joins ? 1u : abi::kTextRunWords + 1u) > kCap) return flush(), add(col, row, glyph, fg, bg);
        if (!pos_) {
            const uint32_t h[abi::kTextWords] = {0, g_scanout_handle, g_font_atlas, abi::kTextBackground | abi::kTextCells, 0,
                                                 0, 0, g_grid_cols * kFontW, g_grid_rows * g_font_h, kFontW | g_font_h << 16};
            for (uint32_t v : h) put(pos_++, v);
        }
        if (!joins) {
            end_run();
            run_ = pos_, n_ = 0, fg_ = fg, bg_ = bg, y_ = row;
            put(pos_, col * kFontW | row * g_font_h << 16);
            put(pos_ + 2u, fg | 0xff000000u), put(pos_ + 3u, bg | 0xff000000u);
            pos_ += abi::kTextRunWords;
        }
        if (n_ & 1u) put(pos_ - 1u, abi::rd_le32(cs_ + (pos_ - 1u) * 4u) | glyph << 16);
        else put(pos_++, glyph);
        ++n_, x_ = col + 1u;
    }
    void flush() {
        end_run();
        if (!pos_) return;
        put(0, abi::gpu_cmd_hdr(abi::GpuCmdOp::kText, static_cast<uint16_t>(pos_)));
        (void)drm_submit(ring_, shm_id_, shm_, pos_ * 4u);
        pos_ = 0;
    }
};

// Draws the dirty cell spans of the RAM cell grid.
void term_flush(abi::IoRing& ring, uint32_t shm_id, char* shm_buf) {
    if (g_drm_fd < 0) return;

    const bool cur_on = g_cur_enabled && g_cur_visible && g_cur_row < g_grid_rows && g_cur_col < g_grid_cols;
    if (cur_on != g_cur_drawn_on ||
        (cur_on && (g_cur_row != g_cur_drawn_row || g_cur_col != g_cur_drawn_col))) {
        if (g_cur_drawn_on && g_cur_drawn_row < g_grid_rows) mark_dirty_col(g_cur_drawn_row, g_cur_drawn_col);
        if (cur_on && g_cur_row < g_grid_rows) mark_dirty_col(g_cur_row, g_cur_col);
        g_cur_drawn_on = cur_on;
        g_cur_drawn_row = g_cur_row;
        g_cur_drawn_col = g_cur_col;
    }

    TextBatch text(ring, shm_id, shm_buf);
    for (uint32_t r = 0; r < g_grid_rows; ++r) {
        const uint32_t lo = g_row_dirty_min[r];
        uint32_t hi = g_row_dirty_max[r];
        if (lo >= hi) continue;
        g_row_dirty_min[r] = kDirtyNone;
        g_row_dirty_max[r] = 0;
        if (hi > g_grid_cols) hi = g_grid_cols;

        const bool row_has_cur = cur_on && (r == g_cur_row);
        const uint32_t prev_drawn = g_row_drawn[r];

        // Find rightmost non-default cell within [lo, hi) so blank regions beyond prev_drawn are skipped.
        uint32_t last_in_span = lo;
        for (uint32_t c = lo; c < hi; ++c) {
            if (cell(r, c).glyph != kBlankCell || cell(r, c).bg_idx != 8u || (row_has_cur && c == g_cur_col)) {
                last_in_span = c + 1u;
            }
        }
        const uint32_t clear_hi = hi < prev_drawn ? hi : prev_drawn;
        const uint32_t emit_hi = last_in_span > clear_hi ? last_in_span : clear_hi;

        for (uint32_t c = lo; c < emit_hi; ++c) {
            const TermCell& e = cell(r, c);
            const uint32_t fg = idx_to_rgb(e.fg_idx, true), bg = idx_to_rgb(e.bg_idx, false);
            const bool inverse = row_has_cur && c == g_cur_col;
            text.add(c, r, e.glyph, inverse ? bg : fg, inverse ? fg : bg);
        }

        if (last_in_span > prev_drawn) {
            g_row_drawn[r] = static_cast<uint16_t>(last_in_span);
        } else if (hi >= prev_drawn && last_in_span < prev_drawn) {
            uint32_t new_drawn = (last_in_span == lo) ? 0u : last_in_span;
            if (last_in_span == lo) {
                for (uint32_t c = lo; c > 0; --c) {
                    const uint32_t k = c - 1u;
                    if (cell(r, k).glyph != kBlankCell || cell(r, k).bg_idx != 8u || (row_has_cur && k == g_cur_col)) {
                        new_drawn = c;
                        break;
                    }
                }
            }
            g_row_drawn[r] = static_cast<uint16_t>(new_drawn);
        }
    }
    text.flush();
}

void erase_char(abi::IoRing& ring, uint32_t shm_id, char* shm_buf, uint32_t x, uint32_t y, uint32_t fg, uint32_t bg) {
    const uint32_t col = x / kFontW;
    const uint32_t row = y / g_font_h;
    if (row < g_grid_rows && col < g_grid_cols) {
        cell(row, col) = TermCell{kBlankCell, rgb_to_idx(fg, true), rgb_to_idx(bg, false)};
        mark_dirty_col(row, col);
        term_flush(ring, shm_id, shm_buf);
    }
}

void fb_fill_screen(abi::IoRing& ring, uint32_t shm_id, char* shm_buf) {
    uint8_t cs[7u * 4u];
    abi::wr_le32(cs + 0,  abi::gpu_cmd_hdr(abi::GpuCmdOp::kFillRect, 7u));
    abi::wr_le32(cs + 4,  g_scanout_handle);
    abi::wr_le32(cs + 8,  0u);
    abi::wr_le32(cs + 12, 0u);
    abi::wr_le32(cs + 16, g_grid_cols * kFontW);
    abi::wr_le32(cs + 20, g_grid_rows * g_font_h);
    abi::wr_le32(cs + 24, kDefaultBg);
    drm_submit_cs(ring, shm_id, shm_buf, cs, sizeof(cs));
}

void fb_clear_screen(abi::IoRing& ring, int32_t /*cfd*/, uint32_t shm_id, char* shm_buf) {
    grid_clear_all();
    fb_fill_screen(ring, shm_id, shm_buf);
}

// Scrolls the grid only: several lines of output are drawn by one flush.
void grid_scroll_line() {
    if (!g_grid_rows) return;
    if (++g_first_row == g_grid_rows) g_first_row = 0;
    const uint32_t bot = g_grid_rows - 1u;
    for (uint32_t c = 0; c < g_grid_cols; ++c) cell(bot, c) = TermCell{kBlankCell, 8u, 8u};
    for (uint32_t r = 0; r < g_grid_rows; ++r) mark_dirty_row(r);
}

void term_write(abi::IoRing& ring, int32_t cfd, int32_t /*dfd*/, uint32_t shm_id, char* shm_buf,
                uint32_t width, uint32_t height, uint32_t /*pitch*/, TermState& ts, const char* s) {
    const uint32_t last_y = g_grid_rows ? (g_grid_rows - 1u) * g_font_h : 0u;
    auto scroll_if_bottom = [&]() {
        if (ts.cy + g_font_h > height) {
            grid_scroll_line();
            ts.cx = 0;
            ts.cy = last_y;
        }
    };
    auto put = [&](uint32_t c) {
        if (utf8::is_control(c)) return;
        const uint32_t cells = ts.columns.feed(c);
        if (ts.columns.joined()) {
            if (cells != 0 && ts.last && ts.cx + kFontW <= width) { // the picture before becomes wide
                if (ts.last_col + 1u < g_grid_cols) {
                    const TermCell& first = cell(ts.last_row, ts.last_col);
                    cell(ts.last_row, ts.last_col + 1u) = TermCell{kBlankCell, first.fg_idx, first.bg_idx};
                    mark_dirty_col(ts.last_row, ts.last_col + 1u);
                }
                ts.cx += kFontW;
            }
            const uint32_t glyph = ts.last ? g_font.find(ts.last, c) : usr::PsfFont::kNoGlyph;
            if (glyph != usr::PsfFont::kNoGlyph) cell(ts.last_row, ts.last_col).glyph = static_cast<uint16_t>(glyph), mark_dirty_col(ts.last_row, ts.last_col);
            return;
        }
        if (ts.cx + cells * kFontW > width) {
            ts.cx = 0;
            ts.cy += g_font_h;
            scroll_if_bottom();
        }
        const uint32_t col = ts.cx / kFontW, row = ts.cy / g_font_h;
        ts.cx += cells * kFontW;
        ts.last = 0;
        if (row >= g_grid_rows || col + cells > g_grid_cols) return;
        cell(row, col) = TermCell{glyph_cell(c), rgb_to_idx(ts.fg, true), rgb_to_idx(ts.bg, false)};
        if (cells == 2) cell(row, col + 1u) = TermCell{kBlankCell, cell(row, col).fg_idx, cell(row, col).bg_idx};
        mark_dirty_span(row, col, col + cells);
        ts.last = c, ts.last_row = row, ts.last_col = col;
    };
    for (size_t i = 0; s[i] != '\0'; ++i) {
        const char ch = s[i];
        if (!utf8::is_tail(ch)) ts.text.flush(put);
        if (static_cast<uint8_t>(ch) < ' ') ts.last = 0, ts.columns = {};
        if (ts.esc == TermState::EscState::kEsc) {
            if (ch == '[') {
                ts.esc = TermState::EscState::kCsi;
                ts.nparams = 0;
                ts.cur_param = 0;
                ts.has_param = false;
                ts.private_csi = false;
            } else {
                ts.esc = TermState::EscState::kNormal;
            }
            continue;
        }
        if (ts.esc == TermState::EscState::kCsi) {
            if (ch == '?' && ts.nparams == 0 && !ts.has_param) {
                ts.private_csi = true;
                continue;
            }
            if (ch >= '0' && ch <= '9') {
                ts.cur_param = ts.cur_param * 10u + static_cast<uint32_t>(ch - '0');
                ts.has_param = true;
                continue;
            }
            if (ch == ';') {
                if (ts.nparams < 4) ts.params[ts.nparams++] = ts.has_param ? ts.cur_param : 0u;
                ts.cur_param = 0;
                ts.has_param = false;
                continue;
            }
            if (ts.has_param && ts.nparams < 4) ts.params[ts.nparams++] = ts.cur_param;
            ts.esc = TermState::EscState::kNormal;
            if (ts.private_csi) continue;
            if (ch == 'm') {
                if (ts.nparams == 0) {
                    ts.fg = kDefaultFg;
                    ts.bg = kDefaultBg;
                } else {
                    for (size_t p = 0; p < ts.nparams; ++p) {
                        const uint32_t code = ts.params[p];
                        if (code == 0) { ts.fg = kDefaultFg; ts.bg = kDefaultBg; }
                        else if (code >= 30 && code <= 37) { ts.fg = kAnsiColors[code - 30]; }
                        else if (code == 39) { ts.fg = kDefaultFg; }
                        else if (code >= 40 && code <= 47) { ts.bg = kAnsiColors[code - 40]; }
                        else if (code == 49) { ts.bg = kDefaultBg; }
                        else if (code >= 90 && code <= 97) { ts.fg = kAnsiColors[code - 90]; }
                    }
                }
            } else if (ch == 'H' || ch == 'f') {
                uint32_t row = (ts.nparams >= 1 && ts.params[0] > 0) ? ts.params[0] - 1u : 0u;
                uint32_t col = (ts.nparams >= 2 && ts.params[1] > 0) ? ts.params[1] - 1u : 0u;
                if (row > 65535u) row = 65535u;
                if (col > 65535u) col = 65535u;
                ts.cx = col * kFontW;
                ts.cy = row * g_font_h;
                if (ts.cx + kFontW > width) ts.cx = (width >= kFontW) ? (width - kFontW) : 0u;
                if (ts.cy + g_font_h > height) ts.cy = last_y;
            } else if (ch == 'A') {
                uint32_t n = (ts.nparams >= 1 && ts.params[0] > 0) ? ts.params[0] : 1u;
                if (n > 65535u) n = 65535u;
                ts.cy = (ts.cy >= n * g_font_h) ? (ts.cy - n * g_font_h) : 0u;
            } else if (ch == 'B') {
                uint32_t n = (ts.nparams >= 1 && ts.params[0] > 0) ? ts.params[0] : 1u;
                if (n > 65535u) n = 65535u;
                const uint32_t step = n * g_font_h;
                ts.cy = (ts.cy > last_y || step >= last_y - ts.cy) ? last_y : (ts.cy + step);
            } else if (ch == 'C') {
                uint32_t n = (ts.nparams >= 1 && ts.params[0] > 0) ? ts.params[0] : 1u;
                if (n > 65535u) n = 65535u;
                const uint32_t max_x = (width >= kFontW) ? (width - kFontW) : 0u;
                const uint32_t step = n * kFontW;
                ts.cx = (ts.cx > max_x || step >= max_x - ts.cx) ? max_x : (ts.cx + step);
            } else if (ch == 'D') {
                uint32_t n = (ts.nparams >= 1 && ts.params[0] > 0) ? ts.params[0] : 1u;
                if (n > 65535u) n = 65535u;
                ts.cx = (ts.cx >= n * kFontW) ? (ts.cx - n * kFontW) : 0u;
            } else if (ch == 'J') {
                const uint32_t mode = (ts.nparams >= 1) ? ts.params[0] : 0u;
                if (mode == 2) {
                    fb_clear_screen(ring, cfd, shm_id, shm_buf);
                    ts.cx = 0;
                    ts.cy = 0;
                }
            } else if (ch == 'K') {
                const uint32_t row = ts.cy / g_font_h;
                if (row < g_grid_rows) {
                    const uint32_t start_col = ts.cx / kFontW;
                    for (uint32_t col = start_col; col < g_grid_cols; ++col) {
                        cell(row, col) = TermCell{kBlankCell, 8u, 8u};
                    }
                    mark_dirty_span(row, start_col, g_grid_cols);
                }
            }
            continue;
        }
        if (ch == '\x1b') {
            ts.esc = TermState::EscState::kEsc;
            continue;
        }
        if (ch == '\b') {
            if (ts.cx >= kFontW) ts.cx -= kFontW;
            continue;
        }
        if (ch == '\r') {
            ts.cx = 0;
            continue;
        }
        if (ch == '\n') {
            ts.cx = 0;
            ts.cy += g_font_h;
            scroll_if_bottom();
            continue;
        }
        if (ch == '\t') {
            ts.cx = (ts.cx / kFontW / 8u + 1u) * 8u * kFontW;
            if (ts.cx + kFontW > width) ts.cx = (width >= kFontW) ? (width - kFontW) : 0u;
            continue;
        }
        ts.text.feed(ch, put);
    }
    g_cur_col = ts.cx / kFontW;
    g_cur_row = ts.cy / g_font_h;
    if (g_cur_enabled) {
        g_cur_visible = true;
        g_cur_blink_at = 0;
        g_cur_blinks = 0;
    }
    term_flush(ring, shm_id, shm_buf);
}

inline void close_fd(abi::IoRing& ring, int32_t fd) {
    if (fd >= 0) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 29));
    }
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);

    const int32_t shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, abi::kDrmShmMaxBytes, 0, 1));
    char* shm_buf = shm_id > 0 ? reinterpret_cast<char*>(usr::shm_map(ring, static_cast<uint32_t>(shm_id), abi::kDrmShmMaxBytes)) : nullptr;
    if (!shm_buf) {
        usr::queue_exit(ring, 1);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Read /proc/args to detect "--once" (self-test mode) vs interactive GUI loop.
    bool once_mode = false, login = false; // --login: asks who it is instead of starting a shell of its own user
    {
        const int32_t afd = usr::p9_open(ring, "/proc/args", abi::kOpenRead);
        if (afd >= 0) {
            char abuf[128]{};
            const int32_t an = usr::p9_read(ring, afd, abuf, sizeof(abuf) - 1);
            close_fd(ring, afd);
            if (an > 0) {
                abuf[an] = '\0';
                for (int32_t i = 0; i + 6 < an; ++i) login |= __builtin_memcmp(abuf + i, "--login", 7) == 0;
                for (int32_t i = 0; i + 5 < an; ++i) {
                    if (abuf[i] == '-' && abuf[i + 1] == '-' && abuf[i + 2] == 'o' &&
                        abuf[i + 3] == 'n' && abuf[i + 4] == 'c' && abuf[i + 5] == 'e') {
                        once_mode = true;
                        break;
                    }
                }
            }
        }
    }

    auto open_wait = [&](const char* path, uint32_t flags, int max_tries) -> int32_t {
        int32_t fd = abi::kErrNoEnt;
        for (int tries = 0; tries < max_tries && fd < 0; ++tries) {
            fd = usr::p9_open(ring, path, flags);
            while (fd == abi::kErrAgain) fd = usr::p9_open(ring, path, flags);
            if (fd < 0) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 18));
            }
        }
        return fd;
    };

    const usr::GpuPaths card(usr::gpu_card(ring));
    char fb_ctl[40], fb_data[40];
    const int32_t cfd = open_wait(card.fb_node(fb_ctl, "ctl"), abi::kOpenRead | abi::kOpenWrite, 200);
    const int32_t dfd = open_wait(card.fb_node(fb_data, "data"), abi::kOpenRead | abi::kOpenWrite, 200);
    g_drm_fd = open_wait(card.drm, abi::kOpenRead | abi::kOpenWrite, 200);
    if (cfd < 0 || dfd < 0 || g_drm_fd < 0) {
        usr::queue_exit(ring, 2);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Query display resources & bind primary scanout GEM BO via the DRM device.
    uint32_t width = 320, height = 200, pitch = 1280, depth = 32, screen_fmt = 0;
    bool drm_ok = false;
    bool watch_modes = false;
    uint64_t mode_at = 0;
    auto show_surface = [&] {
        g_scanout_handle = abi::kDrmHandleScanout;
        watch_modes = false;
        abi::DrmReq q{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kGetResources);
        abi::DrmResp r{};
        if (drm_call(ring, static_cast<uint32_t>(shm_id), shm_buf, q, &r) &&
            r.width > 0 && r.height > 0 && (r.caps & abi::kDrmCap2dAccel) != 0u) {
            watch_modes = (r.caps & abi::kDrmCapModeset) != 0u;
            width = r.width;
            height = r.height;
            screen_fmt = r.shm_id;
            depth = r.shm_id == static_cast<uint32_t>(abi::Fmt2d::kXrgb1555) ? 15u : r.bpp >= 8u ? r.bpp : 32u;
            const uint32_t px = r.bpp >= 8u ? r.bpp / 8u : 4u; // bytes of a screen pixel
            pitch = (r.pitch >= width * px) ? r.pitch : (width * px);
            // On small fixed displays, use the implicit scanout for text.
            // Leave the front BO available for a fullscreen GL page flip.
            if (!watch_modes && (r.caps & abi::kDrmCapHwScanout) &&
                (r.caps & abi::kDrmCap3dAccel) && r.size < uint64_t{pitch} * height * 4u) {
                drm_ok = true;
                return;
            }
            abi::DrmReq gc{};
            gc.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
            gc.flags = abi::kGemFlagScanout | abi::kGemFlagVram;
            gc.width = width;
            gc.height = height;
            gc.bpp = 32;
            if (r.shm_id != static_cast<uint32_t>(abi::Fmt2d::kXrgb8888)) gc.fmt = r.shm_id; // the screen's format, to be shown
            abi::DrmResp gr{};
            if (drm_call(ring, static_cast<uint32_t>(shm_id), shm_buf, gc, &gr) && gr.handle != 0) {
                g_scanout_handle = gr.handle;
                abi::DrmReq ms{};
                ms.op = static_cast<uint32_t>(abi::DrmOp::kModeSetCrtc);
                ms.handle = g_scanout_handle;
                ms.width = width;
                ms.height = height;
                abi::DrmResp mr{};
                drm_ok = drm_call(ring, static_cast<uint32_t>(shm_id), shm_buf, ms, &mr);
            }
        }
    };
    show_surface();
    usr::init_heap(&ring);
    const bool font_loaded = g_font.load(ring);
    if (font_loaded) g_font_h = g_font.height();
    if (!grid_alloc(width / kFontW, height / g_font_h)) {
        usr::queue_exit(ring, 4);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    const bool atlas_ok = font_upload(ring, static_cast<uint32_t>(shm_id), shm_buf);

    // Clear framebuffer via DRM 2D FillRect command stream.
    fb_clear_screen(ring, cfd, static_cast<uint32_t>(shm_id), shm_buf);

    constexpr uint32_t kFg = kDefaultFg;
    constexpr uint32_t kBg = kDefaultBg;
    TermState ts{};
    char bar[80]{};
    auto update_bar = [&] {
        size_t old = usr::cstr_len(bar);
        if (old > g_grid_cols) old = g_grid_cols;
        const size_t bp = usr::fmt_buf(bar, " krnl term | %ux%ux%u | ANSI/VT100 ", width, height, depth);
        for (size_t i = 0; i < bp && i < g_grid_cols; ++i) cell(0, i) = TermCell{glyph_cell(static_cast<uint8_t>(bar[i])), 0u, 6u};
        for (size_t i = bp; i < old; ++i) cell(0, i) = TermCell{kBlankCell, 8u, 8u};
        mark_dirty_span(0u, 0u, static_cast<uint32_t>(bp > old ? bp : old));
    };
    if (!once_mode) {
        g_cur_enabled = true;
        g_cur_visible = true;
        update_bar();
        term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts, "\n");
    } else {
        g_cur_enabled = false;
        g_cur_visible = false;
        term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts,
                   "KRNL TERM\n$ ");
    }

    int32_t kfd = open_wait("/dev/kbd", abi::kOpenRead, 200);
    int32_t mfd = open_wait("/dev/mouse", abi::kOpenRead, 50);
    // A pseudo-terminal of its own: another term gets its own shell, and the shell a hangup when term ends
    const int32_t pty_ctl = open_wait("/dev/pts/ptmx", abi::kOpenRead | abi::kOpenWrite, 100);
    uint32_t pty_idx = ~0u;
    if (pty_ctl >= 0) {
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(pty_ctl), 0, 32, 0, 19);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = static_cast<uint32_t>(shm_id);
        rd.offset = 512;
        int32_t n = abi::kErrAgain;
        while (n == abi::kErrAgain) n = usr::ring_call(ring, rd);
        if (n > 4 && usr::starts_with(shm_buf + 512, "pty=")) {
            pty_idx = 0;
            for (int32_t i = 4; i < n && shm_buf[512 + i] >= '0' && shm_buf[512 + i] <= '9'; ++i)
                pty_idx = pty_idx * 10u + static_cast<uint32_t>(shm_buf[512 + i] - '0');
        }
    }
    auto open_pty = [&](const char* leaf) -> int32_t {
        if (pty_idx == ~0u) return abi::kErrNoEnt;
        char path[40];
        (void)usr::fmt_buf(path, "/dev/pts/%u/%s", pty_idx, leaf);
        return open_wait(path, abi::kOpenRead | abi::kOpenWrite, 100);
    };
    const int32_t pty_m = open_pty("master");
    const int32_t pty_s = once_mode ? open_pty("slave") : -1;
    auto publish_size = [&] {
        if (pty_m < 0) return;
        const abi::TtyWindow window{static_cast<uint16_t>(g_grid_rows), static_cast<uint16_t>(g_grid_cols),
                                    static_cast<uint16_t>(width), static_cast<uint16_t>(height)};
        __builtin_memcpy(shm_buf, &window, sizeof(window));
        auto sq = usr::make_sqe(abi::OpCode::kTtyControl, static_cast<uint32_t>(pty_m), 0, sizeof(window),
                                static_cast<uint32_t>(abi::TtyControl::kSetWindow), 20);
        sq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        sq.aux[0] = static_cast<uint32_t>(shm_id);
        (void)usr::call_service(ring, sq);
    };
    if (!once_mode) publish_size();
    int32_t sh_pid = -1;
    if (!once_mode && pty_m >= 0) {
        static constexpr char kLoginArgs[] = "login -l";
        const char* const shell = login ? "login" : "sh";
        // Request the terminal's own capabilities explicitly. The default spawn mask drops kCapSuper.
        abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, ~0u, reinterpret_cast<uintptr_t>(shell),
                                    static_cast<uint32_t>(usr::cstr_len(shell)), 2u, 27);
        if (login) sp.aux[0] = reinterpret_cast<uintptr_t>(kLoginArgs), sp.aux[1] = sizeof(kLoginArgs) - 1;
        const int32_t slave = open_pty("slave");
        if (slave >= 0) {
            sp.op_flags |= abi::kSpawnTty;
            sp.offset = slave;
#ifdef KRNL_POSIX_SHELL
            sp.aux[2] = abi::spawn_stdio(slave, slave, slave);
#else
            char sh_args[48];
            sp.aux[0] = reinterpret_cast<uintptr_t>(sh_args);
            sp.aux[1] = usr::fmt_buf(sh_args, "sh --pty /dev/pts/%u/slave", pty_idx);
#endif
            sh_pid = usr::ring_call(ring, sp);
            close_fd(ring, slave);
        }
    }

    int32_t mx = static_cast<int32_t>(width / 2);
    int32_t my = static_cast<int32_t>(height / 2);
    bool cursor_drawn = false;
    bool running = true;

    auto str_eq = [](const char* a, const char* b) -> bool {
        while (*a && *b) { if (*a++ != *b++) return false; }
        return *a == '\0' && *b == '\0';
    };

    auto run_pty_cmd = [&](const char* cmd) {
        if (cmd[0] == '\0') {
            term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts, "$ ");
            return;
        }
        if (str_eq(cmd, "exit") || str_eq(cmd, "quit")) {
            running = false;
            return;
        }
        if (str_eq(cmd, "clear")) {
            term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts, "\x1b[2J\x1b[H$ ");
            return;
        }
        if (str_eq(cmd, "help")) {
            term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts,
                       "CMDS: HELP UNAME FREE LSPCI CAT CLEAR EXIT\n$ ");
            return;
        }
        if (str_eq(cmd, "uname")) {
            term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts,
                       "KRNL PLANB\n$ ");
            return;
        }
        const char* read_path = nullptr;
        if (str_eq(cmd, "free")) read_path = "/proc/meminfo";
        else if (str_eq(cmd, "lspci")) read_path = "/dev/pci";
        else if (usr::starts_with(cmd, "cat ") && cmd[4] != '\0') {
            read_path = cmd + 4;
        }
        if (read_path) {
            const int32_t rfd = usr::p9_open(ring, read_path, abi::kOpenRead);
            if (rfd >= 0) {
                // Read to the end at an advancing offset, copying each chunk out of the page term_write uses.
                constexpr uint32_t kChunk = 1024, kAt = 2048;
                static char fbuf[kChunk + 1];
                char last = '\n';
                for (uint64_t off = 0;;) {
                    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(rfd), 0, kChunk, 0, 3);
                    rd.flags = abi::kSqeFlagShm;
                    rd.aux[0] = static_cast<uint32_t>(shm_id);
                    rd.aux[1] = off;
                    rd.offset = kAt;
                    const int32_t fn = usr::ring_call(ring, rd);
                    if (fn <= 0) break;
                    const uint32_t lim = static_cast<uint32_t>(fn) < kChunk ? static_cast<uint32_t>(fn) : kChunk;
                    uint32_t n = 0;
                    while (n < lim && shm_buf[kAt + n] != '\0') {
                        fbuf[n] = shm_buf[kAt + n];
                        ++n;
                    }
                    fbuf[n] = '\0';
                    if (n > 0) {
                        term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts, fbuf);
                        last = fbuf[n - 1];
                    }
                    if (n < lim) break;
                    off += n;
                }
                close_fd(ring, rfd);
                if (last != '\n') {
                    term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts, "\n");
                }
            } else {
                term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts, "ENOENT\n");
            }
            term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts, "$ ");
            return;
        }
        term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts, "UNKNOWN\n$ ");
    };

    auto write_pty_key = [&](const char* bytes, uint32_t len) {
        if (pty_m < 0) return false;
        return usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(pty_m),
                                                 reinterpret_cast<uintptr_t>(bytes), len, 0, 25)) == static_cast<int32_t>(len);
    };
    auto write_key = [&](const abi::InputEvent& key) {
        if (const char* seq = usr::terminal_key_sequence(key))
            return write_pty_key(seq, usr::cstr_len(seq));
        if (!key.ascii) return false;
        const char ch = usr::terminal_ascii(key);
        if (once_mode) {
            if (ch == '\b' || ch == 127) {
                if (ts.cx >= kFontW) {
                    ts.cx -= kFontW;
                    erase_char(ring, static_cast<uint32_t>(shm_id), shm_buf, ts.cx, ts.cy, ts.fg, ts.bg);
                }
            } else {
                const char text[] = {ch, '\0'};
                term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts, text);
            }
        }
        return write_pty_key(&ch, 1);
    };

    auto key_is_held = [&](const abi::InputEvent& key) {
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(kfd), 0, sizeof(key), 0, 20);
        rd.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        rd.aux[0] = static_cast<uint32_t>(shm_id);
        rd.aux[1] = abi::kKbdHeldKeyOffset;
        int32_t n = abi::kErrAgain;
        while (n == abi::kErrAgain) n = usr::ring_call(ring, rd);
        if (n != sizeof(key)) return false;
        const auto& held = *reinterpret_cast<const abi::InputEvent*>(shm_buf);
        return held.type == key.type && held.code == key.code && held.ascii == key.ascii && held.mods == key.mods;
    };

    abi::InputEvent repeat_key{};
    uint64_t repeat_at = 0;
    auto poll_input_once = [&]() -> bool {
        bool pty_handled = false;
        if (kfd < 0) kfd = usr::p9_open(ring, "/dev/kbd", abi::kOpenRead);
        if (mfd < 0) mfd = usr::p9_open(ring, "/dev/mouse", abi::kOpenRead);
        if (kfd >= 0) {
            // Read the keyboard queue before checking the repeat deadline, including pending releases.
            const uint32_t key_bytes = once_mode ? 120 : 64 * sizeof(abi::InputEvent);
            abi::Sqe krd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(kfd), 0, key_bytes, 0, 20);
            krd.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply; // 0 means no events, not a full buffer
            krd.aux[0] = static_cast<uint32_t>(shm_id);
            int32_t kn = abi::kErrAgain;
            while (kn == abi::kErrAgain) kn = usr::ring_call(ring, krd);
            if (kn < 0) {
                close_fd(ring, kfd);
                kfd = -1;
                repeat_key = {};
            }
            if (kn > 0) {
                size_t n = static_cast<size_t>(kn) / sizeof(abi::InputEvent);
                if (n > 64u) n = 64u;
                abi::InputEvent local_evs[64];
                __builtin_memcpy(local_evs, shm_buf, n * sizeof(abi::InputEvent));
                for (size_t i = 0; i < n; ++i) {
                    const abi::InputEvent key = local_evs[i];
                    if (key.type == 0) break;
                    if (key.type != static_cast<uint16_t>(abi::InputEvType::kKey)) continue;
                    if (key.value == 0 && (key.code == repeat_key.code || key.mods != repeat_key.mods)) repeat_key = {};
                    if (key.value != 1) continue;

                    // A new press replaces the repeat key. Hardware repeat presses postpone the software timer.
                    repeat_key = {};
                    const bool sent = write_key(key);
                    const bool repeatable = key.ascii == '\b' || key.ascii >= ' ' || key.ascii == 0;
                    if (!once_mode && sent && repeatable && !(key.mods & (abi::kModCtrl | abi::kModAlt))) {
                        repeat_key = key;
                        repeat_at = 0;
                    }
                }
            }
        }
        if (!once_mode && sh_pid > 0 && pty_m >= 0) {
            // Consume one bounded batch per input poll. A full-screen update can be
            // tens of KiB. Each term_write repaints all the rows it touched.
            constexpr uint32_t capacity = abi::kDrmShmMaxBytes;
            abi::Sqe mrd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(pty_m), 0, capacity, 0, 28);
            mrd.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply; // idle: 0, so the cursor keeps blinking
            mrd.aux[0] = static_cast<uint32_t>(shm_id);
            int32_t pn = abi::kErrAgain;
            while (pn == abi::kErrAgain) pn = usr::ring_call(ring, mrd);
            if (pn > 0 && static_cast<uint32_t>(pn) <= capacity) {
                // CSI 2J and text submissions reuse shm_buf. Keep unread input
                // off the stack and ignore NUL padding inside a batch.
                static char pty_out[capacity + 1];
                size_t used = 0;
                for (int32_t k = 0; k < pn; ++k)
                    if (shm_buf[k]) pty_out[used++] = shm_buf[k];
                pty_out[used] = '\0';
                if (used)
                    term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf,
                               width, height, pitch, ts, pty_out);
            }
        }
        if (pty_s >= 0) {
            shm_buf[512] = '\0';
            abi::Sqe prd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(pty_s), 0, 120, 0, 26);
            prd.flags = abi::kSqeFlagShm;
            prd.aux[0] = static_cast<uint32_t>(shm_id);
            prd.offset = 512;
            int32_t pn = abi::kErrAgain;
            while (pn == abi::kErrAgain) pn = usr::ring_call(ring, prd);
            if (pn > 0 && shm_buf[512] != '\0') {
                char cmd[120]{};
                size_t cl = 0;
                while (cl + 1 < sizeof(cmd) && cl < static_cast<size_t>(pn) &&
                       shm_buf[512 + cl] != '\0' && shm_buf[512 + cl] != '\n' && shm_buf[512 + cl] != '\r') {
                    cmd[cl] = shm_buf[512 + cl];
                    ++cl;
                }
                cmd[cl] = '\0';
                run_pty_cmd(cmd);
                pty_handled = true;
            }
        }
        if (mfd >= 0) {
            for (size_t z = 0; z < 120; ++z) shm_buf[z] = 0;
            abi::Sqe mrd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(mfd), 0, 120, 0, 21);
            mrd.flags = abi::kSqeFlagShm;
            mrd.aux[0] = static_cast<uint32_t>(shm_id);
            int32_t mn = abi::kErrAgain;
            while (mn == abi::kErrAgain) mn = usr::ring_call(ring, mrd);
            if (mn < 0) close_fd(ring, mfd), mfd = -1;
            size_t mn_cnt = (mn > 0) ? (static_cast<size_t>(mn) / sizeof(abi::InputEvent)) : 0u;
            if (mn_cnt > 16u) mn_cnt = 16u;
            abi::InputEvent evs[16]{};
            if (mn_cnt > 0) __builtin_memcpy(evs, shm_buf, mn_cnt * sizeof(abi::InputEvent));
            if (mn_cnt > 0 && evs[0].type != 0) {
                auto drm_rect = [&](uint32_t rx, uint32_t ry, uint32_t rw, uint32_t rh, uint32_t rgb) {
                    uint8_t rcs[7u * 4u];
                    abi::wr_le32(rcs + 0,  abi::gpu_cmd_hdr(abi::GpuCmdOp::kFillRect, 7u));
                    abi::wr_le32(rcs + 4,  g_scanout_handle);
                    abi::wr_le32(rcs + 8,  rx);
                    abi::wr_le32(rcs + 12, ry);
                    abi::wr_le32(rcs + 16, rw);
                    abi::wr_le32(rcs + 20, rh);
                    abi::wr_le32(rcs + 24, rgb);
                    drm_submit_cs(ring, static_cast<uint32_t>(shm_id), shm_buf, rcs, sizeof(rcs));
                };
                if (cursor_drawn) {
                    drm_rect(static_cast<uint32_t>(mx), static_cast<uint32_t>(my), 4u, 4u, kBg);
                }
                const size_t n = mn_cnt;
                for (size_t i = 0; i < n; ++i) {
                    if (evs[i].type == 0) break;
                    if (evs[i].type == static_cast<uint16_t>(abi::InputEvType::kRel)) {
                        if (evs[i].code == 0) mx += evs[i].value;
                        else if (evs[i].code == 1) my += evs[i].value;
                    } else if (evs[i].type == static_cast<uint16_t>(abi::InputEvType::kAbs)) {
                        const int64_t at = evs[i].value;
                        if (evs[i].code == 0) mx = static_cast<int32_t>(at * static_cast<int32_t>(width) / 65536);
                        else if (evs[i].code == 1) my = static_cast<int32_t>(at * static_cast<int32_t>(height) / 65536);
                    }
                }
                if (mx < 0) mx = 0;
                if (my < 0) my = 0;
                if (mx + 4 >= static_cast<int32_t>(width)) mx = static_cast<int32_t>(width) - 5;
                if (my + 4 >= static_cast<int32_t>(height)) my = static_cast<int32_t>(height) - 5;
                drm_rect(static_cast<uint32_t>(mx), static_cast<uint32_t>(my), 4u, 4u, 0x00FFFFFFu);
                cursor_drawn = true;
            }
        }
        return pty_handled;
    };

    if (once_mode) {
        // Self-test: feed "uname\n" through the PTY master -> slave -> framebuffer render.
        bool pty_ok = true;
        if (pty_m >= 0 && pty_s >= 0) {
            static constexpr char kTestCmd[] = "uname\n";
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(pty_m),
                                               reinterpret_cast<uintptr_t>(kTestCmd), sizeof(kTestCmd) - 1, 0, 27));
            pty_ok = poll_input_once();
        } else {
            poll_input_once();
        }
        // Self-test ANSI/VT100 cursor positioning + SGR green color at row 3, col 1 (y=2*g_font_h, x=0).
        term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts,
                   "\x1b[3;1H\x1b[32mA\x1b[0m");
        // Whether the pixel i read from the screen is of a color 0x00RRGGBB, or the nearest one that 16 bits have
        const bool rgb565 = screen_fmt == static_cast<uint32_t>(abi::Fmt2d::kRgb565);
        auto screen_is = [&](uint32_t i, uint32_t rgb) -> bool {
            const auto* const at = reinterpret_cast<const uint8_t*>(shm_buf);
            if (rgb565) {
                auto ch = [](uint32_t v, uint32_t max) { return ((v & 0xffu) * max + 127u) / 255u; };
                return abi::rd_le16(at + i * 2u) == (ch(rgb >> 16, 31u) << 11 | ch(rgb >> 8, 63u) << 5 | ch(rgb, 31u));
            }
            const uint32_t px = abi::rd_le32(at + i * 4u);
            if (screen_fmt == static_cast<uint32_t>(abi::Fmt2d::kXbgr8888)) {
                return ((px & 0xff00u) | (px >> 16 & 0xffu) | (px & 0xffu) << 16) == rgb;
            }
            return (screen_fmt == static_cast<uint32_t>(abi::Fmt2d::kRgbx8888) ? px >> 8 : px & 0xffffffu) == rgb;
        };
        auto cell_has_color = [&](uint32_t y_base, uint32_t want_rgb) -> bool {
            for (uint32_t r = 0; r < g_font_h; ++r) {
                abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(dfd), 0, 32, 0, 22);
                rd.flags = abi::kSqeFlagShm;
                rd.aux[0] = static_cast<uint32_t>(shm_id);
                rd.aux[1] = (y_base + r) * pitch;
                int32_t n = abi::kErrAgain;
                while (n == abi::kErrAgain) n = usr::ring_call(ring, rd);
                if (n >= 32) {
                    for (uint32_t i = 0; i < 8; ++i)
                        if (screen_is(i, want_rgb)) return true;
                }
            }
            return false;
        };
        const bool fg_found = cell_has_color(0u, kFg);
        const bool ansi_ok  = cell_has_color(2u * g_font_h, kAnsiColors[2]);
        // A newline on the last row moves the green 'A' up and leaves the cursor at the bottom.
        term_write(ring, cfd, dfd, static_cast<uint32_t>(shm_id), shm_buf, width, height, pitch, ts,
                   "\x1b[9999;1H\n");
        const bool scroll_ok = cell_has_color(g_font_h, kAnsiColors[2]) && ts.cy + g_font_h == g_grid_rows * g_font_h;
        // Verify GEM SHM BO allocation + CPU zero-copy write + 2D Blit2d + PageFlip + GemClose.
        bool gem_blit_ok = false;
        if (drm_ok) {
            abi::DrmReq gc{};
            gc.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
            gc.flags = abi::kGemFlagShm;
            gc.width = 4;
            gc.height = 4;
            gc.bpp = 32;
            abi::DrmResp gr{};
            if (drm_call(ring, static_cast<uint32_t>(shm_id), shm_buf, gc, &gr) &&
                gr.handle != 0 && gr.shm_id != 0) {
                if (const uintptr_t gem_va = usr::shm_map(ring, gr.shm_id, 4096)) {
                    auto* gp = reinterpret_cast<volatile uint32_t*>(gem_va);
                    for (uint32_t i = 0; i < 16u; ++i) gp[i] = abi::cpu_to_le32(0x00AABBCCu);
                    uint8_t bcs[9u * 4u];
                    abi::wr_le32(bcs + 0,  abi::gpu_cmd_hdr(abi::GpuCmdOp::kBlit2d, 9u));
                    abi::wr_le32(bcs + 4,  g_scanout_handle);
                    abi::wr_le32(bcs + 8,  gr.handle);
                    abi::wr_le32(bcs + 12, 16u);
                    abi::wr_le32(bcs + 16, 0u);
                    abi::wr_le32(bcs + 20, 0u);
                    abi::wr_le32(bcs + 24, 0u);
                    abi::wr_le32(bcs + 28, 4u);
                    abi::wr_le32(bcs + 32, 4u);
                    drm_submit_cs(ring, static_cast<uint32_t>(shm_id), shm_buf, bcs, sizeof(bcs));

                    abi::DrmReq pf{};
                    pf.op = static_cast<uint32_t>(abi::DrmOp::kPageFlip);
                    pf.handle = g_scanout_handle;
                    abi::DrmResp pfr{};
                    const bool flip_ok = drm_call(ring, static_cast<uint32_t>(shm_id), shm_buf, pf, &pfr);

                    abi::Sqe brd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(dfd), 0, 16, 0, 36);
                    brd.flags = abi::kSqeFlagShm;
                    brd.aux[0] = static_cast<uint32_t>(shm_id);
                    brd.aux[1] = 16u * (rgb565 ? 2u : 4u);
                    int32_t bn = abi::kErrAgain;
                    while (bn == abi::kErrAgain) bn = usr::ring_call(ring, brd);
                    gem_blit_ok = flip_ok && bn >= 4 && screen_is(0, 0x00AABBCCu);
                    usr::shm_unmap(ring, gr.shm_id);
                }
                abi::DrmReq cl{};
                cl.op = static_cast<uint32_t>(abi::DrmOp::kGemClose);
                cl.handle = gr.handle;
                abi::DrmResp clr{};
                drm_call(ring, static_cast<uint32_t>(shm_id), shm_buf, cl, &clr);
            }
        }
        close_fd(ring, pty_s);
        close_fd(ring, pty_m);
        close_fd(ring, pty_ctl);
        close_fd(ring, kfd);
        close_fd(ring, mfd);
        close_fd(ring, g_drm_fd);
        close_fd(ring, dfd);
        close_fd(ring, cfd);
        struct Check {
            bool ok;
            const char* name;
        };
        const Check checks[] = {{font_loaded && g_font_h == 16u, " font"}, {atlas_ok, " atlas"}, {fg_found, " fg"},   {pty_ok, " pty"},
                                {ansi_ok, " ansi"}, {scroll_ok, " scroll"}, {drm_ok, " drm"}, {gem_blit_ok, " gem_blit"}};
        char msg[128];
        size_t mp = usr::append_str(msg, 0, "[term] --once failed:");
        bool all_ok = true;
        for (const Check& c : checks) {
            if (c.ok) continue;
            all_ok = false;
            mp = usr::append_str(msg, mp, c.name);
        }
        if (!all_ok) {
            msg[mp++] = '\n';
            const int32_t con = usr::p9_open(ring, "/dev/cons", abi::kOpenWrite);
            if (con >= 0) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(con),
                                                   reinterpret_cast<uintptr_t>(msg), static_cast<uint32_t>(mp), 0, 37));
                close_fd(ring, con);
            }
        }
        usr::queue_exit(ring, all_ok ? 0 : 3);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    int32_t gpu_status = watch_display_server(ring, static_cast<uint32_t>(shm_id), shm_buf, fb_ctl);
    bool gpu_gone = false;
    // The successor of a display server knows neither surface nor font: creates both and draws the cells again.
    auto reconnect = [&] {
        close_fd(ring, g_drm_fd);
        g_drm_fd = usr::p9_open(ring, card.drm, abi::kOpenRead | abi::kOpenWrite);
        if (g_drm_fd < 0) return;
        gpu_gone = false;
        gpu_status = watch_display_server(ring, static_cast<uint32_t>(shm_id), shm_buf, fb_ctl);
        show_surface();
        // Refresh the banner only if the first row still contains it and survives the resize.
        const uint32_t rows = height / g_font_h;
        bool have_bar = g_cur_row < rows;
        for (size_t i = 0; have_bar && i < g_grid_cols && bar[i]; ++i) {
            const auto& c = cell(0, i);
            have_bar = c.glyph == glyph_cell(static_cast<uint8_t>(bar[i])) && c.fg_idx == 0u && c.bg_idx == 6u;
        }
        if (!grid_resize(width / kFontW, rows)) {
            running = false;
            return;
        }
        publish_size();
        if (have_bar) update_bar();
        cursor_drawn = false;
        ts.cy = g_cur_row * g_font_h;
        ts.last = 0, ts.columns = {};
        if (ts.cx + kFontW > width) ts.cx = 0;
        g_cur_col = ts.cx / kFontW;
        (void)font_upload(ring, static_cast<uint32_t>(shm_id), shm_buf);
        fb_fill_screen(ring, static_cast<uint32_t>(shm_id), shm_buf);
        for (uint32_t r = 0; r < g_grid_rows; ++r) g_row_drawn[r] = 0, mark_dirty_row(r);
        term_flush(ring, static_cast<uint32_t>(shm_id), shm_buf);
    };
    const int32_t ticks_fd = usr::p9_open(ring, "/dev/ticks", abi::kOpenRead);
    int32_t sh_status = -1;
    if (sh_pid > 0) {
        char path[32];
        (void)usr::fmt_buf(path, "/proc/%u/status", static_cast<unsigned>(sh_pid));
        sh_status = usr::p9_open(ring, path, abi::kOpenRead);
    }
    while (running) {
        poll_input_once();
        if (gpu_gone) reconnect();
        if (sh_pid > 0) {
            const int32_t wr = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(sh_pid), 0, 0, 1u, 24));
            if (wr != abi::kErrAgain) {
                running = false;
                break;
            }
        }
        uint32_t wait_ms = gpu_gone || kfd < 0 || mfd < 0 || (sh_pid > 0 && sh_status < 0) ? 500 : abi::kPollForever;
        const bool blink = g_cur_enabled && g_cur_blinks < kBlinks;
        const bool check_mode = watch_modes && !gpu_gone;
        if (blink || repeat_key.type || check_mode) {
            uint64_t now = 0;
            if (usr::p9_read(ring, ticks_fd, &now, sizeof(now)) == sizeof(now)) {
                auto wake_at = [&](uint64_t deadline) {
                    const uint32_t ms = static_cast<uint32_t>(deadline - now) * kTickMs;
                    if (ms < wait_ms) wait_ms = ms;
                };
                if (check_mode) {
                    if (now >= mode_at) {
                        mode_at = now + 500 / kTickMs;
                        // A ctl modeset returns to the primary scanout.
                        abi::DrmReq q{};
                        q.op = static_cast<uint32_t>(abi::DrmOp::kGetResources);
                        abi::DrmResp r{};
                        if (drm_call(ring, static_cast<uint32_t>(shm_id), shm_buf, q, &r) &&
                            r.handle == abi::kDrmHandleScanout && r.width && r.height) {
                            const uint32_t px = r.bpp >= 8u ? r.bpp / 8u : 4u;
                            const uint32_t eff_pitch = (r.pitch >= r.width * px) ? r.pitch : (r.width * px);
                            if (width != r.width || height != r.height || pitch != eff_pitch || screen_fmt != r.shm_id) {
                                close_fd(ring, gpu_status);
                                gpu_status = -1;
                                gpu_gone = true;
                                continue;
                            }
                        }
                    }
                    wake_at(mode_at);
                }
                if (repeat_key.type) {
                    if (!repeat_at) {
                        repeat_at = now + kRepeatDelayTicks;
                    } else if (now >= repeat_at) {
                        // The service still sees releases that another reader consumed or a full queue dropped.
                        if (!key_is_held(repeat_key) || !write_key(repeat_key)) repeat_key = {};
                        repeat_at = now + kRepeatIntervalTicks;
                    }
                    if (repeat_key.type) wake_at(repeat_at);
                }
                if (blink) {
                    if (!g_cur_blink_at) g_cur_blink_at = now + kBlinkTicks;
                    if (now >= g_cur_blink_at) {
                        g_cur_blink_at = now + kBlinkTicks;
                        g_cur_visible = ++g_cur_blinks % 2u == 0;
                        term_flush(ring, static_cast<uint32_t>(shm_id), shm_buf);
                    }
                    wake_at(g_cur_blink_at);
                }
            } else {
                repeat_key = {};
            }
        }
        abi::PollFd fds[] = {{kfd, abi::kPollIn, 0}, {mfd, abi::kPollIn, 0}, {pty_m, abi::kPollIn, 0}, {sh_status, 0, 0},
                              {gpu_status, 0, 0}};
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kPoll, 0, reinterpret_cast<uintptr_t>(fds),
                                                 sizeof(fds) / sizeof(fds[0]), wait_ms, 23));
        if (fds[4].revents & abi::kPollHup) close_fd(ring, gpu_status), gpu_status = -1, gpu_gone = true;
    }
    close_fd(ring, ticks_fd);
    close_fd(ring, sh_status);
    close_fd(ring, gpu_status);
    close_fd(ring, pty_s);
    close_fd(ring, pty_m);
    close_fd(ring, pty_ctl);
    close_fd(ring, kfd);
    close_fd(ring, mfd);
    close_fd(ring, g_drm_fd);
    close_fd(ring, dfd);
    close_fd(ring, cfd);
    usr::queue_exit(ring, 0);
    abi::sys_ring_enter(&ring, 0);
    for (;;) {}
}
