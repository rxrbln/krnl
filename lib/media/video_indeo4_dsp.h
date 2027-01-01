// Indeo 4 (IV41) inverse transforms (Slant, Haar, identity), motion compensation, and wavelet synthesis
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/types.h"

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace media::indeo4_detail {

// ============================================================================
// 1D Slant & Haar building blocks
// ============================================================================

inline void slant_bfly(int32_t& a, int32_t& b) {
    const int32_t diff = a - b;
    a = a + b;
    b = diff;
}

// Orthogonal reflection (a = 1/2, b = 5/4) used by 4-point and 8-point inverse Slant.
inline void slant_reflect(int32_t& a, int32_t& b) {
    const int32_t na = ((a + b * 2 + 2) >> 2) + a;
    b = ((a * 2 - b + 2) >> 2) - b;
    a = na;
}

// Orthogonal reflection (a = 1/2, b = 7/8) for the 8-point Slant mid-band pair.
inline void slant_part4(int32_t& a, int32_t& b) {
    const int32_t na = b + ((a * 4 - b + 4) >> 3);
    b = a + ((-a - b * 4 + 4) >> 3);
    a = na;
}

inline void haar_bfly(int32_t a, int32_t b, int32_t& hi, int32_t& lo) {
    hi = (a + b) >> 1;
    lo = (a - b) >> 1;
}

template <bool RoundHalf>
inline int32_t slant_out(int32_t v) {
    if constexpr (RoundHalf) return (v + 1) >> 1;
    return v;
}

// Inverse 8-point Slant transform (Indeo 4 basis ordering: 0, 4, 2, 6, 1, 5, 3, 7 -> inputs s[0..7]).
template <bool RoundHalf, typename OutT>
inline void inv_slant8_1d(int32_t s0, int32_t s1, int32_t s2, int32_t s3,
                          int32_t s4, int32_t s5, int32_t s6, int32_t s7,
                          OutT& o0, OutT& o1, OutT& o2, OutT& o3,
                          OutT& o4, OutT& o5, OutT& o6, OutT& o7) {
    int32_t t0 = s0, t1 = s4, t2 = s6, t3 = s1;
    int32_t t4 = s3, t5 = s5, t6 = s7, t7 = s2;
    slant_part4(t3, t4);

    slant_bfly(t0, t4);
    slant_bfly(t1, t5);
    slant_bfly(t6, t2);
    slant_bfly(t3, t7);

    slant_bfly(t0, t1);
    slant_reflect(t3, t2);
    slant_bfly(t4, t5);
    slant_reflect(t7, t6);

    slant_bfly(t0, t3);
    slant_bfly(t1, t2);
    slant_bfly(t4, t7);
    slant_bfly(t5, t6);

    o0 = static_cast<OutT>(slant_out<RoundHalf>(t0));
    o1 = static_cast<OutT>(slant_out<RoundHalf>(t1));
    o2 = static_cast<OutT>(slant_out<RoundHalf>(t2));
    o3 = static_cast<OutT>(slant_out<RoundHalf>(t3));
    o4 = static_cast<OutT>(slant_out<RoundHalf>(t4));
    o5 = static_cast<OutT>(slant_out<RoundHalf>(t5));
    o6 = static_cast<OutT>(slant_out<RoundHalf>(t6));
    o7 = static_cast<OutT>(slant_out<RoundHalf>(t7));
}

template <bool RoundHalf, typename OutT>
inline void inv_slant4_1d(int32_t s0, int32_t s1, int32_t s2, int32_t s3,
                          OutT& o0, OutT& o1, OutT& o2, OutT& o3) {
    int32_t t0 = s0, t1 = s2, t2 = s3, t3 = s1;
    slant_bfly(t0, t1);
    slant_reflect(t3, t2);
    slant_bfly(t0, t3);
    slant_bfly(t1, t2);
    o0 = static_cast<OutT>(slant_out<RoundHalf>(t0));
    o1 = static_cast<OutT>(slant_out<RoundHalf>(t1));
    o2 = static_cast<OutT>(slant_out<RoundHalf>(t2));
    o3 = static_cast<OutT>(slant_out<RoundHalf>(t3));
}

template <typename OutT>
inline void inv_haar8_1d(int32_t s0, int32_t s1, int32_t s2, int32_t s3,
                         int32_t s4, int32_t s5, int32_t s6, int32_t s7,
                         OutT& o0, OutT& o1, OutT& o2, OutT& o3,
                         OutT& o4, OutT& o5, OutT& o6, OutT& o7) {
    int32_t t0, t1, t2, t3, t4, t5, t6, t7;
    haar_bfly(s0 * 2, s1 * 2, t0, t4);
    haar_bfly(t0, s2, t0, t2);
    haar_bfly(t4, s3, t4, t6);
    haar_bfly(t0, s4, t0, t1);
    haar_bfly(t2, s5, t2, t3);
    haar_bfly(t4, s6, t4, t5);
    haar_bfly(t6, s7, t6, t7);
    o0 = static_cast<OutT>(t0);
    o1 = static_cast<OutT>(t1);
    o2 = static_cast<OutT>(t2);
    o3 = static_cast<OutT>(t3);
    o4 = static_cast<OutT>(t4);
    o5 = static_cast<OutT>(t5);
    o6 = static_cast<OutT>(t6);
    o7 = static_cast<OutT>(t7);
}

template <typename OutT>
inline void inv_haar4_1d(int32_t s0, int32_t s1, int32_t s2, int32_t s3,
                         OutT& o0, OutT& o1, OutT& o2, OutT& o3) {
    int32_t a, b, d0, d1, d2, d3;
    haar_bfly(s0, s1, a, b);
    haar_bfly(a, s2, d0, d1);
    haar_bfly(b, s3, d2, d3);
    o0 = static_cast<OutT>(d0);
    o1 = static_cast<OutT>(d1);
    o2 = static_cast<OutT>(d2);
    o3 = static_cast<OutT>(d3);
}

// ============================================================================
// 2D / 1D / DC Block Transforms
// ============================================================================

enum class TransformKind : uint8_t {
    Invalid = 0,
    Haar8x8,
    Haar8x1Row,
    Haar1x8Col,
    Copy8x8,
    Slant8x8,
    Slant8x1Row,
    Slant1x8Col,
    Haar4x4,
    Haar4x1Row,
    Haar1x4Col,
    Slant4x4,
    Slant4x1Row,
    Slant1x4Col,
    Copy4x4,
};

struct TransformDesc {
    TransformKind kind;
    uint8_t blk_size; // 4 or 8
    bool is_2d;
};

// Indeo 4 transform ID mapping (0..17).
inline constexpr TransformDesc kTransformTable[18] = {
    {TransformKind::Haar8x8,     8, true},   // 0: 2D Haar 8x8
    {TransformKind::Haar8x1Row,  8, false},  // 1: 1D Row Haar 8x8
    {TransformKind::Haar1x8Col,  8, false},  // 2: 1D Col Haar 8x8
    {TransformKind::Copy8x8,     8, true},   // 3: Identity 8x8
    {TransformKind::Slant8x8,    8, true},   // 4: 2D Slant 8x8
    {TransformKind::Slant8x1Row, 8, true},   // 5: 1D Row Slant 8x8
    {TransformKind::Slant1x8Col, 8, true},   // 6: 1D Col Slant 8x8
    {TransformKind::Invalid,     8, true},   // 7: DCT 8x8 (reserved)
    {TransformKind::Invalid,     8, false},  // 8: Row DCT 8x8 (reserved)
    {TransformKind::Invalid,     8, false},  // 9: Col DCT 8x8 (reserved)
    {TransformKind::Haar4x4,     4, true},   // 10: 2D Haar 4x4
    {TransformKind::Slant4x4,    4, true},   // 11: 2D Slant 4x4
    {TransformKind::Copy4x4,     4, true},   // 12: Identity 4x4
    {TransformKind::Haar4x1Row,  4, false},  // 13: 1D Row Haar 4x4
    {TransformKind::Haar1x4Col,  4, false},  // 14: 1D Col Haar 4x4
    {TransformKind::Slant4x1Row, 4, false},  // 15: 1D Row Slant 4x4
    {TransformKind::Slant1x4Col, 4, false},  // 16: 1D Col Slant 4x4
    {TransformKind::Invalid,     4, true},   // 17: DCT 4x4 (reserved)
};

inline void apply_transform(TransformKind kind, const int32_t* in, int16_t* out, ptrdiff_t pitch,
                            const uint8_t* col_flags) {
    switch (kind) {
    case TransformKind::Slant8x8: {
        int32_t tmp[64];
        for (int c = 0; c < 8; ++c) {
            if (col_flags[c]) {
                inv_slant8_1d<false>(in[c], in[8 + c], in[16 + c], in[24 + c],
                                     in[32 + c], in[40 + c], in[48 + c], in[56 + c],
                                     tmp[c], tmp[8 + c], tmp[16 + c], tmp[24 + c],
                                     tmp[32 + c], tmp[40 + c], tmp[48 + c], tmp[56 + c]);
            } else {
                for (int r = 0; r < 8; ++r) tmp[r * 8 + c] = 0;
            }
        }
        for (int r = 0; r < 8; ++r) {
            const int32_t* s = tmp + r * 8;
            int16_t* d = out + r * pitch;
            if (!(s[0] | s[1] | s[2] | s[3] | s[4] | s[5] | s[6] | s[7])) {
                std::memset(d, 0, 8 * sizeof(int16_t));
            } else {
                inv_slant8_1d<true>(s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7],
                                    d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
            }
        }
        break;
    }
    case TransformKind::Slant8x1Row:
        for (int r = 0; r < 8; ++r) {
            const int32_t* s = in + r * 8;
            int16_t* d = out + r * pitch;
            if (!(s[0] | s[1] | s[2] | s[3] | s[4] | s[5] | s[6] | s[7])) {
                std::memset(d, 0, 8 * sizeof(int16_t));
            } else {
                inv_slant8_1d<true>(s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7],
                                    d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
            }
        }
        break;
    case TransformKind::Slant1x8Col:
        for (int c = 0; c < 8; ++c) {
            if (col_flags[c]) {
                inv_slant8_1d<true>(in[c], in[8 + c], in[16 + c], in[24 + c],
                                    in[32 + c], in[40 + c], in[48 + c], in[56 + c],
                                    out[0 * pitch + c], out[1 * pitch + c], out[2 * pitch + c], out[3 * pitch + c],
                                    out[4 * pitch + c], out[5 * pitch + c], out[6 * pitch + c], out[7 * pitch + c]);
            } else {
                for (int r = 0; r < 8; ++r) out[r * pitch + c] = 0;
            }
        }
        break;
    case TransformKind::Slant4x4: {
        int32_t tmp[16];
        for (int c = 0; c < 4; ++c) {
            if (col_flags[c]) {
                inv_slant4_1d<false>(in[c], in[4 + c], in[8 + c], in[12 + c],
                                     tmp[c], tmp[4 + c], tmp[8 + c], tmp[12 + c]);
            } else {
                for (int r = 0; r < 4; ++r) tmp[r * 4 + c] = 0;
            }
        }
        for (int r = 0; r < 4; ++r) {
            const int32_t* s = tmp + r * 4;
            int16_t* d = out + r * pitch;
            if (!(s[0] | s[1] | s[2] | s[3])) {
                std::memset(d, 0, 4 * sizeof(int16_t));
            } else {
                inv_slant4_1d<true>(s[0], s[1], s[2], s[3], d[0], d[1], d[2], d[3]);
            }
        }
        break;
    }
    case TransformKind::Slant4x1Row:
        for (int r = 0; r < 4; ++r) {
            const int32_t* s = in + r * 4;
            int16_t* d = out + r * pitch;
            if (!(s[0] | s[1] | s[2] | s[3])) {
                std::memset(d, 0, 4 * sizeof(int16_t));
            } else {
                inv_slant4_1d<true>(s[0], s[1], s[2], s[3], d[0], d[1], d[2], d[3]);
            }
        }
        break;
    case TransformKind::Slant1x4Col:
        for (int c = 0; c < 4; ++c) {
            if (col_flags[c]) {
                inv_slant4_1d<true>(in[c], in[4 + c], in[8 + c], in[12 + c],
                                    out[0 * pitch + c], out[1 * pitch + c], out[2 * pitch + c], out[3 * pitch + c]);
            } else {
                for (int r = 0; r < 4; ++r) out[r * pitch + c] = 0;
            }
        }
        break;
    case TransformKind::Haar8x8: {
        int32_t tmp[64];
        for (int c = 0; c < 8; ++c) {
            if (col_flags[c]) {
                const int sh = (c < 4) ? 1 : 0;
                inv_haar8_1d(in[c] << sh, in[8 + c] << sh, in[16 + c] << sh, in[24 + c] << sh,
                             in[32 + c], in[40 + c], in[48 + c], in[56 + c],
                             tmp[c], tmp[8 + c], tmp[16 + c], tmp[24 + c],
                             tmp[32 + c], tmp[40 + c], tmp[48 + c], tmp[56 + c]);
            } else {
                for (int r = 0; r < 8; ++r) tmp[r * 8 + c] = 0;
            }
        }
        for (int r = 0; r < 8; ++r) {
            const int32_t* s = tmp + r * 8;
            int16_t* d = out + r * pitch;
            if (!(s[0] | s[1] | s[2] | s[3] | s[4] | s[5] | s[6] | s[7])) {
                std::memset(d, 0, 8 * sizeof(int16_t));
            } else {
                inv_haar8_1d(s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7],
                             d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
            }
        }
        break;
    }
    case TransformKind::Haar8x1Row:
        for (int r = 0; r < 8; ++r) {
            const int32_t* s = in + r * 8;
            int16_t* d = out + r * pitch;
            if (!(s[0] | s[1] | s[2] | s[3] | s[4] | s[5] | s[6] | s[7])) {
                std::memset(d, 0, 8 * sizeof(int16_t));
            } else {
                inv_haar8_1d(s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7],
                             d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
            }
        }
        break;
    case TransformKind::Haar1x8Col:
        for (int c = 0; c < 8; ++c) {
            if (col_flags[c]) {
                inv_haar8_1d(in[c], in[8 + c], in[16 + c], in[24 + c],
                             in[32 + c], in[40 + c], in[48 + c], in[56 + c],
                             out[0 * pitch + c], out[1 * pitch + c], out[2 * pitch + c], out[3 * pitch + c],
                             out[4 * pitch + c], out[5 * pitch + c], out[6 * pitch + c], out[7 * pitch + c]);
            } else {
                for (int r = 0; r < 8; ++r) out[r * pitch + c] = 0;
            }
        }
        break;
    case TransformKind::Haar4x4: {
        int32_t tmp[16];
        for (int c = 0; c < 4; ++c) {
            if (col_flags[c]) {
                const int sh = (c < 2) ? 1 : 0;
                inv_haar4_1d(in[c] << sh, in[4 + c] << sh, in[8 + c], in[12 + c],
                             tmp[c], tmp[4 + c], tmp[8 + c], tmp[12 + c]);
            } else {
                for (int r = 0; r < 4; ++r) tmp[r * 4 + c] = 0;
            }
        }
        for (int r = 0; r < 4; ++r) {
            const int32_t* s = tmp + r * 4;
            int16_t* d = out + r * pitch;
            if (!(s[0] | s[1] | s[2] | s[3])) {
                std::memset(d, 0, 4 * sizeof(int16_t));
            } else {
                inv_haar4_1d(s[0], s[1], s[2], s[3], d[0], d[1], d[2], d[3]);
            }
        }
        break;
    }
    case TransformKind::Haar4x1Row:
        for (int r = 0; r < 4; ++r) {
            const int32_t* s = in + r * 4;
            int16_t* d = out + r * pitch;
            if (!(s[0] | s[1] | s[2] | s[3])) {
                std::memset(d, 0, 4 * sizeof(int16_t));
            } else {
                inv_haar4_1d(s[0], s[1], s[2], s[3], d[0], d[1], d[2], d[3]);
            }
        }
        break;
    case TransformKind::Haar1x4Col:
        for (int c = 0; c < 4; ++c) {
            if (col_flags[c]) {
                inv_haar4_1d(in[c], in[4 + c], in[8 + c], in[12 + c],
                             out[0 * pitch + c], out[1 * pitch + c], out[2 * pitch + c], out[3 * pitch + c]);
            } else {
                for (int r = 0; r < 4; ++r) out[r * pitch + c] = 0;
            }
        }
        break;
    case TransformKind::Copy8x8:
        for (int r = 0; r < 8; ++r)
            for (int c = 0; c < 8; ++c)
                out[r * pitch + c] = static_cast<int16_t>(in[r * 8 + c]);
        break;
    case TransformKind::Copy4x4:
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                out[r * pitch + c] = static_cast<int16_t>(in[r * 4 + c]);
        break;
    default:
        break;
    }
}

inline void apply_dc_transform(TransformKind kind, int32_t dc_in, int16_t* out, ptrdiff_t pitch) {
    auto fill_2d = [&](int n, int16_t val) {
        for (int r = 0; r < n; ++r)
            for (int c = 0; c < n; ++c)
                out[r * pitch + c] = val;
    };
    auto fill_row = [&](int n, int16_t val) {
        for (int c = 0; c < n; ++c) out[c] = val;
        for (int r = 1; r < n; ++r) std::memset(out + r * pitch, 0, static_cast<size_t>(n) * sizeof(int16_t));
    };
    auto fill_col = [&](int n, int16_t val) {
        for (int r = 0; r < n; ++r) {
            std::memset(out + r * pitch, 0, static_cast<size_t>(n) * sizeof(int16_t));
            out[r * pitch] = val;
        }
    };
    auto fill_single = [&](int n, int16_t val) {
        for (int r = 0; r < n; ++r) std::memset(out + r * pitch, 0, static_cast<size_t>(n) * sizeof(int16_t));
        out[0] = val;
    };

    switch (kind) {
    case TransformKind::Haar8x8:     fill_2d(8, static_cast<int16_t>(dc_in >> 3)); break;
    case TransformKind::Haar8x1Row:  fill_row(8, static_cast<int16_t>(dc_in >> 2)); break;
    case TransformKind::Haar1x8Col:  fill_col(8, static_cast<int16_t>(dc_in >> 2)); break;
    case TransformKind::Haar4x4:     fill_2d(4, static_cast<int16_t>(dc_in >> 3)); break;
    case TransformKind::Haar4x1Row:  fill_row(4, static_cast<int16_t>(dc_in >> 2)); break;
    case TransformKind::Haar1x4Col:  fill_col(4, static_cast<int16_t>(dc_in >> 2)); break;
    case TransformKind::Slant8x8:    fill_2d(8, static_cast<int16_t>((dc_in + 1) >> 1)); break;
    case TransformKind::Slant8x1Row: fill_row(8, static_cast<int16_t>((dc_in + 1) >> 1)); break;
    case TransformKind::Slant1x8Col: fill_col(8, static_cast<int16_t>((dc_in + 1) >> 1)); break;
    case TransformKind::Slant4x4:    fill_2d(4, static_cast<int16_t>((dc_in + 1) >> 1)); break;
    case TransformKind::Slant4x1Row: fill_row(4, static_cast<int16_t>((dc_in + 1) >> 1)); break;
    case TransformKind::Slant1x4Col: fill_col(4, static_cast<int16_t>((dc_in + 1) >> 1)); break;
    case TransformKind::Copy8x8:     fill_single(8, static_cast<int16_t>(dc_in)); break;
    case TransformKind::Copy4x4:     fill_single(4, static_cast<int16_t>(dc_in)); break;
    default: break;
    }
}

// ============================================================================
// Motion Compensation (8x8 and 4x4, full-pel / half-pel / bidirectional)
// ============================================================================

template <int N, bool AddDelta>
inline void mc_block(int16_t* dst, ptrdiff_t dst_pitch,
                     const int16_t* ref, ptrdiff_t ref_pitch, int mc_mode) {
    for (int r = 0; r < N; ++r) {
        const int16_t* r0 = ref + r * ref_pitch;
        const int16_t* r1 = r0 + ref_pitch;
        int16_t* d = dst + r * dst_pitch;
        switch (mc_mode) {
        case 0:
            for (int c = 0; c < N; ++c) {
                const int16_t p = r0[c];
                d[c] = AddDelta ? static_cast<int16_t>(d[c] + p) : p;
            }
            break;
        case 1:
            for (int c = 0; c < N; ++c) {
                const int16_t p = static_cast<int16_t>((r0[c] + r0[c + 1]) >> 1);
                d[c] = AddDelta ? static_cast<int16_t>(d[c] + p) : p;
            }
            break;
        case 2:
            for (int c = 0; c < N; ++c) {
                const int16_t p = static_cast<int16_t>((r0[c] + r1[c]) >> 1);
                d[c] = AddDelta ? static_cast<int16_t>(d[c] + p) : p;
            }
            break;
        case 3:
            for (int c = 0; c < N; ++c) {
                const int16_t p = static_cast<int16_t>((r0[c] + r0[c + 1] + r1[c] + r1[c + 1]) >> 2);
                d[c] = AddDelta ? static_cast<int16_t>(d[c] + p) : p;
            }
            break;
        }
    }
}

template <int N, bool AddDelta>
inline void mc_block_bidir(int16_t* dst, ptrdiff_t pitch,
                           const int16_t* ref0, int mc0,
                           const int16_t* ref1, int mc1) {
    int16_t tmp[N * N];
    mc_block<N, false>(tmp, N, ref0, pitch, mc0);
    mc_block<N, true>(tmp, N, ref1, pitch, mc1);
    for (int r = 0; r < N; ++r) {
        for (int c = 0; c < N; ++c) {
            const int16_t avg = static_cast<int16_t>(tmp[r * N + c] >> 1);
            dst[r * pitch + c] = AddDelta ? static_cast<int16_t>(dst[r * pitch + c] + avg) : avg;
        }
    }
}

// ============================================================================
// Plane Output (Single-Band Copy & 4-Band 2D Haar Wavelet Synthesis)
// ============================================================================

inline void output_single_band(const int16_t* src, ptrdiff_t src_pitch,
                               uint8_t* dst, ptrdiff_t dst_pitch,
                               uint32_t width, uint32_t height) {
    for (uint32_t y = 0; y < height; ++y) {
        const int16_t* s = src + y * src_pitch;
        uint8_t* d = dst + y * dst_pitch;
        for (uint32_t x = 0; x < width; ++x)
            d[x] = clamp_u8(static_cast<int32_t>(s[x]) + 128);
    }
}

inline void recompose_haar_4band(const int16_t* b0, const int16_t* b1,
                                 const int16_t* b2, const int16_t* b3,
                                 ptrdiff_t band_pitch,
                                 uint8_t* dst, ptrdiff_t dst_pitch,
                                 uint32_t width, uint32_t height) {
    for (uint32_t y = 0; y + 1 < height; y += 2) {
        uint8_t* row0 = dst + y * dst_pitch;
        uint8_t* row1 = row0 + dst_pitch;
        for (uint32_t x = 0, i = 0; x + 1 < width; x += 2, ++i) {
            const int32_t s0 = b0[i], s1 = b1[i], s2 = b2[i], s3 = b3[i];
            row0[x + 0] = clamp_u8(((s0 + s1 + s2 + s3 + 2) >> 2) + 128);
            row0[x + 1] = clamp_u8(((s0 + s1 - s2 - s3 + 2) >> 2) + 128);
            row1[x + 0] = clamp_u8(((s0 - s1 + s2 - s3 + 2) >> 2) + 128);
            row1[x + 1] = clamp_u8(((s0 - s1 - s2 + s3 + 2) >> 2) + 128);
        }
        b0 += band_pitch;
        b1 += band_pitch;
        b2 += band_pitch;
        b3 += band_pitch;
    }
}

} // namespace media::indeo4_detail
