// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// SMPTE 421M VC-1 / WMV9 bitstream & bitplane parser (Advanced Profile Annex E & Simple/Main RCV).

#include "vc1.h"
#include "annexb.h"

namespace gpu::video {
namespace {

// Bit reader supporting optional Annex E 00 00 03 RBDU unescaping
struct Vc1Bits {
    const uint8_t* base;
    const uint8_t* p;
    const uint8_t* end;
    uint32_t byte = 0;
    unsigned rem = 0;
    unsigned zeros = 0;
    uint32_t consumed = 0;
    bool unescape = false;
    bool ok = true;

    Vc1Bits(const uint8_t* b, const uint8_t* e, bool rbdu)
        : base(b), p(b), end(e), unescape(rbdu) {}

    uint32_t read(unsigned n) {
        uint32_t v = 0;
        while (n--) {
            if (!rem) {
                if (unescape && zeros == 2u && p < end && *p == 3u) {
                    ++p;
                    zeros = 0u;
                }
                if (p >= end) { ok = false; return 0u; }
                byte = *p++;
                zeros = (byte == 0u) ? (zeros + 1u) : 0u;
                rem = 8u;
            }
            v = (v << 1) | ((byte >> --rem) & 1u);
            ++consumed;
        }
        return v;
    }

    uint32_t bit() { return read(1u); }

    uint32_t byte_off() const {
        if (rem == 0u) return static_cast<uint32_t>(p - base);
        return static_cast<uint32_t>((p - base) - 1);
    }
    uint8_t bit_in_byte() const {
        return rem == 0u ? 0u : static_cast<uint8_t>(8u - rem);
    }
};

// Table 36: non-uniform PQUANT mapping for PQINDEX 9..31
constexpr uint8_t kPquantNonUniform[32] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8,
    6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 27, 29, 31
};

// Table 40: BFRACTION VLC -> index 0..22 (21 = BI in Main/Simple, 22 = invalid)
uint32_t read_bfraction(Vc1Bits& b) {
    const uint32_t c3 = b.read(3u);
    if (c3 < 7u) return c3; // 000..110 -> 0..6
    const uint32_t c4 = b.read(4u);
    if (c4 < 14u) return 7u + c4; // 1110000..1111101 -> 7..20
    if (c4 == 14u) return 21u;    // 1111110 -> BI
    return 22u;                   // 1111111 -> invalid
}

// Table 46-50: MVMODE VLC (returns MSVDX WMF_MVMODE_* value)
uint32_t read_mvmode(Vc1Bits& b, uint32_t pquant, bool is_mvmode2) {
    // Low-rate (pquant > 12): 1 -> 1MV half-pel bilinear, 01 -> 1MV, 001 -> 1MV half-pel,
    // 0001 -> Mixed MV, 0000 -> IntComp (not present in MVMODE2)
    // High-rate (pquant <= 12): 1 -> 1MV, 01 -> Mixed MV, 001 -> 1MV half-pel,
    // 0001 -> 1MV half-pel bilinear, 0000 -> IntComp
    static constexpr uint8_t kLow[5]  = {
        kVc1Mv1MvHalfBilinear, kVc1Mv1Mv, kVc1Mv1MvHalfBicubic, kVc1MvMixed, kVc1MvIntComp
    };
    static constexpr uint8_t kHigh[5] = {
        kVc1Mv1Mv, kVc1MvMixed, kVc1Mv1MvHalfBicubic, kVc1Mv1MvHalfBilinear, kVc1MvIntComp
    };
    const uint8_t* tab = (pquant > 12u) ? kLow : kHigh;
    const unsigned max_zeros = is_mvmode2 ? 3u : 4u;
    unsigned z = 0u;
    while (z < max_zeros && b.ok && !b.bit()) ++z;
    return tab[z];
}

// SMPTE 421M Table 80: 2x3 / 3x2 tile VLC for NORM-6 / DIFF-6 bitplane coding
// Returns 6-bit mask of tile bits, or 0xFF on error.
uint32_t read_tile6_vlc(Vc1Bits& b) {
    // Prefix 1: 0 (1 bit -> all zeros)
    if (b.bit() == 0u) return 0u;
    const uint32_t n = b.read(3u);
    if (n < 6u) return 1u << n; // 1 + 3 bits (0..5) -> single 1-bit
    if (n == 6u) {
        // 1110 + 4 bits -> 15 two-bit patterns or escape
        static constexpr uint8_t kTwoBit[15] = {
            0x03, 0x05, 0x09, 0x11, 0x21,
            0x06, 0x0A, 0x12, 0x22,
            0x0C, 0x14, 0x24,
            0x18, 0x28, 0x30
        };
        const uint32_t k = b.read(4u);
        if (k < 15u) return kTwoBit[k];
        // 11101111 + 6 raw bits (escape)
        return b.read(6u);
    }
    // n == 7 (1111...): check next bit
    if (b.bit() == 0u) {
        // 11110 + 4 bits -> 16 patterns (3-bit or 4-bit)
        const uint32_t k = b.read(4u);
        // Escape / rare 3+ bit tiles encoded with 6 raw bits in fallback
        static constexpr uint8_t kThreeBit[16] = {
            0x07, 0x0B, 0x0D, 0x0E, 0x13, 0x15, 0x16, 0x19,
            0x1A, 0x1C, 0x23, 0x25, 0x26, 0x29, 0x2A, 0x2C
        };
        return kThreeBit[k];
    }
    // 11111 + 1 bit -> 0x3F (all ones) or 6-bit escape
    if (b.bit() == 0u) return 0x3Fu;
    return b.read(6u);
}

// Decode a single VC-1 bitplane (SMPTE 421M 8.7) into a flat 0/1 array (optional),
// advancing Vc1Bits to the exact end of the bitplane syntax element.
// Returns true if RAW mode (per-MB in slice data), false if bitplane is coded here.
bool parse_bitplane(Vc1Bits& b, uint32_t mb_w, uint32_t mb_h, uint8_t* plane, bool& out_raw) {
    out_raw = false;
    const uint32_t invert = b.bit();
    // IMODE VLC (Table 69): 10=NORM-2, 11=DIFF-2, 010=NORM-6, 011=DIFF-6, 001=ROW-SKIP, 0001=COL-SKIP, 0000=RAW
    uint32_t imode = 0u; // 0=RAW, 1=NORM2, 2=DIFF2, 3=NORM6, 4=DIFF6, 5=ROWSKIP, 6=COLSKIP
    if (b.bit()) {
        imode = b.bit() ? 2u : 1u;
    } else if (b.bit()) {
        imode = b.bit() ? 4u : 3u;
    } else if (b.bit()) {
        imode = 5u;
    } else {
        imode = b.bit() ? 6u : 0u;
    }
    if (!b.ok) return false;

    const uint32_t total = mb_w * mb_h;
    if (imode == 0u) {
        out_raw = true;
        return true;
    }

    auto set_mb = [&](uint32_t idx, uint8_t val) {
        if (plane && idx < total) plane[idx] = val;
    };
    auto get_mb = [&](uint32_t idx) -> uint8_t {
        return (plane && idx < total) ? plane[idx] : 0u;
    };

    if (imode == 1u || imode == 2u) { // NORM-2 / DIFF-2
        uint32_t i = 0u;
        if (total & 1u) set_mb(i++, static_cast<uint8_t>(b.bit()));
        while (i + 1u < total && b.ok) {
            if (b.bit() == 0u) {
                set_mb(i++, 0u); set_mb(i++, 0u);
            } else if (b.bit() == 1u) {
                set_mb(i++, 1u); set_mb(i++, 1u);
            } else if (b.bit() == 0u) {
                set_mb(i++, 1u); set_mb(i++, 0u);
            } else {
                set_mb(i++, 0u); set_mb(i++, 1u);
            }
        }
    } else if (imode == 3u || imode == 4u) { // NORM-6 / DIFF-6
        const bool k3x2 = ((mb_w % 3u) == 0u && (mb_h % 3u) != 0u);
        const uint32_t tw = k3x2 ? 3u : 2u;
        const uint32_t th = k3x2 ? 2u : 3u;
        const uint32_t rem_x = mb_w % tw;
        const uint32_t rem_y = mb_h % th;
        for (uint32_t y = rem_y; y < mb_h && b.ok; y += th) {
            for (uint32_t x = rem_x; x < mb_w && b.ok; x += tw) {
                const uint32_t m = read_tile6_vlc(b);
                uint32_t bit_i = 0u;
                for (uint32_t dy = 0; dy < th; ++dy) {
                    for (uint32_t dx = 0; dx < tw; ++dx) {
                        set_mb((y + dy) * mb_w + (x + dx), static_cast<uint8_t>((m >> bit_i++) & 1u));
                    }
                }
            }
        }
        // Remaining left columns
        for (uint32_t x = 0; x < rem_x && b.ok; ++x) {
            if (b.bit()) {
                for (uint32_t y = 0; y < mb_h; ++y) set_mb(y * mb_w + x, static_cast<uint8_t>(b.bit()));
            } else {
                for (uint32_t y = 0; y < mb_h; ++y) set_mb(y * mb_w + x, 0u);
            }
        }
        // Remaining top rows
        for (uint32_t y = 0; y < rem_y && b.ok; ++y) {
            if (b.bit()) {
                for (uint32_t x = rem_x; x < mb_w; ++x) set_mb(y * mb_w + x, static_cast<uint8_t>(b.bit()));
            } else {
                for (uint32_t x = rem_x; x < mb_w; ++x) set_mb(y * mb_w + x, 0u);
            }
        }
    } else if (imode == 5u) { // ROW-SKIP
        for (uint32_t y = 0; y < mb_h && b.ok; ++y) {
            if (b.bit()) {
                for (uint32_t x = 0; x < mb_w; ++x) set_mb(y * mb_w + x, static_cast<uint8_t>(b.bit()));
            } else {
                for (uint32_t x = 0; x < mb_w; ++x) set_mb(y * mb_w + x, 0u);
            }
        }
    } else if (imode == 6u) { // COL-SKIP
        for (uint32_t x = 0; x < mb_w && b.ok; ++x) {
            if (b.bit()) {
                for (uint32_t y = 0; y < mb_h; ++y) set_mb(y * mb_w + x, static_cast<uint8_t>(b.bit()));
            } else {
                for (uint32_t y = 0; y < mb_h; ++y) set_mb(y * mb_w + x, 0u);
            }
        }
    }

    if (!b.ok) return false;

    if (plane) {
        const bool is_diff = (imode == 2u || imode == 4u);
        if (is_diff) {
            // Inverse differential decoding (SMPTE 421M 8.7.3.8)
            for (uint32_t y = 0; y < mb_h; ++y) {
                for (uint32_t x = 0; x < mb_w; ++x) {
                    uint8_t pred = static_cast<uint8_t>(invert);
                    if (x == 0u && y == 0u) {
                        pred = static_cast<uint8_t>(invert);
                    } else if (y == 0u) {
                        pred = get_mb(x - 1u);
                    } else if (x == 0u) {
                        pred = get_mb((y - 1u) * mb_w);
                    } else {
                        const uint8_t a = get_mb(y * mb_w + (x - 1u));
                        const uint8_t top = get_mb((y - 1u) * mb_w + x);
                        const uint8_t c = get_mb((y - 1u) * mb_w + (x - 1u));
                        pred = (a == top) ? a : static_cast<uint8_t>(invert);
                        (void)c;
                    }
                    set_mb(y * mb_w + x, static_cast<uint8_t>(get_mb(y * mb_w + x) ^ pred));
                }
            }
        } else if (invert) {
            for (uint32_t i = 0; i < total; ++i) plane[i] ^= 1u;
        }
    }
    return true;
}

void parse_vopdquant(Vc1Bits& b, Vc1& v) {
    v.dq_frame = false;
    v.dq_profile = 0u;
    v.dq_edge = 0u;
    v.dq_bilevel = false;
    v.alt_pquant = 0u;
    if (v.dquant == 2u) {
        const uint32_t pqdiff = b.read(3u);
        v.alt_pquant = (pqdiff == 7u) ? b.read(5u) : (v.pquant + pqdiff + 1u);
        return;
    }
    if (v.dquant != 1u) return;
    v.dq_frame = b.bit() != 0u;
    if (!v.dq_frame) return;
    v.dq_profile = b.read(2u);
    if (v.dq_profile == 1u || v.dq_profile == 2u) v.dq_edge = b.read(2u);
    if (v.dq_profile == 3u) v.dq_bilevel = b.bit() != 0u;
    if (v.dq_profile != 3u || v.dq_bilevel) {
        const uint32_t pqdiff = b.read(3u);
        v.alt_pquant = (pqdiff == 7u) ? b.read(5u) : (v.pquant + pqdiff + 1u);
    }
}

uint32_t read_transacfrm(Vc1Bits& b) {
    if (b.bit() == 0u) return 0u;
    return b.bit() ? 2u : 1u;
}

bool parse_adv_seq(Vc1Bits& b, Vc1& v) {
    const uint32_t prof = b.read(2u);
    if (prof != 3u) return false; // Advanced profile is 3 in sequence header
    (void)b.read(3u); // level
    const uint32_t colordiff = b.read(2u);
    if (colordiff != 1u) return false; // 4:2:0 only
    (void)b.read(3u); // frmrtq_postproc
    (void)b.read(5u); // bitrtq_postproc
    v.postprocflag = b.bit() != 0u;
    v.coded_width = (b.read(12u) + 1u) * 2u;
    v.coded_height = (b.read(12u) + 1u) * 2u;
    v.pulldown = b.bit() != 0u;
    v.interlace = b.bit() != 0u;
    v.tfcntrflag = b.bit() != 0u;
    v.finterpflag = b.bit() != 0u;
    (void)b.read(1u); // reserved
    v.psf = b.bit() != 0u;
    v.profile = kVc1ProfileAdvanced;
    v.max_bframes = 7u;
    v.has_seq = true;
    return b.ok && v.coded_width >= 16u && v.coded_height >= 16u;
}

bool parse_adv_ep(Vc1Bits& b, Vc1& v) {
    (void)b.bit(); // broken_link
    (void)b.bit(); // closed_entry
    v.panscan_flag = b.bit() != 0u;
    v.refdist_flag = b.bit() != 0u;
    v.loopfilter = b.bit() != 0u;
    v.fastuvmc = b.bit() != 0u;
    v.extended_mv = b.bit() != 0u;
    v.dquant = b.read(2u);
    v.vstransform = b.bit() != 0u;
    v.overlap = b.bit() != 0u;
    v.quantizer = b.read(2u);
    // Note: HRD_NUM_LEAKY_BUCKETS skipped when HRD_PARAM_FLAG=0 (standard case)
    if (b.bit()) { // coded_size_flag
        v.coded_width = (b.read(12u) + 1u) * 2u;
        v.coded_height = (b.read(12u) + 1u) * 2u;
    }
    v.extended_dmv = v.extended_mv ? (b.bit() != 0u) : false;
    v.range_mapy_flag = b.bit() != 0u;
    v.range_mapy = v.range_mapy_flag ? b.read(3u) : 0u;
    v.range_mapuv_flag = b.bit() != 0u;
    v.range_mapuv = v.range_mapuv_flag ? b.read(3u) : 0u;
    return b.ok;
}

bool parse_pquant(Vc1Bits& b, Vc1& v) {
    const uint32_t pqindex = b.read(5u);
    if (pqindex == 0u) return false;
    if (v.quantizer == 0u) {
        v.pquantizer = (pqindex <= 8u);
        v.pquant = v.pquantizer ? pqindex : kPquantNonUniform[pqindex];
        v.pqindex_gt8 = !v.pquantizer;
    } else if (v.quantizer == 1u) {
        v.pquant = pqindex;
        v.pquantizer = (b.bit() == 0u);
        v.pqindex_gt8 = (pqindex > 8u);
    } else {
        v.pquant = pqindex;
        v.pquantizer = (v.quantizer == 3u);
        v.pqindex_gt8 = (pqindex > 8u);
    }
    v.half_qp = (pqindex <= 8u) ? (b.bit() != 0u) : false;
    return b.ok;
}

bool parse_adv_pic_hdr(Vc1Bits& b, Vc1& v, uint32_t mb_w, uint32_t mb_h) {
    v.frame_coding_mode = kVc1FcmProgressive;
    if (v.interlace) {
        if (b.bit()) v.frame_coding_mode = b.bit() ? kVc1FcmFieldInterl : kVc1FcmFrameInterl;
    }
    if (v.frame_coding_mode == kVc1FcmFieldInterl) return false; // Progressive/frame focus

    // PTYPE (Table 35): 0->P, 10->B, 110->I, 1110->BI, 1111->SKIPPED
    if (b.bit() == 0u) v.picture_type = kVc1PicP;
    else if (b.bit() == 0u) v.picture_type = kVc1PicB;
    else if (b.bit() == 0u) v.picture_type = kVc1PicI;
    else v.picture_type = b.bit() ? kVc1PicSkipped : kVc1PicBI;

    if (v.tfcntrflag) (void)b.read(8u);
    v.top_field_first = true;
    v.is_first_field = true;
    if (v.pulldown) {
        if (!v.interlace || v.psf) {
            (void)b.read(2u); // rptfrm
        } else {
            v.top_field_first = b.bit() != 0u;
            (void)b.bit(); // rff
        }
    }
    if (v.panscan_flag && b.bit()) (void)b.read(18u); // minimal skip
    v.rounding_control = b.bit() != 0u;
    if (v.interlace) (void)b.bit(); // uvsamp
    if (v.finterpflag) (void)b.bit(); // interp_frm

    v.bitplane_present = 0u;
    v.raw_coding = 0u;
    v.bp_coded[0] = v.bp_coded[1] = v.bp_coded[2] = false;
    v.intensity_compensation = false;
    v.luma_scale = v.luma_shift = 0u;
    v.mv_mode = kVc1Mv1Mv;
    v.mv_mode2 = kVc1Mv1Mv;
    v.mv_range = v.dmv_range = 0u;
    v.mv_table = v.cbp_table = v.mb_mode_table = 0u;
    v.two_mv_bp_table = v.four_mv_bp_table = v.four_mv_switch = 0u;
    v.condover = 0u;
    v.b_fraction = 0u;
    v.ref_dist = 0u;

    if (v.picture_type == kVc1PicSkipped) return b.ok;

    if (v.picture_type == kVc1PicB) {
        v.b_fraction = read_bfraction(b);
        if (v.b_fraction >= 22u) return false;
    }

    if (!parse_pquant(b, v)) return false;

    if (v.postprocflag) (void)b.read(2u); // postproc

    auto capture_bp = [&](unsigned slot_bit, uint32_t bp_mask, uint32_t raw_mask) -> bool {
        v.bp_bit_pos[slot_bit] = b.consumed;
        bool raw = false;
        if (!parse_bitplane(b, mb_w, mb_h, nullptr, raw)) return false;
        if (raw) {
            v.raw_coding |= raw_mask;
        } else {
            v.bitplane_present |= bp_mask;
            v.bp_coded[slot_bit] = true;
        }
        return true;
    };

    if (v.picture_type == kVc1PicI || v.picture_type == kVc1PicBI) {
        if (v.frame_coding_mode == kVc1FcmFrameInterl) {
            if (!capture_bp(0u, kVc1BpBit0, kVc1RawFieldTx)) return false;
        }
        if (!capture_bp(1u, kVc1BpBit1, kVc1RawAcPred)) return false;
        if (v.overlap && v.pquant <= 8u) {
            if (b.bit() == 0u) {
                v.condover = 0u;
            } else if (b.bit() == 0u) {
                v.condover = 2u;
            } else {
                v.condover = 3u;
                if (!capture_bp(2u, kVc1BpBit2, kVc1RawOverflags)) return false;
            }
        } else if (v.overlap) {
            v.condover = 2u;
        }
        v.transacfrm = read_transacfrm(b);
        v.transacfrm2 = read_transacfrm(b);
        v.transdctab = b.bit();
        parse_vopdquant(b, v);
    } else if (v.picture_type == kVc1PicP) {
        if (v.extended_mv) {
            v.mv_range = 0u;
            while (v.mv_range < 3u && b.bit()) ++v.mv_range;
        }
        if (v.frame_coding_mode == kVc1FcmFrameInterl && v.extended_dmv) {
            v.dmv_range = 0u;
            while (v.dmv_range < 3u && b.bit()) ++v.dmv_range;
        }
        if (v.frame_coding_mode == kVc1FcmFrameInterl) {
            v.four_mv_switch = b.bit();
            v.intensity_compensation = b.bit() != 0u;
            if (v.intensity_compensation) {
                v.luma_scale = b.read(6u);
                v.luma_shift = b.read(6u);
            }
            v.mv_mode = v.four_mv_switch ? kVc1MvMixed : kVc1Mv1Mv;
        } else {
            v.mv_mode = read_mvmode(b, v.pquant, false);
            if (v.mv_mode == kVc1MvIntComp) {
                v.intensity_compensation = true;
                v.mv_mode2 = read_mvmode(b, v.pquant, true);
                v.luma_scale = b.read(6u);
                v.luma_shift = b.read(6u);
            }
            if (v.mv_mode == kVc1MvMixed ||
                (v.mv_mode == kVc1MvIntComp && v.mv_mode2 == kVc1MvMixed)) {
                if (!capture_bp(2u, kVc1BpBit2, kVc1RawMvTypeMb)) return false;
            }
            if (!capture_bp(1u, kVc1BpBit1, kVc1RawSkipMb)) return false;
        }
        if (v.frame_coding_mode == kVc1FcmFrameInterl) {
            v.mb_mode_table = b.read(2u);
            v.mv_table = b.read(2u);
            v.cbp_table = b.read(3u);
            v.two_mv_bp_table = b.read(2u);
            if (v.four_mv_switch) v.four_mv_bp_table = b.read(2u);
        } else {
            v.mv_table = b.read(2u);
            v.cbp_table = b.read(2u);
        }
        parse_vopdquant(b, v);
        if (v.vstransform) {
            v.mb_level_tt = b.bit() != 0u;
            if (v.mb_level_tt) v.frame_level_tt = b.read(2u);
        }
        v.transacfrm = read_transacfrm(b);
        v.transdctab = b.bit();
    } else if (v.picture_type == kVc1PicB) {
        if (v.extended_mv) {
            v.mv_range = 0u;
            while (v.mv_range < 3u && b.bit()) ++v.mv_range;
        }
        if (v.frame_coding_mode == kVc1FcmFrameInterl && v.extended_dmv) {
            v.dmv_range = 0u;
            while (v.dmv_range < 3u && b.bit()) ++v.dmv_range;
        }
        if (v.frame_coding_mode == kVc1FcmProgressive) {
            v.mv_mode = b.bit() ? kVc1Mv1Mv : kVc1Mv1MvHalfBilinear;
            if (!capture_bp(0u, kVc1BpBit0, kVc1RawDirectMb)) return false;
            if (!capture_bp(1u, kVc1BpBit1, kVc1RawSkipMb)) return false;
            v.mv_table = b.read(2u);
            v.cbp_table = b.read(2u);
        } else {
            if (!capture_bp(0u, kVc1BpBit0, kVc1RawDirectMb)) return false;
            v.mb_mode_table = b.read(2u);
            v.mv_table = b.read(2u);
            v.cbp_table = b.read(3u);
            v.two_mv_bp_table = b.read(2u);
            v.four_mv_bp_table = b.read(2u);
        }
        parse_vopdquant(b, v);
        if (v.vstransform) {
            v.mb_level_tt = b.bit() != 0u;
            if (v.mb_level_tt) v.frame_level_tt = b.read(2u);
        }
        v.transacfrm = read_transacfrm(b);
        v.transdctab = b.bit();
    }
    return b.ok;
}

bool parse_sm_struct_c(const uint8_t* p, Vc1& v) {
    // SMPTE 421M Annex J Table 263 STRUCT_C (32 bits big-endian):
    //   [31:28] PROFILE (0000=Simple, 0100=Main)
    //   [27:25] FRMRTQ_POSTPROC, [24:20] BITRTQ_POSTPROC
    //   [19] LOOPFILTER, [18] RES_X8(=0), [17] MULTIRES, [16] RES_FASTTX(=1)
    //   [15] FASTUVMC, [14] EXTENDED_MV, [13:12] DQUANT, [11] VSTRANSFORM,
    //   [10] RES_TRTRAN(=0), [9] OVERLAP, [8] SYNCMARKER
    //   [7] RANGERED, [6:4] MAXBFRAMES, [3:2] QUANTIZER, [1] FINTERPFLAG, [0] RES_RTM_FLAG(=1)
    const uint32_t sc = (uint32_t{p[0]} << 24) | (uint32_t{p[1]} << 16) |
                        (uint32_t{p[2]} << 8) | uint32_t{p[3]};
    const uint32_t prof4 = (sc >> 28) & 0xFu;
    if (prof4 != 0u && prof4 != 4u) return false; // 0=Simple, 4=Main
    // Refuse pre-release WMV9 beta streams (RES_RTM_FLAG bit 0 == 0 or RES_FASTTX bit 16 == 0)
    if ((sc & 1u) == 0u || (sc & (1u << 16)) == 0u) return false;
    v.profile = (prof4 == 4u) ? kVc1ProfileMain : kVc1ProfileSimple;
    v.loopfilter = ((sc >> 19) & 1u) != 0u;
    v.multires = ((sc >> 17) & 1u) != 0u;
    v.fastuvmc = ((sc >> 15) & 1u) != 0u;
    v.extended_mv = ((sc >> 14) & 1u) != 0u;
    v.dquant = (sc >> 12) & 3u;
    v.vstransform = ((sc >> 11) & 1u) != 0u;
    v.overlap = ((sc >> 9) & 1u) != 0u;
    v.syncmarker = ((sc >> 8) & 1u) != 0u;
    v.rangered = ((sc >> 7) & 1u) != 0u;
    v.max_bframes = (sc >> 4) & 7u;
    v.quantizer = (sc >> 2) & 3u;
    v.finterpflag = ((sc >> 1) & 1u) != 0u;
    v.interlace = false;
    v.extended_dmv = false;
    v.range_mapy_flag = v.range_mapuv_flag = false;
    v.has_seq = true;
    return true;
}

bool parse_sm_pic_hdr(Vc1Bits& b, Vc1& v, uint32_t mb_w, uint32_t mb_h) {
    v.frame_coding_mode = kVc1FcmProgressive;
    v.top_field_first = true;
    v.is_first_field = true;
    v.bitplane_present = 0u;
    v.raw_coding = 0u;
    v.bp_coded[0] = v.bp_coded[1] = v.bp_coded[2] = false;
    v.intensity_compensation = false;
    v.luma_scale = v.luma_shift = 0u;
    v.mv_mode = kVc1Mv1Mv;
    v.mv_mode2 = kVc1Mv1Mv;
    v.mv_range = v.dmv_range = 0u;
    v.mv_table = v.cbp_table = v.mb_mode_table = 0u;
    v.condover = 0u;
    v.b_fraction = 0u;
    v.range_reduction_frame = false;

    if (v.finterpflag) (void)b.bit();
    (void)b.read(2u); // frmcnt
    if (v.rangered) v.range_reduction_frame = b.bit() != 0u;

    // PTYPE in Simple/Main
    if (v.max_bframes == 0u) {
        v.picture_type = b.bit() ? kVc1PicP : kVc1PicI;
    } else {
        if (b.bit()) {
            v.picture_type = kVc1PicP;
        } else {
            v.picture_type = b.bit() ? kVc1PicI : kVc1PicB;
        }
    }
    if (v.picture_type == kVc1PicB) {
        v.b_fraction = read_bfraction(b);
        if (v.b_fraction == 21u) v.picture_type = kVc1PicBI;
        else if (v.b_fraction >= 22u) return false;
    }
    if ((v.picture_type == kVc1PicI || v.picture_type == kVc1PicBI) && v.profile == kVc1ProfileMain) {
        (void)b.read(7u); // bf (buffer fullness)
    }
    if (!parse_pquant(b, v)) return false;

    if (v.multires && (v.picture_type == kVc1PicI || v.picture_type == kVc1PicP)) {
        const uint32_t res = b.read(2u);
        if (res != 0u) return false; // dynamic half-res not supported
    }

    auto capture_bp = [&](unsigned slot_bit, uint32_t bp_mask, uint32_t raw_mask) -> bool {
        v.bp_bit_pos[slot_bit] = b.consumed;
        bool raw = false;
        if (!parse_bitplane(b, mb_w, mb_h, nullptr, raw)) return false;
        if (raw) {
            v.raw_coding |= raw_mask;
        } else {
            v.bitplane_present |= bp_mask;
            v.bp_coded[slot_bit] = true;
        }
        return true;
    };

    if (v.picture_type == kVc1PicI || v.picture_type == kVc1PicBI) {
        v.rounding_control = true;
        v.transacfrm = read_transacfrm(b);
        v.transacfrm2 = read_transacfrm(b);
        v.transdctab = b.bit();
    } else if (v.picture_type == kVc1PicP) {
        v.rounding_control = !v.rounding_control;
        if (v.extended_mv) {
            v.mv_range = 0u;
            while (v.mv_range < 3u && b.bit()) ++v.mv_range;
        }
        v.mv_mode = read_mvmode(b, v.pquant, false);
        if (v.mv_mode == kVc1MvIntComp) {
            v.intensity_compensation = true;
            v.mv_mode2 = read_mvmode(b, v.pquant, true);
            v.luma_scale = b.read(6u);
            v.luma_shift = b.read(6u);
        }
        if (v.mv_mode == kVc1MvMixed ||
            (v.mv_mode == kVc1MvIntComp && v.mv_mode2 == kVc1MvMixed)) {
            if (!capture_bp(2u, kVc1BpBit2, kVc1RawMvTypeMb)) return false;
        }
        if (!capture_bp(1u, kVc1BpBit1, kVc1RawSkipMb)) return false;
        v.mv_table = b.read(2u);
        v.cbp_table = b.read(2u);
        parse_vopdquant(b, v);
        if (v.vstransform) {
            v.mb_level_tt = b.bit() != 0u;
            if (v.mb_level_tt) v.frame_level_tt = b.read(2u);
        }
        v.transacfrm = read_transacfrm(b);
        v.transdctab = b.bit();
    } else if (v.picture_type == kVc1PicB) {
        if (v.extended_mv) {
            v.mv_range = 0u;
            while (v.mv_range < 3u && b.bit()) ++v.mv_range;
        }
        v.mv_mode = b.bit() ? kVc1Mv1Mv : kVc1Mv1MvHalfBilinear;
        if (!capture_bp(0u, kVc1BpBit0, kVc1RawDirectMb)) return false;
        if (!capture_bp(1u, kVc1BpBit1, kVc1RawSkipMb)) return false;
        v.mv_table = b.read(2u);
        v.cbp_table = b.read(2u);
        parse_vopdquant(b, v);
        if (v.vstransform) {
            v.mb_level_tt = b.bit() != 0u;
            if (v.mb_level_tt) v.frame_level_tt = b.read(2u);
        }
        v.transacfrm = read_transacfrm(b);
        v.transdctab = b.bit();
    }

    if (v.picture_type != kVc1PicB && v.overlap && v.pquant >= 9u) v.condover = 2u;
    return b.ok;
}

uint32_t read_le32(const uint8_t* p) {
    return uint32_t{p[0]} | (uint32_t{p[1]} << 8) | (uint32_t{p[2]} << 16) | (uint32_t{p[3]} << 24);
}

} // namespace

bool parse_vc1(const Vc1& previous, const uint8_t* data, uint32_t size,
               Vc1& out, uint32_t& offset, uint32_t& bytes, bool& idr) {
    if (!data || !size || size > max_access_unit) return false;
    Vc1 v = previous;
    bool got_seq = false, got_pic = false;
    uint32_t pic_off = 0u, pic_end = size;

    // 1. Check for RCV Annex L sequence header (Simple/Main Profile):
    //    bytes [3] == 0xC5 && bytes [4..7] == 0x04 0x00 0x00 0x00, total 20 bytes header + frame
    if (size >= 20u && data[3] == 0xC5u && data[4] == 0x04u && data[5] == 0u && data[6] == 0u && data[7] == 0u) {
        if (!parse_sm_struct_c(data + 8u, v)) return false;
        v.coded_height = read_le32(data + 12u);
        v.coded_width = read_le32(data + 16u);
        if (v.coded_width < 16u || v.coded_height < 16u || v.coded_width > max_width || v.coded_height > max_height) {
            return false;
        }
        got_seq = true;
        pic_off = 20u;
        // Skip optional 4-byte RCV frame size prefix if remaining >= 5
        if (pic_off < size) {
            const uint32_t mb_w = (v.coded_width + 15u) >> 4;
            const uint32_t mb_h = (v.coded_height + 15u) >> 4;
            if (size - pic_off <= 1u) {
                v.picture_type = kVc1PicSkipped;
                v.slice_bit_offset = 0u;
                got_pic = true;
            } else {
                Vc1Bits b(data + pic_off, data + size, false);
                if (!parse_sm_pic_hdr(b, v, mb_w, mb_h)) return false;
                v.slice_bit_offset = b.consumed;
                got_pic = true;
            }
        }
    } else if (size >= 4u && data[0] == 0u && data[1] == 0u && data[2] == 1u &&
               (data[3] == 0x0Fu || data[3] == 0x0Eu || data[3] == 0x0Du)) {
        // 2. Advanced Profile Annex E start-code bitstream (00 00 01 0F / 0E / 0D / 0B)
        uint32_t pos = start_code(data, 0u, size);
        while (pos + 4u <= size) {
            const uint8_t code = data[pos + 3u];
            const uint32_t next = start_code(data, pos + 4u, size);
            if (code == 0x0Fu) { // Sequence header
                if (got_pic) break;
                Vc1Bits b(data + pos + 4u, data + next, true);
                if (!parse_adv_seq(b, v)) return false;
                got_seq = true;
            } else if (code == 0x0Eu) { // Entry-point header
                if (!v.has_seq || got_pic) return false;
                Vc1Bits b(data + pos + 4u, data + next, true);
                if (!parse_adv_ep(b, v)) return false;
            } else if (code == 0x0Du) { // Frame header
                if (!v.has_seq || got_pic) return false;
                const uint32_t mb_w = (v.coded_width + 15u) >> 4;
                const uint32_t mb_h = (v.coded_height + 15u) >> 4;
                Vc1Bits b(data + pos + 4u, data + next, true);
                if (!parse_adv_pic_hdr(b, v, mb_w, mb_h)) return false;
                v.slice_bit_offset = b.consumed;
                pic_off = pos + 4u;
                pic_end = size;
                got_pic = true;
                break;
            }
            pos = next;
        }
    } else if (v.has_seq && v.profile != kVc1ProfileAdvanced) {
        // 3. Subsequent Simple/Main Profile raw frame
        const uint32_t mb_w = (v.coded_width + 15u) >> 4;
        const uint32_t mb_h = (v.coded_height + 15u) >> 4;
        pic_off = 0u;
        pic_end = size;
        if (size <= 1u) {
            v.picture_type = kVc1PicSkipped;
            v.slice_bit_offset = 0u;
            got_pic = true;
        } else {
            Vc1Bits b(data, data + size, false);
            if (!parse_sm_pic_hdr(b, v, mb_w, mb_h)) return false;
            v.slice_bit_offset = b.consumed;
            got_pic = true;
        }
    }

    if (!v.has_seq || !got_pic) return false;
    if (v.coded_width > max_width || v.coded_height > max_height) return false;
    if ((v.coded_width | v.coded_height) & 1u) return false;

    v.width = ((v.coded_width + 15u) >> 4) * 16u;
    v.height = ((v.coded_height + 15u) >> 4) * 16u;
    v.visible_width = v.coded_width;
    v.visible_height = v.coded_height;
    v.format = Format::NV12;
    v.max_reorder = v.max_bframes ? 1u : 0u;

    if ((v.picture_type == kVc1PicP || v.picture_type == kVc1PicSkipped) && !previous.has_bwd) return false;
    if (v.picture_type == kVc1PicB && (!previous.has_fwd || !previous.has_bwd)) return false;

    const bool key = (v.picture_type == kVc1PicI) && (got_seq || !previous.has_seq);
    const bool is_ref = (v.picture_type == kVc1PicI || v.picture_type == kVc1PicP || v.picture_type == kVc1PicSkipped);

    if (key) {
        v.slot = 0u;
        v.has_fwd = false;
        v.has_bwd = true;
        v.bwd_slot = 0u;
        v.prev_anchor_poc = 0;
        v.anchor_poc = 0;
        v.b_count = 0u;
        v.poc = 0;
    } else if (is_ref) {
        const uint32_t new_fwd = previous.bwd_slot;
        uint32_t next_slot = (previous.bwd_slot + 1u) % 3u;
        if (previous.has_fwd && next_slot == previous.fwd_slot) next_slot = (next_slot + 1u) % 3u;
        v.slot = next_slot;
        v.fwd_slot = new_fwd;
        v.has_fwd = previous.has_bwd;
        v.bwd_slot = next_slot;
        v.has_bwd = true;
        v.prev_anchor_poc = previous.anchor_poc;
        v.anchor_poc = previous.anchor_poc + 16; // room for up to 15 B-frames between anchors
        v.b_count = 0u;
        v.poc = v.anchor_poc;
    } else {
        // B or BI picture
        uint32_t b_slot = 0u;
        while (b_slot < 3u && (b_slot == previous.fwd_slot || b_slot == previous.bwd_slot)) ++b_slot;
        v.slot = b_slot < 3u ? b_slot : 2u;
        v.b_count = previous.b_count + 1u;
        v.poc = previous.prev_anchor_poc + static_cast<int32_t>(v.b_count);
    }

    out = v;
    offset = pic_off;
    bytes = (pic_end > pic_off) ? (pic_end - pic_off) : 1u;
    if (offset > size || bytes > size - offset) {
        offset = 0u;
        bytes = size;
    }
    idr = key;
    return true;
}

bool vc1_decode_bitplanes(const Vc1& v, const uint8_t* slice_data, uint32_t slice_bytes,
                          uint8_t* out_bp, uint32_t out_bytes) {
    const uint32_t mb_w = v.width >> 4;
    const uint32_t mb_h = v.height >> 4;
    const uint32_t total = mb_w * mb_h;
    const uint32_t need = (total + 1u) >> 1;
    if (!out_bp || out_bytes < need || total > 16384u) return false;
    __builtin_memset(out_bp, 0, need);
    if (!v.bitplane_present) return true;

    const bool rbdu = (v.profile == kVc1ProfileAdvanced);
    uint8_t tmp[16384];
    for (unsigned bp = 0u; bp < 3u; ++bp) {
        if (!v.bp_coded[bp]) continue;
        Vc1Bits b(slice_data, slice_data + slice_bytes, rbdu);
        uint32_t skip = v.bp_bit_pos[bp];
        while (skip >= 16u && b.ok) { (void)b.read(16u); skip -= 16u; }
        if (skip && b.ok) (void)b.read(skip);
        if (!b.ok) return false;
        bool raw = false;
        if (!parse_bitplane(b, mb_w, mb_h, tmp, raw) || raw) return false;
        const uint8_t mask = static_cast<uint8_t>(1u << bp);
        for (uint32_t i = 0; i < total; ++i) {
            if (!tmp[i]) continue;
            // VA-API / MSVDX interleaved packing: even MB in high nibble, odd MB in low nibble
            out_bp[i >> 1] |= (i & 1u) ? mask : static_cast<uint8_t>(mask << 4);
        }
    }
    return true;
}

} // namespace gpu::video
