// Shared SoundFont 2 (.sf2) bank loader and 32-voice General MIDI wavetable synthesizer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snd-srv/sf2_synth.h"

#include "abi/endian.h"

#if __STDC_HOSTED__
#include <stdio.h>
#include <stdlib.h>
#else
#include "common/env_text.h"
#include "common/klog.h"
#include "common/mem.h"
#include "common/read_all.h"
#include "common/ring_client.h"
#endif

namespace snd {

const Sf2Bank* Sf2Bank::_shared = nullptr;

namespace {

constexpr double kPi = 3.14159265358979323846, kLn2 = 0.69314718055994530942, kLog2_10 = 3.32192809488736234787;
constexpr uint32_t kMaxCb = 960, kEnvMax = 1u << 24;
constexpr size_t kSubFrames = 32, kMaxSf2Bytes = 256u * 1024u * 1024u;

consteval double exp2_of(double x) {
    double scale = 1.0;
    while (x >= 1.0) x -= 1.0, scale *= 2.0;
    while (x < 0.0) x += 1.0, scale *= 0.5;
    double y = x * kLn2, sum = 1.0, term = 1.0;
    for (int i = 1; i < 20; ++i) term *= y / i, sum += term;
    return sum * scale;
}
consteval double log10_of(double x) {
    double v = 0.0;
    while (x > 1.5) x *= 0.5, v += kLn2;
    while (x < 0.75) x *= 2.0, v -= kLn2;
    double y = (x - 1.0) / (x + 1.0), term = y, sum = 0.0;
    for (int i = 1; i < 50; i += 2) sum += term / i, term *= y * y;
    return (v + 2.0 * sum) / (kLn2 * kLog2_10);
}
consteval double sin_quarter(double x) {
    double term = x, sum = x;
    for (int i = 1; i < 12; ++i) term *= -x * x / ((2 * i) * (2 * i + 1)), sum += term;
    return sum;
}

struct Tables {
    uint32_t cents_q24[1200];     // 2^(c/1200) in Q24
    uint16_t cb_gain[kMaxCb + 1]; // 10^(-cb/200) in Q15 (0..32768)
    uint16_t midi_cb[128];        // 400 * log10(127 / v)
    uint16_t pan_l[257];          // cos(pi/2 * i/256) in Q15
    int16_t sine[256];            // sin(2*pi * i/256) in Q15

    consteval Tables() : cents_q24{}, cb_gain{}, midi_cb{}, pan_l{}, sine{} {
        for (uint32_t i = 0; i < 1200u; ++i) cents_q24[i] = static_cast<uint32_t>(exp2_of(i / 1200.0) * double(1u << 24) + 0.5);
        for (uint32_t i = 0; i < kMaxCb; ++i) cb_gain[i] = static_cast<uint16_t>(exp2_of(-double(i) * kLog2_10 / 200.0) * 32768.0 + 0.5);
        cb_gain[kMaxCb] = 0, midi_cb[0] = kMaxCb;
        for (uint32_t i = 1; i < 128u; ++i) {
            const uint32_t cb = static_cast<uint32_t>(400.0 * log10_of(127.0 / i) + 0.5);
            midi_cb[i] = static_cast<uint16_t>(cb < kMaxCb ? cb : kMaxCb);
        }
        for (uint32_t i = 0; i <= 256u; ++i) pan_l[i] = static_cast<uint16_t>(sin_quarter(kPi * 0.5 * (256u - i) / 256.0) * 32768.0 + 0.5);
        for (uint32_t i = 0; i < 256u; ++i) {
            const uint32_t q = i & 63u, idx = (i & 64u) ? (64u - q) : q;
            const int32_t v = static_cast<int32_t>(sin_quarter(kPi * 0.5 * idx / 64.0) * 32767.0 + 0.5);
            sine[i] = static_cast<int16_t>((i & 128u) ? -v : v);
        }
    }
};
constexpr Tables kTab{};
static_assert(kTab.cents_q24[0] == (1u << 24) && kTab.cb_gain[0] == 32768u && kTab.cb_gain[60] == 16423u);
static_assert(kTab.pan_l[0] == 32768u && kTab.pan_l[128] == 23170u && kTab.pan_l[256] == 0u);
static_assert(kTab.sine[0] == 0 && kTab.sine[64] == 32767 && kTab.sine[192] == -32767);

constexpr int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }
constexpr const char* kDefaultPaths[] = {
    "/usr/share/soundfonts/default.sf2", "/usr/share/sounds/sf2/default.sf2", "/etc/snd/default.sf2", "/boot/default.sf2",
};

enum GenOper : uint16_t {
    kGenStartAddrOff = 0, kGenEndAddrOff = 1, kGenStartLoopOff = 2, kGenEndLoopOff = 3, kGenStartAddrCoarse = 4,
    kGenVibLfoToPitch = 6, kGenEndAddrCoarse = 12, kGenPan = 17, kGenFreqVibLfo = 24,
    kGenDelayVolEnv = 33, kGenAttackVolEnv = 34, kGenHoldVolEnv = 35, kGenDecayVolEnv = 36,
    kGenSustainVolEnv = 37, kGenReleaseVolEnv = 38, kGenKeyToHold = 39, kGenKeyToDecay = 40,
    kGenInstrument = 41, kGenKeyRange = 43, kGenVelRange = 44, kGenStartLoopCoarse = 45,
    kGenKeynum = 46, kGenVelocity = 47, kGenInitAtten = 48, kGenEndLoopCoarse = 50,
    kGenCoarseTune = 51, kGenFineTune = 52, kGenSampleId = 53, kGenSampleModes = 54,
    kGenScaleTuning = 56, kGenExclClass = 57, kGenRootKey = 58,
};

bool fourcc(const uint8_t* p, const char (&id)[5]) { return p[0] == id[0] && p[1] == id[1] && p[2] == id[2] && p[3] == id[3]; }

struct Slice { const uint8_t* ptr = nullptr; size_t len = 0; };

struct Zone {
    int16_t start_off = 0, start_coarse = 0, end_off = 0, end_coarse = 0;
    int16_t loop_start_off = 0, loop_start_coarse = 0, loop_end_off = 0, loop_end_coarse = 0;
    int32_t coarse_tune = 0, fine_tune = 0, scale_tuning = 0, init_atten = 0, pan = 0, vib_to_pitch = 0, freq_vib = 0;
    int32_t delay_vol = 0, attack_vol = 0, hold_vol = 0, decay_vol = 0, sustain_vol = 0, release_vol = 0, key_to_hold = 0, key_to_decay = 0;
    int16_t root_key = -1, key_ov = -1, vel_ov = -1;
    uint8_t key_lo = 0, key_hi = 127, vel_lo = 0, vel_hi = 127, sample_modes = 0, excl_class = 0;
    int32_t target = -1;

    static Zone inst_default() {
        Zone z;
        z.scale_tuning = 100;
        z.delay_vol = z.attack_vol = z.hold_vol = z.decay_vol = z.release_vol = -12000;
        return z;
    }
};

void eval_bag(Zone& z, const Sf2Bank::Bag& b, const usr::Vec<Sf2Bank::Gen>& gens, bool preset) {
    const uint16_t stop = preset ? kGenInstrument : kGenSampleId;
    z.target = -1;
    for (uint32_t i = b.gen_start; i < b.gen_end; ++i) {
        const Sf2Bank::Gen& g = gens[i];
        const uint16_t u = static_cast<uint16_t>(g.amount);
        switch (g.oper) {
        case kGenStartAddrOff: if (!preset) z.start_off = g.amount; break;
        case kGenEndAddrOff: if (!preset) z.end_off = g.amount; break;
        case kGenStartLoopOff: if (!preset) z.loop_start_off = g.amount; break;
        case kGenEndLoopOff: if (!preset) z.loop_end_off = g.amount; break;
        case kGenStartAddrCoarse: if (!preset) z.start_coarse = g.amount; break;
        case kGenEndAddrCoarse: if (!preset) z.end_coarse = g.amount; break;
        case kGenStartLoopCoarse: if (!preset) z.loop_start_coarse = g.amount; break;
        case kGenEndLoopCoarse: if (!preset) z.loop_end_coarse = g.amount; break;
        case kGenVibLfoToPitch: z.vib_to_pitch = g.amount; break;
        case kGenPan: z.pan = g.amount; break;
        case kGenFreqVibLfo: z.freq_vib = g.amount; break;
        case kGenDelayVolEnv: z.delay_vol = g.amount; break;
        case kGenAttackVolEnv: z.attack_vol = g.amount; break;
        case kGenHoldVolEnv: z.hold_vol = g.amount; break;
        case kGenDecayVolEnv: z.decay_vol = g.amount; break;
        case kGenSustainVolEnv: z.sustain_vol = g.amount; break;
        case kGenReleaseVolEnv: z.release_vol = g.amount; break;
        case kGenKeyToHold: z.key_to_hold = g.amount; break;
        case kGenKeyToDecay: z.key_to_decay = g.amount; break;
        case kGenKeyRange: z.key_lo = static_cast<uint8_t>(u & 0xFFu), z.key_hi = static_cast<uint8_t>(u >> 8); break;
        case kGenVelRange: z.vel_lo = static_cast<uint8_t>(u & 0xFFu), z.vel_hi = static_cast<uint8_t>(u >> 8); break;
        case kGenKeynum: if (!preset) z.key_ov = g.amount; break;
        case kGenVelocity: if (!preset) z.vel_ov = g.amount; break;
        case kGenInitAtten: z.init_atten = g.amount; break;
        case kGenCoarseTune: z.coarse_tune = g.amount; break;
        case kGenFineTune: z.fine_tune = g.amount; break;
        case kGenSampleModes: if (!preset) z.sample_modes = static_cast<uint8_t>(u & 3u); break;
        case kGenScaleTuning: z.scale_tuning = g.amount; break;
        case kGenExclClass: if (!preset) z.excl_class = static_cast<uint8_t>(u & 0x7Fu); break;
        case kGenRootKey: if (!preset) z.root_key = g.amount; break;
        case kGenInstrument: if (preset) z.target = static_cast<int32_t>(u); break;
        case kGenSampleId: if (!preset) z.target = static_cast<int32_t>(u); break;
        default: break;
        }
        if (g.oper == stop) break;
    }
}

uint64_t scale_cents(uint64_t base, int32_t cents, int32_t extra_rshift) {
    int32_t oct = cents / 1200, rem = cents % 1200;
    if (rem < 0) rem += 1200, --oct;
    const uint64_t v = base * kTab.cents_q24[rem];
    const int32_t r = extra_rshift - oct;
    return r >= 0 ? (r < 64 ? v >> r : 0u) : (v << (-r));
}

uint32_t tc_to_frames(int32_t tc, bool zero_at_min) {
    if (zero_at_min && tc <= -12000) return 0;
    if (tc <= -18000) return zero_at_min ? 0u : 1u;
    const uint64_t f = scale_cents(Sf2Synth::kRate, tc > 6000 ? 6000 : tc, 24);
    constexpr uint64_t kMaxF = uint64_t{Sf2Synth::kRate} * 32u;
    return static_cast<uint32_t>(!zero_at_min && f < 1u ? 1u : f > kMaxF ? kMaxF : f);
}

} // namespace

// --- Sf2Bank ---

void Sf2Bank::clear() {
    _samples.reset(), _presets.reset(), _pbags.reset(), _pgens.reset();
    _insts.reset(), _ibags.reset(), _igens.reset(), _shdrs.reset();
}

bool Sf2Bank::load_memory(const uint8_t* data, size_t size) {
    if (!data || size < 12u || !fourcc(data, "RIFF") || !fourcc(data + 8, "sfbk")) return false;
    const uint32_t riff_sz = abi::rd_le32(data + 4);
    if (riff_sz < 4u || static_cast<size_t>(riff_sz) > size - 8u) return false;
    const size_t riff_end = 8u + static_cast<size_t>(riff_sz);

    Slice smpl{}, phdr{}, pbag{}, pgen{}, inst{}, ibag{}, igen{}, shdr{};
    for (size_t pos = 12u; pos < riff_end;) {
        if (riff_end - pos < 8u) return false;
        const uint8_t* id = data + pos;
        const uint32_t sz = abi::rd_le32(data + pos + 4);
        pos += 8u;
        if (static_cast<size_t>(sz) > riff_end - pos) return false;
        if (fourcc(id, "LIST")) {
            if (sz < 4u) return false;
            const bool is_sdta = fourcc(data + pos, "sdta"), is_pdta = fourcc(data + pos, "pdta");
            if (is_sdta || is_pdta) {
                for (size_t sp = pos + 4u, sub_end = pos + sz; sp < sub_end;) {
                    if (sub_end - sp < 8u) return false;
                    const uint8_t* sid = data + sp;
                    const uint32_t ssz = abi::rd_le32(data + sp + 4);
                    sp += 8u;
                    if (static_cast<size_t>(ssz) > sub_end - sp) return false;
                    const Slice s{data + sp, ssz};
                    if (is_sdta && fourcc(sid, "smpl")) smpl = s;
                    else if (is_pdta) {
                        if (fourcc(sid, "phdr")) phdr = s;
                        else if (fourcc(sid, "pbag")) pbag = s;
                        else if (fourcc(sid, "pgen")) pgen = s;
                        else if (fourcc(sid, "inst")) inst = s;
                        else if (fourcc(sid, "ibag")) ibag = s;
                        else if (fourcc(sid, "igen")) igen = s;
                        else if (fourcc(sid, "shdr")) shdr = s;
                    }
                    sp += ssz + ((ssz & 1u) && sp + ssz < sub_end ? 1u : 0u);
                }
            }
        }
        pos += sz + ((sz & 1u) && pos + sz < riff_end ? 1u : 0u);
    }

    if (!smpl.ptr || smpl.len < 2u || (smpl.len & 1u) || !phdr.ptr || phdr.len < 76u || (phdr.len % 38u) ||
        !pbag.ptr || pbag.len < 4u || (pbag.len % 4u) || !pgen.ptr || (pgen.len % 4u) ||
        !inst.ptr || inst.len < 44u || (inst.len % 22u) || !ibag.ptr || ibag.len < 4u || (ibag.len % 4u) ||
        !igen.ptr || (igen.len % 4u) || !shdr.ptr || shdr.len < 92u || (shdr.len % 46u))
        return false;

    const size_t n_smpl = smpl.len / 2u, n_phdr = phdr.len / 38u - 1u, n_pbag = pbag.len / 4u - 1u, n_pgen = pgen.len / 4u;
    const size_t n_inst = inst.len / 22u - 1u, n_ibag = ibag.len / 4u - 1u, n_igen = igen.len / 4u, n_shdr = shdr.len / 46u - 1u;

    Sf2Bank tmp;
    if (!tmp._samples.resize(n_smpl) || !tmp._presets.resize(n_phdr) || !tmp._pbags.resize(n_pbag) || !tmp._pgens.resize(n_pgen) ||
        !tmp._insts.resize(n_inst) || !tmp._ibags.resize(n_ibag) || !tmp._igens.resize(n_igen) || !tmp._shdrs.resize(n_shdr))
        return false;

    if constexpr (!abi::is_big_endian()) __builtin_memcpy(tmp._samples.data(), smpl.ptr, smpl.len);
    else for (size_t i = 0; i < n_smpl; ++i) tmp._samples[i] = static_cast<int16_t>(abi::rd_le16(smpl.ptr + i * 2u));

    auto load_bags = [](const uint8_t* ptr, size_t n, size_t n_gen, usr::Vec<Bag>& out) {
        for (size_t i = 0; i < n; ++i) {
            const uint16_t g0 = abi::rd_le16(ptr + i * 4u), g1 = abi::rd_le16(ptr + (i + 1u) * 4u);
            if (g0 > g1 || g1 > n_gen) return false;
            out[i] = {g0, g1};
        }
        return true;
    };
    auto load_gens = [](const uint8_t* ptr, size_t n, uint16_t ref_op, size_t ref_lim, usr::Vec<Gen>& out) {
        for (size_t i = 0; i < n; ++i) {
            const uint16_t op = abi::rd_le16(ptr + i * 4u), am = abi::rd_le16(ptr + i * 4u + 2u);
            if (op == ref_op && am >= ref_lim) return false;
            out[i] = {op, static_cast<int16_t>(am)};
        }
        return true;
    };
    for (size_t i = 0; i < n_phdr; ++i) {
        const uint8_t* p = phdr.ptr + i * 38u;
        const uint16_t b0 = abi::rd_le16(p + 24), b1 = abi::rd_le16(p + 38 + 24);
        if (b0 > b1 || b1 > n_pbag) return false;
        tmp._presets[i] = {abi::rd_le16(p + 20), abi::rd_le16(p + 22), b0, b1};
    }
    for (size_t i = 0; i < n_inst; ++i) {
        const uint8_t* p = inst.ptr + i * 22u;
        const uint16_t b0 = abi::rd_le16(p + 20), b1 = abi::rd_le16(p + 22 + 20);
        if (b0 > b1 || b1 > n_ibag) return false;
        tmp._insts[i] = {b0, b1};
    }
    if (!load_bags(pbag.ptr, n_pbag, n_pgen, tmp._pbags) || !load_gens(pgen.ptr, n_pgen, kGenInstrument, n_inst, tmp._pgens) ||
        !load_bags(ibag.ptr, n_ibag, n_igen, tmp._ibags) || !load_gens(igen.ptr, n_igen, kGenSampleId, n_shdr, tmp._igens))
        return false;
    for (size_t i = 0; i < n_shdr; ++i) {
        const uint8_t* p = shdr.ptr + i * 46u;
        const uint32_t st = abi::rd_le32(p + 20), en = abi::rd_le32(p + 24);
        const uint16_t ty = abi::rd_le16(p + 44);
        if (!(ty & 0x8000u) && (st > en || en > n_smpl)) return false;
        tmp._shdrs[i] = {st, en, abi::rd_le32(p + 28), abi::rd_le32(p + 32), abi::rd_le32(p + 36), p[40], static_cast<int8_t>(p[41]), ty};
    }

    _samples.swap(tmp._samples), _presets.swap(tmp._presets), _pbags.swap(tmp._pbags), _pgens.swap(tmp._pgens);
    _insts.swap(tmp._insts), _ibags.swap(tmp._ibags), _igens.swap(tmp._igens), _shdrs.swap(tmp._shdrs);
    return true;
}

const Sf2Bank::Preset* Sf2Bank::find_preset(uint16_t bank, uint16_t program, bool drums) const {
    const uint16_t want = drums ? 128u : bank;
    auto exact = [this](uint16_t b, uint16_t p) -> const Preset* {
        for (const Preset& pr : _presets)
            if (pr.bank == b && pr.program == p) return &pr;
        return nullptr;
    };
    if (const Preset* p = exact(want, program)) return p;
    if (drums && program) return exact(128u, 0u);
    return !drums && want ? exact(0u, program) : nullptr;
}

#if __STDC_HOSTED__

bool Sf2Bank::load(const char* path) {
    if (!path || !*path) return false;
    FILE* f = fopen(path, "rb");
    if (!f) return false;
    usr::Vec<uint8_t> raw;
    uint8_t buf[16384];
    for (size_t n = 0; (n = fread(buf, 1, sizeof(buf), f)) > 0;)
        if (raw.size() + n > kMaxSf2Bytes || !raw.append(buf, n)) { fclose(f); return false; }
    const bool err = ferror(f) != 0;
    fclose(f);
    return !err && load_memory(raw.data(), raw.size());
}

bool Sf2Bank::load_default() {
    if (const char* env = getenv("SF2_PATH"); env && *env && load(env)) return true;
    for (const char* path : kDefaultPaths)
        if (load(path)) return true;
    return false;
}

#else

bool Sf2Bank::load(abi::IoRing& ring, const char* path) {
    if (!path || !*path || usr::starts_with(path, "/dev/snd/")) return false;
    usr::init_heap(&ring);
    const int32_t fd = usr::p9_open(ring, path, abi::kOpenRead);
    if (fd < 0) return false;

    int32_t shm_id = 0;
    uintptr_t shm_va = 0;
    uint32_t shm_len = 0;
    bool service = false, ok = true;
    usr::Vec<uint8_t> raw;
    for (;;) {
        const size_t off = raw.size();
        if (off >= kMaxSf2Bytes) { ok = false; break; }
        int32_t n = 0;
        if (!service) {
            if (!raw.resize(off + 4096u)) { ok = false; break; }
            abi::Sqe q = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(raw.data() + off), 4096u, 0, 2);
            q.aux[1] = off;
            n = usr::ring_call(ring, q);
            if (!off && n == abi::kErrInval) { (void)raw.resize(0); service = true; }
            else {
                (void)raw.resize(off + (n > 0 ? static_cast<size_t>(n) : 0u));
                if (n <= 0) { ok = n == 0; break; }
                continue;
            }
        }
        if (!shm_va) {
            shm_len = 65536u, shm_id = usr::shm_create(ring, shm_len);
            if (shm_id <= 0) shm_len = 4096u, shm_id = usr::shm_create(ring, shm_len);
            if (shm_id <= 0 || !(shm_va = usr::shm_map(ring, static_cast<uint32_t>(shm_id), shm_len))) { ok = false; break; }
        }
        abi::Sqe q = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, shm_len, 0, 207);
        q.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply, q.aux[0] = static_cast<uint32_t>(shm_id), q.aux[1] = off;
        n = usr::call_service(ring, q);
        if (n <= 0) { ok = n == 0; break; }
        if (off + static_cast<size_t>(n) > kMaxSf2Bytes || !raw.append(reinterpret_cast<const uint8_t*>(shm_va), static_cast<size_t>(n))) { ok = false; break; }
    }
    if (shm_id > 0) (void)usr::shm_unmap(ring, static_cast<uint32_t>(shm_id));
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 108));
    return ok && load_memory(raw.data(), raw.size());
}

bool Sf2Bank::load(const char* path) {
    abi::IoRing* const ring = usr::heap_ring();
    return ring && load(*ring, path);
}

bool Sf2Bank::load_default(abi::IoRing& ring) {
    usr::Vec<char> env;
    if (usr::read_all(ring, "/proc/env", env) && env.size() > 1u)
        if (const char* p = usr::env_value(env.data(), env.size() - 1u, "SF2_PATH", 8); p && *p && load(ring, p)) return true;
    for (const char* path : kDefaultPaths)
        if (load(ring, path)) return true;
    return false;
}

bool Sf2Bank::load_default() {
    abi::IoRing* const ring = usr::heap_ring();
    return ring && load_default(*ring);
}

bool Sf2Bank::probe_shared(abi::IoRing& ring) {
    if (_shared) return true;
    usr::init_heap(&ring);
    Sf2Bank* const bank = usr::make<Sf2Bank>();
    if (!bank || !bank->load_default(ring)) {
        if (bank) usr::destroy(bank);
        return false;
    }
    _shared = bank;
    usr::KlogLine(ring).s("[snd-srv] SF2 bank loaded: ").u(static_cast<uint32_t>(bank->presets().size())).s(" presets, ")
        .u(static_cast<uint32_t>(bank->sample_count() / 1024u)).s(" KiSamples");
    return true;
}

#endif

// --- Sf2Synth ---

void Sf2Synth::set_bank(const Sf2Bank* bank) { _bank = bank, reset(); }

void Sf2Synth::reset() {
    for (Channel& c : _channels) c = {};
    for (Voice& v : _voices) v = {};
    _active = _seq = _note_seq = _have = 0, _status = 0;
}

void Sf2Synth::write(uint8_t b) {
    if (b >= 0xF8u) { if (b == 0xFFu) reset(); return; }
    if (b & 0x80u) { _status = b, _have = 0; return; }
    if (_status < 0x80u || _status >= 0xF0u) return;
    _data[_have++] = b;
    const uint32_t kind = _status >> 4;
    if (_have < (kind == 0xCu || kind == 0xDu ? 1u : 2u)) return;
    _have = 0, message();
}

void Sf2Synth::message() {
    const uint32_t ch = _status & 15u;
    switch (_status >> 4) {
    case 0x8u: return note_off(ch, _data[0]);
    case 0x9u: return _data[1] ? note_on(ch, _data[0], _data[1]) : note_off(ch, _data[0]);
    case 0xBu: return control(ch, _data[0], _data[1]);
    case 0xCu: _channels[ch].program = _data[0]; return;
    case 0xEu: _channels[ch].bend = static_cast<int16_t>((_data[0] | _data[1] << 7) - 8192); return;
    default: return;
    }
}

void Sf2Synth::control(uint32_t ch, uint8_t num, uint8_t val) {
    enum : uint8_t {
        kBankMsb = 0, kMod = 1, kDataMsb = 6, kVol = 7, kPan = 10, kExpr = 11, kBankLsb = 32, kDataLsb = 38,
        kSustain = 64, kNrpnLsb = 98, kNrpnMsb = 99, kRpnLsb = 100, kRpnMsb = 101, kSoundOff = 120, kResetCtrl = 121, kNotesOff = 123,
    };
    Channel& c = _channels[ch];
    switch (num) {
    case kBankMsb: c.bank_msb = val; return;
    case kBankLsb: c.bank_lsb = val; return;
    case kMod: c.modulation = val; return;
    case kDataMsb: if (!c.rpn_msb && !c.rpn_lsb) c.bend_semi = val < 24u ? val : 24u; return;
    case kDataLsb: if (!c.rpn_msb && !c.rpn_lsb) c.bend_cents = val < 100u ? val : 99u; return;
    case kVol: c.volume = val; return;
    case kPan: c.pan = val; return;
    case kExpr: c.expression = val; return;
    case kSustain:
        c.sustain = val >= 64u;
        if (!c.sustain)
            for (Voice& v : _voices)
                if (v.active && v.channel == ch && v.sustained) v.sustained = false, release_voice(v);
        return;
    case kNrpnLsb: case kNrpnMsb: c.rpn_msb = c.rpn_lsb = 127; return;
    case kRpnLsb: c.rpn_lsb = val; return;
    case kRpnMsb: c.rpn_msb = val; return;
    case kSoundOff:
        for (Voice& v : _voices) if (v.active && v.channel == ch) deactivate(v);
        return;
    case kResetCtrl:
        c.modulation = 0, c.expression = 127, c.bend = 0, c.rpn_msb = c.rpn_lsb = 127;
        return control(ch, kSustain, 0);
    default:
        if (num >= kNotesOff)
            for (Voice& v : _voices)
                if (v.active && v.channel == ch && v.stage != kRelease) v.sustained = false, release_voice(v);
    }
}

void Sf2Synth::deactivate(Voice& v) {
    if (!v.active) return;
    v.active = v.sustained = false, --_active;
}

void Sf2Synth::release_voice(Voice& v) {
    if (!v.active || v.stage == kRelease) return;
    if (v.stage == kDelay || (v.stage == kAttack && v.env_amp == 0)) return deactivate(v);
    if (v.stage == kAttack) {
        const uint32_t amp = v.env_amp >> 9;
        uint32_t lo = 0, hi = kMaxCb;
        while (lo < hi) { const uint32_t m = (lo + hi) >> 1; if (kTab.cb_gain[m] > amp) lo = m + 1u; else hi = m; }
        v.env_cb = lo << 16;
    } else if (v.stage == kHold) v.env_cb = 0;
    v.stage = kRelease;
}

Sf2Synth::Voice& Sf2Synth::alloc_voice() {
    for (Voice& v : _voices) if (!v.active) return v;
    Voice* best = &_voices[0];
    for (uint32_t i = 1; i < kVoices; ++i) {
        Voice& a = _voices[i];
        const bool ar = a.stage == kRelease, br = best->stage == kRelease;
        if (ar != br ? ar : (ar ? a.env_cb > best->env_cb : a.age < best->age)) best = &a;
    }
    return deactivate(*best), *best;
}

void Sf2Synth::note_off(uint32_t ch, uint8_t note) {
    for (Voice& v : _voices) {
        if (!v.active || v.channel != ch || v.note != note || v.stage == kRelease || v.sustained) continue;
        if (_channels[ch].sustain) v.sustained = true;
        else release_voice(v);
    }
}

void Sf2Synth::note_on(uint32_t ch, uint8_t note, uint8_t vel) {
    if (!loaded()) return;
    const Channel& c = _channels[ch];
    const Sf2Bank::Preset* const pr = _bank->find_preset(c.bank_msb, c.program, ch == kDrums);
    if (!pr || pr->bag_start == pr->bag_end) return;

    const auto &pbags = _bank->pbags(), &ibags = _bank->ibags();
    const auto &pgens = _bank->pgens(), &igens = _bank->igens();
    const auto &insts = _bank->insts();
    const auto &shdrs = _bank->shdrs();
    const uint32_t note_id = ++_note_seq;

    Zone gpz{}, probe{};
    uint32_t pb = pr->bag_start;
    eval_bag(probe, pbags[pb], pgens, true);
    if (probe.target < 0) gpz = probe, ++pb;

    for (; pb < pr->bag_end; ++pb) {
        Zone pz = gpz;
        eval_bag(pz, pbags[pb], pgens, true);
        if (pz.target < 0 || note < pz.key_lo || note > pz.key_hi || vel < pz.vel_lo || vel > pz.vel_hi) continue;
        const Sf2Bank::Inst& in = insts[static_cast<size_t>(pz.target)];
        if (in.bag_start == in.bag_end) continue;

        Zone giz = Zone::inst_default(), iprobe = giz;
        uint32_t ib = in.bag_start;
        eval_bag(iprobe, ibags[ib], igens, false);
        if (iprobe.target < 0) giz = iprobe, ++ib;

        for (; ib < in.bag_end; ++ib) {
            Zone z = giz;
            eval_bag(z, ibags[ib], igens, false);
            if (z.target < 0 || note < z.key_lo || note > z.key_hi || vel < z.vel_lo || vel > z.vel_hi) continue;

            z.coarse_tune += pz.coarse_tune, z.fine_tune += pz.fine_tune;
            z.scale_tuning = clamp_i32(z.scale_tuning + pz.scale_tuning, 0, 1200);
            z.init_atten = clamp_i32(z.init_atten + pz.init_atten, 0, 1440);
            z.pan = clamp_i32(z.pan + pz.pan, -500, 500);
            z.delay_vol += pz.delay_vol, z.attack_vol += pz.attack_vol, z.hold_vol += pz.hold_vol;
            z.decay_vol += pz.decay_vol, z.sustain_vol = clamp_i32(z.sustain_vol + pz.sustain_vol, 0, 1000);
            z.release_vol += pz.release_vol, z.vib_to_pitch += pz.vib_to_pitch, z.freq_vib += pz.freq_vib;
            z.key_to_hold += pz.key_to_hold, z.key_to_decay += pz.key_to_decay;

            const Sf2Bank::Sample& sh = shdrs[static_cast<size_t>(z.target)];
            const int64_t pool_n = static_cast<int64_t>(_bank->sample_count());
            const int64_t s0 = int64_t{sh.start} + z.start_off + int64_t{z.start_coarse} * 32768;
            const int64_t s1 = int64_t{sh.end} + z.end_off + int64_t{z.end_coarse} * 32768;
            const int64_t l0 = int64_t{sh.loop_start} + z.loop_start_off + int64_t{z.loop_start_coarse} * 32768;
            const int64_t l1 = int64_t{sh.loop_end} + z.loop_end_off + int64_t{z.loop_end_coarse} * 32768;
            if ((sh.type & 0x8000u) || !sh.rate || s0 < 0 || s1 > pool_n || s0 >= s1) continue;

            uint8_t mode = z.sample_modes & 3u;
            if (mode == 2u || ((mode == 1u || mode == 3u) && (l0 < s0 || l1 > s1 || l0 >= l1))) mode = 0u;

            if (z.excl_class) {
                for (Voice& ev : _voices)
                    if (ev.active && ev.channel == ch && ev.excl_class == z.excl_class && ev.note_id != note_id)
                        ev.rel_step = (1000u << 16) / 64u, ev.sustained = false, release_voice(ev);
            }

            const int32_t eff_note = (z.key_ov >= 0 && z.key_ov <= 127) ? z.key_ov : note;
            const uint8_t eff_vel = static_cast<uint8_t>((z.vel_ov >= 1 && z.vel_ov <= 127) ? z.vel_ov : vel);
            const int32_t root = (z.root_key >= 0 && z.root_key <= 127) ? z.root_key : (sh.root_key <= 127u ? sh.root_key : 60);
            const uint32_t delay_f = tc_to_frames(z.delay_vol, true), att_f = tc_to_frames(z.attack_vol, false);
            const uint32_t hold_f = tc_to_frames(z.hold_vol + (60 - eff_note) * z.key_to_hold, true);
            const uint32_t dec_f = tc_to_frames(z.decay_vol + (60 - eff_note) * z.key_to_decay, false);
            const uint32_t rel_f = tc_to_frames(z.release_vol, false);

            Voice& v = alloc_voice();
            v = {};
            v.pos = static_cast<uint64_t>(s0) << 16;
            v.start = static_cast<uint32_t>(s0), v.end = static_cast<uint32_t>(s1);
            v.loop_start = static_cast<uint32_t>(l0), v.loop_end = static_cast<uint32_t>(l1), v.rate = sh.rate;
            v.delay_rem = delay_f, v.hold_rem = hold_f;
            v.att_step = (kEnvMax + att_f - 1u) / att_f;
            v.dec_step = ((1000u << 16) + dec_f - 1u) / dec_f, v.rel_step = ((1000u << 16) + rel_f - 1u) / rel_f;
            const uint64_t lfo = scale_cents(706294ULL, clamp_i32(z.freq_vib, -4800, 4800), 24);
            v.lfo_step = static_cast<uint32_t>(lfo > (1u << 28) ? (1u << 28) : lfo);
            v.base_cents = (eff_note - root) * z.scale_tuning + z.coarse_tune * 100 + z.fine_tune + sh.pitch_corr;
            v.pan = static_cast<int16_t>(z.pan), v.vib_depth = static_cast<int16_t>(z.vib_to_pitch);
            v.init_atten = static_cast<uint16_t>((z.init_atten * 4 + 5) / 10), v.sustain_cb = static_cast<uint16_t>(z.sustain_vol);
            v.channel = static_cast<uint8_t>(ch), v.note = note, v.velocity = eff_vel;
            v.loop_mode = mode, v.excl_class = z.excl_class, v.age = ++_seq, v.note_id = note_id, v.active = true;
            ++_active;

            if (delay_f) v.stage = kDelay;
            else if (att_f > 1u) v.stage = kAttack;
            else v.env_amp = kEnvMax, v.stage = hold_f ? kHold : (v.sustain_cb ? kDecay : kSustain), target_gains(v, v.cur_l, v.cur_r);
        }
    }
}

void Sf2Synth::target_gains(const Voice& v, int32_t& gl, int32_t& gr) const {
    if (!v.active || v.stage == kDelay) { gl = gr = 0; return; }
    const Channel& c = _channels[v.channel];
    uint32_t cb = v.init_atten + kTab.midi_cb[v.velocity] + kTab.midi_cb[c.volume] + kTab.midi_cb[c.expression];
    if (v.stage >= kDecay) cb += v.env_cb >> 16;
    if (cb >= kMaxCb) { gl = gr = 0; return; }
    uint32_t g = kTab.cb_gain[cb];
    if (v.stage == kAttack) g = static_cast<uint32_t>((uint64_t{g} * (v.env_amp >> 9)) >> 15);
    const int32_t cc_pan = c.pan == 127u ? 500 : (static_cast<int32_t>(c.pan) - 64) * 500 / 63;
    const uint32_t idx = static_cast<uint32_t>((clamp_i32(v.pan + cc_pan, -500, 500) + 500) * 256 / 1000);
    gl = static_cast<int32_t>((g * kTab.pan_l[idx]) >> 15);
    gr = static_cast<int32_t>((g * kTab.pan_l[256u - idx]) >> 15);
}

void Sf2Synth::advance_env(Voice& v, uint32_t n) {
    while (n && v.active) {
        switch (v.stage) {
        case kDelay:
            if (v.delay_rem > n) { v.delay_rem -= n; return; }
            n -= v.delay_rem, v.delay_rem = 0, v.stage = kAttack;
            break;
        case kAttack: {
            const uint64_t next = uint64_t{v.env_amp} + uint64_t{v.att_step} * n;
            if (next < kEnvMax) { v.env_amp = static_cast<uint32_t>(next); return; }
            const uint32_t used = (kEnvMax - v.env_amp + v.att_step - 1u) / v.att_step;
            n = used < n ? n - used : 0u, v.env_amp = kEnvMax;
            v.stage = v.hold_rem ? kHold : (v.sustain_cb ? kDecay : kSustain);
            break;
        }
        case kHold:
            if (v.hold_rem > n) { v.hold_rem -= n; return; }
            n -= v.hold_rem, v.hold_rem = 0, v.stage = v.sustain_cb ? kDecay : kSustain;
            break;
        case kDecay: {
            const uint32_t goal = uint32_t{v.sustain_cb} << 16;
            const uint64_t next = uint64_t{v.env_cb} + uint64_t{v.dec_step} * n;
            if (next < goal && next < (uint64_t{kMaxCb} << 16)) { v.env_cb = static_cast<uint32_t>(next); return; }
            v.env_cb = goal;
            if (v.sustain_cb >= kMaxCb) return deactivate(v);
            v.stage = kSustain;
            return;
        }
        case kSustain:
            if (v.sustain_cb >= kMaxCb) deactivate(v);
            return;
        case kRelease: {
            const uint64_t next = uint64_t{v.env_cb} + uint64_t{v.rel_step} * n;
            if (next >= (uint64_t{kMaxCb} << 16)) return deactivate(v);
            v.env_cb = static_cast<uint32_t>(next);
            return;
        }
        }
    }
}

uint32_t Sf2Synth::voice_step(Voice& v, uint32_t n) {
    const Channel& c = _channels[v.channel];
    const int32_t bend = static_cast<int32_t>((int64_t{c.bend} * (int32_t{c.bend_semi} * 100 + c.bend_cents)) / 8192);
    const int32_t vib_depth = v.vib_depth + (int32_t{c.modulation} * 50) / 127;
    int32_t vib = 0;
    if (vib_depth) vib = (vib_depth * kTab.sine[v.lfo_phase >> 24]) >> 15, v.lfo_phase += v.lfo_step * n;
    const int32_t cents = clamp_i32(v.base_cents + bend + vib, -12000, 12000);
    int32_t oct = cents / 1200, rem = cents % 1200;
    if (rem < 0) rem += 1200, --oct;
    uint64_t s = (uint64_t{v.rate} * kTab.cents_q24[rem]) / kRate;
    const int32_t sh = oct - 8;
    s = sh >= 0 ? (s << sh) : (s >> (-sh));
    return static_cast<uint32_t>(s < 1u ? 1u : s > (1u << 24) ? (1u << 24) : s);
}

void Sf2Synth::render(int16_t* out, size_t frames) {
    if (!frames) return;
    if (silent() || !loaded()) { __builtin_memset(out, 0, frames * 2u * sizeof(int16_t)); return; }
    const int16_t* const smpl = _bank->samples();
    int32_t mix_l[kSubFrames], mix_r[kSubFrames];

    while (frames) {
        const uint32_t n = static_cast<uint32_t>(frames < kSubFrames ? frames : kSubFrames);
        __builtin_memset(mix_l, 0, n * sizeof(int32_t));
        __builtin_memset(mix_r, 0, n * sizeof(int32_t));

        for (Voice& v : _voices) {
            if (!v.active) continue;
            const uint32_t step = voice_step(v, n);
            advance_env(v, n);
            int32_t tl = 0, tr = 0;
            target_gains(v, tl, tr);
            const int32_t dl = (tl - v.cur_l) / static_cast<int32_t>(n), dr = (tr - v.cur_r) / static_cast<int32_t>(n);
            int32_t gl = v.cur_l, gr = v.cur_r;
            const bool looping = v.loop_mode == 1u || (v.loop_mode == 3u && v.stage != kRelease);
            const uint64_t loop_len = looping ? (uint64_t{v.loop_end - v.loop_start} << 16) : 0u;
            const uint64_t loop_end_q = uint64_t{v.loop_end} << 16, end_q = uint64_t{v.end} << 16;

            for (uint32_t i = 0; i < n; ++i) {
                if (looping && v.pos >= loop_end_q) {
                    v.pos -= loop_len;
                    if (v.pos >= loop_end_q) {
                        const uint32_t span = v.loop_end - v.loop_start;
                        const uint32_t past = static_cast<uint32_t>((v.pos >> 16) - v.loop_start);
                        v.pos = (uint64_t{v.loop_start + (past % span)} << 16) | (v.pos & 0xFFFFu);
                    }
                }
                if (v.pos >= end_q) { deactivate(v); break; }
                const uint32_t idx = static_cast<uint32_t>(v.pos >> 16);
                const uint32_t nxt = (looping && idx + 1u >= v.loop_end) ? v.loop_start : (idx + 1u < v.end ? idx + 1u : idx);
                const int32_t s0 = smpl[idx], s1 = smpl[nxt], frac = static_cast<int32_t>((v.pos & 0xFFFFu) >> 1);
                const int32_t sample = s0 + (((s1 - s0) * frac) >> 15);
                mix_l[i] += (sample * gl) >> 16, mix_r[i] += (sample * gr) >> 16;
                gl += dl, gr += dr, v.pos += step;
            }
            v.cur_l = tl, v.cur_r = tr;
        }

        for (uint32_t i = 0; i < n; ++i) {
            out[i * 2u] = static_cast<int16_t>(clamp_i32(mix_l[i], -32768, 32767));
            out[i * 2u + 1u] = static_cast<int16_t>(clamp_i32(mix_r[i], -32768, 32767));
        }
        out += n * 2u, frames -= n;
    }
}

} // namespace snd
