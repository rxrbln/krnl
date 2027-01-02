// Freestanding ELF32/ELF64 dynamic linker (ld.so) for krnl
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <stddef.h>
#include <stdint.h>

#include "abi/dyn.h"
#include "abi/ring.h"
#include "../common/env_text.h"
#include "../common/ring_client.h"
#include "../libc/dlfcn_ext.h"
#include "elf_ver.h"
#include "usr/usr.h"

extern "C" void* memset(void* dst, int c, size_t n) {
    auto* d = static_cast<volatile uint8_t*>(dst);
    for (size_t i = 0; i < n; ++i) d[i] = static_cast<uint8_t>(c);
    return dst;
}

namespace {

// ---- Minimal freestanding helpers (no libc dependency) ----

static int scmp(const char* a, const char* b) {
    while (*a && *a == *b) { ++a; ++b; }
    return static_cast<int>(static_cast<unsigned char>(*a)) -
           static_cast<int>(static_cast<unsigned char>(*b));
}

static void scpy(char* dst, size_t cap, const char* src) {
    size_t i = 0;
    while (src && src[i] && i + 1 < cap) { dst[i] = src[i]; ++i; }
    if (cap > 0) dst[i] = '\0';
}

static void mcpy(void* dst, const void* src, size_t n) {
    auto* d = static_cast<uint8_t*>(dst);
    const auto* s = static_cast<const uint8_t*>(src);
    for (size_t i = 0; i < n; ++i) d[i] = s[i];
}

static void mzero(void* dst, size_t n) {
    auto* d = static_cast<uint8_t*>(dst);
    for (size_t i = 0; i < n; ++i) d[i] = 0;
}

static bool align_up_checked(uintptr_t v, uintptr_t a, uintptr_t* out) {
    if (a <= 1u) { *out = v; return true; }
    if (v > ~static_cast<uintptr_t>(0) - (a - 1u)) return false;
    *out = (v + a - 1u) & ~(a - 1u);
    return true;
}

static uintptr_t align_up(uintptr_t v, uintptr_t a) {
    if (a <= 1) return v;
    return (v + a - 1u) & ~(a - 1u);
}

static uintptr_t align_down(uintptr_t v, uintptr_t a) {
    if (a <= 1) return v;
    return v & ~(a - 1u);
}

// ---- ELF32 / ELF64 structures ----

constexpr uint32_t kPtLoad     = 1;
constexpr uint32_t kPtDynamic  = 2;
constexpr uint32_t kPtTls      = 7;
constexpr uint32_t kPtGnuRelro = 0x6474e552u;

constexpr uint32_t kPfX = 1u << 0;
constexpr uint32_t kPfW = 1u << 1;
constexpr uint32_t kPfR = 1u << 2;

constexpr int64_t kDtNull        = 0;
constexpr int64_t kDtNeeded      = 1;
constexpr int64_t kDtPltrelsz    = 2;
constexpr int64_t kDtHash        = 4;
constexpr int64_t kDtStrtab      = 5;
constexpr int64_t kDtSymtab      = 6;
constexpr int64_t kDtRela        = 7;
constexpr int64_t kDtRelasz      = 8;
constexpr int64_t kDtRelaent     = 9;
constexpr int64_t kDtStrsz       = 10;
constexpr int64_t kDtInit        = 12;
constexpr int64_t kDtFini        = 13;
constexpr int64_t kDtSoname      = 14;
constexpr int64_t kDtRpath       = 15;
constexpr int64_t kDtSymbolic    = 16;
constexpr int64_t kDtRel         = 17;
constexpr int64_t kDtRelsz       = 18;
constexpr int64_t kDtRelent      = 19;
constexpr int64_t kDtPltrel      = 20;
constexpr int64_t kDtJmprel      = 23;
constexpr int64_t kDtBindNow     = 24;
constexpr int64_t kDtInitArray   = 25;
constexpr int64_t kDtFiniArray   = 26;
constexpr int64_t kDtInitArraysz = 27;
constexpr int64_t kDtFiniArraysz = 28;
constexpr int64_t kDtRunpath     = 29;
constexpr int64_t kDtFlags       = 30;
constexpr int64_t kDtGnuHash     = 0x6ffffef5LL;
constexpr int64_t kDtVersym      = 0x6ffffff0LL;
constexpr int64_t kDtFlags1      = 0x6ffffffbLL;
constexpr int64_t kDtVerdef      = 0x6ffffffcLL;
constexpr int64_t kDtVerdefnum   = 0x6ffffffdLL;
constexpr int64_t kDtVerneed     = 0x6ffffffeLL;
constexpr int64_t kDtVerneednum  = 0x6fffffffLL;

constexpr uint32_t kDfSymbolic   = 0x00000002u;
constexpr uint32_t kDfBindNow    = 0x00000008u;

constexpr uint32_t kDf1Now       = 0x00000001u;
constexpr uint32_t kDf1Global    = 0x00000002u;
constexpr uint32_t kDf1Nodelete  = 0x00000008u;
constexpr uint32_t kDf1Initfirst = 0x00000020u;
constexpr uint32_t kDf1Noopen    = 0x00000040u;

constexpr int kRtldLazy     = 0x0001;
constexpr int kRtldNow      = 0x0002;
constexpr int kRtldNoload   = 0x0004;
constexpr int kRtldGlobal   = 0x0100;
constexpr int kRtldNodelete = 0x1000;
constexpr int64_t kDtPltgot     = 3;
#if defined(__mips__)
constexpr int64_t kDtMipsLocalGotno   = 0x7000000aLL;
constexpr int64_t kDtMipsSymtabno     = 0x70000011LL;
constexpr int64_t kDtMipsGotsym       = 0x70000013LL;
#endif

constexpr uint8_t kStbLocal  = 0;
constexpr uint8_t kStbWeak   = 2;
constexpr uint16_t kShnUndef = 0;

#if __SIZEOF_POINTER__ == 8
struct ElfEhdr {
    uint8_t  e_ident[16];
    uint16_t e_type;
    uint16_t e_machine;
    uint32_t e_version;
    uint64_t e_entry;
    uint64_t e_phoff;
    uint64_t e_shoff;
    uint32_t e_flags;
    uint16_t e_ehsize;
    uint16_t e_phentsize;
    uint16_t e_phnum;
};
struct ElfPhdr {
    uint32_t p_type;
    uint32_t p_flags;
    uint64_t p_offset;
    uint64_t p_vaddr;
    uint64_t p_paddr;
    uint64_t p_filesz;
    uint64_t p_memsz;
    uint64_t p_align;
};
struct ElfDyn {
    int64_t  d_tag;
    uint64_t d_val;
};
struct ElfSym {
    uint32_t st_name;
    uint8_t  st_info;
    uint8_t  st_other;
    uint16_t st_shndx;
    uint64_t st_value;
    uint64_t st_size;
};
struct ElfRel {
    uint64_t r_offset;
    uint64_t r_info;
};
struct ElfRela {
    uint64_t r_offset;
    uint64_t r_info;
    int64_t  r_addend;
};
static inline uint32_t elf_r_sym(uint64_t info) { return static_cast<uint32_t>(info >> 32); }
static inline uint32_t elf_r_type(uint64_t info) {
#if defined(__mips__)
    return static_cast<uint32_t>(info & 0xFFu);
#else
    return static_cast<uint32_t>(info & 0xFFFFFFFFu);
#endif
}
#else
struct ElfEhdr {
    uint8_t  e_ident[16];
    uint16_t e_type;
    uint16_t e_machine;
    uint32_t e_version;
    uint32_t e_entry;
    uint32_t e_phoff;
    uint32_t e_shoff;
    uint32_t e_flags;
    uint16_t e_ehsize;
    uint16_t e_phentsize;
    uint16_t e_phnum;
};
struct ElfPhdr {
    uint32_t p_type;
    uint32_t p_offset;
    uint32_t p_vaddr;
    uint32_t p_paddr;
    uint32_t p_filesz;
    uint32_t p_memsz;
    uint32_t p_flags;
    uint32_t p_align;
};
struct ElfDyn {
    int32_t  d_tag;
    uint32_t d_val;
};
struct ElfSym {
    uint32_t st_name;
    uint32_t st_value;
    uint32_t st_size;
    uint8_t  st_info;
    uint8_t  st_other;
    uint16_t st_shndx;
};
struct ElfRel {
    uint32_t r_offset;
    uint32_t r_info;
};
struct ElfRela {
    uint32_t r_offset;
    uint32_t r_info;
    int32_t  r_addend;
};
static inline uint32_t elf_r_sym(uint32_t info) { return info >> 8; }
static inline uint32_t elf_r_type(uint32_t info) { return info & 0xFFu; }
#endif

// ---- Global dynamic linker state ----

constexpr size_t kMaxMods   = 64;
constexpr size_t kMaxNeeded = 16;
constexpr uintptr_t kTlsAlign = 64;

struct Module {
    bool      active;
    bool      closing;
    bool      relocated;
    bool      inited;
    bool      global;
    bool      bind_now;
    bool      symbolic;
    bool      nodelete;
    bool      noopen;
    bool      initfirst;
    bool      relro_applied;
    int       refcount;
    char      name[128];
    char      soname[64];
    uintptr_t base;
    uintptr_t map_lo;
    uintptr_t map_hi;
    const ElfDyn*          dynamic;
    size_t                 dynamic_sz;
    const ElfSym*          symtab;
    const char*            strtab;
    size_t                 strsz;
    const uint32_t*        hash;
    const uint32_t*        gnu_hash;
    uint32_t               symcount;
    const uint16_t*        versym;
    const ldso::ElfVerdef* verdef;
    size_t                 verdefnum;
    const ldso::ElfVerneed* verneed;
    size_t                 verneednum;
    const char*            rpath;
    const char*            runpath;
    uintptr_t rela, relasz, relaent;
    uintptr_t rel, relsz, relent;
    uintptr_t jmprel, pltrelsz, pltrel;
    uintptr_t pltgot, mips_local_gotno, mips_symtabno, mips_gotsym;
    uintptr_t init_fn, init_array, init_arraysz;
    uintptr_t fini_fn, fini_array, fini_arraysz;
    uintptr_t tls_image;
    size_t    tls_filesz;
    size_t    tls_memsz;
    size_t    tls_align;
    intptr_t  tls_offset;
    uintptr_t relro_va;
    size_t    relro_sz;
    uint32_t  seg_shms[8];
    size_t    seg_shm_count;
    uint32_t  needed_offs[kMaxNeeded];
    size_t    needed_count;
    Module*   deps[kMaxNeeded];
    size_t    dep_count;
    uintptr_t (*descs)[2]; // by symbol and one more, on the CPUs whose function pointers are descriptors
#if defined(__hppa__) && defined(__LP64__)
    mutable uintptr_t entry_opd[4]; // 32-byte OPD {0, 0, code, gp} for named_function()
#endif
};

static Module g_mods[kMaxMods];
static size_t g_mod_count = 0;
static size_t g_pagesz = 4096;
static size_t g_static_tls_total = 0;
static bool   g_env_bind_now = false;
static char g_last_err[128];
static bool g_has_err = false;

static void set_err(const char* a, const char* b = nullptr) {
    size_t p = 0;
    auto app = [&](const char* s) {
        while (s && *s && p + 1 < sizeof(g_last_err)) g_last_err[p++] = *s++;
    };
    app(a);
    if (b) { app(": "); app(b); }
    g_last_err[p] = '\0';
    g_has_err = true;
}

static void log_err(abi::IoRing& ring, const char* a, const char* b = nullptr) {
    char buf[192];
    size_t p = 0;
    auto app = [&](const char* s) {
        while (s && *s && p + 1 < sizeof(buf)) buf[p++] = *s++;
    };
    app("[ld.so] ");
    app(a);
    if (b) { app(": "); app(b); }
    if (p + 1 < sizeof(buf)) buf[p++] = '\n';
    int32_t fd = usr::p9_open(ring, "/dev/cons", abi::kOpenWrite);
    if (fd >= 0) {
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                                 reinterpret_cast<uintptr_t>(buf), static_cast<uint32_t>(p), 0, 0));
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
    }
}

// ---- Kernel ring wrappers ----

constexpr size_t kMaxMapLen = 0x7FFFF000u;

static void* sys_mmap(abi::IoRing& ring, uintptr_t hint, size_t len, uint32_t flags) {
    if (len == 0 || len > kMaxMapLen || static_cast<size_t>(static_cast<uint32_t>(len)) != len) return nullptr;
    uint64_t out_va = 0;
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kMap, 0, hint, static_cast<uint32_t>(len), flags, 10);
    sq.aux[0] = reinterpret_cast<uintptr_t>(&out_va);
    if (usr::ring_call(ring, sq) != abi::kErrOk || out_va == 0) return nullptr;
    return reinterpret_cast<void*>(static_cast<uintptr_t>(out_va));
}

static void sys_munmap(abi::IoRing& ring, uintptr_t va, size_t len) {
    if (va == 0 || len == 0 || len > kMaxMapLen || static_cast<size_t>(static_cast<uint32_t>(len)) != len) return;
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kUnmap, 0, va, static_cast<uint32_t>(len), 0, 11);
    (void)usr::ring_call(ring, sq);
}

static bool sys_mprotect(abi::IoRing& ring, uintptr_t va, size_t len, uint32_t prot) {
    if (len == 0) return true;
    if (len > kMaxMapLen || static_cast<size_t>(static_cast<uint32_t>(len)) != len) return false;
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kProtect, 0, va, static_cast<uint32_t>(len), prot, 12);
    return usr::ring_call(ring, sq) == abi::kErrOk;
}

static size_t cstr_len(const char* s) {
    size_t n = 0;
    while (s && s[n] != '\0') ++n;
    return n;
}

static int32_t shm_cache_lookup(abi::IoRing& ring, const char* key, size_t key_len, uint64_t tag) {
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kShmCache, 0, reinterpret_cast<uintptr_t>(key),
                                static_cast<uint32_t>(key_len), abi::kShmCacheLookup, 16);
    sq.offset = tag;
    return usr::ring_call(ring, sq);
}

static int32_t shm_cache_publish(abi::IoRing& ring, uint32_t sid, const char* key, size_t key_len, uint64_t tag) {
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kShmCache, sid, reinterpret_cast<uintptr_t>(key),
                                static_cast<uint32_t>(key_len), abi::kShmCachePublish, 17);
    sq.offset = tag;
    return usr::ring_call(ring, sq);
}

static bool shm_map_fixed(abi::IoRing& ring, uint32_t sid, uintptr_t va, size_t len, uint32_t prot) {
    if (len == 0 || len > kMaxMapLen || static_cast<size_t>(static_cast<uint32_t>(len)) != len) return false;
    uint64_t out_va = 0;
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kShmMap, sid, va, static_cast<uint32_t>(len), prot, 18);
    sq.aux[0] = reinterpret_cast<uintptr_t>(&out_va);
    return usr::ring_call(ring, sq) == abi::kErrOk && out_va == va;
}

static uint32_t g_read_shm_id = 0;
static uint8_t* g_read_shm_buf = nullptr;
constexpr size_t kReadShmBytes = 65536u;

static bool ensure_read_shm(abi::IoRing& ring) {
    if (g_read_shm_buf) return true;
    const int32_t sid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kReadShmBytes, 0, 14));
    if (sid <= 0) return false;
    const uintptr_t va = usr::shm_map(ring, static_cast<uint32_t>(sid));
    if (va == 0) {
        (void)usr::shm_unmap(ring, static_cast<uint32_t>(sid));
        return false;
    }
    g_read_shm_id = static_cast<uint32_t>(sid);
    g_read_shm_buf = reinterpret_cast<uint8_t*>(va);
    return true;
}

static int32_t ring_call_retry(abi::IoRing& ring, const abi::Sqe& sq) {
    int32_t r;
    while ((r = usr::ring_call(ring, sq)) == abi::kErrAgain) {}
    return r;
}

static bool sys_read_exact(abi::IoRing& ring, int32_t fd, uint64_t off, void* dst, size_t len) {
    auto* p = static_cast<uint8_t*>(dst);
    size_t done = 0;
    const bool have_shm = ensure_read_shm(ring);
    while (done < len) {
        size_t chunk = len - done;
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, 0, 0, 13);
        sq.aux[1] = off + done;
        bool did_shm = false;
        if (have_shm) {
            if (chunk > kReadShmBytes) chunk = kReadShmBytes;
            sq.len = static_cast<uint32_t>(chunk);
            sq.flags = static_cast<uint8_t>(abi::kSqeFlagWaitReply | abi::kSqeFlagShm);
            sq.aux[0] = g_read_shm_id;
            did_shm = true;
        } else {
            if (chunk > sizeof(abi::IpcMsg::data)) chunk = sizeof(abi::IpcMsg::data);
            sq.addr = reinterpret_cast<uintptr_t>(p + done);
            sq.len = static_cast<uint32_t>(chunk);
            sq.flags = abi::kSqeFlagWaitReply;
        }
        int32_t r = ring_call_retry(ring, sq);
        if (r < 0 && did_shm) {
            // Fallback to inline read (e.g. kernel-served /boot files).
            size_t small = len - done;
            if (small > 4096u) small = 4096u;
            sq.addr = reinterpret_cast<uintptr_t>(p + done);
            sq.len = static_cast<uint32_t>(small);
            sq.flags = 0;
            sq.aux[0] = 0;
            did_shm = false;
            r = ring_call_retry(ring, sq);
        }
        if (r <= 0) return false;
        const size_t got = static_cast<size_t>(r) < chunk ? static_cast<size_t>(r) : chunk;
        if (did_shm) mcpy(p + done, g_read_shm_buf, got);
        done += got;
    }
    return true;
}

// ---- ELF hash functions ----

static uint32_t sysv_hash(const char* name) {
    uint32_t h = 0;
    for (const auto* s = reinterpret_cast<const unsigned char*>(name); *s; ++s) {
        h = (h << 4) + *s;
        const uint32_t g = h & 0xF0000000u;
        if (g) h ^= g >> 24;
        h &= ~g;
    }
    return h;
}

static uint32_t gnu_hash_fn(const char* name) {
    uint32_t h = 5381u;
    for (const auto* s = reinterpret_cast<const unsigned char*>(name); *s; ++s) {
        h = (h << 5) + h + *s;
    }
    return h;
}

static bool ptr_in_mod(const Module& m, const void* p, size_t sz) {
    if (!p) return false;
    if (m.map_hi <= m.map_lo) return true;
    const uintptr_t a = reinterpret_cast<uintptr_t>(p);
    return a >= m.map_lo && a <= m.map_hi && sz <= m.map_hi - a;
}

static bool cstr_in_mod(const Module& m, const char* s) {
    if (!s) return false;
    if (m.map_hi <= m.map_lo) return true;
    const uintptr_t a = reinterpret_cast<uintptr_t>(s);
    if (a < m.map_lo || a >= m.map_hi) return false;
    uintptr_t limit = m.map_hi;
    if (m.strtab && m.strsz > 0) {
        const uintptr_t sb = reinterpret_cast<uintptr_t>(m.strtab);
        if (a >= sb && sb <= m.map_hi && m.strsz <= m.map_hi - sb) {
            const uintptr_t se = sb + m.strsz;
            if (a < se && se < limit) limit = se;
        }
    }
    const size_t max_len = static_cast<size_t>(limit - a);
    for (size_t i = 0; i < max_len; ++i) {
        if (s[i] == '\0') return true;
    }
    return false;
}

static const ElfSym* find_sym_in_mod(const Module& m, const char* name,
                                     const ldso::VerQuery& req_ver = {},
                                     ldso::VerMatch* out_match = nullptr) {
    if (out_match) *out_match = ldso::VerMatch::kNone;
    if (!m.symtab || !m.strtab) return nullptr;

    const ElfSym* best_sym = nullptr;
    ldso::VerMatch best_match = ldso::VerMatch::kNone;

    auto consider = [&](uint32_t idx) -> bool {
        if (m.symcount && idx >= m.symcount) return false;
        const ElfSym* sym = &m.symtab[idx];
        if (!ptr_in_mod(m, sym, sizeof(ElfSym))) return false;
        if (sym->st_shndx == kShnUndef) return false;
        if (m.strsz && sym->st_name >= m.strsz) return false;
        const char* sname = m.strtab + sym->st_name;
        if (!cstr_in_mod(m, sname)) return false;
        if (scmp(sname, name) != 0) return false;
        const ldso::VerMatch vm = ldso::match_symbol_version(
            m.versym, m.verdef, m.verdefnum, m.strtab, idx, req_ver, m.map_lo, m.map_hi);
        if (vm == ldso::VerMatch::kNone) return false;
        if (static_cast<uint8_t>(vm) > static_cast<uint8_t>(best_match)) {
            best_sym = sym;
            best_match = vm;
            if (vm == ldso::VerMatch::kExact) return true;
        }
        return false;
    };

    constexpr uint32_t kMaxHashSteps = 65536u;

    if (m.gnu_hash) {
        if (!ptr_in_mod(m, m.gnu_hash, 4u * sizeof(uint32_t))) return nullptr;
        const uint32_t nbuckets  = m.gnu_hash[0];
        const uint32_t symoffset = m.gnu_hash[1];
        const uint32_t bloom_sz  = m.gnu_hash[2];
        const uint32_t bloom_sh  = m.gnu_hash[3];
        if (nbuckets == 0 || bloom_sz == 0 || nbuckets > 0x100000u || bloom_sz > 0x100000u) return nullptr;
        const auto* bloom = reinterpret_cast<const uintptr_t*>(m.gnu_hash + 4);
        const auto* buckets = reinterpret_cast<const uint32_t*>(bloom + bloom_sz);
        const uint32_t* chains = buckets + nbuckets;
        if (!ptr_in_mod(m, bloom, static_cast<size_t>(bloom_sz) * sizeof(uintptr_t)) ||
            !ptr_in_mod(m, buckets, static_cast<size_t>(nbuckets) * sizeof(uint32_t))) return nullptr;

        const uint32_t h = gnu_hash_fn(name);
        constexpr unsigned kWordBits = sizeof(uintptr_t) * 8u;
        const uintptr_t word = bloom[(h / kWordBits) % bloom_sz];
        const uintptr_t mask = (static_cast<uintptr_t>(1) << (h % kWordBits)) |
                               (static_cast<uintptr_t>(1) << ((h >> bloom_sh) % kWordBits));
        if ((word & mask) != mask) return nullptr;

        uint32_t idx = buckets[h % nbuckets];
        if (idx < symoffset) return nullptr;
        for (uint32_t step = 0; step < kMaxHashSteps; ++step) {
            if (!ptr_in_mod(m, &chains[idx - symoffset], sizeof(uint32_t))) break;
            const uint32_t ch = chains[idx - symoffset];
            if ((ch | 1u) == (h | 1u)) {
                if (consider(idx)) break;
            }
            if (ch & 1u) break;
            ++idx;
        }
        if (out_match) *out_match = best_match;
        return best_sym;
    }
    if (m.hash) {
        if (!ptr_in_mod(m, m.hash, 2u * sizeof(uint32_t))) return nullptr;
        const uint32_t nbuckets = m.hash[0];
        const uint32_t nchain   = m.hash[1];
        if (nbuckets == 0 || nchain == 0 || nbuckets > 0x100000u || nchain > 0x100000u) return nullptr;
        const uint32_t* buckets = m.hash + 2;
        const uint32_t* chains  = buckets + nbuckets;
        if (!ptr_in_mod(m, buckets, static_cast<size_t>(nbuckets) * sizeof(uint32_t)) ||
            !ptr_in_mod(m, chains, static_cast<size_t>(nchain) * sizeof(uint32_t))) return nullptr;
        const uint32_t h = sysv_hash(name);
        uint32_t steps = 0;
        for (uint32_t idx = buckets[h % nbuckets]; idx != 0 && idx < nchain && steps < kMaxHashSteps; idx = chains[idx], ++steps) {
            if (consider(idx)) break;
        }
        if (out_match) *out_match = best_match;
        return best_sym;
    }
    return nullptr;
}

static bool lookup_symbol(const char* name, const ldso::VerQuery& req_ver,
                          const Module* skip_mod, const Module* extra_mod,
                          size_t start_idx, const Module* symbolic_mod,
                          uintptr_t* out_addr, const Module** out_mod,
                          const ElfSym** out_sym) {
    const Module* best_mod = nullptr;
    const ElfSym* best_sym = nullptr;
    uint8_t best_rank = 0; // 4=strong+exact, 3=strong+fallback, 2=weak+exact, 1=weak+fallback

    auto check_mod = [&](const Module& m) -> bool {
        ldso::VerMatch vm = ldso::VerMatch::kNone;
        const ElfSym* sym = find_sym_in_mod(m, name, req_ver, &vm);
        if (!sym || vm == ldso::VerMatch::kNone) return false;
        const uint8_t bind = static_cast<uint8_t>(sym->st_info >> 4);
        if (bind == kStbLocal) return false;
        const bool is_weak = (bind == kStbWeak);
        const uint8_t rank = static_cast<uint8_t>((is_weak ? 0u : 2u) +
                                                  (vm == ldso::VerMatch::kExact ? 2u : 1u));
        if (rank > best_rank) {
            best_rank = rank;
            best_mod = &m;
            best_sym = sym;
            if (rank == 4u) return true;
        }
        return false;
    };

    if (symbolic_mod && symbolic_mod->active && symbolic_mod != skip_mod) {
        if (check_mod(*symbolic_mod)) {
            if (out_addr) *out_addr = best_mod->base + static_cast<uintptr_t>(best_sym->st_value);
            if (out_mod)  *out_mod  = best_mod;
            if (out_sym)  *out_sym  = best_sym;
            return true;
        }
    }

    for (size_t i = start_idx; i < g_mod_count; ++i) {
        const Module& m = g_mods[i];
        if (!m.active || &m == skip_mod || &m == symbolic_mod) continue;
        if (!m.global && &m != extra_mod) continue;
        if (check_mod(m)) break;
    }

    if (best_sym && best_mod) {
        if (out_addr) *out_addr = best_mod->base + static_cast<uintptr_t>(best_sym->st_value);
        if (out_mod)  *out_mod  = best_mod;
        if (out_sym)  *out_sym  = best_sym;
        return true;
    }
    return false;
}

static bool lookup_symbol(const char* name, const Module* skip_mod,
                          const Module* extra_mod,
                          uintptr_t* out_addr, const Module** out_mod,
                          const ElfSym** out_sym) {
    return lookup_symbol(name, ldso::VerQuery{}, skip_mod, extra_mod, 0, nullptr,
                         out_addr, out_mod, out_sym);
}

// ---- Dynamic section parsing ----

static uintptr_t dyn_ptr(const Module& m, uintptr_t val) {
    // Some linkers emit unadjusted vaddrs, others pre-adjusted; on ET_DYN vaddrs < base need +base.
    if (val == 0) return 0;
    return (m.base != 0 && val < m.base) ? (m.base + val) : val;
}

static uint32_t compute_symcount(const Module& m) {
    if (m.hash) {
        if (!ptr_in_mod(m, m.hash, 2u * sizeof(uint32_t))) return 0;
        return m.hash[1];
    }
    if (m.gnu_hash) {
        if (!ptr_in_mod(m, m.gnu_hash, 4u * sizeof(uint32_t))) return 0;
        const uint32_t nbuckets  = m.gnu_hash[0];
        const uint32_t symoffset = m.gnu_hash[1];
        const uint32_t bloom_sz  = m.gnu_hash[2];
        if (nbuckets == 0 || nbuckets > 0x100000u || bloom_sz > 0x100000u) return symoffset;
        const auto* bloom = reinterpret_cast<const uintptr_t*>(m.gnu_hash + 4);
        const auto* buckets = reinterpret_cast<const uint32_t*>(bloom + bloom_sz);
        const uint32_t* chains = buckets + nbuckets;
        if (!ptr_in_mod(m, bloom, static_cast<size_t>(bloom_sz) * sizeof(uintptr_t)) ||
            !ptr_in_mod(m, buckets, static_cast<size_t>(nbuckets) * sizeof(uint32_t))) return symoffset;
        uint32_t max_sym = 0;
        for (uint32_t i = 0; i < nbuckets; ++i) {
            if (buckets[i] > max_sym) max_sym = buckets[i];
        }
        // GNU ld writes 1 for a program that exports nothing: how many symbols it uses is not known then
        if (max_sym < symoffset) return symoffset > 1u ? symoffset : 0u;
        for (uint32_t step = 0; step < 0x100000u; ++step) {
            if (!ptr_in_mod(m, &chains[max_sym - symoffset], sizeof(uint32_t))) return max_sym;
            if ((chains[max_sym - symoffset] & 1u) != 0u) break;
            ++max_sym;
        }
        return max_sym + 1u;
    }
#if defined(__mips__)
    if (m.mips_symtabno) return static_cast<uint32_t>(m.mips_symtabno);
#endif
    return 0;
}

static void parse_dynamic(Module& m) {
    if (!m.dynamic || !ptr_in_mod(m, m.dynamic, sizeof(ElfDyn))) return;
    uint32_t soname_off = 0;
    uint32_t rpath_off = 0;
    uint32_t runpath_off = 0;
    const size_t max_entries = (m.dynamic_sz >= sizeof(ElfDyn))
        ? (m.dynamic_sz / sizeof(ElfDyn) < 4096u ? m.dynamic_sz / sizeof(ElfDyn) : 4096u)
        : 4096u;
    for (size_t idx = 0; idx < max_entries; ++idx) {
        const ElfDyn* d = m.dynamic + idx;
        if (!ptr_in_mod(m, d, sizeof(ElfDyn))) break;
        if (d->d_tag == kDtNull) break;
        const auto val = static_cast<uintptr_t>(d->d_val);
        switch (d->d_tag) {
            case kDtStrtab:      m.strtab = reinterpret_cast<const char*>(dyn_ptr(m, val)); break;
            case kDtStrsz:       m.strsz = val; break;
            case kDtSymtab:      m.symtab = reinterpret_cast<const ElfSym*>(dyn_ptr(m, val)); break;
            case kDtHash:        m.hash = reinterpret_cast<const uint32_t*>(dyn_ptr(m, val)); break;
            case kDtGnuHash:     m.gnu_hash = reinterpret_cast<const uint32_t*>(dyn_ptr(m, val)); break;
            case kDtVersym:      m.versym = reinterpret_cast<const uint16_t*>(dyn_ptr(m, val)); break;
            case kDtVerdef:      m.verdef = reinterpret_cast<const ldso::ElfVerdef*>(dyn_ptr(m, val)); break;
            case kDtVerdefnum:   m.verdefnum = val; break;
            case kDtVerneed:     m.verneed = reinterpret_cast<const ldso::ElfVerneed*>(dyn_ptr(m, val)); break;
            case kDtVerneednum:  m.verneednum = val; break;
            case kDtRela:        m.rela = dyn_ptr(m, val); break;
            case kDtRelasz:      m.relasz = val; break;
            case kDtRelaent:     m.relaent = val; break;
            case kDtRel:         m.rel = dyn_ptr(m, val); break;
            case kDtRelsz:       m.relsz = val; break;
            case kDtRelent:      m.relent = val; break;
            case kDtJmprel:      m.jmprel = dyn_ptr(m, val); break;
            case kDtPltgot:      m.pltgot = dyn_ptr(m, val); break;
#if defined(__mips__)
            case kDtMipsLocalGotno:   m.mips_local_gotno = val; break;
            case kDtMipsSymtabno:     m.mips_symtabno = val; break;
            case kDtMipsGotsym:       m.mips_gotsym = val; break;
#endif
            case kDtPltrelsz:    m.pltrelsz = val; break;
            case kDtPltrel:      m.pltrel = val; break;
            case kDtBindNow:     m.bind_now = true; break;
            case kDtSymbolic:    m.symbolic = true; break;
            case kDtFlags:
                if (val & kDfBindNow)  m.bind_now = true;
                if (val & kDfSymbolic) m.symbolic = true;
                break;
            case kDtFlags1:
                if (val & kDf1Now)       m.bind_now = true;
                if (val & kDf1Global)    m.global = true;
                if (val & kDf1Nodelete)  m.nodelete = true;
                if (val & kDf1Initfirst) m.initfirst = true;
                if (val & kDf1Noopen)    m.noopen = true;
                break;
            case kDtInit:        m.init_fn = dyn_ptr(m, val); break;
            case kDtFini:        m.fini_fn = dyn_ptr(m, val); break;
            case kDtInitArray:   m.init_array = dyn_ptr(m, val); break;
            case kDtInitArraysz: m.init_arraysz = val; break;
            case kDtFiniArray:   m.fini_array = dyn_ptr(m, val); break;
            case kDtFiniArraysz: m.fini_arraysz = val; break;
            case kDtSoname:      soname_off = static_cast<uint32_t>(val); break;
            case kDtRpath:       rpath_off = static_cast<uint32_t>(val); break;
            case kDtRunpath:     runpath_off = static_cast<uint32_t>(val); break;
            case kDtNeeded:
                if (m.needed_count < kMaxNeeded) m.needed_offs[m.needed_count++] = static_cast<uint32_t>(val);
                break;
            default: break;
        }
    }
    if (m.strtab && !ptr_in_mod(m, m.strtab, 1u)) {
        m.strtab = nullptr;
        m.strsz = 0;
    }
    if (m.strtab && m.strsz > 0 && !ptr_in_mod(m, m.strtab, m.strsz)) {
        m.strsz = (m.map_hi > reinterpret_cast<uintptr_t>(m.strtab))
                      ? static_cast<size_t>(m.map_hi - reinterpret_cast<uintptr_t>(m.strtab))
                      : 0u;
    }
    if (m.strtab) {
        auto valid_str = [&](uint32_t off) {
            return (m.strsz == 0 || off < m.strsz) && cstr_in_mod(m, m.strtab + off);
        };
        if (soname_off && valid_str(soname_off))  scpy(m.soname, sizeof(m.soname), m.strtab + soname_off);
        if (rpath_off && valid_str(rpath_off))    m.rpath = m.strtab + rpath_off;
        if (runpath_off && valid_str(runpath_off)) m.runpath = m.strtab + runpath_off;
    }
    if (g_env_bind_now) m.bind_now = true;
    m.symcount = compute_symcount(m);
}

// ---- /proc/env & /proc/argv helpers ----

static size_t read_proc_text(abi::IoRing& ring, const char* path, char* buf, size_t cap) {
    if (!buf || cap < 2) return 0;
    const int32_t fd = usr::p9_open(ring, path, abi::kOpenRead);
    if (fd < 0) return 0;
    size_t total = 0;
    while (total + 1 < cap) {
        size_t chunk = (cap - 1) - total;
        if (chunk > 4096u) chunk = 4096u;
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd),
                                    reinterpret_cast<uintptr_t>(buf + total),
                                    static_cast<uint32_t>(chunk), 0, 21);
        sq.aux[1] = total;
        const int32_t r = ring_call_retry(ring, sq);
        if (r <= 0) break;
        total += static_cast<size_t>(r);
    }
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
    buf[total] = '\0';
    return total;
}

static bool read_env_var(abi::IoRing& ring, const char* var_name, char* out, size_t cap) {
    if (!out || cap == 0) return false;
    out[0] = '\0';
    char env_buf[2048];
    const size_t len = read_proc_text(ring, "/proc/env", env_buf, sizeof(env_buf));
    if (len == 0) return false;
    const char* val = usr::env_value(env_buf, len, var_name, cstr_len(var_name));
    if (!val) return false;
    scpy(out, cap, val);
    return true;
}

// ---- Module loading & search paths ----

static const char* path_basename(const char* p) {
    const char* b = p;
    for (const char* s = p; s && *s; ++s) {
        if (*s == '/') b = s + 1;
    }
    return b;
}

static Module* find_loaded(const char* name) {
    const char* base = path_basename(name);
    for (size_t i = 0; i < g_mod_count; ++i) {
        if (!g_mods[i].active || g_mods[i].closing) continue;
        if (scmp(g_mods[i].name, name) == 0 || scmp(path_basename(g_mods[i].name), base) == 0) {
            return &g_mods[i];
        }
        if (g_mods[i].soname[0] && scmp(g_mods[i].soname, base) == 0) {
            return &g_mods[i];
        }
    }
    return nullptr;
}

static int32_t try_search_list(abi::IoRing& ring, const char* path_list,
                               const char* origin_dir, const char* name,
                               char* resolved, size_t rcap) {
    if (!path_list || !path_list[0]) return -1;
    const size_t name_len = cstr_len(name);
    const char* p = path_list;
    for (;;) {
        const char* end = p;
        while (*end && *end != ':') ++end;
        const size_t seg_len = static_cast<size_t>(end - p);

        char dir[128];
        size_t dir_len = 0;
        if (seg_len > 0) {
            dir_len = ldso::expand_origin_path(p, seg_len, origin_dir, dir, sizeof(dir));
        }

        if (dir_len > 0) {
            const bool need_slash = (dir[dir_len - 1] != '/');
            if (dir_len + (need_slash ? 1u : 0u) + name_len + 1u <= rcap) {
                size_t pos = 0;
                for (size_t i = 0; i < dir_len; ++i) resolved[pos++] = dir[i];
                if (need_slash) resolved[pos++] = '/';
                for (size_t i = 0; i < name_len; ++i) resolved[pos++] = name[i];
                resolved[pos] = '\0';
                const int32_t fd = usr::p9_open(ring, resolved, abi::kOpenRead);
                if (fd >= 0) return fd;
            }
        }
        if (*end == '\0') break;
        p = end + 1;
    }
    return -1;
}

static int32_t open_library(abi::IoRing& ring, const char* name, const Module* requester,
                            char* resolved, size_t rcap) {
    bool has_slash = false;
    for (const char* p = name; *p; ++p) {
        if (*p == '/') { has_slash = true; break; }
    }
    if (has_slash) {
        scpy(resolved, rcap, name);
        return usr::p9_open(ring, resolved, abi::kOpenRead);
    }

    char req_origin[128];
    const char* req_path = (requester && requester->name[0]) ? requester->name
                           : (g_mod_count > 0 ? g_mods[0].name : "");
    ldso::dirname_of(req_path, req_origin, sizeof(req_origin));

    // 1. DT_RPATH of requester (only when requester has no DT_RUNPATH), or main executable's DT_RPATH.
    if (requester && requester->rpath && !requester->runpath) {
        const int32_t fd = try_search_list(ring, requester->rpath, req_origin, name, resolved, rcap);
        if (fd >= 0) return fd;
    } else if ((!requester || (!requester->rpath && !requester->runpath)) &&
               g_mod_count > 0 && g_mods[0].rpath && !g_mods[0].runpath) {
        char main_origin[128];
        ldso::dirname_of(g_mods[0].name, main_origin, sizeof(main_origin));
        const int32_t fd = try_search_list(ring, g_mods[0].rpath, main_origin, name, resolved, rcap);
        if (fd >= 0) return fd;
    }

    // 2. LD_LIBRARY_PATH from process environment.
    char ld_lib_path[512];
    if (read_env_var(ring, "LD_LIBRARY_PATH", ld_lib_path, sizeof(ld_lib_path)) && ld_lib_path[0]) {
        const int32_t fd = try_search_list(ring, ld_lib_path, req_origin, name, resolved, rcap);
        if (fd >= 0) return fd;
    }

    // 3. DT_RUNPATH of requester (with $ORIGIN expansion).
    if (requester && requester->runpath) {
        const int32_t fd = try_search_list(ring, requester->runpath, req_origin, name, resolved, rcap);
        if (fd >= 0) return fd;
    }

    // 4. Standard system library search paths.
    static const char* const kDirs[] = { "/lib/", "/usr/lib/", "/ext2/lib/", "/boot/", "/nfs/lib/" };
    for (const char* dir : kDirs) {
        size_t pos = 0;
        for (const char* s = dir; *s && pos + 1 < rcap; ++s) resolved[pos++] = *s;
        for (const char* s = name; *s && pos + 1 < rcap; ++s) resolved[pos++] = *s;
        resolved[pos] = '\0';
        const int32_t fd = usr::p9_open(ring, resolved, abi::kOpenRead);
        if (fd >= 0) return fd;
    }
    return -1;
}

#if (defined(__hppa__) && !defined(__LP64__)) || defined(__ia64__)
#define KRNL_DESCRIPTORS 1
// A function pointer is the address of a descriptor: the code, and the global pointer of its module. HPPA marks it by bit 1.
static uintptr_t function_pointer(uintptr_t (&desc)[2], uintptr_t code, const Module& m) {
    desc[0] = code;
    desc[1] = m.pltgot;
#if defined(__hppa__)
    return reinterpret_cast<uintptr_t>(desc) | 2u;
#else
    return reinterpret_cast<uintptr_t>(desc);
#endif
}
#endif

// The code behind a function pointer; addresses of code stay
static const void* function_code(const void* pointer) {
#if defined(KRNL_DESCRIPTORS)
    auto at = reinterpret_cast<uintptr_t>(pointer);
#if defined(__hppa__)
    if ((at & 3u) != 2u) return pointer;
    at -= 2u;
#endif
    for (size_t i = 0; i < g_mod_count; ++i) {
        const Module& m = g_mods[i];
        if (!m.active) continue;
        bool own = m.descs && at - reinterpret_cast<uintptr_t>(m.descs) < m.symcount * sizeof(*m.descs);
#if defined(__hppa__)
        own = own || (at >= m.map_lo && at < m.map_hi); // the linker makes some, too
#endif
        if (own) return reinterpret_cast<const void*>(*reinterpret_cast<const uintptr_t*>(at));
    }
#elif defined(__hppa__) && defined(__LP64__)
    const auto at = reinterpret_cast<uintptr_t>(pointer);
    if ((at & 7u) != 0u) return pointer;
    for (size_t i = 0; i < g_mod_count; ++i) {
        const Module& m = g_mods[i];
        if (!m.active) continue;
        if (at == reinterpret_cast<uintptr_t>(m.entry_opd)) {
            return reinterpret_cast<const void*>(m.entry_opd[2]);
        }
        if (at >= m.map_lo && at + 4u * sizeof(uintptr_t) <= m.map_hi) {
            const auto* opd = reinterpret_cast<const uintptr_t*>(at);
            if (m.pltgot != 0 && opd[3] == m.pltgot && opd[2] >= m.map_lo && opd[2] < m.map_hi) {
                return reinterpret_cast<const void*>(opd[2]);
            }
        }
    }
#endif
    return pointer;
}

// What a program uses as the address of a symbol
static uintptr_t symbol_pointer(const Module& m, const ElfSym& sym) {
    const uintptr_t at = m.base + static_cast<uintptr_t>(sym.st_value);
#if defined(KRNL_DESCRIPTORS)
    constexpr uint8_t kSttFunc = 2;
    const auto i = static_cast<size_t>(&sym - m.symtab);
    if ((sym.st_info & 0xFu) == kSttFunc && m.descs && i < m.symcount) return function_pointer(m.descs[i], at, m);
#endif
    return at;
}

// The pointer to a function that only its address names: the entry point, DT_INIT and DT_FINI
static uintptr_t named_function(const Module& m, uintptr_t code) {
#if defined(KRNL_DESCRIPTORS)
    return function_pointer(m.descs[m.symcount], code, m);
#elif defined(__hppa__) && defined(__LP64__)
    m.entry_opd[0] = 0;
    m.entry_opd[1] = 0;
    m.entry_opd[2] = code;
    m.entry_opd[3] = m.pltgot;
    return reinterpret_cast<uintptr_t>(m.entry_opd);
#else
    (void)m;
    return code;
#endif
}

// The tables of a module that has just been mapped
static bool open_module(abi::IoRing& ring, Module& m) {
    parse_dynamic(m);
#if defined(KRNL_DESCRIPTORS)
    m.descs = static_cast<uintptr_t (*)[2]>(sys_mmap(ring, 0, (m.symcount + 1u) * sizeof(*m.descs), abi::kProtRead | abi::kProtWrite));
    if (!m.descs) {
        set_err("no memory for the function descriptors", m.name);
        return false;
    }
#else
    (void)ring;
#endif
    return true;
}

static void unmap_module_memory(abi::IoRing& ring, Module& m) {
    if (m.descs) sys_munmap(ring, reinterpret_cast<uintptr_t>(m.descs), (m.symcount + 1u) * sizeof(*m.descs));
    m.descs = nullptr;
    for (size_t k = 0; k < m.seg_shm_count; ++k) {
        (void)usr::shm_unmap(ring, m.seg_shms[k]);
    }
    m.seg_shm_count = 0;
    if (m.map_hi > m.map_lo) {
        sys_munmap(ring, m.map_lo, m.map_hi - m.map_lo);
        m.map_lo = 0;
        m.map_hi = 0;
    }
}

static Module* load_so(abi::IoRing& ring, const char* name, bool global,
                       const Module* requester, bool from_dlopen = false) {
    if (Module* existing = find_loaded(name)) {
        ++existing->refcount;
        if (global) existing->global = true;
        return existing;
    }
    if (g_mod_count >= kMaxMods) {
        set_err("too many shared objects", name);
        return nullptr;
    }
    char path[128];
    const int32_t fd = open_library(ring, name, requester, path, sizeof(path));
    if (fd < 0) {
        set_err("cannot open shared object", name);
        return nullptr;
    }

    ElfEhdr eh{};
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    constexpr uint8_t kHostElfData = 2u;
#else
    constexpr uint8_t kHostElfData = 1u;
#endif
    constexpr uint8_t kHostElfClass = (sizeof(uintptr_t) == 8) ? 2u : 1u;
    if (!sys_read_exact(ring, fd, 0, &eh, sizeof(eh)) ||
        !usr::starts_with(reinterpret_cast<const char*>(eh.e_ident), "\x7F" "ELF") ||
        eh.e_ident[4] != kHostElfClass || eh.e_ident[5] != kHostElfData ||
        (eh.e_type != 3u && eh.e_type != 2u) ||
        eh.e_phnum == 0 || eh.e_phnum > 32 || eh.e_phentsize < sizeof(ElfPhdr)) {
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
        set_err("invalid ELF header", name);
        return nullptr;
    }

    ElfPhdr phdrs[32];
    for (uint16_t i = 0; i < eh.e_phnum; ++i) {
        const uint64_t off = static_cast<uint64_t>(eh.e_phoff) + static_cast<uint64_t>(i) * eh.e_phentsize;
        if (!sys_read_exact(ring, fd, off, &phdrs[i], sizeof(ElfPhdr))) {
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
            set_err("failed to read phdrs", name);
            return nullptr;
        }
        if (phdrs[i].p_type == kPtLoad &&
            (phdrs[i].p_filesz > phdrs[i].p_memsz ||
             phdrs[i].p_vaddr + phdrs[i].p_memsz < phdrs[i].p_vaddr)) {
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
            set_err("invalid PT_LOAD bounds", name);
            return nullptr;
        }
    }

    uintptr_t min_va = ~static_cast<uintptr_t>(0);
    uintptr_t max_va = 0;
    for (uint16_t i = 0; i < eh.e_phnum; ++i) {
        if (phdrs[i].p_type != kPtLoad || phdrs[i].p_memsz == 0) continue;
        if (phdrs[i].p_memsz > kMaxMapLen || phdrs[i].p_filesz > kMaxMapLen) {
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
            set_err("PT_LOAD segment too large", name);
            return nullptr;
        }
        const uintptr_t lo = align_down(static_cast<uintptr_t>(phdrs[i].p_vaddr), g_pagesz);
        uintptr_t hi = 0;
        if (!align_up_checked(static_cast<uintptr_t>(phdrs[i].p_vaddr + phdrs[i].p_memsz), g_pagesz, &hi)) {
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
            set_err("PT_LOAD address overflow", name);
            return nullptr;
        }
        if (lo < min_va) min_va = lo;
        if (hi > max_va) max_va = hi;
    }
    if (min_va >= max_va || (max_va - min_va) > kMaxMapLen) {
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
        set_err("invalid PT_LOAD span", name);
        return nullptr;
    }

    const size_t span = max_va - min_va;
    void* mem = sys_mmap(ring, 0, span, abi::kProtRead | abi::kProtWrite | abi::kMapLazy);
    if (!mem) {
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
        set_err("mmap failed", name);
        return nullptr;
    }
    const uintptr_t map_lo = reinterpret_cast<uintptr_t>(mem);
    const uintptr_t base = map_lo - min_va;
    const size_t path_len = cstr_len(path);

    // Phase 2: share immutable non-writable PT_LOAD segments across processes via kShmCache.
    bool seg_cached[32]{};
    uint32_t seg_shms[8]{};
    size_t seg_shm_count = 0;

    auto overlaps_other_load = [&](uint16_t idx, uintptr_t lo, uintptr_t hi) -> bool {
        for (uint16_t j = 0; j < eh.e_phnum; ++j) {
            if (j == idx || phdrs[j].p_type != kPtLoad || phdrs[j].p_memsz == 0) continue;
            const uintptr_t jlo = align_down(base + static_cast<uintptr_t>(phdrs[j].p_vaddr), g_pagesz);
            const uintptr_t jhi = align_up(base + static_cast<uintptr_t>(phdrs[j].p_vaddr + phdrs[j].p_memsz), g_pagesz);
            if (lo < jhi && jlo < hi) return true;
        }
        return false;
    };

    for (uint16_t i = 0; i < eh.e_phnum; ++i) {
        const ElfPhdr& ph = phdrs[i];
        if (ph.p_type != kPtLoad || ph.p_memsz == 0) continue;
        if ((ph.p_flags & kPfW) != 0 || seg_shm_count >= 8) continue;
        const uintptr_t seg_lo = align_down(base + static_cast<uintptr_t>(ph.p_vaddr), g_pagesz);
        const uintptr_t seg_hi = align_up(base + static_cast<uintptr_t>(ph.p_vaddr + ph.p_memsz), g_pagesz);
        const size_t seg_sz = seg_hi - seg_lo;
        if (seg_sz == 0 || overlaps_other_load(i, seg_lo, seg_hi)) continue;

        const uint64_t tag = (static_cast<uint64_t>(ph.p_offset) << 16) ^
                             static_cast<uint64_t>(ph.p_filesz) ^
                             (static_cast<uint64_t>(i) << 56);
        int32_t sid = shm_cache_lookup(ring, path, path_len, tag);
        if (sid <= 0) {
            const int32_t fresh = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0,
                                                                     static_cast<uint32_t>(seg_sz), 0, 19));
            if (fresh > 0) {
                const uintptr_t tmp_va = usr::shm_map(ring, static_cast<uint32_t>(fresh));
                if (tmp_va != 0) {
                    const size_t page_off = static_cast<size_t>((base + static_cast<uintptr_t>(ph.p_vaddr)) - seg_lo);
                    mzero(reinterpret_cast<void*>(tmp_va), seg_sz);
                    if (ph.p_filesz == 0 ||
                        sys_read_exact(ring, fd, ph.p_offset, reinterpret_cast<void*>(tmp_va + page_off),
                                       static_cast<size_t>(ph.p_filesz))) {
                        sid = shm_cache_publish(ring, static_cast<uint32_t>(fresh), path, path_len, tag);
                        // Always tear down temporary RW mapping if publish failed or returned an existing canonical SHM.
                        if (sid <= 0 || sid != fresh) {
                            (void)usr::shm_unmap(ring, static_cast<uint32_t>(fresh));
                        }
                    } else {
                        (void)usr::shm_unmap(ring, static_cast<uint32_t>(fresh));
                    }
                } else {
                    (void)usr::shm_unmap(ring, static_cast<uint32_t>(fresh));
                }
            }
        }
        if (sid > 0) {
            uint32_t prot = abi::kProtRead;
            if (ph.p_flags & kPfX) prot |= abi::kProtExec;
            sys_munmap(ring, seg_lo, seg_sz);
            if (shm_map_fixed(ring, static_cast<uint32_t>(sid), seg_lo, seg_sz, prot)) {
                seg_cached[i] = true;
                seg_shms[seg_shm_count++] = static_cast<uint32_t>(sid);
            } else {
                // Re-reserve hole and fall back to private load.
                (void)sys_mmap(ring, seg_lo, seg_sz, abi::kProtRead | abi::kProtWrite | abi::kMapLazy);
            }
        }
    }

    // Load remaining (writable or non-cached) PT_LOAD segments privately, then apply W^X protections.
    for (uint16_t i = 0; i < eh.e_phnum; ++i) {
        const ElfPhdr& ph = phdrs[i];
        if (ph.p_type != kPtLoad || ph.p_memsz == 0 || seg_cached[i]) continue;
        const uintptr_t seg_va = base + static_cast<uintptr_t>(ph.p_vaddr);
        if (ph.p_filesz > 0) {
            if (!sys_read_exact(ring, fd, ph.p_offset, reinterpret_cast<void*>(seg_va),
                                static_cast<size_t>(ph.p_filesz))) {
                for (size_t k = 0; k < seg_shm_count; ++k) (void)usr::shm_unmap(ring, seg_shms[k]);
                sys_munmap(ring, map_lo, span);
                (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
                set_err("read segment failed", name);
                return nullptr;
            }
        }
        if (ph.p_memsz > ph.p_filesz) {
            mzero(reinterpret_cast<void*>(seg_va + static_cast<size_t>(ph.p_filesz)),
                  static_cast<size_t>(ph.p_memsz - ph.p_filesz));
        }
    }
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));

    // Apply per-segment protections (non-writable, non-cached segments become R or R|X now).
    for (uint16_t i = 0; i < eh.e_phnum; ++i) {
        const ElfPhdr& ph = phdrs[i];
        if (ph.p_type != kPtLoad || ph.p_memsz == 0 || seg_cached[i]) continue;
        if (ph.p_flags & kPfW) continue; // keep writable until after relocation
        const uintptr_t lo = align_down(base + static_cast<uintptr_t>(ph.p_vaddr), g_pagesz);
        const uintptr_t hi = align_up(base + static_cast<uintptr_t>(ph.p_vaddr + ph.p_memsz), g_pagesz);
        uint32_t prot = 0;
        if (ph.p_flags & kPfR) prot |= abi::kProtRead;
        if (ph.p_flags & kPfX) prot |= abi::kProtExec;
        if (!sys_mprotect(ring, lo, hi - lo, prot)) {
            for (size_t k = 0; k < seg_shm_count; ++k) (void)usr::shm_unmap(ring, seg_shms[k]);
            sys_munmap(ring, map_lo, span);
            set_err("mprotect failed", name);
            return nullptr;
        }
    }

    Module& m = g_mods[g_mod_count++];
    mzero(&m, sizeof(m));
    m.active = true;
    m.global = global;
    m.refcount = 1;
    scpy(m.name, sizeof(m.name), path);
    m.base = base;
    m.map_lo = map_lo;
    m.map_hi = map_lo + span;
    m.seg_shm_count = seg_shm_count;
    for (size_t k = 0; k < seg_shm_count; ++k) m.seg_shms[k] = seg_shms[k];

    for (uint16_t i = 0; i < eh.e_phnum; ++i) {
        const ElfPhdr& ph = phdrs[i];
        if (ph.p_type == kPtDynamic) {
            m.dynamic = reinterpret_cast<const ElfDyn*>(base + static_cast<uintptr_t>(ph.p_vaddr));
            m.dynamic_sz = static_cast<size_t>(ph.p_memsz);
        } else if (ph.p_type == kPtTls) {
            m.tls_image  = base + static_cast<uintptr_t>(ph.p_vaddr);
            m.tls_filesz = static_cast<size_t>(ph.p_filesz);
            m.tls_memsz  = static_cast<size_t>(ph.p_memsz);
            m.tls_align  = ph.p_align ? static_cast<size_t>(ph.p_align) : 1u;
        } else if (ph.p_type == kPtGnuRelro) {
            m.relro_va = base + static_cast<uintptr_t>(ph.p_vaddr);
            m.relro_sz = static_cast<size_t>(ph.p_memsz);
        }
    }
    const bool opened = open_module(ring, m), refused = from_dlopen && (m.noopen || m.tls_memsz > 0);
    if (!opened || refused) {
        unmap_module_memory(ring, m);
        m.active = false;
        --g_mod_count;
        if (opened) set_err(m.noopen ? "shared object cannot be dlopen'd (DF_1_NOOPEN)"
                                     : "dynamic PT_TLS in dlopen'd module not supported", name);
        return nullptr;
    }
    return &m;
}

static bool load_dependencies(abi::IoRing& ring, size_t start_idx, bool global, bool from_dlopen = false) {
    for (size_t i = start_idx; i < g_mod_count; ++i) {
        Module& m = g_mods[i];
        if (!m.active || !m.strtab) continue;
        for (size_t n = 0; n < m.needed_count; ++n) {
            const uint32_t off = m.needed_offs[n];
            if ((m.strsz && off >= m.strsz) || !cstr_in_mod(m, m.strtab + off)) {
                set_err("invalid DT_NEEDED string", m.name);
                return false;
            }
            const char* dep_name = m.strtab + off;
            Module* dep = load_so(ring, dep_name, global, &m, from_dlopen);
            if (!dep) return false;
            bool dup = false;
            for (size_t d = 0; d < m.dep_count; ++d) {
                if (m.deps[d] == dep) { dup = true; break; }
            }
            if (!dup && m.dep_count < kMaxNeeded) {
                m.deps[m.dep_count++] = dep;
            }
        }
    }
    return true;
}

// ---- Static TLS layout across all startup modules ----

#if defined(__aarch64__) || defined(__arm__) || defined(__ia64__) || defined(__alpha__) || defined(__hppa__)
constexpr intptr_t kTlsReserved = 2 * sizeof(uintptr_t), kTpOffset = 0;
#elif defined(__riscv)
constexpr intptr_t kTlsReserved = 0, kTpOffset = 0;
#elif defined(__powerpc__) || defined(__mips__) || defined(__m68k__)
constexpr intptr_t kTlsReserved = 0, kTpOffset = 0x7000;
#elif !defined(__i386__) && !defined(__x86_64__) && !defined(__sparc__) && !defined(__i860__)
#error "thread-local storage layout of this architecture"
#endif

static void assign_static_tls() {
#if defined(__i386__) || defined(__x86_64__) || defined(__sparc__) || defined(__i860__)
    // Variant II: TLS blocks sit below TP (negative offsets).
    // Respect each module's exact PT_TLS alignment so module 0's local-exec offsets match the linker.
    uintptr_t off = 0;
    for (size_t i = 0; i < g_mod_count; ++i) {
        Module& m = g_mods[i];
        if (!m.active || m.tls_memsz == 0) continue;
        const uintptr_t a = m.tls_align ? m.tls_align : 1u;
        off = align_up(off + m.tls_memsz, a);
        m.tls_offset = -static_cast<intptr_t>(off);
    }
    g_static_tls_total = align_up(off, kTlsAlign);
#else
    // Variant I: the blocks follow the reserved words at the start, from which tp may be offset.
    uintptr_t off = kTlsReserved;
    for (size_t i = 0; i < g_mod_count; ++i) {
        Module& m = g_mods[i];
        if (!m.active || m.tls_memsz == 0) continue;
        const uintptr_t a = m.tls_align ? m.tls_align : 1u;
        off = align_up(off, a);
        m.tls_offset = static_cast<intptr_t>(off) - kTpOffset;
        off += m.tls_memsz;
    }
    g_static_tls_total = align_up(off, kTlsAlign);
#endif
}

static size_t ld_tls_size() {
    return align_up(g_static_tls_total, kTlsAlign) + 3u * kTlsAlign;
}

static uintptr_t ld_tls_init(uintptr_t at) {
    at = align_up(at, kTlsAlign);
#if defined(__i386__) || defined(__x86_64__) || defined(__sparc__) || defined(__i860__)
    const uintptr_t tp = at + align_up(g_static_tls_total, kTlsAlign);
    mzero(reinterpret_cast<void*>(at), tp - at + kTlsAlign);
    *reinterpret_cast<uintptr_t*>(tp) = tp;
    for (size_t i = 0; i < g_mod_count; ++i) {
        const Module& m = g_mods[i];
        if (!m.active || m.tls_memsz == 0) continue;
        const uintptr_t dst = static_cast<uintptr_t>(static_cast<intptr_t>(tp) + m.tls_offset);
        if (m.tls_filesz > 0) mcpy(reinterpret_cast<void*>(dst), reinterpret_cast<const void*>(m.tls_image), m.tls_filesz);
    }
    return tp;
#else
    const uintptr_t tp = at + kTpOffset;
    mzero(reinterpret_cast<void*>(at), align_up(g_static_tls_total, kTlsAlign) + kTlsAlign);
    for (size_t i = 0; i < g_mod_count; ++i) {
        const Module& m = g_mods[i];
        if (!m.active || m.tls_memsz == 0) continue;
        const uintptr_t dst = static_cast<uintptr_t>(static_cast<intptr_t>(tp) + m.tls_offset);
        if (m.tls_filesz > 0) mcpy(reinterpret_cast<void*>(dst), reinterpret_cast<const void*>(m.tls_image), m.tls_filesz);
    }
    return tp;
#endif
}

// ---- Relocations (eager -z now across all supported architectures) ----

static bool apply_one_reloc(const Module& m, uintptr_t r_offset, uint32_t r_sym,
                            uint32_t r_type, intptr_t addend, bool is_rela) {
    if (r_type == 0) return true; // R_*_NONE
    const uintptr_t target_va = m.base + r_offset;
    if (target_va < m.base || !ptr_in_mod(m, reinterpret_cast<const void*>(target_va), sizeof(uintptr_t))) {
        set_err("relocation offset out of module bounds", m.name);
        return false;
    }
    auto* where = reinterpret_cast<uintptr_t*>(target_va);
    [[maybe_unused]] const intptr_t A = is_rela ? addend : static_cast<intptr_t>(*where);

    [[maybe_unused]] auto resolve = [&](bool skip_self, uintptr_t* out_s, const Module** out_m, const ElfSym** out_sym) -> bool {
        if (r_sym == 0) {
            if (out_s) *out_s = m.base;
            if (out_m) *out_m = &m;
            if (out_sym) *out_sym = nullptr;
            return true;
        }
        if (!m.symtab || !m.strtab || (m.symcount && r_sym >= m.symcount)) {
            set_err("relocation symbol index out of range", m.name);
            return false;
        }
        const ElfSym* sym = &m.symtab[r_sym];
        if (!ptr_in_mod(m, sym, sizeof(ElfSym))) {
            set_err("relocation symbol out of module bounds", m.name);
            return false;
        }
        const uint8_t bind = static_cast<uint8_t>(sym->st_info >> 4);
        if (bind == kStbLocal) {
            if (out_s) *out_s = m.base + static_cast<uintptr_t>(sym->st_value);
            if (out_m) *out_m = &m;
            if (out_sym) *out_sym = sym;
            return true;
        }
        if ((m.strsz && sym->st_name >= m.strsz) || !cstr_in_mod(m, m.strtab + sym->st_name)) {
            set_err("symbol name offset out of range", m.name);
            return false;
        }
        const char* name = m.strtab + sym->st_name;
        ldso::VerQuery req_ver{};
        if (m.versym && m.verneed && m.verneednum > 0 && ptr_in_mod(m, &m.versym[r_sym], sizeof(uint16_t))) {
            const uint16_t ndx = m.versym[r_sym] & ldso::kVerSymIndexMask;
            if (ndx >= 2u) {
                req_ver = ldso::find_verneed_for_index(m.verneed, m.verneednum, m.strtab, ndx, m.map_lo, m.map_hi);
            }
        }
        const Module* sym_self = (!skip_self && m.symbolic) ? &m : nullptr;
        if (lookup_symbol(name, req_ver, skip_self ? &m : nullptr, skip_self ? nullptr : &m,
                          0, sym_self, out_s, out_m, out_sym)) {
            return true;
        }
        if (bind == kStbWeak || req_ver.weak) {
            if (out_s) *out_s = 0;
            if (out_m) *out_m = nullptr;
            if (out_sym) *out_sym = nullptr;
            return true;
        }
        set_err("undefined symbol", name);
        return false;
    };

    [[maybe_unused]] auto address_reloc = [&](bool function) -> bool {
        uintptr_t s = 0;
        const Module* sm = nullptr;
        const ElfSym* sym = nullptr;
        if (!resolve(false, &s, &sm, &sym)) return false;
        if (function && sm && sym) {
#if defined(KRNL_DESCRIPTORS)
            const auto i = static_cast<size_t>(sym - sm->symtab);
            if (sm->descs && i < sm->symcount) s = function_pointer(sm->descs[i], s, *sm);
#else
            s = symbol_pointer(*sm, *sym);
#endif
        }
        *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
        return true;
    };

    [[maybe_unused]] auto copy_reloc_checked = [&]() -> bool {
        uintptr_t s = 0;
        const Module* sm = nullptr;
        const ElfSym* sym = nullptr;
        if (!resolve(true, &s, &sm, &sym)) return false;
        if (s && sym && sym->st_size) {
            const size_t csz = static_cast<size_t>(sym->st_size);
            if (!ptr_in_mod(m, reinterpret_cast<const void*>(target_va), csz) ||
                (sm && !ptr_in_mod(*sm, reinterpret_cast<const void*>(s), csz))) {
                set_err("COPY relocation exceeds module bounds", m.name);
                return false;
            }
            mcpy(where, reinterpret_cast<const void*>(s), csz);
        }
        return true;
    };

#if defined(__x86_64__)
    switch (r_type) {
        case 8u: // R_X86_64_RELATIVE
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(m.base) + A);
            return true;
        case 1u: { // R_X86_64_64
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            return true;
        }
        case 6u: // R_X86_64_GLOB_DAT
        case 7u: { // R_X86_64_JUMP_SLOT
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = s;
            return true;
        }
        case 5u: // R_X86_64_COPY
            return copy_reloc_checked();
        case 18u: { // R_X86_64_TPOFF64
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__i386__)
    switch (r_type) {
        case 8u: // R_386_RELATIVE
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(m.base) + A);
            return true;
        case 1u: { // R_386_32
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            return true;
        }
        case 2u: { // R_386_PC32
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A - static_cast<intptr_t>(reinterpret_cast<uintptr_t>(where)));
            return true;
        }
        case 6u: // R_386_GLOB_DAT
        case 7u: { // R_386_JMP_SLOT
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = s;
            return true;
        }
        case 5u: // R_386_COPY
            return copy_reloc_checked();
        case 14u: { // R_386_TLS_TPOFF
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        case 37u: { // R_386_TLS_TPOFF32
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>(-((sm ? sm->tls_offset : 0) + sv) + A);
            return true;
        }
        default: break;
    }
#elif defined(__aarch64__)
    switch (r_type) {
        case 1027u: // R_AARCH64_RELATIVE
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(m.base) + A);
            return true;
        case 257u:  // R_AARCH64_ABS64
        case 1025u: // R_AARCH64_GLOB_DAT
        case 1026u: { // R_AARCH64_JUMP_SLOT
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            return true;
        }
        case 1024u: // R_AARCH64_COPY
            return copy_reloc_checked();
        case 1030u: { // R_AARCH64_TLS_TPREL64
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__alpha__)
    switch (r_type) {
        case 27u: // R_ALPHA_RELATIVE
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(m.base) + A);
            return true;
        case 2u:  // R_ALPHA_REFQUAD
        case 25u: // R_ALPHA_GLOB_DAT
        case 26u: { // R_ALPHA_JMP_SLOT
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            return true;
        }
        case 38u: { // R_ALPHA_TPREL64
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__hppa__) && defined(__LP64__)
    switch (r_type) {
        case 80u: // R_PARISC_DIR64
        case 64u: // R_PARISC_FPTR64
            return address_reloc(false);
        case 130u: { // R_PARISC_EPLT: 32-byte OPD overlapping adjacent entries at +16; write ONLY where[2..3]
            if (!ptr_in_mod(m, where, 4u * sizeof(uintptr_t))) {
                set_err("EPLT relocation out of module bounds", m.name);
                return false;
            }
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            uintptr_t code = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            uintptr_t gp = sm ? sm->pltgot : 0u;
            if (sym && (sym->st_info & 0xFu) == 2u && sm &&
                ptr_in_mod(*sm, reinterpret_cast<const void*>(s), 4u * sizeof(uintptr_t))) {
                const auto* opd = reinterpret_cast<const uintptr_t*>(s);
                code = opd[2];
                gp = opd[3];
            }
            where[2] = code;
            where[3] = gp;
            return true;
        }
        case 129u: { // R_PARISC_IPLT: 2-word .plt descriptor { code, gp }
            if (!ptr_in_mod(m, where, 2u * sizeof(uintptr_t))) {
                set_err("IPLT relocation out of module bounds", m.name);
                return false;
            }
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            uintptr_t code = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            uintptr_t gp = sm ? sm->pltgot : 0u;
            if (sym && (sym->st_info & 0xFu) == 2u && sm &&
                ptr_in_mod(*sm, reinterpret_cast<const void*>(s), 4u * sizeof(uintptr_t))) {
                const auto* opd = reinterpret_cast<const uintptr_t*>(s);
                code = opd[2];
                gp = opd[3];
            }
            where[0] = code;
            where[1] = gp;
            return true;
        }
        case 216u: { // R_PARISC_TPREL64
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__hppa__)
    switch (r_type) {
        case 1u:  // R_PARISC_DIR32 (sym=0 -> relative)
        case 65u: // R_PARISC_PLABEL32 (sym=0 -> a descriptor of this module)
            return address_reloc(r_type == 65u);
        case 129u: { // R_PARISC_IPLT (2-word function descriptor: { code_addr, gp })
            uintptr_t s = 0;
            const Module* sm = nullptr;
            if (r_sym != 0u) {
                if (!resolve(false, &s, &sm, nullptr)) return false;
            } else {
                s = m.base;
                sm = &m;
            }
            where[0] = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            where[1] = sm ? sm->pltgot : 0u;
            return true;
        }
        case 153u: { // R_PARISC_TPREL32
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__m68k__)
    switch (r_type) {
        case 22u: // R_68K_RELATIVE
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(m.base) + A);
            return true;
        case 1u:  // R_68K_32
        case 20u: // R_68K_GLOB_DAT
        case 21u: { // R_68K_JMP_SLOT
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            return true;
        }
        case 42u: { // R_68K_TLS_TPREL32
            uintptr_t s = 0;
            const Module* sm = &m;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__i860__)
    switch (r_type) {
        case 5u: // R_860_RELATIVE
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(m.base) + A);
            return true;
        case 1u:   // R_860_32
        case 3u:   // R_860_GLOB_DAT
        case 4u: { // R_860_JUMP_SLOT (the PLT has no resolver entry: every slot is bound here)
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            return true;
        }
        case 2u: // R_860_COPY
            return copy_reloc_checked();
        case 6u:   // R_860_TLS_DTPMOD32
        case 7u:   // R_860_TLS_DTPOFF32
        case 8u: { // R_860_TLS_TPOFF32
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            if (!sm) { // undefined weak
                *where = 0;
                return true;
            }
            if (r_type != 7u && sm->tls_offset == 0) {
                set_err("no static TLS block", sm->name);
                return false;
            }
            if (r_type == 6u) *where = static_cast<uintptr_t>(sm - g_mods) + 1u;
            else if (r_type == 7u) *where = static_cast<uintptr_t>(sv + A);
            else *where = static_cast<uintptr_t>(sm->tls_offset + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__ia64__)
    switch (r_type) {
        case 0x6fu: // R_IA64_REL64LSB
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(m.base) + A);
            return true;
        case 0x27u: // R_IA64_DIR64LSB
        case 0x47u: // R_IA64_FPTR64LSB
            return address_reloc(r_type == 0x47u);
        case 0x87u: { // R_IA64_IPLTLSB (16-byte function descriptor: { code_addr, gp })
            uintptr_t s = 0;
            const Module* sm = nullptr;
            if (!resolve(false, &s, &sm, nullptr)) return false;
            where[0] = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            where[1] = sm ? sm->pltgot : 0u;
            return true;
        }
        case 0x97u: { // R_IA64_TPREL64LSB
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__arm__)
    switch (r_type) {
        case 23u: // R_ARM_RELATIVE
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(m.base) + A);
            return true;
        case 2u:  // R_ARM_ABS32
        case 21u: // R_ARM_GLOB_DAT
        case 22u: { // R_ARM_JUMP_SLOT
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            // A slot holds the address of the PLT's first entry, for lazy binding
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + (r_type == 22u ? 0 : A));
            return true;
        }
        case 20u: // R_ARM_COPY
            return copy_reloc_checked();
        case 19u: { // R_ARM_TLS_TPOFF32
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__riscv)
    switch (r_type) {
        case 3u: // R_RISCV_RELATIVE
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(m.base) + A);
            return true;
        case 1u: // R_RISCV_32
        case 2u: // R_RISCV_64
        case 5u: { // R_RISCV_JUMP_SLOT
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            return true;
        }
        case 4u: // R_RISCV_COPY
            return copy_reloc_checked();
        case 10u: // R_RISCV_TLS_TPREL32
        case 11u: { // R_RISCV_TLS_TPREL64
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__powerpc64__)
    switch (r_type) {
        case 22u: // R_PPC64_RELATIVE
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(m.base) + A);
            return true;
        case 38u: // R_PPC64_ADDR64
        case 20u: // R_PPC64_GLOB_DAT
        case 21u: { // R_PPC64_JMP_SLOT
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            return true;
        }
        case 19u: // R_PPC64_COPY
            return copy_reloc_checked();
        case 73u: { // R_PPC64_TPREL64
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__powerpc__)
    switch (r_type) {
        case 22u: // R_PPC_RELATIVE
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(m.base) + A);
            return true;
        case 1u:  // R_PPC_ADDR32
        case 20u: // R_PPC_GLOB_DAT
        case 21u: { // R_PPC_JMP_SLOT
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            return true;
        }
        case 19u: // R_PPC_COPY
            return copy_reloc_checked();
        case 73u: { // R_PPC_TPREL32
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__sparc__) && !defined(__arch64__)
    switch (r_type) {
        case 22u: // R_SPARC_RELATIVE
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(m.base) + A);
            return true;
        case 3u:  // R_SPARC_32
        case 20u: // R_SPARC_GLOB_DAT
        case 23u: { // R_SPARC_UA32
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            return true;
        }
        case 19u: // R_SPARC_COPY
            return copy_reloc_checked();
        case 78u: { // R_SPARC_TLS_TPOFF32
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) : 0;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv + A);
            return true;
        }
        default: break;
    }
#elif defined(__mips__)
    switch (r_type) {
        case 3u: { // R_MIPS_REL32
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + A);
            return true;
        }
        case 18u: // R_MIPS_64
        case 127u: { // R_MIPS_JUMP_SLOT
            uintptr_t s = 0;
            if (!resolve(false, &s, nullptr, nullptr)) return false;
            *where = static_cast<uintptr_t>(static_cast<intptr_t>(s) + (r_type == 127u ? 0 : A));
            return true;
        }
        case 126u: // R_MIPS_COPY
            return copy_reloc_checked();
        case 47u:   // R_MIPS_TLS_TPREL32
        case 48u: { // R_MIPS_TLS_TPREL64
            uintptr_t s = 0;
            const Module* sm = nullptr;
            const ElfSym* sym = nullptr;
            if (!resolve(false, &s, &sm, &sym)) return false;
            // DT_REL has no explicit addend (LLD 19 leaves st_value in *where); DT_RELA carries explicit r_addend.
            const intptr_t sv = sym ? static_cast<intptr_t>(sym->st_value) + (is_rela ? A : 0) : A;
            *where = static_cast<uintptr_t>((sm ? sm->tls_offset : 0) + sv);
            return true;
        }
        default: break;
    }
#endif
    set_err("unsupported relocation type", m.name);
    return false;
}

#if defined(__mips__)
// The GOT has no relocation entries: its local part moves with the module, then follows one entry for each
// dynamic symbol from DT_MIPS_GOTSYM on. All of them are bound now, the lazy stubs stay unused.
static bool relocate_mips_got(const Module& m) {
    if (!m.pltgot) return true;
    auto* got = reinterpret_cast<uintptr_t*>(m.pltgot);
    constexpr uintptr_t kModulePointer = ~(~uintptr_t{0} >> 1); // marks got[1] as reserved, too
    for (size_t i = (got[1] & kModulePointer) ? 2 : 1; i < m.mips_local_gotno; ++i) got[i] += m.base;
    constexpr uint8_t kSttTls = 6;
    for (size_t i = m.mips_gotsym; i < m.mips_symtabno; ++i) {
        const ElfSym& sym = m.symtab[i];
        uintptr_t& slot = got[m.mips_local_gotno + (i - m.mips_gotsym)];
        if ((sym.st_info & 0xFu) == kSttTls) continue;
        const char* name = m.strtab + sym.st_name;
        ldso::VerQuery req_ver{};
        if (m.versym && m.verneed && m.verneednum > 0) {
            const uint16_t ndx = m.versym[i] & ldso::kVerSymIndexMask;
            if (ndx >= 2u) {
                req_ver = ldso::find_verneed_for_index(m.verneed, m.verneednum, m.strtab, ndx);
            }
        }
        uintptr_t s = 0;
        if (lookup_symbol(name, req_ver, nullptr, &m, 0, m.symbolic ? &m : nullptr, &s, nullptr, nullptr)) {
            slot = s;
        } else if (static_cast<uint8_t>(sym.st_info >> 4) == kStbWeak || req_ver.weak) {
            slot = 0;
        } else {
            set_err("undefined symbol", name);
            return false;
        }
    }
    return true;
}
#endif

static bool relocate_module(abi::IoRing& ring, Module& m) {
    if (m.relocated) return true;
#if defined(__mips__)
    if (!relocate_mips_got(m)) return false;
#endif
    if (m.rela && m.relasz) {
        const size_t ent = m.relaent ? m.relaent : sizeof(ElfRela);
        if (ent < sizeof(ElfRela) || !ptr_in_mod(m, reinterpret_cast<const void*>(m.rela), m.relasz)) {
            set_err("RELA table out of module bounds", m.name);
            return false;
        }
        for (size_t off = 0; off + sizeof(ElfRela) <= m.relasz; off += ent) {
            const auto* r = reinterpret_cast<const ElfRela*>(m.rela + off);
            if (!apply_one_reloc(m, static_cast<uintptr_t>(r->r_offset),
                                 elf_r_sym(r->r_info), elf_r_type(r->r_info),
                                 static_cast<intptr_t>(r->r_addend), true)) return false;
        }
    }
    if (m.rel && m.relsz) {
        const size_t ent = m.relent ? m.relent : sizeof(ElfRel);
        if (ent < sizeof(ElfRel) || !ptr_in_mod(m, reinterpret_cast<const void*>(m.rel), m.relsz)) {
            set_err("REL table out of module bounds", m.name);
            return false;
        }
        for (size_t off = 0; off + sizeof(ElfRel) <= m.relsz; off += ent) {
            const auto* r = reinterpret_cast<const ElfRel*>(m.rel + off);
            if (!apply_one_reloc(m, static_cast<uintptr_t>(r->r_offset),
                                 elf_r_sym(r->r_info), elf_r_type(r->r_info), 0, false)) return false;
        }
    }
    if (m.jmprel && m.pltrelsz) {
        if (!ptr_in_mod(m, reinterpret_cast<const void*>(m.jmprel), m.pltrelsz)) {
            set_err("JMPREL table out of module bounds", m.name);
            return false;
        }
        if (m.pltrel == static_cast<uintptr_t>(kDtRel)) {
            for (size_t off = 0; off + sizeof(ElfRel) <= m.pltrelsz; off += sizeof(ElfRel)) {
                const auto* r = reinterpret_cast<const ElfRel*>(m.jmprel + off);
                if (!apply_one_reloc(m, static_cast<uintptr_t>(r->r_offset),
                                     elf_r_sym(r->r_info), elf_r_type(r->r_info), 0, false)) return false;
            }
        } else {
            for (size_t off = 0; off + sizeof(ElfRela) <= m.pltrelsz; off += sizeof(ElfRela)) {
                const auto* r = reinterpret_cast<const ElfRela*>(m.jmprel + off);
                if (!apply_one_reloc(m, static_cast<uintptr_t>(r->r_offset),
                                     elf_r_sym(r->r_info), elf_r_type(r->r_info),
                                     static_cast<intptr_t>(r->r_addend), true)) return false;
            }
        }
    }
    // Apply PT_GNU_RELRO read-only protection after all relocations (including eager JMPREL).
    if (m.relro_va && m.relro_sz && !m.relro_applied) {
        if (m.map_hi > m.map_lo && (m.relro_va < m.map_lo || m.relro_va >= m.map_hi || m.relro_sz > m.map_hi - m.relro_va)) {
            set_err("RELRO segment out of module bounds", m.name);
            return false;
        }
        const uintptr_t lo = align_down(m.relro_va, g_pagesz);
        const uintptr_t hi = align_down(m.relro_va + m.relro_sz, g_pagesz);
        if (hi > lo) {
            if (!sys_mprotect(ring, lo, hi - lo, abi::kProtRead)) {
                set_err("RELRO mprotect failed", m.name);
                return false;
            }
        }
        m.relro_applied = true;
    }
    m.relocated = true;
    return true;
}

static void run_one_init(Module& m) {
    if (!m.active || m.inited) return;
    m.inited = true;
    if (m.init_fn) {
        reinterpret_cast<void (*)()>(named_function(m, m.init_fn))();
    }
    if (m.init_array && m.init_arraysz) {
        const auto* fns = reinterpret_cast<void (*const*)()>(m.init_array);
        const size_t n = m.init_arraysz / sizeof(uintptr_t);
        for (size_t k = 0; k < n; ++k) {
            if (fns[k] && reinterpret_cast<uintptr_t>(fns[k]) != ~static_cast<uintptr_t>(0)) {
                fns[k]();
            }
        }
    }
}

static void run_inits(size_t first_idx) {
    // Run DF_1_INITFIRST modules first (reverse load order), then all remaining dependencies.
    for (size_t i = g_mod_count; i > first_idx; --i) {
        if (g_mods[i - 1].initfirst) run_one_init(g_mods[i - 1]);
    }
    for (size_t i = g_mod_count; i > first_idx; --i) {
        run_one_init(g_mods[i - 1]);
    }
}

// ---- Runtime dlopen / dlsym / dlclose / dlerror / dladdr ----

static bool is_valid_module(const void* handle) {
    if (!handle) return false;
    const auto va = reinterpret_cast<uintptr_t>(handle);
    const auto base = reinterpret_cast<uintptr_t>(g_mods);
    const auto end = reinterpret_cast<uintptr_t>(g_mods + g_mod_count);
    if (va < base || va >= end) return false;
    if ((va - base) % sizeof(Module) != 0) return false;
    return static_cast<const Module*>(handle)->active;
}

static bool find_mod_index_by_addr(const void* addr, size_t* out_idx) {
    if (!addr) return false;
    const uintptr_t va = reinterpret_cast<uintptr_t>(addr);
    for (size_t i = 0; i < g_mod_count; ++i) {
        const Module& m = g_mods[i];
        if (!m.active) continue;
        if (m.map_hi > m.map_lo && va >= m.map_lo && va < m.map_hi) {
            if (out_idx) *out_idx = i;
            return true;
        }
    }
    return false;
}

static void rollback_loaded_range(abi::IoRing& ring, size_t before) {
    for (size_t i = g_mod_count; i > before; --i) {
        Module& m = g_mods[i - 1];
        if (m.active) {
            unmap_module_memory(ring, m);
            m.active = false;
            m.refcount = 0;
        }
    }
    g_mod_count = before;
}

static volatile uint32_t g_dl_lock = 0;

struct DlLockGuard {
    DlLockGuard() {
        uint32_t spins = 0;
        while (__atomic_exchange_n(&g_dl_lock, 1u, __ATOMIC_ACQUIRE) != 0) {
            if ((++spins & 63u) == 0) {
                abi::IoRing ring;
                usr::ring_init(ring);
                (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 0));
            }
        }
    }
    ~DlLockGuard() { __atomic_store_n(&g_dl_lock, 0u, __ATOMIC_RELEASE); }
    DlLockGuard(const DlLockGuard&) = delete;
    DlLockGuard& operator=(const DlLockGuard&) = delete;
};

static void* ld_dlopen(const char* filename, int flags) {
    Module* init_targets[kMaxMods]{};
    size_t init_count = 0;
    Module* ret = nullptr;
    {
        DlLockGuard guard;
        g_has_err = false;
        const bool global   = (flags & kRtldGlobal) != 0;
        const bool noload   = (flags & kRtldNoload) != 0;
        const bool nodelete = (flags & kRtldNodelete) != 0;
        const bool bind_now = (flags & kRtldNow) != 0;
        (void)kRtldLazy;

        if (!filename || filename[0] == '\0') {
            if (g_mod_count == 0 || !g_mods[0].active) {
                set_err("main module unavailable");
                return nullptr;
            }
            ++g_mods[0].refcount;
            if (global) g_mods[0].global = true;
            return &g_mods[0];
        }

        if (noload) {
            Module* existing = find_loaded(filename);
            if (!existing) return nullptr;
            ++existing->refcount;
            if (global) existing->global = true;
            if (nodelete) existing->nodelete = true;
            return existing;
        }

        abi::IoRing ring;
        usr::ring_init(ring);
        const size_t before = g_mod_count;
        const Module* req = (g_mod_count > 0 && g_mods[0].active) ? &g_mods[0] : nullptr;
        Module* m = load_so(ring, filename, global, req, true);
        if (!m) return nullptr;
        if (nodelete) m->nodelete = true;
        if (bind_now) m->bind_now = true;

        if (!load_dependencies(ring, before, global, true)) {
            rollback_loaded_range(ring, before);
            return nullptr;
        }
        // Relocate newly loaded modules (dependencies first).
        for (size_t i = g_mod_count; i > before; --i) {
            if (bind_now) g_mods[i - 1].bind_now = true;
            if (!relocate_module(ring, g_mods[i - 1])) {
                rollback_loaded_range(ring, before);
                return nullptr;
            }
        }
        // Snapshot newly loaded targets under g_dl_lock (DF_1_INITFIRST first, then reverse load order).
        for (size_t i = g_mod_count; i > before; --i) {
            if (g_mods[i - 1].initfirst && init_count < kMaxMods) init_targets[init_count++] = &g_mods[i - 1];
        }
        for (size_t i = g_mod_count; i > before; --i) {
            if (!g_mods[i - 1].initfirst && init_count < kMaxMods) init_targets[init_count++] = &g_mods[i - 1];
        }
        ret = m;
    }
    // Run constructors outside g_dl_lock so constructors can safely call dlopen/dlsym.
    for (size_t i = 0; i < init_count; ++i) {
        if (init_targets[i] && init_targets[i]->active && !init_targets[i]->closing) {
            run_one_init(*init_targets[i]);
        }
    }
    return ret;
}

static bool lookup_in_local_dag(const Module* root, const char* symbol, uintptr_t* out) {
    const Module* queue[kMaxMods];
    size_t qh = 0, qt = 0;
    queue[qt++] = root;

    const Module* best_mod = nullptr;
    const ElfSym* best_sym = nullptr;
    uint8_t best_rank = 0;

    while (qh < qt) {
        const Module* cur = queue[qh++];
        if (!cur || !cur->active) continue;
        ldso::VerMatch vm = ldso::VerMatch::kNone;
        const ElfSym* sym = find_sym_in_mod(*cur, symbol, ldso::VerQuery{}, &vm);
        if (sym && vm != ldso::VerMatch::kNone) {
            const uint8_t bind = static_cast<uint8_t>(sym->st_info >> 4);
            if (bind != kStbLocal) {
                const bool is_weak = (bind == kStbWeak);
                const uint8_t rank = static_cast<uint8_t>((is_weak ? 0u : 2u) +
                                                          (vm == ldso::VerMatch::kExact ? 2u : 1u));
                if (rank > best_rank) {
                    best_rank = rank;
                    best_mod = cur;
                    best_sym = sym;
                    if (rank == 4u) break;
                }
            }
        }
        for (size_t d = 0; d < cur->dep_count; ++d) {
            const Module* dep = cur->deps[d];
            if (!dep || !dep->active) continue;
            bool seen = false;
            for (size_t k = 0; k < qt; ++k) {
                if (queue[k] == dep) { seen = true; break; }
            }
            if (!seen && qt < kMaxMods) queue[qt++] = dep;
        }
    }
    if (best_sym && best_mod) {
        *out = symbol_pointer(*best_mod, *best_sym);
        return true;
    }
    return false;
}

// The global scope from a module on
static bool find_pointer(const char* symbol, size_t start, uintptr_t* out) {
    const Module* m = nullptr;
    const ElfSym* sym = nullptr;
    if (!lookup_symbol(symbol, ldso::VerQuery{}, nullptr, nullptr, start, nullptr, nullptr, &m, &sym)) return false;
    *out = symbol_pointer(*m, *sym);
    return true;
}

static void* ld_dlsym_at(void* handle, const char* symbol, const void* caller_pc) {
    DlLockGuard guard;
    g_has_err = false;
    if (!symbol) { set_err("null symbol"); return nullptr; }

    // RTLD_NEXT: search modules strictly after the caller's module in load order.
    if (handle == reinterpret_cast<void*>(static_cast<uintptr_t>(-1))) {
        size_t caller_idx = 0;
        const size_t start = find_mod_index_by_addr(caller_pc, &caller_idx) ? (caller_idx + 1u) : 1u;
        uintptr_t addr = 0;
        if (find_pointer(symbol, start, &addr)) {
            return reinterpret_cast<void*>(addr);
        }
        // Fallback: also search non-global active modules after caller_idx.
        for (size_t i = start; i < g_mod_count; ++i) {
            const Module& m = g_mods[i];
            if (!m.active || m.global) continue;
            ldso::VerMatch vm = ldso::VerMatch::kNone;
            const ElfSym* sym = find_sym_in_mod(m, symbol, ldso::VerQuery{}, &vm);
            if (sym && vm != ldso::VerMatch::kNone && static_cast<uint8_t>(sym->st_info >> 4) != kStbLocal) {
                return reinterpret_cast<void*>(symbol_pointer(m, *sym));
            }
        }
        set_err("symbol not found", symbol);
        return nullptr;
    }

    // RTLD_DEFAULT (nullptr) or main executable handle: search global scope from index 0.
    if (!handle || handle == &g_mods[0]) {
        uintptr_t addr = 0;
        if (find_pointer(symbol, 0, &addr)) {
            return reinterpret_cast<void*>(addr);
        }
        set_err("symbol not found", symbol);
        return nullptr;
    }

    if (!is_valid_module(handle)) {
        set_err("invalid handle");
        return nullptr;
    }
    const auto* m = static_cast<const Module*>(handle);
    uintptr_t addr = 0;
    if (lookup_in_local_dag(m, symbol, &addr)) {
        return reinterpret_cast<void*>(addr);
    }
    if (find_pointer(symbol, 0, &addr)) {
        return reinterpret_cast<void*>(addr);
    }
    set_err("symbol not found", symbol);
    return nullptr;
}

static void* ld_dlsym(void* handle, const char* symbol) {
    return ld_dlsym_at(handle, symbol, nullptr);
}

static int ld_dlclose_locked(void* handle) {
    g_has_err = false;
    if (!handle) return 0;
    if (handle == &g_mods[0]) {
        if (g_mods[0].refcount > 1) --g_mods[0].refcount;
        return 0;
    }
    if (!is_valid_module(handle)) {
        set_err("invalid handle");
        return -1;
    }
    auto* m = static_cast<Module*>(handle);
    if (m->closing) return 0;
    if (m->refcount > 1) {
        --m->refcount;
        return 0;
    }
    if (m->nodelete) {
        m->refcount = 1;
        return 0;
    }
    m->closing = true;
    // Run DT_FINI_ARRAY in reverse order, then DT_FINI, outside g_dl_lock to prevent re-entrant deadlock.
    const uintptr_t fini_arr = m->fini_array;
    const size_t fini_sz = m->fini_arraysz;
    const uintptr_t fini_fn = m->fini_fn;
    m->fini_array = 0;
    m->fini_arraysz = 0;
    m->fini_fn = 0;
    __atomic_store_n(&g_dl_lock, 0u, __ATOMIC_RELEASE);
    if (fini_arr && fini_sz) {
        const auto* fns = reinterpret_cast<void (*const*)()>(fini_arr);
        const size_t n = fini_sz / sizeof(uintptr_t);
        for (size_t k = n; k > 0; --k) {
            const uintptr_t fn_addr = reinterpret_cast<uintptr_t>(fns[k - 1]);
            if (fn_addr != 0 && fn_addr != ~static_cast<uintptr_t>(0)) {
                fns[k - 1]();
            }
        }
    }
    if (fini_fn) reinterpret_cast<void (*)()>(named_function(*m, fini_fn))();
    uint32_t spins = 0;
    while (__atomic_exchange_n(&g_dl_lock, 1u, __ATOMIC_ACQUIRE) != 0) {
        if ((++spins & 63u) == 0) {
            abi::IoRing yring;
            usr::ring_init(yring);
            (void)usr::ring_call(yring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 0));
        }
    }
    if (!m->active || m->refcount > 1 || m->nodelete) {
        m->closing = false;
        return 0;
    }

    Module* saved_deps[kMaxNeeded];
    const size_t saved_dep_count = m->dep_count;
    for (size_t d = 0; d < saved_dep_count; ++d) saved_deps[d] = m->deps[d];
    m->dep_count = 0;

    if (m->map_hi > m->map_lo || m->seg_shm_count > 0) {
        abi::IoRing ring;
        usr::ring_init(ring);
        unmap_module_memory(ring, *m);
    }
    m->active = false;
    m->closing = false;
    m->refcount = 0;
    while (g_mod_count > 1 && !g_mods[g_mod_count - 1].active) {
        --g_mod_count;
    }

    for (size_t d = 0; d < saved_dep_count; ++d) {
        if (saved_deps[d] && saved_deps[d]->active) {
            (void)ld_dlclose_locked(saved_deps[d]);
        }
    }
    return 0;
}

static int ld_dlclose(void* handle) {
    DlLockGuard guard;
    return ld_dlclose_locked(handle);
}

static const char* ld_dlerror() {
    DlLockGuard guard;
    if (!g_has_err) return nullptr;
    g_has_err = false;
    return g_last_err;
}

static int ld_dladdr(const void* addr, Dl_info* info) {
    DlLockGuard guard;
    if (!addr || !info) return 0;
    info->dli_fname = nullptr;
    info->dli_fbase = nullptr;
    info->dli_sname = nullptr;
    info->dli_saddr = nullptr;

    size_t idx = 0;
    addr = function_code(addr);
    if (!find_mod_index_by_addr(addr, &idx)) return 0;
    const Module& m = g_mods[idx];
    info->dli_fname = m.name[0] ? m.name : m.soname;
    info->dli_fbase = reinterpret_cast<void*>(m.base);

    if (!m.symtab || !m.strtab || m.symcount == 0) return 1;

    const uintptr_t target = reinterpret_cast<uintptr_t>(addr);
    const ElfSym* best = nullptr;
    uintptr_t best_va = 0;
    bool best_in_range = false;

    for (uint32_t i = 1; i < m.symcount; ++i) {
        const ElfSym* s = &m.symtab[i];
        if (s->st_shndx == kShnUndef || s->st_name == 0) continue;
        uintptr_t sva = m.base + static_cast<uintptr_t>(s->st_value);
#if defined(__hppa__) && defined(__LP64__)
        if ((s->st_info & 0xFu) == 2u && ptr_in_mod(m, reinterpret_cast<const void*>(sva), 4u * sizeof(uintptr_t))) {
            sva = reinterpret_cast<const uintptr_t*>(sva)[2];
        }
#endif
        if (sva > target) continue;
        const bool in_range = (s->st_size > 0) && (target < sva + static_cast<uintptr_t>(s->st_size));
        if (!best ||
            (in_range && !best_in_range) ||
            (in_range == best_in_range && sva > best_va)) {
            best = s;
            best_va = sva;
            best_in_range = in_range;
        }
    }
    if (best) {
        info->dli_sname = m.strtab + best->st_name;
        info->dli_saddr = reinterpret_cast<void*>(symbol_pointer(m, *best));
    }
    return 1;
}

// Module ids of the general dynamic TLS model are g_mods indices + 1; all blocks are in the static layout.
static intptr_t ld_tls_offset(uintptr_t module) {
    return (module - 1u < g_mod_count) ? g_mods[module - 1u].tls_offset : 0;
}

static abi::DlRuntimeOps g_dl_ops = {
    &ld_dlopen,
    &ld_dlsym,
    &ld_dlclose,
    &ld_dlerror,
    &ld_tls_size,
    &ld_tls_init,
    &ld_tls_offset,
};

static krnl_dl::DlExtOps g_dl_ext_ops = {
    krnl_dl::kDlExtOpsMagic,
    &ld_dladdr,
    &ld_dlsym_at,
};

} // namespace

extern "C" [[gnu::section(".text.user_entry"), noreturn]] void _start(uintptr_t arg) {
    abi::IoRing ring;
    usr::ring_init(ring);

    const auto* info = reinterpret_cast<const abi::DynStartInfo*>(arg);
    if (!info || info->magic != abi::kDynStartMagic) {
        log_err(ring, "invalid DynStartInfo");
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kExit, 0, 0, 0, 127, 0));
        for (;;) {}
    }

    g_pagesz = info->pagesz ? info->pagesz : 4096u;
    const uintptr_t task_id = static_cast<uintptr_t>(info->task_id);
    const uintptr_t main_entry = static_cast<uintptr_t>(info->entry);

    char bind_now_val[16];
    if (read_env_var(ring, "LD_BIND_NOW", bind_now_val, sizeof(bind_now_val)) && bind_now_val[0] != '\0') {
        g_env_bind_now = true;
    }

    // Register module 0 (the main executable) from its loaded program headers.
    Module& main_mod = g_mods[g_mod_count++];
    mzero(&main_mod, sizeof(main_mod));
    main_mod.active = true;
    main_mod.global = true;
    main_mod.refcount = 1;
    char argv0_buf[128];
    if (read_proc_text(ring, "/proc/argv", argv0_buf, sizeof(argv0_buf)) > 0 && argv0_buf[0] != '\0') {
        scpy(main_mod.name, sizeof(main_mod.name), argv0_buf);
    } else {
        scpy(main_mod.name, sizeof(main_mod.name), "<main>");
    }
    main_mod.base = static_cast<uintptr_t>(info->main_bias);

    uintptr_t main_lo = ~static_cast<uintptr_t>(0);
    uintptr_t main_hi = 0;
    const auto* phdrs = reinterpret_cast<const ElfPhdr*>(static_cast<uintptr_t>(info->phdr));
    for (uint64_t i = 0; i < info->phnum; ++i) {
        const auto* ph = reinterpret_cast<const ElfPhdr*>(
            reinterpret_cast<uintptr_t>(phdrs) + static_cast<size_t>(i * info->phent));
        if (ph->p_type == kPtLoad && ph->p_memsz > 0) {
            const uintptr_t lo = align_down(main_mod.base + static_cast<uintptr_t>(ph->p_vaddr), g_pagesz);
            const uintptr_t hi = align_up(main_mod.base + static_cast<uintptr_t>(ph->p_vaddr + ph->p_memsz), g_pagesz);
            if (lo < main_lo) main_lo = lo;
            if (hi > main_hi) main_hi = hi;
        } else if (ph->p_type == kPtDynamic) {
            main_mod.dynamic = reinterpret_cast<const ElfDyn*>(main_mod.base + static_cast<uintptr_t>(ph->p_vaddr));
            main_mod.dynamic_sz = static_cast<size_t>(ph->p_memsz);
        } else if (ph->p_type == kPtTls) {
            main_mod.tls_image  = main_mod.base + static_cast<uintptr_t>(ph->p_vaddr);
            main_mod.tls_filesz = static_cast<size_t>(ph->p_filesz);
            main_mod.tls_memsz  = static_cast<size_t>(ph->p_memsz);
            main_mod.tls_align  = ph->p_align ? static_cast<size_t>(ph->p_align) : 1u;
        } else if (ph->p_type == kPtGnuRelro) {
            main_mod.relro_va = main_mod.base + static_cast<uintptr_t>(ph->p_vaddr);
            main_mod.relro_sz = static_cast<size_t>(ph->p_memsz);
        }
    }
    if (main_hi > main_lo) {
        main_mod.map_lo = main_lo;
        main_mod.map_hi = main_hi;
    }

    // Load all DT_NEEDED dependencies recursively (BFS).
    if (!open_module(ring, main_mod) || !load_dependencies(ring, 0, true)) {
        log_err(ring, g_last_err);
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kExit, 0, 0, 0, 127, 0));
        for (;;) {}
    }

    // Compute static TLS layout across main + all startup shared libraries.
    assign_static_tls();

    // Relocate all modules (dependencies first, then main executable).
    for (size_t i = g_mod_count; i > 0; --i) {
        if (!relocate_module(ring, g_mods[i - 1])) {
            log_err(ring, g_last_err);
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kExit, 0, 0, 0, 127, 0));
            for (;;) {}
        }
    }

    // Set up initial thread TLS before running any constructors.
    if (g_static_tls_total > 0) {
        const size_t room = align_up(ld_tls_size(), g_pagesz);
        void* tls_mem = sys_mmap(ring, 0, room, abi::kProtRead | abi::kProtWrite);
        if (!tls_mem) {
            log_err(ring, "TLS mmap failed");
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kExit, 0, 0, 0, 127, 0));
            for (;;) {}
        }
        const uintptr_t tp = ld_tls_init(reinterpret_cast<uintptr_t>(tls_mem));
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetTls, 0, tp, 0, 0, 0));
    }

    // Publish runtime dlfcn + TLS hooks into libc.so (if loaded).
    uintptr_t dl_ops_slot = 0;
    if (lookup_symbol("__krnl_dl_ops", nullptr, nullptr, &dl_ops_slot, nullptr, nullptr) && dl_ops_slot != 0) {
        *reinterpret_cast<const abi::DlRuntimeOps**>(dl_ops_slot) = &g_dl_ops;
    }
    uintptr_t dl_ext_ops_slot = 0;
    if (lookup_symbol("__krnl_dl_ext_ops", nullptr, nullptr, &dl_ext_ops_slot, nullptr, nullptr) && dl_ext_ops_slot != 0) {
        *reinterpret_cast<const krnl_dl::DlExtOps**>(dl_ext_ops_slot) = &g_dl_ext_ops;
    }

    // Run constructors of shared libraries (not main: main's libc _start runs main's init_array).
    run_inits(1);

    // Transfer control to main's _start(task_id).
    reinterpret_cast<void (*)(uintptr_t)>(named_function(main_mod, main_entry))(task_id);
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kExit, 0, 0, 0, 0, 0));
    for (;;) {}
}
