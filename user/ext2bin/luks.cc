// Opens, closes, shows and makes encrypted volumes (LUKS1, LUKS2); blk-srv only gets the key of the volume
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/luks.h"
#include "common/ring_client.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/getopt.h"
#include "libc/pthread.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/mman.h"
#include "libc/termios.h"
#include "libc/time.h"
#include "libc/unistd.h"

namespace usr { // the containers use the heap of libc
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
} // namespace usr

namespace {

constexpr char kUsage[] =
    "usage: luks open [-k <key file>] <device> <name>     to /dev/mapper/<name>\n"
    "       luks close <name>\n"
    "       luks dump <device>\n"
    "       luks format [-k <key file>] [-s <sector size>] [-m <MiB>] [-t <passes>] [-y] <device>\n"
    "  a key file is used as it is, - is the standard input; -m and -t set the cost of guessing the passphrase\n";

abi::IoRing g_ring;

int fail(const char* what, const char* why) {
    fprintf(stderr, "luks: %s: %s\n", what, why);
    return 1;
}

const char* reason() {
    return errno == EBUSY ? "in use" : errno == EPERM || errno == EACCES ? "not permitted" : strerror(errno);
}

// --- Device ---

bool transfer(int fd, uint64_t at, void* to, const void* from, size_t n) {
    for (size_t done = 0; done < n;) {
        if (at + done > static_cast<size_t>(-1)) return false; // more than an offset can hold here
        const auto pos = static_cast<size_t>(at + done);
        const ssize_t r = to ? pread(fd, static_cast<char*>(to) + done, n - done, pos) : pwrite(fd, static_cast<const char*>(from) + done, n - done, pos);
        if (r <= 0) return false;
        done += static_cast<size_t>(r);
    }
    return true;
}
auto reader(int fd) {
    return [fd](uint64_t at, void* to, size_t n) { return transfer(fd, at, to, nullptr, n); };
}

// --- Passphrases ---

termios g_terminal;

void restore_terminal(int sig) {
    (void)tcsetattr(0, TCSANOW, &g_terminal);
    signal(sig, SIG_DFL);
    raise(sig);
}

// A line, or all there is
bool read_secret(int fd, bool line, luks::Secret& out) {
    size_t n = 0;
    bool ended = false;
    while (!ended) {
        if (!out.resize(n + (line ? 1 : 4096))) return false;
        const ssize_t r = read(fd, out.data() + n, line ? 1 : 4096);
        if (r < 0) return false;
        ended = r == 0 || (line && out.data()[n] == '\n');
        if (!ended) n += static_cast<size_t>(r);
    }
    return out.resize(n);
}

bool ask(const char* prompt, luks::Secret& out) {
    if (!isatty(0) || tcgetattr(0, &g_terminal)) return read_secret(0, true, out);
    fputs(prompt, stderr);
    termios quiet = g_terminal;
    quiet.c_lflag &= ~static_cast<tcflag_t>(ECHO);
    signal(SIGINT, restore_terminal);
    signal(SIGTERM, restore_terminal);
    const bool ok = !tcsetattr(0, TCSAFLUSH, &quiet) && read_secret(0, true, out);
    (void)tcsetattr(0, TCSANOW, &g_terminal);
    signal(SIGINT, SIG_DFL);
    signal(SIGTERM, SIG_DFL);
    fputc('\n', stderr);
    return ok;
}

bool key_file(const char* path, luks::Secret& out) {
    const int fd = strcmp(path, "-") ? open(path, O_RDONLY) : 0;
    const bool ok = fd >= 0 && read_secret(fd, false, out);
    if (fd > 0) close(fd);
    return ok;
}

// --- Argon2 ---

uint32_t cpus() {
    const long n = sysconf(_SC_NPROCESSORS_ONLN);
    return n > 1 ? static_cast<uint32_t>(n) : 1u;
}

// f(0) to f(n - 1), on as many threads as there are CPUs
struct Threads {
    template <class F> void operator()(uint32_t n, F f) const {
        struct Work { F* f; uint32_t n, next; } work{&f, n, 0};
        const auto run = [](void* arg) -> void* {
            auto* w = static_cast<Work*>(arg);
            for (uint32_t i; (i = __atomic_fetch_add(&w->next, 1u, __ATOMIC_RELAXED)) < w->n;) (*w->f)(i);
            return nullptr;
        };
        usr::Vec<pthread_t> threads;
        for (const uint32_t most = n < cpus() ? n : cpus(); threads.size() + 1 < most;) {
            pthread_t t;
            if (!threads.reserve(threads.size() + 1) || pthread_create(&t, nullptr, run, &work)) break;
            (void)threads.push(t);
        }
        run(&work);
        for (pthread_t t : threads) pthread_join(t, nullptr);
    }
};

// Memory that is there, as a page that is missing later ends the program
class Memory {
public:
    explicit Memory(uint64_t n) : n_(n <= static_cast<size_t>(-1) ? static_cast<size_t>(n) : 0) {
        if (!n_) return;
        p_ = mmap(nullptr, n_, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        constexpr size_t kStep = 1u << 20;
        for (size_t at = 0; p_ != MAP_FAILED && at < n_; at += kStep) {
            const auto part = static_cast<uint32_t>(n_ - at < kStep ? n_ - at : kStep);
            if (!usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kAdvise, 0, reinterpret_cast<uintptr_t>(p_) + at, part, abi::kAdvWillNeed, 1))) continue;
            munmap(p_, n_);
            p_ = MAP_FAILED;
        }
    }
    ~Memory() { if (*this) munmap(p_, n_); }
    Memory(const Memory&) = delete;
    Memory& operator=(const Memory&) = delete;
    explicit operator bool() const { return p_ != MAP_FAILED; }
    void* data() const { return p_; }

private:
    void* p_ = MAP_FAILED;
    size_t n_;
};

bool argon2(const crypto::Argon2& a, uint8_t* out, uint32_t len, const void* pass, size_t pass_len, const void* salt, size_t salt_len) {
    Memory work(a.memory_bytes());
    if (!work) return false;
    a.derive(out, len, pass, pass_len, salt, salt_len, work.data(), Threads{});
    return true;
}

// --- Commands ---

bool load(int fd, const char* device, luks::Volume& v) {
    if (luks::load(reader(fd), v)) return true;
    fail(device, v.problem.data());
    return false;
}

// Tries the slots, preferred ones first.
bool find_key(int fd, const char* device, const luks::Volume& v, const luks::Secret& pass, luks::Secret& key) {
    bool tried = false, no_memory = false;
    uint32_t memory = 0;
    for (uint32_t priority = 3; priority-- > 1;) {
        for (const luks::Slot& s : v.slots) {
            if (s.problem || s.priority != priority) continue;
            switch (luks::unlock(reader(fd), v, s, pass, key, argon2)) {
            case luks::Unlock::kOk: return true;
            case luks::Unlock::kReadError: fail(device, "cannot read a key slot"); break;
            case luks::Unlock::kWrongPass: tried = true; break;
            case luks::Unlock::kNoMemory: no_memory = true; if (s.memory > memory) memory = s.memory; break;
            }
        }
    }
    if (no_memory) fprintf(stderr, "luks: %s: a key slot needs %u MiB of memory, which are not available\n", device, (memory + 1023u) / 1024u);
    if (tried) fail(device, "no key slot for this passphrase");
    else if (!no_memory) fail(device, "no key slot that can be used");
    return false;
}

// The mapping travels in shared memory, as the kernel would keep a small message.
int map(int fd, const luks::Volume& v, const luks::Secret& key, const char* name) {
    const size_t name_len = strlen(name), len = sizeof(abi::BlkCryptMap) + key.size() + name_len;
    const int32_t id = usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, static_cast<uint32_t>(len), abi::kShmPrivate, 2));
    auto* p = id > 0 ? reinterpret_cast<uint8_t*>(usr::shm_map(g_ring, static_cast<uint32_t>(id), static_cast<uint32_t>(len))) : nullptr;
    if (!p) {
        if (id > 0) (void)usr::shm_unmap(g_ring, static_cast<uint32_t>(id));
        return abi::kErrNoMem;
    }
    const abi::BlkCryptMap m{v.offset, v.size, v.iv, v.sector_size, v.discards ? abi::kCryptDiscards : 0u, static_cast<uint32_t>(key.size()), static_cast<uint32_t>(name_len)};
    memcpy(p, &m, sizeof(m));
    memcpy(p + sizeof(m), key.data(), key.size());
    memcpy(p + sizeof(m) + key.size(), name, name_len);
    abi::Sqe q = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), 0, static_cast<uint32_t>(len), 0, 3);
    q.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
    q.aux[0] = static_cast<uint32_t>(id);
    q.aux[1] = abi::kBlkCrypt;
    const int32_t r = usr::call_service(g_ring, q);
    crypto::wipe(p, len);
    (void)usr::shm_unmap(g_ring, static_cast<uint32_t>(id));
    return r;
}

int open_volume(const char* device, const char* name, const char* key_path) {
    const int fd = open(device, O_RDWR);
    if (fd < 0) return fail(device, reason());
    luks::Volume v;
    if (!load(fd, device, v)) { close(fd); return 1; }
    if (v.refused()) { close(fd); return fail(device, v.problem.data()); }
    if (!v.other_copy) fail(device, "warning: one of the two headers is damaged");
    luks::Secret pass, key;
    if (key_path ? !key_file(key_path, pass) : !ask("Passphrase: ", pass)) { close(fd); return fail(key_path ? key_path : "passphrase", "cannot be read"); }
    if (!find_key(fd, device, v, pass, key)) { close(fd); return 1; }
    const int r = map(fd, v, key, name);
    close(fd);
    switch (r) {
    case abi::kErrPerm: return fail(name, "only root can open volumes");
    case abi::kErrBusy: return fail(device, "in use");
    case abi::kErrExists: return fail(name, "there is a volume of that name");
    case abi::kErrInval: return fail(name, "the name or the place of the volume is not valid");
    case abi::kErrNoMem: return fail(name, "no memory");
    default: return r > 0 ? 0 : fail(name, "the volume cannot be opened");
    }
}

int close_volume(const char* name) {
    if (!name || !*name) return fail("close", "empty volume name");
    for (const char* p = name; *p; ++p) {
        if (static_cast<unsigned char>(*p) <= 0x20u || *p == '/') return fail(name, "invalid volume name");
    }
    usr::Vec<char> c;
    if (!c.fmt("crypt close %s", name)) return fail(name, "no memory");
    const int fd = open("/dev/blk0.ctl", O_WRONLY);
    const bool ok = fd >= 0 && write(fd, c.data(), c.size()) == static_cast<ssize_t>(c.size());
    const int saved = errno;
    if (fd >= 0) close(fd);
    errno = saved;
    return ok ? 0 : fail(name, errno == ENOENT ? "no such volume" : reason());
}

int dump(const char* device) {
    const int fd = open(device, O_RDONLY);
    if (fd < 0) return fail(device, reason());
    luks::Volume v;
    if (!load(fd, device, v)) { close(fd); return 1; }
    const auto show = [](const char* what, const char* text) { // the header may hold anything
        printf("%-12s", what);
        utf8::printable(text, strlen(text), [](const char* c, size_t bytes) { fwrite(c, 1, bytes, stdout); });
        putchar('\n');
    };
    printf("version     %u%s\n", v.version, v.other_copy ? "" : " (one of the two headers is damaged)");
    show("uuid", v.uuid);
    if (v.label[0]) show("label", v.label);
    if (v.cipher.size() > 1) show("cipher", v.cipher.data());
    if (v.key_size) printf("key         %u bits\n", v.key_size * 8u);
    printf("data        at %llu, sectors of %u%s\n", static_cast<unsigned long long>(v.offset), v.sector_size, v.discards ? ", discards allowed" : "");
    if (v.size) printf("size        %llu\n", static_cast<unsigned long long>(v.size));
    printf("digest      %s, %u iterations\n", luks::kHashNames[static_cast<size_t>(v.digest_hash)], v.digest_iterations);
    for (const luks::Slot& s : v.slots) {
        printf("slot %-7u", s.number);
        if (s.problem) printf("%s\n", s.problem);
        else if (s.kdf == luks::Kdf::kPbkdf2) printf("pbkdf2 %s, %u iterations", luks::kHashNames[static_cast<size_t>(s.kdf_hash)], s.iterations);
        else printf("%s, %u passes, %u KiB, %u lanes", luks::kKdfNames[static_cast<size_t>(s.kdf)], s.iterations, s.memory, s.lanes);
        if (!s.problem) puts(s.priority == 0 ? ", ignored" : s.priority == 2 ? ", preferred" : "");
    }
    if (v.refused()) show("not usable", v.problem.data());
    return 0;
}

uint64_t now_ms() {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return static_cast<uint64_t>(t.tv_sec) * 1000u + static_cast<uint64_t>(t.tv_nsec) / 1000000u;
}

int format(const char* device, const char* key_path, uint32_t sector_size, uint32_t mib, uint32_t passes, bool yes) {
    if (sector_size != 512 && sector_size != 1024 && sector_size != 2048 && sector_size != 4096) return fail("sector size", "must be 512, 1024, 2048 or 4096");
    const uint32_t lanes = cpus() < 4 ? cpus() : 4;
    luks::Costs costs{passes, mib << 10, lanes, 1000};
    if (mib >= 1u << 22 || !crypto::Argon2{crypto::Argon2::kId, passes, costs.memory, lanes}.valid()) return fail("format", "these costs are not possible");
    const int fd = open(device, O_RDWR | O_EXCL);
    if (fd < 0) return fail(device, reason());
    uint8_t probe[4096];
    if (!transfer(fd, luks::kDataOffset, probe, nullptr, sizeof(probe))) return fail(device, "too small, the header alone takes 16 MiB");
    if (!yes) {
        fprintf(stderr, "All data on %s will be lost. Type YES to go on: ", device);
        char answer[8];
        if (!fgets(answer, sizeof(answer), stdin) || strcmp(answer, "YES\n")) return fail(device, "not changed");
    }
    luks::Secret pass, again;
    if (key_path ? !key_file(key_path, pass) : !ask("New passphrase: ", pass)) return fail(key_path ? key_path : "passphrase", "cannot be read");
    if (!pass.size()) return fail("passphrase", "is empty");
    if (!key_path && isatty(0) && (!ask("Once more: ", again) || again.size() != pass.size() || memcmp(again.data(), pass.data(), pass.size()))) return fail("passphrase", "not the same");

    // As many rounds for the digest as take about an eighth of a second
    uint8_t out[32];
    uint64_t took = 0;
    for (uint32_t rounds = costs.digest_iterations; took < 125 && rounds < 1u << 30; rounds *= 2) {
        const uint64_t from = now_ms();
        (void)luks::pbkdf2(luks::Hash::kSha256, out, sizeof(out), "", 0, out, 0, rounds);
        took = now_ms() - from;
        costs.digest_iterations = rounds;
    }
    const int random = open("/dev/random", O_RDONLY); // waits for a good seed
    const char* error = luks::create(
        [fd](uint64_t at, const void* from, size_t n) { return transfer(fd, at, nullptr, from, n); },
        [random](uint8_t* to, size_t n) {
            for (ssize_t r; n; to += r, n -= static_cast<size_t>(r)) if ((r = read(random, to, n)) <= 0) return false;
            return true;
        },
        sector_size, costs, pass, argon2);
    if (!error && fsync(fd)) error = "cannot write";
    close(random);
    close(fd);
    return error ? fail(device, error) : 0;
}

bool number(const char* s, uint32_t& out) {
    uint64_t n = 0;
    if (!usr::Json::digits(s, s + strlen(s), n) || !n || n > ~0u) return false;
    out = static_cast<uint32_t>(n);
    return true;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    usr::ring_init(g_ring);
    const char* key = nullptr;
    uint32_t sector_size = 4096, mib = 256, passes = 4;
    bool yes = false, good = argc > 1;
    const char* const command = good ? argv[1] : "";
    --argc, ++argv;
    for (int c; good && (c = getopt(argc, argv, "k:s:m:t:y")) != -1;) {
        if (c == 'k') key = optarg;
        else if (c == 's') good = number(optarg, sector_size);
        else if (c == 'm') good = number(optarg, mib);
        else if (c == 't') good = number(optarg, passes);
        else if (c == 'y') yes = true;
        else good = false;
    }
    const int left = argc - optind;
    if (good && !strcmp(command, "open") && left == 2) return open_volume(argv[optind], argv[optind + 1], key);
    if (good && !strcmp(command, "close") && left == 1) return close_volume(argv[optind]);
    if (good && !strcmp(command, "dump") && left == 1) return dump(argv[optind]);
    if (good && !strcmp(command, "format") && left == 1) return format(argv[optind], key, sector_size, mib, passes, yes);
    fputs(kUsage, stderr);
    return 2;
}
