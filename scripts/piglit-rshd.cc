// Runs Piglit tests on a krnl machine through rshd (telnet) and records result and GPU draw counts of each
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// build: c++ -std=c++20 -O1 -o piglit-rshd scripts/piglit-rshd.cc
// usage: piglit-rshd <host> <list> <outdir> [timeout_s] [setup command]...
//   list: one "label<TAB>command" per line. outdir receives results.tsv and <n>.log for non-passing tests.
//   The setup commands run whenever the machine has no /dev/fb0 (first connect, after a reboot).
//   RSHD_PASSWORD overrides the default password "test". MAX_GPU_TEMP=<C> stops the run once the driver's
//   gpu_temp= in /dev/fb0/ctl reaches it.
//   The target has to run an INTERACTIVE=1 image: in a plain one the console shell exits after its self-tests
//   and the kernel powers off when this session, the last client, ends.
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <thread>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

class Shell {
public:
    Shell(std::string host, std::vector<std::string> setup) : host_(std::move(host)), setup_(std::move(setup)) {}
    ~Shell() { drop(); }

    bool connected() const { return fd_ >= 0; }

    bool connect(double wait_s) {
        drop();
        for (const auto t0 = Clock::now(); since(t0) < wait_s; std::this_thread::sleep_for(std::chrono::seconds(2))) {
            if (login()) return prepare();
            drop();
        }
        return false;
    }

    // Sends one command; false on a timeout or a lost connection (then connected() is false).
    bool run(const std::string& cmd, std::string& out, double timeout_s) {
        out.clear();
        return put(cmd + "\r") && until("\n$ ", out, timeout_s);
    }

    bool interrupt() {
        std::string rest;
        return put("\003") && until("$ ", rest, 10.0);
    }

private:
    void drop() {
        if (fd_ >= 0) close(fd_);
        fd_ = -1;
        iac_ = 0;
    }

    bool login() {
        addrinfo hints{}, *ai = nullptr;
        hints.ai_socktype = SOCK_STREAM;
        if (getaddrinfo(host_.c_str(), "2323", &hints, &ai) != 0) return false;
        fd_ = socket(ai->ai_family, SOCK_STREAM, 0);
        const timeval tv{3, 0};
        setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        const bool up = ::connect(fd_, ai->ai_addr, ai->ai_addrlen) == 0;
        freeaddrinfo(ai);
        const char* pw = std::getenv("RSHD_PASSWORD");
        std::string s;
        return up && until("assword: ", s, 8.0) && put(std::string(pw ? pw : "test") + "\r") && (s.clear(), until("$ ", s, 8.0));
    }

    bool prepare() {
        std::string s;
        if (!run("cat /dev/fb0/ctl", s, 10.0)) return false;
        if (s.find("ENOENT") == std::string::npos) return true;
        for (const std::string& c : setup_)
            if (!run(c, s, 30.0)) return false;
        for (const auto t0 = Clock::now(); since(t0) < 20.0; std::this_thread::sleep_for(std::chrono::milliseconds(500))) {
            if (!run("cat /dev/fb0/ctl", s, 10.0)) return false;
            if (s.find("ENOENT") == std::string::npos) return true;
        }
        return false;
    }

    bool put(const std::string& s) {
        for (size_t off = 0; off < s.size();) {
            const ssize_t n = fd_ < 0 ? -1 : ::send(fd_, s.data() + off, s.size() - off, MSG_NOSIGNAL);
            if (n <= 0) return drop(), false;
            off += static_cast<size_t>(n);
        }
        return true;
    }

    // Reads until the text ends with `tail`; telnet negotiation, NUL and CR are dropped.
    bool until(const std::string& tail, std::string& out, double timeout_s) {
        char buf[4096];
        for (const auto t0 = Clock::now(); since(t0) < timeout_s;) {
            pollfd p{fd_, POLLIN, 0};
            if (poll(&p, 1, static_cast<int>((timeout_s - since(t0)) * 1000) + 1) <= 0) continue;
            const ssize_t n = recv(fd_, buf, sizeof(buf), 0);
            if (n <= 0) return drop(), false;
            for (ssize_t i = 0; i < n; ++i) {
                const auto c = static_cast<unsigned char>(buf[i]);
                if (iac_ == 1) iac_ = c >= 251 && c <= 254 ? 2 : 0;
                else if (iac_ == 2) iac_ = 0;
                else if (c == 255) iac_ = 1;
                else if (c != 0 && c != '\r') out.push_back(static_cast<char>(c));
            }
            if (out.ends_with(tail)) return true;
        }
        return false;
    }

    std::string host_;
    std::vector<std::string> setup_;
    int fd_ = -1, iac_ = 0;
};

std::string result_of(const std::string& out) {
    std::string r;
    for (size_t at = out.find("PIGLIT:"); at != std::string::npos; at = out.find("PIGLIT:", at + 7)) {
        const size_t k = out.find("\"result\"", at), eol = out.find('\n', at);
        if (k == std::string::npos || (eol != std::string::npos && k > eol)) continue;
        const size_t q1 = out.find('"', out.find(':', k + 8));
        const size_t q2 = q1 == std::string::npos ? q1 : out.find('"', q1 + 1);
        if (q2 != std::string::npos) r = out.substr(q1 + 1, q2 - q1 - 1);
    }
    return r;
}

struct Draws {
    long hw = -1, sw = -1, temp = -1;
};

Draws draws(Shell& sh) {
    std::string s;
    Draws d;
    if (!sh.run("cat /dev/fb0/ctl", s, 10.0)) return d;
    const size_t h = s.find("pipe_hw="), w = s.find("pipe_sw=");
    if (h != std::string::npos) d.hw = std::atol(s.c_str() + h + 8);
    if (w != std::string::npos) d.sw = std::atol(s.c_str() + w + 8);
    if (const size_t t = s.find("gpu_temp="); t != std::string::npos && std::isdigit(static_cast<unsigned char>(s[t + 9])))
        d.temp = std::atol(s.c_str() + t + 9);
    return d;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 4) {
        std::fprintf(stderr, "usage: %s <host> <list> <outdir> [timeout_s] [setup command]...\n", argv[0]);
        return 2;
    }
    const double timeout = argc > 4 ? std::atof(argv[4]) : 30.0;
    std::vector<std::pair<std::string, std::string>> tests;
    std::ifstream list(argv[2]);
    for (std::string line; std::getline(list, line);) {
        const size_t tab = line.find('\t');
        if (tab != std::string::npos) tests.emplace_back(line.substr(0, tab), line.substr(tab + 1));
    }
    const std::string dir = argv[3];
    std::filesystem::create_directories(dir);
    std::ofstream tsv(dir + "/results.tsv");
    std::map<std::string, int> count;

    Shell sh(argv[1], std::vector<std::string>(argv + (argc > 5 ? 5 : argc), argv + argc));
    if (!sh.connect(120.0)) {
        std::fprintf(stderr, "no shell on %s\n", argv[1]);
        return 2;
    }
    Draws prev = draws(sh);
    const char* max_temp = std::getenv("MAX_GPU_TEMP");
    const long limit = max_temp ? std::atol(max_temp) : 0;
    int rc = 0;
    for (size_t i = 0; i < tests.size(); ++i) {
        std::string out;
        const auto t0 = Clock::now();
        const bool done = sh.run(tests[i].second, out, timeout);
        const double secs = since(t0);
        std::string res = result_of(out);
        if (out.find("user fault") != std::string::npos || out.find("killing task") != std::string::npos) res = "crash";
        if (!done && res.empty()) res = sh.connected() ? "timeout" : "lost";
        if (res.empty()) res = out.find("unknown command") != std::string::npos ? "noexec" : "noresult";
        if (!done && (!sh.connected() || !sh.interrupt()) && !sh.connect(180.0)) rc = 1;
        Draws now = rc ? Draws{} : draws(sh);
        if (!rc && now.hw < 0 && sh.connect(180.0)) now = draws(sh);
        const bool same = now.hw >= prev.hw && now.sw >= prev.sw; // counters restart with gpu-srv
        const long hw = same ? now.hw - prev.hw : now.hw, sw = same ? now.sw - prev.sw : now.sw;
        prev = now;
        ++count[res];
        tsv << tests[i].first << '\t' << res << '\t' << secs << '\t' << hw << '\t' << sw << '\n' << std::flush;
        std::printf("[%4zu/%zu] %-9s %5.1fs hw=%ld sw=%ld %s\n", i + 1, tests.size(), res.c_str(), secs, hw, sw,
                    tests[i].first.c_str());
        std::fflush(stdout);
        if (res != "pass") std::ofstream(dir + "/" + std::to_string(i + 1) + ".log") << tests[i].second << "\n" << out;
        if (rc) {
            std::printf("%s does not answer after test %zu\n", argv[1], i + 1);
            break;
        }
        if (limit > 0 && now.temp >= limit) {
            std::printf("GPU at %ld C after test %zu, MAX_GPU_TEMP %ld: stopped\n", now.temp, i + 1, limit);
            rc = 3;
            break;
        }
    }
    std::printf("SUMMARY:");
    for (const auto& [k, v] : count) std::printf(" %s=%d", k.c_str(), v);
    std::printf(" total=%zu\n", tests.size());
    return rc;
}
