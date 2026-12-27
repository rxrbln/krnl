// Drive the privileged Rivr shell on the serial port of scripts/test-init.sh.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using std::string;
using Row = std::vector<string>;

string command, output, pending;

[[noreturn]] void fail(const string& reason) {
    std::cerr << "test-init: " << reason << " after '" << command << "'\n" << output << pending << '\n';
    std::exit(1);
}

#define CHECK(expr) do { if (!(expr)) fail(#expr); } while (false)

bool contains(std::string_view text, std::string_view part) {
    return text.find(part) != std::string_view::npos;
}

void receive(const string& marker, int seconds = 45) {
    const auto end = Clock::now() + std::chrono::seconds(seconds);
    output.clear();
    for (;;) {
        const size_t pos = pending.find(marker);
        if (pos != string::npos) {
            output = pending.substr(0, pos);
            pending.erase(0, pos + marker.size());
            std::erase(output, '\r');
            for (auto error : {"[kern] BUG:", "user fault isolated!", "no free page: killing task"})
                if (contains(output, error)) fail(error);
            return;
        }
        const int ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - Clock::now()).count();
        pollfd fd{STDIN_FILENO, POLLIN, 0};
        if (ms <= 0 || poll(&fd, 1, ms) <= 0) fail("serial timeout");
        char buf[8192];
        const ssize_t n = read(fd.fd, buf, sizeof(buf));
        if (n <= 0) fail("guest exited");
        pending.append(buf, n);
    }
}

// Delimit the result in the guest to exclude console echo, even when boot
// messages interleave with the typed command. Keep the same shell for exec 7.
const string prompt = "\rinit-test$ \033[K";

string run(const string& line, bool success = true) {
    command = line;
    // Rivr backgrounds the entire preceding list at '&', including a
    // leading printf. Background jobs only need their launch status.
    const bool background = line.back() == '&';
    if (!background) std::cout << "printf '\\n__begin\\n'; ";
    std::cout << line << (background ? " " : "; ")
              << "printf '\\n__status=%d\\n' $?\r" << std::flush;
    receive(prompt);
    constexpr std::string_view marker = "\n__begin\n";
    const auto begin = output.find(marker);
    const auto end = output.rfind("\n__status=");
    CHECK(end != string::npos);
    int status = -1;
    CHECK(std::sscanf(output.c_str() + end, "\n__status=%d", &status) == 1 && (status == 0) == success);
    if (background) return {};
    CHECK(begin != string::npos && end >= begin + marker.size());
    return output.substr(begin + marker.size(), end - begin - marker.size());
}

string control(const string& request, bool success = true) {
    return run("echo " + request + " > /proc/svc", success);
}

string pid(const string& name, const string& text = run("svc")) {
    const auto at = text.find(name + ":#");
    if (at == string::npos) return {};
    const auto start = at + name.size() + 2;
    return text.substr(start, text.find_first_not_of("0123456789", start) - start);
}

Row row(const string& name, const string& state, const string& previous = {}) {
    const auto deadline = Clock::now() + 4s;
    do {
        std::istringstream table(run("svc status"));
        for (string line; std::getline(table, line);) {
            std::istringstream fields(line);
            Row cols;
            for (string field; fields >> field;) cols.push_back(field);
            if (cols.size() >= 10 && cols[0] == name && cols[2] == state && cols[1] != previous) return cols;
        }
        usleep(100000);
    } while (Clock::now() < deadline);
    fail(name + " did not reach " + state);
}

void memory_root() {
    run("echo kept > /written");
    for (auto action : {"kill tmpfs-srv", "restart tmpfs-srv", "load tmpfs-srv /boot/cat"}) {
        const auto error = control(action, false);
        CHECK(contains(error, "busy") || contains(error, "Busy"));
    }
    CHECK(contains(run("cat /written"), "kept"));
    control("stop ext2-srv");
    std::cerr << "ok: memory root protected, disposable ext2 instance stoppable\n";
}

void dependencies() {
    CHECK(contains(run("type svc"), "builtin"));
    for (auto cmd : {"start nosuch", "stop nosuch", "restart nosuch", "start gpu-srv@99",
                     "restart gpu-srv@99", "start wm-srv", "load net-srv", "status extra"})
        run(string("svc ") + cmd, false);
    run("(svc restart net-srv)", false);
    CHECK(row("wm-srv", "stopped")[7] == "gpu-srv@0");
    run("svc start nfs-srv");
    auto nfs = row("nfs-srv", "running");
    CHECK(nfs.back() == "/nfs/ctl");
    run("svc start httpd");
    auto http = row("httpd", "running");
    run("svc restart net-srv");
    auto after = row("httpd", "running", http[1]);
    CHECK(after[4] == "1" && after[5] == "0/5");
    run("svc kill net-srv");
    auto recovered = row("httpd", "running", after[1]);
    CHECK(recovered[4] == "2" && recovered[5] == "0/5");
    CHECK(row("nfs-srv", "running")[1] == nfs[1]);
    run("svc stop httpd");
    run("svc restart nfs-srv");
    CHECK(row("nfs-srv", "running")[1] != nfs[1]);
    run("svc stop nfs-srv");
    run("svc restart net-srv");
    CHECK(row("httpd", "stopped")[3] == "down");
    std::cerr << "ok: service commands, provider recovery and explicit stops\n";
}

void volumes() {
    run("echo initial > /written; sync; echo latest > /written; exec 7</written");
    control("stop ext2-srv", false);
    control("load ext2-srv /bin/true", false);
    run("svc restart ext2-srv", false);
    CHECK(contains(run("cat /written"), "latest"));
    run("exec 7<&-");
    std::cerr << "ok: root protected with a dirty file open\n";

    for (int i = 0; i < 3; ++i) {
        control("mount -t ext2 /dev/blk1 /data rw");
        run("exec 7</data/net-srv");
        control("umount /data", false);
        run("exec 7<&-");
        control("umount /data");
    }
    control("start syslogd");
    run("sleep 2");
    CHECK(pid("syslogd").empty());
    CHECK(row("syslogd", "completed")[1] == "-");
    const string ps = run("cat /proc/ps");
    for (auto zombie : {"ext2-srv Z", "syslogd Z", "hello Z"}) CHECK(!contains(ps, zombie));
    std::cerr << "ok: busy mount preserved, exited children reaped\n";
}

void replacements() {
    const string old = pid("net-srv");
    CHECK(!old.empty());
    run("head -c 64 /bin/cat > /tmp/partial");
    control("load net-srv /tmp/partial", false);
    CHECK(pid("net-srv") == old);
    control("mount -t ext2 /dev/blk1 /data");
    run("svc load net-srv /data/net-srv");
    const string active = pid("net-srv");
    CHECK(!active.empty() && active != old);
    // The candidate publishes a real endpoint, but not /dev/net.
    run("svc load net-srv /data/nfs-srv", false);
    auto restored = row("net-srv", "running");
    CHECK(restored[1] != active && restored[6] == "err=-110");
    CHECK(restored[8] == "loaded" && restored[9] == "/dev/net");
    CHECK(!contains(run("cat /proc/mounts"), "/nfs/ctl "));
    std::cerr << "ok: wrong endpoint rejected and previous image restored\n";
    control("umount /data");
    control("load net-srv /bin/true", false);
    const string current = pid("net-srv");
    CHECK(!current.empty() && current != restored[1] && contains(run("cat /proc/mounts"), "/dev/net "));
    std::cerr << "ok: malformed ELF rejected, working image restored after early exit\n";
}

void cancel() {
    const string original = pid("net-srv");
    CHECK(!original.empty());
    control("mount -t ext2 /dev/blk1 /slow");
    int client = 0;
    std::istringstream(run("echo $$")) >> client;
    CHECK(client > 0);
    run("sh -c 'sleep 3; kill -9 " + std::to_string(client) +
        "; sleep 3; svc; dmesg | grep service; echo observer-finished' &");
    std::cout << "echo load net-srv /slow/net-srv > /proc/svc\r" << std::flush;
    receive("observer-finished", 15);
    CHECK(contains(output, "service command failed (-110)") && pid("net-srv", output) == original);
    std::cerr << "ok: abandoned synchronous load cancelled before the deadline\n";
}

void timeout() {
    const string original = pid("net-srv");
    CHECK(!original.empty());
    for (int i = 0; i < 6; ++i) {
        control("kill tmpfs-srv");
        run("sleep 2");
        CHECK(!pid("tmpfs-srv").empty() == (i < 5));
    }
    auto failed = row("tmpfs-srv", "failed");
    CHECK(failed[4] == "5" && failed[5] == "5/5" && contains(failed[6], "limit"));
    run("svc restart tmpfs-srv");
    CHECK(row("tmpfs-srv", "running")[5] == "0/5");
    const string old = pid("tmpfs-srv");
    CHECK(!old.empty());
    std::cerr << "ok: five rapid restarts and manual recovery\n";

    control("mount -t ext2 /dev/blk1 /slow");
    run("sh -c 'sleep 3; svc > /during' &");
    const auto start = Clock::now();
    run("echo kill tmpfs-srv > /proc/svc; echo load net-srv /slow/net-srv > /proc/svc", false);
    const auto elapsed = Clock::now() - start;
    std::cerr << "slow load returned after " << std::chrono::duration<double>(elapsed).count() << " s\n";
    CHECK(elapsed > 20s && elapsed < 33s);
    const string during = run("cat /during");
    CHECK(pid("net-srv", during) == original);
    const string restarted = pid("tmpfs-srv", during);
    CHECK(!restarted.empty() && restarted != old);
    run("sleep 12");
    CHECK(pid("net-srv") == original);
    std::cerr << "ok: supervision continued during slow load, no late replacement\n";
}
} // namespace

int main(int argc, char** argv) {
    CHECK(argc == 2);
    const string test = argv[1];
    receive("\r$ \033[K");
    std::cout << "PS1='init-test$ '; export PATH=" << (test == "memory" ? "/ext2/bin" : "/bin") << ":/boot\r" << std::flush;
    receive(prompt);
    if (test == "memory") memory_root();
    else if (test == "disk") {
        dependencies();
        volumes();
        replacements();
    } else if (test == "cancel") cancel();
    else if (test == "timeout") timeout();
    else fail("unknown test");
}
