// Live process monitor for krnl
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/getopt.h"
#include "libc/poll.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/ioctl.h"
#include "libc/termios.h"
#include "libc/time.h"
#include "libc/unistd.h"
#include <stdint.h>

namespace {

struct Process {
    unsigned pid, generation, uid, ticks;
    char state, name[32];
    long long rss;
    unsigned long long cpu;
};

struct Sample {
    unsigned long long uptime, idle, total, free;
    unsigned cpus, page_kib, load[3];
    Process* tasks = nullptr;
    size_t count = 0;

    ~Sample() { ::free(tasks); }
    void swap_tasks(Sample& other) {
        Process* saved = tasks;
        tasks = other.tasks;
        other.tasks = saved;
    }
};

enum Sort { kCpu, kMemory, kPid };
Sort sort_by = kCpu;
volatile sig_atomic_t interrupted = 0;

void interrupt(int sig) { interrupted = sig; }

int by_pid(const void* a, const void* b) {
    const auto x = static_cast<const Process*>(a)->pid, y = static_cast<const Process*>(b)->pid;
    return x < y ? -1 : x > y;
}

int display_order(const void* a, const void* b) {
    const auto& x = *static_cast<const Process*>(a);
    const auto& y = *static_cast<const Process*>(b);
    if (sort_by != kPid) {
        if (sort_by == kCpu && x.cpu != y.cpu) return x.cpu > y.cpu ? -1 : 1;
        if (x.rss != y.rss) return x.rss > y.rss ? -1 : 1;
    }
    return by_pid(a, b);
}

const Process* previous(const Sample& sample, const Process& task) {
    size_t low = 0, high = sample.count;
    while (low < high) {
        const size_t mid = low + (high - low) / 2;
        if (sample.tasks[mid].pid < task.pid) low = mid + 1;
        else high = mid;
    }
    if (low == sample.count || sample.tasks[low].pid != task.pid ||
        sample.tasks[low].generation != task.generation) return nullptr;
    return &sample.tasks[low];
}

bool read_sample(Sample& sample) {
    // A single read keeps task records together even when a process exits during refresh.
    size_t capacity = 4096;
    char* text = nullptr;
    ssize_t n;
    for (;;) {
        auto* larger = static_cast<char*>(realloc(text, capacity + 1));
        if (!larger) { free(text); return false; }
        text = larger;
        n = readfile(AT_FDCWD, "/proc/taskstats", text, capacity, 0);
        if (n < 0 || static_cast<size_t>(n) < capacity) break;
        capacity *= 2;
    }
    if (n <= 0) { free(text); return false; }
    text[n] = 0;
    char* record = strchr(text, '\n');
    if (!record || sscanf(text, "%llu %llu %u %u %llu %llu %u %u %u",
                          &sample.uptime, &sample.idle, &sample.cpus, &sample.page_kib,
                          &sample.total, &sample.free, &sample.load[0], &sample.load[1], &sample.load[2]) != 9) {
        free(text);
        return false;
    }
    size_t count = 0;
    for (const char* p = record + 1; *p; ++p) count += *p == '\n';
    auto* tasks = static_cast<Process*>(calloc(count, sizeof(Process)));
    if (!tasks) { free(text); return false; }
    free(sample.tasks);
    sample.tasks = tasks;
    sample.count = 0;
    while (*++record) {
        char* end = strchr(record, '\n');
        if (!end) break;
        *end = 0;
        Process& task = tasks[sample.count];
        int name_at = 0;
        if (sscanf(record, "%u %u %u %c %u %lld %n", &task.pid, &task.generation, &task.uid,
                   &task.state, &task.ticks, &task.rss, &name_at) == 6 && name_at > 0) {
            snprintf(task.name, sizeof(task.name), "%s", record + name_at);
            ++sample.count;
        }
        record = end;
    }
    free(text);
    return sample.count == count;
}

void show(Sample& sample, const Sample& old, long pid, int rows, int cols) {
    const auto elapsed = sample.uptime > old.uptime ? sample.uptime - old.uptime : 0;
    unsigned run = 0, sleep = 0, stop = 0, zombie = 0;
    for (size_t i = 0; i < sample.count; ++i) {
        Process& task = sample.tasks[i];
        const Process* last = previous(old, task);
        // Scheduler task ticks are 10 ms. A threaded process can use more than one CPU.
        task.cpu = elapsed && last ? 10000000ULL * (task.ticks - last->ticks) / elapsed : 0;
        switch (task.state) {
        case 'R': ++run; break;
        case 'T': ++stop; break;
        case 'Z': ++zombie; break;
        default: ++sleep; break;
        }
    }
    qsort(sample.tasks, sample.count, sizeof(Process), display_order);
    const auto interval = elapsed * sample.cpus;
    const auto idle = sample.idle >= old.idle ? sample.idle - old.idle : 0;
    const auto idle_pct = interval ? (idle < interval ? idle * 1000 / interval : 1000) : 0;
    const auto busy_pct = interval ? 1000 - idle_pct : 0;
    const auto seconds = sample.uptime / 1000000;
    printf("top - up %llu:%02llu, load average: %u.%02u %u.%02u %u.%02u\n",
           seconds / 3600, seconds / 60 % 60, sample.load[0] / 100, sample.load[0] % 100,
           sample.load[1] / 100, sample.load[1] % 100, sample.load[2] / 100, sample.load[2] % 100);
    printf("Tasks: %zu total, %u running, %u sleeping, %u stopped, %u zombie\n",
           sample.count, run, sleep, stop, zombie);
    printf("CPU: %llu.%llu%% busy, %llu.%llu%% idle (%u CPUs)\n",
           busy_pct / 10, busy_pct % 10, idle_pct / 10, idle_pct % 10, sample.cpus);
    printf("KiB Mem: %llu total, %llu used, %llu free\n", sample.total,
           sample.total > sample.free ? sample.total - sample.free : 0, sample.free);
    puts("    PID   UID S   %CPU   %MEM   RSS(K)       TIME+ COMMAND");
    const int name_width = cols > 51 ? cols - 51 : 0;
    for (size_t i = 0; i < sample.count && rows != 0; ++i) {
        const Process& task = sample.tasks[i];
        if (pid >= 0 && task.pid != static_cast<unsigned long>(pid)) continue;
        if (rows > 0) --rows;
        printf("%7u %5u %c %4llu.%llu ", task.pid, task.uid, task.state, task.cpu / 10, task.cpu % 10);
        if (task.rss < 0) printf("     -        - ");
        else {
            const auto rss = static_cast<unsigned long long>(task.rss) * sample.page_kib;
            const auto mem = sample.total ? rss * 1000 / sample.total : 0;
            printf("%4llu.%llu %8llu ", mem / 10, mem % 10, rss);
        }
        printf("%5u:%02u.%02u %.*s\n", task.ticks / 6000, task.ticks / 100 % 60,
               task.ticks % 100, name_width, task.name);
    }
    // The next frame matches counters by process ID and generation.
    qsort(sample.tasks, sample.count, sizeof(Process), by_pid);
}

bool wait_frame(bool interactive, int ms) {
    if (!interactive) {
        const timespec delay{ms / 1000, (ms % 1000) * 1000000L};
        nanosleep(&delay, nullptr);
        return !interrupted;
    }
    pollfd input{STDIN_FILENO, POLLIN, 0};
    const int n = poll(&input, 1, ms);
    if (n < 0) return errno == EINTR && !interrupted;
    if (n == 0) return true;
    if (input.revents & (POLLHUP | POLLNVAL)) return false;
    if (!(input.revents & POLLIN)) return true;
    char key;
    return read(STDIN_FILENO, &key, 1) == 1 && key != 'q' && key != 'Q' && key != 3;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    bool batch = false;
    long iterations = 0, pid = -1;
    int delay = 1000;
    static const option options[] = {
        {"batch", no_argument, nullptr, 'b'}, {"iterations", required_argument, nullptr, 'n'},
        {"delay", required_argument, nullptr, 'd'}, {"pid", required_argument, nullptr, 'p'},
        {"sort", required_argument, nullptr, 'o'}, {"help", no_argument, nullptr, 'h'}, {}
    };
    for (int c; (c = getopt_long(argc, argv, "bn:d:p:o:h", options, nullptr)) != -1;) {
        char* end = nullptr;
        if (c == 'b') batch = true;
        else if (c == 'n' || c == 'p') {
            errno = 0;
            const long value = strtol(optarg, &end, 10);
            if (*optarg && !*end && !errno && value >= (c == 'n' ? 1 : 0) &&
                (c != 'p' || static_cast<unsigned long>(value) <= UINT32_MAX)) {
                (c == 'n' ? iterations : pid) = value;
                continue;
            }
            fprintf(stderr, "top: invalid value '%s'\n", optarg);
            return 2;
        } else if (c == 'd') {
            const double seconds = strtod(optarg, &end);
            if (!*optarg || *end || !(seconds >= 0.0 && seconds <= 86400.0)) {
                fprintf(stderr, "top: invalid delay '%s'\n", optarg);
                return 2;
            }
            delay = static_cast<int>(seconds * 1000);
            if (seconds > 0.0 && delay == 0) delay = 1;
        } else if (c == 'o') {
            if (!strcmp(optarg, "cpu")) sort_by = kCpu;
            else if (!strcmp(optarg, "mem")) sort_by = kMemory;
            else if (!strcmp(optarg, "pid")) sort_by = kPid;
            else {
                fprintf(stderr, "top: unknown sort field '%s'\n", optarg);
                return 2;
            }
        } else {
            fputs("usage: top [-b] [-n COUNT] [-d SEC] [-p PID] [-o cpu|mem|pid]\n", c == 'h' ? stdout : stderr);
            return c == 'h' ? 0 : 2;
        }
    }
    if (optind != argc) {
        fprintf(stderr, "top: unexpected operand '%s'\n", argv[optind]);
        return 2;
    }

    termios saved{};
    bool interactive = false;
    if (!batch && isatty(STDIN_FILENO) && isatty(STDOUT_FILENO) && tcgetattr(STDIN_FILENO, &saved) == 0) {
        signal(SIGINT, interrupt);
        signal(SIGQUIT, interrupt);
        signal(SIGHUP, interrupt);
        signal(SIGTERM, interrupt);
        termios raw = saved;
        cfmakeraw(&raw);
        interactive = tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0;
    }
    if (!batch && !interactive && !iterations) iterations = 1;
    Sample sample{}, old{};
    int rc = 0;
    while (!interrupted) {
        if (!read_sample(sample)) {
            fputs("top: cannot read /proc/taskstats\n", stderr);
            rc = 1;
            break;
        }
        winsize size{};
        if (interactive) {
            ioctl(STDOUT_FILENO, TIOCGWINSZ, &size);
            fputs("\x1b[H\x1b[2J", stdout);
        }
        const int rows = size.ws_row ? size.ws_row : 24;
        show(sample, old, pid, interactive ? (rows > 5 ? rows - 5 : 0) : -1, size.ws_col ? size.ws_col : 80);
        if (fflush(stdout) != 0) { rc = 1; break; }
        old.swap_tasks(sample);
        old.count = sample.count;
        old.idle = sample.idle;
        old.uptime = sample.uptime;
        if (iterations > 0 && --iterations == 0) break;
        if (!wait_frame(interactive, delay)) break;
    }
    if (interactive) (void)tcsetattr(STDIN_FILENO, TCSANOW, &saved);
    return interrupted ? 128 + interrupted : rc;
}
