# Scheduling

One scheduler, `schedule_next()` in `kern/main.cc`, picks the next task for the CPU
that calls it. It runs with `g_kern_lock` held.

## Order

1. **Services that have finished waiting**, for example a driver with an interrupt.
2. **IPC handoff:** the service a request went to, or the client a reply went to.
3. **Services with queued requests.**
4. **Ready tasks** by nice value (`pick_ready()`). Within the same value: programs
   that have finished waiting, then the task that was interrupted, then round robin
   with a preference for tasks that last ran on this CPU.

`g_woken` holds the tasks that have finished waiting. A task leaves it as soon as it
runs, so this is a head start and not a higher priority.

## Time slices

A slice is 2 ticks of 10 ms, 4 with a negative nice value and 1 with a positive one.
A task with a head start, and the target of a handoff, use what is left of the slice
of the task before them. Once it is used up, only round robin counts, so tasks that
keep waking each other cannot lock out busy ones.

A task that is interrupted keeps the rest of its slice and goes on with it; waiting
ends a slice. Round robin continues after the task it chose last
(`PerCpu::robin_idx`), not after the service that ran in between. Both matter: with a
new slice after every interruption, and a round robin that starts at the service
again, a busy program kept the ones behind it from running for up to 20 seconds.

`tasktest` checks that busy programs get equal shares beside one that wakes up with
every tick, and that two programs answer each other quickly beside busy ones.

## Waking idle CPUs

A task that becomes ready goes to an idle CPU if there is one (`pick_idle_cpu()`).
The CPU is chosen when the kernel lock is released: the task may be running by then.

A program that answers or asks another one mostly waits next. Waking an idle CPU for
the other one is useless then, and can start a state in which both wake each other on
different CPUs with every message, at ten times the cost. So each task counts whether
it waits soon after it has made another one ready (`Task::hands_over`). After two
such waits its CPU keeps the next task for itself (`PerCpu::held`). No other CPU takes
it meanwhile (`Task::held_by`): each move would bring both to a CPU that is still slow.

The timer limits this guess: if the task still runs after 250 to 500 us, an idle CPU
gets the held one. The task then has to wait 2 times before the next guess, and twice
as often after each further wrong one, up to 128. Tasks that hand work to others and
go on computing therefore lose next to nothing.

The medians of `bench_ipc` in a KVM guest with 4 CPUs, 5 boots with 10 runs each:
`pipe_pingpong` between 4.2 and 51 ms before, between 3.8 and 5.5 ms with it.

## Interrupts

`on_irq()` marks the claims of the line as pending and wakes the drivers that wait
for it. An idle CPU takes the driver if there is one. Otherwise the driver replaces
the running program at once. A running service finishes what it is doing first. Once
a timer tick has passed since it last waited (`Task::computes`) it makes way like a
program: `i2c-srv` waits actively for its bus and kept USB waiting for 20 ms at a
time, long enough to lose input reports.

A shared line stays masked until every driver the interrupt has woken has taken
notice of it, for two ticks at most. If the first one opened it, the device of the
next would raise it again and again before that driver gets to run.

MSI and MSI-X bypass the interrupt controller's mask, so the kernel masks them at the
function: with the MSI mask bit, the MSI-X vector control bit, or by clearing MSI
Enable when the function has no mask bits. An MSI source stays masked from the boot
until a driver claims it, and again once its last claimant is gone. 32 interrupts
within one tick while every claimant still has one pending hold the source like a
shared line: masked, and opened again by its drivers or after two ticks. Without mask
bits the interrupts in between are lost, so reopening wakes the claimants once. If the
drivers still have not looked when the grace period ends, the kernel logs once
`[kern] irq 272 (00:05.0): MSI fires without its driver looking, now opened every 20 ms only`.
A driver that services its device resets the count, and slower sources, such as
vblank with a polling driver, are never limited.

The HAL has to acknowledge the interrupt **before** it calls `on_irq()`, because the
call may return in another task, and has to load the frame of the current task
afterwards.

## Why not a nice value

Nice values are strict: a ready task with a lower value always goes first. Several
services call `kYield` in a loop while they wait for another process, and with a
permanently higher priority they would keep that process from running on one CPU.

Programs that poll with `kYield` gain nothing from the rules above: to the scheduler
they are busy. They have to block to be woken.

## Real-time class

An explicit RT class sits above the nice levels when enabled (`RT=1` or `RT_CLASS=1`).
`kSetSched` (opcode 62) sets a task's FIFO priority 1..8 (8 highest, 0 returns to nice
scheduling); setting needs uid 0 or `kCapSuper`. In an RT build the scheduler has 8 RT levels
(`g_ready[0..7]`, priority 8..1) followed by the 40 nice levels (`g_ready[8..47]`); with the
default `RT_CLASS=0` build the 8 RT levels are omitted and `kSetSched` reports priority 0 and
refuses non-zero priorities with `kErrNotImpl`. RT tasks keep a 255-tick slice that no tick decrements, so they
run until they block, yield or a higher RT priority wakes; only then equal priorities get
their turn. When any RT
task is ready on a CPU, the woken-service, IPC-handoff and service-queue shortcuts are
skipped on that CPU, so a ready RT task is never bypassed. An RT task is never preempted by
a server heuristic. A higher-priority RT task woken on a busy allowed CPU sets
`need_resched` and sends an IPI; `on_timer_tick` and `on_irq` compare the effective priority
(`outranks()`: any RT over nice, higher RT value, then nice). There is no priority
inheritance yet: an RT task should not block on low-priority servers in its control loop.
There is no limit on their CPU time either: an RT task that never waits keeps its CPU for
good, and with one CPU that stops everything else, the shell and the drivers included. On
machines with more CPUs pin such tasks away from CPU 0, which takes the device interrupts.

`kSleepAbs` (opcode 63) blocks until `timer_now() >= aux[0]`, an absolute deadline in timer
counter ticks, using the same two-phase repeat behaviour as `kSleep` (returns `kErrAgain`
while waiting; repeat the same SQE until 0). `user/bench/bench_rt.cc` pins itself to CPU 1,
sets RT priority 8, and measures the lateness of a 1 kHz absolute-deadline loop with
`rdtime`, reporting min/avg/p50/p99/max in ticks. Before that it checks that two equal RT
tasks on one CPU run one after the other while another CPU wakes tasks there. It is built
for riscv64 only, the one architecture where programs read the counter of `kSleepAbs`.
`latency-histogram` is the long-running companion (also riscv64 only): it measures base
(25 µs) and servo (1 ms) threads with configurable periods, bins and CPUs, keeps a
LinuxCNC-style latency histogram, and plots the maximum latency per interval as a 2D
history graph so spikes that happen minutes apart are obvious. Pass `--gui` to show the
live dashboard full screen on the framebuffer (direct boot framebuffer mapping, PSF font
from `/boot`, optional `/dev/kbd` for `q`/ESC), or `--once` for a static text report.
The histogram is centered on zero with negative bins on the left and positive bins on the right.
A single-CPU RT task reserves its CPU from nice scheduling while it is active, so servers and
background work stay off that core while the RT task sleeps. Timer deadlines of pinned RT
tasks are also tracked per CPU, so a pinned RT task on another core is woken by that core's
own timer instead of the global earliest-deadline CPU and an IPI.

### Build switches

The kernel Makefile exposes each part as a separate build argument. Real-time
scheduling is disabled by default (`RT=0`); `RT` supplies the default for the other
three, so `RT=1` enables everything and each switch can override it independently.
`RT_RESERVE` is inactive without `RT_CLASS`, and `RT_LOCAL_TIMER` only tracks pinned RT
tasks, so it has no effect without `RT_CLASS`:

- `RT_CLASS=0` (default with `RT=0`) removes the RT FIFO priority class; `kSetSched`
  reports RT priority 0 and refuses non-zero priorities with `kErrNotImpl`, while nice
  scheduling and `kSleepAbs` remain available.
- `RT_RESERVE=0` disables CPU reservation for pinned single-CPU RT tasks, so nice tasks
  may be scheduled on their core while they sleep.
- `RT_LOCAL_TIMER=0` disables per-CPU next-deadline tracking for pinned RT tasks and
  restores the shared earliest-deadline alarm only.
- `RT=0` (default) disables all three (`RT_CLASS=0 RT_RESERVE=0 RT_LOCAL_TIMER=0`).
- `RT=1` enables all three (`RT_CLASS=1 RT_RESERVE=1 RT_LOCAL_TIMER=1`).

For example the default `make ARCH=riscv64 PLATFORM=visionfive2` builds a non-RT
kernel, `make ARCH=riscv64 PLATFORM=visionfive2 RT=1` builds the full RT kernel,
`RT_RESERVE=0` keeps RT scheduling but not the CPU reservation tweak, and
`RT_LOCAL_TIMER=0` keeps RT scheduling and reservation but uses the shared alarm only.
`bench_rt` and `latency-histogram` are still built for a non-RT kernel: `bench_rt` fails
with `kErrNotImpl`, while `latency-histogram --no-rt` measures without RT scheduling.
Each combination has its own objects (`build/riscv64/kern+RT`), so changing back compiles nothing
again, and `krnl.elf` is always the kernel of the last `make`. The first line of the boot messages
names the switches that differ from the defaults: `krnl booting on ... 0.16+RT` for `RT=1`,
`+RT_CLASS` for `RT_CLASS=1` alone. The switches work on all architectures.
