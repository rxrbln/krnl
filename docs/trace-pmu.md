# CPU performance counters on a kernel trace

Copyright (C) 2026 René Rebe <rene@exactco.de>

Use this to compare phases of a workload on a selected logical CPU. The guest
needs grouped PMU support, the system trace recorder and the x86 image tools.
The host needs the matching trace decoder and PMU reporter.

## Record on krnl

In a privileged shell, choose an available CPU with programmable counters.
Here CPU 2 uses the general group. Pin the workload to that CPU and keep
unrelated work off it where possible. Use new paths on writable storage.

```sh
echo "pmu on 2" > /proc/perf
trace start
pmusnap > /var/tmp/before
# Run the workload here.
pmusnap > /var/tmp/after
trace stop
echo "pmu off 2" > /proc/perf
trace status
trace dump > /var/tmp/run.ktr
```

Stop both facilities even if a command fails. Copy all three files to the
host, then use `trace clear`. Protect these files as system-wide diagnostics.
If events were overwritten, shorten the run or try `trace start ipc 64` for
a sampled view. IPC sampling filters trace events only. The counters still
cover the full interval.

Each invocation of `pmusnap` writes its process ID as a marker on either
side of one read of /proc/perf. It saves the ID and counter lines to stdout
after the second marker. The read must fit in 64 KiB. Avoid reusing marker
IDs. Always take all snapshots in one uninterrupted PMU session and keep
them with their own trace. Reboots can reuse process IDs and a restarted
counter can catch up with its previous value. Neither is reliably detectable.

## Export on the host

From the combined source tree, run

```sh
mkdir -p build
c++ -std=c++20 -O2 scripts/pmu-report.cc scripts/pmu-report-data.cc -o build/pmu-report
python3 scripts/trace-pmu.py run.ktr before after --cpu 2 --chrome run.json
```

Open run.json in Perfetto. Under **PMU (user mode)** select the CPU interval
to inspect deltas, ratios and the timing uncertainty at each end. Each
counter track has one value at the end of each interval. Values describe
the preceding interval, not an instantaneous rate. IPC in the PMU interval
means instructions per cycle. The other kernel tracks retain their usual
interprocess communication events.

For multiple phases add more snapshots in chronological order, e.g.
`run.ktr before middle after`. Adjacent pairs produce separate intervals.
For a different group use the same name in both commands, e.g.
`pmu on 2 memory` and `--group memory`. For LLC-only monitoring use
`llc on 2`, `llc off 2` and `--group llc`.

## Interpretation

The read time is estimated at the midpoint between markers. Half the marker
separation is shown as uncertainty on each boundary. Use the regular clock
for these bounds. Unfenced TSC timestamps are approximate. The interval
includes the cost of running the helpers and writing the first snapshot.
Prefer intervals long compared with the marker gaps and helper overhead.

Counts include all user-mode work on the selected CPU. A migrating task can
leave that CPU, and a service can run elsewhere. An overlapping IPC request
alone does not identify which task incurred a cache miss. No counter reads
are needed at switches in snapshot mode. The scheduler reads counters only in the opt-in task mode below.

Lost records, clock or sequence discontinuities, ambiguous markers, reversed
windows and missing fixed counters abort the export. The reporter omits
unavailable fields and ratios with zero denominators. Run
`python3 scripts/test-trace-pmu.py` after building the reporter.

## Attribute counters to scheduled tasks

For user-mode counters by task, let the recorder manage the general PMU
group. In a privileged shell, select every logical CPU the workload can
run on. This example follows tasks across CPUs 2 and 3 on x86-64.

```sh
trace start tsc pmu 2,3
# Run the workload here.
trace stop
trace status
trace dump > /var/tmp/tasks.ktr
trace clear
```

Use `trace start pmu 2` for the regular clock on one CPU. To reduce
unrelated IPC traffic, try `trace start ipc 64 pmu 2,3`. IPC sampling
does not sample task switches. The same suffix works with triggers, e.g.
`trace start wake 100 pmu 2` or `trace start fault pmu 2`.

Check that start succeeded. The list has decimal CPU numbers separated
by commas without spaces. A duplicate, offline CPU, busy group or
unsupported PMU aborts the start and rolls back groups already acquired.
An existing independent collection stays active. While the trace owns
a CPU's group, writes to reconfigure it through `/proc/perf` fail.
Stop or a trigger freeze releases the groups automatically. If a CPU
times out, retry stop or clear once it responds. Clear requires a
stopped recorder and discards the capture. No separate pmusnap or
manual PMU shutdown is needed for task mode.

Copy the frozen dump to the host and run

```sh
python3 scripts/trace-report.py tasks.ktr --chrome tasks.json
```

The reporter prints totals per kernel task ID. In Perfetto, select a
slice under **Task PMU (user mode)** to see its CPU, retired instructions,
core and reference cycles, LLC references and misses, branches and branch
mispredictions. The older marker-based experimental format can still be
read with `python3 scripts/trace-pmu.py tasks.ktr --tasks --chrome tasks.json`.

A task is a schedulable thread. Work by a server belongs to the server.
Only complete slices between switches on monitored CPUs contribute.
Start before launching the task and stop after it exits. A task already
running at start needs to switch out and back in first. Times include
kernel work between switches. The counters measure user execution only.
The kernel subtracts readings on the same CPU modulo each counter's
width. A full wrap within a slice cannot be recovered. The host sums
completed deltas across CPUs.

## Cost and failure modes

Task mode reads seven local counters in one call and shares a timestamp
with the scheduler trace. The last switch-out reading remains valid
through idle because the group excludes kernel execution. A fresh
session always takes an initial reading. On x86-64 the kernel uses
RDPMC without enabling user-mode access. If a read faults, it retries the entire group
with the regular PMU reader and keeps that path for the rest of the
session on that CPU. A failed retry emits PmuError and disables further
sampling there. The reporter rejects failed reads, incomplete groups
and task captures with loss or clock discontinuities. Shorten the run
if status reports lost records.

A complete slice normally adds three 32-byte KTR v1 records, all stamped
at switch-out. PmuSlice carries task, duration in ticks and instructions.
PmuCycles carries cycles, reference cycles and LLC references. PmuBranches
carries LLC misses, branches and branch misses. If duration or a delta
exceeds 32 bits, eight PmuWide records carry duration followed by the
seven counters in the same order. Each stores the task, a 64-bit value
split across request and value, and an index from 0 to 7 in detail.
Ordinary markers retain their own event type.

The scheduler retains its existing tracing check. With tracing disabled,
it does no PMU work. A normal trace checks for a task capture but does
not read hardware counters. Only a task capture allocates accounting
state. A delayed stop retains it until cleanup succeeds.

On an i5-2500K, 100 pipe exchanges (200 switches) added a median
105.6 ns per switch over full TSC tracing, down from 124.9 ns with
separate RDPMC calls and the same compact encoding. In separate
80-operation tests, adding task counters to full TSC tracing cost
about 7.5% for pipe exchanges, 8.8% for tmpfs reads and 6.6% for
/proc/svc reads. The compute loop changed by less than 0.01%.
These measurements preceded moving the accounting state out of PerCpu.
Recheck the cost on the target workload with identical CPU affinity,
clock and trace mode, adding only the PMU suffix.

The host tests in `scripts/test.sh` cover startup rollback, delayed CPU
responses, read fallback, counter wrap, idle transitions, snapshot overlays and both task
record widths across ring boundaries. For a guest smoke test, repeat the example twice, then
try a duplicate CPU list and confirm the next valid start succeeds.
