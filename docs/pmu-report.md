# One CSV layout for krnl and Linux performance counters

Build the reporting tool on the host with a C++20 compiler.

```sh
mkdir -p build
c++ -std=c++20 -O2 scripts/pmu-report.cc scripts/pmu-report-data.cc -o build/pmu-report
```

Each row describes one user-mode interval. The column order is fixed even when an
event is unavailable. Empty cells mean unavailable, invalid or unmeasured.
Measured zero is numeric. The tool does not change either kernel interface.

## Capture one group

On a Zen 4 Linux machine, ask the tool for the corresponding perf selector.
Use a single scheduled group, the C locale and semicolon-separated output.
Run with the perf permissions needed on that machine.

```sh
events=$(build/pmu-report --events execution)
LC_ALL=C perf stat --no-big-num -x ';' -o vm.log -e "$events" -- ./workload
```

On a Sandy Bridge krnl image with group support, choose an idle logical CPU
and pin the workload there. As root or with kCapSuper, save two complete
snapshots from the same session. Always disable the group when finished.

```sh
echo "pmu on 2 execution" > /proc/perf
cat /proc/perf > before.txt
# Run the workload pinned to CPU 2.
cat /proc/perf > after.txt
echo "pmu off 2" > /proc/perf
```

Back on the host, supply one argument per interval. Repeat either option
for more measurements. Use identical test names for the same workload.

```sh
build/pmu-report --zen4 example execution vm.log \
    --krnl example execution 2 before.txt after.txt > counters.csv
```

Both support `general`, `frontend`, `memory`, `execution`, `branch` and `simd`.
Use `pmu on 2` without a suffix for `general`. Use `llc on 2` and
`llc off 2` for the krnl-only `llc` mode. Zen 4 also has `fp` and
`fma` selectors. The two FLOP events are collected in separate passes. The three fixed metrics are instructions, cycles and
reference cycles. The Zen 4 selectors use at most six events per interval.

## Interpretation

- Linux measures the task. krnl includes user-mode activity from every
  task running on the selected logical CPU. Compare the same input and
  work count. The report does not infer a clock rate from reference cycles.
- Compare shared fields directly only where the underlying events match.
  AMD L2 request misses, Intel L2 line fills and LLC misses have separate
  columns. Retired macro-ops differ from micro-ops. Indirect and return
  mispredictions counted at execution differ from those counted at retirement.
  `zen_div_busy` is separate from Sandy Bridge `divider_cycles`.
- Missing or malformed counter values, unscheduled events, partial perf
  coverage and undefined ratios are blank. Ratios use the same interval's
  raw counts. Duplicate events, conflicting perf runtimes, mismatched
  snapshots and falling krnl counts invalidate the interval. Do not concatenate
  perf runs, restart counters between reads or span a full hardware wrap.
  Exclude failed workloads and check the input logs when a row is empty.

## Sandy Bridge floating-point groups

Capture `pmu on 2 simd`, `pmu on 2 fp32` or `pmu on 2 fp64` and pass the
matching group to `--krnl`. Each adds the following estimate for one pass.

| Group | Estimate | Lane weights in field order |
|---|---|---|
| simd | simd_flops_est | 4, 2, 8, 4 for packed FP32/FP64 at 128 then 256 bits |
| fp32 | fp32_flops_est | 1, 4, 8 for scalar, 128-bit, 256-bit FP32 |
| fp64 | fp64_flops_est | 1, 2, 4 for scalar, 128-bit, 256-bit FP64 |

These estimates assume simple arithmetic such as add or multiply. Sandy
Bridge counts issued computational micro-ops including speculative work and
replays. In a 64 MiB dependent-load test the estimate was over three times
the known arithmetic count. Use these fields to diagnose code generation.
Leave retired-event columns to CPUs that count retired operations. Integer
SIMD and x87 are outside these groups. The precision groups also record
FP assist cycles across precisions, excluded from the arithmetic estimate.

The estimate stays blank when any contributing count is missing. The
`simd` and precision groups overlap. Never add them together or combine
measurements from different passes into a total.

## Sandy Bridge pipeline and memory groups

Use the same group name in `pmu on 2 GROUP` and `--krnl TEST GROUP 2 BEFORE AFTER`.
Each group retains the three fixed counters. New fields follow the existing
columns. A zero count remains zero and an unavailable measurement stays empty.

| Group | Reading the results |
|---|---|
| `alignment` | Split accesses cross cache lines. Forwarding blocks indicate loads waiting on stores. Partial address matches can recur for one load. |
| `recovery` | Compare recovery and decoder-switch penalty cycles with memory-order clears and microcode delivery. Counts and cycles have different units. |
| `transitions` | Look for penalized AVX-256 and legacy SSE transitions in either direction. The FP assist field counts cycles and the AVX store field counts assists. |
| `ports` | Six dispatch counters run together. Their cycles overlap. A CPU with fewer than six programmable counters cannot start this group. |
| `mlp` | `avg_pending_l1d_misses` estimates memory-level parallelism over the entire user interval from accumulated L1 miss duration divided by core cycles. |

The L1 estimate can exceed one because multiple misses can overlap. The
report leaves it empty for missing inputs or zero cycles. The i5-2500K
returned inconsistent off-core occupancy for a strictly dependent load
chain. Keep `offcore_outstanding_raw` separate from this estimate and from
`offcore_demand_reads`, which counts requests sent to the uncore.
