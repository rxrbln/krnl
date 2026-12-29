# System clock

Copyright (C) 2026 René Rebe <rene@exactco.de>

`HalOps::timer_now()` is the only clock of the kernel: deadlines, ticks, uptime and `clock_gettime()` come from it. Its rate is
`BootInfo::timer_freq_hz`. `HalOps::clock_source()` names what it reads. The kernel logs that at boot and when it changes:

```
[kern] clock: tsc
```

## x86

The clock counts in ticks of the HPET, but reads the cycle counter (TSC) of the CPU, which takes some ns instead of about 1 µs
for the HPET. An idle period reads the clock several times, so this decides how long a round trip between two
programs takes. The code is `CycleClock` in `hal/common/x86_clock.h`, for both x86 HALs.

The cycle counter is used when

- CPUID says that it runs at one rate in all power states (8000_0007 EDX bit 8), and the CPU has `RDTSCP`,
  On 32-bit x86 neither is needed for Pentium 4 (model 3 and later), Core, Core 2 and the first Atom: Intel's manual gives
  them one rate at all speeds. Their counter may stop below C1, and krnl does not use such states there,
- there are an HPET to measure it with and a local APIC timer,
- the counters of all CPUs are in step: each starting CPU and the boot CPU read theirs in turns, up to 4000 times. Neither may
  be behind the reading of the other before. Differences below the time of one turn cannot be seen, and do not matter.

The rate is measured for 10 ms at boot. After that, each CPU compares its counter with the HPET at its timer interrupt, once a
second at most. The comparison corrects the rate over the whole time since boot, so the clock follows the HPET.

### Back to the HPET

A CPU whose counter is off by more than 1/256 of the time since the last correction plus 100 µs ends the use of the counters, also
when the comparison at its start fails. The time goes on from the last correction at the pace of the HPET, with at most 1/4096 of
the time since then added, so that it is not behind what CPUs have read. It does not go back, and does not follow the wrong counter.

A counter that jumps is noticed within about a second of work of that CPU. Until then its own readings are wrong.

### Guest counters on x86

A host that reports `hpet, cycle counters out of step` can still run guests that use the TSC directly.
At CPU startup, two readings on the secondary CPU bracket one reading on the boot CPU. The shortest round trip
gives the estimate of the offset. The comparison runs for each secondary CPU even after the host falls back to HPET.

On each vCPU entry, SVM and VMX apply the current physical CPU's offset. This keeps the guest on the boot CPU's
timeline across migration. With RDTSCP, vrtl uses the CPU index returned with the counter to apply the same offset
from the vDSO page for emulated reads, clock calibration and timers. No correction is needed on synchronized hosts.

This compensates for a fixed difference measured at startup. It cannot correct different counter rates or a later
jump. If a guest stalls only when allowed to migrate, compare the raw counters across host CPUs, then check that
guest RDTSC and reads of IA32_TSC progress together across a forced migration.

### Boot options

- `notsc`: HPET only
- `tsc`: use the counter although CPUID does not say it is steady, for hypervisors that hide the bit

### Limits

- An HPET that stops in deep idle states, as on some Intel chips, looks like wrong cycle counters and is then used as the clock.
- Without an HPET nothing changes: x86_64 uses the cycle counter unchecked, 32-bit x86 the PIT.

## Tests

`scripts/test-clock.cc` runs on the host: rates from 150 MHz to 9 GHz over an hour, jumps forward and back, CPUs out of step or
missing, disturbed readings, and threads that compare each other's readings during corrections and the change to the HPET.

## Measurements

Zen 2 with 32 CPUs (the DG1 machine), one boot, all counters in step, 15 runs of `bench_ipc`, before that 12 runs with the HPET:

| Clock | `pipe_pingpong` | `ipc_tmpfs_note` |
| --- | --- | --- |
| HPET | 5.4 to 5.7 µs | 6.4 to 7.9 µs |
| TSC | 2.0 to 2.9 µs | 3.3 to 3.8 µs |

`bench_timer` there: sleeps of 10 ms end 4 to 7 µs after their time, none early.

KVM guest with 4 CPUs on a busy host, `bench_ipc`, medians of 12 runs, two boots each:

| Clock | `pipe_pingpong` | `ipc_tmpfs_note` |
| --- | --- | --- |
| HPET | 15 and 47 µs | 87 and 103 µs |
| TSC | 6.5 and 24 µs | 11 and 27 µs |

Over 243 s the guest clock was within 0.2 ppm of the host, with a reading uncertainty of about 25 ppm.

On the DG1 machine (32 CPUs) the clock ran 18.3 ppm slow against another computer over 63 minutes, with a reading
uncertainty of 1.3 ppm, and did not fall back to the HPET. It is as exact as the HPET that its rate comes from.

## User-readable counter and /dev/time

The RISC-V HALs set `scounteren.TM`, so user mode can execute `rdtime` directly (the raw
`timer_now()` counter, 10 MHz on QEMU `virt`, 4 MHz on VisionFive 2). `/dev/time` reports
`uptime_ms= ticks= us= freq_hz= now=`, where `freq_hz` is `BootInfo::timer_freq_hz` and
`now` is a raw `timer_now()` sample. `kSleepAbs` takes an absolute `timer_now()` deadline
in `aux[0]`; `user/bench/bench_rt.cc` uses it for periodic jitter measurement.
