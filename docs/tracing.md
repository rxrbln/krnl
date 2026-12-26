# Tracing scheduler and service latency

Copyright (C) 2026 René Rebe <rene@exactco.de>

Use a root shell or a process with `kCapSuper`. One capture is shared by the
whole machine. Start with a short workload.
For CPU-wide intervals or task counters, see [PMU tracing](trace-pmu.md).

```sh
trace start
cat /proc/svc
trace stop
trace status
trace dump > /var/tmp/service.ktr
trace clear
```

Use a file on persistent storage and copy it to the host before running

```sh
python3 scripts/trace-report.py service.ktr --limit 20 --chrome service.json
```

The JSON opens in a Chrome trace viewer. CPU tracks show individual events in
kernel order. Task tracks show queue, service, blocked, runnable and IPC
intervals. Durations are in microseconds. Protect both files because they
reveal activity across users.

## Reducing measurement overhead

On x86-64, use `trace start tsc` for a short full capture with lower
timestamp overhead. It records all the same events as `trace start` and uses
the same dump format. It requires the kernel to be using a calibrated TSC.
If unavailable, the command fails before allocating buffers. Use `trace start`
for the regular system clock.

The recorder reads the cycle counter without a serialization fence. The CPU
can move these reads relative to nearby instructions, so very short intervals
are approximate. Sequence numbers give event order. The header stores the
calibrated cycles per second at start. A running capture keeps that rate even
if the system clock later switches away from the TSC. Use the regular clock
for long captures, clock diagnostics and wake or fault triggers.

Use `trace start ipc 1` to follow every local IPC request without recording the
entire scheduler timeline. Use `trace start ipc 64` to select about one request
in 64 on a busy machine. The divisor can be any decimal integer from 1 to 65536.
Stop, dump and clear as for a full capture.

Selection hashes the request ID before reading the timer. Submission, dequeue,
reply and client resumption stay correlated for selected synchronous requests,
including individual members of a batch. Device labels, swap requests, task
exits and markers are retained. A resume record identifies the first switch
back to a client after a selected reply. It cannot establish when a task woke
or whether it migrated. Use full tracing to investigate scheduling, faults,
IRQs or power transitions.

Sampling can miss rare stalls or a link in a dependency chain. Counts, byte
totals and percentiles describe only observed requests. The decoder reports
the divisor from the initial record when present. If the ring overwrites that
record, keep the original command with the dump. Intentional filtering does
not increase the lost-event count.

Full tracing keeps the original event set. A block and its switch share a
timestamp, as do a device label and its dequeue. A direct IPC submission or
reply and the wakeup it causes also share a timestamp. The wake latency
therefore includes the work to make the task runnable. Sequence numbers
still order events within each transition. On systems using an expensive
clock such as virtualized HPET, even full IPC-only tracing can materially
increase latency. Check the boot clock and compare against a trace-off run.

## Reading a report

For a synchronous request, queue time runs from successful publication to
server dequeue. Service time ends when the kernel accepts the reply. It includes
any time the server spends waiting on another service. Resume time ends when
the scheduler next selects the client. For a batch this includes waiting for
the remaining replies. Total is the sum of those three times. An endpoint is a
service table index and can be reused. Opcodes are defined in `include/abi/ring.h`.
A negative status is an error.

A possible dependency means a thread submitted a request while it had one
received request outstanding. A multithreaded server can hand work to another
thread, so the relationship is a hint. Asynchronous writes and notifications
end at dequeue. Timeouts, cancellations, missing endpoints of intervals and
requests cut off by stopping the capture are counted separately. Swap I/O has
its own timing. The legacy remote-core path is outside the local client
submission hooks. A receive without an observed submission is never timed.

## Automatic freezes and markers

From an empty recorder, choose one mode.

| Command | Recording ends when |
| --- | --- |
| `trace start` | You run `trace stop` |
| `trace start tsc` | You run `trace stop` after full capture with the x86-64 cycle counter |
| `trace start ipc 64` | You run `trace stop` after sampling IPC |
| `trace start wake 2000` | A task runs at least 2000 microseconds after a recorded wakeup |
| `trace start fault` | The kernel is about to terminate a user task for an unhandled fault |

You can stop any mode manually. A trigger retains the recent history in the
same per-CPU rings. Check `trace status` for `frozen`, dump and clear as usual.
The tail lives in RAM until clear or reboot. There is no panic or reboot
persistence. Faults intercepted by a debugger do not trigger a freeze.

Use `trace mark 42` during a capture to label a workload phase. A privileged
service can write `mark 42` directly to `/proc/trace` to record its own task ID.
The marker is an unsigned decimal 32-bit number. The wake threshold uses the
same format and must be positive. The report prints markers and trigger times.
For slow wakeups, `delay_us` is the observed delay in microseconds, saturated at
4294967295. For a fatal fault, `cause` is the HAL cause code.

## Device, memory and power events

* IRQ wait spans start when the kernel marks a line pending for a claimant.
  They end when the driver consumes it. Repeated notifications before consumption
  count as coalesced. Hardware arrival and driver completion are outside this span.
* Page fault events describe the first resolution attempt in the user fault
  handler. Resolved, refused, no-page, swap-in and reclaim outcomes are counted
  separately. No virtual addresses are stored.
* `swap_io` spans run from queue publication to accepted reply, including area
  probes. The request ID connects them to the block server's receive event.
* Storage and network labels come from registered service paths at dequeue.
  They cover `/dev/blk*`, `/disk0`, `/dev/net*` and `/dev/ether*`. Lengths are
  IPC message lengths, including control traffic. They cannot measure physical
  disk throughput or bytes on the wire.
* CPU idle spans cover the scheduler's wait for work, including reacquiring
  the kernel lock. Clock events report the beginning and end of a frequency
  rescale request, with the requested MHz at the end. These events do not
  identify a hardware sleep state or confirm the resulting frequency.

## Capture contract

`/proc/trace` accepts the commands above as single writes without the `trace` prefix. Start requires an empty
recorder. Stop freezes the rings until clear releases them. Clear refuses a
running capture. Reads begin with a 32-byte header. Only a frozen capture
has a body. Read to EOF using increasing byte offsets, including after short
reads. Restart reading from zero after changing captures.

The native-endian layout is in `include/abi/trace.h`. Each online CPU gets
4096 records of 32 bytes (128 KiB) on start. Each ring overwrites its oldest
record. The header counts events and overwrites globally. The body contains
`total - lost` records in physical slot order. Use the global sequence to merge
them, including events with identical timer values.
A switch identifies idle with 0xffffffff. Task zero is init.
The decoder breaks correlations across sequence gaps or backwards clock steps. Shorten the
capture when loss is high.

Writers run under the existing kernel lock. They never allocate, format text,
or acquire another lock. Do not call them from an unlocked IRQ or timer path.
The separate PC sampler and PMU counters in `/proc/perf` keep their own state.

Run `python3 scripts/test-trace.py` for decoder tests. The shell self-test takes
an untimed sample after the IPC benchmark and checks submission, dequeue,
reply and resumption across CPU rings. The permissions test checks both open
modes as an unprivileged user.
