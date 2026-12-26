#!/usr/bin/env python3
# Analyze kernel trace captures and export Chrome timelines
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

"""Decode a frozen krnl trace. Times in microseconds."""
import argparse
import json
import struct
from collections import Counter, defaultdict, namedtuple
from pathlib import Path

Record = namedtuple("Record", "ticks seq tid req value cpu event detail")
EVENT = ("invalid switch block wake submit receive reply timeout cancel async exit batch "
         "irq_pending irq_consume page_fault fatal_fault swap_submit swap_complete "
         "storage network idle_enter idle_leave clock_begin clock_end marker slow_wake fault_freeze ipc_sample resume "
         "pmu_slice pmu_cycles pmu_branches pmu_wide pmu_error").split()
FAULT = "resolved refused no_page swap_in reclaim".split()
WAIT = "other pipe space task child futex service debug position swap vcpu reply irq sleep".split()


def decode(data):
    if len(data) < 32:
        raise ValueError("short header")
    endian = ">" if data[:4] == b"KTR\x01" else "<"
    magic, state, hz, total, lost = struct.unpack_from(endian + "IIQQQ", data)
    if magic != 0x4b545201 or state != 2 or not hz:
        raise ValueError("expected a frozen KTR v1 snapshot")
    if len(data) != 32 * (1 + total - lost) or lost > total:
        raise ValueError("incorrect snapshot length")
    rows = sorted((Record(*r) for r in struct.iter_unpack(endian + "QQIIIHBB", data[32:])),
                  key=lambda r: r.seq)
    prev = 0
    for r in rows:
        if not prev < r.seq <= total or not 0 < r.event < len(EVENT):
            raise ValueError("invalid sequence or event")
        prev = r.seq
    return hz, lost, rows


PMU_FIELDS = ("instructions", "cycles", "ref_cycles", "llc_refs", "llc_misses",
              "branches", "branch_misses")


def pmu_slice(rows, i):
    first = rows[i]
    if EVENT[first.event] == "pmu_error":
        raise ValueError(f"PMU read failed on CPU {first.cpu}")
    wide = EVENT[first.event] == "pmu_wide"
    kinds = ("pmu_wide",) * 8 if wide else ("pmu_slice", "pmu_cycles", "pmu_branches")
    group = rows[i:i+len(kinds)]
    if len(group) != len(kinds):
        raise ValueError("truncated task counters")
    for j, (row, kind) in enumerate(zip(group, kinds)):
        if (row.seq != first.seq + j or row.cpu != first.cpu or row.ticks != first.ticks
                or EVENT[row.event] != kind or row.detail != (j if wide else 0)
                or (wide and row.tid != first.tid)):
            raise ValueError("invalid task counter group")
    if wide:
        duration, *values = [(r.req << 32) | r.value for r in group]
    else:
        _, a, b = group
        duration = first.req
        values = [first.value, a.tid, a.req, a.value, b.tid, b.req, b.value]
    if duration > first.ticks:
        raise ValueError("invalid task duration")
    return len(group), duration, dict(zip(PMU_FIELDS, values))


def task_totals(timeline):
    totals = defaultdict(Counter)
    for event in timeline:
        if event["pid"] == 3 and event["ph"] == "X":
            totals[event["tid"]].update({k: event["args"][k] for k in PMU_FIELDS})
    return totals


def analyze(data):
    hz, lost, rows = decode(data)
    origin = rows[0].ticks if rows else 0
    pending, blocked, ready, last_cpu = {}, {}, {}, {}
    irqs, idle, swaps, services = {}, {}, {}, {}
    awaiting = defaultdict(list)
    done, timeline, wake, chains = [], [], [], []
    waits, counts = Counter(), Counter()
    prev = last = 0

    def span(name, tid, start, end, **args):
        timeline.append(dict(name=name, ph="X", pid=1, tid=tid, ts=start, dur=end-start, args=args))

    skip = 0
    for i, r in enumerate(rows):
        now = (r.ticks - origin) * 1e6 / hz
        if r.seq != prev + 1 or (prev and now < last):
            counts["discontinuities"] += 1
            counts["incomplete"] += len(pending) + sum(map(len, awaiting.values()))
            for table in pending, awaiting, ready, blocked, last_cpu, irqs, idle, swaps, services:
                table.clear()
        prev, last = r.seq, now
        tid, req, event = r.tid, r.req, EVENT[r.event]
        if i < skip:
            continue
        if event.startswith("pmu_"):
            length, duration, fields = pmu_slice(rows, i)
            skip = i + length
            if not counts["pmu_slices"]:
                timeline.append(dict(pid=3, tid=0, ph="M", name="process_name",
                                     args={"name": "Task PMU (user mode)"}))
            counts["pmu_slices"] += 1
            timeline.append(dict(pid=3, tid=tid, name=f"Task {tid} on CPU {r.cpu}", ph="X",
                                 ts=(r.ticks-duration-origin)*1e6/hz, dur=duration*1e6/hz,
                                 args=dict(fields, cpu=r.cpu)))
            continue
        timeline.append(dict(name=event, ph="i", s="t", pid=0, tid=r.cpu, ts=now,
                             args=dict(task=tid, request=req, value=r.value, detail=r.detail)))
        if event == "ipc_sample":
            counts["ipc_sample_divisor"] = r.value
        elif event in ("irq_pending", "irq_consume"):
            key = tid, r.value
            if event == "irq_pending":
                counts["irq_pending"] += 1
                if r.detail:
                    counts["irq_coalesced"] += 1
                else:
                    irqs[key] = now
            elif key in irqs:
                start = irqs.pop(key)
                span("irq_wait", tid, start, now, irq=r.value)
                counts["irq_pairs"] += 1
                counts["irq_max_us"] = max(counts["irq_max_us"], round(now-start, 3))
            else:
                counts["irq_unmatched"] += 1
        elif event == "idle_enter":
            idle[r.cpu] = now
        elif event == "idle_leave":
            if r.cpu in idle:
                start = idle.pop(r.cpu)
                timeline.append(dict(name="idle", ph="X", pid=0, tid=r.cpu, ts=start, dur=now-start))
                counts["idle_periods"] += 1
        elif event in ("page_fault", "fatal_fault"):
            outcome = FAULT[r.detail] if r.detail < len(FAULT) else "unknown"
            counts[event + "_" + outcome] += 1
            timeline[-1]["args"]["outcome"] = outcome
        elif event in ("marker", "slow_wake", "fault_freeze", "clock_begin", "clock_end"):
            counts[event] += 1
        elif event in ("storage", "network"):
            counts[event + "_requests"] += 1
            counts[event + "_requested_bytes"] += r.value
            services[req] = event
        elif event == "swap_submit":
            swaps[req] = now, r.detail
        elif event == "swap_complete":
            if req in swaps:
                start, op = swaps.pop(req)
                status = r.value if r.value < 2**31 else r.value - 2**32
                span("swap_io", tid, start, now, request=req, op=op, status=status)
                counts["swap_complete"] += 1
            else:
                counts["swap_unmatched"] += 1
        elif event == "block":
            blocked[tid] = now, WAIT[r.detail] if r.detail < len(WAIT) else "unknown"
        elif event == "wake":
            ready[tid] = now
            if tid in blocked:
                start, reason = blocked.pop(tid)
                waits[tid, reason] += now - start
                span(reason, tid, start, now)
        elif event in ("switch", "resume") and tid != 0xffffffff:
            # Sparse client resumes cannot establish migrations or run-queue delay.
            if event == "resume":
                counts["ipc_resumes"] += 1
            else:
                if tid in last_cpu and last_cpu[tid] != r.cpu:
                    counts["migrations"] += 1
                    timeline[-1]["args"]["from_cpu"] = last_cpu[tid]
                last_cpu[tid] = r.cpu
                if tid in ready:
                    start = ready.pop(tid)
                    wake.append((now - start, tid))
                    span("runnable", tid, start, now)
            for p in awaiting.pop(tid, []):
                p.update(resume_us=now-p["reply"], total_us=now-p["start"])
                done.append(p)
                span("ipc", tid, p["start"], now, request=p["request"], endpoint=p["endpoint"])
        elif event in ("submit", "batch", "async"):
            if req in pending:
                counts["incomplete"] += 1
            # A server may multiplex requests. Only infer a possible parent
            # when exactly one received request is outstanding on this thread.
            parents = [p for p in pending.values() if p.get("server") == tid]
            if event != "async" and len(parents) == 1:
                chains.append((parents[0]["request"], req))
            pending[req] = dict(client=tid, request=req, endpoint=r.value, op=r.detail, start=now, kind=event)
        elif event == "receive":
            domain = services.pop(req, "ipc")
            if req in swaps:
                continue
            p = pending.get(req)
            if not p or (p["endpoint"], p["op"]) != (r.value, r.detail):
                counts["unmatched_receive"] += 1
            elif p["kind"] == "async":
                pending.pop(req)
                counts["async"] += 1
            else:
                p.update(server=tid, domain=domain, received=now, queue_us=now-p["start"])
                span("queue", p["client"], p["start"], now, request=req)
        elif event in ("reply", "timeout", "cancel"):
            p = pending.pop(req, None)
            if not p or p["client"] != tid:
                counts["unmatched_completion"] += 1
            elif event != "reply":
                counts[event] += 1
            elif "received" not in p:
                counts["incomplete"] += 1
            else:
                status = r.value if r.value < 2**31 else r.value - 2**32
                p.update(reply=now, service_us=now-p["received"], status=status)
                awaiting[tid].append(p)
                span("service", p["server"], p["received"], now, request=req, domain=p["domain"])
        elif event == "exit":
            for key in [k for k in irqs if k[0] == tid]:
                del irqs[key]
            for table in ready, blocked, last_cpu:
                table.pop(tid, None)
            counts["incomplete"] += len(awaiting.pop(tid, []))
            # Fire-and-forget messages can outlive the sender. Only their
            # request ID and endpoint are needed to recognize the dequeue.
            for key in [k for k, p in pending.items()
                        if p["kind"] != "async" and tid in (p["client"], p.get("server"))]:
                del pending[key]
                counts["incomplete"] += 1
    counts["incomplete"] += len(pending) + sum(map(len, awaiting.values()))
    counts.update(open_irqs=len(irqs), open_swap=len(swaps))
    counts.update(events=len(rows), lost=lost, complete=len(done), open_blocks=len(blocked), open_wakes=len(ready))
    if counts["pmu_slices"] and (lost or counts["discontinuities"]):
        raise ValueError("incomplete task PMU trace")
    return counts, done, waits, wake, chains, timeline


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("--chrome", type=Path)
    parser.add_argument("--limit", type=int, default=20)
    args = parser.parse_args()
    try:
        counts, done, waits, wake, chains, timeline = analyze(args.snapshot.read_bytes())
        if args.chrome:
            args.chrome.write_text(json.dumps({"traceEvents": timeline}))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    if counts.get("ipc_resumes") and not counts.get("ipc_sample_divisor"):
        print("IPC capture with unknown sampling rate (initial record overwritten)")
    print(" ".join(f"{k}={v}" for k, v in sorted(counts.items())))
    for tid, fields in sorted(task_totals(timeline).items()):
        print(f"task={tid}", *(f"{k}={v}" for k, v in fields.items()))
    for e in timeline:
        if e["name"] in ("marker", "slow_wake", "fault_freeze", "clock_end"):
            a = e["args"]
            field = {"marker": "id", "slow_wake": "delay_us", "fault_freeze": "cause", "clock_end": "requested_mhz"}
            extra = ""
            if e["name"] == "slow_wake":
                extra = f' threshold_us={a["request"]}'
            elif e["name"] == "clock_end":
                extra = f' nominal_mhz={a["request"]}'
            print(f'{e["name"]} at_us={e["ts"]:.3f} task={a["task"]} {field[e["name"]]}={a["value"]}{extra}')
    groups = defaultdict(list)
    for p in done:
        groups[p["endpoint"], p["op"]].append(p["total_us"])
    print("IPC by endpoint and opcode (us)")
    for (endpoint, op), times in sorted(groups.items(), key=lambda pair: -max(pair[1]))[:args.limit]:
        times.sort()
        print(f"endpoint={endpoint} op={op} n={len(times)} median={times[(len(times)-1)//2]:.3f} "
              f"p95={times[(95*len(times)-1)//100]:.3f} max={times[-1]:.3f}")
    print("slowest IPC (us)")
    for p in sorted(done, key=lambda p: -p["total_us"])[:args.limit]:
        print("req={request} {kind} domain={domain} client={client} server={server} endpoint={endpoint} op={op} "
              "status={status} queue={queue_us:.3f} service={service_us:.3f} "
              "resume={resume_us:.3f} total={total_us:.3f}".format(**p))
    for (tid, reason), us in waits.most_common(args.limit):
        print(f"task={tid} blocked={reason} us={us:.3f}")
    for us, tid in sorted(wake, reverse=True)[:args.limit]:
        print(f"task={tid} wake_to_run_us={us:.3f}")
    for parent, child in chains[:args.limit]:
        print(f"possible dependency req={parent} -> req={child}")


if __name__ == "__main__":
    main()
