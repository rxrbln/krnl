#!/usr/bin/env python3
# Overlay per-CPU performance counter deltas on a krnl timeline
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

"""Add CPU-wide user-mode PMU intervals to a Chrome trace."""
import argparse
import csv
import json
import runpy
import subprocess
from pathlib import Path


def window(path, timeline):
    with path.open() as f:
        key, _, value = f.readline().strip().partition("=")
    if key != "marker" or not value.isdecimal():
        raise ValueError(f"{path}: missing pmusnap marker")
    marks = [e for e in timeline if e["name"] == "marker" and e["args"]["value"] == int(value)]
    if (len(marks) != 2 or marks[0]["args"]["task"] != marks[1]["args"]["task"]
            or marks[0]["args"]["task"] & 0xffffff != int(value)):
        raise ValueError(f"{path}: expected two matching markers from one task")
    start, end = (e["ts"] for e in marks)
    return (start + end) / 2, (end - start) / 2


def delta(tool, group, cpu, before, after):
    # Delegate group semantics, reset detection and ratios to the CSV reporter.
    result = subprocess.run([tool, "--krnl", "interval", group, str(cpu), before, after],
                            text=True, stdout=subprocess.PIPE, check=True)
    row, = csv.DictReader(result.stdout.splitlines())
    fields = {k: int(v) if v.isdecimal() else float(v) for k, v in row.items()
              if k not in ("test", "platform", "group", "scope") and v}
    required = ("llc_refs", "llc_misses") if group == "llc" else ("instructions", "cycles", "ref_cycles")
    if not all(k in fields for k in required):
        raise ValueError(f"{before} to {after}: invalid or missing {group} counters on CPU {cpu}")
    return fields


TASK_FIELDS = ("instructions", "cycles", "ref_cycles", "llc_refs", "llc_misses",
               "branches", "branch_misses")


def task_intervals(events):
    # Accept the dedicated records as well as older marker-based captures.
    if any(e.get("pid") == 3 and e.get("ph") == "X" for e in events):
        decoder = runpy.run_path(str(Path(__file__).with_name("trace-report.py")))
        return events, decoder["task_totals"](events)
    # A CPU owns at most one slice. A migrating task gets a fresh baseline
    # on the destination. Never subtract readings taken on different CPUs.
    active, totals, result = {}, {}, []
    for e in events:
        if e["name"] != "marker" or not e["args"]["detail"]:
            result.append(e)
            continue
        cpu, now, args = e["tid"], e["ts"], e["args"]
        tid, tag = args["task"], args["detail"]
        if tag == 0x80:
            if cpu in active:
                raise ValueError("overlapping PMU slices")
            active[cpu] = (tid, now, [])
            continue
        if tag == 0x88:
            raise ValueError(f"PMU read failed on CPU {cpu}")
        owner, start, values = active.get(cpu, (None, None, []))
        if tid != owner or tag != 0x81 + len(values):
            raise ValueError("unmatched task counter")
        values.append((args["request"] << 32) | args["value"])
        if len(values) != len(TASK_FIELDS):
            continue
        del active[cpu]
        fields = dict(zip(TASK_FIELDS, values))
        result.append(dict(pid=3, tid=tid, name=f"Task {tid} on CPU {cpu}", ph="X",
                           ts=start, dur=now-start, args=dict(fields, cpu=cpu)))
        sums = totals.setdefault(tid, dict.fromkeys(TASK_FIELDS, 0))
        for k, v in fields.items():
            sums[k] += v
    if not totals or any(values for _, _, values in active.values()):
        raise ValueError("missing or truncated task counters")
    result.append(dict(pid=3, tid=0, ph="M", name="process_name", args={"name": "Task PMU (user mode)"}))
    return result, totals


def decode_timeline(data):
    analyze = runpy.run_path(str(Path(__file__).with_name("trace-report.py")))["analyze"]
    counts, *_, timeline = analyze(data)
    if counts["lost"] or counts["discontinuities"]:
        raise ValueError("trace lost events or has a discontinuity")
    return timeline


def overlay(data, samples, cpu, group, tool):
    timeline = decode_timeline(data)
    if len(samples) < 2:
        raise ValueError("need at least two pmusnap files")
    windows = [window(path, timeline) for path in samples]
    track = dict(pid=2, tid=cpu)
    timeline.append(dict(track, ph="M", name="process_name", args={"name": "PMU (user mode)"}))
    timeline.append(dict(track, ph="M", name="thread_name", args={"name": f"CPU {cpu} / {group}"}))
    for i, (before, after) in enumerate(zip(samples, samples[1:])):
        start, left = windows[i]
        end, right = windows[i + 1]
        if start + left >= end - right:
            raise ValueError("snapshot windows overlap or are out of order")
        fields = delta(tool, group, cpu, before, after)
        timeline.append(dict(track, ph="X", name=f"CPU {cpu} / {group}", ts=start, dur=end-start,
                             args=dict(fields, start_uncertainty_us=left, end_uncertainty_us=right)))
        for key, value in fields.items():
            name = "instructions per cycle" if key == "ipc" else key
            timeline.append(dict(track, ph="C", name=f"CPU {cpu} / {name}", ts=end, args={"value": value}))
    return {"traceEvents": timeline}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("samples", nargs="*", type=Path)
    parser.add_argument("--cpu", type=int)
    parser.add_argument("--tasks", action="store_true", help="decode scheduler PMU slices")
    parser.add_argument("--group", default="general")
    parser.add_argument("--reporter", type=Path, default=Path("build/pmu-report"))
    parser.add_argument("--chrome", required=True, type=Path)
    a = parser.parse_args()
    try:
        if a.chrome.resolve() in {p.resolve() for p in [a.trace, *a.samples]}:
            raise ValueError("output would overwrite an input")
        if a.tasks:
            if a.samples or a.cpu is not None or a.group != "general":
                parser.error("--tasks takes only the trace and --chrome output")
            events, totals = task_intervals(decode_timeline(a.trace.read_bytes()))
            output = {"traceEvents": events}
            for tid, fields in sorted(totals.items()):
                print(f"task={tid}", *(f"{k}={v}" for k, v in fields.items()))
        else:
            if a.cpu is None:
                parser.error("specify --cpu or --tasks")
            output = overlay(a.trace.read_bytes(), a.samples, a.cpu, a.group, a.reporter.resolve())
        a.chrome.write_text(json.dumps(output, allow_nan=False))
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
