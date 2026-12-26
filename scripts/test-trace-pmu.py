#!/usr/bin/env python3
# Check PMU intervals against the trace decoder and counter reporter
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

import os
import runpy
import struct
import tempfile
import unittest
from pathlib import Path

report = runpy.run_path(str(Path(__file__).with_name("trace-pmu.py")))
overlay = report["overlay"]


def capture(ids, lost=0):
    header = struct.pack("<IIQQQ", 0x4b545201, 2, 1000000, len(ids)+lost, lost)
    return header + b"".join(struct.pack("<QQIIIHBB", i*10, i, tid, 0, tid, 1, 24, 0)
                             for i, tid in enumerate(ids, 1))


class OverlayTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.files = [Path(tmp.name) / str(i) for i in (1, 2, 3)]
        for i, file in enumerate(self.files, 1):
            file.write_text(f"marker={i}\npmu cpu=0 refs=0 misses=0 instructions={i*20} "
                            f"cycles={i*10} ref_cycles={i*8} branches=1 branch_misses=0\n"
                            f"llc cpu=2 refs={i*5} misses={i}\n")

    def events(self, ids=(1, 1, 2, 2, 3, 3), cpu=0, group="general", lost=0):
        return overlay(capture(ids, lost), self.files, cpu, group, Path(os.getenv("PMU_REPORT", "build/pmu-report")))["traceEvents"]

    def test_multiple(self):
        events = self.events()
        self.assertEqual(sum(e["name"] == "marker" for e in events), 6)
        spans = [e for e in events if e["ph"] == "X"]
        self.assertEqual([(e["ts"], e["dur"]) for e in spans], [(5, 20), (25, 20)])
        self.assertEqual(spans[0]["args"]["start_uncertainty_us"], 5)
        self.assertEqual(spans[0]["args"]["ipc"], 2)
        self.assertEqual(spans[0]["args"]["branch_misses"], 0)
        self.assertNotIn("llc_miss_pct", spans[0]["args"])
        self.assertEqual([e["args"]["value"] for e in events if e["name"] == "CPU 0 / cycles"], [10, 10])

    def test_llc(self):
        span = next(e for e in self.events(cpu=2, group="llc") if e["ph"] == "X")
        self.assertEqual(span["args"]["llc_miss_pct"], 20)
        self.assertNotIn("cycles", span["args"])

    def test_bad_markers(self):
        for ids in [(1, 2, 2, 3, 3), (1, 1, 1, 2, 2, 3, 3), (2, 2, 1, 1, 3, 3), (1, 2, 1, 2, 3, 3)]:
            with self.assertRaises(ValueError):
                self.events(ids)

    def test_loss(self):
        with self.assertRaises(ValueError):
            self.events(lost=1)

    def test_reset(self):
        f = self.files[1]
        f.write_text(f.read_text().replace("cycles=20", "cycles=1"))
        with self.assertRaises(ValueError):
            self.events()

    def test_wrong_group_or_cpu(self):
        with self.assertRaises(ValueError):
            self.events(group="memory")
        with self.assertRaises(ValueError):
            self.events(cpu=1)


decoder = runpy.run_path(str(Path(__file__).with_name("trace-report.py")))


class SliceTest(unittest.TestCase):
    compact = [(7, 10, 11, 0, 29, 0), (12, 13, 14, 0, 30, 0), (15, 16, 17, 0, 31, 0)]
    wide = [(7, v >> 32, v & 0xffffffff, 1, 32, i)
            for i, v in enumerate((10, 2**36, 12, 13, 14, 15, 16, 17))]

    def decode(self, rows, lost=0):
        data = struct.pack("<IIQQQ", 0x4b545201, 2, 1000000, len(rows)+lost, lost)
        data += b"".join(struct.pack("<QQIIIHBB", 20+10*row[3], i, *row)
                         for i, row in enumerate(rows, 1+lost))
        return decoder["analyze"](data)[-1]

    def test_encoding(self):
        events = self.decode([(7, 0, 42, 0, 24, 0)] + self.compact + self.wide)
        self.assertEqual([e["name"] for e in events if e["ph"] == "i"], ["marker"])
        self.assertEqual([(e["args"]["cpu"], e["dur"]) for e in events if e["ph"] == "X"],
                         [(0, 10), (1, 10)])
        totals = decoder["task_totals"](events)[7]
        self.assertEqual([totals[k] for k in decoder["PMU_FIELDS"]], [2**36+11, 24, 26, 28, 30, 32, 34])

    def test_invalid(self):
        for rows in (self.compact[:-1], self.compact[1:], self.wide[:-1], self.wide[::-1],
                     self.compact[:1]+self.wide, [(7, 0, 0, 0, 33, 0)]):
            with self.assertRaises(ValueError):
                self.decode(rows)
        with self.assertRaises(ValueError):
            self.decode(self.compact, lost=1)


class TaskTest(unittest.TestCase):
    @staticmethod
    def slice(cpu, tid, start, count):
        return [dict(name="marker", tid=cpu, ts=start + (i != 0),
                     args=dict(task=tid, detail=0x80+i, request=v >> 32, value=v & 0xffffffff))
                for i, v in enumerate((0, count, 40, 50, 6, 1, 20, 3))]

    def test_migrate_and_share(self):
        a = self.slice(2, 7, 10, 2**35)
        b = self.slice(3, 7, 12, 12)
        c = self.slice(2, 8, 12, 40)
        events, totals = report["task_intervals"](a + b[:1] + c + b[1:])
        self.assertEqual(totals[7]["instructions"], 2**35 + 12)
        self.assertEqual(totals[8]["instructions"], 40)
        self.assertEqual([e["args"]["cpu"] for e in events if e["ph"] == "X"], [2, 2, 3])

    def test_capture_edges(self):
        a = self.slice(1, 3, 0, 10)
        marker = dict(name="marker", args={"detail": 0})
        events, totals = report["task_intervals"]([marker] + a + a[:1])
        self.assertEqual(events[0], marker)
        self.assertEqual(totals[3]["instructions"], 10)

    def test_bad_slice(self):
        a = self.slice(0, 1, 1, 1)
        for bad in (a[1:], a[:-1], a[:1] + a, a[:3] + a[4:],
                    [dict(name="marker", tid=0, ts=1, args=dict(task=1, detail=0x88))]):
            with self.assertRaises(ValueError):
                report["task_intervals"](a + bad)


if __name__ == "__main__":
    unittest.main()
