#!/usr/bin/env python3
# Test trace decoding and event correlation
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

import runpy
import struct
import unittest
from pathlib import Path

analyze = runpy.run_path(str(Path(__file__).with_name("trace-report.py")))["analyze"]


def capture(rows, endian="<", lost=0):
    header = struct.pack(endian + "IIQQQ", 0x4b545201, 2, 1000000, len(rows)+lost, lost)
    return header + b"".join(struct.pack(endian + "QQIIIHBB", seq*10, seq, *row)
                             for seq, *row in reversed(rows))


# sequence, tid, request, value, cpu, event, detail
trip = [(1, 2, 0, 1, 0, 1, 0), (2, 2, 5, 3, 0, 4, 2),
        (3, 2, 5, 0, 0, 2, 11), (4, 7, 5, 3, 1, 5, 2),
        (5, 2, 5, 0xffffffff, 1, 6, 0), (6, 2, 0, 0, 1, 3, 0),
        (7, 2, 0, 7, 1, 1, 0)]


class TraceTest(unittest.TestCase):
    def test_round_trip(self):
        for endian in "<>":
            counts, done, waits, wakes, _, timeline = analyze(capture(trip, endian))
            self.assertEqual(counts["migrations"], 1)
            self.assertEqual(waits[2, "reply"], 30)
            self.assertEqual(wakes, [(10, 2)])
            self.assertEqual([done[0][k] for k in ("queue_us", "service_us", "resume_us", "total_us", "status")],
                             [20, 10, 20, 50, -1])
            self.assertTrue(any(e["name"] == "ipc" and e["dur"] == 50 for e in timeline))

    def test_init_and_idle(self):
        rows = [(1, 0, 0, 0, 0, 3, 0), (2, 0xffffffff, 0, 2, 1, 1, 0),
                (3, 0, 0, 0xffffffff, 1, 1, 0)]
        self.assertEqual(analyze(capture(rows))[3], [(20, 0)])

    def test_overwrite(self):
        counts, done, *_ = analyze(capture(trip[:2]+trip[3:], lost=1))
        self.assertFalse(done)
        self.assertEqual(counts["lost"], 1)
        self.assertEqual(counts["incomplete"], 1)

    def test_invalid(self):
        data = capture(trip)
        for bad in (b"", data[:-1], data[1:], capture([trip[0], trip[0]])):
            with self.assertRaises(ValueError):
                analyze(bad)

    def test_batch_and_chain(self):
        rows = [(1, 1, 5, 8, 0, 4, 2), (2, 2, 5, 8, 0, 5, 2),
                (3, 2, 6, 9, 0, 11, 2), (4, 2, 7, 9, 0, 11, 2),
                (5, 3, 6, 9, 1, 5, 2), (6, 3, 7, 9, 1, 5, 2),
                (7, 2, 7, 0, 1, 6, 0), (8, 2, 6, 0, 1, 6, 0),
                (9, 2, 0, 3, 1, 1, 0), (10, 1, 5, 0, 1, 7, 0)]
        counts, done, _, _, chains, _ = analyze(capture(rows))
        self.assertEqual(chains, [(5, 6), (5, 7)])
        self.assertEqual(counts["timeout"], 1)
        self.assertEqual([p["resume_us"] for p in done], [20, 10])

    def test_irq_and_idle(self):
        rows = [(1, 8, 0, 19, 0, 12, 0), (2, 8, 0, 19, 0, 12, 1),
                (3, 8, 0, 19, 1, 13, 0), (4, 0xffffffff, 0, 0, 1, 20, 0),
                (5, 0xffffffff, 0, 0, 1, 21, 0)]
        counts, *_, timeline = analyze(capture(rows))
        self.assertEqual(counts["irq_coalesced"], 1)
        self.assertEqual(counts["irq_max_us"], 20)
        self.assertEqual(timeline[-1]["dur"], 10)
        counts, *_ = analyze(capture(rows[:1]+rows[2:], lost=1))
        self.assertEqual(counts["irq_pairs"], 0)

    def test_swap(self):
        rows = [(1, 0xffffffff, 7, 4, 0, 16, 2), (2, 9, 7, 4096, 1, 18, 2),
                (3, 9, 7, 4, 1, 5, 2), (4, 0xffffffff, 7, 4096, 1, 17, 0)]
        counts, *_, timeline = analyze(capture(rows))
        self.assertEqual(counts["storage_requested_bytes"], 4096)
        self.assertEqual(counts["unmatched_receive"], 0)
        self.assertEqual(counts["swap_complete"], 1)
        self.assertEqual(timeline[-1]["name"], "swap_io")
        self.assertEqual(timeline[-1]["dur"], 30)

    def test_domains(self):
        rows = trip[:3] + [(4, 7, 5, 256, 1, 19, 2)] + [(i+1, *r) for i, *r in trip[3:]]
        counts, done, *_ = analyze(capture(rows))
        self.assertEqual(done[0]["domain"], "network")
        self.assertEqual(counts["network_requested_bytes"], 256)

    def test_fault_and_triggers(self):
        rows = [(1, 2, 0, 314, 0, 24, 0), (2, 3, 100, 140, 1, 25, 0),
                (3, 2, 0, 14, 0, 14, 1), (4, 2, 0, 14, 0, 15, 1),
                (5, 2, 0, 14, 0, 26, 1)]
        counts, *_ = analyze(capture(rows, ">"))
        for name in ("marker", "slow_wake", "page_fault_refused", "fatal_fault_refused", "fault_freeze"):
            self.assertEqual(counts[name], 1)

    def test_clock_transition(self):
        rows = [(1, 9, 0, 0, 0, 22, 0), (2, 9, 2400, 1200, 0, 23, 0)]
        counts, *_, timeline = analyze(capture(rows))
        self.assertEqual((counts["clock_begin"], counts["clock_end"]), (1, 1))
        self.assertEqual(timeline[-1]["args"]["value"], 1200)

    def test_ipc_sample(self):
        rows = [(1, 8, 0, 64, 0, 27, 0), trip[1], (3, 7, 5, 3, 1, 5, 2),
                (4, 2, 5, 0, 1, 6, 0), (5, 2, 0, 0, 1, 28, 0),
                (6, 2, 0, 0, 0, 28, 0)]
        counts, done, _, wakes, *_ = analyze(capture(rows))
        self.assertEqual(counts["ipc_sample_divisor"], 64)
        self.assertEqual(counts["migrations"], 0)
        self.assertEqual(len(done), 1)
        self.assertEqual(done[0]["resume_us"], 10)
        self.assertFalse(wakes)

    def test_reuse(self):
        rows = [(1, 2, 5, 3, 0, 4, 2), (2, 2, 5, 0, 0, 8, 0),
                (3, 2, 5, 3, 0, 9, 2), (4, 2, 0, 0, 0, 10, 0),
                (5, 7, 5, 3, 1, 5, 2)]
        counts, done, *_ = analyze(capture(rows))
        self.assertFalse(done)
        self.assertEqual((counts["async"], counts["cancel"]), (1, 1))


if __name__ == "__main__":
    unittest.main()
