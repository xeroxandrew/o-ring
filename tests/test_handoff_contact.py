import csv
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from cloud import collection, handoff_contact as contact, policy


class TestHandoffContact(unittest.TestCase):
    def test_identical_camera_times_and_regular_solves(self):
        ref = None
        for factor in (1, 2, 4, 8, 16):
            last = contact.FIRST+16000*factor
            starts = (step-1 for step in contact._regular_steps(factor, last))
            clock = [min(i, contact.FIRST) + max(0, i-contact.FIRST)*16//factor for i in starts]
            self.assertEqual(clock, ref or clock)
            ref = clock
            for n in (0, 5334, 10667):
                self.assertIn(contact.FIRST+n*16, clock)
            self.assertEqual(len(set(clock)), len(clock))
            item = dict.fromkeys(policy.FIELDS, "0")
            item.update(task="refined", frames=4, steps=last, elapsed_s=.13333125,
                        dt_s=contact.BASE/factor, outcome="prefix")
            result = policy.check(list(item.values()), [None], "refined", 4, after_first=factor)
            self.assertEqual(result["first_dt_s"], contact.BASE/16)
        with self.assertRaises(ValueError):
            policy.check(list(item.values()), [None], "refined", 4, after_first=32)

    def test_replay_only_accepts_exact_applied_tape(self):
        predictions, original = {}, []
        for j, case in enumerate(contact.CASES):
            key = contact._key(*case)
            tape = collection.JOINTS.pack(*[j]*14)*16
            original.append(dict(case=key, initial_sha256=contact._digest(tape), states=[[0]*19]))
            predictions[key] = tape.hex()
        record = dict(experiment="handoffseed", plate="AB", predictions=predictions, results=[{}]*6,
                      protocol=dict(references=[*contact.ORIGINAL, contact.RETRY]))
        def read():
            with patch.object(contact, "_report", side_effect=[record, dict(results=original)]):
                return contact.sweep_source("recording", None, None)
        self.assertEqual(read()["inputs"][key], tape)
        for change in (tape[:-1], tape+b"\0", bytes(896)):
            predictions[key] = change.hex()
            with self.assertRaises(ValueError):
                read()

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.out = Path(temp.name)
        self.item = dict(steps=67, factor=8, peak_n=.25, overlap_m=5.1e-6,
                         outcome="invalid_overlap", guard_pair="groove_floor / ring")
        self.events = dict.fromkeys(contact.EVENTS, 0)
        self.events.update(first_tool=10, peak_pad=10, peak_tool=10, peak_tool_depth=10,
                           first_floor=67, peak_floor_depth=67, last=67, peak_depth=67)
        self.rows = {s: dict(dict.fromkeys(contact.HEADER, 0), step=s, t_s=(s-1)*contact.BASE/16,
                             pair="none", tool_pair="none") for s in (1, 10, 65, 67)}
        pair = "left_tip / ring"
        self.rows[10].update(tool_pair=pair, pair=pair, depth_m=2e-6, tool_m=2e-6,
                             left_tip_n=.25, tool_n=.25, normal_n=.25)
        self.rows[67].update(depth_m=5.1e-6, floor_m=5.1e-6, pair=self.item["guard_pair"])

    def trace(self):
        with (self.out/"events.csv").open("w", newline="") as stream:
            csv.writer(stream).writerows([("event", "step"), *self.events.items()])
        with (self.out/"contacts.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=contact.HEADER)
            writer.writeheader()
            writer.writerows(self.rows.values())
        return contact._trace(self.out, self.item)

    def test_events_between_sample_times(self):
        self.assertEqual(len(self.trace()), 4)
        events = self.item["measurements"]
        self.assertEqual(events["first_tool"]["normal_n"], .25)
        self.assertEqual(events["peak_depth"]["pair"], self.item["guard_pair"])
        self.assertIsNone(events["peak_floor"])

    def test_missing_event_or_regular_solve(self):
        for step in self.rows.copy():
            rows = self.rows.copy()
            del self.rows[step]
            with self.assertRaises(ValueError):
                self.trace()
            self.rows = rows

    def test_comparison_excludes_peaks_between_ticks_and_after_guard(self):
        trace = self.trace()
        x = dict(self.item, source="A1", case="a", initial_sha256="same", trace=trace)
        y = dict(x, case="b", steps=140,
                 trace=[trace[0], dict(trace[2], left_tip_n=.02, depth_m=1e-6),
                        dict(trace[3], step=129, t_s=50e-6)])
        diff, = contact.compare([x, y])
        self.assertEqual(diff["samples"], 1)
        self.assertEqual(diff["pad_rms_n"], .02)
        self.assertEqual(diff["depth_rms_m"], 1e-6)
        y["trace"][1]["t_s"] += 1e-6
        with self.assertRaises(ValueError):
            contact.compare([x, y])

    def test_wrong_contact_or_time(self):
        for field, value in (("t_s", 0), ("floor_n", "nan"), ("pair", "left_tip / ring"), ("depth_m", 4e-6)):
            original = self.rows[67][field]
            self.rows[67][field] = value
            with self.assertRaises(ValueError):
                self.trace()
            self.rows[67][field] = original
