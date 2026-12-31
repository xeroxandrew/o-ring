import hashlib
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from cloud import adapt, collection, handoff, policy, validation


def chunk(offset):
    return b"".join(collection.JOINTS.pack(*[offset+i*14+j for j in range(14)]) for i in range(16))


def digest(data):
    return hashlib.sha256(data).hexdigest()


class TestHandoff(unittest.TestCase):
    def setUp(self):
        self.model = chunk(1)
        self.script = chunk(401)
        self.later = [chunk(i*1000) for i in (1, 2, 3)]
        self.tape = self.model+b"".join(self.later)
        self.calls = [dict(observation=str(i), noise=str(11+i), targets=digest(c))
                      for i, c in enumerate([self.model, *self.later])]
        self.client = SimpleNamespace(trace=self.calls, first_chunk=memoryview(self.model))
        self.expected = dict(first_call=adapt.digest(self.calls[0]), result=dict(frames=30, outcome="rigid_contact"),
                             control_calls=adapt.digest(self.calls), control_states=adapt.digest([["reset"]]))
        self.hasher = patch.object(handoff, "_chunk_hash", side_effect=digest)
        self.hasher.start()
        self.addCleanup(self.hasher.stop)

    def check(self, variant, tape, outcome="prefix"):
        item = dict(variant=variant, outcome=outcome)
        handoff._learned(item, self.client, [["reset"]], tape, self.script, self.expected, "0")
        return item

    def test_windows_skip_unused_preview(self):
        commands = handoff._commands(self.tape, 4)
        self.assertEqual(len(commands), 16)
        self.assertEqual([c[0] for c in commands[::4]], [1, 1000, 2000, 3000])
        for tape, count in [(self.tape, 1), (self.tape[:-1], 4), (b"", 0), (self.tape+self.model, 5)]:
            with self.assertRaises(ValueError):
                handoff._commands(tape, count)

    def test_two_targets_only(self):
        mixed = bytearray(self.tape)
        for start in (0, 28, 56, 84):
            mixed[start:start+24] = self.script[start:start+24]
        item = self.check("handoff", mixed)
        self.assertEqual(item["replan_count"], 3)
        handoff._match(self.check("control", self.tape), item)
        for byte in (0, 24, 52, 80, 108, 112, 895, 896, 1792, 3583):
            changed = mixed.copy()
            changed[byte] ^= 1
            with self.assertRaises(ValueError):
                self.check("handoff", changed)

    def test_control_honors_truncation_and_early_stops(self):
        self.check("control", self.tape)
        with self.assertRaises(ValueError):
            self.check("control", self.tape, "rigid_contact")
        self.client.trace = self.calls[:1]
        self.expected.update(result=dict(frames=1, outcome="slide_limit"), control_calls=adapt.digest(self.client.trace))
        with self.assertRaises(ValueError):
            self.check("control", self.model)
        item = dict(variant="control", frames=1, outcome="slide_limit")
        handoff._learned(item, self.client, [["reset"]], self.model, self.script, self.expected, "0")
        self.assertEqual(item["replan_count"], 0)
        with self.assertRaises(ValueError):
            handoff._learned(item, self.client, [["other"]], self.model, self.script, self.expected, "0")

    def test_paired_noise_with_unequal_durations(self):
        control = dict(calls=self.calls[:2], initial_sha256="one")
        changed = dict(calls=[dict(x) for x in self.calls], initial_sha256="two")
        changed["calls"][1]["observation"] = "different pose"
        handoff._match(control, changed)
        changed["calls"][1]["noise"] = "different draw"
        with self.assertRaises(ValueError):
            handoff._match(control, changed)
        with self.assertRaises(ValueError):
            handoff._match(control, control)

    def test_retry_preserves_the_first_interval_and_camera_grid(self):
        dt = 6.25e-6
        for factor in (1, 4):
            for n, last in ((1, 85328), (16, 85328+80000*factor)):
                result = dict.fromkeys(policy.FIELDS, 0)
                result.update(task="refined", frames=n, elapsed_s=round(n/30/dt)*dt, steps=last,
                              dt_s=dt/factor, outcome="prefix")
                calls = (n+3)//4
                row = [str(result[k]) for k in policy.FIELDS]
                item = policy.check(row, [None]*calls, "refined", 4, after_first=factor)
                self.assertEqual(item["first_dt_s"], dt/16)
                self.assertEqual(item["fine_steps"], 85328)
                states = [[j, round(j/30/dt)*dt, round((j+1)/30/dt)*dt]+[0]*58 for j in range(n)]
                validation._check_trace(states, [[0]*14]*4*calls, item, [None]*calls, after_first=factor)
                if factor == 4:
                    with self.assertRaises(ValueError):
                        policy.check(row, [None]*calls, "refined", 4)

    def test_retry_pins_original_applied_prediction(self):
        item = dict(variant="control", case="A-trial", plate="A")
        refs = dict(self.expected, first_state=adapt.digest(["reset"]))
        retry = dict(prefixes={"trial": digest(self.model)})
        args = (item, self.client, [["reset"]], self.tape, self.script, refs, "0", retry)
        handoff._learned(*args)
        retry["prefixes"]["trial"] = digest(self.script)
        with self.assertRaises(ValueError):
            handoff._learned(*args)

    def test_retry_keeps_plate_and_adapter_paired(self):
        retry = {"A": {"cases": [["valid1","continued"], ["valid2","continued"]]},
                 "B": {"cases": [["valid1","one"]]}}
        groups = handoff._groups("AB", retry)
        self.assertEqual(list(groups), ["A-valid1", "A-valid2", "B-valid1"])
        self.assertEqual(groups["A-valid1"][2], ["continued"])
        self.assertEqual(groups["B-valid1"][2], ["one"])
        self.assertEqual(list(handoff._groups("A", None)), ["valid1", "valid2"])
        for pair in (["valid1","one"], ["test1","one"], ["valid2","other"]):
            retry["B"]["cases"] = [["valid1","one"], pair]
            with self.assertRaises(ValueError):
                handoff._groups("AB", retry)

    def test_report_keeps_video_on_github(self):
        sample = dict(t_s=0, left_d_um=0, right_d_um=0, left_margin_um=2, right_margin_um=3)
        result = dict(mode="valid1", label="continued", variant="handoff", guard_pair="none",
                      outcome="slide_limit", slide_stop="left_outer upper", replan_count=0,
                      elapsed_s=.04, transition=[dict(sample, frame=0)], replans=[sample], terminal=sample)
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)/("art_"+"0"*32)
            run.mkdir()
            (run/"summary.json").write_text(json.dumps(dict(plate="A", results=[result])))
            handoff.render_report(run, "station-armhandoff")
            html = (run/"report.html").read_text(encoding="utf8")
            self.assertIn("left_outer upper", html)
            self.assertIn("0 of 3 replans", html)
            self.assertIn("script-src 'none'", html)
            self.assertEqual(html.count("/station-armhandoff/"+run.name+".mp4"), 2)
