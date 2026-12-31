from types import SimpleNamespace
import unittest
from unittest.mock import patch

from cloud import bounded as b


def knot(x, grip=.5):
    return b.collection.JOINTS.pack(x, 0, 0, 0, 0, 0, grip, -2*x, 0, 0, 0, 0, 0, 1-grip)


class BoundedTests(unittest.TestCase):
    def test_replan_keeps_only_the_two_arm_knots_and_original_stride(self):
        prefix = knot(0)+knot(1)
        prev = b"".join(knot(1.5*i-.5) for i in range(16))
        raw = knot(100, .25)*16
        tape = b"".join(knot(5.5+1.5*i, .25) for i in range(16))
        b._audit("tangent", tape, raw, prefix, prev)
        # A changed direction in the live prediction must change the next arm target.
        with self.assertRaises(ValueError):
            b._audit("tangent", tape, knot(-100, .25)*16, prefix, prev)
        bad = [prev[4*b.WIDTH:6*b.WIDTH]+tape[2*b.WIDTH:],
               knot(5.5, .25)+knot(8, .25)+tape[2*b.WIDTH:],
               tape[:2*b.WIDTH]+knot(9.25, .25)+tape[3*b.WIDTH:],
               tape[:-b.WIDTH]+knot(28, .5), tape[1:]]
        for changed in bad:
            with self.assertRaises(ValueError):
                b._audit("tangent", changed, raw, prefix, prev)

    def test_original_only_overrides_the_first_two_arm_targets_once(self):
        prefix = knot(0)+knot(1)
        raw = knot(2, .25)*16
        tape = knot(0, .25)+knot(1, .25)+raw[2*b.WIDTH:]
        b._audit("original", tape, raw, prefix, None)
        b._audit("original", raw, raw, prefix, tape)
        with self.assertRaises(ValueError):
            b._audit("original", tape, raw, prefix, tape)
        with self.assertRaises(ValueError):
            b._audit("original", raw, raw, prefix, None)

    def test_only_matched_placements_and_verified_hashes(self):
        self.assertEqual(b._cases("A"), [("valid1", "continued"), ("valid2", "continued")])
        self.assertEqual(b._cases("B"), [("valid1", "one")])
        with self.assertRaises(ValueError):
            b._cases("AB")
        key = b.contact._key("B", "valid1", "one")
        target = knot(0)+knot(1)*15
        original = dict(states="archived")
        inputs = dict(inputs={key: target}, initial={key: [0]},
                      references={key+"-96-16-aligned": original})
        protocol = dict(grid="mesh", recording=b.guards.SEED, reference=b.guards.REFERENCE,
                        progressive=True, horizon=4, step_bounds=dict(tangent=.5))
        row = dict.fromkeys(b.guards.COMPARE, "example")
        row.update(source=key, nodes=96, factor=16, phase="aligned", steps=341328, initial=[0],
                   variant="tangent", outcome="prefix", reference=original, script_sha256=None)
        prior = dict(plate="AB", experiment="handoffguards", protocol=protocol, results=[row])
        replay = dict(pins={}, refs={"valid1-one": {"first_call": "first"}})
        with patch.object(b.guards, "source", return_value=inputs), patch.object(b.contact, "_report", return_value=prior):
            pin = b.source("B", replay, None, None)["starts"]["valid1"]
            self.assertEqual(pin["prefix"], target[:2*b.WIDTH])
            row["reference"] = dict(states="changed")
            with self.assertRaises(ValueError):
                b.source("B", replay, None, None)

    def test_fresh_cameras_and_joint_feedback_must_match_every_refresh(self):
        raw = knot(2)*16
        prefix = knot(0)+knot(1)
        first = prefix+raw[2*b.WIDTH:]
        calls = [dict(observation=str(i), targets="target") for i in range(4)]
        states = [[0]*5+[i]*14 for i in range(16)]
        client = SimpleNamespace(trace=calls, replies=[raw]*4, images=list("abcd"),
                                 states=[s[5:] for s in states[::4]])
        item = dict(variant="original", states=states)
        ref = dict(initial_sha256=b.contact._digest(first), states=b.adapt.digest(states[:4]), outcome="prefix")
        pin = dict(original=ref, prefix=prefix, first_call=b.adapt.digest(calls[0]))
        with patch.object(b.handoff, "_chunk_hash", return_value="target"):
            def verify():
                b._learned(item, client, first+raw*3, pin, "0")
            verify()
            self.assertEqual(item["replan_count"], 3)
            client.images[2] = "a"
            with self.assertRaises(ValueError):
                verify()
            client.images[2] = "c"
            client.states[3] = client.states[2]
            with self.assertRaises(ValueError):
                verify()
