from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from cloud import lateral as l


def fixed_run():
    targets = [0]*3+[1, 2, 3]+[4]*18
    lift = b"".join(l.collection.JOINTS.pack(0, x, *([0]*12)) for j in (0, 4, 8) for x in targets[j:j+16])
    return dict(applied=(bytes(4*l.replan.CHUNK)+lift).hex(), scene={"seed": 1007}, offset_um=-25, variant="fixed",
                states=[[0]*61], reset_rgb="original", correction_um=0, outcome="prefix", terminal={}, overlap_m=0,
                steps=2389328, lift=dict(passed=1), **dict.fromkeys(l.replan.LOADS, 0.5))


class LateralTests(unittest.TestCase):
    def test_source_contains_no_shifted_observations_or_targets(self):
        c = fixed_run()
        p = dict(controller="primed", grid="valid1", split=l.adapt.digest({}), picker_schedule="fixed",
                 receiver_schedule="fixed", compiler_flag=l.pi05.FIXED_KERNELS, progressive=True, nodes=96, chunk=16,
                 window=4, after_first=16, horizon=28, axis="x", offsets_um=list(l.SHIFTS), fixed_strides=1.775,
                 lift_m=.0015, opening_sha256=l.hashlib.sha256(bytes(2*l.WIDTH)).hexdigest())
        results = [dict(c, plate="A", mode=p["grid"], requests=0, seed=1007, offset_um=dx, matched_reference=True,
                        reset_rgb=str(dx), live=False) for dx in l.SHIFTS]
        ref = dict(plate="A", replay_identical=True, experiment="livearms", results=results, protocol=p)
        with patch.object(l.replan.bounded.contact, "_report", return_value=ref):
            for wrist in (True, False):
                s = l.source("A", "valid1", {}, None, None, wrist=wrist)
                l.check_source("A", s)
                self.assertEqual(s["experiment"], "wrist" if wrist else "lateral")
                self.assertFalse({"raw", "images", "applied", "states", "offset_um", "vision"} & s.keys())
                for change in (dict(grid="valid2"), dict(seed=2007), dict(resets=["a"]*3), dict(prefix=b"?")):
                    with self.assertRaises(ValueError):
                        l.check_source("A", dict(s, **change))
            for change in (dict(matched_reference=False), dict(live=True), dict(lift=dict(passed=False))):
                with patch.dict(results[1], change), self.assertRaises(ValueError):
                    l.source("A", "valid1", {}, None, None)
        with self.assertRaises(ValueError):
            l.source("B", "valid2", {}, None, None)

    def test_correction_keeps_reset_and_both_clips(self):
        control = fixed_run()
        l._audit(control, dict(control))
        with self.assertRaisesRegex(ValueError, "Zero correction"):
            l._audit(control, dict(control, steps=4))
        tape = bytearray(4*l.replan.CHUNK)
        tape[3*l.WIDTH+4] = 1
        trial = dict(control, correction_um=-24.5, applied=tape.hex())
        l._audit(control, trial)
        for idx in (2*l.WIDTH+4, len(tape)-4, len(tape)-32):
            bad = tape.copy()
            bad[idx] ^= 1
            with self.assertRaises(ValueError):
                l._audit(control, dict(trial, applied=bad.hex()))
        for change in (dict(scene={}), dict(offset_um=25), dict(reset_rgb="other")):
            with self.assertRaises(ValueError):
                l._audit(control, dict(trial, **change))

    def test_wrist_estimates_are_signed_bounded_and_reject_to_zero(self):
        with TemporaryDirectory() as tmp:
            file = Path(tmp)/"est.csv"
            for row, applied in (("0,0,0,0,1", 0), ("-22,-28,-26,-25,1", -25), ("18,-18,4,0,0", 0)):
                file.write_text(row)
                self.assertEqual(l._vision(file)["applied_um"], applied)
            for bad in ("1,1,1,2,1", "30,25,26,26,1", "-2,3,1,1,1", "1,16,9,9,1", "nan,0,0,0,0",
                        "0,0,0,1,0", "2,2,2,2,2", "0,0,0,0,1\n0,0,0,0,1"):
                file.write_text(bad)
                with self.assertRaises(ValueError):
                    l._vision(file)

    def test_missing_views_stop_if_control_failed(self):
        job = Mock()
        job.done.return_value = True
        job.result.side_effect = RuntimeError("control failed")
        with TemporaryDirectory() as tmp, self.assertRaisesRegex(RuntimeError, "control failed"):
            l._wait_views([Path(tmp)/"reset.rgb"], [job], lambda: 100)
