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

    def test_early_ramp_uses_archived_wrist_runs(self):
        p = dict(controller="primed", grid="valid1", split=l.adapt.digest({}), picker_schedule="fixed",
                 receiver_schedule="fixed", compiler_flag=l.pi05.FIXED_KERNELS, progressive=True, nodes=96, chunk=16,
                 window=4, after_first=16, horizon=28, axis="x", offsets_um=list(l.SHIFTS), fixed_strides=1.775,
                 lift_m=.0015, opening_sha256=l.hashlib.sha256(bytes(2*l.WIDTH)).hexdigest(), live=False,
                 recording=l.REFERENCES["A","valid1"], model_input=False, full_shift_knot=4, limit_um=25,
                 calibration_um=40, hold_frame=24)
        results = []
        for dx in l.SHIFTS:
            c = dict(fixed_run(), plate="A", mode=p["grid"], requests=0, seed=1007, offset_um=dx, matched_reference=True,
                     reset_rgb=str(dx), live=False, gap_m=1., terminal=dict(left_margin_m=1., right_margin_m=2.),
                     replan_count=0)
            results.extend((c, dict(c, variant="corrected", vision=l._estimate(dx,dx,dx,dx,1), correction_um=dx)))
        doc = dict(plate="A", replay_identical=True, experiment="wrist", results=results, protocol=p)
        with patch.object(l.replan.bounded.contact, "_report", return_value=doc):
            def load():
                return l.source("A", "valid1", {}, None, None, early=True)
            s = load()
            l.check_source("A", s)
            self.assertEqual(s["recording"], l.WRIST["A","valid1"])
            self.assertEqual(s["controls"], [l._timing_reference(r) for r in results[1::2]])
            ramp = l.source("A", "valid1", {}, None, None, ramp=True)
            l.check_source("A", ramp)
            self.assertEqual(ramp["estimates"], s["estimates"])
            self.assertEqual(ramp["controls"], s["controls"])
            self.assertEqual(ramp["tapes"], [bytes.fromhex(r["applied"]) for r in results[1::2]])
            with self.assertRaises(ValueError):
                l.source("A", "valid1", {}, None, None, early=True, ramp=True)
            for item, change in ((p, dict(full_shift_knot=3)), (results[1], dict(gap_m=2.)),
                                 (results[3], dict(correction_um=1)), (results[5], dict(variant="fixed"))):
                with patch.dict(item, change), self.assertRaises(ValueError):
                    load()
            with patch.dict(s["estimates"][0], applied_um=0), self.assertRaises(ValueError):
                l.check_source("A", s)

    def test_only_timing_changes(self):
        current = dict(fixed_run(), full_shift_knot=4, vision=l._estimate(-23,-23,-23,-23,1), correction_um=-23)
        tape = bytearray.fromhex(current["applied"])
        for k in (2, 3):
            tape[k*l.WIDTH+4] = 1
        state = [0]*61
        state[23] = 1
        early = dict(current, full_shift_knot=3, applied=tape.hex(), states=[state])
        l._audit(current, early, early=True)
        l._audit(current, dict(early, applied=tape[:l.replan.CHUNK].hex()), early=True)
        for i in (0, l.WIDTH+4, 2*l.WIDTH+4, 3*l.WIDTH+24, 4*l.WIDTH+4, len(tape)-1):
            bad = tape.copy()
            bad[i] ^= 1
            with self.assertRaises(ValueError):
                l._audit(current, dict(early, applied=bad.hex()), early=True)
        for change in (dict(vision={}), dict(correction_um=-22), dict(full_shift_knot=4), dict(states=[[1]*61])):
            with self.assertRaises(ValueError):
                l._audit(current, dict(early, **change), early=True)

    def test_ramps_differ_at_target_one_only(self):
        base = dict(fixed_run(), gap_m=1., full_shift_knot=2, vision=l._estimate(-23,-23,-23,-23,1), correction_um=-23)
        original = bytes.fromhex(base["applied"])
        source = dict(tapes=[original], resets=[base["reset_rgb"]], scenes=[l.adapt.digest(base["scene"])],
                      estimates=[base["vision"]], controls=[l._timing_reference(base)])
        tape = bytearray(original)
        for k in (2, 3):
            tape[k*l.WIDTH+4] = 1
        short = dict(base, applied=tape.hex(), half_shift_knot=None)
        tape[l.WIDTH+4] = 1
        lead = dict(base, applied=tape.hex(), half_shift_knot=1)
        l._audit_ramp(source, 0, short, lead)
        l._audit_ramp(source, 0, short, dict(lead, applied=tape[:l.replan.CHUNK].hex()))
        for i in (0, l.WIDTH+4, l.WIDTH+24, 2*l.WIDTH+4, 3*l.WIDTH+4, 4*l.WIDTH+4, len(tape)-1):
            bad = tape.copy()
            bad[i] ^= 1
            with self.assertRaises(ValueError):
                l._audit_ramp(source, 0, short, dict(lead, applied=bad.hex()))
        for change in (dict(vision={}), dict(half_shift_knot=None), dict(scene={}), dict(offset_um=25)):
            with self.assertRaises(ValueError):
                l._audit_ramp(source, 0, short, dict(lead, **change))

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
