import csv
import tempfile
import unittest
from pathlib import Path

from cloud.retention_score import FIELDS, read


DT = 6.25e-6/16
START, HOLD, END = 1365328, 2048000, 2389328


class RetentionScoreTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name)/"lift.csv"
        self.item = dict(steps=END, frames=28, outcome="prefix", dt_s=DT)
        self.score = dict(node=95, samples=END-START, hold_samples=END-HOLD, cross_step=HOLD,
                          loss_step=-1, left_loss_step=-1, right_loss_step=-1, peak_m=.001,
                          held_m=.0005, slip_m=.0001, hold_slip_m=.0001, hold_s=(END-HOLD-1)*DT,
                          loaded=1, passed=1)

    def load(self, **changes):
        with self.path.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerow(dict(self.score, **changes))
        return read(self.path, self.item)

    def invalid(self, **changes):
        with self.subTest(changes=changes), self.assertRaises(ValueError):
            self.load(**changes)

    def test_exact_thresholds_and_schema(self):
        r = self.load()
        self.assertEqual(r, self.score)
        self.assertIs(type(r["node"]), int)
        self.assertIs(type(r["hold_s"]), float)
        original = self.path.read_text()
        for text in (original.replace("node,", "vertex,"), original+original, original.rstrip() + ",1"):
            self.path.write_text(text)
            with self.assertRaises(ValueError):
                read(self.path, self.item)
        for key, value in (("loaded", 2), ("passed", 0), ("node", 96), ("samples", "1024000.0"),
                           ("hold_samples", END-HOLD+1), ("cross_step", START), ("cross_step", END+1),
                           ("peak_m", float("nan")), ("held_m", .002), ("slip_m", -.001),
                           ("hold_s", (END-HOLD)*DT), ("hold_s", .1), ("hold_s", .132222)):
            self.invalid(**{key: value})
        for key, value in (("steps", END-1), ("frames", 27), ("dt_s", 6.25e-6)):
            old = self.item[key]
            self.item[key] = value
            self.invalid()
            self.item[key] = old

    def test_interrupted_grip_and_recovery(self):
        self.score.update(loaded=0, passed=0, loss_step=START+1, right_loss_step=START+1,
                          left_loss_step=END-12, hold_s=11*DT)
        self.load()
        self.invalid(passed=1)
        self.invalid(loss_step=END-12)
        self.invalid(loaded=1)
        self.invalid(hold_s=12*DT)
        self.invalid(left_loss_step=HOLD)
        self.item.update(left_final_s=12*DT, both_final_s=12*DT)
        self.load()
        self.item.update(left_final_s=13*DT)
        self.invalid()

    def test_dip_and_excessive_slip_are_valid_failures(self):
        for key in ("slip_m", "hold_slip_m"):
            self.invalid(**{key: .00010001})
            self.load(passed=0, **{key: .00010001})
        self.load(held_m=.00049, hold_s=.1, passed=0)
        self.invalid(held_m=.00049, passed=0)
        self.load(peak_m=.00049, held_m=-.0001, cross_step=-1, slip_m=0, hold_s=0, passed=0)
        self.invalid(held_m=.00049, cross_step=-1, slip_m=0, hold_s=0, passed=0)

    def test_free_rebound_cannot_be_a_loaded_peak(self):
        self.score.update(loss_step=HOLD+1, left_loss_step=HOLD+1, loaded=0, passed=0, hold_s=0,
                          peak_m=.00049, held_m=.001, cross_step=-1, slip_m=0)
        self.load()
        self.invalid(peak_m=.001)
        self.invalid(left_loss_step=HOLD+2, loss_step=HOLD+2)

    def test_guard_excludes_final_solve(self):
        self.item.update(outcome="grip_loss", trace=[
            dict(step=END, left_tip_n=0, left_heel_n=0, right_tip_n=0, right_heel_n=0)])
        self.score.update(samples=END-START-1, hold_samples=END-HOLD-1, hold_s=(END-HOLD-2)*DT, passed=0)
        self.load()
        self.invalid(passed=1)
        self.invalid(samples=END-START)
        self.invalid(loss_step=END, right_loss_step=END, loaded=0)
        self.item["trace"][0]["step"] = END-1
        self.invalid()

    def test_early_stop_and_absent_material(self):
        self.item.update(outcome="slide_limit", steps=START+1, frames=17)
        self.score.update(node=-1, samples=0, hold_samples=0, cross_step=-1, peak_m=0,
                          held_m=0, slip_m=0, hold_slip_m=0, hold_s=0, loaded=0, passed=0)
        self.load()
        self.invalid(loaded=1)
        self.invalid(node=0)
        self.item.update(steps=START+2)
        self.load(samples=1, left_loss_step=START+1, loss_step=START+1)
        self.invalid(samples=1, left_loss_step=START+2, loss_step=START+2)
        self.load(samples=1, node=0, loaded=1, peak_m=-.0001)
        self.item.update(steps=HOLD+2, frames=25)
        self.score.update(node=0, loaded=1, samples=HOLD+1-START, hold_samples=1,
                          cross_step=HOLD+1, peak_m=.0005, held_m=.0005)
        self.load()
        self.invalid(slip_m=.00001)
        self.invalid(hold_slip_m=.00001)
        self.invalid(hold_s=DT)
