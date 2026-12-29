"""Exercise the peel report using synthetic native measurements."""

import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud.peel_report import CHECKS, TRACE, render_report
from cloud.trials import extraction_cases


class PeelReportTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.run = Path(folder.name) / ("art_" + "ab"*16)
        self.run.mkdir()
        self.summary = dict(tool="hook", duration_s=1.35, hold_start_s=1.25, timestep_s=25e-6,
                            trace_step_s=.0005, outcome="clear", replay_identical=True, passed=True,
                            qualified=True, max_change=.031, mujoco_version="4.2.0", private="omit me")
        self.trials("A", "peel")
        self.trace()

    def trials(self, plate, experiment):
        self.summary.update(plate=plate, experiment=experiment)
        self.rows = []
        for nodes, step, case in extraction_cases(experiment, "hook"):
            still = case == "still"
            self.rows.append([
                plate, "hook", experiment, case, nodes, step/1e6, 0, 0, 0 if still else .025,
                .00135, 70e-6, 38, 0 if still else 1, 0 if still else 1, -1 if still else 1230,
                -.003 if still else .00045, 32e-6, 22e-6, .006, .004, 9e-6, 14e-6, 4e-6, 2e-6,
                .015, 3e-6, 315, "picker", 0, "none", 0, 1, 1, int(not still),
                "seated" if still else "clear"])

    def trace(self, count=2701, fraction=.7):
        with (self.run / "trajectory.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(TRACE)
            for i in range(count):
                writer.writerow([i/2000, *([0]*11), fraction, -.0007, 0, 0])

    def render(self, tag="station-peel"):
        (self.run / "summary.json").write_text(json.dumps(self.summary), encoding="utf-8")
        with (self.run / "validation.csv").open("w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows([CHECKS, *self.rows])
        return render_report(self.run, tag).read_text(encoding="utf-8")

    def test_nominal_and_control(self):
        html = self.render()
        self.assertEqual(html.count(f"/station-peel/{self.run.name}.mp4"), 2)
        self.assertNotIn("data:video", html)
        self.assertNotIn("omit me", html)
        self.assertIn("script-src 'none'", html)
        self.assertEqual(html.count('<tr class="Valid">'), 3*10)
        self.assertEqual(html.count("<svg"), 3)
        self.assertIn("Nominal · clear", html)
        self.assertIn("Qualification · Passed", html)
        self.assertIn("1250 to 1350 ms", html)
        self.assertIn("<td>100.00%</td><td>1230</td><td>0.45</td>", html)
        self.assertIn("<td>0.00%</td><td>—</td><td>-3</td>", html)
        self.assertIn("<td>32</td><td>22</td><td>6</td><td>4</td>", html)
        with self.assertRaises(ValueError):
            self.render(tag="station-../invalid")

    def test_mesh_and_time(self):
        for experiment, label in (("peelmesh", "half-edge"), ("peeltime", "smaller timesteps")):
            self.trials("B", experiment)
            html = self.render()
            self.assertEqual(html.count('<tr class="Valid">'), 3*9)
            self.assertIn("Plate B", html)
            self.assertIn("3.10%", html)
            self.assertIn(label, html)

    def test_partial_and_invalid(self):
        self.summary.update(outcome="partial", qualified=False, max_change=None)
        self.rows[0][12:16] = [.5, .25, -1, -.001]
        self.rows[0][-2:] = [0, "partial"]
        html = self.render()
        self.assertIn("Nominal · partial", html)
        self.assertIn("Numerical checks · Passed", html)
        self.assertIn("Qualification · Failed", html)
        self.assertIn("<td>50.00%</td><td>25.00%</td>", html)
        self.summary.update(outcome="invalid", passed=False)
        self.rows[0][-6:] = ["plate+tip", 20, 0, 0, 0, "invalid"]
        html = self.render()
        self.assertIn("plate or tool strike, overlap", html)
        self.assertEqual(html.count('<tr class="Failed">'), 3)

    def test_malformed_trial(self):
        for name, bad in (("plate", "C"), ("dt_s", .003), ("case", "open"), ("outcome", "invalid"),
                          ("held_fraction", -.1), ("peak_fraction", 1.1), ("clear_ms", 1600),
                          ("peak_surface", "<script>"), ("rigid_pair", "<img>"), ("plate_steps", -1),
                          ("tracking_m", "nan"), ("valid", 0), ("cleared", -1), ("faults", 1024)):
            index = CHECKS.index(name)
            prior = self.rows[0][index]
            self.rows[0][index] = bad
            with self.subTest(name=name), self.assertRaises(ValueError):
                self.render()
            self.rows[0][index] = prior
        self.rows.pop()
        with self.assertRaisesRegex(ValueError, "Incomplete peel"):
            self.render()
        self.rows.append(self.rows[0])
        with self.assertRaisesRegex(ValueError, "duplicate"):
            self.render()

    def test_summary(self):
        for field, bad in (("plate", "C"), ("experiment", "capture"), ("mujoco_version", "<script>"),
                           ("duration_s", 2), ("hold_start_s", 1), ("trace_step_s", .01),
                           ("outcome", "dropped"), ("max_change", -1), ("qualified", 1),
                           ("replay_identical", False), ("passed", False)):
            prior = self.summary[field]
            self.summary[field] = bad
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.render()
            self.summary[field] = prior

    def test_missing_or_invalid_sample(self):
        self.trace(2700)
        with self.assertRaisesRegex(ValueError, "Incomplete trajectory"):
            self.render()
        self.trace(fraction=1.01)
        with self.assertRaisesRegex(ValueError, "Invalid trajectory fraction"):
            self.render()
