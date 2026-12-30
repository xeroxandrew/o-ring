"""Exercise the peel report using synthetic native measurements."""

import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud.peel_report import CHECKS, ORIGINAL, TRACE, render_report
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
        self.columns = CHECKS
        self.rows = []
        for nodes, step, case in extraction_cases(experiment, "hook"):
            still = case == "still"
            ratio = {"five": 5, "ten": 10, "twenty": 20}.get(case, 1)
            self.rows.append([
                plate, "hook", experiment, case, nodes, step/1e6, 0, 0, 0 if still else .025,
                .00135, 70e-6, 38, 0 if still else 1, 0 if still else 1, -1 if still else 1230,
                -.003 if still else .00055, 32e-6, 22e-6, .006, .004, 9e-6, 14e-6, 4e-6, 2e-6,
                .015, 3e-6, 315, "picker", 0, "none", 0, 1, 1, int(not still),
                "seated" if still else "clear", ratio, 8000, 150, 35 if case == "floor" else 300,
                "none", -1, -1, -1, 56e-6, 41e-6, 4e-6, 4e-6, 0, .993])

    def legacy(self):
        self.columns = ORIGINAL
        self.rows = [row[:len(ORIGINAL)] for row in self.rows]
        for row in self.rows:
            if row[3] == "five":
                row[3] = "unit"

    def trace(self, count=2701, fraction=.7):
        with (self.run / "trajectory.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(TRACE)
            for i in range(count):
                writer.writerow([i/2000, *([0]*11), fraction, -.0007, 0, 0])

    def render(self, tag="station-peel"):
        (self.run / "summary.json").write_text(json.dumps(self.summary), encoding="utf-8")
        with (self.run / "validation.csv").open("w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows([self.columns, *self.rows])
        return render_report(self.run, tag).read_text(encoding="utf-8")

    def test_nominal_and_control(self):
        html = self.render()
        self.assertEqual(html.count(f"/station-peel/{self.run.name}.mp4"), 2)
        self.assertNotIn("data:video", html)
        self.assertNotIn("omit me", html)
        self.assertIn("script-src 'none'", html)
        self.assertEqual(html.count('<tr class="Valid">'), 5*10)
        self.assertEqual(html.count("<svg"), 3)
        self.assertIn("Nominal · clear", html)
        self.assertIn("Qualification · Passed", html)
        self.assertIn("1250 to 1350 ms", html)
        self.assertIn("Maximum change across impedance ratios · 3.10%", html)
        self.assertIn("<td>100.00%</td><td>1230</td><td>0.55</td>", html)
        self.assertIn("<td>0.00%</td><td>—</td><td>-3</td>", html)
        self.assertIn("<td>32</td><td>22</td><td>6</td><td>4</td>", html)
        with self.assertRaises(ValueError):
            self.render(tag="station-../invalid")

    def test_mesh_and_time(self):
        for experiment, label in (("peelmesh", "half-edge"), ("peeltime", "smaller timesteps")):
            self.trials("B", experiment)
            html = self.render()
            self.assertEqual(html.count('<tr class="Valid">'), 5*9)
            self.assertIn("Plate B", html)
            self.assertIn("3.10%", html)
            self.assertIn(label, html)

    def test_partial_and_invalid(self):
        self.summary.update(outcome="partial", qualified=False, max_change=None)
        self.rows[0][12:16] = [.5, .25, -1, -.001]
        self.rows[0][33:35] = [0, "partial"]
        html = self.render()
        self.assertIn("Nominal · partial", html)
        self.assertIn("Numerical checks · Passed", html)
        self.assertIn("Qualification · Failed", html)
        self.assertIn("<td>50.00%</td><td>25.00%</td>", html)
        self.summary.update(outcome="invalid", passed=False)
        self.rows[0][29:35] = ["plate+tip", 20, 0, 0, 0, "invalid"]
        html = self.render()
        self.assertIn("plate or tool strike, overlap", html)
        self.assertEqual(html.count('<tr class="Failed">'), 5)

    def test_drop_replay(self):
        self.trials("B", "peeldrop")
        self.summary.update(qualified=False, outcome="invalid", passed=False, max_change=None)
        for row in self.rows:
            row[12:16] = [1, 0, -1, -.0032]
            row[22] = 40e-6
            row[26:29] = [1213, "floor", 0]
            row[30:35] = [16, 0, 0, 0, "invalid"]
            row[39:48] = ["left_outer", 1173.75, 1198, 1212, .0005, .0003, 3e-6, 4e-6, 40e-6]
        html = self.render()
        self.assertEqual(html.count('<tr class="Failed">'), 5*5)
        self.assertEqual(html.count("<svg"), 6)
        self.assertIn("Unit · invalid", html)
        self.assertIn("Recorded case · unit · Impedance ratio 1", html)
        self.assertIn("Diagnostic only", html)
        self.assertNotIn("Qualification · Passed", html)
        self.assertIn("<td>left outer</td><td>1173.75</td><td>1198</td><td>1212</td>", html)
        self.assertIn("<td>500</td><td>300</td><td>3</td><td>4</td><td>40</td>", html)
        self.assertIn("floor</th><td>96</td><td>6.25</td>", html)
        self.legacy()
        with self.assertRaisesRegex(ValueError, "Missing peel diagnostics"):
            self.render()

    def test_pad_sweep(self):
        self.trials("A", "peelpad")
        self.summary.update(qualified=False, max_change=None)
        html = self.render()
        self.assertIn("Nominal · clear", html)
        self.assertIn("Peel pad response", html)
        self.assertIn("Diagnostic only", html)
        self.assertIn("<td>8000</td><td>150</td><td>300</td><td>—</td><td>—</td>", html)
        self.assertEqual(html.count('<tr class="Valid">'), 5*10)
        self.summary.update(qualified=True)
        with self.assertRaisesRegex(ValueError, "Inconsistent"):
            self.render()

    def test_jaw_seating(self):
        self.trials("B", "peelseat")
        self.summary.update(qualified=False, max_change=None)
        for row in self.rows:
            if row[3] == "firm_edge":
                row[6:8] = [35, 50]
                row[36:38] = [16000, 300]
        html = self.render()
        self.assertIn("Jaw seating before the peel", html)
        self.assertIn("Diagnostic only", html)
        self.assertNotIn("Qualification · Passed", html)
        self.assertIn("350 ms", html)
        self.assertIn("stationary pause", html)
        self.assertIn("passive</th><td>96</td><td>25</td><td>Off</td>", html)
        self.assertIn("firm_edge</th><td>96</td><td>25</td><td>On</td><td>35</td>"
                      "<td>50</td><td>16000</td><td>300</td>", html)
        self.assertEqual(html.count('<tr class="Valid">'), 5*12)
        self.assertEqual(html.count("<svg"), 6)
        self.summary.update(qualified=True)
        with self.assertRaisesRegex(ValueError, "Inconsistent"):
            self.render()
        self.summary.update(qualified=False)
        self.rows.pop()
        with self.assertRaisesRegex(ValueError, "Incomplete"):
            self.render()

    def test_legacy_reports(self):
        self.legacy()
        self.summary.update(max_change=None)
        html = self.render()
        self.assertEqual(html.count('<tr class="Valid">'), 3*10)
        self.assertIn("unit</th>", html)
        self.assertNotIn("Pad response and floor impact", html)
        self.rows = self.rows[:7]
        self.assertEqual(self.render().count('<tr class="Valid">'), 3*7)
        self.trials("B", "peelmesh")
        self.legacy()
        self.assertEqual(self.render().count('<tr class="Valid">'), 3*9)

    def test_bad_diagnostics(self):
        for field, bad in (("first_pad", "<script>"), ("first_loss_ms", 901), ("impact_ms", 1600),
                           ("unload_ms", 730), ("ratio", 0), ("pad_n_m", -1), ("pad_tau_us", 0),
                           ("floor_tau_us", 0), ("right_drift_m", -1), ("floor_peak_m", "NaN"),
                           ("max_impedance", "inf")):
            i = CHECKS.index(field)
            prior = self.rows[0][i]
            self.rows[0][i] = bad
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.render()
            self.rows[0][i] = prior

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
