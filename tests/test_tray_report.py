"""Render synthetic C++ tray results without a video file or network access."""

import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud.tray_report import CHECKS, ORIGINAL, TRACE, render_report
from cloud.trials import extraction_cases


class TrayReportTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.run = Path(folder.name) / ("art_" + "ab"*16)
        self.run.mkdir()
        self.summary = dict(tool="hook", duration_s=4.1, hold_start_s=4, timestep_s=25e-6,
                            trace_step_s=.001, outcome="arrived", replay_identical=True, passed=True,
                            qualified=True, max_change=None, mujoco_version="4.2.0", private="omit this")
        self.trials("A", "tray")
        self.trace()

    def trials(self, plate, experiment):
        self.summary.update(plate=plate, experiment=experiment)
        self.rows = []
        for n, dt, mode in extraction_cases(experiment, "hook"):
            near = mode == "near"
            self.rows.append([
                plate, "hook", experiment, mode, n, dt/1e6, 0, 0, 5 if mode == "five" else 1,
                8000, 300, .025 if near else .05, .075 if near else .15, .003, 15e-6, .0025,
                .005, -.04 if near else .006, .00019, .00025, 37e-6, 16e-6, .005, .0048,
                25e-6, 32e-6, 4e-6, 19e-6, .004, 23e-6, .61, -1, 375, "receiver", "none",
                0, 1, 1, int(not near), "short" if near else "arrived", "none", -1])

    def trace(self, count=4101, bad=None):
        with (self.run / "trajectory.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(TRACE)
            for i in range(count):
                row = [i*.001, .005, .006, .007, .008, i*1e-5, i*3e-5, .022, .005,
                       -.03, .004, .005, i*1e-7, 3e-6]
                if bad and i == 735:
                    row[TRACE.index(bad[0])] = bad[1]
                writer.writerow(row)

    def render(self, tag="station-tray", columns=CHECKS):
        (self.run / "summary.json").write_text(json.dumps(self.summary), encoding="utf-8")
        with (self.run / "validation.csv").open("w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows([columns, *self.rows])
        return render_report(self.run, tag).read_text(encoding="utf-8")

    def test_transfer_and_short_control(self):
        html = self.render()
        self.assertEqual(html.count(f"/station-tray/{self.run.name}.mp4"), 2)
        self.assertNotIn("data:video", html)
        self.assertNotIn("omit this", html)
        self.assertIn("script-src 'none'", html)
        self.assertIn("Nominal · arrived", html)
        self.assertIn("Qualification · Passed", html)
        self.assertIn("4000 to 4100 ms", html)
        self.assertIn("stops before release", html)
        self.assertEqual(html.count('<tr class="Valid">'), 4*6)
        self.assertEqual(html.count("<svg"), 3)
        self.assertIn("Ring center · mm over 4100 milliseconds", html)
        self.assertIn("Height above rim · mm", html)
        self.assertIn("Peak downward drift · µm", html)
        self.assertIn("<td>50</td><td>150</td><td>2.5</td><td>5</td><td>6</td><td>0.19</td>", html)
        self.assertIn("<td>25</td><td>75</td><td>2.5</td><td>5</td><td>-40</td>", html)
        self.assertIn("<td>Yes</td><td>short</td>", html)
        self.assertIn("<td>250</td><td>—</td><td>37</td><td>16</td><td>5</td><td>4.8</td>", html)
        with self.assertRaises(ValueError):
            self.render(tag="station-../bad")

    def test_refinements(self):
        self.summary.update(max_change=.034)
        for experiment, label in (("traymesh", "half-edge"), ("traytime", "smaller timesteps")):
            self.trials("B", experiment)
            html = self.render()
            self.assertIn("Plate B", html)
            self.assertIn("3.40%", html)
            self.assertIn(label, html)
            self.assertEqual(html.count('<tr class="Valid">'), 4*9)

    def test_native_failures(self):
        for outcome in ("lost", "unsafe", "short"):
            self.summary.update(qualified=False, outcome=outcome)
            self.rows[0][-5:-2] = [int(outcome != "lost"), 0, outcome]
            html = self.render()
            self.assertIn(f"Nominal · {outcome}", html)
            self.assertIn("Numerical checks · Passed", html)
            self.assertIn("Qualification · Failed", html)
        self.summary.update(passed=False, outcome="invalid")
        self.rows[0][-8:-2] = ["plate+tip", 20, 0, 0, 0, "invalid"]
        html = self.render()
        self.assertIn("Nominal · invalid", html)
        self.assertIn("plate or tool strike, overlap", html)
        self.assertEqual(html.count('<tr class="Failed">'), 4)
        self.rows[0][CHECKS.index("first_loss_ms")] = 450
        self.rows[0][-8:-6] = ["none", 1024]
        html = self.render()
        self.assertIn("<td>450</td>", html)
        self.assertIn("failed peel", html)

    def test_grip_diagnostics(self):
        self.trials("B", "traygrip")
        self.summary.update(qualified=False)
        html = self.render()
        self.assertIn("Diagnostic only", html)
        self.assertNotIn("Qualification · Passed", html)
        self.assertEqual(html.count('<tr class="Valid">'), 4*8)
        self.summary.update(qualified=True)
        with self.assertRaisesRegex(ValueError, "Inconsistent"):
            self.render()
        self.summary.update(qualified=False, passed=False, outcome="invalid")
        self.rows[0][-7:] = [2, 0, 0, 0, "invalid", "right_blade_2", 1812.75]
        html = self.render()
        self.assertIn("First off-pad", html)
        self.assertIn("<td>right_blade_2</td><td>1812.75</td>", html)
        self.assertIn("unintended contact", html)
        self.assertEqual(html.count('<tr class="Failed">'), 4)
        for geom, ms in (("none", -1), ("none", 12), ("body", -1), ("body", 4101),
                         ("left/pad", 1800), ("<b>", 1), ("", 1), ("x", "nan")):
            self.rows[0][-2:] = [geom, ms]
            with self.subTest(geom=geom, ms=ms), self.assertRaises(ValueError):
                self.render()

    def test_missing_contact_columns(self):
        self.rows = [row[:len(ORIGINAL)] for row in self.rows]
        html = self.render(columns=ORIGINAL)
        self.assertIn("Nominal · arrived", html)
        self.assertNotIn("First off-pad", html)
        self.trials("A", "traygrip")
        self.summary.update(qualified=False)
        self.rows = [row[:len(ORIGINAL)] for row in self.rows]
        with self.assertRaisesRegex(ValueError, "Missing off-pad"):
            self.render(columns=ORIGINAL)

    def test_inconsistent_schedule(self):
        with self.assertRaisesRegex(ValueError, "column names"):
            self.render(columns=CHECKS[:-1])
        self.rows[0], self.rows[1] = self.rows[1], self.rows[0]
        with self.assertRaisesRegex(ValueError, "recorded"):
            self.render()
        self.rows[0], self.rows[1] = self.rows[1], self.rows[0]
        self.rows.pop()
        with self.assertRaisesRegex(ValueError, "Incomplete tray sweep"):
            self.render()
        self.rows.append(self.rows[0])
        with self.assertRaisesRegex(ValueError, "duplicate"):
            self.render()

    def test_malformed_trial(self):
        for key, bad in (("plate", "C"), ("case", "bad"), ("dt_s", 0), ("ratio", 0), ("pad_n_m", -1),
                         ("target_x_m", "nan"), ("first_loss_ms", 449.99), ("first_loss_ms", 4400), ("peak_ms", -2),
                         ("peak_surface", "<script>"), ("rigid_pair", "<img>"), ("faults", 2048),
                         ("valid", 0), ("retained", 0), ("arrived", 2), ("outcome", "unsafe"),
                         ("other_geom", "blade"), ("other_ms", 1400)):
            idx = CHECKS.index(key)
            prior = self.rows[0][idx]
            self.rows[0][idx] = bad
            with self.subTest(field=key), self.assertRaises(ValueError):
                self.render()
            self.rows[0][idx] = prior

    def test_summary(self):
        for key, bad in (("plate", "C"), ("experiment", "peel"), ("mujoco_version", "<script>"),
                         ("timestep_s", 50e-6), ("duration_s", 4.2), ("hold_start_s", "4"),
                         ("trace_step_s", .1), ("qualified", 1), ("replay_identical", False),
                         ("passed", False), ("outcome", "lost"), ("max_change", float("inf"))):
            prior = self.summary[key]
            self.summary[key] = bad
            with self.subTest(field=key), self.assertRaises(ValueError):
                self.render()
            self.summary[key] = prior

    def test_trace_duration_and_samples(self):
        self.summary.update(duration_s=3.1, hold_start_s=3)
        self.trace(3101)
        self.assertIn("3000 to 3100 ms", self.render())
        for count, bad in ((3100, None), (3101, ("time_s", .734)), (3101, ("center_y_m", "inf"))):
            self.trace(count=count, bad=bad)
            with self.subTest(count=count, bad=bad), self.assertRaises(ValueError):
                self.render()
