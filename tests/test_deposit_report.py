"""Check the release report against synthetic native outputs."""

import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud.deposit_report import CHECKS, TRACE, render_report
from cloud.trials import extraction_cases


class DepositReportTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.run = Path(folder.name) / ("art_" + "ab"*16)
        self.run.mkdir()
        self.summary = dict(tool="hook", duration_s=4.7, hold_start_s=4.6, timestep_s=25e-6,
                            trace_step_s=.001, mujoco_version="4.2.0", replay_identical=True,
                            passed=True, qualified=True, outcome="deposited", max_change=None, private="omit me")
        self.trials("A", "deposit")
        self.trace()

    def trials(self, plate, experiment):
        self.summary.update(plate=plate, experiment=experiment)
        self.rows = []
        for n, step, mode in extraction_cases(experiment, "hook"):
            closed = mode == "closed"
            withdraw = mode not in ("closed", "stay")
            self.rows.append([
                plate, "hook", experiment, mode, n, step/1e6, step/4e6, 13, 1,
                -1 if closed else 4112, -1 if closed else 4180, 0 if closed else .645,
                0 if closed else 2e-6, 4e-6, .009, -.011 if closed else .01, .00012,
                0 if closed else .00981, .012 if withdraw else 0, .031, 128, 0, 1, 0,
                int(not closed), int(withdraw), 15e-6, .002, -1 if closed else 4111, 0, -1, "none", 0, 1,
                "held" if closed else "deposited" if withdraw else "blocked"])

    def trace(self, count=4701, bad=None):
        with (self.run / "trajectory.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(TRACE)
            for i in range(count):
                row = [i/1000, 0, 0, 0, 0, .003, .0065, .00981, 0, .02, .02, .009, 0, 0]
                if bad and i == 4230:
                    row[TRACE.index(bad[0])] = bad[1]
                writer.writerow(row)

    def render(self, tag="station-release", columns=CHECKS):
        (self.run / "summary.json").write_text(json.dumps(self.summary), encoding="utf-8")
        with (self.run / "validation.csv").open("w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows([columns, *self.rows])
        return render_report(self.run, tag).read_text(encoding="utf-8")

    def test_deposit_and_controls(self):
        html = self.render()
        self.assertEqual(html.count(f"/station-release/{self.run.name}.mp4"), 2)
        self.assertIn("script-src 'none'", html)
        self.assertNotIn("data:video", html)
        self.assertNotIn("omit me", html)
        self.assertIn("Nominal · deposited", html)
        self.assertIn("Qualification · Passed", html)
        self.assertIn("6.25 µs landing steps", html)
        self.assertEqual(html.count('<tr class="Valid">'), 4*6)
        self.assertIn("<td>4112</td><td>4180</td><td>645</td><td>2</td>", html)
        self.assertIn("<td>9</td><td>10</td><td>0.12</td><td>9.81</td>", html)
        self.assertIn("<td>12</td><td>31</td><td>Yes</td><td>128</td><td>0</td><td>Yes</td>", html)
        self.assertIn("closed</th><td>96</td><td>25</td><td>Yes</td><td>—</td><td>0</td><td>—</td>", html)
        self.assertIn("<td>held</td>", html)
        self.assertIn("<td>blocked</td>", html)
        self.assertEqual(html.count("<svg"), 6)
        self.assertIn("Ring height · mm over 600 milliseconds", html)
        self.assertIn("Blocked probes over 4700 milliseconds", html)
        with self.assertRaises(ValueError):
            self.render(tag="station-../bad")

    def test_refinements(self):
        self.summary.update(max_change=.042)
        for experiment, label in (("depositmesh", "half-edge"), ("deposittime", "finer steps")):
            self.trials("B", experiment)
            html = self.render()
            self.assertIn("Plate B", html)
            self.assertIn("4.20%", html)
            self.assertIn(label, html)
            self.assertEqual(html.count('<tr class="Valid">'), 4*len(self.rows))
            self.assertIn("0.1 µN", html)
            if experiment == "depositmesh":
                self.assertIn("<td>blocked</td>", html)
                self.assertIn("<td>held</td>", html)
            else:
                self.assertIn("edge_half</th><td>96</td><td>12.5</td>", html)
                self.assertIn("edge</th><td>192</td><td>12.5</td>", html)

    def test_native_outcomes(self):
        for result in ("lost", "moving", "occupied"):
            self.summary.update(outcome=result, qualified=False)
            self.rows[0][-1] = result
            html = self.render()
            self.assertIn(f"Nominal · {result}", html)
            self.assertIn("Numerical checks · Passed", html)
            self.assertIn("Qualification · Failed", html)
        self.summary.update(outcome="invalid", passed=False)
        self.rows[0][-4:] = ["right_carriage", 2050, 0, "invalid"]
        html = self.render()
        self.assertIn("<td>right_carriage</td><td>2050</td>", html)
        self.assertIn("Nominal · invalid", html)
        self.assertEqual(html.count('<tr class="Failed">'), 4)

    def test_schedule(self):
        with self.assertRaisesRegex(ValueError, "column names"):
            self.render(columns=CHECKS[:-1])
        self.rows[0], self.rows[1] = self.rows[1], self.rows[0]
        with self.assertRaisesRegex(ValueError, "recorded"):
            self.render()
        self.rows[0], self.rows[1] = self.rows[1], self.rows[0]
        self.rows.pop()
        with self.assertRaisesRegex(ValueError, "Incomplete deposit sweep"):
            self.render()
        self.rows.append(self.rows[0])
        with self.assertRaisesRegex(ValueError, "duplicate"):
            self.render()

    def test_malformed_trial(self):
        for field, bad in (("plate", "C"), ("dt_s", 0), ("case", "missing"), ("landing_dt_s", 0),
                           ("base_tau_us", -1), ("arrived", 2), ("release_ms", -2), ("impact_ms", 4701),
                           ("impact_m_s", "nan"), ("other_geom", "<script>"), ("initial_hits", 128.1),
                           ("final_hits", -1), ("empty", 2), ("regrip", .5), ("settled", -1),
                           ("withdrawn", "yes"), ("faults", 4096), ("valid", 0), ("outcome", "bad")):
            index = CHECKS.index(field)
            prior = self.rows[0][index]
            self.rows[0][index] = bad
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.render()
            self.rows[0][index] = prior

    def test_summary(self):
        for field, bad in (("plate", "C"), ("tool", "probe"), ("experiment", "tray"),
                           ("duration_s", 4.1), ("trace_step_s", .01), ("hold_start_s", 4),
                           ("timestep_s", 50e-6), ("mujoco_version", "<img>"), ("qualified", 1),
                           ("max_change", -1), ("replay_identical", False), ("passed", False),
                           ("outcome", "held")):
            prior = self.summary[field]
            self.summary[field] = bad
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.render()
            self.summary[field] = prior

    def test_trace(self):
        self.trace(count=4700)
        with self.assertRaisesRegex(ValueError, "Incomplete deposit trajectory"):
            self.render()
        for bad in (("time_s", 4.229), ("tray_up_n", "inf"), ("groove_hits", 129), ("groove_hits", .5)):
            self.trace(bad=bad)
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.render()
