"""Synthetic native capture outputs, with no network or physics dependency."""

import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud.capture_report import CHECKS, TRACE, render_report
from cloud.trials import extraction_cases


class CaptureReportTests(unittest.TestCase):
    def setUp(self):
        work = TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.run = Path(work.name) / ("art_" + "ab" * 16)
        self.run.mkdir()
        self.summary = dict(tool="hook", mujoco_version="4.2.0", duration_s=1.1, hold_start_s=1.,
                            timestep_s=50e-6, replay_identical=True, passed=True, qualified=True,
                            max_change=None, outcome="captured", private="not for display")
        self.make_trials("A", "capture")

    def make_trials(self, plate, experiment):
        self.summary.update(plate=plate, experiment=experiment)
        self.trials = []
        for nodes, step, case in extraction_cases(experiment, "hook"):
            control = case in ("open", "smooth")
            shallow = 35 if case in ("limit", "edge", "limit_half", "edge_half", "inward") else 0
            radial = {"edge": 50, "edge_half": 50, "inward": -50}.get(case, 0)
            target = {"open": 3100, "lower": 800, "higher": 1000}.get(case, 900)
            self.trials.append([
                plate, "hook", experiment, case, nodes, step / 1e6, shallow, radial, target, .0013,
                22e-6, .0014, .016, 900, -1 if control else 812.5, 0 if control else 87.5,
                .003, .004, .00075, 0, .0012, 66e-6, 9e-6, 24e-6, 4e-6, 2e-6, .021, 3e-6,
                .0011, 845.125, "receiver", 0, "none", 0, 1, int(not control)])

    def write_trace(self, bad=None):
        with (self.run / "trajectory.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(TRACE)
            for i in range(22001):
                writer.writerow([bad if i == 19 and bad is not None else i / 20000, *([0] * 11)])

    def render(self, tag="station-capture", columns=CHECKS):
        (self.run / "summary.json").write_text(json.dumps(self.summary), encoding="utf-8")
        with (self.run / "validation.csv").open("w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows([columns, *self.trials])
        return render_report(self.run, tag).read_text(encoding="utf-8")

    def test_capture(self):
        self.write_trace()
        html = self.render()
        self.assertEqual(html.count(f"/station-capture/{self.run.name}.mp4"), 2)
        self.assertNotIn("data:video", html)
        self.assertNotIn("<script", html)
        self.assertNotIn("not for display", html)
        self.assertIn("script-src 'none'", html)
        self.assertEqual(html.count('<tr class="Valid">'), 4 * 10)
        self.assertEqual(html.count("<svg"), 3)
        self.assertIn("Nominal · captured", html)
        self.assertIn("Qualification · Passed", html)
        self.assertIn("1000 to 1100 ms", html)
        self.assertIn("145 µm", html)
        self.assertIn("900 µm above the initial ring center", html)
        self.assertIn("Lower and higher", html)
        self.assertIn("three controls use 12.5 µs steps", html)
        self.assertIn("35 µs response for plate contact", html)
        self.assertIn("nominal</th><td>96</td><td>12.5</td>", html)
        self.assertIn("<td>4</td><td>845.125</td><td>receiver</td>", html)
        self.assertIn("<td>—</td><td>900</td>", html)
        self.assertIn("<td>812.5</td><td>900</td><td>87.5</td><td>1200</td><td>66</td>", html)
        self.assertIn("<td>3</td><td>4</td><td>0.75</td>", html)
        self.assertIn("<td>2.100%</td>", html)
        with self.assertRaises(ValueError):
            self.render(tag="station-../invalid")

    def test_refinement_and_faults(self):
        self.write_trace()
        self.make_trials("B", "handoff")
        self.summary.update(passed=False, qualified=False, max_change=.135, outcome="invalid")
        self.trials[0][-4:] = ["plate+outer", 517, 0, 0]
        html = self.render()
        self.assertIn("Plate B", html)
        self.assertIn("Nominal · invalid", html)
        self.assertIn("Qualification · Failed", html)
        self.assertIn("13.50%", html)
        self.assertIn("slide stop, plate or tool strike, premature receiver load", html)
        self.assertEqual(html.count('<tr class="Failed">'), 4)
        self.assertEqual(html.count('<tr class="Valid">'), 4 * 15)
        self.assertIn("nominal</th><td>96</td><td>6.25</td>", html)
        self.assertIn("three controls use 6.25 µs steps", html)
        self.assertIn("half-edge", html)
        self.assertNotIn("Lower and higher", html)

    def test_timing(self):
        self.write_trace()
        self.make_trials("A", "timing")
        self.summary.update(max_change=.014)
        html = self.render()
        self.assertEqual(html.count('<tr class="Valid">'), 4 * 9)
        self.assertIn("Handoff timestep sensitivity", html)
        self.assertIn("50, 12.5 and 6.25 µs", html)
        self.assertIn("1.40%", html)
        self.assertNotIn("three controls", html)
        self.assertNotIn("Supported repeats", html)
        self.assertNotIn("half-edge", html)

    def test_peak_surfaces(self):
        self.write_trace()
        peak = CHECKS.index("peak_ms")
        self.assertEqual(CHECKS[peak-1:peak+3],
                         ["transfer_min_m", "peak_ms", "peak_surface", "plate_steps"])
        self.trials[0][CHECKS.index("overlap_m")] = 0
        self.trials[0][peak:peak+2] = [-1, "none"]
        surfaces = ("floor", "wall", "picker", "receiver", "rigid", "other")
        for row, surface in zip(self.trials[1:], surfaces):
            row[peak+1] = surface
        html = self.render()
        self.assertIn("<td>0</td><td>—</td><td>none</td>", html)
        for surface in surfaces:
            self.assertIn(f"<td>845.125</td><td>{surface}</td>", html)

    def test_valid_miss(self):
        self.write_trace()
        self.summary.update(qualified=False, outcome="miss")
        self.trials[0][-1] = 0
        html = self.render()
        self.assertIn("Nominal · miss", html)
        self.assertIn("Numerical checks · Passed", html)
        self.assertIn("Qualification · Failed", html)

    def test_summary(self):
        for key, bad in (("plate", "C"), ("tool", "probe"), ("experiment", "lift"),
                         ("mujoco_version", "<script>"), ("duration_s", 1.2),
                         ("hold_start_s", float("nan")), ("timestep_s", .001),
                         ("passed", 1), ("replay_identical", "true"), ("qualified", None),
                         ("outcome", "miss"), ("outcome", "retained"), ("max_change", -1)):
            original = self.summary[key]
            self.summary[key] = bad
            with self.subTest(key=key, bad=bad), self.assertRaises(ValueError):
                self.render()
            self.summary[key] = original

    def test_trials(self):
        for key, bad in (("plate", "B"), ("case", "smooth"), ("rigid_pair", "<img>"),
                         ("left_release_ms", -2), ("right_load_ms", 1101), ("shared_ms", -1),
                         ("peak_ms", 1101), ("peak_ms", -1), ("peak_ms", "nan"),
                         ("peak_surface", "none"), ("peak_surface", "<script>"),
                         ("faults", 1024), ("plate_steps", .5), ("slip_m", "inf"),
                         ("valid", 0), ("captured", 2)):
            i = CHECKS.index(key)
            original = self.trials[0][i]
            self.trials[0][i] = bad
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.render()
            self.trials[0][i] = original
        with self.assertRaises(ValueError):
            self.render(columns=CHECKS[:-1])
        self.trials.pop()
        with self.assertRaisesRegex(ValueError, "Incomplete capture"):
            self.render()
        self.trials.append(self.trials[0])
        with self.assertRaisesRegex(ValueError, "duplicate"):
            self.render()

    def test_trace(self):
        self.write_trace(bad=.0009)
        with self.assertRaisesRegex(ValueError, "Incomplete trajectory"):
            self.render()
        (self.run / "trajectory.csv").write_text("time_s,unknown\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "column names"):
            self.render()
