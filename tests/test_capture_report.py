"""Synthetic native capture outputs, with no network or physics dependency."""

import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud.capture_report import CHECKS, RELEASE, TRACE, render_report
from cloud.trials import extraction_cases


class CaptureReportTests(unittest.TestCase):
    def setUp(self):
        work = TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.run = Path(work.name) / ("art_" + "ab" * 16)
        self.run.mkdir()
        self.summary = dict(tool="hook", mujoco_version="4.2.0", duration_s=1.1, hold_start_s=1.,
                            trace_step_s=50e-6, replay_identical=True, passed=True, qualified=True,
                            max_change=.025, baseline_change=None, private="not for display")
        self.make_trials("A", "capture")

    def make_trials(self, plate, experiment):
        slipout = experiment == "slipout"
        self.summary.update(plate=plate, experiment=experiment, timestep_s=12.5e-6 if slipout else 25e-6,
                            outcome="miss" if slipout else "captured")
        self.trials = []
        for nodes, step, case in extraction_cases(experiment, "hook"):
            control = case in ("open", "smooth")
            shallow = 35 if case in ("limit", "edge", "limit_half", "edge_half", "inward") else 0
            radial = {"edge": 50, "edge_half": 50, "inward": -50}.get(case, 0)
            target = {"open": 3100, "lower": 800, "higher": 1000}.get(case, 950)
            pad = [4000, 300, 40] if case == "legacy" else [8000, 150, 40]
            self.trials.append([
                plate, "hook", experiment, case, nodes, step / 1e6, shallow, radial, target, *pad, .0013,
                22e-6, .0014, .016, 900, -1 if control else 812.5, 0 if control else 87.5,
                .003, .004, .00075, 0, .0012, 66e-6, 9e-6, 24e-6, 4e-6, 2e-6, .021, 3e-6,
                .0011, 845.125, "receiver", 0, "none", 0, 1, int(not control)])

    def write_trace(self, bad=None):
        with (self.run / "trajectory.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(TRACE)
            for i in range(22001):
                writer.writerow([bad if i == 19 and bad is not None else i / 20000, *([0] * 11)])

    def write_release(self):
        with (self.run / "release.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(RELEASE)
            for trial in self.trials:
                case, dt = trial[3], trial[5]
                if trial[2] != "slipout" and case not in ("smooth", "open", "supported"):
                    continue
                for i in range(1 + round(.09/dt)):
                    writer.writerow([case, .85 + i*dt, -.012, .015, 3e-6, 2e-6, .003, .004])

    def render(self, tag="station-capture", columns=CHECKS):
        (self.run / "summary.json").write_text(json.dumps(self.summary), encoding="utf-8")
        with (self.run / "validation.csv").open("w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows([columns, *self.trials])
        return render_report(self.run, tag).read_text(encoding="utf-8")

    def test_capture(self):
        self.write_trace()
        self.write_release()
        html = self.render()
        self.assertEqual(html.count(f"/station-capture/{self.run.name}.mp4"), 2)
        self.assertNotIn("data:video", html)
        self.assertNotIn("<script", html)
        self.assertNotIn("not for display", html)
        self.assertIn("script-src 'none'", html)
        self.assertEqual(html.count('<tr class="Valid">'), 4 * 10)
        self.assertEqual(html.count("<svg"), 6)
        self.assertIn("Nominal · captured", html)
        self.assertIn("96 nodes · 25 µs steps", html)
        self.assertIn("Trajectory recorded every 50 µs", html)
        self.assertIn("Slide velocity · mm/s", html)
        self.assertIn("Penetration · µm", html)
        self.assertIn("Peak receiver penetration was 3 µm", html)
        self.assertIn("Normal force · mN", html)
        self.assertIn("<td>8000</td><td>150</td><td>40</td>", html)
        self.assertIn("Qualification · Passed", html)
        self.assertIn("1000 to 1100 ms", html)
        self.assertIn("145 µm", html)
        self.assertIn("950 µm above the initial ring center", html)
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
        self.write_release()
        self.summary.update(passed=False, qualified=False, max_change=.135, outcome="invalid")
        self.trials[0][-4:] = ["plate+outer", 517, 0, 0]
        html = self.render()
        self.assertIn("Plate B", html)
        self.assertIn("Nominal · invalid", html)
        self.assertIn("Qualification · Failed", html)
        self.assertIn("13.50%", html)
        self.assertIn("slide stop, plate or tool strike, premature receiver load", html)
        self.assertEqual(html.count('<tr class="Failed">'), 4)
        self.assertEqual(html.count('<tr class="Valid">'), 4 * 12)
        self.assertIn("nominal</th><td>96</td><td>6.25</td>", html)
        self.assertIn("three controls use 6.25 µs steps", html)
        self.assertIn("half-edge", html)
        self.assertNotIn("Lower and higher", html)

    def test_timing(self):
        self.write_trace()
        self.make_trials("A", "timing")
        self.summary.update(max_change=.014, baseline_change=.17)
        html = self.render()
        self.assertEqual(html.count('<tr class="Valid">'), 4 * 12)
        self.assertIn("Handoff timestep sensitivity", html)
        self.assertIn("25, 12.5 and 6.25 µs", html)
        self.assertIn("50 µs trials still need valid transfers", html)
        self.assertIn("17.00%", html)
        self.assertIn("1.40%", html)
        self.assertEqual(html.count("<svg"), 3)
        self.assertNotIn("three controls", html)
        self.assertNotIn("Supported repeats", html)
        self.assertNotIn("half-edge", html)

    def test_finest(self):
        self.write_trace()
        self.make_trials("B", "finest")
        html = self.render()
        self.assertEqual(html.count('<tr class="Valid">'), 4 * 9)
        self.assertIn("25, 6.25 and 3.125 µs", html)
        self.assertNotIn("Receiver contact during release", html)

    def test_slipout(self):
        self.write_trace()
        self.make_trials("B", "slipout")
        self.write_release()
        self.trials[1][-3:] = [16, 0, 0]
        html = self.render()
        self.assertIn("Smooth · miss", html)
        self.assertIn("96 nodes · 12.5 µs steps", html)
        self.assertIn("Qualification · Passed", html)
        self.assertEqual(html.count('<tr class="Valid">'), 4 * 10)
        self.assertEqual(html.count('<tr class="Failed">'), 4)
        self.assertEqual(html.count("<svg"), 9)
        self.assertIn("Legacy · rejected setting", html)
        self.assertIn("<td>4000</td><td>300</td><td>40</td>", html)

    def test_release_validation(self):
        self.write_trace()
        with self.assertRaisesRegex(ValueError, "Missing release"):
            self.render()
        path = self.run / "release.csv"
        with path.open("w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerow(["case"])
        with self.assertRaisesRegex(ValueError, "column names"):
            self.render()
        sample = ["smooth", .85, .1, -.1, 0, 0, 0, 0]
        for rows, error in (([sample], "Incomplete release"), ([sample, sample], "release time"),
                            ([["unknown", *sample[1:]]], "Unexpected release"),
                            ([[*sample[:4], -.001, 0, 0, 0]], "contact measurement"),
                            ([[*sample[:-1], "nan"]], "Nonfinite")):
            with self.subTest(error=error):
                with path.open("w", newline="", encoding="utf-8") as f:
                    csv.writer(f).writerows([RELEASE, *rows])
                with self.assertRaisesRegex(ValueError, error):
                    self.render()

    def test_peak_surfaces(self):
        self.write_trace()
        self.write_release()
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
        self.write_release()
        self.summary.update(qualified=False, outcome="miss")
        self.trials[0][-1] = 0
        html = self.render()
        self.assertIn("Nominal · miss", html)
        self.assertIn("Numerical checks · Passed", html)
        self.assertIn("Qualification · Failed", html)

    def test_summary(self):
        for key, bad in (("plate", "C"), ("tool", "probe"), ("experiment", "lift"),
                         ("mujoco_version", "<script>"), ("duration_s", 1.2),
                         ("hold_start_s", float("nan")), ("timestep_s", 50e-6),
                         ("trace_step_s", 25e-6), ("baseline_change", -1),
                         ("passed", 1), ("replay_identical", "true"), ("qualified", None),
                         ("outcome", "miss"), ("outcome", "retained"), ("max_change", -1),
                         ("max_change", None), ("max_change", .1)):
            original = self.summary[key]
            self.summary[key] = bad
            with self.subTest(key=key, bad=bad), self.assertRaises(ValueError):
                self.render()
            self.summary[key] = original

    def test_trials(self):
        for key, bad in (("plate", "B"), ("case", "smooth"), ("rigid_pair", "<img>"),
                         ("pad_n_m", -1), ("pad_tau_us", 0), ("release_ms", 0),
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
