"""Render native measurements from synthetic CSVs without fetching the recording."""

import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud.extraction_report import BLADE_CHECKS, CHECKS, LIMIT_CHECKS, TRACE, render_report
from cloud.trials import SHALLOW, extraction_cases


class ExtractionReportTests(unittest.TestCase):
    def setUp(self):
        work = TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.run = Path(work.name) / ("art_" + "ab" * 16)
        self.run.mkdir()
        self.summary = dict(plate="A", tool="hook", experiment="flank", mujoco_version="4.2.0",
                            duration_s=.32, timestep_s=.00005, replay_identical=True, passed=True,
                            mesh_change=.0349, time_change=.001, phase_change=.054,
                            outcome="validated", private="not for display")
        self.trace = [[i/1000, 0, 0, 0, 0, .008, 0, 0] for i in range(321)]
        self.trace[170][1:5] = [.003, .002, .004, -.001]
        self.columns = CHECKS
        self.trials = [
            ["A", "hook", "flank", case, n, dt, .003, .002, .004, -.001, .006, 2e-6, 3e-6, 0, 0,
             1e-6, 0, 0, 0, 12e-6, 27e-6, -1, "none", 0, -1, -1, 0, 0, 0, 0, 1]
            for case, n, dt in [("nominal", 96, 50e-6), ("nominal", 192, 50e-6), ("nominal", 96, 25e-6),
                                ("half", 96, 50e-6), ("clear", 96, 50e-6), ("smooth", 96, 50e-6)]
        ]

    def render(self, tag="station-flank"):
        (self.run / "summary.json").write_text(json.dumps(self.summary), encoding="utf-8")
        for name, columns, rows in (("trajectory", TRACE, self.trace), ("validation", self.columns, self.trials)):
            with (self.run / f"{name}.csv").open("w", newline="", encoding="utf-8") as f:
                csv.writer(f).writerows([columns, *rows])
        return render_report(self.run, tag).read_text(encoding="utf-8")

    def blades(self, experiment, lift_ms=None):
        lift = experiment != "bend"
        self.columns = LIMIT_CHECKS if experiment in SHALLOW else BLADE_CHECKS
        self.summary.update(experiment=experiment, qualified=True)
        if lift_ms is not None:
            self.summary["lift_start_s"] = lift_ms / 1000
        duration_ms = (180 if lift_ms is None else lift_ms) + (220 if lift else 80)
        self.summary.update(duration_s=duration_ms / 1000, outcome="retained" if lift else "validated")
        frequency = 20 if lift else 1
        self.trace = [[i/(frequency*1000), 0, 0, 0, 0, .009, 19e-6, 0]
                      for i in range(duration_ms * frequency + 1)]
        template = self.trials[0][6:len(CHECKS)-2]
        self.trials = []
        for nodes, us, case in extraction_cases(experiment, "hook"):
            row = ["A", "hook", experiment, case, nodes, us / 1e6, *template]
            retained = int(lift and (case == "nominal" or experiment in SHALLOW))
            if retained:
                row[15:19] = [.0014, .0013, 100, 8e-5]
            beam = ([0] * 6 if case == "rigid"
                    else [195, 1.2e-6, 2.3e-6, 1.1e-6, 2e-6, 12.5e6])
            if experiment in SHALLOW:
                beam.insert(1, .5)
            self.trials.append([*row, 0, 0, 0, 0, *beam, 8.5e-6, retained, 0, 1])
        if experiment in SHALLOW:
            self.summary["recorded_case"] = self.trials[0][3]
            for key in ("mesh_change", "time_change", "phase_change"):
                self.summary.pop(key, None)

    def lift(self, tool="probe", experiment="lift", duration_ms=400):
        self.summary.update(experiment=experiment, tool=tool, outcome="slip", duration_s=duration_ms/1000)
        self.trace = [[i*50e-6, 0, 0, 0, 0, .009, 19e-6, 0] for i in range(20*duration_ms+1)]
        for row in self.trials:
            row[1:3] = [tool, experiment]
            if tool == "probe":
                row[7] = 0
            row[15:19] = [55e-6, 17e-6, 7, 38e-6]
            row[-7:-2] = [188.025, 188, .0002, -.00011, .0076]
        for case, nodes in (("inward", 96), ("outward", 96),
                            ("outward", 192) if tool == "probe" else ("vertical", 96)):
            self.trials.append([*self.trials[0][:3], case, nodes, *self.trials[0][5:]])

    def test_flank_signed_loads_and_external_player(self):
        page = self.render()
        url = f"https://github.com/xeroxandrew/o-ring/releases/download/station-flank/{self.run.name}.mp4"
        for text in (f'src="{url}"', f'href="{url}"', "Numerical screen · Passed", "Recorded trial · validated",
                     "3.49%", "320 ms", "<td>3</td><td>2</td><td>4</td><td>-1</td>", ">-1</text>",
                     "6 of 6 cases valid", "<td>12</td><td>27</td><td>—</td><td>none</td>"):
            self.assertIn(text, page)
        self.assertEqual(page.count("<polyline"), 5)
        self.assertNotIn("data:video/", page)
        self.assertNotIn("not for display", page)
        self.assertNotIn("Held lift", page)
        with self.assertRaises(ValueError):
            self.render("station-../unsafe")

    def test_no_retention_despite_passing_numerics(self):
        self.lift()
        page = self.render("station-lift")
        self.assertEqual(page.count("<polyline"), 4)
        for text in ("Numerical screen · Passed", "Recorded trial · slip", ">19</text>", "400 ms",
                     "<td>55</td><td>17</td><td>7</td><td>38</td>", "inward", "outward",
                     "<td>188.025</td><td>188</td><td>0.2</td><td>-0.11</td><td>7.6</td>",
                     'scope="row">outward</th><td>192</td><td>50</td>', "9 of 9 cases valid"):
            self.assertIn(text, page)
        self.trials.pop()
        with self.assertRaises(ValueError):
            self.render()

    def test_probe_replay_exposes_failed_offset(self):
        self.lift(experiment="replay")
        self.summary.update(passed=False)
        failed = self.trials[-2]
        failed[13] = 2
        failed[19:24] = [-1e-6, 5e-6, .17995, "left_terminal+rim_64", .014]
        failed[-2:] = [96, 0]
        page = self.render("station-replay")
        for text in ("previous pitch", "rigid contact / clearance", "8 of 9 cases valid", "outward (96 nodes, 50 µs)",
                     "<td>-1</td><td>5</td><td>179.95</td><td>left_terminal+rim_64</td><td>14</td>"):
            self.assertIn(text, page)
        failed[22] = "left_terminal/rim_64"
        self.assertIn("left_terminal/rim_64", self.render())

    def test_hook_vertical_pair_and_variable_hold(self):
        self.lift(tool="hook", duration_ms=530)
        page = self.render("station-roll")
        for text in ("from 180 to 430 ms", "holds until 530 ms", "rolls inward",
                     'scope="row">vertical</th><td>96</td><td>50</td>'):
            self.assertIn(text, page)
        self.trials[-1][3:5] = ["outward", 192]
        with self.assertRaises(ValueError):
            self.render()
        self.trials[-1][3:5] = ["vertical", 96]
        self.summary.update(experiment="replay")
        for row in self.trials:
            row[2] = "replay"
        with self.assertRaises(ValueError):
            self.render()

    def test_clip_rejects_vertical_control_instead_of_shallow_seating(self):
        self.summary["experiment"] = "seat"
        for row in self.trials:
            row[2] = "seat"
        self.assertIn("Passive hook seating", self.render())
        self.lift(tool="hook", experiment="clasp")
        with self.assertRaises(ValueError):
            self.render()
        self.trials[-1][3] = "shallow"
        self.assertIn("Both pads must stay loaded", self.render())

    def test_bend_measures_seating_without_claiming_a_lift(self):
        self.blades("bend")
        page = self.render("station-bend")
        for text in ("Blade compliance during seating", "Core qualification · Passed", "150–180 ms preload",
                     "<td>Rigid</td>", "soft", "stiff", "Peak stress<br>MPa",
                     "<td>1.2</td><td>2.3</td><td>1.1</td><td>2</td><td>12.5</td>"):
            self.assertIn(text, page)
        self.assertNotIn("Ascent and hold", page)
        self.assertNotIn("Retained", page)

    def test_longer_seating_preload(self):
        self.blades("bend", lift_ms=480)
        self.summary.update(finest_time_change=.018, smooth_time_change=.004, damping_ratio=1.)
        page = self.render("station-bend")
        self.assertIn("50 to 6.25 µs <strong>1.80%</strong>", page)
        self.assertIn("Frictionless, 50 to 12.5 µs <strong>0.40%</strong>", page)
        self.assertIn("Assumed modal damping ratio <strong>1</strong>", page)
        self.assertIn("560 ms simulated", page)
        self.assertEqual(page.count("450–480 ms preload"), 2)
        self.assertNotIn("150–180 ms", page)
        self.assertNotIn("Ascent and hold", page)

    def test_longer_lift_lead_in(self):
        self.blades("tolerance", lift_ms=480)
        page = self.render("station-tolerance")
        self.assertEqual(page.count("450–480 ms preload"), 2)
        self.assertNotIn("from 180", page)
        for text in ("700 ms simulated", "Plotted every 1 ms", "from 480 to 600 ms",
                     "holds until 700 ms", "from 480 ms through the hold", "from 480 ms onward"):
            self.assertIn(text, page)
        points = page.split('<polyline points="', 1)[1].split('"', 1)[0]
        self.assertEqual(len(points.split()), 701)

    def test_margin_uses_run_specific_preload(self):
        self.blades("margin", lift_ms=365)
        page = self.render("station-margin")
        self.assertIn("335–365 ms preload", page)
        self.assertIn("from 365 to 485 ms", page)
        self.summary["lift_start_s"] = .5
        with self.assertRaises(ValueError):
            self.render()

    def test_tolerance_separates_individual_retention_and_core_qualification(self):
        self.blades("tolerance")
        self.summary.update(qualified=False)
        self.trials[-1][-14:-10] = [-25, 18, -5, .5]
        page = self.render("station-tolerance")
        for text in ("Numerical screen · Passed", "Core qualification · Failed",
                     "Recorded trial · retained", "Both pads must stay loaded",
                     "<td>-25</td><td>18</td><td>-5</td><td>0.5</td>",
                     "<td>8.5</td><td>Yes</td>", "<td>8.5</td><td>No</td>"):
            self.assertIn(text, page)
        self.assertNotIn("nominal hook rolls", page)

    def test_margin_keeps_failures_and_signed_corrected_gap(self):
        self.blades("margin")
        self.summary.update(passed=False, qualified=False)
        failed = self.trials[-1]
        failed[-4:] = [-.35e-6, 0, 1024 + 2048, 0]
        page = self.render("station-margin")
        self.assertIn("excessive bend / shape margin", page)
        self.assertIn("<td>-0.35</td><td>No</td><td>Failed</td>", page)
        self.trials.pop()
        with self.assertRaises(ValueError):
            self.render()

    def test_shallow_reports_show_recorded_offset_and_slip(self):
        for experiment in SHALLOW:
            with self.subTest(experiment=experiment):
                self.blades(experiment, lift_ms=480)
                self.summary.update(qualified=False, outcome="temporary")
                first = self.trials[0]
                first[LIMIT_CHECKS.index("depth_um")] = -50
                first[LIMIT_CHECKS.index("slip_m")] = .000100419
                first[LIMIT_CHECKS.index("retained_ok")] = 0
                page = self.render("station-shallow")
                for text in (f"The video shows <strong>{first[3]}</strong>", "depth offset -50 µm",
                             "damping ratio 0.5", "Damping ratio</th>", "critical damping",
                             "Numerical screen · Passed", "Sweep qualification · Failed",
                             "Recorded trial · temporary", "100 µm", "<td>100.419</td><td>No</td>"):
                    self.assertIn(text, page)
                self.assertNotIn("nominal case", page)
                self.assertNotIn("Maximum changes", page)
                self.assertNotIn("half an edge", page)

    def test_damping_sweep_keeps_failed_numerics_visible(self):
        self.blades("damping", lift_ms=480)
        self.summary.update(passed=False, qualified=False)
        self.trials[-1][-3:] = [0, 128, 0]
        page = self.render("station-shallow")
        for text in ("Numerical screen · Failed", "Recorded trial · retained", "overlap",
                     "Sweep qualification · Failed", "Sensitivity to blade damping"):
            self.assertIn(text, page)

    def test_shallow_requires_matching_recording_and_finite_damping(self):
        self.blades("threshold", lift_ms=480)
        for value in (-1, "inf", "nan"):
            self.trials[0][LIMIT_CHECKS.index("damping_ratio")] = value
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.render()
        self.trials[0][LIMIT_CHECKS.index("damping_ratio")] = 1
        self.summary["recorded_case"] = "<script>"
        with self.assertRaises(ValueError):
            self.render()
        self.trials.reverse()
        self.summary["recorded_case"] = self.trials[0][3]
        with self.assertRaises(ValueError):
            self.render()

    def test_bend_schema_and_measurements(self):
        self.blades("bend")
        first = self.trials[0]
        self.summary["lift_start_s"] = .18
        for row, key, bad in ((self.summary, "qualified", 1), (first, 3, "unlisted"),
                              (self.summary, "lift_start_s", .015), (self.summary, "lift_start_s", None),
                              (self.summary, "lift_start_s", float("nan")),
                              (first, -2, 4096), (first, -3, 1), (first, -3, 2),
                              (first, -4, "nan"), (first, -5, -1), (first, -10, -1)):
            old, row[key] = row[key], bad
            with self.subTest(field=key, value=bad), self.assertRaises(ValueError):
                self.render()
            row[key] = old
        self.columns = CHECKS
        with self.assertRaises(ValueError):
            self.render()

    def test_native_failure_remains_visible(self):
        self.summary.update(phase_change=None, passed=False, outcome="invalid")
        self.trials[1][-1] = 0
        page = self.render()
        for text in ("Numerical screen · Failed", "undefined", 'class="Failed"><th scope="row">nominal'):
            self.assertIn(text, page)

    def test_malformed_inputs(self):
        trial = self.trials[0]
        for row, key, bad in ((self.summary, "plate", "C"), (self.summary, "tool", "probe"),
                              (self.summary, "experiment", "<script>"), (self.summary, "outcome", "<img>"),
                              (self.summary, "passed", 1), (self.summary, "mesh_change", float("inf")),
                              (trial, 0, "B"), (trial, 3, "half"), (trial, 6, "nan"),
                              (trial, 13, -1), (trial, 14, 1.5), (trial, -1, "true"),
                              (trial, 22, "<script>"), (trial, 22, "surface/../unsafe"),
                              (trial, 21, -.01), (trial, 24, 321), (trial, 25, -2), (trial, 27, "nan"),
                              (self.trace[19], 0, .018), (self.trace[54], 3, "inf")):
            old, row[key] = row[key], bad
            with self.subTest(field=key, value=bad), self.assertRaises(ValueError):
                self.render()
            row[key] = old

    def test_missing_rows(self):
        for rows in (self.trace, self.trials):
            last = rows.pop()
            with self.assertRaises(ValueError):
                self.render()
            rows.append(last)
