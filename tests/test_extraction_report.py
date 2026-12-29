"""Render native measurements from synthetic CSVs without fetching the recording."""

import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud.extraction_report import CHECKS, TRACE, render_report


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
        self.trials = [
            ["A", "hook", "flank", case, n, dt, .003, .002, .004, -.001, .006, 2e-6, 3e-6, 0, 0,
             1e-6, 0, 0, 0, 1]
            for case, n, dt in [("nominal", 96, 50e-6), ("nominal", 192, 50e-6), ("nominal", 96, 25e-6),
                                ("half", 96, 50e-6), ("clear", 96, 50e-6), ("smooth", 96, 50e-6)]
        ]

    def render(self, tag="station-flank"):
        (self.run / "summary.json").write_text(json.dumps(self.summary), encoding="utf-8")
        for name, columns, rows in (("trajectory", TRACE, self.trace), ("validation", CHECKS, self.trials)):
            with (self.run / f"{name}.csv").open("w", newline="", encoding="utf-8") as f:
                csv.writer(f).writerows([columns, *rows])
        return render_report(self.run, tag).read_text(encoding="utf-8")

    def test_flank_signed_loads_and_external_player(self):
        page = self.render()
        url = f"https://github.com/xeroxandrew/o-ring/releases/download/station-flank/{self.run.name}.mp4"
        for text in (f'src="{url}"', f'href="{url}"', "Numerical screen · Passed", "Recorded trial · validated",
                     "3.49%", "320 ms", "<td>3</td><td>2</td><td>4</td><td>-1</td>", ">-1</text>"):
            self.assertIn(text, page)
        self.assertEqual(page.count("<polyline"), 5)
        self.assertNotIn("data:video/", page)
        self.assertNotIn("not for display", page)
        self.assertNotIn("Held lift", page)
        with self.assertRaises(ValueError):
            self.render("station-../unsafe")

    def test_no_retention_despite_passing_numerics(self):
        self.summary.update(experiment="lift", tool="probe", outcome="slip", duration_s=.4)
        self.trace.extend([i/1000, 0, 0, 0, 0, .009, 19e-6, 0] for i in range(321, 401))
        for row in self.trials:
            row[1:3] = ["probe", "lift"]
            row[7] = 0
            row[-5:-1] = [55e-6, 17e-6, 7, 38e-6]
        self.trials.extend([*self.trials[0][:3], case, *self.trials[0][4:]] for case in ("inward", "outward"))
        page = self.render("station-lift")
        self.assertEqual(page.count("<polyline"), 4)
        for text in ("Numerical screen · Passed", "Recorded trial · slip", ">19</text>", "400 ms",
                     "<td>55</td><td>17</td><td>7</td><td>38</td>", "inward", "outward"):
            self.assertIn(text, page)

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
