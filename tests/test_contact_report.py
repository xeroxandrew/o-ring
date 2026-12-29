"""Synthetic traces and numeric flags. No movie or remote requests."""

import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud.contact_report import CONTACT, FRICTION, SQUEEZE, TRACE, render_report


class ContactReportTests(unittest.TestCase):
    def setUp(self):
        work = TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.run = Path(work.name) / ("art_" + "cd" * 16)
        self.run.mkdir()
        self.summary = dict(plate="B", tool="probe", mujoco_version="4.2.0", duration_s=.32,
                            timestep_s=.00005, replay_identical=True, private="omit me")
        self.trace = [[i/1000, 0, 0, 0, 0, 0, 0, 0] for i in range(321)]
        self.contact = ["B", "probe", "nominal", 96, .00005, 45, 100, 0, .0024, .001,
                        .0003, -.000022, .00012, .00001, .000003, .014, .000007,
                        -1, 0, 0, 215.75, 0, 2, 1]
        self.friction = ["B", 48, .0001, .45, .8, .00065, .068, .001, .45, .000002, 1]
        self.squeeze = ["B", 192, .000025, .012, .0002, .00019, .000001, -.000002, .01, 7, 0, 0, 1]
        self.tables = dict(trajectory=[TRACE, *self.trace], contact=[CONTACT, self.contact],
                           friction=[FRICTION, self.friction], squeeze=[SQUEEZE, self.squeeze])

    def render(self, tag="station-contact"):
        (self.run / "summary.json").write_text(json.dumps(self.summary), encoding="utf-8")
        for name, rows in self.tables.items():
            with (self.run / f"{name}.csv").open("w", newline="", encoding="utf-8") as f:
                csv.writer(f).writerows(rows)
        return render_report(self.run, tag).read_text(encoding="utf-8")

    def test_native_sweep_failure_survives_render(self):
        self.summary["sweep"] = dict(passed=False, failed_rows=2, mesh_change=.13,
                                     time_change=None, phase_change=.001)
        page = self.render()
        self.assertIn("Numerical screen · Failed", page)
        self.assertIn("13.00% on mesh", page)
        self.assertIn("undefined on timestep", page)

    def test_gaps_are_distinct_from_late_loading(self):
        self.assertIn("<td>—</td><td>0</td><td>0</td><td>215.750</td>", self.render())
        self.contact[-7:] = [130.025, 3, 5, 300.05, 2, 4, 0]
        page = self.render()
        self.assertIn("<td>130.025</td><td>3</td><td>5</td><td>300.050</td><td>2</td><td>4</td>", page)
        self.assertIn("First gap", page)
        self.assertIn("After withdrawal", page)

    def test_patch_diagnostics_are_bounded_by_the_slide(self):
        self.summary.update(slide_shared_steps=153, slide_transfers=2,
                            sweep=dict(passed=True, failed_rows=0, mesh_change=.02,
                                       time_change=.01, phase_change=.04))
        self.assertIn("153 of 1200 steps", self.render())
        self.summary["slide_shared_steps"] = 1201
        with self.assertRaises(ValueError):
            self.render()

    def test_legacy_contact_table_has_no_inferred_gaps(self):
        self.tables["contact"] = [[*row[:-7], row[-1]] for row in self.tables["contact"]]
        page = self.render()
        self.assertIn("Contact<br>ms", page)
        self.assertNotIn("First gap", page)

    def test_github_player_and_charts(self):
        self.trace[160][1:3] = [.003, -.001]
        self.trace[160][5:7] = [.00016, .000002]
        page = self.render()
        url = f"https://github.com/xeroxandrew/o-ring/releases/download/station-contact/{self.run.name}.mp4"
        for text in (f'src="{url}"', f'href="{url}"', "5× slow motion", "video.currentTime/1.6",
                     "Normal", "Tangential", "Deflection", "Overlap", ">3</text>", ">160</text>"):
            self.assertIn(text, page)
        self.assertEqual(page.count("<polyline"), 4)
        self.assertNotIn("data:video/", page)
        self.assertNotIn("omit me", page)
        self.assertEqual(self.render(), page)
        with self.assertRaises(ValueError):
            self.render("station-../unsafe")

    def test_numerical_flags_and_units(self):
        self.summary["replay_identical"] = False
        self.friction[-1] = self.squeeze[-1] = 0
        for case in ("half", "angle", "smooth", "clear"):
            self.tables["contact"].append([*self.contact[:2], case, *self.contact[3:]])
        self.contact[-1] = 0
        page = self.render()
        self.assertEqual(page.count("<table "), 3)
        self.assertEqual(page.count(">Failed<"), 3)
        self.assertEqual(page.count(">Valid<"), 4)
        self.assertIn("Numerical failures · 1 of 5", page)
        self.assertIn("mismatch", page)
        for value in ("2.4", "-22", "120", "1.4", "650", "68", "190", "-2", "25"):
            self.assertIn(f"<td>{value}</td>", page)
        self.assertNotIn("nan", page.lower())

    def test_malformed_or_mismatched_data(self):
        for obj, key, bad in ((self.summary, "plate", "C"), (self.summary, "tool", "<script>"),
                              (self.summary, "duration_s", 1.6), (self.summary, "replay_identical", 1),
                              (self.contact, 1, "hook"), (self.contact, 2, "<script>"),
                              (self.contact, -7, -2), (self.contact, -6, 3.5), (self.contact, -2, -1),
                              (self.friction, -1, "true"), (self.squeeze, 0, "A"),
                              (self.squeeze, -2, "inf"), (self.trace[100], 0, .099),
                              (self.trace[5], 7, "nan")):
            old, obj[key] = obj[key], bad
            with self.subTest(field=key, value=bad), self.assertRaises(ValueError):
                self.render()
            obj[key] = old

    def test_missing_rows(self):
        for name, rows in self.tables.items():
            last = rows.pop()
            with self.subTest(table=name), self.assertRaises(ValueError):
                self.render()
            rows.append(last)
