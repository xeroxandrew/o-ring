"""Only synthetic measurements and MP4 header bytes are used in these tests."""

import base64
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud.station_report import CHECKS, TRACE, render_report


class StationReportTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.run = Path(tmp.name)
        self.summary = dict(plate="A", tool="hook", mujoco_version="4.2.0", duration_s=1.5,
                            timestep_s=0.0001, replay_identical=True, private="omit me",
                            arms=dict(passed=True, final_error_m=.001, travel_m=.1,
                                      peak_joint_speed_rad_s=.5, arm_contact_steps=0,
                                      peak_arm_contact_n=0, left_open=.45, right_open=.45,
                                      max_finger_mismatch_m=.0001))
        self.trace = [[t, *([.5] * 14), *([.4] * 14), .007] for t in (0, 1, 1.5)]
        self.check = ["B", 48, .00005, .0065, .00012, .00001, .0001, .000001, .0001, 12, 1]
        self.movie = b"\x00\x00\x00\x18ftypisom"

    def render(self):
        (self.run / "summary.json").write_text(json.dumps(self.summary), encoding="utf-8")
        (self.run / "views.mp4").write_bytes(self.movie)
        for name, rows in (("trajectory", [TRACE, *self.trace]), ("validation", [CHECKS, self.check])):
            with (self.run / f"{name}.csv").open("w", newline="", encoding="utf-8") as f:
                csv.writer(f).writerows(rows)
        return render_report(self.run).read_text(encoding="utf-8")

    def test_offline_report(self):
        html = self.render()
        self.assertIn("data:video/mp4;base64," + base64.b64encode(self.movie).decode(), html)
        self.assertNotIn("omit me", html)
        self.assertNotIn("https://", html)
        self.assertEqual(html.count("<polyline"), 4)
        self.assertIn("1.000 mm", html)
        self.assertIn("<td>120.00</td>", html)
        self.assertIn("7.0000 mm", html)
        self.assertEqual(self.render(), html)

    def test_failed_checks_are_visible(self):
        self.summary["replay_identical"] = self.summary["arms"]["passed"] = False
        self.check[-1] = 0
        page = self.render()
        for value in (">Failed<", ">Invalid<", "Replay · mismatch"):
            self.assertIn(value, page)

    def test_malformed_inputs(self):
        for obj, key, bad in ((self.summary, "tool", "<script>"), (self.summary, "plate", "C"),
                              (self.trace[1], 2, "nan"), (self.trace[-1], 0, 1.2),
                              (self.check, -2, "<script>"), (self.check, -1, "maybe")):
            old, obj[key] = obj[key], bad
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.render()
            obj[key] = old
        self.movie = b"invalid"
        with self.assertRaises(ValueError):
            self.render()
