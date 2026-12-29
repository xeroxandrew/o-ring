"""Offline report tests with deliberately tiny synthetic input fixtures."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud.report import render_report


class ReportTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        self.summary = {
            "schema_version": 1,
            "experiment": "sphere_drop",
            "mujoco_version": "1.2.3",
            "passed": True,
            "steps": 4,
            "timestep_s": 0.1,
            "duration_s": 0.4,
            "gravity_m_s2": 2,
            "initial_height_m": 0.05,
            "sphere_radius_m": 0.01,
            "expected_contact_s": 0.2,
            "first_contact_s": 0.2,
            "max_freefall_error_m": 0.000012,
            "max_penetration_m": 0.00025,
            "final_height_m": 0.01,
            "final_speed_m_s": 0,
        }
        self.csv = (
            "time_s,height_m,velocity_m_s,contact_count\n"
            "0,0.05,0,0\n"
            "0.1,0.04,-0.2,0\n"
            "0.2,0.00975,-0.4,1\n"
            "0.3,0.01,0,1\n"
            "0.4,0.01,0,1\n"
        )

    def render(self):
        (self.path / "summary.json").write_text(json.dumps(self.summary), encoding="utf-8")
        (self.path / "trajectory.csv").write_text(self.csv, encoding="utf-8")
        output = render_report(self.path)
        self.assertEqual(output, self.path / "report.html")
        return output.read_text(encoding="utf-8")

    def test_self_contained_replay(self):
        self.summary["unexpected"] = "private metadata"
        page = self.render()
        self.assertIn("C++ checks · Passed", page)
        self.assertIn("12.00 µm", page)
        self.assertIn("250.00 µm", page)
        self.assertIn("200.000 ms", page)
        self.assertIn("contactIndex = 2", page)
        self.assertIn("[0.2,0.00975,-0.4,1]", page)
        self.assertNotIn("private metadata", page)
        self.assertNotIn("http", page.replace("http-equiv", ""))
        self.assertNotIn(str(self.path), page)
        self.assertEqual(page, self.render())

    def test_no_contact_failure(self):
        self.summary.update(passed=False, first_contact_s=-1)
        self.csv = self.csv.replace(",1\n", ",0\n")
        page = self.render()
        self.assertIn("C++ checks · Failed", page)
        self.assertIn("No contact", page)
        self.assertIn("contactIndex = -1", page)

    def test_rejects_unsafe_or_mismatched_summary(self):
        for key, value in (
            ("steps", 7), ("passed", "false"), ("mujoco_version", "</script>"),
            ("first_contact_s", 0.1), ("final_speed_m_s", 10),
            ("duration_s", 0.9), ("max_penetration_m", float("inf")),
        ):
            with self.subTest(key=key):
                original = self.summary[key]
                self.summary[key] = value
                with self.assertRaises(ValueError):
                    self.render()
                self.summary[key] = original
        self.assertFalse((self.path / "report.html").exists())

    def test_rejects_bad_trace(self):
        original = self.csv
        for invalid in (
            original.replace("time_s", "time"),
            original.replace("-0.2", "nan"),
            original.replace("0.1,", "0.0,"),
            original.replace("0.4,0.01,0,1\n", ""),
        ):
            with self.subTest(csv=invalid):
                self.csv = invalid
                with self.assertRaises(ValueError):
                    self.render()
        self.assertFalse((self.path / "report.html").exists())
