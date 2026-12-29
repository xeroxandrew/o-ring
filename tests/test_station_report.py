"""Only synthetic measurements and MP4 header bytes are used in these tests."""

import base64
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud.station_report import CHECKS, TRACE, detach_video, player, render_report


class StationReportTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.run = Path(tmp.name) / ("art_" + "a1" * 16)
        self.run.mkdir()
        self.summary = dict(plate="A", tool="hook", mujoco_version="4.2.0", duration_s=1.5,
                            timestep_s=0.0001, replay_identical=True, private="omit me",
                            arms=dict(passed=True, final_error_m=.001, travel_m=.1,
                                      hold_error_m=.000032, tip_error_m=.000009, hold_samples=1001,
                                      peak_joint_speed_rad_s=.5, arm_contact_steps=0,
                                      peak_arm_contact_n=0, left_open=.45, right_open=.45,
                                      max_finger_mismatch_m=.0001))
        self.trace = [[t/100, *([.5] * 14), *([.4] * 14), .007] for t in range(151)]
        self.checks = [[p, n, dt, .0065, .00012, .00001, .0001, .000001, .0001, 12, 1]
                       for p in "AB" for n in (48, 96, 192) for dt in (.0001, .00005, .000025)]
        self.check = self.checks[0]

    def render(self):
        (self.run / "summary.json").write_text(json.dumps(self.summary), encoding="utf-8")
        for name, rows in (("trajectory", [TRACE, *self.trace]), ("validation", [CHECKS, *self.checks])):
            with (self.run / f"{name}.csv").open("w", newline="", encoding="utf-8") as f:
                csv.writer(f).writerows(rows)
        return render_report(self.run).read_text(encoding="utf-8")

    def test_report_without_local_movie(self):
        html = self.render()
        url = f"https://github.com/xeroxandrew/o-ring/releases/download/station-v1/{self.run.name}.mp4"
        self.assertIn(f'src="{url}"', html)
        self.assertIn(f'href="{url}" rel="noreferrer"', html)
        self.assertIn('name="referrer" content="no-referrer"', html)
        self.assertIn("https://release-assets.githubusercontent.com;", html)
        self.assertNotIn("data:video/", html)
        self.assertNotIn("media-src data:", html)
        self.assertNotIn("omit me", html)
        self.assertIn("video.onplay=cursor", html)
        self.assertEqual(html.count("<polyline"), 4)
        self.assertIn("1000.00 µm", html)
        self.assertIn("32.00 µm at the grasp sites and 9.00 µm at the tool tip", html)
        self.assertIn("<td>120.00</td>", html)
        self.assertIn("7.0000 mm", html)
        self.assertEqual(self.render(), html)

    def test_failed_checks_are_visible(self):
        self.summary["replay_identical"] = self.summary["arms"]["passed"] = False
        self.check[-1] = 0
        page = self.render()
        for value in (">Failed<", ">Invalid<", "after reset · mismatch", "Invalid sweep"):
            self.assertIn(value, page)

    def test_compare_one_variable_at_a_time(self):
        for row in self.checks:
            row[4] *= (1.02 if row[1] == 96 else 1) * (1.03 if row[2] == .00005 else 1)
        page = self.render()
        self.assertIn("2.00% from 96 to 192", page)
        self.assertIn("3.00% from 50 to 25", page)

    def test_missing_and_duplicate_cases(self):
        self.summary["arms"]["hold_samples"] -= 1
        with self.assertRaises(ValueError):
            self.render()
        self.summary["arms"]["hold_samples"] += 1
        self.checks.pop()
        with self.assertRaises(ValueError):
            self.render()
        self.checks.append(self.check)
        with self.assertRaises(ValueError):
            self.render()

    def test_malformed_inputs(self):
        for obj, key, bad in ((self.summary, "tool", "<script>"), (self.summary, "plate", "C"),
                              (self.trace[1], 2, "nan"), (self.trace[-1], 0, 1.2),
                              (self.check, -2, "<script>"), (self.check, -1, "maybe")):
            old, obj[key] = obj[key], bad
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.render()
            obj[key] = old

    def test_release_name_validation(self):
        for key in (None, "../clip", "art_" + "A"*32, "art_" + "0"*31, self.run.name + ".mp4"):
            with self.subTest(key=key), self.assertRaises(ValueError):
                player(key)
        for tag in (None, "v1", "station-A", "station-../", "station--", "station-" + "a"*49):
            with self.subTest(tag=tag), self.assertRaises(ValueError):
                player(self.run.name, tag)
        self.render()
        page = render_report(self.run, tag="station-v2-rc1").read_text(encoding="utf-8")
        self.assertEqual(page.count("/download/station-v2-rc1/"), 3)
        self.assertNotIn("station-v1", page)

    def test_replace_only_matching_embedded_mp4(self):
        clip = b"\x00\x00\x00\x18ftypisom"
        original = f"""<meta http-equiv="Content-Security-Policy" content="default-src 'none'; media-src data:; style-src 'unsafe-inline'; script-src 'unsafe-inline'">
<video controls muted playsinline preload="auto" aria-label="Five synchronized simulation views"
src="data:video/mp4;base64,{base64.b64encode(clip).decode()}"></video><p>Measurements</p>"""
        updated = detach_video(original, self.run.name, clip)
        self.assertIn(player(self.run.name), updated)
        self.assertIn("no-referrer", updated)
        self.assertIn("https://release-assets.githubusercontent.com", updated)
        self.assertNotIn("data:", updated)
        self.assertTrue(updated.endswith("<p>Measurements</p>"))
        for document, data in ((original, clip+b"x"), (original*2, clip), (updated, clip),
                               (original.replace("media-src", "img-src"), clip)):
            with self.assertRaises(ValueError):
                detach_video(document, self.run.name, data)
