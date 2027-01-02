import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, patch

from cloud import isolate_video as video


def trial(variant, factor=16, stop=False):
    group = "core" if variant in video.GROUPS["core"] else "speed"
    dt = 6.25e-6/factor
    n = 5 if stop else 8
    end = (1+421486*(factor//16))*dt if stop else video.CLOCK[8]
    starts = video.CLOCK[:n]
    trace = [dict(t_s=t, left_margin_m=6e-6, left_tip_min_m=29e-6, left_shaft_min_m=8e-6,
                  left_allowance_m=2e-6, right_margin_m=40e-6) for t in starts+[end-dt]]
    if stop:
        trace[-1].update(left_shaft_min_m=2e-6-3e-12, left_margin_m=-3e-12)
    return dict(case=variant, plate="B", mode="valid1", seed=2007, offset_um=25, nodes=96,
                variant=variant, grid=group+str(factor), factor=factor, live=False, requests=0, replan_count=0,
                horizon=8, frames=n, frame_starts_s=starts, trace=trace, terminal=trace[-1], dt_s=dt,
                outcome="plate_clearance" if stop else "prefix", elapsed_s=end)


class IsolateVideoTests(unittest.TestCase):
    @patch("cloud.isolate_video.os.link")
    @patch("cloud.isolate_video._frame")
    def test_shared_clock_and_paired_layout(self, frame, link):
        for factor in (16, 32):
            for variants in video.GROUPS.values():
                rows = [trial(v, factor, v == "live") for v in reversed(variants)]
                frame.reset_mock()
                link.reset_mock()
                self.assertEqual(video.compose(MagicMock(), "B", rows), 300)
                self.assertEqual((frame.call_count, link.call_count), (182, 118))
                for i in (0, 1):
                    first, last = frame.call_args_list[91*i], frame.call_args_list[91*i+90]
                    self.assertEqual([r["variant"] for r in first.args[1]], list(variants[i*2:i*2+2]))
                    self.assertEqual(first.args[-1], 0)
                    self.assertAlmostEqual(last.args[-1], .26666875)
                self.assertEqual(frame.call_args_list[0].args[-2], frame.call_args_list[91].args[-2])

    def test_only_matched_saved_approach_chunks(self):
        rows = [trial(v) for v in video.GROUPS["core"]]
        for change in (dict(grid="speed16"), dict(variant="slow"), dict(plate="A"), dict(offset_um=0),
                       dict(mode="valid2"), dict(seed=2008), dict(nodes=144), dict(live=True), dict(lift={}),
                       dict(horizon=28), dict(requests=1), dict(replan_count=1), dict(factor=32)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                video._pairs("B", rows[:3]+[dict(rows[-1], **change)])
        for group in (rows[:3], rows[:3]+rows[:1], []):
            with self.assertRaises(ValueError):
                video._pairs("B", group)
        for change in (dict(frames=7), dict(dt_s=6.25e-6/32), dict(trace=[]), dict(elapsed_s=.25),
                       dict(frame_starts_s=[0]*8), dict(trace=rows[0]["trace"][:-1])):
            with self.subTest(change=change), self.assertRaises(ValueError):
                video._times(dict(rows[0], **change))

    @patch("cloud.isolate_video._page")
    @patch("cloud.isolate_video._camera")
    @patch("cloud.isolate_video._text")
    def test_guard_stays_signed_and_camera_freezes(self, text, camera, page):
        page.return_value = MagicMock(), MagicMock()
        pair = [trial("clips"), trial("live", stop=True)]
        times = [video._times(c) for c in pair]
        video._frame(Path("build"), pair, times, (-1, 40), video.CLOCK[4])
        labels = [c.args[3] for c in text.call_args_list]
        self.assertNotIn("Plate clearance stop", labels)
        self.assertNotIn("Eight commands clear", labels)
        self.assertEqual(labels.count("Approach"), 2)
        text.reset_mock()
        camera.reset_mock()
        video._frame(Path("build"), pair, times, (-1, 40), video.CLOCK[-1])
        labels = [c.args[3] for c in text.call_args_list]
        self.assertEqual([a.args[0].name for a in camera.call_args_list], ["8.ppm", "5.ppm"])
        for label in ("Plate clearance stop", "Eight commands clear", "Shaft margin", "Bend allowance",
                      "Fixed arms + recorded clips", "Recorded arms + recorded clips", "-3e-06 µm"):
            self.assertIn(label, labels)
        self.assertTrue(any("No new predictions or lift" in label for label in labels))
        self.assertFalse(any("Live" in label or "Retained" in label for label in labels))

    def test_speed_and_clip_report_uses_terminal_only(self):
        rows = [trial(v, 32, v == "right") for v in video.GROUPS["speed"]]
        for c in rows:
            del c["trace"]
        with tempfile.TemporaryDirectory() as root:
            run = Path(root)/("art_"+"b"*32)
            run.mkdir()
            (run/"summary.json").write_text(json.dumps(dict(plate="B", results=rows)))
            video.render_report(run, "station-isolate")
            page = (run/"report.html").read_text(encoding="utf8")
        for label in ("script-src 'none'", "releases/download/station-isolate/"+run.name+".mp4",
                      "0.1953125 µs", "1.70 strides", "1.775 strides", "Fixed left clip only",
                      "Fixed right clip only", "No new predictions or lift", "Left shaft margin"):
            self.assertIn(label, page)
        self.assertEqual(page.count("<td>-3e-06</td>"), 2)
        self.assertEqual(page.count("Eight commands clear"), 3)
        self.assertEqual(page.count("Plate clearance stop"), 1)
