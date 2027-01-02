import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, patch

from cloud import offset_video as video


def trial(offset, variant, n=28):
    clock = video._clock(28)
    live = variant == "live"
    requests = min(4, (n+3)//4) if live else 0
    trace = [dict(t_s=t, left_margin_m=(offset+50)*1e-6, right_margin_m=60e-6,
                  left_tip_n=.1, left_heel_n=.1, right_tip_n=.1, right_heel_n=.1) for t in clock[:n]]
    lift = dict(node=48 if n > 16 else -1, samples=1024000 if n > 16 else 0,
                hold_samples=341328 if n > 24 else 0, cross_step=1700001 if n > 20 else -1,
                left_loss_step=-1, right_loss_step=-1, peak_m=.001496, held_m=.001493,
                slip_m=.00000529, hold_slip_m=.00000257, hold_s=.133331, passed=int(n == 28))
    return dict(case=f"{variant}-{offset}", offset_um=offset, variant=variant, mode="valid1", plate="A",
                seed=1007, live=live, requests=requests, replan_count=max(0, requests-1), nodes=96,
                horizon=28, frames=n, frame_starts_s=clock[:n], elapsed_s=clock[n],
                outcome="prefix" if n == 28 else "plate_clearance", trace=trace,
                terminal=trace[-1], lift=lift, both_final_s=.52 if n == 28 else 0)


class OffsetVideoTests(unittest.TestCase):
    @patch("cloud.offset_video.os.link")
    @patch("cloud.offset_video._frame")
    def test_sorted_pairs_share_scales_and_playback_budget(self, frame, link):
        rows = [trial(d, v) for d in (25, 0, -25) for v in ("live", "fixed")]
        self.assertEqual(video.compose(MagicMock(), "A", rows), 450)
        self.assertEqual((frame.call_count, link.call_count), (273, 177))
        for i, d in enumerate((-25, 0, 25)):
            first, last = frame.call_args_list[91*i], frame.call_args_list[91*i+90]
            self.assertEqual([c["offset_um"] for c in first.args[1]], [d, d])
            self.assertEqual([c["variant"] for c in first.args[1]], ["fixed", "live"])
            self.assertEqual(first.args[-2], (0, 75))
            self.assertEqual(first.args[-1], 0)
            self.assertAlmostEqual(last.args[-1], .93333125)
        self.assertEqual(video.compose(MagicMock(), "B", [
            dict(c, plate="B", seed=2007) for c in rows[:2]]), 240)
        corrected = [dict(c, picker_schedule="fixed") for c in rows]
        self.assertEqual(video.compose(MagicMock(), "A", corrected), 450)
        with self.assertRaises(ValueError):
            video._pairs("A", rows[:2]+corrected[2:])
        for plate, mode, seed in (("A", "valid1", 1007), ("A", "valid2", 1008), ("B", "valid1", 2007)):
            arms = [dict(c, plate=plate, mode=mode, seed=seed) for c in rows]
            for c in arms:
                if c["live"]:
                    c.update(picker_schedule="fixed", receiver_schedule="fixed")
            self.assertEqual(video.compose(MagicMock(), plate, arms), 450)
            if seed == 1007:
                with self.assertRaises(ValueError):
                    video._pairs(plate, arms[:2]+corrected[2:])

    def test_reject_mismatched_placements_and_calls_after_seating(self):
        a, b = trial(0, "fixed"), trial(0, "live")
        for change in (dict(offset_um=25), dict(offset_um=0.0), dict(seed=1008), dict(mode="valid2"),
                       dict(plate="B"), dict(nodes=144), dict(horizon=16), dict(variant="fixed"),
                       dict(live=False), dict(case=a["case"]), dict(outcome="slide_limit"),
                       dict(receiver_schedule="fixed")):
            with self.subTest(change=change), self.assertRaises(ValueError):
                video._pairs("A", [a, dict(b, **change)])
        for rows in ([], [a], [a, b]*3, [trial(2, v) for v in video.TITLES]):
            with self.assertRaises(ValueError):
                video._pairs("A", rows)
        for change in (dict(trace=[]), dict(frames=27), dict(elapsed_s=.7), dict(requests=7),
                       dict(replan_count=6), dict(frame_starts_s=[0]*28)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                video._times(dict(b, **change), video._clock(28))

    @patch("cloud.offset_video._page")
    @patch("cloud.offset_video._camera")
    @patch("cloud.offset_video._text")
    def test_frozen_guard_and_no_late_replies(self, text, camera, page):
        page.return_value = MagicMock(), MagicMock()
        pair = [trial(-25, "fixed", 5), trial(-25, "live")]
        clock = video._clock(28)
        times = [video._times(c, clock) for c in pair]
        with patch("cloud.replan_video._text", text):
            video._frame(Path("build"), pair, times, clock, (0, 100), clock[24])
            labels = [call.args[3] for call in text.call_args_list]
            for label in ("Fixed speed", "No model input", "Live π0.5", "Replies   4 / 4",
                          "Plate clearance", "Hold", "Loaded pads   L 2/2    R 2/2", "— / —"):
                self.assertIn(label, labels)
            self.assertNotIn("Retained", labels)
            self.assertNotIn("Measured start", labels)
            self.assertNotIn(video.FIXED_PICKER, labels)
            self.assertNotIn("1.496 / 1.493", labels)
            self.assertEqual([a.args[0].name for a in camera.call_args_list], ["5.ppm", "24.ppm"])
            text.reset_mock()
            video._frame(Path("build"), pair, times, clock, (0, 100), clock[-1])
            labels = [call.args[3] for call in text.call_args_list]
            self.assertEqual(labels.count("Retained"), 1)
            for label in ("Replies   4 / 4", "1.496 / 1.493", "5.29 / 2.57", "133.331", "— / —"):
                self.assertIn(label, labels)

    @patch("cloud.offset_video._page")
    @patch("cloud.offset_video._camera")
    @patch("cloud.offset_video._text")
    def test_corrected_live_approach_shows_fixed_left_clip(self, text, camera, page):
        page.return_value = MagicMock(), MagicMock()
        pair = [dict(trial(25, v), picker_schedule="fixed") for v in ("fixed", "live")]
        clock = video._clock(28)
        times = [video._times(c, clock) for c in pair]
        with patch("cloud.replan_video._text", text):
            video._frame(Path("build"), pair, times, clock, (0, 100), clock[-1])
        labels = [call.args[3] for call in text.call_args_list]
        for label in ("Fixed speed", "No model input", "Live π0.5", "Fixed left clip   ·   Replies   4 / 4"):
            self.assertEqual(labels.count(label), 1)
        caption = next(s for s in labels if "π0.5 drives both arms and the right clip" in s)
        self.assertIn("The left clip follows the fixed schedule.", caption)
        self.assertIn("Both use the same 1.50 mm lift.", caption)
        with tempfile.TemporaryDirectory() as root:
            run = Path(root)/("art_"+"b"*32)
            run.mkdir()
            (run/"summary.json").write_text(json.dumps(dict(plate="A", results=pair[::-1])))
            video.render_report(run, "station-adjust")
            report = (run/"report.html").read_text(encoding="utf8")
        self.assertIn(caption, report)
        self.assertIn("<td>Fixed speed</td><td>0</td>", report)
        self.assertIn("<td>Live π0.5 · fixed left clip</td><td>4</td>", report)

    @patch("cloud.offset_video._page")
    @patch("cloud.offset_video._camera")
    @patch("cloud.offset_video._text")
    def test_live_arms_only_uses_both_schedules_and_stops_after_seating(self, text, camera, page):
        page.return_value = MagicMock(), MagicMock()
        schedules = dict(picker_schedule="fixed", receiver_schedule="fixed")
        pair = [trial(0, "fixed"), dict(trial(0, "live"), **schedules)]
        clock = video._clock(28)
        times = [video._times(c, clock) for c in pair]
        for step, calls in ((0, 1), (4, 2), (8, 3), (12, 4), (16, 4), (28, 4)):
            text.reset_mock()
            with patch("cloud.replan_video._text", text):
                video._frame(Path("build"), pair, times, clock, (0, 100), clock[step])
            labels = [call.args[3] for call in text.call_args_list]
            self.assertIn("No model input", labels)
            self.assertIn(f"Both clips fixed   ·   Replies   {calls} / 4", labels)
            self.assertNotIn(video.FIXED_PICKER, labels)
            self.assertIn(video.FIXED_CLIPS, labels)
        with tempfile.TemporaryDirectory() as root:
            run = Path(root)/("art_"+"c"*32)
            run.mkdir()
            summary = dict(plate="A", results=pair[::-1], experiment="livearms", protocol=schedules)
            (run/"summary.json").write_text(json.dumps(summary))
            video.render_report(run, "station-livearms")
            report = (run/"report.html").read_text(encoding="utf8")
            summary["protocol"] = dict(picker_schedule="fixed")
            (run/"summary.json").write_text(json.dumps(summary))
            with self.assertRaises(ValueError):
                video.render_report(run, "station-livearms")
        self.assertIn("with both clip schedules fixed", report)
        self.assertIn("Live π0.5 sets bounded arm speeds during seating only.", report)
        self.assertIn("<td>Live π0.5 · arms only</td><td>4</td>", report)
        self.assertIn("<td>Fixed speed</td><td>0</td>", report)
        self.assertNotIn(video.FIXED_PICKER, report)

    def test_static_report_preserves_missing_measurements_and_guard_side(self):
        a, b = trial(25, "fixed", 5), trial(25, "live", 23)
        b.update(outcome="grip_loss")
        b["terminal"]["right_tip_n"] = 1e-7
        for c in (a, b):
            del c["trace"]
        with tempfile.TemporaryDirectory() as root:
            run = Path(root)/("art_"+"a"*32)
            run.mkdir()
            (run/"summary.json").write_text(json.dumps(dict(plate="A", results=[b, a])))
            video.render_report(run, "station-offset")
            page = (run/"report.html").read_text(encoding="utf8")
        self.assertIn("script-src 'none'", page)
        self.assertIn("releases/download/station-offset/"+run.name+".mp4", page)
        self.assertLess(page.index("Fixed speed"), page.index("Live π0.5"))
        self.assertIn("Fixed speed uses no model input.", page)
        self.assertIn("<td>Fixed speed</td><td>0</td>", page)
        self.assertIn("Grip loss  ·  right", page)
        self.assertEqual(page.count("<td>+25 µm</td>"), 2)
        self.assertEqual(page.count("<td>—</td>"), 8)
        self.assertNotIn("1493.00", page)
        self.assertNotIn("Retained", page)
        self.assertNotIn("fixed left clip", page)
