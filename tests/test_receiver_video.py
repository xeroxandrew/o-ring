import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, patch

from cloud import receiver_video as video


def trial(variant, n=28):
    starts = video.CLOCK[:n]
    trace = [dict(t_s=t, left_margin_m=30e-6, right_margin_m=24e-6,
                  left_tip_n=.1, left_heel_n=.1, right_tip_n=.1, right_heel_n=.1) for t in starts]
    lift = dict(node=48 if n > 16 else -1, samples=1024000 if n > 16 else 0,
                hold_samples=341328 if n > 24 else 0, cross_step=1710001 if n > 20 else -1,
                left_loss_step=-1, right_loss_step=-1, peak_m=.001496, held_m=.001493,
                slip_m=.00000529, hold_slip_m=.00000257, hold_s=.133331, passed=int(n == 28))
    return dict(case=variant, variant=variant, plate="A", mode="valid1", grid="valid1", seed=1007,
                offset_um=-25, nodes=96, dt_s=6.25e-6/16, requests=0, replan_count=0, live=False,
                horizon=28, frames=n, frame_starts_s=starts, elapsed_s=video.CLOCK[n],
                outcome="prefix" if n == 28 else "plate_clearance", trace=trace,
                terminal=trace[-1], lift=lift, both_final_s=.52 if n == 28 else 0)


class ReceiverVideoTests(unittest.TestCase):
    @patch("cloud.receiver_video.os.link")
    @patch("cloud.receiver_video._frame")
    def test_order_timing_and_shared_scale_on_all_three_starts(self, frame, link):
        for plate, mode, seed in (("A", "valid1", 1007), ("A", "valid2", 1008), ("B", "valid1", 2007)):
            rows = [dict(trial(v), plate=plate, mode=mode, grid=mode, seed=seed) for v in reversed(video.TITLES)]
            rows[0]["trace"][0]["right_margin_m"] = 80e-6
            frame.reset_mock()
            link.reset_mock()
            self.assertEqual(video.compose(MagicMock(), plate, rows), 300)
            self.assertEqual((frame.call_count, link.call_count), (182, 118))
            for i, variants in enumerate((["fixed", "clip"], ["arms", "recorded"])):
                first, last = frame.call_args_list[91*i], frame.call_args_list[91*i+90]
                self.assertEqual([c["variant"] for c in first.args[1]], variants)
                self.assertEqual(first.args[-2], (0, 80))
                self.assertEqual(first.args[-1], 0)
                self.assertAlmostEqual(last.args[-1], .93333125)

    def test_reject_mixed_starts_live_predictions_and_bad_clocks(self):
        rows = [trial(v) for v in video.TITLES]
        for change in (dict(mode="valid2"), dict(plate="B"), dict(seed=1008), dict(grid="valid2"),
                       dict(offset_um=25), dict(variant="fixed"), dict(case="arms"), dict(nodes=144),
                       dict(live=True), dict(requests=1), dict(replan_count=2), dict(horizon=16),
                       dict(dt_s=6.25e-6/32), dict(outcome="grip_loss"), dict(frame_starts_s=[0]*28)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                video.compose(MagicMock(), "A", rows[:3]+[dict(rows[3], **change)])
        with self.assertRaises(ValueError):
            video._pairs("A", rows[:3])

    @patch("cloud.receiver_video._page")
    @patch("cloud.receiver_video._camera")
    @patch("cloud.receiver_video._text")
    def test_frozen_camera_and_no_future_results(self, text, camera, page):
        page.return_value = MagicMock(), MagicMock()
        pair = [trial("arms", 5), trial("recorded")]
        times = [video._times(c, video.CLOCK) for c in pair]
        with patch("cloud.replan_video._text", text):
            video._frame(Path("build"), pair, times, (0, 80), video.CLOCK[18])
            labels = [a.args[3] for a in text.call_args_list]
            self.assertEqual([a.args[0].name for a in camera.call_args_list], ["5.ppm", "18.ppm"])
            for label in ("Recorded arms · fixed right clip", "Recorded arms · recorded right clip",
                          "Plate clearance", "Picker lift", "— / —"):
                self.assertIn(label, labels)
            self.assertTrue(any("No new predictions" in label for label in labels))
            self.assertFalse(any("Live" in label or "Replies" in label for label in labels))
            self.assertNotIn("Retained", labels)
            self.assertNotIn("1.496 / 1.493", labels)
            text.reset_mock()
            video._frame(Path("build"), pair, times, (0, 80), video.CLOCK[-1])
            labels = [a.args[3] for a in text.call_args_list]
            self.assertEqual(labels.count("Retained"), 1)
            for label in ("1.496 / 1.493", "5.29 / 2.57", "133.331", "— / —"):
                self.assertIn(label, labels)

    def test_report_uses_terminal_pose_and_signed_clearance(self):
        rows = [trial(v, 5 if v == "clip" else 28) for v in reversed(video.TITLES)]
        for c in rows:
            del c["trace"]
            if c["variant"] == "clip":
                c["terminal"]["right_margin_m"] = -3e-12
        with tempfile.TemporaryDirectory() as root:
            run = Path(root)/("art_"+"c"*32)
            run.mkdir()
            (run/"summary.json").write_text(json.dumps(dict(plate="A", results=rows)))
            video.render_report(run, "station-receiver")
            page = (run/"report.html").read_text(encoding="utf8")
        for label in ("script-src 'none'", "releases/download/station-receiver/"+run.name+".mp4",
                      "A1 at −25 µm", "The left clip follows the fixed schedule", "No new predictions.",
                      "Plate clearance", "<td>-3e-06</td>"):
            self.assertIn(label, page)
        positions = [page.index(name) for name in video.TITLES.values()]
        self.assertEqual(positions, sorted(positions))
        self.assertEqual(page.count("<td>Retained</td>"), 3)
        self.assertEqual(page.count("<td>—</td>"), 5)
