import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

from cloud import bounded_video as video


def cases(plate="B"):
    for mode in (("valid1", "valid2") if plate == "A" else ("valid1",)):
        for variant, n in (("script", 16), ("original", 4), ("tangent", 10)):
            starts = [i/30 for i in range(n)]
            yield dict(plate=plate, mode=mode, case=mode+"-"+variant, variant=variant,
                       label="continued" if plate == "A" else "one", frame_starts_s=starts, frames=n,
                       trace=[dict(t_s=t, left_margin_m=(2-i)*1e-6, right_margin_m=.0001)
                              for i, t in enumerate(starts)],
                       elapsed_s=n/30, outcome="prefix" if n == 16 else "plate_clearance",
                       replan_count=0 if variant == "script" else (n-1)//4)


class BoundedVideoTests(unittest.TestCase):
    def test_reject_incomplete_groups_and_changed_clocks(self):
        rows = list(cases())
        for changed in (rows[:-1], rows+rows[:1], rows[1:]+rows[1:2]):
            with self.assertRaises(ValueError):
                list(video._groups("B", changed))
        for change in (dict(label="continued"), dict(plate="A"), dict(frame_starts_s=[0]),
                       dict(outcome="prefix"), dict(trace=[]), dict(replan_count=3), dict(elapsed_s=.4)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                list(video._groups("B", [*rows[:-1], dict(rows[-1], **change)]))

    @patch("cloud.bounded_video._views", return_value=(None, None, None))
    @patch("cloud.bounded_video._page")
    @patch("cloud.bounded_video._text")
    def test_camera_and_replan_count_freeze_at_each_stop(self, text, page, views):
        canvas, draw = MagicMock(), MagicMock()
        page.return_value = canvas, draw
        group, events = next(video._groups("B", list(cases())))
        times = [[r["t_s"] for r in c["trace"]] for c in group]
        video._frame(Path("build"), group, times, events, 8/30, 16/30, (-13, 100))
        self.assertEqual([call.args[0].name for call in views.call_args_list], ["8.ppm", "4.ppm", "8.ppm"])
        labels = [call.args[3] for call in text.call_args_list]
        self.assertIn("Live replans   0 / 3", labels)
        self.assertIn("Live replans   2 / 3", labels)
        self.assertIn("Left   -1.000 µm", labels)
        self.assertNotIn("Left   -7.000 µm", labels)

    @patch("cloud.bounded_video.os.link")
    @patch("cloud.bounded_video._frame")
    def test_show_each_start_through_the_last_exposure(self, frame, link):
        for plate, count in (("B", 1), ("A", 2)):
            frame.reset_mock()
            link.reset_mock()
            self.assertEqual(video.compose(MagicMock(), plate, list(cases(plate))[::-1]), 240*count)
            self.assertEqual(frame.call_count, 151*count)
            self.assertEqual(link.call_count, 89*count)
            self.assertEqual(frame.call_args.args[4:6], (16/30, 16/30))
            self.assertEqual([c["variant"] for c in frame.call_args.args[1]], list(video.PANELS))
