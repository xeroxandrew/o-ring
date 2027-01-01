from pathlib import Path
import unittest
from unittest.mock import MagicMock, patch

from cloud import replan_video as video


def trial(variant, n, mode="valid1", live=False, horizon=12):
    clock = video._clock(horizon)
    return dict(case=mode+"-"+variant, mode=mode, plate="A", variant=variant, title=variant.title(),
                live=live, horizon=horizon, frames=n, replan_count=(n-1)//4 if live else 0,
                frame_starts_s=clock[:n], elapsed_s=clock[n],
                outcome="prefix" if n == horizon else "plate_clearance",
                left_longest_s=.015, left_final_s=.003, both_longest_s=.002, both_final_s=.0004,
                trace=[dict(t_s=t, left_margin_m=(3-i)*1e-6, right_margin_m=.0001)
                       for i, t in enumerate(clock[:n])])


class ReplanVideoTests(unittest.TestCase):
    def test_keep_schedule_after_a_stop(self):
        rows = [trial("fresh", 4), trial("raw", 3)]
        group, clock = next(video._groups("A", rows))
        self.assertEqual(group, rows)
        self.assertEqual(len(clock), 13)
        self.assertAlmostEqual(clock[4], .13333125)
        self.assertAlmostEqual(clock[8], .26666875)
        self.assertAlmostEqual(clock[-1], .4)

    def test_reject_mismatched_solve_clock_or_duration(self):
        row = trial("fresh", 5)
        for change in (dict(mode="valid3"), dict(horizon=15), dict(plate="B"), dict(trace=[]),
                       dict(frames=6), dict(live=True), dict(outcome="prefix"), dict(elapsed_s=.25),
                       dict(both_final_s=.01), dict(left_longest_s=.5)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                list(video._groups("A", [dict(row, **change)]))
        for items in ([], [row, row], [trial(str(i), 4) for i in range(5)]):
            with self.assertRaises(ValueError):
                list(video._groups("A", items))

    @patch("cloud.replan_video._camera")
    @patch("cloud.replan_video._page")
    @patch("cloud.replan_video._text")
    def test_archive_and_live_labels_freeze_with_each_terminal_image(self, text, page, camera):
        page.return_value = MagicMock(), MagicMock()
        items = [trial("script", 16, horizon=16), trial("raw", 4, horizon=16),
                 trial("corrected", 10, live=True, horizon=16)]
        group, clock = next(video._groups("A", items))
        times = [[r["t_s"] for r in c["trace"]] for c in group]
        video._frame(Path("build"), group, times, clock, (-13, 100), clock[8])
        self.assertEqual([c.args[0].name for c in camera.call_args_list], ["8.ppm", "4.ppm", "8.ppm"])
        labels = [c.args[3] for c in text.call_args_list]
        self.assertIn("Scripted commands", labels)
        self.assertIn("Archived replies", labels)
        self.assertIn("Live replans   2 / 3", labels)
        self.assertEqual(labels.count("15.0000"), 1)
        self.assertEqual(labels.count("0.4000"), 1)
        self.assertEqual(labels.count("—"), 8)

    @patch("cloud.replan_video.os.link")
    @patch("cloud.replan_video._frame")
    def test_single_comparison_followed_by_four_way_isolation(self, frame, link):
        items = [trial("tangent", 12, "valid2")]
        items += [trial(name, n) for n, name in enumerate(("tangent", "fresh", "carry", "raw"), 4)]
        self.assertEqual(video.compose(MagicMock(), "A", items), 480)
        self.assertEqual(frame.call_count, 302)
        self.assertEqual(link.call_count, 178)
        self.assertEqual(frame.call_args_list[0].args[1], items[:1])
        self.assertEqual(frame.call_args.args[1], items[1:])
        self.assertEqual(frame.call_args.args[-1], items[-1]["elapsed_s"])
