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
    @patch("cloud.replan_video._camera")
    @patch("cloud.replan_video._measured_page")
    @patch("cloud.replan_video._text")
    def test_measured_starts_share_one_clock_across_plates(self, text, page, camera):
        page.return_value = MagicMock(), MagicMock()
        items = [dict(trial("measured", 16, mode, horizon=16), plate=p, case=p+mode, seed=seed,
                      title=f"Plate {p} · Start {mode[-1]}", nodes=96, requests=0)
                 for p, mode, seed in (("A", "valid1", 1007), ("A", "valid2", 1008), ("B", "valid1", 2007))]
        (group, clock), = video._groups("AB", items)
        times = [[r["t_s"] for r in c["trace"]] for c in group]
        video._frame(Path("build"), group, times, clock, (-13, 100), clock[-1])
        self.assertEqual(page.call_args.args[0], "Plates A + B   /   Fixed speed from measured joints")
        self.assertEqual([c.args[0].parents[1].name for c in camera.call_args_list], ["Avalid1", "Avalid2", "Bvalid1"])
        labels = [c.args[3] for c in text.call_args_list]
        self.assertEqual([s for s in labels if s.startswith("Plate ")], [c["title"] for c in items])
        self.assertEqual(labels.count("Fixed controller   ·   No predictions"), 3)
        self.assertEqual(labels.count("16 commands complete"), 3)
        self.assertTrue(any("training demonstrations" in s for s in labels))
        self.assertTrue(any("calibrated reset" in s for s in labels))
        self.assertFalse(any("scheduled updates" in s for s in labels))
        with patch.object(video, "_frame") as frame, patch.object(video.os, "link"):
            self.assertEqual(video.compose(MagicMock(), "AB", items), 240)
            self.assertEqual(frame.call_count, 151)
        for change in (dict(nodes=144), dict(live=True), dict(replan_count=1), dict(requests=1),
                       dict(variant="fixed"), dict(seed=1007), dict(horizon=12), dict(baseline="repeat"),
                       dict(title="Plate A · Start 1")):
            with self.subTest(change=change), self.assertRaises(ValueError):
                list(video._groups("AB", items[:2]+[dict(items[2], **change)]))
        for plate, rows in (("A", items[:2]), ("AB", items[:2]), ("AB", items[::-1])):
            with self.assertRaises(ValueError):
                list(video._groups(plate, rows))

    @patch("cloud.replan_video._camera")
    @patch("cloud.replan_video._page")
    @patch("cloud.replan_video._text")
    def test_arm_and_clip_sources_on_replayed_commands(self, text, page, camera):
        page.return_value = MagicMock(), MagicMock()
        items = [dict(trial(name, 16, horizon=16), case=base+"-"+name, nodes=96, baseline=base)
                 for base in ("fixed", "repeat") for name in ("base", "arms", "clips", "both")]
        groups = list(video._groups("A", items))
        self.assertEqual(len(groups), 2)
        for (group, clock), source in zip(groups, ("fixed", "first")):
            text.reset_mock()
            times = [[r["t_s"] for r in c["trace"]] for c in group]
            video._frame(Path("build"), group, times, clock, (-13, 100), clock[-1])
            self.assertEqual(page.call_args.args[2], "Arm and clip replay   /   96 nodes")
            labels = [c.args[3] for c in text.call_args_list]
            self.assertEqual([s for s in labels if s.startswith("Arms ")], [
                f"Arms {source}   ·   Clips {source}", f"Arms π0.5   ·   Clips {source}",
                f"Arms {source}   ·   Clips π0.5", "Arms π0.5   ·   Clips π0.5"])
            self.assertTrue(any("without new predictions" in s for s in labels))
            self.assertFalse(any("scheduled updates" in s for s in labels))
            self.assertEqual(labels.count("16 commands complete"), 4)

    def test_require_complete_matched_replays_in_panel_order(self):
        items = [dict(trial(name, 16, horizon=16), nodes=96, baseline="repeat")
                 for name in ("base", "arms", "clips", "both")]
        for change in (dict(nodes=144), dict(live=True), dict(replan_count=1), dict(variant="mesh"),
                       dict(horizon=12), dict(seed=2007), dict(baseline="fixed"), dict(baseline=None)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                list(video._groups("A", items[:3]+[dict(items[3], **change)]))
        for group in (items[:3], items[::-1], [dict(c, baseline="bad") for c in items]):
            with self.assertRaises(ValueError):
                list(video._groups("A", group))

    @patch("cloud.replan_video._camera")
    @patch("cloud.replan_video._page")
    @patch("cloud.replan_video._text")
    def test_fixed_speed_has_no_model_labels_or_update_marks(self, text, page, camera):
        draw = MagicMock()
        page.return_value = MagicMock(), draw
        items = [dict(trial(name, 16, horizon=16), nodes=nodes)
                 for name, nodes in (("slow", 96), ("fixed", 96), ("fast", 96), ("dense", 144))]
        group, clock = next(video._groups("A", items))
        times = [[r["t_s"] for r in c["trace"]] for c in group]
        video._frame(Path("build"), group, times, clock, (-13, 100), clock[-1])
        self.assertEqual(page.call_args.args[2], "Fixed-speed approach")
        labels = [c.args[3] for c in text.call_args_list]
        self.assertEqual(labels.count("No model input"), 4)
        self.assertNotIn("Archived replies", labels)
        self.assertFalse(any("scheduled updates" in s for s in labels))
        for call in draw.line.call_args_list:
            line = call.args[0]
            if isinstance(line, tuple):
                self.assertNotEqual(line[0], line[2])
        for change in (dict(nodes=96), dict(live=True), dict(replan_count=1), dict(variant="mesh")):
            with self.subTest(change=change), self.assertRaises(ValueError):
                list(video._groups("A", items[:3]+[dict(items[3], **change)]))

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
