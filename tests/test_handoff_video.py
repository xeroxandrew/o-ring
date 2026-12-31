import unittest
from unittest.mock import MagicMock, patch

from cloud import handoff_video as video


def cases():
    clock = [i/30 for i in range(17)]
    for mode in ("valid1", "valid2"):
        yield dict(mode=mode, label="script", variant="script", case=f"{mode}-script",
                   frame_starts_s=clock[:-1], elapsed_s=clock[-1], outcome="prefix")
        for label in ("one", "continued"):
            for variant, n in (("control", 4), ("handoff", 13)):
                yield dict(mode=mode, label=label, variant=variant, case=f"{mode}-{label}-{variant}",
                           frame_starts_s=clock[:n], elapsed_s=clock[n], outcome="plate_clearance",
                           trace=[dict(t_s=t, left_d_um=10, right_d_um=30) for t in clock[:n]])


def refinement():
    for plate, mode, label in (("A", "valid1", "continued"), ("A", "valid2", "continued"), ("B", "valid1", "one")):
        for case in cases():
            if case["mode"] == mode and case["label"] in ("script", label):
                yield dict(case, plate=plate, case=plate+"-"+case["case"])


class HandoffVideoTest(unittest.TestCase):
    def test_terminal_render_is_not_an_extra_replan(self):
        _, control, handoff = next(video._groups(list(cases())))
        self.assertEqual(video._exposure(control, 4/30), (4, 4/30, 0, True))
        self.assertEqual(video._exposure(control, 12/30), (4, 4/30, 0, True))
        self.assertEqual(video._exposure(handoff, 4/30), (4, 4/30, 1, False))
        self.assertEqual(video._exposure(handoff, 12/30), (12, 12/30, 3, False))
        self.assertEqual(video._exposure(handoff, 13/30), (13, 13/30, 3, True))

    def test_require_both_variants_and_matching_times(self):
        rows = list(cases())
        for changes in (dict(variant="control"), dict(frame_starts_s=[0]), dict(trace=[]),
                        dict(elapsed_s=11/30), dict(outcome="prefix")):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                list(video._groups([*rows[:-1], dict(rows[-1], **changes)]))

    @patch("cloud.handoff_video.os.link")
    @patch("cloud.handoff_video._frame")
    def test_video_ends_at_later_policy_stop(self, frame, link):
        self.assertEqual(video.compose(MagicMock(), "A", list(cases())[::-1]), 720)
        self.assertEqual(frame.call_count + link.call_count, 720)
        self.assertEqual(frame.call_args.args[4:6], (13/30, 13/30))

    @patch("cloud.handoff_video.os.link")
    @patch("cloud.handoff_video._frame")
    def test_refinement_labels_each_pair_with_its_own_plate(self, frame, link):
        self.assertEqual(video.compose(MagicMock(), "AB", list(refinement())[::-1], after_first=4), 540)
        self.assertEqual(frame.call_count + link.call_count, 540)
        shots = [call.args for call in frame.call_args_list[::91]]
        self.assertEqual([(args[1], args[2][1]["case"], args[-1]) for args in shots],
                         [("A", "A-valid1-continued-control", 4), ("A", "A-valid2-continued-control", 4),
                          ("B", "B-valid1-one-control", 4)])

    def test_refinement_requires_each_script_and_pair_on_the_same_plate(self):
        rows = list(refinement())
        with self.assertRaises(ValueError):
            video.compose(MagicMock(), "AB", rows)
        for i in (-3, -2, -1):
            changed = rows.copy()
            changed[i] = dict(rows[i], plate="A")
            with self.subTest(row=i), self.assertRaises(ValueError):
                list(video._groups(changed, combined=True))
