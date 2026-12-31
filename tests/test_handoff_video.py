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
