import unittest
from unittest.mock import MagicMock, patch

from cloud import handoff_contact_video as video


def trial(index=0, factor=1):
    plate, mode, label = video.CASES[index]
    rows = [dict(step=i+1, t_s=t, depth_m=d, tool_n=f, left_tip_n=f, left_heel_n=0,
                 right_tip_n=0, right_heel_n=0, left_margin_m=.0001, right_margin_m=.0002,
                 tool_pair="left_terminal / ring" if f else "none")
            for i, (t, d, f) in enumerate([(0., 0., 0.), (.041, 2e-6, .1), (.042, 5.01e-6, .01)])]
    return dict(plate=plate, mode=mode, label=label, phase="aligned", nodes=96, factor=factor,
                trace=rows, events=dict(first_tool=2, first_floor=0, peak_depth=3, peak_pad=2, last=3),
                outcome="invalid_overlap", elapsed_s=.04200625, peak_n=.1,
                overlap_m=5.01e-6, gap_m=.0001, guard_pair="groove_floor / ring")


class HandoffContactVideoTest(unittest.TestCase):
    def test_group_by_placement_and_order_refinements(self):
        cases = [trial(2), trial(0, 4), dict(trial(), phase="half"), trial(), trial(1)]
        groups = video._groups(cases)
        self.assertEqual([len(g) for g in groups], [3, 1, 1])
        self.assertEqual([(r["phase"], r["factor"]) for r in groups[0]],
                         [("aligned", 1), ("aligned", 4), ("half", 1)])

    def test_reject_missing_events_or_duplicate_curves(self):
        case = trial()
        for invalid in ([], [case, case], [dict(case, events=dict(case["events"], first_tool=4))],
                        [dict(case, trace=case["trace"][::-1])], [dict(case, plate="C")]):
            with self.subTest(rows=len(invalid)), self.assertRaises(ValueError):
                video._groups(invalid)

    def test_contact_window_ends_at_last_solve_and_excludes_quiet_tail(self):
        early, full = trial(), trial(0, 4)
        full["trace"].append(dict(full["trace"][-1], t_s=.133, step=4, tool_n=0, left_tip_n=0))
        full.update(elapsed_s=.1333, outcome="prefix", events=dict(full["events"], last=4))
        start, end = video._window([early, full])
        self.assertTrue(0 < start < .041 < .042 < end < .133)
        self.assertEqual(video._window([early])[1], .042)
        self.assertEqual(video._status(early)[0], "Invalid overlap")
        self.assertEqual(video._status(full)[0], "Reached replan")
        self.assertEqual(video._status(dict(early, outcome="plate_clearance"))[0], "Left clearance")

    @patch("cloud.handoff_contact_video._text")
    @patch("cloud.handoff_contact_video._page")
    def test_chart_separates_solve_start_from_guard_end(self, page, text):
        page.return_value = MagicMock(), MagicMock()
        _, tracks = video._card([trial()], .04, .042)
        labels = [call.args[3] for call in text.call_args_list]
        self.assertIn("41.0000 ms", labels)
        self.assertIn("42.0063 ms", labels)
        self.assertIn("Peak   100.0000", labels)
        self.assertIn("Peak   5.0100", labels)
        self.assertEqual(tracks[0][0][-1], 1)

    @patch("cloud.handoff_contact_video.os.link")
    @patch("cloud.handoff_contact_video._frame")
    @patch("cloud.handoff_contact_video._card")
    def test_one_to_three_comparisons_with_endpoint_holds(self, card, frame, link):
        card.return_value = MagicMock(), []
        for n in (1, 2, 3):
            frame.reset_mock()
            link.reset_mock()
            self.assertEqual(video.compose(MagicMock(), "AB", [trial(i) for i in range(n)]), 210*n)
            self.assertEqual(frame.call_count + link.call_count, 210*n)
            self.assertEqual(frame.call_args.args[-2:], (1., .042))
