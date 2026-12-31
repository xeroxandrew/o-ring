import unittest
from unittest.mock import MagicMock, patch

from cloud import handoff_guards_video as video


def report(grid="isolate", variants=("clips", "arms", "script", "handoff")):
    results, traces = [], {}
    for i, (plate, mode, label) in enumerate(video.CASES):
        for j, variant in enumerate(variants):
            case = f"{i}-{j}"
            rows = [dict(step=k+1, t_s=t, end_s=t+.000001, left_ref=.4, inner_m=2e-4,
                         inner_m_s=-.1, heel_n=.01, inner_bend_m=2e-6, tip_m=3e-6, shaft_m=5e-6,
                         allowance_m=1e-6, margin_m=2e-6) for k, t in enumerate((0., .04, .08))]
            traces[case] = rows
            results.append(dict(case=case, variant=variant, plate=plate, mode=mode, label=label,
                                nodes=192, phase="aligned", factor=16, matched_step=2, matched=rows[1],
                                terminal=rows[-1], steps=3, outcome="prefix", slide_stop="none",
                                elapsed_s=rows[-1]["end_s"]))
    return dict(protocol=dict(grid=grid), results=results), traces


class GuardVideoTest(unittest.TestCase):
    def test_controls_and_grid_order(self):
        groups = list(video._groups(*report()))
        self.assertEqual([g[0][0]["plate"] + g[0][0]["mode"][-1] for g in groups], ["A1", "A2", "B1"])
        self.assertEqual([item["variant"] for item, _ in groups[0]], list(video.VARIANTS))
        summary, traces = report("refine", ["left"]*8)
        for i, item in enumerate(summary["results"]):
            item.update(nodes=(96, 144, 192, 192)[i % 4], factor=8 if i % 4 == 3 else 16,
                        phase="half" if i % 8 >= 4 else "aligned")
        self.assertEqual([len(g) for g in video._groups(summary, traces)], [8]*3)

    def test_missing_control_duplicate_and_invalid_clock(self):
        for problem in ("missing", "duplicate", "clock", "step"):
            summary, traces = report()
            first = summary["results"][0]
            if problem == "missing":
                summary["results"].pop()
            elif problem == "duplicate":
                summary["results"].append(first)
            elif problem == "clock":
                traces[first["case"]][1]["t_s"] = 0.
            else:
                first["matched_step"] = 3
            with self.subTest(problem=problem), self.assertRaises(ValueError):
                list(video._groups(summary, traces))

    @patch("cloud.handoff_guards_video._text")
    @patch("cloud.handoff_guards_video._page")
    def test_solve_times_and_matched_measurements(self, page, text):
        page.return_value = MagicMock(), MagicMock()
        a, _, b = video._groups(*report())
        item, rows = a[1]
        del rows[1:]
        item.update(matched=None, steps=1, terminal=rows[0], elapsed_s=rows[0]["end_s"],
                    outcome="slide_limit", slide_stop="left_inner upper")
        _, tracks, end = video._card(a, "isolate")
        self.assertEqual(tracks[0][0][-1], 1.)
        self.assertEqual(tracks[1][0][-1], .08/end)
        self.assertLess(tracks[2][0][-1], .01)
        video._card(b, "isolate")
        labels = [call.args[3] for call in text.call_args_list]
        for label in ("Stopped before match", "Left inner upper", "Open   40.0%   /   200.00 µm",
                      "Velocity   -100.00 mm/s", "Heel   10.0 mN   /   2.00 µm",
                      "Tip   3.000 µm", "Shaft   5.000 µm", "Bend allowance   1.000 µm"):
            self.assertIn(label, labels)

    @patch("cloud.handoff_guards_video.os.link")
    @patch("cloud.handoff_guards_video._frame")
    @patch("cloud.handoff_guards_video._card")
    def test_three_panels_hold_the_last_frame(self, card, frame, link):
        card.return_value = MagicMock(), [], .133
        self.assertEqual(video.render_report(MagicMock(), *report("correct", ["left"])), 630)
        self.assertEqual(card.call_count, 3)
        self.assertEqual(frame.call_count, 3*121)
        self.assertEqual(link.call_count, 3*89)
        self.assertEqual(frame.call_args.args[-2:], (1., .133))
