import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, patch

from cloud import lateral_video as lateral, offset_video as video
from tests.test_offset_video import trial


def controls(experiment="lateral"):
    results = []
    for dx in (-25, 0, 25):
        results.append(dict(trial(dx, "fixed"), experiment=experiment, correction_um=0, vision=None))
        applied, estimate = dx, None
        if experiment == "wrist":
            applied = {-25: -22.9, 0: 0, 25: 0}[dx]
            estimate = dict(left_um=dx, right_um=-15 if dx == 25 else dx*.8, fused_um=dx*.916,
                            accepted=dx != 25, applied_um=applied)
        results.append(dict(trial(dx, "corrected"), experiment=experiment, correction_um=applied, vision=estimate))
    return results


class LateralVideoTests(unittest.TestCase):
    @patch("cloud.offset_video.os.link")
    @patch("cloud.lateral_video._frame")
    def test_common_clock_and_offset_order(self, frame, link):
        for exp in ("lateral", "wrist"):
            for plate, mode, seed in (("A", "valid1", 1007), ("A", "valid2", 1008), ("B", "valid1", 2007)):
                frame.reset_mock()
                link.reset_mock()
                rows = [dict(c, plate=plate, mode=mode, seed=seed) for c in reversed(controls(exp))]
                self.assertEqual(lateral.compose(MagicMock(), plate, rows), 450)
                self.assertEqual((frame.call_count, link.call_count), (273, 177))
                for i, offset in enumerate((-25, 0, 25)):
                    start, end = frame.call_args_list[91*i], frame.call_args_list[91*i+90]
                    self.assertEqual([r["offset_um"] for r in start.args[1]], [offset, offset])
                    self.assertEqual([r["variant"] for r in start.args[1]], ["fixed", "corrected"])
                    self.assertEqual(start.args[-1], 0)
                    self.assertAlmostEqual(end.args[-1], .93333125)

    def test_reject_mixed_controls_and_mislabeled_shifts(self):
        rows, wrist = controls(), controls("wrist")
        for bad in (rows[:2], rows[:4]+wrist[-2:], rows[:-1]+rows[:1]):
            with self.assertRaises(ValueError):
                lateral._pairs("A", bad)
        for group, i, change in ((rows, 0, dict(correction_um=-25)), (rows, 1, dict(correction_um=25)),
                                 (rows, 1, dict(live=True)), (rows, 3, dict(requests=1)),
                                 (wrist, 1, dict(vision=None)), (wrist, 1, dict(correction_um=-25)),
                                 (wrist, 1, dict(vision=dict(wrist[1]["vision"], accepted=False))),
                                 (wrist, 1, dict(vision=dict(wrist[1]["vision"], fused_um=float("nan"))))):
            with patch.dict(group[i], change), self.assertRaises(ValueError):
                lateral._pairs("A", group)

    @patch("cloud.offset_video._camera")
    @patch("cloud.offset_video._page", return_value=(MagicMock(), MagicMock()))
    @patch("cloud.offset_video._text")
    def test_signed_targets_fallback_and_early_stop(self, text, page, camera):
        clock = video._clock(28)
        for exp, index, label, value in (("lateral", 4, "Known shift", "+25.00"),
                                         ("wrist", 0, "Wrist views", "-22.90"),
                                         ("wrist", 4, "Wrist views", "0.00")):
            text.reset_mock()
            camera.reset_mock()
            pair = controls(exp)[index:index+2]
            pair[0].update(trial(pair[0]["offset_um"], "fixed", 5))
            with patch("cloud.replan_video._text", text):
                lateral._frame(Path("build"), pair, [video._times(c, clock) for c in pair], clock, (0, 80), clock[24])
            labels = [c.args[3] for c in text.call_args_list]
            for expected in ("Uncorrected", label, "X target   "+value+" µm", "Plate clearance", "Hold"):
                self.assertIn(expected, labels)
            self.assertFalse(any("Replies" in s or "π0.5" in s for s in labels))
            self.assertEqual("Rejected" in " ".join(labels), exp == "wrist" and index == 4)
            self.assertEqual([a.args[0].name for a in camera.call_args_list], ["5.ppm", "24.ppm"])

    def test_static_report_displays_wrist_evidence_and_fallback(self):
        with tempfile.TemporaryDirectory() as root:
            run = Path(root)/("art_"+"a"*32)
            run.mkdir()
            for exp in ("lateral", "wrist"):
                rows = controls(exp)
                for c in rows:
                    del c["trace"]
                (run/"summary.json").write_text(json.dumps(dict(plate="A", experiment=exp, results=rows)))
                lateral.render_report(run, "station-"+exp)
                page = (run/"report.html").read_text(encoding="utf8")
                self.assertIn("script-src 'none'", page)
                self.assertIn(f"releases/download/station-{exp}/{run.name}.mp4", page)
                self.assertEqual(page.count("<td>Retained</td>"), 6)
                self.assertNotIn("Replies", page)
                if exp == "wrist":
                    self.assertEqual(page.count("<td>Accepted</td>"), 2)
                    self.assertIn("<td>+22.90</td><td>Rejected</td>", page)
                    self.assertIn("<td>Wrist views</td><td>0.00</td><td>+25.00</td>", page)
                else:
                    self.assertIn("<td>Known shift</td><td>-25.00</td>", page)
                    self.assertNotIn("Fused", page)
