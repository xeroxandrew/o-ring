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


def ramps(experiment="early"):
    rows = []
    timing = (("short", 2), ("lead", 2)) if experiment == "ramp" else (("current", 4), ("early", 3))
    for control in controls("wrist")[1::2]:
        for variant, knot in timing:
            c = trial(control["offset_um"], variant)
            if experiment == "ramp":
                c["half_shift_knot"] = 1 if variant == "lead" else None
            gap = min(c["terminal"]["left_margin_m"], c["terminal"]["right_margin_m"])
            rows.append(dict(c, experiment=experiment, full_shift_knot=knot, vision=dict(control["vision"]),
                             correction_um=control["correction_um"], gap_m=gap))
    return rows


class LateralVideoTests(unittest.TestCase):
    @patch("cloud.offset_video.os.link")
    @patch("cloud.lateral_video._frame")
    def test_common_clock_and_offset_order(self, frame, link):
        for exp in ("lateral", "wrist", "early", "ramp"):
            variants = {"early": ["current", "early"], "ramp": ["short", "lead"]}.get(exp, ["fixed", "corrected"])
            for plate, mode, seed in (("A", "valid1", 1007), ("A", "valid2", 1008), ("B", "valid1", 2007)):
                frame.reset_mock()
                link.reset_mock()
                cases = ramps(exp) if exp in ("early", "ramp") else controls(exp)
                rows = [dict(c, plate=plate, mode=mode, seed=seed) for c in reversed(cases)]
                self.assertEqual(lateral.compose(MagicMock(), plate, rows), 450)
                self.assertEqual((frame.call_count, link.call_count), (273, 177))
                for i, offset in enumerate((-25, 0, 25)):
                    start, end = frame.call_args_list[91*i], frame.call_args_list[91*i+90]
                    self.assertEqual([r["offset_um"] for r in start.args[1]], [offset, offset])
                    self.assertEqual([r["variant"] for r in start.args[1]], variants)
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

    def test_reject_changed_timing_controls(self):
        rows = ramps()
        for change in (dict(variant="current"), dict(full_shift_knot=4), dict(gap_m=0), dict(vision=None),
                       dict(vision=dict(rows[1]["vision"], left_um=-24)), dict(experiment="wrist")):
            with patch.dict(rows[1], change), self.assertRaises(ValueError):
                lateral._pairs("A", rows)
        for row in rows[2:4]:
            row.update(vision=rows[0]["vision"], correction_um=rows[0]["correction_um"])
        with self.assertRaises(ValueError):
            lateral._pairs("A", rows)

    def test_reject_mislabelled_lead_or_unmatched_wrist_estimate(self):
        rows = ramps("ramp")
        for index, change in ((0, dict(half_shift_knot=1)), (1, dict(half_shift_knot=None)),
                              (1, dict(full_shift_knot=3)), (1, dict(variant="early")),
                              (1, dict(vision=dict(rows[0]["vision"], right_um=-21)))):
            with patch.dict(rows[index], change), self.assertRaises(ValueError):
                lateral._pairs("A", rows)
        del rows[0]["half_shift_knot"]
        with self.assertRaises(ValueError):
            lateral._pairs("A", rows)

    @patch("cloud.offset_video._draw_frame")
    def test_ramp_captions_distinguish_first_preview_from_shared_target(self, draw):
        pair = ramps("ramp")[:2]
        lateral._frame(Path("build"), pair, [], [], (0, 80), 0)
        labels, caption = draw.call_args.args[-2:]
        self.assertEqual(labels(pair[0], 0), ("Short ramp", "X target at 33 ms   0.00 µm"))
        self.assertEqual(labels(pair[1], 0), ("Lead ramp", "X target at 33 ms   -11.45 µm"))
        self.assertIn("Both X targets at 67 ms   -22.90 µm", caption)

    def test_ramp_report_names_shared_initial_target_and_signed_change(self):
        rows = ramps("ramp")
        rows[1]["terminal"]["left_margin_m"] = rows[1]["gap_m"] = 27e-6
        for c in rows:
            del c["trace"]
        protocol = dict(full_shift_knot=2, lead_half_shift_knot=1)
        data = dict(plate="A", experiment="ramp", results=rows[::-1], protocol=protocol)
        with tempfile.TemporaryDirectory() as root:
            run = Path(root)/("art_"+"a"*32)
            run.mkdir()
            (run/"summary.json").write_text(json.dumps(data))
            lateral.render_report(run, "station-ramp")
            page = (run/"report.html").read_text(encoding="utf8")
            self.assertIn("share the initial target", page)
            self.assertNotIn("first two arm targets", page)
            self.assertIn("Both command the full shift at 67 ms.", page)
            self.assertIn("Lead ramp</td><td>-22.90</td><td>27.000</td><td>+2.000", page)
            self.assertIn("Short ramp</td><td>-22.90</td><td>25.000</td><td>—", page)
            protocol["lead_half_shift_knot"] = 2
            (run/"summary.json").write_text(json.dumps(data))
            with self.assertRaises(ValueError):
                lateral.render_report(run, "station-ramp")

    @patch("cloud.offset_video._camera")
    @patch("cloud.offset_video._page", return_value=(MagicMock(), MagicMock()))
    @patch("cloud.offset_video._text")
    def test_timing_panels_keep_the_same_target_when_early_stops(self, text, page, camera):
        clock = video._clock(28)
        pair = ramps()[:2]
        pair[1].update(trial(-25, "early", 2))
        with patch("cloud.replan_video._text", text):
            lateral._frame(Path("build"), pair, [video._times(c, clock) for c in pair], clock, (0, 80), clock[24])
        labels = [c.args[3] for c in text.call_args_list]
        for label in ("Current ramp", "Earlier ramp", "Plate clearance", "Hold",
                      "Full X target   -22.90 µm · 133 ms", "Full X target   -22.90 µm · 100 ms"):
            self.assertIn(label, labels)
        self.assertNotIn("Uncorrected", labels)
        self.assertEqual([a.args[0].name for a in camera.call_args_list], ["24.ppm", "2.ppm"])

    def test_report_compares_completed_ramps_and_keeps_guard_stops(self):
        rows = ramps()
        rows[1]["terminal"]["left_margin_m"] = rows[1]["gap_m"] = 24e-6
        rows[5].update(trial(25, "early", 2))
        for c in rows:
            del c["trace"]
        protocol = dict(full_shift_knot=4, early_full_shift_knot=3)
        data = dict(plate="A", experiment="early", results=rows[::-1], protocol=protocol)
        with tempfile.TemporaryDirectory() as root:
            run = Path(root)/("art_"+"a"*32)
            run.mkdir()
            (run/"summary.json").write_text(json.dumps(data))
            lateral.render_report(run, "station-early")
            page = (run/"report.html").read_text(encoding="utf8")
            self.assertIn("first two arm targets", page)
            self.assertIn("Earlier ramp</td><td>-22.90</td><td>24.000</td><td>-1.000", page)
            self.assertIn("Earlier ramp</td><td>0.00</td><td>60.000</td><td>—", page)
            self.assertIn("Plate clearance", page)
            self.assertEqual(page.count("<td>Retained</td>"), 5)
            self.assertNotIn("Uncorrected", page)
            protocol["early_full_shift_knot"] = 4
            (run/"summary.json").write_text(json.dumps(data))
            with self.assertRaises(ValueError):
                lateral.render_report(run, "station-early")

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
