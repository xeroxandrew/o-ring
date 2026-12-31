import csv
from datetime import UTC, datetime, timedelta
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from cloud import launch, paths, path_video, worker


def sample(step, t):
    row = dict.fromkeys(paths.HEADER, 0.)
    return dict(row, step=step, t_s=t, left_qw=1., right_qw=1., left_x_m=-.014, right_x_m=.014)


class PathTests(unittest.TestCase):
    def test_report_differentiates_mount_and_moving_pads(self):
        ref = sample(40, .001)
        row = dict(ref, left_x_m=-.013, left_z_m=.002, right_tip_z_m=-.0003,
                   left_qw=-1., right_qw=math.sqrt(.5), right_qx=math.sqrt(.5))
        delta = paths._offsets(row, ref)
        self.assertAlmostEqual(delta["left_dr_um"], -1000)
        self.assertAlmostEqual(delta["left_dz_um"], 2000)
        self.assertAlmostEqual(delta["left_d_um"], 1000*math.sqrt(5))
        self.assertEqual(delta["left_angle_mrad"], 0)
        self.assertAlmostEqual(delta["right_angle_mrad"], math.pi*500)
        self.assertEqual(delta["right_d_um"], 0)
        self.assertAlmostEqual(delta["right_tip_d_um"], 300)
        self.assertEqual(delta["right_heel_d_um"], 0)
        self.assertGreaterEqual(path_video._scale([delta])[0], 2000)
        with self.assertRaises(ValueError):
            paths._offsets(row, dict(ref, t_s=.00101))

    def test_match_stops_by_step_and_exclude_clip_targets(self):
        start, early, late = sample(1, 0), sample(16, .001), sample(32, .002)
        actual, ref = [0.]*61, [0.]*61
        for j in (11, 18, 25, 32):
            actual[j] = 1.
        actual[19] = .002
        item = {}
        rows = [start, dict(late, right_y_m=.0002)]
        trace = paths.compare(item, rows, [actual], [start, early, late], [ref])
        self.assertEqual(len(trace), 2)
        self.assertEqual(item["terminal"]["step"], 32)
        self.assertAlmostEqual(item["peak_um"][1], 200)
        self.assertEqual(item["replans"][0]["joint_rms_mrad"], [0, 0])
        self.assertAlmostEqual(item["replans"][0]["target_rms_mrad"][0], 2/math.sqrt(6))
        for baseline in ([start, early], [dict(start, left_x_m=1.), late], [start, dict(late, t_s=.004)]):
            with self.assertRaises(ValueError):
                paths.compare({}, rows, [actual], baseline, [ref])

    def test_require_terminal_solve_and_reject_wrong_times(self):
        dt = 6.25e-6
        result = dict(dt_s=dt, first_dt_s=dt/16, elapsed_s=dt, frame_starts_s=[0], steps=16)
        last = sample(16, 15*dt/16)
        with TemporaryDirectory() as tmp:
            out = Path(tmp)
            def check(stop):
                with (out/"paths.csv").open("w", newline="") as f:
                    writer = csv.DictWriter(f, fieldnames=paths.HEADER)
                    writer.writeheader()
                    writer.writerows([sample(1, 0), stop])
                return paths._path(out, result)
            self.assertEqual(check(last)[-1], last)
            for bad in (dict(last, t_s=dt), dict(last, step=15), dict(last, right_qw=0),
                        dict(last, left_z_m=float("nan"))):
                with self.assertRaises(ValueError):
                    check(bad)

    def test_approved_gpu_phase_is_separate_and_fixed(self):
        cfg = dict(phase="paths", gpu_second=2, cpu_second=1, gib_second=1, gpu_overhead=7,
                   gpu_reserve=190000, max_runs=1, allocation=190000, lifetime_limit=400000,
                   verified_credit=400000, workspace_limit=400000, cycle_baseline=0, overage_checks_passed=True,
                   approved_until_utc=(datetime.now(UTC)+timedelta(hours=1)).isoformat())
        self.assertIn("paths", worker.PAIRED)
        self.assertEqual(launch.estimate(cfg), (74*960, 74*2522+7))
        self.assertEqual(launch.check(cfg, [], 0, 0, "paths"), 190000)
        for phase, experiment in (("slides","paths"), ("paths","slides"), ("paths","approach")):
            with self.assertRaises(launch.Blocked):
                launch.check(dict(cfg, phase=phase), [], 0, 0, experiment)
        with patch("cloud.launch.draft_id", side_effect=AssertionError):
            for plate, fixed, primed in (("A",False,True), ("B",True,False), ("C",True,True)):
                with self.assertRaises(launch.Blocked):
                    launch.launch(cfg, "paths", plate, "hook", fixed_kernels=fixed, primed=primed)
