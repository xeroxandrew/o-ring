import csv
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from cloud import collection as c, launch, outward, policy, worker


class CollectionTests(unittest.TestCase):
    def test_outward_budget_and_scope(self):
        cfg = dict(phase="collection", cpu_second=1, gib_second=1, overhead_reserve=1)
        self.assertEqual(launch.estimate(cfg, "outward")[1], 24*3722+1)
        self.assertNotIn("outward", worker.INFERENCE)
        for plate, fixed, source in (("A", True, None), ("C", True, "hook-c-example"),
                                     ("A", False, "hook-a-example"), ("B", True, "hook-a-example")):
            with patch.object(launch, "lookup", return_value={"name": "YAM scripted collection"}):
                with self.assertRaises(launch.Blocked):
                    launch.launch(cfg, "outward", plate, "hook", replay_from=source, fixed_kernels=fixed)

    def test_outward_requires_all_pairs_and_convergence(self):
        trials = [dict(mode=mode, factor=level, commands_sha256=mode, correct=True, gap_m=1e-6)
                  for mode, level in outward.CASES]
        self.assertEqual(len(trials), 15)
        self.assertTrue(all(p["passed"] for p in outward.compare(trials)))
        with self.assertRaises(ValueError):
            outward.compare(trials[1:])
        trials[0]["gap_m"] = .8e-6
        self.assertFalse(outward.compare(trials)[0]["passed"])
        trials[0]["gap_m"] = 1e-6
        trials[-1]["correct"] = False
        self.assertFalse(outward.compare(trials)[-1]["passed"])
        trials[0]["commands_sha256"] = "drift"
        with self.assertRaises(ValueError):
            outward.compare(trials)

    def test_paired_replay_clock(self):
        for f in (1, 2, 4):
            item = dict.fromkeys(policy.FIELDS, 0)
            item.update(task="replay", frames=141, steps=831995*f, dt_s=6.25e-6/f,
                        elapsed_s=4.7, outcome="horizon")
            row = [str(item[k]) for k in policy.FIELDS]
            result = policy.check(row, [0]*141, "replay", 1, refinement=f)
            self.assertEqual(result["fine_steps"], 85328*f)
            if f != 1:
                with self.assertRaises(ValueError):
                    policy.check(row, [0]*141, "replay", 1)

    def test_control_requires_original_recording_and_fixed_kernels(self):
        cfg = dict(phase="collection", cpu_second=1, gib_second=1, overhead_reserve=1)
        self.assertEqual(launch.estimate(cfg), launch.estimate(cfg, "control"))
        self.assertNotIn("control", worker.INFERENCE)
        with self.assertRaises(launch.Blocked):
            launch.launch(cfg, "control", "A", "hook", fixed_kernels=True)
        with patch.object(launch, "lookup", return_value={"name": "YAM scripted collection"}):
            for plate, fixed in (("B", True), ("A", False)):
                with self.assertRaises(launch.Blocked):
                    launch.launch(cfg, "control", plate, "hook", replay_from="hook-a-example", fixed_kernels=fixed)

    def test_tracking_requires_full_trajectory_and_correct_negative(self):
        r = dict(frames=141, hits=0, limited=0, gap_m=.00001, overlap_m=.000002, min_camera_gap_m=.02,
                 engaged=1, lifted=1, retained=1, captured=1, cleared=1, arrived=1,
                 released=1, deposited=1, success=1, outcome="success")
        self.assertTrue(c.qualifies("edge", r))
        self.assertEqual(c.disposition("nominal", "deposited", r), "executable")
        for key, value in (("frames", 140), ("limited", 1), ("gap_m", 0), ("hits", 1),
                           ("min_camera_gap_m", .001), ("overlap_m", 5e-6), ("retained", 0)):
            self.assertFalse(c.qualifies("nominal", r | {key: value}))
            self.assertEqual(c.disposition("nominal", "deposited", r | {key: value}), "replay_failure")
        for mode in ("stay", "closed"):
            self.assertFalse(c.qualifies(mode, r))
            expected = dict(r, outcome="horizon", success=0, deposited=0, released=mode=="stay")
            self.assertTrue(c.qualifies(mode, expected))
            self.assertFalse(c.qualifies(mode, dict(expected, outcome="rigid_contact")))
            self.assertFalse(c.qualifies(mode, dict(expected, released=mode!="stay")))

    def test_scope(self):
        cfg = dict(phase="collection", cpu_second=1, gib_second=1, overhead_reserve=1)
        self.assertEqual(launch.estimate(cfg), (24*600, 24*1622+1))
        self.assertNotIn("collect", worker.INFERENCE)
        self.assertEqual(launch.estimate(cfg), launch.estimate(cfg, "collect"))
        for plate, tool, fixed in (("A", "hook", False), ("C", "hook", True), ("B", "probe", True)):
            with self.assertRaises(launch.Blocked):
                launch.launch(cfg, "collect", plate, tool, fixed_kernels=fixed)
        with self.assertRaises(ValueError):
            c.plan("C")

    def test_separate_controls_and_failures(self):
        plans = c.plan("A")+c.plan("B")
        self.assertEqual(len(plans), 12)
        self.assertEqual({(p["split"], p["group"]) for p in plans}, {("development", "scripted-deposit-v1")})
        self.assertEqual(sum(p["control"] for p in plans), 4)
        good = dict(success=True, outcome="success")
        for case in ("closed", "stay"):
            self.assertEqual(c.disposition(case, "deposited", good), "negative_control")
        self.assertEqual(c.disposition("limit", "held", good), "script_failure")
        for stop, expected in (("grip_loss", "replay_failure"), ("invalid_overlap", "invalid_replay")):
            self.assertEqual(c.disposition("edge", "deposited", dict(success=False, outcome=stop)), expected)

    def test_manifest_last(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)/"sample"
            root.mkdir()
            member = root/"scene.json"
            member.write_text("{}")
            meta = c.seal(root, dict(version=1))
            c.persist(root, Path(tmp)/"copy", meta)
            self.assertEqual(meta["files"], 1)
            self.assertEqual(c._inventory(root), json.loads((root/"manifest.json").read_text())["files"])
            member.write_text("[]")
            with self.assertRaisesRegex(ValueError, "differs"):
                c.persist(root, Path(tmp)/"bad", meta)
            self.assertFalse((Path(tmp)/"bad"/"manifest.json").exists())
            (root/"raw.bin").touch()
            with self.assertRaisesRegex(ValueError, "Unexpected"):
                c.seal(root, {})

    @patch.object(c, "STEPS", 2)
    def test_atomic_observations(self):
        rows, labels = [], []
        views = [dict(frame=i, camera=k) for i in range(2) for k in c.CAMERAS]
        for i, (a, b) in enumerate([(0, 1333), (1333, 2667)]):
            r = dict(frame=i, tick=a, next_tick=b, time_s=a*25e-6, next_time_s=b*25e-6)
            for name in ("state", "next", "command", "applied", "velocity"):
                r.update({f"{name}_{j}": j+i+int(name=="next") for j in range(14)})
            rows.append(r)
            labels.append(dict(frame=i, time_s=a*25e-6, **{str(j): 0 for j in range(316)}))

        def read():
            with patch.object(c, "_read", side_effect=[rows, labels, views]):
                return c.transitions(Path("."))
        self.assertEqual(read(), rows)
        for row, key, wrong in ((rows[1], "state_7", 0), (rows[0], "velocity_6", float("nan")),
                                (labels[1], "time_s", 0), (views[1], "camera", "right_wrist_cam"),
                                (rows[1], "next_tick", 2668)):
            with patch.dict(row, {key: wrong}), self.assertRaises(ValueError):
                read()

    def test_early_guard_preserves_exact_command(self):
        rows = [{f"{name}_{j}": j for name in ("state", "command") for j in range(14)}]
        fields = dict.fromkeys(policy.FIELDS, 0)
        fields.update(task="replay", frames=1, steps=16, elapsed_s=6.25e-6, dt_s=6.25e-6,
                      outcome="plate_clearance")
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/"camera_gap.txt").write_text("0.1")
            (root/"pair.txt").write_text("plate")
            with (root/"result.csv").open("w", newline="") as fh:
                csv.writer(fh).writerow(fields.values())
            line = [0, 0, 6.25e-6, 0, 0] + list(range(14))*4
            with (root/"states.csv").open("w", newline="") as fh:
                csv.writer(fh).writerow(line)
            self.assertEqual(c.check_replay(root, rows)["outcome"], "plate_clearance")
            for key in ("state_6", "command_13"):
                with patch.dict(rows[0], {key: 1}), self.assertRaises(ValueError):
                    c.check_replay(root, rows)
