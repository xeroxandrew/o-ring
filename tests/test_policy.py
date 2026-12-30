import io
import json
import struct
import unittest
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory
from decimal import Decimal
from types import SimpleNamespace

from cloud import launch, policy


class PolicyTests(unittest.TestCase):
    def test_impact_metadata_and_matching_time(self):
        for n in (96, 192):
            for half in (True, False):
                for factor in (8, 16):
                    self.assertIn((n, half, factor), policy.IMPACTS)
        self.assertNotIn("impact", launch.INFERENCE)
        with TemporaryDirectory() as tmp:
            path = Path(tmp)
            item = dict(dt_s=6.25e-6/8, steps=9)
            (path/"impact.csv").write_text("-1,0,0,0,0,0,0\n6.25e-6,0,0,0,0,0\n")
            self.assertEqual(len(policy.impact_check(path, item, (192, True, 8))), 1)
            self.assertTrue(item["shifted"])
            with self.assertRaises(ValueError):
                policy.impact_check(path, item, (192, False, 16))
            item.update(steps=10)
            with self.assertRaises(ValueError):
                policy.impact_check(path, item, (192, False, 8))

    def test_wire(self):
        q = struct.pack("<14f", *range(14))
        images = b"".join(bytes([v])*policy.PIXELS for v in range(3))
        data = b"".join(struct.pack("<I", i) + q + images for i in (0, 4))
        p = SimpleNamespace(stdout=io.BytesIO(data), stdin=io.BytesIO())
        self.assertEqual(policy.respond(p, None, "mock", 4), [0, 0])
        self.assertEqual(p.stdin.getvalue(), q*32)
        for payload in [data[:-1], data[4:], data[:4]+q+b"A"*len(images)]:
            p.stdout = io.BytesIO(payload)
            with self.assertRaises(ValueError):
                policy.respond(p, None, "mock", 4)
        p.stdout = io.BytesIO(data)
        with self.assertRaises(ValueError):
            policy.respond(p, None, "ring", 4)

    def test_fine_start_and_camera_controls(self):
        self.assertEqual([x[1:] for x in policy.CASES["pi05refined"]],
                         [x[1:] for x in policy.CASES["pi05ring"]])
        self.assertEqual(policy.FOCUS, ("guard_prefix", "wide", "protected"))
        for steps, elapsed in ((1200, 1200*6.25e-6/16), (5333*16+10, 5343*6.25e-6)):
            row = ["refined", "1", str(steps), str(elapsed), "6.25e-6", "camera_clearance"]
            row += ["0"]*(len(policy.FIELDS)-len(row))
            self.assertEqual(policy.check(row, [55], "refined", 4)["fine_steps"], min(steps, 5333*16))
            row[3] = str(steps*6.25e-6)
            with self.assertRaises(ValueError):
                policy.check(row, [55], "refined", 4)

    def test_stock_controls_cannot_replace_model_predictions(self):
        self.assertEqual([(task.removeprefix("demo_"), seed, window)
                          for task, seed, window in policy.CASES["stockcheck"]],
                         policy.CASES["pi05block"])
        sample = bytes(4+56) + b"".join(bytes([v])*policy.PIXELS for v in range(3))
        for task in policy.STOCK:
            proc = SimpleNamespace(stdout=io.BytesIO(sample), stdin=io.BytesIO())
            self.assertEqual(policy.respond(proc, None, "demo_"+task, 4), [0])
            proc.stdout.seek(0)
            with self.assertRaises(ValueError):
                policy.respond(proc, None, task, 4)

    def test_completed_and_partial_chunks(self):
        row = ["ring", "5", "100", ".01", ".0001", "plate_clearance"] + ["0"]*(len(policy.FIELDS)-6)
        self.assertEqual(policy.check(row, [10, 15], "ring", 4)["frames"], 5)
        with self.assertRaises(ValueError):
            policy.check(row, [10], "ring", 4)
        row[5] = "success"
        with self.assertRaises(ValueError):
            policy.check(row, [10, 15], "ring", 4)

    def test_guard_replay_uses_the_recorded_targets(self):
        header = bytes(56) + b"".join(bytes([v])*policy.PIXELS for v in range(3))
        data = b"".join(struct.pack("<I", k) + header for k in (0, 4))
        tape = [struct.pack("<14f", *([i+1]*14)) for i in range(5)]
        def process():
            return SimpleNamespace(stdout=io.BytesIO(data), stdin=io.BytesIO())
        proc = process()
        policy.respond(proc, None, "guard_prefix", 4, tape)
        self.assertEqual(proc.stdin.getvalue(), b"".join(tape) + bytes(11*56) + tape[4] + bytes(15*56))
        for bad in (None, tape[:4]):
            with self.assertRaises(ValueError):
                policy.respond(process(), None, "guard_prefix", 4, bad)
        with self.assertRaises(ValueError):
            policy.respond(process(), object(), "guard_prefix", 4, tape)

    def test_guard_source_is_required_and_exclusive(self):
        for experiment, source in (("guardcheck", None), ("interface", "hook-a-123456789abc")):
            with self.assertRaisesRegex(launch.Blocked, "replay-from"):
                launch.launch({"phase": "policy"}, experiment, "A", "hook", "station-example", source)

    def test_refined_source_only_replays_first_impact(self):
        source = dict(artifact_id="test", git_commit="commit", video={"sha256": "digest"})
        summary = dict(experiment="pi05refined", plate="B", replay_identical=True,
                       protocol=dict(cases=policy.CASES["pi05refined"]))
        header = "case,frame," + ",".join(f"target_{i}" for i in range(14))
        data = (header + "\n0,0," + ",".join(map(str, range(14)))).encode()
        def read(volume, key, name):
            return source, json.dumps(summary).encode() if name == "summary.json" else data
        with patch("cloud.artifacts.read_remote", side_effect=read):
            result = policy.guard_inputs("volume", source, "B", "impact")
            self.assertEqual(result["source_experiment"], "pi05refined")
            self.assertEqual(result["inputs"]["impact"][0], [struct.pack("<14f", *range(14))])
            for plate, task in (("A", "impact"), ("B", "guardcheck"), ("B", "focus")):
                with self.assertRaisesRegex(ValueError, "protocol"):
                    policy.guard_inputs("volume", source, plate, task)
            summary["protocol"]["cases"] = policy.CASES["pi05ring"]
            with self.assertRaisesRegex(ValueError, "protocol"):
                policy.guard_inputs("volume", source, "B", "impact")

    def test_independent_reservations(self):
        cfg = dict(phase="policy", cpu_runs=1, gpu_runs=1, max_runs=2,
                   allocation=20000, verified_credit=20000, lifetime_limit=20000,
                   cycle_baseline=0, workspace_limit=20000, cpu_second=1, gib_second=1,
                   gpu_second=1, gpu_overhead=3, overhead_reserve=1,
                   per_run_reserve=9000, gpu_reserve=120000,
                   overage_checks_passed=True, approved_until_utc="2099-01-01T00:00:00+00:00")
        _, upper = launch.estimate(cfg, "pi05ring")
        self.assertEqual(upper, Decimal(69*1622+3))
        self.assertEqual(launch.estimate(cfg, "pi05refined")[1], Decimal(73*2522+3))
        self.assertEqual(launch.estimate(cfg), launch.estimate(cfg, "pi05refined"))
        cfg.update(allocation=130000, verified_credit=130000, lifetime_limit=130000,
                   workspace_limit=130000)
        ledger = [dict(event="reserve", experiment="pi05block", phase="policy", amount=120000)]
        with self.assertRaises(launch.Blocked):
            launch.check(cfg, ledger, 0, 0, "pi05ring")
        self.assertEqual(launch.check(cfg, ledger, 0, 0, "interface"), 9000)
        with self.assertRaises(launch.Blocked):
            launch.check(cfg, [], 0, 1, "pi05ring")
