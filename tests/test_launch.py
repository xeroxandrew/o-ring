import contextlib
from datetime import UTC, datetime, timedelta
from decimal import Decimal
import hashlib
import json
from pathlib import Path
import tempfile
from threading import Barrier, Event, current_thread
import unittest
from unittest.mock import Mock, patch

from cloud import artifacts, launch
from cloud.trials import DUAL_ARM, SHALLOW


class LaunchTests(unittest.TestCase):
    def setUp(self):
        # Arbitrary unitless values for testing accounting invariants.
        self.cfg = dict(cpu_second=1, gib_second=1, overhead_reserve=50,
                        per_run_reserve=5000, max_runs=4, allocation=10000,
                        workspace_limit=14000, verified_credit=15000, cycle_baseline=0,
                        lifetime_limit=18000, overage_checks_passed=True,
                        approved_until_utc=(datetime.now(UTC) + timedelta(hours=1)).isoformat())

    def test_estimate_and_reservations(self):
        self.assertEqual(launch.estimate(self.cfg), (1200, 4270))
        self.assertEqual(launch.check(self.cfg, [], 0, 0), 5000)
        rows = [{"event": "reserve", "amount": 5000}, {"event": "failed"}]
        self.assertEqual(launch.check(self.cfg, rows, 1, 0), 5000)
        with self.assertRaises(launch.Blocked):
            launch.check(self.cfg, rows * 2, 0, 0)
        with self.assertRaises(launch.Blocked):
            launch.check(self.cfg, [], Decimal("5000.01"), 0)

    def test_mixed_settlement_retains_failures_and_charges_the_full_interval(self):
        a = dict(event="reserve", phase="past", amount=9, artifact_id="a", workspace_metered=1)
        b = dict(a, artifact_id="b", amount=5, workspace_metered=2)
        c = dict(a, artifact_id="c", amount=4)
        history = [a, dict(event="failed", artifact_id="a"), dict(event="complete", artifact_id="a"),
                   dict(event="meter", workspace_metered=3, resource_sum=4),
                   b, dict(event="complete", artifact_id="b"), c, dict(event="complete", artifact_id="c")]
        settle = dict(event="settle", phase="past", completed=["b", "c"], failed=["a"],
                      approved=True, release=5, workspace_metered=4)
        # Keep all of a reserved, charging even its usage against b and c.
        self.assertEqual(launch.outstanding(history+[settle], "new"), 13)
        next_run = dict(a, phase="other", artifact_id="d", workspace_metered=5)
        later = history+[next_run, dict(event="meter", workspace_metered=10)]
        self.assertEqual(launch.outstanding(later+[dict(settle, workspace_metered=5)], "new"), 22)
        more = dict(settle, previous_release=5, release=1)
        self.assertEqual(launch.outstanding(history+[settle, more], "new"), 12)
        legacy = {k: v for k, v in settle.items() if k != "failed"}
        for rows in (history+[legacy], history+[dict(legacy, completed=["a", "b", "c"])],
                     history+[dict(settle, failed=[])], history+[dict(settle, failed=["a", "b"])],
                     history+[dict(settle, completed=["b"])], history+[dict(settle, completed=["c", "b"])],
                     history+[dict(settle, release=7)], history+[dict(settle, workspace_metered=3)],
                     history+[dict(settle, approved=False)], history[:-1]+[settle],
                     history[:-1]+[dict(settle, completed=["b"], failed=["a", "c"])],
                     history+[settle, more, more], history+[settle, dict(more, release=2)],
                     history+[settle, dict(event="failed", artifact_id="b")], later+[settle]):
            with self.subTest(rows=rows), self.assertRaises(launch.Blocked):
                launch.outstanding(rows, "new")

    def test_offset_correction_reserves_cpu_and_gpu_separately(self):
        cfg = dict(self.cfg, phase="adjust", gpu_second=2, gpu_overhead=7, per_run_reserve=90000,
                   gpu_reserve=280000, cpu_runs=5, gpu_runs=4, max_runs=9, allocation=1570000,
                   lifetime_limit=2000000, verified_credit=2000000, workspace_limit=2000000)
        self.assertEqual(launch.estimate(cfg, "isolate"), (24*1440, 24*3722+50))
        self.assertEqual(launch.estimate(cfg), launch.estimate(cfg, "adjust"))
        for name, n, reserve in (("isolate", 5, 90000), ("adjust", 4, 280000)):
            self.assertEqual(launch.PHASE[name], "adjust")
            row = dict(event="reserve", phase="adjust", experiment=name, amount=reserve)
            self.assertEqual(launch.check(cfg, [row]*(n-1), 0, 0, name), reserve)
            with self.assertRaisesRegex(launch.Blocked, "worker type"):
                launch.check(cfg, [row]*n, 0, 0, name)
            with self.assertRaises(launch.Blocked):
                launch.check(dict(cfg, phase="offset"), [], 0, 0, name)
        with self.assertRaises(launch.Blocked):
            launch.check(cfg, [], 0, 0, "offset")

    def test_estimate_matches_parallel_worker(self):
        cfg = dict(self.cfg, phase="extraction", allocation=15000, workspace_limit=15000)
        for experiment in ("bend", "depth", "refine", "damping", "threshold"):
            with self.subTest(experiment=experiment):
                self.assertEqual(launch.estimate(cfg, experiment), (1920, 6802))
                with self.assertRaisesRegex(launch.Blocked, "Reservation below"):
                    launch.check(cfg, [], 0, 0, experiment)
                self.assertEqual(launch.check(dict(cfg, per_run_reserve=6802), [], 0, 0, experiment), 6802)
        for experiment in (None, *DUAL_ARM):
            with self.subTest(experiment=experiment):
                self.assertEqual(launch.estimate(cfg, experiment), (3840, 11602))
                with self.assertRaisesRegex(launch.Blocked, "Reservation below"):
                    launch.check(dict(cfg, per_run_reserve=11601), [], 0, 0, experiment)
                self.assertEqual(launch.check(dict(cfg, per_run_reserve=11602), [], 0, 0, experiment), 11602)
        self.assertEqual(launch.estimate(cfg, "margin"), (1200, 4270))
        self.assertEqual(launch.check(cfg, [], 0, 0, "margin"), 5000)

    def mock_modal(self):
        sdk = Mock()
        image = sdk.Image.debian_slim.return_value
        for method in ("apt_install", "pip_install", "run_commands", "add_local_file", "env"):
            getattr(image, method).return_value = image
        sdk.App.return_value.function.return_value = lambda func: func
        return sdk

    def test_parallel_worker_limits(self):
        from cloud.worker import make_job
        sdk = self.mock_modal()
        with patch.dict("sys.modules", {"modal": sdk}):
            for name in ("bend", "margin", *SHALLOW, *DUAL_ARM):
                with self.subTest(experiment=name):
                    app, _ = make_job("example", name)
                    limits = app.function.call_args.kwargs
                    self.assertEqual(limits["cpu"], (2, 2) if name == "margin" else (8, 8))
                    self.assertEqual(limits["memory"], (8192, 8192))
                    self.assertEqual(limits["max_containers"], 1)
                    self.assertEqual(limits["retries"], 0)
                    self.assertEqual(limits["timeout"], 600 if name in DUAL_ARM else 300)
                    self.assertEqual(limits["startup_timeout"], 120)
                    self.assertEqual(limits["scaledown_window"], 2)

    def test_arm_handoff_has_a_separate_gpu_budget_from_capture_and_preview(self):
        cfg = dict(self.cfg, phase="armhandoff", gpu_second=2, gpu_overhead=7, gpu_reserve=190000,
                   allocation=380000, lifetime_limit=800000, verified_credit=800000, workspace_limit=800000)
        self.assertEqual(launch.PHASE["handoff"], "extraction")
        self.assertEqual(launch.PHASE["armhandoff"], "armhandoff")
        self.assertEqual(launch.estimate(cfg), (74*960, 74*2522+7))
        self.assertEqual(launch.check(cfg, [], 0, 0, "armhandoff"), 190000)
        for name in ("handoff", "preview", "approach", "lora"):
            with self.subTest(name=name), self.assertRaises(launch.Blocked):
                launch.check(cfg, [], 0, 0, name)
            with self.subTest(name=name), self.assertRaises(launch.Blocked):
                launch.check(dict(cfg, phase=launch.PHASE[name]), [], 0, 0, "armhandoff")

    def test_bounded_launch_shares_one_deadline_across_restarts(self):
        app, job = Mock(), Mock()
        with patch("cloud.launch.time.time", return_value=123), patch("cloud.launch.threading.Timer") as timer:
            for failure in (False, True):
                timer.reset_mock()
                job.remote.reset_mock()
                job.remote.side_effect = TimeoutError if failure else None
                if failure:
                    with self.assertRaises(TimeoutError):
                        launch._bounded_call(app, job, "input", fixed_kernels=True)
                else:
                    self.assertIs(launch._bounded_call(app, job, "input", fixed_kernels=True), job.remote.return_value)
                timer.assert_called_once_with(3600, app.stop)
                timer.return_value.start.assert_called_once_with()
                timer.return_value.cancel.assert_called_once_with()
                job.remote.assert_called_once_with("input", fixed_kernels=True, deadline=3723)

    def test_bounded_replans_use_their_own_gpu_reservations(self):
        cfg = dict(self.cfg, phase="bounded", gpu_second=2, gpu_overhead=7, gpu_reserve=280000,
                   max_runs=2, allocation=560000, lifetime_limit=800000, verified_credit=800000, workspace_limit=800000)
        self.assertEqual(launch.estimate(cfg), (74*1440, 74*3722+7))
        slot = dict(event="reserve", phase="bounded", experiment="bounded", amount=280000)
        self.assertEqual(launch.check(cfg, [slot], 0, 0, "bounded"), 280000)
        with self.assertRaises(launch.Blocked):
            launch.check(cfg, [slot, slot], 0, 0, "bounded")
        for name in ("armhandoff", "handoffguards", "lora", "approachcheck"):
            with self.subTest(name=name), self.assertRaises(launch.Blocked):
                launch.check(cfg, [], 0, 0, name)
            with self.subTest(name=name), self.assertRaises(launch.Blocked):
                launch.check(dict(cfg, phase=launch.PHASE[name]), [], 0, 0, "bounded")

    def test_replan_limits_cpu_and_gpu_separately_within_one_phase(self):
        cfg = dict(self.cfg, phase="replan", gpu_second=2, gpu_overhead=7, per_run_reserve=90000,
                   gpu_reserve=280000, cpu_runs=10, gpu_runs=3, max_runs=13, allocation=1740000,
                   lifetime_limit=2000000, verified_credit=2000000, workspace_limit=2000000)
        self.assertEqual(launch.estimate(cfg, "replan"), (24*1440, 24*3722+50))
        self.assertEqual(launch.estimate(cfg, "steer"), (74*1440, 74*3722+7))
        self.assertEqual(launch.estimate(cfg), launch.estimate(cfg, "steer"))
        cpu = dict(event="reserve", phase="replan", experiment="replan", amount=90000)
        gpu = dict(event="reserve", phase="replan", experiment="steer", amount=280000)
        for slot, full, other in [(cpu, [cpu]*10, [gpu]*3), (gpu, [gpu]*3, [cpu]*10)]:
            name = slot["experiment"]
            self.assertEqual(launch.PHASE[name], "replan")
            self.assertEqual(launch.check(cfg, full[:-1]+other, 0, 0, name), slot["amount"])
            with self.assertRaisesRegex(launch.Blocked, "worker type"):
                launch.check(cfg, full, 0, 0, name)
            with self.assertRaises(launch.Blocked):
                launch.check(dict(cfg, phase="bounded"), [], 0, 0, name)
        for name in ("bounded", "handoffguards", "lora", "approachcheck"):
            with self.subTest(name=name), self.assertRaises(launch.Blocked):
                launch.check(cfg, [], 0, 0, name)

    def test_speed_uses_the_verified_pilot_without_a_checkpoint(self):
        cfg = dict(phase="speed")
        opts = dict(plate="A", grid="valid1", tool="hook", primed=True, fixed_kernels=True, video_draft="station-speed")
        for change in (dict(primed=False), dict(fixed_kernels=False), dict(plate="AB"), dict(plate="C"),
                       dict(grid=None), dict(grid="test1"), dict(plate="B", grid="valid2"),
                       dict(replay_from="hook-a-"+"a"*12), dict(grid="seat"), dict(reload=True)):
            with self.assertRaises(launch.Blocked):
                launch.launch(cfg, "speed", **dict(opts, **change))
        with (tempfile.TemporaryDirectory() as folder, patch.object(launch, "PRIVATE", Path(folder)),
              patch.object(launch, "LEDGER", Path(folder)/"ledger"), patch.object(launch, "draft_id"),
              patch.object(launch, "current_source"), patch.object(launch, "volume_name", return_value="example"),
              patch.object(launch, "_approach_source", side_effect=AssertionError),
              patch.object(launch, "_validation_source", side_effect=AssertionError),
              patch("cloud.ten.validate") as validate, patch.object(launch, "usage", return_value=(0, 0, 0, 0)),
              patch.object(launch, "check"), patch.object(launch, "record") as record, patch.object(launch, "reconcile"),
              patch("cloud.worker.make_job", return_value=(Mock(), Mock())) as make, patch("builtins.print"),
              patch.object(launch, "_bounded_call", return_value=dict(failure="simulation", detail="mock")) as run):
            make.return_value[0].run.return_value = contextlib.nullcontext()
            pilot = launch.PRIVATE/"pilot-index.json"
            pilot.write_bytes(b"{}")
            with self.assertRaisesRegex(launch.Blocked, "pilot index"):
                launch.launch(cfg, "speed", **opts)
            record.assert_not_called()
            launch.LEDGER.write_text(json.dumps(dict(event="complete", index_sha256=hashlib.sha256(b"{}").hexdigest())))
            for plate, grid in (("A", "valid1"), ("A", "valid2"), ("B", None)):
                with self.assertRaisesRegex(launch.Blocked, "simulation"):
                    launch.launch(cfg, "speed", **dict(opts, plate=plate, grid=grid))
                self.assertEqual(run.call_args.kwargs, dict(fixed_kernels=True,
                    replay=dict(controller="primed", experiment="speed", pins={}, grid=grid or "valid1")))
            self.assertEqual(validate.call_count, 3)
            self.assertEqual(launch.PHASE["speed"], "speed")
            self.assertNotIn("speed", launch.GPU)

    @patch("cloud.launch.command", side_effect=AssertionError)
    def test_cross_requires_fixed_kernels_and_matching_starts(self, command):
        opts = dict(plate="AB", grid="fixed", tool="hook", primed=True, fixed_kernels=True)
        for change in (dict(plate="A"), dict(plate="C"), dict(plate="B", grid="repeat2"),
                       dict(grid="fixed1"), dict(grid="test"), dict(grid=None), dict(replay_from="source"),
                       dict(tool="probe"), dict(primed=False), dict(fixed_kernels=False), dict(reload=True)):
            with self.subTest(change=change), self.assertRaises(launch.Blocked):
                launch.launch(dict(phase="cross"), "cross", **dict(opts, **change))
        self.assertEqual(launch.PHASE["cross"], "cross")
        self.assertNotIn("cross", launch.GPU)
        self.assertEqual(launch._batch_starts("cross", "AB", "measured"), [("AB", "measured")])
        with self.assertRaises(launch.Blocked):
            launch._batch_starts("cross", "A", "measured")
        self.assertEqual(launch._batch_starts("cross", "AB", "repeat"),
                         [("A", "repeat1"), ("A", "repeat2"), ("B", "repeat1")])
        for plate, grid in launch._batch_starts("cross", "AB", "fixed"):
            self.assertEqual(launch._batch_starts("cross", plate, grid), [(plate, grid)])
        command.assert_not_called()

    @patch("cloud.launch.command", side_effect=AssertionError)
    def test_retention_rejects_other_starts_and_phases(self, command):
        self.assertEqual(launch.PHASE["retention"], "retention")
        self.assertNotIn("retention", launch.GPU)
        for group in ("core", "mix"):
            batch = launch._batch_starts("retention", "AB", group)
            self.assertEqual(batch, [("A", group+"1"), ("A", group+"2"), ("B", group+"1")])
            for plate, grid in batch:
                self.assertEqual(launch._batch_starts("retention", plate, grid), [(plate, grid)])
        self.assertEqual(launch._batch_starts("retention", "AB", "all"),
                         [("A", "core1"), ("A", "core2"), ("B", "core1"),
                          ("A", "mix1"), ("A", "mix2"), ("B", "mix1")])
        opts = dict(plate="AB", grid="core", tool="hook", primed=True, fixed_kernels=True)
        for change in (dict(plate="A"), dict(plate="C"), dict(plate="B", grid="mix2"), dict(plate="A", grid="all"),
                       dict(grid="core1"), dict(grid="measured"), dict(grid=None), dict(replay_from="source"),
                       dict(tool="probe"), dict(primed=False), dict(fixed_kernels=False), dict(reload=True)):
            with self.subTest(change=change), self.assertRaises(launch.Blocked):
                launch.launch(dict(phase="retention"), "retention", **dict(opts, **change))
        with self.assertRaises(launch.Blocked):
            launch.launch(dict(phase="cross"), "retention", **opts)
        with self.assertRaises(launch.Blocked):
            launch.launch(dict(phase="cross"), "cross", **dict(opts, grid="all"))
        command.assert_not_called()

    @patch("cloud.launch.command", side_effect=AssertionError)
    def test_offset_limits_live_feedback_to_approved_starts_and_phase(self, command):
        self.assertEqual(launch.PHASE["offset"], "offset")
        self.assertIn("offset", launch.GPU)
        cfg = dict(self.cfg, phase="offset", gpu_second=2, gpu_overhead=7)
        self.assertEqual(launch.estimate(cfg), (74*1440, 74*3722+7))
        starts = [("A", "valid1"), ("A", "valid2"), ("B", "valid1")]
        self.assertEqual(launch._batch_starts("offset", "AB", "all"), starts)
        for p, g in starts:
            self.assertEqual(launch._batch_starts("offset", p, g), [(p, g)])
        opts = dict(plate="AB", grid="all", tool="hook", primed=True, fixed_kernels=True,
                    video_draft="station-offset")
        for change in (dict(plate="A"), dict(plate="C", grid="valid1"), dict(plate="B", grid="valid2"),
                       dict(plate="A", grid="test1"), dict(grid="valid1"), dict(grid=None),
                       dict(replay_from="source"), dict(tool="probe"), dict(primed=False),
                       dict(fixed_kernels=False), dict(reload=True), dict(video_draft=None)):
            with self.subTest(change=change), self.assertRaises(launch.Blocked):
                launch.launch(cfg, "offset", **dict(opts, **change))
        for other in ("steer", "retention", "approach", "lora"):
            with self.assertRaises(launch.Blocked):
                launch.launch(dict(cfg, phase=launch.PHASE[other]), "offset", **opts)
            with self.assertRaises(launch.Blocked):
                launch.check(cfg, [], 0, 0, other)
        command.assert_not_called()

    def test_live_arms_require_separate_gpu_reservations(self):
        cfg = dict(self.cfg, phase="livearms", gpu_second=2, gpu_overhead=7, gpu_reserve=280000,
                   max_runs=3, allocation=840000, lifetime_limit=840000, verified_credit=840000, workspace_limit=840000)
        self.assertEqual(launch.PHASE["livearms"], "livearms")
        self.assertIn("livearms", launch.GPU)
        self.assertEqual(launch.estimate(cfg), (78*1368, 78*3542+7))
        row = dict(event="reserve", phase="livearms", experiment="livearms", amount=280000)
        self.assertEqual(launch.check(cfg, [row]*2, 0, 0, "livearms"), 280000)
        with self.assertRaisesRegex(launch.Blocked, "run limit"):
            launch.check(cfg, [row]*3, 0, 0, "livearms")
        for other in ("adjust", "offset", "receiver"):
            with self.assertRaises(launch.Blocked):
                launch.check(dict(cfg, phase=other), [], 0, 0, "livearms")
            with self.assertRaises(launch.Blocked):
                launch.check(cfg, [], 0, 0, other)

    def test_known_and_wrist_offsets_share_one_cpu_allocation(self):
        cfg = dict(self.cfg, phase="lateral", max_runs=3, per_run_reserve=110000, allocation=330000,
                   lifetime_limit=330000, verified_credit=330000, workspace_limit=330000)
        self.assertEqual(launch.estimate(cfg), (28*1440, 28*3722+50))
        rows = []
        for name in ("lateral", "wrist", "lateral"):
            self.assertEqual(launch.PHASE[name], "lateral")
            self.assertNotIn(name, launch.GPU)
            self.assertEqual(launch.estimate(cfg, name), launch.estimate(cfg))
            self.assertEqual(launch.check(cfg, rows, 0, 0, name), 110000)
            rows.append(dict(event="reserve", phase="lateral", experiment=name, amount=110000))
        for name in ("wrist", "lateral"):
            with self.assertRaisesRegex(launch.Blocked, "run limit"):
                launch.check(cfg, rows, 0, 0, name)
            with self.assertRaises(launch.Blocked):
                launch.check(dict(cfg, phase="livearms"), [], 0, 0, name)
        with self.assertRaises(launch.Blocked):
            launch.check(cfg, [], 0, 0, "livearms")

    def test_early_alignment_requires_its_own_cpu_allocation(self):
        cfg = dict(self.cfg, phase="early", per_run_reserve=110000, allocation=440000,
                   lifetime_limit=440000, verified_credit=440000, workspace_limit=440000)
        self.assertEqual(launch.PHASE["early"], "early")
        self.assertEqual(launch.PHASE["timing"], "extraction")
        self.assertNotIn("early", launch.GPU)
        self.assertEqual(launch.estimate(cfg), (28*1440, 28*3722+50))
        self.assertEqual(launch.check(cfg, [], 0, 0, "early"), 110000)
        for other in ("lateral", "wrist", "livearms", "timing"):
            with self.assertRaises(launch.Blocked):
                launch.check(dict(cfg, phase=launch.PHASE[other]), [], 0, 0, "early")
            with self.assertRaises(launch.Blocked):
                launch.check(cfg, [], 0, 0, other)

    @patch("cloud.launch.command", side_effect=AssertionError)
    def test_clearance_grids_require_matching_plates_and_fixed_kernels(self, command):
        self.assertEqual(launch.PHASE["receiver"], "receiver")
        self.assertNotIn("receiver", launch.GPU)
        self.assertEqual(launch.estimate(dict(self.cfg, phase="receiver")), (24*1440, 24*3722+50))
        starts_ab = [("A", "valid1"), ("A", "valid2"), ("B", "valid1")]
        cases = [("isolate", "B", [("B", g) for g in ("core16", "core32", "speed16", "speed32")]),
                 ("adjust", "AB", starts_ab), ("receiver", "AB", starts_ab), ("livearms", "AB", starts_ab),
                 ("lateral", "AB", starts_ab), ("wrist", "AB", starts_ab), ("early", "AB", starts_ab)]
        for name, plate, starts in cases:
            self.assertEqual(launch._batch_starts(name, plate, "all"), starts)
            for p, g in starts:
                self.assertEqual(launch._batch_starts(name, p, g), [(p, g)])
            opts = dict(plate=plate, grid="all", tool="hook", primed=True, fixed_kernels=True,
                        video_draft="station-clearance")
            for change in (dict(plate="A"), dict(plate="C"), dict(grid=None), dict(grid="test1"),
                           dict(plate="B", grid="valid2"), dict(plate="AB", grid="core16"), dict(reload=True),
                           dict(fixed_kernels=False), dict(primed=False), dict(tool="probe"), dict(video_draft=None)):
                with self.subTest(name=name, change=change), self.assertRaises(launch.Blocked):
                    launch.launch(dict(phase=launch.PHASE[name]), name, **dict(opts, **change))
            with self.assertRaises(launch.Blocked):
                launch.launch(dict(phase="adjust" if name == "receiver" else "receiver"), name, **opts)
        command.assert_not_called()

    def test_batches_preflight_all_reservations_and_keep_parallel_successes(self):
        for name, group in (("cross", "fixed"), ("retention", "core"), ("retention", "mix"),
                            ("retention", "all"), ("offset", "all"), ("adjust", "all"), ("isolate", "all"),
                            ("receiver", "all"), ("livearms", "all"), ("lateral", "all"), ("wrist", "all"),
                            ("early", "all")):
            with self.subTest(name=name, group=group):
                self._check_batch(name, group)

    @patch("subprocess.run")
    def test_offset_workers_validate_live_inputs_before_build(self, execute):
        from cloud.worker import make_job
        for name in ("offset", "adjust", "livearms"):
            with self.subTest(name=name):
                execute.reset_mock()
                self._check_live_worker(make_job, execute, name)

    def _check_live_worker(self, make_job, execute, name):
        execute.return_value.stdout = b"log"
        sdk = self.mock_modal()
        with patch.dict("sys.modules", {"modal": sdk}):
            app, job = make_job("example", name)
        limits = app.function.call_args.kwargs
        cpu, timeout = (8, 3600) if name == "offset" else (12, 3420)
        for key, value in dict(block_network=True, max_containers=3, retries=0, cpu=(cpu, cpu), gpu="A100-80GB",
                               memory=(65536, 65536), timeout=timeout, startup_timeout=120, scaledown_window=2).items():
            self.assertEqual(limits[key], value)
        image = sdk.Image.debian_slim.return_value
        sources = {call.args[1] for call in image.add_local_file.call_args_list}
        for mod in ("offset", "offset_video", "bounded", "replan", "paired", "pi05", "retention_score"):
            self.assertIn(f"/root/cloud/{mod}.py", sources)
        self.assertNotIn("/root/cloud/stride_check.py", sources)
        replay = dict(controller="primed", experiment=name, grid="valid2", parent={"updates": 1},
                      summary={"updates": 48}, pins={}, key="continued", prior_key="prior")
        self._check_worker_inputs(job, execute, replay, "cloud.offset.check_source", "cloud.offset.evaluate")

    @patch("subprocess.run")
    def test_cpu_workers_take_only_recorded_controls(self, execute):
        from cloud.worker import make_job
        for name, workers, plate, grid in (("isolate", 4, "B", "core32"), ("receiver", 3, "A", "valid2"),
                                           ("lateral", 3, "A", "valid2"), ("wrist", 3, "A", "valid2"),
                                           ("early", 3, "A", "valid2")):
            with self.subTest(name=name):
                execute.reset_mock()
                self._check_recorded_worker(make_job, execute, name, workers, plate, grid)

    def _check_recorded_worker(self, make_job, execute, name, workers, plate, grid):
        execute.return_value.stdout = b"log"
        sdk = self.mock_modal()
        with patch.dict("sys.modules", {"modal": sdk}):
            app, job = make_job("example", name)
        limits = app.function.call_args.kwargs
        self.assertNotIn("gpu", limits)
        module = "lateral" if name in ("wrist", "early") else name
        cores = 12 if module == "lateral" else 8
        for key, value in dict(block_network=True, max_containers=workers, retries=0, cpu=(cores, cores),
                               memory=(16384, 16384), timeout=3600).items():
            self.assertEqual(limits[key], value)
        image = sdk.Image.debian_slim.return_value
        image.pip_install.assert_called_once_with("pillow==11.2.1", "numpy==1.26.4")
        sources = {call.args[1] for call in image.add_local_file.call_args_list}
        if module == "lateral":
            self.assertIn("/root/src/simulation/wrist.cpp", sources)
            self.assertIn("/root/cloud/outward.py", sources)
            self.assertIn("/root/cloud/control.py", sources)
        for mod in (module, module+"_video", "offset", "offset_video", "replan", "retention_score"):
            self.assertIn(f"/root/cloud/{mod}.py", sources)
        replay = dict(controller="primed", experiment=name, grid=grid, pins={})
        self._check_worker_inputs(job, execute, replay, f"cloud.{module}.check_source", f"cloud.{module}.evaluate", plate)

    @patch("subprocess.run")
    def test_retention_workers_verify_inputs_before_build(self, execute):
        from cloud.worker import make_job

        execute.return_value.stdout = b"log"
        sdk = self.mock_modal()
        with patch.dict("sys.modules", {"modal": sdk}):
            app, job = make_job("example", "retention")
        limits = app.function.call_args.kwargs
        self.assertNotIn("gpu", limits)
        for key, value in dict(block_network=True, max_containers=6, retries=0, cpu=(8, 8),
                               memory=(16384, 16384), timeout=3600).items():
            self.assertEqual(limits[key], value)
        sdk.Image.debian_slim.return_value.pip_install.assert_called_once_with("pillow==11.2.1", "numpy==1.26.4")
        replay = dict(controller="primed", experiment="retention", grid="mix2", pins={}, starts={}, recordings=[])
        self._check_worker_inputs(job, execute, replay, "cloud.replan.check_retention", "cloud.replan.evaluate")

    def _check_worker_inputs(self, job, execute, replay, check, evaluate, plate="A"):
        now = 1_800_000_000
        opts = dict(plate=plate, tool="hook", fixed_kernels=True, replay=replay, video_draft="station-"+replay["experiment"],
                    deadline=now+3500)
        args = ("art_"+"1"*32, "a"*40)
        invalid = [dict(plate="AB"), dict(plate="B" if plate == "A" else "A"), dict(tool="probe"), dict(fixed_kernels=False),
                   dict(replay=dict(replay, grid="all")), dict(replay=dict(replay, experiment="cross")),
                   dict(replay=dict(replay, parent={})), dict(deadline=0)]
        if "parent" in replay:
            invalid.extend([dict(replay=dict(replay, controller="hold")), dict(replay=dict(replay, summary={"updates": 1}))])
        if replay["experiment"] in ("isolate", "receiver", "lateral", "wrist", "early"):
            invalid.extend(dict(replay=dict(replay, **{k: "bad"})) for k in ("key", "prior_key", "summary", "controller"))
        if replay["experiment"] == "early":
            invalid.extend(dict(replay=dict(replay, experiment=e)) for e in ("lateral", "wrist"))
        with patch("time.time", return_value=now) as clock, patch(check, side_effect=ValueError) as review:
            for change in invalid:
                self.assertEqual(job(*args, **dict(opts, **change))["failure"], "inputs")
            review.assert_not_called()
            self.assertEqual(job(*args, **opts)["failure"], "inputs")
            review.assert_called_once_with(plate, replay)
            execute.assert_not_called()
            review.side_effect = None
            with patch(evaluate, side_effect=StopIteration) as run:
                self.assertEqual(job(*args, **opts)["failure"], "simulation")
                self.assertEqual(run.call_args.args[2:4], (plate, replay))
                remaining = run.call_args.kwargs["remaining"]
                self.assertEqual(remaining(), 3500)
                clock.return_value += 1
                self.assertEqual(remaining(), 3499)

    def _check_batch(self, name, group):
        offset = name in ("offset", "adjust", "livearms")
        lateral = name in ("lateral", "wrist", "early")
        timeout = 3420 if name in ("adjust", "livearms") else 3600
        plate = "B" if name == "isolate" else "AB"
        starts = launch._batch_starts(name, plate, group)
        n = len(starts)
        retry_plate, retry = starts[-2]
        reserve = 280000 if offset else 110000 if lateral else 90000
        limit = reserve*(n+1)
        cfg = dict(self.cfg, phase=launch.PHASE[name], per_run_reserve=110000 if lateral else 90000,
                   allocation=limit, max_runs=n+1,
                   lifetime_limit=limit, verified_credit=limit, workspace_limit=limit,
                   gpu_reserve=280000, gpu_second=2, gpu_overhead=7, cpu_runs=5, gpu_runs=4)
        opts = dict(plate=plate, grid=group, tool="hook", primed=True, fixed_kernels=True, video_draft="station-"+name)
        gate = Barrier(n, timeout=5)
        caller = current_thread()
        module = "cloud.offset" if offset else "cloud.lateral" if lateral else f"cloud.{name}"
        paired = offset or lateral or name in ("isolate", "receiver")
        origin = module+".source" if paired else f"cloud.replan.{name}_source"
        review = patch(module+".check_source") if paired and name != "offset" else contextlib.nullcontext()
        prior = dict(key="prior", summary={"updates": 1, "adapter": "one"}, pins={})
        continued = dict(key="continued", parent=prior["summary"], summary={"updates": 48, "adapter": "continued"},
                         pins={}, controller="primed")

        def ledger():
            return [json.loads(line) for line in launch.LEDGER.read_text().splitlines()][1:]

        def source(plate, grid, pins, lookup, volume, **options):
            self.assertEqual(options, {"adjust": {"adjust": True}, "livearms": {"livearms": True},
                                       "wrist": {"wrist": True}, "early": {"early": True}}.get(name, {}))
            replay = dict(experiment=name, grid=grid, controller="primed", pins=pins)
            if offset:
                from cloud.offset import REFERENCES, WIDTH
                replay.update(seed={"A": 1006, "B": 2006}[plate]+int(grid[-1]), prefix=bytes(2*WIDTH),
                              label="continued" if plate == "A" else "one", recording=REFERENCES[plate, grid],
                              adapters=["one", "continued"], state=[0]*14, noise=list(range(4)),
                              controls={"fixed": "a", "live": "b"})
            return replay

        def run(key, commit, plate, tool, tag, *, replay, fixed_kernels, deadline):
            self.assertTrue(fixed_kernels and (launch.PRIVATE/"launch.lock").exists())
            self.assertEqual(deadline, 123+timeout)
            if offset:
                self.assertEqual(replay["prior_key"], prior["key"])
                self.assertEqual({k: replay[k] for k in continued}, continued)
            if gate is not None:
                self.assertEqual([r["event"] for r in ledger()], ["reserve"]*n)
                gate.wait()
                if replay["grid"] == retry:
                    return dict(failure="simulation")
            return dict(record=dict(artifact_id=key, git_commit=commit), video=b"example")

        def publish(result, volume, key, commit, plate, tool, tag, draft):
            self.assertIs(current_thread(), caller)
            self.assertEqual(result["record"], dict(artifact_id=key, git_commit=commit))
            launch.record("complete", artifact_id=key)

        with (tempfile.TemporaryDirectory() as folder, patch.object(launch, "PRIVATE", Path(folder)),
              patch.object(launch, "LEDGER", Path(folder)/"ledger"), patch.object(launch, "draft_id", return_value=42),
              patch.object(launch, "current_source", return_value="a"*40), patch.object(launch, "volume_name", return_value="example"),
              patch("cloud.ten.validate") as validate, patch(origin, side_effect=source) as inputs, review,
              patch.object(launch, "_approach_source", return_value=(continued, None)) as adapters,
              patch.object(launch, "_validation_source", return_value=prior) as original,
              patch.object(launch, "usage", return_value=(0, 0, 0, 0)) as usage, patch.object(launch, "reconcile") as meter,
              patch("cloud.worker.make_job", return_value=(Mock(), Mock())) as make, contextlib.redirect_stdout(Mock()),
              patch("cloud.launch.time.time", return_value=123), patch("cloud.launch.threading.Timer") as timer,
              patch.object(launch, "_publish", side_effect=publish)):
            make.return_value[0].run.side_effect = contextlib.nullcontext
            make.return_value[1].remote.side_effect = run
            (launch.PRIVATE/"pilot-index.json").write_bytes(b"{}")
            with self.assertRaisesRegex(launch.Blocked, "pilot index"):
                launch.launch(cfg, name, **opts)
            launch.record("complete", index_sha256=hashlib.sha256(b"{}").hexdigest())
            if offset:
                for change in (dict(key="prior"), dict(pins={"other": 1}), dict(parent={})):
                    adapters.return_value = (dict(continued, **change), None)
                    with self.assertRaisesRegex(launch.Blocked, "adapters"):
                        launch.launch(cfg, name, **opts)
                adapters.return_value = (continued, None)
                inputs.assert_not_called()
            if paired:
                with patch(module+".check_source", side_effect=[None]*(n-1)+[ValueError]):
                    with self.assertRaisesRegex(launch.Blocked, "recordings"):
                        launch.launch(cfg, name, **opts)
                usage.assert_not_called()
            short = n*reserve-1
            for change in (dict(max_runs=n-1), dict(allocation=short), dict(lifetime_limit=short),
                           dict(workspace_limit=short), dict(overage_checks_passed=False)):
                with self.subTest(change=change), self.assertRaises(launch.Blocked):
                    launch.launch(dict(cfg, **change), name, **opts)
            usage.return_value = (reserve+1, 0, 0, 0)
            with self.assertRaises(launch.Blocked):
                launch.launch(cfg, name, **opts)
            usage.return_value = (0, 0, 0, 0)
            self.assertEqual(ledger(), [])
            make.assert_not_called()
            inputs.reset_mock()
            with self.assertRaisesRegex(launch.Blocked, "1 "+name):
                launch.launch(cfg, name, **opts)
            validate.assert_called_with({})
            if not offset:
                adapters.assert_not_called()
                original.assert_not_called()
            make.assert_called_once_with("example", name)
            make.return_value[0].run.assert_called_once()
            timer.assert_called_once_with(timeout, make.return_value[0].stop)
            timer.return_value.start.assert_called_once_with()
            timer.return_value.cancel.assert_called_once_with()
            meter.assert_called_once()
            self.assertFalse((launch.PRIVATE/"launch.lock").exists())
            self.assertEqual([c.args[:2] for c in inputs.call_args_list], starts)
            rows = ledger()
            self.assertTrue(all(r["phase"] == cfg["phase"] and r["experiment"] == name for r in rows[:n]))
            self.assertEqual([(r["plate"], r["grid"]) for r in rows[:n]], starts)
            self.assertEqual({r["artifact_id"]: r["event"] for r in rows[n:]},
                             {r["artifact_id"]: "failed" if r["grid"] == retry else "complete" for r in rows[:n]})
            self.assertEqual(launch.outstanding(rows, cfg["phase"]), n*reserve)
            gate = None
            single = dict(opts, plate=retry_plate, grid=retry)
            launch.launch(cfg, name, **single)
            self.assertEqual(launch.outstanding(ledger(), cfg["phase"]), limit)
            with self.assertRaisesRegex(launch.Blocked, "run limit"):
                launch.launch(cfg, name, **single)

    def test_replan_checks_the_grid_and_records_the_pinned_selection(self):
        cfg = dict(phase="replan")
        app, job = Mock(), Mock()
        app.run.return_value = contextlib.nullcontext()
        with (tempfile.TemporaryDirectory() as folder, patch.object(launch, "PRIVATE", Path(folder)),
              patch.object(launch, "LEDGER", Path(folder)/"ledger"), patch.object(launch, "draft_id") as draft,
              patch.object(launch, "current_source"), patch.object(launch, "volume_name", return_value="example"),
              patch.object(launch, "_approach_source", return_value=({}, None)),
              patch.object(launch, "_validation_source", return_value={}), patch("cloud.slides.source") as slides,
              patch("cloud.replan.source") as source, patch.object(launch, "usage", return_value=(0, 0, 0, 0)) as usage,
              patch.object(launch, "check"), patch.object(launch, "record") as record, patch.object(launch, "reconcile"),
              patch("cloud.worker.make_job", return_value=(app, job)), patch("builtins.print"),
              patch.object(launch, "_bounded_call", return_value=dict(failure="simulation", detail="mock")) as run):
            for name, grid in (("replan", "isolate1"), ("steer", "axis")):
                opts = dict(plate="A", tool="hook", fixed_kernels=True, primed=True, grid=grid,
                            video_draft="station-example")
                draft.reset_mock()
                usage.reset_mock()
                for change in (dict(grid=None), dict(grid="unknown"), dict(plate="AB"), dict(plate="C"),
                               dict(replay_from="hook-a-"+"a"*12), dict(fixed_kernels=False),
                               dict(primed=False), dict(tool="probe"), dict(reload=True)):
                    with self.subTest(name=name, change=change), self.assertRaises(launch.Blocked):
                        launch.launch(cfg, name, **dict(opts, **change))
                draft.assert_not_called()
                replay = dict(experiment=name, grid=grid, controller="primed")
                for change in (dict(grid="other"), dict(experiment="bounded"), dict(controller="hold")):
                    source.return_value = dict(replay, **change)
                    with self.assertRaises(launch.Blocked):
                        launch.launch(cfg, name, **opts)
                usage.assert_not_called()
                source.return_value = replay
                for plate in ("A", "B"):
                    for mock in (source, slides, run, record):
                        mock.reset_mock()
                    with self.assertRaisesRegex(launch.Blocked, "simulation"):
                        launch.launch(cfg, name, **dict(opts, plate=plate))
                    slides.assert_called_once_with(plate, {}, {}, launch.lookup, "example", frames=16)
                    source.assert_called_once_with(plate, slides.return_value, launch.lookup, "example", name, grid)
                    self.assertEqual(run.call_args.kwargs, dict(replay=replay, fixed_kernels=True))
                    first = record.call_args_list[0]
                    self.assertEqual(first.args, ("reserve",))
                    self.assertEqual([first.kwargs[k] for k in ("phase", "experiment", "plate", "grid")],
                                     ["replan", name, plate, grid])

    @patch("subprocess.run")
    def test_replan_workers_share_a_deadline_but_only_steer_uses_a_gpu(self, execute):
        from cloud.worker import make_job
        execute.return_value.stdout = b"log"
        for name, grid, memory in (("replan", "isolate1", 16384), ("steer", "axis", 65536), ("speed", "valid2", 16384)):
            sdk = self.mock_modal()
            with patch.dict("sys.modules", {"modal": sdk}):
                app, job = make_job("example", name)
            limits = app.function.call_args.kwargs
            for key, value in dict(block_network=True, max_containers=1, retries=0, cpu=(8, 8),
                                   memory=(memory, memory), timeout=3600).items():
                self.assertEqual(limits[key], value)
            image = sdk.Image.debian_slim.return_value
            if name == "steer":
                self.assertEqual(limits["gpu"], "A100-80GB")
            else:
                self.assertNotIn("gpu", limits)
                image.pip_install.assert_called_once_with("pillow==11.2.1", "numpy==1.26.4")
            sources = {call.args[1] for call in image.add_local_file.call_args_list}
            for mod in ("bounded", "bounded_video", "replan", "replan_video", "retention_score",
                        "handoff_guards", "handoff_impulse"):
                self.assertIn(f"/root/cloud/{mod}.py", sources)
            replay = dict(controller="primed", experiment=name, grid=grid, parent={"updates": 1}, summary={"updates": 48})
            if name == "speed":
                replay = dict(controller="primed", experiment=name, pins={}, grid=grid)
            opts = dict(plate="A", tool="hook", fixed_kernels=True, replay=replay, video_draft="station-example",
                        deadline=datetime.now(UTC).timestamp()+3550)
            execute.reset_mock()
            for change in (dict(plate="AB"), dict(fixed_kernels=False), dict(deadline=0),
                           dict(replay=dict(replay, grid="unknown")), dict(replay=dict(replay, experiment="bounded")),
                           dict(replay=dict(replay, controller="hold")), dict(replay=dict(replay, retry={})),
                           dict(replay=dict(replay, parent={}))):
                self.assertEqual(job("art_"+"1"*32, "a"*40, **dict(opts, **change))["failure"], "inputs")
            execute.assert_not_called()
            with patch("cloud.replan.evaluate", side_effect=StopIteration) as evaluate:
                self.assertEqual(job("art_"+"1"*32, "a"*40, **opts)["failure"], "simulation")
                self.assertEqual(evaluate.call_args.args[2:4], ("A", replay))
                self.assertLessEqual(evaluate.call_args.kwargs["remaining"](), 3550)

    def test_bounded_pins_single_plate_inputs_before_reservation(self):
        opts = dict(plate="A", tool="hook", fixed_kernels=True, primed=True, video_draft="station-bounded-replans")
        cfg = dict(phase="bounded")
        with (tempfile.TemporaryDirectory() as folder, patch.object(launch, "PRIVATE", Path(folder)),
              patch.object(launch, "LEDGER", Path(folder)/"ledger"), patch.object(launch, "draft_id") as draft,
              patch.object(launch, "current_source"), patch.object(launch, "volume_name", return_value="example"),
              patch.object(launch, "_approach_source", return_value=({}, None)),
              patch.object(launch, "_validation_source", return_value={}), patch("cloud.slides.source") as source,
              patch("cloud.bounded.source", return_value=dict(controller="primed")) as bounded,
              patch.object(launch, "usage", side_effect=StopIteration) as usage):
            for change in (dict(fixed_kernels=False), dict(primed=False), dict(tool="probe"), dict(plate="AB"),
                           dict(plate="C"), dict(reload=True),
                           dict(replay_from="hook-a-"+"a"*12), dict(grid="mesh")):
                with self.subTest(change=change), self.assertRaises(launch.Blocked):
                    launch.launch(cfg, "bounded", **dict(opts, **change))
            draft.assert_not_called()
            for side_effect in (ValueError, None):
                bounded.side_effect = side_effect
                bounded.return_value = dict(controller="hold")
                with self.assertRaises(launch.Blocked):
                    launch.launch(cfg, "bounded", **opts)
            usage.assert_not_called()
            bounded.return_value = dict(controller="primed")
            for plate in ("A", "B"):
                source.reset_mock()
                bounded.reset_mock()
                with self.assertRaises(StopIteration):
                    launch.launch(cfg, "bounded", **dict(opts, plate=plate))
                source.assert_called_once_with(plate, {}, {}, launch.lookup, "example", frames=16)
                bounded.assert_called_once_with(plate, source.return_value, launch.lookup, "example")

    @patch("subprocess.run", side_effect=AssertionError)
    def test_bounded_worker_checks_live_inputs_and_dispatches_offline(self, execute):
        from cloud.worker import make_job
        sdk = self.mock_modal()
        with patch.dict("sys.modules", {"modal": sdk}):
            app, job = make_job("example", "bounded")
        sdk.Volume.from_name.assert_called_once_with("example", create_if_missing=False)
        limits = app.function.call_args.kwargs
        for key, value in dict(block_network=True, max_containers=1, retries=0, gpu="A100-80GB",
                               cpu=(8, 8), memory=(65536, 65536), timeout=3600).items():
            self.assertEqual(limits[key], value)
        sources = {call.args[1] for call in sdk.Image.debian_slim.return_value.add_local_file.call_args_list}
        for module in ("bounded", "bounded_video", "handoff", "handoff_video", "handoff_guards", "handoff_guards_video",
                       "handoff_contact", "handoff_contact_video", "handoff_impulse", "preview", "path_reference", "slides"):
            self.assertIn(f"/root/cloud/{module}.py", sources)
        replay = dict(controller="primed", parent={"updates": 1}, summary={"updates": 48})
        now = datetime.now(UTC).timestamp()
        opts = dict(plate="A", tool="hook", fixed_kernels=True, video_draft="station-bounded-replans", replay=replay,
                    deadline=now+3550)
        for change in (dict(deadline=None), dict(deadline=now-1), dict(deadline=now+7200), dict(deadline=float("nan")),
                       dict(plate="AB"), dict(plate="C"), dict(tool="probe"), dict(fixed_kernels=False),
                       dict(video_draft="local.mp4"), dict(video_draft=None), dict(replay=dict(replay, retry={})),
                       dict(replay=dict(replay, grid="mesh")), dict(replay=dict(replay, controller="hold")),
                       dict(replay=dict(replay, parent={"updates": 2})), dict(replay=dict(replay, summary={"updates": 1}))):
            with self.subTest(change=change):
                self.assertEqual(job("art_"+"1"*32, "a"*40, **dict(opts, **change))["failure"], "inputs")
        execute.assert_not_called()
        execute.side_effect = None
        execute.return_value.stdout = b"log"
        with patch("cloud.bounded.evaluate", side_effect=StopIteration) as evaluate:
            for plate in ("A", "B"):
                result = job("art_"+"1"*32, "a"*40, **dict(opts, plate=plate))
                self.assertEqual(result["failure"], "simulation")
                self.assertEqual(evaluate.call_args.args[2:4], (plate, replay))
                self.assertLessEqual(evaluate.call_args.kwargs["remaining"](), 3550)

    @patch("cloud.launch.command", side_effect=AssertionError)
    def test_arm_handoff_requires_primed_fixed_kernels_and_a_release(self, command):
        options = dict(plate="A", tool="hook", fixed_kernels=True, primed=True, video_draft="station-armhandoff")
        a, b = "hook-a-"+"a"*12, "hook-b-"+"b"*12
        for change in (dict(fixed_kernels=False), dict(primed=False), dict(reload=True), dict(plate="C"),
                       dict(tool="probe"), dict(video_draft="local.mp4"), dict(video_draft=None),
                       dict(replay_from=a), dict(replay_from=b), dict(replay_from=a+","+b),
                       dict(plate="AB"), dict(plate="AB", replay_from=a), dict(plate="AB", replay_from=b+","+a)):
            with self.subTest(change=change), self.assertRaises(launch.Blocked):
                launch.launch(dict(phase="armhandoff"), "armhandoff", **dict(options, **change))
        for name, phase in launch.PHASE.items():
            if name != "armhandoff":
                with self.subTest(name=name), self.assertRaises(launch.Blocked):
                    launch.launch(dict(phase=phase), name, "AB", "hook", "station-example")
        command.assert_not_called()

    @patch("cloud.launch.volume_name", return_value="example")
    @patch("cloud.artifacts.read_remote")
    @patch("cloud.launch.lookup")
    def test_arm_handoff_retry_pins_all_eight_chunks(self, lookup, read, volume):
        from cloud import adapt, pi05, policy, slides, validation

        owner = dict(artifacts._RECORDINGS["armhandoff"], artifact_id="example",
                     video={"sha256": "a"*64}, git_commit="b"*40, created_at="2026-01-01T00:00:00Z")
        lookup.return_value = owner
        dt = 6.25e-6
        for plate in ("A", "B"):
            key = launch.recording_name("hook", plate, owner)
            source = dict(pins={}, parent={"adapter": "one"}, summary={"adapter": "continued"}, refs={})
            protocol = dict(compiler_flag=pi05.FIXED_KERNELS, weights=pi05.REVISION, openpi=pi05.OPENPI,
                            split=adapt.digest({}), references=slides.RECORDINGS[plate], adapters=slides.LABELS,
                            controller="primed", horizon=16, scripted_arm_indices=[0, 1], learned_grippers=True,
                            fps=30, chunk=16, window=4, first_ratio=16, nodes=96, prompt=policy.PROMPTS["ring"])
            results, prefixes = [], {}
            for case, _ in validation.cases(plate)[::2]:
                mode = case["mode"]
                for label in slides.LABELS:
                    calls = [dict(inputs=mode, targets=label)]
                    source["refs"][mode+"-"+label] = dict(first_call=adapt.digest(calls[0]),
                                                          control_calls=adapt.digest(calls))
                    for variant in ("control", "handoff"):
                        name = f"{mode}-{label}-{variant}"
                        prefixes[name] = adapt.digest(name)
                        results.append(dict(case=name, mode=mode, seed=case["seed"], variant=variant, label=label,
                                            steps=85328., dt_s=dt, elapsed_s=5333*dt, calls=calls,
                                            initial_sha256=prefixes[name], outcome="slide_limit"))
                results.append(dict(case=mode+"-script", mode=mode, seed=case["seed"], variant="script",
                                    steps=165328., dt_s=dt, outcome="prefix"))
            results[1]["outcome"] = "invalid_overlap"
            report = dict(plate=plate, tool="hook", experiment="armhandoff", replay_identical=True,
                          timestep_s=dt, steps=sum(r["steps"] for r in results), results=results, protocol=protocol)
            read.return_value = owner, json.dumps(report).encode()
            self.assertEqual(launch._handoff_retry(plate, key, source), dict(
                recording=key, prefixes=prefixes, cases=[["valid1", "one"]], refs=source["refs"]))
            for data, change in ((report, dict(replay_identical=False)), (report, dict(experiment="handoff")),
                                 (protocol, dict(controller="hold")), (protocol, dict(first_ratio=32)),
                                 (protocol, dict(adapters=["other", "continued"])), (report, dict(steps=1)),
                                 (results[0], dict(dt_s=dt/2)), (results[1], dict(seed=-1)),
                                 (results[3], dict(calls=[{}])), (results[5], dict(initial_sha256="incomplete"))):
                with self.subTest(plate=plate, change=change), patch.dict(data, change):
                    read.return_value = owner, json.dumps(report).encode()
                    with self.assertRaises(launch.Blocked):
                        launch._handoff_retry(plate, key, source)

    @patch("cloud.launch.volume_name")
    @patch("cloud.slides.source")
    @patch("cloud.launch._handoff_retry")
    def test_arm_handoff_retry_bounds_both_plates_together(self, retry, source, volume):
        keys = ["hook-a-"+"a"*12, "hook-b-"+"b"*12]
        source.side_effect = lambda p, *a, **kw: dict(refs=p, pins={})
        for a, b in ((0, 0), (1, 0), (2, 1), (2, 2), (2, 3)):
            retry.side_effect = lambda p, key, original: dict(recording=key, refs=original["refs"],
                                                             cases=[None]*(a if p == "A" else b))
            args = (",".join(keys), {}, {})
            if 1 <= a+b <= 4:
                replay = launch._handoff_pair(*args)
                self.assertEqual(replay["refs"], "A")
                for plate, key in zip(("A", "B"), keys):
                    self.assertEqual(replay["retry"][plate]["recording"], key)
                    self.assertEqual(replay["retry"][plate]["refs"], plate)
            else:
                with self.assertRaises(launch.Blocked):
                    launch._handoff_pair(*args)

    def test_only_combined_arm_handoff_retry_reads_both_recordings(self):
        keys = "hook-a-"+"a"*12+",hook-b-"+"b"*12
        with (tempfile.TemporaryDirectory() as folder, patch.object(launch, "PRIVATE", Path(folder)),
              patch.object(launch, "LEDGER", Path(folder)/"ledger"), patch.object(launch, "draft_id"),
              patch.object(launch, "current_source"), patch.object(launch, "volume_name"),
              patch.object(launch, "_approach_source", return_value=({}, None)),
              patch.object(launch, "_validation_source", return_value={}), patch("cloud.slides.source") as source,
              patch.object(launch, "_handoff_pair") as retry, patch.object(launch, "usage", side_effect=StopIteration)):
            for plate, recording in (("A", None), ("B", None), ("AB", keys)):
                with self.assertRaises(StopIteration):
                    launch.launch(dict(phase="armhandoff"), "armhandoff", plate, "hook", "station-example",
                                  replay_from=recording, fixed_kernels=True, primed=True)
                if recording:
                    retry.assert_called_once_with(keys, {}, {})
                else:
                    retry.assert_not_called()
                    self.assertEqual(source.call_args.args[0], plate)
                    self.assertEqual(source.call_args.kwargs["frames"], 16)

    @patch("subprocess.run", side_effect=AssertionError)
    def test_arm_handoff_worker_is_offline_and_checks_both_adapters(self, execute):
        from cloud.worker import make_job
        sdk = self.mock_modal()
        with patch.dict("sys.modules", {"modal": sdk}):
            app, job = make_job("example", "armhandoff")
        sdk.Volume.from_name.assert_called_once_with("example", create_if_missing=False)
        limits = app.function.call_args.kwargs
        for key, value in dict(block_network=True, max_containers=1, retries=0, gpu="A100-80GB",
                               cpu=(8, 8), memory=(65536, 65536), timeout=2400).items():
            self.assertEqual(limits[key], value)
        image = sdk.Image.debian_slim.return_value
        sources = {call.args[1] for call in image.add_local_file.call_args_list}
        for module in ("handoff", "handoff_video", "preview", "path_reference", "slide_video"):
            self.assertIn(f"/root/cloud/{module}.py", sources)
        replay = dict(controller="primed", parent={"updates": 1}, summary={"updates": 48})
        names = {f"valid{i}-{label}" for i in (1, 2) for label in ("one", "continued")}
        prefixes = {name+"-"+v: "b"*64 for name in names for v in ("control", "handoff")}
        retry = {p: dict(refs=dict.fromkeys(names), prefixes=prefixes, cases=[["valid1", "continued"]],
                         recording=f"hook-{p.lower()}-"+"a"*12) for p in ("A", "B")}
        both = dict(replay, retry=retry, refs=retry["A"]["refs"])
        options = dict(plate="B", tool="hook", fixed_kernels=True, video_draft="station-armhandoff", replay=replay)
        for change in (dict(plate="C"), dict(tool="probe"), dict(fixed_kernels=False), dict(video_draft=None),
                       dict(plate="AB"), dict(replay=both), dict(plate="AB", replay=dict(both, retry={})),
                       dict(replay=dict(replay, controller="hold")), dict(replay=dict(replay, parent={"updates": 0})),
                       dict(replay=dict(replay, summary={"updates": 1}))):
            with self.subTest(change=change):
                result = job("art_"+"1"*32, "a"*40, **dict(options, **change))
                self.assertEqual(result["failure"], "inputs")
        execute.assert_not_called()
        execute.side_effect = None
        execute.return_value.stdout = b"log"
        with patch("cloud.handoff.evaluate", side_effect=StopIteration) as evaluate:
            for plate, inputs in (("A", replay), ("B", replay), ("AB", both)):
                result = job("art_"+"1"*32, "a"*40, **dict(options, plate=plate, replay=inputs))
                self.assertEqual(result["failure"], "simulation")
                self.assertEqual(evaluate.call_args.args[2:4], (plate, inputs))

    def test_handoff_contact_caps_recovery_and_sweeps_separately(self):
        cfg = dict(self.cfg, phase="handoffcontact", gpu_second=2, gpu_overhead=7, gpu_reserve=190000,
                   per_run_reserve=90000, gpu_runs=1, cpu_runs=2, max_runs=3, allocation=500000,
                   lifetime_limit=800000, verified_credit=800000, workspace_limit=800000)
        self.assertEqual(launch.estimate(cfg), (74*960, 74*2522+7))
        self.assertEqual(launch.estimate(cfg, "handoffcontact"), (24*1440, 24*3722+50))
        gpu = dict(event="reserve", phase="handoffcontact", experiment="handoffseed", amount=190000)
        cpu = dict(gpu, experiment="handoffcontact", amount=90000)
        self.assertEqual(launch.check(cfg, [cpu, cpu], 0, 0, "handoffseed"), 190000)
        self.assertEqual(launch.check(cfg, [gpu, cpu], 0, 0, "handoffcontact"), 90000)
        for rows, name in (([gpu, {"event": "failed"}], "handoffseed"), ([cpu, cpu], "handoffcontact"),
                           ([], "armhandoff"), ([], "lora"), ([], "pi05ring")):
            with self.subTest(name=name), self.assertRaises(launch.Blocked):
                launch.check(cfg, rows, 0, 0, name)

    def test_handoff_sweeps_use_separate_cpu_reservations(self):
        for name, prior in (("handoffimpulse", "handoffcontact"), ("handoffguards", "handoffimpulse")):
            cfg = dict(self.cfg, phase=name, per_run_reserve=90000, max_runs=1, allocation=200000,
                       lifetime_limit=800000, verified_credit=800000, workspace_limit=800000)
            self.assertEqual(launch.estimate(cfg), (24*1440, 24*3722+50))
            row = dict(event="reserve", phase=prior, experiment=prior, amount=90000)
            self.assertEqual(launch.check(cfg, [row], 0, 0, name), 90000)
            with self.assertRaisesRegex(launch.Blocked, "Phase run limit"):
                launch.check(cfg, [dict(row, phase=name, experiment=name), {"event": "failed"}], 0, 0, name)
            for other in ("handoffseed", prior, "armhandoff", "lora", "pi05ring"):
                with self.subTest(name=name, other=other), self.assertRaises(launch.Blocked):
                    launch.check(cfg, [], 0, 0, other)
                with self.subTest(name=name, other=other), self.assertRaises(launch.Blocked):
                    launch.check(dict(cfg, phase=launch.PHASE[other]), [], 0, 0, name)

    def test_impulse_sweeps_pin_the_contact_seed(self):
        name = "handoffimpulse"
        seed = "hook-ab-b4cc95342606"
        opts = dict(plate="AB", tool="hook", video_draft="station-example", replay_from=seed,
                    fixed_kernels=True, primed=True, grid="baseline")
        with (tempfile.TemporaryDirectory() as folder, patch.object(launch, "PRIVATE", Path(folder)),
              patch.object(launch, "LEDGER", Path(folder)/"ledger"), patch.object(launch, "draft_id"),
              patch.object(launch, "current_source"), patch.object(launch, "volume_name", return_value="example"),
              patch("cloud.handoff_contact.sweep_source", return_value=dict(controller="primed", recording=seed)) as source,
              patch.object(launch, "usage", side_effect=StopIteration)):
            for change in (dict(plate="B"), dict(tool="probe"), dict(fixed_kernels=False), dict(primed=False),
                           dict(replay_from="hook-ab-"+"a"*12), dict(grid=None), dict(grid="time")):
                with self.subTest(change=change), self.assertRaises(launch.Blocked):
                    launch.launch(dict(phase=name), name, **dict(opts, **change))
            source.assert_not_called()
            for grid in ("baseline", "floor", "verify"):
                with self.subTest(grid=grid), self.assertRaises(StopIteration):
                    launch.launch(dict(phase=name), name, **dict(opts, grid=grid))
                source.assert_called_once_with(seed, launch.lookup, "example")
                source.reset_mock()

    def test_guard_sweeps_pin_the_contact_seed_and_references_before_reserving(self):
        from cloud.handoff_guards import GRIDS
        name = "handoffguards"
        seed = "hook-ab-b4cc95342606"
        pins = {"sources": ["example"]}
        opts = dict(plate="AB", tool="hook", video_draft="station-example", replay_from=seed,
                    fixed_kernels=True, primed=True, grid="isolate")
        with (tempfile.TemporaryDirectory() as folder, patch.object(launch, "PRIVATE", Path(folder)),
              patch.object(launch, "LEDGER", Path(folder)/"ledger"), patch.object(launch, "draft_id"),
              patch.object(launch, "current_source"), patch.object(launch, "volume_name", return_value="example"),
              patch.object(launch, "_validation_source", return_value=dict(pins=pins)) as validation,
              patch("cloud.handoff_guards.source", return_value=dict(controller="primed", recording=seed)) as source,
              patch.object(launch, "usage", side_effect=StopIteration) as usage):
            for change in (dict(plate="B"), dict(tool="probe"), dict(fixed_kernels=False), dict(primed=False),
                           dict(replay_from="hook-ab-"+"a"*12), dict(grid=None), dict(grid="floor")):
                with self.subTest(change=change), self.assertRaises(launch.Blocked):
                    launch.launch(dict(phase=name), name, **dict(opts, **change))
            validation.assert_not_called()
            source.assert_not_called()
            source.side_effect = ValueError
            with self.assertRaises(launch.Blocked):
                launch.launch(dict(phase=name), name, **opts)
            usage.assert_not_called()
            source.reset_mock(side_effect=True)
            for grid in GRIDS:
                with self.subTest(grid=grid), self.assertRaises(StopIteration):
                    launch.launch(dict(phase=name), name, **dict(opts, grid=grid))
                source.assert_called_once_with(seed, launch.lookup, "example", pins)
                source.reset_mock()

    def test_handoff_contact_verifies_sources_before_reserving(self):
        cfg = dict(phase="handoffcontact")
        pair = "hook-a-"+"a"*12+",hook-b-"+"b"*12
        seed = "hook-ab-"+"c"*12
        contact = Mock(GRIDS={"time": ()})
        contact.sweep_source.return_value = dict(controller="primed")
        contact.seed_source.return_value = dict(controller="primed")
        with (tempfile.TemporaryDirectory() as folder, patch.object(launch, "PRIVATE", Path(folder)),
              patch.object(launch, "LEDGER", Path(folder)/"ledger"), patch.object(launch, "draft_id"),
              patch.object(launch, "current_source"), patch.object(launch, "volume_name", return_value="example"),
              patch.object(launch, "_approach_source", return_value=({}, None)),
              patch.object(launch, "_validation_source", return_value={}), patch.object(launch, "_handoff_pair") as retry,
              patch.dict("sys.modules", {"cloud.handoff_contact": contact}),
              patch.object(launch, "usage", side_effect=StopIteration) as usage):
            for name, recording, grid in (("handoffseed", pair, None), ("handoffcontact", seed, "time")):
                opts = dict(plate="AB", tool="hook", video_draft="station-example", replay_from=recording,
                            fixed_kernels=True, primed=True, grid=grid)
                for change in (dict(plate="A"), dict(tool="probe"), dict(fixed_kernels=False), dict(primed=False),
                               dict(replay_from=None), dict(replay_from=pair if grid else seed), dict(grid="unknown")):
                    with self.subTest(name=name, change=change), self.assertRaises(launch.Blocked):
                        launch.launch(cfg, name, **dict(opts, **change))
                with self.assertRaises(StopIteration):
                    launch.launch(cfg, name, **opts)
            retry.assert_called_once_with(pair, {}, {})
            contact.seed_source.assert_called_once_with(retry.return_value, launch.lookup, "example")
            contact.sweep_source.assert_called_once_with(seed, launch.lookup, "example")
            contact.sweep_source.return_value = dict(controller="hold")
            with self.assertRaises(launch.Blocked):
                launch.launch(cfg, "handoffcontact", **opts)
            contact.sweep_source.side_effect = ValueError
            with self.assertRaises(launch.Blocked):
                launch.launch(cfg, "handoffcontact", **opts)
            self.assertEqual(usage.call_count, 2)

    @patch("subprocess.run", side_effect=AssertionError)
    def test_only_handoff_seed_uses_a_gpu(self, execute):
        from cloud.worker import make_job
        jobs = {}
        for name, memory, timeout in (("handoffseed", 65536, 2400), ("handoffcontact", 16384, 3600),
                                      ("handoffimpulse", 16384, 3600), ("handoffguards", 16384, 3600)):
            sdk = self.mock_modal()
            with patch.dict("sys.modules", {"modal": sdk}):
                app, jobs[name] = make_job("example", name)
            sdk.Volume.from_name.assert_called_once_with("example", create_if_missing=False)
            limits = app.function.call_args.kwargs
            for key, value in dict(block_network=True, max_containers=1, retries=0, cpu=(8, 8),
                                   memory=(memory, memory), timeout=timeout).items():
                self.assertEqual(limits[key], value)
            image = sdk.Image.debian_slim.return_value
            sources = {call.args[1] for call in image.add_local_file.call_args_list}
            for path in ("src/simulation/contact_grid.h", "cloud/handoff_contact.py", "cloud/handoff_contact_video.py"):
                self.assertIn("/root/"+path, sources)
            if name in ("handoffimpulse", "handoffguards"):
                for path in ("src/simulation/floor_response.h", "src/simulation/impulse.h", "cloud/handoff_impulse.py"):
                    self.assertIn("/root/"+path, sources)
            if name == "handoffguards":
                for path in ("src/simulation/handoff_guards.h", "cloud/handoff_guards.py", "cloud/handoff_guards_video.py"):
                    self.assertIn("/root/"+path, sources)
            if name == "handoffseed":
                self.assertEqual(limits["gpu"], "A100-80GB")
            else:
                self.assertNotIn("gpu", limits)
                image.pip_install.assert_called_once_with("pillow==11.2.1")
        seed = "hook-ab-b4cc95342606"
        for name, module, grid in (("handoffcontact", "cloud.handoff_contact", "time"),
                                   ("handoffimpulse", "cloud.handoff_impulse", "floor"),
                                   ("handoffguards", "cloud.handoff_guards", "isolate")):
            job = jobs[name]
            replay = dict(controller="primed", grid=grid, recording=seed, inputs={}, initial={})
            opts = dict(plate="AB", tool="hook", fixed_kernels=True, video_draft="station-example", replay=replay)
            execute.reset_mock()
            execute.side_effect = AssertionError
            for change in (dict(plate="A"), dict(tool="probe"), dict(fixed_kernels=False), dict(video_draft=None),
                           dict(replay=dict(replay, grid="other")), dict(replay=dict(replay, controller="hold"))):
                result = job("art_"+"1"*32, "a"*40, **dict(opts, **change))
                self.assertEqual(result["failure"], "inputs")
            if name in ("handoffimpulse", "handoffguards"):
                wrong = dict(opts, replay=dict(replay, recording="hook-ab-"+"a"*12))
                self.assertEqual(job("art_"+"1"*32, "a"*40, **wrong)["failure"], "inputs")
            execute.assert_not_called()
            execute.side_effect = None
            execute.return_value.stdout = b"log"
            with patch(module+".evaluate", side_effect=StopIteration) as evaluate:
                result = job("art_"+"1"*32, "a"*40, **opts)
                self.assertEqual(result["failure"], "simulation")
                self.assertEqual(evaluate.call_args.args[2:4], ("AB", replay))

    def test_fail_closed(self):
        for change in (dict(overage_checks_passed=False), dict(max_runs=0),
                       dict(approved_until_utc="2020-01-01T00:00:00+00:00"),
                       dict(verified_credit=2), dict(per_run_reserve=1), dict(gib_second="NaN"),
                       dict(lifetime_limit=1000), dict(workspace_limit=99999), dict(cycle_baseline=1)):
            with self.subTest(change=change), self.assertRaises(launch.Blocked):
                launch.check({**self.cfg, **change}, [], 0, 0)
        with self.assertRaises(launch.Blocked):
            launch.check(self.cfg, [], 0, 1)

    def test_station_has_its_own_allocation_but_shares_lifetime_cap(self):
        cfg = dict(self.cfg, phase="station", max_runs=1)
        prior = [{"event": "reserve", "amount": 6000}]
        self.assertEqual(launch.check(cfg, prior, 0, 0), 5000)
        with self.assertRaises(launch.Blocked):
            launch.check(cfg, prior * 3, 0, 0)
        with self.assertRaises(launch.Blocked):
            launch.check(cfg, [dict(prior[0], phase="station")], 0, 0)

    def test_extraction_refines_one_variable_at_a_time(self):
        from cloud.worker import extraction_cases
        baseline = [(96, 50, "nominal"), (192, 50, "nominal"), (96, 25, "nominal"),
                    (96, 50, "half"), (96, 50, "clear"), (96, 50, "smooth")]
        self.assertEqual(extraction_cases("flank", "hook"), baseline)
        self.assertEqual(extraction_cases("seat", "hook"), baseline)
        offsets = baseline + [(96, 50, "inward"), (96, 50, "outward")]
        self.assertEqual(extraction_cases("lift", "hook"), offsets + [(96, 50, "vertical")])
        self.assertEqual(extraction_cases("clasp", "hook"), offsets + [(96, 50, "shallow")])
        for experiment in ("lift", "replay"):
            self.assertEqual(extraction_cases(experiment, "probe"), offsets + [(192, 50, "outward")])
        bend = baseline + [(96, 50, "rigid"), (96, 50, "soft"), (96, 50, "stiff"), (96, 12.5, "nominal")]
        bend.append((96, 6.25, "nominal"))
        self.assertEqual(extraction_cases("bend", "hook"), bend + [(96, 12.5, "smooth")])
        positioning = ("inward", "outward", "left", "right", "low", "high",
                       "in_low", "out_low", "in_high", "out_high")
        self.assertEqual(extraction_cases("tolerance", "hook"), bend + [(96, 50, name) for name in positioning])
        margin = ("steep", "flat", "deep", "raised", "in_deep", "out_deep",
                  "in_raised", "out_raised", "inward", "outward")
        self.assertEqual(extraction_cases("margin", "hook"),
                         baseline + [(96, 50, name) for name in margin] + [(192, 50, "outward"), (96, 25, "outward")])

    def test_shallow_recordings_and_refinements(self):
        from cloud.trials import extraction_cases
        runs = {name: extraction_cases(name, "hook") for name in SHALLOW}
        for name, mode in (("depth", "out_raised"), ("refine", "raised"),
                           ("threshold", "in_raised"), ("damping", "z50")):
            with self.subTest(experiment=name):
                self.assertEqual(runs[name][0], (96, 50, mode))
                self.assertEqual(len(runs[name]), len(set(runs[name])))
        for case in ("raised", "in_raised", "out_raised"):
            self.assertIn((192, 50, case), runs["depth"])
            self.assertIn((192, 25, case), runs["depth"])
            for step in (25, 12.5):
                self.assertIn((96, step, case), runs["refine"])
            self.assertIn((96, 6.25, case), runs["threshold"])
        for mode in ("z03", "z25", "z50", "z100", "z150"):
            self.assertIn((96, 6.25, mode), runs["damping"])
            self.assertIn((96, 12.5, "out_" + mode), runs["damping"])

    def test_capture_recordings_and_handoff_controls(self):
        from cloud.trials import extraction_cases
        poses = ("nominal", "limit", "edge")
        controls = ("open", "smooth", "supported", "nominal")
        self.assertEqual(extraction_cases("capture", "hook"),
                         [(96, 25, mode) for mode in (*poses, "lower", "higher", "inward")]
                         + [(96, 12.5, mode) for mode in controls])
        self.assertEqual(extraction_cases("handoff", "hook"),
                         [(n, 25, mode) for mode in poses for n in (96, 192)]
                         + [(96, 25, mode) for mode in ("half", "limit_half", "edge_half")]
                         + [(96, 6.25, mode) for mode in controls])
        self.assertEqual(extraction_cases("timing", "hook"),
                         [(96, dt, mode) for mode in poses for dt in (25, 50, 12.5, 6.25)])
        self.assertEqual(extraction_cases("finest", "hook"),
                         [(96, dt, mode) for mode in poses for dt in (25, 6.25, 3.125)])
        self.assertEqual(extraction_cases("slipout", "hook"),
                         [(96, 12.5, mode) for mode in ("smooth", "legacy", "stiff", "fast", "slow", "quick",
                                                      "slow_new", "firm", "supported", "open", "nominal")])

    def test_tray_replay_and_refinements(self):
        from cloud.trials import extraction_cases
        self.assertEqual(extraction_cases("tray", "hook"), [(96, 25, name) for name in
                         ("nominal", "limit", "edge", "inward", "near", "five")])
        self.assertEqual(extraction_cases("traygrip", "hook"), [(96, 25, name) for name in
                         ("nominal", "original", "damped", "double", "matched", "longer", "edge", "five")])
        for suffix in ("mesh", "time"):
            self.assertEqual(extraction_cases("tray" + suffix, "hook"),
                             extraction_cases("peel" + suffix, "hook"))
        self.assertEqual(extraction_cases("depositmesh", "hook"),
                         extraction_cases("traymesh", "hook") +
                         [(96, 25, name) for name in ("inward", "closed", "stay")])
        self.assertEqual(extraction_cases("deposittime", "hook"),
                         extraction_cases("traytime", "hook") +
                         [(192, 12.5, "edge"), (96, 12.5, "edge_half")])
        self.assertEqual(extraction_cases("deposit", "hook"), [(96, 25, name) for name in
                         ("nominal", "limit", "edge", "inward", "closed", "stay")])

    def test_peel_replay_and_refinements(self):
        from cloud.trials import extraction_cases
        poses = ("nominal", "limit", "edge")
        self.assertEqual(extraction_cases("peel", "hook"),
                         [(96, 25, mode) for mode in (*poses, "still", "short", "mid", "inward",
                                                      "five", "ten", "twenty")])
        self.assertEqual(extraction_cases("peeldrop", "hook"),
                         [(96, 25, "unit"), (96, 12.5, "unit"), (96, 6.25, "unit"),
                          (96, 12.5, "floor"), (96, 6.25, "floor")])
        self.assertEqual(extraction_cases("peelpad", "hook"),
                         [(96, 25, mode) for mode in ("nominal", "legacy", "soft", "medium", "hard",
                                                      "damped", "fastpad", "five", "ten", "twenty")])
        self.assertEqual(extraction_cases("peelseat", "hook"),
                         [(96, 25, mode) for mode in ("nominal", "passive", "legacy", "soft", "medium", "firm",
                                                      "edge", "inward", "firm_edge", "firm_inward",
                                                      "gentle", "gentle_edge")])
        self.assertEqual(extraction_cases("peelmesh", "hook"),
                         [(n, 25, mode) for mode in poses for n in (96, 192)]
                         + [(96, 25, mode) for mode in ("half", "limit_half", "edge_half")])
        self.assertEqual(extraction_cases("peeltime", "hook"),
                         [(96, dt, mode) for mode in poses for dt in (25, 12.5, 6.25)])

    @patch("cloud.scene.make_station")
    def test_capture_replay_overlaps_isolated_trials(self, station):
        from cloud.worker import extraction_cases, make_job

        def command(args, cwd, **kwargs):
            if args[:2] == ("cmake", "--build"):
                args[2].mkdir()
            elif Path(args[0]).name == "oring_fixture":
                nodes, step, mode = cases[int(cwd.name.removeprefix("case-"))]
                self.assertEqual(args[1:4], ("B", str(nodes), f"{step}e-6"))
                self.assertEqual(args[5:], ("half",) if mode.endswith("half") else ())
            elif Path(args[0]).name == "oring_capture":
                if args[1] == "--review":
                    reviewed.extend((args[2] / "validation.csv").read_text().splitlines())
                    release = args[2] / "release.csv"
                    if release.exists():
                        merged.extend(release.read_text().splitlines())
                    raise StopIteration  # Stop before report generation and persistence.
                i = int(cwd.name.removeprefix("case-"))
                self.assertEqual(args[3:7], ("B", "hook", experiment, cases[i][2]))
                csv = args[2] / "validation.csv"
                if i == 0:
                    self.assertEqual(args[7:], (cwd.parent / "frames",))
                    self.assertEqual((args[2] / "ctest.log").read_bytes(), b"log")
                    self.assertFalse(csv.exists())
                    self.assertTrue(other.wait(timeout=5))
                    if fail == "replay":
                        raise ValueError("Replay failed")
                else:
                    self.assertEqual(len(args), 7)
                    self.assertEqual(args[2], cwd)
                    self.assertEqual(csv.read_bytes(), b"")
                    other.set()
                csv.write_text(f"{i}\n")
                if experiment == "peeldrop" and (i == 0 or (i == 1 and fail == "extra")):
                    if fail != "missing":
                        header = "bad" if fail == "header" else "case,time_s,gap_m"
                        mode = "floor" if fail == "wrong" else "unit"
                        rows = drop_rows.partition("\n")[2] if fail == "short" else drop_rows
                        (args[2] / "release.csv").write_text(f"{header}\n" + rows.replace("unit", mode))
                if i in traces:
                    if fail == "missing" and i == traces[-1]:
                        return Mock(stdout=b"log")
                    header = "bad" if fail == "header" and i == traces[-1] else "case,time_s"
                    (args[2] / "release.csv").write_text(f"{header}\n{i},0.85\n{i},0.94\n")
            return Mock(stdout=b"log")

        with patch.dict("sys.modules", {"modal": self.mock_modal()}), patch("subprocess.run", side_effect=command):
            drop_rows = "".join(f"unit,{t/1e6},0\n" for t in range(850000, 1350001, 25))
            for experiment in DUAL_ARM:
                _, run = make_job("example", experiment)
                cases = extraction_cases(experiment, "hook")
                traces = {"capture": range(6, 9), "handoff": range(9, 12), "slipout": range(11)}.get(experiment, ())
                failures = [None, "replay"]
                if traces or experiment == "peeldrop":
                    failures.extend(("missing", "header"))
                if experiment == "peeldrop":
                    failures.extend(("extra", "wrong", "short"))
                for fail in failures:
                    with self.subTest(experiment=experiment, failure=fail):
                        other, reviewed, merged = Event(), [], []
                        station.reset_mock()
                        result = run(artifacts.new_id(), "a"*40, "B", "hook", "station-grip")
                        n, dt, mode = cases[0]
                        if fail == "replay":
                            self.assertEqual(result["failure"], f"{experiment}-{mode}-{n}-{dt}")
                        elif fail:
                            self.assertEqual(result["failure"], "release")
                        else:
                            self.assertEqual(result, {"failure": "review", "detail": "StopIteration"})
                            self.assertEqual(station.call_count, len(cases))
                            for call in station.call_args_list:
                                self.assertEqual(call.kwargs, dict(tool="hook", pads=False, clip=True,
                                                                   flexible=True, capture=True,
                                                                   opposed=experiment.startswith(("peel", "tray", "deposit"))))
                        self.assertEqual(reviewed, [] if fail else list(map(str, range(len(cases)))))
                        if experiment == "peeldrop" and not fail:
                            self.assertEqual(merged, ["case,time_s,gap_m", *drop_rows.splitlines()])
                        else:
                            rows = [f"{i},{t}" for i in traces for t in (0.85, 0.94)]
                            self.assertEqual(merged, ["case,time_s", *rows] if traces and not fail else [])

    @patch("cloud.launch.draft_id")
    def test_extraction_requires_separate_allocation_and_supported_geometry(self, draft):
        for phase, experiment, plate, tool in (
            ("station", "flank", "A", "hook"), ("station", "lift", "B", "probe"),
            ("extraction", "contact", "A", "hook"), ("extraction", "flank", "B", "probe"),
            ("extraction", "flank", "C", "hook"), ("extraction", "lift", "C", "probe"),
            ("extraction", "seat", "B", "probe"), ("extraction", "clasp", "A", "probe"),
            ("extraction", "replay", "A", "hook"), ("extraction", "replay", "C", "probe"),
            ("extraction", "bend", "A", "probe"), ("extraction", "tolerance", "B", "probe"),
            ("extraction", "margin", "A", "probe"), ("extraction", "bend", "C", "hook"),
            ("extraction", "tolerance", "C", "hook"), ("extraction", "margin", "C", "hook"),
            ("station", "bend", "A", "hook"), ("station", "tolerance", "B", "hook"),
            ("station", "margin", "B", "hook"),
        ):
            with self.subTest(experiment=experiment, phase=phase, plate=plate), self.assertRaises(launch.Blocked):
                launch.launch(dict(self.cfg, phase=phase), experiment, plate, tool, "station-example")
        for experiment in (*SHALLOW, *DUAL_ARM):
            for phase, plate, tool in (("station", "A", "hook"), ("extraction", "C", "hook"),
                                       ("extraction", "B", "probe")):
                with self.subTest(experiment=experiment, phase=phase, plate=plate), self.assertRaises(launch.Blocked):
                    launch.launch(dict(self.cfg, phase=phase), experiment, plate, tool, "station-example")
        draft.assert_not_called()

    @patch("cloud.launch.usage")
    @patch("cloud.launch.current_source", return_value="a"*40)
    @patch("cloud.launch.draft_id", return_value=42)
    @patch("cloud.gate.check_flanks", side_effect=ValueError("private detail"))
    def test_positioning_and_capture_require_bend_before_reservation(self, gate, draft, source, usage):
        for experiment in ("tolerance", "margin", *SHALLOW, *DUAL_ARM):
            for plate in ("A", "B"):
                with self.subTest(experiment=experiment, plate=plate), self.assertRaisesRegex(
                        launch.Blocked, "qualified bend"):
                    launch.launch(dict(self.cfg, phase="extraction"), experiment, plate, "hook", "station-example")
                gate.assert_called_once_with(source.return_value, "bend")
                gate.reset_mock()
        usage.assert_not_called()

    def test_station_trials_require_linked_recordings(self):
        with tempfile.TemporaryDirectory() as root:
            video = dict(tag="station-blades", sha256="a"*64, size_bytes=321)
            for experiment in ("bend", "tolerance", "margin", *SHALLOW, *DUAL_ARM,
                               "offset", "isolate", "adjust", "receiver", "livearms", "lateral", "wrist", "early"):
                with self.subTest(experiment=experiment):
                    key = artifacts.new_id()
                    path = Path(root) / key
                    path.mkdir()
                    for name in artifacts._STATION_FILES:
                        (path / name).write_bytes(b"test")
                    if experiment in ("capture", "handoff", "slipout", "peeldrop"):
                        (path / "release.csv").write_bytes(b"test")
                    movie = path / "views.mp4"
                    movie.write_bytes(b"test")
                    with self.assertRaisesRegex(ValueError, "Unexpected or missing station files"):
                        artifacts.register(root, key, "a"*40, dict(experiment=experiment, video=video))
                    movie.unlink()
                    with self.assertRaisesRegex(ValueError, "Missing release video"):
                        artifacts.register(root, key, "a"*40, dict(experiment=experiment))
                    bundle = artifacts.register(root, key, "a"*40, dict(experiment=experiment, video=video))
                    self.assertEqual(artifacts.verify(root, key), bundle)
                    with self.assertRaises(ValueError):
                        artifacts.merge(bundle, Path(root) / "manifest.jsonl")
                    alias = launch.recording_name("hook", "A", bundle)
                    self.assertEqual(artifacts.recording(bundle, alias)["video"], video)

    @patch("cloud.launch.usage")
    @patch("cloud.launch.current_source", return_value="a"*40)
    @patch("cloud.launch.draft_id", return_value=42)
    def test_lift_checks_flanks_before_reserving(self, draft, source, usage):
        gate = Mock()
        gate.check_flanks.side_effect = launch.Blocked("Missing flank validation")
        with patch.dict("sys.modules", {"cloud.gate": gate}):
            for experiment, tool in (("lift", "hook"), ("lift", "probe"), ("replay", "probe")):
                with self.assertRaisesRegex(launch.Blocked, "Missing flank validation"):
                    launch.launch(dict(self.cfg, phase="extraction"), experiment, "A", tool, "station-example")
                gate.check_flanks.assert_called_once_with(source.return_value)
                gate.reset_mock()
            with self.assertRaisesRegex(launch.Blocked, "Missing flank validation"):
                launch.launch(dict(self.cfg, phase="extraction"), "clasp", "B", "hook", "station-example")
            gate.check_flanks.assert_called_once_with(source.return_value, "seat")
        usage.assert_not_called()

    def test_no_unindexed_download(self):
        with patch.object(launch.artifacts, "read_manifest", return_value={}), \
             patch.object(launch.artifacts, "read_remote") as remote:
            with self.assertRaises(launch.Blocked):
                launch.retrieve("unknown", "report.html")
            remote.assert_not_called()

    @patch("cloud.launch.volume_name", return_value="example")
    @patch("cloud.artifacts.read_remote")
    def test_contact_report_uses_the_verified_release_name(self, remote, volume):
        with tempfile.TemporaryDirectory() as root, contextlib.chdir(root):
            key = artifacts.new_id()
            Path(key).mkdir()
            for name in ("summary.json", "trajectory.csv", "report.html", "ctest.log", "preview.jpg",
                         "contact.csv", "squeeze.csv", "friction.csv"):
                (Path(key) / name).write_bytes(b"test")
            video = dict(tag="station-contact", sha256="a"*64, size_bytes=321)
            bundle = artifacts.register(".", key, "b"*40, dict(experiment="contact", video=video))
            artifacts.merge(bundle, Path(".private/recordings.jsonl"), private=True)
            artifacts.merge(artifacts.recording(bundle, "hook-a-load"))
            path = Path(".private/previews/hook-a-load/report.html")
            links = f"/station-contact/{key}.mp4\n".encode() * 2
            remote.return_value = ({**bundle, "video": {**video, "sha256": "c"*64}}, links)
            with self.assertRaises(launch.Blocked):
                launch.retrieve("hook-a-load", "report.html")
            self.assertFalse(path.exists())
            remote.return_value = (bundle, links)
            launch.retrieve("hook-a-load", "report.html")
            remote.assert_called_with("example", key, "report.html")
            self.assertEqual(path.read_bytes(), b"/station-contact/hook-a-load.mp4\n" * 2)

    def test_accounting_handles_delayed_totals(self):
        with patch("modal.Workspace.from_context") as workspace:
            summary = workspace.return_value.billing.summary.return_value
            summary.billed_cost = 0
            summary.metered_cost_breakdown = {"compute": 4, "storage": 2}
            for metered, expected in ((3, 6), (6, 6), (7, 7)):
                summary.metered_cost = metered
                self.assertEqual(launch.usage(), (expected, 0, metered, 6))


class VideoDraftTests(unittest.TestCase):
    def setUp(self):
        self.tag = "station-v2"
        self.origin = b"https://github.com/xeroxandrew/o-ring.git"
        self.draft = dict(isDraft=True, tagName=self.tag, databaseId=42)
        self.clip = b"\0\0\0\x18ftypisom"
        digest = hashlib.sha256(self.clip).hexdigest()
        self.key = "art_" + "a" * 32
        self.public = dict(artifact_id=self.key, video=dict(tag=self.tag, sha256=digest,
                                                           size_bytes=len(self.clip)))
        asset = dict(name=self.key + ".mp4", size=len(self.clip), state="uploaded",
                     digest="sha256:" + digest)
        self.release = dict(draft=True, tag_name=self.tag, assets=[asset])

    def test_identical_clips_from_separate_runs_keep_their_own_reports(self):
        first = dict(self.public, git_commit="b"*40, created_at="2026-01-01T00:00:00Z")
        name = launch.recording_name("probe", "B", first)
        self.assertRegex(name, r"^probe-b-[0-9a-f]{12}$")
        for change in (dict(git_commit="c"*40), dict(created_at="2026-01-01T01:00:00Z")):
            self.assertNotEqual(name, launch.recording_name("probe", "B", {**first, **change}))
        other = dict(first, artifact_id="different", experiment_id="different")
        self.assertEqual(name, launch.recording_name("probe", "B", other))

    @patch("cloud.launch.current_source")
    @patch("cloud.launch.command")
    def test_block_before_reserving(self, command, source):
        for tag in (None, "--help", "station-../tag", "station-UPPER"):
            with self.subTest(tag=tag), self.assertRaises(launch.Blocked):
                launch.launch({"phase": "station"}, "station", "A", "hook", tag)
        with self.assertRaises(launch.Blocked):
            launch.launch({}, "reference", "A", "hook", self.tag)
        command.assert_not_called()
        for origin, fields in ((b"https://github.com/other/o-ring", {}),
                               (self.origin, {"isDraft": False}),
                               (self.origin, {"tagName": "station-other"})):
            command.side_effect = [origin, json.dumps({**self.draft, **fields})]
            with self.assertRaises(launch.Blocked):
                launch.launch({"phase": "station"}, "station", "A", "hook", self.tag)
        source.assert_not_called()

    @patch("cloud.launch.command")
    def test_changed_video_or_draft_blocks_upload(self, command):
        with self.assertRaises(launch.Blocked):
            launch.upload_video(self.tag, 42, self.public, self.clip + b"changed")
        command.assert_not_called()
        command.side_effect = [self.origin, json.dumps(self.draft)]
        with self.assertRaises(launch.Blocked):
            launch.upload_video(self.tag, 43, self.public, self.clip)
        self.assertEqual(command.call_count, 2)

    @patch("cloud.launch.command")
    def test_only_upload_to_draft_and_verify_remote_digest(self, command):
        def gh(*args):
            if args[0] == "git":
                return self.origin
            if args[1:3] == ("release", "view"):
                return json.dumps(self.draft)
            if args[1:3] == ("release", "upload"):
                self.path = Path(args[4])
                self.assertEqual(self.path.name, self.key + ".mp4")
                self.assertEqual(self.path.read_bytes(), self.clip)
                self.assertEqual(args[3:], (self.tag, str(self.path), "--repo", "github.com/xeroxandrew/o-ring"))
                return b""
            self.assertEqual(args, ("gh", "api", "--hostname", "github.com", "repos/xeroxandrew/o-ring/releases/42"))
            return json.dumps(self.release)

        command.side_effect = gh
        launch.upload_video(self.tag, 42, self.public, self.clip)
        self.assertFalse(self.path.exists())
        self.release["assets"][0]["digest"] = "sha256:" + "b" * 64
        with self.assertRaises(launch.Blocked):
            launch.upload_video(self.tag, 42, self.public, self.clip)
        self.assertFalse(self.path.exists())
