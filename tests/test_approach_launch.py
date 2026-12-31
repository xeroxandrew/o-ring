from datetime import UTC, datetime, timedelta
import json
from pathlib import Path
import unittest
from unittest.mock import ANY, Mock, patch

from cloud import adapt, launch, worker


class ApproachLaunchTests(unittest.TestCase):
    def setUp(self):
        self.commit, self.key = "b"*40, "art_" + "1"*32
        self.pins = {"version": 1}
        self.source = dict(pins=self.pins, key="art_" + "2"*32, summary={"updates": 1})
        self.trained = dict(key="art_" + "3"*32, summary={"updates": 48})
        self.run = dict(event="complete", experiment="approach", commit=self.commit,
                        artifact_id=self.trained["key"], summary=self.trained["summary"])
        self.reload = dict(self.run, artifact_id=self.key,
                           summary=dict(updates=0, parent=adapt.digest(self.trained["summary"])))
        self.comparison = dict(self.trained, pins=self.pins, parent=self.source["summary"], controller="primed")

    def test_both_jobs_share_one_gpu_budget_and_comparison_requires_approval(self):
        cfg = dict(phase="approach", gpu_second=2, cpu_second=1, gib_second=1, gpu_overhead=7,
                   gpu_reserve=190000, max_runs=2, allocation=380000, lifetime_limit=400000,
                   verified_credit=400000, workspace_limit=400000, cycle_baseline=0, overage_checks_passed=True,
                   approved_until_utc=(datetime.now(UTC) + timedelta(hours=1)).isoformat())
        for experiment in (None, "approach", "approachcheck"):
            self.assertEqual(launch.estimate(cfg, experiment), (74*960, 74*2522+7))
        self.assertEqual(launch.check(cfg, [], 0, 0, "approach"), 190000)
        for edit in ({}, dict(allow_comparison=False), dict(allow_comparison=1)):
            with self.assertRaisesRegex(launch.Blocked, "comparison"):
                launch.check(dict(cfg, **edit), [], 0, 0, "approachcheck")
        cfg["allow_comparison"] = True
        reservation = dict(event="reserve", phase="approach", experiment="approach", amount=190000)
        self.assertEqual(launch.check(cfg, [reservation], 0, 0, "approachcheck"), 190000)
        for rows, metered, billed in (([reservation]*2, 0, 0), ([], 190001, 0), ([], 0, 1)):
            with self.assertRaises(launch.Blocked):
                launch.check(cfg, rows, metered, billed, "approachcheck")
        for name in ("paired", "lora", "collect"):
            with self.assertRaises(launch.Blocked):
                launch.check(cfg, [], 0, 0, name)

    @patch("cloud.launch.draft_id")
    def test_reject_wrong_flags_before_any_reservation(self, draft):
        for name, plate, options in (
            ("approach", "A", {}), ("approach", "B", dict(fixed_kernels=True)),
            ("approach", "A", dict(fixed_kernels=True, primed=True)),
            ("approach", "A", dict(fixed_kernels=True, video_draft="station-example")),
            ("approachcheck", "B", dict(primed=True)), ("approachcheck", "B", dict(fixed_kernels=True)),
            ("approachcheck", "C", dict(fixed_kernels=True, primed=True)),
            ("approachcheck", "A", dict(fixed_kernels=True, primed=True, reload=True)),
        ):
            with self.subTest(name=name, options=options), self.assertRaises(launch.Blocked):
                launch.launch(dict(phase="approach"), name, plate, "hook", **options)
        draft.assert_not_called()

    @patch("cloud.approach.validate")
    @patch("cloud.launch._validation_source")
    def test_chain_from_one_step_parent_through_independent_reload(self, original, validate):
        original.return_value = self.source
        source = launch._approach_source
        self.assertEqual(source([], "approach"), (self.source, None))
        original.assert_called_once_with([])
        for rows, reload in (([], True), ([self.run], False), ([self.run]*2, True)):
            with self.assertRaises(launch.Blocked):
                source(rows, "approach", reload)
        self.assertEqual(source([self.run], "approach", True), (self.source, self.trained))
        validate.assert_called_once_with(self.trained["summary"], self.pins, self.commit, self.source["summary"])
        for row in (dict(self.reload, event="failed"), dict(self.reload, experiment="lora"),
                    dict(self.reload, artifact_id=self.run["artifact_id"]),
                    dict(self.reload, summary=dict(updates=0, parent="0"*64))):
            with self.assertRaises(launch.Blocked):
                source([self.run, row], "approachcheck")
        self.assertEqual(source([self.run, self.reload], "approachcheck"), (self.comparison, None))
        validate.assert_called_with(self.reload["summary"], self.pins, self.commit, self.source["summary"],
                                    self.trained["summary"])

    @patch("cloud.approach.validate")
    @patch("cloud.launch.record")
    def test_verify_continued_report_before_ledger_completion(self, record, validate):
        sdk = Mock()
        read = sdk.Volume.from_name.return_value.read_file
        report, previous = self.reload["summary"], self.trained["summary"]
        args = ("example", self.key, self.commit, self.source, report, previous)
        with patch.dict("sys.modules", {"modal": sdk}):
            read.return_value = [b"{}"]
            with self.assertRaises(ValueError):
                launch._adapter_result(*args, experiment="approach")
            record.assert_not_called()
            read.return_value = [json.dumps(report).encode()]
            launch._adapter_result(*args, experiment="approach")
            validate.assert_called_with(report, self.pins, self.commit, self.source["summary"], previous)
            record.assert_called_once_with("complete", experiment="approach", artifact_id=self.key,
                                           commit=self.commit, summary=report)

    def job(self, experiment):
        sdk = Mock()
        image = sdk.Image.debian_slim.return_value
        for method in ("apt_install", "pip_install", "run_commands", "env", "add_local_file"):
            getattr(image, method).return_value = image
        sdk.App.return_value.function.return_value = lambda func: func
        build = worker.make_adaptation_job if experiment == "approach" else worker.make_job
        with patch.dict("sys.modules", {"modal": sdk}):
            app, job = build("example", experiment)
        sdk.Volume.from_name.assert_called_once_with("example", create_if_missing=False)
        opts = app.function.call_args.kwargs
        for field, value in dict(name=experiment, cpu=(8, 8), memory=(65536, 65536), gpu="A100-80GB",
                                 block_network=True, retries=0, max_containers=1, timeout=2400).items():
            self.assertEqual(opts[field], value)
        sources = {call.args[1] for call in image.add_local_file.call_args_list}
        self.assertTrue({"/root/cloud/paired.py", "/root/cloud/approach.py"} <= sources)
        return job

    @patch("cloud.approach.run")
    def test_training_worker_passes_source_and_exact_reload_reference(self, run):
        job = self.job("approach")
        for ref in (self.trained["key"], dict(self.trained, key=self.key), dict(self.trained, key="../other"),
                    dict(self.trained, key=self.source["key"]), dict(self.trained, summary={"updates": 0})):
            self.assertEqual(job(self.key, self.commit, self.source, True, ref)["failure"], "inputs")
        run.assert_not_called()
        for ref in (None, self.trained):
            self.assertEqual(job(self.key, self.commit, self.source, True, ref), {"summary": run.return_value})
            run.assert_called_with(Path("/artifacts"), self.key, self.commit, self.source, ANY, ref)

    @patch("subprocess.run")
    def test_comparison_worker_refuses_unprimed_or_original_adapter(self, execute):
        job = self.job("approachcheck")
        for source in (dict(self.comparison, controller="hold"), dict(self.source, controller="primed"),
                       dict(self.comparison, summary=self.source["summary"])):
            result = job(self.key, self.commit, "A", "hook", "station-example", source, True)
            self.assertEqual(result["failure"], "inputs")
        execute.assert_not_called()
