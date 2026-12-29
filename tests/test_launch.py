import contextlib
from datetime import UTC, datetime, timedelta
from decimal import Decimal
import hashlib
import json
from pathlib import Path
import tempfile
from threading import Event
import unittest
from unittest.mock import Mock, patch

from cloud import artifacts, launch
from cloud.trials import CAPTURE, SHALLOW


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

    def test_estimate_matches_parallel_worker(self):
        cfg = dict(self.cfg, phase="extraction")
        self.assertEqual(launch.estimate(cfg), (1920, 6802))
        for experiment in ("bend", "depth", "refine", "damping", "threshold", "capture", "handoff", "timing"):
            with self.subTest(experiment=experiment):
                self.assertEqual(launch.estimate(cfg, experiment), (1920, 6802))
                with self.assertRaisesRegex(launch.Blocked, "Reservation below"):
                    launch.check(cfg, [], 0, 0, experiment)
                self.assertEqual(launch.check(dict(cfg, per_run_reserve=6802), [], 0, 0, experiment), 6802)
        self.assertEqual(launch.estimate(cfg, "margin"), (1200, 4270))
        self.assertEqual(launch.check(cfg, [], 0, 0, "margin"), 5000)

    def mock_modal(self):
        sdk = Mock()
        image = sdk.Image.debian_slim.return_value
        for method in ("apt_install", "run_commands", "add_local_file", "env"):
            getattr(image, method).return_value = image
        sdk.App.return_value.function.return_value = lambda func: func
        return sdk

    def test_parallel_worker_limits(self):
        from cloud.worker import make_job
        sdk = self.mock_modal()
        with patch.dict("sys.modules", {"modal": sdk}):
            for name in ("bend", "margin", *SHALLOW, *CAPTURE):
                with self.subTest(experiment=name):
                    app, _ = make_job("example", name)
                    limits = app.function.call_args.kwargs
                    self.assertEqual(limits["cpu"], (2, 2) if name == "margin" else (8, 8))
                    self.assertEqual(limits["memory"], (8192, 8192))
                    self.assertEqual(limits["max_containers"], 1)
                    self.assertEqual(limits["retries"], 0)
                    self.assertEqual(limits["timeout"], 300)
                    self.assertEqual(limits["startup_timeout"], 120)
                    self.assertEqual(limits["scaledown_window"], 2)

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
                         [(96, 50, mode) for mode in (*poses, "lower", "higher", "inward")]
                         + [(96, 12.5, mode) for mode in controls])
        self.assertEqual(extraction_cases("handoff", "hook"),
                         [(n, dt, mode) for mode in poses for n, dt in ((96, 50), (192, 50), (96, 25))]
                         + [(96, 50, mode) for mode in ("half", "limit_half", "edge_half")]
                         + [(96, 6.25, mode) for mode in controls])
        self.assertEqual(extraction_cases("timing", "hook"),
                         [(96, dt, mode) for mode in poses for dt in (50, 12.5, 6.25)])

    @patch("cloud.scene.make_station")
    def test_capture_replay_overlaps_isolated_trials(self, station):
        from cloud.worker import extraction_cases, make_job

        def command(args, cwd, **kwargs):
            if args[:2] == ("cmake", "--build"):
                args[2].mkdir()
            elif Path(args[0]).name == "oring_capture":
                if args[1] == "--review":
                    reviewed.extend((args[2] / "validation.csv").read_text().splitlines())
                    raise StopIteration  # Stop before report generation and persistence.
                i = int(cwd.name.removeprefix("case-"))
                csv = args[2] / "validation.csv"
                if i == 0:
                    self.assertEqual(args[7:], (cwd.parent / "frames",))
                    self.assertEqual((args[2] / "ctest.log").read_bytes(), b"log")
                    self.assertFalse(csv.exists())
                    self.assertTrue(other.wait(timeout=5))
                    if fail:
                        raise ValueError("Replay failed")
                else:
                    self.assertEqual(len(args), 7)
                    self.assertEqual(args[2], cwd)
                    self.assertEqual(csv.read_bytes(), b"")
                    other.set()
                csv.write_text(f"{i}\n")
            return Mock(stdout=b"log")

        with patch.dict("sys.modules", {"modal": self.mock_modal()}), patch("subprocess.run", side_effect=command):
            for experiment in CAPTURE:
                _, run = make_job("example", experiment)
                for fail in (False, True):
                    with self.subTest(experiment=experiment, replay_failed=fail):
                        other, reviewed = Event(), []
                        result = run(artifacts.new_id(), "a"*40, "B", "hook", "station-unit")
                        expected = f"{experiment}-nominal-96-50" if fail else "review"
                        self.assertEqual(result["failure"], expected)
                        self.assertEqual(result["detail"], "ValueError" if fail else "StopIteration")
                        rows = len(extraction_cases(experiment, "hook"))
                        self.assertEqual(reviewed, [] if fail else list(map(str, range(rows))))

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
        for experiment in (*SHALLOW, *CAPTURE):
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
        for experiment in ("tolerance", "margin", *SHALLOW, *CAPTURE):
            for plate in ("A", "B"):
                with self.subTest(experiment=experiment, plate=plate), self.assertRaisesRegex(
                        launch.Blocked, "qualified bend"):
                    launch.launch(dict(self.cfg, phase="extraction"), experiment, plate, "hook", "station-example")
                gate.assert_called_once_with(source.return_value, "bend")
                gate.reset_mock()
        usage.assert_not_called()

    def test_blade_trials_require_linked_recordings(self):
        with tempfile.TemporaryDirectory() as root:
            video = dict(tag="station-blades", sha256="a"*64, size_bytes=321)
            for experiment in ("bend", "tolerance", "margin", *SHALLOW, *CAPTURE):
                with self.subTest(experiment=experiment):
                    key = artifacts.new_id()
                    path = Path(root) / key
                    path.mkdir()
                    for name in artifacts._STATION_FILES:
                        (path / name).write_bytes(b"test")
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
