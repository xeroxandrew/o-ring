"""Only synthetic measurements and mocked I/O are used for the lift guard."""

import json
import unittest
from unittest.mock import call, patch

from cloud import artifacts, gate, launch


class FlankTests(unittest.TestCase):
    def setUp(self):
        self.head = "f"*40
        self.rows, self.bundles, self.index, self.summaries = [], {}, {}, {}
        self.a, self.b = self.add_run("A"), self.add_run("B")
        ledger = self.enterContext(patch.object(launch, "LEDGER"))
        ledger.read_text.side_effect = lambda **kw: "\n".join(map(json.dumps, self.rows))
        self.enterContext(patch.object(launch, "volume_name", return_value="example"))
        self.git = self.enterContext(patch.object(launch, "command", return_value=b""))
        self.enterContext(patch.object(artifacts, "read_manifest",
                          side_effect=lambda *a, private=False: self.bundles if private else self.index))
        self.remote = self.enterContext(patch.object(artifacts, "read_remote", side_effect=self.read))

    def add_run(self, plate, experiment="flank"):
        digit = str(len(self.bundles)+1)
        key, commit = "art_" + digit*32, digit*40
        self.rows.extend([dict(event="reserve", phase="extraction", experiment=experiment, tool="hook",
                               plate=plate, artifact_id=key, commit=commit),
                          dict(event="complete", artifact_id=key)])
        kind = artifacts._RECORDINGS[experiment]
        bundle = dict(kind, git_commit=commit, created_at="2026-01-01T00:00:00Z",
                      artifact_id=key, experiment_id="exp_" + digit*32, size_bytes=55,
                      video=dict(tag="station-example", sha256=digit*64, size_bytes=42))
        alias = launch.recording_name("hook", plate, bundle)
        self.index[alias] = artifacts.recording(bundle, alias)
        self.bundles[key] = bundle
        self.summaries[key] = dict(experiment=experiment, plate=plate, tool="hook", passed=True, replay_identical=True)
        if experiment == "bend":
            self.summaries[key]["qualified"] = True
        return key

    def read(self, volume, key, member=None):
        return self.bundles[key], json.dumps(self.summaries[key]).encode() if member else None

    def test_source_inventory_and_summary_for_both_plates(self):
        self.add_run("A")
        self.rows.pop()  # Incomplete run has no measurement.
        gate.check_flanks(self.head)
        self.assertEqual(self.remote.call_args_list,
                         [call("example", self.a), call("example", self.a, "summary.json"),
                          call("example", self.b), call("example", self.b, "summary.json")])
        for key, args in zip((self.a, self.b), self.git.call_args_list, strict=True):
            self.assertEqual(args.args[3:], (self.bundles[key]["git_commit"], self.head, "--",
                             "src", "models", "CMakeLists.txt", "cloud/worker.py", "cloud/scene.py",
                             "cloud/trials.py"))

    def test_bend_requires_qualified_results_from_both_plates(self):
        a = self.add_run("A", "bend")
        with self.assertRaises(ValueError):
            gate.check_flanks(self.head, "bend")
        b = self.add_run("B", "bend")
        gate.check_flanks(self.head, "bend")
        for key in (a, b):
            for change in (dict(qualified=False), dict(qualified=1), dict(passed=False),
                           dict(replay_identical=False), dict(experiment="seat")):
                with self.subTest(key=key, change=change), patch.dict(self.summaries[key], change):
                    with self.assertRaises(ValueError):
                        gate.check_flanks(self.head, "bend")
        latest = self.add_run("B", "bend")
        del self.summaries[latest]["qualified"]
        self.remote.reset_mock()
        with self.assertRaises(ValueError):
            gate.check_flanks(self.head, "bend")
        self.assertNotIn(call("example", b), self.remote.call_args_list)

    def test_changed_trial_definitions_invalidate_bend_results(self):
        for plate in ("A", "B"):
            self.add_run(plate, "bend")
        self.git.side_effect = lambda *args: b"cloud/trials.py" if "cloud/trials.py" in args else b""
        with self.assertRaises(ValueError):
            gate.check_flanks(self.head, "bend")
        self.remote.assert_not_called()

    def test_opposing_finger_requires_its_own_two_seating_sweeps(self):
        with self.assertRaises(ValueError):
            gate.check_flanks(self.head, "seat")
        self.add_run("A", "seat")
        with self.assertRaises(ValueError):
            gate.check_flanks(self.head, "seat")
        key = self.add_run("B", "seat")
        gate.check_flanks(self.head, "seat")
        self.summaries[key]["passed"] = False
        with self.assertRaises(ValueError):
            gate.check_flanks(self.head, "seat")
        gate.check_flanks(self.head)

    def test_latest_screen_overrides_older_pass(self):
        latest = self.add_run("B")
        self.summaries[latest]["passed"] = False
        with self.assertRaises(ValueError):
            gate.check_flanks(self.head)
        self.assertNotIn(call("example", self.b), self.remote.call_args_list)

    def test_missing_plate_or_changed_sources_block_before_download(self):
        self.git.return_value = b"src/simulation/extraction.cpp"
        with self.assertRaises(ValueError):
            gate.check_flanks(self.head)
        self.git.return_value = b""
        self.rows.pop()
        with self.assertRaises(ValueError):
            gate.check_flanks(self.head)
        self.remote.assert_not_called()

    def test_mismatched_commit_index_or_inventory(self):
        self.remote.side_effect = lambda *args: ({}, b"{}")
        with self.assertRaises(ValueError):
            gate.check_flanks(self.head)
        self.remote.side_effect = self.read
        with patch.dict(self.index, {}, clear=True), self.assertRaises(ValueError):
            gate.check_flanks(self.head)
        self.rows[0]["commit"] = self.head
        with self.assertRaises(ValueError):
            gate.check_flanks(self.head)

    def test_wrong_measurement_or_replay(self):
        for change in (dict(plate="B"), dict(experiment="lift"), dict(tool="probe"),
                       dict(replay_identical=False), dict(passed=1)):
            with self.subTest(change=change), patch.dict(self.summaries[self.a], change), self.assertRaises(ValueError):
                gate.check_flanks(self.head)

    @patch("cloud.launch.usage")
    @patch("cloud.launch.current_source", return_value="f"*40)
    @patch("cloud.launch.draft_id", return_value=42)
    def test_private_error_is_redacted_before_reservation(self, draft, source, usage):
        self.remote.side_effect = OSError("private location")
        with self.assertRaisesRegex(launch.Blocked, "Verify passing flank runs") as error:
            launch.launch({"phase": "extraction"}, "lift", "A", "hook", "station-example")
        self.assertNotIn("private location", str(error.exception))
        usage.assert_not_called()
