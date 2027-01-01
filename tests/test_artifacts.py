"""Offline tests use synthetic file contents in temporary directories only."""

import contextlib
import hashlib
import io
import json
import os
import stat
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, call, patch

from cloud import artifacts
from cloud.trials import DUAL_ARM


class ArtifactTests(unittest.TestCase):
    def setUp(self):
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root = Path(work.name)
        self.key = artifacts.new_id()
        self.run = self.root / self.key
        self.run.mkdir()
        self.manifest = self.root / "artifacts/manifest.jsonl"
        for name in ("summary.json", "report.html", "trajectory.csv"):
            (self.run / name).write_bytes(b"test")

    def register(self):
        return artifacts.register(self.root, self.key, "a" * 40, {"internal": "never-publish"})

    def test_station_requires_its_own_inventory(self):
        cfg = {"experiment": "station"}
        with self.assertRaises(ValueError):
            artifacts.register(self.root, self.key, "a" * 40, cfg)
        for name in ("views.mp4", "preview.jpg", "validation.csv", "ctest.log"):
            (self.run / name).write_bytes(b"example")
        with self.assertRaises(ValueError):
            self.register()
        record = artifacts.register(self.root, self.key, "a" * 40, cfg)
        self.mock_volume()
        self.assertEqual(artifacts.read_remote("example", self.key, "views.mp4"), (record, b"example"))
        self.assertEqual(artifacts.verify(self.root, self.key), record)

    def test_release_video_is_separate_from_private_files(self):
        video = dict(tag="station-v1", sha256="f" * 64, size_bytes=100)
        cfg = {"experiment": "station", "video": video}
        for name in ("preview.jpg", "validation.csv", "ctest.log"):
            (self.run / name).write_bytes(b"test")
        clip = self.run / "views.mp4"
        clip.write_bytes(b"test")
        with self.assertRaises(ValueError):
            artifacts.register(self.root, self.key, "a" * 40, cfg)
        clip.unlink()
        record = artifacts.register(self.root, self.key, "a" * 40, cfg)
        self.assertEqual(artifacts.verify(self.root, self.key), record)
        self.assertEqual((record["version"], record["size_bytes"], record["video"]), ("2", 24, video))
        self.mock_volume()
        self.assertEqual(artifacts.read_remote("example", self.key), (record, None))
        with self.assertRaises(ValueError):
            artifacts.read_remote("example", self.key, "views.mp4")
        for field in (dict(tag="../untrusted"), dict(sha256="x"), dict(size_bytes=False),
                      dict(url="untrusted"), dict(size_bytes=artifacts.VIDEO_LIMIT+1)):
            with self.assertRaises(ValueError):
                artifacts.validate_public({**record, "video": {**video, **field}})

    def test_contact_requires_all_three_native_measurements(self):
        config = dict(experiment="contact", video=dict(tag="station-contact",
                                                      sha256="a"*64, size_bytes=321))
        for name in ("preview.jpg", "ctest.log", "contact.csv", "squeeze.csv"):
            (self.run / name).write_bytes(b"test")
        with self.assertRaises(ValueError):
            artifacts.register(self.root, self.key, "a"*40, config)
        (self.run / "friction.csv").write_bytes(b"test")
        row = artifacts.register(self.root, self.key, "a"*40, config)
        self.assertEqual(artifacts.verify(self.root, self.key), row)
        self.mock_volume()
        self.assertEqual(artifacts.read_remote("example", self.key, "squeeze.csv"), (row, b"test"))
        with self.assertRaises(ValueError):
            artifacts.read_remote("example", self.key, "views.mp4")

    def test_release_traces_are_private_and_required_only_for_release_runs(self):
        video = dict(tag="station-extraction", sha256="a"*64, size_bytes=100)
        self.mock_volume()
        names = set()
        for name in (*DUAL_ARM, "bend"):
            with self.subTest(experiment=name):
                key = artifacts.new_id()
                run = self.root / key
                run.mkdir()
                cfg = dict(experiment=name, video=video)
                for filename in artifacts._STATION_FILES:
                    (run / filename).write_bytes(b"test")
                trace = run / "release.csv"
                traced = name in ("capture", "handoff", "slipout", "peeldrop")
                if not traced:
                    trace.write_bytes(b"test")
                with self.assertRaisesRegex(ValueError, "Unexpected or missing station files"):
                    artifacts.register(self.root, key, "b"*40, cfg)
                if traced:
                    trace.write_bytes(b"case,time_s\nopen,0.85\n")
                else:
                    trace.unlink()
                row = artifacts.register(self.root, key, "b"*40, cfg)
                self.assertEqual(artifacts.verify(self.root, key), row)
                self.assertEqual(row["version"], "3" if traced else "2")
                self.assertNotIn(row["name"], names)
                names.add(row["name"])
                if traced:
                    self.assertEqual(artifacts.read_remote("example", key, trace.name), (row, trace.read_bytes()))
                    self.assertNotIn(trace.name, json.dumps(artifacts.recording(row, "hook-b-" + "a"*12)))
                    trace.write_bytes(b"case,time_s\nopen,0.86\n")
                    with self.assertRaises(ValueError):
                        artifacts.read_remote("example", key, trace.name)
                else:
                    with self.assertRaises(ValueError):
                        artifacts.read_remote("example", key, trace.name)

    def test_original_capture_inventories_still_verify(self):
        video = dict(tag="station-extraction", sha256="a"*64, size_bytes=100)
        self.mock_volume()
        for name, old in (("capture", artifacts._CAPTURE_V2), ("handoff", artifacts._HANDOFF_V2),
                          ("timing", artifacts._TIMING_V2)):
            with self.subTest(experiment=name):
                key = artifacts.new_id()
                run = self.root / key
                run.mkdir()
                for filename in artifacts._STATION_FILES:
                    (run / filename).write_bytes(b"test")
                with patch.dict(artifacts._RECORDINGS, {name: old}):
                    row = artifacts.register(self.root, key, "b"*40, dict(experiment=name, video=video))
                self.assertEqual(artifacts.verify(self.root, key), row)
                self.assertEqual(artifacts.read_remote("example", key), (row, None))
                with self.assertRaises(ValueError):
                    artifacts.read_remote("example", key, "release.csv")
                with self.assertRaises(ValueError):
                    artifacts.merge(row, self.manifest)

    def test_contact_index_contains_only_the_public_recording(self):
        for name in ("preview.jpg", "ctest.log", "contact.csv", "squeeze.csv", "friction.csv"):
            (self.run / name).write_bytes(b"test")
        video = dict(tag="station-contact", sha256="a"*64, size_bytes=321)
        bundle = artifacts.register(self.root, self.key, "b"*40, dict(experiment="contact", video=video))
        for alias in (self.key, bundle["experiment_id"], "../hook-a-load", "hook-ab-"+"a"*12):
            with self.subTest(alias=alias), self.assertRaises(ValueError):
                artifacts.recording(bundle, alias)
        row = artifacts.recording(bundle, "hook-a-load")
        self.assertEqual(row, dict(artifact_id="hook-a-load", type="recording", access="public",
                                   measurements="private", created_at=bundle["created_at"],
                                   git_commit=bundle["git_commit"], video=video))
        for unsafe in (bundle, {**row, "experiment_id": bundle["experiment_id"]}):
            with self.assertRaises(ValueError):
                artifacts.merge(unsafe, self.manifest)
        artifacts.merge(row, self.manifest)
        self.assertEqual(artifacts.read_manifest(self.manifest), {"hook-a-load": row})
        public = self.manifest.read_text(encoding="utf-8")
        self.assertNotIn(self.key, public)
        self.assertNotIn(bundle["experiment_id"], public)

    def test_bounded_replans_publish_only_single_plate_recording_links(self):
        from cloud import launch

        for name in artifacts._STATION_FILES:
            (self.run / name).write_bytes(b"test")
        video = dict(tag="station-bounded-replans", sha256="a"*64, size_bytes=321)
        cfg = dict(experiment="bounded", plate="A", video=video)
        bundle = artifacts.register(self.root, self.key, "b"*40, cfg)
        alias = launch.recording_name("hook", "A", bundle)
        public = artifacts.recording(bundle, alias)
        self.assertNotIn(self.key, json.dumps(public))
        self.assertEqual(public["video"], video)
        self.assertEqual(public["measurements"], "private")
        with self.assertRaises(ValueError):
            artifacts.recording(bundle, launch.recording_name("hook", "AB", bundle))
        (self.run / "views.mp4").write_bytes(b"test")
        with self.assertRaises(ValueError):
            artifacts.verify(self.root, self.key)

    def test_combined_arm_handoff_has_one_opaque_recording(self):
        from cloud import launch

        for name in artifacts._STATION_FILES:
            (self.run / name).write_bytes(b"test")
        video = dict(tag="station-armhandoff", sha256="a"*64, size_bytes=321)
        cfg = dict(experiment="armhandoff", plate="AB", video=video)
        bundle = artifacts.register(self.root, self.key, "b"*40, cfg)
        for invalid in ("hook-ab-load", "hook-ab-"+"a"*13, "probe-ab-"+"b"*12):
            with self.assertRaises(ValueError):
                artifacts.recording(bundle, invalid)
        key = launch.recording_name("hook", "AB", bundle)
        public = artifacts.recording(bundle, key)
        artifacts.merge(public, self.manifest)
        self.assertEqual(artifacts.read_manifest(self.manifest), {key: public})
        self.assertNotIn(self.key, json.dumps(public))
        copy = dict(public, git_commit="d"*40)
        with patch.object(artifacts, "read_manifest", side_effect=[{key: copy}, {self.key: bundle}]):
            self.assertEqual(launch.lookup(key), bundle)
        changed = dict(bundle, git_commit="e"*40)
        with patch.object(artifacts, "read_manifest", side_effect=[{key: copy}, {self.key: changed}]):
            with self.assertRaises(launch.Blocked):
                launch.lookup(key)

    def test_handoff_contact_recordings_require_both_plates(self):
        from cloud import launch

        for experiment in ("handoffseed", "handoffcontact", "handoffimpulse", "handoffguards"):
            key = artifacts.new_id()
            run = self.root / key
            run.mkdir()
            for name in artifacts._STATION_FILES:
                (run / name).write_bytes(b"test")
            video = dict(tag="station-"+experiment, sha256="a"*64, size_bytes=321)
            bundle = artifacts.register(self.root, key, "b"*40, dict(experiment=experiment, plate="AB", video=video))
            alias = launch.recording_name("hook", "AB", bundle)
            public = artifacts.recording(bundle, alias)
            self.assertNotIn(key, json.dumps(public))
            with patch.object(artifacts, "read_manifest", side_effect=[{alias: public}, {key: bundle}]):
                self.assertEqual(launch.lookup(alias), bundle)
            with self.assertRaises(ValueError):
                artifacts.recording(bundle, launch.recording_name("hook", "A", bundle))
            (run / "views.mp4").write_bytes(b"test")
            with self.assertRaises(ValueError):
                artifacts.verify(self.root, key)

    def test_extraction_uses_linked_private_measurements(self):
        video = dict(tag="station-extraction", sha256="a"*64, size_bytes=100)
        for experiment, kind in (("flank", artifacts._FLANK), ("lift", artifacts._LIFT)):
            with self.subTest(experiment=experiment):
                key = artifacts.new_id()
                run = self.root / key
                run.mkdir()
                cfg = dict(experiment=experiment, video=video)
                for filename in ("summary.json", "report.html", "trajectory.csv", "preview.jpg", "ctest.log"):
                    (run / filename).write_bytes(b"test")
                with self.assertRaises(ValueError):
                    artifacts.register(self.root, key, "b"*40, cfg)
                (run / "validation.csv").write_bytes(b"test")
                (run / "views.mp4").write_bytes(b"test")
                for settings in (cfg, dict(experiment=experiment)):
                    with self.assertRaises(ValueError):
                        artifacts.register(self.root, key, "b"*40, settings)
                (run / "views.mp4").unlink()
                row = artifacts.register(self.root, key, "b"*40, cfg)
                self.assertEqual(row["name"], kind["name"])
                self.assertEqual(artifacts.verify(self.root, key), row)
                with self.assertRaises(ValueError):
                    artifacts.merge(row, self.manifest)
                alias = "hook-a-" + ("0" if experiment == "flank" else "1")*12
                artifacts.merge(artifacts.recording(row, alias), self.manifest)
                self.assertNotIn(key, self.manifest.read_text(encoding="utf-8"))
                self.mock_volume()
                self.assertEqual(artifacts.read_remote("example", key, "validation.csv"), (row, b"test"))
                with self.assertRaises(ValueError):
                    artifacts.read_remote("example", key, "views.mp4")

    def test_verified_lookup_and_projection(self):
        (self.run / "ctest.log").write_bytes(b"OK")
        public = self.register()
        self.assertEqual(public, artifacts.verify(self.root, self.key))
        self.assertEqual(public["size_bytes"], 14)
        self.assertNotIn("never-publish", json.dumps(public))
        self.assertEqual(artifacts.resolve(self.root, self.key, "report.html"), self.run / "report.html")
        private = json.loads((self.run / "private.json").read_text(encoding="utf-8"))
        self.assertEqual(private["config"]["internal"], "never-publish")
        self.assertEqual(private["files"]["report.html"]["sha256"], hashlib.sha256(b"test").hexdigest())
        with self.assertRaises(ValueError):
            self.register()

    def test_integrity_failures(self):
        self.register()
        extra = self.run / "extra"
        extra.touch()
        with self.assertRaises(ValueError):
            artifacts.verify(self.root, self.key)
        extra.unlink()
        report = self.run / "report.html"
        report.write_bytes(b"edit")  # same length
        with self.assertRaises(ValueError):
            artifacts.resolve(self.root, self.key, "trajectory.csv")
        report.unlink()
        with self.assertRaises(ValueError):
            artifacts.verify(self.root, self.key)

    def test_oversized_bundle_is_rejected_before_sealing(self):
        with patch.object(artifacts, "_BUNDLE_LIMIT", 11), self.assertRaisesRegex(ValueError, "limit"):
            self.register()
        self.assertFalse((self.run / "private.json").exists())
        with patch.object(artifacts, "_BUNDLE_LIMIT", 12):
            self.assertEqual(self.register()["size_bytes"], 12)

    def test_block_unapproved_paths(self):
        self.register()
        for name in ("private.json", "../report.html", "..\\report.html", "/report.html", "."):
            with self.subTest(name=name), self.assertRaises(ValueError):
                artifacts.resolve(self.root, self.key, name)
        with self.assertRaises(ValueError):
            artifacts.verify(self.root, "../" + self.key)

    def test_block_links(self):
        report = self.run / "report.html"
        summary = self.run / "summary.json"
        alias = artifacts.new_id()
        guard = contextlib.nullcontext()
        if os.name == "nt":
            # Link creation can require elevated privileges on Windows.
            original = Path.lstat
            link = os.stat_result((stat.S_IFLNK,) + (0,) * 9)
            hardlink = os.stat_result((stat.S_IFREG, 0, 0, 2) + (0,) * 6)

            def lstat(path):
                if path in (report, self.root / alias):
                    return link
                return hardlink if path == summary else original(path)

            guard = patch.object(Path, "lstat", lstat)
        else:
            report.unlink()
            report.symlink_to(summary)
            (self.root / alias).symlink_to(self.run, target_is_directory=True)
            (self.root / "external").hardlink_to(summary)
        with guard:
            with self.assertRaises(ValueError):
                self.register()
            with self.assertRaises(ValueError):
                artifacts.register(self.root, alias, "a" * 40, {})
            with self.assertRaises(ValueError):
                artifacts._plain(summary)

    def test_merge_is_idempotent_and_rejects_conflicts(self):
        public = self.register()
        artifacts.merge(public, self.manifest)
        artifacts.merge(public, self.manifest)
        with self.assertRaises(ValueError):
            artifacts.merge({**public, "size_bytes": 42}, self.manifest)
        self.assertEqual(artifacts.read_manifest(self.manifest), {self.key: public})
        self.assertNotIn("never-publish", self.manifest.read_text(encoding="utf-8"))

    def test_refuse_invalid_and_private_metadata(self):
        public = self.register()
        for patch in (
            {"files": {}}, {"description": "never-publish"}, {"size_bytes": True},
            {"created_at": "2020-02-31T01:01:01Z"}, {"git_commit": "bad"}, {"access": "public"},
        ):
            with self.subTest(field=patch), self.assertRaises(ValueError):
                artifacts.merge({**public, **patch}, self.manifest)
        self.assertFalse(self.manifest.exists())

    def test_duplicate_ids_and_hidden_fields(self):
        record = json.dumps(self.register())
        for text in (record + "\n" + record, '{"name": "hidden", ' + record[1:]):
            path = self.root / "invalid.jsonl"
            path.write_text(text, encoding="utf-8")
            with self.assertRaises(ValueError):
                artifacts.read_manifest(path)

    def test_public_commands(self):
        public = self.register()
        record = self.root / "public.json"
        record.write_text(json.dumps(public), encoding="utf-8")
        with contextlib.chdir(self.root):
            artifacts.main(["merge", "public.json"])
            for args in (["list"], ["inspect", self.key]):
                with contextlib.redirect_stdout(io.StringIO()) as output:
                    artifacts.main(args)
                self.assertEqual(json.loads(output.getvalue()), public)

    def mock_volume(self):
        def chunks(path):
            payload = (self.root / path).read_bytes()
            yield payload[:2]
            yield payload[2:]

        sdk = Mock()
        self.enterContext(patch.dict("sys.modules", {"modal": sdk}))
        reader = sdk.Volume.from_name.return_value.read_file
        reader.side_effect = chunks
        return sdk.Volume.from_name, reader

    def test_remote_one_or_all(self):
        (self.run / "ctest.log").write_bytes(b"ok")
        public = self.register()
        open_volume, reader = self.mock_volume()
        self.assertEqual(artifacts.read_remote("example", self.key, "report.html"), (public, b"test"))
        open_volume.assert_called_once_with("example", create_if_missing=False)
        self.assertEqual(reader.call_args_list, [
            call(f"{self.key}/private.json"), call(f"{self.key}/report.html")
        ])
        reader.reset_mock()
        self.assertEqual(artifacts.read_remote("example", self.key), (public, None))
        self.assertCountEqual(reader.call_args_list, [
            call(f"{self.key}/{name}") for name in
            ("private.json", "summary.json", "trajectory.csv", "report.html", "ctest.log")
        ])

    def test_remote_input_rejection_precedes_lookup(self):
        open_volume, _ = self.mock_volume()
        for args in (
            ("../example", self.key), ("example", "../" + self.key),
            ("example", self.key, "private.json"), ("example", self.key, "../report.html"),
        ):
            with self.subTest(args=args), self.assertRaises(ValueError):
                artifacts.read_remote(*args)
        open_volume.assert_not_called()

    def test_remote_corruption_and_bounds(self):
        self.register()
        _, reader = self.mock_volume()
        report = self.run / "report.html"
        for corrupted in (b"edit", b"tes", b"tests"):
            report.write_bytes(corrupted)
            with self.assertRaises((ValueError, OSError)):
                artifacts.read_remote("example", self.key, "report.html")
        with self.assertRaises((ValueError, OSError)):
            artifacts.read_remote("example", self.key)
        reader.reset_mock()
        with patch.object(artifacts, "_BUNDLE_LIMIT", 1), self.assertRaises(ValueError):
            artifacts.read_remote("example", self.key)
        reader.assert_called_once_with(f"{self.key}/private.json")
        with patch.object(artifacts, "_METADATA_LIMIT", 1), self.assertRaises(OSError):
            artifacts.read_remote("example", self.key)

    def test_remote_refuses_injected_paths(self):
        self.register()
        _, reader = self.mock_volume()
        path = self.run / "private.json"
        private = json.loads(path.read_bytes())
        private["files"]["../other"] = private["files"].pop("summary.json")
        path.write_text(json.dumps(private), encoding="utf-8")
        with self.assertRaises(ValueError):
            artifacts.read_remote("example", self.key)
        reader.assert_called_once_with(f"{self.key}/private.json")


if __name__ == "__main__":
    unittest.main()
