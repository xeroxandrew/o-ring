"""Offline checks for the recorded YAM comparison. No media or model access."""

from pathlib import Path
import unittest
from unittest.mock import patch

from cloud import recorded


class RecordedTests(unittest.TestCase):
    def setUp(self):
        self.episode = {"episode_index": 0, "dataset_from_index": 0, "dataset_to_index": 30,
                        "length": 30, "data/chunk_index": 0, "data/file_index": 0}
        for view in recorded.VIEWS:
            key = f"videos/observation.images.{view}/"
            self.episode.update({key + "chunk_index": 0, key + "file_index": 0,
                                 key + "from_timestamp": 0., key + "to_timestamp": 1.})
        self.rows = [dict(episode_index=0, frame_index=i, index=i, task_index=0, timestamp=i / 30)
                     for i in range(16)]

    def test_chunk_alignment(self):
        recorded._alignment(self.episode, self.rows)
        for key, bad in (("timestamp", .25), ("frame_index", 16), ("index", 0),
                         ("episode_index", 1), ("task_index", 1)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                recorded._alignment(self.episode, self.rows[:-1] + [dict(self.rows[-1], **{key: bad})])
        with self.assertRaises(ValueError):
            recorded._alignment(self.episode, self.rows[:-1])
        self.episode["videos/observation.images.right/from_timestamp"] = .01
        with self.assertRaises(ValueError):
            recorded._alignment(self.episode, self.rows)

    def test_camera_and_joint_order(self):
        features = {name: dict(dtype="float32", shape=[14], names=recorded.CHANNELS)
                    for name in ("observation.state", "action")}
        for view in recorded.VIEWS:
            features["observation.images." + view] = dict(dtype="video", shape=[360, 640, 3],
                                                          info={"video.fps": 30})
        info = dict(robot_type="bi_yam_follower", codebase_version="v3.0", fps=30, features=features)
        recorded._schema(info)
        features["action"]["names"] = recorded.CHANNELS[7:] + recorded.CHANNELS[:7]
        with self.assertRaises(ValueError):
            recorded._schema(info)
        features["action"]["names"] = recorded.CHANNELS
        features["observation.images.left"]["info"]["video.fps"] = 15
        with self.assertRaises(ValueError):
            recorded._schema(info)

    def test_failure_is_sanitized(self):
        with patch.object(recorded, "_read", side_effect=RuntimeError("do not forward")) as read:
            with self.assertRaisesRegex(RuntimeError, "^recorded-metadata$"):
                recorded.compare(None, Path("."))
            read.assert_called_once()

    def test_deadline_precedes_network(self):
        with patch.object(recorded.subprocess, "run") as run:
            with self.assertRaises(TimeoutError):
                recorded._read("meta/info.json", 1024, 0)
            run.assert_not_called()
