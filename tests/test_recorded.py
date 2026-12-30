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


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.q = [[1.]*14 for _ in range(180)]
        self.z = [[.2, .2] for _ in self.q]
        for start, side in ((0, 1), (60, 0), (120, 1)):
            for i in range(60):
                if 16 <= i < 48:
                    self.z[start+i][side] = .16
                if 30 <= i < 54:
                    self.q[start+i][7*side+6] = .45

    def test_first_two_complete_cycles(self):
        selected = recorded._cycles(self.q, self.z)
        self.assertEqual([p for p, _, _ in selected], ["approach", "closure", "lift"]*2)
        self.assertEqual([s for _, s, _ in selected], [1]*3 + [0]*3)
        self.assertLess(selected[-1][2], 120)
        self.assertTrue(all(b[2]-a[2] >= 16 for a, b in zip(selected, selected[1:])))
        self.assertEqual(len(recorded._cycles(self.q[:60], self.z[:60])), 3)

    def test_must_retain_closure_during_rise(self):
        self.q[46][13] = 1.
        with self.assertRaises(ValueError):
            recorded._cycles(self.q[:60], self.z[:60])
        with self.assertRaises(ValueError):
            recorded._cycles(self.q, [[.2, .2] for _ in self.z])

    def test_lag_polarity_and_stationary_slots(self):
        command = [0., .4, .6, .7, .5, .1, .8, .3, .2]*8
        for sign in (1, -1):
            lag, corr = recorded._lag(command, [0., 0.] + [sign*x for x in command[:-2]])
            self.assertEqual(lag, 2)
            self.assertAlmostEqual(corr, sign)
        self.assertEqual(recorded._lag(command, [0.]*len(command)), (None, None))

    def test_direction_counts(self):
        q, a, p = [[0.]*14 for _ in range(3)]
        a[0], p[0], a[1], a[3] = .12, .04, -.03, .001
        a[6], p[6], a[13], p[13] = .5, -.5, -.1, -.2
        self.assertEqual(recorded._direction(q, a, p),
                         dict(joint_direction_total=2, joint_direction_correct=1,
                              gripper_direction_total=2, gripper_direction_correct=1))

    def test_pts_validation(self):
        log = (b"[Parsed_showinfo_1 @ 0x0] n:   0 pts:  120 pts_time:0.402 s:640x360\n"
               b"[Parsed_showinfo_1 @ 0x0] n:   1 pts:  300 pts_time:1.000 s:640x360\n")
        self.assertAlmostEqual(recorded._times(log, [.4, 1.]), .002)
        for times in ([.4], [.4, 1.01], [1., .4]):
            with self.assertRaises(ValueError):
                recorded._times(log, times)

    def test_moving_failure_stays_private(self):
        with patch.object(recorded, "_read", side_effect=RuntimeError("private diagnostics")):
            with self.assertRaisesRegex(RuntimeError, "^recorded-moving-metadata$"):
                recorded.moving(None, None)
