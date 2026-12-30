"""Offline checks for the round-trip assertions used on the CPU worker."""

import unittest
from unittest.mock import patch

from cloud import episodes


class EpisodeTests(unittest.TestCase):
    def setUp(self):
        self.views = (b"top", b"left", b"right")
        self.rows = [episodes._Reference(i/30, [i]*14, [i+1]*14, self.views) for i in range(141)]

    def item(self, i):
        valid = min(141-i, 16)
        window = list(range(i, i+valid)) + [140]*(16-valid)
        return {"index": i, "frame_index": i, "episode_index": 0,
                "task": "remove", "task_index": 0, "observation.state": [i]*14,
                "action": [[j+1]*14 for j in window], "timestamp": [j/30 for j in window],
                "action_is_pad": [False]*valid + [True]*(16-valid),
                "timestamp_is_pad": [False]*valid + [True]*(16-valid)}

    def test_chunk_bounds(self):
        for i in (0, 1, 125, 126, 140):
            self.assertEqual(episodes._check_row(self.rows, i, "remove", self.item(i), self.views), 0)
        for i, offset in ((0, 0), (0, 15), (125, 15), (126, 15), (140, 1)):
            for key in ("action", "action_is_pad", "timestamp", "timestamp_is_pad"):
                item = self.item(i)
                if key.endswith("_is_pad"):
                    item[key][offset] = not item[key][offset]
                else:
                    item[key][offset] = [0]*14 if key == "action" else -.1
                with self.subTest(i=i, offset=offset, key=key), self.assertRaises(ValueError):
                    episodes._check_row(self.rows, i, "remove", item, self.views)

    def test_join_and_privileged_signals(self):
        for key, wrong in (("episode_index", 1), ("index", 9), ("frame_index", 8), ("task_index", 1),
                           ("task", "other"), ("timestamp", []), ("timestamp", [float("nan")]*16),
                           ("observation.state", [8]*14), ("observation.contact", 1), ("success", True)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                episodes._check_row(self.rows, 10, "remove", self.item(10) | {key: wrong}, self.views)
        self.rows[10].timestamp += .001
        with self.assertRaises(ValueError):
            episodes._check_row(self.rows, 10, "remove", self.item(10), self.views)

    @patch.object(episodes, "SHAPE", (1, 2, 3))
    def test_mirrored_pixels_and_swapped_wrists(self):
        top, left, right = b"abcdef", b"123456", b"987654"
        self.rows[0].images = episodes._fingerprints((top, left, right))
        for views in ((top, right, left), (b"defabc", left, right), (top, left), (top, left, right[:-1])):
            with self.subTest(views=views), self.assertRaises(ValueError):
                episodes._check_row(self.rows, 0, "remove", self.item(0), episodes._fingerprints(views))

    def test_yam_order(self):
        self.assertEqual(episodes.CAMERAS, ("observation.images.top", "observation.images.left",
                                            "observation.images.right"))
        for key in episodes.CAMERAS:
            self.assertEqual(episodes.FEATURES[key]["dtype"], "image")
        for key in ("observation.state", "action"):
            names = episodes.FEATURES[key]["names"]
            self.assertEqual(names[6::7], ["left_gripper.pos", "right_gripper.pos"])
