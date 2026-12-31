import unittest
from unittest.mock import patch

from cloud import corpus, ten
from tests.test_ten import inventory, sample


class ApproachDataTests(unittest.TestCase):
    @patch("cloud.corpus.from_index")
    def test_same_ten_training_demos_in_frame_order(self, loader):
        pins = inventory()
        data = loader.return_value
        data.ids = list(map(tuple, pins["splits"]["train"]))
        data.__len__.return_value = 12*corpus.WINDOWS
        expected = [(data.ids.index((plate+"-pilot", f"train{i}"))*corpus.WINDOWS + frame)
                    for frame in range(12) for i in range(1, 6) for plate in ("A", "B")]
        fixtures = {index: sample() for index in expected}
        data.__getitem__.side_effect = fixtures.__getitem__
        windows = ten.approach_samples(pins)
        loader.assert_called_once_with(pins, "train")
        self.assertEqual([c.args[0] for c in data.__getitem__.call_args_list], expected)
        self.assertEqual(len(windows), 120)
        for window, index in zip(windows, expected, strict=True):
            self.assertIs(window, fixtures[index])

    @patch("cloud.corpus.from_index")
    def test_reject_roster_changes_and_bad_windows(self, loader):
        pins = inventory()
        pins["splits"]["train"].pop()
        with self.assertRaises(ValueError):
            ten.approach_samples(pins)
        loader.assert_not_called()
        pins = inventory()
        data = loader.return_value
        data.ids = list(reversed(list(map(tuple, pins["splits"]["train"]))))
        data.__len__.return_value = 12*corpus.WINDOWS
        with self.assertRaises(ValueError):
            ten.approach_samples(pins)
        data.__getitem__.assert_not_called()
        data.ids.reverse()
        data.__getitem__.side_effect = [sample() for _ in range(119)] + [dict(sample(), seed=1)]
        with self.assertRaisesRegex(ValueError, "Unexpected model sample"):
            ten.approach_samples(pins)

    def test_balanced_reproducible_passes(self):
        self.assertEqual(ten.APPROACH_FRAMES, tuple(range(12)))
        self.assertEqual(ten.PASSES, 4)
        steps = ten.schedule()
        self.assertEqual(steps, ten.schedule())
        self.assertEqual(len(steps), 48)
        self.assertEqual(len(set(map(tuple, steps))), 48)
        for batch in steps:
            self.assertEqual([index % 10 for index in batch], list(range(10)))
            self.assertEqual(len({index // 10 for index in batch}), 10)
        for start in range(0, 48, 12):
            indices = [index for batch in steps[start:start+12] for index in batch]
            self.assertEqual(sorted(indices), list(range(120)))
