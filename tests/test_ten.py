import unittest
from types import SimpleNamespace
from unittest.mock import patch

from cloud import corpus, episodes, pi05, pilot, policy, ten


def inventory():
    splits = {"train": [], "validation": [], "test": []}
    sources, evaluation = [], []
    for name in pilot.PLACEMENTS:
        for plate in ("A", "B"):
            session = plate + "-" + name
            sources.append(dict(plate=plate, experiment=name, session=session, passed=True,
                                recording=session, sha256=session))
            for c in pilot.plan(plate, name):
                if c["split"] in splits:
                    splits[c["split"]].append([session, c["mode"]])
                if name == "holdout":
                    evaluation.append(dict(c, plate=plate))
    return dict(version=1, full_windows_per_episode=126, sources=sources, splits=splits, evaluation=evaluation)


def sample():
    image = {key: SimpleNamespace(shape=episodes.SHAPE, dtype="uint8") for key in pi05.CAMERAS}
    return dict(image=image, image_mask=dict.fromkeys(image, True), prompt=policy.PROMPTS["ring"],
                state=SimpleNamespace(shape=(14,), dtype="float32"),
                actions=SimpleNamespace(shape=(16, 14), dtype="float32"))


class TenTests(unittest.TestCase):
    @patch("cloud.corpus.from_index")
    def test_only_one_complete_window_per_demonstration(self, loader):
        pins = inventory()
        data = loader.return_value
        data.ids = list(map(tuple, pins["splits"]["train"]))
        data.__len__.return_value = 12*corpus.WINDOWS
        data.__getitem__.side_effect = lambda i: sample()
        self.assertEqual(len(ten.samples(pins)), 10)
        loader.assert_called_once_with(pins, "train")
        requested = [divmod(c.args[0], corpus.WINDOWS) for c in data.__getitem__.call_args_list]
        self.assertEqual(requested, [(i+offset, frame) for i, frame in enumerate((0, 16, 36, 78, 125))
                                     for offset in (0, 6)])
        self.assertEqual(ten.FRAMES[-1]+episodes.CHUNK_SIZE, episodes.FRAME_COUNT)
        data.ids.reverse()
        with self.assertRaises(ValueError):
            ten.samples(pins)

    @patch("cloud.corpus.from_index")
    def test_reject_changes_before_data_access(self, loader):
        for edit in (
            lambda p: p["sources"][0].update(passed=False),
            lambda p: p["sources"][1].update(plate="C"),
            lambda p: p["sources"][2].update(session="A-pilot"),
            lambda p: p["sources"][1].update(sha256="A-pilot"),
            lambda p: p["splits"]["train"].pop(),
            lambda p: p["splits"]["train"][1].__setitem__(1, "train1"),
            lambda p: p["splits"]["test"].append(p["splits"]["train"][0]),
            lambda p: p["evaluation"][0].update(group="deposit-v2-5-21"),
            lambda p: p.update(full_windows_per_episode=141),
        ):
            pins = inventory()
            edit(pins)
            with self.assertRaises(ValueError):
                ten.samples(pins)
        loader.assert_not_called()

    def test_only_checkpoint_fields(self):
        for edit in (lambda s: s.update(seed=1001), lambda s: s.update(action_is_pad=True),
                     lambda s: s.update(prompt="other"), lambda s: s["image"].pop(pi05.CAMERAS[0]),
                     lambda s: s["image_mask"].update({pi05.CAMERAS[0]: False}),
                     lambda s: s.update(actions=SimpleNamespace(shape=(15, 14), dtype="float32"))):
            item = sample()
            edit(item)
            with self.assertRaises(ValueError):
                ten._check(item)
