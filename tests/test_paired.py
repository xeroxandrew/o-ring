import copy
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from cloud import adapt, episodes, paired, pi05, policy


class PairedTests(unittest.TestCase):
    @patch("cloud.ten.validate")
    @patch("cloud.adapt.validate")
    def test_compare_private_report_before_loading_model(self, validate, roster):
        key, pins = "art_" + "e"*32, {"version": 1}
        report = dict(commit="1"*40, adapter="2"*64)
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root/"adapters"/key
            source.mkdir(parents=True)
            (source/"summary.json").write_text(json.dumps(report))
            self.assertEqual(paired._source(root, pins, key, report), source/"expert.safetensors")
            roster.assert_called_once_with(pins)
            validate.assert_called_once_with(report, pins, report["commit"])
            with self.assertRaises(ValueError):
                paired._source(root, pins, key, dict(report, adapter="0"*64))
            with self.assertRaises(ValueError):
                paired._source(root, pins, "../"+key, report)

    def test_reject_altered_adapter_before_tensor_access(self):
        with TemporaryDirectory() as tmp, patch.dict(sys.modules, {
                name: Mock() for name in ("flax", "flax.traverse_util", "jax", "numpy",
                                          "safetensors", "safetensors.numpy")}):
            path = Path(tmp)/"adapter"
            path.write_bytes(b"updated")
            summary = dict(adapter=adapt._file_hash(path), adapter_bytes=path.stat().st_size)
            path.write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "checkpoint bytes"):
                adapt._restore(path, None, summary)

    def test_noise_follows_each_episode_even_if_replans_interleave(self):
        random = SimpleNamespace(key=lambda x: x, split=lambda x: (x+1, x*2),
                                 normal=lambda key, shape: (key, shape), fold_in=lambda key, _: key+9)
        numpy = SimpleNamespace(uint8="u", float32="f", True_=True,
                                isfinite=lambda x: SimpleNamespace(all=lambda: True))
        cameras = [SimpleNamespace(shape=episodes.SHAPE, dtype="u", view=i) for i in range(3)]
        state = SimpleNamespace(shape=(14,), dtype="f")
        prompt = policy.PROMPTS["ring"]

        def prepare(raw):
            self.assertEqual(set(raw), {"image", "image_mask", "prompt", "state"})
            self.assertEqual(list(raw["image"]), list(pi05.CAMERAS))
            return SimpleNamespace(images=raw["image"], image_masks=raw["image_mask"], state=state,
                                   tokenized_prompt="tokens", tokenized_prompt_mask="mask")

        with patch.dict(sys.modules, {"jax": SimpleNamespace(random=random), "numpy": numpy}), \
                patch("cloud.pi05._digest", side_effect=lambda *arrays: repr(arrays)):
            original = paired._Client(prepare, lambda obs, key, noise: "base")
            a, b = copy.copy(original), copy.copy(original)
            b.predict = lambda obs, key, noise: "adapted"
            a.reset(1007)
            b.reset(1007)
            for client in (a, b, b, a):
                client.infer(cameras, state, prompt)
            self.assertEqual(len(a.trace), 2)
            self.assertEqual(a.trace[0]["noise"], repr(((2014, (1, 16, 32)),)))
            self.assertNotEqual(a.trace[0]["noise"], a.trace[1]["noise"])
            for left, right in zip(a.trace, b.trace, strict=True):
                for field in ("observation", "inputs", "noise"):
                    self.assertEqual(left[field], right[field])
                self.assertNotEqual(left["targets"], right["targets"])
            a.reset(1008)
            self.assertFalse(a.trace)
            self.assertEqual(len(b.trace), 2)
            with self.assertRaises(ValueError):
                a.infer(cameras, state, "an unrelated task")
