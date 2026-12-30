import contextlib
import hashlib
import io
import json
import struct
import unittest
from unittest.mock import patch

from cloud import artifacts, compare, pi05, policy, repeat


def sign(row):
    data = b"".join(struct.pack("<14f", *a) for a in row["actions"])
    row["hashes"]["targets"] = hashlib.sha256(b'["float32","<f4",[16,14]]\n' + data).hexdigest()


def summary(nonce):
    protocol = dict(weights=pi05.REVISION, openpi=pi05.OPENPI, prompts=policy.PROMPTS.copy(),
                    compiler_flag=repeat.FLAG, worker_nonce=nonce*32, denoising_steps=10,
                    cases=policy.CASES["pi05repeat"], plates=list("AAAABBBB"), first_command_only=True,
                    first_substeps=[1, 16]*4, camera_stop_m=[None, .001]*4)
    results = []
    for plate, (task, seed, window) in zip(protocol["plates"], protocol["cases"], strict=True):
        prediction = {}
        for mode in compare.MODES:
            hashes = {k: hashlib.sha256((k+plate).encode()).hexdigest() for k in compare.STAGES}
            hashes["prompt"] = hashlib.sha256(policy.PROMPTS["ring"].encode()).hexdigest()
            hashes["noise"] = str(seed)*64
            actions = [[float(seed)]*14 for _ in range(16)]
            prediction[mode] = dict(hashes=hashes, actions=actions, repeat_equal=True, warm_ms=1.)
            sign(prediction[mode])
        results.append(dict(plate=plate, seed=seed, task=task, window=window, frames=1.,
                            prediction=prediction))
    return dict(experiment="pi05repeat", replay_identical=True, protocol=protocol, results=results)


class CompareTests(unittest.TestCase):
    def setUp(self):
        self.left = summary("a")
        self.right = summary("b")

    def test_order_independent_and_no_private_output(self):
        self.right["results"].reverse()
        result = compare.compare(self.left, self.right)
        self.assertTrue(result["passed"] and result["default_passed"])
        self.assertIsNone(result["across_workers"]["fixed"]["B"]["first_difference"])
        for private in ("a"*32, "b"*32, "hashes", "actions", policy.PROMPTS["ring"]):
            self.assertNotIn(private, json.dumps(result))

    def test_default_drift_separates_first_and_chunk_maxima(self):
        for case in self.right["results"][4:6]:
            row = case["prediction"]["default"]
            row["hashes"]["normalized"] = "f"*64
            row["actions"][0][7], row["actions"][0][13] = .125, -.25
            row["actions"][15][5], row["actions"][15][6] = -.5, .75
            sign(row)
        result = compare.compare(self.left, self.right)
        self.assertTrue(result["passed"] and result["inputs_equal"])
        self.assertFalse(result["default_passed"])
        self.assertTrue(result["across_workers"]["default"]["A"]["equal"])
        self.assertTrue(result["across_timesteps"]["default"]["B"]["equal"])
        for row in (result["across_workers"]["default"]["B"], result["across_compilers"]["B"]):
            self.assertEqual(row["changed"], ["normalized", "targets"])
            self.assertEqual(row["first_difference"], "normalized")
            self.assertEqual((row["first_joint_rad"], row["first_aperture"]), (.125, .25))
            self.assertEqual((row["chunk_joint_rad"], row["chunk_aperture"]), (.5, .75))

    def test_input_and_repeat_failures(self):
        row = self.right["results"][1]["prediction"]["fixed"]
        row["repeat_equal"] = False
        result = compare.compare(self.left, self.right)
        self.assertFalse(result["passed"] or result["fixed_passed"])
        self.assertTrue(result["inputs_equal"])
        row["repeat_equal"] = True
        row["hashes"].update(noise="a"*64, processed_right="f"*64, raw_right="e"*64)
        result = compare.compare(self.left, self.right)
        self.assertFalse(result["passed"] or result["inputs_equal"])
        self.assertEqual(result["across_timesteps"]["fixed"]["A"]["first_difference"], "raw_right")

    def test_invalid_metadata_and_targets(self):
        for key, value in (("worker_nonce", "a"*32), ("worker_nonce", "X"*32), ("openpi", "old"),
                           ("compiler_flag", ""), ("denoising_steps", 9), ("first_substeps", [1]*8)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                sample = summary("b")
                sample["protocol"][key] = value
                compare.compare(self.left, sample)
        row = self.right["results"][0]["prediction"]["fixed"]
        for item, key, value in ((row, "repeat_equal", 1), (row, "hashes", {}),
                                 (row["hashes"], "state", "x"*64), (row, "actions", []),
                                 (row["actions"], 0, [0.]), (row["actions"][0], 0, .5),
                                 (row["actions"][0], 0, float("nan"))):
            old, item[key] = item[key], value
            with self.assertRaises(ValueError):
                compare.compare(self.left, self.right)
            item[key] = old
        self.right["results"][0] = self.right["results"][1]
        with self.assertRaises(ValueError):
            compare.compare(self.left, self.right)

    def test_cli_checks_ownership_and_hides_provider_errors(self):
        args = ["hook-a-"+"1"*12, "hook-b-"+"2"*12]
        first, second = [dict(name=artifacts._RECORDINGS["pi05repeat"]["name"], artifact_id=k)
                         for k in ("first", "second")]
        out = io.StringIO()
        with (patch.object(compare.launch, "lookup", side_effect=[first, second, first, second]),
              patch.object(compare.launch, "volume_name", return_value="volume"),
              patch.object(artifacts, "read_remote", side_effect=[
                  (first, json.dumps(self.left)), (second, json.dumps(self.right)),
                  (second, json.dumps(self.left)), OSError("private details")]) as read,
              contextlib.redirect_stdout(out)):
            self.assertEqual(compare.main([args[0]]*2), 2)
            read.assert_not_called()
            self.assertEqual(compare.main(args), 0)
            read.assert_called_with("volume", "second", "summary.json")
            self.assertEqual(compare.main(args), 2)
            self.assertEqual(compare.main(args), 2)
        self.assertNotIn("private details", out.getvalue())
