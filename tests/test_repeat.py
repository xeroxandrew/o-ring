import io
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from cloud import launch, pi05, policy, repeat, worker


class RepeatTests(unittest.TestCase):
    def test_limits_and_first_command_order(self):
        self.assertIn("pi05repeat", worker.INFERENCE)
        self.assertEqual(worker.worker_timeout("pi05repeat"), 940)
        self.assertEqual(worker.worker_cores("pi05repeat"), 8)
        self.assertEqual(policy.CASES["pi05repeat"],
                         [(mode, seed, 4) for _ in range(2) for seed in (0, 1) for mode in ("ring", "refined")])
        self.assertEqual(worker.worker_timeout("pi05refined"), 2400)

    def test_sampler_captures_the_actual_inputs_without_mutating_the_policy(self):
        tensors = dict(zip(pi05.CAMERAS, ("top", "wrist1", "wrist2")))
        obs = SimpleNamespace(images=tensors, image_masks=dict.fromkeys(tensors, True), state="q",
                              tokenized_prompt="ids", tokenized_prompt_mask="mask",
                              token_ar_mask=None, token_loss_mask=None)
        trace = {}
        def sample(rng, observation, **kwargs):
            self.assertIs(observation, obs)
            self.assertEqual(rng, 9)
            self.assertEqual(trace["noise"], "noise")
            self.assertEqual(trace["processed_right"], "wrist2")
            self.assertEqual(trace["tokens"], "ids")
            self.assertNotIn("normalized", trace)
            return "output"
        original = SimpleNamespace(_sample_actions=sample)
        wrapped = pi05._traced_policy(original, trace)
        with patch("cloud.pi05._digest", side_effect=lambda *vals: vals[0]):
            with self.assertRaises(ValueError):
                wrapped._sample_actions(9, obs, num_steps=10)
            result = wrapped._sample_actions(9, obs, num_steps=10, noise="noise")
        self.assertIs(original._sample_actions, sample)
        self.assertEqual(trace["normalized"], result)

    def test_plain_call_follows_the_same_seed_and_exposes_a_difference(self):
        model = Mock()
        def predict(images, state, prompt, trace=None):
            if trace is not None:
                trace["targets"] = "initial"
            return Mock()
        model.infer.side_effect = predict
        with patch("cloud.repeat._digest", return_value="other"):
            with self.assertRaisesRegex(ValueError, "Tracing changed"):
                repeat.predict(model, 1, [], Mock())
        self.assertEqual([c.args for c in model.reset.call_args_list], [(1,), (1,)])
        with self.assertRaises(ValueError):
            repeat.predict(model, 2, [], Mock())

    def test_compiler_flag_precedes_jax_import(self):
        with patch.dict(os.environ, XLA_FLAGS="--untouched"):
            pi05._select_kernels(False)
            self.assertEqual(os.environ["XLA_FLAGS"], "--untouched")
            with patch.dict(sys.modules, jax=Mock()):
                with self.assertRaisesRegex(RuntimeError, "before importing"):
                    pi05._select_kernels(True)
            pi05._select_kernels(True)
            self.assertEqual(os.environ["XLA_FLAGS"], "--untouched "+pi05.FIXED_KERNELS)
            for fixed in (True, False):
                with self.assertRaisesRegex(ValueError, "original"):
                    pi05._select_kernels(fixed)

    def test_ring_options_reach_the_regular_adapter(self):
        for name in ("pi05ring", "pi05refined"):
            for fixed in (True, False):
                with TemporaryDirectory() as work, patch("cloud.pi05.Yam", side_effect=StopIteration) as yam:
                    with self.assertRaises(StopIteration):
                        policy.evaluate(Path(work), Path(work), "B", name, Mock(), Mock(), Mock(),
                                        fixed_kernels=fixed)
                    self.assertIs(yam.call_args.kwargs["fixed_kernels"], fixed)
        with self.assertRaisesRegex(launch.Blocked, "fixed-kernels"):
            launch.launch({"phase":"policy"}, "pi05repeat", "A", "hook", fixed_kernels=True)

    def test_reject_an_incomplete_matrix(self):
        child = Mock(stdin=io.BytesIO())
        child.wait.return_value = 0
        child.poll.return_value = 0
        with patch("subprocess.Popen") as start:
            start.return_value.__enter__.return_value = child
            batch = repeat.Batch()
            with self.assertRaisesRegex(ValueError, "Incomplete"):
                with batch.sample():
                    self.assertIs(batch.child, child)
