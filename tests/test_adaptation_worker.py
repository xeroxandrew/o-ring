from pathlib import Path
import unittest
from unittest.mock import ANY, Mock, patch

import cloud
from cloud import episodes, pi05, worker


class AdaptationWorkerTests(unittest.TestCase):
    def setUp(self):
        self.key, self.commit, self.pins = "art_" + "a"*32, "b"*40, {"version": 1}
        self.sdk = Mock()
        self.image = self.sdk.Image.debian_slim.return_value
        for method in ("apt_install", "pip_install", "run_commands", "env", "add_local_file"):
            getattr(self.image, method).return_value = self.image
        self.sdk.App.return_value.function.return_value = lambda func: func
        self.volume = self.sdk.Volume.from_name.return_value
        with patch.dict("sys.modules", {"modal": self.sdk}), patch.object(worker, "_source_path", Path):
            self.app, self.job = worker.make_adaptation_job("example")

    def test_private_gpu_worker(self):
        self.assertNotIn("lora", (*worker.COLLECTION, *worker.POLICY, *worker.INFERENCE))
        self.sdk.Volume.from_name.assert_called_once_with("example", create_if_missing=False)
        limits = self.app.function.call_args.kwargs
        self.assertEqual(limits["volumes"], {"/artifacts": self.volume})
        self.assertTrue(limits["block_network"])
        self.assertFalse(limits["include_source"])
        self.assertEqual(limits["gpu"], "A100-80GB")
        self.assertEqual(limits["cpu"], (8, 8))
        self.assertEqual(limits["memory"], (65536, 65536))
        self.assertEqual(limits["max_containers"], 1)
        self.assertEqual(limits["retries"], 0)
        self.assertEqual(limits["timeout"], 2100)
        self.assertEqual(limits["startup_timeout"], 120)
        self.assertEqual(limits["scaledown_window"], 2)

    def test_pinned_reader_and_model_share_the_image(self):
        build = " ".join(arg for call in self.image.run_commands.call_args_list for arg in call.args)
        self.assertIn(episodes.REVISION, build)
        self.assertIn(pi05.OPENPI, build)
        env = self.image.env.call_args.args[0]
        self.assertEqual(env["HF_HUB_OFFLINE"], "1")
        self.assertEqual(env["OMP_NUM_THREADS"], "1")
        self.assertEqual(set(env["PYTHONPATH"].split(":")),
                         {"/opt/openpi/src", "/opt/openpi/packages/openpi-client/src", "/opt/lerobot"})
        sources = {call.args[1] for call in self.image.add_local_file.call_args_list}
        self.assertTrue({"/root/cloud/adapt.py", "/root/cloud/ten.py", "/root/cloud/corpus.py"} <= sources)
        self.assertTrue(all(Path(name).parent.as_posix() == "/root/cloud" for name in sources))
        self.assertNotIn("/root/cloud/launch.py", sources)

    def test_missing_fixed_kernels_or_invalid_reload_block_before_training(self):
        with patch.object(cloud, "adapt", create=True) as adapt:
            for kwargs in ({}, dict(fixed_kernels=1), dict(fixed_kernels=True, reload_from=self.key),
                           dict(fixed_kernels=True, reload_from="../other")):
                result = self.job(self.key, self.commit, self.pins, **kwargs)
                self.assertEqual(result["failure"], "inputs")
            adapt.run.assert_not_called()
            self.volume.commit.assert_not_called()

    def test_commit_before_success_on_update_and_reload(self):
        with patch.object(cloud, "adapt", create=True) as adapt:
            adapt.run.return_value = {"ok": True}
            for ref in (None, "art_" + "c"*32):
                self.volume.reset_mock()
                result = self.job(self.key, self.commit, self.pins, fixed_kernels=True, reload_from=ref)
                adapt.run.assert_called_with(Path("/artifacts"), self.key, self.commit, self.pins, ANY, ref)
                self.volume.commit.assert_called_once_with()
                self.assertEqual(result, {"summary": {"ok": True}})
            self.volume.commit.side_effect = OSError("private destination")
            self.assertEqual(self.job(self.key, self.commit, self.pins, fixed_kernels=True),
                             {"failure": "persistence", "detail": "OSError"})

    def test_failure_omits_private_details(self):
        def fail(root, key, commit, pins, mark, reload_from):
            mark("model-restore")
            raise ValueError(f"{root}/{key}")

        with patch.object(cloud, "adapt", create=True) as adapt:
            adapt.run.side_effect = fail
            result = self.job(self.key, self.commit, self.pins, fixed_kernels=True)
            self.assertEqual(result, {"failure": "model-restore", "detail": "ValueError"})
            self.volume.commit.assert_not_called()
