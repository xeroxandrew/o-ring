import hashlib
import json
import unittest
from unittest.mock import Mock, patch

from cloud import adapt, launch


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.pins = {"version": 1, "sources": []}
        self.commit = "e"*40
        self.metrics = dict(commit=self.commit, updates=1, parameters=adapt.PARAMETERS,
                            protocol=adapt.protocol(self.pins), samples="1"*64, adapter="2"*64,
                            adapter_bytes=adapt.PARAMETERS*4+1024, frozen_before="3"*64, frozen_after="3"*64,
                            stock="4"*64, initial="4"*64, final="5"*64, reloaded="5"*64, changed_factors=5,
                            changed_predictions=10, before=[.5]*10, after=[.48]*10, example_norms=[.1]*10,
                            gradient_norm=.7, update_norm=.2)

    def test_accept_only_finite_adapter_update(self):
        adapt.validate(self.metrics, self.pins, self.commit)
        for change in (dict(stock="9"*64), dict(frozen_after="7"*64), dict(initial="5"*64, stock="5"*64),
                       dict(adapter_bytes=1024), dict(gradient_norm=0), dict(update_norm=float("inf")),
                       dict(after=[float("nan")]*10), dict(before=[.5]*9), dict(example_norms=[0]*10),
                       dict(changed_factors=8), dict(changed_predictions=0), dict(reloaded="8"*64)):
            with self.subTest(fields=change.keys()), self.assertRaises(ValueError):
                adapt.validate(dict(self.metrics, **change), self.pins, self.commit)
        with self.assertRaises(ValueError):
            adapt.validate(self.metrics, dict(self.pins, version=2), self.commit)

    def test_fresh_worker_requires_same_input_output_and_saved_adapter(self):
        check = dict(self.metrics, updates=0, parent=adapt.digest(self.metrics))
        adapt.validate(check, self.pins, self.commit, self.metrics)
        for change in (dict(updates=1), dict(parent="8"*64), dict(samples="9"*64), dict(adapter="6"*64),
                       dict(final="7"*64, reloaded="7"*64), dict(after=[.1]*10)):
            with self.assertRaises(ValueError):
                adapt.validate(dict(check, **change), self.pins, self.commit, self.metrics)

    @patch("cloud.ten.validate")
    def test_require_full_readback_and_only_one_update(self, validate):
        payload = json.dumps(self.pins).encode()
        rows = [dict(event="complete", index_sha256=hashlib.sha256(payload).hexdigest(),
                     windows=dict(train=1512, validation=504, test=504))]
        source = lambda reload: launch._adapter_source(rows, self.pins, payload, reload)
        self.assertEqual(source(False), (None, None))
        with self.assertRaises(launch.Blocked):
            source(True)
        with self.assertRaises(launch.Blocked):
            launch._adapter_source(rows, self.pins, payload+b" ", False)
        rows.append(dict(event="complete", artifact_id="test", experiment="lora",
                         summary=self.metrics, commit=self.commit))
        with self.assertRaises(launch.Blocked):
            source(False)
        self.assertEqual(source(True), ("test", self.metrics))
        validate.assert_called_with(self.pins)

    def test_verify_report_from_volume_before_recording_success(self):
        sdk = Mock()
        read = sdk.Volume.from_name.return_value.read_file
        with patch.dict("sys.modules", {"modal": sdk}), patch.object(launch, "record") as log:
            read.return_value = [b"{}"]
            with self.assertRaises(ValueError):
                launch._adapter_result("example", "trial", self.commit, self.pins, self.metrics, None)
            log.assert_not_called()
            read.return_value = [json.dumps(self.metrics).encode()]
            launch._adapter_result("example", "trial", self.commit, self.pins, self.metrics, None)
            log.assert_called_once()

    def test_account_for_gpu_and_reject_wrong_request_before_launch(self):
        cfg = dict(phase="adaptation", cpu_second=1, gib_second=1, gpu_second=2, gpu_overhead=11)
        self.assertEqual(launch.estimate(cfg), (74*840, 74*2222+11))
        for options in ({}, dict(fixed_kernels=True, video_draft="station-example"),
                        dict(fixed_kernels=True, replay_from="other")):
            with self.assertRaises(launch.Blocked):
                launch.launch(cfg, "lora", "A", "hook", **options)
        with self.assertRaises(launch.Blocked):
            launch.launch(dict(phase="collection"), "lora", "A", "hook", fixed_kernels=True)
        with self.assertRaises(launch.Blocked):
            launch.launch(dict(phase="collection"), "collect", "A", "hook", fixed_kernels=True, reload=True)
