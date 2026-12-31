from datetime import UTC, datetime, timedelta
import unittest
from unittest.mock import Mock, patch

from cloud import launch, preview, slides, worker
from tests.test_paths import sample


class PreviewTests(unittest.TestCase):
    def test_validate_arm_knots_clip_channels_and_unused_tail(self):
        script, model = (bytes([v])*896 for v in (1, 2))
        for mask in slides.MASKS:
            actual = bytearray(model)
            for i, bit in enumerate(mask):
                if bit == "0":
                    for start in (56*i, 56*i+28):
                        actual[start:start+24] = script[start:start+24]
            preview.check_chunk(mask, actual, script, model)
            for index in (0, 24, 55, 56, 112, 168, 895):
                actual[index] ^= 1
                with self.assertRaises(ValueError):
                    preview.check_chunk(mask, actual, script, model)
                actual[index] ^= 1
        with self.assertRaises(ValueError):
            preview.check_chunk("111", model[:-1], script, model)

    def test_guard_samples_do_not_skew_rms(self):
        grid = preview.common_grid([dict(steps=85328), dict(steps=600)])
        self.assertEqual(list(grid), [1, 513])
        self.assertEqual(len(preview.common_grid([dict(steps=85328)])), 51)
        rows = [sample(1, 0), sample(513, .0002), sample(600, .000234)]
        script = {r["step"]: r.copy() for r in rows}
        rows[1]["right_z_m"] = .001
        rows[-1]["left_z_m"] = .003
        rms, trace, terminal = preview.compare(rows, script, grid)
        self.assertEqual(len(trace), 2)
        self.assertEqual(rms[0], 0)
        self.assertAlmostEqual(rms[1], 1000/(2**.5))
        self.assertAlmostEqual(terminal["left_d_um"], 3000)
        with self.assertRaises(ValueError):
            preview.compare(rows[::2], script, grid)
        del script[600]
        with self.assertRaises(ValueError):
            preview.compare(rows, script, grid)

    def test_before_first_regular_sample_cannot_support_rms(self):
        with self.assertRaises(ValueError):
            preview.common_grid([dict(steps=512)])


class PreviewLaunchTests(unittest.TestCase):
    def test_preview_requires_its_own_gpu_reservations(self):
        cfg = dict(phase="preview", gpu_second=2, cpu_second=1, gib_second=1, gpu_overhead=7,
                   gpu_reserve=190000, max_runs=2, allocation=380000, lifetime_limit=800000,
                   verified_credit=800000, workspace_limit=800000, cycle_baseline=0, overage_checks_passed=True,
                   approved_until_utc=(datetime.now(UTC)+timedelta(hours=1)).isoformat())
        self.assertEqual(launch.estimate(cfg), launch.estimate(cfg, "paths"))
        self.assertEqual(launch.check(cfg, [], 0, 0, "preview"), 190000)
        slot = dict(event="reserve", phase="preview", experiment="preview", amount=190000)
        with self.assertRaises(launch.Blocked):
            launch.check(cfg, [slot, slot], 0, 0, "preview")
        for phase, experiment in (("paths", "preview"), ("preview", "paths"), ("preview", "slides"),
                                  ("preview", "approach"), ("preview", "lora")):
            with self.subTest(phase=phase, experiment=experiment), self.assertRaises(launch.Blocked):
                launch.check(dict(cfg, phase=phase), [], 0, 0, experiment)

    @patch("cloud.launch.command", side_effect=AssertionError)
    def test_reject_invalid_inputs_before_contacting_github(self, command):
        flags = dict(plate="A", tool="hook", fixed_kernels=True, primed=True, video_draft="station-preview")
        for change in (dict(fixed_kernels=False), dict(primed=False), dict(plate="C"), dict(tool="probe"),
                       dict(video_draft=None), dict(video_draft="local.mp4"), dict(reload=True),
                       dict(replay_from="hook-b-example")):
            with self.subTest(change=change), self.assertRaises(launch.Blocked):
                launch.launch(dict(phase="preview"), "preview", **dict(flags, **change))
        command.assert_not_called()
        with patch("cloud.launch.draft_id") as draft, patch("cloud.launch.current_source", side_effect=StopIteration):
            for plate in ("A", "B"):
                with self.assertRaises(StopIteration):
                    launch.launch(dict(phase="preview"), "preview", **dict(flags, plate=plate))
                draft.assert_called_once_with(flags["video_draft"])
                draft.reset_mock()

    @patch("subprocess.run", side_effect=AssertionError)
    def test_preview_worker_is_offline_and_rechecks_adapter_inputs(self, execute):
        sdk = Mock()
        image = sdk.Image.debian_slim.return_value
        for method in ("apt_install", "pip_install", "run_commands", "env", "add_local_file"):
            getattr(image, method).return_value = image
        sdk.App.return_value.function.return_value = lambda fn: fn
        with patch.dict("sys.modules", {"modal": sdk}):
            app, job = worker.make_job("example", "preview")
        sdk.Volume.from_name.assert_called_once_with("example", create_if_missing=False)
        opts = app.function.call_args.kwargs
        for name, value in dict(block_network=True, max_containers=1, retries=0, gpu="A100-80GB",
                                cpu=(8, 8), memory=(65536, 65536), timeout=2400).items():
            self.assertEqual(opts[name], value)
        sources = {call.args[1] for call in image.add_local_file.call_args_list}
        self.assertTrue({"/root/src/simulation/preview.h", "/root/cloud/preview.py",
                         "/root/cloud/preview_video.py", "/root/cloud/path_reference.py"} <= sources)
        replay = dict(controller="primed", parent={"updates": 1}, summary={"updates": 48})
        args = dict(plate="B", tool="hook", fixed_kernels=True, video_draft="station-preview", replay=replay)
        for change in (dict(plate="C"), dict(tool="probe"), dict(fixed_kernels=False), dict(video_draft=None),
                       dict(replay=None), dict(replay=dict(replay, controller="hold")),
                       dict(replay=dict(replay, parent={"updates": 0})),
                       dict(replay=dict(replay, summary={"updates": 1}))):
            with self.subTest(change=change):
                result = job("art_"+"1"*32, "a"*40, **dict(args, **change))
                self.assertEqual(result["failure"], "inputs")
        execute.assert_not_called()
