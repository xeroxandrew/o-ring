import csv
from datetime import UTC, datetime, timedelta
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from cloud import adapt, episodes, launch, paired, pi05, policy, slides, validation, worker


class SlideTraceTests(unittest.TestCase):
    def test_targets_are_selected_per_channel(self):
        chunks = [[[i*100+j+offset for j in range(14)] for i in range(16)] for offset in (0, 10000)]
        for mask in slides.MASKS:
            arms, left, right = (chunks[int(bit)] for bit in mask)
            rows = [[0]*19 + a[:6] + [l[6]] + a[7:13] + [r[13]] for a, l, r in zip(arms, left, right)][:4]
            slides._check_targets(mask, rows, chunks)
            for index in (19, 25, 26, 32):
                rows[-1][index] += 1
                with self.assertRaises(ValueError):
                    slides._check_targets(mask, rows, chunks)
                rows[-1][index] -= 1

    def test_guard_and_per_step_extrema_must_agree_with_samples(self):
        item = dict(steps=20, elapsed_s=.0001, outcome="slide_limit")
        with TemporaryDirectory() as tmp:
            out = Path(tmp)
            with (out/"slides.csv").open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(slides.HEADER)
                for step in (0, 1, 20):
                    row = [step, step*.000005]+[0]*18
                    if step == 20:
                        row[slides.HEADER.index("right_inner_m")] = -.000041
                    w.writerow(row)
            def write(limit, low):
                with (out/"extrema.csv").open("w", newline="") as f:
                    w = csv.writer(f)
                    w.writerow("slide lower_m upper_m min_m min_s max_m max_s limit".split())
                    for name in slides.SLIDES:
                        hit = name == "right_inner"
                        w.writerow([name, -.00004, .00041, low if hit else 0, .0001, 0, 0, limit if hit else "none"])
            write("lower", -.000041)
            _, trace = slides._trace(out, item)
            self.assertEqual(item["slide_stop"], "right_inner lower")
            self.assertAlmostEqual(trace[-1]["right_inner_um"], -41)
            for limit, low in (("none", -.000041), ("upper", -.000041), ("lower", -.00004)):
                write(limit, low)
                with self.assertRaises(ValueError):
                    slides._trace(out, item)


class SlideLaunchTests(unittest.TestCase):
    @patch("cloud.artifacts.read_remote")
    def test_control_prefix_keeps_the_last_partial_prediction(self, remote):
        prior = dict(key="a", pins={}, summary={"adapter": "one"})
        continued = dict(key="b", pins={}, summary={"adapter": "continued"}, parent=prior["summary"],
                         controller="primed")
        owners = {key: {"artifact_id": key} for key in slides.RECORDINGS["A"]}
        results, trajectory = [], ["case,frame,state"]
        for i, (case, role) in enumerate(validation.cases("A")):
            frames = 5 if case["mode"] == "valid1" else 17
            item = dict.fromkeys(policy.FIELDS, 0)
            item.update(mode=case["mode"], label=role, seed=case["seed"], frames=frames, guard_pair="none",
                        calls=list(range((frames+3)//4)), original_observation=True)
            results.append(item)
            trajectory.extend(f"{i},{f},state-{f}" for f in range(frames))

        def read(volume, key, name):
            if name == "trajectory.csv":
                return owners[key], "\n".join(trajectory).encode()
            index = slides.RECORDINGS["A"].index(key)
            protocol = dict(controller="primed", adapter=slides.LABELS[index], split=adapt.digest({}),
                            compiler_flag=pi05.FIXED_KERNELS, openpi=pi05.OPENPI, weights=pi05.REVISION,
                            window=4, chunk=16, prompt=policy.PROMPTS["ring"])
            report = dict(plate="A", experiment=("paired", "approachcheck")[index], replay_identical=True,
                          results=results, protocol=protocol)
            return owners[key], json.dumps(report).encode()

        remote.side_effect = read
        args = ("A", continued, prior, owners.__getitem__, "example")
        refs = slides.source(*args, frames=16)["refs"]
        for mode, n, calls in (("valid1", 5, 2), ("valid2", 16, 4)):
            for label in slides.LABELS:
                ref = refs[mode+"-"+label]
                self.assertEqual(ref["control_calls"], adapt.digest(list(range(calls))))
                self.assertEqual(ref["control_states"], adapt.digest([[str(f), f"state-{f}"] for f in range(n)]))
        self.assertNotIn("control_calls", slides.source(*args)["refs"]["valid1-one"])
        results[1]["calls"].pop()
        with self.assertRaisesRegex(ValueError, "Incomplete reference history"):
            slides.source(*args, frames=16)

    def test_separate_gpu_allocation_excludes_training(self):
        cfg = dict(phase="slides", gpu_second=2, cpu_second=1, gib_second=1, gpu_overhead=7,
                   gpu_reserve=190000, max_runs=2, allocation=380000, lifetime_limit=400000,
                   verified_credit=400000, workspace_limit=400000, cycle_baseline=0, overage_checks_passed=True,
                   approved_until_utc=(datetime.now(UTC) + timedelta(hours=1)).isoformat())
        for name in (None, "slides"):
            self.assertEqual(launch.estimate(cfg, name), (74*960, 74*2522+7))
        self.assertEqual(launch.check(cfg, [], 0, 0, "slides"), 190000)
        reservation = dict(event="reserve", phase="slides", experiment="slides", amount=190000)
        for rows, metered, billed in (([reservation]*2, 0, 0), ([], 190001, 0), ([], 0, 1)):
            with self.assertRaises(launch.Blocked):
                launch.check(cfg, rows, metered, billed, "slides")
        for name in ("approach", "approachcheck", "paired", "lora", "collect"):
            with self.subTest(name=name), self.assertRaises(launch.Blocked):
                launch.check(cfg, [], 0, 0, name)
        with self.assertRaises(launch.Blocked):
            launch.check(dict(cfg, phase="validation"), [], 0, 0, "slides")

    @patch("cloud.launch.command", side_effect=AssertionError)
    def test_require_primed_fixed_hook_and_github_draft_before_launch(self, command):
        cfg = dict(phase="slides")
        flags = dict(fixed_kernels=True, primed=True, video_draft="station-example")
        for plate, tool, changes in (
            ("A", "hook", dict(primed=False)), ("B", "hook", dict(fixed_kernels=False)),
            ("A", "hook", dict(reload=True)), ("B", "hook", dict(replay_from="hook-b-example")),
            ("A", "hook", dict(video_draft=None)), ("B", "hook", dict(video_draft="local.mp4")),
            ("A", "probe", {}), ("C", "hook", {}),
        ):
            with self.subTest(plate=plate, tool=tool, flags=changes), self.assertRaises(launch.Blocked):
                launch.launch(cfg, "slides", plate, tool, **dict(flags, **changes))
        command.assert_not_called()
        with patch("cloud.launch.draft_id") as draft, patch("cloud.launch.current_source", side_effect=StopIteration):
            for plate in ("A", "B"):
                with self.assertRaises(StopIteration):
                    launch.launch(cfg, "slides", plate, "hook", **flags)
                draft.assert_called_once_with("station-example")
                draft.reset_mock()

    @patch("subprocess.run", side_effect=AssertionError)
    def test_offline_worker_includes_slide_sources_and_rechecks_inputs(self, execute):
        sdk = Mock()
        image = sdk.Image.debian_slim.return_value
        for method in ("apt_install", "pip_install", "run_commands", "env", "add_local_file"):
            getattr(image, method).return_value = image
        sdk.App.return_value.function.return_value = lambda func: func
        with patch.dict("sys.modules", {"modal": sdk}):
            app, job = worker.make_job("example", "slides")
        sdk.Volume.from_name.assert_called_once_with("example", create_if_missing=False)
        opts = app.function.call_args.kwargs
        for field, value in dict(name="slides", cpu=(8, 8), memory=(65536, 65536), gpu="A100-80GB",
                                 block_network=True, retries=0, max_containers=1, timeout=2400).items():
            self.assertEqual(opts[field], value)
        sources = {call.args[1] for call in image.add_local_file.call_args_list}
        self.assertTrue({"/root/src/simulation/slides.h", "/root/cloud/slides.py",
                         "/root/cloud/slide_video.py", "/root/cloud/paired.py"} <= sources)
        replay = dict(controller="primed", parent={"updates": 1}, summary={"updates": 48})
        inputs = dict(plate="A", tool="hook", video_draft="station-example", replay=replay, fixed_kernels=True)
        for changes in (dict(fixed_kernels=False), dict(plate="C"), dict(tool="probe"), dict(video_draft=None),
                        dict(replay=None), dict(replay=dict(replay, controller="hold")),
                        dict(replay=dict(replay, parent={"updates": 0})),
                        dict(replay=dict(replay, summary={"updates": 1}))):
            with self.subTest(changes=changes):
                result = job("art_" + "1"*32, "b"*40, **dict(inputs, **changes))
                self.assertEqual(result["failure"], "inputs")
        execute.assert_not_called()

    @patch("cloud.pi05._digest", return_value="digest")
    def test_first_chunk_keeps_preview_while_commands_track_executed_steps(self, digest):
        rng = Mock()
        rng.split.return_value = (1, 2)
        numpy = Mock(uint8="u", float32="f")
        cameras = [SimpleNamespace(shape=episodes.SHAPE, dtype="u") for _ in range(3)]
        state = SimpleNamespace(shape=(14,), dtype="f")
        first, second = [list(range(start, start+16)) for start in (0, 16)]

        def prepare(raw):
            return SimpleNamespace(images=raw["image"], image_masks=raw["image_mask"], state=state,
                                   tokenized_prompt="tokens", tokenized_prompt_mask="mask")

        client = paired._Client(prepare, Mock(side_effect=[first, second, second]))
        with patch.dict("sys.modules", {"jax": SimpleNamespace(random=rng), "numpy": numpy}):
            client.reset(7)
            for _ in range(2):
                client.infer(cameras, state, policy.PROMPTS["ring"])
            self.assertEqual(client.first_chunk, first)
            self.assertEqual(client.commands, first[:4] + second[:4])
            client.reset(8)
            self.assertIsNone(client.first_chunk)
            self.assertFalse(client.commands)
            client.infer(cameras, state, policy.PROMPTS["ring"])
            self.assertEqual(client.first_chunk, second)
