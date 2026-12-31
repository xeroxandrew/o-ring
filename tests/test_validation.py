import copy
import unittest
from unittest.mock import Mock, patch

from cloud import launch, validation, worker


class ValidationTests(unittest.TestCase):
    def test_roster(self):
        for plate, offset in (("A", 1000), ("B", 2000)):
            cases = validation.cases(plate)
            self.assertEqual([(c["mode"], c["seed"], c["shallow_um"], c["radial_um"], name)
                              for c, name in cases],
                             [(mode, offset+n, x, y, label) for mode, n, x, y in
                              (("valid1", 7, 17, 28), ("valid2", 8, 25, -15))
                              for label in ("pretrained", "adapted")])
            self.assertTrue(all(c["split"] == "validation" for c, _ in cases))
        with self.assertRaises(ValueError):
            validation.cases("C")

    def test_matching_precedes_outcome(self):
        trace = dict(inputs="a", observation="b", noise="c", targets="x")
        left = dict(mode="valid1", scene={}, seed=1007, label="pretrained", calls=[trace, trace])
        right = dict(left, label="adapted", calls=[dict(trace, targets="y")])
        a, b = [[0]*61 for _ in range(2)], [[0]*61]
        b[0][19] = 1
        pair = validation.compare(left, right, a, b)
        self.assertTrue(pair["first_chunk_changed"] and pair["first_target_changed"])
        self.assertEqual(pair["changed_references"], 0)
        self.assertEqual(pair["shared_draws"], 1)
        for key in ("inputs", "observation", "noise"):
            altered = copy.deepcopy(right)
            altered["calls"][0][key] = "changed"
            with self.assertRaises(ValueError):
                validation.compare(left, altered, a, b)
        for key in ("mode", "seed", "scene", "label"):
            with self.assertRaises(ValueError):
                validation.compare(left, dict(right, **{key: None}), a, b)
        b[0][2] = .01
        self.assertEqual(validation.compare(left, right, a, b)["shared_endpoints"], 0)

    def test_no_teacher_targets_or_premature_success(self):
        row = [0, 0, .001] + [0]*58
        commands = [[0]*14 for _ in range(4)]
        item = dict(success=False, frames=1, dt_s=6.25e-6, outcome="plate_clearance", elapsed_s=.001)
        validation._check_trace([row], commands, item, [{}])
        for edit in (dict(outcome="success", success=True, hits=0, deposited=1),
                     dict(dt_s=25e-6), dict(frames=142), dict(elapsed_s=.01)):
            with self.assertRaises(ValueError):
                validation._check_trace([row], commands, dict(item, **edit), [{}])
        commands[0][0] = 1
        with self.assertRaises(ValueError):
            validation._check_trace([row], commands, item, [{}])

    def test_dedicated_allocation_and_fixed_kernels(self):
        cfg = dict(phase="validation", gpu_second=2, cpu_second=1, gib_second=1, gpu_overhead=7)
        self.assertEqual(launch.estimate(cfg), (74*960, 74*2522+7))
        for phase, plate, tool, fixed in (("validation", "B", "hook", False), ("validation", "C", "hook", True),
                                          ("validation", "A", "probe", True), ("policy", "A", "hook", True),
                                          ("adaptation", "A", "hook", True)):
            with self.assertRaises(launch.Blocked):
                launch.launch(dict(cfg, phase=phase), "paired", plate, tool, fixed_kernels=fixed)
        with self.assertRaises(launch.Blocked):
            launch.launch(cfg, "lora", "A", "hook", fixed_kernels=True)
        with self.assertRaisesRegex(launch.Blocked, "Live preview"):
            launch.launch(dict(cfg, phase="policy"), "pi05refined", "A", "hook", fixed_kernels=True, primed=True)

    def test_worker_does_not_request_unrestricted_access(self):
        sdk = Mock()
        image = sdk.Image.debian_slim.return_value
        for method in ("apt_install", "pip_install", "run_commands", "add_local_file", "env"):
            getattr(image, method).return_value = image
        with patch.dict("sys.modules", {"modal": sdk}):
            app, _ = worker.make_job("example", "paired")
        opts = app.function.call_args.kwargs
        self.assertEqual(opts["gpu"], "A100-80GB")
        self.assertTrue(opts["block_network"])
        self.assertEqual(opts["max_containers"], 1)
        self.assertEqual(opts["retries"], 0)
        self.assertEqual(opts["timeout"], 2400)
        sdk.Volume.from_name.assert_called_once_with("example", create_if_missing=False)

    @patch("cloud.launch._adapter_source")
    @patch("cloud.launch.PRIVATE")
    def test_requires_independent_adapter_reload(self, private, source):
        (private/"pilot-index.json").read_bytes.return_value = b"{}"
        source.return_value = ("key", {"updates": 1})
        with self.assertRaises(launch.Blocked):
            launch._validation_source([])
