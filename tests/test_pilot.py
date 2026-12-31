import copy
import unittest

from cloud import collection, corpus, episodes, launch, outward, pi05, pilot, policy, teleop, worker


def manifest(plate, experiment):
    session = plate+"-"+experiment
    rows = pilot.plan(plate, experiment)
    for c in rows:
        key = session+"-"+c["mode"]
        r = dict(frames=141, hits=0, limited=0, gap_m=.00001, overlap_m=.000002, min_camera_gap_m=.02,
                 engaged=1, lifted=1, retained=1, captured=1, cleared=1, arrived=1,
                 released=1, deposited=1, success=1, outcome="success")
        c.update(eligible=experiment=="pilot", id=key, correct=True, commands_sha256=key, rgb_sha256=key,
                 replay=r, outcome="deposited", disposition="executable")
    protocol = dict(fixed_kernels=True, xla_flags=pi05.FIXED_KERNELS, tracker=collection.TRACKER,
                    cameras=collection.CAMERAS, preview=3, nodes=96, deterministic_cpu=True,
                    lerobot_revision=episodes.REVISION, fps=30, chunk=16, prompt=policy.PROMPTS["ring"])
    return dict(version=2, session=session, plate=plate, experiment=experiment, license="private",
                episodes=rows, protocol=protocol, training_enabled=experiment=="pilot",
                training_ids=[c["id"] for c in rows if c["eligible"]])


class PilotTests(unittest.TestCase):
    def test_readback_scope(self):
        self.assertNotIn("readback", worker.INFERENCE)
        cfg = dict(phase="collection")
        for plate, fixed, draft in (("A", False, None), ("C", True, None), ("B", True, None),
                                    ("A", True, "station-example")):
            with self.assertRaises(launch.Blocked):
                launch.launch(cfg, "readback", plate, "hook", draft, fixed_kernels=fixed)

    def test_scope(self):
        for experiment in worker.PILOT:
            self.assertEqual(launch.PHASE[experiment], "collection")
            self.assertNotIn(experiment, worker.INFERENCE)
            self.assertNotIn(experiment, worker.POLICY)
            for plate, fixed in (("C", True), ("A", False)):
                with self.assertRaises(launch.Blocked):
                    launch.launch(dict(phase="collection"), experiment, plate, "hook", fixed_kernels=fixed)
            with self.assertRaises(ValueError):
                pilot.plan("C", experiment)

    def test_groups_and_windows(self):
        groups, seeds = {}, {}
        dev = set(outward.PLACEMENTS.values()) | {(0, 0), (35, 0), (35, -50)}
        manifests = [manifest(p, name) for p in ("A", "B") for name in worker.PILOT]
        for m in manifests:
            for c in m["episodes"]:
                pair = (c["shallow_um"], c["radial_um"])
                self.assertNotIn(pair, dev)
                self.assertEqual(groups.setdefault(pair, c["split"]), c["split"])
                self.assertEqual(seeds.setdefault(c["seed"], pair), pair)
        self.assertEqual(len(groups), 15)
        self.assertEqual(len(seeds), 30)
        self.assertEqual(corpus.WINDOWS, 126)
        for split, size in (("train", 12), ("validation", 4), ("test", 4)):
            self.assertEqual(len(corpus.select(manifests, split)), size)
        with self.assertRaises(ValueError):
            corpus.select(manifests, "recovery")

    def test_exclusions(self):
        sources = [manifest("A", "pilot"), manifest("B", "pilot"), manifest("A", "holdout")]
        for key, value in (("commands_sha256", sources[1]["episodes"][0]["commands_sha256"]),
                           ("split", "train"), ("eligible", True), ("source", "operator")):
            altered = copy.deepcopy(sources)
            altered[-1]["episodes"][0][key] = value
            with self.assertRaises(ValueError):
                corpus.select(altered, "train")
        with self.assertRaises(ValueError):
            corpus.select(sources[:1], "train")
        sources[0]["episodes"][0]["replay"]["hits"] = 1
        with self.assertRaises(ValueError):
            corpus.select(sources, "train")

    def test_failed_holdout_stays_in_evaluation(self):
        sources = [manifest(p, "holdout") for p in ("A", "B")]
        sources[0]["episodes"][0]["replay"].update(success=0, outcome="plate_clearance")
        self.assertEqual(len(corpus.select(sources, "validation")), 3)
        self.assertEqual(len(corpus.evaluation_roster(sources)), 8)
        for k, v in (("preview", 0), ("cameras", collection.CAMERAS[::-1]), ("deterministic_cpu", False)):
            bad = copy.deepcopy(sources)
            bad[0]["protocol"][k] = v
            with self.assertRaises(ValueError):
                corpus.select(bad, "test")

    def test_negative_control(self):
        row = dict(valid="1", faults="0", outcome="held", release_ms="-1", impact_ms="-1")
        missed = pilot.plan("B", "recovery")[1]
        replay = manifest("B", "recovery")["episodes"][1]["replay"]
        self.assertEqual(pilot.classify(missed, row, replay), ("negative_control", False))
        replay.update(outcome="horizon", success=0, deposited=0, released=0)
        self.assertEqual(pilot.classify(missed, row, replay), ("negative_control", True))
        row["impact_ms"] = "4550"
        self.assertEqual(pilot.classify(missed, row, replay), ("negative_control", False))

    def test_teleoperation_alignment(self):
        rows = [{"frame_index": i, "episode_index": 12, "timestamp": i/30,
                 "action": [i/20]*14, "observation.state": [0]*14} for i in range(20)]
        self.assertEqual(teleop.check(rows)["full_windows"], 5)
        for k, v in (("frame_index", 1), ("timestamp", .03), ("episode_index", 10),
                     ("action", [0]*13), ("observation.state", [float("nan")]*14)):
            with self.assertRaises(ValueError):
                teleop.check([dict(rows[0], **{k:v}), *rows[1:]])
