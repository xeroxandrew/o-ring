import csv
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from cloud import collection, path_reference, pi05, pilot, policy, validation
from tests.test_ten import inventory


def recording(root, case):
    """Small synthetic CSVs with just the selected validation episode on disk."""
    pins = inventory()
    src, = [s for s in pins["sources"] if s["plate"] == "B" and s["experiment"] == "holdout"]
    session = "art_"+"b"*32
    for entries in pins["splits"].values():
        for entry in entries:
            if entry[0] == src["session"]:
                entry[0] = session
    src.update(session=session, source_commit="a"*40)
    mode = case["mode"]
    base = root/"datasets"/session
    native, replay = base/mode/"native", base/mode/"replay"
    native.mkdir(parents=True)
    replay.mkdir()
    scene = {k: case[k] for k in ("seed", "shallow_um", "radial_um")}
    (native/"scene.json").write_text(json.dumps(scene))
    (native/"validation.csv").write_text(
        "case,plate,tool,experiment,nodes,dt_s,landing_dt_s,valid,faults,outcome\n"
        f"{mode},B,hook,deposit,96,.000025,.00000625,1,0,deposited\n")
    with (native/"transitions.csv").open("w", newline="") as f, (replay/"states.csv").open("w", newline="") as g:
        capture, trace = csv.writer(f), csv.writer(g)
        capture.writerow([f"{key}_{j}" for key in ("state", "command") for j in range(14)])
        for i in range(141):
            capture.writerow([i]*28)
            trace.writerow([i, i/30, (i+1)/30, 0, 0]+[i]*42+[i+1]*14)
    item = dict.fromkeys(policy.FIELDS, 0)
    item.update(task="replay", frames=141, steps=831995, dt_s=6.25e-6, elapsed_s=4.7, outcome="success",
                engaged=1, lifted=1, retained=1, captured=1, cleared=1, arrived=1, released=1,
                deposited=1, success=1, gap_m=.00001)
    (replay/"result.csv").write_text(",".join(str(item[k]) for k in policy.FIELDS))
    (replay/"pair.txt").write_text("none")
    (replay/"camera_gap.txt").write_text(".02")
    tape = b"".join(collection.JOINTS.pack(*[i]*14) for i in range(141))
    rec = dict(case, id=session+"-"+mode, eligible=False, correct=True, disposition="executable",
               outcome="deposited", scene=scene, commands_sha256=hashlib.sha256(tape).hexdigest(),
               replay=collection.check_replay(replay, collection._read(native/"transitions.csv")))
    protocol = dict(fixed_kernels=True, xla_flags=pi05.FIXED_KERNELS, tracker="primed", preview=3, fps=30,
                    chunk=16, nodes=96, replay_dt_s=6.25e-6, first_ratio=16,
                    prompt=policy.PROMPTS["ring"], cameras=collection.CAMERAS)
    data = dict(version=2, plate="B", session=session, experiment="holdout", training_ids=[], training_enabled=False,
                source_commit=src["source_commit"], episodes=[rec], protocol=protocol)
    src["sha256"] = collection.seal(base, data)["sha256"]
    return pins, src, base, data


class PathReferenceTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.case = validation.cases("B")[2][0]
        self.pins, self.src, self.base, self.data = recording(self.root, self.case)

    def read(self):
        return path_reference.reference(self.root, "B", self.pins, self.case)

    def test_live_window_and_final_padding(self):
        client, raw, rec = self.read()
        self.assertEqual(rec, self.data["episodes"][0])
        with self.assertRaises(ValueError):
            client.reset(2007)

        def asarray(chunk, dtype):
            self.assertEqual(dtype, "<f4")
            return chunk

        with patch.dict("sys.modules", {"numpy": SimpleNamespace(asarray=asarray)}), \
                patch.object(pi05, "_digest", return_value="first") as digest:
            for start in range(0, 141, 4):
                chunk = client.infer(["a", "b", "c"], [start]*14, policy.PROMPTS["ring"])
                self.assertEqual(chunk, [[min(i, 140)]*14 for i in range(start, start+16)])
            self.assertEqual(client.observation, "first")
            digest.assert_called_once()
            with self.assertRaises(ValueError):
                client.infer(None, [140]*14, policy.PROMPTS["ring"])
            validation._check_trace([list(map(float, r)) for r in raw], client.commands, rec["replay"], client.trace)
            client.reset(self.case["seed"])
            self.assertFalse(client.commands or client.trace)
            with self.assertRaises(ValueError):
                client.infer(None, [1]*14, policy.PROMPTS["ring"])

    def test_scope_before_file_access(self):
        for bad in (pilot.plan("B", "holdout")[2], dict(self.case, seed=1008), dict(self.case, mode="train1")):
            with self.assertRaises(ValueError):
                path_reference.reference(None, "B", self.pins, bad)

    def test_changed_file_or_manifest(self):
        path = self.base/"valid2"/"replay"/"states.csv"
        path.write_text("changed")
        with self.assertRaisesRegex(ValueError, "member"):
            self.read()
        self.src["sha256"] = "changed"
        with self.assertRaisesRegex(ValueError, "manifest"):
            self.read()

    def test_reject_unproven_deposit_or_changed_protocol(self):
        rec = self.data["episodes"][0]
        for obj, key, value in ((self.data["protocol"], "tracker", "hold"), (rec, "eligible", True),
                                (rec, "correct", False), (rec, "commands_sha256", "changed"),
                                (rec["scene"], "seed", 2007), (rec["replay"], "hits", 1)):
            with self.subTest(key=key), patch.dict(obj, {key: value}):
                self.src["sha256"] = collection.seal(self.base, self.data)["sha256"]
                with self.assertRaises(ValueError):
                    self.read()
