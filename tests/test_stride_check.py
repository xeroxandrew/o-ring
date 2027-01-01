import csv
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from cloud import collection, stride_check
from tests.test_pilot import manifest
from tests.test_ten import inventory


class StrideCheckTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.pins = inventory()
        self.src = self.pins["sources"][0]
        self.session = "art_"+"a"*32
        for entry in self.pins["splits"]["train"]:
            if entry[0] == self.src["session"]:
                entry[0] = self.session
        self.src.update(session=self.session, source_commit="b"*40)
        self.base = self.root/"datasets"/self.session
        self.data = manifest("A", "pilot")
        self.data.update(session=self.session, source_commit=self.src["source_commit"])
        for i, row in enumerate(self.data["episodes"]):
            row["id"] = self.session+"-"+row["mode"]
            self.data["training_ids"][i] = row["id"]
            # Neither train6 nor any validation or test file exists here.
            if i == 5:
                continue
            folder = self.base/row["mode"]/"native"
            folder.mkdir(parents=True)
            digest = hashlib.sha256()
            with (folder/"transitions.csv").open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(["frame"]+[f"command_{j}" for j in range(14)])
                for k in range(collection.STEPS):
                    q = [i+k]*6+[.5]+[i-k]*6+[.25]
                    writer.writerow([k, *q])
                    digest.update(collection.JOINTS.pack(*q))
            row["commands_sha256"] = digest.hexdigest()
        self.src["sha256"] = collection.seal(self.base, self.data)["sha256"]
        self.state = list(range(14))
        self.tape = collection.JOINTS.pack(*self.state)*64

    def run_check(self):
        return stride_check.audit(self.root, self.root, "A", self.pins, self.state, self.tape)

    @patch("cloud.stride_check.subprocess.run")
    def test_freezes_only_training_arm_pairs_before_measured_pose_and_archive(self, run):
        result = dict(changed_knots=0, changed_unique_knots=0, changed_targets=0, max_joint_delta_rad=0)
        run.return_value.stdout = json.dumps(result)
        audit = self.run_check()
        self.assertTrue(audit["matched"])
        request = run.call_args.kwargs["input"]
        pairs = b"".join(collection.JOINTS.pack(*([i+k]*6+[0]+[i-k]*6+[0]))
                         for i in range(5) for k in range(2))
        self.assertEqual(request, pairs+collection.JOINTS.pack(*self.state)+self.tape)
        self.assertEqual(audit["calibration_sha256"], hashlib.sha256(pairs).hexdigest())
        self.state[2] += 1
        run.return_value.stdout = json.dumps(dict(result, changed_knots=3, changed_unique_knots=1,
                                                 changed_targets=1, max_joint_delta_rad=1e-6))
        changed = self.run_check()
        self.assertFalse(changed["matched"])
        self.assertEqual(changed["calibration_sha256"], audit["calibration_sha256"])
        run.return_value.stdout = json.dumps(dict(result, changed_knots=1))
        with self.assertRaises(ValueError):
            self.run_check()

    def test_rejects_wrong_members_and_modified_tape(self):
        with self.assertRaises(ValueError):
            stride_check._training_pairs(None, "C", self.pins)
        with patch.dict(self.src, sha256="changed"):
            with self.assertRaisesRegex(ValueError, "manifest"):
                self.run_check()
        self.pins["splits"]["train"][0][1] = "valid1"
        with self.assertRaisesRegex(ValueError, "split"):
            self.run_check()
        self.pins["splits"]["train"][0][1] = "train1"
        path = self.base/"train5"/"native"/"transitions.csv"
        path.write_text(path.read_text().replace("0,4,4,", "0,9,4,", 1))
        with self.assertRaisesRegex(ValueError, "transitions"):
            self.run_check()
        self.src["sha256"] = collection.seal(self.base, self.data)["sha256"]
        with self.assertRaisesRegex(ValueError, "targets"):
            self.run_check()

    def test_requires_complete_measured_state_and_four_chunks(self):
        for state, tape in ((self.state[:-1], self.tape), ([float("nan")]*14, self.tape),
                            (self.state, self.tape[:-1]), (self.state, self.tape*2)):
            with self.assertRaises(ValueError):
                stride_check.audit(None, None, "A", {}, state, tape)

    @patch("cloud.stride_check.subprocess.run")
    def test_measured_preview_verification_at_every_stop(self, run):
        pairs = stride_check._training_pairs(self.root, "A", self.pins)
        run.return_value.stdout = json.dumps(dict(changed_knots=0, changed_unique_knots=0,
                                                  changed_targets=0, max_joint_delta_rad=0))
        rows = [collection.JOINTS.pack(*([min(i, 13)]*14)) for i in range(28)]
        tape = b"".join(b"".join(rows[i:i+16]) for i in range(0, 16, 4))
        for chunks in range(1, 5):
            applied = tape[:16*chunks*collection.JOINTS.size]
            result = stride_check.verify_measured(self.root, self.root, "A", self.pins, self.state, applied, pairs)
            self.assertEqual(run.call_args.kwargs["input"], pairs+collection.JOINTS.pack(*self.state)+tape)
            self.assertTrue(result["matched"])
            self.assertEqual(result["chunks"], chunks)
            self.assertEqual(result["partial"], chunks < 4)

    @patch("cloud.stride_check.subprocess.run")
    def test_measured_rejects_wrong_preset_and_changed_commands(self, run):
        pairs = stride_check._training_pairs(self.root, "A", self.pins)

        def verify(tape, preset):
            return stride_check.verify_measured(self.root, self.root, "A", self.pins, self.state, tape, preset)

        for tape in (b"", self.tape[:-1], self.tape+collection.JOINTS.pack(*self.state)*16):
            with self.assertRaises(ValueError):
                verify(tape, pairs)
        with self.assertRaises(ValueError):
            verify(self.tape, pairs[:-1])
        run.assert_not_called()
        run.return_value.stdout = json.dumps(dict(changed_knots=0, changed_unique_knots=0,
                                                  changed_targets=0, max_joint_delta_rad=0))
        with self.assertRaisesRegex(ValueError, "different training pairs"):
            verify(self.tape, pairs[:-1]+b"x")
        self.assertTrue(run.call_args.kwargs["input"].startswith(pairs))
        # A changed preview is enough to reject a run, even with identical executed targets.
        run.return_value.stdout = json.dumps(dict(changed_knots=1, changed_unique_knots=1,
                                                  changed_targets=0, max_joint_delta_rad=0))
        for tape in (self.tape, self.tape[:16*collection.JOINTS.size]):
            with self.assertRaisesRegex(ValueError, "native reconstruction"):
                verify(tape, pairs)
