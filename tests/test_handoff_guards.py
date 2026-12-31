import csv
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cloud import handoff_guards as guards, launch


class SettlementTests(unittest.TestCase):
    def test_only_unused_completed_reservations_can_be_released_once(self):
        reserve = dict(event="reserve", phase="past", amount=10, artifact_id="a", workspace_metered=1)
        done = dict(event="complete", artifact_id="a")
        release = dict(event="settle", phase="past", completed=["a"], approved=True, release=7, workspace_metered=4)
        history = [reserve, done, release]
        self.assertEqual(launch.outstanding(history, "new"), 3)
        with self.assertRaises(launch.Blocked):
            launch.outstanding(history, "past")
        for invalid in ([reserve, release], [reserve, dict(done, event="failed"), release],
                        history+[release], history+[reserve],
                        [reserve, done, dict(release, approved=False)],
                        [reserve, done, dict(release, completed=["b"])],
                        [reserve, done, dict(release, release=8)],
                        [reserve, done, dict(release, workspace_metered=0)]):
            with self.assertRaises(launch.Blocked):
                launch.outstanding(invalid, "new")


class GuardTests(unittest.TestCase):
    def test_refinements_apply_one_rule_to_the_original_24_grids(self):
        trials = guards.GRIDS["refine"]+guards.GRIDS["mesh"]
        self.assertEqual(len(trials), 24)
        self.assertEqual(set(trials), {(case, level, "tangent")
                                       for case in guards.contact.CASES for level in guards.LEVELS})

    def test_projection_audit_checks_direction_both_clips_and_each_arm(self):
        def knot(x, y):
            return guards.collection.JOINTS.pack(x, 0, 0, 0, 0, 0, .2, y, 0, 0, 0, 0, 0, .5)
        prefix = knot(0, 0)+knot(1, -2)
        script = prefix+knot(0, 0)*14
        handoff = prefix+knot(100, -100)*14
        for variant, step in (("stride", 1), ("tangent", 1.5)):
            tape = prefix+b"".join(knot(1+i*step, -2-2*i*step) for i in range(1, 15))
            guards._check_targets(variant, tape, None, handoff)
            with self.assertRaises(ValueError):
                guards._check_targets(variant, tape, script, handoff)
            for index in (0, 14, 28, 34, 35, 41, 223):
                broken = bytearray(tape)
                broken[index*4+3] ^= 128
                if not index:
                    broken[3] = 63
                with self.assertRaises(ValueError):
                    guards._check_targets(variant, broken, None, handoff)

    def test_left_arm_controls_leave_clips_and_right_motion_intact(self):
        pack = guards.collection.JOINTS.pack
        prefix = pack(*([0.0]*14))+pack(*([1.0]*14))
        script = prefix+pack(*([2.0]*14))*14
        handoff = prefix+pack(*([17.0]*14))*14
        for name, value in (("left", 2), ("half", 9), ("quarter", 5), ("eighth", 3), ("sixteenth", 2)):
            target = prefix+pack(*([value]*6+[17]*8))*14
            guards._check_targets(name, target, script, handoff)
            for index in (0, 14, 28, 34, 35, 41, 223):
                broken = bytearray(target)
                broken[index*4] ^= 1
                with self.assertRaises(ValueError):
                    guards._check_targets(name, broken, script, handoff)

    def test_both_arms_and_grippers_are_selected_before_preview(self):
        script = bytes(16*14*4)
        handoff = bytearray([1]*len(script))
        for i in (0, 1):
            for j in (0, 7):
                start = (14*i+j)*4
                handoff[start:start+24] = bytes(24)
        arms = bytearray(script)
        for i in range(16):
            for j in (6, 13):
                start = (14*i+j)*4
                arms[start:start+4] = bytes([1]*4)
        clips = bytes(x-y for x, y in zip(handoff, arms))
        for name, chunk in (("arms", arms), ("clips", clips), ("handoff", handoff), ("script", script)):
            guards._check_targets(name, chunk, script, handoff)
            with self.assertRaises(ValueError):
                guards._check_targets(name, chunk[:-1]+bytes([2]), script, handoff)
        handoff[0] = 1
        with self.assertRaises(ValueError):
            guards._check_targets("script", script, script, handoff)

    def test_matching_uses_the_exact_solve_and_stops_at_the_first_guard(self):
        dt = guards.contact.BASE/16
        row = dict(tip_m=2e-6, shaft_m=1e-6, allowance_m=0, margin_m=1e-6, peak_bend_m=0, tip_n=0, heel_n=0)
        last = dict(left_tip_n=0, left_heel_n=0, left_margin_m=1e-6)
        item = dict(factor=16, dt_s=dt, steps=4, elapsed_s=4*dt, measurements=dict(last=last))
        with TemporaryDirectory() as folder:
            path = Path(folder)/"guards.csv"
            with path.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=["step", "t_s", "end_s", *row])
                writer.writeheader()
                for i in (1, 3, 4):
                    writer.writerow(dict(row, step=i, t_s=dt*(i-1), end_s=dt*i))
            guards._samples(item, path, 3)
            self.assertEqual(item["matched"]["step"], 3)
            guards._samples(item, path, 5)
            self.assertIsNone(item["matched"])
            with self.assertRaises(ValueError):
                guards._samples(item, path, 2)
            last["left_heel_n"] = 1
            with self.assertRaises(ValueError):
                guards._samples(item, path, 3)
