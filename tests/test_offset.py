import copy
import unittest
from unittest.mock import Mock, patch

from cloud import offset as o


def row(arm=0, clip=0):
    return [arm]*6+[clip]+[arm]*6+[clip]


def controls():
    states = [[0]*5+row()+row()+[0]*28 for _ in range(28)]
    table = []
    for dx in o.OFFSETS:
        for v in ("fixed", "live"):
            table.append(dict(offset_um=dx, variant=v, scene={"seed": 1007}, reset_rgb=str(dx),
                              applied=bytes(7*o.CHUNK).hex(), states=copy.deepcopy(states), frames=28, calls=[],
                              outcome="prefix", terminal={}, lift=dict(passed=1), steps=2389328,
                              overlap_m=0, **dict.fromkeys(o.replan.LOADS, .5)))
    return table


class OffsetTests(unittest.TestCase):
    def test_only_the_original_three_calibrated_starts(self):
        self.assertEqual(set(o.REFERENCES), {("A", "valid1"), ("A", "valid2"), ("B", "valid1")})
        for p, mode in (("B", "valid2"), ("A", "test1"), ("C", "valid1"), ("AB", "all")):
            self.assertFalse(o.valid_grid(p, mode))
            with self.assertRaises(ValueError):
                o.source(p, mode, {}, None, None)

    @patch.object(o.bounded.contact, "_report")
    def test_nominal_pair_only_and_unchanged_adapter(self, fetch):
        fixed, live = controls()[2:4]
        p = dict(split=o.adapt.digest({}), progressive=True, nodes=96, after_first=16, chunk=16, window=4)
        for r, v in ((fixed, "midpoint"), (live, "recorded")):
            r.update(mode="valid1", seed=1007, variant=v)
        prior = dict(plate="A", experiment="retention", protocol=dict(p, grid="core1", horizon=28, live=False),
                     results=[fixed, live])
        original = dict(live, variant="seat", label="continued", states=live["states"][:16],
                        applied=live["applied"][:8*o.CHUNK], calls=[dict(noise=str(i)) for i in range(4)])
        seat = dict(plate="A", experiment="steer", results=[original],
                    protocol=dict(p, grid="seat", live=True, weights=o.pi05.REVISION,
                                  openpi=o.pi05.OPENPI, adapters=["one", "continued"]))
        fetch.side_effect = [prior, seat]*2
        src = o.source("A", "valid1", {}, None, None)
        self.assertEqual(src["prefix"], bytes(2*o.WIDTH))
        self.assertFalse({"states", "raw", "applied"} & src.keys())
        src.update(parent=dict(adapter="one"), summary=dict(adapter="continued"))
        o.check_source("A", src)
        for change in (dict(seed=2007), dict(grid="valid2"), dict(label="one"), dict(adapters=["one"]*2),
                       dict(prefix=bytes(3*o.WIDTH)), dict(prefix=o.collection.JOINTS.pack(*row(0, 1))*2)):
            with self.assertRaises(ValueError):
                o.check_source("A", dict(src, **change))
        fixed["applied"] = o.collection.JOINTS.pack(*row(1)).hex()+fixed["applied"][2*o.WIDTH:]
        with self.assertRaisesRegex(ValueError, "arm starts"):
            o.source("A", "valid1", {}, None, None)

    def test_matched_resets_and_constant_fixed_previews(self):
        results = controls()
        src = dict(controls={v["variant"]: o._reference(v) for v in results}, calls=o.adapt.digest([]), state=row())
        o._compare(results, src)
        self.assertTrue(results[3]["matched_calls"])
        self.assertTrue(results[2]["matched_reference"])
        # A guard in a later pair still permits a common-prefix comparison.
        results[4].update(frames=2, applied=bytes(o.CHUNK).hex())
        o._compare(results, src)
        self.assertEqual(results[5]["from_fixed"]["common"], 2)
        for index, field, value in ((5, "reset_rgb", "other"), (1, "scene", {}), (5, "states", [[1]*61]),
                                    (0, "applied", "01"+results[0]["applied"][2:]),
                                    (5, "applied", "01"+results[5]["applied"][2:])):
            with patch.dict(results[index], {field: value}), self.assertRaises(ValueError):
                o._compare(results, src)

    def test_adjustment_checks_all_starts_before_feedback(self):
        results = controls()
        checks = []
        for dx, fixed, live in zip(o.OFFSETS, results[::2], results[1::2]):
            live["calls"] = [{"offset": dx}, {"feedback": "different"}]
            live["requests"] = 2
            checks.append(dict(fixed=o._reference(fixed), first=o.adapt.digest({"offset": dx}), reset=str(dx)))
        src = dict(state=row(), checks=checks)
        o._compare(results, src)
        self.assertTrue(all(r["matched_reference"] for r in results[::2]))
        self.assertTrue(all(r["matched_reset"] and r["matched_first"] for r in results[1::2]))
        results[0]["steps"] -= 1
        results[3]["calls"][0] = {}
        results[4]["reset_rgb"] = results[5]["reset_rgb"] = "different"
        o._compare(results, src)
        self.assertFalse(results[0]["matched_reference"])
        self.assertFalse(results[3]["matched_first"])
        self.assertFalse(results[5]["matched_reset"])
        buf = bytearray.fromhex(results[5]["applied"])
        o.collection.JOINTS.pack_into(buf, 31*o.WIDTH, *row(0, 1))
        results[5]["applied"] = buf.hex()
        with self.assertRaisesRegex(ValueError, "Picker schedule"):
            o._compare(results, src)

    def test_count_only_executed_arm_and_clip_rows(self):
        a, b = controls()[:2]
        buf = bytearray.fromhex(b["applied"])
        for i in (3, 4, 16, 48):
            o.collection.JOINTS.pack_into(buf, i*o.WIDTH, *row(i == 3, i != 3))
        b["applied"] = buf.hex()
        self.assertEqual(o._deltas(a, b), dict(common=16, arms=[3], clips=[4, 12]))
        self.assertEqual(o._deltas(a, dict(b, frames=4)), dict(common=4, arms=[3], clips=[]))

    def test_live_arms_pin_the_picker_correction_and_check_unused_previews(self):
        results = controls()
        for dx, fixed, live in zip(o.OFFSETS, results[::2], results[1::2]):
            for item in (fixed, live):
                item.update(seed=1007, matched_reference=True)
            live.update(matched_first=True, matched_reset=True, requests=4,
                        calls=[dict(noise=i, dx=dx) for i in range(4)])
        src = dict(experiment="livearms", state=row(), seed=1007, grid="valid1", pins={}, adapters=[],
                   recording=o.REFERENCES["A", "valid1"], noise=list(range(4)), prefix=bytes(2*o.WIDTH))
        protocol = dict(grid="valid1", recording=src["recording"], adapters=[], split=o.adapt.digest({}),
                        compiler_flag=o.pi05.FIXED_KERNELS, opening_sha256=o.hashlib.sha256(src["prefix"]).hexdigest(),
                        offsets_um=list(o.OFFSETS), progressive=True, nodes=96, after_first=16, fixed_strides=1.775,
                        picker_schedule="fixed", baseline=o.BASELINES["A", "valid1"])
        doc = dict(plate="A", experiment="adjust", replay_identical=True, protocol=protocol, results=results)
        src["checks"] = o._checks(doc, "A", src)
        for obj, change in ((doc, dict(experiment="offset")), (protocol, dict(picker_schedule="live")),
                            (results[3], dict(matched_first=False)), (results[4], dict(matched_reference=False))):
            with patch.dict(obj, change), self.assertRaises(ValueError):
                o._checks(doc, "A", src)
        # Keep live arm commands free to differ, including in the last unused preview.
        data = bytearray.fromhex(results[1]["applied"])
        last = 4*o.CHUNK-o.WIDTH
        o.collection.JOINTS.pack_into(data, last, *row(arm=.5))
        results[1]["applied"] = data.hex()
        o._compare(results, src)
        for k, message in ((last+24, "Picker"), (last+52, "Receiver"), (4*o.CHUNK+4, "lift")):
            bad = bytearray(data)
            bad[k] ^= 1
            with patch.dict(results[1], applied=bad.hex()), self.assertRaisesRegex(ValueError, message):
                o._compare(results, src)

    def test_both_clips_follow_the_absolute_clock_across_replans(self):
        pack = o.collection.JOINTS.pack
        steps = [0, 95.04]+[270]*10+[135]+[0]*15
        previous = None
        for frame in (0, 4, 8, 12):
            raw = pack(*row(clip=.1))*16
            tape = b"".join(pack(*row(clip=q/380)) for q in steps[frame:frame+16])
            def audit(applied):
                o.replan._audit("seat", frame, raw, applied, bytes(2*o.WIDTH), previous,
                                fixed_picker=True, fixed_receiver=True)
            audit(tape)
            for joint in (6, 13):
                bad = bytearray(tape)
                bad[15*o.WIDTH+4*joint] ^= 1
                with self.assertRaisesRegex(ValueError, "aperture"):
                    audit(bad)
            previous = tape

    @patch.object(o.replan, "_audit")
    @patch.object(o.handoff, "_chunk_hash", return_value="ok")
    def test_four_live_updates_then_scripted_lift(self, _, audit):
        item = controls()[1]
        src = dict(noise=list(range(4)), prefix=bytes(2*o.WIDTH))
        client = Mock(images=[item["reset_rgb"]]*4, states=[row()]*4, replies=[bytes(o.CHUNK)]*4,
                      trace=[dict(targets="ok", noise=i) for i in range(4)])
        tape = bytes.fromhex(item["applied"])
        o._check_live(item, src, client, tape, [1]*4)
        self.assertEqual((item["requests"], item["replan_count"]), (4, 3))
        self.assertEqual([call.args[1] for call in audit.call_args_list], [0, 4, 8, 12])
        with self.assertRaises(ValueError):
            o._check_live(item, src, client, tape, [1]*7)
        client.trace[2]["noise"] = -1
        with self.assertRaises(ValueError):
            o._check_live(item, src, client, tape, [1]*4)
