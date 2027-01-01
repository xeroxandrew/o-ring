import unittest
from unittest.mock import Mock, patch

from cloud import replan as r


def knot(x, clip=.5):
    return r.collection.JOINTS.pack(x, 0, 0, 0, 0, 0, clip, -x, 0, 0, 0, 0, 0, 1-clip)


class ReplanTests(unittest.TestCase):
    def test_retention_grid_reuses_eight_seats_per_start(self):
        for start in ("A1", "A2", "B1"):
            seen = []
            for group in ("core", "mix"):
                plan = r._plan(start[0], "retention", group+start[-1])
                self.assertEqual(len(plan), 4)
                for mode, label, variant in plan:
                    self.assertEqual((mode, label), ("valid"+start[-1], group))
                    seen.append(variant)
            self.assertEqual(len(set(seen)), 8)
        for plate, grid in (("A", None), ("B", "mix2"), ("B", "core2"), ("AB", "all"), ("C", "core1")):
            with self.assertRaises(ValueError):
                r._plan(plate, "retention", grid)

    @patch.object(r.bounded.contact, "_report")
    def test_lift_requires_matching_seated_controls(self, report):
        def recording(grid, variants):
            protocol = dict(nodes=96, window=4, chunk=16, horizon=16, after_first=16, progressive=True,
                            grid=grid, split=r.adapt.digest({}), live=False, model_input=False)
            results = [dict(plate="A", mode="valid1", seed=1007, nodes=96, requests=0, steps=1365328,
                            outcome="prefix", variant=v, terminal={}, overlap_m=0, stride_check={"matched": True},
                            dt_s=6.25e-6/16, states=[[0]*61]*16, applied=(bytes([i])*r.CHUNK+bytes(3*r.CHUNK)).hex(),
                            **dict.fromkeys(r.LOADS, .1)) for i, v in enumerate(variants)]
            return dict(plate="AB" if grid == "measured" else "A", protocol=protocol, experiment="cross", results=results)
        fixed, repeat = (recording(key, r.SWAPS) for key in ("fixed1", "repeat1"))
        measured = recording("measured", ["measured"])
        archive = dict(zip((*r.SEATS["A1"], r.MEASURED), [fixed, repeat, measured], strict=True))
        report.side_effect = lambda key, *_: archive[key]
        core = r.retention_source("A", "core1", {}, None, None)
        self.assertEqual(core["starts"]["recorded"]["prefix"][0], 3)
        mixed = r.retention_source("A", "mix1", {}, None, None)
        self.assertEqual([v["prefix"][0] for v in mixed["starts"].values()], [1, 2, 1, 2])
        for row, key, value in ((repeat["results"][3], "overlap_m", 1e-6),
                                (fixed["results"][0], "both_final_s", 0),
                                (measured["results"][0]["stride_check"], "matched", False),
                                (fixed["protocol"], "split", "wrong")):
            with patch.dict(row, {key: value}), self.assertRaises(ValueError):
                r.retention_source("A", "core1", {}, None, None)
        pin = core["starts"]["recorded"]
        for changed in (dict(seed=2007), dict(prefix=pin["prefix"][:-1]),
                        dict(prefix=bytes(3*r.CHUNK)+knot(1)*16)):
            with patch.dict(pin, changed), self.assertRaises(ValueError):
                r.check_retention("A", core)

    def test_lift_preserves_all_previews_and_only_moves_picker(self):
        prefix = bytes(4*r.CHUNK)
        item = dict(states=[[0]*61]*28)
        pin = dict(prefix=prefix, expected=r.adapt.digest(item["states"][:16]))
        def row(i):
            return r.collection.JOINTS.pack(0, min(4, max(0, i-18))*.001, *([0]*12))
        suffix = b"".join(row(i+j) for i in (16, 20, 24) for j in range(16))
        tape = prefix+suffix
        for n in (5, 6, 7):
            r._verify_lift(item, pin, tape[:n*r.CHUNK])
            self.assertEqual(item["requests"], 0)
        self.assertEqual(len(r.handoff._commands(tape, 7, frames=28)), 28)
        with self.assertRaises(ValueError):
            r.handoff._commands(tape, 7)
        with self.assertRaises(ValueError):
            r._verify_lift(dict(item, states=[[1]]*28), pin, tape)
        for i in (len(prefix)-1, len(prefix)+r.WIDTH, len(prefix)+3*r.WIDTH+24,
                  len(prefix)+3*r.WIDTH+28, len(prefix)+3*r.WIDTH+52, 5*r.CHUNK+4, len(tape)-r.WIDTH+4):
            changed = bytearray(tape)
            changed[i] ^= 1
            with self.assertRaises(ValueError):
                r._verify_lift(item, pin, bytes(changed))

    def test_measured_plan_never_loads_archived_commands(self):
        lookup = Mock(side_effect=AssertionError)
        source = r.cross_source("AB", "measured", {}, lookup, None)
        self.assertEqual(source, dict(experiment="cross", controller="primed", grid="measured", pins={}))
        self.assertEqual(r._plan("AB", "cross", "measured"), [
            ("valid1", "A", "measured"), ("valid2", "A", "measured"), ("valid1", "B", "measured")])
        for plate in ("A", "B", "C"):
            with self.assertRaises(ValueError):
                r.check_cross(plate, source)
        for key in ("starts", "prefix", "recordings"):
            with self.assertRaises(ValueError):
                r.check_cross("AB", dict(source, **{key: {}}))
        lookup.assert_not_called()

    def test_cross_uses_only_the_three_matched_starts(self):
        for plate, number in (("A", "1"), ("A", "2"), ("B", "1")):
            for baseline in ("fixed", "repeat"):
                self.assertEqual(r._plan(plate, "cross", baseline+number),
                                 [("valid"+number, baseline, v) for v in ("base", "arms", "clips", "both")])
        for plate, grid in (("B", "repeat2"), ("A", "fixed"), ("A", "holdout1"), ("C", "fixed1"), ("B", None)):
            with self.assertRaises(ValueError):
                r._plan(plate, "cross", grid)

    def test_cross_checks_all_preview_channels_and_original_controls(self):
        base = b"".join(knot(i, .25) for i in range(64))
        both = b"".join(knot(-i, .75) for i in range(64))
        arms = b"".join(knot(-i, .25) for i in range(64))
        clips = b"".join(knot(i, .75) for i in range(64))
        item = dict(outcome="prefix", states=[[0]*19], steps=1365328, terminal={}, overlap_m=0,
                    **dict.fromkeys(r.LOADS, .15))
        pin = dict(prefix=base+both, label="fixed", state=[0]*14,
                   controls=dict.fromkeys(("base", "both"), r._control_digest(item)))
        for variant, tape in zip(r.SWAPS, (base, arms, clips, both), strict=True):
            run = dict(item, variant=variant)
            r._verify_cross(run, pin, tape)
            self.assertEqual((run["requests"], run["baseline"], run["applied"]), (0, "fixed", tape.hex()))
            for j in range(14):
                # Include the unused tail of the last preview.
                bad = bytearray(tape)
                bad[-r.WIDTH+j*4] ^= 1
                with self.assertRaisesRegex(ValueError, "command"):
                    r._verify_cross(run, pin, bad)
            with self.assertRaises(ValueError):
                r._verify_cross(dict(run, states=[[1]*19]), pin, tape)
            if variant in pin["controls"]:
                with self.assertRaisesRegex(ValueError, "reproduce"):
                    r._verify_cross(dict(run, both_final_s=.14), pin, tape)
            else:
                r._verify_cross(dict(run, outcome="plate_clearance"), pin, tape[:r.CHUNK])

    def test_speed_jobs_keep_one_complete_start(self):
        for plate, mode in (("A", "valid1"), ("A", "valid2"), ("B", "valid1")):
            self.assertEqual(r._plan(plate, "speed", mode),
                             [(mode, "fixed-speed", v) for v in ("slow", "fixed", "fast", "dense")])
        for plate, mode in (("B", "valid2"), ("C", "valid1"), ("A", "test1"), ("A", None)):
            with self.assertRaises(ValueError):
                r._plan(plate, "speed", mode)

    def test_only_scripted_arm_pair_reaches_fixed_controller(self):
        rows = [knot(0), knot(1), knot(20)]
        script = Mock(targets=[r.collection.JOINTS.unpack(q) for q in rows], states=[[0]*14])
        rec = dict(scene={}, commands_sha256="verified")
        with patch.object(r.path_reference, "reference", return_value=(script, [], rec)):
            pin = r._script_pair(None, "A", {}, dict(seed=1007))
        a, b = r.collection.JOINTS.iter_unpack(pin["prefix"])
        self.assertEqual((a[0], b[0], b[7]), (0, 1, -1))
        self.assertEqual((a[6], a[13], b[6], b[13]), (0, 0, 0, 0))
        item = dict(variant="fixed", states=[[0]*19])
        tape = b"".join(knot(i) for start in (0, 4) for i in range(start, start+16))
        r._verify_fixed(item, pin, tape, {})
        self.assertEqual(item["requests"], 0)
        self.assertNotIn("raw", item)
        for data in (knot(3)+tape[r.WIDTH:], tape[:r.CHUNK]+knot(5)+tape[r.CHUNK+r.WIDTH:]):
            with self.assertRaises(ValueError):
                r._verify_fixed(item, pin, data, {})

    @patch("cloud.replan.subprocess.run")
    def test_fixed_runner_has_no_inference_bridge(self, run):
        path = Mock()
        path.__truediv__ = Mock(return_value=Mock())
        path.__truediv__.return_value.read_bytes.return_value = knot(0)*64
        run.return_value.stdout = b""
        tape, chunks = r._fixed_run(["native"], path)
        self.assertEqual(run.call_args.kwargs["stdin"], r.subprocess.DEVNULL)
        self.assertEqual((len(tape), len(chunks)), (4*r.CHUNK, 4))
        run.return_value.stdout = b"unexpected request"
        with self.assertRaises(ValueError):
            r._fixed_run(["native"], path)

    def test_speed_refinement_requires_same_commands(self):
        a = dict(mode="valid1", variant="fixed", applied="ffeedd")
        b = dict(a, variant="dense")
        r._verify_mesh([a, b])
        r._verify_mesh([a, dict(b, applied="ffee")])
        for changed in ("", "ffaa"):
            with self.assertRaises(ValueError):
                r._verify_mesh([a, dict(b, applied=changed)])

    def test_single_placement_factorial_and_live_controls(self):
        for plate, count in (("A", 2), ("B", 1)):
            for j in range(1, count+1):
                cases = r._plan(plate, "replan", "isolate"+str(j))
                self.assertEqual([v for _, _, v in cases], list(r.ISOLATE))
                self.assertTrue(all(m == "valid"+str(j) for m, _, _ in cases))
            self.assertEqual(len(r._plan(plate, "replan", "compare")), 2*count)
            for v in ("tube", "axis"):
                self.assertEqual([c[2] for c in r._plan(plate, "steer", v)], ["script", v]*count)
        for args in (("B", "replan", "isolate2"), ("C", "replan", "compare"), ("AB", "steer", "tube"),
                     ("A", "steer", "raw"), ("A", "steer", "isolate1"), ("A", "replan", "axis")):
            with self.assertRaises(ValueError):
                r._plan(*args)

    def test_same_initial_tangent_then_four_distinct_replan_interventions(self):
        initial = knot(0)+knot(1)
        raw = knot(50, .25)*16
        prev = knot(0, .25)+b"".join(knot(i*1.5-.5, .25) for i in range(1, 16))
        for v in r.ISOLATE:
            r._audit(v, 0, raw, prev, initial, None)
        # Reverse direction at replan. Carry preserves 5.5 and 7, otherwise start from 4.
        raw = knot(-100)*16
        pair = knot(5.5)+knot(7)
        options = dict(raw=raw, carry=pair+raw[2*r.WIDTH:],
                       fresh=b"".join(knot(4.5+i*.5) for i in range(16)),
                       tangent=pair+b"".join(knot(7.5+i*.5) for i in range(14)))
        for v in r.ISOLATE:
            for name, tape in options.items():
                if v == name:
                    r._audit(v, 4, raw, tape, initial, prev)
                else:
                    with self.assertRaises(ValueError):
                        r._audit(v, 4, raw, tape, initial, prev)

    def test_drift_and_axis_limits_keep_fresh_clips(self):
        initial = knot(0)+knot(1)
        raw = knot(100, .25)*16
        for v, offset in (("axis", lambda i: 1+1.1*(i-1)), ("tube", lambda i: i+.125)):
            tape = knot(0, .25)+knot(1, .25)+b"".join(knot(offset(i), .25) for i in range(2, 16))
            r._audit(v, 0, raw, tape, initial, None)
            for bad in (tape[:-1], tape[:-r.WIDTH]+knot(offset(15)), tape[:-r.WIDTH]+knot(20, .25)):
                with self.assertRaises(ValueError):
                    r._audit(v, 0, raw, bad, initial, None)
            r._audit(v, 0, raw, knot(0, .25)*16, knot(0)*2, None)

    def test_right_clip_controls_only_use_the_available_fourth_call(self):
        self.assertFalse(r.valid_grid("A", "replan", "clip"))
        self.assertEqual([c[2] for c in r._plan("B", "replan", "clip")], list(r.CLIP))
        pair = knot(0)*2
        prev = knot(0, .25)*16
        raw = knot(0, 0.)*16
        for v in r.CLIP:
            targets = bytearray(raw)
            for j in range(16):
                value = .75 if j < 2 and v in ("edge", "joint") else 1.
                if v in ("cap", "joint"):
                    value = min(value, 280/380)
                r.struct.pack_into("<f", targets, j*r.WIDTH+52, value)
            r._audit(v, 12, raw, targets, pair, prev)
            r.struct.pack_into("<f", targets, 24, .6)
            with self.assertRaises(ValueError):
                r._audit(v, 12, raw, targets, pair, prev)

    def test_seated_clip_cannot_reopen_at_a_replan(self):
        start, stride = (0.,)*14, [1, 0, 0, 0, 0, 0]
        previous = knot(0)*3+knot(17.73, .7)+knot(0)*12
        def check(first):
            rows = list(r.collection.JOINTS.iter_unpack(knot(17.73, first)+knot(17.73, 0.)))
            raw = list(r.collection.JOINTS.iter_unpack(knot(99, 1.)*2))
            for i in range(2):
                r._check_seat("seat", previous, rows, raw, i, 0, start, stride)
        check(.35)
        with self.assertRaises(ValueError):
            check(.7)

    def test_saved_replies_do_not_advance_to_an_unrecorded_seed(self):
        client = r._Recorded(dict(seed=1007))
        with self.assertRaises(ValueError):
            client.reset(2008)

    def test_refinement_uses_only_complete_recordings(self):
        for p, count in (("A", 2), ("B", 1)):
            self.assertEqual([c[2] for c in r._plan(p, "replan", "refine")], ["mesh", "repeat"]*count)
            self.assertFalse(r.valid_grid(p, "steer", "refine"))
        for variant in ("mesh", "repeat"):
            start = knot(0)*2
            raw = knot(0)*16
            pin = dict(state=[], saved=[raw.hex()]*4, applied=(raw*4).hex(), prefix=start)
            item = dict(variant=variant, live=False, states=[[]])
            client = type("Trace", (), dict(trace=[0, 4, 8, 12]))()
            r._verify(item, client, raw*4, pin)
            with self.assertRaises(ValueError):
                r._verify(item, client, raw*4, dict(pin, applied=(knot(1)*64).hex()))
            if variant == "repeat":
                with self.assertRaises(ValueError):
                    r._verify(item, client, raw*4, dict(pin, saved=[raw.hex()]*3+[(knot(1)*16).hex()]))
