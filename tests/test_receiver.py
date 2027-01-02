import hashlib
import unittest

from cloud import receiver as r


def row(arm=0., picker=0., clip=0.):
    return r.collection.JOINTS.pack(0., arm, *([0.]*4), picker, *([0.]*6), clip)


def approach(arms, clip):
    return row()*2 + row(float(arms), .25, float(clip))*46 + row()*16


def lift(delta):
    motion = [row()]*3 + [row(delta*i) for i in range(1, 4)] + [row(4*delta)]*18
    return b"".join(b"".join(motion[i:i+16]) for i in (0, 4, 8))


def digest(data):
    return hashlib.sha256(data).hexdigest()


class ReceiverTests(unittest.TestCase):
    def setUp(self):
        tape = approach(False, False)+approach(True, True)
        self.src = dict(grid="valid1", recording=r.REFERENCES["A", "valid1"], seed=1007,
                        state=[0]*14, controls=dict(fixed="a", recorded="b"), controller="primed",
                        tape=tape, sha256=digest(tape), lift_sha256=digest(lift(1)), experiment="receiver")

    def test_inputs(self):
        r.check_source("A", self.src)
        for change in (dict(grid="valid2"), dict(recording=r.REFERENCES["B", "valid1"]),
                       dict(seed=2007), dict(sha256="changed"), dict(tape=self.src["tape"][:-1])):
            with self.assertRaises(ValueError):
                r.check_source("A", dict(self.src, **change))
        for p, g in (("B", "valid2"), ("A", "test"), ("C", "valid1")):
            with self.assertRaises(ValueError):
                r.source(p, g, None, None, None)

    def test_pair_must_isolate_the_receiver(self):
        data = self.src["tape"]
        for start, bad in ((r.SEAT+r.WIDTH, row(arm=1)), (len(data)-r.WIDTH, row(picker=1)),
                           (r.SEAT, row(clip=float("nan"))), (r.SEAT, approach(True, False))):
            tape = data[:start]+bad+data[start+len(bad):]
            with self.assertRaisesRegex(ValueError, "picker"):
                r.check_source("A", dict(self.src, tape=tape, sha256=digest(tape)))

    def test_swaps_and_early_stops(self):
        for key, arms, clip in (("fixed", False, False), ("clip", False, True),
                                ("arms", True, False), ("recorded", True, True)):
            tape = approach(arms, clip)
            r._audit(self.src, key, tape+lift(1))
            r._audit(self.src, key, tape[:r.replan.CHUNK])
            for bad in (approach(arms, not clip), approach(not arms, clip), tape[:-r.WIDTH]+row(clip=1),
                        tape[:-1], tape+lift(2)):
                with self.assertRaises(ValueError):
                    r._audit(self.src, key, bad)
        with self.assertRaises(ValueError):
            r._audit(self.src, "clips", self.src["tape"][:r.SEAT])
