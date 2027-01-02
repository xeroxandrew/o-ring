import hashlib
import unittest

from cloud import isolate, policy


def tape(rows):
    return b"".join(isolate.collection.JOINTS.pack(*q) for q in rows)


class Isolation(unittest.TestCase):
    def setUp(self):
        self.fixed, self.recorded = [], []
        for c in (0, 1):
            for t in range(16):
                k = 4*c+t
                f = [float(k)]*14
                a = [float(k if k <= 1 else 2*k)]*14
                f[6], f[13] = 0.25, 0.5
                a[6], a[13] = 0.125*(c+1), 0.75
                self.fixed.append(f)
                self.recorded.append(a)
        self.original = tape(self.fixed+self.recorded)

    def test_selectors_and_opening(self):
        for p, g in [("B", "core16"), ("B", "speed32")]:
            src = dict(grid=g, tape=self.original, experiment="isolate", controller="primed",
                       sha256=hashlib.sha256(self.original).hexdigest(), state=[0]*14,
                       controls={"fixed": "", "live": ""}, recording=isolate.RECORDING)
            isolate.check_source(p, src)
            self.assertRaises(ValueError, isolate.check_source, "A", src)
            self.assertRaises(ValueError, isolate.check_source, p, dict(src, grid="core8"))
            self.assertRaises(ValueError, isolate.check_source, p, dict(src, tape=self.original[:-1]))
        self.recorded[17][7] += 1
        broken = tape(self.fixed+self.recorded)
        self.assertRaises(ValueError, isolate.check_source, p,
                          dict(src, tape=broken, sha256=hashlib.sha256(broken).hexdigest()))

    def test_swaps_include_unexecuted_rows(self):
        for name, fixed in (("fixed", set(range(14))), ("live", set()), ("arms", {6, 13}),
                            ("clips", set(range(14))-{6, 13}), ("left", {6}), ("right", {13})):
            rows = [[f[i] if i in fixed else a[i] for i in range(14)]
                    for a, f in zip(self.recorded, self.fixed)]
            isolate._audit(name, self.original, tape(rows))
            isolate._audit(name, self.original, tape(rows[:16]))
            rows[-1][13] += .01
            self.assertRaises(ValueError, isolate._audit, name, self.original, tape(rows))

    def test_stride_change_persists_until_seated(self):
        for name, rate in (("slow", 1.7), ("middle", 1.775)):
            rows = [q.copy() for q in self.recorded]
            for n, q in enumerate(rows):
                if 2 <= n%16+4*(n//16) <= 10:
                    for j in range(6):
                        q[j] += 1+rate-4
            isolate._audit(name, self.original, tape(rows))
            rows[3] = self.recorded[3]
            self.assertRaises(ValueError, isolate._audit, name, self.original, tape(rows))

    def test_refinement_is_uniform(self):
        for factor in (16, 32):
            dt = 6.25e-6/factor
            row = dict.fromkeys(policy.FIELDS, "0")
            row.update(frames="8", steps=str(42667*factor), elapsed_s=str(42667*6.25e-6), dt_s=str(dt),
                       task="refined", outcome="prefix")
            item = policy.check(list(row.values()), range(2), "refined", 4, after_first=factor)
            self.assertEqual(item["first_dt_s"], dt)
            self.assertEqual(item["fine_steps"], 5333*factor)
            self.assertRaises(ValueError, policy.check, list(row.values()), range(2), "refined", 4, after_first=64)
