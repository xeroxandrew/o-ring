import math
import unittest
import xml.etree.ElementTree as ET

from cloud.fixture import fixture, validation_xml


def triples(values):
    numbers = iter(map(float, values.split()))
    return list(zip(numbers, numbers, numbers, strict=True))


class FixtureTests(unittest.TestCase):
    def test_rim_stays_convex_and_continuous(self):
        scene = ET.fromstring(validation_xml("A", 48, 0.0001))
        sectors = [triples(m.get("vertex")) for m in scene.findall("asset/mesh")]
        self.assertEqual(len(sectors), 128)
        for s, t in zip(sectors, sectors[1:] + sectors[:1]):
            self.assertLess(math.dist(s[2], t[0]), 1e-12)
            self.assertLess(math.dist(s[3], t[1]), 1e-12)
            for x, y, z in [s[1], s[3]]:
                self.assertAlmostEqual(max(abs(x)/0.030, abs(y)/0.023), 1)
            # For endpoints on the same circle the closest point on the
            # inner chord is its midpoint, and the farthest is an endpoint.
            midpoint = [(a+b)/2 for a, b in zip(s[0], s[2])]
            for point in (s[0], midpoint, s[2]):
                self.assertLess(abs(math.hypot(*point) - 0.01625), 2.7e-6)
            self.assertEqual({z for x, y, z in s}, {0.0, 0.0027})

    def test_one_free_closed_loop(self):
        for plate, exposure in (("A", 0.00083), ("B", 0.00033)):
            for n in (48, 96, 192):
                with self.subTest(plate=plate, nodes=n):
                    root = ET.fromstring(validation_xml(plate, n, 0.00005))
                    ring = root.find("worldbody/flexcomp")
                    self.assertIsNone(ring.find("pin"))
                    self.assertEqual(ring.find("contact").get("selfcollide"), "none")
                    self.assertAlmostEqual(float(ring.get("mass")), 0.001)
                    radius = float(ring.get("radius"))
                    self.assertAlmostEqual(radius, 0.001765)
                    self.assertEqual([int(x) for x in ring.get("element").split()],
                                     [v for i in range(n) for v in (i, (i+1) % n)])
                    points = triples(ring.get("point"))
                    self.assertEqual(len(set(points)), n)
                    for x, y, z in points:
                        self.assertAlmostEqual(math.hypot(x, y), 0.01426)
                        self.assertAlmostEqual(z + radius - 0.008, exposure)
                    self.assertGreater(0.01426*math.cos(math.pi/n) - radius, 0.01225)
                    self.assertLess(0.01426 + radius, 0.01625 - 2.7e-6)

    def test_holdout_and_unsupported_settings(self):
        for plate, nodes in [("C", 48), ("A", 0), ("B", 48.0)]:
            with self.assertRaises(ValueError):
                fixture(plate, nodes)
        with self.assertRaises(ValueError):
            validation_xml("A", 48, 100)
