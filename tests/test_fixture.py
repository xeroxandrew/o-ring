"""The native groove_geometry CTest checks dimensions, topology and the plate C exclusion."""

from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from cloud.scene import make_station


class AssemblyTests(unittest.TestCase):
    def test_tool_and_fixture_are_kept_separate(self):
        with tempfile.TemporaryDirectory() as work:
            root = Path(work)
            (root / "yam_linear_4310.xml").write_text(
                '<mujoco><compiler/><worldbody><body name="link_6"/></worldbody></mujoco>')
            fixture = root / "ring.xml"
            fixture.write_text('<mujoco><option timestep="5e-5"/><asset/><worldbody>'
                               '<body name="plate"/></worldbody></mujoco>')
            for tool, segments in (("hook", 4), ("probe", 2)):
                scene = make_station(root, root / "station.xml", fixture, tool=tool)
                self.assertEqual(ET.parse(scene).find("option").get("timestep"), "5e-5")
                self.assertIsNotNone(ET.parse(scene).find(".//body[@name='plate']"))
                picker = ET.parse(root / "picker.xml")
                self.assertEqual(len(picker.findall(".//geom[@type='capsule']")), segments)
                self.assertIsNotNone(picker.find(".//geom[@name='terminal']"))
                self.assertIsNone(ET.parse(root / "receiver.xml").find(".//body[@name='tool']"))
            with self.assertRaises(ValueError):
                make_station(root, root / "station.xml", fixture, tool="../invalid")
