"""Compose a station beside its two arm descriptions on the cloud worker."""

from math import isfinite
from os.path import relpath
from pathlib import Path
import xml.etree.ElementTree as ET

from cloud.fixture import fixture


def _mount(wrist, tool):
    # Link 6 points along +Z. The housing ends at 63.5 mm, between the rails.
    # The socket is fixed to the housing. Keep the jaws clear of the shaft.
    mount = ET.SubElement(wrist, "body", name="tool")
    ET.SubElement(mount, "geom", type="cylinder", size=".004 .015",
                  pos="0 0 .0785", density="2700", rgba=".94 .52 .12 1")

    def segment(start, end, radius):
        ET.SubElement(mount, "geom", type="capsule", fromto=f"{start} {end}",
                      size=radius, density="7800", rgba=".78 .82 .83 1",
                      friction=".70 .0001 .00001")

    tip = "0 0 .192"
    segment("0 0 .0935", "0 0 .175", ".00125")
    if tool == "hook":
        segment("0 0 .175", ".002 0 .184", ".00045")
        segment(".002 0 .184", ".002 0 .192", ".00016")
        segment(".002 0 .192", tip, ".00016")
    elif tool == "probe":
        segment("0 0 .175", tip, ".00016")
    else:
        raise ValueError("Expected hook or probe")
    ET.SubElement(mount, "site", name="tool_tip", pos=tip, size=".00016", group="4")


def make_station(yam_dir: Path, output: Path, *, plate="A", nodes=48, timestep=.0001, tool="hook"):
    """Generate MJCF for one trial. The caller provides a dedicated scene directory."""
    if not isfinite(timestep) or timestep <= 0:
        raise ValueError("Expected a positive timestep")
    yam_dir, output = Path(yam_dir), Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    arm = ET.parse(yam_dir / "yam_linear_4310.xml")
    # Keep upstream joint frames, collision shapes, actuators and D405 calibration.
    # The station sets the integrator, graphics and initial joint configuration.
    for tag in ("option", "visual", "keyframe"):
        for section in arm.findall(tag):
            arm.getroot().remove(section)
    meshes = Path(relpath(yam_dir / "assets", output.parent)).as_posix()
    arm.find("compiler").set("meshdir", meshes)
    arm.write(output.with_name("receiver.xml"), encoding="utf-8")
    _mount(arm.find(".//body[@name='link_6']"), tool)
    arm.write(output.with_name("picker.xml"), encoding="utf-8")

    scene = ET.parse(Path(__file__).resolve().parents[1] / "models/station.xml")
    scene.find("option").set("timestep", str(timestep))
    assets, bodies = fixture(plate=plate, nodes=nodes)
    scene.find("asset").extend(ET.fromstring(f"<asset>{assets}</asset>"))
    scene.find("worldbody").extend(ET.fromstring(f"<worldbody>{bodies}</worldbody>"))
    scene.write(output, encoding="utf-8")
    return output
