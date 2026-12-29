"""Compose a station beside its two arm descriptions on the cloud worker."""

from os.path import relpath
from pathlib import Path
import xml.etree.ElementTree as ET

MODELS = Path(__file__).resolve().parents[1] / "models"


def make_station(yam_dir: Path, output: Path, fixture: Path, *, tool="hook", pads=False, clip=False,
                 flexible=False):
    """Merge the native fixture and tool with the pinned robot assets."""
    if (tool not in ("probe", "hook") or ((pads or clip) and tool != "hook") or (pads and clip)
            or (flexible and not clip)):
        raise ValueError("Unknown tool")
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
    model = "blade" if flexible else "clip" if clip else "pads" if pads else tool
    arm.find(".//body[@name='link_6']").append(ET.parse(MODELS / "tools" / f"{model}.xml").getroot())
    arm.write(output.with_name("picker.xml"), encoding="utf-8")

    scene = ET.parse(MODELS / "station.xml")
    ring = ET.parse(fixture)
    scene.find("option").attrib.update(ring.find("option").attrib)
    for section in ("asset", "worldbody"):
        scene.find(section).extend(ring.find(section))
    scene.write(output, encoding="utf-8")
    return output
