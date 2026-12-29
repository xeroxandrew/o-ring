"""Compose a station beside its two arm descriptions on the cloud worker."""

from os.path import relpath
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET

MODELS = Path(__file__).resolve().parents[1] / "models"


def _receiver(opposed=False):
    """Use a straight opposed picker for peeling or an offset rail for handoff."""
    tool = ET.parse(MODELS / "tools" / "blade.xml").getroot()
    frame = tool.find("frame")
    for geom in frame.iter("geom"):
        geom.set("rgba", ".14 .68 .72 1" if geom.get("type") != "sphere" else ".9 .29 .2 1")
    if opposed:
        return tool
    tool.remove(frame)
    # A dogleg connects the wrist shaft to the offset rail. The right arm
    # faces the other way, so the rail also needs a half turn about its Z.
    stem, neck = tool.findall("geom[@type='capsule']")
    # Extend 110 mm horizontally at this pitch to separate the two
    # link 4 housings without changing the distal pad positions.
    stem.set("fromto", "0 0 .0935 -.0054570657 .0901067249 .238093408")
    neck.set("fromto", "-.0054570657 .0901067249 .238093408 -.0054570657 .0936917249 .249973408")
    elbow = ET.SubElement(tool, "frame", pos="-.0054570657 .0901067249 .255093408",
                          axisangle="1 0 0 .6108652381980153")
    frame.attrib.clear()
    frame.set("axisangle", "0 0 1 -2.748893571891069")
    elbow.append(frame)
    return tool


def make_station(yam_dir: Path, output: Path, fixture: Path, *, tool="hook", pads=False, clip=False,
                 flexible=False, capture=False, opposed=False):
    """Merge the native fixture and tool with the pinned robot assets."""
    if (tool not in ("probe", "hook") or ((pads or clip) and tool != "hook") or (pads and clip)
            or (flexible and not clip) or (capture and not flexible) or (opposed and not capture)):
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
    receiver = deepcopy(arm) if capture else arm
    if capture:
        receiver.find(".//body[@name='link_6']").append(_receiver(opposed))
    receiver.write(output.with_name("receiver.xml"), encoding="utf-8")
    model = "blade" if flexible else "clip" if clip else "pads" if pads else tool
    arm.find(".//body[@name='link_6']").append(ET.parse(MODELS / "tools" / f"{model}.xml").getroot())
    arm.write(output.with_name("picker.xml"), encoding="utf-8")

    scene = ET.parse(MODELS / "station.xml")
    if capture:
        # Positive force spreads each pair. Removing it leaves only the
        # springs, slide damping and physical contact to close the jaws.
        actuators = ET.SubElement(scene.getroot(), "actuator")
        for side in ("left", "right"):
            for leaf in ("outer", "inner"):
                joint = f"{side}_{leaf}_slide"
                ET.SubElement(actuators, "motor", name=joint + "_open", joint=joint,
                              ctrllimited="true", ctrlrange="0 .020", forcelimited="true", forcerange="0 .020")
        scene.find(".//camera[@name='contact']").attrib.update(
            pos="-.055 .013 .022", xyaxes="-.25 -.968 0 .32 -.08 1", fovy="18")
    ring = ET.parse(fixture)
    scene.find("option").attrib.update(ring.find("option").attrib)
    for section in ("asset", "worldbody"):
        scene.find(section).extend(ring.find(section))
    scene.write(output, encoding="utf-8")
    return output
