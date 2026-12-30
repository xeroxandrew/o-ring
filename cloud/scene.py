"""Compose a station beside its two arm descriptions on the cloud worker."""

from os.path import relpath
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET

MODELS = Path(__file__).resolve().parents[1] / "models"


def _receiver(opposed=False):
    """Keep the right wrist clear with a rigid offset rail on a 55 degree wrist."""
    tool = ET.parse(MODELS / "tools" / "blade.xml").getroot()
    frame = tool.find("frame")
    for geom in frame.iter("geom"):
        geom.set("rgba", ".14 .68 .72 1" if geom.get("type") != "sphere" else ".9 .29 .2 1")
    tool.remove(frame)
    stem, neck = tool.findall("geom[@type='capsule']")
    # The opposed site is 27.4345 mm closer to the right base. Shorten
    # the 110 mm extension by that amount to preserve the wrist approach.
    if opposed:
        joint = "0 .067633680 .222357613"
        end = "0 .071218680 .234237613"
        rail = "0 .067633680 .239357613"
    else:
        joint = "-.0054570657 .0901067249 .238093408"
        end = "-.0054570657 .0936917249 .249973408"
        rail = "-.0054570657 .0901067249 .255093408"
    stem.set("fromto", "0 0 .0935 " + joint)
    neck.set("fromto", joint + " " + end)
    elbow = ET.SubElement(tool, "frame", pos=rail, axisangle="1 0 0 .6108652381980153")
    frame.attrib.clear()
    if not opposed:
        frame.set("axisangle", "0 0 1 -2.748893571891069")
    elbow.append(frame)
    return tool


def make_station(yam_dir: Path, output: Path, fixture: Path, *, tool="hook", pads=False, clip=False,
                 flexible=False, capture=False, opposed=False, stock=False):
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
    if not stock:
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
    if stock:
        if capture or clip or pads:
            raise ValueError("Stock fingers only")
        block = ET.SubElement(scene.find("worldbody"), "body", name="block", pos="-.100 0 .016")
        ET.SubElement(block, "freejoint")
        ET.SubElement(block, "geom", type="box", name="red_block", size=".016 .016 .016",
                      mass=".035", rgba=".94 .08 .06 1", friction=".8 .005 .0001")
    else:
        ring = ET.parse(fixture)
        scene.find("option").attrib.update(ring.find("option").attrib)
        for section in ("asset", "worldbody"):
            scene.find(section).extend(ring.find(section))
    scene.write(output, encoding="utf-8")
    return output
