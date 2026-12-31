"""Show all arm target swaps with the two learned gripper streams held fixed."""

from bisect import bisect_right
import math
import os
from pathlib import Path

from cloud.slide_video import SOURCES, STOP, _page, _views
from cloud.validation_video import INK, LINE, MUTED, _text


SERIES = (("100", "First only", "#ffbf76"), ("011", "Previews", "#84bbff"), ("111", "All", "#5ce0bf"))
COLORS = {code: ink for code, _, ink in SERIES}


def _outcome(case):
    kind = case["outcome"]
    if kind == "prefix":
        return "Complete", INK
    if kind == "rigid_contact" and any(s.startswith("rim_") for s in case["guard_pair"].split(" / ")):
        return "Rim strike", STOP
    names = {"rigid_contact": "Collision", "plate_clearance": "Clearance",
             "slide_limit": "Slide limit", "camera_clearance": "Camera gap",
             "unexpected_contact": "Contact", "finger_mismatch": "Finger gap", "joint_limit": "Joint limit"}
    return names.get(kind, "Guard stop"), STOP


def _card(build, plate, group, end):
    from PIL import Image

    full = group[-1]
    mode, label = full["mode"], full["label"]
    model = SOURCES[label == "continued"][0]
    canvas, draw = _page(plate, mode[-1], f"π0.5   /   {model}", "First arm target and two preview targets")
    draw.line((1124, 112, 1124, 965), fill=LINE, width=2)
    _text(draw, 40, 143, "Jaw midpoint error against the script", 30, bold=True)
    _text(draw, 1094, 143, f"RMS over 0–{end*1000:g} ms", 25, MUTED, right=True)
    for x, title in zip((62, 170, 288, 406, 788), ("Code", "First", "Next", "Third", "Outcome")):
        _text(draw, x, 222, title, 24, MUTED)
    for x, title in zip((619, 754, 1091), ("Left (µm)", "Right (µm)", "End (ms)")):
        _text(draw, x, 222, title, 24, MUTED, right=True)
    for i, case in enumerate(group):
        y = 290+74*i
        if i % 2 == 0:
            draw.rectangle((40, y-37, 1104, y+37), fill="#172b35")
        if i == 4:
            draw.line((40, y-37, 1104, y-37), fill=MUTED, width=2)
        code = case["mask"]
        if code in COLORS:
            draw.rectangle((40, y-28, 46, y+28), fill=COLORS[code])
        _text(draw, 62, y, code, 29, COLORS.get(code, INK), bold=True)
        for x, bit in zip((170, 288, 406), code):
            _text(draw, x, y, "Model" if bit == "1" else "Script", 25, INK if bit == "1" else MUTED)
        for x, value in zip((619, 754), case["rms_um"], strict=True):
            _text(draw, x, y, f"{value:.2f}", 26, right=True, bold=True)
        outcome, color = _outcome(case)
        _text(draw, 788, y, outcome, 25, color)
        _text(draw, 1091, y, f"{case['elapsed_s']*1000:.3f}", 25, right=True)
    _text(draw, 40, 898, "0 selects the script.  1 selects the model.  Both arms use the same code.", 26)
    _text(draw, 40, 947, "Both grippers keep the model’s commands in every row.", 26, MUTED)

    # A guard before the second camera exposure leaves only the shared reset.
    frame = int(full["outcome"] == "prefix")
    camera_ms = 1000*full["elapsed_s"] if frame else 0
    for x, folder, title in ((1150, f"{mode}-script", "Scripted reference"),
                             (1520, f"{mode}-{label}-111", "111   /   Model")):
        _text(draw, x, 134, title, 25, bold=True)
        station = _views(build/folder/"frames"/f"{frame}.ppm")[0]
        canvas.paste(station.resize((356, 187), Image.Resampling.LANCZOS), (x, 168))
    _text(draw, 1150, 385, f"Matched camera frames at {camera_ms:.3f} ms", 23, MUTED)
    _text(draw, 1150, 452, "3D distance from script (µm)", 27, bold=True)
    for x, (code, name, ink) in zip((1150, 1412, 1680), SERIES):
        _text(draw, x, 506, f"{code}   {name}", 23, ink, bold=True)
    draw.line((40, 982, 1880, 982), fill=LINE, width=2)
    _text(draw, 40, 1029, "Complete means the first 30 Hz interval finished. The plots stop at the common measurement time.",
          26, MUTED)
    return canvas


def _graphs(canvas, series, index, span):
    from PIL import ImageDraw

    draw = ImageDraw.Draw(canvas)
    end = series[0][-1]["t_s"]
    _text(draw, 1878, 452, f"{1000*series[0][index]['t_s']:.3f} ms", 26, right=True)
    left, right = 1235, 1868
    for side, top in (("left", 578), ("right", 792)):
        bottom = top+120
        _text(draw, 1150, top-30, side.title()+" arm", 23, bold=True)
        for y, label in ((top, f"{span:g}"), (bottom, "0")):
            _text(draw, left-15, y, label, 21, MUTED, right=True)
            draw.line((left, y, right, y), fill=LINE, width=2)
        for x in (left, (left+right)//2, right):
            draw.line((x, top, x, bottom), fill=LINE, width=2)
        _text(draw, left, bottom+27, "0 ms", 21, MUTED)
        _text(draw, right, bottom+27, f"{1000*end:g} ms", 21, MUTED, right=True)
        for rows, (_, _, ink) in zip(series, SERIES):
            points = [(left+round((right-left)*r["t_s"]/end), bottom-round(120*r[side+"_d_um"]/span))
                      for r in rows[:index+1]]
            if len(points) > 1:
                draw.line(points, fill=ink, width=4)
            u, v = points[-1]
            draw.ellipse((u-5, v-5, u+5, v+5), fill=ink)


def compose(build: Path, plate: str, cases: list[dict]) -> int:
    """Render four six-second comparisons at 30 Hz, holding the last common solve."""
    expected = [(mode, label, f"{i:03b}") for mode in ("valid1", "valid2")
                for label in ("one", "continued") for i in range(8)]
    if plate not in ("A", "B") or [(c["mode"], c["label"], c["mask"]) for c in cases] != expected:
        raise ValueError("Unexpected preview comparison")
    frames = build/"frames"
    frames.mkdir()
    count = 0
    for start in range(0, len(cases), 8):
        group = cases[start:start+8]
        end = group[0]["grid_end_s"]
        if not end > 0 or any(c["grid_end_s"] != end for c in group):
            raise ValueError("Expected a common measurement window")
        series = [[r for r in group[int(code, 2)]["trace"] if r["t_s"] <= end+1e-12] for code, _, _ in SERIES]
        times = [r["t_s"] for r in series[0]]
        if (not times or times[0] != 0 or abs(times[-1]-end) > 1e-12
                or any(b <= a for a, b in zip(times, times[1:]))
                or any([r["t_s"] for r in rows] != times for rows in series)):
            raise ValueError("Mismatched solve grid")
        peak = max(max(r["left_d_um"], r["right_d_um"]) for rows in series for r in rows)
        unit = 10**math.floor(math.log10(max(peak, 1)))
        span = math.ceil(max(peak, 1)/unit)*unit
        card = _card(build, plate, group, end)
        previous = None
        for j in range(180):
            index = bisect_right(times, times[-1]*j/90)-1 if j < 90 else len(times)-1
            path = frames/f"{count}.ppm"
            if index != previous:
                canvas = card.copy()
                _graphs(canvas, series, index, span)
                canvas.save(path)
                original = path
                previous = index
            else:
                os.link(original, path)
            count += 1
    _views.cache_clear()
    return count
