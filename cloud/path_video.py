"""Compare the two learned tool paths with a time-matched scripted reference."""

from bisect import bisect_right
import math
import os
from pathlib import Path

from cloud.slide_video import SOURCES, _page, _views
from cloud.validation_video import INK, LINE, MUTED, _text, _verdict


CHANNELS = (("dr_um", "Radial", "#ffbf76"), ("dz_um", "Height", "#82d8ff"))


def _scale(trace):
    # Use one fixed, symmetric scale for both arms throughout a comparison.
    peak = max(abs(row[side+"_"+key]) for row in trace for side in ("left", "right")
               for key, _, _ in CHANNELS)
    decade = 10 ** math.floor(math.log10(max(peak, 1)))
    span = next(n*decade for n in (1, 1.5, 2, 3, 4, 5, 6, 8, 10) if n*decade >= peak)
    return (span, 1000, "mm") if span >= 2000 else (span, 1, "µm")


def _plot(draw, x, side, trace, index, end, scale):
    span, unit, suffix = scale
    decimals = 3 if suffix == "mm" else 2
    row = trace[index]
    distance = row[side+"_d_um"]/unit
    _text(draw, x, 596, side.title()+" arm", 29, bold=True)
    _text(draw, x+908, 596, f"3D distance    {distance:.{decimals}f} {suffix}", 28, right=True, bold=True)

    left, right = x+106, x+899
    for sign in (1, 0, -1):
        y = 806-sign*106
        label = f"{sign*span/unit:+g}" if sign else "0"
        _text(draw, left-16, y, label, 23, MUTED, right=True)
        draw.line((left, y, right, y), fill=LINE if sign else MUTED, width=2)
    for j in range(5):
        u = left+round((right-left)*j/4)
        draw.line((u, 700, u, 912), fill=LINE, width=1)
    _text(draw, left, 944, "0 ms", 22, MUTED)
    _text(draw, right, 944, f"{1000*end:.4f} ms", 22, MUTED, right=True)

    for i, (key, title, color) in enumerate(CHANNELS):
        field = side+"_"+key
        value = row[field]/unit
        _text(draw, left+i*408, 649, f"{title}   {value:+.{decimals}f} {suffix}", 26, color, bold=True)
        points = [(left+round((right-left)*r["t_s"]/end), 806-round(106*r[field]/span))
                  for r in trace[:index+1]]
        if len(points) > 1:
            draw.line(points, fill=color, width=4)
        u, v = points[-1]
        draw.ellipse((u-6, v-6, u+6, v+6), fill=color)


def _frame(build, plate, case, index, scale, stopped):
    mode, trace = case["mode"], case["trace"]
    name, accent = SOURCES[case["label"] == "continued"]
    t = trace[index]["t_s"]
    # Both movies hold the last shared observation. A terminal render of
    # the learned run would show a later pose than the scripted camera.
    starts = case["frame_starts_s"]
    j = bisect_right(starts, t)-1
    note = f"Cameras   {1000*starts[j]:.4f} ms       Solve start   {1000*t:.4f} ms"
    canvas, draw = _page(plate, mode[-1], "Tool paths", note)
    views = (("script", "Scripted reference", INK), (case["label"], "π0.5   /   "+name, accent))
    for i, (label, title, color) in enumerate(views):
        x = 40+932*i
        _text(draw, x, 125, title, 32, color, bold=True)
        _text(draw, x+908, 125, "Left wrist above right", 23, MUTED, right=True)
        station, left, right = _views(build/f"{mode}-{label}"/"frames"/f"{j}.ppm")
        canvas.paste(station, (x, 159))
        canvas.paste(left, (x+614, 159))
        canvas.paste(right, (x+614, 318))
    _text(draw, 40, 523, "Fixed jaw midpoint offsets from the script", 31, bold=True)
    _text(draw, 1880, 523, "Positive offsets point away from the groove center or up.", 25, MUTED, right=True)
    draw.line((40, 561, 1880, 561), fill=LINE, width=2)
    for i, side in enumerate(("left", "right")):
        _plot(draw, 40+932*i, side, trace, index, case["elapsed_s"], scale)
    draw.line((40, 978, 1880, 978), fill=LINE, width=2)
    if stopped:
        verdict, color = _verdict(case["outcome"])
        _text(draw, 40, 1026, f"{verdict}   ·   {1000*case['elapsed_s']:.4f} ms", 29, color, bold=True)
        if case["guard_pair"] != "none":
            _text(draw, 1880, 1026, case["guard_pair"].replace("_", " "), 26, MUTED, right=True)
    else:
        _text(draw, 40, 1026, "Running", 29, accent, bold=True)
        _text(draw, 1880, 1026, "Both arms use the same scale. Zero matches the script.", 24, MUTED, right=True)
    return canvas


def compose(build: Path, plate: str, cases: list[dict]) -> int:
    """Show each matched run for six seconds at 30 fps, pausing on its final solve."""
    expected = [(mode, label) for mode in ("valid1", "valid2") for label in ("one", "continued")]
    if plate not in ("A", "B") or [(c["mode"], c["label"]) for c in cases] != expected:
        raise ValueError("Unexpected tool path cases")
    frames = build/"frames"
    frames.mkdir()
    count = 0
    for case in cases:
        times = [r["t_s"] for r in case["trace"]]
        starts = case["frame_starts_s"]
        if (not times or not starts or len(starts) != case["frames"] or starts[0] != 0 or times[0] != 0
                or not starts[-1] <= times[-1] < case["elapsed_s"]
                or any(a >= b for seq in (times, starts) for a, b in zip(seq, seq[1:]))):
            raise ValueError("Incomplete matched camera or tool trace")
        scale = _scale(case["trace"])
        previous = None
        for i in range(91):
            stopped = i == 90
            index = len(times)-1 if stopped else bisect_right(times, times[-1]*i/90)-1
            path = frames/f"{count}.ppm"
            if previous != index or stopped:
                _frame(build, plate, case, index, scale, stopped).save(path)
                previous = index
            else:
                os.link(frames/f"{count-1}.ppm", path)
            copies = 81 if stopped else 10 if i == 0 else 1
            for j in range(1, copies):
                os.link(path, frames/f"{count+j}.ppm")
            count += copies
    _views.cache_clear()
    return count
