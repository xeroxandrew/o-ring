"""Compare live bounded motion with the original handoff and its script."""

from bisect import bisect_right
import math
import os

from cloud.handoff_video import _exposure
from cloud.slide_video import SOURCES, _page, _verdict, _views
from cloud.validation_video import INK, LINE, MUTED, _text


PANELS = {"script": "Script", "original": "Original handoff", "tangent": "Bounded handoff"}
SIDES = (("left", "#5ce0bf"), ("right", "#84bbff"))


def _groups(plate, items):
    modes = {"A": ("valid1", "valid2"), "B": ("valid1",)}.get(plate)
    by_key = {(item["mode"], item["variant"]): item for item in items}
    if (not modes or set(by_key) != {(mode, v) for mode in modes for v in PANELS}
            or len(items) != len(by_key) or len({item["case"] for item in items}) != len(items)):
        raise ValueError("Expected one script and two handoffs per start")
    for mode in modes:
        group = [by_key[mode, v] for v in PANELS]
        clock = max((c["frame_starts_s"] for c in group), key=len)
        for case in group:
            starts = case["frame_starts_s"]
            n = len(starts)
            times = [r["t_s"] for r in case["trace"]]
            live = case["variant"] != "script"
            if (case["plate"] != plate or live and case["label"] != ("continued" if plate == "A" else "one")
                    or not 1 <= n <= 16 or case["frames"] != n or starts != clock[:n] or starts[0] != 0
                    or any(a >= b for a, b in zip(starts, starts[1:]))
                    or not starts[-1] < case["elapsed_s"] or n < len(clock) and case["elapsed_s"] > clock[n]
                    or case["outcome"] == "prefix" and n != 16
                    or live and case["replan_count"] != (n-1)//4
                    or not times or times[0] != 0 or times[-1] >= case["elapsed_s"]
                    or not set(starts) <= set(times) or any(a >= b for a, b in zip(times, times[1:]))):
                raise ValueError("Mismatched camera, replan or solve history")
        yield group, clock[4::4]


def _margins(draw, x, rows, times, events, t, end, span):
    """Stop the graph at the last measured solve, even between exposures."""
    left, right = x+68, x+596
    lo, hi = span

    def u(time):
        return left+round((right-left)*time/end)

    def v(value):
        return 914-round(126*(value-lo)/(hi-lo))

    for y in (lo, hi):
        _text(draw, left-10, v(y), str(y), 19, MUTED, right=True)
        draw.line((left, v(y), right, v(y)), fill=LINE, width=2)
    if lo < 0:
        draw.line((left, v(0), right, v(0)), fill=MUTED, width=2)
    for event in events:
        draw.line((u(event), 788, u(event), 914), fill=LINE, width=2)
    _text(draw, left, 938, "0 ms", 19, MUTED)
    _text(draw, right, 938, f"{end*1000:.3f} ms", 19, MUTED, right=True)
    visible = rows[:bisect_right(times, t)]
    for i, (side, color) in enumerate(SIDES):
        field = side+"_margin_m"
        value = visible[-1][field]*1e6
        _text(draw, x+298*i, 745, f"{side.title()}   {value:.3f} µm", 24, color, bold=True)
        points = [(u(r["t_s"]), v(r[field]*1e6)) for r in visible]
        if len(points) > 1:
            draw.line(points, fill=color, width=3)
        a, b = points[-1]
        draw.ellipse((a-4, b-4, a+4, b+4), fill=color)


def _frame(build, group, times, events, t, end, span):
    item = group[1]
    model = SOURCES[item["label"] == "continued"][0]
    canvas, draw = _page(item["plate"], item["mode"][-1], f"π0.5   /   {model}",
                         f"Simulation   {1000*t:.3f} ms     ·     Cameras at 30 Hz")
    for i, (case, grid) in enumerate(zip(group, times)):
        x = 40+622*i
        variant = case["variant"]
        frame, exposure, replans, ended = _exposure(case, t)
        _text(draw, x, 127, PANELS[variant], 30, bold=True)
        _text(draw, x+596, 127, f"{1000*exposure:.4f} ms", 24, MUTED, right=True)
        station, left, right = _views(build/case["case"]/"frames"/f"{frame}.ppm")
        canvas.paste(station, (x, 161))
        canvas.paste(left, (x, 479))
        canvas.paste(right, (x+302, 479))
        label, color = "Running", INK
        if ended:
            label, color = ("16 commands complete", INK) if case["outcome"] == "prefix" else _verdict(case)
        _text(draw, x, 665, label, 24, color, bold=True)
        detail = "Scripted commands" if variant == "script" else f"Live replans   {replans} / 3"
        _text(draw, x, 703, detail, 22, MUTED)
        _text(draw, x+596, 703, "Final view" if ended else f"Frame {frame}", 22, MUTED, right=True)
        _margins(draw, x, case["trace"], grid, events, t, end, span)
    draw.line((40, 965, 1880, 965), fill=LINE, width=2)
    _text(draw, 40, 998, "Swept clearance by arm. Vertical lines mark scheduled replans. Each trace ends at its last measured solve.", 24)
    _text(draw, 40, 1042, "Station above left and right wrists. Views freeze at each stop. Completing the window alone does not establish a grasp.", 23, MUTED)
    return canvas


def compose(build, plate, items):
    """Show five seconds of motion and hold the final comparison for three."""
    groups = list(_groups(plate, items))
    frames = build/"frames"
    frames.mkdir()
    count = 0
    for group, events in groups:
        times = [[r["t_s"] for r in c["trace"]] for c in group]
        end = max(c["elapsed_s"] for c in group)
        values = [1e6*r[s+"_margin_m"] for c in group for r in c["trace"] for s, _ in SIDES]
        span = min(0, math.floor(min(values))), max(1, math.ceil(max(values)))
        for j in range(151):
            t = end*j/150 if j < 150 else end
            path = frames/f"{count}.ppm"
            _frame(build, group, times, events, t, end, span).save(path)
            count += 1
        for _ in range(89):
            os.link(path, frames/f"{count}.ppm")
            count += 1
    _views.cache_clear()
    return count
