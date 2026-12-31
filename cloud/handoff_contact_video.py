"""Compare contact traces on a shared clock without extending stopped trials."""

from bisect import bisect_right
import math
import os
from pathlib import Path

from cloud.slide_video import INVALID, SOURCES, STOP, _page
from cloud.validation_video import INK, LINE, MUTED, _text


CASES = (("A", "valid1", "continued"), ("A", "valid2", "continued"), ("B", "valid1", "one"))
PADS = ("left_tip_n", "left_heel_n", "right_tip_n", "right_heel_n")
DEPTH, LOAD = "#5ce0bf", "#84bbff"
PLOTS = ((518, 969), (1052, 1490))


def _groups(cases):
    groups = {}
    for case in cases:
        key = case["plate"], case["mode"], case["label"]
        grid = case["nodes"], case["phase"], case["factor"]
        group = groups.setdefault(key, {})
        if (key not in CASES or grid in group or grid[1] not in ("aligned", "half")
                or grid[2] <= 0 or len(group) >= 4):
            raise ValueError("Unexpected handoff comparison")
        group[grid] = case
        trace = case["trace"]
        if (not trace or trace[-1]["step"] != case["events"]["last"]
                or trace[-1]["t_s"] >= case["elapsed_s"]
                or any(a["t_s"] >= b["t_s"] for a, b in zip(trace, trace[1:]))
                or set(case["events"].values()) - {0} - {r["step"] for r in trace}):
            raise ValueError("Missing native contact samples")
    if not groups:
        raise ValueError("Empty contact comparison")
    return [[groups[key][g] for g in sorted(groups[key])] for key in CASES if key in groups]


def _window(group):
    """Focus on contact, including every peak and any early guard across all grids."""
    times = []
    last = max(c["trace"][-1]["t_s"] for c in group)
    for case in group:
        events = case["events"]
        steps = {events[k] for k in ("first_tool", "peak_depth", "peak_pad")}
        if case["outcome"] != "prefix":
            steps.add(events["last"])
        times.extend(r["t_s"] for r in case["trace"] if r["step"] in steps or r["tool_n"] > 0)
    if not times or not last:
        return 0, max(c["elapsed_s"] for c in group)
    padding = max(.0005, (max(times)-min(times))*.08)
    return max(0, min(times)-padding), min(last, max(times)+padding)


def _status(case):
    outcome = case["outcome"]
    if outcome == "prefix":
        return "Reached replan", "", INK
    if outcome == "plate_clearance":
        row = case["trace"][-1]
        side = "Left" if row["left_margin_m"] <= row["right_margin_m"] else "Right"
        return side+" clearance", "", STOP
    color = INVALID if outcome.startswith("invalid_") else STOP
    pair = case["guard_pair"]
    return outcome.replace("_", " ").capitalize(), pair.replace("_", " ") if pair != "none" else "", color


def _pad(row):
    return max(row[k] for k in PADS)


def _plot(draw, left, right, top, bottom, rows, peak, span, depth):
    color = DEPTH if depth else LOAD
    scale = 1e6 if depth else 1e3
    _text(draw, left, top-25, f"Peak   {peak*scale:.4f}", 24, color, bold=True)
    for v, h in ((0, bottom), (span, top)):
        _text(draw, left-10, h, f"{v:g}", 19, MUTED, right=True)
        draw.line((left, h, right, h), fill=LINE, width=2)

    def height(v):
        return bottom-round((bottom-top)*v/span)

    if depth:
        h = height(5)
        for u in range(left, right-8, 16):
            draw.line((u, h, u+8, h), fill=INVALID, width=2)
    pts = [(left+round((right-left)*f), height(scale*(r["depth_m"] if depth else _pad(r)))) for f, r in rows]
    if len(pts) > 1:
        draw.line(pts, fill=color, width=3)
    return pts


def _card(group, start, end):
    first = group[0]
    model = SOURCES[first["label"] == "continued"][0]
    impulse = first.get("impulse")
    response = len({c.get("floor_us") for c in group}) > 1
    note = "Two scripted arm targets"
    if impulse:
        note = "Floor response sweep" if response else f'Floor response   {first["floor_us"]} µs'
        if first.get("progressive"):
            note = "Progressive floor"
        note += f'     /     {1000*impulse["start_s"]:g} – {1000*impulse["cutoff_s"]:g} ms'
    canvas, draw = _page(first["plate"], first["mode"][-1], f"π0.5   /   {model}", note)
    for x, title in ((40, "Floor" if response else "Ring mesh"),
                     (237, "Impulse (µN·s)" if impulse else "First tool contact"), (518, "Overlap (µm)"),
                     (1052, "Largest pad load (mN)"), (1530, "End of replay")):
        _text(draw, x, 130, title, 25, bold=True)
    depth = max(6, math.ceil(max(c["overlap_m"] for c in group)*1e6))
    load = max(1, math.ceil(max(c["peak_n"] for c in group)*1e3))
    tracks = []
    for i, c in enumerate(group):
        a, b = [168+round(708*j/len(group)) for j in (i, i+1)]
        draw.line((40, a, 1880, a), fill=LINE, width=2)
        y = (a+b)//2
        grid = f'{c["floor_us"]} µs' if response else f'{c["nodes"]} nodes'
        _text(draw, 40, y-44, grid, 25, bold=True)
        _text(draw, 40, y, "Aligned" if c["phase"] == "aligned" else "Half shift", 24, MUTED)
        _text(draw, 40, y+44, f'{6.25/c["factor"]:g} µs', 24)
        touch = next((r for r in c["trace"] if r["step"] == c["events"]["first_tool"]), None)
        if impulse:
            q = c["impulse"]
            if q["complete"]:
                _text(draw, 237, y-44, f'Pads   {1e6*sum(q["pad_ns"]):.3f}', 24, bold=True)
                _text(draw, 237, y, f'Floor   {1e6*q["floor_ns"]:.3f}', 23, MUTED)
                _text(draw, 237, y+44, f'{q["switches"]} switches', 23, MUTED)
            else:
                _text(draw, 237, y, "Window cut short", 23, INVALID)
        elif touch:
            _text(draw, 237, y-44, f'{1000*touch["t_s"]:.4f} ms', 25, bold=True)
            pair = touch["tool_pair"].replace("_", " ").split(" / ")
            for j, name in enumerate(pair):
                _text(draw, 237, y+42*j, name.capitalize(), 23, MUTED)
        else:
            _text(draw, 237, y, "No contact", 24, MUTED)
        status, detail, color = _status(c)
        _text(draw, 1530, y-59, status, 25, color, bold=True)
        _text(draw, 1530, y-19, f'{1000*c["elapsed_s"]:.4f} ms', 24)
        _text(draw, 1530, y+21, f'Min gap   {1e6*c["gap_m"]:.4f} µm', 22, MUTED)
        _text(draw, 1530, y+59, detail, 21, MUTED)
        rows = [((r["t_s"]-start)/(end-start), r) for r in c["trace"] if start <= r["t_s"] <= end]
        lines = [_plot(draw, *PLOTS[0], a+59, b-23, rows, c["overlap_m"], depth, True),
                 _plot(draw, *PLOTS[1], a+59, b-23, rows, c["peak_n"], load, False)]
        tracks.append(([f for f, _ in rows], lines, a+59, b-23))
    for left, right in PLOTS:
        _text(draw, left, 893, f"{1000*start:.3f} ms", 22, MUTED)
        _text(draw, right, 893, f"{1000*end:.3f} ms", 22, MUTED, right=True)
    draw.line((40, 922, 1880, 922), fill=LINE, width=2)
    if impulse:
        _text(draw, 40, 962, "Normal impulse includes every solve in the stated window. The floor also supports the ring’s weight.", 26)
        _text(draw, 40, 1020, "Switches count changes in loaded ring edges. The dashed line marks 5 µm. Peaks cover the full replay.", 24, MUTED)
    else:
        _text(draw, 40, 962, "The dashed line marks the 5 µm overlap limit. Peaks cover all solves. The plots focus on contact.", 26)
        _text(draw, 40, 1020, "Time runs from reset. The step shown applies after the first 33.33 ms. Each end time includes the final solve.", 24, MUTED)
    return canvas, tracks


def _frame(card, tracks, fraction, t):
    from PIL import ImageDraw

    image = card.copy()
    draw = ImageDraw.Draw(image)
    _text(draw, 1880, 962, f"{1000*t:.4f} ms", 26, right=True, bold=True)
    for times, lines, top, bottom in tracks:
        i = bisect_right(times, fraction)-1
        if i < 0:
            continue
        for pts in lines:
            x, y = pts[i]
            draw.line((x, top, x, bottom), fill=MUTED, width=2)
            draw.ellipse((x-5, y-5, x+5, y+5), fill=INK)
    return image


def compose(build: Path, plate: str, cases: list[dict], *, floor_sweep=None, compare_mesh=False) -> int:
    """Separate mesh and timestep panels while keeping the recording under 28 s."""
    if plate != "AB":
        raise ValueError("Expected the A/B handoff comparison")
    if compare_mesh:
        groups = _groups([c for c in cases if c["nodes"] == 192]) + _groups([c for c in cases if c["nodes"] != 192])
    else:
        groups = _groups(cases)
    if floor_sweep:
        groups.append(floor_sweep)
    frames = build/"frames"
    frames.mkdir()
    count = 0
    length, moving = (140, 80) if compare_mesh else (210, 120)
    for group in groups:
        start, end = _window(group)
        card, tracks = _card(group, start, end)
        for j in range(length):
            path = frames/f"{count}.ppm"
            if j <= moving:
                t = start+(end-start)*j/moving if j < moving else end
                _frame(card, tracks, j/moving, t).save(path)
                previous = path
            else:
                os.link(previous, path)
            count += 1
    return count
