"""Compare the left slide and swept clearance through the first handoff."""

import math
import os

from cloud.handoff_contact_video import CASES, DEPTH, LOAD, _frame
from cloud.slide_video import INVALID, SOURCES, STOP, _page
from cloud.validation_video import INK, LINE, MUTED, _text


VARIANTS = {"handoff": "Original handoff", "script": "Full script",
            "arms": "Scripted arms only", "clips": "Scripted clips only"}
CONTROLS = {"half": "Left motion × 1/2", "quarter": "Left motion × 1/4",
            "stride": "Both arms, step limit", "tangent": "Both arms, tangent",
            "eighth": "Left motion × 1/8", "sixteenth": "Left motion × 1/16", "left": "Scripted left arm only"}


def _groups(summary, traces):
    groups = {key: {} for key in CASES}
    for item in summary["results"]:
        key = item["plate"], item["mode"], item["label"]
        grid = item["variant"], item["nodes"], item["phase"], item["factor"]
        if key not in groups or grid in groups[key]:
            raise ValueError("Unexpected guard comparison")
        rows = traces[item["case"]]
        if (not rows or rows[-1]["step"] != item["steps"]
                or any(a["end_s"] >= b["end_s"] or a["t_s"] >= b["t_s"] for a, b in zip(rows, rows[1:]))
                or any(r["end_s"] <= r["t_s"] for r in rows)
                or item["matched"] is not None and item["matched"]["step"] != item["matched_step"]):
            raise ValueError("Missing guard samples")
        groups[key][grid] = item, rows
    for group in groups.values():
        if not 1 <= len(group) <= 8:
            raise ValueError("Expected one to eight comparisons per start")
        if summary["protocol"]["grid"] == "isolate":
            if len(group) != 4 or {k[0] for k in group} != set(VARIANTS):
                raise ValueError("Missing handoff controls")
            yield sorted(group.values(), key=lambda pair: list(VARIANTS).index(pair[0]["variant"]))
        else:
            yield list(group.values())


def _plot(draw, x, y, h, rows, clock, field, end, span, color):
    top, bottom = y-h, y+h
    lo, hi = span

    def height(v):
        return bottom-round(2*h*(v-lo)/(hi-lo))

    for v in span:
        _text(draw, x-10, height(v), str(v), 18, MUTED, right=True)
        draw.line((x, height(v), x+320, height(v)), fill=LINE, width=2)
    if field == "margin_m":
        draw.line((x, height(0), x+320, height(0)), fill=STOP, width=2)
    times = [r[clock]/end for r in rows]
    pts = [(x+round(320*t), height(1e6*r[field])) for t, r in zip(times, rows)]
    if len(pts) > 1:
        draw.line(pts, fill=color, width=3)
    return times, [pts], top, bottom


def _metrics(item):
    r = item["matched"]
    if r is None:
        return ["Stopped before match"]
    if item["plate"] == "B":
        return [f'Tip   {1e6*r["tip_m"]:.3f} µm',
                f'Shaft   {1e6*r["shaft_m"]:.3f} µm',
                f'Bend allowance   {1e6*r["allowance_m"]:.3f} µm']
    return [f'Open   {100*r["left_ref"]:.1f}%   /   {1e6*r["inner_m"]:.2f} µm',
            f'Velocity   {1e3*r["inner_m_s"]:+.2f} mm/s',
            f'Heel   {1e3*r["heel_n"]:.1f} mN   /   {1e6*r["inner_bend_m"]:.2f} µm']


def _card(group, grid):
    first = group[0][0]
    plate = first["plate"]
    model = SOURCES[first["label"] == "continued"][0]
    canvas, draw = _page(plate, first["mode"][-1], f"π0.5   /   {model}",
                         f"Progressive floor   /   {grid.capitalize()}   /   Left tool")
    for x, title in ((40, "Commands"), (412, "Inner slide (µm)"), (837, "Swept margin (µm)"),
                     (1200, "Matched solve"), (1570, "Replay end")):
        _text(draw, x, 130, title, 25, bold=True)
    end = max(rows[-1]["end_s"] for _, rows in group)

    def limits(field):
        values = [1e6*r[field] for _, rows in group for r in rows]
        return min(0, math.floor(min(values))), max(1, math.ceil(max(values)))

    slide, gap = limits("inner_m"), limits("margin_m")
    tracks = []
    for i, (item, rows) in enumerate(group):
        a, b = [168+round(708*j/len(group)) for j in (i, i+1)]
        y, h = (a+b)//2, min(98, (b-a)//2-18)
        draw.line((40, a, 1880, a), fill=LINE, width=2)
        name = item["variant"]
        _text(draw, 40, y-16, VARIANTS.get(name, CONTROLS.get(name, name)), 24, bold=True)
        phase = "aligned" if item["phase"] == "aligned" else "half shift"
        _text(draw, 40, y+16, f'{item["nodes"]}   /   {phase}   /   {6.25/item["factor"]:g} µs', 20, MUTED)
        tracks.append(_plot(draw, 412, y, h, rows, "end_s", "inner_m", end, slide, DEPTH))
        tracks.append(_plot(draw, 837, y, h, rows, "t_s", "margin_m", end, gap, LOAD))
        lines = _metrics(item)
        for j, text in enumerate(lines):
            _text(draw, 1200, y+25*(j-len(lines)//2), text, 20)
        outcome = item["outcome"]
        status = {"prefix": "Reached replan", "slide_limit": item["slide_stop"],
                  "plate_clearance": "Clearance stop"}.get(outcome, outcome)
        color = INK if outcome == "prefix" else INVALID if outcome.startswith("invalid_") else STOP
        _text(draw, 1570, y-16, status.replace("_", " ").capitalize(), 23, color, bold=True)
        _text(draw, 1570, y+16, f'{1000*item["elapsed_s"]:.4f} ms', 22, MUTED)
    for x in (412, 837):
        _text(draw, x, 897, "0 ms", 21, MUTED)
        _text(draw, x+320, 897, f"{1000*end:.4f} ms", 21, MUTED, right=True)
    draw.line((40, 922, 1880, 922), fill=LINE, width=2)
    note = ("Margin uses the smaller swept minimum minus the bend allowance. Zero alone does not establish contact."
            if plate == "B" else
            "Open pairs the command with inner slide position. Heel pairs load with inner blade deflection.")
    _text(draw, 40, 962, note, 25)
    _text(draw, 40, 1020, "Matched at the original handoff’s last solve. Slide motion uses solve end. Clearance and bend use solve start.", 23, MUTED)
    return canvas, tracks, end


def render_report(build, summary, traces):
    frames = build/"frames"
    frames.mkdir()
    count = 0
    for group in _groups(summary, traces):
        card, tracks, end = _card(group, summary["protocol"]["grid"])
        for j in range(210):
            path = frames/f"{count}.ppm"
            if j <= 120:
                _frame(card, tracks, j/120, end*(j/120)).save(path)
                previous = path
            else:
                os.link(previous, path)
            count += 1
    return count
