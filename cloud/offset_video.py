"""Pair fixed and live approaches at each plate offset on a common clock."""

from bisect import bisect_right
from html import escape
import json
import math
import os

from cloud.handoff_video import _exposure
from cloud.replan_video import MEASURED, SIDES, _camera, _chart, _clock, _lift_metrics, _lift_verdict
from cloud.slide_video import _page
from cloud.station_report import _policy, player
from cloud.validation_video import INK, LINE, MUTED, _text


OFFSETS = (-25, 0, 25)
TITLES = {"fixed": "Fixed speed", "live": "Live π0.5"}
FIXED_PICKER = ("During seating, π0.5 drives both arms and the right clip. The left clip follows the fixed schedule. "
                "Both use the same 1.50 mm lift.")
FIXED_CLIPS = ("Live π0.5 sets bounded arm speeds during seating only. Both approaches use fixed schedules for both clips "
               "and the same 1.50 mm lift.")


def _fixed_clips(row):
    picker = row.get("picker_schedule") == "fixed"
    receiver = row.get("receiver_schedule") == "fixed"
    if receiver and not picker:
        raise ValueError("Unexpected receiver-only schedule")
    return "both" if receiver else "left" if picker else "none"


def _alignment_pairs(plate, results, variants):
    if len(results) not in (2, 6) or len({c["case"] for c in results}) != len(results):
        raise ValueError("Expected distinct paired approaches")
    mode, seed = results[0]["mode"], results[0]["seed"]
    if (plate, mode, seed) not in MEASURED:
        raise ValueError("Unknown alignment start")
    pairs = {}
    for c in results:
        offset, key = c["offset_um"], c["variant"]
        if (type(offset) is not int or offset not in OFFSETS or key not in variants
                or (c["plate"], c["mode"], c["seed"]) != (plate, mode, seed)
                or c["nodes"] != 96 or c["horizon"] != 28 or c["live"] != (key == "live")
                or c["lift"]["passed"] and c["outcome"] != "prefix"):
            raise ValueError("Mismatched plate offset or controller")
        pairs.setdefault(offset, {})[key] = c
    if len(pairs)*2 != len(results) or any(p.keys() != set(variants) for p in pairs.values()):
        raise ValueError("Missing paired approach")
    return [[pairs[d][key] for key in variants] for d in sorted(pairs)]


def _pairs(plate, results):
    pairs = _alignment_pairs(plate, results, TITLES)
    if len({_fixed_clips(live) for _, live in pairs}) != 1:
        raise ValueError("Mixed clip schedules")
    return pairs


def _times(c, clock):
    n = c["frames"]
    starts = c["frame_starts_s"]
    times = [r["t_s"] for r in c["trace"]]
    calls = min(4, (n+3)//4) if c["live"] else 0
    if (not 1 <= n <= 28 or len(starts) != n or starts[0] != 0
            or any(abs(t-u) > 1e-12 for t, u in zip(starts, clock))
            or not starts[-1] < c["elapsed_s"] <= clock[n]+1e-12
            or c["outcome"] == "prefix" and abs(c["elapsed_s"]-clock[-1]) > 1e-12
            or (c["requests"], c["replan_count"]) != (calls, max(0, calls-1))
            or not times or times[0] != 0 or times[-1] >= c["elapsed_s"]
            or not set(starts) <= set(times) or any(a >= b for a, b in zip(times, times[1:]))):
        raise ValueError("Inconsistent camera, prediction or solve clock")
    return times


def _shift(offset):
    return f"{offset:+d} µm" if offset else "0 µm"


def _frame(build, pair, times, clock, span, t):
    fixed = _fixed_clips(pair[1])
    def label(c, replans):
        source = f"Replies   {min(4, replans+1)} / 4" if c["live"] else "No model input"
        if c["live"] and fixed != "none":
            source = ("Both clips fixed" if fixed == "both" else "Fixed left clip")+"   ·   "+source
        return TITLES[c["variant"]], source
    caption = (FIXED_CLIPS if fixed == "both" else FIXED_PICKER if fixed == "left" else
               "Same starting joints and first two arm targets. Live updates end after seating. Both use the same 1.50 mm picker lift.")
    return _draw_frame(build, pair, times, clock, span, t, label, caption)


def _draw_frame(build, pair, times, clock, span, t, labels, caption):
    c = pair[0]
    canvas, draw = _page(c["plate"], c["mode"][-1], "Alignment",
                         f"Simulation   {1000*t:.4f} ms    ·    30 Hz")
    _text(draw, 805, 46, "Plate X", 24, MUTED)
    for i, offset in enumerate(OFFSETS):
        x = 918+i*142
        selected = c["offset_um"] == offset
        if selected:
            draw.rounded_rectangle((x-14, 19, x+106, 73), radius=9, fill=LINE)
        _text(draw, x, 46, _shift(offset), 25, "#5ce0bf" if selected else MUTED, bold=selected)

    width = 848
    for x, c, grid in zip((88, 984), pair, times, strict=True):
        frame, exposure, replans, ended = _exposure(c, t)
        title, source = labels(c, replans)
        _text(draw, x, 117, title, 28, bold=True)
        _text(draw, x+230, 117, source, 22, MUTED)
        _text(draw, x+width, 117, f"Camera   {1000*exposure:.4f} ms", 21, MUTED, right=True)
        canvas.paste(_camera(build/c["case"]/"frames"/f"{frame}.ppm", width), (x, 143))
        rows = c["trace"][:bisect_right(grid, t)]
        if ended:
            status, color = _lift_verdict(c)
            grip = f'Final four-pad contact   {1000*c["both_final_s"]:.3f} ms'
        else:
            status = "Seating" if t < clock[16] else "Picker lift" if t < clock[24] else "Hold"
            color = INK
            pads = [sum(rows[-1][s+"_"+k+"_n"] > 1e-7 for k in ("tip", "heel")) for s, _ in SIDES]
            grip = f"Loaded pads   L {pads[0]}/2    R {pads[1]}/2"
        _text(draw, x, 614, status, min(24, 675//len(status)), color, bold=True)
        _text(draw, x+width, 614, grip, 21, MUTED, right=True)
        _chart(draw, x, width, rows, clock[-1], span, 686, (clock[16], clock[24]))
        for k, label in ((16, "Lift"), (24, "Hold")):
            _text(draw, x+60+round((width-64)*clock[k]/clock[-1]), 798, label, 18, MUTED, right=True)
        _lift_metrics(draw, x, width, c["lift"], ended)
    draw.line((40, 947, 1880, 947), fill=LINE, width=2)
    _text(draw, 40, 978, caption, 23)
    _text(draw, 40, 1016, "Lines show minimum swept clearance by arm. Cameras freeze at each stop. Dashes mark unavailable measurements.", 23, MUTED)
    _text(draw, 40, 1054, "Retention requires all four pads above 0.1 µN, rise ≥0.50 mm for ≥100 ms and slip ≤100 µm from crossing and hold start.", 23, MUTED)
    return canvas


def compose(build, plate, results):
    return _compose_pairs(build, _pairs(plate, results), _frame)


def _compose_pairs(build, pairs, frame):
    """Allow five seconds per pair, or eight for a single comparison."""
    clock = _clock(28)
    times = [[_times(c, clock) for c in pair] for pair in pairs]
    margins = [r[s+"_margin_m"]*1e6 for pair in pairs for c in pair for r in c["trace"] for s, _ in SIDES]
    span = min(0, math.floor(min(margins))), max(1, math.ceil(max(margins)))
    frames = build/"frames"
    frames.mkdir()
    count = 0
    motion, total = (90, 150) if len(pairs) == 3 else (150, 240)
    try:
        for pair, grid in zip(pairs, times, strict=True):
            end = max(c["elapsed_s"] for c in pair)
            for j in range(total):
                path = frames/f"{count}.ppm"
                if j <= motion:
                    t = end*j/motion if j < motion else end
                    frame(build, pair, grid, clock, span, t).save(path)
                    last = path
                else:
                    os.link(last, path)
                count += 1
    finally:
        _camera.cache_clear()
    return count


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    pairs = _pairs(data["plate"], data["results"])
    fixed = _fixed_clips(pairs[0][1])
    if (("protocol" in data and _fixed_clips(data["protocol"]) != fixed)
            or data.get("experiment") == "livearms" and fixed != "both"):
        raise ValueError("Clip schedules disagree with the report protocol")
    suffix = {"both": " · arms only", "left": " · fixed left clip", "none": ""}[fixed]
    def columns(c):
        return [TITLES[c["variant"]]+(suffix if c["live"] else ""), c["requests"]]

    c = data["results"][0]
    title = f'Plate alignment on {c["plate"]}{c["mode"][-1]}'
    if fixed == "both":
        title += " with both clip schedules fixed"
    elif fixed == "left":
        title += " with a fixed left clip schedule"
    note = (FIXED_CLIPS if fixed == "both" else FIXED_PICKER if fixed == "left" else
            "Only the live approach queries π0.5 during seating. Both use the same 1.50 mm lift.")
    _write_report(run, tag, pairs, title, "Fixed speed uses no model input. "+note, ("Approach", "Replies"), columns)


def _write_report(run, tag, pairs, title, note, headings, columns, *,
                  opening="The arms start at the same joints and share the first two arm targets."):
    headers = "".join(f"<th>{escape(h)}</th>" for h in headings)
    rows = []
    for pair in pairs:
        for c in pair:
            s, terminal = c["lift"], c["terminal"]
            tracked = s["node"] >= 0 and s["samples"]
            held = tracked and s["hold_samples"]
            status, _ = _lift_verdict(dict(c, trace=[terminal]))
            values = [_shift(c["offset_um"]), *columns(c), status,
                      f'{1000*c["elapsed_s"]:.4f}', *(f'{1e6*terminal[k+"_margin_m"]:.3f}' for k, _ in SIDES),
                      f'{1000*c["both_final_s"]:.3f}', f'{1e6*s["peak_m"]:.2f}' if tracked else "—",
                      f'{1e6*s["held_m"]:.2f}' if held else "—",
                      f'{1e6*s["slip_m"]:.3f}' if tracked and s["cross_step"] > 0 else "—",
                      f'{1e6*s["hold_slip_m"]:.3f}' if held else "—", f'{1000*s["hold_s"]:.3f}' if held else "—"]
            rows.append("<tr>"+"".join(f"<td>{escape(str(v))}</td>" for v in values)+"</tr>")
    policy = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{policy}
<title>{title}</title><style>body{{font:16px system-ui;max-width:1240px;margin:2em auto;color:#18384a}}
video,table{{width:100%}}div{{overflow:auto}}table{{border-collapse:collapse;font-variant-numeric:tabular-nums}}
td,th{{text-align:right;padding:7px;border-bottom:1px solid #ccd9dd}}tr:nth-child(even){{background:#edf6f6}}
</style><h1>{title}</h1><p>The plate shifts along X. {escape(opening)}
{escape(note)}</p>
{player(run.name, tag)}<div><table><tr><th>Plate X</th>{headers}<th>Result</th>
<th>End (ms)</th><th>Left (µm)</th><th>Right (µm)</th><th>Final contact (ms)</th><th>Peak (µm)</th>
<th>Min hold (µm)</th><th>Slip (µm)</th><th>Hold slip (µm)</th><th>Hold (ms)</th></tr>{"".join(rows)}</table></div>
<p>Left and right show minimum swept clearance. Final contact measures uninterrupted four-pad load through the last accepted solve.
Slip starts at the first loaded 500 µm crossing. Hold slip starts at the scheduled hold. Dashes indicate unavailable measurements.</p></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
