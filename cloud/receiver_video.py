"""Compare fixed and recorded receiver clips on the same arm paths."""

from bisect import bisect_right
from html import escape
import json
import math
import os

from cloud.handoff_video import _exposure
from cloud.offset_video import _times
from cloud.replan_video import MEASURED, SIDES, _camera, _chart, _clock, _lift_metrics, _lift_verdict
from cloud.slide_video import _page
from cloud.station_report import _policy, player
from cloud.validation_video import INK, LINE, MUTED, _text


TITLES = {"fixed": "Fixed speed · fixed right clip", "clip": "Fixed speed · recorded right clip",
          "arms": "Recorded arms · fixed right clip", "recorded": "Recorded arms · recorded right clip"}
CLOCK = _clock(28)


def _pairs(plate, results):
    cases = {c["variant"]: c for c in results}
    if len(results) != 4 or cases.keys() != TITLES.keys():
        raise ValueError("Expected both receiver clip schedules on both arm paths")
    mode, seed = cases["fixed"]["mode"], cases["fixed"]["seed"]
    if ((plate, mode, seed) not in MEASURED or any(
            (c["plate"], c["mode"], c["seed"]) != (plate, mode, seed)
            or c["case"] != c["variant"] or c["grid"] != mode or c["offset_um"] != -25
            or c["nodes"] != 96 or c["dt_s"] != 6.25e-6/16 or c["horizon"] != 28
            or c["live"] or c["requests"] or c["replan_count"]
            or "lift" not in c or c["lift"]["passed"] and c["outcome"] != "prefix" for c in results)):
        raise ValueError("Mismatched receiver clip controls")
    return [[cases["fixed"], cases["clip"]], [cases["arms"], cases["recorded"]]]


def _frame(build, pair, times, span, t):
    first = pair[0]
    canvas, draw = _page(first["plate"], first["mode"][-1], "Receiver clip   /   Plate X −25 µm",
                         f"Simulation   {1000*t:.4f} ms    ·    30 Hz")
    width = 848
    for x, c, grid in zip((88, 984), pair, times, strict=True):
        frame, exposure, _, ended = _exposure(c, t)
        _text(draw, x, 117, TITLES[c["variant"]], 26, bold=True)
        _text(draw, x+width, 117, f"Camera   {1000*exposure:.4f} ms", 21, MUTED, right=True)
        canvas.paste(_camera(build/c["case"]/"frames"/f"{frame}.ppm", width), (x, 143))
        rows = c["trace"][:bisect_right(grid, t)]
        if ended:
            status, color = _lift_verdict(c)
            detail = f'Final four-pad contact   {1000*c["both_final_s"]:.3f} ms'
        else:
            status = "Seating" if t < CLOCK[16] else "Picker lift" if t < CLOCK[24] else "Hold"
            color = INK
            detail = f"Command   {frame+1} / 28"
        _text(draw, x, 614, status, min(24, 675//len(status)), color, bold=True)
        _text(draw, x+width, 614, detail, 21, MUTED, right=True)
        _chart(draw, x, width, rows, CLOCK[-1], span, 686, (CLOCK[16], CLOCK[24]))
        for k, label in ((16, "Lift"), (24, "Hold")):
            _text(draw, x+60+round((width-64)*CLOCK[k]/CLOCK[-1]), 798, label, 18, MUTED, right=True)
        _lift_metrics(draw, x, width, c["lift"], ended)
    draw.line((40, 947, 1880, 947), fill=LINE, width=2)
    _text(draw, 40, 978, "Only the right clip schedule changes within each pair. The left clip follows its fixed schedule in all four trials.", 23)
    _text(draw, 40, 1016, "Recorded commands come from π0.5. No new predictions. Both approaches use the same 1.50 mm picker lift.", 23, MUTED)
    _text(draw, 40, 1054, "Lines show minimum swept clearance by arm. Cameras freeze at each stop. Dashes mark unavailable measurements.", 23, MUTED)
    return canvas


def compose(build, plate, results):
    """Three seconds of motion and two seconds on the result for each pair."""
    pairs = _pairs(plate, results)
    times = [[_times(c, CLOCK) for c in pair] for pair in pairs]
    values = [r[s+"_margin_m"]*1e6 for c in results for r in c["trace"] for s, _ in SIDES]
    span = min(0, math.floor(min(values))), max(1, math.ceil(max(values)))
    frames = build/"frames"
    frames.mkdir()
    count = 0
    try:
        for pair, grid in zip(pairs, times, strict=True):
            for j in range(91):
                t = CLOCK[-1]*j/90 if j < 90 else CLOCK[-1]
                path = frames/f"{count}.ppm"
                _frame(build, pair, grid, span, t).save(path)
                count += 1
            for _ in range(59):
                os.link(path, frames/f"{count}.ppm")
                count += 1
    finally:
        _camera.cache_clear()
    return count


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    pairs = _pairs(data["plate"], data["results"])
    rows = []
    for pair in pairs:
        for c in pair:
            s, terminal = c["lift"], c["terminal"]
            tracked = s["node"] >= 0 and s["samples"]
            held = tracked and s["hold_samples"]
            status, _ = _lift_verdict(dict(c, trace=[terminal]))
            values = [TITLES[c["variant"]], status, f'{1000*c["elapsed_s"]:.4f}',
                      *(f'{1e6*terminal[side+"_margin_m"]:.6g}' for side, _ in SIDES),
                      f'{1000*c["both_final_s"]:.3f}', f'{1e6*s["peak_m"]:.2f}' if tracked else "—",
                      f'{1e6*s["held_m"]:.2f}' if held else "—",
                      f'{1e6*s["slip_m"]:.3f}' if tracked and s["cross_step"] > 0 else "—",
                      f'{1e6*s["hold_slip_m"]:.3f}' if held else "—", f'{1000*s["hold_s"]:.3f}' if held else "—"]
            rows.append("<tr>"+"".join(f"<td>{escape(v)}</td>" for v in values)+"</tr>")
    title = f'Receiver clip on {data["plate"]}{pairs[0][0]["mode"][-1]} at −25 µm along X'
    policy = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{policy}
<title>{title}</title><style>body{{font:16px system-ui;max-width:1200px;margin:2em auto;color:#18384a}}
video,table{{width:100%}}div{{overflow:auto}}table{{border-collapse:collapse;font-variant-numeric:tabular-nums}}
td,th{{text-align:right;padding:7px;border-bottom:1px solid #ccd9dd}}tr:nth-child(even){{background:#edf6f6}}
</style><h1>{title}</h1><p>Only the right clip schedule changes within each pair.
The first pair uses fixed arm speeds. The second pair replays recorded arm targets.
The left clip follows the fixed schedule throughout. Recorded commands come from π0.5. No new predictions.</p>
{player(run.name, tag)}<div><table><tr><th>Seating commands</th><th>Result</th><th>End (ms)</th>
<th>Left (µm)</th><th>Right (µm)</th><th>Final contact (ms)</th><th>Peak (µm)</th><th>Min hold (µm)</th>
<th>Slip (µm)</th><th>Hold slip (µm)</th><th>Hold (ms)</th></tr>{"".join(rows)}</table></div>
<p>Left and right show minimum swept clearance. Final contact measures uninterrupted four-pad load through the last accepted solve.
The scripted lift raises the picker target 1.50 mm. Slip starts at the first loaded 500 µm crossing.
Hold slip starts at the scheduled hold. Dashes indicate unavailable measurements.</p></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
