"""Compare saved seating commands on B1 at a +25 µm plate offset."""

from bisect import bisect_right
from html import escape
import json
import math
import os

from cloud.handoff_video import _exposure
from cloud.replan_video import SIDES, _camera, _clock
from cloud.slide_video import STOP, _page, _verdict
from cloud.station_report import _policy, player
from cloud.validation_video import INK, LINE, MUTED, _text


TITLES = {"fixed": "Fixed arms + fixed clips", "arms": "Recorded arms + fixed clips",
          "clips": "Fixed arms + recorded clips", "live": "Recorded arms + recorded clips",
          "slow": "Picker step of 1.70 strides", "middle": "Picker step of 1.775 strides",
          "left": "Fixed left clip only", "right": "Fixed right clip only"}
GROUPS = {"core": ("fixed", "arms", "clips", "live"), "speed": ("slow", "middle", "left", "right")}
CLOCK = _clock(8)


def _pairs(plate, results):
    if plate != "B" or len(results) != 4 or len({c["case"] for c in results}) != 4:
        raise ValueError("Expected four B1 comparisons")
    grid, factor = results[0]["grid"], results[0]["factor"]
    variants = next((v for group, v in GROUPS.items() if grid == group+str(factor)), None)
    cases = {c["variant"]: c for c in results}
    if (factor not in (16, 32) or not variants or set(cases) != set(variants)
            or any((c["plate"], c["mode"], c["seed"], c["offset_um"]) != ("B", "valid1", 2007, 25)
                   or c["factor"] != factor or c["grid"] != grid or c["nodes"] != 96 or c["horizon"] != 8
                   or c["live"] or c["requests"] or c["replan_count"] or "lift" in c for c in results)):
        raise ValueError("Mismatched isolation controls")
    return [[cases[v] for v in variants[i:i+2]] for i in (0, 2)]


def _times(c):
    n, starts = c["frames"], c["frame_starts_s"]
    times = [r["t_s"] for r in c["trace"]]
    if (not 1 <= n <= 8 or len(starts) != n or starts[0] != 0 or c["dt_s"] != 6.25e-6/c["factor"]
            or any(abs(t-u) > 1e-12 for t, u in zip(starts, CLOCK))
            or not starts[-1] < c["elapsed_s"] <= CLOCK[n]+1e-12
            or c["outcome"] == "prefix" and abs(c["elapsed_s"]-CLOCK[-1]) > 1e-12
            or not times or times[0] != 0 or abs(times[-1]+c["dt_s"]-c["elapsed_s"]) > 1e-12
            or not set(starts) <= set(times) or any(a >= b for a, b in zip(times, times[1:]))):
        raise ValueError("Inconsistent isolation clocks")
    return times


def _um(m):
    # Preserve a guard just below zero, even on the finer grid.
    value = m*1e6
    return f"{value:.4g}" if 0 < abs(value) < .001 else f"{value:.4f}"


def _measure(row):
    tip, shaft, bend = (row["left_"+k+"_m"] for k in ("tip_min", "shaft_min", "allowance"))
    return tip, shaft, bend, shaft-bend


def _status(c):
    if c["outcome"] == "prefix":
        return "Eight commands clear", INK
    if c["outcome"] == "plate_clearance":
        return "Plate clearance stop", STOP
    return _verdict(c)


def _chart(draw, x, rows, span):
    lo, hi = span
    def u(t):
        return x+63+round(780*t/CLOCK[-1])
    def v(y):
        return 773-round(92*(y-lo)/(hi-lo))
    for y in (lo, hi):
        _text(draw, x+54, v(y), str(y), 18, MUTED, right=True)
        draw.line((u(0), v(y), u(CLOCK[-1]), v(y)), fill=LINE, width=2)
    draw.line((u(CLOCK[4]), 681, u(CLOCK[4]), 773), fill=LINE, width=2)
    _text(draw, u(0), 798, "0 ms", 18, MUTED)
    _text(draw, u(CLOCK[4])-60, 798, "Second chunk", 18, MUTED)
    _text(draw, u(CLOCK[-1]), 798, f"{1000*CLOCK[-1]:.3f} ms", 18, MUTED, right=True)
    for i, (side, color) in enumerate(SIDES):
        key = side+"_margin_m"
        _text(draw, x+424*i, 650, f"{side.title()} margin   {_um(rows[-1][key])} µm", 22, color, bold=True)
        points = [(u(r["t_s"]), v(1e6*r[key])) for r in rows]
        if len(points) > 1:
            draw.line(points, fill=color, width=3)
        a, b = points[-1]
        draw.ellipse((a-4, b-4, a+4, b+4), fill=color)


def _frame(build, pair, times, span, t):
    first = pair[0]
    note = f'Step   {6.25/first["factor"]} µs     ·     Simulation   {1000*t:.4f} ms'
    canvas, draw = _page("B", "1", "Plate X   +25 µm", note)
    for x, c, grid in zip((88, 984), pair, times, strict=True):
        frame, exposure, _, ended = _exposure(c, t)
        _text(draw, x, 117, TITLES[c["variant"]], 28, bold=True)
        _text(draw, x+848, 117, f"Camera   {1000*exposure:.4f} ms", 21, MUTED, right=True)
        canvas.paste(_camera(build/c["case"]/"frames"/f"{frame}.ppm", 848), (x, 143))
        status, color = _status(c) if ended else ("Approach", INK)
        _text(draw, x, 614, status, 23, color, bold=True)
        _text(draw, x+848, 614, f"Command   {min(frame+1, c['frames'])} / 8", 21, MUTED, right=True)
        rows = c["trace"][:bisect_right(grid, t)]
        _chart(draw, x, rows, span)
        labels = ("Left tip gap", "Left shaft gap", "Bend allowance", "Shaft margin")
        for i, (label, value) in enumerate(zip(labels, _measure(rows[-1]), strict=True)):
            j = x+i*216
            _text(draw, j, 851, label, 21, MUTED)
            _text(draw, j, 897, _um(value)+" µm", 23, STOP if value <= 0 else INK, bold=True)
    draw.line((40, 947, 1880, 947), fill=LINE, width=2)
    caption = {"fixed": "Both use fixed clip commands. Only the arm commands change.",
               "clips": "Both use recorded clip commands. Only the arm commands change.",
               "slow": "Change the picker step at target 2, then keep the recorded speeds. The receiver and both clips follow the recording.",
               "left": "Both arms follow the recording. Only the named clip switches to the fixed schedule."}
    _text(draw, 40, 978, caption[first["variant"]], 23)
    _text(draw, 40, 1016, "Lines show the smaller swept tip or shaft gap minus the bend allowance. A nonpositive margin stops the approach.", 23, MUTED)
    _text(draw, 40, 1054, "Recorded commands come from π0.5. No new predictions or lift. The cameras freeze at each stop.", 23, MUTED)
    return canvas


def compose(build, plate, results):
    """Use three seconds of motion and two seconds of stills per pair at 30 Hz."""
    pairs = _pairs(plate, results)
    times = [[_times(c) for c in pair] for pair in pairs]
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
            r = c["terminal"]
            values = [TITLES[c["variant"]], _status(c)[0], f'{1000*c["elapsed_s"]:.6f}',
                      *map(_um, _measure(r)), _um(r["left_margin_m"]), _um(r["right_margin_m"])]
            rows.append("<tr>"+"".join(f"<td>{escape(v)}</td>" for v in values)+"</tr>")
    first = pairs[0][0]
    note = ("The first pair uses fixed clips. The second pair uses recorded clips."
            if first["variant"] == "fixed" else
            "The first pair changes the picker step at target 2 and keeps the later speeds. "
            "The second pair changes one clip at a time. All other channels follow the recording.")
    policy = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{policy}
<title>B1 clearance at +25 µm</title><style>body{{font:16px system-ui;max-width:1200px;margin:2em auto;color:#18384a}}
video,table{{width:100%}}div{{overflow:auto}}table{{border-collapse:collapse;font-variant-numeric:tabular-nums}}
td,th{{text-align:right;padding:8px;border-bottom:1px solid #ccd9dd}}tr:nth-child(even){{background:#edf6f6}}
</style><h1>B1 clearance at +25 µm along X</h1><p>{note} Integration step {6.25/first["factor"]} µs.
Recorded commands come from π0.5. No new predictions or lift.</p>
{player(run.name, tag)}<div><table><tr><th>Approach</th><th>Result</th><th>End (ms)</th>
<th>Left tip</th><th>Left shaft</th><th>Left bend allowance</th><th>Left shaft margin</th>
<th>Left margin</th><th>Right margin</th></tr>{"".join(rows)}</table></div>
<p>All gaps, allowances and margins are in µm. Shaft margin subtracts bend allowance from the minimum swept shaft gap.
Each arm’s guard uses the smaller of its tip and shaft gaps. A nonpositive margin stops the approach.</p></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
