"""Review live, archived and fixed-speed approaches on the same clock."""

from bisect import bisect_right
from functools import lru_cache
import math
import os

from cloud.handoff_video import _exposure
from cloud.slide_video import BACKGROUND, SOURCES, STOP, _page, _verdict
from cloud.validation_video import INK, LINE, MUTED, _text


SIDES = (("left", "#5ce0bf"), ("right", "#84bbff"))
FIXED_SPEED = ("slow", "fixed", "fast", "dense")
SWAPS = ("base", "arms", "clips", "both")
LIFT = (("midpoint", "first", "recorded", "calibrated"),
        ("move_fixed", "grip_fixed", "move_first", "grip_first"))
MEASURED = (("A", "valid1", 1007), ("A", "valid2", 1008), ("B", "valid1", 2007))


def _clock(horizon):
    # The native tracker rounds on the original grid before subdivision.
    return [round(i/(30*6.25e-6))*6.25e-6 for i in range(horizon+1)]


def _groups(plate, items):
    modes = {"A": ("valid1", "valid2"), "B": ("valid1",)}.get(plate)
    if not items or len({c["case"] for c in items}) != len(items):
        raise ValueError("Expected distinct replan trials")
    groups = {}
    if any("lift" in c or c["horizon"] == 28 or any(c["variant"] in row for row in LIFT) for c in items):
        mode, seed = items[0]["mode"], items[0].get("seed")
        if ((plate, mode, seed) not in MEASURED or tuple(c["variant"] for c in items) not in LIFT
                or any(c["plate"] != plate or c["mode"] != mode or c.get("seed") != seed or c["live"]
                       or c["horizon"] != 28 or c["nodes"] != 96 or c.get("requests") != 0 or c["replan_count"]
                       or "lift" not in c or c["lift"]["passed"] and c["outcome"] != "prefix" for c in items)):
            raise ValueError("Expected four matched lift trials")
        groups[plate] = items
    elif plate == "AB":
        if (tuple((c["plate"], c["mode"], c.get("seed")) for c in items) != MEASURED
                or any(c["variant"] != "measured" or c["live"] or c["replan_count"] or c.get("requests")
                       or c["horizon"] != 16 or c["nodes"] != 96 or "baseline" in c
                       or c["title"] != f"Plate {c['plate']} · Start {c['mode'][-1]}" for c in items)):
            raise ValueError("Expected the three measured starts in A1, A2, B1 order")
        groups[plate] = items
    else:
        for c in items:
            if (not modes or c["plate"] != plate or c["mode"] not in modes or c["variant"] == "measured"
                    or c["horizon"] not in (12, 16)):
                raise ValueError("Unexpected replan start or horizon")
            groups.setdefault((c["mode"], c.get("baseline")), []).append(c)
    for group in groups.values():
        if len(group) > 4:
            raise ValueError("Too many replan panels")
        if any(c["variant"] in SWAPS or c.get("baseline") is not None for c in group):
            if (tuple(c["variant"] for c in group) != SWAPS or group[0].get("baseline") not in ("fixed", "repeat")
                    or len({c.get("seed") for c in group}) != 1
                    or any(c["live"] or c["replan_count"] or c["horizon"] != 16 or c["nodes"] != 96 for c in group)):
                raise ValueError("Unexpected arm and clip replay")
        if any(c["variant"] in FIXED_SPEED for c in group):
            if (tuple(c["variant"] for c in group) != FIXED_SPEED
                    or any(c["live"] or c["replan_count"] or c["horizon"] != 16
                           or c["nodes"] != (144 if c["variant"] == "dense" else 96) for c in group)):
                raise ValueError("Unexpected fixed-speed comparison")
        clock = _clock(group[0]["horizon"])
        for c in group:
            starts = c["frame_starts_s"]
            n = len(starts)
            times = [r["t_s"] for r in c["trace"]]
            if (c["horizon"] != len(clock)-1 or not 1 <= n < len(clock) or c["frames"] != n
                    or any(abs(t-u) > 1e-12 for t, u in zip(starts, clock)) or starts[0] != 0
                    or not starts[-1] < c["elapsed_s"] <= clock[n]+1e-12
                    or c["outcome"] == "prefix" and abs(c["elapsed_s"]-clock[-1]) > 1e-12
                    or c["live"] and c["variant"] != "script" and c["replan_count"] != (n-1)//4
                    or not times or times[0] != 0 or times[-1] >= c["elapsed_s"]
                    or not set(starts) <= set(times) or any(a >= b for a, b in zip(times, times[1:]))):
                raise ValueError("Mismatched camera, replan or solve clock")
            for prefix in ("left", "both"):
                if not 0 <= c[prefix+"_final_s"] <= c[prefix+"_longest_s"] <= c["elapsed_s"]+1e-9:
                    raise ValueError("Invalid consecutive load duration")
        yield group, clock


@lru_cache(maxsize=4)
def _camera(path, width):
    from PIL import Image

    with Image.open(path) as src:
        if src.size != (1280, 720) or src.mode != "RGB":
            raise ValueError("Expected the native four-camera mosaic")
        # Strip the native captions above both pairs of camera tiles.
        image = Image.new("RGB", (1280, 672))
        image.paste(src.crop((0, 24, 1280, 360)))
        image.paste(src.crop((0, 384, 1280, 720)), (0, 336))
        return image.resize((width, round(width*672/1280)), Image.Resampling.LANCZOS)


def _chart(draw, x, width, rows, end, span, top, updates):
    left, right = x+60, x+width-4
    lo, hi = span

    def u(time):
        return left+round((right-left)*time/end)

    def v(value):
        return 775-round((775-top)*(value-lo)/(hi-lo))

    for y in (lo, hi):
        _text(draw, left-9, v(y), str(y), 18, MUTED, right=True)
        draw.line((left, v(y), right, v(y)), fill=LINE, width=2)
    for event in updates:
        draw.line((u(event), top, u(event), 775), fill=LINE, width=2)
    _text(draw, left, 798, "0 ms", 18, MUTED)
    _text(draw, right, 798, f"{end*1000:.3f} ms", 18, MUTED, right=True)
    for i, (side, color) in enumerate(SIDES):
        key = side+"_margin_m"
        value = rows[-1][key]*1e6
        _text(draw, x+i*(width//2), top-34, f"{side.title()}   {value:.3f} µm", 20, color, bold=True)
        points = [(u(r["t_s"]), v(r[key]*1e6)) for r in rows]
        if len(points) > 1:
            draw.line(points, fill=color, width=3)
        a, b = points[-1]
        draw.ellipse((a-4, b-4, a+4, b+4), fill=color)


def _measured_page(title, timing):
    from PIL import Image, ImageDraw

    canvas = Image.new("RGB", (1920, 1080), BACKGROUND)
    draw = ImageDraw.Draw(canvas)
    _text(draw, 40, 46, title, 38, bold=True)
    _text(draw, 1880, 46, timing, 25, MUTED, right=True)
    draw.line((40, 88, 1880, 88), fill=LINE, width=2)
    return canvas, draw


def _lift_verdict(case):
    m = case["lift"]
    lost = [side for side in ("left", "right") if m[side+"_loss_step"] > 0]
    if case["outcome"] != "prefix":
        # A guard's rejected solve can show a loss before any accepted
        # interruption. It never counts toward the measured hold.
        if case["outcome"] == "grip_loss":
            row = case["trace"][-1]
            lost = [s for s in ("left", "right") if s in lost or
                    min(row[s+"_tip_n"], row[s+"_heel_n"]) <= 1e-7]
        label, color = _verdict(case)
        return (label + "  ·  " + " + ".join(lost) if lost else label), color
    if lost:
        return "Grip loss  ·  " + " + ".join(lost), STOP
    if m["passed"]:
        return "Retained", "#5ce0bf"
    if m["cross_step"] < 0:
        return "No loaded rise to 0.50 mm", STOP
    if max(m["slip_m"], m["hold_slip_m"]) > .0001:
        return "Slip exceeded 100 µm", STOP
    return "Incomplete hold", STOP


def _lift_metrics(draw, x, width, m, ended):
    tracked = ended and m["samples"] and m["node"] >= 0
    holding = tracked and m["hold_samples"]
    peak = f'{1000*m["peak_m"]:.3f}' if tracked else "—"
    held = f'{1000*m["held_m"]:.3f}' if holding else "—"
    slip = f'{1e6*m["slip_m"]:.2f}' if tracked and m["cross_step"] > 0 else "—"
    dwell = f'{1e6*m["hold_slip_m"]:.2f}' if holding else "—"
    duration = f'{1000*m["hold_s"]:.3f}' if holding else "—"
    for i, (key, value) in enumerate((("Peak / min hold (mm)", f"{peak} / {held}"),
                                     ("Slip from rise / hold (µm)", f"{slip} / {dwell}"),
                                     ("Final four-pad hold (ms)", duration))):
        _text(draw, x, 839+36*i, key, 19, MUTED)
        _text(draw, x+width, 839+36*i, value, 20, right=True)


def _frame(build, group, times, clock, span, t):
    item = group[0]
    lift = "lift" in item
    measured = item["variant"] == "measured"
    fixed = item["variant"] in FIXED_SPEED
    baseline = item.get("baseline")
    if lift:
        title = "Lift and retention"
        note = "Marks show the start of the 1.50 mm left lift sequence and the scored hold. The right arm stays in place."
    elif measured:
        title = "Plates A + B   /   Fixed speed from measured joints"
        note = "Each run starts from a calibrated reset on 96 nodes."
    elif baseline:
        title = "Arm and clip replay   /   96 nodes"
        note = ("Fixed uses 1.775 strides per target and a 270 µm clip setting." if baseline == "fixed" else
                "First repeats the initial reply at each update.")
    elif fixed:
        title = "Fixed-speed approach"
        note = "Speeds are in initial strides per target. The depth target is 17.73 strides."
    else:
        title = f"π0.5   /   {SOURCES[item['plate'] == 'A'][0]}"
        note = "Vertical marks indicate scheduled updates, including those beyond a stop."
    updates = (clock[16], clock[24]) if lift else () if fixed or baseline or measured else clock[4:-1:4]
    timing = f"Simulation   {1000*t:.4f} ms     ·     Cameras at 30 Hz"
    canvas, draw = (_measured_page(title, timing) if measured else
                    _page(item["plate"], item["mode"][-1], title, timing))
    width = min(760, (1840-24*(len(group)-1))//len(group))
    start = (1920-(width+24)*len(group)+24)//2
    for i, (c, grid) in enumerate(zip(group, times)):
        x = start+i*(width+24)
        frame, exposure, replans, ended = _exposure(c, t)
        if lift:
            source = "Seating" if exposure < clock[16] else "Left lift" if exposure < clock[24] else "Hold"
        elif baseline:
            base = "fixed" if baseline == "fixed" else "first"
            arms = "π0.5" if c["variant"] in ("arms", "both") else base
            clips = "π0.5" if c["variant"] in ("clips", "both") else base
            source = f"Arms {arms}   ·   Clips {clips}"
        elif measured:
            source = "Fixed controller   ·   No predictions"
        elif fixed:
            source = "No model input"
        elif c["variant"] == "script":
            source = "Scripted commands"
        elif c["live"]:
            source = f"Live replans   {replans} / {c['horizon']//4-1}"
        else:
            source = "Archived replies"
        _text(draw, x, 119, c["title"], min(27, int(width/(.76*max(1, len(c["title"]))))), bold=True)
        _text(draw, x, 154, source, 21, MUTED)
        _text(draw, x+width, 154, f"{1000*exposure:.4f} ms", 21, MUTED, right=True)
        canvas.paste(_camera(build/c["case"]/"frames"/f"{frame}.ppm", width), (x, 178))
        y = 204+round(width*672/1280)
        verdict, color = "Running", INK
        if lift and ended:
            verdict, color = _lift_verdict(c)
        elif ended:
            verdict, color = (f'{c["horizon"]} commands complete', INK) if c["outcome"] == "prefix" else _verdict(c)
        _text(draw, x, y, verdict, min(23, int(width/(.72*len(verdict)))), color, bold=True)
        _chart(draw, x, width, c["trace"][:bisect_right(grid, t)], clock[-1], span, y+71, updates)
        if lift:
            _lift_metrics(draw, x, width, c["lift"], ended)
            continue
        _text(draw, x, 838, "Load (ms)", 20, MUTED)
        for j, (prefix, caption) in enumerate((("left", "Left"), ("both", "Both arms"))):
            _text(draw, x, 875+36*j, caption, 21)
        for column, heading, field in ((.62, "Longest", "longest"), (1, "At end", "final")):
            right = x+round(width*column)
            _text(draw, right, 838, heading, 20, MUTED, right=True)
            for j, prefix in enumerate(("left", "both")):
                duration = f"{1000*c[prefix+'_'+field+'_s']:.4f}" if ended else "—"
                _text(draw, right, 875+36*j, duration, 22, right=True)
    draw.line((40, 947, 1880, 947), fill=LINE, width=2)
    if lift:
        caption = "Same calibrated reset. π0.5 uses recorded commands. First repeats the initial reply. No new predictions."
    elif measured:
        caption = "Each arm starts at its measured joint angles. Five training demonstrations per plate set the stride."
    elif baseline:
        caption = "π0.5 replays commands recorded during the live approach. All four runs use the same start without new predictions."
    else:
        caption = "Overhead and station views above both wrists. Each camera freezes at its final exposure."
    _text(draw, 40, 978, caption, 23)
    _text(draw, 40, 1016, "Lines show swept clearance by arm. "+note, 23, MUTED)
    rule = ("All pads >0.1 µN throughout. Ring rise ≥0.50 mm for ≥100 ms. Slip ≤100 µm from crossing and hold onset. Dashes mark missing data."
            if lift else "Load requires each pad on the indicated arm or arms to exceed 0.1 µN. Durations end at the last valid solve.")
    _text(draw, 40, 1054, rule, 23, MUTED)
    return canvas


def compose(build, plate, items):
    """Five seconds per comparison, then three seconds on the terminal views."""
    groups = list(_groups(plate, items))
    frames = build/"frames"
    frames.mkdir()
    count = 0
    for group, clock in groups:
        times = [[r["t_s"] for r in c["trace"]] for c in group]
        end = max(c["elapsed_s"] for c in group)
        values = [r[s+"_margin_m"]*1e6 for c in group for r in c["trace"] for s, _ in SIDES]
        span = min(0, math.floor(min(values))), max(1, math.ceil(max(values)))
        for j in range(151):
            t = end*j/150 if j < 150 else end
            path = frames/f"{count}.ppm"
            _frame(build, group, times, clock, span, t).save(path)
            count += 1
        for _ in range(89):
            os.link(path, frames/f"{count}.ppm")
            count += 1
    _camera.cache_clear()
    return count
