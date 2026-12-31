"""Compare the script, unmodified policy and two-target handoff on one clock."""

from bisect import bisect_right
import math
import os
from pathlib import Path

from cloud.slide_video import SOURCES, _page, _verdict, _views
from cloud.validation_video import INK, LINE, MUTED, _text


PANELS = (("Script", INK), ("Policy", "#84bbff"), ("Handoff", "#5ce0bf"))


def _groups(cases, *, combined=False):
    by_key = {(c.get("plate") if combined else None, c["mode"], c["label"], c["variant"]): c for c in cases}
    # The refinement includes only affected pairs. Two adapters at the same
    # start share a script, but starts on different plates never do.
    pairs = [(plate, mode, label) for plate in (("A", "B") if combined else (None,))
             for mode in ("valid1", "valid2") for label in ("one", "continued")
             if not combined or (plate, mode, label, "control") in by_key]
    expected = 2*len(pairs)+len({(plate, mode) for plate, mode, _ in pairs})
    if (not 1 <= len(pairs) <= 4
            or not len(by_key) == len(cases) == len({c["case"] for c in cases}) == expected):
        raise ValueError("Expected unique paired trials and one script per start")
    for plate, mode, label in pairs:
        script = by_key.get((plate, mode, "script", "script"))
        if not script or script["outcome"] != "prefix" or len(script["frame_starts_s"]) != 16:
            raise ValueError("Missing 16-command reference")
        clock = [*script["frame_starts_s"], script["elapsed_s"]]
        if clock[0] != 0 or any(not a < b for a, b in zip(clock, clock[1:])):
            raise ValueError("Invalid reference clock")
        group = [script]
        for variant in ("control", "handoff"):
            case = by_key.get((plate, mode, label, variant))
            if not case:
                raise ValueError("Missing paired policy run")
            starts = case["frame_starts_s"]
            n = len(starts)
            times = [r["t_s"] for r in case["trace"]]
            if (not 1 <= n <= 16 or starts != clock[:n] or not clock[n-1] < case["elapsed_s"] <= clock[n]
                    or not set(starts) <= set(times) or times[0] != 0 or times[-1] >= case["elapsed_s"]
                    or any(a >= b for a, b in zip(times, times[1:]))
                    or case["outcome"] == "prefix" and case["elapsed_s"] != clock[-1]):
                raise ValueError("Unmatched camera or solve clock")
            group.append(case)
        yield group


def _exposure(case, t):
    starts = case["frame_starts_s"]
    # A terminal capture is an extra frame, never a new policy call.
    ended = t >= case["elapsed_s"]
    frame = len(starts) if ended else bisect_right(starts, t)-1
    return frame, case["elapsed_s"] if ended else starts[frame], min(frame, len(starts)-1)//4, ended


def _panel(canvas, draw, x, build, case, title, accent, t):
    frame, time, replans, ended = _exposure(case, t)
    _text(draw, x, 129, title, 32, accent, bold=True)
    _text(draw, x+596, 129, f"{1000*time:.4f} ms", 26, MUTED, right=True)
    canvas.paste(_views(build/case["case"]/"frames"/f"{frame}.ppm")[0], (x, 164))
    if case["variant"] == "script":
        _text(draw, x, 518, "Verified reference", 27, bold=True)
        _text(draw, x, 561, "Both arms and grippers follow the script.", 23, MUTED)
        return
    verdict, color = "Running", accent
    if ended:
        verdict, color = ("16 commands complete", INK) if case["outcome"] == "prefix" else _verdict(case)
    _text(draw, x, 518, verdict, 26, color, bold=True)
    detail = case["guard_pair"] if ended else "none"
    _text(draw, x, 561, f"Replans   {replans} / 3", 23, MUTED)
    if detail != "none":
        _text(draw, x+596, 561, detail.replace("_", " "), 21, MUTED, right=True)
    elif ended:
        _text(draw, x+596, 561, "Final frame", 23, MUTED, right=True)


def _graph(draw, x, side, group, times, t, end, span):
    unit, suffix = (1000, "mm") if span >= 2000 else (1, "µm")
    left, right = x+86, x+897
    bottom = 872
    _text(draw, x, 693, side.title()+" arm", 28, bold=True)
    for y, label in ((734, f"{span/unit:g}"), (bottom, "0")):
        _text(draw, left-16, y, label, 22, MUTED, right=True)
        draw.line((left, y, right, y), fill=LINE, width=2)
    _text(draw, left, 904, "0 ms", 22, MUTED)
    _text(draw, right, 904, f"{end*1000:.3f} ms", 22, MUTED, right=True)
    for event in group[0]["frame_starts_s"][4::4]:
        if event <= end:
            u = left+round((right-left)*event/end)
            draw.line((u, 734, u, bottom), fill=LINE, width=2)
    for i, (case, grid, (_, color)) in enumerate(zip(group[1:], times, PANELS[1:])):
        rows = case["trace"][:bisect_right(grid, t)]
        key = side+"_d_um"
        _text(draw, x+580+317*i, 693, f"{rows[-1][key]/unit:,.3f} {suffix}", 26, color, right=True, bold=True)
        points = [(left+round((right-left)*r["t_s"]/end), bottom-round(138*r[key]/span)) for r in rows]
        if len(points) > 1:
            draw.line(points, fill=color, width=4)
        u, v = points[-1]
        draw.ellipse((u-5, v-5, u+5, v+5), fill=color)


def _frame(build, plate, group, times, t, end, span, after_first):
    model = SOURCES[group[1]["label"] == "continued"][0]
    note = f"Simulation   {t*1000:.3f} ms"
    if after_first == 4:
        model += "   /   Finer step"
    else:
        note = "Camera times above each view      ·      "+note
    canvas, draw = _page(plate, group[0]["mode"][-1], f"π0.5   /   {model}", note)
    for i, (case, (title, accent)) in enumerate(zip(group, PANELS)):
        _panel(canvas, draw, 40+622*i, build, case, title, accent, t)
    draw.line((40, 599, 1880, 599), fill=LINE, width=2)
    _text(draw, 40, 638, "Jaw midpoint distance from the script", 30, bold=True)
    _text(draw, 1880, 638, "Each trace ends at the start of its last solve.", 24, MUTED, right=True)
    for i, side in enumerate(("left", "right")):
        _graph(draw, 40+932*i, side, group, times, t, end, span)
    draw.line((40, 942, 1880, 942), fill=LINE, width=2)
    _text(draw, 40, 985, "Handoff uses two scripted arm targets. π0.5 supplies all later targets and both grippers from reset.", 27)
    schedule = "   /   ".join(f"{1000*s:.3f}" for s in group[0]["frame_starts_s"][4::4])
    _text(draw, 40, 1032, f"Scheduled replans at {schedule} ms. Camera views freeze at the end of each run.", 25, MUTED)
    return canvas


def compose(build: Path, plate: str, cases: list[dict], *, after_first=1) -> int:
    """Show each pair at 30 fps, holding the last policy endpoint for three seconds."""
    combined = plate == "AB" and after_first == 4
    if not combined and plate not in ("A", "B"):
        raise ValueError("Expected a development plate")
    groups = list(_groups(cases, combined=combined))
    frames = build/"frames"
    frames.mkdir()
    count = 0
    for group in groups:
        fixture = group[0]["plate"] if combined else plate
        times = [[r["t_s"] for r in c["trace"]] for c in group[1:]]
        end = max(c["elapsed_s"] for c in group[1:])
        peak = max(max(r["left_d_um"], r["right_d_um"]) for c in group[1:] for r in c["trace"])
        decade = 10**math.floor(math.log10(max(peak, 1)))
        span = math.ceil(max(peak, 1)/decade)*decade
        for j in range(91):
            t = end*j/90 if j < 90 else end
            path = frames/f"{count}.ppm"
            _frame(build, fixture, group, times, t, end, span, after_first).save(path)
            copies = 90 if j == 90 else 1
            for k in range(1, copies):
                os.link(path, frames/f"{count+k}.ppm")
            count += copies
    _views.cache_clear()
    return count
