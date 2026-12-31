"""Display matched clip swaps from the native camera frames and slide traces."""

from bisect import bisect_right
from functools import lru_cache
import os
from pathlib import Path

from cloud.validation_video import INK, LINE, MUTED, _text


BACKGROUND = "#0d1b23"
SOURCES = (("1 update", "#84bbff"), ("49 updates", "#5ce0bf"))
SLIDES = ("left_outer", "left_inner", "right_outer", "right_inner")
STOP, INVALID = "#ffc37f", "#ff9b94"


def _verdict(case):
    outcome = case["outcome"]
    if outcome == "prefix":
        return "Four commands complete", INK
    if outcome.startswith("invalid_"):
        return "Invalid simulation  /  " + outcome[8:].replace("_", " "), INVALID
    if outcome == "slide_limit" and case["slide_stop"] != "none":
        return "Slide limit  /  " + case["slide_stop"].replace("_", " "), STOP
    if outcome == "rigid_contact":
        parts = case["guard_pair"].split(" / ")
        if any(p.startswith("rim_") for p in parts):
            return "Rim contact", STOP
        if any(p.startswith("left_") for p in parts) and any(p.startswith("right_") for p in parts):
            return "Contact between arms", STOP
    return outcome.replace("_", " ").capitalize(), STOP


def _page(plate, start, title, note):
    from PIL import Image, ImageDraw

    canvas = Image.new("RGB", (1920, 1080), BACKGROUND)
    draw = ImageDraw.Draw(canvas)
    _text(draw, 40, 46, f"Plate {plate}   /   Start {start}   /   {title}", 38, bold=True)
    _text(draw, 1880, 46, note, 25, MUTED, right=True)
    draw.line((40, 88, 1880, 88), fill=LINE, width=2)
    return canvas, draw


def _matrix(plate, start, cases):
    canvas, draw = _page(plate, start, "All eight command swaps", "First four commands   ·   30 Hz")
    positions = (68, 364, 660, 972)
    for x, title in zip(positions, ("Arm source", "Left clip", "Right clip", "Outcome")):
        _text(draw, x, 154, title, 28, MUTED)
    _text(draw, 1850, 154, "Time (ms)", 28, MUTED, right=True)
    for i, case in enumerate(cases):
        y = 234 + i*92
        if not i % 2:
            draw.rectangle((40, y-44, 1880, y+44), fill="#172b35")
        if i == 4:
            draw.line((40, y-46, 1880, y-46), fill=MUTED, width=2)
        for x, bit in zip(positions, case["mask"]):
            name, color = SOURCES[int(bit)]
            _text(draw, x, y, name, 30, color, bold=True)
        label, color = _verdict(case)
        _text(draw, positions[-1], y, label, 29, color, bold=True)
        _text(draw, 1850, y, f"{1000*case['elapsed_s']:.3f}", 30, right=True)
    _text(draw, 40, 1004, "Each row starts from the same pose. The trial ends at the first guard or before replanning.",
          28, MUTED)
    return canvas


@lru_cache(maxsize=4)
def _views(path):
    from PIL import Image

    with Image.open(path) as src:
        if src.size != (1280, 720) or src.mode != "RGB":
            raise ValueError("Expected the C++ camera mosaic")
        # Remove review labels from the top of each native tile.
        station = src.crop((640, 24, 1280, 360)).resize((596, 313), Image.Resampling.LANCZOS)
        wrists = [src.crop((u, 384, u+640, 720)).resize((294, 154), Image.Resampling.LANCZOS)
                  for u in (0, 640)]
        return station, *wrists


def _panel(canvas, draw, x, folder, case, times, elapsed, end, source):
    name, color = SOURCES[source]
    last = int(case["frames"])
    ended = elapsed >= case["elapsed_s"]
    index = bisect_right(times, elapsed)-1
    sample = case["trace"][index]
    _text(draw, x, 136, name, 34, color, bold=True)
    _text(draw, x+908, 136, f"{1000*times[index]:.3f} ms", 30, color, right=True)

    # The native frames are sparse. Hold the last actual observation until
    # the next one is available and freeze at the exact terminal frame.
    frame = last if ended else bisect_right(case["frame_starts_s"], times[index])-1
    station, left, right = _views(folder/f"{frame}.ppm")
    canvas.paste(station, (x, 174))
    canvas.paste(left, (x+614, 174))
    canvas.paste(right, (x+614, 333))
    view = "Terminal" if ended else f"Frame {frame}"
    _text(draw, x, 514, f"Station    /    {view}", 23, MUTED)
    _text(draw, x+908, 514, "Left wrist above right", 23, MUTED, right=True)

    _text(draw, x, 568, "Slide position (µm)", 24, bold=True)
    _text(draw, x+908, 568, "Travel limits    −40 to 410 µm", 23, MUTED, right=True)
    lo, hi = x+168, x+766
    for j, slide in enumerate(SLIDES):
        y = 628+76*j
        _text(draw, x, y, slide.replace("_", " ").capitalize(), 23)
        for dy in (-29, 29):
            draw.line((lo, y+dy, hi, y+dy), fill=LINE, width=2)
        # All four plots use identical physical bounds from blade.xml.
        key = slide+"_um"
        pts = [(lo+round(598*r["t_s"]/end), y+29-round((r[key]+40)*58/450))
               for r in case["trace"][:index+1]]
        if len(pts) > 1:
            draw.line(pts, color, 4)
        u, v = pts[-1]
        draw.ellipse((u-5, v-5, u+5, v+5), fill=color)
        _text(draw, x+908, y, f"{sample[key]:.2f}", 26, color, right=True)
    _text(draw, lo, 920, "0 ms", 21, MUTED)
    _text(draw, hi, 920, f"{1000*end:.2f} ms", 21, MUTED, right=True)
    draw.line((x, 949, x+908, 949), fill=LINE, width=2)
    verdict, ink = _verdict(case) if ended else ("Running", color)
    _text(draw, x, 986, verdict, 30, ink, bold=True)
    if ended and case["guard_pair"] != "none":
        _text(draw, x, 1032, case["guard_pair"].replace("_", " "), 23, MUTED)


def compose(build: Path, plate: str, cases: list[dict]) -> int:
    """Render four paired comparisons and two summary cards in 24 seconds."""
    expected = [(start, f"{i:03b}") for start in ("valid1", "valid2") for i in range(8)]
    if plate not in ("A", "B") or [(c["mode"], c["mask"]) for c in cases] != expected:
        raise ValueError("Unexpected slide cases")
    frames = build / "frames"
    frames.mkdir()
    count = 0

    def emit(canvas, copies):
        nonlocal count
        path = frames/f"{count}.ppm"
        canvas.save(path)
        for j in range(1, copies):
            os.link(path, frames/f"{count+j}.ppm")
        count += copies

    for start in (1, 2):
        group = cases[8*(start-1):8*start]
        for swap, changed, fixed in ((6, "Right", "left"), (5, "Left", "right")):
            pair = group[swap], group[7]
            times = [[r["t_s"] for r in c["trace"]] for c in pair]
            for c, t in zip(pair, times):
                if not t or t[0] != 0 or t[-1] != c["elapsed_s"] or t[-1] <= 0 or t != sorted(t):
                    raise ValueError("Incomplete slide trace")
            first, end = sorted(t[-1] for t in times)
            # Reserve at least one second of playback for the shorter trial.
            pivot = min(first, end/2)
            for i in range(61):
                elapsed = pivot*i/30 if i < 30 else pivot+(end-pivot)*(i-30)/30
                canvas, draw = _page(plate, start, f"{changed} clip source",
                                     f"Arms and {fixed} clip from the 49-update adapter")
                for side, case in enumerate(pair):
                    folder = build/f"{case['mode']}-{case['mask']}"/"frames"
                    _panel(canvas, draw, 40+932*side, folder, case, times[side],
                           end if i == 60 else elapsed, end, side)
                emit(canvas, 60 if i == 60 else 1)
        emit(_matrix(plate, start, group), 120)
    _views.cache_clear()
    return count
