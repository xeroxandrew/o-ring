"""Pair the two native camera mosaics at each observation boundary."""

from functools import lru_cache
import os
from pathlib import Path


INK = "#eef4f7"
MUTED = "#afc2cc"
LINE = "#304650"
MODELS = (("pretrained", "Pretrained π0.5", "#84bbff"), ("adapted", "π0.5 + LoRA", "#5ce0bf"))
VIEWS = ("Overhead", "Left wrist", "Right wrist")


@lru_cache(maxsize=10)
def _font(size, bold):
    from PIL import ImageFont

    suffix = "-Bold" if bold else ""
    return ImageFont.truetype(f"/usr/share/fonts/truetype/dejavu/DejaVuSans{suffix}.ttf", size)


def _text(draw, x, y, text, size, fill=INK, *, bold=False, right=False):
    draw.text((x, y), text, font=_font(size, bold), fill=fill, anchor="rm" if right else "lm")


def _verdict(outcome):
    if outcome == "success":
        return "Deposit complete", "#5ce0bf"
    if outcome == "horizon":
        return "Time limit reached", MUTED
    if outcome.startswith("invalid_"):
        return "Invalid simulation   /   " + outcome[8:].replace("_", " "), "#ff9b94"
    return "Guard stop   /   " + outcome.replace("_", " "), "#ffc37f"


def _panel(canvas, draw, x, folder, step, item, model):
    from PIL import Image

    _, label, accent = model
    last = int(item["frames"])
    ended = step >= last
    elapsed = item["elapsed_s"] if ended else step / 30
    draw.rectangle((x, 105, x+6, 143), fill=accent)
    _text(draw, x+24, 124, label, 34, bold=True)
    _text(draw, x+908, 124, f"{elapsed:.4f} s", 29, accent, right=True)

    # The top 24 pixels of each tile contain the native review label.
    with Image.open(folder / f"{min(step, last)}.ppm") as src:
        if src.size != (1280, 720) or src.mode != "RGB":
            raise ValueError("Expected the native four-camera mosaic")
        station = src.crop((640, 24, 1280, 360))
        canvas.paste(station.resize((908, 477), Image.Resampling.LANCZOS), (x, 163))
        for i, (u, v) in enumerate(((0, 0), (0, 360), (640, 360))):
            view = src.crop((u, v+24, u+640, v+360))
            left = x+306*i
            canvas.paste(view.resize((296, 155), Image.Resampling.LANCZOS), (left, 651))
            _text(draw, left, 830, VIEWS[i], 23, MUTED)

    status, color = _verdict(item["outcome"]) if ended else ("Running", accent)
    draw.line((x, 861, x+908, 861), fill=LINE, width=2)
    _text(draw, x, 905, status, 32, color, bold=True)
    if ended:
        _text(draw, x, 966, "Peak pad load", 23, MUTED)
        _text(draw, x, 1012, f"{item['peak_n']*1000:.3f} mN", 33, bold=True)
        _text(draw, x+456, 966, "Occupied groove probes", 23, MUTED)
        _text(draw, x+456, 1012, f"{int(item['hits'])} / 128", 33, bold=True)


def compose(build: Path, plate: str, results: list[dict], controller: str, *, continued=False) -> int:
    """At 30 fps show each observation twice, then hold each paired verdict for two seconds."""
    from PIL import Image, ImageDraw

    expected = [(mode, label) for mode in ("valid1", "valid2") for label, _, _ in MODELS]
    if (plate not in ("A", "B") or [(r["mode"], r["label"]) for r in results] != expected
            or any(not 1 <= r["frames"] <= 141 or r["frames"] != int(r["frames"]) for r in results)):
        raise ValueError("Expected two ordered validation pairs")
    frames = build / "frames"
    frames.mkdir()
    count = 0
    for pair in range(2):
        items = results[2*pair:2*pair+2]
        last = max(int(item["frames"]) for item in items)
        for step in range(last+1):
            canvas = Image.new("RGB", (1920, 1080), "#0d1b23")
            draw = ImageDraw.Draw(canvas)
            _text(draw, 40, 46, f"Plate {plate}   /   Validation {pair+1} of 2   /   {controller.title()} controller",
                  39, bold=True)
            _text(draw, 1880, 46, "30 Hz control    ·    0.5× speed", 26, MUTED, right=True)
            draw.line((40, 84, 1880, 84), fill=LINE, width=2)
            for side, item in enumerate(items):
                source = build / f"rollout-{2*pair+side}" / "frames"
                model = MODELS[side]
                if continued and side == 1:
                    model = (model[0], "π0.5 + LoRA   /   48 more updates", model[2])
                _panel(canvas, draw, 40+932*side, source, step, item, model)
            path = frames / f"{count}.ppm"
            canvas.save(path)
            count += 1
            for _ in range(1 + (60 if step == last else 0)):
                os.link(path, frames / f"{count}.ppm")
                count += 1
    return count
