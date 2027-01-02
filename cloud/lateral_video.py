"""Compare uncorrected and translated paths on the same fixed-speed clock."""

import json
import math

from cloud import offset_video as video


TITLES = {"fixed": "Uncorrected", "lateral": "Known shift", "wrist": "Wrist views"}
NOTE = ("Both approaches use fixed speed, fixed clip schedules and a 1.50 mm picker lift. "
        "The X target applies to both tools from knot 4 onward. No policy predictions.")


def _pairs(plate, results):
    if len(results) != 6:
        raise ValueError("Expected three lateral comparisons")
    pairs = video._alignment_pairs(plate, results, ("fixed", "corrected"))
    experiment = results[0]["experiment"]
    for c in results:
        dx, estimate = c["correction_um"], c["vision"]
        if (experiment not in ("lateral", "wrist") or c["experiment"] != experiment
                or c["requests"] or c["replan_count"] or not math.isfinite(dx) or abs(dx) > 25):
            raise ValueError("Mismatched lateral controls")
        if c["variant"] == "fixed" or experiment == "lateral":
            if estimate is not None or dx != (0 if c["variant"] == "fixed" else c["offset_um"]):
                raise ValueError("Changed reference correction")
        elif (not estimate or estimate["accepted"] not in (0, 1) or estimate["applied_um"] != dx
              or not estimate["accepted"] and dx != 0
              or not all(math.isfinite(estimate[key]) for key in ("left_um", "right_um", "fused_um"))):
            raise ValueError("Missing or mismatched wrist estimate")
    return pairs


def _signed(value):
    return f"{value:+.2f}" if value else "0.00"


def _title(c):
    return TITLES["fixed" if c["variant"] == "fixed" else c["experiment"]]


def _labels(c, replans):
    return _title(c), f'X target   {_signed(c["correction_um"])} µm'


def _frame(build, pair, times, clock, span, t):
    estimate = pair[1]["vision"]
    caption = NOTE
    if estimate:
        status = "Accepted" if estimate["accepted"] else "Rejected · no shift"
        caption = (f'Reset estimate   ·   Left {_signed(estimate["left_um"])} µm   ·   '
                   f'Right {_signed(estimate["right_um"])} µm   ·   Fused {_signed(estimate["fused_um"])} µm'
                   f'   ·   {status}   ·   Fixed speed and clips. No policy predictions.')
    return video._draw_frame(build, pair, times, clock, span, t, _labels, caption)


def compose(build, plate, results):
    return video._compose_pairs(build, _pairs(plate, results), _frame)


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    pairs = _pairs(data["plate"], data["results"])
    c = pairs[0][1]
    if data["experiment"] != c["experiment"]:
        raise ValueError("Mismatched alignment report")
    wrist = c["experiment"] == "wrist"
    source = "wrist views" if wrist else "known offsets"
    title = f'Plate {c["plate"]}{c["mode"][-1]} alignment from {source}'
    headers = ["Approach", "X target (µm)"]
    note = NOTE
    if wrist:
        headers.extend(("Left view (µm)", "Right view (µm)", "Fused (µm)", "Decision"))
        note += " Only the two wrist images at reset inform the estimate. Rejected estimates leave the path unchanged."

    def columns(row):
        values = [_title(row), _signed(row["correction_um"])]
        estimate = row["vision"]
        if estimate:
            values.extend(_signed(estimate[k]) for k in ("left_um", "right_um", "fused_um"))
            values.append("Accepted" if estimate["accepted"] else "Rejected")
        elif wrist:
            values.extend(["—"]*4)
        return values

    video._write_report(run, tag, pairs, title, note, headers, columns)
