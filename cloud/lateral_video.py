"""Compare lateral commands and their timing on the same fixed-speed clock."""

import json
import math

from cloud import offset_video as video


TITLES = {"fixed": "Uncorrected", "lateral": "Known shift", "wrist": "Wrist views",
          "current": "Current ramp", "early": "Earlier ramp", "short": "Short ramp", "lead": "Lead ramp"}
MOTION = "Both approaches use fixed speed, fixed clip schedules and a 1.50 mm picker lift. "
NOTE = MOTION+"The X target applies to both tools from knot 4 onward. No policy predictions."
KNOTS = {"early": {"current": 4, "early": 3}, "ramp": {"short": 2, "lead": 2}}


def _pairs(plate, results):
    if len(results) != 6:
        raise ValueError("Expected three lateral comparisons")
    experiment = results[0]["experiment"]
    timing = experiment in KNOTS
    pairs = video._alignment_pairs(plate, results, KNOTS.get(experiment, ("fixed", "corrected")))
    for c in results:
        dx, estimate = c["correction_um"], c["vision"]
        if (experiment not in ("lateral", "wrist", *KNOTS) or c["experiment"] != experiment
                or c["requests"] or c["replan_count"] or not math.isfinite(dx) or abs(dx) > 25):
            raise ValueError("Mismatched lateral controls")
        if c["variant"] == "fixed" or experiment == "lateral":
            if estimate is not None or dx != (0 if c["variant"] == "fixed" else c["offset_um"]):
                raise ValueError("Changed reference correction")
        elif (not estimate or estimate["accepted"] not in (0, 1) or estimate["applied_um"] != dx
              or not estimate["accepted"] and dx != 0
              or not all(math.isfinite(estimate[key]) for key in ("left_um", "right_um", "fused_um"))):
            raise ValueError("Missing or mismatched wrist estimate")
        if timing and (c.get("full_shift_knot") != KNOTS[experiment][c["variant"]]
                       or c["gap_m"] != min(c["terminal"][side+"_margin_m"] for side, _ in video.SIDES)
                       or c["offset_um"] == 0 and dx != 0):
            raise ValueError("Mislabeled timing or clearance")
        if experiment == "ramp" and c.get("half_shift_knot", -1) != (1 if c["variant"] == "lead" else None):
            raise ValueError("Mislabeled half shift")
    if timing and any(a["vision"] != b["vision"] for a, b in pairs):
        raise ValueError("Changed wrist estimate between ramps")
    return pairs


def _signed(value):
    return f"{value:+.2f}" if value else "0.00"


def _title(c):
    return TITLES[c["experiment"] if c["variant"] == "corrected" else c["variant"]]


def _labels(c, replans):
    if c["experiment"] == "ramp":
        first = c["correction_um"] / 2 if c["variant"] == "lead" else 0
        return _title(c), f"X target at 33 ms   {_signed(first)} µm"
    if c["experiment"] == "early":
        ms = video._clock(4)[c["full_shift_knot"]]*1000
        return _title(c), f'Full X target   {_signed(c["correction_um"])} µm · {ms:.0f} ms'
    return _title(c), f'X target   {_signed(c["correction_um"])} µm'


def _frame(build, pair, times, clock, span, t):
    estimate = pair[1]["vision"]
    caption = NOTE
    if estimate:
        status = "Accepted" if estimate["accepted"] else "Rejected · no shift"
        caption = (f'Reset estimate   ·   Left {_signed(estimate["left_um"])} µm   ·   '
                   f'Right {_signed(estimate["right_um"])} µm   ·   Fused {_signed(estimate["fused_um"])} µm'
                   f'   ·   {status}   ·   Fixed speed and clips. No policy predictions.')
        if pair[1]["experiment"] == "ramp":
            caption = (f'Wrist estimate   {_signed(estimate["fused_um"])} µm   ·   {status}   ·   '
                       f'Both X targets at 67 ms   {_signed(pair[1]["correction_um"])} µm   ·   '
                       'Fixed speed and clips. No policy predictions.')
    return video._draw_frame(build, pair, times, clock, span, t, _labels, caption)


def compose(build, plate, results):
    return video._compose_pairs(build, _pairs(plate, results), _frame)


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    pairs = _pairs(data["plate"], data["results"])
    c = pairs[0][1]
    if data["experiment"] != c["experiment"]:
        raise ValueError("Mismatched alignment report")
    timing = c["experiment"] in KNOTS
    ramp = c["experiment"] == "ramp"
    wrist = timing or c["experiment"] == "wrist"
    source = "wrist views" if wrist else "known offsets"
    title = f'Plate {c["plate"]}{c["mode"][-1]} alignment from {source}'
    headers = ["Approach", "X target (µm)"]
    note = NOTE
    options = {}
    if timing:
        protocol = data["protocol"]
        title += " · Correction timing"
        if ramp:
            if (protocol["full_shift_knot"], protocol["lead_half_shift_knot"]) != (2, 1):
                raise ValueError("Mismatched ramp protocol")
            options["opening"] = "The arms start at the same joints and share the initial target."
            schedule = ("At 33 ms the short ramp commands zero shift and the lead ramp commands half. "
                        "Both command the full shift at 67 ms.")
        else:
            if (protocol["full_shift_knot"], protocol["early_full_shift_knot"]) != (4, 3):
                raise ValueError("Mismatched timing protocol")
            schedule = ("The current ramp commands half the shift at 100 ms and the full shift at 133 ms. "
                        "The earlier ramp commands half at 67 ms and the full shift at 100 ms.")
        note = (MOTION+"Both ramps use the same wrist estimate. "+schedule+
                " Change shows how much minimum clearance the second ramp gained or lost when both approaches finished.")
        headers.extend(("Minimum (µm)", "Change (µm)"))
        changes = {b["case"]: f'{1e6*(b["gap_m"]-a["gap_m"]):+.3f}' for a, b in pairs
                   if a["outcome"] == b["outcome"] == "prefix"}
    if wrist:
        headers.extend(("Left view (µm)", "Right view (µm)", "Fused (µm)", "Decision"))
        note += " Only the two wrist images at reset inform the estimate. Rejected estimates leave the path unchanged."

    def columns(row):
        values = [_title(row), _signed(row["correction_um"])]
        if timing:
            values.extend((f'{1e6*row["gap_m"]:.3f}', changes.get(row["case"], "—")))
        estimate = row["vision"]
        if estimate:
            values.extend(_signed(estimate[k]) for k in ("left_um", "right_um", "fused_um"))
            values.append("Accepted" if estimate["accepted"] else "Rejected")
        elif wrist:
            values.extend(["—"]*4)
        return values

    video._write_report(run, tag, pairs, title, note, headers, columns, **options)
