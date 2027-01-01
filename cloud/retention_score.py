"""Check the native fixed-node lift score against the accepted solves."""

import csv
import math


FIELDS = ("node", "samples", "hold_samples", "cross_step", "loss_step", "left_loss_step", "right_loss_step",
          "peak_m", "held_m", "slip_m", "hold_slip_m", "hold_s", "loaded", "passed")
DT = 6.25e-6/16
RISE = .0005


def _boundary(frame):
    # Camera knots are rounded on the base integration grid before refinement.
    return 16*round(frame/(30*6.25e-6))


def read(path, item):
    with path.open(newline="") as stream:
        header, row = csv.reader(stream)
    if tuple(header) != FIELDS or len(row) != len(FIELDS):
        raise ValueError("Unexpected lift fields")
    r = {k: float(v) if k.endswith(("_m", "_s")) else int(v) for k, v in zip(FIELDS, row, strict=True)}
    if not all(math.isfinite(v) for v in r.values()):
        raise ValueError("Nonfinite lift measurement")

    frames, steps = int(item["frames"]), int(item["steps"])
    complete = item["outcome"] == "prefix"
    if (item["dt_s"] != DT or frames != item["frames"] or steps != item["steps"]
            or not 1 <= frames <= 28 or not _boundary(frames-1) < steps <= _boundary(frames)
            or complete and steps != _boundary(28)):
        raise ValueError("Unexpected lift clock")
    # The guard solve is in the path and step count but neither load nor lift statistics.
    end = steps if complete else steps-1
    start, hold = _boundary(16), _boundary(24)
    n, h = max(0, end-start), max(0, end-hold)
    if (r["samples"], r["hold_samples"]) != (n, h):
        raise ValueError("Incorrect lift sample count")

    left, right, cross = r["left_loss_step"], r["right_loss_step"], r["cross_step"]
    loss = min((v for v in (left, right) if v != -1), default=-1)
    loaded = n > 0 and loss == -1
    node = r["node"]
    if (any(v != -1 and not start < v <= end for v in (left, right, cross))
            or loss != r["loss_step"] or loaded != r["loaded"]
            or not -1 <= node < 96 or (node == -1) != (not n or left == start+1)):
        raise ValueError("Inconsistent lift contact or material node")
    for key, first in (("left_final_s", left), ("both_final_s", loss)):
        if key in item and n:
            run = item[key]
            if (first == -1 and run < n*DT) or (first != -1 and run > (end-first)*DT):
                raise ValueError("Lift loss disagrees with final load interval")
    # Sparse paths can disprove a reported first loss, but cannot establish continuity.
    for pose in item.get("trace", ()):
        step = pose["step"]
        if start < step <= end:
            for side, first in (("left", left), ("right", right)):
                on = min(pose[side+"_tip_n"], pose[side+"_heel_n"]) > 1e-7
                if (first == -1 or step <= first) and on != (step != first):
                    raise ValueError("Lift loss disagrees with sampled pad loads")

    peak, held, slip, drift = r["peak_m"], r["held_m"], r["slip_m"], r["hold_slip_m"]
    if (node == -1 and (peak or held or drift) or not h and held
            or h and (left == -1 or left > hold+1) and held > peak
            or (cross != -1) != (peak >= RISE) or cross != -1 and cross == left
            or min(slip, drift) < 0 or (cross == -1 or cross == end) and slip or h <= 1 and drift):
        raise ValueError("Inconsistent lift height or slip")

    # Only the trailing run above threshold on all four pads contributes.
    # N consecutive qualifying poses span N-1 solve intervals.
    tail = min(h, end-cross+1) if cross != -1 else 0
    if held < RISE:
        tail = min(tail, h-1)
    for first in (left, right):
        if first > hold:
            tail = min(tail, end-first)
    duration = r["hold_s"]
    if (not 0 <= duration <= max(0, tail-1)*DT or round(duration/DT)*DT != duration
            or loaded and held >= RISE and duration != (h-1)*DT):
        raise ValueError("Inconsistent lift hold duration")
    passed = (complete and loaded and node >= 0 and cross != -1 and held >= RISE
              and duration >= .1-1e-12 and max(slip, drift) <= .0001)
    if passed != r["passed"]:
        raise ValueError("Inconsistent lift verdict")
    return r
