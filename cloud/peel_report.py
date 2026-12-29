"""Present the native peel measurements alongside the GitHub recording."""

import json
from pathlib import Path
import re

from cloud.capture_report import _FAULTS as _CAPTURE_FAULTS, _STYLE, _SURFACES, _table
from cloud.extraction_report import _change, _plot
from cloud.station_report import _numbers, _policy, _rows, player
from cloud.trials import PEEL, extraction_cases


TRACE = ("time_s,left_outer_n,left_inner_n,right_outer_n,right_inner_n,left_tip_m,right_tip_m,"
         "left_arc_m,right_arc_m,left_up_n,right_up_n,overlap_m,clear_fraction,gap_m,"
         "left_slip_m,right_slip_m").split(",")
CHECKS = ("plate,tool,experiment,case,nodes,dt_s,shallow_um,radial_um,stroke_m,picker_hold_m,"
          "picker_slip_m,shared_ms,peak_fraction,held_fraction,clear_ms,gap_m,left_slip_m,"
          "right_slip_m,left_up_n,right_up_n,left_gap_m,right_gap_m,overlap_m,tracking_m,"
          "strain,bend_m,peak_ms,peak_surface,plate_steps,rigid_pair,faults,valid,retained,"
          "cleared,outcome").split(",")
_OUTCOMES = ("invalid", "seated", "partial", "dropped", "clear", "unsteady")
_FAULTS = (*_CAPTURE_FAULTS[:-1], "receiver preload")


def _trials(path, plate, experiment, duration):
    cases = extraction_cases(experiment, "hook")
    expected = {(case, n, step / 1e6) for n, step, case in cases}
    trials = []
    for p, tool, exp, case, n, dt, *raw, pair, faults, valid, retained, cleared, result in _rows(path, CHECKS):
        key = case, int(n), float(dt)
        if (p, tool, exp) != (plate, "hook", experiment) or key not in expected:
            raise ValueError("Unexpected or duplicate peel trial")
        if not trials and (key[1], key[2]*1e6, case) != cases[0]:
            raise ValueError("Unexpected recorded trial")
        expected.remove(key)
        mask = int(faults)
        if (not 0 <= mask < 1 << len(_FAULTS) or (mask == 0) != (valid == "1")
                or any(flag not in ("0", "1") for flag in (valid, retained, cleared))
                or result not in _OUTCOMES or (result == "invalid") != bool(mask)
                or (result == "clear") != (cleared == "1") or (cleared == "1" and retained != "1")):
            raise ValueError("Invalid peel flags")
        if not re.fullmatch(r"none|[A-Za-z0-9_-]+[+/][A-Za-z0-9_-]+", pair):
            raise ValueError("Invalid rigid surface names")
        fields = dict(zip(CHECKS[6:-6], raw, strict=True))
        surface = fields.pop("peak_surface")
        values = dict(zip(fields, _numbers(fields.values()), strict=True))
        if (surface not in _SURFACES or (surface == "none") != (values["peak_ms"] == -1)
                or not values["plate_steps"].is_integer() or values["plate_steps"] < 0):
            raise ValueError("Invalid contact record")
        for field in ("peak_ms", "clear_ms", "shared_ms"):
            value = values[field]
            if field != "shared_ms" and value == -1:
                continue
            if not 0 <= value <= duration*1e3 + 1e-8:
                raise ValueError("Event time outside trial")
        for name in ("peak", "held"):
            fraction = values[name + "_fraction"]
            if not 0 <= fraction <= 1:
                raise ValueError("Invalid clear fraction")
            values[name + "_pct"] = f"{fraction:.2%}"
        if values["clear_ms"] == -1:
            values["clear_ms"] = "—"
        values.update(outcome=result, retained="Yes" if retained == "1" else "No",
                      cleared="Yes" if cleared == "1" else "No", peak_surface=surface,
                      gap_mm=values["gap_m"]*1e3, stroke_mm=values["stroke_m"]*1e3, rigid_pair=pair,
                      faults=", ".join(label for i, label in enumerate(_FAULTS) if mask & (1 << i)) or "—")
        trials.append((key, values, "Failed" if mask else "Valid"))
    if expected:
        raise ValueError("Incomplete peel sweep")
    return trials


def _plots(path, duration, spacing):
    trace = [_numbers(row) for row in _rows(path, TRACE)]
    if (len(trace) != 1 + round(duration / spacing)
            or any(abs(row[0] - i*spacing) > 1e-8 for i, row in enumerate(trace))):
        raise ValueError("Incomplete trajectory")
    if any(not 0 <= row[12] <= 1 for row in trace):
        raise ValueError("Invalid trajectory fraction")
    trace = trace[::round(.001 / spacing)]
    gap = [(row[0], row[13], 0) for row in trace]
    return (_plot(trace, "Circumference clear · %", ("Ring",), 12, 100)
            + _plot(gap, "Minimum clearance · mm", ("Ring bottom", "Plate"), 1, 1e3)
            + _plot(trace, "Vertical force · mN", ("Picker", "Receiver"), 9, 1e3))


def render_report(run: Path, tag: str) -> Path:
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    plate, experiment = summary["plate"], summary["experiment"]
    duration, hold = summary["duration_s"], summary["hold_start_s"]
    dt, spacing = summary["timestep_s"], summary["trace_step_s"]
    version = summary["mujoco_version"]
    if (plate not in ("A", "B") or experiment not in PEEL or summary["tool"] != "hook"
            or not isinstance(version, str) or not re.fullmatch(r"\d+\.\d+\.\d+", version)
            or any(type(summary[k]) is not bool for k in ("passed", "qualified", "replay_identical"))
            or (duration, hold, spacing) != (1.35, 1.25, .0005)):
        raise ValueError("Invalid peel summary")
    change = _change(summary["max_change"])
    comparison = ("Stroke controls" if experiment == "peel" else
                  "Refinement unavailable" if summary["max_change"] is None else
                  f"Maximum refinement change · {change}")
    trials = _trials(run / "validation.csv", plate, experiment, duration)
    (case, nodes, step), recorded, _ = trials[0]
    if (dt != step or summary["outcome"] != recorded["outcome"]
            or summary["passed"] != all(flag == "Valid" for _, _, flag in trials)
            or summary["qualified"] and not (summary["passed"] and summary["replay_identical"]
                                             and recorded["outcome"] == "clear")):
        raise ValueError("Inconsistent peel summary")
    plots = _plots(run / "trajectory.csv", duration, spacing)
    peel = _table(trials, "Peel progress", {
        "stroke_mm": "Stroke<br>mm", "shared_ms": "Shared grip<br>ms", "peak_pct": "Peak clear",
        "held_pct": "Held clear", "clear_ms": "Clear since<br>ms", "gap_mm": "Min gap<br>mm",
        "retained": "Retained", "cleared": "Cleared", "outcome": "Outcome"})
    grip = _table(trials, "Insertion and load sharing", {
        "shallow_um": "Shallow<br>µm", "radial_um": "Radial<br>µm", "picker_hold_m": "Initial lift<br>µm",
        "picker_slip_m": "Initial slip<br>µm", "left_slip_m": "Picker slip<br>µm",
        "right_slip_m": "Receiver slip<br>µm", "left_up_n": "Picker up<br>mN", "right_up_n": "Receiver up<br>mN"})
    checks = _table(trials, "Contact and tracking checks", {
        "left_gap_m": "Picker gap<br>µm", "right_gap_m": "Receiver gap<br>µm",
        "overlap_m": "Peak overlap<br>µm", "peak_ms": "Peak time<br>ms",
        "peak_surface": "Surface", "tracking_m": "Tracking<br>µm", "strain": "Strain",
        "bend_m": "Bend<br>µm", "plate_steps": "Plate steps", "rigid_pair": "Rigid pair", "faults": "Faults"})
    variants = {
        "peel": "Still keeps both arms in place. Short and mid test smaller strokes. "
                "Inward shifts the picker toward the center. Unit, ten and twenty vary frictional "
                "impedance from the selected ratio of five.",
        "peelmesh": "Each placement repeats on a denser mesh and with a half-edge shift.",
        "peeltime": "Each placement repeats at smaller timesteps on the same mesh.",
    }
    replay = "identical" if summary["replay_identical"] else "mismatch"
    status = "Passed" if summary["passed"] else "Failed"
    qualified = "Passed" if summary["qualified"] else "Failed"
    policy = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    page = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
{policy}<title>Coordinated peel · Plate {plate}</title><style>{_STYLE}</style></head><body>
<header>O-RING ROBOTICS · Plate {plate} · MuJoCo {version}</header>
<h1>Coordinated peel</h1>
<div class="results"><strong>{case.capitalize()} · {recorded["outcome"]}</strong>
<b class="{status}">Numerical checks · {status}</b>
<b class="{qualified}">Qualification · {qualified}</b>
<span>{comparison}</span></div>
<p>Both clips seat on opposite sides. The picker lifts first. At 850 ms the other arm
joins it for a total {recorded["stroke_mm"]:g} mm lift. They hold from {hold*1000:g} to {duration*1000:g} ms.</p>
<p>{nodes} nodes · {dt*1e6:g} µs steps · Fivefold slow motion · Reset replay {replay}
· Plots sampled every 1 ms</p>
<main><div>{player(run.name, tag)}</div><div>{plots}</div></main>
<h2>Groove clearance</h2>
<p>Clear fraction measures how much of the ring lies entirely above the plate surface.
Held clear and minimum gap use the lowest values during the final hold. Clear since marks
the start of uninterrupted positive clearance. A dash means clearance did not persist.
A clear result requires continuous grip and at least 0.5 mm under the entire ring throughout the hold.</p>
{peel}
<h2>Grip and contact</h2>
<p>Nominal insertion is 180 µm. Limit leaves 145 µm. Edge adds a 50 µm outward offset.
{variants[experiment]} Initial lift and slip cover the picker hold before the second arm rises.
Picker and receiver slip and mean upward forces cover the final 100 ms.
The tables use measurements from every simulation step.</p>
{grip}{checks}</body></html>
"""
    output = run / "report.html"
    output.write_text(page, encoding="utf-8")
    return output
