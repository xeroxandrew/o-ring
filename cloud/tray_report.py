"""Show the native transfer and final hold above the collection tray."""

import csv
import json
import math
from pathlib import Path
import re

from cloud.capture_report import _STYLE, _SURFACES, _table
from cloud.extraction_report import _change, _plot
from cloud.peel_report import _FAULTS as _PEEL_FAULTS
from cloud.station_report import _numbers, _policy, _rows, player
from cloud.trials import TRAY, extraction_cases


TRACE = ("time_s,left_outer_n,left_inner_n,right_outer_n,right_inner_n,center_x_m,center_y_m,"
         "bottom_m,rim_gap_m,inside_m,left_up_n,right_up_n,drift_m,overlap_m").split(",")
ORIGINAL = ("plate,tool,experiment,case,nodes,dt_s,shallow_um,radial_um,ratio,pad_n_m,pad_tau_us,"
          "target_x_m,target_y_m,peel_gap_m,peel_slip_m,travel_gap_m,rim_gap_m,inside_m,error_m,"
          "drift_m,left_slip_m,right_slip_m,left_up_n,right_up_n,left_gap_m,right_gap_m,overlap_m,"
          "tracking_m,strain,bend_m,speed_rad_s,first_loss_ms,peak_ms,peak_surface,rigid_pair,"
          "faults,valid,retained,arrived,outcome").split(",")
CHECKS = [*ORIGINAL, "other_geom", "other_ms"]
_OUTCOMES = ("arrived", "short", "lost", "unsafe", "invalid")
_FAULTS = (*_PEEL_FAULTS, "failed peel")
_MILLIMETERS = ("target_x", "target_y", "peel_gap", "travel_gap", "rim_gap", "inside", "error")


def _trials(path, plate, experiment, duration):
    with path.open(encoding="utf-8", newline="") as stream:
        legacy = next(csv.reader(stream), None) == ORIGINAL
    if legacy and experiment == "traygrip":
        raise ValueError("Missing off-pad measurements")
    cases = extraction_cases(experiment, "hook")
    expected = {(case, n, step / 1e6) for n, step, case in cases}
    nodes, step, recorded = cases[0]
    trials = []
    for row in _rows(path, ORIGINAL if legacy else CHECKS):
        p, tool, exp, case, n, dt, *raw, surface, pair, faults, valid, retained, arrived, result = row[:len(ORIGINAL)]
        key = case, int(n), float(dt)
        if (p, tool, exp) != (plate, "hook", experiment) or key not in expected:
            raise ValueError("Unexpected or duplicate tray trial")
        if not trials and key != (recorded, nodes, step / 1e6):
            raise ValueError("Unexpected recorded trial")
        expected.remove(key)
        mask = int(faults)
        if (any(flag not in ("0", "1") for flag in (valid, retained, arrived))
                or not 0 <= mask < 1 << len(_FAULTS) or (mask == 0) != (valid == "1")
                or result not in _OUTCOMES or (result == "invalid") != bool(mask)
                or (result == "arrived") != (arrived == "1") or (arrived == "1" and retained != "1")):
            raise ValueError("Invalid tray flags")
        values = dict(zip(ORIGINAL[6:-7], _numbers(raw), strict=True))
        if not legacy:
            geom, time = row[-2:]
            ms, = _numbers([time])
            if mask & 2:
                if (not re.fullmatch(r"[A-Za-z0-9_]+", geom) or geom == "none"
                        or not 0 <= ms <= duration * 1e3 + 1e-8):
                    raise ValueError("Invalid off-pad contact")
                values.update(other_geom=geom, other_ms=ms)
            elif geom != "none" or ms != -1:
                raise ValueError("Unexpected off-pad contact")
            else:
                values.update(other_geom="—", other_ms="—")
        if (surface not in _SURFACES or (surface == "none") != (values["peak_ms"] == -1)
                or not re.fullmatch(r"none|[A-Za-z0-9_-]+[+/][A-Za-z0-9_-]+", pair)):
            raise ValueError("Invalid contact record")
        if min(values[k] for k in ("ratio", "pad_n_m", "pad_tau_us")) <= 0:
            raise ValueError("Invalid pad settings")
        for field, start in (("first_loss_ms", 450), ("peak_ms", 0)):
            if values[field] == -1:
                values[field] = "—"
            elif not start - 1e-8 <= values[field] <= duration * 1e3 + 1e-8:
                raise ValueError("Event time outside trial")
        for name in _MILLIMETERS:
            values[name + "_mm"] = values[name + "_m"] * 1e3
        values.update(peak_surface=surface, rigid_pair=pair, outcome=result,
                      retained="Yes" if retained == "1" else "No",
                      faults=", ".join(label for i, label in enumerate(_FAULTS) if mask & (1 << i)) or "—")
        trials.append((key, values, "Failed" if mask else "Valid"))
    if expected:
        raise ValueError("Incomplete tray sweep")
    return trials


def _plots(path, duration, spacing):
    trace = [_numbers(row) for row in _rows(path, TRACE)]
    if (not trace or abs(trace[-1][0] - duration) > 1e-8
            or any(abs(row[0] - i * spacing) > 1e-8 for i, row in enumerate(trace))):
        raise ValueError("Incomplete tray trajectory")
    rim = [(row[0], row[8], 0) for row in trace]
    return (_plot(trace, "Ring center · mm", ("X", "Y"), 5, 1e3)
            + _plot(rim, "Height above rim · mm", ("Ring bottom", "Rim"), 1, 1e3)
            + _plot(trace, "Peak downward drift · µm", ("Either wrist",), 12, 1e6))


def render_report(run: Path, tag: str) -> Path:
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    plate, experiment = summary["plate"], summary["experiment"]
    duration, hold = summary["duration_s"], summary["hold_start_s"]
    dt, spacing = summary["timestep_s"], summary["trace_step_s"]
    version = summary["mujoco_version"]
    if (plate not in ("A", "B") or experiment not in TRAY or summary["tool"] != "hook"
            or not isinstance(version, str) or not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", version)
            or any(type(summary[k]) is not bool for k in ("passed", "qualified", "replay_identical"))
            or any(type(t) not in (int, float) or not math.isfinite(t) for t in (duration, hold, dt))
            or spacing != .001 or hold <= 1.35 or abs(duration - hold - .1) > 1e-8):
        raise ValueError("Invalid tray summary")
    change = _change(summary["max_change"])
    probe = experiment == "traygrip"
    trials = _trials(run / "validation.csv", plate, experiment, duration)
    (case, nodes, step), recorded, _ = trials[0]
    if (dt != step or summary["outcome"] != recorded["outcome"]
            or summary["passed"] != all(flag == "Valid" for _, _, flag in trials)
            or summary["qualified"] and (probe or not summary["passed"] or not summary["replay_identical"]
                                         or recorded["outcome"] != "arrived")):
        raise ValueError("Inconsistent tray summary")
    plots = _plots(run / "trajectory.csv", duration, spacing)
    arrival = _table(trials, "Travel and final position", {
        "target_x_mm": "Target X<br>mm", "target_y_mm": "Target Y<br>mm", "travel_gap_mm": "Plate gap<br>mm",
        "rim_gap_mm": "Rim gap<br>mm", "inside_mm": "Inside margin<br>mm", "error_mm": "XY error<br>mm",
        "retained": "Retained", "outcome": "Outcome"})
    grip = _table(trials, "Grip through transfer", {
        "peel_gap_mm": "Peel gap<br>mm", "peel_slip_m": "Peel slip<br>µm", "drift_m": "Drift<br>µm",
        "first_loss_ms": "First loss<br>ms", "left_slip_m": "Picker slip<br>µm",
        "right_slip_m": "Receiver slip<br>µm", "left_up_n": "Picker up<br>mN", "right_up_n": "Receiver up<br>mN"})
    contact = ({"other_geom": "First off-pad<br>contact", "other_ms": "Contact time<br>ms"}
               if "other_geom" in recorded else {})
    setup = _table(trials, "Placement and motion", {
        "shallow_um": "Shallow<br>µm", "radial_um": "Radial<br>µm", "ratio": "Impedance<br>ratio",
        "pad_n_m": "Pad stiffness<br>N/m", "pad_tau_us": "Pad response<br>µs",
        **contact, "speed_rad_s": "Peak speed<br>rad/s", "tracking_m": "Tracking<br>µm"})
    checks = _table(trials, "Contact checks", {
        "left_gap_m": "Picker gap<br>µm", "right_gap_m": "Receiver gap<br>µm",
        "overlap_m": "Peak overlap<br>µm", "peak_ms": "Peak time<br>ms", "peak_surface": "Surface",
        "strain": "Strain", "bend_m": "Bend<br>µm", "rigid_pair": "Rigid pair", "faults": "Faults"})
    variants = {
        "tray": "Near commands half the horizontal travel. The ring should remain gripped and stop short. "
                "Five repeats the nominal motion at impedance ratio 5.",
        "traymesh": "Each placement repeats with a denser mesh and a separate half-edge shift.",
        "traytime": "Each placement repeats at smaller timesteps on the same mesh.",
        "traygrip": "Each trial uses a fixed pad response. Compare stiffness and response time "
                    "with the first unexpected ring contact outside the pads.",
    }
    replay = "identical" if summary["replay_identical"] else "mismatch"
    status = "Passed" if summary["passed"] else "Failed"
    qualified = "Passed" if summary["qualified"] else "Failed"
    qualification = ("<b>Diagnostic only</b>" if probe else
                     f'<b class="{qualified}">Qualification · {qualified}</b>')
    comparison = f"<span>Maximum change · {change}</span>" if summary["max_change"] is not None else ""
    policy = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    page = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
{policy}<title>Tray transfer · Plate {plate}</title><style>{_STYLE}</style></head><body>
<header>O-RING ROBOTICS · Plate {plate} · MuJoCo {version}</header>
<h1>{"Grip during tray transfer" if probe else "Transfer over the tray"}</h1>
<div class="results"><strong>{case.capitalize()} · {recorded["outcome"]}</strong>
<b class="{status}">Numerical checks · {status}</b>
{qualification}{comparison}</div>
<p>After peeling, both clips carry the ring toward the tray. The script commands a hold from
{hold*1000:g} to {duration*1000:g} ms. It stops before release. {variants[experiment]}</p>
<p>Recorded case · {case} · {nodes} nodes · {dt*1e6:g} µs steps · Reset replay {replay}
· Plots sampled every 1 ms</p>
<main><div>{player(run.name, tag)}</div><div>{plots}</div></main>
<h2>Arrival above the opening</h2>
<p>The plate gap is the minimum clearance after peeling. The rim gap covers horizontal travel
and the final hold. A positive inside margin means the ring fits inside the opening in plan view
throughout the hold. XY error is the largest distance during the hold between the commanded
target and the mean ring node position. Arrival requires at least 2 mm above the rim,
2 mm of inside margin and at most 1 mm of XY error while retaining the ring.</p>
{arrival}
<h2>Grip and motion</h2>
<p>First loss records when any pad unloads from 450 ms onward.
Drift tracks the largest downward movement of the ring relative to either wrist since 1350 ms.
Picker and receiver slip and mean upward forces cover the final 100 ms. A dash indicates no event.
The tables use every simulation step.</p>
{grip}{setup}{checks}</body></html>
"""
    output = run / "report.html"
    output.write_text(page, encoding="utf-8")
    return output
