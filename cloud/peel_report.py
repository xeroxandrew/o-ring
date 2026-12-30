"""Present the native peel measurements alongside the GitHub recording."""

import csv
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
ORIGINAL = ("plate,tool,experiment,case,nodes,dt_s,shallow_um,radial_um,stroke_m,picker_hold_m,"
          "picker_slip_m,shared_ms,peak_fraction,held_fraction,clear_ms,gap_m,left_slip_m,"
          "right_slip_m,left_up_n,right_up_n,left_gap_m,right_gap_m,overlap_m,tracking_m,"
          "strain,bend_m,peak_ms,peak_surface,plate_steps,rigid_pair,faults,valid,retained,"
          "cleared,outcome").split(",")
DIAGNOSTICS = ("ratio,pad_n_m,pad_tau_us,floor_tau_us,first_pad,first_loss_ms,unload_ms,impact_ms,"
               "left_drift_m,right_drift_m,pre_loss_m,pre_impact_m,floor_peak_m,max_impedance").split(",")
CHECKS = ORIGINAL + DIAGNOSTICS
_PROBES = ("peeldrop", "peelpad", "peelseat")
_OUTCOMES = ("invalid", "seated", "partial", "dropped", "clear", "unsteady")
_FAULTS = (*_CAPTURE_FAULTS[:-1], "receiver preload")


def _diagnostics(raw, duration):
    fields = dict(zip(DIAGNOSTICS, raw, strict=True))
    pad = fields.pop("first_pad")
    values = dict(zip(fields, _numbers(fields.values()), strict=True))
    if (pad not in ("none", "left_outer", "left_inner", "right_outer", "right_inner")
            or (pad == "none") != (values["first_loss_ms"] == -1)
            or any(values[field] <= 0 for field in DIAGNOSTICS[:4])
            or any(values[field] < 0 for field in DIAGNOSTICS[8:])):
        raise ValueError("Invalid pad or impact measurements")
    for field in ("first_loss_ms", "unload_ms", "impact_ms"):
        time = values[field]
        if time == -1:
            values[field] = "—"
        elif not 850 - 1e-8 <= time <= duration*1000 + 1e-8:
            raise ValueError("Loss or impact outside the coordinated stroke")
    values["first_pad"] = "—" if pad == "none" else pad.replace("_", " ")
    return values


def _trials(path, plate, experiment, duration):
    with path.open(encoding="utf-8", newline="") as f:
        legacy = next(csv.reader(f), None) == ORIGINAL
    if legacy and experiment in _PROBES:
        raise ValueError("Missing peel diagnostics")
    cases = extraction_cases(experiment, "hook")
    if legacy and experiment == "peel":
        cases = [(96, 25, mode) for mode in ("nominal", "limit", "edge", "still", "short",
                                            "mid", "inward", "unit", "ten", "twenty")]
    expected = {(case, n, step / 1e6) for n, step, case in cases}
    trials = []
    for row in _rows(path, ORIGINAL if legacy else CHECKS):
        p, tool, exp, case, n, dt, *raw, pair, faults, valid, retained, cleared, result = row[:len(ORIGINAL)]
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
        fields = dict(zip(ORIGINAL[6:-6], raw, strict=True))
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
        if not legacy:
            values.update(_diagnostics(row[len(ORIGINAL):], duration))
        if experiment == "peelseat":
            values["opening"] = "Off" if case == "passive" else "On"
        trials.append((key, values, "Failed" if mask else "Valid"))
    # The adjacent-grip series predates the three impedance controls.
    if legacy and experiment == "peel" and expected == {(name, 96, 25e-6) for name in ("unit", "ten", "twenty")}:
        return trials
    if expected:
        raise ValueError("Incomplete peel sweep")
    return trials


def _plots(path, duration, spacing, probe):
    trace = [_numbers(row) for row in _rows(path, TRACE)]
    if (len(trace) != 1 + round(duration / spacing)
            or any(abs(row[0] - i*spacing) > 1e-8 for i, row in enumerate(trace))):
        raise ValueError("Incomplete trajectory")
    if any(not 0 <= row[12] <= 1 for row in trace):
        raise ValueError("Invalid trajectory fraction")
    trace = trace[::round(.001 / spacing)]
    gap = [(row[0], row[13], 0) for row in trace]
    plots = (_plot(trace, "Circumference clear · %", ("Ring",), 12, 100)
             + _plot(gap, "Minimum clearance · mm", ("Ring bottom", "Plate"), 1, 1e3)
             + _plot(trace, "Vertical force · mN", ("Picker", "Receiver"), 9, 1e3))
    pads = ""
    if probe:
        pads = ('<div class="release">'
                + _plot(trace, "Picker normal force · mN", ("Outer", "Inner"), 1, 1e3)
                + _plot(trace, "Receiver normal force · mN", ("Outer", "Inner"), 3, 1e3)
                + _plot(trace, "Maximum overlap · µm", ("All contacts",), 11, 1e6) + "</div>")
    return plots, pads


def _contact(trials, pads):
    if "ratio" not in trials[0][1]:
        return ""
    seat = "opening" in trials[0][1]
    setup = ({"opening": "Opening force<br>on descent", "shallow_um": "Shallow<br>µm",
              "radial_um": "Radial<br>µm"} if seat else {"ratio": "Impedance<br>ratio"})
    heading = "Jaw opening and pad response" if seat else "Grip loss during the stroke"
    events = _table(trials, heading, {
        **setup, "pad_n_m": "Pad stiffness<br>N/m", "pad_tau_us": "Pad response<br>µs",
        "floor_tau_us": "Floor response<br>µs",
        "first_pad": "First pad lost", "first_loss_ms": "First loss<br>ms",
        "unload_ms": "Unloaded<br>ms", "impact_ms": "Impact<br>ms"})
    peaks = _table(trials, "Material drift and contact overlap", {
        "left_drift_m": "Picker drift<br>µm", "right_drift_m": "Receiver drift<br>µm",
        "pre_loss_m": "Before loss<br>µm", "pre_impact_m": "Before impact<br>µm",
        "floor_peak_m": "Floor after loss<br>µm", "overlap_m": "Entire trial<br>µm"})
    return f"""<h2>Pad response and floor impact</h2>
<p>Starting at 850 ms, the simulation tracks how far the ring slides down relative to each clip
until the first pad loses contact. Times are measured from the start of the trial.
A dash means the event did not occur. Overlap columns show peaks from the full simulation steps.</p>
{pads}{events}{peaks}"""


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
    probe = experiment in _PROBES
    label = "Maximum change across impedance ratios" if experiment == "peel" else "Maximum refinement change"
    comparison = f"<span>{label} · {change}</span>" if summary["max_change"] is not None else ""
    trials = _trials(run / "validation.csv", plate, experiment, duration)
    (case, nodes, step), recorded, _ = trials[0]
    if (dt != step or summary["outcome"] != recorded["outcome"]
            or summary["passed"] != all(flag == "Valid" for _, _, flag in trials)
            or summary["qualified"] and (probe or not summary["passed"] or not summary["replay_identical"]
                                         or recorded["outcome"] != "clear")):
        raise ValueError("Inconsistent peel summary")
    plots, pads = _plots(run / "trajectory.csv", duration, spacing, probe)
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
        "peel": "Still omits the joint lift. Short and mid test smaller strokes. "
                "Inward shifts the picker toward the center.",
        "peeldrop": "Unit repeats the original loss at impedance ratio 1. Floor varies the floor "
                    "response at the same fine timesteps. Failed impact rows cannot validate a hold.",
        "peelpad": "The controls vary pad response and frictional impedance at the nominal placement.",
        "peelseat": "All cases finish descending at 350 ms. Passive leaves the jaw opening force off. "
                    "In the other cases the jaws open for descent, then the springs close them during "
                    "a stationary pause. Compare pad stiffness, response time and picker placement.",
        "peelmesh": "Each placement repeats on a denser mesh and with a half-edge shift.",
        "peeltime": "Each placement repeats at smaller timesteps on the same mesh.",
    }
    replay = "identical" if summary["replay_identical"] else "mismatch"
    status = "Passed" if summary["passed"] else "Failed"
    qualified = "Passed" if summary["qualified"] else "Failed"
    qualification = ("<b>Diagnostic only</b>" if probe else
                     f'<b class="{qualified}">Qualification · {qualified}</b>')
    settings = (f' · Impedance ratio {recorded["ratio"]:g}' if "ratio" in recorded else "")
    title = {"peeldrop": "Grip loss and floor impact", "peelpad": "Peel pad response",
             "peelseat": "Jaw seating before the peel"}.get(experiment, "Coordinated peel")
    policy = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    page = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
{policy}<title>{title} · Plate {plate}</title><style>{_STYLE}</style></head><body>
<header>O-RING ROBOTICS · Plate {plate} · MuJoCo {version}</header>
<h1>{title}</h1>
<div class="results"><strong>{case.capitalize()} · {recorded["outcome"]}</strong>
<b class="{status}">Numerical checks · {status}</b>
{qualification}
{comparison}</div>
<p>The picker lifts first. At 850 ms both arms begin the coordinated lift.
The script commands a {recorded["stroke_mm"]:g} mm stroke and a hold from {hold*1000:g} to {duration*1000:g} ms.
{variants[experiment]}</p>
<p>Recorded case · {case}{settings} · {nodes} nodes · {dt*1e6:g} µs steps · Fivefold slow motion · Reset replay {replay}
· Plots sampled every 1 ms</p>
<main><div>{player(run.name, tag)}</div><div>{plots}</div></main>
{_contact(trials, pads)}
<h2>Groove clearance</h2>
<p>Clear fraction measures how much of the ring lies entirely above the plate surface.
Held clear and minimum gap use the lowest values during the final hold. Clear since marks
the start of uninterrupted positive clearance. A dash means clearance did not persist.
A clear result requires continuous grip and at least 0.5 mm under the entire ring throughout the hold.</p>
{peel}
<h2>Grip and contact</h2>
<p>Nominal insertion is 180 µm. The 35 µm shallow error leaves 145 µm.
Initial lift and slip cover the picker hold before the second arm rises.
Picker and receiver slip and mean upward forces cover the final 100 ms.
The tables use measurements from every simulation step.</p>
{grip}{checks}</body></html>
"""
    output = run / "report.html"
    output.write_text(page, encoding="utf-8")
    return output
