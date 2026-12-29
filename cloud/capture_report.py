"""Render native second-arm capture measurements and the nominal GitHub replay."""

import json
import math
from pathlib import Path
import re

from cloud.extraction_report import _change, _plot
from cloud.station_report import _numbers, _policy, _rows, player
from cloud.trials import CAPTURE, extraction_cases


TRACE = ("time_s,left_outer_n,left_inner_n,right_outer_n,right_inner_n,left_tip_m,right_tip_m,"
         "arc_m,right_arc_m,right_up_n,overlap_m,slip_m").split(",")
CHECKS = ("plate,tool,experiment,case,nodes,dt_s,shallow_um,radial_um,target_um,picker_hold_m,"
          "picker_slip_m,receiver_start_m,receiver_radius_m,left_release_ms,right_load_ms,"
          "shared_ms,right_outer_n,right_inner_n,right_up_n,left_residual_n,held_m,slip_m,"
          "left_gap_m,right_gap_m,overlap_m,tracking_m,strain,bend_m,transfer_min_m,peak_ms,"
          "peak_surface,plate_steps,rigid_pair,faults,valid,captured").split(",")
_FAULTS = ("slide stop", "unintended contact", "plate or tool strike", "clearance", "overlap",
           "strain", "tracking", "bend", "picker preload", "premature receiver load")
_EVENTS = ("left_release_ms", "right_load_ms", "peak_ms")
_SURFACES = ("none", "rigid", "floor", "wall", "picker", "receiver", "other")


def _trials(path, plate, experiment, duration):
    expected = {(case, nodes, step / 1e6)
                for nodes, step, case in extraction_cases(experiment, "hook")}
    trials = []
    for p, tool, exp, case, n, dt, *raw, pair, faults, valid, captured in _rows(path, CHECKS):
        key = case, int(n), float(dt)
        if (p, tool, exp) != (plate, "hook", experiment) or key not in expected:
            raise ValueError("Unexpected or duplicate capture trial")
        if not trials and key != ("nominal", 96, 50e-6):
            raise ValueError("Unexpected recorded trial")
        expected.remove(key)
        if not re.fullmatch(r"none|[A-Za-z0-9_-]+[+/][A-Za-z0-9_-]+", pair):
            raise ValueError("Invalid rigid surface names")
        if valid not in ("0", "1") or captured not in ("0", "1") or (valid == "0" and captured == "1"):
            raise ValueError("Invalid capture flags")
        mask = int(faults)
        if not 0 <= mask < 1 << len(_FAULTS):
            raise ValueError("Invalid fault mask")
        fields = dict(zip(CHECKS[6:-4], raw, strict=True))
        surface = fields.pop("peak_surface")
        values = dict(zip(fields, _numbers(fields.values()), strict=True))
        if surface not in _SURFACES or (surface == "none") != (values["peak_ms"] == -1):
            raise ValueError("Invalid peak contact surface or time")
        for name in (*_EVENTS, "shared_ms"):
            if name in _EVENTS and values[name] == -1:
                continue
            if not 0 <= values[name] <= duration * 1e3 + 1e-8:
                raise ValueError("Event time outside the trial")
        if not values["plate_steps"].is_integer() or values["plate_steps"] < 0:
            raise ValueError("Invalid step count")
        values.update(peak_surface=surface, rigid_pair=pair, captured="Yes" if captured == "1" else "No",
                      faults=", ".join(label for i, label in enumerate(_FAULTS) if mask & (1 << i)) or "—")
        trials.append((key, values, "Valid" if valid == "1" else "Failed"))
    if expected:
        raise ValueError("Incomplete capture sweep")
    return trials


def _table(trials, caption, columns):
    def cell(field, value):
        if isinstance(value, str):
            return value
        if field in _EVENTS and value == -1:
            return "—"
        if field.endswith("_m"):
            return f"{value * 1e6:.6g}"
        if field.endswith("_n"):
            return f"{value * 1e3:.6g}"
        if field == "strain":
            return f"{value:.3%}"
        return f"{value:.8g}"

    header = "".join(f'<th scope="col">{label}</th>' for label in columns.values())
    rows = []
    for (case, n, dt), values, flag in trials:
        cells = "".join(f"<td>{cell(field, values[field])}</td>" for field in columns)
        rows.append(f'<tr class="{flag}"><th scope="row">{case}</th><td>{n}</td>'
                    f'<td>{dt*1e6:g}</td>{cells}<td>{flag}</td></tr>')
    return f"""<div class="scroll" tabindex="0"><table><caption>{caption}</caption>
<thead><tr><th>Case</th><th>Nodes</th><th>Step<br>µs</th>{header}<th>Numerics</th></tr></thead>
<tbody>{''.join(rows)}</tbody></table></div>"""


def render_report(run: Path, tag: str) -> Path:
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    plate, experiment = summary["plate"], summary["experiment"]
    version, outcome = summary["mujoco_version"], summary["outcome"]
    duration, dt, hold = summary["duration_s"], summary["timestep_s"], summary["hold_start_s"]
    if (plate not in ("A", "B") or summary["tool"] != "hook" or experiment not in CAPTURE
            or not isinstance(version, str) or not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", version)
            or any(type(summary[k]) is not bool for k in ("replay_identical", "passed", "qualified"))
            or outcome not in ("captured", "invalid", "miss")
            or any(type(v) not in (float, int) or not math.isfinite(v) for v in (duration, dt, hold))
            or dt != 50e-6 or hold < .7 or abs(duration - hold - .1) > 1e-8):
        raise ValueError("Invalid capture metadata")
    change = _change(summary["max_change"])
    trials = _trials(run / "validation.csv", plate, experiment, duration)
    _, nominal, flag = trials[0]
    if ((outcome == "invalid") != (flag == "Failed")
            or (outcome == "captured") != (nominal["captured"] == "Yes")
            or (summary["qualified"] and (not summary["passed"] or outcome != "captured"))):
        raise ValueError("Capture summary disagrees with trial flags")
    trace = [_numbers(row) for row in _rows(run / "trajectory.csv", TRACE)]
    if (not trace or abs(trace[-1][0] - duration) > 1e-8
            or any(abs(row[0] - i*dt) > 1e-8 for i, row in enumerate(trace))):
        raise ValueError("Incomplete trajectory")
    trace = trace[::round(.001/dt)]
    plots = (_plot(trace, "Picker pad loads · mN", ("Outer", "Inner"), 1, 1e3)
             + _plot(trace, "Receiver pad loads · mN", ("Outer", "Inner"), 3, 1e3)
             + _plot(trace, "Ring lift · µm", ("Picker", "Receiver"), 7, 1e6))
    transfer = _table(trials, "Load transfer and receiver hold", {
        "right_load_ms": "Receiver load<br>ms", "left_release_ms": "Picker release<br>ms",
        "shared_ms": "Shared load<br>ms", "held_m": "Held lift<br>µm",
        "slip_m": "Slip<br>µm", "transfer_min_m": "Min since 700 ms<br>µm", "captured": "Captured"})
    loads = _table(trials, "Pad loads and residual force", {
        "right_outer_n": "Receiver outer<br>mN", "right_inner_n": "Receiver inner<br>mN",
        "right_up_n": "Receiver upward<br>mN", "left_residual_n": "Picker residual<br>mN"})
    setup = _table(trials, "Positioning and picker hold", {
        "shallow_um": "Shallow error<br>µm", "radial_um": "Radial offset<br>µm",
        "target_um": "Target height<br>µm", "receiver_start_m": "Receiver start<br>µm",
        "receiver_radius_m": "Receiver radius<br>µm", "picker_hold_m": "Held lift<br>µm",
        "picker_slip_m": "Slip<br>µm"})
    checks = _table(trials, "Clearance and contact checks", {
        "left_gap_m": "Picker gap<br>µm", "right_gap_m": "Receiver gap<br>µm",
        "overlap_m": "Peak overlap<br>µm", "peak_ms": "Peak time<br>ms",
        "peak_surface": "Peak surface", "tracking_m": "Tracking error<br>µm",
        "strain": "Strain", "bend_m": "Bend<br>µm", "plate_steps": "Plate steps",
        "rigid_pair": "Rigid pair", "faults": "Faults"})
    if experiment == "capture":
        title = "Second-arm capture"
        variants = "Lower and higher vary the receiver height. Inward uses a −50 µm radial offset."
    elif experiment == "handoff":
        title = "Handoff refinement"
        variants = ("Each placement is repeated with 192 nodes, a 25 µs step and a half-edge "
                    "mesh rotation in separate trials.")
    else:
        title = "Handoff timestep sensitivity"
        variants = "All three placements use 96 nodes at 50, 12.5 and 6.25 µs."
    controls = ""
    if experiment != "timing":
        control_step = next(key[2] for key, _, _ in trials if key[0] == "supported")
        controls = f"""<p>Open keeps the receiver clear. Smooth removes friction at the receiver.
Supported repeats the nominal motion. These three controls use {control_step*1e6:g} µs steps
and a 35 µs response for plate contact. Compare Supported with the nominal trial at the
same timestep to isolate the effect of the faster contact response.</p>"""
    replay = "identical" if summary["replay_identical"] else "mismatch"
    status = "Passed" if summary["passed"] else "Failed"
    qualified = "Passed" if summary["qualified"] else "Failed"
    policy = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    page = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
{policy}<title>{title} · Plate {plate}</title><style>{_STYLE}</style></head><body>
<header>O-RING ROBOTICS · Plate {plate} · MuJoCo {version}</header>
<h1>{title}</h1>
<div class="results"><strong>Nominal · {outcome}</strong>
<b class="{status}">Numerical checks · {status}</b>
<b class="{qualified}">Qualification · {qualified}</b>
<span>Maximum refinement change · {change}</span></div>
<p>The script commands the left picker to lift from 480 to 600 ms and hold through 700 ms.
It then closes the right receiver and releases the picker. The receiver-only hold runs
from {hold*1e3:g} to {duration*1e3:g} ms.</p>
<p>Nominal replay · 96 nodes · 50 µs steps · Reset replay {replay} · Plots sampled every 1 ms</p>
<main><div>{player(run.name, tag)}</div><div>{plots}</div></main>
<h2>Transfer</h2>
<p>Qualification requires every primary case to transfer the ring and pass the numerical checks.
Load and release mark the start of the final uninterrupted state. A dash means it did not persist.
Shared time counts continuous contact on all four pads up to the opening command at 850 ms,
provided the receiver stays loaded. Tables use every simulation step.</p>
{transfer}{loads}
<h2>Insertion and receiver height</h2>
<p>The picker targets 180 µm of insertion. A 35 µm shallow error leaves 145 µm at the limit.
Edge combines that error with a +50 µm radial offset. The nominal receiver pad center targets
{nominal["target_um"]:g} µm above the initial ring center. {variants}</p>
{controls}{setup}
<p>Peak time and surface identify the largest overlap during each trial.</p>
{checks}</body></html>
"""
    output = run / "report.html"
    output.write_text(page, encoding="utf-8")
    return output


_STYLE = """
*{box-sizing:border-box}body{margin:auto;max-width:1360px;padding:24px 4vw;color:#152f3a;
font:15px/1.5 system-ui,sans-serif;font-variant-numeric:tabular-nums}
header{color:#00685e;font-weight:bold;border-bottom:1px solid #c5d4d4;padding-bottom:10px}
h1,h2,figure{margin:0}h1{margin:10px 0;font-size:clamp(28px,4vw,42px);letter-spacing:-.04em}
h2{margin-top:20px;font-size:21px}p{margin:6px 0;max-width:108ch;color:#415a64}
.results,figcaption{display:flex;flex-wrap:wrap;gap:6px 18px;align-items:center}
.results{background:#edf5f4;padding:12px 16px;margin-bottom:12px}
main{display:grid;grid-template-columns:1.2fr 1fr;gap:24px;align-items:center;margin-top:16px}
main>div{min-width:0}video,svg{display:block;width:100%}video{background:#142c34;aspect-ratio:64/45}
figure+figure{margin-top:12px}figcaption b{margin-right:auto}
figcaption span:before{content:"";display:inline-block;width:18px;margin-right:6px;
border-top:3px solid #007069;vertical-align:middle}figcaption span+span:before{border-top:2px dashed #bd531f}
svg{fill:#415a64;font-size:13px}polyline{fill:none;stroke:#007069;stroke-width:2}
polyline+polyline{stroke:#bd531f;stroke-dasharray:5 3}svg line{display:none}
a,.Passed{color:#00685e}.Failed{color:#992f0a}tr.Failed{background:#fff1e9}
.scroll{overflow:auto;margin:16px 0}table{border-collapse:collapse;width:100%;text-align:right;font-size:14px}
td,th{padding:6px 9px;border-bottom:1px solid #d5e1e1;white-space:nowrap}
th{vertical-align:bottom}thead tr{background:#ecf4f3}tbody tr.Valid{background:white}
tr>:first-child,caption{text-align:left;position:sticky;left:0;background:inherit}
caption{padding-bottom:6px;font-size:16px;font-weight:650}
@media(max-width:820px){main{grid-template-columns:1fr;gap:10px}}
"""
