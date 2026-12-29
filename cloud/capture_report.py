"""Render native second-arm capture measurements and the recorded GitHub replay."""

import json
import math
from pathlib import Path
import re

from cloud.extraction_report import _change, _plot
from cloud.station_report import _numbers, _policy, _rows, player
from cloud.trials import CAPTURE, extraction_cases


TRACE = ("time_s,left_outer_n,left_inner_n,right_outer_n,right_inner_n,left_tip_m,right_tip_m,"
         "arc_m,right_arc_m,right_up_n,overlap_m,slip_m").split(",")
RELEASE = "case,time_s,outer_m_s,inner_m_s,outer_m,inner_m,outer_n,inner_n".split(",")
CHECKS = ("plate,tool,experiment,case,nodes,dt_s,shallow_um,radial_um,target_um,"
          "pad_n_m,pad_tau_us,release_ms,picker_hold_m,"
          "picker_slip_m,receiver_start_m,receiver_radius_m,left_release_ms,right_load_ms,"
          "shared_ms,right_outer_n,right_inner_n,right_up_n,left_residual_n,held_m,slip_m,"
          "left_gap_m,right_gap_m,overlap_m,tracking_m,strain,bend_m,transfer_min_m,peak_ms,"
          "peak_surface,plate_steps,rigid_pair,faults,valid,captured").split(",")
_FAULTS = ("slide stop", "unintended contact", "plate or tool strike", "clearance", "overlap",
           "strain", "tracking", "bend", "picker preload", "premature receiver load")
_EVENTS = ("left_release_ms", "right_load_ms", "peak_ms")
_SURFACES = ("none", "rigid", "floor", "wall", "picker", "receiver", "other")
_CONTROLS = ("open", "smooth", "supported")


def _trials(path, plate, experiment, duration):
    cases = extraction_cases(experiment, "hook")
    expected = {(case, nodes, step / 1e6) for nodes, step, case in cases}
    nodes, step, recorded = cases[0]
    trials = []
    for p, tool, exp, case, n, dt, *raw, pair, faults, valid, captured in _rows(path, CHECKS):
        key = case, int(n), float(dt)
        if (p, tool, exp) != (plate, "hook", experiment) or key not in expected:
            raise ValueError("Unexpected or duplicate capture trial")
        if not trials and key != (recorded, nodes, step / 1e6):
            raise ValueError("Unexpected recorded trial")
        expected.remove(key)
        if not re.fullmatch(r"none|[A-Za-z0-9_-]+[+/][A-Za-z0-9_-]+", pair):
            raise ValueError("Invalid rigid surface names")
        if valid not in ("0", "1") or captured not in ("0", "1") or (valid == "0" and captured == "1"):
            raise ValueError("Invalid capture flags")
        mask = int(faults)
        if not 0 <= mask < 1 << len(_FAULTS) or (mask == 0) != (valid == "1"):
            raise ValueError("Invalid fault mask")
        fields = dict(zip(CHECKS[6:-4], raw, strict=True))
        surface = fields.pop("peak_surface")
        values = dict(zip(fields, _numbers(fields.values()), strict=True))
        if any(values[name] <= 0 for name in ("pad_n_m", "pad_tau_us", "release_ms")):
            raise ValueError("Invalid pad or release setting")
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


def _release_plots(path, trials, experiment):
    steps = {case: dt for (case, _, dt), _, _ in trials
             if case in _CONTROLS or experiment == "slipout"}
    if not steps:
        return ""
    if not path.is_file():
        raise ValueError("Missing release measurements")
    counts = dict.fromkeys(steps, 0)
    traces = {"smooth": []}
    if experiment == "slipout":
        traces["legacy"] = []
    for case, *raw in _rows(path, RELEASE):
        if case not in steps:
            raise ValueError("Unexpected release trial")
        time, *values = _numbers(raw)
        elapsed = counts[case] * steps[case]
        if abs(time - .85 - elapsed) > 1e-8 or elapsed > .09 + 1e-8:
            raise ValueError("Invalid release time")
        if min(values[2:4]) < 0 or min(values[4:]) < -1e-10:
            raise ValueError("Invalid release contact measurement")
        counts[case] += 1
        if case in traces:
            traces[case].append([elapsed, *values])
    if any(counts[case] != 1 + round(.09 / dt) for case, dt in steps.items()):
        raise ValueError("Incomplete release measurements")

    groups = []
    for case, trace in traces.items():
        title = "Smooth · frictionless receiver" if case == "smooth" else "Legacy · rejected setting"
        plots = "".join(_plot(trace, label, ("Outer", "Inner"), index, scale)
                        for index, label, scale in ((1, "Slide velocity · mm/s", 1e3),
                                                    (3, "Penetration · µm", 1e6),
                                                    (5, "Normal force · mN", 1e3)))
        peak = max(trace, key=lambda row: max(row[3:5]))
        groups.append(f"""<h3>{title}</h3>
<p>Peak receiver penetration was {max(peak[3:5])*1e6:.4g} µm at {850+peak[0]*1e3:.6f} ms.</p>
<div class="release">{plots}</div>""")
    return f"""<section><h2>Receiver contact during release</h2>
<p>Time starts at the picker opening command, 850 ms into the trial. The plots show every
{steps["smooth"]*1e6:g} µs step through 940 ms.</p>{''.join(groups)}</section>"""


def _table(trials, caption, columns):
    def cell(field, value):
        if isinstance(value, str):
            return value
        if field in _EVENTS and value == -1:
            return "—"
        if field == "pad_n_m":
            return f"{value:g}"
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
    spacing = summary["trace_step_s"]
    if (plate not in ("A", "B") or summary["tool"] != "hook" or experiment not in CAPTURE
            or not isinstance(version, str) or not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", version)
            or any(type(summary[k]) is not bool for k in ("replay_identical", "passed", "qualified"))
            or outcome not in ("captured", "invalid", "miss")
            or any(type(v) not in (float, int) or not math.isfinite(v) for v in (duration, dt, hold))
            or spacing != 50e-6 or hold < .7 or abs(duration - hold - .1) > 1e-8):
        raise ValueError("Invalid capture metadata")
    change = _change(summary["max_change"])
    baseline = _change(summary["baseline_change"])
    trials = _trials(run / "validation.csv", plate, experiment, duration)
    (case, nodes, step), recorded, flag = trials[0]
    if (dt != step or (outcome == "invalid") != (flag == "Failed")
            or (outcome == "captured") != (recorded["captured"] == "Yes")):
        raise ValueError("Capture summary disagrees with trial flags")
    expected_outcome = "miss" if experiment == "slipout" else "captured"
    if summary["qualified"] and (not summary["passed"] or outcome != expected_outcome
                                 or summary["max_change"] is None or summary["max_change"] >= .1):
        raise ValueError("Inconsistent qualification")
    trace = [_numbers(row) for row in _rows(run / "trajectory.csv", TRACE)]
    if (not trace or abs(trace[-1][0] - duration) > 1e-8
            or any(abs(row[0] - i*spacing) > 1e-8 for i, row in enumerate(trace))):
        raise ValueError("Incomplete trajectory")
    trace = trace[::round(.001/spacing)]
    diagnostics = _release_plots(run / "release.csv", trials, experiment)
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
        "target_um": "Target height<br>µm", "pad_n_m": "Pad stiffness<br>N/m",
        "pad_tau_us": "Pad response<br>µs", "release_ms": "Opening duration<br>ms",
        "receiver_start_m": "Receiver start<br>µm",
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
        variants = ("Each placement is repeated with 192 nodes and a half-edge mesh rotation "
                    "in separate 25 µs trials.")
    elif experiment == "timing":
        title = "Handoff timestep sensitivity"
        variants = ("All three placements use 96 nodes at 25, 12.5 and 6.25 µs. "
                    f"The 50 µs trials still need valid transfers. We report their change "
                    f"separately from the 25 µs refinement. Their maximum change against "
                    f"6.25 µs is <strong>{baseline}</strong>.")
    elif experiment == "finest":
        title = "Handoff at 3.125 µs"
        variants = "All three placements use 96 nodes at 25, 6.25 and 3.125 µs."
    else:
        title = "Receiver slip-out"
        variants = ("The replay shows Smooth from 850 to 940 ms at 1/50 speed. "
                    "A miss is the expected result for this frictionless "
                    "control. Legacy repeats the rejected settings. The six other parameter probes "
                    "are stiff, fast, slow, quick, slow_new and firm. These seven diagnostic rows "
                    "retain their own flags and do not count toward qualification.")
    if experiment != "slipout":
        variants = ("A 35 µm shallow error leaves 145 µm at the limit. Edge adds a +50 µm radial "
                    "offset. " + variants)
    controls = ""
    if diagnostics:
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
<div class="results"><strong>{case.capitalize()} · {outcome}</strong>
<b class="{status}">Numerical checks · {status}</b>
<b class="{qualified}">Qualification · {qualified}</b>
<span>Maximum refinement change · {change}</span></div>
<p>The script commands the left picker to lift from 480 to 600 ms and hold through 700 ms.
It then closes the right receiver and releases the picker. The receiver-only hold runs
from {hold*1e3:g} to {duration*1e3:g} ms.</p>
<p>{case.capitalize()} replay · {nodes} nodes · {dt*1e6:g} µs steps · Reset replay {replay}
· Trajectory recorded every {spacing*1e6:g} µs · Overview plotted every 1 ms</p>
<main><div>{player(run.name, tag)}</div><div>{plots}</div></main>
{diagnostics}
<h2>Transfer</h2>
<p>Qualification requires the primary transfers, applicable controls and numerical checks to pass,
with less than 10% change under refinement. Load and release mark the start of the final
uninterrupted state. A dash means it did not persist.
Shared time counts continuous contact on all four pads up to the opening command at 850 ms,
provided the receiver stays loaded. Tables use every simulation step.</p>
{transfer}{loads}
<h2>Insertion and receiver height</h2>
<p>The picker targets 180 µm of insertion. The recorded receiver pad center targets
{recorded["target_um"]:g} µm above the initial ring center. {variants}</p>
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
.release{display:grid;gap:18px;grid-template-columns:repeat(3,minmax(0,1fr))}
h3{font-size:16px;margin:12px 0 6px}.release figure{margin-top:0}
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
@media(max-width:820px){main,.release{grid-template-columns:1fr;gap:10px}}
"""
