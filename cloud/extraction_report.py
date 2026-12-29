"""Display the C++ side-contact and retention sweeps beside the GitHub replay."""

import json
import math
from pathlib import Path
import re
from string import Template

from cloud.station_report import _numbers, _policy, _rows, player
from cloud.trials import SHALLOW, extraction_cases


TRACE = "time_s,tip_n,heel_n,radial_n,vertical_n,tip_z_m,lift_m,overlap_m".split(",")
CHECKS = ("plate,tool,experiment,case,nodes,dt_s,tip_n,heel_n,radial_n,vertical_n,peak_n,"
          "overlap_m,tracking_m,plate_steps,missed_steps,peak_lift_m,held_lift_m,retained_ms,"
          "slip_m,tip_gap_m,shaft_gap_m,rigid_time_s,rigid_pair,reaction_n,first_loss_ms,"
          "last_load_ms,peak_up_n,mean_up_n,peak_radial_n,faults,valid").split(",")
_BLADE = ("bend", "tolerance", "margin", *SHALLOW)
_NO_LIFT = ("flank", "seat", "bend")
_TITLES = {
    "flank": "Hook side contact", "lift": "Scripted lift and retention",
    "replay": "Probe replay at the previous pitch", "seat": "Passive hook seating",
    "clasp": "Passive hook lift and retention", "bend": "Blade compliance during seating",
    "tolerance": "Lift under positioning errors", "margin": "Lift at the clearance limits",
    "depth": "Shallow seating across meshes and timesteps",
    "refine": "Shallow seating at 12.5 µs", "threshold": "Shallow seating at 6.25 µs",
    "damping": "Sensitivity to blade damping",
}
_SETUP = ("radial_um", "tangent_um", "depth_um", "pitch_deg", "young_gpa")
_BENDING = ("outer_bend_m", "inner_bend_m", "outer_hold_m", "inner_hold_m", "stress_pa")
_BLADE_RESULTS = (*_BENDING, "shape_gap_m", "retained_ok", *CHECKS[-2:])
BLADE_CHECKS = [*CHECKS[:-2], *_SETUP, *_BLADE_RESULTS]
LIMIT_CHECKS = [*CHECKS[:-2], *_SETUP, "damping_ratio", *_BLADE_RESULTS]
_FAULTS = ("slide limit", "early lift", "unintended contact", "preload", "late contact state",
           "rigid contact", "clearance", "overlap", "strain", "tracking",
           "excessive bend", "shape margin")
_LOADS = ("tip_n", "heel_n", "radial_n", "vertical_n", "peak_n")
_CHECKS = ("overlap_m", "tracking_m", "plate_steps", "missed_steps")
_HOLD = ("peak_lift_m", "held_lift_m", "retained_ms", "slip_m")
_GAPS = ("tip_gap_m", "shaft_gap_m", "rigid_time_s", "rigid_pair", "reaction_n")
_ASCENT = ("first_loss_ms", "last_load_ms", "peak_up_n", "mean_up_n", "peak_radial_n")
_EVENTS = ("rigid_time_s", "first_loss_ms", "last_load_ms")
_LABELS = {
    "tip_n": "Tip", "heel_n": "Heel", "radial_n": "Radial", "vertical_n": "Vertical",
    "peak_n": "Peak", "overlap_m": "Overlap", "tracking_m": "Tip error",
    "plate_steps": "Rigid contact", "missed_steps": "Missed", "peak_lift_m": "Peak lift",
    "held_lift_m": "Held lift", "retained_ms": "Retained", "slip_m": "Slip",
    "tip_gap_m": "Tip gap", "shaft_gap_m": "Shaft gap", "rigid_time_s": "First contact",
    "rigid_pair": "Rigid surfaces", "reaction_n": "Reaction", "first_loss_ms": "First loss",
    "last_load_ms": "Last load", "peak_up_n": "Peak vertical", "mean_up_n": "Mean vertical",
    "peak_radial_n": "Peak |radial|",
    "radial_um": "Radial", "tangent_um": "Tangent", "depth_um": "Depth",
    "pitch_deg": "Pitch change", "young_gpa": "Young’s modulus", "damping_ratio": "Damping ratio",
    "outer_bend_m": "Outer peak", "inner_bend_m": "Inner peak",
    "outer_hold_m": "Outer mean", "inner_hold_m": "Inner mean",
    "stress_pa": "Peak stress", "shape_gap_m": "Corrected gap", "retained_ok": "Retained",
}
_UNITS = {"n": ("mN", 1e3), "m": ("µm", 1e6), "ms": ("ms", 1), "s": ("ms", 1e3),
          "steps": ("steps", 1), "um": ("µm", 1), "deg": ("°", 1), "gpa": ("GPa", 1),
          "pa": ("MPa", 1e-6)}


def _trials(path, plate, tool, experiment, duration):
    cases = extraction_cases(experiment, tool)
    expected = {(case, n, us / 1e6) for n, us, case in cases}
    columns = BLADE_CHECKS if experiment in _BLADE else CHECKS
    if experiment in SHALLOW:
        columns = LIMIT_CHECKS
    trials = []
    for p, t, e, case, n, dt, *raw, valid in _rows(path, columns):
        key = case, int(n), float(dt)
        if ((p, t, e) != (plate, tool, experiment) or key not in expected or valid not in ("0", "1")):
            raise ValueError("Unexpected trial, duplicate or invalid flag")
        expected.remove(key)
        fields = dict(zip(columns[6:-1], raw, strict=True))
        pair = fields.pop("rigid_pair")
        if not re.fullmatch(r"none|[A-Za-z0-9_-]+[+/][A-Za-z0-9_-]+", pair):
            raise ValueError("Invalid rigid surface names")
        values = dict(zip(fields, _numbers(fields.values()), strict=True))
        values["rigid_pair"] = pair
        if experiment in SHALLOW:
            if not trials and key != (cases[0][2], 96, 50e-6):
                raise ValueError("Unexpected recorded trial")
            if values["damping_ratio"] < 0:
                raise ValueError("Negative damping ratio")
        for field in _EVENTS:
            limit = duration if field == "rigid_time_s" else duration * 1000
            if values[field] != -1 and not 0 <= values[field] <= limit + 1e-9:
                raise ValueError("Event time outside the trial")
        for field in ("plate_steps", "missed_steps"):
            if not values[field].is_integer() or values[field] < 0:
                raise ValueError("Invalid step count")
        if not values["faults"].is_integer() or not 0 <= values["faults"] < 1 << len(_FAULTS):
            raise ValueError("Invalid fault mask")
        if experiment in _BLADE:
            if any(values[field] < 0 for field in ("young_gpa", *_BENDING)):
                raise ValueError("Negative modulus, deflection magnitude or peak bending stress")
            if (fields["retained_ok"] not in ("0", "1")
                    or (values["retained_ok"] and (valid != "1" or experiment in _NO_LIFT))):
                raise ValueError("Invalid retention result")
        trials.append((key, values, "Valid" if valid == "1" else "Failed"))
    if expected:
        raise ValueError("Incomplete trial sweep")
    return trials


def _table(trials, caption, fields):
    def column(name):
        if name in ("rigid_pair", "retained_ok", "damping_ratio"):
            return f'<th scope="col">{_LABELS[name]}</th>'
        unit, _ = _UNITS[name.rsplit("_", 1)[1]]
        return f'<th scope="col">{_LABELS[name]}<br>{unit}</th>'

    def format_value(name, value):
        if name == "rigid_pair":
            return value
        if name == "retained_ok":
            return "Yes" if value else "No"
        if name == "damping_ratio":
            return f"{value:g}"
        if name == "young_gpa" and value == 0:
            return "Rigid"
        _, scale = _UNITS[name.rsplit("_", 1)[1]]
        if name in _EVENTS:
            return "—" if value == -1 else f"{value * scale:.9g}"
        if name == "slip_m":
            return f"{value * scale:.8g}"
        return f"{value * scale:.5g}"

    header = "".join(column(name) for name in fields)
    rows = []
    for (case, n, dt), values, flag in trials:
        cells = "".join(f"<td>{format_value(name, values[name])}</td>" for name in fields)
        rows.append(f'<tr class="{flag}"><th scope="row">{case}</th><td>{n}</td>'
                    f'<td>{dt*1e6:g}</td>{cells}<td>{flag}</td></tr>')
    return f"""<div class="scroll" tabindex="0"><table><caption>{caption}</caption>
<thead><tr><th>Case</th><th>Nodes</th><th>Step<br>µs</th>{header}<th>Numerics</th></tr></thead>
<tbody>{''.join(rows)}</tbody></table></div>"""


def _blade_tables(trials, lift, preload, limit):
    fields = (*_SETUP, "shape_gap_m")
    note = " The rigid reference disables blade bending."
    if limit:
        fields = (*_SETUP, "damping_ratio", "shape_gap_m", "slip_m", "retained_ok")
        note = (" Negative depth means shallower seating. Damping ratios are assumptions for the "
                "unloaded blade mode. A ratio of one means critical damping. Compare only "
                "numerically valid rows. Sampled depths can bracket the slip limit, but the exact "
                "cutoff depends on the mesh and timestep.")
    elif lift:
        fields += ("retained_ok",)
        note += (" Each row reports whether that trial retained the ring with uninterrupted load. "
                 "The core qualification above applies to the specified group of tests.")
    return ("""<section><h2>Positioning and blade response</h2>
<p>Positive radial offsets move outward, positive tangential offsets move along +Y and positive
depth offsets move down. Pitch is relative to the nominal angle.
The corrected gap is the minimum clearance after the beam correction."""
            + note + "</p>" + _table(trials, "Offsets and clearance", fields)
            + f"""<p>Peak values use the largest absolute bend of each blade. The means use absolute
deflections during the {preload} preload. The beam model estimates peak bending stress.</p>"""
            + _table(trials, "Blade deflection and stress", _BENDING) + "</section>")


def _plot(trace, title, labels, index, scale):
    duration = trace[-1][0]
    series = [[row[i]*scale for row in trace] for i in range(index, index+len(labels))]
    low, high = min(0, *map(min, series)), max(0, *map(max, series))
    if high == low:
        high = 1
    lines = []
    for values in series:
        points = " ".join(f"{60+420*r[0]/duration:.2f},{8+84*(high-v)/(high-low):.2f}"
                          for r, v in zip(trace, values))
        lines.append(f'<polyline points="{points}"/>')
    legend = "".join(f"<span>{label}</span>" for label in labels)
    return f"""<figure><figcaption><b>{title}</b>{legend}</figcaption>
<svg viewBox="0 0 510 120" role="img" aria-label="{title} over {duration*1000:g} milliseconds">
<path d="M60 8H480M60 50H480M60 92H480" stroke="#ccdcdc"/>
<g text-anchor="end"><text x="54" y="13">{high:.3g}</text><text x="54" y="55">{(low+high)/2:.3g}</text>
<text x="54" y="97">{low:.3g}</text></g><text x="60" y="114">0</text>
<text x="270" y="114" text-anchor="middle">{duration*500:g}</text>
<text x="480" y="114" text-anchor="end">{duration*1000:g} ms</text>{''.join(lines)}
<line x1="60" x2="60" y1="3" y2="96" stroke="#152f3a"/></svg></figure>"""


def _change(value):
    if value is None:
        return "undefined"
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError("Invalid refinement result")
    return f"{value:.2%}"


def _blade_refinement(summary):
    comparisons = (
        ("fine_time", "50 to 12.5 µs"),
        ("finest_time", "50 to 6.25 µs"),
        ("last_halving", "12.5 to 6.25 µs"),
        ("smooth_time", "Frictionless, 50 to 12.5 µs"),
        ("outer_mesh", "Outward, 96 to 192 nodes"),
        ("outer_time", "Outward, 50 to 25 µs"),
    )
    changes = [f"{label} <strong>{_change(summary[name + '_change'])}</strong>"
               for name, label in comparisons if name + "_change" in summary]
    ratio = summary.get("damping_ratio")
    if ratio is not None:
        if type(ratio) not in (float, int) or not math.isfinite(ratio) or ratio < 0:
            raise ValueError("Invalid modal damping ratio")
        changes.append(f"Assumed modal damping ratio <strong>{ratio:g}</strong>")
    return "<p>" + " · ".join(changes) + "</p>" if changes else ""


def render_report(run: Path, tag: str) -> Path:
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    plate, tool, experiment = summary["plate"], summary["tool"], summary["experiment"]
    version, outcome = summary["mujoco_version"], summary["outcome"]
    duration, dt = _numbers([summary["duration_s"], summary["timestep_s"]])
    lift_start = summary.get("lift_start_s", .18)
    blade = experiment in _BLADE
    shallow = experiment in SHALLOW
    lift = experiment not in _NO_LIFT
    clip = blade or experiment in ("seat", "clasp")
    if (plate not in ("A", "B") or tool not in ("hook", "probe") or experiment not in _TITLES
            or (experiment not in ("lift", "replay") and tool != "hook") or (experiment == "replay" and tool != "probe")
            or (blade and type(summary.get("qualified")) is not bool)
            or type(lift_start) not in (int, float) or not .03 <= lift_start < duration
            or (lift and duration <= lift_start + .1) or type(summary["passed"]) is not bool
            or type(summary["replay_identical"]) is not bool or dt != 50e-6 or duration <= 0
            or not isinstance(version, str) or not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", version)
            or outcome not in ("validated", "invalid", "miss", "slip", "temporary", "retained", "strike", "unstable")):
        raise ValueError("Invalid experiment metadata")
    trace = [_numbers(row) for row in _rows(run / "trajectory.csv", TRACE)]
    spacing = dt if lift else .001
    if (len(trace) < 2 or abs(trace[-1][0] - duration) > 1e-8
            or any(abs(row[0] - i*spacing) > 1e-8 for i, row in enumerate(trace))):
        raise ValueError("Incomplete trajectory")
    trace = trace[::round(.001/spacing)]
    trials = _trials(run / "validation.csv", plate, tool, experiment, duration)
    if shallow:
        (case, _, _), values, _ = trials[0]
        if summary.get("recorded_case") != case:
            raise ValueError("Recording disagrees with the first trial")
        recording = (f'The video shows <strong>{case}</strong> with radial offset '
                     f'{values["radial_um"]:g} µm, depth offset {values["depth_um"]:g} µm '
                     f'and damping ratio {values["damping_ratio"]:g}.')
        comparison = "<h2>Loads and retention</h2>"
    else:
        recording = "The video shows the nominal case."
        comparison = f"""<h2>Refinement and controls</h2>
<p>Maximum changes were <strong>{_change(summary["mesh_change"])}</strong> from 96 to 192 nodes,
<strong>{_change(summary["time_change"])}</strong> from 50 to 25 µs and
<strong>{_change(summary["phase_change"])}</strong> after rotating the mesh by half an edge.</p>"""
        if blade:
            comparison += _blade_refinement(summary)
    failed = []
    for (case, n, step), row, flag in trials:
        if flag == "Failed":
            labels = [label for i, label in enumerate(_FAULTS) if int(row["faults"]) & (1 << i)]
            failed.append(f"{case} ({n} nodes, {step * 1e6:g} µs) {' / '.join(labels)}".strip())
    qualification = ""
    if blade:
        label = "Sweep qualification" if shallow else "Core qualification"
        result = "Passed" if summary["qualified"] else "Failed"
        qualification = f'<b class="{result}">{label} · {result}</b>'
    lift_ms = lift_start * 1000
    preload = f"{lift_ms - 30:g}–{lift_ms:g} ms"
    hold = ""
    if lift:
        control = ("The nominal hook rolls inward. The vertical case repeats the lift without the roll."
                   if tool == "hook" else "The outward offset is repeated at 192 nodes to check mesh sensitivity.")
        if clip:
            control = "Both pads must stay loaded to count the lift and the full hold."
            if blade:
                control += " Slip must stay at or below 100 µm."
            if experiment == "clasp":
                control = "The shallow control stops at the equator. " + control
        hold = (_HOLD_NOTE.format(lift=lift_ms, start=duration * 1000 - 100, end=duration * 1000, control=control)
                + _table(trials, "Load loss and force on the ring", _ASCENT)
                + _table(trials, "Lift and retention", _HOLD))
    page = _PAGE.substitute(
        policy=_policy(tag), player=player(run.name, tag), version=version, plate=plate, tool=tool,
        title=_TITLES[experiment], qualification=qualification,
        blades=_blade_tables(trials, lift, preload, shallow) if blade else "", preload=preload,
        geometry=("The orange outer pad is the tip. The teal inner finger is the heel. "
                  "Tip error follows the fixed midpoint of the two slides." if clip else ""),
        valid=len(trials) - len(failed), total=len(trials),
        failures=f'<p class="Failed">Failed cases include {", ".join(failed)}.</p>' if failed else "",
        duration=f"{duration*1e3:g}", replay="identical" if summary["replay_identical"] else "mismatch",
        status="Passed" if summary["passed"] else "Failed", outcome=outcome,
        recording=recording, comparison=comparison,
        normal=_plot(trace, "Normal load · mN", ("Tip", "Heel") if tool == "hook" else ("Tip",), 1, 1e3),
        force=_plot(trace, "Force on ring · mN", ("Radial", "Vertical"), 3, 1e3),
        motion=_plot(trace, "Ring lift · µm", ("Lift",), 6, 1e6),
        loads=_table(trials, "Contact loads", _LOADS),
        checks=_table(trials, "Tracking and contact", _CHECKS),
        gaps=_table(trials, "Clearance and first rigid contact", _GAPS), hold=hold)
    output = run / "report.html"
    output.write_text(page, encoding="utf-8")
    return output


_HOLD_NOTE = """<h2>Ascent and hold</h2>
<p>The tool rises from {lift:g} to {start:g} ms, then holds until {end:g} ms. {control}</p>
<p>The peak and mean vertical forces are signed and cover the ascent. Peak radial force is
the largest absolute value from {lift:g} ms through the hold. First loss and last load use
elapsed time from the start of the trial. A dash means the event did not occur.</p>
<p>
Peak lift counts only loaded samples from {lift:g} ms onward. Held lift is the minimum rise
throughout the hold. Retained time requires at least 0.5 mm of lift and continuous contact.
Slip measures the largest loss in ring height relative to the tool since the start of the hold.</p>"""


_PAGE = Template("""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
$policy
<title>$title · Plate $plate · $tool</title>
<style>
*{box-sizing:border-box}body{margin:auto;max-width:1380px;padding:24px 4vw;color:#152f3a;
font:15px/1.5 system-ui,sans-serif;font-variant-numeric:tabular-nums}
header,figcaption,.results{display:flex;flex-wrap:wrap;gap:6px 18px;align-items:center}
header{justify-content:space-between;border-bottom:1px solid #c5d4d4;padding-bottom:12px}
header b{letter-spacing:.08em;color:#007069}header,p,figcaption,aside{font-size:14px;color:#415a64}
h1,h2,figure{margin:0}h1{font-size:clamp(28px,4vw,44px);letter-spacing:-.04em;margin-top:12px}
h2{font-size:21px;letter-spacing:-.02em}p{margin:4px 0 12px;max-width:100ch}
.results,aside{background:#edf5f4;padding:12px 16px;margin:16px 0}
main{display:grid;grid-template-columns:1.2fr 1fr;gap:24px;align-items:center}main>div{min-width:0}
video,svg{display:block;width:100%}video{background:#142c34;aspect-ratio:64/45;border-radius:5px}
a,.Passed,.Valid td:last-child{color:#00685e}.Failed{color:#992f0a}tr.Failed{background:#fff1e9}
figure+figure{margin-top:10px}figcaption b{margin-right:auto;color:#152f3a}
figcaption span:before{content:"";display:inline-block;width:18px;margin-right:6px;
border-top:3px solid #007069;vertical-align:middle}figcaption span+span:before{border-top:2px dashed #bd531f}
svg{margin-top:5px;fill:#415a64;font-size:13px}polyline{fill:none;stroke:#007069;stroke-width:2.2}
polyline+polyline{stroke:#bd531f;stroke-dasharray:5 3;stroke-width:2}
section{border-top:1px solid #c5d4d4;margin-top:18px;padding-top:14px}
.scroll{overflow:auto;margin:16px 0}table{border-collapse:collapse;width:100%;text-align:right;font-size:14px}
td,th{padding:6px 10px;border-bottom:1px solid #d5e1e1;white-space:nowrap}
th{vertical-align:bottom}thead tr{background:#ecf4f3}tbody tr.Valid{background:white}
tr>:first-child,caption{text-align:left;position:sticky;left:0;background:inherit}
caption{padding-bottom:6px;font-size:16px;font-weight:650}
@media(max-width:820px){main{grid-template-columns:1fr;gap:4px}}
</style></head><body>
<header><b>O-RING ROBOTICS</b><span>MuJoCo $version · Plate $plate · $tool</span></header>
<h1>$title</h1>
<p>$duration ms simulated · 96 nodes · 50 µs timestep · Plotted every 1 ms · Replay after reset <b>$replay</b></p>
<div class="results"><b class="$status">Numerical screen · $status</b><span>Recorded trial · $outcome</span>
<span>$valid of $total cases valid</span>$qualification</div>
$failures
<p>$recording Tables use every physics step, including those between plotted samples.</p>
<main><div>$player</div><div>$normal$force$motion</div></main>
$blades
<section>$comparison
<p>Tip and heel are separate normal loads. Radial and vertical show the resultant force on the ring.
Positive values point inward and upward, respectively. The first four force columns average the $preload preload.
$geometry Peaks include the steps between plotted samples. Lift tracks the largest local rise of the ring
centerline near the tool from its starting height.</p>
$loads$hold
<h2>Clearance and tracking</h2>
<p>Gaps are the smallest signed distances during the stroke. A nonpositive bound fails the clearance check.
The first active rigid contact gives the time from trial start, the pair of surfaces and the
reaction force at that instant. A dash means no contact was recorded.</p>
$gaps$checks
<aside>Numerical checks cover the simulated trial. Review failed rows before interpreting the outcome.
The fixed-radius ring omits local flattening and self-contact.</aside></section>
<script>
const video=document.querySelector("video"), lines=document.querySelectorAll("svg line");
function cursor(){
  if(!Number.isFinite(video.duration) || !video.duration)return;
  const x=60+420*video.currentTime/video.duration;
  for(const line of lines){line.setAttribute("x1",x);line.setAttribute("x2",x)}
}
video.ontimeupdate=cursor;video.onseeked=cursor;
</script></body></html>
""")
