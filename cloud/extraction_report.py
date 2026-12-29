"""Display the C++ side-contact and retention sweeps beside the GitHub replay."""

import json
import math
from pathlib import Path
import re
from string import Template

from cloud.station_report import _numbers, _policy, _rows, player


TRACE = "time_s,tip_n,heel_n,radial_n,vertical_n,tip_z_m,lift_m,overlap_m".split(",")
CHECKS = ("plate,tool,experiment,case,nodes,dt_s,tip_n,heel_n,radial_n,vertical_n,peak_n,"
          "overlap_m,tracking_m,plate_steps,missed_steps,peak_lift_m,held_lift_m,retained_ms,"
          "slip_m,valid").split(",")
_LOADS = ("tip_n", "heel_n", "radial_n", "vertical_n", "peak_n")
_CHECKS = ("overlap_m", "tracking_m", "plate_steps", "missed_steps")
_HOLD = ("peak_lift_m", "held_lift_m", "retained_ms", "slip_m")
_LABELS = {
    "tip_n": "Tip", "heel_n": "Heel", "radial_n": "Radial", "vertical_n": "Vertical",
    "peak_n": "Peak", "overlap_m": "Overlap", "tracking_m": "Tip error",
    "plate_steps": "Plate", "missed_steps": "Missed", "peak_lift_m": "Peak lift",
    "held_lift_m": "Held lift", "retained_ms": "Retained", "slip_m": "Slip",
}
_UNITS = {"n": ("mN", 1e3), "m": ("µm", 1e6), "ms": ("ms", 1), "steps": ("steps", 1)}


def _trials(path, plate, tool, experiment):
    cases = {"nominal", "half", "clear", "smooth"}
    if experiment == "lift":
        cases.update(("inward", "outward"))
    expected = {(case, 96, 50e-6) for case in cases} | {("nominal", 192, 50e-6), ("nominal", 96, 25e-6)}
    trials = []
    for p, t, e, case, n, dt, *raw, valid in _rows(path, CHECKS):
        key = case, int(n), float(dt)
        if ((p, t, e) != (plate, tool, experiment) or key not in expected or valid not in ("0", "1")):
            raise ValueError("Unexpected trial, duplicate or invalid flag")
        expected.remove(key)
        values = dict(zip(CHECKS[6:-1], _numbers(raw), strict=True))
        for field in ("plate_steps", "missed_steps"):
            if not values[field].is_integer() or values[field] < 0:
                raise ValueError("Invalid step count")
        trials.append((key, values, "Valid" if valid == "1" else "Failed"))
    if expected:
        raise ValueError("Incomplete trial sweep")
    return trials


def _table(trials, caption, fields):
    header = ""
    scales = []
    for name in fields:
        unit, scale = _UNITS[name.rsplit("_", 1)[1]]
        header += f'<th scope="col">{_LABELS[name]}<br>{unit}</th>'
        scales.append(scale)
    rows = []
    for (case, n, dt), values, flag in trials:
        cells = "".join(f"<td>{values[name] * scale:.5g}</td>" for name, scale in zip(fields, scales))
        rows.append(f'<tr class="{flag}"><th scope="row">{case}</th><td>{n}</td>'
                    f'<td>{dt*1e6:g}</td>{cells}<td>{flag}</td></tr>')
    return f"""<div class="scroll" tabindex="0"><table><caption>{caption}</caption>
<thead><tr><th>Case</th><th>Nodes</th><th>Step<br>µs</th>{header}<th>Numerics</th></tr></thead>
<tbody>{''.join(rows)}</tbody></table></div>"""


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


def render_report(run: Path, tag: str) -> Path:
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    plate, tool, experiment = summary["plate"], summary["tool"], summary["experiment"]
    version, outcome = summary["mujoco_version"], summary["outcome"]
    duration, dt = _numbers([summary["duration_s"], summary["timestep_s"]])
    if (plate not in ("A", "B") or tool not in ("hook", "probe") or experiment not in ("flank", "lift")
            or (experiment == "flank" and tool != "hook") or type(summary["passed"]) is not bool
            or type(summary["replay_identical"]) is not bool or dt != 50e-6 or duration <= 0
            or not isinstance(version, str) or not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", version)
            or outcome not in ("validated", "invalid", "miss", "slip", "temporary", "retained", "strike", "unstable")):
        raise ValueError("Invalid experiment metadata")
    trace = [_numbers(row) for row in _rows(run / "trajectory.csv", TRACE)]
    if (len(trace) < 2 or abs(trace[-1][0] - duration) > 1e-8
            or any(abs(row[0] - i/1000) > 1e-8 for i, row in enumerate(trace))):
        raise ValueError("Incomplete trajectory")
    trials = _trials(run / "validation.csv", plate, tool, experiment)
    lift = experiment == "lift"
    page = _PAGE.substitute(
        policy=_policy(tag), player=player(run.name, tag), version=version, plate=plate, tool=tool,
        title="Scripted lift and retention" if lift else "Hook side contact",
        duration=f"{duration*1e3:g}", replay="identical" if summary["replay_identical"] else "mismatch",
        status="Passed" if summary["passed"] else "Failed", outcome=outcome,
        mesh=_change(summary["mesh_change"]), step=_change(summary["time_change"]),
        rotation=_change(summary["phase_change"]),
        normal=_plot(trace, "Normal load · mN", ("Tip", "Heel") if tool == "hook" else ("Tip",), 1, 1e3),
        force=_plot(trace, "Force on ring · mN", ("Radial", "Vertical"), 3, 1e3),
        motion=_plot(trace, "Ring lift · µm", ("Lift",), 6, 1e6),
        loads=_table(trials, "Contact loads", _LOADS),
        checks=_table(trials, "Tracking and contact", _CHECKS),
        hold=_HOLD_NOTE + _table(trials, "Lift and retention", _HOLD) if lift else "")
    output = run / "report.html"
    output.write_text(page, encoding="utf-8")
    return output


_HOLD_NOTE = """<p>The tool rises from 180 to 300 ms, then holds until 400 ms.
Peak lift counts only loaded samples from 180 ms onward. Held lift is the minimum rise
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
<p>$duration ms simulated · 96 nodes · 50 µs timestep · 1 ms samples · Replay after reset <b>$replay</b></p>
<div class="results"><b class="$status">Numerical screen · $status</b><span>Recorded trial · $outcome</span></div>
<main><div>$player</div><div>$normal$force$motion</div></main>
<section><h2>Refinement and controls</h2>
<p>Maximum changes were <strong>$mesh</strong> from 96 to 192 nodes, <strong>$step</strong> from
50 to 25 µs and <strong>$rotation</strong> after rotating the mesh by half an edge.</p>
<p>Tip and heel are separate normal loads. Radial and vertical show the resultant force on the ring.
Positive values point inward and upward, respectively. The first four force columns average 150–180 ms.
Peaks include the steps between plotted samples. Lift tracks the largest local rise of the ring
centerline near the tool from its starting height.</p>
$loads$hold$checks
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
