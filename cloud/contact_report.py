"""Present contact measurements and the numerical flags written by the native tests."""

import json
import math
from pathlib import Path
import re
from string import Template

from cloud.station_report import _numbers, _policy, _rows, player


TRACE = "time_s,normal_n,tangent_n,tip_y_m,ring_y_m,deflection_m,overlap_m,tracking_m".split(",")
_LEGACY_CONTACT = ("plate,tool,case,nodes,dt_s,pitch_deg,contact_ms,plate_steps,hold_n,slide_n,drag_n,"
                   "slip_m,peak_deflection_m,residual_m,overlap_m,peak_strain,tracking_m,valid").split(",")
CONTACT = _LEGACY_CONTACT[:-1] + ["first_gap_ms", "hold_missed_steps", "slide_missed_steps",
                                  "last_load_ms", "after_steps", "max_patches", "valid"]
FRICTION = ("plate,nodes,dt_s,mu,drive_g,travel_m,end_speed_m_s,residual_speed_m_s,"
            "resistance_g,peak_penetration_m,valid").split(",")
SQUEEZE = ("plate,nodes,dt_s,force_n,peak_reduction_m,hold_reduction_m,hold_span_m,"
           "residual_reduction_m,peak_strain,wall_steps,floor_penetration_m,wall_penetration_m,valid").split(",")

# The plate and tool appear once above the measurements.
_COLUMNS = {
    "case": ("Case", 1), "nodes": ("Nodes", 1), "dt_s": ("Step<br>µs", 1e6),
    "pitch_deg": ("Pitch<br>°", 1), "contact_ms": ("Contact<br>ms", 1),
    "plate_steps": ("Plate<br>steps", 1), "hold_n": ("Hold<br>mN", 1e3),
    "slide_n": ("Slide<br>mN", 1e3), "drag_n": ("Drag<br>mN", 1e3),
    "slip_m": ("Relative Y<br>µm", 1e6), "peak_deflection_m": ("Deflection<br>µm", 1e6),
    "residual_m": ("Residual<br>µm", 1e6), "overlap_m": ("Overlap<br>µm", 1e6),
    "peak_strain": ("Strain<br>%", 100), "tracking_m": ("Tip error<br>µm", 1e6),
    "first_gap_ms": ("First gap<br>ms", 1), "hold_missed_steps": ("Hold gaps<br>steps", 1),
    "slide_missed_steps": ("Slide gaps<br>steps", 1), "last_load_ms": ("Last load<br>ms", 1),
    "after_steps": ("After withdrawal<br>steps", 1), "max_patches": ("Peak patches", 1),
    "mu": ("Friction<br>µ", 1), "drive_g": ("Drive<br>g", 1), "travel_m": ("Travel<br>µm", 1e6),
    "end_speed_m_s": ("End drive<br>mm/s", 1e3), "residual_speed_m_s": ("End coast<br>mm/s", 1e3),
    "resistance_g": ("Resistance<br>g", 1), "peak_penetration_m": ("Penetration<br>µm", 1e6),
    "force_n": ("Per side<br>mN", 1e3), "peak_reduction_m": ("Peak<br>µm", 1e6),
    "hold_reduction_m": ("Hold<br>µm", 1e6), "hold_span_m": ("Span<br>µm", 1e6),
    "residual_reduction_m": ("Residual<br>µm", 1e6), "wall_steps": ("Wall<br>steps", 1),
    "floor_penetration_m": ("Floor<br>µm", 1e6), "wall_penetration_m": ("Wall<br>µm", 1e6),
}


def _cell(key, value):
    if key == "case":
        if value not in ("nominal", "half", "angle", "smooth", "clear"):
            raise ValueError("Unknown contact case")
        return value
    if key in ("nodes", "max_patches") or key.endswith("_steps"):
        if not value.isascii() or not value.isdigit():
            raise ValueError("Invalid count")
        return str(int(value))
    number, = _numbers([value])
    if key in ("first_gap_ms", "last_load_ms"):
        if number == -1:
            return "—"
        if not 0 <= number <= 320:
            raise ValueError("Invalid contact time")
        return f"{number:.3f}"
    return f"{number * _COLUMNS[key][1]:.4g}"


def _table(path, columns, plate, tool):
    keys = [k for k in columns if k not in ("plate", "tool", "valid")]
    heads = "".join(f'<th scope="col">{_COLUMNS[k][0]}</th>' for k in keys)
    rows = []
    failures = 0
    for raw in _rows(path, columns):
        row = dict(zip(columns, raw))
        if row["plate"] != plate or row.get("tool", tool) != tool or row["valid"] not in ("0", "1"):
            raise ValueError("Unexpected trial or numerical flag")
        flag = "Valid" if row["valid"] == "1" else "Failed"
        failures += row["valid"] == "0"
        cells = "".join(f"<td>{_cell(k, row[k])}</td>" for k in keys)
        rows.append(f'<tr class="{flag}"><th scope="row">{flag}</th>{cells}</tr>')
    if not rows:
        raise ValueError("Empty results table")
    note = f"<caption>Numerical failures · {failures} of {len(rows)}</caption>" if failures else ""
    return f"""<div class="scroll" tabindex="0"><table aria-label="{path.stem} measurements">
{note}<thead><tr><th scope="col">Numerics</th>{heads}</tr></thead><tbody>{''.join(rows)}</tbody></table></div>"""


def _plot(trace, title, labels, index, scale):
    series = [[row[i] * scale for row in trace] for i in (index, index + 1)]
    low = min(0, *map(min, series))
    high = max(0, *map(max, series))
    if low == high:
        high = 1
    lines = []
    for values in series:
        points = " ".join(f"{58+420*row[0]/.32:.2f},{12+100*(high-v)/(high-low):.2f}"
                          for row, v in zip(trace, values))
        lines.append(f'<polyline points="{points}"/>')
    return f"""<figure><figcaption><b>{title}</b><span>{labels[0]}</span><span>{labels[1]}</span></figcaption>
<svg viewBox="0 0 510 145" role="img" aria-label="{title} from 0 to 320 milliseconds">
<path d="M58 12H478M58 62H478M58 112H478" stroke="#d0dede"/>
<g text-anchor="end"><text x="52" y="17">{high:.3g}</text>
<text x="52" y="67">{(high+low)/2:.3g}</text><text x="52" y="117">{low:.3g}</text></g>
<text x="58" y="136">0</text><text x="268" y="136" text-anchor="middle">160</text>
<text x="478" y="136" text-anchor="end">320 ms</text>{''.join(lines)}
<line x1="58" x2="58" y1="6" y2="117" stroke="#142d35"/></svg></figure>"""


def _review(summary):
    if "sweep" not in summary:
        return ""
    checks = summary["sweep"]
    if type(checks["passed"]) is not bool or type(checks["failed_rows"]) is not int:
        raise ValueError("Invalid sweep results")
    status = "Passed" if checks["passed"] else "Failed"
    values = []
    for name in ("mesh_change", "time_change", "phase_change"):
        value = checks[name]
        values.append("undefined" if value is None else f"{_numbers([value])[0]:.2%}")
    distribution = ""
    if "slide_transfers" in summary:
        transfers = summary["slide_transfers"]
        shared = summary["slide_shared_steps"]
        samples = round(.06 / summary["timestep_s"])
        if any(type(v) is not int or not 0 <= v <= samples for v in (transfers, shared)):
            raise ValueError("Invalid patch counts")
        distribution = (f"<p>During the recorded slide, multiple patches carried load for {shared} of "
                        f"{samples} steps. The segment carrying the largest normal force changed "
                        f"{transfers} times. A change can include a near tie at a shared vertex.</p>")
    return (f"<h2>Numerical screen · {status}</h2><p>{checks['failed_rows']} of 39 trials failed. "
            f"Maximum changes were {values[0]} on mesh refinement, {values[1]} on timestep "
            f"refinement and {values[2]} after rotating the ring by half an edge. "
            "Each change must be below 10%.</p>" + distribution)


def _contact(path, plate, tool):
    with path.open(encoding="utf-8") as source:
        if source.readline().rstrip() == ",".join(_LEGACY_CONTACT):
            return _table(path, _LEGACY_CONTACT, plate, tool)
    note = """<p>A gap is a hold or slide step with at most 0.1 µN of total normal force.
The clearance pass expects no load. Peak patches shows the maximum number of simultaneous
contacts above 0.1 µN each.
After withdrawal counts loaded samples from 300 through 320 ms, including the endpoint.
A dash means no gap or no load.</p>"""
    return note + _table(path, CONTACT, plate, tool)


def render_report(run: Path, tag: str) -> Path:
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    plate, tool, version = summary["plate"], summary["tool"], summary["mujoco_version"]
    if (plate not in ("A", "B") or tool not in ("hook", "probe") or
            not isinstance(version, str) or not re.fullmatch(r"\d+\.\d+\.\d+", version) or
            type(summary["replay_identical"]) is not bool or summary["timestep_s"] != .00005 or
            not math.isclose(summary["duration_s"], .32, abs_tol=1e-8)):
        raise ValueError("Unexpected contact experiment")
    trace = [_numbers(row) for row in _rows(run / "trajectory.csv", TRACE)]
    if len(trace) != 321 or any(abs(row[0] - i/1000) > 1e-8 for i, row in enumerate(trace)):
        raise ValueError("Incomplete contact trajectory")
    page = _PAGE.substitute(
        policy=_policy(tag), player=player(run.name, tag), version=version, plate=plate, tool=tool,
        screen=_review(summary),
        replay="identical" if summary["replay_identical"] else "mismatch",
        force=_plot(trace, "Force · mN", ("Normal", "Tangential"), 1, 1e3),
        motion=_plot(trace, "Distance · µm", ("Deflection", "Overlap"), 5, 1e6),
        contact=_contact(run / "contact.csv", plate, tool),
        friction=_table(run / "friction.csv", FRICTION, plate, tool),
        squeeze=_table(run / "squeeze.csv", SQUEEZE, plate, tool))
    output = run / "report.html"
    output.write_text(page, encoding="utf-8")
    return output


_PAGE = Template("""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
$policy
<title>Tool contact · Plate $plate · $tool</title>
<style>
*{box-sizing:border-box}body{margin:auto;max-width:1440px;padding:24px 4vw;color:#152f3a;
font:15px/1.5 system-ui,sans-serif;font-variant-numeric:tabular-nums}
header,figcaption{display:flex;align-items:center;flex-wrap:wrap;gap:8px 16px}
header{justify-content:space-between;border-bottom:1px solid #c5d4d4;padding-bottom:12px}
header b{color:#007069;letter-spacing:.08em}header,p,figcaption{font-size:14px;color:#415a64}
h1,h2,figure{margin:0}h1{font-size:clamp(30px,4vw,45px);letter-spacing:-.045em;margin-top:14px}
h2{font-size:21px;letter-spacing:-.025em}p{margin:4px 0 14px;max-width:108ch}
main{display:grid;grid-template-columns:1.2fr 1fr;gap:24px;align-items:center}main>div{min-width:0}
video,svg{display:block;width:100%}video{background:#142c34;aspect-ratio:64/45;border-radius:5px}a{color:#00685e}
figure+figure{margin-top:12px}figcaption b{margin-right:auto;color:#152f3a}
figcaption span:before{content:"";display:inline-block;width:20px;margin-right:6px;
border-top:3px solid #007069;vertical-align:middle}figcaption span+span:before{border-top:2px dashed #bd531f}
svg{margin-top:6px;fill:#415a64;font-size:13px}polyline{fill:none;stroke:#007069;stroke-width:2.4}
polyline+polyline{stroke:#bd531f;stroke-dasharray:5 3;stroke-width:2}
aside{background:#edf5f4;padding:12px 14px;margin-top:14px;font-size:14px}
section{border-top:1px solid #c5d4d4;margin-top:22px;padding-top:18px}
.scroll{overflow:auto}table{border-collapse:collapse;width:100%;text-align:right;font-size:13px}
td,th{border-bottom:1px solid #d5e1e1;padding:7px;white-space:nowrap}
th{vertical-align:bottom}thead tr{background:#ecf4f3}tr>:first-child,caption{text-align:left;position:sticky;left:0}
tr>:first-child{background:inherit}caption{width:max-content;padding-bottom:6px;font-weight:650}
.Valid{background:white}.Valid th{color:#00685e}caption,.Failed{color:#9a310b}.Failed{background:#fff1e9}
@media(max-width:850px){main{grid-template-columns:1fr;gap:6px}}
</style></head><body>
<header><b>O-RING ROBOTICS</b><span>MuJoCo $version · Plate $plate · $tool</span></header>
<h1>Tool contact</h1>
<p>320 ms of simulated motion · 50 µs timestep · 1 ms samples · Replay after reset <b>$replay</b></p>
<main><div>$player<p>5× slow motion · 32 frames captured at 100 Hz and played at 20 fps.</p></div>
<div>$force$motion</div></main>
$screen
<aside>Each flag reports the simulator’s numerical checks. Review failed rows before interpreting the
measurements. These tests do not establish rubber material accuracy or successful extraction.</aside>
<section><h2>Hold and slide</h2>
<p>Hold and slide show mean normal force over 120–140 ms and 140–200 ms. Drag is the mean sum of
absolute tangential forces during the slide. Relative Y tracks tool travel along +Y relative to the
ring material initially at the negative X axis. The clearance pass measures travel without contact.</p>
<p>Deflection is the largest absolute change in diameter between opposite material points.
Overlap measures penetration across all contacts, including the floor. Tip error is the peak distance
from the commanded tip position.</p>
$contact</section>
<section><h2>Floor friction</h2>
<p>With the side walls disabled, the ring settles for 20 ms, moves under lateral load for 20 ms and
coasts for 20 ms. Travel covers the driven interval. Drive and resistance use gravity as the reference.</p>
$friction</section>
<section><h2>Diametral squeeze</h2>
<p>Opposing loads shorten the distance between two ring points. Hold and span give the mean reduction
and its range over the final 3 ms of the hold. Residual is measured 10 ms after release.
Floor and wall columns show peak penetration. Wall steps count active side contacts by timestep.</p>
$squeeze</section>
<script>
const video=document.querySelector("video"), cursors=document.querySelectorAll("svg line");
function cursor(){
  const x=58+420*Math.min(1,video.currentTime/1.6);
  for(const line of cursors){line.setAttribute("x1",x);line.setAttribute("x2",x)}
  if(!video.paused)requestAnimationFrame(cursor);
}
video.onplay=cursor;video.onseeked=()=>{if(video.paused)cursor()};
</script></body></html>
""")
