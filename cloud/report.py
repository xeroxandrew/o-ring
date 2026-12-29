"""Build an offline HTML replay from the C++ sphere drop experiment."""

import argparse
import csv
import json
import math
from pathlib import Path
import re
from string import Template


def _read_run(directory: Path) -> tuple[dict, list[tuple]]:
    """Only allow known numeric measurements and a release number into the page."""
    summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
    if (
        not isinstance(summary, dict)
        or summary.get("experiment") != "sphere_drop"
        or summary.get("schema_version") != 1
        or type(summary.get("passed")) is not bool
        or type(summary.get("steps")) is not int
        or summary["steps"] <= 0
        or not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", str(summary.get("mujoco_version")))
    ):
        raise ValueError("Unsupported sphere drop summary")
    for key in (
        "timestep_s", "duration_s", "gravity_m_s2", "initial_height_m", "sphere_radius_m",
        "first_contact_s", "expected_contact_s", "max_freefall_error_m", "final_height_m",
        "final_speed_m_s", "max_penetration_m",
    ):
        value = summary.get(key)
        if type(value) not in (float, int) or not math.isfinite(value):
            raise ValueError(f"Invalid measurement {key}")

    dt = summary["timestep_s"]
    if (
        not 0 < summary["sphere_radius_m"] < summary["initial_height_m"]
        or dt <= 0 or summary["gravity_m_s2"] <= 0
        or not 0 < summary["expected_contact_s"] <= summary["duration_s"]
        or not math.isclose(summary["duration_s"], dt * summary["steps"])
    ):
        raise ValueError("Inconsistent drop geometry or timing")

    rows = []
    first_contact = -1
    with (directory / "trajectory.csv").open(newline="", encoding="utf-8") as stream:
        reader = csv.reader(stream)
        if next(reader, None) != ["time_s", "height_m", "velocity_m_s", "contact_count"]:
            raise ValueError("Unsupported trajectory header")
        for step, (time, height, velocity, contacts) in enumerate(reader):
            t, z, v, count = float(time), float(height), float(velocity), int(contacts)
            if not all(map(math.isfinite, (t, z, v))) or count < 0:
                raise ValueError(f"Invalid sample at step {step}")
            if not math.isclose(t, step * dt, abs_tol=1e-12):
                raise ValueError(f"Unexpected sample time at step {step}")
            if count and first_contact == -1:
                first_contact = t
            rows.append((t, z, v, count))

    if len(rows) != summary["steps"] + 1:
        raise ValueError("Incomplete trajectory")
    for key, measured in (
        ("initial_height_m", rows[0][1]),
        ("first_contact_s", first_contact),
        ("final_height_m", rows[-1][1]),
        ("final_speed_m_s", abs(rows[-1][2])),
    ):
        if not math.isclose(summary[key], measured, abs_tol=1e-12):
            raise ValueError(f"Summary and trajectory disagree on {key}")
    if first_contact == -1 and summary["passed"]:
        raise ValueError("A passing drop must include floor contact")
    return summary, rows


def render_report(directory: Path) -> Path:
    summary, rows = _read_run(directory)
    duration = summary["duration_s"]
    start = summary["initial_height_m"]
    radius = summary["sphere_radius_m"]
    gravity = summary["gravity_m_s2"]
    prediction = summary["expected_contact_s"]
    contact_index = next((i for i, row in enumerate(rows) if row[3]), -1)
    contact = summary["first_contact_s"]

    # A single vertical scale keeps the sphere's radius and the floor to scale.
    top = max(row[1] for row in rows) + radius
    scale = 206 / top

    def point(t, z):
        return f"{52 + 632 * t / duration:.2f},{224 - scale * z:.2f}"

    # Bound the vector path size. Keep every sample available to the scrubber.
    indices = set(range(0, len(rows), math.ceil(len(rows) / 900)))
    indices.update((len(rows) - 1, min(range(len(rows)), key=lambda i: rows[i][1])))
    if contact_index > 0:
        indices.update((contact_index - 1, contact_index))
    path = " ".join(point(*rows[i][:2]) for i in sorted(indices))
    ballistic = " ".join(
        point(t, start - gravity * t * t / 2)
        for t in (prediction * i / 128 for i in range(129))
    )
    ticks = []
    for i in range(6):
        x = 52 + 632 * i / 5
        ticks.append(f'<text x="{x}" y="248" text-anchor="middle">{duration*i/5:g}</text>')
    for i in range(4):
        z = start * i / 3
        y = 224 - z * scale
        ticks.append(f'<path d="M52 {y}H684" stroke="#dce4e4"/>'
                     f'<text x="44" y="{y+4}" text-anchor="end">{z*1000:.3g}</text>')

    html = _PAGE.substitute(
        version=summary["mujoco_version"],
        status="Passed" if summary["passed"] else "Failed",
        start=f"{start*1000:g}", radius=f"{radius*1000:g}", gravity=f"{gravity:g}",
        timestep=f"{summary['timestep_s']*1e6:g}", steps=summary["steps"],
        duration=f"{duration:g}", scale=scale, ball_radius=radius * scale,
        ball_y=224 - start * scale, floor_y=224 - radius * scale,
        path=path, ballistic=ballistic, ticks="".join(ticks), contact_index=contact_index,
        impact=f"{contact*1000:.3f} ms" if contact_index >= 0 else "No contact",
        prediction=f"{prediction*1000:.3f} ms",
        error=f"{summary['max_freefall_error_m']*1e6:.2f}",
        depth=f"{summary['max_penetration_m']*1e6:.2f}",
        final=f"{summary['final_height_m']*1000:.4f}",
        speed=f"{summary['final_speed_m_s']*1000:.4g}",
        rows=json.dumps(rows, allow_nan=False, separators=(",", ":")),
    )
    output = directory / "report.html"
    output.write_text(html, encoding="utf-8")
    return output


_PAGE = Template("""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'">
<title>Sphere drop · O-ring robotics</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#f2f5f4;color:#162e39;font:16px/1.5 system-ui,sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1060px;margin:auto;padding:32px 24px}
header,.title,.controls,.legend,footer{display:flex;align-items:center;gap:14px;flex-wrap:wrap}
header,.title,footer{justify-content:space-between}
header,footer,small,.legend,dt,p{font-size:14px;color:#475e68}
header{padding-bottom:16px;border-bottom:1px solid #c8d6d4}
header b{letter-spacing:.1em;color:#163c46;font-size:13px}
header b:before{content:"";vertical-align:middle;display:inline-block;width:12px;height:12px;
 border:4px solid #00756c;border-radius:50%;margin-right:10px}
.title{margin-top:24px}
h1,h2,p,dd{margin:0}
h1{font-size:clamp(32px,5vw,44px);letter-spacing:-.04em;line-height:1.2}
h2{font-size:17px;letter-spacing:-.02em}
.status{font-weight:650;border-radius:30px;padding:5px 14px;font-size:14px}
.Passed{background:#d4ede5;color:#06584c}
.Failed{background:#ffdfd6;color:#8e2615}
p{margin-top:8px;max-width:85ch}
section{margin:22px 0;background:white;border:1px solid #dce4e4;border-radius:14px;padding:22px}
.plot{display:grid;grid-template-columns:1fr 4fr;align-items:end;margin:12px 0}
svg{width:100%;display:block;overflow:visible}
svg text{fill:#415761;font-size:13px}
.legend{gap:20px}
.key:before{display:inline-block;content:"";border-top:3px solid #00756c;width:24px;vertical-align:middle;margin-right:7px}
.key.theory:before{border-color:#af501b;border-top-style:dashed}
.controls{border-top:1px solid #e4ebea;padding-top:16px}
input{flex:1;min-width:90px;cursor:pointer;accent-color:#00756c}
button,select{font:inherit;font-size:14px;color:#163c46;border:1px solid #c3d3d0;background:white;
 padding:8px 12px;border-radius:7px;cursor:pointer}
button:hover,select:hover{background:#edf7f5}
#play{background:#115856;color:white;border-color:#115856;min-width:74px}
#play:hover{background:#103c3b}
.readout{display:flex;justify-content:space-between;flex-wrap:wrap;gap:8px;margin-top:14px;
 padding:10px 14px;border-radius:6px;background:#edf5f3;font-size:14px}
dl{display:grid;grid-template-columns:repeat(3,1fr);gap:20px;margin:16px 0}
dd{font-weight:600;font-size:22px}
@media(max-width:700px){
 main{padding:18px 12px}section{padding:14px}.plot{grid-template-columns:1fr}
 #scene{height:140px}.legend{gap:6px 18px}svg text{font-size:18px}
 input{order:1;flex-basis:100%}dl{grid-template-columns:1fr 1fr}dd{font-size:18px}
}
@media print{body{background:white}.controls,.readout{display:none}section{break-inside:avoid}}
</style>
</head>
<body><main>
<header><b>O-RING ROBOTICS</b><span>Reference 01 &nbsp; / &nbsp; MuJoCo $version</span></header>
<div class="title"><h1>Sphere drop</h1><span class="status $status">C++ checks · $status</span></div>
<p>A rigid sphere with a radius of $radius mm falls from rest. Its center starts $start mm above
the floor. Gravity accelerates it downward at $gravity m/s².</p>
<section aria-labelledby="trajectory">
<h2 id="trajectory">Center height over time</h2>
<div class="legend"><span class="key">MuJoCo</span><span class="key theory">Free fall until predicted impact</span></div>
<div class="plot">
<svg id="scene" viewBox="0 0 165 275" role="img" aria-label="Side view of the sphere and floor">
<rect x="12" y="9" width="145" height="215" fill="#edf5f3" rx="8"/>
<path d="M84 $ball_y V$floor_y" stroke="#829c96" stroke-dasharray="3 5"/>
<circle id="ball" cx="84" cy="$ball_y" r="$ball_radius" fill="#00756c"/>
<path d="M12 224 H157" stroke="#183e46" stroke-width="3"/>
<text x="84" y="248" text-anchor="middle">Floor</text>
</svg>
<svg viewBox="0 0 706 275" role="img" aria-label="Measured sphere center height in millimeters versus time in seconds, overlaid with the analytic free fall">
<text x="9" y="22">mm</text>
$ticks
<path d="M52 $floor_y H684" stroke="#849d9a" stroke-dasharray="2 4"/>
<polyline points="$path" fill="none" stroke="#00756c" stroke-width="3"/>
<polyline points="$ballistic" fill="none" stroke="#af501b" stroke-width="2.5" stroke-dasharray="6 6"/>
<path id="guide" d="M0 18 V224" stroke="#163c46" transform="translate(52 0)"/>
<circle id="dot" cx="52" cy="$ball_y" r="5" fill="#163c46" stroke="white" stroke-width="2"/>
<text x="368" y="272" text-anchor="middle">Time (s)</text>
</svg>
</div>
<div id="replay" hidden>
<div class="controls">
<button id="play" type="button">Play</button>
<input type="range" aria-label="Simulation step" min="0" max="$steps" value="0" id="frame">
<select id="speed" aria-label="Playback speed">
<option value="0.1">0.1×</option><option value="0.25">0.25×</option><option value="1">1×</option>
</select>
<button id="jump" type="button">First contact</button>
</div>
<div class="readout"><span>Time <b id="time"></b></span><span>Height <b id="height"></b></span>
<span>Velocity <b id="velocity"></b></span><span>Contacts <b id="contacts"></b></span></div>
</div>
<p>Each step lasts $timestep µs. The graph shows a selection of samples.
The replay uses all $steps steps, starting from the initial state.</p>
</section>
<section aria-labelledby="checks">
<h2 id="checks">Impact and settling</h2>
<dl>
<div><dt>Predicted impact</dt><dd>$prediction</dd></div>
<div><dt>First measured contact</dt><dd>$impact</dd></div>
<div><dt>Peak free fall error</dt><dd>$error µm</dd></div>
<div><dt>Peak floor penetration</dt><dd>$depth µm</dd></div>
<div><dt>Final center height</dt><dd>$final mm</dd></div>
<div><dt>Final speed</dt><dd>$speed mm/s</dd></div>
</dl>
<p>Before contact, the expected height is h₀ − ½gt². The two curves can overlap at this scale.
At rest the center should be about one radius above the floor. Penetration measures how far
the sphere extends below the floor during simulated contact.</p>
</section>
<footer><span>Rigid body reference only. Rubber deformation remains untested.</span>
<span>$duration s simulated</span></footer>
</main>
<script>
"use strict";
const rows = $rows;
const el = id => document.getElementById(id);
const frame = el("frame"), play = el("play");
const last = rows.length - 1, contactIndex = $contact_index;
let timer = null, origin, from;
function display(index) {
  const [t,z,v,n] = rows[index];
  const x = 52 + 632 * t / rows[last][0], y = 224 - $scale * z;
  frame.value = index;
  frame.setAttribute("aria-valuetext", (t*1000).toFixed(2) + " milliseconds");
  el("ball").setAttribute("cy", y);
  el("guide").setAttribute("transform", "translate(" + x + " 0)");
  el("dot").setAttribute("cx", x);
  el("dot").setAttribute("cy", y);
  el("time").textContent = (t*1000).toFixed(2) + " ms";
  el("height").textContent = (z*1000).toFixed(4) + " mm";
  el("velocity").textContent = v.toFixed(5) + " m/s";
  el("contacts").textContent = n;
}
function pause() {
  cancelAnimationFrame(timer);
  timer = null;
  play.textContent = "Play";
}
function tick(now) {
  const elapsed = Math.max(0, now - origin) / 1000 * Number(el("speed").value);
  const index = Math.min(last, from + Math.round(elapsed * last / rows[last][0]));
  display(index);
  if (index === last) pause();
  else timer = requestAnimationFrame(tick);
}
function start() {
  origin = performance.now();
  from = Number(frame.value);
  if (from === last) from = 0;
  play.textContent = "Pause";
  timer = requestAnimationFrame(tick);
}
play.onclick = () => timer === null ? start() : pause();
el("speed").onchange = () => { if (timer !== null) { pause(); start(); } };
frame.oninput = () => { pause(); display(Number(frame.value)); };
el("jump").hidden = contactIndex < 0;
el("jump").onclick = () => { pause(); display(contactIndex); };
display(0);
el("replay").hidden = false;
</script></body></html>
""")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="Directory with summary.json and trajectory.csv")
    render_report(parser.parse_args().directory)
