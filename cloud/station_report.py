"""Dual-arm inspection report with a GitHub-hosted replay."""

import base64
import csv
import json
import math
from itertools import product
from pathlib import Path
import re
from string import Template

from cloud.fixture import DEVELOPMENT, MESHES, TIMESTEPS


TRACE = ["time_s", *(f"{c}{i}" for c in "qu" for i in range(14)), "ring_height_m"]
CHECKS = ("plate,nodes,timestep_s,settled_height_m,peak_lift_m,residual_lift_m,"
          "peak_strain,peak_penetration_m,final_speed_m_s,contacts,valid").split(",")
_OLD_POLICY = """<meta http-equiv="Content-Security-Policy" content="default-src 'none'; media-src data:; style-src 'unsafe-inline'; script-src 'unsafe-inline'">"""


def _release(tag: str) -> str:
    if not isinstance(tag, str) or not re.fullmatch(r"station-[a-z0-9][a-z0-9-]{0,47}", tag):
        raise ValueError("Invalid station release tag")
    return f"https://github.com/xeroxandrew/o-ring/releases/download/{tag}/"


def _policy(tag: str) -> str:
    return f"""<meta name="referrer" content="no-referrer">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; media-src {_release(tag)} https://release-assets.githubusercontent.com; style-src 'unsafe-inline'; script-src 'unsafe-inline'">"""


def player(artifact_id: str, tag: str = "station-v1") -> str:
    if not isinstance(artifact_id, str) or not re.fullmatch(r"art_[a-f0-9]{32}", artifact_id):
        raise ValueError("Invalid station artifact ID")
    url = f"{_release(tag)}{artifact_id}.mp4"
    return f"""<video controls muted playsinline preload="none" aria-label="Five synchronized simulation views"
src="{url}"></video>
<p>If playback is unavailable, <a href="{url}" rel="noreferrer">download the MP4 from GitHub</a>.</p>"""


def detach_video(html: str, artifact_id: str, clip: bytes, tag: str = "station-v1") -> str:
    """Replace only the original player containing the exact release asset."""
    original = f"""<video controls muted playsinline preload="auto" aria-label="Five synchronized simulation views"
src="data:video/mp4;base64,{base64.b64encode(clip).decode('ascii')}"></video>"""
    if (clip[4:8] != b"ftyp" or html.count(_OLD_POLICY) != 1 or html.count("<video") != 1
            or html.count("data:video/") != 1 or original not in html):
        raise ValueError("Legacy report or embedded clip mismatch")
    return html.replace(_OLD_POLICY, _policy(tag)).replace(original, player(artifact_id, tag))


def _rows(path, columns):
    with path.open(encoding="utf-8", newline="") as src:
        reader = csv.reader(src)
        if next(reader, None) != columns:
            raise ValueError("Unexpected column names")
        for row in reader:
            if len(row) != len(columns):
                raise ValueError("Incomplete data row")
            yield row


def _numbers(values):
    numbers = [float(v) for v in values]
    if not all(math.isfinite(v) for v in numbers):
        raise ValueError("Nonfinite measurement")
    return numbers


def _ring_table(path):
    rows = []
    peaks = {}
    invalid = False
    for plate, nodes, *measurements, contacts, valid in _rows(path, CHECKS):
        if plate not in ("A", "B") or valid not in ("1", "0", "true", "false"):
            raise ValueError("Unexpected ring test")
        dt, settled, lift, residual, strain, depth, speed = _numbers(measurements)
        key = plate, int(nodes), dt
        if key in peaks:
            raise ValueError("Duplicate ring test")
        peaks[key] = lift
        status = "Valid" if valid in ("1", "true") and lift > 0 else "Invalid"
        invalid |= status == "Invalid"
        values = (plate, int(nodes), f"{dt*1e6:g}", f"{settled*1e3:.4f}", f"{lift*1e6:.2f}",
                  f"{residual*1e6:.2f}", f"{strain*100:.3g}", f"{depth*1e6:.2f}",
                  f"{speed*1e3:.3g}", int(contacts), status)
        rows.append(f'<tr class="{status}">' + "".join(f"<td>{v}</td>" for v in values) + "</tr>")
    if peaks.keys() != set(product(DEVELOPMENT, MESHES, TIMESTEPS)):
        raise ValueError("Incomplete ring sweep")

    def change(coarse, fine):
        return abs(coarse / fine - 1)

    if invalid:
        result = "Invalid sweep. Inspect individual tests before using these results."
    else:
        mesh = max(change(peaks[p, MESHES[-2], t], peaks[p, MESHES[-1], t])
                   for p, t in product(DEVELOPMENT, TIMESTEPS))
        time = max(change(peaks[p, n, TIMESTEPS[-2]], peaks[p, n, TIMESTEPS[-1]])
                   for p, n in product(DEVELOPMENT, MESHES))
        result = (f"Peak lift changed by up to {mesh:.2%} from 96 to 192 nodes "
                  f"and {time:.2%} from 50 to 25 µs, relative to the finer result.")
    return "".join(rows), result


def _elbows(path, duration):
    # Keep both arms on the same scale. J3 is q2 on the left and q9 on the right.
    trace = []
    for raw in _rows(path, TRACE):
        t, *q = _numbers(raw)
        if trace and t <= trace[-1][0]:
            raise ValueError("Trace time must increase")
        trace.append((t, q[2], q[16], q[9], q[23], q[-1]))
    if len(trace) != 151 or any(not math.isclose(row[0], i*duration/150, abs_tol=1e-7)
                                for i, row in enumerate(trace)):
        raise ValueError("Incomplete trajectory")
    low = min(min(row[1:5]) for row in trace) - 0.02
    high = max(max(row[1:5]) for row in trace) + 0.02
    plots = []
    for side, index in (("Left", 1), ("Right", 3)):
        paths = []
        for label, i in (("actual", index), ("target", index + 1)):
            points = " ".join(f"{46+398*r[0]/duration:.2f},{14+112*(high-r[i])/(high-low):.2f}"
                              for r in trace)
            paths.append(f'<polyline class="{label}" points="{points}"/>')
        plots.append(f"""<figure><figcaption>{side} elbow · radians</figcaption>
<svg viewBox="0 0 460 155" role="img" aria-label="{side} joint three over time">
<path d="M46 14H444M46 70H444M46 126H444" stroke="#d4dfdf"/>
<text x="0" y="19">{high:.2f}</text><text x="0" y="130">{low:.2f}</text>
<text x="46" y="149">0 s</text><text x="444" y="149" text-anchor="end">{duration:g} s</text>
{''.join(paths)}<line x1="46" x2="46" y1="8" y2="130" stroke="#233948"/></svg></figure>""")
    return "".join(plots), trace[-1][-1]


def render_report(run: Path, tag: str = "station-v1") -> Path:
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    arms = summary["arms"]
    version, plate, tool = summary["mujoco_version"], summary["plate"], summary["tool"]
    if (not re.fullmatch(r"\d+\.\d+\.\d+", version) or plate not in ("A", "B") or
            tool not in ("hook", "probe") or type(arms["passed"]) is not bool or
            type(summary["replay_identical"]) is not bool):
        raise ValueError("Invalid station metadata")
    duration, dt = _numbers([summary["duration_s"], summary["timestep_s"]])
    if not 0 < dt <= duration:
        raise ValueError("Invalid simulation clock")
    plots, height = _elbows(run / "trajectory.csv", duration)
    checks, sensitivity = _ring_table(run / "validation.csv")
    hold, tip = _numbers([arms["hold_error_m"], arms["tip_error_m"]])
    if arms["hold_samples"] != round(.1 / dt) + 1:
        raise ValueError("Incomplete hold measurement")
    error, travel, rate, contacts, force, left, right, mismatch = _numbers(arms[k] for k in (
        "final_error_m", "travel_m", "peak_joint_speed_rad_s", "arm_contact_steps",
        "peak_arm_contact_n", "left_open", "right_open", "max_finger_mismatch_m"))
    page = _PAGE.substitute(
        version=version, plate=plate, tool=tool, duration=f"{duration:g}", dt=f"{dt*1e6:g}",
        status="Passed" if arms["passed"] else "Failed",
        replay="identical" if summary["replay_identical"] else "mismatch",
        error=f"{error*1e6:.2f}", hold=f"{hold*1e6:.2f}", tip=f"{tip*1e6:.2f}",
        travel=f"{travel*1e3:.2f}", rate=f"{rate:.3f}",
        contacts=f"{contacts:g}", force=f"{force:.3g}", left=f"{left:.1%}", right=f"{right:.1%}",
        mismatch=f"{mismatch*1e3:.3f}", height=f"{height*1e3:.4f}", plots=plots,
        checks=checks, sensitivity=sensitivity, policy=_policy(tag), player=player(run.name, tag))
    output = run / "report.html"
    output.write_text(page, encoding="utf-8")
    return output


_PAGE = Template("""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
$policy
<title>Dual YAM approach · Plate $plate</title>
<style>
*{box-sizing:border-box}body{margin:0 auto;padding:28px 4vw;max-width:1230px;color:#152f3a;
font:16px/1.52 system-ui,sans-serif;font-variant-numeric:tabular-nums}
header,.row{display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:8px}
header,p,.row,table{font-size:14px;color:#415a64}
header{border-bottom:1px solid #c5d4d4;padding-bottom:14px}
header b{letter-spacing:.08em}header b:before{display:inline-block;content:"";width:12px;height:12px;
border:4px solid #007069;border-radius:50%;vertical-align:middle;margin-right:10px}
h1,h2,figure,dd{margin:0}h1{font-size:clamp(30px,5vw,48px);letter-spacing:-.045em;margin-top:18px}
h2{font-size:21px;letter-spacing:-.025em}p{max-width:92ch;margin:4px 0 14px}
video,svg{display:block;width:100%}video{background:#142c34;margin:10px 0;border-radius:6px}
select{font:inherit;border:1px solid #bccbcc;border-radius:5px;padding:4px;color:inherit}
section{border-top:1px solid #c5d4d4;margin-top:24px;padding-top:18px}
.Passed{color:#00685e}.Failed,.Invalid{color:#ad3c12}
dl,.plots{display:grid;grid-template-columns:repeat(4,1fr);gap:18px;margin:18px 0}
dt{font-size:14px;color:#415a64}dd{font-size:21px;font-weight:620}
.plots{grid-template-columns:1fr 1fr}figcaption{font-weight:600}
svg{margin-top:8px;fill:#415a64;font-size:14px}polyline{fill:none;stroke-width:3}
.actual{stroke:#007069}.target{stroke:#bd531f;stroke-width:2;stroke-dasharray:6 4}
.legend span:before{content:"";display:inline-block;border-top:3px solid #007069;
width:23px;vertical-align:middle;margin:0 6px 0 10px}.legend span+span:before{border:2px dashed #bd531f;border-width:2px 0 0}
.scroll{overflow:auto}table{border-collapse:collapse;width:100%;text-align:right}
th,td{padding:8px 9px;border-bottom:1px solid #d5e1e1;white-space:nowrap}
th{background:#ecf4f3;vertical-align:bottom}aside{font-size:14px;background:#f1f5f5;padding:14px;margin:18px 0}
@media(max-width:720px){dl{grid-template-columns:1fr 1fr;gap:8px}.plots{grid-template-columns:1fr}dd{font-size:18px}}
</style></head><body>
<header><b>O-RING ROBOTICS</b><span>MuJoCo $version · $dt µs timestep</span></header>
<h1>Dual YAM approach</h1>
<p>Plate $plate · $tool · $duration s simulated. Both arms move to inspection poses above the fixture.
This trial ends before tool engagement.</p>
$player
<div class="row"><span>Overview · Below, from left to right, overhead, left wrist, right wrist and groove</span>
<label>Playback speed <select><option value=".25">0.25×</option><option selected value=".5">0.5×</option>
<option value="1">1×</option></select></label></div>
<section><div class="row"><h2>Arm checks · <span class="$status">$status</span></h2>
<span>Sampled trace after reset · $replay</span></div>
<dl><div><dt>Worst final grasp error</dt><dd>$error µm</dd></div>
<div><dt>Shorter arm displacement</dt><dd>$travel mm</dd></div>
<div><dt>Peak joint speed</dt><dd>$rate rad/s</dd></div>
<div><dt>Steps with arm contact</dt><dd>$contacts</dd></div></dl>
<p>Over the last 100 ms, peak error was $hold µm at the grasp sites and $tip µm at the tool tip.
Both distances use the commanded inspection pose as the reference.</p>
<p>Final gripper openings were $left on the left and $right on the right. Peak rail mismatch was
$mismatch mm and peak arm contact force was $force N. The ring’s final mean centerline height was
$height mm above the table.</p>
<div class="row"><strong>Joint 3</strong><div class="legend"><span>Measured</span><span>Servo target</span></div></div>
<div class="plots">$plots</div></section>
<section><h2>Ring sensitivity</h2>
<p>Separate tests apply a 3 mN upward pulse over a 60° arc for 10 ms after settling,
then let the ring recover for 50 ms. Compare rows on the same plate while changing one setting.</p>
<p><strong>$sensitivity</strong></p>
<div class="scroll" tabindex="0"><table aria-label="Results by plate, node count and timestep">
<thead><tr><th>Plate</th><th>Nodes</th><th>Step<br>µs</th><th>Settled<br>mm</th><th>Peak lift<br>µm</th>
<th>Residual<br>µm</th><th>Strain<br>%</th><th>Penetration<br>µm</th><th>End speed<br>mm/s</th>
<th>Contacts</th><th>Run</th></tr></thead><tbody>$checks</tbody></table></div>
<aside>Lift and residual displacement are relative to each node’s height before loading.
“Valid” indicates a numerical check only. The fixed-radius model omits local rubber flattening and
self-contact. Material accuracy, seal extraction and surface damage remain untested.</aside></section>
<script>
const video=document.querySelector("video"), speed=document.querySelector("select");
speed.onchange=()=>{video.playbackRate=Number(speed.value)};
video.defaultPlaybackRate=Number(speed.value); speed.onchange();
function cursor(){
  const x=46+398*Math.min(1,video.currentTime/$duration);
  for(const line of document.querySelectorAll("svg line")){
    line.setAttribute("x1",x); line.setAttribute("x2",x);
  }
  if(!video.paused) requestAnimationFrame(cursor);
}
video.onplay=cursor; video.onseeked=()=>{if(video.paused) cursor()};
</script></body></html>
""")
