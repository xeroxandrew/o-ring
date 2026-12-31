"""Compare learned and scripted tool poses at the same native solve, including early stops."""

from concurrent.futures import ThreadPoolExecutor
import copy
import csv
from html import escape
import json
import math
from pathlib import Path

from cloud import adapt, collection, paired, path_reference, path_video, pi05, policy, slides, validation
from cloud.scene import make_station
from cloud.station_report import _policy, player

SIDES = ("left", "right")
FIELDS = ("x_m y_m z_m qw qx qy qz tip_x_m tip_y_m tip_z_m heel_x_m heel_y_m heel_z_m "
          "tip_min_m shaft_min_m allowance_m margin_m tip_n heel_n").split()
HEADER = ["step", "t_s"]+[side+"_"+k for side in SIDES for k in FIELDS]


def _path(out, item):
    with (out/"paths.csv").open() as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != HEADER:
            raise ValueError("Unexpected native path fields")
        rows = [{k: int(v) if k == "step" else float(v) for k, v in r.items()} for r in reader]
    if (not rows or rows[0]["step"] != 1 or rows[0]["t_s"] != 0 or rows[-1]["step"] != item["steps"]
            or any(not math.isfinite(x) for r in rows for x in r.values())
            or not set(item["frame_starts_s"]) <= {r["t_s"] for r in rows}):
        raise ValueError("Incomplete native path")
    for r in rows:
        # step counts completed solves. Poses belong to the start of that solve.
        n = r["step"]-1
        t = (n - min(n, 85328)*(1-item["first_dt_s"]/item["dt_s"]))*item["dt_s"]
        if r["t_s"] != t or t >= item["elapsed_s"]:
            raise ValueError("Unexpected solve time")
        for side in SIDES:
            q = [r[side+"_q"+k] for k in "wxyz"]
            if abs(math.hypot(*q)-1) > 1e-8:
                raise ValueError("Invalid tool rotation")
    dt = item["first_dt_s"] if item["steps"] <= 85328 else item["dt_s"]
    if (abs(rows[-1]["t_s"]+dt-item["elapsed_s"]) > 1e-12
            or any(not 0 < b["t_s"]-a["t_s"] <= (.000200001 if a["t_s"] < .133331 else .001000001)
                   for a, b in zip(rows, rows[1:]))):
        raise ValueError("Missing terminal solve or path samples")
    return rows


def _offsets(row, ref):
    """Report measured offsets. The fixed site and moving pads are different observables."""
    if row["step"] != ref["step"] or row["t_s"] != ref["t_s"]:
        raise ValueError("Mismatched solve")
    delta = dict(step=row["step"], t_s=row["t_s"])
    for side in SIDES:
        prefix = side+"_"
        for part in ("", "tip_", "heel_"):
            p = prefix+part
            a, b = [[sample[p+k+"_m"] for k in "xyz"] for sample in (row, ref)]
            delta[p+"dr_um"] = 1e6*(math.hypot(*a[:2])-math.hypot(*b[:2]))
            delta[p+"dz_um"] = 1e6*(a[2]-b[2])
            delta[p+"d_um"] = 1e6*math.dist(a, b)
        # Quaternions q and -q represent the same orientation.
        a, b = [[sample[prefix+"q"+k] for k in "wxyz"] for sample in (row, ref)]
        chord = min(math.dist(a, b), math.dist(a, [-v for v in b]))
        delta[prefix+"angle_mrad"] = 4000*math.asin(chord/2)
        for tag, sample in (("", row), ("script_", ref)):
            delta[prefix+tag+"margin_um"] = sample[prefix+"margin_m"]*1e6
    return delta


def _joints(actual, script, offset):
    # Six joints per arm. Normalized clip openings occupy channels 6 and 13.
    return [1000*math.sqrt(sum((actual[j]-script[j])**2 for j in range(i, i+6))/6)
            for i in (offset, offset+7)]


def compare(item, rows, states, script, script_states):
    by_step = {r["step"]: r for r in script}
    if (any(rows[0][s+"_"+k] != script[0][s+"_"+k] for s in SIDES for k in FIELDS[:13])
            or any(r["step"] not in by_step for r in rows)):
        raise ValueError("Different reset or missing script solve")
    trace = [_offsets(r, by_step[r["step"]]) for r in rows]
    by_time = {r["t_s"]: r for r in trace}
    checkpoints = []
    for i in range(0, len(states), validation.WINDOW):
        live, ref = states[i], script_states[i]
        if live[:2] != ref[:2]:
            raise ValueError("Replan clocks differ")
        checkpoints.append(dict(by_time[live[1]], frame=i, joint_rms_mrad=_joints(live, ref, 5),
                                target_rms_mrad=_joints(live, ref, 19)))
    # The last solve can be much earlier than the next 30 Hz camera exposure.
    item.update(terminal=trace[-1], replans=checkpoints,
                peak_um=[max(r[s+"_d_um"] for r in trace) for s in SIDES])
    return trace


def _recover(client, expected, ref, item, raw):
    if (client.trace[0]["observation"] != ref["observation"] or adapt.digest(client.trace) != expected["calls"]
            or adapt.digest(raw) != expected["states"]
            or any(item[k] != v for k, v in expected["result"].items())):
        raise ValueError("Changed validation history")
    item["first"] = client.trace[0]


def evaluate(build, run, plate, source, execute, mark):
    root = Path("/artifacts")
    mark("path-references")
    cases = [c for c, _ in validation.cases(plate)[::2]]
    starts = validation._starts(root, plate, source["pins"])
    scripts = {c["mode"]: path_reference.reference(root, plate, source["pins"], c) for c in cases}
    models = paired.models(root, source["pins"], source["key"], source["summary"], mark,
                           source["parent"], source["prior_key"])
    mark("path-scene")
    fixture, scene = build/"ring.xml", build/"station.xml"
    execute(build/"oring_fixture", plate, "96", "0.00000625", fixture)
    make_station(Path("/opt/yam"), scene, fixture, clip=True, flexible=True, capture=True, opposed=True)

    def rollout(pair):
        case, label = pair
        mode, seed = case["mode"], case["seed"]
        name = mode+"-"+label
        out, frames = build/name/"out", build/name/"frames"
        out.mkdir(parents=True)
        frames.mkdir()
        cmd = [build/"oring_policy", scene, out, frames, plate, "refined", "4", str(seed)]
        if label == "script":
            client, archived, rec = scripts[mode]
            controls = [source["refs"][mode+"-"+key]["result"] for key in slides.LABELS]
            count = max(int(r["frames"]) for r in controls)
            cmd.extend(["--paths-script", mode, str(count), *(str(int(r["steps"])) for r in controls)])
        else:
            client = copy.copy(models[label])
            cmd.extend(["--paths-live", mode, "adapted"])
        times = policy.episode(cmd, client, "refined", seed, 4, lambda _: None)
        row, = csv.reader((out/"result.csv").read_text().splitlines())
        item = policy.check(row, times, "refined", 4)
        raw = list(csv.reader((out/"states.csv").read_text().splitlines()))
        states = [list(map(float, line)) for line in raw]
        validation._check_trace(states, client.commands, item, client.trace)
        item.update(case=name, label=label, mode=mode, seed=seed, frames=len(raw),
                    frame_starts_s=[s[1] for s in states], guard_pair=(out/"pair.txt").read_text())
        ref = starts[mode]
        if json.loads((out/"scene.json").read_bytes()) != ref["scene"] or states[0][5:19] != ref["state"]:
            raise ValueError("Changed validation reset")
        if label == "script":
            if (item["outcome"] != "prefix" or rec["scene"] != ref["scene"] or raw != archived[:count]
                    or client.observation != ref["observation"]
                    or item["success"] or item["deposited"]):
                raise ValueError("Script path differs from the verified deposit")
            item.update(verified_deposit_s=rec["replay"]["elapsed_s"], commands_sha256=rec["commands_sha256"])
        else:
            _recover(client, source["refs"][name], ref, item, raw)
            item["latency_ms"] = times
        samples = _path(out, item)
        item["samples"] = len(samples)
        return item, samples, states

    mark("path-replay")
    plan = [(c, label) for c in cases for label in ("script", *slides.LABELS)]
    with ThreadPoolExecutor(max_workers=len(plan)) as pool:
        trials = list(pool.map(rollout, plan))
    mark("path-comparison")
    videos = []
    for i in (0, 3):
        _, script, states = trials[i]
        a, b = [trials[j][0]["first"] for j in (i+1, i+2)]
        if any(a[k] != b[k] for k in ("inputs", "observation", "noise")):
            raise ValueError("Different initial inputs")
        for item, rows, live in trials[i+1:i+3]:
            trace = compare(item, rows, live, script, states)
            videos.append(dict(item, trace=trace))

    results = [r[0] for r in trials]
    with (run/"trajectory.csv").open("w", newline="") as stream, (run/"validation.csv").open("w", newline="") as table:
        trajectory = csv.DictWriter(stream, fieldnames=["case", *HEADER])
        trajectory.writeheader()
        columns = ["case", "seed", "guard_pair", "samples", *policy.FIELDS]
        scores = csv.writer(table)
        scores.writerow(columns)
        for item, rows, _ in trials:
            trajectory.writerows(dict(r, case=item["case"]) for r in rows)
            scores.writerow([item[k] for k in columns])
    mark("path-video")
    count = path_video.compose(build, plate, videos)
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, weights=pi05.REVISION, openpi=pi05.OPENPI,
                    split=source["summary"]["protocol"]["split"], references=slides.RECORDINGS[plate],
                    adapters=[source[k]["adapter"] for k in ("parent", "summary")],
                    controller="primed", chunk=16, window=4, fps=30, first_ratio=16, nodes=96,
                    prompt=policy.PROMPTS["ring"], pose_time="solve start")
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment="paths", protocol=protocol, results=results,
        frames=sum(r["frames"] for r in results), video_frames=count, steps=sum(int(r["steps"]) for r in results),
        duration_s=sum(r["elapsed_s"] for r in results), timestep_s=6.25e-6, replay_identical=True,
        mujoco_version=starts["valid1"]["scene"]["mujoco_version"], passed=False))


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    title = f'Plate {data["plate"]} approach trajectories'
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    tables = []
    for r in data["results"]:
        if r["label"] == "script":
            continue
        name = "one update" if r["label"] == "one" else "49 updates"
        stop = r["outcome"].replace("_", " ")
        if r["guard_pair"] != "none":
            stop += " ("+r["guard_pair"]+")"
        tables.append(f'<h2>Start {r["mode"][-1]}, {name}</h2><p>{escape(stop)} at {1000*r["elapsed_s"]:.4f} ms</p>')
        tables.append("<table><tr><th>Time (ms)</th><th>Arm</th><th>Radial</th><th>Height</th>"
                      "<th>3D</th><th>Tip 3D</th><th>Heel 3D</th><th>Angle (mrad)</th>"
                      "<th>Margin</th><th>Script margin</th></tr>")
        for sample in [*r["replans"], r["terminal"]]:
            for side in SIDES:
                values = [sample[side+"_"+key] for key in (
                    "dr_um", "dz_um", "d_um", "tip_d_um", "heel_d_um", "angle_mrad", "margin_um", "script_margin_um")]
                cells = "".join(f"<td>{v:,.2f}</td>" for v in values)
                tables.append(f'<tr><td>{1000*sample["t_s"]:.4f}</td><td>{side}</td>{cells}</tr>')
        tables.append("</table>")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>{title}</title><style>body{{font:16px system-ui;max-width:1220px;margin:3em auto;color:#18384a}}
table{{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}}td,th{{text-align:right;
padding:7px;border-bottom:1px solid #ccc}}tr:nth-child(even){{background:#eef5f7}}
pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style><h1>{title}</h1>
<p>Each arm starts from the same pose as a verified 4.7 s deposit. The comparison follows the script
through the last command containing a learned stop. Camera views hold the latest shared exposure.</p>
{player(run.name, tag)}
<p>Lengths are in µm. Each pair of rows shows a policy call or the start of the final solve. The guard
time includes that solve. Radial and height offsets measure the fixed jaw midpoint relative to the script.
Positive means outward or up. The 3D columns give separation from the corresponding scripted point.
Tip and heel include slide motion and blade flex. Margins are cumulative swept clearance bounds.</p>
{"".join(tables)}<details><summary>Replay, measurements and timing</summary>
<pre>{escape(json.dumps(data, indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
