"""Compare native handoff impulses on common time windows."""

from concurrent.futures import ThreadPoolExecutor
import csv
from html import escape
import json
import math
from pathlib import Path

from cloud import collection, handoff_contact as contact, handoff_contact_video as video, pi05, policy
from cloud.scene import make_station
from cloud.station_report import _policy, player


SEED = "hook-ab-b4cc95342606"
DENSE = [(192, f, phase) for phase in ("aligned", "half") for f in (8, 16)]
WINDOWS = {1007: (12800, 12992), 1008: (6720, 21332), 2007: (7040, 7612)}
GRIDS = {
    "baseline": [(case, level, 300) for case in contact.CASES for level in DENSE]
                + [(contact.CASES[0], (192, 16, "aligned"), tau) for tau in (75, 26, 13)],
    "floor": [(case, level, 26) for case in contact.CASES for level in DENSE],
    "verify": [(case, level, "progressive") for case in contact.CASES
               for level in DENSE + [(n, 16, phase) for n in (96, 144) for phase in ("aligned", "half")]],
}


def _validate(r):
    """Check the native integral against the original clock and the independent contact trace."""
    q = r["impulse"]
    if r.get("progressive") and (q["floor_priority"] != 1 or q["floor_solimp"] != [.95, .9995, 2e-6, .5, 4]
                                or abs(q["floor_tau_s"]*.9995-.0003*.95) > 1e-15):
        raise ValueError("Changed progressive floor coefficients")
    a, b = WINDOWS[r["seed"]]
    start, end = a*contact.BASE, b*contact.BASE
    first = contact.FIRST
    stop = min(int(r["steps"]), first+(b-5333)*r["factor"])
    initial = first+(a-5333)*r["factor"]
    if (q["start_s"] != start or q["cutoff_s"] != end or q["full_steps"] != r["steps"]
            or abs(q["full_end_s"]-r["elapsed_s"]) > 1e-12
            or q["complete"] != (r["elapsed_s"] >= end-1e-12)
            or q["steps"] != stop or q["window_steps"] != max(0, stop-initial)
            or abs(q["end_s"]-min(end, r["elapsed_s"])) > 1e-12
            or abs(q["duration_s"]-q["window_steps"]*r["dt_s"]) > 1e-12):
        raise ValueError("Impulse cutoff does not match the solve clock")
    for field in ("pad_ns", "reset_pad_ns", "switch_pad_ns", "pad_z_ns", "reset_pad_z_ns"):
        if len(q[field]) != 4 or not all(map(math.isfinite, q[field])):
            raise ValueError("Expected all four clips' pad measurements")
    for i, v in enumerate(q["pad_ns"]):
        if (not -1e-14 <= q["switch_pad_ns"][i] <= v+1e-14 or v > q["reset_pad_ns"][i]+1e-14
                or v > q["peak_pad_n"]*q["duration_s"]+1e-14):
            raise ValueError("Inconsistent pad impulse")
    events = q["events"]
    if (events["full_peak"]["current"]["step"] if events["full_peak"] else 0) != r["events"]["peak_pad"]:
        raise ValueError("Peak pad solve changed")
    for name, event in events.items():
        if event is None:
            continue
        prev, cur, after = (event[k] for k in ("before", "current", "after"))
        p = event["pad"]
        if (prev and cur["step"] != prev["step"]+1 or after and after["step"] != cur["step"]+1
                or not name.startswith("full_") and not initial < cur["step"] <= stop
                or name.endswith("jump_switch") and not event["switched"]
                or name.endswith("jump_same") and event["switched"]):
            raise ValueError("Inconsistent event neighbors")
        if prev and (event["switched"] != (prev["edges"][p] != cur["edges"][p])
                     or abs(event["delta_n"]-cur["pad_n"][p]+prev["pad_n"][p]) > 1e-12):
            raise ValueError("Changed contact identity or force jump")


def _panels(results):
    primary = [r for r in results if r["floor_us"] == results[0]["floor_us"]]
    sweep = [r for r in results if r not in primary]
    if sweep:
        reference, = [r for r in primary if r["seed"] == 1007 and r["factor"] == 16 and r["phase"] == "aligned"]
        sweep.insert(0, reference)
    return primary, sweep


def evaluate(build, run, plate, source, execute, mark):
    if plate != "AB" or source["controller"] != "primed" or source["recording"] != SEED:
        raise ValueError("Expected the recorded handoff")
    grid = source["grid"]
    plan = GRIDS[grid]
    scenes = {}
    mark("impulse-fixtures")
    for (p, _, _), (nodes, _, phase), _ in plan:
        key = p, nodes, phase
        if key in scenes:
            continue
        ring = build/f"ring-{p}-{nodes}-{phase}.xml"
        scene = build/f"station-{p}-{nodes}-{phase}.xml"
        execute(build/"oring_fixture", p, str(nodes), "0.00000625", ring, *(["half"] if phase == "half" else []))
        make_station(Path("/opt/yam"), scene, ring, clip=True, flexible=True, capture=True, opposed=True)
        scenes[key] = scene

    def replay(trial):
        case, level, response = trial
        key = contact._key(*case)
        item, _, trace = contact._trial(build, scenes[case[0], level[0], level[2]], case, level,
                                        source["inputs"][key], None, floor=response)
        if item["initial"] != source["initial"][key]:
            raise ValueError("Changed initial handoff joints")
        _validate(item)
        return item, trace

    mark("impulse-replay")
    order = sorted(plan, key=lambda t: -t[1][0]*t[1][1]*(2 if t[0][1] == "valid2" else 1))
    with ThreadPoolExecutor(max_workers=8) as pool:
        trials = dict(zip(order, pool.map(replay, order), strict=True))
    results, movies = [], []
    with (run/"trajectory.csv").open("w", newline="") as stream, (run/"validation.csv").open("w", newline="") as table:
        trajectory = csv.DictWriter(stream, fieldnames=["case", *contact.HEADER])
        trajectory.writeheader()
        cols = ["case", "seed", "nodes", "phase", "factor", "floor_us", "guard_pair", "slide_stop", *policy.FIELDS]
        scores = csv.DictWriter(table, fieldnames=cols, extrasaction="ignore")
        scores.writeheader()
        for trial in plan:
            item, trace = trials[trial]
            # Keep a 100 us overview plus all named contact events. Impulse
            # neighborhoods are stored separately at native resolution.
            steps = list(contact._regular_steps(item["factor"], int(item["steps"])))
            keep = set(steps[::4]) | set(item["events"].values())
            saved = [dict(r, case=item["case"]) for r in trace if r["step"] in keep]
            trajectory.writerows(saved)
            scores.writerow(item)
            item["saved_samples"] = len(saved)
            results.append(item)
            movies.append(dict(item, trace=trace))
    mark("impulse-video")
    primary, sweep = _panels(movies)
    count = video.compose(build, plate, primary, floor_sweep=sweep, compare_mesh=grid == "verify")
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, weights=pi05.REVISION, openpi=pi05.OPENPI,
                    recording=SEED, controller="primed", scripted_arm_indices=[0, 1], learned_grippers=True,
                    fps=30, chunk=16, horizon=4, window=4, first_dt_s=contact.BASE/16,
                    grid=grid, progressive=grid == "verify", nodes=sorted({r["nodes"] for r in results}),
                    floor_us=sorted({r["floor_us"] for r in results}),
                    pad_order=["left_terminal", "left_heel", "right_terminal", "right_heel"])
    collection._dump(run/"summary.json", dict(plate=plate, tool="hook", experiment="handoffimpulse",
        protocol=protocol, results=results, frames=sum(r["frames"] for r in results), video_frames=count,
        steps=sum(int(r["steps"]) for r in results), duration_s=sum(r["elapsed_s"] for r in results),
        timestep_s=contact.BASE, replay_identical=True, mujoco_version="4.2.0", passed=False))


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    rows = []
    for r in data["results"]:
        q = r["impulse"]
        pad = f'{1e6*sum(q["pad_ns"]):.4f}' if q["complete"] else "partial"
        floor = f'{1e6*q["floor_ns"]:.4f}' if q["complete"] else "partial"
        cells = [r["source"][:8], r["nodes"], r["phase"], 1e6*r["dt_s"], r["floor_us"],
                 pad, floor, q["switches"], f'{1e6*r["overlap_m"]:.4f}', r["outcome"], f'{1e3*r["elapsed_s"]:.5f}']
        rows.append("<tr>"+"".join(f"<td>{escape(str(c))}</td>" for c in cells)+"</tr>")
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>Handoff impulse</title><style>body{{font:16px system-ui;max-width:1250px;margin:3em auto;color:#18384a}}
table{{border-collapse:collapse;width:100%}}td,th{{text-align:right;padding:7px;border-bottom:1px solid #ccc}}
pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style><h1>Handoff impulse on plates A and B</h1>
<p>Integrate every solve from 80 to 81.2 ms on A1, 42 to 133.325 ms on A2 and 44 to 47.575 ms on B1.
The floor total includes the ring’s weight. Peaks and guard times cover the entire replay.</p>
{player(run.name, tag)}<table><tr><th>Start</th><th>Nodes</th><th>Phase</th><th>Step (µs)</th>
<th>Floor (µs)</th><th>Pads (µN·s)</th><th>Floor (µN·s)</th><th>Switches</th><th>Depth (µm)</th>
<th>Stop</th><th>End (ms)</th></tr>{"".join(rows)}</table>
<details><summary>Individual pads, edge changes and native solves</summary>
<pre>{escape(json.dumps(data, indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
