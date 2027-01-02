"""Local pipes for one simulator and one optional OpenPI policy per Modal job."""
import csv
import copy
from contextlib import nullcontext
from concurrent.futures import ThreadPoolExecutor
from html import escape
import io
import json
import math
import os
from pathlib import Path
import re
import struct
import subprocess
import time
import threading

from cloud.station_report import _policy, player

PROMPTS = {
    "reach": "Move the left gripper close to the red block.",
    "block": "Pick up the red block with the left gripper.",
    "both": "Raise both grippers together.",
    "ring": "Remove the black O-ring from the groove with both arms, put it in the green tray and withdraw both tools.",
}
STOCK = ("reach", "block", "both")
GUARDS = ("guard_base", "guard_half", "guard_quarter", "guard_prefix")
FOCUS = ("guard_prefix", "wide", "protected")
# Start the most expensive meshes first. Each fixture uses the original target.
IMPACTS = [(n, shifted, factor) for n in (192, 96) for factor in (16, 8) for shifted in (False, True)]
IMPACTS.extend([(96, False, 4), (96, False, 1)])
CASES = {"interface": [("mock", 0, 4), ("hold", 0, 4)],
         "impact": [("impact", 0, 4) for _ in IMPACTS],
         "focus": [(task, 1, 4) for task in FOCUS] + [("fine_start", 0, 4)],
         "pi05refined": [("refined", seed, window) for seed in (0, 1) for window in (4, 16)],
         "pi05repeat": [(task, seed, 4) for _ in range(2) for seed in (0, 1) for task in ("ring", "refined")],
         "yamcheck": [(name, 0, 4) for name in STOCK],
         "guardcheck": [(name, int(name == "guard_prefix"), 4) for name in GUARDS],
         "stockcheck": [("demo_"+name, 0, 4) for name in STOCK],
         "pi05block": [(name, 0, 4) for name in STOCK],
         "pi05ring": [("ring", seed, window) for seed in (0, 1) for window in (4, 16)]}
FIELDS = ("task frames steps elapsed_s dt_s outcome success limited slewed left_yaw right_yaw "
          "left_closing right_opening nearest_m lift_m touched engaged lifted retained captured "
          "cleared arrived released deposited hits peak_n overlap_m gap_m").split()
PIXELS = 360*640*3
_inference = threading.Lock()


def _receive(pipe, size):
    data = pipe.read(size)
    if len(data) != size:
        raise ValueError("Incomplete observation")
    return data


def respond(proc, model, task, window, tape=None):
    timings = []
    while header := proc.stdout.read(4):
        if struct.unpack("<I", header)[0] != len(timings)*window or len(timings)*window >= 150:
            raise ValueError("Invalid control frame")
        q = _receive(proc.stdout, 56)
        rgb = [_receive(proc.stdout, PIXELS) for _ in range(3)]
        if not all(map(math.isfinite, struct.unpack("<14f", q))) or len(set(rgb)) != 3:
            raise ValueError("Invalid observation")
        if task in GUARDS or task in FOCUS or task in ("impact", "fine_start"):
            if model is not None or not tape:
                raise ValueError("Expected recorded targets only")
            start = len(timings)*window
            rows = tape[start:start+16]
            if not rows:
                raise ValueError("Replay exhausted")
            # The runner stops at the last recorded frame. The rest of the
            # fixed width reply is padding and must never be executed.
            reply = b"".join(rows).ljust(16*56, b"\0")
            elapsed = 0
        elif model is None:
            if task not in ("mock", "hold") and task not in {"demo_"+name for name in STOCK}:
                raise ValueError("Missing checkpoint")
            reply = q*16
            elapsed = 0
        else:
            import numpy as np
            images = [np.frombuffer(b, np.uint8).reshape(360, 640, 3) for b in rgb]
            with _inference:
                started = time.perf_counter()
                actions = model.infer(images, np.frombuffer(q, "<f4"), PROMPTS["ring" if task == "refined" else task])
                elapsed = (time.perf_counter()-started)*1000
            if actions.shape != (16, 14) or actions.dtype != np.float32 or not np.isfinite(actions).all():
                raise ValueError("Invalid prediction")
            reply = actions.tobytes()
        timings.append(elapsed)
        proc.stdin.write(reply)
        proc.stdin.flush()
    return timings


def episode(command, model, task, seed, window, mark, tape=None):
    if model is not None:
        model.reset(seed)
    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE) as proc:
        try:
            mark("policy-" + task)
            timings = respond(proc, model, task, window, tape)
        except Exception:
            proc.kill()
            raise
        if proc.wait():
            raise subprocess.CalledProcessError(proc.returncode, command, output=proc.stderr.read())
    return timings


def check(row, timings, task, window, *, refinement=1, after_first=1):
    if refinement not in (1, 2, 4) or refinement != 1 and task != "replay":
        raise ValueError("Unexpected command grid refinement")
    if after_first != 1 and (task != "refined" or after_first not in (2, 4, 8, 16, 32)):
        raise ValueError("Unexpected refinement after the first interval")
    if len(row) != len(FIELDS) or row[0] != task or not re.fullmatch("[a-z_]+", row[5]):
        raise ValueError("Unexpected policy report")
    result = dict(zip(FIELDS, row, strict=True))
    for k, v in result.items():
        if k in ("task", "outcome"):
            continue
        result[k] = float(v)
        if not math.isfinite(result[k]):
            raise ValueError("Invalid policy result")
    n = int(result["frames"])
    elapsed = result["steps"]*result["dt_s"]
    if task in ("refined", "fine_start", "replay"):
        # A 32-way replay halves every step, including the first interval.
        if after_first == 32 and result["dt_s"] != 6.25e-6/32:
            raise ValueError("Expected uniform half steps throughout the B1 replay")
        first = max(16, after_first)
        fine = min(result["steps"], 5333*first*refinement)
        elapsed -= fine*(1-after_first/first)*result["dt_s"]
        result.update(fine_steps=int(fine), first_dt_s=result["dt_s"]*after_first/first)
    if (n < 1 or n > 150 or len(timings) != (n+window-1)//window
            or result["success"] != (result["outcome"] == "success")
            or abs(result["elapsed_s"]-elapsed) > 1e-9
            or task in ("ring", "refined") and result["success"] != result["deposited"]):
        raise ValueError("Inconsistent policy outcome")
    return result


def guard_inputs(volume, source, plate, experiment="guardcheck"):
    """Verify both input files before reserving compute. Send only the selected rows."""
    from cloud.artifacts import read_remote

    def read(name):
        owner, data = read_remote(volume, source["artifact_id"], name)
        if owner != source:
            raise ValueError("Invalid source recording")
        return data.decode()

    original = json.loads(read("summary.json"))
    cases = [tuple(t) for t in original["protocol"]["cases"]]
    kind = original["experiment"]
    if (not (kind == "pi05ring" or (kind == "pi05refined" and experiment == "impact"))
            or original["plate"] != plate or cases != CASES[kind] or not original["replay_identical"]):
        raise ValueError("Mismatched policy protocol")
    rows = list(csv.DictReader(io.StringIO(read("trajectory.csv"))))
    inputs = {}
    for task, seed, _ in dict.fromkeys(CASES[experiment]):
        n = 19 if task in FOCUS else 1
        sample = [row for row in rows if int(row["case"]) == 2*seed][:n]
        if [int(row["frame"]) for row in sample] != list(range(n)):
            raise ValueError("Missing source frames")
        tape = [struct.pack("<14f", *(float(row[f"target_{j}"]) for j in range(14))) for row in sample]
        inputs[task] = tape, sample
    return dict(inputs=inputs, source_experiment=kind,
                source_sha256=source["video"]["sha256"], source_commit=source["git_commit"])


def motion_check(model, build, right=False):
    import numpy as np
    from cloud.recorded import moving, right_motion
    from cloud.scene import make_station

    scene = build / "calibration.xml"
    make_station(Path("/opt/yam"), scene, None, stock=True)
    measured = []

    def native(q, mode):
        return subprocess.run([build/"oring_policy", scene, mode], input=q.astype("<f4").tobytes(),
                              check=True, capture_output=True, timeout=45).stdout

    def heights(q):
        measured.append(q)
        return np.frombuffer(native(q, "--heights"), "<f8").reshape(len(q), 2)

    metrics, sheet = (right_motion if right else moving)(model, heights)
    if sheet is None:
        return metrics
    poses = measured[metrics.get("pose_batch", 0)][[w["frame_index"] for w in metrics["windows"]]]
    views = np.frombuffer(native(poses, "--poses"), np.uint8).reshape(len(poses), 3, 360, 640, 3)
    # Private still only. Alternate measured and rendered views at identical
    # joint poses. The synthetic scene retains the stationary cube.
    simulated = views.transpose(0, 2, 1, 3, 4).reshape(sheet.shape)
    paired = np.stack([sheet.reshape(-1,360,1920,3), simulated.reshape(-1,360,1920,3)], axis=1)
    paired = paired.reshape(-1,1920,3)
    with (build/"calibration.ppm").open("wb") as out:
        out.write(f"P6\n1920 {len(paired)}\n255\n".encode())
        out.write(paired.tobytes())
    return metrics


def impact_check(work, item, layout):
    nodes, shifted, factor = layout
    if item["dt_s"] != 6.25e-6/factor:
        raise ValueError("Unexpected impact step")
    with (work/"impact.csv").open() as stream:
        raw = csv.reader(stream)
        keys = "onset_s onset_speed_m_s depth_m force_n impulse_ns rows impedance_error".split()
        values = dict(zip(keys, map(float, next(raw)), strict=True))
        trace = [list(map(float, row)) for row in raw]
    if (not trace or any(len(row) != 6 or not all(map(math.isfinite, row)) for row in trace)
            or not all(map(math.isfinite, values.values()))
            or abs(trace[-1][0] - (item["steps"]-1)*item["dt_s"]) > 1e-12):
        raise ValueError("Invalid impact trace")
    item.update(nodes=nodes, shifted=shifted, **values)
    return trace


def evaluate(build, run, plate, experiment, execute, mark, volume, replay=None, *, fixed_kernels=False):
    started = time.monotonic()
    from cloud.scene import make_station
    from cloud.pi05 import OPENPI, REVISION
    frames = build / "frames"
    frames.mkdir()
    protocol = dict(cases=CASES[experiment], fps=30, chunk=16, shape=[360, 640, 3],
                    cameras=["overhead", "left_wrist_cam", "right_wrist_cam"])
    model = None
    batch = None
    plates = [plate]*len(CASES[experiment])
    inputs = {}
    if experiment in ("guardcheck", "impact", "focus"):
        mark("guard-source")
        inputs = replay["inputs"]
        protocol.update(source_experiment=replay["source_experiment"],
                        source_sha256=replay["source_sha256"], source_commit=replay["source_commit"])
        if experiment == "impact":
            protocol.update(meshes=IMPACTS, trace=["t_s", "speed_m_s", "normal_m_s", "overlap_m", "load_n", "contacts"])
        elif experiment == "focus":
            protocol.update(right_focal_scale=[1, .75, .75, 1], camera_stop_m=[None, None, .001, .001],
                            first_substeps=[1, 1, 1, 16])
    elif experiment not in ("interface", "stockcheck"):
        from cloud.pi05 import FIXED_KERNELS, Yam
        cache = Path("/artifacts/checkpoints")
        if experiment == "pi05repeat":
            from cloud.repeat import Batch, Probe
            batch = Batch()
            plates = [plate]*4 + ["B" if plate=="A" else "A"]*4
            protocol.update(compiler_flag=FIXED_KERNELS, worker_nonce=os.urandom(16).hex(), plates=plates,
                            applied_call="plain",
                            first_command_only=True, first_substeps=[1,16]*4, camera_stop_m=[None,.001]*4)
        else:
            model = Yam(cache, stage=mark, fixed_kernels=fixed_kernels)
            protocol["compiler_flag"] = FIXED_KERNELS if fixed_kernels else None
            volume.commit()
        protocol.update(weights=REVISION, openpi=OPENPI, prompts=PROMPTS, denoising_steps=10)
        if experiment == "pi05refined":
            protocol.update(first_substeps=16, camera_stop_m=.001, right_focal_scale=1)
        if experiment == "yamcheck":
            mark("moving")
            try:
                protocol["moving"] = motion_check(model, build)
            except RuntimeError as exc:
                label = str(exc)
                if re.fullmatch("recorded-moving-[a-z-]+", label):
                    mark(label)
                raise
        if experiment == "pi05block":
            from cloud.recorded import compare
            mark("recorded")
            try:
                protocol["recorded"] = compare(model, cache)
            except RuntimeError as exc:
                error = str(exc)
                protocol["recorded"] = {"unavailable": error if re.fullmatch("recorded-[a-z-]+", error) else "recorded"}
    results = []
    total = 0
    def simulate(i):
        task, seed, window = CASES[experiment][i]
        work = build / f"rollout-{i}"
        (work/"frames").mkdir(parents=True)
        ring = task in ("ring", "refined", "hold", "impact", "fine_start", *GUARDS, *FOCUS)
        nodes, shifted, factor = IMPACTS[i] if task == "impact" else (96, False, 1)
        fixture, scene = work/"fixture.xml", work/"station.xml"
        if ring:
            execute(build/"oring_fixture", plates[i], str(nodes), "0.00000625", fixture, *(["half"] if shifted else []))
        make_station(Path("/opt/yam"), scene, fixture, clip=ring, flexible=ring,
                     capture=ring, opposed=ring, stock=not ring)
        cmd = [build/"oring_policy", scene, work, work/"frames", plates[i], task, str(window), str(seed)]
        if batch:
            cmd.append("--first-command")
            return episode(cmd, Probe(batch, i), task, seed, window, mark)
        if task == "impact":
            cmd.extend([str(nodes), str(factor), "half" if shifted else "base"])
        # Each client owns its own noise stream. Only the immutable model
        # weights and serialized inference call are shared across rollouts.
        return episode(cmd, copy.copy(model), task, seed, window, mark, inputs[task][0] if inputs else None)

    mark("policy-scene")
    parallel = {"pi05ring": 4, "pi05refined": 4, "pi05repeat": 4, "impact": 8, "focus": 4}
    with (batch.sample() if batch else nullcontext()), ThreadPoolExecutor(max_workers=parallel.get(experiment, 1)) as pool:
        timings = list(pool.map(simulate, range(len(CASES[experiment]))))
    if batch:
        mark("default-control")
        batch.control(mark)
        volume.commit()
    if experiment == "pi05refined" and plate == "A":
        # Leave room for the optional recording probe and final video upload.
        protocol["right_motion"] = {"status": "skipped-time"}
        if time.monotonic()-started < 2100:
            mark("right-motion")
            try:
                protocol["right_motion"] = motion_check(model, build, right=True)
            except Exception:
                protocol["right_motion"] = {"status": "unavailable", "unavailable": "right-render"}
    mark("policy-review")
    video_frames = 0
    impacts, views = [], []
    with (run/"trajectory.csv").open("w") as trace, (run/"validation.csv").open("w") as table:
        cols = ["case", "frame", "start_s", "end_s", "limited", "slewed"]
        cols += [f"{k}_{i}" for k in ("state", "target", "applied", "next") for i in range(14)]
        trace.write(",".join(cols)+"\n")
        csv.writer(table).writerow(["case", "seed", "window", *FIELDS])
        for i, (task, seed, window) in enumerate(CASES[experiment]):
            work = build / f"rollout-{i}"
            times = timings[i]
            row, = csv.reader((work/"result.csv").read_text().splitlines())
            item = check(row, times, task, window)
            states = (work/"states.csv").read_text().splitlines()
            if batch:
                prediction = batch.results[i]
                if (len(states)!=1 or item["success"]
                        or list(map(float, states[0].split(",")[19:33])) != prediction["fixed"]["actions"][0]):
                    raise ValueError("First target does not match native trace")
                item.update(plate=plates[i], prediction=prediction)
            item["guard_pair"] = (work/"pair.txt").read_text()
            item["min_camera_gap_m"] = float((work/"camera_gap.txt").read_text())
            if task == "impact":
                impacts.append(impact_check(work, item, IMPACTS[i]))
            with (work/"views.csv").open() as fh:
                camera_rows = list(csv.DictReader(fh))
            if [(int(q["frame"]), q["camera"]) for q in camera_rows] != [
                    (j, c) for j in range(len(states)) for c in protocol["cameras"]]:
                raise ValueError("Missing camera geometry")
            views.append(camera_rows)
            if len(states) != item["frames"]:
                raise ValueError("Short trajectory")
            if inputs:
                source = inputs[task][1]
                if task == "protected" and item["outcome"] == "camera_clearance":
                    source = source[:len(states)]
                if len(states) != len(source):
                    raise ValueError("Unexpected guard time")
                for line, old in zip(states, source, strict=True):
                    keys = cols[1:]
                    # The coarse fixture matches the original benchmark only.
                    # A refined source also rounds the frame boundary differently.
                    if (task in ("guard_half", "guard_quarter", "protected", "fine_start")
                            or (task == "impact" and (IMPACTS[i] != (96, False, 1)
                                                      or replay["source_experiment"] == "pi05refined"))):
                        keys = [k for k in keys if k.startswith(("target_", "state_"))]
                    new = dict(zip(cols[1:], line.split(","), strict=True))
                    if any(new[k] != old[k] for k in keys):
                        raise ValueError("Changed guard input or original trace")
            for idx, line in enumerate(states):
                values = list(map(float, line.split(",")))
                if (len(values)+1 != len(cols) or values[0] != idx or not all(map(math.isfinite, values))
                        or abs(values[1] - idx/30) > item["dt_s"]/2 + 1e-10):
                    raise ValueError("Invalid control timing")
                trace.write(f"{i},{line}\n")
            total += len(states)
            # Hold the last labelled ring frame for one second in the movie.
            for j in range(len(states)+(30 if task in ("ring", "refined") or inputs else 0)):
                os.link(work/"frames"/f"{min(j, len(states))}.ppm", frames/f"{video_frames}.ppm")
                video_frames += 1
            item.update(seed=seed, window=window, latency_ms=times)
            results.append(item)
            csv.writer(table).writerow([i, seed, window, *row])
    summary = dict(plate=plate, tool="hook", experiment=experiment, protocol=protocol,
                   frames=total, video_frames=video_frames, steps=sum(int(x["steps"]) for x in results),
                   duration_s=sum(x["elapsed_s"] for x in results),
                   timestep_s=results[0]["dt_s"], replay_identical=True, mujoco_version="4.2.0",
                   passed=all(x["success"] for x in results), results=results, views=views, impacts=impacts)
    (run/"summary.json").write_text(json.dumps(summary, allow_nan=False)+"\n")


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    name = {"interface": "Interface check", "stockcheck": "Scripted stock controls",
            "pi05repeat": "First prediction on A and B",
            "impact": "First tip contact", "yamcheck": "Moving YAM calibration",
            "focus": "Framing and camera clearance", "pi05refined": "Refined first command",
            "guardcheck": "Replay of recorded commands",
            "pi05block": "Block and reach",
            "pi05ring": "Ring extraction"}[data["experiment"]]
    policy = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    columns = ["task", "seed", "window", "outcome", "elapsed_s", "limited", "slewed"]
    if data["experiment"] == "pi05repeat":
        columns.insert(0, "plate")
    columns += (["nodes", "shifted", "dt_s", "guard_pair", "onset_speed_m_s", "depth_m", "force_n"]
                if data["experiment"] == "impact" else
                ["min_camera_gap_m", "guard_pair"] if data["experiment"] == "focus" else
                ["dt_s", "guard_pair", "overlap_m", "hits"] if data["experiment"] in ("guardcheck","pi05repeat") else
                ["engaged", "retained", "captured", "cleared", "hits", "deposited"]
                if data["experiment"] in ("pi05ring","pi05refined") else ["nearest_m", "lift_m", "touched"])
    def fmt(x):
        return f"{x:.5g}" if isinstance(x, float) else escape(str(x))
    table = "<tr>"+"".join(f"<th>{c}</th>" for c in columns)+"</tr>"
    for r in data["results"]:
        table += "<tr>"+"".join(f"<td>{fmt(r[c])}</td>" for c in columns)+"</tr>"
    title = name if data["experiment"] in ("stockcheck", "pi05block", "yamcheck", "pi05repeat") else name+" · "+data["plate"]
    note = ""
    if data["experiment"] == "pi05repeat":
        note = ("<p>Each case applies only the first command with compiler autotuning off. "
                "The control repeats inference on those pixels with default settings. "
                "These short tests cannot score a deposit.</p>")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{policy}
<title>{title}</title><style>body{{font:16px system-ui;max-width:1150px;margin:3em auto;color:#173449}}
video{{width:100%}}table{{border-collapse:collapse}}td,th{{padding:6px;border-bottom:1px solid #ccc}}
pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style><h1>{title}</h1>
<p>Three RGB inputs and 14 joint and gripper values. The station view is for review only.
The video joins trials in table order. Each starts at reset.</p>{note}{player(run.name, tag)}
<table>{table}</table><p>Window is the number of absolute commands used from each 16-step prediction.
Limited counts frames with a range correction. Slewed counts frames that ended before a target was reached.
Distances use metres. State and action traces are private.</p>
<details><summary>Protocol, measurements and inference times</summary>
<pre>{escape(json.dumps({k:v for k,v in data.items() if k not in ("views","impacts")}, indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf-8")
