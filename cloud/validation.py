"""Paired, live 30 Hz validation of the original YAM checkpoint and one adapter."""

from concurrent.futures import ThreadPoolExecutor
import copy
import csv
from html import escape
import io
import json
import math
from pathlib import Path
import re

from cloud import collection, episodes, paired, pi05, pilot, policy, ten, validation_video
from cloud.scene import make_station
from cloud.station_report import _policy, player


LABELS = ("pretrained", "adapted")
WINDOW = 4


def cases(plate):
    valid = [c for c in pilot.plan(plate, "holdout") if c["split"] == "validation"]
    if [c["mode"] for c in valid] != ["valid1", "valid2"]:
        raise ValueError("Unexpected validation cases")
    return [(case, label) for case in valid for label in LABELS]


def _starts(root, plate, pins, *, include_images=False):
    """Only read the validation initialization. The policy never receives a teacher action."""
    import numpy as np
    import pyarrow.parquet as pq
    from PIL import Image

    ten.validate(pins)
    src, = [s for s in pins["sources"] if s["plate"] == plate and s["experiment"] == "holdout"]
    if not re.fullmatch("art_[a-f0-9]{32}", src["session"]):
        raise ValueError("Unknown validation bundle")
    base = root / "datasets" / src["session"]
    metadata = base / "manifest.json"
    if collection._hash(metadata) != src["sha256"]:
        raise ValueError("Changed validation manifest")
    manifest = json.loads(metadata.read_bytes())
    if (manifest["plate"] != plate or manifest["session"] != src["session"]
            or manifest["experiment"] != "holdout" or manifest["training_ids"]):
        raise ValueError("Unexpected held-out split")
    starts = {}
    for case, _ in cases(plate)[::2]:
        name = case["mode"]
        rec, = [r for r in manifest["episodes"] if r["mode"] == name]
        if any(rec[k] != v for k, v in case.items()) or rec["eligible"]:
            raise ValueError("Unexpected placement")
        rel = name+"/lerobot/data/chunk-000/episode_000000.parquet"
        path = base / rel
        if collection._hash(path) != manifest["files"][rel]["sha256"]:
            raise ValueError("Changed observation file")
        file = pq.ParquetFile(path)
        cols = ["frame_index", "observation.state", *episodes.CAMERAS]
        first, = next(file.iter_batches(batch_size=1, columns=cols, use_threads=False)).to_pylist()
        if first["frame_index"] != 0:
            raise ValueError("Missing initial state")
        images = []
        for camera in episodes.CAMERAS:
            with Image.open(io.BytesIO(first[camera]["bytes"])) as pic:
                images.append(np.asarray(pic.convert("RGB")))
        state = np.asarray(first["observation.state"], dtype=np.float32)
        starts[name] = dict(scene=rec["scene"], state=state.tolist(),
                            observation=pi05._digest(*images, state, policy.PROMPTS["ring"].encode("utf8")))
        if include_images:
            starts[name]["images"] = images
    return starts


def _check_trace(rows, commands, item, trace, *, after_first=1):
    n = int(item["frames"])
    # Camera times always round to the original 6.25 microsecond grid.
    grid = 6.25e-6
    if (not 1 <= n <= 141 or len(rows) != n or len(trace) != (n+WINDOW-1)//WINDOW
            or len(commands) != len(trace)*WINDOW or after_first not in (1, 2, 4, 8, 16, 32)
            or item["dt_s"] != grid/after_first
            or item["outcome"] in ("horizon", "success") and n != 141
            or item["success"] and (item["hits"] or not item["deposited"])):
        raise ValueError("Incorrect paired rollout length or outcome")
    for j, row in enumerate(rows):
        if (len(row) != 61 or not all(map(math.isfinite, row)) or row[0] != j
                or abs(row[1]-j/30) > grid/2+1e-10 or row[2] <= row[1]
                or row[19:33] != list(commands[j]) or j and rows[j-1][47:61] != row[5:19]):
            raise ValueError("Mismatched native observation or target")
    if rows[-1][2] != item["elapsed_s"]:
        raise ValueError("Mismatched stop time")


def compare(left, right, a, b):
    """Compare the common prefix without dropping the run that lasted longer."""
    if ((left["label"], right["label"]) != LABELS or left["mode"] != right["mode"]
            or left["seed"] != right["seed"] or left["scene"] != right["scene"]
            or a[0][5:19] != b[0][5:19]):
        raise ValueError("Mismatched reset")
    x, y = left["calls"], right["calls"]
    if (not x or not y or any(x[0][k] != y[0][k] for k in ("inputs", "observation"))
            or any(i["noise"] != j["noise"] for i, j in zip(x, y))):
        raise ValueError("Mismatched initial inputs or random draws")
    # An earlier terminal guard can shorten the final control interval.
    shared = [(p, q) for p, q in zip(a, b) if p[2] == q[2]]
    return dict(mode=left["mode"], shared_draws=min(len(x), len(y)),
                first_chunk_changed=x[0]["targets"] != y[0]["targets"],
                first_target_changed=a[0][19:33] != b[0][19:33],
                shared_endpoints=len(shared),
                changed_references=sum(p[33:47] != q[33:47] for p, q in shared),
                changed_next_states=sum(p[47:] != q[47:] for p, q in shared))


def evaluate(build, run, plate, source, execute, mark):
    root = Path("/artifacts")
    controller = source["controller"]
    flag = {"hold": "--validation", "primed": "--validation-primed"}[controller]
    mark("validation-starts")
    starts = _starts(root, plate, source["pins"])
    parent = source.get("parent")
    models = paired.models(root, source["pins"], source["key"], source["summary"], mark, parent)
    mark("validation-scene")
    fixture, scene = build/"ring.xml", build/"station.xml"
    execute(build/"oring_fixture", plate, "96", "0.00000625", fixture)
    make_station(Path("/opt/yam"), scene, fixture, clip=True, flexible=True, capture=True, opposed=True)
    plan = cases(plate)

    def rollout(i):
        case, label = plan[i]
        mode, seed = case["mode"], case["seed"]
        work = build / f"rollout-{i}"
        out, frames = work / "out", work / "frames"
        out.mkdir(parents=True)
        frames.mkdir()
        cmd = [build/"oring_policy", scene, out, frames, plate, "refined", str(WINDOW), str(seed),
               flag, mode, label]
        client = copy.copy(models[label])
        times = policy.episode(cmd, client, "refined", seed, WINDOW, lambda _: None)
        return times, client.trace, client.commands

    mark("validation-simulation")
    with ThreadPoolExecutor(max_workers=4) as pool:
        trials = list(pool.map(rollout, range(len(plan))))
    mark("validation-traces")
    results, states = [], []
    with (run/"trajectory.csv").open("w", newline="") as stream, (run/"validation.csv").open("w", newline="") as table:
        trajectory, scores = csv.writer(stream), csv.writer(table)
        trajectory.writerow(["case", "frame", "start_s", "end_s", "limited", "slewed",
                             *(f"{k}_{j}" for k in ("state", "target", "applied", "next") for j in range(14))])
        scores.writerow(["case", "mode", "label", "seed", "window", *policy.FIELDS])
        for i, (case, label) in enumerate(plan):
            mode, seed = case["mode"], case["seed"]
            out = build / f"rollout-{i}" / "out"
            times, calls, commands = trials[i]
            row, = csv.reader((out/"result.csv").read_text().splitlines())
            item = policy.check(row, times, "refined", WINDOW)
            raw = list(csv.reader((out/"states.csv").read_text().splitlines()))
            rows = [list(map(float, line)) for line in raw]
            _check_trace(rows, commands, item, calls)
            settings = json.loads((out/"scene.json").read_bytes())
            ref = starts[mode]
            if (settings != ref["scene"] or rows[0][5:19] != ref["state"]
                    or calls[0]["observation"] != ref["observation"]):
                raise ValueError("Validation reset differs from the pilot")
            if controller == "primed":
                start = int((out/"blend.txt").read_text())
                if start != 141 and not 1 <= start < len(rows):
                    raise ValueError("Invalid smoothing transition")
                item["blend_frame"] = start if start < 141 else None
            item.update(mode=mode, label=label, seed=seed, scene=settings, window=WINDOW,
                        original_observation=calls[0]["observation"] == ref["observation"],
                        calls=calls, latency_ms=times, guard_pair=(out/"pair.txt").read_text(),
                        min_camera_gap_m=float((out/"camera_gap.txt").read_text()))
            states.append(rows)
            results.append(item)
            trajectory.writerows([i, *r] for r in raw)
            scores.writerow([i, mode, label, seed, WINDOW, *row])
    mark("validation-matching")
    pairs = [compare(results[i], results[i+1], states[i], states[i+1]) for i in (0, 2)]
    mark("validation-video")
    count = validation_video.compose(build, plate, results, controller, continued=parent is not None)
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, weights=pi05.REVISION, openpi=pi05.OPENPI,
                    adapter=source["summary"]["adapter"], split=source["summary"]["protocol"]["split"],
                    cameras=collection.CAMERAS, prompt=policy.PROMPTS["ring"], fps=30, denoising_steps=10,
                    chunk=16, window=WINDOW, controller=controller, horizon=141, first_ratio=16,
                    camera_stop_m=.001, nodes=96)
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment="approachcheck" if parent else "paired",
        protocol=protocol, pairs=pairs, results=results,
        frames=sum(map(len, states)), video_frames=count, steps=sum(int(r["steps"]) for r in results),
        duration_s=sum(r["elapsed_s"] for r in results), timestep_s=6.25e-6, replay_identical=True,
        mujoco_version=results[0]["scene"]["mujoco_version"], passed=all(r["success"] for r in results)))


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    title = f'Validation on plate {data["plate"]} with the {data["protocol"]["controller"]} controller'
    if data["experiment"] == "approachcheck":
        title += " after 48 additional updates"
    columns = "mode label outcome elapsed_s engaged captured cleared deposited hits peak_n limited slewed".split()
    table = "<tr>"+"".join(f"<th>{k}</th>" for k in columns)+"</tr>"
    for r in data["results"]:
        table += "<tr>"+"".join(f"<td>{escape(str(r[k]))}</td>" for k in columns)+"</tr>"
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>{title}</title><style>body{{font:16px system-ui;max-width:1180px;margin:3em auto;color:#18384a}}
table{{border-collapse:collapse}}td,th{{padding:6px;border-bottom:1px solid #ccc}}
pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style><h1>{title}</h1>
<p>Each pair starts from the same observations and noise. Both models execute four commands before
replanning. The primed controller can also preview three targets from the current prediction.
Playback is half speed. A stopped arm pair freezes until its comparison finishes.</p>
{player(run.name, tag)}<table>{table}</table>
<p>Time is in simulated seconds. Hits count occupied groove probes out of 128. Peak load is in newtons.
Limited counts intervals with a range clamp. Slewed counts intervals ending at the rate limit.
Latency includes compilation on the first call per model.</p>
<details><summary>Private checks and inference timings</summary>
<pre>{escape(json.dumps(data, indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
