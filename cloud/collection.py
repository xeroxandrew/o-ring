"""Private scripted A/B episodes and their independent policy-rate checks."""

from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
from html import escape
import json
import math
from pathlib import Path
import shutil
import struct

from cloud import episodes, pi05, policy
from cloud.scene import make_station
from cloud.station_report import _policy, player


# Freeze the family and split before rendering. Controls share the nominal
# placement, so their common approach must never leak into a held-out set.
CASES = ("nominal", "limit", "edge", "inward", "closed", "stay")
CONTROLS = {"closed": "held", "stay": "blocked"}
CAMERAS = ("overhead", "left_wrist_cam", "right_wrist_cam")
STEPS = episodes.FRAME_COUNT
JOINTS = struct.Struct("<14f")
TRACKER = "primed"
PREVIEW = 3


def plan(plate):
    if plate not in ("A", "B"):
        raise ValueError("Unknown development plate")
    return [dict(mode=mode, seed=i, group="scripted-deposit-v1", split="development",
                 source="script", recovery=None, control=mode in CONTROLS)
            for i, mode in enumerate(CASES)]


def _dump(path, data):
    path.write_text(json.dumps(data, allow_nan=False, sort_keys=True, indent=2)+"\n", encoding="utf8")


def _hash(path):
    with path.open("rb") as src:
        return hashlib.file_digest(src, "sha256").hexdigest()


def _inventory(root):
    files = {}
    for p in sorted(root.rglob("*")):
        if p.is_symlink():
            raise ValueError("Linked dataset member")
        if p.is_dir() or p == root/"manifest.json":
            continue
        if not p.is_file() or p.suffix not in {".json", ".jsonl", ".parquet", ".csv", ".txt", ".xml"}:
            raise ValueError("Unexpected dataset member")
        files[p.relative_to(root).as_posix()] = dict(size_bytes=p.stat().st_size, sha256=_hash(p))
    return files


def seal(root, metadata):
    files = _inventory(root)
    if not files:
        raise ValueError("Empty dataset")
    _dump(root/"manifest.json", dict(metadata, files=files))
    return dict(sha256=_hash(root/"manifest.json"), files=len(files),
                size_bytes=sum(v["size_bytes"] for v in files.values())+(root/"manifest.json").stat().st_size)


def persist(source, dest, expected):
    """Read back all copied members before publishing the dataset manifest."""
    manifest = source/"manifest.json"
    if _hash(manifest) != expected["sha256"]:
        raise ValueError("Changed dataset manifest")
    files = json.loads(manifest.read_text())["files"]
    dest.mkdir(parents=True, exist_ok=False)
    for name in files:
        member = dest/name
        member.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source/name, member)
    if _inventory(dest) != files:
        raise ValueError("Dataset copy differs")
    shutil.copyfile(manifest, dest/"manifest.json")
    if _hash(dest/"manifest.json") != expected["sha256"]:
        raise ValueError("Manifest copy differs")


def _vector(row, name):
    return [float(row[f"{name}_{i}"]) for i in range(14)]


def _read(path):
    with path.open() as fh:
        return list(csv.DictReader(fh))


def transitions(path):
    """Cross-check the native clock, complete transitions and evaluator alignment."""
    rows = _read(path/"transitions.csv")
    labels = _read(path/"evaluator.csv")
    views = _read(path/"calibration.csv")
    if (len(rows) != STEPS or [(int(v["frame"]), v["camera"]) for v in views] !=
            [(i, cam) for i in range(STEPS) for cam in CAMERAS]):
        raise ValueError("Missing view or transition")
    tick, time, previous = 0, 0., None
    for i, (row, label) in enumerate(zip(rows, labels, strict=True)):
        if (len(row) != 75 or len(label) != 30+3*96
                or not all(math.isfinite(float(x)) for r in (row, label) for x in r.values())
                or int(row["frame"]) != i or int(label["frame"]) != i
                or int(row["tick"]) != tick or float(row["time_s"]) != time or float(label["time_s"]) != time
                or previous is not None and previous != _vector(row, "state")):
            raise ValueError("Discontinuous observation")
        previous = _vector(row, "next")
        step = 25e-6 if i < 132 else 6.25e-6
        end = int(row["next_tick"])
        time = float(row["next_time_s"])
        if (end <= tick or abs(time-(i+1)/episodes.FPS) > step/2 + 1e-12
                or abs(time-float(row["time_s"])-(end-tick)*step) > 1e-12):
            raise ValueError("Off-clock command")
        tick = end
    return rows


def frames(rgb, rows):
    with rgb.open("rb") as stream:
        for i, row in enumerate(rows):
            images = tuple(stream.read(policy.PIXELS) for _ in CAMERAS)
            yield i, float(row["time_s"]), _vector(row, "state"), _vector(row, "command"), images
        if stream.read(1):
            raise ValueError("Unexpected trailing image")


def check_replay(path, rows, *, refinement=1):
    with (path/"result.csv").open() as fh:
        result, = csv.reader(fh)
    with (path/"states.csv").open() as fh:
        trace = [list(map(float, row)) for row in csv.reader(fh)]
    item = policy.check(result, [0]*len(trace), "replay", 1, refinement=refinement)
    gap = float((path/"camera_gap.txt").read_text())
    if (not math.isfinite(gap) or item["dt_s"] != 6.25e-6/refinement or not 1 <= len(trace) <= len(rows)
            or item["frames"] != len(trace) or item["elapsed_s"] != trace[-1][2]):
        raise ValueError("Wrong replay duration")
    state, start = _vector(rows[0], "state"), 0.
    for i, line in enumerate(trace):
        if (len(line) != 61 or not all(map(math.isfinite, line)) or line[0] != i
                or line[1] != start or abs(start-i/episodes.FPS) > 3.126e-6 or line[2] <= start
                or line[2] > (i+1)/episodes.FPS + 3.126e-6
                or line[5:19] != state or line[19:33] != _vector(rows[i], "command")):
            raise ValueError("Replay differs from source")
        state, start = line[47:], line[2]
    if item["outcome"] in ("success", "horizon") and (
            len(trace) != STEPS or item["steps"] != 831995*refinement or gap <= .001
            or item["success"] != item["deposited"] or item["success"] and item["hits"]):
        raise ValueError("Invalid terminal classification")
    return dict(item, min_camera_gap_m=gap, pair=(path/"pair.txt").read_text())


def qualifies(mode, result):
    if (result["frames"] != STEPS or result["hits"] or result["limited"]
            or result["min_camera_gap_m"] <= .001 or result["gap_m"] <= 0 or result["overlap_m"] >= 5e-6
            or not all(result[k] for k in ("engaged", "lifted", "retained", "captured", "cleared", "arrived"))):
        return False
    if mode in CONTROLS:
        return (result["outcome"] == "horizon" and not result["success"] and not result["deposited"]
                and bool(result["released"]) == (mode == "stay"))
    return result["outcome"] == "success" and bool(result["deposited"] and result["released"])


def disposition(mode, outcome, replay):
    if mode in CONTROLS:
        return "negative_control"
    if outcome != "deposited":
        return "script_failure"
    if replay["outcome"].startswith("invalid_"):
        return "invalid_replay"
    return "executable" if replay["success"] and qualifies(mode, replay) else "replay_failure"


def collect(build, run, plate, commit, execute, mark):
    cases = plan(plate)
    pi05._select_kernels(True)
    mark("collection-loader")
    import torch
    torch.set_num_threads(1)
    torch.use_deterministic_algorithms(True)
    torch.manual_seed(0)
    root = run.parent/"episodes"
    root.mkdir()
    scene = root/"station.xml"
    mark("collection-scene")
    execute(build/"oring_fixture", plate, "96", "0.000025", root/"ring.xml")
    make_station(Path("/opt/yam"), scene, root/"ring.xml", clip=True, flexible=True, capture=True, opposed=True)

    def capture(case, path, film=False):
        path.mkdir(parents=True)
        execute(build/"oring_capture", scene, path, plate, "hook", "deposit", case["mode"],
                "--collect", str(case["seed"]), *([build/"frames"] if film else []))

    def replay(case):
        folder = root/case["mode"]
        rows = transitions(folder/"native")
        tape = build/(case["mode"]+".bin")
        tape.write_bytes(b"".join(JOINTS.pack(*_vector(row, "command")) for row in rows))
        out = folder/"replay"
        out.mkdir()
        execute(build/"oring_policy", scene, out, plate, "--replay", tape, case["mode"], TRACKER)
        return check_replay(out, rows)

    mark("collection-capture")
    with ThreadPoolExecutor(max_workers=7) as pool:
        repeat = build/"repeat"
        jobs = [pool.submit(capture, case, root/case["mode"]/"native", i == 0)
                for i, case in enumerate(cases)]
        jobs.append(pool.submit(capture, cases[0], repeat))
        for job in jobs:
            job.result()

        mark("collection-repeat")
        nominal = root/"nominal"/"native"
        for name in ("transitions.csv", "evaluator.csv", "calibration.csv", "validation.csv", "scene.json", "rgb.bin"):
            if _hash(nominal/name) != _hash(repeat/name):
                raise ValueError("Nominal reset differed")
        shutil.rmtree(repeat)
        mark("collection-score")
        with (run/"validation.csv").open("w") as out:
            for i, case in enumerate(cases):
                src = root/case["mode"]/"native"/"validation.csv"
                head, row = src.read_text().splitlines()
                if not i:
                    print(head, file=out)
                print(row, file=out)
        execute(build/"oring_capture", "--review", run)
        summary = json.loads((run/"summary.json").read_text())
        outcomes = _read(run/"validation.csv")
        if not summary["qualified"] or [r["case"] for r in outcomes] != list(CASES):
            raise ValueError("Script controls failed")
        mark("collection-replay")
        checks = list(pool.map(replay, cases))

    for case, outcome, result in zip(cases, outcomes, checks, strict=True):
        mode = case["mode"]
        mark("collection-encode-"+mode)
        folder = root/mode
        native = folder/"native"
        scene_config = json.loads((native/"scene.json").read_text())
        if scene_config["seed"] != case["seed"] or scene_config["mujoco_version"] != summary["mujoco_version"]:
            raise ValueError("Unexpected capture source")
        rgb = native/"rgb.bin"
        loader = episodes.write_episode(folder/"lerobot", frames(rgb, transitions(native)), policy.PROMPTS["ring"])
        case.update(id=run.name+"-"+mode, scene=scene_config, outcome=outcome["outcome"],
                    replay=result, loader=loader, disposition=disposition(mode, outcome["outcome"], result),
                    rgb_sha256=_hash(rgb), commands_sha256=_hash(build/(mode+".bin")))
        rgb.unlink()

    mark("collection-seal")
    protocol = dict(cases=list(CASES), fps=episodes.FPS, chunk=episodes.CHUNK_SIZE, cameras=CAMERAS,
                    tracker=TRACKER, preview=PREVIEW,
                    fixed_kernels=True, xla_flags=pi05.FIXED_KERNELS, deterministic_cpu=True,
                    controller="absolute targets sampled before the interval", prompt=policy.PROMPTS["ring"],
                    nodes=96, replay_dt_s=6.25e-6, first_ratio=16, lerobot_revision=episodes.REVISION)
    bundle = seal(root, dict(version=1, source_commit=commit, plate=plate, session=run.name, episodes=cases,
                             protocol=protocol, license="private", operator=None, training_enabled=False))
    shutil.copyfile(nominal/"transitions.csv", run/"trajectory.csv")
    summary.update(experiment="collect", protocol=protocol, dataset=bundle, results=cases,
                   video_frames=STEPS, frames=STEPS*len(cases),
                   controls_correct=all(qualifies(c["mode"], c["replay"]) for c in cases if c["control"]),
                   executable=sum(c["disposition"] == "executable" for c in cases))
    _dump(run/"summary.json", summary)


def render_report(run, tag):
    s = json.loads((run/"summary.json").read_text())
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    title = "Scripted collection · Plate "+s["plate"]
    rows = ""
    for case in s["results"]:
        r = case["replay"]
        cells = [case["mode"], case["seed"], case["outcome"], r["outcome"], f'{1000*r["elapsed_s"]:.2f}',
                 int(r["limited"]), int(r["slewed"]), case["disposition"]]
        rows += "<tr>"+"".join(f"<td>{escape(str(x))}</td>" for x in cells)+"</tr>"
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>{title}</title><style>body{{max-width:980px;margin:3em auto;color:#18384a;font:16px system-ui}}
video{{width:100%}}table{{border-collapse:collapse;width:100%;text-align:left}}
td,th{{padding:8px;border-bottom:1px solid #bbb}}pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style>
<h1>{title}</h1><p>{s['frames']} synchronized transitions · {s['executable']} executable deposits · development only</p>
{player(run.name, tag)}<p>The video shows the nominal native script. Each replay starts from the same
placement and sends the recorded absolute targets to the guarded controller at 30 Hz.</p>
<table><tr><th>Placement</th><th>Seed</th><th>Script</th><th>Replay</th><th>End (ms)</th><th>Limited</th>
<th>Slewed</th><th>Disposition</th></tr>{rows}</table>
<p>Limited and slewed count frames with range clipping and incomplete travel respectively.
Each loader check compares all three views, the joint state and each 16-step action window, including padding.</p>
<details><summary>Private checks and provenance</summary><pre>{escape(json.dumps(s, indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
