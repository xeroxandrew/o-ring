"""Replay the original collection commands without regenerating any training rows."""

from concurrent.futures import ThreadPoolExecutor
import csv
from html import escape
import json
import math
from pathlib import Path

from cloud import collection, pi05, policy
from cloud.station_report import _policy, player


TRACKER = "soft"
COMPARISONS = ("hold", "advance", "cubic", "firm")


def verified_source(volume, record, plate):
    key = record["artifact_id"]
    # The launcher verified this member through the volume API. A mounted
    # volume need not have native filesystem link counts and root metadata.
    member = volume/key/"summary.json"
    if collection._hash(member) != record["summary_sha256"]:
        raise ValueError("Collection inventory mismatch")
    summary = json.loads(member.read_text())
    source = volume/"datasets"/key
    path = source/"manifest.json"
    if (summary["experiment"] != "collect" or summary["plate"] != plate or not summary["qualified"]
            or not summary["replay_identical"] or not summary["protocol"]["fixed_kernels"]
            or collection._hash(path) != summary["dataset"]["sha256"]):
        raise ValueError("Unexpected collection source")
    meta = json.loads(path.read_text())
    if (meta["source_commit"] != record["git_commit"] or meta["session"] != key or meta["plate"] != plate
            or meta["episodes"] != summary["results"] or meta["protocol"] != summary["protocol"]
            or [c["mode"] for c in meta["episodes"]] != list(collection.CASES)):
        raise ValueError("Mismatched source cases")
    return source, meta, summary


def inputs(build, source, meta):
    def verify(path):
        name = path.relative_to(source).as_posix()
        if collection._hash(path) != meta["files"][name]["sha256"]:
            raise ValueError("Changed replay member")

    # Keep the same relative paths to the worker's pinned robot meshes.
    scene = build/"station.xml"
    for name in meta["files"]:
        if Path(name).suffix == ".xml" and Path(name).name == name:
            verify(source/name)
            (build/name).write_bytes((source/name).read_bytes())
    tapes = {}
    for episode in meta["episodes"]:
        mode = episode["mode"]
        native = source/mode/"native"
        for name in ("transitions.csv", "calibration.csv", "evaluator.csv"):
            verify(native/name)
        rows = collection.transitions(native)
        tape = build/(mode+".bin")
        tape.write_bytes(b"".join(collection.JOINTS.pack(*collection._vector(r, "command")) for r in rows))
        if collection._hash(tape) != episode["commands_sha256"]:
            raise ValueError("Changed command bytes")
        tapes[mode] = tape, rows, collection._read(native/"evaluator.csv")
    return scene, tapes


def tracking(work, rows, labels, result):
    """Compare the measured sites and compensated servo inputs on matching frames."""
    with (work/"drive.csv").open() as stream:
        drive = [list(map(float, r)) for r in csv.reader(stream)]
    if len(drive) != result["frames"]:
        raise ValueError("Missing drive observations")
    errors = []
    for i, line in enumerate(drive):
        if (len(line) != 20 or line[0] != i or not all(map(math.isfinite, line))
                or abs(line[1]-float(rows[i]["time_s"])) > 16e-6):
            raise ValueError("Off-clock drive observation")
        sample = []
        for j, side in enumerate(("left", "right")):
            base = 2+9*j
            xyz = [float(labels[i][f"{side}_{axis}_m"]) for axis in "xyz"]
            servo = [float(rows[i][f"applied_{7*j+k}"]) for k in range(6)]
            sample += [math.dist(line[base:base+3], xyz),
                       max(abs(a-b) for a, b in zip(line[base+3:base+9], servo, strict=True))]
        errors.append(sample)
    result["approach_peak"] = list(map(max, zip(*errors[:10])))
    result["last_sample"] = errors[-1]
    return drive


def qualifies(mode, result):
    if (result["frames"] != collection.STEPS or result["hits"] or result["limited"]
            or result["min_camera_gap_m"] <= .001 or result["gap_m"] <= 0 or result["overlap_m"] >= 5e-6
            or not all(result[k] for k in ("engaged", "lifted", "retained", "captured", "cleared", "arrived"))):
        return False
    if mode in collection.CONTROLS:
        return (result["outcome"] == "horizon" and not result["success"] and not result["deposited"]
                and bool(result["released"]) == (mode == "stay"))
    return result["outcome"] == "success" and bool(result["deposited"] and result["released"])


def evaluate(build, run, plate, record, execute, mark):
    pi05._select_kernels(True)
    mark("control-inputs")
    source, meta, summary = verified_source(Path("/artifacts"), record, plate)
    scene, tapes = inputs(build, source, meta)
    cases = [(mode, TRACKER) for mode in collection.CASES]
    # The filmed run has a separate, camera-free repeat. All comparisons
    # replay the nominal tape from the same start.
    cases += [cases[0]] + [("nominal", method) for method in COMPARISONS]

    def simulate(index):
        mode, method = cases[index]
        tape, rows, labels = tapes[mode]
        work = build/str(index)
        work.mkdir()
        execute(build/"oring_policy", scene, work, plate, "--replay", tape, mode, method,
                *([build/"frames"] if not index else []))
        item = collection.check_replay(work, rows)
        measurements = tracking(work, rows, labels, item)
        item.update(mode=mode, method=method, correct=qualifies(mode, item))
        with (work/"states.csv").open() as fh:
            states = list(csv.reader(fh))
        return item, states, measurements

    mark("control-simulation")
    with ThreadPoolExecutor(max_workers=8) as pool:
        trials = list(pool.map(simulate, range(len(cases))))
    mark("control-review")
    if trials[0] != trials[len(collection.CASES)]:
        raise ValueError("Reset changed replay")
    results = [trial[0] for trial in trials]
    legacy = results[len(collection.CASES)+1]
    if any(legacy[k] != v for k, v in meta["episodes"][0]["replay"].items()):
        raise ValueError("Original replay changed")
    with (run/"validation.csv").open("w", newline="") as fh:
        fields = ["mode", "method", "correct", *policy.FIELDS, "min_camera_gap_m", "pair"]
        writer = csv.DictWriter(fh, fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(results)
    with (run/"trajectory.csv").open("w", newline="") as fh:
        out = csv.writer(fh)
        out.writerow(["case", "frame", "start_s", "end_s", "limited", "slewed",
                      *(f"{k}_{j}" for k in ("state", "target", "applied", "next") for j in range(14)),
                      *(f"{side}_{k}" for side in ("left", "right")
                        for k in ("x_m", "y_m", "z_m", *(f"servo_{j}" for j in range(6))))])
        for i, (_, states, drive) in enumerate(trials):
            for row, sample in zip(states, drive, strict=True):
                out.writerow([i, *row, *sample[2:]])
    protocol = dict(cases=cases, fixed_kernels=True, xla_flags=pi05.FIXED_KERNELS,
                    source_commit=record["git_commit"], source_video=record["video"]["sha256"],
                    dataset_sha256=summary["dataset"]["sha256"], fps=30, preview=2,
                    methods=list(COMPARISONS), tracker=TRACKER)
    collection._dump(run/"summary.json", dict(
        experiment="control", plate=plate, tool="hook", protocol=protocol, results=results,
        mujoco_version=summary["mujoco_version"], timestep_s=results[0]["dt_s"],
        frames=sum(int(r["frames"]) for r in results), steps=sum(int(r["steps"]) for r in results),
        video_frames=int(results[0]["frames"])+1, replay_identical=True, legacy_identical=True,
        passed=all(r["correct"] for r in results[:len(collection.CASES)])))


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    title = "Joint tracking · Plate "+data["plate"]
    rows = ""
    for r in data["results"]:
        left, _, right, _ = r["approach_peak"]
        cells = [r["mode"], r["method"], r["outcome"], f'{r["elapsed_s"]*1000:.2f}',
                 int(r["hits"]), f"{left*1e6:.2f}", f"{right*1e6:.2f}", f'{r["gap_m"]*1e6:.3f}']
        rows += "<tr>"+"".join(f"<td>{escape(str(x))}</td>" for x in cells)+"</tr>"
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>{title}</title><style>body{{font:16px system-ui;color:#15374a;max-width:974px;margin:3em auto}}
video{{width:100%}}table{{border-collapse:collapse;width:100%}}td,th{{text-align:left;padding:7px;border-bottom:1px solid #ccc}}
pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style><h1>{title}</h1>
<p>The video shows the first replay. The seventh repeats it with rendering off.
All comparisons use the same nominal command sequence.</p>{player(run.name, tag)}
<table><tr><th>Case</th><th>Drive</th><th>Stop</th><th>End (ms)</th><th>Hits</th><th>Left (µm)</th>
<th>Right (µm)</th><th>Guard margin (µm)</th></tr>{rows}</table>
<p>Left and right are maximum tip differences from the script over the first ten sampled frames
or until the first stop. Guard margin includes the blade allowance.</p>
<details><summary>Measurements and settings</summary><pre>{escape(json.dumps(data, indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
