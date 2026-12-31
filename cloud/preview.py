"""Match the first Hermite segment across all sources for its three arm targets."""

from concurrent.futures import ThreadPoolExecutor
import copy
import csv
from html import escape
import hashlib
import json
import math
from pathlib import Path
import subprocess

from cloud import adapt, collection, paired, path_reference, paths, pi05, policy, preview_video, slides, validation
from cloud.scene import make_station
from cloud.station_report import _policy, player


def check_chunk(mask, actual, script, learned):
    """Check the C++ selection, including both clip channels and the unused tail."""
    if mask not in slides.MASKS or any(len(chunk) != 16*14*4 for chunk in (actual, script, learned)):
        raise ValueError("Unexpected preview input")
    for k in range(16):
        for j in range(14):
            start = (14*k+j)*4
            source = script if k < 3 and mask[k] == "0" and j not in (6, 13) else learned
            if actual[start:start+4] != source[start:start+4]:
                raise ValueError("Changed arm or clip target")


def common_grid(items):
    # A stopped solve can occur between regular samples. Keep only shared
    # 200 us samples starting at reset, never extrapolate a stopped trial.
    last = min(25601, min(int(item["steps"]) for item in items))
    grid = range(1, last+1, 512)
    if len(grid) < 2:
        raise ValueError("No common preview interval")
    return grid


def compare(rows, script, grid):
    live = {r["step"]: r for r in rows}
    if (len(live) != len(rows) or any(k not in live for k in grid)
            or any(k not in script for k in live)
            or any(live[1][s+"_"+k] != script[1][s+"_"+k] for s in paths.SIDES for k in paths.FIELDS[:13])):
        raise ValueError("Unmatched preview solve or initial pose")
    trace = [paths._offsets(live[k], script[k]) for k in grid]
    rms = [math.sqrt(sum(r[s+"_d_um"]**2 for r in trace)/len(trace)) for s in paths.SIDES]
    end = rows[-1]
    return rms, trace, paths._offsets(end, script[end["step"]])


def evaluate(build, run, plate, source, execute, mark):
    root = Path("/artifacts")
    mark("preview-references")
    cases = [case for case, _ in validation.cases(plate)[::2]]
    starts = validation._starts(root, plate, source["pins"])
    refs = {c["mode"]: path_reference.reference(root, plate, source["pins"], c) for c in cases}
    script = {mode: b"".join(collection.JOINTS.pack(*q) for q in client.targets[:16])
              for mode, (client, _, _) in refs.items()}
    models = paired.models(root, source["pins"], source["key"], source["summary"], mark,
                           source["parent"], source["prior_key"])
    fixture, scene = build/"ring.xml", build/"station.xml"
    execute(build/"oring_fixture", plate, "96", "0.00000625", fixture)
    make_station(Path("/opt/yam"), scene, fixture, clip=True, flexible=True, capture=True, opposed=True)
    learned = {}
    stops = {}

    def trial(args):
        case, label, mask = args
        mode, seed = case["mode"], case["seed"]
        control = mask == "script"
        name = f"{mode}-script" if control else f"{mode}-{label}-{mask}"
        out, frames = build/name/"out", build/name/"frames"
        out.mkdir(parents=True)
        frames.mkdir()
        cmd = [build/"oring_policy", scene, out, frames, plate, "refined", "4", str(seed),
               "--preview", mode, mask]
        if control or mask == "111":
            if control:
                client, archive, rec = refs[mode]
                cmd.append(",".join(map(str, stops[mode])))
            else:
                client = copy.copy(models[label])
            times = policy.episode(cmd, client, "refined", seed, 4, lambda _: None)
        else:
            subprocess.run(cmd, input=script[mode]+learned[mode, label], check=True,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            times = [None]  # one stored prediction, no inference
        result, = csv.reader((out/"result.csv").read_text().splitlines())
        item = policy.check(result, times, "refined", 4)
        raw, = csv.reader((out/"states.csv").read_text().splitlines())
        state = list(map(float, raw))
        chunk = (out/"targets.bin").read_bytes()
        stop = (out/"slide_stop.txt").read_text()
        item.update(case=name, label=label, mask=mask, mode=mode, seed=seed,
                    slide_stop=stop, guard_pair=(out/"pair.txt").read_text(), frame_starts_s=[0.],
                    chunk_sha256=hashlib.sha256(chunk).hexdigest())
        start = starts[mode]
        if (item["frames"] != 1 or not 1 <= item["steps"] <= 85328 or item["success"] or item["deposited"]
                or item["outcome"] == "prefix" and item["steps"] != 85328
                or (stop != "none") != (item["outcome"] == "slide_limit")
                or json.loads((out/"scene.json").read_bytes()) != start["scene"]
                or len(state) != 61 or not all(map(math.isfinite, state))
                or state[:3] != [0, 0, item["elapsed_s"]] or state[5:19] != start["state"]
                or collection.JOINTS.pack(*state[19:33]) != chunk[:56]):
            raise ValueError("Invalid first interval")
        if control:
            if (item["outcome"] != "prefix" or rec["scene"] != start["scene"]
                    or client.observation != start["observation"] or raw != archive[0] or chunk != script[mode]):
                raise ValueError("Script differs from the verified deposit")
            item.update(verified_deposit_s=rec["replay"]["elapsed_s"], commands_sha256=rec["commands_sha256"])
        elif mask == "111":
            expected = source["refs"][mode+"-"+label]
            previous = expected["result"]
            outcome = previous["outcome"] if previous["frames"] == 1 else "prefix"
            first, = client.trace
            if (first["observation"] != start["observation"] or adapt.digest(first) != expected["first_call"]
                    or adapt.digest(raw) != expected["first_state"] or chunk != client.first_chunk.tobytes()
                    or item["outcome"] != outcome or outcome != "prefix" and item["guard_pair"] != previous["guard_pair"]):
                raise ValueError("Changed learned first interval")
            item.update(first=first, latency_ms=times)
        else:
            check_chunk(mask, chunk, script[mode], learned[mode, label])
        rows = paths._path(out, item)
        item["samples"] = len(rows)
        return item, rows, chunk

    plan = [(c, label) for c in cases for label in slides.LABELS]
    with ThreadPoolExecutor(max_workers=8) as pool:
        mark("preview-recovery")
        trials = {}
        for item, rows, chunk in pool.map(trial, [(c, label, "111") for c, label in plan]):
            learned[item["mode"], item["label"]] = chunk
            trials[item["case"]] = item, rows
        for mode in starts:
            a, b = [trials[f"{mode}-{key}-111"][0]["first"] for key in slides.LABELS]
            if any(a[k] != b[k] for k in ("inputs", "observation", "noise")):
                raise ValueError("Mismatched adapter inputs")
        mark("preview-swaps")
        mixes = [(case, label, mask) for case, label in plan for mask in slides.MASKS[:-1]]
        for item, rows, _ in pool.map(trial, mixes):
            trials[item["case"]] = item, rows
        for mode in starts:
            stops[mode] = sorted({int(item["steps"]) for item, _ in trials.values() if item["mode"] == mode})
        mark("preview-script")
        for item, rows, _ in pool.map(trial, [(c, "script", "script") for c in cases]):
            trials[item["case"]] = item, rows

    mark("preview-matching")
    grid = common_grid([item for item, _ in trials.values()])
    ordered, movies = [], []
    for mode in ("valid1", "valid2"):
        ref, samples = trials[mode+"-script"]
        baseline = {r["step"]: r for r in samples}
        ordered.append(ref)
        for label in slides.LABELS:
            for mask in slides.MASKS:
                item, rows = trials[f"{mode}-{label}-{mask}"]
                rms, trace, end = compare(rows, baseline, grid)
                item.update(rms_um=rms, grid_end_s=trace[-1]["t_s"], terminal=end)
                ordered.append(item)
                movies.append(dict(item, trace=trace))

    with (run/"trajectory.csv").open("w", newline="") as stream, (run/"validation.csv").open("w", newline="") as table:
        writer = csv.DictWriter(stream, fieldnames=["case", *paths.HEADER])
        writer.writeheader()
        columns = ["case", "guard_pair", "slide_stop", "samples", *policy.FIELDS]
        scores = csv.writer(table)
        scores.writerow([*columns, "left_rms_um", "right_rms_um"])
        for item in ordered:
            writer.writerows(dict(r, case=item["case"]) for r in trials[item["case"]][1])
            scores.writerow([*(item[k] for k in columns), *item.get("rms_um", ("", ""))])
    mark("preview-video")
    count = preview_video.compose(build, plate, movies)
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, weights=pi05.REVISION, openpi=pi05.OPENPI,
                    split=source["summary"]["protocol"]["split"], references=slides.RECORDINGS[plate],
                    adapters=[source[k]["adapter"] for k in ("parent", "summary")], controller="primed",
                    masks=slides.MASKS, learned_grippers=True, arm_indices=[0, 1, 2], steps=list(grid),
                    fps=30, chunk=16, window=4, first_ratio=16, nodes=96, prompt=policy.PROMPTS["ring"])
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment="preview", protocol=protocol, results=ordered,
        frames=len(ordered), video_frames=count, steps=sum(int(r["steps"]) for r in ordered),
        duration_s=sum(r["elapsed_s"] for r in ordered), timestep_s=6.25e-6, replay_identical=True,
        mujoco_version=starts["valid1"]["scene"]["mujoco_version"], passed=False))


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    title = f'Plate {data["plate"]} arm target preview'
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    tables = []
    for item in data["results"]:
        mask = item["mask"]
        if mask == "script":
            continue
        if mask == "000":
            label = "one update" if item["label"] == "one" else "49 updates"
            tables.append(f'<h2>Start {item["mode"][-1]}, {label}</h2><table><tr><th>Targets</th>'
                          '<th>Left RMS (µm)</th><th>Right RMS (µm)</th><th>End (ms)</th>'
                          '<th>Outcome</th><th>Guard</th></tr>')
        stop = item["guard_pair"] if item["slide_stop"] == "none" else item["slide_stop"]
        cells = [mask, *(f"{d:.3f}" for d in item["rms_um"]), f'{1000*item["elapsed_s"]:.4f}',
                 item["outcome"].replace("_", " "), stop]
        tables.append("<tr>"+"".join(f"<td>{escape(x)}</td>" for x in cells)+"</tr>")
        if mask == "111":
            tables.append("</table>")
    end = 1000*data["results"][1]["grid_end_s"]
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>{title}</title><style>body{{font:16px system-ui;max-width:1140px;margin:3em auto;color:#18384a}}
table{{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}}td,th{{text-align:right;
padding:7px;border-bottom:1px solid #ccc}}tr:nth-child(even){{background:#eef5f7}}
pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style><h1>{title}</h1>
<p>The three digits select the first, second and third arm targets. A 1 uses the model. A 0 uses the
script. Both grippers always follow the model within each table. The separate reference uses the
script for both arms and grippers.</p>{player(run.name, tag)}
<p>RMS distances compare the two fixed jaw midpoints with the reference through {end:g} ms on a
shared 200 µs grid. Prefix means the first command completed. Each trial stops before the second
command or at the first guard. Mixed targets can introduce sharp changes between predictions.</p>
{"".join(tables)}<details><summary>Reference runs, solve timing and checks</summary>
<pre>{escape(json.dumps(data, indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
