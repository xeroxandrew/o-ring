"""Recover two validated command streams and check native pre-replan interventions."""

from concurrent.futures import ThreadPoolExecutor
import copy
import csv
from html import escape
import io
import json
import math
from pathlib import Path
import subprocess

from cloud import adapt, collection, paired, pi05, policy, slide_video, validation
from cloud.scene import make_station
from cloud.station_report import _policy, player

RECORDINGS = {"A": ("hook-a-588925cda77b", "hook-a-8483d8aadc53"),
              "B": ("hook-b-eb4cd4929ef3", "hook-b-fd3eb9dc6173")}
LABELS = ("one", "continued")
MASKS = tuple(f"{i:03b}" for i in range(8))
SLIDES = slide_video.SLIDES
HEADER = ("step time_s left_ref right_ref left_tip_n left_heel_n right_tip_n right_heel_n".split()
          + [name+"_"+unit for name in SLIDES for unit in ("m", "m_s", "n")])


def source(plate, continued, prior, lookup, volume, *, frames=None):
    """Pin the original calls and exact C++ histories before reserving a worker."""
    from cloud.artifacts import read_remote

    if (continued["parent"] != prior["summary"] or continued["pins"] != prior["pins"]
            or continued["controller"] != "primed" or continued["key"] == prior["key"]):
        raise ValueError("Mismatched adapter history")
    if frames is not None and (type(frames) is not int or not 1 <= frames <= 141):
        raise ValueError("Invalid control horizon")
    refs = {}
    for label, key, experiment, model in zip(LABELS, RECORDINGS[plate], ("paired", "approachcheck"),
                                             (prior, continued), strict=True):
        owner = lookup(key)

        def read(name):
            inventory, blob = read_remote(volume, owner["artifact_id"], name)
            if inventory != owner:
                raise ValueError("Changed validation recording")
            return blob.decode()

        report = json.loads(read("summary.json"))
        p = report["protocol"]
        if (report["experiment"] != experiment or report["plate"] != plate or not report["replay_identical"]
                or p["adapter"] != model["summary"]["adapter"] or p["controller"] != "primed"
                or p["split"] != adapt.digest(model["pins"]) or p["weights"] != pi05.REVISION
                or p["compiler_flag"] != pi05.FIXED_KERNELS or p["openpi"] != pi05.OPENPI
                or p["window"] != 4 or p["chunk"] != 16 or p["prompt"] != policy.PROMPTS["ring"]):
            raise ValueError("Unexpected reference protocol")
        data = list(csv.reader(io.StringIO(read("trajectory.csv"))))[1:]
        for i, (result, (case, role)) in enumerate(zip(report["results"], validation.cases(plate), strict=True)):
            if (result["label"], result["mode"], result["seed"]) != (role, case["mode"], case["seed"]):
                raise ValueError("Unexpected reference placement")
            if role == "adapted":
                rows = [r[1:] for r in data if r[0] == str(i)]
                calls = result["calls"]
                if (not rows or len(rows) != result["frames"] or not result["original_observation"]
                        or len(calls) != math.ceil(len(rows)/p["window"])):
                    raise ValueError("Incomplete reference history")
                ref = dict(
                    first_call=adapt.digest(calls[0]), first_state=adapt.digest(rows[0]),
                    calls=adapt.digest(calls), states=adapt.digest(rows),
                    result={k: result[k] for k in (*policy.FIELDS, "guard_pair")})
                if frames is not None:
                    # A guard partway through a window still consumed its prediction.
                    prefix = rows[:frames]
                    ref.update(control_calls=adapt.digest(calls[:math.ceil(len(prefix)/p["window"])]),
                               control_states=adapt.digest(prefix))
                refs[case["mode"]+"-"+label] = ref
    return dict(continued, prior_key=prior["key"], refs=refs)


def _trace(folder, item):
    with (folder/"slides.csv").open() as file:
        reader = csv.reader(file)
        if next(reader) != HEADER:
            raise ValueError("Unexpected slide channels")
        raw = list(reader)
    values = [dict(zip(HEADER, map(float, row), strict=True)) for row in raw]
    end = item["elapsed_s"]
    if (len(values) < 2 or [r["step"] for r in values[:2]] != [0, 1] or values[0]["time_s"] != 0
            or values[-1]["step"] != item["steps"] or values[-1]["time_s"] != end
            or not all(math.isfinite(v) for r in values for v in r.values())
            or any(a["step"] >= b["step"] or not 0 < b["time_s"]-a["time_s"] <= .001000001
                   for a, b in zip(values, values[1:]))):
        raise ValueError("Incomplete or invalid slide trace")
    stops, extrema = [], {}
    with (folder/"extrema.csv").open() as file:
        for name, row in zip(SLIDES, csv.DictReader(file), strict=True):
            limit = row.pop("limit")
            if row.pop("slide") != name or limit not in ("none", "lower", "upper"):
                raise ValueError("Unexpected slide identity")
            axis = {k: float(v) for k, v in row.items()}
            samples = [r[name+"_m"] for r in values]
            if (not all(map(math.isfinite, axis.values())) or axis["min_m"] > min(samples)
                    or axis["max_m"] < max(samples) or not 0 <= axis["min_s"] <= end
                    or not 0 <= axis["max_s"] <= end or axis["lower_m"] >= axis["upper_m"]):
                raise ValueError("Invalid slide extrema")
            if limit != "none":
                if not (samples[-1] <= axis["lower_m"] if limit == "lower" else samples[-1] >= axis["upper_m"]):
                    raise ValueError("Slide did not reach the reported bound")
                stops.append(name+" "+limit)
            extrema[name] = dict(axis, limit=limit, terminal_m=samples[-1])
    if len(stops) != int(item["outcome"] == "slide_limit"):
        raise ValueError("Missing or ambiguous slide guard")
    item.update(extrema=extrema, samples=len(raw), slide_stop=stops[0] if stops else "none")
    return raw, [dict(t_s=r["time_s"], **{n+"_um": r[n+"_m"]*1e6 for n in SLIDES}) for r in values]


def _check_targets(mask, states, chunks):
    if mask not in MASKS or not 1 <= len(states) <= 4:
        raise ValueError("Unexpected intervention")
    for i, row in enumerate(states):
        for j, target in enumerate(row[19:33]):
            source = mask[1 if j == 6 else 2 if j == 13 else 0]
            if target != chunks[int(source)][i][j]:
                raise ValueError("Incorrect native target source")


def evaluate(build, run, plate, source, execute, mark):
    root = Path("/artifacts")
    mark("slide-starts")
    starts = validation._starts(root, plate, source["pins"])
    models = paired.models(root, source["pins"], source["key"], source["summary"], mark,
                           source["parent"], source["prior_key"])
    mark("slide-scene")
    fixture, scene = build/"ring.xml", build/"station.xml"
    execute(build/"oring_fixture", plate, "96", "0.00000625", fixture)
    make_station(Path("/opt/yam"), scene, fixture, clip=True, flexible=True, capture=True, opposed=True)
    cases = [case for case, _ in validation.cases(plate)[::2]]
    chunks, controls = {}, {}

    def trial(pair):
        case, label = pair
        mode, seed = case["mode"], case["seed"]
        name = mode+"-"+label
        out, frames = build/name/"out", build/name/"frames"
        out.mkdir(parents=True)
        frames.mkdir()
        cmd = [build/"oring_policy", scene, out, frames, plate, "refined", "4", str(seed)]
        live = label in LABELS
        if live:
            client = copy.copy(models[label])
            times = policy.episode([*cmd, "--slides-live", mode, "adapted"], client, "refined", seed, 4,
                                   lambda _: None)
        else:
            # The simulator reads both complete predictions. Only C++ selects channels.
            pair_chunks = [chunks[mode, key] for key in LABELS]
            subprocess.run([*cmd, "--slides", mode, label], input=b"".join(x.tobytes() for x in pair_chunks),
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, check=True)
        row, = csv.reader((out/"result.csv").read_text().splitlines())
        item = policy.check(row, times if live else [None], "refined", 4)
        item.update(case=name, mode=mode, seed=seed, frames=int(item["frames"]),
                    guard_pair=(out/"pair.txt").read_text())
        raw = list(csv.reader((out/"states.csv").read_text().splitlines()))
        states = [list(map(float, line)) for line in raw]
        ref = starts[mode]
        if (json.loads((out/"scene.json").read_bytes()) != ref["scene"] or states[0][5:19] != ref["state"]
                or len(raw) != item["frames"] or item["outcome"].startswith("invalid_")
                or any(len(s) != 61 or not all(map(math.isfinite, s)) for s in states)
                or states[-1][2] != item["elapsed_s"]):
            raise ValueError("Invalid simulation or changed validation reset")
        samples, trace = _trace(out, item)
        item.update(frame_starts_s=[s[1] for s in states], clip_targets=[[s[25], s[32]] for s in states])
        if live:
            validation._check_trace(states, client.commands, item, client.trace)
            expected = source["refs"][name]
            if (client.trace[0]["observation"] != ref["observation"]
                    or pi05._digest(client.first_chunk) != client.trace[0]["targets"]
                    or adapt.digest(client.trace) != expected["calls"] or adapt.digest(raw) != expected["states"]
                    or any(item[k] != v for k, v in expected["result"].items())):
                raise ValueError("Recovered policy differs from validation")
            item.update(first=client.trace[0], latency_ms=times)
            return item, samples, (client.first_chunk, raw)
        _check_targets(label, states, pair_chunks)
        if item["success"] or item["deposited"] or item["outcome"] == "prefix" and len(raw) != 4:
            raise ValueError("Unexpected pre-replan result")
        if label in ("000", "111"):
            original, positions, rows = controls[mode, LABELS[int(label[0])]]
            outcome = original["outcome"] if original["frames"] <= 4 else "prefix"
            if (raw != rows[:4] or samples != positions[:len(samples)] or item["outcome"] != outcome
                    or outcome != "prefix" and (item["guard_pair"], item["slide_stop"]) !=
                    (original["guard_pair"], original["slide_stop"])):
                raise ValueError("Unmodified command replay diverged")
        item.update(mask=label)
        return item, samples, trace

    mark("slide-recovery")
    with ThreadPoolExecutor(max_workers=4) as pool:
        originals = list(pool.map(trial, [(c, key) for c in cases for key in LABELS]))
    for item, samples, (chunk, states) in originals:
        key = item["mode"], item["case"].split("-")[1]
        chunks[key] = chunk
        controls[key] = item, samples, states
    for mode in starts:
        a, b = [controls[mode, key][0]["first"] for key in LABELS]
        if any(a[k] != b[k] for k in ("inputs", "observation", "noise")):
            raise ValueError("Unmatched initial inputs")
    mark("slide-swaps")
    with ThreadPoolExecutor(max_workers=8) as pool:
        swaps = list(pool.map(trial, [(c, mask) for c in cases for mask in MASKS]))

    mark("slide-traces")
    results = []
    with (run/"trajectory.csv").open("w", newline="") as stream, (run/"validation.csv").open("w", newline="") as table:
        csv_trace, scores = csv.writer(stream), csv.writer(table)
        csv_trace.writerow(["case", *HEADER])
        columns = ["case", "seed", "guard_pair", "slide_stop", "samples", *policy.FIELDS]
        scores.writerow(columns)
        for item, samples, _ in originals+swaps:
            results.append(item)
            csv_trace.writerows([item["case"], *r] for r in samples)
            scores.writerow([item[k] for k in columns])
    mark("slide-video")
    count = slide_video.compose(build, plate, [dict(r, trace=t) for r, _, t in swaps])
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, weights=pi05.REVISION, openpi=pi05.OPENPI,
                    split=source["summary"]["protocol"]["split"], references=RECORDINGS[plate],
                    adapters=[source[k]["adapter"] for k in ("parent", "summary")],
                    masks=MASKS, order=["arms", "left", "right"], updates=[1, 49], controller="primed",
                    chunk=16, window=4, fps=30, first_ratio=16, nodes=96, prompt=policy.PROMPTS["ring"])
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment="slides", protocol=protocol, results=results,
        frames=sum(r["frames"] for r in results), video_frames=count, steps=sum(int(r["steps"]) for r in results),
        duration_s=sum(r["elapsed_s"] for r in results), timestep_s=6.25e-6, replay_identical=True,
        mujoco_version=starts["valid1"]["scene"]["mujoco_version"], passed=False))


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    title = f'Plate {data["plate"]} clip slides'
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    rows = []
    for r in data["results"]:
        ranges = [f'{a["min_m"]*1e6:.2f} to {a["max_m"]*1e6:.2f}' for a in (r["extrema"][k] for k in SLIDES)]
        stop = r["slide_stop"] if r["slide_stop"] != "none" else r["guard_pair"]
        cells = [r["case"], r["outcome"], stop, f'{1000*r["elapsed_s"]:.4f}', *ranges]
        rows.append("<tr>"+"".join(f"<td>{escape(s)}</td>" for s in cells)+"</tr>")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>{title}</title><style>body{{font:16px system-ui;max-width:1240px;margin:3em auto;color:#18384a}}
table{{border-collapse:collapse}}td,th{{padding:7px;border-bottom:1px solid #ccc}}
pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style><h1>{title}</h1>
<p>The first four rows reproduce the original live policies. Each three-digit code picks the arm,
left clip and right clip commands in that order. Zero selects one update and one selects 49.
A prefix ends before replanning. Earlier guards stop the run. Playback slows near early stops.</p>
{player(run.name, tag)}
<p>Slide ranges in µm include every solve through the stop. The private trajectory records applied
opening references, pad loads, positions, velocities and motor forces. Reset has zero force samples.</p>
<table><tr><th>Case</th><th>Outcome</th><th>Guard</th><th>Time (ms)</th>
<th>Left outer</th><th>Left inner</th><th>Right outer</th><th>Right inner</th></tr>
{"".join(rows)}</table><details><summary>Extrema, commands and replay checks</summary>
<pre>{escape(json.dumps(data, indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
