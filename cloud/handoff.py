"""Run a two-target arm handoff and its unchanged policy on live observations."""

from concurrent.futures import ThreadPoolExecutor
import copy
import csv
import hashlib
from html import escape
import json
from pathlib import Path

from cloud import adapt, collection, handoff_video, paired, path_reference, paths, pi05, policy, preview, slides, validation
from cloud.scene import make_station
from cloud.station_report import _policy, player

FRAMES = 16
WINDOW = validation.WINDOW
CHUNK_BYTES = 16 * collection.JOINTS.size
MASK = {"control": "111", "handoff": "001", "script": "script"}


def _commands(tape, count):
    """Unpack the executed window of each native reply, excluding preview slots."""
    if not 1 <= count <= FRAMES//WINDOW or len(tape) != CHUNK_BYTES*count:
        raise ValueError("Unexpected applied prediction count")
    return [collection.JOINTS.unpack_from(tape, start + j*collection.JOINTS.size)
            for start in range(0, len(tape), CHUNK_BYTES) for j in range(WINDOW)]


def _chunk_hash(chunk):
    import numpy as np

    return pi05._digest(np.frombuffer(chunk, "<f4").reshape(16, 14))


def _learned(item, client, raw, tape, script, expected, observation):
    calls = client.trace
    first = client.first_chunk.tobytes()
    if (calls[0]["observation"] != observation or adapt.digest(calls[0]) != expected["first_call"]
            or _chunk_hash(first) != calls[0]["targets"]):
        raise ValueError("Changed first prediction")
    preview.check_chunk(MASK[item["variant"]], tape[:CHUNK_BYTES], script, first)
    for i, call in enumerate(calls[1:], 1):
        if _chunk_hash(tape[i*CHUNK_BYTES:(i+1)*CHUNK_BYTES]) != call["targets"]:
            raise ValueError("Changed live replan")
    if item["variant"] == "control":
        prior = expected["result"]
        outcome = prior["outcome"] if prior["frames"] <= FRAMES else "prefix"
        if (item["outcome"] != outcome or adapt.digest(calls) != expected["control_calls"]
                or adapt.digest(raw) != expected["control_states"]
                or outcome != "prefix" and any(item[k] != v for k, v in prior.items())):
            raise ValueError("Changed policy control")
    item.update(calls=calls, replan_count=len(calls)-1, initial_sha256=hashlib.sha256(tape[:CHUNK_BYTES]).hexdigest())


def _match(control, handoff):
    # Equal draws, including after the two simulations start observing different states.
    a, b = control["calls"], handoff["calls"]
    if a[0] != b[0] or any(x["noise"] != y["noise"] for x, y in zip(a, b)):
        raise ValueError("Unpaired predictions")
    if control["initial_sha256"] == handoff["initial_sha256"]:
        raise ValueError("Missing arm intervention")


def _compare(trials):
    movies = []
    for mode in ("valid1", "valid2"):
        script, baseline, reference = trials[mode+"-script"]
        movies.append(script)
        for label in slides.LABELS:
            pair = [trials[f"{mode}-{label}-{v}"] for v in ("control", "handoff")]
            _match(pair[0][0], pair[1][0])
            for item, rows, states in pair:
                trace = paths.compare(item, rows, states, baseline, reference)
                # A command can stop mid-interval. The first unscripted target
                # influences the preceding segment via interpolation.
                by_time = {r["t_s"]: r for r in trace}
                item["transition"] = [dict(by_time[s[1]], frame=i) for i, s in enumerate(states[:4])]
                movies.append(dict(item, trace=trace))
    return movies


def evaluate(build, run, plate, source, execute, mark):
    root = Path("/artifacts")
    mark("handoff-references")
    cases = [case for case, _ in validation.cases(plate)[::2]]
    starts = validation._starts(root, plate, source["pins"])
    scripts = {c["mode"]: path_reference.reference(root, plate, source["pins"], c) for c in cases}
    for mode, (client, _, _) in scripts.items():
        (build/(mode+".bin")).write_bytes(b"".join(collection.JOINTS.pack(*q) for q in client.targets[:16]))
    models = paired.models(root, source["pins"], source["key"], source["summary"], mark,
                           source["parent"], source["prior_key"])
    fixture, scene = build/"ring.xml", build/"station.xml"
    execute(build/"oring_fixture", plate, "96", "0.00000625", fixture)
    make_station(Path("/opt/yam"), scene, fixture, clip=True, flexible=True, capture=True, opposed=True)
    stops = {}

    def rollout(args):
        case, label, variant = args
        mode, seed = case["mode"], case["seed"]
        scripted = variant == "script"
        name = mode+"-script" if scripted else f"{mode}-{label}-{variant}"
        out, frames = build/name/"out", build/name/"frames"
        out.mkdir(parents=True)
        frames.mkdir()
        cmd = [build/"oring_policy", scene, out, frames, plate, "refined", str(WINDOW), str(seed),
               "--handoff", mode, MASK[variant]]
        script = build/(mode+".bin")
        if scripted:
            client, archive, rec = scripts[mode]
            cmd.append(",".join(map(str, stops[mode])))
        else:
            client = copy.copy(models[label])
            if variant == "handoff":
                cmd.append(script)
        times = policy.episode(cmd, client, "refined", seed, WINDOW, lambda _: None)
        result, = csv.reader((out/"result.csv").read_text().splitlines())
        item = policy.check(result, times, "refined", WINDOW)
        tape = (out/"targets.bin").read_bytes()
        raw = list(csv.reader((out/"states.csv").read_text().splitlines()))
        states = [list(map(float, line)) for line in raw]
        validation._check_trace(states, _commands(tape, len(client.trace)), item, client.trace)
        blend = int((out/"blend.txt").read_text())
        item.update(case=name, mode=mode, label=label, variant=variant, seed=seed, frames=len(states),
                    guard_pair=(out/"pair.txt").read_text(), slide_stop=(out/"slide_stop.txt").read_text(),
                    blend_frame=None if blend == 141 else blend, frame_starts_s=[s[1] for s in states],
                    states=states, applied_sha256=hashlib.sha256(tape).hexdigest())
        start = starts[mode]
        if (len(states) > FRAMES or item["success"] or item["deposited"]
                or item["outcome"] == "prefix" and (len(states) != FRAMES or item["steps"] != 165328)
                or (item["slide_stop"] != "none") != (item["outcome"] == "slide_limit")
                or blend != 141 and not 1 <= blend < len(states)
                or json.loads((out/"scene.json").read_bytes()) != start["scene"]
                or states[0][5:19] != start["state"]):
            raise ValueError("Unexpected handoff interval or reset")
        if scripted:
            if (item["outcome"] != "prefix" or raw != archive[:FRAMES] or rec["scene"] != start["scene"]
                    or client.observation != start["observation"] or tape[:CHUNK_BYTES] != script.read_bytes()):
                raise ValueError("Reference differs from the verified deposit")
            item.update(verified_deposit_s=rec["replay"]["elapsed_s"], commands_sha256=rec["commands_sha256"])
        else:
            _learned(item, client, raw, tape, script.read_bytes(), source["refs"][mode+"-"+label], start["observation"])
            item["latency_ms"] = times
        rows = paths._path(out, item)
        item["samples"] = len(rows)
        return item, rows, states

    mark("handoff-pairs")
    plan = [(c, label, v) for c in cases for label in slides.LABELS for v in ("control", "handoff")]
    with ThreadPoolExecutor(max_workers=8) as pool:
        trials = {t[0]["case"]: t for t in pool.map(rollout, plan)}
        for mode in starts:
            stops[mode] = sorted({int(r["steps"]) for r, _, _ in trials.values() if r["mode"] == mode})
        mark("handoff-script")
        for t in pool.map(rollout, [(c, "script", "script") for c in cases]):
            trials[t[0]["case"]] = t

    mark("handoff-match")
    movies = _compare(trials)
    with (run/"trajectory.csv").open("w", newline="") as stream, (run/"validation.csv").open("w", newline="") as table:
        trajectory = csv.DictWriter(stream, fieldnames=["case", *paths.HEADER])
        trajectory.writeheader()
        columns = ["case", "seed", "variant", "guard_pair", "slide_stop", "replan_count", "samples", *policy.FIELDS]
        scores = csv.DictWriter(table, fieldnames=columns, extrasaction="ignore")
        scores.writeheader()
        for item, rows, _ in trials.values():
            trajectory.writerows(dict(r, case=item["case"]) for r in rows)
            scores.writerow(item)
    mark("handoff-video")
    count = handoff_video.compose(build, plate, movies)
    results = [t[0] for t in trials.values()]
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, weights=pi05.REVISION, openpi=pi05.OPENPI,
                    split=source["summary"]["protocol"]["split"], references=slides.RECORDINGS[plate],
                    adapters=[source[k]["adapter"] for k in ("parent", "summary")], controller="primed",
                    horizon=FRAMES, scripted_arm_indices=[0, 1], learned_grippers=True,
                    fps=30, chunk=16, window=WINDOW, first_ratio=16, nodes=96, prompt=policy.PROMPTS["ring"])
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment="armhandoff", protocol=protocol, results=results,
        frames=sum(r["frames"] for r in results), video_frames=count, steps=sum(int(r["steps"]) for r in results),
        duration_s=sum(r["elapsed_s"] for r in results), timestep_s=6.25e-6, replay_identical=True,
        mujoco_version=starts["valid1"]["scene"]["mujoco_version"], passed=False))


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    title = f'Plate {data["plate"]} arm handoff'
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    tables = []
    for r in data["results"]:
        if r["variant"] == "script":
            continue
        name = "1 update" if r["label"] == "one" else "49 updates"
        stop = "16 commands complete" if r["outcome"] == "prefix" else r["outcome"].replace("_", " ")
        for k in ("slide_stop", "guard_pair"):
            if r[k] != "none":
                stop += " · "+r[k]
        tables.append(f'<h2>Start {r["mode"][-1]} · {name} · {r["variant"]}</h2>'
                      f'<p>{escape(stop)} at {1000*r["elapsed_s"]:.4f} ms · {r["replan_count"]} of 3 replans</p>')
        tables.append("<table><tr><th>Frame</th><th>Time (ms)</th><th>Left (µm)</th><th>Right (µm)</th>"
                      "<th>Left margin (µm)</th><th>Right margin (µm)</th></tr>")
        for p in [*r["transition"], *r["replans"][1:], r["terminal"]]:
            cells = "".join(f"<td>{p[s+'_'+k]:,.3f}</td>" for k in ("d_um", "margin_um") for s in paths.SIDES)
            tables.append(f'<tr><td>{p.get("frame","Last solve")}</td><td>{1000*p["t_s"]:.4f}</td>{cells}</tr>')
        tables.append("</table>")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>{title}</title><style>body{{font:16px system-ui;max-width:1140px;margin:3em auto;color:#18384a}}
table{{border-collapse:collapse;width:100%}}td,th{{text-align:right;padding:7px;border-bottom:1px solid #ccc}}
pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style><h1>{title}</h1>
<p>The handoff uses scripted arm targets at frames 0 and 1 and model predictions from frame 2.
The control uses the model throughout. Both receive live observations at frames 0, 4, 8 and 12
if still running. Both grippers always follow the model. The script runs separately.</p>{player(run.name, tag)}
<p>Each row measures the fixed tool midpoints against the same scripted solve. Margins are cumulative
swept bounds. Times refer to solve starts. The stop time includes the final solve. A complete run covers
the first 16 commands of the approach.</p>
{"".join(tables)}<details><summary>States, reference checks and timings</summary>
<pre>{escape(json.dumps(data, indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
