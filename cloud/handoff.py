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


def _commands(tape, count, *, frames=FRAMES):
    """Unpack the executed window of each native reply, excluding preview slots."""
    if frames not in (FRAMES, 28) or not 1 <= count <= frames//WINDOW or len(tape) != CHUNK_BYTES*count:
        raise ValueError("Unexpected applied prediction count")
    return [collection.JOINTS.unpack_from(tape, start + j*collection.JOINTS.size)
            for start in range(0, len(tape), CHUNK_BYTES) for j in range(WINDOW)]


def _chunk_hash(chunk):
    import numpy as np

    return pi05._digest(np.frombuffer(chunk, "<f4").reshape(16, 14))


def _learned(item, client, raw, tape, script, expected, observation, retry=None):
    calls = client.trace
    first = client.first_chunk.tobytes()
    if (calls[0]["observation"] != observation or adapt.digest(calls[0]) != expected["first_call"]
            or _chunk_hash(first) != calls[0]["targets"]):
        raise ValueError("Changed first prediction")
    preview.check_chunk(MASK[item["variant"]], tape[:CHUNK_BYTES], script, first)
    for i, call in enumerate(calls[1:], 1):
        if _chunk_hash(tape[i*CHUNK_BYTES:(i+1)*CHUNK_BYTES]) != call["targets"]:
            raise ValueError("Changed live replan")
    initial = hashlib.sha256(tape[:CHUNK_BYTES]).hexdigest()
    if retry is not None:
        # Only the first integration interval has the original timestep.
        if (initial != retry["prefixes"][item["case"].removeprefix(item["plate"]+"-")]
                or item["variant"] == "control" and adapt.digest(raw[0]) != expected["first_state"]):
            raise ValueError("Changed retry prefix")
    elif item["variant"] == "control":
        prior = expected["result"]
        outcome = prior["outcome"] if prior["frames"] <= FRAMES else "prefix"
        if (item["outcome"] != outcome or adapt.digest(calls) != expected["control_calls"]
                or adapt.digest(raw) != expected["control_states"]
                or outcome != "prefix" and any(item[k] != v for k, v in prior.items())):
            raise ValueError("Changed policy control")
    item.update(calls=calls, replan_count=len(calls)-1, initial_sha256=initial)


def _match(control, handoff):
    # Equal draws, including after the two simulations start observing different states.
    a, b = control["calls"], handoff["calls"]
    if a[0] != b[0] or any(x["noise"] != y["noise"] for x, y in zip(a, b)):
        raise ValueError("Unpaired predictions")
    if control["initial_sha256"] == handoff["initial_sha256"]:
        raise ValueError("Missing arm intervention")


def _compare(trials, groups):
    movies = []
    for key, (_, _, labels) in groups.items():
        script, baseline, reference = trials[key+"-script"]
        movies.append(script)
        for label in labels:
            pair = [trials[f"{key}-{label}-{v}"] for v in ("control", "handoff")]
            _match(pair[0][0], pair[1][0])
            for item, rows, states in pair:
                trace = paths.compare(item, rows, states, baseline, reference)
                # A command can stop mid-interval. The first unscripted target
                # influences the preceding segment via interpolation.
                by_time = {r["t_s"]: r for r in trace}
                item["transition"] = [dict(by_time[s[1]], frame=i) for i, s in enumerate(states[:4])]
                movies.append(dict(item, trace=trace))
    return movies


def _groups(plate, retry):
    """Keep each overlapping trial with the same model control and its own script."""
    if plate not in ("A", "B", "AB") or (plate == "AB") != (retry is not None):
        raise ValueError("Unexpected handoff plates")
    groups = {}
    for p in plate:
        for case, _ in validation.cases(p)[::2]:
            mode = case["mode"]
            labels = [label for label in slides.LABELS
                      if retry is None or [mode, label] in retry[p]["cases"]]
            if labels:
                groups[f"{p}-{mode}" if retry else mode] = (p, case, labels)
    if retry is not None:
        n = sum(len(retry[p]["cases"]) for p in plate)
        if not 1 <= n <= 4 or sum(len(labels) for _, _, labels in groups.values()) != n:
            raise ValueError("Invalid retry placements")
    return groups


def evaluate(build, run, plate, source, execute, mark):
    root = Path("/artifacts")
    retry = source.get("retry")
    factor = 4 if retry is not None else 1
    mark("handoff-references")
    groups = _groups(plate, retry)
    starts = {p: validation._starts(root, p, source["pins"]) for p in plate}
    scripts = {k: path_reference.reference(root, p, source["pins"], c) for k, (p, c, _) in groups.items()}
    for key, (client, _, _) in scripts.items():
        (build/(key+".bin")).write_bytes(b"".join(collection.JOINTS.pack(*q) for q in client.targets[:16]))
    models = paired.models(root, source["pins"], source["key"], source["summary"], mark,
                           source["parent"], source["prior_key"])
    scenes = {}
    for p in plate:
        fixture, scenes[p] = build/f"ring-{p}.xml", build/f"station-{p}.xml"
        execute(build/"oring_fixture", p, "96", "0.00000625", fixture)
        make_station(Path("/opt/yam"), scenes[p], fixture, clip=True, flexible=True, capture=True, opposed=True)
    stops = {}

    def rollout(args):
        key, label, variant = args
        p, case, _ = groups[key]
        mode, seed = case["mode"], case["seed"]
        scripted = variant == "script"
        name = key+"-script" if scripted else f"{key}-{label}-{variant}"
        out, frames = build/name/"out", build/name/"frames"
        out.mkdir(parents=True)
        frames.mkdir()
        cmd = [build/"oring_policy", scenes[p], out, frames, p, "refined", str(WINDOW), str(seed),
               "--handoff-fine" if retry is not None else "--handoff", mode, MASK[variant]]
        script = build/(key+".bin")
        if scripted:
            client, archive, rec = scripts[key]
            client.refine_after_first = retry is not None
            cmd.append(",".join(map(str, stops[key])))
        else:
            client = copy.copy(models[label])
            if variant == "handoff":
                cmd.append(script)
        times = policy.episode(cmd, client, "refined", seed, WINDOW, lambda _: None)
        result, = csv.reader((out/"result.csv").read_text().splitlines())
        item = policy.check(result, times, "refined", WINDOW, after_first=factor)
        tape = (out/"targets.bin").read_bytes()
        raw = list(csv.reader((out/"states.csv").read_text().splitlines()))
        states = [list(map(float, line)) for line in raw]
        commands = _commands(tape, len(client.trace))
        validation._check_trace(states, commands, item, client.trace, after_first=factor)
        blend = int((out/"blend.txt").read_text())
        item.update(case=name, plate=p, mode=mode, label=label, variant=variant, seed=seed, frames=len(states),
                    guard_pair=(out/"pair.txt").read_text(), slide_stop=(out/"slide_stop.txt").read_text(),
                    blend_frame=None if blend == 141 else blend, frame_starts_s=[s[1] for s in states],
                    states=states, applied_sha256=hashlib.sha256(tape).hexdigest())
        start = starts[p][mode]
        if (len(states) > FRAMES or item["success"] or item["deposited"]
                or item["outcome"] == "prefix" and (len(states) != FRAMES or item["steps"] != 85328+80000*factor)
                or (item["slide_stop"] != "none") != (item["outcome"] == "slide_limit")
                or blend != 141 and not 1 <= blend < len(states)
                or json.loads((out/"scene.json").read_bytes()) != start["scene"]
                or states[0][5:19] != start["state"]):
            raise ValueError("Unexpected handoff interval or reset")
        if scripted:
            if (item["outcome"] != "prefix" or raw[0] != archive[0] or rec["scene"] != start["scene"]
                    or retry is None and raw != archive[:FRAMES] or list(map(list, commands)) != client.targets[:FRAMES]
                    or client.observation != start["observation"] or tape[:CHUNK_BYTES] != script.read_bytes()):
                raise ValueError("Reference differs from the verified deposit")
            item.update(verified_deposit_s=rec["replay"]["elapsed_s"], commands_sha256=rec["commands_sha256"])
        else:
            origin = retry[p] if retry else source
            _learned(item, client, raw, tape, script.read_bytes(), origin["refs"][mode+"-"+label],
                     start["observation"], retry[p] if retry else None)
            item["latency_ms"] = times
        rows = paths._path(out, item)
        item["samples"] = len(rows)
        return item, rows, states

    mark("handoff-pairs")
    plan = [(k, label, v) for k, (_, _, labels) in groups.items() for label in labels for v in ("control", "handoff")]
    with ThreadPoolExecutor(max_workers=8) as pool:
        trials = {t[0]["case"]: t for t in pool.map(rollout, plan)}
        for key, (p, case, _) in groups.items():
            stops[key] = sorted({int(r["steps"]) for r, _, _ in trials.values()
                                 if r["plate"] == p and r["mode"] == case["mode"]})
        mark("handoff-script")
        for t in pool.map(rollout, [(k, "script", "script") for k in groups]):
            trials[t[0]["case"]] = t

    mark("handoff-match")
    movies = _compare(trials, groups)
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
    count = handoff_video.compose(build, plate, movies, after_first=factor)
    results = [t[0] for t in trials.values()]
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, weights=pi05.REVISION, openpi=pi05.OPENPI,
                    split=source["summary"]["protocol"]["split"],
                    references=[r for p in plate for r in slides.RECORDINGS[p]],
                    adapters=[source[k]["adapter"] for k in ("parent", "summary")], controller="primed",
                    horizon=FRAMES, scripted_arm_indices=[0, 1], learned_grippers=True,
                    fps=30, chunk=16, window=WINDOW, first_ratio=16, nodes=96, prompt=policy.PROMPTS["ring"])
    if retry is not None:
        protocol.update(first_ratio=4, after_first=factor, retry_of=[retry[p]["recording"] for p in plate])
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment="armhandoff", protocol=protocol, results=results,
        frames=sum(r["frames"] for r in results), video_frames=count, steps=sum(int(r["steps"]) for r in results),
        duration_s=sum(r["elapsed_s"] for r in results), timestep_s=6.25e-6/factor, replay_identical=True,
        mujoco_version=starts[plate[0]]["valid1"]["scene"]["mujoco_version"], passed=False))


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    title = f'Plate {data["plate"]} arm handoff'
    if data.get("protocol", {}).get("retry_of"):
        title += " · 1.5625 µs after the first interval"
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
        tables.append(f'<h2>{r.get("plate", data["plate"])}{r["mode"][-1]} · {name} · {r["variant"]}</h2>'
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
