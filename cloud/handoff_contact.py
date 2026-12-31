"""Pin the three handoff failures and compare contact through the first replan."""

from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
from html import escape
import json
import math
from pathlib import Path
import subprocess

from cloud import adapt, collection, handoff_contact_video, pi05, policy, preview, validation
from cloud.scene import make_station
from cloud.station_report import _policy, player


# The original and fourfold grids were both filmed before this check.
RETRY = "hook-ab-c86b31df1a35"
ORIGINAL = ("hook-a-6be77e412da8", "hook-b-ec04c026202a")
CASES = (("A", "valid1", "continued"), ("A", "valid2", "continued"), ("B", "valid1", "one"))
SOURCES = ((96, 1, "aligned"), (96, 4, "aligned"))
GRIDS = {
    "time": [(96, f, "aligned") for f in (2, 8, 16)],
    "middle": [(144, f, "aligned") for f in (4, 8, 16)],
    "dense": [(192, f, "aligned") for f in (4, 8, 16)],
    "phase": [(n, 16, "half") for n in (96, 144, 192)],
}
BASE = 6.25e-6
FIRST = 85328
HEADER = ("step t_s depth_m pair normal_n tool_m tool_pair tool_n floor_m floor_n "
          "left_tip_n left_heel_n right_tip_n right_heel_n left_margin_m right_margin_m").split()
EVENTS = ("first_tool", "first_floor", "peak_depth", "peak_pad", "peak_tool", "peak_floor",
          "peak_tool_depth", "peak_floor_depth", "last")


def _key(plate, mode, label):
    return f"{plate}-{mode}-{label}-handoff"


def _report(recording, lookup, volume):
    from cloud.artifacts import read_remote

    owner = lookup(recording)
    verified, raw = read_remote(volume, owner["artifact_id"], "summary.json")
    data = json.loads(raw)
    if (verified != owner or data["replay_identical"] is not True or data["tool"] != "hook"
            or data["protocol"]["controller"] != "primed" or data["protocol"]["compiler_flag"] != pi05.FIXED_KERNELS):
        raise ValueError("Unverified contact source")
    return data


def seed_source(replay, lookup, volume):
    """Read hashes and reference outcomes only. The model gets the reset observation."""
    retry = replay["retry"]
    cases = [(p, mode, label) for p in "AB" for mode, label in retry[p]["cases"]]
    if tuple(cases) != CASES or tuple(retry[p]["recording"] for p in "AB") != ORIGINAL:
        raise ValueError("Unexpected overlap trials")
    fine = _report(RETRY, lookup, volume)
    if (fine["experiment"] != "armhandoff" or fine["plate"] != "AB" or fine["timestep_s"] != BASE/4
            or fine["protocol"]["retry_of"] != list(ORIGINAL) or fine["protocol"]["after_first"] != 4):
        raise ValueError("Changed finer reference")
    original = {p: _report(retry[p]["recording"], lookup, volume) for p in "AB"}
    refs = {}
    for plate, mode, label in CASES:
        key = _key(plate, mode, label)
        short = key[2:]
        checks = {}
        for factor, data, name in ((1, original[plate], short), (4, fine, key)):
            r, = [r for r in data["results"] if r["case"] == name]
            if (r["initial_sha256"] != retry[plate]["prefixes"][short] or r["dt_s"] != BASE/factor
                    or adapt.digest(r["calls"][0]) != retry[plate]["refs"][mode+"-"+label]["first_call"]
                    or factor == 1 and r["outcome"] != "invalid_overlap"):
                raise ValueError("Changed handoff inputs")
            check = dict(states=adapt.digest(r["states"][:4]), initial=r["states"][0][5:19])
            if r["frames"] <= 4:
                check.update({k: r[k] for k in ("steps", "elapsed_s", "outcome", "guard_pair",
                                                "slide_stop", "peak_n", "overlap_m", "gap_m")})
            else:
                check["outcome"] = "prefix"
            checks[str(factor)] = check
        refs[key] = checks
    return dict(replay, checks=refs)


def _digest(tape):
    return hashlib.sha256(tape).hexdigest()


def sweep_source(recording, lookup, volume):
    """Retrieve only the three verified applied predictions for offline C++ replay."""
    source = _report(recording, lookup, volume)
    if (source["experiment"] != "handoffseed" or source["plate"] != "AB"
            or source["protocol"]["references"] != [*ORIGINAL, RETRY] or len(source["results"]) != 6):
        raise ValueError("Expected contact seed recording")
    # Pin the bytes independently against the earlier combined retry.
    baseline = _report(RETRY, lookup, volume)
    inputs, initial = {}, {}
    for case in CASES:
        key = _key(*case)
        prior, = [r for r in baseline["results"] if r["case"] == key]
        tape = bytes.fromhex(source["predictions"][key])
        if (len(tape) != 16*collection.JOINTS.size or _digest(tape) != prior["initial_sha256"]
                or not all(math.isfinite(v) for q in collection.JOINTS.iter_unpack(tape) for v in q)):
            raise ValueError("Unexpected saved prediction")
        inputs[key] = tape
        initial[key] = prior["states"][0][5:19]
    return dict(controller="primed", recording=recording, inputs=inputs, initial=initial)


def _recover(root, source, mark):
    import numpy as np
    from cloud import paired, path_reference

    models = paired.models(root, source["pins"], source["key"], source["summary"], mark,
                           source["parent"], source["prior_key"])
    starts = {p: validation._starts(root, p, source["pins"], include_images=True) for p in "AB"}
    inputs = {}
    for p, mode, label in CASES:
        case, = [c for c, _ in validation.cases(p)[::2] if c["mode"] == mode]
        script, _, _ = path_reference.reference(root, p, source["pins"], case)
        model = models[label]
        model.reset(case["seed"])
        start = starts[p][mode]
        prediction = model.infer(start["images"], np.asarray(start["state"], dtype="<f4"), policy.PROMPTS["ring"])
        call, = model.trace
        if (call["observation"] != start["observation"]
                or adapt.digest(call) != source["retry"][p]["refs"][mode+"-"+label]["first_call"]):
            raise ValueError("Different input, noise or prediction")
        # The native selector takes script then model. Neither is sent to the next call.
        inputs[_key(p, mode, label)] = (b"".join(collection.JOINTS.pack(*q) for q in script.targets[:16])
                                        + prediction.tobytes())
    return inputs


def _regular_steps(factor, last):
    # The solver samples at the beginning of a step. Camera ticks round to
    # the original grid. Restart the 25 us cadence at each camera tick.
    bounds = [0, FIRST, *(FIRST+k*factor for k in (5334, 10667, 16000))]
    for i, (a, b) in enumerate(zip(bounds, bounds[1:])):
        yield from range(a+1, min(last, b)+1, 4*factor if i else 64)


def _trace(out, item):
    factor, last = item["factor"], int(item["steps"])
    with (out/"events.csv").open() as stream:
        events = {r["event"]: int(r["step"]) for r in csv.DictReader(stream)}
    if tuple(events) != EVENTS or events["last"] != last:
        raise ValueError("Missing stop or contact event")
    by_step = {}
    with (out/"contacts.csv").open() as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != HEADER:
            raise ValueError("Unexpected contact columns")
        for r in reader:
            step = int(r["step"])
            row = dict(r, step=step)
            for k in HEADER[1:]:
                if k not in ("pair", "tool_pair"):
                    row[k] = float(r[k])
                    if not math.isfinite(row[k]):
                        raise ValueError("Nonfinite contact")
            n = step-1
            t = BASE*(min(n, FIRST)/16 + max(0, n-FIRST)/factor)
            if not 1 <= step <= last or step in by_step or abs(row["t_s"]-t) > 1e-12:
                raise ValueError("Mismatched contact solve")
            by_step[step] = row
    required = set(_regular_steps(factor, last)) | (set(events.values()) - {0})
    if not required <= by_step.keys() or list(by_step) != sorted(by_step):
        raise ValueError("Missing or unordered contact samples")
    rows = list(by_step.values())
    first = next((r["step"] for r in rows if r["tool_pair"] != "none"), 0)
    if (first != events["first_tool"] or max(r["depth_m"] for r in rows) != item["overlap_m"]
            or max(max(r[k] for k in HEADER[10:14]) for r in rows) != item["peak_n"]
            or item["outcome"] == "invalid_overlap" and (rows[-1]["pair"] != item["guard_pair"]
                                                        or rows[-1]["depth_m"] < 5e-6)):
        raise ValueError("Contact events disagree with native guards")
    item.update(events=events, samples=len(rows), measurements={k: by_step.get(v) for k, v in events.items()})
    return rows


def compare(items):
    """Compare simultaneous solves after first tool contact, up to the earliest stop."""
    if (len(items) < 2 or len({r["source"] for r in items}) != 1
            or len({r["initial_sha256"] for r in items}) != 1):
        raise ValueError("Expected the same handoff")
    contacts = [r["measurements"]["first_tool"]["t_s"] for r in items if r["events"]["first_tool"]]
    if not contacts:
        return []
    start = min(contacts)
    traces = []
    for r in items:
        regular = set(_regular_steps(r["factor"], int(r["steps"])))
        rows = [s for s in r["trace"] if s["step"] in regular and s["t_s"] >= start]
        traces.append(rows)
    n = min(map(len, traces))
    if not n:
        return []
    reference = traces[-1][:n]
    comparisons = []
    for item, rows in zip(items[:-1], traces[:-1]):
        pairs = list(zip(rows[:n], reference, strict=True))
        if any(abs(a["t_s"]-b["t_s"]) > 1e-12 for a, b in pairs):
            raise ValueError("Misaligned contact samples")
        def rms(value):
            return math.sqrt(math.fsum((value(a)-value(b))**2 for a, b in pairs)/n)
        comparisons.append(dict(case=item["case"], reference=items[-1]["case"], samples=n,
                                first_s=reference[0]["t_s"], last_s=reference[-1]["t_s"],
                                depth_rms_m=rms(lambda row: row["depth_m"]),
                                pad_rms_n=rms(lambda row: max(row[k] for k in HEADER[10:14])),
                                tool_rms_n=rms(lambda row: row["tool_n"]),
                                floor_rms_n=rms(lambda row: row["floor_n"])))
    return comparisons


def _trial(build, scene, case, level, raw, checks, *, floor=None, guards=None):
    p, mode, label = case
    nodes, factor, phase = level
    key = _key(*case)
    name = f"{key}-{nodes}-{factor}-{phase}"
    if floor is not None:
        name += f"-floor{floor}"
    if guards:
        name += f"-{guards[0]}"
    seed, = [c["seed"] for c, _ in validation.cases(p)[::2] if c["mode"] == mode]
    out = build/name
    out.mkdir()
    flag = "--impulse" if floor is not None else "--contact-grid"
    if guards:
        flag = "--handoff-guards"
    cmd = [build/"oring_policy", scene, out, p, flag, mode, str(seed), str(nodes), str(factor), phase]
    if floor is not None:
        cmd.append(str(floor))
    if guards:
        cmd.extend([guards[0], str(guards[1])])
    if checks:
        cmd.append("001")
    subprocess.run(cmd, input=raw, check=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    tape = (out/"targets.bin").read_bytes()
    if checks:
        preview.check_chunk("001", tape, raw[:len(tape)], raw[len(tape):])
    elif not guards and tape != raw:
        raise ValueError("C++ replay changed the recorded targets")
    result, = csv.reader((out/"result.csv").read_text().splitlines())
    item = policy.check(result, [None], "refined", 4, after_first=factor)
    states = [list(map(float, r)) for r in csv.reader((out/"states.csv").read_text().splitlines())]
    validation._check_trace(states, list(collection.JOINTS.iter_unpack(tape))[:4], item, [None], after_first=factor)
    item.update(case=name, source=key, plate=p, mode=mode, label=label, seed=seed, nodes=nodes, factor=factor,
                phase=phase, initial_sha256=_digest(tape), frames=len(states), states=adapt.digest(states),
                initial=states[0][5:19], guard_pair=(out/"pair.txt").read_text(),
                slide_stop=(out/"slide_stop.txt").read_text())
    if (item["success"] or item["outcome"] in ("invalid_warning", "invalid_solver")
            or (item["slide_stop"] != "none") != (item["outcome"] == "slide_limit")
            or item["outcome"] == "prefix" and (len(states) != 4 or item["steps"] != FIRST+16000*factor)):
        raise ValueError("Invalid first prediction interval")
    if checks and any(item[k] != v for k, v in checks[key][str(factor)].items()):
        raise ValueError("Original handoff did not reproduce")
    if floor is not None:
        q = json.loads((out/"impulse.json").read_bytes())
        item.update(floor_us=round(1e6*q["floor_tau_s"], 6), progressive=floor == "progressive", impulse=q)
    return item, tape, _trace(out, item)


def evaluate(build, run, plate, source, execute, mark):
    if plate != "AB" or source["controller"] != "primed":
        raise ValueError("Expected paired handoff inputs")
    grid = source.get("grid")
    levels = GRIDS[grid] if grid else SOURCES
    inputs = source["inputs"] if grid else _recover(Path("/artifacts"), source, mark)
    scenes = {}
    mark("contact-fixtures")
    for p in plate:
        for nodes, _, phase in levels:
            key = p, nodes, phase
            if key in scenes:
                continue
            fixture = build/f"ring-{p}-{nodes}-{phase}.xml"
            scene = build/f"station-{p}-{nodes}-{phase}.xml"
            execute(build/"oring_fixture", p, str(nodes), "0.00000625", fixture, *(["half"] if phase == "half" else []))
            make_station(Path("/opt/yam"), scene, fixture, clip=True, flexible=True, capture=True, opposed=True)
            scenes[key] = scene

    def replay(pair):
        case, level = pair
        scene = scenes[case[0], level[0], level[2]]
        return _trial(build, scene, case, level, inputs[_key(*case)], source.get("checks"))

    mark("contact-solves")
    plan = [(case, level) for case in CASES for level in levels]
    with ThreadPoolExecutor(max_workers=8) as pool:
        trials = list(pool.map(replay, sorted(plan, key=lambda t: -t[1][0]*t[1][1])))
    trials.sort(key=lambda t: (t[0]["source"], t[0]["nodes"], t[0]["factor"]))
    predictions, movies = {}, []
    with (run/"trajectory.csv").open("w", newline="") as stream, (run/"validation.csv").open("w", newline="") as table:
        trajectory = csv.DictWriter(stream, fieldnames=["case", *HEADER])
        trajectory.writeheader()
        columns = ["case", "seed", "nodes", "phase", "factor", "guard_pair", "slide_stop", "samples", *policy.FIELDS]
        scores = csv.DictWriter(table, fieldnames=columns, extrasaction="ignore")
        scores.writeheader()
        for item, tape, trace in trials:
            key = item["source"]
            if grid and item["initial"] != source["initial"][key]:
                raise ValueError("Different joint reset on refined mesh")
            if not grid and item["initial_sha256"] != source["retry"][item["plate"]]["prefixes"][key[2:]]:
                raise ValueError("Different first handoff chunk")
            if predictions.setdefault(key, tape.hex()) != tape.hex():
                raise ValueError("Changed target across grids")
            trajectory.writerows(dict(r, case=item["case"]) for r in trace)
            scores.writerow(item)
            movies.append(dict(item, trace=trace))
    matched = [diff for case in CASES
               for diff in compare([m for m in movies if m["source"] == _key(*case)])]
    mark("contact-video")
    count = handoff_contact_video.compose(build, plate, movies)
    results = [item for item, _, _ in trials]
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, weights=pi05.REVISION, openpi=pi05.OPENPI,
                    references=[*ORIGINAL, RETRY], controller="primed", scripted_arm_indices=[0, 1],
                    fps=30, chunk=16, horizon=4, window=4, learned_grippers=True, first_dt_s=BASE/16,
                    grid=grid or "seed", nodes=sorted({n for n, _, _ in levels}), sample_period_s=25e-6)
    if grid:
        protocol["recording"] = source["recording"]
    summary = dict(plate=plate, tool="hook", experiment="handoffcontact" if grid else "handoffseed",
                   protocol=protocol, results=results, matched=matched, frames=sum(r["frames"] for r in results),
                   video_frames=count, steps=sum(int(r["steps"]) for r in results),
                   duration_s=sum(r["elapsed_s"] for r in results), timestep_s=BASE,
                   replay_identical=True, mujoco_version="4.2.0", passed=False)
    if not grid:
        summary["predictions"] = predictions
    collection._dump(run/"summary.json", summary)


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    rows = []
    for item in data["results"]:
        r = item["measurements"]["first_tool"]
        first = f'{r["tool_pair"]} at {1000*r["t_s"]:.5f}' if r else "none"
        stop = item["outcome"] if item["guard_pair"] == "none" else item["guard_pair"]
        cells = [item["source"].removesuffix("-handoff"), item["nodes"], item["phase"], f'{1e6*item["dt_s"]:g}',
                 first, stop, f'{1000*item["elapsed_s"]:.5f}', f'{1e6*item["overlap_m"]:.4f}', f'{1000*item["peak_n"]:.4f}']
        rows.append("<tr>"+"".join(f"<td>{escape(str(v))}</td>" for v in cells)+"</tr>")
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>Handoff contact on A and B</title><style>body{{font:16px system-ui;max-width:1200px;margin:3em auto;color:#18384a}}
table{{border-collapse:collapse;width:100%}}td,th{{text-align:right;padding:7px;border-bottom:1px solid #ccc}}
pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style><h1>Handoff contact on A and B</h1>
<p>Each row uses the original first prediction through the first guard or the next camera replan at 133.33125 ms.
The first 33.33125 ms always use a 0.390625 µs step. A prefix says only that the guard stayed clear.</p>
{player(run.name, tag)}<table><tr><th>Start</th><th>Nodes</th><th>Phase</th><th>Later step (µs)</th>
<th>First tool contact (ms)</th><th>Stop or pair</th><th>End (ms)</th><th>Peak depth (µm)</th><th>Peak pad (mN)</th>
</tr>{"".join(rows)}</table><p>Contacts use the start of each solve. End times include the last solve.
Depth covers all active pairs. Pad load is the largest individual pad force. Peaks can occur at different times.</p>
<details><summary>RMS differences on the shared 25 µs grid from first tool contact</summary>
<pre>{escape(json.dumps(data["matched"], indent=2))}</pre></details>
<details><summary>Event solves and checks</summary><pre>{escape(json.dumps(data["results"], indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
