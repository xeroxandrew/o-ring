"""Run the bounded handoff on fresh camera and joint feedback through frame 15."""

from concurrent.futures import ThreadPoolExecutor
import copy
import csv
from html import escape
import json
from pathlib import Path

from cloud import adapt, bounded_video, collection, handoff, handoff_contact as contact, handoff_guards as guards
from cloud import paired, path_reference, paths, pi05, policy, validation
from cloud.scene import make_station
from cloud.station_report import _policy, player


REFERENCE = "hook-ab-e46a8ba37185"
WIDTH = collection.JOINTS.size
WINDOW = validation.WINDOW
HORIZON = handoff.FRAMES
LEVEL = (96, 16, "aligned")
VARIANTS = ("script", "original", "tangent")


def _cases(plate):
    if plate not in ("A", "B"):
        raise ValueError("Expected one validation plate")
    return [(mode, label) for p, mode, label in contact.CASES if p == plate]


def source(plate, replay, lookup, volume):
    """Read the two-row warm start and hashes, never the future actions of a reference rollout."""
    saved = guards.source(guards.SEED, lookup, volume, replay["pins"])
    prior = contact._report(REFERENCE, lookup, volume)
    p = prior["protocol"]
    if (prior["plate"] != "AB" or prior["experiment"] != "handoffguards" or p["grid"] != "mesh"
            or p["recording"] != guards.SEED or p["reference"] != guards.REFERENCE
            or p["progressive"] is not True or p["horizon"] != WINDOW or p["step_bounds"]["tangent"] != .5):
        raise ValueError("Expected the bounded mesh comparison")
    starts = {}
    for mode, label in _cases(plate):
        case = plate, mode, label
        key = contact._key(*case)
        row, = [r for r in prior["results"] if r["source"] == key
                and (r["nodes"], r["factor"], r["phase"]) == LEVEL]
        original = saved["references"][guards._key(case, LEVEL)]
        if (row["variant"] != "tangent" or row["reference"] != original or row["outcome"] != "prefix"
                or row["initial"] != saved["initial"][key] or row["steps"] != 341328
                or row["script_sha256"] is not None):
            raise ValueError("Missing verified bounded start")
        starts[mode] = dict(label=label, prefix=saved["inputs"][key][:2*WIDTH], original=original,
                            tangent={k: row[k] for k in guards.COMPARE},
                            first_call=replay["refs"][mode+"-"+label]["first_call"])
    return dict(replay, starts=starts)


class _Live:
    """Keep the model's raw replies separate from C++'s applied targets."""

    def __init__(self, model):
        self.client = copy.copy(model)

    def reset(self, seed):
        self.client.reset(seed)
        self.trace = self.client.trace
        self.replies = []
        self.states = []
        self.images = []

    def infer(self, images, state, prompt):
        self.states.append(state.tolist())
        self.images.append(pi05._digest(*images))
        reply = self.client.infer(images, state, prompt)
        self.replies.append(reply.tobytes())
        return reply


def _audit(variant, applied, raw, initial, previous):
    if (variant not in ("original", "tangent") or len(applied) != handoff.CHUNK_BYTES
            or len(raw) != len(applied) or len(initial) != 2*WIDTH
            or previous is not None and len(previous) != len(raw)):
        raise ValueError("Invalid live handoff tape")
    expected = bytearray(raw)
    if previous is None or variant == "tangent":
        # The incoming spline has already used knots 4 and 5. Only the
        # arm channels carry over. Every clip byte comes from this reply.
        anchor = initial if previous is None else previous[WINDOW*WIDTH:(WINDOW+2)*WIDTH]
        for i in range(2):
            for arm in (0, 7):
                start = i*WIDTH + 4*arm
                expected[start:start+24] = anchor[start:start+24]
    if variant == "tangent":
        guards._check_bound(variant, applied, expected, initial=initial)
    elif applied != expected:
        raise ValueError("Changed original handoff")


def _learned(item, client, tape, pin, observation):
    calls = client.trace
    variant = item["variant"]
    ref = pin[variant]
    states = item["states"]
    if (calls[0]["observation"] != observation or adapt.digest(calls[0]) != pin["first_call"]
            or contact._digest(tape[:handoff.CHUNK_BYTES]) != ref["initial_sha256"]
            or adapt.digest(states[:WINDOW]) != ref["states"]
            or len({c["observation"] for c in calls}) != len(calls)
            or len(set(client.images)) != len(calls)
            or client.states != [r[5:19] for r in states[::WINDOW]]):
        raise ValueError("Changed initial prediction, replay or live feedback")
    if ref["outcome"] != "prefix" and any(item[k] != ref[k] for k in guards.COMPARE[1:-1]):
        raise ValueError("Changed first-window guard")
    previous = None
    for j, (raw, call) in enumerate(zip(client.replies, calls, strict=True)):
        applied = tape[j*handoff.CHUNK_BYTES:(j+1)*handoff.CHUNK_BYTES]
        if handoff._chunk_hash(raw) != call["targets"]:
            raise ValueError("Wrong model reply")
        _audit(variant, applied, raw, pin["prefix"], previous)
        previous = applied
    # Keep both tapes private for diagnostics without repeating inference.
    item.update(calls=calls, camera_sha256=client.images, replan_count=len(calls)-1,
                raw=[r.hex() for r in client.replies],
                applied=tape.hex(), initial_sha256=ref["initial_sha256"], prefix_states=ref["states"])


def _compare(trials, mode):
    script, original, tangent = [trials[mode+"-"+name] for name in VARIANTS]
    handoff._match(original, tangent)
    reference = {r["step"]: r for r in script["trace"]}
    for item in (original, tangent):
        common = [r for r in item["trace"] if r["step"] in reference]
        if not common or common[0]["step"] != 1:
            raise ValueError("Missing common solve")
        last = common[-1]
        item["last_common"] = paths._offsets(last, reference[last["step"]])
        by_time = {r["t_s"]: r for r in item["trace"]}
        item["replans"] = []
        for i in range(0, item["frames"], WINDOW):
            r = by_time[item["states"][i][1]]
            ref = reference.get(r["step"])
            item["replans"].append(dict(frame=i, step=r["step"], t_s=r["t_s"],
                                        offset=paths._offsets(r, ref) if ref else None))


def evaluate(build, run, plate, source, execute, mark, *, remaining):
    cases = _cases(plate)
    if (source["controller"] != "primed" or set(source["starts"]) != {mode for mode, _ in cases}
            or any(source["starts"][m]["label"] != label for m, label in cases)):
        raise ValueError("Unexpected live placements")
    mark("bounded-fixtures")
    root = Path("/artifacts")
    fixture, scene = build/"ring.xml", build/"station.xml"
    execute(build/"oring_fixture", plate, "96", "0.00000625", fixture)
    make_station(Path("/opt/yam"), scene, fixture, clip=True, flexible=True, capture=True, opposed=True)
    starts = validation._starts(root, plate, source["pins"])
    placements = {c["mode"]: c for c, _ in validation.cases(plate)[::2]}
    for mode, _ in cases:
        (build/(mode+".bin")).write_bytes(source["starts"][mode]["prefix"])
    models = paired.models(root, source["pins"], source["key"], source["summary"], mark,
                           source["parent"], source["prior_key"])

    def rollout(plan):
        mode, label, variant = plan
        start, case = starts[mode], placements[mode]
        seed = case["seed"]
        name = mode+"-"+variant
        out, frames = build/name/"out", build/name/"frames"
        out.mkdir(parents=True)
        frames.mkdir()
        cmd = [build/"oring_policy", scene, out, frames, plate, "refined", str(WINDOW), str(seed),
               "--bounded", mode, variant]
        if variant == "script":
            client, _, rec = path_reference.reference(root, plate, source["pins"], case)
            client.refine_after_first = True
        else:
            cmd.append(build/(mode+".bin"))
            client = _Live(models[label])
        # Bound each process by the original launch deadline after a preemption.
        cmd = ["timeout", "--kill-after=2s", str(remaining()), *cmd]
        times = policy.episode(cmd, client, "refined", seed, WINDOW, lambda _: None)
        result, = csv.reader((out/"result.csv").read_text().splitlines())
        item = policy.check(result, times, "refined", WINDOW, after_first=16)
        tape = (out/"targets.bin").read_bytes()
        states = [list(map(float, row)) for row in csv.reader((out/"states.csv").read_text().splitlines())]
        commands = handoff._commands(tape, len(client.trace))
        validation._check_trace(states, commands, item, client.trace, after_first=16)
        item.update(case=name, plate=plate, mode=mode, seed=seed, variant=variant, label=label, states=states,
                    frames=len(states), frame_starts_s=[s[1] for s in states], replan_count=0,
                    guard_pair=(out/"pair.txt").read_text(), slide_stop=(out/"slide_stop.txt").read_text())
        if (len(states) > HORIZON or item["success"] or item["deposited"]
                or item["outcome"] in ("invalid_warning", "invalid_solver")
                or item["outcome"] == "prefix" and (len(states) != HORIZON or item["steps"] != 1365328)
                or (item["slide_stop"] != "none") != (item["outcome"] == "slide_limit")
                or json.loads((out/"scene.json").read_bytes()) != start["scene"] or states[0][5:19] != start["state"]):
            raise ValueError("Changed placement or horizon")
        if variant == "script":
            if (rec["scene"] != start["scene"] or client.observation != start["observation"]
                    or list(map(list, commands)) != client.targets[:len(commands)]):
                raise ValueError("Changed scripted reference")
            item["commands_sha256"] = rec["commands_sha256"]
        else:
            _learned(item, client, tape, source["starts"][mode], start["observation"])
            item["latency_ms"] = times
        trace = paths._path(out, item)
        item.update(trace=trace, samples=len(trace), terminal=trace[-1])
        return item

    mark("bounded-live")
    plan = [(mode, label, v) for mode, label in cases for v in VARIANTS]
    with ThreadPoolExecutor(max_workers=8) as pool:
        results = list(pool.map(rollout, plan))
    trials = {item["case"]: item for item in results}
    for mode, _ in cases:
        _compare(trials, mode)
    mark("bounded-video")
    count = bounded_video.compose(build, plate, results)
    with (run/"trajectory.csv").open("w", newline="") as stream, (run/"validation.csv").open("w", newline="") as table:
        trajectory = csv.DictWriter(stream, fieldnames=["case", *paths.HEADER])
        trajectory.writeheader()
        cols = ["case", "seed", "variant", "guard_pair", "slide_stop", "replan_count", "samples", *policy.FIELDS]
        scores = csv.DictWriter(table, fieldnames=cols, extrasaction="ignore")
        scores.writeheader()
        for item in results:
            trajectory.writerows(dict(r, case=item["case"]) for r in item.pop("trace"))
            scores.writerow(item)
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, weights=pi05.REVISION, openpi=pi05.OPENPI,
                    controller="primed", split=source["summary"]["protocol"]["split"],
                    adapters=[source[k]["adapter"] for k in ("parent", "summary")],
                    reference=REFERENCE, recording=guards.SEED, progressive=True, nodes=96,
                    scripted_arm_indices=[0, 1], carry_indices=[4, 5], learned_grippers=True,
                    stride_source="initial_arm_pair", radius_fraction=guards.BOUNDS["tangent"],
                    horizon=HORIZON, fps=30, chunk=16, window=WINDOW, after_first=16,
                    prompt=policy.PROMPTS["ring"])
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment="bounded", protocol=protocol, results=results,
        frames=sum(r["frames"] for r in results), video_frames=count, steps=sum(int(r["steps"]) for r in results),
        duration_s=sum(r["elapsed_s"] for r in results), timestep_s=contact.BASE/16, replay_identical=True,
        mujoco_version=starts["valid1"]["scene"]["mujoco_version"], passed=False))


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    rows = []
    for r in data["results"]:
        last = r["terminal"]
        values = [r["mode"], r["variant"], r["replan_count"], r["frames"], r["outcome"],
                  f'{1000*r["elapsed_s"]:.4f}', f'{1e6*last["left_margin_m"]:.3f}',
                  f'{1e6*last["right_margin_m"]:.3f}', f'{1e6*r["overlap_m"]:.3f}', bool(r["engaged"])]
        rows.append("<tr>"+"".join(f"<td>{escape(str(c))}</td>" for c in values)+"</tr>")
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>Bounded handoff</title><style>body{{font:16px system-ui;max-width:1150px;margin:3em auto;color:#18384a}}
table{{border-collapse:collapse;width:100%}}td,th{{text-align:right;padding:7px;border-bottom:1px solid #ccc}}
</style><h1>Plate {escape(data["plate"])} handoffs through three replans</h1>
<p>Both handoffs start from the same two arm targets. Each replan uses fresh cameras and joint state.
Only the bounded handoff carries two arm targets from the preceding prediction. A prefix ends after 16 commands.
Clearance is the swept minimum minus the blade allowance. Engagement requires both left pads to load together.</p>
{player(run.name, tag)}<table><tr><th>Start</th><th>Variant</th><th>Replans</th><th>Frames</th><th>Stop</th>
<th>End (ms)</th><th>Final left (µm)</th><th>Final right (µm)</th><th>Peak overlap (µm)</th><th>Engaged</th></tr>
{"".join(rows)}</table></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
