"""Compare live and fixed seating on a shifted fixture with unchanged arm starts."""

from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
from pathlib import Path

from cloud import adapt, bounded, collection, handoff, offset_video, paired, paths, pi05, policy
from cloud import replan, retention_score, validation
from cloud.offset_video import render_report
from cloud.scene import make_station


REFERENCES = {("A", "valid1"): "hook-a-bedfd394b174", ("A", "valid2"): "hook-a-7eb30783d72a",
              ("B", "valid1"): "hook-b-863042e5e463"}
BASELINES = {("A", "valid1"): "hook-a-9a50bb494012", ("A", "valid2"): "hook-a-f04413174440",
             ("B", "valid1"): "hook-b-7c8be324b883"}
PICKER_RUNS = {("A", "valid1"): "hook-a-56d8f3baaca5", ("A", "valid2"): "hook-a-c53c04831ddf",
               ("B", "valid1"): "hook-b-eb5003960f79"}
OFFSETS = (-25, 0, 25)
CHUNK = handoff.CHUNK_BYTES
WIDTH = collection.JOINTS.size


def valid_grid(plate, grid):
    return (plate, grid) in REFERENCES


def _reference(item):
    return adapt.digest([replan._control_digest(item), item["applied"], item["lift"]])


def source(plate, grid, pins, lookup, volume, *, adjust=False, livearms=False):
    """Forward only the nominal two-row opening, reset joints and verification hashes."""
    if not valid_grid(plate, grid) or adjust and livearms:
        raise ValueError("Unknown offset start")
    case, = [c for c, _ in validation.cases(plate)[::2] if c["mode"] == grid]
    key = REFERENCES[plate, grid]
    prior = bounded.contact._report(key, lookup, volume)
    seat = bounded.contact._report(replan.SEATED[plate], lookup, volume)
    p, q = prior["protocol"], seat["protocol"]
    label = dict(bounded._cases(plate))[grid]
    if (prior["experiment"] != "retention" or seat["experiment"] != "steer"
            or not prior["plate"] == seat["plate"] == plate or p["grid"] != "core"+grid[-1]
            or p["horizon"] != 28 or p["live"] or q["grid"] != "seat" or not q["live"]
            or q["weights"] != pi05.REVISION or q["openpi"] != pi05.OPENPI
            or any(t["split"] != adapt.digest(pins) or not t["progressive"] or
                   (t["nodes"], t["after_first"], t["chunk"], t["window"]) != (96, 16, 16, 4) for t in (p, q))):
        raise ValueError("Unmatched offset references")
    fixed, live = [next(r for r in prior["results"] if r["variant"] == v) for v in ("midpoint", "recorded")]
    original, = [r for r in seat["results"] if r["mode"] == grid and r["variant"] == "seat"]
    if (any(r["mode"] != grid or r["seed"] != case["seed"] or not r["lift"]["passed"]
            or r["steps"] != 2389328 or r["frames"] != 28 or r["outcome"] != "prefix" for r in (fixed, live))
            or original["label"] != label or original["seed"] != case["seed"] or len(original["calls"]) != 4
            or original["states"] != live["states"][:16] or original["applied"] != live["applied"][:8*CHUNK]
            or fixed["states"][0][5:19] != live["states"][0][5:19]):
        raise ValueError("Unmatched nominal seat")
    def opening(item):
        first = bytes.fromhex(item["applied"][:4*WIDTH])
        return b"".join(collection.JOINTS.pack(*v[:6], 0, *v[7:13], 0) for v in collection.JOINTS.iter_unpack(first))
    prefix = opening(fixed)
    if prefix != opening(live):
        raise ValueError("Different arm starts")
    src = dict(experiment="offset", controller="primed", grid=grid, pins=pins, label=label, seed=case["seed"],
               prefix=prefix, state=fixed["states"][0][5:19], recording=key, adapters=q["adapters"],
               controls=dict(fixed=_reference(fixed), live=_reference(live)),
               noise=[c["noise"] for c in original["calls"]], calls=adapt.digest(original["calls"]))
    if adjust or livearms:
        baseline = (PICKER_RUNS if livearms else BASELINES)[plate, grid]
        doc = bounded.contact._report(baseline, lookup, volume)
        src.update(experiment="livearms" if livearms else "adjust", baseline=baseline)
        src["checks"] = _checks(doc, plate, src)
    return src


def _checks(doc, plate, src):
    """Pin the fixed trajectories and the first call, before corrected feedback diverges."""
    p = doc["protocol"]
    picker = src["experiment"] == "livearms"
    if (doc["experiment"] != ("adjust" if picker else "offset") or doc["plate"] != plate or not doc["replay_identical"]
            or picker and (p["picker_schedule"] != "fixed" or p["baseline"] != BASELINES[plate, src["grid"]])
            or p["grid"] != src["grid"] or p["recording"] != src["recording"] or p["adapters"] != src["adapters"]
            or p["split"] != adapt.digest(src["pins"]) or p["compiler_flag"] != pi05.FIXED_KERNELS
            or p["opening_sha256"] != hashlib.sha256(src["prefix"]).hexdigest() or p["offsets_um"] != list(OFFSETS)
            or not p["progressive"] or p["nodes"] != 96 or p["after_first"] != 16 or p["fixed_strides"] != 1.775):
        raise ValueError("Different offset baseline")
    checks = []
    for dx in OFFSETS:
        fixed, live = [next(r for r in doc["results"] if r["offset_um"] == dx and r["variant"] == v)
                       for v in ("fixed", "live")]
        if (not fixed["lift"]["passed"] or fixed["reset_rgb"] != live["reset_rgb"]
                or picker and not (fixed["matched_reference"] and live["matched_first"] and live["matched_reset"]
                                   and live["lift"]["passed"] and len(live["calls"]) == 4)
                or live["calls"][0]["noise"] != src["noise"][0] or any(
                    r["seed"] != src["seed"] or r["states"][0][5:19] != src["state"] for r in (fixed, live))):
            raise ValueError("Changed offset pair")
        checks.append(dict(fixed=_reference(fixed), first=adapt.digest(live["calls"][0]), reset=fixed["reset_rgb"]))
    return checks


def check_source(plate, src):
    mode = src["grid"]
    if not valid_grid(plate, mode):
        raise ValueError("Unknown offset start")
    case, = [c for c, _ in validation.cases(plate)[::2] if c["mode"] == mode]
    if src["experiment"] in ("adjust", "livearms"):
        baselines = PICKER_RUNS if src["experiment"] == "livearms" else BASELINES
        if (src["baseline"] != baselines[plate, mode] or len(src["checks"]) != len(OFFSETS)
                or any(set(c) != {"fixed", "first", "reset"} for c in src["checks"])):
            raise ValueError("Unverified offset baseline")
    elif src["experiment"] != "offset" or "checks" in src or "baseline" in src:
        raise ValueError("Unknown comparison")
    if (src["controller"] != "primed"
            or src["recording"] != REFERENCES[plate, mode] or src["label"] != dict(bounded._cases(plate))[mode]
            or src["seed"] != case["seed"] or src["adapters"] != [src[k]["adapter"] for k in ("parent", "summary")]
            or len(src["prefix"]) != 2*WIDTH or len(src["state"]) != 14 or len(src["noise"]) != 4
            or any(q[6] or q[13] for q in collection.JOINTS.iter_unpack(src["prefix"]))
            or set(src["controls"]) != {"fixed", "live"}):
        raise ValueError("Unverified offset inputs")


def _camera_reset(path):
    import numpy as np

    views = np.frombuffer(path.read_bytes(), np.uint8).reshape(3, 360, 640, 3)
    return views


def _check_resets(build, results):
    import numpy as np

    def views(r):
        return _camera_reset(build/r["case"]/"frames"/"reset.rgb")
    nominal = views(next(r for r in results if not r["live"] and r["offset_um"] == 0))
    for item in results:
        rgb = views(item)
        item["reset_rgb"] = pi05._digest(*rgb)
        item["changed_pixels"] = np.count_nonzero(np.any(rgb != nominal, axis=3), axis=(1, 2)).tolist()
        if item["live"] and item["camera_sha256"][0] != item["reset_rgb"]:
            raise ValueError("Live camera mismatch")


def _check_live(item, src, client, tape, times):
    calls = client.trace
    n = min(4, (item["frames"]+3)//4)
    if (len(calls) != n or len(times) != n or len(client.replies) != n
            or client.states != [row[5:19] for row in item["states"][:16:4]]
            or len(client.images) != n or [c["noise"] for c in calls] != src["noise"][:n]
            or any(c["targets"] != handoff._chunk_hash(raw) for c, raw in zip(calls, client.replies))):
        raise ValueError("Unverified live inputs or outputs")
    previous = None
    for j, raw in enumerate(client.replies):
        chunk = tape[j*CHUNK:(j+1)*CHUNK]
        replan._audit("seat", j*4, raw, chunk, src["prefix"], previous,
                      fixed_picker=src.get("experiment") in ("adjust", "livearms"),
                      fixed_receiver=src.get("experiment") == "livearms")
        previous = chunk
    item.update(calls=calls, raw=[r.hex() for r in client.replies], inference_ms=times,
                camera_sha256=client.images, requests=n, replan_count=n-1)


def _deltas(reference, item):
    # Count only executed seating rows. A guard can truncate a chunk.
    n = min(16, reference["frames"], item["frames"])
    def targets(x):
        tape = bytes.fromhex(x["applied"])
        return handoff._commands(tape, len(tape)//CHUNK, frames=28)[:n]
    pairs = list(zip(targets(reference), targets(item), strict=True))
    def changes(channels):
        return [j for j, (a, b) in enumerate(pairs) if any(a[k] != b[k] for k in channels)]
    return dict(common=n, arms=changes((*range(6), *range(7, 13))), clips=changes((6, 13)))


def _compare(results, src):
    nominal = {r["variant"]: r for r in results if r["offset_um"] == 0}
    if len(results) != 6 or set(nominal) != {"fixed", "live"}:
        raise ValueError("Missing nominal controls")
    if "checks" not in src:
        for key, control in nominal.items():
            control["matched_reference"] = _reference(control) == src["controls"][key]
        nominal["live"]["matched_calls"] = adapt.digest(nominal["live"]["calls"]) == src["calls"]
    for dx in OFFSETS:
        pair = {r["variant"]: r for r in results if r["offset_um"] == dx}
        fixed, live = pair["fixed"], pair["live"]
        if (fixed["reset_rgb"] != live["reset_rgb"] or
                not fixed["scene"] == live["scene"] == nominal["fixed"]["scene"] or
                any(r["states"][0][5:19] != src["state"] for r in (fixed, live))):
            raise ValueError("Different starting views, scene or joints")
        a, b = fixed["applied"], nominal["fixed"]["applied"]
        if not (a.startswith(b) or b.startswith(a)):
            raise ValueError("Fixed controller followed the plate")
        for key, item in pair.items():
            item["from_nominal"] = _deltas(nominal[key], item)
        live["from_fixed"] = _deltas(fixed, live)
        if any(i < 2 for i in live["from_fixed"]["arms"]):
            raise ValueError("Unmatched opening targets")
        if "checks" in src:
            check = src["checks"][OFFSETS.index(dx)]
            fixed["matched_reference"] = _reference(fixed) == check["fixed"]
            live["matched_first"] = adapt.digest(live["calls"][0]) == check["first"]
            live["matched_reset"] = live["reset_rgb"] == check["reset"]
            # Include all previews, even if the clearance guard truncated the drive.
            n = live["requests"]*CHUNK
            def clip_tape(case, joint):
                tape = bytes.fromhex(case["applied"])[:n]
                return [tape[k:k+4] for k in range(4*joint, len(tape), WIDTH)]
            if clip_tape(live, 6) != clip_tape(fixed, 6):
                raise ValueError("Picker schedule differs from the fixed control")
            if src.get("experiment") == "livearms":
                if clip_tape(live, 13) != clip_tape(fixed, 13):
                    raise ValueError("Receiver schedule differs from the fixed control")
                suffix = bytes.fromhex(live["applied"])[4*CHUNK:]
                if not bytes.fromhex(fixed["applied"])[4*CHUNK:].startswith(suffix):
                    raise ValueError("Changed scripted lift")


def _write_tables(run, results):
    with (run/"trajectory.csv").open("w", newline="") as stream, (run/"validation.csv").open("w", newline="") as table:
        trajectory = csv.DictWriter(stream, fieldnames=["case", *paths.HEADER])
        trajectory.writeheader()
        cols = ["case", "seed", "offset_um", "variant", "requests", "replan_count", "guard_pair", "slide_stop",
                "samples", *replan.LOADS, *policy.FIELDS, *("lift_"+k for k in retention_score.FIELDS)]
        scores = csv.DictWriter(table, fieldnames=cols, extrasaction="ignore")
        scores.writeheader()
        for item in results:
            trajectory.writerows(dict(r, case=item["case"]) for r in item.pop("trace"))
            scores.writerow(dict(item, **{"lift_"+k: v for k, v in item["lift"].items()}))


def evaluate(build, run, plate, source, execute, mark, *, remaining):
    check_source(plate, source)
    experiment = source["experiment"]
    controller = {"offset": "seat", "adjust": "picker", "livearms": "arms"}[experiment]
    mode, label, seed = source["grid"], source["label"], source["seed"]
    fixture, scene, opening = build/"ring.xml", build/"station.xml", build/"opening.bin"
    mark("offset-fixture")
    execute(build/"oring_fixture", plate, "96", "0.00000625", fixture)
    make_station(Path("/opt/yam"), scene, fixture, clip=True, flexible=True, capture=True, opposed=True)
    opening.write_bytes(source["prefix"])
    models = paired.models(Path("/artifacts"), source["pins"], source["key"], source["summary"], mark,
                           source["parent"], source["prior_key"])

    def rollout(trial):
        dx, variant = trial
        live = variant == "live"
        name = f"{mode}-{dx:+d}-{variant}"
        out, frames = build/name/"out", build/name/"frames"
        out.mkdir(parents=True)
        frames.mkdir()
        cmd = ["timeout", "--kill-after=2s", str(remaining()), build/"oring_policy", scene, out, frames, plate,
               "refined", "4", str(seed), "--offset", mode, controller if live else "fixed", opening, str(dx)]
        if live:
            client = bounded._Live(models[label])
            times = policy.episode(cmd, client, "refined", seed, 4, lambda _: None)
            tape = (out/"targets.bin").read_bytes()
        else:
            tape, _ = replan._fixed_run(cmd, out)
        chunks = range(0, len(tape), CHUNK)
        item, meta, _ = replan._read_rollout(out, tape, chunks, chunks, 28, case=name, plate=plate, mode=mode,
                                             seed=seed, nodes=96, label=label, variant=variant,
                                             offset_um=dx, live=live, title=offset_video.TITLES[variant])
        measured = float((out/"plate_um.txt").read_text())
        if not abs(measured-dx) < 1e-8:
            raise ValueError("Wrong fixture displacement")
        item.update(applied=tape.hex(), scene=meta, measured_um=measured, requests=0)
        if experiment == "adjust":
            item["picker_schedule"] = "fixed"
        if experiment == "livearms" and live:
            item.update(picker_schedule="fixed", receiver_schedule="fixed")
        if live:
            _check_live(item, source, client, tape, times)
        if len(tape) > 4*CHUNK:
            replan._check_lift_targets(tape)
        item["lift"] = retention_score.read(out/"lift.csv", item)
        return item

    mark("offset-rollouts")
    # Each C++ process replays concurrently. Model calls share the inference lock.
    with ThreadPoolExecutor(max_workers=6) as pool:
        results = list(pool.map(rollout, [(dx, v) for dx in OFFSETS for v in ("fixed", "live")]))
    _check_resets(build, results)
    _compare(results, source)
    mark("offset-video")
    count = offset_video.compose(build, plate, results)
    _write_tables(run, results)
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, controller="primed", split=adapt.digest(source["pins"]),
                    grid=mode, offsets_um=OFFSETS, axis="x", nodes=96, window=4, chunk=16, horizon=28, fps=30,
                    after_first=16, progressive=True, adapters=source["adapters"], weights=pi05.REVISION,
                    openpi=pi05.OPENPI, prompt=policy.PROMPTS["ring"], recording=source["recording"],
                    opening_sha256=hashlib.sha256(source["prefix"]).hexdigest(), scripted_arm_targets=2,
                    fixed_strides=1.775, feedback_frames=[0, 4, 8, 12], lift_m=.0015, hold_frame=24)
    if experiment in ("adjust", "livearms"):
        protocol.update(baseline=source["baseline"], picker_schedule="fixed")
    if experiment == "livearms":
        protocol.update(receiver_schedule="fixed")
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment=source["experiment"], protocol=protocol, results=results,
        frames=sum(r["frames"] for r in results), video_frames=count, steps=sum(int(r["steps"]) for r in results),
        duration_s=sum(r["elapsed_s"] for r in results), timestep_s=retention_score.DT, replay_identical=True,
        mujoco_version=results[0]["mujoco_version"], passed=False))
