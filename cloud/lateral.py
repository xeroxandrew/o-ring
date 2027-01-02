"""Measure lateral alignment on matched fixed-speed approaches."""

from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
import math
from pathlib import Path
import struct
import time

from cloud import adapt, collection, offset, pi05, replan, retention_score, validation
from cloud.lateral_video import compose, render_report
from cloud.scene import make_station


REFERENCES = {("A", "valid1"): "hook-a-2c4053c89ff4", ("A", "valid2"): "hook-a-ba96ac510ed6",
              ("B", "valid1"): "hook-b-5424294a70fe"}
WRIST = {("A", "valid1"): "hook-a-697f8ffc7642", ("A", "valid2"): "hook-a-3b90a865d3dc",
         ("B", "valid1"): "hook-b-6868b6391a79"}
SHIFTS = offset.OFFSETS
WIDTH = collection.JOINTS.size
VIEW_BYTES = 3*360*640*3
TIMING = {"early": ("current", "early"), "ramp": ("short", "lead")}


def _seed(plate, grid):
    case, = [c for c, _ in validation.cases(plate)[::2] if c["mode"] == grid]
    return case["seed"]


def _timing_reference(item):
    return adapt.digest([offset._reference(item), item["scene"], item["gap_m"], item["vision"], item["correction_um"]])


def source(plate, grid, pins, lookup, volume, *, wrist=False, early=False, ramp=False):
    """For the timing comparison replay the same three frozen wrist commands."""
    if (plate, grid) not in REFERENCES or sum((wrist, early, ramp)) > 1:
        raise ValueError("Unknown alignment start")
    timing = early or ramp
    key = (WRIST if timing else REFERENCES)[plate, grid]
    seed = _seed(plate, grid)
    doc = replan.bounded.contact._report(key, lookup, volume)
    p = doc["protocol"]
    if (doc["experiment"] != ("wrist" if timing else "livearms") or not doc["replay_identical"] or doc["plate"] != plate
            or p["grid"] != grid or p["split"] != adapt.digest(pins) or p["controller"] != "primed"
            or p["picker_schedule"] != "fixed" or p["receiver_schedule"] != "fixed"
            or p["compiler_flag"] != pi05.FIXED_KERNELS or not p["progressive"] or p["fixed_strides"] != 1.775
            or (p["nodes"], p["chunk"], p["window"], p["after_first"], p["horizon"]) != (96, 16, 4, 16, 28)
            or p["axis"] != "x" or p["offsets_um"] != list(SHIFTS) or p["lift_m"] != .0015):
        raise ValueError("Changed alignment protocol")
    if timing and (p["recording"] != REFERENCES[plate, grid] or p["live"] or p["model_input"]
                  or (p["full_shift_knot"], p["limit_um"], p["calibration_um"], p["hold_frame"]) != (4, 25, 40, 24)
                  or [(r["offset_um"], r["variant"]) for r in doc["results"]] !=
                  [(dx, v) for dx in SHIFTS for v in ("fixed", "corrected")]):
        raise ValueError("Changed wrist comparison")
    fixed = [c for c in doc["results"] if c["variant"] == "fixed"]
    if tuple(c["offset_um"] for c in fixed) != SHIFTS:
        raise ValueError("Missing alignment controls")
    state = fixed[0]["states"][0][5:19]
    if any(c["plate"] != plate or c["mode"] != grid or c["seed"] != seed or c["requests"] or c["live"]
           or not c["matched_reference"] or c["states"][0][5:19] != state or c["applied"] != fixed[0]["applied"]
           or c["outcome"] != "prefix" or c["steps"] != 2389328 or not c["lift"]["passed"] for c in fixed):
        raise ValueError("Unmatched fixed approach")
    opening = bytes.fromhex(fixed[0]["applied"])[:2*WIDTH]
    prefix = b"".join(collection.JOINTS.pack(*q[:6], 0, *q[7:13], 0) for q in collection.JOINTS.iter_unpack(opening))
    src = dict(experiment="wrist" if wrist else "lateral", controller="primed", grid=grid, recording=key,
               seed=seed, pins=pins, prefix=prefix, state=state, opening_sha256=p["opening_sha256"],
               controls=[offset._reference(c) for c in fixed], resets=[c["reset_rgb"] for c in fixed])
    if timing:
        current = doc["results"][1::2]
        for control, trial in zip(fixed, current, strict=True):
            _audit(control, trial)
            if (trial["plate"] != plate or trial["mode"] != grid or trial["seed"] != seed or trial["requests"]
                    or trial["live"] or trial["replan_count"] or trial["steps"] != 2389328 or not trial["lift"]["passed"]
                    or trial["outcome"] != "prefix" or trial["vision"]["applied_um"] != trial["correction_um"]
                    or trial["gap_m"] != min(trial["terminal"][s+"_margin_m"] for s in ("left", "right"))):
                raise ValueError("Unmatched wrist control")
        src.update(experiment="ramp" if ramp else "early", estimates=[r["vision"] for r in current],
                   controls=[_timing_reference(r) for r in current])
        if ramp:
            src["tapes"] = [bytes.fromhex(r["applied"]) for r in current]
            src["scenes"] = [adapt.digest(r["scene"]) for r in current]
    return src


def check_source(plate, src):
    grid = src["grid"]
    timing = src["experiment"] in TIMING
    refs = WRIST if timing else REFERENCES
    if ((plate, grid) not in refs or src["recording"] != refs[plate, grid]
            or src["experiment"] not in ("lateral", "wrist", *TIMING) or src["controller"] != "primed"
            or src["seed"] != _seed(plate, grid) or len(src["state"]) != 14 or len(src["prefix"]) != 2*WIDTH
            or hashlib.sha256(src["prefix"]).hexdigest() != src["opening_sha256"]
            or any(q[6] or q[13] for q in collection.JOINTS.iter_unpack(src["prefix"]))
            or len(src["controls"]) != 3 or len(set(src["resets"])) != 3):
        raise ValueError("Unverified alignment start")
    if src["experiment"] == "ramp" and (len(src["tapes"]) != 3 or len(src["scenes"]) != 3
                                        or any(len(t) != 7*replan.CHUNK for t in src["tapes"])):
        raise ValueError("Incomplete timing controls")
    if timing:
        if len(src["estimates"]) != 3:
            raise ValueError("Missing wrist estimates")
        for dx, v in zip(SHIFTS, src["estimates"], strict=True):
            if (not v["accepted"] or (v["applied_um"] == 0) != (dx == 0)
                    or _estimate(v["left_um"], v["right_um"], v["fused_um"], v["applied_um"], v["accepted"]) != v):
                raise ValueError("Changed wrist estimate")


def _vision(path):
    (row,) = csv.reader(path.read_text().splitlines())
    return _estimate(*map(float, row))


def _estimate(left, right, fused, applied, accepted):
    if (not all(map(math.isfinite, (left, right, fused, applied))) or accepted not in (0, 1)
            or applied != (max(-25., min(25., fused)) if accepted else 0.)
            or accepted and (abs(left-right) > 10 or left*right <= 0 and (left or right))):
        raise ValueError("Invalid wrist estimate")
    return dict(left_um=left, right_um=right, fused_um=fused, applied_um=applied, accepted=bool(accepted))


def _wait_views(files, jobs, remaining):
    # The uncorrected trials render at reset. Start the other three trials
    # as soon as the unannotated RGB buffers close, before scoring any lift.
    while any(not f.exists() or f.stat().st_size != VIEW_BYTES for f in files):
        for job in jobs:
            if job.done():
                job.result()
        if all(j.done() for j in jobs) or remaining() < 1:
            raise ValueError("Incomplete reset images")
        time.sleep(.1)


def _audit(fixed, trial, *, early=False):
    a, b = (bytes.fromhex(r["applied"]) for r in (fixed, trial))
    # The earlier ramp changes knot 2, which already enters the first
    # Hermite interval. Compare reset joints, not the end of that interval.
    opening = 2 if early else 3
    initial = slice(5, 19) if early else slice(None)
    if (len(a) != 7*replan.CHUNK or len(b) not in range(replan.CHUNK, len(a)+1, replan.CHUNK)
            or b[:opening*WIDTH] != a[:opening*WIDTH] or fixed["states"][0][initial] != trial["states"][0][initial]
            or fixed["reset_rgb"] != trial["reset_rgb"] or fixed["scene"] != trial["scene"]
            or fixed["offset_um"] != trial["offset_um"]):
        raise ValueError("Changed initial motion or fixture")
    if any(a[i:i+4] != b[i:i+4] for j in (6, 13) for i in range(4*j, len(b), WIDTH)):
        raise ValueError("Changed clip preview")
    if early:
        if (trial["vision"] != fixed["vision"] or trial["correction_um"] != fixed["correction_um"]
                or a[4*WIDTH:len(b)] != b[4*WIDTH:] or (fixed["full_shift_knot"], trial["full_shift_knot"]) != (4, 3)):
            raise ValueError("Changed correction or motion after knot 3")
        if trial["correction_um"] and any(a[k*WIDTH:(k+1)*WIDTH] == b[k*WIDTH:(k+1)*WIDTH] for k in (2, 3)):
            raise ValueError("Missing ramp advance")
    if trial["correction_um"] == 0 and offset._reference(fixed) != offset._reference(trial):
        raise ValueError("Zero correction changed the rollout")
    if len(b) > 4*replan.CHUNK:
        replan._check_lift_targets(b)


def _audit_ramp(source, i, short, lead):
    # Both profiles reach the same full displacement at knot 2. Only
    # the command at knot 1 may differ, including on a truncated preview.
    ref = source["tapes"][i]
    a, b = (bytes.fromhex(r["applied"]) for r in (short, lead))
    n = min(len(a), len(b))
    if a[WIDTH*2:n] != b[WIDTH*2:n] or a[:WIDTH*2] != ref[:WIDTH*2]:
        raise ValueError("Inconsistent full shift or short opening")
    for row, tape, half in ((short, a, None), (lead, b, 1)):
        if (len(tape) not in range(replan.CHUNK, len(ref)+1, replan.CHUNK)
                or row["offset_um"] != SHIFTS[i] or row["reset_rgb"] != source["resets"][i]
                or adapt.digest(row["scene"]) != source["scenes"][i]
                or row["vision"] != source["estimates"][i] or row["correction_um"] != row["vision"]["applied_um"]
                or row["full_shift_knot"] != 2 or row["half_shift_knot"] != half
                or tape[:WIDTH] != ref[:WIDTH] or tape[4*WIDTH:] != ref[4*WIDTH:len(tape)]
                or any(tape[j:j+4] != ref[j:j+4] for c in (6, 13) for j in range(4*c, len(tape), WIDTH))):
            raise ValueError("Changed ramp fixture, estimate or fixed commands")
        if row["correction_um"] == 0:
            if _timing_reference(row) != source["controls"][i]:
                raise ValueError("Centered motion changed")
        elif any(tape[k*WIDTH:(k+1)*WIDTH] == ref[k*WIDTH:(k+1)*WIDTH] for k in range(half or 2, 4)):
            raise ValueError("Missing shift before knot 4")
        if len(tape) > 4*replan.CHUNK:
            replan._check_lift_targets(tape)


def evaluate(build, run, plate, source, execute, mark, *, remaining):
    check_source(plate, source)
    grid, seed, experiment = source["grid"], source["seed"], source["experiment"]
    timing = experiment in TIMING
    baseline, alternative = TIMING.get(experiment, ("fixed", "corrected"))
    mark("lateral-fixture")
    fixture, scene = build/"ring.xml", build/"station.xml"
    execute(build/"oring_fixture", plate, "96", "0.00000625", fixture)
    make_station(Path("/opt/yam"), scene, fixture, clip=True, flexible=True, capture=True, opposed=True)

    def rollout(index, variant, correction, vision=None):
        name = f"{variant}-{index}"
        out, frames = build/name/"out", build/name/"frames"
        out.mkdir(parents=True)
        frames.mkdir()
        pair = build/name/"pair.bin"
        pair.write_bytes(source["prefix"]+struct.pack("<d", correction))
        dx = SHIFTS[index]
        mode = variant if variant in ("early", "short", "lead") else "lateral"
        cmd = ["timeout", "--kill-after=2s", str(remaining()), build/"oring_policy", scene, out, frames, plate,
               "refined", "4", str(seed), "--offset", grid, mode, pair, str(dx)]
        tape, chunks = replan._fixed_run(cmd, out)
        item, meta, _ = replan._read_rollout(out, tape, chunks, chunks, 28, case=name, variant=variant, plate=plate,
                                             mode=grid, nodes=96, seed=seed, offset_um=dx, requests=0, live=False)
        measured = float((out/"plate_um.txt").read_text())
        applied, position, rotation = map(float, (out/"lateral.csv").read_text().split(","))
        if (not abs(measured-dx) < 1e-8 or item["states"][0][5:19] != source["state"]
                or applied != correction or not 0 <= position < .5 or not 0 <= rotation < 1e-6):
            raise ValueError("Wrong fixture, reset or translated target")
        item.update(applied=tape.hex(), scene=meta, measured_um=measured, experiment=experiment, vision=vision,
                    correction_um=applied, position_error_um=position, rotation_error_rad=rotation,
                    lift=retention_score.read(out/"lift.csv", item))
        if timing:
            from cloud.outward import margins
            item.update(arms=margins(out, item))
            if experiment == "ramp":
                item.update(full_shift_knot=2, half_shift_knot=1 if variant == "lead" else None)
            else:
                item.update(full_shift_knot=3 if variant == "early" else 4)
            if any(arm["margin_m"] != item["terminal"][side+"_margin_m"] for side, arm in item["arms"].items()):
                raise ValueError("Margin differs from final trace")
        return item

    mark("lateral-rollouts")
    with ThreadPoolExecutor(max_workers=6) as pool:
        if timing:
            # Both sides get the same recorded estimates. Verify these
            # against new reset images before accepting any comparison.
            def schedule(variant):
                return [pool.submit(rollout, i, variant, v["applied_um"], v)
                        for i, v in enumerate(source["estimates"])]
            fixed, corrected = schedule(baseline), schedule(alternative)
        else:
            fixed = [pool.submit(rollout, i, "fixed", 0.) for i in range(3)]
        if experiment == "wrist" or timing:
            folders = [build/f"{baseline}-{i}"/"frames" for i in range(3)]
            calibration = [folders[1]/name for name in ("reset.rgb", "minus.rgb", "plus.rgb")]
            views = [f/"reset.rgb" for f in folders]
            _wait_views(calibration+views, fixed, remaining)
            estimates = []
            for i, view in enumerate(views):
                path = build/f"estimate-{i}.csv"
                execute(build/"oring_wrist", *calibration, view, path)
                estimates.append(_vision(path))
            if timing:
                if estimates != source["estimates"]:
                    raise ValueError("Reset views changed the wrist commands")
            else:
                corrected = [pool.submit(rollout, i, "corrected", v["applied_um"], v) for i, v in enumerate(estimates)]
        else:
            corrected = [pool.submit(rollout, i, "corrected", dx) for i, dx in enumerate(SHIFTS)]
        results = [job.result() for pair in zip(fixed, corrected, strict=True) for job in pair]
    mark("lateral-controls")
    offset._check_resets(build, results)
    for i, (fixed_run, trial) in enumerate(zip(results[::2], results[1::2], strict=True)):
        if experiment == "ramp":
            _audit_ramp(source, i, fixed_run, trial)
            continue
        reference = _timing_reference if timing else offset._reference
        fixed_run["matched_reference"] = reference(fixed_run) == source["controls"][i]
        if not fixed_run["matched_reference"] or fixed_run["reset_rgb"] != source["resets"][i]:
            raise ValueError("Unmatched fixed reference")
        _audit(fixed_run, trial, early=timing)
    mark("lateral-video")
    count = compose(build, plate, results)
    offset._write_tables(run, results)
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, controller="primed", split=adapt.digest(source["pins"]),
                    grid=grid, nodes=96, window=4, chunk=16, horizon=28, fps=30, after_first=16, progressive=True,
                    recording=source["recording"], offsets_um=SHIFTS, axis="x", live=False, model_input=False,
                    picker_schedule="fixed", receiver_schedule="fixed", fixed_strides=1.775, lift_m=.0015,
                    hold_frame=24, limit_um=25, full_shift_knot=4, calibration_um=40 if experiment!="lateral" else None,
                    opening_sha256=source["opening_sha256"])
    if experiment == "early":
        protocol.update(early_full_shift_knot=3, estimates_reproduced=True)
    if experiment == "ramp":
        protocol.update(full_shift_knot=2, lead_half_shift_knot=1, estimates_reproduced=True)
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment=experiment, protocol=protocol, results=results,
        frames=sum(r["frames"] for r in results), video_frames=count, steps=sum(int(r["steps"]) for r in results),
        duration_s=sum(r["elapsed_s"] for r in results), timestep_s=retention_score.DT, replay_identical=True,
        mujoco_version=results[0]["mujoco_version"], passed=False))
