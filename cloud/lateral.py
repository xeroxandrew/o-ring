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
SHIFTS = offset.OFFSETS
WIDTH = collection.JOINTS.size
VIEW_BYTES = 3*360*640*3


def _seed(plate, grid):
    case, = [c for c, _ in validation.cases(plate)[::2] if c["mode"] == grid]
    return case["seed"]


def source(plate, grid, pins, lookup, volume, *, wrist=False):
    """Only the opening, reset joints and reference hashes leave the archive."""
    if (plate, grid) not in REFERENCES:
        raise ValueError("Unknown alignment start")
    key = REFERENCES[plate, grid]
    seed = _seed(plate, grid)
    doc = replan.bounded.contact._report(key, lookup, volume)
    p = doc["protocol"]
    if (doc["experiment"] != "livearms" or not doc["replay_identical"] or doc["plate"] != plate
            or p["grid"] != grid or p["split"] != adapt.digest(pins) or p["controller"] != "primed"
            or p["picker_schedule"] != "fixed" or p["receiver_schedule"] != "fixed"
            or p["compiler_flag"] != pi05.FIXED_KERNELS or not p["progressive"] or p["fixed_strides"] != 1.775
            or (p["nodes"], p["chunk"], p["window"], p["after_first"], p["horizon"]) != (96, 16, 4, 16, 28)
            or p["axis"] != "x" or p["offsets_um"] != list(SHIFTS) or p["lift_m"] != .0015):
        raise ValueError("Changed alignment protocol")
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
    return dict(experiment="wrist" if wrist else "lateral", controller="primed", grid=grid, recording=key,
                seed=seed, pins=pins, prefix=prefix, state=state, opening_sha256=p["opening_sha256"],
                controls=[offset._reference(c) for c in fixed], resets=[c["reset_rgb"] for c in fixed])


def check_source(plate, src):
    grid = src["grid"]
    if ((plate, grid) not in REFERENCES or src["recording"] != REFERENCES[plate, grid]
            or src["experiment"] not in ("lateral", "wrist") or src["controller"] != "primed"
            or src["seed"] != _seed(plate, grid) or len(src["state"]) != 14 or len(src["prefix"]) != 2*WIDTH
            or hashlib.sha256(src["prefix"]).hexdigest() != src["opening_sha256"]
            or any(q[6] or q[13] for q in collection.JOINTS.iter_unpack(src["prefix"]))
            or len(src["controls"]) != 3 or len(set(src["resets"])) != 3):
        raise ValueError("Unverified alignment start")


def _vision(path):
    (row,) = csv.reader(path.read_text().splitlines())
    left, right, fused, applied, accepted = map(float, row)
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


def _audit(fixed, trial):
    a, b = (bytes.fromhex(r["applied"]) for r in (fixed, trial))
    if (len(a) != 7*replan.CHUNK or len(b) not in range(replan.CHUNK, len(a)+1, replan.CHUNK)
            or b[:3*WIDTH] != a[:3*WIDTH] or fixed["states"][0] != trial["states"][0]
            or fixed["reset_rgb"] != trial["reset_rgb"] or fixed["scene"] != trial["scene"]
            or fixed["offset_um"] != trial["offset_um"]):
        raise ValueError("Changed initial motion or fixture")
    if any(a[i:i+4] != b[i:i+4] for j in (6, 13) for i in range(4*j, len(b), WIDTH)):
        raise ValueError("Changed clip preview")
    if trial["correction_um"] == 0 and offset._reference(fixed) != offset._reference(trial):
        raise ValueError("Zero correction changed the rollout")
    if len(b) > 4*replan.CHUNK:
        replan._check_lift_targets(b)


def evaluate(build, run, plate, source, execute, mark, *, remaining):
    check_source(plate, source)
    grid, seed, experiment = source["grid"], source["seed"], source["experiment"]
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
        cmd = ["timeout", "--kill-after=2s", str(remaining()), build/"oring_policy", scene, out, frames, plate,
               "refined", "4", str(seed), "--offset", grid, "lateral", pair, str(dx)]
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
        return item

    mark("lateral-rollouts")
    with ThreadPoolExecutor(max_workers=6) as pool:
        fixed = [pool.submit(rollout, i, "fixed", 0.) for i in range(3)]
        if experiment == "wrist":
            folders = [build/f"fixed-{i}"/"frames" for i in range(3)]
            calibration = [folders[1]/name for name in ("reset.rgb", "minus.rgb", "plus.rgb")]
            views = [f/"reset.rgb" for f in folders]
            _wait_views(calibration+views, fixed, remaining)
            estimates = []
            for i, view in enumerate(views):
                path = build/f"estimate-{i}.csv"
                execute(build/"oring_wrist", *calibration, view, path)
                estimates.append(_vision(path))
            corrected = [pool.submit(rollout, i, "corrected", v["applied_um"], v) for i, v in enumerate(estimates)]
        else:
            corrected = [pool.submit(rollout, i, "corrected", dx) for i, dx in enumerate(SHIFTS)]
        results = [job.result() for pair in zip(fixed, corrected, strict=True) for job in pair]
    mark("lateral-controls")
    offset._check_resets(build, results)
    for i, (fixed_run, trial) in enumerate(zip(results[::2], results[1::2], strict=True)):
        fixed_run["matched_reference"] = offset._reference(fixed_run) == source["controls"][i]
        if not fixed_run["matched_reference"] or fixed_run["reset_rgb"] != source["resets"][i]:
            raise ValueError("Unmatched fixed reference")
        _audit(fixed_run, trial)
    mark("lateral-video")
    count = compose(build, plate, results)
    offset._write_tables(run, results)
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, controller="primed", split=adapt.digest(source["pins"]),
                    grid=grid, nodes=96, window=4, chunk=16, horizon=28, fps=30, after_first=16, progressive=True,
                    recording=source["recording"], offsets_um=SHIFTS, axis="x", live=False, model_input=False,
                    picker_schedule="fixed", receiver_schedule="fixed", fixed_strides=1.775, lift_m=.0015,
                    hold_frame=24, limit_um=25, full_shift_knot=4, calibration_um=40 if experiment=="wrist" else None,
                    opening_sha256=source["opening_sha256"])
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment=experiment, protocol=protocol, results=results,
        frames=sum(r["frames"] for r in results), video_frames=count, steps=sum(int(r["steps"]) for r in results),
        duration_s=sum(r["elapsed_s"] for r in results), timestep_s=retention_score.DT, replay_identical=True,
        mujoco_version=results[0]["mujoco_version"], passed=False))
