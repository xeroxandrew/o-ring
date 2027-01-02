"""Replay the two available B1 replies at +25 µm, with one change at a time."""

from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
import math
from pathlib import Path
import struct

from cloud import adapt, collection, paths, pi05, policy, replan
from cloud.isolate_video import GROUPS, TITLES, compose, render_report
from cloud.scene import make_station


RECORDING = "hook-b-7c8be324b883"
CHUNK = replan.CHUNK
STOP = 421487


def valid_grid(plate, grid):
    return plate == "B" and grid in {k+s for k in GROUPS for s in ("16", "32")}


def source(plate, grid, pins, lookup, volume):
    if not valid_grid(plate, grid):
        raise ValueError("Unknown B1 replay")
    doc = replan.bounded.contact._report(RECORDING, lookup, volume)
    p = doc["protocol"]
    pair = {r["variant"]: r for r in doc["results"] if r["offset_um"] == 25}
    fixed, live = pair["fixed"], pair["live"]
    if (doc["experiment"] != "offset" or doc["plate"] != plate or not doc["replay_identical"]
            or p["grid"] != "valid1" or p["controller"] != "primed" or p["split"] != adapt.digest(pins)
            or p["compiler_flag"] != pi05.FIXED_KERNELS or not p["progressive"] or p["axis"] != "x"
            or (p["nodes"], p["after_first"], p["chunk"], p["window"]) != (96, 16, 16, 4)
            or fixed["reset_rgb"] != live["reset_rgb"] or fixed["scene"] != live["scene"]
            or fixed["states"][0][5:19] != live["states"][0][5:19] or not fixed["lift"]["passed"]
            or (live["outcome"], live["steps"], live["requests"]) != ("plate_clearance", STOP, 2)
            or any(r["seed"] != 2007 or r["mode"] != "valid1" or r["plate"] != plate for r in (fixed, live))):
        raise ValueError("Changed B1 reference")
    tape = bytes.fromhex(fixed["applied"])[:2*CHUNK]+bytes.fromhex(live["applied"])
    return dict(experiment="isolate", controller="primed", grid=grid, pins=pins, recording=RECORDING,
                tape=tape, sha256=hashlib.sha256(tape).hexdigest(), state=live["states"][0][5:19],
                controls={k: adapt.digest(r["states"][:8]) for k, r in pair.items()},
                terminal=adapt.digest(live["terminal"]))


def check_source(plate, src):
    tape = src["tape"]
    if (not valid_grid(plate, src["grid"]) or src["recording"] != RECORDING or src["experiment"] != "isolate"
            or src["controller"] != "primed" or set(src["controls"]) != {"live", "fixed"}
            or len(src["state"]) != 14 or len(tape) != 4*CHUNK or hashlib.sha256(tape).hexdigest() != src["sha256"]
            or any(not math.isfinite(x) for q in collection.JOINTS.iter_unpack(tape) for x in q)):
        raise ValueError("Unverified saved commands")
    fixed, live = (list(collection.JOINTS.iter_unpack(part)) for part in (tape[:2*CHUNK], tape[2*CHUNK:]))
    for j in (*range(6), *range(7, 13)):
        if (any(a[j] != b[j] for a, b in zip(fixed[:2], live[:2]))
                or any(q[i+4][j] != q[i+16][j] for q in (fixed, live) for i in (0, 1))):
            raise ValueError("Different opening or discontinuous preview")


def _audit(variant, original, applied):
    """Check all preview channels, including those never reached after a stop."""
    if variant not in TITLES or len(applied) not in (CHUNK, 2*CHUNK):
        raise ValueError("Unexpected replay length")
    fixed = list(collection.JOINTS.iter_unpack(original[:2*CHUNK]))
    live = list(collection.JOINTS.iter_unpack(original[2*CHUNK:]))
    first = {"slow": 1.70, "middle": 1.775}.get(variant)
    for n, q in enumerate(collection.JOINTS.iter_unpack(applied)):
        k = n%16 + 4*(n//16)
        for j, value in enumerate(q):
            preset = variant == "fixed" or variant == "arms" and j in (6, 13) or (
                variant == "clips" and j not in (6, 13) or variant == "left" and j == 6 or variant == "right" and j == 13)
            expected = (fixed if preset else live)[n][j]
            if first and j < 6 and 2 <= k <= 10:
                # One change in stride translates subsequent targets until the depth stop.
                a, b = live[0][j], live[1][j]
                target, = struct.unpack("<f", struct.pack("<f", a+(1+first)*(b-a)))
                expected += target-live[2][j]
            if struct.pack("<f", expected) != struct.pack("<f", value):
                raise ValueError("Unexpected saved command or preview")


def evaluate(build, run, plate, source, execute, mark, *, remaining):
    check_source(plate, source)
    grid = source["grid"]
    factor = int(grid[-2:])
    mark("isolate-fixture")
    fixture, scene, inputs = build/"ring.xml", build/"station.xml", build/"pair.bin"
    execute(build/"oring_fixture", plate, "96", "0.00000625", fixture)
    make_station(Path("/opt/yam"), scene, fixture, clip=True, flexible=True, capture=True, opposed=True)
    inputs.write_bytes(source["tape"])

    def rollout(v):
        out, frames = build/v/"out", build/v/"frames"
        out.mkdir(parents=True)
        frames.mkdir()
        cmd = ["timeout", "--kill-after=2s", str(remaining()), build/"oring_policy", scene, out, frames, plate,
               "refined", "4", "2007", "--isolate", "valid1", v, inputs, str(factor)]
        tape, chunks = replan._fixed_run(cmd, out)
        _audit(v, source["tape"], tape)
        item, meta, _ = replan._read_rollout(out, tape, chunks, chunks, 8, substeps=factor, case=v, plate=plate,
                                             mode="valid1", seed=2007, nodes=96, grid=grid, variant=v, factor=factor,
                                             title=TITLES[v], live=False, requests=0, offset_um=25)
        dx = float((out/"plate_um.txt").read_text())
        if not abs(dx-25) < 1e-8 or item["states"][0][5:19] != source["state"]:
            raise ValueError("B1 reset moved")
        item.update(applied=tape.hex(), scene=meta, measured_um=dx)
        if factor == 16 and v in source["controls"]:
            item["matched_reference"] = adapt.digest(item["states"]) == source["controls"][v]
            if v == "live":
                item["matched_reference"] &= adapt.digest(item["terminal"]) == source["terminal"]
        return item

    mark("isolate-rollouts")
    with ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(rollout, GROUPS[grid[:-2]]))
    mark("isolate-video")
    count = compose(build, plate, results)
    with (run/"trajectory.csv").open("w", newline="") as stream, (run/"validation.csv").open("w", newline="") as table:
        trajectory = csv.DictWriter(stream, fieldnames=["case", *paths.HEADER])
        trajectory.writeheader()
        cols = ["case", "seed", "offset_um", "factor", "requests", "guard_pair", "slide_stop", "samples",
                *replan.LOADS, *policy.FIELDS]
        scores = csv.DictWriter(table, fieldnames=cols, extrasaction="ignore")
        scores.writeheader()
        for item in results:
            trajectory.writerows(dict(row, case=item["case"]) for row in item.pop("trace"))
            scores.writerow(item)
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, controller="primed", split=adapt.digest(source["pins"]),
                    grid=grid, nodes=96, window=4, chunk=16, horizon=8, fps=30, after_first=factor,
                    progressive=True, recording=RECORDING, offset_um=25, axis="x", live=False, tape_sha256=source["sha256"])
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment="isolate", protocol=protocol, results=results,
        frames=sum(r["frames"] for r in results), video_frames=count, steps=sum(int(r["steps"]) for r in results),
        duration_s=sum(r["elapsed_s"] for r in results), timestep_s=6.25e-6/factor, replay_identical=True,
        mujoco_version=results[0]["mujoco_version"], passed=False))
