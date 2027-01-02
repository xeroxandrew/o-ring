"""Cross only the right clip between fixed and recorded approaches at −25 µm."""

from concurrent.futures import ThreadPoolExecutor
import hashlib
import math
from pathlib import Path

from cloud import adapt, collection, offset, pi05, replan, retention_score, validation
from cloud.receiver_video import TITLES, compose, render_report
from cloud.scene import make_station


REFERENCES = {("A", "valid1"): "hook-a-56d8f3baaca5", ("A", "valid2"): "hook-a-c53c04831ddf",
              ("B", "valid1"): "hook-b-eb5003960f79"}
VARIANTS = ("fixed", "clip", "arms", "recorded")
SEAT = 4*replan.CHUNK
WIDTH = collection.JOINTS.size


def valid_grid(plate, grid):
    return (plate, grid) in REFERENCES


def _seed(plate, grid):
    case, = [c for c, _ in validation.cases(plate)[::2] if c["mode"] == grid]
    return case["seed"]


def source(plate, grid, pins, lookup, volume):
    """Send just the two approaches. C++ reconstructs the lift from the seated joints."""
    if not valid_grid(plate, grid):
        raise ValueError("Unknown receiver start")
    seed = _seed(plate, grid)
    key = REFERENCES[plate, grid]
    doc = replan.bounded.contact._report(key, lookup, volume)
    p = doc["protocol"]
    if (doc["experiment"] != "adjust" or doc["plate"] != plate or not doc["replay_identical"]
            or p["grid"] != grid or p["split"] != adapt.digest(pins) or p["controller"] != "primed"
            or p["picker_schedule"] != "fixed" or p["compiler_flag"] != pi05.FIXED_KERNELS or not p["progressive"]
            or (p["nodes"], p["chunk"], p["window"], p["after_first"], p["horizon"]) != (96, 16, 4, 16, 28)
            or p["axis"] != "x" or p["fixed_strides"] != 1.775 or p["lift_m"] != .0015):
        raise ValueError("Changed comparison protocol")
    pair = [r for r in doc["results"] if r["offset_um"] == -25]
    fixed, recorded = pair
    if (fixed["variant"] != "fixed" or recorded["variant"] != "live" or not fixed["matched_reference"]
            or not recorded["matched_first"] or not recorded["matched_reset"]
            or fixed["reset_rgb"] != recorded["reset_rgb"] or fixed["scene"] != recorded["scene"]
            or fixed["states"][0][5:19] != recorded["states"][0][5:19]
            or any(r["mode"] != grid or r["seed"] != seed or r["plate"] != plate or r["outcome"] != "prefix"
                   or r["steps"] != 2389328 or not r["lift"]["passed"] or abs(r["measured_um"]+25) >= 1e-8
                   for r in pair)):
        raise ValueError("Unmatched receiver pair")
    a, b = [bytes.fromhex(r["applied"]) for r in pair]
    if len(a) != 7*replan.CHUNK or a[SEAT:] != b[SEAT:]:
        raise ValueError("Different reference lifts")
    tape = a[:SEAT]+b[:SEAT]
    return dict(experiment="receiver", controller="primed", grid=grid, recording=key, seed=seed, pins=pins,
                state=fixed["states"][0][5:19], tape=tape, sha256=hashlib.sha256(tape).hexdigest(),
                lift_sha256=hashlib.sha256(a[SEAT:]).hexdigest(),
                controls=dict(fixed=offset._reference(fixed), recorded=offset._reference(recorded)))


def check_source(plate, src):
    grid, tape = src["grid"], src["tape"]
    if (not valid_grid(plate, grid) or src["recording"] != REFERENCES[plate, grid]
            or src["experiment"] != "receiver" or src["controller"] != "primed" or src["seed"] != _seed(plate, grid)
            or set(src["controls"]) != {"fixed", "recorded"} or len(src["state"]) != 14
            or len(tape) != 2*SEAT or hashlib.sha256(tape).hexdigest() != src["sha256"]):
        raise ValueError("Unverified receiver inputs")
    a, b = [list(collection.JOINTS.iter_unpack(buf)) for buf in (tape[:SEAT], tape[SEAT:])]
    if (any(not math.isfinite(x) for q in a+b for x in q) or any(p[6] != q[6] for p, q in zip(a, b))
            or any(p[:13] != q[:13] for p, q in zip(a[:2], b[:2]))
            or all(p[13] == q[13] for p, q in zip(a, b))):
        raise ValueError("Expected equal picker schedules and distinct receiver commands")


def _audit(src, variant, tape):
    """Verify each channel of each complete chunk, including unused previews."""
    if variant not in VARIANTS or len(tape) not in range(replan.CHUNK, 8*replan.CHUNK, replan.CHUNK):
        raise ValueError("Invalid receiver replay")
    fixed, recorded = src["tape"][:SEAT], src["tape"][SEAT:]
    arms = recorded if variant in ("arms", "recorded") else fixed
    clip = recorded if variant in ("clip", "recorded") else fixed
    for i in range(0, min(len(tape), SEAT), WIDTH):
        end = i+WIDTH
        if tape[i:end-4] != arms[i:end-4] or tape[end-4:end] != clip[end-4:end]:
            raise ValueError("Receiver swap altered another command")
    if len(tape) > SEAT:
        replan._check_lift_targets(tape)
    if len(tape) == 7*replan.CHUNK and hashlib.sha256(tape[SEAT:]).hexdigest() != src["lift_sha256"]:
        raise ValueError("Receiver swap altered the lift")


def evaluate(build, run, plate, source, execute, mark, *, remaining):
    check_source(plate, source)
    grid, seed = source["grid"], source["seed"]
    mark("receiver-fixture")
    fixture, scene, inputs = build/"ring.xml", build/"station.xml", build/"pair.bin"
    execute(build/"oring_fixture", plate, "96", "0.00000625", fixture)
    make_station(Path("/opt/yam"), scene, fixture, clip=True, flexible=True, capture=True, opposed=True)
    inputs.write_bytes(source["tape"])

    def rollout(v):
        out, frames = build/v/"out", build/v/"frames"
        out.mkdir(parents=True)
        frames.mkdir()
        cmd = ["timeout", "--kill-after=2s", str(remaining()), build/"oring_policy", scene, out, frames, plate,
               "refined", "4", str(seed), "--receiver", grid, v, inputs]
        tape, chunks = replan._fixed_run(cmd, out)
        _audit(source, v, tape)
        item, meta, _ = replan._read_rollout(out, tape, chunks, chunks, 28, case=v, variant=v, plate=plate, grid=grid,
                                             mode=grid, nodes=96, seed=seed, offset_um=-25, title=TITLES[v],
                                             requests=0, live=False)
        dx = float((out/"plate_um.txt").read_text())
        if not abs(dx+25) < 1e-8 or item["states"][0][5:19] != source["state"]:
            raise ValueError("Different receiver reset")
        item.update(applied=tape.hex(), scene=meta, measured_um=dx, lift=retention_score.read(out/"lift.csv", item))
        if v in source["controls"]:
            item["matched_reference"] = offset._reference(item) == source["controls"][v]
        return item

    mark("receiver-rollouts")
    with ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(rollout, VARIANTS))
    if any(r["scene"] != results[0]["scene"] for r in results):
        raise ValueError("Different receiver scenes")
    mark("receiver-video")
    count = compose(build, plate, results)
    offset._write_tables(run, results)
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, controller="primed", split=adapt.digest(source["pins"]),
                    grid=grid, nodes=96, window=4, chunk=16, horizon=28, fps=30, after_first=16, progressive=True,
                    recording=source["recording"], offset_um=-25, axis="x", live=False, model_input=False,
                    picker_schedule="fixed", tape_sha256=source["sha256"], lift_m=.0015, hold_frame=24)
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment="receiver", protocol=protocol, results=results,
        frames=sum(r["frames"] for r in results), video_frames=count, steps=sum(int(r["steps"]) for r in results),
        duration_s=sum(r["elapsed_s"] for r in results), timestep_s=retention_score.DT, replay_identical=True,
        mujoco_version=results[0]["mujoco_version"], passed=False))
