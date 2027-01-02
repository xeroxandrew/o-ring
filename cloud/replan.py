"""Compare fixed approaches, saved replies and live replans at the same starts."""

from concurrent.futures import ThreadPoolExecutor
import csv
from html import escape
import json
import math
from pathlib import Path
import struct
import subprocess

from cloud import adapt, bounded, collection, handoff, paired, path_reference, paths, pi05, policy, validation
from cloud.scene import make_station
from cloud.station_report import _policy, player


RECORDINGS = {"A": "hook-a-5aca65bd141d", "B": "hook-b-b5a19f6f7ee5"}
FOURTH = "hook-b-f490e9911a77"
SEATED = {"A": "hook-a-764e6b543163", "B": "hook-b-167c3ba53b87"}
REPEATED = {"A": "hook-a-3b4a0c9dfffe", "B": "hook-b-d5cdaa33644c"}
MIDPOINT = {("A", "valid1"): "hook-a-ed26ce064f5b", ("A", "valid2"): "hook-a-bf5156882a14",
            ("B", "valid1"): "hook-b-2f82c602407a"}
SWAPS = ("base", "arms", "clips", "both")
SEATS = {"A1": ("hook-a-69f049411f3f", "hook-a-6c4270987c11"),
         "A2": ("hook-a-e06ffa561fe5", "hook-a-ef619be27f94"),
         "B1": ("hook-b-ab644e1209d8", "hook-b-89441816a940")}
MEASURED = "hook-ab-55cea9c8b177"
LIFTS = {"core": {"midpoint": ("fixed", "base"), "first": ("repeat", "base"),
                  "recorded": ("fixed", "both"), "calibrated": ("measured", "measured")},
         "mix": {"move_fixed": ("fixed", "arms"), "grip_fixed": ("fixed", "clips"),
                 "move_first": ("repeat", "arms"), "grip_first": ("repeat", "clips")}}
ISOLATE = ("tangent", "fresh", "carry", "raw")
CORRECTIONS = ("axis", "tube")
CLIP = ("axis", "edge", "cap", "joint")
SEATING = ("reach", "seat")
RATES = {"slow": 1.70, "fixed": 1.775, "fast": 1.85, "dense": 1.775}
TITLES = {"tangent": "Carry + stride", "fresh": "Stride only", "carry": "Carry only", "raw": "Neither",
          "axis": "Along axis", "tube": "Bounded drift", "script": "Script",
          "base": "Baseline", "arms": "π0.5 arms", "clips": "π0.5 clips", "both": "π0.5 both",
          "edge": "Carry right clip", "cap": "Cap right clip", "joint": "Carry + cap",
          "reach": "Depth limit", "seat": "Depth + grip",
          "midpoint": "Fixed speed", "first": "Repeat first", "recorded": "Recorded π0.5",
          "calibrated": "Measured start", "move_fixed": "π0.5 arms + fixed clips",
          "grip_fixed": "Fixed arms + π0.5 clips", "move_first": "π0.5 arms + first clips",
          "grip_first": "First arms + π0.5 clips",
          "mesh": "144 nodes, saved replies", "repeat": "96 nodes, first reply only",
          **{v: f"{rate:g} strides · {144 if v == 'dense' else 96} nodes" for v, rate in RATES.items()}}
LOADS = ("left_longest_s", "left_final_s", "both_longest_s", "both_final_s")
WIDTH = collection.JOINTS.size
CHUNK = handoff.CHUNK_BYTES


def valid_grid(plate, experiment, grid):
    if experiment == "cross" and grid == "measured":
        return plate == "AB"
    if plate not in RECORDINGS:
        return False
    if experiment == "retention":
        return any(grid == group+k[1] for k in SEATS if k[0] == plate for group in LIFTS)
    if experiment == "cross":
        return any(grid == base+mode[-1] for base in ("fixed", "repeat") for mode, _ in bounded._cases(plate))
    if experiment == "speed":
        return any(mode == grid for mode, _ in bounded._cases(plate))
    if experiment == "steer":
        return grid in (*CORRECTIONS, *SEATING)
    return experiment == "replan" and (grid in ("isolate1", "compare", "fit", "refine") or plate == "A" and grid == "isolate2"
                                       or plate == "B" and grid == "clip")


def _plan(plate, experiment, grid):
    if not valid_grid(plate, experiment, grid):
        raise ValueError("Unknown replan comparison")
    if grid == "measured":
        return [(mode, p, "measured") for p, mode, _ in bounded.contact.CASES]
    if experiment == "retention":
        return [("valid"+grid[-1], grid[:-1], v) for v in LIFTS[grid[:-1]]]
    if experiment == "cross":
        return [("valid"+grid[-1], grid[:-1], v) for v in SWAPS]
    if experiment == "speed":
        # One start per worker keeps the four rates and mesh controls together.
        return [(grid, "fixed-speed", v) for v in RATES]
    cases = bounded._cases(plate)
    if grid.startswith("isolate"):
        cases = [c for c in cases if c[0] == "valid"+grid[-1]]
        variants = ISOLATE
    elif grid in ("clip", "fit"):
        variants = CLIP if grid == "clip" else SEATING
    elif grid == "refine":
        variants = ("mesh", "repeat")
    else:
        variants = ("script", grid) if experiment == "steer" else CORRECTIONS
    return [(mode, label, variant) for mode, label in cases for variant in variants]


def _control_digest(item):
    return adapt.digest({k: item[k] for k in ("outcome", "steps", "states", "terminal", "overlap_m", *LOADS)})


def _lift_inputs(plate, grid):
    mode, group, _ = _plan(plate, "retention", grid)[0]
    case, = [c for c, _ in validation.cases(plate)[::2] if c["mode"] == mode]
    keys = dict(zip(("fixed", "repeat"), SEATS[plate+grid[-1]], strict=True))
    if group == "core":
        keys["measured"] = MEASURED
    return mode, group, case["seed"], keys


def retention_source(plate, grid, pins, lookup, volume):
    """Replay each seated approach from reset, including all unused preview rows."""
    mode, group, seed, keys = _lift_inputs(plate, grid)
    rows = {}
    for baseline, key in keys.items():
        report = bounded.contact._report(key, lookup, volume)
        p = report["protocol"]
        measured = baseline == "measured"
        if (report["experiment"] != "cross" or report["plate"] != ("AB" if measured else plate)
                or p["grid"] != ("measured" if measured else baseline+grid[-1])
                or p["split"] != adapt.digest(pins) or p["live"] or p["model_input"] or not p["progressive"]
                or (p["nodes"], p["window"], p["chunk"], p["horizon"], p["after_first"]) != (96, 4, 16, 16, 16)):
            raise ValueError("Changed seating protocol")
        for v in ("measured",) if measured else SWAPS:
            r, = [s for s in report["results"] if (s["plate"], s["mode"], s["variant"]) == (plate, mode, v)]
            if (r["seed"] != seed or r["nodes"] != 96 or r["requests"] or r["steps"] != 1365328
                    or r["outcome"] != "prefix" or r["dt_s"] != 6.25e-6/16 or len(r["states"]) != 16
                    or not r["both_final_s"] > 0 or measured and not r["stride_check"]["matched"]):
                raise ValueError("Incomplete seating control")
            rows[baseline, v] = r
    a, b = rows["fixed", "both"], rows["repeat", "both"]
    if (a["applied"] != b["applied"] or _control_digest(a) != _control_digest(b)
            or any(r["states"][0][5:19] != a["states"][0][5:19] for r in rows.values())):
        raise ValueError("Different starting joints or recorded controls")
    starts = {}
    for variant, origin in LIFTS[group].items():
        r = rows[origin]
        starts[variant] = dict(label=group, seed=seed, prefix=bytes.fromhex(r["applied"]),
                               expected=adapt.digest(r["states"]))
    source = dict(pins=pins, controller="primed", experiment="retention", grid=grid,
                  recordings=list(keys.values()), starts=starts)
    check_retention(plate, source)
    return source


def check_retention(plate, source):
    _, group, seed, keys = _lift_inputs(plate, source["grid"])
    if (source["experiment"] != "retention" or source["controller"] != "primed"
            or source["recordings"] != list(keys.values()) or source["starts"].keys() != LIFTS[group].keys()):
        raise ValueError("Unexpected seating sources")
    for pin in source["starts"].values():
        prefix = pin["prefix"]
        if (pin["label"] != group or pin["seed"] != seed or len(pin["expected"]) != 64
                or not isinstance(prefix, bytes) or len(prefix) != 4*CHUNK):
            raise ValueError("Unexpected seating input")
        last = list(collection.JOINTS.iter_unpack(prefix[-CHUNK:]))
        if last[3][6] or last[3][13] or last[1:7] != [last[3]]*6:
            raise ValueError("Expected a stationary seat with both clips closed")


def _verify_lift(item, pin, tape):
    if (not tape.startswith(pin["prefix"]) or len(tape) not in (5*CHUNK, 6*CHUNK, 7*CHUNK)
            or adapt.digest(item["states"][:16]) != pin["expected"]):
        raise ValueError("Lift changed the seated approach")
    _check_lift_targets(tape)
    item.update(requests=0, applied=tape.hex())


def _check_lift_targets(tape):
    seat = collection.JOINTS.unpack_from(tape, 3*CHUNK+3*WIDTH)
    for offset in range(4*CHUNK, len(tape), CHUNK):
        chunk = list(collection.JOINTS.iter_unpack(tape[offset:offset+CHUNK]))
        if offset == 4*CHUNK:
            if chunk[:3] != [seat]*3 or chunk[3] == seat or chunk[6:] != [chunk[6]]*10 or chunk[6] == seat:
                raise ValueError("Changed lift timing")
        elif tape[offset:offset+12*WIDTH] != tape[offset-12*WIDTH:offset] or chunk[-4:] != [chunk[-5]]*4:
            raise ValueError("Changed lift preview")
        if any(q[0] != seat[0] or q[4:] != seat[4:] or not all(map(math.isfinite, q)) for q in chunk):
            raise ValueError("Changed receiver, wrist or clips")


def cross_source(plate, grid, pins, lookup, volume):
    """Transport the applied chunks, including the preview visible at each update."""
    if grid == "measured":
        source = dict(pins=pins, experiment="cross", grid=grid, controller="primed")
        check_cross(plate, source)
        return source
    mode, baseline, _ = _plan(plate, "cross", grid)[0]
    label = dict(bounded._cases(plate))[mode]
    case, = [c for c, _ in validation.cases(plate)[::2] if c["mode"] == mode]
    origin = MIDPOINT[plate, mode] if baseline == "fixed" else REPEATED[plate]

    def reference(key, experiment, selection, variant):
        report = bounded.contact._report(key, lookup, volume)
        p = report["protocol"]
        r, = [s for s in report["results"] if s["mode"] == mode and s["variant"] == variant]
        if (report["plate"] != plate or report["experiment"] != experiment or p["grid"] != selection
                or p["split"] != adapt.digest(pins) or not p["progressive"] or p["live"] != (variant == "seat")
                or (p["window"], p["chunk"], p["horizon"], p["after_first"]) != (4, 16, 16, 16)
                or r.get("nodes", p["nodes"]) != 96 or r["plate"] != plate or r["seed"] != case["seed"]
                or r["label"] != ("fixed-speed" if variant == "fixed" else label)
                or r["outcome"] != "prefix" or r["frames"] != 16 or r["steps"] != 1365328
                or r["dt_s"] != 6.25e-6/16 or len(bytes.fromhex(r["applied"])) != 4*CHUNK):
            raise ValueError("Unmatched seating recording")
        return r, p

    live, p = reference(SEATED[plate], "steer", "seat", "seat")
    if p["recording"] != RECORDINGS[plate] or len(live["calls"]) != 4 or live["replan_count"] != 3:
        raise ValueError("Missing live predictions")
    if baseline == "fixed":
        # B1 ran before the split into one numbered start per worker.
        base, q = reference(origin, "speed", "speed" if plate == "B" else mode, baseline)
        if q["model_input"] is not False or base["requests"] or base["strides_per_target"] != 1.775:
            raise ValueError("Expected the fixed midpoint")
    else:
        base, q = reference(origin, "replan", "refine", baseline)
        if (q["recording"] != SEATED[plate] or q["adapters"] != p["adapters"]
                or base["raw"] != live["raw"][:1]*4 or base["applied"][:2*CHUNK] != live["applied"][:2*CHUNK]):
            raise ValueError("Expected repeated first reply")
    state = live["states"][0][5:19]
    if state != base["states"][0][5:19]:
        raise ValueError("Different initial joint states")
    pin = dict(label=baseline, seed=case["seed"], state=state,
               prefix=bytes.fromhex(base["applied"]+live["applied"]),
               controls=dict(base=_control_digest(base), both=_control_digest(live)))
    source = dict(pins=pins, experiment="cross", grid=grid, controller="primed",
                  recordings=[origin, SEATED[plate]], starts={mode: pin})
    check_cross(plate, source)
    return source


def check_cross(plate, source):
    if source["grid"] == "measured":
        if (plate != "AB" or source["experiment"] != "cross" or source["controller"] != "primed"
                or source.keys() != {"experiment", "controller", "pins", "grid"}):
            raise ValueError("Expected only the pilot index for the measured start")
        return
    mode, baseline, _ = _plan(plate, "cross", source["grid"])[0]
    origin = MIDPOINT[plate, mode] if baseline == "fixed" else REPEATED[plate]
    pin = source["starts"][mode]
    if (source["experiment"] != "cross" or source["controller"] != "primed"
            or source["recordings"] != [origin, SEATED[plate]] or set(source["starts"]) != {mode}
            or pin["label"] != baseline or len(pin["prefix"]) != 8*CHUNK or len(pin["state"]) != 14
            or set(pin["controls"]) != {"base", "both"}):
        raise ValueError("Unexpected arm and clip sources")


def _verify_cross(item, pin, tape):
    variant = item["variant"]
    if (variant not in SWAPS or not tape or len(tape) > 4*CHUNK or len(tape) % CHUNK
            or item["states"][0][5:19] != pin["state"]):
        raise ValueError("Unexpected replay start or length")
    # Check both clips and all twelve arm channels, including unused preview knots.
    for offset in range(0, WIDTH, 4):
        use_live = variant in ("both", "clips" if offset//4 in (6, 13) else "arms")
        start = 4*CHUNK if use_live else 0
        ref = pin["prefix"][start:start+len(tape)]
        if any(tape[k::WIDTH] != ref[k::WIDTH] for k in range(offset, offset+4)):
            raise ValueError("Changed arm or clip command")
    if variant in pin["controls"] and _control_digest(item) != pin["controls"][variant]:
        raise ValueError("Seat control did not reproduce")
    if variant == "base":
        item["title"] = "Fixed speed" if pin["label"] == "fixed" else "Repeat first"
    item.update(baseline=pin["label"], requests=0, applied=tape.hex())


def source(plate, replay, lookup, volume, experiment, grid):
    """Use only measured predictions from the selected branch of the live test."""
    plan = _plan(plate, experiment, grid)
    data = bounded.source(plate, replay, lookup, volume)
    previous = bounded.contact._report(RECORDINGS[plate], lookup, volume)
    p = previous["protocol"]
    if (previous["experiment"] != "bounded" or previous["plate"] != plate or p["reference"] != bounded.REFERENCE
            or not p["progressive"] or p["window"] != 4 or p["after_first"] != 16 or p["nodes"] != 96
            or p["adapters"] != [data[k]["adapter"] for k in ("parent", "summary")]
            or p["split"] != adapt.digest(data["pins"]) or p["weights"] != pi05.REVISION or p["openpi"] != pi05.OPENPI):
        raise ValueError("Changed bounded comparison")
    for mode in {c[0] for c in plan}:
        pin = data["starts"][mode]
        r, = [r for r in previous["results"] if r["mode"] == mode and r["variant"] == "tangent"]
        applied = bytes.fromhex(r["applied"])
        if (r["label"] != pin["label"] or r["outcome"] != "plate_clearance" or len(r["raw"]) != 3
                or len(applied) != 3*CHUNK or len(r["calls"]) != 3 or r["replan_count"] != 2
                or adapt.digest(r["calls"][0]) != pin["first_call"]
                or adapt.digest(r["states"][:4]) != pin["tangent"]["states"]
                or bounded.contact._digest(applied[:CHUNK]) != pin["tangent"]["initial_sha256"]):
            raise ValueError("Unverified predictions")
        prior = None
        for j, raw in enumerate(r["raw"]):
            chunk = applied[j*CHUNK:(j+1)*CHUNK]
            bounded._audit("tangent", chunk, bytes.fromhex(raw), pin["prefix"], prior)
            prior = chunk
        pin.update(saved=r["raw"], noise=[c["noise"] for c in r["calls"]], observation=r["calls"][0]["observation"],
                   state=r["states"][0][5:19], expected=adapt.digest(r["states"]), applied=r["applied"],
                   steps=r["steps"], terminal=r["terminal"], seed=r["seed"])
    recording = RECORDINGS[plate]
    if plate == "B" and grid in ("clip", "fit"):
        # Only this live branch reached frame 12. Never fill a missing reply.
        recording = FOURTH
        old = bounded.contact._report(recording, lookup, volume)
        p = old["protocol"]
        r, = [v for v in old["results"] if v["variant"] == "axis"]
        pin = data["starts"]["valid1"]
        if (old["experiment"] != "steer" or old["plate"] != plate or r["seed"] != pin["seed"]
                or p["recording"] != RECORDINGS[plate] or p["adapters"] != previous["protocol"]["adapters"]
                or p["grid"] != "axis" or not p["live"] or p["horizon"] != 16
                or r["steps"] != 1034981 or r["outcome"] != "plate_clearance"
                or r["raw"][0] != pin["saved"][0] or len(r["raw"]) != 4 or len(r["calls"]) != 4):
            raise ValueError("Missing live B1 control")
        pin.update(saved=r["raw"], expected=adapt.digest(r["states"]), applied=r["applied"],
                   steps=r["steps"], terminal=r["terminal"], before=adapt.digest(r["states"][:12]))
    if grid == "refine":
        recording = SEATED[plate]
        live = bounded.contact._report(recording, lookup, volume)
        p = live["protocol"]
        if (live["experiment"] != "steer" or live["plate"] != plate or p["grid"] != "seat" or not p["live"]
                or p["recording"] != RECORDINGS[plate] or p["adapters"] != previous["protocol"]["adapters"]
                or p["after_first"] != 16 or p["nodes"] != 96 or not p["progressive"] or p["horizon"] != 16):
            raise ValueError("Expected live seating reference")
        for mode, pin in data["starts"].items():
            item, = [r for r in live["results"] if r["variant"] == "seat" and r["mode"] == mode]
            if (item["steps"] != 1365328 or item["outcome"] != "prefix" or item["seed"] != pin["seed"]
                    or item["raw"][0] != pin["saved"][0] or len(item["raw"]) != 4
                    or len(item["calls"]) != 4 or adapt.digest(item["calls"][0]) != pin["first_call"]
                    or len(bytes.fromhex(item["applied"])) != 4*CHUNK):
                raise ValueError("Incomplete live command history")
            pin.update(saved=item["raw"], applied=item["applied"])
    return dict(data, grid=grid, experiment=experiment, recording=recording)


class _Recorded:
    """Feed archived predictions over the same camera and state interface as live inference."""

    def __init__(self, pin):
        self.pin = pin

    def reset(self, seed):
        if seed != self.pin["seed"]:
            raise ValueError("Changed placement seed")
        self.trace = []

    def infer(self, images, state, prompt):
        import numpy as np

        j = len(self.trace)
        if j >= len(self.pin["saved"]) or prompt != policy.PROMPTS["ring"]:
            raise ValueError("Exhausted archived predictions")
        obs = pi05._digest(*images, state, prompt.encode("utf8"))
        # Refining the ring changes the rendered surface. All other starts
        # retain the original camera and joint hash.
        if j == 0 and self.pin["observation"] is not None and obs != self.pin["observation"]:
            raise ValueError("Changed initial cameras or joint state")
        self.trace.append(obs)
        return np.frombuffer(bytes.fromhex(self.pin["saved"][j]), "<f4").reshape(16, 14)


def _audit(variant, frame, raw, applied, initial, previous, *, fixed_picker=False, fixed_receiver=False):
    """Check native selection, clips and projection geometry independently."""
    if variant in ("mesh", "repeat"):
        variant = "seat"
    if (variant not in (*ISOLATE, *CORRECTIONS, *CLIP, *SEATING) or len(raw) != CHUNK or len(applied) != CHUNK
            or len(initial) != 2*WIDTH or frame not in (0, 4, 8, 12)
            or (previous is None) != (frame == 0) or frame and len(previous) != CHUNK):
        raise ValueError("Invalid correction history")
    if variant == "tangent" or not frame and variant in ISOLATE:
        return bounded._audit("tangent", applied, raw, initial, previous)
    if variant == "raw":
        if applied != raw:
            raise ValueError("Changed unbounded replan")
        return
    carry = variant != "fresh"
    anchor = initial if not frame else previous[4*WIDTH:6*WIDTH]
    actual = list(collection.JOINTS.iter_unpack(applied))
    predicted = list(collection.JOINTS.iter_unpack(raw))
    start, second = collection.JOINTS.iter_unpack(initial)
    for arm in (0, 7):
        selection = slice(arm, arm+6)
        d = [b-a for a, b in zip(start[selection], second[selection])]
        stride = math.hypot(*d)
        for i, q in enumerate(actual):
            index = i*WIDTH+4*arm
            if variant in SEATING:
                fixed = fixed_picker if arm == 0 else fixed_receiver
                _check_seat(variant, previous, actual, predicted, i, arm, start, d, frame+i if fixed else None)
            elif frame == 12 and arm == 7 and variant in CLIP[1:]:
                opening = predicted[i][13]
                if i < 2 and variant in ("edge", "joint"):
                    opening = collection.JOINTS.unpack_from(previous, (4+i)*WIDTH)[13]
                if variant in ("cap", "joint"):
                    opening = min(opening, 280/380)
                if struct.pack("<f", opening) != applied[index+24:index+28]:
                    raise ValueError("Changed frame-12 intervention")
            elif applied[index+24:index+28] != raw[index+24:index+28]:
                raise ValueError("Modified clip prediction")
            if carry and i < 2 or variant == "carry":
                ref = anchor if i < 2 else raw
                if applied[index:index+24] != ref[index:index+24]:
                    raise ValueError("Changed carried or unlimited arm target")
                continue
            prev = (actual[i-1] if i else collection.JOINTS.unpack_from(previous, 3*WIDTH))[selection]
            point = predicted[i][selection]
            if variant in SEATING:
                continue
            if variant in CLIP:
                speed = sum((x-p)*s for x, p, s in zip(point, prev, d))/stride**2 if stride else 0
                expected = [p+min(1.1, max(.9, speed))*s for p, s in zip(prev, d)]
            else:
                center = [p+s for p, s in zip(prev, d)]
                expected = _project(point, center, stride/2)
                if variant == "tube":
                    line = [p+(frame+i)*s for p, s in zip(start[selection], d)]
                    expected = _project(expected, line, stride/8)
            if any(not math.isclose(x, y, rel_tol=6e-8, abs_tol=1e-14) for x, y in zip(q[selection], expected)):
                raise ValueError("Off-axis or unbounded arm target")


def _check_seat(variant, previous, actual, predicted, index, arm, start, stride, fixed_knot=None):
    """Check depth, free opening request and passive closure across a replan."""
    base = start[arm:arm+6]
    squared = sum(x*x for x in stride)
    goal = struct.pack("<6f", *(x+17.73*y for x, y in zip(base, stride)))

    def position(q):
        return sum((x-b)*d for x, b, d in zip(q[arm:arm+6], base, stride))/squared if squared else 0

    def seated(q):
        return squared and struct.pack("<6f", *q[arm:arm+6]) == goal

    def history(j):
        return actual[j] if j >= 0 else collection.JOINTS.unpack_from(previous, (4+j)*WIDTH)

    q, raw = actual[index], predicted[index]
    if index >= 2:
        prev = actual[index-1]
        speed = min(1.85, max(1.7, position(raw)-position(prev)))
        depth = 17.73 if seated(prev) else min(17.73, position(prev)+speed)
        if any(not math.isclose(x, b+depth*d, rel_tol=6e-8, abs_tol=1e-14)
               for x, b, d in zip(q[arm:arm+6], base, stride)):
            raise ValueError("Incorrect insertion depth")
    clip = arm+6
    opening = min(raw[clip], 280/380)
    if variant == "seat":
        u = min(1., max(0., position(q)/2.5))
        opening = max(opening, 260*u*u*(3-2*u)/380)
        if (index >= 2 or previous is not None) and seated(history(index-1)):
            opening = 0 if seated(history(index-2)) else history(index-1)[clip]/2
    if fixed_knot is not None:
        # The nominal fixed tape opens to 270 µm, halves at 12 and closes at 13.
        opening = (0 if fixed_knot == 0 or fixed_knot >= 13 else
                   95.04 if fixed_knot == 1 else 135 if fixed_knot == 12 else 270)/380
    if struct.pack("<f", opening) != struct.pack("<f", q[clip]):
        raise ValueError("Incorrect seating aperture")


def _project(point, center, radius):
    distance = math.dist(point, center)
    if distance <= radius:
        return point
    return [c+(p-c)*(radius/distance) for p, c in zip(point, center)]


def _verify(item, client, tape, pin):
    variant = item["variant"]
    if variant == "script":
        return
    n = len(client.trace)
    raw = client.replies if item["live"] else [bytes.fromhex(r) for r in pin["saved"][:n]]
    if (len(tape) != n*CHUNK or item["states"][0][5:19] != pin["state"] or len(raw) != n
            or raw[0].hex() != pin["saved"][0]):
        raise ValueError("Mismatched starting state or initial prediction")
    if item["live"]:
        if (adapt.digest(client.trace[0]) != pin["first_call"]
                or any(c["noise"] != noise for c, noise in zip(client.trace, pin["noise"]))
                or client.states != [row[5:19] for row in item["states"][::4]]
                or len(set(client.images)) != n or len({r["observation"] for r in client.trace}) != n
                or any(handoff._chunk_hash(r) != c["targets"] for r, c in zip(raw, client.trace))):
            raise ValueError("Unverified live feedback")
        item.update(calls=client.trace, camera_sha256=client.images, replan_count=n-1)
    if variant in ISOLATE and adapt.digest(item["states"][:4]) != pin["tangent"]["states"]:
        raise ValueError("Changed opening window")
    if variant == "mesh" and tape != bytes.fromhex(pin["applied"])[:len(tape)]:
        raise ValueError("Refinement changed the live commands")
    if variant == "repeat" and (len(set(raw)) != 1 or tape[:CHUNK] != bytes.fromhex(pin["applied"])[:CHUNK]):
        raise ValueError("Changed repeated prediction control")
    if "before" in pin and variant in CLIP and adapt.digest(item["states"][:12]) != pin["before"]:
        raise ValueError("Changed opening before clip intervention")
    if (variant == "tangent" or "before" in pin and variant == "axis") and (
                                 adapt.digest(item["states"]) != pin["expected"] or tape.hex() != pin["applied"]
                                 or item["terminal"] != pin["terminal"] or item["steps"] != pin["steps"]
                                 or item["outcome"] != "plate_clearance"):
        raise ValueError("Could not reproduce bounded stop")
    previous = None
    for j, b in enumerate(raw):
        chunk = tape[j*CHUNK:(j+1)*CHUNK]
        _audit(variant, j*4, b, chunk, pin["prefix"], previous)
        previous = chunk
    item.update(raw=[r.hex() for r in raw], applied=tape.hex(), requests=n)


def _script_pair(root, plate, pins, case):
    # Only the two arm poses reach the simulator. Clear even the scripted clips.
    script, _, rec = path_reference.reference(root, plate, pins, case)
    prefix = b"".join(collection.JOINTS.pack(*q[:6], 0, *q[7:13], 0) for q in script.targets[:2])
    return dict(label="fixed-speed", seed=case["seed"], prefix=prefix, scene=rec["scene"],
                state=script.states[0], commands_sha256=rec["commands_sha256"])


def _fixed_run(cmd, out):
    # No inference pipe. Count the native chunks for the shared trace checks.
    proc = subprocess.run(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=True)
    if proc.stdout:
        raise ValueError("Unexpected inference request")
    tape = (out/"targets.bin").read_bytes()
    return tape, range(0, len(tape), CHUNK)


def _verify_fixed(item, pin, tape, meta):
    if meta != pin["scene"] or item["states"][0][5:19] != pin["state"]:
        raise ValueError("Changed fixed-speed start")
    for offset in range(CHUNK, len(tape), CHUNK):
        if tape[offset:offset+12*WIDTH] != tape[offset-12*WIDTH:offset]:
            raise ValueError("Fixed-speed preview changed at a boundary")
    for q, start in zip(collection.JOINTS.iter_unpack(tape), collection.JOINTS.iter_unpack(pin["prefix"])):
        if q[:6] != start[:6] or q[7:13] != start[7:13]:
            raise ValueError("Changed first two arm targets")
    item.update(requests=0, applied=tape.hex(), commands_sha256=pin["commands_sha256"],
                strides_per_target=RATES[item["variant"]])


def _verify_mesh(results):
    for mode in {item["mode"] for item in results}:
        pairs = {item["variant"]: item["applied"] for item in results if item["mode"] == mode}
        # A guard may stop one mesh earlier. Compare every common chunk.
        a, b = pairs["fixed"], pairs["dense"]
        if not a or not b or not (a.startswith(b) or b.startswith(a)):
            raise ValueError("Mesh changed fixed-speed commands")


def _read_rollout(out, tape, trace, windows, horizon, *, substeps=16, **case):
    result, = csv.reader((out/"result.csv").read_text().splitlines())
    item = policy.check(result, windows, "refined", 4, after_first=substeps)
    states = [list(map(float, row)) for row in csv.reader((out/"states.csv").read_text().splitlines())]
    commands = handoff._commands(tape, len(trace), frames=max(horizon, handoff.FRAMES))
    validation._check_trace(states, commands, item, trace, after_first=substeps)
    loads = list(map(float, (out/"load.csv").read_text().split(",")))
    item.update(zip(LOADS, loads, strict=True))
    meta = json.loads((out/"scene.json").read_bytes())
    item.update(**case,
                horizon=horizon, states=states, frames=len(states), frame_starts_s=[s[1] for s in states],
                replan_count=0, guard_pair=(out/"pair.txt").read_text(), slide_stop=(out/"slide_stop.txt").read_text(),
                mujoco_version=meta["mujoco_version"])
    if (len(states) > horizon or item["success"] or item["deposited"] or item["dt_s"] != 6.25e-6/substeps
            or substeps not in ((16, 32) if horizon == 8 else (16,))
            or item["outcome"] in ("invalid_warning", "invalid_solver")
            or item["outcome"] == "prefix" and (len(states) != horizon or
                item["steps"] != substeps*round(horizon/(30*6.25e-6)))
            or (item["slide_stop"] != "none") != (item["outcome"] == "slide_limit")
            or not 0 <= loads[3] <= loads[1] <= loads[0] <= item["elapsed_s"]+1e-9
            or not loads[3] <= loads[2] <= loads[0] or bool(loads[0]) != bool(item["engaged"])):
        raise ValueError("Unexpected placement, load or horizon")
    trace = paths._path(out, item)
    item.update(trace=trace, samples=len(trace), terminal=trace[-1])
    return item, meta, commands


def evaluate(build, run, plate, source, execute, mark, *, remaining):
    from cloud import replan_video, retention_score
    experiment = source["experiment"]
    fixed = experiment == "speed"
    cross = experiment == "cross"
    lift = experiment == "retention"
    grid = source["grid"]
    measured = cross and grid == "measured"
    plan = _plan(plate, experiment, grid)
    live = experiment == "steer"
    if lift:
        horizon = 28
    else:
        horizon = 16 if fixed or cross or live or source["recording"] == FOURTH or grid == "refine" else 12
    root = Path("/artifacts")
    mark("replan-fixtures")
    scenes, placements = {}, {}
    meshes = [96, 144] if fixed or grid == "refine" else [96]
    for p in ("A", "B") if measured else (plate,):
        for nodes in meshes:
            fixture = build/f"ring-{p}-{nodes}.xml"
            scenes[p, nodes] = build/f"station-{p}-{nodes}.xml"
            execute(build/"oring_fixture", p, str(nodes), "0.00000625", fixture)
            make_station(Path("/opt/yam"), scenes[p, nodes], fixture, clip=True, flexible=True, capture=True, opposed=True)
        placements[p] = {c["mode"]: c for c, _ in validation.cases(p)[::2]}
    modes = {r[0] for r in plan}
    if measured:
        from cloud import stride_check
        pairs = {p: stride_check._training_pairs(root, p, source["pins"]) for p in placements}
        for p, data in pairs.items():
            (build/(p+".bin")).write_bytes(data)
    else:
        inputs = ({m: _script_pair(root, plate, source["pins"], placements[plate][m]) for m in modes}
                  if fixed else source["starts"])
        for key in inputs if lift else modes:
            (build/(key+".bin")).write_bytes(inputs[key]["prefix"])
    if cross and grid.startswith("fixed"):
        from cloud import stride_check
        pin = inputs[plan[0][0]]
        calibration = stride_check.audit(build, root, plate, source["pins"], pin["state"], pin["prefix"][:4*CHUNK])
    if live:
        starts = validation._starts(root, plate, source["pins"])
        models = paired.models(root, source["pins"], source["key"], source["summary"], mark,
                               source["parent"], source["prior_key"])

    def rollout(trial):
        mode, label, variant = trial
        p = label if measured else plate
        case = placements[p][mode]
        key = variant if lift else mode
        pin = None if measured else inputs[key]
        seed, name = case["seed"], (p+"-" if measured else "")+mode+"-"+variant
        if not measured and (pin["label"] != label or pin["seed"] != seed):
            raise ValueError("Unexpected replan case")
        out, frames = build/name/"out", build/name/"frames"
        out.mkdir(parents=True)
        frames.mkdir()
        nodes = 144 if variant in ("mesh", "dense") else 96
        if variant == "repeat":
            pin = dict(pin, saved=pin["saved"][:1]*4)
        elif variant == "mesh":
            pin = dict(pin, observation=None)
        flag = "--replan-full" if horizon == 16 and not live and not cross else "--"+experiment
        if measured:
            flag = "--measured"
        elif fixed:
            flag = "--fixed-speed"
        cmd = [build/"oring_policy", scenes[p, nodes], out, frames, p, "refined", "4", str(seed), flag, mode,
               "lift" if lift else "seat" if grid == "refine" else variant]
        if variant != "script":
            cmd.append(build/((p if measured else key)+".bin"))
        cmd = ["timeout", "--kill-after=2s", str(remaining()), *cmd]
        if fixed or cross or lift:
            tape, trace = _fixed_run(cmd, out)
            windows = trace
        else:
            if variant == "script":
                client, _, rec = path_reference.reference(root, plate, source["pins"], case)
                client.refine_after_first = True
            else:
                client = bounded._Live(models[label]) if live else _Recorded(pin)
            windows = policy.episode(cmd, client, "refined", seed, 4, lambda _: None)
            tape, trace = (out/"targets.bin").read_bytes(), client.trace
        title = f"Plate {p} · Start {mode[-1]}" if measured else TITLES[variant]
        item, meta, commands = _read_rollout(out, tape, trace, windows, horizon, case=name, plate=p, mode=mode,
                                             seed=seed, nodes=nodes, label=label, variant=variant, title=title, live=live)
        states = item["states"]
        if live and (meta != starts[mode]["scene"] or states[0][5:19] != starts[mode]["state"]):
            raise ValueError("Unexpected live placement")
        if variant == "script":
            if (rec["scene"] != meta or client.observation != starts[mode]["observation"]
                    or list(map(list, commands)) != client.targets[:len(commands)]):
                raise ValueError("Changed script")
            item["commands_sha256"] = rec["commands_sha256"]
        if measured:
            audit = stride_check.verify_measured(build, root, p, source["pins"], states[0][5:19], tape, pairs[p])
            item.update(requests=0, applied=tape.hex(), stride_check=audit)
        elif cross:
            _verify_cross(item, pin, tape)
        elif lift:
            _verify_lift(item, pin, tape)
            item["lift"] = retention_score.read(out/"lift.csv", item)
        elif fixed:
            _verify_fixed(item, pin, tape, meta)
        else:
            _verify(item, client, tape, pin)
        return item

    mark("replan-rollouts")
    with ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(rollout, plan))
    if fixed:
        _verify_mesh(results)
    mark("replan-video")
    count = replan_video.compose(build, plate, results)
    with (run/"trajectory.csv").open("w", newline="") as stream, (run/"validation.csv").open("w", newline="") as table:
        trajectory = csv.DictWriter(stream, fieldnames=["case", *paths.HEADER])
        trajectory.writeheader()
        cols = ["case", "seed", "variant", "guard_pair", "slide_stop", "replan_count", "samples", *LOADS, *policy.FIELDS]
        if lift:
            cols.extend("lift_"+k for k in retention_score.FIELDS)
        scores = csv.DictWriter(table, fieldnames=cols, extrasaction="ignore")
        scores.writeheader()
        for item in results:
            trajectory.writerows(dict(r, case=item["case"]) for r in item.pop("trace"))
            scores.writerow(dict(item, **{"lift_"+k: v for k, v in item.get("lift", {}).items()}))
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS,
                    controller="primed", split=adapt.digest(source["pins"]), grid=grid, live=live,
                    progressive=True, nodes=meshes if len(meshes) > 1 else 96,
                    learned_grippers=not fixed and grid not in ("clip", "fit", "refine", *SEATING),
                    clip_mode="speed" if fixed else grid,
                    horizon=horizon, fps=30, chunk=16, window=4, after_first=16)
    if measured:
        protocol.update(scripted_arm_targets=0, learned_grippers=False, model_input=False,
                        stride="training_median", strides_per_target=1.775)
    elif lift:
        protocol.update(recordings=source["recordings"], model_input=False, seating=LIFTS[grid[:-1]],
                        lift_m=.0015, start_frame=16, hold_frame=24, min_rise_m=.0005,
                        max_slip_m=.0001, min_hold_s=.100, clip_mode="closed_after_seating",
                        learned_grippers=[v for v, (base, part) in LIFTS[grid[:-1]].items()
                                          if base == "repeat" or part in ("both", "clips")],
                        learned_arms=[v for v, (base, part) in LIFTS[grid[:-1]].items()
                                      if base == "repeat" or part in ("both", "arms")])
    elif cross:
        protocol.update(recordings=source["recordings"], baseline=grid[:-1], model_input=False,
                        learned_grippers=["clips", "both"], learned_arms=["arms", "both"])
        if grid.startswith("fixed"):
            protocol["stride_check"] = calibration
    elif fixed:
        protocol.update(rates=RATES, scripted_arm_targets=2, model_input=False)
    else:
        protocol.update(weights=pi05.REVISION, openpi=pi05.OPENPI, recording=source["recording"],
                        adapters=[source[k]["adapter"] for k in ("parent", "summary")], prompt=policy.PROMPTS["ring"])
    collection._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment=experiment, protocol=protocol, results=results,
        frames=sum(r["frames"] for r in results), video_frames=count, steps=sum(int(r["steps"]) for r in results),
        duration_s=sum(r["elapsed_s"] for r in results), timestep_s=6.25e-6/16, replay_identical=True,
        mujoco_version=results[0]["mujoco_version"], passed=False))


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    rows = []
    extra = ""
    for r in data["results"]:
        t = r["terminal"]
        values = [r["mode"], r["title"], r["outcome"], f'{1000*r["elapsed_s"]:.4f}',
                  *(f'{1e6*t[s+"_margin_m"]:.5f}' for s in paths.SIDES), *(f'{1000*r[k]:.4f}' for k in LOADS)]
        if data["experiment"] == "retention":
            s = r["lift"]
            extra = ("<th>Peak (µm)</th><th>Held (µm)</th><th>Slip (µm)</th><th>Hold slip (µm)</th>"
                     "<th>Hold (ms)</th><th>Left loss step</th><th>Right loss step</th><th>Retained</th>")
            tracked = s["node"] >= 0
            held = tracked and s["hold_samples"]
            values.extend([f'{1e6*s["peak_m"]:.2f}' if tracked else "–", f'{1e6*s["held_m"]:.2f}' if held else "–",
                           f'{1e6*s["slip_m"]:.2f}' if s["cross_step"] >= 0 else "–",
                           f'{1e6*s["hold_slip_m"]:.2f}' if held else "–", f'{1000*s["hold_s"]:.2f}' if held else "–",
                           *(s[k] if s[k] >= 0 else "–" for k in ("left_loss_step", "right_loss_step")),
                           "yes" if s["passed"] else "no"])
        rows.append("<tr>"+"".join(f"<td>{escape(str(c))}</td>" for c in values)+"</tr>")
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    label = "Live feedback" if data["protocol"]["live"] else "Saved predictions"
    if data["experiment"] == "speed":
        label = "Fixed speed without model input"
    if data["experiment"] == "retention":
        label = "Picker lift and retention after seating"
    if data["experiment"] == "cross":
        label = ("Measured starting joints and a fixed stride" if data["protocol"]["grid"] == "measured"
                 else "Replayed arm and clip commands")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>{label}</title><style>body{{font:16px system-ui;max-width:1150px;margin:3em auto;color:#18384a}}
table{{border-collapse:collapse;width:100%}}td,th{{text-align:right;padding:7px;border-bottom:1px solid #ccc}}
</style><h1>{label} on plate {escape(data["plate"])}</h1>
<p>Each pad must exceed 0.1 µN. Durations are uninterrupted and exclude a failed solve.
A prefix ends after {data["protocol"]["horizon"]} commands. The views freeze at each stop.</p>
{player(run.name, tag)}<table><tr><th>Start</th><th>Controller</th><th>Stop</th><th>End (ms)</th>
<th>Left (µm)</th><th>Right (µm)</th><th>Longest left (ms)</th><th>End left (ms)</th>
<th>Longest both (ms)</th><th>End both (ms)</th>{extra}</tr>{"".join(rows)}</table></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
