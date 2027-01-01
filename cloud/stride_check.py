"""Compare the midpoint tape with a measured start and a stride frozen per plate."""

import hashlib
import json
import math
import re
import subprocess

from cloud import collection, corpus, ten


def _training_pairs(root, plate, pins):
    """Read the same five training episodes per plate as the adapter."""
    if plate not in ten.PLATES:
        raise ValueError("Expected a development plate")
    ten.validate(pins)
    src, = [s for s in pins["sources"] if s["plate"] == plate and s["experiment"] == "pilot"]
    session = src["session"]
    if not re.fullmatch("art_[a-f0-9]{32}", session):
        raise ValueError("Unexpected pilot session")
    base = root/"datasets"/session
    metadata = base/"manifest.json"
    if base.is_symlink() or metadata.is_symlink() or collection._hash(metadata) != src["sha256"]:
        raise ValueError("Changed training manifest")
    manifest = json.loads(metadata.read_bytes())
    expected = [(session, f"train{i}") for i in range(1, 7)]
    if (manifest["plate"] != plate or manifest["experiment"] != "pilot" or manifest["session"] != session
            or manifest["source_commit"] != src["source_commit"]
            or corpus.select([manifest], "train", both_plates=False) != expected):
        raise ValueError("Unexpected training inventory")

    pairs = bytearray()
    for rec in manifest["episodes"][:5]:
        mode = rec["mode"]
        name = mode+"/native/transitions.csv"
        path = base/name
        if (any(p.is_symlink() for p in (base/mode, path.parent, path))
                or collection._hash(path) != manifest["files"][name]["sha256"]):
            raise ValueError("Changed training transitions")
        rows = collection._read(path)
        commands = [collection._vector(row, "command") for row in rows]
        tape = b"".join(collection.JOINTS.pack(*q) for q in commands)
        if (len(rows) != collection.STEPS or [int(row["frame"]) for row in rows[:2]] != [0, 1]
                or hashlib.sha256(tape).hexdigest() != rec["commands_sha256"]):
            raise ValueError("Changed training targets")
        for q in commands[:2]:
            pairs.extend(collection.JOINTS.pack(*q[:6], 0, *q[7:13], 0))
    return bytes(pairs)


def audit(build, root, plate, pins, state, applied):
    """Count 64 preview rows, 28 distinct time indices and 16 executed targets."""
    if (len(state) != 14 or not all(map(math.isfinite, state))
            or not isinstance(applied, bytes) or len(applied) != 64*collection.JOINTS.size):
        raise ValueError("Expected measured joints and four fixed previews")
    pairs = _training_pairs(root, plate, pins)
    request = pairs + collection.JOINTS.pack(*state) + applied
    proc = subprocess.run([build/"oring_stride_check"], input=request, capture_output=True, check=True, timeout=10)
    result = json.loads(proc.stdout)
    knots, unique, targets = (result[k] for k in ("changed_knots", "changed_unique_knots", "changed_targets"))
    peak = result["max_joint_delta_rad"]
    if (not 0 <= targets <= min(16, unique) or not unique <= min(28, knots) or knots > min(64, 4*unique)
            or not math.isfinite(peak) or peak < 0 or not knots and peak):
        raise ValueError("Inconsistent stride comparison")
    return dict(result, method="training_median", training_pairs=5, chunks=4, matched=knots == 0,
                calibration_sha256=hashlib.sha256(pairs).hexdigest())


def verify_measured(build, root, plate, pins, state, applied, pairs):
    """Require every emitted preview to match the training-only reconstruction."""
    width = collection.JOINTS.size
    if (not isinstance(pairs, bytes) or len(pairs) != 10*width
            or not isinstance(applied, bytes) or len(applied) not in (16*width, 32*width, 48*width, 64*width)):
        raise ValueError("Expected five training pairs and one to four measured previews")
    chunks = len(applied)//(16*width)
    # Even the first preview includes the terminal hold. For an early stop,
    # complete only the checker input by shifting four rows and copying the
    # last held row. The native checker independently predicts all 64 rows.
    check = applied
    for _ in range(chunks, 4):
        check += check[-12*width:] + check[-width:]*4
    result = audit(build, root, plate, pins, state, check)
    if result["calibration_sha256"] != hashlib.sha256(pairs).hexdigest():
        raise ValueError("Measured run used different training pairs")
    if not result["matched"]:
        raise ValueError("Measured targets differ from native reconstruction")
    return dict(result, chunks=chunks, partial=chunks < 4)
