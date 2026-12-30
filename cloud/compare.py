"""Compare two verified pi05repeat recordings without starting a worker."""

import contextlib
import hashlib
import json
import math
import os
import re
import struct
import sys

from cloud import artifacts, launch, pi05, policy, repeat


MODES = ("default", "fixed")
STAGES = ("raw_overhead", "raw_left", "raw_right", "raw_state", "prompt",
          "processed_overhead", "processed_left", "processed_right", "masks",
          "state", "tokens", "token_mask", "noise", "normalized", "targets")
CASES = [(plate, seed, task) for plate in "AB" for seed in (0, 1) for task in ("ring", "refined")]


def _validate_prediction(row):
    hashes, chunk = row["hashes"], row["actions"]
    if (type(row["repeat_equal"]) is not bool or type(row["warm_ms"]) not in (int, float)
            or not 0 < row["warm_ms"] < math.inf
            or set(hashes) != set(STAGES)
            or not all(re.fullmatch("[0-9a-f]{64}", h) for h in hashes.values())
            or hashes["prompt"] != hashlib.sha256(policy.PROMPTS["ring"].encode()).hexdigest()):
        raise ValueError("Invalid prediction metadata")
    if (not isinstance(chunk, list) or len(chunk) != 16
            or any(not isinstance(a, list) or len(a) != 14 for a in chunk)):
        raise ValueError("Wrong action shape")
    # Match pi05._digest for the float32 array returned to the simulator.
    flat = [x for action in chunk for x in action]
    if any(type(x) not in (float, int) or not math.isfinite(x) for x in flat):
        raise ValueError("Invalid target")
    packed = struct.pack("<224f", *flat)
    digest = hashlib.sha256(b'["float32","<f4",[16,14]]\n' + packed)
    if tuple(flat) != struct.unpack("<224f", packed) or digest.hexdigest() != hashes["targets"]:
        raise ValueError("Inconsistent target digest")


def _index(summary):
    p = summary["protocol"]
    if (summary["experiment"] != "pi05repeat" or summary["replay_identical"] is not True
            or p["weights"] != pi05.REVISION or p["openpi"] != pi05.OPENPI
            or p["prompts"] != policy.PROMPTS or p["denoising_steps"] != 10
            or p["compiler_flag"] != repeat.FLAG or not re.fullmatch("[0-9a-f]{32}", p["worker_nonce"])
            or p["first_command_only"] is not True or len(p["cases"]) != len(CASES)
            or len(summary["results"]) != len(CASES)):
        raise ValueError("Wrong comparison protocol")
    declared = set()
    for plate, (task, seed, window), n, stop in zip(
            p["plates"], p["cases"], p["first_substeps"], p["camera_stop_m"], strict=True):
        if window != 4 or (n, stop) != ((1, None) if task == "ring" else (16, .001)):
            raise ValueError("Wrong first command settings")
        declared.add((plate, seed, task))
    if declared != set(CASES):
        raise ValueError("Incomplete comparison protocol")
    index = {}
    for row in summary["results"]:
        key = row["plate"], row["seed"], row["task"]
        prediction = row["prediction"]
        if (key not in CASES or key in index or type(row["seed"]) is not int
                or row["window"] != 4 or row["frames"] != 1 or type(row["frames"]) is bool
                or set(prediction) != set(MODES)):
            raise ValueError("Invalid first command")
        for value in prediction.values():
            _validate_prediction(value)
        index[key] = prediction
    return index


def _measure(pairs):
    changed = set()
    first, chunk = [0., 0.], [0., 0.]
    repeated = True
    for left, right in pairs:
        repeated &= left["repeat_equal"] and right["repeat_equal"]
        changed.update(k for k in STAGES if left["hashes"][k] != right["hashes"][k])
        for i, (a, b) in enumerate(zip(left["actions"], right["actions"], strict=True)):
            for j, (x, y) in enumerate(zip(a, b, strict=True)):
                group = int(j in (6, 13))
                chunk[group] = max(chunk[group], abs(x-y))
                if i == 0:
                    first[group] = max(first[group], abs(x-y))
    keys = [k for k in STAGES if k in changed]
    return dict(first_difference=keys[0] if keys else None, changed=keys,
                first_joint_rad=first[0], first_aperture=first[1],
                chunk_joint_rad=chunk[0], chunk_aperture=chunk[1],
                repeat_equal=repeated, equal=not keys)


def compare(left_summary, right_summary):
    """Compare by case identity. The compiler control may change outputs only."""
    try:
        left, right = _index(left_summary), _index(right_summary)
    except (KeyError, TypeError, AttributeError, OverflowError, struct.error) as exc:
        raise ValueError("Malformed comparison") from exc
    if left_summary["protocol"]["worker_nonce"] == right_summary["protocol"]["worker_nonce"]:
        raise ValueError("Expected independent workers")

    workers, steps, compilers = {m: {} for m in MODES}, {m: {} for m in MODES}, {}
    for plate in "AB":
        cases = [k for k in CASES if k[0] == plate]
        for mode in MODES:
            workers[mode][plate] = _measure((left[k][mode], right[k][mode]) for k in cases)
            steps[mode][plate] = _measure(
                (job[plate, seed, "ring"][mode], job[plate, seed, "refined"][mode])
                for job in (left, right) for seed in (0, 1))
        compilers[plate] = _measure((job[k]["default"], job[k]["fixed"])
                                    for job in (left, right) for k in cases)

    def passed(mode):
        return all(r["equal"] and r["repeat_equal"]
                   for table in (workers, steps) for r in table[mode].values())

    rows = [r for table in (workers, steps) for mode in MODES for r in table[mode].values()]
    inputs_equal = all(not set(STAGES[:-2]).intersection(r["changed"]) for r in rows + list(compilers.values()))
    return dict(across_workers=workers, across_timesteps=steps, across_compilers=compilers,
                default_passed=passed("default"), fixed_passed=passed("fixed"),
                inputs_equal=inputs_equal, passed=inputs_equal and passed("fixed"))


def _summary(key):
    expected = launch.lookup(key)
    if expected["name"] != artifacts._RECORDINGS["pi05repeat"]["name"]:
        raise ValueError("Expected a repeatability recording")
    owner, data = artifacts.read_remote(launch.volume_name(), expected["artifact_id"], "summary.json")
    if owner != expected:
        raise ValueError("Recording metadata mismatch")
    return json.loads(data)


def main(args):
    if len(args) != 2 or args[0] == args[1] or not all(re.fullmatch("hook-[ab]-[0-9a-f]{12}", k) for k in args):
        print("Usage: python -B -m cloud.compare <recording1> <recording2>")
        return 2
    # Keep SDK warnings, private identifiers and provider diagnostics off the terminal.
    try:
        with open(os.devnull, "w") as sink, contextlib.redirect_stderr(sink), contextlib.redirect_stdout(sink):
            result = compare(_summary(args[0]), _summary(args[1]))
    except Exception:
        print("Unable to verify two independent pi05repeat recordings.")
        return 2
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
