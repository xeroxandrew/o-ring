"""Play the verified validation script through the live four-command interface."""

import csv
import hashlib
import json
import re

from cloud import collection, episodes, pi05, pilot, policy, ten, validation


class _Script:
    refine_after_first = False

    def __init__(self, seed, rows):
        self.seed = seed
        self.states = [list(map(float, row[5:19])) for row in rows]
        self.targets = [list(map(float, row[19:33])) for row in rows]
        self.reset(seed)

    def reset(self, seed):
        if seed != self.seed:
            raise ValueError("Changed script seed")
        self.trace = []
        self.commands = []
        self.observation = None

    def infer(self, images, state, prompt):
        import numpy as np

        frame = len(self.commands)
        if (frame >= len(self.targets) or prompt != policy.PROMPTS["ring"]
                or (not frame or not self.refine_after_first) and list(state) != self.states[frame]):
            raise ValueError("Script diverged from its recorded replay")
        if frame == 0:
            self.observation = pi05._digest(*images, state, prompt.encode("utf8"))
        chunk = self.targets[frame:frame+episodes.CHUNK_SIZE]
        # The runner clamps preview indices at the last real knot. Fill the
        # remaining wire slots with that same target for the fixed-width reply.
        chunk += [chunk[-1]] * (episodes.CHUNK_SIZE-len(chunk))
        self.trace.append(frame)
        self.commands.extend(chunk[:validation.WINDOW])
        return np.asarray(chunk, dtype="<f4")


def reference(root, plate, pins, case):
    """Return the script, archived native replay rows and selected manifest entry."""
    if case not in [c for c, _ in validation.cases(plate)[::2]]:
        raise ValueError("Expected a validation placement")
    ten.validate(pins)
    mode = case["mode"]
    src, = [s for s in pins["sources"] if s["plate"] == plate and s["experiment"] == "holdout"]
    session = src["session"]
    if (not re.fullmatch("art_[a-f0-9]{32}", session)
            or (session, mode) not in map(tuple, pins["splits"]["validation"])):
        raise ValueError("Unexpected script source")
    base = root/"datasets"/session
    metadata = base/"manifest.json"
    if metadata.is_symlink() or collection._hash(metadata) != src["sha256"]:
        raise ValueError("Changed script manifest")
    manifest = json.loads(metadata.read_bytes())
    p = manifest["protocol"]
    if (manifest["version"] != 2 or manifest["session"] != session or manifest["plate"] != plate
            or manifest["source_commit"] != src["source_commit"] or manifest["experiment"] != "holdout"
            or manifest["training_ids"] or manifest["training_enabled"] or not p["fixed_kernels"]
            or p["xla_flags"] != pi05.FIXED_KERNELS or p["tracker"] != collection.TRACKER
            or p["preview"] != collection.PREVIEW or p["fps"] != episodes.FPS or p["chunk"] != episodes.CHUNK_SIZE
            or p["nodes"] != 96 or p["replay_dt_s"] != 6.25e-6 or p["first_ratio"] != 16
            or p["prompt"] != policy.PROMPTS["ring"] or tuple(p["cameras"]) != collection.CAMERAS):
        raise ValueError("Mismatched validation protocol")
    rec, = [r for r in manifest["episodes"] if r["mode"] == mode]
    if (any(rec[k] != v for k, v in case.items()) or rec["id"] != session+"-"+mode or rec["eligible"]
            or not rec["correct"] or rec["outcome"] != "deposited" or rec["disposition"] != "executable"):
        raise ValueError("Expected a successful validation script")

    # Read only this placement. Compare on the primed replay clock, never
    # against the original 25 microsecond capture states.
    for name in ("native/scene.json", "native/validation.csv", "native/transitions.csv",
                 "replay/states.csv", "replay/result.csv", "replay/camera_gap.txt", "replay/pair.txt"):
        rel = mode+"/"+name
        path = base/rel
        if path.is_symlink() or collection._hash(path) != manifest["files"][rel]["sha256"]:
            raise ValueError("Changed script member")
    scene, measurement = pilot._native(base, case, plate)
    rows = collection._read(base/mode/"native"/"transitions.csv")
    tape = b"".join(collection.JOINTS.pack(*collection._vector(r, "command")) for r in rows)
    if (scene != rec["scene"] or len(rows) != episodes.FRAME_COUNT
            or hashlib.sha256(tape).hexdigest() != rec["commands_sha256"]):
        raise ValueError("Changed script scene or commands")
    folder = base/mode/"replay"
    replay = collection.check_replay(folder, rows)
    if replay != rec["replay"] or pilot.classify(case, measurement, replay) != ("executable", True):
        raise ValueError("Script deposit could not be verified")
    with (folder/"states.csv").open() as file:
        raw = list(csv.reader(file))
    return _Script(case["seed"], raw), raw, rec
