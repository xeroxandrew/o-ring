"""One complete action window from each of five paired A/B placements."""

from cloud import corpus, episodes, pi05, pilot, policy


# Zero-based 30 Hz starts. Pair the plates at insertion, lift, departure,
# crossing and release. The last chunk ends on the final real command.
FRAMES = (0, 16, 36, 78, 125)
PLATES = ("A", "B")


def validate(pins):
    """Check the verified pilot index before reserving a training worker."""
    sources = pins["sources"]
    if (pins["version"] != 1 or pins["full_windows_per_episode"] != corpus.WINDOWS
            or len(sources) != 8 or any(s["passed"] is not True for s in sources)
            or any(len({s[key] for s in sources}) != 8 for key in ("session", "recording", "sha256"))
            or {(s["experiment"], s["plate"]) for s in sources} != {
                (name, plate) for name in pilot.PLACEMENTS for plate in PLATES}):
        raise ValueError("Expected the complete A/B pilot inventory")

    # Rebuild the roster from the placement plan. Never choose the first ten
    # entries in storage order, which would include train6 and unbalance A/B.
    expected = {"train": [], "validation": [], "test": []}
    roster = []
    for source in sources:
        if source["experiment"] not in ("pilot", "holdout"):
            continue
        for row in pilot.plan(source["plate"], source["experiment"]):
            expected[row["split"]].append((source["session"], row["mode"]))
            if row["split"] != "train":
                roster.append((source["plate"], row["mode"], row["group"], row["split"], row["seed"]))
    if (len(expected["train"]) != 12 or pins["splits"].keys() != expected.keys()
            or any(list(map(tuple, pins["splits"][key])) != ids for key, ids in expected.items())
            or [(r["plate"], r["mode"], r["group"], r["split"], r["seed"]) for r in pins["evaluation"]] != roster):
        raise ValueError("Pilot split or evaluation roster changed")


def _check(sample):
    # corpus.model_sample already rejects padded actions and nonfinite values.
    if (sample.keys() != {"image", "image_mask", "state", "actions", "prompt"}
            or sample["prompt"] != policy.PROMPTS["ring"]
            or tuple(sample["image"]) != pi05.CAMERAS or tuple(sample["image_mask"]) != pi05.CAMERAS
            or not all(sample["image_mask"].values())
            or any(x.shape != episodes.SHAPE or x.dtype != "uint8" for x in sample["image"].values())
            or sample["state"].shape != (14,) or sample["actions"].shape != (episodes.CHUNK_SIZE, 14)
            or any(sample[k].dtype != "float32" for k in ("state", "actions"))):
        raise ValueError("Unexpected model sample")


def samples(pins):
    """Return raw checkpoint inputs in A1, B1, ..., A5, B5 order."""
    validate(pins)
    data = corpus.from_index(pins, "train")
    if data.ids != list(map(tuple, pins["splits"]["train"])) or len(data) != 12*corpus.WINDOWS:
        raise ValueError("Training dataset differs from the verified roster")
    sessions = {s["plate"]: s["session"] for s in pins["sources"] if s["experiment"] == "pilot"}
    batch = []
    for i, frame in enumerate(FRAMES, 1):
        for plate in PLATES:
            episode = data.ids.index((sessions[plate], f"train{i}"))
            sample = data[episode*corpus.WINDOWS + frame]
            _check(sample)
            batch.append(sample)
    return batch


APPROACH_FRAMES = tuple(range(12))
PASSES = 4


def approach_samples(pins):
    """Read starts 0–11, each in the same A1, B1, ..., A5, B5 order as samples."""
    validate(pins)
    data = corpus.from_index(pins, "train")
    if data.ids != list(map(tuple, pins["splits"]["train"])) or len(data) != 12*corpus.WINDOWS:
        raise ValueError("Training dataset differs from the verified roster")
    sessions = {s["plate"]: s["session"] for s in pins["sources"] if s["experiment"] == "pilot"}
    starts = [data.ids.index((sessions[plate], f"train{i}"))*corpus.WINDOWS
              for i in range(1, len(FRAMES)+1) for plate in PLATES]
    windows = []
    for frame in APPROACH_FRAMES:
        for start in starts:
            sample = data[start + frame]
            _check(sample)
            windows.append(sample)
    return windows


def schedule():
    """Index approach_samples with one window per demonstration at each step."""
    demos = len(FRAMES)*len(PLATES)
    frames = len(APPROACH_FRAMES)
    # Each stride is coprime to 12. Changing it mixes the demonstrations
    # differently each pass while every demo visits each start exactly once.
    strides = (1, 5, 7, 11)
    return [[((step + strides[p]*demo) % frames)*demos + demo for demo in range(demos)]
            for p in range(PASSES) for step in range(frames)]
