"""Select complete YAM action chunks from reviewed private pilot manifests."""

import json
from pathlib import Path

from cloud import collection, episodes, pi05, policy


WINDOWS = episodes.FRAME_COUNT - episodes.CHUNK_SIZE + 1


def select(manifests, split, *, both_plates=True):
    """Group before filtering so a failed twin cannot hide split leakage."""
    from cloud import pilot
    if split not in ("train", "validation", "test"):
        raise ValueError("Unexpected split")
    groups, seen, commands, images, selected = {}, set(), set(), set(), []
    for m in manifests:
        plate, experiment = m["plate"], m["experiment"]
        protocol = m["protocol"]
        if (m["version"] != 2 or m["license"] != "private" or not protocol["fixed_kernels"]
                or protocol["xla_flags"] != pi05.FIXED_KERNELS or protocol["tracker"] != collection.TRACKER
                or protocol["fps"] != episodes.FPS or protocol["chunk"] != episodes.CHUNK_SIZE
                or tuple(protocol["cameras"]) != collection.CAMERAS or protocol["preview"] != collection.PREVIEW
                or protocol["nodes"] != 96 or not protocol["deterministic_cpu"]
                or protocol["prompt"] != policy.PROMPTS["ring"]
                or protocol["lerobot_revision"] != episodes.REVISION or (plate, experiment) in seen):
            raise ValueError("Unexpected data source")
        seen.add((plate, experiment))
        allowed = []
        for c, spec in zip(m["episodes"], pilot.plan(plate, experiment), strict=True):
            if (any(c[k] != v for k, v in spec.items()) or c["id"] != m["session"]+"-"+c["mode"]
                    or groups.setdefault(c["group"], c["split"]) != c["split"]):
                raise ValueError("Unexpected episode family")
            clean = (experiment in ("pilot", "holdout") and c["source"] == "script" and c["correct"]
                     and c["outcome"] == "deposited" and c["disposition"] == "executable"
                     and c["replay"]["success"] == 1 and collection.qualifies(c["mode"], c["replay"]))
            if c["eligible"] != (clean and c["split"] == "train"):
                raise ValueError("Unsafe training admission")
            if c["eligible"]:
                allowed.append(c["id"])
            if clean:
                if c["commands_sha256"] in commands or c["rgb_sha256"] in images:
                    raise ValueError("Duplicate trajectory")
                commands.add(c["commands_sha256"])
                images.add(c["rgb_sha256"])
                if c["split"] == split:
                    selected.append((m["session"], c["mode"]))
        if m["training_ids"] != allowed or m["training_enabled"] != bool(allowed):
            raise ValueError("Invalid training inventory")
    if both_plates and {m["plate"] for m in manifests if any(s == m["session"] for s, _ in selected)} != {"A", "B"}:
        raise ValueError("Missing plate")
    return selected


def model_sample(item):
    """Project a full window to the checkpoint's inputs before OpenPI transforms."""
    import numpy as np
    if item["task"] != policy.PROMPTS["ring"] or item["action_is_pad"].any():
        raise ValueError("Wrong task or incomplete chunk")
    images = {}
    for camera, key in zip(pi05.CAMERAS, episodes.CAMERAS, strict=True):
        pixels = item[key].numpy().transpose(1, 2, 0)
        if pixels.shape != episodes.SHAPE or not (0 <= pixels.min() <= pixels.max() <= 1):
            raise ValueError("Unexpected camera input")
        images[camera] = np.rint(pixels*255).astype(np.uint8)
    state, actions = item["observation.state"].numpy(), item["action"].numpy()
    if (state.shape != (14,) or actions.shape != (episodes.CHUNK_SIZE, 14)
            or any(x.dtype != np.float32 or not np.isfinite(x).all() for x in (state, actions))):
        raise ValueError("Invalid YAM actions")
    return dict(image=images, image_mask=dict.fromkeys(pi05.CAMERAS, np.True_), state=state,
                actions=actions, prompt=item["task"])


class Windows:
    def __init__(self, sources, split, *, both_plates=True):
        """Supply (dataset root, expected manifest SHA-256) pairs from private inventory."""
        from lerobot.common.datasets.lerobot_dataset import LeRobotDataset
        manifests, roots = [], {}
        for root, digest in sources:
            root = Path(root)
            path = root/"manifest.json"
            if collection._hash(path) != digest:
                raise ValueError("Unexpected manifest")
            m = json.loads(path.read_text())
            if m["session"] in roots or collection._inventory(root) != m["files"]:
                raise ValueError("Missing, changed or repeated dataset")
            manifests.append(m)
            roots[m["session"]] = root

        self.ids = select(manifests, split, both_plates=both_plates)
        offsets = [i/episodes.FPS for i in range(episodes.CHUNK_SIZE)]
        self.episodes = []
        for session, mode in self.ids:
            data = LeRobotDataset("local/oring", root=roots[session]/mode/"lerobot",
                                   delta_timestamps={"action": offsets}, download_videos=False, video_backend="pyav")
            if data.num_episodes != 1 or len(data) != episodes.FRAME_COUNT or data.fps != episodes.FPS:
                raise ValueError("Unexpected episode clock")
            self.episodes.append(data)

    def __len__(self):
        return len(self.episodes)*WINDOWS

    def __getitem__(self, index):
        if not 0 <= index < len(self):
            raise IndexError(index)
        episode, frame = divmod(index, WINDOWS)
        return model_sample(self.episodes[episode][frame])


def check_samples(root, digest, experiment):
    """Confirm the first and last complete chunks of every admitted demonstration."""
    from cloud import pilot
    manifests = [json.loads((root/"manifest.json").read_text())]
    counts = {}
    for split in ("train", "validation", "test"):
        if not select(manifests, split, both_plates=False):
            counts[split] = 0
            continue
        windows = Windows([(root, digest)], split, both_plates=False)
        for i, (_, mode) in enumerate(windows.ids):
            native = collection.transitions(root/mode/"native")
            for f in (0, WINDOWS-1):
                item = windows[i*WINDOWS+f]
                if (item["state"].tolist() != collection._vector(native[f], "state")
                        or item["actions"].tolist() != [collection._vector(r, "command")
                                                         for r in native[f:f+episodes.CHUNK_SIZE]]):
                    raise ValueError("Incorrect episode boundary")
        counts[split] = len(windows)
    if experiment not in pilot.PLACEMENTS or experiment != "pilot" and counts["train"]:
        raise ValueError("Non-training rows admitted")
    return counts


def evaluation_roster(manifests):
    """A failed demonstration stays in the denominator for closed-loop evaluation."""
    return [dict(plate=m["plate"], mode=c["mode"], split=c["split"], group=c["group"], seed=c["seed"],
                 native=c["outcome"], playback=c["replay"]["outcome"])
            for m in manifests if m["experiment"] == "holdout" for c in m["episodes"]]


def index(recordings):
    """Read only private metadata. Return pins for use on the training worker."""
    import hashlib
    import modal
    from cloud import artifacts, launch, pilot

    volume_name = launch.volume_name()
    volume = modal.Volume.from_name(volume_name)
    manifests, sources = [], []
    for key in recordings:
        record = launch.lookup(key)
        session = record["artifact_id"]
        owner, body = artifacts.read_remote(volume_name, session, "summary.json")
        s = json.loads(body)
        if (record != owner or s["experiment"] not in pilot.PLACEMENTS or not s["replay_identical"]
                or not key.startswith("hook-"+s["plate"].lower()+"-")):
            raise ValueError("Unexpected recording")
        data = bytearray()
        for block in volume.read_file("datasets/"+session+"/manifest.json"):
            if len(data)+len(block) > 1024*1024:
                raise ValueError("Unexpected dataset manifest size")
            data.extend(block)
        sha = hashlib.sha256(data).hexdigest()
        m = json.loads(data)
        if (sha != s["dataset"]["sha256"] or m["session"] != session or m["source_commit"] != record["git_commit"]
                or m["episodes"] != s["results"] or m["protocol"] != s["protocol"]
                or m["experiment"] != s["experiment"] or m["plate"] != s["plate"]):
            raise ValueError("Dataset provenance mismatch")
        if s["training_eligible"] != len(m["training_ids"]):
            raise ValueError("Admission count differs")
        for split in ("train", "validation", "test"):
            if s["windows"][split] != WINDOWS*len(select([m], split, both_plates=False)):
                raise ValueError("Window count differs")
        if m["experiment"] == "recovery" and (
                not s["controls_correct"] or m["recovery_pair"] != s["recovery_pair"]
                or not m["recovery_pair"]["qualified"]):
            raise ValueError("Unverified recovery pair")
        manifests.append(m)
        sources.append(dict(recording=key, experiment=m["experiment"], plate=m["plate"], passed=s["passed"],
                            session=session, sha256=sha, source_commit=m["source_commit"]))
    if {(m["plate"], m["experiment"]) for m in manifests} != {
            (p, e) for p in ("A", "B") for e in pilot.PLACEMENTS}:
        raise ValueError("Incomplete pilot inventory")
    splits = {name: select(manifests, name) for name in ("train", "validation", "test")}
    return dict(version=1, sources=sources, splits=splits, full_windows_per_episode=WINDOWS,
                evaluation=evaluation_roster(manifests))


def from_index(pins, split, directory=Path("/artifacts/datasets")):
    """Recheck the selected bundles by digest before returning a worker dataset."""
    import re
    kinds = {"train": "pilot", "validation": "holdout", "test": "holdout"}
    if pins["version"] != 1 or split not in kinds or pins["full_windows_per_episode"] != WINDOWS:
        raise ValueError("Invalid dataset selection")
    paths = []
    for s in pins["sources"]:
        if not re.fullmatch("art_[0-9a-f]{32}", s["session"]):
            raise ValueError("Malformed handle")
        if s["experiment"] == kinds[split]:
            paths.append((directory/s["session"], s["sha256"]))
    data = Windows(paths, split)
    if data.ids != list(map(tuple, pins["splits"][split])):
        raise ValueError("Split differs from the frozen index")
    return data


def readback(pins):
    """Read the mounted copies through the policy adapter with no model or optimizer."""
    import torch
    pi05._select_kernels(True)
    torch.set_num_threads(1)
    torch.use_deterministic_algorithms(True)
    counts = {}
    for split in ("train", "validation", "test"):
        dataset = from_index(pins, split)
        for j, (session, mode) in enumerate(dataset.ids):
            rows = collection.transitions(Path("/artifacts/datasets")/session/mode/"native")
            for i in range(WINDOWS):
                sample = dataset[j*WINDOWS+i]
                if (sample["state"].tolist() != collection._vector(rows[i], "state")
                        or sample["actions"].tolist() != [collection._vector(row, "command")
                                                         for row in rows[i:i+episodes.CHUNK_SIZE]]
                        or tuple(sample["image"]) != pi05.CAMERAS):
                    raise ValueError("Invalid persisted training window")
        counts[split] = len(dataset)
        del dataset
    return counts


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Freeze the private pilot manifest references")
    parser.add_argument("recordings", nargs="+")
    pins = index(parser.parse_args().recordings)
    dest = Path(".private")/"pilot-index.json"
    if dest.exists() and json.loads(dest.read_text()) != json.loads(json.dumps(pins)):
        raise ValueError("Pilot index already exists with different sources")
    if not dest.exists():
        with dest.open("x", encoding="utf8") as out:
            json.dump(pins, out, indent=2)
    for split, selected in pins["splits"].items():
        print(split, len(selected), "episodes,", len(selected)*WINDOWS, "complete windows")
