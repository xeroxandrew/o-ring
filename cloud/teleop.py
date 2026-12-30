"""Non-training check of recorded bimanual YAM commands, with no video transfer."""

import hashlib
import json
import math
from pathlib import Path

from cloud import episodes

# TeleArms cube v4, Apache-2.0. Never mix cube manipulation and seal labels.
SOURCE = "mliu48/telearms-yam-cube-v4"
REVISION = "fa8f65ed59132b1ceb1ce9320ac9db1d38bb45e2"
FILES = {
    "meta/info.json": "a79f710d979d2c2387f31b21e22f58f646f2141510c6598c44a8bf47355c9664",
    "data/chunk-000/file-000.parquet": "552fe91b520b49ad6b50c44c59a20874c0714fc8f587c17a59c372d9071e65d5",
}
CHANNELS = [f"{arm}_{joint}" for arm in ("left", "right")
            for joint in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")]


def configure(image):
    commands = ["mkdir /opt/teleop"]
    for name, digest in FILES.items():
        path = "/opt/teleop/"+Path(name).name
        flavor = "raw" if name.endswith(".json") else "resolve"
        url = f"https://huggingface.co/datasets/{SOURCE}/{flavor}/{REVISION}/{name}"
        commands.append(f"curl -fsSL --proto '=https' --max-time 90 --max-filesize 16000000 {url} -o {path}"
                        f" && echo '{digest}  {path}' | sha256sum --check -")
    return image.run_commands(*commands)


def check(rows):
    if len(rows) < episodes.CHUNK_SIZE:
        raise ValueError("No complete teleoperation window")
    for i, r in enumerate(rows):
        if (r["frame_index"] != i or r["episode_index"] != rows[0]["episode_index"]
                or abs(r["timestamp"]-i/episodes.FPS) > .00005 or not math.isfinite(r["timestamp"])
                or any(len(r[k]) != 14 or not all(map(math.isfinite, r[k])) for k in ("action", "observation.state"))):
            raise ValueError("Misaligned teleoperation record")
    actions = [r["action"] for r in rows]
    motion = [max(x)-min(x) for x in zip(*actions, strict=True)]
    return dict(episode=rows[0]["episode_index"], rows=len(rows), full_windows=len(rows)-episodes.CHUNK_SIZE+1,
                max_arm_delta=[max(motion[i:i+6]) for i in (0, 7)], aperture_excursion=[motion[6], motion[13]])


def audit():
    import pyarrow.parquet as pq
    root = Path("/opt/teleop")
    for name, digest in FILES.items():
        with (root/Path(name).name).open("rb") as fh:
            if hashlib.file_digest(fh, "sha256").hexdigest() != digest:
                raise ValueError("Unverified teleoperation source")
    meta = json.loads((root/"info.json").read_text())
    if ((meta["robot_type"], meta["fps"], meta["codebase_version"]) != ("bimanual_yam", episodes.FPS, "v3.0")
            or any(meta["features"][k]["names"] != CHANNELS for k in ("observation.state", "action"))):
        raise ValueError("Unexpected teleoperation interface")
    # Project the robot fields only. Drop both boundary episodes of this
    # shard because they may be incomplete. Never cross an episode boundary.
    data = pq.ParquetFile(root/"file-000.parquet")
    fields = ["timestamp", "episode_index", "frame_index", "observation.state", "action"]
    grouped = {}
    for batch in data.iter_batches(columns=fields, use_threads=False):
        for r in batch.to_pylist():
            grouped.setdefault(r["episode_index"], []).append(r)
    checks = [check(rows) for rows in list(grouped.values())[1:-1] if len(rows) >= episodes.CHUNK_SIZE]
    if not checks or not any(max(c["max_arm_delta"]) > .01 for c in checks):
        raise ValueError("Missing moving demonstration")
    return dict(source=SOURCE, revision=REVISION, files=FILES, license="Apache-2.0", task="cube",
                use="telemetry check only", training_enabled=False, episodes=len(checks),
                rows=sum(c["rows"] for c in checks), windows=sum(c["full_windows"] for c in checks),
                active_arms=sum(min(c["max_arm_delta"]) > .01 for c in checks),
                active_grippers=sum(min(c["aperture_excursion"]) > .05 for c in checks))
