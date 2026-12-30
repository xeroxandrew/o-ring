"""Write and reopen a single private YAM episode on the CPU worker."""

from dataclasses import dataclass
import hashlib
import math
from pathlib import Path

from cloud.recorded import CHANNELS, FPS, STEPS as CHUNK_SIZE, VIEWS


REVISION = "0cf864870cf29f4738d3ade893e6fd13fbd7cdb5"
FRAME_COUNT = 141
SHAPE = (360, 640, 3)
CAMERAS = tuple("observation.images." + view for view in VIEWS)
FEATURES = {
    **{key: dict(dtype="image", shape=SHAPE, names=["height", "width", "channels"]) for key in CAMERAS},
    **{key: dict(dtype="float32", shape=(14,), names=CHANNELS) for key in ("observation.state", "action")},
}
INDICES = {"timestamp", "frame_index", "episode_index", "index", "task_index"}


def configure(image):
    # Use the dataset code from OpenPI's pinned checkout without installing
    # its training, CUDA or robot hardware dependencies.
    return (
        image.run_commands(
            f"curl -fsSL --proto '=https' --max-time 120 https://codeload.github.com/huggingface/lerobot/tar.gz/{REVISION}"
            " -o /tmp/lerobot.tar.gz && mkdir /opt/lerobot"
            " && tar -xzf /tmp/lerobot.tar.gz -C /opt/lerobot --strip-components=1"
            f" lerobot-{REVISION}/lerobot lerobot-{REVISION}/LICENSE && rm /tmp/lerobot.tar.gz"
        )
        .pip_install(
            "torch==2.7.1+cpu", "torchvision==0.22.1+cpu", "datasets==3.6.0", "pyarrow==20.0.0",
            "huggingface-hub==0.32.3", "fsspec==2025.3.0", "numpy==1.26.4", "pandas==2.2.3",
            "pillow==11.2.1", "jsonlines==4.0.0", "draccus==0.10.0", "av==17.0.0",
            extra_index_url="https://download.pytorch.org/whl/cpu",
        )
        .env({"PYTHONPATH": "/opt/lerobot", "HF_HUB_OFFLINE": "1", "DO_NOT_TRACK": "1"})
        .run_commands("python -c 'from lerobot.common.datasets.lerobot_dataset import LeRobotDataset'")
    )


@dataclass
class _Reference:
    timestamp: float
    state: list
    action: list
    images: tuple


def _fingerprints(rgb):
    if len(rgb) != 3 or any(len(view) != math.prod(SHAPE) for view in rgb):
        raise ValueError("Expected three complete RGB views")
    return tuple(hashlib.sha256(view).digest() for view in rgb)


def _check_row(rows, i, prompt, item, images):
    if set(item) != INDICES | {"observation.state", "action", "task", "action_is_pad", "timestamp_is_pad"}:
        raise ValueError("Unexpected dataset columns")
    if (item["index"], item["frame_index"], item["episode_index"], item["task_index"], item["task"]) != (
            i, i, 0, 0, prompt):
        raise ValueError("Wrong episode, frame or task")
    if item["observation.state"] != rows[i].state or images != rows[i].images:
        raise ValueError("Changed state or RGB pixels")

    # The first target belongs to this observation. LeRobot repeats the last
    # target outside the episode, marking those positions as padding.
    window = range(i, i + CHUNK_SIZE)
    padding = [j >= len(rows) for j in window]
    indices = [min(j, len(rows) - 1) for j in window]
    if item["action_is_pad"] != padding or item["timestamp_is_pad"] != padding:
        raise ValueError("Wrong padding mask")
    if item["action"] != [rows[j].action for j in indices]:
        raise ValueError("Changed or shifted action chunk")
    max_error = 0.
    for t, j in zip(item["timestamp"], indices, strict=True):
        error = abs(t - rows[j].timestamp)
        if not error <= 5e-5 or not abs(t - j / FPS) <= 5e-7:
            raise ValueError("Off-clock frame")
        max_error = max(max_error, error)
    return max_error


def write_episode(root: Path, frames, prompt: str):
    """Consume (index, time, state, command, (top, left, right)) before each step."""
    import datasets
    import numpy as np
    from lerobot.common.datasets.lerobot_dataset import LeRobotDataset

    datasets.disable_progress_bars()
    repo = "local/oring"
    writer = LeRobotDataset.create(repo, root=root, fps=FPS, robot_type="bi_yam_follower",
                                   features=FEATURES, use_videos=False, video_backend="pyav")
    rows = []
    for i, t, state, command, rgb in frames:
        if i != len(rows) or i >= FRAME_COUNT or not abs(t - i / FPS) <= 5e-5:
            raise ValueError("Invalid source frame sequence")
        q, u = np.asarray(state, dtype=np.float32), np.asarray(command, dtype=np.float32)
        if any(v.shape != (14,) or not np.isfinite(v).all() for v in (q, u)):
            raise ValueError("Invalid YAM vector")
        rows.append(_Reference(t, q.tolist(), u.tolist(), _fingerprints(rgb)))
        # The loader's time axis is the nominal policy clock. Native ticks
        # stay in the private simulation trace.
        frame = {"task": prompt, "observation.state": q, "action": u}
        for key, pixels in zip(CAMERAS, rgb, strict=True):
            frame[key] = np.frombuffer(pixels, dtype=np.uint8).reshape(SHAPE)
        writer.add_frame(frame)
    if len(rows) != FRAME_COUNT:
        raise ValueError("Incomplete episode")
    writer.save_episode()
    del writer

    offsets = [i / FPS for i in range(CHUNK_SIZE)]
    data = LeRobotDataset(repo, root=root, delta_timestamps={"action": offsets, "timestamp": offsets},
                          download_videos=False, video_backend="pyav")
    if ((data.meta.info["codebase_version"], data.meta.robot_type, data.fps, data.num_episodes, len(data))
            != ("v2.1", "bi_yam_follower", FPS, 1, FRAME_COUNT)
            or set(data.features) != set(FEATURES) | INDICES
            or any(data.features[key] != field for key, field in FEATURES.items())):
        raise ValueError("LeRobot schema mismatch")

    max_error = 0.
    for i in range(len(data)):
        item = data[i]
        rgb = []
        for key in CAMERAS:
            chw = item[key].numpy()
            if chw.shape != (3, *SHAPE[:2]) or not (0 <= chw.min() and chw.max() <= 1):
                raise ValueError("Expected normalized CHW images")
            rgb.append(np.rint(chw.transpose(1, 2, 0) * 255).astype(np.uint8).tobytes())
        values = {key: (value if key == "task" else value.tolist())
                  for key, value in item.items() if key not in CAMERAS}
        max_error = max(max_error, _check_row(rows, i, prompt, values, _fingerprints(rgb)))
    return dict(lerobot_revision=REVISION, codebase_version="v2.1", frames=len(rows), images=len(rows)*3,
                chunk_size=CHUNK_SIZE, full_chunks=len(rows)-CHUNK_SIZE+1, padded_chunks=CHUNK_SIZE-1,
                max_timestamp_error_s=max_error)
