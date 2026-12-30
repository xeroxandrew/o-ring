"""One open-loop YAM action comparison from the published validation session."""

import io
import json
from pathlib import Path
import re
import subprocess
import time


DATASET = "allenai/19012026-block-13"
REVISION = "dc6a332d227ad3c6e7a3f9debd12178dd8b92c6a"
ROOT = f"https://huggingface.co/datasets/{DATASET}/resolve/{REVISION}/"
VIEWS = ("top", "left", "right")
CHANNELS = [f"{side}_{joint}.pos" for side in ("left", "right")
            for joint in ("joint_0", "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "gripper")]
FPS, STEPS, TOLERANCE = 30, 16, .005


def _run(args, deadline):
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise TimeoutError
    return subprocess.run(args, stdin=subprocess.DEVNULL, capture_output=True,
                          check=True, timeout=min(12, remaining))


def _read(path, limit, deadline):
    data = _run(["curl", "-q", "-fsSL", "--proto", "=https", "--max-redirs", "4",
                 "--max-filesize", str(limit), "--connect-timeout", "6",
                 "--max-time", "11", ROOT + path], deadline).stdout
    if not 0 < len(data) <= limit:
        raise ValueError
    return data


def _rows(path, columns, count, deadline):
    import pyarrow.parquet as pq

    data = _read(path, 4_000_000 if path.startswith("data/") else 200_000, deadline)
    source = pq.ParquetFile(io.BytesIO(data))
    return next(source.iter_batches(batch_size=count, columns=columns, use_threads=False)).to_pylist()


def _schema(info):
    if (info["robot_type"], info["codebase_version"], info["fps"]) != ("bi_yam_follower", "v3.0", FPS):
        raise ValueError
    for key in ("observation.state", "action"):
        field = info["features"][key]
        if (field["dtype"], field["shape"], field["names"]) != ("float32", [14], CHANNELS):
            raise ValueError
    for view in VIEWS:
        field = info["features"]["observation.images." + view]
        if (field["dtype"], field["shape"], field["info"]["video.fps"]) != ("video", [360, 640, 3], FPS):
            raise ValueError


def _alignment(episode, rows):
    # The first episode must start at the first row and first frame in
    # each shard. Avoid any seek based on extrapolated episode lengths.
    if (episode["episode_index"], episode["dataset_from_index"], episode["data/chunk_index"],
            episode["data/file_index"]) != (0, 0, 0, 0) or len(rows) != STEPS:
        raise ValueError
    if episode["length"] < STEPS or episode["dataset_to_index"] < STEPS:
        raise ValueError
    for view in VIEWS:
        key = f"videos/observation.images.{view}/"
        if (episode[key + "chunk_index"], episode[key + "file_index"]) != (0, 0):
            raise ValueError
        if not (abs(episode[key + "from_timestamp"]) <= TOLERANCE and
                episode[key + "to_timestamp"] >= (STEPS - 1) / FPS):
            raise ValueError
    for i, row in enumerate(rows):
        if (row["episode_index"], row["frame_index"], row["index"], row["task_index"]) != (0, i, i, 0):
            raise ValueError
        if not abs(row["timestamp"] - i / FPS) <= TOLERANCE:
            raise ValueError


def _video(view, deadline):
    import numpy as np

    # Force seekable HTTP so ffmpeg can read a trailing MP4 index with a
    # range request. Preserve the first presentation timestamp for alignment.
    url = ROOT + f"videos/observation.images.{view}/chunk-000/file-000.mp4"
    proc = _run(["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "info",
                 "-protocol_whitelist", "https,tls,tcp", "-seekable", "1", "-rw_timeout", "8000000",
                 "-threads", "1", "-probesize", "1048576", "-analyzeduration", "500000",
                 "-copyts", "-i", url, "-map", "0:v:0", "-frames:v", "1", "-vf", "showinfo",
                 "-threads:v", "1", "-pix_fmt", "rgb24", "-f", "rawvideo", "pipe:1"], deadline)
    frame = re.search(rb"Parsed_showinfo[^\n]*\bn:\s*0\s+pts:\s*-?\d+\s+pts_time:\s*(\S+)[^\n]*\bs:640x360\b",
                      proc.stderr)
    if not frame:
        raise ValueError
    image = np.frombuffer(proc.stdout, dtype=np.uint8).reshape(360, 640, 3)
    return image, float(frame[1])


def compare(model, cache: Path):
    """Measure raw absolute errors. Leave the checkpoint cache and episode files untouched."""
    del cache
    stage = "recorded-metadata"
    try:
        deadline = time.monotonic() + 60
        _schema(json.loads(_read("meta/info.json", 32_768, deadline)))
        columns = ["episode_index", "dataset_from_index", "dataset_to_index", "length",
                   "data/chunk_index", "data/file_index"]
        columns.extend(f"videos/observation.images.{v}/{k}" for v in VIEWS
                       for k in ("chunk_index", "file_index", "from_timestamp", "to_timestamp"))
        episode, = _rows("meta/episodes/chunk-000/file-000.parquet", columns, 1, deadline)
        stage = "recorded-actions"
        import numpy as np

        rows = _rows("data/chunk-000/file-000.parquet",
                     ["episode_index", "task_index", "frame_index", "index", "timestamp",
                      "observation.state", "action"], STEPS, deadline)
        _alignment(episode, rows)
        state = np.asarray(rows[0]["observation.state"], dtype=np.float32)
        actions = np.asarray([row["action"] for row in rows], dtype=np.float64)
        if state.shape != (14,) or actions.shape != (STEPS, 14):
            raise ValueError
        for values in (state, actions):
            grips = values[..., [6, 13]]
            if not np.isfinite(values).all() or grips.min() < 0 or grips.max() > 1:
                raise ValueError
        stage = "recorded-task"
        tasks = _rows("meta/tasks_annotated.parquet", ["episode_index", "task"], 20, deadline)
        prompt, = [r["task"] for r in tasks if r["episode_index"] == 0]
        if not isinstance(prompt, str) or not prompt.strip():
            raise ValueError
        images, offsets = [], []
        for view in VIEWS:
            stage = "recorded-video-" + view
            image, pts = _video(view, deadline)
            start = episode[f"videos/observation.images.{view}/from_timestamp"]
            offset = abs(pts - start - rows[0]["timestamp"])
            if not offset <= TOLERANCE:
                raise ValueError
            images.append(image)
            offsets.append(offset)

        stage = "recorded-inference"
        model.reset(123)
        prediction = model.infer(images, state.copy(), prompt)
        if prediction.shape != actions.shape or prediction.dtype != np.float32 or not np.isfinite(prediction).all():
            raise ValueError
        # Action t is the first target for observation t. Compare against
        # the same rows for a constant prediction of the observed pose.
        result = dict(dataset=DATASET, revision=REVISION, episode_index=0, frame_index=0,
                      action_start=0, action_stop_exclusive=STEPS, fps=FPS, seed=123,
                      max_sync_error_s=max(offsets))
        for prefix, estimate in (("", prediction), ("hold_", state)):
            error = np.abs(actions - estimate).reshape(STEPS, 2, 7)
            result[prefix + "joint_mae_rad"] = float(error[:, :, :6].mean())
            result[prefix + "gripper_mae"] = float(error[:, :, 6].mean())
        return result
    except Exception:
        # Never relay redirect URLs, prompts, raw state or decoder output.
        raise RuntimeError(stage) from None
