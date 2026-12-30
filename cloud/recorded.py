"""Open-loop YAM action comparisons from the published validation session."""

import io
import json
import math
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


def _run(args, deadline, timeout=12):
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise TimeoutError
    return subprocess.run(args, stdin=subprocess.DEVNULL, capture_output=True,
                          check=True, timeout=min(timeout, remaining))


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


def _cycles(states, z, arms=(0, 1)):
    """Select the first two disjoint motion cycles using only measured states.

    For each closing hand take the last descending window before closure
    and the first rising window afterwards. Both starts must be within
    1.5 s of closure onset. A rising hand need not be carrying an object.
    """
    end = len(states) - STEPS
    first = 0
    selected = []
    span = STEPS - 1
    for close in range(STEPS, end - STEPS + 1):
        if close < first + STEPS:
            continue
        for arm in arms:
            grip = 7*arm+6
            opened = states[close][grip]
            if opened - states[close+span][grip] < .15:
                continue
            down = next((k for k in range(close-STEPS, max(first, close-45)-1, -1)
                         if z[k][arm] - z[k+span][arm] >= .010), None)
            if down is None:
                continue
            up = next((k for k in range(close+STEPS, min(end, close+45)+1)
                       if z[k+span][arm] - z[k][arm] >= .010 and
                       max(states[t][grip] for t in range(close+span, k+STEPS)) <= opened-.10), None)
            if up is None:
                continue
            selected.extend((phase, arm, k) for phase, k in
                            (("approach", down), ("closure", close), ("lift", up)))
            if len(selected) == 6:
                return selected
            first = up + STEPS
            break
    if not selected:
        raise ValueError("No complete movement")
    return selected


def _lag(actions, states):
    """Signed Pearson correlation of 100 ms changes. Positive lag means the
    measured state follows the action. Use identical action indices at each
    lag, strongest absolute correlation first and shortest delay on ties.
    """
    def centered(values):
        mean = sum(values)/len(values)
        return [v-mean for v in values]

    scores = []
    indices = range(6, len(actions)-9)
    x = centered([actions[i+3]-actions[i] for i in indices])
    for lag in range(-6, 7):
        y = centered([states[i+lag+3]-states[i+lag] for i in indices])
        scale = math.sqrt(sum(a*a for a in x) * sum(b*b for b in y))
        if scale > 1e-12:
            corr = sum(a*b for a, b in zip(x, y, strict=True))/scale
            scores.append((lag, corr))
    # A constant channel cannot identify a lag or direction.
    return max(scores, key=lambda pair: (abs(pair[1]), -abs(pair[0])), default=(None, None))


def _times(log, seconds, microseconds=False):
    frames = re.findall(rb"Parsed_showinfo[^\n]*\bn:\s*(\d+)\s+pts:\s*(-?\d+)\s+pts_time:\s*(\S+)"
                        rb"[^\n]*\bs:640x360\b", log)
    if len(frames) != len(seconds):
        raise ValueError
    worst = 0.
    for i, ((n, ticks, pts), expected) in enumerate(zip(frames, seconds, strict=True)):
        error = abs((int(ticks)/1e6 if microseconds else float(pts))-expected)
        if int(n) != i or not error <= TOLERANCE:
            raise ValueError
        worst = max(worst, error)
    return worst


def _frames(view, seconds, deadline, shard=None):
    import numpy as np

    # One pass per camera, bounded to the selected prefix. Select on actual
    # timestamps to tolerate jitter without silently substituting a neighbor.
    index = 0 if shard is None else shard
    url = ROOT + f"videos/observation.images.{view}/chunk-000/file-{index:03d}.mp4"
    select = "+".join(f"between(t\\,{t-TOLERANCE:.8f}\\,{t+TOLERANCE:.8f})" for t in seconds)
    # Seek close to a later episode, preserving original PTS. At large
    # offsets showinfo rounds pts_time, so read its integer timestamps.
    start = 0 if shard is None else max(0., seconds[0]-1.)
    seek = ["-ss", f"{start:.6f}"] if start else []
    clock = "settb=1/1000000," if shard is not None else ""
    proc = _run(["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "info",
                 "-protocol_whitelist", "https,tls,tcp", "-seekable", "1", "-rw_timeout", "8000000",
                 "-threads", "2", "-probesize", "1048576", "-analyzeduration", "500000",
                 "-copyts", *seek, "-t", f"{seconds[-1]-start+.1:.6f}", "-i", url, "-map", "0:v:0",
                 "-frames:v", str(len(seconds)), "-vf", "select="+select+","+clock+"showinfo",
                 "-vsync", "0", "-threads:v", "1", "-pix_fmt", "rgb24", "-f", "rawvideo", "pipe:1"],
                deadline, timeout=25)
    error = _times(proc.stderr, seconds, shard is not None)
    images = np.frombuffer(proc.stdout, np.uint8).reshape(len(seconds), 360, 640, 3)
    return images, error


def _direction(state, target, prediction):
    """Count stationary predictions as misses on materially moving channels."""
    counts = dict(joint_direction_total=0, joint_direction_correct=0,
                  gripper_direction_total=0, gripper_direction_correct=0)
    for j, (q, a, p) in enumerate(zip(state, target, prediction, strict=True)):
        grip = j in (6, 13)
        if abs(a-q) < (.05 if grip else .02):
            continue
        prefix = "gripper" if grip else "joint"
        counts[prefix+"_direction_total"] += 1
        if (a-q)*(p-q) > 0:
            counts[prefix+"_direction_correct"] += 1
    return counts


def _errors(actions, prediction, state):
    import numpy as np

    metrics = {}
    for prefix, estimate in (("", prediction), ("hold_", state)):
        error = np.abs(actions-estimate).reshape(STEPS, 2, 7)
        metrics[prefix+"joint_mae_rad"] = float(error[:, :, :6].mean())
        metrics[prefix+"gripper_mae"] = float(error[:, :, 6].mean())
        metrics[prefix+"left_gripper_mae"] = float(error[:, 0, 6].mean())
        metrics[prefix+"right_gripper_mae"] = float(error[:, 1, 6].mean())
    return metrics


def moving(model, heights):
    """Return motion metrics and an in-memory RGB sheet. Pass measured joint
    rows to the native YAM for left and right grasp heights in metres.
    """
    stage = "recorded-moving-metadata"
    try:
        deadline = time.monotonic() + 90
        _schema(json.loads(_read("meta/info.json", 32_768, deadline)))
        columns = ["episode_index", "dataset_from_index", "dataset_to_index", "length",
                   "data/chunk_index", "data/file_index"]
        columns.extend(f"videos/observation.images.{v}/{k}" for v in VIEWS
                       for k in ("chunk_index", "file_index", "from_timestamp", "to_timestamp"))
        episode, = _rows("meta/episodes/chunk-000/file-000.parquet", columns, 1, deadline)
        stage = "recorded-moving-rows"
        import numpy as np

        count = min(60*FPS, episode["length"], episode["dataset_to_index"])
        rows = _rows("data/chunk-000/file-000.parquet",
                     ["episode_index", "task_index", "frame_index", "index", "timestamp",
                      "observation.state", "action"], count, deadline)
        _alignment(episode, rows[:STEPS])
        if len(rows) != count or any(
                (r["episode_index"], r["task_index"], r["index"], r["frame_index"]) != (0, 0, i, i)
                or not abs(r["timestamp"] - i/FPS) <= TOLERANCE for i, r in enumerate(rows)):
            raise ValueError
        q = np.array([r["observation.state"] for r in rows], dtype=np.float32)
        a = np.array([r["action"] for r in rows], dtype=np.float64)
        for data in (q, a):
            if (data.shape != (count, 14) or not np.isfinite(data).all() or
                    data[:, [6, 13]].min() < 0 or data[:, [6, 13]].max() > 1):
                raise ValueError
        stage = "recorded-moving-heights"
        z = heights(q.copy())
        if z.shape != (count, 2) or not np.isfinite(z).all():
            raise ValueError
        stage = "recorded-moving-selection"
        selected = _cycles(q, z)
        timing = [_lag(a[:, j].tolist(), q[:, j].tolist()) for j in range(14)]
        stage = "recorded-moving-task"
        tasks = _rows("meta/tasks_annotated.parquet", ["episode_index", "task"], 20, deadline)
        prompt, = [r["task"] for r in tasks if r["episode_index"] == 0]
        if not isinstance(prompt, str) or not prompt.strip():
            raise ValueError

        streams, offsets = [], []
        for view in VIEWS:
            stage = "recorded-moving-video-" + view
            key = f"videos/observation.images.{view}/"
            seconds = [episode[key+"from_timestamp"] + rows[i]["timestamp"] for _, _, i in selected]
            if seconds[-1] >= episode[key+"to_timestamp"]:
                raise ValueError
            stream, error = _frames(view, seconds, deadline)
            streams.append(stream)
            offsets.append(error)

        stage = "recorded-moving-inference"
        windows = []
        totals = {}
        for n, (phase, arm, i) in enumerate(selected):
            images = [s[n] for s in streams]
            if len({im.tobytes() for im in images}) != len(VIEWS):
                raise ValueError
            model.reset(123)
            prediction = model.infer(images, q[i].copy(), prompt)
            if (prediction.shape != (STEPS, 14) or prediction.dtype != np.float32 or
                    not np.isfinite(prediction).all()):
                raise ValueError
            last, grip = i+STEPS-1, 7*arm+6
            errors = _errors(a[i:i+STEPS], prediction, q[i])
            direction = _direction(q[i], a[last], prediction[-1])
            window = dict(phase=phase, side=("left", "right")[arm], frame_index=i,
                          dz_m=float(z[last, arm]-z[i, arm]),
                          aperture_change=float(q[last, grip]-q[i, grip]), **errors, **direction)
            if n % 3:
                # Changes in the three input views are a framing diagnostic.
                # They cannot establish camera calibration by themselves.
                window["image_change_rgb"] = [
                    float(np.abs(s[n].astype(np.int16)-s[n-1]).mean()) for s in streams]
            windows.append(window)
            for k, value in direction.items():
                totals[k] = totals.get(k, 0) + value
        means = {k: sum(w[k] for w in windows)/len(windows) for k in errors}
        metrics = dict(dataset=DATASET, revision=REVISION, episode_index=0, fps=FPS, seed=123,
                       samples=len(windows), cycles=len(windows)//3, analyzed_frames=count,
                       max_sync_error_s=max(offsets), windows=windows, **means, **totals,
                       lag_frames=[v[0] for v in timing], correlation=[v[1] for v in timing])
        sheet = np.concatenate(streams, axis=2).reshape(-1, 1920, 3)
        return metrics, sheet
    except Exception:
        raise RuntimeError(stage) from None


def _episodes(deadline):
    """Read the two small data shards once, independently of the video shards."""
    import numpy as np
    import pyarrow.parquet as pq

    info = json.loads(_read("meta/info.json", 32_768, deadline))
    _schema(info)
    fields = ["episode_index", "length", "data/chunk_index", "data/file_index"]
    fields.extend(f"videos/observation.images.{v}/{field}" for v in VIEWS
                  for field in ("chunk_index", "file_index", "from_timestamp", "to_timestamp"))
    episodes = [row for i in (0, 1) for row in
                _rows(f"meta/episodes/chunk-000/file-{i:03d}.parquet", fields, 20, deadline)]
    episodes.sort(key=lambda row: row["episode_index"])
    if info["total_episodes"] != 20 or [r["episode_index"] for r in episodes] != list(range(20)):
        raise ValueError
    shards = {}
    for row in episodes:
        shard, n = row["data/file_index"], row["length"]
        if row["data/chunk_index"] != 0 or shard not in (0, 1) or not STEPS <= n <= 30_000:
            raise ValueError
        if shard not in shards:
            raw = _read(f"data/chunk-000/file-{shard:03d}.parquet", 4_000_000, deadline)
            shards[shard] = pq.ParquetFile(io.BytesIO(raw)).read(use_threads=False)
        table = shards[shard]
        ids = np.flatnonzero(table["episode_index"].to_numpy() == row["episode_index"])
        if len(ids) != n or ids[-1]-ids[0]+1 != n:
            raise ValueError
        data = table.slice(int(ids[0]), n)
        times = data["timestamp"].to_numpy()
        if (not np.array_equal(data["frame_index"].to_numpy(), np.arange(n)) or
                not np.all(np.abs(times-np.arange(n)/FPS) <= TOLERANCE)):
            raise ValueError
        q = np.array(data["observation.state"].to_pylist(), dtype=np.float32)
        a = np.array(data["action"].to_pylist(), dtype=np.float64)
        for x in (q, a):
            if (x.shape != (n, 14) or not np.isfinite(x).all() or
                    x[:, [6, 13]].min() < 0 or x[:, [6, 13]].max() > 1):
                raise ValueError
        yield row, q, a, times


def _right_selection(episodes, heights, metrics, deadline):
    """Prefer the first full cycle. Keep the first moving window as a fallback."""
    import numpy as np

    fallback = None
    batch = -1
    for row, q, a, times in episodes:
        if time.monotonic() >= deadline:
            raise TimeoutError
        # Exclude the entire prefix already examined by moving().
        start = 0 if row["episode_index"] else FPS*60
        metrics["episodes_scanned"] += 1
        if len(q)-start < STEPS:
            continue
        change = q[start+STEPS-1:, 7:] - q[start:len(q)-STEPS+1, 7:]
        joint = np.abs(change[:, :6]).max(axis=1)
        grip = change[:, 6]
        metrics["max_joint_motion_rad"] = max(metrics["max_joint_motion_rad"], float(joint.max()))
        metrics["max_aperture_motion"] = max(metrics["max_aperture_motion"], float(np.abs(grip).max()))
        active = np.flatnonzero((joint >= .05) | (np.abs(grip) >= .10))
        if not len(active) or (fallback is not None and grip.min() > -.15):
            continue
        batch += 1
        z = heights(q.copy())
        if z.shape != (len(q), 2) or not np.isfinite(z).all():
            raise ValueError
        example = row, q, a, times, z, batch
        if fallback is None:
            fallback = example, [("motion", start + int(active[0]))]
        if grip.min() <= -.15:
            try:
                selected = _cycles(q[start:], z[start:], arms=(1,))
            except ValueError:
                continue
            return example, [(phase, start+i) for phase, _, i in selected[:3]]
    return fallback


def right_motion(model, heights):
    """Check the right hand without making the optional probe a launch prerequisite.

    Scan the remaining session in recording order. If there is no right
    cycle, select the first 16-frame change of 0.05 rad in a right joint
    or 0.10 in right aperture. All direction counts here refer to the right.
    """
    metrics = dict(dataset=DATASET, revision=REVISION, fps=FPS, selection="none", samples=0,
                   episodes_scanned=0, max_joint_motion_rad=0., max_aperture_motion=0., windows=[])
    stage = "right-selection"
    try:
        deadline = time.monotonic() + 90
        choice = _right_selection(_episodes(deadline), heights, metrics, deadline)
        if choice is None:
            return dict(metrics, status="no-motion"), None
        (episode, q, a, times, z, batch), selected = choice
        number = episode["episode_index"]
        start = 0 if number else FPS*60
        stage = "right-measurements"
        timing = [_lag(a[start:, j].tolist(), q[start:, j].tolist()) for j in range(14)]
        windows = []
        for phase, i in selected:
            last = i+STEPS-1
            observed = _direction(q[i, 7:], a[last, 7:], q[last, 7:])
            windows.append(dict(phase=phase, side="right", frame_index=i,
                                dz_m=float(z[last, 1]-z[i, 1]),
                                aperture_change=float(q[last, 13]-q[i, 13]),
                                **{"measured_"+k: v for k, v in observed.items()}))
        metrics.update(episode_index=number, selection="cycle" if len(selected) == 3 else "motion",
                       pose_batch=batch, samples=len(selected), analyzed_frames=len(q)-start,
                       lag_frames=[x for x, _ in timing], correlation=[r for _, r in timing],
                       status="measured", windows=windows)
        if model is None:
            return metrics, None

        stage = "right-task"
        import numpy as np

        tasks = _rows("meta/tasks_annotated.parquet", ["episode_index", "task"], 20, deadline)
        prompt, = [r["task"] for r in tasks if r["episode_index"] == number]
        if not isinstance(prompt, str) or not prompt.strip():
            raise ValueError
        streams, offsets = [], []
        for view in VIEWS:
            stage = "right-video-"+view
            key = f"videos/observation.images.{view}/"
            shard = episode[key+"file_index"]
            if episode[key+"chunk_index"] != 0 or shard not in range(4):
                raise ValueError
            seconds = [episode[key+"from_timestamp"] + float(times[i]) for _, i in selected]
            if not 0 <= seconds[0] <= seconds[-1] < episode[key+"to_timestamp"]:
                raise ValueError
            stream, offset = _frames(view, seconds, deadline, shard)
            streams.append(stream)
            offsets.append(offset)

        stage = "right-inference"
        results = []
        for n, (_, i) in enumerate(selected):
            images = [s[n] for s in streams]
            if len({im.tobytes() for im in images}) != len(VIEWS):
                raise ValueError
            model.reset(123)
            prediction = model.infer(images, q[i].copy(), prompt)
            if (prediction.shape != (STEPS, 14) or prediction.dtype != np.float32 or
                    not np.isfinite(prediction).all()):
                raise ValueError
            targets = a[i:i+STEPS]
            errors = _errors(targets, prediction, q[i])
            for prefix, estimate in (("", prediction), ("hold_", q[i])):
                errors[prefix+"right_joint_mae_rad"] = float(np.abs(targets-estimate)[:, 7:13].mean())
            direction = _direction(q[i, 7:], targets[-1, 7:], prediction[-1, 7:])
            results.append(dict(windows[n], **errors, **direction))
        means = {k: sum(r[k] for r in results)/len(results) for k in errors}
        totals = {k: sum(r[k] for r in results) for k in direction}
        sheet = np.concatenate(streams, axis=2).reshape(-1, 1920, 3)
        return dict(metrics, status="inferred", windows=results, seed=123,
                    max_sync_error_s=max(offsets), **means, **totals), sheet
    except Exception:
        # Preserve any measured timing if the separate camera check fails.
        return dict(metrics, status="unavailable", unavailable=stage), None
