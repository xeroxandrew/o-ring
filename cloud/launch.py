"""PowerShell entry point. All amounts and infrastructure settings stay private."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import contextlib
from datetime import UTC, datetime
from decimal import Decimal
import hashlib
import json
import os
from pathlib import Path
import re
import secrets
import subprocess
import sys
import tempfile
import threading
import time
import warnings

from cloud import artifacts
from cloud.trials import DUAL_ARM, SHALLOW
from cloud.worker import (BOUNDED, COLLECTION, CPU_OFFSETS, DIAGNOSTICS, GPU, HANDOFF_CONTACT, HANDOFF_SWEEPS,
                          INFERENCE, LATERAL, LIVE_OFFSETS, PAIRED, PARALLEL, POLICY, REPLANS, TRAINING,
                          worker_cores, worker_memory_gib, worker_timeout)

PRIVATE = Path(".private")
LEDGER = PRIVATE / "ledger.jsonl"
SETTINGS = PRIVATE / "limits.json"
VOLUME = PRIVATE / "volume.txt"
RECORDINGS = PRIVATE / "recordings.jsonl"
REPO = "xeroxandrew/o-ring"
REQUIRES_BEND = ("tolerance", "margin", *SHALLOW, *DUAL_ARM)
EXTRACTION = ("flank", "lift", "replay", "seat", "clasp", "bend", *REQUIRES_BEND)
PHASE = {"reference": "reference", "station": "station", "contact": "station", "lora": "adaptation",
         "paired": "validation", "approach": "approach", "approachcheck": "approach",
         "handoffseed": "handoffcontact",
         **{name: "replan" if name in REPLANS else name for name in (*DIAGNOSTICS, *HANDOFF_SWEEPS)},
         "isolate": "adjust", "wrist": "lateral",
         **dict.fromkeys(COLLECTION, "collection"),
         **dict.fromkeys(POLICY, "policy"),
         **dict.fromkeys(EXTRACTION, "extraction")}


class Blocked(Exception):
    """Only use fixed, safe messages here."""


def now():
    return datetime.now(UTC).isoformat()


def amount(value):
    value = Decimal(str(value))
    if not value.is_finite() or value < 0:
        raise Blocked("Invalid private amount.")
    return value


def estimate(cfg, experiment=None):
    if experiment is None and cfg.get("phase") == "policy":
        experiment = "pi05refined"
    if experiment is None and cfg.get("phase") == "collection":
        experiment = "collect"
    if experiment is None and cfg.get("phase") == "adaptation":
        experiment = "lora"
    if experiment is None and cfg.get("phase") == "validation":
        experiment = "paired"
    if experiment is None and cfg.get("phase") == "approach":
        experiment = "approach"
    if experiment is None and cfg.get("phase") == "handoffcontact":
        experiment = "handoffseed"
    if experiment is None and cfg.get("phase") == "replan":
        experiment = "steer"
    if experiment is None and cfg.get("phase") in (*DIAGNOSTICS, *HANDOFF_SWEEPS):
        experiment = cfg["phase"]
    # A phase-wide estimate covers the widest sweep. Each reservation uses
    # the actual experiment's worker limits.
    phase_wide = experiment is None and cfg.get("phase") == "extraction"
    runs = EXTRACTION if phase_wide else (experiment,)
    cores = max(map(worker_cores, runs))
    timeout = max(map(worker_timeout, runs))
    gpu = experiment in GPU
    rate = cores * amount(cfg["cpu_second"]) + worker_memory_gib(experiment) * amount(cfg["gib_second"])
    if gpu:
        rate += amount(cfg["gpu_second"])
        if not amount(cfg["gpu_second"]):
            raise Blocked("Check GPU pricing.")
    if rate <= 0:
        raise Blocked("Check pricing.")
    # Reserve separately for image builds, transfers, storage and platform restarts.
    overhead = amount(cfg["gpu_overhead" if gpu else "overhead_reserve"])
    return rate * (timeout * 2 // 5), rate * (timeout + 120 + 2) + overhead


def _interval_peak(rows, runs):
    """Include all usage from the first launch through the next group's first reservation."""
    first, last = rows.index(runs[0]), rows.index(runs[-1])
    end = next((i+1 for i in range(last+1, len(rows)) if rows[i]["event"] == "reserve"), len(rows))
    fields = ("workspace_metered", "conservative_gross", "resource_sum", "reading", "peak_workspace_meter", "prior_peak")
    return max(amount(r.get(k, 0)) for r in rows[first:end]
               if r["event"] in ("reserve", "meter", "review", "observation") for k in fields)


def outstanding(rows, phase):
    """Only settle unused headroom from a completed, previously approved phase."""
    total = Decimal(0)
    groups, complete, failed, settled = {}, set(), set(), {}
    credited = set()
    for index, row in enumerate(rows):
        event = row["event"]
        if event == "reserve":
            name = row.get("phase", "reference")
            if name in settled:
                raise Blocked("Reopened settled phase.")
            groups.setdefault(name, []).append(row)
            total += amount(row["amount"])
        elif event in ("complete", "failed") and "artifact_id" in row:
            if event == "failed" and row["artifact_id"] in credited:
                raise Blocked("Failure after reservation settlement.")
            (complete if event == "complete" else failed).add(row["artifact_id"])
        elif event == "settle":
            name = row["phase"]
            runs = groups.get(name, [])
            ids = [r["artifact_id"] for r in runs]
            # A failed run keeps its entire reservation even if later recovered.
            # Older approvals without a failed list may only settle clean phases.
            retained = [key for key in ids if key in failed]
            successes = [key for key in ids if key not in failed]
            release = amount(row["release"])
            # Later approvals must name the cumulative amount already released.
            # Replaying an old approval cannot release the same amount twice.
            previous, last_meter = settled.get(name, (Decimal(0), Decimal(0)))
            if (name == phase or amount(row.get("previous_release", 0)) != previous
                    or not successes or successes != row.get("completed") or retained != row.get("failed", [])
                    or len(set(ids)) != len(ids) or not set(successes) <= complete
                    or row["approved"] is not True or not release):
                raise Blocked("Invalid reservation settlement.")
            # Count even unrelated usage since the first reservation against
            # this group. Never credit a failed or still running worker.
            gross = amount(row["workspace_metered"])
            start = amount(runs[0]["workspace_metered"])
            cumulative = previous + release
            available = sum(amount(r["amount"]) for r in runs if r["artifact_id"] not in failed)
            if (gross < last_meter or gross < max(amount(r["workspace_metered"]) for r in runs)
                    or retained and gross < _interval_peak(rows[:index], runs)
                    or cumulative + gross - start > available):
                raise Blocked("Settlement exceeds unused reservations.")
            total -= release
            credited.update(successes)
            settled[name] = cumulative, gross
    return total


def check(cfg, rows, metered, billed, experiment=None):
    if cfg["overage_checks_passed"] is not True or billed != 0:
        raise Blocked("Confirm provider overage protection and net charges.")
    expiry = datetime.fromisoformat(cfg["approved_until_utc"])
    if expiry <= datetime.now(UTC):
        raise Blocked("Recheck credits, provider limits and rates before continuing.")
    phase = cfg.get("phase", "reference")
    if (phase == "approach") != (PHASE.get(experiment) == "approach"):
        raise Blocked("Expected the approved approach phase.")
    if (phase in DIAGNOSTICS or experiment in DIAGNOSTICS) and phase != PHASE.get(experiment):
        raise Blocked("Expected the approved controller comparison.")
    if (phase in HANDOFF_SWEEPS or experiment in HANDOFF_CONTACT) and PHASE.get(experiment) != phase:
        raise Blocked("Expected the approved handoff contact checks.")
    if experiment == "approachcheck" and cfg.get("allow_comparison") is not True:
        raise Blocked("The allocation excludes the approach comparison.")
    gpu = experiment in GPU
    reserve = amount(cfg["gpu_reserve" if gpu else "per_run_reserve"])
    if reserve < estimate(cfg, experiment)[1]:
        raise Blocked("Reservation below conservative estimate.")
    lifetime = [row for row in rows if row["event"] == "reserve"]
    runs = [row for row in lifetime if row.get("phase", "reference") == phase]
    if (phase == "adaptation") != (experiment == "lora"):
        raise Blocked("Expected the approved training phase.")
    if (phase == "validation") != (experiment == "paired"):
        raise Blocked("Expected the approved evaluation phase.")
    if phase in ("policy", "handoffcontact", "replan", "adjust"):
        if phase == "policy" and experiment not in POLICY:
            raise Blocked("Expected a policy run.")
        same = sum((r["experiment"] in GPU) == gpu for r in runs)
        if same >= cfg["gpu_runs" if gpu else "cpu_runs"]:
            raise Blocked("Phase run limit reached for this worker type.")
    if len(runs) >= cfg["max_runs"]:
        raise Blocked("Phase run limit reached.")
    if outstanding(rows, phase) + reserve > amount(cfg["lifetime_limit"]):
        raise Blocked("Lifetime reservation limit reached.")
    reserved = sum(amount(row["amount"]) for row in runs)
    limit = min(amount(cfg[k]) for k in ("allocation", "lifetime_limit", "verified_credit"))
    baseline = amount(cfg["cycle_baseline"])
    cap = amount(cfg["workspace_limit"])
    if metered < baseline or cap > baseline + amount(cfg["verified_credit"]):
        raise Blocked("Workspace limit or cycle requires a new review.")
    used = max(reserved, metered - baseline)
    if used + reserve > limit or baseline + used + reserve > cap:
        raise Blocked("Insufficient approved headroom.")
    if (used + reserve) * 5 >= limit * 4:
        print("Warning: nearing allocation limit.")
    return reserve


def record(event, **fields):
    with LEDGER.open("a", encoding="utf-8") as stream:
        print(json.dumps(dict(event=event, utc=now(), **fields), sort_keys=True), file=stream)


def usage():
    import modal
    summary = modal.Workspace.from_context().billing.summary()
    # Resource line items can update before the cycle total. Never add the
    # same usage twice or free a reservation based on the smaller reading.
    total = amount(summary.metered_cost)
    line_items = sum(amount(x) for x in summary.metered_cost_breakdown.values())
    return max(total, line_items), amount(summary.billed_cost), total, line_items


def command(*args):
    # Never stream Git or GitHub diagnostics, which can include private URLs.
    return subprocess.run(args, capture_output=True, check=True, timeout=120,
                          stdin=subprocess.DEVNULL).stdout.strip()


@contextlib.contextmanager
def _deadline(app, experiment="bounded"):
    # Infrastructure restarts get a new function timeout, even with retries=0.
    # One deadline covers the whole batch, including replacement containers.
    seconds = worker_timeout(experiment)
    deadline = time.time() + seconds
    timer = threading.Timer(seconds, app.stop)
    timer.start()
    try:
        yield deadline
    finally:
        timer.cancel()


def _bounded_call(app, job, *args, **kwargs):
    with _deadline(app) as deadline:
        return job.remote(*args, deadline=deadline, **kwargs)


def current_source():
    if command("git", "status", "--porcelain", "--untracked-files=normal"):
        raise Blocked("Review and commit the source before launching.")
    return command("git", "rev-parse", "HEAD").decode("ascii")


def draft_id(tag):
    if not artifacts.VIDEO_TAG.fullmatch(tag or ""):
        raise Blocked("Station runs require --video-draft with an existing station release tag.")
    origin = command("git", "remote", "get-url", "origin").decode("ascii")
    if not re.fullmatch(r"(?:https://github\.com/|git@github\.com:|ssh://git@github\.com/)"
                        + re.escape(REPO) + r"(?:\.git)?", origin):
        raise Blocked("Unexpected Git origin for station video.")
    release = json.loads(command("gh", "release", "view", tag, "--repo", "github.com/" + REPO,
                                 "--json", "databaseId,isDraft,tagName"))
    if (release["isDraft"] is not True or release["tagName"] != tag
            or type(release["databaseId"]) is not int or release["databaseId"] <= 0):
        raise Blocked("Expected a draft release for this tag.")
    return release["databaseId"]


def recording_name(tool, plate, public):
    # Replays from distinct runs can have byte-identical MP4s.
    source = f"{public['video']['sha256']}:{public['git_commit']}:{public['created_at']}"
    suffix = hashlib.sha256(source.encode("ascii")).hexdigest()[:12]
    return f"{tool}-{plate.lower()}-{suffix}"


def upload_video(tag, draft, public, clip):
    if not isinstance(clip, bytes) or len(clip) > artifacts.VIDEO_LIMIT or clip[4:8] != b"ftyp":
        raise Blocked("Invalid station video.")
    digest = hashlib.sha256(clip).hexdigest()
    if public.get("video") != {"tag": tag, "sha256": digest, "size_bytes": len(clip)}:
        raise Blocked("Station video differs from the verified record.")
    name = public["artifact_id"] + ".mp4"
    with tempfile.TemporaryDirectory() as work:
        path = Path(work) / name
        path.write_bytes(clip)
        if draft_id(tag) != draft:
            raise Blocked("Draft release changed during simulation.")
        command("gh", "release", "upload", tag, str(path), "--repo", "github.com/" + REPO)
    release = json.loads(command("gh", "api", "--hostname", "github.com",
                                 f"repos/{REPO}/releases/{draft}"))
    matches = [a for a in release["assets"] if a["name"] == name]
    if (release["draft"] is not True or release["tag_name"] != tag or len(matches) != 1
            or matches[0]["state"] != "uploaded" or matches[0]["size"] != len(clip)
            or matches[0].get("digest") != "sha256:" + digest):
        raise Blocked("GitHub draft video verification failed.")


def volume_name(create=False):
    if create and not VOLUME.exists():
        with VOLUME.open("x", encoding="ascii") as stream:
            stream.write("ref-" + secrets.token_hex(12))
    return VOLUME.read_text(encoding="ascii").strip()


def reconcile():
    gross, billed, total, items = usage()
    record("meter", workspace_metered=str(total), workspace_billed=str(billed),
           resource_sum=str(items), conservative_gross=str(gross))
    print(f"Workspace metered {total:.8f}, items {items:.8f}, billed {billed:.8f}. Provider readings may lag.")


def _reconcile_after_run():
    try:
        reconcile()
    except Exception:
        print("Reconciliation pending. Reservation retained.")


def _adapter_source(rows, pins, raw_index, reload):
    from cloud import adapt, ten

    ten.validate(pins)
    if not any(r["event"] == "complete" and r.get("index_sha256") == hashlib.sha256(raw_index).hexdigest()
               and r.get("windows") == {"train": 1512, "validation": 504, "test": 504} for r in rows):
        raise Blocked("Missing full pilot readback.")
    previous = [r for r in rows if r["event"] == "complete" and r.get("experiment") == "lora"
                and r["summary"]["updates"] == 1 and r["summary"]["protocol"]["split"] == adapt.digest(pins)]
    if len(previous) != int(reload):
        raise Blocked("Expected one previous update for --reload and none for training.")
    if not previous:
        return None, None
    parent = previous[0]
    adapt.validate(parent["summary"], pins, parent["commit"])
    return parent["artifact_id"], parent["summary"]


def _validation_source(rows):
    from cloud import adapt

    raw = (PRIVATE / "pilot-index.json").read_bytes()
    pins = json.loads(raw)
    key, summary = _adapter_source(rows, pins, raw, True)
    checks = [r for r in rows if r["event"] == "complete" and r.get("experiment") == "lora"
              and r["summary"].get("parent") == adapt.digest(summary)]
    if not checks:
        raise Blocked("Verify the saved adapter on a fresh worker first.")
    adapt.validate(checks[-1]["summary"], pins, checks[-1]["commit"], summary)
    return dict(pins=pins, key=key, summary=summary)


def _approach_source(rows, experiment, reload=False):
    """Use the original one-step parent for training and its verified continuation for evaluation."""
    from cloud import adapt, approach

    source = _validation_source(rows)
    completed = [r for r in rows if r["event"] == "complete" and r.get("experiment") == "approach"]
    trained = [r for r in completed if r["summary"]["updates"] != 0]
    comparison = experiment == "approachcheck"
    if len(trained) != int(reload or comparison):
        raise Blocked("Expected one completed approach run for reload or comparison and none for training.")
    if not trained:
        return source, None
    run = trained[0]
    pins, parent = source["pins"], source["summary"]
    summary = run["summary"]
    approach.validate(summary, pins, run["commit"], parent)
    continued = dict(key=run["artifact_id"], summary=summary)
    if not comparison:
        return source, continued
    checks = [r for r in completed if r["summary"]["updates"] == 0 and r["artifact_id"] != continued["key"]
              and r["summary"].get("parent") == adapt.digest(summary)]
    if not checks:
        raise Blocked("Verify the continued adapter on a fresh worker first.")
    approach.validate(checks[-1]["summary"], pins, checks[-1]["commit"], parent, summary)
    return dict(continued, pins=pins, parent=parent, controller="primed"), None


def _handoff_retry(plate, recording, source):
    """Pin the initial chunks and select only handoffs with an invalid overlap."""
    from cloud import adapt, pi05, policy, slides, validation

    owner = lookup(recording)
    if (owner["name"] != artifacts._RECORDINGS["armhandoff"]["name"]
            or recording_name("hook", plate, owner) != recording):
        raise Blocked("Expected an arm handoff recording from the same plate.")
    verified, raw = artifacts.read_remote(volume_name(), owner["artifact_id"], "summary.json")
    report = json.loads(raw)
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, weights=pi05.REVISION, openpi=pi05.OPENPI,
                    split=adapt.digest(source["pins"]), references=list(slides.RECORDINGS[plate]),
                    adapters=[source[k]["adapter"] for k in ("parent", "summary")], controller="primed",
                    horizon=16, scripted_arm_indices=[0, 1], learned_grippers=True,
                    fps=30, chunk=16, window=4, first_ratio=16, nodes=96, prompt=policy.PROMPTS["ring"])
    dt = 6.25e-6
    if (verified != owner or report["experiment"] != "armhandoff" or report["plate"] != plate
            or report["tool"] != "hook" or report["replay_identical"] is not True or report["timestep_s"] != dt
            or report["protocol"] != protocol or len(report["results"]) != 10
            or report["steps"] != sum(r["steps"] for r in report["results"])):
        raise Blocked("Changed arm handoff baseline.")
    rows = {r["case"]: r for r in report["results"]}
    prefixes = {}
    cases = []
    for case, _ in validation.cases(plate)[::2]:
        mode, seed = case["mode"], case["seed"]
        script = rows[mode+"-script"]
        if (script["variant"] != "script" or script["mode"] != mode or script["seed"] != seed
                or script["steps"] != 165328 or script["dt_s"] != dt or script["outcome"] != "prefix"):
            raise Blocked("Incomplete handoff script.")
        for label in slides.LABELS:
            ref = source["refs"][mode+"-"+label]
            for variant in ("control", "handoff"):
                key = f"{mode}-{label}-{variant}"
                item = rows[key]
                steps = item["steps"]
                if ((item["mode"], item["label"], item["seed"], item["variant"]) != (mode, label, seed, variant)
                        or item["dt_s"] != dt or not 1 <= steps <= 165328
                        or item["elapsed_s"] != (steps-15*min(steps, 85328)/16)*dt
                        or adapt.digest(item["calls"][0]) != ref["first_call"]
                        or variant == "control" and adapt.digest(item["calls"]) != ref["control_calls"]
                        or not re.fullmatch(r"[0-9a-f]{64}", item["initial_sha256"])):
                    raise Blocked("Changed handoff input or clock.")
                prefixes[key] = item["initial_sha256"]
                if variant == "handoff" and item["outcome"] == "invalid_overlap":
                    cases.append([mode, label])
    return dict(recording=recording, prefixes=prefixes, cases=cases, refs=source["refs"])


def _handoff_pair(recordings, source, prior):
    """Use one offline worker for at most four failed comparisons across A and B."""
    from cloud import slides

    baselines = {p: slides.source(p, source, prior, lookup, volume_name(), frames=16) for p in ("A", "B")}
    retry = {p: _handoff_retry(p, key, baselines[p])
             for p, key in zip(("A", "B"), recordings.split(","), strict=True)}
    if not 1 <= sum(len(r["cases"]) for r in retry.values()) <= 4:
        raise Blocked("Expected one to four handoff overlaps to refine.")
    return dict(baselines["A"], retry=retry)


def _adapter_result(volume, key, commit, source, report, previous, *, experiment="lora"):
    import modal
    from cloud import adapt

    if experiment == "approach":
        from cloud import approach
        approach.validate(report, source["pins"], commit, source["summary"], previous)
    else:
        adapt.validate(report, source, commit, previous)
    remote = modal.Volume.from_name(volume)
    raw = bytearray()
    for block in remote.read_file(f"adapters/{key}/summary.json"):
        if len(raw)+len(block) > 65536:
            raise ValueError("Unexpected report size")
        raw.extend(block)
    if adapt.digest(json.loads(raw)) != adapt.digest(report):
        raise ValueError("Changed adapter report")
    record("complete", experiment=experiment, artifact_id=key, commit=commit, summary=report)
    print("Verified LoRA", "reload" if previous else "update", "on ten demonstrations.")


def _publish(result, volume, key, commit, plate, tool, video_draft, draft):
    public = artifacts.validate_public(result["record"] if draft is not None else result)
    if public["artifact_id"] != key or public["git_commit"] != commit:
        raise Blocked("Run provenance mismatch.")
    # Verify the private bundle before sending any recording to GitHub.
    persisted, _ = artifacts.read_remote(volume, key)
    if persisted != public:
        raise Blocked("Persisted metadata mismatch.")
    entry = public
    if draft is not None:
        entry = artifacts.recording(public, recording_name(tool, plate, public))
        artifacts.merge(public, RECORDINGS, private=True)
        upload_video(video_draft, draft, entry, result["video"])
    artifacts.merge(entry)
    record("complete", artifact_id=key)
    print(f"Verified {entry['artifact_id']}. Review the public index before committing.")


def _batch_starts(experiment, plate, grid):
    starts = [(plate, grid)]
    if experiment == "isolate":
        from cloud import isolate
        if (plate, grid) == ("B", "all"):
            starts = [("B", g) for g in ("core16", "core32", "speed16", "speed32")]
        valid = all(isolate.valid_grid(p, g) for p, g in starts)
    elif experiment in (*LIVE_OFFSETS, "receiver", *LATERAL):
        if experiment == "receiver":
            from cloud.receiver import valid_grid
        else:
            from cloud.offset import valid_grid
        if (plate, grid) == ("AB", "all"):
            starts = [("A", "valid1"), ("A", "valid2"), ("B", "valid1")]
        valid = all(valid_grid(p, g) for p, g in starts)
    else:
        from cloud import replan
        groups = {"cross": ("fixed", "repeat"), "retention": ("core", "mix")}[experiment]
        if plate == "AB" and (grid in groups or experiment == "retention" and grid == "all"):
            selected = groups if grid == "all" else (grid,)
            starts = [(p, group+i) for group in selected for p, i in (("A", "1"), ("A", "2"), ("B", "1"))]
        valid = all(replan.valid_grid(p, experiment, g) for p, g in starts)
    if not valid:
        raise Blocked("Expected a comparison group or a single grid matching this plate.")
    return starts


def _launch_batch(cfg, rows, experiment, starts, pins, commit, video_draft, draft):
    from cloud.worker import make_job

    volume = volume_name()
    inputs = {}
    adapters = {}
    if experiment in LATERAL:
        from cloud.lateral import check_source, source
    elif experiment == "receiver":
        from cloud.receiver import check_source, source
    elif experiment == "isolate":
        from cloud.isolate import check_source, source
    elif experiment in LIVE_OFFSETS:
        from cloud.offset import check_source, source
        continued, _ = _approach_source(rows, "approachcheck")
        prior = _validation_source(rows)
        if (continued["pins"] != pins or prior["pins"] != pins or prior["summary"] != continued["parent"]
                or continued["key"] == prior["key"] or continued["controller"] != "primed"):
            raise Blocked("Changed offset comparison adapters or pilot.")
        adapters = dict(key=continued["key"], summary=continued["summary"],
                        parent=continued["parent"], prior_key=prior["key"])
    else:
        from cloud import replan
        source = replan.retention_source if experiment == "retention" else replan.cross_source
    options = {experiment: True} if experiment in ("adjust", "livearms") else {}
    if experiment in LATERAL:
        options = dict(wrist=experiment == "wrist")
    for plate, grid in starts:
        try:
            replay = dict(source(plate, grid, pins, lookup, volume, **options), **adapters)
            if experiment in (*LIVE_OFFSETS, *CPU_OFFSETS):
                check_source(plate, replay)
        except (IndexError, KeyError, OSError, StopIteration, TypeError, ValueError):
            raise Blocked("Unable to verify the seating recordings.") from None
        if (replay.get("controller") != "primed" or replay.get("experiment") != experiment
                or replay.get("grid") != grid or replay.get("pins") != pins
                or experiment in CPU_OFFSETS and any(k in replay for k in ("key", "summary", "parent", "prior_key"))):
            raise Blocked("Changed seating comparison.")
        inputs[artifacts.new_id()] = plate, grid, replay
    if len(inputs) != len(starts):
        raise Blocked("Expected distinct run identifiers.")

    # Check the full batch before writing the first reservation. Account for
    # pending inputs on both sides of max(reserved, metered - baseline).
    metered, billed, _, _ = usage()
    pending, reservations = Decimal(0), []
    for key, (plate, grid, _) in inputs.items():
        reserve = check(cfg, rows + reservations, metered + pending, billed, experiment)
        pending += reserve
        reservations.append(dict(event="reserve", phase=PHASE[experiment], experiment=experiment, plate=plate,
                                 tool="hook", grid=grid, artifact_id=key, commit=commit, amount=str(reserve),
                                 workspace_metered=str(metered), workspace_billed=str(billed)))
    app, job = make_job(volume, experiment)
    for row in reservations:
        record(**row)
        print("Run reserved for", row["artifact_id"], flush=True)

    remaining = set(inputs)
    failed = 0
    try:
        with app.run(), _deadline(app, experiment) as deadline, ThreadPoolExecutor(max_workers=len(inputs)) as pool:
            runs = {pool.submit(job.remote, key, commit, plate, "hook", video_draft,
                                replay=replay, fixed_kernels=True, deadline=deadline): key
                    for key, (plate, _, replay) in inputs.items()}
            # Only the caller writes the ledger, manifests and GitHub draft.
            for run in as_completed(runs):
                key = runs[run]
                plate, grid, _ = inputs[key]
                try:
                    result = run.result()
                    if "failure" in result:
                        stage = result["failure"]
                        print(plate, grid, "Native diagnostic", result.get("detail", ""))
                    else:
                        _publish(result, volume, key, commit, plate, "hook", video_draft, draft)
                        remaining.remove(key)
                        continue
                except Exception as exc:
                    stage = type(exc).__name__
                record("failed", artifact_id=key, stage=stage)
                remaining.remove(key)
                failed += 1
                print(f"{plate} {grid} incomplete at {stage}. Reservation retained.")
    finally:
        for key in remaining:
            record("failed", artifact_id=key, stage="interrupted")
        _reconcile_after_run()
    if failed:
        raise Blocked(f"{failed} {experiment} comparison(s) incomplete. Check the ledger before retrying.")


def launch(cfg, experiment, plate, tool, video_draft=None, replay_from=None, *,
           fixed_kernels=False, reload=False, primed=False, grid=None):
    from cloud.worker import make_job

    phase = PHASE.get(experiment)
    if not phase or cfg.get("phase", "reference") != phase:
        raise Blocked("Experiment differs from the approved allocation.")
    combined = experiment in ("armhandoff", "handoffseed") and plate == "AB"
    sweep = experiment in HANDOFF_SWEEPS
    if experiment in HANDOFF_CONTACT and plate != "AB":
        raise Blocked("Handoff contact checks use both plates.")
    if experiment in PARALLEL:
        starts = _batch_starts(experiment, plate, grid)
    elif experiment in ("speed", *REPLANS):
        from cloud import replan
        if experiment == "speed" and plate == "B" and grid is None:
            grid = "valid1"
        if plate not in ("A", "B") or not grid or not replan.valid_grid(plate, experiment, grid):
            raise Blocked("Expected a replan grid for this plate and experiment.")
    elif not sweep and grid is not None:
        raise Blocked("Only handoff and replan sweeps accept --grid.")
    if combined:
        if not re.fullmatch(r"hook-a-[0-9a-f]{12},hook-b-[0-9a-f]{12}", replay_from or ""):
            raise Blocked("The combined retry requires both baseline recordings in A,B order.")
    elif sweep:
        if not re.fullmatch(r"hook-ab-[0-9a-f]{12}", replay_from or ""):
            raise Blocked("Expected the combined handoff seed recording.")
        if experiment == "handoffcontact":
            from cloud.handoff_contact import GRIDS
        else:
            if experiment == "handoffguards":
                from cloud.handoff_guards import GRIDS, SEED
            else:
                from cloud.handoff_impulse import GRIDS, SEED
            if replay_from != SEED:
                raise Blocked("Expected the original handoff seed.")
        if grid not in GRIDS:
            raise Blocked("Expected a handoff contact grid.")
    elif plate not in ("A", "B") and experiment not in PARALLEL:
        raise Blocked("Use a single development plate.")
    if phase == "collection" and (fixed_kernels is not True or plate not in ("A", "B") or tool != "hook"):
        raise Blocked("Collection requires A or B, the hook and --fixed-kernels.")
    training = experiment in TRAINING
    paired = experiment in PAIRED
    if primed and not paired:
        raise Blocked("Live preview requires paired validation.")
    if experiment in ("approachcheck", *DIAGNOSTICS, *HANDOFF_CONTACT) and primed is not True:
        raise Blocked("Approach validation requires --primed.")
    if (reload and not training) or (training and (fixed_kernels is not True or tool != "hook")):
        raise Blocked("LoRA requires fixed kernels and the original pilot.")
    if paired and (fixed_kernels is not True or tool != "hook"):
        raise Blocked("Paired rollouts require the hook and fixed kernels.")
    if fixed_kernels and experiment not in ("pi05ring", "pi05refined", *TRAINING, *PAIRED, *COLLECTION):
        raise Blocked("This experiment does not accept --fixed-kernels.")
    if (combined or sweep or experiment in ("guardcheck", "impact", "focus", "control", "outward")) != (replay_from is not None):
        raise Blocked("Expected --replay-from only for guardcheck, impact, focus, control, outward or A/B replays.")
    replay = None
    if training or experiment == "readback":
        from cloud.corpus import index
        if plate != "A" or video_draft:
            raise Blocked("Readback checks both plates without rendering. Omit --plate and --video-draft.")
        path = PRIVATE/"pilot-index.json"
        if not path.is_file():
            raise Blocked("Freeze the pilot recording index first.")
        raw_index = path.read_bytes()
        replay = json.loads(raw_index)
        verified = index([s["recording"] for s in replay["sources"]])
        if json.loads(json.dumps(verified)) != replay:
            raise Blocked("The private pilot index differs from the source manifests.")
        plate = "AB"
    elif experiment in ("control", "outward"):
        replay = lookup(replay_from)
        if (not replay_from.startswith(f"hook-{plate.lower()}-")
                or replay["name"] != artifacts._RECORDINGS["collect"]["name"]):
            raise Blocked("Expected a collection recording from the same plate.")
        owner, summary = artifacts.read_remote(volume_name(), replay["artifact_id"], "summary.json")
        if owner != replay:
            raise Blocked("Collection inventory changed.")
        replay = dict(replay, summary_sha256=hashlib.sha256(summary).hexdigest())
    elif replay_from is not None and not (combined or sweep):
        from cloud.policy import guard_inputs

        replay = lookup(replay_from)
        sources = ("pi05ring", "pi05refined") if experiment == "impact" else ("pi05ring",)
        if (not replay_from.startswith(f"hook-{plate.lower()}-")
                or replay["name"] not in {artifacts._RECORDINGS[s]["name"] for s in sources}):
            raise Blocked("Expected a pretrained recording from the same plate.")
        try:
            replay = guard_inputs(volume_name(), replay, plate, experiment)
        except (KeyError, OSError, ValueError) as exc:
            raise Blocked("Unable to verify the original targets and protocol.") from exc
    if phase == "policy" and (plate not in ("A", "B") or tool != "hook" or
                              (experiment in ("stockcheck", "pi05block", "yamcheck") and plate != "A")):
        raise Blocked("Invalid policy fixture.")
    if phase == "extraction" and (plate not in ("A", "B") or tool not in ("hook", "probe")
                                  or (experiment not in ("lift", "replay") and tool != "hook")
                                  or (experiment == "replay" and tool != "probe")):
        raise Blocked("Use A or B. Replay requires the probe. Only lift accepts either tool.")
    station = phase != "reference" and experiment != "readback" and not training
    if station:
        draft = draft_id(video_draft)
    elif video_draft is not None:
        raise Blocked("Only station runs produce release videos.")
    commit = current_source()
    if experiment in ("lift", "replay", "clasp", *REQUIRES_BEND):
        from cloud.gate import check_flanks
        try:
            if experiment in REQUIRES_BEND:
                check_flanks(commit, "bend")
            elif experiment == "clasp":
                check_flanks(commit, "seat")
            else:
                check_flanks(commit)
        except ValueError:
            if experiment in REQUIRES_BEND:
                raise Blocked(f"Verify qualified bend runs on A and B before {experiment}.") from None
            if experiment == "clasp":
                raise Blocked("Verify passing seat runs on A and B before clasp.") from None
            raise Blocked("Verify passing flank runs on A and B with the current physics before lift.") from None
    # Exclusive creation prevents two launches reserving the same headroom.
    lock = PRIVATE / "launch.lock"
    lock.touch(exist_ok=False)
    try:
        rows = [json.loads(line) for line in LEDGER.read_text().splitlines()] if LEDGER.exists() else []
        if phase == "approach":
            source, reload_from = _approach_source(rows, experiment, reload)
            if training and source["pins"] != replay:
                raise Blocked("The pilot index changed during verification.")
            replay = source
            previous = reload_from["summary"] if reload_from else None
        elif training:
            reload_from, previous = _adapter_source(rows, replay, raw_index, reload)
        elif experiment in ("speed", *PARALLEL):
            from cloud import ten
            raw = (PRIVATE/"pilot-index.json").read_bytes()
            digest = hashlib.sha256(raw).hexdigest()
            if not any(r["event"] == "complete" and r.get("index_sha256") == digest
                       for r in rows):
                raise Blocked("Expected the verified pilot index.")
            pins = json.loads(raw)
            ten.validate(pins)
            if experiment in PARALLEL:
                return _launch_batch(cfg, rows, experiment, starts, pins, commit, video_draft, draft)
            replay = dict(pins=pins, controller="primed", experiment="speed", grid=grid)
        elif experiment == "paired":
            replay = dict(_validation_source(rows), controller="primed" if primed else "hold")
        elif sweep:
            try:
                if experiment == "handoffguards":
                    from cloud import handoff_guards
                    replay = handoff_guards.source(replay_from, lookup, volume_name(), _validation_source(rows)["pins"])
                else:
                    from cloud.handoff_contact import sweep_source
                    replay = sweep_source(replay_from, lookup, volume_name())
                replay = dict(replay, grid=grid)
            except (IndexError, KeyError, OSError, TypeError, ValueError):
                raise Blocked("Unable to verify the handoff seed.") from None
        elif experiment in (*DIAGNOSTICS, "handoffseed"):
            from cloud import slides
            source, _ = _approach_source(rows, "approachcheck")
            prior = _validation_source(rows)
            if combined:
                try:
                    replay = _handoff_pair(replay_from, source, prior)
                    if experiment == "handoffseed":
                        from cloud.handoff_contact import seed_source
                        replay = seed_source(replay, lookup, volume_name())
                except (IndexError, KeyError, OSError, TypeError, ValueError):
                    raise Blocked("Unable to verify both original handoffs.") from None
            else:
                try:
                    replay = slides.source(plate, source, prior, lookup, volume_name(),
                                           frames=16 if experiment in ("armhandoff", *BOUNDED) else None)
                    if experiment == "bounded":
                        from cloud import bounded
                        replay = bounded.source(plate, replay, lookup, volume_name())
                    elif experiment in REPLANS:
                        replay = replan.source(plate, replay, lookup, volume_name(), experiment, grid)
                        if replay["experiment"] != experiment or replay["grid"] != grid:
                            raise ValueError("Changed replan selection")
                except (IndexError, KeyError, OSError, TypeError, ValueError):
                    raise Blocked("Unable to verify the recorded comparison.") from None
        if experiment in (*BOUNDED, *HANDOFF_CONTACT) and replay.get("controller") != "primed":
            raise Blocked("Handoff checks require the original controller.")
        metered, billed, _, _ = usage()
        reserved = check(cfg, rows, metered, billed, experiment)
        key = artifacts.new_id()
        volume = volume_name(create=not training and not paired)
        if training:
            from cloud.worker import make_adaptation_job
            app, job = make_adaptation_job(volume, experiment)
        else:
            app, job = make_job(volume, experiment)
        record("reserve", phase=phase, experiment=experiment, plate=plate, tool=tool, artifact_id=key,
               commit=commit, amount=str(reserved),
               workspace_metered=str(metered), workspace_billed=str(billed), **({"grid": grid} if grid else {}))
        print(f"Run reserved for {key}", flush=True)
        try:
            with app.run():
                kwargs = {"replay": replay} if replay is not None else {}
                if fixed_kernels:
                    kwargs["fixed_kernels"] = True
                if training:
                    result = job.remote(key, commit, replay, fixed_kernels=True, reload_from=reload_from)
                elif experiment in BOUNDED:
                    result = _bounded_call(app, job, key, commit, plate, tool, video_draft, **kwargs)
                else:
                    result = job.remote(key, commit, plate, tool, video_draft, **kwargs)
            if "failure" in result:
                record("failed", artifact_id=key, stage=result["failure"])
                print("Adapter diagnostic" if training else "Native diagnostic", result["detail"])
                raise Blocked("Run incomplete at " + result["failure"] + ". Reservation retained.")
            if training:
                return _adapter_result(volume, key, commit, replay, result["summary"], previous, experiment=experiment)
            if experiment == "readback":
                counts = result["counts"]
                expected = {s: len(items)*replay["full_windows_per_episode"] for s, items in replay["splits"].items()}
                if counts != expected or not all(counts.values()):
                    raise Blocked("Incomplete private readback.")
                record("complete", artifact_id=key, windows=counts, index_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
                print("Verified complete windows", counts)
                return
            _publish(result, volume, key, commit, plate, tool, video_draft, draft if station else None)
        except Blocked:
            raise
        except Exception as exc:
            stage = re.search(r"reference stage: (inputs|build|ctest|simulation|report|verification|persistence)\b", str(exc))
            label = stage[1] if stage else type(exc).__name__
            record("failed", artifact_id=key, stage=label)
            raise Blocked("Run incomplete at " + label + ". Reservation retained.") from None
        finally:
            _reconcile_after_run()
    finally:
        lock.unlink()


def lookup(key):
    rows = artifacts.read_manifest()
    if key not in rows:
        raise Blocked("Artifact absent from the public index.")
    expected = rows[key]
    if expected["type"] == "recording":
        local = artifacts.read_manifest(RECORDINGS, private=True)
        matches = [r for r in local.values() if r.get("video") == expected["video"]
                   and r["created_at"] == expected["created_at"]]
        if len(matches) != 1:
            raise Blocked("Missing or ambiguous private recording lookup.")
        expected = matches[0]
        if key.startswith("hook-ab-"):
            # The alias binds the original worker commit. As for single-plate
            # runs, the public index can point at a verified source copy.
            original = artifacts.recording(expected, key)
            if (recording_name("hook", "AB", expected) != key
                    or original != dict(rows[key], git_commit=expected["git_commit"])):
                raise Blocked("Changed arm handoff recording.")
    return expected


def retrieve(key, name):
    expected = lookup(key)
    bundle = expected["artifact_id"]
    result, data = artifacts.read_remote(volume_name(), bundle, name)
    if result != expected:
        raise Blocked("Artifact metadata mismatch.")
    if data is not None:
        if name == "report.html" and key != bundle:
            # Retarget only the verified local player's source and fallback link.
            tag = result["video"]["tag"]
            old = f"/{tag}/{bundle}.mp4".encode("ascii")
            if data.count(old) != 2:
                raise Blocked("Unexpected report video links.")
            data = data.replace(old, f"/{tag}/{key}.mp4".encode("ascii"))
        destination = PRIVATE / "previews" / key
        destination.mkdir(parents=True, exist_ok=True)
        path = destination / name
        if path.exists():
            if path.read_bytes() != data:
                raise Blocked("Different file already exists.")
        else:
            with path.open("xb") as stream:
                stream.write(data)
        print(f"Verified {path.as_posix()}")
    else:
        print(f"All bundle members verified for {key}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    cmds = parser.add_subparsers(required=True, dest="cmd")
    for name in ("estimate", "reconcile"):
        cmds.add_parser(name)
    run = cmds.add_parser("run")
    run.add_argument("experiment", choices=tuple(PHASE), nargs="?", default="reference")
    run.add_argument("--plate", choices=("A", "B", "AB"), default="A",
                     help="AB selects combined handoff, contact or parallel seating, retention and alignment checks.")
    run.add_argument("--tool", choices=("hook", "probe"), default="hook")
    run.add_argument("--video-draft", metavar="TAG", help="Existing GitHub draft for the station MP4")
    run.add_argument("--replay-from", metavar="ID", help="Source recording or comma-separated A,B handoff recordings")
    run.add_argument("--grid", help="Handoff, replan or speed grid. For AB, cross accepts fixed, repeat or measured. "
                                     "Retention accepts core, mix or all. Append a start number to core or mix "
                                     "for a single worker. Offset, adjust, livearms, receiver, lateral and wrist take all for AB, "
                                     "valid1 for A or B, or valid2 for A. Isolate takes B with all, core16, core32, "
                                     "speed16 or speed32.")
    run.add_argument("--fixed-kernels", action="store_true", help="Disable XLA GPU autotuning.")
    run.add_argument("--reload", action="store_true", help="Recheck the private LoRA adapter without training.")
    run.add_argument("--primed", action="store_true", help="Run both policies with the demonstration tracker.")
    cmds.add_parser("verify").add_argument("artifact_id")
    fetch = cmds.add_parser("fetch")
    fetch.add_argument("artifact_id")
    fetch.add_argument("member", choices=artifacts.MEMBERS)
    args = parser.parse_args()
    if args.cmd == "reconcile":
        return reconcile()
    if args.cmd in {"verify", "fetch"}:
        return retrieve(args.artifact_id, getattr(args, "member", None))
    cfg = json.loads(SETTINGS.read_text(encoding="utf-8"))
    expected, upper = estimate(cfg, getattr(args, "experiment", None))
    print(f"Worker estimate {expected:.6f}, conservative planning estimate {upper:.6f}.")
    if args.cmd == "run":
        launch(cfg, args.experiment, args.plate, args.tool, args.video_draft, args.replay_from,
               fixed_kernels=args.fixed_kernels, reload=args.reload, primed=args.primed, grid=args.grid)


if __name__ == "__main__":
    # SDK warnings can contain token identifiers. Keep provider diagnostics
    # away from the terminal, including nested warnings during authentication.
    with warnings.catch_warnings(), open(os.devnull, "w") as sink, contextlib.redirect_stderr(sink):
        warnings.simplefilter("ignore", UserWarning)
        try:
            main()
        except Blocked as exc:
            print(exc)
            sys.exit(1)
        except Exception as exc:
            print(f"Stopped ({type(exc).__name__}). Check private settings, authentication and ledger.")
            sys.exit(1)
