"""Verify the latest completed prerequisite on both plates before reserving a run."""

import json
import re
import subprocess

from cloud import artifacts, launch


def _latest(experiment):
    # A failed numerical screen still produces a completed, indexed measurement.
    # Never search backwards for an older pass when that happens.
    reserved, latest = {}, {}
    for line in launch.LEDGER.read_text(encoding="utf-8").splitlines():
        row = json.loads(line)
        if row["event"] == "reserve" and row.get("experiment") == experiment:
            reserved[row["artifact_id"]] = row
        elif row["event"] == "complete" and row["artifact_id"] in reserved:
            trial = reserved.pop(row["artifact_id"])
            latest[trial["plate"]] = trial
    return latest


def check_flanks(commit, experiment="flank"):
    try:
        kind = {"flank": artifacts._FLANK, "seat": artifacts._SEAT, "bend": artifacts._BEND}[experiment]
        latest = _latest(experiment)
        if set(latest) != {"A", "B"} or not re.fullmatch(r"[a-f0-9]{40}", commit):
            raise ValueError
        local = artifacts.read_manifest(launch.RECORDINGS, private=True)
        index = artifacts.read_manifest()
        volume = launch.volume_name()
        for plate, trial in latest.items():
            key = trial["artifact_id"]
            bundle = local[key]
            source = bundle["git_commit"]
            if (trial["phase"] != "extraction" or trial["tool"] != "hook" or trial["commit"] != source
                    or bundle["name"] != kind["name"]):
                raise ValueError
            alias = launch.recording_name("hook", plate, bundle)
            if index[alias] != artifacts.recording(bundle, alias):
                raise ValueError
            # The recording index and documentation change between launches.
            if launch.command("git", "diff", "--name-only", source, commit, "--",
                              "src", "models", "CMakeLists.txt", "cloud/worker.py", "cloud/scene.py",
                              "cloud/trials.py"):
                raise ValueError
            inventory, _ = artifacts.read_remote(volume, key)
            owner, data = artifacts.read_remote(volume, key, "summary.json")
            if inventory != bundle or owner != bundle:
                raise ValueError
            summary = json.loads(data)
            if (summary["experiment"] != experiment or summary["plate"] != plate or summary["tool"] != "hook"
                    or summary["passed"] is not True or summary["replay_identical"] is not True
                    or (experiment == "bend" and summary["qualified"] is not True)):
                raise ValueError
    except (AttributeError, KeyError, OSError, TypeError, ValueError, subprocess.SubprocessError):
        raise ValueError("Could not verify both engagement sweeps.") from None
