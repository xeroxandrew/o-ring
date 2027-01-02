"""Experiment bundles on a private volume and their reviewed public JSONL index."""

import argparse
import hashlib
import json
import re
import secrets
import stat
import tempfile
from datetime import UTC, datetime
from pathlib import Path


MANIFEST = Path("artifacts/manifest.jsonl")
_REQUIRED = {"summary.json", "trajectory.csv", "report.html"}
_REFERENCE_FILES = _REQUIRED | {"ctest.log"}
_STATION_FILES = _REFERENCE_FILES | {"validation.csv", "preview.jpg"}
_CONTACT_FILES = _REFERENCE_FILES | {"contact.csv", "friction.csv", "squeeze.csv", "preview.jpg"}
VIDEO_TAG = re.compile(r"station-[a-z0-9][a-z0-9-]{0,47}")
VIDEO_LIMIT = 16 * 1024 * 1024
_METADATA_LIMIT = 256 * 1024
_BUNDLE_LIMIT = 16 * 1024 * 1024
_FIXED = {
    "name": "MuJoCo reference run",
    "description": "Headless free fall and settling test with trajectory and report.",
    "type": "simulation_bundle",
    "version": "1",
    "availability": "available",
    "access": "private",
}
_ID = re.compile(r"art_[0-9a-f]{32}")
_STATION = {
    **_FIXED,
    "name": "Dual YAM inspection",
    "description": "Arm approach, five camera views and separate ring recovery tests.",
}
_LINKED = {**_STATION, "version": "2"}
_CONTACT = {
    **_LINKED,
    "name": "Loaded YAM contact",
    "description": "Press and slide trials, free-ring friction and opposing load tests.",
}
_FLANK = {
    **_LINKED,
    "name": "YAM hook flank",
    "description": "Side contact and separate hook tip and heel loads.",
}
_LIFT = {
    **_LINKED,
    "name": "YAM lift and retention",
    "description": "Scripted lift and hold trials with offset controls.",
}
_REPLAY = {
    **_LINKED,
    "name": "YAM probe replay",
    "description": "Original probe pitch with swept plate clearance.",
}
_SEAT = {
    **_LINKED,
    "name": "YAM passive jaw seating",
    "description": "Seat two opposed pads before testing retention.",
}
_CLASP = {
    **_LINKED,
    "name": "YAM passive jaw lift",
    "description": "Lift and hold with a passive opposing finger.",
}
_BEND = {
    **_LINKED,
    "name": "YAM blade flex",
    "description": "Measure blade deflection as the passive jaws engage the ring.",
}
_TOLERANCE = {
    **_LINKED,
    "name": "YAM clip positioning",
    "description": "Test retention with flexible blades and positioning errors.",
}
_MARGIN = {
    **_LINKED,
    "name": "YAM clip clearance",
    "description": "Measure clearance at the limits of clip positioning.",
}
_DEPTH = {
    **_LINKED,
    "name": "YAM shallow insertion",
    "description": "Compare shallow seating at three radial offsets on two ring meshes.",
}
_REFINE = {
    **_LINKED,
    "name": "YAM shallow insertion refinement",
    "description": "Repeat shallow seating with finer timesteps.",
}
_DAMPING = {
    **_LINKED,
    "name": "YAM blade damping",
    "description": "Check sensitivity to damping in the blade mounts.",
}
_THRESHOLD = {
    **_LINKED,
    "name": "YAM retention threshold",
    "description": "Check retention near the shallow seating limit.",
}
_CAPTURE_V2 = {
    **_LINKED,
    "name": "YAM second-arm capture",
    "description": "Test receiver positioning, shared loads and retention after release.",
}
_HANDOFF_V2 = {
    **_LINKED,
    "name": "YAM handoff refinement",
    "description": "Check handoff sensitivity to mesh density, alignment and timestep.",
}
_TIMING_V2 = {
    **_LINKED,
    "name": "YAM handoff timestep refinement",
    "description": "Compare handoff at three timesteps for each insertion pose.",
}
# Version 3 adds the native release trace to the private measurements.
_CAPTURE = {**_CAPTURE_V2, "version": "3"}
_HANDOFF = {**_HANDOFF_V2, "version": "3"}
_TIMING = {**_TIMING_V2, "description": "Compare handoff at four timesteps for each insertion pose."}
_FINEST = {
    **_LINKED,
    "name": "YAM fine timestep check",
    "description": "Repeat the handoff down to 3.125 microsecond steps.",
}
_SLIPOUT = {
    **_LINKED,
    "version": "3",
    "name": "YAM receiver slip",
    "description": "Measure how the ring slips as the picker releases.",
}
_PEEL = {
    **_LINKED,
    "name": "YAM coordinated peel",
    "description": "Measure how much of the ring clears the plate as both arms lift.",
}
_PEELMESH = {
    **_LINKED,
    "name": "YAM peel mesh refinement",
    "description": "Repeat the peel with a denser ring and a half-edge shift.",
}
_PEELTIME = {
    **_LINKED,
    "name": "YAM peel timestep refinement",
    "description": "Compare the coordinated peel at finer timesteps.",
}
_PEELDROP = {
    **_LINKED,
    "version": "3",
    "name": "YAM peel slip and drop",
    "description": "Trace the four pad loads and the ring as it drops back to the plate.",
}
_PEELPAD = {
    **_LINKED,
    "name": "YAM peel pad response",
    "description": "Compare pad response and frictional impedance during the coordinated peel.",
}
_PEELSEAT = {
    **_LINKED,
    "name": "YAM peel seating",
    "description": "Compare open and passive jaw descent before peeling at different placements.",
}
_TRAY = {
    **_LINKED,
    "name": "YAM tray transfer",
    "description": "Carry the ring over the tray with both clips and hold without releasing.",
}
_TRAYGRIP = {
    **_LINKED,
    "name": "YAM transfer grip comparison",
    "description": "Trace unexpected contact while varying pad stiffness and damping.",
}
_TRAYMESH = {
    **_LINKED,
    "name": "YAM tray transfer mesh refinement",
    "description": "Check the transfer with a denser and shifted ring mesh.",
}
_TRAYTIME = {
    **_LINKED,
    "name": "YAM tray transfer timestep refinement",
    "description": "Check the tray approach at smaller timesteps.",
}
_RECORDINGS = {"handoffseed": {**_LINKED, "name": "YAM handoff command replay",
                                "description": "Verify recorded arm and gripper targets on both plates."},
               "handoffcontact": {**_LINKED, "name": "YAM handoff contact refinement",
                                   "description": "Check handoff contact across timesteps and mesh densities."},
               "handoffimpulse": {**_LINKED, "name": "YAM handoff impulse checks",
                                   "description": "Measure handoff impulses and groove floor response on both plates."},
               "handoffguards": {**_LINKED, "name": "YAM handoff guard checks",
                                  "description": "Compare guard stops and corrected handoffs on both plates."},
               "bounded": {**_LINKED, "name": "YAM bounded arm replans",
                           "description": "Test bounded arm motion with fresh predictions through three replans."},
               "replan": {**_LINKED, "name": "YAM replan controls",
                          "description": "Isolate carry and direction limits on archived predictions."},
               "steer": {**_LINKED, "name": "YAM approach direction",
                         "description": "Check clearance and continuous loading through live replans."},
               "speed": {**_LINKED, "name": "YAM fixed-speed approach",
                         "description": "Compare three approach rates and a denser ring without model input."},
               "cross": {**_LINKED, "name": "YAM arm and clip contributions",
                         "description": "Swap arm and clip commands between matched seating runs."},
               "retention": {**_LINKED, "name": "YAM lift after seating",
                             "description": "Compare lift and retention after matched approaches."},
               "offset": {**_LINKED, "name": "YAM plate offsets",
                          "description": "Compare fixed speed and live feedback at matched plate offsets."},
               "isolate": {**_LINKED, "name": "YAM offset controls",
                           "description": "Isolate the source of plate clearance loss across timesteps."},
               "adjust": {**_LINKED, "name": "YAM clearance correction",
                          "description": "Check clearance and retention after adjusting the approach."},
               "receiver": {**_LINKED, "name": "YAM receiver clip",
                            "description": "Compare receiver clip schedules after the picker correction."},
               "livearms": {**_LINKED, "name": "YAM live arm feedback",
                            "description": "Compare live arm feedback and fixed speed with both clips on fixed schedules."},
               "lateral": {**_LINKED, "name": "YAM lateral alignment",
                           "description": "Measure clearance and retention after correcting known plate offsets."},
               "wrist": {**_LINKED, "name": "YAM wrist alignment",
                         "description": "Test lateral correction from the two wrist views."},
               "early": {**_LINKED, "name": "YAM wrist correction timing",
                         "description": "Compare the original and earlier shifts using the same wrist estimate."},
               "ramp": {**_LINKED, "name": "YAM lateral correction ramps",
                        "description": "Compare two lateral ramps at matched wrist estimates and plate offsets."},
               "armhandoff": {**_LINKED, "name": "YAM arm control handoff",
                               "description": "Return arm control to the policy after two scripted targets."},
               "preview": {**_LINKED, "name": "YAM first arm target and preview",
                            "description": "Isolate three arm targets during the first control interval."},
               "paths": {**_LINKED, "name": "YAM approach trajectories",
                          "description": "Compare both tool paths with successful scripted replays."},
               "slides": {**_LINKED, "name": "YAM clip slide traces",
                           "description": "Isolate arm and clip commands before the first replan."},
               "approachcheck": {**_LINKED, "name": "YAM approach validation",
                                  "description": "Compare pretrained YAM and the continued approach adapter."},
               "paired": {**_LINKED, "name": "YAM validation rollouts",
                           "description": "Compare pretrained and adapted commands from identical validation starts."},
               "stress": {**_LINKED, "name": "Physical variation checks",
                          "description": "Check controlled changes in the ring, tool spacing and arm mounts."},
               "pilot": {**_LINKED, "name": "Scripted demonstration pilot",
                         "description": "Check private demonstration windows against guarded playback."},
               "holdout": {**_LINKED, "name": "Validation and test placements",
                           "description": "Keep unseen placement families separate from imitation targets."},
               "recovery": {**_LINKED, "name": "Delayed clip release",
                            "description": "Compare the missed opening and the scripted correction from the same start."},
               "outward": {**_LINKED, "name": "Outward clearance",
                           "description": "Compare guarded placement margins at matched command times."},
               "control": {**_LINKED, "name": "YAM command tracking",
                           "description": "Compare playback of the same joint targets through the guarded controller."},
               "collect": {**_LINKED, "name": "YAM scripted collection",
                           "description": "Check synchronized observations, task outcomes and command replay at 30 Hz."},
               "interface": {**_LINKED, "name": "YAM policy interface",
                             "description": "Check RGB input, command order and replay on both grippers."},
               "impact": {**_LINKED, "name": "YAM initial contact refinement",
                          "description": "Compare the same tip contact at finer timesteps and mesh alignments."},
               "focus": {**_LINKED, "name": "YAM wrist framing and clearance",
                         "description": "Test two lens settings and a housing stop on the same predicted commands."},
               "pi05refined": {**_LINKED, "name": "YAM refined pretrained extraction",
                               "description": "Test both feedback windows with a finer first command and a camera clearance guard."},
               "pi05repeat": {**_LINKED, "name": "YAM first prediction repeatability",
                              "description": "Compare the first prediction on both plates before and after timestep refinement."},
               "yamcheck": {**_LINKED, "name": "YAM motion calibration",
                            "description": "Check views, timing and motion with stock fingers."},
               "guardcheck": {**_LINKED, "name": "YAM guard replay",
                              "description": "Replay the first predicted target at three timesteps and identify contact pairs."},
               "stockcheck": {**_LINKED, "name": "YAM scripted block trials",
                              "description": "Test the stock tasks with known 30 Hz joint targets."},
               "pi05block": {**_LINKED, "name": "YAM pretrained block trials",
                             "description": "Measure reaching, block lift and coordinated motion."},
               "pi05ring": {**_LINKED, "name": "YAM pretrained extraction",
                            "description": "Evaluate closed-loop extraction with the unmodified checkpoint."},
               "contact": _CONTACT, "flank": _FLANK, "lift": _LIFT, "replay": _REPLAY,
               "seat": _SEAT, "clasp": _CLASP, "bend": _BEND,
               "tolerance": _TOLERANCE, "margin": _MARGIN,
               "depth": _DEPTH, "refine": _REFINE, "damping": _DAMPING, "threshold": _THRESHOLD,
               "capture": _CAPTURE, "handoff": _HANDOFF, "timing": _TIMING,
               "finest": _FINEST, "slipout": _SLIPOUT,
               "peel": _PEEL, "peelmesh": _PEELMESH, "peeltime": _PEELTIME,
               "peeldrop": _PEELDROP, "peelpad": _PEELPAD, "peelseat": _PEELSEAT,
               "tray": _TRAY, "traymesh": _TRAYMESH, "traytime": _TRAYTIME,
               "traygrip": _TRAYGRIP,
               "deposit": {**_LINKED, "name": "YAM tray release",
                           "description": "Release the ring, withdraw both clips and inspect the groove."},
               "depositmesh": {**_LINKED, "name": "YAM deposit mesh refinement",
                               "description": "Repeat the deposit on denser and shifted meshes."},
               "deposittime": {**_LINKED, "name": "YAM deposit timestep refinement",
                               "description": "Refine the approach, release and landing timesteps."}}
MEMBERS = sorted(_STATION_FILES | _CONTACT_FILES | {"views.mp4", "release.csv"})


def _check_files(names, kind):
    if kind["name"] == _FIXED["name"]:
        if not _REQUIRED <= names <= _REFERENCE_FILES:
            raise ValueError("Unexpected or missing reference files")
        return
    if kind["name"] == _CONTACT["name"]:
        if names != _CONTACT_FILES:
            raise ValueError("Unexpected or missing contact files")
        return
    extras = {"1": {"views.mp4"}, "2": set(), "3": {"release.csv"}}
    if names != _STATION_FILES | extras[kind["version"]]:
        raise ValueError("Unexpected or missing station files")


def new_id() -> str:
    return "art_" + secrets.token_hex(16)


def _video(video):
    if (not isinstance(video, dict) or video.keys() != {"tag", "sha256", "size_bytes"}
            or not isinstance(video["tag"], str) or not VIDEO_TAG.fullmatch(video["tag"])
            or not isinstance(video["sha256"], str) or not re.fullmatch(r"[0-9a-f]{64}", video["sha256"])
            or type(video["size_bytes"]) is not int or not 0 < video["size_bytes"] <= VIDEO_LIMIT):
        raise ValueError("Invalid GitHub video metadata")


def recording(bundle, alias):
    """Project only the release filename, public video metadata and source revision."""
    validate_public(bundle)
    if "video" not in bundle:
        raise ValueError("No recording")
    combined = isinstance(alias, str) and alias.startswith("hook-ab-")
    contact = bundle["name"] in {_RECORDINGS[k]["name"] for k in
                                 ("handoffseed", "handoffcontact", "handoffimpulse", "handoffguards")}
    if bundle["name"] not in {_RECORDINGS[k]["name"] for k in ("armhandoff", "cross")} and combined != contact:
        raise ValueError("Recording plate does not match the experiment")
    return _index_row({
        "type": "recording", "access": "public", "measurements": "private",
        "artifact_id": alias, "video": bundle["video"], "created_at": bundle["created_at"],
        "git_commit": bundle["git_commit"],
    })


def _index_row(record, private=False):
    if private or not isinstance(record, dict) or record.get("type") != "recording":
        validate_public(record)
        if not private and any(record["name"] == kind["name"] for kind in _RECORDINGS.values()):
            raise ValueError("Keep recording bundle identifiers in the private lookup")
        return record
    fields = {"type", "access", "measurements", "artifact_id", "created_at", "git_commit", "video"}
    if (record.keys() != fields or any(type(record[k]) is not str for k in fields - {"video"})
            or record["access"] != "public" or record["measurements"] != "private"
            or not re.fullmatch(r"(?:hook|probe)-[ab]-(?:position|compensated|load|[a-f0-9]{12})|hook-ab-[a-f0-9]{12}",
                                record["artifact_id"])
            or not re.fullmatch(r"[0-9a-f]{40}", record["git_commit"])):
        raise ValueError("Invalid recording metadata")
    datetime.strptime(record["created_at"], "%Y-%m-%dT%H:%M:%SZ")
    _video(record["video"])
    return record


def validate_public(record: dict) -> dict:
    """Validate a bundle inventory projection. Apply _index_row before publishing."""
    fields = _FIXED.keys() | {"artifact_id", "experiment_id", "git_commit", "created_at", "size_bytes"}
    if not isinstance(record, dict):
        raise ValueError("Invalid public artifact fields")
    linked = record.get("version") in ("2", "3")
    if record.keys() != (fields | {"video"} if linked else fields):
        raise ValueError("Invalid public artifact fields")
    if linked:
        _video(record["video"])
    if any(type(record[k]) is not str for k in fields - {"size_bytes"}):
        raise ValueError("Expected string metadata")
    stamp = record["created_at"]
    if (
        not any(all(record[k] == v for k, v in kind.items())
                for kind in (_FIXED, _STATION, _LINKED, _CAPTURE_V2, _HANDOFF_V2, _TIMING_V2,
                             *_RECORDINGS.values()))
        or not _ID.fullmatch(record["artifact_id"])
        or not re.fullmatch(r"exp_[0-9a-f]{32}", record["experiment_id"])
        or not re.fullmatch(r"[0-9a-f]{40}", record["git_commit"])
        or type(record["size_bytes"]) is not int
        or record["size_bytes"] <= 0
        or not re.fullmatch(r"[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}Z", stamp)
    ):
        raise ValueError("Invalid public artifact metadata")
    datetime.strptime(stamp, "%Y-%m-%dT%H:%M:%SZ")
    return record


def _unique(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("Duplicate JSON field")
    return result


def _plain(path: Path, *, directory=False):
    info = path.lstat()
    check = stat.S_ISDIR if directory else stat.S_ISREG
    flags = getattr(info, "st_file_attributes", None)
    reparse = flags and flags & stat.FILE_ATTRIBUTE_REPARSE_POINT
    if not check(info.st_mode) or reparse or (not directory and info.st_nlink > 1):
        raise ValueError("Unexpected file type, link or junction")
    return info


def _run(root, artifact_id: str) -> Path:
    if not isinstance(artifact_id, str) or not _ID.fullmatch(artifact_id):
        raise ValueError("Invalid artifact ID")
    root = Path(root)
    _plain(root, directory=True)
    run = root / artifact_id
    _plain(run, directory=True)
    return run


def _inventory(run: Path, kind: dict, *, registered: bool) -> dict:
    names = {p.name for p in run.iterdir()}
    if registered:
        names.discard("private.json")
    _check_files(names, kind)
    station = kind["name"] != _FIXED["name"]
    files = {}
    for name in sorted(names):
        path = run / name
        size = _plain(path).st_size
        if not size and (station or name in _REQUIRED):
            raise ValueError("Empty required file")
        with path.open("rb") as src:
            digest = hashlib.file_digest(src, "sha256").hexdigest()
        files[name] = {"size_bytes": size, "sha256": digest}
    return files


def register(root, artifact_id: str, git_commit: str, config: dict) -> dict:
    """Seal one completed run. The caller commits the volume before sharing the record."""
    if not isinstance(config, dict):
        raise ValueError("Expected a configuration object")
    run = _run(root, artifact_id)
    experiment = config.get("experiment")
    recording = _RECORDINGS.get(experiment)
    station = recording is not None or experiment == "station"
    linked = station and "video" in config
    if recording and not linked:
        raise ValueError("Missing release video metadata")
    kind = recording or (_LINKED if linked else _STATION if station else _FIXED)
    files = _inventory(run, kind, registered=False)
    public = validate_public({
        **kind,
        **({"video": config["video"]} if linked else {}),
        "artifact_id": artifact_id,
        "experiment_id": "exp_" + secrets.token_hex(16),
        "git_commit": git_commit,
        "created_at": datetime.now(UTC).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "size_bytes": sum(f["size_bytes"] for f in files.values()),
    })
    if public["size_bytes"] > _BUNDLE_LIMIT:
        raise ValueError("Bundle exceeds the remote verification limit")
    private = {"public": public, "files": files, "config": config}
    encoded = json.dumps(private, sort_keys=True, indent=2, allow_nan=False)
    with (run / "private.json").open("x", encoding="utf-8") as out:
        out.write(encoded + "\n")
    return public


def _parse_private(raw: bytes, artifact_id: str) -> tuple[dict, dict]:
    private = json.loads(raw.decode("utf-8"), object_pairs_hook=_unique)
    if not isinstance(private, dict) or private.keys() != {"public", "files", "config"}:
        raise ValueError("Invalid private manifest")
    public = validate_public(private["public"])
    files = private["files"]
    if not isinstance(files, dict):
        raise ValueError("Unexpected or missing inventory members")
    station = public["name"] != _FIXED["name"]
    _check_files(files.keys(), public)
    for name, entry in files.items():
        if (
            not isinstance(entry, dict)
            or entry.keys() != {"size_bytes", "sha256"}
            or type(entry["size_bytes"]) is not int
            or entry["size_bytes"] < (1 if station or name in _REQUIRED else 0)
            or not isinstance(entry["sha256"], str)
            or not re.fullmatch(r"[0-9a-f]{64}", entry["sha256"])
        ):
            raise ValueError("Invalid artifact inventory")
    total = sum(f["size_bytes"] for f in files.values())
    if public["artifact_id"] != artifact_id or public["size_bytes"] != total:
        raise ValueError("Mismatched artifact metadata")
    return public, files


def verify(root, artifact_id: str) -> dict:
    """Recompute the entire inventory against the trusted private manifest."""
    run = _run(root, artifact_id)
    path = run / "private.json"
    _plain(path)
    public, files = _parse_private(path.read_bytes(), artifact_id)
    if files != _inventory(run, public, registered=True):
        raise ValueError("Artifact integrity check failed")
    return public


def resolve(root, artifact_id: str, filename: str) -> Path:
    """Return one verified member to an authenticated worker. Never expose private.json."""
    if filename not in MEMBERS:
        raise ValueError("Invalid bundle member")
    verify(root, artifact_id)
    path = Path(root) / artifact_id / filename
    _plain(path)
    return path


def read_remote(
    volume_name: str, artifact_id: str, filename: str | None = None
) -> tuple[dict, bytes | None]:
    """Read one verified member or check the entire bundle without starting a worker."""
    if not isinstance(volume_name, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", volume_name):
        raise ValueError("Invalid volume name")
    if not isinstance(artifact_id, str) or not _ID.fullmatch(artifact_id):
        raise ValueError("Invalid artifact ID")
    if filename is not None and (not isinstance(filename, str) or filename not in MEMBERS):
        raise ValueError("Invalid bundle member")

    import modal

    try:
        volume = modal.Volume.from_name(volume_name, create_if_missing=False)
    except Exception:
        raise OSError("Unable to open private volume") from None

    def read(name: str, limit: int) -> bytes:
        data = bytearray()
        try:
            for chunk in volume.read_file(f"{artifact_id}/{name}"):
                if len(data) + len(chunk) > limit:
                    raise OverflowError
                data.extend(chunk)
        except Exception:
            # Provider diagnostics may include the private volume name or object path.
            raise OSError("Private volume read failed or exceeded the byte limit") from None
        return bytes(data)

    public, files = _parse_private(read("private.json", _METADATA_LIMIT), artifact_id)
    if public["size_bytes"] > _BUNDLE_LIMIT or (filename is not None and filename not in files):
        raise ValueError("Bundle too large or requested member absent")
    for name in (files if filename is None else [filename]):
        entry = files[name]
        member = read(name, entry["size_bytes"])
        if len(member) != entry["size_bytes"] or hashlib.sha256(member).hexdigest() != entry["sha256"]:
            raise ValueError("Artifact integrity check failed")
        if filename is not None:
            return public, member
    return public, None


def read_manifest(path=MANIFEST, *, private=False) -> dict[str, dict]:
    path = Path(path)
    _plain(path)
    records = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        record = _index_row(json.loads(line, object_pairs_hook=_unique), private)
        key = record["artifact_id"]
        if key in records:
            raise ValueError("Duplicate artifact ID")
        records[key] = record
    return records


def merge(record: dict, manifest=MANIFEST, *, private=False) -> None:
    """Update a local review copy only. Never commit or push."""
    key = _index_row(record, private)["artifact_id"]
    manifest = Path(manifest)
    manifest.parent.mkdir(parents=True, exist_ok=True)
    _plain(manifest.parent, directory=True)
    if private and manifest.resolve() == MANIFEST.resolve():
        raise ValueError("Private records require a separate lookup")
    records = read_manifest(manifest, private=private) if manifest.exists() or manifest.is_symlink() else {}
    if key in records:
        if records[key] != record:
            raise ValueError("Conflicting metadata for an existing ID")
        return
    records[key] = record
    data = "".join(json.dumps(r, sort_keys=True) + "\n" for r in records.values())
    # Only replace the reviewed index after writing the complete new copy.
    with tempfile.TemporaryDirectory(dir=manifest.parent) as work:
        staged = Path(work) / "index"
        staged.write_text(data, encoding="utf-8", newline="\n")
        staged.replace(manifest)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True, dest="command")
    commands.add_parser("list")
    commands.add_parser("inspect").add_argument("artifact_id")
    commands.add_parser("merge").add_argument("record", type=Path)
    args = parser.parse_args(argv)
    try:
        if args.command == "merge":
            _plain(args.record)
            merge(json.loads(args.record.read_text(encoding="utf-8"), object_pairs_hook=_unique))
        elif args.command == "inspect":
            print(json.dumps(read_manifest()[args.artifact_id], indent=2))
        else:
            for record in read_manifest().values():
                print(json.dumps(record, sort_keys=True))
    except (KeyError, ValueError, OSError):
        parser.error("Missing, conflicting or invalid artifact metadata")


if __name__ == "__main__":
    main()
