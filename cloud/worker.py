"""Construct bounded Modal workers for simulation, inference and adaptation."""

from pathlib import Path

from cloud.trials import DEPOSIT, DUAL_ARM, PEEL, SHALLOW, TRAY, extraction_cases


SOURCES = (
    "CMakeLists.txt",
    "models/fixtures/reference.xml",
    "src/simulation/reference.cpp",
    "tests/reference.cmake",
    "cloud/__init__.py",
    "cloud/artifacts.py",
    "cloud/report.py",
)

STATION = (
    "cloud/scene.py", "cloud/fixture.py", "cloud/station_report.py", "cloud/contact_report.py",
    "src/simulation/station.cpp", "src/physics/validation.cpp", "src/robotics/arms.h",
    "src/physics/fixture.cpp", "models/station.xml", "models/tools/hook.xml", "models/tools/probe.xml",
    "src/physics/friction.cpp", "src/physics/squeeze.cpp", "src/physics/seams.cpp",
    "src/physics/review.cpp",
    "src/simulation/contact.cpp", "src/robotics/contact.h", "src/rendering/contact.h",
    "src/simulation/extraction.cpp", "src/physics/patch.h", "src/physics/extraction.h",
    "src/physics/clearance.h", "src/robotics/roll.h",
    "src/physics/blade.h", "src/physics/shallow.h", "cloud/trials.py", "models/tools/blade.xml",
    "cloud/extraction_report.py", "models/tools/pads.xml", "models/tools/clip.xml",
    "src/simulation/capture.cpp", "src/physics/capture.h", "cloud/capture_report.py",
    "src/simulation/collection.h",
    "src/physics/peel.h", "cloud/peel_report.py",
    "src/physics/tray.h", "cloud/tray_report.py",
    "src/physics/deposit.h", "cloud/deposit_report.py",
    "src/robotics/policy.h", "src/rendering/policy.h", "src/physics/policy.h",
    "src/physics/impact.h", "src/physics/variation.h", "src/physics/calibration.h", "src/rendering/calibration.h",
    "src/simulation/policy.cpp", "src/simulation/wrist.cpp", "src/simulation/slides.h", "src/simulation/paths.h",
    "src/simulation/preview.h", "src/simulation/contact_grid.h", "src/simulation/stride_check.cpp",
    "src/simulation/floor_response.h", "src/simulation/impulse.h", "src/simulation/handoff_guards.h",
    "cloud/policy.py", "cloud/pi05.py", "cloud/recorded.py", "cloud/repeat.py",
)

INFERENCE = ("pi05block", "pi05ring", "yamcheck", "pi05refined", "pi05repeat")
POLICY = ("interface", "stockcheck", "guardcheck", "impact", "focus", *INFERENCE)
TRAINING = ("lora", "approach")
REPLANS = ("replan", "steer")
LIVE_OFFSETS = ("offset", "adjust", "livearms")
LATERAL = ("lateral", "wrist", "early", "ramp")
CPU_OFFSETS = ("isolate", "receiver", *LATERAL)
PARALLEL = {"cross": 3, "retention": 6, "isolate": 4, "receiver": 3, **dict.fromkeys((*LIVE_OFFSETS, *LATERAL), 3)}
REPLAN_JOBS = ("speed", *PARALLEL, *REPLANS)
BOUNDED = ("bounded", *REPLAN_JOBS)
DIAGNOSTICS = ("slides", "paths", "preview", "armhandoff", *BOUNDED)
HANDOFF_SWEEPS = ("handoffcontact", "handoffimpulse", "handoffguards")
HANDOFF_CONTACT = ("handoffseed", *HANDOFF_SWEEPS)
PAIRED = ("paired", "approachcheck", *DIAGNOSTICS, *HANDOFF_CONTACT)
CPU_SWEEPS = ("speed", "cross", "retention", *CPU_OFFSETS, "replan", *HANDOFF_SWEEPS)
GPU = (*INFERENCE, *TRAINING, *(name for name in PAIRED if name not in CPU_SWEEPS))
PILOT = ("pilot", "holdout", "recovery", "stress")
COLLECTION = ("collect", "control", "outward", "readback", *PILOT)


def worker_cores(experiment):
    # Six matched trials and six independent C++ replays run concurrently.
    if experiment in ("adjust", "livearms", *LATERAL):
        return 12
    if experiment in (*TRAINING, *PAIRED, "impact", "pi05refined", "pi05repeat", *COLLECTION):
        return 8
    if experiment in POLICY:
        return 4
    return 8 if experiment in ("bend", *SHALLOW, *DUAL_ARM) else 2


def worker_memory_gib(experiment):
    if experiment in COLLECTION or experiment in CPU_SWEEPS:
        return 16
    return 64 if experiment in GPU else 8


def worker_timeout(experiment):
    if experiment in ("adjust", "livearms"):
        return 57*60
    if experiment in ("outward", *BOUNDED, *HANDOFF_SWEEPS):
        return 3600
    if experiment == "lora" or experiment in PILOT:
        return 2100
    if experiment in COLLECTION:
        return 1500
    if experiment == "pi05repeat":
        return 940
    if experiment in ("pi05refined", "approach", *PAIRED):
        return 2400
    if experiment in POLICY:
        return 1500 if experiment in INFERENCE else 600
    return 600 if experiment in DUAL_ARM else 300


def _source_path(source):
    path = Path(__file__).resolve().parents[1] / source
    if not path.is_file() or path.resolve() != path or path.stat().st_nlink != 1:
        raise ValueError("Missing or linked worker source")
    return path


def make_adaptation_job(volume_name: str, experiment: str = "lora"):
    """Use an existing private volume for the pilot episodes, YAM weights and adapter."""
    if experiment not in TRAINING:
        raise ValueError("Unknown adaptation experiment")
    import modal
    from cloud import episodes, pi05

    # Pin the CPU Torch reader first. Its version satisfies OpenPI's torch
    # requirement, leaving the GPU to JAX. Both builds set PYTHONPATH.
    image = modal.Image.debian_slim(python_version="3.12").apt_install("ca-certificates", "curl")
    image = pi05.configure(episodes.configure(image))
    image = image.env({
        "PYTHONPATH": "/opt/openpi/src:/opt/openpi/packages/openpi-client/src:/opt/lerobot",
        "HF_HUB_OFFLINE": "1", "OMP_NUM_THREADS": "1",
    }).run_commands(
        "python -c 'from lerobot.common.datasets.lerobot_dataset import LeRobotDataset; "
        "from openpi.models import pi0, pi0_config, tokenizer; import optax, torch; "
        "assert torch.version.cuda is None'"
    )
    for module in ("__init__", "adapt", "approach", "paired", "ten", "pi05", "corpus", "pilot",
                   "collection", "episodes", "recorded", "policy", "scene", "station_report", "fixture"):
        source = f"cloud/{module}.py"
        image = image.add_local_file(_source_path(source), f"/root/{source}")

    app = modal.App("oring-" + experiment, include_source=False)
    volume = modal.Volume.from_name(volume_name, create_if_missing=False)
    cores, memory = worker_cores(experiment), worker_memory_gib(experiment) * 1024

    @app.function(
        name=experiment, image=image, volumes={"/artifacts": volume}, serialized=True, include_source=False,
        cpu=(cores, cores), memory=(memory, memory), gpu="A100-80GB", block_network=True,
        max_containers=1, startup_timeout=120, timeout=worker_timeout(experiment), retries=0, scaledown_window=2,
    )
    def adapt_job(key: str, commit: str, source: dict, fixed_kernels=False, reload_from=None) -> dict:
        from pathlib import Path
        import re
        import traceback

        stage = "inputs"

        def mark(name):
            nonlocal stage
            if not re.fullmatch(r"[a-z][a-z0-9-]{0,47}", name):
                raise ValueError
            stage = name

        try:
            artifact = r"art_[0-9a-f]{32}"
            if (fixed_kernels is not True or not source or not isinstance(source, dict)
                    or not re.fullmatch(artifact, key) or not re.fullmatch(r"[0-9a-f]{40}", commit)):
                raise ValueError
            if experiment == "approach":
                from cloud import approach as adapter
                if (source.keys() != {"pins", "key", "summary"} or not re.fullmatch(artifact, source["key"])
                        or key == source["key"] or source["summary"]["updates"] != 1):
                    raise ValueError
                if reload_from is not None and (
                        not isinstance(reload_from, dict) or reload_from.keys() != {"key", "summary"}
                        or reload_from["summary"]["updates"] != adapter.UPDATES
                        or not re.fullmatch(artifact, reload_from["key"]) or reload_from["key"] in (key, source["key"])):
                    raise ValueError
            else:
                if reload_from is not None and (reload_from == key or not re.fullmatch(artifact, reload_from)):
                    raise ValueError
                mark("imports")
                from cloud import adapt as adapter
            summary = adapter.run(Path("/artifacts"), key, commit, source, mark, reload_from)
            mark("persistence")
            volume.commit()
            return {"summary": summary}
        except Exception as exc:
            # Dependency errors can include private paths or credentials.
            sites = [str(f.lineno) for f in traceback.extract_tb(exc.__traceback__)
                     if Path(f.filename).name in ("approach.py", "paired.py", "adapt.py",
                                                  "ten.py", "corpus.py", "pi05.py")]
            kind = type(exc).__name__
            if not re.fullmatch(r"[A-Za-z][A-Za-z0-9]{0,47}", kind):
                kind = "Exception"
            return {"failure": stage, "detail": " ".join([kind, *sites])}

    return app, adapt_job


def make_job(volume_name: str, experiment: str):
    import modal

    cores = worker_cores(experiment)
    memory = worker_memory_gib(experiment)*1024
    collection = experiment in COLLECTION
    paired = experiment in PAIRED
    trace_paths = experiment in ("paths", "preview", "armhandoff", *BOUNDED, *HANDOFF_CONTACT)
    policy = paired or experiment in POLICY
    gpu = experiment in GPU
    capture = experiment in DUAL_ARM
    deposit = experiment in DEPOSIT
    tray = experiment in TRAY or deposit
    peel = experiment in PEEL or tray
    blades = capture or experiment in ("bend", "tolerance", "margin", *SHALLOW)
    extraction = blades or experiment in {"flank", "lift", "replay", "seat", "clasp"}
    if not extraction and not policy and not collection and experiment not in {"reference", "station", "contact"}:
        raise ValueError("Unknown experiment")
    contact = experiment == "contact"
    tools = ("hook",) if blades else ("hook", "probe")
    trials = {tool: extraction_cases(experiment, tool) for tool in tools} if extraction else {}
    station = experiment != "reference"
    version = "4.2.0"
    digest = "dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152"
    url = (
        "https://github.com/google-deepmind/mujoco/releases/download/"
        f"{version}/mujoco-{version}-linux-x86_64.tar.gz"
    )
    image = (
        modal.Image.debian_slim(python_version="3.12")
        .apt_install("ca-certificates", "curl", "cmake", "g++", "make")
        .run_commands(
            'test "$(uname -m)" = x86_64',
            f"curl -fsSL --proto '=https' --max-time 120 '{url}' -o /tmp/mujoco.tar.gz",
            f"echo '{digest}  /tmp/mujoco.tar.gz' | sha256sum --check -",
            "mkdir /opt/mujoco && tar -xzf /tmp/mujoco.tar.gz -C /opt/mujoco --strip-components=1"
            " && test -f /opt/mujoco/include/mujoco/mujoco.h && rm /tmp/mujoco.tar.gz",
        )
    )
    if station:
        image = (
            image.apt_install("libosmesa6-dev", "ffmpeg")
            .add_local_file(_source_path("cloud/yam.py"), "/opt/yam.py", copy=True)
            .run_commands("python /opt/yam.py")
            .env({"LP_NUM_THREADS": "2", "OMP_NUM_THREADS": "1"})
        )
    if gpu:
        from cloud.pi05 import configure
        image = configure(image)
    elif experiment in REPLAN_JOBS:
        image = image.pip_install("pillow==11.2.1", "numpy==1.26.4")
    elif experiment in HANDOFF_SWEEPS:
        # The CPU sweep reads the recorded targets. Only the charts need Pillow.
        image = image.pip_install("pillow==11.2.1")
    extra = ()
    if paired:
        image = image.apt_install("fonts-dejavu-core").env({"HF_HUB_OFFLINE": "1"})
        extra = tuple(f"cloud/{name}.py" for name in
                      ("validation", "validation_video", "paired", "adapt", "approach", "ten", "pilot", "corpus",
                       "collection", "episodes"))
        if experiment in (*DIAGNOSTICS, *HANDOFF_CONTACT):
            extra += ("cloud/slides.py", "cloud/slide_video.py")
        if trace_paths:
            extra += ("cloud/paths.py", "cloud/path_reference.py", "cloud/path_video.py")
        if experiment in ("preview", "armhandoff", *BOUNDED, *HANDOFF_CONTACT):
            extra += ("cloud/preview.py", "cloud/preview_video.py")
        if experiment in ("armhandoff", *BOUNDED, *HANDOFF_CONTACT):
            extra += ("cloud/handoff.py", "cloud/handoff_video.py")
        if experiment in (*BOUNDED, *HANDOFF_CONTACT):
            extra += ("cloud/handoff_contact.py", "cloud/handoff_contact_video.py")
        if experiment in (*BOUNDED, "handoffimpulse", "handoffguards"):
            extra += ("cloud/handoff_impulse.py",)
        if experiment in (*BOUNDED, "handoffguards"):
            extra += ("cloud/handoff_guards.py", "cloud/handoff_guards_video.py")
        if experiment in BOUNDED:
            extra += ("cloud/bounded.py", "cloud/bounded_video.py")
        if experiment in REPLAN_JOBS:
            extra += ("cloud/replan.py", "cloud/replan_video.py", "cloud/retention_score.py")
        if experiment == "cross":
            extra += ("cloud/stride_check.py",)
        if experiment in (*LIVE_OFFSETS, *CPU_OFFSETS):
            extra += ("cloud/offset.py", "cloud/offset_video.py")
        if experiment in CPU_OFFSETS:
            module = "lateral" if experiment in LATERAL else experiment
            extra += (f"cloud/{module}.py", f"cloud/{module}_video.py")
        if experiment in LATERAL:
            extra += ("cloud/outward.py", "cloud/control.py")
    if collection:
        if experiment in ("collect", "readback", *PILOT):
            from cloud.episodes import configure
            image = configure(image)
        if experiment == "recovery":
            from cloud.teleop import configure
            image = configure(image)
        extra = ("cloud/collection.py", "cloud/episodes.py", "cloud/control.py", "cloud/outward.py")
        if experiment in (*PILOT, "readback"):
            extra += ("cloud/pilot.py", "cloud/corpus.py", "cloud/teleop.py")
    for source in SOURCES + (STATION if station else ()) + extra:
        image = image.add_local_file(_source_path(source), f"/root/{source}")

    app = modal.App("oring-" + experiment, include_source=False)
    volume = modal.Volume.from_name(volume_name, create_if_missing=not paired)

    @app.function(
        image=image,
        volumes={"/artifacts": volume},
        serialized=True,
        include_source=False,
        name=experiment,
        cpu=(cores, cores),
        memory=(memory, memory),
        block_network=collection or paired,
        **({"gpu": "A100-80GB"} if gpu else {}),
        max_containers=PARALLEL.get(experiment, 1),
        startup_timeout=120,
        timeout=worker_timeout(experiment),
        retries=0,
        scaledown_window=2,
    )
    def run_job(artifact_id: str, commit: str, plate: str, tool: str, video_draft=None, replay=None,
                fixed_kernels=False, deadline=None) -> dict:
        import hashlib
        import json
        import re
        import shutil
        import subprocess
        import tempfile
        import time
        from pathlib import Path

        def remaining():
            if experiment not in BOUNDED:
                return None
            seconds = deadline - time.time()
            if not 0 < seconds <= 3610:
                raise TimeoutError("Live handoff deadline")
            return seconds

        stage = "inputs"
        try:
            remaining()
            from cloud.artifacts import VIDEO_LIMIT, VIDEO_TAG, register, verify
            if not re.fullmatch(r"art_[0-9a-f]{32}", artifact_id) or not re.fullmatch(
                r"[0-9a-f]{40}", commit
            ):
                raise ValueError
            if experiment == "readback":
                if not fixed_kernels or plate != "AB" or tool != "hook" or video_draft or not replay:
                    raise ValueError
                from cloud.corpus import readback
                stage = "private-readback"
                return {"counts": readback(replay)}
            if station and not VIDEO_TAG.fullmatch(video_draft or ""):
                raise ValueError
            combined = experiment in ("armhandoff", "handoffseed") and plate == "AB"
            sweep = experiment in HANDOFF_SWEEPS
            if experiment in HANDOFF_CONTACT and plate != "AB":
                raise ValueError
            if plate == "AB" and not (combined or sweep or experiment == "cross" and replay.get("grid") == "measured"):
                raise ValueError
            if collection and (fixed_kernels is not True or tool != "hook" or plate not in ("A", "B")
                               or (experiment in ("control", "outward")) != bool(replay)):
                raise ValueError
            needs_parent = experiment not in ("paired", "speed", "cross", "retention", *CPU_OFFSETS, *HANDOFF_SWEEPS)
            if paired and (fixed_kernels is not True or not replay or tool != "hook"
                           or plate not in ("A", "B", "AB") or combined != ("retry" in replay)
                           or needs_parent != ("parent" in replay)):
                raise ValueError
            if experiment == "bounded" and "grid" in replay:
                raise ValueError
            if experiment in (*LIVE_OFFSETS, *CPU_OFFSETS):
                if experiment in LATERAL:
                    from cloud.lateral import check_source
                    from cloud.offset import valid_grid
                elif experiment == "receiver":
                    from cloud.receiver import valid_grid, check_source
                elif experiment == "isolate":
                    from cloud.isolate import valid_grid, check_source
                else:
                    from cloud.offset import valid_grid, check_source
                if replay["experiment"] != experiment or not valid_grid(plate, replay["grid"]):
                    raise ValueError
            elif experiment in REPLAN_JOBS:
                from cloud.replan import valid_grid
                if replay["experiment"] != experiment or not valid_grid(plate, experiment, replay["grid"]):
                    raise ValueError
            if sweep:
                if experiment == "handoffcontact":
                    from cloud.handoff_contact import GRIDS
                else:
                    if experiment == "handoffguards":
                        from cloud.handoff_guards import GRIDS, SEED
                    else:
                        from cloud.handoff_impulse import GRIDS, SEED
                    if replay["recording"] != SEED:
                        raise ValueError
                if replay["grid"] not in GRIDS or replay["controller"] != "primed":
                    raise ValueError
            if combined:
                retry = replay["retry"]
                if retry.keys() != {"A", "B"} or replay["refs"] != retry["A"]["refs"]:
                    raise ValueError
                names = {f"valid{i}-{label}" for i in (1, 2) for label in ("one", "continued")}
                keys = {f"{name}-{variant}" for name in names for variant in ("control", "handoff")}
                for p, ref in retry.items():
                    cases = [f"{mode}-{label}" for mode, label in ref["cases"]]
                    if (not re.fullmatch(f"hook-{p.lower()}-[0-9a-f]{{12}}", ref["recording"])
                            or ref["refs"].keys() != names or ref["prefixes"].keys() != keys
                            or not all(re.fullmatch(r"[0-9a-f]{64}", v) for v in ref["prefixes"].values())
                            or not set(cases) <= names or len(set(cases)) != len(cases)):
                        raise ValueError
                if not 1 <= sum(len(r["cases"]) for r in retry.values()) <= 4:
                    raise ValueError
            if experiment in CPU_OFFSETS:
                if replay["controller"] != "primed" or any(k in replay for k in ("key", "summary", "prior_key")):
                    raise ValueError
                check_source(plate, replay)
            elif experiment == "retention":
                from cloud.replan import check_retention
                check_retention(plate, replay)
            elif experiment == "cross":
                from cloud.replan import check_cross
                check_cross(plate, replay)
            elif experiment == "speed":
                if replay.keys() != {"experiment", "controller", "pins", "grid"} or replay["controller"] != "primed":
                    raise ValueError
            elif experiment in ("approachcheck", "handoffseed", *DIAGNOSTICS):
                from cloud.approach import UPDATES
                if (replay["controller"] != "primed" or replay["parent"]["updates"] != 1
                        or replay["summary"]["updates"] != UPDATES):
                    raise ValueError
                if experiment in LIVE_OFFSETS:
                    check_source(plate, replay)
            if fixed_kernels and experiment not in ("pi05ring", "pi05refined", *PAIRED, *COLLECTION):
                raise ValueError
            if extraction and (plate not in ("A", "B") or tool not in ("hook", "probe")
                               or ((blades or experiment in ("flank", "seat", "clasp")) and tool != "hook")
                               or (experiment == "replay" and tool != "probe")):
                raise ValueError
            passive = blades or experiment in ("seat", "clasp")
            cases = trials.get(tool, ())

            def execute(*args, cwd="/root"):
                return subprocess.run(
                    args, cwd=cwd, check=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=remaining()
                ).stdout

            def test_contact(build, run):
                nonlocal stage
                from cloud.scene import make_station

                ring, scene = build / "ring.xml", build / "station.xml"
                frames = build / "frames"
                # Independent refinements around the recorded 96-node, 50 us run.
                for nodes, dt in [(96, 50), (48, 50), (192, 50), (96, 100), (96, 25)]:
                    central = (nodes, dt) == (96, 50)
                    args = (build / "oring_fixture", plate, str(nodes), f"{dt}e-6", ring)
                    stage = "fixture"
                    execute(*args)
                    make_station(Path("/opt/yam"), scene, ring, tool=tool)
                    stage = "contact"
                    stroke = (build / "oring_contact", scene, run, plate, tool)
                    execute(*stroke, "nominal", *([frames] if central else []))
                    if central:
                        for mode in ("clear", "smooth", "angle"):
                            execute(*stroke, mode)
                    for test in ("friction", "squeeze"):
                        stage = test
                        execute(build / f"oring_{test}", ring, run / f"{test}.csv")
                    if central:
                        stage = "alignment"
                        execute(*args, "half")
                        make_station(Path("/opt/yam"), scene, ring, tool=tool)
                        execute(*stroke, "half")

            def test_extraction(build, run):
                nonlocal stage
                from concurrent.futures import ThreadPoolExecutor
                from cloud.scene import make_station

                program = build / ("oring_capture" if capture else "oring_extraction")

                class CaseFailure(Exception):
                    pass

                def merge_release():
                    # The recorded trial writes directly into run. Read it before
                    # combining the remaining traces in validation order.
                    header = None
                    traces = []
                    for i, (_, _, mode) in enumerate(cases):
                        src = (run if i == 0 else build / f"case-{i}") / "release.csv"
                        # Only the filmed unit-ratio run records the peel drop.
                        expected = (experiment == "peeldrop" and i == 0 if peel else
                                    experiment == "slipout" or mode in ("open", "smooth", "supported"))
                        if not expected:
                            if src.exists():
                                raise ValueError("Unexpected release trace")
                            continue
                        labels, _, rows = src.read_bytes().partition(b"\n")
                        if (not labels.strip() or not rows.strip() or not rows.endswith(b"\n")
                                or (header is not None and labels != header)):
                            raise ValueError("Invalid release trace")
                        if peel:
                            if (not labels.startswith(b"case,time_s,") or rows.count(b"\n") != 20_001
                                    or any(not row.startswith(b"unit,") for row in rows.splitlines())):
                                raise ValueError("Invalid peel drop trace")
                            continue  # Already in the run directory.
                        header = labels
                        traces.append(rows)
                    if traces:
                        with (run / "release.csv").open("wb") as stream:
                            stream.write(header + b"\n")
                            stream.writelines(traces)

                def simulate(i):
                    nodes, dt, mode = cases[i]
                    work = build / f"case-{i}" if blades else build
                    output = work if blades and i else run
                    ring, scene = work / "ring.xml", work / "station.xml"
                    step = "fixture"
                    try:
                        if blades:
                            work.mkdir()
                        execute(build / "oring_fixture", plate, str(nodes), f"{dt}e-6", ring,
                                *(["half"] if mode in ("half", "limit_half", "edge_half") else []), cwd=work)
                        make_station(Path("/opt/yam"), scene, ring, tool=tool,
                                     pads=(tool == "hook" and not passive), clip=passive,
                                     flexible=blades and mode != "rigid", capture=capture, opposed=peel)
                        step = f"{experiment}-{mode}-{nodes}-{dt}"
                        if output != run:
                            # The native append path requires an existing file.
                            csv = output / "validation.csv"
                            csv.touch(exist_ok=False)
                        execute(program, scene, output, plate, tool, experiment, mode,
                                *([build / "frames"] if i == 0 else []), cwd=work)
                        if output != run:
                            row = csv.read_bytes()
                            if not row.strip() or not row.endswith(b"\n") or row.count(b"\n") != 1:
                                raise ValueError("Expected one validation row")
                            return row
                    except Exception as exc:
                        # Only the caller updates the job's diagnostic stage.
                        raise CaseFailure(step) from exc

                try:
                    if not capture:
                        simulate(0)
                    remaining = range(1, len(cases))
                    if blades:
                        # Only case zero writes to the run directory and frames.
                        # Overlap its replay with the finest capture refinements.
                        order = sorted(remaining, key=lambda i: cases[i][1] / cases[i][0])
                        with ThreadPoolExecutor(max_workers=cores) as pool:
                            recording = pool.submit(simulate, 0) if capture else None
                            results = {i: pool.submit(simulate, i) for i in order}
                            if recording is not None:
                                recording.result()
                            rows = [results[i].result() for i in remaining]
                        stage = "validation"
                        with (run / "validation.csv").open("ab") as stream:
                            stream.writelines(rows)
                        if capture:
                            stage = "release"
                            merge_release()
                    else:
                        for i in remaining:
                            simulate(i)
                except CaseFailure as exc:
                    stage = str(exc)
                    raise exc.__cause__
                stage = "review"
                execute(program, "--review", run)

            def inspect_station(build, run):
                nonlocal stage
                from cloud.fixture import DEVELOPMENT, MESHES, TIMESTEPS
                from cloud.scene import make_station

                stage = "ring"
                for label in DEVELOPMENT:
                    for nodes in MESHES:
                        for dt in TIMESTEPS:
                            scene = build / "ring.xml"
                            execute(build / "oring_fixture", label, str(nodes), str(dt), scene)
                            execute(build / "oring_validation", label, scene, run / "validation.csv")
                stage = "station"
                execute(build / "oring_fixture", plate, "48", "0.0001", build / "ring.xml")
                scene = make_station(Path("/opt/yam"), build / "station.xml", build / "ring.xml", tool=tool)
                frames = build / "frames"
                execute(build / "oring_station", scene, run, frames, plate, tool)

            def encode_video(build, run):
                nonlocal stage
                frames = build / "frames"
                stage = "encode"
                encode = ("ffmpeg", "-v", "error", "-nostdin")
                # An offline worker cannot stage a large return value in blob
                # storage. Budget the clip plus its burst and metadata
                # below the 2 MiB inline limit, preserving all camera frames.
                # Leave room for up to 28 s of handoff comparisons.
                peak = "500k" if experiment in ("handoffimpulse", "handoffguards", *BOUNDED) else "540k"
                rate = ("-maxrate", peak, "-bufsize", "900k") if trace_paths else ()
                execute(*encode, "-framerate", "30" if policy or collection else "20", "-i", frames / "%d.ppm", "-an", "-c:v",
                        "libx264", "-threads", "2", "-crf", "17", *rate, "-pix_fmt", "yuv420p",
                        *(["-vf", "tpad=stop_mode=clone:stop=19"] if capture or experiment in SHALLOW else []),
                        "-movflags", "+faststart", build / "views.mp4")
                if rate and (build / "views.mp4").stat().st_size > 1_950_000:
                    raise ValueError("Offline video exceeds the inline return budget")
                preview = ("0.ppm" if policy or collection else "320.ppm" if deposit else "200.ppm" if tray else "115.ppm" if peel else
                           "29.ppm" if experiment == "station" else "17.ppm")
                still = build / "calibration.ppm" if (build / "calibration.ppm").is_file() else frames / preview
                execute(*encode, "-i", still,
                        "-q:v", "2", run / "preview.jpg")

            def prepare(root):
                nonlocal stage
                run = root / artifact_id
                build = root / "build"
                stage = "build"
                execute("cmake", "-S", ".", "-B", build, "-DCMAKE_BUILD_TYPE=Release",
                        "-DMUJOCO_ROOT=/opt/mujoco", "-DORING_STATION=" + ("ON" if station else "OFF"))
                execute("cmake", "--build", build, "--parallel", str(min(cores, 4)))
                stage = "ctest"
                log = execute("ctest", "--test-dir", build, "--no-tests=error", "--verbose")
                stage = "simulation"
                run.mkdir(exist_ok=False)
                (run / "ctest.log").write_bytes(log)
                def mark(label):
                    nonlocal stage
                    stage = label
                    remaining()

                if paired:
                    if experiment in LATERAL:
                        from cloud.lateral import evaluate, render_report
                    elif experiment == "receiver":
                        from cloud.receiver import evaluate, render_report
                    elif experiment == "isolate":
                        from cloud.isolate import evaluate, render_report
                    elif experiment in LIVE_OFFSETS:
                        from cloud.offset import evaluate, render_report
                    elif experiment in REPLAN_JOBS:
                        from cloud.replan import evaluate, render_report
                    elif experiment == "bounded":
                        from cloud.bounded import evaluate, render_report
                    elif experiment == "handoffguards":
                        from cloud.handoff_guards import evaluate, render_report
                    elif experiment == "handoffimpulse":
                        from cloud.handoff_impulse import evaluate, render_report
                    elif experiment in HANDOFF_CONTACT:
                        from cloud.handoff_contact import evaluate, render_report
                    elif experiment == "armhandoff":
                        from cloud.handoff import evaluate, render_report
                    elif experiment == "preview":
                        from cloud.preview import evaluate, render_report
                    elif experiment == "paths":
                        from cloud.paths import evaluate, render_report
                    elif experiment == "slides":
                        from cloud.slides import evaluate, render_report
                    else:
                        from cloud.validation import evaluate, render_report
                    options = {"remaining": remaining} if experiment in BOUNDED else {}
                    evaluate(build, run, plate, replay, execute, mark, **options)
                elif experiment == "outward":
                    from cloud.outward import evaluate, render_report
                    evaluate(build, run, plate, replay, execute, mark)
                elif experiment == "control":
                    from cloud.control import evaluate, render_report
                    evaluate(build, run, plate, replay, execute, mark)
                elif experiment in PILOT:
                    from cloud.pilot import collect, render_report
                    collect(build, run, plate, commit, execute, mark, experiment)
                elif collection:
                    from cloud.collection import collect, render_report
                    collect(build, run, plate, commit, execute, mark)
                elif policy:
                    from cloud.policy import evaluate, render_report
                    evaluate(build, run, plate, experiment, execute, mark, volume, replay,
                             fixed_kernels=fixed_kernels)
                elif contact:
                    from cloud.contact_report import render_report
                    test_contact(build, run)
                elif extraction:
                    if deposit:
                        from cloud.deposit_report import render_report
                    elif tray:
                        from cloud.tray_report import render_report
                    elif peel:
                        from cloud.peel_report import render_report
                    elif capture:
                        from cloud.capture_report import render_report
                    else:
                        from cloud.extraction_report import render_report
                    test_extraction(build, run)
                elif station:
                    from cloud.station_report import render_report
                    inspect_station(build, run)
                else:
                    from cloud.report import render_report
                    execute(build / "oring_reference", "--output-dir", run)

                stage = "report"
                summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
                if contact:
                    summary["sweep"] = json.loads(execute(build / "oring_review", run))
                    (run / "summary.json").write_text(json.dumps(summary, allow_nan=False) + "\n")
                # A finite measurement that fails its physical screen is still evidence.
                # Invalid simulations exit nonzero before reaching this point.
                if summary["mujoco_version"] != version:
                    raise ValueError
                if paired and (summary["experiment"] != experiment
                               or summary["protocol"]["controller"] != replay["controller"]):
                    raise ValueError
                if experiment in REPLAN_JOBS and summary["protocol"]["grid"] != replay["grid"]:
                    raise ValueError
                if extraction and (summary["experiment"] != experiment or type(summary["passed"]) is not bool):
                    raise ValueError
                if experiment == "reference" and summary["passed"] is not True:
                    raise ValueError
                if experiment == "station" and summary["arms"]["passed"] is not True:
                    raise ValueError
                if station and (summary["replay_identical"] is not True or
                                (summary["plate"], summary["tool"]) != (plate, tool)):
                    raise ValueError
                if station:
                    encode_video(build, run)
                    stage = "report"
                    render_report(run, tag=video_draft)
                else:
                    render_report(run)
                stage = "verification"
                config = {
                    "experiment": experiment,
                    "model": "models/station.xml" if station else "models/fixtures/reference.xml",
                    "mujoco_version": version,
                    "mujoco_archive_sha256": digest,
                    "steps": summary["steps"] if deposit or policy or collection else round(summary["duration_s"] / summary["timestep_s"]),
                    "timestep_s": summary["timestep_s"],
                    "build_type": "Release",
                    "location": {"provider": "modal", "volume": volume_name, "directory": artifact_id},
                }
                if station:
                    # The movie stays outside the volume inventory. Return it once to the launcher.
                    if deposit:
                        config["landing_dt_s"] = summary["landing_dt_s"]
                    movie = build / "views.mp4"
                    if not 0 < movie.stat().st_size <= VIDEO_LIMIT:
                        raise ValueError
                    clip = movie.read_bytes()
                    if clip[4:8] != b"ftyp":
                        raise ValueError
                    config["video"] = {"tag": video_draft, "sha256": hashlib.sha256(clip).hexdigest(),
                                       "size_bytes": len(clip)}
                    config.update(plate=plate, tool=tool, nodes=48 if experiment == "station" else 96,
                                  upstream=json.loads(Path("/opt/yam/source.json").read_text()))
                    if experiment in ("control", "outward"):
                        config.update(protocol=summary["protocol"])
                    elif collection:
                        config.update(protocol=summary["protocol"], dataset=summary["dataset"],
                                      landing_dt_s=summary["landing_dt_s"])
                    if policy:
                        stock = experiment in ("stockcheck", "pi05block", "yamcheck")
                        config.update(protocol=summary["protocol"],
                                      nodes=[96,192] if experiment=="impact" else 0 if stock else 96)
                        if experiment in (*REPLAN_JOBS, *HANDOFF_CONTACT):
                            config["nodes"] = summary["protocol"]["nodes"]
                    if extraction:
                        model = "blade" if blades else "clip" if passive else "pads" if tool == "hook" else "probe"
                        config["tool_model"] = f"models/tools/{model}.xml"
                        if capture:
                            config["receiver_model"] = config["tool_model"]
                        if any(mode == "rigid" for _, _, mode in cases):
                            config["rigid_control"] = "models/tools/clip.xml"
                        config["cases"] = [dict(nodes=n, timestep_us=dt, mode=mode) for n, dt, mode in cases]
                public_record = register(root, artifact_id, commit, config)
                if verify(root, artifact_id) != public_record:
                    raise ValueError
                return {"record": public_record, "video": clip} if station else public_record

            # Seal on the worker's native filesystem before crossing the mount.
            # Copy the manifest last, after every member has been closed.
            with tempfile.TemporaryDirectory() as work:
                root = Path(work)
                result = prepare(root)
                stage = "persistence"
                if experiment in ("collect", *PILOT):
                    from cloud.collection import persist
                    persist(root / "episodes", Path("/artifacts/datasets") / artifact_id,
                            json.loads((root / artifact_id / "summary.json").read_text())["dataset"])
                destination = Path("/artifacts") / artifact_id
                destination.mkdir(exist_ok=False)
                files = sorted(p.name for p in (root / artifact_id).iterdir() if p.name != "private.json")
                for name in files + ["private.json"]:
                    shutil.copyfile(root / artifact_id / name, destination / name)
                volume.commit()
                return result
        except subprocess.CalledProcessError as exc:
            # Only local build and simulation processes enter this path.
            # Neither the SDK nor the networked image builder feeds this stream.
            detail = exc.stdout.decode("utf-8", errors="replace")
            if stage == "ctest" and "***Failed" in detail:
                detail = detail[:detail.index("***Failed") + 20]
            detail = detail[-1600:]
            detail = re.sub(r"/tmp/[^/ ]+/", "build/", detail)
            return {"failure": stage, "detail": " ".join(detail.split())[-1200:]}
        except Exception as exc:
            detail = type(exc).__name__
            if collection or paired:
                import traceback
                sites = [str(f.lineno) for f in traceback.extract_tb(exc.__traceback__)
                         if Path(f.filename).name in ("lateral.py", "lateral_video.py", "receiver.py", "receiver_video.py",
                                                     "isolate.py", "isolate_video.py",
                                                     "offset.py", "offset_video.py",
                                                     "replan.py", "replan_video.py", "retention_score.py",
                                                     "stride_check.py", "bounded.py", "bounded_video.py",
                                                      "handoff_guards.py", "handoff_guards_video.py",
                                                      "handoff_impulse.py", "handoff_contact.py", "handoff_contact_video.py",
                                                      "handoff.py", "handoff_video.py",
                                                      "preview.py", "preview_video.py",
                                                      "paths.py", "path_reference.py", "path_video.py",
                                                      "slides.py", "slide_video.py",
                                                      "validation.py", "validation_video.py", "paired.py",
                                                      "adapt.py", "approach.py", "collection.py",
                                                      "episodes.py", "control.py", "outward.py",
                                                      "pilot.py", "corpus.py", "teleop.py", "lerobot_dataset.py")]
                detail += " lines " + " ".join(sites)
            return {"failure": stage, "detail": detail}

    return app, run_job
