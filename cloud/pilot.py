"""Private scripted demonstrations, held-out placements and paired release retries."""

from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
from html import escape
import json
from pathlib import Path
import shutil

from cloud import collection as c, corpus, episodes, pi05, policy
from cloud.scene import make_station
from cloud.station_report import _policy, player


# Freeze the family before capture. Both plates and both retry branches
# share one split for a given (shallow error, radial error) in micrometres.
PLACEMENTS = {
    "pilot": {"train1": (5, 21), "train2": (27, -24), "train3": (13, -6),
              "train4": (30, 31), "train5": (20, 5), "train6": (8, -33)},
    "holdout": {"valid1": (17, 28), "valid2": (25, -15), "test1": (9, 12), "test2": (29, -30)},
    "recovery": {"retry": (22, 17), "missed": (22, 17)},
    "stress": {"stress1": (14, 19), "stress2": (26, -20), "stress3": (7, -25), "stress4": (27, 17)},
}
INTERVENTION = 133


def plan(plate, experiment):
    if plate not in ("A", "B") or experiment not in PLACEMENTS:
        raise ValueError("Unknown pilot request")
    base = (1000 if plate == "A" else 2000) + {"pilot": 0, "holdout": 6, "recovery": 10, "stress": 11}[experiment]
    cases = []
    for i, (mode, (shallow, radial)) in enumerate(PLACEMENTS[experiment].items(), 1):
        split = {"pilot": "train", "recovery": "recovery", "stress": "stress",
                 "holdout": "validation" if mode.startswith("valid") else "test"}[experiment]
        seed = base + (1 if experiment == "recovery" else i)
        cases.append(dict(mode=mode, seed=seed, group=f"deposit-v2-{shallow}-{radial}", split=split,
                          shallow_um=shallow, radial_um=radial, source="script", control=mode=="missed",
                          recovery="delayed_release" if mode=="retry" else None))
    return cases


def classify(case, measurement, replay):
    mode = "closed" if case["control"] else case["mode"]
    outcome = measurement["outcome"]
    valid = measurement["valid"] == "1" and measurement["faults"] == "0"
    if case["control"]:
        correct = (valid and outcome=="held" and float(measurement["release_ms"]) < 0
                   and float(measurement["impact_ms"]) < 0 and c.qualifies(mode, replay))
        return "negative_control", correct
    if not valid or outcome!="deposited":
        return "script_failure", False
    verdict = c.disposition(mode, outcome, replay)
    return verdict, verdict=="executable"


def _native(root, case, plate):
    folder = root/case["mode"]/"native"
    scene = json.loads((folder/"scene.json").read_text())
    result, = c._read(folder/"validation.csv")
    if (any(scene[k] != case[k] for k in ("seed", "shallow_um", "radial_um"))
            or (result["case"], result["plate"], result["tool"], result["experiment"]) !=
               (case["mode"], plate, "hook", "deposit")
            or int(result["nodes"]) != 96 or float(result["dt_s"]) != 25e-6
            or float(result["landing_dt_s"]) != 6.25e-6):
        raise ValueError("Unexpected native pilot case")
    return scene, result


def _prefix_digest(path, count):
    digest = hashlib.sha256()
    with path.open("rb") as src:
        while count:
            data = src.read(min(count, 1024*1024))
            if not data:
                raise ValueError("Incomplete recovery images")
            digest.update(data)
            count -= len(data)
    return digest.hexdigest()


def recovery_pair(root, cases):
    """Verify that the first different opening target follows a shared held state."""
    i = INTERVENTION
    retry, missed = cases
    a, b = root/"retry"/"native", root/"missed"/"native"
    if (retry["mode"], missed["mode"]) != ("retry", "missed"):
        raise ValueError("Unexpected recovery branches")
    # Rows before i include their next state. At i, the command and observation
    # still match, but the interval's next state may already differ.
    for name, n in (("transitions.csv", i), ("evaluator.csv", i+1), ("calibration.csv", 3*(i+1))):
        left, right = ((p/name).read_bytes().splitlines(keepends=True) for p in (a, b))
        if len(left) <= n or left[:n+1] != right[:n+1]:
            raise ValueError("Mismatched recovery prefix")
    count = (i+1)*3*policy.PIXELS
    digest = _prefix_digest(a/"rgb.bin", count)
    if digest != _prefix_digest(b/"rgb.bin", count) or (a/"scene.json").read_bytes() != (b/"scene.json").read_bytes():
        raise ValueError("Mismatched recovery observations")
    x, y = (c._read(p/"transitions.csv") for p in (a, b))
    if any(x[i][k] != y[i][k] for k in x[i] if not k.startswith("next_")):
        raise ValueError("Mismatched intervention")
    for left, right in zip(x, y, strict=True):
        if any(left[f"command_{k}"] != right[f"command_{k}"] for k in range(14) if k%7 != 6):
            raise ValueError("Retry changed the arm trajectory")
    # The clip uses the next target. With a three-target arm preview,
    # an early withdrawal could also have affected the observed prefix.
    left, right = ((p.parent/"replay"/"states.csv").read_bytes().splitlines(keepends=True) for p in (a, b))
    complete = min(len(left), len(right)) > i
    if complete and (left[:i] != right[:i] or left[i].split(b",")[5:33] != right[i].split(b",")[5:33]):
        raise ValueError("Replay anticipates the correction")
    labels = c._read(a/"evaluator.csv")
    held = all(float(labels[j][pad+"_n"]) > 1e-7 for j in (i-1, i)
               for pad in ("left_outer", "left_inner", "right_outer", "right_inner"))
    for slot in (6, 13):
        key = f"command_{slot}"
        if any(float(z[j][key]) for z in (x, y) for j in (i-1, i)) or (
                float(x[i+1][key]), float(y[i+1][key])) != (1., 0.):
            raise ValueError("Wrong release retry")
    result, = c._read(a/"validation.csv")
    released_late = float(result["release_ms"]) > 1000*i/episodes.FPS
    return dict(intervention_frame=i, first_different_target=i+1, prefix_identical=complete,
                prefix_rgb_sha256=digest, held_before_retry=held, delayed_release=released_late,
                qualified=complete and held and released_late and retry["correct"] and missed["correct"])


def collect(build, run, plate, commit, execute, mark, experiment):
    cases = plan(plate, experiment)
    pi05._select_kernels(True)
    mark("pilot-loader")
    import torch
    torch.set_num_threads(1)
    torch.use_deterministic_algorithms(True)
    torch.manual_seed(0)
    mark("pilot-scene")
    root = run.parent/"episodes"
    root.mkdir()
    scenes = {}
    for case in cases:
        mode = case["mode"]
        folder = root/mode if experiment == "stress" else root
        folder.mkdir(exist_ok=True)
        scenes[mode] = folder/"station.xml"
        if not scenes[mode].exists():
            execute(build/"oring_fixture", plate, "96", "0.000025", folder/"ring.xml",
                    *([mode] if experiment == "stress" else []))
            make_station(Path("/opt/yam"), scenes[mode], folder/"ring.xml",
                         clip=True, flexible=True, capture=True, opposed=True)

    def capture(case, path, film=False):
        path.mkdir(parents=True)
        execute(build/"oring_capture", scenes[case["mode"]], path, plate, "hook", "deposit", case["mode"],
                "--collect", str(case["seed"]), *([build/"frames"] if film else []))

    def replay(case):
        mode = case["mode"]
        rows = c.transitions(root/mode/"native")
        tape = build/(mode+".bin")
        tape.write_bytes(b"".join(c.JOINTS.pack(*c._vector(row, "command")) for row in rows))
        out = root/mode/"replay"
        out.mkdir()
        execute(build/"oring_policy", scenes[mode], out, plate, "--replay", tape, mode, c.TRACKER)
        return c.check_replay(out, rows)

    first = root/cases[0]["mode"]/"native"
    repeat = build/"repeat"
    mark("pilot-capture")
    with ThreadPoolExecutor(max_workers=7) as pool:
        jobs = [pool.submit(capture, case, root/case["mode"]/"native", i==0) for i, case in enumerate(cases)]
        jobs.append(pool.submit(capture, cases[0], repeat))
        for job in jobs:
            job.result()
        mark("pilot-repeat")
        for name in ("transitions.csv", "evaluator.csv", "calibration.csv", "validation.csv", "scene.json", "rgb.bin"):
            if c._hash(first/name) != c._hash(repeat/name):
                raise ValueError("Repeated pilot capture differs")
        shutil.rmtree(repeat)
        mark("pilot-score")
        native = [_native(root, case, plate) for case in cases]
        with (run/"validation.csv").open("w", newline="") as fh:
            writer = csv.DictWriter(fh, fieldnames=list(native[0][1]))
            writer.writeheader()
            writer.writerows(row for _, row in native)
        mark("pilot-replay")
        checks = list(pool.map(replay, cases))

    version = native[0][0]["mujoco_version"]
    for case, (settings, measurement), check in zip(cases, native, checks, strict=True):
        if settings["mujoco_version"] != version:
            raise ValueError("Simulator versions differ")
        disposition, correct = classify(case, measurement, check)
        case.update(id=run.name+"-"+case["mode"], scene=settings, outcome=measurement["outcome"],
                    replay=check, disposition=disposition, correct=correct,
                    eligible=experiment=="pilot" and case["split"]=="train" and correct)
    pair = None
    if experiment == "recovery":
        mark("pilot-prefix")
        pair = recovery_pair(root, cases)
        cases[0].update(counterfactual=cases[1]["id"], intervention_frame=INTERVENTION,
                        recovery_start=INTERVENTION if pair["qualified"] else None)

    for case in cases:
        mode = case["mode"]
        mark("pilot-encode-"+mode)
        folder = root/mode
        src = folder/"native"
        rgb = src/"rgb.bin"
        rows = c.transitions(src)
        loader = episodes.write_episode(folder/"lerobot", c.frames(rgb, rows), policy.PROMPTS["ring"])
        case.update(loader=loader, rgb_sha256=c._hash(rgb), commands_sha256=c._hash(build/(mode+".bin")),
                    native_steps=int(rows[-1]["next_tick"]))
        rgb.unlink()

    mark("pilot-seal")
    ids = [case["id"] for case in cases if case["eligible"]]
    protocol = dict(cases=list(PLACEMENTS[experiment]), fps=episodes.FPS, chunk=episodes.CHUNK_SIZE,
                    cameras=c.CAMERAS, tracker=c.TRACKER, preview=c.PREVIEW,
                    fixed_kernels=True, xla_flags=pi05.FIXED_KERNELS, deterministic_cpu=True,
                    controller="absolute targets sampled before the interval", prompt=policy.PROMPTS["ring"],
                    nodes=96, replay_dt_s=6.25e-6, first_ratio=16, lerobot_revision=episodes.REVISION)
    bundle = c.seal(root, dict(version=2, source_commit=commit, plate=plate, session=run.name,
                               experiment=experiment, episodes=cases, protocol=protocol, license="private",
                               operator=None, training_enabled=bool(ids), training_ids=ids, recovery_pair=pair))
    mark("pilot-windows")
    counts = corpus.check_samples(root, bundle["sha256"], experiment)
    telemetry = None
    if experiment == "recovery":
        from cloud import teleop
        mark("teleoperation-schema")
        telemetry = teleop.audit()
    shutil.copyfile(first/"transitions.csv", run/"trajectory.csv")
    passed = all(case["correct"] for case in cases) and (pair is None or pair["qualified"])
    c._dump(run/"summary.json", dict(
        plate=plate, tool="hook", experiment=experiment, protocol=protocol, dataset=bundle,
        results=cases, video_frames=c.STEPS, frames=c.STEPS*len(cases), windows=counts, teleop=telemetry,
        steps=cases[0]["native_steps"], timestep_s=25e-6, landing_dt_s=6.25e-6,
        mujoco_version=version, replay_identical=True, passed=passed, qualified=passed,
        controls_correct=all(case["correct"] for case in cases if case["control"]),
        executable=sum(case["disposition"]=="executable" for case in cases),
        training_eligible=len(ids), recovery_pair=pair))


def render_report(run, tag):
    s = json.loads((run/"summary.json").read_text())
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    title = f'Scripted {s["experiment"]} · Plate {s["plate"]}'
    rows = ""
    for case in s["results"]:
        cells = [case["mode"], case["split"], case["seed"], case["shallow_um"], case["radial_um"],
                 case["outcome"], case["replay"]["outcome"], case["disposition"],
                 "Yes" if case["eligible"] else "No"]
        rows += "<tr>"+"".join(f"<td>{escape(str(x))}</td>" for x in cells)+"</tr>"
    pair = s["recovery_pair"]
    note = ""
    if pair:
        verdict = "passed" if pair["qualified"] else "failed"
        note = f"""<p>The scripted release retry {verdict}. The correction begins at frame 133.
The first different aperture target is at frame 134. Both branches stay outside the training set.</p>"""
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>{title}</title><style>body{{max-width:1080px;margin:3em auto;color:#18384a;font:16px system-ui}}
video{{width:100%}}table{{border-collapse:collapse;width:100%;text-align:left}}
td,th{{padding:8px;border-bottom:1px solid #bbb}}pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style>
<h1>{title}</h1><p>{s['frames']} transitions · {s['executable']} executable deposits ·
{s['training_eligible']} eligible training episodes</p>
{player(run.name, tag)}<p>The video shows the first native script. Replay uses the recorded targets
at 30 Hz with the original reset. All offsets are in micrometres.</p>{note}
<table><tr><th>Case</th><th>Split</th><th>Seed</th><th>Shallow</th><th>Radial</th><th>Script</th>
<th>Replay</th><th>Disposition</th><th>Train</th></tr>{rows}</table>
<details><summary>Checks and provenance</summary><pre>{escape(json.dumps(s, indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
