"""Paired 30 Hz replays with one fixed target sequence per placement."""

from concurrent.futures import ThreadPoolExecutor
import csv
from html import escape
import json
import math
from pathlib import Path

from cloud import collection, control, pi05, policy
from cloud.station_report import _policy, player


# Physical offsets in µm, shallow then outward. Reserve these for development.
PLACEMENTS = {"edge": (35, 50), "outer46": (35, 46), "outer49": (33, 49),
              "outer50": (30, 50), "outer48": (18, 48)}
LEVELS = (4, 2, 1)
CASES = [(mode, level) for level in LEVELS for mode in PLACEMENTS]


def targets(build, scene, plate, original, execute):
    result = {}
    hashes = set()
    for mode in PLACEMENTS:
        path = build/(mode+".targets")
        execute(build/"oring_capture", "--targets", scene, plate, mode, path)
        state = collection.JOINTS.unpack(Path(str(path)+".state").read_bytes())
        data = path.read_bytes()
        commands = list(collection.JOINTS.iter_unpack(data))
        digest = collection._hash(path)
        if (len(commands) != collection.STEPS or digest in hashes or
                not all(math.isfinite(x) for row in [state, *commands] for x in row)):
            raise ValueError("Incomplete or duplicate placement")
        hashes.add(digest)
        if mode == "edge":
            tape, rows, _ = original
            if data != tape.read_bytes() or list(state) != collection._vector(rows[0], "state"):
                raise ValueError("Historical reset or command mismatch")
        rows = [{f"command_{i}": x for i, x in enumerate(q)} for q in commands]
        rows[0].update({f"state_{i}": x for i, x in enumerate(state)})
        result[mode] = path, rows, digest
    return result


def margins(path, item):
    rows = collection._read(path/"margin.csv")
    if [r["side"] for r in rows] != ["left", "right"]:
        raise ValueError("Missing arm")
    result = {}
    for row in rows:
        side = row.pop("side")
        r = {k: float(v) for k, v in row.items()}
        if (not all(map(math.isfinite, r.values())) or r["allowance_m"] < 0
                or not 0 <= r["time_s"] <= item["elapsed_s"]
                or abs(min(r["tip_m"], r["shaft_m"])-r["allowance_m"]-r["margin_m"]) > 1e-14):
            raise ValueError("Invalid clearance breakdown")
        result[side] = r
    if min(r["margin_m"] for r in result.values()) != item["gap_m"]:
        raise ValueError("Clearance differs from guard")
    return result


def compare(results):
    if [(r["mode"], r["factor"]) for r in results] != CASES:
        raise ValueError("Unexpected refinement cases")
    pairs = []
    for mode in PLACEMENTS:
        fine, mid, base = [r for r in results if r["mode"] == mode]
        if len({r["commands_sha256"] for r in (fine, mid, base)}) != 1:
            raise ValueError("Unpaired targets")
        shift = abs(fine["gap_m"]-mid["gap_m"])
        # Compare against the finest positive bound. Keep a guard failure
        # visible even when the two finer levels agree with each other.
        pairs.append(dict(mode=mode, change_m=shift, coarse_change_m=abs(mid["gap_m"]-base["gap_m"]),
                          passed=all(r["correct"] for r in (fine, mid, base))
                          and shift < .1*fine["gap_m"]))
    return pairs


def evaluate(build, run, plate, record, execute, mark):
    pi05._select_kernels(True)
    mark("outward-inputs")
    source, meta, summary = control.verified_source(Path("/artifacts"), record, plate)
    scene, recorded = control.inputs(build, source, meta)
    tapes = targets(build, scene, plate, recorded["edge"], execute)

    def simulate(index):
        mode, factor = (CASES + [CASES[0]])[index]
        path, rows, digest = tapes[mode]
        work = build/str(index)
        work.mkdir()
        execute(build/"oring_policy", scene, work, plate, "--outward", path, mode, str(factor),
                *([build/"frames"] if index == 0 else []))
        item = collection.check_replay(work, rows, refinement=factor)
        item.update(mode=mode, factor=factor, commands_sha256=digest, arms=margins(work, item),
                    correct=collection.qualifies(mode, item))
        with (work/"states.csv").open() as fh:
            states = list(csv.reader(fh))
        return item, states, collection._hash(work/"drive.csv")

    mark("outward-simulation")
    # Start all long cases first, including the repeat without rendering.
    order = [0, len(CASES), *range(1, len(CASES))]
    with ThreadPoolExecutor(max_workers=8) as pool:
        jobs = {i: pool.submit(simulate, i) for i in order}
        trials = [jobs[i].result() for i in range(len(order))]
    mark("outward-check")
    if trials.pop() != trials[0]:
        raise ValueError("Nonrepeatable refined replay")
    results = [r for r, _, _ in trials]
    comparisons = compare(results)
    with (run/"trajectory.csv").open("w", newline="") as file:
        out = csv.writer(file)
        out.writerow(["case", "frame", "start_s", "end_s", "limited", "slewed",
                      *(f"{k}_{j}" for k in ("state", "target", "applied", "next") for j in range(14))])
        starts = {}
        for i, (r, trace, _) in enumerate(trials):
            for row in trace:
                if starts.setdefault(row[0], row[1]) != row[1]:
                    raise ValueError("Shifted command time")
                out.writerow([i, *row])
    with (run/"validation.csv").open("w", newline="") as file:
        out = csv.DictWriter(file, ["mode", "factor", "correct", *policy.FIELDS, "min_camera_gap_m",
                                    "pair", "commands_sha256"], extrasaction="ignore")
        out.writeheader()
        out.writerows(results)
    protocol = dict(cases=CASES, placements_um=PLACEMENTS, fixed_kernels=True, xla_flags=pi05.FIXED_KERNELS,
                    source_commit=record["git_commit"], dataset_sha256=summary["dataset"]["sha256"],
                    fps=30, nodes=96, tracker=collection.TRACKER, filmed=CASES[0], repeat=CASES[0])
    collection._dump(run/"summary.json", dict(
        experiment="outward", plate=plate, tool="hook", protocol=protocol, results=results, pairs=comparisons,
        mujoco_version=summary["mujoco_version"], timestep_s=results[0]["dt_s"],
        frames=sum(int(r["frames"]) for r in results), steps=sum(int(r["steps"]) for r in results)
        + int(results[0]["steps"]), video_frames=int(results[0]["frames"])+1,
        replay_identical=True, edge_identical=True, passed=all(r["passed"] for r in comparisons)))


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    title = "Outward clearance · Plate "+data["plate"]
    rows = ""
    for r in data["results"]:
        side, arm = min(r["arms"].items(), key=lambda kv: kv[1]["margin_m"])
        cells = [" / ".join(map(str, PLACEMENTS[r["mode"]])), r["dt_s"]*1e6, side,
                 *[f"{x*1e6:.4f}" for x in (min(arm["tip_m"], arm["shaft_m"]), arm["allowance_m"],
                                             r["gap_m"], r["overlap_m"])],
                 f'{arm["time_s"]:.5f}', r["outcome"]]
        rows += "<tr>"+"".join(f"<td>{escape(str(c))}</td>" for c in cells)+"</tr>"
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>{title}</title><style>body{{font:16px system-ui;color:#15374a;max-width:980px;margin:3em auto}}
video{{width:100%}}table{{border-collapse:collapse;width:100%}}td,th{{text-align:left;padding:7px;border-bottom:1px solid #ccc}}
pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style><h1>{title}</h1>
<p>{sum(r['passed'] for r in data['pairs'])} of 5 placements passed all three replays and changed by
less than 10% of the finest margin on the last refinement.</p>{player(run.name, tag)}
<p>Video shows the original 35 / 50 µm placement at the finest step. The first interval uses 1/16 of
the listed step. Each placement keeps the same reset, commands and command times.</p>
<table><tr><th>Shallow / out (µm)</th><th>Step (µs)</th><th>Arm</th><th>Swept (µm)</th>
<th>Bend (µm)</th><th>Margin (µm)</th><th>Overlap (µm)</th><th>Minimum at (s)</th><th>Stop</th></tr>{rows}</table>
<p>The swept minimum and peak bend can occur at different times. Time marks when their combined
bound first reached its final value.</p><details><summary>Both arms and outcomes</summary>
<pre>{escape(json.dumps(data, indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
