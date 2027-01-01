"""Compare command sources at the original slide and clearance stops."""

from concurrent.futures import ThreadPoolExecutor
import csv
from html import escape
import json
import math
from pathlib import Path
import struct

from cloud import collection, handoff_contact as contact, handoff_guards_video, path_reference, pi05, policy, validation
from cloud.handoff_impulse import DENSE, SEED
from cloud.scene import make_station
from cloud.station_report import _policy, player


REFERENCE = "hook-ab-295b49091668"
LEVELS = DENSE + [(n, 16, phase) for n in (96, 144) for phase in ("aligned", "half")]
PRIMARY = (192, 16, "aligned")
MASKS = {"handoff": "111", "script": "000", "arms": "011", "clips": "100"}
DIVISORS = {"half": 2, "quarter": 4, "eighth": 8, "sixteenth": 16}
BOUNDS = {"stride": 1., "tangent": .5}
GRIDS = {
    "isolate": [(case, PRIMARY, variant) for case in contact.CASES for variant in MASKS],
    "correct": [(case, PRIMARY, variant) for case in contact.CASES for variant in (*DIVISORS, "left")],
    "check": [(case, PRIMARY, variant) for case in contact.CASES for variant in BOUNDS],
    "refine": [(case, level, "tangent") for case in contact.CASES for level in DENSE],
    "mesh": [(case, level, "tangent") for case in contact.CASES for level in LEVELS if level not in DENSE],
}
COMPARE = ("states", "steps", "elapsed_s", "outcome", "guard_pair", "slide_stop", "peak_n", "gap_m",
           "overlap_m", "initial_sha256")


def _key(case, level):
    return "-".join(map(str, (contact._key(*case), *level)))


def source(recording, lookup, volume, pins):
    if recording != SEED:
        raise ValueError("Expected the saved first prediction")
    replay = contact.sweep_source(recording, lookup, volume)
    old = contact._report(REFERENCE, lookup, volume)
    protocol = old["protocol"]
    if (old["experiment"] != "handoffimpulse" or old["plate"] != "AB" or protocol["grid"] != "verify"
            or protocol["recording"] != recording or protocol["progressive"] is not True
            or protocol["horizon"] != 4 or len(old["results"]) != len(LEVELS)*len(contact.CASES)):
        raise ValueError("Expected the verified progressive floor")
    refs = {}
    for case in contact.CASES:
        key = contact._key(*case)
        for level in LEVELS:
            row, = [r for r in old["results"] if r["source"] == key and
                    (r["nodes"], r["factor"], r["phase"]) == level]
            if (row["initial"] != replay["initial"][key] or row["progressive"] is not True
                    or row["initial_sha256"] != contact._digest(replay["inputs"][key])
                    or not 0 < row["steps"] == int(row["steps"]) <= contact.FIRST + 16000*level[1]):
                raise ValueError("Changed reference handoff")
            refs[_key(case, level)] = {k: row[k] for k in COMPARE}
    return dict(replay, pins=pins, references=refs)


def _check_bound(variant, tape, handoff, *, initial=None):
    """Audit the native projection along the requested direction, allowing float32 rounding."""
    actual = list(collection.JOINTS.iter_unpack(tape))
    raw = list(collection.JOINTS.iter_unpack(handoff))
    stride = raw if initial is None else list(collection.JOINTS.iter_unpack(initial))
    if tape[:2*collection.JOINTS.size] != handoff[:2*collection.JOINTS.size]:
        raise ValueError("Changed the handoff anchor")
    for offset in (0, 7):
        arm = slice(offset, offset+6)
        delta = [b-a for a, b in zip(stride[0][arm], stride[1][arm])]
        radius = math.hypot(*delta)*BOUNDS[variant]
        for i in range(2, 16):
            clip = (14*i+offset+6)*4
            if tape[clip:clip+4] != handoff[clip:clip+4]:
                raise ValueError("Changed a clip during arm correction")
            center = [x+(v if variant == "tangent" else 0.) for x, v in zip(actual[i-1][arm], delta)]
            length = math.dist(raw[i][arm], center)
            for x, y, z in zip(center, raw[i][arm], actual[i][arm]):
                # Compare each component with the nearest point on the segment.
                expected = y if length <= radius else x+(y-x)*radius/length
                if not math.isclose(z, expected, rel_tol=6e-8, abs_tol=1e-14):
                    raise ValueError("Changed arm direction or step bound")


def _check_targets(variant, tape, script, handoff):
    """Audit every C++ selection, including the unused tail and both clips."""
    if any(len(chunk) != 16*collection.JOINTS.size for chunk in (tape, handoff)):
        raise ValueError("Missing handoff targets")
    if variant in BOUNDS:
        if script is not None:
            raise ValueError("Unexpected reference script")
        return _check_bound(variant, tape, handoff)
    if len(script) != len(handoff):
        raise ValueError("Missing scripted control")
    for i in (0, 1):
        for j in (0, 7):
            base = (i*14+j)*4
            if script[base:base+24] != handoff[base:base+24]:
                raise ValueError("Changed scripted arm prefix")
    for i in range(16):
        for j in range(14):
            slot = slice((14*i+j)*4, (14*i+j+1)*4)
            channel = 1 if j == 6 else 2 if j == 13 else 0
            if variant in MASKS:
                expected = (handoff if MASKS[variant][channel] == "1" else script)[slot]
            elif i < 2 or j >= 6:
                expected = handoff[slot]
            elif variant == "left":
                expected = script[slot]
            else:
                # Verify the returned bytes independently of the C++ tracker.
                anchor = struct.unpack_from("<f", handoff, (14+j)*4)[0]
                value = struct.unpack("<f", handoff[slot])[0]
                expected = struct.pack("<f", anchor+(value-anchor)/DIVISORS[variant])
            if tape[slot] != expected:
                raise ValueError("Changed arm or clip selection")


def _samples(item, path, matched):
    with path.open() as f:
        rows = [{k: int(v) if k == "step" else float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    last = int(item["steps"])
    steps = {r["step"]: r for r in rows}
    if (not rows or len(steps) != len(rows) or list(steps) != sorted(steps)
            or rows[0]["step"] != 1 or rows[-1]["step"] != last or matched <= last and matched not in steps
            or abs(rows[-1]["end_s"]-item["elapsed_s"]) > 1e-12):
        raise ValueError("Incomplete handoff guard trace")
    for r in rows:
        n = r["step"]-1
        t = contact.BASE*(min(n, contact.FIRST)/16 + max(0, n-contact.FIRST)/item["factor"])
        dt = contact.BASE/16 if n < contact.FIRST else item["dt_s"]
        if (not all(map(math.isfinite, r.values())) or abs(t-r["t_s"]) > 1e-12
                or abs(r["end_s"]-t-dt) > 1e-12
                or r["margin_m"] != min(r["tip_m"], r["shaft_m"])-r["allowance_m"]
                or r["allowance_m"] != r["peak_bend_m"]*4/27):
            raise ValueError("Changed clearance bound or solve clock")
    terminal = rows[-1]
    final = item["measurements"]["last"]
    if any(terminal[k] != final["left_"+k] for k in ("tip_n", "heel_n", "margin_m")):
        raise ValueError("Guard and contact traces disagree")
    item.update(matched_step=matched, matched=steps.get(matched), terminal=terminal, saved_samples=len(rows))
    return rows


def evaluate(build, run, plate, source, execute, mark):
    if plate != "AB" or source["controller"] != "primed" or source["recording"] != SEED:
        raise ValueError("Expected the original A/B handoff")
    grid = source["grid"]
    plan = GRIDS[grid]
    scripts, scenes = {}, {}
    mark("guard-fixtures")
    for case, (nodes, _, phase), variant in plan:
        p, mode, _ = case
        if variant not in BOUNDS and case not in scripts:
            start, = [c for c, _ in validation.cases(p)[::2] if c["mode"] == mode]
            script, _, _ = path_reference.reference(Path("/artifacts"), p, source["pins"], start)
            scripts[case] = b"".join(collection.JOINTS.pack(*q) for q in script.targets[:16])
        key = p, nodes, phase
        if key in scenes:
            continue
        ring = build/f"ring-{p}-{nodes}-{phase}.xml"
        scene = build/f"station-{p}-{nodes}-{phase}.xml"
        execute(build/"oring_fixture", p, str(nodes), "0.00000625", ring, *(["half"] if phase == "half" else []))
        make_station(Path("/opt/yam"), scene, ring, clip=True, flexible=True, capture=True, opposed=True)
        scenes[key] = scene

    def replay(trial):
        case, level, variant = trial
        key = contact._key(*case)
        handoff = source["inputs"][key]
        ref = source["references"][_key(case, level)]
        matched = int(ref["steps"])
        script = scripts.get(case)
        item, tape, _ = contact._trial(build, scenes[case[0], level[0], level[2]], case, level,
                                       (script or b"")+handoff, None, guards=(MASKS.get(variant, variant), matched))
        _check_targets(variant, tape, script, handoff)
        if (item["initial"] != source["initial"][key]
                or variant == "handoff" and any(item[k] != ref[k] for k in COMPARE)):
            raise ValueError("Changed the original handoff")
        item.update(variant=variant, reference=ref, script_sha256=contact._digest(script) if script else None)
        return item, _samples(item, build/item["case"]/"guards.csv", matched)

    mark("guard-replay")
    order = sorted(plan, key=lambda t: -t[1][0]*t[1][1])
    with ThreadPoolExecutor(max_workers=8) as pool:
        trials = dict(zip(order, pool.map(replay, order), strict=True))
    results, traces = [], {}
    with (run/"trajectory.csv").open("w", newline="") as stream, (run/"validation.csv").open("w", newline="") as table:
        trajectory = csv.DictWriter(stream, fieldnames=["case", *trials[plan[0]][1][0]])
        trajectory.writeheader()
        cols = ["case", "seed", "nodes", "phase", "factor", "variant", "guard_pair", "slide_stop", *policy.FIELDS]
        scores = csv.DictWriter(table, fieldnames=cols, extrasaction="ignore")
        scores.writeheader()
        for trial in plan:
            item, rows = trials[trial]
            trajectory.writerows(dict(r, case=item["case"]) for r in rows)
            scores.writerow(item)
            traces[item["case"]] = rows
            results.append(item)
    mark("guard-video")
    protocol = dict(compiler_flag=pi05.FIXED_KERNELS, weights=pi05.REVISION, openpi=pi05.OPENPI,
                    recording=SEED, reference=REFERENCE, controller="primed", progressive=True,
                    grid=grid, fps=30, chunk=16, window=4, horizon=4, first_dt_s=contact.BASE/16,
                    nodes=sorted({r["nodes"] for r in results}),
                    masks=MASKS, left_divisors=DIVISORS, anchor_index=1, step_bounds=BOUNDS,
                    channels=["arms", "left_clip", "right_clip"])
    summary = dict(plate=plate, tool="hook", experiment="handoffguards", protocol=protocol, results=results,
                   frames=sum(r["frames"] for r in results), steps=sum(int(r["steps"]) for r in results),
                   duration_s=sum(r["elapsed_s"] for r in results), timestep_s=contact.BASE,
                   replay_identical=True, mujoco_version="4.2.0", passed=False)
    summary["video_frames"] = handoff_guards_video.render_report(build, summary, traces)
    collection._dump(run/"summary.json", summary)


def render_report(run, tag):
    data = json.loads((run/"summary.json").read_text())
    rows = []
    for r in data["results"]:
        s = r["matched"]
        metrics = [f'{s[field]*scale:.5f}' for field, scale in
                   (("left_ref", 100), ("inner_m", 1e6), ("inner_m_s", 1e3), ("heel_n", 1e3),
                    ("inner_bend_m", 1e6), ("tip_m", 1e6), ("shaft_m", 1e6), ("allowance_m", 1e6))] if s else ["—"]*8
        cells = [r["source"][:8], r["variant"], r["nodes"], r["phase"], 1e6*r["dt_s"], r["matched_step"],
                 *metrics, r["outcome"], f'{1e3*r["elapsed_s"]:.6f}']
        rows.append("<tr>"+"".join(f"<td>{escape(str(c))}</td>" for c in cells)+"</tr>")
    csp = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">{csp}
<title>Handoff guards</title><style>body{{font:16px system-ui;margin:3em;color:#18384a}}
table{{border-collapse:collapse}}td,th{{text-align:right;padding:6px;border-bottom:1px solid #ccc}}
pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style><h1>Left tool at the original stopping solve</h1>
<p>Arms, left and clips identify the scripted channels. Fractions scale left arm motion from the second target.
Stride limits each arm step to its initial length. Tangent allows half that length around continued motion.
Dashes mark an earlier stop. Slide position and velocity
use solve end. Loads, bend and swept distances use solve start. A zero margin alone cannot prove a strike.</p>
{player(run.name, tag)}<table><tr><th>Start</th><th>Variant</th><th>Nodes</th><th>Phase</th><th>Step (µs)</th>
<th>Solve</th><th>Open (%)</th><th>Slide (µm)</th><th>Speed (mm/s)</th><th>Heel (mN)</th><th>Bend (µm)</th>
<th>Tip (µm)</th><th>Shaft (µm)</th><th>Allowance (µm)</th><th>Stop</th><th>End (ms)</th></tr>
{"".join(rows)}</table><details><summary>Reference outcomes and traces</summary>
<pre>{escape(json.dumps(data, indent=2))}</pre></details></html>"""
    (run/"report.html").write_text(html, encoding="utf8")
