"""Present the native tray release, landing and groove inspection measurements."""

import json
from pathlib import Path
import re

from cloud.capture_report import _STYLE, _table
from cloud.extraction_report import _change, _plot
from cloud.station_report import _numbers, _policy, _rows, player
from cloud.trials import DEPOSIT, extraction_cases


TRACE = ("time_s,left_outer_n,left_inner_n,right_outer_n,right_inner_n,bottom_m,top_m,tray_up_n,"
         "speed_m_s,left_z_m,right_z_m,inside_m,groove_hits,overlap_m").split(",")
CHECKS = ("plate,tool,experiment,case,nodes,dt_s,landing_dt_s,base_tau_us,arrived,release_ms,"
          "impact_ms,impact_m_s,tray_overlap_m,overlap_m,inside_m,below_m,speed_m_s,support_n,"
          "withdraw_m,clearance_m,initial_hits,final_hits,empty,regrip,settled,withdrawn,tracking_m,"
          "strain,unloaded_ms,reload_n,reload_ms,other_geom,faults,valid,outcome").split(",")
_FLAGS = ("arrived", "empty", "regrip", "settled", "withdrawn")
_OUTCOMES = ("invalid", "held", "lost", "moving", "occupied", "blocked", "deposited")


def _hits(value):
    if not value.is_integer() or not 0 <= value <= 128:
        raise ValueError("Invalid number of blocked groove probes")


def _trials(path, plate, experiment, duration):
    cases = extraction_cases(experiment, "hook")
    expected = {(case, n, step / 1e6) for n, step, case in cases}
    nodes, step, recorded = cases[0]
    trials = []
    for p, tool, exp, case, n, dt, *raw, geom, faults, valid, outcome in _rows(path, CHECKS):
        key = case, int(n), float(dt)
        if (p, tool, exp) != (plate, "hook", experiment) or key not in expected:
            raise ValueError("Unexpected or duplicate deposit trial")
        if not trials and key != (recorded, nodes, step / 1e6):
            raise ValueError("Unexpected recorded trial")
        expected.remove(key)
        fields = dict(zip(CHECKS[6:-4], raw, strict=True))
        mask = int(faults)
        if (valid not in ("0", "1") or any(fields[k] not in ("0", "1") for k in _FLAGS)
                or not 0 <= mask < 4096 or (mask == 0) != (valid == "1")
                or outcome not in _OUTCOMES or (outcome == "invalid") != bool(mask)):
            raise ValueError("Invalid deposit flags")
        if not re.fullmatch(r"[A-Za-z0-9_]+", geom) or (geom != "none") != bool(mask & 2):
            raise ValueError("Invalid contact name")
        values = dict(zip(fields, _numbers(fields.values()), strict=True))
        if values["landing_dt_s"] <= 0 or values["base_tau_us"] <= 0:
            raise ValueError("Invalid landing settings")
        _hits(values["initial_hits"])
        _hits(values["final_hits"])
        for field in ("unloaded_ms", "reload_ms", "release_ms", "impact_ms"):
            if values[field] == -1:
                values[field] = "—"
            elif not 0 <= values[field] <= duration * 1000 + 1e-8:
                raise ValueError("Event time outside trial")
        for field in _FLAGS:
            values[field] = "Yes" if values[field] else "No"
        for name in ("inside", "below", "withdraw", "clearance"):
            values[name + "_mm"] = values[name + "_m"] * 1e3
        values.update(landing_us=values["landing_dt_s"]*1e6, speed_mm_s=values["speed_m_s"]*1e3,
                      impact_mm_s="—" if values["impact_ms"] == "—" else values["impact_m_s"]*1e3,
                      other_geom=geom, faults=mask, outcome=outcome)
        trials.append((key, values, "Failed" if mask else "Valid"))
    if expected:
        raise ValueError("Incomplete deposit sweep")
    return trials


def _plots(path, duration, spacing):
    trace = [_numbers(row) for row in _rows(path, TRACE)]
    if (not trace or abs(trace[-1][0] - duration) > 1e-8
            or any(abs(row[0] - i*spacing) > 1e-8 for i, row in enumerate(trace))):
        raise ValueError("Incomplete deposit trajectory")
    for row in trace:
        _hits(row[12])
    # Keep the landing visible at the end of the much longer transfer.
    window = trace[round(4.1 / spacing):]
    landing = [(row[0] - 4.1, *row[5:9]) for row in window]
    plots = (_plot(landing, "Ring height · mm", ("Bottom", "Top"), 1, 1e3)
             + _plot(landing, "Upward force · mN", ("Tray",), 3, 1e3)
             + _plot(landing, "Node speed · mm/s", ("Peak",), 4, 1e3))
    overview = (_plot(trace, "Picker pad loads · mN", ("Outer", "Inner"), 1, 1e3)
                + _plot(trace, "Receiver pad loads · mN", ("Outer", "Inner"), 3, 1e3)
                + _plot(trace, "Blocked probes", ("Groove",), 12, 1))
    return plots, overview


def render_report(run: Path, tag: str) -> Path:
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    plate, experiment = summary["plate"], summary["experiment"]
    duration, hold = summary["duration_s"], summary["hold_start_s"]
    dt, spacing = summary["timestep_s"], summary["trace_step_s"]
    version = summary["mujoco_version"]
    if (plate not in ("A", "B") or experiment not in DEPOSIT or summary["tool"] != "hook"
            or not isinstance(version, str) or not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", version)
            or any(type(summary[k]) is not bool for k in ("passed", "qualified", "replay_identical"))
            or (duration, hold, spacing) != (4.7, 4.6, .001)):
        raise ValueError("Invalid deposit summary")
    change = _change(summary["max_change"])
    trials = _trials(run / "validation.csv", plate, experiment, duration)
    (case, nodes, step), recorded, _ = trials[0]
    if (dt != step or summary["outcome"] != recorded["outcome"]
            or summary["passed"] != all(flag == "Valid" for _, _, flag in trials)
            or summary["qualified"] and not (summary["passed"] and summary["replay_identical"]
                                             and recorded["outcome"] == "deposited")):
        raise ValueError("Inconsistent deposit summary")
    plots, overview = _plots(run / "trajectory.csv", duration, spacing)
    release = _table(trials, "Release and impact", {
        "arrived": "Arrived", "unloaded_ms": "Unloaded<br>ms", "reload_n": "Reload<br>mN",
        "reload_ms": "Peak reload<br>ms", "release_ms": "Separated<br>ms", "impact_ms": "Impact<br>ms",
        "impact_mm_s": "Impact speed<br>mm/s", "tray_overlap_m": "Tray overlap<br>µm",
        "regrip": "Regrip", "outcome": "Outcome"})
    landing = _table(trials, "Ring position and support", {
        "inside_mm": "Inside margin<br>mm", "below_mm": "Below rim<br>mm",
        "speed_mm_s": "Peak speed<br>mm/s", "support_n": "Mean support<br>mN",
        "settled": "Settled"})
    inspection = _table(trials, "Tool withdrawal and groove inspection", {
        "withdraw_mm": "Tip retreat<br>mm", "clearance_mm": "Tip clearance<br>mm",
        "withdrawn": "Withdrawn", "initial_hits": "Blocked initially", "final_hits": "Blocked at end",
        "empty": "Empty"})
    checks = _table(trials, "Landing and numerical checks", {
        "landing_us": "Landing step<br>µs",
        "base_tau_us": "Base response<br>µs", "overlap_m": "Peak overlap<br>µm",
        "tracking_m": "Tracking<br>µm", "strain": "Strain", "other_geom": "Other contact", "faults": "Fault mask"})
    variants = {
        "deposit": "Closed keeps both clips shut and in place. Stay opens them without withdrawing.",
        "depositmesh": "Repeat three placements with more nodes and a half-edge shift. "
                       "Closed and stay check for incomplete deposits.",
        "deposittime": "Repeat three placements at finer steps. Check the outward offset "
                       "on the denser and shifted meshes at 12.5 µs too.",
    }
    replay = "identical" if summary["replay_identical"] else "mismatch"
    status = "Passed" if summary["passed"] else "Failed"
    qualified = "Passed" if summary["qualified"] else "Failed"
    comparison = f"<span>Maximum change · {change}</span>" if summary["max_change"] is not None else ""
    policy = _policy(tag).replace("script-src 'unsafe-inline'", "script-src 'none'")
    page = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
{policy}<title>Tray deposit · Plate {plate}</title><style>{_STYLE}</style></head><body>
<header>O-RING ROBOTICS · Plate {plate} · MuJoCo {version}</header>
<h1>Release into the tray</h1>
<div class="results"><strong>{case.capitalize()} · {recorded["outcome"]}</strong>
<b class="{status}">Numerical checks · {status}</b>
<b class="{qualified}">Qualification · {qualified}</b>{comparison}</div>
<p>The nominal script lowers the clips by 19.5 mm, opens them at 4400 ms and withdraws
both tools from 4440 to 4600 ms.
{variants[experiment]}</p>
<p>Recorded case · {case} · {nodes} nodes · {dt*1e6:g} µs steps · {recorded["landing_us"]:g} µs landing steps
· Reset replay {replay}</p>
<h2>Lowering, release and landing</h2>
<main><div>{player(run.name, tag)}</div><div>{plots}</div></main>
<p>The landing plots start at 4100 ms. The video, overview plots and table times
start at reset. The plots sample every 1 ms. The tables use every simulation step.</p>
<p>Unloaded marks the first time all four pad forces fall to 0.1 µN or less.
Reload gives the largest later pad force above that threshold.
Separation also requires zero overlap at every pad. Any return of load or overlap fails the trial.
Impact speed is the downward speed of the center of mass when tray support first exceeds 0.1 µN.
A dash means the event did not occur.</p>
{release}{landing}
<h2>Grip and groove occupancy from reset</h2>
<div class="release">{overview}</div>
<p>The simulation checks 128 positions beneath the plate lip. A second check includes the ring
segments between probes. Empty requires both checks to stay clear throughout the final 100 ms.
The same interval supplies peak node speed, mean upward
support from the tray and minimum vertical clearance between the tips and the ring.
Tip retreat uses the smaller upward movement of the two tools.</p>
{inspection}{checks}</body></html>
"""
    output = run / "report.html"
    output.write_text(page, encoding="utf-8")
    return output
