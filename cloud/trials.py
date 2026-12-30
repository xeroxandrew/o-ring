"""Native extraction cases as (nodes, step in microseconds, case)."""

SHALLOW = ("depth", "refine", "damping", "threshold")
CAPTURE = ("capture", "handoff", "timing", "finest", "slipout")
PEEL = ("peel", "peelmesh", "peeltime", "peeldrop", "peelpad", "peelseat")
TRAY = ("tray", "traymesh", "traytime", "traygrip")
DEPOSIT = ("deposit", "depositmesh", "deposittime")
DUAL_ARM = CAPTURE + PEEL + TRAY + DEPOSIT


def _shallow_cases(experiment):
    # C++ assigns pose and damping. The first row is filmed and replayed.
    if experiment == "damping":
        return [(96, step, prefix + mode)
                for prefix, steps in (("", (50, 25, 12.5, 6.25)), ("out_", (50, 12.5)))
                for mode in ("z50", "z03", "z25", "z100", "z150")
                for step in steps]
    prefixes = ("out_", "", "in_")
    heights = ("raised", "up45", "up40", "up35", "up37p5", "up42p5", "up47p5")
    offsets = [prefix + height for prefix in prefixes for height in heights]
    if experiment == "depth":
        return ([(nodes, 50, mode) for mode in offsets for nodes in (96, 192)]
                + [(192, 25, prefix + "raised") for prefix in prefixes])
    if experiment == "refine":
        return [(96, 50, "raised")] + [(96, dt, mode) for mode in offsets for dt in (25, 12.5)]
    fine = [p + h for p in prefixes for h in heights[:4]]
    fine.extend(("out_up37p5", "up42p5", "in_up42p5"))
    return [(96, 50, "in_raised")] + [(96, 6.25, mode) for mode in fine]


def extraction_cases(experiment, tool):
    poses = ("nominal", "limit", "edge")
    if experiment == "capture":
        return ([(96, 25, name) for name in (*poses, "lower", "higher", "inward")]
                + [(96, 12.5, name) for name in ("open", "smooth", "supported", "nominal")])
    if experiment == "peel":
        return [(96, 25, name) for name in (*poses, "still", "short", "mid", "inward",
                                            "five", "ten", "twenty")]
    if experiment == "tray":
        return [(96, 25, name) for name in (*poses, "inward", "near", "five")]
    if experiment == "deposit":
        return [(96, 25, name) for name in (*poses, "inward", "closed", "stay")]
    if experiment == "traygrip":
        return [(96, 25, name) for name in ("nominal", "original", "damped", "double",
                                            "matched", "longer", "edge", "five")]
    if experiment == "peeldrop":
        return ([(96, step, "unit") for step in (25, 12.5, 6.25)]
                + [(96, step, "floor") for step in (12.5, 6.25)])
    if experiment == "peelpad":
        return [(96, 25, name) for name in ("nominal", "legacy", "soft", "medium", "hard",
                                            "damped", "fastpad", "five", "ten", "twenty")]
    if experiment == "peelseat":
        return [(96, 25, name) for name in ("nominal", "passive", "legacy", "soft", "medium", "firm",
                                            "edge", "inward", "firm_edge", "firm_inward",
                                            "gentle", "gentle_edge")]
    if experiment in ("handoff", "peelmesh", "traymesh", "depositmesh"):
        mesh = [(n, 25, name) for name in poses for n in (96, 192)]
        mesh.extend((96, 25, name) for name in ("half", "limit_half", "edge_half"))
        if experiment == "handoff":
            mesh.extend((96, 6.25, name) for name in ("open", "smooth", "supported", "nominal"))
        elif experiment == "depositmesh":
            mesh.extend((96, 25, name) for name in ("inward", "closed", "stay"))
        return mesh
    timesteps = {"timing": (25, 50, 12.5, 6.25), "finest": (25, 6.25, 3.125),
                 "peeltime": (25, 12.5, 6.25), "traytime": (25, 12.5, 6.25),
                 "deposittime": (25, 12.5, 6.25)}
    if experiment in timesteps:
        cases = [(96, dt, name) for name in poses for dt in timesteps[experiment]]
        if experiment == "deposittime":
            cases.extend([(192, 12.5, "edge"), (96, 12.5, "edge_half")])
        return cases
    if experiment == "slipout":
        return [(96, 12.5, name) for name in ("smooth", "legacy", "stiff", "fast", "slow", "quick",
                                             "slow_new", "firm", "supported", "open", "nominal")]
    if experiment in SHALLOW:
        return _shallow_cases(experiment)
    # The first row is the recorded stroke. Change one variable per comparison.
    cases = [(96, 50, "nominal"), (192, 50, "nominal"), (96, 25, "nominal"),
             (96, 50, "half"), (96, 50, "clear"), (96, 50, "smooth")]
    if experiment in ("lift", "replay", "clasp"):
        cases.extend([(96, 50, "inward"), (96, 50, "outward")])
        control = "shallow" if experiment == "clasp" else "vertical"
        cases.append((96, 50, control) if tool == "hook" else (192, 50, "outward"))
    if experiment in ("bend", "tolerance"):
        cases.extend((96, 50, label) for label in ("rigid", "soft", "stiff"))
        cases.extend([(96, 12.5, "nominal"), (96, 6.25, "nominal")])
    if experiment == "bend":
        cases.append((96, 12.5, "smooth"))
    if experiment == "tolerance":
        cases.extend((96, 50, label) for label in (
            "inward", "outward", "left", "right", "low", "high",
            "in_low", "out_low", "in_high", "out_high"))
    if experiment == "margin":
        cases.extend((96, 50, label) for label in (
            "steep", "flat", "deep", "raised", "in_deep", "out_deep", "in_raised", "out_raised",
            "inward", "outward"))
        cases.extend([(192, 50, "outward"), (96, 25, "outward")])
    return cases
