"""Native extraction cases as (nodes, step in microseconds, case)."""


def extraction_cases(experiment, tool):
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
