# Artifacts

[Wrist correction timing](https://github.com/xeroxandrew/o-ring/releases/tag/station-early-alignment) · [Lateral alignment](https://github.com/xeroxandrew/o-ring/releases/tag/station-lateral-alignment) · [Live arms](https://github.com/xeroxandrew/o-ring/releases/tag/station-live-arms) · [Receiver clip](https://github.com/xeroxandrew/o-ring/releases/tag/station-receiver-clip) · [Picker clearance](https://github.com/xeroxandrew/o-ring/releases/tag/station-offset-clearance) · [Matched plate offsets](https://github.com/xeroxandrew/o-ring/releases/tag/station-plate-offsets) · [Lift after seating](https://github.com/xeroxandrew/o-ring/releases/tag/station-seating-retention) · [Arm and clip contributions](https://github.com/xeroxandrew/o-ring/releases/tag/station-arm-clip-contributions) · [Fixed-speed approach](https://github.com/xeroxandrew/o-ring/releases/tag/station-fixed-speed) · [Replan clearance](https://github.com/xeroxandrew/o-ring/releases/tag/station-replan-clearance) · [Live bounded replans](https://github.com/xeroxandrew/o-ring/releases/tag/station-bounded-replans) · [Handoff guards](https://github.com/xeroxandrew/o-ring/releases/tag/station-handoff-guards) · [Pad and floor impulse](https://github.com/xeroxandrew/o-ring/releases/tag/station-handoff-impulse) · [Handoff contact](https://github.com/xeroxandrew/o-ring/releases/tag/station-handoff-contact) · [Two-target arm handoff](https://github.com/xeroxandrew/o-ring/releases/tag/station-armhandoff) · [Arm target preview](https://github.com/xeroxandrew/o-ring/releases/tag/station-preview) · [Arm trajectories](https://github.com/xeroxandrew/o-ring/releases/tag/station-paths) · [Clip slide traces](https://github.com/xeroxandrew/o-ring/releases/tag/station-slides) · [Approach training](https://github.com/xeroxandrew/o-ring/releases/tag/station-approach) · [Paired validation](https://github.com/xeroxandrew/o-ring/releases/tag/station-validation) · [Demonstration pilot](https://github.com/xeroxandrew/o-ring/releases/tag/station-pilot) · [Outward clearance](https://github.com/xeroxandrew/o-ring/releases/tag/station-outward) · [Joint tracking](https://github.com/xeroxandrew/o-ring/releases/tag/station-tracking) · [Scripted episodes](https://github.com/xeroxandrew/o-ring/releases/tag/station-episodes) · [First predictions](https://github.com/xeroxandrew/o-ring/releases/tag/station-predictions) · [First contact and calibration](https://github.com/xeroxandrew/o-ring/releases/tag/station-calibration) · [Pretrained YAM](https://github.com/xeroxandrew/o-ring/releases/tag/station-policy) · [Tray release](https://github.com/xeroxandrew/o-ring/releases/tag/station-deposit) · [Tray transfer](https://github.com/xeroxandrew/o-ring/releases/tag/station-tray) · [Grip loss and jaw seating](https://github.com/xeroxandrew/o-ring/releases/tag/station-grip) · [Coordinated peel](https://github.com/xeroxandrew/o-ring/releases/tag/station-peel) · [Receiver contact and timestep](https://github.com/xeroxandrew/o-ring/releases/tag/station-slip) · [Original capture](https://github.com/xeroxandrew/o-ring/releases/tag/station-capture) · [Shallow insertion](https://github.com/xeroxandrew/o-ring/releases/tag/station-depth) · [Blade compliance](https://github.com/xeroxandrew/o-ring/releases/tag/station-blades) · [Loaded rise](https://github.com/xeroxandrew/o-ring/releases/tag/station-roll) · [Side contact and lift](https://github.com/xeroxandrew/o-ring/releases/tag/station-retention) · [Mesh convergence](https://github.com/xeroxandrew/o-ring/releases/tag/station-convergence) · [Original contact sweep](https://github.com/xeroxandrew/o-ring/releases/tag/station-contact) · [Free-space inspection](https://github.com/xeroxandrew/o-ring/releases/tag/station-v2) · [All releases](https://github.com/xeroxandrew/o-ring/releases)

Recordings live on GitHub Releases. Append `.mp4` to the recording name in `artifact_id`. The `video` field records the release tag, SHA-256 and byte count. The contact runs use descriptive names. Older station videos use opaque names.

The [timing recordings](STATUS.md#timing-videos) link to the reviewed source revisions. Both builds match the worker source byte for byte. Only the recording index differed for the second build. The private inventory preserves each original run revision.

The [lateral alignment videos](STATUS.md#wrist-accuracy) show each uncorrected approach alongside its translated path. The first comparison uses the known displacement. The second uses the two wrist images at reset. Each video shows −25, 0 and +25 µm at 0, 5 and 10 seconds. [Run both comparisons](docs/cloud.md#lateral-alignment).

The [live arm videos](STATUS.md#live-arms-with-fixed-clips) compare fixed speed on the left with live π0.5 on the right. Both clips follow fixed schedules throughout. Jump to 0, 5 or 10 seconds for −25, 0 or +25 µm. [Reproduce the pairs](docs/cloud.md#live-arms-with-fixed-clips).

The [receiver clip videos](STATUS.md#receiver-clip) show fixed arm targets for the first five seconds and recorded arm targets for the next five. The left panel uses a fixed right clip and the right panel uses the recorded right clip. Both panels use the same left clip. [Run the comparison](docs/cloud.md#receiver-clip).

The [picker recordings](STATUS.md#picker-recordings) include four saved-command checks and three live comparisons. In the individual clip videos, jump to 5 seconds for the left and right swaps. In the corrected B1 video, jump to 10 seconds for the original failing offset. [Reproduce the checks](docs/cloud.md#picker-clearance-on-b1).

The [offset recordings](STATUS.md#matched-plate-offsets) pair fixed speed on the left with live π0.5 on the right. Jump to 0, 5 or 10 seconds for −25, 0 or +25 µm. A frozen view and dashes on B1 mark the clearance stop before lift. [Reproduce the pairs](docs/cloud.md#matched-plate-offsets).

For the [lift recordings](STATUS.md#lift-recordings), read `lift.passed` in each private result or `lift_passed` in `validation.csv`. The overall task still requires a tray deposit. The native scorer checks every accepted solve. The shorter `trajectory.csv` samples can miss a brief loss. [Run all six workers](docs/cloud.md#lift-after-seating).

The [LoRA update](STATUS.md#action-expert-lora) produces a private SafeTensors file and a JSON report. The adapter requires the pinned base model and normalization. It contains only low-rank factors and has no optimizer state. The independent reload writes a second report and reuses the original adapter. Neither job renders a video. [Verify the reload](docs/cloud.md#action-expert-lora).

The [index](artifacts/manifest.jsonl) points to each recording's source. For the first five contact recordings, we checked that the published simulation, models, build files, tests and worker match the originals byte for byte. The private inventory retains each original run revision.

```powershell
$id = 'hook-a-797287543a80'
.\.venv\Scripts\python.exe -B -m cloud.artifacts list
.\.venv\Scripts\python.exe -B -m cloud.artifacts inspect $id
```

The outward and pilot recordings link to public source revisions. For each run we compared the entire source tree with the worker checkout. Only the recording index can differ. The private inventory keeps the original revisions.

The [handoff guard recordings](STATUS.md#handoff-guards) compare the left inner slide and swept clearance. Each private `summary.json` identifies the original stopping solve in `matched_step`. A null `matched` means that trial stopped earlier. In `trajectory.csv`, use `t_s` for pad loads, blade bend and clearance, and `end_s` for slide position and velocity. Check both margins in `measurements.last` to identify the side that stopped. [Reproduce the five grids](docs/cloud.md#handoff-guards).

The [impulse recordings](STATUS.md#handoff-impulse-and-floor-response) show the common window above each panel. In the private `summary.json`, each trial’s `impulse` contains all four pad integrals, floor impulse, signed vertical components, and before, current and after solves for the largest force jumps. The `full_` events extend through the terminal solve. The 100 µs overview and named events in `trajectory.csv` omit intervening solves. Use the native integrals for the [window comparison](docs/cloud.md#handoff-impulse).

The [contact replays](STATUS.md#handoff-contact-refinement) show first tool contact, depth, pad load and the guard on each grid. In the private `trajectory.csv`, join on `case` and `step` within a trial. Match different grids by solve start time `t_s` on the [common cadence](docs/cloud.md#handoff-contact-refinement). The first prediction stays in the private seed bundle. Each CPU replay checks its bytes against the earlier handoff.

The [two-target handoff](STATUS.md#two-target-arm-handoff) videos show the script, unmodified policy and handoff on the same clock. The cameras hold their final exposure when a trial stops. In `trajectory.csv`, pair `valid1-continued-handoff` with `valid1-continued-control` and `valid1-script` by `step`. Repeat for `one` and `valid2`. In `summary.json`, `replans` includes the reset prediction and `replan_count` counts only subsequent calls. `transition` holds the first four frame starts reached. The finer retry prefixes case names with `A-` or `B-` and includes only the three original overlap cases and their controls.

The three handoff recordings link to public copies of the tested revisions. We compared each copy with its worker checkout. The recording index is the only file allowed to differ. The private inventory retains the original build revisions and the combined recording name binds the original revision, timestamp and video digest.

Each [arm trajectory video](STATUS.md#arm-trajectories) compares the script on the left with a learned rollout on the right. The graphs show both fixed jaw midpoints relative to the script. In the private `trajectory.csv`, join `valid1-one` and `valid1-continued` to `valid1-script` by `step`. Repeat for `valid2`. The report lists the offsets at every replan and the final solve.

Each [paired validation](STATUS.md#paired-validation) and [approach training](STATUS.md#approach-training) video shows both placements, with the original policy on the left and the adapter on the right. The private `validation.csv` lists the four attempts in display order. Use the zero-based case number to find the corresponding states, targets, bounded references and next states in `trajectory.csv`. The report includes per-call timings and hashes for the observations, noise and predicted chunks.

For [outward clearance](STATUS.md#outward-clearance), the recording shows the original outward placement at the finest step. Match the zero-based case number in `trajectory.csv` to the ordered results in `summary.json`. The report separates minimum tip and shaft distances, maximum bending allowance and the time the margin reached its minimum.

For the [demonstration pilot](STATUS.md#demonstration-pilot), each recording and `trajectory.csv` show the first native attempt in the bundle. The private report lists every native outcome and 30 Hz replay, including failures. `validation.csv` gives the native checks. The [private index](docs/cloud.md#demonstration-pilot) ties eight recording names to the manifests and held-out placements. The earlier failed retry remains available separately.

For [guarded command replay](STATUS.md#guarded-command-replay), the video shows the nominal replay. The private `trajectory.csv` groups rows by case in `summary.json` order. Each row has the frame times, limit flags, joint state, source target, final bounded reference, next state, and both tip positions and arm servo inputs at the start. The advance comparison sends the next target while retaining the original source row. The slew flag describes the reference at the final physics step in the interval. The range flag covers the entire interval. `validation.csv` gives the contact checks and verdict per case.

For [scripted collection](STATUS.md#scripted-collection), the video and `trajectory.csv` cover the nominal script. The private report covers all six cases. `summary.json` records the dataset manifest digest, byte count and loader checks. The private volume holds `datasets/<private bundle ID>/manifest.json` and the [episode files](docs/data.md#scripted-episodes). The worker checks every copied file before writing the manifest. The public recording ID and private bundle ID differ.

For the [policy recordings](STATUS.md#policy-recordings), set `$id` to the filename without `.mp4`. In the private bundle, `summary.json` records the case order, model revisions when applicable, prompts and inference times. Each row of `trajectory.csv` gives the observed state, predicted target, bounded reference and next state for one action. A guard can shorten the final interval. Use `validation.csv` for case outcomes.

For [calibration](STATUS.md#calibration-recordings), the summary adds per-camera projections in `views` and sampled tip measurements in `impacts` for the contact sweeps. The column order is in `protocol.trace`. Use `first_dt_s` and `fine_steps` for refined intervals. When a recorded comparison succeeds, the private `preview.jpg` pairs measured and simulated poses. Public videos include only simulation.

The eight calibration links point to source revisions verified against the worker checkouts. Only the recording index can differ. The private inventory retains each original commit.

Each [first prediction recording](STATUS.md#first-prediction-recordings) covers both plates. The letter in the filename identifies the first plate. In the private summary, each result pairs the default and fixed predictions, including tensor digests and the 16 targets. [Compare two recordings](docs/cloud.md#first-prediction-across-workers) by plate, seed and clock. Identical movies can have different control predictions.

## Open a private report

Use a [signed-in Modal client](docs/cloud.md) with access to the original workspace and environment. On a fresh clone, obtain the volume name privately from the operator and put it on one line in `.private/volume.txt`. For recording entries, obtain `.private/recordings.jsonl` from the operator too. This private lookup matches the video digest, tag, byte count and creation time to a single inventory.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch verify $id
.\.venv\Scripts\python.exe -B -m cloud.launch fetch $id report.html
```

`verify` streams each file and checks its size and SHA-256 against the private inventory. `fetch` checks just the requested member and writes it to `.private/previews/<artifact_id>/`. The reader checks the original inventory first. In the local HTML copy it changes only the two video links to the public filename. Neither command starts a worker.

The sphere bundle contains `report.html`, `summary.json`, `trajectory.csv` and `ctest.log`. Inspection runs add `preview.jpg` and `validation.csv`. Press and slide runs add `preview.jpg`, `contact.csv`, `friction.csv` and `squeeze.csv` to the four common files. Their trajectory samples the recorded stroke every millisecond. The contact table also includes peaks measured between samples. The HTML player reads the published MP4 from GitHub. Use the download link if the browser cannot play the stream. The private reader caps a bundle at 16 MiB.

See `validation.csv` for all cases, including the controls. The [report](cloud/extraction_report.py) separates numerical validity from retention. The original lift traces sample every millisecond. For the loaded rise and blade series, `trajectory.csv` records every 50 µs step of the nominal lift. Plots and seating traces use 1 ms intervals. First loss and last load are measured from trial start. A value of −1 means the event never occurred.

The [blade sweeps](STATUS.md#blade-compliance) add wrist offsets, per-blade peaks and preload means, estimated root stress, corrected clearance and retention to `validation.csv`. The damped trials report the assumed modal damping ratio and extra refinement checks in `summary.json`.

The [depth sweeps](STATUS.md#shallow-insertion-limit) record the first offset case through the 700 ms endpoint. The CSV includes `damping_ratio`. The summary reports the largest refinement change, the number of changed retention decisions and the measured depth brackets when available.

The [capture report](cloud/capture_report.py) plots the filmed case from `trajectory.csv` at 50 µs intervals. The [receiver runs](STATUS.md#receiver-recordings) film `smooth` for `slipout` and `nominal` for the other capture sweeps. Version 3 records receiver parameters in `validation.csv`. For `slipout` and the three matched controls in `capture` and `handoff`, `release.csv` records each slide's velocity, pad overlap and normal force at every solver step from 850 to 940 ms. See the [original capture series](STATUS.md#handoff-recordings) for the earlier schema.

The [peel reports](cloud/peel_report.py) identify the [new recordings](STATUS.md#grip-recordings) and [original series](STATUS.md#peel-recordings). The worker saves the filmed case at 0.5 ms intervals in `trajectory.csv`. See `validation.csv` for the minimum gap, fraction clear, mean tool loads and slip during the hold. The C++ checks use every solver step. A filmed `clear` can coexist with a failed sweep when another case fails.

For `peeldrop`, the private `release.csv` contains 20,001 samples from the start of the coordinated rise at 850 ms through 1350 ms. Each row has the four normal forces, four pad depths, signed material drift at each grip, peak overlap across the scene, floor overlap and the lowest gap to the plate. The report plots the coarser trajectory. Use the native samples to time loss of contact.

The `peelseat` report labels the opening force on each descent. Compare `nominal` with `passive` on the same plate. All three diagnostic reports preserve overlap faults in the controls.

The new peel rows in `validation.csv` distinguish first pad loss, the first sample with all four unloaded, and the first floor contact after pad loss. Missing times are −1. Drift is the maximum downward motion relative to each wrist from 850 ms until the first loss or the end. Overlap before loss and before impact includes insertion. `floor_peak_m` starts with the first pad loss. `max_impedance` records the highest requested pad impedance.

The [transfer reports](STATUS.md#tray-transfer) show one continuous run from descent to the hold above the tray. The plots sample the recorded case every millisecond. The tables use the full simulation rate for every case. In `traygrip`, compare the first contact outside the pads with the time of maximum overlap. These events can involve different parts. The first two transfer reports predate the contact trace.

The [release report](cloud/deposit_report.py) plots 1 ms samples from the filmed run. Use `validation.csv` for events between samples. Compare `unloaded_ms` with `release_ms` to distinguish loss of force from separation. Check `reload_n`, `reload_ms` and `regrip` for returning load or contact. The [first two attempts](STATUS.md#release-recordings) used only the force threshold for release and lack the separate unloading and reload fields.

## Register a run

The worker writes measurements and a private inventory with exact paths, hashes and configuration. On a trusted native filesystem, `cloud.artifacts.resolve(root, artifact_id, filename)` verifies a bundle before use. The launcher reads the persisted files back through `read_remote` before updating the index. Leave incomplete runs private.

Use `python -m cloud.artifacts merge <reviewed-record.json>` to import a sanitized record separately. Check `git diff -- artifacts/manifest.jsonl` against the run's source revision and follow the [publication checks](CONTRIBUTING.md). No private paths, signed links, logs or credentials belong in Git.
