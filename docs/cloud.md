# Run on Modal

Use Git and Python 3.12 from the checkout root in PowerShell. The worker builds the C++ executable on Linux.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r cloud/requirements.txt
.\.venv\Scripts\python.exe -B -m unittest discover -s tests -v
```

Those tests use local fixtures. To launch a worker or fetch [private results](../ARTIFACTS.md), sign in through the Modal browser flow with `.\.venv\Scripts\modal.exe token new`. Keep its output private.

## Run an experiment

Start from a clean commit with [private limits](#private-limits) in place. Only `run` starts compute. Station maintainers need GitHub CLI and a fresh draft release on the project origin. The sphere test needs no release.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch estimate
$tag = 'station-example'  # choose an unused tag
gh release create $tag --draft --title 'Dual YAM inspection' --notes 'Approach and hold'
.\.venv\Scripts\python.exe -B -m cloud.launch run station --plate A --tool hook --video-draft $tag
```

Use `station` to approach and hold above the plate. Use `contact` for a [loaded stroke](../PLAN.md#press-and-slide) starting just above the rubber. Both use `phase` set to `station`. Choose plate `A` or `B` and tool `hook` or `probe`. The worker replays the recorded trial from reset and compares the traces.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run contact --plate B --tool probe --video-draft $tag
```

A contact run includes nine arm trials, twenty floor-friction measurements and ten squeeze tests. Check `sweep.passed` in `summary.json`. The `screen_passed` field covers only the recorded stroke. The worker retains failed measurements when the simulator and replay checks pass. For the sphere drop, set `phase` to `reference` and run `python -m cloud.launch run reference`.

The worker returns the MP4 to the launcher for a temporary upload. The filename contains the tool, plate and a short hash of the MP4 digest, source commit and creation time. This lets two runs with identical footage link to different reports. The index records the full MP4 digest. The launcher checks the draft and digest and keeps the measurement lookup in `.private/recordings.jsonl`. Back up that file with the private volume name. Inspect the recording and release notes before publishing the draft. GitHub links work for other readers once the release is public.

After each run, check usage as it settles.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch reconcile
```

The first launch records a private volume name in `.private/volume.txt`. Keep that file and the same Modal workspace and environment. A verified run updates [the public index](../artifacts/manifest.jsonl) locally. Review the diff before committing.

Review and commit the updated index before launching another run. Each contact or extraction experiment uses one worker, 8 GiB RAM, no GPU and no configured retries. Blade seating, the four shallow insertion sweeps and all eleven two-arm tests request eight CPU cores. Other runs request two. Allow 120 s for startup and 2 s for scale-down. Execution is limited to 600 s for handoff and peel tests and 300 s otherwise. Image builds, platform restarts and storage can add usage.

### Side contact and lift

Use a clean checkout and a fresh GitHub draft as above. Set the private phase to `extraction`. Run these commands separately. After each success, review and commit the new [recording entry](../ARTIFACTS.md) before launching another worker.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run flank --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run flank --plate B --tool hook --video-draft $tag
```

Both summaries must have `passed` and `replay_identical` set to true. The [lift check](../cloud/gate.py) reads the latest completed flank runs from the private ledger. It verifies the two inventories, compares their recording entries and checks the C++ sources, models, CMake, station assembly and worker against the current commit. Repeat both checks if those sources change.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run lift --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run lift --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run lift --plate A --tool probe --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run lift --plate B --tool probe --video-draft $tag
```

The [C++ trial](../src/simulation/extraction.cpp) records the 96-node stroke and replays it from reset. Look for six flank cases or nine lift cases in `validation.csv`. For the hook, compare `nominal` and `vertical`. For the probe, check `outward` at both mesh sizes. To reproduce the original plate strike, run the B probe command with `run replay` in place of `run lift`. Expect the two outward cases to fail. Check [the retention criteria](../PLAN.md#scripted-lift-and-retention) alongside the numerical result. A stroke can pass every numerical check and still lose the ring.

### Passive opposing finger

Run `seat` on both plates before `clasp`. The launcher checks the seating results separately from the fixed hook. The `shallow` control stops at the equator. Each command still requires a clean checkout and its own reviewed recording entry.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run seat --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run seat --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run clasp --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run clasp --plate B --tool hook --video-draft $tag
```

### Blade compliance and placement

Use the same `extraction` phase and a new draft. Run one command at a time. Review the new recording and commit its index entry before continuing. Both plates must pass `bend` on the same source before either lift sweep.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run bend --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run bend --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run tolerance --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run tolerance --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run margin --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run margin --plate B --tool hook --video-draft $tag
```

Expect 12 seating trials, 21 placement trials and 18 margin trials per plate in `validation.csv`. See the [case list](../cloud/trials.py) and [offset conventions](../PLAN.md#placement-errors). The worker writes the results of parallel cases in list order. The video shows the first row.

Check `passed` for numerical validity and `qualified` for the load, bend and retention tests. The `outcome` field describes only the recorded trial. Review `retained_ok` and `faults` on each offset. The [early runs](../STATUS.md#blade-compliance) have a different damping assumption and fewer cases. Use their linked revisions for reproduction.

### Shallow insertion limit

Start with a fresh draft and the two `bend` commands above. Once both pass, run each command separately and review and commit each recording entry.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run depth --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run depth --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run refine --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run refine --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run threshold --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run threshold --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run damping --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run damping --plate B --tool hook --video-draft $tag
```

Expect 45, 43, 16 and 30 rows per plate, respectively. Check the [test grid](../PLAN.md#shallow-insertion-limit) against `validation.csv`. The first row names the filmed trial. Review `brackets` in `summary.json` for each depth scan. Height errors in that field are positive upward. The CSV uses negative depth offsets for the same motion. The damping sweep lists the ratio in each row.

`passed` checks numerical validity and a maximum metric change below 10% for matching cases within a sweep. `classification_changes` counts pairs whose retention decisions disagree. `qualified` requires all cases to retain the ring and pass the load and bend checks. See the [results](../STATUS.md#shallow-insertion-limit) for the failed samples and across-sweep comparisons.

### Second-arm capture

Use a new draft and the `extraction` phase. Run both `bend` checks above on the same source first. Run each command separately. Verify the report and commit the recording entry before starting the next worker.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run slipout --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run slipout --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run capture --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run capture --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run handoff --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run handoff --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run timing --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run timing --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run finest --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run finest --plate B --tool hook --video-draft $tag
```

| Sweep | Cases per plate | What to check |
|---|---:|---|
| `slipout` | 11 | Pad response and picker opening speed at 12.5 µs. The filmed frictionless case must drop the ring. |
| `capture` | 10 | Six placements at 25 µs and matched controls at 12.5 µs. |
| `handoff` | 13 | Three placements on the base, dense and shifted meshes at 25 µs and controls at 6.25 µs. |
| `timing` | 12 | Three placements at 50, 25, 12.5 and 6.25 µs. |
| `finest` | 9 | Three placements at 25, 6.25 and 3.125 µs. |

Read `summary.json` for the filmed `outcome`, numerical checks (`passed`) and [transfer and refinement tests](../PLAN.md#second-arm-capture) (`qualified`). The [native review](../src/simulation/capture.cpp) reports `max_change` as a fraction. A null means a comparison was unavailable. The 50 µs comparison appears separately in `baseline_change` for `timing`.

Inspect `faults`, `rigid_pair`, `peak_surface`, `peak_ms` and `captured` in `validation.csv`. The seven alternative settings in `slipout` retain their fault flags and do not count toward qualification. Load and release times mark the start of the final uninterrupted state. A value of −1 means that state did not persist. Check both pads in [the release trace](../ARTIFACTS.md#open-a-private-report) for initial contact and loss of grip.

### Coordinated peeling

Use the `extraction` phase. Create a new recording draft, then run `bend` for A and B on the same source. Run each command separately. Check the results and commit each new recording entry before continuing.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run peeldrop --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run peeldrop --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run peelpad --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run peelpad --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run peelseat --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run peelseat --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run peel --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run peel --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run peelmesh --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run peelmesh --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run peeltime --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run peeltime --plate B --tool hook --video-draft $tag
```

The [script](../PLAN.md#coordinated-peeling) uses opposite sides of the groove. `peel` tests placements, stroke length and frictional impedance. `peelmesh` checks mesh density and alignment. `peeltime` checks timestep sensitivity. The filmed case uses 96 nodes and 25 µs. Each worker replays it after reset.

`peeldrop` films the original `unit` drop, repeats it at 12.5 and 6.25 µs and pairs each finer step with a faster groove floor. `peelpad` films the passive 16 kN/m case. It varies stiffness, time constant and solver ratio. `peelseat` finishes descent at 350 ms. Compare `passive` with `nominal` to isolate jaw opening on that path. All three are diagnostics. Expect invalid controls and `qualified=false`. Check the [release sequence](../STATUS.md#grip-loss-and-floor-impact) before reading any post-impact result.

The other three sweeps film `nominal` at the default impedance ratio of 1. Check `passed` for numerical validity, `qualified` for the sweep and `outcome` for the filmed stroke. For `peel`, `max_change` compares ratios 5, 10 and 20 against ratio 1 at nominal placement. For the two refinements, it compares like placements. See the [normalization](../PLAN.md#coordinated-peeling). A null means no comparison was requested or a required lift failed.

### Tray transfer

Use a fresh draft release and the `extraction` phase. Start with the two [blade checks](#blade-compliance-and-placement) on the same revision. Run one command at a time. Check and commit each manifest entry before launching again.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run traygrip --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run traygrip --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run tray --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run tray --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run traymesh --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run traymesh --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run traytime --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run traytime --plate B --tool hook --video-draft $tag
```

`traygrip` compares fixed pad responses. The `original` case repeats the earlier peel settings for the entire transfer. Invalid contacts in this diagnostic stay in the report. The sweep cannot qualify.

Use `tray` for the four placements, half-distance control and solver check. `traymesh` and `traytime` compare the three primary placements. Check `qualified` for the full sweep. The video and `outcome` cover only the nominal case at 96 nodes and 25 µs. A null `max_change` means no refinement was requested or a required arrival failed. See the [criteria](../PLAN.md#tray-transfer).

### Tray release

Use the `extraction` phase and a fresh draft release. Run `bend` on A and B first, as in [tray transfer](#tray-transfer). Check each report and commit its manifest row before the next command.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run depositmesh --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run depositmesh --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run deposittime --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run deposittime --plate B --tool hook --video-draft $tag
```

Check `qualified` in each summary. For `depositmesh`, expect ten deposits, one `held` and one `blocked`. A clear groove alone cannot pass. For `deposittime`, require eleven deposits. Both sweeps must have `max_change` below 0.1. They share three reference cases per plate. Run `deposit` alone for the shorter comparison with four placements and two controls. See the [criteria](../PLAN.md#tray-release) and [recordings](../STATUS.md#release-recordings).

### Pretrained policy

Use the `policy` phase. Configure the [private limits](#private-limits) first. Use a fresh GitHub draft and review and commit each manifest entry before the next command. In this sequence, the three `pi05` jobs each use one A100 80 GB. Both block runs use stock fingers on the bench. The A label is for indexing.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run interface --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run interface --plate B --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run stockcheck --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run pi05block --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run pi05ring --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run pi05ring --plate B --tool hook --video-draft $tag
```

Require both interface checks to pass before interpreting model behavior. Use `stockcheck` to test whether each task can be solved with 30 Hz joint targets. Inspect the [recorded comparison](data.md#yam-recordings) and the simple tasks first. The [loader](../cloud/pi05.py) pins the OpenPI source, tokenizer and checkpoint inventory. The worker verifies the cached weights on each load and keeps them private. It needs no Hugging Face credential. Check the [model card](https://huggingface.co/robocurve/pi0.5-yam) and applicable terms before use.

`passed` means every task succeeded. A valid measurement can report a failed task. Check each `outcome` in `validation.csv` and the action trace in `trajectory.csv`. The extraction movie freezes the final state for a second per case. These extra video frames are excluded from timing and scores.

To examine the early stops, pass the public name of each new `pi05ring` recording without its extension. The launcher verifies the summary and trajectory in the same workspace and passes only the selected rows to a CPU worker. The replay needs at least one frame at seed 0 and 19 frames at seed 1 in the four-action cases.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run guardcheck --plate A --tool hook --video-draft $tag --replay-from $idA
.\.venv\Scripts\python.exe -B -m cloud.launch run guardcheck --plate B --tool hook --video-draft $tag --replay-from $idB
```

Read `guard_pair` in the summary. A horizon here means the selected prefix ended. The diagnostic always reports `passed=false` since a prefix cannot qualify as a deposit.

### Contact and camera checks

Use the `policy` phase and a new draft release. Run each command separately from a clean checkout. Review and commit the resulting index entry before continuing. Use your own [pretrained](#pretrained-policy) recording names for `$idA` and `$idB` unless you have the [original private inventory](../ARTIFACTS.md#open-a-private-report). Each replay uses the saved targets. The MP4 alone cannot supply them.

```powershell
$tag = 'station-check-example'
gh release create $tag --draft --title 'YAM calibration' --notes 'First command and framing checks'
$idA = 'hook-a-3d7f78f5de2b'
$idB = 'hook-b-1a4bfc431ae4'
.\.venv\Scripts\python.exe -B -m cloud.launch run impact --plate A --tool hook --video-draft $tag --replay-from $idA
.\.venv\Scripts\python.exe -B -m cloud.launch run impact --plate B --tool hook --video-draft $tag --replay-from $idB
.\.venv\Scripts\python.exe -B -m cloud.launch run yamcheck --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run focus --plate A --tool hook --video-draft $tag --replay-from $idA
.\.venv\Scripts\python.exe -B -m cloud.launch run focus --plate B --tool hook --video-draft $tag --replay-from $idB
```

`impact` and `focus` run on CPU. Both report `passed=false` for diagnostic prefixes. Check the stop decisions on both node counts and alignments, the projected margin and the minimum sampled housing gap. `yamcheck` uses one A100 80 GB for the moving observations and stock tasks. Check `protocol.moving` in the private summary and review the paired stills.

Once the [first command checks](../PLAN.md#first-command-refinement) agree, rerun both feedback windows on the original optics.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run pi05refined --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run pi05refined --plate B --tool hook --video-draft $tag
```

Each refined job requests one A100 80 GB and eight CPU cores for up to 40 minutes. Include startup and transfer overhead in the reservation. Compare `elapsed_s` directly. Multiplying `steps` by `dt_s` ignores the smaller first steps. A also checks for right-hand motion in the recorded session when time permits. Read `protocol.right_motion.status` before using that comparison. See the [results](../STATUS.md#first-contact-and-camera-calibration).

Compare the first target on each plate with its source trace. If it differs, repeat the mesh sweep with the **new** recording. For [B](../STATUS.md#refined-model-runs), the refined recording in the original inventory was `hook-b-c6345179f767`.

```powershell
$refinedB = 'hook-b-c6345179f767'
.\.venv\Scripts\python.exe -B -m cloud.launch run impact --plate B --tool hook --video-draft $tag --replay-from $refinedB
```

Only `impact` accepts refined sources. Check the initial state and target in each case. For an early stop on B, compare the complete first transition with the aligned 96-node case at 0.390625 µs. A full interval in the standalone sweep rounds to its own timestep grid.

### First prediction across workers

Run `pi05repeat` twice in the `policy` phase, once per fresh worker. Each job covers both plates. The plate argument chooses which appears first in the video. The two runs reverse that order. Each needs an A100 80 GB, eight CPU cores and a reservation covering the 940 s limit, startup and transfer overhead.

Use an unused draft tag and a clean checkout. Review and commit each recording entry before starting another job.

```powershell
$tag = 'station-first-example'
gh release create $tag --draft --title 'First YAM command' --notes 'Both simulation clocks on A and B'
.\.venv\Scripts\python.exe -B -m cloud.launch run pi05repeat --plate A --tool hook --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run pi05repeat --plate B --tool hook --video-draft $tag
```

Set `$first` and `$second` to your recording names without the extension. The example uses the [confirmation pair](../STATUS.md#first-prediction-recordings) and needs the [private inventory](../ARTIFACTS.md#open-a-private-report).

```powershell
$first = 'hook-a-0492e38f662f'
$second = 'hook-b-4e9df4982dd5'
.\.venv\Scripts\python.exe -B -m cloud.compare $first $second
```

The [comparison](../cloud/compare.py) reads two verified summaries without starting a worker. Exit 0 means the fixed configuration repeated exactly and both controls used matching inputs. Exit 1 means a mismatch. Exit 2 means a missing or invalid comparison. Inspect `default_passed` independently. Use `across_workers` for the first differing stage, `across_timesteps` to check each simulation clock and `across_compilers` to measure the change in predictions when autotuning is disabled.

Both settings matched for the confirmation pair. To see the default settings diverge, compare workers 1 and 2 from the original inventory.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.compare hook-a-2c6bdc2a958e hook-b-cbc7acd7dd78
```

The video shows only the first command with autotuning disabled. The second model process consumes the same in-memory inputs. The per-run `passed` field is always false because the prefix cannot qualify as a deposit. See the [protocol](../PLAN.md#first-prediction-repeatability).

For a full `pi05ring` or `pi05refined` evaluation, append `--fixed-kernels` to the corresponding command above to use the same compiler setting. Omit it to reproduce the original configuration. The flag takes effect before JAX starts. Record the setting in every comparison and use the same one for both policies. The one-command check does not reserve a full evaluation or test later replanning.

### Scripted collection

Set the private phase to `collection` and prepare a fresh release draft. Run each plate separately. Review and commit the recording entry between launches.

```sh
python -m cloud.launch run collect --plate A --tool hook --fixed-kernels --video-draft station-example
python -m cloud.launch run collect --plate B --tool hook --fixed-kernels --video-draft station-example
```

Each CPU worker builds the native programs, runs CTest, records six episodes and repeats the nominal one. It compares the two nominal captures byte for byte, runs the [deposit checks](../src/physics/deposit.h) and replays each target sequence with the [policy controller](../src/simulation/policy.cpp). The collection worker allows one container, eight cores, 16 GiB and 25 minutes with no retries. It blocks outbound network access after the image build. It sets the same fixed XLA flag as the policy checks and uses deterministic CPU operations for the loader. No model runs.

Read the [episode layout](data.md#scripted-episodes) before interpreting a result. `qualified` covers the high-rate script and its two failure controls. `replay_identical` covers the repeated native capture. Only `executable` counts successful 30 Hz deposits outside the controls. See [results](../STATUS.md#scripted-collection).

### Guarded command replay

Use the `collection` phase, the private [original episodes](../STATUS.md#scripted-collection) and a new release draft. Review and commit each new entry before running the other plate.

```sh
python -m cloud.launch run control --plate A --tool hook --fixed-kernels --replay-from hook-a-c2b1cf789949 --video-draft station-example
python -m cloud.launch run control --plate B --tool hook --fixed-kernels --replay-from hook-b-7df1f699c01c --video-draft station-example
```

The launcher checks the source report against its private inventory. The CPU worker checks the report, dataset manifest, scene files, native transitions, calibration, evaluator traces and exact command bytes. It reuses the original six tapes. No new training rows or model calls are needed. The worker films only the nominal replay.

Compare the four placements and two negative controls. Repeat nominal without rendering and require the same state, drive and score traces. Reproduce the original nominal stop before interpreting the comparison runs. Each 30 Hz boundary supplies an absolute target, with three more available for smoothing. Repeat the last target when the preview extends past the recording. Use `passed` to check the four deposits and both controls. The original pretrained benchmark keeps its hold controller.

See [results](../STATUS.md#guarded-command-replay) and [the private trace format](../ARTIFACTS.md).

### Outward clearance

Use the original private [collection bundles](#scripted-collection) or replace the recording names with your own equivalents. Keep the phase set to `collection`. Review and commit each new recording entry before the next launch.

```sh
python -m cloud.launch run outward --plate A --tool hook --fixed-kernels --replay-from hook-a-c2b1cf789949 --video-draft station-example
python -m cloud.launch run outward --plate B --tool hook --fixed-kernels --replay-from hook-b-7df1f699c01c --video-draft station-example
```

The C++ sampler must reproduce the recorded edge commands exactly before generating the four new tapes. Each plate gets five starts at three timesteps plus one unfilmed repeat. Compare the [last two steps](../STATUS.md#outward-clearance) at matched command times. Each worker has a 60-minute limit.

### Demonstration pilot

After both plates pass clearance, use a fresh draft and a clean checkout. Run each line separately, inspect the report and commit the recording entry before continuing. Use the active project environment for all commands.

```sh
python -m cloud.launch run pilot --plate A --tool hook --fixed-kernels --video-draft station-example
python -m cloud.launch run pilot --plate B --tool hook --fixed-kernels --video-draft station-example
python -m cloud.launch run holdout --plate A --tool hook --fixed-kernels --video-draft station-example
python -m cloud.launch run holdout --plate B --tool hook --fixed-kernels --video-draft station-example
python -m cloud.launch run recovery --plate A --tool hook --fixed-kernels --video-draft station-example
python -m cloud.launch run recovery --plate B --tool hook --fixed-kernels --video-draft station-example
python -m cloud.launch run stress --plate A --tool hook --fixed-kernels --video-draft station-example
python -m cloud.launch run stress --plate B --tool hook --fixed-kernels --video-draft station-example
```

Each CPU worker has 35 minutes. It builds the station, runs the native tests, repeats the first capture without filming and checks each 30 Hz replay. The recovery image build fetches two pinned files for the [teleoperation check](data.md#demonstration-pilot). Use `recovery_pair.qualified` to verify the common prefix, held control and delayed release. Inspect all stress outcomes, including rejected cases.

Freeze the eight reviewed sources in the order above. The example uses the public recording names for the [reported runs](../STATUS.md#demonstration-pilot). The matching private inventory and volume are required. Replace the names when reproducing.

```sh
python -m cloud.corpus hook-a-e9741182e6ab hook-b-545d5321b6c2 hook-a-6b07d1bf8fc4 hook-b-99bc037a917a hook-a-31e9bc331ac4 hook-b-5c149acdb9fd hook-a-7d3b2bee16bc hook-b-57fc23440854
python -m cloud.launch run readback --fixed-kernels
```

The first command checks the manifests and writes `.private/pilot-index.json`. A conflicting index stops the command. The second verifies the index again, then reopens the data on a CPU worker and checks every complete window against native states and targets. Expect 1,512 training windows and 504 each for validation and test. Readback runs without a model, optimizer or recording.

### Action expert LoRA

Start from the [frozen pilot and completed readback](#demonstration-pilot). Keep the original private ledger. The worker needs the cached YAM weights, normalization and tokenizer from [pretrained inference](#pretrained-policy). Use the `adaptation` phase. Each `run` command requires a separate GPU reservation.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch estimate
.\.venv\Scripts\python.exe -B -m cloud.launch run lora --fixed-kernels
.\.venv\Scripts\python.exe -B -m cloud.launch run lora --fixed-kernels --reload
```

The first job takes one optimizer step. The second starts a fresh process with the original checkpoint, loads the saved adapter from the mounted volume and repeats inference. It takes no optimizer step. The launcher rejects another training run for the same verified split once the first succeeds.

The worker uses one A100 80 GB, eight CPU cores and 64 GiB of host memory. Each job has a 35-minute execution limit and no automatic retries. The image build fetches pinned dependencies. Worker network access is disabled. Only the private volume receives adapter weights. The launcher compares the persisted summary with the worker response before recording success.

[Inputs and optimizer](data.md#ten-demonstrations) · [Results](../STATUS.md#action-expert-lora)

### Paired validation

Start with the [independently reloaded adapter](#action-expert-lora), its private ledger and the original pilot index. Use the `validation` phase. Each command reserves one A100 80 GB with eight CPU cores and 64 GiB of host memory for up to 40 minutes. The worker has no network access or automatic retries. Set `$tag` to the name of a fresh GitHub draft and review and commit each recording entry before the next launch.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run paired --plate A --tool hook --fixed-kernels --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run paired --plate B --tool hook --fixed-kernels --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run paired --plate A --tool hook --fixed-kernels --video-draft $tag --primed
.\.venv\Scripts\python.exe -B -m cloud.launch run paired --plate B --tool hook --fixed-kernels --video-draft $tag --primed
```

The first two jobs use the [pretrained baseline controller](../src/robotics/policy.h). The last two use the [demonstration tracker](../STATUS.md#guarded-command-replay). Both models predict 16 joint targets from the current three images, 14 measured channels and task prompt. The simulator advances four 30 Hz intervals before asking again, unless a guard stops it. The tracker can look ahead three targets within that prediction. When the model replans, the new targets replace the old preview. No future observations or recorded commands enter inference.

Check the initial observation and noise hashes in the private reports. For each model and placement, compare the first predicted chunk across controllers. Check each final guard, occupied probe count and replay before counting a deposit. Each video holds a stopped trial at its terminal frame. [Paired results](../STATUS.md#paired-validation)

### Approach training

Start from the [verified one-step adapter](#action-expert-lora). Select phase `approach` in the [private limits](#private-limits). Each command reserves one A100 80 GB with eight CPU cores and 64 GiB of host memory for up to 40 minutes. Each job uses the existing private volume, fixed kernels and no external network. The first two commands produce no videos.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run approach --fixed-kernels
.\.venv\Scripts\python.exe -B -m cloud.launch run approach --fixed-kernels --reload
```

The first command checks the earlier predictions, trains on the [approach windows](data.md#approach-windows), saves a separate adapter and reloads it. The second loads that adapter on a fresh worker and checks all 6,720 decoded values without training. The launcher rejects another completed training run for the same experiment.

For an approved [paired comparison](#paired-validation), set `allow_comparison` to `true` and use a fresh GitHub draft. Review and commit the first video entry before launching the second plate.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run approachcheck --plate A --tool hook --fixed-kernels --primed --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run approachcheck --plate B --tool hook --fixed-kernels --primed --video-draft $tag
```

Both commands require a verified independent reload. They use the same four validation starts and demonstration tracker as the earlier comparison. Keep every early stop in the denominator. [Results and videos](../STATUS.md#approach-training)

### Clip slide isolation

Use phase `slides` with both [adapters](#approach-training), their independent reload checks and the original primed validation recordings. The launcher checks the private inventories and histories before reserving one A100 80 GB per plate. Each worker has eight CPU cores, 64 GiB of host memory, no external network and a 40 minute limit. Use a fresh [GitHub draft](#run-an-experiment). Check and commit the A entry before running B.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run slides --plate A --tool hook --fixed-kernels --primed --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run slides --plate B --tool hook --fixed-kernels --primed --video-draft $tag
```

The worker replays the two live adapters from both validation starts. Each inference call and the full C++ state history must match the previous recording. The [native runner](../src/simulation/slides.h) takes the first two predictions for a start, one from each adapter. It selects all twelve arm targets together and each clip independently across all 16 knots, including the preview. A code such as `101` selects the continued arm and right clip commands with the one-step left clip. The `000` and `111` controls must reproduce the corresponding live histories through the first four commands or an earlier stop.

The private trajectory records reset, first solve, frame boundaries, terminal state and samples every 200 µs through the first four commands, then every millisecond for longer live runs. Positions and velocities follow each sampled solve. The applied opening, motor forces and pad loads belong to that solve. Reset has zero force samples. Extrema and guard checks run at every physics step. Each trace must replay exactly from reset. [Results and video](../STATUS.md#clip-slide-isolation)

### Arm trajectories

Use phase `paths` with the [verified adapters](#approach-training), their original primed validation histories and the private [demonstration pilot](#demonstration-pilot). Each plate uses one offline A100 80 GB worker with eight CPU cores and 64 GiB of host memory for up to 40 minutes. Create a [GitHub draft](#run-an-experiment) and commit the verified A recording before starting B.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run paths --plate A --tool hook --fixed-kernels --primed --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run paths --plate B --tool hook --fixed-kernels --primed --video-draft $tag
```

For each validation start the [reference loader](../cloud/path_reference.py) checks all 141 commands and the original deposit outcome. It feeds the recorded targets to a separate C++ run with the same preview as the learned policy. The script runs through the whole command containing the later learned stop. Its state history must match that prefix of the verified 4.7 s replay. Both adapters run live from the original observations and noise draws. Their inference calls and state histories must match the previous validation.

The [C++ sampler](../src/simulation/paths.h) records the fixed tool site, orientation, moving tip and heel, pad loads and swept clearance on both arms. It samples at most 200 µs apart through the first four commands and 1 ms apart thereafter. It also records frame boundaries and both exact stop solves on the script. The private `trajectory.csv` counts completed solves from one. Its pose time starts at zero and precedes the guard time by one physics step. The comparison joins on solve count and rejects time mismatches. Cameras hold the latest shared 30 Hz frame. [Measurements and videos](../STATUS.md#arm-trajectories)

For the initial comparison, use the 51 solves at steps 1, 513, 1025, …, 25601 of each trajectory. For each side subtract the corresponding script's `x_m`, `y_m` and `z_m` site coordinates at each step. Sum the three squared differences, average over the 51 samples and take the square root. Multiply by 10⁶ for µm. For the pooled result, average over all 204 samples before taking the square root. The joint comparison uses the first six angles per arm in the first target and excludes both clip openings.

### Arm target preview

Use phase `preview` with the same verified scripts, adapters and validation starts as [arm trajectories](#arm-trajectories). Each plate uses a single offline A100 80 GB, eight CPU cores and 64 GiB of host memory for up to 40 minutes. Use a new [GitHub draft](#run-an-experiment). Verify and commit the A recording before starting B.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run preview --plate A --tool hook --fixed-kernels --primed --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run preview --plate B --tool hook --fixed-kernels --primed --video-draft $tag
```

At reset the [tracker](../src/robotics/policy.h) uses a cubic through targets 0 and 1. It repeats target 0 for the previous point, giving zero starting slope. Target 2 can change the end slope. A reversal or hold sets that slope to zero. The [runner](../src/simulation/policy.cpp) stops after this interval or at an earlier guard. This keeps the preview targets from becoming new commands.

The worker recovers the first prediction on the original observations and checks the noise draw, full prediction and first state history against the prior run. [C++](../src/simulation/preview.h) selects the source of each of the three arm targets independently. Each selection applies to all twelve arm angles. Both clip channels and every later target stay with the model. The worker verifies the source of every float. The separate reference uses all scripted commands and must match the first interval of a verified deposit.

For each plate, the [comparison](../cloud/preview.py) uses the shared 200 µs grid through 10 ms or the last regular solve before the earliest stop, whichever comes first. Match each fixed midpoint to the script on the same solve. Take the square root of the mean squared 3D separation. Each script also records every exact stop solve, including those between samples. [Results and videos](../STATUS.md#arm-target-preview)

### Two-target arm handoff

Use phase `armhandoff` and a new [draft release](#run-an-experiment). Use the same two adapters and four validation placements as the [preview swaps](#arm-target-preview). Each plate uses one offline A100 80 GB worker with eight CPU cores and 64 GiB of host memory for up to 40 minutes. Verify and commit the A recording before launching B.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run armhandoff --plate A --tool hook --fixed-kernels --primed --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run armhandoff --plate B --tool hook --fixed-kernels --primed --video-draft $tag
```

[The C++ runner](../src/simulation/policy.cpp) requests a 16-target chunk at reset. In the handoff only, [replace the twelve arm angles](../src/simulation/preview.h) at indices 0 and 1 with the matched script. Leave the two grippers and the rest of the prediction unchanged. The tracker can use target 2 for the slope in the first interval. It interpolates toward that target from 33.33 ms and starts from it at 66.67 ms if still running.

The first prediction supplies four commands. At frames 4, 8 and 12 each surviving trial requests a new prediction on its own current images and joints. All subsequent targets come from the model. Count only calls after reset as replans. Stop at the first guard or after 16 commands (533.33 ms). The native replay uses the same applied predictions from reset.

The [comparison](../cloud/handoff.py) checks the unmodified control against the prior validation calls and state history through the cutoff. It verifies identical initial predictions, matched noise for shared calls and every applied chunk. On the original grid the fully scripted control must reproduce the first 16 commands and states of its verified deposit. For each placement, compare poses at the same native solve, including any terminal guard between samples. [Results and recordings](../STATUS.md#two-target-arm-handoff)

#### Retry invalid overlaps

Use `--plate AB` only with both verified handoff recordings in A,B order. The launcher checks the original controller, model inputs, outcomes and solve times. It selects up to four handoffs stopped by the 5 µm overlap limit. Each gets the same unmodified policy control and a scripted reference on the finer grid. A retry is a sensitivity check. Keep it separate from the original counts.

```powershell
$ids = 'hook-a-6be77e412da8,hook-b-ec04c026202a'
.\.venv\Scripts\python.exe -B -m cloud.launch run armhandoff --plate AB --tool hook --fixed-kernels --primed --replay-from $ids --video-draft $tag
```

Keep the first 85,328 solves at 0.390625 µs. After frame zero change the step from 6.25 to 1.5625 µs. Preserve every command boundary, camera time, initial prediction and guard threshold. The retry checks the same first applied chunks and all scripted commands. Later states and policy predictions can differ. A complete retry takes 405,328 solves.

### Handoff contact refinement

[Issue #46](https://github.com/xeroxandrew/o-ring/issues/46) concerns the three overlap stops before the first replan. Use phase `handoffcontact` and a [draft release](#run-an-experiment). The launcher requires the two original recordings and the [finer retry](#retry-invalid-overlaps). The worker reads the same three held-out starts and the two existing adapters. It does no training.

[Results and recordings](../STATUS.md#handoff-contact-refinement). To repeat just the CPU sweeps, use the verified seed recording `hook-ab-b4cc95342606` and skip the A100 command. Each sweep checks the recording against the original handoffs.

```powershell
$ids = 'hook-a-6be77e412da8,hook-b-ec04c026202a'
.\.venv\Scripts\python.exe -B -m cloud.launch run handoffseed --plate AB --tool hook --fixed-kernels --primed --replay-from $ids --video-draft $tag
```

The A100 worker gets 8 cores and 64 GiB for up to 40 minutes. Verify the reset image, joints, noise, prediction and applied command hashes. The [native selector](../src/simulation/preview.h) substitutes only the first two arm targets. Both grippers use the model throughout. Reproduce the recorded states on the original two grids through the first guard or frame 4 at 133.33125 ms. The runner stops before asking for another prediction.

Use the verified `hook-ab-…` recording from that run as `$seed`. Each subsequent run gets 8 CPU cores and 16 GiB for up to an hour. Verify and commit each recording before starting the next. Set `$grid` to one row at a time.

```powershell
$grid = 'time'
.\.venv\Scripts\python.exe -B -m cloud.launch run handoffcontact --plate AB --tool hook --fixed-kernels --primed --replay-from $seed --grid $grid --video-draft $tag
```

| Run | Ring nodes | Offset in edges | Steps after frame 0 (µs) |
|---|---|---:|---|
| Seed | 96 | 0 | 6.25, 1.5625 |
| `time` | 96 | 0 | 3.125, 0.78125, 0.390625 |
| `middle` | 144 | 0 | 1.5625, 0.78125, 0.390625 |
| `dense` | 192 | 0 | 1.5625, 0.78125, 0.390625 |
| `phase` | 96, 144, 192 | 0.5 | 0.390625 |

Every replay starts with 85,328 solves at 0.390625 µs. Keep the original 30 Hz clock, reset pose, 16 targets and guard thresholds. Run the C++ replay twice. [Contact events](../src/simulation/contact_grid.h) use the start of the solve that produced the force. The stop time includes the last solve. First contact means an active constraint, which may carry zero force. Depth covers all active pairs. Tool and floor loads sum the normal forces on the ring. Peak pad load takes the largest of the four individual pads.

[Compare](../cloud/handoff_contact.py) the common 25 µs samples from the earliest tool contact to the first stop. Sampling restarts at each camera tick. Keep event solves between samples for the onset, peak and guard measurements. Do not extend a stopped trace or infer convergence from two depths clipped by the same 5 µm limit.

### Handoff impulse

Use phase `handoffimpulse`, the [verified prediction recording](#handoff-contact-refinement) and a new [draft release](#run-an-experiment). Each job uses 8 CPU cores and 16 GiB for up to one hour. No inference runs here. The worker verifies the three applied predictions from the fixed-kernel run, including both grippers, and runs each C++ trial twice. The cutoff is the first guard or the first replan.

```powershell
$seed = 'hook-ab-b4cc95342606'
$grid = 'verify'
.\.venv\Scripts\python.exe -B -m cloud.launch run handoffimpulse --plate AB --tool hook --fixed-kernels --primed --replay-from $seed --grid $grid --video-draft $tag
```

Select one row per launch. Verify and commit the recording before moving to the next. The [results](../STATUS.md#handoff-impulse-and-floor-response) link each worker revision.

| Grid | Floor response | Replays |
|---|---|---|
| `baseline` | Original 300 µs | 12 dense runs plus A1 on the aligned fine mesh at 75, 26 and 13 µs |
| `floor` | Constant 26 µs from the [peel check](../src/simulation/capture.cpp) | 12 dense runs |
| `verify` | Depth-dependent impedance | 12 dense runs plus both alignments at 96 and 144 nodes at the finer step |

The dense runs cross 192 nodes, aligned or shifted by half an edge, with 0.78125 and 0.390625 µs steps after frame zero. All runs start with 85,328 solves at 0.390625 µs. Only the groove floor takes priority over the ring in the corrected cases. The walls, tools, ring, friction and 5 µm overlap guard stay fixed.

The [floor model](../src/simulation/floor_response.h) varies impedance from 0.95 to 0.9995 across 2 µm, with midpoint 0.5 and power 4. Following [MuJoCo’s positive solref equations](https://mujoco.readthedocs.io/en/stable/modeling.html#reference-acceleration), keep the product of the upper impedance and time constant equal to 0.95 × 300 µs. That preserves the zero-depth coefficients at damping ratio 1. These parameters describe the numerical contact model. They are independent of the start, plate and predicted motion.

The [integrator](../src/simulation/impulse.h) sums each active row once. A solve contributes force times its actual step. Use the same half-open windows on every grid, 80–81.2 ms for A1, 42–133.325 ms for A2 and 44–47.575 ms for B1. Exclude partial windows. Use the preceding millisecond to check floor support. The reset integral ends at the same cutoff. Positive vertical impulse points up on the ring and includes friction.

For each pad, sum duplicate constraints per material edge before applying the 0.1 µN threshold for loaded membership. This threshold only affects switch labels. Edge i joins vertices i and (i + 1) modulo the mesh size. A vertex-only contact uses −(i + 1). Compare the ordered sets before and after the largest jumps, including jumps without a switch. The report distinguishes window peaks from full-replay peaks.

### Handoff guards

Use phase `handoffguards` with a new [draft release](#run-an-experiment). Run each grid separately on 8 CPU cores with 16 GiB and a one-hour timeout. Verify each recording before committing its index entry. The worker needs the private [prediction recording](#handoff-contact-refinement) and [progressive floor references](#handoff-impulse). Only the control comparisons need the held-out scripts.

```powershell
$seed = 'hook-ab-b4cc95342606'
$grid = 'isolate'
.\.venv\Scripts\python.exe -B -m cloud.launch run handoffguards --plate AB --tool hook --fixed-kernels --primed --replay-from $seed --grid $grid --video-draft $tag
```

| Grid | Trials | Comparison |
|---|---:|---|
| `isolate` | 12 | Original handoff, successful script, scripted arms only, scripted clips only |
| `correct` | 15 | Scale left arm displacement from the second target by 1/2, 1/4, 1/8 or 1/16, then try the scripted left arm |
| `check` | 6 | Limit each arm’s steps or continue its initial direction with bounded corrections |
| `refine` | 12 | Continue the initial direction on 192 nodes, two alignments and two timesteps |
| `mesh` | 12 | Repeat on 96 and 144 nodes, both alignments at the finer step |

The first three grids use 192 aligned nodes at 0.390625 µs. The first 85,328 solves always use that step. Where specified, the coarser step of 0.78125 µs starts at frame one. Use the same 5 µm overlap limit throughout. Each C++ replay repeats from reset with a byte comparison of the traces. No new inference or training runs here.

The [native limiter](../src/simulation/handoff_guards.h) works on each arm’s six angles independently. Let **d** be the second scripted target minus the first, in radians. From target index 2 onward, project the prediction onto a ball around the last accepted target (step limit, radius ‖d‖) or around that target plus **d** (tangent, radius ‖d‖/2). A stationary arm holds. Keep both clip channels unchanged. Apply the rule before spline interpolation so preview targets obey it too. Holding two targets fixed still lets the third affect the first interval’s tangent.

Use the [recorded builds](../STATUS.md#handoff-guards) to reproduce the original comparisons. The refinement build accepts only the verified handoff recording for either limiter. Its first two arm targets already come from the script. C++ rejects a second tape. The earlier comparison supplied both tapes and checked that changing the script tail had no effect.

### Live bounded replans

Use phase `bounded` and a new [draft release](#run-an-experiment). Each plate runs on one A100 80 GB with eight CPU cores, 64 GiB of memory and a one-hour timeout. Keep the private validation scripts, both adapters, the prediction recording and the [96-node mesh references](#handoff-guards) available. Run one plate at a time. Review its recording and commit the index entry before the next launch.

```powershell
$plate = 'B'  # repeat with A
.\.venv\Scripts\python.exe -B -m cloud.launch run bounded --plate $plate --tool hook --fixed-kernels --primed --video-draft $tag
```

Use the 49-update adapter on A1 and A2 and the one-update adapter on B1. For each placement, compare the script, the original handoff and the [bounded handoff](../src/simulation/preview.h). All three use 96 aligned nodes, the progressive floor and 0.390625 µs steps. Stop at the first guard or after 16 commands. The simulation waits for inference.

Both handoffs start with the same two scripted arm targets. At frames 0, 4, 8 and 12, π0.5 sees the current three camera views and joint state. It returns 16 targets. The original handoff replaces its preview at each replan. The bounded handoff keeps arm targets 4 and 5 from the last applied prediction as targets 0 and 1 of the next. Those two targets set the endpoint and outgoing direction of the preceding segment. Apply the [tangent limit](#handoff-guards) to indices 2 through 15 using the **initial** stride throughout. Both clip channels always come from the new prediction.

Check the first four commands or earlier stop against the recorded control, compare noise draws on shared requests and replay the applied targets from reset in a second C++ simulation. The two simulations run concurrently and must produce identical results. A single launch deadline covers any replacement workers. Tool offsets use the last sampled solve shared with the script. Terminal clearance uses the final solve of each run, even between camera exposures. Keep both command streams and the measurements private.

### Replan clearance

Use phase `replan` for both experiments and the same private inputs as [live bounded replans](#live-bounded-replans). Keep those two bounded reports available. The [input checks](../cloud/replan.py) pin the original replies, adapter pair, initial observations, noise and placements. Only the maintainers with the corresponding private records can reproduce these runs.

Use a new draft tag. Set `$experiment`, `$plate` and `$grid` from one row at a time. For rows with two plates, run each separately. Review the video and commit the recording index after every run.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run $experiment --plate $plate --grid $grid --tool hook --fixed-kernels --primed --video-draft $tag
```

| Experiment | Plate | Grid | Inputs and comparison |
|---|---|---|---|
| `replan` | A, B | `isolate1` | First start, four combinations of stride limit and carry |
| `replan` | A | `isolate2` | Same four controls on the second start |
| `replan` | A, B | `compare` | Axis against bounded lateral drift on three saved replies |
| `steer` | B | `axis` | Live axial control and matched script |
| `replan` | B | `clip` | Four right clip controls on the saved live axis replies |
| `replan` | B, A | `fit` | Depth alone against depth with grip, 16 commands on B and 12 on A |
| `steer` | A, B | `seat` | Live seating and matched script |
| `replan` | A, B | `refine` | Live seating commands on 144 nodes and first reply repeated on 96 |

Each job uses eight CPU cores with a one-hour deadline shared across restarts. `replan` uses 16 GiB of memory and archived replies. `steer` uses 64 GiB and one A100 80 GB. The two B controls after `axis` use its pinned report. Both `refine` jobs use the corresponding pinned `seat` report. See the [recordings and revisions](../STATUS.md#replan-recordings) for the exact inputs. A new launch does not replace a pin.

The [C++ controller](../src/simulation/preview.h) executes four targets per 16-target reply. For isolation it matches the opening window and then carries arm slots 4 and 5 into slots 0 and 1 or starts again from the new prediction. With the limiter alone, slot 3 of the previous chunk anchors the next step. The baseline must reproduce the saved commands, states, terminal measurements and stop step. Three saved replies support at most 12 commands.

For each arm, let `d = q1 - q0` from the scripted pair. The axis control limits projected advances to 0.90–1.10 times `d`. The tube control limits each deviation from the next step to half a stride, then bounds the distance from `q0 + k*d` to 0.125 strides at absolute index `k`. Both carry the two preview targets. The B clip comparison changes only right clip commands at the frame-12 request.

The [seating rule](../src/simulation/handoff_guards.h) advances 1.70–1.85 strides up to 17.73. In `reach`, cap both opening requests at 280 µm. In `seat`, also ramp the minimum to 260 µm over the first 2.5 strides with cubic smoothstep. Normalize against the 380 µm full opening. After each arm first commands its seat, halve that clip’s request at the next target and set it to zero thereafter. Read prior executed targets across chunk boundaries. These limits use commanded progress, without sensing insertion depth.

Check [clearance and continuous contact](../STATUS.md#replan-clearance) separately. The native replay must agree with each run. The mesh check also requires identical applied targets to the live run. The repeated-reply control reuses the entire first prediction at every request and runs the same controller. Keep observations, commands and per-solve measurements private.

### Fixed-speed approach

Use phase `speed`, a new GitHub draft and the private validation scripts. The launcher checks the pilot index against its completed readback. The worker verifies the selected scripts and initial states. Each job uses eight CPU cores and 16 GiB of memory with one hour across restarts. It needs no GPU, model weights, adapters or saved predictions.

Run one placement at a time. Plate B defaults to `valid1`. Plate A requires `valid1` or `valid2`. Check the recording and commit its index entry before starting the next job.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run speed --plate B --tool hook --fixed-kernels --primed --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run speed --plate A --grid valid1 --tool hook --fixed-kernels --primed --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run speed --plate A --grid valid2 --tool hook --fixed-kernels --primed --video-draft $tag
```

The [worker](../cloud/replan.py) extracts the same two scripted arm poses as the [live seating comparison](#replan-clearance) and clears both clip channels. The native process reads no model input. The worker closes standard input and rejects any inference request. Cameras record motion for review.

For each arm, the [C++ controller](../src/simulation/preview.h) takes the six-joint difference `d = q1 - q0`. It keeps the first two targets and commands `q0 + min(17.73, 1 + (k - 1) * rate) * d` for subsequent targets, counting from zero. The advance is constant in joint space until the last shortened step. The primed tracker interpolates the targets and uses feedback at each solve. Tool speed in Cartesian space can vary.

Both clip requests ramp to 270 µm of nominal opening over the first 2.5 commanded strides using cubic smoothstep. Keep that request at the depth target, halve it at the next target and set it to zero one target later. Closure depends on commanded progress.

Test 1.70, 1.775 and 1.85 strides per target on 96 aligned nodes. Repeat the midpoint on 144 nodes. Verify every overlapping preview and all shared command bytes across meshes. Require the independent C++ replay to match each run. Compare [clearance and uninterrupted four-pad contact](../STATUS.md#fixed-speed-approach) over the same 16 commands.

### Arm and clip contributions

Use phase `cross` with fixed kernels and the primed tracker. Prepare one new GitHub draft and set `$tag` to its tag. Keep the verified pilot and private [live recordings](../STATUS.md#replan-recordings) and [fixed-speed recordings](../STATUS.md#fixed-speed-recordings) available. No weights or new inference are required.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run cross --plate AB --grid repeat --tool hook --fixed-kernels --primed --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run cross --plate AB --grid fixed --tool hook --fixed-kernels --primed --video-draft $tag
```

Each of these commands reserves three CPU workers before dispatch, one each for A1, A2 and B1. Each has eight cores, 16 GiB of memory and an hour including restarts. The workers share one app. A timeout stops the app. The launcher verifies each completed bundle, uploads its recording and writes its index entry as it arrives. Inspect and commit each batch before starting the next. To retry one worker, use its plate and numbered grid, for example `--plate A --grid repeat2`.

The [input checks](../cloud/replan.py) match the split, start, seed, timestep and control settings. `repeat` uses the first π0.5 reply repeated at each request. `fixed` uses 1.775 strides per target and the fixed clip schedule. The second source in both comparisons is the recorded live seating run.

| Panel | Arm targets | Clip requests |
|---|---|---|
| Baseline | Baseline | Baseline |
| π0.5 arms | Live recording | Baseline |
| π0.5 clips | Baseline | Live recording |
| π0.5 both | Live recording | Live recording |

The [C++ replay](../src/simulation/preview.h) selects channels 6 and 13 for the clips and the other twelve channels for the arms, counting from zero. Swap all 16 rows of each chunk separately before interpolation. Flattening the four chunks to just the executed commands would lose earlier previews. Both unmodified controls must reproduce their original states, terminal measurements, overlap and load intervals. Check every selected byte and require the independent native replay to match.

For a metric with values B, A, C and L in panel order, compare A − B and L − C for the arm effect. Compare C − B and L − A for the clip effect. The difference L − A − C + B measures interaction. Report guard stops separately. No hybrid receives a new reply after the trajectories diverge.

### Measured starting joints

Use the same phase, pilot, tag and controller settings as the [arm and clip comparisons](#arm-and-clip-contributions).

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run cross --plate AB --grid measured --tool hook --fixed-kernels --primed --video-draft $tag
```

This command reserves one worker and runs the three starts in parallel. The [worker](../cloud/stride_check.py) verifies the training manifests and sends ten rows per plate to C++. Each row contains arm targets and zeros in the clip channels. The controller reads the joints at reset, uses 1.775 strides per target and keeps the same depth and clip schedule as the fixed midpoint. It receives no validation targets or model predictions.

The [stride check](../src/simulation/stride_check.cpp) takes the componentwise median of the first six-joint displacement on each arm from training episodes 1–5 of the same plate. Starting from the measured reset joints, generate the fixed midpoint commands before reading the archived tape. Compare all 64 rows across the four previews, including 16 executed targets. The check leaves the fixture reset unchanged.

### Picker clearance on B1

Start from the [matched plate offsets](#matched-plate-offsets) and set `$tag` to a fresh GitHub draft. The private manifest must resolve those three recordings and their inputs. Phase `adjust` keeps separate CPU and GPU launch counts.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run isolate --plate B --grid all --tool hook --fixed-kernels --primed --video-draft $tag
```

Four CPU workers replay the two available command chunks from [B1 at +25 µm](https://github.com/xeroxandrew/o-ring/releases/download/station-plate-offsets/hook-b-7c8be324b883.mp4). Each trial ends at the first guard or after eight commands. No model runs during replay. To select a single worker, use one of the following grids.

| Grid | Applied commands |
|---|---|
| `core16`, `core32` | Cross fixed and recorded arm targets with fixed and recorded clips. |
| `speed16`, `speed32` | Change the first predicted picker step to 1.70 or 1.775 strides, then separately substitute only the left or only the right clip. |

The [C++ swaps](../src/simulation/preview.h) include every preview row. For a speed change, shift the remaining left-arm targets through index 10 by the same joint displacement. This preserves subsequent strides up to rounding and returns to the common depth at index 11. Every other channel comes from the recorded live approach.

The suffix is the number of subdivisions per 6.25 µs base step, including the first camera interval. Match the same pose at solve 421487 on the original grid and 842973 on the finer grid. The guard reads the pose at the start of each solve. In `summary.json`, check `matched_reference` on both original controls in `core16`. An eight-command prefix says nothing about retention.

After checking the swaps, run the correction against fixed speed on A1, A2 and B1. Review and commit the CPU recording index first.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run adjust --plate AB --grid all --tool hook --fixed-kernels --primed --video-draft $tag
```

The three A100 workers repeat the original pairs with live inference. The picker clip uses the fixed schedule on every placement. π0.5 still controls both bounded arms and the receiver clip during seating. The lift and guard thresholds stay the same. Use the same single-worker selectors as `offset`.

Check `matched_reference` on every fixed run and `matched_reset` and `matched_first` on every live run against the original offset recordings. The [checker](../cloud/offset.py) compares the left clip with the paired fixed tape, including previews. Later predictions may differ as the controller observes its own motion.

### Wrist correction timing

Use the three [wrist recordings](../STATUS.md#wrist-accuracy) and a new draft release. Each worker uses the same two opening targets to derive the nominal motion, then [translates](../src/simulation/policy.cpp) both mounts along X. The signed displacement comes from the archived reset views. Both comparisons recompute the estimate from new reset images and require an exact match.

| Comparison | Approach | 0 ms | 33 ms | 67 ms | 100 ms | 133 ms onward |
|---|---|---:|---:|---:|---:|---:|
| `early` | Current | 0 | 0 | 0 | ½ | 1 |
| `early` | Earlier | 0 | 0 | ½ | 1 | 1 |
| `ramp` | Short | 0 | 0 | 1 | 1 | 1 |
| `ramp` | Lead | 0 | ½ | 1 | 1 | 1 |

Entries are fractions of the wrist command at 30 Hz. Time labels are rounded. These are position targets. The cubic interpolation uses two future targets, so a change at 67 ms can affect motion in the first interval. The lead approach alone changes the second target. All four keep the same reset, clip commands, forward speed and 1.50 mm lift.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run early --plate AB --grid all --tool hook --fixed-kernels --primed --video-draft $tag
.\.venv\Scripts\python.exe -B -m cloud.launch run ramp --plate AB --grid all --tool hook --fixed-kernels --primed --video-draft $tag
```

Each command runs A1, A2 and B1 in parallel. Each worker compares both approaches at −25, 0 and +25 µm and replays every motion. The [checks](../cloud/lateral.py) compare current against the archived wrist runs, verify unchanged commands outside the scheduled targets and require every centered run to reproduce its original control.

Compare the smallest swept clearance across all nine cases for each approach. Advance only candidates that retain all nine rings, pass all guards, and preserve or improve the minimum at **each** start. Report individual losses too. In each private `summary.json`, `arms[side].time_s` is the first solve at which the running clearance bound reached its final value. The closest shaft position and the largest bend can occur at different times. Use the shaft and bend columns in `trajectory.csv` to distinguish them. A stopped motion counts as a failure and its shortened trace cannot establish a clearance gain.

### Lateral alignment

The design separates pose estimation from trajectory transfer, following [Vitiello, Dreczkowski and Johns](https://proceedings.mlr.press/v229/vitiello23a.html). Only one coordinate varies here. This lets us measure the effect of moving the path first, then the cost of estimating that displacement from pixels.

Use a fresh GitHub draft and the three private [fixed-speed controls](#live-arms-with-fixed-clips). Both commands share the `lateral` phase. Each starts one CPU worker per start. Each worker pairs the uncorrected approach with a translated one at −25, 0 and +25 µm along X. Repeat an individual worker with plate A or B and grid `valid1`, or plate A and `valid2`.

Run the known-offset comparison first.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run lateral --plate AB --grid all --tool hook --fixed-kernels --primed --video-draft $tag
```

For each start, take the smallest `gap_m` over its three offsets separately for each controller. Proceed to wrist estimation only if all three worst cases improve, all nine pairs retain through the hold, and all zero-shift trials and reference controls match. Report each signed change even if the minimum improves. Resolution is limited to one mesh and timestep.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run wrist --plate AB --grid all --tool hook --fixed-kernels --primed --video-draft $tag
```

[The controller](../src/simulation/policy.cpp) takes the first two arm targets followed by a separate signed displacement in µm. It preserves targets 0–2, applies half the displacement at target 3 and the full amount at 4. Both tool mounts move in the same world direction. It checks each preview and lift target against the nominal pose by forward kinematics. Seating speed stays at 1.775 strides and both clips follow the fixed schedule. The picker rises 1.50 mm from the corrected seat.

[The wrist estimator](../src/simulation/wrist.cpp) uses the two 640 × 360 wrist views at reset. A centered render at the same joints supplies a nominal image and two render-only calibration views at ±40 µm. The estimator fits the signed change in RGB relative to nominal. It checks each wrist and the pooled fit, rejects disagreements over 10 µm or opposite directions and limits the accepted translation to ±25 µm. Rejection leaves the path unchanged. The controller sees no labels from the shifted fixture. These exact simulated calibration conditions omit camera noise and calibration drift.

Read `vision.fused_um` before clipping and `correction_um` after clipping in the corrected rows of `summary.json`. Use `trajectory.csv` to check measured mount motion at matched steps. The reset views are temporary. [The paired audit](../cloud/lateral.py) verifies the reset, first interval, clips, controls and lift. No model calls or training.

### Live arms with fixed clips

Phase `livearms` uses the three [picker correction](#picker-clearance-on-b1) recordings to check the starting images, first predictions and fixed-speed trajectories. It also needs the two private adapters and their original split. Set `$tag` to a fresh GitHub draft.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run livearms --plate AB --grid all --tool hook --fixed-kernels --primed --video-draft $tag
```

Three A100 workers start together. Each compares both controllers at −25, 0 and +25 µm along X from the same initial joints. Select a single worker with `--plate A --grid valid1`, `--plate A --grid valid2` or `--plate B --grid valid1`. A uses the 49-update adapter and B uses the one-update adapter. Compare controllers within each pair.

Both approaches use two common opening arm targets. The fixed arm controller advances 1.775 strides per command. In `--offset` mode `arms`, [C++](../src/simulation/preview.h) bounds π0.5 arm motion to the approach axes and replaces both clip channels with the fixed schedule before interpolation. The policy sees new camera views and joints at commands 0, 4, 8 and 12 unless a guard stops the run. The lift and hold are scripted.

Check `matched_reference` on each fixed trial, `matched_reset` and `matched_first` on each live trial, and `lift.passed` on both. [The comparison](../cloud/offset.py) checks every clip command and preview against fixed speed and compares the lift commands byte for byte. To test whether the bounded arms responded to the shift, inspect `from_nominal.arms` and compare the applied preview targets across offsets. A changed raw prediction can still produce the same bounded motion.

To reproduce the speed counts, unpack `raw` and `applied` as little-endian float32 chunks of 16 rows by 14 channels. For each arm, let `d` be the difference between its first two applied six-joint targets. For chunk `j` and row `i` from 2 through 5, keep `4*j+i` from 2 through 10. Project the difference between raw row `i` and applied row `i-1` onto `d` and divide the dot product by `dot(d,d)`. Compare with the 1.70 and 1.85 limits. This counts each new arm step once and excludes the final depth stop. Use all 36 entries of `inference_ms` for timing, including the first call on each worker.

### Receiver clip

Use the three [picker correction](#picker-clearance-on-b1) recordings and a fresh GitHub draft. Phase `receiver` starts one CPU worker each for A1, A2 and B1. To run a single start, specify plate A or B and grid `valid1`, or A and `valid2`.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run receiver --plate AB --grid all --tool hook --fixed-kernels --primed --video-draft $tag
```

At −25 µm along X, compare `fixed` with `clip` on fixed arm targets, then `arms` with `recorded` on saved π0.5 arm targets. Within each pair only the right clip switches from fixed to recorded. Both use the fixed picker schedule. [C++](../src/simulation/preview.h) selects every target before interpolation, including the preview rows, then applies the common 1.50 mm lift and hold. There are no new predictions.

Check `matched_reference` for both original controls and `lift.passed` for each trial in `summary.json`. Compare terminal `right_margin_m` within each pair. [The audit](../cloud/receiver.py) checks the source of every channel and the complete lift against the archived commands. These runs end after the hold, before coordinated peeling.

### Matched plate offsets

Use phase `offset`, the same validated adapters as [live seating](../STATUS.md#replan-clearance), and the three reference [lift recordings](../STATUS.md#lift-recordings). Set `$tag` to a fresh GitHub draft release.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run offset --plate AB --grid all --tool hook --fixed-kernels --primed --video-draft $tag
```

Three single-A100 workers run concurrently, one per start. Each runs six trials and their independent C++ replays with a shared one-hour deadline. Use `--plate A --grid valid1`, `--plate A --grid valid2` or `--plate B --grid valid1` to select one worker. Each video shows fixed and live together, first at −25 µm, then zero, then +25 µm along world X.

The [fixture loader](../src/physics/calibration.h) translates the plate and seated ring together. Positive X points toward the receiver. It checks the displacement, ring rest lengths, fixed bases and camera poses after compilation. The [controller](../src/simulation/policy.cpp) keeps the reset joints and the first two arm targets from the nominal placement. Every pair uses the same seed, camera settings, prompt and guards. Only the live arm and clip controller requests predictions, from fresh frames 0, 4, 8 and 12 when reached. It limits arm motion to the original insertion direction. The fixed baseline uses 1.775 strides per target and its own clip schedule. Both use the [same lift rule](#lift-after-seating).

The [worker](../cloud/offset.py) checks each pair’s starting views, joints and fixed commands. In the private summary, check both zero-offset `matched_reference` flags and the live `matched_calls` flag before comparing offsets. `changed_pixels` counts reset pixels that changed from nominal in the overhead and two wrist cameras. `from_nominal` compares executed seating targets up to the earlier stop. Read `outcome` for the stop and `lift.passed` for retention. An early guard can leave rise and slip unmeasured.

To check [the speed limits](../STATUS.md#what-the-controller-changed), decode `raw` and `applied` as little-endian float32 chunks of 16 × 14. For each arm, take the six-joint difference between opening targets 1 and 0 as `d`. For targets 2–10, compute `dot(raw_target - previous_applied_target, d) / dot(d, d)`. Use the chunk that first supplies the arm target, including preview rows 4 and 5. The next chunk carries those two arm targets forward. Compare the result to 1.70 and 1.85. Check the clip channels separately at indices 6 and 13.

### Lift after seating

Use phase `retention` with the private pilot index and the seven [seating recordings](../STATUS.md#arm-and-clip-contributions). Set `$tag` to a fresh draft release. The launcher checks all inputs and reserves six CPU workers before starting them together.

```powershell
.\.venv\Scripts\python.exe -B -m cloud.launch run retention --plate AB --grid all --tool hook --fixed-kernels --primed --video-draft $tag
```

Each worker runs four approaches and their independent replays on eight cores with 16 GiB of memory. The batch has a one-hour deadline. Only GitHub retains the videos. To run a subset, select `--plate AB --grid core` or `--plate AB --grid mix`. Retry a single comparison with its plate and start number, such as `--plate A --grid mix2`.

| Group | Approaches at each of A1, A2 and B1 |
|---|---|
| `core` | Fixed speed, repeated first reply, recorded π0.5 commands, measured starting joints with a training-derived stride |
| `mix` | Replace only the arms or only the clips of each of the first two approaches with the corresponding recorded π0.5 commands |

The [input checks](../cloud/replan.py) compare all four original chunks and the first 16 state rows against the archived seat. No inference runs during the comparison. The [C++ controller](../src/simulation/policy.cpp) keeps the receiver still and both clips closed. It raises the picker target 1.50 mm at fixed orientation. Targets 16–18 preserve the preview from seating. Targets 19–21 move upward and target 22 reaches the commanded height. The scored hold starts at command 24 and ends after command 27. Indices start at zero.

The [score](../src/physics/policy.h) follows the same ring node from the first solve after seating, measuring rise above the seated centerline. Each pad must stay above 0.1 µN on every accepted solve from command 16 onward. The node must stay at least 0.50 mm high throughout the scored hold and for at least 100 ms. Downward slip relative to the picker must stay within 100 µm from both the first loaded crossing and the start of the hold. An early stop or a single interrupted grip fails retention. Read `lift.passed` in each result or `lift_passed` in the validation table. Full-task success still requires deposit.

### Speed and clip limits

To count how often speed limits bound the live run, use `raw` and `applied` in the private `seat` results. For each arm, let `d` equal the second applied arm target minus the first. For executed targets 2–10 use chunk `(k - 2) // 4`, row `2 + (k - 2) % 4`, accounting for the two carried arm targets. Project the raw request minus the preceding applied target onto `d` and divide the dot product by `dot(d,d)`. Count values below 1.70 and above 1.85 separately. Target 11 reaches the depth cap. For clips, compare raw channels 6 and 13 times 380 µm with the 260–280 µm band at targets 2–11, using chunk `k // 4` and row `k % 4`. Exclude the opening ramp and commanded closure.

## Private limits

Check [rates](https://modal.com/pricing), eligible credits, storage and [workspace limits](https://modal.com/docs/guide/budgets). Confirm the allocation and overage protection before running. Create `.private/limits.json` as a flat JSON object. Keep credentials elsewhere.

| Fields | Values |
|---|---|
| `phase` | `station` for inspection or press tests, `extraction` for the scripted sequence, `policy` for interface and model checks, `collection` for scripted episodes, `adaptation` for LoRA, `validation` for paired rollouts, `approach` for continued training and evaluation, `slides` for clip isolation, `paths` for scripted and learned arm trajectories, `preview` for first-interval swaps, `armhandoff` for three replans, `handoffcontact` for the transition to learned targets, `handoffimpulse` for CPU impulse checks, `handoffguards` for arm and clip comparisons, `bounded` for live replans, `replan` for recorded and live clearance checks, `speed` for a fixed-speed approach on one start, `cross` for the arm and clip swaps and measured starts, or `reference` for the sphere drop |
| `allow_comparison` | Enable `approachcheck` only if the allocation covers validation after continued training |
| `approved_until_utc` | ISO 8601 timestamp with UTC offset before the next credit or billing boundary |
| `overage_checks_passed` | Boolean set after checking provider safeguards |
| `allocation`, `lifetime_limit`, `verified_credit` | Approved amount, lifetime ceiling and eligible credit at baseline |
| `workspace_limit`, `cycle_baseline` | Gross workspace limit and initial metered total |
| `cpu_second`, `gib_second` | Rates per physical core-second and GiB-second |
| `overhead_reserve`, `per_run_reserve` | Allowance for builds, restarts, transfer and storage, then full reservation including worker time |
| `max_runs` | Number of authorized launches |
| `cpu_runs`, `gpu_runs` | Separate launch limits within the `policy`, `handoffcontact` and `replan` phases |
| `gpu_second`, `gpu_overhead`, `gpu_reserve` | All GPU phases. Rate for one accelerator, allowance for overhead and total reservation for one GPU job |

Use nonnegative amounts in one currency. The launcher uses the larger of reported usage and its itemized sum. Both can lag or include unrelated work. Reconcile again after metering settles. Failed runs retain their reservations in `.private/ledger.jsonl`. Preserve the ledger across cycles. If a launch stops unexpectedly, check the worker and its lock before resuming.

A private `settle` event releases unused reservations from a completed phase with explicit approval. List the completed runs in order and account for all metered usage since the first reservation. Each further release requires separate approval. Record the amount already released in `previous_release` and only the new increment in `release`. The launcher checks their sum against the unused balance, rejects a lower meter reading and preserves all prior records. Failed, incomplete and active phases remain ineligible.

## Native build

The [worker](../cloud/worker.py) checks the SHA-256 of [MuJoCo 4.2.0](https://github.com/google-deepmind/mujoco/releases/tag/4.2.0). The base image and Debian packages can change. The [first verified revision](https://github.com/xeroxandrew/o-ring/commit/50e51bf078a02d248680975e7846da1634e49ed3) used Modal SDK 1.7.1.

For the workstation, the image also installs OSMesa and FFmpeg. [The asset script](../cloud/yam.py) fetches the [linear 4310 and its MIT license](https://github.com/google-deepmind/mujoco_menagerie/tree/0b8773ab17a2472e819ac366cd9f73d4df352435/i2rt_yam) into the worker image, verifies the 15 meshes, license and MJCF against the pinned tree and records SHA-256 hashes. The build adds `-DORING_STATION=ON`. [Scene assembly](../cloud/scene.py) creates the picker, receiver and station XML alongside one another.

To run only the sphere on a prepared Linux worker, point `MUJOCO_ROOT` to the extracted distribution and choose a fresh output directory.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMUJOCO_ROOT="$MUJOCO_ROOT"
cmake --build build --parallel 2
ctest --test-dir build --no-tests=error --output-on-failure
build/oring_reference --output-dir runs/reference
python -m cloud.report runs/reference
```
