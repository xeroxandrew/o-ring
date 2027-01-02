# Results

## Wrist correction timing

**Use the lead ramp as the fixed-speed baseline.** It commands half the wrist correction at 33 ms and the full shift at 67 ms. Across the nine validation cases, the worst swept clearance rose from 9.22 to 25.68 µm. Every schedule held the ring in all nine lifts. This improves clearance on the tested starts. Retention was already 9/9.

### What changed at the tightest pass?

On B1 at +25 µm the wrist estimate requested 19.42 µm. The left mount had moved only 1.01 µm at the 72.07 ms sample with the original schedule. Advancing one frame gave it 11.41 µm at that sample. With the lead ramp it had moved 19.97 µm. The tightest shaft pass moved from 71.87–72.07 ms to 366.67–367.67 ms.

The table gives each approach’s minimum swept clearance in µm after the bend allowance. Read the four [command schedules](docs/cloud.md#wrist-correction-timing) alongside the measurements. Both 67 ms schedules share all targets except the second.

| Start | Plate X (µm) | Current · 133 ms | Earlier · 100 ms | Short · 67 ms | Lead · 67 ms |
|---|---:|---:|---:|---:|---:|
| A1 | −25 | 32.244 | 32.244 | 32.246 | 32.243 |
| A1 | 0 | 30.718 | 30.718 | 30.718 | 30.718 |
| A1 | +25 | 9.858 | 23.487 | 30.725 | 30.725 |
| A2 | −25 | 37.411 | 49.041 | 54.803 | 54.803 |
| A2 | 0 | 56.504 | 56.504 | 56.504 | 56.504 |
| A2 | +25 | 53.394 | 56.516 | 56.517 | 56.516 |
| B1 | −25 | 31.217 | 31.217 | 31.220 | 31.217 |
| B1 | 0 | 31.207 | 31.207 | 31.207 | 31.207 |
| B1 | +25 | 9.216 | 19.641 | 25.682 | 25.682 |

At −25 µm on A1 and B1, the earlier and lead ramps lost less than 0.001 µm each relative to the current schedule. The left shaft still limits clearance there. The three centered cases reproduced the original controls exactly.

### Why the gradual start?

The largest difference in clearance between the two 67 ms schedules was under 0.003 µm. That is too small to choose between them at this resolution. We used overshoot as a secondary check. Across both mounts on the six shifted cases, the largest sampled overshoot fell from 2.09 µm with the short ramp to 0.91 µm with the lead ramp. The largest sampled excursion in the opposite direction fell from 2.50 µm to below 0.001 µm.

For each sample in the first 150 ms, subtract the uncorrected mount X at the same solve in the [wrist comparison](#wrist-accuracy). Multiply by the sign of the command. Overshoot is the largest excess over the requested distance. The opposite excursion is the magnitude of the most negative value. These are sampled extrema. The swept clearance bound also accounts for the largest blade bend, which can occur later than the closest shaft pass.

All 36 native replays matched. The minimum held rise was 1,493.24 µm and the largest slip was 5.41 µm over a 1.50 mm lift and 133.33 ms hold. The same nine simulated placements, calibration, mesh and timestep were used for all four schedules. Camera noise, mounting drift, finer timesteps and later extraction stages remain untested here.

### Timing videos

Each video shows −25, 0 and +25 µm at 0, 5 and 10 seconds. The lead ramp appears on the right in the second comparison.

| Start | [133 vs 100 ms build](https://github.com/xeroxandrew/o-ring/commit/468fb68c878d26468b4684854e7f260b5344b233) | [67 ms build](https://github.com/xeroxandrew/o-ring/commit/875ab897dab6b049b7e8823bfa9e3bc3782481b8) |
|---|---|---|
| A1 | [Current vs earlier](https://github.com/xeroxandrew/o-ring/releases/download/station-early-alignment/hook-a-74456cf779d8.mp4) | [Short vs lead](https://github.com/xeroxandrew/o-ring/releases/download/station-early-alignment/hook-a-5fc05d1f9983.mp4) |
| A2 | [Current vs earlier](https://github.com/xeroxandrew/o-ring/releases/download/station-early-alignment/hook-a-b456febb3ab6.mp4) | [Short vs lead](https://github.com/xeroxandrew/o-ring/releases/download/station-early-alignment/hook-a-6152533c0074.mp4) |
| B1 | [Current vs earlier](https://github.com/xeroxandrew/o-ring/releases/download/station-early-alignment/hook-b-4c33d13095db.mp4) | [Short vs lead](https://github.com/xeroxandrew/o-ring/releases/download/station-early-alignment/hook-b-c917842f11e9.mp4) |

[Reproduce](docs/cloud.md#wrist-correction-timing) · [All six recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-early-alignment)

## Lateral alignment

**The wrist cameras raised the worst clearance from 5.98 to 9.22 µm.** Giving the controller the exact plate shift raised it to 9.47 µm. Both methods improved the worst case at each of the three starts. All nine wrist-guided lifts, all nine known-offset lifts and both sets of uncorrected controls retained the ring for 133.331 ms.

The [live arm comparison](#live-arms-with-fixed-clips) let the policy change speed along a fixed axis. Here the [C++ controller](src/simulation/policy.cpp) translates both tool paths along world X before seating. It holds speed at 1.775 strides and uses the same two clip schedules and 1.50 mm lift throughout. There are no model calls.

### Clearance by offset

All values are in µm. Clearance is the smaller of the two swept margins after the blade bend allowance. Changes are relative to the uncorrected path on the same fixture. The [decision rule](docs/cloud.md#lateral-alignment) required the worst margin at each start to improve with known offsets before running the wrist comparison.

| Start | Plate X | Uncorrected | Known shift | Change | Wrist views | Change |
|---|---:|---:|---:|---:|---:|---:|
| A1 | −25 | 33.154 | 30.711 | -2.443 | 32.244 | -0.910 |
| A1 | 0 | 30.718 | 30.718 | 0.000 | 30.718 | 0.000 |
| A1 | +25 | 5.984 | 9.858 | +3.874 | 9.858 | +3.874 |
| A2 | −25 | 33.202 | 37.550 | +4.349 | 37.411 | +4.209 |
| A2 | 0 | 56.504 | 56.504 | 0.000 | 56.504 | 0.000 |
| A2 | +25 | 47.079 | 53.406 | +6.327 | 53.394 | +6.315 |
| B1 | −25 | 33.110 | 31.217 | -1.893 | 31.217 | -1.893 |
| B1 | 0 | 31.207 | 31.207 | 0.000 | 31.207 | 0.000 |
| B1 | +25 | 6.473 | 9.472 | +2.999 | 9.216 | +2.743 |

At −25 µm on A1 and B1, correcting the path gave the right tool more room but brought the left tool closer. The left tool then set the minimum. Both margins stayed positive.

### Wrist accuracy

Each video compares the original path on the left with the correction on the right. Jump to 0, 5 and 10 seconds for −25, 0 and +25 µm. The last two columns give signed estimates before the ±25 µm command limit.

| Start | Known offset | Images only | Estimate at −25 µm | Estimate at +25 µm |
|---|---|---|---:|---:|
| A1 | [Known shift](https://github.com/xeroxandrew/o-ring/releases/download/station-lateral-alignment/hook-a-a1bcbac9bbc7.mp4) | [Wrist estimate](https://github.com/xeroxandrew/o-ring/releases/download/station-lateral-alignment/hook-a-697f8ffc7642.mp4) | -23.46 | +26.61 |
| A2 | [Known shift](https://github.com/xeroxandrew/o-ring/releases/download/station-lateral-alignment/hook-a-f2f9a2e23c21.mp4) | [Wrist estimate](https://github.com/xeroxandrew/o-ring/releases/download/station-lateral-alignment/hook-a-3b90a865d3dc.mp4) | -21.80 | +24.91 |
| B1 | [Known shift](https://github.com/xeroxandrew/o-ring/releases/download/station-lateral-alignment/hook-b-2522e37571a0.mp4) | [Wrist estimate](https://github.com/xeroxandrew/o-ring/releases/download/station-lateral-alignment/hook-b-6868b6391a79.mp4) | -29.83 | +19.42 |

The [estimator](src/simulation/wrist.cpp) used one image from each wrist at reset. A separate centered render supplied reference images at 0 and ±40 µm. All six nonzero shifts had the correct sign. Mean absolute error was 2.81 µm across those six, with a maximum of 5.58 µm on B1 at +25 µm. The controller limited two estimates and rejected none. All three centered trials produced zero and reproduced the uncorrected motion.

### What limited the correction?

On B1 at +25 µm, the left shaft bound reached its minimum between 71.9 and 72.1 ms with wrist guidance. At the end of that interval the mount had moved only 1.0 µm relative to the uncorrected path. It reached the requested 19.42 µm shift by 133.3 ms. Even with the exact shift, the limiting interval was 71.5–71.7 ms. The [timing comparison](#wrist-correction-timing) uses these same estimates.

Across all 36 runs, the largest forward kinematics error was 0.068 µm. At target 4 both measured mount displacements were within 0.064 µm of their requests. The minimum held rise was 1,493.09 µm and worst slip was 5.41 µm. All 36 C++ replays and all 18 fixed references matched.

These are repeated validation starts using the same renderer, camera calibration and nominal reset pose. The test covers one mesh and timestep through lift and hold. It does not test camera drift, hardware tolerances, peeling or deposit.

[Known-offset build](https://github.com/xeroxandrew/o-ring/commit/1415293bd43df818f8828cdb2a38f6a20fc15a46) · [Wrist build](https://github.com/xeroxandrew/o-ring/commit/6417fdb48011ebf453df7fc99ff4d2609399c41e) · [Reproduce](docs/cloud.md#lateral-alignment) · [All six videos](https://github.com/xeroxandrew/o-ring/releases/tag/station-lateral-alignment)

## Live arms with fixed clips

**Fixed speed and live π0.5 both retained the ring in 9/9 trials.** With both clips on the fixed schedule, live arm control changed minimum clearance by −0.057 to +0.506 µm. The median difference was +0.031 µm. These small differences on a single mesh and timestep do not establish a practical advantage.

Each cell gives **fixed speed / live arms** minimum swept clearance in µm. Each video shows the three plate offsets from left to right in the table, starting at 0, 5 and 10 seconds.

| Video | −25 µm | 0 µm | +25 µm |
|---|---:|---:|---:|
| [A1](https://github.com/xeroxandrew/o-ring/releases/download/station-live-arms/hook-a-2c4053c89ff4.mp4) | 33.154 / 33.186 | 30.718 / 31.093 | 5.984 / 6.361 |
| [A2](https://github.com/xeroxandrew/o-ring/releases/download/station-live-arms/hook-a-ba96ac510ed6.mp4) | 33.202 / 33.708 | 56.504 / 56.490 | 47.079 / 47.038 |
| [B1](https://github.com/xeroxandrew/o-ring/releases/download/station-live-arms/hook-b-5424294a70fe.mp4) | 33.110 / 33.605 | 31.207 / 31.212 | 6.473 / 6.416 |

All 18 trials held the ring for 133.331 ms after the same scripted 1.50 mm lift. The smallest held rise was 1,492.97 µm and the largest slip was 5.41 µm. The test ends before peeling.

### Did the arms respond to the offset?

The cameras and joints fed four fresh predictions per live run. Compared with the corresponding zero offset, all 24 calls at shifted positions produced different predictions. The [controller](src/simulation/handoff_guards.h) projects each arm onto its initial approach axis. It can change speed along that axis but cannot move the approach sideways.

- **Five of six shifts** left every bounded target and preview byte-identical to the nominal run for that start. This includes both directions on A1 and A2 and −25 µm on B1.
- **B1 at +25 µm** changed the first policy-controlled picker step from 1.70 to 1.85 strides. Picker targets 2–10 changed. The receiver targets stayed the same. Clearance was 6.416 µm with live arms and 6.473 µm at fixed speed.
- Across the nine live trials, all 162 projected speeds for targets 2–10 hit a limit. The controller applied the lower limit 122 times and the upper limit 40 times. Fixed speed uses 1.775 strides.

The right clip change also affected feedback. Compared with [fixing only the left clip](#live-verification), all 27 later predictions changed. Only B1 at ±25 µm changed executed arm targets, at picker indices 9 and 10. This is why the [right clip replay](#receiver-clip) and the live comparison answer different questions.

### Run checks

Three parallel [workers](https://github.com/xeroxandrew/o-ring/commit/a98d29991010fd282dc42305dbcac1fd6c183ef8) used fixed kernels, 96 nodes and a 0.390625 µs step. A used the 49-update adapter and B the one-update adapter. These are repeated validation placements. All nine fixed trajectories, reset views and first predictions matched their references. Both clip channels matched through every preview and all lift targets matched. All 18 C++ replays agreed.

The simulator waits for inference. Median call time was 192 ms. Even the fastest call took 184 ms, longer than four commands at 30 Hz (133 ms). These runs do not establish real-time operation.

[Reproduce the comparison](docs/cloud.md#live-arms-with-fixed-clips) · [All three videos](https://github.com/xeroxandrew/o-ring/releases/tag/station-live-arms)

## Receiver clip

**The fixed right clip left more clearance in all six pairs at −25 µm.** It recovered about 10 µm on A2 and B1, and 1.1 µm on A1. All 12 trials retained the ring through the 1.50 mm picker lift and a 133.331 ms hold. The smallest held rise was 1,493.17 µm and the largest slip was 5.41 µm.

We took the [corrected approaches](#live-verification) and replayed the complete right clip schedule on each set of arm targets. Both arms started in the same pose within a start. The left clip, lift and guards stayed fixed. Each pair shows minimum right clearance in µm with **fixed / recorded right clip**. Gains use unrounded values.

| Video | Fixed arm targets | Gain with fixed clip | Recorded arm targets | Gain with fixed clip |
|---|---:|---:|---:|---:|
| [A1](https://github.com/xeroxandrew/o-ring/releases/download/station-receiver-clip/hook-a-b0a3348d00f4.mp4) | 33.154 / 32.093 | 1.061 | 33.186 / 32.071 | 1.115 |
| [A2](https://github.com/xeroxandrew/o-ring/releases/download/station-receiver-clip/hook-a-f5eaa3bfe965.mp4) | 33.202 / 23.130 | 10.072 | 33.708 / 23.625 | 10.083 |
| [B1](https://github.com/xeroxandrew/o-ring/releases/download/station-receiver-clip/hook-b-7321e98a8c14.mp4) | 33.110 / 23.019 | 10.092 | 33.605 / 23.511 | 10.094 |

Changing only the arm targets moved the margin by at most 0.51 µm. The [guard](src/physics/policy.h) subtracts the peak blade bend allowance from the smaller of the running tip and shaft clearances. The shaft term limited all 12 trials. The allowance changed by less than 0.003 µm within each clip pair. The [shaft check](src/physics/clearance.h) includes the heel and other parts of the tool, so the trace does not identify a single limiting part.

At 366.7 ms on B1 with recorded arms, the fixed and recorded targets were 270 and 280 µm. The mean slide openings were 280.4 and 286.3 µm. On A1 the recorded clip reached its tightest shaft clearance earlier, between 275.7 and 276.7 ms, against 366.7 to 367.7 ms with the fixed clip. These are sample intervals. The swap isolates the whole schedule, including previews.

Three parallel [C++ runs](https://github.com/xeroxandrew/o-ring/commit/fb839b9c638c3fd2a06affa5b9eedd478431e74f) used 96 nodes and a 0.390625 µs step. All six original controls matched their archived commands, states, terminal measurements and lift scores. Every replay matched. A used the 49-update adapter and B the one-update adapter. These are saved commands on three validation starts at one offset. A live policy could change its next prediction after observing a different clip motion.

[Reproduce the comparison](docs/cloud.md#receiver-clip) · [All three recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-receiver-clip)

## Picker clearance on B1

**Fixing the left clip schedule cleared [#59](https://github.com/xeroxandrew/o-ring/issues/59).** On B1 at +25 µm, live π0.5 previously [stopped before lift](#where-b1-stopped). With the same arm speed limits and clearance guards, the picker kept 6.52 µm of clearance and held the ring for 133 ms. The corrected controller and fixed speed both retained the ring on all nine pairs.

### Which command caused the stop?

We replayed the two replies available before the stop, including every preview target. Each row changes the indicated commands on the same shifted fixture. A clearance in µm means the left tool cleared eight commands (266.669 ms). A time in ms marks the first guard. The right tool kept positive clearance throughout.

| Change to the recorded commands | 0.390625 µs | 0.1953125 µs |
|---|---:|---:|
| None | Stop at 164.643 ms | Stop at 164.667 ms |
| Both clips fixed | 9.276 µm | 9.282 µm |
| Both arms at fixed speed | Stop at 163.884 ms | Stop at 163.906 ms |
| Fixed speed and fixed clips | 9.269 µm | 9.276 µm |
| First picker step at 1.70 | Stop at 163.746 ms | Stop at 163.768 ms |
| First picker step at 1.775 | Stop at 164.577 ms | Stop at 164.600 ms |
| Left clip fixed | 9.276 µm | 9.282 µm |
| Right clip fixed | Stop at 164.643 ms | Stop at 164.667 ms |

Changing the first picker speed did not clear the shaft. The stop followed the recorded left clip with either arm trajectory. Replacing only that clip cleared the approach on both grids. Halving the timestep changed the corrected margin by 0.006 µm and delayed the original stop by 23 µs. The original grid reproduced the recorded states and stop at solve 421487.

The [C++ controller](src/simulation/preview.h) now uses the fixed opening schedule on the left in `picker` mode. The first three opening targets are 0, 95.04 and 270 µm. The recorded B1 targets were 13.48, 91.52 and 260 µm. The correction applies to every start without a plate or offset lookup. The test isolates the schedule as a whole. It does not single out one opening target.

### Live verification

The [original comparison](#matched-plate-offsets) remains available in `seat` mode. In the corrected runs, π0.5 still drove both bounded arms and the right clip during seating. Both controllers used the [same scripted lift](#how-we-checked-retention). Each cell gives the minimum swept clearance in µm for **fixed speed / corrected live**.

| Start | −25 µm | 0 µm | +25 µm |
|---|---:|---:|---:|
| [A1](https://github.com/xeroxandrew/o-ring/releases/download/station-offset-clearance/hook-a-56d8f3baaca5.mp4) | 33.15 / 32.07 | 30.72 / 31.09 | 5.98 / 6.36 |
| [A2](https://github.com/xeroxandrew/o-ring/releases/download/station-offset-clearance/hook-a-c53c04831ddf.mp4) | 33.20 / 23.62 | 56.50 / 48.37 | 47.08 / 47.04 |
| [B1](https://github.com/xeroxandrew/o-ring/releases/download/station-offset-clearance/hook-b-eb5003960f79.mp4) | 33.11 / 23.51 | 31.21 / 31.21 | 6.47 / 6.52 |

All nine fixed trajectories, reset views and first model calls matched their original references. On B1 at +25 µm, the first four commands and states also matched the left-only intervention. The next prediction changed after the model saw the new motion. All 18 trials held for 133.331 ms with uninterrupted four-pad load. Minimum held rise was 1,492.97 µm and worst slip was 5.41 µm.

There is no consistent clearance gain over fixed speed. At −25 µm, the receiver limited the corrected margin on all three starts. On B1 it left 23.51 µm against 33.11 µm at fixed speed. Compare within each start. A uses the 49-update adapter and B the one-update adapter. These are repeated validation placements. Only the eight-command B1 checks ran at both timesteps.

### Picker recordings

| Start | Comparison | Recording |
|---|---|---|
| B1 | Arm and clip swaps | [hook-b-2a03a929f9ee](https://github.com/xeroxandrew/o-ring/releases/download/station-offset-clearance/hook-b-2a03a929f9ee.mp4) |
| B1 | Arm and clip swaps, half step | [hook-b-597f493714fc](https://github.com/xeroxandrew/o-ring/releases/download/station-offset-clearance/hook-b-597f493714fc.mp4) |
| B1 | First step and individual clips | [hook-b-8e2f5df52e97](https://github.com/xeroxandrew/o-ring/releases/download/station-offset-clearance/hook-b-8e2f5df52e97.mp4) |
| B1 | First step and individual clips, half step | [hook-b-726ebe79d666](https://github.com/xeroxandrew/o-ring/releases/download/station-offset-clearance/hook-b-726ebe79d666.mp4) |
| A1 | Live and fixed | [hook-a-56d8f3baaca5](https://github.com/xeroxandrew/o-ring/releases/download/station-offset-clearance/hook-a-56d8f3baaca5.mp4) |
| A2 | Live and fixed | [hook-a-c53c04831ddf](https://github.com/xeroxandrew/o-ring/releases/download/station-offset-clearance/hook-a-c53c04831ddf.mp4) |
| B1 | Live and fixed | [hook-b-eb5003960f79](https://github.com/xeroxandrew/o-ring/releases/download/station-offset-clearance/hook-b-eb5003960f79.mp4) |

Four CPU workers ran the swaps at [`bfad1a3`](https://github.com/xeroxandrew/o-ring/commit/bfad1a307aa5eb35ca9847ebdeb0045d7fbd5952). Three A100 workers started together at [`b0a5759`](https://github.com/xeroxandrew/o-ring/commit/b0a5759f84373d1771e260eff974edb2ebb97a94). A1 and B1 finished. A2 reached its one-hour deadline before saving results. Its retry at [`a60d3ca`](https://github.com/xeroxandrew/o-ring/commit/a60d3ca5f9fe4fd710b6fbd34f4f772b2622bad2) used twelve CPU cores and a 57-minute deadline. The simulation and model code stayed identical.

All seven completed builds passed 20 native tests each. All 34 independent C++ replays matched. The runs used fixed kernels, 96 aligned nodes, the progressive floor and 0.390625 µs steps except for the half-step checks.

[All seven recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-offset-clearance) · [Run the checks](docs/cloud.md#picker-clearance-on-b1)

## Matched plate offsets

**Fixed speed retained the ring in 9/9 trials. Live π0.5 retained it in 8/9.** Both passed at every nominal start. When the plate moved 25 µm toward the receiver on B1, the live approach stopped before lift. Fixed speed had more clearance in all six shifted pairs.

Each cell gives **fixed / live** minimum swept clearance in µm after the blade bend allowance. Larger is better. Each video shows the three offsets in column order.

| Start | −25 µm | 0 µm | +25 µm |
|---|---:|---:|---:|
| [A1](https://github.com/xeroxandrew/o-ring/releases/download/station-plate-offsets/hook-a-9a50bb494012.mp4) | 33.15 / 30.59 | 30.72 / 33.51 | 5.98 / 4.11 |
| [A2](https://github.com/xeroxandrew/o-ring/releases/download/station-plate-offsets/hook-a-f04413174440.mp4) | 33.20 / 23.63 | 56.50 / 48.37 | 47.08 / 38.80 |
| [B1](https://github.com/xeroxandrew/o-ring/releases/download/station-plate-offsets/hook-b-7c8be324b883.mp4) | 33.11 / 23.51 | 31.21 / 21.48 | 6.47 / **stop** |

### Where B1 stopped

At +25 µm the left shaft used up its clearance after 164.643 ms, between the second and third scheduled predictions. The tip still had 29.03 µm of swept clearance. The [guard](src/physics/policy.h) stopped the approach when the shaft bound fell just below the bend allowance. The video rounds this margin to −0.000 µm. No rigid strike was detected. The lift never started.

At the same offset, fixed speed kept 6.47 µm of clearance. All 17 trials that reached the [common 1.50 mm lift](#how-we-checked-retention) held for 133.331 ms. The lowest rise during a hold was 1,492.96 µm. Worst slip was 5.41 µm.

### What the controller changed

The [C++ fixture](src/physics/calibration.h) moved the plate and seated ring together along X. Within a start, the arms kept their reset joints and first two arm targets. Each pair began with identical camera images, and each offset used the same random draws. The overhead image stayed identical at reset. Both wrist images changed with every shift. All six changes reached the processed model inputs and changed the first prediction.

The [seating controller](src/simulation/handoff_guards.h) keeps the original insertion direction. It limits the model’s requested arm speed to 1.70–1.85 times the first arm displacement per command, then stops at a common depth. Fixed speed uses 1.775 and a preset clip schedule.

- **A1 and A2.** All 72 shifted arm predictions for targets 2–10 changed. Each still hit the same speed limit as at zero offset. The arm targets and their previews stayed identical. The clip commands changed.
- **B1.** At −25 µm, arm targets 8–10 changed. At +25 µm, the first model-controlled picker step switched from 1.70 to 1.85. The initial clip commands also changed. The [command swaps](#which-command-caused-the-stop) separate the two effects.

These are three calibrated starts. A used the 49-update adapter and B the one-update adapter. Compare controllers within each start. The test covers seating and a scripted local lift. It cannot establish the value of learned lateral correction or feedback during lift.

Three A100 workers ran concurrently at [`4e4cf95`](https://github.com/xeroxandrew/o-ring/commit/4e4cf9537d66526326c1799e3d06c77fce2ce25e) with fixed kernels, 96 aligned nodes, 0.390625 µs steps and the progressive floor. Each build passed 20 native tests. All 18 C++ replays matched, including the guard stop. All six nominal runs reproduced the [earlier lift results](#lift-after-seating), and all 12 nominal predictions matched the [live recordings](#replan-clearance).

[All three recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-plate-offsets) · [Run the comparison](docs/cloud.md#matched-plate-offsets)

## Lift after seating

**All eight approaches retained the ring at all three starts.** The extra 15.818 ms of [four-pad contact on A1](#compared-with-repeating-the-first-prediction) from updating the arms made no difference to the retention verdict. Fixed speed and a [stride from measured joints](#starting-without-the-scripted-pair) also passed without any π0.5 commands.

Each cell shows **minimum rise throughout the hold / worst downward slip since the first loaded 500 µm crossing**, both in µm. Higher rise and lower slip are better. Compare rows within a column. Each column reuses one placement.

| Seating commands | A1 | A2 | B1 |
|---|---:|---:|---:|
| Fixed speed | 1493.29 / 5.291 | 1493.24 / 5.406 | 1493.33 / 5.290 |
| Repeat first reply | 1493.15 / 5.294 | 1492.74 / 5.419 | 1492.80 / 5.304 |
| Recorded π0.5 | 1493.03 / 5.298 | 1493.11 / 5.410 | 1493.06 / 5.297 |
| Measured start | 1493.30 / 5.290 | 1493.24 / 5.405 | 1493.32 / 5.291 |
| π0.5 arms, fixed clips | 1493.02 / 5.298 | 1493.12 / 5.409 | 1493.06 / 5.297 |
| Fixed arms, π0.5 clips | 1493.29 / 5.291 | 1493.24 / 5.406 | 1493.33 / 5.290 |
| π0.5 arms, first clips | 1493.02 / 5.298 | 1493.12 / 5.409 | 1493.06 / 5.297 |
| First arms, π0.5 clips | 1493.15 / 5.294 | 1492.71 / 5.420 | 1492.78 / 5.304 |

The first four rows are the reference approaches. The last four exchange only the arm or clip commands, including their preview targets. “First” repeats the first prediction. “π0.5” replays commands from [live seating](#replan-clearance) with the 49-update adapter on A and the one-update adapter on B. No policy ran during these tests.

The largest difference in held rise within a start was 0.55 µm on B1. The simulation has not established a reliable ranking at that scale. The choice of clip commands still affected clearance. On B1, keeping fixed arm targets and switching to recorded clips cut the minimum clearance from 31.21 to 21.10 µm.

### How we checked retention

The [C++ controller](src/simulation/policy.cpp) reproduced the archived first 16 commands, previews and joint states, then raised the picker target 1.50 mm with both clips closed and the receiver target fixed. All four pads stayed above 0.1 µN for all 1,024,000 solves of each 400 ms lift and hold. The [scorer](src/physics/policy.h) followed the same material point throughout each trial. It selected node 48 in all 24 runs.

All holds lasted 133.331 ms against a 100 ms minimum. The lowest held rise was 1,492.71 µm against a 500 µm minimum. Worst slip was 5.42 µm from the first loaded crossing and 2.58 µm from the start of the hold, both within the 100 µm limit. No guard fired. Peak overlap stayed below 0.802 µm.

The fixture still sets the initial arm poses. This comparison covers a local lift on calibrated starts. It leaves alignment errors, feedback during lift and extraction after these approaches untested.

### Lift recordings

| Start | Reference approaches | Arm and clip swaps |
|---|---|---|
| A1 | [hook-a-bedfd394b174](https://github.com/xeroxandrew/o-ring/releases/download/station-seating-retention/hook-a-bedfd394b174.mp4) | [hook-a-9b80f5e06796](https://github.com/xeroxandrew/o-ring/releases/download/station-seating-retention/hook-a-9b80f5e06796.mp4) |
| A2 | [hook-a-7eb30783d72a](https://github.com/xeroxandrew/o-ring/releases/download/station-seating-retention/hook-a-7eb30783d72a.mp4) | [hook-a-095c19160e88](https://github.com/xeroxandrew/o-ring/releases/download/station-seating-retention/hook-a-095c19160e88.mp4) |
| B1 | [hook-b-863042e5e463](https://github.com/xeroxandrew/o-ring/releases/download/station-seating-retention/hook-b-863042e5e463.mp4) | [hook-b-3b561aaba27d](https://github.com/xeroxandrew/o-ring/releases/download/station-seating-retention/hook-b-3b561aaba27d.mp4) |

Six CPU workers ran concurrently at [`4bfae2b`](https://github.com/xeroxandrew/o-ring/commit/4bfae2beea095869600585eb370bb33d16185cc8). Each build passed 20 native tests. All 24 trials matched independent C++ replays with fixed kernels, 96 aligned nodes, 0.390625 µs steps and the progressive floor. Each trial covered 28 commands in 933.33125 ms.

[All six recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-seating-retention) · [Run the comparison](docs/cloud.md#lift-after-seating)

## Arm and clip contributions

**The benefit depends on the comparison.** On A1, replaying updated arm targets added 15.818 ms of four-pad contact over repeating the first reply. Against [fixed speed](#fixed-speed-approach), the same arm targets added only 0.105 ms. On A2 and B1, fixed speed held contact longer and kept more clearance than the full model-driven approach.

We kept both arms together and both clips together. Each swap replaces the indicated channels of the baseline with commands recorded during [live seating](#replan-clearance), including the previews used by the joint tracker. Each cell gives **final uninterrupted four-pad contact (ms) / minimum clearance (µm)**. Each pad must exceed 0.1 µN through the last solve.

### Compared with fixed speed

| Start | Fixed | Replace arms | Replace clips | Replace both |
|---|---:|---:|---:|---:|
| A1 | 152.948 / 30.740 | 153.052 / 31.120 | 156.103 / 33.455 | 156.170 / 33.533 |
| A2 | 156.091 / 56.542 | 154.296 / 56.535 | 153.743 / 48.023 | 153.291 / 48.417 |
| B1 | 153.007 / 31.230 | 153.088 / 31.610 | 150.809 / 21.127 | 150.889 / 21.506 |

With the arms held to the same schedule, replacing fixed clip requests on A1 added 3.155 ms and 2.714 µm of clearance. On A2 and B1, it shortened contact by more than 2 ms and cost 8.519 and 10.103 µm of clearance. The arm targets alone changed clearance by less than 0.381 µm on each start.

### Compared with repeating the first prediction

| Start | Repeat first | Replace arms | Replace clips | Replace both |
|---|---:|---:|---:|---:|
| A1 | 139.968 / 41.003 | 155.786 / 41.223 | 140.510 / 33.522 | 156.170 / 33.533 |
| A2 | 156.690 / 56.397 | 158.207 / 56.394 | 153.294 / 48.417 | 153.291 / 48.417 |
| B1 | 156.036 / 41.785 | 155.862 / 41.713 | 151.142 / 21.594 | 150.889 / 21.506 |

On A1 the left pair began its final contact 15.768 ms before all four pads stayed loaded. Replacing just the arm targets closed that gap. Replacing just the clips left a 15.606 ms gap. The updated clips cost 7.481–20.191 µm of clearance across the three starts with the original arm schedule.

### What the controller allowed

All 54 projected requests over targets 2–10 hit a [speed limit](docs/cloud.md#speed-and-clip-limits). Of these, 43 fell below 1.70 strides and 11 exceeded 1.85. For clip requests between opening and closure, 24 fell below 260 µm, 15 were in range and 21 exceeded 280 µm. The arm controller effectively reduced the model’s choice to two speeds.

All 24 replays cleared the guards. Both unmodified controls reproduced the archived states, terminal measurements, overlap and contact intervals in each comparison. These swaps isolate recorded commands. A live policy could respond differently after a swap. A1 and A2 used the 49-update adapter, B1 the one-update adapter. Only compare variants within each start.

### Starting without the scripted pair

The [fixed controller](src/simulation/preview.h) seated both tools on all three starts using the measured reset joints and a preset stride per plate. We computed each joint’s median displacement between the first two targets of training demonstrations 1–5. No validation targets, clip predictions or later demonstration commands went to the controller.

| Start | Final four-pad contact (ms) | Minimum clearance (µm) | Peak overlap (µm) | Largest command change (µrad) |
|---|---:|---:|---:|---:|
| A1 | 152.909 | 30.427 | 0.560 | 1.073 |
| A2 | 156.293 | 56.543 | 0.300 | 1.073 |
| B1 | 152.905 | 30.373 | 0.560 | 2.146 |

The new stride changed 15 of 16 applied targets on each start. Relative to the original fixed midpoint, final contact changed by less than 0.202 ms and minimum clearance by less than 0.857 µm. All 64 preview rows per start matched the separate [reconstruction](src/simulation/stride_check.cpp).

The [reset](src/physics/policy.h) still positions the arms using the fixture geometry. These runs establish seating from calibrated starts. The [lift comparison](#lift-after-seating) follows each approach through a loaded hold. Autonomous alignment remains open.

### Arm and clip recordings

All 27 runs used fixed kernels, 96 aligned nodes, 0.390625 µs steps, the progressive floor and the original guards. Peak overlap stayed below 0.800 µm against a 5 µm limit. Each run completed 16 commands over 533.33125 ms and matched an independent C++ replay. Each of seven builds passed 20 native tests. The three starts are reused across comparisons.

| Start | Fixed baseline | Repeated first reply |
|---|---|---|
| A1 | [hook-a-69f049411f3f](https://github.com/xeroxandrew/o-ring/releases/download/station-arm-clip-contributions/hook-a-69f049411f3f.mp4) [`899f978`](https://github.com/xeroxandrew/o-ring/commit/899f97877a1f5a8f34adbdf1ec857f584a649850) | [hook-a-6c4270987c11](https://github.com/xeroxandrew/o-ring/releases/download/station-arm-clip-contributions/hook-a-6c4270987c11.mp4) [`78e2089`](https://github.com/xeroxandrew/o-ring/commit/78e208952b91d15f1971625d2f1ef2c501e5d2d0) |
| A2 | [hook-a-e06ffa561fe5](https://github.com/xeroxandrew/o-ring/releases/download/station-arm-clip-contributions/hook-a-e06ffa561fe5.mp4) [`899f978`](https://github.com/xeroxandrew/o-ring/commit/899f97877a1f5a8f34adbdf1ec857f584a649850) | [hook-a-ef619be27f94](https://github.com/xeroxandrew/o-ring/releases/download/station-arm-clip-contributions/hook-a-ef619be27f94.mp4) [`78e2089`](https://github.com/xeroxandrew/o-ring/commit/78e208952b91d15f1971625d2f1ef2c501e5d2d0) |
| B1 | [hook-b-ab644e1209d8](https://github.com/xeroxandrew/o-ring/releases/download/station-arm-clip-contributions/hook-b-ab644e1209d8.mp4) [`899f978`](https://github.com/xeroxandrew/o-ring/commit/899f97877a1f5a8f34adbdf1ec857f584a649850) | [hook-b-89441816a940](https://github.com/xeroxandrew/o-ring/releases/download/station-arm-clip-contributions/hook-b-89441816a940.mp4) [`78e2089`](https://github.com/xeroxandrew/o-ring/commit/78e208952b91d15f1971625d2f1ef2c501e5d2d0) |

Measured starting joints on both plates · [hook-ab-55cea9c8b177](https://github.com/xeroxandrew/o-ring/releases/download/station-arm-clip-contributions/hook-ab-55cea9c8b177.mp4) [`8e35133`](https://github.com/xeroxandrew/o-ring/commit/8e35133ff9a2d77cde48aa8562a610d903739e3d)

[All recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-arm-clip-contributions) · [Commands and inputs](docs/cloud.md#arm-and-clip-contributions)

## Fixed-speed approach

**The fixed-speed controller seated both tools without model input on A1, A2 and B1.** At the middle rate, all four pads stayed loaded for the final 153–156 ms. [Live π0.5](#replan-clearance) held contact 3.2 ms longer on A1. Fixed speed held it 2.8 ms longer on A2 and 2.1 ms longer on B1.

| Start | Minimum clearance, left / right (µm) | Peak overlap (µm) | Four pads loaded to end (ms) | Live π0.5 (ms) |
|---|---:|---:|---:|---:|
| A1 | 30.740 / 56.705 | 0.557 | 152.948 | 156.170 |
| A2 | 58.226 / 56.542 | 0.304 | 156.091 | 153.291 |
| B1 | 31.230 / 56.700 | 0.553 | 153.007 | 150.889 |

The [C++ controller](src/simulation/preview.h) used only the first two scripted arm targets for each placement. Their difference sets one stride in joint space. Both arms advanced at 1.775 strides per target until they reached the calibrated depth of 17.73 strides. Both clips opened to a nominal 270 µm and closed over two targets at depth. The primed joint tracker still used feedback. The cameras recorded motion without requesting predictions.

The fixed controller replaced both the arm speed and the clip requests from π0.5. Comparing the three fixed rates isolates the effect of speed because they share a clip schedule.

### Sensitivity to speed and mesh

All three rates reached depth at target 11, counting from zero. The fastest rate shortened the final contact interval by 13–17 ms relative to the middle rate. The table shows uninterrupted contact through the last solve, with every pad above 0.1 µN.

| Start | 1.70 (ms) | 1.775 (ms) | 1.85 (ms) | 1.775 on 144 nodes (ms) | Minimum clearance on 144 nodes (µm) |
|---|---:|---:|---:|---:|---:|
| A1 | 153.172 | 152.948 | 139.979 | 152.904 | 30.737 |
| A2 | 153.939 | 156.091 | 139.466 | 156.241 | 56.582 |
| B1 | 153.236 | 153.007 | 139.920 | 152.963 | 31.226 |

Each run used fixed kernels, 16 commands over 533.33125 ms, a 0.390625 µs timestep and the progressive floor. All 12 runs cleared the original guards. Peak overlap stayed below 0.758 µm against a 5 µm limit. Repeating the middle rate with 144 aligned nodes instead of 96 gave byte-identical commands. Minimum clearance changed by less than 0.041 µm and contact duration by at most 0.150 ms.

Seating from calibrated starts leaves autonomous alignment, lift and force convergence untested.

### Fixed-speed recordings

All 12 runs matched an independent C++ replay. Each of the three completed builds passed 19 native tests. We stopped the first combined A run at a checkpoint. Its retry reached the one-hour limit. Neither returned results. Running A1 and A2 separately let each finish with the same C++ code as B1. [Commands and inputs](docs/cloud.md#fixed-speed-approach).

| Start | [Recording](https://github.com/xeroxandrew/o-ring/releases/tag/station-fixed-speed) | Run revision |
|---|---|---|
| A1 | [hook-a-ed26ce064f5b](https://github.com/xeroxandrew/o-ring/releases/download/station-fixed-speed/hook-a-ed26ce064f5b.mp4) | [`b15f536`](https://github.com/xeroxandrew/o-ring/commit/b15f536448a5beb5158cdfc267526939d13badc5) |
| A2 | [hook-a-bf5156882a14](https://github.com/xeroxandrew/o-ring/releases/download/station-fixed-speed/hook-a-bf5156882a14.mp4) | [`13ceb25`](https://github.com/xeroxandrew/o-ring/commit/13ceb2538bdf9fc5f6199533170d8bcd39afc015) |
| B1 | [hook-b-2f82c602407a](https://github.com/xeroxandrew/o-ring/releases/download/station-fixed-speed/hook-b-2f82c602407a.mp4) | [`608b1ae`](https://github.com/xeroxandrew/o-ring/commit/608b1ae676d9e8a984ce57feec223c85a931075c) |

## Replan clearance

**Both arms stayed clear through 16 commands on A1, A2 and B1.** All four pads stayed loaded for the last 150 ms or longer. Repeating the first π0.5 prediction at every request also passed on all three starts. These results establish that the [controller](src/simulation/handoff_guards.h) can seat the tools here. They leave the benefit of fresh feedback unresolved.

| Start | Minimum clearance, left / right (µm) | Peak overlap (µm) | Four pads loaded to end (ms) | Matched script (ms) |
|---|---:|---:|---:|---:|
| A1 | 33.533 / 56.611 | 0.431 | 156.170 | 152.385 |
| A2 | 57.929 / 48.417 | 0.471 | 153.291 | 153.075 |
| B1 | 21.506 / 48.396 | 0.677 | 150.889 | 152.395 |

We reused the [three validation starts](#live-bounded-replans) from [#53](https://github.com/xeroxandrew/o-ring/issues/53). A1 and A2 use seeds 1007 and 1008 with the 49-update adapter. B1 uses seed 2007 with the one-update adapter. The simulation used 96 aligned nodes, 0.390625 µs steps, the progressive floor and the original guards, including the 5 µm overlap limit. Clearance includes the blade bend allowance. [C++](src/simulation/policy.cpp) counts uninterrupted intervals where every indicated pad exceeds 0.1 µN at every accepted solve. A rejected solve contributes no time.

### Why the handoff stopped

We replayed the three available replies per start. The first four commands matched the original run. At each subsequent request we independently switched off the stride bound and the carry of the two arm targets used by the preceding spline. Clip predictions stayed fixed. The original stops reproduced exactly. Removing either constraint made every start stop sooner.

| Start | Both (ms) | Stride only (ms) | Carry only (ms) | Neither (ms) |
|---|---:|---:|---:|---:|
| A1 | 380.875 | 287.605 | 182.004 | 148.977 |
| A2 | 311.645 | 295.263 | 198.820 | 154.955 |
| B1 | 393.076 | 335.033 | 187.117 | 150.957 |

A2 hit the left outer slide limit with stride alone and the right inner limit with carry alone. All other stops came from plate clearance. Despite the [groups of loaded samples on A1](#what-changed-after-the-first-prediction), its longest uninterrupted interval with both left pads loaded was only 0.702 ms.

A per-step bound still allows drift to accumulate. Keeping the carry and limiting drift about the initial line cleared 400 ms on every recorded start. The worst margin was 68.582 µm with a narrow tube around the line and 74.955 µm with motion along the line. We tried the latter with fresh B1 feedback. At frame 12 the right clip request jumped from about 47% to 98% of full opening. Right clearance ran out at 404.289 ms.

Replaying that fourth reply with only the first two right clip requests carried over delayed the stop to 460.206 ms. Capping the right request at 280 µm cleared 533.33125 ms with or without carry on that clip. None of these four controls kept all pads loaded for more than 0.327 ms at a time. Extending the approach to the calibrated depth with both clips capped still ended without four-pad contact on B1. Closing the clips after reaching depth gave 156.036 ms of contact on the same replies.

### What the model controlled

The first two scripted arm targets set each arm’s direction and stride in joint space. The controller projects model requests along that direction and limits the advance to 1.70–1.85 strides per target. It holds at 17.73 strides, a commanded position calibrated from the scripted approach. Each clip opens within a prescribed range, then closes over two intervals after its arm reaches depth. The controller uses no later scripted targets.

With fixed kernels, π0.5 received three current views and joint state at frames 0, 4, 8 and 12. Simulation paused for inference. Both arms reached the commanded seat at target 11, counting from zero. **The frame-12 reply had no effect on the last four commands.** The prior targets already determined the hold and closure.

| Start | Commands changed by fresh replies (of 16) | Repeated first reply, four pads (ms) | 144 nodes, minimum clearance (µm) | 144 nodes, four pads (ms) |
|---|---:|---:|---:|---:|
| A1 | 9 | 139.968 | 33.528 | 156.130 |
| A2 | 6 | 156.690 | 48.420 | 153.375 |
| B1 | 9 | 156.036 | 21.503 | 150.862 |

Each count compares executed 14-channel targets with the first prediction repeated on 96 nodes. Durations end at the last solve. The 144-node check replayed the exact live commands without new inference. The minimum clearance changed by less than 0.005 µm and final four-pad duration by less than 0.084 ms. Force convergence, lift and new placements remain untested here. The [fixed-speed comparison](#fixed-speed-approach) removes all model input.

### Replan recordings

All 42 runs matched an independent C++ replay. Each of the 13 builds passed 19 native tests. The links pair the [GitHub recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-replan-clearance) with the commits used for each run. [Commands and inputs](docs/cloud.md#replan-clearance).

| Comparison | Plate A | Plate B |
|---|---|---|
| Carry and stride, first start | [hook-a-7164d26ae054](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-a-7164d26ae054.mp4) [`2f209c0`](https://github.com/xeroxandrew/o-ring/commit/2f209c04e7ff67578389facd2afe16e8616b4caf) | [hook-b-c105c1b0535f](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-b-c105c1b0535f.mp4) [`0edc9b9`](https://github.com/xeroxandrew/o-ring/commit/0edc9b95eb334728ad92fb92f42621c0fe3938a6) |
| Carry and stride, second start | [hook-a-e9c8d4eeeecf](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-a-e9c8d4eeeecf.mp4) [`6b007ac`](https://github.com/xeroxandrew/o-ring/commit/6b007ac305c950ea9d75706f9ad27ea006b614da) | — |
| Axis and tube | [hook-a-76df1239601c](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-a-76df1239601c.mp4) [`eb15a3c`](https://github.com/xeroxandrew/o-ring/commit/eb15a3ca8527c95395c065461fbdd5034ba6019e) | [hook-b-76bedff0fadd](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-b-76bedff0fadd.mp4) [`f438d35`](https://github.com/xeroxandrew/o-ring/commit/f438d35ac89a4b215cd037c2acc7e7d68979d882) |
| Live axis | — | [hook-b-f490e9911a77](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-b-f490e9911a77.mp4) [`be9cb88`](https://github.com/xeroxandrew/o-ring/commit/be9cb88c518bb29529e2f11f0e215acfcfa700b7) |
| Right clip at frame 12 | — | [hook-b-007ca305df07](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-b-007ca305df07.mp4) [`2f462d3`](https://github.com/xeroxandrew/o-ring/commit/2f462d3588ae1f85301deccba7a820df3ef7855e) |
| Depth and grip | [hook-a-453695673679](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-a-453695673679.mp4) [`2593ce9`](https://github.com/xeroxandrew/o-ring/commit/2593ce94d743147f6d1a5c364178aae5a615fcf2) | [hook-b-480c023ef223](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-b-480c023ef223.mp4) [`9ea38ac`](https://github.com/xeroxandrew/o-ring/commit/9ea38ac2f9c159cd5cb9693a04a97ef20a531baa) |
| Live seating | [hook-a-764e6b543163](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-a-764e6b543163.mp4) [`712912e`](https://github.com/xeroxandrew/o-ring/commit/712912e2aa3ca75be3cb092709cc8494b9d505b2) | [hook-b-167c3ba53b87](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-b-167c3ba53b87.mp4) [`fa39f36`](https://github.com/xeroxandrew/o-ring/commit/fa39f361a086d768ec6ff33919eb2957f5b03f89) |
| Mesh and repeated reply | [hook-a-3b4a0c9dfffe](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-a-3b4a0c9dfffe.mp4) [`a8c6d4e`](https://github.com/xeroxandrew/o-ring/commit/a8c6d4ecb0860221da5cf1a194ff8db1d057ec73) | [hook-b-d5cdaa33644c](https://github.com/xeroxandrew/o-ring/releases/download/station-replan-clearance/hook-b-d5cdaa33644c.mp4) [`41aaa68`](https://github.com/xeroxandrew/o-ring/commit/41aaa680848e945d5bcaa5fe938eec587f9804c1) |

## Live bounded replans

**All three bounded handoffs reached two live replans. All three ran out of plate clearance before the third.** A1 briefly engaged the ring. Only the three scripts finished 16 commands with both left pads still loaded.

| Start | Original handoff | Bounded handoff | Bounded peak overlap | Script |
|---|---|---|---:|---|
| A1 | Left inner slide at 88.321 ms | Right clearance at 380.875 ms | 0.798 µm | 16 commands |
| A2 | 16 commands, no engagement | Left clearance at 311.645 ms | 0.993 µm | 16 commands |
| B1 | Left clearance at 47.593 ms | Right clearance at 393.076 ms | 1.384 µm | 16 commands |

We used the same three validation starts that informed the [first handoff limit](#handoff-guards). A1 and A2 use the 49-update adapter. B1 uses the one-update adapter. All nine runs use 96 aligned nodes, 0.390625 µs steps, the progressive floor and the 5 µm overlap guard. The simulation waits for each prediction. Sixteen commands cover 533.33125 ms.

### What changed after the first prediction

Both handoffs start with two scripted arm targets. The [bounded controller](src/simulation/preview.h) keeps the two arm targets that the preceding spline already used and bounds the next 14 relative to the original stride. Each request uses fresh camera views and joint state. Both clips take the new predictions immediately. On each bounded run, the limiter changed all 84 new arm targets across the three replies, including unused previews.

The pad midpoints moved farther from the script at each replan. Distances below are left / right in mm, measured at the same solve as the script. The final comparison uses the last shared sample before the guard.

| Start | Frame 4 at 133.331 ms | Frame 8 at 266.669 ms | Last shared sample | Time |
|---|---:|---:|---:|---:|
| A1 | 0.210 / 0.289 | 0.591 / 0.792 | 0.716 / 1.126 | 380.669 ms |
| A2 | 0.383 / 0.498 | 0.924 / 0.971 | 1.117 / 1.127 | 311.000 ms |
| B1 | 0.292 / 0.285 | 0.661 / 0.702 | 0.882 / 0.994 | 392.669 ms |

On A1, both left pads carried load in samples from 214 to 266.669 ms and again from 328 to 333 ms. The heel was unloaded at the stop. Neither A2 nor B1 loaded both left pads together. The original A2 handoff reached the end without engaging and finished 27.4 mm and 54.2 mm from the scripted left and right tool mounts.

### Which tool stopped

At each bounded stop the swept shaft clearance fell just below the blade bend allowance. The rigid contact guard never fired. These are terminal guard values. The shaft bound covers all tracked parts except the terminal sphere.

| Start | Solve | Arm | Tip clearance (µm) | Shaft clearance (µm) | Bend allowance (µm) |
|---|---:|---|---:|---:|---:|
| A1 | 975,040 | Right | 240.581 | 0.455864 | 0.456370 |
| A2 | 797,811 | Left | 405.941 | 1.238828 | 1.239395 |
| B1 | 1,006,275 | Right | 296.614 | 1.112965 | 1.113320 |

The comparison changes both the stride limit and how the controller carries targets across replans. The [follow-up](#replan-clearance) separates their effects and measures continuous pad loading.

[Plate A](https://github.com/xeroxandrew/o-ring/releases/download/station-bounded-replans/hook-a-5aca65bd141d.mp4) on [a1cc351](https://github.com/xeroxandrew/o-ring/commit/a1cc351adf77c30ac3db65db93226887e253f3f1) · [Plate B](https://github.com/xeroxandrew/o-ring/releases/download/station-bounded-replans/hook-b-b5a19f6f7ee5.mp4) on [03df3c6](https://github.com/xeroxandrew/o-ring/commit/03df3c690bb7af2d29df1e0e581e1e9273b1b492) · [Protocol and commands](docs/cloud.md#live-bounded-replans)

All nine C++ replays matched over 8,588,379 solves before repeats. Both builds passed 19 native tests. The first prediction and opening state traces matched the recorded controls through four commands or the earlier guard. The first B worker was preempted and returned no measurements. The retry and A used concurrent replay and a shared launch deadline.

## Handoff guards

**Bounding motion on both arms brought all 24 replays to the first replan at 133.33125 ms.** None engaged the ring. The check ends before the next prediction. It covers three validation starts across eight grids each.

The [C++ controller](src/simulation/handoff_guards.h) keeps the original two scripted arm targets and both predicted clip channels. It continues each arm’s initial change in joint angles and limits the model’s correction to half the length of that change. Each arm has its own limit. The [progressive floor](#handoff-impulse-and-floor-response), 5 µm overlap guard and slide limits stay fixed.

| Start | Reached replan | Minimum clearance across both tools (µm) | Peak left inner slide position (µm) | Maximum overlap (µm) |
|---|---:|---:|---:|---:|
| A1 | 8/8 | 266.220 | 113.450 | 0.778 |
| A2 | 8/8 | 205.922 | 6.773 | 1.229 |
| B1 | 8/8 | 277.286 | 15.901 | 0.310 |

### Which commands triggered the stops

At 192 aligned nodes and 0.390625 µs, the original handoff reproduced all three [progressive floor](#handoff-impulse-and-floor-response) outcomes and state hashes. A1 and A2 use the 49-update adapter. B1 uses the one-update adapter. Each substitution changes the selected channels before interpolation.

| Start | Original handoff | Scripted clips only | Scripted arms only | Full script |
|---|---|---|---|---|
| A1 | Left inner limit at 88.3715 ms | Same limit at 88.1012 ms | Replan | Replan |
| A2 | Replan | Replan | Replan | Replan |
| B1 | Left clearance at 47.5930 ms | Same guard at 43.0980 ms | Replan | Replan |

**A1, solve 226,231.** The left inner slide moved from 409.996 to 410.020 µm across the 410 µm limit. The opening command was only 0.2994% of full stroke. With both arms following the script and the same clip command, heel load and slide speed fell sharply at that solve.

| A1 at 88.3715 ms | Slide (µm) | Speed (mm/s) | Heel load (mN) | Inner blade bend (µm) |
|---|---:|---:|---:|---:|
| Handoff | 410.020 | +61.08 | 122.91 | 19.33 |
| Scripted arms | 74.980 | +1.95 | 7.66 | 2.77 |
| Full script | 279.993 | <0.001 | 0 | <0.001 |

**B1, solve 121,838.** The swept tip minimum was 301.401 µm. The shaft minimum was 1.175 µm. Subtracting the 1.195 µm allowance for peak blade bend exhausted the margin by 0.0195 µm. The scripted arms left 292.006 µm at that solve and the full script left 62.548 µm. The simulator recorded no rigid strike. The shaft bound covers all tracked parts other than the terminal sphere.

The clips-only controls stopped before either original guard. At their last shared samples, scripted clips increased A1 slide travel from 391.68 to 408.51 µm (solve 225,457) and cut B1’s left clearance from 217.17 to 2.54 µm (solve 110,161).

### Why limit both arms

Halving the left arm displacement delayed the A1 slide stop to 96.921 ms. At 1/4, 1/8 and 1/16, clearance ran out instead. None of those gains cleared B1. Scripting only the left arm kept 290.028 µm of left clearance on B1, but the **right** margin reached zero at 62.639 ms.

We compared two ways to limit both arms. The step limit caps the distance each arm can move toward the prediction. The tangent limit caps how far the prediction can steer the arm away from its incoming motion. Both reached the first replan on all three starts.

We chose the tangent limit because it brought the left pads closer to the script on all three starts. The table compares pad midpoints at the start of the last solve on 192 aligned nodes. These are the same starts used to choose the rule.

| Distance to script (mm) | A1 | A2 | B1 |
|---|---:|---:|---:|
| Step limit | 0.447 | 0.849 | 0.628 |
| Tangent limit | 0.210 | 0.383 | 0.292 |

### Replays

| Recording | Build | Trials |
|---|---|---:|
| [Arm and clip swaps](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-guards/hook-ab-96273fd0432e.mp4) | [4d9d8a4](https://github.com/xeroxandrew/o-ring/commit/4d9d8a467928218a9180b1dd9ca366f585e5f9dd) | 12 |
| [Left arm only](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-guards/hook-ab-b34b196e6c20.mp4) | [84841ce](https://github.com/xeroxandrew/o-ring/commit/84841ce4bf4d5f7b55986f9ef936313a179c68c1) | 15 |
| [Two arm limits](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-guards/hook-ab-fecbfcd87dea.mp4) | [fa6b799](https://github.com/xeroxandrew/o-ring/commit/fa6b799e4904b2b8165f8ba623797626ffa2a718) | 6 |
| [192 nodes](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-guards/hook-ab-940234460b43.mp4) | [f3904a3](https://github.com/xeroxandrew/o-ring/commit/f3904a347f130c49f730e938b83b8b37a693be79) | 12 |
| [96 and 144 nodes](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-guards/hook-ab-e46a8ba37185.mp4) | [a9cfe2b](https://github.com/xeroxandrew/o-ring/commit/a9cfe2b52a015d996d92832d6198a6f614d73ac5) | 12 |

All 57 trials replayed exactly, with 16,718,011 solves before repeats. Each worker passed 19 native tests. In the two refinement runs, the limiter saw only the recorded handoff. The three shared runs reproduced the earlier target and state hashes. Peak loads still depend on the mesh and timestep. The [live comparison](#live-bounded-replans) continues from those observations.

[Protocol and commands](docs/cloud.md#handoff-guards) · [Issue #50](https://github.com/xeroxandrew/o-ring/issues/50)

## Handoff impulse and floor response

**The A1 ring stays below the 5 µm overlap limit on all eight grids. The left inner slide reaches its upper stop next.** The 24 corrected replays use the [same three predictions](#handoff-contact-refinement) and the same floor response on both plates. Each start has two alignments on 96, 144 and 192 nodes at 0.390625 µs, plus both alignments on 192 nodes at 0.78125 µs.

| Start | Loaded pad | Outcome | End (ms) | Largest floor overlap (µm) | Largest overlap anywhere (µm) |
|---|---|---|---:|---:|---:|
| A1 | Left heel | Inner slide at upper limit | 88.295–88.392 | 1.829 | 2.026 |
| A2 | Left terminal | Reached first replan | 133.331 | 0.048 | 1.129 |
| B1 | Left terminal | Left clearance exhausted | 47.592–47.593 | 0.047 | 1.387 |

### Why change the floor

At 192 aligned nodes and 0.390625 µs, A1 reached 5.000 µm of floor penetration and just 0.299 µm at the tool. Shortening the floor time constant from 300 to 75, 26 or 13 µs exposed the same slide stop in each case. But a constant 26 µs response raised A2 pad impulse from 53.61 to 92.62 µN·s and B1 from 16.42 to 28.11 µN·s on that grid.

The [progressive floor](src/simulation/floor_response.h) keeps the original light-contact coefficients and increases impedance over the first 2 µm of penetration. A1 floor penetration fell to 1.803 µm on the same grid. The A2 and B1 pad impulses stayed within 0.12% of their original values on all four 192-node grids. This is a numerical correction for these handoff replays. The floor response still needs physical calibration. Historical benchmarks retain the original floor.

### Impulse through the force spikes

C++ integrates normal force on each pad and the floor on every solve. The table gives **pad / floor impulse in µN·s** over the same window for each start on 192 nodes. The other three pads each contributed zero. Floor impulse includes the ring’s weight.

| Start | Window (ms) | Aligned 0.78125 µs | Aligned 0.390625 µs | Shifted 0.78125 µs | Shifted 0.390625 µs |
|---|---:|---:|---:|---:|---:|
| A1 | 80–81.2 | 87.44 / 117.44 | 88.27 / 118.40 | 92.25 / 123.09 | 92.93 / 123.81 |
| A2 | 42–133.325 | 53.73 / 910.45 | 53.60 / 910.32 | 53.36 / 910.15 | 53.35 / 910.13 |
| B1 | 44–47.575 | 16.44 / 38.54 | 16.44 / 38.54 | 16.22 / 38.41 | 16.23 / 38.41 |

On A1, the aligned fine run measured 105.35 µN·s downward from the heel including friction, 11.77 µN·s downward from gravity and 118.40 µN·s upward from the floor. The heel’s vertical reaction differs from its normal component. In the millisecond before each window, the floor supported 9.81 mN across all 51 trials.

On B1 the aligned fine run peaked at 18.27 mN on edges 95 and 96. When edge 96 unloaded at 44.92422 ms the force fell by 9.70 mN in one solve. With the mesh shifted by half an edge, the peak was 9.71 mN while impulse changed by 1.26%. At the largest drops on aligned A1 and A2, edge 92 under the heel and edge 95 under the terminal respectively lost load. Jumps also occur with the same loaded edges. A switch alone does not explain every spike.

Halving the timestep at 192 nodes changed pad impulse by less than 1% on each alignment. **A1 impulse still depends on mesh resolution.** At the finer step the shifted mesh gives 132.22, 103.45 and 92.93 µN·s at 96, 144 and 192 nodes. Keep forces and impulses out of the training targets. The [arm correction](#handoff-guards) addresses the two remaining stops. These replays end before a new prediction.

| Recording | Build | Trials |
|---|---|---:|
| [Original floor and A1 sweep](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-impulse/hook-ab-0eaa5689a3f6.mp4) | [ca3d167](https://github.com/xeroxandrew/o-ring/commit/ca3d167b129f275084e72988c13ad79c92ca9710) | 15 |
| [Constant 26 µs floor](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-impulse/hook-ab-394dbd26234e.mp4) | [fca2209](https://github.com/xeroxandrew/o-ring/commit/fca2209de625fa261aa1e1cfd0cc1507b16ce7f5) | 12 |
| [Progressive floor](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-impulse/hook-ab-295b49091668.mp4) | [7c0ed29](https://github.com/xeroxandrew/o-ring/commit/7c0ed294606e58ba4bb2ccd3346a7d545895749c) | 24 |

All 51 trials replayed exactly in C++. Nine overlapping controls reproduced the states, event steps, peaks and guard results from [#46](https://github.com/xeroxandrew/o-ring/issues/46). The first passes covered 10,354,150 solves. Each build passed 19 native tests. [Protocol and commands](docs/cloud.md#handoff-impulse) · [Issue #48](https://github.com/xeroxandrew/o-ring/issues/48)

## Handoff contact refinement

**With the original floor, only A1 hits the 5 µm overlap limit.** On A2, the same commands reach the first replan. On B1, the left tool runs out of clearance. Each result holds in all 12 refined runs for that start. See the [floor correction](#handoff-impulse-and-floor-response) for the next guard. A2 made it through four commands, which says nothing about engagement or later replans. On B1 the conservative swept clearance reached zero. That alone does not establish a collision.

We replayed the three [original overlap stops](#overlap-on-the-transition-to-learned-motion) with the same π0.5 predictions, joint resets and camera times. Both the 6.25 and 3.125 µs steps produce three overlap stops. At 1.5625, 0.78125 and 0.390625 µs the outcomes agree across 96, 144 and 192 nodes. At the finest step they also hold after shifting each mesh by half an edge. The first 33.33125 ms always use 0.390625 µs steps.

| Start | Updates | First tool against ring | First contact (ms) | End (ms) | Maximum overlap (µm) |
|---|---:|---|---:|---:|---:|
| A1 | 49 | Left heel | 80.662–80.781 | 81.229–81.357 | 5.000–5.012 |
| A2 | 49 | Left terminal | 42.195–42.557 | 133.331 | 1.072–2.227 |
| B1 | 1 | Left terminal | 44.229–44.498 | 47.592–47.594 | 1.338–2.702 |

Ranges cover the 12 refined runs per start. All 42 runs first register a floor constraint at 0.390625 µs as the ring settles. On A1 the heel penetrates at most 0.715 µm across the refined runs. The ring trips the guard against the groove floor. The guard cuts off that measurement, so the similar terminal depths cannot establish depth convergence.

### Depth and load at matched times

On the aligned 192-node mesh, halving the last step from 0.78125 to 0.390625 µs shifts the A1 stop by 0.78 µs. A2 and B1 finish at exactly the same times. Compare depth and the largest individual pad force on each shared 25 µs tick from first tool contact to the earlier end. The peaks include every solve, even between those ticks.

| Start | Shared ticks | RMS depth difference (µm) | RMS pad difference (mN) | Peak pad at 0.78125 / 0.390625 µs (mN) |
|---|---:|---:|---:|---:|
| A1 | 23 | 0.009 | 12.653 | 201.00 / 201.61 |
| A2 | 3,647 | 0.038 | 0.259 | 10.78 / 7.57 |
| B1 | 135 | 0.138 | 0.517 | 10.51 / 18.27 |

**Peak loads remain sensitive to the grid.** At 0.390625 µs, changing from 144 to 192 aligned nodes gives RMS depth differences of 0.118, 0.020 and 0.054 µm for A1, A2 and B1, and pad differences of 30.18, 0.20 and 0.48 mN. Shifting the 192-node ring by half an edge drops the B1 peak from 18.27 to 9.71 mN. Its clearance stop moves by just 0.39 µs. Keep peak loads out of the training targets.

[Run the comparison](docs/cloud.md#handoff-contact-refinement) · [GitHub videos](https://github.com/xeroxandrew/o-ring/releases/tag/station-handoff-contact) · [Issue #46](https://github.com/xeroxandrew/o-ring/issues/46)

| Recording | Build | Trials |
|---|---|---:|
| [Original and finer steps](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-contact/hook-ab-b4cc95342606.mp4) | [46d6fba](https://github.com/xeroxandrew/o-ring/commit/46d6fbadc488de69e7783cae465a977f4968413a) | 6 |
| [96 nodes](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-contact/hook-ab-9c971830988d.mp4) | [49e422a](https://github.com/xeroxandrew/o-ring/commit/49e422af9a559487d33d2f73d960d1b0929bb6f3) | 9 |
| [144 nodes](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-contact/hook-ab-48a9314701e3.mp4) | [646855c](https://github.com/xeroxandrew/o-ring/commit/646855cae61ed6e18382853193de8bae855578b9) | 9 |
| [192 nodes](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-contact/hook-ab-de11811a5b6c.mp4) | [cb90484](https://github.com/xeroxandrew/o-ring/commit/cb90484b67f0455ae2ffca379e2d7426b0cbefcf) | 9 |
| [Half-edge shift](https://github.com/xeroxandrew/o-ring/releases/download/station-handoff-contact/hook-ab-262a1ea6772b.mp4) | [e2056bc](https://github.com/xeroxandrew/o-ring/commit/e2056bcb65449688d188f6a52217f79da423bcb6) | 9 |

The six reference prefixes reproduced the earlier commands and states through the first guard or frame four. All 42 trials replayed exactly in C++. The first passes recorded 7,044,566 solves and 139,915 samples including events. All five builds passed 19 native tests each. No controller, weights or guard thresholds changed.

## Two-target arm handoff

**The two scripted arm targets got all eight handoffs through the first interval. Only one finished 16 commands.** That run, A1 after one update, ended with the right tool 100.74 mm from the scripted path. Three of eight unmodified policy controls finished the interval. Neither adapter engaged the ring.

We used the same four validation placements as the [preview swaps](#arm-target-preview). Each policy control used the adapter throughout. The handoff changed only the first two targets for both arms. The model supplied both gripper commands throughout. A separate script reproduced the start of the verified deposit on each placement.

Target three can change the slope in the first interval. The tracker moves toward it from 33.33 ms and starts from it at 66.67 ms. If still running, the policy takes fresh images and joint states at 133.33, 266.67 and 400 ms. The reset prediction does not count as a replan.

| Start | Updates | Policy control (ms) | Two scripted targets (ms) | Handoff replans |
|---|---:|---|---|---:|
| A1 | 1 | Complete 533.33 | Complete 533.33 | 3 |
| A2 | 1 | Arms collide 143.62 | Arms collide 494.54 | 3 |
| B1 | 1 | Left clearance 18.62 | Invalid overlap 44.71 | 0 |
| B2 | 1 | Complete 533.33 | Left clearance 52.74 | 0 |
| A1 | 49 | Left slide 31.50 | Invalid overlap 81.38 | 0 |
| A2 | 49 | Complete 533.33 | Invalid overlap 42.73 | 0 |
| B1 | 49 | Rim strike 12.64 | Right clearance 48.86 | 0 |
| B2 | 49 | Rim strike 10.39 | Left blade hits island 41.64 | 0 |

On A2 with one update, the handoff delayed the collision by 351 ms. At its third replan the left and right tool midpoints were already 49.64 and 62.68 mm from the script. On B, all four handoffs stopped during interpolation toward the first learned target.

The six calls after reset in the original handoff runs took 182–217 ms each on the A100. The policy had 133 ms between calls in simulated time. Simulation pauses for inference. These timings exclude queueing and camera capture and do not establish real-time operation.

### Overlap on the transition to learned motion

The simulator stops when penetration reaches 5 µm. We repeated the three invalid handoffs and their matched controls on the same 96-node mesh. The first 85,328 solves stayed at 0.390625 µs. All three handoffs reproduced their first interval exactly. Only the subsequent steps changed, from 6.25 to 1.5625 µs. We kept all thresholds and camera times fixed.

| Start | Updates | Original peak overlap (µm) | Finer peak (µm) | Finer handoff |
|---|---:|---:|---:|---|
| A1 | 49 | 5.036 | 5.001 | Groove floor and ring exceed the limit at 81.32 ms |
| A2 | 49 | 5.019 | 2.219 | Three replans and 16 commands complete |
| B1 | 1 | 5.077 | 2.654 | Left clearance runs out at 47.59 ms |

The A2 handoff ended 27.93 mm from the script on the left and 52.02 mm on the right. Its unmodified control ended 30.61 and 60.39 mm away on the same grid. The B1 control lost left clearance at 18.62 ms on both grids. The A1 control reached the left outer slide limit at 31.50 ms on both grids.

On this first retry A1 remained numerically invalid. The other two outcomes changed with the timestep. The [contact refinement](#handoff-contact-refinement) examines these stops separately from the eight original comparisons.

All 29 traces, including seven script references, replayed exactly in C++. All three builds passed 19 native tests each. The original policy controls reproduced the prior validation states and calls through the cutoff. The retry preserved the original predictions at reset and every shared first-interval sample.

[Plate A](https://github.com/xeroxandrew/o-ring/releases/download/station-armhandoff/hook-a-6be77e412da8.mp4) · [3b37ad1](https://github.com/xeroxandrew/o-ring/commit/3b37ad1367920826e3725d301950b574d86d50f4) · [Plate B](https://github.com/xeroxandrew/o-ring/releases/download/station-armhandoff/hook-b-ec04c026202a.mp4) · [4534a82](https://github.com/xeroxandrew/o-ring/commit/4534a827dcef2cee8d41591b119c4718d855534c) · [Finer A/B steps](https://github.com/xeroxandrew/o-ring/releases/download/station-armhandoff/hook-ab-c86b31df1a35.mp4) · [388d9e6](https://github.com/xeroxandrew/o-ring/commit/388d9e602b3b764f1f265d7e7b9f682a3615e17e) · [Protocol](docs/cloud.md#two-target-arm-handoff)

### Contact samples before the first replan

The [original and finer recordings](#overlap-on-the-transition-to-learned-motion) have 200 µs path samples. At the timestamps shared by both recordings, each pair first shows a positive pad load at the same time. A1 has just three loaded samples before the original stop. A2 and B1 have two each.

| Start | Shared samples | First positive pad sample (ms) | Last shared time (ms) | Peak sampled pad load at 6.25 / 1.5625 µs (mN) |
|---|---:|---:|---:|---:|
| A1 | 409 | 80.86875 | 81.26875 | 179.806 / 184.969 |
| A2 | 215 | 42.33125 | 42.53125 | 6.159 / 6.107 |
| B1 | 225 | 44.33125 | 44.53125 | 7.424 / 7.375 |

These are maxima over shared timestamps only. The [contact refinement](#handoff-contact-refinement) captures the missing depth and force measurements between those samples.

## Arm target preview

**Only the two combinations with scripted first and second arm targets cleared the first 33.331 ms on all four validation starts with both adapters.** We could leave the third target and both grippers under model control. With the continued adapter that left at least 71.29 µm of swept clearance.

The [tracker](src/robotics/policy.h) interpolates from the first target to the second. The third can change the slope at the second. Each digit selects both arms at one target, in order. `1` uses the model and `0` uses the script. Gripper commands stay fixed at each adapter's own predictions. The separate fully scripted control matched a verified deposit on each start.

The counts show how many of four starts reached the next command. The last four columns use the 49-update adapter. Distances are RMS deviations of the fixed tool midpoints from the script over 51 common times per start through 10 ms. B entries show the first stop in ms. Left and right identify the side that lost clearance. Every rim strike involved the right outer blade.

| Targets | 1 update | 49 updates | Left (µm) | Right (µm) | B1 | B2 |
|---|---:|---:|---:|---:|---|---|
| `000` | 4 | 4 | 0.00 | 0.00 | Clear | Clear |
| `001` | 4 | 4 | 3.15 | 1.35 | Clear | Clear |
| `010` | 2 | 2 | 23.97 | 35.42 | Right 15.442 | Left 13.025 |
| `011` | 2 | 2 | 23.97 | 35.39 | Right 15.443 | Left 13.025 |
| `100` | 3 | 2 | 10.57 | 31.68 | Left 20.729 | Rim 10.460 |
| `101` | 3 | 3 | 11.02 | 31.93 | Clear | Rim 10.463 |
| `110` | 3 | 2 | 20.09 | 38.64 | Right 12.634 | Right 10.384 |
| `111` | 3 | 1 | 19.50 | 38.44 | Rim 12.644 | Rim 10.389 |

- **A1.** Only `111` with the continued adapter reached the upper limit of the left outer slide at 31.502 ms. Replacing any one target prevented that stop within this interval.
- **A2.** All combinations cleared the interval. This test ends too early to explain the [later collision](#where-the-continued-policy-stopped).
- **B1 and B2.** With the continued adapter, the first target alone (`100`) and the previews alone (`011`) each caused stops on both starts. Replacing only the second target (`101`) cleared B1. Replacing only the third (`110`) tripped the right clearance guard on B2 just 5.47 µs before the original strike.

The effects depend on the other two targets. Switching sources can also change the slope between them. These swaps use the successful script for each placement. They measure the first interval only. The [handoff test](#two-target-arm-handoff) follows the model through three scheduled replans.

All 64 swaps and four reference traces replayed exactly in C++. The eight model-only runs reproduced their original histories through the cutoff. Both fixed-kernel builds passed all 19 native tests.

[Plate A](https://github.com/xeroxandrew/o-ring/releases/download/station-preview/hook-a-cdb329a57088.mp4) · [420db43](https://github.com/xeroxandrew/o-ring/commit/420db4313ba1dde7e1391716a8ee5eb7ee5e149c) · [Plate B](https://github.com/xeroxandrew/o-ring/releases/download/station-preview/hook-b-c6e218ff3c9e.mp4) · [885fdcf](https://github.com/xeroxandrew/o-ring/commit/885fdcf9098a57a4ea0e74f2abe97b8aa4f57e44) · [Protocol](docs/cloud.md#arm-target-preview)

## Arm trajectories

**Across the first 10 ms, the continued adapter placed the right tool farther from the scripted path on all four starts.** Right-arm RMS distance rose from 28.38 to 38.44 µm across the four starts. Left-arm distance fell from 21.01 to 19.50 µm overall but increased on A1.

We chose 10 ms because the earliest stop was at 10.389 ms. Each entry is the root mean square of the 3D distances from the scripted jaw midpoint at 51 common times, every 200 µs including reset. The site is fixed to the tool. It measures arm motion separately from the opening and flex of the blades.

| Start | Left, 1 update (µm) | Left, 49 updates (µm) | Right, 1 update (µm) | Right, 49 updates (µm) |
|---|---:|---:|---:|---:|
| A1 | 14.25 | 22.65 | 35.42 | 47.41 |
| A2 | 25.32 | 23.65 | 23.97 | 35.38 |
| B1 | 25.32 | 15.26 | 10.27 | 32.63 |
| B2 | 16.75 | 14.66 | 35.88 | 36.69 |

The first target was closer to the script on seven of eight arm and start combinations, measured by RMS error over the six joint angles. The exception was the right arm on A1. A single target misses the tracker's use of later knots in the same prediction.

### Where the continued policy stopped

- **A1.** At the 31.502 ms slide stop the left midpoint was 1.012 mm inward and 0.253 mm higher than the script. The outer tip was 0.762 mm inward. The left slide still hit its limit with the earlier clip commands in the [command swaps](#clip-slide-isolation).
- **B1 and B2.** At the rim strikes the right midpoint was 166 and 91 µm farther outward and 49 and 26 µm lower. The outer tip was 304 and 315 µm farther outward. The script still had 305 and 316 µm of right-side swept clearance at those solves. Switching only the right clip in the earlier experiment replaced the strikes with clearance stops.
- **A2.** By the first replan the right midpoint was already 25.65 mm from the script. At the 997.48 ms tool collision it was 91.33 mm away, including 86.94 mm of excess height. The left midpoint was 46.03 mm away. The paths diverged well before contact. This comparison cannot assign the collision to one command.

| A2 replan (ms) | Left midpoint error (mm) | Right midpoint error (mm) |
|---:|---:|---:|
| 133.33 | 14.30 | 25.65 |
| 266.67 | 20.17 | 39.47 |
| 400.00 | 21.23 | 52.68 |
| 533.33 | 23.68 | 64.95 |
| 666.67 | 19.44 | 76.74 |
| 800.00 | 15.16 | 81.26 |
| 933.33 | 34.54 | 89.23 |

The four scripts had completed 4.7 s deposits. We replayed each through the command containing the later learned stop and matched the archived states exactly. All eight fixed-kernel policy runs reproduced their original calls and trajectories. All twelve C++ traces replayed exactly. These are four validation starts. A longer run can accumulate more error before it stops.

Plate A [hook-a-e4c96f4ed9e3](https://github.com/xeroxandrew/o-ring/releases/download/station-paths/hook-a-e4c96f4ed9e3.mp4) on [335cc3f](https://github.com/xeroxandrew/o-ring/commit/335cc3fc865fe709cd21a655ab7929d08559b70e) · Plate B [hook-b-2e157096e68f](https://github.com/xeroxandrew/o-ring/releases/download/station-paths/hook-b-2e157096e68f.mp4) on [3388684](https://github.com/xeroxandrew/o-ring/commit/33886842f22ed9df8e475405af85053d8e610ac5) · [Run the comparison](docs/cloud.md#arm-trajectories)

The first A run on [515c9ef](https://github.com/xeroxandrew/o-ring/commit/515c9ef4f1333cd8a976de9bf3764bb63a46bc35) saved its measurements but failed to return the video. The retry used a lower video bitrate. All 6,456 A samples and all guard outcomes matched. We counted A once.

## Clip slide isolation

**Arm commands determined whether A1 hit the slide limit. On B, changing the right clip command changed which guard stopped the approach.** All eight combinations stopped early on B1.

We [swapped commands in C++](src/simulation/slides.h) between the one-step and 49-update adapters. Read the three digits as arms, left clip and right clip. Each `0` selects the one-step adapter and each `1` selects the continued adapter. Each swap includes all 16 predicted targets so the tracker sees the matching preview.

| Sources | A1 | A2 | B1 | B2 |
|---|---|---|---|---|
| `000` | Replan | Replan | Clearance 18.617 | Replan |
| `001` | Replan | Replan | Rim 17.610 | Clearance 14.929 |
| `010` | Replan | Replan | Clearance 14.834 | Replan |
| `011` | Replan | Replan | Clearance 14.834 | Clearance 14.929 |
| `100` | Slide 31.457 | Replan | Clearance 16.240 | Clearance 17.800 |
| `101` | Slide 31.457 | Replan | Rim 12.644 | Rim 10.389 |
| `110` | Slide 31.502 | Replan | Clearance 16.240 | Clearance 17.800 |
| `111` | Slide 31.502 | Replan | Rim 12.644 | Rim 10.389 |

Times are milliseconds from reset. Replan means the trial reached 133.331 ms and stopped before the next inference call. Slide means the left outer slide reached its upper bound. Rim means the right outer blade hit the rim. Clearance means the measured plate gap reached zero or below. Only the first stop is observable.

- **A1.** With continued arm commands, all four combinations stopped at the 410 µm bound. With one-step arm commands, the left outer slide stayed below 39 µm. In `111` the outer slide reached 410.00 µm while the inner slide was at 7.38 µm. Both received the same opening reference, which stayed below 1.86% of full travel. The left tip carried load while the heel remained unloaded in the samples.
- **A2.** All eight combinations reached the boundary. The continued live rollout collided at 997.48 ms, after seven replans. This test does not isolate the cause of that later collision.
- **B1 and B2.** Switching only the right clip from `111` to `110` replaced both strikes with clearance stops. At those stops the right inner slide had moved 261.11 and 178.78 µm respectively. Changing only the left clip to `101` left both strike times unchanged. On B2 only the combinations with one-step arms and a one-step right clip reached the boundary.

The eight live runs reproduced their previous inference calls and state histories with fixed kernels. All eight unchanged prefixes matched the live traces. All 40 trials replayed exactly from reset. The 32 short trials use four validation starts and do not measure extraction success. Both adapters, the controller and the physical limits stayed fixed. [Reproduce the comparison](docs/cloud.md#clip-slide-isolation).

[A video](https://github.com/xeroxandrew/o-ring/releases/download/station-slides/hook-a-0b9b33ad69ca.mp4) · [7d0c339](https://github.com/xeroxandrew/o-ring/commit/7d0c339f2189af4fc3ff50c3223b0b3e9f1c76e9) · [B video](https://github.com/xeroxandrew/o-ring/releases/download/station-slides/hook-b-541e41533acb.mp4) · [d3b5495](https://github.com/xeroxandrew/o-ring/commit/d3b54950167773815ed1805094dba7d579756c59)

## Approach training

**After 48 more LoRA updates, the model still failed to engage the ring on all four validation starts.** Training loss fell 85.3% on the approach windows. Three attempts stopped before the model could use a second observation. Only A2 reached a replan. Three starts reached that point with the [one-step adapter](#paired-validation).

| Start | Pretrained | One step | Continued | Continued calls |
|---|---|---|---|---:|
| A1 | Slide limit at 1881.62 ms | Tool collision at 651.31 ms | Slide limit at 31.50 ms | 1 |
| A2 | Tool collision at 140.13 ms | Tool collision at 143.62 ms | Tool collision at 997.48 ms | 8 |
| B1 | Plate clearance at 18.56 ms | Plate clearance at 18.62 ms | Blade hit rim at 12.64 ms | 1 |
| B2 | Tool collision at 1491.36 ms | Tool collision at 1495.70 ms | Blade hit rim at 10.39 ms | 1 |

Times are simulated. On both B starts the right outer blade hit the rim before either picker pad registered load. The first right clip target increased from 4.1–4.5% of full opening with the one-step adapter to 48.4–67.5% after continued training. The arm targets also changed. The [command swaps](#clip-slide-isolation) separate these effects.

On A1 the peak pad load reached 40.54 mN without simultaneous tip and heel engagement. The [guard](src/physics/policy.h) checks the slides separately, but the [joint observation](src/robotics/policy.h) reports their average. The original trace could not identify which slide reached its limit. On A2 the arms ran longer and still collided with all 128 groove probes occupied.

Both policies used the [demonstration tracker](#guarded-command-replay) and fixed kernels. The first observations matched the pilot, and the noise draws matched for each pair. All four pretrained trajectories matched the earlier comparison exactly. C++ replayed all eight scored attempts exactly from reset. All 128 groove probes were occupied at every stop. No numerical guard fired. The interrupted B job contributed no score. The test placements and plate C remain sealed.

Median warm inference took 204 ms for the pretrained model (28 calls) and 205 ms for the continued adapter (9 calls). All 37 warm calls exceeded the 133 ms between replans. Simulation paused during inference.

### Training measurements

The [one-step checkpoint](#action-expert-lora) reproduced the original ten predictions. It contained the LoRA weights without Adam state. We initialized Adam once and kept its state for 48 updates over [120 overlapping approach windows](docs/data.md#approach-windows) from the same ten demonstrations. The base weights stayed frozen. All ten LoRA tensors changed.

| Training plate | Windows | One-step loss | Continued loss |
|---|---:|---:|---:|
| A | 60 | 0.08234 | 0.01267 |
| B | 60 | 0.09999 | 0.01420 |
| Both | 120 | 0.09117 | 0.01343 |

Loss fell on all 120 windows with the same noise and time draws before and after training. This batch differs from the first ten-window experiment. At frames 0, 4 and 8, we also sampled 16 commands per demonstration from each model. Each entry below is the mean absolute error against the scripted commands over 30 predictions. Clip openings use a scale from 0 to 1.

| Commands | Arm error (mrad), pretrained / one step / continued | Clip error, pretrained / one step / continued |
|---|---:|---:|
| First | 11.41 / 11.37 / 8.46 | 0.118 / 0.117 / 0.148 |
| First four | 12.31 / 12.25 / 9.02 | 0.283 / 0.283 / 0.170 |
| All 16 | 16.56 / 16.58 / 10.94 | 0.601 / 0.600 / 0.204 |

Across the four commands before replanning, mean arm error fell 26% and clip error fell 40% relative to the one-step adapter. Across the three observation times, mean clip error on the first command rose from 0.117 to 0.148. The maximum rose from 0.248 to 0.737. Both the immediate and fresh-worker reloads reproduced all 6,720 decoded values from the continued adapter.

[Watch A](https://github.com/xeroxandrew/o-ring/releases/download/station-approach/hook-a-8483d8aadc53.mp4) · [Watch B](https://github.com/xeroxandrew/o-ring/releases/download/station-approach/hook-b-fd3eb9dc6173.mp4) · Training, reload and A at [9248914](https://github.com/xeroxandrew/o-ring/commit/9248914f443ee6567eb40c98d1b12ab40fcc9256) · B at [34bbdc5](https://github.com/xeroxandrew/o-ring/commit/34bbdc5dab6298d71ab65f92a2703b3c6981e731) · [Run the comparison](docs/cloud.md#approach-training)

## Paired validation

**Neither π0.5 nor its one-step adapter engaged the ring on any of four held-out starts.** Both scored 0/4 with the baseline controller and 0/4 with the [demonstration tracker](#guarded-command-replay). The lower [training loss](#action-expert-lora) did not translate into a successful approach.

| Start | Controller | Pretrained stop | Time (ms) | Adapted stop | Time (ms) | Calls (base / adapted) |
|---|---|---|---:|---|---:|---:|
| A1 | hold | Tool collision | 654.06 | Tool collision | 629.66 | 5 / 5 |
| A2 | hold | Tool collision | 165.62 | Tool collision | 163.56 | 2 / 2 |
| B1 | hold | Plate clearance | 19.00 | Plate clearance | 19.40 | 1 / 1 |
| B2 | hold | Tool collision | 1277.12 | Tool collision | 951.09 | 10 / 8 |
| A1 | primed | Slide limit | 1881.62 | Tool collision | 651.31 | 15 / 5 |
| A2 | primed | Tool collision | 140.13 | Tool collision | 143.62 | 2 / 2 |
| B1 | primed | Plate clearance | 18.56 | Plate clearance | 18.62 | 1 / 1 |
| B2 | primed | Tool collision | 1491.36 | Tool collision | 1495.70 | 12 / 12 |

Times are simulated. Eleven attempts ended in contact between the two tools, four lost plate clearance and one reached a slide limit. Twelve attempts used feedback after the first prediction. On B1, all four stopped during the first command. Peak pad load there reached 62.53 mN, but the picker never loaded its tip and heel together. All 128 groove probes remained occupied in every trial. No numerical guard fired.

### What changed

The adapter changed the first target on every start. The largest absolute change among the twelve arm joints ranged from 1.70 to 2.14 mrad across starts. Each model reproduced its own first prediction byte for byte across the two controllers. The tracker changed the outcome on A1 for the pretrained model. No prediction sequence reached the stationary span that enables the tracker's final smoothing stage.

The pilot reserved two placements per plate. Start 1 uses a 17 µm shallow error and a +28 µm radial offset. Start 2 uses 25 µm and −15 µm. Each pair shared the initial images, joint state, prompt, preprocessing and noise draws. The initial observation matched the recorded pilot in every case. The [C++ simulator](src/simulation/policy.cpp) replayed all 16 attempts exactly from reset. These are four placements evaluated repeatedly. The final test placements and plate C remain sealed.

The simulator pauses during inference. With the first call for each model on each worker excluded, median inference took 205 ms for pretrained π0.5 (44 calls) and 211 ms for the adapter (32 calls). All 76 calls exceeded the 133 ms between replans. These timings include input processing and decoding on shared workers. Real-time control remains unverified.

### Side-by-side recordings

| Plate | Baseline hold | Source | Demonstration tracker | Source |
|---|---|---|---|---|
| A | [A1 and A2](https://github.com/xeroxandrew/o-ring/releases/download/station-validation/hook-a-31015963e7f6.mp4) | [c468004](https://github.com/xeroxandrew/o-ring/commit/c468004190e433758d3124777cb8c9841d4ff8e5) | [A1 and A2](https://github.com/xeroxandrew/o-ring/releases/download/station-validation/hook-a-588925cda77b.mp4) | [502233c](https://github.com/xeroxandrew/o-ring/commit/502233c8e8c0b8f34bb45e566bd96ab8b0651f3c) |
| B | [B1 and B2](https://github.com/xeroxandrew/o-ring/releases/download/station-validation/hook-b-7816d636259b.mp4) | [090f95b](https://github.com/xeroxandrew/o-ring/commit/090f95b8d2635a37cc9e533da8547ac270e5bfa3) | [B1 and B2](https://github.com/xeroxandrew/o-ring/releases/download/station-validation/hook-b-eb4cd4929ef3.mp4) | [cd37677](https://github.com/xeroxandrew/o-ring/commit/cd37677071f7a424a51b75deb58b27950c7892c0) |

[Run both controllers](docs/cloud.md#paired-validation) · [Read the traces](ARTIFACTS.md#open-a-private-report)

## Action expert LoRA

**One π0.5 update changed all ten predicted action chunks. A fresh worker reproduced every decoded target from the saved adapter.**

We drew one 16-action window from each of [ten scripted demonstrations](docs/data.md#ten-demonstrations). Both plates used the same five placements and frame offsets. We measured flow-matching loss on those same windows before and after the single Adam step, with identical noise and time draws.

| Plate | Windows | Mean loss before | Mean loss after | Decrease |
|---|---:|---:|---:|---:|
| A | 5 | 0.195055 | 0.192174 | 1.48% |
| B | 5 | 0.161660 | 0.153651 | 4.95% |
| Both | 10 | 0.178357 | 0.172913 | 3.05% |

Every example contributed a nonzero gradient and its measured loss fell. The gradient norm after averaging was 0.05336. The update norm was 0.32972. These losses describe the training batch. See [paired validation](#paired-validation) for closed-loop performance.

The rank-32 adapter started with its second factors at zero. Its initial predictions matched the [pretrained YAM checkpoint](https://huggingface.co/robocurve/pi0.5-yam/tree/ee17bb361e95eeba57853a2840480f5a1fc81a84) byte for byte. All five second-factor tensors changed. The first factors stayed fixed on this step, as expected with zero second factors. The hash of the frozen weights stayed unchanged.

The private checkpoint contains 22,118,400 adapter parameters. After saving it, the training process reloaded it and repeated inference. A second A100 worker started from the original weights, loaded the adapter and repeated inference without an update. Both reloads matched all 2,240 decoded values across ten windows, 16 actions and 14 channels, with GPU autotuning disabled.

[Source](https://github.com/xeroxandrew/o-ring/commit/620c604987e8dfe997e7a7d11083d53407e4b9bb) · [Run the check](docs/cloud.md#action-expert-lora) · [Scripted demonstration videos](https://github.com/xeroxandrew/o-ring/releases/tag/station-pilot)

## Demonstration pilot

**Twelve scripted deposits passed on A and B and qualified for training.** Eight more passed on separate placements. No policy ran during collection.

| Split | Placement pairs | A deposits | B deposits | Complete 16-action windows |
|---|---:|---:|---:|---:|
| Train | 6 | 6/6 | 6/6 | 1,512 |
| Validation | 2 | 2/2 | 2/2 | 504 |
| Test | 2 | 2/2 | 2/2 | 504 |

Each deposit passed twice, first under the native script and then with the recorded targets at 30 Hz. Across these 20 replays the minimum guard margin was 20.007 µm, peak pad load was 14.32 mN and maximum overlap was 3.246 µm. All 128 probes were clear at the end of each run.

The pinned LeRobot loader checked 141 frames per episode, including the three camera images at each frame. After freezing the split we reopened all 2,520 complete windows on the mounted volume and compared their state and 16 targets with the native trace. We found 20 unique full command sequences and 20 distinct RGB streams.

Adjacent windows share 15 actions. The left arm follows 20 distinct command sequences. The right arm repeats one sequence per plate across all splits. Both clips follow the same schedule in all 20 episodes. These data can check whether the training path works. They give little evidence about new tasks, materials or operator behavior. The [teleoperation check](docs/data.md#demonstration-pilot) used cube trajectories only. No human O-ring demonstrations entered the dataset.

### Delayed release

The first retry on A tried to withdraw in 100 ms. The script withdrew 7.839 mm and reached 6.498 mm of tracking error against a 0.15 mm limit. Its 30 Hz replay passed. We excluded this pair because the script failed.

Both branches now use the original 160 ms withdrawal. The images and measured state agree through frame 133, with load on all four pads. The 12 arm targets agree throughout. At frame 134 the clip targets first differ. Opening one tick late deposited the ring on both plates. Leaving the clips closed carried it back up. Both controls failed to score a deposit. All four runs stay outside training.

### Mixed physical variations

All eight [mixed cases](docs/data.md#demonstration-pilot) passed the native and replay checks. Minimum replay margin was 32.051 µm. Peak overlap reached 3.162 µm. The script used the calibrated base positions. These cases test small known changes and stay outside the training and evaluation splits.

### Pilot recordings

Each video shows the first native attempt in the named run. The held-out videos show the first validation case on each plate. All runs used fixed kernels. The worker repeated the first attempt without making a second video and matched the RGB, state and evaluator files byte for byte.

| Run | Plate | C++ source | Recording |
|---|---|---|---|
| Training | A | [4d474ad](https://github.com/xeroxandrew/o-ring/commit/4d474adb257f0ef06ce73ca82b88636359a9883a) | [hook-a-e9741182e6ab](https://github.com/xeroxandrew/o-ring/releases/download/station-pilot/hook-a-e9741182e6ab.mp4) |
| Training | B | [73ce42b](https://github.com/xeroxandrew/o-ring/commit/73ce42bc2b051729020d4b4dfcecd406e75248bc) | [hook-b-545d5321b6c2](https://github.com/xeroxandrew/o-ring/releases/download/station-pilot/hook-b-545d5321b6c2.mp4) |
| Held out | A | [ae4b45b](https://github.com/xeroxandrew/o-ring/commit/ae4b45bd6e1c8c2315731c462d792483b25d8170) | [hook-a-6b07d1bf8fc4](https://github.com/xeroxandrew/o-ring/releases/download/station-pilot/hook-a-6b07d1bf8fc4.mp4) |
| Held out | B | [ae2ee07](https://github.com/xeroxandrew/o-ring/commit/ae2ee07e8ce8880dcf820151bff4b51cdb26de83) | [hook-b-99bc037a917a](https://github.com/xeroxandrew/o-ring/releases/download/station-pilot/hook-b-99bc037a917a.mp4) |
| First retry, rejected | A | [bdb0d0c](https://github.com/xeroxandrew/o-ring/commit/bdb0d0cefb0a4443257c2be659910b2fea097fdb) | [hook-a-462e0ae92e7d](https://github.com/xeroxandrew/o-ring/releases/download/station-pilot/hook-a-462e0ae92e7d.mp4) |
| Delayed release | A | [c7000c2](https://github.com/xeroxandrew/o-ring/commit/c7000c295b4b37b573ba60463d5cff3f9fbcb096) | [hook-a-31e9bc331ac4](https://github.com/xeroxandrew/o-ring/releases/download/station-pilot/hook-a-31e9bc331ac4.mp4) |
| Delayed release | B | [546c6b6](https://github.com/xeroxandrew/o-ring/commit/546c6b6d28abcf4f76cc1ed25591979c8f7e1397) | [hook-b-5c149acdb9fd](https://github.com/xeroxandrew/o-ring/releases/download/station-pilot/hook-b-5c149acdb9fd.mp4) |
| Mixed variations | A | [840dadf](https://github.com/xeroxandrew/o-ring/commit/840dadf9755b173c81b47f87c154e087341f6843) | [hook-a-7d3b2bee16bc](https://github.com/xeroxandrew/o-ring/releases/download/station-pilot/hook-a-7d3b2bee16bc.mp4) |
| Mixed variations | B | [5c3f9b9](https://github.com/xeroxandrew/o-ring/commit/5c3f9b9941c5d514da4884fde3869dd82736d957) | [hook-b-57fc23440854](https://github.com/xeroxandrew/o-ring/releases/download/station-pilot/hook-b-57fc23440854.mp4) |

[Reproduce the split and readback](docs/cloud.md#demonstration-pilot) · [All attempts](https://github.com/xeroxandrew/o-ring/releases/tag/station-pilot)

## Outward clearance

**All 30 replays completed the deposit and left the 128 groove probes clear.** Each row is one physical placement at three integration steps. The first row on each plate repeats the [previous outward limit](#guarded-command-replay). Four new placements per plate vary shallow error and radial error near the rim.

Minimum guard margin in µm after the blade allowance

| Plate | Shallow / radial (µm) | 6.25 µs | 3.125 µs | 1.5625 µs | Last change |
|---|---|---:|---:|---:|---:|
| A | 35 / 50 | 0.9985 | 1.0053 | 1.0185 | 1.30% |
| A | 35 / 46 | 4.9906 | 5.0104 | 5.0149 | 0.09% |
| A | 33 / 49 | 2.0010 | 2.0088 | 2.0239 | 0.75% |
| A | 30 / 50 | 0.9846 | 0.9926 | 1.0042 | 1.16% |
| A | 18 / 48 | 2.9935 | 3.0023 | 3.0072 | 0.16% |
| B | 35 / 50 | 0.9685 | 0.9720 | 0.9841 | 1.24% |
| B | 35 / 46 | 4.9716 | 4.9914 | 4.9957 | 0.09% |
| B | 33 / 49 | 1.9859 | 1.9955 | 1.9987 | 0.16% |
| B | 30 / 50 | 0.9790 | 0.9834 | 0.9960 | 1.27% |
| B | 18 / 48 | 2.9984 | 3.0067 | 3.0101 | 0.11% |

The left shaft limited clearance in every replay. Its smallest swept distance and largest bending allowance can occur at different times. Their difference is a conservative lower bound. At the finest step the smallest bound was 0.9841 µm on B. This leaves little room for additional position error.

We required a complete guarded deposit at all three steps and less than 10% change in margin from the middle step to the finest, relative to the finest value. The largest change was 1.30%. Peak pad force changed by at most 0.67%. Contact overlap stayed below 3.307 µm against the 5 µm guard but changed by up to 38.79% in the last refinement. Treat penetration estimates as timestep sensitive.

The native sampler reproduced the original edge commands and reset exactly. Each baseline trace matched all 61 fields in all 141 original rows. Only the integration step changed within a placement. The 96-node mesh, timing of the 30 Hz commands, camera guard and 100 ms settling check stayed fixed. Each first interval used one sixteenth of the listed step. The finest original edge run matched its camera-free repeat on both plates.

[Run the comparison](docs/cloud.md#outward-clearance) · [Recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-outward)

| Run | Plate | C++ source | Recording |
|---|---|---|---|
| Finest outward step | A | [f9ed0f7](https://github.com/xeroxandrew/o-ring/commit/f9ed0f7eacf60d3f4d513dd4c5d4fca717efe820) | [hook-a-d832f08c007d](https://github.com/xeroxandrew/o-ring/releases/download/station-outward/hook-a-d832f08c007d.mp4) |
| Finest outward step | B | [a1ac8a3](https://github.com/xeroxandrew/o-ring/commit/a1ac8a301f40b5a127817c145f36775e654f37f9) | [hook-b-6a02b053dab9](https://github.com/xeroxandrew/o-ring/releases/download/station-outward/hook-b-6a02b053dab9.mp4) |

## Guarded command replay

**The same 30 Hz commands now deposit the ring in all eight placements.** On each plate the nominal repeat without rendering matched the filmed states, drive measurements and verdict exactly. Keeping the clips closed left the ring held. Skipping withdrawal left the tools over the ring. Both controls reached the tray on both plates and all four were rejected.

| Placement | A margin (µm) | B margin (µm) | A overlap (µm) | B overlap (µm) |
|---|---:|---:|---:|---:|
| `nominal` | 51.049 | 51.081 | 2.859 | 2.509 |
| `limit` | 51.048 | 51.046 | 1.999 | 1.785 |
| `edge` | 0.999 | 0.968 | 2.703 | 2.695 |
| `inward` | 27.388 | 27.379 | 3.283 | 2.701 |

Margin is the smallest tool clearance after the blade deflection allowance. Overlap is the largest contact penetration. The outward case on B passed with **0.968 µm** to spare. All eight finished 141 intervals in 4.7 s with zero occupied groove probes out of 128, no range clamp, overlap below 5 µm and at least 25.97 mm between camera housings. The guard requires more than 1 mm between housings. Each replay used 96 nodes, a 0.390625 µs first interval step and 6.25 µs steps thereafter.

### What changed during approach

| Nominal replay | Plate A | Plate B | A tip error (µm) | B tip error (µm) |
|---|---|---|---:|---:|
| Hold | plate clearance at 262.85 ms | rigid contact at 147.11 ms | 811.07 | 532.32 |
| Advance one frame | plate clearance at 229.51 ms | rigid contact at 113.78 ms | 676.05 | 395.96 |
| Cubic only | plate clearance at 245.99 ms | rigid contact at 129.89 ms | 770.30 | 381.94 |
| Compensate, softer left arm | plate clearance at 547.89 ms | plate clearance at 547.91 ms | 6.37 | 6.42 |
| Cubic to first hold, then quintic | Deposited | Deposited | 3.30 | 3.32 |

Tip error is the largest distance from the script at either tip over the first ten observation times or until the first stop, whichever came first. Over those samples the largest arm servo input difference fell from 3.778 to 0.554 mrad on A and from 3.779 to 0.554 mrad on B. The hold comparison reproduced the [original nominal stops](#first-stop-during-replay) exactly.

Moving the target forward one frame and interpolating the joint angles both failed on their own. On A, drive compensation with softer left-arm feedback carried the nominal approach through engagement but lost clearance during lift. Firmer feedback on both arms fixed nominal and shallow insertion. The outward case still lost clearance at 514.68 ms and the inward case touched the ring again after release. Smoothing from reset fixed the inward case but drove the outer blade into the rim at 76.44 ms on the outward case.

The final [C++ controller](src/simulation/policy.cpp) keeps cubic tracking through approach, compensates inertia and dry friction, and starts smoothing at the first stationary span. All twelve command sequences met that condition at frame 12 (400 ms). The change uses up to three future targets and no future observations. Collection now checks replay with this controller. The [pretrained baseline](#first-prediction-across-workers) still uses the original drive.

### Replay recordings

| Plate | Tracking | Deposits | Source | Nominal replay |
|---|---|---|---|---|
| A | soft | 0/4 | [b95a77a](https://github.com/xeroxandrew/o-ring/commit/b95a77a8bdb98649066338bd9309960e7f246233) | [hook-a-d78606104df9](https://github.com/xeroxandrew/o-ring/releases/download/station-tracking/hook-a-d78606104df9.mp4) |
| A | firm | 2/4 | [8a39814](https://github.com/xeroxandrew/o-ring/commit/8a3981436635f95b195283e65a21c9ace59ff0e9) | [hook-a-9cdb372e85b0](https://github.com/xeroxandrew/o-ring/releases/download/station-tracking/hook-a-9cdb372e85b0.mp4) |
| A | blend | 3/4 | [ba8c515](https://github.com/xeroxandrew/o-ring/commit/ba8c5150c2fbbb74eacd7b3e0bedc7075a03b1e3) | [hook-a-221eba409b01](https://github.com/xeroxandrew/o-ring/releases/download/station-tracking/hook-a-221eba409b01.mp4) |
| A | primed | 4/4 | [580f5e5](https://github.com/xeroxandrew/o-ring/commit/580f5e581f3e0de4ff60d9c5b20ec15c65898e95) | [hook-a-9b9c61c29cf5](https://github.com/xeroxandrew/o-ring/releases/download/station-tracking/hook-a-9b9c61c29cf5.mp4) |
| B | primed | 4/4 | [c4bb9e3](https://github.com/xeroxandrew/o-ring/commit/c4bb9e32e3f255dacc99dcd202d4c98d319ba7ae) | [hook-b-cd0841b9f82b](https://github.com/xeroxandrew/o-ring/releases/download/station-tracking/hook-b-cd0841b9f82b.mp4) |

The videos show nominal runs only. The final A and B workers used identical simulation and controller sources and fixed kernels. These are development cases. The original [private episodes](docs/data.md#scripted-episodes) and their verdicts are unchanged. Check the narrow outward margin under fresh placements and timestep refinement before scaling.

[Reproduce](docs/cloud.md#guarded-command-replay) · [GitHub recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-tracking)

## Scripted collection

**All eight scripted deposits succeeded. The original hold controller completed none at 30 Hz.** All eight stopped before pad loading with 128 of 128 groove probes still occupied. The [subsequent controller tests](#guarded-command-replay) use the same development episodes.

| Plate | Script | 30 Hz deposit replays | Source | Recording |
|---|---|---|---|---|
| A | 4/4 | 0/4 | [cc6a851](https://github.com/xeroxandrew/o-ring/commit/cc6a851a80424d0e6f811183cddabcbad10bfa1f) | [hook-a-c2b1cf789949](https://github.com/xeroxandrew/o-ring/releases/download/station-episodes/hook-a-c2b1cf789949.mp4) |
| B | 4/4 | 0/4 | [02b6ddc](https://github.com/xeroxandrew/o-ring/commit/02b6ddcd440b6d0f36d0fa6602d55142617acf2d) | [hook-b-7df1f699c01c](https://github.com/xeroxandrew/o-ring/releases/download/station-episodes/hook-b-7df1f699c01c.mp4) |

The videos show the nominal native scripts. Each plate also had two negative controls. Keeping the jaws closed left the ring held. Skipping withdrawal left the tools over the settled ring. Neither counted as a deposit. The replay of each control stopped on the same approach as the nominal trial.

### First stop during replay

| Placement | Shallow / radial (µm) | Plate A | Plate B |
|---|---|---|---|
| `nominal` | 0 / 0 | Clearance, 262.85 ms | Left inner blade on island, 147.11 ms |
| `limit` | 35 / 0 | Left inner blade on island, 288.35 ms | Left inner blade on island, 147.11 ms |
| `edge` | 35 / 50 | Clearance, 326.15 ms | Right inner blade on island, 159.43 ms |
| `inward` | 35 / -50 | Left heel on island, 266.90 ms | Clearance, 103.03 ms |

Times are measured from reset. Clearance includes the blade deflection allowance. Five trials hit the island and three reached the clearance limit. No replay clipped a command to its joint range. The inward A trial was still moving toward a target at the end of one interval. The script updates at 25 µs during approach and compensates inertia and friction. Replay holds each sampled target for about 33 ms under the policy's speed and contact limits. The checks do not isolate which difference caused the stops.

### Recording checks

Each worker captured its nominal case twice. The images, calibration, state transitions, evaluator measurements and outcomes matched byte for byte. The [pinned LeRobot reader](cloud/episodes.py) reproduced all 5,076 RGB images, 1,692 joint states and 1,692 action windows across 12 episodes. The largest difference between the loader timestamp and the native observation time was 8.49 µs. All 180 windows with padding matched the episode boundary.

[Reproduce](docs/cloud.md#scripted-collection) · [Episode layout](docs/data.md#scripted-episodes) · [GitHub recordings](https://github.com/xeroxandrew/o-ring/releases/tag/station-episodes)

## First prediction across workers

**Disabling GPU autotuning made the first 16 predicted actions identical across four A100 workers on both plates.** With the default settings the first difference appeared in the normalized actions returned by the sampler. The three raw views, joint state, prompt, processed inputs and noise matched. Switching from the original to the finer first timestep did not change a prediction within any worker.

[Protocol](PLAN.md#first-prediction-repeatability) · [Run the comparison](docs/cloud.md#first-prediction-across-workers) · [Videos](#first-prediction-recordings) · [Original discrepancy](#refined-model-runs)

### How much did the predictions change?

These are maximum absolute differences across six worker pairs, both seeds and both simulation clocks. Joints are in radians. Aperture is on a 0–1 scale. The full prediction includes all 16 steps. C++ applied only the first.

| Plate | GPU autotuning | First command, joints | First command, aperture | All 16, joints | All 16, aperture |
|---|---|---:|---:|---:|---:|
| A | Default | 0.001410 | 0.000484 | 0.004280 | 0.007811 |
| A | Off | 0 | 0 | 0 | 0 |
| B | Default | 0.001223 | 0.000514 | 0.008776 | 0.004896 |
| B | Off | 0 | 0 | 0 | 0 |

Three of six pairs matched exactly with default settings. Worker 2 differed from workers 1, 3 and 4. All six matched with autotuning off. The pairs share workers and are not independent trials.

Changing the compiler setting also changed the prediction itself. On B the largest shift between the two settings on the same worker was 0.003669 rad for a joint in the first command and 0.014886 in aperture over the full prediction. Keep the setting fixed when comparing checkpoints.

With autotuning off, each native first-command trace and stop matched across workers. At seed 0, both plates exceeded the 5 µm overlap limit on the original step. Refining the step let A finish the first command and stopped B on plate clearance at 17.144 ms. Seed 1 completed the first command on both clocks. These diagnostic prefixes add no extraction attempts.

### Cost in inference time

The median warm call rose from 118.7 to 187.7 ms with autotuning off. Of 32 calls per setting, 9 with the default and 32 with autotuning off took longer than the 133.3 ms covered by four actions. These are ordinary calls immediately after a traced call, excluding compilation and simulation. The simulator waits for inference.

Use `--fixed-kernels` for repeatable comparisons on this setup. The two original benchmarks keep their defaults. This test covers reset on the pinned model and GPU type. The original recordings lack raw input digests, so we cannot identify the exact operation that produced the historical difference or establish repeatability over a full episode.

### First prediction recordings

Each worker ran both plates with the original and refined clocks at seeds 0 and 1. The movies hold each stop for one second. The first pair sent the traced prediction to C++. The confirmation pair sent the ordinary prediction through the shared YAM adapter after verifying exact agreement with the traced call. The default control reused the same input bytes in a separate process.

| Worker | Video | Source |
|---|---|---|
| 1 | [A then B](https://github.com/xeroxandrew/o-ring/releases/download/station-predictions/hook-a-2c6bdc2a958e.mp4) | [0a8d4e4](https://github.com/xeroxandrew/o-ring/commit/0a8d4e4db83d58901528d3e8439b4958ba6c5ac9) |
| 2 | [B then A](https://github.com/xeroxandrew/o-ring/releases/download/station-predictions/hook-b-cbc7acd7dd78.mp4) | [24737a6](https://github.com/xeroxandrew/o-ring/commit/24737a60cc19a6dddba1dffb9f5e9b7b31806c1b) |
| 3 | [A then B](https://github.com/xeroxandrew/o-ring/releases/download/station-predictions/hook-a-0492e38f662f.mp4) | [ea0bc07](https://github.com/xeroxandrew/o-ring/commit/ea0bc07b1b967b6464e4a2287c4d22795af8330d) |
| 4 | [B then A](https://github.com/xeroxandrew/o-ring/releases/download/station-predictions/hook-b-4e9df4982dd5.mp4) | [e8ad4d7](https://github.com/xeroxandrew/o-ring/commit/e8ad4d7d0e77b48d75273a572d00ead1d2b6bb3f) |

## First contact and camera calibration

**The frozen checkpoint engaged the ring in 0 of 8 refined attempts.** None crossed the 5 µm overlap limit. At seed 0 the left tip made contact on both plates. A completed the first command. On B the clearance margin ran out before that command ended. The same decisions held at both mesh densities, both alignments and both finest steps.

[Protocol](PLAN.md#first-command-refinement) · [Run the checks](docs/cloud.md#contact-and-camera-checks) · [Videos](#calibration-recordings) · [Original results](#pretrained-yam)

### What changed at the tip

In the original benchmark, both feedback windows sent the same seed 0 command on each plate. We replayed each original command at the original 6.25 µs step and at 1.5625, 0.78125 and 0.390625 µs. These are samples at the same simulated time on the same unshifted 96-node mesh. Tip speed is the magnitude of the left outer tip's velocity in world coordinates. Force and overlap are for that tip against the ring.

| Plate | Time (ms) | Step (µs) | Speed (mm/s) | Overlap (µm) | Load (mN) |
|---|---:|---:|---:|---:|---:|
| A | 16.100 | 6.25 | 112.91 | 5.365 | 0.00 |
| A | 16.100 | 1.5625 | 60.98 | 1.883 | 7.05 |
| A | 16.100 | 0.78125 | 46.08 | 0.738 | 10.55 |
| A | 16.100 | 0.390625 | 46.36 | 0.783 | 9.90 |
| B | 13.925 | 6.25 | 139.83 | 5.107 | 0.00 |
| B | 13.925 | 1.5625 | 68.04 | 2.657 | 10.11 |
| B | 13.925 | 0.78125 | 49.42 | 1.364 | 9.22 |
| B | 13.925 | 0.390625 | 39.18 | 0.573 | 9.28 |

Each contact sample is timestamped at the beginning of the solver step. The stop time in the original report includes that step. The coarse rows show the instant the 5 µm limit tripped. Zero instantaneous load does not rule out earlier force.

We tested 96 and 192 nodes, each aligned and shifted by half an edge, at the two finest steps. All eight A cases finished the first command. All eight B cases stopped on **plate clearance** between 17.176 and 17.178 ms. Maximum overlap across all active contacts was 2.217 µm on A and 2.483 µm on B. Both were below 5 µm, including the steps that triggered the clearance stop.

The standalone sweeps round 1/30 s to their own solver grid. The exact command boundary for the policy rerun is 33.33125 ms.

**The stop decisions were stable. Peak forces still varied.** On A, halving the step changed the outer tip impulse by at most 0.7% for a fixed mesh, but the aligned 192-node peak changed from 11.79 to 14.79 mN. The shifted 192-node peak at the finest step was 42.79 mN. B's impulse changed by up to 9.5% relative to the coarser of the two steps before the clearance stop. Do not use these peaks to infer a damage threshold.

### What the cameras see

On both plates the original right wrist cropped the top of the ring by 21.9 pixels at reset. Just 53 of 96 nodes, including their radii, projected fully inside the image. The left wrist and overhead views contained the entire projected ring. The arms still block parts of the overhead view.

With a simulated right lens at 75% of the original focal length, all nodes were inside the image for all 19 observations on each plate. The smallest image margin was 28.49 pixels. This was a projection check on fixed targets. It cannot establish visibility through occlusions or better policy performance.

Changing the lens left the replayed joint states unchanged. A still touched the opposing camera housing at 615.8 ms. With a 1 mm stop threshold, A halted at 340.5 ms with 0.999 mm of sampled clearance. B ran the same 19-frame test with a minimum gap of 1.456 mm. The clearance check samples the simulated housing boxes at intervals of at most 250 µs. It does not model braking.

### Moving YAM observations

We compared the three physical views from the [pinned session](https://huggingface.co/datasets/allenai/19012026-block-13/tree/dc6a332d227ad3c6e7a3f9debd12178dd8b92c6a) with the same joint poses rendered in C++. The simulated cube stays fixed in this comparison. In both wrist views the fingers enter from the lower edge. The recording shows both arms approaching from the same side of the table. The simulation places the arms opposite each other. At some recorded poses the other arm obscures the simulated right wrist. A change in channel order or a mirror flip cannot reproduce that layout.

The first two qualifying cycles used the left hand. The six windows began at frames 266, 282, 327, 701, 717 and 760. The largest image timestamp error was under 1 µs. The checkpoint predicted the direction of 10 of 11 moving joint targets and all three moving aperture targets. Holding still gave less error for the largely idle right gripper.

| Mean absolute error, six windows | π0.5 | Hold |
|---|---:|---:|
| Twelve joints (rad) | 0.01005 | 0.01089 |
| Both apertures | 0.02242 | 0.02525 |
| Left aperture | 0.04287 | 0.04935 |
| Right aperture | 0.00198 | 0.00115 |

Across 1,800 frames, the recorded left joint changes followed commands by 3–4 frames (100–133 ms) and the left aperture by two frames (67 ms). All seven correlations were positive and above 0.92. The right joint channels had too little motion to infer a reliable lag in this segment.

The **right-hand** approach, closure and lift windows began at frames 3187, 3209 and 3249 in the same episode. Image timestamps agreed within 4 µs. Across those three windows the recorded state and the checkpoint each followed all nine moving joint directions and the one moving aperture direction. Over the remaining 4,339 frames, all 14 channels had positive correlations above 0.92. The right joints lagged by two to four frames and the right gripper by two.

| Mean absolute error, right hand | π0.5 | Hold |
|---|---:|---:|
| Six joints (rad) | 0.01263 | 0.02048 |
| Aperture, all three windows | 0.03945 | 0.03637 |
| Aperture during closure | 0.05581 | 0.09359 |

The right gripper improved on hold during closure but lost ground on approach and lift. These observations give no reason to invert either gripper channel. Keep the measured lag separate from the action timestamp. The camera and gripper checks do not calibrate the custom clips.

The stock simulation repeated all 270 original model action intervals exactly. Both finger spans increased with the requested opening. Measured center spacing agreed with 3.4 mm plus 95 mm times normalized aperture within 0.04 µm. The checkpoint still missed all three tasks. The recording session helped select the checkpoint and cannot establish independent generalization.

### Refined model runs

The first A job timed out before reporting a result. The completed runs used the original optics and weights, a finer first command and the sampled 1 mm housing stop. Each trial ended at the first guard or at five seconds. All 128 groove samples were still occupied at the end of every trial.

| Plate | Seed | Actions per observation | Time (ms) | First stop |
|---|---:|---:|---:|---|
| A | 0 | 4 | 191.156 | Left tool hit the right clip rail |
| A | 0 | 16 | 786.450 | Plate clearance |
| A | 1 | 4 | 674.038 | Camera clearance |
| A | 1 | 16 | 2711.431 | Clip slide limit |
| B | 0 | 4 and 16 | 17.023 | Plate clearance |
| B | 1 | 4 | 293.038 | Camera clearance |
| B | 1 | 16 | 5000.000 | Time limit without pad load |

**Within each pair**, the states and targets agreed through four commands or the earlier stop. The target changed at the fifth command in all three pairs that reached it. Replaying the same action tape after reset reproduced every trace and outcome.

**Across workers**, A repeated the original first targets. The seed 0 transition matched the CPU replay exactly. On B the starting joint values matched, but the first predicted targets differed from the original by up to 0.002401 rad and 0.000519 of normalized aperture. The saved previews cannot establish equality of the raw RGB inputs. See the [separate worker comparison](#first-prediction-across-workers) for the first measured difference.

Replaying the **new B target** on CPU at 0.390625 µs with 96 aligned nodes reproduced the complete first transition exactly. All eight fine-step cases stopped on plate clearance at 17.0219–17.0234 ms. The largest overlap was 2.542 µm. Both the original and the new B targets therefore give the same decision. Their stop times differ by about 0.154 ms.

Replaying the old A commands isolated the guard. During inference the model responds to the new pose. At seed 1 on A the four-action run changed its fifth target and reached the housing stop at 674 ms, later than the fixed replay at 341 ms. Two seeds give no reliable ranking of feedback windows.

Median inference time was 98.0 ms on A and 99.3 ms on B over 15 and 14 calls respectively. This excludes one cold call per plate (24.0 s and 23.6 s). Simulation pauses during inference.

### Calibration recordings

The contact movies show the end of each short test for one second. The framing movies replay the original right lens, the wider lens, the wider lens with the clearance stop, then one refined command on the original lens. The public videos show only simulation.

| Video | Source |
|---|---|
| [Tip contact A](https://github.com/xeroxandrew/o-ring/releases/download/station-calibration/hook-a-1dbcbbdcda96.mp4) | [57c209f](https://github.com/xeroxandrew/o-ring/commit/57c209fdce5ec51ed99c68f3c5d6e86c917f46da) |
| [Tip contact B](https://github.com/xeroxandrew/o-ring/releases/download/station-calibration/hook-b-a91b7e16106e.mp4) | [57c209f](https://github.com/xeroxandrew/o-ring/commit/57c209fdce5ec51ed99c68f3c5d6e86c917f46da) |
| [Stock tasks](https://github.com/xeroxandrew/o-ring/releases/download/station-calibration/hook-a-b508fcb15e25.mp4) | [57c209f](https://github.com/xeroxandrew/o-ring/commit/57c209fdce5ec51ed99c68f3c5d6e86c917f46da) |
| [Framing A](https://github.com/xeroxandrew/o-ring/releases/download/station-calibration/hook-a-0f67332d23b7.mp4) | [9ee89ac](https://github.com/xeroxandrew/o-ring/commit/9ee89ac918c57c86f3c746ddabf340f3bb477ba1) |
| [Framing B](https://github.com/xeroxandrew/o-ring/releases/download/station-calibration/hook-b-13326765f0cb.mp4) | [9ee89ac](https://github.com/xeroxandrew/o-ring/commit/9ee89ac918c57c86f3c746ddabf340f3bb477ba1) |
| [Refined π0.5 on A](https://github.com/xeroxandrew/o-ring/releases/download/station-calibration/hook-a-7dc0a7ece5de.mp4) | [2d3ddc5](https://github.com/xeroxandrew/o-ring/commit/2d3ddc522251f5a064aace1e5debcd34c746ba7f) |
| [Refined π0.5 on B](https://github.com/xeroxandrew/o-ring/releases/download/station-calibration/hook-b-c6345179f767.mp4) | [2d3ddc5](https://github.com/xeroxandrew/o-ring/commit/2d3ddc522251f5a064aace1e5debcd34c746ba7f) |
| [New B target across meshes](https://github.com/xeroxandrew/o-ring/releases/download/station-calibration/hook-b-b5d726c8d0f5.mp4) | [26b99ea](https://github.com/xeroxandrew/o-ring/commit/26b99ea8f3f8782a8321e28a74ffe96e72eac7b8) |

## Pretrained YAM

**The unmodified checkpoint never engaged the ring.** Of eight attempts on A and B, four exceeded the contact overlap limit. Of the four remaining attempts, three ran to five seconds and one stopped at rigid contact. All 128 groove samples were occupied at the end of every trial.

[Protocol](PLAN.md#closed-loop-evaluation) · [Checkpoint](https://huggingface.co/robocurve/pi0.5-yam/tree/ee17bb361e95eeba57853a2840480f5a1fc81a84) · [OpenPI](https://github.com/Physical-Intelligence/openpi/tree/15a9616a00943ada6c20a0f158e3adb39df2ccac) · [Recordings](#policy-recordings) · [Reproduce](docs/cloud.md#pretrained-policy)

| Plate | Noise seed | Actions before replanning | Stop time | Outcome |
|---|---:|---:|---:|---|
| A | 0 | 4 and 16 | 16.106 ms | Invalid. Contact overlap reached 5.365 µm. |
| B | 0 | 4 and 16 | 13.931 ms | Invalid. Contact overlap reached 5.107 µm. |
| A | 1 | 4 | 615.8 ms | Rigid contact before engagement |
| A | 1 | 16 | 5 s | No pad load |
| B | 1 | 4 and 16 | 5 s | No pad load |

The two schedules issued identical targets and produced identical states through their first four actions or the earlier stop. Seed 0 stopped on the very first target, before a new observation could change the result. At seed 1 the fifth targets differed on both plates.

The four invalid trials are excluded from the task score. The other four yielded zero engagements and zero deposits. Two paired seeds at one placement cannot estimate reliability or establish a better feedback window.

### Which contacts stopped the motion

The 5 µm limit applies to the largest overlap across active contacts. Any contact between rigid bodies stops the trial. We replayed the recorded commands on CPU to identify the pairs. The original traces matched exactly at 6.25 µs. At 615.8 ms on A, the [D405 collision boxes](https://github.com/google-deepmind/mujoco_menagerie/blob/0b8773ab17a2472e819ac366cd9f73d4df352435/i2rt_yam/yam_linear_4310.xml) on the two wrists touched. The simulation does not measure plate damage.

At seed 0 the [left outer tip](models/tools/blade.xml) contacted the ring. The table reports maximum overlap through the first stop or the end of the first command. Stopped cases end early, so their values cannot be compared as full-interval peaks.

| Physics step | A | B |
|---|---|---|
| 6.25 µs | 5.365 µm, stopped | 5.107 µm, stopped |
| 3.125 µs | 5.038 µm, stopped | 5.095 µm, stopped |
| 1.5625 µs | 2.885 µm, completed one command | 5.004 µm, stopped |

A changed outcome as the step shrank. B still stopped at 14.078 ms on the finest step. Neither result establishes convergence. The replays contain no further predictions and do not replace the original attempts.

### What the interface checks establish

Both arms moved in the requested directions during the mock trial. The left gripper closed by 0.400 and the right opened by 0.200 on a unit scale. The clips held their start pose for 500 ms on each plate without loading the ring. Three distinct 640 × 360 RGB views passed the camera checks. Replaying the saved targets after reset reproduced each trace and score exactly.

Passing the image checks does not guarantee visibility. At reset on both plates the left wrist frames the ring. The right wrist crops it at the upper edge, and the arms obscure much of the plate from overhead. The red cube is visible in all three stock views. The replays alone cannot explain the failed motions.

On [one YAM observation](https://huggingface.co/datasets/allenai/19012026-block-13/tree/dc6a332d227ad3c6e7a3f9debd12178dd8b92c6a), all three cameras started at the first action's timestamp. Across the next 16 targets, the model's mean absolute error was 0.00743 rad for the joints and 0.00192 for grippers. Holding the initial pose gave 0.01089 rad and 0.00111. The grippers did worse than holding still. This is a check on the adapter using a session from [checkpoint selection](https://huggingface.co/robocurve/pi0.5-yam).

### Stock fingers

With the checkpoint, the left grasp site never came closer than its initial 186.43 mm to the cube center. Neither arm touched the block. The two grasp sites never exceeded 230 mm together. All three tasks ran for three seconds with 23 predictions each. No target needed range clipping.

A separate C++ control used known block coordinates with the same starting state, action clock and actuator limits. It passed all three tasks, reaching within 3.37 mm of the center, lifting the cube 65.79 mm and raising both hands together. The original lift scorer allowed contact by either arm. The control required both fingers of the left hand for 100 ms. The stricter rule leaves the zero-contact model result unchanged.

### Inference time

| Run | Calls | Median | 95th percentile |
|---|---:|---:|---:|
| Stock tasks | 69 | 130.2 ms | 140.4 ms |
| A | 16 | 98.1 ms | 100.5 ms |
| B | 49 | 85.9 ms | 89.7 ms |

Times cover [one model call](cloud/policy.py) on an A100 80 GB, including preprocessing and conversion back to joint targets. The recorded example warmed up the stock run. The table excludes the longest call on each plate (37.8 s on A, 39.2 s on B, including compilation). On the stock tasks, 19 of 69 calls took longer than the 133.3 ms covered by four actions. The simulator pauses during inference. These results do not establish real-time control.

### Policy recordings

Each movie shows the three input views with titles added after capture, plus an external view hidden from the model. The ring movies pause for one second on each outcome. Each run passed 19 native tests and replayed from reset.

| Video | Source |
|---|---|
| [Interface A](https://github.com/xeroxandrew/o-ring/releases/download/station-policy/hook-a-a806b5a6d553.mp4) | [8da3000](https://github.com/xeroxandrew/o-ring/commit/8da3000e5565e8b73730c63afbe7564d101af2df) |
| [Interface B](https://github.com/xeroxandrew/o-ring/releases/download/station-policy/hook-b-ef0685526a77.mp4) | [07b7211](https://github.com/xeroxandrew/o-ring/commit/07b721121eebbc431682446a2ffc419db4109cdd) |
| [Scripted stock tasks](https://github.com/xeroxandrew/o-ring/releases/download/station-policy/hook-a-97081100ad19.mp4) | [b18253d](https://github.com/xeroxandrew/o-ring/commit/b18253d333b2285a602239d4d5b8ba800a9d2553) |
| [π0.5 stock tasks](https://github.com/xeroxandrew/o-ring/releases/download/station-policy/hook-a-b4c5b7e76db3.mp4) | [c5cce84](https://github.com/xeroxandrew/o-ring/commit/c5cce84a088621fbd7631d15ac73c7bdbee1a81c) |
| [π0.5 on A](https://github.com/xeroxandrew/o-ring/releases/download/station-policy/hook-a-3d7f78f5de2b.mp4) | [01a9b5f](https://github.com/xeroxandrew/o-ring/commit/01a9b5f79e56f0540445980fba4ec614b1d1b422) |
| [π0.5 on B](https://github.com/xeroxandrew/o-ring/releases/download/station-policy/hook-b-1a4bfc431ae4.mp4) | [59c1303](https://github.com/xeroxandrew/o-ring/commit/59c13039f2fd38e0acfbb70069c9d8b985cafa85) |
| [Guard replay A](https://github.com/xeroxandrew/o-ring/releases/download/station-policy/hook-a-955ee7e3b125.mp4) | [6bf6da5](https://github.com/xeroxandrew/o-ring/commit/6bf6da57e12fada1965731e6a844c7939f501e57) |
| [Guard replay B](https://github.com/xeroxandrew/o-ring/releases/download/station-policy/hook-b-46c7e23ceea8.mp4) | [4696be2](https://github.com/xeroxandrew/o-ring/commit/4696be29489ae487e458222d2e5138adf245194a) |

Before training, resolve the timestep sensitivity and check camera and gripper calibration on moving examples. See the [data source review](docs/data.md) for candidates and exclusions.

## Tray release

**Both arms released the ring into the tray and withdrew on A and B.** The groove was clear throughout the last 100 ms. This was a continuous 4.7 s simulation from insertion through inspection. The script used fixed timing and the [transfer grip](#why-the-grip-changed).

### From opening to rest

Both wrists descended 19.5 mm before the clips opened at 4.4 s. The first simultaneous drop below the pad force threshold preceded full separation by 6.25 µs in both nominal runs. No pad picked up load again. The tools started to rise 40 ms after the opening command.

| Nominal, 96 nodes | A | B |
|---|---:|---:|
| Bottom of ring above tray floor at opening (mm) | 2.296 | 1.796 |
| Separation after opening (ms) | 0.744 | 0.744 |
| Tray support detected after opening (ms) | 22.556 | 20.075 |
| Downward impact speed (m/s) | 0.214 | 0.190 |
| Peak tray overlap (µm) | 2.125 | 2.509 |
| Mean settled support (mN) | 9.81 | 9.81 |
| Smaller tip retreat (mm) | 11.989 | 11.989 |
| Minimum tip clearance above ring (mm) | 12.771 | 12.271 |

Both controls ended with an empty groove. When both clips stayed closed, the ring never loaded the tray. When the clips opened but the wrists stayed down, the tray supported the full weight. The smaller tip retreat was under 0.003 mm. The [checker](src/physics/deposit.h) rejected both outcomes on each plate.

### Why the first releases failed

Opening at transfer height gave nominal impact speeds of 0.653 m/s on A and 0.645 m/s on B. Across the four placements, peak tray overlap reached 7.46 and 7.03 µm respectively. Both exceeded the 5 µm limit. The first detector also saw pad force return after unloading. Force alone could not tell whether the surfaces had separated.

Lowering before a 4 ms opening ramp brought nominal speeds down to 0.214 and 0.190 m/s. All cases still failed clearance. The [tool check](src/physics/clearance.h) extended the groove wall planes under the tray. It now bounds those planes by the plate footprint and checks the swept path across the edge. The revised check requires both unloading and physical separation.

### Contact after separation

With a 0.8 ms opening ramp, all four placements passed on the unshifted 96-node loop. The 145 µm insertion with a 50 µm outward error failed on both plates under refinement. At 192 nodes a pad overlapped the ring again without exceeding the 0.1 µN force threshold. Shifting the 96-node loop half an edge produced about 17.8 µN of renewed load one 6.25 µs step after separation. Those four runs failed even though the rings ended up in the tray.

We halved the opening ramp to 0.4 ms at the same 19.38 mN per slide. The recontact rule stayed unchanged.

### Release refinement

All 36 distinct deposit cases passed. We counted 18 per plate and excluded six exact repeats of the three reference placements across A and B. The four incomplete controls are separate. These deterministic cases measure numerical sensitivity under the [specified conditions](PLAN.md#tray-release).

| Plate | Mesh at 25 µs | Timestep only | Outward mesh at 12.5 µs | Peak overlap (µm) |
|---|---:|---:|---:|---:|
| A | 3.54% | 0.78% | 2.83% | 3.24 |
| B | 4.74% | 0.78% | 3.76% | 2.97 |

The percentages give the largest normalized change. Flight duration varied most with mesh. Separation timing varied most with timestep. The 12.5 µs comparison repeats the two outward meshes that failed at the slower opening rate. The timestep sweep includes that mesh comparison in its maximum. Landing steps ranged from 6.25 to 1.5625 µs. Peak overlap has a separate 5 µm limit.

No pad reloaded after unloading. The ring stayed at least 9.93 mm inside the walls. During inspection the top sat 10.47 mm below the rim, peak node speed stayed below 0.001 mm/s and both tools cleared the ring by at least 12.27 mm.

Every placement started with 128 blocked probes. All probes and the segment check stayed clear during final inspection. They use the modeled ring geometry. They cannot detect loose debris or establish a camera false-clear rate. The loop has a fixed cross-section and no self-contact. The pad response, opening speed and tray impact model still need hardware calibration.

### Release recordings

The table pairs each [recording](https://github.com/xeroxandrew/o-ring/releases/tag/station-deposit) with its source revision. The release videos show the nominal case. The outward recontacts appear only in the off-center measurements. The [run instructions](docs/cloud.md#tray-release) explain how to repeat the comparisons.

| Check | A | B |
|---|---|---|
| Initial seating | [hook-a-95389375823e](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-a-95389375823e.mp4) · [7e7ab75](https://github.com/xeroxandrew/o-ring/commit/7e7ab750792708fbc3854f2e0ec55d432c18ed2c) | [hook-b-f3c77c74c858](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-b-f3c77c74c858.mp4) · [02c064b](https://github.com/xeroxandrew/o-ring/commit/02c064b6c352239714b6153c84bd77b2cb76c651) |
| High release | [hook-a-dd06dab1e18c](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-a-dd06dab1e18c.mp4) · [42f3b9b](https://github.com/xeroxandrew/o-ring/commit/42f3b9b29d4290f7265f58b86c6ff28359d0885e) | [hook-b-88a45649c19c](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-b-88a45649c19c.mp4) · [33e8f42](https://github.com/xeroxandrew/o-ring/commit/33e8f42a54e3368280f2eef7b02d2a3bda777584) |
| Seating before lowering | [hook-a-a06bcbcf3a6b](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-a-a06bcbcf3a6b.mp4) · [a2cf252](https://github.com/xeroxandrew/o-ring/commit/a2cf252a442061513135890cc7ffcbb279dac802) | [hook-b-49acd96f8b27](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-b-49acd96f8b27.mp4) · [f798ab0](https://github.com/xeroxandrew/o-ring/commit/f798ab0e9f1d8ed930f8cbb7378539a57bb3b7cf) |
| Lowered release, clearance fault | [hook-a-d803b7405d94](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-a-d803b7405d94.mp4) · [b2022de](https://github.com/xeroxandrew/o-ring/commit/b2022dec97fa54fb0c3b0fc7ca2cf0cf3cea5771) | [hook-b-24ac20b125f0](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-b-24ac20b125f0.mp4) · [89ae935](https://github.com/xeroxandrew/o-ring/commit/89ae935cc33dfc384271128a1464c4b12419e7d4) |
| Seating with the plate bounds | [hook-a-70eb6426208b](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-a-70eb6426208b.mp4) · [9010f7f](https://github.com/xeroxandrew/o-ring/commit/9010f7f1ed505bd6699b400b145c373c4b4c78c5) | [hook-b-eafde5540089](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-b-eafde5540089.mp4) · [5586e0e](https://github.com/xeroxandrew/o-ring/commit/5586e0e2e7d0989ff53dd32720f5a9d406c92218) |
| 0.8 ms release and controls | [hook-a-4ef692d52861](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-a-4ef692d52861.mp4) · [077bfd0](https://github.com/xeroxandrew/o-ring/commit/077bfd09cd32074976bd663cc0d82261d4b0d5b4) | [hook-b-f10c3fd43805](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-b-f10c3fd43805.mp4) · [0497ff7](https://github.com/xeroxandrew/o-ring/commit/0497ff7dce0a604ae5d5d1dabcd1d3aa9b88b823) |
| 0.8 ms mesh sensitivity | [hook-a-738b734c8c5b](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-a-738b734c8c5b.mp4) · [64070fb](https://github.com/xeroxandrew/o-ring/commit/64070fbe1ba4f6d2412d8ccff6e6854d39fc2ccf) | [hook-b-c56823e801ad](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-b-c56823e801ad.mp4) · [73cd70d](https://github.com/xeroxandrew/o-ring/commit/73cd70d657e45857dfc9f1faa514f29583efff2e) |
| Seating before faster opening | [hook-a-cacb7f2219b1](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-a-cacb7f2219b1.mp4) · [c78f66f](https://github.com/xeroxandrew/o-ring/commit/c78f66f8e72a176150d5b30a6645af95f340901d) | [hook-b-ec8db9a78669](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-b-ec8db9a78669.mp4) · [2533a30](https://github.com/xeroxandrew/o-ring/commit/2533a30c0cad3479c5601d941ee62dbbfc8541a0) |
| 0.4 ms release, controls and mesh | [hook-a-5ce196383f35](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-a-5ce196383f35.mp4) · [6286c3f](https://github.com/xeroxandrew/o-ring/commit/6286c3fe188dadb2fac82ece5ae19f2967688531) | [hook-b-c3c09ba87a1a](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-b-c3c09ba87a1a.mp4) · [8c1fd80](https://github.com/xeroxandrew/o-ring/commit/8c1fd80d9cd2c7fb18cfaf7091ab9c6a09b9a800) |
| 0.4 ms timestep and outward checks | [hook-a-e60a3bb65803](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-a-e60a3bb65803.mp4) · [86024b8](https://github.com/xeroxandrew/o-ring/commit/86024b8705d647bf82444cd38d474bc537a08f0e) | [hook-b-3c76b6b0eb0b](https://github.com/xeroxandrew/o-ring/releases/download/station-deposit/hook-b-3c76b6b0eb0b.mp4) · [fd17c81](https://github.com/xeroxandrew/o-ring/commit/fd17c81cc5db899fc965292dc905223ac59e9dc8) |

## Tray transfer

**Both arms carried the ring over the tray on A and B and held it there for 100 ms.** All 32 distinct full-distance trials with the revised grip and default solver setting arrived. These are deterministic simulation cases. This transfer test stops before the [release](#tray-release).

### Where the ring stopped

The arms lifted another 14 mm after peeling, crossed 158 mm in 2.3 s and held for 100 ms. The target was (50, 150) mm on the approach side of the opening. The 17 mm rim, the tube radius and both opposing clips are included in the [checks](PLAN.md#tray-transfer).

| Left insertion | A / B rim gap (mm) | Inside margin (mm) | XY error (µm) | Hold slip (µm) |
|---|---:|---:|---:|---:|
| 180 µm | 7.714 / 7.214 | 9.975 | 3.31 | 2.35 |
| 145 µm | 7.572 / 7.072 | 9.975 | 3.12 | 2.72 |
| 145 µm, 50 µm outward | 7.558 / 7.057 | 9.938 | 24.95 | 2.75 |
| 145 µm, 50 µm inward | 7.582 / 7.082 | 10.012 | 25.40 | 2.71 |

The table uses 96 nodes and 25 µs. Rim gap is the minimum over the crossing and hold. The remaining columns give the worst hold value across both plates. Both clips stayed loaded. Mean combined support was 9.81 mN in the nominal hold. With the crossing cut in half, both rings stayed in the clips and finished outside the opening. The checker classified both as short.

### Why the grip changed

The [peel pads](#revised-grip) held the ring through the first 1.35 s. During the longer crossing, the ring touched the right clip’s inner carriage at 3.6031 s on A and 3.6030 s on B. The four pad loads stayed positive. The original nominal trials failed even though the ring ended above the tray.

The first contact trace reproduced the original measurements on both plates. It flags an active contact outside the four pads and the plate. It does not measure how much load the carriage bore. The largest overlap was at the groove floor much earlier, near 0.85 s.

| Pad stiffness (kN/m) | Response (µs) | Nominal damping (N·s/m) | A / B drift (µm) | Outcome on both |
|---:|---:|---:|---:|---|
| 40 | 300 | 24 | 264.96 / 264.98 | Carriage contact |
| 120 | 100 | 24 | 250.49 / 250.49 | Carriage contact |
| 40 | 600 | 48 | 123.88 / 123.86 | Arrived |
| 80 | 300 | 48 | 105.72 / 105.71 | Arrived |
| 80 | 450 | 72 | 79.89 / 79.87 | Arrived |
| 120 | 300 | 72 | 71.05 / 71.04 | Arrived |

Drift is the largest downward movement of either tracked ring point relative to its wrist after 1.35 s. The rows use the same placement, path and impedance ratio of 1. Increasing stiffness at equal nominal damping still allowed contact. Raising damping at the original stiffness avoided it. Use 120 kN/m at 300 µs for the transfer checks because it gave the least drift in this comparison. Each case uses one pad model from reset, including the initial peel.

The pad model remains uncalibrated. The original contact rules, jaw springs, friction coefficients and plate geometry stay fixed. Changing only the impedance ratio from 1 to 5 reduced nominal drift from about 71 to 25 µm. Both settings reached the tray. The numerical checks below apply to the mesh and timestep at ratio 1.

### Transfer refinement

| Plate | Worst mesh change | Worst timestep change | Minimum rim gap (mm) | Minimum tool clearance (µm) |
|---|---:|---:|---:|---:|
| A | 2.37% | 0.27% | 7.384 | 1.77 |
| B | 2.54% | 0.29% | 6.883 | 1.75 |

The 32 cases comprise 16 per plate. Three placements each ran on the base mesh, the denser mesh, the shifted mesh and two finer timesteps. The inward offset ran only on the base case. Repeated baselines matched exactly. Both plates passed the 10% limit. Rim gap changed most in the shallow shifted trial and in the outward trial at 6.25 µs. Drift, tracked separately, changed by at most 2.10 µm with mesh and 0.70 µm with timestep.

The ring stayed at least 9.93 mm inside the opening throughout each final hold. Peak joint speed was 1.107 rad/s. The largest XY error was 25.4 µm and neither clip slipped more than 2.77 µm during the hold. Peak overlap was 2.92 µm. The smallest tool clearance occurred during insertion at the outward offset. Check that clearance and measure the pad response under load before applying these settings to hardware.

### Transfer recordings

Each link pairs a [GitHub recording](https://github.com/xeroxandrew/o-ring/releases/tag/station-tray) with its source revision. The grip comparison and three transfer sweeps on each plate film the same nominal motion. Their videos match byte for byte. Other placements and refinements are in the [reports](ARTIFACTS.md#open-a-private-report).

| Check | A | B |
|---|---|---|
| Original seating | [hook-a-69b9cb97f108](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-a-69b9cb97f108.mp4) · [4d9f3fc](https://github.com/xeroxandrew/o-ring/commit/4d9f3fcced651fad7c313a55e39fc81279cfb0ea) | [hook-b-f9dcb29190c6](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-b-f9dcb29190c6.mp4) · [243e4aa](https://github.com/xeroxandrew/o-ring/commit/243e4aadd72a84b868bcad6289eada243f8508c5) |
| Carriage contact | [hook-a-b6c7146571c5](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-a-b6c7146571c5.mp4) · [c1f374f](https://github.com/xeroxandrew/o-ring/commit/c1f374fe3ae077860f3f52eb0aa60c7a26167c7a) | [hook-b-4d7b4a1f7c7d](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-b-4d7b4a1f7c7d.mp4) · [ac39c18](https://github.com/xeroxandrew/o-ring/commit/ac39c18631268ad6142a89023f02a5080af28aeb) |
| Revised seating | [hook-a-bcf582dbd48b](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-a-bcf582dbd48b.mp4) · [316cdb5](https://github.com/xeroxandrew/o-ring/commit/316cdb5df112ff0ecbac63d5b3d92417c3e9ab17) | [hook-b-0a6d95e2c909](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-b-0a6d95e2c909.mp4) · [d417c02](https://github.com/xeroxandrew/o-ring/commit/d417c028a245c409273757c1a329acb26201445a) |
| Grip comparison | [hook-a-ebddeec70129](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-a-ebddeec70129.mp4) · [614fae1](https://github.com/xeroxandrew/o-ring/commit/614fae1c50e4fa5c2fbe6b07857f2ca405b7b81a) | [hook-b-1a528254d84a](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-b-1a528254d84a.mp4) · [a2efad0](https://github.com/xeroxandrew/o-ring/commit/a2efad018ef20244198aac29e2d5c0f189cf4c65) |
| Transfer and controls | [hook-a-dbde34627068](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-a-dbde34627068.mp4) · [2b57089](https://github.com/xeroxandrew/o-ring/commit/2b5708902bece803330c0dff1b8f2b093af1cf58) | [hook-b-52e9d58eb6fd](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-b-52e9d58eb6fd.mp4) · [2816ffb](https://github.com/xeroxandrew/o-ring/commit/2816ffbcd54f9ef245506b59ffecf27a591e8a96) |
| Mesh refinement | [hook-a-bbc02f478e0f](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-a-bbc02f478e0f.mp4) · [6ad7413](https://github.com/xeroxandrew/o-ring/commit/6ad7413442dae163f2a358a5b7c3200c50ace4d2) | [hook-b-37675b302185](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-b-37675b302185.mp4) · [a2cff6c](https://github.com/xeroxandrew/o-ring/commit/a2cff6c3f092ce717463acc0e85dd6fe1f5652b1) |
| Timestep refinement | [hook-a-7dcb7e1899c3](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-a-7dcb7e1899c3.mp4) · [a5248cb](https://github.com/xeroxandrew/o-ring/commit/a5248cb041b63bf84de4d643149f223900c643fd) | [hook-b-57516884fc86](https://github.com/xeroxandrew/o-ring/releases/download/station-tray/hook-b-57516884fc86.mp4) · [ba7d43e](https://github.com/xeroxandrew/o-ring/commit/ba7d43e40e5db1adeb31308ef4b0ce6f55bff682) |

## Grip loss and floor impact

**Both plates passed the revised 6 mm peel at the default solver setting.** Opening the jaws during descent kept the pads from overloading at insertion. The stiffer pad response kept the ring in the clips during the rise. [Issue #25](https://github.com/xeroxandrew/o-ring/issues/25) covers this simulated stroke. The [tray transfer](#tray-transfer) tests how long this grip lasts.

### Revised grip

The 6 mm stroke uses the default impedance ratio of 1. Each clip grips a separate side of the ring. The right clip always targets 180 µm below the centerline. The left placement varies. Both plates use the original 300 µs floor.

| Left insertion | A gap (mm) | B gap (mm) | A / B left slip (µm) | A / B right slip (µm) |
|---|---:|---:|---:|---:|
| 180 µm | 3.231 | 2.731 | 5.98 / 5.98 | 5.42 / 5.42 |
| 145 µm | 3.225 | 2.725 | 7.32 / 7.32 | 5.42 / 5.42 |
| 145 µm, 50 µm outward | 3.223 | 2.723 | 7.40 / 7.40 | 5.42 / 5.42 |
| 145 µm, 50 µm inward | 3.225 | 2.725 | 7.27 / 7.27 | 5.42 / 5.42 |

The nominal ring stayed clear from 1039.725 ms on A and 1057.55 ms on B. Mean support was 9.81 mN, matching the weight of the 1 g ring. The table uses the lowest gap and the largest downward slip during the final 100 ms hold at 96 nodes and 25 µs. The moving stroke contributed another 22.47 µm on the left and 19.65 µm on the right at nominal placement.

Without the coordinated rise the ring stayed seated. A 2.25 mm stroke also left it seated. At 3.25 mm the bottom of the ring was 0.481 mm above A and 0.019 mm below the lip on B. Both missed the 0.5 mm requirement.

### Solver sensitivity

| Ratio | A / B minimum gap (mm) | A / B left slip (µm) | A / B right slip (µm) |
|---:|---:|---:|---:|
| 1 | 3.231 / 2.731 | 5.98 / 5.98 | 5.42 / 5.42 |
| 5 | 3.261 / 2.761 | 0.99 / 0.99 | 0.98 / 0.98 |
| 10 | 3.264 / 2.764 | 0.49 / 0.49 | 0.48 / 0.48 |
| 20 | 3.266 / 2.766 | 0.24 / 0.24 | 0.24 / 0.24 |

Changing only the [impedance ratio](PLAN.md#coordinated-peeling) still changes the amount of sliding. At nominal placement all four ratios cleared both plates. The largest change was 5.74 µm of left slip, or 5.74% of the allowance. The tool and plate friction coefficients stayed at 0.70 and 0.45.

### Mesh and timestep checks

All 30 distinct primary trials cleared the groove. These cover two plates, the first three placements above and five mesh or timestep settings per placement. The inward offset was a separate probe. The six qualification sweeps produced 56 rows including stroke and ratio controls, with 44 distinct cases. All 12 repeats matched.

| Largest [normalized change](PLAN.md#coordinated-peeling) | A | B | Measurement |
|---|---:|---:|---|
| Solver ratio against 1 | 5.739% | 5.739% | Left hold slip |
| 192 nodes or half-edge shift | 1.130% | 1.130% | Blade bend |
| 12.5 or 6.25 µs, including the last halving | 0.053% | 0.053% | Left hold slip |

The lowest hold gaps were 3.222 mm on A and 2.723 mm on B. Peak overlap reached 2.909 µm against a 5 µm limit. The largest hold slip was 7.455 µm against a 100 µm limit.

The tightest approach left **1.75 µm of corrected tool clearance** on B, at 145 µm insertion and 50 µm outward offset on the shifted mesh. The check includes the modeled blade bend. That margin leaves little room for machining or alignment error. These trials use a simulated ring and a reset with opposed mounts. They do not demonstrate a continuous handoff or a hardware tolerance.

### Where the original peel failed

The [original lift](#coordinated-peeling) failed at MuJoCo's default frictional impedance ratio of 1. The left side slipped first. The right clip was still carrying load when the ring hit the groove floor.

| Event at 25 µs | A | B |
|---|---:|---:|
| Peak downward drift before first loss, left / right (µm) | 477.25 / 173.62 | 477.22 / 173.62 |
| First left outer / inner unloading (ms) | 1104.225 / 1104.250 | 1104.225 / 1104.275 |
| Lowest gap at first loss (mm) | 1.338 | 0.838 |
| First overlap above 5 µm (ms) | 1104.300 | 1104.300 |
| Floor impact (ms) | 1133.600 | 1133.600 |
| First right outer / inner unloading (ms) | 1134.875 / 1135.000 | 1134.875 / 1135.000 |
| First sample with all pads unloaded (ms) | 1136.000 | 1136.025 |

Each [trace](ARTIFACTS.md#open-a-private-report) has 20,001 samples. Drift starts at 850 ms, when the coordinated rise begins. Peak overlap before first loss was 3.53 µm on both plates. Just 75 µs after the first loss, the left outer pad exceeded 5 µm. Forces briefly returned after all four pads unloaded. Treat everything after the overlap fault as a diagnostic.

### Floor response

Each row uses the original 4 kN/m pads. The first three change the timestep alone. The final two change only the groove floor relative to the matching timestep. The walls use 300 µs throughout.

| Step (µs) | Floor (µs) | First loss A / B (ms) | Peak before impact A / B (µm) | Floor peak A / B (µm) | Overall peak A / B (µm) |
|---:|---:|---:|---:|---:|---:|
| 25 | 300 | 1104.225 / 1104.225 | 8.93 / 10.19 | 38.27 / 40.67 | 38.27 / 40.67 |
| 12.5 | 300 | 1101.350 / 1101.363 | 10.08 / 9.94 | 37.75 / 37.25 | 37.75 / 37.25 |
| 6.25 | 300 | 1100.594 / 1100.600 | 9.93 / 10.28 | 37.42 / 37.42 | 37.42 / 37.42 |
| 12.5 | 26 | 1101.263 / 1101.275 | 10.08 / 9.49 | 4.53 / 4.58 | 27.22 / 27.28 |
| 6.25 | 26 | 1100.519 / 1100.531 | 9.93 / 9.92 | 3.63 / 4.14 | 27.83 / 27.83 |

The left outer pad lost load first in all ten cases. At matched steps the floor change shifted first loss by less than 0.1 ms. The faster floor reduced penetration there, but the largest overlap moved to the right clip. All ten drops failed. The qualification runs keep the original floor.

### Why the sequence matters

With passive jaws, the stiffer pads held the ring but exceeded the overlap limit during descent. On the 16 kN/m pair the left pad reached 9.64 µm at 437.9 ms on both plates, before the first lift. Only the 8 kN/m case passed the original pad comparison. Its left hold slip was 81.60 µm on A and 81.59 µm on B.

The [revised script](PLAN.md#coordinated-peeling) opens the jaws during descent and lets the springs close while the wrists are stationary. In the matched 40 kN/m comparison, both trials finish descending at 350 ms. Only the opening force changes. Peak overlap fell from 16.40 to 0.98 µm on both plates. With the original 4 kN/m pads the ring still fell, even with the new motion.

| Open during descent | Pad (kN/m) | Time constant (µs) | A / B peak overlap (µm) | A / B left hold slip (µm) |
|---|---:|---:|---:|---:|
| No | 40 | 300 | 16.40 / 16.40 | Invalid |
| Yes | 4 | 300 | 39.71 / 39.13 | Drop |
| Yes | 8 | 300 | 1.74 / 1.74 | 77.48 / 77.48 |
| Yes | 12 | 300 | 1.16 / 1.16 | 35.20 / 35.20 |
| Yes | 16 | 300 | 0.99 / 0.99 | 21.50 / 21.51 |
| Yes | 40 | 150 | 0.98 / 0.98 | 14.87 / 14.87 |
| Yes | 40 | 300 | 0.98 / 0.98 | 5.98 / 5.98 |

These are nominal placements at ratio 1. All three diagnostic sweeps preserve the failed controls. The 40 kN/m, 300 µs pair had the least slip among the valid responses. Its stiffness and damping are model inputs. Hardware measurements would be needed to establish that a real pad behaves this way.

### Grip recordings

[GitHub release](https://github.com/xeroxandrew/o-ring/releases/tag/station-grip) · [Run the sweeps](docs/cloud.md#coordinated-peeling) · [Open a private report](ARTIFACTS.md#open-a-private-report)

Each MP4 shows the first trial and links to its C++ revision. Watch the original drop and the full stroke for a before and after comparison. The passive pad videos show an invalid lift. The last four sweeps film the same nominal stroke on each plate. Their controls and refinements are in the measurement tables.

| Check | A | B |
|---|---|---|
| Initial seating | [hook-a-188b772b908f](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-a-188b772b908f.mp4) · [de67097](https://github.com/xeroxandrew/o-ring/commit/de670970d4e01d411a988c6f2a1e86ab3e44e822) | [hook-b-6a543ad76e1e](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-b-6a543ad76e1e.mp4) · [c2ea97f](https://github.com/xeroxandrew/o-ring/commit/c2ea97fc8d73eae2df8aa207d1a7a16e8f9d4dc3) |
| Original drop | [hook-a-d806c81bc7ce](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-a-d806c81bc7ce.mp4) · [8c846d7](https://github.com/xeroxandrew/o-ring/commit/8c846d7258453efb2b78828e455aebdae1cb8f99) | [hook-b-f4e0685c13e7](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-b-f4e0685c13e7.mp4) · [39601fe](https://github.com/xeroxandrew/o-ring/commit/39601fe03345ae5ded2249a25c11e2fa34cdec66) |
| Passive pads | [hook-a-4c1e17cfd1ca](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-a-4c1e17cfd1ca.mp4) · [98553fd](https://github.com/xeroxandrew/o-ring/commit/98553fdf9424c4ebf921f0bbc83e71abd5bf7a2c) | [hook-b-21d3897dceb9](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-b-21d3897dceb9.mp4) · [575634e](https://github.com/xeroxandrew/o-ring/commit/575634e70adb4a154c68dac8c75768148f42c482) |
| Seating after the script change | [hook-a-79b20b455467](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-a-79b20b455467.mp4) · [29ca210](https://github.com/xeroxandrew/o-ring/commit/29ca210f09d71cd5a06dd771e25c1b1490f0368e) | [hook-b-ee4bf273c5d0](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-b-ee4bf273c5d0.mp4) · [d93d2a0](https://github.com/xeroxandrew/o-ring/commit/d93d2a006f5d756eb38fbac36c9f1e557f9c1db3) |
| Jaw opening | [hook-a-5aae48d8c025](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-a-5aae48d8c025.mp4) · [b7ea7bf](https://github.com/xeroxandrew/o-ring/commit/b7ea7bfb0b0a4d2aa268c62843e1e1f876507d46) | [hook-b-905adf446a7c](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-b-905adf446a7c.mp4) · [e9d200f](https://github.com/xeroxandrew/o-ring/commit/e9d200f310a5fa9a8e28c79048d4c1b7ff5aedcb) |
| Full stroke and controls | [hook-a-101dee5b8576](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-a-101dee5b8576.mp4) · [1e30810](https://github.com/xeroxandrew/o-ring/commit/1e308107c5daedc025bcd36f8451d2885f845206) | [hook-b-8b840049e0c1](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-b-8b840049e0c1.mp4) · [b3edc03](https://github.com/xeroxandrew/o-ring/commit/b3edc03ac2e6e80275d3501a95d8e8207817d827) |
| Mesh refinement | [hook-a-084524c92754](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-a-084524c92754.mp4) · [2d20180](https://github.com/xeroxandrew/o-ring/commit/2d201808e84d22464fb4f925e4c370a57a59063b) | [hook-b-c5da261c9f2d](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-b-c5da261c9f2d.mp4) · [851912f](https://github.com/xeroxandrew/o-ring/commit/851912fedb75de57932596524302a146d4bead91) |
| Timestep refinement | [hook-a-ccb798fd5bec](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-a-ccb798fd5bec.mp4) · [7dc4d74](https://github.com/xeroxandrew/o-ring/commit/7dc4d74d30221a851f82f562c8660b45f0fabef7) | [hook-b-5abc13c454fe](https://github.com/xeroxandrew/o-ring/releases/download/station-grip/hook-b-5abc13c454fe.mp4) · [1391019](https://github.com/xeroxandrew/o-ring/commit/1391019078708f21b54cb3369991ffe329e32d75) |

## Coordinated peeling

This earlier comparison used passive jaws and a different pad response. See the [revised grip](#revised-grip) for the follow-up.

**The 6 mm lift cleared both plates with opposing grips. Both plates failed the default solver control.** The [script](PLAN.md#coordinated-peeling) seats two clips 180° apart and lifts one side first. It starts from a reset with a different mount from the [handoff](#second-arm-capture). Neither run attempted transfer to the tray.

### Clearance under the ring

The table shows the minimum distance from the bottom of the ring to the top of the plate during the 100 ms hold. A positive value means the whole circumference cleared the lip. We require at least 0.5 mm. The right clip always targeted 180 µm. The left clip used the commands below at 96 nodes, 25 µs and an impedance ratio of 5.

| Left insertion | A gap (mm) | B gap (mm) | A / B picker slip (µm) | A / B right slip (µm) |
|---|---:|---:|---:|---:|
| 180 µm | 3.170 | 2.670 | 16.28 / 16.28 | 12.42 / 12.42 |
| 145 µm | 3.150 | 2.650 | 19.76 / 19.76 | 12.42 / 12.42 |
| 145 µm, 50 µm outward | 3.146 | 2.646 | 20.04 / 20.04 | 12.41 / 12.41 |
| 145 µm, 50 µm inward | 3.154 | 2.654 | 19.49 / 19.49 | 12.42 / 12.42 |

The nominal ring stayed above the plate from 1040.05 ms on A and 1057.93 ms on B. The mean combined support during the hold was 9.81 mN on both plates, matching the weight of the 1 g ring. The left and right material points moved down 56.6 and 42.1 µm relative to the clips during the coordinated rise. The table measures additional slip during the stationary hold.

All 30 distinct primary cases cleared the groove at ratio 5. These cover the first three placements above at five settings each. The six sweeps produced 56 rows covering 44 distinct cases including controls. All 12 repeats matched. Moving inward was a separate 25 µs probe.

| Refinement | A | B | Largest change |
|---|---:|---:|---|
| 192 nodes or half-edge shift | 1.276% | 1.277% | Blade bend |
| 25 to 12.5 and 6.25 µs | 0.181% | 0.181% | Picker slip as a fraction of the 100 µm limit |

Across the primary cases, minimum hold clearance was 3.145 mm on A and 2.645 mm on B. Peak overlap reached 3.678 µm and the smallest corrected tool clearance was 31.61 µm. The largest hold slip was 20.22 µm. These comparisons test numerical convergence at a fixed contact setting.

### What changed with the contact model

With MuJoCo's elliptic friction cone, the [impedance ratio](PLAN.md#coordinated-peeling) affects how quickly a loaded contact slides. It applies to the whole scene. Tool and plate friction stayed at 0.70 and 0.45. Only the nominal 96-node placement at 25 µs was tested at all four ratios.

| Ratio | A / B minimum gap (mm) | Picker slip on A / B (µm) | Outcome |
|---:|---:|---:|---|
| 1 | −2.700 / −3.200 | Grip lost | Invalid impact |
| 5 | 3.170 / 2.670 | 16.28 / 16.28 | Clear |
| 10 | 3.223 / 2.723 | 6.40 / 6.40 | Clear |
| 20 | 3.244 / 2.744 | 2.85 / 2.85 | Clear |

At the default ratio of 1 the ring rose above the plate, fell back and overlapped the floor by 38.27 µm on A and 40.67 µm on B. The limit is 5 µm. Both ten-case `peel` sweeps failed. The impact fault prevents a reliable comparison after the drop. Physical pad properties and sliding under load still need calibration.

The stationary and 2.25 mm commands left both rings below the lip. At 3.25 mm, A cleared the plate by just 0.420 mm, below the 0.5 mm margin. On B, 12.4% of the ring briefly cleared the plate and none stayed clear through the hold.

### Earlier setups

The first setup used the handoff tools, 22.5° apart. Both clips stayed closed for a vertical stroke. As the near edge rose, the outer pads unloaded and the inner pads took the load. The opposite edge remained in the groove. The 34 mm stroke reached 110.94 µm of overlap on A and 108.13 µm on B, well over the 5 µm limit. Both runs are invalid. In the shorter 6 mm test the contact checks passed, but the clips lost continuous grip. The minimum fractions above the plate during the hold were 56.1% on A and 51.2% on B.

A second attempt used two straight mounts at 79°. The A trial stopped at 0.05 ms when arm speed reached 2.70 rad/s against a 2 rad/s limit. The final setup uses a 55° right wrist and a shorter version of the offset rail. A separate native test initially injected a slip before the measurement window. Moving the test impulse into the hold fixed the test. Neither interrupted build produced peel data.

### Peel recordings

[Run the sweeps](docs/cloud.md#coordinated-peeling) · [GitHub release](https://github.com/xeroxandrew/o-ring/releases/tag/station-peel)

Each MP4 links to the revision that generated it. The last three sweeps film the same nominal stroke per plate. Controls and refinements appear in the [measurement tables](ARTIFACTS.md#open-a-private-report).

| Check | A | B |
|---|---|---|
| Initial picker check | [hook-a-c5a777f67884](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-a-c5a777f67884.mp4) · [cc2fb69](https://github.com/xeroxandrew/o-ring/commit/cc2fb69e6b9675f0973f15f3f4e16637c55fb8db) | [hook-b-6718f5840be6](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-b-6718f5840be6.mp4) · [946ca0e](https://github.com/xeroxandrew/o-ring/commit/946ca0ebe7a81b8580dc798d609bffe5bc0aefcf) |
| Adjacent grips, invalid | [hook-a-9d498aad5f46](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-a-9d498aad5f46.mp4) · [46c201e](https://github.com/xeroxandrew/o-ring/commit/46c201ed8ef0c19fb6200baf64c167787feea321) | [hook-b-d826cc824c01](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-b-d826cc824c01.mp4) · [34b9dfc](https://github.com/xeroxandrew/o-ring/commit/34b9dfc7aad47b38e99bc0e098766b10c16f9079) |
| Mirrored build, picker check | [hook-a-65189ccbed90](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-a-65189ccbed90.mp4) · [adb5a0e](https://github.com/xeroxandrew/o-ring/commit/adb5a0e28561346053bb48b45cdce2739bdef310) | [hook-b-05f5b483df3b](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-b-05f5b483df3b.mp4) · [08521f4](https://github.com/xeroxandrew/o-ring/commit/08521f4b6bca5b5eb720430f126b533128df9493) |
| Offset build, picker check | [hook-a-305c5249d000](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-a-305c5249d000.mp4) · [13796d3](https://github.com/xeroxandrew/o-ring/commit/13796d38f1b3b2844b18420d890987ee23db90f7) | [hook-b-3541cb6d64e6](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-b-3541cb6d64e6.mp4) · [033ce15](https://github.com/xeroxandrew/o-ring/commit/033ce1537951a80953cac7e8cfe31de418cc4736) |
| Opposed lift | [hook-a-797287543a80](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-a-797287543a80.mp4) · [c8c859c](https://github.com/xeroxandrew/o-ring/commit/c8c859cae09df539d3b2ebee9a82ebe4d91489a5) | [hook-b-2786a04073a7](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-b-2786a04073a7.mp4) · [4baa9b0](https://github.com/xeroxandrew/o-ring/commit/4baa9b0e9fd5c5dbb9a0820c0a1910e75f847180) |
| Mesh comparison | [hook-a-3a9a75e3d186](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-a-3a9a75e3d186.mp4) · [f72b232](https://github.com/xeroxandrew/o-ring/commit/f72b232ea4ce0557eb9922c6d7af1f89718a0f46) | [hook-b-7e553c5228ca](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-b-7e553c5228ca.mp4) · [e9bd7ab](https://github.com/xeroxandrew/o-ring/commit/e9bd7abf4edaedf6881eda3045a36c6a058f2c49) |
| Timestep comparison | [hook-a-0ead1095ce04](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-a-0ead1095ce04.mp4) · [d37a07c](https://github.com/xeroxandrew/o-ring/commit/d37a07ce768b0ba2a006963d0d592065722a9b91) | [hook-b-87d70455e079](https://github.com/xeroxandrew/o-ring/releases/download/station-peel/hook-b-87d70455e079.mp4) · [b1466ad](https://github.com/xeroxandrew/o-ring/commit/b1466ad27f219659a090d34ac1ec4e1525067931) |

## Receiver contact and timestep

**Both plates passed the [handoff checks](PLAN.md#second-arm-capture) at 25 µs.** The receiver held the raised arc for 100 ms after the picker unloaded. Without friction the ring slipped free and peak overlap stayed below 5 µm. This resolves [#21](https://github.com/xeroxandrew/o-ring/issues/21) and [#22](https://github.com/xeroxandrew/o-ring/issues/22) in simulation. The rest of the ring stayed in the groove.

All 42 distinct primary trials held, including the six 50 µs baselines. The arc stayed at least 1.331 mm above its starting height during the final hold. Minimum corrected tool clearance was 13.09 µm on B. The ten receiver runs produced 110 rows covering 74 distinct cases. Repeats matched exactly. Six diagnostic rows exceeded the overlap limit, three on each plate.

### Choosing the reporting step

Receiver slip in µm on A / B, at 96 nodes. The shallow command leaves 145 µm of insertion. The outward offset is 50 µm.

| Step (µs) | 180 µm | 145 µm | 145 µm, outward |
|---:|---:|---:|---:|
| 50 | 28.14 / 28.14 | 60.95 / 60.94 | 59.89 / 59.89 |
| **25** | 34.07 / 34.06 | 71.90 / 71.90 | 70.99 / 70.99 |
| 12.5 | 36.00 / 36.00 | 75.47 / 75.47 | 74.59 / 74.59 |
| 6.25 | 36.56 / 36.55 | 76.50 / 76.49 | 75.61 / 75.61 |
| 3.125 | 36.71 / 36.70 | 76.77 / 76.76 | 75.91 / 75.90 |

With the revised pads, 50 µs understated slip at the shallow outward command by 15.73 µm on A and 15.72 µm on B against 6.25 µs. Both exceed the 10 µm limit. Comparing 25 µs against 3.125 µs, the largest differences were 4.92 and 4.91 µm. The last halving changed slip by at most 0.296 µm. Doubling the mesh to 192 nodes and shifting the 96-node mesh by half an edge at 25 µs each changed slip by less than 0.84 µm. All other refinement metrics passed the 10% limit.

The picker had little margin. It used 98.975 µm of its 100 µm allowance at the shallow outward command. Keep the 180 µm target and the 35 µm shallow limit. Receiver slip reached 76.770 µm. The picker carried zero load throughout each final hold.

### Contact during slip-out

The [original pads](#frictionless-release) exceeded the 5 µm limit around 897 ms, as the ring slid free. We reran the same frictionless stroke with different receiver stiffnesses, contact time constants and picker opening times. The table gives the deepest overlap at either receiving pad between 850 and 940 ms at a 12.5 µs step.

| Pad stiffness (N/m) | Time constant (µs) | Opening (ms) | A (µm) | B (µm) |
|---:|---:|---:|---:|---:|
| 4000 | 300 | 40 | 7.101 | 7.074 |
| 8000 | 300 | 40 | 6.911 | 6.814 |
| 4000 | 150 | 40 | 4.651 | 4.642 |
| 4000 | 300 | 25 | 6.649 | 6.693 |
| 4000 | 300 | 60 | 3.780 | 3.780 |
| **8000** | **150** | **40** | **3.637** | **3.850** |
| 8000 | 150 | 60 | 1.917 | 1.917 |
| 12000 | 100 | 40 | 2.436 | 2.336 |

Stiffening the receiver alone failed on both plates. Opening the picker over 60 ms reduced overlap with the original pads. The selected row preserves the 40 ms command and the nominal damping coefficient of 2.4 N s/m. The picker pads, slide springs and force limits stayed fixed. These tests establish numerical behavior for the chosen response. They do not identify the stiffness of a real pad.

At 897 ms with the original response, the outer and inner slides on A moved at +8.49 and −2.76 mm/s. Both pads still pressed on the ring at 17.27 and 19.81 mN. With the revised response, A peaked at 896.65 ms with only the outer pad loaded (12.63 mN). On B both pads still carried load at the peak (19.90 and 15.38 mN at 896.91 ms). Both plates lost the ring. Peak overlap alone does not describe the load history.

At both 12.5 and 6.25 µs the frictionless pads carried load at 850 ms and lost contact by 901 ms. The 6.25 µs peaks fell from 7.266 to 3.720 µm on A and from 7.278 to 3.595 µm on B. Parking the receiver produced zero receiver load. Restoring friction on the same fixture held the ring on both plates. Changing the groove time constant from 300 to 35 µs changed the supported measurements by at most 1.43% at the target depth.

### Receiver recordings

[Run the comparison](docs/cloud.md#second-arm-capture) · [Download the clips](https://github.com/xeroxandrew/o-ring/releases/tag/station-slip)

The slip-out clips slow the release by a factor of 50. The four handoff sweeps per plate replay the same nominal stroke at one fifth speed. Their different checks are in the [reports](ARTIFACTS.md#open-a-private-report). Each link pairs an MP4 with its source revision.

| Check | A | B |
|---|---|---|
| Picker seating | [hook-a-5e45393d4758](https://github.com/xeroxandrew/o-ring/releases/download/station-slip/hook-a-5e45393d4758.mp4) · [a6a1171](https://github.com/xeroxandrew/o-ring/commit/a6a11713b6f988f509a313b505cd27b0356f5017) | [hook-b-0f1a5e5ddf1d](https://github.com/xeroxandrew/o-ring/releases/download/station-slip/hook-b-0f1a5e5ddf1d.mp4) · [7aadc0a](https://github.com/xeroxandrew/o-ring/commit/7aadc0ad404391035324c507aeea7891b8b52ee5) |
| Frictionless drop | [hook-a-d1df60d41e98](https://github.com/xeroxandrew/o-ring/releases/download/station-slip/hook-a-d1df60d41e98.mp4) · [4c5d2ce](https://github.com/xeroxandrew/o-ring/commit/4c5d2cefe29e36e217ee44e8473104d16fcca695) | [hook-b-6ef81664f3c4](https://github.com/xeroxandrew/o-ring/releases/download/station-slip/hook-b-6ef81664f3c4.mp4) · [4a1ad59](https://github.com/xeroxandrew/o-ring/commit/4a1ad5967f6d2a2adf349d4eda6abc9ad804f459) |
| Handoff | [hook-a-5660adc8b209](https://github.com/xeroxandrew/o-ring/releases/download/station-slip/hook-a-5660adc8b209.mp4) · [d5894c3](https://github.com/xeroxandrew/o-ring/commit/d5894c3f42271b3f9a01b04738a5ad6a5b1a8bc9) | [hook-b-3dab6806b291](https://github.com/xeroxandrew/o-ring/releases/download/station-slip/hook-b-3dab6806b291.mp4) · [1a1c791](https://github.com/xeroxandrew/o-ring/commit/1a1c791563c56511387b3ac6c7e7607933206ce5) |
| Mesh and alignment | [hook-a-497545f48541](https://github.com/xeroxandrew/o-ring/releases/download/station-slip/hook-a-497545f48541.mp4) · [043c7c6](https://github.com/xeroxandrew/o-ring/commit/043c7c6bcfc2ed1e70ca96af7df8edba2de9fa25) | [hook-b-f2665c31569e](https://github.com/xeroxandrew/o-ring/releases/download/station-slip/hook-b-f2665c31569e.mp4) · [8d761e0](https://github.com/xeroxandrew/o-ring/commit/8d761e0bee61bd128d0d3f3ad77d6bb26afb7e4c) |
| Timestep sweep | [hook-a-5219ff70b443](https://github.com/xeroxandrew/o-ring/releases/download/station-slip/hook-a-5219ff70b443.mp4) · [8bd0c59](https://github.com/xeroxandrew/o-ring/commit/8bd0c5949b5a4c0b6800d4a426f1cbbfdca98f24) | [hook-b-1fe19e9b6a4f](https://github.com/xeroxandrew/o-ring/releases/download/station-slip/hook-b-1fe19e9b6a4f.mp4) · [3dfe101](https://github.com/xeroxandrew/o-ring/commit/3dfe1013e1aa578ad589d7c3ba386961e7f88395) |
| Finer reference | [hook-a-d56fd32b4948](https://github.com/xeroxandrew/o-ring/releases/download/station-slip/hook-a-d56fd32b4948.mp4) · [0756a1b](https://github.com/xeroxandrew/o-ring/commit/0756a1b92670955f17ff0f338edc0abf62813fa9) | [hook-b-0488d34a8864](https://github.com/xeroxandrew/o-ring/releases/download/station-slip/hook-b-0488d34a8864.mp4) · [e1eb96c](https://github.com/xeroxandrew/o-ring/commit/e1eb96c0906c66a75508f3c3059b3e73c2e86671) |

## Second-arm capture

**The receiver held the raised arc on both plates for 100 ms after the picker let go.** The original [capture test](https://github.com/xeroxandrew/o-ring/blob/station-capture/PLAN.md#second-arm-capture) failed its numerical checks. The frictionless control exceeded the 5 µm overlap limit and the 50 µs timestep understated slip. See the [follow-up measurements](#receiver-contact-and-timestep).

### Transfer at 50 µs

The picker aimed 180 µm below the ring centerline. The shallow command left 145 µm of insertion. The receiver closed 22.5° around the ring at a height of 950 µm. All four pads carried load together before the picker opened at 850 ms.

| Picker command | Shared grip (ms) | Picker released (ms) | A held (mm) | B held (mm) | A slip (µm) | B slip (µm) |
|---|---:|---:|---:|---:|---:|---:|
| Target | 38.40 | 879.65 | 1.494 | 1.494 | 30.99 | 30.98 |
| 35 µm high | 38.90 | 878.55 | 1.362 | 1.362 | 66.76 | 66.75 |
| 35 µm high and 50 µm outward | 37.15 | 880.25 | 1.365 | 1.365 | 65.65 | 65.68 |

Timing agreed across plates. Height is the minimum rise of the material under the receiver during the final hold. Slip measures its largest downward displacement relative to that wrist since the hold began. The 22,001 samples in each nominal trace show 1.701 mm of picker withdrawal and zero residual picker load. The two receiving pads averaged about 14.53 and 14.67 mN of normal force, with 4.91 mN net upward force on the ring.

At nominal picker depth, lowering the receiver to 800 µm gave a 1.592 mm hold with no measured downward slip. Raising it to 1000 µm gave a 1.433 mm hold with about 61 µm of slip. These two probes use only the base mesh and step.

### Mesh and timestep

All 36 distinct primary trials held the ring. Each plate had three commands at six settings. We used 96 nodes at four steps, then doubled the mesh density or shifted the mesh half an edge at 50 µs. Repeated rows matched exactly. Peak contact overlap was 3.963 µm. The smallest corrected tool clearance was 13.07 µm on B. The picker carried zero load throughout each receiver hold.

| At 6.25 µs | Picker slip A / B (µm) | Receiver slip A / B (µm) | Min receiver hold A / B (mm) |
|---|---:|---:|---:|
| Target | 80.10 / 80.09 | 37.49 / 37.48 | 1.472 / 1.472 |
| 35 µm high | 97.79 / 97.79 | 77.16 / 77.15 | 1.330 / 1.330 |
| 35 µm high and 50 µm outward | 98.93 / 98.93 | 76.15 / 76.15 | 1.333 / 1.333 |

Doubling the mesh changed receiver slip by at most 0.46 µm. Shifting the mesh changed it by less than 0.93 µm. Both comparisons passed the 10% test on all metrics. The timestep comparison failed. At the shallow outward command, reducing the step from 50 to 6.25 µs added 10.50 µm of slip on A and 10.46 µm on B. We allow less than 10 µm of change, one tenth of the slip allowance. The final halving from 12.5 to 6.25 µs changed slip by at most 0.62 µm. [#22](https://github.com/xeroxandrew/o-ring/issues/22) records the original timestep failure.

### Frictionless release

We ran the controls with a 35 µs contact time constant across the groove. Changing the plate response alone changed the supported results by at most 1.43% against the original 300 µs fixture at the same step. The parked receiver never touched the ring. In all four parked trials the picker released and the arc fell to the floor.

| Receiver | Held on A and B | Peak overlap A / B at 12.5 µs | Peak overlap A / B at 6.25 µs |
|---|---|---:|---:|
| Parked | No | 3.862 / 3.862 µm | 3.868 / 3.868 µm |
| Frictionless | Invalid | 7.101 / 7.074 µm | 7.266 / 7.278 µm |
| Normal friction | Yes | 3.755 / 3.755 µm | 3.754 / 3.754 µm |

The frictionless receiver lost the ring on both plates. Its largest overlap was at a receiving pad at 897.00 ms and 896.95 ms respectively, after the picker unloaded. Neither timestep resolves slip-out within the 5 µm limit. [#21](https://github.com/xeroxandrew/o-ring/issues/21) records the original contact fault. We cannot infer a minimum friction coefficient from these trials.

### Earlier attempts

The first setup put the two link 4 housings into contact at reset. All eight A trials failed. Extending the rigid stem 110 mm horizontally separated the wrists. Both plates then transferred the load with 51 N/m receiver springs and an 800 µm approach. The 600 µm and frictionless trials contacted surfaces outside the pads. The parked receiver let the ring fall with about 21 µm of peak overlap.

The final design uses 58 N/m receiver springs and a 950 µm approach. We changed both together, so these results cannot isolate the effect of spring stiffness. The simulation assumes a rigid stem, a known fixture pose, critical blade damping and a fixed ring cross section. The measurements apply to the raised arc. The rest of the ring stays in the groove.

The first combined refinement run hit its time limit and produced no result. We split the sweep into [three runs per plate](https://github.com/xeroxandrew/o-ring/blob/station-capture/docs/cloud.md#second-arm-capture). The six final runs produced 70 rows with 54 distinct cases including controls and height probes. Each recorded stroke matched its reset replay. All 15 native tests passed on each build.

### Handoff recordings

Each clip shows the first case at one fifth speed. The labels describe the whole sweep. Controls and off-center cases appear in the measurements only. The [index](ARTIFACTS.md) links each run to the recorded stroke. Repeated seating and nominal clips can be identical.

| Trial | Recording | Source |
|---|---|---|
| A seating, original mount | [hook-a-e32e317bb207 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-e32e317bb207.mp4) | [778762c](https://github.com/xeroxandrew/o-ring/commit/778762c99f2f3144ca0bf7761ae48c63a9de4c76) |
| B seating, original mount | [hook-b-d794937edf2a (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-b-d794937edf2a.mp4) | [f38741a](https://github.com/xeroxandrew/o-ring/commit/f38741a43594b34c91957e241234c0bffe7adee7) |
| A rejected, wrist collision | [hook-a-a4d81174dce4 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-a4d81174dce4.mp4) | [d6dce49](https://github.com/xeroxandrew/o-ring/commit/d6dce4956fb5a764c5f8df7d44369242c0a8a84b) |
| A seating, offset stem | [hook-a-08e9067a9435 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-08e9067a9435.mp4) | [ad2570f](https://github.com/xeroxandrew/o-ring/commit/ad2570f0468e46ce63728008dcfe81004af7e4bd) |
| B seating, offset stem | [hook-b-a58a6cfc6fd2 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-b-a58a6cfc6fd2.mp4) | [fccdb61](https://github.com/xeroxandrew/o-ring/commit/fccdb619283f435283e7f0253bd9cfbf5f9828b2) |
| A transfer, failed controls | [hook-a-3372bc2f4384 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-3372bc2f4384.mp4) | [439a539](https://github.com/xeroxandrew/o-ring/commit/439a539bed1ce81fecdbbdc2ca2b483742f7a2da) |
| B transfer, failed controls | [hook-b-aa2e8ab88e1f (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-b-aa2e8ab88e1f.mp4) | [1bb858d](https://github.com/xeroxandrew/o-ring/commit/1bb858d472ebe1d10df24126a6899a540a70a0ce) |
| A seating, paired control | [hook-a-218d8e36151c (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-218d8e36151c.mp4) | [a88fbe8](https://github.com/xeroxandrew/o-ring/commit/a88fbe80a95200a1edbd94ea9940c6ec2343d340) |
| B seating, paired control | [hook-b-272349087e88 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-b-272349087e88.mp4) | [14d210c](https://github.com/xeroxandrew/o-ring/commit/14d210c0274bee9902d39b82631fc1570e6433df) |
| A transfer, coarse frictionless control | [hook-a-c3005ff679ff (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-c3005ff679ff.mp4) | [e2e05a3](https://github.com/xeroxandrew/o-ring/commit/e2e05a39751cda74003b6f1c37a2ffee97258de2) |
| A seating, matched controls | [hook-a-6b3363aec814 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-6b3363aec814.mp4) | [b6c9d56](https://github.com/xeroxandrew/o-ring/commit/b6c9d5627718b8e1edee782d43e078e44c1c3f6b) |
| B seating, matched controls | [hook-b-2dbb173900d8 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-b-2dbb173900d8.mp4) | [c610be0](https://github.com/xeroxandrew/o-ring/commit/c610be058ca627ac3062fc7c82744846eab512a6) |
| A transfer, frictionless fault | [hook-a-3620ba28d235 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-3620ba28d235.mp4) | [7c7bb60](https://github.com/xeroxandrew/o-ring/commit/7c7bb6023e2b44bb3632ce4c03cfa82baeedcbfd) |
| B transfer, frictionless fault | [hook-b-9f2d4f6fc859 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-b-9f2d4f6fc859.mp4) | [6d13288](https://github.com/xeroxandrew/o-ring/commit/6d13288bd14e8b7f9e8e85a47db6804277cbf43b) |
| A seating, split sweeps | [hook-a-8d30733e6bda (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-8d30733e6bda.mp4) | [92540a3](https://github.com/xeroxandrew/o-ring/commit/92540a37da93e5c89c4226651bd63f9f9a73f993) |
| B seating, split sweeps | [hook-b-643c4bd7d320 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-b-643c4bd7d320.mp4) | [0855040](https://github.com/xeroxandrew/o-ring/commit/0855040df229e21a1bc6ff217d1aebeada4bd84f) |
| A capture and controls | [hook-a-9743e0fb9ecf (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-9743e0fb9ecf.mp4) | [faff892](https://github.com/xeroxandrew/o-ring/commit/faff8927598b62f8396bb83dd355085380756ebb) |
| B capture and controls | [hook-b-1ad315f3a2c4 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-b-1ad315f3a2c4.mp4) | [859916c](https://github.com/xeroxandrew/o-ring/commit/859916cf01ef9569d559792f62a50c7519e4ea01) |
| A mesh and alignment | [hook-a-8c5f6cb9423b (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-8c5f6cb9423b.mp4) | [10630f6](https://github.com/xeroxandrew/o-ring/commit/10630f6f766cebf91db93d67f50ed07f249c38f6) |
| B mesh and alignment | [hook-b-8d0a31841024 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-b-8d0a31841024.mp4) | [641a9c9](https://github.com/xeroxandrew/o-ring/commit/641a9c96a7b9117a4a629146b6aaea327f4eded9) |
| A timestep refinement | [hook-a-fd53ad9b0d90 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-a-fd53ad9b0d90.mp4) | [a6ab3a9](https://github.com/xeroxandrew/o-ring/commit/a6ab3a93995730588c8f489badedd1648781e247) |
| B timestep refinement | [hook-b-481f302bcdd8 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-capture/hook-b-481f302bcdd8.mp4) | [acbb07d](https://github.com/xeroxandrew/o-ring/commit/acbb07deefe4b9cad162e1f386bf3741c25059fc) |

## Shallow insertion limit

**A 35 µm upward error passed all 30 checks at that height.** That leaves a commanded seat 145 µm below the ring centerline. With the clip 50 µm outward, the worst slip was 98.93 µm against the 100 µm limit. A 37.5 µm upward error at the same radial offset failed on both plates. Keep the original 180 µm seat as the target.

### Where the decision changes

Each cell gives the last passing and first failing height errors in µm. A and B gave the same brackets. The [scan](PLAN.md#shallow-insertion-limit) used critical damping, 96 nodes and a 100 ms hold. At 50 µs the 192-node scan gave the same brackets.

| Radial shift | 50 µs | 25 µs | 12.5 µs | 6.25 µs |
|---|---:|---:|---:|---:|
| 50 µm inward | 47.5 / 50 | 42.5 / 45 | 42.5 / 45 | 40 / 42.5 |
| Centered | 45 / 47.5 | 40 / 42.5 | 37.5 / 40 | 35 / 40 |
| 50 µm outward | 42.5 / 45 | 37.5 / 40 | 35 / 37.5 | 35 / 37.5 |

The finest grid sampled fewer heights. We did not test 37.5 µm centered at 6.25 µs. A wider bracket there reflects the sampling interval.

Doubling the mesh changed slip by at most 0.185 µm across 42 paired trials at 50 µs. For the original six failures at 50 µm high, both meshes also failed at 25 µs. At 96 nodes, reducing the step from 50 to 6.25 µs added 3.17–3.48 µm of slip and changed 14 of 30 decisions. The final halving added 0.175–0.192 µm. That still changed both inward trials at 42.5 µm high. We have no 192-node scan at the finest timestep.

All 208 depth trials, including repeats, passed the contact checks. Both pads stayed loaded and rise stayed above 1.30 mm. Of those trials, 108 exceeded the slip limit. Minimum corrected tool clearance was 28.17 µm on A and 13.49 µm on B. The offsets are commands at the clip midpoint. Tracking error reached 21.07 µm.

### Sensitivity to blade damping

We changed only the [blade damper](src/physics/blade.h) at each placement and timestep. At 3% of critical damping, six of twelve trials exceeded the 5 µm overlap limit. Overlap reached 25.17 µm. Both damping sweeps failed the numerical screen. Exclude the 3% setting from the slip comparison.

The other 48 trials passed the numerical checks. At a given placement and timestep, 25%, 50%, 100% and 150% of critical damping gave the same hold decision. These are the slip ranges across those four settings and both plates.

| Command | Timestep (µs) | Slip (µm) | Hold |
|---|---:|---:|---|
| Centered, 40 µm high | 50 | 96.971–97.107 | Pass |
| Centered, 40 µm high | 25 | 99.433–99.471 | Pass |
| Centered, 40 µm high | 12.5 | 100.127–100.134 | Fail |
| Centered, 40 µm high | 6.25 | 100.310–100.313 | Fail |
| 50 µm outward, 50 µm high | 50 | 102.951–103.095 | Fail |
| 50 µm outward, 50 µm high | 12.5 | 106.292–106.299 | Fail |

All ten recordings replayed identically after reset. Each build passed 14 native tests. The damping clips show the 50 µs case, which passes even though finer steps fail.

These results bracket a simulated command limit. The two damping probes do not cover every depth. Actual mount damping and local rubber flattening remain unmeasured.

### Depth recordings

The clips show the first 96-node case of each sweep at 50 µs and one fifth speed. Each lift ends with a one-second freeze on the measured slip. The [index](ARTIFACTS.md) links the other cases to the same recording.

| Recorded command | Recording | Source |
|---|---|---|
| A - seating control | [hook-a-27095cc82e1f (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-depth/hook-a-27095cc82e1f.mp4) | [1344d49](https://github.com/xeroxandrew/o-ring/commit/1344d496e93fda2a888513badb605de74d4f9deb) |
| B - seating control | [hook-b-418ad352ae91 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-depth/hook-b-418ad352ae91.mp4) | [24a239b](https://github.com/xeroxandrew/o-ring/commit/24a239bbfc8ab54f1d7078fa953f799f6ca9138e) |
| A - 50 um outward, 50 um high | [hook-a-ae5a9bf254dc (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-depth/hook-a-ae5a9bf254dc.mp4) | [15ac9a1](https://github.com/xeroxandrew/o-ring/commit/15ac9a17d5f937256f89e6a1f6b02069aa72cd89) |
| B - 50 um outward, 50 um high | [hook-b-c5a0d08520a1 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-depth/hook-b-c5a0d08520a1.mp4) | [253f6d4](https://github.com/xeroxandrew/o-ring/commit/253f6d40babad3c6c458a2fe6372cf1c46e9b5cf) |
| A - centered, 50 um high | [hook-a-67db95af399a (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-depth/hook-a-67db95af399a.mp4) | [5618704](https://github.com/xeroxandrew/o-ring/commit/5618704e89f88c8c26d4ec6ebe6471679468ea12) |
| B - centered, 50 um high | [hook-b-bdd70d8db29b (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-depth/hook-b-bdd70d8db29b.mp4) | [f224fe7](https://github.com/xeroxandrew/o-ring/commit/f224fe7a35ca5bb80569227b7328bdde86d7efa9) |
| A - 50 um inward, 50 um high | [hook-a-e5ffb5000f21 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-depth/hook-a-e5ffb5000f21.mp4) | [cd799fe](https://github.com/xeroxandrew/o-ring/commit/cd799fee1f7d70e12e6f4265e5426981ff5bc7e3) |
| B - 50 um inward, 50 um high | [hook-b-a3acdb4566b8 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-depth/hook-b-a3acdb4566b8.mp4) | [41cd144](https://github.com/xeroxandrew/o-ring/commit/41cd1443e91d4f33a9927dbce4d853a7a4c22b7e) |
| A - centered, 40 um high, damping ratio 0.5 | [hook-a-e6c9710fa267 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-depth/hook-a-e6c9710fa267.mp4) | [f4f12f5](https://github.com/xeroxandrew/o-ring/commit/f4f12f55522b1033eb742e1deadb09b043114409) |
| B - centered, 40 um high, damping ratio 0.5 | [hook-b-381dbf9eefe1 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-depth/hook-b-381dbf9eefe1.mp4) | [2c1879b](https://github.com/xeroxandrew/o-ring/commit/2c1879b783e34b1fa08757f8e1f80f1db4839be0) |

## Blade compliance

**Seating depth limited retention on both plates.** With a damped mount the clip passed all ten placement checks per plate. Seating 50 µm too shallow exceeded the 100 µm slip limit.

### What changed under load

The [simulated bench test](src/simulation/extraction.cpp) applied 7 and 14 mN to each pad. The blade tips moved 5.390 and 10.782 µm relative to their slides and returned within 0.1 µm after unloading. The [one-hinge approximation](PLAN.md#blade-compliance) matches the end-loaded cantilever by construction. This check verifies the implementation.

On A, the original stroke with 3% modal damping reached 14.08 µm of overlap at 50 µs. Slowing insertion brought that down to 3.54 µm, but at 12.5 µs overlap rose to 23.63 µm and the refinement error reached 48.92%. Both sweeps failed the 5 µm limit.

We kept the slower stroke and modeled a critically damped mount. Both plates passed all 12 seating checks. The two blades averaged about 10.1 and 9.9 µm of deflection during preload. The combined pad load fell from 27.01 mN with rigid blades to 26.00 mN. Peak bend ranged from 9.20 to 11.16 µm across the 220 and 180 GPa cases. Halving the timestep from 12.5 to 6.25 µs changed the nominal seating metrics by less than 0.013% on either plate.

### Placement and hold

Each of the ten [placement commands](PLAN.md#placement-errors) kept both pads loaded on both plates from lift onset through the 100 ms hold. We shifted the wrist ±50 µm radially or tangentially, changed depth by ±25 µm, then tested all four combinations of ±25 µm radial and depth error.

| Plate | Nominal held rise (mm) | Nominal slip (µm) | Lowest held rise (mm) | Most slip (µm) | Smallest corrected clearance (µm) |
|---|---:|---:|---:|---:|---:|
| A | 1.355 | 77.50 | 1.331 | 90.29 | 31.69 |
| B | 1.355 | 77.50 | 1.331 | 90.29 | 14.04 |

The last three columns cover the ten offsets at 96 nodes and 50 µs. Moving 25 µm outward and 25 µm up gave the most slip. Moving 50 µm outward gave the least clearance. Slip measures the drop in local ring height relative to the clip midpoint during the hold. Required rise is 0.5 mm and allowable slip is 100 µm.

The clear control never touched the ring. Without friction the pads lost their grip 74.65 ms into the lift. Both stiffness variants and the rigid reference retained the ring. For the nominal lift, the largest changes on either plate were 0.35% with 192 nodes, 1.43% with a half-edge rotation and 2.60% at 6.25 µs. Slip changes use the 100 µm limit as their scale.

### Where the clip slipped

Pitch changes of ±0.5° passed. Seating 50 µm deeper also passed at all three radial positions. Seating 50 µm shallower left both pads loaded and at least 1.306 mm of rise, but exceeded the slip limit in all six cases.

| Radial command | A slip (µm) | B slip (µm) |
|---|---:|---:|
| 50 µm inward | 100.421 | 100.419 |
| Centered | 101.889 | 101.888 |
| 50 µm outward | 103.005 | 103.005 |

For the 50 µm outward command at nominal depth, the smallest corrected clearance on B fell from 14.04 to 13.61 µm at 192 nodes. At 96 nodes and 25 µs it was 13.86 µm. All three passed. On both plates the change in the checked load, bend and lift metrics stayed below 2% for these repeats.

The six sweeps for the damped mount passed the numerical checks in all 102 trials, including controls and repeats. The maximum overlap was 3.87 µm. Mean preload deflection agreed with load divided by blade stiffness within 0.36%. The largest estimated bending stress was 48.02 MPa. The six slip failures disqualify the wider placement range. All eight recorded strokes replayed identically after reset and passed 14 native tests.

Treat the offsets as commands at the clip midpoint. Tracking error reached 21.08 µm and the jaws moved passively. The shallow trials used a 50 µs step. The smallest slip excess was 0.42 µm, less than the 2.60 µm change in nominal slip under timestep refinement. The [depth scan](#shallow-insertion-limit) repeats those cases at finer steps. The model assumes a damped mount and a ring with a fixed circular section. Measure the actual damping and local rubber compression before relying on these clearances.

### Blade recordings

Each [recording](ARTIFACTS.md) shows the nominal stroke at one fifth speed. The other cases share its measurement bundle. A failed sweep can have a successful nominal stroke.

| Sweep | Recording | Source |
|---|---|---|
| A - original approach, excess overlap | [hook-a-582c13e3b6a3 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-blades/hook-a-582c13e3b6a3.mp4) | [22604ff](https://github.com/xeroxandrew/o-ring/commit/22604ff1b4d54331f2e37d2a0eabe6942f106b36) |
| A - slow approach, fine step failure | [hook-a-2bbf8d9cb35a (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-blades/hook-a-2bbf8d9cb35a.mp4) | [61fcfd9](https://github.com/xeroxandrew/o-ring/commit/61fcfd9afaeb79e4f91e3ae8033ce5416e41a77d) |
| A - damped mount, seated | [hook-a-3fab9a4b1298 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-blades/hook-a-3fab9a4b1298.mp4) | [96458ae](https://github.com/xeroxandrew/o-ring/commit/96458ae49991a8cee02b298772cf429096accc34) |
| B - damped mount, seated | [hook-b-dc3bf641dadf (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-blades/hook-b-dc3bf641dadf.mp4) | [5dcf66c](https://github.com/xeroxandrew/o-ring/commit/5dcf66c789791d2562b9f71f60835b750a092348) |
| A - placement, retained | [hook-a-e727b528cd20 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-blades/hook-a-e727b528cd20.mp4) | [0642969](https://github.com/xeroxandrew/o-ring/commit/06429698eb6f2117403b4d42c83bbad3ad53976f) |
| B - placement, retained | [hook-b-db1dde83e2a0 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-blades/hook-b-db1dde83e2a0.mp4) | [023c9c6](https://github.com/xeroxandrew/o-ring/commit/023c9c6e1547929598316d0e8bd18493de45346e) |
| A - margin, three slip failures | [hook-a-1057ba2ddfa8 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-blades/hook-a-1057ba2ddfa8.mp4) | [04c4209](https://github.com/xeroxandrew/o-ring/commit/04c42099989892ae0d1891d49ceb67d257da7e67) |
| B - margin, three slip failures | [hook-b-e00eda374bb0 (MP4)](https://github.com/xeroxandrew/o-ring/releases/download/station-blades/hook-b-e00eda374bb0.mp4) | [510f765](https://github.com/xeroxandrew/o-ring/commit/510f765e9d6f7e36c9980fe9f8ae38817839c32a) |

## Loaded rise

A [passive opposing finger](models/tools/clip.xml) held the ring on both plates for 100 ms in simulation. The original hook still slipped after rolling inward. A steeper probe cleared the rim on B.

### How the clip held the ring

The [two sliding pads](PLAN.md#passive-opposing-finger) straddle the ring as the wrist descends. The arm seats them 180 µm below the equator, where the springs push them inward. The arm then commands a 1.5 mm lift over 120 ms. Both pads must stay loaded and the local ring rise must remain at least 0.5 mm for the entire 100 ms hold. Slip relative to the tool must stay within 100 µm.

| Plate | Peak rise (mm) | Minimum held (mm) | Slip (µm) | Hold (ms) | Mean upward (mN) | Mesh | Step | Rotation |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| A | 1.430 | 1.349 | 79.52 | 100 | 4.616 | 0.90% | 1.95% | 1.52% |
| B | 1.430 | 1.349 | 79.52 | 100 | 4.616 | 0.90% | 1.95% | 1.52% |

On both plates, the 180 µm seat passed with 96 and 192 nodes, a 25 µs step, a half-edge rotation and both 50 µm radial offsets. Across those 12 trials the minimum held rise was 1.345 mm and maximum slip was 81.47 µm. Both pads stayed loaded from the start of the lift through the hold. No blade, plate or slide-limit contact aided the lift.

The clear pass missed. Removing tool friction eliminated the lift. Stopping at the equator left about 167 µm of slip. On A, inserting 100 µm below center gave 122 µm of slip. Deeper seats at 260 and 380 µm failed the frictionless seating control before lift testing. Both runs registered contact outside the two pads.

All 16 recorded trials reproduced after reset and passed 13 CTests. The model assumes rigid 76 µm blades and a rod with a fixed cross section. In the final clip trials the smallest swept clearance was 15.51 µm on B with the clip shifted 50 µm outward. The [flexible blade tests](#blade-compliance) revisit that gap.

### Fixed hook

The [inward roll](PLAN.md#inward-roll) extended contact intermittently. Its mean force on the ring still pointed down. Every fixed-hook stroke lost the ring. The largest loaded rise across the two sweeps was below 0.1 µm, far below the 5 µm contact tolerance.

| Plate | Stroke | First loss (ms) | Last load (ms) | Peak upward (mN) | Mean upward (mN) | Peak radial (mN) |
|---|---|---:|---:|---:|---:|---:|
| A | Vertical | 6.80 | 10.30 | 0.358 | −0.0667 | 4.86 |
| A | Roll | 10.20 | 33.70 | 0.485 | −0.0272 | 8.67 |
| B | Vertical | 6.80 | 10.20 | 0.358 | −0.0667 | 4.86 |
| B | Roll | 8.75 | 33.15 | 0.496 | −0.0268 | 8.82 |

Times here start at lift onset. Subtract 180 ms from the timestamps in `validation.csv`. The 96-node trial samples every 50 µs. Refining to 192 nodes moved first loss to 8.35 ms on A and 10.00 ms on B. All 18 cases passed the contact checks.

### Probe clearance

At 79°, the probe shaft struck `rim_63` on B at 41.95 ms. The [original failure](https://github.com/xeroxandrew/o-ring/issues/13) reproduced on both meshes. The first active pair was `left_terminal+rim_63`. The table gives the minimum swept clearance for the 50 µm outward offset. Reactions are the magnitude of the force at the first rigid contact.

| Plate | Pitch | Nodes | Tip (µm) | Shaft (µm) | Reaction (N) |
|---|---:|---:|---:|---:|---:|
| B | 79° | 96 | 98.85 | −0.26 | 7.79 |
| B | 79° | 192 | 98.85 | −0.26 | 7.74 |
| B | 83° | 96 / 192 | 98.75 | 24.14 | 0 |
| A | 83° | 96 / 192 | 98.75 | 85.06 | 0 |

The [steeper approach](PLAN.md#probe-clearance) passed all 18 cases and kept the same tool geometry. The probe still slipped. Both [flank sweeps](PLAN.md#side-contact) passed first, with less than 0.65% change in the forces under refinement.

### Recordings

Each [recording](https://github.com/xeroxandrew/o-ring/releases/tag/station-roll) shows the nominal 96-node trial at one fifth speed. The offset strikes and matched controls are in the [trial tables](ARTIFACTS.md#open-a-private-report).

| Video | Source |
|---|---|
| [A · flank](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-a-cfbfa84a3e81.mp4) | [89ec163](https://github.com/xeroxandrew/o-ring/commit/89ec163d7c28a5f56900b2193388fa2b67e89f21) |
| [B · flank](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-b-ec74fc32213a.mp4) | [50b425d](https://github.com/xeroxandrew/o-ring/commit/50b425d6692cb536573d467ef26a35218f7ca6ef) |
| [B · probe at 79°, offset strike](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/probe-b-ed4373f704ea.mp4) | [d6b416b](https://github.com/xeroxandrew/o-ring/commit/d6b416b40326971bb37ebe3fbfa9e7ab6829c7d4) |
| [B · probe at 83°](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/probe-b-45a1a50030e5.mp4) | [83da6e3](https://github.com/xeroxandrew/o-ring/commit/83da6e3d65332376c9eb7f22947f26e84381b0cd) |
| [A · probe at 83°](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/probe-a-7e1010efef1c.mp4) | [44503ce](https://github.com/xeroxandrew/o-ring/commit/44503ce79cec8567654b3aad89e06a21c1a03a85) |
| [A · inward roll](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-a-8c0e01d1f525.mp4) | [52e6c92](https://github.com/xeroxandrew/o-ring/commit/52e6c921e1c1732cd28f6096970dd1d55e0dd270) |
| [B · inward roll](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-b-b5078c576f1d.mp4) | [392d58f](https://github.com/xeroxandrew/o-ring/commit/392d58faf7f479f5ee6d2629fbe2043019a47079) |
| [A · 380 µm seat, failed frictionless control](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-a-8a6602dad18c.mp4) | [bce478d](https://github.com/xeroxandrew/o-ring/commit/bce478de00954204257bd3f87a379ced2429f524) |
| [A · 260 µm seat, failed frictionless control](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-a-5cae0f1abe8e.mp4) | [b464595](https://github.com/xeroxandrew/o-ring/commit/b464595ba51e14a662ed3efc536a530305d05bdb) |
| [A · 100 µm seat](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-a-f57edb37e6c5.mp4) | [0b42a88](https://github.com/xeroxandrew/o-ring/commit/0b42a887f05e8fdb2cec3eeaa22a04d9f39923ac) |
| [B · 100 µm seat](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-b-2620c9832146.mp4) | [f816c05](https://github.com/xeroxandrew/o-ring/commit/f816c05843a4a8ffb7a697f5144516b00665ba8a) |
| [A · 100 µm seat, excess slip](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-a-bf943cf6b0d7.mp4) | [ce7ead7](https://github.com/xeroxandrew/o-ring/commit/ce7ead768df162d40c024ec0e1303b84297d9fa3) |
| [A · 180 µm seat](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-a-2b2112e357ac.mp4) | [d8e439f](https://github.com/xeroxandrew/o-ring/commit/d8e439f46db39fc2a4aa5533e506fa757f1ecc39) |
| [B · 180 µm seat](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-b-2a1546e8c7e5.mp4) | [ed31e95](https://github.com/xeroxandrew/o-ring/commit/ed31e95c6dc934c4c677586ebad02210d1e8ddbf) |
| [A · 180 µm seat, retained](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-a-1cd0403e41e7.mp4) | [a470d2b](https://github.com/xeroxandrew/o-ring/commit/a470d2bb248881315d0c487f26aed3725df1ae10) |
| [B · 180 µm seat, retained](https://github.com/xeroxandrew/o-ring/releases/download/station-roll/hook-b-dce198f09b21.mp4) | [3e33cf0](https://github.com/xeroxandrew/o-ring/commit/3e33cf03a31e4c777c0e3346c4d117afeb029a20) |

## Scripted lift and retention

**The original vertical retreat lost the ring on both plates.** Both tools engaged the outer flank, then lost contact within the first 11 ms of a 120 ms lift. The ring stayed in the groove.

| Video | Source | Tool rise | Last load | Retention | Outcome | Valid trials |
|---|---|---:|---:|---:|---|---:|
| [A · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-a-2777ab6833cb.mp4) | [a0a98c1](https://github.com/xeroxandrew/o-ring/commit/a0a98c19c827060df19a232c62080bcdcdcafebb) | 1.510 mm | 188 ms | 0 ms | slip | 8 / 8 |
| [B · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-b-b2e1cbf004f6.mp4) | [7456b9f](https://github.com/xeroxandrew/o-ring/commit/7456b9f85a96b73120ec3ab802aa5a741d028cde) | 1.510 mm | 189 ms | 0 ms | slip | 8 / 8 |
| [A · probe](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/probe-a-d22eb6f4a219.mp4) | [f323ef3](https://github.com/xeroxandrew/o-ring/commit/f323ef3a32830b1f0e2fb30d601f1976942e7200) | 1.512 mm | 190 ms | 0 ms | slip | 8 / 8 |
| [B · probe](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/probe-b-ce7a2929fe36.mp4) | [7f2486e](https://github.com/xeroxandrew/o-ring/commit/7f2486edefb6c94138539d438fe1ca1ce44d525a) | 1.512 mm | 190 ms | 0 ms | slip | 7 / 8 |

Tool rise is the change in tip height between 180 and 400 ms. Last load is the last 1 ms sample above 0.1 µN. The [C++ trial](src/simulation/extraction.cpp) checks retention every physics step. The ring must stay at least 0.5 mm above its starting height while loaded for the full 100 ms hold and lose at most 0.1 mm relative to the tip. A valid trial can end in a slip.

The four nominal strokes reproduced after reset. All used the same [C++ sources](https://github.com/xeroxandrew/o-ring/commit/0af3ad48d5a319682b39b1e63ce2832b9bc48ead) and passed all 13 CTests. The upward reaction reached about 0.33 mN in the sampled traces and quickly disappeared. Across the lift sweeps the largest loaded rise was below 0.021 µm. The 5 µm contact tolerance precludes resolving a lift that small. The [refinement check](PLAN.md#scripted-lift-and-retention) compares forces and outcomes in this regime.

**One of 32 lift cases failed the contact checks.** Moving the probe contact radius 50 µm outward on B triggered two unintended rigid-contact steps. Peak normal load on the ring reached 14.0 mN and overlap reached 3.45 µm. The `plate_steps` column counts all rigid contacts, so the original sweep could not identify the pair. The [instrumented replay](#probe-clearance) isolated it. The B probe sweep failed even though its nominal run was valid. The video shows the nominal stroke. The offset failure is in the [private report](ARTIFACTS.md#open-a-private-report).

### Side contact

The [rounded hook](models/tools/pads.xml) has two bearing surfaces 2 mm apart. Orange marks the tip, teal the heel. Both flank sweeps passed before the first lift. During the 150–180 ms preload, the four force columns show mean loads in mN. Positive radial force points inward. Negative vertical force pushes down.

| Video | Source | Tip | Heel | Radial | Vertical | Mesh | Step | Rotation |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| [A · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-a-22cd8df30414.mp4) | [0af3ad4](https://github.com/xeroxandrew/o-ring/commit/0af3ad48d5a319682b39b1e63ce2832b9bc48ead) | 2.866 | 2.848 | 4.835 | -3.059 | 0.020% | 0.120% | 0.646% |
| [B · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-b-d0eae1667327.mp4) | [dc77fd3](https://github.com/xeroxandrew/o-ring/commit/dc77fd376264b3e14115c41c9fbb6e4ad281eded) | 2.866 | 2.847 | 4.835 | -3.059 | 0.020% | 0.120% | 0.645% |

Each percentage is the largest change in those four forces. The [tests](PLAN.md#side-contact) compare 96 and 192 nodes, 50 and 25 µs timesteps and a half-edge rotation separately. Both pads stayed loaded. Peak overlap stayed below 0.76 µm, the frictionless controls had zero tangential load and the clearance passes never touched the ring. Neither plate saw an unintended strike.

The first build stopped in CTest. The single-contact path skipped initialization. After fixing it, [the heel carried the entire load](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-a-16a194b96b4d.mp4) on the reference mesh at [f713b21](https://github.com/xeroxandrew/o-ring/commit/f713b217b2cfdd79b292871a3851c546671fcc41). A vertical wrist hit a motion limit. At 79° pitch, [wrist roll and velocity feedforward](https://github.com/xeroxandrew/o-ring/releases/download/station-retention/hook-a-0a929e7c8b18.mp4) at [0b3bd74](https://github.com/xeroxandrew/o-ring/commit/0b3bd7404ab1970d154cb2a47b6e7e794b45f029) loaded both pads, but the combined 5.29 mN missed the 5.4 mN minimum. Increasing the response to total force error brought both plates to 5.71 mN against a 6 mN request.

The 61° approach tests a vertical retreat from a loaded outer flank. This hook cannot close around the ring, and the fixed-radius rod cannot flatten locally. The [follow-up](#loaded-rise) tests both the roll and the opposing finger.

## Mesh convergence

**Both tools passed on A and B.** In [#9](https://github.com/xeroxandrew/o-ring/issues/9), refining the ring from 96 to 192 nodes changed hook hold force by 16.3%. It now changes by less than 0.002% on either plate. The largest mesh effect was a 0.45% change in peak diameter deflection with the hook on B.

| Video | Source | Mesh | Step | Rotation | Hold at 96 → 192 nodes (mN) | Peak diameter change at 96 → 192 nodes (µm) |
|---|---|---:|---:|---:|---:|---:|
| [A · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-convergence/hook-a-7c748ff942de.mp4) | [e0513ff](https://github.com/xeroxandrew/o-ring/commit/e0513ff6f3689106d8b20c3232e9171ba3828763) | 0.30% | 1.95% | 0.53% | 5.2550 → 5.2549 | 20.860 → 20.840 |
| [B · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-convergence/hook-b-a7a507e2aa5f.mp4) | [47a6a34](https://github.com/xeroxandrew/o-ring/commit/47a6a34b0a54877f0d977053a8d76c459dfd6ca1) | 0.45% | 1.92% | 0.53% | 5.2538 → 5.2537 | 20.870 → 20.777 |
| [A · probe](https://github.com/xeroxandrew/o-ring/releases/download/station-convergence/probe-a-6593662d78ba.mp4) | [c6943ab](https://github.com/xeroxandrew/o-ring/commit/c6943ab638325a13cc714fe67db6f3e5a46c6dd9) | 0.35% | 1.95% | 0.68% | 5.2393 → 5.2408 | 20.762 → 20.689 |
| [B · probe](https://github.com/xeroxandrew/o-ring/releases/download/station-convergence/probe-b-879fc6c73d3b.mp4) | [7c74b73](https://github.com/xeroxandrew/o-ring/commit/7c74b7393bfa77d7e97023fcc601dbfa9e73cdf5) | 0.33% | 1.92% | 0.67% | 5.2381 → 5.2396 | 20.771 → 20.704 |

Each percentage is the largest [relative change](src/physics/review.cpp) in a comparison. Double the nodes from 96 to 192 or halve the timestep from 50 to 25 µs, changing one at a time. Compare hold force, slide force, drag, peak diameter change and both squeeze responses against the finer run. Rotate the 96-node mesh by half an edge and compare the four tool measurements with the unrotated run. All must stay below 10%. The 48-node and 100 µs trials check stability separately.

All four runs used the same C++ sources. Each passed 11 CTests, reproduced the recorded stroke after reset and passed 9 arm, 20 floor and 10 squeeze cases. Neither tool struck the plate or lost contact during a loaded hold or slide. The last loaded sample was at 224.9 ms or earlier. Peak overlap reached 1.74 µm against a 5 µm limit.

The videos show the 96-node, 50 µs runs. An 8 mN request gave 5.238–5.255 mN during the hold and 8.14–8.15 mN during the slide. Drag averaged 5.24 mN. Relative travel during the 300 µm stroke was 235–237 µm. Removing tool friction gave zero drag and 300 µm of relative travel. The clearance passes never touched the ring.

In the separate floor test, a drive of 0.8 times the ring’s weight gave resistance of 0.445, 0.201 and 0.000 times its weight at friction coefficients of 0.45, 0.20 and 0. Opposing loads of 4 and 12 mN per side reduced the diameter by 56.8 and 227.0 µm. The 12 mN squeeze accounted for the largest mesh change on A with the hook.

The [C++ contact model](src/simulation/contact.cpp) scales tool impedance with node mass and shares the tip stiffness and damping across overlapping segments. The hook shared load on all 1,200 slide steps in each reference run. The segment carrying the most load changed eight times on A and six times on B. The first hook run stopped because the probe model allowed only two neighboring contacts. The hook loaded up to five on the fine mesh.

These results cover a rigid tool pressing down on an unfolded ring. The fixed-radius rod cannot flatten locally. The model treats the working end as a single contact region. Check separate heel, tip and side loads before using it to study retention. Plate C remains held out.

### What changed on the B probe?

The first three revisions brought mesh sensitivity under 10% but failed at least one other check. Each recording shows the same stroke with 96 nodes at 50 µs.

| Video | Source | Mesh | Step | Rotation | Observation |
|---|---|---:|---:|---:|---|
| [Mass scaling, elliptic cone, earlier preload](https://github.com/xeroxandrew/o-ring/releases/download/station-convergence/probe-b-a24b4bafd4d8.mp4) | [cfab618](https://github.com/xeroxandrew/o-ring/commit/cfab6183acf0e2f38d3d7be13f6992485faf4ef2) | 0.40% | 1.26% | 15.31% | Lost contact for 14.4 ms during the reference slide |
| [4 kN/m tip, lower damping](https://github.com/xeroxandrew/o-ring/releases/download/station-convergence/probe-b-a5d4d89c552e.mp4) | [4c66052](https://github.com/xeroxandrew/o-ring/commit/4c6605222b7a2381f8ee872c7de80f6b2062fb5f) | 1.92% | 55.03% | 53.65% | Continuous contact, unstable diameter estimate |
| [Share stiffness, damping ratio 0.8](https://github.com/xeroxandrew/o-ring/releases/download/station-convergence/probe-b-30962a7039e1.mp4) | [772e2bf](https://github.com/xeroxandrew/o-ring/commit/772e2bf8aebe405ff56d4353fba33e09d3116c79) | 0.75% | 5.92% | 15.44% | Rotating the mesh still changes deformation |
| [Share damping by depth, damping ratio 1](https://github.com/xeroxandrew/o-ring/releases/download/station-convergence/probe-b-da90f852c3e0.mp4) | [8e095f0](https://github.com/xeroxandrew/o-ring/commit/8e095f0a62172724edb7625627205214310cca0d) | 0.33% | 1.92% | 0.67% | All checks passed |

At the successful revision the reference probe shared load between two contacts on 450 of 1,200 slide steps. The segment carrying the most load changed four times. Near ties can count as changes. The [patch model](PLAN.md#how-the-tip-crosses-a-vertex) keeps total nominal stiffness and damping constant across the transition. Damping settings and load sharing changed together, so the runs do not isolate either effect.

## Loaded contact

**Earlier results from [#8](https://github.com/xeroxandrew/o-ring/pull/8).** Doubling the node count changed the hook's mean hold force by 16.3% on both plates. The [limit](https://github.com/xeroxandrew/o-ring/issues/7) is 10%. On A the change was 6.29 to 5.41 mN. Halving the timestep from 50 to 25 µs changed the checked responses by at most 1.8% on A and 2.0% on B.

### Press and slide

The [controller](src/robotics/contact.h) requested 8 mN down and a 300 µm stroke. Each video shows the run at 96 nodes and a 50 µs timestep. Hold and slide are mean normal forces. Drag sums tangential force magnitudes at the contact patches, averaged over the slide. Overlap includes the floor. The [source revisions](ARTIFACTS.md) match the tested code byte for byte.

| Video | Source | Hold | Slide | Drag | Relative travel | Peak diameter change | Peak overlap |
|---|---|---:|---:|---:|---:|---:|---:|
| [A · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-contact/hook-a-load.mp4) | [49a367c](https://github.com/xeroxandrew/o-ring/commit/49a367c8484cc99632299193d7ca660ace89c1ba) | 6.29 mN | 8.33 mN | 4.07 mN | 272 µm | 11.33 µm | 0.77 µm |
| [B · hook](https://github.com/xeroxandrew/o-ring/releases/download/station-contact/hook-b-load.mp4) | [49a367c](https://github.com/xeroxandrew/o-ring/commit/49a367c8484cc99632299193d7ca660ace89c1ba) | 6.30 mN | 8.34 mN | 4.08 mN | 271 µm | 11.58 µm | 0.77 µm |
| [B · probe](https://github.com/xeroxandrew/o-ring/releases/download/station-contact/probe-b-load.mp4) | [49a367c](https://github.com/xeroxandrew/o-ring/commit/49a367c8484cc99632299193d7ca660ace89c1ba) | 4.36 mN | 8.32 mN | 3.59 mN | 283 µm | 8.29 µm | 0.93 µm |

The hook maintained contact through the 20 ms hold and 60 ms slide on both plates at the reference settings. Removing tool friction reduced drag to zero and increased relative travel to 300 µm. The clearance passes never touched the ring. Changing pitch to 50° still passed on both plates.

Seven of nine hook trials passed on A and six on B. The 48-node and half-segment rotation trials failed on both plates. B also failed at 100 µs. With the mesh rotated, peak diameter change rose by 14.0% on A and 9.7% on B. The original test combined continuity and withdrawal in one flag.

The probe on B passed eight of nine trials, failing at 48 nodes. From 96 to 192 nodes its peak diameter change fell from 8.29 to 3.84 µm. That is a 115.9% difference relative to the [finer result](PLAN.md#press-and-slide). Half a segment of rotation changed it by 13.8%. The largest timestep effect was 3.2%. We did not run the probe on A.

Each of these three runs passed ten CTests and reproduced its recorded trace after reset. There were zero plate strikes in 27 arm trials. All three sweeps failed the refinement check. Plate C remains held out.

### Friction and deformation

Both plates passed all 20 floor trials and 10 squeeze trials per sweep. The [floor test](src/physics/friction.cpp) removes side contact. With friction set to 0.45, pushing at 0.18 times the ring's weight moved it 0.29 µm in 20 ms. A push of 0.8 times its weight gave the following results at 96 nodes and a 50 µs step.

| Floor coefficient | Resistance / weight | Travel |
|---:|---:|---:|
| 0.45 | 0.463 | 0.688 mm |
| 0.20 | 0.210 | 1.180 mm |
| 0 | 0.000 | 1.574 mm |

With the walls restored, [opposing loads](src/physics/squeeze.cpp) of 4 and 12 mN per side shortened the loop diameter by 57.2 and 225.2 µm. Changes on the last mesh and time refinements were below 1.6%. Ten milliseconds after release, the reductions were +16.6 and −6.8 µm. The larger load produced a small overshoot. This short observation cannot establish permanent set.

The [seam check](src/physics/seams.cpp) scanned all 128 joints on each rim at a radius of 17 mm. Gaps and height errors were below 0.001 µm in the compiled geometry. The stroke stays over the seal, so this check leaves snagging at the wall untested.

### Why change the controller?

The first run stopped before motion. The horizontal hook has two equally low ends. Tracking the named tip made the reset check deterministic.

Commanding 40 µm past the crown caused an impact. The [original stroke](https://github.com/xeroxandrew/o-ring/releases/download/station-contact/hook-a-position.mp4) at [440a241](https://github.com/xeroxandrew/o-ring/commit/440a241da84685a5d2ea36853ed06fcfdf3ccef7) reached 59.00 µm overlap and 193.32 µm tracking error. Its video is missing the numeric readouts. [Compensating inertia and joint friction](https://github.com/xeroxandrew/o-ring/releases/download/station-contact/hook-a-compensated.mp4) at [b2d3fea](https://github.com/xeroxandrew/o-ring/commit/b2d3feac69ab5eb56e55d7e019de973fe8d3c63e) reduced those peaks to 19.24 and 91.79 µm. Both had zero mean normal force during the hold. Only the clearance pass met the contact checks in either sweep.

The [previous controller](https://github.com/xeroxandrew/o-ring/blob/49a367c8484cc99632299193d7ca660ace89c1ba/src/robotics/contact.h) stopped at the unloaded crown and ramped the load through the servos. On A, the hook's peak overlap fell to 0.77 µm and peak tracking error to 1.23 µm. These are simulated tracking errors with a rigid tool. They exclude shaft bending.

## Holding the inspection pose · 2026-12-29

[The controller](src/robotics/arms.h) adds up to 0.004 rad of position and velocity feedback to each joint target during the hold. Both arms keep the original travel and actuator limits. The [test](src/simulation/station.cpp) checks 1,001 positions over the last 100 ms, including both endpoints.

| Plate | Source | Peak grasp error | Peak tool-tip error | Final grasp error | Recording |
|---|---|---:|---:|---:|---|
| A | [cebc363](https://github.com/xeroxandrew/o-ring/commit/cebc36352b4c8ba4170617d039ef73643963fb1e) | 0.460 µm | 0.515 µm | 0.047 µm | [Hook](https://github.com/xeroxandrew/o-ring/releases/download/station-v2/art_444addc127443e92c38381c538c8f7bc.mp4) |
| B | [358e78f](https://github.com/xeroxandrew/o-ring/commit/358e78fd2773e1e867e0ea3664d8b174af7d5a6d) | 0.459 µm | 0.515 µm | 0.047 µm | [Probe](https://github.com/xeroxandrew/o-ring/releases/download/station-v2/art_c002febc441f5fab085a85001413f1a3.mp4) |

Both runs passed the 50 µm limit in [#4](https://github.com/xeroxandrew/o-ring/issues/4), repeated their sampled traces after reset and recorded zero arm contacts. These errors measure tracking relative to a pose in the same model. They exclude tool deflection, calibration error, sensor noise and contact loads.

## Original approach · 2026-12-29

| Plate | Tool | Source | Video | Worst final grasp error | Arm contacts |
|---|---|---|---|---:|---:|
| A | Hook | [e4d6bb5](https://github.com/xeroxandrew/o-ring/commit/e4d6bb5daaca5c899642acfd509b1365a9f52ce5) | [MP4](https://github.com/xeroxandrew/o-ring/releases/download/station-v1/art_515ebbdd54ce3ba27ddfb5e441b042f1.mp4) | 0.568 mm | 0 |
| B | Probe | [35d6dc6](https://github.com/xeroxandrew/o-ring/commit/35d6dc64bd34661cb1dc6501e003ba3d83e2f01d) | [MP4](https://github.com/xeroxandrew/o-ring/releases/download/station-v1/art_b4697521f1e350c7f02fff68346e26a6.mp4) | 0.568 mm | 0 |

Both arms moved at least 108.68 mm in a one-second approach, then held for 0.5 s. Peak joint speed was 0.959 rad/s. Both grippers finished 45.08% open. All 151 samples of the joint states, commands and ring height matched after reset in each run. Both builds passed four CTests.

The 0.568 mm error is at the grasp sites, above the workpiece. The outer radial clearance is 0.225 mm. The original controller passed its 8 mm inspection tolerance. Neither tool touched the ring.

### Ring recovery

The [separate test](src/physics/validation.cpp) lets the loop settle for 20 ms. A 10 ms upward pulse peaks at 3 mN over a 60° arc. After another 50 ms, the largest residual displacement must be under 10% of peak lift. The test rejects penetration of 5 µm or more.

Peak lift in µm, rounded to three decimals. Both plates gave the same values at this precision.

| Nodes | 100 µs | 50 µs | 25 µs |
|---:|---:|---:|---:|
| 48 | 3.897 | 4.014 | 4.074 |
| 96 | 3.806 | 3.921 | 3.981 |
| 192 | 3.785 | 3.900 | 3.960 |

The first run covered eight cases. The second ran all 18 combinations with per-node baselines. Maximum penetration was 0.628 µm. Peak lift changed by at most 0.56% from 96 to 192 nodes and 1.51% from 50 to 25 µs, relative to the finer result.

This small vertical load leaves the walls clear. The different depths shift the resting height by 0.5 mm. These tests tell us little about sliding, compression, self-contact or the force required to retain a worn seal. Plate C remains held out.

## Sphere drop · 2026-12-29

[50e51bf](https://github.com/xeroxandrew/o-ring/commit/50e51bf078a02d248680975e7846da1634e49ed3) · [Replay and checksums](ARTIFACTS.md)

A 10 g sphere with a 10 mm radius fell 50 mm under gravity. MuJoCo 4.2.0 integrated 5,000 steps of 100 µs on a CPU. Both CTests passed, including the disabled-floor case.

| Measurement | Observed | Acceptance |
|---|---:|---:|
| First contact | 101.000 ms | Within 100 µs of 100.964 ms |
| Peak free-fall error | 49.491 µm | ≤ 50 µm |
| Peak penetration | 179.455 µm | ≤ 500 µm |
| Final center height | 9.999877 mm | Within 10 µm of 10 mm |
| Final vertical speed | < 0.001 mm/s | ≤ 0.1 mm/s |

The first run failed during verification on the mounted volume. Verifying files on the worker before transfer and checking each persisted file afterward worked. Both trajectories matched byte for byte.

Peak penetration was nearly six times the nominal exposure on plate C. The sphere checks the integration and reporting path. Rubber contact needs its own [validation](PLAN.md).
